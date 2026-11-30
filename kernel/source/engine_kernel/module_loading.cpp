// EngineKernel module loading: library scan, descriptors and plugin loading.
//
// loadModuleLibraries scans the modules directory and resolves each
// library's descriptor from the cache or a module.toml sidecar; libraries
// with neither need trust-gate approval to be scanned (that executes
// code). Also loads native plugin libraries and resolves script hosts.

#include <engine/kernel/capability_name.hpp>
#include <engine/kernel/dependency_resolver.hpp>
#include <engine/kernel/dynamic_library.hpp>
#include <engine/kernel/engine_kernel.hpp>
#include <engine/kernel/executable_directory.hpp>
#include <engine/kernel/module_api.hpp>
#include <engine/kernel/module_descriptor.hpp>
#include <engine/kernel/module_descriptor_cache.hpp>
#include <engine/kernel/module_manifest.hpp>
#include <engine/kernel/participant_manifest.hpp>
#include <engine/kernel/permission_system.hpp>
#include <engine/kernel/plugin_api.hpp>
#include <engine/kernel/plugin_discovery.hpp>
#include <engine/kernel/plugin_manifest.hpp>
#include "engine_kernel_internal.hpp"
#include "kernel_internals.hpp"
#include "trust_gate.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <filesystem>
#include <map>
#include <memory>
#include <string>
#include <system_error>
#include <utility>
#include <vector>

namespace engine
{

namespace
{

// Copies the entry table's capability/permission string lists into a descriptor.
void readModuleEntryTableCapabilities(const EngineModuleEntryTable &entry, ModuleDescriptor &outDescriptor)
{
    const auto readList = [](const char *const *values, std::uint32_t count)
    {
        std::vector<std::string> list;
        if (values == nullptr)
        {
            return list;
        }
        list.reserve(count);
        for (std::uint32_t index = 0; index < count; ++index)
        {
            if (values[index] != nullptr)
            {
                list.emplace_back(values[index]);
            }
        }
        return list;
    };
    outDescriptor.providedCapabilities = readList(entry.providedCapabilities, entry.providedCapabilityCount);
    outDescriptor.requiredCapabilities = readList(entry.requiredCapabilities, entry.requiredCapabilityCount);
    outDescriptor.optionalCapabilities = readList(entry.optionalCapabilities, entry.optionalCapabilityCount);
    outDescriptor.declaredPermissions  = readList(entry.declaredPermissions, entry.declaredPermissionCount);
}

// Loads the library, queries engineQueryModuleEntryTable and fills the descriptor's
// identity/capabilities. Returns the entry table pointer (valid only while the
// library stays loaded) so the caller can grab the factory; nullptr on failure
// with a human-readable report appended.
const EngineModuleEntryTable *loadAndQueryModuleEntryTable(
    DynamicLibrary &library, const std::filesystem::path &libraryPath, std::string &report)
{
    std::string loadError;
    if (!library.load(libraryPath, loadError))
    {
        report += "- " + loadError + "\n";
        return nullptr;
    }
    const auto query = reinterpret_cast<const EngineModuleEntryTable *(*)()>(
        library.resolveSymbol("engineQueryModuleEntryTable"));
    if (query == nullptr)
    {
        report += "- '" + libraryPath.string()
                + "' exports no engineQueryModuleEntryTable entry point; not a module.\n";
        return nullptr;
    }
    // The entry query is module code running inside the dlopened image (the
    // same rule the native plugin path applies): a throwing query must become
    // a failed library with a diagnostic instead of an exception escaping the
    // kernel's construct()/scan paths.
    const EngineModuleEntryTable *moduleEntryTable = nullptr;
    try
    {
        moduleEntryTable = query();
    }
    catch (const std::exception &error)
    {
        report += "- '" + libraryPath.string() + "' threw from engineQueryModuleEntryTable: " + error.what() + "\n";
        return nullptr;
    }
    catch (...)
    {
        report += "- '" + libraryPath.string() + "' threw from engineQueryModuleEntryTable\n";
        return nullptr;
    }
    if (moduleEntryTable == nullptr || moduleEntryTable->abiVersion != engineModuleAbiVersion)
    {
        report += "- '" + libraryPath.string()
                + "' was built against a different module ABI (expected version "
                + std::to_string(engineModuleAbiVersion) + "); rebuild the module with this kernel.\n";
        return nullptr;
    }
    if (moduleEntryTable->moduleName == nullptr || moduleEntryTable->createModule == nullptr)
    {
        report += "- '" + libraryPath.string() + "' returns an incomplete module descriptor.\n";
        return nullptr;
    }
    return moduleEntryTable;
}

// Fills the descriptor's identity and capability/permission lists from the entry table.
void fillDescriptorFromEntryTable(const EngineModuleEntryTable &entry, ModuleDescriptor &outDescriptor)
{
    outDescriptor.name = entry.moduleName;
    if (entry.moduleVersion != nullptr)
    {
        outDescriptor.version = entry.moduleVersion;
    }
    readModuleEntryTableCapabilities(entry, outDescriptor);
}

} // namespace

// Scans the modules directory (top level plus one nesting level), hashes every
// candidate library for the trust gate and resolves its descriptor from the cache
// or a module.toml sidecar; libraries with neither stay undescribed.
void EngineKernel::loadModuleLibraries(std::string &report)
{
    moduleLibraries_.clear();
    undescribedModuleLibraries_.clear();

    std::filesystem::path       modulesDirectory = configurationStore_.modulesDirectory();
    const std::filesystem::path resolvedDirectory
        = modulesDirectory.is_absolute() ? modulesDirectory : executableDirectory() / modulesDirectory;

    std::vector<std::pair<std::filesystem::path, std::filesystem::path>> moduleLibraryPaths;
    const auto collectLibraries = [&moduleLibraryPaths](const std::filesystem::directory_entry &entry)
    {
        std::error_code statError;
        if (!entry.is_regular_file(statError) || statError)
        {
            return;
        }
        const std::filesystem::path libraryPath = entry.path();
        const std::string           extension   = libraryPath.extension().string();

        if (extension == ".dll" || extension == ".so")
        {
            moduleLibraryPaths.emplace_back(libraryPath, libraryPath.parent_path());
        }
    };
    std::vector<std::filesystem::path> subdirectories;
    {
        std::error_code                     scanError;
        std::filesystem::directory_iterator module{
            resolvedDirectory, std::filesystem::directory_options::skip_permission_denied, scanError};
        if (scanError)
        {
            report += "- modules directory '" + resolvedDirectory.string()
                    + "' cannot be scanned: " + scanError.message() + "\n";
            return;
        }
        // Increments carry their own error_code so a failing directory read
        // cannot throw out of the scan; the walk stops and keeps what it
        // gathered (the report path below fails closed on missing modules).
        for (std::filesystem::directory_iterator entryIterator = module;
            entryIterator != std::filesystem::directory_iterator(); entryIterator.increment(scanError))
        {
            if (scanError)
            {
                break;
            }
            const std::filesystem::directory_entry &entry = *entryIterator;
            std::error_code statError;
            const bool      entryIsDirectory = entry.is_directory(statError);
            if (statError)
            {
                continue;
            }
            if (entryIsDirectory)
            {
                subdirectories.push_back(entry.path());
            }
            else
            {
                collectLibraries(entry);
            }
        }
    }
    for (const std::filesystem::path &subdirectory : subdirectories)
    {
        std::error_code                     statError;
        std::filesystem::directory_iterator nested{
            subdirectory, std::filesystem::directory_options::skip_permission_denied, statError};
        if (statError)
        {
            continue;
        }
        for (std::filesystem::directory_iterator entryIterator = nested;
            entryIterator != std::filesystem::directory_iterator(); entryIterator.increment(statError))
        {
            if (statError)
            {
                break;
            }
            collectLibraries(*entryIterator);
        }
    }

    std::sort(moduleLibraryPaths.begin(), moduleLibraryPaths.end());

    std::map<std::string, std::size_t> librariesPerDirectory;
    for (const auto &[libraryPath, directory] : moduleLibraryPaths)
    {
        ++librariesPerDirectory[directory.string()];
    }

    // A directory's module.toml, parsed lazily once per directory (attempted flags
    // parse failures so they are reported only once).
    struct DirectorySidecar
    {
        bool           attempted = false;
        bool           present   = false;
        ModuleManifest manifest;
    };
    std::map<std::string, DirectorySidecar> sidecarsByDirectory;
    const auto sidecarFor = [&](const std::filesystem::path &directory) -> DirectorySidecar &
    {
        auto [iterator, inserted] = sidecarsByDirectory.try_emplace(directory.string());
        if (inserted)
        {
            iterator->second.attempted               = true;
            const std::filesystem::path manifestPath = directory / ModuleManifestLoader::manifestFileName;
            std::error_code             existsError;
            if (std::filesystem::exists(manifestPath, existsError) && !existsError)
            {
                std::string parseError;
                if (ModuleManifestLoader{}.loadFromFile(manifestPath, iterator->second.manifest, parseError))
                {
                    iterator->second.present = true;
                }
                else
                {
                    report += "- " + parseError + "\n";
                }
            }
        }
        return iterator->second;
    };

    // Descriptor cache (see ModuleDescriptorCache): once scanned, a library's descriptor
    // survives here without a sidecar until size or mtime change.
    ModuleDescriptorCache descriptorCache;
    descriptorCache.setCacheFile(executableDirectory() / moduleDescriptorCacheFileName);
    descriptorCache.load();
    bool cacheChanged = false;

    for (const auto &[libraryPath, libraryDirectory] : moduleLibraryPaths)
    {
        std::error_code      statError;
        const std::uintmax_t sizeBytes = std::filesystem::file_size(libraryPath, statError);
        if (statError)
        {
            report += "- '" + libraryPath.string() + "' cannot be stat-ed: " + statError.message() + "\n";
            continue;
        }
        const std::uintmax_t modificationStamp = static_cast<std::uintmax_t>(
            std::filesystem::last_write_time(libraryPath, statError).time_since_epoch().count());
        if (statError)
        {
            report += "- '" + libraryPath.string() + "' cannot be stat-ed: " + statError.message() + "\n";
            continue;
        }

        // Fast path: when the file-system stamps (size + mtime) match a cached
        // entry, the cached descriptor and the cached content hash are reused
        // directly. The hash is recomputed only on a cache miss, which avoids
        // re-hashing every module library on every startup of an unchanged
        // build. The stamps alone are not a trust signal (they are writable
        // by whoever can write the file), so loadModuleLibrary re-verifies the
        // recorded digest against the bytes it actually loads; a library
        // replaced under forged stamps fails there instead of executing.
        if (const ModuleDescriptorCacheEntry *remembered
            = descriptorCache.findByStamps(libraryPath, sizeBytes, modificationStamp))
        {
            ModuleLibraryRecord record;
            record.descriptor    = remembered->descriptor;
            record.contentSha256 = remembered->contentSha256;
            record.libraryPath   = libraryPath;
            // The sidecar stays the configuration-key source even when the
            // descriptor itself came from the cache: a present sidecar that
            // describes this library contributes its keys.
            {
                const DirectorySidecar &sidecar = sidecarFor(libraryDirectory);
                if (sidecar.present)
                {
                    const bool namesThisLibrary = !sidecar.manifest.library.empty()
                        && sidecar.manifest.library == libraryPath.filename().string();
                    const bool coversDirectory = sidecar.manifest.library.empty()
                        && librariesPerDirectory[libraryDirectory.string()] == 1;
                    if (namesThisLibrary || coversDirectory)
                    {
                        record.configKeys = sidecar.manifest.configKeys;
                    }
                }
            }

            // Two libraries claiming one module name would alias; the later (sorted) path is ignored.
            if (std::find_if(moduleLibraries_.begin(),
                    moduleLibraries_.end(),
                    [&record](const ModuleLibraryRecord &existing)
                    { return existing.descriptor.name == record.descriptor.name; })
                != moduleLibraries_.end())
            {
                report += "- module '" + record.descriptor.name
                        + "' is provided by more than one module library; '" + libraryPath.string()
                        + "' is ignored.\n";
                continue;
            }

            moduleLibraries_.push_back(std::move(record));
            continue;
        }

        std::string       hashError;
        const std::string contentSha256 = Sha256::fileHexDigest(libraryPath, hashError);
        if (contentSha256.empty())
        {
            report += "- '" + libraryPath.string() + "' cannot be hashed for the trust gate: " + hashError + "\n";
            continue;
        }

        ModuleLibraryRecord record;
        {
            const DirectorySidecar &sidecar            = sidecarFor(libraryDirectory);
            bool                    describedBySidecar = false;
            if (sidecar.present)
            {
                // A sidecar describes either the one library it names or, when it names none,
                // every single-library directory it sits in.
                const bool namesThisLibrary
                    = !sidecar.manifest.library.empty() && sidecar.manifest.library == libraryPath.filename().string();
                const bool coversDirectory
                    = sidecar.manifest.library.empty() && librariesPerDirectory[libraryDirectory.string()] == 1;
                describedBySidecar = namesThisLibrary || coversDirectory;
            }
            if (!describedBySidecar)
            {
                undescribedModuleLibraries_.push_back(UndescribedModuleLibrary{
                    .libraryPath       = libraryPath,
                    .sizeBytes         = sizeBytes,
                    .modificationStamp = modificationStamp,
                    .contentSha256     = contentSha256});
                continue;
            }

            record.descriptor    = sidecar.manifest.descriptor;
            record.contentSha256 = contentSha256;
            record.libraryPath   = libraryPath;
            record.configKeys    = sidecar.manifest.configKeys;

            descriptorCache.record(libraryPath,
                ModuleDescriptorCacheEntry{
                    .sizeBytes         = sizeBytes,
                    .modificationStamp = modificationStamp,
                    .contentSha256     = contentSha256,
                    .descriptor        = record.descriptor});
            cacheChanged = true;
        }

        // Two libraries claiming one module name would alias; the later (sorted) path is ignored.
        if (std::find_if(moduleLibraries_.begin(),
                moduleLibraries_.end(),
                [&record](const ModuleLibraryRecord &existing)
                { return existing.descriptor.name == record.descriptor.name; })
            != moduleLibraries_.end())
        {
            report += "- module '" + record.descriptor.name + "' is provided by more than one module library; '"
                    + libraryPath.string() + "' is ignored.\n";
            continue;
        }

        moduleLibraries_.push_back(std::move(record));
    }

    if (cacheChanged)
    {
        descriptorCache.save();
    }
}

// Trust gate for libraries without a data descriptor: identifying them executes
// their code, so each needs [trust] or consent-handler approval before
// scanUndescribedModuleLibraryDescriptor queries its entry table.
void EngineKernel::resolveUndescribedModuleLibraries(std::string &report, bool enforceTrust)
{
    if (undescribedModuleLibraries_.empty())
    {
        return;
    }

    std::vector<ParticipantTrustAdvisory> scanAdvisories;
    scanAdvisories.reserve(undescribedModuleLibraries_.size());
    for (const UndescribedModuleLibrary &candidate : undescribedModuleLibraries_)
    {
        scanAdvisories.push_back(ParticipantTrustAdvisory{
            .kind    = ParticipantKind::EngineModule,
            .name    = candidate.libraryPath.filename().string(),
            .sha256  = candidate.contentSha256,
            .reasons = {"the kernel has no data descriptor for it (no "
                        "module.toml beside the library and no cached "
                        "descriptor); identifying this module requires "
                        "executing its code"}});
    }

    // validate never executes module code; undescribed libraries stay unloaded with a note.
    if (!enforceTrust)
    {
        for (const ParticipantTrustAdvisory &advisory : scanAdvisories)
        {
            startupWarnings_ += "note: module '" + advisory.name + advisoryIdentitySuffix(advisory)
                              + "' was not scanned: validate never executes module code and this module has no "
                                "data descriptor; construct will ask for a trust decision, or ship a module.toml "
                                "next to the library.\n";
        }
        undescribedModuleLibraries_.clear();
        return;
    }

    const TrustGate::ScanDecision decision
        = trustGate_->decideScanConsent(scanAdvisories, configurationStore_, startupWarnings_);
    const std::vector<std::size_t> &approvedIndexes  = decision.approved;
    const std::vector<std::size_t> &undecidedIndexes = decision.undecided;

    ModuleDescriptorCache descriptorCache;
    descriptorCache.setCacheFile(executableDirectory() / moduleDescriptorCacheFileName);
    descriptorCache.load();
    bool cacheChanged = false;

    for (const std::size_t index : approvedIndexes)
    {
        ModuleLibraryRecord        record;
        ModuleDescriptorCacheEntry cacheEntry;
        if (!scanUndescribedModuleLibraryDescriptor(undescribedModuleLibraries_[index], record, cacheEntry, report))
        {
            continue;
        }
        if (std::find_if(moduleLibraries_.begin(),
                moduleLibraries_.end(),
                [&record](const ModuleLibraryRecord &existing)
                { return existing.descriptor.name == record.descriptor.name; })
            != moduleLibraries_.end())
        {
            report += "- module '" + record.descriptor.name + "' is provided by more than one module library; '"
                    + record.libraryPath.string() + "' is ignored.\n";
            continue;
        }
        descriptorCache.record(record.libraryPath, cacheEntry);
        cacheChanged = true;
        moduleLibraries_.push_back(std::move(record));
    }
    for (const std::size_t index : undecidedIndexes)
    {
        const ParticipantTrustAdvisory &advisory = scanAdvisories[index];
        startupWarnings_ += "note: module '" + advisory.name + advisoryIdentitySuffix(advisory)
                          + "' was not scanned: identifying it would execute its code and no trust decision covers "
                            "it. Ship a module.toml beside the library, or trust it under [trust] (or agree at "
                            "startup); until then the module stays unloaded.\n";
    }
    if (cacheChanged)
    {
        descriptorCache.save();
    }
    undescribedModuleLibraries_.clear();
}

// Loads the library, queries engineQueryModuleEntryTable and fills the record plus
// a cache entry, then releases the library again (the real load happens later).
bool EngineKernel::scanUndescribedModuleLibraryDescriptor(const UndescribedModuleLibrary &candidate,
    ModuleLibraryRecord &outRecord, ModuleDescriptorCacheEntry &outCacheEntry, std::string &report)
{
    outRecord               = ModuleLibraryRecord{};
    outRecord.libraryPath   = candidate.libraryPath;
    outRecord.contentSha256 = candidate.contentSha256;

    // The digest was taken at gather time and the consent decision may have
    // run interactively since, so the bytes may have changed underneath; the
    // scan executes library code (engineQueryModuleEntryTable runs inside the
    // dlopened image), so the same re-hash-before-load check loadModuleLibrary
    // applies must guard this path too: content the trust decision never saw
    // must fail here instead of running.
    if (!candidate.contentSha256.empty())
    {
        std::string       hashError;
        const std::string loadedSha256 = Sha256::fileHexDigest(candidate.libraryPath, hashError);
        if (loadedSha256.empty() || loadedSha256 != candidate.contentSha256)
        {
            report += "- module library '" + candidate.libraryPath.string()
                    + (loadedSha256.empty()
                            ? std::string("' cannot be re-hashed for scanning: ") + hashError + "\n"
                            : std::string("' changed on disk after it was hashed for the scan decision; refusing to "
                                          "scan it.\n"));
            return false;
        }
    }

    auto library = std::make_unique<DynamicLibrary>();
    const EngineModuleEntryTable *moduleEntryTable
        = loadAndQueryModuleEntryTable(*library, candidate.libraryPath, report);
    if (moduleEntryTable == nullptr)
    {
        return false;
    }
    fillDescriptorFromEntryTable(*moduleEntryTable, outRecord.descriptor);

    // The factory pointer is only valid while the library stays loaded; the
    // scan path releases the library again, so the record must not keep a
    // callable pointer (the real load refreshes it through
    // loadModuleLibrary).
    library->release();

    outCacheEntry.sizeBytes         = candidate.sizeBytes;
    outCacheEntry.modificationStamp = candidate.modificationStamp;
    outCacheEntry.contentSha256     = outRecord.contentSha256;
    outCacheEntry.descriptor        = outRecord.descriptor;
    return true;
}

// Same discovery as the scan path, but keeps the library loaded and records_ its factory.
// The recorded content hash is re-verified against the bytes actually loaded: the
// descriptor cache reuses a remembered hash on a size+mtime match, and both the
// cached and the freshly scanned digest predate this dlopen, so a file replaced
// between hashing and loading (or one whose stamps were forged to hit the cache)
// must fail here instead of loading content the trust decision never saw.
bool EngineKernel::loadModuleLibrary(ModuleLibraryRecord &module, std::string &report)
{
    if (!module.contentSha256.empty())
    {
        std::string       hashError;
        const std::string loadedSha256 = Sha256::fileHexDigest(module.libraryPath, hashError);
        if (loadedSha256.empty())
        {
            report += "- module library '" + module.libraryPath.string()
                    + "' cannot be re-hashed for loading: " + hashError + "\n";
            return false;
        }
        if (loadedSha256 != module.contentSha256)
        {
            report += "- module library '" + module.libraryPath.string()
                    + "' changed on disk after it was hashed for the trust gate; refusing to load it.\n";
            return false;
        }
    }

    auto library = std::make_unique<DynamicLibrary>();
    const EngineModuleEntryTable *moduleEntryTable
        = loadAndQueryModuleEntryTable(*library, module.libraryPath, report);
    if (moduleEntryTable == nullptr)
    {
        return false;
    }
    module.descriptor      = ModuleDescriptor{};
    fillDescriptorFromEntryTable(*moduleEntryTable, module.descriptor);
    module.createModule = moduleEntryTable->createModule;

    module.library = std::move(library);
    return true;
}

// Removes a dropped package's scene claim: a plugin that stops participating
// (its library failed to load or its compiled manifest disagreed with
// plugin.toml) must not contribute a world. Scene adoption runs after the
// gather completes, so pruning here keeps the claim list consistent with the
// records the run actually kept.
void EngineKernel::dropPluginSceneClaim(const std::string &ownerId)
{
    pluginSceneClaims.erase(std::remove_if(pluginSceneClaims.begin(),
                                 pluginSceneClaims.end(),
                                 [&ownerId](const PluginSceneClaim &claim) { return claim.ownerId == ownerId; }),
        pluginSceneClaims.end());
}

// Runs the factory of every active module and cross-checks its runtime manifest
// against the descriptor (name, version, capabilities, environment permissions)
// so the trust gate's pre-instantiation view cannot be evaded.
bool EngineKernel::instantiateActiveModules(std::string &report)
{
    bool successful = true;
    for (ModuleLibraryRecord &module : moduleLibraries_)
    {
        if (!module.active)
        {
            continue;
        }

        if (!module.library && !loadModuleLibrary(module, report))
        {
            successful = false;
            continue;
        }
        ParticipantRecord record{
            .name = module.descriptor.name, .manifest = ParticipantManifest{.kind = ParticipantKind::EngineModule}};
        // Every failure below abandons this module's record; the instance
        // dies with the local record, and the library mapping must die with
        // it (a rejected-but-active module keeping its .so resident until
        // the next gather is a leak and keeps untrusted code mapped).
        // ORDER MATTERS: the owned instance is destroyed FIRST and the
        // library unmapped SECOND - the instance's virtual destructor lives
        // in the module's .so, so dlclose while the instance is still alive
        // would call through an unmapped vtable (crash on every mismatch
        // path that had successfully created the instance).
        const auto abandonModule = [&record, &module]()
        {
            record.ownedModule.reset();
            record.moduleInstance = nullptr;
            if (module.library != nullptr)
            {
                module.library.reset();
                module.createModule = nullptr;
            }
        };

        try
        {
            record.ownedModule.reset(module.createModule());
        }
        catch (const std::exception &error)
        {
            report += "- module factory for '" + module.descriptor.name + "' threw: " + error.what() + "\n";
            abandonModule();
            successful = false;
            continue;
        }
        record.moduleInstance = record.ownedModule.get();
        if (record.ownedModule == nullptr)
        {
            report += "- module factory for '" + module.descriptor.name + "' returned no instance.\n";
            abandonModule();
            successful = false;
            continue;
        }
        // The runtime manifest is module code (the plugin twin of this call is
        // wrapped in loadNativePluginEntry): a throwing manifest must become a
        // failed participant with a diagnostic instead of an exception escaping
        // the kernel's construct().
        try
        {
            record.manifest = record.moduleInstance->manifest();
        }
        catch (const std::exception &error)
        {
            report += "- module '" + module.descriptor.name
                    + "' threw while reporting its manifest: " + error.what() + "\n";
            abandonModule();
            successful = false;
            continue;
        }
        catch (...)
        {
            report += "- module '" + module.descriptor.name + "' threw while reporting its manifest\n";
            abandonModule();
            successful = false;
            continue;
        }

        if (record.manifest.name != module.descriptor.name)
        {
            report += "- module '" + module.descriptor.name + "' reports the manifest name '" + record.manifest.name
                    + "'; the descriptor name and the manifest name must match.\n";
            abandonModule();
            successful = false;
            continue;
        }
        if (!module.descriptor.version.empty() && !record.manifest.version.empty()
            && module.descriptor.version != record.manifest.version)
        {
            report += "- module '" + module.descriptor.name + "' descriptor version '" + module.descriptor.version
                    + "' differs from its manifest version '" + record.manifest.version
                    + "'; the descriptor and the manifest must agree.\n";
            abandonModule();
            successful = false;
            continue;
        }
        if (!detail::sameStringSet(record.manifest.providedCapabilities, module.descriptor.providedCapabilities))
        {
            report += "- module '" + module.descriptor.name
                    + "' declares different provided capabilities in its manifest than in its module descriptor; "
                      "rebuild the module with this kernel.\n";
            abandonModule();
            successful = false;
            continue;
        }
        if (!detail::sameStringSet(record.manifest.requiredCapabilities, module.descriptor.requiredCapabilities))
        {
            report += "- module '" + module.descriptor.name
                    + "' declares different required capabilities in its manifest than in its module descriptor; "
                      "rebuild the module with this kernel.\n";
            abandonModule();
            successful = false;
            continue;
        }
        if (!detail::sameStringSet(record.manifest.optionalCapabilities, module.descriptor.optionalCapabilities))
        {
            std::string manifestList;
            for (const std::string &item : record.manifest.optionalCapabilities) { manifestList += item + ","; }
            std::string descriptorList;
            for (const std::string &item : module.descriptor.optionalCapabilities) { descriptorList += item + ","; }
            report += "- module '" + module.descriptor.name
                    + "' declares different optional capabilities in its manifest [" + manifestList
                    + "] than in its module descriptor [" + descriptorList + "]; "
                      "rebuild the module with this kernel.\n";
            abandonModule();
            successful = false;
            continue;
        }

        // Environment permissions = manifest permissions outside the capability.* namespace;
        // the descriptor must declare exactly this set (the trust gate only sees the
        // descriptor before instantiation).
        std::vector<std::string> manifestEnvironmentPermissions;
        for (const std::string &permission : record.manifest.requiredPermissions)
        {
            if (permission.rfind(capabilityPermissionPrefix, 0) != 0)
            {
                manifestEnvironmentPermissions.push_back(permission);
            }
        }
        if (!detail::sameStringSet(manifestEnvironmentPermissions, module.descriptor.declaredPermissions))
        {
            report += "- module '" + module.descriptor.name
                    + "' requests different environment permissions in its manifest than its module descriptor "
                      "declares; declare the environment permissions (anything outside the capability.* "
                      "namespace) in the descriptor's declaredPermissions so the trust gate sees them before "
                      "the module is instantiated.\n";
            abandonModule();
            successful = false;
            continue;
        }
        // The runtime manifest replaces the placeholder wholesale, so the
        // sidecar's configuration keys ride on last: the manifest()'s own
        // struct carries no key list, and the declaration-only path below
        // fills the same field from the same sidecar.
        record.manifest.knownConfigKeys = module.configKeys;
        records_.push_back(std::move(record));
    }

    for (ModuleLibraryRecord &module : moduleLibraries_)
    {
        if (!module.active && module.library)
        {
            module.library->release();
        }
    }
    return successful;
}

// validate-only path: declares module participants straight from their descriptors
// (no factories run, no code loaded).
void EngineKernel::appendDeclaredModuleRecords()
{
    for (const ModuleLibraryRecord &module : moduleLibraries_)
    {
        if (!module.active)
        {
            continue;
        }
        ParticipantRecord record{
            .name     = module.descriptor.name,
            .manifest = ParticipantManifest{
                .name                 = module.descriptor.name,
                .kind                 = ParticipantKind::EngineModule,
                .version              = module.descriptor.version.empty() ? "0.1.0" : module.descriptor.version,
                .providedCapabilities = module.descriptor.providedCapabilities,
                .requiredCapabilities = module.descriptor.requiredCapabilities,
                .optionalCapabilities = module.descriptor.optionalCapabilities,
                .requiredPermissions  = module.descriptor.declaredPermissions,
                .knownConfigKeys      = module.configKeys}};
        records_.push_back(std::move(record));
    }
}

// Post-trust-gate loading of native plugins: each pending package's library is loaded
// and its compiled manifest is checked against plugin.toml ('provides' lives only in
// plugin.toml); failures remove the participant record.
void EngineKernel::loadNativePluginLibraries(std::string &report)
{
    for (const DiscoveredPluginPackage &package : pendingNativePluginPackages_)
    {
        const PluginManifest &pluginManifest = package.manifest;
        NativePluginLoad      load;
        // The digest the trust gate computed at discovery time; empty when
        // no advisory was recorded (then no re-verification is possible,
        // matching the module path's empty-digest behaviour).
        const ParticipantTrustAdvisory *advisory
            = trustGate_->advisoryFor(pluginManifest.id, ParticipantKind::NativePlugin);
        if (!loadNativePluginEntry(package, advisory != nullptr ? advisory->sha256 : std::string{}, load, report))
        {
            auto recordIt = std::find_if(records_.begin(),
                records_.end(),
                [&pluginManifest](const ParticipantRecord &candidate)
                {
                    return candidate.name == pluginManifest.id
                        && candidate.manifest.kind == ParticipantKind::NativePlugin;
                });
            if (recordIt != records_.end())
            {
                records_.erase(recordIt);
            }
            dropPluginSceneClaim(pluginManifest.id);
            continue;
        }
        auto recordIt = std::find_if(records_.begin(),
            records_.end(),
            [&pluginManifest](const ParticipantRecord &candidate)
            {
                return candidate.name == pluginManifest.id
                    && candidate.manifest.kind == ParticipantKind::NativePlugin;
            });
        if (recordIt == records_.end())
        {
            report
                += "- native plugin '" + pluginManifest.id + "' lost its participant record; the package is dropped.\n";
            load.entryTable->destroyPlugin(load.pluginInstance);
            dropPluginSceneClaim(pluginManifest.id);
            continue;
        }
        ParticipantRecord        &record           = *recordIt;
        const ParticipantManifest compiledManifest = load.pluginInstance->manifest();
        if (!compiledManifest.providedCapabilities.empty()
            && !detail::sameStringSet(compiledManifest.providedCapabilities, pluginManifest.providedCapabilities))
        {
            report += "- native plugin '" + pluginManifest.id
                    + "' provides different capabilities in its compiled manifest than plugin.toml declares under "
                      "'provides'; declare the provided capabilities in plugin.toml (and only there) so the graph "
                      "and the validate dry run see them.\n";
            load.entryTable->destroyPlugin(load.pluginInstance);
            records_.erase(recordIt);
            dropPluginSceneClaim(pluginManifest.id);
            continue;
        }
        if (compiledManifest.providedCapabilities.empty() && !pluginManifest.providedCapabilities.empty())
        {
            report += "- native plugin '" + pluginManifest.id + "' declares 'provides' in plugin.toml but its compiled "
                    + "manifest provides nothing; rebuild the plugin against this engine.\n";
            load.entryTable->destroyPlugin(load.pluginInstance);
            records_.erase(recordIt);
            dropPluginSceneClaim(pluginManifest.id);
            continue;
        }
        record.library           = std::move(load.library);
        record.pluginEntryTable = load.entryTable;
        record.pluginInstance   = load.pluginInstance;
    }
    pendingNativePluginPackages_.clear();
}

// Finds the constructed module that provides a script plugin's host capability
// (exact or family match); ambiguity needs a [providers] selection, otherwise
// hosting fails.
EngineKernel::ParticipantRecord *EngineKernel::resolveScriptHost(
    const ParticipantRecord &scriptRecord, std::string &report)
{
    const std::string capabilityName = scriptRecord.scriptPlugin.hostCapability;
    const auto        providesHost   = [&capabilityName](const ParticipantRecord &record)
    {
        return record.manifest.kind == ParticipantKind::EngineModule
            && std::any_of(record.manifest.providedCapabilities.begin(),
                record.manifest.providedCapabilities.end(),
                [&capabilityName](const std::string &candidate)
                { return capabilityRequirementSatisfiedBy(capabilityName, candidate); });
    };
    std::vector<ParticipantRecord *> candidates;
    for (ParticipantRecord &record : records_)
    {
        if (record.manifest.kind != ParticipantKind::EngineModule || !record.constructed)
        {
            continue;
        }
        if (providesHost(record))
        {
            candidates.push_back(&record);
        }
    }
    if (candidates.empty())
    {
        report += "- script plugin '" + scriptRecord.name + "' cannot be hosted: no active module provides the '"
                + capabilityName + "' capability it names as its host.\n";
        return nullptr;
    }
    if (candidates.size() > 1)
    {
        const std::vector<DependencyResolver::ProviderSelection> selections = configurationStore_.providerSelections();
        const auto                                               selection  = std::find_if(selections.begin(),
            selections.end(),
            [&capabilityName](const DependencyResolver::ProviderSelection &candidate)
            { return candidate.capabilityName == capabilityName; });
        if (selection != selections.end())
        {
            for (ParticipantRecord *candidate : candidates)
            {
                if (candidate->name == selection->providerName)
                {
                    return candidate;
                }
            }
        }
        std::string names;
        for (const ParticipantRecord *candidate : candidates)
        {
            if (!names.empty())
            {
                names += ", ";
            }
            names += "'" + candidate->name + "'";
        }
        report += "- script plugin '" + scriptRecord.name + "' cannot be hosted: " + std::to_string(candidates.size())
                + " active modules provide the '" + capabilityName + "' capability (" + names
                + "); select one under [providers].\n";
        return nullptr;
    }
    return candidates.front();
}

} // namespace engine
