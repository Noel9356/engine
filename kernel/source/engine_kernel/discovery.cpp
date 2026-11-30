// EngineKernel discovery: permission pass and participant gathering.
//
// gatherParticipants assembles every participant record (the <app>
// context, module libraries, plugin packages), the demand closure picks
// active modules, and the trust gate runs before any native code loads.

#include "capability_provider_index.hpp"
#include "engine_kernel_internal.hpp"
#include "trust_gate.hpp"

#include <engine/kernel/capability_name.hpp>
#include <engine/kernel/dependency_resolver.hpp>
#include <engine/kernel/engine_kernel.hpp>
#include <engine/kernel/participant_manifest.hpp>
#include <engine/kernel/plugin_discovery.hpp>
#include <engine/kernel/plugin_manifest.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdio>
#include <string>
#include <utility>
#include <vector>

namespace engine
{

// Re-applies the configured [permissions].denied list, declares each participant's
// effective permissions (manifest permissions plus capability.<name> for every
// capability) and returns the (participant, permission) pairs that end up denied.
std::vector<std::pair<const EngineKernel::ParticipantRecord *, std::string>> EngineKernel::applyPermissionPass()
{
    std::vector<std::pair<const ParticipantRecord *, std::string>> denied;
    for (const auto &denial : configurationStore_.permissionDenials())
    {
        permissionSystem_.denyPermission(denial.first, denial.second);
    }
    for (const ParticipantRecord &record : records_)
    {
        const std::vector<std::string> grants = detail::effectivePermissions(record.manifest);
        permissionSystem_.declarePermissions(record.name, grants);
        const std::vector<std::string> missing = permissionSystem_.missingPermissions(record.name, grants);
        for (const std::string &permission : missing)
        {
            denied.emplace_back(&record, permission);
        }
    }
    return denied;
}

std::vector<ParticipantManifest> EngineKernel::participantManifests() const
{
    std::vector<ParticipantManifest> manifests;
    manifests.reserve(records_.size());
    for (const ParticipantRecord &record : records_)
    {
        manifests.push_back(record.manifest);
    }
    return manifests;
}

EngineKernel::ParticipantRecord *EngineKernel::findRecord(const std::string &name)
{
    for (ParticipantRecord &candidate : records_)
    {
        if (candidate.name == name)
        {
            return &candidate;
        }
    }
    return nullptr;
}

// Assembles the participant list without constructing anything. With enforceTrust
// false (the validate dry run) no native code runs: modules are declared from
// descriptors only and native plugin libraries stay unloaded.
bool EngineKernel::gatherParticipants(std::string &report, bool enforceTrust)
{
    if (participantsGathered)
    {
        return true;
    }

    // A re-gather tears down any previous assembly first - but only one that
    // actually assembled participants: records_ holds the live instances
    // (and, through them, every loaded library), so an empty records_ means
    // nothing was constructed and the gather state is safe to rebuild in
    // place. moduleLibraries_ may still describe (or even hold) libraries
    // from a validate pass or a failed construct; loadModuleLibraries()
    // clears and re-scans it below, which is also what releases any still-
    // mapped .so files (records_ is empty, so no instance references them).
    // Guarding on moduleLibraries_ instead would run a full stop() - killing
    // the scheduler and the bus channels - in the middle of the construct
    // phase, exactly what construct()'s gather-state reset avoids.
    if (!records_.empty())
    {
        stop();
    }

    // Grants from a previous gather must not carry over: manifests can
    // change between gathers (a validate pass followed by construct, a
    // retried construct after a failure), and a same-named participant
    // whose new manifest declares less would silently keep the old grants.
    // applyPermissionPass re-declares every current participant below, and
    // the application record re-grants itself right after.
    permissionSystem_.clearDeclarations();

    if (!applicationRequiredCapabilities.empty())
    {
        ParticipantRecord applicationRecord{
            .name     = detail::appContextName(),
            .manifest = ParticipantManifest{
                .name                 = detail::appContextName(),
                .kind                 = ParticipantKind::Application,
                .requiredCapabilities = applicationRequiredCapabilities}};
        records_.push_back(std::move(applicationRecord));
        permissionSystem_.grantAllPermissions(detail::appContextName());
    }

    trustGate_->clearAdvisories();

    loadModuleLibraries(startupWarnings_);

    gatherPluginPackages(startupWarnings_);

    resolveUndescribedModuleLibraries(report, enforceTrust);

    computeDemandClosure();

    for (const ModuleLibraryRecord &module : moduleLibraries_)
    {
        if (module.active)
        {
            trustGate_->appendModuleRiskWarning(module, startupWarnings_);
        }
    }

    if (!trustGate_->evaluate(report, enforceTrust, startupWarnings_, configurationStore_))
    {
        return false;
    }

    if (enforceTrust)
    {
        loadNativePluginLibraries(startupWarnings_);
        nativePluginLibrariesLoaded_ = true;
        if (!instantiateActiveModules(report))
        {
            return false;
        }
    }
    else
    {
        appendDeclaredModuleRecords();
    }

    // Duplicate participant names would alias in the graph and on the bus_; refuse the run.
    for (std::size_t outer = 0; outer < records_.size(); ++outer)
    {
        for (std::size_t inner = outer + 1; inner < records_.size(); ++inner)
        {
            if (records_[outer].name == records_[inner].name)
            {
                report += "- participant name '" + records_[outer].name
                        + "' is declared twice (a plugin id and a module name, or two plugins sharing an id); "
                          "participant names must be unique across the whole assembly.\n";
                return false;
            }
        }
    }

    participantsGathered = true;
    return true;
}

// Scans the plugins directories for plugin.toml packages, applies the active plugin set and
// turns each package into a ParticipantRecord; native libraries wait in
// pendingNativePluginPackages_ until the trust gate passes.
void EngineKernel::gatherPluginPackages(std::string &report)
{
    pluginSceneClaims.clear();
    pluginDefaultsFiles.clear();
    pendingNativePluginPackages_.clear();
    nativePluginLibrariesLoaded_ = false;

    std::vector<std::filesystem::path> scanRoots;
    if (!explicitPluginsDirectory.empty() || !explicitExtraPluginsDirectories.empty())
    {
        if (!explicitPluginsDirectory.empty())
        {
            scanRoots.push_back(detail::resolveAgainstExecutableDirectory(explicitPluginsDirectory));
        }
        for (const std::filesystem::path &extraDirectory : explicitExtraPluginsDirectories)
        {
            scanRoots.push_back(detail::resolveAgainstExecutableDirectory(extraDirectory));
        }
    }
    else
    {
        scanRoots.push_back(detail::resolveAgainstExecutableDirectory(configurationStore_.pluginsDirectory()));
        for (const std::string &extraDirectory : configurationStore_.extraPluginsDirectories())
        {
            scanRoots.push_back(detail::resolveAgainstExecutableDirectory(extraDirectory));
        }
    }

    std::map<std::string, std::filesystem::path> discoveredPackageRoots;
    std::vector<DiscoveredPluginPackage>        packages;
    for (const std::filesystem::path &scanRoot : scanRoots)
    {
        for (DiscoveredPluginPackage &package :
            discoverPluginPackages(scanRoot, configurationStore_.disabledPlugins(), report))
        {
            const auto previouslySeen = discoveredPackageRoots.find(package.manifest.id);
            if (previouslySeen != discoveredPackageRoots.end())
            {
                report += "- plugin '" + package.manifest.id + "' appears in more than one plugins directory ('"
                        + previouslySeen->second.string() + "' and '" + scanRoot.string()
                        + "'); plugin ids are unique across every scanned directory and the later package is "
                          "dropped.\n";
                continue;
            }
            discoveredPackageRoots.emplace(package.manifest.id, scanRoot);
            packages.push_back(std::move(package));
        }
    }

    // An explicit app set wins over [engine].active_plugins; no set at all means every
    // discovered plugin activates.
    std::optional<std::vector<std::string>> activeSet = applicationActivePlugins;
    if (!activeSet)
    {
        activeSet = configurationStore_.activePlugins();
    }
    if (activeSet)
    {
        std::vector<DiscoveredPluginPackage> activated;
        for (DiscoveredPluginPackage &package : packages)
        {
            if (std::find(activeSet->begin(), activeSet->end(), package.manifest.id) == activeSet->end())
            {
                report += "- plugin '" + package.manifest.id
                        + "' was not activated: it is not in the app's active plugin set.\n";
                continue;
            }
            activated.push_back(std::move(package));
        }
        packages = std::move(activated);
    }

    for (const DiscoveredPluginPackage &package : packages)
    {
        const PluginManifest &pluginManifest = package.manifest;

        // Plugin-shipped defaults merge right here (PluginDefaults layer, fill-only).
        if (!package.defaultsFile.empty())
        {
            std::string defaultsError;
            if (!configurationStore_.mergeDefaultsFile(package.defaultsFile,
                    ConfigProvenance::Layer::PluginDefaults,
                    pluginManifest.directory.filename().string(),
                    defaultsError))
            {
                report += "- " + defaultsError + "\n";
                continue;
            }

            pluginDefaultsFiles.emplace_back(package.defaultsFile, pluginManifest.directory.filename().string());
        }

        // Scene claims belong to participating packages only, so the claim is
        // registered after the defaults merge: a package whose shipped
        // defaults were refused is dropped from the run and must not
        // contribute a world.
        if (!package.sceneFile.empty())
        {
            pluginSceneClaims.push_back(
                PluginSceneClaim{.sceneFile = package.sceneFile, .ownerId = pluginManifest.id});
        }

        if (pluginManifest.isNative())
        {
            ParticipantRecord record{
                .name     = pluginManifest.id,
                .manifest = detail::manifestFromPluginManifest(pluginManifest, ParticipantKind::NativePlugin)};
            trustGate_->appendPluginRiskWarning(pluginManifest, true, startupWarnings_);
            pendingNativePluginPackages_.push_back(package);
            records_.push_back(std::move(record));
        }
        else
        {
            ParticipantRecord record{
                .name      = pluginManifest.id,
                .manifest  = detail::manifestFromPluginManifest(pluginManifest, ParticipantKind::ScriptPlugin),
                .scriptPlugin = ScriptPluginDescription{
                    .pluginId                = pluginManifest.id,
                    .scriptPath           = pluginManifest.directory / pluginManifest.entry,
                    .hostCapability       = pluginManifest.hostCapability,
                    .declaredCapabilities = pluginManifest.capabilities,
                    .declaredPermissions  = pluginManifest.permissions,
                    .version              = pluginManifest.version}};
            trustGate_->appendPluginRiskWarning(pluginManifest, false, startupWarnings_);
            records_.push_back(std::move(record));
        }
    }
}

// Fixpoint over demanded capabilities: seed with every participant's required
// capabilities, then let each newly demanded capability activate its providing
// modules and queue those modules' own requirements.
void EngineKernel::computeDemandClosure()
{
    CapabilityProviderIndex &index = *capabilityProviderIndex_;
    index.resetDemandedCapabilities();
    for (ModuleLibraryRecord &module : moduleLibraries_)
    {
        module.active = false;
    }

    const std::vector<DependencyResolver::ProviderSelection> selections = configurationStore_.providerSelections();

    std::vector<std::string> worklist;
    for (const ParticipantRecord &record : records_)
    {
        for (const std::string &capabilityName : record.manifest.requiredCapabilities)
        {
            worklist.push_back(capabilityName);
        }
    }

    const auto providesCapability = [](const std::string &requirement, const auto &provided)
    {
        return std::any_of(provided.begin(),
            provided.end(),
            [&requirement](const std::string &candidate)
            { return capabilityRequirementSatisfiedBy(requirement, candidate); });
    };

    while (!worklist.empty())
    {
        const std::string capabilityName = std::move(worklist.back());
        worklist.pop_back();
        if (!index.demandCapability(capabilityName))
        {
            continue;
        }

        std::vector<std::string> providerNames;
        for (ModuleLibraryRecord &module : moduleLibraries_)
        {
            if (providesCapability(capabilityName, module.descriptor.providedCapabilities))
            {
                providerNames.push_back(module.descriptor.name);
            }
        }
        for (const ParticipantRecord &record : records_)
        {
            if (providesCapability(capabilityName, record.manifest.providedCapabilities))
            {
                providerNames.push_back(record.name);
            }
        }
        // Several providers: a matching [providers] selection narrows to one; without a
        // selection all stay (the resolver reports the ambiguity later).
        if (providerNames.size() > 1)
        {
            const auto selection = std::find_if(selections.begin(),
                selections.end(),
                [&capabilityName](const DependencyResolver::ProviderSelection &candidate)
                { return candidate.capabilityName == capabilityName; });
            if (selection != selections.end())
            {
                const bool selectionMatches
                    = std::find(providerNames.begin(), providerNames.end(), selection->providerName)
                   != providerNames.end();
                if (selectionMatches)
                {
                    providerNames.assign(1, selection->providerName);
                }
            }
        }

        for (const std::string &providerName : providerNames)
        {
            for (ModuleLibraryRecord &module : moduleLibraries_)
            {
                if (module.descriptor.name != providerName || module.active)
                {
                    continue;
                }
                module.active = true;

                // The concrete provided names are demanded too (a family match may need one).
                for (const std::string &providedName : module.descriptor.providedCapabilities)
                {
                    if (capabilityRequirementSatisfiedBy(capabilityName, providedName))
                    {
                        index.demandCapability(providedName);
                    }
                }
                for (const std::string &requiredName : module.descriptor.requiredCapabilities)
                {
                    worklist.push_back(requiredName);
                }
            }
        }
    }
}

} // namespace engine
