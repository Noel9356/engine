// module.toml loader: the data descriptor shipped beside a module library.
//
// A manifest lets the kernel identify a module without executing its code
// (no trust decision needed); its descriptor must match what the library's
// entry table reports.

#pragma once

#include <engine/kernel/module_api.hpp>
#include <engine/kernel/module_descriptor.hpp>

#include <cstdint>
#include <filesystem>
#include <string>
#include <vector>

namespace engine
{

// Parsed module.toml; abi must equal engineModuleAbiVersion.
struct ModuleManifest
{
    ModuleDescriptor descriptor;

    // Optional: names the .so this manifest describes (empty = the only
    // library in the directory).
    std::string library;

    std::uint32_t abi = engineModuleAbiVersion;

    // The configuration keys the module recognizes ('<section>.<dotted path>'
    // of bare key segments, optionally 'section.*' for a whole section). The
    // kernel feeds them into the unknown-key validation so the configuration
    // the host hands the module can be checked against what it declares.
    std::vector<std::string> configKeys;
};

class ModuleManifestLoader final
{
public:
    static constexpr const char *manifestFileName = "module.toml";

    // Returns false with a human-readable errorMessage on any problem.
    bool loadFromFile(
        const std::filesystem::path &manifestPath, ModuleManifest &outManifest, std::string &errorMessage) const;
};

} // namespace engine

