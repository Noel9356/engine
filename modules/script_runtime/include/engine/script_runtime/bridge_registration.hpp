// Shared registration helper for the modules' script_runtime Lua bridges.
//
// Every optional module installs its native functions through the same loop
// (one registerNativeFunction call per named entry, same failure convention).
// This header gives that loop one implementation: a module declares its
// functions as a table of NamedFunction entries and registers the whole table
// with one call from its runtime initializer.

#pragma once

#include <engine/script_runtime/capabilities.hpp>

#include <span>

namespace engine::script_runtime
{
namespace bridge
{

// One native function bridge entry: the global function name the script calls
// (a dotted path places the function inside namespace tables) and the callback
// invoked when it is called.
struct NamedFunction
{
    const char           *name     = nullptr;
    ScriptNativeFunction  function = nullptr;
};

// Registers `functions` on `runtime` through `capability`, passing `userData`
// to every callback. Returns false when the capability is unusable, an entry
// is malformed, or a registration fails; the functions registered before the
// failure stay in place, and the runtime owner's standard response (dropping
// the runtime) removes them with it.
inline bool registerNamedFunctions(ScriptRuntimeCapability &capability, ScriptRuntimeHandle runtime,
    std::span<const NamedFunction> functions, void *userData) noexcept
{
    if (capability.abi != scriptRuntimeCapabilityAbi || capability.registerNativeFunction == nullptr)
        return false;
    for (const NamedFunction &entry : functions)
    {
        if (entry.name == nullptr || entry.name[0] == '\0' || entry.function == nullptr)
            return false;
        if (!capability.registerNativeFunction(capability.self, runtime, entry.name, entry.function, userData))
            return false;
    }
    return true;
}

} // namespace bridge
} // namespace engine::script_runtime
