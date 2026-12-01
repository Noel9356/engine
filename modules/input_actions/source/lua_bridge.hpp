#pragma once

#include <engine/input_actions/capabilities.hpp>
#include <engine/script_runtime/capabilities.hpp>

#include <mutex>

namespace engine::input_actions
{

// Bridge state shared with script_runtime: the runtime capability, the
// module's own capability pointer, and the mutex guarding both. stop() nulls
// `inputActions` under apiMutex before clearing module state, and every
// bridge call takes the mutex for its duration (InputActionsApiScope in
// lua_bridge.cpp).
struct InputActionsLuaBridgeContext
{
    script_runtime::ScriptRuntimeCapability *scriptRuntime = nullptr;
    InputActionsCapability *inputActions = nullptr;
    std::mutex apiMutex;
};

bool initializeInputActionsLuaRuntime(
    void *userData, script_runtime::ScriptRuntimeHandle runtime) noexcept;

} // namespace engine::input_actions
