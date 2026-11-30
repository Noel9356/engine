#include <engine/input_actions/capabilities.hpp>
#include <engine/script_runtime/bridge_registration.hpp>
#include <engine/script_runtime/capabilities.hpp>
#include "lua_bridge.hpp"

#include <engine/script_runtime/native_values.hpp>

#include <cstdint>
#include <mutex>
#include <string>
#include <string_view>
#include <vector>

namespace engine::input_actions
{
namespace
{
using script_runtime::ScriptNativeFunction;
using script_runtime::ScriptRuntimeHandle;
using script_runtime::ScriptValue;
using script_runtime::ScriptValueType;
using script_runtime::native::boolean;
using script_runtime::native::floatValue;
using script_runtime::native::int32Value;
using script_runtime::native::resultBoolean;
using script_runtime::native::resultNil;
using script_runtime::native::resultNumber;
using script_runtime::native::stringValue;
using script_runtime::native::uint32Value;
using Bridge = InputActionsLuaBridgeContext;

// One (Lua name, enum value) row. The parse helpers and the binding
// serializer share the control table, so the Lua-facing names cannot drift
// apart between "bind_action" and "binding_at".
template <typename Enum>
struct NamedValue
{
    std::string_view name;
    Enum             value;
};

template <typename Enum, std::size_t Size>
bool parseNamed(const NamedValue<Enum> (&table)[Size], std::string_view value, Enum &out)
{
    for (const NamedValue<Enum> &row : table)
    {
        if (row.name == value)
        {
            out = row.value;
            return true;
        }
    }
    return false;
}

constexpr NamedValue<InputActionType> actionTypes[] = {
    {"button", InputActionType::Button},
    {"axis1d", InputActionType::Axis1D},
    {"axis2d", InputActionType::Axis2D},
};

constexpr NamedValue<InputActionCombineMode> combineModes[] = {
    {"sum", InputActionCombineMode::Sum},
    {"maximum", InputActionCombineMode::MaximumMagnitude},
    {"last", InputActionCombineMode::LastNonZero},
};

constexpr NamedValue<InputControlKind> controlKinds[] = {
    {"key", InputControlKind::Key},
    {"mouse_button", InputControlKind::MouseButton},
    {"gamepad_button", InputControlKind::GamepadButton},
    {"gamepad_axis", InputControlKind::GamepadAxis},
    {"mouse_delta_x", InputControlKind::MouseDeltaX},
    {"mouse_delta_y", InputControlKind::MouseDeltaY},
    {"mouse_wheel_x", InputControlKind::MouseWheelX},
    {"mouse_wheel_y", InputControlKind::MouseWheelY},
    {"touch_contact", InputControlKind::TouchContact},
    {"touch_position_x", InputControlKind::TouchPositionX},
    {"touch_position_y", InputControlKind::TouchPositionY},
    {"touch_delta_x", InputControlKind::TouchDeltaX},
    {"touch_delta_y", InputControlKind::TouchDeltaY},
    {"touch_pressure", InputControlKind::TouchPressure},
    {"mouse_position_x", InputControlKind::MousePositionX},
    {"mouse_position_y", InputControlKind::MousePositionY},
};

constexpr NamedValue<InputEventKind> eventKinds[] = {
    {"key", InputEventKind::Key},
    {"mouse_button", InputEventKind::MouseButton},
    {"gamepad_button", InputEventKind::GamepadButton},
    {"gamepad_axis", InputEventKind::GamepadAxis},
    {"mouse_delta", InputEventKind::MouseDelta},
    {"mouse_wheel", InputEventKind::MouseWheel},
    {"focus_lost", InputEventKind::FocusLost},
    {"touch_began", InputEventKind::TouchBegan},
    {"touch_moved", InputEventKind::TouchMoved},
    {"touch_ended", InputEventKind::TouchEnded},
    {"touch_cancelled", InputEventKind::TouchCancelled},
    {"mouse_position", InputEventKind::MousePosition},
};

bool parseActionType(std::string_view value, InputActionType &out)
{
    return parseNamed(actionTypes, value, out);
}

bool parseCombineMode(std::string_view value, InputActionCombineMode &out)
{
    return parseNamed(combineModes, value, out);
}

bool parseControl(std::string_view value, InputControlKind &out)
{
    return parseNamed(controlKinds, value, out);
}

bool parseEventKind(std::string_view value, InputEventKind &out)
{
    return parseNamed(eventKinds, value, out);
}

// Reverse lookup for binding_at: the Lua-facing name of a control kind, empty
// when the kind has no row (unreachable for values bindAction accepted, kept
// as a bounds guard).
std::string_view controlName(InputControlKind control)
{
    for (const NamedValue<InputControlKind> &row : controlKinds)
    {
        if (row.value == control)
        {
            return row.name;
        }
    }
    return {};
}

bool createContext(void *userData, const ScriptValue *args, std::uint32_t count, ScriptValue *results,
    std::uint32_t capacity, std::uint32_t *outCount)
{
    auto &bridge = *static_cast<Bridge *>(userData);
    std::lock_guard lock(bridge.apiMutex);
    if (bridge.inputActions == nullptr)
        return false;
    std::string_view name;
    std::int32_t priority = 0;
    bool enabled = true;
    bool consume = false;
    if (count != 4 || capacity < 1 || !stringValue(args, count, 0, name)
        || !int32Value(args, count, 1, priority) || !boolean(args, count, 2, enabled)
        || !boolean(args, count, 3, consume))
        return false;
    std::string nameStorage(name);
    InputContextDescription description{};
    description.name = nameStorage.c_str();
    description.priority = priority;
    description.enabled = enabled;
    description.consumeWhenActive = consume;
    const InputContextHandle handle
        = bridge.inputActions->createContext(bridge.inputActions->self, &description);
    if (handle == invalidInputContext) resultNil(results, 0);
    else resultNumber(results, 0, handle);
    *outCount = 1;
    return true;
}

bool destroyContext(void *userData, const ScriptValue *args, std::uint32_t count, ScriptValue *,
    std::uint32_t, std::uint32_t *outCount)
{
    auto &bridge = *static_cast<Bridge *>(userData);
    std::lock_guard lock(bridge.apiMutex);
    if (bridge.inputActions == nullptr)
        return false;
    std::uint32_t handle = 0;
    if (count != 1 || !uint32Value(args, count, 0, handle))
        return false;
    bridge.inputActions->destroyContext(bridge.inputActions->self, handle);
    *outCount = 0;
    return true;
}

bool setContextEnabled(void *userData, const ScriptValue *args, std::uint32_t count, ScriptValue *results,
    std::uint32_t capacity, std::uint32_t *outCount)
{
    auto &bridge = *static_cast<Bridge *>(userData);
    std::lock_guard lock(bridge.apiMutex);
    if (bridge.inputActions == nullptr)
        return false;
    std::uint32_t handle = 0;
    bool enabled = false;
    if (count != 2 || capacity < 1 || !uint32Value(args, count, 0, handle)
        || !boolean(args, count, 1, enabled))
        return false;
    resultBoolean(results, 0, bridge.inputActions->setContextEnabled(bridge.inputActions->self, handle, enabled));
    *outCount = 1;
    return true;
}

bool createAction(void *userData, const ScriptValue *args, std::uint32_t count, ScriptValue *results,
    std::uint32_t capacity, std::uint32_t *outCount)
{
    auto &bridge = *static_cast<Bridge *>(userData);
    std::lock_guard lock(bridge.apiMutex);
    if (bridge.inputActions == nullptr)
        return false;
    std::uint32_t context = 0;
    std::string_view name;
    std::string_view typeName;
    std::string_view combineName;
    float threshold = 0.5f;
    float smoothing = 0.0f;
    if (count != 6 || capacity < 1 || !uint32Value(args, count, 0, context)
        || !stringValue(args, count, 1, name) || !stringValue(args, count, 2, typeName)
        || !floatValue(args, count, 3, threshold) || !stringValue(args, count, 4, combineName)
        || !floatValue(args, count, 5, smoothing))
        return false;
    InputActionDescription description{};
    std::string nameStorage(name);
    description.name = nameStorage.c_str();
    if (!parseActionType(typeName, description.type) || !parseCombineMode(combineName, description.combineMode))
        return false;
    description.activationThreshold = threshold;
    description.smoothingSeconds = smoothing;
    const InputActionHandle handle
        = bridge.inputActions->createAction(bridge.inputActions->self, context, &description);
    if (handle == invalidInputAction) resultNil(results, 0);
    else resultNumber(results, 0, handle);
    *outCount = 1;
    return true;
}

bool removeAction(void *userData, const ScriptValue *args, std::uint32_t count, ScriptValue *results,
    std::uint32_t capacity, std::uint32_t *outCount)
{
    auto &bridge = *static_cast<Bridge *>(userData);
    std::lock_guard lock(bridge.apiMutex);
    if (bridge.inputActions == nullptr)
        return false;
    std::uint32_t context = 0;
    std::uint32_t action = 0;
    if (count != 2 || capacity < 1 || !uint32Value(args, count, 0, context)
        || !uint32Value(args, count, 1, action))
        return false;
    resultBoolean(results, 0, bridge.inputActions->removeAction(bridge.inputActions->self, context, action));
    *outCount = 1;
    return true;
}

bool bindAction(void *userData, const ScriptValue *args, std::uint32_t count, ScriptValue *results,
    std::uint32_t capacity, std::uint32_t *outCount)
{
    auto &bridge = *static_cast<Bridge *>(userData);
    std::lock_guard lock(bridge.apiMutex);
    if (bridge.inputActions == nullptr)
        return false;
    std::uint32_t context = 0;
    std::uint32_t action = 0;
    std::string_view control;
    InputBinding binding{};
    if (count != 10 || capacity < 1 || !uint32Value(args, count, 0, context)
        || !uint32Value(args, count, 1, action) || !stringValue(args, count, 2, control)
        || !uint32Value(args, count, 3, binding.device) || !uint32Value(args, count, 4, binding.code)
        || !uint32Value(args, count, 5, binding.component) || !floatValue(args, count, 6, binding.scale)
        || !floatValue(args, count, 7, binding.deadzone) || !floatValue(args, count, 8, binding.responseExponent)
        || !boolean(args, count, 9, binding.invert) || !parseControl(control, binding.control))
        return false;
    resultBoolean(results, 0, bridge.inputActions->bindAction(bridge.inputActions->self, context, action, &binding));
    *outCount = 1;
    return true;
}

bool clearBindings(void *userData, const ScriptValue *args, std::uint32_t count, ScriptValue *results,
    std::uint32_t capacity, std::uint32_t *outCount)
{
    auto &bridge = *static_cast<Bridge *>(userData);
    std::lock_guard lock(bridge.apiMutex);
    if (bridge.inputActions == nullptr)
        return false;
    std::uint32_t context = 0;
    std::uint32_t action = 0;
    if (count != 2 || capacity < 1 || !uint32Value(args, count, 0, context)
        || !uint32Value(args, count, 1, action))
        return false;
    resultBoolean(results, 0, bridge.inputActions->clearBindings(bridge.inputActions->self, context, action));
    *outCount = 1;
    return true;
}

bool removeBinding(void *userData, const ScriptValue *args, std::uint32_t count, ScriptValue *results,
    std::uint32_t capacity, std::uint32_t *outCount)
{
    auto &bridge = *static_cast<Bridge *>(userData);
    std::lock_guard lock(bridge.apiMutex);
    if (bridge.inputActions == nullptr)
        return false;
    std::uint32_t context = 0;
    std::uint32_t action = 0;
    std::uint32_t index = 0;
    if (count != 3 || capacity < 1 || !uint32Value(args, count, 0, context)
        || !uint32Value(args, count, 1, action) || !uint32Value(args, count, 2, index))
        return false;
    resultBoolean(results, 0,
        bridge.inputActions->removeBinding(bridge.inputActions->self, context, action, index));
    *outCount = 1;
    return true;
}

bool bindingCount(void *userData, const ScriptValue *args, std::uint32_t count, ScriptValue *results,
    std::uint32_t capacity, std::uint32_t *outCount)
{
    auto &bridge = *static_cast<Bridge *>(userData);
    std::lock_guard lock(bridge.apiMutex);
    if (bridge.inputActions == nullptr)
        return false;
    std::uint32_t context = 0;
    std::uint32_t action = 0;
    if (count != 2 || capacity < 1 || !uint32Value(args, count, 0, context)
        || !uint32Value(args, count, 1, action))
        return false;
    resultNumber(results, 0,
        bridge.inputActions->bindingCount(bridge.inputActions->self, context, action));
    *outCount = 1;
    return true;
}

bool bindingAt(void *userData, const ScriptValue *args, std::uint32_t count, ScriptValue *results,
    std::uint32_t capacity, std::uint32_t *outCount)
{
    auto &bridge = *static_cast<Bridge *>(userData);
    std::lock_guard lock(bridge.apiMutex);
    if (bridge.inputActions == nullptr)
        return false;
    std::uint32_t context = 0;
    std::uint32_t action = 0;
    std::uint32_t index = 0;
    if (count != 3 || capacity < 8 || !uint32Value(args, count, 0, context)
        || !uint32Value(args, count, 1, action) || !uint32Value(args, count, 2, index))
        return false;
    const std::uint32_t bindingCount
        = bridge.inputActions->bindingCount(bridge.inputActions->self, context, action);
    if (index >= bindingCount)
    {
        resultNil(results, 0);
        *outCount = 1;
        return true;
    }
    std::vector<InputBinding> bindings(bindingCount);
    std::uint32_t required = 0;
    if (!bridge.inputActions->copyBindings(
            bridge.inputActions->self, context, action, bindings.data(), bindingCount, &required)
        || index >= required)
        return false;
    const std::string_view control = controlName(bindings[index].control);
    if (control.empty())
        return false;
    const InputBinding &binding = bindings[index];
    results[0].type = ScriptValueType::String;
    results[0].stringData = control.data();
    results[0].stringSize = static_cast<std::uint32_t>(control.size());
    resultNumber(results, 1, binding.device);
    resultNumber(results, 2, binding.code);
    resultNumber(results, 3, binding.component);
    resultNumber(results, 4, binding.scale);
    resultNumber(results, 5, binding.deadzone);
    resultNumber(results, 6, binding.responseExponent);
    resultBoolean(results, 7, binding.invert);
    *outCount = 8;
    return true;
}

bool feedEvent(void *userData, const ScriptValue *args, std::uint32_t count, ScriptValue *results,
    std::uint32_t capacity, std::uint32_t *outCount)
{
    auto &bridge = *static_cast<Bridge *>(userData);
    std::lock_guard lock(bridge.apiMutex);
    if (bridge.inputActions == nullptr)
        return false;
    std::string_view kindName;
    InputEvent event{};
    if ((count != 6 && count != 7) || capacity < 1 || !stringValue(args, count, 0, kindName)
        || !uint32Value(args, count, 1, event.device) || !uint32Value(args, count, 2, event.code)
        || !floatValue(args, count, 3, event.value) || !floatValue(args, count, 4, event.secondaryValue)
        || !boolean(args, count, 5, event.down) || (count == 7 && !floatValue(args, count, 6, event.tertiaryValue))
        || !parseEventKind(kindName, event.kind))
        return false;
    resultBoolean(results, 0, bridge.inputActions->feedEvent(bridge.inputActions->self, &event));
    *outCount = 1;
    return true;
}

bool advanceFrame(void *userData, const ScriptValue *args, std::uint32_t count, ScriptValue *,
    std::uint32_t, std::uint32_t *outCount)
{
    auto &bridge = *static_cast<Bridge *>(userData);
    std::lock_guard lock(bridge.apiMutex);
    if (bridge.inputActions == nullptr)
        return false;
    float deltaSeconds = 0.0f;
    if (count != 1 || !floatValue(args, count, 0, deltaSeconds))
        return false;
    bridge.inputActions->advanceFrame(bridge.inputActions->self, deltaSeconds);
    *outCount = 0;
    return true;
}

bool actionState(void *userData, const ScriptValue *args, std::uint32_t count, ScriptValue *results,
    std::uint32_t capacity, std::uint32_t *outCount)
{
    auto &bridge = *static_cast<Bridge *>(userData);
    std::lock_guard lock(bridge.apiMutex);
    if (bridge.inputActions == nullptr)
        return false;
    std::uint32_t context = 0;
    std::uint32_t action = 0;
    if (count != 2 || capacity < 5 || !uint32Value(args, count, 0, context)
        || !uint32Value(args, count, 1, action))
        return false;
    InputActionState state{};
    if (!bridge.inputActions->actionState(bridge.inputActions->self, context, action, &state))
    {
        resultNil(results, 0);
        *outCount = 1;
        return true;
    }
    resultNumber(results, 0, state.value[0]);
    resultNumber(results, 1, state.value[1]);
    resultBoolean(results, 2, state.down);
    resultBoolean(results, 3, state.pressed);
    resultBoolean(results, 4, state.released);
    *outCount = 5;
    return true;
}

bool resetDevice(void *userData, const ScriptValue *args, std::uint32_t count, ScriptValue *,
    std::uint32_t, std::uint32_t *outCount)
{
    auto &bridge = *static_cast<Bridge *>(userData);
    std::lock_guard lock(bridge.apiMutex);
    if (bridge.inputActions == nullptr)
        return false;
    std::uint32_t device = 0;
    if (count != 1 || !uint32Value(args, count, 0, device))
        return false;
    bridge.inputActions->resetDeviceState(bridge.inputActions->self, device);
    *outCount = 0;
    return true;
}


constexpr script_runtime::bridge::NamedFunction bindings[] = {
    {"input_actions.create_context", createContext},
    {"input_actions.destroy_context", destroyContext},
    {"input_actions.set_context_enabled", setContextEnabled},
    {"input_actions.create_action", createAction},
    {"input_actions.remove_action", removeAction},
    {"input_actions.bind_action", bindAction},
    {"input_actions.clear_bindings", clearBindings},
    {"input_actions.remove_binding", removeBinding},
    {"input_actions.binding_count", bindingCount},
    {"input_actions.binding_at", bindingAt},
    {"input_actions.feed_event", feedEvent},
    {"input_actions.advance_frame", advanceFrame},
    {"input_actions.action_state", actionState},
    {"input_actions.reset_device", resetDevice},
};
} // namespace

bool initializeInputActionsLuaRuntime(void *userData, ScriptRuntimeHandle runtime) noexcept
{
    auto *context = static_cast<InputActionsLuaBridgeContext *>(userData);
    if (context == nullptr)
        return false;
    // The module's stop() nulls scriptRuntime/inputActions under apiMutex;
    // read them under the same mutex so a concurrent stop cannot race this
    // initializer (script_runtime invokes initializers outside its own locks,
    // so this is the only serialization point).
    std::lock_guard lock(context->apiMutex);
    if (context->scriptRuntime == nullptr || context->inputActions == nullptr)
        return false;
    try
    {
        return script_runtime::bridge::registerNamedFunctions(
            *context->scriptRuntime, runtime, bindings, context);
    }
    catch (...)
    {
        return false;
    }
}
} // namespace engine::input_actions
