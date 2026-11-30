// Translates window::WindowEvent into InputEvent(s) and feeds them to a
// DeviceStateRegistry. Unrelated window events are accepted and ignored so
// callers can drain an entire window queue through one call.
//
// Key/mouse events are routed to keyboardMouseDevice, gamepad events to
// gamepadDeviceIdBase | GLFW joystick id, and touch events to
// touchDeviceIdBase | native touch device id. A FocusLost event additionally
// clears touch contacts on every touch-surface device so a host that misses
// touch-end callbacks cannot leave stuck touches.

#pragma once

#include "device_state.hpp"

#include <engine/input_actions/capabilities.hpp>
#include <engine/window/capabilities.hpp>

namespace engine::input_actions
{
namespace internal
{

// Client-area extent of the window the event came from; zero dimensions mean
// "unknown" and disable coordinate normalization.
struct WindowExtent
{
    std::uint32_t width  = 0;
    std::uint32_t height = 0;
};

// Forwards one WindowEvent into the device registry. Returns true unless the
// event itself is malformed (null pointers, invalid handle, oversized touch
// device id). Unrelated window events return true and are ignored; key events
// for keys the window module does not map (Key::Unknown) are likewise ignored
// rather than reported as malformed. When `extent` carries a nonzero size,
// MousePosition coordinates are normalized to [0, 1] against it.
bool feedWindowEvent(DeviceStateRegistry &devices, window::WindowHandle windowHandle, const window::WindowEvent &event,
    const WindowExtent &extent);

} // namespace internal
} // namespace engine::input_actions

