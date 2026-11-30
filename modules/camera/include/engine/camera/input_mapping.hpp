// Public input-mapping helpers of the camera module.
//
// The camera is driven by abstract CameraInputState values; the raw keyboard
// vocabulary behind those axes lives in the [camera] *_key configuration keys.
// This header is the single interpretation of that vocabulary: it pairs the
// key set with the axes they feed (CameraKeyBindings), maps held keys onto an
// input sample (sampleKeyboardInput), and loads the configured bindings for a
// host (loadCameraKeyBindings). Hosts that build CameraInputState from a
// window - the demos, for example - route their keys through here so the
// configuration keys have one meaning everywhere.

#pragma once

#include <engine/camera/capabilities.hpp>
#include <engine/kernel/participant_interface.hpp>
#include <engine/window/capabilities.hpp>
#include <engine/window/key_names.hpp>

#include <cstdint>
#include <cstdio>
#include <optional>
#include <string>

namespace engine
{
namespace camera
{

// The keyboard bindings behind CameraInputState's axes; the defaults are the
// shipped [camera] *_key values in config.toml. A Key::Unknown entry disables
// its axis (the key never counts as held).
struct CameraKeyBindings
{
    window::Key moveForward  = window::Key::W;
    window::Key moveBackward = window::Key::S;
    window::Key moveLeft     = window::Key::A;
    window::Key moveRight    = window::Key::D;
    window::Key moveUp       = window::Key::Space;
    window::Key moveDown     = window::Key::LeftControl;
    window::Key lookUp       = window::Key::Up;
    window::Key lookDown     = window::Key::Down;
    window::Key lookLeft     = window::Key::Left;
    window::Key lookRight    = window::Key::Right;
    window::Key orbitZoomIn  = window::Key::Space;
    window::Key orbitZoomOut = window::Key::LeftControl;
    window::Key sprint       = window::Key::LeftShift;
};

// Maps held keys onto a CameraInputState through `bindings`: each axis is +1
// while its positive key is held and -1 while its negative key is held; when
// both or neither are held the axis is 0 (held keys cancel). Zoom is the
// orbit zoom pair and sprint reports the sprint key. `isKeyDown` receives a
// Key and returns whether it is currently held
// (window::WindowCapability::isKeyDown has the matching signature).
template <typename IsKeyDown>
[[nodiscard]] CameraInputState sampleKeyboardInput(const CameraKeyBindings &bindings, IsKeyDown &&isKeyDown) noexcept
{
    CameraInputState input{};
    const auto held = [&isKeyDown](window::Key key) { return key != window::Key::Unknown && isKeyDown(key); };
    const auto axis  = [&held](window::Key positive, window::Key negative)
    { return static_cast<float>(held(positive)) - static_cast<float>(held(negative)); };
    input.moveForward    = axis(bindings.moveForward, bindings.moveBackward);
    input.moveRight      = axis(bindings.moveRight, bindings.moveLeft);
    input.moveUp         = axis(bindings.moveUp, bindings.moveDown);
    input.lookHorizontal = axis(bindings.lookRight, bindings.lookLeft);
    input.lookVertical   = axis(bindings.lookUp, bindings.lookDown);
    input.zoom           = axis(bindings.orbitZoomIn, bindings.orbitZoomOut);
    input.sprint         = held(bindings.sprint);
    return input;
}

// Reads the thirteen [camera] *_key keys into a CameraKeyBindings. Missing
// keys keep the built-in binding; an unknown key name is reported on stderr
// and keeps the built-in binding (the same behavior as loadCameraDefaults'
// scalar keys). Loaded once per call; hot reloads re-run it.
inline CameraKeyBindings loadCameraKeyBindings(ParticipantContext &context)
{
    CameraKeyBindings bindings{};
    const auto read = [&context](const char *key, window::Key &destination)
    {
        const std::optional<std::string> name = context.configurationStringInSection("camera", key);
        if (!name.has_value())
            return;
        const std::optional<window::Key> parsed = window::keyFromName(*name);
        if (parsed.has_value())
        {
            destination = *parsed;
            return;
        }
        std::fprintf(stderr,
            "camera module: ignoring [camera] %s; '%s' is not a window key name\n",
            key,
            name->c_str());
    };
    read("move_forward_key", bindings.moveForward);
    read("move_backward_key", bindings.moveBackward);
    read("move_left_key", bindings.moveLeft);
    read("move_right_key", bindings.moveRight);
    read("move_up_key", bindings.moveUp);
    read("move_down_key", bindings.moveDown);
    read("look_up_key", bindings.lookUp);
    read("look_down_key", bindings.lookDown);
    read("look_left_key", bindings.lookLeft);
    read("look_right_key", bindings.lookRight);
    read("orbit_zoom_in_key", bindings.orbitZoomIn);
    read("orbit_zoom_out_key", bindings.orbitZoomOut);
    read("sprint_key", bindings.sprint);
    return bindings;
}

} // namespace camera
} // namespace engine
