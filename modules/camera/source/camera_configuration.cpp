// Loads the [camera] configuration section into CameraDefaults.
//
// Keys outside their documented range are reported on stderr and leave the
// built-in default in place; nothing is clamped silently. Every floating key
// shares one table-driven reader: each entry names its key, destination, and
// accepted range (a finite value with an exclusive lower bound and an
// inclusive or exclusive upper bound), while mode, camera capacity, and the
// far/near plane relationship keep their dedicated checks.

#include "camera_configuration.hpp"
#include "camera_limits.hpp"
#include <engine/camera/capabilities.hpp>
#include <engine/kernel/participant_interface.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <optional>
#include <string>

namespace engine
{
namespace camera
{
namespace
{

// The plain ranged [camera] keys and where they land. A value is adopted when
// it is finite and inside (minimum, maximum) with `exclusiveMaximum`, or
// inside (minimum, maximum] otherwise; every key uses an exclusive lower
// bound (the ranges are positive).
struct FloatingKey
{
    const char              *key;
    float CameraDefaults::*field;
    double                  minimum;
    double                  maximum;
    bool                    exclusiveMaximum;
};

constexpr FloatingKey floatingKeys[] = {
    {"move_speed", &CameraDefaults::moveSpeed, 0.0, limits::maximumMoveSpeed, false},
    {"look_speed", &CameraDefaults::lookSpeed, 0.0, limits::maximumLookSpeed, false},
    {"mouse_sensitivity", &CameraDefaults::mouseSensitivity, 0.0, limits::maximumMouseSensitivity, false},
    {"near_z", &CameraDefaults::nearZ, 0.0, limits::maximumNearZ, false},
    {"far_z", &CameraDefaults::farZ, 0.0, limits::maximumFarZ, false},
    {"orthographic_height", &CameraDefaults::orthographicHeight, 0.0, limits::maximumOrthographicHeight, false},
    {"orbit_distance", &CameraDefaults::orbitDistance, 0.0, limits::maximumOrbitDistance, false},
    {"sprint_multiplier", &CameraDefaults::sprintMultiplier, 0.0, limits::maximumSprintMultiplier, false},
    {"max_delta_seconds", &CameraDefaults::maximumDeltaSeconds, 0.0, limits::maximumDeltaSeconds, false},
    {"fov_degrees", &CameraDefaults::fovYDegrees, limits::minimumFovYDegrees, limits::maximumFovYDegrees, true},
    {"pitch_limit_degrees", &CameraDefaults::pitchLimitDegrees, 0.0, limits::pitchLimitUpperBoundDegrees, true},
};

// Whether value sits inside the entry's range (the reader reports the range
// text on stderr when it does not).
bool inRange(const FloatingKey &entry, double value) noexcept
{
    if (!std::isfinite(value) || value <= entry.minimum)
    {
        return false;
    }
    return entry.exclusiveMaximum ? value < entry.maximum : value <= entry.maximum;
}

// Reads one ranged key; invalid present values warn on stderr and keep the
// current default.
void readFloatingKey(ParticipantContext &context, const FloatingKey &entry, float &destination)
{
    const std::optional<double> value = context.configurationFloatingInSection("camera", entry.key);
    if (!value.has_value())
    {
        return;
    }
    if (!inRange(entry, *value))
    {
        std::fprintf(stderr,
            "camera module: ignoring [camera] %s; expected a finite value in (%.3g, %.3g%c\n",
            entry.key,
            entry.minimum,
            entry.maximum,
            entry.exclusiveMaximum ? ')' : ']');
        return;
    }
    destination = static_cast<float>(*value);
}

} // namespace

void loadCameraDefaults(ParticipantContext &context, CameraDefaults &defaults)
{
    defaults = CameraDefaults{};

    if (const auto value = context.configurationIntegerInSection("camera", "maximum_cameras");
        value && *value > 0 && static_cast<std::size_t>(*value) <= maximumConfiguredCameras)
    {
        defaults.maximumCameras = static_cast<std::size_t>(*value);
    }

    const std::optional<std::string> mode = context.configurationStringInSection("camera", "mode");
    if (mode.has_value())
    {
        if (*mode == "orbit")
        {
            defaults.mode = CameraControlMode::Orbit;
        }
        else if (*mode == "fly")
        {
            defaults.mode = CameraControlMode::Fly;
        }
        else if (*mode == "fixed")
        {
            defaults.mode = CameraControlMode::Fixed;
        }
        else
        {
            std::fprintf(stderr, "camera module: unknown [camera] mode '%s'; using \"fly\"\n", mode->c_str());
        }
    }

    for (const FloatingKey &entry : floatingKeys)
    {
        readFloatingKey(context, entry, defaults.*entry.field);
    }
    // orbit_zoom_speed tracks the resolved move_speed unless configured.
    defaults.orbitZoomSpeed = defaults.moveSpeed;
    const FloatingKey orbitZoomSpeed{"orbit_zoom_speed", &CameraDefaults::orbitZoomSpeed, 0.0,
        limits::maximumOrbitZoomSpeed, false};
    readFloatingKey(context, orbitZoomSpeed, defaults.orbitZoomSpeed);

    // far must exceed near; otherwise restore the built-in far plane (or
    // near + 1 when the configured far is usable but too close).
    if (defaults.farZ <= defaults.nearZ)
    {
        std::fprintf(stderr, "camera module: [camera] far_z must exceed near_z; using the built-in far plane\n");
        defaults.farZ = std::max(builtInFarZ, defaults.nearZ + 1.0f);
    }

    if (const auto followsPitch = context.configurationBooleanInSection("camera", "fly_movement_follows_pitch");
        followsPitch.has_value())
    {
        defaults.flyMovementFollowsPitch = *followsPitch;
    }

    if (const auto orbitMouseLook = context.configurationBooleanInSection("camera", "orbit_mouse_look");
        orbitMouseLook.has_value())
    {
        defaults.orbitMouseLook = *orbitMouseLook;
    }
}

} // namespace camera
} // namespace engine
