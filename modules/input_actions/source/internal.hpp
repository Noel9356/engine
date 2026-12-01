// Internal declarations shared by the input_actions translation units.
//
// The public capability surface lives in
// engine/input_actions/capabilities.hpp; everything below is implementation
// detail. The module decomposes into four cooperating pieces:
//
//   - InputActionsConfiguration: a plain aggregate of the cap values parsed
//     from ParticipantContext, plus a free loader. Struct header-only; the
//     loader lives in configuration.cpp.
//   - DeviceStateRegistry: per-device control snapshots, event ingestion,
//     touch-contact lookup, per-frame delta reset.
//   - ContextRegistry: contexts and their actions/bindings, handle allocation,
//     ordered iteration, name uniqueness.
//   - FrameEvaluator: the per-frame pipeline (binding reads, combine modes,
//     shaping, smoothing, threshold, consumption).
//
// input_actions.cpp wires these into the ModuleInterface implementation,
// serializes entry points with one mutex, and binds the C capability vtable.

#pragma once

#include <engine/input_actions/capabilities.hpp>

#include <cmath>
#include <cstddef>
#include <cstdint>

namespace engine::input_actions
{
namespace internal
{

// Per-touch contact snapshot maintained by DeviceStateRegistry. Positions and
// pressure are normalized to [0, 1]; deltas are per-frame coordinate
// differences reset by advanceFrame.
struct TouchState
{
    float        x                  = 0.0f;
    float        y                  = 0.0f;
    float        deltaX             = 0.0f;
    float        deltaY             = 0.0f;
    float        pressure           = 1.0f;
    std::uint64_t sequence          = 0;
    bool         down               = false;
    bool         pressedThisFrame   = false;
};

// True for controls whose raw value is analog (continuous in [-1, 1] or [0, 1])
// rather than digital (0 or 1). Used by binding validation to reject analog
// controls on Button actions.
constexpr bool isAnalogControl(InputControlKind control) noexcept
{
    return control == InputControlKind::GamepadAxis || control == InputControlKind::TouchPositionX
        || control == InputControlKind::TouchPositionY || control == InputControlKind::TouchDeltaX
        || control == InputControlKind::TouchDeltaY || control == InputControlKind::TouchPressure
        || control == InputControlKind::MousePositionX || control == InputControlKind::MousePositionY;
}

// True for the touch-family controls; used to resolve wildcard contact ids
// during the per-frame consumption pass.
constexpr bool isTouchControl(InputControlKind control) noexcept
{
    return control >= InputControlKind::TouchContact && control <= InputControlKind::TouchPressure;
}

} // namespace internal
} // namespace engine::input_actions

