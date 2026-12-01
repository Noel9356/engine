// Per-frame evaluation pipeline: combine binding values per action, apply
// shaping (deadzone, invert, scale, response curve) and smoothing, run the
// threshold test, and propagate per-frame control consumption.
//
// The evaluator owns the scratch containers used during advanceFrame and
// reads device state + context state through references supplied by the
// module. Not thread-safe; the module serializes calls.

#pragma once

#include "configuration.hpp"
#include "context_registry.hpp"
#include "device_state.hpp"
#include "internal.hpp"

#include <algorithm>
#include <cstddef>
#include <engine/input_actions/capabilities.hpp>

#include <unordered_set>
#include <vector>

namespace engine::input_actions
{
namespace internal
{

// Identifies a control (kind + device + code) for consumption tracking. The
// control kind is part of the key so the same device/code pair can be both
// pressed-as-button and read-as-axis without aliasing.
struct ControlKey
{
    InputControlKind control = InputControlKind::Key;
    std::uint32_t    device  = 0;
    std::uint32_t    code    = 0;
    friend bool      operator==(const ControlKey &, const ControlKey &) = default;
};

// Fibonacci-style mixing hash for ControlKey. Adequate for the small sets the
// per-frame consumption tracking produces; numbers chosen from the golden ratio.
struct ControlKeyHash
{
    std::size_t operator()(const ControlKey &key) const noexcept
    {
        std::size_t value = static_cast<std::size_t>(key.control);
        value             = value * 0x9e3779b1u + key.device;
        value             = value * 0x9e3779b1u + key.code;
        return value;
    }
};

// Ceiling for the pre-sized consumption scratch containers, so a host with
// enormous configured caps cannot ask for a gigabyte reserve at startup.
inline constexpr std::size_t maximumConsumptionScratchReserve = 65536;

class FrameEvaluator
{
public:
    FrameEvaluator(const InputActionsConfiguration &config, DeviceStateRegistry &devices, ContextRegistry &contexts)
        : config_(config), devices_(devices), contexts_(contexts)
    {
        // Pre-size the frame scratch containers from the configured caps so the
        // steady-state frame does not allocate.
        consumedControls_.reserve(
            std::min<std::size_t>(config.maximumActionsPerContext * config.maximumBindingsPerAction,
                maximumConsumptionScratchReserve));
        pendingConsumption_.reserve(
            config.maximumActionsPerContext * std::min<std::size_t>(config.maximumBindingsPerAction, 8));
        activeControls_.reserve(config.maximumBindingsPerAction);
    }

    // Re-evaluates every action for the frame. Non-finite or non-positive
    // deltaSeconds skips time-based effects; the delta is clamped to
    // maximumFrameDeltaSeconds otherwise.
    void advanceFrame(float deltaSeconds);

private:
    // Reads one binding against the current device state, applies axis
    // deadzone (rescaled so [dz, 1] maps to [0, 1] sign-preserving), then
    // invert, scale, and the response curve |v|^exponent.
    float readBinding(const InputBinding &binding);

    const InputActionsConfiguration              &config_;
    DeviceStateRegistry                          &devices_;
    ContextRegistry                              &contexts_;
    std::unordered_set<ControlKey, ControlKeyHash> consumedControls_;
    std::vector<ControlKey>                       pendingConsumption_;
    std::vector<ControlKey>                       activeControls_;
};

} // namespace internal
} // namespace engine::input_actions

