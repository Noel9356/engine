// Cap and shaping values parsed from ParticipantContext in construct().
//
// Every field has a built-in default identical to the value in config.toml
// so the module works with no configuration at all. The reader in
// configuration.cpp applies each key only when present, finite, and inside
// its documented range; otherwise it is reported on stderr and the default
// remains in effect - the same rule every engine module follows.

#pragma once

#include <engine/kernel/participant_interface.hpp>

#include <cstddef>

namespace engine::input_actions
{
namespace internal
{

struct InputActionsConfiguration
{
    std::size_t maximumContexts          = 64;
    std::size_t maximumActionsPerContext = 1024;
    std::size_t maximumBindingsPerAction = 64;
    std::size_t maximumDevices           = 32;
    std::size_t maximumControlsPerDevice = 4096;

    float defaultDeadzone          = 0.15f;
    float maximumSmoothingSeconds  = 2.0f;
    float maximumFrameDeltaSeconds = 0.25f;

    // Upper bound bindAction accepts for a binding's responseExponent
    // (|v|^e response curve).
    float maximumResponseExponent = 8.0f;

    // Clamp for the accumulated mouse-delta and wheel values, so a runaway
    // producer cannot reach float overflow (which would produce NaNs).
    float maximumAccumulatedDelta = 1.0e6f;
};

// Reads every documented [input_actions] key through the ParticipantContext
// helpers. Each key applies only when present, has the expected TOML type,
// and falls inside its documented range; otherwise it is reported on stderr
// and the built-in default (identical to the config.toml value) remains in
// effect.
InputActionsConfiguration loadInputActionsConfiguration(const ParticipantContext &context);

} // namespace internal
} // namespace engine::input_actions
