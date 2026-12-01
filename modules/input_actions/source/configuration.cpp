// Implementation of the [input_actions] configuration reading; see the
// header for the struct and the reader contract. Integer keys go through the
// shared engine::util configuration readers, so the warning format and range
// handling match every other engine module.

#include <engine/kernel/participant_interface.hpp>
#include <engine/util/module_configuration.hpp>
#include "configuration.hpp"

#include <cmath>
#include <cstdio>

namespace engine::input_actions
{
namespace internal
{

InputActionsConfiguration loadInputActionsConfiguration(const ParticipantContext &context)
{
    using engine::util::readBoundedFloatingKey;
    using engine::util::readBoundedIntegerKey;

    std::string_view moduleLabel = "input_actions";
    InputActionsConfiguration config;

    // Object counts: each ceiling sits well above every real workload while
    // rejecting nonsense.
    readBoundedIntegerKey(context, moduleLabel, "input_actions", "maximum_contexts", 1, 4096,
        config.maximumContexts);
    readBoundedIntegerKey(context, moduleLabel, "input_actions", "maximum_actions_per_context", 1, 65536,
        config.maximumActionsPerContext);
    readBoundedIntegerKey(context, moduleLabel, "input_actions", "maximum_bindings_per_action", 1, 4096,
        config.maximumBindingsPerAction);
    readBoundedIntegerKey(context, moduleLabel, "input_actions", "maximum_devices", 1, 1024,
        config.maximumDevices);
    readBoundedIntegerKey(context, moduleLabel, "input_actions", "maximum_controls_per_device", 1, 65536,
        config.maximumControlsPerDevice);

    // default_deadzone is bounded [0, 1): exactly 1 would zero a gamepad axis
    // permanently, so the endpoint is rejected like any other invalid value.
    if (const auto value = context.configurationFloatingInSection("input_actions", "default_deadzone"))
    {
        if (std::isfinite(*value) && *value >= 0.0 && *value < 1.0)
        {
            config.defaultDeadzone = static_cast<float>(*value);
        }
        else
        {
            std::fprintf(stderr,
                "input_actions module: ignoring [input_actions] default_deadzone %g; expected 0..<1\n",
                *value);
        }
    }
    readBoundedFloatingKey(context, moduleLabel, "input_actions", "maximum_smoothing_seconds", 0.0, 10.0,
        config.maximumSmoothingSeconds);
    // maximum_frame_delta_seconds is bounded (0, 1]: a zero clamp would
    // disable every time-based effect, so the endpoint is rejected like any
    // other invalid value.
    if (const auto value = context.configurationFloatingInSection("input_actions", "maximum_frame_delta_seconds"))
    {
        if (std::isfinite(*value) && *value > 0.0 && *value <= 1.0)
        {
            config.maximumFrameDeltaSeconds = static_cast<float>(*value);
        }
        else
        {
            std::fprintf(stderr,
                "input_actions module: ignoring [input_actions] maximum_frame_delta_seconds %g; expected >0..1\n",
                *value);
        }
    }
    readBoundedFloatingKey(context, moduleLabel, "input_actions", "maximum_response_exponent", 0.0, 16.0,
        config.maximumResponseExponent);
    if (config.maximumResponseExponent <= 0.0f)
    {
        std::fprintf(stderr,
            "input_actions module: ignoring [input_actions] maximum_response_exponent %g; expected >0..16\n",
            static_cast<double>(config.maximumResponseExponent));
        config.maximumResponseExponent = 8.0f;
    }
    readBoundedFloatingKey(context, moduleLabel, "input_actions", "maximum_accumulated_delta", 1000.0, 1.0e9,
        config.maximumAccumulatedDelta);

    return config;
}

} // namespace internal
} // namespace engine::input_actions
