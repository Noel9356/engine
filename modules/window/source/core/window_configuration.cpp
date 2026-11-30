// Implementation of the [window] configuration parsing; see the header for
// the struct and the reader contract.

#include <engine/kernel/participant_interface.hpp>
#include "window_configuration.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <optional>
#include <string>

namespace engine
{
namespace window
{

namespace
{

// Reads one bounded integer key: the value applies when present and inside
// [minimum, maximum]; out-of-range values warn and leave the destination
// untouched. One reader serves every integer [window] key so the warning
// format and range handling cannot drift apart.
template <typename Destination>
void readBoundedInteger(const ParticipantContext &context, const char *key,
    std::int64_t minimum, std::int64_t maximum, Destination &destination)
{
    const std::optional<std::int64_t> value = context.configurationIntegerInSection("window", key);
    if (!value.has_value())
    {
        return;
    }
    if (*value < minimum || *value > maximum)
    {
        std::fprintf(stderr,
            "window module: ignoring [window] %s %lld; expected %lld..%lld\n",
            key,
            (long long)*value,
            (long long)minimum,
            (long long)maximum);
        return;
    }
    destination = static_cast<Destination>(*value);
}

} // namespace

WindowModuleConfiguration readWindowModuleConfiguration(const ParticipantContext &context)
{
    WindowModuleConfiguration configuration;

    // Only "glfw" and "headless" are known; unknown values warn and behave
    // as "auto".
    const std::optional<std::string> backend = context.configurationStringInSection("window", "backend");
    if (backend.has_value() && *backend != "auto")
    {
        if (*backend != "glfw" && *backend != "headless")
        {
            std::fprintf(
                stderr, "window module: unknown [window] backend '%s'; using \"auto\"\n", backend->c_str());
        }
        else
        {
            configuration.backend = *backend;
        }
    }

    readBoundedInteger(context, "width", 1, std::numeric_limits<std::uint32_t>::max(), configuration.width);
    readBoundedInteger(context, "height", 1, std::numeric_limits<std::uint32_t>::max(), configuration.height);

    const std::optional<std::string> title = context.configurationStringInSection("window", "title");
    if (title.has_value() && !title->empty())
    {
        configuration.title = *title;
    }
    configuration.resizable = context.configurationBooleanInSection("window", "resizable");
    configuration.visible   = context.configurationBooleanInSection("window", "visible");
    configuration.decorated = context.configurationBooleanInSection("window", "decorated");
    configuration.floating  = context.configurationBooleanInSection("window", "floating");

    // Size limits are window dimensions: 0 - INT_MAX, 0 meaning "no limit".
    readBoundedInteger(context, "minimum_width", 0, std::numeric_limits<int>::max(), configuration.minimumWidth);
    readBoundedInteger(context, "minimum_height", 0, std::numeric_limits<int>::max(), configuration.minimumHeight);
    readBoundedInteger(context, "maximum_width", 0, std::numeric_limits<int>::max(), configuration.maximumWidth);
    readBoundedInteger(context, "maximum_height", 0, std::numeric_limits<int>::max(), configuration.maximumHeight);

    readBoundedInteger(context, "event_queue_capacity", 0, std::numeric_limits<std::uint32_t>::max(),
        configuration.eventQueueCapacity);

    // A position is only used when both coordinates are valid int32s.
    const std::optional<std::int64_t> positionX = context.configurationIntegerInSection("window", "position_x");
    const std::optional<std::int64_t> positionY = context.configurationIntegerInSection("window", "position_y");
    if (positionX.has_value() && positionY.has_value() && *positionX >= std::numeric_limits<std::int32_t>::min()
        && *positionX <= std::numeric_limits<std::int32_t>::max()
        && *positionY >= std::numeric_limits<std::int32_t>::min()
        && *positionY <= std::numeric_limits<std::int32_t>::max())
    {
        configuration.positionX   = static_cast<std::int32_t>(*positionX);
        configuration.positionY   = static_cast<std::int32_t>(*positionY);
        configuration.hasPosition = true;
    }
    else if (positionX.has_value() || positionY.has_value())
    {
        std::fprintf(stderr,
            "window module: ignoring [window] position_x/position_y; both valid coordinates are required\n");
    }

    const std::optional<bool> maximized = context.configurationBooleanInSection("window", "maximized");
    if (maximized.has_value())
    {
        configuration.maximized    = *maximized;
        configuration.hasMaximized = true;
    }
    const std::optional<bool> focusOnShow = context.configurationBooleanInSection("window", "focus_on_show");
    if (focusOnShow.has_value())
    {
        configuration.focusOnShow    = *focusOnShow;
        configuration.hasFocusOnShow = true;
    }

    const std::optional<double> opacity = context.configurationFloatingInSection("window", "opacity");
    if (opacity.has_value())
    {
        if (std::isfinite(*opacity) && *opacity >= 0.0 && *opacity <= 1.0)
        {
            configuration.opacity    = static_cast<float>(*opacity);
            configuration.hasOpacity = true;
        }
        else
        {
            std::fprintf(stderr, "window module: ignoring [window] opacity; expected 0.0..1.0\n");
        }
    }

    const std::optional<bool> gamepadPolling = context.configurationBooleanInSection("window", "gamepad_polling");
    if (gamepadPolling.has_value())
    {
        configuration.gamepadPolling = *gamepadPolling;
    }
    const std::optional<double> gamepadAxisEpsilon
        = context.configurationFloatingInSection("window", "gamepad_axis_threshold");
    if (gamepadAxisEpsilon.has_value())
    {
        if (std::isfinite(*gamepadAxisEpsilon) && *gamepadAxisEpsilon >= 0.0 && *gamepadAxisEpsilon <= 1.0)
        {
            configuration.gamepadAxisEpsilon = static_cast<float>(*gamepadAxisEpsilon);
        }
        else
        {
            std::fprintf(stderr, "window module: ignoring [window] gamepad_axis_threshold; expected 0.0..1.0\n");
        }
    }

    // Resource limits: byte sizes span 1 KiB..1 GiB (except the surface
    // budget, which reaches 8 GiB for very large headless framebuffers) and
    // counts stay comfortably above any real need while rejecting nonsense.
    readBoundedInteger(context, "clipboard_limit_bytes", 1024, 1024ull * 1024ull * 1024ull,
        configuration.limits.clipboardBytes);
    readBoundedInteger(context, "drop_path_limit_bytes", 256, 1024ull * 1024ull, configuration.limits.dropPathBytes);
    readBoundedInteger(context, "drop_batch_limit_bytes", 4096, 1024ull * 1024ull * 1024ull,
        configuration.limits.dropBatchBytes);
    readBoundedInteger(context, "drop_file_limit", 1, 65536, configuration.limits.dropFiles);
    readBoundedInteger(context, "drop_batch_limit", 1, 4096, configuration.limits.dropBatches);
    readBoundedInteger(context, "headless_surface_budget_bytes", 1024ull * 1024ull,
        8ull * 1024ull * 1024ull * 1024ull, configuration.limits.surfaceBudgetBytes);

    return configuration;
}

bool touchesWindowConfiguration(const ConfigurationReloadedEvent &event)
{
    return std::any_of(event.changedKeys.begin(),
        event.changedKeys.end(),
        [](const std::string &key) { return key.rfind("window.", 0) == 0; });
}

} // namespace window
} // namespace engine
