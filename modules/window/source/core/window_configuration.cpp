// Implementation of the [window] configuration parsing; see the header for
// the struct and the reader contract. Integer and floating keys go through
// the shared engine::util configuration readers, so the warning format and
// range handling match every other engine module.

#include <engine/kernel/participant_interface.hpp>
#include <engine/util/module_configuration.hpp>
#include "window_configuration.hpp"

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <optional>
#include <string>

namespace engine
{
namespace window
{

WindowModuleConfiguration readWindowModuleConfiguration(const ParticipantContext &context)
{
    using engine::util::readBoundedFloatingKey;
    using engine::util::readBoundedIntegerKey;
    using engine::util::readBooleanKey;

    std::string_view moduleLabel = "window";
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

    readBoundedIntegerKey(context, moduleLabel, "window", "width", 1,
        std::numeric_limits<std::uint32_t>::max(), configuration.width);
    readBoundedIntegerKey(context, moduleLabel, "window", "height", 1,
        std::numeric_limits<std::uint32_t>::max(), configuration.height);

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
    readBoundedIntegerKey(context, moduleLabel, "window", "minimum_width", 0, std::numeric_limits<int>::max(),
        configuration.minimumWidth);
    readBoundedIntegerKey(context, moduleLabel, "window", "minimum_height", 0, std::numeric_limits<int>::max(),
        configuration.minimumHeight);
    readBoundedIntegerKey(context, moduleLabel, "window", "maximum_width", 0, std::numeric_limits<int>::max(),
        configuration.maximumWidth);
    readBoundedIntegerKey(context, moduleLabel, "window", "maximum_height", 0, std::numeric_limits<int>::max(),
        configuration.maximumHeight);

    readBoundedIntegerKey(context, moduleLabel, "window", "event_queue_capacity", 0,
        std::numeric_limits<std::uint32_t>::max(), configuration.eventQueueCapacity);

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

    configuration.hasOpacity
        = readBoundedFloatingKey(context, moduleLabel, "window", "opacity", 0.0, 1.0, configuration.opacity);

    readBooleanKey(context, "window", "gamepad_polling", configuration.gamepadPolling);
    readBoundedFloatingKey(context, moduleLabel, "window", "gamepad_axis_threshold", 0.0, 1.0,
        configuration.gamepadAxisEpsilon);

    // Resource limits: byte sizes span 1 KiB..1 GiB (except the surface
    // budget, which reaches 8 GiB for very large headless framebuffers) and
    // counts stay comfortably above any real need while rejecting nonsense.
    readBoundedIntegerKey(context, moduleLabel, "window", "clipboard_limit_bytes", 1024, 1024ull * 1024ull * 1024ull,
        configuration.limits.clipboardBytes);
    readBoundedIntegerKey(context, moduleLabel, "window", "drop_path_limit_bytes", 256, 1024ull * 1024ull,
        configuration.limits.dropPathBytes);
    readBoundedIntegerKey(context, moduleLabel, "window", "drop_batch_limit_bytes", 4096,
        1024ull * 1024ull * 1024ull, configuration.limits.dropBatchBytes);
    readBoundedIntegerKey(context, moduleLabel, "window", "drop_file_limit", 1, 65536,
        configuration.limits.dropFiles);
    readBoundedIntegerKey(context, moduleLabel, "window", "drop_batch_limit", 1, 4096,
        configuration.limits.dropBatches);
    readBoundedIntegerKey(context, moduleLabel, "window", "headless_surface_budget_bytes", 1024ull * 1024ull,
        8ull * 1024ull * 1024ull * 1024ull, configuration.limits.surfaceBudgetBytes);
    readBoundedIntegerKey(context, moduleLabel, "window", "maximum_touch_contacts", 1, 1024,
        configuration.limits.touchContacts);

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
