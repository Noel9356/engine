// Implementation of the [ui] configuration parsing; see the header for the
// struct and the reader contract. Bounded keys go through the shared
// engine::util configuration readers, so the warning format and range
// handling match every other engine module.

#include "ui_configuration.hpp"

#include <engine/kernel/participant_interface.hpp>
#include <engine/util/module_configuration.hpp>

#include <cmath>
#include <cstdint>
#include <cstdio>

namespace engine
{
namespace ui
{

UiModuleConfiguration readUiModuleConfiguration(const ParticipantContext &context)
{
    using engine::util::readBoundedIntegerKey;
    using engine::util::readBooleanKey;

    std::string_view moduleLabel = "ui";
    UiModuleConfiguration configuration;

    readBooleanKey(context, "ui", "save_window_layout", configuration.saveWindowLayout);

    if (const auto path = context.configurationStringInSection("ui", "ini_filename"))
    {
        configuration.iniFilename = *path;
    }

    if (const auto style = context.configurationStringInSection("ui", "default_style"))
    {
        if (*style == "dark")
            configuration.defaultStyle = UiStyle::Dark;
        else if (*style == "light")
            configuration.defaultStyle = UiStyle::Light;
        else if (*style == "classic")
            configuration.defaultStyle = UiStyle::Classic;
        else
            std::fprintf(stderr,
                "ui module: ignoring [ui] default_style %s; expected dark, light, or classic\n",
                style->c_str());
    }

    // The two scale keys are bounded below (and finite) but unbounded above,
    // so the shared bounded-range reader does not apply to them.
    if (const auto fontSize = context.configurationFloatingInSection("ui", "default_font_size"))
    {
        if (std::isfinite(*fontSize) && *fontSize >= 0.0)
        {
            configuration.defaultFontSize = static_cast<float>(*fontSize);
        }
        else
        {
            std::fprintf(stderr,
                "ui module: ignoring [ui] default_font_size %g; expected a non-negative finite value\n",
                *fontSize);
        }
    }

    if (const auto scale = context.configurationFloatingInSection("ui", "global_scale"))
    {
        if (std::isfinite(*scale) && *scale > 0.0)
        {
            configuration.globalScale = static_cast<float>(*scale);
        }
        else
        {
            std::fprintf(stderr,
                "ui module: ignoring [ui] global_scale %g; expected a positive finite value\n",
                *scale);
        }
    }

    readBooleanKey(context, "ui", "keyboard_navigation", configuration.keyboardNavigation);
    readBooleanKey(context, "ui", "gamepad_navigation", configuration.gamepadNavigation);

    // Draw-data capacities: positive counts, well above every practical frame
    // but inside the uint32 range.
    constexpr std::int64_t maximumCapacity = 1'000'000'000;
    readBoundedIntegerKey(context, moduleLabel, "ui", "reserve_vertices", 1, maximumCapacity,
        configuration.reserveVertices);
    readBoundedIntegerKey(context, moduleLabel, "ui", "reserve_indices", 1, maximumCapacity,
        configuration.reserveIndices);
    readBoundedIntegerKey(context, moduleLabel, "ui", "reserve_commands", 1, maximumCapacity,
        configuration.reserveCommands);
    readBoundedIntegerKey(context, moduleLabel, "ui", "maximum_vertices", 1, maximumCapacity,
        configuration.maximumVertices);
    readBoundedIntegerKey(context, moduleLabel, "ui", "maximum_indices", 1, maximumCapacity,
        configuration.maximumIndices);
    readBoundedIntegerKey(context, moduleLabel, "ui", "maximum_commands", 1, maximumCapacity,
        configuration.maximumCommands);

    return configuration;
}

} // namespace ui
} // namespace engine
