// Implementation of the [ui] configuration parsing; see the header for the
// struct and the reader contract.

#include "ui_configuration.hpp"

#include <cmath>
#include <cstdint>
#include <cstdio>

namespace engine
{
namespace ui
{

UiModuleConfiguration readUiModuleConfiguration(const ParticipantContext &context)
{
    UiModuleConfiguration configuration;

    configuration.saveWindowLayout
        = context.configurationBooleanInSection("ui", "save_window_layout").value_or(false);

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

    configuration.keyboardNavigation
        = context.configurationBooleanInSection("ui", "keyboard_navigation").value_or(true);
    configuration.gamepadNavigation
        = context.configurationBooleanInSection("ui", "gamepad_navigation").value_or(false);

    // Draw-data capacities: positive counts, well above every practical frame
    // but inside the uint32 range.
    constexpr std::int64_t maximumCapacity = 1'000'000'000;
    const auto readCapacity = [&context](const char *key, std::uint32_t &destination)
    {
        if (const auto value = context.configurationIntegerInSection("ui", key);
            value && *value >= 1 && *value <= maximumCapacity)
        {
            destination = static_cast<std::uint32_t>(*value);
        }
        else if (value)
        {
            std::fprintf(stderr,
                "ui module: ignoring [ui] %s %lld; expected 1..%lld\n",
                key,
                (long long)*value,
                (long long)maximumCapacity);
        }
    };
    readCapacity("reserve_vertices", configuration.reserveVertices);
    readCapacity("reserve_indices", configuration.reserveIndices);
    readCapacity("reserve_commands", configuration.reserveCommands);
    readCapacity("maximum_vertices", configuration.maximumVertices);
    readCapacity("maximum_indices", configuration.maximumIndices);
    readCapacity("maximum_commands", configuration.maximumCommands);

    return configuration;
}

} // namespace ui
} // namespace engine
