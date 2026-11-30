// [ui] configuration parsing for the ui module: the parsed defaults struct
// and the reader that turns a ParticipantContext's [ui] section into it.
// Kept separate from the module class so the validation rules stay testable
// on their own (the window module follows the same split).

#pragma once

#include <engine/kernel/participant_interface.hpp>
#include <engine/ui/capabilities.hpp>

#include <cstdint>
#include <string>

namespace engine
{
namespace ui
{

// Built-in fallbacks used when [ui] configuration does not say otherwise.
inline constexpr float         defaultUiGlobalScale     = 1.0f;
inline constexpr std::uint32_t defaultUiReserveVertices = 4096;
inline constexpr std::uint32_t defaultUiReserveIndices  = 8192;
inline constexpr std::uint32_t defaultUiReserveCommands = 256;
inline constexpr std::uint32_t defaultUiMaximumVertices = 1'048'576;
inline constexpr std::uint32_t defaultUiMaximumIndices  = 2'097'152;
inline constexpr std::uint32_t defaultUiMaximumCommands = 65'536;

// Parsed [ui] section: ini persistence and the creation defaults applied to
// every context that does not pin its own values. saveWindowLayout /
// iniFilename / defaultStyle / defaultFontSize feed both paths; the
// globalScale and navigation switches apply when a caller creates a context
// with a null description, and the reserve*/maximum* draw-data caps fill a
// description's zero-valued fields.
struct UiModuleConfiguration
{
    bool        saveWindowLayout = false;
    std::string iniFilename;
    UiStyle     defaultStyle      = UiStyle::Dark;
    float       defaultFontSize   = 0.0f;

    float         globalScale         = defaultUiGlobalScale;
    bool          keyboardNavigation  = true;
    bool          gamepadNavigation   = false;
    std::uint32_t reserveVertices     = defaultUiReserveVertices;
    std::uint32_t reserveIndices      = defaultUiReserveIndices;
    std::uint32_t reserveCommands     = defaultUiReserveCommands;
    std::uint32_t maximumVertices     = defaultUiMaximumVertices;
    std::uint32_t maximumIndices      = defaultUiMaximumIndices;
    std::uint32_t maximumCommands     = defaultUiMaximumCommands;
};

// Reads the complete [ui] section. Invalid values are reported on stderr and
// ignored, keeping the built-in default shown in the struct.
UiModuleConfiguration readUiModuleConfiguration(const ParticipantContext &context);

} // namespace ui
} // namespace engine
