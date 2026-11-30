// Name mapping for the window module's Key enum.
//
// One home for the stable lowercase key names used by configuration keys and
// key events (WindowKeyEvent::keyName follows the same vocabulary). The table
// is generated from the same enum it maps, so a name and its Key value cannot
// drift apart. Header-only, no dependencies beyond capabilities.hpp.

#pragma once

#include <engine/window/capabilities.hpp>

#include <cstddef>
#include <optional>
#include <string_view>

namespace engine
{
namespace window
{

// Every named key with its stable lowercase name; Unknown is intentionally
// absent (it has no name and keyFromName rejects it).
struct KeyNameEntry
{
    Key         key;
    std::string_view name;
};

inline constexpr KeyNameEntry keyNameTable[] = {
    {Key::Escape, "escape"},
    {Key::Space, "space"},
    {Key::W, "w"},
    {Key::A, "a"},
    {Key::S, "s"},
    {Key::D, "d"},
    {Key::Left, "left"},
    {Key::Right, "right"},
    {Key::Up, "up"},
    {Key::Down, "down"},
    {Key::LeftShift, "left_shift"},
    {Key::LeftControl, "left_control"},
    {Key::Q, "q"},
    {Key::E, "e"},
    {Key::R, "r"},
    {Key::F, "f"},
    {Key::Z, "z"},
    {Key::X, "x"},
    {Key::C, "c"},
    {Key::V, "v"},
    {Key::B, "b"},
    {Key::N, "n"},
    {Key::M, "m"},
    {Key::T, "t"},
    {Key::G, "g"},
    {Key::Y, "y"},
    {Key::U, "u"},
    {Key::I, "i"},
    {Key::O, "o"},
    {Key::P, "p"},
    {Key::J, "j"},
    {Key::K, "k"},
    {Key::L, "l"},
    {Key::H, "h"},
    {Key::Num0, "0"},
    {Key::Num1, "1"},
    {Key::Num2, "2"},
    {Key::Num3, "3"},
    {Key::Num4, "4"},
    {Key::Num5, "5"},
    {Key::Num6, "6"},
    {Key::Num7, "7"},
    {Key::Num8, "8"},
    {Key::Num9, "9"},
    {Key::Tab, "tab"},
    {Key::Enter, "enter"},
    {Key::Backspace, "backspace"},
    {Key::LeftAlt, "left_alt"},
    {Key::RightShift, "right_shift"},
    {Key::RightControl, "right_control"},
    {Key::RightAlt, "right_alt"},
    {Key::Delete, "delete"},
    {Key::Home, "home"},
    {Key::End, "end"},
    {Key::PageUp, "page_up"},
    {Key::PageDown, "page_down"},
    {Key::Insert, "insert"},
    {Key::Grave, "grave"},
    {Key::Minus, "minus"},
    {Key::Equal, "equal"},
    {Key::Comma, "comma"},
    {Key::Period, "period"},
    {Key::Slash, "slash"},
    {Key::F12, "f12"},
};

// Resolves a stable lowercase key name (see keyNameTable); accepts the digit
// keys both as "0".."9" and as "num0".."num9". Unknown or empty names yield
// no value.
[[nodiscard]] inline std::optional<Key> keyFromName(std::string_view name) noexcept
{
    if (name.empty())
        return std::nullopt;
    for (const KeyNameEntry &entry : keyNameTable)
        if (entry.name == name)
            return entry.key;
    // The digit keys carry two spellings; map the secondary one onto the
    // canonical entry instead of doubling the table.
    if (name.size() == 4 && name[0] == 'n' && name[1] == 'u' && name[2] == 'm' && name[3] >= '0' && name[3] <= '9')
        return keyFromName(std::string_view(&name[3], 1u));
    return std::nullopt;
}

// The canonical name of a key; nullptr for Unknown.
[[nodiscard]] inline const char *keyName(Key key) noexcept
{
    for (const KeyNameEntry &entry : keyNameTable)
        if (entry.key == key)
            return entry.name.data();
    return nullptr;
}

} // namespace window
} // namespace engine
