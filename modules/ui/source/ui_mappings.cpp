// Enum -> ImGui mapping helpers.
//
// Single source of truth for every UiKey/flag enum -> ImGui counterpart.
// Each mapping is one constexpr (engine, ImGui) pair table; lookup tables for
// the dense enums are compiled from the pairs at startup and flag helpers
// fold their tables, so adding an enum value is one row instead of one
// switch branch. Defined out of line so the widget TUs share the same
// translation unit instead of regenerating the tables in every TU.

#include "ui_backend.hpp"

#include <array>
#include <cstdint>
#include <utility>

#if defined(ENGINE_UI_BACKEND_IMGUI)

namespace engine
{
namespace ui
{
namespace backend
{

namespace
{

// One flag-mapping row: public bit -> native ImGui bit. Flag helpers fold
// their tables; status bits the queries report but setup calls reject
// (UiTableColumnFlags::IsEnabled/IsVisible/IsSorted/IsHovered) simply have
// no row.
struct FlagMapping
{
    std::uint32_t from;
    std::uint32_t to;
};

template <std::size_t Size>
constexpr std::uint32_t mapFlags(std::uint32_t value, const FlagMapping (&table)[Size]) noexcept
{
    std::uint32_t result = 0;
    for (const FlagMapping &row : table)
    {
        if ((value & row.from) != 0)
        {
            result |= row.to;
        }
    }
    return result;
}

// (engine value, ImGui value) pairs for the dense enums. Every mapped value
// appears exactly once; unmapped slots keep their fallback (None/Text/Alpha/…).
constexpr std::pair<UiKey, ImGuiKey> keyPairs[] = {
    {UiKey::Tab, ImGuiKey_Tab},
    {UiKey::Left, ImGuiKey_LeftArrow},
    {UiKey::Right, ImGuiKey_RightArrow},
    {UiKey::Up, ImGuiKey_UpArrow},
    {UiKey::Down, ImGuiKey_DownArrow},
    {UiKey::PageUp, ImGuiKey_PageUp},
    {UiKey::PageDown, ImGuiKey_PageDown},
    {UiKey::Home, ImGuiKey_Home},
    {UiKey::End, ImGuiKey_End},
    {UiKey::Insert, ImGuiKey_Insert},
    {UiKey::Delete, ImGuiKey_Delete},
    {UiKey::Backspace, ImGuiKey_Backspace},
    {UiKey::Space, ImGuiKey_Space},
    {UiKey::Enter, ImGuiKey_Enter},
    {UiKey::Escape, ImGuiKey_Escape},
    {UiKey::Apostrophe, ImGuiKey_Apostrophe},
    {UiKey::Comma, ImGuiKey_Comma},
    {UiKey::Minus, ImGuiKey_Minus},
    {UiKey::Period, ImGuiKey_Period},
    {UiKey::Slash, ImGuiKey_Slash},
    {UiKey::Semicolon, ImGuiKey_Semicolon},
    {UiKey::Equal, ImGuiKey_Equal},
    {UiKey::LeftBracket, ImGuiKey_LeftBracket},
    {UiKey::Backslash, ImGuiKey_Backslash},
    {UiKey::RightBracket, ImGuiKey_RightBracket},
    {UiKey::GraveAccent, ImGuiKey_GraveAccent},
    {UiKey::CapsLock, ImGuiKey_CapsLock},
    {UiKey::ScrollLock, ImGuiKey_ScrollLock},
    {UiKey::NumLock, ImGuiKey_NumLock},
    {UiKey::PrintScreen, ImGuiKey_PrintScreen},
    {UiKey::Pause, ImGuiKey_Pause},
    {UiKey::D0, ImGuiKey_0},
    {UiKey::D1, ImGuiKey_1},
    {UiKey::D2, ImGuiKey_2},
    {UiKey::D3, ImGuiKey_3},
    {UiKey::D4, ImGuiKey_4},
    {UiKey::D5, ImGuiKey_5},
    {UiKey::D6, ImGuiKey_6},
    {UiKey::D7, ImGuiKey_7},
    {UiKey::D8, ImGuiKey_8},
    {UiKey::D9, ImGuiKey_9},
    {UiKey::A, ImGuiKey_A},
    {UiKey::B, ImGuiKey_B},
    {UiKey::C, ImGuiKey_C},
    {UiKey::D, ImGuiKey_D},
    {UiKey::E, ImGuiKey_E},
    {UiKey::F, ImGuiKey_F},
    {UiKey::G, ImGuiKey_G},
    {UiKey::H, ImGuiKey_H},
    {UiKey::I, ImGuiKey_I},
    {UiKey::J, ImGuiKey_J},
    {UiKey::K, ImGuiKey_K},
    {UiKey::L, ImGuiKey_L},
    {UiKey::M, ImGuiKey_M},
    {UiKey::N, ImGuiKey_N},
    {UiKey::O, ImGuiKey_O},
    {UiKey::P, ImGuiKey_P},
    {UiKey::Q, ImGuiKey_Q},
    {UiKey::R, ImGuiKey_R},
    {UiKey::S, ImGuiKey_S},
    {UiKey::T, ImGuiKey_T},
    {UiKey::U, ImGuiKey_U},
    {UiKey::V, ImGuiKey_V},
    {UiKey::W, ImGuiKey_W},
    {UiKey::X, ImGuiKey_X},
    {UiKey::Y, ImGuiKey_Y},
    {UiKey::Z, ImGuiKey_Z},
    {UiKey::F1, ImGuiKey_F1},
    {UiKey::F2, ImGuiKey_F2},
    {UiKey::F3, ImGuiKey_F3},
    {UiKey::F4, ImGuiKey_F4},
    {UiKey::F5, ImGuiKey_F5},
    {UiKey::F6, ImGuiKey_F6},
    {UiKey::F7, ImGuiKey_F7},
    {UiKey::F8, ImGuiKey_F8},
    {UiKey::F9, ImGuiKey_F9},
    {UiKey::F10, ImGuiKey_F10},
    {UiKey::F11, ImGuiKey_F11},
    {UiKey::F12, ImGuiKey_F12},
    {UiKey::Keypad0, ImGuiKey_Keypad0},
    {UiKey::Keypad1, ImGuiKey_Keypad1},
    {UiKey::Keypad2, ImGuiKey_Keypad2},
    {UiKey::Keypad3, ImGuiKey_Keypad3},
    {UiKey::Keypad4, ImGuiKey_Keypad4},
    {UiKey::Keypad5, ImGuiKey_Keypad5},
    {UiKey::Keypad6, ImGuiKey_Keypad6},
    {UiKey::Keypad7, ImGuiKey_Keypad7},
    {UiKey::Keypad8, ImGuiKey_Keypad8},
    {UiKey::Keypad9, ImGuiKey_Keypad9},
    {UiKey::KeypadDecimal, ImGuiKey_KeypadDecimal},
    {UiKey::KeypadDivide, ImGuiKey_KeypadDivide},
    {UiKey::KeypadMultiply, ImGuiKey_KeypadMultiply},
    {UiKey::KeypadSubtract, ImGuiKey_KeypadSubtract},
    {UiKey::KeypadAdd, ImGuiKey_KeypadAdd},
    {UiKey::KeypadEnter, ImGuiKey_KeypadEnter},
    {UiKey::KeypadEqual, ImGuiKey_KeypadEqual},
    {UiKey::LeftControl, ImGuiKey_LeftCtrl},
    {UiKey::LeftShift, ImGuiKey_LeftShift},
    {UiKey::LeftAlt, ImGuiKey_LeftAlt},
    {UiKey::LeftSuper, ImGuiKey_LeftSuper},
    {UiKey::RightControl, ImGuiKey_RightCtrl},
    {UiKey::RightShift, ImGuiKey_RightShift},
    {UiKey::RightAlt, ImGuiKey_RightAlt},
    {UiKey::RightSuper, ImGuiKey_RightSuper},
};

constexpr std::pair<UiGamepadButton, ImGuiKey> gamepadButtonPairs[] = {
    {UiGamepadButton::FaceLeft, ImGuiKey_GamepadFaceLeft},
    {UiGamepadButton::FaceRight, ImGuiKey_GamepadFaceRight},
    {UiGamepadButton::FaceUp, ImGuiKey_GamepadFaceUp},
    {UiGamepadButton::FaceDown, ImGuiKey_GamepadFaceDown},
    {UiGamepadButton::DpadLeft, ImGuiKey_GamepadDpadLeft},
    {UiGamepadButton::DpadRight, ImGuiKey_GamepadDpadRight},
    {UiGamepadButton::DpadUp, ImGuiKey_GamepadDpadUp},
    {UiGamepadButton::DpadDown, ImGuiKey_GamepadDpadDown},
    {UiGamepadButton::LeftShoulder, ImGuiKey_GamepadL1},
    {UiGamepadButton::RightShoulder, ImGuiKey_GamepadR1},
    {UiGamepadButton::LeftTrigger, ImGuiKey_GamepadL2},
    {UiGamepadButton::RightTrigger, ImGuiKey_GamepadR2},
    {UiGamepadButton::LeftStick, ImGuiKey_GamepadL3},
    {UiGamepadButton::RightStick, ImGuiKey_GamepadR3},
    {UiGamepadButton::Start, ImGuiKey_GamepadStart},
    {UiGamepadButton::Back, ImGuiKey_GamepadBack},
};

constexpr std::pair<UiColor, ImGuiCol> colorPairs[] = {
    {UiColor::Text, ImGuiCol_Text},
    {UiColor::TextDisabled, ImGuiCol_TextDisabled},
    {UiColor::WindowBackground, ImGuiCol_WindowBg},
    {UiColor::ChildBackground, ImGuiCol_ChildBg},
    {UiColor::PopupBackground, ImGuiCol_PopupBg},
    {UiColor::Border, ImGuiCol_Border},
    {UiColor::BorderShadow, ImGuiCol_BorderShadow},
    {UiColor::FrameBackground, ImGuiCol_FrameBg},
    {UiColor::FrameHovered, ImGuiCol_FrameBgHovered},
    {UiColor::FrameActive, ImGuiCol_FrameBgActive},
    {UiColor::TitleBackground, ImGuiCol_TitleBg},
    {UiColor::TitleBackgroundActive, ImGuiCol_TitleBgActive},
    {UiColor::TitleBackgroundCollapsed, ImGuiCol_TitleBgCollapsed},
    {UiColor::MenuBarBackground, ImGuiCol_MenuBarBg},
    {UiColor::ScrollbarBackground, ImGuiCol_ScrollbarBg},
    {UiColor::ScrollbarGrab, ImGuiCol_ScrollbarGrab},
    {UiColor::ScrollbarGrabHovered, ImGuiCol_ScrollbarGrabHovered},
    {UiColor::ScrollbarGrabActive, ImGuiCol_ScrollbarGrabActive},
    {UiColor::CheckMark, ImGuiCol_CheckMark},
    {UiColor::SliderGrab, ImGuiCol_SliderGrab},
    {UiColor::SliderGrabActive, ImGuiCol_SliderGrabActive},
    {UiColor::Button, ImGuiCol_Button},
    {UiColor::ButtonHovered, ImGuiCol_ButtonHovered},
    {UiColor::ButtonActive, ImGuiCol_ButtonActive},
    {UiColor::Header, ImGuiCol_Header},
    {UiColor::HeaderHovered, ImGuiCol_HeaderHovered},
    {UiColor::HeaderActive, ImGuiCol_HeaderActive},
    {UiColor::Separator, ImGuiCol_Separator},
    {UiColor::SeparatorHovered, ImGuiCol_SeparatorHovered},
    {UiColor::SeparatorActive, ImGuiCol_SeparatorActive},
    {UiColor::ResizeGrip, ImGuiCol_ResizeGrip},
    {UiColor::ResizeGripHovered, ImGuiCol_ResizeGripHovered},
    {UiColor::ResizeGripActive, ImGuiCol_ResizeGripActive},
    {UiColor::Tab, ImGuiCol_Tab},
    {UiColor::TabHovered, ImGuiCol_TabHovered},
    {UiColor::TabActive, ImGuiCol_TabActive},
    {UiColor::TabUnfocused, ImGuiCol_TabUnfocused},
    {UiColor::TabUnfocusedActive, ImGuiCol_TabUnfocusedActive},
    {UiColor::PlotLines, ImGuiCol_PlotLines},
    {UiColor::PlotLinesHovered, ImGuiCol_PlotLinesHovered},
    {UiColor::PlotHistogram, ImGuiCol_PlotHistogram},
    {UiColor::PlotHistogramHovered, ImGuiCol_PlotHistogramHovered},
    {UiColor::TableHeaderBackground, ImGuiCol_TableHeaderBg},
    {UiColor::TableBorderStrong, ImGuiCol_TableBorderStrong},
    {UiColor::TableBorderLight, ImGuiCol_TableBorderLight},
    {UiColor::TableRowBackground, ImGuiCol_TableRowBg},
    {UiColor::TableRowBackgroundAlt, ImGuiCol_TableRowBgAlt},
    {UiColor::TextSelectedBackground, ImGuiCol_TextSelectedBg},
    {UiColor::DragDropTarget, ImGuiCol_DragDropTarget},
    {UiColor::NavHighlight, ImGuiCol_NavHighlight},
    {UiColor::NavWindowingHighlight, ImGuiCol_NavWindowingHighlight},
    {UiColor::NavWindowingDimBackground, ImGuiCol_NavWindowingDimBg},
    {UiColor::ModalWindowDimBackground, ImGuiCol_ModalWindowDimBg},
};

constexpr std::pair<UiStyleVariable, ImGuiStyleVar> styleVariablePairs[] = {
    {UiStyleVariable::Alpha, ImGuiStyleVar_Alpha},
    {UiStyleVariable::DisabledAlpha, ImGuiStyleVar_DisabledAlpha},
    {UiStyleVariable::WindowRounding, ImGuiStyleVar_WindowRounding},
    {UiStyleVariable::WindowBorderSize, ImGuiStyleVar_WindowBorderSize},
    {UiStyleVariable::ChildRounding, ImGuiStyleVar_ChildRounding},
    {UiStyleVariable::ChildBorderSize, ImGuiStyleVar_ChildBorderSize},
    {UiStyleVariable::PopupRounding, ImGuiStyleVar_PopupRounding},
    {UiStyleVariable::PopupBorderSize, ImGuiStyleVar_PopupBorderSize},
    {UiStyleVariable::FrameRounding, ImGuiStyleVar_FrameRounding},
    {UiStyleVariable::FrameBorderSize, ImGuiStyleVar_FrameBorderSize},
    {UiStyleVariable::IndentSpacing, ImGuiStyleVar_IndentSpacing},
    {UiStyleVariable::ScrollbarSize, ImGuiStyleVar_ScrollbarSize},
    {UiStyleVariable::ScrollbarRounding, ImGuiStyleVar_ScrollbarRounding},
    {UiStyleVariable::GrabRounding, ImGuiStyleVar_GrabRounding},
    {UiStyleVariable::GrabMinSize, ImGuiStyleVar_GrabMinSize},
    {UiStyleVariable::TabRounding, ImGuiStyleVar_TabRounding},
    {UiStyleVariable::TabBorderSize, ImGuiStyleVar_TabBorderSize},
    {UiStyleVariable::TabBarBorderSize, ImGuiStyleVar_TabBarBorderSize},
    {UiStyleVariable::TabBarOverlineSize, ImGuiStyleVar_TabBarOverlineSize},
    {UiStyleVariable::ImageBorderSize, ImGuiStyleVar_ImageBorderSize},
    {UiStyleVariable::TableAngledHeadersAngle, ImGuiStyleVar_TableAngledHeadersAngle},
    {UiStyleVariable::SeparatorTextBorderSize, ImGuiStyleVar_SeparatorTextBorderSize},
};

constexpr std::pair<UiMouseCursor, ImGuiMouseCursor> mouseCursorPairs[] = {
    {UiMouseCursor::None, ImGuiMouseCursor_None},
    {UiMouseCursor::Arrow, ImGuiMouseCursor_Arrow},
    {UiMouseCursor::TextInput, ImGuiMouseCursor_TextInput},
    {UiMouseCursor::ResizeAll, ImGuiMouseCursor_ResizeAll},
    {UiMouseCursor::ResizeNS, ImGuiMouseCursor_ResizeNS},
    {UiMouseCursor::ResizeEW, ImGuiMouseCursor_ResizeEW},
    {UiMouseCursor::ResizeNESW, ImGuiMouseCursor_ResizeNESW},
    {UiMouseCursor::ResizeNWSE, ImGuiMouseCursor_ResizeNWSE},
    {UiMouseCursor::Hand, ImGuiMouseCursor_Hand},
    {UiMouseCursor::NotAllowed, ImGuiMouseCursor_NotAllowed},
};

constexpr std::pair<UiTableBgTarget, ImGuiTableBgTarget> tableBgTargetPairs[] = {
    {UiTableBgTarget::None, ImGuiTableBgTarget_None},
    {UiTableBgTarget::RowBg0, ImGuiTableBgTarget_RowBg0},
    {UiTableBgTarget::RowBg1, ImGuiTableBgTarget_RowBg1},
    {UiTableBgTarget::CellBg, ImGuiTableBgTarget_CellBg},
};

// O(1) lookup tables compiled from the pair tables: unmapped slots keep the
// enum's fallback, each pair fills its engine-value slot. The same pattern
// the window module's GLFW key map uses.

constexpr auto nativeKeyTable = [] {
    std::array<ImGuiKey, static_cast<std::size_t>(UiKey::RightSuper) + 1> table{};
    for (ImGuiKey &entry : table)
    {
        entry = ImGuiKey_None;
    }
    for (const auto &pair : keyPairs)
    {
        table[static_cast<std::size_t>(pair.first)] = pair.second;
    }
    return table;
}();

constexpr auto nativeGamepadButtonTable = [] {
    std::array<ImGuiKey, static_cast<std::size_t>(UiGamepadButton::Back) + 1> table{};
    for (ImGuiKey &entry : table)
    {
        entry = ImGuiKey_None;
    }
    for (const auto &pair : gamepadButtonPairs)
    {
        table[static_cast<std::size_t>(pair.first)] = pair.second;
    }
    return table;
}();

constexpr auto nativeColorTable = [] {
    std::array<ImGuiCol, static_cast<std::size_t>(UiColor::ModalWindowDimBackground) + 1> table{};
    for (ImGuiCol &entry : table)
    {
        entry = ImGuiCol_Text;
    }
    for (const auto &pair : colorPairs)
    {
        table[static_cast<std::size_t>(pair.first)] = pair.second;
    }
    return table;
}();

constexpr auto nativeStyleVariableTable = [] {
    std::array<ImGuiStyleVar, static_cast<std::size_t>(UiStyleVariable::SeparatorTextBorderSize) + 1> table{};
    for (ImGuiStyleVar &entry : table)
    {
        entry = ImGuiStyleVar_Alpha;
    }
    for (const auto &pair : styleVariablePairs)
    {
        table[static_cast<std::size_t>(pair.first)] = pair.second;
    }
    return table;
}();

constexpr auto nativeMouseCursorTable = [] {
    std::array<ImGuiMouseCursor, static_cast<std::size_t>(UiMouseCursor::NotAllowed) + 1> table{};
    for (ImGuiMouseCursor &entry : table)
    {
        entry = ImGuiMouseCursor_Arrow;
    }
    for (const auto &pair : mouseCursorPairs)
    {
        table[static_cast<std::size_t>(pair.first)] = pair.second;
    }
    return table;
}();

constexpr auto publicMouseCursorTable = [] {
    // ImGuiMouseCursor_None is -1, so the reverse table is indexed with
    // cursor + 1 (slot 0 is None).
    std::array<UiMouseCursor, static_cast<std::size_t>(ImGuiMouseCursor_COUNT) + 1> table{};
    for (UiMouseCursor &entry : table)
    {
        entry = UiMouseCursor::Arrow;
    }
    for (const auto &pair : mouseCursorPairs)
    {
        table[static_cast<std::size_t>(pair.second + 1)] = pair.first;
    }
    return table;
}();

constexpr auto nativeTableBgTargetTable = [] {
    std::array<ImGuiTableBgTarget, static_cast<std::size_t>(UiTableBgTarget::CellBg) + 1> table{};
    for (ImGuiTableBgTarget &entry : table)
    {
        entry = ImGuiTableBgTarget_None;
    }
    for (const auto &pair : tableBgTargetPairs)
    {
        table[static_cast<std::size_t>(pair.first)] = pair.second;
    }
    return table;
}();

constexpr FlagMapping windowFlagTable[] = {
    {static_cast<std::uint32_t>(UiWindowFlags::NoTitleBar), ImGuiWindowFlags_NoTitleBar},
    {static_cast<std::uint32_t>(UiWindowFlags::NoResize), ImGuiWindowFlags_NoResize},
    {static_cast<std::uint32_t>(UiWindowFlags::NoMove), ImGuiWindowFlags_NoMove},
    {static_cast<std::uint32_t>(UiWindowFlags::NoScrollbar), ImGuiWindowFlags_NoScrollbar},
    {static_cast<std::uint32_t>(UiWindowFlags::NoCollapse), ImGuiWindowFlags_NoCollapse},
    {static_cast<std::uint32_t>(UiWindowFlags::AlwaysAutoResize), ImGuiWindowFlags_AlwaysAutoResize},
    {static_cast<std::uint32_t>(UiWindowFlags::NoBackground), ImGuiWindowFlags_NoBackground},
    {static_cast<std::uint32_t>(UiWindowFlags::NoSavedSettings), ImGuiWindowFlags_NoSavedSettings},
    {static_cast<std::uint32_t>(UiWindowFlags::MenuBar), ImGuiWindowFlags_MenuBar},
    {static_cast<std::uint32_t>(UiWindowFlags::NoBringToFront), ImGuiWindowFlags_NoBringToFrontOnFocus},
    {static_cast<std::uint32_t>(UiWindowFlags::NoNavigation), ImGuiWindowFlags_NoNav},
    {static_cast<std::uint32_t>(UiWindowFlags::HorizontalScrollbar), ImGuiWindowFlags_HorizontalScrollbar},
    {static_cast<std::uint32_t>(UiWindowFlags::NoFocusOnAppearing), ImGuiWindowFlags_NoFocusOnAppearing},
    {static_cast<std::uint32_t>(UiWindowFlags::NoNavInputs), ImGuiWindowFlags_NoNavInputs},
    {static_cast<std::uint32_t>(UiWindowFlags::NoNavFocus), ImGuiWindowFlags_NoNavFocus},
};

constexpr FlagMapping childFlagTable[] = {
    {static_cast<std::uint32_t>(UiChildFlags::Border), ImGuiChildFlags_Border},
    {static_cast<std::uint32_t>(UiChildFlags::AlwaysUseWindowPadding), ImGuiChildFlags_AlwaysUseWindowPadding},
    {static_cast<std::uint32_t>(UiChildFlags::ResizeX), ImGuiChildFlags_ResizeX},
    {static_cast<std::uint32_t>(UiChildFlags::ResizeY), ImGuiChildFlags_ResizeY},
    {static_cast<std::uint32_t>(UiChildFlags::AutoResizeX), ImGuiChildFlags_AutoResizeX},
    {static_cast<std::uint32_t>(UiChildFlags::AutoResizeY), ImGuiChildFlags_AutoResizeY},
    {static_cast<std::uint32_t>(UiChildFlags::AlwaysAutoResize), ImGuiChildFlags_AlwaysAutoResize},
    {static_cast<std::uint32_t>(UiChildFlags::FrameStyle), ImGuiChildFlags_FrameStyle},
    {static_cast<std::uint32_t>(UiChildFlags::NavFlattened), ImGuiChildFlags_NavFlattened},
};

constexpr FlagMapping treeNodeFlagTable[] = {
    {static_cast<std::uint32_t>(UiTreeNodeFlags::Selected), ImGuiTreeNodeFlags_Selected},
    {static_cast<std::uint32_t>(UiTreeNodeFlags::Framed), ImGuiTreeNodeFlags_Framed},
    {static_cast<std::uint32_t>(UiTreeNodeFlags::AllowItemOverlap), ImGuiTreeNodeFlags_AllowItemOverlap},
    {static_cast<std::uint32_t>(UiTreeNodeFlags::NoTreePushOnOpen), ImGuiTreeNodeFlags_NoTreePushOnOpen},
    {static_cast<std::uint32_t>(UiTreeNodeFlags::NoAutoOpenOnLog), ImGuiTreeNodeFlags_NoAutoOpenOnLog},
    {static_cast<std::uint32_t>(UiTreeNodeFlags::DefaultOpen), ImGuiTreeNodeFlags_DefaultOpen},
    {static_cast<std::uint32_t>(UiTreeNodeFlags::OpenOnDoubleClick), ImGuiTreeNodeFlags_OpenOnDoubleClick},
    {static_cast<std::uint32_t>(UiTreeNodeFlags::OpenOnArrow), ImGuiTreeNodeFlags_OpenOnArrow},
    {static_cast<std::uint32_t>(UiTreeNodeFlags::Leaf), ImGuiTreeNodeFlags_Leaf},
    {static_cast<std::uint32_t>(UiTreeNodeFlags::Bullet), ImGuiTreeNodeFlags_Bullet},
    {static_cast<std::uint32_t>(UiTreeNodeFlags::FramePadding), ImGuiTreeNodeFlags_FramePadding},
    {static_cast<std::uint32_t>(UiTreeNodeFlags::SpanAvailWidth), ImGuiTreeNodeFlags_SpanAvailWidth},
    {static_cast<std::uint32_t>(UiTreeNodeFlags::SpanFullWidth), ImGuiTreeNodeFlags_SpanFullWidth},
    {static_cast<std::uint32_t>(UiTreeNodeFlags::SpanAllColumns), ImGuiTreeNodeFlags_SpanAllColumns},
    {static_cast<std::uint32_t>(UiTreeNodeFlags::NavLeftJumpsBackHere), ImGuiTreeNodeFlags_NavLeftJumpsBackHere},
    {static_cast<std::uint32_t>(UiTreeNodeFlags::CollapsingHeader), ImGuiTreeNodeFlags_CollapsingHeader},
};

constexpr FlagMapping selectableFlagTable[] = {
    {static_cast<std::uint32_t>(UiSelectableFlags::NoAutoClosePopups), ImGuiSelectableFlags_NoAutoClosePopups},
    {static_cast<std::uint32_t>(UiSelectableFlags::SpanAllColumns), ImGuiSelectableFlags_SpanAllColumns},
    {static_cast<std::uint32_t>(UiSelectableFlags::AllowDoubleClick), ImGuiSelectableFlags_AllowDoubleClick},
    {static_cast<std::uint32_t>(UiSelectableFlags::Disabled), ImGuiSelectableFlags_Disabled},
    {static_cast<std::uint32_t>(UiSelectableFlags::AllowItemOverlap), ImGuiSelectableFlags_AllowItemOverlap},
};

constexpr FlagMapping popupFlagTable[] = {
    {static_cast<std::uint32_t>(UiPopupFlags::MouseButtonLeft), ImGuiPopupFlags_MouseButtonLeft},
    {static_cast<std::uint32_t>(UiPopupFlags::MouseButtonRight), ImGuiPopupFlags_MouseButtonRight},
    {static_cast<std::uint32_t>(UiPopupFlags::MouseButtonMiddle), ImGuiPopupFlags_MouseButtonMiddle},
    {static_cast<std::uint32_t>(UiPopupFlags::NoOpenOverExistingPopup), ImGuiPopupFlags_NoOpenOverExistingPopup},
    {static_cast<std::uint32_t>(UiPopupFlags::NoOpenOverItems), ImGuiPopupFlags_NoOpenOverItems},
    {static_cast<std::uint32_t>(UiPopupFlags::AnyPopupId), ImGuiPopupFlags_AnyPopupId},
    {static_cast<std::uint32_t>(UiPopupFlags::AnyPopupLevel), ImGuiPopupFlags_AnyPopupLevel},
};

constexpr FlagMapping tabBarFlagTable[] = {
    {static_cast<std::uint32_t>(UiTabBarFlags::Reorderable), ImGuiTabBarFlags_Reorderable},
    {static_cast<std::uint32_t>(UiTabBarFlags::AutoSelectNewTabs), ImGuiTabBarFlags_AutoSelectNewTabs},
    {static_cast<std::uint32_t>(UiTabBarFlags::TabListPopupButton), ImGuiTabBarFlags_TabListPopupButton},
    {static_cast<std::uint32_t>(UiTabBarFlags::NoCloseWithMiddleMouseButton),
        ImGuiTabBarFlags_NoCloseWithMiddleMouseButton},
    {static_cast<std::uint32_t>(UiTabBarFlags::NoTabListScrollingButtons),
        ImGuiTabBarFlags_NoTabListScrollingButtons},
    {static_cast<std::uint32_t>(UiTabBarFlags::NoTooltip), ImGuiTabBarFlags_NoTooltip},
    {static_cast<std::uint32_t>(UiTabBarFlags::DrawSelectedOverline), ImGuiTabBarFlags_DrawSelectedOverline},
    {static_cast<std::uint32_t>(UiTabBarFlags::FittingPolicyResizeDown), ImGuiTabBarFlags_FittingPolicyResizeDown},
    {static_cast<std::uint32_t>(UiTabBarFlags::FittingPolicyScroll), ImGuiTabBarFlags_FittingPolicyScroll},
};

constexpr FlagMapping tabItemFlagTable[] = {
    {static_cast<std::uint32_t>(UiTabItemFlags::UnsavedDocument), ImGuiTabItemFlags_UnsavedDocument},
    {static_cast<std::uint32_t>(UiTabItemFlags::SetSelected), ImGuiTabItemFlags_SetSelected},
    {static_cast<std::uint32_t>(UiTabItemFlags::NoCloseWithMiddleMouseButton),
        ImGuiTabItemFlags_NoCloseWithMiddleMouseButton},
    {static_cast<std::uint32_t>(UiTabItemFlags::NoPushId), ImGuiTabItemFlags_NoPushId},
    {static_cast<std::uint32_t>(UiTabItemFlags::NoTooltip), ImGuiTabItemFlags_NoTooltip},
    {static_cast<std::uint32_t>(UiTabItemFlags::NoReorder), ImGuiTabItemFlags_NoReorder},
    {static_cast<std::uint32_t>(UiTabItemFlags::Leading), ImGuiTabItemFlags_Leading},
    {static_cast<std::uint32_t>(UiTabItemFlags::Trailing), ImGuiTabItemFlags_Trailing},
};

constexpr FlagMapping tableFlagTable[] = {
    {static_cast<std::uint32_t>(UiTableFlags::Resizable), ImGuiTableFlags_Resizable},
    {static_cast<std::uint32_t>(UiTableFlags::Reorderable), ImGuiTableFlags_Reorderable},
    {static_cast<std::uint32_t>(UiTableFlags::Hideable), ImGuiTableFlags_Hideable},
    {static_cast<std::uint32_t>(UiTableFlags::Sortable), ImGuiTableFlags_Sortable},
    {static_cast<std::uint32_t>(UiTableFlags::NoSavedSettings), ImGuiTableFlags_NoSavedSettings},
    {static_cast<std::uint32_t>(UiTableFlags::ContextMenuInBody), ImGuiTableFlags_ContextMenuInBody},
    {static_cast<std::uint32_t>(UiTableFlags::RowBackground), ImGuiTableFlags_RowBg},
    {static_cast<std::uint32_t>(UiTableFlags::BordersInnerHorizontal), ImGuiTableFlags_BordersInnerH},
    {static_cast<std::uint32_t>(UiTableFlags::BordersOuterHorizontal), ImGuiTableFlags_BordersOuterH},
    {static_cast<std::uint32_t>(UiTableFlags::BordersInnerVertical), ImGuiTableFlags_BordersInnerV},
    {static_cast<std::uint32_t>(UiTableFlags::BordersOuterVertical), ImGuiTableFlags_BordersOuterV},
    {static_cast<std::uint32_t>(UiTableFlags::NoBordersInBody), ImGuiTableFlags_NoBordersInBody},
    {static_cast<std::uint32_t>(UiTableFlags::NoBordersInBodyUntilResize), ImGuiTableFlags_NoBordersInBodyUntilResize},
    {static_cast<std::uint32_t>(UiTableFlags::SizingFixedFit), ImGuiTableFlags_SizingFixedFit},
    {static_cast<std::uint32_t>(UiTableFlags::SizingFixedSame), ImGuiTableFlags_SizingFixedSame},
    {static_cast<std::uint32_t>(UiTableFlags::SizingStretchProp), ImGuiTableFlags_SizingStretchProp},
    {static_cast<std::uint32_t>(UiTableFlags::SizingStretchSame), ImGuiTableFlags_SizingStretchSame},
    {static_cast<std::uint32_t>(UiTableFlags::NoHostExtendX), ImGuiTableFlags_NoHostExtendX},
    {static_cast<std::uint32_t>(UiTableFlags::NoHostExtendY), ImGuiTableFlags_NoHostExtendY},
    {static_cast<std::uint32_t>(UiTableFlags::NoKeepColumnsVisible), ImGuiTableFlags_NoKeepColumnsVisible},
    {static_cast<std::uint32_t>(UiTableFlags::PreciseWidths), ImGuiTableFlags_PreciseWidths},
    {static_cast<std::uint32_t>(UiTableFlags::NoClip), ImGuiTableFlags_NoClip},
    {static_cast<std::uint32_t>(UiTableFlags::PadOuterX), ImGuiTableFlags_PadOuterX},
    {static_cast<std::uint32_t>(UiTableFlags::NoPadOuterX), ImGuiTableFlags_NoPadOuterX},
    {static_cast<std::uint32_t>(UiTableFlags::NoPadInnerX), ImGuiTableFlags_NoPadInnerX},
    {static_cast<std::uint32_t>(UiTableFlags::ScrollX), ImGuiTableFlags_ScrollX},
    {static_cast<std::uint32_t>(UiTableFlags::ScrollY), ImGuiTableFlags_ScrollY},
    {static_cast<std::uint32_t>(UiTableFlags::SortMulti), ImGuiTableFlags_SortMulti},
    {static_cast<std::uint32_t>(UiTableFlags::SortTristate), ImGuiTableFlags_SortTristate},
};

constexpr FlagMapping tableColumnFlagTable[] = {
    {static_cast<std::uint32_t>(UiTableColumnFlags::DefaultSort), ImGuiTableColumnFlags_DefaultSort},
    {static_cast<std::uint32_t>(UiTableColumnFlags::IndentEnable), ImGuiTableColumnFlags_IndentEnable},
    {static_cast<std::uint32_t>(UiTableColumnFlags::NoHeaderLabel), ImGuiTableColumnFlags_NoHeaderLabel},
    {static_cast<std::uint32_t>(UiTableColumnFlags::NoHeaderWidth), ImGuiTableColumnFlags_NoHeaderWidth},
    {static_cast<std::uint32_t>(UiTableColumnFlags::NoHide), ImGuiTableColumnFlags_NoHide},
    {static_cast<std::uint32_t>(UiTableColumnFlags::NoClip), ImGuiTableColumnFlags_NoClip},
    {static_cast<std::uint32_t>(UiTableColumnFlags::NoSort), ImGuiTableColumnFlags_NoSort},
    {static_cast<std::uint32_t>(UiTableColumnFlags::NoSortAscending), ImGuiTableColumnFlags_NoSortAscending},
    {static_cast<std::uint32_t>(UiTableColumnFlags::NoSortDescending), ImGuiTableColumnFlags_NoSortDescending},
    {static_cast<std::uint32_t>(UiTableColumnFlags::NoReorder), ImGuiTableColumnFlags_NoReorder},
    {static_cast<std::uint32_t>(UiTableColumnFlags::NoResize), ImGuiTableColumnFlags_NoResize},
    {static_cast<std::uint32_t>(UiTableColumnFlags::WidthFixed), ImGuiTableColumnFlags_WidthFixed},
    {static_cast<std::uint32_t>(UiTableColumnFlags::WidthStretch), ImGuiTableColumnFlags_WidthStretch},
};

constexpr FlagMapping tableRowFlagTable[] = {
    {static_cast<std::uint32_t>(UiTableRowFlags::Headers), ImGuiTableRowFlags_Headers},
};

constexpr FlagMapping colorEditFlagTable[] = {
    {static_cast<std::uint32_t>(UiColorEditFlags::NoAlpha), ImGuiColorEditFlags_NoAlpha},
    {static_cast<std::uint32_t>(UiColorEditFlags::NoPicker), ImGuiColorEditFlags_NoPicker},
    {static_cast<std::uint32_t>(UiColorEditFlags::NoOptions), ImGuiColorEditFlags_NoOptions},
    {static_cast<std::uint32_t>(UiColorEditFlags::NoSmallPreview), ImGuiColorEditFlags_NoSmallPreview},
    {static_cast<std::uint32_t>(UiColorEditFlags::NoInputs), ImGuiColorEditFlags_NoInputs},
    {static_cast<std::uint32_t>(UiColorEditFlags::NoTooltip), ImGuiColorEditFlags_NoTooltip},
    {static_cast<std::uint32_t>(UiColorEditFlags::NoDragDrop), ImGuiColorEditFlags_NoDragDrop},
    {static_cast<std::uint32_t>(UiColorEditFlags::NoBorder), ImGuiColorEditFlags_NoBorder},
    {static_cast<std::uint32_t>(UiColorEditFlags::AlphaBar), ImGuiColorEditFlags_AlphaBar},
    {static_cast<std::uint32_t>(UiColorEditFlags::AlphaPreview), ImGuiColorEditFlags_AlphaPreview},
    {static_cast<std::uint32_t>(UiColorEditFlags::AlphaPreviewHalf), ImGuiColorEditFlags_AlphaPreviewHalf},
    {static_cast<std::uint32_t>(UiColorEditFlags::DisplayRGB), ImGuiColorEditFlags_DisplayRGB},
    {static_cast<std::uint32_t>(UiColorEditFlags::DisplayHSV), ImGuiColorEditFlags_DisplayHSV},
    {static_cast<std::uint32_t>(UiColorEditFlags::DisplayHex), ImGuiColorEditFlags_DisplayHex},
    {static_cast<std::uint32_t>(UiColorEditFlags::Uint8), ImGuiColorEditFlags_Uint8},
    {static_cast<std::uint32_t>(UiColorEditFlags::Float), ImGuiColorEditFlags_Float},
    {static_cast<std::uint32_t>(UiColorEditFlags::PickerHueBar), ImGuiColorEditFlags_PickerHueBar},
    {static_cast<std::uint32_t>(UiColorEditFlags::PickerHueWheel), ImGuiColorEditFlags_PickerHueWheel},
    {static_cast<std::uint32_t>(UiColorEditFlags::InputRGB), ImGuiColorEditFlags_InputRGB},
    {static_cast<std::uint32_t>(UiColorEditFlags::InputHSV), ImGuiColorEditFlags_InputHSV},
};

} // namespace

// Dense enums index their lookup tables directly; out-of-range values keep
// the fallback the previous switches returned.

ImGuiKey nativeKey(UiKey key) noexcept
{
    const std::size_t index = static_cast<std::size_t>(key);
    return index < nativeKeyTable.size() ? nativeKeyTable[index] : ImGuiKey_None;
}

ImGuiKey nativeGamepadButton(UiGamepadButton button) noexcept
{
    const std::size_t index = static_cast<std::size_t>(button);
    return index < nativeGamepadButtonTable.size() ? nativeGamepadButtonTable[index] : ImGuiKey_None;
}

ImGuiCol nativeColor(UiColor color) noexcept
{
    const std::size_t index = static_cast<std::size_t>(color);
    return index < nativeColorTable.size() ? nativeColorTable[index] : ImGuiCol_Text;
}

ImGuiStyleVar nativeStyleVariable(UiStyleVariable variable) noexcept
{
    const std::size_t index = static_cast<std::size_t>(variable);
    return index < nativeStyleVariableTable.size() ? nativeStyleVariableTable[index] : ImGuiStyleVar_Alpha;
}

ImGuiMouseCursor nativeMouseCursor(UiMouseCursor cursor) noexcept
{
    const std::size_t index = static_cast<std::size_t>(cursor);
    return index < nativeMouseCursorTable.size() ? nativeMouseCursorTable[index] : ImGuiMouseCursor_Arrow;
}

UiMouseCursor publicMouseCursor(ImGuiMouseCursor cursor) noexcept
{
    const int index = static_cast<int>(cursor) + 1;
    return index >= 0 && index < static_cast<int>(publicMouseCursorTable.size())
        ? publicMouseCursorTable[static_cast<std::size_t>(index)]
        : UiMouseCursor::Arrow;
}

ImGuiTableBgTarget nativeTableBgTarget(UiTableBgTarget target) noexcept
{
    const std::size_t index = static_cast<std::size_t>(target);
    return index < nativeTableBgTargetTable.size() ? nativeTableBgTargetTable[index] : ImGuiTableBgTarget_None;
}

ImGuiWindowFlags nativeWindowFlags(UiWindowFlags flags) noexcept
{
    return static_cast<ImGuiWindowFlags>(
        mapFlags(static_cast<std::uint32_t>(flags), windowFlagTable));
}

ImGuiChildFlags nativeChildFlags(UiChildFlags flags) noexcept
{
    return static_cast<ImGuiChildFlags>(mapFlags(static_cast<std::uint32_t>(flags), childFlagTable));
}

ImGuiTreeNodeFlags nativeTreeNodeFlags(UiTreeNodeFlags flags) noexcept
{
    return static_cast<ImGuiTreeNodeFlags>(
        mapFlags(static_cast<std::uint32_t>(flags), treeNodeFlagTable));
}

ImGuiSelectableFlags nativeSelectableFlags(UiSelectableFlags flags) noexcept
{
    return static_cast<ImGuiSelectableFlags>(
        mapFlags(static_cast<std::uint32_t>(flags), selectableFlagTable));
}

ImGuiPopupFlags nativePopupFlags(UiPopupFlags flags) noexcept
{
    return static_cast<ImGuiPopupFlags>(mapFlags(static_cast<std::uint32_t>(flags), popupFlagTable));
}

// UiPopupFlags for the BeginPopup/BeginPopupModal calls. Those two ImGui
// entry points take ImGuiWindowFlags (extra window flags), not
// ImGuiPopupFlags: the mouse-button masks and open-behaviour bits are
// open-request options with no Begin-side meaning, and passing them straight
// through would collide with unrelated window-flag bits (for example
// AnyPopupId's 1<<10 is ImGuiWindowFlags_MenuBar). The popup window therefore
// keeps ImGui's own defaults.
ImGuiWindowFlags nativePopupWindowFlags(UiPopupFlags flags) noexcept
{
    (void)flags;
    return 0;
}

// UiPopupFlags for the beginPopupContextItem/Window/Void helpers. ImGui's
// context-popup helpers expect exactly one trigger button in the low bits
// (left 0, right 1, middle 2); UiPopupFlags::None (no button selected) and
// the composite masks cannot express that, so they fall back to the
// context-menu convention: the right button, which is also ImGui's own
// default for these helpers.
ImGuiPopupFlags nativeContextMenuFlags(UiPopupFlags flags) noexcept
{
    const std::uint32_t buttonBits = static_cast<std::uint32_t>(flags)
        & static_cast<std::uint32_t>(UiPopupFlags::MouseButtonMaskLeftMiddleRight);
    ImGuiPopupFlags result = nativePopupFlags(static_cast<UiPopupFlags>(
        static_cast<std::uint32_t>(flags)
        & ~static_cast<std::uint32_t>(UiPopupFlags::MouseButtonMaskLeftMiddleRight)));
    if (buttonBits == static_cast<std::uint32_t>(UiPopupFlags::MouseButtonMiddle))
        result |= ImGuiPopupFlags_MouseButtonMiddle;
    else if (buttonBits != static_cast<std::uint32_t>(UiPopupFlags::MouseButtonLeft))
        result |= ImGuiPopupFlags_MouseButtonRight;
    return result;
}

ImGuiTabBarFlags nativeTabBarFlags(UiTabBarFlags flags) noexcept
{
    return static_cast<ImGuiTabBarFlags>(mapFlags(static_cast<std::uint32_t>(flags), tabBarFlagTable));
}

ImGuiTabItemFlags nativeTabItemFlags(UiTabItemFlags flags) noexcept
{
    return static_cast<ImGuiTabItemFlags>(mapFlags(static_cast<std::uint32_t>(flags), tabItemFlagTable));
}

ImGuiTableFlags nativeTableFlags(UiTableFlags flags) noexcept
{
    return static_cast<ImGuiTableFlags>(mapFlags(static_cast<std::uint32_t>(flags), tableFlagTable));
}

ImGuiTableColumnFlags nativeTableColumnFlags(UiTableColumnFlags flags) noexcept
{
    return static_cast<ImGuiTableColumnFlags>(
        mapFlags(static_cast<std::uint32_t>(flags), tableColumnFlagTable));
}

ImGuiTableRowFlags nativeTableRowFlags(UiTableRowFlags flags) noexcept
{
    return static_cast<ImGuiTableRowFlags>(mapFlags(static_cast<std::uint32_t>(flags), tableRowFlagTable));
}

ImGuiColorEditFlags nativeColorEditFlags(UiColorEditFlags flags) noexcept
{
    return static_cast<ImGuiColorEditFlags>(mapFlags(static_cast<std::uint32_t>(flags), colorEditFlagTable));
}

void applyStyle(UiStyle style) noexcept
{
    switch (style)
    {
    case UiStyle::Dark:
        ImGui::StyleColorsDark();
        break;
    case UiStyle::Light:
        ImGui::StyleColorsLight();
        break;
    case UiStyle::Classic:
        ImGui::StyleColorsClassic();
        break;
    }
}

} // namespace backend
} // namespace ui
} // namespace engine

#endif // ENGINE_UI_BACKEND_IMGUI
