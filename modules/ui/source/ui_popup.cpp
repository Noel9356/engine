// Popups, modal dialogs, menu bars, menu items, tooltips.
//
// Popup open/close pairs follow ImGui's contract: openPopup queues an open
// request that beginPopup consumes; closeCurrentPopup closes the popup that
// owns the current item. beginPopup*/endPopup must be paired even when the
// begin call returned false (ImGui tolerates the spurious endPopup).

#include "ui_backend.hpp"

#include <cstdint>

namespace engine
{
namespace ui
{
namespace backend
{

#if defined(ENGINE_UI_BACKEND_IMGUI)

void openPopup(UiModuleState &state, UiContextHandle handle, const char *name, UiPopupFlags flags)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr || name == nullptr)
        return;
    ImGui::OpenPopup(name, nativePopupFlags(flags));
}

void openPopupId(UiModuleState &state, UiContextHandle handle, std::uint32_t identifier, UiPopupFlags flags)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr)
        return;
    ImGui::OpenPopup(static_cast<ImGuiID>(identifier), nativePopupFlags(flags));
}

bool beginPopup(UiModuleState &state, UiContextHandle handle, const char *name, UiPopupFlags flags)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr || name == nullptr)
        return false;
    return ImGui::BeginPopup(name, nativePopupWindowFlags(flags));
}

bool beginPopupModal(UiModuleState &state, UiContextHandle handle, const char *name, bool *open, UiPopupFlags flags)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr || name == nullptr)
        return false;
    return ImGui::BeginPopupModal(name, open, nativePopupWindowFlags(flags));
}

bool beginPopupContextItem(UiModuleState &state, UiContextHandle handle, const char *name, UiPopupFlags flags)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr)
        return false;
    return ImGui::BeginPopupContextItem(name, nativeContextMenuFlags(flags));
}

bool beginPopupContextWindow(UiModuleState &state, UiContextHandle handle, const char *name, UiPopupFlags flags)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr)
        return false;
    return ImGui::BeginPopupContextWindow(name, nativeContextMenuFlags(flags));
}

bool beginPopupContextVoid(UiModuleState &state, UiContextHandle handle, const char *name, UiPopupFlags flags)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr)
        return false;
    return ImGui::BeginPopupContextVoid(name, nativeContextMenuFlags(flags));
}

void endPopup(UiModuleState &state, UiContextHandle handle)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr)
        return;
    ImGui::EndPopup();
}

void closeCurrentPopup(UiModuleState &state, UiContextHandle handle)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr)
        return;
    ImGui::CloseCurrentPopup();
}

bool isPopupOpen(UiModuleState &state, UiContextHandle handle, const char *name, UiPopupFlags flags)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr || name == nullptr)
        return false;
    return ImGui::IsPopupOpen(name, nativePopupFlags(flags));
}

bool beginMenuBar(UiModuleState &state, UiContextHandle handle)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr)
        return false;
    return ImGui::BeginMenuBar();
}

void endMenuBar(UiModuleState &state, UiContextHandle handle)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr)
        return;
    ImGui::EndMenuBar();
}

bool beginMenu(UiModuleState &state, UiContextHandle handle, const char *label, bool enabled)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr || label == nullptr)
        return false;
    return ImGui::BeginMenu(label, enabled);
}

void endMenu(UiModuleState &state, UiContextHandle handle)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr)
        return;
    ImGui::EndMenu();
}

bool menuItem(UiModuleState &state, UiContextHandle handle, const char *label, const char *shortcut,
    bool *selected, bool enabled)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr || label == nullptr)
        return false;
    return ImGui::MenuItem(label, shortcut, selected, enabled);
}

bool menuItemActivated(UiModuleState &state, UiContextHandle handle, const char *label, const char *shortcut,
    bool enabled)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr || label == nullptr)
        return false;
    return ImGui::MenuItem(label, shortcut, false, enabled);
}

void setTooltip(UiModuleState &state, UiContextHandle handle, const char *value)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr || value == nullptr)
        return;
    ImGui::SetTooltip("%s", value);
}

void beginTooltip(UiModuleState &state, UiContextHandle handle)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr)
        return;
    ImGui::BeginTooltip();
}

void endTooltip(UiModuleState &state, UiContextHandle handle)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr)
        return;
    ImGui::EndTooltip();
}

#endif // ENGINE_UI_BACKEND_IMGUI

} // namespace backend
} // namespace ui
} // namespace engine
