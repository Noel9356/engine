// Tab bars and tables.
//
// Tab bars: beginTabBar/endTabBar bracket a strip; each tab is
// beginTabItem/endTabItem (always paired, even when begin returned false).
// Tables: beginTable/endTable bracket a table; rows advance with
// tableNextRow, columns with tableNextColumn or tableSetColumnIndex;
// tableSetupColumn configures each column before the first row.

#include "ui_backend.hpp"

#include <cstdint>
#include <limits>

namespace engine
{
namespace ui
{
namespace backend
{

#if defined(ENGINE_UI_BACKEND_IMGUI)

bool beginTabBar(UiModuleState &state, UiContextHandle handle, const char *name, UiTabBarFlags flags)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr || name == nullptr)
        return false;
    return ImGui::BeginTabBar(name, nativeTabBarFlags(flags));
}

void endTabBar(UiModuleState &state, UiContextHandle handle)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr)
        return;
    ImGui::EndTabBar();
}

bool beginTabItem(UiModuleState &state, UiContextHandle handle, const char *label, bool *open, UiTabItemFlags flags)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr || label == nullptr)
        return false;
    return ImGui::BeginTabItem(label, open, nativeTabItemFlags(flags));
}

void endTabItem(UiModuleState &state, UiContextHandle handle)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr)
        return;
    ImGui::EndTabItem();
}

void setTabItemClosed(UiModuleState &state, UiContextHandle handle, const char *label)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr || label == nullptr)
        return;
    ImGui::SetTabItemClosed(label);
}

bool beginTable(UiModuleState &state, UiContextHandle handle, const char *name, std::uint32_t columns,
    UiTableFlags flags, float outerSizeX, float outerSizeY, float innerWidth)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr || name == nullptr || columns == 0
        || columns > static_cast<std::uint32_t>(std::numeric_limits<int>::max()))
        return false;
    return ImGui::BeginTable(name, static_cast<int>(columns), nativeTableFlags(flags),
        ImVec2(outerSizeX, outerSizeY), innerWidth);
}

void endTable(UiModuleState &state, UiContextHandle handle)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr)
        return;
    ImGui::EndTable();
}

void tableNextRow(UiModuleState &state, UiContextHandle handle, UiTableRowFlags flags, float minRowHeight)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr)
        return;
    ImGui::TableNextRow(nativeTableRowFlags(flags), minRowHeight);
}

bool tableNextColumn(UiModuleState &state, UiContextHandle handle)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr)
        return false;
    return ImGui::TableNextColumn();
}

bool tableSetColumnIndex(UiModuleState &state, UiContextHandle handle, std::uint32_t columnIndex)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr)
        return false;
    return ImGui::TableSetColumnIndex(static_cast<int>(columnIndex));
}

void tableSetupColumn(UiModuleState &state, UiContextHandle handle, const char *label, UiTableColumnFlags flags,
    float initWidthOrWeight, std::uint32_t identifier)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr || label == nullptr)
        return;
    ImGui::TableSetupColumn(label, nativeTableColumnFlags(flags), initWidthOrWeight,
        static_cast<ImGuiID>(identifier));
}

void tableSetupScrollFreeze(UiModuleState &state, UiContextHandle handle, std::uint32_t columns, std::uint32_t rows)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr)
        return;
    if (columns > static_cast<std::uint32_t>(std::numeric_limits<int>::max())
        || rows > static_cast<std::uint32_t>(std::numeric_limits<int>::max()))
        return;
    ImGui::TableSetupScrollFreeze(static_cast<int>(columns), static_cast<int>(rows));
}

void tableHeadersRow(UiModuleState &state, UiContextHandle handle)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr)
        return;
    ImGui::TableHeadersRow();
}

void tableHeader(UiModuleState &state, UiContextHandle handle, const char *label)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr || label == nullptr)
        return;
    ImGui::TableHeader(label);
}

std::int32_t tableColumnCount(UiModuleState &state, UiContextHandle handle)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr)
        return 0;
    return ImGui::TableGetColumnCount();
}

std::int32_t tableColumnIndex(UiModuleState &state, UiContextHandle handle)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr)
        return 0;
    return ImGui::TableGetColumnIndex();
}

std::int32_t tableRowIndex(UiModuleState &state, UiContextHandle handle)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr)
        return 0;
    return ImGui::TableGetRowIndex();
}

const char *tableColumnName(UiModuleState &state, UiContextHandle handle, std::int32_t columnIndex)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr)
        return nullptr;
    // -1 selects the current column (ImGui convention); any other index must
    // name a live column, because ImGui's TableGetColumnName indexes the
    // column span without a bounds check of its own.
    if (columnIndex < -1 || columnIndex >= ImGui::TableGetColumnCount())
        return nullptr;
    return ImGui::TableGetColumnName(columnIndex);
}

bool tableColumnIsEnabled(UiModuleState &state, UiContextHandle handle, std::int32_t columnIndex)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr)
        return false;
    if (columnIndex < -1 || columnIndex >= ImGui::TableGetColumnCount())
        return false;
    return (ImGui::TableGetColumnFlags(columnIndex) & ImGuiTableColumnFlags_IsEnabled) != 0;
}

bool tableColumnIsSorted(UiModuleState &state, UiContextHandle handle, std::int32_t columnIndex)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr)
        return false;
    if (columnIndex < -1 || columnIndex >= ImGui::TableGetColumnCount())
        return false;
    return (ImGui::TableGetColumnFlags(columnIndex) & ImGuiTableColumnFlags_IsSorted) != 0;
}

void tableSetBgColor(UiModuleState &state, UiContextHandle handle, UiTableBgTarget target, std::uint32_t color)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr)
        return;
    ImGui::TableSetBgColor(nativeTableBgTarget(target), static_cast<ImU32>(color));
}

#endif // ENGINE_UI_BACKEND_IMGUI

} // namespace backend
} // namespace ui
} // namespace engine
