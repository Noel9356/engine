// Layout primitives: child windows, groups, indent, dummy, tree nodes,
// collapsing headers, and disabled sections.
//
// All calls guard through frameContext; layout calls outside an active
// frame are silently ignored (no ImGui state is mutated). Tree-node pop
// must pair with
// every treeNode/treeNodeEx that returned true; collapsingHeader never needs
// a pop because it sets the NoTreePushOnOpen flag internally.

#include "ui_backend.hpp"

#include <cmath>

namespace engine
{
namespace ui
{
namespace backend
{

#if defined(ENGINE_UI_BACKEND_IMGUI)

bool beginChild(UiModuleState &state, UiContextHandle handle, const char *name, float width, float height,
    UiChildFlags flags)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr || name == nullptr || !std::isfinite(width) || !std::isfinite(height))
        return false;
    return ImGui::BeginChild(name, ImVec2(width, height), nativeChildFlags(flags));
}

void endChild(UiModuleState &state, UiContextHandle handle)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr)
        return;
    ImGui::EndChild();
}

void beginGroup(UiModuleState &state, UiContextHandle handle)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr)
        return;
    ImGui::BeginGroup();
}

void endGroup(UiModuleState &state, UiContextHandle handle)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr)
        return;
    ImGui::EndGroup();
}

void indent(UiModuleState &state, UiContextHandle handle, float width)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr || !std::isfinite(width))
        return;
    ImGui::Indent(width);
}

void unindent(UiModuleState &state, UiContextHandle handle, float width)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr || !std::isfinite(width))
        return;
    ImGui::Unindent(width);
}

bool treeNode(UiModuleState &state, UiContextHandle handle, const char *label)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr || label == nullptr)
        return false;
    return ImGui::TreeNode(label);
}

bool treeNodeEx(UiModuleState &state, UiContextHandle handle, const char *label, UiTreeNodeFlags flags)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr || label == nullptr)
        return false;
    return ImGui::TreeNodeEx(label, nativeTreeNodeFlags(flags));
}

void treePop(UiModuleState &state, UiContextHandle handle)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr)
        return;
    ImGui::TreePop();
}

void setNextItemOpen(UiModuleState &state, UiContextHandle handle, bool open)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr)
        return;
    ImGui::SetNextItemOpen(open, ImGuiCond_Always);
}

bool collapsingHeader(UiModuleState &state, UiContextHandle handle, const char *label, UiTreeNodeFlags flags)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr || label == nullptr)
        return false;
    return ImGui::CollapsingHeader(label, nativeTreeNodeFlags(flags));
}

bool collapsingHeaderBool(UiModuleState &state, UiContextHandle handle, const char *label, bool *open,
    UiTreeNodeFlags flags)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr || label == nullptr || open == nullptr)
        return false;
    return ImGui::CollapsingHeader(label, open, nativeTreeNodeFlags(flags));
}

void beginDisabled(UiModuleState &state, UiContextHandle handle, bool disabled)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr)
        return;
    ImGui::BeginDisabled(disabled);
}

void endDisabled(UiModuleState &state, UiContextHandle handle)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr)
        return;
    ImGui::EndDisabled();
}

#endif // ENGINE_UI_BACKEND_IMGUI

} // namespace backend
} // namespace ui
} // namespace engine
