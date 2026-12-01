// Windows, widgets, vector sliders/drags, color edits, plots, item state
// queries.
//
// Every call resolves its context through frameContext (thread and
// active-frame guard) and forwards to the matching ImGui:: function.
// Calls outside an active frame are silently ignored. Fallible widget
// calls validate their arguments before touching ImGui so the consumer's
// state is not mutated by a rejected call.

#include "ui_backend.hpp"

#include <algorithm>
#include <climits>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>

namespace engine
{
namespace ui
{
namespace backend
{

#if defined(ENGINE_UI_BACKEND_IMGUI)

// ImGui printf-style display formats the numeric widgets resolve a null
// caller format to; named so the defaults live in exactly one place.
constexpr const char *defaultFloatFormat   = "%.3f";
constexpr const char *defaultIntegerFormat = "%d";

// --- Windows ---------------------------------------------------------------

bool beginWindow(UiModuleState &state, UiContextHandle handle, const char *name, bool *open, UiWindowFlags flags)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr || name == nullptr)
        return false;
    return ImGui::Begin(name, open, nativeWindowFlags(flags));
}

void endWindow(UiModuleState &state, UiContextHandle handle)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr)
        return;
    ImGui::End();
}

// --- Text and spacing ------------------------------------------------------

void text(UiModuleState &state, UiContextHandle handle, const char *value)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr || value == nullptr)
        return;
    ImGui::TextUnformatted(value);
}

void textColored(UiModuleState &state, UiContextHandle handle, float red, float green, float blue, float alpha,
    const char *value)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr || value == nullptr || !std::isfinite(red) || !std::isfinite(green) || !std::isfinite(blue)
        || !std::isfinite(alpha))
        return;
    ImGui::TextColored(ImVec4(red, green, blue, alpha), "%s", value);
}

void bulletText(UiModuleState &state, UiContextHandle handle, const char *value)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr || value == nullptr)
        return;
    ImGui::BulletText("%s", value);
}

void separator(UiModuleState &state, UiContextHandle handle)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr)
        return;
    ImGui::Separator();
}

void sameLine(UiModuleState &state, UiContextHandle handle)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr)
        return;
    ImGui::SameLine();
}

void spacing(UiModuleState &state, UiContextHandle handle)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr)
        return;
    ImGui::Spacing();
}

void newLine(UiModuleState &state, UiContextHandle handle)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr)
        return;
    ImGui::NewLine();
}

void dummy(UiModuleState &state, UiContextHandle handle, float width, float height)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr || !std::isfinite(width) || !std::isfinite(height))
        return;
    ImGui::Dummy(ImVec2(width, height));
}

// --- Buttons and selects ---------------------------------------------------

bool button(UiModuleState &state, UiContextHandle handle, const char *label, float width, float height)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr || label == nullptr || !std::isfinite(width) || !std::isfinite(height))
        return false;
    return ImGui::Button(label, ImVec2(width, height));
}

bool checkbox(UiModuleState &state, UiContextHandle handle, const char *label, bool *value)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr || label == nullptr || value == nullptr)
        return false;
    return ImGui::Checkbox(label, value);
}

bool selectable(UiModuleState &state, UiContextHandle handle, const char *label, bool *selected, float width,
    float height)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr || label == nullptr || selected == nullptr || !std::isfinite(width)
        || !std::isfinite(height))
        return false;
    const bool activated = ImGui::Selectable(label, *selected, ImGuiSelectableFlags_None, ImVec2(width, height));
    if (activated)
        *selected = !*selected;
    return activated;
}

bool selectableEx(UiModuleState &state, UiContextHandle handle, const char *label, const bool *selected,
    float width, float height, UiSelectableFlags flags)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr || label == nullptr || selected == nullptr || !std::isfinite(width)
        || !std::isfinite(height))
        return false;
    return ImGui::Selectable(label, *selected, nativeSelectableFlags(flags), ImVec2(width, height));
}

bool radioButton(UiModuleState &state, UiContextHandle handle, const char *label, std::int32_t *value,
    std::int32_t buttonValue)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr || label == nullptr || value == nullptr)
        return false;
    int nativeValue = static_cast<int>(*value);
    const bool changed = ImGui::RadioButton(label, &nativeValue, static_cast<int>(buttonValue));
    *value = static_cast<std::int32_t>(nativeValue);
    return changed;
}

void progressBar(UiModuleState &state, UiContextHandle handle, float fraction, float width, float height,
    const char *overlay)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr || !std::isfinite(fraction) || !std::isfinite(width) || !std::isfinite(height))
        return;
    ImGui::ProgressBar(std::clamp(fraction, 0.0f, 1.0f), ImVec2(width, height), overlay);
}

void image(UiModuleState &state, UiContextHandle handle, UiTextureHandle texture, float width, float height,
    float uv0x, float uv0y, float uv1x, float uv1y)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr || !std::isfinite(width) || !std::isfinite(height))
        return;
    ImGui::Image(static_cast<ImTextureID>(texture), ImVec2(width, height), ImVec2(uv0x, uv0y), ImVec2(uv1x, uv1y));
}

// --- Numeric widgets -------------------------------------------------------

bool sliderFloat(UiModuleState &state, UiContextHandle handle, const char *label, float *value, float minimum,
    float maximum, const char *format)
{
    UiContextRecord *record = frameContext(state, handle);
    // ImGui's slider math requires the range within +/-FLT_MAX/2 (so
    // v_max - v_min stays finite; the vendored SliderBehavior asserts it) and
    // a finite current value; anything else is dropped.
    if (record == nullptr || label == nullptr || value == nullptr || !std::isfinite(*value)
        || !std::isfinite(minimum) || !std::isfinite(maximum) || minimum > maximum
        || minimum < -std::numeric_limits<float>::max() / 2.0f
        || maximum > std::numeric_limits<float>::max() / 2.0f)
        return false;
    return ImGui::SliderFloat(label, value, minimum, maximum, format != nullptr ? format : defaultFloatFormat);
}

bool inputText(UiModuleState &state, UiContextHandle handle, const char *label, char *buffer,
    std::uint32_t bufferSize)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr || label == nullptr || buffer == nullptr || bufferSize == 0)
        return false;
    return ImGui::InputText(label, buffer, static_cast<std::size_t>(bufferSize));
}

bool inputInt(UiModuleState &state, UiContextHandle handle, const char *label, std::int32_t *value,
    std::int32_t step, std::int32_t fastStep)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr || label == nullptr || value == nullptr || step < 0 || fastStep < 0)
        return false;
    int nativeValue = static_cast<int>(*value);
    const bool changed = ImGui::InputInt(label, &nativeValue, static_cast<int>(step), static_cast<int>(fastStep));
    *value = static_cast<std::int32_t>(nativeValue);
    return changed;
}

bool inputFloat(UiModuleState &state, UiContextHandle handle, const char *label, float *value, const char *format)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr || label == nullptr || value == nullptr || !std::isfinite(*value))
        return false;
    return ImGui::InputFloat(label, value, 0.0f, 0.0f, format != nullptr ? format : defaultFloatFormat);
}

bool sliderInt(UiModuleState &state, UiContextHandle handle, const char *label, std::int32_t *value,
    std::int32_t minimum, std::int32_t maximum, const char *format)
{
    UiContextRecord *record = frameContext(state, handle);
    // The integer sliders share the half-range contract (ImGui asserts
    // INT32_MIN/2..INT32_MAX/2).
    if (record == nullptr || label == nullptr || value == nullptr || minimum > maximum
        || minimum < std::numeric_limits<std::int32_t>::min() / 2
        || maximum > std::numeric_limits<std::int32_t>::max() / 2)
        return false;
    int nativeValue = static_cast<int>(*value);
    const bool changed = ImGui::SliderInt(label, &nativeValue, static_cast<int>(minimum),
        static_cast<int>(maximum), format != nullptr ? format : defaultIntegerFormat);
    *value = static_cast<std::int32_t>(nativeValue);
    return changed;
}

bool dragFloat(UiModuleState &state, UiContextHandle handle, const char *label, float *value, float speed,
    float minimum, float maximum, const char *format)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr || label == nullptr || value == nullptr || !std::isfinite(*value)
        || !std::isfinite(speed) || speed < 0.0f || !std::isfinite(minimum)
        || !std::isfinite(maximum) || minimum >= maximum)
        return false;
    return ImGui::DragFloat(label, value, speed, minimum, maximum, format != nullptr ? format : defaultFloatFormat);
}

bool combo(UiModuleState &state, UiContextHandle handle, const char *label, std::int32_t *currentItem,
    const char *const *items, std::uint32_t itemCount)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr || label == nullptr || currentItem == nullptr || items == nullptr
        || itemCount == 0 || itemCount > static_cast<std::uint32_t>(INT_MAX)
        || *currentItem < -1 || (*currentItem >= 0 && static_cast<std::uint32_t>(*currentItem) >= itemCount))
        return false;
    for (std::uint32_t index = 0; index < itemCount; ++index)
        if (items[index] == nullptr)
            return false;
    int nativeCurrentItem = static_cast<int>(*currentItem);
    const bool changed = ImGui::Combo(label, &nativeCurrentItem, items, static_cast<int>(itemCount));
    *currentItem = static_cast<std::int32_t>(nativeCurrentItem);
    return changed;
}

// --- Vector sliders/drags --------------------------------------------------

bool sliderFloatN(UiModuleState &state, UiContextHandle handle, const char *label, float *values,
    float minimum, float maximum, const char *format, int components)
{
    UiContextRecord *record = frameContext(state, handle);
    // Same +/-FLT_MAX/2 range contract as sliderFloat; every component must
    // be finite, so the component count is validated before reading them.
    if (record == nullptr || label == nullptr || values == nullptr || !std::isfinite(minimum)
        || !std::isfinite(maximum) || minimum > maximum || components < 2 || components > 4
        || minimum < -std::numeric_limits<float>::max() / 2.0f
        || maximum > std::numeric_limits<float>::max() / 2.0f)
        return false;
    for (int index = 0; index < components; ++index)
    {
        if (!std::isfinite(values[index]))
            return false;
    }
    const char *resolvedFormat = format != nullptr ? format : defaultFloatFormat;
    switch (components)
    {
    case 2:
        return ImGui::SliderFloat2(label, values, minimum, maximum, resolvedFormat);
    case 3:
        return ImGui::SliderFloat3(label, values, minimum, maximum, resolvedFormat);
    case 4:
        return ImGui::SliderFloat4(label, values, minimum, maximum, resolvedFormat);
    default:
        return false;
    }
}

bool sliderIntN(UiModuleState &state, UiContextHandle handle, const char *label, std::int32_t *values,
    std::int32_t minimum, std::int32_t maximum, const char *format, int components)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr || label == nullptr || values == nullptr || minimum > maximum
        || (components < 2 || components > 4)
        || minimum < std::numeric_limits<std::int32_t>::min() / 2
        || maximum > std::numeric_limits<std::int32_t>::max() / 2)
        return false;
    const char *resolvedFormat = format != nullptr ? format : defaultIntegerFormat;
    int nativeValues[4] = {0, 0, 0, 0};
    for (int i = 0; i < components; ++i)
        nativeValues[i] = static_cast<int>(values[i]);
    bool changed = false;
    switch (components)
    {
    case 2:
        changed = ImGui::SliderInt2(label, nativeValues, minimum, maximum, resolvedFormat);
        break;
    case 3:
        changed = ImGui::SliderInt3(label, nativeValues, minimum, maximum, resolvedFormat);
        break;
    case 4:
        changed = ImGui::SliderInt4(label, nativeValues, minimum, maximum, resolvedFormat);
        break;
    default:
        return false;
    }
    if (changed)
        for (int i = 0; i < components; ++i)
            values[i] = static_cast<std::int32_t>(nativeValues[i]);
    return changed;
}

bool dragFloatN(UiModuleState &state, UiContextHandle handle, const char *label, float *values,
    float speed, float minimum, float maximum, const char *format, int components)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr || label == nullptr || values == nullptr || !std::isfinite(speed) || speed < 0.0f
        || !std::isfinite(minimum) || !std::isfinite(maximum) || minimum >= maximum)
        return false;
    const char *resolvedFormat = format != nullptr ? format : defaultFloatFormat;
    switch (components)
    {
    case 2:
        return ImGui::DragFloat2(label, values, speed, minimum, maximum, resolvedFormat);
    case 3:
        return ImGui::DragFloat3(label, values, speed, minimum, maximum, resolvedFormat);
    default:
        return false;
    }
}

bool dragIntN(UiModuleState &state, UiContextHandle handle, const char *label, std::int32_t *values,
    float speed, std::int32_t minimum, std::int32_t maximum, const char *format, int components)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr || label == nullptr || values == nullptr || !std::isfinite(speed) || speed < 0.0f
        || minimum >= maximum || (components < 2 || components > 3))
        return false;
    const char *resolvedFormat = format != nullptr ? format : defaultIntegerFormat;
    int nativeValues[3] = {0, 0, 0};
    for (int i = 0; i < components; ++i)
        nativeValues[i] = static_cast<int>(values[i]);
    bool changed = false;
    switch (components)
    {
    case 2:
        changed = ImGui::DragInt2(label, nativeValues, speed, minimum, maximum, resolvedFormat);
        break;
    case 3:
        changed = ImGui::DragInt3(label, nativeValues, speed, minimum, maximum, resolvedFormat);
        break;
    default:
        return false;
    }
    if (changed)
        for (int i = 0; i < components; ++i)
            values[i] = static_cast<std::int32_t>(nativeValues[i]);
    return changed;
}

// --- Color edits -----------------------------------------------------------

bool colorEdit3(UiModuleState &state, UiContextHandle handle, const char *label, float values[3],
    UiColorEditFlags flags)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr || label == nullptr || values == nullptr)
        return false;
    return ImGui::ColorEdit3(label, values, nativeColorEditFlags(flags));
}

bool colorEdit4(UiModuleState &state, UiContextHandle handle, const char *label, float values[4],
    UiColorEditFlags flags)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr || label == nullptr || values == nullptr)
        return false;
    return ImGui::ColorEdit4(label, values, nativeColorEditFlags(flags));
}

bool colorButton(UiModuleState &state, UiContextHandle handle, const char *descriptionId, const float values[4],
    UiColorEditFlags flags, float width, float height)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr || descriptionId == nullptr || values == nullptr || !std::isfinite(width)
        || !std::isfinite(height))
        return false;
    return ImGui::ColorButton(descriptionId, ImVec4(values[0], values[1], values[2], values[3]),
        nativeColorEditFlags(flags), ImVec2(width, height));
}

// --- Plots -----------------------------------------------------------------

void plotLines(UiModuleState &state, UiContextHandle handle, const char *label, const float *values,
    std::uint32_t valueCount, float valueMinimum, float valueMaximum, const char *overlay, float graphWidth,
    float graphHeight)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr || label == nullptr || values == nullptr || valueCount == 0
        || valueCount > static_cast<std::uint32_t>(INT_MAX))
        return;
    ImGui::PlotLines(label, values, static_cast<int>(valueCount), 0, overlay, valueMinimum, valueMaximum,
        ImVec2(graphWidth, graphHeight));
}

void plotHistogram(UiModuleState &state, UiContextHandle handle, const char *label, const float *values,
    std::uint32_t valueCount, float valueMinimum, float valueMaximum, const char *overlay, float graphWidth,
    float graphHeight)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr || label == nullptr || values == nullptr || valueCount == 0
        || valueCount > static_cast<std::uint32_t>(INT_MAX))
        return;
    ImGui::PlotHistogram(label, values, static_cast<int>(valueCount), 0, overlay, valueMinimum, valueMaximum,
        ImVec2(graphWidth, graphHeight));
}

// --- Item state queries ----------------------------------------------------

bool isItemHovered(UiModuleState &state, UiContextHandle handle)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr)
        return false;
    return ImGui::IsItemHovered();
}

bool isItemActive(UiModuleState &state, UiContextHandle handle)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr)
        return false;
    return ImGui::IsItemActive();
}

bool isItemFocused(UiModuleState &state, UiContextHandle handle)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr)
        return false;
    return ImGui::IsItemFocused();
}

bool isItemClicked(UiModuleState &state, UiContextHandle handle, std::uint32_t button)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr || button >= ImGuiMouseButton_COUNT)
        return false;
    return ImGui::IsItemClicked(static_cast<int>(button));
}

bool isItemVisible(UiModuleState &state, UiContextHandle handle)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr)
        return false;
    return ImGui::IsItemVisible();
}

bool isItemActivated(UiModuleState &state, UiContextHandle handle)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr)
        return false;
    return ImGui::IsItemActivated();
}

bool isItemDeactivated(UiModuleState &state, UiContextHandle handle)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr)
        return false;
    return ImGui::IsItemDeactivated();
}

bool isItemDeactivatedAfterEdit(UiModuleState &state, UiContextHandle handle)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr)
        return false;
    return ImGui::IsItemDeactivatedAfterEdit();
}

bool isAnyItemHovered(UiModuleState &state, UiContextHandle handle)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr)
        return false;
    return ImGui::IsAnyItemHovered();
}

bool isAnyItemActive(UiModuleState &state, UiContextHandle handle)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr)
        return false;
    return ImGui::IsAnyItemActive();
}

bool isWindowAppearing(UiModuleState &state, UiContextHandle handle)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr)
        return false;
    return ImGui::IsWindowAppearing();
}

bool isWindowCollapsed(UiModuleState &state, UiContextHandle handle)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr)
        return false;
    return ImGui::IsWindowCollapsed();
}

bool isWindowFocused(UiModuleState &state, UiContextHandle handle)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr)
        return false;
    return ImGui::IsWindowFocused(ImGuiFocusedFlags_None);
}

bool isWindowHovered(UiModuleState &state, UiContextHandle handle)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr)
        return false;
    return ImGui::IsWindowHovered(ImGuiHoveredFlags_None);
}

// --- Window placement queries ----------------------------------------------

float windowWidth(UiModuleState &state, UiContextHandle handle)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr)
        return 0.0f;
    return ImGui::GetWindowWidth();
}

float windowHeight(UiModuleState &state, UiContextHandle handle)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr)
        return 0.0f;
    return ImGui::GetWindowHeight();
}

float windowPositionX(UiModuleState &state, UiContextHandle handle)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr)
        return 0.0f;
    return ImGui::GetWindowPos().x;
}

float windowPositionY(UiModuleState &state, UiContextHandle handle)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr)
        return 0.0f;
    return ImGui::GetWindowPos().y;
}

void setNextWindowFocus(UiModuleState &state, UiContextHandle handle)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr)
        return;
    ImGui::SetNextWindowFocus();
}

void setNextWindowCollapsed(UiModuleState &state, UiContextHandle handle, bool collapsed)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr)
        return;
    ImGui::SetNextWindowCollapsed(collapsed, ImGuiCond_Always);
}

void setWindowFocus(UiModuleState &state, UiContextHandle handle, const char *name)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr || name == nullptr)
        return;
    ImGui::SetWindowFocus(name);
}

void setWindowCollapsedNamed(UiModuleState &state, UiContextHandle handle, const char *name, bool collapsed)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr || name == nullptr)
        return;
    ImGui::SetWindowCollapsed(name, collapsed, ImGuiCond_Always);
}

#endif // ENGINE_UI_BACKEND_IMGUI

} // namespace backend
} // namespace ui
} // namespace engine
