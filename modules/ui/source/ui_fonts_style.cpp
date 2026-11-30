// Font management, style stack, window placement, mouse cursor.
//
// Font calls only mutate the atlas outside an active frame: addFontFromFile
// and addFontFromMemoryTTF call Fonts->Build() which rebuilds the atlas and
// must not happen mid-frame. pushFont/popFont bracket a widget range and
// require an active frame. The style stack requires an active frame too.
// Window placement helpers (setNextWindowPosition/setNextWindowSize) are
// "next window" calls: they must be issued immediately before beginWindow.

#include "ui_backend.hpp"

#include <algorithm>
#include <climits>
#include <cmath>
#include <cstdint>

namespace engine
{
namespace ui
{
namespace backend
{

#if defined(ENGINE_UI_BACKEND_IMGUI)

namespace
{

// Shared tail of the two font loaders: hands out the next font handle and
// records it. False when the handle space wraps into the reserved default
// font slot or the map insert fails.
bool registerFont(UiContextRecord &record, ImFont *font, UiFontHandle *outFont)
{
    const UiFontHandle fontHandle = record.nextFont++;
    if (fontHandle == defaultUiFont)
        return false;
    try
    {
        record.fonts.emplace(fontHandle, font);
    }
    catch (...)
    {
        return false;
    }
    *outFont = fontHandle;
    return true;
}

} // namespace

bool addFontFromFile(UiModuleState &state, UiContextHandle handle, const char *filePath, float pixelSize,
    UiFontHandle *outFont)
{
    UiContextRecord *record = resolveContext(state, handle);
    if (record == nullptr || record->frameActive || filePath == nullptr || filePath[0] == '\0'
        || !std::isfinite(pixelSize) || pixelSize <= 0.0f || outFont == nullptr)
        return false;
    ImFont *font = ImGui::GetIO().Fonts->AddFontFromFileTTF(filePath, pixelSize);
    if (font == nullptr)
        return false;
    if (!ImGui::GetIO().Fonts->Build())
        return false;
    return registerFont(*record, font, outFont);
}

// Loads a TTF from memory. The data is copied into the atlas's ownership
// when FontConfig::FontDataOwnedByAtlas is true (the default), so the caller
// may free the buffer after the call returns. Pixel size must be positive.
bool addFontFromMemoryTTF(UiModuleState &state, UiContextHandle handle, const void *data, std::uint32_t dataSize,
    float pixelSize, UiFontHandle *outFont)
{
    UiContextRecord *record = resolveContext(state, handle);
    if (record == nullptr || record->frameActive || data == nullptr || dataSize == 0
        || !std::isfinite(pixelSize) || pixelSize <= 0.0f || outFont == nullptr)
        return false;
    ImFontConfig fontConfig{};
    fontConfig.FontDataOwnedByAtlas = true;
    ImFont *font = ImGui::GetIO().Fonts->AddFontFromMemoryTTF(
        const_cast<void *>(data), static_cast<int>(dataSize), pixelSize, &fontConfig);
    if (font == nullptr)
        return false;
    if (!ImGui::GetIO().Fonts->Build())
        return false;
    return registerFont(*record, font, outFont);
}

bool pushFont(UiModuleState &state, UiContextHandle handle, UiFontHandle fontHandle)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr)
        return false;
    const auto font = record->fonts.find(fontHandle);
    if (font == record->fonts.end())
        return false;
    ImGui::PushFont(font->second);
    return true;
}

void popFont(UiModuleState &state, UiContextHandle handle)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr)
        return;
    ImGui::PopFont();
}

bool fontAtlas(UiModuleState &state, UiContextHandle handle, UiFontAtlas *outAtlas)
{
    if (outAtlas == nullptr)
        return false;
    UiContextRecord *record = resolveContext(state, handle);
    if (record == nullptr)
        return false;
    // GetTexDataAsRGBA32 builds the atlas on demand, and ImGui forbids
    // building while a frame is active (the atlas is locked between NewFrame
    // and Render). Refuse the first fetch during a frame so the caller
    // retries once the frame ended instead of tripping ImGui's lock.
    if (record->frameActive && !ImGui::GetIO().Fonts->IsBuilt())
        return false;
    unsigned char *pixels        = nullptr;
    int            width         = 0;
    int            height        = 0;
    int            bytesPerPixel = 0;
    ImGui::GetIO().Fonts->GetTexDataAsRGBA32(&pixels, &width, &height, &bytesPerPixel);
    if (pixels == nullptr || width <= 0 || height <= 0 || bytesPerPixel != 4)
        return false;
    outAtlas->pixels        = pixels;
    outAtlas->width         = static_cast<std::uint32_t>(width);
    outAtlas->height        = static_cast<std::uint32_t>(height);
    outAtlas->bytesPerPixel = static_cast<std::uint32_t>(bytesPerPixel);
    return true;
}

bool setFontTexture(UiModuleState &state, UiContextHandle handle, UiTextureHandle texture)
{
    UiContextRecord *record = resolveContext(state, handle);
    if (record == nullptr)
        return false;
    ImGui::GetIO().Fonts->SetTexID(static_cast<ImTextureID>(texture));
    return true;
}

bool pushStyleColor(UiModuleState &state, UiContextHandle handle, UiColor color, float red, float green,
    float blue, float alpha)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr || !std::isfinite(red) || !std::isfinite(green) || !std::isfinite(blue)
        || !std::isfinite(alpha))
        return false;
    ImGui::PushStyleColor(nativeColor(color), ImVec4(red, green, blue, alpha));
    return true;
}

void popStyleColor(UiModuleState &state, UiContextHandle handle, std::uint32_t count)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr || count == 0)
        return;
    ImGui::PopStyleColor(static_cast<int>(std::min<std::uint32_t>(count, INT_MAX)));
}

bool pushStyleVariable(UiModuleState &state, UiContextHandle handle, UiStyleVariable variable, float value)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr || !std::isfinite(value))
        return false;
    ImGui::PushStyleVar(nativeStyleVariable(variable), value);
    return true;
}

void popStyleVariable(UiModuleState &state, UiContextHandle handle, std::uint32_t count)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr || count == 0)
        return;
    ImGui::PopStyleVar(static_cast<int>(std::min<std::uint32_t>(count, INT_MAX)));
}

void setNextWindowPosition(UiModuleState &state, UiContextHandle handle, float x, float y, float pivotX,
    float pivotY)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr || !std::isfinite(x) || !std::isfinite(y) || !std::isfinite(pivotX)
        || !std::isfinite(pivotY))
        return;
    ImGui::SetNextWindowPos(ImVec2(x, y), ImGuiCond_Always, ImVec2(pivotX, pivotY));
}

void setNextWindowSize(UiModuleState &state, UiContextHandle handle, float width, float height)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr || !std::isfinite(width) || !std::isfinite(height))
        return;
    ImGui::SetNextWindowSize(ImVec2(width, height), ImGuiCond_Always);
}

void setMouseCursor(UiModuleState &state, UiContextHandle handle, UiMouseCursor cursor)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr)
        return;
    ImGui::SetMouseCursor(nativeMouseCursor(cursor));
}

UiMouseCursor mouseCursor(UiModuleState &state, UiContextHandle handle)
{
    UiContextRecord *record = frameContext(state, handle);
    if (record == nullptr)
        return UiMouseCursor::None;
    return publicMouseCursor(ImGui::GetMouseCursor());
}

#endif // ENGINE_UI_BACKEND_IMGUI

} // namespace backend
} // namespace ui
} // namespace engine
