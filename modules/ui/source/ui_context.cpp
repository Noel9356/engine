// Context lifetime, frame lifecycle, draw-data extraction.
//
// Implements the create/destroy/beginFrame/endFrame/drawData/captureState
// surface and the internal helpers (findContext, resolveContext, frameContext,
// makeCurrent, clearDrawData, copyDrawData) the other ui_* TUs rely on.
// Validates the public UiContextDescription and UiFrameDescription and
// resolves defaults through the module state so contexts stay self-contained
// once published.

#include "ui_backend.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <new>
#include <thread>
#include <utility>

namespace engine
{
namespace ui
{
namespace backend
{

#if defined(ENGINE_UI_BACKEND_IMGUI)

// Ini path pinned when save_window_layout is on and neither the context nor
// the module configuration names a file; ImGui's own default name.
constexpr const char *defaultIniFilename = "imgui.ini";

UiContextRecord *findContext(UiModuleState &state, UiContextHandle handle) noexcept
{
    const auto iterator = state.contexts.find(handle);
    if (iterator == state.contexts.end() || iterator->second->ownerThread != std::this_thread::get_id())
    {
        return nullptr;
    }
    return iterator->second.get();
}

// Resolves a context owned by the calling thread and makes it the current
// ImGui context; the shared prefix of every backend entry that talks to
// ImGui. Dropping the call after a failed argument check leaves the context
// current, which is harmless: no ImGui call follows.
UiContextRecord *resolveContext(UiModuleState &state, UiContextHandle handle)
{
    UiContextRecord *record = findContext(state, handle);
    if (record != nullptr)
    {
        makeCurrent(*record);
    }
    return record;
}

// resolveContext plus an active frame: the shared guard of every widget
// helper. ImGui calls are only legal between NewFrame and Render.
UiContextRecord *frameContext(UiModuleState &state, UiContextHandle handle)
{
    UiContextRecord *record = resolveContext(state, handle);
    return inFrame(record) ? record : nullptr;
}

// The context table lives in the module state but owns UiContextRecord
// objects; the destructor is defined here, where the record is complete.
UiModuleState::~UiModuleState() = default;

bool inFrame(const UiContextRecord *context) noexcept
{
    return context != nullptr && context->frameActive;
}

void makeCurrent(UiContextRecord &context) noexcept
{
    ImGui::SetCurrentContext(context.native);
}

void clearDrawData(UiContextRecord &context) noexcept
{
    context.vertices.clear();
    context.indices.clear();
    context.commands.clear();
    context.drawData = {};
}

bool copyDrawData(UiContextRecord &context)
{
    const ImDrawData *source = ImGui::GetDrawData();
    if (source == nullptr || !source->Valid)
    {
        clearDrawData(context);
        return true;
    }

    // First pass: count totals so the second pass can copy without
    // reallocation. Custom-callback commands are skipped in both passes
    // (only ImDrawCallback_ResetRenderState survives).
    std::uint64_t vertexCount  = 0;
    std::uint64_t indexCount   = 0;
    std::uint64_t commandCount = 0;
    for (int listIndex = 0; listIndex < source->CmdListsCount; ++listIndex)
    {
        const ImDrawList *list = source->CmdLists[listIndex];
        vertexCount += static_cast<std::uint64_t>(list->VtxBuffer.Size);
        indexCount  += static_cast<std::uint64_t>(list->IdxBuffer.Size);
        for (const ImDrawCmd &command : list->CmdBuffer)
        {
            if (command.UserCallback == nullptr || command.UserCallback == ImDrawCallback_ResetRenderState)
            {
                ++commandCount;
            }
        }
    }

    if (vertexCount > context.description.maximumVertices || indexCount > context.description.maximumIndices
        || commandCount > context.description.maximumCommands
        || vertexCount > std::numeric_limits<std::uint32_t>::max()
        || indexCount > std::numeric_limits<std::uint32_t>::max()
        || commandCount > std::numeric_limits<std::uint32_t>::max())
    {
        clearDrawData(context);
        return false;
    }

    context.vertices.clear();
    context.indices.clear();
    context.commands.clear();
    try
    {
        context.vertices.reserve(static_cast<std::size_t>(vertexCount));
        context.indices.reserve(static_cast<std::size_t>(indexCount));
        context.commands.reserve(static_cast<std::size_t>(commandCount));
    }
    catch (const std::bad_alloc &)
    {
        // The frame's draw data does not fit: report it like the capacity
        // caps above instead of letting the allocation failure escape (the
        // caller maps a false return to UiError::CapacityExceeded).
        clearDrawData(context);
        return false;
    }

    std::uint32_t vertexBase = 0;
    std::uint32_t indexBase  = 0;
    for (int listIndex = 0; listIndex < source->CmdListsCount; ++listIndex)
    {
        const ImDrawList *list = source->CmdLists[listIndex];
        for (const ImDrawVert &vertex : list->VtxBuffer)
        {
            UiVertex output{};
            output.position[0] = vertex.pos.x;
            output.position[1] = vertex.pos.y;
            output.uv[0]       = vertex.uv.x;
            output.uv[1]       = vertex.uv.y;
            output.color       = vertex.col;
            context.vertices.push_back(output);
        }
        for (const ImDrawIdx index : list->IdxBuffer)
        {
            context.indices.push_back(static_cast<std::uint32_t>(index));
        }
        for (const ImDrawCmd &command : list->CmdBuffer)
        {
            if (command.UserCallback != nullptr && command.UserCallback != ImDrawCallback_ResetRenderState)
            {
                continue;
            }
            UiDrawCommand output{};
            output.indexOffset      = indexBase + command.IdxOffset;
            output.vertexOffset     = vertexBase + command.VtxOffset;
            output.elementCount     = command.ElemCount;
            output.clipRectangle[0] = command.ClipRect.x;
            output.clipRectangle[1] = command.ClipRect.y;
            output.clipRectangle[2] = command.ClipRect.z;
            output.clipRectangle[3] = command.ClipRect.w;
            output.texture          = static_cast<UiTextureHandle>(command.TextureId);
            output.resetRenderState = command.UserCallback == ImDrawCallback_ResetRenderState;
            context.commands.push_back(output);
        }
        vertexBase += static_cast<std::uint32_t>(list->VtxBuffer.Size);
        indexBase  += static_cast<std::uint32_t>(list->IdxBuffer.Size);
    }

    context.drawData.vertices            = context.vertices.empty() ? nullptr : context.vertices.data();
    context.drawData.vertexCount         = static_cast<std::uint32_t>(context.vertices.size());
    context.drawData.indices             = context.indices.empty() ? nullptr : context.indices.data();
    context.drawData.indexCount          = static_cast<std::uint32_t>(context.indices.size());
    context.drawData.commands            = context.commands.empty() ? nullptr : context.commands.data();
    context.drawData.commandCount        = static_cast<std::uint32_t>(context.commands.size());
    context.drawData.displayPosition[0]  = source->DisplayPos.x;
    context.drawData.displayPosition[1]  = source->DisplayPos.y;
    context.drawData.displaySize[0]      = source->DisplaySize.x;
    context.drawData.displaySize[1]      = source->DisplaySize.y;
    context.drawData.framebufferScale[0] = source->FramebufferScale.x;
    context.drawData.framebufferScale[1] = source->FramebufferScale.y;
    return true;
}

// Resolves the creation defaults: a null description takes the module
// configuration wholesale; a non-null description keeps every caller-set
// field while zero-valued draw-data capacities fall back to the configured
// defaults. The result is validated after the fallbacks, so an invalid
// caller value (a non-positive scale, a reserve above its maximum) still
// fails the context creation.
bool resolveContextDescription(const UiContextDescription *description, UiContextDescription &resolved,
    const UiModuleState &state) noexcept
{
    if (description != nullptr)
    {
        resolved = *description;
        if (resolved.reserveVertices == 0)
            resolved.reserveVertices = state.configuration.reserveVertices;
        if (resolved.reserveIndices == 0)
            resolved.reserveIndices = state.configuration.reserveIndices;
        if (resolved.reserveCommands == 0)
            resolved.reserveCommands = state.configuration.reserveCommands;
        if (resolved.maximumVertices == 0)
            resolved.maximumVertices = state.configuration.maximumVertices;
        if (resolved.maximumIndices == 0)
            resolved.maximumIndices = state.configuration.maximumIndices;
        if (resolved.maximumCommands == 0)
            resolved.maximumCommands = state.configuration.maximumCommands;
    }
    else
    {
        resolved                     = UiContextDescription{};
        resolved.initialStyle        = state.configuration.defaultStyle;
        resolved.defaultFontSize     = state.configuration.defaultFontSize;
        resolved.globalScale         = state.configuration.globalScale;
        resolved.keyboardNavigation  = state.configuration.keyboardNavigation;
        resolved.gamepadNavigation   = state.configuration.gamepadNavigation;
        resolved.reserveVertices     = state.configuration.reserveVertices;
        resolved.reserveIndices      = state.configuration.reserveIndices;
        resolved.reserveCommands     = state.configuration.reserveCommands;
        resolved.maximumVertices     = state.configuration.maximumVertices;
        resolved.maximumIndices      = state.configuration.maximumIndices;
        resolved.maximumCommands     = state.configuration.maximumCommands;
    }

    if (!std::isfinite(resolved.globalScale) || resolved.globalScale <= 0.0f)
        return false;
    if (!std::isfinite(resolved.defaultFontSize) || resolved.defaultFontSize < 0.0f)
        return false;
    if (resolved.reserveVertices > resolved.maximumVertices || resolved.reserveIndices > resolved.maximumIndices
        || resolved.reserveCommands > resolved.maximumCommands)
    {
        return false;
    }
    return true;
}

bool validFrameDescription(const UiFrameDescription &description) noexcept
{
    return std::isfinite(description.displayWidth) && std::isfinite(description.displayHeight)
        && description.displayWidth > 0.0f && description.displayHeight > 0.0f
        && std::isfinite(description.framebufferScaleX) && std::isfinite(description.framebufferScaleY)
        && description.framebufferScaleX > 0.0f && description.framebufferScaleY > 0.0f
        && std::isfinite(description.deltaSeconds) && description.deltaSeconds > 0.0f;
}

// Resolves the ini filename policy for a freshly-created context. Returns
// true when ini persistence is enabled; the resolved path (if any) is stored
// into record->iniFilenameStorage and io.IniFilename is pointed at it. When
// false, io.IniFilename is set to nullptr so ImGui does not touch the file
// system in its frame path.
static bool resolveIniPolicy(UiContextRecord &record, const UiModuleState &state) noexcept
{
    const UiModuleConfiguration &configuration = state.configuration;
    ImGuiIO                     &io            = ImGui::GetIO();
    if (!configuration.saveWindowLayout)
    {
        io.IniFilename = nullptr;
        return false;
    }

    const char *contextPath = record.description.iniFilename;
    if (contextPath != nullptr && contextPath[0] == '\0')
    {
        // Explicit empty string from the caller: disable even if the
        // module-level default is enabled.
        io.IniFilename = nullptr;
        return false;
    }

    if (contextPath != nullptr)
    {
        record.iniFilenameStorage = contextPath;
    }
    else if (!configuration.iniFilename.empty())
    {
        record.iniFilenameStorage = configuration.iniFilename;
    }
    else
    {
        // save_window_layout=true and no explicit path: pin the default name
        // in the record, where it stays owned and alive for the context's
        // lifetime.
        record.iniFilenameStorage = defaultIniFilename;
    }

    io.IniFilename = record.iniFilenameStorage.c_str();
    return true;
}

// Creates a context. A null description uses the configured defaults; zero-
// valued reserve/maximum fields fall back to the configured defaults;
// reserve above maximum is rejected. The first context fixes the owner
// thread for all.
UiContextHandle createContext(UiModuleState &state, const UiContextDescription *description, UiError *error)
{
    setModuleError(error, UiError::None);

    const std::thread::id currentThread = std::this_thread::get_id();
    if (state.hasOwnerThread && state.ownerThread != currentThread)
    {
        setModuleError(error, UiError::WrongThread);
        return invalidUiContext;
    }

    UiContextDescription resolved{};
    if (!resolveContextDescription(description, resolved, state))
    {
        setModuleError(error, UiError::InvalidDescription);
        return invalidUiContext;
    }

    // Handles start at 1; skip 0 (invalidUiContext) if the counter wraps.
    // The check runs before any ImGui work: creating the native context,
    // applying the style and adding the default font all happen below, and
    // on the wrap path the unique_ptr record would undo them in its
    // destructor - correct, but pure waste for a failure that is known
    // upfront.
    const UiContextHandle handle = state.nextContext++;
    if (handle == invalidUiContext)
    {
        setModuleError(error, UiError::CreationFailed);
        return invalidUiContext;
    }

    auto record = std::make_unique<UiContextRecord>();
    try
    {
        record->ownerThread = currentThread;
        record->description = resolved;
        record->vertices.reserve(resolved.reserveVertices);
        record->indices.reserve(resolved.reserveIndices);
        record->commands.reserve(resolved.reserveCommands);
        record->native = ImGui::CreateContext();
    }
    catch (...)
    {
        // Allocation failures (an oversized reserve trips length_error, OOM
        // trips bad_alloc) must not escape the capability boundary; the
        // unique_ptr unwinds the half-built record.
        setModuleError(error, UiError::CreationFailed);
        return invalidUiContext;
    }
    if (record->native == nullptr)
    {
        setModuleError(error, UiError::CreationFailed);
        return invalidUiContext;
    }
    makeCurrent(*record);
    IMGUI_CHECKVERSION();
    applyStyle(resolved.initialStyle);
    ImGui::GetStyle().ScaleAllSizes(resolved.globalScale);
    ImGuiIO &io        = ImGui::GetIO();
    io.FontGlobalScale = resolved.globalScale;
    if (resolved.keyboardNavigation)
        io.ConfigFlags |= ImGuiConfigFlags_NavEnableKeyboard;
    if (resolved.gamepadNavigation)
    {
        io.ConfigFlags |= ImGuiConfigFlags_NavEnableGamepad;
        io.BackendFlags |= ImGuiBackendFlags_HasGamepad;
    }
    io.BackendPlatformName = "engine_ui_input";
    io.BackendRendererName = "engine_ui_draw_data";
    io.BackendFlags |= ImGuiBackendFlags_RendererHasVtxOffset;
    resolveIniPolicy(*record, state);
    try
    {
        if (resolved.defaultFontSize > 0.0f)
        {
            ImFontConfig fontConfig{};
            fontConfig.SizePixels = resolved.defaultFontSize;
            record->fonts.emplace(defaultUiFont, io.Fonts->AddFontDefault(&fontConfig));
        }
        else
        {
            record->fonts.emplace(defaultUiFont, io.Fonts->AddFontDefault());
        }
    }
    catch (...)
    {
        // The map insert can throw; report it as a creation failure instead
        // of letting the exception cross the capability boundary.
        setModuleError(error, UiError::CreationFailed);
        return invalidUiContext;
    }

    try
    {
        const auto [iterator, inserted] = state.contexts.emplace(handle, std::move(record));
        (void)iterator;
        if (!inserted)
        {
            setModuleError(error, UiError::CreationFailed);
            return invalidUiContext;
        }
    }
    catch (...)
    {
        setModuleError(error, UiError::CreationFailed);
        return invalidUiContext;
    }
    state.ownerThread    = currentThread;
    state.hasOwnerThread = true;
    return handle;
}

void destroyContext(UiModuleState &state, UiContextHandle handle)
{
    const auto iterator = state.contexts.find(handle);
    if (iterator == state.contexts.end() || iterator->second->ownerThread != std::this_thread::get_id())
        return;
    state.contexts.erase(iterator);
    if (state.contexts.empty())
    {
        state.ownerThread    = {};
        state.hasOwnerThread = false;
    }
}

// Starts a frame: validates the description, clamps deltaSeconds to
// [1 ms, 0.25 s] for ImGui's timers, makes sure the font atlas is built,
// clears the previous frame's draw data, and calls ImGui::NewFrame().
bool beginFrame(UiModuleState &state, UiContextHandle handle, const UiFrameDescription *description, UiError *error)
{
    setModuleError(error, UiError::None);
    if (description == nullptr || !validFrameDescription(*description))
    {
        setModuleError(error, UiError::InvalidDescription);
        return false;
    }
    UiContextRecord *record = findContext(state, handle);
    if (record == nullptr)
    {
        setModuleError(error, UiError::InvalidHandle);
        return false;
    }
    if (record->frameActive)
    {
        setModuleError(error, UiError::FrameAlreadyActive);
        return false;
    }
    makeCurrent(*record);
    ImGuiIO &io                = ImGui::GetIO();
    io.DisplaySize             = ImVec2(description->displayWidth, description->displayHeight);
    io.DisplayFramebufferScale = ImVec2(description->framebufferScaleX, description->framebufferScaleY);
    io.DeltaTime               = std::clamp(description->deltaSeconds, 1.0f / 1000.0f, 0.25f);
    // ImGui's NewFrame asserts a built font atlas; a build the asserts-off
    // backend never sees leaves the first frame crashing inside the renderer
    // instead. The default font at creation and every addFont* path keep the
    // atlas built; rebuild defensively here (a frame is never active at this
    // point, so ImGui's build lock cannot apply) and fail the frame cleanly
    // when the atlas cannot be built.
    if (!io.Fonts->IsBuilt() && !io.Fonts->Build())
    {
        setModuleError(error, UiError::CreationFailed);
        return false;
    }
    clearDrawData(*record);
    ImGui::NewFrame();
    record->frameActive = true;
    return true;
}

// Ends the frame: ImGui::Render() produces the draw lists, which are copied
// into the ABI buffers. CapacityExceeded (with cleared draw data) is reported
// when a configured maximum was exceeded.
bool endFrame(UiModuleState &state, UiContextHandle handle, UiError *error)
{
    setModuleError(error, UiError::None);
    UiContextRecord *record = findContext(state, handle);
    if (record == nullptr)
    {
        setModuleError(error, UiError::InvalidHandle);
        return false;
    }
    if (!record->frameActive)
    {
        setModuleError(error, UiError::FrameNotActive);
        return false;
    }
    makeCurrent(*record);
    ImGui::Render();
    record->frameActive = false;
    if (!copyDrawData(*record))
    {
        setModuleError(error, UiError::CapacityExceeded);
        return false;
    }
    return true;
}

// Draw data of the last ended frame; the pointer lives until the next
// beginFrame on the same context.
const UiDrawData *drawData(UiModuleState &state, UiContextHandle handle)
{
    UiContextRecord *record = findContext(state, handle);
    return record != nullptr ? &record->drawData : nullptr;
}

bool captureState(UiModuleState &state, UiContextHandle handle, UiCaptureState *outState)
{
    if (outState == nullptr)
        return false;
    UiContextRecord *record = findContext(state, handle);
    if (record == nullptr)
        return false;
    makeCurrent(*record);
    const ImGuiIO &io   = ImGui::GetIO();
    outState->mouse     = io.WantCaptureMouse;
    outState->keyboard  = io.WantCaptureKeyboard;
    outState->textInput = io.WantTextInput;
    return true;
}

#endif // ENGINE_UI_BACKEND_IMGUI

} // namespace backend
} // namespace ui
} // namespace engine
