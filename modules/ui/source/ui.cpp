// ui module entry point.
//
// Owns the ParticipantManifest, the UiModuleState (context table, owner-thread
// pin, resolved [ui] configuration), and the UiCapability function-pointer
// table. The context/frame/error-sensitive entries (createContext, beginFrame,
// endFrame) are bound through the *Impl members, which forward to the
// engine::ui::backend:: free functions and report UiError::BackendUnavailable
// without the backend; every other entry is bound through ENGINE_UI_BIND,
// which forwards to its backend function when the ImGui backend is compiled in
// and returns a value-initialized result otherwise. Every capability field is
// bound exactly once (an unbound entry would stay a null function pointer).

#include "ui_backend.hpp"

#include <engine/kernel/module_api.hpp>
#include <engine/kernel/participant_interface.hpp>
#include <engine/kernel/participant_manifest.hpp>
#include <engine/ui/capabilities.hpp>

#include <cstdint>
#include <type_traits>

namespace engine
{
namespace ui
{
namespace
{

// Compile-time backend switch the dispatch macro reads; defined from the same
// feature macro the ui CMake target sets.
constexpr bool imguiBackendEnabled =
#if defined(ENGINE_UI_BACKEND_IMGUI)
    true;
#else
    false;
#endif

// Deduces the return type of one UiCapability field so the no-backend stub
// path can match each entry's real signature without restating it.
template <typename Field>
struct CapabilityReturn;
template <typename Return, typename... Arguments>
struct CapabilityReturn<Return (*)(Arguments...)>
{
    using Type = Return;
};

// Value a capability entry returns when no backend is compiled in. Void
// entries return nothing; every other signature returns a value-initialized
// result (nullptr, false, 0, or None).
template <typename Return>
Return backendUnavailableResult()
{
    if constexpr (!std::is_void_v<Return>)
    {
        return Return{};
    }
}

class UiModule final : public ModuleInterface
{
public:
    UiModule()
        : manifest_(makeManifest())
    {
        assignCapabilityPointers();
    }

    const ParticipantManifest &manifest() const override
    {
        return manifest_;
    }

    // Reads [ui] configuration once. The module does not subscribe to
    // ConfigurationReloadedEvent because context creation freezes the values
    // into each UiContextRecord: a reload would only affect later contexts
    // and the host can already override every field per-context.
    void construct(ParticipantContext &context) override
    {
        state_.configuration = readUiModuleConfiguration(context);
    }

    void start() override
    {}

    void stop() override
    {
        // ImGui state does not survive module restart: drop every context
        // and release the owner-thread pin so a fresh start can re-establish
        // it on whichever thread constructs the first context.
#if defined(ENGINE_UI_BACKEND_IMGUI)
        state_.contexts.clear();
        state_.ownerThread    = {};
        state_.hasOwnerThread = false;
        state_.nextContext    = 1;
#endif
    }

    void *capabilityPointerFor(const std::string &capabilityName) override
    {
        return capabilityName == UiCapability::capabilityName ? &capability_ : nullptr;
    }

private:
    static ParticipantManifest makeManifest()
    {
        return ParticipantManifest{
            .name = "ui", .kind = ParticipantKind::EngineModule, .version = "0.1.0", .providedCapabilities = {"ui"}};
    }

    // Wires every capability function pointer to a lambda that forwards to
    // the matching backend function (the extras for the vector-widget groups
    // are appended after the caller arguments). The lambdas keep the C-style
    // self pointer convention so consumers call ui.field(ui.self, ...). The
    // if-constexpr stub path is never instantiated with the backend enabled;
    // without the backend it returns a value-initialized result through the
    // signature deduced from the capability field itself. The context/frame
    // entries are bound explicitly through the *Impl members: without the
    // backend they fail with UiError::BackendUnavailable instead of the
    // silent value-initialized results the dispatch macro produces.
    void assignCapabilityPointers()
    {
        capability_.self = this;
        capability_.createContext
            = [](void *self, auto... args) -> decltype(auto)
        { return static_cast<UiModule *>(self)->createContextImpl(args...); };
        capability_.beginFrame
            = [](void *self, auto... args) -> decltype(auto)
        { return static_cast<UiModule *>(self)->beginFrameImpl(args...); };
        capability_.endFrame
            = [](void *self, auto... args) -> decltype(auto)
        { return static_cast<UiModule *>(self)->endFrameImpl(args...); };
#define ENGINE_UI_BIND(field, method)                                                                                  \
    capability_.field                                                                                                  \
        = [](void *self, auto... args) -> decltype(auto)                                                               \
    {                                                                                                                  \
        auto *module = static_cast<UiModule *>(self);                                                                  \
        if constexpr (imguiBackendEnabled)                                                                             \
        {                                                                                                              \
            return backend::method(module->state_, args...);                                                           \
        }                                                                                                              \
        else                                                                                                           \
        {                                                                                                              \
            (void)module;                                                                                              \
            (void)sizeof...(args);                                                                                     \
            return backendUnavailableResult<                                                                          \
                typename CapabilityReturn<decltype(UiCapability{}.field)>::Type>();                                   \
        }                                                                                                              \
    }
#define ENGINE_UI_BIND_N(field, method, extraCount)                                                                    \
    capability_.field                                                                                                  \
        = [](void *self, auto... args) -> decltype(auto)                                                               \
    {                                                                                                                  \
        auto *module = static_cast<UiModule *>(self);                                                                  \
        if constexpr (imguiBackendEnabled)                                                                             \
        {                                                                                                              \
            return backend::method(module->state_, args..., extraCount);                                               \
        }                                                                                                              \
        else                                                                                                           \
        {                                                                                                              \
            (void)module;                                                                                              \
            (void)sizeof...(args);                                                                                     \
            return backendUnavailableResult<                                                                          \
                typename CapabilityReturn<decltype(UiCapability{}.field)>::Type>();                                   \
        }                                                                                                              \
    }
        // Everything else is bound through the macros.
        ENGINE_UI_BIND(destroyContext, destroyContext);
        ENGINE_UI_BIND(drawData, drawData);
        ENGINE_UI_BIND(captureState, captureState);
        ENGINE_UI_BIND(addMousePosition, addMousePosition);
        ENGINE_UI_BIND(addMouseButton, addMouseButton);
        ENGINE_UI_BIND(addTouch, addTouch);
        ENGINE_UI_BIND(addMouseWheel, addMouseWheel);
        ENGINE_UI_BIND(addKey, addKey);
        ENGINE_UI_BIND(addGamepadButton, addGamepadButton);
        ENGINE_UI_BIND(addGamepadAxis, addGamepadAxis);
        ENGINE_UI_BIND(addText, addText);
        ENGINE_UI_BIND(addFocus, addFocus);
        ENGINE_UI_BIND(beginWindow, beginWindow);
        ENGINE_UI_BIND(endWindow, endWindow);
        ENGINE_UI_BIND(text, text);
        ENGINE_UI_BIND(textColored, textColored);
        ENGINE_UI_BIND(separator, separator);
        ENGINE_UI_BIND(sameLine, sameLine);
        ENGINE_UI_BIND(spacing, spacing);
        ENGINE_UI_BIND(button, button);
        ENGINE_UI_BIND(checkbox, checkbox);
        ENGINE_UI_BIND(sliderFloat, sliderFloat);
        ENGINE_UI_BIND(inputText, inputText);
        ENGINE_UI_BIND(inputInt, inputInt);
        ENGINE_UI_BIND(inputFloat, inputFloat);
        ENGINE_UI_BIND(sliderInt, sliderInt);
        ENGINE_UI_BIND(dragFloat, dragFloat);
        ENGINE_UI_BIND(combo, combo);
        ENGINE_UI_BIND(selectable, selectable);
        ENGINE_UI_BIND(selectableEx, selectableEx);
        ENGINE_UI_BIND(radioButton, radioButton);
        ENGINE_UI_BIND(progressBar, progressBar);
        ENGINE_UI_BIND(image, image);
        ENGINE_UI_BIND(bulletText, bulletText);
        ENGINE_UI_BIND(beginChild, beginChild);
        ENGINE_UI_BIND(endChild, endChild);
        ENGINE_UI_BIND(beginGroup, beginGroup);
        ENGINE_UI_BIND(endGroup, endGroup);
        ENGINE_UI_BIND(indent, indent);
        ENGINE_UI_BIND(unindent, unindent);
        ENGINE_UI_BIND(newLine, newLine);
        ENGINE_UI_BIND(dummy, dummy);
        ENGINE_UI_BIND(treeNode, treeNode);
        ENGINE_UI_BIND(treeNodeEx, treeNodeEx);
        ENGINE_UI_BIND(treePop, treePop);
        ENGINE_UI_BIND(setNextItemOpen, setNextItemOpen);
        ENGINE_UI_BIND(collapsingHeader, collapsingHeader);
        ENGINE_UI_BIND(collapsingHeaderBool, collapsingHeaderBool);
        ENGINE_UI_BIND(beginDisabled, beginDisabled);
        ENGINE_UI_BIND(endDisabled, endDisabled);
        ENGINE_UI_BIND(openPopup, openPopup);
        ENGINE_UI_BIND(openPopupId, openPopupId);
        ENGINE_UI_BIND(beginPopup, beginPopup);
        ENGINE_UI_BIND(beginPopupModal, beginPopupModal);
        ENGINE_UI_BIND(beginPopupContextItem, beginPopupContextItem);
        ENGINE_UI_BIND(beginPopupContextWindow, beginPopupContextWindow);
        ENGINE_UI_BIND(beginPopupContextVoid, beginPopupContextVoid);
        ENGINE_UI_BIND(endPopup, endPopup);
        ENGINE_UI_BIND(closeCurrentPopup, closeCurrentPopup);
        ENGINE_UI_BIND(isPopupOpen, isPopupOpen);
        ENGINE_UI_BIND(beginMenuBar, beginMenuBar);
        ENGINE_UI_BIND(endMenuBar, endMenuBar);
        ENGINE_UI_BIND(beginMenu, beginMenu);
        ENGINE_UI_BIND(endMenu, endMenu);
        ENGINE_UI_BIND(menuItem, menuItem);
        ENGINE_UI_BIND(menuItemActivated, menuItemActivated);
        ENGINE_UI_BIND(beginTabBar, beginTabBar);
        ENGINE_UI_BIND(endTabBar, endTabBar);
        ENGINE_UI_BIND(beginTabItem, beginTabItem);
        ENGINE_UI_BIND(endTabItem, endTabItem);
        ENGINE_UI_BIND(setTabItemClosed, setTabItemClosed);
        ENGINE_UI_BIND(beginTable, beginTable);
        ENGINE_UI_BIND(endTable, endTable);
        ENGINE_UI_BIND(tableNextRow, tableNextRow);
        ENGINE_UI_BIND(tableNextColumn, tableNextColumn);
        ENGINE_UI_BIND(tableSetColumnIndex, tableSetColumnIndex);
        ENGINE_UI_BIND(tableSetupColumn, tableSetupColumn);
        ENGINE_UI_BIND(tableSetupScrollFreeze, tableSetupScrollFreeze);
        ENGINE_UI_BIND(tableHeadersRow, tableHeadersRow);
        ENGINE_UI_BIND(tableHeader, tableHeader);
        ENGINE_UI_BIND(tableColumnCount, tableColumnCount);
        ENGINE_UI_BIND(tableColumnIndex, tableColumnIndex);
        ENGINE_UI_BIND(tableRowIndex, tableRowIndex);
        ENGINE_UI_BIND(tableColumnName, tableColumnName);
        ENGINE_UI_BIND(tableColumnIsEnabled, tableColumnIsEnabled);
        ENGINE_UI_BIND(tableColumnIsSorted, tableColumnIsSorted);
        ENGINE_UI_BIND(tableSetBgColor, tableSetBgColor);
        ENGINE_UI_BIND(setTooltip, setTooltip);
        ENGINE_UI_BIND(beginTooltip, beginTooltip);
        ENGINE_UI_BIND(endTooltip, endTooltip);
        ENGINE_UI_BIND_N(sliderFloat2, sliderFloatN, 2);
        ENGINE_UI_BIND_N(sliderFloat3, sliderFloatN, 3);
        ENGINE_UI_BIND_N(sliderFloat4, sliderFloatN, 4);
        ENGINE_UI_BIND_N(sliderInt2, sliderIntN, 2);
        ENGINE_UI_BIND_N(sliderInt3, sliderIntN, 3);
        ENGINE_UI_BIND_N(sliderInt4, sliderIntN, 4);
        ENGINE_UI_BIND_N(dragFloat2, dragFloatN, 2);
        ENGINE_UI_BIND_N(dragFloat3, dragFloatN, 3);
        ENGINE_UI_BIND_N(dragInt2, dragIntN, 2);
        ENGINE_UI_BIND_N(dragInt3, dragIntN, 3);
        ENGINE_UI_BIND(colorEdit3, colorEdit3);
        ENGINE_UI_BIND(colorEdit4, colorEdit4);
        ENGINE_UI_BIND(colorButton, colorButton);
        ENGINE_UI_BIND(plotLines, plotLines);
        ENGINE_UI_BIND(plotHistogram, plotHistogram);
        ENGINE_UI_BIND(isItemHovered, isItemHovered);
        ENGINE_UI_BIND(isItemActive, isItemActive);
        ENGINE_UI_BIND(isItemFocused, isItemFocused);
        ENGINE_UI_BIND(isItemClicked, isItemClicked);
        ENGINE_UI_BIND(isItemVisible, isItemVisible);
        ENGINE_UI_BIND(isItemActivated, isItemActivated);
        ENGINE_UI_BIND(isItemDeactivated, isItemDeactivated);
        ENGINE_UI_BIND(isItemDeactivatedAfterEdit, isItemDeactivatedAfterEdit);
        ENGINE_UI_BIND(isAnyItemHovered, isAnyItemHovered);
        ENGINE_UI_BIND(isAnyItemActive, isAnyItemActive);
        ENGINE_UI_BIND(isWindowAppearing, isWindowAppearing);
        ENGINE_UI_BIND(isWindowCollapsed, isWindowCollapsed);
        ENGINE_UI_BIND(isWindowFocused, isWindowFocused);
        ENGINE_UI_BIND(isWindowHovered, isWindowHovered);
        ENGINE_UI_BIND(windowWidth, windowWidth);
        ENGINE_UI_BIND(windowHeight, windowHeight);
        ENGINE_UI_BIND(windowPositionX, windowPositionX);
        ENGINE_UI_BIND(windowPositionY, windowPositionY);
        ENGINE_UI_BIND(setNextWindowFocus, setNextWindowFocus);
        ENGINE_UI_BIND(setNextWindowCollapsed, setNextWindowCollapsed);
        ENGINE_UI_BIND(setWindowFocus, setWindowFocus);
        ENGINE_UI_BIND(setWindowCollapsedNamed, setWindowCollapsedNamed);
        ENGINE_UI_BIND(setMouseCursor, setMouseCursor);
        ENGINE_UI_BIND(mouseCursor, mouseCursor);
        ENGINE_UI_BIND(addFontFromFile, addFontFromFile);
        ENGINE_UI_BIND(addFontFromMemoryTTF, addFontFromMemoryTTF);
        ENGINE_UI_BIND(pushFont, pushFont);
        ENGINE_UI_BIND(popFont, popFont);
        ENGINE_UI_BIND(fontAtlas, fontAtlas);
        ENGINE_UI_BIND(setFontTexture, setFontTexture);
        ENGINE_UI_BIND(pushStyleColor, pushStyleColor);
        ENGINE_UI_BIND(popStyleColor, popStyleColor);
        ENGINE_UI_BIND(pushStyleVariable, pushStyleVariable);
        ENGINE_UI_BIND(popStyleVariable, popStyleVariable);
        ENGINE_UI_BIND(setNextWindowPosition, setNextWindowPosition);
        ENGINE_UI_BIND(setNextWindowSize, setNextWindowSize);
#undef ENGINE_UI_BIND
#undef ENGINE_UI_BIND_N
    }

    // --- Context lifetime --------------------------------------------------
    // These three set a UiError when no backend exists, so they keep explicit
    // implementations instead of the silent dispatch above.

    UiContextHandle createContextImpl(const UiContextDescription *description, UiError *error)
    {
#if defined(ENGINE_UI_BACKEND_IMGUI)
        return backend::createContext(state_, description, error);
#else
        (void)description;
        backend::setError(error, UiError::BackendUnavailable);
        return invalidUiContext;
#endif
    }

    bool beginFrameImpl(UiContextHandle handle, const UiFrameDescription *description, UiError *error)
    {
#if defined(ENGINE_UI_BACKEND_IMGUI)
        return backend::beginFrame(state_, handle, description, error);
#else
        (void)handle;
        (void)description;
        backend::setError(error, UiError::BackendUnavailable);
        return false;
#endif
    }

    bool endFrameImpl(UiContextHandle handle, UiError *error)
    {
#if defined(ENGINE_UI_BACKEND_IMGUI)
        return backend::endFrame(state_, handle, error);
#else
        (void)handle;
        backend::setError(error, UiError::BackendUnavailable);
        return false;
#endif
    }

    ParticipantManifest     manifest_{};
    UiCapability            capability_{};
    backend::UiModuleState  state_;
};

} // namespace
} // namespace ui
} // namespace engine

// Module entry point queried by the kernel after dlopen: provides "ui" and
// declares no required/optional capabilities or permissions.
extern "C" ENGINE_MODULE_EXPORT const engine::EngineModuleEntryTable *engineQueryModuleEntryTable()
{
    static const char *const                    providedCapabilities[] = {"ui"};
    static const engine::EngineModuleEntryTable entry                  = {
        .abiVersion              = engine::engineModuleAbiVersion,
        .moduleName              = "ui",
        .moduleVersion           = "0.1.0",
        .createModule            = []() -> engine::ModuleInterface                             *{ return new engine::ui::UiModule(); },
        .providedCapabilities    = providedCapabilities,
        .providedCapabilityCount = 1,
        .requiredCapabilities    = nullptr,
        .requiredCapabilityCount = 0,
        .optionalCapabilities    = nullptr,
        .optionalCapabilityCount = 0,
        .declaredPermissions     = nullptr,
        .declaredPermissionCount = 0,
    };
    return &entry;
}
