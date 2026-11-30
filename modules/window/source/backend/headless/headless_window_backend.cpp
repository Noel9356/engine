// Headless backend implementation: window creation allocates the zeroed CPU
// RGBA surface and seeds the tracked window state, setSize resizes it
// (copying the overlapping region), the runtime-control calls update the
// tracked state (iconify/restore also publish the matching events), and
// Vulkan support exists only when ENGINE_WINDOW_HEADLESS_VULKAN is defined.
// The per-window resource limits (surface byte budget, clipboard cap) come
// from the window record, seeded by the module configuration at creation.

#include "headless_window_backend.hpp"

#include <algorithm>
#include <cstddef>
#include <limits>
#include <new>

namespace engine
{
namespace window
{

namespace
{

// True when width * height * 4 fits the window's surface budget (and the
// size_t range); width/height are already nonzero and INT_MAX-capped here.
// A byte budget checked before any allocation keeps an oversized-but-legal
// dimension request (the core module caps each axis at INT_MAX, so a window
// the API accepts can still describe a surface of ~17 GB or more) a clean
// creation failure instead of a vector fill that trips the OOM killer.
bool surfaceFitsBudget(const WindowRecord &record, std::uint32_t width, std::uint32_t height)
{
    if (height == 0)
    {
        return false;
    }
    const std::size_t maximumPixels = record.limits.surfaceBudgetBytes / 4u;
    return static_cast<std::size_t>(width) <= maximumPixels / height;
}

} // namespace

// Allocates the CPU surface (width * height * 4 zeroed bytes) after
// overflow-checking the pixel count against the window's surface budget
// (whose ceiling keeps the byte count inside the size_t range); the
// framebuffer size follows the window size and the tracked window state
// follows the creation description.
bool HeadlessWindowBackend::createWindow(WindowRecord &record, const WindowDescription &description)
{
    if (!surfaceFitsBudget(record, record.width, record.height))
    {
        return false;
    }
    const std::size_t byteCount = static_cast<std::size_t>(record.width) * record.height * 4;
    if (byteCount > record.headlessRgba.max_size())
    {
        return false;
    }
    try
    {
        record.headlessRgba.assign(byteCount, 0);
    }
    catch (const std::bad_alloc &)
    {
        record.headlessRgba.clear();
        return false;
    }
    record.framebufferWidth  = record.width;
    record.framebufferHeight = record.height;

    record.resizable = description.resizable;
    record.decorated = description.decorated;
    record.floating  = description.floating;
    record.visible   = description.visible;
    record.iconified = false;
    record.maximized = description.maximized;
    record.opacity   = description.hasOpacity ? std::clamp(description.opacity, 0.0f, 1.0f) : 1.0f;
    record.positionX = description.hasPosition ? description.x : 0;
    record.positionY = description.hasPosition ? description.y : 0;
    return true;
}

void HeadlessWindowBackend::destroyWindow(WindowRecord &record)
{
    (void)record;
}

void HeadlessWindowBackend::setTitle(WindowRecord &record, const char *title)
{
    if (title != nullptr)
    {
        record.title = title;
    }
}

// Resizes the surface: the overlapping region is copied, the rest stays
// zeroed, and Resized + FramebufferResized events are queued on an actual
// size change. A request matching the current size succeeds without
// touching the buffer.
bool HeadlessWindowBackend::setSize(WindowRecord &record, std::uint32_t width, std::uint32_t height)
{
    if (width == 0 || height == 0 || width > static_cast<std::uint32_t>(std::numeric_limits<int>::max())
        || height > static_cast<std::uint32_t>(std::numeric_limits<int>::max()))
    {
        return false;
    }
    if (record.width == width && record.height == height)
    {
        return true;
    }
    const std::size_t maxPixels = std::numeric_limits<std::size_t>::max() / 4;
    if (static_cast<std::size_t>(width) > maxPixels / height)
    {
        return false;
    }
    // Same surface budget as creation: a resize beyond the window's budget
    // fails cleanly instead of attempting an oversized allocation (the old
    // surface is kept untouched).
    if (!surfaceFitsBudget(record, width, height))
    {
        return false;
    }
    std::vector<std::uint8_t> resized;
    const std::size_t         byteCount = static_cast<std::size_t>(width) * height * 4;
    if (byteCount > resized.max_size())
    {
        return false;
    }
    try
    {
        resized.assign(byteCount, 0);
    }
    catch (const std::bad_alloc &)
    {
        return false;
    }
    const std::uint32_t copyWidth  = std::min(record.width, width);
    const std::uint32_t copyHeight = std::min(record.height, height);
    for (std::uint32_t row = 0; row < copyHeight; ++row)
    {
        const std::size_t sourceOffset      = static_cast<std::size_t>(row) * record.width * 4;
        const std::size_t destinationOffset = static_cast<std::size_t>(row) * width * 4;
        std::copy_n(record.headlessRgba.data() + sourceOffset,
            static_cast<std::size_t>(copyWidth) * 4,
            resized.data() + destinationOffset);
    }
    record.headlessRgba.swap(resized);
    if (record.width != width || record.height != height)
    {
        record.width             = width;
        record.height            = height;
        record.framebufferWidth  = width;
        record.framebufferHeight = height;
        queueWindowEvent(record, WindowEvent{.kind = WindowEventKind::Resized, .width = width, .height = height});
        queueWindowEvent(record,
            WindowEvent{
                .kind = WindowEventKind::FramebufferResized, .framebufferWidth = width, .framebufferHeight = height});
    }
    return true;
}

// There is no window system to talk to, so positions are tracked (and
// reported by getPosition) instead of applied.
bool HeadlessWindowBackend::setPosition(WindowRecord &record, std::int32_t x, std::int32_t y)
{
    record.positionX = x;
    record.positionY = y;
    return true;
}

bool HeadlessWindowBackend::getPosition(const WindowRecord &record, std::int32_t *outX, std::int32_t *outY) const
{
    if (outX == nullptr || outY == nullptr)
    {
        return false;
    }
    *outX = record.positionX;
    *outY = record.positionY;
    return true;
}

void HeadlessWindowBackend::setOpacity(WindowRecord &record, float opacity)
{
    record.opacity = std::clamp(opacity, 0.0f, 1.0f);
}

void HeadlessWindowBackend::setVisible(WindowRecord &record, bool visible)
{
    record.visible = visible;
}

void HeadlessWindowBackend::setResizable(WindowRecord &record, bool resizable)
{
    record.resizable = resizable;
}

void HeadlessWindowBackend::setDecorated(WindowRecord &record, bool decorated)
{
    record.decorated = decorated;
}

void HeadlessWindowBackend::setFloating(WindowRecord &record, bool floating)
{
    record.floating = floating;
}

// Iconify/restore publish the same Minimized/Restored events the GLFW
// backend produces, so event-driven code can be exercised headlessly.
void HeadlessWindowBackend::iconify(WindowRecord &record)
{
    if (!record.iconified)
    {
        record.iconified = true;
        queueWindowEvent(record, WindowEvent{.kind = WindowEventKind::Minimized});
    }
}

void HeadlessWindowBackend::restore(WindowRecord &record)
{
    if (record.iconified || record.maximized)
    {
        record.iconified = false;
        record.maximized = false;
        queueWindowEvent(record, WindowEvent{.kind = WindowEventKind::Restored});
    }
}

// Maximization changes no pixels on a headless surface, so only the tracked
// state moves; there is no matching event kind.
void HeadlessWindowBackend::maximize(WindowRecord &record)
{
    record.maximized = true;
}

bool HeadlessWindowBackend::getWindowAttributes(const WindowRecord &record, WindowAttributes *outAttributes) const
{
    if (outAttributes == nullptr)
    {
        return false;
    }
    *outAttributes             = {};
    outAttributes->visible     = record.visible;
    outAttributes->iconified   = record.iconified;
    outAttributes->maximized   = record.maximized;
    outAttributes->resizable   = record.resizable;
    outAttributes->decorated   = record.decorated;
    outAttributes->floating    = record.floating;
    outAttributes->opacity     = record.opacity;
    outAttributes->contentScaleX = 1.0f;
    outAttributes->contentScaleY = 1.0f;
    return true;
}

bool HeadlessWindowBackend::getContentScale(const WindowRecord &, float *outX, float *outY) const
{
    if (outX == nullptr || outY == nullptr)
    {
        return false;
    }
    *outX = 1.0f;
    *outY = 1.0f;
    return true;
}

bool HeadlessWindowBackend::setClipboardText(const WindowRecord &record, const char *text)
{
    if (text == nullptr)
        return false;
    const std::size_t length = boundedStringLength(text, record.limits.clipboardBytes);
    if (length > record.limits.clipboardBytes || !isValidUtf8(text, length))
        return false;
    try
    {
        clipboardText_.assign(text, length);
        return true;
    }
    catch (...)
    {
        return false;
    }
}

bool HeadlessWindowBackend::copyClipboardText(const WindowRecord &, const char **outText) const
{
    if (outText == nullptr)
        return false;
    *outText = clipboardText_.c_str();
    return true;
}

// VK_KHR_surface + VK_EXT_headless_surface when the build has headless
// Vulkan; no extensions otherwise.
const char *const *HeadlessWindowBackend::requiredInstanceExtensions(std::uint32_t *outCount) const
{
#if defined(ENGINE_WINDOW_HEADLESS_VULKAN)

    static const char *extensions[] = {"VK_KHR_surface", "VK_EXT_headless_surface"};
    if (outCount != nullptr)
    {
        *outCount = sizeof(extensions) / sizeof(extensions[0]);
    }
    return extensions;
#else
    (void)outCount;
    return nullptr;
#endif
}

} // namespace window
} // namespace engine
