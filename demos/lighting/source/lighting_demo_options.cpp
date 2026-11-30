// Environment-variable options of the lighting demo (see
// lighting_demo_options.hpp): the DEMO_* variables replace the flags the
// demo used to carry, with the same validation bounds.
#include "lighting_demo_options.hpp"

#include "demo_environment.hpp"

#include <array>
#include <cstdlib>
#include <string>

namespace demo::lighting_demo
{
namespace
{

using demo::environment::readDouble;
using demo::environment::readFlag;
using demo::environment::readUint64;

bool readView(LightingDemoOptions &options, std::string &outError)
{
    const char *raw = std::getenv("DEMO_VIEW");
    if (raw == nullptr || *raw == '\0')
    {
        return true;
    }
    const std::string value(raw);
    static const std::array<const char *, 3> kViews{"field", "showcase", "pool"};
    for (const char *view : kViews)
    {
        if (value == view)
        {
            options.view = value;
            return true;
        }
    }
    outError = "invalid DEMO_VIEW '" + value + "'; expected field|showcase|pool";
    return false;
}

bool readOrigin(LightingDemoOptions &options, std::string &outError)
{
    const char *raw = std::getenv("DEMO_ORIGIN");
    if (raw == nullptr || *raw == '\0')
    {
        return true;
    }
    const std::string value(raw);
    std::size_t split = value.find(',');
    if (split == std::string::npos || split == 0 || split + 1 == value.size())
    {
        outError = "invalid DEMO_ORIGIN '" + value + "'; expected <x>,<z> in meters";
        return false;
    }
    // The shared parser (demo::environment::readDouble) rejects NaN/Inf and
    // trailing garbage the raw std::stod accepted - a NaN anchor would
    // propagate into every scene placement and render the whole scene as
    // NaN positions with no error reported.
    constexpr double originLimitMeters = 1.0e12; // planetary placements and far beyond
    const std::string xText = value.substr(0, split);
    const std::string zText = value.substr(split + 1);
    double x = 0.0;
    double z = 0.0;
    if (!demo::environment::readDoubleValue("DEMO_ORIGIN.x", xText.c_str(), x, -originLimitMeters, originLimitMeters,
            outError)
        || !demo::environment::readDoubleValue("DEMO_ORIGIN.z", zText.c_str(), z, -originLimitMeters, originLimitMeters,
            outError))
    {
        outError = "invalid DEMO_ORIGIN '" + value + "'; expected <x>,<z> in meters";
        return false;
    }
    options.originMeters[0] = x;
    options.originMeters[1] = z;
    return true;
}

} // namespace

bool lightingDemoOptionsFromEnvironment(LightingDemoOptions &options, std::string &outError)
{
    if (!readView(options, outError) || !readOrigin(options, outError))
    {
        return false;
    }
    std::uint64_t objectCount = options.objectCount;
    // The registries' own hard cap (65536 surfaces minus the scene's fixed
    // cluster overhead) bounds the scatter: past it, registration would
    // fail at startup whatever the staging stages.
    if (!readUint64("DEMO_OBJECTS", objectCount, 1, 65472ull, outError))
    {
        return false;
    }
    options.objectCount = static_cast<std::uint32_t>(objectCount);
    if (!readDouble("DEMO_DYNAMIC", options.dynamicShare, 0.0, 1.0, outError))
    {
        return false;
    }
    std::uint64_t lightCount = options.lightCount;
    // The registered set holds the scatter plus the showcase lamp; the
    // module's own 65536 registration cap bounds the request (the shading
    // side keeps its own per-frame budget).
    if (!readUint64("DEMO_LIGHTS", lightCount, 1, 65535ull, outError))
    {
        return false;
    }
    options.lightCount = static_cast<std::uint32_t>(lightCount);
    std::uint64_t seed = options.seed;
    if (!readUint64("DEMO_SEED", seed, 0, 0xffffffffffffffffull, outError))
    {
        return false;
    }
    options.seed = seed;
    if (!readDouble("DEMO_FIELD", options.fieldMeters, 8.0, 10000.0, outError))
    {
        return false;
    }
    const char *showcase = std::getenv("DEMO_SHOWCASE");
    if (showcase != nullptr && *showcase != '\0')
    {
        const std::string value(showcase);
        if (value == "on")
        {
            options.showcaseEnabled = true;
        }
        else if (value == "off")
        {
            options.showcaseEnabled = false;
        }
        else
        {
            outError = "invalid DEMO_SHOWCASE '" + value + "'; expected on|off";
            return false;
        }
    }
    std::uint64_t frames = options.frames;
    if (!readUint64("DEMO_FRAMES", frames, 1, 1000000ull, outError))
    {
        return false;
    }
    options.frames = static_cast<std::uint32_t>(frames);
    std::uint64_t warmup = options.warmupFrames;
    if (!readUint64("DEMO_WARMUP", warmup, 0, 1000000ull, outError))
    {
        return false;
    }
    options.warmupFrames = static_cast<std::uint32_t>(warmup);
    std::uint64_t statsEvery = options.statsEveryFrames;
    if (!readUint64("DEMO_STATS_EVERY", statsEvery, 0, 1000000ull, outError))
    {
        return false;
    }
    options.statsEveryFrames = static_cast<std::uint32_t>(statsEvery);
    const char *screenshot = std::getenv("DEMO_SCREENSHOT");
    if (screenshot != nullptr && *screenshot != '\0')
    {
        options.screenshotPath = screenshot;
    }
    std::uint64_t screenshotFrame = 0;
    if (!readUint64("DEMO_SCREENSHOT_FRAME", screenshotFrame, 0, 1000000ull, outError))
    {
        return false;
    }
    const char *screenshotFrameRaw = std::getenv("DEMO_SCREENSHOT_FRAME");
    // An empty-but-present value means unset, like every other empty DEMO_*
    // value (readUint64 already skipped it): without the emptiness gate the
    // screenshot would land on frame 0 instead of the default last frame.
    if (screenshotFrameRaw != nullptr && *screenshotFrameRaw != '\0')
    {
        options.screenshotFrame = static_cast<std::uint32_t>(screenshotFrame);
    }
    const char *frameTimes = std::getenv("DEMO_FRAME_TIMES");
    if (frameTimes != nullptr && *frameTimes != '\0')
    {
        options.frameTimesPath = frameTimes;
    }
    return readFlag("DEMO_ORBIT", options.orbit, outError)
        && readFlag("DEMO_SELF_TEST", options.selfTest, outError);
}

} // namespace demo::lighting_demo
