// Shared module-support kit of the CPU lighting modules (radiance_cache,
// reflection_field).
//
// Both modules are kernel participants with the same skeleton: a surface
// registry keyed by opaque handles, a configuration section read through the
// participant context (and re-read on live reload), a built-in fallback
// environment shaded with when the optional pbr provider is absent, and a
// static-frame skip that freezes converged output while the camera, the
// scene, and the environment are all unchanged. Those pieces are identical
// byte for byte, so they live here once instead of being kept textually in
// sync per module.
//
// Header-only, over the participant interface, the pbr and direct_lighting
// capability headers, the shared environment core, and GLM.

#pragma once

#include <engine/direct_lighting/capabilities.hpp>
#include <engine/kernel/participant_interface.hpp>
#include <engine/pbr/capabilities.hpp>
#include <engine/renderer/lighting_ray_core.hpp>
#include <engine/renderer/lighting_scene_core.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

#include <glm/geometric.hpp>
#include <glm/glm.hpp>
#include <glm/gtc/type_ptr.hpp>

namespace engine::lighting
{

// ---- configuration section reader ----------------------------------------------

// Typed readers over one module's configuration section with the fallback /
// range contract both registries apply: a missing key, an out-of-range value,
// or a non-finite float falls back to the documented default.
struct ConfigSectionReader
{
    ParticipantContext *context = nullptr;
    const char         *section = "";

    std::int64_t integer(const char *key, std::int64_t fallback, std::int64_t minimum, std::int64_t maximum) const
    {
        const auto value = context->configurationIntegerInSection(section, key);
        if (!value.has_value() || *value < minimum || *value > maximum)
        {
            return fallback;
        }
        return *value;
    }
    double floating(const char *key, double fallback, double minimum, double maximum) const
    {
        const auto value = context->configurationFloatingInSection(section, key);
        if (!value.has_value() || !std::isfinite(*value) || *value < minimum || *value > maximum)
        {
            return fallback;
        }
        return *value;
    }
    bool boolean(const char *key, bool fallback) const
    {
        const auto value = context->configurationBooleanInSection(section, key);
        return value.has_value() ? *value : fallback;
    }
    // Three-float vector reader (directions, colors): a wrong arity or a
    // non-finite component falls back; `nonNegative` also rejects negative
    // components (color keys).
    glm::vec3 vector3(const char *key, glm::vec3 fallback, bool nonNegative) const
    {
        const std::vector<double> values = context->configurationFloatingArrayInSection(section, key);
        if (values.size() != 3 || !std::isfinite(values[0]) || !std::isfinite(values[1]) || !std::isfinite(values[2])
            || (nonNegative && (values[0] < 0.0 || values[1] < 0.0 || values[2] < 0.0)))
        {
            return fallback;
        }
        return glm::vec3(static_cast<float>(values[0]), static_cast<float>(values[1]),
            static_cast<float>(values[2]));
    }
    std::string text(const char *key, const char *fallback) const
    {
        return context->configurationStringInSection(section, key).value_or(fallback);
    }
};

// ---- built-in fallback environment ----------------------------------------------

// The environment both modules shade with when the optional pbr capability is
// absent (or its copy fails): the same defaults the renderer's built-in
// environment carries, overridable so a headless consumer without pbr can
// still tune the sun and the hemispheric skylight.
struct FallbackEnvironment
{
    glm::vec3 sunDirection{0.45f, 0.62f, 0.35f};
    glm::vec3 sunColor{1.0f, 0.96f, 0.88f};
    float     sunIntensity     = 3.0f;
    bool      sunEnabled       = true;
    glm::vec3 ambientSky{0.55f, 0.65f, 0.80f};
    glm::vec3 ambientGround{0.35f, 0.30f, 0.25f};
    float     ambientIntensity = 0.5f;
};

// Snapshots the fallback environment, then the pbr provider over it, then the
// direct_lighting light set into `snapshot` (an EnvironmentCore derivative
// that also carries a `preparedLights` vector of engine::lighting::PreparedLight).
// Inactive lights (zero intensity or black color) are dropped and the
// per-light shading constants are precomputed, so the per-texel evaluation
// never re-normalizes or re-trigonometrise. `lightsScratch` is the caller's
// worst-case light buffer (a member, not a local: steady-state evaluates stop
// hitting the allocator). `outPbrVersion` / `outLightsVersion` receive the
// provider version counters the caller compares against the previous frame to
// detect environment changes.
template <typename Snapshot>
void snapshotEnvironmentInto(Snapshot &snapshot, const FallbackEnvironment &fallback,
    const pbr::PbrCapability *pbr, const direct_lighting::DirectLightingCapability *directLighting,
    std::vector<direct_lighting::DirectLight> &lightsScratch, std::uint64_t &outPbrVersion,
    std::uint64_t &outLightsVersion)
{
    snapshot.hasSun           = true;
    snapshot.sunEnabled       = fallback.sunEnabled;
    snapshot.sunDirection     = glm::normalize(fallback.sunDirection);
    if (!std::isfinite(snapshot.sunDirection.x) || !std::isfinite(snapshot.sunDirection.y)
        || !std::isfinite(snapshot.sunDirection.z))
    {
        // A zero (or degenerate) configured direction: fall back to the
        // built-in default instead of a NaN direction.
        snapshot.sunDirection = glm::normalize(glm::vec3(0.45f, 0.62f, 0.35f));
    }
    snapshot.sunColor         = fallback.sunColor;
    snapshot.sunIntensity     = fallback.sunIntensity;
    snapshot.ambientSky       = fallback.ambientSky;
    snapshot.ambientGround    = fallback.ambientGround;
    snapshot.ambientIntensity = fallback.ambientIntensity;
    outPbrVersion = copyPbrEnvironment(pbr, snapshot);
    outLightsVersion = 0;
    if (directLighting != nullptr && directLighting->copyLights != nullptr)
    {
        lightsScratch.resize(direct_lighting::maxDirectLights);
        const std::uint32_t count = directLighting->copyLights(directLighting->self,
            lightsScratch.data(), static_cast<std::uint32_t>(lightsScratch.size()), &outLightsVersion);
        const std::size_t lightCount = std::min<std::size_t>(count, lightsScratch.size());
        snapshot.preparedLights.clear();
        snapshot.preparedLights.reserve(lightCount);
        for (std::size_t index = 0; index < lightCount; ++index)
        {
            typename Snapshot::PreparedDirectLight prepared;
            if (prepareLight(lightsScratch[index], prepared))
            {
                snapshot.preparedLights.push_back(prepared);
            }
        }
    }
    else
    {
        snapshot.preparedLights.clear();
    }
}

// ---- static-frame skip ------------------------------------------------------------

// Change tracking behind both modules' static-frame skip: mutators mark the
// view or the scene dirty, evaluate() consumes the flags, and when the
// inputs stayed clean for the derived convergence window the frame returns
// early (the published snapshots' versions stop changing, so renderers
// polling them skip their per-frame upload too).
struct StaticFrameTracker
{
    bool          viewDirty        = true;
    bool          sceneDirty       = true;
    bool          hasPreviousView  = false;
    std::uint32_t framesSinceDirty = 0;
    // Frames of clean input the caches need before the output may freeze;
    // each module derives it from its own convergence behavior.
    std::uint32_t convergenceFrames = 0;

    // Consumes one evaluate()'s change flags (`extraChanged` bundles the
    // provider-driven signals a module tracks beyond view and scene, such as
    // an environment or probe-grid version change). Returns true when the
    // frame may skip under `skipEnabled`.
    bool beginEvaluate(bool skipEnabled, bool viewChanged, bool sceneChanged, bool extraChanged)
    {
        if (viewChanged || sceneChanged || extraChanged)
        {
            framesSinceDirty = 0;
        }
        const bool clean = hasPreviousView && !viewChanged && !sceneChanged && !extraChanged;
        if (skipEnabled && clean && framesSinceDirty >= convergenceFrames)
        {
            return true;
        }
        ++framesSinceDirty;
        return false;
    }
};

// Exact compare of a stored matrix against a caller-supplied column-major 16
// float array (the setView change-detection contract).
inline bool matrixEqualsColumnMajor(const glm::mat4 &matrix, const float *columnMajor16)
{
    for (std::uint32_t column = 0; column < 4; ++column)
    {
        for (std::uint32_t row = 0; row < 4; ++row)
        {
            if (matrix[column][row] != columnMajor16[column * 4 + row])
            {
                return false;
            }
        }
    }
    return true;
}

// ---- surface registry --------------------------------------------------------------

// Handle-keyed surface storage shared by both modules: the surfaces vector is
// the registry's index space, the map answers handle lookups in O(1) (dynamic
// surfaces re-look up their entry every frame), destroy swaps the last
// surface into the hole and fixes its map entry up, so removal stays O(1)
// like the lookup (a middle erase would shift every later index and force an
// O(n) map walk). The registration order is an implementation detail the
// consumers never observe - they hold handles.
template <typename Surface, typename Handle, Handle InvalidHandle>
struct SurfaceRegistry
{
    std::vector<Surface> surfaces;
    std::unordered_map<Handle, std::uint32_t> indexByHandle;
    std::uint32_t capacity  = 256;
    Handle        nextHandle = static_cast<Handle>(1);

    static constexpr Handle invalid = InvalidHandle;

    // Index of `handle`, or sceneNoSurface when unknown.
    std::uint32_t indexOf(Handle handle) const
    {
        const auto found = indexByHandle.find(handle);
        if (found == indexByHandle.end() || found->second >= surfaces.size())
        {
            return sceneNoSurface;
        }
        return found->second;
    }
    // Appends an initialized surface and consumes a handle. Returns
    // invalid when the registry or the handle space is full (the caller
    // checks `full()` first for its own error reporting). The handle space
    // ends at the last value that cannot collide with the sceneNoSurface
    // sentinel the lookups return.
    Handle append(Surface &&surface)
    {
        if (full() || nextHandle == static_cast<Handle>(0xffffffffu))
        {
            return invalid;
        }
        const Handle handle = nextHandle++;
        surface.handle = handle;
        indexByHandle.emplace(handle, static_cast<std::uint32_t>(surfaces.size()));
        surfaces.push_back(std::move(surface));
        return handle;
    }
    bool full() const
    {
        return surfaces.size() >= capacity;
    }
    // Removes the surface at `index` (swap-and-pop; see above).
    void removeAt(std::uint32_t index)
    {
        indexByHandle.erase(surfaces[index].handle);
        if (index + 1u < surfaces.size())
        {
            surfaces[index] = std::move(surfaces.back());
            indexByHandle[surfaces[index].handle] = index;
        }
        surfaces.pop_back();
    }
    void clear()
    {
        surfaces.clear();
        indexByHandle.clear();
    }
};

} // namespace engine::lighting
