// reflection_field scene side: the surface registry's geometry storage and
// the ray-tracing core (per-surface local-space BVHs under a top-level BVH),
// plus the radiance_cache probe-grid copy and its irradiance/radiance lookups.
//
// The tracing structure deliberately mirrors radiance_cache's scene module: rays
// transform into each surface's local space so a moving instance never
// rebuilds its surface BVH, and an exact-identity transform skips the
// local<->world arithmetic on the hot path.

#include "reflection_field_internal.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <numeric>
#include <vector>

namespace engine
{
namespace reflection_field
{

// The closest-hit traversal (per-surface BVHs under the top-level surface
// BVH) is the shared scene core's traceSurfaces; the entry point below adds
// the module's hit payload on top of it. The shared sentinel keeps the
// exclusion argument's meaning aligned with the module's own noSurface.

// ---- public trace entry point -------------------------------------------------------

RfHit rfTraceScene(const RfPipelineState &state, const SceneRay &ray)
{
    RfHit result;
    const SceneSurfaceHit surfaceHit = traceSurfaces(state.registry.surfaces, state.tlas, state.tlasSurfaces, ray,
        sceneNoSurface);
    result.hit          = surfaceHit.hit;
    result.t           = surfaceHit.t;
    result.surfaceIndex = surfaceHit.surfaceIndex;
    if (!surfaceHit.hit)
    {
        result.surfaceIndex = noSurface;
        return result;
    }
    const RfSurface         &surface  = state.registry.surfaces[surfaceHit.surfaceIndex];
    const SceneSurfaceGeometry &geometry = surface.geometry;
    const std::uint32_t i0 = geometry.indices[surfaceHit.triangleIndex * 3 + 0];
    const std::uint32_t i1 = geometry.indices[surfaceHit.triangleIndex * 3 + 1];
    const std::uint32_t i2 = geometry.indices[surfaceHit.triangleIndex * 3 + 2];
    const glm::vec3    &b  = surfaceHit.barycentric;

    // Local position, smooth normal (with the degenerate-geometric fallback),
    // and raw geometric normal come from the shared scene core - the same
    // interpolation every other hit of the two lighting registries reads.
    const SceneLocalShading shading = localShadingAt(geometry, surfaceHit.triangleIndex, b);
    const glm::vec3 localPosition = shading.position;
    const glm::vec3 localNormal   = shading.normal;
    const glm::vec3 localAlbedo = geometry.colors[i0] * b.x + geometry.colors[i1] * b.y
                                 + geometry.colors[i2] * b.z;
    const glm::vec3 geometric = shading.geometric;
    const float geometricLength = shading.geometricLength;

    result.position = glm::vec3(surface.transform * glm::vec4(localPosition, 1.0f));
    // Normals transform through the inverse transpose: the plain linear
    // matrix skews them under non-uniform scale.
    result.normal   = surface.localIsWorld ? localNormal : glm::normalize(surface.normalMatrix * localNormal);
    result.albedo   = surface.albedo * localAlbedo;
    // Reflection rays start on surfaces and legitimately strike the back of
    // thin geometry (the inside of the room's outer shell, seen from outside
    // through a miss). Report a backface only when BOTH the smooth and the
    // geometric normal face away, mirroring radiance_cache's anti-leak rule.
    const glm::vec3 worldGeometric = geometricLength > 1.0e-12f
        ? (surface.localIsWorld ? geometric / geometricLength
                                : glm::normalize(surface.normalMatrix * geometric))
        : result.normal;
    const bool smoothFaces  = glm::dot(result.normal, ray.direction) <= 0.0f;
    const bool geometricFaces = glm::dot(worldGeometric, ray.direction) <= 0.0f;
    result.backface = !smoothFaces && !geometricFaces;
    if (!smoothFaces && geometricFaces)
    {
        // Smooth normal disagrees with the winding: trust the smooth one for
        // shading but keep the reported normal facing the ray so the caller's
        // hemisphere logic stays well defined.
        result.normal = -result.normal;
    }
    return result;
}

bool rfUpdateSurfaceTransform(RfSurface &surface, const glm::mat4 &transform)
{
    // The matrices, cached pieces, identity flag, axis scale, and world
    // bounds come from the shared scene core (validated before anything is
    // committed; the caller keeps the previous transform on a singular one).
    if (!applySurfaceTransform(surface, transform))
    {
        return false;
    }
    // The raster caches depend on the transform: the projected triangles and
    // the world-space vertex positions rebuild on the next raster pass.
    surface.rasterBuiltSerial = 0;
    surface.rasterWorldDirty  = true;
    return true;
}

void rfEnsureSceneTlas(RfPipelineState &state)
{
    if (!state.tlasDirty)
    {
        return;
    }
    // Built by the shared scene core into locals and swapped in on success: a
    // failed allocation half way leaves the previous tree in place (with the
    // dirty flag still set) instead of an empty TLAS that silently swallows
    // every ray. Excluded surfaces stay out of the tree; a surface with an
    // empty BVH cannot be hit, and the traversal's per-surface test skips it
    // without paying a transform.
    buildSceneTlas(state.registry.surfaces,
        [](const RfSurface &surface) { return !surface.excluded; },
        state.tlas, state.tlasSurfaces, state.tlasDirty);
}

// ---- probe grid copy + lookups ------------------------------------------------------

bool rfRefreshProbeGrid(RfPipelineState &state, const radiance_cache::RadianceCacheCapability *capability)
{
    if (capability == nullptr || capability->copyProbes == nullptr)
    {
        return false;
    }
    std::uint64_t version = 0;
    radiance_cache::RadianceProbeHeader header{};
    capability->copyProbes(capability->self, nullptr, 0, &header, &version);
    if (state.probeGrid.valid() && version == state.probeGrid.version)
    {
        return false; // unchanged copy
    }
    RfProbeGrid grid;
    grid.header = header;
    if (header.probeCount != 0)
    {
        grid.probes.resize(header.probeCount);
        const std::uint32_t copied = capability->copyProbes(capability->self,
            grid.probes.data(), header.probeCount, &grid.header, &version);
        grid.probes.resize(std::min<std::uint32_t>(copied, header.probeCount));
    }
    grid.version = version;

    // Level descriptors (renderer's buildProbeLevels semantics).
    if (!grid.probes.empty() && header.level0Dimensions[0] >= 2u && header.level1Dimensions[0] >= 2u
        && header.level0ProbeOffset < grid.probes.size() && header.level1ProbeOffset < grid.probes.size()
        && header.level1ProbeOffset > header.level0ProbeOffset)
    {
        grid.level0.anchor = glm::make_vec3(grid.probes[header.level0ProbeOffset].position);
        grid.level0.dims   = glm::ivec3(static_cast<int>(header.level0Dimensions[0]),
            static_cast<int>(header.level0Dimensions[1]), static_cast<int>(header.level0Dimensions[2]));
        grid.level0.spacing = header.level0Spacing;
        grid.level0.offset  = header.level0ProbeOffset;
        grid.level1.anchor  = glm::make_vec3(grid.probes[header.level1ProbeOffset].position);
        grid.level1.dims    = glm::ivec3(static_cast<int>(header.level1Dimensions[0]),
            static_cast<int>(header.level1Dimensions[1]), static_cast<int>(header.level1Dimensions[2]));
        grid.level1.spacing = header.level1Spacing;
        grid.level1.offset  = header.level1ProbeOffset;
        grid.levelsBuilt    = true;
    }
    state.probeGrid = std::move(grid);
    return true;
}

namespace
{

// Trilinear footprint of one position: the eight surrounding lattice probes'
// SH2 blocks and validities gathered into per-thread contiguous storage.
// Hit shading evaluates these lookups for every traced ray (and the debug
// views for every texel), and rays of one surface overwhelmingly share their
// lattice cell, so gathering once per cell removes the scattered probe-array
// loads from the per-ray path. The gathered values are the probes' own data
// verbatim and the evaluation keeps the direct walk's corner order, weights,
// and arithmetic, so results are identical. The cache identity pins the grid
// version (the provider republishes on content change), the level descriptor,
// and the base corner.
struct CachedFootprint
{
    std::uint64_t version = 0;
    glm::vec3     anchor{0.0f};
    float         spacing = 0.0f;
    glm::ivec3    dims{0};
    std::uint32_t offset  = 0;
    glm::ivec3    base{0};
    bool          filled = false;
    glm::vec3     sh2[8][9]{};
    float         validity[8]{};
};

// Picks the lattice level for a world position (renderer semantics: level 0
// inside its half-cell-extended bounds, level 1 everywhere else).
const RfProbeLevel *probeLevelFor(const RfProbeGrid &grid, const glm::vec3 &position)
{
    if (!grid.levelsBuilt)
    {
        return nullptr;
    }
    const glm::vec3 local   = position - grid.level0.anchor;
    const glm::vec3 extent0 = glm::vec3(grid.level0.dims - 1) * grid.level0.spacing;
    const float     halfCell0 = grid.level0.spacing * 0.5f;
    const bool insideLevel0 = glm::all(glm::bvec4(local.x >= -halfCell0, local.y >= -halfCell0,
        local.z >= -halfCell0, true))
        && glm::all(glm::bvec4(local.x <= extent0.x + halfCell0, local.y <= extent0.y + halfCell0,
            local.z <= extent0.z + halfCell0, true));
    return insideLevel0 ? &grid.level0 : &grid.level1;
}

// Gathers (or replays from the cache) the footprint of `position` on `level`:
// fills the fraction and the per-slot weights (lattice x validity) and the
// weight sum, in the corner order the direct gather used. Returns false when
// no probe of the footprint carries data.
bool probeFootprint(const RfPipelineState &state, const RfProbeLevel &level, const glm::vec3 &position,
    CachedFootprint &cache, float weights[8], float &weightSum)
{
    const RfProbeGrid &grid = state.probeGrid;
    // The scaled position is clamped into int32 range before the cell
    // conversion: the float-to-int conversion of an out-of-range value is
    // undefined, and the ivec3 clamp below only runs after it. A position
    // far outside the level still resolves to the border cell (the
    // radiance cache applies the same rule to its lattice walk).
    const glm::vec3 scaledCell = glm::clamp((position - level.anchor) / level.spacing,
        glm::vec3(-1.0e9f), glm::vec3(1.0e9f));
    const glm::vec3 cell       = scaledCell;
    const glm::ivec3 base    = glm::clamp(glm::ivec3(glm::floor(cell)), glm::ivec3(0), level.dims - glm::ivec3(2));
    // Smoothstep per axis (the DDGI probe-blend convention the radiance
    // cache's own lattice walk and the renderer's gi_probe_sampling twin both
    // apply): plain trilinear weights step their derivative at every lattice
    // boundary, and broad flats photograph the lattice as a cell grid. The
    // curve keeps the weights' endpoints and unit sum while making the join
    // C1, so every walk of the same probe grid blends identically.
    const glm::vec3 rawFraction = glm::clamp(cell - glm::vec3(base), 0.0f, 1.0f);
    const glm::vec3 fraction   = rawFraction * rawFraction * (3.0f - 2.0f * rawFraction);
    if (!cache.filled || cache.version != grid.version || cache.base != base
        || cache.spacing != level.spacing || cache.dims != level.dims || cache.offset != level.offset
        || cache.anchor != level.anchor)
    {
        cache.version = grid.version;
        cache.anchor  = level.anchor;
        cache.spacing = level.spacing;
        cache.dims    = level.dims;
        cache.offset  = level.offset;
        cache.base    = base;
        for (int cornerZ = 0; cornerZ < 2; ++cornerZ)
        {
            for (int cornerY = 0; cornerY < 2; ++cornerY)
            {
                for (int cornerX = 0; cornerX < 2; ++cornerX)
                {
                    const glm::ivec3 corner = base + glm::ivec3(cornerX, cornerY, cornerZ);
                    const std::size_t probeIndex = static_cast<std::size_t>(level.offset)
                        + static_cast<std::size_t>(corner.x + level.dims.x * (corner.y + level.dims.y * corner.z));
                    const std::uint32_t slot = static_cast<std::uint32_t>(cornerZ * 4 + cornerY * 2 + cornerX);
                    if (probeIndex >= grid.probes.size())
                    {
                        cache.validity[slot] = 0.0f;
                        std::fill(std::begin(cache.sh2[slot]), std::end(cache.sh2[slot]), glm::vec3(0.0f));
                        continue;
                    }
                    const radiance_cache::RadianceProbe &probe = grid.probes[probeIndex];
                    for (std::uint32_t band = 0; band < 9; ++band)
                    {
                        cache.sh2[slot][band] = glm::vec3(probe.sh2[band][0], probe.sh2[band][1], probe.sh2[band][2]);
                    }
                    cache.validity[slot] = probe.validity;
                }
            }
        }
        cache.filled = true;
    }
    weightSum = 0.0f;
    for (std::uint32_t slot = 0; slot < 8; ++slot)
    {
        const float latticeWeight
            = (static_cast<float>(slot & 1u) * fraction.x + (1.0f - static_cast<float>(slot & 1u)) * (1.0f - fraction.x))
              * (static_cast<float>((slot >> 1) & 1u) * fraction.y
                  + (1.0f - static_cast<float>((slot >> 1) & 1u)) * (1.0f - fraction.y))
              * (static_cast<float>((slot >> 2) & 1u) * fraction.z
                  + (1.0f - static_cast<float>((slot >> 2) & 1u)) * (1.0f - fraction.z));
        weights[slot] = latticeWeight * cache.validity[slot];
        if (cache.validity[slot] > 0.0f)
        {
            weightSum += weights[slot];
        }
        else
        {
            weights[slot] = 0.0f;
        }
    }
    return weightSum > 1.0e-6f;
}

} // namespace

bool rfProbeIrradiance(
    const RfPipelineState &state, const glm::vec3 &position, const glm::vec3 &normal, glm::vec3 &outIrradiance)
{
    outIrradiance = glm::vec3(0.0f);
    const RfProbeGrid &grid = state.probeGrid;
    const RfProbeLevel *level = probeLevelFor(grid, position);
    if (level == nullptr)
    {
        return false;
    }
    static thread_local CachedFootprint irradianceCache;
    float    weights[8]   = {};
    float    weightSum    = 0.0f;
    if (!probeFootprint(state, *level, position, irradianceCache, weights, weightSum))
    {
        return false;
    }
    // The tangent-plane (geometric) term of the probe weights comes from the
    // shared radiance_cache::probeTangentPlaneFactor - the exported-grid
    // convention the provider's world cache and the renderer's probe walk
    // also apply. The term runs in its factored form (the renderer twin's
    // shape in gi_probe_sampling.hpp): the pixel-level base alignment
    // measured against the cell's base corner plus the corner's unit offsets
    // dotted with the normal, so no corner position is rebuilt per probe.
    // Each valid corner evaluates through the shared vectorized irradiance
    // (lighting_ray_core.hpp) into one vec3 accumulator.
    const float inverseSpacing = 1.0f / std::max(level->spacing, 1.0e-5f);
    const engine::lighting::Sh2BasisTerms basis = engine::lighting::sh2BasisTermsFor(normal);
    const float baseAlignment = glm::dot(
        normal, level->anchor + glm::vec3(irradianceCache.base) * level->spacing - position) * inverseSpacing;
    float     valid = 0.0f;
    float     weightedSum = 0.0f;
    glm::vec3 sum(0.0f);
    for (std::uint32_t slot = 0; slot < 8; ++slot)
    {
        if (weights[slot] <= 0.0f)
        {
            continue;
        }
        float alignment = baseAlignment;
        if (slot & 1u)
        {
            alignment += normal.x;
        }
        if ((slot >> 1) & 1u)
        {
            alignment += normal.y;
        }
        if ((slot >> 2) & 1u)
        {
            alignment += normal.z;
        }
        const float weight = weights[slot] * radiance_cache::probeTangentPlaneAlignmentFactor(alignment);
        if (weight <= 1.0e-8f)
        {
            continue;
        }
        sum += engine::lighting::evaluateSh2IrradianceVec3(&irradianceCache.sh2[slot][0].x, basis) * weight;
        valid += irradianceCache.validity[slot] * weight;
        weightedSum += weight;
    }
    if (weightedSum <= 1.0e-6f)
    {
        return false;
    }
    // Renormalized like the renderer's giProbeGridIrradiance and the world
    // cache's worldCacheIrradiance: the tangent-plane factor gates WHICH
    // probes blend (the anti-leak rule), it does not attenuate the blend of
    // the survivors - attenuating here would darken reflections' diffuse GI
    // against the same scene's shading, and both sides of the exported-grid
    // convention must agree.
    outIrradiance = sum / weightedSum;
    return valid > 0.0f;
}

bool rfProbeRadiance(
    const RfPipelineState &state, const glm::vec3 &position, const glm::vec3 &direction, glm::vec3 &outRadiance)
{
    outRadiance = glm::vec3(0.0f);
    const RfProbeGrid &grid = state.probeGrid;
    const RfProbeLevel *level = probeLevelFor(grid, position);
    if (level == nullptr)
    {
        return false;
    }
    static thread_local CachedFootprint radianceCache;
    float    weights[8]   = {};
    float    weightSum    = 0.0f;
    if (!probeFootprint(state, *level, position, radianceCache, weights, weightSum))
    {
        return false;
    }
    // The shared vectorized evaluation (evaluateSh2Radiance's core): the
    // basis terms are computed once for the shared direction and every
    // corner evaluates its three channels as packed lanes.
    const engine::lighting::Sh2BasisTerms basis = engine::lighting::sh2BasisTermsFor(direction);
    float valid = 0.0f;
    for (std::uint32_t slot = 0; slot < 8; ++slot)
    {
        if (weights[slot] <= 0.0f)
        {
            continue;
        }
        const float blend = weights[slot] / weightSum;
        outRadiance += engine::lighting::evaluateSh2RadianceVec3(&radianceCache.sh2[slot][0].x, basis) * blend;
        valid += radianceCache.validity[slot] * blend;
    }
    return valid > 0.0f;
}

} // namespace reflection_field
} // namespace engine
