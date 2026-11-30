// Directional-sun shadow mapping for the headless backend.
//
// The rasterizer's sun term is otherwise unoccluded: any surface facing the
// light receives the full radiance, so nothing grounds the objects it draws.
// This pass rasterizes the frame's opaque, lit draws into an orthographic
// depth map aligned with the sun (the software twin of a shadow-map depth
// pass) and shades the sun term through a small percentage-closer filter, so
// casters drop real shadows with a penumbra the filter width controls.
//
// The map is built at endFrame from the draws submitted that frame and
// consumed by the next frame's shading: the caster set only exists once
// every draw has been seen, and rebuilding after the last draw keeps the
// build off the shaded pixels' critical path. A hash over the sun direction
// and every caster's (mesh, transform) pair skips the rebuild while the
// scene is static, so a converged view pays nothing - the same amortization
// the transform cache and the module's static-frame skip use.
//
// Casters are the draws the backend actually rasterized as opaque lit
// geometry: unlit surfaces (sky domes, emissive panels - the decorative
// geometry the lighting environment already accounts for) and transparent
// surfaces (their transmitted share is the reflection field's chain, not a
// hard occluder) do not block the sun, matching the shadow-ray semantics
// the radiance_cache module applies to its own trace.
#pragma once

#include "finite_math.hpp"
#include "shading_constants.hpp"

#include <engine/renderer/capabilities.hpp>

#include <glm/geometric.hpp>
#include <glm/glm.hpp>
#include <glm/gtc/type_ptr.hpp>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <vector>

namespace engine
{
namespace renderer
{
namespace sunshadows
{

// One opaque draw captured for the shadow pass: the mesh handle plus the
// column-major model matrix of the submission (the mesh geometry itself is
// looked up at build time, so a handle destroyed between draw and build
// simply drops out of the caster set).
struct SunShadowCaster
{
    std::uint32_t mesh     = 0;
    float         transform[16] = {1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f,
                0.0f, 0.0f, 1.0f};
    // Alpha-cutout casting: the draw's cutoff and base-color texture handle
    // (invalidTexture for solid geometry). Resolved against the texture
    // table at geometry-build time, exactly like the mesh handle.
    float         alphaCutoff = 0.0f;
    std::uint32_t alphaTexture = 0;
    // Attenuating casters (see SunShadowGeometry::transmittance): the
    // fraction of the sun a transparent sheet lets through; 0 keeps the
    // historical fully-opaque caster.
    float         transmittance = 0.0f;
};

// Geometry + placement one caster resolves to at build time. The caller
// borrows the mesh's planar position array and index list and supplies the
// draw's world-space bounds box (the mesh's local bounds box transformed by
// the model matrix - exact for any rotation/scale combination, unlike a
// radius scaled by a basis norm).
struct SunShadowGeometry
{
    const float         *positions        = nullptr; // tightly packed xyz triplets
    std::size_t          positionCount    = 0;
    const std::uint32_t *indices          = nullptr;
    std::size_t          indexCount       = 0;
    const float         *transformColumnMajor = nullptr;
    glm::vec3            worldBoundsMin{0.0f};
    glm::vec3            worldBoundsMax{0.0f};
    // Alpha-cutout casting (alpha-tested vegetation cards): when alphaCutoff
    // is positive, uvs (tightly packed uv pairs, positionCount * 2) and the
    // RGBA8 alphaTexels describe the card's cutout mask, and a texel whose
    // nearest-sample alpha falls below the cutoff does not enter the depth
    // map - the card casts its SPRITE silhouette instead of the full quad
    // (a solid quad shadow is a rotating slab under every billboard stand,
    // and a rotating shadow is the one thing a light cannot produce). The
    // address mode and the pow2 wrap masks travel with the borrowed texels
    // (the HeadlessTexture sampler's own twin) so the cutout wrap matches
    // the color path for every texture size, not just powers of two.
    const float         *uvs              = nullptr;
    const std::uint8_t *alphaTexels       = nullptr;
    std::uint32_t        alphaWidth       = 0;
    std::uint32_t        alphaHeight      = 0;
    TextureAddress      alphaAddress     = TextureAddress::Repeat;
    std::uint32_t        alphaWrapMaskX  = 0;
    std::uint32_t        alphaWrapMaskY  = 0;
    float                alphaCutoff      = 0.0f;
    // Attenuating casting: a value in (0, 1] makes this caster a transparent
    // sheet that passes that fraction of the sun through instead of
    // blocking it - the mean transmission of water or gauze whose focused
    // remainder the caustics module of the radiance_cache carries (the tap
    // under such a caster reads the fraction as its visibility; the
    // sky-visibility map never takes attenuating casters, so skylight stays
    // unfiltered). 0 keeps the fully opaque caster. The build only
    // maintains the map's attenuation channel when some caster carries a
    // positive transmittance (maps without one stay bit-identical to the
    // historical depth-only pipeline).
    float                transmittance    = 0.0f;
};

// The built shadow map: an orthographic depth buffer looking from the scene
// toward the sun, stored as unit-space depth (0 = nearest the light,
// 1 = the far plane or empty). The projection is carried as a basis + extents
// instead of a matrix so the per-sample project is three dot products, and
// texel/bias scales are precomputed in world units for the normal-offset
// bias the sampler applies.
struct SunShadowMap
{
    std::uint32_t     resolution = 0;
    std::vector<float> depth;      // row-major, resolution * resolution, 1 = empty
    // Parallel attenuation channel (see SunShadowGeometry::transmittance):
    // the depth winner's sun transmittance - 1 for an empty cell, the
    // sheet's fraction for an attenuating winner, 0 for an opaque winner.
    // Allocated ONLY when the build carries at least one attenuating caster
    // (hasAttenuation), so caster sets without one keep the historical
    // depth-only memory and bit-identical taps.
    std::vector<float> attenuation;
    bool              hasAttenuation = false;
    glm::vec3         sunDirection{0.0f, 1.0f, 0.0f};

    // Light-space frame: origin at the fit box's light-space center, forward
    // pointing toward the sun (depth increases along forward).
    glm::vec3 origin{0.0f};
    glm::vec3 right{1.0f, 0.0f, 0.0f};
    glm::vec3 up{0.0f, 1.0f, 0.0f};
    glm::vec3 forward{0.0f, 0.0f, 1.0f};
    float     halfWidth      = 1.0f; // light-space u half extent
    float     halfHeight     = 1.0f; // light-space v half extent
    float     minDepth       = 0.0f; // forward-projected near extent
    float     depthExtent    = 1.0f; // far - near along forward
    float     texelWorldSize = 1.0f; // world units per map texel (larger axis)
    bool      valid          = false;
};

// Rasterizes the casters into the map. The orthographic u/v fit follows
// the RECEIVER box (the camera frustum's world bounds, what the screen can
// actually see) padded by a fifth on every side, so the texel density tracks
// the visible extent rather than the scene's - a huge floor under a tight
// view keeps centimeter texels instead of decimeter ones. The depth range
// stays the casters' full span along the light axis (depth resolution does
// not trade against texel density, and tall casters above the view must
// still land in the range). receiverMin/receiverMax may be null, which fits
// to the casters' own bounds instead. Empty caster lists or a degenerate sun
// direction leave the map invalid.
inline bool sunShadowFitMap(SunShadowMap &map, const std::vector<SunShadowGeometry> &casters,
    std::uint32_t resolution, const glm::vec3 &sunDirection, const glm::vec3 *receiverMin = nullptr,
    const glm::vec3 *receiverMax = nullptr)
{
    map.valid = false;
    const bool degenerateSun = sunDirection.x == 0.0f && sunDirection.y == 0.0f && sunDirection.z == 0.0f;
    if (casters.empty() || resolution < 8u || degenerateSun)
    {
        return false;
    }
    const glm::vec3 sunWard = glm::normalize(sunDirection);
    // Depth runs along the light's travel direction (from the sun into the
    // scene): the surface nearest the light carries the SMALLEST depth, the
    // depth buffer's min-store keeps it, and a receiver is lit exactly when
    // nothing nearer the light than itself covers the texel.
    const glm::vec3 forward = -sunWard;
    // Stable right/up basis: project the world up onto the light plane,
    // falling back to the world x axis for a vertical sun.
    glm::vec3 worldUp(0.0f, 1.0f, 0.0f);
    if (std::abs(glm::dot(worldUp, forward)) > 0.999f)
    {
        worldUp = glm::vec3(1.0f, 0.0f, 0.0f);
    }
    const glm::vec3 right = glm::normalize(glm::cross(worldUp, forward));
    const glm::vec3 up    = glm::cross(forward, right);

    // Casters' union in LIGHT space: each caster contributes its world bounds
    // box's eight corners projected onto (right, up, forward), so tilted suns
    // measure the extents along the light axes (the depth range and the
    // fallback u/v fit).
    glm::vec3 minimum( std::numeric_limits<float>::max());
    glm::vec3 maximum(std::numeric_limits<float>::lowest());
    for (const SunShadowGeometry &caster : casters)
    {
        for (std::int32_t dz = 0; dz < 2; ++dz)
        {
            for (std::int32_t dy = 0; dy < 2; ++dy)
            {
                for (std::int32_t dx = 0; dx < 2; ++dx)
                {
                    const glm::vec3 corner(dx ? caster.worldBoundsMax.x : caster.worldBoundsMin.x,
                        dy ? caster.worldBoundsMax.y : caster.worldBoundsMin.y,
                        dz ? caster.worldBoundsMax.z : caster.worldBoundsMin.z);
                    const glm::vec3 lightCorner(
                        glm::dot(corner, right), glm::dot(corner, up), glm::dot(corner, forward));
                    minimum = glm::min(minimum, lightCorner);
                    maximum = glm::max(maximum, lightCorner);
                }
            }
        }
    }
    if (!(maximum.x > minimum.x) || !(maximum.y > minimum.y) || !(maximum.z > minimum.z))
    {
        return false; // degenerate fit (single-point scene)
    }

    // Light-space extents: u/v from the receiver box when provided (padded
    // a fifth so shadows entering from just outside the view still
    // rasterize), depth always the casters' full span. The light-space
    // coordinates are taken against the world origin, so the map's origin is
    // the world point whose coordinates equal the chosen centers.
    float uCenter = (minimum.x + maximum.x) * 0.5f;
    float vCenter = (minimum.y + maximum.y) * 0.5f;
    float halfU   = (maximum.x - minimum.x) * 0.5f;
    float halfV   = (maximum.y - minimum.y) * 0.5f;
    if (receiverMin != nullptr && receiverMax != nullptr && receiverMax->x > receiverMin->x
        && receiverMax->y > receiverMin->y && isFinite(receiverMin->x) && isFinite(receiverMax->x))
    {
        glm::vec3 receiverLight[8];
        std::size_t corner = 0;
        for (std::int32_t dz = 0; dz < 2; ++dz)
        {
            for (std::int32_t dy = 0; dy < 2; ++dy)
            {
                for (std::int32_t dx = 0; dx < 2; ++dx)
                {
                    const glm::vec3 worldCorner(dx ? receiverMax->x : receiverMin->x,
                        dy ? receiverMax->y : receiverMin->y,
                        dz ? receiverMax->z : receiverMin->z);
                    receiverLight[corner++] = glm::vec3(glm::dot(worldCorner, right), glm::dot(worldCorner, up),
                        glm::dot(worldCorner, forward));
                }
            }
        }
        float uMin = receiverLight[0].x, uMax = receiverLight[0].x;
        float vMin = receiverLight[0].y, vMax = receiverLight[0].y;
        for (const glm::vec3 &c : receiverLight)
        {
            uMin = std::min(uMin, c.x);
            uMax = std::max(uMax, c.x);
            vMin = std::min(vMin, c.y);
            vMax = std::max(vMax, c.y);
        }
        // Intersect the view's range with the casters' own span: a far
        // plane reaching past the scene must not dilute the texel density
        // (the receivers shadowing anything are the casters themselves),
        // and a tight view keeps its fine texels. An empty intersection
        // (the view looking entirely away from the casters) keeps the
        // casters' range, which the raster then mostly clips away anyway.
        uMin = std::max(uMin, minimum.x);
        uMax = std::min(uMax, maximum.x);
        vMin = std::max(vMin, minimum.y);
        vMax = std::min(vMax, maximum.y);
        if (uMax <= uMin)
        {
            uMin = minimum.x;
            uMax = maximum.x;
        }
        if (vMax <= vMin)
        {
            vMin = minimum.y;
            vMax = maximum.y;
        }
        constexpr float kReceiverPadding = 1.2f;
        uCenter = (uMin + uMax) * 0.5f;
        vCenter = (vMin + vMax) * 0.5f;
        halfU   = (uMax - uMin) * 0.5f * kReceiverPadding + 0.25f;
        halfV   = (vMax - vMin) * 0.5f * kReceiverPadding + 0.25f;
    }
    const float dCenter   = (minimum.z + maximum.z) * 0.5f;
    const float minDepth  = (minimum.z - maximum.z) * 0.5f;
    const float depthSpan = std::max(maximum.z - minimum.z, 1.0e-3f);

    // The fit's invariant: every published parameter finite. Caster bounds
    // carrying Inf (or a receiver box whose padded extents overflow) would
    // leave the projection basis degenerate - halfWidth infinite collapses
    // every u to 0.5, a NaN center sends the projections through 0 * Inf.
    // Rejecting keeps the map invalid and both samplers reading fully lit;
    // the rasterizer's own projection guard below stays the second line of
    // defense. Bit-level test, like the rasterizer guards: this header
    // compiles inside a -ffast-math unit where std::isfinite is constant
    // true.
    if (!isFinite(uCenter) || !isFinite(vCenter) || !isFinite(dCenter) || !isFinite(halfU) || !isFinite(halfV)
        || !isFinite(minDepth) || !isFinite(depthSpan))
    {
        return false;
    }

    map.resolution    = resolution;
    map.sunDirection  = sunWard;
    map.origin        = right * uCenter + up * vCenter + forward * dCenter;
    map.right         = right;
    map.up            = up;
    map.forward       = forward;
    map.halfWidth     = halfU;
    map.halfHeight    = halfV;
    map.minDepth      = minDepth;
    map.depthExtent   = depthSpan;
    map.texelWorldSize
        = std::max(map.halfWidth, map.halfHeight) * 2.0f / static_cast<float>(resolution);

    map.depth.assign(static_cast<std::size_t>(resolution) * resolution, 1.0f);

    // The attenuation channel exists only when the build carries an
    // attenuating caster (a transparent sheet delegating its sun
    // transport): caster sets without one keep the historical depth-only
    // layout and the taps never read a channel that is not there.
    map.hasAttenuation = false;
    for (const SunShadowGeometry &caster : casters)
    {
        if (caster.transmittance > 0.0f)
        {
            map.hasAttenuation = true;
            break;
        }
    }
    if (map.hasAttenuation)
    {
        map.attenuation.assign(static_cast<std::size_t>(resolution) * resolution, 1.0f);
    }
    else
    {
        map.attenuation.clear();
    }

    return true;
}

// Rasterizes `casters[begin, end)` into a fitted map (the edge-walk
// min-store keeps the surface nearest the light). AtomicStore selects the
// per-cell write: the plain store for the serial build, an atomic
// compare-exchange for concurrent workers over overlapping caster ranges -
// the map is exactly the serial build's either way (the min is
// order-independent).
template <bool AtomicStore>
inline void sunShadowRasterCasters(SunShadowMap &map, const std::vector<SunShadowGeometry> &casters,
    std::size_t begin, std::size_t end, std::uint64_t *packedCells = nullptr)
{
    const std::uint32_t resolution = map.resolution;
    const float invHalfWidth  = 1.0f / map.halfWidth;
    const float invHalfHeight = 1.0f / map.halfHeight;
    const float invDepth      = 1.0f / map.depthExtent;
    const float mapSize       = static_cast<float>(resolution);

    // Project one world position into the map's unit cube (u, v in [0, 1],
    // depth 0 = nearest the light).
    const auto project = [&](const glm::vec3 &position)
    {
        const glm::vec3 delta = position - map.origin;
        return glm::vec3((glm::dot(delta, map.right) * invHalfWidth + 1.0f) * 0.5f,
            (glm::dot(delta, map.up) * invHalfHeight + 1.0f) * 0.5f,
            (glm::dot(delta, map.forward) - map.minDepth) * invDepth);
    };

    for (std::size_t casterIndex = begin; casterIndex < end; ++casterIndex)
    {
        const SunShadowGeometry &caster = casters[casterIndex];
        if (caster.positions == nullptr || caster.indices == nullptr || caster.transformColumnMajor == nullptr)
        {
            continue;
        }
        const glm::mat4 model = glm::make_mat4(caster.transformColumnMajor);
        // The caster's attenuation follows the depth winner: an attenuating
        // sheet that wins a cell leaves its transmittance there, an opaque
        // winner resets the cell to fully blocked. The channel exists only
        // under hasAttenuation (see sunShadowFitMap); concurrent builders
        // update it through the packed cell (below), never a plain store.
        const bool usePackedCells = packedCells != nullptr;
        float     *attenuationRow = map.hasAttenuation && !usePackedCells ? map.attenuation.data() : nullptr;
        const float casterTransmittance = caster.transmittance;
        const auto storeCell = [&](std::size_t cellIndex, float depth)
        {
            // The conservative raster epsilon admits samples a hair outside
            // the triangle, where the extrapolated depth overshoots the
            // corners' [0, 1] span in both directions. Clamping keeps the
            // packed path's bit-pattern ordering exact - a negative depth's
            // sign bit would order it above every stored value (including
            // the empty cell's 1.0), so parallel and serial builds would
            // disagree at silhouette texels - and costs the serial path
            // nothing (both paths then compare the same values).
            depth = glm::clamp(depth, 0.0f, 1.0f);
            if (usePackedCells)
            {
                // Concurrent workers with an attenuation channel: the depth
                // and the winner's transmittance form one pair, so they are
                // committed as one 64-bit compare-exchange (high half = the
                // depth's bits, low half = the attenuation's bits). Depths
                // are finite non-negative, where IEEE-754 bit patterns order
                // exactly like their values, so the unsigned half-word
                // compare is the float compare. A separate plain
                // transmittance store could interleave with another
                // worker's winning depth update and leave a mixed pair
                // behind (and would be a data race in itself).
                static_assert(sizeof(float) == sizeof(std::uint32_t), "IEEE-754 binary32 float expected");
                std::uint32_t depthBits         = 0;
                std::uint32_t attenuationBits   = 0;
                std::memcpy(&depthBits, &depth, sizeof(depthBits));
                std::memcpy(&attenuationBits, &casterTransmittance, sizeof(attenuationBits));
                const std::uint64_t desired = (static_cast<std::uint64_t>(depthBits) << 32u) | attenuationBits;
                std::atomic_ref<std::uint64_t> cell(packedCells[cellIndex]);
                std::uint64_t                  expected = cell.load(std::memory_order_relaxed);
                while (depthBits < static_cast<std::uint32_t>(expected >> 32u))
                {
                    if (cell.compare_exchange_weak(expected, desired, std::memory_order_relaxed, std::memory_order_relaxed))
                    {
                        break;
                    }
                }
                return;
            }
            float &cell = map.depth[cellIndex];
            if constexpr (AtomicStore)
            {
                // Concurrent workers may hold this cell in their own CAS
                // loop: read through the atomic_ref so the test and the
                // compare-exchange observe one consistent object (a plain
                // read would be a data race against their stores). The
                // re-load inside the CAS loop stays the authority; this gate
                // only skips provably-occluded texels.
                std::atomic_ref<float> atomicCell(cell);
                if (depth < atomicCell.load(std::memory_order_relaxed))
                {
                    float expected = atomicCell.load(std::memory_order_relaxed);
                    while (depth < expected)
                    {
                        if (atomicCell.compare_exchange_weak(
                                expected, depth, std::memory_order_relaxed, std::memory_order_relaxed))
                        {
                            if (attenuationRow != nullptr)
                            {
                                // Depth-only concurrent path (no packed
                                // scratch supplied): the attenuation stays at
                                // its initial fully-open value; callers that
                                // carry attenuating casters always provide
                                // the scratch instead.
                                attenuationRow[cellIndex] = casterTransmittance;
                            }
                            break;
                        }
                    }
                }
            }
            else
            {
                if (depth < cell)
                {
                    cell = depth;
                    if (attenuationRow != nullptr)
                    {
                        attenuationRow[cellIndex] = casterTransmittance;
                    }
                }
            }
        };

        const std::size_t triangleCount = caster.indexCount / 3;
        // Cutout state hoisted per caster: three uv pairs per triangle are
        // interpolated with the same barycentric weights the depth uses.
        const bool  cutout = caster.alphaCutoff > 0.0f && caster.alphaTexels != nullptr && caster.uvs != nullptr;
        const float cutoff = caster.alphaCutoff;
        const std::uint32_t alphaW = caster.alphaWidth;
        const std::uint32_t alphaH = caster.alphaHeight;
        for (std::size_t triangle = 0; triangle < triangleCount; ++triangle)
        {
            glm::vec3 world[3];
            glm::vec3 unit[3];
            bool      inside = true;
            for (std::uint32_t corner = 0; corner < 3; ++corner)
            {
                const std::uint32_t vertexIndex = caster.indices[triangle * 3 + corner];
                if (vertexIndex >= caster.positionCount)
                {
                    inside = false;
                    break;
                }
                const glm::vec4 local(caster.positions[vertexIndex * 3], caster.positions[vertexIndex * 3 + 1],
                    caster.positions[vertexIndex * 3 + 2], 1.0f);
                world[corner] = glm::vec3(model * local);
                unit[corner]  = project(world[corner]);
                // Finiteness first, and through the exponent bits: this
                // header compiles inside a -ffast-math unit where
                // std::isfinite folds to constant true, and a NaN coordinate
                // (a NaN/Inf model-matrix entry or a non-finite vertex) fails
                // every comparison below, survives the range clamps
                // (std::max/std::min return the NaN argument) and converts to
                // INT_MIN in the int32 casts of the scan window - a wild
                // depthRow index and a read far outside the map. Rejecting
                // non-finite projections outright keeps the scan indices
                // inside [0, resolution-1] by construction.
                if (!isFinite(unit[corner].x) || !isFinite(unit[corner].y)
                    || !isFinite(unit[corner].z) || unit[corner].x < -0.05f || unit[corner].x > 1.05f
                    || unit[corner].y < -0.05f || unit[corner].y > 1.05f || unit[corner].z < 0.0f
                    || unit[corner].z > 1.0f)
                {
                    // The fit box contains every caster's bounds, so this only
                    // rejects guard-band padding artifacts (and degenerate
                    // projections); both sides of the clip keep the
                    // conservative min-depth rasterization safe.
                    inside = false;
                    break;
                }
            }
            if (!inside)
            {
                continue;
            }

            // Per-triangle cutout uvs (the same vertices the depth walk
            // uses; degenerate index guard mirrors the position read).
            glm::vec2 triUv[3] = {glm::vec2(0.0f), glm::vec2(0.0f), glm::vec2(0.0f)};
            if (cutout)
            {
                for (std::uint32_t corner = 0; corner < 3; ++corner)
                {
                    const std::uint32_t vertexIndex = caster.indices[triangle * 3 + corner];
                    if (vertexIndex >= caster.positionCount)
                    {
                        triUv[0] = glm::vec2(-1.0f); // sentinel: drop the triangle
                        break;
                    }
                    triUv[corner] = glm::vec2(caster.uvs[vertexIndex * 2], caster.uvs[vertexIndex * 2 + 1]);
                }
                if (triUv[0].x < -0.5f)
                {
                    continue;
                }
            }

            // Edge-function scan over the triangle's map-space bounding box;
            // barycentric depth interpolation with a min-store (closest to
            // the light wins, the depth-buffer rule).
            const float area = (unit[1].x - unit[0].x) * (unit[2].y - unit[0].y)
                - (unit[2].x - unit[0].x) * (unit[1].y - unit[0].y);
            // A NaN area fails the magnitude test (every NaN comparison is
            // false) and would poison the scan window below; see the guard
            // band note above (bit-level test for the same -ffast-math
            // reason).
            if (!isFinite(area) || std::abs(area) < 1.0e-12f)
            {
                continue;
            }
            const float invArea = 1.0f / area;
            const float xMin = std::max((std::min(unit[0].x, std::min(unit[1].x, unit[2].x))) * mapSize, 0.0f);
            const float xMax = std::min((std::max(unit[0].x, std::max(unit[1].x, unit[2].x))) * mapSize,
                mapSize - 1.0f);
            const float yMin = std::max((std::min(unit[0].y, std::min(unit[1].y, unit[2].y))) * mapSize, 0.0f);
            const float yMax = std::min((std::max(unit[0].y, std::max(unit[1].y, unit[2].y))) * mapSize,
                mapSize - 1.0f);
            if (xMax < xMin || yMax < yMin)
            {
                continue;
            }

            // Incremental edge functions stepping one texel in x/y.
            const float edgeA = (unit[1].y - unit[2].y) * invArea;
            const float edgeB = (unit[2].x - unit[1].x) * invArea;
            const float edgeC = (unit[2].y - unit[0].y) * invArea;
            const float edgeD = (unit[0].x - unit[2].x) * invArea;
            const float edgeE = (unit[0].y - unit[1].y) * invArea;
            const float edgeF = (unit[1].x - unit[0].x) * invArea;

            const std::int32_t columnBegin = static_cast<std::int32_t>(std::floor(xMin));
            const std::int32_t columnEnd   = static_cast<std::int32_t>(std::floor(xMax));
            const std::int32_t rowBegin    = static_cast<std::int32_t>(std::floor(yMin));
            const std::int32_t rowEnd      = static_cast<std::int32_t>(std::floor(yMax));

            for (std::int32_t row = rowBegin; row <= rowEnd; ++row)
            {
                const float sampleY = (static_cast<float>(row) + 0.5f) / mapSize;
                for (std::int32_t column = columnBegin; column <= columnEnd; ++column)
                {
                    const float sampleX = (static_cast<float>(column) + 0.5f) / mapSize;
                    // Barycentric weights in map space; a sample on the
                    // triangle's plane only when all three are within the
                    // conservative epsilon the raster edge walk uses.
                    const float w0 = edgeA * (sampleX - unit[1].x) + edgeB * (sampleY - unit[1].y);
                    const float w1 = edgeC * (sampleX - unit[2].x) + edgeD * (sampleY - unit[2].y);
                    const float w2 = edgeE * (sampleX - unit[0].x) + edgeF * (sampleY - unit[0].y);
                    if (w0 < -0.001f || w1 < -0.001f || w2 < -0.001f)
                    {
                        continue;
                    }
                    // Alpha cutout: the interpolated uv's nearest texel below
                    // the cutoff is a hole in the sprite - no depth store.
                    // Nearest (not bilinear) matches the color path's cutout
                    // semantics: a hard mask, stable under map resolution.
                    // The texel wrap follows the texture's own addressing
                    // (the HeadlessTexture::wrappedCoordinate twin: the pow2
                    // mask when the extent is a power of two, the modulo
                    // wrap otherwise - `& extent-1` alone is only the pow2
                    // case, and a non-pow2 cutout mask read the wrong texels
                    // past the extent).
                    if (cutout)
                    {
                        glm::vec2 uv = triUv[0] * w0 + triUv[1] * w1 + triUv[2] * w2;
                        // The texture's own addressing contract
                        // (HeadlessTexture::sample, whose twin this path
                        // claims): wrap/clamp in the FLOAT domain before the
                        // texel scale, so the int32 casts below land in range
                        // for every finite uv - a huge-but-finite tiling uv
                        // would overflow the raw scale, and a non-finite one
                        // (a degenerate interpolation) converts through int32
                        // undefined. A non-finite uv shades no texel, like
                        // the projection guards above.
                        if (!isFinite(uv.x) || !isFinite(uv.y))
                        {
                            continue;
                        }
                        if (caster.alphaAddress == TextureAddress::Repeat)
                        {
                            uv.x -= std::floor(uv.x);
                            uv.y -= std::floor(uv.y);
                        }
                        else
                        {
                            uv.x = std::clamp(uv.x, 0.0f, 1.0f);
                            uv.y = std::clamp(uv.y, 0.0f, 1.0f);
                        }
                        // Nearest (not bilinear) matches the color path's
                        // cutout semantics: a hard mask, stable under map
                        // resolution. The wrap below stays as the pow2/extent
                        // belt the wrappedCoordinate twin documents (the
                        // float-domain wrap already lands the coordinate in
                        // [0, extent)).
                        const auto wrapAxis = [address = caster.alphaAddress](std::int32_t coordinate,
                                                                    std::uint32_t extent,
                                                                    std::uint32_t pow2Mask) -> std::uint32_t
                        {
                            const std::int32_t limit = static_cast<std::int32_t>(extent);
                            if (address == TextureAddress::Repeat)
                            {
                                if (pow2Mask != 0u)
                                {
                                    return static_cast<std::uint32_t>(coordinate) & pow2Mask;
                                }
                                const std::int32_t wrapped = coordinate % limit;
                                return static_cast<std::uint32_t>(wrapped < 0 ? wrapped + limit : wrapped);
                            }
                            return static_cast<std::uint32_t>(std::clamp(coordinate, 0, limit - 1));
                        };
                        const std::int32_t texelX = static_cast<std::int32_t>(uv.x * static_cast<float>(alphaW));
                        const std::int32_t texelY = static_cast<std::int32_t>(uv.y * static_cast<float>(alphaH));
                        const std::uint32_t wrappedX = wrapAxis(texelX, alphaW, caster.alphaWrapMaskX);
                        const std::uint32_t wrappedY = wrapAxis(texelY, alphaH, caster.alphaWrapMaskY);
                        const std::uint8_t alpha
                            = caster.alphaTexels[(static_cast<std::size_t>(wrappedY) * alphaW + wrappedX) * 4u + 3u];
                        if (static_cast<float>(alpha) * (1.0f / 255.0f) < cutoff)
                        {
                            continue;
                        }
                    }
                    const float depth = w0 * unit[0].z + w1 * unit[1].z + w2 * unit[2].z;
                    storeCell(static_cast<std::size_t>(row) * resolution
                              + static_cast<std::uint32_t>(column),
                        depth);
                }
            }
        }
    }
}

// The whole serial build: fit the map, raster every caster once, publish.
inline void buildSunShadowMap(SunShadowMap &map, const std::vector<SunShadowGeometry> &casters,
    std::uint32_t resolution, const glm::vec3 &sunDirection, const glm::vec3 *receiverMin = nullptr,
    const glm::vec3 *receiverMax = nullptr)
{
    if (!sunShadowFitMap(map, casters, resolution, sunDirection, receiverMin, receiverMax))
    {
        return;
    }
    sunShadowRasterCasters<false>(map, casters, 0, casters.size());
    map.valid = true;
}

// Sun visibility of one shaded point, percentage-closer filtered over a
// filter-radius box of taps. The sample position is offset along the
// geometric normal before projection (the standard normal-offset bias: it
// moves the depth comparison off the caster's own surface, which at grazing
// sun angles is the acne source), and the depth comparison carries a
// slope-scaled bias in unit depth. Points outside the map's fit (the camera
// looking past the caster union) and an invalid map read as fully lit.
//
// Slope-scaled depth bias shared by the two visibility filters below: the
// constant term lifts flat receivers off the caster plane, the slope term
// widens the lift toward grazing light so the map's quantization cannot
// show through as acne. The pair deliberately stays small - the sun-facing
// half of the stack (the normal offset below) already moved the comparison
// off the caster's plane, and every meter of depth the bias erases here is
// a meter the contact shadow loses at the base of small props (a low sun's
// shadows are the grounding the eye reads first).
inline float shadowSlopeBias(const SunShadowMap &map, float nDotL)
{
    const float slope = std::sqrt(std::max(0.0f, 1.0f - nDotL * nDotL));
    return (1.0f + 2.0f * slope) * map.texelWorldSize / map.depthExtent;
}

inline float sunShadowVisibility(const SunShadowMap &map, const glm::vec3 &worldPosition,
    const glm::vec3 &normal, float filterRadiusTexels)
{
    if (!map.valid || map.resolution < 8u)
    {
        return 1.0f;
    }
    const float nDotL = glm::dot(normal, map.sunDirection);
    if (nDotL <= 0.0f)
    {
        return 1.0f; // facing away from the sun: the shading weight is already zero
    }
    // Normal-offset bias, capped at 2.5 texels of world displacement: the
    // unbounded 1.5/max(nDotL, 0.35) form moves the lookup 4+ texels
    // sideways at a grazing sun (a 10-degree elevation reads 0.7 m on a
    // 0.16 m texel map), detaching every contact shadow from its caster
    // (peter-panning - the "floating objects" read); the cap keeps the
    // offset where it belongs - one to two texels off the caster's own
    // plane - and the slope-scaled depth bias below covers the residual
    // acne the shorter offset lets through.
    const float offsetScale = std::min(1.5f / std::max(nDotL, 0.35f), 2.5f) * map.texelWorldSize;
    const glm::vec3 offsetPosition = worldPosition + normal * offsetScale;

    const glm::vec3 delta   = offsetPosition - map.origin;
    const float     u       = (glm::dot(delta, map.right) / map.halfWidth + 1.0f) * 0.5f;
    const float     v       = (glm::dot(delta, map.up) / map.halfHeight + 1.0f) * 0.5f;
    const float     depth   = (glm::dot(delta, map.forward) - map.minDepth) / map.depthExtent;
    if (u <= 0.0f || v <= 0.0f || u >= 1.0f || v >= 1.0f || depth <= 0.0f || depth >= 1.0f)
    {
        return 1.0f;
    }

    const float refDepth   = depth - shadowSlopeBias(map, nDotL);
    const float mapSize    = static_cast<float>(map.resolution);
    const float compareRamp = 1.5f * map.texelWorldSize / map.depthExtent;
    const float invRamp     = compareRamp > 1.0e-9f ? 1.0f / compareRamp : 0.0f;

    const auto tapLit = [&](float tapX, float tapY)
    {
        const std::int32_t column = static_cast<std::int32_t>(tapX);
        const std::int32_t row    = static_cast<std::int32_t>(tapY);
        if (column < 0 || row < 0 || column >= static_cast<std::int32_t>(map.resolution)
            || row >= static_cast<std::int32_t>(map.resolution))
        {
            return 1.0f;
        }
        const std::size_t cell = static_cast<std::size_t>(row) * map.resolution
            + static_cast<std::uint32_t>(column);
        const float stored = map.depth[cell];
        // Soft depth compare: instead of the hard lit/blocked step (whose
        // quantization the 4-tap average cannot hide), the comparison ramps
        // over roughly one texel's worth of depth, so penumbra edges shade
        // smoothly and the disk taps blend spatially.
        const float lit = glm::clamp((stored - refDepth) * invRamp + 0.5f, 0.0f, 1.0f);
        // An attenuating caster owning the cell passes its transmittance
        // through instead of blocking: the endpoints stay exact (blocked
        // opaque tap 0, empty tap 1) and a sheet's fraction rides the
        // depth ramp's soft edge.
        if (map.hasAttenuation)
        {
            const float attenuation = map.attenuation[cell];
            return attenuation + (1.0f - attenuation) * lit;
        }
        return lit;
    };
    // Raw stored depth at a tap (for the blocker search): taps outside the
    // map count as unoccluded sky (1.0 = empty).
    const auto tapDepth = [&](float tapX, float tapY)
    {
        const std::int32_t column = static_cast<std::int32_t>(tapX);
        const std::int32_t row    = static_cast<std::int32_t>(tapY);
        if (column < 0 || row < 0 || column >= static_cast<std::int32_t>(map.resolution)
            || row >= static_cast<std::int32_t>(map.resolution))
        {
            return 1.0f;
        }
        return map.depth[static_cast<std::size_t>(row) * map.resolution
            + static_cast<std::uint32_t>(column)];
    };

    const float sampleU = u * mapSize - 0.5f;
    const float sampleV = v * mapSize - 0.5f;
    if (filterRadiusTexels < 0.25f)
    {
        return tapLit(sampleU, sampleV);
    }

    // Rotated Poisson-disk percentage-closer filter with blocker search
    // (the software PCSS recipe). The sun is an extended source, so a
    // receiver's penumbra widens with its distance from the occluder: the
    // blocker pass averages the depth of the nearest occluders in the
    // filter's footprint (taps in shadow only), and the search radius grows
    // with that distance before the filter pass runs. The contact side of a
    // shadow stays crisp (the penumbra is a texel or two wide at the
    // caster's base) while far receivers grade across a wide, smooth band -
    // the look direct sun plus an area source photographs, and the one a
    // single fixed-width filter cannot hold at both ranges. The disk
    // rotation comes from a world-anchored interleaved-gradient gradient of
    // the receiver position: every point filters through a differently
    // oriented tap set, so the fixed pattern's concentric rings never line
    // up along a shadow edge (the "offset copies" read a repeated ring
    // layout gives), and because the hash is a pure function of the world
    // position the pattern is stable frame to frame - no temporal shimmer.
    // The tap geometry itself lives in shading_constants.hpp (the wide
    // kernel's lanes gather through the same disk).

    const float positionHash = std::fmod(
        std::sin(worldPosition.x * 12.9898f + worldPosition.y * 78.233f + worldPosition.z * 37.719f) * 43758.5453f,
        1.0f);
    const float hash01 = positionHash - std::floor(positionHash);
    const float angle  = hash01 * 6.2831853f;
    const float cosA   = std::cos(angle);
    const float sinA   = std::sin(angle);
    // Second world-anchored hash (different mixing constants): drives the
    // per-tap RADIUS jitter below. Rotation alone cannot decorrelate the
    // disk's radial power spectrum - every receiver filters through the
    // SAME twelve radii, so along a shadow edge the averaged taps leave a
    // faint ring-banded penumbra at the tap-ring pitch (the residual
    // vertical striping dark facades showed at the filter radius' spacing).
    // Scaling each tap's offset by an independent 0.72..1.28 factor turns
    // the fixed disk into a stochastic area sample: the banding becomes
    // sub-visible noise while twelve taps still average to a smooth kernel
    // (the jitter's variance rides the same 1/12 averaging the rotation
    // already pays). Deterministic in the world position: a converged
    // frame stays bit-stable, no temporal shimmer.
    const float radiusHash = std::fmod(
        std::sin(worldPosition.x * 93.989f + worldPosition.y * 67.345f + worldPosition.z * 11.135f) * 24634.6345f,
        1.0f);
    const float radiusHash01 = radiusHash - std::floor(radiusHash);

    // Blocker search at the full filter radius: the average occluder depth
    // nearest this receiver (stored depth < refDepth = nearer the light).
    float blockerSum  = 0.0f;
    float blockerHits = 0.0f;
    for (std::uint32_t tap = 0; tap < 4; ++tap)
    {
        const float bx = sampleU + cosA * shading::blockerDiskX[tap] * filterRadiusTexels
            - sinA * shading::blockerDiskY[tap] * filterRadiusTexels;
        const float by = sampleV + sinA * shading::blockerDiskX[tap] * filterRadiusTexels
            + cosA * shading::blockerDiskY[tap] * filterRadiusTexels;
        const float stored = tapDepth(bx, by);
        if (stored < refDepth)
        {
            blockerSum += stored;
            blockerHits += 1.0f;
        }
    }
    float radius = std::max(filterRadiusTexels, 0.0f);
    if (blockerHits > 0.0f)
    {
        // Penumbra width from the occluder distance: the (ref - blocker)
        // unit-space difference rescales into world meters through the
        // map's depth extent, and the disk grows linearly with that
        // distance (doubled at eight texels' worth of separation). Clamped
        // to three times the configured radius so a distant blocker cannot
        // wash the whole silhouette, and floored at one texel so contact
        // edges keep their antialiasing.
        const float blockerDepth  = blockerSum / blockerHits;
        const float occluderMeters = (refDepth - blockerDepth) * map.depthExtent;
        radius = glm::clamp(radius * (1.0f + occluderMeters / std::max(map.texelWorldSize * 8.0f, 1.0e-4f)),
            1.0f, radius * 3.0f);
    }

    float sum = 0.0f;
    const float tapPhase = radiusHash01;
    for (std::uint32_t tap = 0; tap < 12; ++tap)
    {
        const float px = cosA * shading::poissonDiskX[tap] - sinA * shading::poissonDiskY[tap];
        const float py = sinA * shading::poissonDiskX[tap] + cosA * shading::poissonDiskY[tap];
        // Per-tap radius jitter: an independent 0.72..1.28 scale per tap from
        // a cheap fract-hash chain (one multiply-add pair per tap - a sin
        // here would cost more than the depth gather it steers; the golden-
        // ratio stride decorrelates neighboring taps the way an irrational
        // rotation does).
        const float tapHash = tapPhase * 7.61f + static_cast<float>(tap) * shading::goldenRatio;
        const float tapJitter = 1.0f + 0.28f * (2.0f * (tapHash - std::floor(tapHash)) - 1.0f);
        sum += tapLit(sampleU + px * radius * tapJitter, sampleV + py * radius * tapJitter);
    }
    return sum * (1.0f / 12.0f);
}

// Sky-visibility twin of sunShadowVisibility: the SAME map machinery (the
// sky shadow map stores zenith-direction depths), but the filter is a
// deliberately cheaper six-tap rotated disk with NO blocker search and a
// fixed soft radius. The term it scales is the hemispheric ambient - a
// smooth, broad signal whose penumbra width nobody reads - so the
// percentage-closer variance six taps leave is invisible while the cost
// stays under half the sun path's (the sun's own contact shadows are what
// the eye scrutinizes; they keep the full twelve-tap blocker-aware filter).
inline float skyShadowVisibilityFiltered(const SunShadowMap &map, const glm::vec3 &worldPosition,
    const glm::vec3 &normal, float filterRadiusTexels)
{
    if (!map.valid || map.resolution < 8u)
    {
        return 1.0f;
    }
    const float nDotL = glm::dot(normal, map.sunDirection);
    if (nDotL <= 0.0f)
    {
        return 1.0f;
    }
    // The same 2.5-texel-capped normal offset the sun sampler applies (see
    // sunShadowVisibility): grazing suns keep the ambient's contact bands
    // attached to their casters the same way.
    const float offsetScale = std::min(1.5f / std::max(nDotL, 0.35f), 2.5f) * map.texelWorldSize;
    const glm::vec3 offsetPosition = worldPosition + normal * offsetScale;

    const glm::vec3 delta = offsetPosition - map.origin;
    const float     u     = (glm::dot(delta, map.right) / map.halfWidth + 1.0f) * 0.5f;
    const float     v     = (glm::dot(delta, map.up) / map.halfHeight + 1.0f) * 0.5f;
    const float     depth = (glm::dot(delta, map.forward) - map.minDepth) / map.depthExtent;
    if (u <= 0.0f || v <= 0.0f || u >= 1.0f || v >= 1.0f || depth <= 0.0f || depth >= 1.0f)
    {
        return 1.0f;
    }

    const float refDepth    = depth - shadowSlopeBias(map, nDotL);
    const float mapSize     = static_cast<float>(map.resolution);
    const float compareRamp = 1.5f * map.texelWorldSize / map.depthExtent;
    const float invRamp     = compareRamp > 1.0e-9f ? 1.0f / compareRamp : 0.0f;

    const auto tapLit = [&](float tapX, float tapY)
    {
        const std::int32_t column = static_cast<std::int32_t>(tapX);
        const std::int32_t row    = static_cast<std::int32_t>(tapY);
        if (column < 0 || row < 0 || column >= static_cast<std::int32_t>(map.resolution)
            || row >= static_cast<std::int32_t>(map.resolution))
        {
            return 1.0f;
        }
        const std::size_t cell = static_cast<std::size_t>(row) * map.resolution
            + static_cast<std::uint32_t>(column);
        const float stored = map.depth[cell];
        const float lit = glm::clamp((stored - refDepth) * invRamp + 0.5f, 0.0f, 1.0f);
        if (map.hasAttenuation)
        {
            const float attenuation = map.attenuation[cell];
            return attenuation + (1.0f - attenuation) * lit;
        }
        return lit;
    };

    const float sampleU = u * mapSize - 0.5f;
    const float sampleV = v * mapSize - 0.5f;
    if (filterRadiusTexels < 0.25f)
    {
        return tapLit(sampleU, sampleV);
    }

    // Six-tap rotated hexagonal disk (shading::hexDisk in
    // shading_constants.hpp) at one-and-a-half times the configured radius:
    // the ambient's own scale, not a penumbra estimate, so the wider fixed
    // footprint simply smooths harder than the sun path. The wide shading
    // kernel gathers through the same hexagon
    // (wideshading::skyShadowVisibilityFilteredWide).
    const float positionHash = std::fmod(
        std::sin(worldPosition.x * 12.9898f + worldPosition.y * 78.233f + worldPosition.z * 37.719f) * 43758.5453f,
        1.0f);
    const float hash01 = positionHash - std::floor(positionHash);
    const float angle  = hash01 * 6.2831853f;
    const float cosA   = std::cos(angle);
    const float sinA   = std::sin(angle);
    const float radius = filterRadiusTexels * 1.5f;

    float sum = 0.0f;
    for (std::uint32_t tap = 0; tap < 6; ++tap)
    {
        const float px = cosA * shading::hexDiskX[tap] - sinA * shading::hexDiskY[tap];
        const float py = sinA * shading::hexDiskX[tap] + cosA * shading::hexDiskY[tap];
        sum += tapLit(sampleU + px * radius, sampleV + py * radius);
    }
    return sum * (1.0f / 6.0f);
}

} // namespace sunshadows
} // namespace renderer
} // namespace engine
