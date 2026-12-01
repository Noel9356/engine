// Shared view raster of the CPU lighting modules (radiance_cache gather,
// reflection_field pipeline).
//
// Both modules rasterize the registered scene into a per-view GBuffer at
// their working resolution through the same three-phase pipeline: per-surface
// projected-triangle caches (world-space vertices follow the transform, clip
// positions the view, projected triangles both - the work is only redone when
// the surface's recorded raster serial no longer matches the pipeline's), row
// banding of the projected triangles, and parallel per-band coverage with
// perspective-correct weights. The per-pixel payload (depth test, attribute
// writes) stays module-local: the two targets carry different fields.
//
// The primitives (frustum outcode test, near-plane clip, screen projection,
// coverage weights) come from the shared GBuffer raster core
// (engine/renderer/gbuffer_raster.hpp).
//
// Every template takes the surface list explicitly (both registries embed
// one under their own layout) and works over the caller's state layout: the
// state carries `.viewProjection`, `.rasterSerial`, `.rasterFieldWidth`,
// `.rasterFieldHeight`, `.rasterViewValid`, `.rasterViewProjection`,
// `.rasterTriangles`, `.rasterConcat` and `.rasterBins`; a surface carries
// `.geometry`, `.transform`, `.worldMin`, `.worldMax`, `.rasterBuiltSerial`
// (0 = stale), `.rasterWorldDirty`, `.rasterWorldPositions` and
// `.rasterClipPositions` (the exclusion filter reads whatever it needs from
// the surface it is handed).

#pragma once

#include <engine/kernel/task_scheduler.hpp>
#include <engine/renderer/gbuffer_raster.hpp>
#include <engine/renderer/lighting_cpu_pipeline.hpp>
#include <engine/renderer/lighting_scene_core.hpp>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

#include <glm/glm.hpp>

namespace engine::lighting
{

// Camera distance that marks a background texel (the sky sits behind
// everything), with the range-safe test every consumer shares.
inline constexpr float viewRasterBackgroundDepth = std::numeric_limits<float>::max();

inline bool isViewRasterBackground(float depth)
{
    return depth >= viewRasterBackgroundDepth * 0.5f;
}

// Clip distance and band granularity come from the shared GBuffer raster core.
constexpr std::uint32_t viewRasterBandRows = engine::renderer::gbufferRasterBandRows;

// Vertices carried from local space through the near-plane clip to the screen
// projection (perspective-correct interpolation keeps world position and
// barycentric attributes).
struct ViewClipVertex
{
    glm::vec4 clip{0.0f};
    glm::vec3 world{0.0f};
    glm::vec3 bary{0.0f};
};

struct ViewScreenVertex
{
    glm::vec2 pixel{0.0f};
    float     inverseW = 0.0f;
    glm::vec3 world{0.0f};
    glm::vec3 bary{0.0f};
};

struct ViewScreenTriangle
{
    ViewScreenVertex vertex[3];
    std::uint32_t    surface  = 0;
    std::uint32_t    triangle = 0;
};

// Projects one surface's triangles to the view resolution, caching them per
// surface: the cache rebuilds when the surface's recorded raster serial no
// longer matches the pipeline's (a view / registry / resolution change bumps
// the pipeline serial; a transform update marks the surface's world positions
// dirty and retires its cache). Surfaces the filter rejects (excluded, or
// transmissive for the gather's opaque-surface field) project to nothing.
template <typename State, typename Surface, typename Filter>
void setupSurfaceViewTriangles(State &state, Surface &surface, std::uint32_t surfaceIndex, std::uint32_t width,
    std::uint32_t height, Filter &&filter, std::vector<ViewScreenTriangle> &out)
{
    if (surface.rasterBuiltSerial == state.rasterSerial)
    {
        return; // the projected triangles are still current
    }
    out.clear();
    surface.rasterBuiltSerial = state.rasterSerial;
    if (!filter(surface)
        || engine::renderer::gbufferSurfaceOutsideFrustum(state.viewProjection, surface))
    {
        return;
    }
    const SceneSurfaceGeometry &geometry   = surface.geometry;
    const std::size_t           vertexCount = geometry.positions.size();
    if (surface.rasterWorldPositions.size() != vertexCount)
    {
        surface.rasterWorldPositions.resize(vertexCount);
        surface.rasterWorldDirty = true;
    }
    if (surface.rasterWorldDirty)
    {
        for (std::size_t vertex = 0; vertex < vertexCount; ++vertex)
        {
            surface.rasterWorldPositions[vertex]
                = glm::vec3(surface.transform * glm::vec4(geometry.positions[vertex], 1.0f));
        }
        surface.rasterWorldDirty = false;
    }
    surface.rasterClipPositions.resize(vertexCount);
    for (std::size_t vertex = 0; vertex < vertexCount; ++vertex)
    {
        surface.rasterClipPositions[vertex] = state.viewProjection * glm::vec4(surface.rasterWorldPositions[vertex], 1.0f);
    }
    const std::uint32_t triangleCount = static_cast<std::uint32_t>(geometry.indices.size() / 3);
    for (std::uint32_t triangle = 0; triangle < triangleCount; ++triangle)
    {
        ViewClipVertex polygon[4];
        ViewClipVertex input[3];
        for (std::uint32_t corner = 0; corner < 3; ++corner)
        {
            const std::uint32_t index = geometry.indices[triangle * 3 + corner];
            input[corner].clip  = surface.rasterClipPositions[index];
            input[corner].world = surface.rasterWorldPositions[index];
            input[corner].bary  = glm::vec3(corner == 0 ? 1.0f : 0.0f, corner == 1 ? 1.0f : 0.0f, corner == 2 ? 1.0f : 0.0f);
        }
        // Sutherland-Hodgman against the shared near plane: triangles that
        // cross it are clipped instead of discarded.
        const std::uint32_t count = engine::renderer::gbufferClipTriangleNearPlane(input, polygon);
        if (count < 3)
        {
            continue;
        }
        ViewScreenVertex projected[4];
        for (std::uint32_t corner = 0; corner < count; ++corner)
        {
            engine::renderer::gbufferProjectVertex(polygon[corner], projected[corner], width, height);
        }
        for (std::uint32_t fan = 1; fan + 1 < count; ++fan)
        {
            ViewScreenTriangle screen;
            screen.vertex[0] = projected[0];
            screen.vertex[1] = projected[fan];
            screen.vertex[2] = projected[fan + 1];
            screen.surface   = surfaceIndex;
            screen.triangle  = triangle;
            out.push_back(screen);
        }
    }
}

// Coverage pass of one row band: tests each binned triangle's screen bounds
// against the band's rows and hands covered pixel centers with their
// perspective-correct weights to the writer. The writer runs the depth test
// against the module's own depth buffer.
template <typename State, typename Surface, typename WritePixel>
void rasterizeViewBand(State &state, const std::vector<Surface> &surfaces,
    const std::vector<ViewScreenTriangle> &triangles,
    const std::vector<std::uint32_t> &binned, std::uint32_t rowBegin, std::uint32_t rowEnd, WritePixel &&writePixel)
{
    for (const std::uint32_t triangleIndex : binned)
    {
        const ViewScreenTriangle &screen = triangles[triangleIndex];
        const glm::vec2 a = screen.vertex[0].pixel;
        const glm::vec2 b = screen.vertex[1].pixel;
        const glm::vec2 c = screen.vertex[2].pixel;
        const glm::vec2 boundsMin = glm::min(a, glm::min(b, c));
        const glm::vec2 boundsMax = glm::max(a, glm::max(b, c));
        const std::int32_t xBegin = std::max(static_cast<std::int32_t>(std::floor(boundsMin.x)), 0);
        const std::int32_t xEnd   = std::min(static_cast<std::int32_t>(std::ceil(boundsMax.x)) + 1,
            static_cast<std::int32_t>(state.rasterFieldWidth));
        const std::int32_t yBegin = std::max(static_cast<std::int32_t>(std::floor(boundsMin.y)),
            static_cast<std::int32_t>(rowBegin));
        const std::int32_t yEnd   = std::min(static_cast<std::int32_t>(std::ceil(boundsMax.y)) + 1,
            static_cast<std::int32_t>(rowEnd));
        if (xBegin >= xEnd || yBegin >= yEnd)
        {
            continue;
        }
        const glm::vec2 edge1 = b - a;
        const glm::vec2 edge2 = c - a;
        const float     denominator = edge1.x * edge2.y - edge2.x * edge1.y;
        if (std::fabs(denominator) < 1.0e-12f)
        {
            continue;
        }
        const SceneSurfaceGeometry &geometry = surfaces[screen.surface].geometry;
        const std::uint32_t      i0 = geometry.indices[screen.triangle * 3 + 0];
        const std::uint32_t      i1 = geometry.indices[screen.triangle * 3 + 1];
        const std::uint32_t      i2 = geometry.indices[screen.triangle * 3 + 2];
        for (std::int32_t y = yBegin; y < yEnd; ++y)
        {
            for (std::int32_t x = xBegin; x < xEnd; ++x)
            {
                // Coverage and perspective-correct weights from the shared
                // GBuffer raster core (identical in both modules).
                engine::renderer::GbufferSampleWeights weights;
                if (!engine::renderer::gbufferTriangleSample(screen,
                        1.0f / denominator,
                        glm::vec2(static_cast<float>(x) + 0.5f, static_cast<float>(y) + 0.5f),
                        weights))
                {
                    continue;
                }
                const std::size_t pixelIndex
                    = static_cast<std::size_t>(y) * state.rasterFieldWidth + static_cast<std::size_t>(x);
                writePixel(state, screen, weights, geometry, i0, i1, i2, pixelIndex);
            }
        }
    }
}

// Runs the whole three-phase raster for the current view at the given
// resolution: retires the projected-triangle caches whose inputs moved
// (resolution, view, registry), rebuilds them in parallel, bins the projected
// triangles into row bands, and rasterizes the bands in parallel. The filter
// decides per surface whether it takes part (the gather excludes transmissive
// surfaces, the reflection raster does not); the writer receives every
// covered pixel with its weights and attribute indices and applies the
// module's depth test and attribute writes.
template <typename State, typename Surface, typename Filter, typename WritePixel>
void rasterizeViewGBuffer(State &state, std::vector<Surface> &surfaces, TaskScheduler *scheduler,
    std::uint32_t width, std::uint32_t height, Filter &&filter, WritePixel &&writePixel)
{
    state.rasterFieldWidth  = width;
    state.rasterFieldHeight = height;

    // A resolution change retires every projected-triangle cache (the pixel
    // coordinates depend on it), a view change the ones whose clip positions
    // moved; a registry change does the same through the mutators.
    if (state.rasterTriangles.size() != surfaces.size())
    {
        state.rasterTriangles.resize(surfaces.size());
        ++state.rasterSerial;
    }
    if (!state.rasterViewValid || !(state.rasterViewProjection == state.viewProjection))
    {
        state.rasterViewProjection = state.viewProjection;
        state.rasterViewValid      = true;
        ++state.rasterSerial;
    }
    // Phase 1: per-surface triangle setup (parallel over surfaces, into the
    // persistent per-surface lists).
    parallelRange(scheduler, surfaces.size(), 1,
        [&](std::size_t begin, std::size_t end)
        {
            for (std::size_t surface = begin; surface < end; ++surface)
            {
                setupSurfaceViewTriangles(state, surfaces[surface], static_cast<std::uint32_t>(surface), width,
                    height, filter, state.rasterTriangles[surface]);
            }
        });
    state.rasterConcat.clear();
    for (const std::vector<ViewScreenTriangle> &list : state.rasterTriangles)
    {
        state.rasterConcat.insert(state.rasterConcat.end(), list.begin(), list.end());
    }
    const std::vector<ViewScreenTriangle> &triangles = state.rasterConcat;
    // Phase 2: bin triangles into row bands (kept in submission order).
    const std::uint32_t bandCount = (height + viewRasterBandRows - 1) / viewRasterBandRows;
    if (state.rasterBins.size() != bandCount)
    {
        state.rasterBins.assign(bandCount, std::vector<std::uint32_t>());
    }
    else
    {
        for (std::vector<std::uint32_t> &bin : state.rasterBins)
        {
            bin.clear();
        }
    }
    for (std::uint32_t index = 0; index < triangles.size(); ++index)
    {
        const ViewScreenTriangle &screen = triangles[index];
        const float yMin = std::min({screen.vertex[0].pixel.y, screen.vertex[1].pixel.y, screen.vertex[2].pixel.y});
        const float yMax = std::max({screen.vertex[0].pixel.y, screen.vertex[1].pixel.y, screen.vertex[2].pixel.y});
        if (yMax < 0.0f || yMin > static_cast<float>(height))
        {
            continue;
        }
        const std::int32_t firstBand = std::max(static_cast<std::int32_t>(std::floor(yMin))
            / static_cast<std::int32_t>(viewRasterBandRows), 0);
        const std::int32_t lastBand  = std::min(static_cast<std::int32_t>(std::ceil(yMax))
            / static_cast<std::int32_t>(viewRasterBandRows), static_cast<std::int32_t>(bandCount) - 1);
        for (std::int32_t band = firstBand; band <= lastBand; ++band)
        {
            state.rasterBins[band].push_back(index);
        }
    }
    // Phase 3: bands are disjoint rows, so they rasterize in parallel.
    parallelRange(scheduler, bandCount, 1,
        [&](std::size_t begin, std::size_t end)
        {
            for (std::size_t band = begin; band < end; ++band)
            {
                const std::uint32_t rowBegin = static_cast<std::uint32_t>(band) * viewRasterBandRows;
                rasterizeViewBand(state, surfaces, triangles, state.rasterBins[band], rowBegin,
                    std::min(rowBegin + viewRasterBandRows, height), writePixel);
            }
        });
}

} // namespace engine::lighting
