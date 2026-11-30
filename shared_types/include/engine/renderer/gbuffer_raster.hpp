// Shared GBuffer raster core of the CPU lighting modules (radiance_cache
// gather, reflection_field pipeline).
//
// The frustum outcode test, the near-plane clip, the screen projection, the
// triangle coverage test and the perspective-correct weights are the pieces
// both rasters need with byte-identical behavior (a GI texel and a reflection
// pixel must accept the same triangle coverage), so they live here once
// instead of being kept textually in sync per module. The per-pixel payload
// (depth test, attribute writes) stays module-local: the two targets carry
// different fields.
//
// Every template works over the caller's vertex layouts: both modules carry
// clip vertices with `.clip` (vec4), `.world` (vec3) and `.bary` (vec3)
// members, screen vertices with `.pixel` (vec2), `.inverseW`, `.world` and
// `.bary`, and surfaces with `worldMin` / `worldMax` bounds.

#pragma once

#include <cmath>
#include <cstdint>

#include <glm/geometric.hpp>
#include <glm/vec2.hpp>
#include <glm/vec3.hpp>
#include <glm/vec4.hpp>
#include <glm/mat4x4.hpp>

namespace engine::renderer
{

// Clip distance (clip-space w). Clipping closer than this projects vertices to
// enormous pixel coordinates and the edge functions lose all precision.
inline constexpr float gbufferNearPlaneW = 0.05f;

// Rasterized rows per parallel band: the binning granularity that keeps each
// worker's scanline span cache-resident without re-binning per row.
inline constexpr std::uint32_t gbufferRasterBandRows = 16;

// Eight-corner clip-space outcode AND over the surface bounds: a surface is
// outside when every corner fails the same frustum plane. The test covers
// the four side planes (bits 0-15); the near-plane bit (16) accumulates too
// but stays out of the rejection mask - a surface entirely at or behind the
// near plane is conservative to admit, and the triangle clip below discards
// it (below 3 output vertices), so the near bit is informational rather
// than a cull criterion.
template <typename Surface>
bool gbufferSurfaceOutsideFrustum(const glm::mat4 &viewProjection, const Surface &surface)
{
    std::uint32_t outcodeAnd = 0x3fu;
    for (std::uint32_t corner = 0; corner < 8; ++corner)
    {
        const glm::vec3 world((corner & 1u) ? surface.worldMax.x : surface.worldMin.x,
            (corner & 2u) ? surface.worldMax.y : surface.worldMin.y, (corner & 4u) ? surface.worldMax.z : surface.worldMin.z);
        const glm::vec4 clip = viewProjection * glm::vec4(world, 1.0f);
        std::uint32_t   code = 0;
        code |= clip.x > clip.w ? 1u : 0u;
        code |= clip.x < -clip.w ? 2u : 0u;
        code |= clip.y > clip.w ? 4u : 0u;
        code |= clip.y < -clip.w ? 8u : 0u;
        code |= clip.w < gbufferNearPlaneW ? 16u : 0u;
        outcodeAnd &= code;
    }
    return (outcodeAnd & 0x1fu) != 0u;
}

// Sutherland-Hodgman clip of one triangle against the near plane w = nearW:
// triangles that cross it are clipped instead of discarded. `input` holds the
// three triangle corners, `polygon` receives up to four output vertices; the
// return value is the output count (below 3 means the triangle lies entirely
// behind the near plane).
template <typename ClipVertex>
std::uint32_t gbufferClipTriangleNearPlane(const ClipVertex (&input)[3], ClipVertex (&polygon)[4])
{
    constexpr float nearW = gbufferNearPlaneW;
    std::uint32_t   count = 0;
    for (std::uint32_t corner = 0; corner < 3; ++corner)
    {
        const ClipVertex &current = input[corner];
        const ClipVertex &next    = input[(corner + 1) % 3];
        const float       dCurrent = current.clip.w - nearW;
        const float       dNext    = next.clip.w - nearW;
        if (dCurrent >= 0.0f)
        {
            polygon[count++] = current;
        }
        if ((dCurrent >= 0.0f) != (dNext >= 0.0f))
        {
            const float t = dCurrent / (dCurrent - dNext);
            ClipVertex  edge;
            edge.clip  = glm::mix(current.clip, next.clip, t);
            edge.world = glm::mix(current.world, next.world, t);
            edge.bary  = glm::mix(current.bary, next.bary, t);
            polygon[count++] = edge;
        }
    }
    return count;
}

// Projects one clipped vertex to screen space: pixel center coordinates for
// the field's resolution plus the perspective term the shading interpolators
// divide by.
template <typename ClipVertex, typename ScreenVertex>
void gbufferProjectVertex(const ClipVertex &clipped, ScreenVertex &out, std::uint32_t width, std::uint32_t height)
{
    const glm::vec4 &c = clipped.clip;
    out.pixel    = glm::vec2((c.x / c.w * 0.5f + 0.5f) * static_cast<float>(width),
        (0.5f - c.y / c.w * 0.5f) * static_cast<float>(height));
    out.inverseW = 1.0f / c.w;
    out.world    = clipped.world;
    out.bary     = clipped.bary;
}

// Screen-space coverage and perspective-correct weights of one pixel center
// against a projected triangle. Returns false when the triangle is degenerate
// (near-zero edge denominator) or the center falls outside it; otherwise fills
// the interpolated world position and the barycentric attribute weights the
// caller applies to its own vertex attributes.
struct GbufferSampleWeights
{
    float     u = 0.0f;
    float     v = 0.0f;
    float     mu0 = 0.0f;
    float     mu1 = 0.0f;
    float     mu2 = 0.0f;
    glm::vec3 worldPosition{0.0f};
    glm::vec3 bary{0.0f};
};

template <typename ScreenTriangle>
bool gbufferTriangleSample(const ScreenTriangle &screen, float inverseDenominator, const glm::vec2 &pixelCenter,
    GbufferSampleWeights &out)
{
    const glm::vec2 a = screen.vertex[0].pixel;
    const glm::vec2 b = screen.vertex[1].pixel;
    const glm::vec2 c = screen.vertex[2].pixel;
    const glm::vec2 edge1 = b - a;
    const glm::vec2 edge2 = c - a;
    const glm::vec2 toPixel = pixelCenter - a;
    const float     u = (toPixel.x * edge2.y - edge2.x * toPixel.y) * inverseDenominator;
    const float     v = (edge1.x * toPixel.y - toPixel.x * edge1.y) * inverseDenominator;
    if (u < 0.0f || v < 0.0f || u + v > 1.0f)
    {
        return false;
    }
    // Perspective-correct weights: screen-space barycentrics scaled by 1/w and
    // renormalized (interpolating world position or normals linearly in screen
    // space bends them).
    const float w0 = (1.0f - u - v) * screen.vertex[0].inverseW;
    const float w1 = u * screen.vertex[1].inverseW;
    const float w2 = v * screen.vertex[2].inverseW;
    const float sum = w0 + w1 + w2;
    if (sum <= 0.0f)
    {
        return false;
    }
    const float invSum = 1.0f / sum;
    out.u = u;
    out.v = v;
    out.mu0 = w0 * invSum;
    out.mu1 = w1 * invSum;
    out.mu2 = w2 * invSum;
    out.worldPosition = screen.vertex[0].world * out.mu0 + screen.vertex[1].world * out.mu1
                      + screen.vertex[2].world * out.mu2;
    out.bary = screen.vertex[0].bary * out.mu0 + screen.vertex[1].bary * out.mu1 + screen.vertex[2].bary * out.mu2;
    return true;
}

} // namespace engine::renderer
