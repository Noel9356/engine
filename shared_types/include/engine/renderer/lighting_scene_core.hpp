// Shared scene core of the CPU lighting modules (radiance_cache,
// reflection_field).
//
// The two registries run the same shape of scene: triangle surfaces stored in
// their LOCAL space with a per-surface BVH, a top-level BVH over the surfaces'
// world bounds, and rays that transform into each surface's local space (so
// dynamic transforms never rebuild a surface BVH). The geometry ingestion, the
// binned-SAH BVH build, the surface transform derivation, and the two-level
// traversal are the pieces both modules need with identical behavior (a GI
// probe ray and a reflection ray must accept the same hits), so they live
// here once instead of being kept textually in sync per module.
//
// Every template works over the caller's surface and description layouts: a
// surface carries `.geometry` (the SceneSurfaceGeometry below), `.transform`,
// `.inverseLinear`, `.inverseTranslation`, `.localIsWorld`, `.worldMin` and
// `.worldMax`; a description carries the borrowed vertex/index arrays with
// their byte strides; an error is any enum with an InvalidDescription member
// handed in explicitly. The per-surface payload beyond the scene core
// (materials, cards, raster caches) stays module-local.

#pragma once

#include <engine/renderer/lighting_ray_core.hpp>

#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

#include <glm/geometric.hpp>
#include <glm/vec3.hpp>
#include <glm/mat3x3.hpp>
#include <glm/mat4x4.hpp>
#include <glm/gtc/matrix_inverse.hpp>
#include <glm/gtc/type_ptr.hpp>

namespace engine::lighting
{

// Sentinel surface index for rays that must not skip any surface.
inline constexpr std::uint32_t sceneNoSurface = 0xffffffffu;

// Registry descriptions are module-internal API input, not trusted data: the
// vertex count is bounded before any allocation is sized from it.
inline constexpr std::uint32_t maximumDescriptionVertices = 1u << 24;

// Triangle stored in BVH leaf order for cache-friendly traversal: the vertex
// and its two edges (Moller-Trumbore inputs) plus the source triangle index.
struct ScenePackedTriangle
{
    glm::vec3     v0{0.0f};
    glm::vec3     edge1{0.0f};
    glm::vec3     edge2{0.0f};
    std::uint32_t triangle = 0;
};

// Triangle soup in local space plus its BVH. Traces transform the ray into
// local space, so dynamic surfaces only update their transform.
struct SceneSurfaceGeometry
{
    std::vector<glm::vec3>     positions;
    std::vector<glm::vec3>     normals; // smooth vertex normals in local space
    std::vector<glm::vec3>     colors;  // vertex colors (white when absent)
    std::vector<std::uint32_t> indices;

    // Interior nodes: leftOrFirst = left child node index (right is left+1),
    // count = 0. Leaves: leftOrFirst = first entry in `packed`, count > 0.
    struct BvhNode
    {
        glm::vec3     boundsMin{0.0f};
        glm::vec3     boundsMax{0.0f};
        std::uint32_t leftOrFirst = 0;
        std::uint32_t count       = 0;
    };
    std::vector<BvhNode>          bvh;
    std::vector<ScenePackedTriangle> packed;
    glm::vec3                     boundsMin{0.0f};
    glm::vec3                     boundsMax{0.0f};
};

// One node of the top-level acceleration structure over the surfaces' world
// bounds, using the same leftOrFirst/count convention as the per-surface
// nodes (leaves index into the caller's surface list).
struct SceneTlasNode
{
    glm::vec3     boundsMin{0.0f};
    glm::vec3     boundsMax{0.0f};
    std::uint32_t leftOrFirst = 0;
    std::uint32_t count       = 0;
};

// World-space ray with normalized direction; hits reference the surface array.
struct SceneRay
{
    glm::vec3 origin{0.0f};
    glm::vec3 direction{0.0f, 0.0f, -1.0f};
    float     tMax = std::numeric_limits<float>::max();
};

// Closest-hit bookkeeping of the shared traversal, in the caller's surface
// array index space.
struct SceneSurfaceHit
{
    bool          hit          = false;
    float         t            = 0.0f; // world-space distance
    std::uint32_t surfaceIndex = 0;
    std::uint32_t triangleIndex = 0;
    glm::vec3     barycentric{0.0f};
};

// Barycentric position, smooth normal, and raw geometric normal of a triangle
// hit in the surface's local space.
struct SceneLocalShading
{
    glm::vec3 position{0.0f};
    glm::vec3 normal{0.0f, 1.0f, 0.0f}; // normalized smooth normal
    glm::vec3 geometric{0.0f};          // raw cross product, unnormalized
    float     geometricLength = 0.0f;
};

// Ingests one surface description into the caller's geometry storage: the
// borrowed vertex/index arrays are validated (counts, stride rules, index
// ranges, finite floats) and copied, missing normals are generated from the
// triangle geometry, missing colors default to white. On any rejection the
// geometry is left untouched and `error` receives `invalidError`.
template <typename Geometry, typename Description, typename Error>
void buildSurfaceGeometry(Geometry &geometry, const Description &description, std::uint64_t maxTriangles,
    Error invalidError, Error *error)
{
    const auto fail = [&](Error value)
    {
        if (error != nullptr)
        {
            *error = value;
        }
    };
    if (description.positions == nullptr || description.indices == nullptr || description.vertexCount == 0
        || description.indexCount < 3 || description.indexCount % 3 != 0)
    {
        fail(invalidError);
        return;
    }
    if (description.vertexCount > maximumDescriptionVertices)
    {
        fail(invalidError);
        return;
    }
    const std::uint64_t triangleCount = description.indexCount / 3;
    if (triangleCount > maxTriangles)
    {
        fail(invalidError);
        return;
    }
    if (description.positionStrideBytes % sizeof(float) != 0
        || (description.positionStrideBytes != 0
            && (description.positionStrideBytes < minimumAttributeStrideBytes
                || description.positionStrideBytes > maximumAttributeStrideBytes)))
    {
        fail(invalidError);
        return;
    }
    const std::size_t positionStride = description.positionStrideBytes != 0
                                         ? description.positionStrideBytes / sizeof(float)
                                         : 3;
    // Stride 0 excludes the attribute (the documented contract): normals are
    // then generated from the triangle geometry and colors default to white.
    // Positions are required, so a zero position stride reads as tightly packed
    // float triplets instead.
    const bool hasNormals = description.normals != nullptr && description.normalStrideBytes != 0;
    const bool hasColors  = description.colors != nullptr && description.colorStrideBytes != 0;
    if (hasNormals && (description.normalStrideBytes % sizeof(float) != 0
            || description.normalStrideBytes < minimumAttributeStrideBytes
            || description.normalStrideBytes > maximumAttributeStrideBytes))
    {
        fail(invalidError);
        return;
    }
    if (hasColors && (description.colorStrideBytes % sizeof(float) != 0
            || description.colorStrideBytes < minimumAttributeStrideBytes
            || description.colorStrideBytes > maximumAttributeStrideBytes))
    {
        fail(invalidError);
        return;
    }
    for (std::uint32_t index = 0; index < description.indexCount; ++index)
    {
        if (description.indices[index] >= description.vertexCount)
        {
            fail(invalidError);
            return;
        }
    }
    // All floats must be finite before any math touches them.
    for (std::uint32_t vertex = 0; vertex < description.vertexCount; ++vertex)
    {
        const float *position = description.positions + static_cast<std::size_t>(vertex) * positionStride;
        for (std::uint32_t axis = 0; axis < 3; ++axis)
        {
            if (!std::isfinite(position[axis]))
            {
                fail(invalidError);
                return;
            }
        }
    }
    const std::size_t normalStride = description.normalStrideBytes != 0 ? description.normalStrideBytes / sizeof(float) : 3;
    const std::size_t colorStride  = description.colorStrideBytes != 0 ? description.colorStrideBytes / sizeof(float) : 3;
    if (hasNormals)
    {
        for (std::uint32_t vertex = 0; vertex < description.vertexCount; ++vertex)
        {
            const float *source = description.normals + static_cast<std::size_t>(vertex) * normalStride;
            if (!std::isfinite(source[0]) || !std::isfinite(source[1]) || !std::isfinite(source[2]))
            {
                fail(invalidError);
                return;
            }
        }
    }
    if (hasColors)
    {
        for (std::uint32_t vertex = 0; vertex < description.vertexCount; ++vertex)
        {
            const float *source = description.colors + static_cast<std::size_t>(vertex) * colorStride;
            if (!std::isfinite(source[0]) || !std::isfinite(source[1]) || !std::isfinite(source[2]))
            {
                fail(invalidError);
                return;
            }
        }
    }

    geometry.positions.resize(description.vertexCount);
    for (std::uint32_t vertex = 0; vertex < description.vertexCount; ++vertex)
    {
        const float *source = description.positions + static_cast<std::size_t>(vertex) * positionStride;
        geometry.positions[vertex] = glm::vec3(source[0], source[1], source[2]);
    }
    geometry.indices.assign(description.indices, description.indices + description.indexCount);

    if (hasNormals)
    {
        geometry.normals.resize(description.vertexCount);
        for (std::uint32_t vertex = 0; vertex < description.vertexCount; ++vertex)
        {
            const float *source = description.normals + static_cast<std::size_t>(vertex) * normalStride;
            glm::vec3    normal(source[0], source[1], source[2]);
            const float  length = glm::length(normal);
            geometry.normals[vertex] = length > 1.0e-8f ? normal / length : glm::vec3(0.0f, 1.0f, 0.0f);
        }
    }
    else
    {
        // Generate smooth normals from the triangle geometry (the renderer's
        // prepareMeshData does the same for missing normals).
        geometry.normals.assign(description.vertexCount, glm::vec3(0.0f));
        for (std::uint32_t triangle = 0; triangle < triangleCount; ++triangle)
        {
            const std::uint32_t i0 = geometry.indices[triangle * 3 + 0];
            const std::uint32_t i1 = geometry.indices[triangle * 3 + 1];
            const std::uint32_t i2 = geometry.indices[triangle * 3 + 2];
            const glm::vec3    faceNormal = glm::cross(
                geometry.positions[i1] - geometry.positions[i0], geometry.positions[i2] - geometry.positions[i0]);
            geometry.normals[i0] += faceNormal;
            geometry.normals[i1] += faceNormal;
            geometry.normals[i2] += faceNormal;
        }
        for (glm::vec3 &normal : geometry.normals)
        {
            const float length = glm::length(normal);
            normal = length > 1.0e-8f ? normal / length : glm::vec3(0.0f, 1.0f, 0.0f);
        }
    }

    geometry.colors.assign(description.vertexCount, glm::vec3(1.0f));
    if (hasColors)
    {
        for (std::uint32_t vertex = 0; vertex < description.vertexCount; ++vertex)
        {
            const float *source = description.colors + static_cast<std::size_t>(vertex) * colorStride;
            geometry.colors[vertex] = glm::clamp(glm::vec3(source[0], source[1], source[2]),
                glm::vec3(0.0f), glm::vec3(1.0e6f));
        }
    }
}

// Half surface area of an axis-aligned box (the SAH cost term).
inline float halfSurfaceArea(const glm::vec3 &boundsMin, const glm::vec3 &boundsMax)
{
    const glm::vec3 extent = glm::max(boundsMax - boundsMin, glm::vec3(0.0f));
    return extent.x * extent.y + extent.y * extent.z + extent.z * extent.x;
}

// Builds the surface's BVH in leaf order with a binned SAH sweep (leaf size 4,
// 16 bins, depth 48): interior nodes carry the full triangle extents of their
// subtree, leaves reference the packed triangle array whose slots follow the
// build's triangle order. The geometry's local bounds are the global triangle
// bounds.
template <typename Geometry>
void buildSurfaceBvh(Geometry &geometry)
{
    const std::uint32_t triangleCount = static_cast<std::uint32_t>(geometry.indices.size() / 3);
    geometry.bvh.clear();
    geometry.packed.clear();
    if (triangleCount == 0)
    {
        geometry.boundsMin = glm::vec3(0.0f);
        geometry.boundsMax = glm::vec3(0.0f);
        return;
    }
    std::vector<std::uint32_t> order(triangleCount);
    std::vector<glm::vec3>     centroids(triangleCount);
    std::vector<glm::vec3>     triangleMin(triangleCount);
    std::vector<glm::vec3>     triangleMax(triangleCount);
    glm::vec3                  globalMin(std::numeric_limits<float>::max());
    glm::vec3                  globalMax(-std::numeric_limits<float>::max());
    for (std::uint32_t triangle = 0; triangle < triangleCount; ++triangle)
    {
        order[triangle]       = triangle;
        const glm::vec3 &a    = geometry.positions[geometry.indices[triangle * 3 + 0]];
        const glm::vec3 &b    = geometry.positions[geometry.indices[triangle * 3 + 1]];
        const glm::vec3 &c    = geometry.positions[geometry.indices[triangle * 3 + 2]];
        triangleMin[triangle] = glm::min(a, glm::min(b, c));
        triangleMax[triangle] = glm::max(a, glm::max(b, c));
        centroids[triangle]   = (a + b + c) * (1.0f / 3.0f);
        globalMin             = glm::min(globalMin, triangleMin[triangle]);
        globalMax             = glm::max(globalMax, triangleMax[triangle]);
    }
    geometry.boundsMin = globalMin;
    geometry.boundsMax = globalMax;

    struct BuildEntry
    {
        std::uint32_t nodeIndex;
        std::uint32_t begin;
        std::uint32_t end;
        std::uint32_t depth;
    };
    constexpr std::uint32_t leafSize = 4;
    constexpr std::uint32_t maxDepth = 48;
    constexpr std::uint32_t binCount = 16;
    geometry.bvh.reserve(2 * static_cast<std::size_t>(triangleCount) + 2);
    auto makeNode = [&](const glm::vec3 &boundsMin, const glm::vec3 &boundsMax) -> std::uint32_t
    {
        typename Geometry::BvhNode node;
        node.boundsMin = boundsMin;
        node.boundsMax = boundsMax;
        geometry.bvh.push_back(node);
        return static_cast<std::uint32_t>(geometry.bvh.size() - 1);
    };
    std::vector<BuildEntry> stack;
    stack.push_back(BuildEntry{makeNode(globalMin, globalMax), 0, triangleCount, 0});
    while (!stack.empty())
    {
        const BuildEntry entry = stack.back();
        stack.pop_back();
        const std::uint32_t span = entry.end - entry.begin;
        const auto makeLeaf = [&]()
        {
            typename Geometry::BvhNode &node = geometry.bvh[entry.nodeIndex];
            node.leftOrFirst                 = entry.begin;
            node.count                       = span;
        };
        if (span <= leafSize)
        {
            makeLeaf();
            continue;
        }
        glm::vec3 centroidMin(std::numeric_limits<float>::max());
        glm::vec3 centroidMax(-std::numeric_limits<float>::max());
        for (std::uint32_t i = entry.begin; i < entry.end; ++i)
        {
            centroidMin = glm::min(centroidMin, centroids[order[i]]);
            centroidMax = glm::max(centroidMax, centroids[order[i]]);
        }
        const glm::vec3 extent = centroidMax - centroidMin;
        std::uint32_t   axis   = 0;
        if (extent.y >= extent.x && extent.y >= extent.z)
        {
            axis = 1;
        }
        else if (extent.z >= extent.x && extent.z >= extent.y)
        {
            axis = 2;
        }

        std::uint32_t middle     = entry.begin + span / 2;
        bool          partitioned = false;
        if (extent[axis] > 1.0e-9f && entry.depth < maxDepth)
        {
            struct Bin
            {
                glm::vec3     boundsMin{std::numeric_limits<float>::max()};
                glm::vec3     boundsMax{-std::numeric_limits<float>::max()};
                std::uint32_t count = 0;
            };
            std::array<Bin, binCount> bins{};
            const float               scale = static_cast<float>(binCount) * (1.0f - 1.0e-5f) / extent[axis];
            auto binOf = [&](std::uint32_t triangle)
            {
                return std::min(binCount - 1,
                    static_cast<std::uint32_t>((centroids[triangle][axis] - centroidMin[axis]) * scale));
            };
            for (std::uint32_t i = entry.begin; i < entry.end; ++i)
            {
                Bin &bin = bins[binOf(order[i])];
                bin.boundsMin = glm::min(bin.boundsMin, triangleMin[order[i]]);
                bin.boundsMax = glm::max(bin.boundsMax, triangleMax[order[i]]);
                ++bin.count;
            }
            // Sweep: left areas/counts, then right, choosing the cheapest plane.
            std::array<float, binCount - 1>         leftCost{};
            std::array<std::uint32_t, binCount - 1> leftCount{};
            glm::vec3     runMin(std::numeric_limits<float>::max());
            glm::vec3     runMax(-std::numeric_limits<float>::max());
            std::uint32_t runCount = 0;
            for (std::uint32_t split = 0; split + 1 < binCount; ++split)
            {
                runMin = glm::min(runMin, bins[split].boundsMin);
                runMax = glm::max(runMax, bins[split].boundsMax);
                runCount += bins[split].count;
                leftCount[split] = runCount;
                leftCost[split]  = runCount > 0 ? halfSurfaceArea(runMin, runMax) * static_cast<float>(runCount) : 0.0f;
            }
            runMin   = glm::vec3(std::numeric_limits<float>::max());
            runMax   = glm::vec3(-std::numeric_limits<float>::max());
            runCount = 0;
            float         bestCost  = std::numeric_limits<float>::max();
            std::uint32_t bestSplit = 0;
            for (std::uint32_t split = binCount - 1; split > 0; --split)
            {
                runMin = glm::min(runMin, bins[split].boundsMin);
                runMax = glm::max(runMax, bins[split].boundsMax);
                runCount += bins[split].count;
                const std::uint32_t leftN = leftCount[split - 1];
                if (leftN == 0 || runCount == 0)
                {
                    continue;
                }
                const float cost = leftCost[split - 1] + halfSurfaceArea(runMin, runMax) * static_cast<float>(runCount);
                if (cost < bestCost)
                {
                    bestCost  = cost;
                    bestSplit = split - 1;
                }
            }
            if (bestCost < std::numeric_limits<float>::max())
            {
                const glm::vec3 nodeMin = geometry.bvh[entry.nodeIndex].boundsMin;
                const glm::vec3 nodeMax = geometry.bvh[entry.nodeIndex].boundsMax;
                const float parentArea  = std::max(halfSurfaceArea(nodeMin, nodeMax), 1.0e-12f);
                const float splitCost   = 0.5f + bestCost / parentArea;
                if (span <= 8 && static_cast<float>(span) <= splitCost)
                {
                    makeLeaf();
                    continue;
                }
                const auto pivot = std::partition(order.begin() + static_cast<std::ptrdiff_t>(entry.begin),
                    order.begin() + static_cast<std::ptrdiff_t>(entry.end),
                    [&](std::uint32_t triangle) { return binOf(triangle) <= bestSplit; });
                const std::uint32_t split = static_cast<std::uint32_t>(pivot - order.begin());
                if (split > entry.begin && split < entry.end)
                {
                    middle      = split;
                    partitioned = true;
                }
            }
        }
        if (!partitioned)
        {
            std::nth_element(order.begin() + static_cast<std::ptrdiff_t>(entry.begin),
                order.begin() + static_cast<std::ptrdiff_t>(middle),
                order.begin() + static_cast<std::ptrdiff_t>(entry.end),
                [&](std::uint32_t left, std::uint32_t right)
                { return centroids[left][axis] < centroids[right][axis]; });
        }
        glm::vec3 leftMin(std::numeric_limits<float>::max());
        glm::vec3 leftMax(-std::numeric_limits<float>::max());
        glm::vec3 rightMin(std::numeric_limits<float>::max());
        glm::vec3 rightMax(-std::numeric_limits<float>::max());
        for (std::uint32_t i = entry.begin; i < middle; ++i)
        {
            leftMin = glm::min(leftMin, triangleMin[order[i]]);
            leftMax = glm::max(leftMax, triangleMax[order[i]]);
        }
        for (std::uint32_t i = middle; i < entry.end; ++i)
        {
            rightMin = glm::min(rightMin, triangleMin[order[i]]);
            rightMax = glm::max(rightMax, triangleMax[order[i]]);
        }
        const std::uint32_t leftIndex  = makeNode(leftMin, leftMax);
        const std::uint32_t rightIndex = makeNode(rightMin, rightMax);
        geometry.bvh[entry.nodeIndex].leftOrFirst = leftIndex;
        geometry.bvh[entry.nodeIndex].count       = 0;
        stack.push_back(BuildEntry{leftIndex, entry.begin, middle, entry.depth + 1});
        stack.push_back(BuildEntry{rightIndex, middle, entry.end, entry.depth + 1});
    }

    geometry.packed.resize(triangleCount);
    for (std::uint32_t slot = 0; slot < triangleCount; ++slot)
    {
        const std::uint32_t triangle = order[slot];
        const glm::vec3    &a        = geometry.positions[geometry.indices[triangle * 3 + 0]];
        const glm::vec3    &b        = geometry.positions[geometry.indices[triangle * 3 + 1]];
        const glm::vec3    &c        = geometry.positions[geometry.indices[triangle * 3 + 2]];
        geometry.packed[slot]        = ScenePackedTriangle{a, b - a, c - a, triangle};
    }
}

// Barycentric position, smooth normal, and raw geometric normal at a triangle
// hit in the surface's local space (the full and the lean trace front-ends
// both evaluate through this, so they cannot drift apart).
inline SceneLocalShading localShadingAt(const SceneSurfaceGeometry &geometry, std::uint32_t triangleIndex,
    const glm::vec3 &b)
{
    SceneLocalShading  shading;
    const std::uint32_t i0 = geometry.indices[triangleIndex * 3 + 0];
    const std::uint32_t i1 = geometry.indices[triangleIndex * 3 + 1];
    const std::uint32_t i2 = geometry.indices[triangleIndex * 3 + 2];
    shading.position = geometry.positions[i0] * b.x + geometry.positions[i1] * b.y + geometry.positions[i2] * b.z;

    // Smooth normal from the triangle's vertex normals.
    glm::vec3 smooth = geometry.normals[i0] * b.x + geometry.normals[i1] * b.y + geometry.normals[i2] * b.z;
    shading.geometric       = glm::cross(
        geometry.positions[i1] - geometry.positions[i0], geometry.positions[i2] - geometry.positions[i0]);
    shading.geometricLength = glm::length(shading.geometric);
    const float smoothLength = glm::length(smooth);
    shading.normal = smoothLength > 1.0e-8f
        ? smooth / smoothLength
        : (shading.geometricLength > 1.0e-12f ? shading.geometric / shading.geometricLength
                                             : glm::vec3(0.0f, 1.0f, 0.0f));
    return shading;
}

// Traversal of one surface's local-space BVH; ray.tMax shrinks to the closest
// hit. The caller passes the ray's precomputed inverse direction: rays against
// an identity-transform surface reuse the top-level inverse, so only
// transformed surfaces pay the three divisions again.
inline bool traverseSurfaceGeometry(const SceneSurfaceGeometry &geometry, SceneRay &ray,
    const glm::vec3 &inverseDirection, std::uint32_t &outTriangle, glm::vec3 &outBarycentric)
{
    if (geometry.bvh.empty())
    {
        return false;
    }
    float           entry = 0.0f;
    if (!slabTest(ray.origin, inverseDirection, geometry.boundsMin, geometry.boundsMax, ray.tMax, entry))
    {
        return false;
    }
    std::array<std::uint32_t, rayBvhTraversalStackSize> stack;
    std::uint32_t                                       stackSize = 0;
    stack[stackSize++]                                            = 0;
    bool found                                                    = false;
    while (stackSize > 0)
    {
        const SceneSurfaceGeometry::BvhNode &node = geometry.bvh[stack[--stackSize]];
        if (node.count > 0)
        {
            const ScenePackedTriangle *triangles = geometry.packed.data() + node.leftOrFirst;
            for (std::uint32_t local = 0; local < node.count; ++local)
            {
                float     t = 0.0f;
                glm::vec3 barycentric{};
                if (rayTriangle(ray, triangles[local], t, barycentric))
                {
                    ray.tMax       = t;
                    outTriangle    = triangles[local].triangle;
                    outBarycentric = barycentric;
                    found          = true;
                }
            }
            continue;
        }
        const SceneSurfaceGeometry::BvhNode &left  = geometry.bvh[node.leftOrFirst];
        const SceneSurfaceGeometry::BvhNode &right = geometry.bvh[node.leftOrFirst + 1];
        float                                leftNear  = 0.0f;
        float                                rightNear = 0.0f;
        const bool hitLeft  = slabTest(ray.origin, inverseDirection, left.boundsMin, left.boundsMax, ray.tMax, leftNear);
        const bool hitRight = slabTest(ray.origin, inverseDirection, right.boundsMin, right.boundsMax, ray.tMax, rightNear);
        if (hitLeft && hitRight)
        {
            // Push the farther child first so the nearer one pops next. The
            // pushes are guarded: a median-split BVH over N triangles is about
            // log2(N/4) deep, so the stack cannot fill in practice, but a
            // degenerate split must never write past it either.
            if (leftNear <= rightNear)
            {
                if (stackSize < rayBvhTraversalStackSize)
                {
                    stack[stackSize++] = node.leftOrFirst + 1;
                }
                if (stackSize < rayBvhTraversalStackSize)
                {
                    stack[stackSize++] = node.leftOrFirst;
                }
            }
            else
            {
                if (stackSize < rayBvhTraversalStackSize)
                {
                    stack[stackSize++] = node.leftOrFirst;
                }
                if (stackSize < rayBvhTraversalStackSize)
                {
                    stack[stackSize++] = node.leftOrFirst + 1;
                }
            }
        }
        else if (hitLeft)
        {
            if (stackSize < rayBvhTraversalStackSize)
            {
                stack[stackSize++] = node.leftOrFirst;
            }
        }
        else if (hitRight)
        {
            if (stackSize < rayBvhTraversalStackSize)
            {
                stack[stackSize++] = node.leftOrFirst + 1;
            }
        }
    }
    return found;
}

// Traces one world ray through the top-level BVH and the surface BVHs, and
// reports the closest hit in the caller's surface index space. A surface whose
// index equals `excludedSurface` is skipped (the sentinel sceneNoSurface
// disables the exclusion). Every surface must expose `.geometry`, `.worldMin`,
// `.worldMax`, `.localIsWorld`, `.inverseLinear` and `.inverseTranslation`.
template <typename Surface>
SceneSurfaceHit traceSurfaces(const std::vector<Surface> &surfaces, const std::vector<SceneTlasNode> &tlas,
    const std::vector<std::uint32_t> &tlasSurfaces, const SceneRay &worldRay,
    std::uint32_t excludedSurface = sceneNoSurface)
{
    SceneSurfaceHit result;
    if (tlas.empty())
    {
        return result;
    }
    const glm::vec3 inverseDirection = safeInverseDirection(worldRay.direction);
    float           bestT            = worldRay.tMax;
    float           entry            = 0.0f;
    const SceneTlasNode &root        = tlas[0];
    if (!slabTest(worldRay.origin, inverseDirection, root.boundsMin, root.boundsMax, bestT, entry))
    {
        return result;
    }
    std::array<std::uint32_t, rayBvhTraversalStackSize> stack;
    std::uint32_t                                       stackSize = 0;
    stack[stackSize++]                                            = 0;
    while (stackSize > 0)
    {
        const SceneTlasNode &node = tlas[stack[--stackSize]];
        if (node.count > 0)
        {
            for (std::uint32_t local = 0; local < node.count; ++local)
            {
                const std::uint32_t surfaceIndex = tlasSurfaces[node.leftOrFirst + local];
                if (surfaceIndex == excludedSurface)
                {
                    continue;
                }
                const Surface &surface = surfaces[surfaceIndex];
                // World-space bounds test before any per-surface transform:
                // the TLAS leaf slab only proves the leaf's combined bounds
                // are grazed; individual surfaces inside it are frequently
                // missed, and the inverse-transform work is the dominant
                // per-leaf cost for those.
                float worldEntry = 0.0f;
                if (!slabTest(worldRay.origin, inverseDirection, surface.worldMin, surface.worldMax, bestT, worldEntry))
                {
                    continue;
                }
                // Transform the ray into the surface's local space; local t
                // values scale by the local direction length. The cached
                // inverse pieces replace the per-ray mat3 view of the mat4 and
                // the full 4x4 by-w=1 point product (same arithmetic), and an
                // identity transform skips both: a world-space ray is already
                // a valid local ray with direction length exactly one, so the
                // top-level inverse direction is reused by the BVH traversal.
                glm::vec3 localOrigin;
                glm::vec3 localDirection;
                float     directionLength = 1.0f;
                if (surface.localIsWorld)
                {
                    localOrigin    = worldRay.origin;
                    localDirection = worldRay.direction;
                }
                else
                {
                    localOrigin    = surface.inverseLinear * worldRay.origin + surface.inverseTranslation;
                    localDirection = surface.inverseLinear * worldRay.direction;
                    directionLength = glm::length(localDirection);
                    if (directionLength < 1.0e-8f)
                    {
                        continue;
                    }
                }
                SceneRay localRay{localOrigin,
                    surface.localIsWorld ? localDirection : localDirection / directionLength,
                    bestT * directionLength};
                std::uint32_t triangle = 0;
                glm::vec3     barycentric{};
                if (traverseSurfaceGeometry(surface.geometry, localRay,
                        surface.localIsWorld ? inverseDirection : safeInverseDirection(localRay.direction), triangle,
                        barycentric))
                {
                    result.hit           = true;
                    result.surfaceIndex  = surfaceIndex;
                    bestT                = localRay.tMax / directionLength;
                    result.t             = bestT;
                    result.triangleIndex = triangle;
                    result.barycentric   = barycentric;
                }
            }
            continue;
        }
        const SceneTlasNode &left  = tlas[node.leftOrFirst];
        const SceneTlasNode &right = tlas[node.leftOrFirst + 1];
        float                leftNear  = 0.0f;
        float                rightNear = 0.0f;
        const bool hitLeft  = slabTest(worldRay.origin, inverseDirection, left.boundsMin, left.boundsMax, bestT, leftNear);
        const bool hitRight = slabTest(worldRay.origin, inverseDirection, right.boundsMin, right.boundsMax, bestT, rightNear);
        if (hitLeft && hitRight)
        {
            // Farther child first (see traverseSurfaceGeometry); the pushes
            // are guarded the same way.
            if (leftNear <= rightNear)
            {
                if (stackSize < rayBvhTraversalStackSize)
                {
                    stack[stackSize++] = node.leftOrFirst + 1;
                }
                if (stackSize < rayBvhTraversalStackSize)
                {
                    stack[stackSize++] = node.leftOrFirst;
                }
            }
            else
            {
                if (stackSize < rayBvhTraversalStackSize)
                {
                    stack[stackSize++] = node.leftOrFirst;
                }
                if (stackSize < rayBvhTraversalStackSize)
                {
                    stack[stackSize++] = node.leftOrFirst + 1;
                }
            }
        }
        else if (hitLeft)
        {
            if (stackSize < rayBvhTraversalStackSize)
            {
                stack[stackSize++] = node.leftOrFirst;
            }
        }
        else if (hitRight)
        {
            if (stackSize < rayBvhTraversalStackSize)
            {
                stack[stackSize++] = node.leftOrFirst + 1;
            }
        }
    }
    return result;
}

// World-space corner bounds of one transformed surface (the eight local
// bounds corners through the model matrix). Non-finite outcomes (impossible
// through the validated transforms, kept defensive) collapse to the zero box
// instead of poisoning the bounds tests built on them.
template <typename Surface>
void updateSurfaceWorldBounds(Surface &surface)
{
    const glm::vec3 localCenter = (surface.geometry.boundsMin + surface.geometry.boundsMax) * 0.5f;
    const glm::vec3 localHalf   = (surface.geometry.boundsMax - surface.geometry.boundsMin) * 0.5f;
    glm::vec3       worldMin(std::numeric_limits<float>::max());
    glm::vec3       worldMax(-std::numeric_limits<float>::max());
    for (std::uint32_t corner = 0; corner < 8; ++corner)
    {
        const glm::vec3 local(localCenter.x + ((corner & 1u) ? localHalf.x : -localHalf.x),
            localCenter.y + ((corner & 2u) ? localHalf.y : -localHalf.y),
            localCenter.z + ((corner & 4u) ? localHalf.z : -localHalf.z));
        const glm::vec3 world = glm::vec3(surface.transform * glm::vec4(local, 1.0f));
        worldMin              = glm::min(worldMin, world);
        worldMax              = glm::max(worldMax, world);
    }
    if (worldMin.x > worldMax.x || worldMin.y > worldMax.y || worldMin.z > worldMax.z)
    {
        worldMin = worldMax = glm::vec3(0.0f);
    }
    surface.worldMin = worldMin;
    surface.worldMax = worldMax;
}

// Applies one model transform to a surface and refreshes the derived pieces
// the hot paths read: the inverse, the upper-3x3 linear part, the
// inverse-transpose normal matrix, the cached inverse pieces (inverse linear
// + translation, forward translation), the exact-identity flag, the per-axis
// world scale, and the world bounds. Returns false (leaving the surface
// untouched) when the transform is singular - its inverse or normal matrix is
// not finite, so every slab test against the derived bounds would fail closed
// and the surface would silently vanish from all rays.
template <typename Surface>
bool applySurfaceTransform(Surface &surface, const glm::mat4 &transform)
{
    // Validate the derived matrices before committing anything: a singular
    // transform (zero scale, collapsed basis) produces a non-finite inverse,
    // and the caller keeps the previous transform instead.
    const glm::mat4 inverse       = glm::inverse(transform);
    const glm::mat3 linear        = glm::mat3(transform);
    const glm::mat3 normalMatrix  = glm::inverseTranspose(linear);
    const auto      allFinite4    = [](const glm::mat4 &matrix)
    {
        const float *elements = glm::value_ptr(matrix);
        for (std::uint32_t element = 0; element < 16; ++element)
        {
            if (!std::isfinite(elements[element]))
            {
                return false;
            }
        }
        return true;
    };
    const auto allFinite3 = [](const glm::mat3 &matrix)
    {
        const float *elements = glm::value_ptr(matrix);
        for (std::uint32_t element = 0; element < 9; ++element)
        {
            if (!std::isfinite(elements[element]))
            {
                return false;
            }
        }
        return true;
    };
    if (!allFinite4(transform) || !allFinite4(inverse) || !allFinite3(normalMatrix))
    {
        return false;
    }
    surface.transform        = transform;
    surface.inverseTransform = inverse;
    surface.linear           = linear;
    surface.normalMatrix     = normalMatrix;
    // Cached transform pieces for the per-ray / per-texel hot paths: the
    // translation columns and the upper 3x3 of the inverse. A point through
    // inverseLinear + inverseTranslation performs the same three dot products
    // the 4x4-by-w=1 product performs, so results are identical while the
    // hot loops stop re-deriving a mat3 from the mat4 on every use.
    surface.translation         = glm::vec3(transform[3]);
    surface.inverseLinear      = glm::mat3(surface.inverseTransform);
    surface.inverseTranslation = glm::vec3(surface.inverseTransform[3]);
    // Exact-identity transform: local space coincides with world space, so
    // per-ray local transforms collapse to copies (a world-space ray is
    // already a valid local ray) and the local direction length is exactly
    // one. Static geometry registered in world space - the common case - then
    // pays neither the two mat3 products nor the length / division per ray.
    surface.localIsWorld = transform == glm::mat4(1.0f);
    surface.axisScale    = glm::vec3(glm::length(surface.linear[0]), glm::length(surface.linear[1]),
        glm::length(surface.linear[2]));
    updateSurfaceWorldBounds(surface);
    return true;
}

// Builds the top-level BVH over the surfaces the filter accepts (a surface
// is admitted when `filter(surface)` is true), median-split on the widest
// centroid axis with leaves of up to four surfaces. Built into locals and
// swapped in on success: a failed allocation half way leaves the previous
// tree in place (with the dirty flag still set) instead of an empty TLAS that
// silently swallows every ray.
template <typename Surface, typename Filter>
bool buildSceneTlas(const std::vector<Surface> &surfaces, Filter &&filter, std::vector<SceneTlasNode> &tlas,
    std::vector<std::uint32_t> &tlasSurfaces, bool &tlasDirty)
{
    std::vector<SceneTlasNode>    built;
    std::vector<std::uint32_t>    accepted;
    for (std::uint32_t index = 0; index < surfaces.size(); ++index)
    {
        if (filter(surfaces[index]))
        {
            accepted.push_back(index);
        }
    }
    if (!accepted.empty())
    {
        struct BuildEntry
        {
            std::uint32_t nodeIndex;
            std::uint32_t begin;
            std::uint32_t end;
        };
        auto boundsOf = [&](std::uint32_t begin, std::uint32_t end, glm::vec3 &outMin, glm::vec3 &outMax)
        {
            outMin = glm::vec3(std::numeric_limits<float>::max());
            outMax = glm::vec3(-std::numeric_limits<float>::max());
            for (std::uint32_t i = begin; i < end; ++i)
            {
                const Surface &surface = surfaces[accepted[i]];
                outMin                 = glm::min(outMin, surface.worldMin);
                outMax                 = glm::max(outMax, surface.worldMax);
            }
        };
        auto makeNode = [&](std::uint32_t begin, std::uint32_t end) -> std::uint32_t
        {
            SceneTlasNode node;
            boundsOf(begin, end, node.boundsMin, node.boundsMax);
            built.push_back(node);
            return static_cast<std::uint32_t>(built.size() - 1);
        };
        std::vector<BuildEntry> stack;
        stack.push_back(BuildEntry{makeNode(0, static_cast<std::uint32_t>(accepted.size())), 0,
            static_cast<std::uint32_t>(accepted.size())});
        while (!stack.empty())
        {
            const BuildEntry entry = stack.back();
            stack.pop_back();
            const std::uint32_t span = entry.end - entry.begin;
            if (span <= 4)
            {
                built[entry.nodeIndex].leftOrFirst = entry.begin;
                built[entry.nodeIndex].count       = span;
                continue;
            }
            const glm::vec3 extent = built[entry.nodeIndex].boundsMax - built[entry.nodeIndex].boundsMin;
            std::uint32_t   axis   = 0;
            if (extent.y >= extent.x && extent.y >= extent.z)
            {
                axis = 1;
            }
            else if (extent.z >= extent.x && extent.z >= extent.y)
            {
                axis = 2;
            }
            const std::uint32_t middle = entry.begin + span / 2;
            std::nth_element(accepted.begin() + static_cast<std::ptrdiff_t>(entry.begin),
                accepted.begin() + static_cast<std::ptrdiff_t>(middle),
                accepted.begin() + static_cast<std::ptrdiff_t>(entry.end),
                [&](std::uint32_t left, std::uint32_t right)
                {
                    const Surface &a = surfaces[left];
                    const Surface &b = surfaces[right];
                    return a.worldMin[axis] + a.worldMax[axis] < b.worldMin[axis] + b.worldMax[axis];
                });
            const std::uint32_t leftIndex  = makeNode(entry.begin, middle);
            const std::uint32_t rightIndex = makeNode(middle, entry.end);
            built[entry.nodeIndex].leftOrFirst = leftIndex;
            built[entry.nodeIndex].count       = 0;
            stack.push_back(BuildEntry{leftIndex, entry.begin, middle});
            stack.push_back(BuildEntry{rightIndex, middle, entry.end});
        }
    }
    tlas         = std::move(built);
    tlasSurfaces = std::move(accepted);
    tlasDirty    = false;
    return true;
}

} // namespace engine::lighting
