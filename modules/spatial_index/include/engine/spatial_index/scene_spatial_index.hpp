// scene_spatial_index.hpp - combined static/dynamic spatial index for scenes.
//
// Pairs a StaticBvh (immutable structure, refit-only) with a DynamicAabbTree
// (moving objects) and merges their query results into one hit list tagged by
// SceneMobility. Both halves are tunable through SceneSpatialIndexOptions.
// Header-only.

#pragma once

#include <engine/spatial_index/aabb.hpp>
#include <engine/spatial_index/dynamic_aabb_tree.hpp>
#include <engine/spatial_index/static_bvh.hpp>
#include <engine/spatial_index/types.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>
#include <vector>

namespace engine::spatial
{

// Which subtree a SceneSpatialHit came from (and which id field is meaningful).
enum class SceneMobility : std::uint8_t
{
    Static, // Hit from the static BVH: read staticIndex.
    Dynamic // Hit from the dynamic tree: read dynamicHandle.
};

// One query match. For Static hits staticIndex indexes the items given to
// buildStatic; for Dynamic hits dynamicHandle is the proxy handle.
struct SceneSpatialHit
{
    SceneMobility mobility      = SceneMobility::Static;
    std::uint32_t staticIndex   = invalidNode;
    ProxyHandle   dynamicHandle = invalidProxy;
    std::uint64_t userData      = 0;
    std::uint64_t categoryMask  = std::numeric_limits<std::uint64_t>::max();
};

// Scene-level ray hit. staticIndex is meaningful for Static; dynamicHandle
// is meaningful for Dynamic. Distance is measured in world units.
struct SceneSpatialRayHit
{
    SceneMobility mobility = SceneMobility::Static;
    std::uint32_t staticIndex = invalidNode;
    ProxyHandle dynamicHandle = invalidProxy;
    std::uint64_t userData = 0;
    std::uint64_t categoryMask = std::numeric_limits<std::uint64_t>::max();
    float distance = 0.0f;
};

// Tuning for both halves of the scene index: the dynamic tree receives its
// options directly, and staticBuild is the default buildStatic() recipe (an
// explicit options argument to buildStatic overrides it for that call).
struct SceneSpatialIndexOptions
{
    DynamicAabbTreeOptions dynamic{};
    StaticBvhBuildOptions  staticBuild{};
};

// Caller-owned temporary storage reused across queries to avoid per-query
// allocations; it holds no data between calls and is reset by every query.
struct SceneSpatialQueryScratch
{
    std::vector<std::uint32_t> staticIndices;
    std::vector<SpatialHit>    dynamicHits;

    void reserve(std::size_t staticCount, std::size_t dynamicCount)
    {
        staticIndices.reserve(staticCount);
        dynamicHits.reserve(dynamicCount);
    }
};

// Caller-owned ray-query buffers; reserve to the expected number of hits to
// keep steady-state queries allocation-free.
struct SceneSpatialRayScratch
{
    std::vector<StaticRayHit> staticHits;
    std::vector<DynamicRayHit> dynamicHits;

    void reserve(std::size_t staticCount, std::size_t dynamicCount)
    {
        staticHits.reserve(staticCount);
        dynamicHits.reserve(dynamicCount);
    }
};

// Facade over StaticBvh + DynamicAabbTree. Static geometry is built once (and
// only refit afterwards); dynamic proxies are inserted/updated/removed freely.
// Not internally synchronized.
class SceneSpatialIndex final
{
public:
    explicit SceneSpatialIndex(const SceneSpatialIndexOptions &options = {}) noexcept
        : dynamic_(options.dynamic)
        , staticBuildOptions_(options.staticBuild)
    {}

    // Convenience overload tuning only the dynamic half.
    explicit SceneSpatialIndex(const DynamicAabbTreeOptions &dynamicOptions) noexcept
        : dynamic_(dynamicOptions)
    {}

    // Adopts the dynamic-tree tuning and the default static build recipe;
    // neither half is restructured by this call.
    void setOptions(const SceneSpatialIndexOptions &options) noexcept
    {
        dynamic_.setOptions(options.dynamic);
        staticBuildOptions_ = options.staticBuild;
    }

    [[nodiscard]] SceneSpatialIndexOptions options() const noexcept
    {
        return {dynamic_.options(), staticBuildOptions_};
    }

    // (Re)builds the static half from full items; see StaticBvh::build. Without
    // an explicit options argument the stored staticBuild recipe is used.
    bool buildStatic(std::span<const SpatialItem> items) noexcept
    {
        return static_.build(items, staticBuildOptions_);
    }
    bool buildStatic(std::span<const SpatialItem> items, const StaticBvhBuildOptions &options)
    {
        staticBuildOptions_ = options;
        return static_.build(items, options);
    }

    // Static refits: full-tree (refitStatic) or per-item partial (refitStaticItems).
    bool refitStatic(std::span<const Aabb> bounds) noexcept
    {
        return static_.refit(bounds);
    }
    bool refitStaticItems(std::span<const SpatialItemUpdate> updates) noexcept
    {
        return static_.refitItems(updates);
    }

    // Dynamic half: thin wrappers over the DynamicAabbTree equivalents.
    ProxyHandle insertDynamic(const Aabb &bounds, std::uint64_t userData,
        std::uint64_t categoryMask = std::numeric_limits<std::uint64_t>::max())
    {
        return dynamic_.insert(bounds, userData, categoryMask);
    }

    bool updateDynamic(ProxyHandle handle, const Aabb &bounds, const std::array<float, 3> &displacement = {})
    {
        return dynamic_.update(handle, bounds, displacement);
    }

    bool updateDynamicMany(std::span<const DynamicProxyUpdate> updates)
    {
        return dynamic_.updateMany(updates);
    }

    bool removeDynamic(ProxyHandle handle)
    {
        return dynamic_.remove(handle);
    }
    void setDynamicOptions(const DynamicAabbTreeOptions &options) noexcept
    {
        dynamic_.setOptions(options);
    }

    [[nodiscard]] DynamicAabbTreeOptions dynamicOptions() const noexcept
    {
        return dynamic_.options();
    }

    bool setDynamicCategoryMask(ProxyHandle handle, std::uint64_t mask) noexcept
    {
        return dynamic_.setCategoryMask(handle, mask);
    }
    bool rebuildDynamic()
    {
        return dynamic_.rebuild();
    }
    [[nodiscard]] bool needsDynamicRebuild(
        std::uint32_t maximumHeight = 0u, double maximumSurfaceAreaRatio = 0.0) const
    {
        return dynamic_.needsRebuild(maximumHeight, maximumSurfaceAreaRatio);
    }

    // Queries both trees and appends tagged hits to `out` (static first, then
    // dynamic). The returned statistics sum both traversals. `scratch` is
    // caller-owned temporary storage; `out` is not cleared by the query.
    QueryStatistics query(const Aabb &area, std::vector<SceneSpatialHit> &out, SceneSpatialQueryScratch &scratch,
        std::uint64_t categoryMask = std::numeric_limits<std::uint64_t>::max()) const
    {
        QueryStatistics result = queryHalf(scratch.staticIndices,
            [&](std::vector<std::uint32_t> &hits) { return static_.query(area, hits, categoryMask); },
            [&](std::uint32_t itemIndex) { appendSceneHit(static_.item(itemIndex), itemIndex, out); });
        accumulateStats(result,
            queryHalf(scratch.dynamicHits,
                [&](std::vector<SpatialHit> &hits) { return dynamic_.query(area, hits, categoryMask); },
                [&](const SpatialHit &hit) { appendSceneHit(hit, out); }));
        return result;
    }

    // Sphere query across static and dynamic geometry. Results are appended
    // static-first, then dynamic; scratch buffers are cleared and reused.
    QueryStatistics querySphere(const std::array<float, 3> &center, float radius,
        std::vector<SceneSpatialHit> &out, SceneSpatialQueryScratch &scratch,
        std::uint64_t categoryMask = std::numeric_limits<std::uint64_t>::max()) const
    {
        QueryStatistics result = queryHalf(scratch.staticIndices,
            [&](std::vector<std::uint32_t> &hits) { return static_.querySphere(center, radius, hits, categoryMask); },
            [&](std::uint32_t itemIndex) { appendSceneHit(static_.item(itemIndex), itemIndex, out); });
        accumulateStats(result,
            queryHalf(scratch.dynamicHits,
                [&](std::vector<SpatialHit> &hits) { return dynamic_.querySphere(center, radius, hits, categoryMask); },
                [&](const SpatialHit &hit) { appendSceneHit(hit, out); }));
        return result;
    }

    // Frustum query across static and dynamic geometry. Frustum planes point
    // inward; invalid plane data yields an empty result.
    QueryStatistics queryFrustum(const Frustum3 &frustum, std::vector<SceneSpatialHit> &out,
        SceneSpatialQueryScratch &scratch,
        std::uint64_t categoryMask = std::numeric_limits<std::uint64_t>::max()) const
    {
        QueryStatistics result = queryHalf(scratch.staticIndices,
            [&](std::vector<std::uint32_t> &hits) { return static_.queryFrustum(frustum, hits, categoryMask); },
            [&](std::uint32_t itemIndex) { appendSceneHit(static_.item(itemIndex), itemIndex, out); });
        accumulateStats(result,
            queryHalf(scratch.dynamicHits,
                [&](std::vector<SpatialHit> &hits) { return dynamic_.queryFrustum(frustum, hits, categoryMask); },
                [&](const SpatialHit &hit) { appendSceneHit(hit, out); }));
        return result;
    }

    // Ray query across static and dynamic geometry. Results are appended in
    // static-then-dynamic grouping, not distance-sorted; sort by distance when
    // nearest-first processing is required. Scratch buffers are cleared/reused.
    QueryStatistics raycast(const Ray3 &ray, std::vector<SceneSpatialRayHit> &out,
        SceneSpatialRayScratch &scratch,
        std::uint64_t categoryMask = std::numeric_limits<std::uint64_t>::max()) const
    {
        QueryStatistics result = queryHalf(scratch.staticHits,
            [&](std::vector<StaticRayHit> &hits) { return static_.raycast(ray, hits, categoryMask); },
            [&](const StaticRayHit &hit) { appendSceneHit(hit, out); });
        accumulateStats(result,
            queryHalf(scratch.dynamicHits,
                [&](std::vector<DynamicRayHit> &hits) { return dynamic_.raycast(ray, hits, categoryMask); },
                [&](const DynamicRayHit &hit) { appendSceneHit(hit, out); }));
        return result;
    }

    // Read-only access to the underlying trees for specialized traversals.
    [[nodiscard]] std::size_t staticSize() const noexcept
    {
        return static_.size();
    }
    [[nodiscard]] std::size_t dynamicSize() const noexcept
    {
        return dynamic_.size();
    }
    [[nodiscard]] const StaticBvh &staticTree() const noexcept
    {
        return static_;
    }
    [[nodiscard]] const DynamicAabbTree &dynamicTree() const noexcept
    {
        return dynamic_;
    }

private:
    // Shared body of one scene-index query half: clears the hit buffer, runs
    // the tree query into it, and appends each hit through the matching
    // appendSceneHit overload. Returns the half's traversal statistics.
    template <typename Hits, typename Query, typename Append>
    QueryStatistics queryHalf(Hits &hits, Query &&query, Append &&append) const
    {
        hits.clear();
        const QueryStatistics stats = query(hits);
        for (const auto &hit : hits)
            append(hit);
        return stats;
    }

    // Sums the node/leaf/hit counters of `part` into `total`.
    static void accumulateStats(QueryStatistics &total, const QueryStatistics &part) noexcept
    {
        total.nodesVisited += part.nodesVisited;
        total.leavesVisited += part.leavesVisited;
        total.hits += part.hits;
    }

    // Tagged conversions into the scene hit records. A static index whose item
    // lookup fails contributes nothing (the index is stale only if the tree was
    // rebuilt mid-iteration, which the single-threaded contract excludes).
    static void appendSceneHit(const SpatialItem *item, std::uint32_t itemIndex, std::vector<SceneSpatialHit> &out)
    {
        if (item != nullptr)
            out.push_back({SceneMobility::Static, itemIndex, invalidProxy, item->userData, item->categoryMask});
    }
    static void appendSceneHit(const SpatialHit &hit, std::vector<SceneSpatialHit> &out)
    {
        out.push_back({SceneMobility::Dynamic, invalidNode, hit.handle, hit.userData, hit.categoryMask});
    }
    static void appendSceneHit(const StaticRayHit &hit, std::vector<SceneSpatialRayHit> &out)
    {
        out.push_back({SceneMobility::Static, hit.itemIndex, invalidProxy, hit.userData, hit.categoryMask, hit.distance});
    }
    static void appendSceneHit(const DynamicRayHit &hit, std::vector<SceneSpatialRayHit> &out)
    {
        out.push_back({SceneMobility::Dynamic, invalidNode, hit.handle, hit.userData, hit.categoryMask, hit.distance});
    }

    StaticBvh       static_;
    DynamicAabbTree dynamic_;
    StaticBvhBuildOptions staticBuildOptions_{};
};

} // namespace engine::spatial
