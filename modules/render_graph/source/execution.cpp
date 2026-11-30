// Cached TaskGraph execution implementation.

#include <engine/kernel/task_scheduler.hpp>
#include <engine/render_graph/capabilities.hpp>
#include <engine/render_graph/compiler.hpp>
#include "internal/execution.hpp"

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <utility>
#include <vector>

namespace engine::render_graph::detail
{

void ExecutionCache::CachedExecution::release() noexcept
{
    plan.reset();
    bindings.reset();
    graph.reset();
    nodeForPass.clear();
}

void ExecutionCache::configure(std::size_t entryCapacity) noexcept
{
    std::lock_guard lock(mutex_);
    entries_.clear();
    clock_    = 0;
    capacity_ = entryCapacity > maximumEntries ? maximumEntries : entryCapacity;
    try
    {
        entries_.reserve(capacity_);
    }
    catch (...)
    {
        capacity_ = 0;
        entries_.clear();
    }
}

void ExecutionCache::setEnabled(bool enabled) noexcept
{
    enabled_ = enabled;
}

bool ExecutionCache::enabled() const noexcept
{
    return enabled_ && capacity_ != 0;
}

bool ExecutionCache::execute(const std::shared_ptr<const RenderGraphPlan> &planOwner, const RenderGraphPlan &plan,
    std::uint32_t passCount, RenderGraphExecuteCallback callback, void *userData, TaskScheduler &scheduler,
    RenderGraphError &outError, const ExecutionEdgeProvider &edgeProvider) const
{
    // Only cache-owned plans can keep a cached TaskGraph alive safely.
    if (!enabled_.load(std::memory_order_relaxed) || !planOwner)
        return runPerCall(plan, passCount, callback, userData, scheduler, outError, edgeProvider);

    CachedExecution *selected = nullptr;
    {
        std::lock_guard lock(mutex_);
        for (const std::unique_ptr<CachedExecution> &entry : entries_)
        {
            if (entry->plan.get() == &plan)
            {
                selected = entry.get();
                break;
            }
        }
        if (selected == nullptr && entries_.size() < capacity_)
        {
            // push_back of an existing unique_ptr cannot throw, so either the
            // entry lands and is owned by the list, or the list is unchanged.
            try
            {
                entries_.push_back(std::make_unique<CachedExecution>());
                selected = entries_.back().get();
            }
            catch (...)
            {
                selected = nullptr;
            }
        }
        if (selected == nullptr && !entries_.empty())
        {
            // At capacity: reclaim the least-recently-used entry that is not
            // executing. An entry mid-execution is never reclaimable - its
            // owner still holds the graph and bindings - and when every entry
            // is busy the caller takes the per-call path rather than waiting.
            selected = entries_.front().get();
            for (const std::unique_ptr<CachedExecution> &entry : entries_)
            {
                if (!entry->executing.load(std::memory_order_acquire)
                    && (selected->executing.load(std::memory_order_acquire)
                        || entry->lastUse < selected->lastUse))
                {
                    selected = entry.get();
                }
            }
            if (selected->executing.load(std::memory_order_acquire))
            {
                selected = nullptr;
            }
        }
        if (selected != nullptr)
        {
            if (selected->executing.exchange(true, std::memory_order_acq_rel))
            {
                // Concurrent caller on this entry: fall back to a per-call
                // graph.
                selected = nullptr;
            }
        }
    }
    if (selected == nullptr)
        return runPerCall(plan, passCount, callback, userData, scheduler, outError, edgeProvider);
    // The owner proceeds with the mutex released: the cached TaskGraph's
    // execution is synchronous (TaskGraph::execute waits for every pass on
    // the calling thread, and its workers may re-enter this path), so
    // holding the mutex across it would serialize concurrent callers the
    // flags promise a fallback for and deadlock a re-entrant one. Ownership
    // of the entry is serialized by its executing flag alone - only the
    // owner ever mutates the entry's graph or bindings, a caller that
    // observes a busy flag never touches them, and eviction (under the
    // mutex) only ever reclaims entries whose flag is clear.
    const bool result = runCached(*selected, planOwner, plan, passCount, callback, userData, scheduler, outError, edgeProvider);
    {
        std::lock_guard lock(mutex_);
        selected->lastUse = ++clock_;
    }
    return result;
}

bool ExecutionCache::runCached(CachedExecution &cache, const std::shared_ptr<const RenderGraphPlan> &planOwner,
    const RenderGraphPlan &plan, std::uint32_t passCount, RenderGraphExecuteCallback callback, void *userData,
    TaskScheduler &scheduler, RenderGraphError &outError, const ExecutionEdgeProvider &edgeProvider) const
{
    if (cache.plan.get() != &plan)
    {
        try
        {
            cache.graph.reset();
            cache.nodeForPass.assign(passCount, invalidResourceSlot);
            cache.bindings          = std::make_shared<ExecutionBindings>();
            std::vector<std::uint32_t> &nodes = cache.nodeForPass;
            for (std::uint32_t pass = 0; pass < passCount; ++pass)
                nodes[pass] = cache.graph.addTask(
                    [bindings = cache.bindings, pass]
                    {
                        const RenderGraphExecuteCallback currentCallback = bindings->callback;
                        void                            *currentUserData = bindings->userData;
                        if (currentCallback != nullptr)
                            currentCallback(currentUserData, pass);
                    });
            for (const auto &[prerequisite, dependent] : plan.edges)
                if (!cache.graph.addDependency(nodes[prerequisite], nodes[dependent]))
                {
                    cache.release();
                    cache.executing.store(false, std::memory_order_release);
                    outError = RenderGraphError::InvalidInput;
                    return false;
                }
            // The aliasing handoff edges join the plan's own hazard edges: a
            // slot's previous owner must finish before the resource reusing the
            // slot starts, whatever topological order the scheduler picks.
            // The provider is consulted here only - a frame that rebinds an
            // already-cached graph skips the derivation entirely, and the
            // edges stay a deterministic function of the plan the graph was
            // built from.
            if (edgeProvider.valid())
            {
                std::vector<std::pair<std::uint32_t, std::uint32_t>> extraEdges;
                if (!edgeProvider.derive(edgeProvider.context, extraEdges))
                {
                    cache.release();
                    cache.executing.store(false, std::memory_order_release);
                    outError = RenderGraphError::InvalidInput;
                    return false;
                }
                for (const auto &[prerequisite, dependent] : extraEdges)
                    if (!cache.graph.addDependency(nodes[prerequisite], nodes[dependent]))
                    {
                        cache.release();
                        cache.executing.store(false, std::memory_order_release);
                        outError = RenderGraphError::InvalidInput;
                        return false;
                    }
            }
            cache.plan = planOwner;
        }
        catch (...)
        {
            // A rebuild that cannot finish (node, closure or adjacency
            // allocation failure) leaves the cache empty but usable: the flag
            // must clear so later calls can retry instead of silently taking
            // the per-call path forever.
            cache.release();
            cache.executing.store(false, std::memory_order_release);
            outError = RenderGraphError::ExecutionFailed;
            return false;
        }
    }
    cache.bindings->callback = callback;
    cache.bindings->userData = userData;
    try
    {
        cache.graph.execute(scheduler);
    }
    catch (...)
    {
        cache.bindings->callback = nullptr;
        cache.bindings->userData = nullptr;
        cache.executing.store(false, std::memory_order_release);
        outError = RenderGraphError::ExecutionFailed;
        return false;
    }
    // Clear the bindings so a stale callback can never run if the cached
    // graph were re-executed outside this call.
    cache.bindings->callback = nullptr;
    cache.bindings->userData = nullptr;
    cache.executing.store(false, std::memory_order_release);
    outError = RenderGraphError::None;
    return true;
}

bool ExecutionCache::runPerCall(const RenderGraphPlan &plan, std::uint32_t passCount,
    RenderGraphExecuteCallback callback, void *userData, TaskScheduler &scheduler, RenderGraphError &outError,
    const ExecutionEdgeProvider &edgeProvider) const
{
    try
    {
        TaskGraph                 graph;
        std::vector<std::uint32_t> nodes(passCount, invalidResourceSlot);
        for (std::uint32_t pass = 0; pass < passCount; ++pass)
            nodes[pass] = graph.addTask([callback, userData, pass] { callback(userData, pass); });
        for (const auto &[prerequisite, dependent] : plan.edges)
            if (!graph.addDependency(nodes[prerequisite], nodes[dependent]))
            {
                outError = RenderGraphError::InvalidInput;
                return false;
            }
        if (edgeProvider.valid())
        {
            std::vector<std::pair<std::uint32_t, std::uint32_t>> extraEdges;
            if (!edgeProvider.derive(edgeProvider.context, extraEdges))
            {
                outError = RenderGraphError::InvalidInput;
                return false;
            }
            for (const auto &[prerequisite, dependent] : extraEdges)
                if (!graph.addDependency(nodes[prerequisite], nodes[dependent]))
                {
                    outError = RenderGraphError::InvalidInput;
                    return false;
                }
        }
        graph.execute(scheduler);
    }
    catch (...)
    {
        outError = RenderGraphError::ExecutionFailed;
        return false;
    }
    outError = RenderGraphError::None;
    return true;
}

} // namespace engine::render_graph::detail
