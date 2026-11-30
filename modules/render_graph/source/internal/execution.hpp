// Cached TaskGraph execution for render graph passes (internal).
//
// A plan can be executed every frame without per-frame node,
// std::function or adjacency allocations: one TaskGraph is kept cached per
// plan shape (a small LRU of prebuilt graphs, rebound to the current
// callback through ExecutionBindings) and a plan shape with no cached graph
// yet builds one in place. Concurrent use of one entry, or an execution
// cache at capacity with every entry busy, falls back to a per-call graph.
// The aliasing handoff edges arrive through a provider callback so a frame
// that reuses a cached graph never derives them.

#pragma once

#include <engine/kernel/task_scheduler.hpp>
#include <engine/render_graph/capabilities.hpp>
#include <engine/render_graph/compiler.hpp>

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <utility>
#include <vector>

namespace engine::render_graph::detail
{

// Rebindable callback slot shared between the caller and the cached graph's
// task closures. Writes happen while the entry's executing flag is held (the
// owning execute() call); reads happen on scheduler worker threads after the
// TaskGraph::execute publication through the scheduler's queue mutex.
struct ExecutionBindings
{
    RenderGraphExecuteCallback callback = nullptr;
    void                      *userData = nullptr;
};

// Deferred source of the (prerequisite, dependent) pass pairs wired into a
// TaskGraph in addition to the plan's own edges - the transient aliasing
// handoffs that keep slot-reuse pairs ordered. Function pointer plus context
// (no std::function, no allocation): the provider runs at most once per
// cached-graph build, so a frame whose graph is already cached never pays
// the derivation. derive fills outEdges and returns false on an allocation
// or analysis failure. The context is read-only: each caller owns it.
struct ExecutionEdgeProvider
{
    using Derive = bool (*)(const void *context, std::vector<std::pair<std::uint32_t, std::uint32_t>> &outEdges);

    Derive       derive  = nullptr;
    const void  *context = nullptr;

    [[nodiscard]] bool valid() const noexcept
    {
        return derive != nullptr;
    }
};

// A small LRU of prebuilt TaskGraphs, one per cached plan shape. Each entry
// is keyed by the plan object it was built from (plan shapes recur as the
// same cached-plan pointer, so identity is the cheap exact key) and carries
// its own executing flag: the flag alone serializes ownership of that
// entry's graph and bindings - only the owner ever mutates them, and a
// caller that observes the flag busy never touches them. All state is
// mutable so the public execute() entry can be called from the module's
// const executeImpl.
class ExecutionCache final
{
public:
    ExecutionCache() = default;
    ~ExecutionCache() = default;
    ExecutionCache(const ExecutionCache &)            = delete;
    ExecutionCache &operator=(const ExecutionCache &) = delete;

    // Sets the entry capacity (0 disables caching; values above the internal
    // hard cap of 16 clamp to it) and drops every cached graph. Runs at
    // construction time, before any execute() call.
    void configure(std::size_t entryCapacity) noexcept;

    void setEnabled(bool enabled) noexcept;
    [[nodiscard]] bool enabled() const noexcept;

    // Builds (or rebinds) the cached TaskGraph for the given plan and runs it
    // on the scheduler. edgeProvider supplies the extra (prerequisite,
    // dependent) pass pairs when a graph is built - pass a null derive for
    // plans without aliasing handoffs. Returns true on success; false (with
    // outError set to InvalidInput or ExecutionFailed) when the graph cannot
    // be built or the scheduler rejects it. When the cache is disabled, the
    // matching entry is busy, or no entry can be spared, falls back to a
    // per-call graph (which always consults the provider). planOwner keeps
    // the plan alive while the cached graph exists; pass a null shared_ptr
    // when the plan is not cache-owned (the per-call path is taken then).
    bool execute(const std::shared_ptr<const RenderGraphPlan> &planOwner, const RenderGraphPlan &plan,
        std::uint32_t passCount, RenderGraphExecuteCallback callback, void *userData, TaskScheduler &scheduler,
        RenderGraphError &outError, const ExecutionEdgeProvider &edgeProvider) const;

private:
    struct CachedExecution
    {
        void release() noexcept;

        std::shared_ptr<const RenderGraphPlan> plan;
        std::shared_ptr<ExecutionBindings>     bindings;
        TaskGraph                              graph;
        std::vector<std::uint32_t>             nodeForPass;
        std::atomic<bool>                      executing{false};
        std::uint64_t                          lastUse = 0;
    };

    bool runCached(CachedExecution &cache, const std::shared_ptr<const RenderGraphPlan> &planOwner,
        const RenderGraphPlan &plan, std::uint32_t passCount, RenderGraphExecuteCallback callback, void *userData,
        TaskScheduler &scheduler, RenderGraphError &outError, const ExecutionEdgeProvider &edgeProvider) const;
    bool runPerCall(const RenderGraphPlan &plan, std::uint32_t passCount, RenderGraphExecuteCallback callback,
        void *userData, TaskScheduler &scheduler, RenderGraphError &outError,
        const ExecutionEdgeProvider &edgeProvider) const;

    // setEnabled/configure run on the main thread while execute() runs on
    // render threads, so the switch is atomic and the entry list is
    // mutex-guarded. Entries are heap-owned because CachedExecution carries
    // an atomic (non-movable) flag: pointers stay stable across growth, a
    // failed entry allocation leaves the list unchanged, and no cached
    // TaskGraph ever moves after it was built.
    static constexpr std::size_t maximumEntries = 16;

    std::atomic<bool>                    enabled_{true};
    mutable std::mutex                   mutex_;
    mutable std::vector<std::unique_ptr<CachedExecution>> entries_;
    mutable std::uint64_t                clock_    = 0;
    std::size_t                          capacity_ = 0;
};

} // namespace engine::render_graph::detail
