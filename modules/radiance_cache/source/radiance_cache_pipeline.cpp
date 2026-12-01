// radiance_cache frame pipeline: plans and runs one amortized GI frame.
//
//   plan capture -> capture -> finalize captured cards ->
//   plan direct/indirect/probes -> direct -> (indirect | probes) -> commit
//
// Planning is single threaded; each stage fans out over the scheduler with
// dynamic chunking (parallelRange). The indirect stage writes into staging
// buffers and the commit step publishes them afterwards, so the indirect and
// probe tasks of one frame only ever read the committed cache.

#include <engine/kernel/task_scheduler.hpp>
#include "radiance_cache_internal.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace engine
{
namespace radiance_cache
{

namespace
{

constexpr std::uint32_t captureUnitTexels  = 1024;
constexpr std::uint32_t lightingUnitTexels = 2048;

// Emits work units covering `budget` texels of the cards in priority order,
// continuing each card at its rotating cursor (wrapping), so a card larger
// than the per-frame budget still gets every texel refreshed in turn.
void planCursorWork(RcPipelineState &state, std::vector<RcCardOrderKey> &keys, std::uint64_t budget,
    std::uint32_t RcCard::*cursorMember, std::vector<RcTexelWork> &out)
{
    std::sort(keys.begin(), keys.end(),
        [](const RcCardOrderKey &left, const RcCardOrderKey &right)
        {
            if (left.ageFrames != right.ageFrames)
            {
                return left.ageFrames > right.ageFrames;
            }
            return left.cameraDistance < right.cameraDistance;
        });
    for (const RcCardOrderKey &key : keys)
    {
        if (budget == 0)
        {
            break;
        }
        RcCard &            card  = state.card(key.index);
        const std::uint32_t total = static_cast<std::uint32_t>(card.totalTexels());
        const std::uint32_t take  = static_cast<std::uint32_t>(std::min<std::uint64_t>(total, budget));
        std::uint32_t       begin = card.*cursorMember % total;
        std::uint32_t       left  = take;
        while (left > 0)
        {
            const std::uint32_t run = std::min(left, total - begin);
            for (std::uint32_t unitBegin = begin; unitBegin < begin + run; unitBegin += lightingUnitTexels)
            {
                out.push_back(RcTexelWork{key.index, unitBegin, std::min(unitBegin + lightingUnitTexels, begin + run)});
            }
            left -= run;
            begin = (begin + run) % total;
        }
        card.*cursorMember = begin;
        budget -= take;
    }
}

} // namespace

bool runRadianceFrame(RcPipelineState &state, TaskScheduler *scheduler)
{
    try
    {
        ensureSceneTlas(state);
        // Caustics transmitter flags first: the direct, gather, and probe
        // stages of this frame must agree with the photon pass that runs
        // later (the pass owns the transmitters' transmitted light).
        if (state.causticTransmittersDirty)
        {
            rebuildCausticsTransmitters(state);
        }
        const RcSettings &settings = state.settings;

        // Camera distance priorities (per surface center).
        for (RcSurface &surface : state.registry.surfaces)
        {
            const float distance = glm::distance(0.5f * (surface.worldMin + surface.worldMax), state.cameraPosition);
            for (RcCard &card : surface.cards)
            {
                card.cameraDistance = distance;
            }
        }
        snapProbeLevels(state, state.cameraPosition);

        // ---- capture (incremental: only cards that are not captured yet) ----
        std::vector<std::uint32_t> &pendingCards = state.scratchPendingCards;
        pendingCards.clear();
        std::uint64_t              pendingTexels = 0;
        for (std::uint32_t index = 0; index < state.cardRefs.size(); ++index)
        {
            const RcCard &card = state.card(index);
            if (!card.captureComplete)
            {
                pendingCards.push_back(index);
                pendingTexels += card.planeTexels() - card.captureCursor;
            }
        }
        std::sort(pendingCards.begin(), pendingCards.end(),
            [&](std::uint32_t left, std::uint32_t right)
            { return state.card(left).cameraDistance < state.card(right).cameraDistance; });
        std::vector<RcTexelWork>   &captureWork = state.scratchCaptureWork;
        std::vector<std::uint32_t> &finishing    = state.scratchFinishingCards;
        captureWork.clear();
        finishing.clear();
        std::uint64_t              captureBudget = settings.captureTexelsPerFrame;
        for (const std::uint32_t index : pendingCards)
        {
            if (captureBudget == 0)
            {
                break;
            }
            RcCard &            card  = state.card(index);
            const std::uint32_t plane = static_cast<std::uint32_t>(card.planeTexels());
            const std::uint32_t take  = static_cast<std::uint32_t>(
                std::min<std::uint64_t>(plane - card.captureCursor, captureBudget));
            for (std::uint32_t begin = card.captureCursor; begin < card.captureCursor + take; begin += captureUnitTexels)
            {
                captureWork.push_back(RcTexelWork{index, begin, std::min(begin + captureUnitTexels, card.captureCursor + take)});
            }
            card.captureCursor += take;
            captureBudget -= take;
            card.lastCaptureFrame = state.frameIndex;
            if (card.captureCursor >= plane)
            {
                finishing.push_back(index);
            }
        }
        parallelRange(scheduler, captureWork.size(), 1,
            [&](std::size_t begin, std::size_t end)
            {
                for (std::size_t item = begin; item < end; ++item)
                {
                    const RcTexelWork &unit = captureWork[item];
                    captureCardTexels(state.cardSurface(unit.cardIndex), state.card(unit.cardIndex), unit.texelBegin,
                        unit.texelEnd);
                    state.captureTexelsThisFrame.fetch_add(unit.texelEnd - unit.texelBegin, std::memory_order_relaxed);
                }
            });
        for (const std::uint32_t index : finishing)
        {
            RcCard &card = state.card(index);
            std::uint32_t valid = 0;
            for (const float depth : card.depthTexels)
            {
                valid += depth < invalidCardDepth ? 1u : 0u;
            }
            card.validTexels       = valid;
            card.captureComplete   = true;
            card.directCursor      = 0;
            card.indirectCursor    = 0;
            card.lastDirectFrame   = 0;
            card.lastIndirectFrame = 0;
            std::fill(card.indirectSamples.begin(), card.indirectSamples.end(), static_cast<std::uint8_t>(0));
        }

        // ---- plan lighting + probes --------------------------------------
        std::vector<RcCardOrderKey> &directKeys   = state.scratchDirectKeys;
        std::vector<RcCardOrderKey> &indirectKeys = state.scratchIndirectKeys;
        directKeys.clear();
        indirectKeys.clear();
        std::uint64_t             eligibleTexels = 0;
        for (std::uint32_t index = 0; index < state.cardRefs.size(); ++index)
        {
            const RcCard &card = state.card(index);
            if (!card.captureComplete || card.validTexels == 0)
            {
                continue;
            }
            eligibleTexels += card.totalTexels();
            // Ages clamp at zero: a stale lastDirect/lastIndirectFrame (from a
            // frame-counter reset or state reuse) must not wrap unsigned and
            // starve every other card behind one "infinitely old" entry.
            const std::uint64_t directAge
                = state.frameIndex >= card.lastDirectFrame ? state.frameIndex - card.lastDirectFrame : 0u;
            const std::uint64_t indirectAge
                = state.frameIndex >= card.lastIndirectFrame ? state.frameIndex - card.lastIndirectFrame : 0u;
            directKeys.push_back(RcCardOrderKey{directAge, card.cameraDistance, index});
            indirectKeys.push_back(RcCardOrderKey{indirectAge, card.cameraDistance, index});
        }
        std::vector<RcTexelWork> &directWork   = state.scratchDirectWork;
        std::vector<RcTexelWork> &indirectWork = state.scratchIndirectWork;
        directWork.clear();
        indirectWork.clear();
        planCursorWork(state, directKeys, settings.directTexelsPerFrame, &RcCard::directCursor, directWork);
        planCursorWork(state, indirectKeys, settings.indirectTexelsPerFrame, &RcCard::indirectCursor, indirectWork);
        for (const RcTexelWork &unit : directWork)
        {
            state.card(unit.cardIndex).lastDirectFrame = state.frameIndex;
        }
        std::vector<std::size_t> &scratchOffsets = state.scratchOffsets;
        scratchOffsets.resize(indirectWork.size());
        std::size_t              scratchTotal = 0;
        for (std::size_t index = 0; index < indirectWork.size(); ++index)
        {
            scratchOffsets[index] = scratchTotal;
            scratchTotal += indirectWork[index].texelEnd - indirectWork[index].texelBegin;
            state.card(indirectWork[index].cardIndex).lastIndirectFrame = state.frameIndex;
        }
        // Gather output staging: every element is written before the commit
        // step reads it, so the reused buffer needs no re-initialization.
        state.scratchRadiance.resize(scratchTotal);
        glm::vec3 *const scratch = state.scratchRadiance.data();

        std::vector<RcProbeItem> &probeItems = state.scratchProbeItems;
        probeItems.clear();
        const std::uint32_t    probeBudget = std::max(settings.probeUpdatesPerFrame, 1u);
        std::uint32_t          largestLevel = 0;
        for (std::uint32_t levelIndex = 0; levelIndex < 2; ++levelIndex)
        {
            RcProbeLevel       &level = levelIndex == 0 ? state.level0 : state.level1;
            const std::uint32_t total = static_cast<std::uint32_t>(level.probes.size());
            largestLevel              = std::max(largestLevel, total);
            if (total == 0)
            {
                continue;
            }
            std::vector<std::uint8_t> &taken = state.scratchTaken;
            taken.assign(total, 0u);
            std::uint32_t             count = 0;
            // Probes that scrolled into the box (no data yet) come first.
            for (std::uint32_t slot = 0; slot < total && count < probeBudget; ++slot)
            {
                if (level.probes[slot].fresh)
                {
                    taken[slot] = 1u;
                    probeItems.push_back(RcProbeItem{levelIndex, slot});
                    ++count;
                }
            }
            // Then continue the round-robin refresh with the remaining budget.
            // The walk is anchored at the cursor captured BEFORE the loop:
            // mutating level.updateCursor inside the step loop turns the
            // visitation into a stride-2 walk that skips half of the slots
            // (every second probe would never be re-traced).
            const std::uint32_t roundRobinStart = level.updateCursor;
            std::uint32_t       lastVisited     = roundRobinStart;
            for (std::uint32_t step = 0; step < total && count < probeBudget; ++step)
            {
                const std::uint32_t slot = (roundRobinStart + step) % total;
                if (taken[slot] == 0u)
                {
                    taken[slot] = 1u;
                    probeItems.push_back(RcProbeItem{levelIndex, slot});
                    ++count;
                    lastVisited = slot;
                }
            }
            level.updateCursor = (lastVisited + 1u) % total;
        }

        // ---- run ------------------------------------------------------------
        parallelRange(scheduler, directWork.size(), 1,
            [&](std::size_t begin, std::size_t end)
            {
                for (std::size_t item = begin; item < end; ++item)
                {
                    gatherDirectLightingUnit(state, directWork[item]);
                }
            });
        // Caustic photons deposit into their own card arrays (disjoint from
        // the direct pass's outputs), so the pass runs between the direct and
        // the indirect/probe stages: the gathers and probes that follow read
        // the committed caustic radiance exactly like the direct term.
        runCausticsPass(state, scheduler);
        const std::size_t indirectCount = indirectWork.size();
        parallelRange(scheduler, indirectCount, 1,
            [&](std::size_t begin, std::size_t end)
            {
                for (std::size_t item = begin; item < end; ++item)
                {
                    gatherIndirectLightingUnit(state, indirectWork[item], scratch + scratchOffsets[item]);
                }
            });
        parallelRange(scheduler, probeItems.size(), 1,
            [&](std::size_t begin, std::size_t end)
            {
                for (std::size_t item = begin; item < end; ++item)
                {
                    const RcProbeItem &probe = probeItems[item];
                    updateProbe(state, probe.level, probe.slot);
                }
            });
        for (std::size_t index = 0; index < indirectWork.size(); ++index)
        {
            commitIndirectUnit(state, indirectWork[index], scratch + scratchOffsets[index]);
        }

        // ---- convergence estimate for the static-frame skip --------------
        const auto cycles = [](std::uint64_t amount, std::uint64_t budget)
        { return static_cast<std::uint64_t>((amount + std::max<std::uint64_t>(budget, 1) - 1) / std::max<std::uint64_t>(budget, 1)); };
        const std::uint64_t raysBudget = std::max(settings.probeRaysPerUpdate, 1u);
        const std::uint64_t stride     = (state.probeDirections.size() + raysBudget - 1) / raysBudget;
        std::uint64_t needed = (cycles(largestLevel, probeBudget) + 1) * (stride + 1);
        needed = std::max(needed, cycles(eligibleTexels, settings.directTexelsPerFrame) + 1);
        // The indirect-settle window is the configured lighting.indirect_settle_passes
        // (history ramp + the feedback loop's bounce depth).
        needed = std::max(needed, cycles(eligibleTexels, settings.indirectTexelsPerFrame) * settings.indirectSettlePasses);
        needed = std::max(needed, cycles(pendingTexels, settings.captureTexelsPerFrame) + 1);
        // Caustics settle at the temporal blend's convergence rate (the
        // (1 - blend)^N < 1% rule) when the pass has anything to converge.
        if (settings.causticsEnabled && !state.scratchCausticTransmitters.empty())
        {
            const double history = std::clamp(settings.causticsTemporalBlend, 0.0f, 0.99f);
            std::uint64_t causticSettle = history > 0.0
                ? static_cast<std::uint64_t>(std::ceil(std::log(0.01) / std::log(history))) + 2
                : 2;
            needed = std::max(needed, causticSettle);
        }
        state.staticFrames.convergenceFrames = static_cast<std::uint32_t>(std::min<std::uint64_t>(needed + 2, 100000000ull));

        state.totalRaysTraced.fetch_add(
            static_cast<std::uint64_t>(state.probeTracesThisFrame.load(std::memory_order_relaxed))
                + state.indirectRaysThisFrame.load(std::memory_order_relaxed)
                + state.gatherRaysThisFrame.load(std::memory_order_relaxed),
            std::memory_order_relaxed);
        return true;
    }
    catch (...)
    {
        return false;
    }
}

} // namespace radiance_cache
} // namespace engine
