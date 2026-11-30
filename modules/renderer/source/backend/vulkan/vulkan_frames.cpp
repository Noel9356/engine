

// Frame scheduler implementation: slot creation/teardown, fence/timeline
// waiting, GPU timestamp harvesting, and slot rotation.

#if defined(ENGINE_RENDERER_BACKEND_VULKAN)

#include "vulkan_device.hpp"
#include "vulkan_frames.hpp"

#include <array>
#include <cstdint>
#include <cstdio>
#include <vulkan/vulkan_core.h>

namespace engine
{
namespace renderer
{

// One command pool/buffer pair per slot plus semaphores and (signaled) slot
// fences. GPU timing needs device timestamp support and a positive period.
bool VulkanFrameScheduler::create(const VulkanDeviceContext &device, std::uint32_t framesInFlight, bool enableGpuTiming)
{
    device_                       = &device;
    const VkDevice vulkanDevice   = device.device();
    consecutiveSlotTimeouts_      = 0;
    gpuTimingAvailable_           = false;
    lastCompletedGpuMilliseconds_ = 0.0;
    timestampValidBits_           = device.profile().timestampValidBits;
    timestampPeriodNanoseconds_   = device.profile().timestampPeriodNanoseconds;
    gpuMilliseconds_.assign(framesInFlight, 0.0);
    if (enableGpuTiming && device.profile().timestampsSupported && timestampValidBits_ != 0u
        && timestampPeriodNanoseconds_ > 0.0f)
    {
        const VkQueryPoolCreateInfo queryInfo{
            .sType              = VK_STRUCTURE_TYPE_QUERY_POOL_CREATE_INFO,
            .pNext              = nullptr,
            .flags              = 0,
            .queryType          = VK_QUERY_TYPE_TIMESTAMP,
            .queryCount         = framesInFlight * 2u,
            .pipelineStatistics = 0,
        };
        if (vkCreateQueryPool(vulkanDevice, &queryInfo, nullptr, &timestampQueries_) == VK_SUCCESS)
            gpuTimingAvailable_ = true;
        else
            std::fprintf(stderr, "renderer module: GPU timestamp query pool unavailable; timing disabled\n");
    }

    // Two timestamps per slot: TOP_OF_PIPE at beginGpuTiming, BOTTOM_OF_PIPE
    // at endGpuTiming; the difference is the frame's GPU duration.
    commandPools_.assign(framesInFlight, VK_NULL_HANDLE);
    commands_.assign(framesInFlight, VK_NULL_HANDLE);
    const VkCommandPoolCreateInfo poolInfo{
        .sType            = VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO,
        .pNext            = nullptr,
        .flags            = VK_COMMAND_POOL_CREATE_TRANSIENT_BIT,
        .queueFamilyIndex = device.graphicsFamily(),
    };
    for (std::uint32_t index = 0; index < framesInFlight; ++index)
    {
        if (vkCreateCommandPool(vulkanDevice, &poolInfo, nullptr, &commandPools_[index]) != VK_SUCCESS)
        {
            std::fprintf(stderr, "renderer module: could not create command pool for frame slot %u\n", index);
            return false;
        }
        const VkCommandBufferAllocateInfo commandAllocate{
            .sType              = VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO,
            .pNext              = nullptr,
            .commandPool        = commandPools_[index],
            .level              = VK_COMMAND_BUFFER_LEVEL_PRIMARY,
            .commandBufferCount = 1,
        };
        if (vkAllocateCommandBuffers(vulkanDevice, &commandAllocate, &commands_[index]) != VK_SUCCESS)
        {
            std::fprintf(stderr, "renderer module: could not allocate command buffer for frame slot %u\n", index);
            return false;
        }
    }

    imageAvailable_.resize(framesInFlight, VK_NULL_HANDLE);
    inFlight_.resize(framesInFlight, VK_NULL_HANDLE);
    frameTimelineValues_.assign(framesInFlight, 0);
    const VkSemaphoreCreateInfo semaphoreInfo{
        .sType = VK_STRUCTURE_TYPE_SEMAPHORE_CREATE_INFO,
        .pNext = nullptr,
        .flags = 0,
    };

    const VkFenceCreateInfo fenceInfo{
        .sType = VK_STRUCTURE_TYPE_FENCE_CREATE_INFO,
        .pNext = nullptr,
        .flags = VK_FENCE_CREATE_SIGNALED_BIT,
    };
    for (std::uint32_t index = 0; index < framesInFlight; ++index)
    {
        if (vkCreateSemaphore(vulkanDevice, &semaphoreInfo, nullptr, &imageAvailable_[index]) != VK_SUCCESS
            || vkCreateFence(vulkanDevice, &fenceInfo, nullptr, &inFlight_[index]) != VK_SUCCESS)
        {
            std::fprintf(stderr, "renderer module: could not create synchronization objects\n");
            return false;
        }
    }
    return true;
}

void VulkanFrameScheduler::destroy()
{
    if (device_ == nullptr)
    {
        return;
    }
    const VkDevice vulkanDevice = device_->device();
    if (timestampQueries_ != VK_NULL_HANDLE)
    {
        vkDestroyQueryPool(vulkanDevice, timestampQueries_, nullptr);
        timestampQueries_ = VK_NULL_HANDLE;
    }
    gpuTimingAvailable_           = false;
    lastCompletedGpuMilliseconds_ = 0.0;
    gpuMilliseconds_.clear();
    for (VkSemaphore semaphore : imageAvailable_)
    {
        vkDestroySemaphore(vulkanDevice, semaphore, nullptr);
    }
    imageAvailable_.clear();
    for (VkFence fence : inFlight_)
    {
        vkDestroyFence(vulkanDevice, fence, nullptr);
    }
    inFlight_.clear();
    for (VkCommandPool commandPool : commandPools_)
    {
        if (commandPool != VK_NULL_HANDLE)
            vkDestroyCommandPool(vulkanDevice, commandPool, nullptr);
    }
    commandPools_.clear();
    commands_.clear();
    device_ = nullptr;
}

// Waits for the slot's previous submission (timeline value when the device
// semaphore exists, else the slot fence), converts the two harvested
// timestamps into milliseconds (masked to the timestamp's valid bits because
// counters wrap), then resets the slot's command pool for re-recording.
//
// Two timeouts, both of which matter for the frame-time tail:
//
//  * Normal retirement is capped at slotRetirementTimeoutNanoseconds (~50 ms,
//    a few frames at 60 Hz). A healthy GPU retires a slot in a few hundred
//    microseconds; the earlier one-second cap meant that when the driver
//    *did* wedge, a single frame paid a full second and destroyed the P99.
//    Frames are skipped instead, and the loop keeps pumping window events.
//  * Hardware/driver TDR recovery legitimately takes seconds, so after
//    manyConsecutiveStallLimit consecutive timeouts the wait is escalated to
//    the long cap rather than spinning through endless skipped frames. That
//    preserves the original "do not permanently skip forever" behaviour for a
//    wedged device while keeping the common case cheap.
bool VulkanFrameScheduler::waitForFrameSlot()
{
    if (device_ == nullptr || currentFrame_ >= inFlight_.size() || currentFrame_ >= commandPools_.size())
        return false;

    constexpr std::uint64_t slotRetirementTimeoutNanoseconds = 50'000'000ULL;  // 50 ms
    constexpr std::uint64_t slotRecoveryTimeoutNanoseconds   = 1'000'000'000ULL; // 1 s
    constexpr std::uint32_t manyConsecutiveStallLimit        = 20u;

    const std::uint64_t timeoutNanoseconds
        = consecutiveSlotTimeouts_ >= manyConsecutiveStallLimit ? slotRecoveryTimeoutNanoseconds
                                                                : slotRetirementTimeoutNanoseconds;
    const auto logStall = [&]()
    {
        const auto now     = std::chrono::steady_clock::now();
        const auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(now - lastSlotStallLog_).count();
        if (lastSlotStallLog_.time_since_epoch().count() == 0 || elapsed >= 5000)
        {
            std::fprintf(stderr,
                "renderer module: frame slot %u did not retire within %.1f ms (the GPU or driver is slow or "
                "overloaded); skipping frames until it completes\n",
                currentFrame_,
                static_cast<double>(timeoutNanoseconds) / 1.0e6);
            lastSlotStallLog_ = now;
        }
    };

    bool retired = false;
    if (device_->timelineSemaphore() != VK_NULL_HANDLE && currentFrame_ < frameTimelineValues_.size())
    {
        const std::uint64_t wv = frameTimelineValues_[currentFrame_];
        if (wv == 0 || device_->waitTimelineFor(wv, timeoutNanoseconds))
            retired = true;
        else
            logStall();
    }
    else
    {
        if (vkWaitForFences(device_->device(), 1, &inFlight_[currentFrame_], VK_TRUE, timeoutNanoseconds)
            == VK_SUCCESS)
            retired = true;
        else
            logStall();
    }
    if (!retired)
    {
        // Escalation state: once the driver has failed to retire a slot this
        // many frames running, the next wait uses the long recovery cap so a
        // genuinely wedged device still resolves instead of skipping forever.
        if (consecutiveSlotTimeouts_ < UINT32_MAX)
            ++consecutiveSlotTimeouts_;
        return false;
    }
    consecutiveSlotTimeouts_ = 0;
    if (gpuTimingAvailable_ && timestampQueries_ != VK_NULL_HANDLE)
    {
        std::array<std::uint64_t, 2> timestamps{};
        const VkResult               result = vkGetQueryPoolResults(device_->device(),
            timestampQueries_,
            currentFrame_ * 2u,
            2u,
            sizeof(timestamps),
            timestamps.data(),
            sizeof(std::uint64_t),
            VK_QUERY_RESULT_64_BIT);
        if (result == VK_SUCCESS)
        {
            // Mask each counter to the timestamp's valid bits BEFORE the
            // delta: the spec leaves the bits outside timestampValidBits
            // undefined in the returned value, so subtracting the raw reads
            // could mix two different undefined upper halves. Masked values
            // wrap cleanly - the counter cycles through 2^validBits, so an
            // end below start is a wrap and adding the cycle length makes
            // the delta exact.
            std::uint64_t start = timestamps[0];
            std::uint64_t end   = timestamps[1];
            if (timestampValidBits_ < 64u)
            {
                const std::uint64_t cycle = std::uint64_t{1} << timestampValidBits_;
                const std::uint64_t mask  = cycle - 1u;
                start &= mask;
                end &= mask;
                if (end < start)
                    end += cycle;
            }
            const std::uint64_t elapsed = end - start;
            gpuMilliseconds_[currentFrame_]
                = static_cast<double>(elapsed) * static_cast<double>(timestampPeriodNanoseconds_) / 1'000'000.0;
            lastCompletedGpuMilliseconds_ = gpuMilliseconds_[currentFrame_];
        }
    }

    if (vkResetCommandPool(device_->device(), commandPools_[currentFrame_], 0) != VK_SUCCESS)
    {
        std::fprintf(stderr, "renderer module: could not reset command pool for frame slot %u\n", currentFrame_);
        return false;
    }
    return true;
}

// One bounded wait for a specific slot's previous submission (see the header
// for why it exists next to waitForFrameSlot). Shares the escalation state
// and the caps so a wedged driver behaves the same on both paths.
bool VulkanFrameScheduler::waitForSlotRetirement(std::uint32_t slot)
{
    if (device_ == nullptr || slot >= inFlight_.size())
        return false;

    constexpr std::uint64_t slotRetirementTimeoutNanoseconds = 50'000'000ULL;   // 50 ms
    constexpr std::uint64_t slotRecoveryTimeoutNanoseconds   = 1'000'000'000ULL; // 1 s
    constexpr std::uint32_t manyConsecutiveStallLimit        = 20u;

    const std::uint64_t timeoutNanoseconds
        = consecutiveSlotTimeouts_ >= manyConsecutiveStallLimit ? slotRecoveryTimeoutNanoseconds
                                                                : slotRetirementTimeoutNanoseconds;
    bool retired = false;
    if (device_->timelineSemaphore() != VK_NULL_HANDLE && slot < frameTimelineValues_.size())
    {
        const std::uint64_t waitValue = frameTimelineValues_[slot];
        if (waitValue == 0 || device_->waitTimelineFor(waitValue, timeoutNanoseconds))
            retired = true;
    }
    else
    {
        if (vkWaitForFences(device_->device(), 1, &inFlight_[slot], VK_TRUE, timeoutNanoseconds) == VK_SUCCESS)
            retired = true;
    }
    if (!retired)
    {
        if (consecutiveSlotTimeouts_ < UINT32_MAX)
            ++consecutiveSlotTimeouts_;
        return false;
    }
    consecutiveSlotTimeouts_ = 0;
    return true;
}

void VulkanFrameScheduler::beginGpuTiming()
{
    if (!gpuTimingAvailable_ || timestampQueries_ == VK_NULL_HANDLE)
        return;
    const VkCommandBuffer command    = commandBuffer();
    const std::uint32_t   firstQuery = currentFrame_ * 2u;
    vkCmdResetQueryPool(command, timestampQueries_, firstQuery, 2u);
    vkCmdWriteTimestamp(command, VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT, timestampQueries_, firstQuery);
}

void VulkanFrameScheduler::endGpuTiming()
{
    if (!gpuTimingAvailable_ || timestampQueries_ == VK_NULL_HANDLE)
        return;
    vkCmdWriteTimestamp(
        commandBuffer(), VK_PIPELINE_STAGE_BOTTOM_OF_PIPE_BIT, timestampQueries_, currentFrame_ * 2u + 1u);
}

void VulkanFrameScheduler::resetFrameSlotFence()
{
    vkResetFences(device_->device(), 1, &inFlight_[currentFrame_]);
}

void VulkanFrameScheduler::rotate()
{
    currentFrame_ = (currentFrame_ + 1) % framesInFlight();
}

void VulkanFrameScheduler::resetImageAvailableSemaphore()
{
    if (device_ == nullptr || currentFrame_ >= imageAvailable_.size())
        return;
    const VkDevice vulkanDevice = device_->device();
    // A null handle only occurs after a failed recreation, and retrying the
    // recreation is the caller's recovery path; destroying a null handle
    // would be invalid usage on that retry.
    if (imageAvailable_[currentFrame_] != VK_NULL_HANDLE)
    {
        vkDestroySemaphore(vulkanDevice, imageAvailable_[currentFrame_], nullptr);
    }
    const VkSemaphoreCreateInfo semaphoreInfo{
        .sType = VK_STRUCTURE_TYPE_SEMAPHORE_CREATE_INFO,
        .pNext = nullptr,
        .flags = 0,
    };
    if (vkCreateSemaphore(vulkanDevice, &semaphoreInfo, nullptr, &imageAvailable_[currentFrame_]) != VK_SUCCESS)
    {
        std::fprintf(stderr,
            "renderer module: could not recreate frame slot %u's acquire semaphore; the slot must not acquire "
            "again this run\n",
            currentFrame_);
        imageAvailable_[currentFrame_] = VK_NULL_HANDLE;
    }
}

// One fence wait per slot; used at destruction so teardown cannot race the
// GPU. The timeline path proves the same retirement through the per-slot
// timeline values instead: its submissions signal the timeline semaphore
// alone, so the slot fences sit at their initial signaled state and a fence
// wait would return immediately while work is still in flight (and a reset
// would never be re-signaled).
void VulkanFrameScheduler::waitForAll()
{
    if (device_ == nullptr)
    {
        return;
    }
    if (device_->timelineSemaphore() != VK_NULL_HANDLE)
    {
        for (std::size_t slot = 0; slot < frameTimelineValues_.size(); ++slot)
        {
            const std::uint64_t waitValue = frameTimelineValues_[slot];
            if (waitValue != 0)
            {
                device_->waitTimelineFor(waitValue, UINT64_MAX);
            }
        }
        return;
    }
    for (VkFence fence : inFlight_)
    {
        if (fence != VK_NULL_HANDLE)
        {
            vkWaitForFences(device_->device(), 1, &fence, VK_TRUE, UINT64_MAX);
        }
    }
}

} // namespace renderer
} // namespace engine

#endif
