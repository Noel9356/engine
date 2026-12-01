// Vulkan renderer backend: owns the device context, pipeline, frame scheduler,
// resources, and swapchain, and implements RenderBackend on top of them. The
// class body only exists when ENGINE_RENDERER_BACKEND_VULKAN is defined (set by
// CMakeLists.txt when Vulkan headers/loader were found); without it the
// backend is compiled out and renderer.cpp never constructs one.

#pragma once

#if defined(ENGINE_RENDERER_BACKEND_VULKAN)

#include <engine/direct_lighting/capabilities.hpp>
#include <engine/pbr/capabilities.hpp>
#include <engine/renderer/capabilities.hpp>
#include <engine/renderer/device_profile.hpp>
#include <engine/renderer/material.hpp>
#include <engine/renderer/mesh.hpp>
#include <engine/window/capabilities.hpp>
#include "render_backend.hpp"
#include "render_shared.hpp"

#include "vulkan_device.hpp"
#include "vulkan_frames.hpp"
#include "vulkan_pipeline.hpp"
#include "vulkan_resources.hpp"
#include "vulkan_swapchain.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <glm/ext/vector_float4.hpp>
#include <memory>
#include <string>
#include <vector>
#include <vulkan/vulkan.h>
#include <vulkan/vulkan_core.h>

namespace engine
{
namespace renderer
{

// Frames in flight used when the caller passes 0; mirrors the documented
// [renderer] max_frames_in_flight default so a default-constructed backend
// and a default-configured renderer agree.
inline constexpr std::uint32_t defaultMaxFramesInFlight = 3;

// One Vulkan renderer == one window surface. create() is the factory used by
// renderer.cpp; it runs the full device/swapchain/pipeline bring-up and returns
// null (with *error set) on any failure. All entry points are main-thread
// only; GPU sync is handled internally (fences per frame slot or the device
// timeline semaphore when available).
class VulkanBackend final : public RenderBackend
{
public:
    static std::unique_ptr<RenderBackend> create(window::WindowHandle surface, bool vsync, bool validation,
        std::uint32_t framesInFlight, std::uint32_t maxPendingUploads, std::uint32_t memoryBudgetUpdateIntervalFrames,
        DevicePreference devicePreference, bool frustumCullingEnabled, bool backFaceCullingEnabled,
        bool gpuTimestampsEnabled, std::uint32_t instanceStreamMegabytes, bool textureMipmapsEnabled,
        float anisotropyLevel, std::uint32_t msaaSamples, bool srgbOutput,
        std::uint32_t maximumTextures, std::uint32_t maximumMaterialSets, std::size_t pipelineCacheMaxBytes,
        std::uint32_t stagingBlockMegabytes, std::uint32_t stagingPoolMegabytes, std::uint32_t swapchainExtraImages,
        std::uint32_t materialExtensionBlocks, std::uint32_t acquireTimeoutMilliseconds,
        window::VulkanSurfaceCapability *vulkanSurface, RenderError *error,
        SwapchainPresentMode presentMode = SwapchainPresentMode::Auto);

    ~VulkanBackend() override;

    const char *name() const override
    {
        return "vulkan";
    }

    window::WindowHandle surface() const override
    {
        return surfaceHandle_;
    }

    DeviceClass deviceClass() const override
    {
        return device_->deviceClass();
    }

    const char *deviceName() const override
    {
        return device_->renderer().c_str();
    }
    DeviceProfile deviceProfile() const override
    {
        return device_->profile();
    }

    void setViewport(std::uint32_t width, std::uint32_t height) override;
    void setCamera(const CameraMatrices &newCamera) override;
    void setEnvironment(const pbr::PbrEnvironment &environment) override;
    void setDirectLights(const direct_lighting::DirectLight *lights, std::uint32_t count) override;
    void setProbeGrid(const ProbeGrid &grid) override;
    // The reflection_field field composite runs in the software rasterizer
    // (see docs/backends.md); this side keeps the interface complete and the
    // snapshot counts zero so renderer.cpp's version polling stays uniform.
    void setReflectionField(const ReflectionField &field) override;
    // The radiance_cache gather field composite also runs in the software
    // rasterizer (same scope note); the Vulkan ambient keeps the probe-grid
    // hook while the interface stays complete for the version polling.
    void setGatherField(const GatherField &field) override;

    void beginFrame(const FrameParameters &frame) override;
    void drawMesh(MeshHandle mesh, const float *modelMatrix, const MeshMaterial &material) override;
    void drawMeshInstances(MeshHandle mesh, const float *modelMatrices, std::uint32_t instanceCount,
        const MeshMaterial &material) override;
    void drawFur(MeshHandle mesh, const float *modelMatrix, const MeshMaterial &material,
        const FurLayerParams &params) override;
    void drawFurInstances(MeshHandle mesh, const float *modelMatrices, std::uint32_t instanceCount,
        const MeshMaterial &material, const FurLayerParams &params) override;
    void drawOverlay(const OverlayDrawData &data) override;
    void endFrame() override;

    bool createMesh(MeshHandle id, const MeshDescription &description, RenderError *error) override;
    void destroyMesh(MeshHandle mesh) override;
    bool updateMeshVertices(MeshHandle mesh, const void *vertices, std::uint32_t vertexCount, RenderError *error) override;

    bool createTexture(TextureHandle id, const TextureDescription &description, RenderError *error) override;
    bool createBlockTexture(TextureHandle id, const BlockTextureDescription &description, RenderError *error) override;
    [[nodiscard]] BlockTextureFormatSupport blockFormatSupport() const override;
    void destroyTexture(TextureHandle texture) override;

    FrameStatistics statistics() const override
    {
        FrameStatistics result = statistics_;
        if (frames_ != nullptr)
        {
            result.gpuTimingAvailable   = frames_->gpuTimingAvailable();
            result.gpuFrameMilliseconds = frames_->gpuMilliseconds();
        }
        // GPU-memory-budget feedback (candidate 12): publish the tracker's
        // last sample and pressure state; zeros when the budget extension
        // is unavailable. The tracker is updated by the periodic refresh,
        // never on this path.
        const MemoryBudgetTracker &tracker = device_->memoryBudgetTracker();
        result.deviceLocalBudgetBytes     = tracker.lastBudgetBytes();
        result.deviceLocalUsageBytes      = tracker.lastUsageBytes();
        result.deviceLocalMemoryPressure  = tracker.hasBudgetSample() && tracker.inPressure();
        return result;
    }

    // A FIFO swapchain blocks in vkQueuePresentKHR until the next vblank, so
    // the loop is already paced to the display refresh. Mailbox and
    // immediate present return without waiting on the display, so they do
    // not pace anything.
    [[nodiscard]] bool waitsForPresentation() const override
    {
        return swapchain_ != nullptr && swapchain_->chosenPresentMode() == VK_PRESENT_MODE_FIFO_KHR;
    }

    bool infoStrings(RendererInfoStrings *outInfo) const;
    bool nativeHandles(VulkanDeviceHandles *outHandles) const;
    // Both share the deferred readback pipeline (see the PendingExport
    // comment): the copy runs at the next endFrame and the file is written
    // once the copy provably completed. exportFramePng writes an 8-bit
    // truecolor PNG (the default screenshot format), exportFramePpm the
    // legacy binary P6 PPM.
    bool exportFramePng(const char *filePath, RenderError *error);
    bool exportFramePpm(const char *filePath, RenderError *error);

    // Attaches the shared profiler here and forwards it to the device
    // context, whose upload queue records its oldest-fence and drain waits.
    void setProfiler(engine::PerformanceProfiler *profiler) override
    {
        RenderBackend::setProfiler(profiler);
        if (device_ != nullptr)
            device_->setProfiler(profiler);
    }

private:
    VulkanBackend() = default;

    void waitForDeviceQuiet(); // vkDeviceWaitIdle + drain frame fences + finish uploads

    // Skip-path recovery for a frame that acquired an image but never
    // submitted (image-fence timeout, command-buffer begin failure, submit
    // failure): replaces the stranded acquire semaphore and re-arms the slot
    // fence with an empty submission when beginFrame had already reset it.
    void abandonAcquiredImage(bool slotFenceWasReset);

    // One minimal real frame submitted at the end of create(), on the creator
    // thread, so driver-side deferred pipeline compilation (and every other
    // first-submit cost) completes while the application still pumps the OS
    // window around createRenderer. Best effort: failures log and continue.
    void warmUpPipelines();

    // Per-frame overlay scratch: host-visible vertex/index buffers that grow
    // geometrically; one pair per frame in flight.
    bool ensureOverlayBuffers(std::uint32_t frameIndex, VkDeviceSize vertexBytes, VkDeviceSize indexBytes);
    void destroyOverlayBuffers() noexcept;

    // Frees the overlay buffers a growth step retired on this slot; called
    // from beginFrame once the slot's fence proves the referencing commands
    // complete.
    void retireOverlayBuffers(std::uint32_t frameIndex);

    // Frustum-culls and streams the instance matrices into this frame slot's
    // ring buffer. The mesh's bounding-sphere data rides along as values (the
    // VulkanMesh record is private to VulkanResources). Returns the visible
    // count and the ring offset the run was written at; *outOverflow reports
    // matrices that did not fit (or failed to flush) so the caller can fall
    // back to per-instance draws. Shared by drawMeshInstances and
    // drawFurInstances.
    std::uint32_t streamInstanceMatrices(bool boundsValid, float boundsRadius, const float *boundsCenter,
        std::uint32_t indexCount, const float *modelMatrices, std::uint32_t instanceCount, VkDeviceSize *outOffset,
        bool *outOverflow);

    // Per-frame instance-matrix streams (see drawMeshInstances); halves the
    // requested capacity and retries when allocation fails.
    bool createInstanceBuffers();
    void destroyInstanceBuffers() noexcept;

    window::WindowHandle surfaceHandle_ = 0;

    std::uint32_t framesInFlight_                   = defaultMaxFramesInFlight;
    std::uint32_t memoryBudgetUpdateIntervalFrames_ = 120;

    std::unique_ptr<VulkanDeviceContext>  device_;
    std::unique_ptr<VulkanPipeline>       pipeline_;
    std::unique_ptr<VulkanFrameScheduler> frames_;
    std::unique_ptr<VulkanResources>      resources_;
    std::unique_ptr<VulkanSwapchain>      swapchain_;

    struct OverlayBuffer
    {
        VkBuffer      vertexBuffer     = VK_NULL_HANDLE;
        VmaAllocation vertexAllocation = nullptr;
        void         *vertexMapping    = nullptr; // persistently mapped host memory
        VkDeviceSize  vertexCapacity   = 0;       // bytes
        VkBuffer      indexBuffer      = VK_NULL_HANDLE;
        VmaAllocation indexAllocation  = nullptr;
        void         *indexMapping     = nullptr;
        VkDeviceSize  indexCapacity    = 0; // bytes
        // Bump-allocate cursors: drawOverlay can run several times per frame,
        // and each call's vertex/index data appends after the previous
        // calls' ranges instead of overwriting them at offset 0 - an earlier
        // call's recorded draws bind the buffer at its own base offset and
        // keep reading its own data at submit. Reset at the slot's
        // beginFrame, after the fence wait proves those draws complete (the
        // instance ring's per-frame cursor is the same lifecycle).
        VkDeviceSize  vertexCursor     = 0; // bytes consumed this frame slot
        VkDeviceSize  indexCursor      = 0; // bytes consumed this frame slot
        // Buffers a mid-frame growth step replaced (a later call's appended
        // data can outgrow the capacity an earlier call's recorded commands
        // already bind). Destroyed at the slot's next beginFrame, after the
        // fence wait proves those commands complete - the dynamic-mesh
        // staging path's retired list is the same pattern.
        struct RetiredBuffer
        {
            VkBuffer      buffer     = VK_NULL_HANDLE;
            VmaAllocation allocation = nullptr;
        };
        std::vector<RetiredBuffer> retired;
    };
    std::vector<OverlayBuffer> overlayBuffers_; // one entry per frame in flight

    // Ring of host-visible buffers instance matrices are streamed through;
    // cursor resets to one identity matrix at the start of each frame (slot
    // 0 is reserved so non-instanced draws can bind offset 0).
    struct InstanceBuffer
    {
        VkBuffer      buffer     = VK_NULL_HANDLE;
        VmaAllocation allocation = nullptr;
        void         *mapping    = nullptr;
        VkDeviceSize  capacity   = 0; // bytes
        VkDeviceSize  cursor     = 0; // write offset for the next batch, bytes
    };
    VkDeviceSize                instanceBufferCapacity_ = 4ull * 1024ull * 1024ull;
    std::vector<InstanceBuffer> instanceBuffers_; // one entry per frame in flight

    // Dynamic-geometry staging (the cloth path): per-frame-slot host-visible
    // transfer buffers the updateMeshVertices path streams new vertex data
    // through, mirroring the instance ring's slot lifecycle - a slot's
    // buffer is only reused after that slot's fence retires, so a copy
    // recorded into one slot's command buffer can never race a later
    // overwrite. Buffers replaced by a growth step stay alive on the
    // retired list until the slot's next beginFrame (its recorded copies are
    // provably complete by then). Updates that arrive between frames park in
    // pendingMeshUpdates_ (full copies, the borrowed source is consumed
    // before this returns) and flush at the start of the next beginFrame.
    struct DynamicMeshStaging
    {
        VkBuffer      buffer     = VK_NULL_HANDLE;
        VmaAllocation allocation = nullptr;
        void         *mapping    = nullptr; // persistently mapped host memory
        VkDeviceSize  capacity   = 0;       // bytes
        VkDeviceSize  cursor     = 0;       // write offset for the next update, bytes
        struct RetiredBuffer
        {
            VkBuffer      buffer     = VK_NULL_HANDLE;
            VmaAllocation allocation = nullptr;
        };
        std::vector<RetiredBuffer> retired; // replaced buffers awaiting their slot's retirement
    };
    struct PendingMeshUpdate
    {
        MeshHandle                mesh       = invalidMesh;
        std::uint32_t             vertexCount = 0;
        std::vector<std::uint8_t> data; // canonical interleaved vertex stream
    };
    std::vector<DynamicMeshStaging> dynamicMeshStaging_; // one entry per frame in flight
    std::vector<PendingMeshUpdate>  pendingMeshUpdates_; // updates that arrived between frames

    bool ensureDynamicMeshStaging(std::uint32_t frameIndex, VkDeviceSize bytes);
    void destroyDynamicMeshStaging() noexcept;
    // The frame slot a deferred destroy queues on: the recording slot
    // mid-frame, the just-submitted slot between frames (see the .cpp for
    // why the scheduler's current slot is one retirement too early there).
    std::uint32_t deferredDestroySlot() const;
    // Copies the update into the frame slot's staging buffer and records the
    // device copy plus the transfer->vertex-input barrier into the frame's
    // command buffer, so the draw that consumes the mesh sees the new data.
    // Transfer commands are illegal inside a render pass instance (legacy or
    // dynamic rendering scope alike), so the recording suspends the scope
    // first and resumes it with LOAD operations afterwards.
    bool recordDynamicMeshUpdate(MeshHandle mesh, const void *vertices, std::uint32_t vertexCount, RenderError *error);
    // Ends the frame's active render pass / rendering scope (for a transfer
    // between the frame's draws) - the pair of vkCmdEndRenderPass / vkCmd
    // EndRendering the frame path uses in endFrame.
    void suspendDrawingScope(VkCommandBuffer command);
    // Re-begins the drawing scope after suspendDrawingScope with LOAD
    // operations (the frame's already-drawn contents survive), then rebinds
    // the mesh pipeline, viewport/scissor, set-0 descriptors and resets the
    // binding caches exactly as beginFrame does: the scope boundary
    // invalidates every cached binding.
    void resumeDrawingScope(VkCommandBuffer command);
    void flushPendingMeshUpdates();
    void retireDynamicMeshStaging(std::uint32_t frameIndex); // frees buffers replaced last time the slot ran

    bool frameActive_ = false; // true between a successful beginFrame and endFrame; draw calls check it
    // True only while the frame's render pass / rendering scope is actually
    // open on the recording command buffer: beginFrame opens it after the
    // parked between-frames mesh updates flush (their copies record before
    // the pass, where no suspension is needed), endFrame closes it, and the
    // mid-frame update path suspends and resumes around its transfer. The
    // suspend/resume pair keys off this flag so a flush that runs before the
    // scope opens cannot record a scope end with no scope begun.
    bool drawingScopeActive_ = false;

    // Bind-state caches so repeated draws skip redundant vkCmd* calls.
    // lastBoundPipeline_ tracks which of the backend's graphics pipelines
    // is current (mesh vs fur): the fur path binds the alpha-blended fur
    // pipeline and every mesh draw binds the mesh pipeline back, pushing its
    // constants again (the two layouts have different push constant sizes,
    // so a pipeline switch invalidates the push cache). Within the mesh
    // pipeline, lastMeshDepthWrite_ / lastMeshTwoSided_ / lastMeshTransparent_
    // track the depth-write, two-sided and transparent variants so materials
    // toggle between the twins without rebinding while the flags hold
    // steady.
    enum class BoundPipeline : std::uint8_t
    {
        Mesh,
        Fur,
        Overlay
    };
    bool            hasLastPushConstants_ = false;
    PushConstants   lastPushConstants_{};
    FurPushConstants lastFurPushConstants_{};
    bool            hasLastFurPushConstants_    = false;
    BoundPipeline   lastBoundPipeline_          = BoundPipeline::Mesh;
    bool            lastMeshDepthWrite_         = true;
    bool            lastMeshTwoSided_           = false;
    bool            lastMeshCwWinding_          = false;
    bool            lastMeshTransparent_        = false;
    MeshHandle      lastBoundMesh_              = invalidMesh;
    VkDescriptorSet lastBoundMaterialSet_       = VK_NULL_HANDLE;
    // The frame's currently bound material-extension dynamic offset (set 2);
    // 0xFFFFFFFF = nothing bound yet this frame.
    std::uint32_t   lastMaterialExtensionOffset_ = 0xFFFFFFFFu;
    VkDeviceSize    lastBoundInstanceOffset_    = 0;
    bool            hasLastBoundInstanceBuffer_ = false;

    std::uint32_t currentImageIndex_ = 0; // swapchain image acquired this frame

    CameraMatrices           camera_{};
    bool                     cameraInitialized_     = false;
    bool                     frustumCullingEnabled_ = true;
    std::array<glm::vec4, 4> frustumPlanes_{}; // left/right/top/bottom, world space, unit normal

    pbr::PbrEnvironment environment_{};

    // Lights packed into the std140 layout the fragment shader expects.
    std::array<DirectLightUniformData, direct_lighting::maxDirectLights> packedDirectLights_{};
    std::uint32_t                                                        directLightCount_ = 0;

    // radiance_cache probe-grid hook: the std140 header rides the frame uniform,
    // the SH2 records are packed std430 (8 vec4 per probe) into a scratch
    // buffer and streamed to the per-slot probe storage by setProbeGrid.
    ProbeGridUniformData packedProbeGrid_{};
    std::uint64_t        probeGridRevision_    = 0;
    bool                 probeGridDirty_       = false;
    std::vector<float>   packedProbeRecords_{}; // probeGridRecordFloats floats per probe

    // reflection_field hook: setReflectionField copies the borrowed snapshot
    // into pendingReflectionField_ and bumps pendingFieldRevision_ (the copy
    // happens between frames, while previous frames may still be executing,
    // so the per-slot staging write must wait for the recording slot to
    // retire inside beginFrame). fieldViewProjection_ / fieldMeta_ ride the
    // frame uniform; the per-slot RGBA32F images live in VulkanResources.
    std::vector<float>    pendingReflectionField_{};
    std::uint32_t         pendingFieldWidth_    = 0;
    std::uint32_t         pendingFieldHeight_   = 0;
    float                 pendingFieldMaxRoughness_ = 0.0f;
    glm::mat4             fieldViewProjection_{};
    std::uint64_t         pendingFieldRevision_ = 0;
    bool                  fieldUniformHeaderValid_ = false;

    FrameUniformData cachedFrameUniform_{}; // rebuilt only when inputs change (frameUniformDirty_)
    std::uint64_t    frameUniformRevision_ = 0;
    bool             frameUniformDirty_    = true;

    std::uint32_t viewportWidth_  = 0;
    std::uint32_t viewportHeight_ = 0;

    FrameStatistics statistics_{};

    bool        exportRequested_ = false; // a screenshot export was requested; the copy runs at the next endFrame
    std::string exportPath_;
    bool        exportPng_ = false; // requested file format: PNG (true) or P6 PPM (false)

    // Deferred screenshot export (P99 hybrid round, H2 - asynchronous
    // readback): the frame's copy is recorded into the frame command buffer
    // and lands in the shared readback buffer at submit; the file write is
    // deferred until the copy provably completed, so submit -> present is
    // never stalled by a readback wait. The copy provably completed once its
    // frame slot retires (the slot's fence/timeline wait in waitForFrameSlot),
    // so the common path completes at the next beginFrame of the same slot
    // with no wait at all; explicit flushes (a new export request, swapchain
    // recreation, shutdown) wait the recording slot's fence precisely. At
    // most one export is outstanding because the readback buffer is shared.
    struct PendingExport
    {
        bool          active        = false;
        std::string   path;
        std::uint32_t frameSlot     = 0; // slot whose fence retires the copy
        std::uint32_t width         = 0; // pixel geometry captured at copy time
        std::uint32_t height        = 0;
        bool          bgra          = false;
        bool          png           = false; // requested file format
        std::uint64_t timelineValue = 0; // device timeline value, when used
    };
    PendingExport pendingExportResult_{};
    void          completePendingExportIfReady();
    void          flushPendingExport(bool allowBlocking);

    // Resource destruction is deferred to a later frame slot so GPU work
    // referencing the object has finished (queued per frame in flight).
    struct DeferredDestroy
    {
        MeshHandle    mesh    = invalidMesh;
        TextureHandle texture = invalidTexture;
    };
    std::vector<std::vector<DeferredDestroy>> deferredDestroys_;
    void                                      drainDeferredDestroys(std::uint32_t frameIndex);

    VkSampleCountFlagBits msaaSamples_ = VK_SAMPLE_COUNT_1_BIT; // clamped to device-supported counts

    bool  srgbOutput_      = false;
    float anisotropyLevel_ = 1.0f;

};

} // namespace renderer
} // namespace engine

#endif

