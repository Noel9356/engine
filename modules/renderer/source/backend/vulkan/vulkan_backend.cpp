

// Vulkan backend implementation: frame lifecycle and command recording.
//
// beginFrame waits for a frame slot, recreates the swapchain when needed,
// flushes the cached frame uniform, and opens the render pass; the draw
// functions record with bind-state caching (push constants, material set,
// vertex buffers); endFrame ends the pass, optionally copies the frame into
// the readback buffer, submits (with per-slot fence or timeline semaphore),
// presents, and rotates the slot. Mesh/texture destruction is deferred one
// frame slot so GPU work referencing the objects retires first.

#if defined(ENGINE_RENDERER_BACKEND_VULKAN)

#include <engine/direct_lighting/capabilities.hpp>
#include <engine/pbr/capabilities.hpp>
#include <engine/reflection_field/capabilities.hpp>
#include <engine/renderer/capabilities.hpp>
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

#include <glm/ext/matrix_float4x4.hpp>
#include <glm/ext/vector_float3.hpp>
#include <glm/ext/vector_float4.hpp>
#include <glm/geometric.hpp>
#include <glm/gtc/type_ptr.hpp>
#include <vulkan/vulkan_core.h>

#if defined(_WIN32)
    #define VK_USE_PLATFORM_WIN32_KHR
#elif defined(__linux__)
    #define VK_USE_PLATFORM_XLIB_KHR
#endif

#include "vulkan_backend.hpp"

#undef None

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <limits>
#include <memory>
#include <mutex>
#include <thread>

namespace engine
{
namespace renderer
{

namespace
{

// Post-projection matrix mapping OpenGL-convention camera matrices onto
// Vulkan clip space: flip Y and remap Z from [-1,1] to [0,1].
constexpr glm::mat4 vulkanClipFixup(
    glm::vec4(1.0f, 0.0f, 0.0f, 0.0f), glm::vec4(0.0f, -1.0f, 0.0f, 0.0f),
    glm::vec4(0.0f, 0.0f, 0.5f, 0.0f), glm::vec4(0.0f, 0.0f, 0.5f, 1.0f)
);

bool sameEnvironment(const pbr::PbrEnvironment &left, const pbr::PbrEnvironment &right)
{
    return std::memcmp(left.sun.direction, right.sun.direction, sizeof(left.sun.direction)) == 0
        && std::memcmp(left.sun.color, right.sun.color, sizeof(left.sun.color)) == 0
        && left.sun.intensity == right.sun.intensity && left.sun.enabled == right.sun.enabled
        && std::memcmp(left.ambient.skyColor, right.ambient.skyColor, sizeof(left.ambient.skyColor)) == 0
        && std::memcmp(left.ambient.groundColor, right.ambient.groundColor, sizeof(left.ambient.groundColor)) == 0
        && left.ambient.intensity == right.ambient.intensity && left.exposure == right.exposure
        && left.toneMapping == right.toneMapping;
}

bool sameProbeGrid(const ProbeGrid &grid, const ProbeGridUniformData &packed,
    const std::vector<float> &packedRecords)
{
    if (!grid.valid())
    {
        return packed.level1Meta[3] == 0.0f && packedRecords.empty();
    }
    const radiance_cache::RadianceProbeHeader &header = grid.header;
    if (packed.centerSpacing[0] != header.gridCenter[0] || packed.centerSpacing[1] != header.gridCenter[1]
        || packed.centerSpacing[2] != header.gridCenter[2] || packed.centerSpacing[3] != header.level0Spacing
        || packed.level0Meta[0] != static_cast<float>(header.level0Dimensions[0])
        || packed.level0Meta[1] != static_cast<float>(header.level0Dimensions[1])
        || packed.level0Meta[2] != static_cast<float>(header.level0Dimensions[2])
        || packed.level0Meta[3] != header.level1Spacing || packed.level1Meta[3] != 1.0f
        || packed.countMeta[0] != static_cast<float>(grid.probeCount)
        || packed.countMeta[1] != static_cast<float>(header.directionResolution)
        || packed.countMeta[2] != static_cast<float>(header.level0ProbeOffset)
        || packed.countMeta[3] != static_cast<float>(header.level1ProbeOffset)
        || packedRecords.size() != static_cast<std::size_t>(grid.probeCount) * probeGridRecordFloats)
    {
        return false;
    }
    for (std::uint32_t index = 0; index < grid.probeCount; ++index)
    {
        const radiance_cache::RadianceProbe &probe = grid.probes[index];
        const float                   *record = packedRecords.data() + static_cast<std::size_t>(index) * probeGridRecordFloats;
        if (record[0] != probe.position[0] || record[1] != probe.position[1] || record[2] != probe.position[2]
            || record[3] != probe.validity)
        {
            return false;
        }
        for (std::uint32_t coefficient = 0; coefficient < 27; ++coefficient)
        {
            if (record[4 + coefficient] != probe.sh2[coefficient / 3][coefficient % 3])
            {
                return false;
            }
        }
    }
    return true;
}

bool sameDirectLights(const direct_lighting::DirectLight *lights, std::uint32_t count,
    const std::array<DirectLightUniformData, direct_lighting::maxDirectLights> &packed, std::uint32_t packedCount)
{
    if (count != packedCount)
    {
        return false;
    }
    for (std::uint32_t index = 0; index < count; ++index)
    {
        const direct_lighting::DirectLightDescription &source = lights[index].description;
        const DirectLightUniformData                  &target = packed[index];
        if (source.position[0] != target.positionType[0] || source.position[1] != target.positionType[1]
            || source.position[2] != target.positionType[2]
            || static_cast<float>(source.type) != target.positionType[3]
            || source.direction[0] != target.directionRange[0] || source.direction[1] != target.directionRange[1]
            || source.direction[2] != target.directionRange[2] || source.range != target.directionRange[3]
            || source.color[0] != target.colorIntensity[0] || source.color[1] != target.colorIntensity[1]
            || source.color[2] != target.colorIntensity[2] || source.intensity != target.colorIntensity[3])
        {
            return false;
        }
        if (source.type == direct_lighting::DirectLightType::Spot)
        {
            if (std::cos(source.innerConeRadians) != target.spotParameters[0]
                || std::cos(source.outerConeRadians) != target.spotParameters[1])
            {
                return false;
            }
        }
        else if (target.spotParameters[0] != 1.0f || target.spotParameters[1] != -1.0f)
        {
            return false;
        }
    }
    return true;
}

// Builds the std140 frame uniform: view-projection (with the Vulkan fixup),
// camera position, sun/ambient/exposure/tone-mapper, the packed light
// array with its active count, the radiance_cache probe-grid header, and
// the reflection_field header (the field's own GL-convention camera, kept
// unmodified so the shader projects through it exactly like the CPU's
// sampleReflectionField).
FrameUniformData makeFrameUniform(const CameraMatrices &camera, const pbr::PbrEnvironment &environment,
    const DirectLightUniformData *packedLights, std::uint32_t lightCount, const ProbeGridUniformData &probeGrid,
    const glm::mat4 *fieldViewProjection, float fieldMaxRoughness, bool fieldActive)
{
    FrameUniformData data;
    const glm::mat4  viewProj = vulkanClipFixup * glm::make_mat4(camera.projection) * glm::make_mat4(camera.view);
    std::memcpy(data.viewProj, glm::value_ptr(viewProj), sizeof(data.viewProj));

    data.cameraPos[0] = camera.position[0];
    data.cameraPos[1] = camera.position[1];
    data.cameraPos[2] = camera.position[2];
    data.cameraPos[3] = 1.0f;

    data.sunDirection[0] = environment.sun.direction[0];
    data.sunDirection[1] = environment.sun.direction[1];
    data.sunDirection[2] = environment.sun.direction[2];
    data.sunDirection[3] = environment.sun.enabled ? 1.0f : 0.0f;

    data.sunColor[0] = environment.sun.color[0];
    data.sunColor[1] = environment.sun.color[1];
    data.sunColor[2] = environment.sun.color[2];
    data.sunColor[3] = environment.sun.intensity;

    data.ambientSky[0] = environment.ambient.skyColor[0];
    data.ambientSky[1] = environment.ambient.skyColor[1];
    data.ambientSky[2] = environment.ambient.skyColor[2];
    data.ambientSky[3] = environment.ambient.intensity;

    data.ambientGround[0] = environment.ambient.groundColor[0];
    data.ambientGround[1] = environment.ambient.groundColor[1];
    data.ambientGround[2] = environment.ambient.groundColor[2];
    data.ambientGround[3] = 0.0f;

    data.toneMapping[0] = environment.exposure;
    data.toneMapping[1] = static_cast<float>(environment.toneMapping);
    data.toneMapping[2] = 0.0f;
    data.toneMapping[3] = 0.0f;

    const std::uint32_t packedLightCount = std::min(lightCount, direct_lighting::maxDirectLights);
    data.directLightMeta[0]              = static_cast<float>(packedLightCount);
    if (packedLightCount != 0)
    {
        std::copy_n(packedLights, packedLightCount, data.directLights);
    }
    data.probeGrid = probeGrid;
    if (fieldViewProjection != nullptr && fieldActive)
    {
        std::memcpy(data.fieldViewProj, glm::value_ptr(*fieldViewProjection), sizeof(data.fieldViewProj));
        data.fieldMeta[0] = 0.0f; // filled by the caller with the live dimensions
        data.fieldMeta[1] = 0.0f;
        data.fieldMeta[2] = fieldMaxRoughness;
        data.fieldMeta[3] = 1.0f; // active
    }
    return data;
}

} // namespace

// Factory: device -> MSAA sample count (requested value clamped to what the
// framebuffer supports, at most 8x) -> swapchain formats -> pipelines ->
// frame scheduler -> instance streams -> resources -> swapchain objects.
// Returns null with *error set on any failure.
std::unique_ptr<RenderBackend> VulkanBackend::create(window::WindowHandle surface, bool vsync, bool validation,
    std::uint32_t framesInFlight, std::uint32_t maxPendingUploads, std::uint32_t memoryBudgetUpdateIntervalFrames,
    DevicePreference devicePreference, bool frustumCullingEnabled, bool backFaceCullingEnabled,
    bool gpuTimestampsEnabled, std::uint32_t instanceStreamMegabytes, bool textureMipmapsEnabled, float anisotropyLevel,
    std::uint32_t msaaSamples, bool srgbOutput, std::uint32_t maximumTextures, std::uint32_t maximumMaterialSets,
    std::size_t pipelineCacheMaxBytes, std::uint32_t stagingBlockMegabytes, std::uint32_t stagingPoolMegabytes,
    std::uint32_t swapchainExtraImages, std::uint32_t materialExtensionBlocks, std::uint32_t acquireTimeoutMilliseconds,
    window::VulkanSurfaceCapability *vulkanSurface, RenderError *error,
    SwapchainPresentMode presentMode)
{
    auto backend                               = std::unique_ptr<VulkanBackend>(new VulkanBackend());
    backend->surfaceHandle_                    = surface;
    backend->framesInFlight_                   = framesInFlight != 0 ? framesInFlight : defaultMaxFramesInFlight;
    backend->memoryBudgetUpdateIntervalFrames_ = memoryBudgetUpdateIntervalFrames;
    backend->frustumCullingEnabled_            = frustumCullingEnabled;
    backend->srgbOutput_                       = srgbOutput;
    backend->anisotropyLevel_                  = anisotropyLevel;

    backend->msaaSamples_                    = VK_SAMPLE_COUNT_1_BIT;
    const std::uint32_t requestedMsaaSamples = msaaSamples;
    // Instance stream capacity: clamped 1..64 MiB, halved on allocation
    // failure inside createInstanceBuffers.
    const std::uint32_t boundedInstanceStreamMb = std::clamp(instanceStreamMegabytes, 1u, 64u);
    backend->instanceBufferCapacity_ = static_cast<VkDeviceSize>(boundedInstanceStreamMb) * 1024ull * 1024ull;

    backend->device_
        = VulkanDeviceContext::create(surface,
            validation,
            devicePreference,
            maxPendingUploads,
            static_cast<std::uint64_t>(stagingBlockMegabytes) * 1024ull * 1024ull,
            static_cast<std::uint64_t>(stagingPoolMegabytes) * 1024ull * 1024ull,
            vulkanSurface,
            error);
    if (backend->device_ == nullptr)
    {
        return nullptr;
    }

    // Surface-format selection needs the sRGB preference up front: it decides
    // whether an _SRGB format is picked, and the pipeline's SRGB_OUTPUT
    // specialization constant must match the *actually picked* format (see
    // formatIsSrgb below), not merely the requested one.
    backend->swapchain_ = std::make_unique<VulkanSwapchain>(*backend->device_, backend->device_->surface(), vsync);
    backend->swapchain_->setPresentMode(presentMode);
    backend->swapchain_->setSrgbOutput(backend->srgbOutput_);
    // Presentation plumbing from the [renderer] keys (clamped at the
    // reader): the images requested beyond the surface minimum, and the
    // bounded acquire wait before a frame is skipped.
    backend->swapchain_->setExtraImages(swapchainExtraImages);
    backend->swapchain_->setAcquireTimeoutMilliseconds(acquireTimeoutMilliseconds);
    if (!backend->swapchain_->pickFormats())
    {
        std::fprintf(stderr, "renderer module: no supported surface/depth format\n");
        reportError(error, RenderError::CreationFailed);
        return nullptr;
    }

    // Effective MSAA decision. The resolve path (MSAA color attachment with
    // DONT_CARE store + RESOLVE_MODE_AVERAGE) is implemented on the
    // dynamic-rendering path only, so MSAA > 1 requires that capability, and
    // the picked color/depth formats must support the sample count. Anything
    // else falls back to 1 sample with a one-time note - the legacy
    // render-pass path is unchanged when msaa_samples is at its default.
    {
        const std::uint32_t wanted = std::clamp(requestedMsaaSamples, 1u, 8u);
        if (wanted > 1u)
        {
            if (!backend->device_->profile().dynamicRenderingAvailable)
            {
                std::fprintf(stderr,
                    "renderer module: msaa %u requested but dynamic rendering is unavailable; running at 1 sample\n",
                    wanted);
            }
            else
            {
                VkSampleCountFlags supported = 0;
                VkImageFormatProperties    colorProperties{};
                VkImageFormatProperties    depthProperties{};
                if (vkGetPhysicalDeviceImageFormatProperties(backend->device_->physicalDevice(),
                        backend->swapchain_->format(),
                        VK_IMAGE_TYPE_2D,
                        VK_IMAGE_TILING_OPTIMAL,
                        VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT,
                        0,
                        &colorProperties)
                        == VK_SUCCESS
                    && vkGetPhysicalDeviceImageFormatProperties(backend->device_->physicalDevice(),
                           backend->swapchain_->depthFormat(),
                           VK_IMAGE_TYPE_2D,
                           VK_IMAGE_TILING_OPTIMAL,
                           VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT,
                           0,
                           &depthProperties)
                           == VK_SUCCESS)
                {
                    supported = colorProperties.sampleCounts & depthProperties.sampleCounts;
                }
                VkPhysicalDeviceProperties deviceProperties{};
                vkGetPhysicalDeviceProperties(backend->device_->physicalDevice(), &deviceProperties);
                supported &= deviceProperties.limits.framebufferColorSampleCounts
                           & deviceProperties.limits.framebufferDepthSampleCounts;

                if (wanted >= 8u && (supported & VK_SAMPLE_COUNT_8_BIT) != 0u)
                    backend->msaaSamples_ = VK_SAMPLE_COUNT_8_BIT;
                else if (wanted >= 4u && (supported & VK_SAMPLE_COUNT_4_BIT) != 0u)
                    backend->msaaSamples_ = VK_SAMPLE_COUNT_4_BIT;
                else if (wanted >= 2u && (supported & VK_SAMPLE_COUNT_2_BIT) != 0u)
                    backend->msaaSamples_ = VK_SAMPLE_COUNT_2_BIT;

                if (backend->msaaSamples_ == VK_SAMPLE_COUNT_1_BIT)
                {
                    std::fprintf(stderr,
                        "renderer module: msaa %u requested but the picked color/depth formats do not support it; "
                        "running at 1 sample\n",
                        wanted);
                }
                else
                {
                    std::fprintf(stderr,
                        "renderer module: MSAA %ux enabled on the dynamic-rendering path\n",
                        static_cast<unsigned>(backend->msaaSamples_));
                }
            }
        }
    }

    backend->pipeline_ = std::make_unique<VulkanPipeline>();
    backend->pipeline_->setCullBackFaces(backFaceCullingEnabled);
    backend->pipeline_->setPipelineCacheMaxBytes(pipelineCacheMaxBytes);
    // The pipeline must be built with the exact state beginFrame renders
    // with: sample count for rasterization/resolve, dynamic rendering when
    // MSAA needs the inline resolve, and the SRGB_OUTPUT specialization
    // constant matching the actually picked surface format.
    backend->pipeline_->setSampleCount(backend->msaaSamples_);
    backend->pipeline_->setDynamicRenderingEnabled(backend->msaaSamples_ != VK_SAMPLE_COUNT_1_BIT);
    backend->pipeline_->setSrgbOutput(backend->swapchain_->formatIsSrgb());
    if (!backend->pipeline_->build(
            *backend->device_, backend->swapchain_->format(), backend->swapchain_->depthFormat()))
    {
        reportError(error, RenderError::CreationFailed);
        return nullptr;
    }

    backend->frames_ = std::make_unique<VulkanFrameScheduler>();
    if (!backend->frames_->create(*backend->device_, backend->framesInFlight_, gpuTimestampsEnabled))
    {
        reportError(error, RenderError::CreationFailed);
        return nullptr;
    }
    backend->overlayBuffers_.resize(backend->framesInFlight_);

    backend->deferredDestroys_.resize(backend->framesInFlight_);
    if (!backend->createInstanceBuffers())
    {
        reportError(error, RenderError::CreationFailed);
        return nullptr;
    }
    backend->dynamicMeshStaging_.resize(backend->framesInFlight_);
    backend->resources_ = std::make_unique<VulkanResources>();
    if (!backend->resources_->create(*backend->device_,
            backend->framesInFlight_,
            backend->pipeline_->frameSetLayout(),
            backend->pipeline_->materialSetLayout(),
            backend->pipeline_->materialExtensionSetLayout(),
            textureMipmapsEnabled,
            backend->anisotropyLevel_,
            maximumTextures,
            maximumMaterialSets,
            materialExtensionBlocks))
    {
        reportError(error, RenderError::CreationFailed);
        return nullptr;
    }

    // srgbOutput_ was already handed to the swapchain before pickFormats();
    // only the sample count remains to be applied before creating objects.
    // The dynamic-rendering path receives a NULL render pass (its framebuffers
    // never exist and its attachments are declared inline); the legacy path
    // receives the real object. Passing the render pass on the dynamic path
    // built 1-sample framebuffers against the multisample render pass and
    // kept them as dead-but-invalid objects.
    backend->swapchain_->setSampleCount(backend->msaaSamples_);
    if (!backend->swapchain_->createObjects(
            backend->pipeline_->dynamicRenderingEnabled() ? VK_NULL_HANDLE : backend->pipeline_->renderPass(),
            backend->viewportWidth_,
            backend->viewportHeight_,
            backend->framesInFlight_))
    {
        std::fprintf(stderr, "renderer module: could not create the swapchain\n");
        reportError(error, RenderError::CreationFailed);
        return nullptr;
    }

    // Everything above is object setup; nothing has been submitted yet. One
    // warm-up frame here absorbs the driver's deferred pipeline compilation
    // (see warmUpPipelines) while the application still pumps the window.
    backend->warmUpPipelines();

    reportError(error, RenderError::None);
    return backend;
}

// Submits one minimal real frame (a 3-vertex triangle through the mesh
// pipeline) at the end of create(), then waits for it to retire. Why this
// exists: drivers may defer graphics-pipeline shader compilation to
// background threads and block the first submission that uses a pipeline
// (NVIDIA does this). Without the warm-up, that block lands in the demo's
// first frame on the MAIN thread: the message pump starves, the OS flags the
// window "not responding", and the driver's compile threads keep every core
// busy (loud fans) - users close a window that is actually still working, and
// because the driver's shader disk cache is only written after compilation
// completes, every fresh start pays the full cost again. Here the application
// is still pumping the window around createRenderer, so the identical cost is
// invisible and the cache persists before the frame loop takes over. Best
// effort: any failure logs and continues; the frame loop then behaves exactly
// as it would have without the warm-up.
void VulkanBackend::warmUpPipelines()
{
    if (device_ == nullptr || device_->device() == VK_NULL_HANDLE || resources_ == nullptr || frames_ == nullptr
        || pipeline_ == nullptr || swapchain_ == nullptr)
    {
        return;
    }

    std::fprintf(stderr,
        "renderer module: submitting one warm-up frame so the driver finishes pipeline compilation "
        "before the frame loop starts...\n");

    // Mesh ids belong to the module wrapper, which is not involved here; pick
    // an id from the TOP of the handle space. The wrapper assigns application
    // mesh ids sequentially from 1, so squatting handle 1 (the old warm-up
    // choice) blocked the application's first createMesh until the deferred
    // destroy drained at the next beginFrame; the top of the space is
    // unreachable by the sequential counter in any practical lifetime.
    constexpr MeshHandle warmUpMeshHandle = 0xFFFFFFF0u;
    MeshHandle           warmUpMesh      = warmUpMeshHandle;
    while (warmUpMesh != invalidMesh && resources_->meshFor(warmUpMesh) != nullptr)
    {
        --warmUpMesh;
    }
    if (warmUpMesh == invalidMesh)
    {
        std::fprintf(stderr, "renderer module: warm-up frame skipped (no free mesh handle)\n");
        return;
    }

    // A 3-vertex triangle in the fixed 11-float layout (position, normal,
    // color, uv). With the default (zero) camera the view-projection matrix is
    // all zeros, so the triangle collapses to a degenerate clip position and
    // nothing is visible; the draw still forces real driver compile + submit
    // work for the pipeline, which is the entire point.
    static constexpr float warmUpVertices[3 * 11] = {
        -0.05f, -0.05f, 0.0f, 0.0f, 0.0f, 1.0f, 1.0f, 1.0f, 1.0f, 0.0f, 0.0f,
         0.05f, -0.05f, 0.0f, 0.0f, 0.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 0.0f,
         0.00f,  0.05f, 0.0f, 0.0f, 0.0f, 1.0f, 1.0f, 1.0f, 1.0f, 0.5f, 1.0f,
    };
    static constexpr std::uint32_t warmUpIndices[3] = {0u, 1u, 2u};
    const MeshDescription warmUpDescription{
        .vertices    = warmUpVertices,
        .vertexCount = 3u,
        .indices     = warmUpIndices,
        .indexCount  = 3u};
    RenderError warmUpError = RenderError::None;
    if (!createMesh(warmUpMesh, warmUpDescription, &warmUpError))
    {
        std::fprintf(stderr,
            "renderer module: warm-up frame skipped (mesh creation failed, error %u)\n",
            static_cast<std::uint32_t>(warmUpError));
        return;
    }
    // The draw below must not read the vertex buffer before its copy retires;
    // the fence wait is the host-side dependency between the two submissions.
    device_->waitForUploads();

    const std::uint64_t framesBeforeWarmUp = statistics_.framesRendered;
    const auto          warmUpStart        = std::chrono::steady_clock::now();
    // acquire can time out (minimized/occluded window) or the swapchain can
    // need a recreate on the first frames; retry until one frame actually
    // submits instead of giving up after a single attempt.
    constexpr std::uint32_t maximumWarmUpAttempts = 8u;
    // A tiny UI quad through the overlay pipeline, drawn in the same frame:
    // the demo's first real frame renders the menu through that pipeline, and
    // each pipeline's driver-side compilation only happens at the first
    // submission that uses it, so both pipelines must submit here or the
    // unwarmed one stalls the first real frame on the main thread.
    static constexpr OverlayVertex warmUpOverlayVertices[4] = {
        {{8.0f, 8.0f}, {0.0f, 0.0f}, 0xFFFFFFFFu},
        {{28.0f, 8.0f}, {1.0f, 0.0f}, 0xFFFFFFFFu},
        {{28.0f, 28.0f}, {1.0f, 1.0f}, 0xFFFFFFFFu},
        {{8.0f, 28.0f}, {0.0f, 1.0f}, 0xFFFFFFFFu}};
    static constexpr std::uint32_t warmUpOverlayIndices[6] = {0u, 1u, 2u, 0u, 2u, 3u};
    const OverlayDrawCommand       warmUpOverlayCommand{.indexOffset     = 0u,
        .vertexOffset                                    = 0u,
        .elementCount                                    = 6u,
        .clipRectangle                                   = {0.0f, 0.0f, 320.0f, 240.0f},
        .texture                                         = invalidTexture,
        .resetRenderState                                = false};
    const OverlayDrawData          warmUpOverlayData{.vertices          = warmUpOverlayVertices,
        .vertexCount                              = 4u,
        .indices                                  = warmUpOverlayIndices,
        .indexCount                               = 6u,
        .commands                                 = &warmUpOverlayCommand,
        .commandCount                             = 1u,
        .displayPosition                          = {0.0f, 0.0f},
        .displaySize                              = {320.0f, 240.0f},
        .framebufferScale                         = {1.0f, 1.0f}};
    // The slot the warm-up submission lands on (valid once a frame actually
    // rendered); captured before endFrame rotates the scheduler so the
    // retirement wait below can target it.
    std::uint32_t warmUpSubmittedSlot = frames_->framesInFlight();
    for (std::uint32_t attempt = 0; attempt < maximumWarmUpAttempts && statistics_.framesRendered == framesBeforeWarmUp;
        ++attempt)
    {
        const FrameParameters warmUpFrame{};
        beginFrame(warmUpFrame);
        if (frameActive_)
        {
            static constexpr float identityModel[16]
                = {1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 1.0f};
            const MeshMaterial warmUpMaterial{}; // every texture invalid -> neutral stand-ins
            warmUpSubmittedSlot = frames_->currentFrame();
            drawMesh(warmUpMesh, identityModel, warmUpMaterial);
            drawOverlay(warmUpOverlayData);
            endFrame();
        }
        else
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
    }

    if (statistics_.framesRendered == framesBeforeWarmUp)
    {
        std::fprintf(stderr,
            "renderer module: warm-up frame could not acquire a swapchain image; the first rendered frame "
            "will pay the driver's pipeline compilation instead\n");
    }
    else
    {
        // Wait (bounded) until the warm-up submission retires: this is where
        // a deferred driver compilation completes. waitForSlotRetirement
        // targets the slot the warm-up actually submitted on - endFrame
        // already rotated the scheduler, so the plain waitForFrameSlot
        // would wait the NEXT slot (its initially-signaled fence returns
        // immediately and proves nothing, leaving the destroy below a
        // use-after-free against a submission still sitting in the driver's
        // compile queue). Each wait round is capped (50 ms, 1 s after
        // repeated stalls) and the deadline bounds the total so a wedged
        // driver cannot hang renderer creation forever.
        // The explicit progress line below exists because a cold driver shader
        // cache turns this wait into a 30-120s, all-core, loud-fan compile:
        // without a named message users read that as a hang and kill the
        // process mid-compile, which throws the work away and guarantees the
        // next launch pays the full cost again.
        const auto warmUpDeadline       = std::chrono::steady_clock::now() + std::chrono::seconds(120);
        auto       lastCompileNotice    = warmUpStart;
        constexpr auto compileNoticeGap = std::chrono::seconds(10);
        while (!frames_->waitForSlotRetirement(warmUpSubmittedSlot))
        {
            const auto now = std::chrono::steady_clock::now();
            if (now >= warmUpDeadline)
            {
                std::fprintf(stderr,
                    "renderer module: warm-up frame did not retire within 120s; continuing (the frame loop "
                    "will skip frames until the GPU catches up)\n");
                break;
            }
            if (now - lastCompileNotice >= compileNoticeGap)
            {
                const double waited
                    = std::chrono::duration_cast<std::chrono::duration<double>>(now - warmUpStart).count();
                std::fprintf(stderr,
                    "renderer module: first submission still retiring after %.0f s - the driver is compiling "
                    "shader pipelines. This happens only once per driver update; the compiled pipelines are "
                    "saved to disk the moment it finishes, so later launches start fast even if you close "
                    "the demo right after. Loud fans during the compile are expected - please let it finish\n",
                    waited);
                std::fflush(stderr);
                lastCompileNotice = now;
            }
        }
    }

    // Persist the compiled pipelines the moment the warm-up settles: this is
    // the first point at which the driver's compile work is definitely done.
    // Without this flush the cache only reached disk at clean shutdown, so a
    // user closing a slow first launch discarded the entire compile and every
    // later launch paid it again - the exact "slow and loud every time" loop.
    if (device_ != nullptr && device_->device() != VK_NULL_HANDLE && pipeline_ != nullptr)
    {
        (void)pipeline_->flushPipelineCacheToDisk(device_->device());
    }

    const auto warmUpMilliseconds
        = std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - warmUpStart)
              .count();
    std::fprintf(stderr,
        "renderer module: warm-up frame done in %.1f s\n",
        static_cast<double>(warmUpMilliseconds) / 1000.0);

    // The warm-up submission may or may not have retired (the wait above is
    // bounded and gives up with a log after 120 s - a cold driver shader
    // compile can legitimately take that long), so nothing may free the
    // 3-vertex buffers while the submission still references them. The
    // backend's own destroyMesh is the safe route: between frames it queues
    // on the slot the warm-up just submitted, whose drain runs only after
    // that slot's fence provably retired - and at teardown the destructor's
    // waitForDeviceQuiet covers whatever is still queued. (A direct
    // resources_->destroyMesh here was a use-after-free window whenever the
    // bounded wait gave up first.)
    destroyMesh(warmUpMesh);
}

// Tear-down order matters: wait idle, drop per-frame scratch, then
// swapchain -> resources -> frames -> pipeline -> device.
VulkanBackend::~VulkanBackend()
{
    waitForDeviceQuiet();
    // Complete a deferred export before teardown destroys the readback
    // buffer: waitForDeviceQuiet above guarantees the copy finished, so no
    // wait (and no screenshot file loss when the app quits right after the
    // request) - see flushPendingExport.
    flushPendingExport(false);
    destroyOverlayBuffers();
    destroyInstanceBuffers();
    destroyDynamicMeshStaging();
    if (swapchain_ != nullptr)
    {
        swapchain_->destroyObjects();
        swapchain_.reset();
    }
    if (resources_ != nullptr)
    {
        resources_->destroy();
        resources_.reset();
    }
    if (frames_ != nullptr)
    {
        frames_->destroy();
        frames_.reset();
    }
    if (pipeline_ != nullptr)
    {
        pipeline_->destroy(device_ != nullptr ? device_->device() : VK_NULL_HANDLE);
        pipeline_.reset();
    }
    if (device_ != nullptr)
    {
        device_->destroy();
        device_.reset();
    }
}

void VulkanBackend::waitForDeviceQuiet()
{
    if (device_ == nullptr || device_->device() == VK_NULL_HANDLE)
    {
        return;
    }
    {
        std::lock_guard queueLock(device_->queueMutex());
        vkDeviceWaitIdle(device_->device());
    }
    if (frames_ != nullptr)
    {
        frames_->waitForAll();
    }
    device_->collectCompletedUploads();
}

// A frame that acquired an image but never submitted must leave the slot
// usable: the acquire-side semaphore is replaced (the acquire signaled the
// binary semaphore and nothing will wait it; vkAcquireNextImageKHR requires
// the semaphore it receives to be unsignaled), and when beginFrame already
// reset the slot fence for the abandoned frame an empty queue submission
// re-signals it - a fence no submission will ever signal would wedge the
// slot (every later beginFrame on it would time out and skip, forever).
void VulkanBackend::abandonAcquiredImage(bool slotFenceWasReset)
{
    if (frames_ == nullptr)
    {
        return;
    }
    frames_->resetImageAvailableSemaphore();
    // Fence path only: the timeline path's slot fence stays at its initial
    // signaled state (submissions signal the timeline semaphore alone), so
    // the empty re-arm submit would be invalid usage against an already
    // signaled fence - and nothing needs re-arming there.
    if (slotFenceWasReset && device_ != nullptr && device_->queue() != VK_NULL_HANDLE
        && device_->timelineSemaphore() == VK_NULL_HANDLE)
    {
        const VkFence fence = frames_->inFlightFence();
        if (fence != VK_NULL_HANDLE)
        {
            // An empty batch: the fence signals once the (empty) submission
            // completes, immediately in practice. VUID requires the fence to
            // be unsignaled - exactly the state the abandoned frame left it
            // in (the failed submit never signaled it).
            std::lock_guard queueLock(device_->queueMutex());
            (void)vkQueueSubmit(device_->queue(), 0, nullptr, fence);
        }
    }
}

void VulkanBackend::setViewport(std::uint32_t width, std::uint32_t height)
{
    viewportWidth_  = width;
    viewportHeight_ = height;
}

void VulkanBackend::setCamera(const CameraMatrices &newCamera)
{
    if (cameraInitialized_ && std::memcmp(&camera_, &newCamera, sizeof(CameraMatrices)) == 0)
    {
        return;
    }
    camera_            = newCamera;
    cameraInitialized_ = true;
    frameUniformDirty_ = true;

    const glm::mat4 viewProjection = glm::make_mat4(newCamera.projection) * glm::make_mat4(newCamera.view);
    const glm::vec4 row0(viewProjection[0][0], viewProjection[1][0], viewProjection[2][0], viewProjection[3][0]);
    const glm::vec4 row1(viewProjection[0][1], viewProjection[1][1], viewProjection[2][1], viewProjection[3][1]);
    const glm::vec4 row3(viewProjection[0][3], viewProjection[1][3], viewProjection[2][3], viewProjection[3][3]);
    frustumPlanes_ = {row3 + row0, row3 - row0, row3 + row1, row3 - row1};
    for (glm::vec4 &plane : frustumPlanes_)
    {
        const float length = glm::length(glm::vec3(plane));
        if (std::isfinite(length) && length > 1.0e-8f)
        {
            plane /= length;
        }
        else
        {
            plane = glm::vec4(0.0f);
        }
    }
}

void VulkanBackend::setEnvironment(const pbr::PbrEnvironment &environment)
{
    if (sameEnvironment(environment_, environment))
    {
        return;
    }
    environment_       = environment;
    frameUniformDirty_ = true;
}

void VulkanBackend::setDirectLights(const direct_lighting::DirectLight *lights, std::uint32_t count)
{
    count = std::min(count, direct_lighting::maxDirectLights);
    if (count != 0 && lights == nullptr)
    {
        return;
    }
    if (sameDirectLights(lights, count, packedDirectLights_, directLightCount_))
    {
        return;
    }
    for (std::uint32_t index = count; index < directLightCount_; ++index)
    {
        packedDirectLights_[index] = DirectLightUniformData{};
    }
    for (std::uint32_t index = 0; index < count; ++index)
    {
        const direct_lighting::DirectLightDescription &source = lights[index].description;
        DirectLightUniformData                        &target = packedDirectLights_[index];
        target.positionType[0]                                = source.position[0];
        target.positionType[1]                                = source.position[1];
        target.positionType[2]                                = source.position[2];
        target.positionType[3]                                = static_cast<float>(source.type);
        target.directionRange[0]                              = source.direction[0];
        target.directionRange[1]                              = source.direction[1];
        target.directionRange[2]                              = source.direction[2];
        target.directionRange[3]                              = source.range;
        target.colorIntensity[0]                              = source.color[0];
        target.colorIntensity[1]                              = source.color[1];
        target.colorIntensity[2]                              = source.color[2];
        target.colorIntensity[3]                              = source.intensity;
        if (source.type == direct_lighting::DirectLightType::Spot)
        {
            target.spotParameters[0] = std::cos(source.innerConeRadians);
            target.spotParameters[1] = std::cos(source.outerConeRadians);
        }
        else
        {
            target.spotParameters[0] = 1.0f;
            target.spotParameters[1] = -1.0f;
        }
        target.spotParameters[2] = 0.0f;
        target.spotParameters[3] = 0.0f;
    }
    directLightCount_  = count;
    frameUniformDirty_ = true;
}

// Packs the borrowed radiance_cache snapshot into the std140 frame-uniform header
// and the std430 probe-record scratch (8 vec4 per probe: position.xyz +
// validity, then the 27 SH2 floats plus one pad - the exact layout the
// ProbeData block in shaders/mesh.frag walks). The per-slot probe storage
// buffers are refreshed lazily at their next beginFrame.
void VulkanBackend::setProbeGrid(const ProbeGrid &grid)
{
    if (!probeGridDirty_ && sameProbeGrid(grid, packedProbeGrid_, packedProbeRecords_))
    {
        return;
    }
    ++probeGridRevision_;
    packedProbeGrid_       = ProbeGridUniformData{};
    packedProbeRecords_.clear();
    if (grid.valid())
    {
        const radiance_cache::RadianceProbeHeader &header = grid.header;
        // The shader consumes the header without the checks the CPU twin
        // runs (buildProbeLevels); giProbeHeaderUsable is that shared
        // predicate (all three dimensions of both levels >= 2, level 0
        // ordered before level 1, and each level's lattice contained in the
        // snapshot), so both backends accept exactly the same headers. A
        // header that fails it keeps the grid inactive here - level1Meta[3]
        // stays 0 - so the shader falls back to the hemispheric ambient
        // exactly like the CPU path does.
        if (!giProbeHeaderUsable(header, grid.probeCount))
        {
            probeGridDirty_    = true;
            frameUniformDirty_ = true;
            return;
        }
        for (std::uint32_t axis = 0; axis < 3; ++axis)
        {
            packedProbeGrid_.centerSpacing[axis] = header.gridCenter[axis];
            packedProbeGrid_.level0Meta[axis]    = static_cast<float>(header.level0Dimensions[axis]);
            packedProbeGrid_.level1Meta[axis]    = static_cast<float>(header.level1Dimensions[axis]);
        }
        packedProbeGrid_.centerSpacing[3] = header.level0Spacing;
        packedProbeGrid_.level0Meta[3]    = header.level1Spacing;
        packedProbeGrid_.level1Meta[3]    = 1.0f; // grid active: probes are bound below
        packedProbeGrid_.countMeta[0]     = static_cast<float>(grid.probeCount);
        packedProbeGrid_.countMeta[1]     = static_cast<float>(header.directionResolution);
        packedProbeGrid_.countMeta[2]     = static_cast<float>(header.level0ProbeOffset);
        packedProbeGrid_.countMeta[3]     = static_cast<float>(header.level1ProbeOffset);

        packedProbeRecords_.reserve(static_cast<std::size_t>(grid.probeCount) * probeGridRecordFloats);
        for (std::uint32_t index = 0; index < grid.probeCount; ++index)
        {
            const radiance_cache::RadianceProbe &probe = grid.probes[index];
            packedProbeRecords_.push_back(probe.position[0]);
            packedProbeRecords_.push_back(probe.position[1]);
            packedProbeRecords_.push_back(probe.position[2]);
            packedProbeRecords_.push_back(probe.validity);
            for (std::uint32_t coefficient = 0; coefficient < 27; ++coefficient)
            {
                packedProbeRecords_.push_back(probe.sh2[coefficient / 3][coefficient % 3]);
            }
            packedProbeRecords_.push_back(0.0f); // pad to 8 vec4
        }
    }
    probeGridDirty_    = true;
    frameUniformDirty_ = true; // the header rides the frame uniform
}

// The reflection_field composite: the borrowed snapshot is copied into the
// pending buffer here (between frames, while previous frames may still be
// executing), and the recording slot's staging write + image copy happen in
// beginFrame once that slot has retired. The header (the field's own camera
// plus the max-traced roughness) rides the frame uniform.
void VulkanBackend::setReflectionField(const ReflectionField &field)
{
    if (!field.valid())
    {
        return;
    }
    const std::size_t texelCount = static_cast<std::size_t>(field.header.width) * field.header.height;
    const std::size_t floatCount = texelCount * reflection_field::reflectionFieldTexelFloats;
    try
    {
        pendingReflectionField_.resize(floatCount);
    }
    catch (const std::bad_alloc &)
    {
        return; // keep the previous snapshot; the next call retries
    }
    std::memcpy(pendingReflectionField_.data(), field.radiance, floatCount * sizeof(float));
    pendingFieldWidth_        = field.header.width;
    pendingFieldHeight_       = field.header.height;
    pendingFieldMaxRoughness_ = field.header.maxRoughness;
    fieldViewProjection_      = glm::make_mat4(field.header.viewProjection);
    fieldUniformHeaderValid_  = true;
    ++pendingFieldRevision_;
    frameUniformDirty_        = true;
}

// The gather field composite runs in the software rasterizer too (the same
// "Behavior parity" scope note); this side keeps the interface complete so
// the renderer's version polling stays uniform, and consumesGatherField()
// stays false so the module never pays the per-evaluate gather pass for a
// Vulkan renderer.
void VulkanBackend::setGatherField(const GatherField &field)
{
    (void) field;
}

// Rebuilds the swapchain when it is dirty or the resolved extent would
// actually change. A configured viewport that differs from the surface
// extent is NOT a rebuild signal: the surface's currentExtent is
// authoritative (the viewport only fills in on UINT32_MAX compositors), and
// the viewport instead bounds the drawing viewport/scissor. The old
// viewport-vs-extent comparison rebuilt (device-idle) every beginFrame
// whenever the two legitimately differed. A failed recreate leaves
// frameActive_ false, so the draw/endFrame calls become no-ops for this
// frame.
void VulkanBackend::beginFrame(const FrameParameters &frame)
{
    (void)frame;
    device_->beginFrame(memoryBudgetUpdateIntervalFrames_);
    device_->collectCompletedUploads();
    if (swapchain_->dirty() || swapchain_->extentWouldChange(viewportWidth_, viewportHeight_))
    {
        // Recreation destroys the readback buffer; complete any pending
        // export first. The flush waits the recording slot's fence, which
        // is precisely "the copy is done" (recreate's device idle would
        // also cover it, but the flush must run before the buffer dies).
        flushPendingExport(true);
        if (!swapchain_->recreate(pipeline_->dynamicRenderingEnabled() ? VK_NULL_HANDLE : pipeline_->renderPass(),
                viewportWidth_,
                viewportHeight_,
                framesInFlight_))
        {
            return;
        }
    }

    // FrameSlotWait covers the slot-retirement call (timeline/fence wait +
    // timestamp harvest + command-pool reset): when the CPU runs ahead of
    // the GPU by more than frames-in-flight, the stall shows up here, and
    // the histogram separates that from slow rendering.
    {
        const ScopedProfileTimer slotWaitTimer(profiler_, PerformanceMetric::FrameSlotWait);
        const bool               slotReady = frames_->waitForFrameSlot();
        if (!slotReady)
            return;
    }

    drainDeferredDestroys(frames_->currentFrame());
    resources_->tickFrame(); // retires resized reflection-field images

    // Deferred export completion (H2): the copy recorded on this slot is
    // provably complete after the slot-retirement wait above, so the file
    // write happens here without any additional GPU wait - the frame path
    // never pays for the readback.
    completePendingExportIfReady();
    if (frames_->currentFrame() < instanceBuffers_.size())
    {
        instanceBuffers_[frames_->currentFrame()].cursor = sizeof(float) * 16u;
    }

    // reflection_field staging: the slot has retired, so its staging buffer
    // is provably idle; a field revision this slot's image does not hold yet
    // is copied now and its image upload recorded below (before the render
    // pass). A staging failure keeps the previous revision and deactivates
    // the hook for this frame's uniform.
    bool fieldStaged = false;
    if (pendingFieldRevision_ != 0 && !pendingReflectionField_.empty()
        && !resources_->reflectionFieldCurrent(frames_->currentFrame(), pendingFieldRevision_))
    {
        if (resources_->ensureReflectionFieldImages(pendingFieldWidth_, pendingFieldHeight_)
            && resources_->stageReflectionField(frames_->currentFrame(), pendingReflectionField_.data(),
                   pendingFieldWidth_, pendingFieldHeight_, pendingFieldRevision_))
        {
            fieldStaged = true;
        }
        else
        {
            std::fprintf(stderr,
                "renderer module: could not stage the reflection field; this frame keeps the previous one\n");
        }
    }
    // The frame set's binding 2 refreshes here (the slot's fence has retired
    // its previous submission): a resize or the neutral fallback rebinds this
    // slot onto the view its own frame samples, never updating a set another
    // slot's in-flight submission still binds.
    resources_->refreshReflectionFieldBinding(frames_->currentFrame());
    const bool fieldUsable = fieldStaged
        || resources_->reflectionFieldCurrent(frames_->currentFrame(), pendingFieldRevision_);

    if (frameUniformDirty_)
    {
        cachedFrameUniform_ = makeFrameUniform(camera_,
            environment_,
            packedDirectLights_.data(),
            directLightCount_,
            packedProbeGrid_,
            fieldUniformHeaderValid_ ? &fieldViewProjection_ : nullptr,
            pendingFieldMaxRoughness_,
            fieldUsable);
        if (fieldUsable)
        {
            cachedFrameUniform_.fieldMeta[0] = static_cast<float>(pendingFieldWidth_);
            cachedFrameUniform_.fieldMeta[1] = static_cast<float>(pendingFieldHeight_);
        }
        frameUniformDirty_  = false;
        ++frameUniformRevision_;
    }
    else if (fieldUsable && cachedFrameUniform_.fieldMeta[3] < 0.5f)
    {
        // The uniform was cached before any field arrived; the first usable
        // field re-activates the header without a full rebuild.
        cachedFrameUniform_.fieldMeta[0] = static_cast<float>(pendingFieldWidth_);
        cachedFrameUniform_.fieldMeta[1] = static_cast<float>(pendingFieldHeight_);
        cachedFrameUniform_.fieldMeta[2] = pendingFieldMaxRoughness_;
        cachedFrameUniform_.fieldMeta[3] = 1.0f;
        std::memcpy(cachedFrameUniform_.fieldViewProj,
            glm::value_ptr(fieldViewProjection_),
            sizeof(cachedFrameUniform_.fieldViewProj));
        ++frameUniformRevision_;
    }
    if (!resources_->updateFrameUniform(frames_->currentFrame(), cachedFrameUniform_, frameUniformRevision_))
    {
        frameUniformDirty_ = true;
        std::fprintf(stderr, "renderer module: could not flush frame uniform memory\n");
        return;
    }
    if (probeGridDirty_ || !resources_->probeStorageCurrent(frames_->currentFrame(), probeGridRevision_))
    {
        // The recording slot is refreshed eagerly; the other slots catch up
        // on their next beginFrame (their stored revision is older).
        const VkDeviceSize recordBytes
            = static_cast<VkDeviceSize>(packedProbeRecords_.size()) * sizeof(float);
        if (!resources_->updateProbeStorage(
                frames_->currentFrame(), packedProbeRecords_.data(), recordBytes, probeGridRevision_))
        {
            std::fprintf(stderr, "renderer module: could not flush the probe storage buffer\n");
            return;
        }
        probeGridDirty_ = false;
    }

    // Acquire FIRST, before any command-buffer recording: every skipped-frame
    // path below (out-of-date swapchain, bounded-acquire timeout, acquire
    // error) returns without touching recording state, so a skipped frame can
    // never abandon a command buffer left in the recording state.
    std::uint32_t imageIndex    = 0;
    VkResult      acquireResult = VK_SUCCESS;
    // A previous skip path that failed to recreate the slot's acquire
    // semaphore leaves it null; acquiring without a semaphore (and without a
    // fence) would leave the image's availability unsynchronized, so the
    // frame retries the recreation here (a failed creation is typically a
    // transient allocation failure) and only skips the frame while the
    // semaphore stays unavailable. Without the retry the slot would never
    // rotate again: endFrame no-ops on a skipped frame, and every later
    // beginFrame would park on this same null semaphore.
    if (frames_->imageAvailableSemaphore() == VK_NULL_HANDLE)
    {
        frames_->resetImageAvailableSemaphore();
        if (frames_->imageAvailableSemaphore() == VK_NULL_HANDLE)
        {
            return;
        }
    }
    {
        // Acquire is a blocking point of its own: the presentation engine may
        // have no free image yet (queue depth / pacing), which is not GPU
        // execution time.
        const ScopedProfileTimer acquireTimer(profiler_, PerformanceMetric::SwapchainAcquire);
        acquireResult = swapchain_->acquire(frames_->imageAvailableSemaphore(), &imageIndex);
    }
    if (acquireResult == VK_ERROR_OUT_OF_DATE_KHR)
    {
        // The dirty-path twin of the pending-export flush: this recreate
        // destroys the readback buffer with any export the last endFrame
        // recorded, so complete the file write first (the flush waits the
        // recording slot's fence, which is exactly "the copy finished").
        flushPendingExport(true);
        if (!swapchain_->recreate(pipeline_->dynamicRenderingEnabled() ? VK_NULL_HANDLE : pipeline_->renderPass(),
                viewportWidth_,
                viewportHeight_,
                framesInFlight_))
        {
            return;
        }
        return;
    }
    if (acquireResult == VK_TIMEOUT)
    {
        // No free swapchain image within the bounded acquire wait (typically
        // a minimized or fully occluded window). Skip the frame: frameActive_
        // stays false so endFrame() no-ops, and the main loop keeps polling
        // window events instead of blocking here, so the OS never sees a hung
        // window. The acquire semaphore is left unsignaled on timeout, so
        // reusing it on the next acquire is safe.
        return;
    }
    if (acquireResult != VK_SUCCESS && acquireResult != VK_SUBOPTIMAL_KHR)
    {
        std::fprintf(stderr, "renderer module: vkAcquireNextImageKHR failed (%d)\n", (int)acquireResult);
        // An acquire error (surface lost, device lost) leaves the acquire
        // semaphore in an undefined state, so the next acquire on the same
        // handle would be invalid usage: replace it exactly like the sibling
        // skip paths. The slot fence was not reset yet, so no empty
        // re-signal submission is needed here.
        abandonAcquiredImage(false);
        return;
    }
    if (acquireResult == VK_SUBOPTIMAL_KHR)
    {
        swapchain_->markDirty();
    }

    // Fallback path (devices without timeline semaphores): the swapchain
    // image may still be rendering from an older frame; wait for its fence
    // before reusing it. The wait is bounded and runs BEFORE the command
    // buffer is begun, so a timeout can skip the frame without abandoning a
    // command buffer left in the recording state. Recorded so an
    // image-still-in-flight stall is attributable (no-timeline devices only).
    const bool useTimeline = device_->timelineSemaphore() != VK_NULL_HANDLE;
    if (!useTimeline && swapchain_->imagesInFlight()[imageIndex] != VK_NULL_HANDLE)
    {
        constexpr std::uint64_t imageFenceTimeoutNanoseconds = 1'000'000'000ULL; // 1s
        const ScopedProfileTimer imageFenceTimer(profiler_, PerformanceMetric::ImageFenceWait);
        if (vkWaitForFences(device_->device(),
                1,
                &swapchain_->imagesInFlight()[imageIndex],
                VK_TRUE,
                imageFenceTimeoutNanoseconds)
            != VK_SUCCESS)
        {
            static std::chrono::steady_clock::time_point lastImageStallLog{};
            const auto                                   now = std::chrono::steady_clock::now();
            const auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(now - lastImageStallLog).count();
            if (lastImageStallLog.time_since_epoch().count() == 0 || elapsed >= 5000)
            {
                std::fprintf(stderr,
                    "renderer module: swapchain image %u is still in flight after 1.0s (the GPU or driver is "
                    "slow or overloaded); skipping frames until it completes\n",
                    imageIndex);
                lastImageStallLog = now;
            }
            // The acquire already signaled the slot's semaphore and nothing
            // below will wait it; replace it so the next acquire stays legal
            // (the slot fence is still signaled from its previous
            // submission - nothing else to restore on this path).
            abandonAcquiredImage(false);
            return; // frameActive_ stays false: endFrame() no-ops this frame
        }
    }
    swapchain_->setImagesInFlight(imageIndex, useTimeline ? VK_NULL_HANDLE : frames_->inFlightFence());
    // Fence path: unfence the slot just before resubmitting. Timeline path:
    // the slot fence never participates (submissions signal the timeline
    // semaphore alone and pass VK_NULL_HANDLE), and resetting it here would
    // leave a fence nothing will ever signal - waitForAll's teardown wait
    // would block forever.
    if (!useTimeline)
    {
        frames_->resetFrameSlotFence();
    }

    VkCommandBuffer                command = frames_->commandBuffer();
    const VkCommandBufferBeginInfo beginInfo{
        .sType            = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO,
        .pNext            = nullptr,
        .flags            = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT,
        .pInheritanceInfo = nullptr,
    };
    if (vkBeginCommandBuffer(command, &beginInfo) != VK_SUCCESS)
    {
        std::fprintf(
            stderr, "renderer module: could not begin command buffer for frame slot %u\n", frames_->currentFrame());
        // The slot fence was already reset for this frame and no submission
        // will signal it: replace the semaphore AND re-arm the fence, or the
        // slot (and the swapchain image whose in-flight fence points at it)
        // would wedge.
        abandonAcquiredImage(true);
        return;
    }
    frames_->beginGpuTiming();

    currentImageIndex_ = imageIndex;
    frameActive_       = true;

    // The slot's previous command buffer completed during the slot wait, so
    // staging buffers it referenced can die now; any vertex updates parked
    // between frames record their copies before the render pass begins, so
    // every draw this frame binds the freshest simulated geometry. The
    // reflection-field copy rides the same pre-render-pass window.
    retireDynamicMeshStaging(frames_->currentFrame());
    retireOverlayBuffers(frames_->currentFrame());
    flushPendingMeshUpdates();
    resources_->recordReflectionFieldUpload(frames_->currentFrame(), command);
    // The frame's material-extension ring starts empty (the slot's previous
    // command buffer completed during the slot wait, so its blocks are free).
    resources_->resetMaterialExtensions(frames_->currentFrame());

    hasLastPushConstants_       = false;
    lastBoundPipeline_          = BoundPipeline::Mesh;
    lastMeshDepthWrite_         = true;
    lastMeshTwoSided_           = false;
    lastMeshCwWinding_          = false;
    lastMeshTransparent_        = false;
    lastBoundMesh_              = invalidMesh;
    lastBoundMaterialSet_       = VK_NULL_HANDLE;
    lastMaterialExtensionOffset_ = 0xFFFFFFFFu;
    lastBoundInstanceOffset_    = 0;
    hasLastBoundInstanceBuffer_ = false;
    hasLastFurPushConstants_    = false;
    lastFurPushConstants_       = FurPushConstants{};

    std::uint32_t width  = viewportWidth_ != 0 ? viewportWidth_ : swapchain_->extent().width;
    std::uint32_t height = viewportHeight_ != 0 ? viewportHeight_ : swapchain_->extent().height;
    width                = std::min(width, swapchain_->extent().width);
    height               = std::min(height, swapchain_->extent().height);

    VkClearValue clearValues[2];
    std::memcpy(clearValues[0].color.float32, frame.clearColor, sizeof(frame.clearColor));
    clearValues[1].depthStencil = {1.0f, 0};
    const VkRenderPassBeginInfo renderPassBegin{
        .sType           = VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO,
        .pNext           = nullptr,
        .renderPass      = pipeline_->renderPass(),
        .framebuffer     = swapchain_->framebuffer(frames_->currentFrame(), imageIndex),
        .renderArea      = {{0, 0}, {swapchain_->extent().width, swapchain_->extent().height}},
        .clearValueCount = 2,
        .pClearValues    = clearValues,
    };

    if (pipeline_->dynamicRenderingEnabled())
    {
        // Dynamic-rendering path: the render pass's initialLayout/external
        // dependency does not exist here, so the acquired image (PRESENT_SRC
        // after a present, or its initial UNDEFINED state) must be
        // transitioned explicitly. oldLayout=UNDEFINED is always valid and
        // discards the previous contents, which the CLEAR load op discards
        // anyway. The barrier sits at COLOR_ATTACHMENT_OUTPUT on both sides
        // so it is ordered after the acquire semaphore's wait stage in the
        // submit (the presentation engine may still be reading until then).
        const VkImageMemoryBarrier fromPresent{
            .sType               = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER,
            .pNext               = nullptr,
            .srcAccessMask       = 0,
            .dstAccessMask       = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT,
            .oldLayout           = VK_IMAGE_LAYOUT_UNDEFINED,
            .newLayout           = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL,
            .srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED,
            .dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED,
            .image               = swapchain_->images()[currentImageIndex_],
            .subresourceRange    = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1},
        };
        vkCmdPipelineBarrier(command,
            VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT,
            VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT,
            0,
            0,
            nullptr,
            0,
            nullptr,
            1,
            &fromPresent);

        // vkCmdBeginRendering path (Vulkan 1.3 / dynamic rendering extension):
        // attachments declared inline; MSAA resolves in the color attachment.
        VkRenderingAttachmentInfo colorAtt{
            .sType              = VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO,
            .pNext              = nullptr,
            .imageView          = swapchain_->colorView(frames_->currentFrame(), imageIndex),
            .imageLayout        = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL,
            .resolveMode        = VK_RESOLVE_MODE_NONE,
            .resolveImageView   = VK_NULL_HANDLE,
            .resolveImageLayout = VK_IMAGE_LAYOUT_UNDEFINED,
            .loadOp             = VK_ATTACHMENT_LOAD_OP_CLEAR,
            .storeOp            = VK_ATTACHMENT_STORE_OP_STORE,
            .clearValue         = {},
        };
        std::memcpy(colorAtt.clearValue.color.float32, frame.clearColor, sizeof(frame.clearColor));
        if (pipeline_->sampleCount() != VK_SAMPLE_COUNT_1_BIT)
        {
            colorAtt.resolveMode        = VK_RESOLVE_MODE_AVERAGE_BIT;
            colorAtt.resolveImageView   = swapchain_->resolveView(imageIndex);
            colorAtt.resolveImageLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
            colorAtt.storeOp            = VK_ATTACHMENT_STORE_OP_DONT_CARE;
        }
        VkRenderingAttachmentInfo depthAtt{
            .sType              = VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO,
            .pNext              = nullptr,
            .imageView          = swapchain_->depthView(frames_->currentFrame()),
            .imageLayout        = VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL,
            .resolveMode        = VK_RESOLVE_MODE_NONE,
            .resolveImageView   = VK_NULL_HANDLE,
            .resolveImageLayout = VK_IMAGE_LAYOUT_UNDEFINED,
            .loadOp             = VK_ATTACHMENT_LOAD_OP_CLEAR,
            .storeOp            = VK_ATTACHMENT_STORE_OP_DONT_CARE,
            .clearValue         = {.depthStencil = {1.0f, 0}},
        };
        const VkRenderingInfo ri{
            .sType                = VK_STRUCTURE_TYPE_RENDERING_INFO,
            .pNext                = nullptr,
            .flags                = 0,
            .renderArea           = {{0, 0}, {swapchain_->extent().width, swapchain_->extent().height}},
            .layerCount           = 1,
            .viewMask             = 0,
            .colorAttachmentCount = 1,
            .pColorAttachments    = &colorAtt,
            .pDepthAttachment     = &depthAtt,
            .pStencilAttachment   = nullptr,
        };
        vkCmdBeginRendering(command, &ri);
    }
    else
    {
        vkCmdBeginRenderPass(command, &renderPassBegin, VK_SUBPASS_CONTENTS_INLINE);
    }
    drawingScopeActive_ = true;
    vkCmdBindPipeline(command, VK_PIPELINE_BIND_POINT_GRAPHICS, pipeline_->pipeline());
    lastBoundPipeline_  = BoundPipeline::Mesh;
    lastMeshDepthWrite_ = true;
    lastMeshTwoSided_   = false;

    const VkViewport viewport{0.0f, 0.0f, static_cast<float>(width), static_cast<float>(height), 0.0f, 1.0f};
    const VkRect2D   scissor{{0, 0}, {width, height}};
    vkCmdSetViewport(command, 0, 1, &viewport);
    vkCmdSetScissor(command, 0, 1, &scissor);

    vkCmdBindDescriptorSets(command,
        VK_PIPELINE_BIND_POINT_GRAPHICS,
        pipeline_->pipelineLayout(),
        0,
        1,
        resources_->frameUniformSetPtr(frames_->currentFrame()),
        0,
        nullptr);
}

void VulkanBackend::drawMesh(MeshHandle mesh, const float *modelMatrix, const MeshMaterial &material)
{
    if (!frameActive_)
    {
        return;
    }

    const auto *vulkanMesh = resources_->meshFor(mesh);
    if (vulkanMesh == nullptr)
    {
        return;
    }

    VkCommandBuffer command = frames_->commandBuffer();
    // The mesh pipeline family has four variant axes (see meshPipeline()):
    // a depth-write twin for backdrop materials, a two-sided twin for cloth
    // materials (doubleSided on: cull mode NONE, the fragment stage flips
    // back-facing normals), a clockwise-front twin for materials that
    // declare the mirrored winding convention (MeshMaterial::
    // frontFaceWinding < 0), and an alpha-blended twin for transparent
    // materials (opacity below 1 - the software rasterizer's transparent
    // commit, which also forces depth writes off; doubleSided draws ignore
    // the declared winding, the rasterizer's twin rule). Same shaders and
    // layout, depth testing stays on; switching variants pushes its
    // constants again, like a fur switch does.
    const bool wantTransparent = material.opacity < 1.0f;
    const bool wantDepthWrite  = material.depthWrite && !wantTransparent;
    const bool wantTwoSided    = material.doubleSided;
    const bool wantCwWinding   = material.frontFaceWinding < 0.0f && !wantTwoSided;
    if (lastBoundPipeline_ != BoundPipeline::Mesh || lastMeshDepthWrite_ != wantDepthWrite
        || lastMeshTwoSided_ != wantTwoSided || lastMeshCwWinding_ != wantCwWinding
        || lastMeshTransparent_ != wantTransparent)
    {
        // A fur draw (or another mesh variant) last bound a different
        // pipeline; bind the variant this material needs. Push constants
        // must be pushed again: the fur path wrote 128 bytes through its own
        // layout, and relying on the stale first-112-bytes equality across
        // layout switches is not worth the branch savings.
        const VkPipeline pipelineVariant
            = pipeline_->meshPipeline(wantDepthWrite, wantTwoSided, wantCwWinding, wantTransparent);
        vkCmdBindPipeline(command, VK_PIPELINE_BIND_POINT_GRAPHICS, pipelineVariant);
        vkCmdBindDescriptorSets(command,
            VK_PIPELINE_BIND_POINT_GRAPHICS,
            pipeline_->pipelineLayout(),
            0,
            1,
            resources_->frameUniformSetPtr(frames_->currentFrame()),
            0,
            nullptr);
        // The overlay pass leaves its last clip-rectangle scissor bound (and
        // the mesh-update resume below rebinds this state anyway); every mesh
        // draw that switches pipelines re-emits the full-drawing-surface
        // scissor so no later mesh draw renders clipped to a stale overlay
        // rectangle.
        {
            const VkExtent2D    extent = swapchain_->extent();
            const std::uint32_t width
                = viewportWidth_ != 0 ? std::min(viewportWidth_, extent.width) : extent.width;
            const std::uint32_t height
                = viewportHeight_ != 0 ? std::min(viewportHeight_, extent.height) : extent.height;
            const VkRect2D scissor{{0, 0}, {width, height}};
            vkCmdSetScissor(command, 0, 1, &scissor);
        }
        lastBoundPipeline_      = BoundPipeline::Mesh;
        lastMeshDepthWrite_     = wantDepthWrite;
        lastMeshTwoSided_       = wantTwoSided;
        lastMeshCwWinding_      = wantCwWinding;
        lastMeshTransparent_    = wantTransparent;
        hasLastPushConstants_   = false;
        hasLastFurPushConstants_ = false;
    }

    if (frustumCullingEnabled_ && cameraInitialized_ && vulkanMesh->boundsValid && vulkanMesh->indexCount >= 12)
    {
        // Sphere-vs-plane cull: reject when the model-transformed bounding
        // sphere is fully behind any frustum plane (scaled by the model
        // matrix's basis length to handle non-uniform sizing).
        const glm::mat4 model = glm::make_mat4(modelMatrix);
        const glm::vec3 localCenter(
            vulkanMesh->boundsCenter[0], vulkanMesh->boundsCenter[1], vulkanMesh->boundsCenter[2]);
        const glm::vec4 worldCenter = model * glm::vec4(localCenter, 1.0f);
        const glm::vec3 basisX      = glm::vec3(model[0]);
        const glm::vec3 basisY      = glm::vec3(model[1]);
        const glm::vec3 basisZ      = glm::vec3(model[2]);
        const float     worldScale
            = std::sqrt(glm::dot(basisX, basisX) + glm::dot(basisY, basisY) + glm::dot(basisZ, basisZ));
        const float worldRadius = vulkanMesh->boundsRadius * worldScale;
        if (sphereOutsideFrustum(frustumPlanes_.data(), worldCenter, worldRadius))
        {
            return;
        }
    }

    PushConstants push; // .model is the object matrix; material factors fill the rest
    std::memcpy(push.model, modelMatrix, sizeof(push.model));
    push.baseColorFactor[0]   = material.baseColor[0];
    push.baseColorFactor[1]   = material.baseColor[1];
    push.baseColorFactor[2]   = material.baseColor[2];
    push.baseColorFactor[3]   = 1.0f;
    push.metallicRoughness[0] = material.metallicFactor;
    push.metallicRoughness[1] = material.roughnessFactor;
    push.metallicRoughness[2] = material.normalScale;
    push.metallicRoughness[3] = material.occlusionStrength;
    push.emissive[0]          = material.emissiveColor[0];
    push.emissive[1]          = material.emissiveColor[1];
    push.emissive[2]          = material.emissiveColor[2];
    push.emissive[3]          = material.unlit ? 1.0f : 0.0f;
    push.cloth[0]             = glm::clamp(material.sheenFactor, 0.0f, 1.0f);
    push.cloth[1]             = material.doubleSided ? 1.0f : 0.0f;
    // Alpha cutout applies to opaque textured draws only (the material
    // contract and the headless rasterizer's gate): transparent draws blend
    // by texel alpha, so their cutoff stays 0 or the shader would discard
    // texels the CPU backend composites.
    push.cloth[2]             = material.opacity < 1.0f ? 0.0f : glm::clamp(material.alphaCutoff, 0.0f, 1.0f);
    push.cloth[3]             = glm::clamp(material.opacity, 0.0f, 1.0f);
    if (!hasLastPushConstants_ || std::memcmp(&push, &lastPushConstants_, sizeof(PushConstants)) != 0)
    {
        vkCmdPushConstants(command,
            pipeline_->pipelineLayout(),
            VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT,
            0,
            sizeof(PushConstants),
            &push);
        lastPushConstants_    = push;
        hasLastPushConstants_ = true;
    }

    const VkDescriptorSet materialSet = resources_->materialSet(material);
    if (materialSet != lastBoundMaterialSet_)
    {
        vkCmdBindDescriptorSets(
            command, VK_PIPELINE_BIND_POINT_GRAPHICS, pipeline_->pipelineLayout(), 1, 1, &materialSet, 0, nullptr);
        lastBoundMaterialSet_ = materialSet;
    }
    // The material extension block (set 2): the draw's fog/mottle/detail
    // tuple at its dynamic offset. Extension-less materials share block 0.
    {
        const std::uint32_t extensionOffset
            = resources_->acquireMaterialExtension(frames_->currentFrame(), material);
        if (extensionOffset != lastMaterialExtensionOffset_)
        {
            const VkDescriptorSet extensionSet = resources_->materialExtensionSet(frames_->currentFrame());
            vkCmdBindDescriptorSets(command,
                VK_PIPELINE_BIND_POINT_GRAPHICS,
                pipeline_->pipelineLayout(),
                2,
                1,
                &extensionSet,
                1,
                &extensionOffset);
            lastMaterialExtensionOffset_ = extensionOffset;
        }
    }

    if (mesh != lastBoundMesh_)
    {
        const VkDeviceSize offset = 0;
        vkCmdBindVertexBuffers(command, 0, 1, &vulkanMesh->vertexBuffer, &offset);
        vkCmdBindIndexBuffer(command, vulkanMesh->indexBuffer, 0, VK_INDEX_TYPE_UINT32);
        lastBoundMesh_ = mesh;
    }
    // Instance stream slot 0 always holds an identity matrix, so non-instanced
    // draws can leave the instance binding at offset 0 from a previous draw.
    if (!hasLastBoundInstanceBuffer_ || lastBoundInstanceOffset_ != 0)
    {
        const InstanceBuffer &instanceBuffer = instanceBuffers_[frames_->currentFrame()];
        const VkDeviceSize    offset         = 0;
        vkCmdBindVertexBuffers(command, 1, 1, &instanceBuffer.buffer, &offset);
        lastBoundInstanceOffset_    = 0;
        hasLastBoundInstanceBuffer_ = true;
    }
    vkCmdDrawIndexed(command, vulkanMesh->indexCount, 1, 0, 0, 0);

    statistics_.trianglesSubmitted += vulkanMesh->indexCount / 3;
    statistics_.trianglesRasterized += vulkanMesh->indexCount / 3;
}

// Shared by drawMeshInstances/drawFurInstances: frustum-culls, finite-checks
// and streams the instance matrices into this frame slot's host-visible ring
// buffer, then flushes the written range. Returns the visible count; the run
// starts at *outOffset. *outOverflow reports matrices that did not fit the
// ring (or a failed flush - the cursor is rolled back in that case) so the
// caller can fall back to per-instance draws for the leftovers.
std::uint32_t VulkanBackend::streamInstanceMatrices(bool boundsValid, float boundsRadius, const float *boundsCenter,
    std::uint32_t indexCount, const float *modelMatrices, std::uint32_t instanceCount, VkDeviceSize *outOffset,
    bool *outOverflow)
{
    InstanceBuffer        &instanceBuffer      = instanceBuffers_[frames_->currentFrame()];
    constexpr VkDeviceSize matrixSize          = sizeof(float) * 16u;
    const VkDeviceSize     firstInstanceOffset = instanceBuffer.cursor;
    *outOffset                            = firstInstanceOffset;
    *outOverflow                          = false;
    std::uint32_t          visibleCount   = 0;

    const auto isFiniteMatrix = [](const float *matrix)
    {
        for (std::size_t component = 0; component < 16; ++component)
        {
            if (!std::isfinite(matrix[component]))
            {
                return false;
            }
        }
        return true;
    };
    const auto isVisible = [this, boundsValid, boundsRadius, boundsCenter, indexCount](const float *matrixData)
    {
        if (!frustumCullingEnabled_ || !cameraInitialized_ || !boundsValid || indexCount < 12)
        {
            return true;
        }
        const glm::mat4 model = glm::make_mat4(matrixData);
        const glm::vec3 localCenter(boundsCenter[0], boundsCenter[1], boundsCenter[2]);
        const glm::vec4 worldCenter = model * glm::vec4(localCenter, 1.0f);
        const glm::vec3 basisX      = glm::vec3(model[0]);
        const glm::vec3 basisY      = glm::vec3(model[1]);
        const glm::vec3 basisZ      = glm::vec3(model[2]);
        const float     worldScale
            = std::sqrt(glm::dot(basisX, basisX) + glm::dot(basisY, basisY) + glm::dot(basisZ, basisZ));
        const float worldRadius = boundsRadius * worldScale;
        return !sphereOutsideFrustum(frustumPlanes_.data(), worldCenter, worldRadius);
    };

    for (std::uint32_t index = 0; index < instanceCount; ++index)
    {
        const float *matrixData = modelMatrices + static_cast<std::size_t>(index) * 16u;
        if (!isFiniteMatrix(matrixData) || !isVisible(matrixData))
        {
            continue;
        }
        if (instanceBuffer.cursor > instanceBuffer.capacity
            || matrixSize > instanceBuffer.capacity - instanceBuffer.cursor)
        {
            *outOverflow = true;
            continue;
        }
        std::memcpy(static_cast<std::byte *>(instanceBuffer.mapping) + instanceBuffer.cursor,
            matrixData,
            static_cast<std::size_t>(matrixSize));
        instanceBuffer.cursor += matrixSize;
        ++visibleCount;
    }

    if (visibleCount != 0)
    {
        const VkDeviceSize writtenBytes = instanceBuffer.cursor - firstInstanceOffset;
        if (!device_->flushAllocation(instanceBuffer.allocation, firstInstanceOffset, writtenBytes))
        {
            std::fprintf(stderr, "renderer module: could not flush the instance stream; falling back to single draws\n");
            instanceBuffer.cursor = firstInstanceOffset;
            visibleCount          = 0;
            *outOverflow          = true;
        }
    }
    return visibleCount;
}

// Streams the instance matrices into this frame slot's host-visible ring
// buffer (frustum-culled and finite-checked first), then issues one indexed
// draw for the whole run with the instance buffer bound at the run's offset.
// Matrices that overflow the stream capacity fall back to per-instance
// drawMesh calls (streamOverflow path re-walks the list, skipping the ones
// already drawn).
void VulkanBackend::drawMeshInstances(
    MeshHandle mesh, const float *modelMatrices, std::uint32_t instanceCount, const MeshMaterial &material)
{
    if (!frameActive_ || modelMatrices == nullptr || instanceCount == 0)
    {
        return;
    }
    const auto *vulkanMesh = resources_->meshFor(mesh);
    if (vulkanMesh == nullptr || frames_->currentFrame() >= instanceBuffers_.size())
    {
        return;
    }

    VkDeviceSize  firstInstanceOffset = 0;
    bool          streamOverflow      = false;
    std::uint32_t visibleCount        = streamInstanceMatrices(vulkanMesh->boundsValid,
        vulkanMesh->boundsRadius,
        vulkanMesh->boundsCenter,
        vulkanMesh->indexCount,
        modelMatrices,
        instanceCount,
        &firstInstanceOffset,
        &streamOverflow);

    InstanceBuffer &instanceBuffer = instanceBuffers_[frames_->currentFrame()];

    if (visibleCount != 0)
    {
        VkCommandBuffer command = frames_->commandBuffer();
        // Instanced draws select the mesh pipeline variant from the material
        // exactly like drawMesh does - the same four-axis meshPipeline()
        // selector (depth-write, two-sided, declared-winding and transparent
        // twins), so a mixed draw list never binds a stale variant from a
        // previous call and a CW-winding material instanced after a
        // front-face material still gets its mirrored front face.
        const bool wantTransparent = material.opacity < 1.0f;
        const bool wantDepthWrite = material.depthWrite && !wantTransparent;
        const bool wantTwoSided   = material.doubleSided;
        const bool wantCwWinding = material.frontFaceWinding < 0.0f && !wantTwoSided;
        if (lastBoundPipeline_ != BoundPipeline::Mesh || lastMeshDepthWrite_ != wantDepthWrite
            || lastMeshTwoSided_ != wantTwoSided || lastMeshCwWinding_ != wantCwWinding
            || lastMeshTransparent_ != wantTransparent)
        {
            // See drawMesh's switch block: set 0 (the frame uniform) and the
            // shared push-constant bytes come back with the pipeline - the
            // overlay/fur layouts owned both while they ran.
            const VkPipeline pipelineVariant
                = pipeline_->meshPipeline(wantDepthWrite, wantTwoSided, wantCwWinding, wantTransparent);
            vkCmdBindPipeline(command, VK_PIPELINE_BIND_POINT_GRAPHICS, pipelineVariant);
            vkCmdBindDescriptorSets(command,
                VK_PIPELINE_BIND_POINT_GRAPHICS,
                pipeline_->pipelineLayout(),
                0,
                1,
                resources_->frameUniformSetPtr(frames_->currentFrame()),
                0,
                nullptr);
            // Same stale-scissor guard as drawMesh's switch block.
            {
                const VkExtent2D    extent = swapchain_->extent();
                const std::uint32_t width
                    = viewportWidth_ != 0 ? std::min(viewportWidth_, extent.width) : extent.width;
                const std::uint32_t height
                    = viewportHeight_ != 0 ? std::min(viewportHeight_, extent.height) : extent.height;
                const VkRect2D scissor{{0, 0}, {width, height}};
                vkCmdSetScissor(command, 0, 1, &scissor);
            }
            lastBoundPipeline_       = BoundPipeline::Mesh;
            lastMeshDepthWrite_      = wantDepthWrite;
            lastMeshTwoSided_        = wantTwoSided;
            lastMeshCwWinding_       = wantCwWinding;
            lastMeshTransparent_     = wantTransparent;
            hasLastPushConstants_    = false;
            hasLastFurPushConstants_ = false;
        }
        PushConstants   push;
        push.model[0]             = 1.0f;
        push.model[5]             = 1.0f;
        push.model[10]            = 1.0f;
        push.model[15]            = 1.0f; // instance model is identity; real matrices come from the stream
        push.baseColorFactor[0]   = material.baseColor[0];
        push.baseColorFactor[1]   = material.baseColor[1];
        push.baseColorFactor[2]   = material.baseColor[2];
        push.baseColorFactor[3]   = 1.0f;
        push.metallicRoughness[0] = material.metallicFactor;
        push.metallicRoughness[1] = material.roughnessFactor;
        push.metallicRoughness[2] = material.normalScale;
        push.metallicRoughness[3] = material.occlusionStrength;
        push.emissive[0]          = material.emissiveColor[0];
        push.emissive[1]          = material.emissiveColor[1];
        push.emissive[2]          = material.emissiveColor[2];
        push.emissive[3]          = material.unlit ? 1.0f : 0.0f;
        push.cloth[0]             = glm::clamp(material.sheenFactor, 0.0f, 1.0f);
        push.cloth[1]             = material.doubleSided ? 1.0f : 0.0f;
        // Alpha cutout applies to opaque textured draws only (see
        // drawMesh's push block).
        push.cloth[2]             = material.opacity < 1.0f ? 0.0f : glm::clamp(material.alphaCutoff, 0.0f, 1.0f);
        push.cloth[3]             = glm::clamp(material.opacity, 0.0f, 1.0f);
        if (!hasLastPushConstants_ || std::memcmp(&push, &lastPushConstants_, sizeof(PushConstants)) != 0)
        {
            vkCmdPushConstants(command,
                pipeline_->pipelineLayout(),
                VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT,
                0,
                sizeof(PushConstants),
                &push);
            lastPushConstants_    = push;
            hasLastPushConstants_ = true;
        }

        const VkDescriptorSet materialSet = resources_->materialSet(material);
        if (materialSet != lastBoundMaterialSet_)
        {
            vkCmdBindDescriptorSets(command,
                VK_PIPELINE_BIND_POINT_GRAPHICS,
                pipeline_->pipelineLayout(),
                1,
                1,
                &materialSet,
                0,
                nullptr);
            lastBoundMaterialSet_ = materialSet;
        }
        // The material extension block (set 2; see drawMesh's twin block).
        {
            const std::uint32_t extensionOffset
                = resources_->acquireMaterialExtension(frames_->currentFrame(), material);
            if (extensionOffset != lastMaterialExtensionOffset_)
            {
                const VkDescriptorSet extensionSet = resources_->materialExtensionSet(frames_->currentFrame());
                vkCmdBindDescriptorSets(command,
                    VK_PIPELINE_BIND_POINT_GRAPHICS,
                    pipeline_->pipelineLayout(),
                    2,
                    1,
                    &extensionSet,
                    1,
                    &extensionOffset);
                lastMaterialExtensionOffset_ = extensionOffset;
            }
        }
        if (mesh != lastBoundMesh_)
        {
            const VkDeviceSize offset = 0;
            vkCmdBindVertexBuffers(command, 0, 1, &vulkanMesh->vertexBuffer, &offset);
            vkCmdBindIndexBuffer(command, vulkanMesh->indexBuffer, 0, VK_INDEX_TYPE_UINT32);
            lastBoundMesh_ = mesh;
        }
        if (!hasLastBoundInstanceBuffer_ || lastBoundInstanceOffset_ != firstInstanceOffset)
        {
            vkCmdBindVertexBuffers(command, 1, 1, &instanceBuffer.buffer, &firstInstanceOffset);
            lastBoundInstanceOffset_    = firstInstanceOffset;
            hasLastBoundInstanceBuffer_ = true;
        }
        vkCmdDrawIndexed(command, vulkanMesh->indexCount, visibleCount, 0, 0, 0);
        const std::uint64_t triangles = static_cast<std::uint64_t>(vulkanMesh->indexCount / 3) * visibleCount;
        statistics_.trianglesSubmitted += triangles;
        statistics_.trianglesRasterized += triangles;
    }

    if (streamOverflow)
    {
        const auto isFiniteMatrix = [](const float *matrix)
        {
            for (std::size_t component = 0; component < 16; ++component)
            {
                if (!std::isfinite(matrix[component]))
                {
                    return false;
                }
            }
            return true;
        };
        const auto isVisible = [this, vulkanMesh](const float *matrixData)
        {
            if (!frustumCullingEnabled_ || !cameraInitialized_ || !vulkanMesh->boundsValid
                || vulkanMesh->indexCount < 12)
            {
                return true;
            }
            const glm::mat4 model = glm::make_mat4(matrixData);
            const glm::vec3 localCenter(
                vulkanMesh->boundsCenter[0], vulkanMesh->boundsCenter[1], vulkanMesh->boundsCenter[2]);
            const glm::vec4 worldCenter = model * glm::vec4(localCenter, 1.0f);
            const glm::vec3 basisX      = glm::vec3(model[0]);
            const glm::vec3 basisY      = glm::vec3(model[1]);
            const glm::vec3 basisZ      = glm::vec3(model[2]);
            const float     worldScale
                = std::sqrt(glm::dot(basisX, basisX) + glm::dot(basisY, basisY) + glm::dot(basisZ, basisZ));
            const float worldRadius = vulkanMesh->boundsRadius * worldScale;
            return !sphereOutsideFrustum(frustumPlanes_.data(), worldCenter, worldRadius);
        };
        std::uint32_t skipped = 0;
        for (std::uint32_t index = 0; index < instanceCount; ++index)
        {
            const float *matrixData = modelMatrices + static_cast<std::size_t>(index) * 16u;
            if (!isFiniteMatrix(matrixData) || !isVisible(matrixData))
            {
                continue;
            }
            if (skipped < visibleCount)
            {
                ++skipped;
                continue;
            }
            drawMesh(mesh, matrixData, material);
        }
    }
}

// One fur layer stack (shell texturing): the mesh redrawn layerCount times
// with per-layer displacement push constants, alpha-blended over the opaque
// base surface. Layers go out in ascending order (innermost first): that IS
// back-to-front compositing for nested outward-facing shells, and the base
// surface's depth rejects the far-side shells. No draw sorting, no batching
// happens here by design - the submission order is the compositing order.
void VulkanBackend::drawFur(MeshHandle mesh, const float *modelMatrix, const MeshMaterial &material,
    const FurLayerParams &params)
{
    if (!frameActive_ || modelMatrix == nullptr)
    {
        return;
    }
    const auto *vulkanMesh = resources_->meshFor(mesh);
    if (vulkanMesh == nullptr || vulkanMesh->indexCount == 0)
    {
        return;
    }

    // Draw at most 64 layers regardless of the caller's request: a corrupted
    // FurLayerParams must not turn one draw call into a pathological loop.
    const std::uint32_t layerCount = std::clamp(params.layerCount, 0u, 64u);
    if (layerCount == 0)
    {
        return;
    }

    if (frustumCullingEnabled_ && cameraInitialized_ && vulkanMesh->boundsValid && vulkanMesh->indexCount >= 12)
    {
        // Same sphere-vs-plane cull as drawMesh, with the fur height added to
        // the radius so displaced shells are not culled while their base
        // surface is visible.
        const glm::mat4 model = glm::make_mat4(modelMatrix);
        const glm::vec3 localCenter(
            vulkanMesh->boundsCenter[0], vulkanMesh->boundsCenter[1], vulkanMesh->boundsCenter[2]);
        const glm::vec4 worldCenter = model * glm::vec4(localCenter, 1.0f);
        const glm::vec3 basisX      = glm::vec3(model[0]);
        const glm::vec3 basisY      = glm::vec3(model[1]);
        const glm::vec3 basisZ      = glm::vec3(model[2]);
        const float     worldScale
            = std::sqrt(glm::dot(basisX, basisX) + glm::dot(basisY, basisY) + glm::dot(basisZ, basisZ));
        const float worldRadius = (vulkanMesh->boundsRadius + std::max(params.furHeight, 0.0f)) * worldScale;
        if (sphereOutsideFrustum(frustumPlanes_.data(), worldCenter, worldRadius))
        {
            return;
        }
    }

    VkCommandBuffer command = frames_->commandBuffer();
    if (lastBoundPipeline_ != BoundPipeline::Fur)
    {
        vkCmdBindPipeline(command, VK_PIPELINE_BIND_POINT_GRAPHICS, pipeline_->furPipeline());
        // Set 0 (frame uniform) follows the pipeline switch - the overlay
        // layout owned it for its pass and the mesh layout's set 0 is a
        // different set object.
        vkCmdBindDescriptorSets(command,
            VK_PIPELINE_BIND_POINT_GRAPHICS,
            pipeline_->furPipelineLayout(),
            0,
            1,
            resources_->frameUniformSetPtr(frames_->currentFrame()),
            0,
            nullptr);
        lastBoundPipeline_    = BoundPipeline::Fur;
        hasLastPushConstants_ = false; // different push layout; re-push on the next mesh draw
    }

    FurPushConstants push;
    std::memcpy(push.model, modelMatrix, sizeof(push.model));
    push.baseColorFactor[0]   = material.baseColor[0];
    push.baseColorFactor[1]   = material.baseColor[1];
    push.baseColorFactor[2]   = material.baseColor[2];
    push.baseColorFactor[3]   = 1.0f;
    // Fur reinterprets the material's metallic/roughness factors as its own
    // density/fade knobs (see FurPushConstants and fur.frag).
    push.metallicRoughness[0] = material.metallicFactor;
    push.metallicRoughness[1] = material.roughnessFactor;
    push.metallicRoughness[2] = std::max(params.densityBoost, 0.0f);
    push.metallicRoughness[3] = 1.0f; // overwritten per layer below
    push.emissive[0]          = material.emissiveColor[0];
    push.emissive[1]          = material.emissiveColor[1];
    push.emissive[2]          = material.emissiveColor[2];
    push.emissive[3]          = material.unlit ? 1.0f : 0.0f;
    push.fur[1]               = static_cast<float>(layerCount);
    push.fur[2]               = params.furHeight;
    push.fur[3]               = params.gravityStrength;

    const VkDescriptorSet materialSet = resources_->materialSet(material);
    if (materialSet != lastBoundMaterialSet_)
    {
        vkCmdBindDescriptorSets(
            command, VK_PIPELINE_BIND_POINT_GRAPHICS, pipeline_->furPipelineLayout(), 1, 1, &materialSet, 0, nullptr);
        lastBoundMaterialSet_ = materialSet;
    }
    if (mesh != lastBoundMesh_)
    {
        const VkDeviceSize offset = 0;
        vkCmdBindVertexBuffers(command, 0, 1, &vulkanMesh->vertexBuffer, &offset);
        vkCmdBindIndexBuffer(command, vulkanMesh->indexBuffer, 0, VK_INDEX_TYPE_UINT32);
        lastBoundMesh_ = mesh;
    }
    if (!hasLastBoundInstanceBuffer_ || lastBoundInstanceOffset_ != 0)
    {
        const InstanceBuffer &instanceBuffer = instanceBuffers_[frames_->currentFrame()];
        const VkDeviceSize    offset         = 0;
        vkCmdBindVertexBuffers(command, 1, 1, &instanceBuffer.buffer, &offset);
        lastBoundInstanceOffset_    = 0;
        hasLastBoundInstanceBuffer_ = true;
    }

    for (std::uint32_t layer = 1; layer <= layerCount; ++layer)
    {
        push.fur[1]               = static_cast<float>(layerCount);
        push.fur[0]               = static_cast<float>(layer);
        push.metallicRoughness[3] = layer == layerCount ? std::clamp(params.outerLayerFade, 0.0f, 1.0f) : 1.0f;
        if (!hasLastFurPushConstants_ || std::memcmp(&push, &lastFurPushConstants_, sizeof(FurPushConstants)) != 0)
        {
            vkCmdPushConstants(command,
                pipeline_->furPipelineLayout(),
                VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT,
                0,
                sizeof(FurPushConstants),
                &push);
            lastFurPushConstants_ = push;
        }
        vkCmdDrawIndexed(command, vulkanMesh->indexCount, 1, 0, 0, 0);
        const std::uint64_t triangles = vulkanMesh->indexCount / 3;
        statistics_.trianglesSubmitted += triangles;
        statistics_.trianglesRasterized += triangles;
    }
}

// Fur layer stack across several instances: the instance matrices stream once
// (frustum-culled like drawMeshInstances), then each layer issues one
// instanced draw over the streamed run. Instances that overflow the stream
// fall back to per-instance drawFur calls.
void VulkanBackend::drawFurInstances(MeshHandle mesh, const float *modelMatrices, std::uint32_t instanceCount,
    const MeshMaterial &material, const FurLayerParams &params)
{
    if (!frameActive_ || modelMatrices == nullptr || instanceCount == 0)
    {
        return;
    }
    const auto *vulkanMesh = resources_->meshFor(mesh);
    if (vulkanMesh == nullptr || vulkanMesh->indexCount == 0 || frames_->currentFrame() >= instanceBuffers_.size())
    {
        return;
    }

    const std::uint32_t layerCount = std::clamp(params.layerCount, 0u, 64u);
    if (layerCount == 0)
    {
        return;
    }

    VkDeviceSize  firstInstanceOffset = 0;
    bool          streamOverflow      = false;
    std::uint32_t visibleCount        = streamInstanceMatrices(vulkanMesh->boundsValid,
        vulkanMesh->boundsRadius,
        vulkanMesh->boundsCenter,
        vulkanMesh->indexCount,
        modelMatrices,
        instanceCount,
        &firstInstanceOffset,
        &streamOverflow);

    if (visibleCount != 0)
    {
        VkCommandBuffer command = frames_->commandBuffer();
        if (lastBoundPipeline_ != BoundPipeline::Fur)
        {
            vkCmdBindPipeline(command, VK_PIPELINE_BIND_POINT_GRAPHICS, pipeline_->furPipeline());
            // See drawFur's switch block: set 0 (frame uniform) follows the
            // pipeline switch.
            vkCmdBindDescriptorSets(command,
                VK_PIPELINE_BIND_POINT_GRAPHICS,
                pipeline_->furPipelineLayout(),
                0,
                1,
                resources_->frameUniformSetPtr(frames_->currentFrame()),
                0,
                nullptr);
            lastBoundPipeline_    = BoundPipeline::Fur;
            hasLastPushConstants_ = false;
        }

        FurPushConstants push;
        push.model[0]             = 1.0f;
        push.model[5]             = 1.0f;
        push.model[10]            = 1.0f;
        push.model[15]            = 1.0f; // instance model is identity; real matrices come from the stream
        push.baseColorFactor[0]   = material.baseColor[0];
        push.baseColorFactor[1]   = material.baseColor[1];
        push.baseColorFactor[2]   = material.baseColor[2];
        push.baseColorFactor[3]   = 1.0f;
        push.metallicRoughness[0] = material.metallicFactor;
        push.metallicRoughness[1] = material.roughnessFactor;
        push.metallicRoughness[2] = std::max(params.densityBoost, 0.0f);
        push.metallicRoughness[3] = 1.0f;
        push.emissive[0]          = material.emissiveColor[0];
        push.emissive[1]          = material.emissiveColor[1];
        push.emissive[2]          = material.emissiveColor[2];
        push.emissive[3]          = material.unlit ? 1.0f : 0.0f;
        push.fur[1]               = static_cast<float>(layerCount);
        push.fur[2]               = params.furHeight;
        push.fur[3]               = params.gravityStrength;

        const VkDescriptorSet materialSet = resources_->materialSet(material);
        if (materialSet != lastBoundMaterialSet_)
        {
            vkCmdBindDescriptorSets(command,
                VK_PIPELINE_BIND_POINT_GRAPHICS,
                pipeline_->furPipelineLayout(),
                1,
                1,
                &materialSet,
                0,
                nullptr);
            lastBoundMaterialSet_ = materialSet;
        }
        if (mesh != lastBoundMesh_)
        {
            const VkDeviceSize offset = 0;
            vkCmdBindVertexBuffers(command, 0, 1, &vulkanMesh->vertexBuffer, &offset);
            vkCmdBindIndexBuffer(command, vulkanMesh->indexBuffer, 0, VK_INDEX_TYPE_UINT32);
            lastBoundMesh_ = mesh;
        }
        if (!hasLastBoundInstanceBuffer_ || lastBoundInstanceOffset_ != firstInstanceOffset)
        {
            const InstanceBuffer &instanceBuffer = instanceBuffers_[frames_->currentFrame()];
            vkCmdBindVertexBuffers(command, 1, 1, &instanceBuffer.buffer, &firstInstanceOffset);
            lastBoundInstanceOffset_    = firstInstanceOffset;
            hasLastBoundInstanceBuffer_ = true;
        }
        for (std::uint32_t layer = 1; layer <= layerCount; ++layer)
        {
            push.fur[0]               = static_cast<float>(layer);
            push.metallicRoughness[3] = layer == layerCount ? std::clamp(params.outerLayerFade, 0.0f, 1.0f) : 1.0f;
            if (!hasLastFurPushConstants_ || std::memcmp(&push, &lastFurPushConstants_, sizeof(FurPushConstants)) != 0)
            {
                vkCmdPushConstants(command,
                    pipeline_->furPipelineLayout(),
                    VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT,
                    0,
                    sizeof(FurPushConstants),
                    &push);
                lastFurPushConstants_    = push;
                hasLastFurPushConstants_ = true;
            }
            vkCmdDrawIndexed(command, vulkanMesh->indexCount, visibleCount, 0, 0, 0);
            const std::uint64_t triangles
                = static_cast<std::uint64_t>(vulkanMesh->indexCount / 3) * visibleCount;
            statistics_.trianglesSubmitted += triangles;
            statistics_.trianglesRasterized += triangles;
        }
    }

    if (streamOverflow)
    {
        // Overflowed instances fall back to per-instance fur stacks, skipping
        // the ones already drawn from the stream (same re-walk as
        // drawMeshInstances: invisible instances are neither streamed nor
        // drawn, so they must not consume a skip slot).
        const auto isVisible = [this, vulkanMesh](const float *matrixData)
        {
            if (!frustumCullingEnabled_ || !cameraInitialized_ || !vulkanMesh->boundsValid
                || vulkanMesh->indexCount < 12)
            {
                return true;
            }
            const glm::mat4 model = glm::make_mat4(matrixData);
            const glm::vec3 localCenter(
                vulkanMesh->boundsCenter[0], vulkanMesh->boundsCenter[1], vulkanMesh->boundsCenter[2]);
            const glm::vec4 worldCenter = model * glm::vec4(localCenter, 1.0f);
            const glm::vec3 basisX      = glm::vec3(model[0]);
            const glm::vec3 basisY      = glm::vec3(model[1]);
            const glm::vec3 basisZ      = glm::vec3(model[2]);
            const float     worldScale
                = std::sqrt(glm::dot(basisX, basisX) + glm::dot(basisY, basisY) + glm::dot(basisZ, basisZ));
            const float worldRadius = vulkanMesh->boundsRadius * worldScale;
            return !sphereOutsideFrustum(frustumPlanes_.data(), worldCenter, worldRadius);
        };
        std::uint32_t skipped = 0;
        for (std::uint32_t index = 0; index < instanceCount; ++index)
        {
            const float *matrixData = modelMatrices + static_cast<std::size_t>(index) * 16u;
            bool         finite     = true;
            for (std::size_t component = 0; component < 16; ++component)
            {
                if (!std::isfinite(matrixData[component]))
                {
                    finite = false;
                    break;
                }
            }
            if (!finite || !isVisible(matrixData))
            {
                continue;
            }
            if (skipped < visibleCount)
            {
                ++skipped;
                continue;
            }
            drawFur(mesh, matrixData, material, params);
        }
    }
}

// Allocates the per-slot instance streams, pre-writing an identity matrix at
// offset 0 for non-instanced draws. Halves the requested capacity (down to a
// 1 MiB floor) until allocation succeeds.
bool VulkanBackend::createInstanceBuffers()
{
    if (device_ == nullptr)
    {
        return false;
    }
    constexpr VkDeviceSize minimumCapacity = 1ull * 1024ull * 1024ull;
    constexpr float        identity[16]    = {
        1.0f,
        0.0f,
        0.0f,
        0.0f,
        0.0f,
        1.0f,
        0.0f,
        0.0f,
        0.0f,
        0.0f,
        1.0f,
        0.0f,
        0.0f,
        0.0f,
        0.0f,
        1.0f,
    };

    while (true)
    {
        // The retry loop destroys and clears the vector on failure, so the
        // slots must be re-established at the top of every iteration: an
        // empty vector would leave the allocation loop with nothing to
        // allocate for and report success with zero instance buffers (the
        // draw paths would then index the empty vector).
        instanceBuffers_.resize(framesInFlight_);
        bool allocationSucceeded = true;
        for (InstanceBuffer &buffer : instanceBuffers_)
        {
            if (!device_->createBuffer(instanceBufferCapacity_,
                    VK_BUFFER_USAGE_VERTEX_BUFFER_BIT,
                    BufferMemoryIntent::HostSequentialWrite,
                    &buffer.buffer,
                    &buffer.allocation)
                || !device_->mapAllocation(buffer.allocation, &buffer.mapping))
            {
                allocationSucceeded = false;
                break;
            }
            buffer.capacity = instanceBufferCapacity_;
            buffer.cursor   = sizeof(identity);
            std::memcpy(buffer.mapping, identity, sizeof(identity));
            if (!device_->flushAllocation(buffer.allocation))
            {
                allocationSucceeded = false;
                break;
            }
        }
        if (allocationSucceeded)
        {
            return true;
        }

        destroyInstanceBuffers();
        if (instanceBufferCapacity_ <= minimumCapacity)
        {
            std::fprintf(stderr, "renderer module: could not allocate a 1 MiB per-frame instance stream\n");
            return false;
        }
        instanceBufferCapacity_ = std::max(minimumCapacity, instanceBufferCapacity_ / 2u);
        std::fprintf(stderr,
            "renderer module: instance stream allocation failed; retrying at %.1f MiB per frame\n",
            static_cast<double>(instanceBufferCapacity_) / (1024.0 * 1024.0));
    }
}

void VulkanBackend::destroyInstanceBuffers() noexcept
{
    if (device_ == nullptr)
    {
        return;
    }
    for (InstanceBuffer &buffer : instanceBuffers_)
    {
        if (buffer.mapping != nullptr)
        {
            device_->unmapAllocation(buffer.allocation);
        }
        if (buffer.buffer != VK_NULL_HANDLE)
        {
            device_->destroyBuffer(buffer.buffer, buffer.allocation);
        }
        buffer = {};
    }
    instanceBuffers_.clear();
}

// Grows (doubling from 64 KiB) the frame slot's persistent-mapped transfer
// staging buffer when the incoming vertex stream no longer fits. Earlier
// updates recorded this frame keep working: their bytes are carried over to
// the new buffer at the same offsets, and the replaced buffer moves to the
// retired list - its copies already reference it, so it is destroyed only
// once the slot's next beginFrame proves those copies complete.
bool VulkanBackend::ensureDynamicMeshStaging(std::uint32_t frameIndex, VkDeviceSize bytes)
{
    if (device_ == nullptr || frameIndex >= dynamicMeshStaging_.size() || bytes == 0)
    {
        return false;
    }
    DynamicMeshStaging &staging = dynamicMeshStaging_[frameIndex];
    // The incoming update lands at the cursor, so the buffer must hold the
    // bytes already streamed this frame PLUS the new ones - capacity against
    // the update size alone would pass while the memcpy below runs past the
    // mapping on every update after the first.
    const VkDeviceSize maximumSafe = std::numeric_limits<VkDeviceSize>::max() / 2;
    if (staging.cursor > maximumSafe || bytes > maximumSafe - staging.cursor)
    {
        return false;
    }
    const VkDeviceSize needed = staging.cursor + bytes;
    if (staging.capacity >= needed && staging.buffer != VK_NULL_HANDLE && staging.mapping != nullptr)
    {
        return true;
    }
    VkDeviceSize newCapacity = std::max<VkDeviceSize>(64 * 1024, staging.capacity);
    while (newCapacity < needed)
    {
        newCapacity *= 2;
    }
    VkBuffer      newBuffer     = VK_NULL_HANDLE;
    VmaAllocation newAllocation = nullptr;
    void         *newMapping    = nullptr;
    if (!device_->createBuffer(newCapacity,
            VK_BUFFER_USAGE_TRANSFER_SRC_BIT,
            BufferMemoryIntent::HostSequentialWrite,
            &newBuffer,
            &newAllocation)
        || !device_->mapAllocation(newAllocation, &newMapping))
    {
        if (newBuffer != VK_NULL_HANDLE)
        {
            device_->destroyBuffer(newBuffer, newAllocation);
        }
        return false;
    }
    if (staging.cursor != 0 && staging.mapping != nullptr)
    {
        std::memcpy(newMapping, staging.mapping, static_cast<std::size_t>(staging.cursor));
        (void)device_->flushAllocation(newAllocation, 0, staging.cursor);
    }
    if (staging.buffer != VK_NULL_HANDLE)
    {
        if (staging.mapping != nullptr)
        {
            device_->unmapAllocation(staging.allocation);
        }
        try
        {
            staging.retired.push_back({staging.buffer, staging.allocation});
        }
        catch (const std::bad_alloc &)
        {
            // The grow itself succeeded; keep the old buffer alive by
            // dropping it from the active slot instead of destroying it
            // under recorded copies. It leaks until backend teardown, which
            // is strictly safer than a use-after-destroy.
        }
    }
    staging.buffer     = newBuffer;
    staging.allocation = newAllocation;
    staging.mapping    = newMapping;
    staging.capacity   = newCapacity;
    return true;
}

// Frees the staging buffers a growth step replaced on this frame slot. The
// slot's command buffer completed during retirement (the beginFrame slot
// wait), so no recorded copy can still reference them.
void VulkanBackend::retireDynamicMeshStaging(std::uint32_t frameIndex)
{
    if (device_ == nullptr || frameIndex >= dynamicMeshStaging_.size())
    {
        return;
    }
    DynamicMeshStaging &staging = dynamicMeshStaging_[frameIndex];
    for (const DynamicMeshStaging::RetiredBuffer &retired : staging.retired)
    {
        device_->destroyBuffer(retired.buffer, retired.allocation);
    }
    staging.retired.clear();
    staging.cursor = 0; // the slot's command buffer restarted; the ring starts over
}

void VulkanBackend::destroyDynamicMeshStaging() noexcept
{
    if (device_ == nullptr)
    {
        return;
    }
    for (DynamicMeshStaging &staging : dynamicMeshStaging_)
    {
        if (staging.mapping != nullptr)
        {
            device_->unmapAllocation(staging.allocation);
        }
        if (staging.buffer != VK_NULL_HANDLE)
        {
            device_->destroyBuffer(staging.buffer, staging.allocation);
        }
        for (const DynamicMeshStaging::RetiredBuffer &retired : staging.retired)
        {
            device_->destroyBuffer(retired.buffer, retired.allocation);
        }
        staging.retired.clear();
        staging = {};
    }
    dynamicMeshStaging_.clear();
}

// Streams one mesh's new vertex data through this frame slot's staging
// buffer and records the device copy plus the transfer -> vertex-input
// barrier into the frame's command buffer, so every later draw in the same
// submission that binds the mesh sees the new data. Recording inside the
// consuming frame keeps the copy, the barrier, and the draws ordered on the
// graphics queue - no cross-queue synchronization and no pipeline drain on
// the update path.
// Transfer commands (vkCmdCopyBuffer) are illegal INSIDE a render pass
// instance - a legacy render pass or a dynamic rendering scope alike - so
// the recording suspends the drawing scope first and resumes it with LOAD
// operations afterwards; the frame's already-drawn contents survive, and
// every binding cache resets at the resume as though a new frame began.
bool VulkanBackend::recordDynamicMeshUpdate(
    MeshHandle mesh, const void *vertices, std::uint32_t vertexCount, RenderError *error)
{
    if (!frameActive_ || device_ == nullptr || frames_ == nullptr || resources_ == nullptr)
    {
        reportError(error, RenderError::InvalidHandle);
        return false;
    }
    VkBuffer     destination = VK_NULL_HANDLE;
    VkDeviceSize vertexBytes  = 0;
    if (!resources_->prepareMeshVertexUpdate(mesh, vertices, vertexCount, &destination, &vertexBytes, error))
    {
        return false;
    }
    const std::uint32_t frameIndex = frames_->currentFrame();
    if (!ensureDynamicMeshStaging(frameIndex, vertexBytes))
    {
        std::fprintf(stderr, "renderer module: could not allocate dynamic mesh staging memory\n");
        reportError(error, RenderError::CreationFailed);
        return false;
    }
    DynamicMeshStaging &staging = dynamicMeshStaging_[frameIndex];
    std::memcpy(static_cast<std::uint8_t *>(staging.mapping) + staging.cursor, vertices,
        static_cast<std::size_t>(vertexBytes));
    if (!device_->flushAllocation(staging.allocation, staging.cursor, vertexBytes))
    {
        std::fprintf(stderr, "renderer module: could not flush dynamic mesh staging memory\n");
        reportError(error, RenderError::CreationFailed);
        return false;
    }
    VkCommandBuffer command = frames_->commandBuffer();
    // The drawing scope must be suspended while the transfer records; a
    // flush that runs before beginFrame opens the scope records the copy
    // ahead of the pass instead, where no suspension is needed.
    const bool scopeWasActive = drawingScopeActive_;
    if (scopeWasActive)
    {
        suspendDrawingScope(command);
    }
    const VkBufferCopy copy{staging.cursor, 0, vertexBytes};
    vkCmdCopyBuffer(command, staging.buffer, destination, 1, &copy);
    const VkBufferMemoryBarrier toVertexRead{
        .sType               = VK_STRUCTURE_TYPE_BUFFER_MEMORY_BARRIER,
        .pNext               = nullptr,
        .srcAccessMask       = VK_ACCESS_TRANSFER_WRITE_BIT,
        .dstAccessMask       = VK_ACCESS_VERTEX_ATTRIBUTE_READ_BIT,
        .srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED,
        .dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED,
        .buffer              = destination,
        .offset              = 0,
        .size                = vertexBytes,
    };
    vkCmdPipelineBarrier(command,
        VK_PIPELINE_STAGE_TRANSFER_BIT,
        VK_PIPELINE_STAGE_VERTEX_INPUT_BIT,
        0,
        0,
        nullptr,
        1,
        &toVertexRead,
        0,
        nullptr);
    staging.cursor += vertexBytes;
    if (scopeWasActive)
    {
        resumeDrawingScope(command);
    }
    reportError(error, RenderError::None);
    return true;
}

// Ends the frame's active drawing scope so transfer work can record: the
// vkCmdEndRenderPass / vkCmdEndRendering pair endFrame itself uses (the
// legacy instance leaves the swapchain image in PRESENT_SRC_KHR per its
// finalLayout, the dynamic scope keeps COLOR_ATTACHMENT_OPTIMAL).
void VulkanBackend::suspendDrawingScope(VkCommandBuffer command)
{
    if (pipeline_->dynamicRenderingEnabled())
    {
        vkCmdEndRendering(command);
    }
    else
    {
        vkCmdEndRenderPass(command);
    }
    drawingScopeActive_ = false;
}

// Re-begins the drawing scope after a suspension with LOAD operations so the
// frame's already-drawn contents survive, then rebinds the drawing state
// exactly as beginFrame does. The legacy path uses the render-pass resume
// twin (compatible attachments, so the framebuffers rebind); the dynamic
// path redeclares the same inline attachments with LOAD. Neither path may
// assume any command-buffer state survived the scope boundary, so the mesh
// pipeline, viewport, scissor, set-0 descriptors rebind and every binding
// cache resets to its beginFrame value.
void VulkanBackend::resumeDrawingScope(VkCommandBuffer command)
{
    const std::uint32_t frameIndex = frames_->currentFrame();
    if (pipeline_->dynamicRenderingEnabled())
    {
        // Same attachments the frame's begin declared (the MSAA color
        // attachment with its resolve target, the slot's depth attachment)
        // with LOAD operations: the drawn contents survive, and the
        // end-of-frame present transition in endFrame is unchanged.
        VkRenderingAttachmentInfo colorAtt{
            .sType              = VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO,
            .pNext              = nullptr,
            .imageView          = swapchain_->colorView(frameIndex, currentImageIndex_),
            .imageLayout        = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL,
            .resolveMode        = VK_RESOLVE_MODE_NONE,
            .resolveImageView   = VK_NULL_HANDLE,
            .resolveImageLayout = VK_IMAGE_LAYOUT_UNDEFINED,
            .loadOp             = VK_ATTACHMENT_LOAD_OP_LOAD,
            .storeOp            = VK_ATTACHMENT_STORE_OP_STORE,
            .clearValue         = {},
        };
        if (pipeline_->sampleCount() != VK_SAMPLE_COUNT_1_BIT)
        {
            colorAtt.resolveMode        = VK_RESOLVE_MODE_AVERAGE_BIT;
            colorAtt.resolveImageView   = swapchain_->resolveView(currentImageIndex_);
            colorAtt.resolveImageLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
            colorAtt.storeOp            = VK_ATTACHMENT_STORE_OP_DONT_CARE;
        }
        VkRenderingAttachmentInfo depthAtt{
            .sType              = VK_STRUCTURE_TYPE_RENDERING_ATTACHMENT_INFO,
            .pNext              = nullptr,
            .imageView          = swapchain_->depthView(frameIndex),
            .imageLayout        = VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL,
            .resolveMode        = VK_RESOLVE_MODE_NONE,
            .resolveImageView   = VK_NULL_HANDLE,
            .resolveImageLayout = VK_IMAGE_LAYOUT_UNDEFINED,
            .loadOp             = VK_ATTACHMENT_LOAD_OP_LOAD,
            .storeOp            = VK_ATTACHMENT_STORE_OP_DONT_CARE,
            .clearValue         = {},
        };
        const VkRenderingInfo ri{
            .sType                = VK_STRUCTURE_TYPE_RENDERING_INFO,
            .pNext                = nullptr,
            .flags                = 0,
            .renderArea           = {{0, 0}, {swapchain_->extent().width, swapchain_->extent().height}},
            .layerCount           = 1,
            .viewMask             = 0,
            .colorAttachmentCount = 1,
            .pColorAttachments    = &colorAtt,
            .pDepthAttachment     = &depthAtt,
            .pStencilAttachment   = nullptr,
        };
        vkCmdBeginRendering(command, &ri);
    }
    else
    {
        const VkRenderPassBeginInfo resumeBegin{
            .sType           = VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO,
            .pNext           = nullptr,
            .renderPass      = pipeline_->renderPassResume(),
            .framebuffer     = swapchain_->framebuffer(frameIndex, currentImageIndex_),
            .renderArea      = {{0, 0}, {swapchain_->extent().width, swapchain_->extent().height}},
            .clearValueCount = 0, // LOAD operations: nothing to clear
            .pClearValues    = nullptr,
        };
        vkCmdBeginRenderPass(command, &resumeBegin, VK_SUBPASS_CONTENTS_INLINE);
    }

    // The state rebind mirrors beginFrame's post-scope block verbatim.
    vkCmdBindPipeline(command, VK_PIPELINE_BIND_POINT_GRAPHICS, pipeline_->pipeline());
    vkCmdBindDescriptorSets(command,
        VK_PIPELINE_BIND_POINT_GRAPHICS,
        pipeline_->pipelineLayout(),
        0,
        1,
        resources_->frameUniformSetPtr(frames_->currentFrame()),
        0,
        nullptr);
    std::uint32_t width  = viewportWidth_ != 0 ? viewportWidth_ : swapchain_->extent().width;
    std::uint32_t height = viewportHeight_ != 0 ? viewportHeight_ : swapchain_->extent().height;
    width                = std::min(width, swapchain_->extent().width);
    height               = std::min(height, swapchain_->extent().height);
    const VkViewport viewport{0.0f, 0.0f, static_cast<float>(width), static_cast<float>(height), 0.0f, 1.0f};
    const VkRect2D   scissor{{0, 0}, {width, height}};
    vkCmdSetViewport(command, 0, 1, &viewport);
    vkCmdSetScissor(command, 0, 1, &scissor);
    drawingScopeActive_ = true;

    // The binding caches reset exactly as beginFrame does (the comment above
    // the resume's own rebinds): the base CCW mesh pipeline is what the
    // resume rebinds, so the winding cache entry must say so too - a stale
    // CW entry from before the suspension makes the next CW-winding draw skip
    // its pipeline bind and render through the CCW variant (culling flips).
    lastBoundPipeline_          = BoundPipeline::Mesh;
    lastMeshDepthWrite_         = true;
    lastMeshTwoSided_           = false;
    lastMeshCwWinding_          = false;
    lastMeshTransparent_        = false;
    hasLastPushConstants_       = false;
    hasLastFurPushConstants_    = false;
    lastBoundMesh_              = invalidMesh;
    lastBoundMaterialSet_       = VK_NULL_HANDLE;
    lastBoundInstanceOffset_    = 0;
    hasLastBoundInstanceBuffer_ = false;
}

void VulkanBackend::flushPendingMeshUpdates()
{
    for (PendingMeshUpdate &update : pendingMeshUpdates_)
    {
        RenderError updateError = RenderError::None;
        if (!recordDynamicMeshUpdate(update.mesh, update.data.data(), update.vertexCount, &updateError)
            && updateError != RenderError::InvalidMesh)
        {
            std::fprintf(stderr, "renderer module: a deferred mesh vertex update failed to record\n");
        }
    }
    pendingMeshUpdates_.clear();
}

bool VulkanBackend::updateMeshVertices(MeshHandle mesh, const void *vertices, std::uint32_t vertexCount, RenderError *error)
{
    if (mesh == invalidMesh || vertices == nullptr || vertexCount == 0)
    {
        reportError(error, RenderError::InvalidMesh);
        return false;
    }
    if (frameActive_)
    {
        return recordDynamicMeshUpdate(mesh, vertices, vertexCount, error);
    }
    // Between frames: consume the source now (the caller's memory is only
    // borrowed for this call) and record the copy at the start of the next
    // frame, before any draw can bind the mesh.
    try
    {
        PendingMeshUpdate update;
        update.mesh        = mesh;
        update.vertexCount = vertexCount;
        update.data.resize(static_cast<std::size_t>(vertexCount) * meshVertexFloatCount * sizeof(float));
        std::memcpy(update.data.data(), vertices, update.data.size());
        pendingMeshUpdates_.push_back(std::move(update));
        reportError(error, RenderError::None);
        return true;
    }
    catch (const std::bad_alloc &)
    {
        reportError(error, RenderError::CreationFailed);
        return false;
    }
}

// Grows (doubling from 4 KiB) a persistent-mapped vertex/index pair when the
// incoming overlay data no longer fits.
bool VulkanBackend::ensureOverlayBuffers(std::uint32_t frameIndex, VkDeviceSize vertexBytes, VkDeviceSize indexBytes)
{
    if (device_ == nullptr || frameIndex >= overlayBuffers_.size())
        return false;
    OverlayBuffer &buffers = overlayBuffers_[frameIndex];

    const auto grow = [this](VkDeviceSize    required,
                          VkBufferUsageFlags usage,
                          VkBuffer          &buffer,
                          VmaAllocation     &allocation,
                          void             *&mapping,
                          VkDeviceSize      &capacity,
                          std::vector<OverlayBuffer::RetiredBuffer> &retiredOut)
    {
        if (required <= capacity && buffer != VK_NULL_HANDLE && mapping != nullptr)
            return true;
        if (required == 0)
            return true;
        VkDeviceSize newCapacity = std::max<VkDeviceSize>(4096, capacity);
        while (newCapacity < required)
        {
            if (newCapacity > std::numeric_limits<VkDeviceSize>::max() / 2)
            {
                newCapacity = required;
                break;
            }
            newCapacity *= 2;
        }
        VkBuffer      newBuffer     = VK_NULL_HANDLE;
        VmaAllocation newAllocation = nullptr;
        void         *newMapping    = nullptr;
        if (!device_->createBuffer(
                newCapacity, usage, BufferMemoryIntent::HostSequentialWrite, &newBuffer, &newAllocation)
            || !device_->mapAllocation(newAllocation, &newMapping))
        {
            if (newBuffer != VK_NULL_HANDLE)
                device_->destroyBuffer(newBuffer, newAllocation);
            return false;
        }
        if (mapping != nullptr)
            device_->unmapAllocation(allocation);
        if (buffer != VK_NULL_HANDLE)
        {
            // The replaced buffer must survive until the slot's next
            // beginFrame: earlier drawOverlay calls this frame already
            // recorded commands that bind it, and destroying it now would
            // leave those commands referencing freed memory. A retired-list
            // push failure (bad_alloc) leaks the buffer to teardown instead
            // - strictly safer than a use-after-destroy.
            try
            {
                retiredOut.push_back({buffer, allocation});
            }
            catch (const std::bad_alloc &)
            {
            }
        }
        buffer     = newBuffer;
        allocation = newAllocation;
        mapping    = newMapping;
        capacity   = newCapacity;
        return true;
    };

    return grow(vertexBytes,
               VK_BUFFER_USAGE_VERTEX_BUFFER_BIT,
               buffers.vertexBuffer,
               buffers.vertexAllocation,
               buffers.vertexMapping,
               buffers.vertexCapacity,
               buffers.retired)
        && grow(indexBytes,
            VK_BUFFER_USAGE_INDEX_BUFFER_BIT,
            buffers.indexBuffer,
            buffers.indexAllocation,
            buffers.indexMapping,
            buffers.indexCapacity,
            buffers.retired);
}

void VulkanBackend::destroyOverlayBuffers() noexcept
{
    if (device_ == nullptr)
        return;
    for (OverlayBuffer &buffers : overlayBuffers_)
    {
        if (buffers.vertexMapping != nullptr)
            device_->unmapAllocation(buffers.vertexAllocation);
        if (buffers.vertexBuffer != VK_NULL_HANDLE)
            device_->destroyBuffer(buffers.vertexBuffer, buffers.vertexAllocation);
        if (buffers.indexMapping != nullptr)
            device_->unmapAllocation(buffers.indexAllocation);
        if (buffers.indexBuffer != VK_NULL_HANDLE)
            device_->destroyBuffer(buffers.indexBuffer, buffers.indexAllocation);
        for (const OverlayBuffer::RetiredBuffer &retired : buffers.retired)
        {
            device_->destroyBuffer(retired.buffer, retired.allocation);
        }
        buffers.retired.clear();
        buffers = {};
    }
    overlayBuffers_.clear();
}

// Frees the overlay scratch buffers a mid-frame growth step retired on this
// slot. Called from beginFrame after the slot's fence wait, so every command
// that still referenced the replaced buffers has provably completed.
void VulkanBackend::retireOverlayBuffers(std::uint32_t frameIndex)
{
    if (device_ == nullptr || frameIndex >= overlayBuffers_.size())
        return;
    OverlayBuffer &buffers = overlayBuffers_[frameIndex];
    for (const OverlayBuffer::RetiredBuffer &retired : buffers.retired)
    {
        device_->destroyBuffer(retired.buffer, retired.allocation);
    }
    buffers.retired.clear();
    // The slot's previous command buffer completed during the fence wait, so
    // every draw that read the bump-allocated ranges is done: the next
    // frame's calls start from offset 0 again.
    buffers.vertexCursor = 0;
    buffers.indexCursor  = 0;
}

// Overlay pass: copies the vertices/indices into this frame slot's scratch
// buffers, pushes the display->NDC transform (scale + translate as 4 floats),
// then per command sets the scissor from the clip rectangle and binds the
// command's texture as a one-entry material set. resetRenderState rebinds
// everything first (for UI recorders that interleave state changes).
void VulkanBackend::drawOverlay(const OverlayDrawData &data)
{
    if (!frameActive_ || data.vertices == nullptr || data.indices == nullptr || data.commands == nullptr
        || data.vertexCount == 0 || data.indexCount == 0 || data.commandCount == 0
        || !std::isfinite(data.displaySize[0]) || !std::isfinite(data.displaySize[1]) || data.displaySize[0] <= 0.0f
        || data.displaySize[1] <= 0.0f || !std::isfinite(data.framebufferScale[0])
        || !std::isfinite(data.framebufferScale[1]) || data.framebufferScale[0] <= 0.0f
        || data.framebufferScale[1] <= 0.0f)
    {
        return;
    }

    const std::uint32_t frameIndex  = frames_->currentFrame();
    const VkDeviceSize  vertexBytes = static_cast<VkDeviceSize>(data.vertexCount) * sizeof(OverlayVertex);
    const VkDeviceSize  indexBytes  = static_cast<VkDeviceSize>(data.indexCount) * sizeof(std::uint32_t);
    OverlayBuffer &buffers = overlayBuffers_[frameIndex];
    // Bump-allocate this call's ranges after the previous calls' data (the
    // cursors reset at the slot's beginFrame, once its fence proved the
    // previous command buffer complete): a repeated copy at offset 0 would
    // overwrite the data an earlier call's recorded draws still reference at
    // submit. The index base stays 4-byte aligned - vkCmdBindIndexBuffer's
    // offset must be a multiple of the index type's size.
    const VkDeviceSize vertexBase = buffers.vertexCursor;
    const VkDeviceSize indexBase  = (buffers.indexCursor + 3u) & ~static_cast<VkDeviceSize>(3u);
    if (!ensureOverlayBuffers(frameIndex, vertexBase + vertexBytes, indexBase + indexBytes))
        return;
    std::memcpy(static_cast<std::uint8_t *>(buffers.vertexMapping) + vertexBase, data.vertices,
        static_cast<std::size_t>(vertexBytes));
    std::memcpy(static_cast<std::uint8_t *>(buffers.indexMapping) + indexBase, data.indices,
        static_cast<std::size_t>(indexBytes));
    if (!device_->flushAllocation(buffers.vertexAllocation, vertexBase, vertexBytes)
        || !device_->flushAllocation(buffers.indexAllocation, indexBase, indexBytes))
        return;
    buffers.vertexCursor = vertexBase + vertexBytes;
    buffers.indexCursor  = indexBase + indexBytes;

    VkCommandBuffer     command = frames_->commandBuffer();
    const VkExtent2D    extent  = swapchain_->extent();
    const std::uint32_t width   = viewportWidth_ != 0 ? std::min(viewportWidth_, extent.width) : extent.width;
    const std::uint32_t height  = viewportHeight_ != 0 ? std::min(viewportHeight_, extent.height) : extent.height;
    if (width == 0 || height == 0)
        return;

    vkCmdBindPipeline(command, VK_PIPELINE_BIND_POINT_GRAPHICS, pipeline_->overlayPipeline());
    lastBoundPipeline_ = BoundPipeline::Overlay;
    // The overlay pass owns set 0 (its texture sets bind there through the
    // overlay layout), vertex binding 0 and the index buffer for its own
    // draws, and the first 16 bytes of the shared push-constant storage
    // (its display transform). None of the mesh/fur bind caches may survive
    // that: a later mesh draw would skip rebinding on a cache hit and read
    // the overlay's descriptors, vertices and push constants instead. The
    // pipeline-switch blocks in drawMesh/drawFur rebind set 0 with the
    // pipeline; these invalidations make sure every other cached binding
    // rebinds too.
    lastBoundMesh_              = invalidMesh;
    lastBoundMaterialSet_       = VK_NULL_HANDLE;
    hasLastBoundInstanceBuffer_ = false;
    hasLastPushConstants_       = false;
    hasLastFurPushConstants_    = false;
    // The overlay layout's set 0 differs from the mesh layout's set 0, so
    // binding the overlay's texture set disturbs every previously bound set
    // above it - sets 1 AND 2. The extension-offset cache must reset with
    // the rest: a later mesh draw whose offset equals the cached one would
    // otherwise skip the set-2 rebind and draw with no extension block
    // bound (the offset is a dynamic offset INTO the set, not the set
    // itself, so a matching offset says nothing about the binding).
    lastMaterialExtensionOffset_ = 0xFFFFFFFFu;
    const float scale[2]     = {2.0f / data.displaySize[0], 2.0f / data.displaySize[1]};
    const float translate[2] = {-1.0f - data.displayPosition[0] * scale[0], -1.0f - data.displayPosition[1] * scale[1]};
    const float pushConstants[4] = {scale[0], scale[1], translate[0], translate[1]};
    vkCmdPushConstants(command,
        pipeline_->overlayPipelineLayout(),
        VK_SHADER_STAGE_VERTEX_BIT,
        0,
        sizeof(pushConstants),
        pushConstants);

    // Each call binds its own bump-allocated range as the base: the command
    // buffer's recorded vertex offsets and index offsets are relative to it.
    const VkDeviceSize vertexBindOffset = vertexBase;
    const VkDeviceSize indexBindOffset  = indexBase;
    vkCmdBindVertexBuffers(command, 0, 1, &buffers.vertexBuffer, &vertexBindOffset);
    vkCmdBindIndexBuffer(command, buffers.indexBuffer, indexBindOffset, VK_INDEX_TYPE_UINT32);
    const VkViewport viewport{0.0f, 0.0f, static_cast<float>(width), static_cast<float>(height), 0.0f, 1.0f};
    vkCmdSetViewport(command, 0, 1, &viewport);

    MeshMaterial textureMaterial{};

    VkDescriptorSet lastOverlayMaterialSet = VK_NULL_HANDLE;
    for (std::uint32_t commandIndex = 0; commandIndex < data.commandCount; ++commandIndex)
    {
        const OverlayDrawCommand &draw = data.commands[commandIndex];
        if (draw.resetRenderState)
        {
            vkCmdBindPipeline(command, VK_PIPELINE_BIND_POINT_GRAPHICS, pipeline_->overlayPipeline());
            lastBoundPipeline_ = BoundPipeline::Overlay;
            vkCmdPushConstants(command,
                pipeline_->overlayPipelineLayout(),
                VK_SHADER_STAGE_VERTEX_BIT,
                0,
                sizeof(pushConstants),
                pushConstants);
            vkCmdBindVertexBuffers(command, 0, 1, &buffers.vertexBuffer, &vertexBindOffset);
            vkCmdBindIndexBuffer(command, buffers.indexBuffer, indexBindOffset, VK_INDEX_TYPE_UINT32);
            vkCmdSetViewport(command, 0, 1, &viewport);
        }
        if (draw.elementCount == 0 || draw.indexOffset > data.indexCount
            || draw.elementCount > data.indexCount - draw.indexOffset
            || draw.vertexOffset > data.vertexCount
            || draw.vertexOffset > static_cast<std::uint32_t>(std::numeric_limits<std::int32_t>::max()))
        {
            continue;
        }

        const float clipLeft   = (draw.clipRectangle[0] - data.displayPosition[0]) * data.framebufferScale[0];
        const float clipTop    = (draw.clipRectangle[1] - data.displayPosition[1]) * data.framebufferScale[1];
        const float clipRight  = (draw.clipRectangle[2] - data.displayPosition[0]) * data.framebufferScale[0];
        const float clipBottom = (draw.clipRectangle[3] - data.displayPosition[1]) * data.framebufferScale[1];
        if (!std::isfinite(clipLeft) || !std::isfinite(clipTop) || !std::isfinite(clipRight)
            || !std::isfinite(clipBottom))
        {
            continue;
        }
        const float        boundedLeft   = std::clamp(clipLeft, 0.0f, static_cast<float>(width));
        const float        boundedTop    = std::clamp(clipTop, 0.0f, static_cast<float>(height));
        const float        boundedRight  = std::clamp(clipRight, 0.0f, static_cast<float>(width));
        const float        boundedBottom = std::clamp(clipBottom, 0.0f, static_cast<float>(height));
        const std::int32_t x0            = static_cast<std::int32_t>(std::floor(boundedLeft));
        const std::int32_t y0            = static_cast<std::int32_t>(std::floor(boundedTop));
        const std::int32_t x1            = static_cast<std::int32_t>(std::ceil(boundedRight));
        const std::int32_t y1            = static_cast<std::int32_t>(std::ceil(boundedBottom));
        if (x0 >= x1 || y0 >= y1)
            continue;

        const VkRect2D scissor{{x0, y0}, {static_cast<std::uint32_t>(x1 - x0), static_cast<std::uint32_t>(y1 - y0)}};
        vkCmdSetScissor(command, 0, 1, &scissor);

        textureMaterial.baseColorTexture = draw.texture;
        const VkDescriptorSet textureSet = resources_->materialSet(textureMaterial);
        if (textureSet == VK_NULL_HANDLE)
            continue;
        if (textureSet != lastOverlayMaterialSet)
        {
            vkCmdBindDescriptorSets(command,
                VK_PIPELINE_BIND_POINT_GRAPHICS,
                pipeline_->overlayPipelineLayout(),
                0,
                1,
                &textureSet,
                0,
                nullptr);
            lastOverlayMaterialSet = textureSet;
        }
        vkCmdDrawIndexed(
            command, draw.elementCount, 1, draw.indexOffset, static_cast<std::int32_t>(draw.vertexOffset), 0);
    }

    // The pass leaves its LAST command's clip-rectangle scissor bound; a
    // later mesh draw this frame would render clipped to that stale
    // rectangle (its pipeline-switch block re-emits the scissor, but a draw
    // whose variant already matches the cache skips that block). Restore
    // the full drawing surface so the command buffer leaves the overlay pass
    // with the frame-neutral scissor.
    {
        const VkRect2D scissor{{0, 0}, {width, height}};
        vkCmdSetScissor(command, 0, 1, &scissor);
    }
}

// Finishes the render pass, records the optional PPM readback copy, ends
// GPU timing, submits (retirement via slot fence or timeline semaphore),
// presents, and rotates to the next frame slot. A requested screenshot does
// NOT block here: its file write is deferred until the copy provably
// completed (deferred-export lifecycle, see the PendingExport comment).
void VulkanBackend::endFrame()
{
    if (!frameActive_)
    {
        return;
    }
    VkCommandBuffer command = frames_->commandBuffer();

    const bool dynamicRendering = pipeline_->dynamicRenderingEnabled();
    if (dynamicRendering)
    {
        vkCmdEndRendering(command);
    }
    else
    {
        vkCmdEndRenderPass(command);
    }
    drawingScopeActive_ = false;

    bool exportCopyRecorded = false;
    std::uint32_t exportWidth = 0;
    std::uint32_t exportHeight = 0;
    bool          exportBgra   = false;
    if (exportRequested_)
    {
        // Export path: transition to TRANSFER_SRC, copy into the readback
        // buffer, then back to PRESENT. The file write happens later (next
        // slot rotation, or an explicit flush) - not between submit and
        // present, which is where the synchronous path stalled the frame.
        if (swapchain_->ensureReadbackBuffer())
        {
            const VkImageMemoryBarrier toTransfer{
                .sType               = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER,
                .pNext               = nullptr,
                .srcAccessMask       = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT,
                .dstAccessMask       = VK_ACCESS_TRANSFER_READ_BIT,
                .oldLayout           = dynamicRendering ? VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL
                                                        : VK_IMAGE_LAYOUT_PRESENT_SRC_KHR,
                .newLayout           = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
                .srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED,
                .dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED,
                .image               = swapchain_->images()[currentImageIndex_],
                .subresourceRange    = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1},
            };
            vkCmdPipelineBarrier(command,
                VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT,
                VK_PIPELINE_STAGE_TRANSFER_BIT,
                0,
                0,
                nullptr,
                0,
                nullptr,
                1,
                &toTransfer);
            exportWidth  = swapchain_->extent().width;
            exportHeight = swapchain_->extent().height;
            exportBgra   = swapchain_->formatIsBgra();
            const VkBufferImageCopy region{
                .bufferOffset      = 0,
                .bufferRowLength   = 0,
                .bufferImageHeight = 0,
                .imageSubresource  = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1},
                .imageOffset       = {0, 0, 0},
                .imageExtent       = {exportWidth, exportHeight, 1},
            };
            vkCmdCopyImageToBuffer(command,
                swapchain_->images()[currentImageIndex_],
                VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
                swapchain_->readbackBuffer(),
                1,
                &region);
            const VkImageMemoryBarrier toPresent{
                .sType               = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER,
                .pNext               = nullptr,
                .srcAccessMask       = VK_ACCESS_TRANSFER_READ_BIT,
                .dstAccessMask       = 0,
                .oldLayout           = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
                .newLayout           = VK_IMAGE_LAYOUT_PRESENT_SRC_KHR,
                .srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED,
                .dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED,
                .image               = swapchain_->images()[currentImageIndex_],
                .subresourceRange    = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1},
            };
            vkCmdPipelineBarrier(command,
                VK_PIPELINE_STAGE_TRANSFER_BIT,
                VK_PIPELINE_STAGE_BOTTOM_OF_PIPE_BIT,
                0,
                0,
                nullptr,
                0,
                nullptr,
                1,
                &toPresent);
            exportCopyRecorded = true;
        }
        else
        {
            std::fprintf(stderr, "renderer module: screenshot export failed\n");
            exportRequested_ = false;
        }
    }
    else if (dynamicRendering)
    {
        const VkImageMemoryBarrier toPresent{
            .sType               = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER,
            .pNext               = nullptr,
            .srcAccessMask       = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT,
            .dstAccessMask       = 0,
            .oldLayout           = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL,
            .newLayout           = VK_IMAGE_LAYOUT_PRESENT_SRC_KHR,
            .srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED,
            .dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED,
            .image               = swapchain_->images()[currentImageIndex_],
            .subresourceRange    = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1},
        };
        vkCmdPipelineBarrier(command,
            VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT,
            VK_PIPELINE_STAGE_BOTTOM_OF_PIPE_BIT,
            0,
            0,
            nullptr,
            0,
            nullptr,
            1,
            &toPresent);
    }

    frames_->endGpuTiming();
    if (vkEndCommandBuffer(command) != VK_SUCCESS)
    {
        // The command buffer is in the invalid state: submitting it would be
        // a spec violation (it must be in the executable state), so abandon
        // the acquired image exactly like the failed-submit path below (the
        // slot's fence was reset by beginFrame with no submission to signal
        // it, and the acquire-side semaphore is left signaled with no
        // waiter).
        std::fprintf(stderr, "renderer module: could not end the frame command buffer\n");
        abandonAcquiredImage(true);
        frameActive_ = false;
        swapchain_->markDirty();
        return;
    }

    const VkPipelineStageFlags waitStage       = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;
    const VkSemaphore          waitSemaphore   = frames_->imageAvailableSemaphore();
    const VkSemaphore          signalSemaphore = swapchain_->renderFinishedSemaphore(currentImageIndex_);
    if (signalSemaphore == VK_NULL_HANDLE)
    {
        std::fprintf(
            stderr, "renderer module: missing presentation semaphore for swapchain image %u\n", currentImageIndex_);
        // The frame neither submitted nor will present: the acquire-side
        // semaphore is left signaled with no waiter and the slot's fence was
        // reset by beginFrame with no submission to signal it. Abandon the
        // acquired image exactly like the failed-submit path, or the slot
        // wedges (every later beginFrame on it times out and skips forever)
        // and the next acquire on the still-signaled semaphore is illegal.
        abandonAcquiredImage(true);
        frameActive_ = false;
        swapchain_->markDirty();
        return;
    }

    const bool    useTimeline      = device_->timelineSemaphore() != VK_NULL_HANDLE;
    const VkFence submitFence      = useTimeline ? VK_NULL_HANDLE : frames_->inFlightFence(); // signals the slot
    std::uint64_t frameSignalValue = 0;
    if (useTimeline)
    {
        frameSignalValue                                        = device_->acquireTimelineValue();
        frames_->frameTimelineValues()[frames_->currentFrame()] = frameSignalValue;
    }
    const VkTimelineSemaphoreSubmitInfo timelineSubmit{
        .sType                     = VK_STRUCTURE_TYPE_TIMELINE_SEMAPHORE_SUBMIT_INFO,
        .pNext                     = nullptr,
        .waitSemaphoreValueCount   = 0,
        .pWaitSemaphoreValues      = nullptr,
        .signalSemaphoreValueCount = useTimeline ? 1u : 0u,
        .pSignalSemaphoreValues    = useTimeline ? &frameSignalValue : nullptr,
    };
    const VkSemaphore  signalSems[2] = {signalSemaphore, device_->timelineSemaphore()};
    const uint32_t     signalCount   = useTimeline ? 2u : 1u;
    const VkSubmitInfo submitInfo{
        .sType                = VK_STRUCTURE_TYPE_SUBMIT_INFO,
        .pNext                = useTimeline ? &timelineSubmit : nullptr,
        .waitSemaphoreCount   = 1,
        .pWaitSemaphores      = &waitSemaphore,
        .pWaitDstStageMask    = &waitStage,
        .commandBufferCount   = 1,
        .pCommandBuffers      = &command,
        .signalSemaphoreCount = signalCount,
        .pSignalSemaphores    = signalSems,
    };
    VkResult submitResult = VK_SUCCESS;
    {
        // QueueSubmit timing includes the queue-mutex wait when another
        // thread holds the submission lock (uploads share the queue mutex):
        // contention here appears as a tail on this metric.
        const ScopedProfileTimer submitTimer(profiler_, PerformanceMetric::QueueSubmit);
        std::lock_guard          queueLock(device_->queueMutex());
        submitResult = vkQueueSubmit(device_->queue(), 1, &submitInfo, submitFence);
    }
    if (submitResult != VK_SUCCESS)
    {
        std::fprintf(stderr, "renderer module: vkQueueSubmit failed\n");
        // The failed submit neither consumed the acquire semaphore nor
        // signaled the slot fence: replace the former and re-arm the latter
        // so the next beginFrame on this slot stays usable.
        abandonAcquiredImage(true);
        frameActive_ = false;
        return;
    }

    if (exportCopyRecorded)
    {
        // Register only after a successful submit: the slot's retirement is
        // now the copy's completion signal. A failed submit keeps the
        // request pending so the next endFrame re-records it.
        pendingExportResult_.active        = true;
        pendingExportResult_.path          = exportPath_;
        pendingExportResult_.frameSlot     = frames_->currentFrame();
        pendingExportResult_.width         = exportWidth;
        pendingExportResult_.height        = exportHeight;
        pendingExportResult_.bgra          = exportBgra;
        pendingExportResult_.png           = exportPng_;
        pendingExportResult_.timelineValue = frameSignalValue;
        exportRequested_                   = false;
    }

    VkResult presentResult = VK_SUCCESS;
    {
        // Present-call duration is compositor/queue behaviour, not GPU
        // execution time: kept separate so a slow vkQueuePresentKHR is not
        // misattributed to rendering.
        const ScopedProfileTimer presentTimer(profiler_, PerformanceMetric::SwapchainPresent);
        presentResult = swapchain_->present(signalSemaphore, currentImageIndex_);
    }
    if (presentResult != VK_SUCCESS && presentResult != VK_ERROR_OUT_OF_DATE_KHR && presentResult != VK_SUBOPTIMAL_KHR)
    {
        std::fprintf(stderr, "renderer module: vkQueuePresentKHR failed (%d)\n", (int)presentResult);
    }

    frameActive_ = false;
    frames_->rotate();

    ++statistics_.framesRendered;
}

bool VulkanBackend::createMesh(MeshHandle id, const MeshDescription &description, RenderError *error)
{
    return resources_->createMesh(id, description, error);
}

// A destroy issued between frames (frameActive_ false, the common time -
// the module forwards application calls straight through) must queue on the
// slot that was just submitted: endFrame already rotated the scheduler, so
// deferredDestroys_[currentFrame] names the NEXT slot, whose beginFrame
// fence wait only covers the submission from framesInFlight frames ago -
// draining there could free buffers the just-submitted frame still uses.
// Queued on the submitted slot instead, the entry drains at the beginFrame
// that provably waits that submission's fence. Mid-frame destroys keep the
// recording slot: the frame being recorded is the last that can reference
// the resource, and its own submission signals that slot's fence.
std::uint32_t VulkanBackend::deferredDestroySlot() const
{
    const std::uint32_t slots = static_cast<std::uint32_t>(deferredDestroys_.size());
    const std::uint32_t current = frames_ != nullptr ? frames_->currentFrame() : 0u;
    if (slots == 0)
    {
        return 0;
    }
    return frameActive_ ? current : (current + slots - 1u) % slots;
}

void VulkanBackend::destroyMesh(MeshHandle mesh)
{
    // Invalid handles are ignored (the capability contract): falling through
    // would run the full quiet path (device idle + slot fences + upload
    // drain) for a no-op.
    if (mesh == invalidMesh)
        return;
    // Defer while a frame is recorded so the GPU stops using the buffers
    // first; the else branch waits for the device before immediate teardown.
    if (!deferredDestroys_.empty())
        deferredDestroys_[deferredDestroySlot()].push_back({mesh, invalidTexture});
    else
    {
        waitForDeviceQuiet();
        resources_->destroyMesh(mesh);
    }
}

bool VulkanBackend::createTexture(TextureHandle id, const TextureDescription &description, RenderError *error)
{
    return resources_->createTexture(id, description, error);
}

bool VulkanBackend::createBlockTexture(TextureHandle id, const BlockTextureDescription &description,
    RenderError *error)
{
    return resources_->createBlockTexture(id, description, error);
}

BlockTextureFormatSupport VulkanBackend::blockFormatSupport() const
{
    return resources_ != nullptr ? resources_->blockFormatSupport() : BlockTextureFormatSupport{};
}

void VulkanBackend::destroyTexture(TextureHandle texture)
{
    // Invalid handles are ignored (the capability contract): falling through
    // would run the full quiet path for a no-op.
    if (texture == invalidTexture)
        return;
    if (!deferredDestroys_.empty())
        deferredDestroys_[deferredDestroySlot()].push_back({invalidMesh, texture});
    else
    {
        waitForDeviceQuiet();
        resources_->destroyTexture(texture);
    }
}

// Frees the resources queued by destroyMesh/destroyTexture for this frame
// slot; called from beginFrame once the slot's previous work has retired.
void VulkanBackend::drainDeferredDestroys(std::uint32_t frameIndex)
{
    if (frameIndex >= deferredDestroys_.size())
        return;
    auto &queue = deferredDestroys_[frameIndex];
    if (queue.empty())
    {
        return;
    }
    // Upload copies queued after the drained slot's submission can still be
    // writing these buffers: the slot's fence only proves its own submission
    // retired, while the async upload queue tracks its copies on separate
    // fences (a resource created and destroyed without ever being drawn
    // otherwise frees its destination mid-copy). Retire every pending upload
    // before the destinations are freed; a mesh that was drawn at least once
    // has its last draw's submission ordered after the upload, so the wait
    // is a no-op for it in practice.
    device_->waitForUploads();
    for (const auto &entry : queue)
    {
        if (entry.mesh != invalidMesh)
            resources_->destroyMesh(entry.mesh);
        if (entry.texture != invalidTexture)
            resources_->destroyTexture(entry.texture);
    }
    queue.clear();
}

bool VulkanBackend::infoStrings(RendererInfoStrings *outInfo) const
{
    if (outInfo == nullptr)
    {
        return false;
    }
    outInfo->vendor          = device_->vendor().c_str();
    outInfo->renderer        = device_->renderer().c_str();
    outInfo->version         = device_->version().c_str();
    outInfo->shadingLanguage = "SPIR-V";
    return true;
}

bool VulkanBackend::nativeHandles(VulkanDeviceHandles *outHandles) const
{
    if (outHandles == nullptr)
    {
        return false;
    }
    outHandles->vkInstance          = device_->instance();
    outHandles->vkPhysicalDevice    = device_->physicalDevice();
    outHandles->vkDevice            = device_->device();
    outHandles->vkGraphicsQueue     = device_->queue();
    outHandles->graphicsQueueFamily = device_->graphicsFamily();
    return true;
}

// exportFramePng/exportFramePpm are asynchronous by design: they record the
// request, the copy runs at the next endFrame, and the file is written once
// the copy's submission provably completed (next rotation of its frame slot,
// an explicit flush, or renderer destruction). A second request while one is
// still outstanding flushes the first precisely - order is preserved and
// the shared readback buffer is never overwritten by two pending copies.
bool VulkanBackend::exportFramePng(const char *filePath, RenderError *error)
{
    if (pendingExportResult_.active)
    {
        // Rare (two screenshots back to back): complete the outstanding
        // copy first, before any validation returns early. This is a
        // diagnostic path off the frame loop, so the precise wait here
        // costs nothing on the frame-time tail.
        flushPendingExport(true);
    }
    if (swapchain_->extent().width == 0 || swapchain_->extent().height == 0)
    {
        reportError(error, RenderError::CreationFailed);
        return false;
    }
    if (filePath == nullptr)
    {
        reportError(error, RenderError::CreationFailed);
        return false;
    }

    exportRequested_ = true;
    exportPath_      = filePath;
    exportPng_       = true;
    reportError(error, RenderError::None);
    return true;
}

bool VulkanBackend::exportFramePpm(const char *filePath, RenderError *error)
{
    if (pendingExportResult_.active)
    {
        // Rare (two screenshots back to back): complete the outstanding
        // copy first, before any validation returns early. This is a
        // diagnostic path off the frame loop, so the precise wait here
        // costs nothing on the frame-time tail.
        flushPendingExport(true);
    }
    if (swapchain_->extent().width == 0 || swapchain_->extent().height == 0)
    {
        reportError(error, RenderError::CreationFailed);
        return false;
    }
    if (filePath == nullptr)
    {
        reportError(error, RenderError::CreationFailed);
        return false;
    }

    exportRequested_ = true;
    exportPath_      = filePath;
    exportPng_       = false;
    reportError(error, RenderError::None);
    return true;
}

// Completes the pending export when its copy provably finished - the
// recording slot retired (its fence/timeline wait already ran in
// waitForFrameSlot). Non-blocking by construction.
void VulkanBackend::completePendingExportIfReady()
{
    if (!pendingExportResult_.active || swapchain_ == nullptr)
        return;
    if (pendingExportResult_.frameSlot != frames_->currentFrame())
        return;
    RenderError exportError = RenderError::None;
    swapchain_->finishReadback(pendingExportResult_.path.c_str(),
        pendingExportResult_.width,
        pendingExportResult_.height,
        pendingExportResult_.bgra,
        pendingExportResult_.png,
        &exportError);
    if (exportError != RenderError::None)
    {
        std::fprintf(stderr, "renderer module: screenshot export failed\n");
    }
    pendingExportResult_ = PendingExport{};
}

// Writes a pending export out of band. With allowBlocking it waits the
// recording slot's fence first (precise: that fence signals exactly when
// the copy's submission completed); without, the caller guarantees the GPU
// is idle (shutdown path). The only blocking readback wait left in the
// engine - recorded under ReadbackWait, which must stay empty during
// benchmark runs.
void VulkanBackend::flushPendingExport(bool allowBlocking)
{
    if (!pendingExportResult_.active)
        return;
    if (allowBlocking && device_ != nullptr && device_->device() != VK_NULL_HANDLE)
    {
        const ScopedProfileTimer readbackWaitTimer(profiler_, PerformanceMetric::ReadbackWait);
        if (device_->timelineSemaphore() != VK_NULL_HANDLE && pendingExportResult_.timelineValue != 0)
        {
            device_->waitTimeline(pendingExportResult_.timelineValue);
        }
        else if (frames_ != nullptr)
        {
            const VkFence slotFence = frames_->inFlightFenceFor(pendingExportResult_.frameSlot);
            if (slotFence != VK_NULL_HANDLE)
                vkWaitForFences(device_->device(), 1, &slotFence, VK_TRUE, UINT64_MAX);
        }
    }
    if (swapchain_ != nullptr)
    {
        RenderError exportError = RenderError::None;
        swapchain_->finishReadback(pendingExportResult_.path.c_str(),
            pendingExportResult_.width,
            pendingExportResult_.height,
            pendingExportResult_.bgra,
            pendingExportResult_.png,
            &exportError);
        if (exportError != RenderError::None)
        {
            std::fprintf(stderr, "renderer module: screenshot export failed\n");
        }
    }
    pendingExportResult_ = PendingExport{};
}

} // namespace renderer
} // namespace engine

#endif
