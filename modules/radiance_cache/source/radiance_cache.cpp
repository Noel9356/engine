// radiance_cache module implementation.
//
// Binds the "radiance_cache" capability: a registry of GI scene surfaces under one
// mutex, a camera-driven evaluate() that runs the Lumen-style pipeline stages
// on the kernel task scheduler (surface cache capture, amortized direct and
// indirect lighting, world-space radiance cache, screen-space final gather),
// a probe-grid snapshot copy API, device profile resolution, statistics, and
// debug-view exports. The heavy lifting lives in radiance_cache_scene.cpp,
// radiance_cache_lighting.cpp, radiance_cache_gather.cpp, and
// radiance_cache_debug_views.cpp.
//
// Lumen reference: the stage structure, budgets, and blending behaviors
// follow Epic's published Lumen design ("Lumen: Real-time Global Illumination
// in Unreal Engine 5", SIGGRAPH 2022 Advances course; "Lumen Technical
// Details", Epic Games documentation) scaled to a CPU implementation.

#include <cstdint>
#include <engine/kernel/module_api.hpp>
#include <engine/kernel/participant_interface.hpp>
#include <engine/kernel/participant_manifest.hpp>
#include <engine/radiance_cache/capabilities.hpp>

#include <engine/direct_lighting/capabilities.hpp>
#include <engine/kernel/event_bus.hpp>
#include <engine/kernel/task_scheduler.hpp>
#include <engine/pbr/capabilities.hpp>
#include <engine/renderer/device_profile.hpp>
#include <engine/renderer/lighting_module_support.hpp>
#include <engine/util/hardware_info.hpp>
#include <engine/util/ppm.hpp>
#include "radiance_cache_internal.hpp"

#include <glm/geometric.hpp>
#include <glm/glm.hpp>
#include <glm/gtc/type_ptr.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>
#include <utility>

namespace engine
{
namespace radiance_cache
{

namespace
{

// Writes an error code through an optional out-parameter.
void setError(RadianceError *output, RadianceError value)
{
    if (output != nullptr)
    {
        *output = value;
    }
}

glm::mat4 makeTransform(const float *columnMajor16)
{
    return glm::make_mat4(columnMajor16);
}

// Writes the governor's scale into the working budgets (ceiling-bounded,
// floors keep every tier converging): the texel budgets, the probe update
// budget, the caustic photon count and the gather field's lattice and rays
// all scale together, because the budget covers the WHOLE evaluate -
// scaling only one stage leaves the fixed share (probes, gathers, captures)
// unbounded and the budget meaningless.
void applyGovernorToBudgets(RcPipelineState &state)
{
    if (state.settings.lightingUpdateBudgetMilliseconds <= 0.0 || state.governorScale >= 1.0)
    {
        state.settings.captureTexelsPerFrame  = state.captureTexelCeiling;
        state.settings.directTexelsPerFrame   = state.directTexelCeiling;
        state.settings.indirectTexelsPerFrame = state.indirectTexelCeiling;
        state.settings.probeUpdatesPerFrame   = state.probeUpdateCeiling;
        state.settings.causticsPhotonsPerFrame = state.causticsPhotonCeiling;
        state.settings.gatherScreenScale      = state.gatherScreenScaleCeiling;
        state.settings.gatherRaysPerProbe     = state.gatherRayCeiling;
        return;
    }
    // The floors sit at the fixed-cost floor's own scale: an evaluate whose
    // GBuffer raster, gather and probe passes already cost tens of
    // milliseconds gains almost nothing by starving the texel budgets below
    // a few thousand - the frame cost stays at the fixed floor while the
    // cache's refinement (the quality the budget is buying) slows to a
    // crawl. Floors at a few thousand texels and a dozen probes keep every
    // tier converging on a timescale of dozens of frames instead of
    // hundreds, at frame costs the fixed floor dominated anyway.
    const double scale = state.governorScale;
    state.settings.captureTexelsPerFrame  = std::max<std::uint64_t>(4096,
        static_cast<std::uint64_t>(static_cast<double>(state.captureTexelCeiling) * scale));
    state.settings.directTexelsPerFrame   = std::max<std::uint64_t>(4096,
        static_cast<std::uint64_t>(static_cast<double>(state.directTexelCeiling) * scale));
    state.settings.indirectTexelsPerFrame = std::max<std::uint64_t>(4096,
        static_cast<std::uint64_t>(static_cast<double>(state.indirectTexelCeiling) * scale));
    state.settings.probeUpdatesPerFrame   = std::max(16u,
        static_cast<std::uint32_t>(static_cast<double>(state.probeUpdateCeiling) * scale));
    // The caustic floor sits well above the other tiers' floors: the photon
    // net is the one budget whose floor must converge to something VISIBLE,
    // not merely to something - a 64-photon frame splats a few dozen texels
    // and the temporal mean decays untouched texels faster than the sparse
    // deposits rebuild them (the net reads as a flickering dust, or nothing
    // at all), while 2048 photons per frame builds the web's mean and
    // filaments over a second of frames on the weakest tier the governor
    // floors out on. The pass's fixed cost at that count stays inside the
    // frame costs the other floors already pay.
    state.settings.causticsPhotonsPerFrame = std::max(2048u,
        static_cast<std::uint32_t>(static_cast<double>(state.causticsPhotonCeiling) * scale));
    // Gather: probes tile at 1/gatherScreenScale, so the lattice spacing
    // grows with the inverse square root of the scale (work falls
    // quadratically with the spacing) while the per-probe ray count falls
    // linearly - together they scale the gather's ray spend by roughly the
    // governor scale.
    const double gatherSpacing = 1.0 / std::max(std::sqrt(scale), 0.25);
    state.settings.gatherScreenScale = std::min(64u,
        std::max(state.gatherScreenScaleCeiling,
            static_cast<std::uint32_t>(std::ceil(static_cast<double>(state.gatherScreenScaleCeiling) * gatherSpacing))));
    state.settings.gatherRaysPerProbe = std::max(1u,
        static_cast<std::uint32_t>(static_cast<double>(state.gatherRayCeiling) * scale));
}

// Quality presets and their budget scaling come from
// engine/renderer/lighting_ray_core.hpp (shared with reflection_field); Auto
// derives its scale from the host's logical processor count, which this
// module queries once at construction.

void applySettingsToState(const RcSettings &settings, RcPipelineState &state, float autoScale)
{
    state.settings = settings;
    const float scale = settings.quality == 0 ? autoScale : qualityScale(settings.quality, 0u);
    // lighting.update_speed scales the two lighting refresh budgets on top of
    // the quality preset (Lumen's "Lumen Scene Lighting Update Speed").
    const double lightingScale = static_cast<double>(scale) * static_cast<double>(settings.lightingUpdateSpeed);
    state.settings.captureTexelsPerFrame  = std::max<std::uint64_t>(4096,
        static_cast<std::uint64_t>(static_cast<double>(settings.captureTexelsPerFrame) * scale));
    state.settings.directTexelsPerFrame   = std::max<std::uint64_t>(1024,
        static_cast<std::uint64_t>(static_cast<double>(settings.directTexelsPerFrame) * lightingScale));
    state.settings.indirectTexelsPerFrame = std::max<std::uint64_t>(1024,
        static_cast<std::uint64_t>(static_cast<double>(settings.indirectTexelsPerFrame) * lightingScale));
    state.settings.probeUpdatesPerFrame =
        std::max(4u, static_cast<std::uint32_t>(static_cast<float>(settings.probeUpdatesPerFrame) * scale));
    // Caustic photon counts scale with the quality preset like every other
    // amortized budget (a floor keeps every tier converging).
    state.settings.causticsPhotonsPerFrame = std::max(64u,
        static_cast<std::uint32_t>(static_cast<float>(settings.causticsPhotonsPerFrame) * scale));
    // The exported gather field follows the same scaling: the probe grid
    // coarsens (gatherScreenScale grows by the inverse of the scale) and the
    // field itself drops one resolution step, so weak devices keep the
    // contact-scale benefit at a fraction of the rays. Both floors keep the
    // lowest tier functional.
    state.settings.gatherScreenScale = std::min(64u,
        std::max(8u, static_cast<std::uint32_t>(std::lround(static_cast<float>(settings.gatherScreenScale) / std::max(scale, 0.25f)))));
    state.settings.gatherFieldScale = std::min(4u,
        std::max(1u, settings.gatherFieldScale + (scale < 0.5f ? 1u : 0u)));
    // The governor's ceilings - captured AFTER every quality/preset scaling
    // above, so the adaptive feedback scales the working budgets DOWN from
    // the effective configured values (never up). A re-application of
    // settings re-arms the ceilings and the governor keeps scaling from the
    // fresh base.
    state.captureTexelCeiling      = state.settings.captureTexelsPerFrame;
    state.directTexelCeiling       = state.settings.directTexelsPerFrame;
    state.indirectTexelCeiling     = state.settings.indirectTexelsPerFrame;
    state.probeUpdateCeiling       = state.settings.probeUpdatesPerFrame;
    state.causticsPhotonCeiling    = state.settings.causticsPhotonsPerFrame;
    state.gatherScreenScaleCeiling = state.settings.gatherScreenScale;
    state.gatherRayCeiling         = state.settings.gatherRaysPerProbe;
    if (settings.lightingUpdateBudgetMilliseconds <= 0.0)
    {
        state.governorScale      = 1.0;
        state.governorMeasuredMs = 0.0;
    }
    applyGovernorToBudgets(state);
}


// The module singleton backing the "radiance_cache" capability. moduleMutex_ guards
// the registry, settings, and the whole evaluate() call; statistics live in
// the pipeline state (atomic counters for the parallel stages). The probe
// grid is published as an immutable snapshot, so copyProbes never waits for a
// running evaluate().
class RadianceCacheModule final : public ModuleInterface
{
public:
    RadianceCacheModule()
        : manifest_(makeManifest())
    {
        assignCapabilityPointers();
    }

    const ParticipantManifest &manifest() const override
    {
        return manifest_;
    }

    void construct(ParticipantContext &context) override
    {
        context_ = &context;
        // Optional lighting sources: without them the module uses the same
        // built-in defaults as the renderer.
        pbrCapability_          = context.tryAcquireCapability<pbr::PbrCapability>();
        directLightingCapability_ = context.tryAcquireCapability<direct_lighting::DirectLightingCapability>();
        reloadSubscription_     = context.eventBus()
                                .channel<ConfigurationReloadedEvent>()
                                .subscribe<RadianceCacheModule, &RadianceCacheModule::onConfigurationReloaded>(this);
        {
            std::lock_guard<std::mutex> lock(moduleMutex_);
            readConfigurationLocked();
            rebuildPipelineAfterConfigChangeLocked();
        }
    }

    void start() override
    {}

    void stop() override
    {
        if (context_ != nullptr)
        {
            context_->eventBus().channel<ConfigurationReloadedEvent>().unsubscribe(reloadSubscription_);
        }
        context_ = nullptr;
        std::lock_guard<std::mutex> lock(moduleMutex_);
        state_.registry.clear();
        state_.cardRefs.clear();
        // The flat-texel prefix and the per-surface card bases follow the
        // cleared flat card list, and the caustics scratch (transmitters,
        // emission plan, staged deposits) is dropped with the rest.
        state_.cardTexelOffsets.clear();
        state_.totalCardTexels = 0;
        state_.scratchCausticTransmitters.clear();
        state_.scratchCausticEmissiveCards.clear();
        state_.scratchCausticEmissivePrefix.clear();
        state_.scratchCausticSources.clear();
        state_.scratchCausticSourcePhotons.clear();
        state_.scratchCausticConeLights.clear();
        state_.scratchCausticChunks.clear();
        state_.scratchCausticChunksUsed = 0;
        state_.scratchCausticFrame.clear();
        state_.scratchCausticTouched.clear();
        state_.tlas.clear();
        state_.tlasSurfaces.clear();
        state_.hasView          = false;
        state_.environmentValid = false;
        // The stopped module owns nothing: the probe levels, their direction
        // tables, and the gather-field view buffers are dropped too, so the
        // snapshots published below report an empty cache instead of the
        // last lit frame under a bumped version. A restart rebuilds every
        // one of them from the configuration.
        state_.level0                       = RcProbeLevel{};
        state_.level1                       = RcProbeLevel{};
        state_.probeDirections.clear();
        state_.probeDirectionWeights.clear();
        state_.probeDirectionBasis.clear();
        state_.screenProbeDirections.clear();
        state_.screenProbeDirectionWeights.clear();
        state_.screenProbeDirectionBasis.clear();
        state_.viewWidth                = 0;
        state_.viewHeight               = 0;
        state_.gatherViewportWidth      = 0;
        state_.gatherViewportHeight     = 0;
        state_.screenProbeWidth         = 0;
        state_.screenProbeHeight        = 0;
        state_.gatherHasHistory         = false;
        state_.staticFrames.sceneDirty               = true;
        state_.causticTransmittersDirty = true;
        state_.causticEmissiveCardsDirty = true;
        state_.causticsSnapshotDirty     = true;
        publishSnapshotLocked();
        publishGatherSnapshotLocked();
        // The caustics read snapshot follows the same stop semantics as the
        // probe and gather snapshots: an empty receiver list, so a consumer
        // sampling between stops sees no caustic state instead of the last
        // deposited frame's.
        publishCausticsSnapshotLocked();
        state_.causticsSnapshotDirty = false;
    }

    void *capabilityPointerFor(const std::string &name) override
    {
        if (name == RadianceCacheCapability::capabilityName)
        {
            return &capability_;
        }
        if (name == RadianceGatherCapability::capabilityName)
        {
            return &gatherCapability_;
        }
        return nullptr;
    }

private:
    static ParticipantManifest makeManifest()
    {
        return ParticipantManifest{
            .name                    = "radiance_cache",
            .kind                    = ParticipantKind::EngineModule,
            .version                 = "0.1.0",
            .providedCapabilities    = {"radiance_cache", "radiance_cache.gather"},
            .optionalCapabilities    = {"pbr", "direct_lighting"}};
    }

    void assignCapabilityPointers()
    {
        capability_.self        = this;
        capability_.createSurface = [](void *self, const RadianceSurfaceDescription *description, RadianceError *error)
        { return static_cast<RadianceCacheModule *>(self)->createSurfaceImpl(description, error); };
        capability_.updateSurface = [](void *self, RadianceSurfaceHandle surface, const RadianceSurfaceDescription *description,
                                      RadianceError *error)
        { return static_cast<RadianceCacheModule *>(self)->updateSurfaceImpl(surface, description, error); };
        capability_.updateSurfaceTransform = [](void *self, RadianceSurfaceHandle surface, const float *transform)
        { return static_cast<RadianceCacheModule *>(self)->updateSurfaceTransformImpl(surface, transform); };
        capability_.destroySurface = [](void *self, RadianceSurfaceHandle surface)
        { return static_cast<RadianceCacheModule *>(self)->destroySurfaceImpl(surface); };
        capability_.setView = [](void *self, const float *viewProjection, const float *cameraPosition)
        { return static_cast<RadianceCacheModule *>(self)->setViewImpl(viewProjection, cameraPosition); };
        capability_.evaluate = [](void *self, double deltaSeconds, RadianceError *error)
        { return static_cast<RadianceCacheModule *>(self)->evaluateImpl(deltaSeconds, error); };
        capability_.copyProbes = [](void                          *self,
                                  RadianceProbe                        *output,
                                  std::uint32_t                   capacity,
                                  RadianceProbeHeader                  *outHeader,
                                  std::uint64_t                  *outVersion)
        { return static_cast<RadianceCacheModule *>(self)->copyProbesImpl(output, capacity, outHeader, outVersion); };
        capability_.statistics = [](void *self, RadianceStatistics *outStatistics)
        { return static_cast<RadianceCacheModule *>(self)->statisticsImpl(outStatistics); };
        capability_.resolveProfile = [](void *self, const renderer::DeviceProfile *device, RadianceProfile *outProfile)
        { return static_cast<RadianceCacheModule *>(self)->resolveProfileImpl(device, outProfile); };
        capability_.debugExport = [](void *self, RadianceDebugView view, const char *filePath, RadianceError *error)
        { return static_cast<RadianceCacheModule *>(self)->debugExportImpl(view, filePath, error); };
        capability_.sampleCausticsIrradiance
            = [](void *self, const float *position, const float *normal, float *outIrradiance)
        { return static_cast<RadianceCacheModule *>(self)->sampleCausticsIrradianceImpl(position, normal, outIrradiance); };

        gatherCapability_.self = this;
        gatherCapability_.setViewport = [](void *self, std::uint32_t viewportWidth, std::uint32_t viewportHeight)
        { return static_cast<RadianceCacheModule *>(self)->setGatherViewportImpl(viewportWidth, viewportHeight); };
        gatherCapability_.copyIrradianceField
            = [](void *self, float *output, std::uint32_t capacityTexels, RadianceGatherHeader *outHeader,
                  std::uint64_t *outVersion)
        { return static_cast<RadianceCacheModule *>(self)->copyIrradianceFieldImpl(
            output, capacityTexels, outHeader, outVersion); };
    }

    // ---- configuration ------------------------------------------------------

    void readConfigurationLocked()
    {
        RcSettings settings;
        // The typed readers with the fallback / range contract come from the
        // shared module-support kit (reflection_field reads its section through
        // the same reader).
        const lighting::ConfigSectionReader config{context_, "radiance_cache"};
        const auto integer = [&config](const char *key, std::int64_t fallback, std::int64_t minimum,
            std::int64_t maximum) { return config.integer(key, fallback, minimum, maximum); };
        const auto floating = [&config](const char *key, double fallback, double minimum, double maximum)
        { return config.floating(key, fallback, minimum, maximum); };
        const auto boolean = [&config](const char *key, bool fallback) { return config.boolean(key, fallback); };
        const auto environmentVector = [&config](const char *key, glm::vec3 fallback, bool nonNegative)
        { return config.vector3(key, fallback, nonNegative); };
        settings.enabled                  = boolean("enabled", true);
        settings.skipUnchangedFrames      = boolean("skip_unchanged_frames", true);
        settings.quality                  = static_cast<std::uint32_t>(integer("quality", 3, 0, 4));
        settings.maxSurfaces              = static_cast<std::uint32_t>(integer("scene.max_surfaces", 256, 1, 65536));
        settings.maxTrianglesPerSurface   = static_cast<std::uint64_t>(
            integer("scene.max_triangles_per_surface", 200000, 3, 100000000));
        settings.maxCardsPerSurface       = static_cast<std::uint32_t>(integer("cards.per_surface_max", 12, 1, 64));
        settings.texelsPerMeter           = static_cast<float>(floating("cards.texels_per_meter", 24.0, 1.0, 256.0));
        settings.maxTexelsPerCardAxis     = static_cast<std::uint32_t>(
            integer("cards.max_texels_per_card_axis", 128, 4, 512));
        // The depth-layer bound is read before the layer count it clamps; its
        // fallback matches config.toml and docs/configuration.md (the
        // maxCardLayers constant is the hard range ceiling, not the default).
        settings.cardDepthLayersMax       = static_cast<std::uint32_t>(
            integer("cards.max_depth_layers", 4, 1, 8));
        settings.cardDepthLayers          = static_cast<std::uint32_t>(
            integer("cards.depth_layers", 2, 1, static_cast<std::int64_t>(settings.cardDepthLayersMax)));
        settings.maxTexelsPerSurface      = static_cast<std::uint64_t>(
            integer("cards.max_texels_per_surface", 524288, 4096, 8388608));
        settings.texelDepthTolerance     = static_cast<float>(
            floating("cards.texel_depth_tolerance", 0.25, 0.05, 2.0));
        settings.captureTexelsPerFrame    = static_cast<std::uint64_t>(
            integer("capture.texels_per_frame", 262144, 4096, 16777216));
        settings.directTexelsPerFrame     = static_cast<std::uint64_t>(
            integer("lighting.direct_texels_per_frame", 65536, 1024, 16777216));
        settings.indirectTexelsPerFrame   = static_cast<std::uint64_t>(
            integer("lighting.indirect_texels_per_frame", 65536, 1024, 16777216));
        settings.indirectRaysPerTexel     = static_cast<std::uint32_t>(
            integer("lighting.indirect_rays_per_texel", 1, 1, 64));
        settings.indirectSettlePasses     = static_cast<std::uint32_t>(
            integer("lighting.indirect_settle_passes", 12, 1, 64));
        settings.sunShadows               = boolean("lighting.sun_shadows", true);
        settings.pointLightShadows        = boolean("lighting.point_light_shadows", false);
        settings.lightingUpdateSpeed      = static_cast<float>(floating("lighting.update_speed", 1.0, 0.05, 16.0));
        settings.lightingUpdateBudgetMilliseconds = floating("lighting.update_budget_milliseconds", 0.0, 0.0, 1000.0);
        settings.indirectTemporalBlend =
            static_cast<float>(floating("lighting.indirect_temporal_blend", 0.85, 0.0, 0.99));
        settings.maxTraceDistance         = static_cast<float>(floating("trace.max_distance_m", 50.0, 1.0, 2000.0));
        settings.traceBias                = static_cast<float>(floating("trace.bias_m", 0.02, 0.001, 0.5));
        settings.maxTransmissionSegments  = static_cast<std::uint32_t>(
            integer("trace.max_transmission_segments", 3, 0, 16));
        settings.probeSpacing             = static_cast<float>(floating("probes.spacing_m", 2.0, 0.25, 32.0));
        // Odd values only (an odd dimension keeps a probe exactly on the
        // camera axis); even values round up so a stray config cannot build
        // an axis-symmetric lattice.
        settings.probeClipDimension = static_cast<std::uint32_t>(
                                 integer("probes.clip_dimension", probeGridDimension, 3, 33))
                               | 1u;
        settings.probeDirectionResolution = static_cast<std::uint32_t>(
            integer("probes.direction_resolution", 32,
                static_cast<std::int64_t>(minProbeDirectionResolution),
                static_cast<std::int64_t>(maxProbeDirectionResolution)));
        settings.probeUpdatesPerFrame     = static_cast<std::uint32_t>(
            integer("probes.updates_per_frame", 64, 1,
                static_cast<std::int64_t>(settings.probeClipDimension) * settings.probeClipDimension
                    * settings.probeClipDimension * 2));
        settings.probeRaysPerUpdate       = static_cast<std::uint32_t>(
            integer("probes.rays_per_update", 256, 1, 4096));
        settings.probeHysteresis          = static_cast<float>(floating("probes.hysteresis", 0.2, 0.0, 0.99));
        settings.probeRelocationMargin    = static_cast<float>(
            floating("probes.relocation_margin", 0.05, 0.005, 0.25));
        settings.dynamicRelightRadius     = static_cast<float>(
            floating("probes.dynamic_relight_radius_m", 2.0, 0.0, 64.0));
        settings.probeLevel1SpacingFactor =
            static_cast<float>(floating("probes.level1_spacing_factor", 4.0, 2.0, 16.0));
        settings.screenRayDistance =
            static_cast<float>(floating("gather.screen_ray_distance_m", 20.0, 0.05, 64.0));
        settings.gatherScreenScale        = static_cast<std::uint32_t>(integer("gather.screen_scale", 8, 1, 64));
        settings.gatherRaysPerProbe       = static_cast<std::uint32_t>(integer("gather.rays_per_probe", 32, 1, 256));
        settings.screenProbeResolution    = static_cast<std::uint32_t>(integer("gather.screen_probe_resolution",
            defaultScreenProbeResolution,
            static_cast<std::int64_t>(minProbeDirectionResolution),
            static_cast<std::int64_t>(maxProbeDirectionResolution)));
        settings.gatherImportanceSampling = boolean("gather.importance_sampling", true);
        settings.gatherTemporalBlend      = static_cast<float>(floating("gather.temporal_blend", 0.85, 0.0, 0.99));
        settings.gatherProbeTemporalBlend = static_cast<float>(floating("gather.probe_temporal_blend", 0.9, 0.0, 0.99));
        settings.gatherSpatialFilter      = static_cast<std::uint32_t>(integer("gather.spatial_filter", 3, 0, 9));
        settings.gatherPlaneDepthTolerance = static_cast<float>(
            floating("gather.plane_depth_tolerance", 0.35, 0.01, 4.0));
        settings.gatherContactRadius      = static_cast<float>(
            floating("gather.contact_radius_m", 0.6, 0.05, 4.0));
        settings.gatherTemporalDepthTolerance = static_cast<float>(
            floating("gather.temporal_depth_tolerance", 0.2, 0.01, 1.0));
        settings.gatherBilateralDepthFalloff = static_cast<float>(
            floating("gather.bilateral_depth_falloff", 0.05, 0.005, 1.0));
        settings.gatherInterpolationRadius = static_cast<std::uint32_t>(
            integer("gather.interpolation_radius", 2, 1, 4));
        settings.gatherFieldEnabled       = boolean("gather.field_enabled", true);
        settings.gatherFieldScale         = static_cast<std::uint32_t>(integer("gather.field_scale", 4, 1, 4));
        settings.causticsEnabled           = boolean("caustics.enabled", true);
        settings.causticsPhotonsPerFrame   = static_cast<std::uint32_t>(
            integer("caustics.photons_per_frame", 1024, 16, 65536));
        settings.causticsTemporalBlend     = static_cast<float>(floating("caustics.temporal_blend", 0.9, 0.0, 0.99));
        settings.causticsFootprintMinM     = static_cast<float>(
            floating("caustics.footprint_min_m", 0.02, 0.001, 0.25));
        settings.causticsFootprintMaxM     = static_cast<float>(
            floating("caustics.footprint_max_m", 0.75, 0.05, 8.0));
        settings.causticsEmissiveSources   = boolean("caustics.emissive_sources", true);
        settings.causticsDecayFrames      = static_cast<std::uint32_t>(
            integer("caustics.decay_frames", 256, 0, 4096));
        settings.debugInternalWidth       = static_cast<std::uint32_t>(integer("debug.internal_width", 320, 16, 1920));
        settings.debugInternalHeight      = static_cast<std::uint32_t>(integer("debug.internal_height", 180, 16, 1080));
        settings.referenceSamples         = static_cast<std::uint32_t>(integer("debug.reference_samples", 64, 1, 4096));
        settings.referenceBounces         = static_cast<std::uint32_t>(integer("debug.reference_bounces", 4, 1, 16));
        settings.debugIncludeAmbient      = boolean("debug.include_ambient", false);
        settings.continuousGather         = boolean("debug.continuous_gather", false);
        settings.exportGatherFrames       = static_cast<std::uint32_t>(integer("debug.export_gather_frames", 24, 1, 64));
        settings.debugExportFieldPrefix = config.text("debug.export_field_prefix", "");
        // Fallback environment (used when the optional pbr capability is
        // absent): the same defaults the renderer's built-in environment
        // carries, overridable so a headless consumer without pbr can still
        // tune the sun and the hemispheric skylight.
        fallbackEnvironment_.sunDirection = environmentVector("environment.sun_direction",
            glm::vec3(0.45f, 0.62f, 0.35f), false);
        fallbackEnvironment_.sunColor     = environmentVector("environment.sun_color", glm::vec3(1.0f, 0.96f, 0.88f), true);
        fallbackEnvironment_.sunIntensity =
            static_cast<float>(floating("environment.sun_intensity", 3.0, 0.0, 1.0e6));
        fallbackEnvironment_.sunEnabled   = boolean("environment.sun_enabled", true);
        fallbackEnvironment_.ambientSky    = environmentVector("environment.ambient_sky", glm::vec3(0.55f, 0.65f, 0.80f), true);
        fallbackEnvironment_.ambientGround = environmentVector("environment.ambient_ground", glm::vec3(0.35f, 0.30f, 0.25f), true);
        fallbackEnvironment_.ambientIntensity =
            static_cast<float>(floating("environment.ambient_intensity", 0.5, 0.0, 1.0e6));
        settings_                         = settings;
    }

    void onConfigurationReloaded(const ConfigurationReloadedEvent &event)
    {
        bool relevant = false;
        for (const std::string &key : event.changedKeys)
        {
            if (key.rfind("radiance_cache.", 0) == 0)
            {
                relevant = true;
                break;
            }
        }
        if (!relevant)
        {
            return;
        }
        std::lock_guard<std::mutex> lock(moduleMutex_);
        readConfigurationLocked();
        rebuildPipelineAfterConfigChangeLocked();
    }

    // Settings that change capacity or layout (probe resolution, spacing,
    // card placement, debug resolution) rebuild the derived structures. Every
    // structure whose inputs actually changed is rebuilt, so a live change of
    // probes.direction_resolution or gather.screen_probe_resolution rebuilds
    // the direction tables and the maps sized for them.
    void rebuildPipelineAfterConfigChangeLocked()
    {
        applySettingsToState(settings_, state_, qualityScale(0u, processorCount_));
        state_.registry.capacity = settings_.maxSurfaces;
        const std::uint32_t resolution = std::max(settings_.probeDirectionResolution, 4u);
        // The screen-probe map edge is structural too: the direction table and
        // the persistent per-probe radiance maps are sized for it.
        const bool probesChanged = state_.probeDirections.empty() || resolution != builtDirectionResolution_
            || settings_.probeSpacing != builtProbeSpacing_ || settings_.probeLevel1SpacingFactor != builtLevel1Factor_
            || settings_.probeClipDimension != builtProbeDimension_ || state_.level0.probes.empty()
            || settings_.screenProbeResolution != builtScreenProbeResolution_;
        if (probesChanged)
        {
            buildProbeDirectionTable(state_);
            buildProbeLevels(state_);
            builtDirectionResolution_ = resolution;
            builtProbeSpacing_        = settings_.probeSpacing;
            builtLevel1Factor_        = settings_.probeLevel1SpacingFactor;
            builtProbeDimension_      = settings_.probeClipDimension;
            builtScreenProbeResolution_ = settings_.screenProbeResolution;
            if (state_.hasView)
            {
                snapProbeLevels(state_, state_.cameraPosition);
            }
        }
        const CardKey cardKey{settings_.texelsPerMeter, settings_.maxTexelsPerCardAxis, settings_.maxCardsPerSurface,
            settings_.cardDepthLayers, settings_.maxTexelsPerSurface};
        if (!(cardKey == builtCardKey_))
        {
            builtCardKey_ = cardKey;
            for (RcSurface &surface : state_.registry.surfaces)
            {
                placeSurfaceCards(state_.settings, surface);
            }
            rebuildCardRefs(state_);
        }
        state_.screenProbeWidth  = 0;
        state_.screenProbeHeight = 0;
        state_.screenProbeRadiance.clear();
        state_.gatherHasHistory = false;
        state_.staticFrames.sceneDirty       = true;
        state_.causticTransmittersDirty = true;
        state_.causticEmissiveCardsDirty = true;
        // A card re-placement zeroed the receivers' caustic arrays, so the
        // read snapshot must republish with the next evaluate.
        state_.causticsSnapshotDirty = true;
        publishSnapshotLocked();
        publishGatherSnapshotLocked();
    }

    // ---- surface registry -----------------------------------------------------

    // Handle -> index into state_.registry.surfaces, maintained at every registry
    // mutation under moduleMutex_. Dynamic surfaces re-look up their entry
    // every frame (updateSurfaceTransform), so the registry must answer in
    // O(1) at registry capacities in the tens of thousands, not scan the
    // vector. Destroy swaps the last surface into the hole (see
    // destroySurfaceImpl), which keeps the fix-up O(1) at the cost of a
    // registration order the consumers never observe - they hold handles.
    std::uint32_t findSurfaceLocked(RadianceSurfaceHandle handle) const
    {
        return state_.registry.indexOf(handle);
    }

    void applySurfaceDescriptionLocked(RcSurface &surface, const RadianceSurfaceDescription &description, RadianceError *error)
    {
        SceneSurfaceGeometry geometry;
        buildSurfaceGeometry(geometry, description, settings_.maxTrianglesPerSurface,
            RadianceError::InvalidDescription, error);
        if (error != nullptr && *error != RadianceError::None)
        {
            return;
        }
        buildSurfaceBvh(geometry);
        surface.geometry         = std::move(geometry);
        surface.albedo           = glm::clamp(glm::vec3(description.albedoColor[0], description.albedoColor[1],
            description.albedoColor[2]), glm::vec3(0.0f), glm::vec3(1.0e6f));
        surface.emissive         = glm::max(
            glm::vec3(description.emissiveColor[0], description.emissiveColor[1], description.emissiveColor[2]),
            glm::vec3(0.0f))
            * std::max(description.emissiveIntensity, 0.0f);
        surface.opacity   = std::clamp(std::isfinite(description.opacity) ? description.opacity : 1.0f, 0.0f, 1.0f);
        surface.indexOfRefraction = std::clamp(
            std::isfinite(description.indexOfRefraction) ? description.indexOfRefraction : 1.5f, 1.0f, 64.0f);
        surface.flagBits = description.flagBits;
        surface.excluded = (description.flagBits & radianceSurfaceFlagExcluded) != 0u;
        surface.unlit    = (description.flagBits & radianceSurfaceFlagUnlit) != 0u;
        surface.dynamic  = (description.flagBits & radianceSurfaceFlagDynamic) != 0u;
        surface.cards.clear();
        // A singular transform is rejected like any other malformed
        // description: the surface keeps the geometry it was built with and
        // the caller reports the error.
        if (!updateSurfaceTransform(surface, makeTransform(description.transform)))
        {
            if (error != nullptr)
            {
                *error = RadianceError::InvalidDescription;
            }
            return;
        }
        // Only this surface's cards are rebuilt (and recaptured); every other
        // surface keeps its captured and lit data. The old code re-placed the
        // cards of ALL surfaces on every registry change.
        placeSurfaceCards(state_.settings, surface);
    }

    // The dirty flags every registry mutation shares (the flat card list's
    // bookkeeping is the caller's job: the create path appends, every other
    // path rebuilds).
    void markRegistryChangedLocked()
    {
        state_.tlasDirty  = true;
        state_.staticFrames.sceneDirty = true;
        // Caustics source lists follow the registry (new transmitters, new
        // emitters, changed emission), and the read snapshot's receiver set
        // may have changed with it.
        state_.causticTransmittersDirty = true;
        state_.causticEmissiveCardsDirty = true;
        state_.causticsSnapshotDirty = true;
        ++state_.rasterSerial;
        state_.causticsDecayFrames = std::max<std::uint32_t>(state_.causticsDecayFrames,
            state_.settings.causticsDecayFrames);
    }

    // Registry mutations that can move or re-count cards anywhere in the
    // flat list (update, destroy) rebuild it whole; configuration changes
    // that re-place every surface's cards call rebuildCardRefs the same way.
    void registryChangedLocked()
    {
        rebuildCardRefs(state_);
        markRegistryChangedLocked();
    }

    // Marks the probes around a changed world volume for a full retrace (the
    // swept volume of a move/deform, or the volume itself for a
    // create/destroy), expanded by probes.dynamic_relight_radius_m so the
    // neighboring probes also refresh. probeUpdatesPerFrame bounds how much
    // retrace work a frame can absorb.
    void markDynamicRelightLocked(const glm::vec3 &minA, const glm::vec3 &maxA, const glm::vec3 &minB,
        const glm::vec3 &maxB)
    {
        if (settings_.dynamicRelightRadius <= 0.0f)
        {
            return;
        }
        const glm::vec3 expansion(settings_.dynamicRelightRadius);
        const glm::vec3 volumeMin = glm::min(minA, minB) - expansion;
        const glm::vec3 volumeMax = glm::max(maxA, maxB) + expansion;
        markProbesNearVolume(state_, volumeMin, volumeMax);
    }

    RadianceSurfaceHandle createSurfaceImpl(const RadianceSurfaceDescription *description, RadianceError *error)
    {
        if (description == nullptr)
        {
            setError(error, RadianceError::InvalidDescription);
            return invalidRadianceSurface;
        }
        std::lock_guard<std::mutex> lock(moduleMutex_);
        if (!validateDescription(*description))
        {
            setError(error, RadianceError::InvalidDescription);
            return invalidRadianceSurface;
        }
        if (state_.registry.full() || state_.registry.nextHandle == static_cast<RadianceSurfaceHandle>(0xffffffffu))
        {
            setError(error, RadianceError::CapacityReached);
            return invalidRadianceSurface;
        }
        RadianceError   localError = RadianceError::None;
        RcSurface surface;
        applySurfaceDescriptionLocked(surface, *description, &localError);
        if (localError != RadianceError::None)
        {
            setError(error, localError);
            return invalidRadianceSurface;
        }
        // The handle is consumed only once the surface really exists; a full
        // registry or handle space reports CapacityReached.
        const RadianceSurfaceHandle handle = state_.registry.append(std::move(surface));
        if (handle == invalidRadianceSurface)
        {
            setError(error, RadianceError::CapacityReached);
            return invalidRadianceSurface;
        }
        // A creation only extends the flat card list (the registry appends
        // at the end, so the new cards are the tail block): the load-time
        // path - thousands of registrations building a scene - touches only
        // the new surface's cards instead of rebuilding the whole list per
        // create.
        appendSurfaceCardRefs(state_, static_cast<std::uint32_t>(state_.registry.surfaces.size() - 1u));
        markRegistryChangedLocked();
        // A new surface lights its neighborhood: the probes around it retrace
        // from scratch so the world radiance cache picks it up immediately.
        markDynamicRelightLocked(state_.registry.surfaces.back().worldMin, state_.registry.surfaces.back().worldMax,
            state_.registry.surfaces.back().worldMin, state_.registry.surfaces.back().worldMax);
        setError(error, RadianceError::None);
        return handle;
    }

    bool validateDescription(const RadianceSurfaceDescription &description) const
    {
        if (description.vertexCount == 0 || description.indexCount < 3 || description.indexCount % 3 != 0)
        {
            return false;
        }
        for (std::uint32_t index = 0; index < 16; ++index)
        {
            if (!std::isfinite(description.transform[index]))
            {
                return false;
            }
        }
        if (!std::isfinite(description.emissiveIntensity) || description.emissiveIntensity < 0.0f)
        {
            return false;
        }
        for (std::uint32_t axis = 0; axis < 3; ++axis)
        {
            if (!std::isfinite(description.albedoColor[axis]) || description.albedoColor[axis] < 0.0f
                || !std::isfinite(description.emissiveColor[axis]) || description.emissiveColor[axis] < 0.0f)
            {
                return false;
            }
        }
        if (!std::isfinite(description.opacity) || description.opacity < 0.0f || description.opacity > 1.0f
            || !std::isfinite(description.indexOfRefraction) || description.indexOfRefraction < 1.0f)
        {
            return false;
        }
        return true;
    }

    bool updateSurfaceImpl(RadianceSurfaceHandle handle, const RadianceSurfaceDescription *description, RadianceError *error)
    {
        if (description == nullptr)
        {
            setError(error, RadianceError::InvalidDescription);
            return false;
        }
        std::lock_guard<std::mutex> lock(moduleMutex_);
        const std::uint32_t index = findSurfaceLocked(handle);
        if (index == 0xffffffffu)
        {
            setError(error, RadianceError::InvalidHandle);
            return false;
        }
        if (!validateDescription(*description))
        {
            setError(error, RadianceError::InvalidDescription);
            return false;
        }
        // Build into a copy so a rejected description leaves the live surface
        // untouched (the old code overwrote it half-way).
        RcSurface replacement;
        replacement.handle = handle;
        RadianceError localError = RadianceError::None;
        const glm::vec3 oldMin = state_.registry.surfaces[index].worldMin;
        const glm::vec3 oldMax = state_.registry.surfaces[index].worldMax;
        applySurfaceDescriptionLocked(replacement, *description, &localError);
        if (localError != RadianceError::None)
        {
            setError(error, localError);
            return false;
        }
        state_.registry.surfaces[index] = std::move(replacement);
        registryChangedLocked();
        // A deformed surface relights the volume it covered and now covers.
        markDynamicRelightLocked(oldMin, oldMax, state_.registry.surfaces[index].worldMin, state_.registry.surfaces[index].worldMax);
        setError(error, RadianceError::None);
        return true;
    }

    bool updateSurfaceTransformImpl(RadianceSurfaceHandle handle, const float *transformColumnMajor16)
    {
        if (transformColumnMajor16 == nullptr)
        {
            return false;
        }
        std::lock_guard<std::mutex> lock(moduleMutex_);
        const std::uint32_t index = findSurfaceLocked(handle);
        if (index == 0xffffffffu)
        {
            return false;
        }
        for (std::uint32_t element = 0; element < 16; ++element)
        {
            if (!std::isfinite(transformColumnMajor16[element]))
            {
                return false;
            }
        }
        RcSurface &     surface   = state_.registry.surfaces[index];
        const glm::vec3 oldMin = surface.worldMin;
        const glm::vec3 oldMax = surface.worldMax;
        const glm::mat4 transform = makeTransform(transformColumnMajor16);
        if (transform == surface.transform)
        {
            return true; // unchanged: keep the frame clean for the static skip
        }
        // A singular transform is refused and the previous one kept; the
        // caller only sees the boolean.
        if (!updateSurfaceTransform(surface, transform))
        {
            return false;
        }
        state_.tlasDirty  = true;
        state_.staticFrames.sceneDirty = true;
        // A moved surface clears its cards' caustic deposits (their texels
        // describe new world positions), so the read snapshot must carry the
        // cleared state.
        state_.causticsSnapshotDirty = true;
        // A moved surface relights the volume it swept through.
        markDynamicRelightLocked(oldMin, oldMax, surface.worldMin, surface.worldMax);
        return true;
    }

    bool destroySurfaceImpl(RadianceSurfaceHandle handle)
    {
        std::lock_guard<std::mutex> lock(moduleMutex_);
        const std::uint32_t index = findSurfaceLocked(handle);
        if (index == 0xffffffffu)
        {
            return false;
        }
        // A removed surface leaves its volume dark/changed: the probes around
        // it retrace from scratch.
        const glm::vec3 oldMin = state_.registry.surfaces[index].worldMin;
        const glm::vec3 oldMax = state_.registry.surfaces[index].worldMax;
        // Swap-and-pop removal through the shared registry: the last surface
        // moves into the hole and its map entry follows, so removal stays
        // O(1) like the lookup.
        state_.registry.removeAt(index);
        registryChangedLocked();
        markDynamicRelightLocked(oldMin, oldMax, oldMin, oldMax);
        return true;
    }

    bool setViewImpl(const float *viewProjectionColumnMajor16, const float *cameraPosition3)
    {
        if (viewProjectionColumnMajor16 == nullptr || cameraPosition3 == nullptr)
        {
            return false;
        }
        std::lock_guard<std::mutex> lock(moduleMutex_);
        for (std::uint32_t element = 0; element < 16; ++element)
        {
            if (!std::isfinite(viewProjectionColumnMajor16[element]))
            {
                return false;
            }
        }
        for (std::uint32_t axis = 0; axis < 3; ++axis)
        {
            if (!std::isfinite(cameraPosition3[axis]))
            {
                return false;
            }
        }
        // Static-frame skip change detection: an identical repeated setView
        // (same matrices, same eye) leaves the frame clean.
        bool viewChanged = true;
        if (state_.hasView)
        {
            viewChanged = !lighting::matrixEqualsColumnMajor(state_.viewProjection, viewProjectionColumnMajor16)
                || state_.cameraPosition != glm::make_vec3(cameraPosition3);
        }
        if (viewChanged)
        {
            state_.staticFrames.viewDirty = true;
        }
        state_.viewProjection  = glm::make_mat4(viewProjectionColumnMajor16);
        state_.cameraPosition  = glm::make_vec3(cameraPosition3);
        state_.hasView         = true;
        return true;
    }

    // ---- environment snapshot ---------------------------------------------------

    // Snapshots the pbr environment and direct lights into the frame state.
    // Returns true when the snapshot differs from the previous one (version
    // compare), which is the environment-change signal for the static-frame skip.
    bool snapshotEnvironmentLocked()
    {
        RcEnvironmentSnapshot snapshot;
        std::uint64_t         pbrVersion    = 0;
        std::uint64_t         lightsVersion = 0;
        // The fallback environment, the pbr copy, and the direct lights (with
        // the per-light constants precomputed and inactive lights dropped)
        // come from the shared module-support kit, the same fill reflection_field
        // snapshots - the two modules' environment terms stay identical.
        lighting::snapshotEnvironmentInto(snapshot, fallbackEnvironment_, pbrCapability_,
            directLightingCapability_, directLightsScratch_, pbrVersion, lightsVersion);
        snapshot.hasDirectLights = !snapshot.preparedLights.empty();
        const bool environmentChanged = !state_.environmentValid
            || pbrVersion != state_.environmentVersion || lightsVersion != state_.directLightsVersion;
        state_.environmentVersion    = pbrVersion;
        state_.directLightsVersion   = lightsVersion;
        state_.environment = std::move(snapshot);
        state_.environmentValid = true;
        return environmentChanged;
    }

    // ---- evaluate: the Lumen-style frame -----------------------------------------

    TaskScheduler *schedulerLocked()
    {
        return context_ != nullptr ? &context_->taskScheduler() : nullptr;
    }

    bool evaluateImpl(double deltaSeconds, RadianceError *error)
    {
        (void) deltaSeconds;
        std::lock_guard<std::mutex> lock(moduleMutex_);
        if (!state_.hasView)
        {
            setError(error, RadianceError::ViewNotSet);
            return false;
        }
        if (!settings_.enabled)
        {
            setError(error, RadianceError::None);
            return true;
        }
        const auto startTime = std::chrono::steady_clock::now();
        const bool environmentChanged = snapshotEnvironmentLocked();
        ++state_.frameIndex;
        state_.captureTexelsThisFrame.store(0, std::memory_order_relaxed);
        state_.directTexelsThisFrame.store(0, std::memory_order_relaxed);
        state_.indirectTexelsThisFrame.store(0, std::memory_order_relaxed);
        state_.indirectRaysThisFrame.store(0, std::memory_order_relaxed);
        state_.probeTracesThisFrame.store(0, std::memory_order_relaxed);
        state_.screenProbesThisFrame.store(0, std::memory_order_relaxed);
        state_.gatherRaysThisFrame.store(0, std::memory_order_relaxed);

        // Static-frame skip: when the camera, the scene, and the environment
        // are all unchanged and every cache has had enough updates to settle
        // (the pipeline derives that count from the budgets and the amount of
        // cached texels and probes), re-running would only re-blend the same
        // radiance with fresh rays. Return early - and keep the probe version
        // so a renderer polling copyProbes skips its upload too. The skip
        // contract (dirty-flag consumption, the clean-frame counter, the
        // convergence window) lives in the shared tracker.
        const bool viewChanged  = state_.staticFrames.viewDirty;
        const bool sceneChanged = state_.staticFrames.sceneDirty;
        state_.staticFrames.viewDirty  = false;
        state_.staticFrames.sceneDirty = false;
        if (state_.staticFrames.beginEvaluate(settings_.skipUnchangedFrames, viewChanged, sceneChanged,
                environmentChanged))
        {
            state_.framesSkippedStatic.fetch_add(1, std::memory_order_relaxed);
            lastEvaluateMilliseconds_ = 0.0;
            setError(error, RadianceError::None);
            return true;
        }

        TaskScheduler *scheduler = schedulerLocked();
        if (!runRadianceFrame(state_, scheduler))
        {
            // A stage failed half-way: restart capture and lighting so no card
            // keeps a partially written state.
            for (RcSurface &surface : state_.registry.surfaces)
            {
                invalidateSurfaceCards(surface);
            }
            state_.staticFrames.framesSinceDirty = 0;
            state_.staticFrames.sceneDirty       = true;
            // The cleared cards' caustic state must reach the read snapshot
            // with the next successful evaluate.
            state_.causticsSnapshotDirty = true;
            setError(error, RadianceError::EvaluationFailed);
            return false;
        }
        state_.staticFrames.hasPreviousView = true;
        // The exported gather field (radiance_cache.gather): resolved every
        // evaluate once a consumer pushed a viewport, so its contact-scale
        // structure (short-range occlusion, caustic irradiance) reaches the
        // renderer's ambient. The static-frame skip above keeps converged
        // views frozen, and the pass shares the debug gather's budget
        // knobs (gather.screen_scale / rays_per_probe / filters).
        const bool runGatherField = state_.gatherViewportWidth != 0 && state_.gatherViewportHeight != 0
            && settings_.gatherFieldEnabled;
        if (runGatherField || settings_.continuousGather)
        {
            try
            {
                runGatherPasses(state_, scheduler, 1);
            }
            catch (...)
            {
                setError(error, RadianceError::EvaluationFailed);
                return false;
            }
            state_.totalRaysTraced.fetch_add(state_.gatherRaysThisFrame.load(std::memory_order_relaxed),
                std::memory_order_relaxed);
        }
        publishSnapshotLocked();
        publishGatherSnapshotLocked();
        // The caustics read snapshot republishes only when the frame (or a
        // mutation before it) changed the deposited state - the photon pass
        // and the registry/card mutators maintain the dirty flag: a frame
        // whose pass changed nothing leaves the published state in place
        // instead of re-copying the receivers' card arrays, and the read
        // side keeps seeing the last deposited state exactly like
        // copyProbes keeps the last published grid.
        if (state_.causticsSnapshotDirty)
        {
            publishCausticsSnapshotLocked();
            state_.causticsSnapshotDirty = false;
        }

        const auto endTime = std::chrono::steady_clock::now();
        lastEvaluateMilliseconds_ =
            static_cast<double>(std::chrono::duration_cast<std::chrono::microseconds>(endTime - startTime).count())
            / 1000.0;
        // Adaptive budget governor (lighting.update_budget_milliseconds): an
        // EMA of the measured evaluate cost feeds back into the next frame's
        // direct/indirect texel budgets through bounded multiplicative steps
        // (each frame moves at most 25% toward the target), so the refresh
        // converges to whatever rate THIS machine can afford inside the
        // budget instead of a configured texel count that only fits some
        // hardware. The quality/update_speed-scaled budgets stay the ceiling;
        // the floor keeps every tier converging.
        if (settings_.lightingUpdateBudgetMilliseconds > 0.0 && lastEvaluateMilliseconds_ > 0.0)
        {
            state_.governorMeasuredMs = state_.governorMeasuredMs <= 0.0
                ? lastEvaluateMilliseconds_
                : 0.7 * state_.governorMeasuredMs + 0.3 * lastEvaluateMilliseconds_;
            const double ratio = settings_.lightingUpdateBudgetMilliseconds / state_.governorMeasuredMs;
            const double step  = std::clamp(ratio, 0.8, 1.25);
            state_.governorScale = std::clamp(state_.governorScale * step, 0.02, 1.0);
            applyGovernorToBudgets(state_);
        }
        setError(error, RadianceError::None);
        return true;
    }

    // ---- read side ---------------------------------------------------------------

    // Builds and publishes the immutable probe snapshot (module mutex held).
    // With no other holder the previous snapshot's probe buffer is recycled
    // into the new snapshot (buildProbeSnapshot clears and refills; the
    // capacity survives), so steady-state publishing pays no allocation; a
    // renderer still holding the previous object keeps it intact while the
    // new one is pre-reserved to its size and built.
    void publishSnapshotLocked()
    {
        auto snapshot = std::make_shared<RcProbeSnapshot>();
        {
            // The recycle check and the buffer move run under the snapshot
            // mutex: copyProbes copies the published pointer under the same
            // mutex, so a poll either already holds its own reference (the
            // count is above one and the reserve path runs) or copies after
            // this block and reads the drained previous object - an empty
            // probes vector, the same clean zero-copy an unpublished state
            // reports. Checking the count without the mutex would leave a
            // window where a poll grabs the published pointer while this
            // move-from is draining its vector.
            std::lock_guard<std::mutex> lock(snapshotMutex_);
            const std::shared_ptr<RcProbeSnapshot> &previous = snapshot_;
            if (previous != nullptr && previous.use_count() == 1)
            {
                // Sole owner: reuse the buffer (buildProbeSnapshot clears and
                // refills; the capacity survives), so steady-state publishing
                // pays no allocation at all.
                snapshot->probes = std::move(previous->probes);
            }
            else if (previous != nullptr)
            {
                // A renderer still holds the previous snapshot: keep it intact
                // and only pre-reserve the new buffer to its size.
                snapshot->probes.reserve(previous->probes.size());
            }
        }
        buildProbeSnapshot(state_, *snapshot);
        snapshot->version = probeVersion_.fetch_add(1u, std::memory_order_acq_rel) + 1u;
        std::lock_guard<std::mutex> lock(snapshotMutex_);
        snapshot_ = std::move(snapshot);
    }

    // Builds and publishes the immutable gather-field snapshot (module mutex
    // held; the copy side reads it under gatherSnapshotMutex_ exactly like
    // copyProbes reads the probe snapshot). A state without a resolved field
    // (no viewport pushed yet, or the very first frames) publishes an empty
    // snapshot so the copy side reports a clean zero instead of a stale view.
    // The snapshot's field buffer is recycled from the previous snapshot when
    // no other holder keeps it (the probe snapshot's pattern): steady-state
    // publishing pays the fill, not the allocation.
    void publishGatherSnapshotLocked()
    {
        auto snapshot = std::make_shared<RcGatherSnapshot>();
        {
            // The recycle check and the buffer move run under the snapshot
            // mutex (the probe snapshot's contract): copyIrradianceField
            // copies the published pointer under the same mutex, so a poll
            // either already holds its own reference (the reserve path runs)
            // or copies after this block and reads the drained previous
            // object - an empty field, the same clean zero an unpublished
            // state reports.
            std::lock_guard<std::mutex> lock(gatherSnapshotMutex_);
            const std::shared_ptr<RcGatherSnapshot> &previous = gatherSnapshot_;
            if (previous != nullptr && previous.use_count() == 1)
            {
                // Sole owner: reuse the field buffer (the fill below resizes
                // and overwrites it), so steady-state publishing allocates
                // nothing but the snapshot object.
                snapshot->field = std::move(previous->field);
            }
            else if (previous != nullptr)
            {
                snapshot->field.reserve(previous->field.size());
            }
        }
        if (state_.viewWidth != 0 && state_.gatherFiltered.size()
            == static_cast<std::size_t>(state_.viewWidth) * state_.viewHeight)
        {
            snapshot->header.width  = state_.viewWidth;
            snapshot->header.height = state_.viewHeight;
            // viewProjection is stored column-major in the pipeline state's
            // glm::mat4 (glm's own layout), the same convention the header
            // exports.
            for (std::uint32_t column = 0; column < 4; ++column)
            {
                for (std::uint32_t row = 0; row < 4; ++row)
                {
                    snapshot->header.viewProjection[column * 4 + row] = state_.viewProjection[column][row];
                }
            }
            snapshot->header.cameraPosition[0] = state_.cameraPosition.x;
            snapshot->header.cameraPosition[1] = state_.cameraPosition.y;
            snapshot->header.cameraPosition[2] = state_.cameraPosition.z;
            const std::size_t texelCount = state_.gatherFiltered.size();
            snapshot->field.resize(texelCount * radianceGatherTexelFloats);
            for (std::size_t texel = 0; texel < texelCount; ++texel)
            {
                const glm::vec3 &irradiance = state_.gatherFiltered[texel];
                float           *outTexel   = snapshot->field.data() + texel * radianceGatherTexelFloats;
                outTexel[0] = irradiance.r;
                outTexel[1] = irradiance.g;
                outTexel[2] = irradiance.b;
                outTexel[3] = texel < state_.gatherFieldValid.size() && state_.gatherFieldValid[texel] != 0 ? 1.0f : 0.0f;
                outTexel[4] = texel < state_.gatherFieldOcclusion.size() ? state_.gatherFieldOcclusion[texel] : 1.0f;
            }
        }
        // Diagnostic dump (radiance_cache.debug.export_field_prefix): the raw
        // exported field exactly as the renderer receives it - irradiance
        // through a fixed reinhard for display, occlusion as a gray scale.
        // Overwritten every publish, so the final files are the last publish.
        if (!settings_.debugExportFieldPrefix.empty() && snapshot->field.size()
            == static_cast<std::size_t>(state_.viewWidth) * state_.viewHeight * radianceGatherTexelFloats)
        {
            const std::uint32_t dumpWidth  = state_.viewWidth;
            const std::uint32_t dumpHeight = state_.viewHeight;
            std::vector<std::uint8_t> rgb(static_cast<std::size_t>(dumpWidth) * dumpHeight * 3, 0u);
            std::vector<std::uint8_t> gray(static_cast<std::size_t>(dumpWidth) * dumpHeight * 3, 0u);
            for (std::size_t texel = 0; texel < static_cast<std::size_t>(dumpWidth) * dumpHeight; ++texel)
            {
                const float *source = snapshot->field.data() + texel * radianceGatherTexelFloats;
                const auto   store  = [](float value)
                {
                    return static_cast<std::uint8_t>(std::clamp(value, 0.0f, 1.0f) * 255.0f + 0.5f);
                };
                for (std::uint32_t channel = 0; channel < 3; ++channel)
                {
                    const float c = source[channel];
                    rgb[texel * 3 + channel] = store(c / (1.0f + c));
                }
                const std::uint8_t occlusionByte = store(source[4]);
                gray[texel * 3 + 0] = occlusionByte;
                gray[texel * 3 + 1] = occlusionByte;
                gray[texel * 3 + 2] = occlusionByte;
            }
            const std::string prefix         = settings_.debugExportFieldPrefix;
            const std::string irradiancePath = prefix + "_irradiance.ppm";
            const std::string occlusionPath  = prefix + "_occlusion.ppm";
            util::writePpmRgb(irradiancePath.c_str(), dumpWidth, dumpHeight, rgb.data(),
                static_cast<std::size_t>(dumpWidth) * 3);
            util::writePpmRgb(occlusionPath.c_str(), dumpWidth, dumpHeight, gray.data(),
                static_cast<std::size_t>(dumpWidth) * 3);
        }
        snapshot->version = state_.gatherFieldVersion;
        std::lock_guard<std::mutex> lock(gatherSnapshotMutex_);
        gatherSnapshot_ = std::move(snapshot);
    }

    // Builds and publishes the immutable caustics read snapshot (module mutex
    // held, after the frame's photon commit). sampleCausticsIrradiance reads
    // it under causticsSnapshotMutex_ only - the capability contract promises
    // that entry never waits on a running evaluate - and a renderer between
    // evaluates sees the last deposited state, exactly like copyProbes.
    void publishCausticsSnapshotLocked()
    {
        auto snapshot = std::make_shared<RcCausticsSnapshot>();
        buildCausticsSnapshot(state_, *snapshot);
        snapshot->version = probeVersion_.load(std::memory_order_acquire);
        std::lock_guard<std::mutex> lock(causticsSnapshotMutex_);
        causticsSnapshot_ = std::move(snapshot);
    }

    bool sampleCausticsIrradianceImpl(const float *position, const float *normal, float *outIrradiance)
    {
        if (position == nullptr || normal == nullptr || outIrradiance == nullptr)
        {
            return false;
        }
        const glm::vec3 samplePosition = glm::make_vec3(position);
        const glm::vec3 sampleNormal   = glm::make_vec3(normal);
        // The read side of the registry runs on the published caustics
        // snapshot alone (the tiny snapshot mutex - never the module mutex
        // a running evaluate holds for its whole frame), matching the
        // capability contract: callers between evaluates see the last
        // deposited state without waiting for the frame to finish.
        std::shared_ptr<const RcCausticsSnapshot> snapshot;
        {
            std::lock_guard<std::mutex> lock(causticsSnapshotMutex_);
            snapshot = causticsSnapshot_;
        }
        if (snapshot == nullptr)
        {
            return false;
        }
        for (const RcCausticSurfaceSnapshot &receiver : snapshot->receivers)
        {
            // Bounds first (cheap reject); the card-texel read then confirms
            // the position actually lies on the receiver's surface.
            if (glm::any(glm::lessThan(samplePosition, receiver.worldMin))
                || glm::any(glm::greaterThan(samplePosition, receiver.worldMax)))
            {
                continue;
            }
            glm::vec3 irradiance(0.0f);
            if (sampleCausticsSurfaceIrradiance(receiver, snapshot->texelDepthTolerance, samplePosition,
                    sampleNormal, irradiance))
            {
                outIrradiance[0] = irradiance.x;
                outIrradiance[1] = irradiance.y;
                outIrradiance[2] = irradiance.z;
                return true;
            }
        }
        return false;
    }

    std::uint32_t copyProbesImpl(RadianceProbe *output, std::uint32_t capacity, RadianceProbeHeader *outHeader,
        std::uint64_t *outVersion) const
    {
        // Only the tiny snapshot mutex: a renderer polling every frame never
        // waits for a running evaluate().
        std::shared_ptr<const RcProbeSnapshot> snapshot;
        {
            std::lock_guard<std::mutex> lock(snapshotMutex_);
            snapshot = snapshot_;
        }
        if (snapshot == nullptr)
        {
            if (outVersion != nullptr)
            {
                *outVersion = 0;
            }
            if (outHeader != nullptr)
            {
                *outHeader = RadianceProbeHeader{};
            }
            return 0;
        }
        if (outVersion != nullptr)
        {
            *outVersion = snapshot->version;
        }
        if (outHeader != nullptr)
        {
            *outHeader = snapshot->header;
        }
        if (output == nullptr || capacity == 0)
        {
            return 0;
        }
        const std::uint32_t copied = std::min<std::uint32_t>(capacity, static_cast<std::uint32_t>(snapshot->probes.size()));
        std::copy(snapshot->probes.begin(), snapshot->probes.begin() + copied, output);
        return copied;
    }

    bool setGatherViewportImpl(std::uint32_t viewportWidth, std::uint32_t viewportHeight)
    {
        std::lock_guard<std::mutex> lock(moduleMutex_);
        if (viewportWidth == 0 || viewportHeight == 0)
        {
            // Zero dimensions deactivate the field (the pass and the export
            // publish an empty snapshot, so the consumer's fallback ambient
            // takes over cleanly).
            state_.gatherViewportWidth  = 0;
            state_.gatherViewportHeight = 0;
            publishGatherSnapshotLocked();
            return true;
        }
        state_.gatherViewportWidth  = viewportWidth;
        state_.gatherViewportHeight = viewportHeight;
        return true;
    }

    std::uint32_t copyIrradianceFieldImpl(float *output, std::uint32_t capacityTexels,
        RadianceGatherHeader *outHeader, std::uint64_t *outVersion) const
    {
        // Only the gather snapshot mutex, the copyProbes contract: a renderer
        // polling every frame never waits for a running evaluate().
        std::shared_ptr<const RcGatherSnapshot> snapshot;
        {
            std::lock_guard<std::mutex> lock(gatherSnapshotMutex_);
            snapshot = gatherSnapshot_;
        }
        if (snapshot == nullptr)
        {
            if (outVersion != nullptr)
            {
                *outVersion = 0;
            }
            if (outHeader != nullptr)
            {
                *outHeader = RadianceGatherHeader{};
            }
            return 0;
        }
        if (outVersion != nullptr)
        {
            *outVersion = snapshot->version;
        }
        if (outHeader != nullptr)
        {
            *outHeader = snapshot->header;
        }
        if (output == nullptr || capacityTexels == 0)
        {
            return 0;
        }
        const std::size_t texelCount = snapshot->field.size() / radianceGatherTexelFloats;
        const std::size_t copiedTexels = std::min<std::size_t>(capacityTexels, texelCount);
        std::copy(snapshot->field.begin(), snapshot->field.begin() + copiedTexels * radianceGatherTexelFloats, output);
        return static_cast<std::uint32_t>(copiedTexels);
    }

    bool statisticsImpl(RadianceStatistics *outStatistics) const
    {
        if (outStatistics == nullptr)
        {
            return false;
        }
        std::lock_guard<std::mutex> lock(moduleMutex_);
        outStatistics->frameIndex               = state_.frameIndex;
        outStatistics->surfaces                 = static_cast<std::uint32_t>(state_.registry.surfaces.size());
        std::uint64_t triangles                 = 0;
        std::uint64_t cardTexels                = 0;
        for (const RcSurface &surface : state_.registry.surfaces)
        {
            triangles += surface.geometry.indices.size() / 3;
            for (const RcCard &card : surface.cards)
            {
                cardTexels += card.totalTexels();
            }
        }
        outStatistics->triangles                = triangles;
        outStatistics->cards                    = static_cast<std::uint32_t>(state_.cardRefs.size());
        outStatistics->cardTexels               = cardTexels;
        outStatistics->captureTexelsThisFrame   = state_.captureTexelsThisFrame.load(std::memory_order_relaxed);
        outStatistics->directTexelsThisFrame    = state_.directTexelsThisFrame.load(std::memory_order_relaxed);
        outStatistics->indirectTexelsThisFrame  = state_.indirectTexelsThisFrame.load(std::memory_order_relaxed);
        outStatistics->indirectRaysThisFrame    = state_.indirectRaysThisFrame.load(std::memory_order_relaxed);
        outStatistics->probeTracesThisFrame     = state_.probeTracesThisFrame.load(std::memory_order_relaxed);
        outStatistics->screenProbesThisFrame    = state_.screenProbesThisFrame.load(std::memory_order_relaxed);
        outStatistics->gatherRaysThisFrame      = state_.gatherRaysThisFrame.load(std::memory_order_relaxed);
        outStatistics->totalRaysTraced          = state_.totalRaysTraced.load(std::memory_order_relaxed);
        outStatistics->framesSkippedStatic      = state_.framesSkippedStatic.load(std::memory_order_relaxed);
        outStatistics->lastEvaluateMilliseconds = lastEvaluateMilliseconds_;
        return true;
    }

    bool resolveProfileImpl(const renderer::DeviceProfile *device, RadianceProfile *outProfile) const
    {
        if (device == nullptr || outProfile == nullptr)
        {
            return false;
        }
        // The settings snapshot must not race a live configuration reload
        // (onConfigurationReloaded swaps the whole RcSettings under the
        // module mutex), so take the same lock every other settings reader
        // holds; the entry is called rarely (device selection), never per
        // frame.
        const RcSettings settings = [this]()
        {
            std::lock_guard<std::mutex> lock(moduleMutex_);
            return settings_;
        }();
        // Device-class scaling like the render graph's profile resolution:
        // Vulkan discrete 1.0, integrated 0.5, everything else (other Vulkan
        // classes, non-Vulkan, CPU) the 0.25 floor so headless use stays
        // responsive.
        float scale = 0.25f;
        if (device->isVulkan)
        {
            switch (device->deviceClass)
            {
            case renderer::DeviceClass::DiscreteGpu:
                scale = 1.0f;
                break;
            case renderer::DeviceClass::IntegratedGpu:
                scale = 0.5f;
                break;
            default:
                scale = 0.25f;
                break;
            }
        }
        outProfile->captureTexelsPerFrame =
            std::max(4096u, static_cast<std::uint32_t>(static_cast<float>(settings.captureTexelsPerFrame) * scale));
        outProfile->directTexelsPerFrame =
            std::max(1024u, static_cast<std::uint32_t>(static_cast<float>(settings.directTexelsPerFrame) * scale));
        outProfile->indirectTexelsPerFrame =
            std::max(1024u, static_cast<std::uint32_t>(static_cast<float>(settings.indirectTexelsPerFrame) * scale));
        outProfile->probeUpdatesPerFrame =
            std::max(4u, static_cast<std::uint32_t>(static_cast<float>(settings.probeUpdatesPerFrame) * scale));
        return true;
    }

    // The debug views are produced on demand: the GBuffer is rasterized for
    // the current camera and, for the views that include the screen-space
    // gather, a few accumulation passes run first so the temporal filter has
    // converged (unless debug.continuous_gather keeps it warm every frame).
    bool debugExportImpl(RadianceDebugView view, const char *filePath, RadianceError *error)
    {
        if (filePath == nullptr)
        {
            setError(error, RadianceError::ExportFailed);
            return false;
        }
        std::lock_guard<std::mutex> lock(moduleMutex_);
        if (!state_.hasView || !state_.environmentValid)
        {
            setError(error, RadianceError::ViewNotSet);
            return false;
        }
        try
        {
            ensureSceneTlas(state_);
            TaskScheduler *scheduler = schedulerLocked();
            const bool needsGather = view == RadianceDebugView::FinalImage || view == RadianceDebugView::GiOnly;
            const std::uint32_t passes = needsGather
                ? (settings_.continuousGather ? 1u : std::max(settings_.exportGatherFrames, 1u))
                : 0u;
            runGatherPasses(state_, scheduler, passes);
            return exportDebugView(state_, scheduler, view, filePath, error);
        }
        catch (...)
        {
            setError(error, RadianceError::ExportFailed);
            return false;
        }
    }

    struct CardKey
    {
        float         texelsPerMeter;
        std::uint32_t maxAxis;
        std::uint32_t maxCards;
        std::uint32_t layers;
        std::uint64_t maxTexels;
        bool operator==(const CardKey &other) const
        {
            return texelsPerMeter == other.texelsPerMeter && maxAxis == other.maxAxis && maxCards == other.maxCards
                && layers == other.layers && maxTexels == other.maxTexels;
        }
    };

    ParticipantManifest        manifest_;
    RadianceCacheCapability          capability_{};
    // The screen-space gather field export ("radiance_cache.gather"); the
    // same module instance backs both capabilities and one mutex serializes
    // them.
    RadianceGatherCapability          gatherCapability_{};
    ParticipantContext        *context_                  = nullptr;
    pbr::PbrCapability        *pbrCapability_            = nullptr;
    direct_lighting::DirectLightingCapability *directLightingCapability_ = nullptr;
    SubscriptionToken reloadSubscription_ = 0;

    // Built-in environment used when the pbr capability is absent; fed from
    // the [radiance_cache.environment] configuration keys (the shared
    // module-support kit's FallbackEnvironment, the same defaults and
    // fallback behavior reflection_field applies).
    lighting::FallbackEnvironment fallbackEnvironment_;
    // Worst-case light buffer reused by the per-frame environment snapshot.
    std::vector<direct_lighting::DirectLight> directLightsScratch_;
    // Host shape queried once (the Auto quality preset derives its scale from
    // it; system queries must not run per frame).
    std::uint32_t processorCount_ = util::logicalProcessorCount();

    mutable std::mutex moduleMutex_;
    RcSettings         settings_;
    RcPipelineState    state_;
    std::uint32_t      builtDirectionResolution_ = 0;
    std::uint32_t      builtScreenProbeResolution_ = 0;
    float              builtProbeSpacing_        = 0.0f;
    float              builtLevel1Factor_        = 0.0f;
    std::uint32_t      builtProbeDimension_      = 0;
    CardKey            builtCardKey_{0.0f, 0, 0, 0, 0};
    double             lastEvaluateMilliseconds_ = 0.0;
    std::atomic<std::uint64_t> probeVersion_{0};
    mutable std::mutex                     snapshotMutex_;
    std::shared_ptr<RcProbeSnapshot> snapshot_;
    // Gather-field snapshot (the copyIrradianceField read side), published
    // under its own snapshot mutex like the probe snapshot. The caustics
    // read snapshot (the sampleCausticsIrradiance read side) is published the
    // same way, so that entry never waits on a running evaluate.
    mutable std::mutex                     gatherSnapshotMutex_;
    std::shared_ptr<RcGatherSnapshot> gatherSnapshot_;
    mutable std::mutex                     causticsSnapshotMutex_;
    std::shared_ptr<const RcCausticsSnapshot> causticsSnapshot_;
};

} // namespace
} // namespace radiance_cache
} // namespace engine

// Module entry table: the one exported symbol the kernel loads. Declares the
// module name/version and its two provided capabilities - "radiance_cache"
// (world probe grid) and "radiance_cache.gather" (screen-space final gather
// field); the pbr and direct_lighting environments are optional inputs, no
// permissions.
extern "C" ENGINE_MODULE_EXPORT const engine::EngineModuleEntryTable *engineQueryModuleEntryTable()
{
    static const char *const                    provided[] = {"radiance_cache", "radiance_cache.gather"};
    static const char *const                    optional[] = {"pbr", "direct_lighting"};
    static const engine::EngineModuleEntryTable entry
        = {.abiVersion     = engine::engineModuleAbiVersion,
            .moduleName    = "radiance_cache",
            .moduleVersion = "0.1.0",
            .createModule  = []() -> engine::ModuleInterface *
            { return new engine::radiance_cache::RadianceCacheModule(); },
            .providedCapabilities    = provided,
            .providedCapabilityCount = 2,
            .requiredCapabilities    = nullptr,
            .requiredCapabilityCount = 0,
            .optionalCapabilities    = optional,
            .optionalCapabilityCount = 2,
            .declaredPermissions     = nullptr,
            .declaredPermissionCount = 0};
    return &entry;
}
