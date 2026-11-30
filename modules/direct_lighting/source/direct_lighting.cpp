// direct_lighting module implementation.
//
// Keeps a capacity-limited registry of validated, direction-normalized lights
// under one mutex and maintains a priority-sorted "active" snapshot for renderers.
// copyLights plus an atomic version counter let consumers detect changes
// cheaply; resolveProfile maps a renderer::DeviceProfile to a light budget.

#include <engine/direct_lighting/capabilities.hpp>
#include <engine/kernel/module_api.hpp>
#include <engine/kernel/participant_interface.hpp>
#include <engine/kernel/participant_manifest.hpp>
#include <engine/renderer/device_profile.hpp>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

namespace engine
{
namespace direct_lighting
{
namespace
{

// Writes an error code through an optional out-parameter.
void setError(DirectLightingError *output, DirectLightingError value)
{
    if (output != nullptr)
    {
        *output = value;
    }
}

// Whole-struct validator: every float finite, ranges hold (range > 0, inner
// <= outer <= pi/2, non-negative intensity and color), and Directional/Spot
// directions are non-degenerate (checked in double precision to resist
// squaring tiny float components).
bool validDescription(const DirectLightDescription &value)
{
    if (value.type > DirectLightType::Spot || !std::isfinite(value.intensity) || value.intensity < 0.0f
        || !std::isfinite(value.range) || value.range <= 0.0f || !std::isfinite(value.innerConeRadians)
        || !std::isfinite(value.outerConeRadians) || value.innerConeRadians < 0.0f
        || value.outerConeRadians < value.innerConeRadians || value.outerConeRadians > 1.5707964f)
    {
        return false;
    }
    for (std::size_t axis = 0; axis < 3; ++axis)
    {
        if (!std::isfinite(value.position[axis]) || !std::isfinite(value.direction[axis])
            || !std::isfinite(value.color[axis]) || value.color[axis] < 0.0f)
        {
            return false;
        }
    }
    if (value.type == DirectLightType::Directional || value.type == DirectLightType::Spot)
    {
        const double lengthSquared = static_cast<double>(value.direction[0]) * value.direction[0]
                                   + static_cast<double>(value.direction[1]) * value.direction[1]
                                   + static_cast<double>(value.direction[2]) * value.direction[2];
        if (!std::isfinite(lengthSquared) || lengthSquared < 1.0e-12)
        {
            return false;
        }
    }
    return true;
}

// Normalizes direction for Directional/Spot lights; safe because
// validDescription already rejected degenerate directions.
DirectLightDescription normalizeDescription(const DirectLightDescription &source)
{
    DirectLightDescription result = source;
    if (result.type == DirectLightType::Directional || result.type == DirectLightType::Spot)
    {
        const double length = std::sqrt(static_cast<double>(result.direction[0]) * result.direction[0]
                                        + static_cast<double>(result.direction[1]) * result.direction[1]
                                        + static_cast<double>(result.direction[2]) * result.direction[2]);
        for (std::size_t axis = 0; axis < 3; ++axis)
        {
            result.direction[axis] = static_cast<float>(result.direction[axis] / length);
        }
    }
    return result;
}

// Exact-value comparison used to skip snapshot churn when updateLight
// receives an unchanged description.
bool sameDescription(const DirectLightDescription &left, const DirectLightDescription &right)
{
    if (left.type != right.type || left.intensity != right.intensity || left.range != right.range
        || left.innerConeRadians != right.innerConeRadians || left.outerConeRadians != right.outerConeRadians
        || left.priority != right.priority || left.layerMask != right.layerMask || left.enabled != right.enabled)
    {
        return false;
    }
    for (std::size_t axis = 0; axis < 3; ++axis)
    {
        if (left.position[axis] != right.position[axis] || left.direction[axis] != right.direction[axis]
            || left.color[axis] != right.color[axis])
        {
            return false;
        }
    }
    return true;
}

// Module singleton backing the "direct_lighting" capability. mutex_ guards
// the light arrays; version_ is atomic so consumers can watch for changes.
class DirectLightingModule final : public ModuleInterface
{
public:
    DirectLightingModule()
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
        // [direct_lighting] max_lights: 0 means "automatic" (device-dependent
        // in resolveProfile, hard max in createLight). Values above
        // maxDirectLights are clamped; negatives are ignored.
        configuredMaxLights_ = 0;
        configuredMaximumRegisteredLights_ = 256;
        // [direct_lighting.budgets] per-device automatic budgets resolveProfile
        // picks between when max_lights is 0. 0 disables the class (the
        // uniform-buffer range still caps the result). The budgets table nests
        // under [direct_lighting], so the reads go through the dotted-path
        // lookup ("budgets.<key>") - a literal "direct_lighting.budgets"
        // section name would never match the nested document.
        budgetBaseLights_               = 8;
        budgetDiscreteGpuLights_       = 32;
        budgetIntegratedGpuLights_     = 24;
        budgetVirtualGpuLights_        = 16;
        // Budget a Vulkan device without compute shaders resolves to at most:
        // the light loop falls back to per-draw uniform updates there, so an
        // unbounded light array would exceed the per-frame update budget.
        budgetNoComputeShaderLights_   = 16;
        const auto budgetKey = [&](const char *key, std::uint32_t fallback)
        {
            const auto value = context.configurationIntegerInSection(
                "direct_lighting", std::string("budgets.") + key);
            return value.has_value() && *value >= 0 && *value <= maxDirectLights
                ? static_cast<std::uint32_t>(*value)
                : fallback;
        };
        budgetBaseLights_           = budgetKey("base_lights", budgetBaseLights_);
        budgetDiscreteGpuLights_   = budgetKey("vulkan_discrete_gpu_lights", budgetDiscreteGpuLights_);
        budgetIntegratedGpuLights_ = budgetKey("vulkan_integrated_gpu_lights", budgetIntegratedGpuLights_);
        budgetVirtualGpuLights_    = budgetKey("vulkan_virtual_gpu_lights", budgetVirtualGpuLights_);
        budgetNoComputeShaderLights_ = budgetKey("no_compute_shader_lights", budgetNoComputeShaderLights_);
        if (const auto value = context.configurationIntegerInSection("direct_lighting", "maximum_registered_lights");
            value.has_value() && *value >= 1 && *value <= 65536)
        {
            configuredMaximumRegisteredLights_ = static_cast<std::uint32_t>(*value);
        }
        lights_.reserve(configuredMaximumRegisteredLights_);
        snapshot_.reserve(configuredMaximumRegisteredLights_);
        lightIndices_.reserve(configuredMaximumRegisteredLights_);
        if (const auto value = context.configurationIntegerInSection("direct_lighting", "max_lights");
            value.has_value() && *value >= 0)
        {
            configuredMaxLights_ = static_cast<std::uint32_t>(
                std::min<std::int64_t>(*value, static_cast<std::int64_t>(maxDirectLights)));
        }
    }

    void start() override
    {}

    void stop() override
    {
        // Clears the registry and snapshot; the version bump makes copyLights
        // consumers observe the (empty) change.
        std::lock_guard<std::mutex> lock(mutex_);
        lights_.clear();
        snapshot_.clear();
        lightIndices_.clear();
        lightCount_    = 0;
        snapshotCount_ = 0;
        version_.fetch_add(1u, std::memory_order_release);
    }

    void *capabilityPointerFor(const std::string &name) override
    {
        return name == DirectLightingCapability::capabilityName ? &capability_ : nullptr;
    }

private:
    static ParticipantManifest makeManifest()
    {
        return ParticipantManifest{
            .name                 = "direct_lighting",
            .kind                 = ParticipantKind::EngineModule,
            .version              = "0.1.0",
            .providedCapabilities = {"direct_lighting"}};
    }

    void assignCapabilityPointers()
    {
        capability_.self        = this;
        capability_.createLight = [](void *self, const DirectLightDescription *description, DirectLightingError *error)
        { return static_cast<DirectLightingModule *>(self)->createLightImpl(description, error); };
        capability_.updateLight = [](void                          *self,
                                      DirectLightHandle             light,
                                      const DirectLightDescription *description,
                                      DirectLightingError          *error)
        { return static_cast<DirectLightingModule *>(self)->updateLightImpl(light, description, error); };
        capability_.destroyLight = [](void *self, DirectLightHandle light)
        { return static_cast<DirectLightingModule *>(self)->destroyLightImpl(light); };
        capability_.setEnabled = [](void *self, DirectLightHandle light, bool enabled)
        { return static_cast<DirectLightingModule *>(self)->setEnabledImpl(light, enabled); };
        capability_.copyLights = [](void *self, DirectLight *output, std::uint32_t capacity, std::uint64_t *version)
        { return static_cast<DirectLightingModule *>(self)->copyLightsImpl(output, capacity, version); };
        capability_.resolveProfile = [](void *self, const renderer::DeviceProfile *device, DirectLightingProfile *output)
        { return static_cast<DirectLightingModule *>(self)->resolveProfileImpl(device, output); };
    }

    DirectLightHandle createLightImpl(const DirectLightDescription *description, DirectLightingError *error)
    {
        if (description == nullptr || !validDescription(*description))
        {
            setError(error, DirectLightingError::InvalidDescription);
            return invalidDirectLight;
        }
        std::lock_guard<std::mutex> lock(mutex_);
        // max_lights preserves its legacy registry cap when explicitly set;
        // otherwise the separate registry budget may exceed the renderer cap.
        const std::uint32_t configuredCapacity
            = configuredMaxLights_ == 0
                ? configuredMaximumRegisteredLights_
                : std::min(configuredMaxLights_, configuredMaximumRegisteredLights_);
        if (lightCount_ >= configuredCapacity)
        {
            setError(error, DirectLightingError::CapacityReached);
            return invalidDirectLight;
        }
        // Handles are never reused; also refuse when the 32-bit space is
        // exhausted (nextHandle_ wrapped to the sentinel or its max).
        if (nextHandle_ == invalidDirectLight || nextHandle_ == std::numeric_limits<DirectLightHandle>::max())
        {
            setError(error, DirectLightingError::CapacityReached);
            return invalidDirectLight;
        }
        const DirectLightHandle handle = nextHandle_++;
        try
        {
            lights_.push_back(DirectLight{.handle = handle, .description = normalizeDescription(*description)});
            lightIndices_.emplace(handle, lightCount_);
        }
        catch (...)
        {
            if (lights_.size() > lightCount_)
                lights_.pop_back();
            setError(error, DirectLightingError::CapacityReached);
            return invalidDirectLight;
        }
        ++lightCount_;
        rebuildSnapshotLocked();
        version_.fetch_add(1u, std::memory_order_release);
        setError(error, DirectLightingError::None);
        return handle;
    }

    bool updateLightImpl(
        DirectLightHandle handle, const DirectLightDescription *description, DirectLightingError *error)
    {
        if (description == nullptr || !validDescription(*description))
        {
            setError(error, DirectLightingError::InvalidDescription);
            return false;
        }
        std::lock_guard<std::mutex> lock(mutex_);
        const std::uint32_t         index = findLightLocked(handle);
        if (index == lightCount_)
        {
            setError(error, DirectLightingError::InvalidHandle);
            return false;
        }
        const DirectLightDescription normalized = normalizeDescription(*description);
        const DirectLightDescription previous   = lights_[index].description;
        if (sameDescription(previous, normalized))
        {
            setError(error, DirectLightingError::None);
            return true;
        }
        // If only inert fields changed (light still active, same priority)
        // the snapshot entry is patched in place; otherwise the snapshot must
        // be rebuilt because membership or order changed.
        const bool wasActive       = previous.enabled && previous.intensity > 0.0f
                                  && (previous.color[0] > 0.0f || previous.color[1] > 0.0f || previous.color[2] > 0.0f);
        const bool isActive        = normalized.enabled && normalized.intensity > 0.0f
                                  && (normalized.color[0] > 0.0f || normalized.color[1] > 0.0f || normalized.color[2] > 0.0f);
        lights_[index].description = normalized;
        if (wasActive != isActive || previous.priority != normalized.priority)
        {
            rebuildSnapshotLocked();
        }
        else if (isActive)
        {
            for (std::uint32_t snapshotIndex = 0; snapshotIndex < snapshotCount_; ++snapshotIndex)
            {
                if (snapshot_[snapshotIndex].handle == handle)
                {
                    snapshot_[snapshotIndex] = lights_[index];
                    break;
                }
            }
        }
        version_.fetch_add(1u, std::memory_order_release);
        setError(error, DirectLightingError::None);
        return true;
    }

    bool destroyLightImpl(DirectLightHandle handle)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        const std::uint32_t         index = findLightLocked(handle);
        if (index == lightCount_)
        {
            return false;
        }
        // Swap-remove: the registry is unordered; the snapshot is what
        // consumers read.
        const std::uint32_t lastIndex = lightCount_ - 1u;
        lightIndices_.erase(handle);
        if (index != lastIndex)
        {
            lights_[index] = lights_[lastIndex];
            const auto moved = lightIndices_.find(lights_[index].handle);
            if (moved != lightIndices_.end())
                moved->second = index;
        }
        lights_.pop_back();
        --lightCount_;
        rebuildSnapshotLocked();
        version_.fetch_add(1u, std::memory_order_release);
        return true;
    }

    bool setEnabledImpl(DirectLightHandle handle, bool enabled)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        const std::uint32_t         index = findLightLocked(handle);
        if (index == lightCount_)
        {
            return false;
        }
        // Toggling enabled changes snapshot membership, so rebuild.
        if (lights_[index].description.enabled != enabled)
        {
            lights_[index].description.enabled = enabled;
            rebuildSnapshotLocked();
            version_.fetch_add(1u, std::memory_order_release);
        }
        return true;
    }

    // Copies the active snapshot (priority-sorted), truncated to capacity.
    // With a null/zero-capacity buffer it still reports the current version,
    // letting callers size their buffer and detect changes. Returns the count.
    std::uint32_t copyLightsImpl(DirectLight *output, std::uint32_t capacity, std::uint64_t *outVersion) const
    {
        if (output == nullptr || capacity == 0)
        {
            if (outVersion != nullptr)
            {
                *outVersion = version_.load(std::memory_order_acquire);
            }
            return 0;
        }

        std::lock_guard<std::mutex> lock(mutex_);
        if (outVersion != nullptr)
        {
            *outVersion = version_.load(std::memory_order_relaxed);
        }
        const std::uint32_t count = std::min(capacity, snapshotCount_);
        std::copy_n(snapshot_.begin(), count, output);
        return count;
    }

    // The handle index keeps registry updates O(1) as the configured registry
    // grows beyond the renderer's per-draw light limit.
    std::uint32_t findLightLocked(DirectLightHandle handle) const
    {
        const auto found = lightIndices_.find(handle);
        return found != lightIndices_.end() && found->second < lightCount_
                ? found->second
                : lightCount_;
    }

    // Rebuilds the renderer-facing snapshot: only enabled lights with
    // radiance (positive intensity and a non-zero color channel), sorted by
    // descending priority then ascending handle for a stable order.
    void rebuildSnapshotLocked()
    {
        snapshot_.clear();
        for (std::uint32_t index = 0; index < lightCount_; ++index)
        {
            const DirectLight            &light       = lights_[index];
            const DirectLightDescription &description = light.description;
            const bool                    hasRadiance
                = description.intensity > 0.0f
               && (description.color[0] > 0.0f || description.color[1] > 0.0f || description.color[2] > 0.0f);
            if (description.enabled && hasRadiance)
            {
                snapshot_.push_back(light);
            }
        }
        snapshotCount_ = static_cast<std::uint32_t>(snapshot_.size());
        std::sort(snapshot_.begin(),
            snapshot_.end(),
            [](const DirectLight &left, const DirectLight &right)
            {
                if (left.description.priority != right.description.priority)
                {
                    return left.description.priority > right.description.priority;
                }
                return left.handle < right.handle;
            });
    }

    bool resolveProfileImpl(const renderer::DeviceProfile *device, DirectLightingProfile *output) const
    {
        if (device == nullptr || output == nullptr)
        {
            return false;
        }
        // Vulkan light budgets by device class (the [direct_lighting.budgets]
        // keys); without compute shaders the budget is capped at 16.
        // Non-Vulkan devices use the base budget.
        std::uint32_t automatic = budgetBaseLights_;
        if (device->isVulkan)
        {
            switch (device->deviceClass)
            {
            case renderer::DeviceClass::DiscreteGpu:
                automatic = budgetDiscreteGpuLights_;
                break;
            case renderer::DeviceClass::IntegratedGpu:
                automatic = budgetIntegratedGpuLights_;
                break;
            case renderer::DeviceClass::VirtualGpu:
                automatic = budgetVirtualGpuLights_;
                break;
            default:
                automatic = budgetBaseLights_;
                break;
            }
            if (!device->computeShader)
            {
                automatic = std::min(automatic, budgetNoComputeShaderLights_);
            }
        }
        // Uniform-buffer budget for the light array: 176 bytes of fixed block
        // data plus 64 bytes per light. A too-small UBO range means no lights.
        std::uint32_t hardwareLimit = maxDirectLights;
        if (device->isVulkan)
        {
            constexpr std::uint64_t fixedUniformBytes = 176;
            constexpr std::uint64_t bytesPerLight     = 64;
            hardwareLimit = device->maxUniformBufferRange < fixedUniformBytes
                              ? 0u
                              : static_cast<std::uint32_t>(std::min<std::uint64_t>(maxDirectLights,
                                    (device->maxUniformBufferRange - fixedUniformBytes) / bytesPerLight));
            automatic     = std::min(automatic, hardwareLimit);
        }
        output->maxLights = configuredMaxLights_ == 0 ? automatic : std::min(configuredMaxLights_, hardwareLimit);
        return true;
    }

    ParticipantManifest      manifest_;
    DirectLightingCapability capability_{};
    // Authoritative registry (swap-remove order) and the sorted renderer
    // view. nextHandle_ never reuses ids; version_ bumps on every mutation.
    mutable std::mutex                       mutex_;
    std::vector<DirectLight>                 lights_;
    std::vector<DirectLight>                 snapshot_;
    std::unordered_map<DirectLightHandle, std::uint32_t> lightIndices_;
    std::uint32_t                            lightCount_    = 0;
    std::uint32_t                            snapshotCount_ = 0;
    DirectLightHandle                        nextHandle_    = 1;
    std::atomic<std::uint64_t>               version_{1};
    std::uint32_t                            configuredMaxLights_ = 0;
    std::uint32_t                            configuredMaximumRegisteredLights_ = 256;
    // Per-device-class automatic budgets of resolveProfile (the
    // [direct_lighting.budgets] keys), all capped by maxDirectLights.
    std::uint32_t                            budgetBaseLights_           = 8;
    std::uint32_t                            budgetDiscreteGpuLights_   = 32;
    std::uint32_t                            budgetIntegratedGpuLights_ = 24;
    std::uint32_t                            budgetVirtualGpuLights_    = 16;
    std::uint32_t                            budgetNoComputeShaderLights_ = 16;
};

} // namespace
} // namespace direct_lighting
} // namespace engine

// Module entry table: the one exported symbol the kernel loads. Declares the
// module name/version and the single provided "direct_lighting" capability; no
// required or optional capabilities, no declared permissions.
extern "C" ENGINE_MODULE_EXPORT const engine::EngineModuleEntryTable *engineQueryModuleEntryTable()
{
    static const char *const                    provided[] = {"direct_lighting"};
    static const engine::EngineModuleEntryTable entry
        = {.abiVersion     = engine::engineModuleAbiVersion,
            .moduleName    = "direct_lighting",
            .moduleVersion = "0.1.0",
            .createModule  = []() -> engine::ModuleInterface *
            { return new engine::direct_lighting::DirectLightingModule(); },
            .providedCapabilities    = provided,
            .providedCapabilityCount = 1,
            .requiredCapabilities    = nullptr,
            .requiredCapabilityCount = 0,
            .optionalCapabilities    = nullptr,
            .optionalCapabilityCount = 0,
            .declaredPermissions     = nullptr,
            .declaredPermissionCount = 0};
    return &entry;
}
