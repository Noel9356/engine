// Implementation of the [audio] configuration parsing; see the header for
// the struct and the reader contract. Integer keys go through the shared
// engine::util configuration readers, so the warning format and range
// handling match every other engine module.

#include "audio_configuration.hpp"
#include "audio_backend.hpp"

#include <engine/util/hardware_info.hpp>
#include <engine/util/module_configuration.hpp>

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <system_error>

namespace engine
{
namespace audio
{
namespace backend
{

std::uint32_t maximumSupportedListenerCount() noexcept
{
#if defined(ENGINE_AUDIO_BACKEND_MINIAUDIO)
    return MA_ENGINE_MAX_LISTENERS;
#else
    return 4u;
#endif
}

AudioModuleConfiguration readAudioModuleConfiguration(const ParticipantContext &context)
{
    using engine::util::readBoundedIntegerKey;

    std::string_view moduleLabel = "audio";
    AudioModuleConfiguration parsed;
    AudioConfiguration      &configuration = parsed.configuration;

    // auto_config = true: the module derives its tuning from the host
    // hardware and the other [audio] tuning keys have no effect. The content
    // keys (master_volume, listener_count) describe the mix, not the
    // machine, and stay effective in both modes. Hardware inputs today: the
    // logical processor count shapes the resource-manager worker pool; the
    // output/decode format keys resolve to their device-native defaults
    // (0 / "native") because the module cannot know the playback device
    // better than miniaudio does.
    const bool autoConfig = context.configurationBooleanInSection("audio", "auto_config").value_or(false);

    if (const auto value = context.configurationIntegerInSection("audio", "listener_count");
        value && *value >= 1 && static_cast<std::uint64_t>(*value) <= maximumSupportedListenerCount())
    {
        configuration.listenerCount = static_cast<std::uint32_t>(*value);
    }
    if (const auto value = context.configurationFloatingInSection("audio", "master_volume");
        value && std::isfinite(*value) && *value >= 0.0
        && *value <= static_cast<double>(std::numeric_limits<float>::max()))
    {
        configuration.masterVolume = static_cast<float>(*value);
    }
    else if (value && std::isfinite(*value) && *value < 0.0)
    {
        std::fprintf(stderr,
            "audio module: ignoring [audio] master_volume %g; expected a non-negative value\n",
            *value);
    }
    else if (value && std::isfinite(*value)
             && *value > static_cast<double>(std::numeric_limits<float>::max()))
    {
        std::fprintf(stderr,
            "audio module: ignoring [audio] master_volume %g; above the float range\n",
            *value);
    }

    // lua_allowed_path_roots confines the paths a sandboxed Lua script may
    // hand to audio.create_sound (the native capability stays unrestricted
    // for trusted C++ consumers). It is a security boundary rather than a
    // tuning key, so it is honored in both auto_config modes. Roots are
    // canonicalized once here; entries that do not name an existing
    // directory are skipped, because an unusable root can never widen
    // access - only roots that exist can contain sounds.
    for (const std::string &root : context.configurationStringArrayInSection("audio", "lua_allowed_path_roots"))
    {
        if (root.empty())
            continue;
        std::error_code filesystemError;
        const std::filesystem::path canonical = std::filesystem::weakly_canonical(root, filesystemError);
        if (!filesystemError && !canonical.empty()
            && std::filesystem::is_directory(canonical, filesystemError) && !filesystemError)
        {
            parsed.scriptSoundRoots.push_back(canonical);
        }
        else
        {
            std::fprintf(stderr,
                "audio module: ignoring lua_allowed_path_roots entry '%s' (not an existing directory)\n",
                root.c_str());
        }
    }

    if (autoConfig)
    {
        const std::uint32_t cores = util::logicalProcessorCount();
        configuration.resourceManagerThreads = cores >= 16u ? 4u : cores >= 8u ? 3u : cores >= 4u ? 2u : 1u;
        std::fprintf(stderr,
            "audio module: auto_config is on; resource_manager_job_threads=%u derived from %u logical "
            "processor(s), device-native output/decode formats; other tuning keys in [audio] are ignored\n",
            configuration.resourceManagerThreads,
            cores);
        return parsed;
    }

    // Manual path: overlay the [audio] tuning keys that validate.

    // A zero sample rate/channel count asks the selected playback device for
    // its native format. Device-less engines must set both explicitly.
    readBoundedIntegerKey(context, moduleLabel, "audio", "sample_rate", 0,
        std::numeric_limits<std::uint32_t>::max(), configuration.sampleRate);
    readBoundedIntegerKey(context, moduleLabel, "audio", "channels", 0, 254, configuration.channels);

    if (const auto value = context.configurationBooleanInSection("audio", "share_resources"); value)
    {
        configuration.sharedResources = *value;
    }
    readBoundedIntegerKey(context, moduleLabel, "audio", "resource_manager_job_threads", 0, 64,
        configuration.resourceManagerThreads);

    if (const auto value = context.configurationStringInSection("audio", "decoded_format"); value)
    {
        if (*value == "f32" || *value == "float32")
        {
            configuration.decodedFormatFloat32 = true;
        }
        else if (*value == "native")
        {
            configuration.decodedFormatFloat32 = false;
        }
    }
    readBoundedIntegerKey(context, moduleLabel, "audio", "decoded_channels", 0, 32,
        configuration.decodedChannels);
    if (const auto value = context.configurationIntegerInSection("audio", "decoded_sample_rate");
        value && *value >= 0 && (*value == 0 || (*value >= 8000 && *value <= 384000)))
    {
        configuration.decodedSampleRate = static_cast<std::uint32_t>(*value);
    }
    else if (value)
    {
        std::fprintf(stderr,
            "audio module: ignoring [audio] decoded_sample_rate %lld; expected 0 or 8000..384000\n",
            static_cast<long long>(*value));
    }

    // Capacities and hard limits: zero capacities are unbounded (hard limits)
    // or "miniaudio's default" (tuning fields); the ceilings sit well above
    // every real deployment while rejecting nonsense. Out-of-range values
    // warn and keep the default, like every other key.
    readBoundedIntegerKey(context, moduleLabel, "audio", "initial_engine_capacity", 0, 65536,
        configuration.initialEngineCapacity);
    readBoundedIntegerKey(context, moduleLabel, "audio", "initial_sound_capacity", 0, 1048576,
        configuration.initialSoundCapacity);
    readBoundedIntegerKey(context, moduleLabel, "audio", "initial_bus_capacity", 0, 65536,
        configuration.initialBusCapacity);
    readBoundedIntegerKey(context, moduleLabel, "audio", "max_engines", 0, 1048576,
        configuration.maximumEngines);
    readBoundedIntegerKey(context, moduleLabel, "audio", "max_sounds_per_engine", 0, 1048576,
        configuration.maximumSoundsPerEngine);
    readBoundedIntegerKey(context, moduleLabel, "audio", "max_buses_per_engine", 0, 65536,
        configuration.maximumBusesPerEngine);
    readBoundedIntegerKey(context, moduleLabel, "audio", "period_size_in_frames", 0,
        std::numeric_limits<std::uint32_t>::max(), configuration.periodSizeInFrames);
    readBoundedIntegerKey(context, moduleLabel, "audio", "gain_smooth_time_in_frames", 0,
        std::numeric_limits<std::uint32_t>::max(), configuration.gainSmoothTimeInFrames);
    readBoundedIntegerKey(context, moduleLabel, "audio", "default_volume_smooth_time_in_frames", 0,
        std::numeric_limits<std::uint32_t>::max(), configuration.defaultVolumeSmoothTimeInFrames);
    readBoundedIntegerKey(context, moduleLabel, "audio", "pre_mix_stack_size_in_bytes", 0,
        std::numeric_limits<std::uint32_t>::max(), configuration.preMixStackSizeInBytes);

    return parsed;
}

} // namespace backend
} // namespace audio
} // namespace engine
