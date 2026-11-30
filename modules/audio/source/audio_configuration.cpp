// Implementation of the [audio] configuration parsing; see the header for
// the struct and the reader contract.

#include "audio_configuration.hpp"
#include "audio_backend.hpp"

#include <engine/util/hardware_info.hpp>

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

namespace
{

// Reads one non-negative integer key into destination; out-of-range values
// warn and leave the destination untouched.
void readNonNegativeInteger(const ParticipantContext &context, const char *key,
    std::int64_t maximum, std::uint32_t &destination)
{
    if (const auto value = context.configurationIntegerInSection("audio", key);
        value && *value >= 0 && *value <= maximum)
    {
        destination = static_cast<std::uint32_t>(*value);
    }
    else if (value)
    {
        std::fprintf(stderr,
            "audio module: ignoring [audio] %s %lld; expected 0..%lld\n",
            key,
            (long long)*value,
            (long long)maximum);
    }
}

} // namespace

AudioModuleConfiguration readAudioModuleConfiguration(const ParticipantContext &context)
{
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
    readNonNegativeInteger(context, "sample_rate", std::numeric_limits<std::uint32_t>::max(),
        configuration.sampleRate);
    readNonNegativeInteger(context, "channels", 254, configuration.channels);

    if (const auto value = context.configurationBooleanInSection("audio", "share_resources"); value)
    {
        configuration.sharedResources = *value;
    }
    readNonNegativeInteger(context, "resource_manager_job_threads", 64, configuration.resourceManagerThreads);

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
    readNonNegativeInteger(context, "decoded_channels", 32, configuration.decodedChannels);
    if (const auto value = context.configurationIntegerInSection("audio", "decoded_sample_rate");
        value && *value >= 0 && (*value == 0 || (*value >= 8000 && *value <= 384000)))
    {
        configuration.decodedSampleRate = static_cast<std::uint32_t>(*value);
    }

    const auto readCapacity = [&context](const char *key, std::uint32_t &target, std::uint32_t maximum)
    {
        if (const auto value = context.configurationIntegerInSection("audio", key);
            value && *value >= 0 && *value <= maximum)
        {
            target = static_cast<std::uint32_t>(*value);
        }
    };
    readCapacity("initial_engine_capacity", configuration.initialEngineCapacity, 65536);
    readCapacity("initial_sound_capacity", configuration.initialSoundCapacity, 1048576);
    readCapacity("initial_bus_capacity", configuration.initialBusCapacity, 65536);
    readCapacity("max_engines", configuration.maximumEngines, 1048576);
    readCapacity("max_sounds_per_engine", configuration.maximumSoundsPerEngine, 1048576);
    readCapacity("max_buses_per_engine", configuration.maximumBusesPerEngine, 65536);
    readCapacity("period_size_in_frames", configuration.periodSizeInFrames,
        std::numeric_limits<std::uint32_t>::max());
    readCapacity("gain_smooth_time_in_frames", configuration.gainSmoothTimeInFrames,
        std::numeric_limits<std::uint32_t>::max());
    readCapacity("default_volume_smooth_time_in_frames", configuration.defaultVolumeSmoothTimeInFrames,
        std::numeric_limits<std::uint32_t>::max());
    readCapacity("pre_mix_stack_size_in_bytes", configuration.preMixStackSizeInBytes,
        std::numeric_limits<std::uint32_t>::max());

    return parsed;
}

} // namespace backend
} // namespace audio
} // namespace engine
