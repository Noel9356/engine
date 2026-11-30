// audio module implementation.
//
// Wraps miniaudio (compiled in only when ENGINE_AUDIO_BACKEND_MINIAUDIO is
// defined) behind the "audio" capability: engines, mix buses, and sounds with
// optional 3D spatialization, plus manual rendering for device-less engines.
// This file owns the module lifecycle and the capability binding; the parsed
// [audio] configuration lives in source/audio_configuration.*, the record
// types and lock helpers in source/audio_backend.hpp, and the engine registry
// in source/engine_registry.*. Every entry is bound through ENGINE_AUDIO_BIND:
// with the backend it forwards to the matching Impl method, without it the
// stub path writes AudioError::BackendUnavailable into any AudioError*
// argument and returns a value-initialized result.

#include "audio_backend.hpp"
#include <engine/audio/capabilities.hpp>
#include <engine/kernel/module_api.hpp>
#include <engine/kernel/participant_interface.hpp>
#include <engine/kernel/participant_manifest.hpp>
#include <engine/script_runtime/capabilities.hpp>
#include "audio_configuration.hpp"
#include "lua_bridge.hpp"

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <limits>
#include <string>
#include <system_error>
#include <type_traits>
#include <vector>

#if defined(ENGINE_AUDIO_BACKEND_MINIAUDIO)
#include "engine_registry.hpp"

#include <memory>
#endif

namespace engine
{
namespace audio
{
namespace
{

// Writes an error code through an optional out-parameter.
void setError(AudioError *outError, AudioError error)
{
    if (outError != nullptr)
    {
        *outError = error;
    }
}

// Compile-time backend switch the dispatch macro reads.
constexpr bool miniaudioBackendEnabled =
#if defined(ENGINE_AUDIO_BACKEND_MINIAUDIO)
    true;
#else
    false;
#endif

// Deduces the return type of one AudioCapability field so the no-backend stub
// path can match each entry's real signature without restating it.
template <typename Field>
struct AudioCapabilityReturn;
template <typename Return, typename... Arguments>
struct AudioCapabilityReturn<Return (*)(Arguments...)>
{
    using Type = Return;
};

// Value a capability entry returns without the backend. Void entries return
// nothing; other signatures return a value-initialized result (an invalid
// handle, false).
template <typename Return>
Return backendUnavailableResult()
{
    if constexpr (!std::is_void_v<Return>)
    {
        return Return{};
    }
}

// Writes BackendUnavailable through every AudioError* argument; the fold
// ignores all other argument types, so the stub path needs no per-signature
// knowledge.
inline void writeUnavailableError(AudioError *error)
{
    setError(error, AudioError::BackendUnavailable);
}
template <typename Value>
void writeUnavailableError(Value &)
{}

// Backend helpers and state types; the configuration struct exists in every
// build, the miniaudio-dependent record and lock types only with the backend.
using namespace backend;

// Module singleton backing the "audio" capability. Owns the resolved
// configuration, the engine registry, and the optional script bridge; the
// per-engine state and its locking stay on the records and the registry.
class AudioModule final : public ModuleInterface
{
public:
    AudioModule()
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
        // Reads the complete [audio] section: the tuning struct (auto_config
        // derives it from the host hardware) plus the canonicalized
        // script-sound roots; see audio_configuration.cpp for the key rules.
        const backend::AudioModuleConfiguration parsed = backend::readAudioModuleConfiguration(context);
        configuration_    = parsed.configuration;
        scriptSoundRoots_ = std::move(parsed.scriptSoundRoots);

#if defined(ENGINE_AUDIO_BACKEND_MINIAUDIO)
        registry_.open(configuration_.initialEngineCapacity);
#endif

        scriptRuntime_ = context.tryAcquireCapability<script_runtime::ScriptRuntimeCapability>();
        if (script_runtime::canRegisterRuntimeInitializer(scriptRuntime_))
        {
            luaBridgeContext_.scriptRuntime   = scriptRuntime_;
            luaBridgeContext_.audio           = &capability_;
            luaBridgeContext_.scriptSoundRoots = &scriptSoundRoots_;
            runtimeInitializer_ = script_runtime::tryRegisterRuntimeInitializer(
                scriptRuntime_, initializeAudioLuaRuntime, &luaBridgeContext_);
            // Secure by default: with no usable roots the bridge refuses every
            // script sound load, so say so once at startup instead of letting
            // scripts discover it through opaque InvalidDescription results.
            if (runtimeInitializer_ != script_runtime::invalidScriptRuntimeInitializer && scriptSoundRoots_.empty())
            {
                std::fprintf(stderr,
                    "audio module: lua_allowed_path_roots is empty; audio.create_sound is disabled for scripts "
                    "(list the directories scripts may load sounds from under [audio] lua_allowed_path_roots)\n");
            }
        }
    }

    void start() override
    {}

    void stop() override
    {
        script_runtime::unregisterRuntimeInitializer(scriptRuntime_, runtimeInitializer_);
        // Invalidate the bridge context under its mutex before closing the
        // registry: a script call that is already inside a bridge entry holds
        // the mutex and finishes against a live capability, while calls that
        // arrive after this point fail cleanly instead of touching a module
        // that is shutting down.
        {
            std::lock_guard bridgeLock(luaBridgeContext_.apiMutex);
            luaBridgeContext_.audio = nullptr;
            luaBridgeContext_.scriptRuntime = nullptr;
        }
#if defined(ENGINE_AUDIO_BACKEND_MINIAUDIO)
        const auto lifecycleLock = registry_.lifecycleLock();
        registry_.closeAll();
#endif
    }

    void *capabilityPointerFor(const std::string &capabilityName) override
    {
        return capabilityName == AudioCapability::capabilityName ? &capability_ : nullptr;
    }

private:
    static ParticipantManifest makeManifest()
    {
        return ParticipantManifest{
            .name                 = "audio",
            .kind                 = ParticipantKind::EngineModule,
            .version              = "0.1.0",
            .providedCapabilities = {"audio"},
            .optionalCapabilities = {"script_runtime"}};
    }

    // Binds each capability field to a lambda that forwards to the matching
    // Impl member. The stub path (no backend) writes
    // AudioError::BackendUnavailable through every AudioError* argument and
    // returns a value-initialized result deduced from the capability field
    // itself, so no per-entry stub methods are needed.
    void assignCapabilityPointers()
    {
        capability_.self = this;
#define ENGINE_AUDIO_BIND(field, method)                                                                               \
    capability_.field                                                                                                  \
        = [](void *self, auto... args) -> decltype(auto)                                                               \
    {                                                                                                                  \
        auto *module = static_cast<AudioModule *>(self);                                                               \
        if constexpr (miniaudioBackendEnabled)                                                                         \
        {                                                                                                              \
            return module->method(args...);                                                                            \
        }                                                                                                              \
        else                                                                                                           \
        {                                                                                                              \
            (void)module;                                                                                              \
            (writeUnavailableError(args), ...);                                                                        \
            return backendUnavailableResult<                                                                          \
                typename AudioCapabilityReturn<decltype(AudioCapability{}.field)>::Type>();                           \
        }                                                                                                              \
    }
        ENGINE_AUDIO_BIND(createEngine, createEngineImpl);
        ENGINE_AUDIO_BIND(destroyEngine, destroyEngineImpl);
        ENGINE_AUDIO_BIND(engineInfo, engineInfoImpl);
        ENGINE_AUDIO_BIND(engineStatistics, engineStatisticsImpl);
        ENGINE_AUDIO_BIND(startEngine, startEngineImpl);
        ENGINE_AUDIO_BIND(stopEngine, stopEngineImpl);
        ENGINE_AUDIO_BIND(isEngineStarted, isEngineStartedImpl);
        ENGINE_AUDIO_BIND(setMasterVolume, setMasterVolumeImpl);
        ENGINE_AUDIO_BIND(getMasterVolume, getMasterVolumeImpl);
        ENGINE_AUDIO_BIND(createBus, createBusImpl);
        ENGINE_AUDIO_BIND(destroyBus, destroyBusImpl);
        ENGINE_AUDIO_BIND(setBusVolume, setBusVolumeImpl);
        ENGINE_AUDIO_BIND(setBusMuted, setBusMutedImpl);
        ENGINE_AUDIO_BIND(busInfo, busInfoImpl);
        ENGINE_AUDIO_BIND(createSound, createSoundImpl);
        ENGINE_AUDIO_BIND(destroySound, destroySoundImpl);
        ENGINE_AUDIO_BIND(play, playImpl);
        ENGINE_AUDIO_BIND(pause, pauseImpl);
        ENGINE_AUDIO_BIND(stop, stopImpl);
        ENGINE_AUDIO_BIND(seekSeconds, seekSecondsImpl);
        ENGINE_AUDIO_BIND(isPlaying, isPlayingImpl);
        ENGINE_AUDIO_BIND(atEnd, atEndImpl);
        ENGINE_AUDIO_BIND(soundTimes, soundTimesImpl);
        ENGINE_AUDIO_BIND(soundInfo, soundInfoImpl);
        ENGINE_AUDIO_BIND(setSoundVolume, setSoundVolumeImpl);
        ENGINE_AUDIO_BIND(setSoundPitch, setSoundPitchImpl);
        ENGINE_AUDIO_BIND(setSoundPan, setSoundPanImpl);
        ENGINE_AUDIO_BIND(setSoundLooping, setSoundLoopingImpl);
        ENGINE_AUDIO_BIND(setSoundPosition, setSoundPositionImpl);
        ENGINE_AUDIO_BIND(setSoundVelocity, setSoundVelocityImpl);
        ENGINE_AUDIO_BIND(setListener, setListenerImpl);
        ENGINE_AUDIO_BIND(readFrames, readFramesImpl);
        ENGINE_AUDIO_BIND(fadeSoundGain, fadeSoundGainImpl);
        ENGINE_AUDIO_BIND(schedulePlay, schedulePlayImpl);
        ENGINE_AUDIO_BIND(scheduleStop, scheduleStopImpl);
        ENGINE_AUDIO_BIND(setSoundDirection, setSoundDirectionImpl);
        ENGINE_AUDIO_BIND(setSoundCone, setSoundConeImpl);
        ENGINE_AUDIO_BIND(setSoundDopplerFactor, setSoundDopplerFactorImpl);
        ENGINE_AUDIO_BIND(setSoundListener, setSoundListenerImpl);
        ENGINE_AUDIO_BIND(setSoundSpatializationEnabled, setSoundSpatializationEnabledImpl);
        ENGINE_AUDIO_BIND(setSoundGainRange, setSoundGainRangeImpl);
        ENGINE_AUDIO_BIND(setSoundAttenuation, setSoundAttenuationImpl);
#undef ENGINE_AUDIO_BIND
    }

    // --- Capability entry bodies --------------------------------------------
    // Declared unconditionally so the dispatch lambdas compile without the
    // backend; the definitions live after the class and exist only with the
    // backend, and the stub path never odr-uses them.

    AudioEngineHandle createEngineImpl(const AudioEngineDescription *description, AudioError *error);
    void destroyEngineImpl(AudioEngineHandle handle);
    bool engineInfoImpl(AudioEngineHandle handle, AudioEngineInfo *outInfo);
    bool engineStatisticsImpl(AudioEngineHandle handle, AudioEngineStatistics *outStatistics);
    bool startEngineImpl(AudioEngineHandle handle, AudioError *error);
    bool stopEngineImpl(AudioEngineHandle handle, AudioError *error);
    bool isEngineStartedImpl(AudioEngineHandle handle);
    bool setMasterVolumeImpl(AudioEngineHandle handle, float volume);
    bool getMasterVolumeImpl(AudioEngineHandle handle, float *outVolume);
    AudioBusHandle createBusImpl(
        AudioEngineHandle engineHandle, const AudioBusDescription *description, AudioError *error);
    bool destroyBusImpl(AudioEngineHandle engineHandle, AudioBusHandle busHandle, AudioError *error);
    bool setBusVolumeImpl(AudioEngineHandle engineHandle, AudioBusHandle busHandle, float volume);
    bool setBusMutedImpl(AudioEngineHandle engineHandle, AudioBusHandle busHandle, bool muted);
    bool busInfoImpl(AudioEngineHandle engineHandle, AudioBusHandle busHandle, AudioBusInfo *outInfo);
    AudioSoundHandle createSoundImpl(
        AudioEngineHandle engineHandle, const AudioSoundDescription *description, AudioError *error);
    void destroySoundImpl(AudioEngineHandle engineHandle, AudioSoundHandle soundHandle);
    bool playImpl(AudioEngineHandle engineHandle, AudioSoundHandle soundHandle, AudioError *error);
    bool pauseImpl(AudioEngineHandle engineHandle, AudioSoundHandle soundHandle, AudioError *error);
    bool stopImpl(AudioEngineHandle engineHandle, AudioSoundHandle soundHandle, AudioError *error);
    bool seekSecondsImpl(AudioEngineHandle engineHandle, AudioSoundHandle soundHandle, double seconds);
    bool isPlayingImpl(AudioEngineHandle engineHandle, AudioSoundHandle soundHandle);
    bool atEndImpl(AudioEngineHandle engineHandle, AudioSoundHandle soundHandle);
    bool soundTimesImpl(AudioEngineHandle engineHandle, AudioSoundHandle soundHandle, double *outCursorSeconds,
        double *outLengthSeconds);
    bool soundInfoImpl(AudioEngineHandle engineHandle, AudioSoundHandle soundHandle, AudioSoundInfo *outInfo);
    bool setSoundVolumeImpl(AudioEngineHandle engineHandle, AudioSoundHandle soundHandle, float volume);
    bool setSoundPitchImpl(AudioEngineHandle engineHandle, AudioSoundHandle soundHandle, float pitch);
    bool setSoundPanImpl(AudioEngineHandle engineHandle, AudioSoundHandle soundHandle, float pan);
    bool setSoundLoopingImpl(AudioEngineHandle engineHandle, AudioSoundHandle soundHandle, bool looping);
    bool setSoundPositionImpl(AudioEngineHandle engineHandle, AudioSoundHandle soundHandle, const float position[3]);
    bool setSoundVelocityImpl(AudioEngineHandle engineHandle, AudioSoundHandle soundHandle, const float velocity[3]);
    bool setListenerImpl(
        AudioEngineHandle engineHandle, std::uint32_t listenerIndex, const AudioListenerDescription *description);
    bool readFramesImpl(AudioEngineHandle engineHandle, float *output, std::uint64_t frameCount,
        std::uint64_t *outFramesRead, AudioError *error);
    bool fadeSoundGainImpl(AudioEngineHandle engineHandle, AudioSoundHandle soundHandle, float targetGain,
        double durationSeconds, AudioError *error);
    bool schedulePlayImpl(AudioEngineHandle engineHandle, AudioSoundHandle soundHandle,
        double delaySeconds, AudioError *error);
    bool scheduleStopImpl(AudioEngineHandle engineHandle, AudioSoundHandle soundHandle,
        double delaySeconds, double fadeSeconds, AudioError *error);
    bool setSoundDirectionImpl(AudioEngineHandle engineHandle, AudioSoundHandle soundHandle,
        const float directionInput[3], AudioError *error);
    bool setSoundConeImpl(AudioEngineHandle engineHandle, AudioSoundHandle soundHandle,
        float innerAngleRadians, float outerAngleRadians, float outerGain, AudioError *error);
    bool setSoundDopplerFactorImpl(AudioEngineHandle engineHandle, AudioSoundHandle soundHandle,
        float factor, AudioError *error);
    bool setSoundListenerImpl(AudioEngineHandle engineHandle, AudioSoundHandle soundHandle,
        std::uint32_t listenerIndex, AudioError *error);
    bool setSoundSpatializationEnabledImpl(AudioEngineHandle engineHandle, AudioSoundHandle soundHandle,
        bool enabled, AudioError *error);
    bool setSoundGainRangeImpl(AudioEngineHandle engineHandle, AudioSoundHandle soundHandle,
        float minimumGain, float maximumGain, AudioError *error);
    bool setSoundAttenuationImpl(AudioEngineHandle engineHandle, AudioSoundHandle soundHandle,
        float minimumDistance, float maximumDistance, float rolloff, AudioAttenuationModel model,
        AudioError *error);

#if defined(ENGINE_AUDIO_BACKEND_MINIAUDIO)

    // --- Locked-record runners ---------------------------------------------
    // The registry resolves and locks an engine (plus an optional sound or
    // bus) and the runner applies the body to the records. The error-taking
    // variants report InvalidHandle for unknown or closed handles so the
    // error-reporting entries keep their documented contract; the plain
    // variants fail silently like the plain query/setter entries always have.
    // The runners are member templates (declared and defined in-class); the
    // non-template runners declared below are defined after the class.

    template <typename Body>
    bool withEngine(AudioEngineHandle handle, Body &&body)
    {
        const LockedEngine engineLock = registry_.lock(handle);
        EngineRecord *record = engineLock.get();
        return record != nullptr && body(*record);
    }

    template <typename Body>
    bool withEngine(AudioEngineHandle handle, AudioError *error, Body &&body)
    {
        const LockedEngine engineLock = registry_.lock(handle);
        EngineRecord *record = engineLock.get();
        if (record == nullptr)
        {
            setError(error, AudioError::InvalidHandle);
            return false;
        }
        return body(*record);
    }

    template <typename Body>
    bool withSound(AudioEngineHandle engineHandle, AudioSoundHandle soundHandle, Body &&body)
    {
        const LockedSound locked = registry_.lockSound(engineHandle, soundHandle);
        return locked.sound != nullptr && body(*locked.engine.get(), *locked.sound);
    }

    template <typename Body>
    bool withSound(AudioEngineHandle engineHandle, AudioSoundHandle soundHandle, AudioError *error, Body &&body)
    {
        const LockedSound locked = registry_.lockSound(engineHandle, soundHandle);
        if (locked.sound == nullptr)
        {
            setError(error, AudioError::InvalidHandle);
            return false;
        }
        return body(*locked.engine.get(), *locked.sound);
    }

    template <typename Body>
    bool withBus(AudioEngineHandle engineHandle, AudioBusHandle busHandle, Body &&body)
    {
        const LockedBus locked = registry_.lockBus(engineHandle, busHandle);
        return locked.bus != nullptr && body(*locked.engine.get(), *locked.bus);
    }

    // Shared runners over the locked-record helpers; used only by the entry
    // bodies defined after the class.
    bool engineTransport(AudioEngineHandle handle, bool start, AudioError *error);
    bool soundAction(AudioEngineHandle engineHandle, AudioSoundHandle soundHandle, AudioError *error,
        ma_result (*action)(ma_sound *));
    void resetFiredScheduledStop(SoundRecord &sound, const EngineRecord &engine);
#endif // ENGINE_AUDIO_BACKEND_MINIAUDIO

    ParticipantManifest manifest_;
    AudioCapability capability_{};
    script_runtime::ScriptRuntimeCapability *scriptRuntime_ = nullptr;
    script_runtime::ScriptRuntimeInitializerHandle runtimeInitializer_ = script_runtime::invalidScriptRuntimeInitializer;
    AudioLuaBridgeContext luaBridgeContext_{};

    // Module-level defaults captured once in construct().
    backend::AudioConfiguration configuration_{};

    // Canonicalized [audio] lua_allowed_path_roots, filled once in
    // construct() and read-only afterwards; borrowed by the Lua bridge
    // context to confine script-supplied sound paths (see lua_bridge.cpp).
    std::vector<std::filesystem::path> scriptSoundRoots_;

#if defined(ENGINE_AUDIO_BACKEND_MINIAUDIO)
    // Handle-to-record index plus the lifecycle and shared-resource locks.
    backend::EngineRegistry registry_;

    // Sound and bus handles are allocated from module-wide counters; see
    // allocateHandle for the exhaustion rules.
    std::atomic<std::uint64_t> nextSound_{1};
    std::atomic<std::uint64_t> nextBus_{1};
#endif
};

#if defined(ENGINE_AUDIO_BACKEND_MINIAUDIO)


    // Shared runner for the device transport: resolve the engine, apply one
    // ma_engine call, and track the resulting started state. Device-less
    // engines have no transport; backend failures map to CreationFailed.
bool AudioModule::engineTransport(AudioEngineHandle handle, bool start, AudioError *error)
    {
        return withEngine(handle, error,
            [start, error](EngineRecord &record)
            {
                const ma_result result = start ? ma_engine_start(&record.engine) : ma_engine_stop(&record.engine);
                if (result != MA_SUCCESS)
                {
                    setError(error, AudioError::CreationFailed);
                    return false;
                }
                record.started = start;
                return true;
            });
    }

    // Shared runner for play/pause-style actions: resolve both handles, then
    // apply a single ma_sound call. Backend failures map to Unsupported.
bool AudioModule::soundAction(AudioEngineHandle engineHandle, AudioSoundHandle soundHandle, AudioError *error,
        ma_result (*action)(ma_sound *))
    {
        return withSound(engineHandle, soundHandle, error,
            [action, error](EngineRecord &, SoundRecord &sound)
            {
                if (action(&sound.sound) != MA_SUCCESS)
                {
                    setError(error, AudioError::Unsupported);
                    return false;
                }
                return true;
            });
    }

    // --- Engine lifecycle ---------------------------------------------------

    // Creates an engine. Description fields left unset (0, or a negative
    // master volume) fall back to the [audio] configuration; noDevice engines
    // require an explicit sample rate and channel count. Fails with
    // InvalidDescription for bad input, CreationFailed when miniaudio cannot
    // initialize the engine or the 32-bit handle space is exhausted.
AudioEngineHandle AudioModule::createEngineImpl(const AudioEngineDescription *description, AudioError *error)
    {
        setError(error, AudioError::None);
        const AudioEngineDescription  defaults{};
        const AudioEngineDescription &resolved = description != nullptr ? *description : defaults;
        const std::uint32_t sampleRate = resolved.sampleRate != 0 ? resolved.sampleRate : configuration_.sampleRate;
        const std::uint32_t channels = resolved.channels != 0 ? resolved.channels : configuration_.channels;
        const std::uint32_t listenerCount
            = resolved.listenerCount != 0 ? resolved.listenerCount : configuration_.listenerCount;
        const std::uint32_t periodSizeInFrames = resolved.periodSizeInFrames != 0
            ? resolved.periodSizeInFrames : configuration_.periodSizeInFrames;
        const std::uint32_t gainSmoothTimeInFrames = resolved.gainSmoothTimeInFrames != 0
            ? resolved.gainSmoothTimeInFrames : configuration_.gainSmoothTimeInFrames;
        const std::uint32_t defaultVolumeSmoothTimeInFrames = resolved.defaultVolumeSmoothTimeInFrames != 0
            ? resolved.defaultVolumeSmoothTimeInFrames : configuration_.defaultVolumeSmoothTimeInFrames;
        const std::uint32_t preMixStackSizeInBytes = resolved.preMixStackSizeInBytes != 0
            ? resolved.preMixStackSizeInBytes : configuration_.preMixStackSizeInBytes;
        if (!std::isfinite(resolved.masterVolume))
        {
            setError(error, AudioError::InvalidDescription);
            return invalidAudioEngine;
        }
        const float masterVolume = resolved.masterVolume >= 0.0f ? resolved.masterVolume : configuration_.masterVolume;
        // An explicit channel count shares the configured 254-channel bound;
        // zero keeps meaning "the selected device's native layout".
        if (!finiteNonNegative(masterVolume) || listenerCount == 0 || listenerCount > MA_ENGINE_MAX_LISTENERS
            || (channels != 0 && channels > 254)
            || (resolved.noDevice && (sampleRate == 0 || channels == 0)))
        {
            setError(error, AudioError::InvalidDescription);
            return invalidAudioEngine;
        }

        const auto lifecycleLock = registry_.lifecycleLock();
        if (!registry_.canCreate(configuration_.maximumEngines))
        {
            setError(error, AudioError::CapacityExceeded);
            return invalidAudioEngine;
        }

        std::shared_ptr<EngineRecord> record;
        try
        {
            record = std::make_shared<EngineRecord>();
            record->sounds.reserve(configuration_.initialSoundCapacity);
            record->buses.reserve(configuration_.initialBusCapacity);
            record->busCreationOrder.reserve(configuration_.initialBusCapacity);
        }
        catch (...)
        {
            setError(error, AudioError::CreationFailed);
            return invalidAudioEngine;
        }

        ma_resource_manager *resourceManager = nullptr;
        if (configuration_.sharedResources)
        {
            resourceManager = registry_.sharedResourceManager(configuration_);
            if (resourceManager == nullptr)
            {
                setError(error, AudioError::CreationFailed);
                return invalidAudioEngine;
            }
        }
        else
        {
            const ma_resource_manager_config resourceConfig = makeResourceManagerConfig(
                configuration_.resourceManagerThreads, configuration_.decodedFormatFloat32,
                configuration_.decodedChannels, configuration_.decodedSampleRate);
            if (ma_resource_manager_init(&resourceConfig, &record->ownedResourceManager) != MA_SUCCESS)
            {
                setError(error, AudioError::CreationFailed);
                return invalidAudioEngine;
            }
            record->ownsResourceManager = true;
            resourceManager = &record->ownedResourceManager;
        }
        record->resourceManager = resourceManager;

        ma_engine_config config = ma_engine_config_init();
        config.sampleRate = sampleRate;
        config.channels = channels;
        config.listenerCount = listenerCount;
        config.noDevice = resolved.noDevice ? MA_TRUE : MA_FALSE;
        config.noAutoStart = resolved.noAutoStart ? MA_TRUE : MA_FALSE;
        config.pResourceManager = resourceManager;
        config.periodSizeInFrames = periodSizeInFrames;
        config.gainSmoothTimeInFrames = gainSmoothTimeInFrames;
        config.defaultVolumeSmoothTimeInPCMFrames = defaultVolumeSmoothTimeInFrames;
        config.preMixStackSizeInBytes = preMixStackSizeInBytes;

        const ma_result result = ma_engine_init(&config, &record->engine);
        if (result != MA_SUCCESS)
        {
            record->close();
            setError(error, AudioError::CreationFailed);
            std::fprintf(stderr, "audio module: ma_engine_init failed (%d)\n", static_cast<int>(result));
            return invalidAudioEngine;
        }
        record->initialized = true;
        record->noDevice = resolved.noDevice;
        // A device engine starts itself unless noAutoStart was requested;
        // device-less engines have no transport at all.
        record->started = !resolved.noDevice && !resolved.noAutoStart;
        ma_engine_set_volume(&record->engine, masterVolume);

        const AudioEngineHandle handle = registry_.allocateEngineHandle();
        if (handle == invalidAudioEngine)
        {
            record->close();
            setError(error, AudioError::CreationFailed);
            return invalidAudioEngine;
        }
        const AudioError insertError = registry_.insert(handle, record, configuration_.maximumEngines);
        if (insertError != AudioError::None)
        {
            record->close();
            setError(error, insertError);
            return invalidAudioEngine;
        }
        return handle;
    }

void AudioModule::destroyEngineImpl(AudioEngineHandle handle)
    {
        const auto lifecycleLock = registry_.lifecycleLock();
        std::shared_ptr<EngineRecord> record;
        if (!registry_.remove(handle, record))
        {
            return;
        }
        std::lock_guard engineLock(record->mutex);
        record->close();
    }

    // Reports the engine's actual format (queried from miniaudio), not the
    // creation request.
bool AudioModule::engineInfoImpl(AudioEngineHandle handle, AudioEngineInfo *outInfo)
    {
        if (outInfo == nullptr)
        {
            return false;
        }
        return withEngine(handle,
            [outInfo](const EngineRecord &record)
            {
                outInfo->backendName = "miniaudio";
                outInfo->sampleRate  = ma_engine_get_sample_rate(&record.engine);
                outInfo->channels    = ma_engine_get_channels(&record.engine);
                outInfo->hasDevice   = !record.noDevice;
                return true;
            });
    }

    // Live object counts for budget monitoring and leak triage.
bool AudioModule::engineStatisticsImpl(AudioEngineHandle handle, AudioEngineStatistics *outStatistics)
    {
        if (outStatistics == nullptr)
        {
            return false;
        }
        return withEngine(handle,
            [outStatistics](const EngineRecord &record)
            {
                outStatistics->soundCount = static_cast<std::uint32_t>(record.sounds.size());
                outStatistics->busCount   = static_cast<std::uint32_t>(record.buses.size());
                return true;
            });
    }

    // Starts device output; unsupported for noDevice engines.
bool AudioModule::startEngineImpl(AudioEngineHandle handle, AudioError *error)
    {
        return engineTransport(handle, true, error);
    }

    // Mirrors startEngineImpl; unsupported for noDevice engines.
bool AudioModule::stopEngineImpl(AudioEngineHandle handle, AudioError *error)
    {
        return engineTransport(handle, false, error);
    }

    // True while the engine's device transport runs. Device-less engines
    // have no transport and always report false.
bool AudioModule::isEngineStartedImpl(AudioEngineHandle handle)
    {
        return withEngine(handle, [](const EngineRecord &record) { return record.started; });
    }

    // Master gain applied on top of bus/sound gains; must be finite and >= 0.
bool AudioModule::setMasterVolumeImpl(AudioEngineHandle handle, float volume)
    {
        if (!finiteNonNegative(volume))
        {
            return false;
        }
        return withEngine(handle,
            [volume](EngineRecord &record)
            {
                ma_engine_set_volume(&record.engine, volume);
                return true;
            });
    }

    // Reads the engine's current master gain.
bool AudioModule::getMasterVolumeImpl(AudioEngineHandle handle, float *outVolume)
    {
        if (outVolume == nullptr)
        {
            return false;
        }
        return withEngine(handle,
            [outVolume](EngineRecord &record)
            {
                *outVolume = ma_engine_get_volume(&record.engine);
                return true;
            });
    }

    // --- Buses ---------------------------------------------------------------

    // Adds a mix group under parent (invalidAudioBus = engine master output).
AudioBusHandle AudioModule::createBusImpl(
        AudioEngineHandle engineHandle, const AudioBusDescription *description, AudioError *error)
    {
        setError(error, AudioError::None);
        if (description == nullptr || !finiteNonNegative(description->volume))
        {
            setError(error, AudioError::InvalidDescription);
            return invalidAudioBus;
        }
        const LockedEngine engineLock = registry_.lock(engineHandle);
        EngineRecord *engine = engineLock.get();
        if (engine == nullptr)
        {
            setError(error, AudioError::InvalidHandle);
            return invalidAudioBus;
        }
        if (configuration_.maximumBusesPerEngine != 0
            && engine->buses.size() >= configuration_.maximumBusesPerEngine)
        {
            setError(error, AudioError::CapacityExceeded);
            return invalidAudioBus;
        }

        ma_sound_group *parentGroup = nullptr;
        BusRecord *parentRecord = nullptr;
        if (description->parent != invalidAudioBus)
        {
            const auto parent = engine->buses.find(description->parent);
            if (parent == engine->buses.end())
            {
                setError(error, AudioError::InvalidHandle);
                return invalidAudioBus;
            }
            parentRecord = &parent->second;
            parentGroup = &parentRecord->group;
        }

        const AudioBusHandle handle = allocateHandle(nextBus_);
        if (handle == invalidAudioBus)
        {
            setError(error, AudioError::CreationFailed);
            return invalidAudioBus;
        }

        try
        {
            auto [iterator, inserted] = engine->buses.try_emplace(handle);
            if (!inserted)
            {
                setError(error, AudioError::CreationFailed);
                return invalidAudioBus;
            }
            BusRecord &bus = iterator->second;
            const ma_result result = ma_sound_group_init(&engine->engine, 0, parentGroup, &bus.group);
            if (result != MA_SUCCESS)
            {
                engine->buses.erase(iterator);
                setError(error, AudioError::CreationFailed);
                return invalidAudioBus;
            }
            bus.initialized = true;
            bus.parent = description->parent;
            bus.volume = description->volume;
            bus.muted = description->muted;
            ma_sound_group_set_volume(&bus.group, bus.muted ? 0.0f : bus.volume);
            engine->busCreationOrder.push_back(handle);
            if (parentRecord != nullptr)
            {
                ++parentRecord->childBusCount;
            }
        }
        catch (...)
        {
            engine->buses.erase(handle);
            setError(error, AudioError::CreationFailed);
            return invalidAudioBus;
        }
        return handle;
    }

    // Refuses to delete a bus that still has child buses or attached sounds
    // (Busy); callers must reparent or delete those first.
bool AudioModule::destroyBusImpl(AudioEngineHandle engineHandle, AudioBusHandle busHandle, AudioError *error)
    {
        setError(error, AudioError::None);
        const LockedEngine engineLock = registry_.lock(engineHandle);
        EngineRecord *engine = engineLock.get();
        if (engine == nullptr)
        {
            setError(error, AudioError::InvalidHandle);
            return false;
        }
        const auto bus = engine->buses.find(busHandle);
        if (bus == engine->buses.end())
        {
            setError(error, AudioError::InvalidHandle);
            return false;
        }
        if (bus->second.childBusCount != 0 || bus->second.attachedSounds != 0)
        {
            setError(error, AudioError::Busy);
            return false;
        }
        const AudioBusHandle parentHandle = bus->second.parent;
        engine->buses.erase(bus);
        if (parentHandle != invalidAudioBus)
        {
            const auto parent = engine->buses.find(parentHandle);
            if (parent != engine->buses.end() && parent->second.childBusCount > 0)
            {
                --parent->second.childBusCount;
            }
        }
        if (engine->busCreationOrder.size() > engine->buses.size() * 2 + 64)
        {
            auto &order = engine->busCreationOrder;
            order.erase(std::remove_if(order.begin(), order.end(), [engine](AudioBusHandle value)
                { return engine->buses.find(value) == engine->buses.end(); }), order.end());
        }
        return true;
    }

bool AudioModule::setBusVolumeImpl(AudioEngineHandle engineHandle, AudioBusHandle busHandle, float volume)
    {
        if (!finiteNonNegative(volume))
        {
            return false;
        }
        return withBus(engineHandle, busHandle,
            [volume](EngineRecord &, BusRecord &bus)
            {
                bus.volume = volume;
                ma_sound_group_set_volume(&bus.group, bus.muted ? 0.0f : volume);
                return true;
            });
    }

bool AudioModule::setBusMutedImpl(AudioEngineHandle engineHandle, AudioBusHandle busHandle, bool muted)
    {
        return withBus(engineHandle, busHandle,
            [muted](EngineRecord &, BusRecord &bus)
            {
                bus.muted = muted;
                ma_sound_group_set_volume(&bus.group, muted ? 0.0f : bus.volume);
                return true;
            });
    }

    // Reports the bus's own volume setting (kept while muted), its muted
    // state, and its parent.
bool AudioModule::busInfoImpl(AudioEngineHandle engineHandle, AudioBusHandle busHandle, AudioBusInfo *outInfo)
    {
        if (outInfo == nullptr)
        {
            return false;
        }
        return withBus(engineHandle, busHandle,
            [outInfo](EngineRecord &, const BusRecord &bus)
            {
                outInfo->parent = bus.parent;
                outInfo->volume = bus.volume;
                outInfo->muted  = bus.muted;
                return true;
            });
    }

    // --- Sounds ---------------------------------------------------------------

    // Loads a sound from filePath after validating the whole description
    // (streaming/decode are mutually exclusive; pan is in [-1, 1]; distances
    // positive with max >= min). ResourceFailed covers missing or undecodable
    // files; the sound is attached to the requested bus, if any.
AudioSoundHandle AudioModule::createSoundImpl(
        AudioEngineHandle engineHandle, const AudioSoundDescription *description, AudioError *error)
    {
        setError(error, AudioError::None);
        if (description == nullptr || description->filePath == nullptr || description->filePath[0] == '\0'
            || !finiteNonNegative(description->volume) || !finitePositive(description->pitch)
            || !std::isfinite(description->pan) || description->pan < -1.0f || description->pan > 1.0f
            || !finiteVector(description->position) || !finiteVector(description->velocity)
            || !finitePositive(description->minDistance) || !finitePositive(description->maxDistance)
            || description->maxDistance < description->minDistance || !finiteNonNegative(description->rolloff)
            || !finiteNonNegative(description->minimumGain) || !finiteNonNegative(description->maximumGain)
            || description->maximumGain < description->minimumGain || !finiteNonNegative(description->dopplerFactor)
            || (description->spatialized && !finiteNonZeroVector(description->direction))
            || (description->directionalCone && !validSoundCone(description->coneInnerAngleRadians,
                description->coneOuterAngleRadians, description->coneOuterGain))
            || (!description->spatialized
                && (description->directionalCone || description->listenerIndex != invalidAudioListener))
            || (description->streaming && description->decode)
            || static_cast<std::uint32_t>(description->attenuation)
                   > static_cast<std::uint32_t>(AudioAttenuationModel::Exponential))
        {
            setError(error, AudioError::InvalidDescription);
            return invalidAudioSound;
        }
        const LockedEngine engineLock = registry_.lock(engineHandle);
        EngineRecord *engine = engineLock.get();
        if (engine == nullptr)
        {
            setError(error, AudioError::InvalidHandle);
            return invalidAudioSound;
        }
        if (description->listenerIndex != invalidAudioListener
            && description->listenerIndex >= ma_engine_get_listener_count(&engine->engine))
        {
            setError(error, AudioError::InvalidDescription);
            return invalidAudioSound;
        }
        if (configuration_.maximumSoundsPerEngine != 0
            && engine->sounds.size() >= configuration_.maximumSoundsPerEngine)
        {
            setError(error, AudioError::CapacityExceeded);
            return invalidAudioSound;
        }

        ma_sound_group *group = nullptr;
        auto bus = engine->buses.end();
        if (description->bus != invalidAudioBus)
        {
            bus = engine->buses.find(description->bus);
            if (bus == engine->buses.end())
            {
                setError(error, AudioError::InvalidHandle);
                return invalidAudioSound;
            }
            group = &bus->second.group;
        }

        ma_uint32 flags = 0;
        if (description->streaming)
            flags |= MA_SOUND_FLAG_STREAM;
        if (description->decode)
            flags |= MA_SOUND_FLAG_DECODE;
        if (description->asynchronous)
            flags |= MA_SOUND_FLAG_ASYNC;
        if (!description->spatialized)
            flags |= MA_SOUND_FLAG_NO_SPATIALIZATION;
        if (description->disablePitch)
            flags |= MA_SOUND_FLAG_NO_PITCH;

        const AudioSoundHandle handle = allocateHandle(nextSound_);
        if (handle == invalidAudioSound)
        {
            setError(error, AudioError::CreationFailed);
            return invalidAudioSound;
        }

        try
        {
            auto [iterator, inserted] = engine->sounds.try_emplace(handle);
            if (!inserted)
            {
                setError(error, AudioError::CreationFailed);
                return invalidAudioSound;
            }
            SoundRecord &sound = iterator->second;
            const ma_result result = ma_sound_init_from_file(
                &engine->engine, description->filePath, flags, group, nullptr, &sound.sound);
            if (result != MA_SUCCESS)
            {
                engine->sounds.erase(iterator);
                setError(error, AudioError::ResourceFailed);
                std::fprintf(stderr, "audio module: failed to load '%s' (%d)\n", description->filePath,
                    static_cast<int>(result));
                return invalidAudioSound;
            }
            sound.initialized = true;
            sound.bus = description->bus;
            ma_sound_set_volume(&sound.sound, description->volume);
            ma_sound_set_pitch(&sound.sound, description->pitch);
            ma_sound_set_pan(&sound.sound, description->pan);
            ma_sound_set_looping(&sound.sound, description->looping ? MA_TRUE : MA_FALSE);
            if (description->spatialized)
            {
                ma_sound_set_position(&sound.sound, description->position[0], description->position[1],
                    description->position[2]);
                ma_sound_set_velocity(&sound.sound, description->velocity[0], description->velocity[1],
                    description->velocity[2]);
                ma_sound_set_min_distance(&sound.sound, description->minDistance);
                ma_sound_set_max_distance(&sound.sound, description->maxDistance);
                ma_sound_set_rolloff(&sound.sound, description->rolloff);
                ma_sound_set_attenuation_model(&sound.sound, nativeAttenuation(description->attenuation));
                float direction[3] = {description->direction[0], description->direction[1], description->direction[2]};
                normalizeVector(direction);
                ma_sound_set_direction(&sound.sound, direction[0], direction[1], direction[2]);
                ma_sound_set_min_gain(&sound.sound, description->minimumGain);
                ma_sound_set_max_gain(&sound.sound, description->maximumGain);
                ma_sound_set_doppler_factor(&sound.sound, description->dopplerFactor);
                if (description->directionalCone)
                {
                    ma_sound_set_cone(&sound.sound, description->coneInnerAngleRadians,
                        description->coneOuterAngleRadians, description->coneOuterGain);
                }
                if (description->listenerIndex != invalidAudioListener)
                    ma_sound_set_pinned_listener_index(&sound.sound, description->listenerIndex);
            }
            if (bus != engine->buses.end())
            {
                ++bus->second.attachedSounds;
            }
        }
        catch (...)
        {
            engine->sounds.erase(handle);
            setError(error, AudioError::CreationFailed);
            return invalidAudioSound;
        }
        return handle;
    }

void AudioModule::destroySoundImpl(AudioEngineHandle engineHandle, AudioSoundHandle soundHandle)
    {
        const LockedSound locked = registry_.lockSound(engineHandle, soundHandle);
        EngineRecord *engine = locked.engine.get();
        if (locked.sound == nullptr)
        {
            return;
        }
        const AudioBusHandle busHandle = locked.sound->bus;
        engine->sounds.erase(soundHandle);
        if (busHandle != invalidAudioBus)
        {
            const auto bus = engine->buses.find(busHandle);
            if (bus != engine->buses.end() && bus->second.attachedSounds > 0)
            {
                --bus->second.attachedSounds;
            }
        }
    }

    // A scheduled stop that already fired leaves its stop time and the
    // completed fade inside the node: starting the node again would keep
    // it silent (miniaudio answers "stopped" while a past stop time
    // lingers, and the fader rests at the faded-out volume). Reset both
    // - miniaudio's documented restart path - before starting; a stop
    // still scheduled for the future stays armed.
void AudioModule::resetFiredScheduledStop(SoundRecord &sound, const EngineRecord &engine)
    {
        if (sound.hasScheduledStop
            && ma_engine_get_time_in_pcm_frames(&engine.engine) >= sound.scheduledStopTimeFrames)
        {
            ma_sound_reset_stop_time_and_fade(&sound.sound);
            sound.hasScheduledStop = false;
        }
    }

bool AudioModule::playImpl(AudioEngineHandle engineHandle, AudioSoundHandle soundHandle, AudioError *error)
    {
        return withSound(engineHandle, soundHandle, error,
            [this, error](const EngineRecord &engine, SoundRecord &sound)
            {
                resetFiredScheduledStop(sound, engine);
                if (ma_sound_start(&sound.sound) != MA_SUCCESS)
                {
                    setError(error, AudioError::Unsupported);
                    return false;
                }
                return true;
            });
    }

    // Pause is ma_sound_stop without rewinding; play resumes from the cursor.
bool AudioModule::pauseImpl(AudioEngineHandle engineHandle, AudioSoundHandle soundHandle, AudioError *error)
    {
        return soundAction(engineHandle, soundHandle, error, ma_sound_stop);
    }

bool AudioModule::stopImpl(AudioEngineHandle engineHandle, AudioSoundHandle soundHandle, AudioError *error)
    {
        return withSound(engineHandle, soundHandle, error,
            [error](EngineRecord &, SoundRecord &sound)
            {
                // Unlike pause, stop also rewinds to PCM frame 0.
                const ma_result stopResult = ma_sound_stop(&sound.sound);
                const ma_result seekResult = ma_sound_seek_to_pcm_frame(&sound.sound, 0);
                if (stopResult != MA_SUCCESS || seekResult != MA_SUCCESS)
                {
                    setError(error, AudioError::Unsupported);
                    return false;
                }
                return true;
            });
    }

    // Uses the sound's cached data-format sample rate to convert seconds to
    // a PCM frame index (long double so huge values overflow-check cleanly).
bool AudioModule::seekSecondsImpl(AudioEngineHandle engineHandle, AudioSoundHandle soundHandle, double seconds)
    {
        if (!std::isfinite(seconds) || seconds < 0.0)
        {
            return false;
        }
        return withSound(engineHandle, soundHandle,
            [seconds](EngineRecord &, SoundRecord &sound)
            {
                const std::uint32_t sampleRate = sound.resolvedDataSampleRate();
                if (sampleRate == 0)
                {
                    return false;
                }
                const long double frame = static_cast<long double>(seconds) * static_cast<long double>(sampleRate);
                if (frame > static_cast<long double>(std::numeric_limits<ma_uint64>::max()))
                {
                    return false;
                }
                return ma_sound_seek_to_pcm_frame(&sound.sound, static_cast<ma_uint64>(frame)) == MA_SUCCESS;
            });
    }

bool AudioModule::isPlayingImpl(AudioEngineHandle engineHandle, AudioSoundHandle soundHandle)
    {
        return withSound(engineHandle, soundHandle,
            [](EngineRecord &, SoundRecord &sound) { return ma_sound_is_playing(&sound.sound) == MA_TRUE; });
    }

bool AudioModule::atEndImpl(AudioEngineHandle engineHandle, AudioSoundHandle soundHandle)
    {
        return withSound(engineHandle, soundHandle,
            [](EngineRecord &, SoundRecord &sound) { return ma_sound_at_end(&sound.sound) == MA_TRUE; });
    }

    // Reports cursor and total length in seconds using the sound's cached
    // data-format sample rate; fails while that rate is unknown.
bool AudioModule::soundTimesImpl(AudioEngineHandle engineHandle, AudioSoundHandle soundHandle, double *outCursorSeconds,
        double *outLengthSeconds)
    {
        if (outCursorSeconds == nullptr || outLengthSeconds == nullptr)
        {
            return false;
        }
        return withSound(engineHandle, soundHandle,
            [outCursorSeconds, outLengthSeconds](EngineRecord &, SoundRecord &sound)
            {
                const std::uint32_t sampleRate = sound.resolvedDataSampleRate();
                ma_uint64 cursor = 0;
                ma_uint64 length = 0;
                if (sampleRate == 0 || ma_sound_get_cursor_in_pcm_frames(&sound.sound, &cursor) != MA_SUCCESS
                    || ma_sound_get_length_in_pcm_frames(&sound.sound, &length) != MA_SUCCESS)
                {
                    return false;
                }
                const double rate = static_cast<double>(sampleRate);
                *outCursorSeconds = static_cast<double>(cursor) / rate;
                *outLengthSeconds = static_cast<double>(length) / rate;
                return true;
            });
    }

    // Reads the sound's current settings back from the backend.
bool AudioModule::soundInfoImpl(AudioEngineHandle engineHandle, AudioSoundHandle soundHandle, AudioSoundInfo *outInfo)
    {
        if (outInfo == nullptr)
        {
            return false;
        }
        return withSound(engineHandle, soundHandle,
            [outInfo](EngineRecord &, SoundRecord &sound)
            {
                outInfo->volume      = ma_sound_get_volume(&sound.sound);
                outInfo->pitch       = ma_sound_get_pitch(&sound.sound);
                outInfo->pan         = ma_sound_get_pan(&sound.sound);
                outInfo->bus         = sound.bus;
                outInfo->looping     = ma_sound_is_looping(&sound.sound) == MA_TRUE;
                outInfo->spatialized = ma_sound_is_spatialization_enabled(&sound.sound) == MA_TRUE;
                return true;
            });
    }

bool AudioModule::setSoundVolumeImpl(AudioEngineHandle engineHandle, AudioSoundHandle soundHandle, float volume)
    {
        if (!finiteNonNegative(volume))
        {
            return false;
        }
        return withSound(engineHandle, soundHandle,
            [volume](EngineRecord &, SoundRecord &sound)
            {
                ma_sound_set_volume(&sound.sound, volume);
                return true;
            });
    }

bool AudioModule::setSoundPitchImpl(AudioEngineHandle engineHandle, AudioSoundHandle soundHandle, float pitch)
    {
        if (!finitePositive(pitch))
        {
            return false;
        }
        return withSound(engineHandle, soundHandle,
            [pitch](EngineRecord &, SoundRecord &sound)
            {
                ma_sound_set_pitch(&sound.sound, pitch);
                return true;
            });
    }

bool AudioModule::setSoundPanImpl(AudioEngineHandle engineHandle, AudioSoundHandle soundHandle, float pan)
    {
        if (!std::isfinite(pan) || pan < -1.0f || pan > 1.0f)
        {
            return false;
        }
        return withSound(engineHandle, soundHandle,
            [pan](EngineRecord &, SoundRecord &sound)
            {
                ma_sound_set_pan(&sound.sound, pan);
                return true;
            });
    }

bool AudioModule::setSoundLoopingImpl(AudioEngineHandle engineHandle, AudioSoundHandle soundHandle, bool looping)
    {
        return withSound(engineHandle, soundHandle,
            [looping](EngineRecord &, SoundRecord &sound)
            {
                ma_sound_set_looping(&sound.sound, looping ? MA_TRUE : MA_FALSE);
                return true;
            });
    }

bool AudioModule::setSoundPositionImpl(AudioEngineHandle engineHandle, AudioSoundHandle soundHandle, const float position[3])
    {
        if (!finiteVector(position))
        {
            return false;
        }
        return withSound(engineHandle, soundHandle,
            [position](EngineRecord &, SoundRecord &sound)
            {
                ma_sound_set_position(&sound.sound, position[0], position[1], position[2]);
                return true;
            });
    }

bool AudioModule::setSoundVelocityImpl(AudioEngineHandle engineHandle, AudioSoundHandle soundHandle, const float velocity[3])
    {
        if (!finiteVector(velocity))
        {
            return false;
        }
        return withSound(engineHandle, soundHandle,
            [velocity](EngineRecord &, SoundRecord &sound)
            {
                ma_sound_set_velocity(&sound.sound, velocity[0], velocity[1], velocity[2]);
                return true;
            });
    }

    // Listener pose used to spatialize sounds (world units; velocity in units
    // per second feeds motion effects). Direction and world up must be
    // nonzero so the listener basis stays well-defined; position and velocity
    // may be anything finite.
bool AudioModule::setListenerImpl(
        AudioEngineHandle engineHandle, std::uint32_t listenerIndex, const AudioListenerDescription *description)
    {
        if (description == nullptr || !finiteVector(description->position) || !finiteNonZeroVector(description->direction)
            || !finiteNonZeroVector(description->worldUp) || !finiteVector(description->velocity))
        {
            return false;
        }
        return withEngine(engineHandle,
            [listenerIndex, description](EngineRecord &engine)
            {
                // The listener index must be below the engine's listener count.
                if (listenerIndex >= ma_engine_get_listener_count(&engine.engine))
                {
                    return false;
                }
                ma_engine_listener_set_position(&engine.engine,
                    listenerIndex,
                    description->position[0],
                    description->position[1],
                    description->position[2]);
                ma_engine_listener_set_direction(&engine.engine,
                    listenerIndex,
                    description->direction[0],
                    description->direction[1],
                    description->direction[2]);
                ma_engine_listener_set_world_up(
                    &engine.engine, listenerIndex, description->worldUp[0], description->worldUp[1],
                    description->worldUp[2]);
                ma_engine_listener_set_velocity(&engine.engine,
                    listenerIndex,
                    description->velocity[0],
                    description->velocity[1],
                    description->velocity[2]);
                return true;
            });
    }

    // Manual rendering is only allowed for noDevice engines; engines with a
    // real device render on their own audio thread instead.
bool AudioModule::readFramesImpl(AudioEngineHandle engineHandle, float *output, std::uint64_t frameCount,
        std::uint64_t *outFramesRead, AudioError *error)
    {
        setError(error, AudioError::None);
        if (output == nullptr || frameCount == 0)
        {
            setError(error, AudioError::InvalidDescription);
            return false;
        }
        return withEngine(engineHandle,
            [&](EngineRecord &engine)
            {
                if (!engine.noDevice)
                {
                    setError(error, AudioError::Unsupported);
                    return false;
                }
                ma_uint64       framesRead = 0;
                const ma_result result
                    = ma_engine_read_pcm_frames(&engine.engine, output, static_cast<ma_uint64>(frameCount),
                        &framesRead);
                if (outFramesRead != nullptr)
                    *outFramesRead = static_cast<std::uint64_t>(framesRead);
                if (result != MA_SUCCESS)
                {
                    setError(error, AudioError::ResourceFailed);
                    return false;
                }
                return true;
            });
    }

    // Gain envelope is independent of the sound's base volume and fades from
    // the current envelope value to targetGain over durationSeconds.
bool AudioModule::fadeSoundGainImpl(AudioEngineHandle engineHandle, AudioSoundHandle soundHandle, float targetGain,
        double durationSeconds, AudioError *error)
    {
        setError(error, AudioError::None);
        if (!finiteNonNegative(targetGain) || !std::isfinite(durationSeconds) || durationSeconds < 0.0)
        {
            setError(error, AudioError::InvalidDescription);
            return false;
        }
        return withSound(engineHandle, soundHandle, error,
            [&](const EngineRecord &engine, SoundRecord &sound)
            {
                ma_uint64 fadeFrames = 0;
                if (!secondsToFrameOffset(durationSeconds, ma_engine_get_sample_rate(&engine.engine), fadeFrames))
                {
                    setError(error, AudioError::InvalidDescription);
                    return false;
                }
                ma_sound_set_fade_in_pcm_frames(&sound.sound, -1.0f, targetGain, fadeFrames);
                return true;
            });
    }

    // Schedules playback relative to the engine's current graph clock. A
    // positive start delay still starts the sound object immediately so the
    // backend can begin it at the scheduled frame.
bool AudioModule::schedulePlayImpl(AudioEngineHandle engineHandle, AudioSoundHandle soundHandle,
        double delaySeconds, AudioError *error)
    {
        setError(error, AudioError::None);
        return withSound(engineHandle, soundHandle, error,
            [this, delaySeconds, error](const EngineRecord &engine, SoundRecord &sound)
            {
                ma_uint64 delayFrames = 0;
                if (!secondsToFrameOffset(delaySeconds, ma_engine_get_sample_rate(&engine.engine), delayFrames))
                {
                    setError(error, AudioError::InvalidDescription);
                    return false;
                }
                const ma_uint64 currentTime = ma_engine_get_time_in_pcm_frames(&engine.engine);
                if (delayFrames > std::numeric_limits<ma_uint64>::max() - currentTime)
                {
                    setError(error, AudioError::InvalidDescription);
                    return false;
                }
                // Same fired-stop reset as play: a restart after a scheduled
                // stop fired must clear the stale stop time and fade first.
                resetFiredScheduledStop(sound, engine);
                ma_sound_set_start_time_in_pcm_frames(&sound.sound, currentTime + delayFrames);
                if (ma_sound_start(&sound.sound) != MA_SUCCESS)
                {
                    setError(error, AudioError::Unsupported);
                    return false;
                }
                return true;
            });
    }

    // Schedules stop relative to the current graph clock. fadeSeconds must
    // not exceed delaySeconds; zero produces an immediate stop at the
    // scheduled time.
bool AudioModule::scheduleStopImpl(AudioEngineHandle engineHandle, AudioSoundHandle soundHandle,
        double delaySeconds, double fadeSeconds, AudioError *error)
    {
        setError(error, AudioError::None);
        if (!std::isfinite(delaySeconds) || delaySeconds < 0.0 || !std::isfinite(fadeSeconds)
            || fadeSeconds < 0.0 || fadeSeconds > delaySeconds)
        {
            setError(error, AudioError::InvalidDescription);
            return false;
        }
        return withSound(engineHandle, soundHandle, error,
            [&](const EngineRecord &engine, SoundRecord &sound)
            {
                const std::uint32_t sampleRate = ma_engine_get_sample_rate(&engine.engine);
                ma_uint64 delayFrames = 0;
                ma_uint64 fadeFrames = 0;
                if (!secondsToFrameOffset(delaySeconds, sampleRate, delayFrames)
                    || !secondsToFrameOffset(fadeSeconds, sampleRate, fadeFrames))
                {
                    setError(error, AudioError::InvalidDescription);
                    return false;
                }
                const ma_uint64 currentTime = ma_engine_get_time_in_pcm_frames(&engine.engine);
                if (delayFrames > std::numeric_limits<ma_uint64>::max() - currentTime)
                {
                    setError(error, AudioError::InvalidDescription);
                    return false;
                }
                const ma_uint64 stopTime = currentTime + delayFrames;
                ma_sound_set_stop_time_with_fade_in_pcm_frames(&sound.sound, stopTime, fadeFrames);
                // Remember the scheduled stop so a later play/schedulePlay can
                // tell a stop that already fired (which must be reset before a
                // restart) from one still pending (which stays armed).
                sound.scheduledStopTimeFrames = stopTime;
                sound.hasScheduledStop        = true;
                return true;
            });
    }

bool AudioModule::setSoundDirectionImpl(AudioEngineHandle engineHandle, AudioSoundHandle soundHandle,
        const float directionInput[3], AudioError *error)
    {
        setError(error, AudioError::None);
        if (!finiteNonZeroVector(directionInput))
        {
            setError(error, AudioError::InvalidDescription);
            return false;
        }
        return withSound(engineHandle, soundHandle, error,
            [directionInput](EngineRecord &, SoundRecord &sound)
            {
                float direction[3] = {directionInput[0], directionInput[1], directionInput[2]};
                normalizeVector(direction);
                ma_sound_set_direction(&sound.sound, direction[0], direction[1], direction[2]);
                return true;
            });
    }

bool AudioModule::setSoundConeImpl(AudioEngineHandle engineHandle, AudioSoundHandle soundHandle,
        float innerAngleRadians, float outerAngleRadians, float outerGain, AudioError *error)
    {
        setError(error, AudioError::None);
        if (!validSoundCone(innerAngleRadians, outerAngleRadians, outerGain))
        {
            setError(error, AudioError::InvalidDescription);
            return false;
        }
        return withSound(engineHandle, soundHandle, error,
            [&](EngineRecord &, SoundRecord &sound)
            {
                ma_sound_set_cone(&sound.sound, innerAngleRadians, outerAngleRadians, outerGain);
                return true;
            });
    }

bool AudioModule::setSoundDopplerFactorImpl(AudioEngineHandle engineHandle, AudioSoundHandle soundHandle,
        float factor, AudioError *error)
    {
        setError(error, AudioError::None);
        if (!finiteNonNegative(factor))
        {
            setError(error, AudioError::InvalidDescription);
            return false;
        }
        return withSound(engineHandle, soundHandle, error,
            [factor](EngineRecord &, SoundRecord &sound)
            {
                ma_sound_set_doppler_factor(&sound.sound, factor);
                return true;
            });
    }

bool AudioModule::setSoundListenerImpl(AudioEngineHandle engineHandle, AudioSoundHandle soundHandle,
        std::uint32_t listenerIndex, AudioError *error)
    {
        setError(error, AudioError::None);
        return withSound(engineHandle, soundHandle, error,
            [listenerIndex, error](const EngineRecord &engine, SoundRecord &sound)
            {
                if (listenerIndex == invalidAudioListener)
                {
                    // miniaudio permits pinning to an explicit listener but
                    // exposes no public operation to restore closest-listener
                    // selection afterward.
                    setError(error, AudioError::Unsupported);
                    return false;
                }
                if (listenerIndex >= ma_engine_get_listener_count(&engine.engine))
                {
                    setError(error, AudioError::InvalidDescription);
                    return false;
                }
                ma_sound_set_pinned_listener_index(&sound.sound, static_cast<ma_uint32>(listenerIndex));
                return true;
            });
    }

bool AudioModule::setSoundSpatializationEnabledImpl(AudioEngineHandle engineHandle, AudioSoundHandle soundHandle,
        bool enabled, AudioError *error)
    {
        setError(error, AudioError::None);
        return withSound(engineHandle, soundHandle, error,
            [enabled](EngineRecord &, SoundRecord &sound)
            {
                ma_sound_set_spatialization_enabled(&sound.sound, enabled ? MA_TRUE : MA_FALSE);
                return true;
            });
    }

bool AudioModule::setSoundGainRangeImpl(AudioEngineHandle engineHandle, AudioSoundHandle soundHandle,
        float minimumGain, float maximumGain, AudioError *error)
    {
        setError(error, AudioError::None);
        if (!finiteNonNegative(minimumGain) || !finiteNonNegative(maximumGain) || maximumGain < minimumGain)
        {
            setError(error, AudioError::InvalidDescription);
            return false;
        }
        return withSound(engineHandle, soundHandle, error,
            [&](EngineRecord &, SoundRecord &sound)
            {
                ma_sound_set_min_gain(&sound.sound, minimumGain);
                ma_sound_set_max_gain(&sound.sound, maximumGain);
                return true;
            });
    }

bool AudioModule::setSoundAttenuationImpl(AudioEngineHandle engineHandle, AudioSoundHandle soundHandle,
        float minimumDistance, float maximumDistance, float rolloff, AudioAttenuationModel model,
        AudioError *error)
    {
        setError(error, AudioError::None);
        if (!finitePositive(minimumDistance) || !finitePositive(maximumDistance)
            || maximumDistance < minimumDistance || !finiteNonNegative(rolloff)
            || static_cast<std::uint32_t>(model) > static_cast<std::uint32_t>(AudioAttenuationModel::Exponential))
        {
            setError(error, AudioError::InvalidDescription);
            return false;
        }
        return withSound(engineHandle, soundHandle, error,
            [&](EngineRecord &, SoundRecord &sound)
            {
                ma_sound_set_min_distance(&sound.sound, minimumDistance);
                ma_sound_set_max_distance(&sound.sound, maximumDistance);
                ma_sound_set_rolloff(&sound.sound, rolloff);
                ma_sound_set_attenuation_model(&sound.sound, nativeAttenuation(model));
                return true;
            });
    }

#endif // ENGINE_AUDIO_BACKEND_MINIAUDIO

} // namespace
} // namespace audio
} // namespace engine

// Module entry table: the one exported symbol the kernel loads. Declares the
// module name/version and the provided "audio" capability; script_runtime is
// an optional capability used only for automatic Lua bindings.
extern "C" ENGINE_MODULE_EXPORT const engine::EngineModuleEntryTable *engineQueryModuleEntryTable()
{
    static const char *const providedCapabilities[] = {"audio"};
    static const char *const optionalCapabilities[] = {"script_runtime"};
    static const engine::EngineModuleEntryTable entry = {
        .abiVersion              = engine::engineModuleAbiVersion,
        .moduleName              = "audio",
        .moduleVersion           = "0.1.0",
        .createModule            = []() -> engine::ModuleInterface                             *{ return new engine::audio::AudioModule(); },
        .providedCapabilities    = providedCapabilities,
        .providedCapabilityCount = 1,
        .requiredCapabilities    = nullptr,
        .requiredCapabilityCount = 0,
        .optionalCapabilities    = optionalCapabilities,
        .optionalCapabilityCount = 1,
        .declaredPermissions     = nullptr,
        .declaredPermissionCount = 0,
    };
    return &entry;
}
