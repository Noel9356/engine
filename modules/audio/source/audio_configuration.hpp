// [audio] configuration parsing for the audio module: the parsed tuning
// struct, the canonicalized script-sound roots, and the reader that turns a
// ParticipantContext's [audio] section into them. Kept separate from the
// module class so the validation rules stay testable on their own (the
// window and ui modules follow the same split).

#pragma once

#include <engine/kernel/participant_interface.hpp>

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <vector>

namespace engine
{
namespace audio
{
namespace backend
{

// The [audio] configuration section resolved once in construct(). Zero
// capacities are unbounded; initial capacities reserve hash-map buckets
// without imposing a hard limit.
struct AudioConfiguration
{
    std::uint32_t sampleRate                      = 0;
    std::uint32_t channels                        = 0;
    std::uint32_t listenerCount                   = 1;
    float         masterVolume                    = 1.0f;
    bool          sharedResources                 = false;
    std::uint32_t resourceManagerThreads          = 1;
    bool          decodedFormatFloat32            = false;
    std::uint32_t decodedChannels                 = 0;
    std::uint32_t decodedSampleRate               = 0;
    std::uint32_t initialEngineCapacity           = 4;
    std::uint32_t initialSoundCapacity            = 64;
    std::uint32_t initialBusCapacity              = 8;
    std::uint32_t maximumEngines                  = 0;
    std::uint32_t maximumSoundsPerEngine          = 0;
    std::uint32_t maximumBusesPerEngine           = 0;
    std::uint32_t periodSizeInFrames              = 0;
    std::uint32_t gainSmoothTimeInFrames          = 0;
    std::uint32_t defaultVolumeSmoothTimeInFrames = 0;
    std::uint32_t preMixStackSizeInBytes          = 0;
};

// Listener index ceiling for the listener_count validation: miniaudio's
// engine listener ceiling with the backend, a conservative bound without it.
std::uint32_t maximumSupportedListenerCount() noexcept;

// Everything construct() reads from [audio]: the tuning struct plus the
// canonicalized lua_allowed_path_roots. Roots that do not name an existing
// directory are skipped, because an unusable root can never widen access -
// only roots that exist can contain sounds.
struct AudioModuleConfiguration
{
    AudioConfiguration                 configuration;
    std::vector<std::filesystem::path> scriptSoundRoots;
};

// Reads the complete [audio] section. With auto_config the module derives its
// tuning from the host hardware and ignores the manual tuning keys; the
// content keys (master_volume, listener_count) and the lua_allowed_path_roots
// security boundary stay effective in both modes. Invalid values are reported
// on stderr and ignored, keeping the built-in default shown in the struct.
AudioModuleConfiguration readAudioModuleConfiguration(const ParticipantContext &context);

} // namespace backend
} // namespace audio
} // namespace engine
