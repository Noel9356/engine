// Shared [module] configuration reading helpers.
//
// Every engine module parses its own TOML section from the merged
// configuration in construct(). The per-key rule is identical everywhere -
// apply a value only when present and valid, otherwise report it on stderr
// and keep the built-in default - so one header serves all modules and the
// warning text and range handling cannot drift apart. Header-only; every
// helper is inline and depends only on the kernel's ParticipantContext.

#pragma once

#include <engine/kernel/participant_interface.hpp>

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <optional>
#include <string_view>

namespace engine
{
namespace util
{

// Reads one bounded integer key from [section]: the value applies when
// present and inside [minimum, maximum]; an out-of-range value warns and
// leaves the destination untouched, keeping its default. moduleLabel names
// the module in the warning ("window", "audio", ...). Returns true when a
// valid value was applied, so callers that track "was this key set?" can
// distinguish an applied value from an untouched default.
template <typename Destination>
bool readBoundedIntegerKey(const ParticipantContext &context, std::string_view moduleLabel, const char *section,
    const char *key, std::int64_t minimum, std::int64_t maximum, Destination &destination)
{
    const std::optional<std::int64_t> value = context.configurationIntegerInSection(section, key);
    if (!value.has_value())
    {
        return false;
    }
    if (*value < minimum || *value > maximum)
    {
        std::fprintf(stderr,
            "%.*s module: ignoring [%s] %s %lld; expected %lld..%lld\n",
            static_cast<int>(moduleLabel.size()),
            moduleLabel.data(),
            section,
            key,
            static_cast<long long>(*value),
            static_cast<long long>(minimum),
            static_cast<long long>(maximum));
        return false;
    }
    destination = static_cast<Destination>(*value);
    return true;
}

// Reads one bounded floating-point key from [section]: the value applies
// when present, finite, and inside [minimum, maximum]; anything else warns
// and leaves the destination untouched, keeping its default. Returns true
// when a valid value was applied.
inline bool readBoundedFloatingKey(const ParticipantContext &context, std::string_view moduleLabel,
    const char *section, const char *key, double minimum, double maximum, float &destination)
{
    const std::optional<double> value = context.configurationFloatingInSection(section, key);
    if (!value.has_value())
    {
        return false;
    }
    if (!std::isfinite(*value) || *value < minimum || *value > maximum)
    {
        std::fprintf(stderr,
            "%.*s module: ignoring [%s] %s %g; expected %g..%g\n",
            static_cast<int>(moduleLabel.size()),
            moduleLabel.data(),
            section,
            key,
            *value,
            minimum,
            maximum);
        return false;
    }
    destination = static_cast<float>(*value);
    return true;
}

// Reads one boolean key from [section]; an absent key (or a key of another
// TOML type, which reads as absent) leaves the destination untouched,
// keeping its default.
inline void readBooleanKey(const ParticipantContext &context, const char *section, const char *key, bool &destination)
{
    if (const std::optional<bool> value = context.configurationBooleanInSection(section, key))
    {
        destination = *value;
    }
}

} // namespace util
} // namespace engine
