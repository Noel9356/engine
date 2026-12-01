// Shared no-backend capability stub helpers.
//
// Modules that wrap an optional third-party backend (ui -> Dear ImGui,
// audio -> miniaudio) bind every capability field through one dispatch
// lambda. With the backend compiled in the lambda forwards to the real
// implementation; without it, it writes BackendUnavailable through any
// error out-argument the entry has and returns a value-initialized result,
// so no per-entry stub methods are needed. Header-only.

#pragma once

#include <type_traits>

namespace engine
{
namespace util
{

// Deduces the return type of one capability field so the stub path can match
// each entry's real signature without restating it.
template <typename Field>
struct CapabilityReturn;
template <typename Return, typename... Arguments>
struct CapabilityReturn<Return (*)(Arguments...)>
{
    using Type = Return;
};

// Value a capability entry returns when no backend is compiled in. Void
// entries return nothing; every other signature returns a value-initialized
// result (nullptr, false, 0, or a zero error code).
template <typename Return>
Return backendUnavailableResult()
{
    if constexpr (!std::is_void_v<Return>)
    {
        return Return{};
    }
}

} // namespace util
} // namespace engine
