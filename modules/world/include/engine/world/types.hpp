// Handle types shared by the world module's ecs and entity_world layers.
// EntityHandle packs slot + 1 in the low 32 bits and a generation counter in
// the high 32 bits, so stale handles are detected after entity reuse.

#pragma once

#include <cstdint>

namespace engine::world
{

using WorldHandle                           = std::uint32_t;
using EntityHandle                          = std::uint64_t;
inline constexpr WorldHandle  invalidWorld  = 0;
inline constexpr EntityHandle invalidEntity = 0;

// Packs a zero-based slot index and its generation counter into an entity
// handle; slot+1 keeps the all-zero bit pattern reserved for invalidEntity.
inline constexpr EntityHandle makeEntityHandle(std::uint32_t slot, std::uint32_t generation) noexcept
{
    return (static_cast<std::uint64_t>(generation) << 32u) | (static_cast<std::uint64_t>(slot) + 1u);
}

// Splits a handle into its zero-based slot and generation. Rejects the invalid
// handle and every encoded form with a zero slot or generation (both would
// collide with the reserved bit patterns), so a decoded handle can always be
// re-packed with makeEntityHandle unchanged.
inline constexpr bool decodeEntityHandle(
    EntityHandle handle, std::uint32_t &slot, std::uint32_t &generation) noexcept
{
    const std::uint32_t encodedSlot = static_cast<std::uint32_t>(handle & 0xffffffffu);
    generation                      = static_cast<std::uint32_t>(handle >> 32u);
    if (handle == invalidEntity || encodedSlot == 0 || generation == 0)
        return false;
    slot = encodedSlot - 1u;
    return true;
}

} // namespace engine::world
