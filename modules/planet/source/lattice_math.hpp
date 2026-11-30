// Shared integer-lattice arithmetic for the chunk grid.
//
// The mesher's conforming-boundary machinery (meshing.cpp), the octree's
// coarse-cell bookkeeping (octree.cpp), the erosion filter's lattice stride
// (erosion.cpp), and the derived-parameter floor (params.cpp) all key off
// this one definition so every consumer stays bit-identical by construction.

#pragma once

#include <cstdint>

namespace engine
{
namespace planet
{
namespace detail
{

// Floored division: the quotient rounds toward negative infinity, with the
// sign rules handling every numerator/divisor combination.
inline std::int64_t floorDiv(std::int64_t value, std::int64_t divisor)
{
    std::int64_t quotient = value / divisor;
    if ((value % divisor) != 0 && ((value < 0) != (divisor < 0)))
    {
        --quotient;
    }
    return quotient;
}

// Per-axis index budget of the packed lattice cell key below. The stride
// floors that use it divide the planet radius by this power of two, so every
// supported radius keeps its lattice indices within +/- 2^18.
inline constexpr double latticeStrideRadiusDivisor = 262144.0;

// Packs three signed lattice cell indices into one injective 64-bit key:
// each axis is offset into [0, 2^20) and stored in its own 20-bit field.
// Callers must guarantee the index range (see latticeStrideRadiusDivisor).
inline std::uint64_t packLatticeCellKey(std::int64_t x, std::int64_t y, std::int64_t z)
{
    constexpr std::int64_t offset = static_cast<std::int64_t>(1) << 19;
    const std::uint64_t packedX   = static_cast<std::uint64_t>(x + offset);
    const std::uint64_t packedY   = static_cast<std::uint64_t>(y + offset);
    const std::uint64_t packedZ   = static_cast<std::uint64_t>(z + offset);
    return (packedX << 40u) | (packedY << 20u) | packedZ;
}

} // namespace detail
} // namespace planet
} // namespace engine
