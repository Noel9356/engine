// Shading constants the scalar, SSE and AVX-512 kernels evaluate in lockstep.
//
// The three paths of one shading formula (pbr_shading.hpp's scalar core,
// quad_shading.hpp's 4-wide runs, wide_shading.hpp's 16-wide runs) must agree
// bit for bit, and the shadow samplers' scalar and wide twins share the same
// tap geometry. The numeric literals those implementations need are defined
// once here and referenced by name, so a retune edits one line instead of
// five synchronized copies. The GLSL twins in shaders/mesh.frag and
// shaders/fur.frag deliberately stay separate text (the deliberate-coupling
// convention: change one side and you must change the other - see
// docs/backends.md).
//
// This header has no engine dependencies beyond <cstdint>; every shading
// header includes it directly.

#pragma once

#include <cstdint>

namespace engine
{
namespace renderer
{
namespace shading
{

// ---- ACES filmic tone curve (Narkowicz fit) ----------------------------------
//
// x * (a * x + b) / (x * (c * x + d) + e), clamped to [0, 1] by the callers.
inline constexpr float acesA = 2.51f;
inline constexpr float acesB = 0.03f;
inline constexpr float acesC = 2.43f;
inline constexpr float acesD = 0.59f;
inline constexpr float acesE = 0.14f;

// ---- GGX geometry remap ------------------------------------------------------
//
// The direct sun term's Smith geometry factor uses k = (roughness + 1)^2
// scaled by this constant (the "remap" variant of the Disney/Karis direct
// lighting model).
inline constexpr float geometryKScale = 0.125f;

// ---- Split-sum environment-BRDF fit (Karis, "Real Shading in UE4") ---------
//
// r = roughness * fitX + fitY per component; a004 clamps r.x^2 by the
// exponential grazing tail exp(-expTail * nDotV); the ab pair (f0 and
// white-tail weights) scales a004 by abScale.
inline constexpr float splitSumFitX[4] = {-1.0f, -0.0275f, -0.572f, 0.022f};
inline constexpr float splitSumFitY[4] = {1.0f, 0.0425f, 1.04f, -0.04f};
inline constexpr float splitSumExpTail = 9.28f;
inline constexpr float splitSumAbScale = 1.04f;

// ---- Rotated Poisson disk (percentage-closer filter) ------------------------
//
// The sun/sky shadow filters' twelve-tap disk and four-tap blocker search;
// the wide kernel's lanes gather through the same taps.
inline constexpr float poissonDiskX[12] = {-0.326f, -0.406f, -0.794f, 0.212f, 0.713f, -0.078f,
    0.484f, -0.156f, -0.601f, 0.970f, 0.532f, -0.473f};
inline constexpr float poissonDiskY[12] = {-0.588f, 0.234f, 0.187f, 0.740f, -0.366f, -0.646f,
    0.344f, 0.916f, 0.425f, 0.006f, -0.711f, 0.047f};
inline constexpr float blockerDiskX[4] = {-0.408f, 0.408f, -0.245f, 0.573f};
inline constexpr float blockerDiskY[4] = {0.408f, -0.408f, 0.522f, -0.139f};

// ---- Rotated hexagonal disk (the sky-visibility filter) ----------------------
//
// The sky shadow map's deliberately cheaper six-tap filter (a smooth ambient
// signal needs no blocker search); the wide kernel's lanes gather through the
// same hexagon.
inline constexpr float hexDiskX[6] = {1.0f, 0.5f, -0.5f, -1.0f, -0.5f, 0.5f};
inline constexpr float hexDiskY[6] = {0.0f, 0.866f, 0.866f, 0.0f, -0.866f, -0.866f};

// Per-tap radius-jitter stride: the golden ratio's irrational stride
// decorrelates neighboring taps' fract-hash chain.
inline constexpr float goldenRatio = 0.61803398875f;

// ---- 8x8 ordered dither (Bayer) ----------------------------------------------
//
// The camera response pass's encoded-space dither; the wide presentation
// kernel reads the same lattice per lane.
inline constexpr std::uint8_t bayer8x8[64] = {0, 32, 8, 40, 2, 34, 10, 42, 48, 16, 56, 24, 50, 18, 58,
    26, 12, 44, 4, 36, 14, 46, 6, 38, 60, 28, 52, 20, 62, 30, 54, 22, 3, 35, 11, 43, 1, 33, 9,
    41, 51, 19, 59, 27, 49, 17, 57, 25, 15, 47, 7, 39, 13, 45, 5, 37, 63, 31, 55, 23, 61, 29, 53,
    21};

} // namespace shading
} // namespace renderer
} // namespace engine
