// Shared fBm machinery for the planet module's noise fields.
//
// Every large-scale field of the generator (relief layers, climate noise,
// albedo jitter) evaluates layered OpenSimplex2 octaves over planet-local
// positions with a metric wavelength, so feature sizes stay physical at any
// planet radius. The helpers here are the ONE implementation of that pattern:
// per-octave seed schedules (FbmStreamSeeds, derived once per field from the
// planet seed), the band-limit fade used by the LOD system, and the plain and
// ridged fBm evaluators. All functions are pure and thread safe.

#pragma once

#include <engine/planet/params.hpp>
#include <engine/planet/types.hpp>

#include <array>
#include <cstdint>

namespace engine
{
namespace planet
{

// Per-octave noise seeds for one fBm stream. hashCombine64(baseSeed, octave)
// does not depend on the sample position, so the tables are derived once per
// field instead of once per sample. Octave counts are clamped to
// maxFbmOctaves by parameter validation.
struct FbmStreamSeeds
{
    std::uint32_t                count = 0;
    std::array<std::int64_t, maxFbmOctaves> perOctave{};
};

// The fixed-shape schedules the density field itself evaluates (warp, cluster,
// and mass terms): one definition here so the probe-margin bound mirrors the
// exact octave structure it bounds instead of carrying a second copy of the
// constants. Changing these changes the generated terrain.
inline constexpr FbmParams fixedShapeFbmSchedule{2, 2.0, 0.5};
inline constexpr FbmParams massFbmSchedule{3, 2.0, 0.5};

// Derives the per-octave seed schedule of one fBm stream (count clamped to
// maxFbmOctaves).
FbmStreamSeeds makeFbmSeeds(std::int64_t baseSeed, std::uint32_t octaves);

// Per-octave fade of a band-limited field: a term of the given wavelength
// contributes fully once its wavelength reaches twice the cutoff, and nothing
// at or below the cutoff. cutoff <= 0 disables the fade (the raw field).
double lowPassFade(double cutoffMeters, double termWavelengthMeters);

// fBm over planet-local positions with a metric wavelength; returns [-1, 1].
// `point` carries PHYSICAL positions (meters); octaves shorten by the
// configured lacunarity and their contributions fade out below the optional
// low-pass cutoff (terms monotonically shorten, so evaluation stops at the
// first fully-faded octave).
double fbm(const FbmStreamSeeds &seeds, const Vec3 &point, double wavelengthMeters, const FbmParams &fbmParams,
    double lowPassCutoffMeters = 0.0);

// Ridged fBm in [0, 1]: mountain crests from |noise| inverted per octave.
double ridgedFbm(const FbmStreamSeeds &seeds, const Vec3 &point, double wavelengthMeters, const FbmParams &fbmParams,
    double lowPassCutoffMeters = 0.0);

// Upper bound of the movement the density field can make between two samples
// `coveringRadiusMeters` apart, plus the value the field can shift when the
// band-limit cutoff moves from `nodeCutoffMeters` down to
// `finestCutoffMeters` - the full margin the octree's solid/air probe needs:
// probes read the field at the node's own cutoff while the meshes the probe
// verdict governs are built at every cutoff in between, so the margin covers
// both the spatial movement of the smooth field (each fbm octave paying
// whichever of its slope and its full swing is smaller, the domain warp's
// position shear included), the amplitude-style residuals the composition
// carries on top of the smooth part (terrace quantization, the eroded-mountain
// profile remap, the bounded 3D terms at their finest-cutoff fades), and the
// cutoff gap itself. The caller adds the radial -|p| term's own contribution
// (Lipschitz exactly one, times the same covering radius).
double bandLimitedProbeMargin(const PlanetGenerationParams &params, double nodeCutoffMeters,
    double finestCutoffMeters, double coveringRadiusMeters);

} // namespace planet
} // namespace engine

