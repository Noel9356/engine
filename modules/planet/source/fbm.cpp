// Shared fBm machinery implementation (see fbm.hpp).

#include <cstdint>
#include <engine/planet/fbm.hpp>
#include <engine/planet/params.hpp>
#include <engine/planet/types.hpp>

#include <engine/planet/noise.hpp>

#include <algorithm>
#include <cmath>

namespace engine
{
namespace planet
{

FbmStreamSeeds makeFbmSeeds(std::int64_t baseSeed, std::uint32_t octaves)
{
    octaves = std::min(octaves, maxFbmOctaves);
    FbmStreamSeeds seeds;
    seeds.count = octaves;
    for (std::uint32_t octave = 0; octave < octaves; ++octave)
    {
        seeds.perOctave[octave] = static_cast<std::int64_t>(
            hashCombine64(static_cast<std::uint64_t>(baseSeed), octave));
    }
    return seeds;
}

double lowPassFade(double cutoffMeters, double termWavelengthMeters)
{
    if (cutoffMeters <= 0.0)
    {
        return 1.0;
    }
    return smoothstep(cutoffMeters, 2.0 * cutoffMeters, termWavelengthMeters);
}

double fbm(const FbmStreamSeeds &seeds, const Vec3 &point, double wavelengthMeters, const FbmParams &fbmParams,
    double lowPassCutoffMeters)
{
    const double frequency = 1.0 / std::max(1.0, wavelengthMeters);
    double       x         = point.x * frequency;
    double       y         = point.y * frequency;
    double       z         = point.z * frequency;
    double       amplitude = 1.0;
    double       sum       = 0.0;
    double       norm      = 0.0;
    double       octaveWavelength = wavelengthMeters;
    for (std::uint32_t octave = 0; octave < seeds.count; ++octave)
    {
        const double fade = lowPassFade(lowPassCutoffMeters, octaveWavelength);
        if (fade <= 0.0)
        {
            break; // octaves shorten monotonically: every later fade is also zero
        }
        // The fade is APPLIED, not just tested: octaves in the transition band
        // (cutoff..2*cutoff wavelengths) must contribute proportionally to
        // their fade, and the normalizer must carry the same weight, or the
        // surviving octaves get renormalized UP whenever the cutoff crosses
        // one of their wavelengths - a discontinuous amplitude jump between
        // the LOD depths either side of the crossing (and the gradient bound
        // the octree probe margins derive from assumes exactly this
        // proportional fade).
        sum += amplitude * fade * noise::simplex3ImproveXY(seeds.perOctave[octave], x, y, z);
        norm += amplitude * fade;
        x *= fbmParams.lacunarity;
        y *= fbmParams.lacunarity;
        z *= fbmParams.lacunarity;
        amplitude *= fbmParams.gain;
        octaveWavelength /= fbmParams.lacunarity;
    }
    return sum / std::max(norm, 1.0e-9);
}

double ridgedFbm(const FbmStreamSeeds &seeds, const Vec3 &point, double wavelengthMeters, const FbmParams &fbmParams,
    double lowPassCutoffMeters)
{
    const double frequency = 1.0 / std::max(1.0, wavelengthMeters);
    double       x         = point.x * frequency;
    double       y         = point.y * frequency;
    double       z         = point.z * frequency;
    double       amplitude = 1.0;
    double       sum       = 0.0;
    double       norm      = 0.0;
    double       octaveWavelength = wavelengthMeters;
    for (std::uint32_t octave = 0; octave < seeds.count; ++octave)
    {
        const double fade = lowPassFade(lowPassCutoffMeters, octaveWavelength);
        if (fade <= 0.0)
        {
            break; // octaves shorten monotonically: every later fade is also zero
        }
        const double n = noise::simplex3ImproveXY(seeds.perOctave[octave], x, y, z);
        sum += amplitude * fade * (1.0 - std::abs(n));
        norm += amplitude * fade;
        x *= fbmParams.lacunarity;
        y *= fbmParams.lacunarity;
        z *= fbmParams.lacunarity;
        amplitude *= fbmParams.gain;
        octaveWavelength /= fbmParams.lacunarity;
    }
    return clamp01(sum / std::max(norm, 1.0e-9));
}

namespace
{

// The fbm schedules the density field itself evaluates are the shared
// constants from fbm.hpp (fixedShapeFbmSchedule / massFbmSchedule), so the
// bound tracks the field it bounds by construction.

// One normalized fbm stream's movement between two samples `distance` meters
// apart. The stream's value is a fade-weighted average of its octaves, so the
// movement is the weighted sum of the per-octave noise movements: an octave
// moves at most `slopeBound` (the noise's Lipschitz constant in wavelength-
// normalized coordinates, see probe_margin_slope_bound) times the distance,
// capped by its full peak-to-peak swing, and the min of the two is what the
// octave pays (fine octaves are amplitude-limited, coarse octaves are
// slope-limited). `sampleShear` amplifies the effective sample distance for
// streams evaluated at domain-warped positions (the warp shears the sample
// positions).
double fbmStreamMovement(const FbmParams &fbmParams, double wavelengthMeters, double cutoffMeters,
    double distanceMeters, double sampleShear, double slopeBound)
{
    double norm = 0.0;
    double amplitude = 1.0;
    double octaveWavelength = std::max(1.0, wavelengthMeters);
    for (std::uint32_t octave = 0; octave < fbmParams.octaves; ++octave)
    {
        norm += amplitude * lowPassFade(cutoffMeters, octaveWavelength);
        amplitude *= fbmParams.gain;
        octaveWavelength /= fbmParams.lacunarity;
    }
    if (norm <= 0.0)
    {
        return 0.0; // every octave is faded out at this cutoff
    }
    double movement = 0.0;
    amplitude = 1.0;
    octaveWavelength = std::max(1.0, wavelengthMeters);
    for (std::uint32_t octave = 0; octave < fbmParams.octaves; ++octave)
    {
        const double fade = lowPassFade(cutoffMeters, octaveWavelength);
        const double weight = amplitude * fade / norm;
        const double octaveSwing = 2.0 * amplitude; // full peak-to-peak of this octave
        const double slopeMovement
            = slopeBound * amplitude * distanceMeters * sampleShear / std::max(1.0, octaveWavelength);
        movement += weight * std::min(octaveSwing, slopeMovement);
        amplitude *= fbmParams.gain;
        octaveWavelength /= fbmParams.lacunarity;
    }
    return movement;
}

// One normalized fbm stream's value change when the band-limit cutoff moves
// from `coarseCutoff` down to `fineCutoff`: the per-octave fade weights
// (including their normalizers) change, and the two weighted averages of the
// same noises differ by at most the sum of the weight differences (each
// octave's noise value is bounded by one).
double fbmStreamCutoffResidual(
    const FbmParams &fbmParams, double wavelengthMeters, double coarseCutoff, double fineCutoff)
{
    double coarseNorm = 0.0;
    double fineNorm = 0.0;
    double amplitude = 1.0;
    double octaveWavelength = std::max(1.0, wavelengthMeters);
    for (std::uint32_t octave = 0; octave < fbmParams.octaves; ++octave)
    {
        coarseNorm += amplitude * lowPassFade(coarseCutoff, octaveWavelength);
        fineNorm += amplitude * lowPassFade(fineCutoff, octaveWavelength);
        amplitude *= fbmParams.gain;
        octaveWavelength /= fbmParams.lacunarity;
    }
    if (coarseNorm <= 0.0 || fineNorm <= 0.0)
    {
        return 0.0; // at least one side faded every octave: value is zero there
    }
    double residual = 0.0;
    amplitude = 1.0;
    octaveWavelength = std::max(1.0, wavelengthMeters);
    for (std::uint32_t octave = 0; octave < fbmParams.octaves; ++octave)
    {
        const double coarseWeight = amplitude * lowPassFade(coarseCutoff, octaveWavelength) / coarseNorm;
        const double fineWeight = amplitude * lowPassFade(fineCutoff, octaveWavelength) / fineNorm;
        residual += std::abs(fineWeight - coarseWeight);
        amplitude *= fbmParams.gain;
        octaveWavelength /= fbmParams.lacunarity;
    }
    return residual;
}

} // namespace

double bandLimitedProbeMargin(const PlanetGenerationParams &params, double nodeCutoffMeters,
    double finestCutoffMeters, double coveringRadiusMeters)
{
    // The margin mirrors the relief composition of DensityField::reliefImpl
    // and DensityField::densityAt, decomposed the way the probe consumes it:
    // a spatial part (the smooth field's movement between two samples one
    // covering radius apart, evaluated at the node's own cutoff, which is
    // what the probes read) plus amplitude-style residuals for everything the
    // composition stacks on top of the smooth part (each bounded by a value
    // range, so it covers both spatial variation and cutoff differences
    // without a gradient bound):
    //   * the terrace quantizer moves the height by at most one terrace step
    //     under its blend weight (its spatial gradient is the terrace riser
    //     slope - far steeper than any smooth term - but the value deviation
    //     from the unquantized height is what the probe margin needs, and
    //     that deviation is bounded, per endpoint, by the step);
    //   * the eroded-mountain profile remap amplifies its input height band
    //     by mountainAmplitude / profileSpan, so both its spatial movement
    //     and its cutoff residual carry that amplification;
    //   * the bounded 3D terms (overhang, strata, caves) ride their finest
    //     cutoff fades, which dominate every coarser cutoff's.
    // The cutoff residual exists because the probe verdict prunes the whole
    // subtree: the meshes it governs are built at every cutoff between the
    // node's own and the finest one, and each octave that fades out between
    // those cutoffs shifts the field by up to its fade gap.
    const double radius = coveringRadiusMeters;
    const double cutoff = nodeCutoffMeters;
    const double finest = std::min(nodeCutoffMeters, finestCutoffMeters);

    // Domain-warp position shear for the streams sampled at warped
    // positions: the warp direction carries the sample position by up to
    // warpAmplitude * radius_meters of noise displacement per unit of arc,
    // whose spatial rate is the warp noise's slope over its wavelength.
    const double warpShear = params.domainWarpAmplitude > 0.0
        ? 1.0 + params.domainWarpAmplitude * std::sqrt(3.0) * params.probeMarginSlopeBound
                * params.radiusMeters / std::max(1.0, params.domainWarpWavelengthMeters)
        : 1.0;

    // ---- spatial part (at the node's own cutoff) --------------------------------
    // Continent stream (warped) and the mask-window edges riding it.
    const double continentValueMovement = fbmStreamMovement(
        params.continentsFbm, params.continentWavelengthMeters, cutoff, radius, warpShear, params.probeMarginSlopeBound);
    const double continentValueResidual = fbmStreamCutoffResidual(
        params.continentsFbm, params.continentWavelengthMeters, cutoff, finest);
    double spatial = params.continentAmplitudeMeters * continentValueMovement;
    // Abyssal deepening rides a smoothstep window over the continent field.
    spatial += params.abyssalDepthMeters
        * (1.5 / std::max(1.0e-3, params.abyssalMaskHigh - params.abyssalMaskLow)) * continentValueMovement;
    // The mountain mask (and the range-cluster gate inside it) ride the same
    // continent stream plus the cluster stream; the mountain height they gate
    // pays the window-edge slopes.
    const double clusterValueMovement = fbmStreamMovement(
        fixedShapeFbmSchedule, params.rangeClusterWavelengthMeters, cutoff, radius, warpShear, params.probeMarginSlopeBound);
    const double mountainEdgeSlope = 1.5 / std::max(1.0e-3, params.mountainMaskHigh - params.mountainMaskLow);
    const double clusterEdgeSlope = 1.5 / std::max(1.0e-3, params.rangeClusterGateHigh - params.rangeClusterGateLow);
    spatial += params.mountainAmplitudeMeters * mountainEdgeSlope * continentValueMovement;
    spatial += params.mountainAmplitudeMeters * params.rangeClusterStrength * clusterEdgeSlope * clusterValueMovement;

    // Classic mass-and-crest profile (erosion weight below one). The crest is
    // pow(ridges, sharpness), whose slope carries the sharpness exponent.
    const double classicShare = std::max(0.0, 1.0 - params.mountainErosionWeight);
    if (classicShare > 0.0)
    {
        const double massMovement = fbmStreamMovement(
            massFbmSchedule, params.derivedMountainMassWavelengthMeters, cutoff, radius, warpShear, params.probeMarginSlopeBound);
        const double crestMovement = fbmStreamMovement(
            params.mountainsFbm, params.mountainWavelengthMeters, cutoff, radius, warpShear, params.probeMarginSlopeBound);
        spatial += classicShare * params.mountainAmplitudeMeters
            * (params.mountainMassFraction * massMovement
                + (1.0 - params.mountainMassFraction) * (1.0 + params.mountainSharpness) * crestMovement);
    }

    // Eroded-mountain spatial movement: the filter's profile span remap
    // (mountainAmplitude / span) amplifies the gully-stripe slopes and the
    // terrain-octave slopes; the stripe gradient bound is exact for the sine
    // stripes (full circle rate per wavelength), and the 1.25 factor covers
    // the stacked-mask tail (the same documented allowance the previous
    // gradient formula carried; the octree's undecided-refine path catches
    // residual disagreements).
    if (params.mountainErosionWeight > 0.0)
    {
        const double metersPerUnit = params.mountainErosionUnitMeters > 0.0
            ? params.mountainErosionUnitMeters
            : std::max(1.0, params.mountainWavelengthMeters);
        const double span = std::max(0.01, params.mountainErosionProfileHigh - params.mountainErosionProfileLow);
        double stripeSlope = 0.0;
        double strength = params.mountainErosionStrength * params.mountainErosionScale;
        double stripeWavelength = params.mountainErosionScale * params.mountainErosionCellScale * metersPerUnit;
        for (std::uint32_t octave = 0; octave < params.mountainErosionOctaves; ++octave)
        {
            stripeSlope += strength / std::max(1.0, stripeWavelength)
                * lowPassFade(cutoff, stripeWavelength);
            strength *= params.mountainErosionGain;
            stripeWavelength /= params.mountainErosionLacunarity;
        }
        double massifSlope = 0.0;
        {
            double amplitude = params.mountainErosionTerrainAmplitude;
            double frequency = std::max(0.25, params.mountainErosionTerrainFrequency);
            double wavelength = metersPerUnit / frequency;
            for (std::uint32_t octave = 0; octave < params.mountainErosionTerrainOctaves; ++octave)
            {
                massifSlope += amplitude / std::max(1.0, wavelength)
                    * lowPassFade(cutoff, wavelength);
                amplitude *= params.mountainErosionTerrainGain;
                frequency *= params.mountainErosionTerrainLacunarity;
                wavelength = metersPerUnit / frequency;
            }
        }
        spatial += params.mountainErosionWeight * params.mountainAmplitudeMeters / span
            * (6.283185307179586 * stripeSlope + 2.0 * massifSlope) * 1.25 * radius;
    }

    // Close-range streams (unwarped).
    spatial += params.regionalAmplitudeMeters
        * fbmStreamMovement(params.regionalFbm, params.regionalWavelengthMeters, cutoff, radius, 1.0, params.probeMarginSlopeBound);
    spatial += params.hillAmplitudeMeters
        * fbmStreamMovement(params.hillsFbm, params.hillWavelengthMeters, cutoff, radius, 1.0, params.probeMarginSlopeBound);
    // Fluvial incision: the ridged transform doubles the plain stream's
    // slope bound (the crease profile's kink carries twice the simplex
    // gradient), and the pow sharpening keeps the exponent's factor inside
    // the same doubling.
    spatial += 2.0 * params.fluvialAmplitudeMeters
        * fbmStreamMovement(params.fluvialFbm, params.fluvialWavelengthMeters, cutoff, radius, 1.0, params.probeMarginSlopeBound);
    spatial += params.detailAmplitudeMeters
        * fbmStreamMovement(params.detailFbm, params.detailWavelengthMeters, cutoff, radius, 1.0, params.probeMarginSlopeBound);

    // ---- residuals on top of the smooth part ------------------------------------
    double residual = 0.0;
    // Smooth-stream cutoff residuals (the fade-gap reweighting of each fbm).
    residual += params.continentAmplitudeMeters * continentValueResidual;
    residual += params.regionalAmplitudeMeters
        * fbmStreamCutoffResidual(params.regionalFbm, params.regionalWavelengthMeters, cutoff, finest);
    residual += params.hillAmplitudeMeters
        * fbmStreamCutoffResidual(params.hillsFbm, params.hillWavelengthMeters, cutoff, finest);
    // Fluvial incision residual: the slope-gate weighting and the sharpened
    // crease profile ride on top of the stream's own cutoff residual, so
    // the channel stack's full amplitude bounds the whole gated composition
    // (the same value-range convention the terrace quantizer's step bound
    // uses: each endpoint deviates from the smooth field by at most the
    // term's amplitude, doubled across the two endpoints).
    residual += 2.0 * params.fluvialAmplitudeMeters;
    residual += params.detailAmplitudeMeters
        * fbmStreamCutoffResidual(params.detailFbm, params.detailWavelengthMeters, cutoff, finest);
    // Mask-window edges riding the continent residual (the windows shift the
    // gated heights by their edge slope times the field's residual).
    residual += params.abyssalDepthMeters
        * (1.5 / std::max(1.0e-3, params.abyssalMaskHigh - params.abyssalMaskLow)) * continentValueResidual;
    residual += params.mountainAmplitudeMeters * mountainEdgeSlope * continentValueResidual;
    // Classic-profile streams at partial erosion weight also shift between
    // cutoffs; their residual is bounded by the same movement formula with
    // the fade-gap weights (the stream residual covers it: the crest/mass
    // streams share the continent-style schedule, bound by their amplitude).
    residual += classicShare * params.mountainAmplitudeMeters
        * (fbmStreamCutoffResidual(massFbmSchedule, params.derivedMountainMassWavelengthMeters, cutoff, finest)
            + fbmStreamCutoffResidual(params.mountainsFbm, params.mountainWavelengthMeters, cutoff, finest));

    // Erosion cutoff residual: the gully stripes and terrain octaves fade out
    // between the two cutoffs and the profile-span remap amplifies their fade
    // gaps; the output term itself is bounded by the full mountain amplitude,
    // which caps the whole contribution.
    if (params.mountainErosionWeight > 0.0)
    {
        const double metersPerUnit = params.mountainErosionUnitMeters > 0.0
            ? params.mountainErosionUnitMeters
            : std::max(1.0, params.mountainWavelengthMeters);
        const double span = std::max(0.01, params.mountainErosionProfileHigh - params.mountainErosionProfileLow);
        double stripeGap = 0.0;
        double strength = params.mountainErosionStrength * params.mountainErosionScale;
        double stripeWavelength = params.mountainErosionScale * params.mountainErosionCellScale * metersPerUnit;
        for (std::uint32_t octave = 0; octave < params.mountainErosionOctaves; ++octave)
        {
            stripeGap += strength * std::abs(lowPassFade(finest, stripeWavelength) - lowPassFade(cutoff, stripeWavelength));
            strength *= params.mountainErosionGain;
            stripeWavelength /= params.mountainErosionLacunarity;
        }
        double terrainGap = 0.0;
        {
            double amplitude = params.mountainErosionTerrainAmplitude;
            double frequency = std::max(0.25, params.mountainErosionTerrainFrequency);
            double wavelength = metersPerUnit / frequency;
            for (std::uint32_t octave = 0; octave < params.mountainErosionTerrainOctaves; ++octave)
            {
                terrainGap += amplitude
                    * std::abs(lowPassFade(finest, wavelength) - lowPassFade(cutoff, wavelength));
                amplitude *= params.mountainErosionTerrainGain;
                frequency *= params.mountainErosionTerrainLacunarity;
                wavelength = metersPerUnit / frequency;
            }
        }
        residual += std::min(params.mountainAmplitudeMeters * params.mountainErosionWeight,
            params.mountainErosionWeight * params.mountainAmplitudeMeters / span * (stripeGap + 0.5 * terrainGap));
    }

    // Terrace quantization: the quantized height differs from the unquantized
    // one by at most one terrace step under the blend weight (both values sit
    // inside the same step interval), and the probe compares quantized values
    // across the node, so both endpoints carry their own deviation.
    {
        // The step the density field quantizes with (density.cpp's
        // terraceStepMeters_: the relief range over the configured steps).
        const double reliefRange
            = params.continentAmplitudeMeters + params.mountainAmplitudeMeters + params.hillAmplitudeMeters;
        const double terraceStep = std::max(1.0, reliefRange / std::max(1.0, params.terraceSteps));
        // Blend weight bound: terrace strength, the province chemistry bias,
        // and the mask/fade factors each bounded by their maxima.
        const double terraceWeight = std::min(2.0,
            params.terraceStrength * (1.0 + params.provinceTerraceBias));
        residual += 2.0 * terraceWeight * terraceStep;
    }

    // Bounded 3D terms at their finest-cutoff fades (the fades only grow as
    // the cutoff shrinks, so the finest cutoff dominates every cutoff the
    // subtree can build with): twice the amplitude for the noise-driven
    // displacements, the carve depth for the caves.
    residual += 2.0 * params.overhangAmplitudeMeters * lowPassFade(finest, params.overhangWavelengthMeters);
    residual += 2.0 * params.strataAmplitudeMeters * lowPassFade(finest, params.strataBandMeters);
    if (params.cavesEnabled)
    {
        residual += params.caveCarveMeters * lowPassFade(finest, params.caveWormWavelengthMeters);
    }

    return spatial + residual;
}

} // namespace planet
} // namespace engine
