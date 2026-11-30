// Screen-size LOD evaluation for the physics_fur module.
//
// Shell fur's cost is fill-rate: every shell layer blends over every covered
// pixel, so the layer count is the lever that matters (a 20-layer shell
// stack measured ~1.1 ms at Full HD on a mid-range GPU - see
// modules/physics_fur/docs/overview.md for the sources). The evaluator maps a
// surface's angular size (world bounding radius / camera distance, the
// headless backend's mesh-LOD metric) onto a layer budget across five
// bands, and fades the OUTERMOST layer's alpha across the lower part of
// each band so the reduced layer count of the next band dissolves the
// strand tips smoothly instead of clipping them with a visible pop.

#include <engine/physics_fur/capabilities.hpp>
#include "internal.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace engine
{
namespace physics_fur
{

std::size_t lodBandFor(const LodBands &bands, float angularSize)
{
    for (std::size_t band = 0; band < LodBands::bandCount - 1u; ++band)
    {
        if (angularSize >= bands.thresholds[band])
        {
            return band;
        }
    }
    return LodBands::bandCount - 1u;
}

FurLodDecision evaluateFurLodDecision(const LodBands &bands, float angularSize)
{
    FurLodDecision decision;
    if (!std::isfinite(angularSize) || angularSize <= 0.0f)
    {
        // Degenerate input (culled/invalid distance): the smallest coat.
        decision.layerCount     = std::min(bands.layerCounts[LodBands::bandCount - 1u], bands.maximumLayers);
        decision.outerLayerFade = 1.0f;
        decision.furHeightScale = bands.heightScales[LodBands::bandCount - 1u];
        decision.lodLevel       = static_cast<std::uint32_t>(LodBands::bandCount - 1u);
        return decision;
    }

    const std::size_t band = lodBandFor(bands, angularSize);
    // Band geometry: band i spans [thresholds[i], thresholds[i-1]) upward
    // (its upper edge is only used for the fade-span width), and the last
    // band spans [0, thresholds[3]).
    const float bandLowerEdge = band + 1u < LodBands::bandCount ? bands.thresholds[band] : 0.0f;
    const float bandUpperEdge = band > 0 ? bands.thresholds[band - 1u] : bandLowerEdge + 1.0f;

    // Progressive layer dissolve across the fade window: the fade span
    // retires the band's whole layer DROP one layer at a time (each layer
    // fades out in its own slice of the window, the outermost first), so at
    // the band boundary the stack has already reached the next band's count
    // and the handover shows no pop. Bands whose clamped counts do not
    // actually drop keep their full stack through the window.
    const std::uint32_t fullStack = std::min(bands.layerCounts[band], bands.maximumLayers);
    const std::uint32_t nextStack = band + 1u < LodBands::bandCount
                                        ? std::min(bands.layerCounts[band + 1u], bands.maximumLayers)
                                        : fullStack;
    const std::uint32_t layerDrop = fullStack > nextStack ? fullStack - nextStack : 0u;

    float fade = 1.0f;
    if (band + 1u < LodBands::bandCount)
    {
        const float fadeSpan = std::max(bandUpperEdge - bandLowerEdge, 1e-6f) * bands.fadeFraction;
        fade = std::clamp((angularSize - bandLowerEdge) / std::max(fadeSpan, 1e-6f), 0.0f, 1.0f);
    }
    else
    {
        // The last band keeps a minimum presence: the base surface's fur
        // vertex tint carries the look from here, but a single nearly
        // invisible layer avoids the flat "shorn" read at extreme distance.
        const float fadeSpan = std::max(bands.thresholds[LodBands::bandCount - 2u], 1e-3f) * bands.fadeFraction;
        fade = std::clamp(angularSize / std::max(fadeSpan, 1e-6f), 0.25f, 1.0f);
    }

    // Retire floor((1 - fade) x drop) layers over the window's progress and
    // fade the next one by the fractional remainder; the outermost surviving
    // layer carries the fade value. The dissolve progresses as the angular
    // size falls toward the band's lower edge (fade runs 1 far from the
    // boundary to 0 at it), so the count equals the full stack above the
    // window and the next band's stack at the boundary - a continuous
    // handover with each layer retiring one at a time.
    const float         retireProgress = (1.0f - fade) * static_cast<float>(layerDrop);
    const std::uint32_t retired        = static_cast<std::uint32_t>(retireProgress);
    const float         partialFade    = 1.0f - (retireProgress - static_cast<float>(retired));
    // retired never exceeds fullStack (the progress is bounded by the drop,
    // which is at most the stack), so the subtraction reaches exactly the
    // next band's count at the boundary - including zero when the next
    // band is configured with no layers, which keeps that handover
    // continuous as well.
    decision.layerCount     = fullStack - retired;
    // Interior bands whose clamped counts do not actually drop keep their
    // full stack at full alpha through the window (their fade value has no
    // dissolve to express, and riding it would dim the outermost layer to
    // invisible right before the boundary pops it back). The last band
    // keeps its distance fade: its minimum-presence window dims the one
    // surviving layer toward the far horizon.
    decision.outerLayerFade = layerDrop > 0u ? partialFade
                                                   : (band + 1u < LodBands::bandCount ? 1.0f : fade);
    decision.furHeightScale = bands.heightScales[band];
    decision.lodLevel       = static_cast<std::uint32_t>(band);
    return decision;
}

} // namespace physics_fur
} // namespace engine
