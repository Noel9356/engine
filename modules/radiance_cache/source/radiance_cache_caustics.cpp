// radiance_cache caustics: photon-differential splatting into the card surface cache.
//
// Light that transmissive surfaces focus - the caustic pattern a glass sphere
// throws onto the floor, or sunlit water throws onto its bed - is rendered by
// tracing photons from the light sources to the transmissive surfaces,
// refracting them with the same Snell / total-internal-reflection rules every
// other ray of this module uses, and depositing the focused flux as caustic
// irradiance on the receivers' card texels. Deposits land in the Lumen Scene
// (the surface cache), so every consumer of the cache picks them up exactly
// like any other direct lighting: the amortized indirect gathers bounce off
// caustic-lit surfaces, the world radiance cache probes carry the caustic
// radiance (the SH2 band limit softens it there, the same limit every small
// bright emitter faces), and the screen-space final gather resolves it at the
// captured resolution.
//
// Photon differentials give each photon a footprint without closed-form
// differential calculus: every photon is traced as three rays (the center
// plus two auxiliary rays offset on the emission plane), and the auxiliary
// rays refract independently, so the triangle the three landings span is the
// emission cell's image under the actual transport - the focus factor falls
// out of its area. The deposited irradiance is the photon flux divided by
// that footprint area, splatted over the covered texels with a normalized
// kernel, so a focused photon concentrates its energy exactly as the optics
// dictate. Clamped footprint radii keep the estimator bounded (a texel-sized
// floor stops single-texel fireflies, a scene-scale ceiling stops a
// degenerate differential from smearing the whole card).
//
// Sources: the sun and the registry's directional lights (parallel beams
// through the transmitter's projected area), the registry's point and spot
// lights (targeted cones onto the transmitter's bounding sphere, so no photon
// is spent on empty space), and emissive card texels (a rotating stratum;
// aimed at the transmitters within the texel's emitting hemisphere). Photons
// that never cross a transparent interface deposit nothing - that light is
// plain direct lighting the direct pass already evaluates, and the caustic
// term must not double-count it.
//
// Temporal behavior: every frame re-samples the emission with fresh jitter,
// so the per-frame deposit sum is a fresh Monte Carlo estimate of the caustic
// irradiance field (a frame in which no photon lands on a texel is a
// legitimate zero draw); the estimate blends into the card's caustic state
// with the configurable temporal blend, and the whole field decays toward
// the current estimate each frame the pass runs - a caustic whose source
// moved away fades out instead of ghosting. A receiver that moves drops its
// deposits outright (updateSurfaceTransform clears the arrays: a moved
// card's texels describe new world positions). The static-frame skip freezes
// the converged state with everything else.

#include "radiance_cache_internal.hpp"

#include <cstddef>
#include <cstdio>
#include <glm/geometric.hpp>
#include <glm/glm.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <mutex>
#include <vector>

namespace engine
{
namespace radiance_cache
{

namespace
{

// The staged deposit (RcCausticDeposit) and the emission source
// (RcEmissionSource) types live in radiance_cache_internal.hpp: both are the
// persistent scratch members of the pipeline state (the per-worker deposit
// chunks and the per-frame emission plan), reused across frames.

// Landing of one traced photon chain: the opaque receiver's surface and
// local shading pair plus the RGB flux share the chain carried to it.
// The flux is the source flux the chain actually transported there: every
// transparent interface multiplies the share by its transmitted factor
// ((1 - Fresnel) * (1 - opacity), tinted by the entering albedo), so the
// deposit must scale the per-photon source flux by it instead of
// depositing the unattenuated emission.
struct PhotonLanding
{
    bool          hit = false;
    std::uint32_t surfaceIndex = noSurface;
    glm::vec3     localPosition{0.0f};
    glm::vec3     localNormal{0.0f, 1.0f, 0.0f};
    glm::vec3     flux{0.0f};
};

// Uniform sample inside a cone of half-angle cosMax around `axis` (the
// targeted-emission sampler for cone sources).
glm::vec3 sampleCone(const glm::vec3 &axis, float cosMax, float u, float v)
{
    const float     cosTheta = 1.0f - u * (1.0f - cosMax);
    const float     sinTheta = std::sqrt(std::max(0.0f, 1.0f - cosTheta * cosTheta));
    const float     phi      = v * 2.0f * kPi;
    const glm::mat3 basis    = makeBasis(axis);
    return basis * glm::vec3(sinTheta * std::cos(phi), sinTheta * std::sin(phi), cosTheta);
}

// Rodrigues rotation of `direction` around the unit axis `axis` by `angle`
// radians (the angular differential of cone sources).
glm::vec3 rotateAbout(const glm::vec3 &direction, const glm::vec3 &axis, float angle)
{
    const float cosine = std::cos(angle);
    const float sine   = std::sin(angle);
    return direction * cosine + glm::cross(axis, direction) * sine
        + axis * (glm::dot(axis, direction) * (1.0f - cosine));
}

// Perpendicular emission-plane pair of one direction (any stable pair works;
// the differential offsets need no particular orientation).
void emissionAxesOf(const glm::vec3 &direction, glm::vec3 &axisU, glm::vec3 &axisV)
{
    const glm::vec3 helper = std::fabs(direction.y) < 0.9f ? glm::vec3(0.0f, 1.0f, 0.0f)
                                                           : glm::vec3(1.0f, 0.0f, 0.0f);
    axisU = glm::normalize(glm::cross(helper, direction));
    axisV = glm::cross(direction, axisU);
}

// Traces one photon chain from `origin` along `direction` carrying `flux`
// (the source's transmitted share): transparent interfaces bend it (Snell,
// total internal reflection mirrors with the full remaining share), the
// albedo absorption applies once per medium traversal at the entering
// interface, and the first opaque hit is the landing. A chain that crosses
// no transparent interface returns a miss - that light is plain direct
// lighting the direct pass already evaluates, and the caustic term must not
// double-count it. Backface opaque hits are the anti-leak rule: no deposit.
PhotonLanding tracePhotonChain(const RcPipelineState &state, const glm::vec3 &origin, const glm::vec3 &direction,
    const glm::vec3 &flux, std::uint32_t maxSegments)
{
    PhotonLanding landing;
    glm::vec3     rayOrigin     = origin;
    glm::vec3     rayDirection  = direction;
    glm::vec3     weight        = flux;
    bool          crossedInterface = false;
    for (std::uint32_t segment = 0; segment <= maxSegments; ++segment)
    {
        const RcShadingHit hit = traceSceneShading(state, SceneRay{rayOrigin, rayDirection, state.settings.maxTraceDistance});
        if (!hit.hit)
        {
            return landing; // escaped to the sky: no deposit
        }
        const RcSurface &surface = state.registry.surfaces[hit.surfaceIndex];
        if (surface.opacity >= 1.0f)
        {
            if (!crossedInterface || hit.backface)
            {
                return landing;
            }
            landing.hit           = true;
            landing.surfaceIndex  = hit.surfaceIndex;
            landing.localPosition = hit.localPosition;
            landing.localNormal   = hit.localNormal;
            landing.flux          = weight;
            return landing;
        }
        // Transparent interface: keep the transmitted share (the Fresnel
        // reflection bounces off as specular light the reflection_field
        // module resolves; the absorbed share stays in the medium). The
        // interface works on the ray-facing normal, exactly like the gather
        // chains, and the albedo absorption applies once per traversal at
        // the entering interface (the exit passes untinted).
        const float opacity     = glm::clamp(surface.opacity, 0.0f, 1.0f);
        const bool  entering    = !hit.backface;
        const glm::vec3 worldNormal = surface.localIsWorld
            ? hit.localNormal
            : glm::normalize(surface.normalMatrix * hit.localNormal);
        const glm::vec3 interfaceNormal = entering ? worldNormal : -worldNormal;
        const float     ior = glm::max(surface.indexOfRefraction, 1.0f);
        const float     n1 = entering ? 1.0f : ior;
        const float     n2 = entering ? ior : 1.0f;
        const glm::vec3 bent = glm::refract(rayDirection, interfaceNormal, n1 / n2);
        if (glm::dot(bent, bent) < 1.0e-8f)
        {
            // Total internal reflection: the full remaining share mirrors.
            const glm::vec3 mirrored = glm::reflect(rayDirection, interfaceNormal);
            const glm::vec3 worldPosition = surface.localIsWorld
                ? hit.localPosition
                : surface.linear * hit.localPosition + surface.translation;
            rayOrigin     = worldPosition + mirrored * state.settings.traceBias;
            rayDirection  = glm::normalize(mirrored);
            crossedInterface = true;
            continue;
        }
        const float cosI = glm::clamp(glm::dot(-rayDirection, interfaceNormal), 0.0f, 1.0f);
        // Dielectric Fresnel of the crossing (Schlick on the exact
        // index-ratio base): its reflected share leaves the photon.
        const float ratio       = (n1 - n2) / (n1 + n2);
        const float fresnelBase = glm::clamp(ratio * ratio, 0.0f, 1.0f);
        const float complement  = 1.0f - cosI;
        const float complementSquared = complement * complement;
        const float fresnel = fresnelBase + (1.0f - fresnelBase)
            * complementSquared * complementSquared * complement;
        weight *= (1.0f - fresnel) * (1.0f - opacity);
        weight *= entering ? surface.albedo : glm::vec3(1.0f);
        if (glm::dot(weight, weight) <= 1.0e-12f)
        {
            return landing;
        }
        crossedInterface = true;
        const glm::vec3 worldPosition = surface.localIsWorld
            ? hit.localPosition
            : surface.linear * hit.localPosition + surface.translation;
        const glm::vec3 continuation = glm::normalize(bent);
        rayOrigin    = worldPosition + continuation * state.settings.traceBias;
        rayDirection = continuation;
    }
    return landing; // budget exhausted before an opaque receiver
}

// Deposits one photon's flux on the receiver's card texels: the cards whose
// outward axis matches the hit normal and whose layered depth agrees with the
// hit (the read-side localization rules, applied write-side), splatted over
// the texel centers inside the footprint radius with the normalized photon-
// mapping density kernel 3(1 - d/R) / (pi R^2) (integrating to one over the
// disc, so each photon's flux is conserved whatever the radius). The first
// card that accepts the hit takes the deposit; a footprint clipped at a card
// edge simply loses its outside share.
void depositPhoton(const RcPipelineState &state, const PhotonLanding &landing, float footprintRadius,
    const glm::vec3 &flux, std::vector<RcCausticDeposit> &out)
{
    const RcSurface &surface = state.registry.surfaces[landing.surfaceIndex];
    // Localization runs in the receiver's local space (cards are local): the
    // trace already returns the hit in the surface's own local space, so the
    // landing IS local - re-applying the inverse transform would double-shift
    // every translated surface's deposits off their cards (a pool posed at
    // the far end of a scene would deposit into the empty space its shift
    // points at, or outside the card entirely, and the net would never
    // appear where the water focuses). The walk runs over the landing
    // surface's OWN cards through its firstFlatCard block: a registry holding
    // thousands of surfaces would otherwise pay a whole-registry card scan
    // per landed photon.
    const glm::vec3 local       = landing.localPosition;
    const glm::vec3 localNormal = landing.localNormal;
    for (std::uint32_t cardIndex = 0; cardIndex < surface.cards.size(); ++cardIndex)
    {
        const RcCard &card = surface.cards[cardIndex];
        const std::uint32_t axis = card.axisIndex;
        const float        wSign = card.axisW[axis];
        if (localNormal[axis] * wSign <= 0.15f)
        {
            continue;
        }
        const glm::vec3 relative = local - card.origin;
        const float u = relative[(axis + 1u) % 3u] / std::max(card.width, 1.0e-9f);
        const float v = relative[(axis + 2u) % 3u] / std::max(card.height, 1.0e-9f);
        if (u < -0.5f || u > 0.5f || v < -0.5f || v > 0.5f)
        {
            continue;
        }
        const float queryDepth = -relative[axis] * wSign;
        // Texel pitch along the card axes, in local units; the world pitch
        // divides by the instance scale of the matching axis.
        const float pitchU = card.width / std::max(static_cast<float>(card.texelWidth), 1.0f);
        const float pitchV = card.height / std::max(static_cast<float>(card.texelHeight), 1.0f);
        const float axisScaleU = std::max(surface.axisScale[(axis + 1u) % 3u], 1.0e-6f);
        const float axisScaleV = std::max(surface.axisScale[(axis + 2u) % 3u], 1.0e-6f);
        const float axisScaleW = std::max(surface.axisScale[axis], 1.0e-6f);
        // Normalized density kernel of the footprint radius.
        const float kernelScale = 3.0f / (kPi * footprintRadius * footprintRadius);
        const float texelX = (u + 0.5f) * static_cast<float>(card.texelWidth) - 0.5f;
        const float texelY = (v + 0.5f) * static_cast<float>(card.texelHeight) - 0.5f;
        const std::int32_t centerX = static_cast<std::int32_t>(std::lround(texelX));
        const std::int32_t centerY = static_cast<std::int32_t>(std::lround(texelY));
        // Footprint radius in texels per axis (world radius converted
        // through the pitch and the instance scale). The walk is bounded by
        // the card itself: a footprint wider than the card already covers
        // every texel the card holds, so spanning past its edges would only
        // iterate rejected bounds checks - a legal configuration pairing a
        // large footprint ceiling with a small dense card must not turn one
        // deposit into a multi-million-iteration loop.
        const float radiusU = footprintRadius / (pitchU * axisScaleU);
        const float radiusV = footprintRadius / (pitchV * axisScaleV);
        const std::int32_t spanU = std::min<std::int32_t>(static_cast<std::int32_t>(std::ceil(radiusU)),
            static_cast<std::int32_t>(card.texelWidth));
        const std::int32_t spanV = std::min<std::int32_t>(static_cast<std::int32_t>(std::ceil(radiusV)),
            static_cast<std::int32_t>(card.texelHeight));
        const std::size_t plane = card.planeTexels();
        const std::uint64_t texelBase = state.cardTexelBase(surface.firstFlatCard + cardIndex);
        for (std::int32_t dy = -spanV; dy <= spanV; ++dy)
        {
            const std::int32_t y = centerY + dy;
            if (y < 0 || y >= static_cast<std::int32_t>(card.texelHeight))
            {
                continue;
            }
            for (std::int32_t dx = -spanU; dx <= spanU; ++dx)
            {
                const std::int32_t x = centerX + dx;
                if (x < 0 || x >= static_cast<std::int32_t>(card.texelWidth))
                {
                    continue;
                }
                const float du = (texelX - static_cast<float>(x)) * pitchU * axisScaleU;
                const float dv = (texelY - static_cast<float>(y)) * pitchV * axisScaleV;
                const float distanceSquared = du * du + dv * dv;
                if (distanceSquared > footprintRadius * footprintRadius)
                {
                    continue;
                }
                const float kernel = (1.0f - std::sqrt(distanceSquared) / footprintRadius) * kernelScale;
                if (kernel <= 0.0f)
                {
                    continue;
                }
                // Front-most layer whose stored depth agrees with the hit
                // (layers are depth ordered; the read-side tolerance rule).
                for (std::uint32_t layer = 0; layer < card.layers; ++layer)
                {
                    const std::size_t texel = layer * plane + static_cast<std::size_t>(y) * card.texelWidth
                        + static_cast<std::uint32_t>(x);
                    const float stored = card.depthTexels[texel];
                    if (stored >= invalidCardDepth)
                    {
                        break; // layers are depth ordered: the rest are empty
                    }
                    const float worldTolerance = state.settings.texelDepthTolerance
                        + 0.1f * stored * axisScaleW;
                    if (std::fabs(stored - queryDepth) * axisScaleW > worldTolerance)
                    {
                        continue;
                    }
                    out.push_back(RcCausticDeposit{texelBase + texel, flux * kernel});
                    break;
                }
            }
        }
        return; // one card accepted the deposit
    }
}

// Builds the beam frame of one transmitter for one parallel light: the plane
// through the transmitter's center perpendicular to the light direction,
// sized to the projected extents of its world bounds (padded to a square so
// the per-photon cell areas stay uniform).
RcEmissionSource beamSourceFor(const RcSurface &transmitter, const glm::vec3 &lightDirection)
{
    RcEmissionSource source;
    source.kind      = RcEmissionSource::Kind::Beam;
    source.direction = lightDirection;
    emissionAxesOf(lightDirection, source.axisU, source.axisV);
    const glm::vec3 center = 0.5f * (transmitter.worldMin + transmitter.worldMax);
    float halfExtentU = 1.0e-3f;
    float halfExtentV = 1.0e-3f;
    for (std::uint32_t corner = 0; corner < 8; ++corner)
    {
        const glm::vec3 local((corner & 1u) ? transmitter.worldMax.x : transmitter.worldMin.x,
            (corner & 2u) ? transmitter.worldMax.y : transmitter.worldMin.y,
            (corner & 4u) ? transmitter.worldMax.z : transmitter.worldMin.z);
        const glm::vec3 relative = local - center;
        halfExtentU = std::max(halfExtentU, std::fabs(glm::dot(relative, source.axisU)));
        halfExtentV = std::max(halfExtentV, std::fabs(glm::dot(relative, source.axisV)));
    }
    source.halfExtentU = halfExtentU;
    source.halfExtentV = halfExtentV;
    // The emission plane sits the transmitter's diagonal outside, toward the
    // light, so every photon starts clear of the transmitter's bounds.
    const float offset = 0.5f * glm::length(transmitter.worldMax - transmitter.worldMin)
        + 0.5f * (halfExtentU + halfExtentV);
    source.origin = center - lightDirection * offset;
    return source;
}

// Flux share one photon of a beam carries: the beam's irradiance times the
// emission square's area over the photon count (each photon is one cell of
// the beam's cross-section).
glm::vec3 beamFluxPerPhoton(const RcEmissionSource &source, std::uint32_t photons)
{
    const float area = 4.0f * source.halfExtentU * source.halfExtentV;
    return source.kind == RcEmissionSource::Kind::Beam && photons > 0
        ? source.fluxPerPhoton * (area / static_cast<float>(photons))
        : glm::vec3(0.0f);
}

// Flux share one photon of a cone carries: the light's radiant intensity into
// the cone's solid angle over the photon count.
glm::vec3 coneFluxPerPhoton(const RcEmissionSource &source, std::uint32_t photons)
{
    if (source.kind != RcEmissionSource::Kind::Cone || photons <= 0)
    {
        return glm::vec3(0.0f);
    }
    const float solidAngle = 2.0f * kPi * (1.0f - source.cosMax);
    return source.fluxPerPhoton * (solidAngle / static_cast<float>(photons));
}

// The share of vertex normals that must agree with the sheet's dominant
// direction before a thin slab counts as non-focusing: a pane's two large
// parallel faces own the overwhelming majority of its normals (the rim is
// minor by the extent test), while a rippled sheet's normals wander
// everywhere across its waves.
constexpr float kSlabAlignedNormalShare = 0.98f;

// The per-normal agreement budget both shape tests share: a normal within
// this cosine of the reference direction counts as parallel to it (about a
// 2.5-degree budget).
constexpr float kPlanarNormalAlignment = 0.999f;

// Whether the geometry focuses the light it transmits. Two shapes pass a
// beam through without converging it, so the gather's deterministic Snell
// path already resolves their transmitted share exactly and photons aimed
// at them add variance without focus: a single plane (all vertex normals
// align up to sign - double-sided planes fold onto one direction), and a
// thin slab with parallel faces (one local-space extent far below the other
// two, its normals agreeing with the dominant direction up to the rim).
// Everything else keeps the caustic transmitter role: curved surfaces -
// spheres - and boxes with comparable extents bend rays non-uniformly at
// their faces and edges, and a rippled water sheet is thin but its normals
// vary across the waves, so it focuses exactly the way a pool floor's
// caustic net expects. All tests read local geometry (vertex normals, local
// bounds), so they are transform-invariant.
bool nonFocusingGeometry(const SceneSurfaceGeometry &geometry)
{
    glm::vec3 dominantDirection(0.0f);
    bool hasDominant = false;
    if (!geometry.normals.empty())
    {
        glm::vec3 foldedSum(0.0f);
        for (const glm::vec3 &normal : geometry.normals)
        {
            foldedSum += glm::abs(normal);
        }
        const float sumLength = glm::length(foldedSum);
        if (sumLength > 1.0e-9f)
        {
            dominantDirection = foldedSum / sumLength;
            hasDominant = true;
            // A 2.5-degree normal agreement budget: sphere belts and box
            // corner normals deviate far beyond it, while a flat pane's
            // smoothing noise stays inside it. The reference is the FIRST
            // normal (up to sign, so double-sided planes fold onto it), not
            // the folded dominant: the folded sum of a box's corner normals
            // IS their diagonal, against which every corner aligns exactly -
            // the folded comparison would read the whole box as one plane
            // and keep it out of the photon pass the docs promise it.
            const glm::vec3 referenceNormal = glm::normalize(geometry.normals.front());
            bool aligned = true;
            for (const glm::vec3 &normal : geometry.normals)
            {
                if (glm::abs(glm::dot(normal, referenceNormal)) < kPlanarNormalAlignment)
                {
                    aligned = false;
                    break;
                }
            }
            if (aligned)
            {
                return true;
            }
        }
    }
    // Thin-slab test on the local-space extent: the smallest axis far below
    // the middle one marks a pane or water sheet. The extent alone is not
    // enough - a rippled sheet is exactly as thin - so the slab passes
    // light through unfocused only when its faces are parallel: nearly all
    // normals inside the planar agreement budget of the dominant direction.
    const glm::vec3 extent = geometry.boundsMax - geometry.boundsMin;
    std::array<float, 3> sortedExtent = {extent.x, extent.y, extent.z};
    std::sort(sortedExtent.begin(), sortedExtent.end());
    constexpr float kSlabThinness = 0.2f;
    if (sortedExtent[0] >= kSlabThinness * sortedExtent[1])
    {
        return false;
    }
    if (!hasDominant)
    {
        return true; // no normals to vary: a flat sheet
    }
    std::size_t alignedNormals = 0;
    for (const glm::vec3 &normal : geometry.normals)
    {
        if (glm::abs(glm::dot(normal, dominantDirection)) >= kPlanarNormalAlignment)
        {
            ++alignedNormals;
        }
    }
    return static_cast<float>(alignedNormals) / static_cast<float>(geometry.normals.size())
        >= kSlabAlignedNormalShare;
}

} // namespace

void rebuildCausticsTransmitters(RcPipelineState &state)
{
    state.scratchCausticTransmitters.clear();
    for (std::uint32_t index = 0; index < state.registry.surfaces.size(); ++index)
    {
        RcSurface &surface = state.registry.surfaces[index];
        // Transmitter = a transmissive surface that focuses the light it
        // passes (see nonFocusingGeometry): photons aim at it and the photon
        // pass owns its transmitted share. Planes and thin slabs stay on the
        // gather's deterministic refraction path instead.
        surface.causticTransmitter = !state.settings.causticsEnabled ? false
            : (!surface.excluded && surface.opacity < 1.0f && surface.opacity > 0.0f
                && !surface.geometry.bvh.empty() && !nonFocusingGeometry(surface.geometry));
        if (surface.causticTransmitter)
        {
            state.scratchCausticTransmitters.push_back(index);
        }
    }
    state.causticTransmittersDirty = false;
}

void runCausticsPass(RcPipelineState &state, TaskScheduler *scheduler)
{
    if (!state.settings.causticsEnabled)
    {
        return;
    }
    // Transmitters: the transmissive surfaces the sources aim at (and the
    // surfaces whose transmitted light this pass owns - see
    // RcSurface::causticTransmitter). The list rebuild happens at frame-plan
    // time; here it only reads it.
    const std::vector<std::uint32_t> &transmitters = state.scratchCausticTransmitters;
    if (transmitters.empty() && state.causticsDecayFrames == 0)
    {
        return;
    }

    // ---- plan the frame's emission (single threaded) -------------------------
    const RcSettings &settings = state.settings;
    const std::uint32_t photonBudget = std::max(settings.causticsPhotonsPerFrame, 1u);
    const glm::vec3 sunRadiance = state.environment.sunRadiance();
    // A beam needs a transmitter to aim at: with the registry holding none
    // (decay-only frames after the last transmitter was destroyed), the sun
    // and the directional lights stay out of the beam count entirely so
    // their half of the photon budget frees up for the remaining sources.
    const bool hasTransmitters = !transmitters.empty();
    const bool sunSource = glm::dot(sunRadiance, sunRadiance) > 1.0e-9f && hasTransmitters;

    // Emission sources: the environment sun, every registry directional
    // light, and the registry's point and spot lights (one cone each, aimed
    // at the transmitter nearest the light). Emissive texels are handled as
    // their own source class below (they need the captured card data). The
    // plan lives in the persistent scratch members (capacities survive a
    // steady-state frame).
    std::vector<RcEmissionSource> &sources = state.scratchCausticSources;
    std::vector<std::uint32_t> &sourcePhotons = state.scratchCausticSourcePhotons;
    sources.clear();
    sourcePhotons.clear();
    {
        std::uint32_t beamCount = 0;
        if (sunSource)
        {
            ++beamCount;
        }
        for (const RcEnvironmentSnapshot::PreparedDirectLight &light : state.environment.preparedLights)
        {
            if (light.type == direct_lighting::DirectLightType::Directional && hasTransmitters)
            {
                ++beamCount;
            }
        }
        // Cone sources: point and spot lights with a transmitter in range.
        std::vector<std::uint32_t> &coneLights = state.scratchCausticConeLights;
        coneLights.clear();
        for (std::uint32_t lightIndex = 0; lightIndex < state.environment.preparedLights.size(); ++lightIndex)
        {
            const RcEnvironmentSnapshot::PreparedDirectLight &light = state.environment.preparedLights[lightIndex];
            if (light.type == direct_lighting::DirectLightType::Directional)
            {
                continue;
            }
            for (std::uint32_t transmitter = 0; transmitter < transmitters.size(); ++transmitter)
            {
                const RcSurface &target = state.registry.surfaces[transmitters[transmitter]];
                const glm::vec3 center = 0.5f * (target.worldMin + target.worldMax);
                const float distance = glm::length(center - light.position);
                if (distance <= light.range + 0.5f * glm::length(target.worldMax - target.worldMin))
                {
                    coneLights.push_back(lightIndex);
                    break;
                }
            }
        }
        // Budget: beams (the dominant caustic driver outdoors) take half the
        // photons when present; the rest splits between the cones and the
        // emissive stratum.
        const bool emissiveOn = settings.causticsEmissiveSources;
        std::uint32_t beamPhotons = 0;
        std::uint32_t conePhotons = 0;
        if (beamCount > 0)
        {
            beamPhotons = photonBudget / 2;
        }
        std::uint32_t remainder = photonBudget - beamPhotons;
        if (!coneLights.empty() && emissiveOn)
        {
            conePhotons = remainder / 2;
        }
        else if (!coneLights.empty())
        {
            conePhotons = remainder;
        }
        // Per-beam budget split across the beam count (the sun included).
        const std::uint32_t perBeam = beamCount > 0 ? beamPhotons / beamCount : 0;
        // Build the beams. A parallel beam's energy through a transmitter
        // scales with the transmitter's projected area along the beam, so
        // the transmitter assignment follows the same weights (a 130 m^2
        // water sheet carries ~16x the sun's caustic energy of the 8 m^2
        // glass sphere next to it - an equal round-robin would spend a third
        // of the photons on the glass and starve the pool's net for two of
        // every three frames). The pick is a deterministic hash of the
        // frame: every transmitter keeps its share over a few frames, and a
        // converged frame stays bit-stable.
        // Beam assignment weights every transmitter (the scratch list follows
        // the transmitter registry, so scenes with many transmitters - a
        // water feature field, a glass facade - keep their full projected-
        // area distribution instead of only the first entries).
        const auto beamTransmitter = [&state, &transmitters](const glm::vec3 &beamDirection) {
            const glm::vec3 travel = glm::normalize(beamDirection);
            std::vector<float> &areas = state.scratchCausticBeamAreas;
            areas.assign(transmitters.size(), 0.0f);
            float       total = 0.0f;
            const std::uint32_t count = static_cast<std::uint32_t>(transmitters.size());
            for (std::uint32_t index = 0; index < count; ++index)
            {
                const RcSurface &target = state.registry.surfaces[transmitters[index]];
                // Projected area of the bounds box along the beam (the same
                // rectangle beamSourceFor sizes its emission to).
                const glm::vec3 extent(target.worldMax.x - target.worldMin.x,
                    target.worldMax.y - target.worldMin.y, target.worldMax.z - target.worldMin.z);
                const glm::vec3 seed = glm::abs(travel.x) < 0.9f ? glm::vec3(1.0f, 0.0f, 0.0f) : glm::vec3(0.0f, 1.0f, 0.0f);
                const glm::vec3 perp  = glm::normalize(glm::cross(travel, seed));
                const glm::vec3 perp2 = glm::normalize(glm::cross(travel, perp));
                areas[index] = std::max(
                    std::fabs(glm::dot(extent, glm::abs(perp))) * std::fabs(glm::dot(extent, glm::abs(perp2))),
                    0.05f);
                total += areas[index];
            }
            const float pickHash = std::fmod(
                std::sin(static_cast<double>(state.frameIndex) * 12.9898) * 43758.5453, 1.0);
            const float pick = (pickHash - std::floor(pickHash)) * total;
            float cumulative = 0.0f;
            for (std::uint32_t index = 0; index < count; ++index)
            {
                cumulative += areas[index];
                if (pick <= cumulative)
                {
                    return transmitters[index];
                }
            }
            return transmitters[count - 1u];
        };
        if (sunSource)
        {
            const std::uint32_t transmitter = beamTransmitter(-state.environment.sunDirection);
            // The beam wants the direction the light TRAVELS (down-sun);
            // the environment's sunDirection points toward the sun, so the
            // beam plane sits on the light side only when it is negated (the
            // un-negated beam started underground on the shadow side and its
            // photons flew upward into the sky - backfaces only, no deposits).
            RcEmissionSource source = beamSourceFor(state.registry.surfaces[transmitter],
                -state.environment.sunDirection);
            source.fluxPerPhoton = sunRadiance;
            sources.push_back(source);
            sourcePhotons.push_back(perBeam);
        }
        for (const RcEnvironmentSnapshot::PreparedDirectLight &light : state.environment.preparedLights)
        {
            if (light.type != direct_lighting::DirectLightType::Directional || perBeam == 0)
            {
                continue;
            }
            const std::uint32_t transmitter = beamTransmitter(-light.direction);
            // The beam wants the direction the light TRAVELS along: the
            // environment's sunDirection and the prepared snapshot's
            // directional direction both point TOWARD the light (prepareLight
            // negates the registry description for the shading loops), so
            // both pass a negated vector - the un-negated beam started
            // underground on the shadow side and its photons flew upward
            // into the sky (backfaces only, no deposits).
            RcEmissionSource source = beamSourceFor(state.registry.surfaces[transmitter],
                -light.direction);
            source.fluxPerPhoton = light.color * light.intensity;
            sources.push_back(source);
            sourcePhotons.push_back(perBeam);
        }
        const std::uint32_t perCone = coneLights.empty() ? 0u : conePhotons / static_cast<std::uint32_t>(coneLights.size());
        for (std::uint32_t index = 0; index < coneLights.size(); ++index)
        {
            const RcEnvironmentSnapshot::PreparedDirectLight &light = state.environment.preparedLights[coneLights[index]];
            // Aim at the transmitter nearest the light among the ones its
            // range covers (the same range test that admitted the light): a
            // cone aimed past the range would spend its photons on a
            // transmitter the light's range excludes while the reachable
            // ones starve.
            std::uint32_t bestTransmitter = 0;
            float bestDistance = std::numeric_limits<float>::max();
            for (std::uint32_t transmitter = 0; transmitter < transmitters.size(); ++transmitter)
            {
                const RcSurface &target = state.registry.surfaces[transmitters[transmitter]];
                const glm::vec3 center = 0.5f * (target.worldMax + target.worldMin);
                const float distance = glm::length(center - light.position);
                if (distance <= light.range + 0.5f * glm::length(target.worldMax - target.worldMin)
                    && distance < bestDistance)
                {
                    bestDistance = distance;
                    bestTransmitter = transmitter;
                }
            }
            const RcSurface &target = state.registry.surfaces[transmitters[bestTransmitter]];
            const glm::vec3 center = 0.5f * (target.worldMax + target.worldMin);
            const float radius = std::max(0.5f * glm::length(target.worldMax - target.worldMin), 1.0e-3f);
            const float centerDistance = std::max(glm::length(center - light.position), radius);
            RcEmissionSource source;
            source.kind = RcEmissionSource::Kind::Cone;
            source.origin = light.position;
            source.direction = center; // the cone axis target
            // The cone that circumscribes the transmitter: half-angle
            // atan(radius / centerDistance), so cosMax = centerDistance /
            // hypot. Every sampled direction can reach the transmitter (the
            // tight cone the "no photon spent on empty space" aim requires)
            // while the silhouette still samples fully.
            source.cosMax = centerDistance / std::sqrt(centerDistance * centerDistance + radius * radius);
            // Spot lights clip their cone to the spot's outer cone: a
            // transmitter outside the spot contributes nothing.
            if (light.type == direct_lighting::DirectLightType::Spot)
            {
                const glm::vec3 axis = light.direction;
                const glm::vec3 toTransmitter = glm::normalize(center - light.position);
                const float axisAngle = glm::dot(axis, toTransmitter);
                const float transmitterAngle = radius / std::max(glm::length(center - light.position), 1.0e-3f);
                // Approximate the cone intersection: require the transmitter
                // cone to overlap the spot cone at all, then clamp the
                // sampled cone to the tighter of the two.
                if (axisAngle < light.outerCosine - transmitterAngle)
                {
                    continue; // transmitter outside the spot: no caustics
                }
                source.cosMax = std::max(source.cosMax, std::min(light.outerCosine, 1.0f));
            }
            source.fluxPerPhoton = light.color * light.intensity;
            sources.push_back(source);
            sourcePhotons.push_back(perCone);
        }
    }

    // ---- run the photon batches over the scheduler ---------------------------
    // Worker-local staging: photons of one chunk append into the worker's
    // thread-local list, and the list is published into one chunk slot of
    // the pass's persistent scratch under a tiny mutex (one lock per chunk;
    // the sequential commit below runs after every worker finished, and the
    // chunk vectors keep their capacities across frames).
    std::mutex publishMutex;
    std::vector<std::vector<RcCausticDeposit>> &chunkDeposits = state.scratchCausticChunks;
    state.scratchCausticChunksUsed = 0;
    std::atomic<std::uint32_t> depositsThisFrame{0};

    const std::uint32_t maxSegments = settings.maxTransmissionSegments;
    const float footprintMin = std::max(settings.causticsFootprintMinM, 1.0e-3f);
    const float footprintMax = std::max(settings.causticsFootprintMaxM, footprintMin + 1.0e-3f);

    parallelRange(scheduler, sources.size(), 1,
        [&](std::size_t begin, std::size_t end)
        {
            for (std::size_t sourceIndex = begin; sourceIndex < end; ++sourceIndex)
            {
                const RcEmissionSource &source = sources[sourceIndex];
                const std::uint32_t photons = sourcePhotons[sourceIndex];
                glm::vec3 fluxPerPhoton(0.0f);
                // The emission cell one photon covers: its side drives the
                // differential offset (the auxiliary rays trace the cell's
                // corners, so their landing parallelogram IS the cell's image
                // under the transport) and the flux normalization.
                float cellArea = 0.0f;
                if (source.kind == RcEmissionSource::Kind::Beam)
                {
                    fluxPerPhoton = beamFluxPerPhoton(source, photons);
                    cellArea     = 4.0f * source.halfExtentU * source.halfExtentV / std::max(photons, 1u);
                }
                else
                {
                    fluxPerPhoton = coneFluxPerPhoton(source, photons);
                    cellArea     = 2.0f * kPi * (1.0f - source.cosMax) / std::max(photons, 1u); // solid-angle cell
                }
                if (photons == 0 || glm::dot(fluxPerPhoton, fluxPerPhoton) <= 1.0e-12f)
                {
                    continue;
                }
                const float differential = std::max(std::sqrt(cellArea), 1.0e-4f);
                thread_local std::vector<RcCausticDeposit> staging;
                staging.clear();
                for (std::uint32_t photon = 0; photon < photons; ++photon)
                {
                    std::uint64_t seed = hashSeed(state.frameIndex * 0x9E3779B97F4A7C15ull
                        + (static_cast<std::uint64_t>(sourceIndex) << 32) + photon);
                    glm::vec3 origin(0.0f);
                    glm::vec3 direction(0.0f, 0.0f, 1.0f);
                    glm::vec3 axisU(1.0f, 0.0f, 0.0f);
                    glm::vec3 axisV(0.0f, 1.0f, 0.0f);
                    if (source.kind == RcEmissionSource::Kind::Beam)
                    {
                        const float u = randomFloat(seed);
                        const float v = randomFloat(seed);
                        origin    = source.origin + source.axisU * ((u - 0.5f) * 2.0f * source.halfExtentU)
                            + source.axisV * ((v - 0.5f) * 2.0f * source.halfExtentV);
                        direction = source.direction;
                        axisU     = source.axisU;
                        axisV     = source.axisV;
                    }
                    else
                    {
                        direction = sampleCone(glm::normalize(source.direction - source.origin), source.cosMax,
                            randomFloat(seed), randomFloat(seed));
                        origin = source.origin + direction * state.settings.traceBias;
                        emissionAxesOf(direction, axisU, axisV);
                    }
                    // The center chain and its two differentials: the
                    // auxiliary rays refract independently, so their landing
                    // parallelogram is the emission cell's image under the
                    // transport. Beams and emissive texels offset the
                    // emission POSITION along their surface axes; cone
                    // sources have a point origin and offset the emission
                    // DIRECTION (the angular cell) instead.
                    const PhotonLanding center = tracePhotonChain(state, origin, direction, fluxPerPhoton, maxSegments);
                    if (!center.hit)
                    {
                        continue;
                    }
                    PhotonLanding landingU;
                    PhotonLanding landingV;
                    if (source.kind == RcEmissionSource::Kind::Cone)
                    {
                        landingU = tracePhotonChain(state, origin,
                            rotateAbout(direction, axisU, differential), fluxPerPhoton, maxSegments);
                        landingV = tracePhotonChain(state, origin,
                            rotateAbout(direction, axisV, differential), fluxPerPhoton, maxSegments);
                    }
                    else
                    {
                        landingU = tracePhotonChain(
                            state, origin + axisU * differential, direction, fluxPerPhoton, maxSegments);
                        landingV = tracePhotonChain(
                            state, origin + axisV * differential, direction, fluxPerPhoton, maxSegments);
                    }
                    // Footprint: the parallelogram the differential landings
                    // span - the emission cell's image, so the focus factor
                    // falls out of its area. Divergent auxiliary chains
                    // (edges, total-internal-reflection disagreement) fall
                    // back to the ceiling radius: a conservative blur, never
                    // an energy spike.
                    float footprintArea = std::numeric_limits<float>::max();
                    if (landingU.hit && landingV.hit && landingU.surfaceIndex == center.surfaceIndex
                        && landingV.surfaceIndex == center.surfaceIndex)
                    {
                        const glm::vec3 deltaU = landingU.localPosition - center.localPosition;
                        const glm::vec3 deltaV = landingV.localPosition - center.localPosition;
                        const float     area = glm::length(glm::cross(deltaU, deltaV));
                        if (std::isfinite(area) && area > 1.0e-12f)
                        {
                            footprintArea = area;
                        }
                    }
                    const float footprintRadius = glm::clamp(
                        std::sqrt(footprintArea * (1.0f / kPi)), footprintMin, footprintMax);
                    depositPhoton(state, center, footprintRadius, center.flux, staging);
                }
                if (!staging.empty())
                {
                    depositsThisFrame.fetch_add(static_cast<std::uint32_t>(staging.size()),
                        std::memory_order_relaxed);
                    std::lock_guard<std::mutex> lock(publishMutex);
                    // One reused chunk slot per publishing worker; the inner
                    // vector keeps its capacity across frames.
                    const std::size_t slot = state.scratchCausticChunksUsed++;
                    if (slot == chunkDeposits.size())
                    {
                        chunkDeposits.emplace_back();
                    }
                    chunkDeposits[slot].assign(staging.begin(), staging.end());
                }
            }
        });

    // ---- emissive-texel photons (a rotating stratum over the emitters) -------
    // Emission lives on the emissive surfaces' card texels: each photon of
    // the stratum leaves a sampled texel toward a transmitter's bounds
    // (within the texel's emitting hemisphere), carrying the texel's
    // Lambertian emission into the transmitter's cone, scaled by the share
    // of the emitter area the frame's stratum covers (an unbiased estimate
    // of the full emission).
    if (settings.causticsEmissiveSources && !transmitters.empty())
    {
        // Emissive cards (surfaces with emission and captured cards).
        if (state.scratchCausticEmissiveCards.empty() || state.causticEmissiveCardsDirty)
        {
            state.scratchCausticEmissiveCards.clear();
            for (std::uint32_t flatCard = 0; flatCard < state.cardRefs.size(); ++flatCard)
            {
                const RcSurface &surface = state.cardSurface(flatCard);
                if (!surface.excluded && glm::dot(surface.emissive, surface.emissive) > 1.0e-12f)
                {
                    state.scratchCausticEmissiveCards.push_back(flatCard);
                }
            }
            state.causticEmissiveCardsDirty = false;
        }
        // The emissive share of the budget is what the beam/cone split left.
        std::uint32_t spentPhotons = 0;
        for (std::size_t index = 0; index < sources.size(); ++index)
        {
            spentPhotons += sourcePhotons[index];
        }
        const std::uint32_t emissivePhotons = photonBudget - std::min(spentPhotons, photonBudget);
        if (emissivePhotons > 0 && !state.scratchCausticEmissiveCards.empty())
        {
            // Cumulative plane-texel prefix over the emissive cards: each
            // photon resolves its stratum cursor to an emitter card through
            // a binary search over it instead of walking the card list per
            // photon.
            std::vector<std::uint64_t> &emissivePrefix = state.scratchCausticEmissivePrefix;
            emissivePrefix.clear();
            emissivePrefix.push_back(0);
            for (const std::uint32_t flatCard : state.scratchCausticEmissiveCards)
            {
                emissivePrefix.push_back(emissivePrefix.back() + state.card(flatCard).planeTexels());
            }
            const std::uint64_t emissiveTexels = emissivePrefix.back();
            if (emissiveTexels > 0)
            {
                parallelRange(scheduler, emissivePhotons, 64,
                    [&](std::size_t begin, std::size_t end)
                    {
                        thread_local std::vector<RcCausticDeposit> staging;
                        staging.clear();
                        for (std::size_t photon = begin; photon < end; ++photon)
                        {
                            // Rotating stratum: photon ordinal + the frame's
                            // stride covers the emitter area over frames.
                            const std::uint64_t ordinal = state.frameIndex * emissivePhotons + photon;
                            const std::uint64_t texelCursor = ordinal % emissiveTexels;
                            // The emitter card whose texel range holds the
                            // cursor: the first prefix entry above it.
                            const std::size_t cardSlot = static_cast<std::size_t>(
                                std::upper_bound(emissivePrefix.begin(), emissivePrefix.end(), texelCursor)
                                - emissivePrefix.begin()) - 1u;
                            const std::uint32_t flatCard = state.scratchCausticEmissiveCards[cardSlot];
                            const RcCard &card = state.card(flatCard);
                            const RcSurface &emitter = state.cardSurface(flatCard);
                            const std::uint64_t cardTexel = texelCursor - emissivePrefix[cardSlot];
                            const std::uint32_t texelX = static_cast<std::uint32_t>(cardTexel % card.texelWidth);
                            const std::uint32_t texelY = static_cast<std::uint32_t>(cardTexel / card.texelWidth);
                            std::uint64_t seed = hashSeed(0xD1B54A32D192ED03ull + ordinal * 0x9E3779B1ull);
                            // Only the card's front-most layer emits (a
                            // captured back layer belongs to geometry the
                            // card also sees through).
                            const std::size_t texel = static_cast<std::size_t>(texelY) * card.texelWidth + texelX;
                            if (card.depthTexels[texel] >= invalidCardDepth)
                            {
                                continue; // not captured (or empty) texel
                            }
                            // The transmitter this photon aims at (rotating).
                            const std::uint32_t transmitterIndex
                                = static_cast<std::uint32_t>(ordinal % transmitters.size());
                            const RcSurface &target = state.registry.surfaces[transmitters[transmitterIndex]];
                            const glm::vec3 targetCenter = 0.5f * (target.worldMax + target.worldMin);
                            const float targetRadius = 0.5f * glm::length(target.worldMax - target.worldMin);
                            // Emitter texel in world space.
                            const glm::vec3 localPosition = cardTexelLocalPositionXY(card, texelX, texelY, texel);
                            const glm::vec3 position = emitter.localIsWorld
                                ? localPosition
                                : emitter.linear * localPosition + emitter.translation;
                            const glm::vec3 normal = emitter.localIsWorld
                                ? card.normal[texel]
                                : glm::normalize(emitter.normalMatrix * card.normal[texel]);
                            const float distance = std::max(glm::length(targetCenter - position), 1.0e-3f);
                            // Circumscribing cone (half-angle atan(r/d), so
                            // cosMax = distance / hypot): the emission the
                            // stratum carries into this solid angle reaches
                            // the transmitter instead of spending the budget
                            // on the empty space around it.
                            const float cosMax = distance / std::sqrt(distance * distance + targetRadius * targetRadius);
                            const glm::vec3 targetAxis = glm::normalize(targetCenter - position);
                            const glm::vec3 direction = sampleCone(targetAxis, cosMax, randomFloat(seed), randomFloat(seed));
                            const float cosine = glm::dot(direction, normal);
                            if (cosine <= 0.0f)
                            {
                                continue; // below the emitter's horizon: no emission
                            }
                            // Texel world area (Lambertian emission scaling).
                            const std::uint32_t cardAxis = card.axisIndex;
                            const float pitchU = card.width / std::max(static_cast<float>(card.texelWidth), 1.0f);
                            const float pitchV = card.height / std::max(static_cast<float>(card.texelHeight), 1.0f);
                            const float scaleU = std::max(emitter.axisScale[(cardAxis + 1u) % 3u], 1.0e-6f);
                            const float scaleV = std::max(emitter.axisScale[(cardAxis + 2u) % 3u], 1.0e-6f);
                            const float texelArea = pitchU * scaleU * pitchV * scaleV;
                            const float solidAngle = 2.0f * kPi * (1.0f - cosMax);
                            // The photon represents emissiveTexels /
                            // emissivePhotons texels of the emitter area (the
                            // stratum's share), so its flux is one texel's
                            // emission scaled by that share; the emission cell
                            // it covers (texel area x share) drives the
                            // differential offset below.
                            const float share = static_cast<float>(emissiveTexels) / static_cast<float>(emissivePhotons);
                            const glm::vec3 flux = emitter.emissive * (texelArea * cosine * solidAngle) * share;
                            const float cellArea = texelArea * share;
                            const float differential = std::max(std::sqrt(cellArea), 1.0e-4f);
                            const PhotonLanding center
                                = tracePhotonChain(state, position + normal * state.settings.traceBias, direction,
                                    flux, maxSegments);
                            if (!center.hit)
                            {
                                continue;
                            }
                            // The differential offsets live on the emitter
                            // texel's card axes (the emission plane), in world
                            // space through the emitter's transform.
                            const glm::vec3 axisU = emitter.localIsWorld
                                ? card.axisU
                                : emitter.linear * card.axisU;
                            const glm::vec3 axisV = emitter.localIsWorld
                                ? card.axisV
                                : emitter.linear * card.axisV;
                            const PhotonLanding landingU = tracePhotonChain(
                                state, position + axisU * differential, direction, flux, maxSegments);
                            const PhotonLanding landingV = tracePhotonChain(
                                state, position + axisV * differential, direction, flux, maxSegments);
                            float footprintArea = std::numeric_limits<float>::max();
                            if (landingU.hit && landingV.hit && landingU.surfaceIndex == center.surfaceIndex
                                && landingV.surfaceIndex == center.surfaceIndex)
                            {
                                const glm::vec3 deltaU = landingU.localPosition - center.localPosition;
                                const glm::vec3 deltaV = landingV.localPosition - center.localPosition;
                                const float     area = glm::length(glm::cross(deltaU, deltaV));
                                if (std::isfinite(area) && area > 1.0e-12f)
                                {
                                    footprintArea = area;
                                }
                            }
                            const float footprintRadius = glm::clamp(
                                std::sqrt(footprintArea * (1.0f / kPi)), footprintMin, footprintMax);
                            depositPhoton(state, center, footprintRadius, center.flux, staging);
                        }
                        if (!staging.empty())
                        {
                            depositsThisFrame.fetch_add(static_cast<std::uint32_t>(staging.size()),
                                std::memory_order_relaxed);
                            std::lock_guard<std::mutex> lock(publishMutex);
                            // One reused chunk slot per publishing worker, like
                            // the source batches above.
                            const std::size_t slot = state.scratchCausticChunksUsed++;
                            if (slot == chunkDeposits.size())
                            {
                                chunkDeposits.emplace_back();
                            }
                            chunkDeposits[slot].assign(staging.begin(), staging.end());
                        }
                    });
            }
        }
    }

    // ---- commit: blend the frame estimate into the caustic state ------------
    // The frame estimate of a touched texel is the staged deposit sum (an
    // unbiased draw of that texel's caustic irradiance; a frame with no
    // deposit is a zero draw). The blend carries the temporal history with
    // a first-deposit ramp; the decay pass then pulls the whole field toward
    // the current estimate (zero where nothing landed) so a caustic whose
    // source moved away fades instead of ghosting.
    // The staging buffer is zero outside the commit section (every touched
    // entry is cleared again below), and rebuilt card sets re-zero it.
    if (state.scratchCausticFrame.size() != state.totalCardTexels)
    {
        state.scratchCausticFrame.assign(state.totalCardTexels, glm::vec3(0.0f));
    }
    const std::uint32_t deposits = depositsThisFrame.load(std::memory_order_relaxed);
    const float history = std::clamp(settings.causticsTemporalBlend, 0.0f, 0.99f);
    if (deposits > 0)
    {
        state.causticsDecayFrames = settings.causticsDecayFrames; // keep the decay pass alive
    }
    if (deposits == 0 && state.causticsDecayFrames == 0)
    {
        return; // converged to nothing and no new deposits: fully idle
    }
    // A zero configured decay commits the frame's deposits without a fade
    // (the documented decay_frames = 0 contract): the countdown guard keeps
    // that mode from wrapping the counter, and the commit below still runs.
    if (state.causticsDecayFrames > 0)
    {
        --state.causticsDecayFrames;
    }

    // Stage the deposits per flat texel (the chunk lists overlap). Only the
    // chunks the frame's workers filled are read - the scratch's tail slots
    // may still hold a previous, longer frame's data.
    state.scratchCausticTouched.clear();
    for (std::size_t chunkIndex = 0; chunkIndex < state.scratchCausticChunksUsed; ++chunkIndex)
    {
        for (const RcCausticDeposit &deposit : chunkDeposits[chunkIndex])
        {
            if (deposit.texel < state.totalCardTexels)
            {
                state.scratchCausticFrame[deposit.texel] += deposit.irradiance;
                state.scratchCausticTouched.push_back(deposit.texel);
            }
        }
    }
    std::sort(state.scratchCausticTouched.begin(), state.scratchCausticTouched.end());
    state.scratchCausticTouched.erase(
        std::unique(state.scratchCausticTouched.begin(), state.scratchCausticTouched.end()),
        state.scratchCausticTouched.end());

    // Blend the touched texels, then decay + re-derive the cached radiance of
    // every texel in one pass over the cards (the arrays are small compared
    // with the photon budget; the pass also clears the staging). The touched
    // list is sorted, and the flat texel walk is sorted too, so a single
    // cursor replaces the per-texel search.
    const float inversePi = 1.0f / kPi;
    std::size_t touchedCursor = 0;
    // Receiver flags recomputed by the walk below: a surface whose cards
    // hold any caustic state this frame is a receiver the gather samples.
    for (RcSurface &surface : state.registry.surfaces)
    {
        surface.causticReceiver = false;
    }
    for (std::uint32_t flatCard = 0; flatCard < state.cardRefs.size(); ++flatCard)
    {
        const RcCardRef reference = state.cardRefs[flatCard];
        RcCard &card = state.registry.surfaces[reference.surface].cards[reference.card];
        const std::uint64_t texelBase = state.cardTexelBase(flatCard);
        const std::size_t texelCount = card.totalTexels();
        for (std::size_t texel = 0; texel < texelCount; ++texel)
        {
            const std::uint64_t flatTexel = texelBase + texel;
            while (touchedCursor < state.scratchCausticTouched.size()
                && state.scratchCausticTouched[touchedCursor] < flatTexel)
            {
                ++touchedCursor;
            }
            glm::vec3 estimate = card.causticIrradiance[texel];
            const bool touched = touchedCursor < state.scratchCausticTouched.size()
                && state.scratchCausticTouched[touchedCursor] == flatTexel;
            if (touched)
            {
                const std::uint32_t seen = std::min<std::uint32_t>(card.causticSamples[texel] + 1u, 255u);
                card.causticSamples[texel] = static_cast<std::uint8_t>(seen);
                // History weight of the previous estimate, the documented ramp:
                // the first deposit lands whole (weight 0), then the weight
                // rises toward the configured blend - the same
                // min(1 - 1/seen, history) rule the indirect pass applies to
                // its history (max(1/seen, 1 - history) on the fresh side).
                estimate = glm::mix(state.scratchCausticFrame[flatTexel], estimate,
                    std::min(1.0f - 1.0f / static_cast<float>(seen), history));
            }
            else
            {
                estimate *= history;
            }
            card.causticIrradiance[texel] = estimate;
            card.causticRadiance[texel] = card.albedo[texel] * (inversePi * estimate);
            if (glm::dot(card.causticRadiance[texel], card.causticRadiance[texel]) > 1.0e-12f)
            {
                state.registry.surfaces[reference.surface].causticReceiver = true;
            }
        }
    }
    // Clear the staging (the touched list carries the entries; the frame
    // buffer is zeroed by the next frame's writes only where it deposited).
    for (const std::uint64_t flatTexel : state.scratchCausticTouched)
    {
        state.scratchCausticFrame[flatTexel] = glm::vec3(0.0f);
    }
    // The commit walk changed caustic state (deposits and/or decay), so the
    // read snapshot republishes with this frame's evaluate; a frame whose
    // pass returned before the commit left the state untouched and the
    // published snapshot stands.
    state.causticsSnapshotDirty = true;
}

// The card-texel caustic read shared by the live-state sampler (the debug
// views run inside evaluate) and the published caustics snapshot sampler
// (sampleCausticsIrradiance): transform the query into the surface's local
// space, walk the cards whose axis faces the query normal, gate by depth
// layer, and bilinear-weight the caustic irradiance. Works over both card
// storage types (RcCard and the snapshot's RcCausticCardSnapshot carry the
// same field names).
template <typename Card>
bool sampleCausticsCardsIrradiance(const glm::mat4 &inverseTransform, const glm::mat3 &linear,
    const glm::vec3 &axisScale, const std::vector<Card> &cards, float texelDepthTolerance,
    const glm::vec3 &position, const glm::vec3 &normal, glm::vec3 &outIrradiance)
{
    outIrradiance = glm::vec3(0.0f);
    if (cards.empty())
    {
        return false;
    }
    const glm::vec3 local = glm::vec3(inverseTransform * glm::vec4(position, 1.0f));
    const glm::vec3 localNormal = glm::normalize(glm::transpose(linear) * normal);
    float weightSum = 0.0f;
    glm::vec3 sum(0.0f);
    for (const Card &card : cards)
    {
        const std::uint32_t axis = card.axisIndex;
        const float        wSign = card.axisW[axis];
        const float alignment = localNormal[axis] * wSign;
        if (alignment <= 0.15f)
        {
            continue;
        }
        const glm::vec3 relative = local - card.origin;
        const float u = relative[(axis + 1u) % 3u] / std::max(card.width, 1.0e-9f);
        const float v = relative[(axis + 2u) % 3u] / std::max(card.height, 1.0e-9f);
        constexpr float margin = 0.5f + 1.0e-3f;
        if (u < -margin || u > margin || v < -margin || v > margin)
        {
            continue;
        }
        const float queryDepth = -relative[axis] * wSign;
        if (queryDepth < -2.0f * card.nearBias || queryDepth > card.depth)
        {
            continue;
        }
        const float worldScale = std::max(axisScale[card.axisIndex], 1.0e-6f);
        const float texelX = (u + 0.5f) * static_cast<float>(card.texelWidth) - 0.5f;
        const float texelY = (v + 0.5f) * static_cast<float>(card.texelHeight) - 0.5f;
        const float fx0 = std::floor(texelX);
        const float fy0 = std::floor(texelY);
        const float fx  = texelX - fx0;
        const float fy  = texelY - fy0;
        const std::int32_t x0 = static_cast<std::int32_t>(fx0);
        const std::int32_t y0 = static_cast<std::int32_t>(fy0);
        const std::size_t plane = card.planeTexels();
        for (std::uint32_t dy = 0; dy < 2; ++dy)
        {
            for (std::uint32_t dx = 0; dx < 2; ++dx)
            {
                const float bilinear = (dx != 0 ? fx : 1.0f - fx) * (dy != 0 ? fy : 1.0f - fy);
                if (bilinear <= 0.0f)
                {
                    continue;
                }
                const std::int32_t x = std::clamp(x0 + static_cast<std::int32_t>(dx), 0,
                    static_cast<std::int32_t>(card.texelWidth) - 1);
                const std::int32_t y = std::clamp(y0 + static_cast<std::int32_t>(dy), 0,
                    static_cast<std::int32_t>(card.texelHeight) - 1);
                const std::size_t xy = static_cast<std::size_t>(y) * card.texelWidth + x;
                for (std::uint32_t layer = 0; layer < card.layers; ++layer)
                {
                    const std::size_t texel = layer * plane + xy;
                    const float stored = card.depthTexels[texel];
                    if (stored >= invalidCardDepth)
                    {
                        break;
                    }
                    const float worldTolerance = texelDepthTolerance + 0.1f * stored * worldScale;
                    if (std::fabs(stored - queryDepth) * worldScale > worldTolerance)
                    {
                        continue;
                    }
                    const float weight = alignment * bilinear;
                    sum += card.causticIrradiance[texel] * weight;
                    weightSum += weight;
                }
            }
        }
    }
    if (weightSum <= 1.0e-6f)
    {
        return false;
    }
    outIrradiance = sum / weightSum;
    return true;
}

bool sampleSurfaceCausticsIrradiance(
    const RcPipelineState &state, std::uint32_t surfaceIndex, const glm::vec3 &position, const glm::vec3 &normal,
    glm::vec3 &outIrradiance)
{
    outIrradiance = glm::vec3(0.0f);
    if (surfaceIndex >= state.registry.surfaces.size())
    {
        return false;
    }
    const RcSurface &surface = state.registry.surfaces[surfaceIndex];
    if (surface.cards.empty())
    {
        return false;
    }
    return sampleCausticsCardsIrradiance(surface.inverseTransform,
        surface.linear,
        surface.axisScale,
        surface.cards,
        state.settings.texelDepthTolerance,
        position,
        normal,
        outIrradiance);
}

void buildCausticsSnapshot(const RcPipelineState &state, RcCausticsSnapshot &snapshot)
{
    snapshot.receivers.clear();
    snapshot.texelDepthTolerance = state.settings.texelDepthTolerance;
    for (const RcSurface &surface : state.registry.surfaces)
    {
        if (!surface.causticReceiver || surface.opacity < 1.0f || surface.cards.empty())
        {
            continue;
        }
        RcCausticSurfaceSnapshot receiver;
        receiver.inverseTransform = surface.inverseTransform;
        receiver.linear           = surface.linear;
        receiver.axisScale        = surface.axisScale;
        receiver.worldMin         = surface.worldMin;
        receiver.worldMax         = surface.worldMax;
        receiver.cards.reserve(surface.cards.size());
        for (const RcCard &card : surface.cards)
        {
            RcCausticCardSnapshot cardSnapshot;
            cardSnapshot.origin      = card.origin;
            cardSnapshot.axisW       = card.axisW;
            cardSnapshot.width       = card.width;
            cardSnapshot.height      = card.height;
            cardSnapshot.depth       = card.depth;
            cardSnapshot.nearBias    = card.nearBias;
            cardSnapshot.axisIndex   = card.axisIndex;
            cardSnapshot.texelWidth  = card.texelWidth;
            cardSnapshot.texelHeight = card.texelHeight;
            cardSnapshot.layers      = card.layers;
            cardSnapshot.depthTexels = card.depthTexels;
            cardSnapshot.causticIrradiance = card.causticIrradiance;
            receiver.cards.push_back(std::move(cardSnapshot));
        }
        snapshot.receivers.push_back(std::move(receiver));
    }
}

bool sampleCausticsSurfaceIrradiance(
    const RcCausticSurfaceSnapshot &surface, float texelDepthTolerance, const glm::vec3 &position,
    const glm::vec3 &normal, glm::vec3 &outIrradiance)
{
    return sampleCausticsCardsIrradiance(surface.inverseTransform,
        surface.linear,
        surface.axisScale,
        surface.cards,
        texelDepthTolerance,
        position,
        normal,
        outIrradiance);
}

} // namespace radiance_cache
} // namespace engine
