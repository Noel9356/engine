// Draw-ordering helpers shared by the capability layer and consumers.
//
// Materials are compared field-by-field (bit-cast floats so NaN/-0 order is
// total) so equal materials sort adjacently and drawMeshes can batch runs of
// same mesh + same material commands into instanced draws.

#pragma once

#include <engine/renderer/capabilities.hpp>
#include <engine/renderer/material.hpp>

#include <algorithm>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <span>

namespace engine::renderer
{

static_assert(sizeof(float) == sizeof(std::uint32_t), "render material ordering requires 32-bit float values");

// Three-way compare of two materials over every MeshMaterial field, in
// declaration order. Floats are compared via bit_cast so the ordering is a
// strict total order even for NaN or negative zero; this is what makes the
// equality checks in the batcher stable.
inline int compareRenderMaterialValues(const MeshMaterial &lhs, const MeshMaterial &rhs) noexcept
{
    const auto compareInteger = [](auto left, auto right) noexcept { return left < right ? -1 : left > right ? 1 : 0; };
    const auto compareFloat   = [&compareInteger](float left, float right) noexcept
    { return compareInteger(std::bit_cast<std::uint32_t>(left), std::bit_cast<std::uint32_t>(right)); };
    const auto compareFloatArray = [&compareFloat](const float *left, const float *right, std::size_t count) noexcept
    {
        for (std::size_t index = 0; index < count; ++index)
        {
            const int result = compareFloat(left[index], right[index]);
            if (result != 0)
                return result;
        }
        return 0;
    };

    int result = compareFloatArray(lhs.baseColor, rhs.baseColor, 3);
    if (result != 0)
        return result;
    if ((result = compareInteger(lhs.baseColorTexture, rhs.baseColorTexture)) != 0)
        return result;
    if ((result = compareFloat(lhs.metallicFactor, rhs.metallicFactor)) != 0)
        return result;
    if ((result = compareFloat(lhs.roughnessFactor, rhs.roughnessFactor)) != 0)
        return result;
    if ((result = compareInteger(lhs.metallicRoughnessTexture, rhs.metallicRoughnessTexture)) != 0)
        return result;
    if ((result = compareInteger(lhs.normalTexture, rhs.normalTexture)) != 0)
        return result;
    if ((result = compareFloat(lhs.normalScale, rhs.normalScale)) != 0)
        return result;
    if ((result = compareInteger(lhs.occlusionTexture, rhs.occlusionTexture)) != 0)
        return result;
    if ((result = compareFloat(lhs.occlusionStrength, rhs.occlusionStrength)) != 0)
        return result;
    if ((result = compareFloatArray(lhs.emissiveColor, rhs.emissiveColor, 3)) != 0)
        return result;
    if ((result = compareInteger(lhs.emissiveTexture, rhs.emissiveTexture)) != 0)
        return result;
    if ((result = compareInteger(lhs.unlit, rhs.unlit)) != 0)
        return result;
    if ((result = compareFloat(lhs.alphaCutoff, rhs.alphaCutoff)) != 0)
        return result;
    // Last: the depth-write flag, then the transmission pair. Equal
    // materials only batch together when they also agree on depth writes -
    // the two states bind different pipeline variants (and, in the
    // rasterizer, different depth-commit behavior) - and on opacity, whose
    // value decides the opaque-vs-transparent commit path of the draw.
    int depthResult = compareInteger(lhs.depthWrite, rhs.depthWrite);
    if (depthResult != 0)
        return depthResult;
    if ((result = compareFloat(lhs.opacity, rhs.opacity)) != 0)
        return result;
    if ((result = compareFloat(lhs.indexOfRefraction, rhs.indexOfRefraction)) != 0)
        return result;
    // The append-only material tail: sheen selects the cloth lobe blend,
    // doubleSided the two-sided pipeline variant and winding flip,
    // frontFaceWinding the per-triangle cull sign, the noise pair the
    // mottle pass, and the fog triple the aerial-perspective blend. Every
    // one of them changes the shaded output, so a run folded by the
    // batcher must agree on all of them (drawMeshInstances draws the
    // whole run with the FIRST command's material).
    if ((result = compareFloat(lhs.sheenFactor, rhs.sheenFactor)) != 0)
        return result;
    if ((result = compareInteger(lhs.doubleSided, rhs.doubleSided)) != 0)
        return result;
    if ((result = compareFloat(lhs.frontFaceWinding, rhs.frontFaceWinding)) != 0)
        return result;
    if ((result = compareFloat(lhs.noiseScaleMeters, rhs.noiseScaleMeters)) != 0)
        return result;
    if ((result = compareFloat(lhs.noiseStrength, rhs.noiseStrength)) != 0)
        return result;
    if ((result = compareFloatArray(lhs.fogColor, rhs.fogColor, 3)) != 0)
        return result;
    if ((result = compareFloat(lhs.fogScaleMeters, rhs.fogScaleMeters)) != 0)
        return result;
    if ((result = compareFloat(lhs.fogAsymptote, rhs.fogAsymptote)) != 0)
        return result;
    // The near-field relief overlay quintet continues the append-only tail:
    // the detail normal map and its tiling/fluence/strength parameters change
    // the shaded output exactly like the fields above them, so a run folded
    // by the batcher must agree on them too.
    if ((result = compareInteger(lhs.detailNormalTexture, rhs.detailNormalTexture)) != 0)
        return result;
    if ((result = compareFloat(lhs.detailUvScale, rhs.detailUvScale)) != 0)
        return result;
    if ((result = compareFloat(lhs.detailFadeStartMeters, rhs.detailFadeStartMeters)) != 0)
        return result;
    if ((result = compareFloat(lhs.detailFadeEndMeters, rhs.detailFadeEndMeters)) != 0)
        return result;
    if ((result = compareFloat(lhs.detailStrength, rhs.detailStrength)) != 0)
        return result;
    // The attenuating sun-shadow transmittance (a transparent draw's sheet
    // fraction): two sheets differing only in the fraction their casts
    // attenuate must not fold into one batch.
    return compareFloat(lhs.sunShadowTransmittance, rhs.sunShadowTransmittance);
}

// The material a draw uses when its MeshMaterial* is null (identity PBR).
inline const MeshMaterial &effectiveRenderMaterial(const MeshMaterial *material) noexcept
{
    static const MeshMaterial defaultMaterial{};
    return material != nullptr ? *material : defaultMaterial;
}

// Sort key layout. MaterialThenMesh groups state changes (best for batching);
// MeshThenMaterial groups geometry. Draw order within one key is not
// guaranteed.
enum class RenderDrawSortMode : std::uint8_t
{
    MeshThenMaterial,
    MaterialThenMesh
};

// FNV-1a over every input a sort depends on: command count, sort mode, each
// command's mesh handle and the full material value tuple - every field
// compareRenderMaterialValues orders by, including the trailing
// depth-write/opacity/index-of-refraction group, so two frames whose materials
// differ only in those fields still produce different signatures (the
// comparator orders by material values, not by pointer identity). Two
// consecutive frames with equal signatures produce the identical sort
// permutation, so callers can cache it and skip re-sorting.
inline std::uint64_t renderDrawCommandSortSignature(
    std::span<const RenderDrawCommand> commands, RenderDrawSortMode mode) noexcept
{
    std::uint64_t hash = 14695981039346656037ull;
    const auto    mix  = [&hash](std::uint64_t value)
    {
        hash ^= value;
        hash *= 1099511628211ull;
    };
    mix(static_cast<std::uint64_t>(commands.size()));
    mix(static_cast<std::uint64_t>(mode));
    const auto mixFloat = [&mix](float value)
    { mix(static_cast<std::uint64_t>(std::bit_cast<std::uint32_t>(value))); };
    for (const RenderDrawCommand &command : commands)
    {
        mix(static_cast<std::uint64_t>(command.mesh));
        const MeshMaterial &material = effectiveRenderMaterial(command.material);
        for (const float component : material.baseColor)
            mixFloat(component);
        mix(static_cast<std::uint64_t>(material.baseColorTexture));
        mixFloat(material.metallicFactor);
        mixFloat(material.roughnessFactor);
        mix(static_cast<std::uint64_t>(material.metallicRoughnessTexture));
        mix(static_cast<std::uint64_t>(material.normalTexture));
        mixFloat(material.normalScale);
        mix(static_cast<std::uint64_t>(material.occlusionTexture));
        mixFloat(material.occlusionStrength);
        for (const float component : material.emissiveColor)
            mixFloat(component);
        mix(static_cast<std::uint64_t>(material.emissiveTexture));
        mix(static_cast<std::uint64_t>(material.unlit));
        mixFloat(material.alphaCutoff);
        mix(static_cast<std::uint64_t>(material.depthWrite));
        mixFloat(material.opacity);
        mixFloat(material.indexOfRefraction);
        // The comparator's append-only tail (see compareRenderMaterialValues):
        // a frame whose materials differ only in these fields still sorts
        // differently, so the signature must cover them or the cached
        // permutation would be reused with a stale order.
        mixFloat(material.sheenFactor);
        mix(static_cast<std::uint64_t>(material.doubleSided));
        mixFloat(material.frontFaceWinding);
        mixFloat(material.noiseScaleMeters);
        mixFloat(material.noiseStrength);
        for (const float component : material.fogColor)
            mixFloat(component);
        mixFloat(material.fogScaleMeters);
        mixFloat(material.fogAsymptote);
        mix(static_cast<std::uint64_t>(material.detailNormalTexture));
        mixFloat(material.detailUvScale);
        mixFloat(material.detailFadeStartMeters);
        mixFloat(material.detailFadeEndMeters);
        mixFloat(material.detailStrength);
        mixFloat(material.sunShadowTransmittance);
    }
    return hash;
}

// Three-way compare of two draw commands' sort keys (mesh and material) in
// the requested mode. Materials go through effectiveRenderMaterial, so a null
// MeshMaterial* orders as the default material instead of dereferencing null;
// this matches drawMeshes, which draws null-material commands with the
// default material.
inline int compareRenderDrawCommandKeys(
    const RenderDrawCommand &lhs, const RenderDrawCommand &rhs, RenderDrawSortMode mode) noexcept
{
    const int meshCompare = lhs.mesh == rhs.mesh ? 0 : lhs.mesh < rhs.mesh ? -1 : 1;
    if (mode == RenderDrawSortMode::MeshThenMaterial)
    {
        if (meshCompare != 0)
            return meshCompare;
        return compareRenderMaterialValues(effectiveRenderMaterial(lhs.material), effectiveRenderMaterial(rhs.material));
    }
    const int materialCompare
        = compareRenderMaterialValues(effectiveRenderMaterial(lhs.material), effectiveRenderMaterial(rhs.material));
    if (materialCompare != 0)
        return materialCompare;
    return meshCompare;
}

// Sorts commands in place; null materials compare as the default material.
// Stability is not required because equal keys are interchangeable.
inline void sortRenderDrawCommands(
    std::span<RenderDrawCommand> commands, RenderDrawSortMode mode = RenderDrawSortMode::MaterialThenMesh)
{
    std::sort(commands.begin(),
        commands.end(),
        [&](const RenderDrawCommand &lhs, const RenderDrawCommand &rhs)
        { return compareRenderDrawCommandKeys(lhs, rhs, mode) < 0; });
}

// Builds the permutation that maps each sorted position to the index of the
// command that occupies it: sorts {sort key, original index} pairs directly
// instead of sorting a command copy and then reconstructing its origin with a
// nested search. Rebuilding the sort cache therefore costs O(n log n) rather
// than O(n^2) in the command count, which matters on the frames where the
// draw key set changes (streaming, spawns, material edits) - exactly the
// frames that land in the P99 tail. Ties fall back to the original index so
// the permutation is deterministic for duplicate keys and the cached gather
// reproduces the same order a fresh sort would have produced. The first
// commands.size() entries of outPermutation receive the result; a span
// smaller than the command count returns without touching it (the caller's
// stale contents stay stale - pass a span of at least commands.size()).
inline void sortRenderDrawCommandPermutation(std::span<const RenderDrawCommand> commands, RenderDrawSortMode mode,
    std::span<std::uint32_t> outPermutation) noexcept
{
    const std::size_t count = commands.size();
    if (count == 0 || outPermutation.size() < count)
        return;
    for (std::size_t index = 0; index < count; ++index)
        outPermutation[index] = static_cast<std::uint32_t>(index);
    const RenderDrawCommand *data = commands.data();
    std::sort(outPermutation.begin(),
        outPermutation.begin() + static_cast<std::ptrdiff_t>(count),
        [data, mode](std::uint32_t lhs, std::uint32_t rhs) noexcept
        {
            const int keyCompare = compareRenderDrawCommandKeys(data[lhs], data[rhs], mode);
            return keyCompare != 0 ? keyCompare < 0 : lhs < rhs;
        });
}

} // namespace engine::renderer

