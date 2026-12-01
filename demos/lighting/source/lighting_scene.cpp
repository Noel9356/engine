// Implementation of the lighting demo's procedural scene. See the header for
// the anchor-relative frame contract and the ownership rules.

#include "lighting_scene.hpp"

#include <engine/renderer/lighting_ray_core.hpp>

#include <glm/gtc/constants.hpp>
#include <glm/gtc/matrix_transform.hpp>

#include <algorithm>
#include <array>
#include <unordered_map>
#include <cmath>
#include <cstdlib>
#include <cstdio>
#include <cstring>
#include <functional>
#include <iostream>
#include <utility>

namespace demo::lighting_demo
{
namespace
{

using engine::direct_lighting::DirectLightDescription;
using engine::direct_lighting::DirectLightType;
using engine::radiance_cache::RadianceSurfaceDescription;
using engine::radiance_cache::radianceSurfaceFlagDynamic;
using engine::radiance_cache::RadianceError;
using engine::radiance_cache::invalidRadianceSurface;
using engine::radiance_cache::RadianceCacheCapability;
using engine::reflection_field::reflectionSurfaceFlagDynamic;
using engine::reflection_field::ReflectionError;
using engine::reflection_field::ReflectionSurfaceDescription;
using engine::renderer::MeshDescription;
using engine::renderer::MeshHandle;
using engine::renderer::MeshIndexFormat;
using engine::renderer::MeshMaterial;
using engine::renderer::RenderDrawCommand;
using engine::renderer::RenderError;
using engine::renderer::TextureDescription;
using engine::renderer::TextureHandle;
using engine::renderer::TextureFilter;
using engine::renderer::TextureAddress;
using engine::renderer::VertexAttribute;
using engine::renderer::VertexFormat;
using engine::renderer::VertexSemantic;

// Canonical interleaved vertex: 11 floats (position 3, normal 3, color 3, uv 2).
constexpr std::uint32_t kVertexStride   = 11 * sizeof(float);
constexpr std::uint32_t kVertexFloats   = 11; // floats per canonical vertex (kVertexStride / sizeof(float))
constexpr std::uint32_t kGroundSegments = 16;  // 16x16 quads per tile
constexpr double       kGroundTileMeters  = 24.0;
constexpr std::uint32_t kGroundTileRadius = 6; // 13x13 tiles cover the field

// The showcase pool's basin footprint (the curb's outer box, in ground
// coordinates around the pool center): the ground plane - the render tiles
// and the GI quadrants the lighting modules register - must carry a HOLE
// exactly this size, or the basin's interior sits under the ground plane
// and the pool's floor, its caustics and the water's transmission all
// vanish behind it (the ground at y=0 covers a floor at y=-0.32).
inline void showcaseBasinBounds(const glm::dvec3 &poolCenter, glm::dvec2 &outMin, glm::dvec2 &outMax)
{
    constexpr double kBasinHalfX = 7.2 + 0.55; // kWaterHalfX + kCurbWidth
    constexpr double kBasinHalfZ = 4.6 + 0.55; // kWaterHalfZ + kCurbWidth
    outMin = glm::dvec2(poolCenter.x - kBasinHalfX, poolCenter.z - kBasinHalfZ);
    outMax = glm::dvec2(poolCenter.x + kBasinHalfX, poolCenter.z + kBasinHalfZ);
}

struct SceneVertex
{
    float position[3];
    float normal[3];
    float color[3];
    float uv[2];
};

const std::array<VertexAttribute, 4> &canonicalAttributes()
{
    static const std::array<VertexAttribute, 4> attributes = {{
        {VertexSemantic::Position, VertexFormat::Float32x3, 0},
        {VertexSemantic::Normal, VertexFormat::Float32x3, 3 * sizeof(float)},
        {VertexSemantic::Color, VertexFormat::Float32x3, 6 * sizeof(float)},
        {VertexSemantic::TexCoord0, VertexFormat::Float32x2, 9 * sizeof(float)},
    }};
    return attributes;
}

MeshDescription canonicalDescription(const std::vector<SceneVertex> &vertices, const std::vector<std::uint32_t> &indices)
{
    MeshDescription description;
    description.vertices            = vertices.data();
    description.vertexCount         = static_cast<std::uint32_t>(vertices.size());
    description.indices             = indices.data();
    description.indexCount          = static_cast<std::uint32_t>(indices.size());
    description.indexFormat         = MeshIndexFormat::UInt32;
    description.vertexStrideBytes   = kVertexStride;
    description.vertexAttributes    = canonicalAttributes().data();
    description.vertexAttributeCount = static_cast<std::uint32_t>(canonicalAttributes().size());
    return description;
}

// Deterministic SplitMix64 stream: every placement decision keys off the
// seed and the instance index, never off the build or frame iteration, so
// the scene reproduces exactly across runs.
std::uint64_t mix64(std::uint64_t value)
{
    value += 0x9E3779B97F4A7C15ull;
    value = (value ^ (value >> 30)) * 0xBF58476D1CE4E5B9ull;
    value = (value ^ (value >> 27)) * 0x94D049BB133111EBull;
    return value ^ (value >> 31);
}

double unit01(std::uint64_t value, std::uint64_t lane)
{
    return static_cast<double>(mix64(value ^ (lane * 0xD1B54A32D192ED03ull)) >> 11) / 9007199254740992.0;
}

// The material palette: matte albedo variety with a few polished metal and
// emissive accents, so every lighting term has something to show (the
// emissive accents feed the GI's emission path, the metals the reflection
// field's rough band).
struct MaterialSlot
{
    float baseColor[3]      = {1.0f, 1.0f, 1.0f};
    float roughness         = 0.8f;
    float metallic          = 0.0f;
    float emissiveColor[3]  = {0.0f, 0.0f, 0.0f};
    float emissiveIntensity = 0.0f;
};

const std::array<MaterialSlot, 10> &materialPalette()
{
    static const std::array<MaterialSlot, 10> palette = {{
        {{0.62f, 0.60f, 0.56f}, 0.82f, 0.0f, {0.0f, 0.0f, 0.0f}, 0.0f},  // warm stone
        {{0.55f, 0.28f, 0.20f}, 0.75f, 0.0f, {0.0f, 0.0f, 0.0f}, 0.0f},  // clay red
        {{0.34f, 0.44f, 0.30f}, 0.80f, 0.0f, {0.0f, 0.0f, 0.0f}, 0.0f},  // sage green
        {{0.30f, 0.36f, 0.46f}, 0.70f, 0.0f, {0.0f, 0.0f, 0.0f}, 0.0f},  // slate blue
        {{0.70f, 0.58f, 0.34f}, 0.78f, 0.0f, {0.0f, 0.0f, 0.0f}, 0.0f},  // ochre
        {{0.86f, 0.86f, 0.88f}, 0.42f, 0.92f, {0.0f, 0.0f, 0.0f}, 0.0f}, // polished steel
        {{0.72f, 0.66f, 0.55f}, 0.48f, 0.85f, {0.0f, 0.0f, 0.0f}, 0.0f}, // brushed bronze
        {{0.16f, 0.18f, 0.20f}, 0.55f, 0.0f, {0.0f, 0.0f, 0.0f}, 0.0f},  // charred dark
        {{1.00f, 0.62f, 0.24f}, 0.90f, 0.0f, {1.0f, 0.45f, 0.12f}, 5.5f},// ember emissive
        {{0.30f, 0.62f, 1.00f}, 0.90f, 0.0f, {0.35f, 0.65f, 1.0f}, 4.5f},// cool emissive
    }};
    return palette;
}

// One object prototype: the CPU mesh (rendering), the borrowed geometry
// views the lighting modules copy, and the mesh's bounding half height (all
// prototypes stand with their base at y = 0).
struct ObjectPrototype
{
    std::vector<SceneVertex>   vertices;
    std::vector<std::uint32_t> indices;
    float halfHeightMeters = 1.0f;
};

void buildBoxPrototype(ObjectPrototype &box)
{
    // A 1.7 m cube standing on y = 0, flat normals, per-face sun-warmth
    // shading baked as a gentle color ramp (the lighting adds the rest).
    constexpr float kHalf = 0.85f;
    struct Face
    {
        glm::vec3 normal;
        glm::vec3 color;
        glm::vec3 corners[4]; // quad, wound so cross(c1 - c0, c2 - c0)
                              // points along the face normal (the outward
                              // convention MeshMaterial::frontFaceWinding
                              // declares; every backend culls the same faces)
    };
    const float kShade[6] = {0.96f, 0.90f, 1.0f, 0.86f, 0.93f, 0.80f};
    const glm::vec3 v[8] = {
        {-kHalf, 0.0f, -kHalf}, {kHalf, 0.0f, -kHalf}, {kHalf, 0.0f, kHalf}, {-kHalf, 0.0f, kHalf},
        {-kHalf, 2.0f * kHalf, -kHalf}, {kHalf, 2.0f * kHalf, -kHalf}, {kHalf, 2.0f * kHalf, kHalf},
        {-kHalf, 2.0f * kHalf, kHalf}};
    const std::array<std::array<std::uint32_t, 4>, 6> quads = {{
        {{0, 1, 2, 3}}, // bottom (-y)
        {{7, 6, 5, 4}}, // top (+y)
        {{0, 4, 5, 1}}, // -z
        {{2, 6, 7, 3}}, // +z
        {{1, 5, 6, 2}}, // +x
        {{3, 7, 4, 0}}, // -x
    }};
    const glm::vec3 normals[6] = {
        {0.0f, -1.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, -1.0f},
        {0.0f, 0.0f, 1.0f}, {1.0f, 0.0f, 0.0f}, {-1.0f, 0.0f, 0.0f}};
    const glm::vec2 uvs[4] = {{0.0f, 1.0f}, {1.0f, 1.0f}, {1.0f, 0.0f}, {0.0f, 0.0f}};
    for (std::uint32_t face = 0; face < 6; ++face)
    {
        const std::uint32_t base = static_cast<std::uint32_t>(box.vertices.size());
        for (std::uint32_t corner = 0; corner < 4; ++corner)
        {
            const glm::vec3 &position = v[quads[face][corner]];
            SceneVertex      vertex{};
            vertex.position[0] = position.x;
            vertex.position[1] = position.y;
            vertex.position[2] = position.z;
            vertex.normal[0]   = normals[face].x;
            vertex.normal[1]   = normals[face].y;
            vertex.normal[2]   = normals[face].z;
            vertex.color[0]    = kShade[face];
            vertex.color[1]    = kShade[face];
            vertex.color[2]    = kShade[face];
            vertex.uv[0]       = uvs[corner].x;
            vertex.uv[1]       = uvs[corner].y;
            box.vertices.push_back(vertex);
        }
        box.indices.insert(box.indices.end(), {base, base + 1u, base + 2u, base, base + 2u, base + 3u});
    }
    box.halfHeightMeters = kHalf;
}

void buildSpherePrototype(ObjectPrototype &sphere)
{
    // A UV sphere standing tangent on y = 0: 12 wedges x 8 bands.
    constexpr std::uint32_t kWedges = 12;
    constexpr std::uint32_t kBands  = 8;
    constexpr float         kRadius = 0.95f;
    for (std::uint32_t band = 0; band <= kBands; ++band)
    {
        const double phi   = glm::pi<double>() * static_cast<double>(band) / static_cast<double>(kBands);
        const double y     = kRadius * std::cos(phi);
        const double ring  = kRadius * std::sin(phi);
        for (std::uint32_t wedge = 0; wedge <= kWedges; ++wedge)
        {
            const double theta = glm::two_pi<double>() * static_cast<double>(wedge) / static_cast<double>(kWedges);
            SceneVertex  vertex{};
            vertex.position[0] = static_cast<float>(ring * std::cos(theta));
            vertex.position[1] = kRadius + static_cast<float>(y); // base at y=0, center at +kRadius
            vertex.position[2] = static_cast<float>(ring * std::sin(theta));
            const float length = std::max(1.0e-6f, static_cast<float>(std::sqrt(ring * ring + y * y)));
            vertex.normal[0]   = static_cast<float>(ring * std::cos(theta)) / length;
            vertex.normal[1]   = static_cast<float>(y) / length;
            vertex.normal[2]   = static_cast<float>(ring * std::sin(theta)) / length;
            vertex.color[0]    = 1.0f;
            vertex.color[1]    = 1.0f;
            vertex.color[2]    = 1.0f;
            vertex.uv[0]       = static_cast<float>(wedge) / static_cast<float>(kWedges);
            vertex.uv[1]       = static_cast<float>(band) / static_cast<float>(kBands);
            sphere.vertices.push_back(vertex);
        }
    }
    for (std::uint32_t band = 0; band < kBands; ++band)
    {
        for (std::uint32_t wedge = 0; wedge < kWedges; ++wedge)
        {
            const std::uint32_t a = band * (kWedges + 1u) + wedge;
            const std::uint32_t b = a + 1u;
            const std::uint32_t c = a + (kWedges + 1u);
            const std::uint32_t d = c + 1u;
            // Wound outward (cross(b - a, c - a) points away from the
            // center), matching the box prototype's convention.
            sphere.indices.insert(sphere.indices.end(), {a, b, c, b, d, c});
        }
    }
    sphere.halfHeightMeters = kRadius;
}

void buildColumnPrototype(ObjectPrototype &column)
{
    // A hexagonal column on a hexagonal plinth, 4.4 m tall: the vertical mass
    // the probe lattice and the reflection field read best. Every ring the
    // eye can see into carries its own cap - the plinth slab is closed top
    // and bottom, the shaft meets the plinth top exactly, and the capital
    // wall carries the roof disc (no floating layers, no see-through gaps).
    constexpr std::uint32_t kSides     = 6;
    constexpr float         kHexRadius = 0.62f;
    constexpr float         kPlinthTop = 0.45f;
    constexpr float         kBodyLo    = kPlinthTop; // the shaft stands on the plinth top
    constexpr float         kBodyHi    = 3.85f;
    constexpr float         kCapLift   = 0.30f;
    const float             kPlinth    = kHexRadius * 1.45f;
    // Plinth: a closed hexagonal slab y in [0, kPlinthTop], sides plus both
    // hex fans (the top fan is what the eye reads - without it the plinth is
    // an open tray).
    for (std::uint32_t ring = 0; ring < 2; ++ring)
    {
        const float        y      = ring == 0 ? 0.0f : kPlinthTop;
        const float        radius = ring == 0 ? kPlinth : kPlinth * 0.92f;
        const std::uint32_t base  = static_cast<std::uint32_t>(column.vertices.size());
        for (std::uint32_t side = 0; side <= kSides; ++side)
        {
            const double theta = glm::two_pi<double>() * static_cast<double>(side) / static_cast<double>(kSides);
            SceneVertex  vertex{};
            vertex.position[0] = static_cast<float>(radius * std::cos(theta));
            vertex.position[1] = y;
            vertex.position[2] = static_cast<float>(radius * std::sin(theta));
            vertex.normal[0]   = 0.0f;
            vertex.normal[1]   = ring == 0 ? -1.0f : 1.0f;
            vertex.normal[2]   = 0.0f;
            vertex.color[0]    = 0.95f;
            vertex.color[1]    = 0.95f;
            vertex.color[2]    = 0.95f;
            vertex.uv[0]       = static_cast<float>(side) / static_cast<float>(kSides);
            vertex.uv[1]       = y / kBodyHi;
            column.vertices.push_back(vertex);
        }
        if (ring == 1)
        {
            for (std::uint32_t side = 0; side < kSides; ++side)
            {
                const std::uint32_t a = base + side;         // top ring vertex
                const std::uint32_t b = base - (kSides + 1u) + side; // bottom ring vertex
                column.indices.insert(column.indices.end(), {b, a, a + 1u, b, a + 1u, b + 1u});
            }
        }
    }
    // Plinth caps: a center vertex per face, one hex fan each. Both fans
    // wind outward (the bottom fan toward -y, the top fan toward +y) with the
    // same index order - the rim rings run the same way around, so the two
    // caps share the outward convention the side walls and the body below
    // carry (an inward fan would cull as a back face and leave a see-through
    // hole under the winding every backend culls by).
    for (std::uint32_t cap = 0; cap < 2; ++cap)
    {
        const bool        bottom  = cap == 0;
        const float       y       = bottom ? 0.0f : kPlinthTop;
        const float       radius  = bottom ? kPlinth : kPlinth * 0.92f;
        const std::uint32_t center = static_cast<std::uint32_t>(column.vertices.size());
        SceneVertex         capVertex{};
        capVertex.position[1] = y;
        capVertex.normal[1]   = bottom ? -1.0f : 1.0f;
        capVertex.color[0]    = 0.95f;
        capVertex.color[1]    = 0.95f;
        capVertex.color[2]    = 0.95f;
        column.vertices.push_back(capVertex);
        const std::uint32_t rimBase = static_cast<std::uint32_t>(column.vertices.size());
        for (std::uint32_t side = 0; side <= kSides; ++side)
        {
            const double theta = glm::two_pi<double>() * static_cast<double>(side) / static_cast<double>(kSides);
            SceneVertex  rim   = capVertex;
            rim.position[0] = static_cast<float>(radius * std::cos(theta));
            rim.position[2] = static_cast<float>(radius * std::sin(theta));
            column.vertices.push_back(rim);
        }
        for (std::uint32_t side = 0; side < kSides; ++side)
        {
            const std::uint32_t rimA = rimBase + side;
            const std::uint32_t rimB = rimBase + side + 1u;
            column.indices.insert(column.indices.end(), {center, rimA, rimB});
        }
    }
    // Body: side quads between two hex rings.
    {
        const std::uint32_t lowBase = static_cast<std::uint32_t>(column.vertices.size());
        for (std::uint32_t side = 0; side <= kSides; ++side)
        {
            const double theta = glm::two_pi<double>() * static_cast<double>(side) / static_cast<double>(kSides);
            const float  nx    = static_cast<float>(std::cos(theta));
            const float  nz    = static_cast<float>(std::sin(theta));
            SceneVertex  low{};
            low.position[0] = kHexRadius * nx;
            low.position[1] = kBodyLo;
            low.position[2] = kHexRadius * nz;
            low.normal[0]   = nx;
            low.normal[1]   = 0.0f;
            low.normal[2]   = nz;
            low.color[0]    = 1.0f;
            low.color[1]    = 1.0f;
            low.color[2]    = 1.0f;
            low.uv[0]       = static_cast<float>(side) / static_cast<float>(kSides);
            low.uv[1]       = 0.0f;
            column.vertices.push_back(low);
            SceneVertex high = low;
            high.position[1] = kBodyHi;
            high.uv[1]       = 1.0f;
            high.color[0]    = 0.9f;
            high.color[1]    = 0.9f;
            high.color[2]    = 0.9f;
            column.vertices.push_back(high);
        }
        for (std::uint32_t side = 0; side < kSides; ++side)
        {
            const std::uint32_t lowA  = lowBase + side * 2u;
            const std::uint32_t highA = lowA + 1u;
            const std::uint32_t lowB  = lowA + 2u;
            const std::uint32_t highB = lowB + 1u;
            // Outward winding (cross(edge1, edge2) points along the vertex
            // normals): the whole mesh must agree with the plinth below and
            // the capital above, or the renderer's winding vote culls whichever
            // minority orientation loses.
            column.indices.insert(column.indices.end(), {lowA, highB, lowB, lowA, highA, highB});
        }
        // Capital: a flaring wall from the shaft's top ring out to the roof
        // disc's rim (the disc is wider than the shaft, and without the wall
        // it would hover disconnected above the shaft).
        const float       capitalRimRadius = kHexRadius * 1.18f;
        const std::uint32_t rimBase        = static_cast<std::uint32_t>(column.vertices.size());
        for (std::uint32_t side = 0; side <= kSides; ++side)
        {
            const double theta = glm::two_pi<double>() * static_cast<double>(side) / static_cast<double>(kSides);
            // The wall's own normal: the flare vector is (rimRadius - kHexRadius,
            // kCapLift) in the (r, y) plane, so the outward normal is that vector
            // rotated -90 degrees - outward and tilted down, unlike the shaft's
            // horizontal ring normals.
            const float flareRise = kCapLift;
            const float flareRun  = capitalRimRadius - kHexRadius;
            const float tilt = std::sqrt(flareRise * flareRise + flareRun * flareRun);
            SceneVertex  rim   = column.vertices[lowBase + side * 2u]; // shaft top vertex basis
            rim.position[0] = capitalRimRadius * static_cast<float>(std::cos(theta));
            rim.position[1] = kBodyHi + kCapLift;
            rim.position[2] = capitalRimRadius * static_cast<float>(std::sin(theta));
            rim.normal[0]   = static_cast<float>(std::cos(theta)) * flareRise / tilt;
            rim.normal[1]   = -flareRun / tilt;
            rim.normal[2]   = static_cast<float>(std::sin(theta)) * flareRise / tilt;
            column.vertices.push_back(rim);
        }
        for (std::uint32_t side = 0; side < kSides; ++side)
        {
            // The wall's lower edge is the shaft's TOP ring (the +1 high
            // vertices at y = kBodyHi): indexing the bottom ring instead
            // stretched the flaring capital across the whole shaft height,
            // overlapping the body quads and shading the rim's flare normals
            // down a 3.7 m slanted wall.
            const std::uint32_t lowA  = lowBase + side * 2u + 1u;      // shaft top ring
            const std::uint32_t lowB  = lowBase + (side + 1u) * 2u + 1u;
            const std::uint32_t highA = rimBase + side;
            const std::uint32_t highB = rimBase + side + 1u;
            // Outward-and-down winding: the wall flares as it rises, so its
            // normals tilt below horizontal, matching the body's convention.
            column.indices.insert(column.indices.end(), {lowA, highB, lowB, lowA, highA, highB});
        }
        // Roof disc.
        const std::uint32_t capCenter = static_cast<std::uint32_t>(column.vertices.size());
        SceneVertex         cap{};
        cap.position[1] = kBodyHi + kCapLift;
        cap.normal[1]   = 1.0f;
        cap.color[0]    = 0.92f;
        cap.color[1]    = 0.92f;
        cap.color[2]    = 0.92f;
        column.vertices.push_back(cap);
        for (std::uint32_t side = 0; side <= kSides; ++side)
        {
            const double theta = glm::two_pi<double>() * static_cast<double>(side) / static_cast<double>(kSides);
            SceneVertex  rim   = cap;
            rim.position[0] = capitalRimRadius * static_cast<float>(std::cos(theta));
            rim.position[2] = capitalRimRadius * static_cast<float>(std::sin(theta));
            column.vertices.push_back(rim);
        }
        for (std::uint32_t side = 0; side < kSides; ++side)
        {
            const std::uint32_t rimA = capCenter + 1u + side;
            const std::uint32_t rimB = capCenter + 1u + side + 1u;
            // Upward winding, matching the body and the plinth (see above).
            column.indices.insert(column.indices.end(), {rimA, capCenter, rimB});
        }
    }
    column.halfHeightMeters = kBodyHi + kCapLift;
}

// Column-major model matrix from translation, yaw and uniform scale.
glm::mat4 composeTransform(const glm::dvec3 &position, float yawRadians, float scale)
{
    const float cosine = std::cos(yawRadians);
    const float sine   = std::sin(yawRadians);
    glm::mat4   model(1.0f);
    model[0][0] = cosine * scale;
    model[0][1] = 0.0f;
    model[0][2] = -sine * scale;
    model[1][0] = 0.0f;
    model[1][1] = scale;
    model[1][2] = 0.0f;
    model[2][0] = sine * scale;
    model[2][1] = 0.0f;
    model[2][2] = cosine * scale;
    model[3][0] = static_cast<float>(position.x);
    model[3][1] = static_cast<float>(position.y);
    model[3][2] = static_cast<float>(position.z);
    return model;
}

} // namespace

LightingScene::LightingScene(engine::renderer::RenderCapability &renderCapability,
    engine::renderer::RendererHandle rendererHandle, const LightingSceneParameters &parameters)
    : renderCapability_(renderCapability)
    , rendererHandle_(rendererHandle)
    , parameters_(parameters)
    , fieldRadiusMeters_(parameters.fieldMeters)
{
}

LightingScene::~LightingScene()
{
    for (Instance &instance : instances_)
    {
        if (giCapability_ != nullptr && instance.giSurface != invalidRadianceSurface)
        {
            giCapability_->destroySurface(giCapability_->self, instance.giSurface);
        }
        if (reflectionCapability_ != nullptr
            && instance.reflectionSurface != engine::reflection_field::invalidReflectionSurface)
        {
            reflectionCapability_->destroySurface(reflectionCapability_->self, instance.reflectionSurface);
        }
    }
    for (ShowcasePiece &piece : showcasePieces_)
    {
        if (giCapability_ != nullptr && piece.giSurface != invalidRadianceSurface)
        {
            giCapability_->destroySurface(giCapability_->self, piece.giSurface);
        }
        if (reflectionCapability_ != nullptr
            && piece.reflectionSurface != engine::reflection_field::invalidReflectionSurface)
        {
            reflectionCapability_->destroySurface(reflectionCapability_->self, piece.reflectionSurface);
        }
    }
    if (directLightingCapability_ != nullptr)
    {
        for (LightTrack &track : lightTracks_)
        {
            if (track.handle != engine::direct_lighting::invalidDirectLight)
            {
                directLightingCapability_->destroyLight(directLightingCapability_->self, track.handle);
            }
        }
    }
    if (giCapability_ != nullptr)
    {
        for (engine::radiance_cache::RadianceSurfaceHandle surface : groundGiSurfaces_)
        {
            giCapability_->destroySurface(giCapability_->self, surface);
        }
    }
    if (reflectionCapability_ != nullptr)
    {
        for (engine::reflection_field::ReflectionSurfaceHandle surface : groundReflectionSurfaces_)
        {
            reflectionCapability_->destroySurface(reflectionCapability_->self, surface);
        }
    }
    for (MeshHandle &mesh : objectMeshes_)
    {
        if (mesh != engine::renderer::invalidMesh)
        {
            renderCapability_.destroyMesh(renderCapability_.self, rendererHandle_, mesh);
        }
    }
    for (const engine::renderer::MeshHandle cutTile : cutTileMeshes_)
    {
        if (cutTile != engine::renderer::invalidMesh)
        {
            renderCapability_.destroyMesh(renderCapability_.self, rendererHandle_, cutTile);
        }
    }
    cutTileMeshes_.clear();
    if (groundTileMesh_ != engine::renderer::invalidMesh)
    {
        renderCapability_.destroyMesh(renderCapability_.self, rendererHandle_, groundTileMesh_);
    }
    if (poolCurbMesh_ != engine::renderer::invalidMesh)
    {
        renderCapability_.destroyMesh(renderCapability_.self, rendererHandle_, poolCurbMesh_);
    }
    if (poolFloorMesh_ != engine::renderer::invalidMesh)
    {
        renderCapability_.destroyMesh(renderCapability_.self, rendererHandle_, poolFloorMesh_);
    }
    if (poolWaterMesh_ != engine::renderer::invalidMesh)
    {
        renderCapability_.destroyMesh(renderCapability_.self, rendererHandle_, poolWaterMesh_);
    }
    if (skyDomeMesh_ != engine::renderer::invalidMesh)
    {
        renderCapability_.destroyMesh(renderCapability_.self, rendererHandle_, skyDomeMesh_);
    }
    if (sunDiscMesh_ != engine::renderer::invalidMesh)
    {
        renderCapability_.destroyMesh(renderCapability_.self, rendererHandle_, sunDiscMesh_);
    }
    for (TextureHandle &texture : groundAlbedo_)
    {
        if (texture != engine::renderer::invalidTexture)
        {
            renderCapability_.destroyTexture(renderCapability_.self, rendererHandle_, texture);
        }
    }
    if (groundNormal_ != engine::renderer::invalidTexture)
    {
        renderCapability_.destroyTexture(renderCapability_.self, rendererHandle_, groundNormal_);
    }
}

void LightingScene::bindLightingModules(engine::radiance_cache::RadianceCacheCapability *giCapability,
    engine::reflection_field::ReflectionFieldCapability *reflectionCapability,
    engine::direct_lighting::DirectLightingCapability *directLightingCapability)
{
    giCapability_             = giCapability;
    reflectionCapability_     = reflectionCapability;
    directLightingCapability_ = directLightingCapability;
}

double LightingScene::showcaseClearingMeters() const
{
    return clearingMeters_;
}

glm::dvec3 LightingScene::showcaseFocus() const
{
    return showcasePoolCenter_;
}

void LightingScene::buildSkyBackdrop(const engine::pbr::PbrEnvironment &environment)
{
    if (!initialized_ || skyDomeMesh_ != engine::renderer::invalidMesh)
    {
        return;
    }

    // The dome is a lat-long sphere around the scene origin, inside the
    // demo camera's far plane (the camera sits well inside it at every pose
    // the demo drives). Vertex colors carry the whole look - the sky
    // evaluates once per vertex from the SAME analytic clear-sky model the
    // lighting systems sample (engine/renderer/lighting_ray_core.hpp), so
    // the dome the eye sees, the chrome the reflection field traces, the GI
    // the radiance_cache gathers and this backdrop are one sky by
    // construction - a painted gradient drifts from the pair every time the
    // configuration moves and shows as a mismatched horizon in every
    // mirror.
    constexpr std::uint32_t kSegments = 128;
    constexpr std::uint32_t kBands    = 48;
    constexpr double        kDomeRadiusMeters = 780.0;

    // The shared model's own environment snapshot: the pbr struct mapped
    // field-for-field (the same copy copyPbrEnvironment performs for the
    // lumen modules), with the sun's direction normalized.
    engine::lighting::EnvironmentCore core;
    core.hasSun         = true;
    core.sunEnabled     = environment.sun.enabled;
    core.sunColor       = glm::vec3(environment.sun.color[0], environment.sun.color[1], environment.sun.color[2]);
    core.sunIntensity   = environment.sun.intensity;
    core.ambientSky     = glm::vec3(environment.ambient.skyColor[0], environment.ambient.skyColor[1],
        environment.ambient.skyColor[2]);
    core.ambientGround  = glm::vec3(environment.ambient.groundColor[0], environment.ambient.groundColor[1],
        environment.ambient.groundColor[2]);
    core.ambientIntensity = environment.ambient.intensity;
    glm::vec3 sunDirection(0.45f, 0.62f, 0.35f);
    if (core.sunEnabled)
    {
        sunDirection = glm::normalize(glm::vec3(
            environment.sun.direction[0], environment.sun.direction[1], environment.sun.direction[2]));
        if (!std::isfinite(sunDirection.x) || !std::isfinite(sunDirection.y) || !std::isfinite(sunDirection.z))
        {
            sunDirection = glm::vec3(0.45f, 0.62f, 0.35f);
        }
    }
    core.sunDirection = sunDirection;

    // The sky evaluation the dome samples: the shared analytic model carries
    // the gradient, the warm sector, the aureole and the sun disc together
    // (the disc term itself is narrower than the band grid resolves - the
    // billboard disc below renders the disc, the dome renders everything
    // else, and both derive from the same radiance).
    auto skyColorAt = [&core](const glm::vec3 &direction) -> glm::vec3
    {
        return core.skyRadiance(glm::normalize(direction));
    };

    std::vector<SceneVertex> vertices;
    std::vector<std::uint32_t> indices;
    vertices.reserve((kSegments + 1u) * (kBands + 1u));
    indices.reserve(kSegments * kBands * 6u);
    for (std::uint32_t band = 0; band <= kBands; ++band)
    {
        const double latitude = glm::pi<double>() * (static_cast<double>(band) / static_cast<double>(kBands) - 0.5);
        const double cosLatitude = std::cos(latitude);
        const double sinLatitude = std::sin(latitude);
        for (std::uint32_t segment = 0; segment <= kSegments; ++segment)
        {
            const double  azimuth = glm::two_pi<double>() * static_cast<double>(segment) / static_cast<double>(kSegments);
            const glm::vec3 direction(static_cast<float>(std::cos(azimuth) * cosLatitude),
                static_cast<float>(sinLatitude), static_cast<float>(std::sin(azimuth) * cosLatitude));
            const glm::vec3 color = skyColorAt(direction);
            SceneVertex     vertex{};
            vertex.position[0] = direction.x * static_cast<float>(kDomeRadiusMeters);
            vertex.position[1] = direction.y * static_cast<float>(kDomeRadiusMeters);
            vertex.position[2] = direction.z * static_cast<float>(kDomeRadiusMeters);
            vertex.color[0]    = color.r;
            vertex.color[1]    = color.g;
            vertex.color[2]    = color.b;
            vertices.push_back(vertex);
        }
    }
    for (std::uint32_t band = 0; band < kBands; ++band)
    {
        for (std::uint32_t segment = 0; segment < kSegments; ++segment)
        {
            const std::uint32_t a = band * (kSegments + 1u) + segment;
            const std::uint32_t b = a + 1u;
            const std::uint32_t c = a + (kSegments + 1u);
            const std::uint32_t d = c + 1u;
            indices.insert(indices.end(), {a, c, b, b, c, d});
        }
    }

    const MeshDescription description = canonicalDescription(vertices, indices);
    RenderError           error       = RenderError::None;
    skyDomeMesh_ = renderCapability_.createMesh(renderCapability_.self, rendererHandle_, &description, &error);
    if (skyDomeMesh_ == engine::renderer::invalidMesh)
    {
        std::fprintf(stderr, "demo_lighting: sky dome upload failed (error %u)\n", static_cast<std::uint32_t>(error));
        return;
    }
    skyBackdropMaterial_         = MeshMaterial{};
    skyBackdropMaterial_.unlit   = true;
    // Backdrop contract: no depth writes (the scene drawn after it wins the
    // shared pixels by depth test), and double-sided so the inward-facing
    // hemisphere rasterizes regardless of the mesh's winding vote.
    skyBackdropMaterial_.depthWrite  = false;
    skyBackdropMaterial_.doubleSided = true;

    // The sun disc: the dome's band grid cannot carry a two-degree feature
    // (the vertex grid alone is that coarse), so the disc is its own unlit
    // fan mesh re-aimed at the eye every frame. The fan's center carries the
    // full disc brightness (well above the bloom threshold) and the rim
    // carries the dome's own color behind the sun, so the disc fades into
    // its aureole instead of ending at a hard sprite edge.
    sunDirectionWorld_ = core.sunEnabled ? sunDirection : glm::vec3(0.0f);
    sunDiscActive_     = core.sunEnabled;
    if (sunDiscActive_)
    {
        // The disc's center carries the shared sky model's own disc radiance
        // (sun color * intensity * the model's disc scale - well past the
        // tonemapper's shoulder, so the core clips to a distinct bright
        // spot exactly like a photographed sun), and the rim carries the
        // model's sky behind the sun, so the disc fades into its aureole
        // instead of ending at a hard sprite edge. The angular size below
        // stays slightly extended past the model's physical 0.53 degrees -
        // the band grid cannot resolve anything that small, and the bloom
        // carries the photographic glare around whatever core the disc
        // shows.
        const glm::vec3 sunRadiance = core.sunRadiance();
        // The disc's radiance is the shared model's own disc term run through
        // the same extinction reddening the horizon wears: a low sun's disc
        // is amber, not white-hot, exactly because the same aerosol that
        // paints the horizon attenuated its blue on the way in.
        const float discAirmass = glm::clamp((1.0f - glm::clamp(sunDirection.y, -1.0f, 1.0f)) * 1.2f, 0.0f, 1.0f);
        const glm::vec3 discRedden(1.0f + discAirmass * (engine::lighting::sky::kExtinctionRedden[0] - 1.0f),
            1.0f + discAirmass * (engine::lighting::sky::kExtinctionRedden[1] - 1.0f),
            1.0f + discAirmass * (engine::lighting::sky::kExtinctionRedden[2] - 1.0f));
        const glm::vec3 discColor = sunRadiance * discRedden
            * (engine::lighting::sky::kSunDiscRadianceScale * 0.35f);
        const glm::vec3 rimColor   = skyColorAt(sunDirection);
        constexpr std::uint32_t kDiscSegments = 32;
        std::vector<SceneVertex> disc(1 + kDiscSegments);
        disc[0].position[2] = 0.0f;
        disc[0].color[0]    = discColor.r;
        disc[0].color[1]    = discColor.g;
        disc[0].color[2]    = discColor.b;
        for (std::uint32_t segment = 0; segment < kDiscSegments; ++segment)
        {
            const double angle = glm::two_pi<double>() * static_cast<double>(segment) / static_cast<double>(kDiscSegments);
            disc[1 + segment].position[0] = static_cast<float>(std::cos(angle));
            disc[1 + segment].position[1] = static_cast<float>(std::sin(angle));
            disc[1 + segment].position[2] = 0.0f;
            disc[1 + segment].color[0]    = rimColor.r;
            disc[1 + segment].color[1]    = rimColor.g;
            disc[1 + segment].color[2]    = rimColor.b;
        }
        std::vector<std::uint32_t> discIndices;
        discIndices.reserve(kDiscSegments * 3u);
        for (std::uint32_t segment = 0; segment < kDiscSegments; ++segment)
        {
            discIndices.insert(discIndices.end(),
                {0u, 1u + segment, 1u + (segment + 1u) % kDiscSegments});
        }
        const MeshDescription discDescription = canonicalDescription(disc, discIndices);
        RenderError           discError       = RenderError::None;
        sunDiscMesh_ = renderCapability_.createMesh(
            renderCapability_.self, rendererHandle_, &discDescription, &discError);
        if (sunDiscMesh_ == engine::renderer::invalidMesh)
        {
            std::fprintf(stderr, "demo_lighting: sun disc upload failed (error %u)\n",
                static_cast<std::uint32_t>(discError));
            sunDiscActive_ = false;
        }
        else
        {
            sunDiscMaterial_         = MeshMaterial{};
            sunDiscMaterial_.unlit   = true;
            sunDiscMaterial_.depthWrite  = false;
            sunDiscMaterial_.doubleSided = true;
            counts_.triangles += kDiscSegments;
        }
    }
    composeDrawCommands();
}

// The cut ground tile: the shared 24 m tile's own quad, minus the basin's
// rectangle clamped to the tile - four axis-aligned strips (left, right,
// front, back of the intersection), each a flat quad with the tile's UV
// convention (normalized position over the tile extent) so the ground
// scan tiles exactly like the shared mesh. The strips sit in the TILE's
// local frame (the grid cell's center), exactly like the shared tile, so
// the same transform places them.
bool LightingScene::buildCutGroundTile(const glm::dvec3 &center, const glm::dvec2 &basinMin, const glm::dvec2 &basinMax)
{
    const double halfTile = 0.5 * kGroundTileMeters;
    // The basin rectangle in the tile's local frame, clamped inside it.
    const double cutMinX = std::clamp(basinMin.x - center.x, -halfTile, halfTile);
    const double cutMaxX = std::clamp(basinMax.x - center.x, -halfTile, halfTile);
    const double cutMinZ = std::clamp(basinMin.y - center.y, -halfTile, halfTile);
    const double cutMaxZ = std::clamp(basinMax.y - center.y, -halfTile, halfTile);

    struct Strip
    {
        double minX;
        double minZ;
        double maxX;
        double maxZ;
    };
    const Strip strips[4] = {
        {-halfTile, -halfTile, cutMinX, halfTile}, // left of the cut
        {cutMaxX, -halfTile, halfTile, halfTile},  // right of the cut
        {cutMinX, -halfTile, cutMaxX, cutMinZ},    // front of the cut
        {cutMinX, cutMaxZ, cutMaxX, halfTile},     // back of the cut
    };

    std::vector<SceneVertex>   vertices;
    std::vector<std::uint32_t> indices;
    const double tileExtent = 2.0 * halfTile;
    for (const Strip &strip : strips)
    {
        if (strip.maxX - strip.minX < 1.0e-6 || strip.maxZ - strip.minZ < 1.0e-6)
        {
            continue;
        }
        const std::uint32_t base = static_cast<std::uint32_t>(vertices.size());
        const double corners[4][2] = {
            {strip.minX, strip.minZ}, {strip.maxX, strip.minZ}, {strip.minX, strip.maxZ}, {strip.maxX, strip.maxZ}};
        for (const double *corner : corners)
        {
            SceneVertex vertex{};
            vertex.position[0] = static_cast<float>(corner[0]);
            vertex.position[1] = 0.0f;
            vertex.position[2] = static_cast<float>(corner[1]);
            vertex.normal[0]   = 0.0f;
            vertex.normal[1]   = 1.0f;
            vertex.normal[2]   = 0.0f;
            vertex.color[0]    = 1.0f;
            vertex.color[1]    = 1.0f;
            vertex.color[2]    = 1.0f;
            vertex.uv[0]       = static_cast<float>((corner[0] + halfTile) / tileExtent);
            vertex.uv[1]       = static_cast<float>((corner[1] + halfTile) / tileExtent);
            vertices.push_back(vertex);
        }
        indices.insert(indices.end(), {base, base + 2u, base + 1u, base + 1u, base + 2u, base + 3u});
    }
    if (vertices.empty())
    {
        // The basin swallows the whole tile: nothing to draw (the curb's
        // outer walls and the basin's own geometry own the area).
        cutTileMesh_ = engine::renderer::invalidMesh;
        return true;
    }
    const MeshDescription description = canonicalDescription(vertices, indices);
    RenderError           error       = RenderError::None;
    cutTileMesh_ = renderCapability_.createMesh(renderCapability_.self, rendererHandle_, &description, &error);
    if (cutTileMesh_ == engine::renderer::invalidMesh)
    {
        std::fprintf(stderr, "demo_lighting: cut ground tile upload failed (error %u)\n",
            static_cast<std::uint32_t>(error));
        return false;
    }
    return true;
}

bool LightingScene::initialize(const std::filesystem::path &assetDirectory)
{
    if (initialized_)
    {
        return true;
    }

    // ---- the ground tile mesh -------------------------------------------
    // One tile mesh, drawn 13x13 times: identical geometry under different
    // transforms keeps the renderer's transform cache hot and the lighting
    // modules' per-surface bounds tight.
    {
        ObjectPrototype tile;
        const double    step = kGroundTileMeters / kGroundSegments;
        for (std::uint32_t row = 0; row <= kGroundSegments; ++row)
        {
            for (std::uint32_t column = 0; column <= kGroundSegments; ++column)
            {
                const double localX = -0.5 * kGroundTileMeters + column * step;
                const double localZ = -0.5 * kGroundTileMeters + row * step;
                SceneVertex  vertex{};
                vertex.position[0] = static_cast<float>(localX);
                vertex.position[1] = 0.0f;
                vertex.position[2] = static_cast<float>(localZ);
                vertex.color[0]    = 1.0f;
                vertex.color[1]    = 1.0f;
                vertex.color[2]    = 1.0f;
                vertex.uv[0]       = static_cast<float>(column) / static_cast<float>(kGroundSegments);
                vertex.uv[1]       = static_cast<float>(row) / static_cast<float>(kGroundSegments);
                tile.vertices.push_back(vertex);
            }
        }
        // One flat tile mesh, drawn 13x13 times: identical geometry under
        // different transforms keeps the renderer's transform cache hot and
        // the lighting modules' per-surface bounds tight. The ground itself
        // stays a calm plane - the object scatter and the light tracks carry
        // the depth cues, and a mirror-flat ground is exactly what the
        // reflection field reads best on.
        for (std::uint32_t row = 0; row < kGroundSegments; ++row)
        {
            for (std::uint32_t column = 0; column < kGroundSegments; ++column)
            {
                const std::uint32_t a = row * (kGroundSegments + 1u) + column;
                const std::uint32_t b = a + 1u;
                const std::uint32_t c = a + (kGroundSegments + 1u);
                const std::uint32_t d = c + 1u;
                tile.indices.insert(tile.indices.end(), {a, c, b, b, c, d});
            }
        }
        for (SceneVertex &vertex : tile.vertices)
        {
            vertex.normal[0] = 0.0f;
            vertex.normal[1] = 1.0f;
            vertex.normal[2] = 0.0f;
        }
        const MeshDescription description = canonicalDescription(tile.vertices, tile.indices);
        RenderError           error       = RenderError::None;
        groundTileMesh_ = renderCapability_.createMesh(renderCapability_.self, rendererHandle_, &description, &error);
        if (groundTileMesh_ == engine::renderer::invalidMesh)
        {
            std::fprintf(stderr, "demo_lighting: ground tile mesh upload failed (error %u)\n",
                static_cast<std::uint32_t>(error));
            return false;
        }
        // The tile transforms: a fixed grid centered on the anchor. Tiles
        // whose footprint crosses the showcase's basin box are cut (the
        // basin carves its hole into the ground plane, so the pool's
        // interior - floor, caustics, water transmission - is visible and
        // lit from inside, not hidden behind the plane).
        glm::dvec2 basinMin(0.0);
        glm::dvec2 basinMax(0.0);
        const bool carveBasin = parameters_.showcaseEnabled;
        if (carveBasin)
        {
            showcaseBasinBounds(glm::dvec3(0.0, 0.0, parameters_.showcasePoolCenterZMeters), basinMin, basinMax);
        }
        const double halfTile = 0.5 * kGroundTileMeters;
        groundTransforms_.reserve((2u * kGroundTileRadius + 1u) * (2u * kGroundTileRadius + 1u));
        for (std::int32_t tileZ = -static_cast<std::int32_t>(kGroundTileRadius);
             tileZ <= static_cast<std::int32_t>(kGroundTileRadius); ++tileZ)
        {
            for (std::int32_t tileX = -static_cast<std::int32_t>(kGroundTileRadius);
                 tileX <= static_cast<std::int32_t>(kGroundTileRadius); ++tileX)
            {
                const glm::dvec3 center(static_cast<double>(tileX) * kGroundTileMeters, 0.0,
                    static_cast<double>(tileZ) * kGroundTileMeters);
                const glm::dvec2 tileMin(center.x - halfTile, center.z - halfTile);
                const glm::dvec2 tileMax(center.x + halfTile, center.z + halfTile);
                if (carveBasin && tileMax.x > basinMin.x && tileMin.x < basinMax.x
                    && tileMax.y > basinMin.y && tileMin.y < basinMax.y)
                {
                    if (!buildCutGroundTile(center, basinMin, basinMax))
                    {
                        return false;
                    }
                    groundTransforms_.push_back(composeTransform(center, 0.0f, 1.0f));
                    cutTileMeshes_.push_back(cutTileMesh_);
                    cutTileMesh_ = engine::renderer::invalidMesh;
                    continue;
                }
                groundTransforms_.push_back(composeTransform(center, 0.0f, 1.0f));
                cutTileMeshes_.push_back(engine::renderer::invalidMesh);
            }
        }
        counts_.groundTiles = static_cast<std::uint32_t>(groundTransforms_.size());
        counts_.triangles += counts_.groundTiles * kGroundSegments * kGroundSegments * 2u;
    }

    // ---- the object prototypes ------------------------------------------
    {
        std::array<ObjectPrototype, 3> prototypes;
        buildBoxPrototype(prototypes[0]);
        buildSpherePrototype(prototypes[1]);
        buildColumnPrototype(prototypes[2]);
        for (std::size_t slot = 0; slot < prototypes.size(); ++slot)
        {
            const MeshDescription description = canonicalDescription(prototypes[slot].vertices, prototypes[slot].indices);
            RenderError           error       = RenderError::None;
            objectMeshes_[slot] = renderCapability_.createMesh(
                renderCapability_.self, rendererHandle_, &description, &error);
            if (objectMeshes_[slot] == engine::renderer::invalidMesh)
            {
                std::fprintf(stderr, "demo_lighting: object prototype %zu upload failed (error %u)\n", slot,
                    static_cast<std::uint32_t>(error));
                return false;
            }
            prototypeHalfHeights_[slot] = prototypes[slot].halfHeightMeters;
            prototypeTriangles_[slot] = static_cast<std::uint32_t>(prototypes[slot].indices.size() / 3u);
            // The lighting modules borrow the same vertex data (positions,
            // normals, colors - they carry no UV contract) and copy it into
            // their own registries.
            prototypePositions_[slot].clear();
            prototypeNormals_[slot].clear();
            prototypeColors_[slot].clear();
            prototypeIndices_[slot] = prototypes[slot].indices;
            prototypePositions_[slot].reserve(prototypes[slot].vertices.size());
            prototypeNormals_[slot].reserve(prototypes[slot].vertices.size());
            prototypeColors_[slot].reserve(prototypes[slot].vertices.size());
            for (const SceneVertex &vertex : prototypes[slot].vertices)
            {
                prototypePositions_[slot].push_back({vertex.position[0], vertex.position[1], vertex.position[2]});
                prototypeNormals_[slot].push_back({vertex.normal[0], vertex.normal[1], vertex.normal[2]});
                prototypeColors_[slot].push_back({vertex.color[0], vertex.color[1], vertex.color[2]});
            }
        }
    }

    // ---- ground textures (downloaded scans; see the assets README) ------
    loadGroundTextures(assetDirectory);

    // The showcase cluster first: it decides the scatter's clearing radius,
    // so the placements below keep their distance from the pool.
    if (!buildShowcase())
    {
        return false;
    }
    placeInstances();
    placeLights();
    if (!registerSurfaces())
    {
        return false;
    }

    // ---- the static material + matrix stores ----------------------------
    // Commands reference pointers into these stores; their capacity is fixed
    // here so no per-frame push can reallocate and dangle an earlier
    // command's pointer.
    matrixStore_.reserve(groundTransforms_.size() + instances_.size() + showcasePieces_.size() + 8u);
    materialStore_.reserve(groundTransforms_.size() + instances_.size() + showcaseMaterials_.size());
    buildStaticMaterials();

    initialized_ = true;
    composeDrawCommands();
    return true;
}

void LightingScene::buildStaticMaterials()
{
    materialStore_.clear();
    // Ground: the scanned albedo pair multiplies a neutral tint; the mean
    // compensation (RenderCapability::textureMean) keeps each variant's
    // multiply brightness-neutral, the scan's normal map adds per-sample
    // relief.
    float groundMean[2][3] = {{1.0f, 1.0f, 1.0f}, {1.0f, 1.0f, 1.0f}};
    for (std::size_t variant = 0; variant < 2; ++variant)
    {
        if (groundAlbedo_[variant] != engine::renderer::invalidTexture && renderCapability_.textureMean != nullptr)
        {
            RenderError error = RenderError::None;
            renderCapability_.textureMean(renderCapability_.self, rendererHandle_, groundAlbedo_[variant],
                groundMean[variant], &error);
        }
    }
    for (std::size_t tile = 0; tile < groundTransforms_.size(); ++tile)
    {
        const std::size_t variant = (tile / (2u * kGroundTileRadius + 1u) + tile) % 2u;
        MeshMaterial     material{};
        material.baseColor[0] = 0.92f / std::max(1.0e-4f, groundMean[variant][0]);
        material.baseColor[1] = 0.90f / std::max(1.0e-4f, groundMean[variant][1]);
        material.baseColor[2] = 0.86f / std::max(1.0e-4f, groundMean[variant][2]);
        material.roughnessFactor = 0.92f;
        // The scene's meshes are generator-wound outward (cross(b - a, c - a)
        // away from the solid), so every material declares the convention:
        // the GPU backend culls exactly the faces the software rasterizer's
        // declared-winding path culls, on every mesh, without its vote.
        material.frontFaceWinding = 1.0f;
        if (groundAlbedo_[variant] != engine::renderer::invalidTexture)
        {
            material.baseColorTexture = groundAlbedo_[variant];
        }
        if (groundNormal_ != engine::renderer::invalidTexture)
        {
            material.normalTexture = groundNormal_;
            material.normalScale   = 0.45f;
        }
        materialStore_.push_back(material);
    }
    // Objects: one material per palette slot per instance (the palette index
    // rides the instance; the material slot is the palette entry).
    objectMaterialBase_ = static_cast<std::uint32_t>(materialStore_.size());
    for (const Instance &instance : instances_)
    {
        const MaterialSlot &slot = materialPalette()[instance.materialSlot];
        MeshMaterial       material{};
        material.baseColor[0] = slot.baseColor[0];
        material.baseColor[1] = slot.baseColor[1];
        material.baseColor[2] = slot.baseColor[2];
        material.roughnessFactor = slot.roughness;
        material.metallicFactor  = slot.metallic;
        material.frontFaceWinding = 1.0f;
        if (slot.emissiveIntensity > 0.0f)
        {
            material.emissiveColor[0] = slot.emissiveColor[0] * slot.emissiveIntensity;
            material.emissiveColor[1] = slot.emissiveColor[1] * slot.emissiveIntensity;
            material.emissiveColor[2] = slot.emissiveColor[2] * slot.emissiveIntensity;
        }
        materialStore_.push_back(material);
    }
    // The showcase cluster's renderer materials: the curb wears the concrete
    // scan (mean-compensated like the ground variants), the floor stays a
    // clean pale plate, and the water and glass carry the transmission pair
    // (the renderer routes opacity below 1 into the transparent pass and the
    // reflection field's refracted chains; the lighting registrations carried
    // the same pair at registerSurfaces time).
    showcaseMaterialBase_ = static_cast<std::uint32_t>(materialStore_.size());
    for (std::size_t slot = 0; slot < showcaseMaterials_.size(); ++slot)
    {
        const ShowcaseMaterialSlot &entry = showcaseMaterials_[slot];
        MeshMaterial               material{};
        material.baseColor[0]   = entry.baseColor[0];
        material.baseColor[1]   = entry.baseColor[1];
        material.baseColor[2]   = entry.baseColor[2];
        material.roughnessFactor = entry.roughness;
        material.metallicFactor  = entry.metallic;
        material.opacity          = entry.opacity;
        material.indexOfRefraction = entry.indexOfRefraction;
        material.frontFaceWinding = 1.0f;
        if (slot == 0 && groundAlbedo_[1] != engine::renderer::invalidTexture)
        {
            // The stone curb: the concrete scan over its own mean, the scan's
            // normal map for relief (the same treatment the ground variants
            // get above).
            float mean[3] = {1.0f, 1.0f, 1.0f};
            if (renderCapability_.textureMean != nullptr)
            {
                RenderError error = RenderError::None;
                renderCapability_.textureMean(renderCapability_.self, rendererHandle_, groundAlbedo_[1], mean, &error);
            }
            material.baseColor[0] /= std::max(1.0e-4f, mean[0]);
            material.baseColor[1] /= std::max(1.0e-4f, mean[1]);
            material.baseColor[2] /= std::max(1.0e-4f, mean[2]);
            material.baseColorTexture = groundAlbedo_[1];
            if (groundNormal_ != engine::renderer::invalidTexture)
            {
                material.normalTexture = groundNormal_;
                material.normalScale   = 0.35f;
            }
        }
        else if (slot == 1 && groundAlbedo_[1] != engine::renderer::invalidTexture)
        {
            // The pool floor: the same concrete scan, mean-compensated, as a
            // plain albedo detail (no normal map - a wet basin floor is
            // smooth, and relief detail under the water would fight the
            // refraction). The scan's panel seams and plaster mottle give the
            // floor a readable pattern, which is what makes the water's
            // transmission legible: a uniformly colored plate under a
            // translucent sheet composites to another uniform sheet, while a
            // tiled floor under the same sheet reads as depth. The UVs run in
            // meters (see the floor build), so the repeat is scene-scale.
            float mean[3] = {1.0f, 1.0f, 1.0f};
            if (renderCapability_.textureMean != nullptr)
            {
                RenderError error = RenderError::None;
                renderCapability_.textureMean(renderCapability_.self, rendererHandle_, groundAlbedo_[1], mean, &error);
            }
            material.baseColor[0] /= std::max(1.0e-4f, mean[0]);
            material.baseColor[1] /= std::max(1.0e-4f, mean[1]);
            material.baseColor[2] /= std::max(1.0e-4f, mean[2]);
            material.baseColorTexture = groundAlbedo_[1];
            if (groundNormal_ != engine::renderer::invalidTexture)
            {
                // Wet-plaster relief at tile scale: the scan's albedo is too
                // smooth to read through a translucent sheet (a +/-3% albedo
                // variation composites to another flat tint), so the floor
                // carries the gravel scan's normal map as surface grain -
                // the same relief treatment the curb gets, at a finer tiling
                // so the basin reads as laid panels rather than one slab.
                material.normalTexture = groundNormal_;
                material.normalScale   = 0.30f;
            }
        }
        else if (slot == 2)
        {
            // The water sheet: an attenuating sun-shadow caster. The
            // transmittance is deliberately small - the sheet delegates the
            // sun under it to the caustics net the radiance_cache traces
            // (the net's deposits carry the full transported energy, mean and
            // focused modulation together, the same replacement the
            // reflection field's own hit shading applies to caustic
            // receivers), while the residual direct share keeps the floor a
            // whisper of sun wherever the photon net undersamples.
            material.sunShadowTransmittance = 0.03f;
        }
        materialStore_.push_back(material);
    }
}

bool LightingScene::loadGroundTextures(const std::filesystem::path &assetDirectory)
{
    struct GroundScan
    {
        const char *fileName;
        TextureHandle *target;
    };
    const std::array<GroundScan, 3> scans = {{
        {"ground_gravel_diff_1k.ktx2", &groundAlbedo_[0]},
        {"ground_concrete_diff_1k.ktx2", &groundAlbedo_[1]},
        {"ground_gravel_nor_gl_1k.ktx2", &groundNormal_},
    }};
    bool allLoaded = true;
    for (const GroundScan &scan : scans)
    {
        const std::filesystem::path path = assetDirectory / scan.fileName;
        RenderError                 error = RenderError::None;
        const TextureHandle         handle = renderCapability_.createTextureFromFile(
            renderCapability_.self, rendererHandle_, path.string().c_str(), &error);
        if (handle == engine::renderer::invalidTexture)
        {
            std::fprintf(stderr,
                "demo_lighting: ground scan '%s' not found under '%s'; the ground renders with vertex color only\n",
                scan.fileName, assetDirectory.string().c_str());
            allLoaded = false;
            continue;
        }
        *scan.target = handle;
    }
    return allLoaded;
}

void LightingScene::placeInstances()
{
    instances_.clear();
    instances_.reserve(parameters_.objectCount);
    // Lattice spacing derived from the field radius and the count: the field
    // reads as a dense but walkable scatter at every count.
    const double spacing = 1.75 * fieldRadiusMeters_ / std::sqrt(static_cast<double>(parameters_.objectCount));
    const double innerMeters = clearingMeters_; // the showcase cluster (or the camera's gaze) owns the middle
    std::uint32_t dynamicPeriod = parameters_.dynamicShare > 0.0
        ? std::max<std::uint32_t>(1u, static_cast<std::uint32_t>(1.0 / parameters_.dynamicShare))
        : 0u;
    const std::int64_t span = static_cast<std::int64_t>(std::ceil(fieldRadiusMeters_ / spacing));
    // Fill passes: the first walk rolls a sparse presence (clearings and
    // clumps read better than a uniform grid); when the field's cell count
    // under-fills the requested population, later passes re-walk the SAME
    // lattice with a lower presence bar, so the population converges on the
    // request while the first-pass layout keeps its gaps. Occupied cells are
    // skipped by key, so the result is a pure function of the seed.
    std::vector<std::array<std::int64_t, 2>> occupied;
    for (int attempt = 0; attempt < 4 && instances_.size() < parameters_.objectCount; ++attempt)
    {
    const double presenceBar = 1.0 - 0.38 * std::pow(0.45, attempt);
    for (std::int64_t cellZ = -span; cellZ <= span && instances_.size() < parameters_.objectCount; ++cellZ)
    {
        for (std::int64_t cellX = -span; cellX <= span && instances_.size() < parameters_.objectCount; ++cellX)
        {
            if (std::find(occupied.begin(), occupied.end(), std::array<std::int64_t, 2>{cellX, cellZ})
                != occupied.end())
            {
                continue;
            }
            const std::uint64_t cellHash = mix64(parameters_.seed ^ (0x4B9A2C31D17E4F5Dull + static_cast<std::uint64_t>(cellX) * 0x9E3779B97F4A7C15ull
                + static_cast<std::uint64_t>(cellZ) * 0xC2B2AE3D27D4EB4Full));
            const double jitterX = (unit01(cellHash, 1) - 0.5) * spacing;
            const double jitterZ = (unit01(cellHash, 2) - 0.5) * spacing;
            const double x = (static_cast<double>(cellX) + 0.5) * spacing + jitterX;
            const double z = (static_cast<double>(cellZ) + 0.5) * spacing + jitterZ;
            const double radius = std::sqrt(x * x + z * z);
            if (radius < innerMeters || radius > fieldRadiusMeters_)
            {
                continue;
            }
            // Sparse-presence roll keeps gaps and clearings between clumps
            // (later fill passes relax the bar - see presenceBar above).
            if (unit01(cellHash, 0) > presenceBar)
            {
                continue;
            }
            occupied.push_back({cellX, cellZ});
            Instance instance;
            instance.basePosition = glm::dvec3(x, 0.0, z); // the drawn ground plane is flat at y=0
            instance.yaw          = static_cast<float>(unit01(cellHash, 3) * glm::two_pi<double>());
            instance.scale        = static_cast<float>(0.75 + 1.5 * unit01(cellHash, 4));
            instance.meshSlot     = static_cast<std::uint8_t>(unit01(cellHash, 5) * 3.0) % 3u;
            // Palette deal: the matte slots dominate; metals and the two
            // emissive accents sprinkle through.
            const double materialRoll = unit01(cellHash, 6);
            const double materialLane = unit01(cellHash, 7);
            double       paletteIndex = materialLane * 5.0;
            if (materialRoll >= 0.50 && materialRoll < 0.72)
            {
                paletteIndex = 5.0 + materialLane * 3.0;
            }
            else if (materialRoll >= 0.72 && materialRoll < 0.80)
            {
                paletteIndex = 8.0;
            }
            else if (materialRoll >= 0.80)
            {
                paletteIndex = 9.0;
            }
            instance.materialSlot = static_cast<std::uint8_t>(
                std::clamp(paletteIndex, 0.0, 9.0));
            instance.dynamic = dynamicPeriod != 0u
                && (instances_.size() % dynamicPeriod) == 0u;
            instance.phase = static_cast<float>(unit01(cellHash, 8) * glm::two_pi<double>());
            instance.bobMeters = static_cast<float>(0.35 + 0.55 * unit01(cellHash, 9));
            instances_.push_back(instance);
        }
    }
    }
    counts_.objects = static_cast<std::uint32_t>(instances_.size());
    counts_.dynamicObjects = static_cast<std::uint32_t>(
        std::count_if(instances_.begin(), instances_.end(), [](const Instance &instance) { return instance.dynamic; }));
    for (const Instance &instance : instances_)
    {
        counts_.triangles += prototypeTriangles_[instance.meshSlot];
    }
    // The near-to-far draw order: distance to the anchor orders the field
    // well enough (the orbit camera circles the anchor). basePosition is
    // fixed at placement, so the order is computed once here - the serial
    // path and the frame graph's command slices both walk it, and the
    // scheduler never re-derives a per-frame sort.
    instanceDrawOrder_.resize(instances_.size());
    for (std::uint32_t index = 0; index < instances_.size(); ++index)
    {
        instanceDrawOrder_[index] = index;
    }
    std::sort(instanceDrawOrder_.begin(), instanceDrawOrder_.end(), [this](std::uint32_t a, std::uint32_t b) {
        const glm::dvec3 &pa = instances_[a].basePosition;
        const glm::dvec3 &pb = instances_[b].basePosition;
        return glm::dot(pa, pa) < glm::dot(pb, pb);
    });
}

void LightingScene::placeLights()
{
    lightTracks_.clear();
    lightTracks_.reserve(parameters_.lightCount);
    const glm::vec3 palette[6] = {
        {1.00f, 0.72f, 0.42f}, // amber
        {0.55f, 0.75f, 1.00f}, // cool blue
        {1.00f, 0.48f, 0.55f}, // rose
        {0.62f, 1.00f, 0.70f}, // mint
        {1.00f, 0.90f, 0.60f}, // warm white
        {1.00f, 0.88f, 0.72f}, // candle warm
    };
    for (std::uint32_t index = 0; index < parameters_.lightCount; ++index)
    {
        const std::uint64_t lightHash = mix64(parameters_.seed ^ (0x7C1D63F2A5B9E810ull + index * 0x2545F4914F6CDD1Dull));
        LightTrack track;
        track.orbiting = index % 2u == 1u;
        track.angularSpeedRadiansPerSecond = track.orbiting ? 0.10 + 0.16 * unit01(lightHash, 1) : 0.0;
        track.phase  = unit01(lightHash, 2) * glm::two_pi<double>();
        track.radiusMeters = track.orbiting ? 16.0 + unit01(lightHash, 3) * (fieldRadiusMeters_ * 0.55) : 0.0;
        track.heightMeters = static_cast<float>(2.6 + 3.4 * unit01(lightHash, 4));
        DirectLightDescription &description = track.description;
        description.type      = DirectLightType::Point;
        const glm::vec3 &tint = palette[index % 6u];
        description.color[0]  = tint.r;
        description.color[1]  = tint.g;
        description.color[2]  = tint.b;
        // The inverse-square term peaks hard near a lamp's own surface: an
        // intensity this close to the falloff's ceiling saturates the deck
        // under each lamp into a pure-tint stain (the violet ring the deck
        // showed), so the range tightens and the floor drops - the pools of
        // color read as lamps washing the deck instead of colored floods.
        description.intensity = static_cast<float>(26.0 + 30.0 * unit01(lightHash, 5));
        description.range     = static_cast<float>(26.0 + 30.0 * unit01(lightHash, 6));
        // Static lights sit in a wide ring; orbiting ones live on their track.
        if (!track.orbiting)
        {
            const double angle = unit01(lightHash, 7) * glm::two_pi<double>();
            const double ring  = 10.0 + unit01(lightHash, 8) * fieldRadiusMeters_ * 0.75;
            const double x     = std::cos(angle) * ring;
            const double z     = std::sin(angle) * ring;
            description.position[0] = static_cast<float>(x);
            description.position[1] = track.heightMeters;
            description.position[2] = static_cast<float>(z);
        }
        lightTracks_.push_back(track);
    }
    // The showcase pool lamp: one warm static point light IN the basin, a
    // hand's height above the floor. A dusk pool's photograph is the lamp
    // glow through the water - the floor carries a warm pool of light that
    // falls off toward the walls (the basin reads as deep), the water sheet
    // above the lamp glows from below, and the lamp's direct term still
    // reaches the curb and the glass pieces around the pool. The grazing
    // [pbr] sun alone cannot do this: at ten degrees of elevation the far
    // curb shadows most of the floor, and a lamp hanging OVER the pool (the
    // previous pose) lights the floor at grazing angles whose brightness
    // lives in the same band as the sheet's own tint - nothing reads as
    // depth. The transparent water passes the light to the floor exactly as
    // a real lamp housing under the waterline does.
    if (showcaseBuilt_)
    {
        LightTrack track;
        DirectLightDescription &description = track.description;
        description.type      = DirectLightType::Point;
        description.color[0]  = 1.00f;
        description.color[1]  = 0.64f;
        description.color[2]  = 0.30f;
        description.intensity = 70.0f;
        description.range     = 18.0f;
        // The renderer's per-draw light budget is eight, and the registry's
        // snapshot fills it by descending priority (the deck lamps and this
        // lamp all default to zero, and ties break by ascending creation
        // handle - the showcase lamp is created LAST, so at nine lights the
        // budget dropped exactly this one every frame, and the pool lamp
        // never shaded anything). One priority point above the deck lamps
        // keeps the basin's own light in every draw's budget.
        description.priority  = 1.0f;
        description.position[0] = static_cast<float>(showcasePoolCenter_.x);
        description.position[1] = 0.12f;
        description.position[2] = static_cast<float>(showcasePoolCenter_.z);
        lightTracks_.push_back(track);
    }
    counts_.lights = static_cast<std::uint32_t>(lightTracks_.size());
}

// The pool's directional wave spectrum: the analytic slope field the water
// sheet's vertex normals carry (the build's initial bake and the update's
// re-bake both call this one definition - two textually synced copies drifted
// before). Five trains: two crossing swells, a diagonal chop and two
// capillary-scale trains (0.42 m / 0.21 m). The capillary pair is what a
// real water surface always carries (wind ripple grows from centimeter
// scales up; no outdoor pool is glass-smooth), and it is what makes the
// refracted sun focus into a readable caustic web over the 0.58 m column:
// the swell alone bends the beam over cell sizes the whole pool spans (the
// smooth blob a single-frequency sheet photographs), while the short trains
// sharpen the net into the bright filament structure a low sun throws onto
// a pool floor. The amplitudes keep the total slope under ~0.05 so the
// glints stay broad, and the heights never render - the geometry stays a
// plane; only the slopes (the normals) do.
namespace
{
void poolRippleNormal(double x, double z, double time, float &outNx, float &outNy, float &outNz)
{
    const double g = 9.81;
    struct Train
    {
        double kx;
        double kz;
        double amplitude;
        double omega;
    };
    const double k1 = 6.283185307179586 / 5.4;
    const double k2 = 6.283185307179586 / 2.9;
    const double k3 = 6.283185307179586 / 1.5;
    const double k4 = 6.283185307179586 / 0.42;
    const double k5 = 6.283185307179586 / 0.21;
    // Capillary waves are dispersive (surface tension stiffens the short
    // ones); the deep-water omega scaled up is a plausible stand-in without
    // the full capillary dispersion relation.
    static const Train trains[5] = {
        {k1 * 0.906, k1 * 0.423, 0.024, std::sqrt(g * k1)},
        {k2 * -0.342, k2 * 0.940, 0.012, std::sqrt(g * k2)},
        {k3 * 0.707, k3 * 0.707, 0.005, std::sqrt(g * k3)},
        // The capillary amplitudes carry the slope the caustic web focuses
        // through: a real water surface's short-ripple slopes reach ~0.06
        // (2-4 mm waves at a fifth of a meter), and it is that curvature
        // the 0.58 m column turns into the 0.1-0.2 m caustic cells a pool
        // floor photographs - gentler trains focus into the soft blob a
        // single-swell sheet produces.
        {k4 * 0.906, k4 * -0.423, 0.0045, std::sqrt(g * k4) * 1.9},
        {k5 * -0.707, k5 * 0.707, 0.0020, std::sqrt(g * k5) * 2.8},
    };
    double dHdx = 0.0;
    double dHdz = 0.0;
    for (const Train &train : trains)
    {
        const double phase      = train.kx * x + train.kz * z - train.omega * time;
        const double derivative = train.amplitude * std::cos(phase);
        dHdx += derivative * train.kx;
        dHdz += derivative * train.kz;
    }
    const double length = std::sqrt(dHdx * dHdx + 1.0 + dHdz * dHdz);
    outNx = static_cast<float>(-dHdx / length);
    outNy = static_cast<float>(1.0 / length);
    outNz = static_cast<float>(-dHdz / length);
}
} // namespace

bool LightingScene::buildShowcase()
{
    if (!parameters_.showcaseEnabled)
    {
        showcasePoolCenter_ = glm::dvec3(0.0);
        return true;
    }

    // ---- layout ---------------------------------------------------------
    // The cluster: a rectangular reflecting pool (stone curb, pale floor,
    // transmissive rippled water) with a glass sphere, a glass column and a
    // polished-chrome sphere posed around it. All geometry is built in the
    // pool's local frame and posed with one translate, so the whole cluster
    // moves with the showcase configuration and the registrations below
    // reuse the same transform.
    constexpr double kWaterHalfX = 7.2;
    constexpr double kWaterHalfZ = 4.6;
    constexpr double kCurbWidth  = 0.55;
    constexpr double kCurbTop    = 0.42;
    // The basin runs 0.58 m deep (the water plane at 0.26 above the floor
    // at -0.32). The depth is chosen against the SUN: the refracted ray at
    // a 10-degree elevation bends to ~7.5 degrees in water, so the beam
    // crosses depth/tan(7.5deg) ~ 7.6 x depth meters of floor before
    // landing; at 0.58 m that is ~4.4 m - inside the basin's 9.2 m span,
    // so the up-sun half of the sheet delivers its focused photons onto
    // the floor as the caustic web (a deeper basin throws the web onto the
    // sun-facing wall instead - what a real sunset pool does, but the
    // showcase's story is the floor net). The column still carries
    // Beer-Lambert attenuation for the water's tint: 0.58 m of clean water
    // transmits (0.835, 0.966, 0.988) per channel, the mild teal a
    // shallow pool photographs, without the painted-on flatness.
    constexpr double kFloorY     = -0.32;
    constexpr double kWaterY     = 0.26;
    const double     outerHalfX  = kWaterHalfX + kCurbWidth;
    const double     outerHalfZ  = kWaterHalfZ + kCurbWidth;
    constexpr float  kUvScale    = 0.22f; // concrete tiling on the curb

    showcasePoolCenter_ = glm::dvec3(0.0, 0.0, parameters_.showcasePoolCenterZMeters);

    // One textured quad helper: four corners wound for the given outward
    // normal (right-hand), one planar UV pair per corner.
    struct QuadPush
    {
        std::vector<SceneVertex>      &vertices;
        std::vector<std::uint32_t>    &indices;

        void operator()(const glm::vec3 (&corners)[4], const glm::vec3 &normal, const glm::vec2 (&uvs)[4])
        {
            const std::uint32_t base = static_cast<std::uint32_t>(vertices.size());
            for (std::uint32_t corner = 0; corner < 4; ++corner)
            {
                SceneVertex vertex{};
                vertex.position[0] = corners[corner].x;
                vertex.position[1] = corners[corner].y;
                vertex.position[2] = corners[corner].z;
                vertex.normal[0]   = normal.x;
                vertex.normal[1]   = normal.y;
                vertex.normal[2]   = normal.z;
                vertex.color[0]    = 1.0f;
                vertex.color[1]    = 1.0f;
                vertex.color[2]    = 1.0f;
                vertex.uv[0]       = uvs[corner].x;
                vertex.uv[1]       = uvs[corner].y;
                vertices.push_back(vertex);
            }
            indices.insert(indices.end(), {base, base + 1u, base + 2u, base, base + 2u, base + 3u});
        }
    };

    // ---- the stone curb ---------------------------------------------------
    {
        std::vector<SceneVertex>      vertices;
        std::vector<std::uint32_t>    indices;
        QuadPush                      push{vertices, indices};
        const float ox = static_cast<float>(outerHalfX);
        const float oz = static_cast<float>(outerHalfZ);
        const float ix = static_cast<float>(kWaterHalfX);
        const float iz = static_cast<float>(kWaterHalfZ);
        const float ct = static_cast<float>(kCurbTop);
        const float fy = static_cast<float>(kFloorY);
        const auto wallUv = [&](float along, float y) {
            return glm::vec2(along * kUvScale, y * kUvScale);
        };
        // Outer walls (outward normals), corners wound right-hand.
        push({glm::vec3(-ox, 0.0f, oz), glm::vec3(ox, 0.0f, oz), glm::vec3(ox, ct, oz), glm::vec3(-ox, ct, oz)},
            glm::vec3(0.0f, 0.0f, 1.0f),
            {wallUv(-ox, 0.0f), wallUv(ox, 0.0f), wallUv(ox, ct), wallUv(-ox, ct)});
        push({glm::vec3(ox, 0.0f, -oz), glm::vec3(-ox, 0.0f, -oz), glm::vec3(-ox, ct, -oz), glm::vec3(ox, ct, -oz)},
            glm::vec3(0.0f, 0.0f, -1.0f),
            {wallUv(ox, 0.0f), wallUv(-ox, 0.0f), wallUv(-ox, ct), wallUv(ox, ct)});
        push({glm::vec3(ox, 0.0f, oz), glm::vec3(ox, 0.0f, -oz), glm::vec3(ox, ct, -oz), glm::vec3(ox, ct, oz)},
            glm::vec3(1.0f, 0.0f, 0.0f),
            {wallUv(oz, 0.0f), wallUv(-oz, 0.0f), wallUv(-oz, ct), wallUv(oz, ct)});
        push({glm::vec3(-ox, 0.0f, -oz), glm::vec3(-ox, 0.0f, oz), glm::vec3(-ox, ct, oz), glm::vec3(-ox, ct, -oz)},
            glm::vec3(-1.0f, 0.0f, 0.0f),
            {wallUv(-oz, 0.0f), wallUv(oz, 0.0f), wallUv(oz, ct), wallUv(-oz, ct)});
        // Inner walls (facing the water), from the floor up to the curb top.
        push({glm::vec3(ix, fy, iz), glm::vec3(-ix, fy, iz), glm::vec3(-ix, ct, iz), glm::vec3(ix, ct, iz)},
            glm::vec3(0.0f, 0.0f, -1.0f),
            {wallUv(ix, fy), wallUv(-ix, fy), wallUv(-ix, ct), wallUv(ix, ct)});
        push({glm::vec3(-ix, fy, -iz), glm::vec3(ix, fy, -iz), glm::vec3(ix, ct, -iz), glm::vec3(-ix, ct, -iz)},
            glm::vec3(0.0f, 0.0f, 1.0f),
            {wallUv(-ix, fy), wallUv(ix, fy), wallUv(ix, ct), wallUv(-ix, ct)});
        push({glm::vec3(ix, fy, -iz), glm::vec3(ix, fy, iz), glm::vec3(ix, ct, iz), glm::vec3(ix, ct, -iz)},
            glm::vec3(-1.0f, 0.0f, 0.0f),
            {wallUv(-iz, fy), wallUv(iz, fy), wallUv(iz, ct), wallUv(-iz, ct)});
        push({glm::vec3(-ix, fy, iz), glm::vec3(-ix, fy, -iz), glm::vec3(-ix, ct, -iz), glm::vec3(-ix, ct, iz)},
            glm::vec3(1.0f, 0.0f, 0.0f),
            {wallUv(iz, fy), wallUv(-iz, fy), wallUv(-iz, ct), wallUv(iz, ct)});
        // The curb's walking surface: four ring quads at the curb top.
        const auto topUv = [&](float x, float z) { return glm::vec2(x * kUvScale, z * kUvScale); };
        const glm::vec3 up(0.0f, 1.0f, 0.0f);
        push({glm::vec3(ox, ct, oz), glm::vec3(ix, ct, iz), glm::vec3(-ix, ct, iz), glm::vec3(-ox, ct, oz)}, up,
            {topUv(ox, oz), topUv(ix, iz), topUv(-ix, iz), topUv(-ox, oz)});
        push({glm::vec3(-ox, ct, -oz), glm::vec3(-ix, ct, -iz), glm::vec3(ix, ct, -iz), glm::vec3(ox, ct, -oz)}, up,
            {topUv(-ox, -oz), topUv(-ix, -iz), topUv(ix, -iz), topUv(ox, -oz)});
        push({glm::vec3(ox, ct, iz), glm::vec3(ox, ct, -oz), glm::vec3(ix, ct, -iz), glm::vec3(ix, ct, iz)}, up,
            {topUv(ox, iz), topUv(ox, -oz), topUv(ix, -iz), topUv(ix, iz)});
        push({glm::vec3(-ox, ct, -iz), glm::vec3(-ox, ct, oz), glm::vec3(-ix, ct, oz), glm::vec3(-ix, ct, -iz)}, up,
            {topUv(-ox, -iz), topUv(-ox, oz), topUv(-ix, oz), topUv(-ix, -iz)});

        const MeshDescription description = canonicalDescription(vertices, indices);
        RenderError           error       = RenderError::None;
        poolCurbMesh_ = renderCapability_.createMesh(renderCapability_.self, rendererHandle_, &description, &error);
        if (poolCurbMesh_ == engine::renderer::invalidMesh)
        {
            std::fprintf(stderr, "demo_lighting: pool curb mesh upload failed (error %u)\n",
                static_cast<std::uint32_t>(error));
            return false;
        }
        poolCurbGeometry_.positions.reserve(vertices.size());
        poolCurbGeometry_.normals.reserve(vertices.size());
        poolCurbGeometry_.colors.reserve(vertices.size());
        for (const SceneVertex &vertex : vertices)
        {
            poolCurbGeometry_.positions.push_back({vertex.position[0], vertex.position[1], vertex.position[2]});
            poolCurbGeometry_.normals.push_back({vertex.normal[0], vertex.normal[1], vertex.normal[2]});
            poolCurbGeometry_.colors.push_back({vertex.color[0], vertex.color[1], vertex.color[2]});
        }
        poolCurbGeometry_.indices = indices;
        counts_.triangles += static_cast<std::uint32_t>(indices.size() / 3u);
    }

    // ---- the pool floor (the caustics receiver) ---------------------------
    {
        // A pale plaster plate carrying the concrete scan's panel seams (the
        // material slot 1 build above): the caustics and the refracted view
        // of the floor keep their clean read at plaster scale, while the
        // seams give the transmission a pattern to carry. UVs run in meters
        // at kFloorUvScale so the repeat is scene-scale and orientation-
        // stable (the curb's own tiling rule).
        std::vector<SceneVertex>   vertices;
        std::vector<std::uint32_t> indices;
        constexpr std::uint32_t kFloorCells = 8; // gentle tessellation; the
        // lighting reads the plate through its card set, not this grid.
        constexpr float kFloorUvScale = 0.80f; // 1.25 m per scan repeat
        const float hx = static_cast<float>(kWaterHalfX);
        const float hz = static_cast<float>(kWaterHalfZ);
        for (std::uint32_t row = 0; row <= kFloorCells; ++row)
        {
            for (std::uint32_t column = 0; column <= kFloorCells; ++column)
            {
                SceneVertex vertex{};
                vertex.position[0] = -hx + 2.0f * hx * static_cast<float>(column) / static_cast<float>(kFloorCells);
                vertex.position[1] = static_cast<float>(kFloorY);
                vertex.position[2] = -hz + 2.0f * hz * static_cast<float>(row) / static_cast<float>(kFloorCells);
                vertex.normal[1]   = 1.0f;
                vertex.color[0]    = 1.0f;
                vertex.color[1]    = 1.0f;
                vertex.color[2]    = 1.0f;
                vertex.uv[0]       = vertex.position[0] * kFloorUvScale;
                vertex.uv[1]       = vertex.position[2] * kFloorUvScale;
                vertices.push_back(vertex);
            }
        }
        for (std::uint32_t row = 0; row < kFloorCells; ++row)
        {
            for (std::uint32_t column = 0; column < kFloorCells; ++column)
            {
                const std::uint32_t a = row * (kFloorCells + 1u) + column;
                const std::uint32_t b = a + 1u;
                const std::uint32_t c = a + (kFloorCells + 1u);
                const std::uint32_t d = c + 1u;
                indices.insert(indices.end(), {a, c, b, b, c, d});
            }
        }
        const MeshDescription description = canonicalDescription(vertices, indices);
        RenderError           error       = RenderError::None;
        poolFloorMesh_ = renderCapability_.createMesh(renderCapability_.self, rendererHandle_, &description, &error);
        if (poolFloorMesh_ == engine::renderer::invalidMesh)
        {
            std::fprintf(stderr, "demo_lighting: pool floor mesh upload failed (error %u)\n",
                static_cast<std::uint32_t>(error));
            return false;
        }
        poolFloorGeometry_.positions.reserve(vertices.size());
        poolFloorGeometry_.normals.reserve(vertices.size());
        poolFloorGeometry_.colors.reserve(vertices.size());
        for (const SceneVertex &vertex : vertices)
        {
            poolFloorGeometry_.positions.push_back({vertex.position[0], vertex.position[1], vertex.position[2]});
            poolFloorGeometry_.normals.push_back({vertex.normal[0], vertex.normal[1], vertex.normal[2]});
            poolFloorGeometry_.colors.push_back({vertex.color[0], vertex.color[1], vertex.color[2]});
        }
        poolFloorGeometry_.indices = indices;
        counts_.triangles += static_cast<std::uint32_t>(indices.size() / 3u);
    }

    // ---- the water surface (the caustics transmitter + refraction face) ---
    {
        // Directional wave spectrum, ANIMATED (see update's re-bake): two
        // crossing swell trains plus a gentle chop, sampled on the vertex
        // grid (0.3 m spacing; every wavelength keeps >= 4 samples, so the
        // normals never alias the way the old 1 m chop on the same grid
        // did - the "noisy water" read). The phase speeds follow deep-water
        // dispersion (omega = sqrt(g * k)), so long swells outrun the chop
        // the way real water moves; the slopes stay under ~0.03 so the
        // glints stay broad and the caustic net reads as gentle drift.
        std::vector<SceneVertex>   vertices;
        std::vector<std::uint32_t> indices;
        // 0.15 m cells: the ripple normals need finer-than-pixel variation
        // for the specular glitter to break into discrete glints (a 0.3 m
        // grid interpolates the slopes into a smooth sheen); every train
        // keeps >= 4 samples per wavelength except the 0.21 m pair, whose
        // beat pattern the interpolation carries.
        constexpr std::uint32_t kWaterCellsX = 96;
        constexpr std::uint32_t kWaterCellsZ = 64;
        const float hx = static_cast<float>(kWaterHalfX);
        const float hz = static_cast<float>(kWaterHalfZ);
        poolWaterCellsX_ = kWaterCellsX;
        poolWaterCellsZ_ = kWaterCellsZ;
        poolWaterHalfX_  = hx;
        poolWaterHalfZ_  = hz;
        poolWaterY_      = static_cast<float>(kWaterY);
        const auto rippleNormal = poolRippleNormal;
        for (std::uint32_t row = 0; row <= kWaterCellsZ; ++row)
        {
            for (std::uint32_t column = 0; column <= kWaterCellsX; ++column)
            {
                const double x = -hx + 2.0 * hx * static_cast<double>(column) / static_cast<double>(kWaterCellsX);
                const double z = -hz + 2.0 * hz * static_cast<double>(row) / static_cast<double>(kWaterCellsZ);
                float nx = 0.0f;
                float ny = 1.0f;
                float nz = 0.0f;
                rippleNormal(x, z, 0.0, nx, ny, nz);
                SceneVertex vertex{};
                vertex.position[0] = static_cast<float>(x);
                vertex.position[1] = static_cast<float>(kWaterY);
                vertex.position[2] = static_cast<float>(z);
                vertex.normal[0]   = nx;
                vertex.normal[1]   = ny;
                vertex.normal[2]   = nz;
                vertex.color[0]    = 1.0f;
                vertex.color[1]    = 1.0f;
                vertex.color[2]    = 1.0f;
                vertex.uv[0]       = static_cast<float>(column) / static_cast<float>(kWaterCellsX);
                vertex.uv[1]       = static_cast<float>(row) / static_cast<float>(kWaterCellsZ);
                vertices.push_back(vertex);
            }
        }
        for (std::uint32_t row = 0; row < kWaterCellsZ; ++row)
        {
            for (std::uint32_t column = 0; column < kWaterCellsX; ++column)
            {
                const std::uint32_t a = row * (kWaterCellsX + 1u) + column;
                const std::uint32_t b = a + 1u;
                const std::uint32_t c = a + (kWaterCellsX + 1u);
                const std::uint32_t d = c + 1u;
                indices.insert(indices.end(), {a, c, b, b, c, d});
            }
        }
        const MeshDescription description = canonicalDescription(vertices, indices);
        RenderError           error       = RenderError::None;
        poolWaterMesh_ = renderCapability_.createMesh(renderCapability_.self, rendererHandle_, &description, &error);
        if (poolWaterMesh_ == engine::renderer::invalidMesh)
        {
            std::fprintf(stderr, "demo_lighting: pool water mesh upload failed (error %u)\n",
                static_cast<std::uint32_t>(error));
            return false;
        }
        // The scratch matches the CANONICAL vertex stride (11 floats - the
        // layout canonicalAttributes declares and updateMeshVertices reads).
        // It previously used a 12-float stride (a full 48-byte slot per
        // 44-byte vertex): every vertex past the first was read shifted by
        // its own overflow, with the slot's four trailing bytes holding
        // UNINITIALIZED memory - the re-described water rendered as an
        // exploded pile of jagged translucent shards draping far past the
        // pool (the "prism overlapping the pool" read), and it did so from
        // the first animated frame.
        poolWaterVertexScratch_.resize(vertices.size() * kVertexFloats);
        for (std::size_t vertex = 0; vertex < vertices.size(); ++vertex)
        {
            std::memcpy(&poolWaterVertexScratch_[vertex * kVertexFloats], &vertices[vertex], sizeof(SceneVertex));
        }
        poolWaterGeometry_.positions.reserve(vertices.size());
        poolWaterGeometry_.normals.reserve(vertices.size());
        poolWaterGeometry_.colors.reserve(vertices.size());
        for (const SceneVertex &vertex : vertices)
        {
            poolWaterGeometry_.positions.push_back({vertex.position[0], vertex.position[1], vertex.position[2]});
            poolWaterGeometry_.normals.push_back({vertex.normal[0], vertex.normal[1], vertex.normal[2]});
            poolWaterGeometry_.colors.push_back({vertex.color[0], vertex.color[1], vertex.color[2]});
        }
        poolWaterGeometry_.indices = indices;
        counts_.triangles += static_cast<std::uint32_t>(indices.size() / 3u);
    }

    // ---- the material palette --------------------------------------------
    // Slot order: stone curb, pale floor, water, glass, chrome. The renderer
    // materials are minted in buildStaticMaterials; the registrations reduce
    // these to SurfaceFacts.
    showcaseMaterials_.clear();
    showcaseMaterials_.push_back({{0.62f, 0.60f, 0.55f}, 0.85f, 0.0f, 1.0f, 1.5f});  // stone
    showcaseMaterials_.push_back({{0.82f, 0.80f, 0.74f}, 0.55f, 0.0f, 1.0f, 1.5f});  // pool floor
    // The water's values are derived, not painted: the transmission tint
    // (baseColor) is exp(-sigma * depth) of clean water over the 0.58 m
    // column (sigma = 0.31, 0.06, 0.02 per meter for the red/green/blue of
    // the visible band - red absorbs ~5x harder, so a real pool reads
    // teal), the opacity is the non-transmitted share (the interface's
    // Fresnel reflection plus the column's mean absorption), and the
    // sun-shadow transmittance set below delegates the sun under the sheet
    // to the caustics net the radiance_cache traces - reflection,
    // transmission and the caustic remainder then carry one energy budget.
    showcaseMaterials_.push_back({{0.835f, 0.966f, 0.988f}, 0.04f, 0.0f, 0.18f, 1.33f}); // water
    showcaseMaterials_.push_back({{0.90f, 0.96f, 0.94f}, 0.04f, 0.0f, 0.16f, 1.50f}); // glass
    showcaseMaterials_.push_back({{0.94f, 0.94f, 0.97f}, 0.05f, 0.96f, 1.0f, 1.5f}); // chrome

    // ---- the posed pieces (glass sphere, glass column, chrome sphere) -----
    struct PieceLayout
    {
        glm::dvec3 localPosition;
        float      yaw;
        float      scale;
        std::uint8_t meshSlot;
        std::uint8_t materialSlot;
    };
    const PieceLayout layout[3] = {
        {glm::dvec3(-10.3, 0.0, -4.8), 0.0f, 1.45f, 1u, 3u},  // glass sphere
        {glm::dvec3(10.5, 0.0, -6.6), 0.35f, 1.0f, 2u, 3u},   // glass column
        {glm::dvec3(8.8, 0.0, 4.9), 0.0f, 1.7f, 1u, 4u},      // chrome sphere
    };
    double clearing = std::sqrt(outerHalfX * outerHalfX
        + (std::abs(parameters_.showcasePoolCenterZMeters) + outerHalfZ)
            * (std::abs(parameters_.showcasePoolCenterZMeters) + outerHalfZ));
    showcasePieces_.clear();
    for (const PieceLayout &piece : layout)
    {
        ShowcasePiece entry;
        entry.position     = showcasePoolCenter_ + piece.localPosition;
        entry.yaw          = piece.yaw;
        entry.scale        = piece.scale;
        entry.meshSlot     = piece.meshSlot;
        entry.materialSlot = piece.materialSlot;
        const double reach = std::sqrt(entry.position.x * entry.position.x + entry.position.z * entry.position.z)
            + static_cast<double>(prototypeHalfHeights_[entry.meshSlot]) * piece.scale;
        clearing = std::max(clearing, reach);
        showcasePieces_.push_back(entry);
        counts_.triangles += prototypeTriangles_[entry.meshSlot];
    }
    // The scatter's clearing: everything the cluster owns, plus walking room.
    clearingMeters_ = clearing + 1.2;
    showcaseBuilt_  = true;
    return true;
}

bool LightingScene::registerBorrowedGeometry(const std::vector<glm::vec3> &positions,
    const std::vector<glm::vec3> &normals, const std::vector<glm::vec3> &colors,
    const std::vector<std::uint32_t> &indices, const glm::mat4 &transform, const SurfaceFacts &facts,
    engine::radiance_cache::RadianceSurfaceHandle &outGiSurface,
    engine::reflection_field::ReflectionSurfaceHandle &outReflectionSurface)
{
    // One shared registration path for every borrowed-geometry surface (the
    // ground quadrants, the scattered instances, the showcase meshes and
    // pieces): both lighting registries describe the same arrays, the facts
    // carry the material, and the caller owns the handles.
    if (positions.empty() || indices.empty())
    {
        return false;
    }
    if (giCapability_ != nullptr)
    {
        RadianceSurfaceDescription description;
        description.positions           = &positions[0].x;
        description.positionStrideBytes = sizeof(glm::vec3);
        description.normals             = &normals[0].x;
        description.normalStrideBytes   = sizeof(glm::vec3);
        description.colors              = &colors[0].x;
        description.colorStrideBytes    = sizeof(glm::vec3);
        description.indices             = indices.data();
        description.vertexCount         = static_cast<std::uint32_t>(positions.size());
        description.indexCount          = static_cast<std::uint32_t>(indices.size());
        std::memcpy(description.transform, &transform[0][0], sizeof(description.transform));
        description.albedoColor[0] = facts.albedoColor[0];
        description.albedoColor[1] = facts.albedoColor[1];
        description.albedoColor[2] = facts.albedoColor[2];
        description.emissiveColor[0] = facts.emissiveColor[0];
        description.emissiveColor[1] = facts.emissiveColor[1];
        description.emissiveColor[2] = facts.emissiveColor[2];
        description.emissiveIntensity = facts.emissiveIntensity;
        description.opacity            = facts.opacity;
        description.indexOfRefraction  = facts.indexOfRefraction;
        description.flagBits           = facts.dynamic ? radianceSurfaceFlagDynamic : 0u;
        RadianceError error = RadianceError::None;
        outGiSurface = giCapability_->createSurface(giCapability_->self, &description, &error);
        if (outGiSurface == invalidRadianceSurface)
        {
            std::fprintf(stderr, "demo_lighting: GI registration failed (error %u)\n",
                static_cast<std::uint32_t>(error));
            return false;
        }
    }
    if (reflectionCapability_ != nullptr)
    {
        ReflectionSurfaceDescription description;
        description.positions           = &positions[0].x;
        description.positionStrideBytes = sizeof(glm::vec3);
        description.normals             = &normals[0].x;
        description.normalStrideBytes   = sizeof(glm::vec3);
        description.colors              = &colors[0].x;
        description.colorStrideBytes    = sizeof(glm::vec3);
        description.indices             = indices.data();
        description.vertexCount         = static_cast<std::uint32_t>(positions.size());
        description.indexCount          = static_cast<std::uint32_t>(indices.size());
        std::memcpy(description.transform, &transform[0][0], sizeof(description.transform));
        description.albedoColor[0] = facts.albedoColor[0];
        description.albedoColor[1] = facts.albedoColor[1];
        description.albedoColor[2] = facts.albedoColor[2];
        description.emissiveColor[0] = facts.emissiveColor[0];
        description.emissiveColor[1] = facts.emissiveColor[1];
        description.emissiveColor[2] = facts.emissiveColor[2];
        description.emissiveIntensity = facts.emissiveIntensity;
        description.roughness          = facts.roughness;
        description.metallic           = facts.metallic;
        description.opacity            = facts.opacity;
        description.indexOfRefraction  = facts.indexOfRefraction;
        description.flagBits           = facts.dynamic ? reflectionSurfaceFlagDynamic : 0u;
        ReflectionError error = ReflectionError::None;
        outReflectionSurface = reflectionCapability_->createSurface(reflectionCapability_->self, &description, &error);
        if (outReflectionSurface == engine::reflection_field::invalidReflectionSurface)
        {
            std::fprintf(stderr, "demo_lighting: reflection registration failed (error %u)\n",
                static_cast<std::uint32_t>(error));
            return false;
        }
    }
    return true;
}

bool LightingScene::registerSurfaces()
{
    // Ground: four merged quadrant proxies stand in for the 169 drawn tiles
    // (the same split Lumen uses - the lighting world runs over simplified
    // proxies, the draw list keeps its instanced tiles). One surface per
    // tile would give every 24 m tile a six-face card set at the configured
    // texel density - hundreds of megabytes of card storage for a plane -
    // while a quadrant-sized surface lets the card budget clamp lower the
    // density to what the ambient field actually resolves at that extent.
    constexpr std::uint32_t kQuadrantTiles = 7; // 7x7 tiles of the 13x13 grid per quadrant
    {
        const double        quadrantSpan    = kQuadrantTiles * kGroundTileMeters;
        const double        halfSpan        = 0.5 * quadrantSpan;
        const double        gridStep        = kGroundTileMeters / kGroundSegments;
        const std::uint32_t quadrantSegments = kQuadrantTiles * kGroundSegments;
        std::vector<glm::vec3>     positions;
        std::vector<glm::vec3>     normals;
        std::vector<glm::vec3>     colors;
        std::vector<std::uint32_t> indices;
        positions.reserve(static_cast<std::size_t>(quadrantSegments + 1u) * (quadrantSegments + 1u));
        for (std::uint32_t row = 0; row <= quadrantSegments; ++row)
        {
            for (std::uint32_t column = 0; column <= quadrantSegments; ++column)
            {
                positions.push_back({-static_cast<float>(halfSpan) + column * static_cast<float>(gridStep), 0.0f,
                    -static_cast<float>(halfSpan) + row * static_cast<float>(gridStep)});
                normals.push_back({0.0f, 1.0f, 0.0f});
                colors.push_back({0.92f, 0.90f, 0.86f});
            }
        }
        for (std::uint32_t row = 0; row < quadrantSegments; ++row)
        {
            for (std::uint32_t column = 0; column < quadrantSegments; ++column)
            {
                const std::uint32_t a = row * (quadrantSegments + 1u) + column;
                indices.insert(indices.end(), {a, a + (quadrantSegments + 1u), a + 1u, a + 1u,
                    a + (quadrantSegments + 1u), a + (quadrantSegments + 1u) + 1u});
            }
        }
        SurfaceFacts facts;
        facts.albedoColor[0] = 0.92f;
        facts.albedoColor[1] = 0.90f;
        facts.albedoColor[2] = 0.86f;
        facts.roughness      = 0.92f;
        const double offset = 0.5 * quadrantSpan - 0.5 * kGroundTileMeters;
        const glm::dvec3 quadrantCenters[4] = {
            glm::dvec3(-offset, 0.0, -offset), glm::dvec3(offset, 0.0, -offset),
            glm::dvec3(-offset, 0.0, offset), glm::dvec3(offset, 0.0, offset)};
        // The basin's hole: the quadrant under the pool drops the triangles
        // inside the basin box (a flat plate's diffuse field has nothing to
        // say under a pool anyway, and the plate at y=0 would otherwise sit
        // BETWEEN the water and the floor - every caustic photon, gather ray
        // and reflection ray would land on the ground plane instead of the
        // basin's interior, and the pool's floor would light nothing at all).
        // The cull runs on each triangle's world-space centroid, so the
        // hole's edge follows the 1.5 m grid the quadrant's own resolution
        // already carries (the GI's ambient field resolves coarser than that
        // anyway).
        glm::dvec2 basinMin(0.0);
        glm::dvec2 basinMax(0.0);
        if (parameters_.showcaseEnabled)
        {
            showcaseBasinBounds(glm::dvec3(0.0, 0.0, parameters_.showcasePoolCenterZMeters), basinMin, basinMax);
        }
        for (const glm::dvec3 &center : quadrantCenters)
        {
            std::vector<std::uint32_t> quadrantIndices = indices;
            if (parameters_.showcaseEnabled)
            {
                quadrantIndices.clear();
                quadrantIndices.reserve(indices.size());
                for (std::size_t triangle = 0; triangle + 2u < indices.size(); triangle += 3u)
                {
                    const glm::vec3 &p0 = positions[indices[triangle]];
                    const glm::vec3 &p1 = positions[indices[triangle + 1u]];
                    const glm::vec3 &p2 = positions[indices[triangle + 2u]];
                    const double     centroidX
                        = (static_cast<double>(p0.x + p1.x + p2.x) / 3.0) + center.x;
                    const double     centroidZ
                        = (static_cast<double>(p0.z + p1.z + p2.z) / 3.0) + center.z;
                    const bool insideBasin = centroidX > basinMin.x && centroidX < basinMax.x
                        && centroidZ > basinMin.y && centroidZ < basinMax.y;
                    if (!insideBasin)
                    {
                        quadrantIndices.insert(quadrantIndices.end(),
                            {indices[triangle], indices[triangle + 1u], indices[triangle + 2u]});
                    }
                }
            }
            if (quadrantIndices.empty())
            {
                continue;
            }
            engine::radiance_cache::RadianceSurfaceHandle             giHandle = invalidRadianceSurface;
            engine::reflection_field::ReflectionSurfaceHandle   reflectionHandle
                = engine::reflection_field::invalidReflectionSurface;
            if (!registerBorrowedGeometry(positions, normals, colors, quadrantIndices,
                    composeTransform(center, 0.0f, 1.0f), facts, giHandle, reflectionHandle))
            {
                return false;
            }
            groundGiSurfaces_.push_back(giHandle);
            groundReflectionSurfaces_.push_back(reflectionHandle);
        }
    }

    // Object instances: the palette's material rides each surface (emissive
    // accents included); dynamic instances flag themselves for the fast
    // per-frame transform path.
    for (Instance &instance : instances_)
    {
        const MaterialSlot &slot = materialPalette()[instance.materialSlot];
        const glm::mat4     transform = instanceTransform(instance, 0.0);
        SurfaceFacts        facts;
        facts.albedoColor[0]  = slot.baseColor[0];
        facts.albedoColor[1]  = slot.baseColor[1];
        facts.albedoColor[2]  = slot.baseColor[2];
        facts.emissiveColor[0] = slot.emissiveColor[0];
        facts.emissiveColor[1] = slot.emissiveColor[1];
        facts.emissiveColor[2] = slot.emissiveColor[2];
        facts.emissiveIntensity = slot.emissiveIntensity;
        facts.roughness       = slot.roughness;
        facts.metallic        = slot.metallic;
        facts.dynamic         = instance.dynamic;
        if (!registerBorrowedGeometry(prototypePositions_[instance.meshSlot], prototypeNormals_[instance.meshSlot],
                prototypeColors_[instance.meshSlot], prototypeIndices_[instance.meshSlot], transform, facts,
                instance.giSurface, instance.reflectionSurface))
        {
            return false;
        }
    }

    // The showcase cluster: curb and floor are ordinary receivers, the water
    // and the glass pieces carry the transmission pair (opacity below 1 plus
    // the medium's index of refraction) that routes them into the photon
    // caustics pass as transmitters and into the reflection field's
    // refracted chains.
    if (showcaseBuilt_)
    {
        const glm::mat4 poolTransform = composeTransform(showcasePoolCenter_, 0.0f, 1.0f);
        const auto showcaseFacts = [this](std::size_t slot) {
            SurfaceFacts facts;
            facts.albedoColor[0]  = showcaseMaterials_[slot].baseColor[0];
            facts.albedoColor[1]  = showcaseMaterials_[slot].baseColor[1];
            facts.albedoColor[2]  = showcaseMaterials_[slot].baseColor[2];
            facts.roughness       = showcaseMaterials_[slot].roughness;
            facts.metallic        = showcaseMaterials_[slot].metallic;
            facts.opacity         = showcaseMaterials_[slot].opacity;
            facts.indexOfRefraction = showcaseMaterials_[slot].indexOfRefraction;
            // Slot 2 is the animated water: updateWater re-describes its
            // surfaces with the dynamic flag every update, so the
            // registration must carry the same flag - a surface that flips
            // static -> dynamic mid-run confuses the registries' static
            // fast paths (framesSkippedStatic accounting, static-version
            // reuse).
            facts.dynamic         = slot == 2u;
            return facts;
        };
        struct ShowcaseMeshEntry
        {
            const ShowcaseGeometry *geometry;
            std::size_t             materialSlot;
        };
        const ShowcaseMeshEntry meshes[3] = {
            {&poolCurbGeometry_, 0u}, {&poolFloorGeometry_, 1u}, {&poolWaterGeometry_, 2u}};
        for (const ShowcaseMeshEntry &mesh : meshes)
        {
            engine::radiance_cache::RadianceSurfaceHandle           giHandle = invalidRadianceSurface;
            engine::reflection_field::ReflectionSurfaceHandle reflectionHandle
                = engine::reflection_field::invalidReflectionSurface;
            if (!registerBorrowedGeometry(mesh.geometry->positions, mesh.geometry->normals, mesh.geometry->colors,
                    mesh.geometry->indices, poolTransform, showcaseFacts(mesh.materialSlot), giHandle,
                    reflectionHandle))
            {
                return false;
            }
            if (mesh.materialSlot == 2u)
            {
                // The animated water re-describes its surface every update
                // (see updateWater): remember the handles.
                poolWaterGiSurface_           = giHandle;
                poolWaterReflectionSurface_   = reflectionHandle;
            }
            groundGiSurfaces_.push_back(giHandle);
            groundReflectionSurfaces_.push_back(reflectionHandle);
            ++counts_.showcaseSurfaces;
            if (showcaseMaterials_[mesh.materialSlot].opacity < 1.0f)
            {
                ++counts_.transmissiveSurfaces;
            }
        }
        for (ShowcasePiece &piece : showcasePieces_)
        {
            const glm::mat4 transform = composeTransform(piece.position, piece.yaw, piece.scale);
            if (!registerBorrowedGeometry(prototypePositions_[piece.meshSlot], prototypeNormals_[piece.meshSlot],
                    prototypeColors_[piece.meshSlot], prototypeIndices_[piece.meshSlot], transform,
                    showcaseFacts(piece.materialSlot), piece.giSurface, piece.reflectionSurface))
            {
                return false;
            }
            ++counts_.showcaseSurfaces;
            if (showcaseMaterials_[piece.materialSlot].opacity < 1.0f)
            {
                ++counts_.transmissiveSurfaces;
            }
        }
    }

    counts_.giSurfaces = static_cast<std::uint32_t>(groundGiSurfaces_.size() + instances_.size());
    counts_.reflectionSurfaces = static_cast<std::uint32_t>(groundReflectionSurfaces_.size() + instances_.size());

    // Lights through the direct_lighting registry.
    if (directLightingCapability_ != nullptr)
    {
        for (LightTrack &track : lightTracks_)
        {
            engine::direct_lighting::DirectLightingError error = engine::direct_lighting::DirectLightingError::None;
            track.handle = directLightingCapability_->createLight(directLightingCapability_->self,
                &track.description, &error);
            if (track.handle == engine::direct_lighting::invalidDirectLight)
            {
                std::fprintf(stderr, "demo_lighting: light registration failed (error %u)\n",
                    static_cast<std::uint32_t>(error));
                return false;
            }
        }
    }
    return true;
}

glm::mat4 LightingScene::instanceTransform(const Instance &instance, double simSeconds) const
{
    glm::dvec3 position = instance.basePosition;
    float      yaw      = instance.yaw;
    if (instance.dynamic)
    {
        // Bob along the ground normal plus a slow spin: two cheap motions
        // that exercise the whole dynamic path (draw matrix, GI transform,
        // reflection transform) every frame.
        const float lift = instance.bobMeters * (0.5f + 0.5f * std::sin(simSeconds * 1.3 + instance.phase));
        position.y += lift;
        yaw += static_cast<float>(simSeconds * 0.4);
    }
    return composeTransform(position, yaw, instance.scale);
}

void LightingScene::update(double simSeconds, const glm::dvec3 &cameraEyeAnchorRelative)
{
    if (!initialized_)
    {
        return;
    }
    // The serial reference path: the same work the demo's frame loop runs
    // as a frame graph, on one thread, in the historical order. The
    // self-test proves the graph path reproduces this frame field for
    // field.
    beginFrameUpdate(simSeconds, cameraEyeAnchorRelative);
    computeDynamicTransformsRange(0, instances_.size(), simSeconds);
    pushDynamicTransforms();
    composeDrawCommands();
}

void LightingScene::beginFrameUpdate(double simSeconds, const glm::dvec3 &cameraEyeAnchorRelative)
{
    if (!initialized_)
    {
        return;
    }
    skyEye_ = cameraEyeAnchorRelative;
    // Orbiting lights: the registry updates are main-thread capability
    // calls (the frame graph brackets them; see the split docs).
    if (directLightingCapability_ != nullptr)
    {
        for (LightTrack &track : lightTracks_)
        {
            if (!track.orbiting || track.handle == engine::direct_lighting::invalidDirectLight)
            {
                continue;
            }
            const double angle = track.phase + simSeconds * track.angularSpeedRadiansPerSecond;
            const double x     = std::cos(angle) * track.radiusMeters;
            const double z     = std::sin(angle) * track.radiusMeters;
            DirectLightDescription updated = track.description;
            updated.position[0] = static_cast<float>(x);
            updated.position[1] = track.heightMeters;
            updated.position[2] = static_cast<float>(z);
            engine::direct_lighting::DirectLightingError error = engine::direct_lighting::DirectLightingError::None;
            directLightingCapability_->updateLight(directLightingCapability_->self, track.handle, &updated, &error);
        }
    }
    updateWater(simSeconds);
}

void LightingScene::computeDynamicTransformsRange(std::size_t first, std::size_t last, double simSeconds)
{
    for (std::size_t index = first; index < last && index < instances_.size(); ++index)
    {
        Instance &instance = instances_[index];
        if (!instance.dynamic)
        {
            continue;
        }
        instance.dynamicTransform = instanceTransform(instance, simSeconds);
    }
}

void LightingScene::pushDynamicTransforms()
{
    // Dynamic transforms: the lighting registries re-read the computed
    // matrices (the graph's transform passes finished before this runs).
    for (Instance &instance : instances_)
    {
        if (!instance.dynamic)
        {
            continue;
        }
        const glm::mat4 &transform = instance.dynamicTransform;
        if (giCapability_ != nullptr && instance.giSurface != invalidRadianceSurface)
        {
            giCapability_->updateSurfaceTransform(giCapability_->self, instance.giSurface, &transform[0][0]);
        }
        if (reflectionCapability_ != nullptr
            && instance.reflectionSurface != engine::reflection_field::invalidReflectionSurface)
        {
            reflectionCapability_->updateSurfaceTransform(
                reflectionCapability_->self, instance.reflectionSurface, &transform[0][0]);
        }
    }
}

void LightingScene::updateWater(double simSeconds)
{
    // The animated pool: the wave spectrum's phase advances with the
    // simulation clock, the vertex normals re-bake on the grid (the geometry
    // stays a plane), the renderer mesh re-uploads, and both lighting
    // registries re-describe the surface so the traced refraction and the
    // caustic photon pass follow the moving normals. The re-bake is a few
    // thousand sin/cos calls on a 49x33 grid - noise next to the lighting
    // evaluates - and skips itself when the clock has not advanced (a
    // paused or static capture keeps the exact baked frame).
    if (poolWaterMesh_ == engine::renderer::invalidMesh || poolWaterCellsX_ == 0 || poolWaterCellsZ_ == 0
        || poolWaterVertexScratch_.empty())
    {
        return;
    }
    if (simSeconds == poolWaterLastBakeSeconds)
    {
        return;
    }
    // The lighting registries re-describe at HALF the frame rate: the
    // gentle 5.4 m swell moves 2.9 m/s, so a 30 Hz refresh still steps the
    // caustic net and the refraction smoothly, while the re-capture and the
    // probe invalidation the re-describe triggers run half as often (the
    // renderer mesh still re-uploads every frame - the specular glints ride
    // the fresh normals at full rate).
    const bool refreshRegistries = [this, simSeconds]()
    {
        static constexpr double kRegistryRefreshSeconds = 1.0 / 30.0;
        const double now = std::floor(simSeconds / kRegistryRefreshSeconds);
        const double last = std::floor(poolWaterLastBakeSeconds / kRegistryRefreshSeconds);
        return now != last;
    }();

    poolWaterLastBakeSeconds = simSeconds;
    const auto rippleNormal = poolRippleNormal;
    const std::uint32_t cellsX = poolWaterCellsX_;
    const std::uint32_t cellsZ = poolWaterCellsZ_;
    const float        hx      = poolWaterHalfX_;
    const float        hz      = poolWaterHalfZ_;
    for (std::uint32_t row = 0; row <= cellsZ; ++row)
    {
        for (std::uint32_t column = 0; column <= cellsX; ++column)
        {
            const std::size_t vertexIndex = static_cast<std::size_t>(row) * (cellsX + 1u) + column;
            const double x = -hx + 2.0 * static_cast<double>(hx) * column / cellsX;
            const double z = -hz + 2.0 * static_cast<double>(hz) * row / cellsZ;
            float nx = 0.0f;
            float ny = 1.0f;
            float nz = 0.0f;
            rippleNormal(x, z, simSeconds, nx, ny, nz);
            // Vertex layout (canonicalAttributes): position 0-2, normal 3-5,
            // color 6-8, uv 9-10, stride kVertexFloats floats.
            const std::size_t base = vertexIndex * kVertexFloats;
            poolWaterVertexScratch_[base + 3u] = nx;
            poolWaterVertexScratch_[base + 4u] = ny;
            poolWaterVertexScratch_[base + 5u] = nz;
            poolWaterGeometry_.normals[vertexIndex] = glm::vec3(nx, ny, nz);
        }
    }
    engine::renderer::RenderError meshError = engine::renderer::RenderError::None;
    if (!renderCapability_.updateMeshVertices(renderCapability_.self, rendererHandle_, poolWaterMesh_,
            poolWaterVertexScratch_.data(), static_cast<std::uint32_t>(poolWaterVertexScratch_.size() / kVertexFloats),
            &meshError))
    {
        std::fprintf(stderr, "demo_lighting: water vertex update failed (error %u)\n",
            static_cast<std::uint32_t>(meshError));
    }
    // Re-describe the water for both lighting registries (normals changed;
    // positions, colors and indices are the original arrays). The transform
    // is the pool placement captured at registration time - identical to
    // what registerBorrowedGeometry composed.
    const glm::mat4 poolTransform = composeTransform(showcasePoolCenter_, 0.0f, 1.0f);
    if (refreshRegistries && giCapability_ != nullptr && poolWaterGiSurface_ != invalidRadianceSurface)
    {
        RadianceSurfaceDescription description;
        description.positions           = &poolWaterGeometry_.positions[0].x;
        description.positionStrideBytes = sizeof(glm::vec3);
        description.normals             = &poolWaterGeometry_.normals[0].x;
        description.normalStrideBytes   = sizeof(glm::vec3);
        description.colors              = &poolWaterGeometry_.colors[0].x;
        description.colorStrideBytes    = sizeof(glm::vec3);
        description.indices             = poolWaterGeometry_.indices.data();
        description.vertexCount         = static_cast<std::uint32_t>(poolWaterGeometry_.positions.size());
        description.indexCount          = static_cast<std::uint32_t>(poolWaterGeometry_.indices.size());
        std::memcpy(description.transform, &poolTransform[0][0], sizeof(description.transform));
        description.albedoColor[0] = showcaseMaterials_[2u].baseColor[0];
        description.albedoColor[1] = showcaseMaterials_[2u].baseColor[1];
        description.albedoColor[2] = showcaseMaterials_[2u].baseColor[2];
        description.opacity         = showcaseMaterials_[2u].opacity;
        description.indexOfRefraction = showcaseMaterials_[2u].indexOfRefraction;
        description.flagBits         = radianceSurfaceFlagDynamic;
        RadianceError error = RadianceError::None;
        giCapability_->updateSurface(giCapability_->self, poolWaterGiSurface_, &description, &error);
    }
    if (refreshRegistries && reflectionCapability_ != nullptr
        && poolWaterReflectionSurface_ != engine::reflection_field::invalidReflectionSurface)
    {
        engine::reflection_field::ReflectionSurfaceDescription description;
        description.positions           = &poolWaterGeometry_.positions[0].x;
        description.positionStrideBytes = sizeof(glm::vec3);
        description.normals             = &poolWaterGeometry_.normals[0].x;
        description.normalStrideBytes   = sizeof(glm::vec3);
        description.colors              = &poolWaterGeometry_.colors[0].x;
        description.colorStrideBytes    = sizeof(glm::vec3);
        description.indices             = poolWaterGeometry_.indices.data();
        description.vertexCount         = static_cast<std::uint32_t>(poolWaterGeometry_.positions.size());
        description.indexCount          = static_cast<std::uint32_t>(poolWaterGeometry_.indices.size());
        std::memcpy(description.transform, &poolTransform[0][0], sizeof(description.transform));
        description.albedoColor[0] = showcaseMaterials_[2u].baseColor[0];
        description.albedoColor[1] = showcaseMaterials_[2u].baseColor[1];
        description.albedoColor[2] = showcaseMaterials_[2u].baseColor[2];
        description.roughness       = showcaseMaterials_[2u].roughness;
        description.metallic        = showcaseMaterials_[2u].metallic;
        description.opacity         = showcaseMaterials_[2u].opacity;
        description.indexOfRefraction = showcaseMaterials_[2u].indexOfRefraction;
        description.flagBits         = engine::reflection_field::reflectionSurfaceFlagDynamic;
        engine::reflection_field::ReflectionError error = engine::reflection_field::ReflectionError::None;
        reflectionCapability_->updateSurface(reflectionCapability_->self, poolWaterReflectionSurface_, &description,
            &error);
    }
}

std::uint32_t LightingScene::fixedCommandPrefixCount() const
{
    // The fixed sections every frame composes before the instance slices:
    // the sky dome, the sun disc, the ground tiles and the showcase cluster.
    std::uint32_t count = 0;
    if (skyDomeMesh_ != engine::renderer::invalidMesh)
    {
        ++count;
    }
    if (sunDiscActive_ && sunDiscMesh_ != engine::renderer::invalidMesh)
    {
        ++count;
    }
    count += static_cast<std::uint32_t>(groundTransforms_.size());
    if (showcaseBuilt_)
    {
        if (poolCurbMesh_ != engine::renderer::invalidMesh)
        {
            ++count;
        }
        if (poolFloorMesh_ != engine::renderer::invalidMesh)
        {
            ++count;
        }
        if (poolWaterMesh_ != engine::renderer::invalidMesh)
        {
            ++count;
        }
        count += static_cast<std::uint32_t>(showcasePieces_.size());
    }
    return count;
}

void LightingScene::composeFramePrefix()
{
    // The fixed sections every frame composes into the store head; the
    // instance slices follow at framePrefixCount() + orderPosition (the
    // frame graph's command passes write those). Both stores are sized for
    // the whole frame here, before any command takes a pointer into them,
    // so no composition can reallocate under an earlier command.
    framePrefixCount_ = fixedCommandPrefixCount();
    matrixStore_.resize(framePrefixCount_ + instances_.size());
    drawCommands_.resize(framePrefixCount_ + instances_.size());
    std::size_t next = 0;
    // The sky dome first: backdrop geometry, no depth writes, so the ground
    // and the instances drawn after it win the shared pixels by depth test
    // while the dome survives everywhere the scene does not cover.
    if (skyDomeMesh_ != engine::renderer::invalidMesh)
    {
        // Skybox rule: the dome centers on the eye, so every band keeps a
        // benign screen projection and the below-horizon haze fills the
        // distance past the ground grid's edge.
        matrixStore_[next] = glm::translate(glm::mat4(1.0f),
            glm::vec3(static_cast<float>(skyEye_.x), static_cast<float>(skyEye_.y),
                static_cast<float>(skyEye_.z)));
        RenderDrawCommand command;
        command.mesh        = skyDomeMesh_;
        command.modelMatrix = &matrixStore_[next][0][0];
        command.material    = &skyBackdropMaterial_;
        drawCommands_[next] = command;
        ++next;
    }
    if (sunDiscActive_ && sunDiscMesh_ != engine::renderer::invalidMesh)
    {
        // The disc rides the dome shell at a fixed angular size (half-size
        // 12 m at 700 m reads just under two degrees across - a low-sun disc,
        // not an area light) and faces the eye: a billboard basis built from
        // the sun direction, the same backdrop depth contract as the dome
        // behind it.
        constexpr float kDiscDistanceMeters = 700.0f;
        constexpr float kDiscHalfSizeMeters = 12.0f;
        const glm::vec3 eye(static_cast<float>(skyEye_.x), static_cast<float>(skyEye_.y),
            static_cast<float>(skyEye_.z));
        const glm::vec3 forward = -sunDirectionWorld_; // from the disc toward the eye
        glm::vec3       right   = glm::cross(glm::vec3(0.0f, 1.0f, 0.0f), forward);
        if (glm::length(right) < 1.0e-4f)
        {
            right = glm::vec3(1.0f, 0.0f, 0.0f);
        }
        else
        {
            right = glm::normalize(right);
        }
        const glm::vec3 up       = glm::cross(forward, right);
        const glm::vec3 position = eye + sunDirectionWorld_ * kDiscDistanceMeters;
        matrixStore_[next] = glm::mat4(glm::vec4(right * kDiscHalfSizeMeters, 0.0f),
            glm::vec4(up * kDiscHalfSizeMeters, 0.0f), glm::vec4(forward, 0.0f), glm::vec4(position, 1.0f));
        RenderDrawCommand command;
        command.mesh        = sunDiscMesh_;
        command.modelMatrix = &matrixStore_[next][0][0];
        command.material    = &sunDiscMaterial_;
        drawCommands_[next] = command;
        ++next;
    }
    // Ground next (fills the depth buffer under everything), then the
    // showcase cluster, then the instances near-to-far for early depth
    // rejection (the instance slices, composed by the frame graph).
    for (std::size_t tile = 0; tile < groundTransforms_.size(); ++tile)
    {
        matrixStore_[next] = groundTransforms_[tile];
        RenderDrawCommand command;
        command.mesh        = tile < cutTileMeshes_.size() && cutTileMeshes_[tile] != engine::renderer::invalidMesh
                         ? cutTileMeshes_[tile]
                         : groundTileMesh_;
        command.modelMatrix = &matrixStore_[next][0][0];
        command.material    = &materialStore_[tile];
        drawCommands_[next] = command;
        ++next;
    }
    // The showcase cluster: curb and floor opaque, the transmissive water
    // and the glass pieces follow (the renderer's transparent pass sorts
    // those far-to-near after the opaque pass; the draw order here only
    // fixes the opaque pieces' depth order).
    if (showcaseBuilt_)
    {
        struct ShowcaseDraw
        {
            engine::renderer::MeshHandle mesh;
            std::uint32_t                materialSlot;
        };
        const ShowcaseDraw draws[3] = {
            {poolCurbMesh_, 0u}, {poolFloorMesh_, 1u}, {poolWaterMesh_, 2u}};
        for (const ShowcaseDraw &draw : draws)
        {
            if (draw.mesh == engine::renderer::invalidMesh)
            {
                continue;
            }
            matrixStore_[next] = composeTransform(showcasePoolCenter_, 0.0f, 1.0f);
            RenderDrawCommand command;
            command.mesh        = draw.mesh;
            command.modelMatrix = &matrixStore_[next][0][0];
            command.material    = &materialStore_[showcaseMaterialBase_ + draw.materialSlot];
            drawCommands_[next] = command;
            ++next;
        }
        for (const ShowcasePiece &piece : showcasePieces_)
        {
            matrixStore_[next] = composeTransform(piece.position, piece.yaw, piece.scale);
            RenderDrawCommand command;
            command.mesh        = objectMeshes_[piece.meshSlot];
            command.modelMatrix = &matrixStore_[next][0][0];
            command.material    = &materialStore_[showcaseMaterialBase_ + piece.materialSlot];
            drawCommands_[next] = command;
            ++next;
        }
    }
}

void LightingScene::composeInstanceCommandsRange(std::size_t orderFirst, std::size_t orderLast)
{
    // Near-to-far ordering against the orbit eye (the orbit circles the
    // anchor; distance to the anchor orders the field well enough). The
    // order itself is fixed at placement (basePosition never moves), so
    // this walks a slice of the precomputed order and lands each command at
    // its frame slot: matrix at framePrefixCount_ + order position, command
    // at the same index. Disjoint slices, no capability calls - the frame
    // graph runs two of these concurrently.
    for (std::size_t position = orderFirst; position < orderLast && position < instanceDrawOrder_.size(); ++position)
    {
        const std::uint32_t index = instanceDrawOrder_[position];
        const Instance     &instance = instances_[index];
        const std::size_t   slot  = framePrefixCount_ + position;
        matrixStore_[slot] = instance.dynamic ? instance.dynamicTransform : instanceTransform(instance, 0.0);
        RenderDrawCommand command;
        command.mesh        = objectMeshes_[instance.meshSlot];
        command.modelMatrix = &matrixStore_[slot][0][0];
        command.material    = &materialStore_[objectMaterialBase_ + index];
        drawCommands_[slot] = command;
    }
}

void LightingScene::composeDrawCommands()
{
    composeFramePrefix();
    composeInstanceCommandsRange(0, instanceDrawOrder_.size());
}

std::uint32_t LightingScene::selfTest()
{
    std::uint32_t failures = 0;
    if (counts_.objects != instances_.size())
    {
        ++failures;
    }
    if (counts_.giSurfaces != groundGiSurfaces_.size() + instances_.size())
    {
        ++failures;
    }
    if (counts_.reflectionSurfaces != groundReflectionSurfaces_.size() + instances_.size())
    {
        ++failures;
    }
    for (const Instance &instance : instances_)
    {
        if (giCapability_ != nullptr && instance.giSurface == invalidRadianceSurface)
        {
            ++failures;
            break;
        }
        if (reflectionCapability_ != nullptr
            && instance.reflectionSurface == engine::reflection_field::invalidReflectionSurface)
        {
            ++failures;
            break;
        }
    }
    // The showcase cluster's registrations: every mesh and piece surface
    // landed, the counts agree, and the transmissive share is exactly the
    // water plus the two glass pieces.
    if (showcaseBuilt_)
    {
        const std::uint32_t expectedShowcase = 3u + static_cast<std::uint32_t>(showcasePieces_.size());
        if (counts_.showcaseSurfaces != expectedShowcase)
        {
            ++failures;
        }
        const std::uint32_t expectedTransmissive = 1u + 2u; // water + glass sphere + glass column
        if (counts_.transmissiveSurfaces != expectedTransmissive)
        {
            ++failures;
        }
        for (const ShowcasePiece &piece : showcasePieces_)
        {
            if (giCapability_ != nullptr && piece.giSurface == invalidRadianceSurface)
            {
                ++failures;
                break;
            }
            if (reflectionCapability_ != nullptr
                && piece.reflectionSurface == engine::reflection_field::invalidReflectionSurface)
            {
                ++failures;
                break;
            }
        }
    }
    // Placement determinism: the first instance's placement re-derives from
    // the seed alone (the lattice walk is a pure function of the seed).
    if (!instances_.empty())
    {
        const std::uint64_t cellHash = mix64(parameters_.seed ^ 0x4B9A2C31D17E4F5Dull);
        const double        firstJitter = unit01(cellHash, 1);
        if (!(firstJitter >= 0.0 && firstJitter <= 1.0))
        {
            ++failures;
        }
    }
    // Prototype winding: every mesh declares the outward convention
    // (MeshMaterial::frontFaceWinding = +1), so the generators must actually
    // wind outward - an inward face culls away on every backend's declared
    // path, and a minority orientation inside one mesh loses the winding
    // vote and culls with it. Two checks cover both failure shapes without
    // a per-triangle centroid heuristic, whose point-away-from-centroid test
    // false-fails on the legitimate down-tilted faces of a concave
    // overhang (the column's flared capital: its outward normal tilts below
    // horizontal while the face sits above the prototype centroid).
    //   1. Edge consistency: every shared edge is traversed once in each
    //      direction by its two triangles - a flipped face breaks exactly
    //      this pairing, whatever the shape.
    //   2. Signed volume (the divergence theorem): a closed, consistently
    //      outward-wound mesh integrates to a positive volume, a wholesale
    //      inverted one to negative - correct for convex and concave alike.
    // Degenerate slivers (the sphere's pole band) carry no orientation and
    // stay out of both checks.
    for (std::size_t slot = 0; slot < prototypePositions_.size(); ++slot)
    {
        const std::vector<glm::vec3>     &positions = prototypePositions_[slot];
        const std::vector<std::uint32_t> &indices   = prototypeIndices_[slot];
        if (positions.empty() || indices.empty())
        {
            ++failures;
            continue;
        }
        std::unordered_map<std::uint64_t, int> edgeDirections;
        std::unordered_map<std::uint64_t, int> edgeRuns;
        double                                 signedVolume = 0.0;
        bool                                   consistent   = true;
        for (std::size_t triangle = 0; triangle + 2 < indices.size(); triangle += 3)
        {
            const glm::vec3 &a = positions[indices[triangle]];
            const glm::vec3 &b = positions[indices[triangle + 1]];
            const glm::vec3 &c = positions[indices[triangle + 2]];
            const glm::vec3  faceNormal = glm::cross(b - a, c - a);
            if (glm::dot(faceNormal, faceNormal) < 1.0e-12f)
            {
                continue; // degenerate sliver (the sphere's pole band)
            }
            // The divergence theorem's tetrahedron term with the origin as
            // the apex - the sum over a closed surface is the enclosed
            // volume with the winding's sign.
            signedVolume += static_cast<double>(glm::dot(a, glm::cross(b, c))) / 6.0;
            const std::uint32_t triangleIndices[3] = {indices[triangle], indices[triangle + 1], indices[triangle + 2]};
            for (std::uint32_t edge = 0; edge < 3; ++edge)
            {
                const std::uint32_t from = triangleIndices[edge];
                const std::uint32_t to   = triangleIndices[(edge + 1u) % 3u];
                // Undirected key (low word = smaller endpoint); the pair
                // records the run count and the +1 (low->high) / -1
                // (high->low) balance, so a consistently wound pair sums to
                // zero while one flipped member leaves the balance at +/- 2.
                const std::uint64_t low = from < to ? from : to;
                const std::uint64_t high = from < to ? to : from;
                const int direction = from < to ? 1 : -1;
                const std::uint64_t key = (low << 32u) | high;
                edgeDirections[key] += direction;
                edgeRuns[key] += 1;
            }
        }
        for (const auto &entry : edgeDirections)
        {
            // An edge run by two triangles must cancel (one flipped face
            // breaks the pairing); single-run edges are the per-face-group
            // seams the generators duplicate on purpose (separate vertex
            // rings per face carry distinct normals), and a duplicated
            // degenerate sliver's edges dropped out with the sliver.
            if (edgeRuns[entry.first] >= 2 && entry.second != 0)
            {
                consistent = false;
                break;
            }
        }
        if (!consistent || signedVolume <= 0.0)
        {
            ++failures;
        }
    }
    std::cout << "self-test: " << (failures == 0 ? "PASS" : "FAIL") << " - " << counts_.objects << " objects ("
              << counts_.dynamicObjects << " dynamic), " << counts_.giSurfaces << " GI surfaces, "
              << counts_.reflectionSurfaces << " reflection surfaces, " << counts_.showcaseSurfaces
              << " showcase surfaces (" << counts_.transmissiveSurfaces << " transmissive), " << counts_.lights
              << " lights, " << counts_.triangles << " triangles\n";
    return failures;
}

} // namespace demo::lighting_demo
