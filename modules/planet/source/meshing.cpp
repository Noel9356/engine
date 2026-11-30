// Chunk meshing implementation (see meshing.hpp).
//
// The marching-cubes lookup tables (Bourke, public domain) live in
// marching_cubes_tables.hpp; the algorithm below consumes them through the
// detail namespace.

#include <cstdint>
#include <engine/planet/meshing.hpp>

#include <engine/planet/density.hpp>
#include <engine/planet/params.hpp>
#include <engine/planet/types.hpp>
#include "marching_cubes_tables.hpp"
#include "lattice_math.hpp"

#include <engine/planet/fbm.hpp>
#include <engine/planet/flat_key_map.hpp>
#include <engine/planet/noise.hpp>

#include <algorithm>
#include <array>
#include <cassert>
#include <cmath>
#include <limits>
#include <vector>

namespace engine
{
namespace planet
{
namespace
{

// Bourke corner numbering: 0..3 ring the low face counterclockwise, 4..7 the
// high face. Bit c of a cell's cube index refers to this corner.
inline void cornerOffset(std::uint32_t corner, std::uint32_t &dx, std::uint32_t &dy, std::uint32_t &dz)
{
    switch (corner)
    {
    case 0: dx = 0; dy = 0; dz = 0; break;
    case 1: dx = 1; dy = 0; dz = 0; break;
    case 2: dx = 1; dy = 1; dz = 0; break;
    case 3: dx = 0; dy = 1; dz = 0; break;
    case 4: dx = 0; dy = 0; dz = 1; break;
    case 5: dx = 1; dy = 0; dz = 1; break;
    case 6: dx = 1; dy = 1; dz = 1; break;
    default: dx = 0; dy = 1; dz = 1; break; // 7
    }
}

// Dedup key for an edge between two padded-grid points a step apart on
// `axis` within one surface group (local to one chunk's build). The group
// rides the top bits: vertices at a surface-group boundary exist once per
// group, so the texture sets never share a vertex whose UV scale (or, later,
// texture-dependent data) would disagree.
inline std::uint64_t edgeKey(std::uint32_t ax, std::uint32_t ay, std::uint32_t az, std::uint32_t axis, std::uint32_t group)
{
    return (static_cast<std::uint64_t>(axis) << 61) | (static_cast<std::uint64_t>(group) << 59)
         | (static_cast<std::uint64_t>(ax) << 39) | (static_cast<std::uint64_t>(ay) << 19)
         | static_cast<std::uint64_t>(az);
}

// Canonical endpoints of a marching-cubes edge: lexicographic minimum first.
// Every cell that shares the edge (in this chunk or the neighbor's) sees the
// same (a, b) pair, so interpolated positions and dedup keys agree.
inline void canonicalEdge(std::uint32_t pax, std::uint32_t pay, std::uint32_t paz, std::uint32_t pbx, std::uint32_t pby,
    std::uint32_t pbz, std::uint32_t &ax, std::uint32_t &ay, std::uint32_t &az, std::uint32_t &bx, std::uint32_t &by,
    std::uint32_t &bz, std::uint32_t &axis)
{
    ax = pax; ay = pay; az = paz;
    bx = pbx; by = pby; bz = pbz;
    if (pbx < pax || (pbx == pax && pby < pay) || (pbx == pax && pby == pay && pbz < paz))
    {
        ax = pbx; ay = pby; az = pbz;
        bx = pax; by = pay; bz = paz;
    }
    axis = ax != bx ? 0u : (ay != by ? 1u : 2u);
}

// Shared marching-cubes cell walk for the terrain and water passes below.
// The two passes differ in their field (terrain density vs the signed
// distance to the sea sphere), their cell domain (the terrain pass extends
// into conforming apron cells), their vertex assembly (shaded climate
// albedo vs water depth tint) and their triangle orientation (fixed winding
// vs radial auto-orient); everything else - corner classification, edge
// canonicalization, zero-crossing interpolation, edge-vertex dedup and the
// case-table walk - is this one implementation. The five callables keep the
// shared walk free of per-cell virtual or std::function dispatch:
//   cellActive(cx, cy, cz) -> bool - whether the cell marches at all;
//   cellGroup(cx, cy, cz) -> std::uint32_t - the surface group the cell's
//     triangles belong to (terrain pass: ground vs rock; water pass: 0);
//   skipCell(cubeIndex, buriedMin) -> bool - fully solid/air cells, and
//     (for the water pass, which passes the terrain grid as buriedField)
//     cells buried under the terrain surface;
//   makeVertex(aX, aY, aZ, bX, bY, bZ, edgeAxis, t, point, group) ->
//     std::uint32_t - assembles the vertex for a newly seen edge crossing
//       and returns its slot in the pass's vertex buffer;
//   emitTriangle(cubeIndex, slotVertex, group) - pushes the case table's
//     triangles for the cell.
// `buriedField` (optional) is sampled alongside the field so skipCell can
// reason about the other pass's values; nullptr skips the extra reads.
template <typename CellActive, typename CellGroup, typename SkipCell, typename MakeVertex, typename EmitTriangle>
void marchCells(const std::vector<double> &field, const std::vector<double> *buriedField, std::int64_t minCell,
    std::int64_t maxCell, const std::array<double, 64 + 3> &axisX, const std::array<double, 64 + 3> &axisY,
    const std::array<double, 64 + 3> &axisZ, std::uint32_t paddedN, FlatKeyMap<std::uint32_t> &vertexForEdge,
    CellActive &&cellActive, CellGroup &&cellGroup, SkipCell &&skipCell, MakeVertex &&makeVertex,
    EmitTriangle &&emitTriangle)
{
    const std::size_t strideY = paddedN;
    const std::size_t strideZ = static_cast<std::size_t>(paddedN) * paddedN;
    const auto sampleGrid = [&field, strideY, strideZ](std::uint32_t px, std::uint32_t py, std::uint32_t pz)
    {
        return field[static_cast<std::size_t>(px) + strideY * py + strideZ * pz];
    };
    const auto sampleBuried = [&buriedField, strideY, strideZ](std::uint32_t px, std::uint32_t py, std::uint32_t pz)
    {
        return (*buriedField)[static_cast<std::size_t>(px) + strideY * py + strideZ * pz];
    };

    for (std::int64_t cz = minCell; cz <= maxCell; ++cz)
    {
        for (std::int64_t cy = minCell; cy <= maxCell; ++cy)
        {
            for (std::int64_t cx = minCell; cx <= maxCell; ++cx)
            {
                if (!cellActive(cx, cy, cz))
                {
                    continue;
                }
                double        cornerDensity[8];
                double        minBuried = 1.0e30;
                std::uint32_t cubeIndex = 0;
                for (std::uint32_t corner = 0; corner < 8; ++corner)
                {
                    std::uint32_t dx, dy, dz;
                    cornerOffset(corner, dx, dy, dz);
                    const std::uint32_t px = static_cast<std::uint32_t>(cx + 1 + dx);
                    const std::uint32_t py = static_cast<std::uint32_t>(cy + 1 + dy);
                    const std::uint32_t pz = static_cast<std::uint32_t>(cz + 1 + dz);
                    cornerDensity[corner] = sampleGrid(px, py, pz);
                    if (buriedField != nullptr)
                    {
                        minBuried = std::min(minBuried, sampleBuried(px, py, pz));
                    }
                    if (cornerDensity[corner] > 0.0)
                    {
                        cubeIndex |= 1u << corner;
                    }
                }
                if (skipCell(cubeIndex, minBuried))
                {
                    continue;
                }
                const std::uint32_t group = cellGroup(cx, cy, cz);

                std::uint32_t slotVertex[12];
                for (std::uint32_t slot = 0; slot < 12; ++slot)
                {
                    slotVertex[slot] = 0xFFFFFFFFu;
                }

                const std::uint32_t edges = detail::kEdgeTable[cubeIndex];
                for (std::uint32_t slot = 0; slot < 12; ++slot)
                {
                    if ((edges & (1u << slot)) == 0)
                    {
                        continue;
                    }
                    std::uint32_t adx, ady, adz, bdx, bdy, bdz;
                    cornerOffset(detail::kEdgeCorners[slot][0], adx, ady, adz);
                    cornerOffset(detail::kEdgeCorners[slot][1], bdx, bdy, bdz);
                    std::uint32_t aX, aY, aZ, bX, bY, bZ, edgeAxis;
                    canonicalEdge(cx + 1 + adx, cy + 1 + ady, cz + 1 + adz, cx + 1 + bdx, cy + 1 + bdy, cz + 1 + bdz,
                        aX, aY, aZ, bX, bY, bZ, edgeAxis);

                    const std::uint64_t key = edgeKey(aX, aY, aZ, edgeAxis, group);
                    const std::uint32_t *vertexSlot = vertexForEdge.find(key);
                    if (vertexSlot != nullptr)
                    {
                        slotVertex[slot] = *vertexSlot;
                    }
                    else
                    {
                        const double densityA = sampleGrid(aX, aY, aZ);
                        const double densityB = sampleGrid(bX, bY, bZ);
                        // The conforming boundary values can make the two
                        // endpoint densities identical (locally flat coarse
                        // field): the raw division would yield inf/NaN and
                        // the degenerate triangle then spans the whole screen
                        // in the software rasterizer. Clamp the crossing into
                        // the edge; legit crossings already sit in [0, 1].
                        const double denominator = densityA - densityB;
                        const double t        = std::abs(denominator) < 1.0e-12
                                                  ? 0.5
                                                  : std::clamp(densityA / denominator, 0.0, 1.0);

                        // aX/aY/aZ can legitimately be 0 for EXTENDED
                        // apron-cell edges; the axis tables are indexed
                        // directly (they include the apron range).
                        const Vec3 pointA{axisX[aX], axisY[aY], axisZ[aZ]};
                        const Vec3 pointB{axisX[bX], axisY[bY], axisZ[bZ]};
                        const Vec3 point = pointA + (pointB - pointA) * t;

                        const std::uint32_t newSlot
                            = makeVertex(aX, aY, aZ, bX, bY, bZ, edgeAxis, t, point, group);
                        vertexForEdge.findOrInsert(key) = newSlot;
                        slotVertex[slot] = newSlot;
                    }
                }

                emitTriangle(cubeIndex, slotVertex, group);
            }
        }
    }
}

} // namespace

Vec3 chunkCenterMeters(const PlanetGenerationParams &params, const ChunkCoord &coord)
{
    // Deterministic node center: the min corner shifted by half the node
    // size along every axis (same lattice expression as the min corner, so
    // the placement offset stays bit-identical to the vertex frame).
    const double step = chunkStepMeters(params, coord.depth);
    const double half = params.derivedRootHalfMeters;
    const std::int64_t base = static_cast<std::int64_t>(params.leafGridN) / 2;
    return Vec3{-half + step * static_cast<double>(static_cast<std::int64_t>(coord.x) * static_cast<std::int64_t>(params.leafGridN) + base),
        -half + step * static_cast<double>(static_cast<std::int64_t>(coord.y) * static_cast<std::int64_t>(params.leafGridN) + base),
        -half + step * static_cast<double>(static_cast<std::int64_t>(coord.z) * static_cast<std::int64_t>(params.leafGridN) + base)};
}

ChunkMesh buildChunkMesh(const PlanetGenerationParams &params, const DensityField &field, const ChunkCoord &coord,
    const ConformMask &conformMask)
{
    // buildChunkMesh is documented to take validate()d params (the per-axis
    // sample tables below are sized for the largest leaf grid the validator
    // allows); assert the contract so a future unvalidated call path fails
    // loudly instead of writing past the tables.
    assert(params.leafGridN >= 4u && params.leafGridN <= 64u && (params.leafGridN % 2u) == 0u);

    ChunkMesh mesh;

    const std::uint32_t n        = params.leafGridN;
    const std::uint32_t paddedN  = n + 3; // 1-voxel apron on every side
    const std::uint32_t strideY  = paddedN;
    const std::uint32_t strideZ  = paddedN * paddedN;
    const std::size_t   gridSize = static_cast<std::size_t>(paddedN) * paddedN * paddedN;
    // The chunk's own cell population (n^3): the sizing basis for the mesh
    // reservations and the edge-dedup table below.
    const std::uint32_t gridCellCount = n * n * n;
    const double        nodeSize = chunkSizeMeters(params, coord.depth);
    const double        step     = chunkStepMeters(params, coord.depth);
    const double        half     = params.derivedRootHalfMeters;

    // Every sample position is derived from ONE global lattice index along
    // each axis: p = -half + step * (coord * n + innerIndex). Neighbor chunks
    // (same depth or across depths) evaluate the exact same expression with
    // the exact same integers for shared points, so their boundary geometry
    // matches bit-for-bit - no floating point drift, no cracks.
    const auto axisCoordinate = [&](std::uint32_t axisIndex, std::int64_t innerIndex)
    {
        const std::int64_t globalIndex = static_cast<std::int64_t>(static_cast<std::size_t>(axisIndex) * n) + innerIndex;
        return half * -1.0 + step * static_cast<double>(globalIndex);
    };

    // Chunk-local origin for the float vertices: the node center through the
    // one chunkCenterMeters expression, so placement and the vertex frame
    // cannot drift apart. Consumers place chunks with a model matrix; floats
    // stay small at any planet radius.
    const Vec3 center = chunkCenterMeters(params, coord);

    // ---- water placement ---------------------------------------------------------
    // Nodes whose bounding sphere misses the sea shell have no water - and
    // must not pay for the per-point sea-field grid below, so the test runs
    // BEFORE any sampling. (The sea shell is a thin spherical surface; on
    // inland or high-sky chunks the whole water pass is pure overhead.)
    const bool buildWater = params.waterEnabled;
    bool nodeTouchesSea = false;
    if (buildWater)
    {
        const double centerRadius = length(center);
        const double nodeBound    = 0.5 * nodeSize * std::sqrt(3.0);
        const double seaRadius    = params.derivedSeaRadiusMeters;
        nodeTouchesSea = centerRadius - nodeBound <= seaRadius + step && centerRadius + nodeBound >= seaRadius - step;
    }

    // ---- conforming boundary sampling (LOD seam elimination) --------------------------
    //
    // Wherever the material beyond a boundary-plane segment is a rendered leaf
    // one level coarser (flagged per coarse cell in conformMask), the fine
    // chunk's boundary-plane lattice points sample the COARSE LATTICE's
    // trilinear interpolant restricted to the plane (a bilinear over the (up
    // to) four surrounding on-plane coarse samples) instead of the raw field.
    // The plane sits on a coarse lattice plane, and at coarse lattice points
    // the bilinear degenerates to the coarse sample itself - so the fine
    // isoline and the coarse neighbor's chords share their zero crossings on
    // every coarse grid line, and the two surfaces meet without cracks at
    // those crossings.
    //
    // The residual between the crossings (the coarse chord sagitta) is covered
    // by the EXTENSION: the chunk also marches the apron cells just beyond
    // every conforming face, carrying the true surface INTO the coarse
    // neighbor's territory where the neighbor's own surface overlaps it - the
    // two interpenetrate, so no viewing ray can slip between them (see the
    // ConformMask comment in meshing.hpp).
    //
    // Consistency rules (they make the value a global function of the point):
    //  * the far-side coarse cell is derived from GLOBAL indices (floor of the
    //    tangential position, diagonal ring included), so every chunk touching
    //    the point looks up the same cell and decides identically;
    //  * when several planes touch a point (chunk edges/corners) the lowest
    //    conforming AXIS wins, and the bilinear arithmetic only depends on
    //    that axis - identical for every chunk around the point;
    //  * points at even tangential GLOBAL indices are coarse lattice points -
    //    chunk corners (coord * n) are always such points, which pins every
    //    corner to the same value from both sides (with per-depth band
    //    limiting the value is the coarse side's band-limited sample, see
    //    below).
    const double coarseStep  = coord.depth > 0 ? chunkStepMeters(params, coord.depth - 1) : 0.0;
    const bool   conforming  = coord.depth > 0 && conformMask.any();

    // Per-depth band limiting: a marching-cubes lattice resolves at most ~2
    // samples per wavelength, so the field evaluated FOR this chunk must
    // carry no content finer than its own voxel - content below
    // voxel * lodBandLimitFactor fades smoothly to zero (full strength at
    // twice that wavelength). Without this, coarse LOD chunks sample the
    // sub-voxel detail octaves as uncorrelated random values and marching
    // cubes reconstructs them as random spikes - the "spiky globe".
    // The cutoff follows the lattice, not the chunk: any lattice point at
    // depth d is ALWAYS evaluated with cutoff(d), so shared points agree
    // bit-for-bit no matter which chunk samples them. The coarse side of a
    // depth transition uses cutoff(d-1) = 2 * cutoff(d) (its voxel is twice
    // ours), and the conforming machinery copies exactly those values onto
    // the shared plane - including at coarse lattice points, which is why
    // the even-even skip below moved behind the mask check.
    const double ownCutoff    = step * params.lodBandLimitFactor;
    const double coarseCutoff = coord.depth > 0 ? coarseStep * params.lodBandLimitFactor : 0.0;


    // Bilinear evaluation of the coarse lattice interpolant on one boundary
    // plane. (axis, maxSide) identify the plane; perpGlobalFine is the point's
    // global fine index along that axis (always a multiple of n, hence a
    // coarse lattice plane); tangentialGlobalU/V are the other two axes. At
    // coarse lattice points both weights vanish and the bilinear degenerates
    // to the coarse sample itself.
    //
    // Coarse-corner density memo: every conforming plane (and the apron
    // trilinear) re-evaluates the same coarse lattice corners two to eight
    // times, and each evaluation is a full raw-field pass. The memo keys a
    // mixed hash of the coarse indices and stores the indices alongside the
    // density so a (vanishingly rare) hash collision is detected and simply
    // recomputed instead of reused.
    struct CoarseDensityEntry
    {
        std::int64_t x       = 0;
        std::int64_t y       = 0;
        std::int64_t z       = 0;
        double       density = 0.0;
    };
    using CoarseDensityMemo = FlatKeyMap<CoarseDensityEntry>;
    // The memo lives in per-thread scratch like the density grids: a build
    // fully overwrites every entry it reads before any read, so reuse cannot
    // leak state between builds, and conforming chunks stop paying an
    // allocation per chunk.
    thread_local CoarseDensityMemo coarseDensityMemoScratch(1024);
    CoarseDensityMemo &coarseDensityMemo = coarseDensityMemoScratch;
    coarseDensityMemo.clear();
    const auto coarseDensityAt = [&](std::int64_t coarseX, std::int64_t coarseY, std::int64_t coarseZ) -> double
    {
        // splitMix64 mutates its state parameter, so the mixed coordinates are
        // materialized into locals before each pass.
        std::uint64_t mixedU = static_cast<std::uint64_t>(coarseY) * 0xC2B2AE3D27D4EB4Full
                             ^ static_cast<std::uint64_t>(coarseZ) * 0x165667B19E3779F9ull;
        mixedU = splitMix64(mixedU) ^ static_cast<std::uint64_t>(coarseX) * 0x9E3779B97F4A7C15ull;
        const std::uint64_t mixed = splitMix64(mixedU);
        if (const CoarseDensityEntry *cached = coarseDensityMemo.find(mixed))
        {
            if (cached->x == coarseX && cached->y == coarseY && cached->z == coarseZ)
                return cached->density;
            // Hash collision with a different lattice point (probability
            // is negligible, but the exact field value matters):
            // recompute without disturbing the cached entry.
            const Vec3 corner{-half + coarseStep * static_cast<double>(coarseX),
                -half + coarseStep * static_cast<double>(coarseY),
                -half + coarseStep * static_cast<double>(coarseZ)};
            return field.densityAt(corner, coarseCutoff, true);
        }
        CoarseDensityEntry &entry = coarseDensityMemo.findOrInsert(mixed);
        entry.x                   = coarseX;
        entry.y                   = coarseY;
        entry.z                   = coarseZ;
        const Vec3 corner{-half + coarseStep * static_cast<double>(coarseX),
            -half + coarseStep * static_cast<double>(coarseY), -half + coarseStep * static_cast<double>(coarseZ)};
        entry.density = field.densityAt(corner, coarseCutoff, true);
        return entry.density;
    };
    const auto coarsePlaneDensity = [&](std::uint32_t axis, std::int64_t perpGlobalFine, std::int64_t tangentialGlobalU,
                                        std::int64_t tangentialGlobalV) -> double
    {
        const std::int64_t perpCoarse = perpGlobalFine >> 1;
        const std::int64_t coarseU0   = tangentialGlobalU >> 1;
        const std::int64_t coarseV0   = tangentialGlobalV >> 1;
        const double       weightU    = (tangentialGlobalU & 1) != 0 ? 0.5 : 0.0;
        const double       weightV    = (tangentialGlobalV & 1) != 0 ? 0.5 : 0.0;

        // Per-axis coarse indices of the four surrounding on-plane coarse
        // lattice points: the perpendicular axis sits at perpCoarse; the
        // tangential axes span coarseU0/u1 and coarseV0/v1. A zero weight
        // degenerates to the coarse sample itself.
        const std::int64_t u1 = coarseU0 + ((tangentialGlobalU & 1) != 0 ? 1 : 0);
        const std::int64_t v1 = coarseV0 + ((tangentialGlobalV & 1) != 0 ? 1 : 0);
        const std::uint32_t axisU  = axis == 0 ? 1u : 0u;
        const std::uint32_t axisV  = axis == 2 ? 1u : 2u;
        std::int64_t        cornerCoarse[4][3] = {};
        const auto          fillCornerCoarse   = [&](std::int64_t (&corner)[3], std::int64_t u, std::int64_t v)
        {
            corner[axis]  = perpCoarse;
            corner[axisU] = u;
            corner[axisV] = v;
        };
        fillCornerCoarse(cornerCoarse[0], coarseU0, coarseV0);
        fillCornerCoarse(cornerCoarse[1], u1, coarseV0);
        fillCornerCoarse(cornerCoarse[2], coarseU0, v1);
        fillCornerCoarse(cornerCoarse[3], u1, v1);

        if (weightV == 0.0)
        {
            const double d0 = coarseDensityAt(cornerCoarse[0][0], cornerCoarse[0][1], cornerCoarse[0][2]);
            const double d1 = coarseDensityAt(cornerCoarse[1][0], cornerCoarse[1][1], cornerCoarse[1][2]);
            return d0 + (d1 - d0) * weightU;
        }
        if (weightU == 0.0)
        {
            const double d0 = coarseDensityAt(cornerCoarse[0][0], cornerCoarse[0][1], cornerCoarse[0][2]);
            const double d1 = coarseDensityAt(cornerCoarse[2][0], cornerCoarse[2][1], cornerCoarse[2][2]);
            return d0 + (d1 - d0) * weightV;
        }
        const double d00 = coarseDensityAt(cornerCoarse[0][0], cornerCoarse[0][1], cornerCoarse[0][2]);
        const double d10 = coarseDensityAt(cornerCoarse[1][0], cornerCoarse[1][1], cornerCoarse[1][2]);
        const double d01 = coarseDensityAt(cornerCoarse[2][0], cornerCoarse[2][1], cornerCoarse[2][2]);
        const double d11 = coarseDensityAt(cornerCoarse[3][0], cornerCoarse[3][1], cornerCoarse[3][2]);
        return d00 * (1.0 - weightU) * (1.0 - weightV) + d10 * weightU * (1.0 - weightV)
             + d01 * (1.0 - weightU) * weightV + d11 * weightU * weightV;
    };

    // Trilinear evaluation of the coarse lattice interpolant at an arbitrary
    // planet-local point - the natural continuation of the conforming field
    // BEYOND the boundary plane, used for the apron points of the extension
    // strip. Its far boundary then matches the coarse neighbor's chords to
    // within the chord error of the smooth bilinear field, instead of the
    // (much larger) chord error of the raw field.
    const auto coarseTrilinear = [&](const Vec3 &p) -> double
    {
        const double scaled[3] = {(p.x + half) / coarseStep, (p.y + half) / coarseStep, (p.z + half) / coarseStep};
        const std::int64_t base[3] = {static_cast<std::int64_t>(std::floor(scaled[0])),
            static_cast<std::int64_t>(std::floor(scaled[1])), static_cast<std::int64_t>(std::floor(scaled[2]))};
        const double fraction[3] = {scaled[0] - static_cast<double>(base[0]), scaled[1] - static_cast<double>(base[1]),
            scaled[2] - static_cast<double>(base[2])};
        double sum = 0.0;
        for (std::uint32_t corner = 0; corner < 8; ++corner)
        {
            const std::int64_t offset[3] = {corner & 1u, (corner >> 1) & 1u, (corner >> 2) & 1u};
            const double weight = (offset[0] != 0 ? fraction[0] : 1.0 - fraction[0])
                                * (offset[1] != 0 ? fraction[1] : 1.0 - fraction[1])
                                * (offset[2] != 0 ? fraction[2] : 1.0 - fraction[2]);
            sum += weight * coarseDensityAt(base[0] + offset[0], base[1] + offset[1], base[2] + offset[2]);
        }
        return sum;
    };

    // One padded lattice point: local indices in [-1, n+1] per axis plus the
    // point's position. Conforming planes are probed in ascending face order
    // (0:-x 1:+x 2:-y 3:+y 4:-z 5:+z); the first conforming hit - which is
    // also the lowest conforming axis - defines the value. Apron points one
    // step beyond a conforming face carry the coarse trilinear field: they
    // feed the extension strip whose far boundary must meet the coarse
    // neighbor's chords (see coarseTrilinear below).
    const auto samplePoint = [&](std::int64_t lx, std::int64_t ly, std::int64_t lz, const Vec3 &p) -> double
    {
        if (!conforming)
        {
            return field.densityAt(p, ownCutoff, true);
        }
        const std::int64_t globals[3] = {static_cast<std::int64_t>(coord.x) * n + lx,
            static_cast<std::int64_t>(coord.y) * n + ly, static_cast<std::int64_t>(coord.z) * n + lz};
        // Face probe order: axis-major, min side before max side.
        for (std::uint32_t axis = 0; axis < 3; ++axis)
        {
            const std::int64_t chunkBase  = static_cast<std::int64_t>(axis == 0 ? coord.x : axis == 1 ? coord.y : coord.z)
                                          * static_cast<std::int64_t>(n);
            const std::int64_t local      = globals[axis] - chunkBase;
            const bool         minPlane   = local == 0;
            const bool         maxPlane   = local == static_cast<std::int64_t>(n);
            const bool         beyond     = local == -1 || local == static_cast<std::int64_t>(n + 1);
            if (!minPlane && !maxPlane && !beyond)
            {
                continue;
            }
            const std::uint32_t face     = axis * 2u + ((maxPlane || local == static_cast<std::int64_t>(n + 1)) ? 1u : 0u);
            // Tangential axes: x planes span (y, z), y planes span (x, z),
            // z planes span (x, y).
            const std::uint32_t axisU    = axis == 0 ? 1u : 0u;
            const std::uint32_t axisV    = axis == 2 ? 1u : 2u;
            const std::int64_t  globalU  = globals[axisU];
            const std::int64_t  globalV  = globals[axisV];
            if (!minPlane && !maxPlane)
            {
                // Apron point one step beyond a conforming face: it lies in
                // the coarse neighbor's territory and feeds the extension
                // strip, so it carries the coarse trilinear field - the
                // extension's far boundary then meets the coarse chords to
                // within the bilinear chord error.
                const std::uint32_t apronFace = face;
                const std::int64_t apronU = globalU;
                const std::int64_t apronV = globalV;
                const std::int64_t apronChunkU = static_cast<std::int64_t>(axisU == 0 ? coord.x : axisU == 1 ? coord.y : coord.z);
                const std::int64_t apronChunkV = static_cast<std::int64_t>(axisV == 0 ? coord.x : axisV == 1 ? coord.y : coord.z);
                const int apronOffsetU = static_cast<int>(detail::floorDiv(apronU, 2 * n) - apronChunkU / 2);
                const int apronOffsetV = static_cast<int>(detail::floorDiv(apronV, 2 * n) - apronChunkV / 2);
                if (apronOffsetU >= -1 && apronOffsetU <= 1 && apronOffsetV >= -1 && apronOffsetV <= 1
                    && conformBit(conformMask, apronFace, apronOffsetU, apronOffsetV))
                {
                    return coarseTrilinear(p);
                }
                continue;
            }
            if ((globalU & 1) != 0 || (globalV & 1) != 0)
            {
                // The depth-(d-1) octree cell beyond this plane containing the
                // point: floor(global / (2n)) per axis, expressed as an offset
                // from the chunk's own coarse-cell block (a depth-(d-1) cell
                // spans 2n fine steps). Offset 0 governs the face interior;
                // +-1 are the diagonal cells reached by apron overshoot.
                const std::int64_t chunkU = static_cast<std::int64_t>(axisU == 0 ? coord.x : axisU == 1 ? coord.y : coord.z);
                const std::int64_t chunkV = static_cast<std::int64_t>(axisV == 0 ? coord.x : axisV == 1 ? coord.y : coord.z);
                const int offsetU = static_cast<int>(detail::floorDiv(globalU, 2 * n) - chunkU / 2);
                const int offsetV = static_cast<int>(detail::floorDiv(globalV, 2 * n) - chunkV / 2);
                if (offsetU < -1 || offsetU > 1 || offsetV < -1 || offsetV > 1)
                {
                    continue; // outside the 3x3 ring (cannot happen for plane points)
                }
                if (!conformBit(conformMask, face, offsetU, offsetV))
                {
                    continue; // material beyond this segment is not a coarse leaf
                }
                return coarsePlaneDensity(axis, globals[axis], globalU, globalV);
            }
            // Coarse lattice point. On a conforming segment this must be the
            // COARSE side's value (the coarse neighbor evaluates its own
            // lattice with cutoff(d-1); with per-depth band limiting that is
            // no longer "raw exactly"), and coarsePlaneDensity degenerates to
            // exactly that sample. On a non-conforming segment the point is
            // shared with same-depth neighbors that evaluate it at cutoff(d)
            // - the fallthrough below does the same.
            const std::int64_t chunkU = static_cast<std::int64_t>(axisU == 0 ? coord.x : axisU == 1 ? coord.y : coord.z);
            const std::int64_t chunkV = static_cast<std::int64_t>(axisV == 0 ? coord.x : axisV == 1 ? coord.y : coord.z);
            const int offsetU = static_cast<int>(detail::floorDiv(globalU, 2 * n) - chunkU / 2);
            const int offsetV = static_cast<int>(detail::floorDiv(globalV, 2 * n) - chunkV / 2);
            if (offsetU >= -1 && offsetU <= 1 && offsetV >= -1 && offsetV <= 1
                && conformBit(conformMask, face, offsetU, offsetV))
            {
                return coarsePlaneDensity(axis, globals[axis], globalU, globalV);
            }
        }
        return field.densityAt(p, ownCutoff, true);
    };

    // ---- sample the padded grids -------------------------------------------------
    // The grids live in per-thread scratch: a build fully overwrites every
    // element before any read (the loops below cover all gridSize indices),
    // so reuse cannot leak state between builds, and the worker pool stops
    // paying an allocation per chunk for a constant-size buffer.
    thread_local std::vector<double> densitiesScratch;
    thread_local std::vector<double> watersScratch;
    std::vector<double> &densities = densitiesScratch;
    densities.resize(gridSize);
    std::vector<double> &waters = watersScratch;
    waters.clear();
    if (nodeTouchesSea)
    {
        waters.resize(gridSize);
    }
    // Per-axis sample positions, derived once from the same global lattice
    // expression the boundary machinery relies on (bit-identical across
    // chunks at every depth).
    std::array<double, 64 + 3> axisX{};
    std::array<double, 64 + 3> axisY{};
    std::array<double, 64 + 3> axisZ{};
    for (std::uint32_t index = 0; index < paddedN; ++index)
    {
        const std::int64_t inner = static_cast<std::int64_t>(index) - 1;
        axisX[index] = axisCoordinate(coord.x, inner);
        axisY[index] = axisCoordinate(coord.y, inner);
        axisZ[index] = axisCoordinate(coord.z, inner);
    }

    // Debug chunk-border overlay (see the debug keys in params.hpp): a vertex
    // within the configured half-width of its chunk's own boundary plane
    // carries the accent color blended over its shaded color, so every
    // rendered chunk reads as a lit grid cell. The weight is a pure function
    // of the planet-local position against the chunk's lattice faces (the
    // same axis tables the geometry uses), so a vertex shared by neighbor
    // chunks gets the same tint from both sides and the overlay itself never
    // breaks a seam. Geometry, normals and winding are untouched.
    // The accent carries the chunk's LOD depth: coarse chunks read red,
    // fine chunks read blue, so the overlay distinguishes a same-depth grid
    // line from an LOD transition at a glance (the depth spans 0..
    // derivedMaxDepth; the two endpoints sit far apart on the hue wheel from
    // any terrain tone).
    float debugBorderAccent[3] = {0.86f, 0.22f, 0.60f};
    if (coord.depth > 0 && params.derivedMaxDepth > 0)
    {
        const double depthFraction = std::clamp(
            static_cast<double>(coord.depth) / static_cast<double>(params.derivedMaxDepth), 0.0, 1.0);
        const float coarse[3] = {1.0f, 0.28f, 0.12f};
        const float fine[3]   = {0.24f, 0.45f, 1.0f};
        for (std::uint32_t channel = 0; channel < 3; ++channel)
        {
            debugBorderAccent[channel] = static_cast<float>(
                coarse[channel] + (fine[channel] - coarse[channel]) * depthFraction);
        }
    }
    const double debugBorderWidth = params.debugChunkBorders ? std::max(0.05, params.debugChunkBorderWidthMeters) : 0.0;
    // Padded index of the chunk's min/max faces: local index 0 and n.
    const std::uint32_t faceMinIndex = 1u;
    const std::uint32_t faceMaxIndex = n + 1u;
    const auto chunkBorderWeight = [&](const Vec3 &point) -> double
    {
        if (debugBorderWidth <= 0.0)
        {
            return 0.0;
        }
        const double axes[3] = {point.x, point.y, point.z};
        const std::array<double, 64 + 3> *axisTables[3] = {&axisX, &axisY, &axisZ};
        double nearest = std::numeric_limits<double>::max();
        for (std::uint32_t axis = 0; axis < 3; ++axis)
        {
            const std::array<double, 64 + 3> &table = *axisTables[axis];
            const double toMin = std::abs(axes[axis] - table[faceMinIndex]);
            const double toMax = std::abs(axes[axis] - table[faceMaxIndex]);
            nearest = std::min(nearest, std::min(toMin, toMax));
        }
        return 1.0 - smoothstep(0.0, debugBorderWidth, nearest);
    };
    const auto applyDebugBorderTint = [&](float outColor[3], double weight)
    {
        if (weight <= 0.0)
        {
            return;
        }
        // 85% accent leaves 15% of the shaded surface, so the overlay stays
        // readable on snow and water without erasing the terrain texture.
        const double blend = 0.85 * weight;
        for (std::uint32_t channel = 0; channel < 3; ++channel)
        {
            outColor[channel] = static_cast<float>(outColor[channel] + (debugBorderAccent[channel] - outColor[channel]) * blend);
        }
    };

    for (std::uint32_t pz = 0; pz < paddedN; ++pz)
    {
        for (std::uint32_t py = 0; py < paddedN; ++py)
        {
            for (std::uint32_t px = 0; px < paddedN; ++px)
            {
                const std::int64_t ix = static_cast<std::int64_t>(px) - 1;
                const std::int64_t iy = static_cast<std::int64_t>(py) - 1;
                const std::int64_t iz = static_cast<std::int64_t>(pz) - 1;
                const Vec3 p{axisX[px], axisY[py], axisZ[pz]};
                const std::size_t index  = px + strideY * py + strideZ * pz;
                densities[index]         = samplePoint(ix, iy, iz, p);
                if (nodeTouchesSea)
                {
                    waters[index] = params.derivedSeaRadiusMeters - length(p);
                }
            }
        }
    }

    const auto sampleGrid = [&](const std::vector<double> &grid, std::uint32_t px, std::uint32_t py, std::uint32_t pz)
    { return grid[static_cast<std::size_t>(px) + strideY * py + strideZ * pz]; };

    // ---- marching cubes over the inner cells --------------------------------------
    // Terrain surface groups (see meshing.hpp): ground cells and rock cells
    // build into their own vertex/index buffers so consumers can texture the
    // two surface characters differently. The classification is a pure
    // function of the chunk's density grid (the cell gradient's slope against
    // the radial direction), so the same cell lands in the same group in
    // every build of the chunk.
    std::vector<PlanetVertex>                        &vertices = mesh.terrainVertices[terrainSurfaceGroupGround];
    std::vector<std::uint32_t>                       &indices  = mesh.terrainIndices[terrainSurfaceGroupGround];
    // Reserve the typical surface budget up front: a terrain-crossing chunk
    // carries a few thousand vertices, and the growth reallocation of a
    // vector of 44-byte vertices is one of the largest per-chunk costs the
    // build otherwise pays several times. Chunks that end smaller (or empty)
    // only waste a reservation, never an allocation of the full size.
    vertices.reserve(gridCellCount / 2u);
    indices.reserve(static_cast<std::size_t>(gridCellCount) * 6u);
    mesh.terrainVertices[terrainSurfaceGroupRock].reserve(gridCellCount / 8u);
    mesh.terrainIndices[terrainSurfaceGroupRock].reserve(static_cast<std::size_t>(gridCellCount) * 2u);
    // Edge-vertex dedup over the chunk's own lattice points; the flat map is
    // the project's open-addressing table (single cache line per lookup, no
    // node allocations) and the keys are chunk-local. Like the density grids
    // the table lives in per-thread scratch: every slot the build touches is
    // overwritten before any read (findOrInsert seeds new keys), so reuse
    // cannot leak state between builds, and the worker pool stops paying a
    // constant-size allocation per chunk.
    thread_local FlatKeyMap<std::uint32_t> vertexForEdgeScratch(1024);
    FlatKeyMap<std::uint32_t> &vertexForEdge = vertexForEdgeScratch;
    // Size the dedup table for the chunk's real edge population before the
    // first insert: a rugged chunk carries on the order of the grid's cell
    // count in unique edge vertices, and a table that overflows mid-build
    // pays a rehash (reallocation + reinsertion of every entry) at the worst
    // moment. Clearing before the reservation lets the rehash walk an empty
    // table, and the scratch keeps its capacity across builds.
    vertexForEdge.clear();
    vertexForEdge.reserve(gridCellCount);

    // Gradient of the trilinear interpolant at an edge, averaged over the (up
    // to) four cells adjacent to the edge on the canonical side. A single-cell
    // gradient is constant per cell: neighboring vertices then carry different
    // constant normals, and every steep crease speckles with dark cell-sized
    // facets (visible as dotted dark lines along ridges). Averaging the four
    // adjacent cells makes the normal field continuous across cell borders.
    // The canonical min-corner bookkeeping keeps the average a pure function
    // of the edge's global position: the sampled density block (2x3x3 around
    // the canonical corner) always lies inside the 1-voxel apron, so two
    // chunks sharing a boundary edge - at the same depth or across depths -
    // evaluate the exact same numbers and carry bit-identical normals.
    const auto edgeGradient = [&](std::uint32_t ax, std::uint32_t ay, std::uint32_t az, std::uint32_t axis, double outGradient[3])
    {
        const std::uint32_t axisB = axis == 0 ? 1u : 0u; // first non-edge axis
        const std::uint32_t axisC = axis == 2 ? 1u : 2u; // second non-edge axis
        double       sum[3]    = {0.0, 0.0, 0.0};
        std::uint32_t cells    = 0;
        for (std::uint32_t cell = 0; cell < 4; ++cell)
        {
            const std::int64_t offsetB = (cell & 1u) != 0u ? 0 : -1;
            const std::int64_t offsetC = (cell & 2u) != 0u ? 0 : -1;
            double corners[2][2][2];
            bool   valid = true;
            for (std::uint32_t i = 0; i < 2 && valid; ++i)
            {
                for (std::uint32_t j = 0; j < 2 && valid; ++j)
                {
                    for (std::uint32_t k = 0; k < 2 && valid; ++k)
                    {
                        const std::int64_t mapped[3] = {static_cast<std::int64_t>(i), static_cast<std::int64_t>(j) + offsetB,
                            static_cast<std::int64_t>(k) + offsetC};
                        std::int64_t address[3] = {static_cast<std::int64_t>(ax), static_cast<std::int64_t>(ay),
                            static_cast<std::int64_t>(az)};
                        address[axis] += mapped[0];
                        address[axisB] += mapped[1];
                        address[axisC] += mapped[2];
                        if (address[0] < 0 || address[1] < 0 || address[2] < 0 || address[0] > std::int64_t(paddedN - 1)
                            || address[1] > std::int64_t(paddedN - 1) || address[2] > std::int64_t(paddedN - 1))
                        {
                            // The cell block reaches past the padded grid
                            // (edges of the own cells sit one step inside the
                            // apron; edges of EXTENDED apron cells sit on the
                            // grid border): skip this neighbor cell. The skip
                            // pattern is a pure function of the canonical
                            // corner, so every chunk evaluating the same edge
                            // skips identically.
                            valid = false;
                            break;
                        }
                        corners[i][j][k] = sampleGrid(densities, static_cast<std::uint32_t>(address[0]),
                            static_cast<std::uint32_t>(address[1]), static_cast<std::uint32_t>(address[2]));
                    }
                }
            }
            if (!valid)
            {
                continue;
            }
            // Central differences of the trilinear interpolant at the cell
            // center (face-averaged directional derivatives).
            double derivative[3] = {0.0, 0.0, 0.0};
            derivative[axis] = 0.25 * ((corners[1][0][0] + corners[1][0][1] + corners[1][1][0] + corners[1][1][1])
                                     - (corners[0][0][0] + corners[0][0][1] + corners[0][1][0] + corners[0][1][1]));
            derivative[axisB] = 0.25 * ((corners[0][1][0] + corners[0][1][1] + corners[1][1][0] + corners[1][1][1])
                                      - (corners[0][0][0] + corners[0][0][1] + corners[1][0][0] + corners[1][0][1]));
            derivative[axisC] = 0.25 * ((corners[0][0][1] + corners[0][1][1] + corners[1][0][1] + corners[1][1][1])
                                      - (corners[0][0][0] + corners[0][1][0] + corners[1][0][0] + corners[1][1][0]));
            sum[axis]   += derivative[axis];
            sum[axisB]  += derivative[axisB];
            sum[axisC]  += derivative[axisC];
            cells       += 1;
        }
        if (cells == 0)
        {
            outGradient[0] = 0.0;
            outGradient[1] = 0.0;
            outGradient[2] = 0.0;
            return;
        }
        outGradient[axis]  = sum[axis] / (static_cast<double>(cells) * step);
        outGradient[axisB] = sum[axisB] / (static_cast<double>(cells) * step);
        outGradient[axisC] = sum[axisC] / (static_cast<double>(cells) * step);
    };

    // ---- marching cubes -------------------------------------------------------------
    //
    // Own cells [0, n)^3 always march. Apron cells (any index at -1 or n)
    // march ONLY when they touch a conforming face: their surface EXTENDS the
    // chunk one cell layer past the transition into the coarse neighbor's
    // territory, where the neighbor's own surface overlaps it - the
    // interpenetration is what hides the sub-voxel boundary mismatch (see the
    // ConformMask comment in meshing.hpp). Apron cells past non-conforming
    // faces stay unmarched: same-depth neighbors already weld bit-identically,
    // and duplicate geometry there would only cost fill rate.
    const auto cellNeedsMarching = [&](std::int64_t cx, std::int64_t cy, std::int64_t cz) -> bool
    {
        if (cx >= 0 && cx < static_cast<std::int64_t>(n) && cy >= 0 && cy < static_cast<std::int64_t>(n) && cz >= 0
            && cz < static_cast<std::int64_t>(n))
        {
            return true; // own cell
        }
        const std::int64_t cell[3] = {cx, cy, cz};
        for (std::uint32_t axis = 0; axis < 3; ++axis)
        {
            const bool minApron = cell[axis] == -1;
            const bool maxApron = cell[axis] == static_cast<std::int64_t>(n);
            if (!minApron && !maxApron)
            {
                continue;
            }
            const std::uint32_t face = axis * 2u + (maxApron ? 1u : 0u);
            const std::uint32_t axisU = axis == 0 ? 1u : 0u;
            const std::uint32_t axisV = axis == 2 ? 1u : 2u;
            // The apron cell lies within ONE coarse-cell segment per
            // tangential axis; use its minimum corner to find which.
            const std::int64_t chunkU = static_cast<std::int64_t>(axisU == 0 ? coord.x : axisU == 1 ? coord.y : coord.z);
            const std::int64_t chunkV = static_cast<std::int64_t>(axisV == 0 ? coord.x : axisV == 1 ? coord.y : coord.z);
            const std::int64_t globalUMin = chunkU * n + cell[axisU];
            const std::int64_t globalVMin = chunkV * n + cell[axisV];
            const int offsetU = static_cast<int>(detail::floorDiv(globalUMin, 2 * n) - chunkU / 2);
            const int offsetV = static_cast<int>(detail::floorDiv(globalVMin, 2 * n) - chunkV / 2);
            if (offsetU >= -1 && offsetU <= 1 && offsetV >= -1 && offsetV <= 1
                && conformBit(conformMask, face, offsetU, offsetV))
            {
                return true;
            }
        }
        return false;
    };

    // ---- macro-grid climate -----------------------------------------------------------
    //
    // The climate sampler's LOW-FREQUENCY fields (sea-level temperature and
    // humidity, cloud shadows, geologic provinces) vary on landscape scales -
    // thousands of meters, far wider than a leaf chunk - but the raw
    // evaluation costs tens of noise octaves per point. Evaluating them per
    // vertex re-pays that cost thousands of times per chunk for values that
    // barely change across the chunk. Instead the mesher samples them on a
    // coarse grid ANCHORED TO PLANET-LOCAL POSITIONS (stride
    // derivedMacroClimateStrideMeters, a sixteenth of the smallest climate
    // wavelength) and interpolates per vertex:
    //   * the grid is a pure function of position, so a vertex shared by
    //     neighbor chunks reads bit-identical values from either side (the
    //     same guarantee the shared lattice gives the geometry);
    //   * the macro fields band-limit at the grid's OWN stride - the same
    //     cutoff for every chunk depth, like the terrain self-shadow march
    //     pins its band - and every depth evaluates them through the one
    //     interpolation path, so a vertex shared across an LOD transition
    //     (the coarse parent's boundary plane and the fine child's boundary
    //     vertex) evaluates bit-identical values from either depth; the grid
    //     interpolation itself is the low-pass for the values, so coarse
    //     shells still read smooth far-field shade; the ground-scale fields
    //     (albedo jitter, soil and dry patches, rock stripes) keep their
    //     per-vertex band-limit at the consuming chunk's lattice step inside
    //     the climate sampler, preserving the per-depth LOD fade.
    const double macroStride = std::max(1.0, params.derivedMacroClimateStrideMeters);
    // The cutoff rides the macro stride, not the chunk's lattice step: the
    // stride is the resolution the macro values are actually sampled at (the
    // interpolation cannot carry content finer than the corner spacing), and
    // fixing it makes the macro fields depth-independent - every chunk depth
    // evaluating the same point agrees (see climate.hpp's contract and
    // DensityField::terrainSelfShadow, which pins its march cutoff for the
    // same cross-depth reason).
    const double macroCutoff = macroStride;
    // Macro-corner cache over the cell indices (the values the chunk's
    // vertices need). The table lives in per-thread scratch like the density
    // grids and is keyed by the packed lattice cell key (see
    // packLatticeCellKey in lattice_math.hpp - the stride floor in validate()
    // bounds the index range so the packing cannot collide).
    thread_local FlatKeyMap<ClimateMacroSample> macroCornerCache(64);
    macroCornerCache.clear();
    macroCornerCache.reserve(64);
    const auto macroCornerAt = [&](std::int64_t ix, std::int64_t iy, std::int64_t iz, ClimateMacroSample &out)
    {
        if (const ClimateMacroSample *cached
            = macroCornerCache.find(detail::packLatticeCellKey(ix, iy, iz)))
        {
            out = *cached;
            return;
        }
        const Vec3 cornerPosition{static_cast<double>(ix) * macroStride, static_cast<double>(iy) * macroStride,
            static_cast<double>(iz) * macroStride};
        field.macroSampleAt(cornerPosition, macroCutoff, out);
        macroCornerCache.findOrInsert(detail::packLatticeCellKey(ix, iy, iz)) = out;
    };
    // Cache slots for the active cell, hoisted out of the sampler so they
    // live for the whole build (the comment below describes the intent): a
    // chunk far smaller than the stride keeps every vertex inside ONE cell,
    // so the corner samples cache until the cell changes and the per-vertex
    // work collapses to the weight math. Build-local state by design: the
    // corner values are a function of the cell and the field (the band limit
    // is the depth-independent macro stride), so a same-planet rebuild would
    // agree - but the table is per-thread and planet instances change under
    // it, so a table shared between builds would hand one build another
    // planet's climate corners and make the mesh depend on the build order.
    std::int64_t macroCachedCell[3] = {0, 0, 0};
    bool         macroCachedCellValid = false;
    ClimateMacroSample macroCachedCorner[8];
    const auto macroSampleInterpolated = [&](const Vec3 &point, ClimateMacroSample &out)
    {
        // EVERY chunk depth interpolates the same global macro grid: one
        // evaluation path for the whole planet is what makes a vertex shared
        // across an LOD transition bit-identical on both sides (the fine
        // child's boundary vertex and the coarse parent's boundary vertex
        // read the same cells, corners and weights). The coarsest globe
        // shells pay the corner evaluations their few vertices touch rather
        // than one exact evaluation per vertex, because a second path would
        // break that agreement at the depth where it switched.
        // Fractional position inside the macro cell; the floor and the
        // weights are exact doubles derived from the vertex position, so
        // shared vertices agree bit-for-bit on cell and weights.
        const double fx = point.x / macroStride;
        const double fy = point.y / macroStride;
        const double fz = point.z / macroStride;
        const std::int64_t ix = static_cast<std::int64_t>(std::floor(fx));
        const std::int64_t iy = static_cast<std::int64_t>(std::floor(fy));
        const std::int64_t iz = static_cast<std::int64_t>(std::floor(fz));
        if (!macroCachedCellValid || macroCachedCell[0] != ix || macroCachedCell[1] != iy || macroCachedCell[2] != iz)
        {
            macroCornerAt(ix, iy, iz, macroCachedCorner[0]);
            macroCornerAt(ix + 1, iy, iz, macroCachedCorner[1]);
            macroCornerAt(ix, iy + 1, iz, macroCachedCorner[2]);
            macroCornerAt(ix + 1, iy + 1, iz, macroCachedCorner[3]);
            macroCornerAt(ix, iy, iz + 1, macroCachedCorner[4]);
            macroCornerAt(ix + 1, iy, iz + 1, macroCachedCorner[5]);
            macroCornerAt(ix, iy + 1, iz + 1, macroCachedCorner[6]);
            macroCornerAt(ix + 1, iy + 1, iz + 1, macroCachedCorner[7]);
            macroCachedCell[0] = ix;
            macroCachedCell[1] = iy;
            macroCachedCell[2] = iz;
            macroCachedCellValid = true;
        }
        const ClimateMacroSample *c = macroCachedCorner;
        const double tx = fx - static_cast<double>(ix);
        const double ty = fy - static_cast<double>(iy);
        const double tz = fz - static_cast<double>(iz);
        // Trilinear fold without intermediate samples: the five channels
        // accumulate corner values weighted by the separable factors.
        const double w000 = (1.0 - tx) * (1.0 - ty) * (1.0 - tz);
        const double w100 = tx * (1.0 - ty) * (1.0 - tz);
        const double w010 = (1.0 - tx) * ty * (1.0 - tz);
        const double w110 = tx * ty * (1.0 - tz);
        const double w001 = (1.0 - tx) * (1.0 - ty) * tz;
        const double w101 = tx * (1.0 - ty) * tz;
        const double w011 = (1.0 - tx) * ty * tz;
        const double w111 = tx * ty * tz;
        out.temperature01     = c[0].temperature01 * w000 + c[1].temperature01 * w100 + c[2].temperature01 * w010 + c[3].temperature01 * w110
            + c[4].temperature01 * w001 + c[5].temperature01 * w101 + c[6].temperature01 * w011 + c[7].temperature01 * w111;
        out.moisture01        = c[0].moisture01 * w000 + c[1].moisture01 * w100 + c[2].moisture01 * w010 + c[3].moisture01 * w110
            + c[4].moisture01 * w001 + c[5].moisture01 * w101 + c[6].moisture01 * w011 + c[7].moisture01 * w111;
        out.cloudShadow       = c[0].cloudShadow * w000 + c[1].cloudShadow * w100 + c[2].cloudShadow * w010 + c[3].cloudShadow * w110
            + c[4].cloudShadow * w001 + c[5].cloudShadow * w101 + c[6].cloudShadow * w011 + c[7].cloudShadow * w111;
        out.provinceChemistry = c[0].provinceChemistry * w000 + c[1].provinceChemistry * w100 + c[2].provinceChemistry * w010 + c[3].provinceChemistry * w110
            + c[4].provinceChemistry * w001 + c[5].provinceChemistry * w101 + c[6].provinceChemistry * w011 + c[7].provinceChemistry * w111;
        out.provinceCarbonate = c[0].provinceCarbonate * w000 + c[1].provinceCarbonate * w100 + c[2].provinceCarbonate * w010 + c[3].provinceCarbonate * w110
            + c[4].provinceCarbonate * w001 + c[5].provinceCarbonate * w101 + c[6].provinceCarbonate * w011 + c[7].provinceCarbonate * w111;
    };

    // World-space tiling frame for the surface textures (see the UV emission
    // below). The frame is a CONTINUOUS cubemap-style projection: the three
    // axis-plane projections (each dropping the coordinate the surface
    // faces) blend by |normal_axis|^4 weights, so the frame hands over
    // smoothly wherever two axis weights tie instead of switching planes -
    // a hard per-vertex axis pick smeared every diagonal cliff face (the
    // triangles straddling the switch carried mixed-plane coordinates) and
    // tilted flat water onto a vertical plane beyond 45 degrees of
    // latitude. Axis-plane projections of the planet-local position never
    // degenerate (a coordinate is always dropped, never projected against
    // the position's own radial), and the frame stays a pure function of
    // (position, normal, chunk, group - see the anti-repetition frame
    // setup below), so a shared vertex evaluates identical
    // coordinates from either side of a same-depth chunk boundary and the
    // tiling continues across chunks.
    const double tileMeters[terrainSurfaceGroupCount] = {
        std::max(0.1, params.terrainTextureTileMetersGround),
        std::max(0.1, params.terrainTextureTileMetersRock)};
    // Anti-repetition of the tiled frames (see the params' surface texturing
    // section): the per-chunk frame rotation hashes a quarter-turn count per
    // surface group from the planet seed and the chunk address, and the UV
    // warp bends the tile lattice with a low-frequency simplex field that
    // band-limits like every other noise term of the module. Both are pure
    // functions of (position, chunk, group), so a shared vertex still
    // evaluates identical coordinates from either side of a chunk boundary
    // of the same depth; the pattern continuity the tiling keeps within a
    // chunk is what the repeat-breaking is worth, and 90-degree turns map
    // the tile lattice onto itself so tileable scans keep tiling.
    const std::uint64_t frameRotationSeed = hashCombine64(params.seed, makeChunkKey(coord.depth, coord.x, coord.y, coord.z));
    std::uint32_t frameQuarterTurns[terrainSurfaceGroupCount] = {0u, 0u};
    if (params.textureChunkRotation)
    {
        for (std::uint32_t group = 0; group < terrainSurfaceGroupCount; ++group)
        {
            frameQuarterTurns[group] = static_cast<std::uint32_t>(hashCombine64(frameRotationSeed, group) & 3u);
        }
    }
    const double warpFade = params.textureUvWarpStrength > 0.0
        ? lowPassFade(ownCutoff, params.textureUvWarpWavelengthMeters) : 0.0;
    const std::int64_t seedWarpU = static_cast<std::int64_t>(hashCombine64(params.seed, 0x2C1B3F6DULL));
    const std::int64_t seedWarpV = static_cast<std::int64_t>(hashCombine64(params.seed, 0x71E9AD24ULL));
    const double warpWavelength = std::max(1.0, params.textureUvWarpWavelengthMeters);
    const double warpAmplitude = params.textureUvWarpStrength * warpFade;
    // World-anchored UV precision: the tile coordinates of a whole planet
    // reach millions of tiles, where a single float step is a quarter tile
    // or more - the local tile phase would quantize on the finest faces.
    // Every tiled UV is therefore rebased by an integer tile count anchored
    // at the chunk center before the float cast: tile boundaries sit on the
    // world grid, so an integer offset lands the chunk's floats on the same
    // texel lattice under repeat addressing (the renderer's default tile
    // addressing), shared vertices in neighbor chunks differ by whole tiles
    // only, and the stored magnitudes stay at the chunk's own extent so the
    // mantissa carries the local tile phase at full precision. The anchor is
    // the chunk center with its radial direction (a pure function of the
    // chunk, so the build stays deterministic), memoized per distinct
    // (tile size, quarter turn) pair of the build - at most three: the two
    // terrain groups and the water sheet.
    const double centerLength = std::sqrt(center.x * center.x + center.y * center.y + center.z * center.z);
    const Vec3  centerRadial = centerLength > 1.0e-12
                  ? Vec3{center.x / centerLength, center.y / centerLength, center.z / centerLength}
                  : Vec3{0.0, 0.0, 1.0};
    std::uint32_t uvBaseTurns = 0xFFFFFFFFu;
    double        uvBaseTile = 0.0;
    double        uvBaseU = 0.0;
    double        uvBaseV = 0.0;
    // The world-space tile coordinates (before any rebasing), shared by the
    // per-vertex path and the chunk anchor.
    const auto tiledSurfaceUvWorld = [&](const Vec3 &point, const Vec3 &unitNormal, double tileMetersPerTile,
        std::uint32_t quarterTurns) -> std::pair<double, double>
    {
        const double weightX = std::pow(std::abs(unitNormal.x), 4.0);
        const double weightY = std::pow(std::abs(unitNormal.y), 4.0);
        const double weightZ = std::pow(std::abs(unitNormal.z), 4.0);
        const double weightSum = std::max(1.0e-12, weightX + weightY + weightZ);
        const double blendX = weightX / weightSum;
        const double blendY = weightY / weightSum;
        const double blendZ = weightZ / weightSum;
        // The x-facing plane keeps (y, z), the y-facing plane (x, z) and the
        // z-facing plane (x, y); the blends mix the shared coordinates so a
        // pure axis normal reproduces its plane exactly.
        double u = (blendX * point.y + (blendY + blendZ) * point.x) / tileMetersPerTile;
        double v = ((blendX + blendY) * point.z + blendZ * point.y) / tileMetersPerTile;
        // The chunk's quarter-turn of the tile lattice (rotation about the
        // frame origin; tile boundaries stay on the same world grid).
        switch (quarterTurns)
        {
        case 1u:
        {
            const double rotated = u;
            u = -v;
            v = rotated;
            break;
        }
        case 2u:
            u = -u;
            v = -v;
            break;
        case 3u:
        {
            const double rotated = u;
            u = v;
            v = -rotated;
            break;
        }
        default:
            break;
        }
        // The low-frequency warp of the tile coordinates (the breaking of the
        // global phase alignment): two independent simplex streams offset the
        // rotated frame, bounded well under one tile by validate()'s clamp.
        if (warpAmplitude > 0.0)
        {
            const double warpX = point.x / warpWavelength;
            const double warpY = point.y / warpWavelength;
            const double warpZ = point.z / warpWavelength;
            u += warpAmplitude * noise::simplex3ImproveXY(seedWarpU, warpX, warpY, warpZ);
            v += warpAmplitude * noise::simplex3ImproveXY(seedWarpV, warpX, warpY, warpZ);
        }
        return {u, v};
    };
    const auto tiledSurfaceUv = [&](const Vec3 &point, const Vec3 &unitNormal, double tileMetersPerTile,
        std::uint32_t quarterTurns) -> std::pair<float, float>
    {
        if (uvBaseTurns == 0xFFFFFFFFu || tileMetersPerTile != uvBaseTile || quarterTurns != uvBaseTurns)
        {
            const auto [anchorU, anchorV]
                = tiledSurfaceUvWorld(center, centerRadial, tileMetersPerTile, quarterTurns);
            uvBaseU = std::floor(anchorU);
            uvBaseV = std::floor(anchorV);
            uvBaseTile = tileMetersPerTile;
            uvBaseTurns = quarterTurns;
        }
        const auto [worldU, worldV] = tiledSurfaceUvWorld(point, unitNormal, tileMetersPerTile, quarterTurns);
        return {static_cast<float>(worldU - uvBaseU), static_cast<float>(worldV - uvBaseV)};
    };

    // Terrain pass: own cells [0, n)^3 always march (cellNeedsMarching
    // above); vertices carry gradient normals and the climate sampler's
    // blended albedo; triangles use the fixed terrain winding.
    auto terrainMakeVertex = [&](std::uint32_t aX, std::uint32_t aY, std::uint32_t aZ, std::uint32_t, std::uint32_t,
        std::uint32_t, std::uint32_t edgeAxis, double, const Vec3 &point, std::uint32_t group) -> std::uint32_t
    {
        double gradient[3] = {0.0, 0.0, 0.0};
        edgeGradient(aX, aY, aZ, edgeAxis, gradient);
        // d > 0 = inside: the gradient points into the body, surface normals
        // point outward against it.
        double nx = -gradient[0], ny = -gradient[1], nz = -gradient[2];
        const double normalLength = std::sqrt(nx * nx + ny * ny + nz * nz);

        const double radius     = std::max(1.0e-9, length(point));
        const Vec3   unitRadial = point * (1.0 / radius);
        if (normalLength > 1.0e-12)
        {
            nx /= normalLength;
            ny /= normalLength;
            nz /= normalLength;
        }
        else
        {
            nx = unitRadial.x;
            ny = unitRadial.y;
            nz = unitRadial.z;
        }

        const double slope01 = std::clamp(1.0 - (nx * unitRadial.x + ny * unitRadial.y + nz * unitRadial.z), 0.0, 1.0);
        // The albedo jitter band-limits at the VERTEX spacing (the resolution
        // the colors are sampled at): octave scales below the spacing alias
        // into uncorrelated per-vertex speckle, so they fade out on coarse
        // LOD chunks exactly like sub-voxel geometry octaves, while the
        // climate classification itself stays exact. Underwater vertices
        // classify by depth alone - the macro fields are not read there and
        // their evaluation is skipped.
        ClimateMacroSample macro;
        if (radius >= params.derivedSeaRadiusMeters)
        {
            macroSampleInterpolated(point, macro);
        }
        const ClimateSample climate = field.climate().sample(macro, unitRadial, radius, slope01, step);

        PlanetVertex vertex{};
        vertex.position[0] = static_cast<float>(point.x - center.x);
        vertex.position[1] = static_cast<float>(point.y - center.y);
        vertex.position[2] = static_cast<float>(point.z - center.z);
        vertex.normal[0]   = static_cast<float>(nx);
        vertex.normal[1]   = static_cast<float>(ny);
        vertex.normal[2]   = static_cast<float>(nz);
        // Cloud shadows ride the macro sample (see macroSampleAt): the same
        // coverage field the cloud layer renders from, keyed to the sun ray
        // through the point, darkens the albedo. The banks overhead and
        // their shadows agree from orbit and from the ground. The terrain
        // self-shadow rides with it (see DensityField::terrainSelfShadow):
        // the relief up-sun of the point shades its lee, so escarpments and
        // ravine walls read as lit-and-shaded relief instead of lit relief
        // alone - and both shades carry the SAME configured sun, so a cloud
        // bank's shadow and a ridge's shadow never disagree about where the
        // light stands.
        const double cloudShade = 1.0 - macro.cloudShadow;
        // The self-shadow marches a FIXED metric relief scale, so it fades
        // with this vertex's own spacing (see DensityField::terrainSelfShadow):
        // a coarse LOD vertex cannot hold a hill-scale shade without turning
        // into uncorrelated speckle.
        const double selfShade = 1.0 - field.terrainSelfShadow(point, step);
        // Wave wash: the beach inside the run-up band above the sea surface
        // stays periodically soaked - real shorelines photograph a darker,
        // slightly cooler sand strip between the waterline and the dry
        // back-beach, and without it the sand meets the water at a hard
        // painted edge (the dry palette runs right up to the surf). The
        // wash darkens most near the waterline and fades over the band's
        // few metres; the blue channel keeps the largest share so the wet
        // strip reads cooler the way wetted sand does. The slope gate keeps
        // the wash off vertical shore cliffs (their faces are rock, and a
        // uniform wet band would paint a horizontal stripe across them).
        double washShade[3] = {1.0, 1.0, 1.0};
        if (group == terrainSurfaceGroupGround && radius >= params.derivedSeaRadiusMeters)
        {
            const double aboveSea = radius - params.derivedSeaRadiusMeters;
            if (aboveSea < 6.0 && slope01 < 0.45)
            {
                const double wet = 1.0 - smoothstep(0.0, 4.5, aboveSea);
                washShade[0] = 1.0 - 0.34 * wet;
                washShade[1] = 1.0 - 0.30 * wet;
                washShade[2] = 1.0 - 0.24 * wet;
            }
        }
        vertex.color[0]    = climate.color[0] * static_cast<float>(cloudShade * selfShade * washShade[0]);
        vertex.color[1]    = climate.color[1] * static_cast<float>(cloudShade * selfShade * washShade[1]);
        vertex.color[2]    = climate.color[2] * static_cast<float>(cloudShade * selfShade * washShade[2]);
        applyDebugBorderTint(vertex.color, chunkBorderWeight(point));
        // Texture coordinates: the continuous flat/wall projective frame
        // (see tiledSurfaceUv), scaled by the group's tile size and carried
        // through the chunk's own quarter-turn of the tile lattice.
        // The frame key is the group's own: GROUND surfaces key the
        // projection to the RADIAL direction (the water sheet's convention -
        // the grass normal's noise-driven wiggles kink the tile lattice
        // triangle-to-triangle, and the kinks photograph as a herringbone of
        // stripe-direction flips at every triangle edge; the radial varies
        // one part in thousands over a chunk, so the lattice stays
        // world-continuous), while ROCK keeps the normal-keyed cubemap blend
        // (steep faces genuinely face an axis plane, and the normal map's
        // per-triangle tangent frame needs the UVs to follow the face).
        const Vec3 unitNormal{nx, ny, nz};
        const Vec3 &textureFrameKey = group == terrainSurfaceGroupGround ? unitRadial : unitNormal;
        const auto [tileU, tileV] = tiledSurfaceUv(point, textureFrameKey, tileMeters[group], frameQuarterTurns[group]);
        vertex.uv[0] = tileU;
        vertex.uv[1] = tileV;

        std::vector<PlanetVertex> &groupVertices = mesh.terrainVertices[group];
        const std::uint32_t slot = static_cast<std::uint32_t>(groupVertices.size());
        groupVertices.push_back(vertex);
        return slot;
    };
    auto terrainEmitTriangle = [&](std::uint32_t cubeIndex, const std::uint32_t *slotVertex, std::uint32_t group)
    {
        std::vector<std::uint32_t> &groupIndices = mesh.terrainIndices[group];
        for (std::uint32_t triangle = 0; triangle < 5; ++triangle)
        {
            const std::int8_t v0 = detail::kTriTable[cubeIndex][triangle * 3 + 0];
            if (v0 < 0)
            {
                break;
            }
            const std::int8_t v1 = detail::kTriTable[cubeIndex][triangle * 3 + 1];
            const std::int8_t v2 = detail::kTriTable[cubeIndex][triangle * 3 + 2];
            // Conforming-boundary values can clamp a cell's cut-edge
            // crossings onto the same corner: the triangle then references
            // one vertex twice and carries zero area. Drop it instead of
            // padding the index buffer with invisible geometry.
            const std::uint32_t a = slotVertex[static_cast<std::uint32_t>(v0)];
            const std::uint32_t b = slotVertex[static_cast<std::uint32_t>(v1)];
            const std::uint32_t c = slotVertex[static_cast<std::uint32_t>(v2)];
            if (a == b || b == c || a == c)
            {
                continue;
            }
            if (!detail::kTerrainFlipWinding)
            {
                groupIndices.insert(groupIndices.end(), {a, b, c});
            }
            else
            {
                groupIndices.insert(groupIndices.end(), {a, c, b});
            }
            mesh.triangleCount += 1;
        }
    };
    // Surface-group classification from the chunk's own density grid: the
    // cell's central-difference gradient (over the cell's eight corners)
    // gives the cell's surface slope against the radial direction, and cells
    // whose slope crosses the rock threshold march as ROCK - the same gate
    // the climate sampler applies to the rock albedo, evaluated at cell
    // granularity. A near-zero gradient (locally flat field) falls back to
    // the radial direction: slope 0, ground. The threshold arrives already
    // validated (validate() clamps it into [0.05, 1.0]).
    const double rockSlopeThreshold = params.rockSlopeThreshold;
    const auto terrainCellGroup = [&](std::int64_t cx, std::int64_t cy, std::int64_t cz) -> std::uint32_t
    {
        const std::uint32_t px = static_cast<std::uint32_t>(cx + 1);
        const std::uint32_t py = static_cast<std::uint32_t>(cy + 1);
        const std::uint32_t pz = static_cast<std::uint32_t>(cz + 1);
        double gradient[3] = {
            0.25 * ((sampleGrid(densities, px + 1, py, pz) + sampleGrid(densities, px + 1, py + 1, pz)
                   + sampleGrid(densities, px + 1, py, pz + 1) + sampleGrid(densities, px + 1, py + 1, pz + 1))
                 - (sampleGrid(densities, px, py, pz) + sampleGrid(densities, px, py + 1, pz)
                   + sampleGrid(densities, px, py, pz + 1) + sampleGrid(densities, px, py + 1, pz + 1))),
            0.25 * ((sampleGrid(densities, px, py + 1, pz) + sampleGrid(densities, px + 1, py + 1, pz)
                   + sampleGrid(densities, px, py + 1, pz + 1) + sampleGrid(densities, px + 1, py + 1, pz + 1))
                 - (sampleGrid(densities, px, py, pz) + sampleGrid(densities, px + 1, py, pz)
                   + sampleGrid(densities, px, py, pz + 1) + sampleGrid(densities, px + 1, py, pz + 1))),
            0.25 * ((sampleGrid(densities, px, py, pz + 1) + sampleGrid(densities, px + 1, py, pz + 1)
                   + sampleGrid(densities, px, py + 1, pz + 1) + sampleGrid(densities, px + 1, py + 1, pz + 1))
                 - (sampleGrid(densities, px, py, pz) + sampleGrid(densities, px + 1, py, pz)
                   + sampleGrid(densities, px, py + 1, pz) + sampleGrid(densities, px + 1, py + 1, pz)))};
        // d > 0 = inside: the outward normal opposes the gradient.
        gradient[0] = -gradient[0];
        gradient[1] = -gradient[1];
        gradient[2] = -gradient[2];
        const double gradientLength = std::sqrt(gradient[0] * gradient[0] + gradient[1] * gradient[1] + gradient[2] * gradient[2]);
        const double cellPoint[3] = {(axisX[px] + axisX[px + 1]) * 0.5, (axisY[py] + axisY[py + 1]) * 0.5,
            (axisZ[pz] + axisZ[pz + 1]) * 0.5};
        const double cellRadius = std::max(1.0e-9,
            std::sqrt(cellPoint[0] * cellPoint[0] + cellPoint[1] * cellPoint[1] + cellPoint[2] * cellPoint[2]));
        double slope01 = 0.0;
        if (gradientLength > 1.0e-12)
        {
            const double inverseLength = 1.0 / gradientLength;
            slope01 = std::clamp(1.0 - (gradient[0] * cellPoint[0] + gradient[1] * cellPoint[1] + gradient[2] * cellPoint[2])
                * inverseLength / cellRadius, 0.0, 1.0);
        }
        return slope01 > rockSlopeThreshold ? terrainSurfaceGroupRock : terrainSurfaceGroupGround;
    };
    marchCells(densities, nullptr, -1, static_cast<std::int64_t>(n), axisX, axisY, axisZ, paddedN, vertexForEdge,
        cellNeedsMarching, terrainCellGroup,
        [](std::uint32_t cubeIndex, double) { return cubeIndex == 0u || cubeIndex == 255u; },
        terrainMakeVertex, terrainEmitTriangle);


    // ---- chunk-boundary continuity ----------------------------------------------------
    //
    // No skirt walls: same-depth neighbors sample a shared global lattice, so
    // their boundary vertices are bit-identical and the surface is watertight
    // by construction. Across depth changes, the octree enforces a 2:1 balance
    // (see octree.hpp), which keeps the T-junction residual between the coarse
    // chord and the fine isoline far below one voxel - invisible, and far
    // cheaper than painted-over crack walls.
    // ---- water surface patch --------------------------------------------------------
    if (nodeTouchesSea)
    {
        std::vector<PlanetVertex>  &waterVertices = mesh.waterVertices;
        std::vector<std::uint32_t> &waterIndices  = mesh.waterIndices;
        // Water edge-dedup lives in per-thread scratch like the terrain table.
        thread_local FlatKeyMap<std::uint32_t> waterForEdgeScratch(1024);
        FlatKeyMap<std::uint32_t> &waterForEdge = waterForEdgeScratch;
        waterForEdge.clear();
        waterForEdge.reserve(gridCellCount);
        waterVertices.reserve(gridCellCount / 2u);
        waterIndices.reserve(static_cast<std::size_t>(gridCellCount) * 6u);

        // Wave-slope band limit: like every noise term of the module, the
        // wave slope fades out below the chunk's own LOD cutoff, so coarse
        // chunks keep a smooth sea while fine chunks carry the glint
        // texture. The wave seeds derive from the planet seed via the same
        // schedule as every other stream. Two scales ride the same seeds -
        // the configured swell and a half-wavelength chop at a third of the
        // tilt - so close-range seas carry both long undulation and fine
        // glitter, and the sun glint breaks up into sparkle instead of one
        // broad mirror band.
        const std::int64_t seedWaveA = static_cast<std::int64_t>(hashCombine64(params.seed, 0x3A7E51ULL));
        const std::int64_t seedWaveB = static_cast<std::int64_t>(hashCombine64(params.seed, 0x51B0E5ULL));
        const double waveWavelength = std::max(1.0, params.waterWaveWavelengthMeters);
        const double waveFade = lowPassFade(ownCutoff, waveWavelength);
        const double chopFade = lowPassFade(ownCutoff, 0.5 * waveWavelength);
        const double waveAmplitude = params.waterWaveAmplitude * waveFade;
        const double chopAmplitude = params.waterWaveChopFraction * params.waterWaveAmplitude * chopFade;
        const double waveFrequency = 1.0 / waveWavelength;
        const double chopFrequency = 2.0 / waveWavelength;

        // Foam seed: the breaker ranks key to the swell's own scale (see the
        // surf block below), whose wavelength stretches with the chunk's
        // sample spacing so coarse chunks keep a smooth line.
        const std::int64_t seedFoam = static_cast<std::int64_t>(hashCombine64(params.seed, 0xF04A1ULL));

        // Per-channel depth tint: water absorbs red fastest, green next,
        // blue last (the physical absorption ordering), so the configured
        // water_depth_tint_meters is the BLUE channel's saturation depth and
        // red/green saturate at fixed fractions of it. The tint then runs
        // shallow turquoise -> green-teal mid shelf -> navy deep instead of
        // one gray-blue mix; the shallow color keeps the configured hue.
        //
        // On coarse chunks the band-limited lattice must still resolve the
        // tint gradient, or per-vertex saturation paints diamond-shaped
        // shallows around every island. The band therefore widens with the
        // chunk's own sample spacing (the same LOD rule every noise term
        // follows) - but the widening is CAPPED at four deep-water bands:
        // beyond that the floor is genuine open ocean, and a tint band
        // widened to the coarse chunk's cutoff scale (hundreds of km at a
        // globe view's voxels) never saturates, painting the whole ocean
        // the shallow shelf's turquoise - the teal-disc bug an Earth-scale
        // radius's coarse voxels exposed. The cap keeps the shelf band
        // visible at mid LOD while open water reads deep navy at every
        // sampling scale.
        const double tintDepthBlue = std::max(1.0, params.waterDepthTintMeters);
        const double tintWideningCap = std::max(tintDepthBlue, 4.0 * params.deepWaterMeters);
        const double tintDepth = std::clamp(ownCutoff * 0.3, tintDepthBlue, tintWideningCap);
        const double tintDepths[3] = {0.28 * tintDepth, 0.6 * tintDepth, tintDepth};
        const double shoreWeight = 1.0 - smoothstep(4.0 * params.waterShoreMixMeters, 8.0 * params.waterShoreMixMeters,
            ownCutoff);
        // Brightness of the sand-through-water shore blend (the beach row
        // already carries the sand albedo; sunlit flats under a thin sheet
        // read brighter than the raw row).
        const float shoreSandBrightness = static_cast<float>(params.waterShoreSandBrightness);
        // Shore blend constants (per chunk, not per vertex): whether the
        // blend runs at all and the beach-sand tone transmitted by the
        // water's own hue - the shallow color's channel balance scaled so
        // its brightest channel reads 1.
        const bool shoreBlend = params.waterShoreMixMeters > 0.0;
        float sandHue[3] = {1.0f, 1.0f, 1.0f};
        if (shoreBlend)
        {
            const float brightest = std::max({params.waterColorShallow[0], params.waterColorShallow[1],
                params.waterColorShallow[2], 1.0e-4f});
            for (std::uint32_t channel = 0; channel < 3; ++channel)
            {
                sandHue[channel] = params.waterColorShallow[channel] / brightest;
            }
        }

        // Water pass: own cells only, skip cells fully buried under the
        // terrain surface (the terrain grid rides along as buriedField), and
        // auto-orient every triangle against the true radial direction.
        auto waterMakeVertex = [&](std::uint32_t aX, std::uint32_t aY, std::uint32_t aZ, std::uint32_t bX,
            std::uint32_t bY, std::uint32_t bZ, std::uint32_t edgeAxis, double, const Vec3 &point,
            std::uint32_t) -> std::uint32_t
        {
            const double radius = std::max(1.0e-9, length(point));
            const Vec3   radial = point * (1.0 / radius);

            // Water depth = the distance from the sea-surface point down to
            // the terrain surface, straight from the field: the density is
            // the signed distance to the terrain (positive inside rock), so
            // the depth is its NEGATION clamped at the shoreline. The
            // per-chunk trilinear grid would make the tint LOD-dependent:
            // neighboring chunks at different depths disagree, painting
            // straight color edges into open water. The exact field is one
            // pure function - every chunk, at any depth, agrees bit-for-bit.
            //
            // Open ocean skips that exact evaluation: the tint saturates at
            // the blue channel's depth (every channel reads the deep color
            // from there down, and foam and shore blend only live within a
            // few meters of the shoreline), so a vertex whose whole edge
            // already sits that deep gets its depth from the chunk's own
            // lattice - the two endpoint densities the marching-cubes walk
            // itself interpolated. BOTH endpoints must read that deep
            // before the shortcut fires: a single deep endpoint on a steep
            // shore edge (beach to basin within one voxel) would paint the
            // mid-edge water vertex - whose true depth is a few meters -
            // with the deep color, striping navy bands along steep coasts.
            // Anywhere near the shore the exact field takes over and keeps
            // the bit-exact cross-depth agreement.
            double terrainDepth = 0.0;
            {
                const double densityA = densities[static_cast<std::size_t>(aX) + strideY * aY + strideZ * aZ];
                const double densityB = densities[static_cast<std::size_t>(bX) + strideY * bY + strideZ * bZ];
                if (-std::max(densityA, densityB) >= tintDepths[2])
                {
                    terrainDepth = tintDepths[2]; // saturated: every tint channel reads the deep color
                }
                else
                {
                    terrainDepth = std::max(0.0, -field.densityAt(point, 0.0, true));
                }
            }

            // Surf: the breaker band lives in the shallow margin of the
            // configured width. Real surf reads as LINES: waves refract
            // until their crests run parallel to the beach, then break in
            // ranks. The shore frame comes from the terrain density
            // gradient at the sea-surface point, read straight from the
            // density lattice the water pass already carries (central
            // differences around the edge's canonical corner - no extra
            // field evaluations): its tangential component points landward,
            // so the negation is offshore, and the crest noise advances
            // offshore while holding along the beach - elongated breaker
            // ranks following the coastline instead of isotropic
            // cotton-wool patches. Between ranks a base wash keeps the band
            // from reading as empty water. The crest wavelength stretches
            // with the chunk's sample spacing so coarse chunks keep a
            // smooth line instead of aliasing the ranks. The band's falloff
            // is cubed: real breakers hug the waterline, and a plain
            // smoothstep over a shallow shelf would wash the whole lagoon
            // white.
            double foam = 0.0;
            if (params.waterFoamStrength > 0.0 && params.waterFoamWidthMeters > 0.0)
            {
                // LOD-scaled surf window: the breaker band must resolve on
                // the chunk's own lattice. A width finer than the sample
                // spacing saturates every shoreline vertex it touches at
                // full foam - from a mid-distance eye a 6 m band riding 20 m
                // voxels paints whole shoreline cells into solid white slabs
                // that read as broken geometry instead of surf. The window
                // widens to the cutoff's scale while the peak strength drops
                // by the same ratio, so the band's integrated brightness
                // stays constant and every LOD photographs the same thin
                // bright surf line (the same widening/dimming trade the
                // depth tint's band makes for its own cross-depth
                // agreement).
                const double foamWidthMeters = std::max(params.waterFoamWidthMeters, 0.35 * ownCutoff);
                const double foamStrengthScale = params.waterFoamWidthMeters / foamWidthMeters;
                const double depthBand
                    = 1.0 - smoothstep(0.0, foamWidthMeters, terrainDepth);
                // The band's falloff is the configured exponent: real breakers
                // hug the waterline (a high exponent), while a plain
                // smoothstep over a shallow shelf would wash the whole lagoon
                // white.
                const double foamBand = std::pow(depthBand, params.waterFoamFalloffExponent);
                if (foamBand > 0.0)
                {
                    double crestModulation = 0.30;
                    double breakerSlopeGate = 0.0;
                    {
                        // Tangential density gradient from the lattice: the
                        // vertex sits on a lattice edge, so two of its
                        // coordinates are exact grid lines and the central
                        // differences around the canonical corner read the
                        // grid directly (both neighbors always lie inside the
                        // padded grid for own-cell edges).
                        double gradient[3] = {0.0, 0.0, 0.0};
                        if (edgeAxis == 0u)
                        {
                            gradient[1] = densities[static_cast<std::size_t>(aX) + strideY * (aY + 1u) + strideZ * aZ]
                                - densities[static_cast<std::size_t>(aX) + strideY * (aY - 1u) + strideZ * aZ];
                            gradient[2] = densities[static_cast<std::size_t>(aX) + strideY * aY + strideZ * (aZ + 1u)]
                                - densities[static_cast<std::size_t>(aX) + strideY * aY + strideZ * (aZ - 1u)];
                        }
                        else if (edgeAxis == 1u)
                        {
                            gradient[0] = densities[static_cast<std::size_t>(aX + 1u) + strideY * aY + strideZ * aZ]
                                - densities[static_cast<std::size_t>(aX - 1u) + strideY * aY + strideZ * aZ];
                            gradient[2] = densities[static_cast<std::size_t>(aX) + strideY * aY + strideZ * (aZ + 1u)]
                                - densities[static_cast<std::size_t>(aX) + strideY * aY + strideZ * (aZ - 1u)];
                        }
                        else
                        {
                            gradient[0] = densities[static_cast<std::size_t>(aX + 1u) + strideY * aY + strideZ * aZ]
                                - densities[static_cast<std::size_t>(aX - 1u) + strideY * aY + strideZ * aZ];
                            gradient[1] = densities[static_cast<std::size_t>(aX) + strideY * (aY + 1u) + strideZ * aZ]
                                - densities[static_cast<std::size_t>(aX) + strideY * (aY - 1u) + strideZ * aZ];
                        }
                        const Vec3 landwardTangential = Vec3{gradient[0], gradient[1], gradient[2]}
                            - radial * (gradient[0] * radial.x + gradient[1] * radial.y + gradient[2] * radial.z);
                        const double landwardLength = length(landwardTangential);
                        // Breakers need a shore to break against: the density
                        // differences span two voxels, so the landward rise per
                        // unit distance is the shore's own slope. Real surf
                        // forms on beaches sloping a few percent; a flooded
                        // plain or lagoon floor that stays flat for kilometers
                        // under knee-deep water never breaks, and a depth-only
                        // foam band paints that whole calm sheet white - the
                        // solid-slab look shallow standing water photographed
                        // before the gate. The gate runs on the same lattice
                        // gradient the crest direction reads (no extra field
                        // evaluations) and fades foam out under ~0.3% slope.
                        breakerSlopeGate = smoothstep(0.003, 0.02, landwardLength / (2.0 * step));
                        if (landwardLength > 1.0e-9)
                        {
                            const Vec3 offshore = landwardTangential * (-1.0 / landwardLength);
                            const Vec3 alongShore = cross(radial, offshore);
                            const double crestWavelength = std::max(0.5 * waveWavelength, 2.0 * step);
                            const double crestPhase = dot(point, offshore) / crestWavelength
                                + 0.25 * dot(point, alongShore) / (6.0 * crestWavelength);
                            const double crestNoise = noise::simplex3ImproveXY(seedFoam,
                                crestPhase, dot(point, radial) / (24.0 * crestWavelength), 0.0);
                            const double crest = 0.5 + 0.5 * crestNoise;
                            const double ranks = smoothstep(0.30, 0.75, crest);
                            crestModulation = 0.35 + 0.65 * ranks;
                        }
                    }
                    foam = params.waterFoamStrength * foamStrengthScale * foamBand * crestModulation
                        * breakerSlopeGate;
                }
            }

            // Sea ice: the water freezes where the sea-level
            // temperature drops below the configured freeze
            // point. The temperature field is the SAME one
            // that drives the land's snow line, so polar
            // oceans ice over where the land turns tundra,
            // with a noisy organic edge instead of a latitude
            // ring. 0 disables.
            double iceWeight = 0.0;
            double seaTemperature = 0.5;
            if (params.seaIceTemperature > 0.0)
            {
                const double freeze = params.seaIceTemperature;
                const double transition = std::max(1.0e-4, params.seaIceTransition);
                seaTemperature = field.climate().seaLevelTemperature(radial);
                iceWeight = 1.0 - smoothstep(freeze - transition, freeze + transition, seaTemperature);
            }

            // Wave slope: two deterministic noise streams tilt
            // the radial normal along a local tangential
            // frame, giving the sea surface a sun-glint
            // texture at close range. The tilt rides TWO
            // scales - the configured swell and a
            // half-wavelength chop - so the glint breaks
            // into sparkle; both fade under the chunk's band
            // limit like every other noise term. The frame
            // degenerates gracefully at the poles (the
            // tangent basis picks whichever world axis is
            // least aligned with the radial direction).
            double nx = radial.x, ny = radial.y, nz = radial.z;
            if (waveAmplitude > 0.0 || chopAmplitude > 0.0)
            {
                Vec3 tangentA = cross(radial, std::abs(radial.y) < 0.9 ? Vec3{0.0, 1.0, 0.0} : Vec3{1.0, 0.0, 0.0});
                tangentA = normalized(tangentA);
                const Vec3 tangentB = cross(radial, tangentA);
                double slopeA = 0.0;
                double slopeB = 0.0;
                if (waveAmplitude > 0.0)
                {
                    // DIRECTIONAL swell: each stream samples the noise
                    // ANISOTROPICALLY - compressed along one tangent and
                    // stretched fourfold along the other - so the slope
                    // field carries wave TRAINS (crests aligned with the
                    // stretched axis, marching along the compressed one)
                    // instead of isotropic blobs. Two crossed trains at the
                    // two tangents read as the veered swell spectrum a real
                    // sea runs (one train alone minifies into venetian-blind
                    // bands). The vertical coordinate is sampled slow so a
                    // train keeps its crest alignment across latitude.
                    const double alongA = dot(point, tangentA);
                    const double alongB = dot(point, tangentB);
                    const double vertical = dot(point, radial);
                    slopeA = waveAmplitude * noise::simplex3ImproveXY(seedWaveA,
                        alongA * waveFrequency, alongB * waveFrequency * 0.25,
                        vertical * waveFrequency * 0.20);
                    slopeB = waveAmplitude * noise::simplex3ImproveXY(seedWaveB,
                        alongA * waveFrequency * 0.25, alongB * waveFrequency,
                        vertical * waveFrequency * 0.20);
                }
                if (chopAmplitude > 0.0)
                {
                    // Chop stays isotropic: the finest glitter breaks the
                    // trains' alignment the way capillary ripples do.
                    slopeA += chopAmplitude * noise::simplex3ImproveXY(seedWaveA,
                        point.x * chopFrequency, point.y * chopFrequency, point.z * chopFrequency);
                    slopeB += chopAmplitude * noise::simplex3ImproveXY(seedWaveB,
                        point.x * chopFrequency, point.y * chopFrequency, point.z * chopFrequency);
                }
                const Vec3 waved = radial + tangentA * slopeA + tangentB * slopeB;
                const double wavedLength = length(waved);
                if (wavedLength > 1.0e-9)
                {
                    nx = waved.x / wavedLength;
                    ny = waved.y / wavedLength;
                    nz = waved.z / wavedLength;
                }
            }

            PlanetVertex vertex{};
            vertex.position[0] = static_cast<float>(point.x - center.x);
            vertex.position[1] = static_cast<float>(point.y - center.y);
            vertex.position[2] = static_cast<float>(point.z - center.z);
            vertex.normal[0]   = static_cast<float>(nx);
            vertex.normal[1]   = static_cast<float>(ny);
            vertex.normal[2]   = static_cast<float>(nz);
            // Cloud shadows ride the water sheet too: the same coverage
            // field keyed to the vertex's radial direction (read through the
            // macro-grid sample like the terrain beside it), so a bank's
            // shadow darkens the sea surface exactly like the land and the
            // shade stays continuous across the shoreline.
            ClimateMacroSample macro;
            macroSampleInterpolated(point, macro);
            const double cloudShade = 1.0 - macro.cloudShadow;
            // Cold seas lose the tropical turquoise: approaching the freeze
            // point, the water column's absorption eats the warm channels
            // first, so high-latitude and winter water reads steel-blue and
            // muted beside the tropical shelf teal (a single global water
            // palette photographs the boreal coast as a Caribbean lagoon).
            double coldWater = 0.0;
            if (params.seaIceTemperature > 0.0)
            {
                coldWater = 1.0 - smoothstep(params.seaIceTemperature + 0.04,
                    params.seaIceTemperature + 0.34, seaTemperature);
            }
            constexpr double kColdWaterChannelGain[3] = {0.45, 0.62, 0.88};
            for (std::uint32_t channel = 0; channel < 3; ++channel)
            {
                const float shallow = params.waterColorShallow[channel];
                const float deep    = params.waterColorDeep[channel];
                const double channelTint
                    = std::clamp(terrainDepth / tintDepths[channel], 0.0, 1.0);
                float blended = static_cast<float>(shallow + (deep - shallow) * channelTint);
                if (shoreBlend)
                {
                    const double shoreFade
                        = (1.0 - smoothstep(0.0, params.waterShoreMixMeters, terrainDepth)) * shoreWeight;
                    if (shoreFade > 0.0)
                    {
                        // Sand seen through the water: the beach palette row
                        // under the shallow color's transmission tint, lifted
                        // by the sun the flats receive.
                        const float sand = params.biomePalette[static_cast<std::size_t>(Biome::Beach) * 3u + channel];
                        const float shoreTarget = std::clamp(sand * sandHue[channel] * shoreSandBrightness, 0.0f, 1.0f);
                        blended = static_cast<float>(shoreTarget + (blended - shoreTarget)
                            * smoothstep(0.0, params.waterShoreMixMeters, terrainDepth));
                    }
                }
                blended       = static_cast<float>(blended * (1.0 - coldWater * (1.0 - kColdWaterChannelGain[channel])));
                blended       = static_cast<float>(blended + (1.0f - blended) * foam);
                const float icy     = params.waterColorIce[channel];
                blended             = static_cast<float>(blended + (icy - blended) * iceWeight);
                vertex.color[channel] = blended * static_cast<float>(cloudShade);
            }
            applyDebugBorderTint(vertex.color, chunkBorderWeight(point));
            // Texture coordinates: the sea sheet tiles by the same cubemap
            // projection of the RADIAL direction (stable across the wave
            // slope's normal wiggles), scaled by the water tile size.
            const Vec3 radialUnit{radial.x, radial.y, radial.z};
            const auto [waterU, waterV] = tiledSurfaceUv(point, radialUnit, params.waterTextureTileMeters, 0u);
            vertex.uv[0] = waterU;
            vertex.uv[1] = waterV;

            const std::uint32_t slot = static_cast<std::uint32_t>(waterVertices.size());
            waterVertices.push_back(vertex);
            return slot;
        };
        auto waterEmitTriangle = [&](std::uint32_t cubeIndex, const std::uint32_t *slotVertex, std::uint32_t)
        {
            for (std::uint32_t triangle = 0; triangle < 5; ++triangle)
            {
                const std::int8_t v0 = detail::kTriTable[cubeIndex][triangle * 3 + 0];
                if (v0 < 0)
                {
                    break;
                }
                const std::int8_t v1 = detail::kTriTable[cubeIndex][triangle * 3 + 1];
                const std::int8_t v2 = detail::kTriTable[cubeIndex][triangle * 3 + 2];
                const std::uint32_t a = slotVertex[static_cast<std::uint32_t>(v0)];
                const std::uint32_t b = slotVertex[static_cast<std::uint32_t>(v1)];
                const std::uint32_t c = slotVertex[static_cast<std::uint32_t>(v2)];
                // Zero-area triangles (a clamped crossing repeated on two
                // edges) are dropped here too: the radial auto-orient below
                // would otherwise carry them into the index buffer.
                if (a == b || b == c || a == c)
                {
                    continue;
                }
                // The sea surface only ever faces away from the
                // center: auto-orient each triangle radially.
                const PlanetVertex &pv0 = waterVertices[a];
                const PlanetVertex &pv1 = waterVertices[b];
                const PlanetVertex &pv2 = waterVertices[c];
                const Vec3 p0{pv0.position[0], pv0.position[1], pv0.position[2]};
                const Vec3 p1{pv1.position[0], pv1.position[1], pv1.position[2]};
                const Vec3 p2{pv2.position[0], pv2.position[1], pv2.position[2]};
                // Orient against the TRUE radial direction: the
                // centroid in planet-local space (chunk-local
                // vertices alone point no particular way - the
                // water sheet is flat inside its chunk).
                const Vec3 centroidWorld = (p0 + p1 + p2) * (1.0 / 3.0) + center;
                const bool flip = dot(cross(p1 - p0, p2 - p0), normalized(centroidWorld)) < 0.0;
                if (!flip)
                {
                    waterIndices.insert(waterIndices.end(), {a, b, c});
                }
                else
                {
                    waterIndices.insert(waterIndices.end(), {a, c, b});
                }
                mesh.triangleCount += 1;
            }
        };
        marchCells(waters, &densities, 0, static_cast<std::int64_t>(n) - 1, axisX, axisY, axisZ, paddedN, waterForEdge,
            [](std::int64_t, std::int64_t, std::int64_t) { return true; },
            [](std::int64_t, std::int64_t, std::int64_t) { return 0u; },
            [](std::uint32_t cubeIndex, double minBuried)
            {
                if (cubeIndex == 0u || cubeIndex == 255u)
                {
                    return true;
                }
                // Fully buried water: the terrain surface is above the sea
                // everywhere in this cell. The patch here is invisible
                // anyway - except as grazing-angle slivers where it grazes
                // the terrain surface. Skip it.
                return minBuried > 0.0;
            },
            waterMakeVertex, waterEmitTriangle);
    }

    // ---- hash (determinism self-tests + change detection) -----------------------------
    // Each pass hashes its own buffers once; the combined hash folds the
    // per-pass values together, so the buffers are walked one time instead
    // of several (a full chunk mesh is megabytes of vertex payload). The
    // fold is a plain FNV round over the 64-bit halves - order dependent by
    // pass and group, which is fine: terrain groups always precede the water
    // pass, in fixed group order.
    std::uint64_t terrainHash = 0xCBF29CE484222325ull;
    for (std::uint32_t group = 0; group < terrainSurfaceGroupCount; ++group)
    {
        terrainHash = fnv1a64(mesh.terrainVertices[group].data(),
            mesh.terrainVertices[group].size() * sizeof(PlanetVertex), terrainHash);
        terrainHash = fnv1a64(mesh.terrainIndices[group].data(),
            mesh.terrainIndices[group].size() * sizeof(std::uint32_t), terrainHash);
    }
    mesh.terrainHash = terrainHash;

    std::uint64_t waterHash = 0xCBF29CE484222325ull;
    waterHash = fnv1a64(mesh.waterVertices.data(), mesh.waterVertices.size() * sizeof(PlanetVertex), waterHash);
    mesh.waterHash = fnv1a64(mesh.waterIndices.data(), mesh.waterIndices.size() * sizeof(std::uint32_t), waterHash);

    std::uint64_t hash = fnv1a64(&mesh.terrainHash, sizeof(mesh.terrainHash), 0xCBF29CE484222325ull);
    mesh.hash = fnv1a64(&mesh.waterHash, sizeof(mesh.waterHash), hash);
    return mesh;
}

ChunkMesh buildChunkMesh(const PlanetGenerationParams &params, const DensityField &field, const ChunkCoord &coord)
{
    // Unconstrained build: no boundary segment conforms to a coarser lattice.
    return buildChunkMesh(params, field, coord, ConformMask{});
}

} // namespace planet
} // namespace engine
