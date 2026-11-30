// OFF/COFF importer: plain-text polygon meshes with optional per-vertex colors
// (COFF). Polygons are fan-triangulated and emitted as a single part named after
// the file stem; normals are always generated because OFF carries none.

#include "model_import_internal.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <cerrno>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <ios>
#include <istream>
#include <limits>
#include <string>
#include <utility>

namespace engine::models::detail
{
namespace
{
// Whitespace-delimited tokenizer that skips '#' comments to end of line.
bool nextToken(std::istream &input, std::string &token)
{
    token.clear();
    for (;;)
    {
        const int next = input.peek();
        if (next == std::char_traits<char>::eof())
        {
            return false;
        }
        const unsigned char character = static_cast<unsigned char>(next);
        if (std::isspace(character))
        {
            input.get();
            continue;
        }
        if (character == '#')
        {
            input.ignore(std::numeric_limits<std::streamsize>::max(), '\n');
            continue;
        }
        break;
    }
    while (true)
    {
        const int next = input.peek();
        if (next == std::char_traits<char>::eof() || std::isspace(static_cast<unsigned char>(next)) || next == '#')
        {
            break;
        }
        token.push_back(static_cast<char>(input.get()));
    }
    return !token.empty();
}

// Strict decimal parse with a uint32 overflow guard.
bool parseUnsigned(const std::string &token, std::uint32_t &value)
{
    if (token.empty())
    {
        return false;
    }
    std::uint64_t parsed = 0;
    for (const unsigned char character : token)
    {
        if (character < '0' || character > '9')
        {
            return false;
        }
        parsed = parsed * 10u + static_cast<std::uint64_t>(character - '0');
        if (parsed > std::numeric_limits<std::uint32_t>::max())
        {
            return false;
        }
    }
    value = static_cast<std::uint32_t>(parsed);
    return true;
}

// strtod-based parse that rejects ERANGE, trailing garbage, and non-finite values.
bool parseFiniteFloat(const std::string &token, float &value)
{
    errno               = 0;
    char        *end    = nullptr;
    const double parsed = std::strtod(token.c_str(), &end);
    if (errno == ERANGE || end == token.c_str() || *end != '\0' || !std::isfinite(parsed)
        || std::abs(parsed) > std::numeric_limits<float>::max())
    {
        return false;
    }
    value = static_cast<float>(parsed);
    return std::isfinite(value);
}
} // namespace

// Imports an OFF/COFF file. COFF rows carry per-vertex colors (3 or 4
// values, 0..1 floats or 0..255 bytes); they are always consumed so the
// token stream stays aligned whether or not importVertexColors keeps them
// (colors are read and discarded when the option is off). Vertex rows may
// also carry a fourth homogeneous coordinate in plain OFF files; the
// remainder of each row is skipped after the fields this importer uses, and
// face rows close the same way (face colors are legal OFF syntax).
bool importOffFile(const std::filesystem::path &path, ModelRecord &record, const ModelLoadOptions &options,
    const ModelTransform &transform, ModelLoadError *error)
{
    std::uint64_t       fileSize = 0;
    if (!statSourceFile(path, fileSize, error))
        return false;
    std::ifstream input(path, std::ios::binary);
    if (!input)
    {
        reportError(error, ModelLoadError::ParseFailed);
        return false;
    }

    std::string token;
    if (!nextToken(input, token) || (token != "OFF" && token != "COFF"))
    {
        reportError(error, ModelLoadError::ParseFailed);
        return false;
    }
    // COFF declares colors: consume three color tokens whether or not they are
    // kept, so the following rows parse from the right offsets. Colors arrive
    // as 0..1 floats or 0..255 bytes; anything else on the row (a fourth
    // alpha channel) is skipped with the rest of the line.
    const bool hasColors = token == "COFF";

    std::uint32_t vertexCount = 0;
    std::uint32_t faceCount   = 0;
    std::uint32_t edgeCount   = 0;
    if (!nextToken(input, token) || !parseUnsigned(token, vertexCount) || !nextToken(input, token)
        || !parseUnsigned(token, faceCount) || !nextToken(input, token) || !parseUnsigned(token, edgeCount)
        || vertexCount == 0 || faceCount == 0)
    {
        reportError(error, ModelLoadError::ParseFailed);
        return false;
    }
    // Header edge count is parsed but unused.
    (void)edgeCount;

    if (vertexCount > maximumVertexElementCount
        || faceCount > maximumVertexElementCount / 3u)
    {
        reportError(error, ModelLoadError::FileTooLarge);
        return false;
    }
    // Every declared row needs at least one byte in the file (a vertex needs
    // at least three one-character coordinates, a face at least four), so a
    // header claiming more rows than the file has bytes cannot be honest;
    // rejecting it keeps the staging allocations proportional to the file.
    if (static_cast<std::uint64_t>(vertexCount) > fileSize / 3
        || static_cast<std::uint64_t>(faceCount) > fileSize / 4)
    {
        reportError(error, ModelLoadError::FileTooLarge);
        return false;
    }

    std::vector<std::array<float, 11>> vertices(vertexCount);
    for (auto &vertex : vertices)
    {
        std::copy(defaultVertexRow.begin(), defaultVertexRow.end(), vertex.begin());
    }
    for (std::uint32_t index = 0; index < vertexCount; ++index)
    {
        std::array<float, 3> position{};
        for (float &component : position)
        {
            if (!nextToken(input, token) || !parseFiniteFloat(token, component))
            {
                reportError(error, ModelLoadError::ParseFailed);
                return false;
            }
        }
        transformPosition(transform, position.data(), vertices[index].data());
        if (!std::isfinite(vertices[index][0]) || !std::isfinite(vertices[index][1])
            || !std::isfinite(vertices[index][2]))
        {
            reportError(error, ModelLoadError::ParseFailed);
            return false;
        }
        if (hasColors)
        {
            float color[4] = {1.0f, 1.0f, 1.0f, 1.0f};
            for (std::size_t channel = 0; channel < 3; ++channel)
            {
                if (!nextToken(input, token) || !parseFiniteFloat(token, color[channel]) || color[channel] < 0.0f)
                {
                    reportError(error, ModelLoadError::ParseFailed);
                    return false;
                }
            }
            if (options.importVertexColors)
            {
                // COFF colors may be 0..1 floats or 0..255 bytes; scale down when any
                // channel exceeds 1.
                const float scale = std::max({color[0], color[1], color[2]}) > 1.0f ? (1.0f / 255.0f) : 1.0f;
                for (std::size_t channel = 0; channel < 3; ++channel)
                {
                    vertices[index][6 + channel] = std::clamp(color[channel] * scale, 0.0f, 1.0f);
                }
            }
        }
        // Skip the remainder of the row (a homogeneous w coordinate, a fourth
        // alpha channel, trailing separators): OFF rows are line-oriented, and
        // leaving unread fields in the stream would shift the next row's parse.
        input.ignore(std::numeric_limits<std::streamsize>::max(), '\n');
    }

    std::vector<std::uint32_t> indices;
    indices.reserve(static_cast<std::size_t>(faceCount) * 6u);
    // Fan-triangulate each polygon around its first vertex.
    for (std::uint32_t face = 0; face < faceCount; ++face)
    {
        std::uint32_t cornerCount = 0;
        if (!nextToken(input, token) || !parseUnsigned(token, cornerCount) || cornerCount < 3)
        {
            reportError(error, ModelLoadError::ParseFailed);
            return false;
        }
        std::uint32_t first    = 0;
        std::uint32_t previous = 0;
        for (std::uint32_t corner = 0; corner < cornerCount; ++corner)
        {
            std::uint32_t vertex = 0;
            if (!nextToken(input, token) || !parseUnsigned(token, vertex) || vertex >= vertexCount)
            {
                reportError(error, ModelLoadError::ParseFailed);
                return false;
            }
            if (corner == 0)
            {
                first = vertex;
            }
            else if (corner == 1)
            {
                previous = vertex;
            }
            else
            {
                indices.push_back(first);
                indices.push_back(previous);
                indices.push_back(vertex);
                previous = vertex;
            }
        }
        // Face rows may close with per-face colors (3 or 4 values); skip the
        // remainder of the row so the next face header parses from its own
        // first token.
        input.ignore(std::numeric_limits<std::streamsize>::max(), '\n');
    }

    if (indices.empty())
    {
        reportError(error, ModelLoadError::NoGeometry);
        return false;
    }
    if (transform.reverseWinding)
    {
        reverseTriangleWinding(indices);
    }

    std::vector<float> interleaved;
    interleaved.resize(static_cast<std::size_t>(vertexCount) * renderer::meshVertexFloatCount);
    for (std::size_t index = 0; index < vertexCount; ++index)
    {
        std::copy(
            vertices[index].begin(), vertices[index].end(), interleaved.begin() + index * renderer::meshVertexFloatCount);
    }
    // OFF has no normals: generate flat (unshared vertices) or smooth per
    // normal_mode; PreserveOnly keeps the +Y placeholder from the vertex defaults.
    if (options.normalMode != ModelNormalMode::PreserveOnly)
    {
        if (options.normalMode == ModelNormalMode::GenerateFlat)
        {
            ModelPart flatPart;
            flatPart.vertices = std::move(interleaved);
            flatPart.indices = std::move(indices);
            if (!expandFlatShading(flatPart))
            {
                reportError(error, ModelLoadError::ParseFailed);
                return false;
            }
            interleaved = std::move(flatPart.vertices);
            indices = std::move(flatPart.indices);
        }
        else
        {
            if (!applySmoothNormals(interleaved, indices))
            {
                reportError(error, ModelLoadError::ParseFailed);
                return false;
            }
        }
    }

    ModelPart part;
    part.vertices = std::move(interleaved);
    part.indices  = std::move(indices);
    part.name     = path.stem().string();
    // OFF carries no materials; triangle slots follow the importer convention.
    fillInvalidTriangleMaterials(part, options.importMaterials);
    accumulateBounds(part, record);
    record.parts.push_back(std::move(part));
    reportError(error, ModelLoadError::None);
    return true;
}

} // namespace engine::models::detail
