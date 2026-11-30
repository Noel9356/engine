// stb_image decode implementation for texture_file.hpp.
//
// One decode entry point backs the renderer's file-loading capability calls:
// the header cap runs first (no pixel-sized allocation before the file's own
// dimensions are known to fit the engine's limit), then the decode, then one
// ownership handoff into the caller's vector.

#include "texture_file.hpp"

#include "ktx_texture_loader.hpp"
#include "render_errors.hpp"

#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <new>
#include <string>
#include <vector>

// Pulls in stb_image once for decodeUncompressedTextureFile; no other file
// in the module decodes images.
#define STB_IMAGE_IMPLEMENTATION
#include <stb_image.h>

namespace engine::renderer
{

bool decodeUncompressedTextureFile(const char *filePath, std::vector<std::uint8_t> &outPixels,
    std::uint32_t &outWidth, std::uint32_t &outHeight, RenderError *error, std::string &failureReason)
{
    outPixels.clear();
    outWidth       = 0;
    outHeight      = 0;
    failureReason.clear();

    int width          = 0;
    int height         = 0;
    int channelsInFile = 0;

    // Dimension cap runs BEFORE the decode: stb_image allocates w*h*4 bytes
    // straight from the file's own headers, so a crafted image declaring
    // huge extents cannot force a huge allocation into the process.
    // stb_image's internal guards only stop at 2^24 texels per dimension,
    // which is far above this engine's cap; rejecting the header here keeps
    // the allocation (and the decode time) out of the process entirely.
    // The KTX path caps its loads the same way (maximumKtxTextureSize).
    if (stbi_info(filePath, &width, &height, &channelsInFile) == 0 || width <= 0 || height <= 0
        || static_cast<std::uint32_t>(width) > maximumKtxTextureSize
        || static_cast<std::uint32_t>(height) > maximumKtxTextureSize)
    {
        std::fprintf(stderr,
            "renderer module: texture '%s' is %dx%d; dimensions are missing or above %u and rejected before "
            "decode\n",
            filePath,
            width,
            height,
            (unsigned)maximumKtxTextureSize);
        failureReason = "dimensions are missing or above the engine's texel cap";
        reportError(error, RenderError::InvalidTexture);
        return false;
    }

    stbi_uc *pixels = stbi_load(filePath, &width, &height, &channelsInFile, 4);
    if (pixels == nullptr)
    {
        const char *reason = stbi_failure_reason();
        std::fprintf(stderr, "renderer module: could not decode texture '%s': %s\n", filePath, reason);
        failureReason = reason != nullptr ? reason : "decode failed";
        reportError(error, RenderError::InvalidTexture);
        return false;
    }
    if (width <= 0 || height <= 0 || static_cast<std::uint32_t>(width) > maximumKtxTextureSize
        || static_cast<std::uint32_t>(height) > maximumKtxTextureSize)
    {
        std::fprintf(stderr,
            "renderer module: texture '%s' is %dx%d; dimensions above %u are rejected\n",
            filePath,
            width,
            height,
            (unsigned)maximumKtxTextureSize);
        failureReason = "dimensions above the engine's texel cap";
        stbi_image_free(pixels);
        reportError(error, RenderError::InvalidTexture);
        return false;
    }

    const std::size_t byteCount = static_cast<std::size_t>(width) * static_cast<std::size_t>(height) * 4u;
    try
    {
        outPixels.assign(pixels, pixels + byteCount);
    }
    catch (const std::bad_alloc &)
    {
        failureReason = "out of memory holding the decoded pixels";
        stbi_image_free(pixels);
        reportError(error, RenderError::InvalidTexture);
        return false;
    }
    stbi_image_free(pixels);
    outWidth   = static_cast<std::uint32_t>(width);
    outHeight  = static_cast<std::uint32_t>(height);
    reportError(error, RenderError::None);
    return true;
}

} // namespace engine::renderer
