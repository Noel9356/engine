// File-to-pixels texture decoding (internal).
//
// The module core binds capabilities and manages texture handles; this unit
// owns the decode step behind the file-loading entry points. The stb_image
// implementation lives here and only here, and the dimension cap the KTX
// container path enforces (maximumKtxTextureSize) gates every decoded file
// before any pixel-sized allocation happens.

#pragma once

#include <engine/renderer/capabilities.hpp>

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace engine::renderer
{

// Decodes an image file (whatever stb_image handles: PNG, JPEG, TGA, ...)
// into RGBA8 pixels, matching what the KTX container's RGBA payload path
// produces (four bytes per texel, rows in top-left origin order). Header
// dimensions are validated BEFORE the decode runs: stb_image allocates
// straight from the file's own headers, so a crafted image that declares
// huge extents cannot force a huge allocation into the process. The KTX
// container path caps its loads with the same maximumKtxTextureSize.
// Returns false (with failureReason filled and error set to InvalidTexture)
// for unreadable, malformed or oversized files.
bool decodeUncompressedTextureFile(const char *filePath, std::vector<std::uint8_t> &outPixels,
    std::uint32_t &outWidth, std::uint32_t &outHeight, RenderError *error, std::string &failureReason);

} // namespace engine::renderer
