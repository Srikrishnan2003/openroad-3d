#pragma once

#include "engine/gfx/gl_loader.hpp"

#include <cstddef>
#include <cstdint>
#include <cstring>

namespace orr::assets {

// ASTC 6x6 GPU-compressed seamless texture loader (zero external decoder library needed!).
// Standard 16-byte .astc file header (ARM specification):
//   bytes 0..3   : magic 0x13, 0xAB, 0xA1, 0x5C
//   bytes 4..6   : blockdim_x, blockdim_y, blockdim_z (6, 6, 1 for 2D ASTC 6x6)
//   bytes 7..9   : 24-bit little-endian xsize (width)
//   bytes 10..12 : 24-bit little-endian ysize (height)
//   bytes 13..15 : 24-bit little-endian zsize (depth == 1)
constexpr uint32_t kGlCompressedRgbaAstc6x6Khr = 0x93B4u;

struct AstcHeaderInfo {
    bool valid = false;
    uint8_t blockX = 0;
    uint8_t blockY = 0;
    uint8_t blockZ = 0;
    uint32_t width = 0;
    uint32_t height = 0;
    uint32_t depth = 0;
    size_t expectedPayloadBytes = 0;
    const uint8_t* payload = nullptr;
};

inline uint32_t readU24LE(const uint8_t* p) {
    return static_cast<uint32_t>(p[0]) |
           (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16);
}

inline AstcHeaderInfo parseAstc6x6(const uint8_t* data, size_t size) {
    AstcHeaderInfo info{};
    if (!data || size <= 16) return info;

    static constexpr uint8_t kMagic[4] = {0x13u, 0xABu, 0xA1u, 0x5Cu};
    if (std::memcmp(data, kMagic, 4) != 0) return info;

    info.blockX = data[4];
    info.blockY = data[5];
    info.blockZ = data[6];
    info.width  = readU24LE(data + 7);
    info.height = readU24LE(data + 10);
    info.depth  = readU24LE(data + 13);

    // Strictly validate ASTC 6x6 2D textures (e.g. 512x512 seamless asphalt/curb/facade)
    if (info.blockX != 6 || info.blockY != 6 || info.blockZ != 1) return info;
    if (info.width == 0 || info.height == 0 || info.depth != 1) return info;
    if (info.width > 4096 || info.height > 4096) return info;

    const size_t bx = (static_cast<size_t>(info.width) + 5u) / 6u;
    const size_t by = (static_cast<size_t>(info.height) + 5u) / 6u;
    info.expectedPayloadBytes = bx * by * 16u; // 128 bits (16 B) per ASTC block

    if (size != 16u + info.expectedPayloadBytes) return info;
    info.payload = data + 16u;
    info.valid = true;
    return info;
}

// Uploads a validated ASTC 6x6 blob straight to the GPU (caller verifies GL_KHR_texture_compression_astc_ldr).
inline bool uploadAstc6x6(const uint8_t* data, size_t size, GLuint texId, bool repeat = true) {
    AstcHeaderInfo info = parseAstc6x6(data, size);
    if (!info.valid || !texId || !gl::compressedTexImage2D) return false;

    const GLint wrap = static_cast<GLint>(repeat ? 0x2901u /*GL_REPEAT*/ : GL_CLAMP_TO_EDGE_V);
    gl::bindTexture(GL_TEXTURE_2D_V, texId);
    gl::texParameteri(GL_TEXTURE_2D_V, GL_TEXTURE_MIN_FILTER_V, static_cast<GLint>(GL_LINEAR_V));
    gl::texParameteri(GL_TEXTURE_2D_V, GL_TEXTURE_MAG_FILTER_V, static_cast<GLint>(GL_LINEAR_V));
    gl::texParameteri(GL_TEXTURE_2D_V, GL_TEXTURE_WRAP_S_V, wrap);
    gl::texParameteri(GL_TEXTURE_2D_V, GL_TEXTURE_WRAP_T_V, wrap);
    gl::compressedTexImage2D(GL_TEXTURE_2D_V, 0, kGlCompressedRgbaAstc6x6Khr,
                             static_cast<GLsizei>(info.width),
                             static_cast<GLsizei>(info.height),
                             0,
                             static_cast<GLsizei>(info.expectedPayloadBytes),
                             info.payload);
    return true;
}

} // namespace orr::assets
