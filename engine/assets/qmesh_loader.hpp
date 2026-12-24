#pragma once

#include "engine/assets/mesh_gen.hpp"
#include "engine/core/math.hpp"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <vector>

namespace orr::assets {

// Compact quantized/delta-encoded binary mesh format ("QMSH") for sculpted hero/traffic cars:
//   - 16-bit signed delta-encoded vertex positions relative to mesh AABB center (sub-mm precision!)
//   - 8-bit octahedral-encoded unit normals (2 bytes vs 12 bytes float3!)
//   - 8-bit RGB vertex color + 8-bit emissive + 8-bit roughness (5 bytes vs 20 bytes!)
//   - 16-bit triangle indices
// Total per vertex: 13 bytes packed vs 44 bytes raw float MeshVertex (~3.4x smaller on disk!)
#pragma pack(push, 1)
struct QMeshHeader {
    char magic[4];       // "QMSH"
    uint16_t version;    // 1
    uint16_t vertCount;
    uint32_t indexCount;
    float minPos[3];
    float scale[3];      // (maxPos - minPos) / 65535.0f
};
#pragma pack(pop)

inline void encodeOctNormal(const Vec3& n, int8_t out[2]) {
    float l1 = std::fabs(n.x) + std::fabs(n.y) + std::fabs(n.z);
    if (l1 < 1e-6f) { out[0] = 0; out[1] = 0; return; }
    float ox = n.x / l1;
    float oy = n.y / l1;
    if (n.z < 0.0f) {
        float sx = (ox >= 0.0f) ? 1.0f : -1.0f;
        float sy = (oy >= 0.0f) ? 1.0f : -1.0f;
        float nx = (1.0f - std::fabs(oy)) * sx;
        float ny = (1.0f - std::fabs(ox)) * sy;
        ox = nx;
        oy = ny;
    }
    auto toI8 = [](float v) -> int8_t {
        return static_cast<int8_t>(clampf(std::round(v * 127.0f), -127.0f, 127.0f));
    };
    out[0] = toI8(ox);
    out[1] = toI8(oy);
}

inline Vec3 decodeOctNormal(const int8_t in[2]) {
    float ox = static_cast<float>(in[0]) / 127.0f;
    float oy = static_cast<float>(in[1]) / 127.0f;
    float oz = 1.0f - std::fabs(ox) - std::fabs(oy);
    if (oz < 0.0f) {
        float sx = (ox >= 0.0f) ? 1.0f : -1.0f;
        float sy = (oy >= 0.0f) ? 1.0f : -1.0f;
        float nx = (1.0f - std::fabs(oy)) * sx;
        float ny = (1.0f - std::fabs(ox)) * sy;
        ox = nx;
        oy = ny;
    }
    return normalize({ox, oy, oz});
}

inline bool encodeQMesh(const meshgen::MeshData& md, std::vector<uint8_t>& outBlob) {
    if (md.verts.empty() || md.verts.size() > 65535u || md.indices.empty()) return false;

    float minP[3] = {md.verts[0].x, md.verts[0].y, md.verts[0].z};
    float maxP[3] = {md.verts[0].x, md.verts[0].y, md.verts[0].z};
    for (const auto& v : md.verts) {
        if (v.x < minP[0]) minP[0] = v.x;
        if (v.y < minP[1]) minP[1] = v.y;
        if (v.z < minP[2]) minP[2] = v.z;
        if (v.x > maxP[0]) maxP[0] = v.x;
        if (v.y > maxP[1]) maxP[1] = v.y;
        if (v.z > maxP[2]) maxP[2] = v.z;
    }

    QMeshHeader hdr{};
    std::memcpy(hdr.magic, "QMSH", 4);
    hdr.version = 1;
    hdr.vertCount = static_cast<uint16_t>(md.verts.size());
    hdr.indexCount = static_cast<uint32_t>(md.indices.size());
    for (int k = 0; k < 3; ++k) {
        hdr.minPos[k] = minP[k];
        float ext = maxP[k] - minP[k];
        hdr.scale[k] = (ext > 1e-6f) ? (ext / 65535.0f) : 0.0f;
    }

    constexpr size_t kVertBytes = 13; // 3x int16 delta + 2x int8 octN + 5x uint8 color/mat
    const size_t totalBytes = sizeof(hdr) + md.verts.size() * kVertBytes + md.indices.size() * sizeof(uint16_t);
    outBlob.resize(totalBytes);
    std::memcpy(outBlob.data(), &hdr, sizeof(hdr));

    uint8_t* dst = outBlob.data() + sizeof(hdr);
    int32_t prev[3] = {0, 0, 0};
    auto quant = [&](float val, int k) -> int32_t {
        if (hdr.scale[k] <= 0.0f) return 0;
        return static_cast<int32_t>(clampf(std::round((val - hdr.minPos[k]) / hdr.scale[k]), 0.0f, 65535.0f));
    };

    for (const auto& v : md.verts) {
        int32_t q[3] = {quant(v.x, 0), quant(v.y, 1), quant(v.z, 2)};
        // Unsigned mod-65536 delta fits losslessly in uint16_t for full [0..65535] quantized range!
        uint16_t d[3] = {
            static_cast<uint16_t>((q[0] - prev[0]) & 0xFFFF),
            static_cast<uint16_t>((q[1] - prev[1]) & 0xFFFF),
            static_cast<uint16_t>((q[2] - prev[2]) & 0xFFFF)
        };
        prev[0] = q[0];
        prev[1] = q[1];
        prev[2] = q[2];
        std::memcpy(dst, d, 6);
        dst += 6;

        int8_t oct[2];
        encodeOctNormal({v.nx, v.ny, v.nz}, oct);
        dst[0] = static_cast<uint8_t>(oct[0]);
        dst[1] = static_cast<uint8_t>(oct[1]);
        dst += 2;

        auto toU8 = [](float x) -> uint8_t {
            return static_cast<uint8_t>(clampf(std::round(x * 255.0f), 0.0f, 255.0f));
        };
        dst[0] = toU8(v.r);
        dst[1] = toU8(v.g);
        dst[2] = toU8(v.b);
        dst[3] = toU8(v.emissive);
        dst[4] = toU8(v.roughness);
        dst += 5;
    }

    for (uint32_t idx : md.indices) {
        uint16_t i16 = static_cast<uint16_t>(idx & 0xFFFFu);
        std::memcpy(dst, &i16, sizeof(uint16_t));
        dst += sizeof(uint16_t);
    }
    return true;
}

inline bool decodeQMesh(const uint8_t* data, size_t size, meshgen::MeshData& outMd) {
    if (!data || size < sizeof(QMeshHeader)) return false;
    QMeshHeader hdr{};
    std::memcpy(&hdr, data, sizeof(hdr));
    if (std::memcmp(hdr.magic, "QMSH", 4) != 0 || hdr.version != 1) return false;
    if (hdr.vertCount == 0 || hdr.indexCount == 0) return false;

    constexpr size_t kVertBytes = 13;
    const size_t expected = sizeof(hdr) +
                            static_cast<size_t>(hdr.vertCount) * kVertBytes +
                            static_cast<size_t>(hdr.indexCount) * sizeof(uint16_t);
    if (size != expected) return false;

    outMd.verts.resize(hdr.vertCount);
    outMd.indices.resize(hdr.indexCount);

    const uint8_t* src = data + sizeof(hdr);
    uint16_t acc[3] = {0, 0, 0};
    for (uint16_t i = 0; i < hdr.vertCount; ++i) {
        uint16_t d[3];
        std::memcpy(d, src, 6);
        src += 6;
        acc[0] = static_cast<uint16_t>(acc[0] + d[0]);
        acc[1] = static_cast<uint16_t>(acc[1] + d[1]);
        acc[2] = static_cast<uint16_t>(acc[2] + d[2]);

        int8_t oct[2] = {static_cast<int8_t>(src[0]), static_cast<int8_t>(src[1])};
        src += 2;
        Vec3 n = decodeOctNormal(oct);

        auto& v = outMd.verts[i];
        v.x = hdr.minPos[0] + static_cast<float>(acc[0]) * hdr.scale[0];
        v.y = hdr.minPos[1] + static_cast<float>(acc[1]) * hdr.scale[1];
        v.z = hdr.minPos[2] + static_cast<float>(acc[2]) * hdr.scale[2];
        v.nx = n.x;
        v.ny = n.y;
        v.nz = n.z;
        v.r = static_cast<float>(src[0]) / 255.0f;
        v.g = static_cast<float>(src[1]) / 255.0f;
        v.b = static_cast<float>(src[2]) / 255.0f;
        v.emissive  = static_cast<float>(src[3]) / 255.0f;
        v.roughness = static_cast<float>(src[4]) / 255.0f;
        src += 5;
    }

    for (uint32_t i = 0; i < hdr.indexCount; ++i) {
        uint16_t i16 = 0;
        std::memcpy(&i16, src, sizeof(uint16_t));
        src += sizeof(uint16_t);
        if (i16 >= hdr.vertCount) return false;
        outMd.indices[i] = static_cast<uint32_t>(i16);
    }
    return true;
}

} // namespace orr::assets
