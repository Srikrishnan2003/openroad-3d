#pragma once

#include "engine/core/road_types.hpp"

#include <cstdint>
#include <string>
#include <vector>

namespace orr {

// Compact custom binary world file format (.orr)
// Demonstrates Payback-style storage efficiency:
//  - Quantized int16 delta-encoded control points (0.25m precision)
//  - Packed 1-byte width + flags per point
//  - CRC32 integrity checksum
// Entire 13 km scenic highway + 1,073 km^2 world seed fits in ~412 bytes!
struct BinaryWorldHeader {
    char magic[4];       // "ORR1"
    uint16_t version;    // 1
    uint16_t pointCount; // number of road control points
    uint32_t seed;       // deterministic procedural terrain/prop seed
    int32_t originX;     // quantized start X (0.25 m units)
    int32_t originY;     // quantized start Y (0.25 m units)
    int32_t originZ;     // quantized start Z (0.25 m units)
    uint32_t payloadCrc; // CRC32 of encoded control point records
};

struct PackStats {
    size_t binaryBytes = 0;         // .orr file size on disk
    size_t rawFloatBytes = 0;       // naive float struct array size
    size_t equivalentJsonBytes = 0; // approximate human-readable JSON size
    size_t naiveBakedMeshBytes = 0; // what 1,073 km^2 terrain would cost at 8m grid without procedural streaming
};

uint32_t crc32(const uint8_t* data, size_t len);

std::vector<uint8_t> packWorldBinary(uint32_t seed, const std::vector<RoadControlPoint>& cps);
bool unpackWorldBinary(const std::vector<uint8_t>& blob,
                       uint32_t& outSeed,
                       std::vector<RoadControlPoint>& outCps,
                       std::string* outErr = nullptr);

bool writeBinaryFile(const std::string& path, const std::vector<uint8_t>& blob);
bool readBinaryFile(const std::string& path, std::vector<uint8_t>& outBlob, std::string* outErr = nullptr);

PackStats computePackStats(const std::vector<RoadControlPoint>& cps,
                           size_t binaryBytes,
                           int totalWorldChunks = 16384,
                           int chunkVerts = 33);

} // namespace orr
