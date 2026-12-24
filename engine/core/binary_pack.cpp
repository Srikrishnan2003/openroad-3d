#include "engine/core/binary_pack.hpp"

#include <cstdio>
#include <cstring>

namespace orr {

namespace {

constexpr float kQuantScale = 4.0f;      // 0.25 m resolution
constexpr float kInvQuantScale = 0.25f;

void appendBytes(std::vector<uint8_t>& out, const void* ptr, size_t n) {
    const auto* p = static_cast<const uint8_t*>(ptr);
    out.insert(out.end(), p, p + n);
}

int16_t clampI16(int32_t v) {
    if (v > 32767) return 32767;
    if (v < -32768) return -32768;
    return static_cast<int16_t>(v);
}

} // namespace

uint32_t crc32(const uint8_t* data, size_t len) {
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = 0; i < len; ++i) {
        crc ^= static_cast<uint32_t>(data[i]);
        for (int b = 0; b < 8; ++b) {
            uint32_t mask = -(crc & 1u);
            crc = (crc >> 1) ^ (0xEDB88320u & mask);
        }
    }
    return ~crc;
}

std::vector<uint8_t> packWorldBinary(uint32_t seed, const std::vector<RoadControlPoint>& cps) {
    BinaryWorldHeader hdr{};
    std::memcpy(hdr.magic, "ORR1", 4);
    hdr.version = 1;
    hdr.pointCount = static_cast<uint16_t>(cps.size());
    hdr.seed = seed;

    std::vector<uint8_t> payload;
    payload.reserve(cps.size() * 8);

    int32_t prevX = 0, prevY = 0, prevZ = 0;
    if (!cps.empty()) {
        prevX = static_cast<int32_t>(std::lround(cps[0].pos.x * kQuantScale));
        prevY = static_cast<int32_t>(std::lround(cps[0].pos.y * kQuantScale));
        prevZ = static_cast<int32_t>(std::lround(cps[0].pos.z * kQuantScale));
        hdr.originX = prevX;
        hdr.originY = prevY;
        hdr.originZ = prevZ;
    }

    for (size_t i = 0; i < cps.size(); ++i) {
        int32_t qx = static_cast<int32_t>(std::lround(cps[i].pos.x * kQuantScale));
        int32_t qy = static_cast<int32_t>(std::lround(cps[i].pos.y * kQuantScale));
        int32_t qz = static_cast<int32_t>(std::lround(cps[i].pos.z * kQuantScale));

        int16_t dx = clampI16(qx - prevX);
        int16_t dy = clampI16(qy - prevY);
        int16_t dz = clampI16(qz - prevZ);

        prevX += dx;
        prevY += dy;
        prevZ += dz;

        uint8_t qWidth = static_cast<uint8_t>(clampf(std::round(cps[i].halfWidth * 8.0f), 0.0f, 255.0f));
        uint8_t flags = cps[i].flags;

        appendBytes(payload, &dx, sizeof(dx));
        appendBytes(payload, &dy, sizeof(dy));
        appendBytes(payload, &dz, sizeof(dz));
        appendBytes(payload, &qWidth, sizeof(qWidth));
        appendBytes(payload, &flags, sizeof(flags));
    }

    hdr.payloadCrc = crc32(payload.data(), payload.size());

    std::vector<uint8_t> blob;
    blob.reserve(sizeof(hdr) + payload.size());
    appendBytes(blob, &hdr, sizeof(hdr));
    blob.insert(blob.end(), payload.begin(), payload.end());
    return blob;
}

bool unpackWorldBinary(const std::vector<uint8_t>& blob,
                       uint32_t& outSeed,
                       std::vector<RoadControlPoint>& outCps,
                       std::string* outErr) {
    if (blob.size() < sizeof(BinaryWorldHeader)) {
        if (outErr) *outErr = "file smaller than ORR1 header";
        return false;
    }

    BinaryWorldHeader hdr{};
    std::memcpy(&hdr, blob.data(), sizeof(hdr));
    if (std::memcmp(hdr.magic, "ORR1", 4) != 0 || hdr.version != 1) {
        if (outErr) *outErr = "invalid ORR1 magic or version";
        return false;
    }

    constexpr size_t kRecSize = 8;
    size_t expectedPayload = static_cast<size_t>(hdr.pointCount) * kRecSize;
    if (blob.size() != sizeof(hdr) + expectedPayload) {
        if (outErr) *outErr = "unexpected ORR1 payload size";
        return false;
    }

    const uint8_t* payload = blob.data() + sizeof(hdr);
    if (crc32(payload, expectedPayload) != hdr.payloadCrc) {
        if (outErr) *outErr = "ORR1 CRC32 checksum mismatch";
        return false;
    }

    outSeed = hdr.seed;
    outCps.clear();
    outCps.reserve(hdr.pointCount);

    int32_t cx = hdr.originX;
    int32_t cy = hdr.originY;
    int32_t cz = hdr.originZ;

    for (size_t i = 0; i < hdr.pointCount; ++i) {
        const uint8_t* rec = payload + i * kRecSize;
        int16_t dx = 0, dy = 0, dz = 0;
        std::memcpy(&dx, rec + 0, 2);
        std::memcpy(&dy, rec + 2, 2);
        std::memcpy(&dz, rec + 4, 2);
        uint8_t qWidth = rec[6];
        uint8_t flags = rec[7];

        cx += dx;
        cy += dy;
        cz += dz;

        RoadControlPoint cp;
        cp.pos = {
            static_cast<float>(cx) * kInvQuantScale,
            static_cast<float>(cy) * kInvQuantScale,
            static_cast<float>(cz) * kInvQuantScale
        };
        cp.halfWidth = static_cast<float>(qWidth) / 8.0f;
        cp.flags = flags;
        outCps.push_back(cp);
    }

    return true;
}

bool writeBinaryFile(const std::string& path, const std::vector<uint8_t>& blob) {
    FILE* fp = std::fopen(path.c_str(), "wb");
    if (!fp) return false;
    size_t written = blob.empty() ? 0 : std::fwrite(blob.data(), 1, blob.size(), fp);
    int rc = std::fclose(fp);
    return written == blob.size() && rc == 0;
}

bool readBinaryFile(const std::string& path, std::vector<uint8_t>& outBlob, std::string* outErr) {
    FILE* fp = std::fopen(path.c_str(), "rb");
    if (!fp) {
        if (outErr) *outErr = "failed to open file";
        return false;
    }
    if (std::fseek(fp, 0, SEEK_END) != 0) {
        std::fclose(fp);
        if (outErr) *outErr = "seek failed";
        return false;
    }
    long sz = std::ftell(fp);
    if (sz <= 0) {
        std::fclose(fp);
        if (outErr) *outErr = "empty file";
        return false;
    }
    std::fseek(fp, 0, SEEK_SET);
    outBlob.resize(static_cast<size_t>(sz));
    size_t rd = std::fread(outBlob.data(), 1, outBlob.size(), fp);
    std::fclose(fp);
    if (rd != outBlob.size()) {
        if (outErr) *outErr = "failed to read file";
        return false;
    }
    return true;
}

PackStats computePackStats(const std::vector<RoadControlPoint>& cps,
                           size_t binaryBytes,
                           int totalWorldChunks,
                           int chunkVerts) {
    PackStats st;
    st.binaryBytes = binaryBytes;
    st.rawFloatBytes = cps.size() * sizeof(RoadControlPoint);

    size_t jsonBytes = std::strlen("{\"seed\":539410654,\"points\":[]}");
    char buf[160];
    for (size_t i = 0; i < cps.size(); ++i) {
        if (i > 0) jsonBytes += 1;
        int n = std::snprintf(buf, sizeof(buf),
                              "{\"x\":%g,\"y\":%g,\"z\":%g,\"w\":%g,\"f\":%d}",
                              static_cast<double>(cps[i].pos.x),
                              static_cast<double>(cps[i].pos.y),
                              static_cast<double>(cps[i].pos.z),
                              static_cast<double>(cps[i].halfWidth),
                              static_cast<int>(cps[i].flags));
        if (n > 0) jsonBytes += static_cast<size_t>(n);
    }
    st.equivalentJsonBytes = jsonBytes;

    constexpr size_t kVertBytes = 32;
    st.naiveBakedMeshBytes = static_cast<size_t>(totalWorldChunks) *
                             static_cast<size_t>(chunkVerts * chunkVerts) *
                             kVertBytes;
    return st;
}

} // namespace orr
