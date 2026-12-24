#pragma once

#include <cstddef>
#include <cstdint>
#include <cstring>

namespace orr::assets {

// Lightweight container header validator & pluggable decoder slot for short mono Opus (24-32 kbps)
// impact stems (crash crunches, exhaust pops, thunder). Supports:
//   - "OPS1": compact raw framed Opus header (12 B + payload) for minimal zero-demuxer bundles
//   - "OggS": standard Ogg Opus stream header detection (checked for valid magic & length)
// Actual libopus decoding attaches via setDecoderFn() so the lean ~1.1 MB core stays dependency-free.
struct OpusStemInfo {
    bool valid = false;
    bool isOgg = false;
    uint16_t sampleRate = 24000;
    uint8_t channels = 1;
    uint8_t bitrateKbps = 24;
    size_t payloadBytes = 0;
    const uint8_t* payload = nullptr;
};

#pragma pack(push, 1)
struct Ops1Header {
    char magic[4];       // "OPS1"
    uint16_t sampleRate; // 16000 / 24000 / 48000
    uint8_t channels;    // 1 (mono)
    uint8_t bitrateKbps; // 24..32 recommended
    uint32_t payloadLen;
};
#pragma pack(pop)

inline OpusStemInfo parseOpusStem(const uint8_t* data, size_t size) {
    OpusStemInfo info{};
    if (!data || size < 12) return info;

    if (std::memcmp(data, "OPS1", 4) == 0) {
        Ops1Header hdr{};
        std::memcpy(&hdr, data, sizeof(hdr));
        if (hdr.channels != 1) return info;
        if (hdr.sampleRate < 8000 || hdr.sampleRate > 48000) return info;
        if (hdr.bitrateKbps < 12 || hdr.bitrateKbps > 64) return info;
        if (size != sizeof(hdr) + static_cast<size_t>(hdr.payloadLen) || hdr.payloadLen == 0) return info;
        info.valid = true;
        info.isOgg = false;
        info.sampleRate = hdr.sampleRate;
        info.channels = hdr.channels;
        info.bitrateKbps = hdr.bitrateKbps;
        info.payloadBytes = hdr.payloadLen;
        info.payload = data + sizeof(hdr);
        return info;
    }

    if (size >= 28 && std::memcmp(data, "OggS", 4) == 0) {
        info.valid = true;
        info.isOgg = true;
        info.sampleRate = 48000;
        info.channels = 1;
        info.bitrateKbps = 24;
        info.payloadBytes = size;
        info.payload = data;
        return info;
    }

    return info;
}

using OpusDecodeFn = size_t (*)(const OpusStemInfo& stem, int16_t* outMono, size_t maxFrames, void* userCtx);

struct OpusDecoderSlot {
    OpusDecodeFn decodeFn = nullptr;
    void* userCtx = nullptr;

    void attach(OpusDecodeFn fn, void* ctx = nullptr) {
        decodeFn = fn;
        userCtx = ctx;
    }

    bool ready() const { return decodeFn != nullptr; }

    size_t decode(const uint8_t* blob, size_t blobBytes, int16_t* outMono, size_t maxFrames) const {
        if (!decodeFn || !outMono || maxFrames == 0) return 0;
        OpusStemInfo info = parseOpusStem(blob, blobBytes);
        if (!info.valid) return 0;
        return decodeFn(info, outMono, maxFrames, userCtx);
    }
};

} // namespace orr::assets
