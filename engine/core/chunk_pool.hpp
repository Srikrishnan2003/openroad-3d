#pragma once

#include <array>
#include <cmath>
#include <cstdint>
#include <limits>

namespace orr {

// Fixed-size LRU chunk pool: guarantees O(1) memory footprint regardless of how far you drive.
// Decoupled from game-specific World types so engine/ stays cleanly reusable.
template <typename SlotData, int Radius = 3, int ChunksPerAxis = 128>
class ChunkPool {
public:
    static constexpr int kRadius = Radius;
    static constexpr int kGrid = Radius * 2 + 1;
    static constexpr int kCapacity = kGrid * kGrid;
    static constexpr int kAxis = ChunksPerAxis;

    struct Slot {
        bool occupied = false;
        int32_t cx = 0;
        int32_t cz = 0;
        uint64_t lastUsedFrame = 0;
        SlotData data{};
    };

    Slot& at(int index) { return slots_[static_cast<size_t>(index)]; }
    const Slot& at(int index) const { return slots_[static_cast<size_t>(index)]; }

    static int32_t coordToChunk(float coord, float chunkSize) {
        return static_cast<int32_t>(std::floor(coord / chunkSize));
    }

    static bool isValidChunk(int32_t cx, int32_t cz) {
        return cx >= -kAxis / 2 && cx < kAxis / 2 &&
               cz >= -kAxis / 2 && cz < kAxis / 2;
    }

    int find(int32_t cx, int32_t cz) const {
        for (int i = 0; i < kCapacity; ++i) {
            if (slots_[i].occupied && slots_[i].cx == cx && slots_[i].cz == cz) {
                return i;
            }
        }
        return -1;
    }

    // Stream chunks around (centerX, centerZ) using explicit chunkSize. Calls buildFn(slotIndex, cx, cz, data)
    // only when a slot is loaded or recycled. Returns number of chunks built this frame.
    template <typename BuildFn>
    int update(float centerX, float centerZ, float chunkSize, uint64_t frameIndex, BuildFn&& buildFn) {
        int32_t pcx = coordToChunk(centerX, chunkSize);
        int32_t pcz = coordToChunk(centerZ, chunkSize);
        int built = 0;

        // First mark visible chunks as recently used so they are never evicted
        for (int dz = -kRadius; dz <= kRadius; ++dz) {
            for (int dx = -kRadius; dx <= kRadius; ++dx) {
                int32_t cx = pcx + dx;
                int32_t cz = pcz + dz;
                int idx = find(cx, cz);
                if (idx >= 0) {
                    slots_[idx].lastUsedFrame = frameIndex;
                }
            }
        }

        // Load missing chunks into empty or least-recently-used slots
        for (int dz = -kRadius; dz <= kRadius; ++dz) {
            for (int dx = -kRadius; dx <= kRadius; ++dx) {
                int32_t cx = pcx + dx;
                int32_t cz = pcz + dz;
                if (!isValidChunk(cx, cz)) continue;
                if (find(cx, cz) >= 0) continue;

                int victim = findVictimSlot();
                Slot& s = slots_[victim];
                s.occupied = true;
                s.cx = cx;
                s.cz = cz;
                s.lastUsedFrame = frameIndex;
                buildFn(victim, cx, cz, s.data);
                ++built;
            }
        }

        return built;
    }

    int occupiedCount() const {
        int n = 0;
        for (int i = 0; i < kCapacity; ++i) {
            if (slots_[i].occupied) ++n;
        }
        return n;
    }

private:
    int findVictimSlot() const {
        int bestIdx = 0;
        uint64_t bestFrame = std::numeric_limits<uint64_t>::max();
        for (int i = 0; i < kCapacity; ++i) {
            if (!slots_[i].occupied) return i;
            if (slots_[i].lastUsedFrame < bestFrame) {
                bestFrame = slots_[i].lastUsedFrame;
                bestIdx = i;
            }
        }
        return bestIdx;
    }

    std::array<Slot, kCapacity> slots_{};
};

} // namespace orr
