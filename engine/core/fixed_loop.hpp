#pragma once

#include "engine/core/math.hpp"

#include <cmath>
#include <cstdint>

namespace orr {

// Fixed-timestep accumulator with frame-delta guard (max 0.05s) and render interpolation factor.
struct FixedLoopState {
    static constexpr float kFixedDt    = 1.0f / 120.0f;
    static constexpr float kMaxFrameDt = 0.05f;

    float accumulator = 0.0f;
    float alpha = 0.0f;

    // Clamps incoming frame delta, advances accumulator scaled by timeScale, returns step count.
    int beginFrame(float rawFrameDt, float timeScale = 1.0f) {
        float clamped = clampf(rawFrameDt, 0.0f, kMaxFrameDt);
        accumulator += clamped * clampf(timeScale, 0.0f, 4.0f);
        int steps = static_cast<int>(accumulator / kFixedDt);
        if (steps > 8) {
            steps = 8;
            accumulator = static_cast<float>(steps) * kFixedDt;
        }
        return steps;
    }

    bool consumeStep() {
        if (accumulator >= kFixedDt) {
            accumulator -= kFixedDt;
            return true;
        }
        return false;
    }

    float computeAlpha() {
        alpha = clampf(accumulator / kFixedDt, 0.0f, 1.0f);
        return alpha;
    }

    void reset() {
        accumulator = 0.0f;
        alpha = 0.0f;
    }
};

// Floating-origin manager: snaps the render origin in ~200 m increments whenever the camera/player
// drifts farther than kThreshold from (ox, oz), keeping GPU float32 vertex & matrix math tightly
// bounded inside [-200m, +200m] with zero precision jitter even across a 32.7 km world.
struct FloatingOrigin {
    static constexpr double kThreshold = 200.0;

    double ox = 0.0;
    double oz = 0.0;
    uint64_t rebaseCount = 0;

    // Returns true if the origin snapped to a new 200 m grid cell this frame.
    bool update(double worldX, double worldZ) {
        bool rebased = false;
        if (std::fabs(worldX - ox) > kThreshold) {
            ox = std::floor(worldX / kThreshold) * kThreshold;
            rebased = true;
        }
        if (std::fabs(worldZ - oz) > kThreshold) {
            oz = std::floor(worldZ / kThreshold) * kThreshold;
            rebased = true;
        }
        if (rebased) ++rebaseCount;
        return rebased;
    }

    void reset(double worldX = 0.0, double worldZ = 0.0) {
        ox = std::floor(worldX / kThreshold) * kThreshold;
        oz = std::floor(worldZ / kThreshold) * kThreshold;
    }

    Vec3 toLocal(const Vec3& worldPos) const {
        return {
            static_cast<float>(static_cast<double>(worldPos.x) - ox),
            worldPos.y,
            static_cast<float>(static_cast<double>(worldPos.z) - oz)
        };
    }

    Vec3 toLocal(float wx, float wy, float wz) const {
        return {
            static_cast<float>(static_cast<double>(wx) - ox),
            wy,
            static_cast<float>(static_cast<double>(wz) - oz)
        };
    }
};

// Keeps a low tracking crash camera cleanly inside the curb/bollard line and above bollard tops (~1.04m).
inline Vec3 clampCrashCamClearance(Vec3 desiredPos, bool onRoadBand, float signedLatOffset,
                                   float halfWidth, const Vec3& closestRoadPos,
                                   const Vec3& roadRight, float roadY, float terrainY, float carY) {
    float floorY = terrainY;
    if (onRoadBand) {
        float maxLat = std::max(1.2f, halfWidth - 1.35f);
        if (std::fabs(signedLatOffset) > maxLat) {
            float clampedLat = clampf(signedLatOffset, -maxLat, maxLat);
            desiredPos.x = closestRoadPos.x + roadRight.x * clampedLat;
            desiredPos.z = closestRoadPos.z + roadRight.z * clampedLat;
        }
        floorY = std::max(floorY, roadY);
    }
    const float minClearY = std::max(floorY + 1.55f, carY + 0.95f);
    desiredPos.y = std::max(desiredPos.y, minClearY);
    return desiredPos;
}

} // namespace orr
