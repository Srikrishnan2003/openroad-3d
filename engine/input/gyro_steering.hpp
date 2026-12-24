#pragma once

#include "engine/core/math.hpp"

#include <cmath>
#include <cstdint>

namespace orr {

// Minimal speed-adaptive 1-Euro Filter (Casiez et al., CHI 2012).
// Eliminates hand-tremor jitter when holding steady while keeping ultra-low lag on fast flicks.
class OneEuroFilter {
public:
    OneEuroFilter(float minCutoff = 1.6f, float beta = 1.8f, float dCutoff = 1.0f)
        : minCutoff_(minCutoff), beta_(beta), dCutoff_(dCutoff) {}

    void reset() { initialized_ = false; xPrev_ = 0.0f; dxPrev_ = 0.0f; }

    float filter(float x, float dt) {
        if (!initialized_ || dt <= 1e-5f || dt > 0.25f) {
            initialized_ = true;
            xPrev_ = x;
            dxPrev_ = 0.0f;
            return x;
        }
        float dx = (x - xPrev_) / dt;
        float aD = alpha(dCutoff_, dt);
        float dxHat = aD * dx + (1.0f - aD) * dxPrev_;

        float cutoff = minCutoff_ + beta_ * std::abs(dxHat);
        float aX = alpha(cutoff, dt);
        float xHat = aX * x + (1.0f - aX) * xPrev_;

        xPrev_ = xHat;
        dxPrev_ = dxHat;
        return xHat;
    }

private:
    static float alpha(float cutoffHz, float dt) {
        float tau = 1.0f / (kTwoPi * std::max(cutoffHz, 0.01f));
        return 1.0f / (1.0f + tau / dt);
    }

    float minCutoff_;
    float beta_;
    float dCutoff_;
    float xPrev_ = 0.0f;
    float dxPrev_ = 0.0f;
    bool initialized_ = false;
};

// Near-perfect, zero-bloat tilt/gyro steering processor for landscape mobile racing:
//   1. Prefers Android GAME_ROTATION_VECTOR (hardware-fused gyro+accel, immune to magnet distortion)
//   2. Falls back to a compact Complementary Filter (GYROSCOPE + ACCELEROMETER) or ACCEL-only
//   3. Auto-detects landscape orientation flip (ROTATION_90 vs ROTATION_270) with ZERO JNI
//   4. Viewing-pitch invariant steering angle (works sitting up or leaning back on a couch)
//   5. 1-Euro adaptive low-pass filter (rock-solid center + zero flick latency)
//   6. Smooth remapped deadzone + cubic expo precision curve + instant zero-recalibration
class GyroSteering {
public:
    static constexpr float kDeadzoneRad = 1.8f * (kPi / 180.0f);  // 1.8 deg steady center
    static constexpr float kMaxTiltRad  = 28.0f * (kPi / 180.0f); // 28 deg comfortable full lock
    static constexpr float kExpo        = 0.45f;                  // 45% cubic blend for micro highway control

    void reset() {
        filter_.reset();
        rawAngle_ = 0.0f;
        fusedAngle_ = 0.0f;
        centerOffset_ = 0.0f;
        steer_ = 0.0f;
        landscapeSign_ = 1.0f;
        accelAngle_ = 0.0f;
        hasAngle_ = false;
        pendingCalibrate_ = false;
    }

    // Re-zero current comfortable resting hold angle as straight ahead
    void calibrateCenter() {
        if (hasAngle_) {
            centerOffset_ = clampf(rawAngle_, -0.35f, 0.35f);
            pendingCalibrate_ = false;
            filter_.reset();
        } else {
            pendingCalibrate_ = true;
        }
    }

    // Feed Android ASENSOR_TYPE_GAME_ROTATION_VECTOR (qx, qy, qz; qw reconstructed)
    void feedGameRotationVector(float qx, float qy, float qz, float dt) {
        float sq = qx * qx + qy * qy + qz * qz;
        float qw = (sq < 1.0f) ? std::sqrt(1.0f - sq) : 0.0f;

        // World UP expressed in device coords (3rd row of R), negated -> gravity direction
        float gx = -2.0f * (qx * qz - qw * qy);
        float gy = -2.0f * (qy * qz + qw * qx);

        updateFromGravity(gx, gy, dt);
    }

    // Fallback: feed ASENSOR_TYPE_ACCELEROMETER (m/s^2 -> normalized unit gravity)
    void feedAccelerometer(float ax, float ay, float az, float dt, bool fuseDirectly = true) {
        (void)az;
        constexpr float kInvG = 1.0f / 9.81f;
        float gAngle = computeWheelAngle(ax * kInvG, ay * kInvG);
        accelAngle_ = gAngle;
        if (fuseDirectly) {
            rawAngle_ = gAngle;
            hasAngle_ = true;
            updateOutput(dt);
        } else if (!hasAngle_) {
            fusedAngle_ = gAngle;
            rawAngle_ = gAngle;
            hasAngle_ = true;
        }
    }

    // Fallback: fuse ASENSOR_TYPE_GYROSCOPE Z-axis (rad/s) with latest accelAngle_
    void feedGyroscopeZ(float gzRadPerSec, float dt) {
        if (dt <= 0.0f || dt > 0.2f) return;
        // 98% crisp gyro integration + 2% gravity pull eliminates drift over minutes!
        constexpr float kAlpha = 0.98f;
        float gyroDelta = gzRadPerSec * dt;
        fusedAngle_ = kAlpha * (fusedAngle_ + gyroDelta) + (1.0f - kAlpha) * accelAngle_;
        rawAngle_ = fusedAngle_;
        hasAngle_ = true;
        updateOutput(dt);
    }

    // Smoothly map filtered steering angle through remapped deadzone + expo curve -> [-1, +1]
    static float shapeSteering(float angleRad) {
        float absA = std::abs(angleRad);
        if (absA <= kDeadzoneRad) return 0.0f;
        float norm = clampf((absA - kDeadzoneRad) / (kMaxTiltRad - kDeadzoneRad), 0.0f, 1.0f);
        // Linear + cubic blend: delicate straight-line control, crisp authority at full lock
        float curved = (1.0f - kExpo) * norm + kExpo * (norm * norm * norm);
        return (angleRad >= 0.0f) ? curved : -curved;
    }

    float steer() const { return steer_; }
    float angleDeg() const { return (rawAngle_ - centerOffset_) * (180.0f / kPi); }
    bool hasSignal() const { return hasAngle_; }

private:
    float computeWheelAngle(float gx, float gy) {
        // Auto-detect ROTATION_90 (+X down) vs ROTATION_270 (-X down) with hysteresis near flat
        if (std::abs(gx) > 0.16f) {
            float newSign = (gx >= 0.0f) ? 1.0f : -1.0f;
            if (newSign != landscapeSign_) {
                landscapeSign_ = newSign;
                centerOffset_ = 0.0f;
                filter_.reset();
            }
        }
        // atan2(sign * gy, |gx|) divides out viewing pitch angle automatically!
        return std::atan2(landscapeSign_ * gy, std::max(std::abs(gx), 0.12f));
    }

    void updateFromGravity(float gx, float gy, float dt) {
        if (!std::isfinite(gx) || !std::isfinite(gy)) return;
        rawAngle_ = computeWheelAngle(gx, gy);
        hasAngle_ = true;
        updateOutput(dt);
    }

    void updateOutput(float dt) {
        if (!std::isfinite(rawAngle_)) return;
        if (pendingCalibrate_) {
            centerOffset_ = clampf(rawAngle_, -0.35f, 0.35f);
            pendingCalibrate_ = false;
            filter_.reset();
        }
        float centered = rawAngle_ - centerOffset_;
        float smooth = filter_.filter(centered, dt);
        steer_ = shapeSteering(smooth);
    }

    OneEuroFilter filter_{1.6f, 1.8f, 1.0f};
    float rawAngle_ = 0.0f;
    float fusedAngle_ = 0.0f;
    float accelAngle_ = 0.0f;
    float centerOffset_ = 0.0f;
    float steer_ = 0.0f;
    float landscapeSign_ = 1.0f;
    bool hasAngle_ = false;
    bool pendingCalibrate_ = false;
};

} // namespace orr
