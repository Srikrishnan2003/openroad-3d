#pragma once

#include "engine/core/math.hpp"

#include <algorithm>
#include <cstdint>

namespace orr {

// Pure zero-allocation dynamic weather director shared across Desktop & Android.
// - Auto mode is ON by default so unpredictable weather rolls in and clears naturally
//   during every run without requiring any button toggle.
// - Keeps manual override available for the separate WX button / V key:
//   Auto -> Clear -> Rain -> Snow -> Auto.
struct WeatherDirector {
    static constexpr uint8_t kClear = 0;
    static constexpr uint8_t kRain  = 1;
    static constexpr uint8_t kSnow  = 2;

    bool autoMode = true;

    // Active rendered particle weather vs desired target weather (cross-fades cleanly via intensity=0!)
    uint8_t activeKind = kClear;
    uint8_t targetKind = kClear;
    float targetIntensity = 0.0f;

    // Smooth continuous physical outputs fed directly into shaders, physics grip & audio synth
    float intensity = 0.0f;      // 0..1 rain/snow particle & overcast strength
    float wetness = 0.0f;        // 0..1 road puddles, tire spray & wet specular (slow to dry!)
    float snowCover = 0.0f;      // 0..1 roadside/road edge snow dusting
    float lightningFlash = 0.0f; // 0..1 brief storm flash envelope

    // Internal timers & deterministic xorshift32 PRNG (seeded from wall clock each run)
    float stateTimer = 14.0f;
    float thunderTimer = 9.0f;
    uint32_t rngState = 0x9E3779B9u;
    int transitionCount = 0;

    void seed(uint32_t s) {
        rngState = (s != 0u) ? s : 0xA5A51337u;
        // First clear window starts briskly (11..22s) so players experience weather early in a run!
        stateTimer = range(11.0f, 22.0f);
        thunderTimer = range(6.5f, 13.0f);
    }

    void setManual(uint8_t kind) {
        autoMode = false;
        targetKind = (kind <= kSnow) ? kind : kClear;
        targetIntensity = (targetKind == kClear) ? 0.0f : 1.0f;
        if (targetKind == kRain) {
            thunderTimer = range(5.0f, 11.0f);
        }
    }

    // Immediate snap for deterministic screenshot/demo CLI startup (--weather rain/snow)
    void forceImmediate(uint8_t kind, float inten = 1.0f) {
        autoMode = false;
        activeKind = targetKind = (kind <= kSnow) ? kind : kClear;
        targetIntensity = (activeKind == kClear) ? 0.0f : clampf(inten, 0.0f, 1.0f);
        intensity = targetIntensity;
        wetness = (activeKind == kRain) ? 0.92f : (activeKind == kSnow ? 0.25f : 0.0f);
        snowCover = (activeKind == kSnow) ? 0.85f : 0.0f;
        lightningFlash = 0.0f;
    }

    // Separate WX button / V key cycle: Auto -> Clear -> Rain -> Snow -> Auto
    void cycleOverride() {
        if (autoMode) {
            setManual(kClear);
        } else if (targetKind == kClear) {
            setManual(kRain);
        } else if (targetKind == kRain) {
            setManual(kSnow);
        } else {
            autoMode = true;
            // Pick an unpredictable next shift soon so returning to Auto feels alive
            stateTimer = range(8.0f, 18.0f);
        }
    }

    // Advances weather smoothly. biomeW = {Meadow, RedCanyon/Desert, NeonCity/Alpine, Industrial}.
    // Returns true on frames where a lightning strike / thunder rumble should fire!
    bool update(float dt, const float biomeW[4]) {
        dt = clampf(dt, 0.0f, 0.1f);
        if (autoMode) {
            stateTimer -= dt;
            if (stateTimer <= 0.0f) {
                pickNextAutoState(biomeW);
            }
        }

        // Cross-fade particle kind cleanly through intensity ~ 0 so raindrops never snap into snow!
        if (activeKind != targetKind && activeKind != kClear && targetKind != kClear) {
            intensity = std::max(0.0f, intensity - dt * 0.24f);
            if (intensity <= 0.04f) {
                activeKind = targetKind;
            }
        } else {
            if (activeKind == kClear && targetKind != kClear) {
                activeKind = targetKind;
            }
            float rate = (targetIntensity > intensity) ? 0.16f : 0.12f; // ~6..8s seamless roll-in/clearing
            if (!autoMode) rate = (targetIntensity > intensity) ? 0.45f : 0.38f; // snappier manual override
            intensity = moveToward(intensity, targetIntensity, dt * rate);
            if (targetKind == kClear && intensity <= 0.01f) {
                activeKind = kClear;
                intensity = 0.0f;
            }
        }

        // Realistic surface moisture inertia: road wets gradually, then dries MUCH slower after rain!
        float targetWet = 0.0f;
        if (activeKind == kRain) {
            targetWet = clampf(0.32f + intensity * 0.64f, 0.0f, 0.96f);
        } else if (activeKind == kSnow) {
            targetWet = 0.24f * intensity;
        }
        float wetRate = (targetWet > wetness) ? 0.12f : 0.040f; // lingers ~25s after rain ends!
        if (!autoMode && targetWet > wetness) wetRate = 0.32f;
        wetness = moveToward(wetness, targetWet, dt * wetRate);

        // Snow accumulates gradually and melts gently
        float targetSnow = (activeKind == kSnow) ? clampf(0.28f + intensity * 0.62f, 0.0f, 0.90f) : 0.0f;
        float snowRate = (targetSnow > snowCover) ? 0.075f : 0.032f;
        if (!autoMode) snowRate = (targetSnow > snowCover) ? 0.22f : 0.14f;
        snowCover = moveToward(snowCover, targetSnow, dt * snowRate);

        // Decay lightning envelope smoothly
        lightningFlash = std::max(0.0f, lightningFlash - dt * 2.4f);

        // Trigger organic thunder & lightning during heavier rainstorms (unpredictable intervals!)
        bool struck = false;
        if (activeKind == kRain && intensity > 0.56f) {
            thunderTimer -= dt;
            if (thunderTimer <= 0.0f) {
                lightningFlash = range(0.68f, 0.98f);
                thunderTimer = range(7.5f, 18.5f);
                struck = true;
            }
        }
        return struck;
    }

    float gripMultiplier() const {
        return clampf(1.0f - wetness * 0.28f - snowCover * 0.30f, 0.58f, 1.0f);
    }

    float rainAudioLevel() const {
        return (activeKind == kRain) ? intensity : 0.0f;
    }

private:
    uint32_t nextU32() {
        uint32_t x = rngState;
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        rngState = x;
        return x;
    }

    float nextFloat() {
        return static_cast<float>(nextU32() & 0x00FFFFFFu) / static_cast<float>(0x01000000u);
    }

    float range(float lo, float hi) {
        return lo + (hi - lo) * nextFloat();
    }

    static float moveToward(float cur, float dst, float maxDelta) {
        if (cur < dst) return std::min(cur + maxDelta, dst);
        if (cur > dst) return std::max(cur - maxDelta, dst);
        return dst;
    }

    void pickNextAutoState(const float biomeW[4]) {
        const float wMeadow = biomeW[0];
        const float wDesert = biomeW[1];
        const float wAlpine = biomeW[2];
        const float wIndus  = biomeW[3];

        // Biome-weighted probabilities (still unpredictable in every biome!)
        float pRain = clampf(0.46f * wMeadow + 0.26f * wDesert + 0.52f * wAlpine + 0.54f * wIndus, 0.22f, 0.62f);
        float pSnow = clampf(0.08f * wMeadow + 0.00f * wDesert + 0.22f * wAlpine + 0.16f * wIndus, 0.0f, 0.26f);

        float r = nextFloat();
        if (targetKind != kClear) {
            // After rain/snow, high chance to clear up — or occasionally intensify/shift!
            if (r < 0.66f) {
                targetKind = kClear;
                targetIntensity = 0.0f;
                stateTimer = range(18.0f, 42.0f);
            } else if (r < 0.66f + pSnow * 0.6f) {
                targetKind = kSnow;
                targetIntensity = range(0.45f, 0.90f);
                stateTimer = range(15.0f, 30.0f);
            } else {
                // Passing shower intensifies into a thunderstorm or eases to drizzle
                targetKind = kRain;
                targetIntensity = (nextFloat() < 0.48f) ? range(0.86f, 1.0f) : range(0.38f, 0.62f);
                stateTimer = range(14.0f, 28.0f);
                thunderTimer = range(4.5f, 11.0f);
            }
        } else {
            if (r < pRain) {
                targetKind = kRain;
                float roll = nextFloat();
                if (roll < 0.36f)      targetIntensity = range(0.38f, 0.56f); // light drizzle
                else if (roll < 0.72f) targetIntensity = range(0.66f, 0.84f); // steady rain
                else                   targetIntensity = range(0.90f, 1.00f); // heavy thunderstorm!
                stateTimer = range(16.0f, 36.0f);
                thunderTimer = range(5.5f, 12.5f);
            } else if (r < pRain + pSnow) {
                targetKind = kSnow;
                targetIntensity = range(0.48f, 0.92f);
                stateTimer = range(14.0f, 30.0f);
            } else {
                // Stay clear a bit longer (varied calm break)
                targetKind = kClear;
                targetIntensity = 0.0f;
                stateTimer = range(12.0f, 26.0f);
            }
        }
        ++transitionCount;
    }
};

} // namespace orr
