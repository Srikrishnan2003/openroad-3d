#pragma once

#include "engine/core/math.hpp"
#include "game/openroad/world.hpp"

namespace orr {

struct CarInput {
    float throttle = 0.0f; // 0..1
    float brake = 0.0f;    // 0..1
    float steer = 0.0f;    // -1 (right) .. +1 (left)
    bool handbrake = false;
    bool boost = false;
};

struct CarState {
    // Center-of-mass rigid-body state
    Vec3 pos{0.0f, 10.0f, 0.0f};
    Vec3 vel{0.0f, 0.0f, 0.0f};
    float yaw = 0.0f;          // radians; forward = (sin(yaw), 0, cos(yaw))
    float yawVel = 0.0f;       // rad/s rotational momentum (heavy pendulum feel!)
    float steerAngle = 0.0f;   // visual & physical front wheel angle (radians)
    float wheelSpin = 0.0f;    // cumulative spin angle (radians)
    float speed = 0.0f;        // signed forward speed (m/s)

    // Physical pitch/roll body suspension state (GTA IV weight transfer!)
    float pitchTilt = 0.0f;    // >0 = nose dive, <0 = acceleration squat (radians)
    float pitchVel = 0.0f;     // rad/s
    float rollTilt = 0.0f;     // >0 = lean toward -X (right side on left turn) (radians)
    float rollVel = 0.0f;      // rad/s

    // Per-wheel independent suspension state: 0=FL, 1=FR, 2=RL, 3=RR
    float wheelCompression[4]{0.14f, 0.14f, 0.14f, 0.14f}; // meters (0 = full droop, max = bump stop)
    float wheelLoad[4]{3875.0f, 3875.0f, 3875.0f, 3875.0f}; // Newtons vertical force
    float wheelOffsetY[4]{0.36f, 0.36f, 0.36f, 0.36f};      // visual wheel center height relative to car body

    // Dynamic telemetry & feel indicators
    float weightFrontPct = 50.0f; // 0..100% live front axle load share
    float driftFactor = 0.0f;     // 0..1 rear slip intensity
    float lateralG = 0.0f;        // smoothed cornering G-force
    float longG = 0.0f;           // smoothed accel/brake G-force
    float distanceDriven = 0.0f;
    float roadDistance = 0.0f;    // cumulative track progress s
    float boostFuel = 1.0f;       // 0..1 turbo gauge
    bool onRoad = true;
    bool airborne = false;
    bool reverseEngaged = false;
    float stopSettleTimer = 0.0f; // counts time car is truly stopped & body settled while braking
    float brakePressure = 0.0f;   // 0..1 smooth hydraulic brake build-up
    int gear = 1;                 // -1 = R, 0 = N (settling), 1..6 = forward
    Vec3 groundNormal{0.0f, 1.0f, 0.0f};

    // Latest high-G impact telemetry (drives Impact Time crash camera, sparks & debris)
    float lastImpactStrength = 0.0f;
    Vec3 lastImpactPos{};
    Vec3 lastImpactNormal{0.0f, 1.0f, 0.0f};
    uint32_t impactSeq = 0;

    Vec3 forward() const { return {std::sin(yaw), 0.0f, std::cos(yaw)}; }
    Vec3 left() const { return {std::cos(yaw), 0.0f, -std::sin(yaw)}; }
    Vec3 right() const { return {-std::cos(yaw), 0.0f, std::sin(yaw)}; }
    float speedKmh() const { return std::abs(speed) * 3.6f; }
};

void resetCarToRoad(CarState& car, const World& world, float distanceS = 0.0f);
void stepCarPhysics(CarState& car, const CarInput& input, const World& world, float dt, float gripScale = 1.0f);

// Smooth fixed-timestep render interpolation (zero heap allocation, stack copy 196 B!)
inline CarState lerpCarState(const CarState& a, const CarState& b, float t) {
    CarState out = b;
    out.pos = lerp(a.pos, b.pos, t);
    out.vel = lerp(a.vel, b.vel, t);
    out.yaw = wrapAngle(a.yaw + wrapAngle(b.yaw - a.yaw) * t);
    out.steerAngle = lerpf(a.steerAngle, b.steerAngle, t);
    out.wheelSpin = lerpf(a.wheelSpin, b.wheelSpin, t);
    out.speed = lerpf(a.speed, b.speed, t);
    out.pitchTilt = lerpf(a.pitchTilt, b.pitchTilt, t);
    out.rollTilt = lerpf(a.rollTilt, b.rollTilt, t);
    for (int i = 0; i < 4; ++i) {
        out.wheelOffsetY[i] = lerpf(a.wheelOffsetY[i], b.wheelOffsetY[i], t);
    }
    return out;
}

} // namespace orr
