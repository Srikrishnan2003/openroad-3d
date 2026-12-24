#include "game/openroad/physics.hpp"

#include <cmath>

namespace orr {

namespace {

// Exposed handling tuning struct: dial in heavy GTA IV weight transfer quickly!
struct PhysicsTuning {
    float mass         = 1580.0f;  // kg (heavy grand tourer coupe)
    float comHeight    = 0.68f;    // m effective CoM height (drives dive, squat & outward roll)
    float springK      = 27500.0f; // N/m soft long-travel springs (~1.32 Hz ride frequency)
    float damperC      = 3550.0f;  // N*s/m (damping ratio ~0.48: visible settle + gentle rebound!)
    float antiRollK    = 5200.0f;  // N/m restoring sway bar
    float peakGrip     = 1.48f;    // dry asphalt peak friction coefficient
    float brakeBias    = 0.58f;    // 58% front / 42% rear brake balance
    float wetGripMult  = 0.72f;    // ~28% lower lateral grip when raining
    float engineForce  = 6800.0f;  // N peak 1st-gear force (realistic ~9s 0-100 km/h Polo GT!)
    float boostMult    = 1.65f;    // spirited turbo boost without instant teleporting
};

constexpr PhysicsTuning kTune{};
constexpr float kMass         = kTune.mass;
constexpr float kGravity      = 9.81f;     // m/s^2
constexpr float kWeight       = kMass * kGravity; // ~15,500 N
constexpr float kCgHeight     = kTune.comHeight;
constexpr float kInertiaYaw   = 3150.0f;   // kg*m^2 (heavy pendulum inertia)
constexpr float kInertiaPitch = 2850.0f;   // kg*m^2
constexpr float kInertiaRoll  = 880.0f;    // kg*m^2

constexpr float kWheelRadius  = 0.36f;     // m
constexpr float kRestDrop     = 0.58f;     // m long-travel drop from body origin to ground
constexpr float kMaxComp      = 0.36f;     // m max bump-stop travel
constexpr float kSpringK      = kTune.springK;
constexpr float kDamperC      = kTune.damperC;
constexpr float kAntiRollK    = kTune.antiRollK;

// Wheel mounting offsets in local car frame: 0=FL, 1=FR, 2=RL, 3=RR
// Note: in right-handed OpenGL coords (+Z forward, +Y up), +X is LEFT and -X is RIGHT.
constexpr float kWheelX[4] = { 0.90f, -0.90f,  0.92f, -0.92f};
constexpr float kWheelZ[4] = { 1.38f,  1.38f, -1.36f, -1.36f};

float sampleGroundAt(const World& world, float x, float z, bool& outOnRoad) {
    float terrY = world.terrainHeight(x, z);
    RoadQuery rq = world.queryRoad(x, z);
    if (rq.valid) {
        // Crowned asphalt surface matching the 3D extruded road ribbon mesh
        float absOff = std::abs(rq.signedOffset);
        float crown = 0.04f + (1.0f - clampf(absOff / std::max(rq.halfWidth, 1.0f), 0.0f, 1.0f)) * 0.06f;
        float curbBump = (absOff > rq.halfWidth && absOff <= rq.halfWidth + 1.05f) ? 0.08f : 0.0f;
        float roadSurf = rq.roadY + crown + curbBump;
        if (rq.dist <= rq.halfWidth + 1.10f) {
            outOnRoad = true;
            return roadSurf;
        }
        // Smooth embankment blend across the shoulder/ditch (zero discontinuous step cliff!)
        if (rq.dist < rq.halfWidth + 6.5f) {
            outOnRoad = false;
            float t = smoothstep(rq.halfWidth + 1.10f, rq.halfWidth + 6.5f, rq.dist);
            return lerpf(roadSurf, terrY, t);
        }
    }
    outOnRoad = false;
    return terrY;
}

// Simplified Pacejka-like lateral grip multiplier vs slip angle (rad)
// Gives crisp bite at low slip, smooth peak, then heavy controllable slide!
float tireLateralCurve(float slipAngle, float peakSlip, float slideRatio) {
    float absSlip = std::abs(slipAngle);
    if (absSlip < 1e-4f) return 0.0f;
    float sgn = (slipAngle >= 0.0f) ? 1.0f : -1.0f;
    if (absSlip <= peakSlip) {
        float x = absSlip / peakSlip;
        return sgn * std::sin(x * (kPi * 0.5f));
    }
    float over = clampf((absSlip - peakSlip) / 0.55f, 0.0f, 1.0f);
    return sgn * lerpf(1.0f, slideRatio, smoothstep(0.0f, 1.0f, over));
}

// Load sensitivity: overloaded tires lose a bit of peak mu (rewards smooth driving!)
float loadSensitiveGrip(float loadN, float muBase) {
    if (loadN <= 0.0f) return 0.0f;
    float norm = loadN / (kWeight * 0.25f);
    float sens = clampf(1.08f - 0.13f * norm, 0.72f, 1.12f);
    return muBase * loadN * sens;
}

} // namespace

void resetCarToRoad(CarState& car, const World& world, float distanceS) {
    RoadSample rs = world.sampleAtDistance(distanceS);
    car = CarState{};
    car.yaw = std::atan2(rs.tangent.x, rs.tangent.z);
    float staticComp = clampf((kWeight * 0.25f) / kSpringK, 0.0f, kMaxComp);
    float gY = rs.pos.y + 0.10f; // road center crown
    car.pos = {rs.pos.x, gY + (kRestDrop - staticComp), rs.pos.z};
    car.groundNormal = world.terrainNormal(rs.pos.x, rs.pos.z);
    car.onRoad = true;
    car.roadDistance = rs.s;
    for (int i = 0; i < 4; ++i) {
        car.wheelCompression[i] = staticComp;
        car.wheelLoad[i] = kWeight * 0.25f;
        car.wheelOffsetY[i] = kWheelRadius - (kRestDrop - staticComp);
    }
    car.weightFrontPct = 50.0f;
}

void stepCarPhysics(CarState& car, const CarInput& input, const World& world, float dt, float gripScale) {
    if (dt <= 0.0f || dt > 0.05f) return;

    const float sinYaw = std::sin(car.yaw);
    const float cosYaw = std::cos(car.yaw);
    const Vec3 fwd{sinYaw, 0.0f, cosYaw};
    const Vec3 lft{cosYaw, 0.0f, -sinYaw}; // +X in car local space

    const float vFwd = dot(car.vel, fwd);
    const float vLeft = dot(car.vel, lft);
    const float absFwd = std::abs(vFwd);

    // ------------------------------------------------------------------
    // 1. 4-Corner Independent Spring-Damper Suspension (GTA IV weight!)
    // ------------------------------------------------------------------
    float totalVertForce = 0.0f;
    float torquePitch = 0.0f;
    float torqueRoll = 0.0f;
    int wheelsOnRoad = 0;
    int wheelsGrounded = 0;

    float newComp[4]{};
    float newLoad[4]{};

    const float sinP = std::sin(car.pitchTilt);
    const float sinR = std::sin(car.rollTilt);

    // Sample average ground height under chassis for safe slope following
    float avgGroundY = 0.0f;

    for (int i = 0; i < 4; ++i) {
        float lx = kWheelX[i];
        float lz = kWheelZ[i];
        float wx = car.pos.x + lx * cosYaw + lz * sinYaw;
        float wz = car.pos.z - lx * sinYaw + lz * cosYaw;

        bool onRd = false;
        float gY = sampleGroundAt(world, wx, wz, onRd);
        avgGroundY += gY * 0.25f;
        if (onRd) ++wheelsOnRoad;

        // Vertical corner height matching Mat4::rotateX(pitch) * Mat4::rotateZ(roll)
        float cornerY = car.pos.y - lz * sinP + lx * sinR;
        float rawComp = kRestDrop - (cornerY - gY);

        if (rawComp > 0.0f) {
            ++wheelsGrounded;
            float comp = std::min(rawComp, kMaxComp);
            float compVel = clampf((comp - car.wheelCompression[i]) / dt, -2.5f, 2.5f);

            // Soft capped bump-stop (prevents single-wheel curb/wall launches!)
            float bumpStop = 0.0f;
            if (rawComp > kMaxComp) {
                float excess = std::min(rawComp - kMaxComp, 0.14f);
                bumpStop = excess * (kSpringK * 0.9f);
            }

            float fSpring = kSpringK * comp + bumpStop;
            float fDamp = kDamperC * compVel;
            // Hard safety cap: one corner can never deliver > 0.72x total car weight!
            float fZ = clampf(fSpring + fDamp, 0.0f, kWeight * 0.72f);

            newComp[i] = comp;
            newLoad[i] = fZ;
            totalVertForce += fZ;

            // Spring torque about pitch/roll axes (sign matches nose-dive & outward roll)
            torquePitch -= lz * fZ;
            torqueRoll  += lx * fZ;
        } else {
            newComp[i] = 0.0f;
            newLoad[i] = 0.0f;
        }
    }

    // Restoring anti-roll (sway) bars: transfer load across left/right pairs and RESIST body roll!
    float frontDiff = newComp[0] - newComp[1]; // >0 means LEFT compressed more than RIGHT
    float rearDiff  = newComp[2] - newComp[3];
    float arbF = frontDiff * kAntiRollK;
    float arbR = rearDiff  * kAntiRollK;
    newLoad[0] = clampf(newLoad[0] + arbF * 0.5f, 0.0f, kWeight * 0.80f);
    newLoad[1] = clampf(newLoad[1] - arbF * 0.5f, 0.0f, kWeight * 0.80f);
    newLoad[2] = clampf(newLoad[2] + arbR * 0.5f, 0.0f, kWeight * 0.80f);
    newLoad[3] = clampf(newLoad[3] - arbR * 0.5f, 0.0f, kWeight * 0.80f);
    // FIXED sign: += creates restoring torque pushing the compressed (+X left) side back UP!
    torqueRoll += (arbF * (kWheelX[0] - kWheelX[1]) + arbR * (kWheelX[2] - kWheelX[3])) * 0.35f;

    // Gentle chassis self-righting stiffness so body always settles cleanly around 0 deg
    torquePitch -= car.pitchTilt * 6800.0f;
    torqueRoll  -= car.rollTilt  * 4200.0f;

    car.onRoad = (wheelsOnRoad >= 2);
    car.airborne = (wheelsGrounded == 0);

    RoadQuery rq = world.queryRoad(car.pos.x, car.pos.z);
    if (rq.valid) car.roadDistance = rq.s;

    // ------------------------------------------------------------------
    // 2. Dynamic Tire Forces + Weight Transfer (Load-Sensitive Grip!)
    // ------------------------------------------------------------------
    float frontLoad = newLoad[0] + newLoad[1];
    float rearLoad  = newLoad[2] + newLoad[3];
    float totalLoad = frontLoad + rearLoad;
    if (totalLoad > 50.0f) {
        float targetPct = clampf((frontLoad / totalLoad) * 100.0f, 15.0f, 85.0f);
        car.weightFrontPct = lerpf(car.weightFrontPct, targetPct, clampf(dt * 14.0f, 0.0f, 1.0f));
    }

    // Smooth speed-sensitive steering (faster low-speed turn-in, heavy stable highway feel!)
    float speedFactor = clampf(absFwd / 55.0f, 0.0f, 1.0f);
    float maxSteer = lerpf(0.46f, 0.115f, speedFactor);
    float steerSpeed = input.handbrake ? 5.8f : lerpf(5.4f, 3.4f, speedFactor);
    // Subtle counter-steer assist when lateral slip is high so powerslides stay juicy & controllable
    float slipAssist = 0.0f;
    if (absFwd > 8.0f && std::abs(vLeft) > 2.2f) {
        float slipAng = std::atan2(vLeft, absFwd);
        slipAssist = clampf(slipAng * 0.36f, -0.18f, 0.18f) * (input.handbrake ? 0.45f : 1.0f);
    }
    float targetSteer = clampf(input.steer * maxSteer + slipAssist, -maxSteer * 1.15f, maxSteer * 1.15f);
    car.steerAngle = lerpf(car.steerAngle, targetSteer, clampf(dt * steerSpeed, 0.0f, 1.0f));

    // Progressive hydraulic brake pressure ramp (avoids snapping nose down instantly)
    float targetBrake = (input.brake > 0.01f) ? input.brake : 0.0f;
    float brakeRamp = (targetBrake > car.brakePressure) ? 3.2f : 6.8f;
    car.brakePressure = lerpf(car.brakePressure, targetBrake, clampf(dt * brakeRamp, 0.0f, 1.0f));

    // Boost fuel
    bool boosting = input.boost && input.throttle > 0.1f && car.boostFuel > 0.02f;
    if (boosting) car.boostFuel = std::max(0.0f, car.boostFuel - dt * 0.28f);
    else          car.boostFuel = std::min(1.0f, car.boostFuel + dt * 0.10f);

    float muSurface = (car.onRoad ? kTune.peakGrip : 0.85f) * clampf(gripScale, 0.45f, 1.2f);
    float fFwdTotal = 0.0f;
    float fLeftTotal = 0.0f;
    float yawTorque = 0.0f;
    float rearSlipMag = 0.0f;

    if (!car.airborne) {
        // Longitudinal drive / braking forces distributed by axle load
        constexpr float kMaxFwdSpeed = 69.0f;   // ~248 km/h
        constexpr float kBoostSpeed  = 88.0f;   // ~317 km/h
        constexpr float kMaxRevSpeed = -18.0f;
        float topSpd = boosting ? kBoostSpeed : kMaxFwdSpeed;
        if (!car.onRoad) topSpd *= 0.74f;

        float driveReq = 0.0f;
        float horizSpeed = std::sqrt(vFwd * vFwd + vLeft * vLeft);
        bool bodySettled = (std::abs(car.pitchTilt) < 0.045f && std::abs(car.pitchVel) < 0.28f &&
                            std::abs(car.rollTilt)  < 0.055f && std::abs(car.rollVel)  < 0.35f &&
                            std::abs(car.yawVel)    < 0.22f);
        bool trulyStopped = (horizSpeed < 0.45f) && bodySettled;
        bool holdStaticBrakes = false;

        // Clear reverse state once moving forward or pressing throttle past stop
        if (vFwd > 0.35f || (input.throttle > 0.05f && horizSpeed < 0.6f)) {
            car.reverseEngaged = false;
            car.stopSettleTimer = 0.0f;
        }

        if (input.throttle > 0.0f) {
            if (vFwd < -0.35f) {
                // Braking cleanly from reverse before shifting back into 1st gear
                driveReq += input.throttle * 18500.0f;
                car.stopSettleTimer = 0.0f;
            } else {
                car.reverseEngaged = false;
                // Realistic 6-speed torque delivery (punchy 1st/2nd, composed 3rd-6th climb!)
                static constexpr float kGearTorque[7] = {0.0f, 1.00f, 0.78f, 0.60f, 0.46f, 0.36f, 0.28f};
                int gIdx = (car.gear >= 1 && car.gear <= 6) ? car.gear : 1;
                float gearMult = kGearTorque[gIdx];
                float boostFactor = boosting ? kTune.boostMult : 1.0f;
                float topFade = 1.0f - smoothstep(topSpd * 0.78f, topSpd, vFwd);
                driveReq += input.throttle * kTune.engineForce * gearMult * boostFactor * topFade;
            }
        }

        if (input.brake > 0.0f) {
            if (car.reverseEngaged) {
                // Reverse already engaged after a settled stop -> accelerate smoothly backward
                if (vFwd > kMaxRevSpeed) {
                    driveReq -= input.brake * 15500.0f;
                }
            } else if (vFwd > 0.45f) {
                // Realistic GTA IV speed-based braking: heavy momentum & slight brake fade
                // at high speed so slowing down from 180-240 km/h takes noticeably longer!
                float fade = lerpf(1.0f, 0.56f, clampf(absFwd / 70.0f, 0.0f, 1.0f));
                driveReq -= car.brakePressure * 16800.0f * fade;
                car.stopSettleTimer = 0.0f;
            } else {
                // Near zero / still sliding / heavy body still rocking on springs -> HOLD BRAKES!
                holdStaticBrakes = true;
                if (trulyStopped) {
                    car.stopSettleTimer += dt;
                    if (car.stopSettleTimer >= 0.42f) {
                        car.reverseEngaged = true;
                    }
                } else {
                    // Wait until weight rock & residual slide calm down
                    car.stopSettleTimer = std::max(0.0f, car.stopSettleTimer - dt * 0.5f);
                }
            }
        } else {
            car.stopSettleTimer = 0.0f;
        }

        // Front / Rear longitudinal traction limits
        float frontLongCap = loadSensitiveGrip(frontLoad, muSurface * 1.28f);
        float rearLongCap  = loadSensitiveGrip(rearLoad,  muSurface * (input.handbrake ? 0.36f : 1.28f));

        float fDriveF = 0.0f, fDriveR = 0.0f;
        if (driveReq >= 0.0f) {
            // Sporty RWD-biased AWD (38% front / 62% rear)
            fDriveF = clampf(driveReq * 0.38f, -frontLongCap, frontLongCap);
            fDriveR = clampf(driveReq * 0.62f, -rearLongCap,  rearLongCap);
        } else {
            // Balanced GTA IV brake bias from kTune: clear nose-dive without starving rear grip!
            fDriveF = clampf(driveReq * kTune.brakeBias, -frontLongCap, frontLongCap);
            fDriveR = clampf(driveReq * (1.0f - kTune.brakeBias), -rearLongCap,  rearLongCap);
        }

        // Static brake clamping holds car firmly at 0 km/h while body settles after braking
        if (holdStaticBrakes && input.throttle <= 0.05f) {
            if (horizSpeed > 0.02f) {
                float stopSign = (vFwd >= 0.0f) ? -1.0f : 1.0f;
                float clampForce = std::min(frontLongCap + rearLongCap, (absFwd / dt) * kMass * 0.85f);
                fDriveF += stopSign * clampForce * kTune.brakeBias;
                fDriveR += stopSign * clampForce * (1.0f - kTune.brakeBias);
            }
            // Also strongly damp residual roll-back / slide creep while brakes are clamped
            car.vel.x *= std::exp(-14.0f * dt);
            car.vel.z *= std::exp(-14.0f * dt);
            car.yawVel *= std::exp(-10.0f * dt);
        }

        if (input.handbrake && absFwd > 0.4f) {
            float hbSign = (vFwd >= 0.0f) ? -1.0f : 1.0f;
            fDriveR += hbSign * std::min(rearLongCap, 9500.0f);
        }

        fFwdTotal += fDriveF + fDriveR;

        // Lateral slip angles at Front and Rear axles (true bicycle + yaw-inertia model!)
        float vFwdSafe = std::max(absFwd, 2.5f);
        float fwdSign = (vFwd >= -0.3f) ? 1.0f : -1.0f;

        float vLeftF = vLeft + car.yawVel * kWheelZ[0];
        float vLeftR = vLeft + car.yawVel * kWheelZ[2];

        float slipF = std::atan2(vLeftF, vFwdSafe) - car.steerAngle * fwdSign;
        float slipR = std::atan2(vLeftR, vFwdSafe);
        rearSlipMag = std::abs(slipR);

        // Gentle ABS-like grip circle: normal braking stays stable & planted; handbrake breaks rear loose!
        float frontUsed = clampf(std::abs(fDriveF) / std::max(frontLongCap, 1.0f), 0.0f, 0.85f);
        float rearUsed  = clampf(std::abs(fDriveR) / std::max(rearLongCap,  1.0f), 0.0f, 0.85f);
        float brakeCircleScale = input.handbrake ? 0.78f : 0.34f;
        float fCircle = std::sqrt(std::max(0.45f, 1.0f - frontUsed * frontUsed * 0.42f));
        float rCircle = std::sqrt(std::max(0.40f, 1.0f - rearUsed  * rearUsed  * brakeCircleScale));

        float fLatMaxF = loadSensitiveGrip(frontLoad, muSurface * 1.12f) * fCircle;
        float fLatMaxR = loadSensitiveGrip(rearLoad,  muSurface * (input.handbrake ? 0.42f : 1.24f)) * rCircle;

        // Smooth tire lateral response curve (higher rear bite keeps high-speed braking composed!)
        float fLatF = -tireLateralCurve(slipF, 0.18f, 0.82f) * fLatMaxF;
        float fLatR = -tireLateralCurve(slipR, 0.22f, input.handbrake ? 0.62f : 0.86f) * fLatMaxR;

        // Damp lateral jitter cleanly at near-zero speed
        float lowSpdBlend = smoothstep(0.25f, 3.0f, absFwd);
        fLatF *= lowSpdBlend;
        fLatR *= lowSpdBlend;

        fLeftTotal += fLatF + fLatR;
        yawTorque += fLatF * kWheelZ[0] + fLatR * kWheelZ[2];

        // Strong high-speed yaw damping (prevents fishtailing/spinouts while keeping heavy weight!)
        float yawDamp = input.handbrake
            ? lerpf(4200.0f, 3400.0f, speedFactor)
            : lerpf(5800.0f, 8200.0f, speedFactor);
        yawTorque -= car.yawVel * yawDamp;
        if (absFwd < 1.2f && input.throttle < 0.05f && input.brake < 0.05f) {
            car.vel.x *= std::exp(-6.0f * dt);
            car.vel.z *= std::exp(-6.0f * dt);
            car.yawVel *= std::exp(-8.0f * dt);
        }
    } else {
        // Gentle mid-air rotational damping
        car.yawVel *= std::exp(-0.5f * dt);
    }

    // Aerodynamic drag + rolling resistance
    float cDrag = car.onRoad ? 0.44f : 1.05f;
    float cRoll = car.onRoad ? 190.0f : 520.0f;
    if (absFwd > 0.05f && !car.airborne) {
        float sgn = (vFwd >= 0.0f) ? 1.0f : -1.0f;
        fFwdTotal -= sgn * (cRoll + cDrag * vFwd * vFwd);
    }

    // Horizontal accelerations (also drive dynamic GTA IV weight transfer!)
    float aFwd = fFwdTotal / kMass;
    float aLeft = fLeftTotal / kMass;
    car.longG = lerpf(car.longG, aFwd / kGravity, clampf(dt * 12.0f, 0.0f, 1.0f));
    car.lateralG = lerpf(car.lateralG, aLeft / kGravity, clampf(dt * 12.0f, 0.0f, 1.0f));

    // Apply weight-transfer inertia torques onto the suspended body!
    // Punchy rear squat under hard acceleration while keeping brake dive composed.
    float pitchMult = (fFwdTotal > 0.0f) ? 1.55f : 0.85f;
    torquePitch -= fFwdTotal * kCgHeight * pitchMult;
    torqueRoll  += fLeftTotal * kCgHeight * 0.92f;

    // Smooth hydraulic damping on body pitch & roll
    torquePitch -= car.pitchVel * 4600.0f;
    torqueRoll  -= car.rollVel  * 3100.0f;

    // Integrate linear velocity & position
    Vec3 accelWorld = fwd * aFwd + lft * aLeft;
    car.vel.x += accelWorld.x * dt;
    car.vel.z += accelWorld.z * dt;
    // Slight high-speed aerodynamic downforce keeps the car glued on crests & sweeps!
    float downforce = car.onRoad ? (0.48f * absFwd * absFwd) : 0.0f;
    car.vel.y += ((totalVertForce - kWeight - downforce) / kMass) * dt;
    // Never allow a single ground bump/slope to launch the car skyward
    if (!car.airborne && car.vel.y > 4.5f) car.vel.y = lerpf(car.vel.y, 4.5f, clampf(dt * 12.0f, 0.0f, 1.0f));
    car.vel.y = clampf(car.vel.y, -26.0f, 6.5f);

    // Integrate yaw, pitch, and roll angular velocity
    car.yawVel   += (yawTorque   / kInertiaYaw)   * dt;
    car.pitchVel += (torquePitch / kInertiaPitch) * dt;
    car.rollVel  += (torqueRoll  / kInertiaRoll)  * dt;

    // Keep yaw reasonable on spinouts & clamp pitch/roll inside safe planted range
    car.yawVel = clampf(car.yawVel, -3.2f, 3.2f);
    car.pitchVel = clampf(car.pitchVel, -2.2f, 2.2f);
    car.rollVel  = clampf(car.rollVel,  -2.4f, 2.4f);
    car.yaw = wrapAngle(car.yaw + car.yawVel * dt);

    car.pitchTilt = clampf(car.pitchTilt + car.pitchVel * dt, -0.14f, 0.15f);
    car.rollTilt  = clampf(car.rollTilt  + car.rollVel  * dt, -0.15f, 0.15f);
    if (std::abs(car.pitchTilt) >= 0.139f) car.pitchVel *= 0.25f;
    if (std::abs(car.rollTilt)  >= 0.149f) car.rollVel  *= 0.25f;

    // Advance world position & clamp to 32.7 km world boundary
    car.pos.x += car.vel.x * dt;
    car.pos.y += car.vel.y * dt;
    car.pos.z += car.vel.z * dt;

    constexpr float kLimit = kWorldHalfSize - 128.0f;
    car.pos.x = clampf(car.pos.x, -kLimit, kLimit);
    car.pos.z = clampf(car.pos.z, -kLimit, kLimit);

    // Soft guardrail bounce if steering far off sharp curve (keeps player on/near the highway!)
    if (rq.valid && std::abs(rq.signedOffset) > rq.halfWidth + 1.85f && std::abs(rq.signedOffset) < rq.halfWidth + 3.2f) {
        // Gentle lateral deflection back off barrier only if hitting aggressively while on road side
        float sign = (rq.signedOffset >= 0.0f) ? 1.0f : -1.0f;
        float outVel = dot(car.vel, rq.right) * sign;
        if (outVel > 1.0f && std::abs(rq.signedOffset) < rq.halfWidth + 2.4f) {
            // Check curve sharpness: only keep solid guardrails on curves (matches visual guardrails!)
            RoadSample sPrev = world.sampleAtDistance(rq.s - 18.0f);
            RoadSample sNext = world.sampleAtDistance(rq.s + 18.0f);
            float curve = std::abs(wrapAngle(std::atan2(sNext.tangent.x, sNext.tangent.z) -
                                             std::atan2(sPrev.tangent.x, sPrev.tangent.z)));
            if (curve > 0.16f) {
                car.pos = car.pos - rq.right * (sign * (std::abs(rq.signedOffset) - (rq.halfWidth + 1.85f)));
                car.vel = car.vel - rq.right * (sign * outVel * 1.15f);
                car.vel.x *= 0.94f;
                car.vel.z *= 0.94f;
                car.rollVel -= sign * 0.45f;
                if (outVel > 5.0f) {
                    car.lastImpactStrength = clampf(outVel / 18.0f, 0.25f, 1.0f);
                    car.lastImpactNormal = rq.right * (-sign);
                    car.lastImpactPos = car.pos + rq.right * (sign * 0.9f) - Vec3{0.0f, 0.1f, 0.0f};
                    ++car.impactSeq;
                }
            }
        }
    }

    // Hard chassis-belly floor safety so extreme drops never clip through terrain
    bool centerOnRd = false;
    float centerGround = sampleGroundAt(world, car.pos.x, car.pos.z, centerOnRd);
    float minBodyY = centerGround + 0.28f;
    if (car.pos.y < minBodyY) {
        car.pos.y = minBodyY;
        if (car.vel.y < 0.0f) car.vel.y = 0.0f;
    }
    // Prevent unrealistically drifting far above the ground while climbing/descending slopes
    float maxGroundY = std::max(centerGround, avgGroundY);
    if (!car.airborne && car.pos.y > maxGroundY + 0.62f) {
        car.pos.y = lerpf(car.pos.y, maxGroundY + 0.56f, clampf(dt * 10.0f, 0.0f, 1.0f));
        if (car.vel.y > 0.0f) car.vel.y *= 0.5f;
    }

    // Store updated wheel suspension & visual offsets relative to chassis body
    for (int i = 0; i < 4; ++i) {
        car.wheelCompression[i] = newComp[i];
        car.wheelLoad[i] = newLoad[i];
        // When compressed, wheel moves UP closer to the fender; when airborne, droops down!
        car.wheelOffsetY[i] = kWheelRadius - (kRestDrop - newComp[i]);
    }

    // Update derived display/camera fields
    Vec3 newFwd = car.forward();
    Vec3 newLft = car.left();
    car.speed = dot(car.vel, newFwd);
    float latSpeed = std::abs(dot(car.vel, newLft));
    car.driftFactor = clampf(std::max(latSpeed / 12.0f, (rearSlipMag - 0.16f) * 1.8f), 0.0f, 1.0f);

    float moveStep = std::sqrt(car.vel.x * car.vel.x + car.vel.z * car.vel.z) * dt;
    car.distanceDriven += moveStep;
    car.wheelSpin += car.speed * dt / kWheelRadius;
    car.groundNormal = world.terrainNormal(car.pos.x, car.pos.z, 1.5f);

    // Simple 6-speed gearbox display synchronized with actual reverse engagement state
    if (car.reverseEngaged || car.speed < -0.5f) {
        car.gear = -1;
    } else if (std::abs(car.speed) < 0.25f && input.brake > 0.1f && !car.reverseEngaged) {
        car.gear = 0; // held stopped / settling before reverse
    } else {
        float kmh = std::max(0.0f, car.speed) * 3.6f;
        if (kmh < 42.0f) car.gear = 1;
        else if (kmh < 82.0f) car.gear = 2;
        else if (kmh < 126.0f) car.gear = 3;
        else if (kmh < 172.0f) car.gear = 4;
        else if (kmh < 218.0f) car.gear = 5;
        else car.gear = 6;
    }
}

} // namespace orr
