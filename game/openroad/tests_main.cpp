#include "engine/assets/astc_loader.hpp"
#include "engine/assets/mesh_gen.hpp"
#include "engine/assets/opus_slot.hpp"
#include "engine/assets/qmesh_loader.hpp"
#include "engine/audio/audio_synth.hpp"
#include "engine/core/binary_pack.hpp"
#include "engine/core/chunk_pool.hpp"
#include "engine/core/fixed_loop.hpp"
#include "engine/core/weather_director.hpp"
#include "engine/input/gyro_steering.hpp"
#include "engine/input/touch_layout.hpp"
#include "game/openroad/physics.hpp"
#include "game/openroad/traffic.hpp"
#include "game/openroad/world.hpp"

#include <cmath>
#include <cstdio>
#include <cstdlib>

#define CHECK(cond)                                                                \
    do {                                                                           \
        if (!(cond)) {                                                             \
            std::fprintf(stderr, "CHECK FAILED at %s:%d: %s\n", __FILE__, __LINE__, #cond); \
            std::exit(1);                                                          \
        }                                                                          \
    } while (0)

int main() {
    using namespace orr;

    // 1. Determinism & biome weights sum to 1
    World w;
    w.initDefault(0x2026C0DEu);
    CHECK(w.controlPoints().size() == 48);
    CHECK(w.roadTotalLength() > 8000.0f);

    float h1 = w.terrainHeight(123.4f, -567.8f);
    float h2 = w.terrainHeight(123.4f, -567.8f);
    CHECK(std::abs(h1 - h2) < 1e-6f);

    float bw[4];
    w.biomeWeights(450.0f, -200.0f, bw);
    float bwSum = bw[0] + bw[1] + bw[2] + bw[3];
    CHECK(std::abs(bwSum - 1.0f) < 1e-4f);

    // 2. Road terrain carving keeps ground smoothly below/flush with the highway
    RoadSample rs = w.sampleAtDistance(1500.0f);
    float gh = w.terrainHeight(rs.pos.x, rs.pos.z);
    CHECK(std::abs(gh - (rs.pos.y - 0.42f)) < 0.25f);

    // 3. Binary .orr round-trip & CRC32 corruption detection
    auto blob = packWorldBinary(w.seed(), w.controlPoints());
    CHECK(blob.size() < 512); // entire 14+ km highway + seed < 512 bytes!

    uint32_t outSeed = 0;
    std::vector<RoadControlPoint> outCps;
    std::string err;
    bool ok = unpackWorldBinary(blob, outSeed, outCps, &err);
    CHECK(ok);
    CHECK(outSeed == w.seed());
    CHECK(outCps.size() == w.controlPoints().size());
    for (size_t i = 0; i < outCps.size(); ++i) {
        CHECK(length(outCps[i].pos - w.controlPoints()[i].pos) < 0.35f);
        CHECK(std::abs(outCps[i].halfWidth - w.controlPoints()[i].halfWidth) < 0.15f);
    }

    auto badBlob = blob;
    badBlob.back() ^= 0xFFu;
    CHECK(!unpackWorldBinary(badBlob, outSeed, outCps, &err));

    PackStats ps = computePackStats(w.controlPoints(), blob.size());
    CHECK(ps.binaryBytes < ps.rawFloatBytes);
    CHECK(ps.binaryBytes < ps.equivalentJsonBytes);

    // 4. Fixed-size LRU ChunkPool never exceeds capacity across 10+ km of travel
    ChunkPool<int, 3> pool;
    int builds = 0;
    uint64_t frame = 0;
    for (float x = -5000.0f; x <= 5000.0f; x += 400.0f) {
        pool.update(x, x * 0.25f, kChunkSize, ++frame, [&](int, int32_t, int32_t, int& v) {
            v = ++builds;
        });
        CHECK(pool.occupiedCount() <= pool.kCapacity);
    }
    CHECK(pool.occupiedCount() == pool.kCapacity);

    // 5. GTA IV Weight Physics: realistic acceleration, speed-based progressive braking, stability & body roll
    CarState car;
    resetCarToRoad(car, w, w.roadTotalLength() * 0.62f);
    CarInput gas;
    gas.throttle = 1.0f;
    float minPitchGas = 0.0f;
    int stepsTo100 = -1;
    for (int i = 0; i < 1500; ++i) {
        RoadSample ahead = w.sampleAtDistance(car.roadDistance + 24.0f);
        float wantYaw = std::atan2(ahead.pos.x - car.pos.x, ahead.pos.z - car.pos.z);
        gas.steer = clampf(wrapAngle(wantYaw - car.yaw) * 2.2f, -0.8f, 0.8f);
        stepCarPhysics(car, gas, w, 1.0f / 120.0f);
        if (car.pitchTilt < minPitchGas) minPitchGas = car.pitchTilt;
        if (stepsTo100 < 0 && car.speedKmh() >= 100.0f) stepsTo100 = i + 1;
    }
    gas.steer = 0.0f;
    float launchKmh = car.speedKmh();
    std::printf("  [probe] 0-100 km/h=%.2fs | 12.5s speed=%.1f km/h dist=%.1fm gear=%d minPitch=%.2f deg\n",
                stepsTo100 > 0 ? stepsTo100 / 120.0f : -1.0f,
                launchKmh, car.distanceDriven, car.gear, minPitchGas * (180.0f / kPi));
    CHECK(stepsTo100 > 0 && stepsTo100 / 120.0f >= 5.5f && stepsTo100 / 120.0f <= 14.0f); // realistic, NOT 2s hypercar!
    CHECK(car.distanceDriven > 200.0f);
    CHECK(car.gear >= 3);
    CHECK(minPitchGas < -0.008f); // nose visibly squats/lifts under acceleration

    // Hard braking from speed: takes noticeably longer, throws weight forward, NO instant reverse!
    CarInput brk;
    brk.brake = 1.0f;
    float maxPitchBrake = -1.0f;
    float maxFrontWt = 0.0f;
    bool sawZeroNotReverse = false;
    int brakeStepsToZero = 0;
    int settleStepsAtZero = 0;
    bool reverseTriggered = false;
    for (int i = 0; i < 1200; ++i) {
        stepCarPhysics(car, brk, w, 1.0f / 120.0f);
        if (car.pitchTilt > maxPitchBrake) maxPitchBrake = car.pitchTilt;
        if (car.weightFrontPct > maxFrontWt) maxFrontWt = car.weightFrontPct;
        if (car.speed <= 0.45f && !sawZeroNotReverse) {
            sawZeroNotReverse = true;
            brakeStepsToZero = i + 1;
            CHECK(!car.reverseEngaged);
        }
        if (sawZeroNotReverse && !car.reverseEngaged) {
            ++settleStepsAtZero;
            CHECK(car.speed > -0.25f);
        }
        if (car.reverseEngaged && !reverseTriggered) {
            reverseTriggered = true;
        }
    }
    float brakeSec120 = brakeStepsToZero / 120.0f;
    std::printf("  [probe] Stop->settle: %.1f->0 in %.2fs (s=%.3f onRd=%d), waited=%.2fs, rev=%.1f km/h (gear %d), maxDive=+%.2f deg, maxFrontWt=%.1f%%\n",
                launchKmh, brakeSec120, car.roadDistance / w.roadTotalLength(), car.onRoad ? 1 : 0,
                settleStepsAtZero / 120.0f, car.speedKmh(), car.gear,
                maxPitchBrake * (180.0f / kPi), maxFrontWt);
    CHECK(sawZeroNotReverse);
    CHECK(brakeSec120 >= 2.2f);     // realistic progressive GTA IV stopping time (NOT instant!)
    CHECK(settleStepsAtZero >= 50); // waited at least ~0.42s for body settle + hold pause
    CHECK(reverseTriggered);
    CHECK(car.speed < -2.0f);
    CHECK(car.gear == -1);
    CHECK(maxPitchBrake > 0.015f);  // expressive nose-dive without violent slamming
    CHECK(maxFrontWt > 53.0f && maxFrontWt <= 86.0f);

    // Pressing throttle while reversing brakes to a stop cleanly before clearing reverse
    for (int i = 0; i < 420; ++i) {
        stepCarPhysics(car, gas, w, 1.0f / 120.0f);
    }
    CHECK(!car.reverseEngaged);
    CHECK(car.speed > 1.0f);

    // High-speed braking stability & scaling: boost smoothly to ~155+ km/h on the highway, then brake!
    resetCarToRoad(car, w, w.roadTotalLength() * 0.62f);
    CarInput boostGas;
    boostGas.throttle = 1.0f;
    boostGas.boost = true;
    for (int i = 0; i < 1600 && car.speedKmh() < 155.0f; ++i) {
        RoadSample ahead = w.sampleAtDistance(car.roadDistance + 24.0f);
        float wantYaw = std::atan2(ahead.pos.x - car.pos.x, ahead.pos.z - car.pos.z);
        boostGas.steer = clampf(wrapAngle(wantYaw - car.yaw) * 2.2f, -0.8f, 0.8f);
        stepCarPhysics(car, boostGas, w, 1.0f / 120.0f);
    }
    float hiSpdKmh = car.speedKmh();
    CarInput brkGentleSteer;
    brkGentleSteer.brake = 1.0f;
    brkGentleSteer.steer = 0.0f; // clean straight-line stopping comparison on asphalt
    float maxYawVelBrk = 0.0f;
    int hiBrakeSteps = 0;
    for (int i = 0; i < 1400; ++i) {
        RoadSample ahead = w.sampleAtDistance(car.roadDistance + 24.0f);
        float wantYaw = std::atan2(ahead.pos.x - car.pos.x, ahead.pos.z - car.pos.z);
        brkGentleSteer.steer = clampf(wrapAngle(wantYaw - car.yaw) * 1.4f, -0.35f, 0.35f);
        stepCarPhysics(car, brkGentleSteer, w, 1.0f / 120.0f);
        if (std::abs(car.yawVel) > maxYawVelBrk) maxYawVelBrk = std::abs(car.yawVel);
        if (car.speed <= 0.15f) {
            hiBrakeSteps = i + 1;
            break;
        }
    }
    float brakeSecHi = hiBrakeSteps / 120.0f;
    std::printf("  [probe] High-speed brake: %.1f->0 in %.2fs (s=%.3f onRd=%d), max |yawVel|=%.2f rad/s\n",
                hiSpdKmh, brakeSecHi, car.roadDistance / w.roadTotalLength(), car.onRoad ? 1 : 0, maxYawVelBrk);
    CHECK(hiBrakeSteps > 0);
    CHECK(brakeSecHi > brakeSec120); // higher speed genuinely takes longer to stop!
    CHECK(maxYawVelBrk < 1.25f);     // stays stable and planted while braking!

    // Hard left turn at speed produces outward body roll (>0 rollTilt)
    resetCarToRoad(car, w, w.roadTotalLength() * 0.62f);
    for (int i = 0; i < 240; ++i) {
        stepCarPhysics(car, gas, w, 1.0f / 120.0f);
    }
    CarInput turnL;
    turnL.throttle = 0.6f;
    turnL.steer = 1.0f;
    float maxRollLeft = -1.0f;
    for (int i = 0; i < 100; ++i) {
        stepCarPhysics(car, turnL, w, 1.0f / 120.0f);
        if (car.rollTilt > maxRollLeft) maxRollLeft = car.rollTilt;
    }
    CHECK(maxRollLeft > 0.025f); // noticeable outward lean in a left turn!

    // 6. Procedural AudioSynth produces non-silent signal & reacts to RPM / drift / rain / bump
    AudioSynth synth(22050);
    AudioParams ap;
    ap.speedKmh = 140.0f;
    ap.throttle = 1.0f;
    ap.drift = 0.7f;
    ap.rain = 0.8f;
    ap.gear = 4;
    synth.setParams(ap);
    synth.triggerBump(0.8f);
    int16_t pcm[512]{};
    synth.render(pcm, 512);
    double sumSq = 0.0;
    for (int i = 0; i < 512; ++i) {
        double v = static_cast<double>(pcm[i]) / 32768.0;
        sumSq += v * v;
    }
    double rms = std::sqrt(sumSq / 512.0);
    CHECK(rms > 0.04 && rms < 0.95);

    // 7. Dense 44-car AI Traffic Pool: slower 58-92 km/h cruise speeds, guaranteed open lanes, smooth recycling & near-miss!
    TrafficSystem traffic;
    resetCarToRoad(car, w, w.roadTotalLength() * 0.62f);
    traffic.init(w, car.roadDistance);
    CHECK(traffic.cars().size() == TrafficSystem::kNumCars);
    CHECK(TrafficSystem::kNumCars == 44);

    float minAiSpd = 999.0f, maxAiSpd = 0.0f;
    for (const auto& ai : traffic.cars()) {
        minAiSpd = std::min(minAiSpd, ai.targetSpeed);
        maxAiSpd = std::max(maxAiSpd, ai.targetSpeed);
    }
    // Slower highway cruise (~26-45% of top speed = 52-92 km/h -> 14.6 - 25.5 m/s w/ heavy buses/trucks)
    CHECK(minAiSpd >= 14.0f && maxAiSpd <= 26.0f);

    // Confirm no longitudinal 14m window ever blocks all 3 lanes simultaneously!
    int maxLanesInWindow = 0;
    for (int i = 0; i < TrafficSystem::kNumCars; ++i) {
        bool usedLane[3] = {false, false, false};
        for (int j = 0; j < TrafficSystem::kNumCars; ++j) {
            float ds = std::abs(traffic.cars()[j].s - traffic.cars()[i].s);
            if (ds < 14.0f) {
                int li = clampf(static_cast<float>(traffic.cars()[j].laneIdx + 1), 0.0f, 2.0f);
                usedLane[li] = true;
            }
        }
        int cnt = (usedLane[0] ? 1 : 0) + (usedLane[1] ? 1 : 0) + (usedLane[2] ? 1 : 0);
        if (cnt > maxLanesInWindow) maxLanesInWindow = cnt;
    }
    CHECK(maxLanesInWindow <= 2);

    float sBefore = traffic.cars()[0].s;
    Vec3 prevPos = traffic.cars()[0].pos;
    float maxAiStep = 0.0f;
    for (int i = 0; i < 120; ++i) {
        traffic.update(w, car, 1.0f / 120.0f);
        float d = length(traffic.cars()[0].pos - prevPos);
        if (d > maxAiStep) maxAiStep = d;
        prevPos = traffic.cars()[0].pos;
    }
    std::printf("  [probe] Traffic pool=%d | speeds=%.1f-%.1f km/h | maxRowLanes=%d/3 | max 120Hz step=%.3fm\n",
                TrafficSystem::kNumCars, minAiSpd * 3.6f, maxAiSpd * 3.6f, maxLanesInWindow, maxAiStep);
    CHECK(traffic.cars()[0].s != sBefore);
    CHECK(maxAiStep > 0.05f && maxAiStep < 0.65f);

    // Near-miss test: place player 2.3m left of car[0] moving +22 m/s faster!
    const AiCar& target = traffic.cars()[0];
    car.pos = target.pos + Vec3{-std::cos(target.yaw), 0.0f, std::sin(target.yaw)} * -2.35f + Vec3{0.0f, 0.42f, 0.0f};
    car.yaw = target.yaw;
    car.vel = Vec3{std::sin(car.yaw), 0.0f, std::cos(car.yaw)} * 48.0f;
    TrafficUpdateResult nm = traffic.updateEx(w, car, 1.0f / 120.0f);
    CHECK(nm.nearMiss > 0.25f);
    std::printf("  [probe] Near-miss pulse=%.2f (side=%.0f)\n", nm.nearMiss, nm.nearMissSide);

    // 8. GyroSteering: deadzone, expo curve, ROTATION_90/270 auto-flip, pitch invariance, 1-Euro & drift suppression
    CHECK(std::abs(GyroSteering::shapeSteering(1.5f * (kPi / 180.0f))) < 1e-6f);
    CHECK(std::abs(GyroSteering::shapeSteering(28.0f * (kPi / 180.0f)) - 1.0f) < 1e-5f);
    float fineMid = GyroSteering::shapeSteering(10.0f * (kPi / 180.0f));
    CHECK(fineMid > 0.10f && fineMid < 0.25f); // micro-precision near center!

    // ROTATION_90 (+X down) vs ROTATION_270 (-X down) auto-flip without JNI
    GyroSteering gs;
    for (int i = 0; i < 60; ++i) gs.feedAccelerometer(9.4f, 2.8f, 0.0f, 0.01f, true);
    float s90 = gs.steer();
    CHECK(s90 > 0.25f); // CCW left tilt in ROTATION_90 steers LEFT (+steer)

    gs.reset();
    for (int i = 0; i < 60; ++i) gs.feedAccelerometer(-9.4f, -2.8f, 0.0f, 0.01f, true);
    float s270 = gs.steer();
    CHECK(std::abs(s270 - s90) < 0.01f); // flipped landscape side matches identically!

    // Viewing-pitch invariance: leaning phone back 45 deg keeps steering identical!
    gs.reset();
    for (int i = 0; i < 60; ++i) gs.feedAccelerometer(9.4f * 0.707f, 2.8f * 0.707f, 6.9f, 0.01f, true);
    CHECK(std::abs(gs.steer() - s90) < 0.01f);

    // Zero-calibration re-centers a comfortable tilted holding angle
    gs.calibrateCenter();
    for (int i = 0; i < 10; ++i) gs.feedAccelerometer(9.4f * 0.707f, 2.8f * 0.707f, 6.9f, 0.01f, true);
    CHECK(std::abs(gs.steer()) < 0.01f);

    // 1-Euro filter heavily rejects high-frequency hand tremor around center
    OneEuroFilter oef(1.6f, 1.8f, 1.0f);
    float maxJitterOut = 0.0f;
    for (int i = 0; i < 120; ++i) {
        float noisy = ((i % 2 == 0) ? 1.0f : -1.0f) * 0.05f;
        float out = std::abs(oef.filter(noisy, 0.01f));
        if (i > 20 && out > maxJitterOut) maxJitterOut = out;
    }
    CHECK(maxJitterOut < 0.018f); // >64% jitter reduction at steady center!

    // Complementary filter suppresses constant +0.05 rad/s gyro bias drift over 10 seconds
    gs.reset();
    for (int i = 0; i < 1000; ++i) {
        gs.feedAccelerometer(9.81f, 0.0f, 0.0f, 0.01f, false);
        gs.feedGyroscopeZ(0.05f, 0.01f); // 0.05 rad/s * 10s = 28.6 deg if unfiltered!
    }
    CHECK(std::abs(gs.angleDeg()) < 2.0f); // complementary filter kills the drift!

    // 9. OpenRoad Engine modular subsystems: FloatingOrigin, FixedLoopState, Crash-Cam Clearance,
    //    QMSH codec, ASTC 6x6 parser, Opus stem slot, AudioSynth stem mixer & TouchLayout.
    FloatingOrigin fo;
    CHECK(!fo.update(150.0, -120.0));
    CHECK(fo.update(250.0, -120.0));
    CHECK(fo.ox == 200.0 && fo.oz == 0.0);
    Vec3 loc = fo.toLocal({212.5f, 10.0f, -15.0f});
    CHECK(std::abs(loc.x - 12.5f) < 1e-4f && std::abs(loc.z + 15.0f) < 1e-4f);
    CHECK(fo.rebaseCount == 1);

    FixedLoopState fl;
    int clampedSteps = fl.beginFrame(0.50f, 1.0f); // clamped to 0.05s -> 6 steps at 120Hz!
    CHECK(clampedSteps == 6);
    while (fl.consumeStep()) {}
    float alpha = fl.computeAlpha();
    CHECK(alpha >= 0.0f && alpha <= 1.0f);

    // Crash-cam bollard clearance pulls camera inward off curbs & raises Y above bollards (~1.04m)
    Vec3 cc = clampCrashCamClearance({12.0f, 10.7f, 0.0f}, true, 12.0f, 9.0f,
                                     {0.0f, 10.0f, 0.0f}, {1.0f, 0.0f, 0.0f}, 10.0f, 9.6f, 10.42f);
    CHECK(std::abs(cc.x - 7.65f) < 1e-3f);
    CHECK(cc.y >= 11.55f);

    // QMSH round-trip compression & accuracy on Hero VW Polo hood mesh
    meshgen::CarPartMeshes heroParts = meshgen::buildHeroCarParts();
    std::vector<uint8_t> qblob;
    CHECK(assets::encodeQMesh(heroParts.hood, qblob));
    size_t rawHoodBytes = heroParts.hood.verts.size() * sizeof(meshgen::MeshVertex) +
                          heroParts.hood.indices.size() * sizeof(uint32_t);
    CHECK(qblob.size() < rawHoodBytes / 2); // >2x smaller than raw float mesh!
    meshgen::MeshData decodedHood;
    CHECK(assets::decodeQMesh(qblob.data(), qblob.size(), decodedHood));
    CHECK(decodedHood.verts.size() == heroParts.hood.verts.size());
    CHECK(decodedHood.indices.size() == heroParts.hood.indices.size());
    float maxPosErr = 0.0f;
    float minDotN = 1.0f;
    for (size_t i = 0; i < decodedHood.verts.size(); ++i) {
        Vec3 pA{heroParts.hood.verts[i].x, heroParts.hood.verts[i].y, heroParts.hood.verts[i].z};
        Vec3 pB{decodedHood.verts[i].x, decodedHood.verts[i].y, decodedHood.verts[i].z};
        maxPosErr = std::max(maxPosErr, length(pA - pB));
        Vec3 nA = normalize({heroParts.hood.verts[i].nx, heroParts.hood.verts[i].ny, heroParts.hood.verts[i].nz});
        Vec3 nB = normalize({decodedHood.verts[i].nx, decodedHood.verts[i].ny, decodedHood.verts[i].nz});
        minDotN = std::min(minDotN, dot(nA, nB));
    }
    CHECK(maxPosErr < 0.002f); // sub-2mm quantized position fidelity!
    CHECK(minDotN > 0.998f);   // tight octahedral normal fidelity!

    // ASTC 6x6 header validation (512x512 = 86x86 blocks * 16B = 118,336B payload)
    const size_t astcPayload = 86u * 86u * 16u;
    std::vector<uint8_t> astcBlob(16u + astcPayload, 0);
    astcBlob[0] = 0x13; astcBlob[1] = 0xAB; astcBlob[2] = 0xA1; astcBlob[3] = 0x5C;
    astcBlob[4] = 6; astcBlob[5] = 6; astcBlob[6] = 1;
    astcBlob[7] = 0; astcBlob[8] = 2; astcBlob[9] = 0;   // 512
    astcBlob[10] = 0; astcBlob[11] = 2; astcBlob[12] = 0; // 512
    astcBlob[13] = 1; astcBlob[14] = 0; astcBlob[15] = 0; // depth 1
    assets::AstcHeaderInfo aiOk = assets::parseAstc6x6(astcBlob.data(), astcBlob.size());
    CHECK(aiOk.valid && aiOk.width == 512 && aiOk.height == 512 && aiOk.expectedPayloadBytes == astcPayload);
    astcBlob[4] = 8; // wrong block dim rejected
    CHECK(!assets::parseAstc6x6(astcBlob.data(), astcBlob.size()).valid);
    astcBlob[4] = 6;
    CHECK(!assets::parseAstc6x6(astcBlob.data(), astcBlob.size() - 1).valid); // truncated rejected

    // OPS1 mono Opus stem validator + AudioSynth stem mixer slot playback
    assets::Ops1Header oh{};
    oh.magic[0] = 'O'; oh.magic[1] = 'P'; oh.magic[2] = 'S'; oh.magic[3] = '1';
    oh.sampleRate = 24000; oh.channels = 1; oh.bitrateKbps = 24; oh.payloadLen = 16;
    std::vector<uint8_t> opsBlob(sizeof(oh) + 16, 0x42);
    std::memcpy(opsBlob.data(), &oh, sizeof(oh));
    CHECK(assets::parseOpusStem(opsBlob.data(), opsBlob.size()).valid);
    opsBlob[6] = 2; // stereo rejected for mono slot
    CHECK(!assets::parseOpusStem(opsBlob.data(), opsBlob.size()).valid);

    AudioSynth stemSynth(22050);
    int16_t customStem[64];
    for (int i = 0; i < 64; ++i) customStem[i] = 18000;
    stemSynth.registerStem(StemKind::CrashCrunch, customStem, 64);
    CHECK(stemSynth.hasStem(StemKind::CrashCrunch));
    stemSynth.triggerStem(StemKind::CrashCrunch, 1.0f);
    stemSynth.triggerStem(StemKind::Thunder, 0.7f); // procedural fallback active!
    int16_t stemOut[128]{};
    stemSynth.render(stemOut, 128);
    CHECK(std::abs(stemOut[8]) > 1000);

    // TouchLayout sanity
    TouchLayout tl = computeTouchLayout(1600, 720);
    CHECK(tl.gas.w > 80.0f && tl.steerLeft.h > 80.0f && tl.btnGyro.w > 50.0f);

    // 10. v14 Hybrid Baseline: 4 biomes, tunnelFactorAt, landmarks, 6 vehicle silhouettes, GlassShatter & tunnel echo
    RoadSample tunSample = w.sampleAtDistance(w.tunnelSpanCenterS());
    CHECK(w.tunnelFactorAt(tunSample.pos.x, tunSample.pos.z) > 0.90f);
    RoadSample openSample = w.sampleAtDistance(w.roadTotalLength() * 0.10f);
    CHECK(w.tunnelFactorAt(openSample.pos.x, openSample.pos.z) < 0.05f);

    // Verify all 6 traffic silhouettes exist across the 44-car pool and heavy rigs have massive scale contrast
    bool seenArch[6]{};
    for (const auto& ai : traffic.cars()) {
        if (ai.archetype < 6) seenArch[ai.archetype] = true;
    }
    for (int a = 0; a < 6; ++a) CHECK(seenArch[a]);
    CHECK(TrafficSystem::archetypeHalfLength(5) > 5.5f); // Flatbed Truck > 11 m long!
    CHECK(TrafficSystem::archetypeHalfLength(4) > 5.0f); // City Bus > 10 m long!
    meshgen::MeshData mBusT = meshgen::buildTrafficBus();
    meshgen::MeshData mBrgT = meshgen::buildBridgeTower();
    meshgen::MeshData mTunT = meshgen::buildTunnelArch();
    meshgen::MeshData mSkyT = meshgen::buildSkylineCluster();
    CHECK(mBusT.triCount() > 100 && mBrgT.triCount() > 100 && mTunT.triCount() > 50 && mSkyT.triCount() > 50);

    // Verify GlassShatter stem fallback + tunnel acoustic reverb/muffle run cleanly
    AudioSynth v14Synth(22050);
    AudioParams tp;
    tp.speedKmh = 120.0f; tp.throttle = 0.9f; tp.gear = 3; tp.rain = 0.8f; tp.tunnelFactor = 1.0f;
    v14Synth.setParams(tp);
    v14Synth.triggerBump(0.85f); // fires CrashCrunch + GlassShatter!
    int16_t tunPcm[512]{};
    v14Synth.render(tunPcm, 512);
    double tunSumSq = 0.0;
    for (int i = 0; i < 512; ++i) {
        double v = static_cast<double>(tunPcm[i]) / 32768.0;
        tunSumSq += v * v;
    }
    CHECK(std::sqrt(tunSumSq / 512.0) > 0.05);

    // 11. v15: Persistent wrecks, AI-vs-AI spacing/bounce, horn/bypass state machine,
    //     near-miss combo, speed traps, pursuit interceptors, Y-forks, terrain pads & horn/chime/beep synth!
    CHECK(w.branches().size() == 4);
    for (const auto& br : w.branches()) {
        CHECK(br.samples.size() >= 16);
    }
    CHECK(w.speedTraps().size() >= 4);
    CHECK(w.terrainPads().size() >= 5);

    // Bridge abutment pad grounding check: terrain right around tower/anchor pad is flat!
    RoadSample brgPad = w.sampleAtDistance(w.bridgeSpanCenterS() - 72.0f);
    float yPadC = w.terrainHeight(brgPad.pos.x, brgPad.pos.z);
    float yPadR = w.terrainHeight(brgPad.pos.x + brgPad.right.x * 14.0f, brgPad.pos.z + brgPad.right.z * 14.0f);
    CHECK(std::abs(yPadC - yPadR) < 0.85f);

    // Persistent WRECKED state: hit car[0] hard and verify it stays Wrecked even after 10 seconds!
    TrafficSystem t15;
    CarState p15;
    resetCarToRoad(p15, w, w.roadTotalLength() * 0.25f);
    t15.init(w, p15.roadDistance);
    {
        auto& cars = t15.carsMutable();
        RoadSample ws = w.sampleAtDistance(p15.roadDistance + 18.0f);
        cars[0].archetype = 1;
        cars[0].s = ws.s;
        cars[0].pos = ws.pos + orr::Vec3{0.0f, 0.08f, 0.0f};
        cars[0].yaw = std::atan2(ws.tangent.x, ws.tangent.z);
        cars[0].speed = 10.0f;
        cars[0].knocked = false;
        cars[0].state = AiState::Normal;
        // Ram straight into car[0] at 42 m/s
        p15.pos = ws.pos - ws.tangent * 3.0f + orr::Vec3{0.0f, 0.42f, 0.0f};
        p15.yaw = cars[0].yaw;
        p15.vel = ws.tangent * 42.0f;
        p15.roadDistance = ws.s - 3.0f;
        t15.updateEx(w, p15, 1.0f / 60.0f);
        CHECK(cars[0].state == AiState::Wrecked && cars[0].knocked);
        // Move player slightly clear and advance 10 full seconds -> wreck MUST stay Wrecked!
        p15.vel = {0.0f, 0.0f, 0.0f};
        p15.pos = ws.pos - ws.tangent * 45.0f + orr::Vec3{0.0f, 0.42f, 0.0f};
        p15.roadDistance = ws.s - 45.0f;
        for (int k = 0; k < 600; ++k) t15.updateEx(w, p15, 1.0f / 60.0f);
        CHECK(cars[0].state == AiState::Wrecked && cars[0].knocked);
        CHECK(cars[0].speed < 0.2f);
        CHECK(t15.wreckedCount() >= 1);
    }

    // Reactive roadblock: car stopped behind wrecked car brakes, honks, then bypasses or pushes through!
    {
        TrafficSystem tHorn;
        CarState pH;
        resetCarToRoad(pH, w, w.roadTotalLength() * 0.50f);
        tHorn.init(w, pH.roadDistance);
        auto& cars = tHorn.carsMutable();
        RoadSample s0 = w.sampleAtDistance(pH.roadDistance + 14.0f);
        for (int i = 0; i < TrafficSystem::kNumCars; ++i) {
            cars[i].s = std::fmod(pH.roadDistance + 300.0f + i * 20.0f, w.roadTotalLength());
            cars[i].pos = w.sampleAtDistance(cars[i].s).pos;
            cars[i].activePursuit = false;
        }
        // Wrecked car blocking lane 0 right ahead of player
        cars[0].archetype = 1;
        cars[0].laneIdx = 0;
        cars[0].laneOffset = 0.0f;
        cars[0].s = std::fmod(s0.s + 16.0f, w.roadTotalLength());
        cars[0].pos = w.sampleAtDistance(cars[0].s).pos + Vec3{0.0f, 0.08f, 0.0f};
        cars[0].state = AiState::Wrecked;
        cars[0].knocked = true;
        cars[0].speed = 0.0f;
        cars[0].knockVel = {0.0f, 0.0f, 0.0f};
        // Approaching healthy car in lane 0 right behind the wreck
        cars[1].archetype = 0;
        cars[1].laneIdx = 0;
        cars[1].laneOffset = 0.0f;
        cars[1].s = std::fmod(s0.s + 4.0f, w.roadTotalLength());
        cars[1].pos = w.sampleAtDistance(cars[1].s).pos + Vec3{0.0f, 0.08f, 0.0f};
        cars[1].yaw = std::atan2(s0.tangent.x, s0.tangent.z);
        cars[1].speed = 18.0f;
        cars[1].state = AiState::Normal;
        pH.vel = {0.0f, 0.0f, 0.0f};

        bool sawHorn = false;
        bool sawBypassOrPush = false;
        float maxHornGain = 0.0f;
        for (int k = 0; k < 260; ++k) {
            TrafficUpdateResult r = tHorn.updateEx(w, pH, 1.0f / 60.0f);
            if (r.hornGain > 0.0f) { sawHorn = true; maxHornGain = std::max(maxHornGain, r.hornGain); }
            if (cars[1].state == AiState::Bypass || cars[1].state == AiState::PushThrough || cars[1].laneIdx != 0) {
                sawBypassOrPush = true;
            }
        }
        CHECK(sawHorn && maxHornGain > 0.1f);
        CHECK(sawBypassOrPush);
        std::printf("  [probe] Roadblock horn maxGain=%.2f | Bypass/Push OK\n", maxHornGain);
    }

    // AI-vs-AI spacing & impulse bounce check (two cars placed overlapping must separate cleanly!)
    {
        TrafficSystem tCol;
        CarState pC;
        resetCarToRoad(pC, w, w.roadTotalLength() * 0.18f);
        tCol.init(w, pC.roadDistance);
        auto& cars = tCol.carsMutable();
        RoadSample sc = w.sampleAtDistance(pC.roadDistance + 40.0f);
        cars[0].archetype = 0; cars[0].s = sc.s; cars[0].pos = sc.pos; cars[0].yaw = std::atan2(sc.tangent.x, sc.tangent.z); cars[0].speed = 12.0f;
        cars[1].archetype = 0; cars[1].s = sc.s; cars[1].pos = sc.pos + sc.right * 0.5f; cars[1].yaw = cars[0].yaw; cars[1].speed = 24.0f;
        float d0 = length(cars[1].pos - cars[0].pos);
        tCol.updateEx(w, pC, 1.0f / 60.0f);
        float d1 = length(cars[1].pos - cars[0].pos);
        CHECK(d1 > d0 + 0.5f); // impulse separation pushed overlapping cars apart!
    }

    // Speed trap + Near-Miss Combo + Pursuit Interceptor activation
    {
        TrafficSystem tLoop;
        CarState pL;
        const auto& trap = w.speedTraps()[0];
        RoadSample tsPre = w.sampleAtDistance(trap.s - 8.0f);
        RoadSample tsPost = w.sampleAtDistance(trap.s + 8.0f);
        pL.pos = tsPre.pos; pL.roadDistance = tsPre.s; pL.vel = tsPre.tangent * 52.0f; pL.yaw = std::atan2(tsPre.tangent.x, tsPre.tangent.z);
        tLoop.init(w, tsPre.s);
        tLoop.updateEx(w, pL, 1.0f / 60.0f); // primes prevPlayerS_
        pL.pos = tsPost.pos; pL.roadDistance = tsPost.s; pL.vel = tsPost.tangent * 52.0f;
        TrafficUpdateResult trTrap = tLoop.updateEx(w, pL, 1.0f / 60.0f);
        CHECK(trTrap.trapBeep && trTrap.trapKmh >= 175);
        CHECK(tLoop.heat() >= 1.0f);
        CHECK(tLoop.pursuitEngaged()); // pooled interceptor engaged!

        // Near-miss at >120 km/h increments combo & triggers chime!
        const AiCar& nmTarget = tLoop.cars()[3];
        CarState pNm = pL;
        pNm.pos = nmTarget.pos + Vec3{-std::cos(nmTarget.yaw), 0.0f, std::sin(nmTarget.yaw)} * -2.35f + Vec3{0.0f, 0.42f, 0.0f};
        pNm.yaw = nmTarget.yaw;
        pNm.roadDistance = nmTarget.s;
        pNm.vel = Vec3{std::sin(pNm.yaw), 0.0f, std::cos(pNm.yaw)} * 52.0f;
        tLoop.carsMutable()[3].nearMissCooldown = 0.0f;
        tLoop.carsMutable()[3].knocked = false;
        tLoop.carsMutable()[3].state = AiState::Normal;
        TrafficUpdateResult trNm = tLoop.updateEx(w, pNm, 1.0f / 120.0f);
        CHECK(trNm.chimeTrigger && tLoop.comboCount() >= 1);
        std::printf("  [probe] SpeedTrap=%d km/h | Heat=%.2f | Pursuit=%d | Combo=x%d\n",
                    trTrap.trapKmh, tLoop.heat(), tLoop.pursuitEngaged() ? 1 : 0, tLoop.comboCount());
    }

    // Dual-tone car horn, near-miss chime, and speed-trap beep synth RMS checks
    {
        AudioSynth hs(22050);
        hs.triggerHorn(0.9f, 1.0f);
        hs.triggerChime(1.1f);
        hs.triggerRadarBeep();
        int16_t hbuf[512]{};
        hs.render(hbuf, 512);
        double hSq = 0.0;
        for (int i = 0; i < 512; ++i) {
            double v = static_cast<double>(hbuf[i]) / 32768.0;
            hSq += v * v;
        }
        double hRms = std::sqrt(hSq / 512.0);
        CHECK(hRms > 0.05 && hRms < 0.95);
        std::printf("  [probe] Horn/Chime/Beep synth RMS=%.3f\n", hRms);
    }

    // 12. v16: Drivable split-merge Y-fork bypass loops & AI exit-and-merge routing
    {
        const auto& br0 = w.branches()[0];
        CHECK(br0.totalLength > 350.0f);
        RoadSample brMid = w.sampleBranchAtDistance(0, br0.totalLength * 0.5f);
        RoadQuery qBr = w.queryRoad(brMid.pos.x, brMid.pos.z);
        CHECK(qBr.valid && qBr.isBranch && qBr.branchIdx == 0 && qBr.dist < 0.35f);
        // Verify start connects flush to main highway at forkS & end reconnects at rejoinS!
        RoadSample mainStart = w.sampleAtDistance(br0.forkS);
        RoadSample mainEnd   = w.sampleAtDistance(br0.rejoinS);
        CHECK(length(br0.samples.front().pos - mainStart.pos) < mainStart.halfWidth + 1.5f);
        CHECK(length(br0.samples.back().pos - mainEnd.pos) < mainEnd.halfWidth + 1.5f);

        // Verify AI enters Y-fork with blinker active, cruises bypass, and cleanly rejoins main loop!
        TrafficSystem tBr;
        CarState pBr;
        resetCarToRoad(pBr, w, br0.forkS - 40.0f);
        tBr.init(w, pBr.roadDistance);
        auto& cars = tBr.carsMutable();
        cars[0].archetype = 1;
        cars[0].laneIdx = (br0.side > 0.0f) ? 1 : -1;
        cars[0].s = br0.forkS - 10.0f;
        cars[0].pos = w.sampleAtDistance(cars[0].s).pos;
        cars[0].speed = 18.0f;
        cars[0].targetSpeed = 18.0f;
        cars[0].branchIdx = -1;
        cars[0].branchCooldown = 0.0f;
        cars[0].knocked = false;
        cars[0].state = AiState::Normal;
        // Drive directly onto branch start and verify blinker + merge completion
        cars[0].branchIdx = 0;
        cars[0].branchS = 8.0f;
        bool sawExitBlinker = false;
        bool sawMergeBlinker = false;
        bool sawRejoin = false;
        for (int step = 0; step < 1800; ++step) {
            tBr.updateEx(w, pBr, 1.0f / 60.0f);
            if (cars[0].branchIdx == 0 && cars[0].branchS < 45.0f && cars[0].blinkerDir != 0) sawExitBlinker = true;
            if (cars[0].branchIdx == 0 && cars[0].branchS > br0.totalLength - 45.0f && cars[0].blinkerDir != 0) sawMergeBlinker = true;
            if (cars[0].branchIdx == -1 && cars[0].branchCooldown > 0.0f) { sawRejoin = true; break; }
            pBr.roadDistance = cars[0].s - 35.0f;
        }
        CHECK(sawExitBlinker && sawMergeBlinker && sawRejoin);
        std::printf("  [probe] Y-fork bypass len=%.1fm | Mid isBranch=%d | AI exit/merge blink OK\n",
                    br0.totalLength, qBr.isBranch ? 1 : 0);
    }

    // 13. Dynamic unpredictable in-run WeatherDirector + manual WX override cycle
    {
        WeatherDirector wd;
        wd.seed(0xC0FFEE42u);
        CHECK(wd.autoMode);
        CHECK(wd.activeKind == WeatherDirector::kClear);
        const float bwMix[4] = { 0.45f, 0.0f, 0.35f, 0.20f };
        bool sawRain = false;
        bool sawWetLinger = false;
        bool sawThunder = false;
        float maxWet = 0.0f;
        float prevInt = wd.intensity;
        for (int s = 0; s < 240 * 30; ++s) { // 240s simulated run at 30 Hz
            bool th = wd.update(1.0f / 30.0f, bwMix);
            if (th) sawThunder = true;
            // Verify transitions are smooth (never snapping > 0.15 in one 33ms frame!)
            CHECK(std::fabs(wd.intensity - prevInt) < 0.05f);
            prevInt = wd.intensity;
            if (wd.activeKind == WeatherDirector::kRain && wd.intensity > 0.35f) sawRain = true;
            if (wd.wetness > maxWet) maxWet = wd.wetness;
            if (wd.activeKind == WeatherDirector::kClear && wd.wetness > 0.25f) sawWetLinger = true;
        }
        CHECK(wd.transitionCount >= 3);
        CHECK(sawRain && maxWet > 0.45f && sawWetLinger && sawThunder);

        // Verify separate WX button cycles Auto -> Clear -> Rain -> Snow -> Auto cleanly
        wd.cycleOverride(); CHECK(!wd.autoMode && wd.targetKind == WeatherDirector::kClear);
        wd.cycleOverride(); CHECK(!wd.autoMode && wd.targetKind == WeatherDirector::kRain);
        wd.cycleOverride(); CHECK(!wd.autoMode && wd.targetKind == WeatherDirector::kSnow);
        wd.cycleOverride(); CHECK(wd.autoMode);
        std::printf("  [probe] WeatherDirector: %d transitions | rain=%d maxWet=%.2f linger=%d thunder=%d | cycle OK\n",
                    wd.transitionCount, sawRain ? 1 : 0, maxWet, sawWetLinger ? 1 : 0, sawThunder ? 1 : 0);
    }

    // 14. v20 Heavy Pursuit Overhaul + Unified SAT/MTV Collision Solver + Doppler Siren / Scrape Synth
    {
        // 14a. Mass-based Bus vs Hatchback momentum impulse + zero OBB overlap
        sim::ObbCollider hatch{0.0f, 0.0f, 0.0f, 1.5f, 0.0f, 0.88f, 2.04f, TrafficSystem::archetypeMass(0), sim::ColliderKind::Vehicle, 0};
        sim::ObbCollider bus{0.0f, 6.2f, 0.0f, 3.2f, 0.0f, 1.24f, 5.25f, TrafficSystem::archetypeMass(4), sim::ColliderKind::Vehicle, 1};
        sim::SatResult sat = sim::testObbSat(hatch, bus);
        CHECK(sat.hit && sat.depth > 0.5f);
        sim::ImpulseResult imp = sim::computeMomentumImpulse(
            sat, hatch.x, hatch.z, 0.0f, 35.0f, 1.0f / hatch.mass, 1.0f / (hatch.mass * 2.2f),
            bus.x, bus.z, 0.0f, 12.0f, 1.0f / bus.mass, 1.0f / (bus.mass * 12.0f), 0.34f, 0.16f);
        float dvHatch = std::fabs(imp.dvAz);
        float dvBus = std::fabs(imp.dvBz);
        CHECK(dvHatch > dvBus * 3.5f); // heavy bus barely budges; hatchback recoils strongly!

        // 14b. Off-center PIT corner hit produces yaw torque
        sim::ObbCollider pA{0.0f, 0.0f, 0.0f, 1.5f, 0.0f, 0.93f, 2.02f, 1.35f, sim::ColliderKind::Vehicle, -1};
        sim::ObbCollider pB{1.55f, -1.6f, 0.0f, 1.5f, 0.0f, 0.88f, 2.04f, 1.40f, sim::ColliderKind::Vehicle, 42};
        sim::SatResult pitSat = sim::testObbSat(pA, pB);
        CHECK(pitSat.hit);
        sim::ImpulseResult pitImp = sim::computeMomentumImpulse(
            pitSat, pA.x, pA.z, 0.0f, 30.0f, 1.0f / 1.35f, 1.0f / 2.9f,
            pB.x, pB.z, -8.0f, 30.0f, 1.0f / 1.40f, 1.0f / 3.0f, 0.34f, 0.18f);
        CHECK(std::fabs(pitImp.dYawA) > 0.25f || std::fabs(pitImp.dYawB) > 0.25f);

        // 14c. Static collider registry populates + pileup strict non-penetration
        TrafficSystem tV20;
        CarState pV20;
        resetCarToRoad(pV20, w, w.roadTotalLength() * 0.25f);
        tV20.init(w, pV20.roadDistance);
        CHECK(tV20.staticColliders().count > 0);
        // Place car overlapping a roadside static bollard/rock & confirm zero overlap after step
        const auto& stRef = tV20.staticColliders().items[0];
        pV20.pos.x = stRef.x;
        pV20.pos.z = stRef.z;
        pV20.vel = {0.0f, 0.0f, 0.0f};
        tV20.updateEx(w, pV20, 1.0f / 60.0f);
        sim::ObbCollider pAfter{pV20.pos.x, pV20.pos.z, pV20.pos.y - 0.56f, pV20.pos.y + 0.96f,
                                pV20.yaw, 0.93f, 2.02f, TrafficSystem::playerMass(), sim::ColliderKind::Vehicle, -1};
        sim::SatResult afterSat = sim::testObbSat(pAfter, stRef);
        CHECK(!afterSat.hit);

        // 14d. High-speed (>200 km/h) 4-substep pass through thin vehicle resolves cleanly without tunneling
        {
            TrafficSystem tSub;
            CarState pSub;
            resetCarToRoad(pSub, w, w.roadTotalLength() * 0.22f);
            tSub.init(w, pSub.roadDistance);
            RoadSample s0 = w.sampleAtDistance(pSub.roadDistance);
            auto& cars = tSub.carsMutable();
            // Place a parked heavy bus 10.5m ahead (outside bumper overlap) so we test true approach impact!
            RoadSample sBus = w.sampleAtDistance(pSub.roadDistance + 10.5f);
            for (int i = 0; i < TrafficSystem::kNumCars; ++i) {
                cars[i].s = std::fmod(pSub.roadDistance + 400.0f + i * 20.0f, w.roadTotalLength());
                cars[i].pos = w.sampleAtDistance(cars[i].s).pos;
            }
            cars[0].archetype = 4; // city bus
            cars[0].s = sBus.s;
            cars[0].pos = sBus.pos;
            cars[0].yaw = std::atan2(sBus.tangent.x, sBus.tangent.z);
            cars[0].speed = 0.0f;
            cars[0].state = AiState::Wrecked;
            cars[0].knocked = true;
            cars[0].knockVel = {0.0f, 0.0f, 0.0f};
            pSub.vel = s0.tangent * 62.0f; // 223 km/h!
            bool sawImpact = false;
            float maxMicro = 0.0f;
            for (int f = 0; f < 16; ++f) {
                for (int ss = 0; ss < 4; ++ss) {
                    pSub.pos = pSub.pos + pSub.vel * (1.0f / 240.0f);
                    TrafficUpdateResult r = tSub.updateEx(w, pSub, 1.0f / 240.0f);
                    if (r.impact > 0.2f) sawImpact = true;
                    if (r.microHitstop > maxMicro) maxMicro = r.microHitstop;
                }
            }
            CHECK(sawImpact && maxMicro >= 0.015f);
            // Verify car did not stay embedded inside bus
            sim::ObbCollider subP{pSub.pos.x, pSub.pos.z, pSub.pos.y - 0.56f, pSub.pos.y + 0.96f,
                                  pSub.yaw, 0.93f, 2.02f, TrafficSystem::playerMass(), sim::ColliderKind::Vehicle, -1};
            sim::ObbCollider subB{cars[0].pos.x, cars[0].pos.z, cars[0].pos.y - 0.1f, cars[0].pos.y + 3.18f,
                                  cars[0].yaw, 1.24f, 5.25f, 4.5f, sim::ColliderKind::Vehicle, 0};
            CHECK(!sim::testObbSat(subP, subB).hit);
        }

        // 14e. Heat 1/2/3 Pursuit AI, BUSTED rise/drain, EVADE cooldown bonus & Stunned recovery
        {
            TrafficSystem tPur;
            CarState pP;
            resetCarToRoad(pP, w, w.roadTotalLength() * 0.30f);
            tPur.init(w, pP.roadDistance);
            tPur.setHeat(2.8f); // Heat 3!
            tPur.updateEx(w, pP, 1.0f / 60.0f); // spawns cruiser 1
            TrafficUpdateResult pr0 = tPur.updateEx(w, pP, 1.0f / 60.0f); // siren tracks active cruiser
            CHECK(tPur.pursuitEngaged() && tPur.heatLevel() == 3);
            CHECK(pr0.sirenGain > 0.5f);

            // Force cruiser 0 within 8m while player stopped (<25 km/h) -> BUSTED gauge must rise!
            auto& p0 = tPur.carsMutable()[TrafficSystem::kPursuitStartIdx];
            p0.pos = pP.pos + Vec3{4.5f, 0.0f, 0.0f};
            p0.s = pP.roadDistance;
            pP.vel = {0.0f, 0.0f, 0.0f};
            float bBefore = tPur.bustedGauge();
            for (int k = 0; k < 20; ++k) {
                p0.pos = pP.pos + Vec3{4.5f, 0.0f, 0.0f};
                p0.s = pP.roadDistance;
                pP.vel = {0.0f, 0.0f, 0.0f};
                tPur.updateEx(w, pP, 1.0f / 60.0f);
            }
            CHECK(tPur.bustedGauge() > bBefore + 0.05f);
            float bPeak = tPur.bustedGauge();
            // Accelerating away must drain BUSTED gauge immediately!
            pP.vel = pP.forward() * 35.0f;
            tPur.updateEx(w, pP, 1.0f / 10.0f);
            CHECK(tPur.bustedGauge() < bPeak);

            // Test EVADE: move active cruiser >220m away & tick 6.5s -> evadeSuccess + bonus!
            p0.pos = pP.pos + Vec3{240.0f, 0.0f, 0.0f};
            p0.s = std::fmod(pP.roadDistance + 240.0f, w.roadTotalLength());
            bool evaded = false;
            int bonus = 0;
            for (int k = 0; k < 420; ++k) {
                p0.pos = pP.pos + Vec3{240.0f, 0.0f, 0.0f};
                p0.s = std::fmod(pP.roadDistance + 240.0f, w.roadTotalLength());
                TrafficUpdateResult r = tPur.updateEx(w, pP, 1.0f / 60.0f);
                if (r.evadeSuccess) { evaded = true; bonus = r.evadeBonus; break; }
            }
            CHECK(evaded && bonus >= 500 && !tPur.pursuitEngaged());

            // Verify Stunned -> Chase recovery
            tPur.setHeat(1.5f);
            tPur.updateEx(w, pP, 1.0f / 60.0f);
            p0.activePursuit = true;
            p0.pursuitState = PursuitState::Stunned;
            p0.stunTimer = 0.05f;
            tPur.updateEx(w, pP, 0.06f);
            CHECK(p0.pursuitState == PursuitState::Chase || p0.pursuitState == PursuitState::Flank);
        }

        // 14f. Doppler siren & metallic scrape synth voices produce non-zero RMS
        {
            AudioSynth ss(22050);
            AudioParams sp;
            sp.sirenGain = 0.85f;
            sp.sirenDoppler = 1.12f;
            sp.scrapeGain = 0.70f;
            ss.setParams(sp);
            int16_t sbuf[512]{};
            ss.render(sbuf, 512);
            double sum2 = 0.0;
            for (int i = 0; i < 512; ++i) {
                double v = static_cast<double>(sbuf[i]) / 32768.0;
                sum2 += v * v;
            }
            double sRms = std::sqrt(sum2 / 512.0);
            CHECK(sRms > 0.02);
            std::printf("  [probe] v20 SAT/MTV Bus dv=%.2f Hatch dv=%.2f | StaticCols=%zu | Siren+Scrape RMS=%.3f\n",
                        dvBus, dvHatch, tV20.staticColliders().count, sRms);
        }
    }

    std::printf("ALL OPENROAD ENGINE v20 (PURSUIT + UNIFIED SAT/MTV + WEATHER) TESTS PASSED!\n");
    std::printf("  Branches/Traps   : %zu Y-forks | %zu speed traps | %zu level terrain pads\n",
                w.branches().size(), w.speedTraps().size(), w.terrainPads().size());
    std::printf("  Landmarks tris   : Bridge=%zu Tunnel=%zu Skyline=%zu Trap=%zu | TunnelFactor(mid)=%.2f\n",
                mBrgT.triCount(), mTunT.triCount(), mSkyT.triCount(), meshgen::buildSpeedTrapGate().triCount(),
                w.tunnelFactorAt(tunSample.pos.x, tunSample.pos.z));
    std::printf("  QMSH hood        : %zu B (vs %zu B raw float, %.2fx smaller, maxErr=%.4fm, minDotN=%.4f)\n",
                qblob.size(), rawHoodBytes,
                static_cast<double>(rawHoodBytes) / static_cast<double>(qblob.size()),
                maxPosErr, minDotN);
    std::printf("  FloatingOrigin   : rebases=%llu local=(%.1f, %.1f) | CrashCam clamped=(%.2f, %.2f)\n",
                static_cast<unsigned long long>(fo.rebaseCount), loc.x, loc.z, cc.x, cc.y);
    std::printf("  CarState RAM     : %zu bytes | TrafficSystem (%d AI): %zu bytes\n",
                sizeof(CarState), TrafficSystem::kNumCars, sizeof(TrafficSystem));
    std::printf("  AudioSynth RAM   : %zu bytes | GyroSteering RAM: %zu bytes\n",
                sizeof(AudioSynth), sizeof(GyroSteering));
    std::printf("  Audio 512 RMS    : %.3f | Gyro 10s bias residual: %.2f deg\n",
                rms, gs.angleDeg());
    std::printf("  Highway length   : %.2f km\n", w.roadTotalLength() / 1000.0f);
    std::printf("  ORR1 binary size : %zu bytes (vs %zu B raw floats, %zu B JSON)\n",
                ps.binaryBytes, ps.rawFloatBytes, ps.equivalentJsonBytes);
    std::printf("  Naive baked mesh : %.1f MB (avoided via streaming + math!)\n",
                static_cast<double>(ps.naiveBakedMeshBytes) / (1024.0 * 1024.0));
    std::printf("  ChunkPool slots  : %d / %d total world chunks (%.2f%% in RAM)\n",
                pool.kCapacity, kTotalWorldChunks,
                100.0 * static_cast<double>(pool.kCapacity) / static_cast<double>(kTotalWorldChunks));
    std::printf("  Gas squat pitch  : %.2f deg | Brake dive pitch: +%.2f deg\n",
                minPitchGas * (180.0f / kPi), maxPitchBrake * (180.0f / kPi));
    std::printf("  Brake front wt   : %.1f%% | Left-turn roll: +%.2f deg\n",
                maxFrontWt, maxRollLeft * (180.0f / kPi));
    return 0;
}
