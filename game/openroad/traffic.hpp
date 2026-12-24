#pragma once

#include "engine/core/math.hpp"
#include "engine/sim/collision.hpp"
#include "game/openroad/physics.hpp"
#include "game/openroad/world.hpp"

#include <array>
#include <cstdint>
#include <vector>

namespace orr {

enum class AiState : uint8_t {
    Normal       = 0,
    BlockedBrake = 1,
    Honk         = 2,
    Bypass       = 3,
    PushThrough  = 4,
    Wrecked      = 5,
};

enum class PursuitState : uint8_t {
    Inactive = 0,
    Chase    = 1,
    Flank    = 2,
    RamPit   = 3,
    Stunned  = 4,
};

// Compact AI traffic vehicle state (44 pooled cars in a fixed static array, zero heap alloc!)
struct AiCar {
    Vec3 pos{};
    float yaw = 0.0f;
    float s = 0.0f;               // distance along highway loop (m)
    float laneOffset = 0.0f;      // target lateral lane offset (m)
    float speed = 22.0f;          // m/s
    float targetSpeed = 24.0f;    // ~35-55% of player top speed
    float wheelSpin = 0.0f;
    float rollTilt = 0.0f;
    float pitchTilt = 0.0f;
    float nearMissCooldown = 0.0f;// prevents double-triggering near-miss pulse on same pass
    bool braking = false;
    uint8_t colorIdx = 0;         // palette index for uTintColor (zero extra meshes!)
    uint8_t archetype = 0;        // 0=hatch, 1=sedan, 2=van, 3=SUV, 4=city bus, 5=flatbed truck
    int8_t laneIdx = 0;           // -1 = outer right, 0 = center/inner, +1 = outer left

    // Reactive roadblock & impatient horn state machine
    AiState state = AiState::Normal;
    float blockTimer = 0.0f;
    float hornCooldown = 0.0f;
    int8_t blinkerDir = 0;        // -1 right, 0 off, +1 left

    // Persistent WRECKED state (no instant reset!) & optional bumper detachment
    bool knocked = false;
    bool bumperLost = false;
    bool pendingBumperDrop = false;
    float knockTimer = 0.0f;
    float yawVel = 0.0f;
    float crumpleRoll = 0.0f;
    float crumplePitch = 0.0f;
    float headlightDim = 1.0f;    // 1.0 healthy; dim/flickering when wrecked
    float hazardPhase = 0.0f;
    Vec3 knockVel{};
    Vec3 lastHitPos{};
    Vec3 lastHitNormal{};

    // Dynamic pursuit interceptor flags & state machine (pooled slots 42..43)
    bool isPursuit = false;
    bool activePursuit = false;
    PursuitState pursuitState = PursuitState::Inactive;
    float pursuitTimer = 0.0f;
    float pitCooldown = 0.0f;
    float stunTimer = 0.0f;

    // Real Y-fork bypass routing (-1 = main loop, >=0 = cruising along RoadBranch[branchIdx])
    int8_t branchIdx = -1;
    float branchS = 0.0f;
    float branchCooldown = 0.0f;
};

struct TrafficUpdateResult {
    float impact = 0.0f;        // [0..1] highest collision thud this step
    float nearMiss = 0.0f;      // [0..1] near-miss adrenaline pulse intensity
    float nearMissSide = 0.0f;  // -1 = passed car on player's right, +1 = left
    float hornGain = 0.0f;      // [0..1] distance-attenuated impatient horn burst trigger
    float hornPitch = 1.0f;     // archetype-scaled horn pitch
    float sirenGain = 0.0f;     // [0..1] distance-attenuated alternating police siren
    float sirenDoppler = 1.0f;  // [0.84..1.18] Doppler pitch shift
    float scrapeGain = 0.0f;    // [0..1] continuous metallic scraping gain
    float microHitstop = 0.0f;  // [0..0.030] sec brief impact freeze on sharp slams
    bool sparkTrigger = false;  // contact-edge spark burst trigger
    Vec3 sparkPos{};
    Vec3 sparkNormal{0.0f, 1.0f, 0.0f};
    float sparkStrength = 0.0f;
    bool chimeTrigger = false;  // near-miss combo increment chime
    bool trapBeep = false;      // speed-trap radar dual-beep
    int trapKmh = 0;            // clocked speed if trapBeep
    bool evadeSuccess = false;  // cleared pursuit cooldown
    bool bustedTriggered = false;
    int evadeBonus = 0;
};

class TrafficSystem {
public:
    static constexpr int kNumCars = 44;         // dense 30-45 highway pool (zero heap alloc!)
    static constexpr int kPursuitStartIdx = 42; // last 2 pooled slots serve as interceptors
    static constexpr int kNumPursuit = kNumCars - kPursuitStartIdx;

    static float archetypeHalfWidth(uint8_t arch) {
        if (arch == 4 || arch == 5) return 1.24f;
        if (arch == 2 || arch == 3) return 0.98f;
        return 0.88f;
    }
    static float archetypeHalfLength(uint8_t arch) {
        if (arch == 5) return 6.10f; // articulated flatbed semi truck!
        if (arch == 4) return 5.25f; // city transit bus!
        if (arch == 2 || arch == 3) return 2.34f;
        return 2.04f;
    }
    static float archetypeHeight(uint8_t arch) {
        if (arch == 5) return 3.65f;
        if (arch == 4) return 3.18f;
        if (arch == 2) return 2.38f;
        if (arch == 3) return 1.88f;
        return 1.48f;
    }
    // Realistic relative mass per archetype (drives true momentum impulses!)
    static float archetypeMass(uint8_t arch, bool isPursuit = false) {
        if (isPursuit) return 1.40f;
        if (arch == 5) return 4.80f; // box/flatbed truck
        if (arch == 4) return 4.50f; // city bus
        if (arch == 2) return 2.20f; // delivery van
        if (arch == 3) return 1.50f; // SUV / wagon
        if (arch == 1) return 1.25f; // sedan
        return 1.00f;                // hatchback
    }
    static float playerMass() { return 1.35f; }

    void init(const World& world, float playerStartS);
    // Steps all pooled AI vehicles, spacing, reactive horn/bypass, Y-fork exit branching,
    // Heat 1-3 pursuit AI, persistent wrecks, and unified 4-pass SAT/MTV collision resolution.
    TrafficUpdateResult updateEx(const World& world, CarState& player, float dt);
    float update(const World& world, CarState& player, float dt) {
        return updateEx(world, player, dt).impact;
    }

    // Rebuilds static world colliders near (cx, cz) from pre-reserved buffers (zero gameplay alloc).
    void rebuildStaticColliders(const World& world, float centerX, float centerZ, float centerS);
    const sim::StaticColliderRegistry& staticColliders() const { return staticCols_; }

    // Gameplay loop telemetry for HUD / radar / demo scripts
    int comboCount() const { return comboCount_; }
    float comboTimer() const { return comboTimer_; }
    float comboFlash() const { return comboFlash_; }
    float heat() const { return heat_; }
    int heatLevel() const { return (heat_ >= 2.65f) ? 3 : ((heat_ >= 2.0f) ? 2 : ((heat_ >= 1.0f) ? 1 : 0)); }
    bool pursuitEngaged() const;
    float bustedGauge() const { return bustedGauge_; }
    float evadeProgress() const { return clampf(evadeTimer_ / kEvadeDuration, 0.0f, 1.0f); }
    bool evading() const { return evadeTimer_ > 0.05f; }
    float evadeFlash() const { return evadeFlash_; }
    int lastEvadeBonus() const { return lastEvadeBonus_; }
    float bustedFlash() const { return bustedFlash_; }
    int lastTrapKmh() const { return lastTrapKmh_; }
    float trapFlashTimer() const { return trapFlashTimer_; }
    int wreckedCount() const;
    int activeBranchCars() const;
    void setHeat(float h) { heat_ = clampf(h, 0.0f, 3.0f); }
    void setBustedGauge(float b) { bustedGauge_ = clampf(b, 0.0f, 1.0f); }

    std::array<AiCar, kNumCars>& carsMutable() { return cars_; }
    const std::array<AiCar, kNumCars>& cars() const { return cars_; }
    static Vec3 paintColor(uint8_t idx);

    static constexpr float kEvadeDuration = 6.0f;

private:
    void placeCarInRow(AiCar& c, const World& world, float sDist, int8_t laneIdx,
                       uint32_t seedHash, bool allowFast);
    bool isLaneClearAhead(int selfIdx, int8_t laneIdx, float sCenter, float loopLen,
                          const CarState& player, float frontClear, float backClear) const;
    float recycleCursorS_ = 0.0f;
    uint32_t rowCounter_ = 0;
    float prevPlayerS_ = 0.0f;
    bool hasPrevPlayerS_ = false;
    int comboCount_ = 0;
    float comboTimer_ = 0.0f;
    float comboFlash_ = 0.0f;
    float heat_ = 0.0f;
    float bustedGauge_ = 0.0f;
    float evadeTimer_ = 0.0f;
    float evadeFlash_ = 0.0f;
    float bustedFlash_ = 0.0f;
    int lastEvadeBonus_ = 0;
    float trapCooldown_ = 0.0f;
    int lastTrapKmh_ = 0;
    float trapFlashTimer_ = 0.0f;
    float pursuitSpawnCooldown_ = 0.0f;
    std::array<AiCar, kNumCars> cars_{};

    // Unified static world collider registry + pre-reserved scratch buffers (zero runtime heap alloc!)
    sim::StaticColliderRegistry staticCols_{};
    float staticOriginX_ = 1e9f;
    float staticOriginZ_ = 1e9f;
    std::vector<PropInstance> tmpTrees_, tmpRocks_, tmpLamps_, tmpBuildings_, tmpGantries_, tmpBollards_;
    std::vector<PropInstance> tmpBridges_, tmpTunnels_, tmpSkylines_, tmpSpeedTraps_;
};

// Smooth fixed-timestep traffic interpolation (skips interpolation when a car wraps/recycles!)
inline void lerpTraffic(const TrafficSystem& a, const TrafficSystem& b, float t, TrafficSystem& out) {
    const auto& ca = a.cars();
    const auto& cb = b.cars();
    auto& co = out.carsMutable();
    for (int i = 0; i < TrafficSystem::kNumCars; ++i) {
        co[i] = cb[i];
        float dSq = dot(cb[i].pos - ca[i].pos, cb[i].pos - ca[i].pos);
        if (dSq < 25.0f) { // < 5m step -> continuous motion, interpolate cleanly!
            co[i].pos = lerp(ca[i].pos, cb[i].pos, t);
            co[i].yaw = wrapAngle(ca[i].yaw + wrapAngle(cb[i].yaw - ca[i].yaw) * t);
            co[i].pitchTilt = lerpf(ca[i].pitchTilt, cb[i].pitchTilt, t);
            co[i].rollTilt = lerpf(ca[i].rollTilt, cb[i].rollTilt, t);
            co[i].wheelSpin = lerpf(ca[i].wheelSpin, cb[i].wheelSpin, t);
        }
    }
}

} // namespace orr
