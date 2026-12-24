#include "game/openroad/traffic.hpp"

#include <algorithm>
#include <cmath>

namespace orr {

namespace {

// Signed shortest offset from `fromS` to `toS` on a closed loop of length `loopLen`
float signedLoopDelta(float fromS, float toS, float loopLen) {
    float d = std::fmod(toS - fromS, loopLen);
    if (d >  loopLen * 0.5f) d -= loopLen;
    if (d < -loopLen * 0.5f) d += loopLen;
    return d;
}

float laneFracFor(int8_t laneIdx) {
    if (laneIdx < 0) return -0.58f;
    if (laneIdx > 0) return  0.58f;
    return 0.0f;
}

float archetypeHornPitch(uint8_t arch, uint8_t colorIdx) {
    float var = (static_cast<float>(colorIdx & 3u) - 1.5f) * 0.04f;
    if (arch == 5) return 0.76f + var; // deep semi-truck air horn
    if (arch == 4) return 0.84f + var; // city bus dual horn
    if (arch == 2 || arch == 3) return 0.94f + var; // van / SUV
    return 1.06f + var;                // hatch / sedan
}

sim::ObbCollider makeVehicleObb(float x, float z, float yBot, float yTop, float yaw,
                                float halfW, float halfL, float mass, int16_t entityIdx) {
    sim::ObbCollider c;
    c.x = x;
    c.z = z;
    c.yBot = yBot;
    c.yTop = yTop;
    c.yaw = yaw;
    c.halfW = halfW;
    c.halfL = halfL;
    c.mass = mass;
    c.kind = sim::ColliderKind::Vehicle;
    c.entityIdx = entityIdx;
    return c;
}

sim::ObbCollider makeStaticLocalBox(const Vec3& origin, float yaw, float localX, float localZ,
                                    float yBot, float yTop, float halfW, float halfL,
                                    sim::ColliderKind kind) {
    const float sy = std::sin(yaw), cy = std::cos(yaw);
    sim::ObbCollider c;
    c.x = origin.x + localX * cy + localZ * sy;
    c.z = origin.z - localX * sy + localZ * cy;
    c.yBot = origin.y + yBot;
    c.yTop = origin.y + yTop;
    c.yaw = yaw;
    c.halfW = halfW;
    c.halfL = halfL;
    c.mass = 0.0f;
    c.kind = kind;
    c.entityIdx = -1;
    return c;
}

} // namespace

Vec3 TrafficSystem::paintColor(uint8_t idx) {
    static constexpr Vec3 kPalette[9] = {
        {0.18f, 0.48f, 0.96f}, // 0: Cobalt Blue
        {0.96f, 0.78f, 0.14f}, // 1: Racing Yellow
        {0.16f, 0.80f, 0.44f}, // 2: Emerald GT
        {0.88f, 0.90f, 0.94f}, // 3: Pearl Silver
        {0.98f, 0.42f, 0.12f}, // 4: Sunset Orange
        {0.68f, 0.24f, 0.92f}, // 5: Midnight Violet
        {0.14f, 0.84f, 0.86f}, // 6: Cyan Turbo
        {0.95f, 0.22f, 0.56f}, // 7: Corsa Magenta
        {0.04f, 0.06f, 0.13f}, // 8: Interceptor Stealth Navy/Obsidian
    };
    return (idx == 8) ? kPalette[8] : kPalette[idx & 7u];
}

bool TrafficSystem::pursuitEngaged() const {
    for (int i = kPursuitStartIdx; i < kNumCars; ++i) {
        if (cars_[i].activePursuit && !cars_[i].knocked) return true;
    }
    return false;
}

int TrafficSystem::wreckedCount() const {
    int n = 0;
    for (const auto& c : cars_) {
        if (c.state == AiState::Wrecked) ++n;
    }
    return n;
}

void TrafficSystem::rebuildStaticColliders(const World& world, float centerX, float centerZ, float centerS) {
    staticCols_.clear();
    staticOriginX_ = centerX;
    staticOriginZ_ = centerZ;

    const float loopLen = world.roadTotalLength();
    constexpr float kCullR2 = 135.0f * 135.0f;

    // 1. Local highway guardrail segments along curves (matches visual W-beam barriers!)
    if (loopLen > 120.0f) {
        for (float d = -70.0f; d <= 126.0f; d += 14.0f) {
            float s0 = std::fmod(centerS + d + loopLen * 4.0f, loopLen);
            RoadSample sPrev = world.sampleAtDistance(s0 - 18.0f);
            RoadSample sMid  = world.sampleAtDistance(s0);
            RoadSample sNext = world.sampleAtDistance(s0 + 18.0f);
            float curve = std::abs(wrapAngle(std::atan2(sNext.tangent.x, sNext.tangent.z) -
                                             std::atan2(sPrev.tangent.x, sPrev.tangent.z)));
            if (curve > 0.16f) {
                float yaw = std::atan2(sMid.tangent.x, sMid.tangent.z);
                float off = sMid.halfWidth + 2.05f;
                for (int bs = -1; bs <= 1; bs += 2) {
                    Vec3 p = sMid.pos + sMid.right * (static_cast<float>(bs) * off);
                    staticCols_.push(makeStaticLocalBox(p, yaw, 0.0f, 0.0f, -0.5f, 1.35f,
                                                        0.35f, 7.6f, sim::ColliderKind::Guardrail));
                }
            }
        }
    }

    // 2. Deterministic props from current chunk + 4 cardinal neighbors (3x3 limited to nearby <=135m!)
    const int32_t baseCx = World::worldToChunk(centerX);
    const int32_t baseCz = World::worldToChunk(centerZ);
    auto nearPt = [&](const Vec3& p) -> bool {
        float dx = p.x - centerX, dz = p.z - centerZ;
        return (dx * dx + dz * dz) <= kCullR2;
    };

    for (int32_t dz = -1; dz <= 1; ++dz) {
        for (int32_t dx = -1; dx <= 1; ++dx) {
            world.generateChunkProps(baseCx + dx, baseCz + dz,
                                     tmpTrees_, tmpRocks_, tmpLamps_,
                                     &tmpBuildings_, &tmpGantries_, &tmpBollards_,
                                     &tmpBridges_, &tmpTunnels_, &tmpSkylines_, &tmpSpeedTraps_);

            // Rocks / Boulders (buildRock radii: ~1.30m * scale)
            for (const auto& pr : tmpRocks_) {
                if (!nearPt(pr.pos)) continue;
                float r = 1.28f * pr.scale;
                staticCols_.pushCylinder(pr.pos.x, pr.pos.z, pr.pos.y - 1.25f, pr.pos.y + 1.66f * pr.scale,
                                         r, sim::ColliderKind::Rock);
            }
            // Streetlamp poles (footing radius 0.28m)
            for (const auto& pr : tmpLamps_) {
                if (!nearPt(pr.pos)) continue;
                staticCols_.pushCylinder(pr.pos.x, pr.pos.z, pr.pos.y - 0.3f, pr.pos.y + 7.2f,
                                         0.28f, sim::ColliderKind::Pole);
            }
            // Roadside delineator bollards (slim 0.16m cylinder within 75m)
            for (const auto& pr : tmpBollards_) {
                float bdx = pr.pos.x - centerX, bdz = pr.pos.z - centerZ;
                if (bdx * bdx + bdz * bdz > 75.0f * 75.0f) continue;
                staticCols_.pushCylinder(pr.pos.x, pr.pos.z, pr.pos.y - 0.1f, pr.pos.y + 0.92f,
                                         0.16f, sim::ColliderKind::Bollard);
            }
            // Building foundation plinths (6.6m x 6.6m * scale)
            for (const auto& pr : tmpBuildings_) {
                if (!nearPt(pr.pos)) continue;
                staticCols_.push(makeStaticLocalBox(pr.pos, pr.yaw, 0.0f, 0.0f,
                                                    -6.0f, 18.0f * pr.scale,
                                                    6.4f * pr.scale, 6.4f * pr.scale,
                                                    sim::ColliderKind::Building));
            }
            // Overhead gantry double-column stanchions (±12.2m * scale)
            for (const auto& pr : tmpGantries_) {
                if (!nearPt(pr.pos)) continue;
                for (int side = -1; side <= 1; side += 2) {
                    staticCols_.push(makeStaticLocalBox(pr.pos, pr.yaw,
                                                        static_cast<float>(side) * 12.2f * pr.scale, 0.0f,
                                                        -0.5f, 8.2f * pr.scale,
                                                        0.62f * pr.scale, 0.88f * pr.scale,
                                                        sim::ColliderKind::Gantry));
                }
            }
            // Suspension bridge concrete pier footings (±12.6m * scale)
            for (const auto& pr : tmpBridges_) {
                if (!nearPt(pr.pos)) continue;
                for (int side = -1; side <= 1; side += 2) {
                    staticCols_.push(makeStaticLocalBox(pr.pos, pr.yaw,
                                                        static_cast<float>(side) * 12.6f * pr.scale, 0.0f,
                                                        -4.0f, 43.0f * pr.scale,
                                                        2.4f * pr.scale, 3.2f * pr.scale,
                                                        sim::ColliderKind::Bridge));
                }
            }
            // Highway tunnel side concrete walls (±10.6m * scale)
            for (const auto& pr : tmpTunnels_) {
                if (!nearPt(pr.pos)) continue;
                for (int side = -1; side <= 1; side += 2) {
                    staticCols_.push(makeStaticLocalBox(pr.pos, pr.yaw,
                                                        static_cast<float>(side) * 10.6f * pr.scale, 0.0f,
                                                        -1.0f, 8.0f * pr.scale,
                                                        0.95f * pr.scale, 7.6f * pr.scale,
                                                        sim::ColliderKind::Guardrail));
                }
            }
        }
    }
}

void TrafficSystem::placeCarInRow(AiCar& c, const World& world, float sDist, int8_t laneIdx,
                                  uint32_t seedHash, bool allowFast) {
    const float loopLen = world.roadTotalLength();
    float sNorm = std::fmod(sDist, loopLen);
    if (sNorm < 0.0f) sNorm += loopLen;

    RoadSample rs = world.sampleAtDistance(sNorm);
    float u0 = hashToUnit(seedHash * 747796405u + 2891336453u);
    float u1 = hashToUnit(seedHash * 1664525u + 1013904223u);
    float u2 = hashToUnit(seedHash * 2246822519u + 3266489917u);

    c.s = sNorm;
    c.laneIdx = laneIdx;
    // Outer lanes carry slow heavy vehicles (Van/Bus/Flatbed Truck, 52-70 km/h);
    // inner lane carries slightly faster passenger cars (Hatch/Sedan/SUV, 72-92 km/h)
    bool outer = (laneIdx != 0);
    if (outer) {
        if (u0 < 0.34f)      c.archetype = 2; // Delivery Van
        else if (u0 < 0.62f) c.archetype = 4; // City Transit Bus
        else if (u0 < 0.88f) c.archetype = 5; // Articulated Flatbed Semi Truck
        else                 c.archetype = 3; // SUV
        c.targetSpeed = (c.archetype >= 4) ? (14.6f + u1 * 2.8f) : (16.4f + u1 * 2.8f);
    } else {
        if (u0 < 0.36f)      c.archetype = 1; // Classic Sedan
        else if (u0 < 0.70f) c.archetype = 0; // Compact Hatchback
        else                 c.archetype = 3; // SUV
        c.targetSpeed = allowFast ? (20.0f + u1 * 5.5f) : (18.8f + u1 * 3.8f);
    }

    c.speed = c.targetSpeed;
    c.colorIdx = static_cast<uint8_t>(seedHash & 7u);
    c.laneOffset = laneFracFor(laneIdx) * rs.halfWidth + (u2 - 0.5f) * 0.32f;
    c.laneOffset = clampf(c.laneOffset, -rs.halfWidth + 1.45f, rs.halfWidth - 1.45f);

    float absOff = std::abs(c.laneOffset);
    float crown = 0.04f + (1.0f - clampf(absOff / std::max(rs.halfWidth, 1.0f), 0.0f, 1.0f)) * 0.06f;
    c.pos = rs.pos + rs.right * c.laneOffset;
    c.pos.y = rs.pos.y + crown;
    c.yaw = std::atan2(rs.tangent.x, rs.tangent.z);
    c.rollTilt = 0.0f;
    c.pitchTilt = -std::asin(clampf(rs.tangent.y, -0.45f, 0.45f));
    c.braking = false;
    c.state = AiState::Normal;
    c.blockTimer = 0.0f;
    c.hornCooldown = 0.0f;
    c.blinkerDir = 0;
    c.knocked = false;
    c.bumperLost = false;
    c.pendingBumperDrop = false;
    c.knockTimer = 0.0f;
    c.yawVel = 0.0f;
    c.crumpleRoll = 0.0f;
    c.crumplePitch = 0.0f;
    c.headlightDim = 1.0f;
    c.hazardPhase = u2 * kTwoPi;
    c.knockVel = {0.0f, 0.0f, 0.0f};
    c.nearMissCooldown = 0.0f;
    c.activePursuit = false;
    c.pursuitState = PursuitState::Inactive;
    c.pursuitTimer = 0.0f;
    c.pitCooldown = 0.0f;
    c.stunTimer = 0.0f;
}

bool TrafficSystem::isLaneClearAhead(int selfIdx, int8_t laneIdx, float sCenter, float loopLen,
                                     const CarState& player, float frontClear, float backClear) const {
    float pds = signedLoopDelta(sCenter, player.roadDistance, loopLen);
    if (pds > -backClear && pds < frontClear) {
        // Approximate player lane via lateral comparison against own position + offset
        float dx = player.pos.x - cars_[selfIdx].pos.x;
        float dz = player.pos.z - cars_[selfIdx].pos.z;
        float rightX = std::cos(cars_[selfIdx].yaw);
        float rightZ = -std::sin(cars_[selfIdx].yaw);
        float pRelRight = dx * rightX + dz * rightZ;
        float laneDelta = static_cast<float>(laneIdx - cars_[selfIdx].laneIdx) * 4.2f;
        if (std::abs(pRelRight - laneDelta) < 2.6f) return false;
    }
    for (int j = 0; j < kNumCars; ++j) {
        if (j == selfIdx) continue;
        const AiCar& o = cars_[j];
        if (o.isPursuit && !o.activePursuit) continue;
        if (o.laneIdx != laneIdx && !o.knocked) continue;
        float ds = signedLoopDelta(sCenter, o.s, loopLen);
        float minF = archetypeHalfLength(cars_[selfIdx].archetype) + archetypeHalfLength(o.archetype) + frontClear;
        float minB = archetypeHalfLength(cars_[selfIdx].archetype) + archetypeHalfLength(o.archetype) + backClear;
        if (ds > -minB && ds < minF) {
            if (o.knocked) {
                float dx = o.pos.x - cars_[selfIdx].pos.x;
                float dz = o.pos.z - cars_[selfIdx].pos.z;
                if (dx * dx + dz * dz < (minF + 2.0f) * (minF + 2.0f)) return false;
            } else {
                return false;
            }
        }
    }
    return true;
}

void TrafficSystem::init(const World& world, float playerStartS) {
    const float loopLen = world.roadTotalLength();
    if (loopLen < 100.0f) return;

    // Pre-reserve scratch buffers once at startup so static collider refresh does ZERO runtime heap alloc
    tmpTrees_.reserve(128);
    tmpRocks_.reserve(128);
    tmpLamps_.reserve(48);
    tmpBuildings_.reserve(48);
    tmpGantries_.reserve(24);
    tmpBollards_.reserve(160);
    tmpBridges_.reserve(16);
    tmpTunnels_.reserve(24);
    tmpSkylines_.reserve(16);
    tmpSpeedTraps_.reserve(16);

    rowCounter_ = 0;
    comboCount_ = 0;
    comboTimer_ = 0.0f;
    comboFlash_ = 0.0f;
    heat_ = 0.0f;
    bustedGauge_ = 0.0f;
    evadeTimer_ = 0.0f;
    evadeFlash_ = 0.0f;
    bustedFlash_ = 0.0f;
    lastEvadeBonus_ = 0;
    trapCooldown_ = 0.0f;
    lastTrapKmh_ = 0;
    trapFlashTimer_ = 0.0f;
    pursuitSpawnCooldown_ = 0.0f;
    prevPlayerS_ = playerStartS;
    hasPrevPlayerS_ = true;
    staticOriginX_ = 1e9f;
    staticOriginZ_ = 1e9f;

    // Build dense staggered 3-lane clusters ahead of player with a GUARANTEED open lane per row!
    int carIdx = 0;
    float sCursor = playerStartS + 20.0f;

    while (carIdx < kNumCars) {
        uint32_t rh = hashU32(rowCounter_ * 2654435761u + 0x9E3779B9u);
        int openSlot = static_cast<int>(rh % 3u); // 0 -> lane -1, 1 -> lane 0, 2 -> lane +1 ALWAYS OPEN!
        int8_t lanes[3] = { -1, 0, 1 };

        int remaining = kNumCars - carIdx;
        int wantInRow = ((rowCounter_ % 4u) == 2u) ? 1 : 2;
        if (wantInRow > remaining) wantInRow = remaining;

        int placed = 0;
        for (int k = 0; k < 3 && placed < wantInRow; ++k) {
            int slot = (openSlot + 1 + ((k + static_cast<int>(rh >> 3)) % 2)) % 3;
            if (slot == openSlot) continue;
            float stagger = (placed == 1) ? (3.5f + hashToUnit(rh ^ 0x51A7u) * 5.0f) : 0.0f;
            placeCarInRow(cars_[carIdx], world, sCursor + stagger, lanes[slot],
                          rh + static_cast<uint32_t>(carIdx * 13u + 7u), true);
            cars_[carIdx].isPursuit = (carIdx >= kPursuitStartIdx);
            cars_[carIdx].activePursuit = false;
            cars_[carIdx].pursuitState = PursuitState::Inactive;
            ++carIdx;
            ++placed;
        }
        sCursor += 23.0f + hashToUnit(rh ^ 0xC0DEu) * 10.0f;
        ++rowCounter_;
    }

    // Ensure all 6 silhouettes are guaranteed to be represented in the initial pool
    bool seenArch[6]{};
    for (int i = 0; i < kPursuitStartIdx; ++i) {
        if (cars_[i].archetype < 6) seenArch[cars_[i].archetype] = true;
    }
    for (int a = 0; a < 6; ++a) {
        if (!seenArch[a]) {
            cars_[a].archetype = static_cast<uint8_t>(a);
        }
    }

    recycleCursorS_ = sCursor;
    RoadSample startRs = world.sampleAtDistance(playerStartS);
    rebuildStaticColliders(world, startRs.pos.x, startRs.pos.z, playerStartS);
}

TrafficUpdateResult TrafficSystem::updateEx(const World& world, CarState& player, float dt) {
    TrafficUpdateResult res{};
    const float loopLen = world.roadTotalLength();
    if (loopLen < 100.0f || dt <= 0.0f) return res;

    // 0. Timers for Near-Miss Combo, Speed Trap popup & Evade/Busted flashes
    if (comboTimer_ > 0.0f) {
        comboTimer_ -= dt;
        if (comboTimer_ <= 0.0f) {
            comboTimer_ = 0.0f;
            comboCount_ = 0;
        }
    }
    if (comboFlash_ > 0.0f) comboFlash_ = std::max(0.0f, comboFlash_ - dt * 2.2f);
    if (trapCooldown_ > 0.0f) trapCooldown_ = std::max(0.0f, trapCooldown_ - dt);
    if (trapFlashTimer_ > 0.0f) trapFlashTimer_ = std::max(0.0f, trapFlashTimer_ - dt);
    if (pursuitSpawnCooldown_ > 0.0f) pursuitSpawnCooldown_ = std::max(0.0f, pursuitSpawnCooldown_ - dt);
    if (evadeFlash_ > 0.0f) evadeFlash_ = std::max(0.0f, evadeFlash_ - dt);
    if (bustedFlash_ > 0.0f) bustedFlash_ = std::max(0.0f, bustedFlash_ - dt);

    // Refresh static world colliders lazily when player travels > 24 m (pre-reserved scratch -> zero alloc!)
    {
        float sdx = player.pos.x - staticOriginX_;
        float sdz = player.pos.z - staticOriginZ_;
        if (sdx * sdx + sdz * sdz > 24.0f * 24.0f) {
            rebuildStaticColliders(world, player.pos.x, player.pos.z, player.roadDistance);
        }
    }

    const float playerSpeedMps = std::sqrt(player.vel.x * player.vel.x + player.vel.z * player.vel.z);
    const float playerKmh = playerSpeedMps * 3.6f;

    // Check crossing any seeded straightaway radar speed trap gate!
    if (hasPrevPlayerS_ && trapCooldown_ <= 0.0f && playerKmh > 60.0f) {
        for (const auto& trap : world.speedTraps()) {
            float dPrev = signedLoopDelta(trap.s, prevPlayerS_, loopLen);
            float dCurr = signedLoopDelta(trap.s, player.roadDistance, loopLen);
            if (dPrev <= 0.0f && dCurr >= 0.0f && std::abs(dCurr - dPrev) < 60.0f) {
                lastTrapKmh_ = static_cast<int>(std::round(playerKmh));
                trapFlashTimer_ = 3.0f;
                trapCooldown_ = 3.0f;
                res.trapBeep = true;
                res.trapKmh = lastTrapKmh_;
                heat_ = clampf(heat_ + ((playerKmh >= 160.0f) ? 1.05f : 0.65f), 0.0f, 3.0f);
                evadeTimer_ = 0.0f;
                break;
            }
        }
    }
    prevPlayerS_ = player.roadDistance;
    hasPrevPlayerS_ = true;

    // Count active pursuit cruisers and compute nearest cruiser distance/closing speed for siren, BUSTED & EVADE
    int activeCruisers = 0;
    int closeCruisers = 0;
    float minCruiserDist = 1e9f;
    float bestClosingSpd = 0.0f;
    for (int i = kPursuitStartIdx; i < kNumCars; ++i) {
        const AiCar& p = cars_[i];
        if (!p.activePursuit) continue;
        ++activeCruisers;
        if (p.pursuitState == PursuitState::Stunned || p.knocked) continue;
        Vec3 diff = p.pos - player.pos;
        float dist = std::sqrt(diff.x * diff.x + diff.z * diff.z);
        if (dist < 14.0f) ++closeCruisers;
        if (dist < minCruiserDist) {
            minCruiserDist = dist;
            if (dist > 0.5f) {
                float pvx = std::sin(p.yaw) * p.speed;
                float pvz = std::cos(p.yaw) * p.speed;
                float rvx = player.vel.x - pvx;
                float rvz = player.vel.z - pvz;
                bestClosingSpd = (rvx * diff.x + rvz * diff.z) / dist;
            }
        }
    }

    // Distance-attenuated Doppler dual-tone police siren
    if (activeCruisers > 0 && minCruiserDist < 165.0f) {
        res.sirenGain = clampf(1.0f - minCruiserDist / 165.0f, 0.0f, 1.0f);
        res.sirenDoppler = clampf(1.0f + bestClosingSpd / 135.0f, 0.84f, 1.18f);
    }

    // BUSTED gauge: fills when slowed < 25 km/h (6.94 m/s) with an active cruiser close; drains immediately on escape!
    if (closeCruisers > 0 && playerKmh < 25.0f) {
        float fillRate = (closeCruisers >= 2) ? 0.46f : 0.30f;
        bustedGauge_ = clampf(bustedGauge_ + fillRate * dt, 0.0f, 1.0f);
        if (bustedGauge_ >= 1.0f) {
            res.bustedTriggered = true;
            bustedFlash_ = 2.8f;
            bustedGauge_ = 0.0f;
            heat_ = 0.0f;
            evadeTimer_ = 0.0f;
            for (int i = kPursuitStartIdx; i < kNumCars; ++i) {
                cars_[i].activePursuit = false;
                cars_[i].pursuitState = PursuitState::Inactive;
            }
            activeCruisers = 0;
        }
    } else {
        bustedGauge_ = std::max(0.0f, bustedGauge_ - 0.58f * dt);
    }

    // COOLDOWN / EVADE timer: breaking beyond 180 m from all active interceptors starts evade countdown!
    if (activeCruisers > 0) {
        if (minCruiserDist > 180.0f) {
            evadeTimer_ += dt;
            if (evadeTimer_ >= kEvadeDuration) {
                int lvl = std::max(1, heatLevel());
                lastEvadeBonus_ = 500 * lvl;
                res.evadeSuccess = true;
                res.evadeBonus = lastEvadeBonus_;
                evadeFlash_ = 3.2f;
                evadeTimer_ = 0.0f;
                heat_ = 0.0f;
                bustedGauge_ = 0.0f;
                for (int i = kPursuitStartIdx; i < kNumCars; ++i) {
                    cars_[i].activePursuit = false;
                    cars_[i].pursuitState = PursuitState::Inactive;
                    cars_[i].colorIdx = static_cast<uint8_t>(i & 7u);
                }
            }
        } else {
            evadeTimer_ = std::max(0.0f, evadeTimer_ - dt * 2.0f);
        }
    } else {
        evadeTimer_ = 0.0f;
        // Gentle heat decay when no cruisers engaged
        float coolRate = (playerKmh > 175.0f) ? 0.14f : 0.055f;
        heat_ = std::max(0.0f, heat_ - coolRate * dt);
    }

    // Engage pooled pursuit interceptors (slots 42..43) matching Heat 1 / 2 / 3!
    if (heat_ >= 1.0f && pursuitSpawnCooldown_ <= 0.0f) {
        int wantActive = (heat_ >= 2.0f) ? 2 : 1;
        int curActive = 0;
        for (int i = kPursuitStartIdx; i < kNumCars; ++i) {
            if (cars_[i].activePursuit && !cars_[i].knocked) ++curActive;
        }
        if (curActive < wantActive) {
            for (int i = kPursuitStartIdx; i < kNumCars; ++i) {
                AiCar& p = cars_[i];
                if (p.activePursuit) continue;
                // Keep trailing cruiser slightly further back (-24..-34 m) so it clears bottom-right HUD!
                float spawnBack = (i == kPursuitStartIdx) ? -22.0f : -36.0f;
                int8_t pLane = (i == kPursuitStartIdx) ? static_cast<int8_t>(1) : static_cast<int8_t>(-1);
                placeCarInRow(p, world, player.roadDistance + spawnBack, pLane,
                              rowCounter_ * 7919u + static_cast<uint32_t>(i * 31u), true);
                p.isPursuit = true;
                p.activePursuit = true;
                p.pursuitState = PursuitState::Chase;
                p.pursuitTimer = 0.0f;
                p.pitCooldown = 1.6f;
                p.stunTimer = 0.0f;
                p.archetype = 1; // sleek pursuit sedan
                p.colorIdx = 8;  // obsidian stealth body
                p.targetSpeed = std::max(38.0f, playerSpeedMps + 8.0f);
                p.speed = std::max(26.0f, playerSpeedMps * 0.90f);
                pursuitSpawnCooldown_ = 3.6f;
                break;
            }
        }
    }

    // Keep recycle cursor comfortably ahead of the player beyond fog range
    float cursorDelta = signedLoopDelta(player.roadDistance, recycleCursorS_, loopLen);
    if (cursorDelta < 640.0f) {
        recycleCursorS_ = std::fmod(player.roadDistance + 720.0f + loopLen, loopLen);
    }

    // 1. Step each AI vehicle (Persistent Wreck, Heat 1-3 Pursuit State Machine, Y-fork Branch, or Normal/Reactive)
    for (int i = 0; i < kNumCars; ++i) {
        AiCar& c = cars_[i];
        c.hazardPhase += dt;
        if (c.nearMissCooldown > 0.0f) c.nearMissCooldown = std::max(0.0f, c.nearMissCooldown - dt);
        if (c.hornCooldown > 0.0f)     c.hornCooldown     = std::max(0.0f, c.hornCooldown - dt);
        if (c.pitCooldown > 0.0f)      c.pitCooldown      = std::max(0.0f, c.pitCooldown - dt);

        if (c.isPursuit && c.activePursuit && c.pursuitState == PursuitState::Stunned) {
            // STUNNED / RECOVER: spins out cleanly after a slam, then rejoins Chase after ~2.8 s!
            c.stunTimer -= dt;
            c.pos.x += c.knockVel.x * dt;
            c.pos.z += c.knockVel.z * dt;
            c.yaw = wrapAngle(c.yaw + c.yawVel * dt);
            c.knockVel.x *= std::exp(-2.1f * dt);
            c.knockVel.z *= std::exp(-2.1f * dt);
            c.yawVel *= std::exp(-2.8f * dt);
            c.speed = std::sqrt(c.knockVel.x * c.knockVel.x + c.knockVel.z * c.knockVel.z);
            c.wheelSpin += c.speed * dt / 0.35f;
            c.braking = true;
            float flick = std::sin(c.hazardPhase * 28.0f + static_cast<float>(i) * 2.1f);
            c.headlightDim = (flick > 0.3f) ? 0.65f : 0.14f;

            RoadQuery rq = world.queryRoad(c.pos.x, c.pos.z);
            if (rq.valid) {
                c.s = rq.s;
                c.laneOffset = clampf(rq.signedOffset, -rq.halfWidth + 1.3f, rq.halfWidth - 1.3f);
                c.pos.y = (rq.dist <= rq.halfWidth + 1.35f) ? (rq.roadY + 0.06f) : (world.terrainHeight(c.pos.x, c.pos.z) + 0.04f);
            }
            c.rollTilt = lerpf(c.rollTilt, clampf(c.yawVel * 0.05f, -0.18f, 0.18f), clampf(dt * 8.0f, 0.0f, 1.0f));
            if (c.stunTimer <= 0.0f) {
                c.pursuitState = PursuitState::Chase;
                c.knocked = false;
                c.headlightDim = 1.0f;
                c.yawVel = 0.0f;
                c.crumpleRoll = 0.0f;
                c.crumplePitch = 0.0f;
                c.speed = std::max(c.speed, 16.0f);
                c.pitCooldown = 2.0f;
            }
        } else if (c.knocked || c.state == AiState::Wrecked) {
            // PERSISTENT WRECKED/DISABLED STATE: NEVER resets back onto lane rails until recycled off-horizon!
            c.state = AiState::Wrecked;
            c.knocked = true;
            c.activePursuit = false;
            c.pursuitState = PursuitState::Inactive;
            c.pos.x += c.knockVel.x * dt;
            c.pos.z += c.knockVel.z * dt;
            c.yaw = wrapAngle(c.yaw + c.yawVel * dt);

            float drag = std::exp(-2.3f * dt);
            c.knockVel.x *= drag;
            c.knockVel.z *= drag;
            c.yawVel *= std::exp(-2.6f * dt);
            if (std::abs(c.knockVel.x) + std::abs(c.knockVel.z) < 0.08f) {
                c.knockVel = {0.0f, 0.0f, 0.0f};
            }
            if (std::abs(c.yawVel) < 0.02f) c.yawVel = 0.0f;
            c.braking = false;
            c.speed = std::sqrt(c.knockVel.x * c.knockVel.x + c.knockVel.z * c.knockVel.z);
            c.wheelSpin += c.speed * dt / 0.35f;

            // Flicker damaged headlights dimly while amber hazards pulse
            float flick = std::sin(c.hazardPhase * 31.0f + static_cast<float>(i) * 2.1f);
            c.headlightDim = (flick > 0.55f) ? 0.38f : 0.08f;

            RoadQuery rq = world.queryRoad(c.pos.x, c.pos.z);
            if (rq.valid && rq.dist <= rq.halfWidth + 1.35f) {
                float absOff = std::abs(rq.signedOffset);
                float crown = 0.04f + (1.0f - clampf(absOff / std::max(rq.halfWidth, 1.0f), 0.0f, 1.0f)) * 0.06f;
                c.pos.y = rq.roadY + crown;
                c.s = rq.s;
                c.laneOffset = clampf(rq.signedOffset, -rq.halfWidth + 1.2f, rq.halfWidth - 1.2f);
            } else {
                c.pos.y = world.terrainHeight(c.pos.x, c.pos.z) + 0.04f;
                if (rq.valid) c.s = rq.s;
            }
            float targetRoll  = clampf(c.yawVel * 0.045f + c.crumpleRoll, -0.22f, 0.22f);
            float targetPitch = clampf(c.crumplePitch, -0.14f, 0.14f);
            c.rollTilt = lerpf(c.rollTilt, targetRoll, clampf(dt * 8.0f, 0.0f, 1.0f));
            c.pitchTilt = lerpf(c.pitchTilt, targetPitch, clampf(dt * 6.0f, 0.0f, 1.0f));
        } else if (c.isPursuit && c.activePursuit) {
            // Heat 1-3 Pursuit AI State Machine: CHASE -> FLANK -> RAM/PIT!
            c.pursuitTimer += dt;
            const int hLvl = std::max(1, heatLevel());
            const bool isLead = (i == kPursuitStartIdx);
            float relP = signedLoopDelta(c.s, player.roadDistance, loopLen); // + = player ahead
            RoadQuery pRq = world.queryRoad(player.pos.x, player.pos.z);
            float pLat = pRq.valid ? pRq.signedOffset : 0.0f;

            // Transition rules between Chase, Flank, and RamPit
            if (relP > 20.0f || relP < -18.0f) {
                c.pursuitState = PursuitState::Chase;
            } else if (hLvl >= 3 && c.pitCooldown <= 0.0f && relP >= -3.5f && relP <= 5.5f) {
                c.pursuitState = PursuitState::RamPit;
                c.pursuitTimer = 0.0f;
            } else if (c.pursuitState == PursuitState::RamPit && c.pursuitTimer > 0.75f) {
                c.pursuitState = PursuitState::Flank;
                c.pitCooldown = 2.8f;
            } else if (c.pursuitState == PursuitState::Chase && std::abs(relP) <= 18.0f) {
                c.pursuitState = PursuitState::Flank;
            }

            // Desired target longitudinal gap: keep trailing Heat-1/2 cruiser back clear of bottom-right HUD!
            float targetGap = isLead ? ((hLvl >= 3) ? 1.5f : 12.5f) : 3.0f; // meters behind player
            float maxPursuitSpd = (hLvl >= 3) ? 74.0f : ((hLvl == 2) ? 66.0f : 58.0f);
            float catchAccel = (hLvl >= 3) ? 19.5f : 14.5f;
            float gapErr = relP - targetGap; // >0 = too far back, speed up!
            float desiredSpd = clampf(playerSpeedMps + clampf(gapErr * 0.42f, -12.0f, 18.0f), 12.0f, maxPursuitSpd);
            // If player is nearly stopped & pinned, match low speed closely so BUSTED gauge engages
            if (playerSpeedMps < 5.0f && std::abs(relP) < 12.0f) {
                desiredSpd = clampf(gapErr * 0.9f, 0.0f, 8.0f);
            }

            c.braking = (desiredSpd < c.speed - 2.8f);
            float accel = c.braking ? -20.0f : catchAccel;
            c.speed = clampf(c.speed + accel * dt, 0.0f, maxPursuitSpd);
            if (std::abs(c.speed - desiredSpd) < 0.7f) c.speed = desiredSpd;

            c.s = std::fmod(c.s + c.speed * dt, loopLen);
            RoadSample rs = world.sampleAtDistance(c.s);

            float sideBias = isLead ? -3.1f : 3.1f; // flank left & right lanes
            float latRate = (hLvl >= 3) ? 5.8f : 4.2f;
            if (c.pursuitState == PursuitState::Chase) {
                sideBias = isLead ? 2.4f : -2.6f;
            } else if (c.pursuitState == PursuitState::Flank) {
                sideBias = isLead ? (pLat > 0.0f ? -3.2f : 3.2f) : (pLat > 0.0f ? 3.2f : -3.2f);
            } else if (c.pursuitState == PursuitState::RamPit) {
                // Short aggressive lateral nudge aimed right at player's rear quarter!
                sideBias = (pLat > c.laneOffset ? 0.5f : -0.5f);
                latRate = 7.4f;
            }

            float wantLat = clampf(pLat + sideBias, -rs.halfWidth + 1.4f, rs.halfWidth - 1.4f);
            c.laneOffset = lerpf(c.laneOffset, wantLat, clampf(dt * latRate, 0.0f, 1.0f));
            c.blinkerDir = 0;
            c.headlightDim = 1.0f;
            c.state = AiState::Normal;

            float crown = 0.04f + (1.0f - clampf(std::abs(c.laneOffset) / std::max(rs.halfWidth, 1.0f), 0.0f, 1.0f)) * 0.06f;
            Vec3 targetPos = rs.pos + rs.right * c.laneOffset;
            targetPos.y = rs.pos.y + crown;
            c.pos = lerp(c.pos, targetPos, clampf(dt * 14.0f, 0.0f, 1.0f));

            float targetYaw = std::atan2(rs.tangent.x, rs.tangent.z);
            float yawDiff = wrapAngle(targetYaw - c.yaw);
            c.yaw = wrapAngle(c.yaw + yawDiff * clampf(dt * 12.0f, 0.0f, 1.0f));
            c.pitchTilt = lerpf(c.pitchTilt, -std::asin(clampf(rs.tangent.y, -0.45f, 0.45f)), clampf(dt * 10.0f, 0.0f, 1.0f));
            c.rollTilt = lerpf(c.rollTilt, clampf((wantLat - c.laneOffset) * 0.045f, -0.15f, 0.15f), clampf(dt * 9.0f, 0.0f, 1.0f));
            c.wheelSpin += c.speed * dt / 0.35f;
        } else if (c.branchIdx >= 0 && c.branchIdx < static_cast<int>(world.branches().size())) {
            // Cruising along a real drivable Y-fork bypass loop with exit/merge blinker signals!
            const auto& br = world.branches()[c.branchIdx];
            RoadSample bsNow = world.sampleBranchAtDistance(c.branchIdx, c.branchS);
            RoadSample bsAhead = world.sampleBranchAtDistance(c.branchIdx, c.branchS + 28.0f);
            float turnAngle = std::abs(wrapAngle(
                std::atan2(bsAhead.tangent.x, bsAhead.tangent.z) -
                std::atan2(bsNow.tangent.x, bsNow.tangent.z)));
            float desiredSpd = std::min(c.targetSpeed, 21.5f) * (1.0f - clampf(turnAngle * 1.15f, 0.0f, 0.30f));

            // Simple same-branch longitudinal spacing so exiting cars never overlap
            float selfHL = archetypeHalfLength(c.archetype);
            for (int j = 0; j < kNumCars; ++j) {
                if (j == i) continue;
                const AiCar& o = cars_[j];
                if (o.branchIdx != c.branchIdx) continue;
                float ds = o.branchS - c.branchS;
                if (ds > 0.5f && ds < 30.0f) {
                    float gap = ds - (selfHL + archetypeHalfLength(o.archetype));
                    if (gap < 10.0f) desiredSpd = std::min(desiredSpd, o.knocked ? 0.0f : o.speed * 0.9f);
                }
            }

            c.braking = (desiredSpd < c.speed - 1.2f);
            if (desiredSpd > c.speed) c.speed = std::min(desiredSpd, c.speed + 5.0f * dt);
            else                      c.speed = std::max(desiredSpd, c.speed - 14.0f * dt);
            c.speed = clampf(c.speed, 0.0f, 24.0f);
            c.headlightDim = 1.0f;
            c.state = AiState::Normal;

            // Blink outward during exit entry and inward when merging back onto the main highway!
            if (c.branchS < 50.0f)                          c.blinkerDir = (br.side > 0.0f) ? -1 : 1;
            else if (c.branchS > br.totalLength - 55.0f)    c.blinkerDir = (br.side > 0.0f) ?  1 : -1;
            else                                            c.blinkerDir = 0;

            c.branchS += c.speed * dt;
            if (c.branchS >= br.totalLength) {
                // Seamless tangent merge back onto the main highway loop!
                c.branchIdx = -1;
                c.branchS = 0.0f;
                c.branchCooldown = 28.0f;
                c.blinkerDir = 0;
                c.s = br.rejoinS;
                c.laneIdx = (br.side > 0.0f) ? 1 : -1;
                RoadSample ms = world.sampleAtDistance(c.s);
                c.laneOffset = clampf(laneFracFor(c.laneIdx) * ms.halfWidth, -ms.halfWidth + 1.45f, ms.halfWidth - 1.45f);
            } else {
                float frac = (br.totalLength > 1e-3f) ? clampf(c.branchS / br.totalLength, 0.0f, 1.0f) : 0.0f;
                c.s = std::fmod(br.forkS + 400.0f * frac, loopLen);
                RoadSample bs = world.sampleBranchAtDistance(c.branchIdx, c.branchS);
                float lat = clampf(br.side * 0.2f, -bs.halfWidth + 1.5f, bs.halfWidth - 1.5f);
                Vec3 targetPos = bs.pos + bs.right * lat;
                targetPos.y = bs.pos.y + 0.08f;
                c.pos = lerp(c.pos, targetPos, clampf(dt * 12.0f, 0.0f, 1.0f));
                float targetYaw = std::atan2(bs.tangent.x, bs.tangent.z);
                float yawDiff = wrapAngle(targetYaw - c.yaw);
                c.yaw = wrapAngle(c.yaw + yawDiff * clampf(dt * 11.0f, 0.0f, 1.0f));
                c.pitchTilt = lerpf(c.pitchTilt, -std::asin(clampf(bs.tangent.y, -0.45f, 0.45f)), clampf(dt * 10.0f, 0.0f, 1.0f));
                c.rollTilt = lerpf(c.rollTilt, clampf(yawDiff * 1.4f, -0.10f, 0.10f), clampf(dt * 8.0f, 0.0f, 1.0f));
                c.wheelSpin += c.speed * dt / 0.35f;
            }
        } else {
            // Normal highway AI with longitudinal lookahead spacing, reactive roadblocks & Y-fork exits!
            if (c.branchCooldown > 0.0f) c.branchCooldown = std::max(0.0f, c.branchCooldown - dt);
            if (c.branchCooldown <= 0.0f && c.laneIdx != 0 && c.state == AiState::Normal && !world.branches().empty()) {
                for (int bi = 0; bi < static_cast<int>(world.branches().size()); ++bi) {
                    const auto& br = world.branches()[bi];
                    int8_t exitLane = (br.side > 0.0f) ? 1 : -1;
                    if (c.laneIdx != exitLane) continue;
                    float dsToFork = signedLoopDelta(c.s, br.forkS, loopLen);
                    if (dsToFork >= -6.0f && dsToFork <= 22.0f) {
                        uint32_t eh = hashU32(static_cast<uint32_t>(i * 733u + bi * 191u + 17u));
                        if ((eh % 100u) < 48u) {
                            c.branchIdx = static_cast<int8_t>(bi);
                            c.branchS = std::max(0.0f, -dsToFork);
                            c.blinkerDir = (br.side > 0.0f) ? -1 : 1;
                            break;
                        } else {
                            c.branchCooldown = 14.0f; // chose to stay on main highway this fork
                        }
                    }
                }
            }
            RoadSample rsNow = world.sampleAtDistance(c.s);
            RoadSample rsAhead = world.sampleAtDistance(c.s + 36.0f);
            float turnAngle = std::abs(wrapAngle(
                std::atan2(rsAhead.tangent.x, rsAhead.tangent.z) -
                std::atan2(rsNow.tangent.x, rsNow.tangent.z)));
            float desiredSpd = c.targetSpeed * (1.0f - clampf(turnAngle * 1.15f, 0.0f, 0.32f));
            float selfHL = archetypeHalfLength(c.archetype);
            float selfHW = archetypeHalfWidth(c.archetype);

            // Check obstacle directly ahead in our lane (other AI cars, wrecked cars, or slow/stopped player!)
            bool blocked = false;
            bool hardObstacle = false; // stopped player or wrecked AI car -> triggers impatient horn!
            float minGap = 999.0f;
            float obsSpeed = desiredSpd;

            for (int j = 0; j < kNumCars; ++j) {
                if (j == i) continue;
                const AiCar& o = cars_[j];
                if (o.isPursuit && !o.activePursuit) continue;
                float ds = signedLoopDelta(c.s, o.s, loopLen);
                if (ds <= 0.5f || ds > 42.0f) continue;

                float dx = o.pos.x - c.pos.x;
                float dz = o.pos.z - c.pos.z;
                float latSep = std::abs(dx * rsNow.right.x + dz * rsNow.right.z);
                float latLimit = selfHW + archetypeHalfWidth(o.archetype) + 0.72f;
                if (latSep > latLimit) continue;

                float bumperGap = ds - (selfHL + archetypeHalfLength(o.archetype));
                if (bumperGap < minGap) {
                    minGap = bumperGap;
                    obsSpeed = o.knocked ? 0.0f : o.speed;
                    blocked = (bumperGap < 18.0f);
                    if (o.state == AiState::Wrecked && bumperGap < 14.0f) hardObstacle = true;
                }
            }

            // Also check player car blocking directly ahead in lane!
            {
                float pDs = signedLoopDelta(c.s, player.roadDistance, loopLen);
                if (pDs > 0.5f && pDs < 38.0f) {
                    float dx = player.pos.x - c.pos.x;
                    float dz = player.pos.z - c.pos.z;
                    float latSep = std::abs(dx * rsNow.right.x + dz * rsNow.right.z);
                    if (latSep < selfHW + 0.96f + 0.75f) {
                        float bumperGap = pDs - (selfHL + 2.04f);
                        if (bumperGap < minGap) {
                            minGap = bumperGap;
                            obsSpeed = playerSpeedMps;
                            blocked = (bumperGap < 18.0f);
                            if (playerSpeedMps < 11.5f && bumperGap < 15.0f) hardObstacle = true;
                        }
                    }
                }
            }

            // Update reactive state machine: Normal -> BlockedBrake -> Honk -> Bypass / PushThrough
            if (hardObstacle || (blocked && obsSpeed < 5.5f && minGap < 12.0f)) {
                c.blockTimer += dt;
                if (c.blockTimer < 0.95f) {
                    c.state = AiState::BlockedBrake;
                    c.blinkerDir = 0;
                } else if (c.blockTimer < 2.85f) {
                    c.state = AiState::Honk;
                    c.blinkerDir = 0;
                    if (c.hornCooldown <= 0.0f) {
                        float distToCam = length(c.pos - player.pos);
                        if (distToCam < 115.0f) {
                            float gain = clampf(1.0f - distToCam / 115.0f, 0.08f, 0.95f);
                            if (gain > res.hornGain) {
                                res.hornGain = gain;
                                res.hornPitch = archetypeHornPitch(c.archetype, c.colorIdx);
                            }
                        }
                        c.hornCooldown = 0.72f + hashToUnit(static_cast<uint32_t>(i * 97 + rowCounter_)) * 0.48f;
                    }
                } else {
                    // After impatient honking: try adjacent clear lane to bypass, else push through!
                    int8_t tryOrder[2] = {
                        static_cast<int8_t>(c.laneIdx == -1 ? 0 : (c.laneIdx == 1 ? 0 : 1)),
                        static_cast<int8_t>(c.laneIdx == 0 ? -1 : -c.laneIdx)
                    };
                    bool switched = false;
                    for (int8_t cand : tryOrder) {
                        if (cand == c.laneIdx || cand < -1 || cand > 1) continue;
                        if (isLaneClearAhead(i, cand, c.s, loopLen, player, 11.0f, 8.0f)) {
                            c.blinkerDir = (cand > c.laneIdx) ? -1 : 1; // right = -1, left = +1
                            c.laneIdx = cand;
                            c.state = AiState::Bypass;
                            c.blockTimer = 0.0f;
                            switched = true;
                            break;
                        }
                    }
                    if (!switched) {
                        c.state = AiState::PushThrough;
                        c.blinkerDir = 0;
                        // Still honk impatiently while inching past!
                        if (c.hornCooldown <= 0.0f) {
                            float distToCam = length(c.pos - player.pos);
                            if (distToCam < 115.0f) {
                                float gain = clampf(1.0f - distToCam / 115.0f, 0.08f, 0.85f);
                                if (gain > res.hornGain) {
                                    res.hornGain = gain;
                                    res.hornPitch = archetypeHornPitch(c.archetype, c.colorIdx);
                                }
                            }
                            c.hornCooldown = 1.15f;
                        }
                    }
                }
            } else {
                c.blockTimer = std::max(0.0f, c.blockTimer - dt * 1.4f);
                if (c.state != AiState::Bypass) {
                    c.state = AiState::Normal;
                    c.blinkerDir = 0;
                }
            }

            // Compute speed target from spacing lookahead
            if (c.state == AiState::PushThrough) {
                desiredSpd = std::max(4.8f, obsSpeed + 2.2f);
            } else if (blocked) {
                if (minGap < 4.2f) {
                    desiredSpd = 0.0f;
                } else if (minGap < 10.5f) {
                    desiredSpd = std::min(desiredSpd, obsSpeed * clampf((minGap - 4.0f) / 6.5f, 0.0f, 1.0f));
                } else {
                    desiredSpd = std::min(desiredSpd, obsSpeed);
                }
            }

            c.braking = (desiredSpd < c.speed - 1.1f) || (c.state == AiState::BlockedBrake) || (c.state == AiState::Honk);
            float maxSpd = 27.5f;
            if (desiredSpd > c.speed) c.speed = std::min(desiredSpd, c.speed + 5.2f * dt);
            else                      c.speed = std::max(desiredSpd, c.speed - 15.5f * dt);
            c.speed = clampf(c.speed, 0.0f, maxSpd);
            c.headlightDim = 1.0f;

            c.s = std::fmod(c.s + c.speed * dt, loopLen);
            RoadSample rs = world.sampleAtDistance(c.s);
            float targetLat = clampf(laneFracFor(c.laneIdx) * rs.halfWidth, -rs.halfWidth + 1.45f, rs.halfWidth - 1.45f);
            float latRate = (c.state == AiState::Bypass) ? 2.8f : 3.2f;
            float prevLat = c.laneOffset;
            c.laneOffset = lerpf(c.laneOffset, targetLat, clampf(dt * latRate, 0.0f, 1.0f));
            if (c.state == AiState::Bypass && std::abs(c.laneOffset - targetLat) < 0.35f) {
                c.state = AiState::Normal;
                c.blinkerDir = 0;
            }
            float crown = 0.04f + (1.0f - clampf(std::abs(c.laneOffset) / std::max(rs.halfWidth, 1.0f), 0.0f, 1.0f)) * 0.06f;
            Vec3 targetPos = rs.pos + rs.right * c.laneOffset;
            targetPos.y = rs.pos.y + crown;
            c.pos = lerp(c.pos, targetPos, clampf(dt * 12.0f, 0.0f, 1.0f));

            float latVel = (c.laneOffset - prevLat) / std::max(dt, 1e-4f);
            float targetYaw = std::atan2(rs.tangent.x, rs.tangent.z) + clampf(latVel * 0.045f, -0.22f, 0.22f);
            float yawDiff = wrapAngle(targetYaw - c.yaw);
            c.yaw = wrapAngle(c.yaw + yawDiff * clampf(dt * 11.0f, 0.0f, 1.0f));
            float targetPitch = -std::asin(clampf(rs.tangent.y, -0.45f, 0.45f));
            c.pitchTilt = lerpf(c.pitchTilt, targetPitch, clampf(dt * 10.0f, 0.0f, 1.0f));
            c.rollTilt = lerpf(c.rollTilt, clampf(yawDiff * 1.4f, -0.10f, 0.10f), clampf(dt * 8.0f, 0.0f, 1.0f));
            c.wheelSpin += c.speed * dt / 0.35f;
        }

        // Smooth ring-buffer recycling: cars left >110 m behind (or >1,100 m away) recycle tightly ahead beyond fog!
        // (Pursuit interceptors stay active until escaped or wrecked and passed!)
        if (!c.isPursuit || !c.activePursuit) {
            float relS = signedLoopDelta(player.roadDistance, c.s, loopLen);
            if (relS < -110.0f || relS > 1100.0f) {
                uint32_t rh = hashU32(rowCounter_ * 2654435761u + static_cast<uint32_t>(i * 97u));
                int openSlot = static_cast<int>(rh % 3u);
                int pickOffset = 1 + static_cast<int>((rh >> 4) & 1u);
                int slot = (openSlot + pickOffset) % 3;
                int8_t lanes[3] = { -1, 0, 1 };
                float stagger = (pickOffset == 2) ? (4.0f + hashToUnit(rh ^ 0xA5A5u) * 5.0f) : 0.0f;
                placeCarInRow(c, world, recycleCursorS_ + stagger, lanes[slot], rh + static_cast<uint32_t>(i), true);
                recycleCursorS_ = std::fmod(recycleCursorS_ + (18.0f + hashToUnit(rh ^ 0x7711u) * 10.0f), loopLen);
                ++rowCounter_;
                continue;
            }
        }

        // Near-miss combo detection: >120 km/h (33.3 m/s) & within ~1.40 m surface clearance!
        if (!c.knocked && c.nearMissCooldown <= 0.0f && playerSpeedMps > 33.3f) {
            const Vec3 pFwd = player.forward();
            const Vec3 pLeft = player.left();
            float dx = c.pos.x - player.pos.x;
            float dz = c.pos.z - player.pos.z;
            float dy = std::abs((player.pos.y - 0.42f) - c.pos.y);
            if (dy < 1.8f) {
                float absLong = std::abs(dx * pFwd.x + dz * pFwd.z);
                float relLat = dx * pLeft.x + dz * pLeft.z;
                float absLat = std::abs(relLat);
                float kHitLat = 0.93f + archetypeHalfWidth(c.archetype);
                float relSpd = playerSpeedMps - c.speed;
                if (absLong < 2.9f && absLat >= kHitLat && absLat <= (kHitLat + 1.42f) && relSpd > 8.0f) {
                    float closeness = 1.0f - clampf((absLat - kHitLat) / 1.42f, 0.0f, 1.0f);
                    float spdBoost = clampf(relSpd / 28.0f, 0.45f, 1.0f);
                    float pulse = clampf(closeness * 0.65f + spdBoost * 0.35f, 0.35f, 1.0f);
                    if (pulse > res.nearMiss) {
                        res.nearMiss = pulse;
                        res.nearMissSide = (relLat >= 0.0f) ? 1.0f : -1.0f;
                    }
                    c.nearMissCooldown = 2.2f;
                    ++comboCount_;
                    comboTimer_ = 4.5f;
                    comboFlash_ = 1.0f;
                    heat_ = clampf(heat_ + 0.42f, 0.0f, 3.0f);
                    evadeTimer_ = 0.0f;
                    res.chimeTrigger = true;
                }
            }
        }
    }

    // ------------------------------------------------------------------
    // 2. UNIFIED 4-PASS 2D OBB SAT + MTV COLLISION SOLVER (ZERO OVERLAP!)
    //    Pass 0 applies MTV separation + conservation-of-momentum impulses + yaw torque + sparks + scrape.
    //    Passes 1..3 run strict positional MTV relaxation so pileups never wedge or penetrate.
    // ------------------------------------------------------------------
    constexpr int kSolverIters = 4;
    const float pMass = playerMass();
    const float pInvM = 1.0f / pMass;
    const float pInvI = 1.0f / (pMass * 2.15f);
    const float pHW = 0.93f;
    const float pHL = 2.02f;

    auto recordSpark = [&](float cx, float cy, float cz, float nx, float nz, float strength) {
        if (strength > res.sparkStrength) {
            res.sparkTrigger = true;
            res.sparkPos = {cx, cy, cz};
            res.sparkNormal = {nx, 0.30f, nz};
            res.sparkStrength = clampf(strength, 0.15f, 1.0f);
        }
    };

    for (int iter = 0; iter < kSolverIters; ++iter) {
        const bool doImpulse = (iter == 0);
        const Vec3 pFwd = player.forward();
        const Vec3 pLeft = player.left();
        const sim::ObbCollider pObb = makeVehicleObb(
            player.pos.x, player.pos.z,
            player.pos.y - 0.56f, player.pos.y + 0.96f,
            player.yaw, pHW, pHL, pMass, -1);

        // 2a. Player vs AI vehicles (including Pursuit Interceptors & Persistent Wrecks)
        for (int i = 0; i < kNumCars; ++i) {
            AiCar& c = cars_[i];
            if (c.isPursuit && !c.activePursuit) continue;

            const float cMass = archetypeMass(c.archetype, c.isPursuit && c.activePursuit);
            const float cInvM = 1.0f / cMass;
            const float cHL = archetypeHalfLength(c.archetype);
            const float cHW = archetypeHalfWidth(c.archetype);
            const float cInvI = 1.0f / (cMass * (cHW * cHW + cHL * cHL) * 0.48f);

            const sim::ObbCollider cObb = makeVehicleObb(
                c.pos.x, c.pos.z,
                c.pos.y - 0.1f, c.pos.y + archetypeHeight(c.archetype),
                c.yaw, cHW, cHL, cMass, static_cast<int16_t>(i));

            const sim::SatResult sat = sim::testObbSat(pObb, cObb);
            if (!sat.hit) continue;

            // Strict MTV positional separation BEFORE velocity impulse (mass-weighted!)
            const float invSum = pInvM + cInvM;
            const float shareP = pInvM / invSum;
            const float shareC = cInvM / invSum;
            const float push = sat.depth + 0.002f;
            player.pos.x += sat.nx * push * shareP;
            player.pos.z += sat.nz * push * shareP;
            c.pos.x -= sat.nx * push * shareC;
            c.pos.z -= sat.nz * push * shareC;

            if (!doImpulse) continue;

            const bool cFree = (c.knocked || c.state == AiState::Wrecked || c.pursuitState == PursuitState::Stunned);
            const float sc = std::sin(c.yaw), cc = std::cos(c.yaw);
            const float aiVx = cFree ? c.knockVel.x : (sc * c.speed);
            const float aiVz = cFree ? c.knockVel.z : (cc * c.speed);

            const sim::ImpulseResult imp = sim::computeMomentumImpulse(
                sat,
                player.pos.x, player.pos.z, player.vel.x, player.vel.z, pInvM, pInvI,
                c.pos.x, c.pos.z, aiVx, aiVz, cInvM, cInvI,
                0.34f, 0.18f);

            if (imp.tangentSpeed > 2.2f) {
                res.scrapeGain = std::max(res.scrapeGain, clampf(imp.tangentSpeed / 26.0f, 0.14f, 1.0f));
                recordSpark(sat.cx, player.pos.y + 0.12f, sat.cz, sat.nx, sat.nz,
                            clampf(imp.tangentSpeed / 28.0f, 0.22f, 0.72f));
            }
            if (imp.normalImpulse <= 0.0f) continue;

            player.vel.x += imp.dvAx;
            player.vel.z += imp.dvAz;
            player.yawVel = clampf(player.yawVel + imp.dYawA * 0.65f, -3.2f, 3.2f);

            const float playerDv = std::sqrt(imp.dvAx * imp.dvAx + imp.dvAz * imp.dvAz);
            const float aiDv = std::sqrt(imp.dvBx * imp.dvBx + imp.dvBz * imp.dvBz);
            const float strength = clampf((playerDv + aiDv) / 22.0f, 0.14f, 1.0f);

            player.rollVel += (sat.nx * pLeft.x + sat.nz * pLeft.z) * strength * 1.45f;
            player.pitchVel -= (sat.nx * pFwd.x + sat.nz * pFwd.z) * strength * 0.92f;
            recordSpark(sat.cx, player.pos.y + 0.18f, sat.cz, sat.nx, sat.nz, strength);

            if (strength > res.impact) res.impact = strength;
            if (strength >= 0.28f) {
                res.microHitstop = std::max(res.microHitstop, lerpf(0.015f, 0.030f, clampf((strength - 0.28f) / 0.55f, 0.0f, 1.0f)));
            }

            if (c.isPursuit && c.activePursuit) {
                // Hard slam STUNS interceptor into a clean spin-out (recovers after 2.8 s unless totaled >= 0.78!)
                if (strength >= 0.78f) {
                    c.knocked = true;
                    c.state = AiState::Wrecked;
                    c.activePursuit = false;
                    c.pursuitState = PursuitState::Inactive;
                    c.knockVel.x = aiVx + imp.dvBx;
                    c.knockVel.z = aiVz + imp.dvBz;
                    c.yawVel = clampf(imp.dYawB * 1.35f, -5.8f, 5.8f);
                    c.crumpleRoll = (imp.dYawB >= 0.0f ? 0.08f : -0.08f);
                    c.crumplePitch = 0.05f;
                    if (!c.bumperLost) { c.bumperLost = true; c.pendingBumperDrop = true; }
                } else if (strength >= 0.30f) {
                    c.pursuitState = PursuitState::Stunned;
                    c.stunTimer = 2.8f;
                    c.knockVel.x = aiVx + imp.dvBx;
                    c.knockVel.z = aiVz + imp.dvBz;
                    c.yawVel = clampf(imp.dYawB * 1.45f, -5.2f, 5.2f);
                    c.crumpleRoll = (imp.dYawB >= 0.0f ? 0.06f : -0.06f);
                } else {
                    c.speed = std::max(0.0f, c.speed + (imp.dvBx * sc + imp.dvBz * cc) * 0.65f);
                }
            } else if (strength >= 0.34f || aiDv >= 6.8f) {
                // Transition traffic vehicle permanently to WRECKED (no instant reset!)
                c.knocked = true;
                c.state = AiState::Wrecked;
                c.knockVel.x = aiVx + imp.dvBx;
                c.knockVel.z = aiVz + imp.dvBz;
                c.yawVel = clampf(c.yawVel + imp.dYawB * 1.25f, -5.5f, 5.5f);
                if (std::abs(c.yawVel) < 0.8f) c.yawVel = (imp.dYawB >= 0.0f ? 1.4f : -1.4f);
                c.crumpleRoll = (c.yawVel >= 0.0f ? 1.0f : -1.0f) * (0.04f + strength * 0.06f);
                c.crumplePitch = (sat.nx * sc + sat.nz * cc > 0.0f ? -1.0f : 1.0f) * (0.03f + strength * 0.05f);
                c.lastHitPos = {sat.cx, c.pos.y + 0.52f, sat.cz};
                c.lastHitNormal = {-sat.nx, 0.28f, -sat.nz};
                if (strength >= 0.48f && !c.bumperLost) {
                    c.bumperLost = true;
                    c.pendingBumperDrop = true;
                }
                comboCount_ = 0;
                comboTimer_ = 0.0f;
                heat_ = clampf(heat_ + 0.45f, 0.0f, 3.0f);
                evadeTimer_ = 0.0f;
            } else {
                c.speed = std::max(0.0f, c.speed + (imp.dvBx * sc + imp.dvBz * cc) * 0.55f);
            }

            if (strength > 0.35f) {
                player.lastImpactStrength = strength;
                player.lastImpactNormal = {sat.nx, 0.25f, sat.nz};
                player.lastImpactPos = {sat.cx, c.pos.y + 0.65f, sat.cz};
                ++player.impactSeq;
            }
        }

        // 2b. Player vs Static World Colliders (infinite mass: 100% MTV push to player!)
        for (size_t si = 0; si < staticCols_.count; ++si) {
            const sim::ObbCollider& st = staticCols_.items[si];
            const sim::SatResult sat = sim::testObbSat(pObb, st);
            if (!sat.hit) continue;

            const float push = sat.depth + 0.005f;
            player.pos.x += sat.nx * push;
            player.pos.z += sat.nz * push;

            if (!doImpulse) continue;

            if (st.kind == sim::ColliderKind::Guardrail) {
                // Smooth tangential sliding along highway barriers/tunnel walls (no dead-stop!)
                float vn = player.vel.x * sat.nx + player.vel.z * sat.nz;
                if (vn < 0.0f) {
                    player.vel.x -= sat.nx * vn * 1.18f;
                    player.vel.z -= sat.nz * vn * 1.18f;
                }
                const float spd = std::sqrt(player.vel.x * player.vel.x + player.vel.z * player.vel.z);
                if (spd > 2.5f) {
                    player.vel.x *= 0.965f;
                    player.vel.z *= 0.965f;
                    res.scrapeGain = std::max(res.scrapeGain, clampf(spd / 38.0f, 0.16f, 0.90f));
                    recordSpark(sat.cx, player.pos.y + 0.12f, sat.cz, sat.nx, sat.nz,
                                clampf(std::fabs(vn) / 14.0f + spd / 60.0f, 0.25f, 0.85f));
                }
                if (vn < -4.5f) {
                    float s = clampf(-vn / 18.0f, 0.22f, 0.92f);
                    player.rollVel -= (sat.nx * pLeft.x + sat.nz * pLeft.z) * s * 0.85f;
                    if (s > res.impact) res.impact = s;
                    if (s > 0.38f) {
                        res.microHitstop = std::max(res.microHitstop, 0.018f);
                        player.lastImpactStrength = s;
                        player.lastImpactNormal = {sat.nx, 0.25f, sat.nz};
                        player.lastImpactPos = {sat.cx, player.pos.y + 0.25f, sat.cz};
                        ++player.impactSeq;
                    }
                }
            } else if (st.kind == sim::ColliderKind::Bollard || st.kind == sim::ColliderKind::Pole) {
                // Firm deflecting bounce + metallic clank + sparks
                const sim::ImpulseResult imp = sim::computeMomentumImpulse(
                    sat, player.pos.x, player.pos.z, player.vel.x, player.vel.z, pInvM, pInvI,
                    st.x, st.z, 0.0f, 0.0f, 0.0f, 0.0f, 0.30f, 0.18f);
                if (imp.normalImpulse > 0.0f) {
                    player.vel.x += imp.dvAx * 0.80f;
                    player.vel.z += imp.dvAz * 0.80f;
                    player.yawVel = clampf(player.yawVel + imp.dYawA * 0.45f, -3.2f, 3.2f);
                    float s = clampf(imp.closingSpeed / 20.0f, 0.20f, 0.85f);
                    res.impact = std::max(res.impact, s);
                    recordSpark(sat.cx, player.pos.y + 0.16f, sat.cz, sat.nx, sat.nz, s);
                    if (s > 0.45f) {
                        res.microHitstop = std::max(res.microHitstop, 0.016f);
                    }
                }
            } else {
                // Hard high-G impact against Rocks, Bridge Piers, Buildings, Gantries!
                const sim::ImpulseResult imp = sim::computeMomentumImpulse(
                    sat, player.pos.x, player.pos.z, player.vel.x, player.vel.z, pInvM, pInvI,
                    st.x, st.z, 0.0f, 0.0f, 0.0f, 0.0f, 0.38f, 0.28f);
                if (imp.normalImpulse > 0.0f) {
                    player.vel.x += imp.dvAx;
                    player.vel.z += imp.dvAz;
                    player.yawVel = clampf(player.yawVel + imp.dYawA * 0.72f, -3.2f, 3.2f);
                    float s = clampf(imp.closingSpeed / 18.0f, 0.25f, 1.0f);
                    player.rollVel += (sat.nx * pLeft.x + sat.nz * pLeft.z) * s * 1.5f;
                    player.pitchVel -= (sat.nx * pFwd.x + sat.nz * pFwd.z) * s * 1.1f;
                    res.impact = std::max(res.impact, s);
                    recordSpark(sat.cx, player.pos.y + 0.22f, sat.cz, sat.nx, sat.nz, s);
                    if (s > 0.32f) {
                        res.microHitstop = std::max(res.microHitstop, lerpf(0.018f, 0.030f, s));
                        player.lastImpactStrength = s;
                        player.lastImpactNormal = {sat.nx, 0.25f, sat.nz};
                        player.lastImpactPos = {sat.cx, player.pos.y + 0.35f, sat.cz};
                        ++player.impactSeq;
                    }
                }
            }
        }

        // 2c. AI vs AI exact OBB SAT + MTV + Momentum Impulse
        for (int i = 0; i < kNumCars; ++i) {
            AiCar& a = cars_[i];
            if (a.isPursuit && !a.activePursuit) continue;
            float hwA = archetypeHalfWidth(a.archetype);
            float hlA = archetypeHalfLength(a.archetype);
            float mA = archetypeMass(a.archetype, a.isPursuit && a.activePursuit);
            float invMA = 1.0f / mA;
            float invIA = 1.0f / (mA * (hwA * hwA + hlA * hlA) * 0.48f);
            float sa = std::sin(a.yaw), ca = std::cos(a.yaw);
            sim::ObbCollider obbA = makeVehicleObb(
                a.pos.x, a.pos.z, a.pos.y - 0.1f, a.pos.y + archetypeHeight(a.archetype),
                a.yaw, hwA, hlA, mA, static_cast<int16_t>(i));

            for (int j = i + 1; j < kNumCars; ++j) {
                AiCar& b = cars_[j];
                if (b.isPursuit && !b.activePursuit) continue;
                float ds = std::abs(signedLoopDelta(a.s, b.s, loopLen));
                if (ds > 18.0f) continue;

                float hwB = archetypeHalfWidth(b.archetype);
                float hlB = archetypeHalfLength(b.archetype);
                float mB = archetypeMass(b.archetype, b.isPursuit && b.activePursuit);
                float invMB = 1.0f / mB;
                float invIB = 1.0f / (mB * (hwB * hwB + hlB * hlB) * 0.48f);
                sim::ObbCollider obbB = makeVehicleObb(
                    b.pos.x, b.pos.z, b.pos.y - 0.1f, b.pos.y + archetypeHeight(b.archetype),
                    b.yaw, hwB, hlB, mB, static_cast<int16_t>(j));

                const sim::SatResult sat = sim::testObbSat(obbA, obbB);
                if (!sat.hit) continue;

                const float invSum = invMA + invMB;
                const float push = sat.depth + 0.002f;
                a.pos.x += sat.nx * push * (invMA / invSum);
                a.pos.z += sat.nz * push * (invMA / invSum);
                b.pos.x -= sat.nx * push * (invMB / invSum);
                b.pos.z -= sat.nz * push * (invMB / invSum);

                if (!doImpulse) continue;

                float sb = std::sin(b.yaw), cb = std::cos(b.yaw);
                bool aFree = (a.knocked || a.pursuitState == PursuitState::Stunned);
                bool bFree = (b.knocked || b.pursuitState == PursuitState::Stunned);
                float avx = aFree ? a.knockVel.x : (sa * a.speed);
                float avz = aFree ? a.knockVel.z : (ca * a.speed);
                float bvx = bFree ? b.knockVel.x : (sb * b.speed);
                float bvz = bFree ? b.knockVel.z : (cb * b.speed);

                const sim::ImpulseResult imp = sim::computeMomentumImpulse(
                    sat, a.pos.x, a.pos.z, avx, avz, invMA, invIA,
                    b.pos.x, b.pos.z, bvx, bvz, invMB, invIB, 0.30f, 0.16f);
                if (imp.normalImpulse <= 0.0f) continue;

                if (aFree) {
                    a.knockVel.x += imp.dvAx;
                    a.knockVel.z += imp.dvAz;
                    a.yawVel = clampf(a.yawVel + imp.dYawA * 0.9f, -5.0f, 5.0f);
                } else {
                    a.speed = std::max(0.0f, a.speed + (imp.dvAx * sa + imp.dvAz * ca) * 0.6f);
                }
                if (bFree) {
                    b.knockVel.x += imp.dvBx;
                    b.knockVel.z += imp.dvBz;
                    b.yawVel = clampf(b.yawVel + imp.dYawB * 0.9f, -5.0f, 5.0f);
                } else {
                    b.speed = std::max(0.0f, b.speed + (imp.dvBx * sb + imp.dvBz * cb) * 0.6f);
                }

                // Hard AI-vs-AI slams wreck or stun cleanly!
                if (imp.closingSpeed > 10.5f) {
                    if (!aFree && (bFree || b.speed > a.speed + 8.5f)) {
                        if (a.isPursuit && a.activePursuit) {
                            a.pursuitState = PursuitState::Stunned;
                            a.stunTimer = 2.6f;
                        } else {
                            a.knocked = true;
                            a.state = AiState::Wrecked;
                        }
                        a.knockVel.x = avx + imp.dvAx;
                        a.knockVel.z = avz + imp.dvAz;
                        a.yawVel = clampf(imp.dYawA * 1.1f, -4.5f, 4.5f);
                        a.crumpleRoll = 0.05f;
                    }
                    if (!bFree && (aFree || a.speed > b.speed + 8.5f)) {
                        if (b.isPursuit && b.activePursuit) {
                            b.pursuitState = PursuitState::Stunned;
                            b.stunTimer = 2.6f;
                        } else {
                            b.knocked = true;
                            b.state = AiState::Wrecked;
                        }
                        b.knockVel.x = bvx + imp.dvBx;
                        b.knockVel.z = bvz + imp.dvBz;
                        b.yawVel = clampf(imp.dYawB * 1.1f, -4.5f, 4.5f);
                        b.crumpleRoll = -0.05f;
                    }
                }
            }
        }

        // 2d. Wrecked / Stunned / Nearby AI vs Static World Colliders (never clip into hills/walls/poles!)
        for (int i = 0; i < kNumCars; ++i) {
            AiCar& a = cars_[i];
            if (a.isPursuit && !a.activePursuit) continue;
            // Cull static checks to vehicles within ~110m of static collider origin
            float adx = a.pos.x - staticOriginX_, adz = a.pos.z - staticOriginZ_;
            if (adx * adx + adz * adz > 110.0f * 110.0f) continue;

            float hwA = archetypeHalfWidth(a.archetype);
            float hlA = archetypeHalfLength(a.archetype);
            sim::ObbCollider obbA = makeVehicleObb(
                a.pos.x, a.pos.z, a.pos.y - 0.1f, a.pos.y + archetypeHeight(a.archetype),
                a.yaw, hwA, hlA, archetypeMass(a.archetype, a.isPursuit && a.activePursuit), static_cast<int16_t>(i));

            for (size_t si = 0; si < staticCols_.count; ++si) {
                const sim::ObbCollider& st = staticCols_.items[si];
                const sim::SatResult sat = sim::testObbSat(obbA, st);
                if (!sat.hit) continue;

                a.pos.x += sat.nx * (sat.depth + 0.004f);
                a.pos.z += sat.nz * (sat.depth + 0.004f);
                if (doImpulse && (a.knocked || a.pursuitState == PursuitState::Stunned)) {
                    float vn = a.knockVel.x * sat.nx + a.knockVel.z * sat.nz;
                    if (vn < 0.0f) {
                        a.knockVel.x -= sat.nx * vn * 1.28f;
                        a.knockVel.z -= sat.nz * vn * 1.28f;
                        a.yawVel *= 0.85f;
                    }
                }
            }
        }
    }

    return res;
}

} // namespace orr
