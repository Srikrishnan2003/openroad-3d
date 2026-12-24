#include "game/openroad/world.hpp"

#include <cmath>

namespace orr {

namespace {

Vec3 catmullRom(const Vec3& p0, const Vec3& p1, const Vec3& p2, const Vec3& p3, float t) {
    float t2 = t * t;
    float t3 = t2 * t;
    return (p1 * 2.0f +
            (p2 - p0) * t +
            (p0 * 2.0f - p1 * 5.0f + p2 * 4.0f - p3) * t2 +
            (-p0 + p1 * 3.0f - p2 * 3.0f + p3) * t3) * 0.5f;
}

float pointToSegmentDistSq(const Vec2& p, const Vec2& a, const Vec2& b, float& outT) {
    Vec2 ab = b - a;
    float lenSq = dot(ab, ab);
    if (lenSq < 1e-6f) {
        outT = 0.0f;
        Vec2 d = p - a;
        return dot(d, d);
    }
    outT = clampf(dot(p - a, ab) / lenSq, 0.0f, 1.0f);
    Vec2 c = a + ab * outT;
    Vec2 d = p - c;
    return dot(d, d);
}

} // namespace

World::World() = default;

void World::initDefault(uint32_t seed) {
    seed_ = seed;
    std::vector<RoadControlPoint> cps;
    // Generate a sweeping ~13 km closed-loop scenic grand highway
    // passing through coastal meadow, desert canyon, alpine pass, and volcanic ridge.
    constexpr int kNumPoints = 48;
    constexpr float kBaseRadius = 1850.0f; // diameter ~3.7 km inside the 32.7 km world
    cps.reserve(kNumPoints);

    for (int i = 0; i < kNumPoints; ++i) {
        float theta = (static_cast<float>(i) / static_cast<float>(kNumPoints)) * kTwoPi;
        // Interesting sweeping hairpins, straights, and chicanes
        float rMod = 1.0f
            + 0.24f * std::sin(theta * 3.0f + 0.4f)
            + 0.14f * std::cos(theta * 5.0f - 0.7f)
            + 0.07f * std::sin(theta * 7.0f + 1.1f);
        float r = kBaseRadius * rMod;
        float x = std::cos(theta) * r;
        float z = std::sin(theta) * r;

        // Follow broad terrain smoothly, keeping highway exciting yet drivable
        float rawH = baseTerrainHeight(x, z);
        float roadY = std::max(6.0f, rawH * 0.62f + 14.0f + 18.0f * std::sin(theta * 2.0f - 0.5f));

        // Thrilling 2-lane width relative to the VW Polo hatchback (closer curbs & bollards!)
        float width = 7.4f + 1.1f * std::cos(theta * 4.0f);
        uint8_t flags = 0x04u; // streetlamps on by default around highway
        cps.push_back({{x, roadY, z}, width, flags});
    }

    initFromControlPoints(seed, cps);
}

void World::initFromControlPoints(uint32_t seed, const std::vector<RoadControlPoint>& cps) {
    seed_ = seed;
    controlPoints_ = cps;
    rebuildSpline();
    buildBranchesAndFeatures();
    buildSpatialGrid();
}

void World::rebuildSpline() {
    roadSamples_.clear();
    roadLength_ = 0.0f;
    const int n = static_cast<int>(controlPoints_.size());
    if (n < 4) return;

    constexpr int kSubdivs = 24; // 48 * 24 = 1,152 smooth highway samples
    roadSamples_.reserve(static_cast<size_t>(n * kSubdivs));

    for (int i = 0; i < n; ++i) {
        const auto& c0 = controlPoints_[(i - 1 + n) % n];
        const auto& c1 = controlPoints_[i];
        const auto& c2 = controlPoints_[(i + 1) % n];
        const auto& c3 = controlPoints_[(i + 2) % n];

        for (int j = 0; j < kSubdivs; ++j) {
            float t = static_cast<float>(j) / static_cast<float>(kSubdivs);
            Vec3 p = catmullRom(c0.pos, c1.pos, c2.pos, c3.pos, t);
            float w = lerpf(c1.halfWidth, c2.halfWidth, t);
            RoadSample s;
            s.pos = p;
            s.halfWidth = w;
            s.flags = c1.flags;
            roadSamples_.push_back(s);
        }
    }

    // Compute arc length, tangents, and right vectors
    const size_t total = roadSamples_.size();
    float accum = 0.0f;
    for (size_t i = 0; i < total; ++i) {
        const Vec3& prev = roadSamples_[(i + total - 1) % total].pos;
        const Vec3& curr = roadSamples_[i].pos;
        const Vec3& next = roadSamples_[(i + 1) % total].pos;
        if (i > 0) accum += length(curr - prev);
        roadSamples_[i].s = accum;
        Vec3 tang = normalize(next - prev);
        roadSamples_[i].tangent = tang;
        roadSamples_[i].right = normalize(cross(tang, Vec3{0.0f, 1.0f, 0.0f}));
    }
    if (total > 1) {
        roadLength_ = accum + length(roadSamples_.front().pos - roadSamples_.back().pos);
    }
}

void World::buildBranchesAndFeatures() {
    branches_.clear();
    speedTraps_.clear();
    terrainPads_.clear();
    const size_t total = roadSamples_.size();
    if (total < 16 || roadLength_ < 400.0f) return;

    // 1. Deterministic drivable Y-fork bypass loops every ~3.2 km:
    //    Splits tangentially off forkS, arcs ~34-42m outward, and merges cleanly back at rejoinS!
    const int numForks = 4;
    const float forkFracs[4] = { 0.14f, 0.44f, 0.64f, 0.92f };
    for (int f = 0; f < numForks; ++f) {
        float forkS = roadLength_ * forkFracs[f];
        float spanLen = 400.0f;
        float rejoinS = std::fmod(forkS + spanLen, roadLength_);
        float side = ((f & 1) == 0) ? 1.0f : -1.0f;
        float peakLat = 34.0f + static_cast<float>(f % 2) * 8.0f;

        RoadBranch br;
        br.forkS = forkS;
        br.rejoinS = rejoinS;
        br.side = side;
        constexpr int kSteps = 34;
        br.samples.reserve(kSteps);

        float accum = 0.0f;
        for (int i = 0; i < kSteps; ++i) {
            float t = static_cast<float>(i) / static_cast<float>(kSteps - 1);
            float mainS = forkS + spanLen * t;
            RoadSample ms = sampleAtDistance(mainS);

            // Smooth tangent split-and-merge bell curve: starts flush at main edge, swings ~34-42m out, rejoins flush!
            float bell = std::max(0.0f, std::sin(kPi * t));
            float latOff = side * (ms.halfWidth * 0.55f * (1.0f - bell) * 0.35f + peakLat * std::pow(bell, 1.25f));
            // Lift slightly at exact split/merge seam so ribbon never z-fights main curb
            float seamLift = (1.0f - smoothstep(0.0f, 0.12f, t)) * 0.05f + smoothstep(0.88f, 1.0f, t) * 0.05f;
            float baseH = baseTerrainHeight(ms.pos.x + ms.right.x * latOff, ms.pos.z + ms.right.z * latOff);
            float branchY = lerpf(ms.pos.y, std::max(ms.pos.y - 2.0f, baseH * 0.35f + ms.pos.y * 0.65f), bell * 0.55f) + seamLift;

            RoadSample rs;
            rs.pos = ms.pos + ms.right * latOff;
            rs.pos.y = branchY;
            rs.halfWidth = lerpf(ms.halfWidth * 0.68f, 5.4f, bell);
            rs.tangent = ms.tangent;
            rs.right = ms.right;
            rs.flags = 0x08u; // branch bypass spur
            if (i > 0) accum += length(rs.pos - br.samples.back().pos);
            rs.s = accum;
            br.samples.push_back(rs);
        }
        br.totalLength = accum;
        br.midPos = br.samples[kSteps / 2].pos;
        float maxR = 0.0f;
        for (size_t i = 0; i < br.samples.size(); ++i) {
            float d = length(br.samples[i].pos - br.midPos);
            if (d > maxR) maxR = d;
        }
        br.boundRadius = maxR + 68.0f;

        // Recompute smooth exact tangents & right vectors along the curved bypass
        for (size_t i = 0; i < br.samples.size(); ++i) {
            const Vec3& pPrev = br.samples[i > 0 ? i - 1 : i].pos;
            const Vec3& pNext = br.samples[i + 1 < br.samples.size() ? i + 1 : i].pos;
            Vec3 tang = normalize(pNext - pPrev);
            br.samples[i].tangent = tang;
            br.samples[i].right = normalize(cross(tang, Vec3{0.0f, 1.0f, 0.0f}));
        }
        branches_.push_back(std::move(br));
    }

    // 2. Seeded roadside radar speed traps placed on straightaways (skip tunnels & bridge towers)
    const int numTraps = 5;
    for (int t = 0; t < numTraps; ++t) {
        float baseFrac = 0.08f + static_cast<float>(t) * 0.19f;
        float trapS = roadLength_ * baseFrac;
        // Nudge slightly if too close to a tunnel or bridge span
        if (std::abs(trapS - roadLength_ * 0.34f) < 95.0f) trapS += 130.0f;
        if (std::abs(trapS - roadLength_ * 0.68f) < 95.0f) trapS += 130.0f;
        if (std::abs(trapS - bridgeSpanCenterS()) < 130.0f) trapS -= 160.0f;
        RoadSample ts = sampleAtDistance(trapS);
        speedTraps_.push_back({ts.pos, std::atan2(ts.tangent.x, ts.tangent.z), ts.s});
    }

    // 3. Level terrain pads beneath suspension bridge towers/anchors & skyline clusters
    //    so concrete anchor blocks and skyscrapers never sit embedded in steep slopes!
    const float bridgePads[5] = { -115.0f, -72.0f, 0.0f, 72.0f, 115.0f };
    for (float off : bridgePads) {
        RoadSample bs = sampleAtDistance(bridgeSpanCenterS() + off);
        terrainPads_.push_back({bs.pos.x, bs.pos.z, bs.pos.y - 0.55f, 22.0f, 52.0f});
    }

    // Skyline cluster anchor pads (exact same deterministic placement as generateChunkProps)
    for (size_t i = 0; i < total; i += 64) {
        const auto& s = roadSamples_[i];
        Biome b = biomeAt(s.pos.x, s.pos.z);
        if (b != Biome::Alpine && b != Biome::Volcanic && (i % 128 != 0)) continue;
        float side = ((i / 64) % 2 == 0) ? 1.0f : -1.0f;
        float distOut = 210.0f + hashToUnit(static_cast<uint32_t>(i) ^ seed_) * 110.0f;
        Vec3 sp = s.pos + s.right * (side * distOut);
        float padY = std::max(8.0f, baseTerrainHeight(sp.x, sp.z) * 0.72f + s.pos.y * 0.28f - 2.0f);
        terrainPads_.push_back({sp.x, sp.z, padY, 46.0f, 92.0f});
    }
}

void World::buildSpatialGrid() {
    roadGrid_.clear();
    const size_t total = roadSamples_.size();
    if (total < 2) return;

    // Insert every segment into any cell within its bounding box + blend margin
    constexpr float kMargin = 56.0f; // road carving & lamp/shoulder search radius
    for (size_t i = 0; i < total; ++i) {
        const auto& a = roadSamples_[i];
        const auto& b = roadSamples_[(i + 1) % total];
        float minX = std::min(a.pos.x, b.pos.x) - kMargin;
        float maxX = std::max(a.pos.x, b.pos.x) + kMargin;
        float minZ = std::min(a.pos.z, b.pos.z) - kMargin;
        float maxZ = std::max(a.pos.z, b.pos.z) + kMargin;

        int32_t gx0 = static_cast<int32_t>(std::floor(minX / kRoadCellSize));
        int32_t gx1 = static_cast<int32_t>(std::floor(maxX / kRoadCellSize));
        int32_t gz0 = static_cast<int32_t>(std::floor(minZ / kRoadCellSize));
        int32_t gz1 = static_cast<int32_t>(std::floor(maxZ / kRoadCellSize));

        for (int32_t gz = gz0; gz <= gz1; ++gz) {
            for (int32_t gx = gx0; gx <= gx1; ++gx) {
                roadGrid_[cellKey(gx, gz)].push_back(static_cast<uint32_t>(i));
            }
        }
    }
}

void World::biomeWeights(float x, float z, float outW[4]) const {
    // Broad quadrant biomes blended smoothly with domain-warped noise
    float warpX = fbm2D(x * 0.00018f, z * 0.00018f, seed_ + 17u, 3) * 900.0f;
    float warpZ = fbm2D(x * 0.00018f, z * 0.00018f, seed_ + 91u, 3) * 900.0f;
    float wx = x + warpX;
    float wz = z + warpZ;

    float east = smoothstep(-600.0f, 600.0f, wx);
    float north = smoothstep(-600.0f, 600.0f, wz);

    // Quadrant mapping:
    //  (-x, -z) Meadow   (+x, -z) Desert
    //  (-x, +z) Alpine   (+x, +z) Volcanic
    outW[0] = (1.0f - east) * (1.0f - north);
    outW[1] = east * (1.0f - north);
    outW[2] = (1.0f - east) * north;
    outW[3] = east * north;
}

Biome World::biomeAt(float x, float z) const {
    float w[4];
    biomeWeights(x, z, w);
    int best = 0;
    for (int i = 1; i < 4; ++i) {
        if (w[i] > w[best]) best = i;
    }
    return static_cast<Biome>(best);
}

float World::baseTerrainHeight(float x, float z) const {
    float w[4];
    biomeWeights(x, z, w);

    // Rolling continental hills + ridged mountain detail
    float macro = fbm2D(x * 0.00035f, z * 0.00035f, seed_ + 3u, 4);
    float mid   = fbm2D(x * 0.0014f,  z * 0.0014f,  seed_ + 31u, 4);
    float ridge = 1.0f - std::abs(fbm2D(x * 0.00075f, z * 0.00075f, seed_ + 73u, 4));
    ridge *= ridge;

    // Distinct silhouette per biome (smooth rounded desert mesas instead of hard stair-steps)
    float hMeadow   = 8.0f + macro * 22.0f + mid * 7.0f;
    float terraceRaw = ridge * 4.0f;
    float tFloor = std::floor(terraceRaw);
    float tSmooth = tFloor + smoothstep(0.15f, 0.85f, terraceRaw - tFloor);
    float hDesert   = 18.0f + macro * 28.0f + tSmooth * 7.5f + mid * 4.5f;
    float hAlpine   = 28.0f + macro * 45.0f + ridge * 135.0f + mid * 10.0f;
    float hVolcanic = 22.0f + macro * 36.0f + ridge * 165.0f + mid * 12.0f;

    float h = w[0] * hMeadow + w[1] * hDesert + w[2] * hAlpine + w[3] * hVolcanic;

    // Iconic distant volcano landmark in the volcanic quadrant (~3.9 km, +3.7 km)
    float vx = x - 3900.0f;
    float vz = z - 3700.0f;
    float vd = std::sqrt(vx * vx + vz * vz);
    if (vd < 2200.0f) {
        float cone = smoothstep(2200.0f, 380.0f, vd) * 420.0f;
        float crater = smoothstep(380.0f, 120.0f, vd) * 145.0f;
        h += cone - crater;
    }

    return std::max(0.0f, h);
}

RoadQuery World::queryRoad(float x, float z) const {
    RoadQuery best;
    const size_t total = roadSamples_.size();
    if (total < 2) return best;

    Vec2 p{x, z};
    int32_t gx = static_cast<int32_t>(std::floor(x / kRoadCellSize));
    int32_t gz = static_cast<int32_t>(std::floor(z / kRoadCellSize));
    auto it = roadGrid_.find(cellKey(gx, gz));
    if (it != roadGrid_.end()) {
        for (uint32_t idx : it->second) {
            const auto& a = roadSamples_[idx];
            const auto& b = roadSamples_[(idx + 1) % total];
            float t = 0.0f;
            float dSq = pointToSegmentDistSq(p, {a.pos.x, a.pos.z}, {b.pos.x, b.pos.z}, t);
            if (dSq < best.distSq) {
                best.valid = true;
                best.isBranch = false;
                best.branchIdx = -1;
                best.distSq = dSq;
                best.closestPos = lerp(a.pos, b.pos, t);
                best.roadY = best.closestPos.y;
                best.halfWidth = lerpf(a.halfWidth, b.halfWidth, t);
                best.tangent = normalize(lerp(a.tangent, b.tangent, t));
                best.right = normalize(cross(best.tangent, Vec3{0.0f, 1.0f, 0.0f}));
                float segLen = length(b.pos - a.pos);
                best.s = a.s + segLen * t;
                best.flags = a.flags;
            }
        }
    }

    // Check drivable Y-fork bypass loops so player physics gets full grip/crown/curbs on exits!
    for (int bi = 0; bi < static_cast<int>(branches_.size()); ++bi) {
        const auto& br = branches_[bi];
        if (br.samples.size() < 2) continue;
        float mdx = x - br.midPos.x;
        float mdz = z - br.midPos.z;
        if (mdx * mdx + mdz * mdz > br.boundRadius * br.boundRadius) continue;

        for (size_t i = 0; i + 1 < br.samples.size(); ++i) {
            const auto& a = br.samples[i];
            const auto& b = br.samples[i + 1];
            float t = 0.0f;
            float dSq = pointToSegmentDistSq(p, {a.pos.x, a.pos.z}, {b.pos.x, b.pos.z}, t);
            // Slightly prefer main highway only when directly overlapping inside the throat
            float effDistSq = best.valid ? (dSq + 0.05f) : dSq;
            if (effDistSq < best.distSq) {
                best.valid = true;
                best.isBranch = true;
                best.branchIdx = bi;
                best.distSq = dSq;
                best.closestPos = lerp(a.pos, b.pos, t);
                best.roadY = best.closestPos.y;
                best.halfWidth = lerpf(a.halfWidth, b.halfWidth, t);
                best.tangent = normalize(lerp(a.tangent, b.tangent, t));
                best.right = normalize(cross(best.tangent, Vec3{0.0f, 1.0f, 0.0f}));
                best.branchS = lerpf(a.s, b.s, t);
                float frac = (br.totalLength > 1e-3f) ? clampf(best.branchS / br.totalLength, 0.0f, 1.0f) : 0.0f;
                best.s = std::fmod(br.forkS + 400.0f * frac, roadLength_);
                best.flags = a.flags;
            }
        }
    }

    if (best.valid) {
        best.dist = std::sqrt(best.distSq);
        Vec3 diff{x - best.closestPos.x, 0.0f, z - best.closestPos.z};
        best.signedOffset = dot(diff, best.right);
    }
    return best;
}

float World::terrainHeight(float x, float z) const {
    float h = baseTerrainHeight(x, z);

    // 1. Level terrain pads beneath suspension bridge abutments & skyline clusters (eliminates steep slope clipping!)
    for (const auto& pad : terrainPads_) {
        float dx = x - pad.x;
        float dz = z - pad.z;
        float dSq = dx * dx + dz * dz;
        if (dSq < pad.outerR * pad.outerR) {
            float d = std::sqrt(dSq);
            float blend = 1.0f - smoothstep(pad.innerR, pad.outerR, d);
            h = lerpf(h, pad.y, blend);
        }
    }

    // 2. Carve gently along Y-fork bypass loops so spur ribbons sit cleanly on terrain
    for (const auto& br : branches_) {
        if (br.samples.size() < 2) continue;
        float mdx = x - br.midPos.x;
        float mdz = z - br.midPos.z;
        if (mdx * mdx + mdz * mdz > br.boundRadius * br.boundRadius) continue;

        Vec2 p{x, z};
        float bestDistSq = 1e30f;
        float bestY = h;
        float bestHw = 6.0f;
        for (size_t i = 0; i + 1 < br.samples.size(); ++i) {
            float t = 0.0f;
            float dSq = pointToSegmentDistSq(p, {br.samples[i].pos.x, br.samples[i].pos.z},
                                             {br.samples[i + 1].pos.x, br.samples[i + 1].pos.z}, t);
            if (dSq < bestDistSq) {
                bestDistSq = dSq;
                bestY = lerpf(br.samples[i].pos.y, br.samples[i + 1].pos.y, t);
                bestHw = lerpf(br.samples[i].halfWidth, br.samples[i + 1].halfWidth, t);
            }
        }
        float outer = bestHw + 32.0f;
        if (bestDistSq < outer * outer) {
            float d = std::sqrt(bestDistSq);
            float blend = 1.0f - smoothstep(bestHw + 6.0f, outer, d);
            h = lerpf(h, bestY - 0.36f, blend);
        }
    }

    // 3. Main highway loop carving (highest priority so highway shoulders are always flush)
    RoadQuery rq = queryRoad(x, z);
    if (!rq.valid) return h;

    // Smoothly carve/bank terrain to match highway elevation with a wide flat shoulder
    // so 8m-spaced terrain triangles never poke through curbs in steep canyon cuts.
    float inner = rq.halfWidth + 10.5f;
    float outer = rq.halfWidth + 54.0f;
    if (rq.dist < outer) {
        float blend = 1.0f - smoothstep(inner, outer, rq.dist);
        float targetY = rq.roadY - 0.42f;
        h = lerpf(h, targetY, blend);
    }
    return h;
}

Vec3 World::terrainNormal(float x, float z, float eps) const {
    float hl = terrainHeight(x - eps, z);
    float hr = terrainHeight(x + eps, z);
    float hd = terrainHeight(x, z - eps);
    float hu = terrainHeight(x, z + eps);
    return normalize(Vec3{hl - hr, 2.0f * eps, hd - hu});
}

float World::tunnelFactorAt(float x, float z) const {
    if (roadLength_ < 200.0f) return 0.0f;
    RoadQuery rq = queryRoad(x, z);
    if (!rq.valid || rq.dist > rq.halfWidth + 2.5f) return 0.0f;
    // Two scenic highway tunnel corridors (~100 m long each)
    const float centers[2] = { roadLength_ * 0.34f, roadLength_ * 0.68f };
    float best = 0.0f;
    for (float cS : centers) {
        float ds = std::abs(std::fmod(rq.s - cS + roadLength_ * 1.5f, roadLength_) - roadLength_ * 0.5f);
        float f = 1.0f - smoothstep(38.0f, 56.0f, ds);
        if (f > best) best = f;
    }
    return best;
}

void World::generateChunkProps(int32_t cx, int32_t cz,
                               std::vector<PropInstance>& outTrees,
                               std::vector<PropInstance>& outRocks,
                               std::vector<PropInstance>& outLamps,
                               std::vector<PropInstance>* outBuildings,
                               std::vector<PropInstance>* outGantries,
                               std::vector<PropInstance>* outBollards,
                               std::vector<PropInstance>* outBridges,
                               std::vector<PropInstance>* outTunnels,
                               std::vector<PropInstance>* outSkylines,
                               std::vector<PropInstance>* outSpeedTraps) const {
    outTrees.clear();
    outRocks.clear();
    outLamps.clear();
    if (outBuildings)  outBuildings->clear();
    if (outGantries)   outGantries->clear();
    if (outBollards)   outBollards->clear();
    if (outBridges)    outBridges->clear();
    if (outTunnels)    outTunnels->clear();
    if (outSkylines)   outSkylines->clear();
    if (outSpeedTraps) outSpeedTraps->clear();

    if (!isValidChunk(cx, cz)) return;

    float minX = static_cast<float>(cx) * kChunkSize;
    float minZ = static_cast<float>(cz) * kChunkSize;
    Rng rng(hashCoords(cx, cz, seed_ ^ 0xA5A51234u));

    // 1. Scatter trees & boulders deterministically based on biome (zero disk storage!)
    constexpr int kCandidates = 52;
    for (int i = 0; i < kCandidates; ++i) {
        float x = minX + rng.range(2.0f, kChunkSize - 2.0f);
        float z = minZ + rng.range(2.0f, kChunkSize - 2.0f);
        float yaw = rng.range(0.0f, kTwoPi);
        float scale = rng.range(0.75f, 1.65f);
        uint8_t tint = static_cast<uint8_t>(rng.nextU32() & 0xFFu);

        // Keep road & ditches completely clear
        RoadQuery rq = queryRoad(x, z);
        if (rq.valid && rq.dist < rq.halfWidth + 8.5f) continue;

        float y = terrainHeight(x, z);
        Vec3 n = terrainNormal(x, z);
        if (n.y < 0.72f) continue; // avoid sheer cliffs

        auto groundedRockY = [&](float rx, float rz, float rScale) -> float {
            float rad = 1.15f * rScale;
            float my = terrainHeight(rx, rz);
            my = std::min(my, terrainHeight(rx + rad, rz));
            my = std::min(my, terrainHeight(rx - rad, rz));
            my = std::min(my, terrainHeight(rx, rz + rad));
            my = std::min(my, terrainHeight(rx, rz - rad));
            return my - 0.32f;
        };

        Biome b = biomeAt(x, z);
        if (b == Biome::Meadow) {
            if (rng.nextFloat() < 0.85f && y < 140.0f) {
                outTrees.push_back({{x, y - 0.18f, z}, yaw, scale * 0.98f, 0, tint});
            } else {
                float rs = scale * 0.9f;
                outRocks.push_back({{x, groundedRockY(x, z, rs), z}, yaw, rs, 1, tint});
            }
        } else if (b == Biome::Desert) { // Red Canyon
            if (rng.nextFloat() < 0.62f) {
                float rs = scale * 1.55f;
                outRocks.push_back({{x, groundedRockY(x, z, rs), z}, yaw, rs, 1, tint});
            }
        } else if (b == Biome::Alpine) { // Neon City Expressway (sparse park trees)
            if (rng.nextFloat() < 0.26f) {
                outTrees.push_back({{x, y - 0.18f, z}, yaw, scale * 0.85f, 0, tint});
            }
        } else { // Industrial / Bridge Zone
            if (rng.nextFloat() < 0.42f) {
                float rs = scale * 1.35f;
                outRocks.push_back({{x, groundedRockY(x, z, rs), z}, yaw, rs, 1, tint});
            }
        }
    }

    // 2. Tightly spaced roadside reflector bollards (every ~12.5m on BOTH curbs -> strong peripheral optical flow!)
    const size_t total = roadSamples_.size();
    if (outBollards) {
        for (size_t i = 0; i < total; ++i) {
            const auto& s = roadSamples_[i];
            for (int bs = -1; bs <= 1; bs += 2) {
                float side = static_cast<float>(bs);
                Vec3 p = s.pos + s.right * (side * (s.halfWidth + 1.25f));
                if (p.x >= minX && p.x < minX + kChunkSize && p.z >= minZ && p.z < minZ + kChunkSize) {
                    float yaw = std::atan2(s.tangent.x, s.tangent.z);
                    outBollards->push_back({{p.x, p.y + 0.08f, p.z}, yaw, 1.0f, 5, 0});
                }
            }
        }
    }

    // 3. Roadside streetlamps, biome-weighted buildings, overhead gantries & scale landmarks
    for (size_t i = 0; i < total; i += 4) { // every ~45 m along highway
        const auto& s = roadSamples_[i];
        if ((s.flags & 0x04u) == 0) continue;
        float side = ((i / 4) % 2 == 0) ? 1.0f : -1.0f;
        Vec3 p = s.pos + s.right * (side * (s.halfWidth + 1.9f));
        if (p.x >= minX && p.x < minX + kChunkSize && p.z >= minZ && p.z < minZ + kChunkSize) {
            float yaw = std::atan2(s.right.x * -side, s.right.z * -side);
            outLamps.push_back({{p.x, p.y, p.z}, yaw, 1.0f, 2, 0});
        }

        // Overhead highway gantry trusses every ~175 m (skip inside tunnels!)
        if (outGantries && (i % 16 == 0) && tunnelFactorAt(s.pos.x, s.pos.z) < 0.1f) {
            if (s.pos.x >= minX && s.pos.x < minX + kChunkSize &&
                s.pos.z >= minZ && s.pos.z < minZ + kChunkSize) {
                float yaw = std::atan2(s.tangent.x, s.tangent.z);
                float gScale = clampf((s.halfWidth + 1.8f) / 11.2f, 0.72f, 1.05f);
                outGantries->push_back({{s.pos.x, s.pos.y, s.pos.z}, yaw, gScale, 4, 0});
            }
        }

        // Biome-weighted roadside buildings (dense in Neon City & Industrial, sparse in Canyon/Meadow)
        if (outBuildings && (i % 8 == 0)) {
            Biome bRoad = biomeAt(s.pos.x, s.pos.z);
            int thresh = (bRoad == Biome::Alpine) ? 1 : ((bRoad == Biome::Volcanic) ? 3 : 6);
            for (int bs = -1; bs <= 1; bs += 2) {
                uint32_t h = hashU32(static_cast<uint32_t>(i * 131 + (bs > 0 ? 7 : 31)) ^ seed_);
                if (static_cast<int>(h & 0x07u) < thresh) continue;
                float latOff = s.halfWidth + 24.0f + static_cast<float>((h >> 4) & 0x0Fu) * 1.4f;
                Vec3 bp = s.pos + s.right * (static_cast<float>(bs) * latOff);
                if (bp.x >= minX && bp.x < minX + kChunkSize &&
                    bp.z >= minZ && bp.z < minZ + kChunkSize) {
                    float by = terrainHeight(bp.x, bp.z);
                    Vec3 bn = terrainNormal(bp.x, bp.z);
                    if (bn.y > 0.78f) {
                        float yaw = std::atan2(s.tangent.x, s.tangent.z) + (bs > 0 ? kPi * 0.5f : -kPi * 0.5f);
                        float baseSc = (bRoad == Biome::Alpine) ? 1.15f : 0.72f;
                        float sc = baseSc + static_cast<float>((h >> 8) & 0xFFu) / 255.0f * 1.15f;
                        uint8_t tint = static_cast<uint8_t>((h >> 16) & 0xFFu);
                        outBuildings->push_back({{bp.x, by - 0.6f, bp.z}, yaw, sc, 3, tint});
                    }
                }
            }
        }
    }

    // 4. Massive scale landmarks anchored deterministically to the highway spline:
    //    - Suspension Bridge Towers with sweeping catenary cables (Industrial/Bridge zone)
    //    - Overhead Highway Tunnels with glowing ceiling strips (2 iconic ~100m stretches)
    //    - Distant Skyline Clusters beyond roadside hills (parallax depth!)
    auto inThisChunk = [&](const Vec3& pt) {
        return pt.x >= minX && pt.x < minX + kChunkSize && pt.z >= minZ && pt.z < minZ + kChunkSize;
    };

    if (outBridges && roadLength_ > 400.0f) {
        const float bOffsets[2] = { -72.0f, 72.0f };
        for (float off : bOffsets) {
            RoadSample bs = sampleAtDistance(bridgeSpanCenterS() + off);
            if (inThisChunk(bs.pos)) {
                float yaw = std::atan2(bs.tangent.x, bs.tangent.z);
                float sc = clampf((bs.halfWidth + 2.4f) / 10.6f, 0.85f, 1.15f);
                outBridges->push_back({{bs.pos.x, bs.pos.y, bs.pos.z}, yaw, sc, 6, 0});
            }
        }
    }

    if (outTunnels && roadLength_ > 400.0f) {
        const float tCenters[2] = { roadLength_ * 0.34f, roadLength_ * 0.68f };
        for (float cS : tCenters) {
            for (int k = -3; k <= 3; ++k) {
                RoadSample ts = sampleAtDistance(cS + static_cast<float>(k) * 14.0f);
                if (inThisChunk(ts.pos)) {
                    float yaw = std::atan2(ts.tangent.x, ts.tangent.z);
                    float sc = clampf((ts.halfWidth + 2.2f) / 9.8f, 0.88f, 1.12f);
                    outTunnels->push_back({{ts.pos.x, ts.pos.y, ts.pos.z}, yaw, sc, 7, 0});
                }
            }
        }
    }

    if (outSkylines) {
        // Place towering skyline clusters cleanly on their flattened terrain pads for parallax depth
        for (size_t i = 0; i < total; i += 64) {
            const auto& s = roadSamples_[i];
            Biome b = biomeAt(s.pos.x, s.pos.z);
            if (b != Biome::Alpine && b != Biome::Volcanic && (i % 128 != 0)) continue;
            float side = ((i / 64) % 2 == 0) ? 1.0f : -1.0f;
            float distOut = 210.0f + hashToUnit(static_cast<uint32_t>(i) ^ seed_) * 110.0f;
            Vec3 sp = s.pos + s.right * (side * distOut);
            if (inThisChunk(sp)) {
                float sy = terrainHeight(sp.x, sp.z) - 0.6f;
                float yaw = std::atan2(s.tangent.x, s.tangent.z);
                float sc = (b == Biome::Alpine) ? 1.18f : 0.92f;
                outSkylines->push_back({{sp.x, sy, sp.z}, yaw, sc, 8, static_cast<uint8_t>((i * 17) & 0xFFu)});
            }
        }
    }

    if (outSpeedTraps) {
        for (const auto& trap : speedTraps_) {
            if (inThisChunk(trap.pos)) {
                outSpeedTraps->push_back({trap.pos, trap.yaw, 1.0f, 9, 0});
            }
        }
    }
}

RoadSample World::sampleAtDistance(float s) const {
    if (roadSamples_.empty()) return {};
    if (roadSamples_.size() == 1 || roadLength_ <= 1e-3f) return roadSamples_.front();
    float wrapped = std::fmod(s, roadLength_);
    if (wrapped < 0.0f) wrapped += roadLength_;

    const size_t n = roadSamples_.size();
    // Binary search for segment [idx, idx+1] containing wrapped distance
    size_t lo = 0, hi = n - 1;
    while (lo < hi) {
        size_t mid = (lo + hi + 1) >> 1;
        if (roadSamples_[mid].s <= wrapped) lo = mid;
        else hi = mid - 1;
    }

    const RoadSample& a = roadSamples_[lo];
    const RoadSample& b = roadSamples_[(lo + 1) % n];
    float segLen = (lo + 1 < n) ? (b.s - a.s) : (roadLength_ - a.s);
    float t = (segLen > 1e-4f) ? clampf((wrapped - a.s) / segLen, 0.0f, 1.0f) : 0.0f;

    RoadSample out;
    out.pos = lerp(a.pos, b.pos, t);
    out.tangent = normalize(lerp(a.tangent, b.tangent, t));
    out.right = normalize(cross(out.tangent, Vec3{0.0f, 1.0f, 0.0f}));
    out.halfWidth = lerpf(a.halfWidth, b.halfWidth, t);
    out.s = wrapped;
    out.flags = a.flags;
    return out;
}

RoadSample World::sampleBranchAtDistance(int branchIdx, float bs) const {
    if (branchIdx < 0 || branchIdx >= static_cast<int>(branches_.size())) return {};
    const auto& br = branches_[branchIdx];
    const size_t n = br.samples.size();
    if (n == 0) return {};
    if (n == 1 || br.totalLength <= 1e-3f) return br.samples.front();
    float clamped = clampf(bs, 0.0f, br.totalLength);
    size_t lo = 0, hi = n - 1;
    while (lo < hi) {
        size_t mid = (lo + hi + 1) >> 1;
        if (br.samples[mid].s <= clamped) lo = mid;
        else hi = mid - 1;
    }
    if (lo + 1 >= n) return br.samples.back();
    const RoadSample& a = br.samples[lo];
    const RoadSample& b = br.samples[lo + 1];
    float segLen = b.s - a.s;
    float t = (segLen > 1e-4f) ? clampf((clamped - a.s) / segLen, 0.0f, 1.0f) : 0.0f;
    RoadSample out;
    out.pos = lerp(a.pos, b.pos, t);
    out.tangent = normalize(lerp(a.tangent, b.tangent, t));
    out.right = normalize(cross(out.tangent, Vec3{0.0f, 1.0f, 0.0f}));
    out.halfWidth = lerpf(a.halfWidth, b.halfWidth, t);
    out.s = clamped;
    out.flags = a.flags;
    return out;
}

size_t World::memoryBytes() const {
    size_t bytes = sizeof(*this);
    bytes += controlPoints_.capacity() * sizeof(RoadControlPoint);
    bytes += roadSamples_.capacity() * sizeof(RoadSample);
    bytes += speedTraps_.capacity() * sizeof(SpeedTrap);
    bytes += terrainPads_.capacity() * sizeof(TerrainPad);
    for (const auto& br : branches_) {
        bytes += sizeof(br) + br.samples.capacity() * sizeof(RoadSample);
    }
    bytes += roadGrid_.bucket_count() * sizeof(void*);
    for (const auto& kv : roadGrid_) {
        bytes += sizeof(kv.first) + sizeof(kv.second) + kv.second.capacity() * sizeof(uint32_t);
    }
    return bytes;
}

} // namespace orr
