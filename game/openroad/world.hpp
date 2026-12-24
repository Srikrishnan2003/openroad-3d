#pragma once

#include "engine/core/binary_pack.hpp"
#include "engine/core/math.hpp"
#include "engine/core/road_types.hpp"

#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>

namespace orr {

constexpr float kWorldHalfSize = 16384.0f;          // -16.384 km to +16.384 km
constexpr float kWorldSize = kWorldHalfSize * 2.0f; // 32.768 km x 32.768 km (~1,073 km^2)
constexpr float kChunkSize = 256.0f;                // 256 m x 256 m per chunk
constexpr int kChunksPerAxis = 128;                 // 128 x 128 = 16,384 chunks total
constexpr int kTotalWorldChunks = kChunksPerAxis * kChunksPerAxis;
constexpr int kChunkVerts = 33;                     // 32x32 quads per chunk

enum class Biome : uint8_t {
    Meadow = 0,
    Desert = 1,
    Alpine = 2,
    Volcanic = 3,
};

inline const char* biomeName(Biome b) {
    switch (b) {
        case Biome::Meadow:   return "COASTAL MEADOW";
        case Biome::Desert:   return "RED CANYON";
        case Biome::Alpine:   return "NEON CITY EXPRESSWAY";
        case Biome::Volcanic: return "INDUSTRIAL BRIDGE";
    }
    return "UNKNOWN";
}

struct RoadSample {
    Vec3 pos;
    Vec3 tangent;
    Vec3 right;
    float halfWidth = 9.0f;
    float s = 0.0f;       // cumulative distance along loop (meters)
    uint8_t flags = 0;
};

struct RoadQuery {
    bool valid = false;
    bool isBranch = false;
    int branchIdx = -1;
    float branchS = 0.0f;
    float distSq = 1e30f;
    float dist = 1e15f;
    float signedOffset = 0.0f; // +right, -left
    float roadY = 0.0f;
    float halfWidth = 9.0f;
    float s = 0.0f;
    Vec3 closestPos{};
    Vec3 tangent{0.0f, 0.0f, 1.0f};
    Vec3 right{1.0f, 0.0f, 0.0f};
    uint8_t flags = 0;
};

struct PropInstance {
    Vec3 pos;
    float yaw = 0.0f;
    float scale = 1.0f;
    uint8_t kind = 0; // 0=tree, 1=rock, 2=lamp, 3=bldg, 4=gantry, 5=bollard, 6=bridgeTower, 7=tunnelArch, 8=skyline, 9=speedTrap
    uint8_t tint = 0; // 0..255 compact variation
};

// Deterministic drivable Y-fork bypass spur (splits from forkS, merges cleanly back at rejoinS!)
struct RoadBranch {
    float forkS = 0.0f;
    float rejoinS = 0.0f;
    float side = 1.0f; // +1 right, -1 left
    float totalLength = 0.0f;
    Vec3 midPos{};
    float boundRadius = 280.0f;
    std::vector<RoadSample> samples;
};

// Seeded roadside radar speed-trap gate placed on straightaways
struct SpeedTrap {
    Vec3 pos{};
    float yaw = 0.0f;
    float s = 0.0f;
};

// Cached level ground pad so bridge anchors & skyline clusters sit flush (never clipped in slopes)
struct TerrainPad {
    float x = 0.0f;
    float z = 0.0f;
    float y = 0.0f;
    float innerR = 24.0f;
    float outerR = 48.0f;
};

class World {
public:
    World();

    void initDefault(uint32_t seed = 0x2026C0DEu);
    void initFromControlPoints(uint32_t seed, const std::vector<RoadControlPoint>& cps);

    uint32_t seed() const { return seed_; }
    const std::vector<RoadControlPoint>& controlPoints() const { return controlPoints_; }
    const std::vector<RoadSample>& roadSamples() const { return roadSamples_; }
    const std::vector<RoadBranch>& branches() const { return branches_; }
    const std::vector<SpeedTrap>& speedTraps() const { return speedTraps_; }
    const std::vector<TerrainPad>& terrainPads() const { return terrainPads_; }
    float roadTotalLength() const { return roadLength_; }

    // Continuous procedural biome & terrain height across the entire 32.7 x 32.7 km world
    float baseTerrainHeight(float x, float z) const;
    float terrainHeight(float x, float z) const;
    Vec3 terrainNormal(float x, float z, float eps = 2.0f) const;
    Biome biomeAt(float x, float z) const;
    // Returns 4 biome weights (meadow, red canyon, neon city, industrial/bridge) summing to 1.0
    void biomeWeights(float x, float z, float outW[4]) const;

    // Smooth [0..1] blend indicating whether the camera/car is inside a highway tunnel stretch
    float tunnelFactorAt(float x, float z) const;
    float bridgeSpanCenterS() const { return roadLength_ * 0.84f; }
    float tunnelSpanCenterS() const { return roadLength_ * 0.34f; }

    // Fast spatial-hashed query against the closed-loop highway spline AND Y-fork bypasses
    RoadQuery queryRoad(float x, float z) const;

    // Deterministic prop & scale-landmark generation inside one 256m x 256m chunk
    void generateChunkProps(int32_t cx, int32_t cz,
                            std::vector<PropInstance>& outTrees,
                            std::vector<PropInstance>& outRocks,
                            std::vector<PropInstance>& outLamps,
                            std::vector<PropInstance>* outBuildings = nullptr,
                            std::vector<PropInstance>* outGantries = nullptr,
                            std::vector<PropInstance>* outBollards = nullptr,
                            std::vector<PropInstance>* outBridges = nullptr,
                            std::vector<PropInstance>* outTunnels = nullptr,
                            std::vector<PropInstance>* outSkylines = nullptr,
                            std::vector<PropInstance>* outSpeedTraps = nullptr) const;

    // Helpers for spawning/resetting the car or guiding AI cleanly along highway or Y-fork bypasses
    RoadSample sampleAtDistance(float s) const;
    RoadSample sampleBranchAtDistance(int branchIdx, float bs) const;

    static int32_t worldToChunk(float coord) {
        return static_cast<int32_t>(std::floor(coord / kChunkSize));
    }

    static bool isValidChunk(int32_t cx, int32_t cz) {
        return cx >= -kChunksPerAxis / 2 && cx < kChunksPerAxis / 2 &&
               cz >= -kChunksPerAxis / 2 && cz < kChunksPerAxis / 2;
    }

    size_t memoryBytes() const;

private:
    void rebuildSpline();
    void buildBranchesAndFeatures();
    void buildSpatialGrid();

    uint32_t seed_ = 0x2026C0DEu;
    std::vector<RoadControlPoint> controlPoints_;
    std::vector<RoadSample> roadSamples_;
    std::vector<RoadBranch> branches_;
    std::vector<SpeedTrap> speedTraps_;
    std::vector<TerrainPad> terrainPads_;
    float roadLength_ = 0.0f;

    // Spatial hash mapping chunk-sized 128m cells to nearby road segment indices
    static constexpr float kRoadCellSize = 128.0f;
    static uint64_t cellKey(int32_t gx, int32_t gz) {
        return (static_cast<uint64_t>(static_cast<uint32_t>(gx)) << 32) |
               static_cast<uint64_t>(static_cast<uint32_t>(gz));
    }
    std::unordered_map<uint64_t, std::vector<uint32_t>> roadGrid_;
};

inline bool saveWorldFile(const std::string& path, const World& world, PackStats* outStats = nullptr) {
    auto blob = packWorldBinary(world.seed(), world.controlPoints());
    if (!writeBinaryFile(path, blob)) return false;
    if (outStats) *outStats = computePackStats(world.controlPoints(), blob.size(), kTotalWorldChunks, kChunkVerts);
    return true;
}

inline bool loadWorldFile(const std::string& path, World& world, PackStats* outStats = nullptr, std::string* outErr = nullptr) {
    std::vector<uint8_t> blob;
    if (!readBinaryFile(path, blob, outErr)) return false;
    uint32_t seed = 0;
    std::vector<RoadControlPoint> cps;
    if (!unpackWorldBinary(blob, seed, cps, outErr)) return false;
    world.initFromControlPoints(seed, cps);
    if (outStats) *outStats = computePackStats(cps, blob.size(), kTotalWorldChunks, kChunkVerts);
    return true;
}

} // namespace orr
