#pragma once

#include "engine/core/binary_pack.hpp"
#include "engine/core/chunk_pool.hpp"
#include "engine/core/fixed_loop.hpp"
#include "engine/gfx/gl_loader.hpp"
#include "engine/input/touch_layout.hpp"
#include "game/openroad/physics.hpp"
#include "game/openroad/traffic.hpp"
#include "game/openroad/world.hpp"

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace orr {

enum class Weather : uint8_t {
    Clear = 0,
    Rain  = 1,
    Snow  = 2,
};

inline const char* weatherName(Weather w) {
    switch (w) {
        case Weather::Clear: return "CLEAR";
        case Weather::Rain:  return "RAIN";
        case Weather::Snow:  return "SNOW";
    }
    return "CLEAR";
}

struct PostProcessConfig {
    bool radialBlur = true;
    bool speedLines = true;
    bool highSpeedGrade = true;
};

struct PropGpuInstance {
    float x, y, z;
    float yaw, scale;
    float tint;
};

struct ChunkGpuData {
    GLuint vao = 0;
    GLuint vbo = 0;
    std::vector<PropGpuInstance> trees;
    std::vector<PropGpuInstance> rocks;
    std::vector<PropGpuInstance> lamps;
    std::vector<PropGpuInstance> buildings;
    std::vector<PropGpuInstance> gantries;
    std::vector<PropGpuInstance> bollards;
    std::vector<PropGpuInstance> bridges;
    std::vector<PropGpuInstance> tunnels;
    std::vector<PropGpuInstance> skylines;
    std::vector<PropGpuInstance> speedTraps;
};

struct Telemetry {
    float fps = 60.0f;
    float timeOfDayHours = 16.5f; // 0..24
    float elapsedSec = 0.0f;
    int camMode = 0;              // 0 chase, 1 hood, 2 high scenic
    Weather weather = Weather::Clear;
    bool autoWeather = true;      // dynamic unpredictable weather running automatically in-run
    float wetness = 0.0f;         // 0..1 smooth wet road reflection blend
    float snowCover = 0.0f;       // 0..1 smooth snow dusting blend
    float weatherIntensity = 0.0f;// 0..1 active rain/snow particles
    float lightningFlash = 0.0f;  // 0..1 rain-storm lightning flash intensity
    bool showHud = true;
    bool touchUi = false;
    bool gyroEnabled = false;
    float gyroSteer = 0.0f;       // -1..+1 live filtered tilt steering
    TouchState touch{};
    bool brakeHeld = false;
    bool driftHeld = false;
    bool boostHeld = false;
    bool audioActive = false;
    size_t exeBytes = 0;
    PackStats packStats{};
};

class Renderer {
public:
    bool init(const World& world);
    void shutdown();

    void resetEffects();
    void updateEffects(const CarState& car, const World& world, bool brakeOrDrift, bool boost, float dt, float wetness = 0.0f);
    void updateTrafficEffects(const TrafficSystem& traffic, const CarState& car, float wetness, float dt);
    void syncTrafficDrops(TrafficSystem& traffic);
    void triggerNearMiss(float strength, float side);
    void spawnImpactFX(const Vec3& pos, const Vec3& normal, float strength);
    void spawnContactSparks(const Vec3& pos, const Vec3& normal, float strength);
    void triggerMicroHitstop(float sec);
    // Returns simulation timeScale (0.0 hitstop -> 0.25 slow-mo -> 1.0 normal) for Impact Time!
    float updateCrashState(const CarState& car, float realDt, bool cancelPressed);
    bool crashActive() const { return crashTimer_ > 0.0f; }
    float crashTimeScale() const { return crashTimeScale_; }
    float radialBlurStrength() const { return radialBlurStrength_; }
    void cancelCrash() { crashTimer_ = 0.0f; crashTimeScale_ = 1.0f; microHitstopTimer_ = 0.0f; }

    void setPostProcess(const PostProcessConfig& cfg) { postProcess_ = cfg; }
    const PostProcessConfig& postProcess() const { return postProcess_; }
    uint64_t floatingOriginRebases() const { return origin_.rebaseCount; }
    // Shared crash-cam bollard clearance & road-center lateral bias helper (also unit-tested!)
    static Vec3 clampCrashCamPos(const World& world, const CarState& car, Vec3 desiredPos);

    void render(const World& world, const CarState& car, const TrafficSystem* traffic,
                const Telemetry& tel, int width, int height, uint64_t frameIndex);

    // Dumps the current OpenGL framebuffer to a binary PPM image (for automated visual checks)
    static bool saveScreenshotPPM(const std::string& path, int width, int height);

    int loadedChunks() const { return chunks_.occupiedCount(); }
    size_t chunkPoolRamBytes() const;
    size_t fxPoolRamBytes() const;
    int activeTreeCount() const { return treeCount_; }
    int activeRockCount() const { return rockCount_; }
    int activeLampCount() const { return lampCount_; }
    int activeSkidCount() const { return skidCount_; }
    int activeSmokeCount() const { return smokeAlive_; }
    size_t gpuTerrainBytes() const { return gpuTerrainBytes_; }
    size_t gpuPropInstanceBytes() const { return gpuPropBytes_; }
    size_t heroCarTris() const { return heroCarTris_; }
    size_t trafficHatchTris() const { return trafficHatchTris_; }
    size_t trafficSedanTris() const { return trafficSedanTris_; }
    size_t trafficVanTris() const { return trafficVanTris_; }

private:
    struct GpuMesh {
        GLuint vao = 0;
        GLuint vbo = 0;
        GLuint ebo = 0;
        GLsizei indexCount = 0;
        GLuint instanceVbo = 0;
    };

    struct HudVertex {
        float x, y;
        float r, g, b, a;
    };

    struct FxVertex {
        float x, y, z;
        float u, v;
        float r, g, b, a;
    };

    struct SkidSeg {
        Vec3 a, b;
        Vec3 right;
        float alpha = 0.0f;
    };

    struct SmokePuff {
        Vec3 pos, vel;
        float size = 0.5f;
        float age = 0.0f;
        float life = 1.0f;
        uint8_t kind = 0; // 0=smoke, 1=dust, 2=boost flame, 3=rain spray mist, 4=exhaust soot, 5=upshift flame pop
        bool alive = false;
    };

    struct Spark {
        Vec3 pos, vel;
        float age = 0.0f;
        float life = 0.6f;
        bool alive = false;
    };

    struct DebrisShard {
        Vec3 pos, vel;
        float angle = 0.0f;
        float angVel = 0.0f;
        float size = 0.14f;
        float age = 0.0f;
        float life = 1.5f;
        bool alive = false;
    };

    enum class DetachedPartKind : uint8_t {
        HeroHood = 0,
        HeroFrontBumper = 1,
        HeroRearBumper = 2,
        TrafficBumper = 3,
    };

    struct DetachedPart {
        DetachedPartKind kind = DetachedPartKind::HeroFrontBumper;
        Vec3 pos{};
        Vec3 vel{};
        Vec3 rot{};    // Euler pitch, yaw, roll (rad)
        Vec3 angVel{};
        Vec3 tint{1.0f, 1.0f, 1.0f};
        float age = 0.0f;
        float life = 5.8f;
        bool alive = false;
    };

    static constexpr int kMaxSkids = 512;
    static constexpr int kMaxSmoke = 192;
    static constexpr int kMaxSparks = 64;
    static constexpr int kMaxDebris = 24;
    static constexpr int kMaxDetachedParts = 12;

    static constexpr size_t kChunkMaxTrees     = 64;
    static constexpr size_t kChunkMaxRocks     = 64;
    static constexpr size_t kChunkMaxLamps     = 24;
    static constexpr size_t kChunkMaxBuildings = 24;
    static constexpr size_t kChunkMaxGantries  = 12;
    static constexpr size_t kChunkMaxBollards  = 96;
    static constexpr size_t kChunkMaxBridges   = 4;
    static constexpr size_t kChunkMaxTunnels   = 12;
    static constexpr size_t kChunkMaxSkylines  = 8;
    static constexpr size_t kChunkMaxSpeedTraps = 4;

    static constexpr size_t kMaxAllTrees       = 3072;
    static constexpr size_t kMaxAllRocks       = 3072;
    static constexpr size_t kMaxAllLamps       = 512;
    static constexpr size_t kMaxAllBuildings   = 512;
    static constexpr size_t kMaxAllGantries    = 256;
    static constexpr size_t kMaxAllBollards    = 2048;
    static constexpr size_t kMaxAllBridges     = 32;
    static constexpr size_t kMaxAllTunnels     = 128;
    static constexpr size_t kMaxAllSkylines    = 64;
    static constexpr size_t kMaxAllSpeedTraps  = 32;

    static constexpr size_t kMaxFxVerts        = 6144;
    static constexpr size_t kMaxHudVerts       = 32768;

    bool compileShaders();
    void buildStaticMeshes(const World& world);
    void spawnDetachedPart(DetachedPartKind kind, const Vec3& pos, const Vec3& vel,
                           const Vec3& rot, const Vec3& angVel, const Vec3& tint);
    void buildChunkSlot(int slotIdx, int32_t cx, int32_t cz, ChunkGpuData& outData, const World& world);
    void rebuildInstanceBuffers();
    void drawContactShadows(const World& world, const CarState& car, const TrafficSystem* traffic,
                            const Mat4& viewProj, float nightFactor, bool showPlayer);
    void drawFx(const Mat4& viewProj, const Vec3& camRight, const Vec3& camUp);
    void drawWeather(const Mat4& viewProj, const Vec3& localCamPos, const Vec3& camRight, const Vec3& camUp,
                     const Vec3& carVel, const Telemetry& tel);
    bool ensureSceneFbo(int width, int height);
    void destroySceneFbo();
    void drawRadialBlur(float blurStrength, float boostFactor, float aspect, float tunnelFactor, float lightningFlash);
    void drawSpeedLines(float speedFactor, float crashFlash, float crashVig, float timeSec, float aspect);
    void drawMiniRadar(const World& world, const CarState& car, const TrafficSystem* traffic,
                       const Telemetry& tel, float rx, float ry, float size);
    void drawHud(const World& world, const CarState& car, const TrafficSystem* traffic,
                 const Telemetry& tel, int width, int height);
    void drawTouchControls(const Telemetry& tel, int width, int height);
    void pushRect(float x, float y, float w, float h, float r, float g, float b, float a);
    void pushLine(float x0, float y0, float x1, float y1, float thick, float r, float g, float b, float a);
    void pushText(float x, float y, float scale, const char* text, float r, float g, float b, float a = 1.0f);

    PostProcessConfig postProcess_{};
    FloatingOrigin origin_{};

    GLuint skyProg_ = 0;
    GLuint terrainProg_ = 0;
    GLuint roadProg_ = 0;
    GLuint meshProg_ = 0;
    GLuint fxProg_ = 0;
    GLuint weatherProg_ = 0;
    GLuint blurProg_ = 0;
    GLuint speedProg_ = 0;
    GLuint hudProg_ = 0;

    // Offscreen scene framebuffer for single-pass NFSMW / GTA:SA radial speed blur (HUD stays crisp!)
    GLuint sceneFbo_ = 0;
    GLuint sceneColorTex_ = 0;
    GLuint sceneDepthRbo_ = 0;
    int sceneFboW_ = 0;
    int sceneFboH_ = 0;

    GLuint skyVao_ = 0;
    GLuint terrainEbo_ = 0;
    GLsizei terrainIndexCount_ = 0;

    GLuint roadVao_ = 0;
    GLuint roadVbo_ = 0;
    GLuint roadEbo_ = 0;
    GLsizei roadIndexCount_ = 0;

    GLuint branchVao_ = 0;
    GLuint branchVbo_ = 0;
    GLuint branchEbo_ = 0;
    GLsizei branchIndexCount_ = 0;

    // Hero VW Polo multi-part detachable sub-meshes
    GpuMesh carMesh_;
    GpuMesh heroHoodMesh_;
    GpuMesh heroFrontBumperMesh_;
    GpuMesh heroRearBumperMesh_;
    // Shared VehicleRecipe traffic archetype meshes (6 silhouettes for massive scale contrast!)
    GpuMesh hatchMesh_;
    GpuMesh sedanMesh_;
    GpuMesh vanMesh_;
    GpuMesh suvMesh_;
    GpuMesh busMesh_;
    GpuMesh truckMesh_;
    GpuMesh trafficBumperMesh_;
    GpuMesh trafficWheelMesh_;
    GpuMesh lightBarMesh_;
    GpuMesh wheelMesh_;
    GpuMesh treeMesh_;
    GpuMesh rockMesh_;
    GpuMesh lampMesh_;
    GpuMesh buildingMesh_;
    GpuMesh gantryMesh_;
    GpuMesh bollardMesh_;
    GpuMesh bridgeMesh_;
    GpuMesh tunnelMesh_;
    GpuMesh skylineMesh_;
    GpuMesh speedTrapMesh_;
    GpuMesh guardrailMesh_;

    size_t heroCarTris_ = 0;
    size_t trafficHatchTris_ = 0;
    size_t trafficSedanTris_ = 0;
    size_t trafficVanTris_ = 0;

    GLuint fxVao_ = 0;
    GLuint fxVbo_ = 0;
    std::vector<FxVertex> fxVerts_;

    std::array<SkidSeg, kMaxSkids> skids_{};
    int skidHead_ = 0;
    int skidCount_ = 0;
    bool hasLastWheel_[4]{};
    Vec3 lastWheelPos_[4]{};

    std::array<SmokePuff, kMaxSmoke> smoke_{};
    int smokeCursor_ = 0;
    int smokeAlive_ = 0;
    float smokeSpawnAccum_ = 0.0f;
    float spraySpawnAccum_ = 0.0f;
    float trafficSprayAccum_ = 0.0f;
    int fxPrevGear_ = 1;

    std::array<Spark, kMaxSparks> sparks_{};
    std::array<DebrisShard, kMaxDebris> debris_{};
    std::array<DetachedPart, kMaxDetachedParts> detached_{};
    int sparkCursor_ = 0;
    int debrisCursor_ = 0;
    int detachedCursor_ = 0;

    // Player detachable panel states (reset cleanly on R / RESET!)
    float hoodPopAngle_ = 0.0f;
    bool hoodLost_ = false;
    bool frontBumperLost_ = false;
    bool rearBumperLost_ = false;

    // Burnout / GTA 6 Impact Time crash camera state
    uint32_t seenImpactSeq_ = 0;
    float crashTimer_ = 0.0f;
    float crashDuration_ = 2.35f;
    float crashTimeScale_ = 1.0f;
    float microHitstopTimer_ = 0.0f;
    float crashStrength_ = 0.0f;
    float crashFlash_ = 0.0f;
    float hazardTimer_ = 0.0f;
    Vec3 crashNormal_{1.0f, 0.0f, 0.0f};
    float crashOrbit_ = 0.0f;

    GLuint hudVao_ = 0;
    GLuint hudVbo_ = 0;
    std::vector<HudVertex> hudVerts_;

    ChunkPool<ChunkGpuData, 3> chunks_; // 7x7 = 49 chunks streamed from 16,384 total!
    bool dirtyInstances_ = true;
    int treeCount_ = 0;
    int rockCount_ = 0;
    int lampCount_ = 0;
    int buildingCount_ = 0;
    int gantryCount_ = 0;
    int bollardCount_ = 0;
    int bridgeCount_ = 0;
    int tunnelCount_ = 0;
    int skylineCount_ = 0;
    int speedTrapCount_ = 0;
    size_t gpuTerrainBytes_ = 0;
    size_t gpuPropBytes_ = 0;

    // Reusable scratch buffers (zero per-frame heap churn)
    std::vector<float> chunkVertScratch_;
    std::vector<PropInstance> rawTrees_, rawRocks_, rawLamps_, rawBuildings_, rawGantries_, rawBollards_;
    std::vector<PropInstance> rawBridges_, rawTunnels_, rawSkylines_, rawSpeedTraps_;
    std::vector<PropGpuInstance> allTrees_, allRocks_, allLamps_, allBuildings_, allGantries_, allBollards_;
    std::vector<PropGpuInstance> allBridges_, allTunnels_, allSkylines_, allSpeedTraps_;

    // Smoothed dynamic chase camera state (closer hatchback framing + lag + FOV + upshift kick)
    Vec3 camPos_{0.0f, 15.0f, -15.0f};
    Vec3 camTarget_{0.0f, 10.0f, 0.0f};
    float camFovDeg_ = 58.0f;
    float camPullBack_ = 0.0f;
    float upshiftKick_ = 0.0f;
    float nearMissPulse_ = 0.0f;
    float nearMissSide_ = 0.0f;
    float radialBlurStrength_ = 0.0f;
    float tunnelExposure_ = 0.0f;
    int prevGear_ = 1;
    bool camInitialized_ = false;
};

} // namespace orr
