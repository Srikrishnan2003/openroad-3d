#include "engine/gfx/renderer.hpp"
#include "engine/assets/mesh_gen.hpp"
#include "engine/gfx/shaders.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstring>

namespace orr {

namespace {

GLuint compileShader(GLenum type, const char* src, const char* label) {
    GLuint sh = gl::createShader(type);
    gl::shaderSource(sh, 1, &src, nullptr);
    gl::compileShader(sh);
    GLint ok = 0;
    gl::getShaderiv(sh, GL_COMPILE_STATUS_V, &ok);
    if (!ok) {
        char log[1024]{};
        gl::getShaderInfoLog(sh, sizeof(log), nullptr, log);
        std::fprintf(stderr, "[Shader %s] compile error:\n%s\n", label, log);
        gl::deleteShader(sh);
        return 0;
    }
    return sh;
}

GLuint linkProgram(const char* vertSrc, const char* fragSrc, const char* label) {
    GLuint vs = compileShader(GL_VERTEX_SHADER_V, vertSrc, label);
    GLuint fs = compileShader(GL_FRAGMENT_SHADER_V, fragSrc, label);
    if (!vs || !fs) {
        if (vs) gl::deleteShader(vs);
        if (fs) gl::deleteShader(fs);
        return 0;
    }
    GLuint prog = gl::createProgram();
    gl::attachShader(prog, vs);
    gl::attachShader(prog, fs);
    gl::linkProgram(prog);
    gl::deleteShader(vs);
    gl::deleteShader(fs);

    GLint ok = 0;
    gl::getProgramiv(prog, GL_LINK_STATUS_V, &ok);
    if (!ok) {
        char log[1024]{};
        gl::getProgramInfoLog(prog, sizeof(log), nullptr, log);
        std::fprintf(stderr, "[Program %s] link error:\n%s\n", label, log);
        gl::deleteProgram(prog);
        return 0;
    }
    return prog;
}

// Compact 5x7 bitmap font (5 bytes per glyph, zero external TTF file!)
// Each byte encodes 7 vertical pixels (bit 0 = top, bit 6 = bottom).
struct Glyph {
    char ch;
    uint8_t cols[5];
};

constexpr Glyph kFont[] = {
    {' ', {0x00,0x00,0x00,0x00,0x00}},
    {'A', {0x7E,0x11,0x11,0x11,0x7E}},
    {'B', {0x7F,0x49,0x49,0x49,0x36}},
    {'C', {0x3E,0x41,0x41,0x41,0x22}},
    {'D', {0x7F,0x41,0x41,0x22,0x1C}},
    {'E', {0x7F,0x49,0x49,0x49,0x41}},
    {'F', {0x7F,0x09,0x09,0x09,0x01}},
    {'G', {0x3E,0x41,0x49,0x49,0x7A}},
    {'H', {0x7F,0x08,0x08,0x08,0x7F}},
    {'I', {0x00,0x41,0x7F,0x41,0x00}},
    {'J', {0x20,0x40,0x41,0x3F,0x01}},
    {'K', {0x7F,0x08,0x14,0x22,0x41}},
    {'L', {0x7F,0x40,0x40,0x40,0x40}},
    {'M', {0x7F,0x02,0x0C,0x02,0x7F}},
    {'N', {0x7F,0x04,0x08,0x10,0x7F}},
    {'O', {0x3E,0x41,0x41,0x41,0x3E}},
    {'P', {0x7F,0x09,0x09,0x09,0x06}},
    {'Q', {0x3E,0x41,0x51,0x21,0x5E}},
    {'R', {0x7F,0x09,0x19,0x29,0x46}},
    {'S', {0x46,0x49,0x49,0x49,0x31}},
    {'T', {0x01,0x01,0x7F,0x01,0x01}},
    {'U', {0x3F,0x40,0x40,0x40,0x3F}},
    {'V', {0x1F,0x20,0x40,0x20,0x1F}},
    {'W', {0x3F,0x40,0x38,0x40,0x3F}},
    {'X', {0x63,0x14,0x08,0x14,0x63}},
    {'Y', {0x07,0x08,0x70,0x08,0x07}},
    {'Z', {0x61,0x51,0x49,0x45,0x43}},
    {'0', {0x3E,0x51,0x49,0x45,0x3E}},
    {'1', {0x00,0x42,0x7F,0x40,0x00}},
    {'2', {0x42,0x61,0x51,0x49,0x46}},
    {'3', {0x21,0x41,0x45,0x4B,0x31}},
    {'4', {0x18,0x14,0x12,0x7F,0x10}},
    {'5', {0x27,0x45,0x45,0x45,0x39}},
    {'6', {0x3C,0x4A,0x49,0x49,0x30}},
    {'7', {0x01,0x71,0x09,0x05,0x03}},
    {'8', {0x36,0x49,0x49,0x49,0x36}},
    {'9', {0x06,0x49,0x49,0x29,0x1E}},
    {'.', {0x00,0x60,0x60,0x00,0x00}},
    {',', {0x00,0x80,0x60,0x00,0x00}},
    {':', {0x00,0x36,0x36,0x00,0x00}},
    {'/', {0x20,0x10,0x08,0x04,0x02}},
    {'-', {0x08,0x08,0x08,0x08,0x08}},
    {'+', {0x08,0x08,0x3E,0x08,0x08}},
    {'(', {0x00,0x1C,0x22,0x41,0x00}},
    {')', {0x00,0x41,0x22,0x1C,0x00}},
    {'%', {0x23,0x13,0x08,0x64,0x62}},
    {'[', {0x00,0x7F,0x41,0x41,0x00}},
    {']', {0x00,0x41,0x41,0x7F,0x00}},
    {'x', {0x44,0x28,0x10,0x28,0x44}},
};

const Glyph& findGlyph(char c) {
    char up = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
    if (c == 'x') return kFont[sizeof(kFont) / sizeof(kFont[0]) - 1];
    for (const auto& g : kFont) {
        if (g.ch == up) return g;
    }
    return kFont[0];
}

struct TimeLighting {
    Vec3 sunDir;
    Vec3 lightDir;
    Vec3 lightColor;
    Vec3 skyZenith;
    Vec3 skyHorizon;
    Vec3 ambientSky;
    Vec3 ambientGround;
    float nightFactor;
    const char* label;
};

TimeLighting evalTimeLighting(float hours) {
    float h = std::fmod(hours, 24.0f);
    if (h < 0.0f) h += 24.0f;

    // Sun angle: 6:00 sunrise (0), 12:00 zenith (pi/2), 18:00 sunset (pi), 24:00 nadir
    float sunAngle = ((h - 6.0f) / 24.0f) * kTwoPi;
    Vec3 sunDir = normalize(Vec3{std::cos(sunAngle) * 0.85f, std::sin(sunAngle), 0.36f});
    float elev = sunDir.y;

    float day = smoothstep(-0.08f, 0.25f, elev);
    float sunset = std::exp(-std::pow((elev - 0.06f) * 5.2f, 2.0f));
    float night = 1.0f - smoothstep(-0.16f, 0.10f, elev);

    TimeLighting tl;
    tl.sunDir = sunDir;
    tl.lightDir = (elev >= -0.04f) ? sunDir : -sunDir; // moonlight at night
    tl.nightFactor = night;

    // Camera-grounded sky & sun palette across night / sunset / day (restrained saturation)
    Vec3 zNight{0.014f, 0.024f, 0.062f}, hNight{0.042f, 0.064f, 0.118f};
    Vec3 zDay{0.14f, 0.34f, 0.64f},      hDay{0.48f, 0.60f, 0.72f};
    Vec3 zSet{0.18f, 0.18f, 0.36f},      hSet{0.72f, 0.42f, 0.28f};

    tl.skyZenith  = lerp(lerp(zNight, zDay, day), zSet, sunset * 0.72f);
    tl.skyHorizon = lerp(lerp(hNight, hDay, day), hSet, sunset * 0.78f);

    Vec3 sunColDay{1.32f, 1.24f, 1.12f}; // strong warm key light against cool shadows
    Vec3 sunColSet{1.35f, 0.72f, 0.38f};
    Vec3 moonCol{0.26f, 0.35f, 0.56f};
    tl.lightColor = lerp(moonCol, lerp(sunColDay, sunColSet, sunset), day);

    // Lower ambient floor so shadow sides, wheel wells & canyon faces sink into cool sky-tinted shadow
    tl.ambientSky    = lerp(Vec3{0.045f, 0.072f, 0.145f}, lerp(Vec3{0.21f, 0.30f, 0.44f}, Vec3{0.24f, 0.19f, 0.23f}, sunset), day);
    tl.ambientGround = lerp(Vec3{0.018f, 0.022f, 0.036f}, Vec3{0.075f, 0.076f, 0.082f}, day);

    if (h >= 5.0f && h < 7.5f) tl.label = "SUNRISE";
    else if (h >= 7.5f && h < 16.0f) tl.label = "DAY";
    else if (h >= 16.0f && h < 19.0f) tl.label = "SUNSET";
    else tl.label = "NIGHT";
    return tl;
}

void setCommonLighting(GLuint prog, const TimeLighting& tl, const Vec3& localCamPos,
                       const CarState& car, const FloatingOrigin& origin, float fogDensity) {
    gl::uniform3f(gl::getUniformLocation(prog, "uCamPos"), localCamPos.x, localCamPos.y, localCamPos.z);
    gl::uniform3f(gl::getUniformLocation(prog, "uLightDir"), tl.lightDir.x, tl.lightDir.y, tl.lightDir.z);
    gl::uniform3f(gl::getUniformLocation(prog, "uLightColor"), tl.lightColor.x, tl.lightColor.y, tl.lightColor.z);
    gl::uniform3f(gl::getUniformLocation(prog, "uAmbientSky"), tl.ambientSky.x, tl.ambientSky.y, tl.ambientSky.z);
    gl::uniform3f(gl::getUniformLocation(prog, "uAmbientGround"), tl.ambientGround.x, tl.ambientGround.y, tl.ambientGround.z);
    gl::uniform3f(gl::getUniformLocation(prog, "uFogColor"), tl.skyHorizon.x, tl.skyHorizon.y, tl.skyHorizon.z);
    gl::uniform1f(gl::getUniformLocation(prog, "uFogDensity"), fogDensity);
    gl::uniform1f(gl::getUniformLocation(prog, "uNightFactor"), tl.nightFactor);

    GLint origLoc = gl::getUniformLocation(prog, "uOriginOffset");
    if (origLoc >= 0) {
        gl::uniform2f(origLoc, static_cast<float>(origin.ox), static_cast<float>(origin.oz));
    }
    GLint carPosLoc = gl::getUniformLocation(prog, "uCarPos");
    if (carPosLoc >= 0) {
        Vec3 lc = origin.toLocal(car.pos);
        gl::uniform3f(carPosLoc, lc.x, lc.y, lc.z);
    }
    GLint carFwdLoc = gl::getUniformLocation(prog, "uCarFwd");
    if (carFwdLoc >= 0) {
        Vec3 fwd = car.forward();
        gl::uniform3f(carFwdLoc, fwd.x, fwd.y, fwd.z);
    }
}

void uploadMesh(const meshgen::MeshData& md, GLuint& vao, GLuint& vbo, GLuint& ebo,
                GLsizei& indexCount, bool withInstances, GLuint& instanceVbo) {
    gl::genVertexArrays(1, &vao);
    gl::bindVertexArray(vao);

    gl::genBuffers(1, &vbo);
    gl::bindBuffer(GL_ARRAY_BUFFER_V, vbo);
    gl::bufferData(GL_ARRAY_BUFFER_V,
                   static_cast<GLsizeiptr>(md.verts.size() * sizeof(meshgen::MeshVertex)),
                   md.verts.data(), GL_STATIC_DRAW_V);

    gl::genBuffers(1, &ebo);
    gl::bindBuffer(GL_ELEMENT_ARRAY_BUFFER_V, ebo);
    gl::bufferData(GL_ELEMENT_ARRAY_BUFFER_V,
                   static_cast<GLsizeiptr>(md.indices.size() * sizeof(uint32_t)),
                   md.indices.data(), GL_STATIC_DRAW_V);

    constexpr GLsizei stride = sizeof(meshgen::MeshVertex);
    gl::enableVertexAttribArray(0);
    gl::vertexAttribPointer(0, 3, GL_FLOAT_V, GL_FALSE_V, stride, reinterpret_cast<const void*>(0));
    gl::enableVertexAttribArray(1);
    gl::vertexAttribPointer(1, 3, GL_FLOAT_V, GL_FALSE_V, stride, reinterpret_cast<const void*>(12));
    gl::enableVertexAttribArray(2);
    gl::vertexAttribPointer(2, 3, GL_FLOAT_V, GL_FALSE_V, stride, reinterpret_cast<const void*>(24));
    gl::enableVertexAttribArray(3);
    gl::vertexAttribPointer(3, 2, GL_FLOAT_V, GL_FALSE_V, stride, reinterpret_cast<const void*>(36));

    if (withInstances) {
        gl::genBuffers(1, &instanceVbo);
        gl::bindBuffer(GL_ARRAY_BUFFER_V, instanceVbo);
        constexpr GLsizei istride = sizeof(PropGpuInstance);
        gl::enableVertexAttribArray(4);
        gl::vertexAttribPointer(4, 3, GL_FLOAT_V, GL_FALSE_V, istride, reinterpret_cast<const void*>(0));
        gl::vertexAttribDivisor(4, 1);
        gl::enableVertexAttribArray(5);
        gl::vertexAttribPointer(5, 2, GL_FLOAT_V, GL_FALSE_V, istride, reinterpret_cast<const void*>(12));
        gl::vertexAttribDivisor(5, 1);
        gl::enableVertexAttribArray(6);
        gl::vertexAttribPointer(6, 1, GL_FLOAT_V, GL_FALSE_V, istride, reinterpret_cast<const void*>(20));
        gl::vertexAttribDivisor(6, 1);
    }

    indexCount = static_cast<GLsizei>(md.indices.size());
    gl::bindVertexArray(0);
}

void deleteMesh(GLuint& vao, GLuint& vbo, GLuint& ebo, GLuint& instVbo) {
    if (instVbo) { gl::deleteBuffers(1, &instVbo); instVbo = 0; }
    if (ebo) { gl::deleteBuffers(1, &ebo); ebo = 0; }
    if (vbo) { gl::deleteBuffers(1, &vbo); vbo = 0; }
    if (vao) { gl::deleteVertexArrays(1, &vao); vao = 0; }
}

} // namespace

bool Renderer::init(const World& world) {
    if (!compileShaders()) return false;

    gl::genVertexArrays(1, &skyVao_);
    buildStaticMeshes(world);

    // Pre-allocate FX VAO/VBO once at startup (strictly glBufferSubData while driving!)
    gl::genVertexArrays(1, &fxVao_);
    gl::bindVertexArray(fxVao_);
    gl::genBuffers(1, &fxVbo_);
    gl::bindBuffer(GL_ARRAY_BUFFER_V, fxVbo_);
    gl::bufferData(GL_ARRAY_BUFFER_V,
                   static_cast<GLsizeiptr>(kMaxFxVerts * sizeof(FxVertex)),
                   nullptr, GL_DYNAMIC_DRAW_V);
    gl::enableVertexAttribArray(0);
    gl::vertexAttribPointer(0, 3, GL_FLOAT_V, GL_FALSE_V, sizeof(FxVertex), reinterpret_cast<const void*>(0));
    gl::enableVertexAttribArray(1);
    gl::vertexAttribPointer(1, 2, GL_FLOAT_V, GL_FALSE_V, sizeof(FxVertex), reinterpret_cast<const void*>(12));
    gl::enableVertexAttribArray(2);
    gl::vertexAttribPointer(2, 4, GL_FLOAT_V, GL_FALSE_V, sizeof(FxVertex), reinterpret_cast<const void*>(20));
    gl::bindVertexArray(0);

    // Pre-allocate HUD batch VAO/VBO once at startup (strictly glBufferSubData while driving!)
    gl::genVertexArrays(1, &hudVao_);
    gl::bindVertexArray(hudVao_);
    gl::genBuffers(1, &hudVbo_);
    gl::bindBuffer(GL_ARRAY_BUFFER_V, hudVbo_);
    gl::bufferData(GL_ARRAY_BUFFER_V,
                   static_cast<GLsizeiptr>(kMaxHudVerts * sizeof(HudVertex)),
                   nullptr, GL_DYNAMIC_DRAW_V);
    gl::enableVertexAttribArray(0);
    gl::vertexAttribPointer(0, 2, GL_FLOAT_V, GL_FALSE_V, sizeof(HudVertex), reinterpret_cast<const void*>(0));
    gl::enableVertexAttribArray(1);
    gl::vertexAttribPointer(1, 4, GL_FLOAT_V, GL_FALSE_V, sizeof(HudVertex), reinterpret_cast<const void*>(8));
    gl::bindVertexArray(0);

    // Pre-allocate all 9 instanced prop/landmark GPU VBOs once at startup (never reallocated mid-drive!)
    auto allocInstVbo = [](GLuint vbo, size_t maxCount) -> size_t {
        size_t bytes = maxCount * sizeof(PropGpuInstance);
        gl::bindBuffer(GL_ARRAY_BUFFER_V, vbo);
        gl::bufferData(GL_ARRAY_BUFFER_V, static_cast<GLsizeiptr>(bytes), nullptr, GL_DYNAMIC_DRAW_V);
        return bytes;
    };
    gpuPropBytes_ = allocInstVbo(treeMesh_.instanceVbo,     kMaxAllTrees) +
                    allocInstVbo(rockMesh_.instanceVbo,     kMaxAllRocks) +
                    allocInstVbo(lampMesh_.instanceVbo,     kMaxAllLamps) +
                    allocInstVbo(buildingMesh_.instanceVbo, kMaxAllBuildings) +
                    allocInstVbo(gantryMesh_.instanceVbo,   kMaxAllGantries) +
                    allocInstVbo(bollardMesh_.instanceVbo,  kMaxAllBollards) +
                    allocInstVbo(bridgeMesh_.instanceVbo,   kMaxAllBridges) +
                    allocInstVbo(tunnelMesh_.instanceVbo,   kMaxAllTunnels) +
                    allocInstVbo(skylineMesh_.instanceVbo,  kMaxAllSkylines) +
                    allocInstVbo(speedTrapMesh_.instanceVbo, kMaxAllSpeedTraps);

    // Pre-size ALL scratch arrays & per-chunk pools once (zero per-frame heap churn!)
    chunkVertScratch_.resize(static_cast<size_t>(kChunkVerts * kChunkVerts * 10));
    const GLsizeiptr chunkByteSize = static_cast<GLsizeiptr>(chunkVertScratch_.size() * sizeof(float));
    for (int i = 0; i < chunks_.kCapacity; ++i) {
        ChunkGpuData& d = chunks_.at(i).data;
        d.trees.reserve(kChunkMaxTrees);
        d.rocks.reserve(kChunkMaxRocks);
        d.lamps.reserve(kChunkMaxLamps);
        d.buildings.reserve(kChunkMaxBuildings);
        d.gantries.reserve(kChunkMaxGantries);
        d.bollards.reserve(kChunkMaxBollards);
        d.bridges.reserve(kChunkMaxBridges);
        d.tunnels.reserve(kChunkMaxTunnels);
        d.skylines.reserve(kChunkMaxSkylines);
        d.speedTraps.reserve(kChunkMaxSpeedTraps);

        gl::genVertexArrays(1, &d.vao);
        gl::bindVertexArray(d.vao);
        gl::genBuffers(1, &d.vbo);
        gl::bindBuffer(GL_ARRAY_BUFFER_V, d.vbo);
        gl::bufferData(GL_ARRAY_BUFFER_V, chunkByteSize, nullptr, GL_DYNAMIC_DRAW_V);
        gl::bindBuffer(GL_ELEMENT_ARRAY_BUFFER_V, terrainEbo_);
        constexpr GLsizei stride = 10 * sizeof(float);
        gl::enableVertexAttribArray(0);
        gl::vertexAttribPointer(0, 3, GL_FLOAT_V, GL_FALSE_V, stride, reinterpret_cast<const void*>(0));
        gl::enableVertexAttribArray(1);
        gl::vertexAttribPointer(1, 3, GL_FLOAT_V, GL_FALSE_V, stride, reinterpret_cast<const void*>(12));
        gl::enableVertexAttribArray(2);
        gl::vertexAttribPointer(2, 4, GL_FLOAT_V, GL_FALSE_V, stride, reinterpret_cast<const void*>(24));
        gl::bindVertexArray(0);
        gpuTerrainBytes_ += static_cast<size_t>(chunkByteSize);
    }

    rawTrees_.reserve(256);
    rawRocks_.reserve(256);
    rawLamps_.reserve(128);
    rawBuildings_.reserve(128);
    rawGantries_.reserve(64);
    rawBollards_.reserve(256);
    rawBridges_.reserve(16);
    rawTunnels_.reserve(32);
    rawSkylines_.reserve(16);
    rawSpeedTraps_.reserve(8);

    allTrees_.reserve(kMaxAllTrees);
    allRocks_.reserve(kMaxAllRocks);
    allLamps_.reserve(kMaxAllLamps);
    allBuildings_.reserve(kMaxAllBuildings);
    allGantries_.reserve(kMaxAllGantries);
    allBollards_.reserve(kMaxAllBollards);
    allBridges_.reserve(kMaxAllBridges);
    allTunnels_.reserve(kMaxAllTunnels);
    allSkylines_.reserve(kMaxAllSkylines);
    allSpeedTraps_.reserve(kMaxAllSpeedTraps);

    fxVerts_.reserve(kMaxFxVerts);
    hudVerts_.reserve(kMaxHudVerts);
    resetEffects();
    return true;
}

void Renderer::resetEffects() {
    skidHead_ = 0;
    skidCount_ = 0;
    smokeCursor_ = 0;
    smokeAlive_ = 0;
    smokeSpawnAccum_ = 0.0f;
    spraySpawnAccum_ = 0.0f;
    trafficSprayAccum_ = 0.0f;
    fxPrevGear_ = 1;
    sparkCursor_ = 0;
    debrisCursor_ = 0;
    detachedCursor_ = 0;
    hoodPopAngle_ = 0.0f;
    hoodLost_ = false;
    frontBumperLost_ = false;
    rearBumperLost_ = false;
    seenImpactSeq_ = 0;
    crashTimer_ = 0.0f;
    crashTimeScale_ = 1.0f;
    crashStrength_ = 0.0f;
    crashFlash_ = 0.0f;
    hazardTimer_ = 0.0f;
    for (int i = 0; i < 4; ++i) hasLastWheel_[i] = false;
    for (auto& s : skids_) s.alpha = 0.0f;
    for (auto& p : smoke_) p.alive = false;
    for (auto& sp : sparks_) sp.alive = false;
    for (auto& d : debris_) d.alive = false;
    for (auto& dp : detached_) dp.alive = false;
}

void Renderer::shutdown() {
    for (int i = 0; i < chunks_.kCapacity; ++i) {
        auto& slot = chunks_.at(i);
        if (slot.data.vbo) { gl::deleteBuffers(1, &slot.data.vbo); slot.data.vbo = 0; }
        if (slot.data.vao) { gl::deleteVertexArrays(1, &slot.data.vao); slot.data.vao = 0; }
        slot.data.trees.clear();
        slot.data.rocks.clear();
        slot.data.lamps.clear();
        slot.data.buildings.clear();
        slot.data.gantries.clear();
        slot.data.bollards.clear();
        slot.data.bridges.clear();
        slot.data.tunnels.clear();
        slot.data.skylines.clear();
        slot.data.speedTraps.clear();
        slot.occupied = false;
    }
    deleteMesh(carMesh_.vao, carMesh_.vbo, carMesh_.ebo, carMesh_.instanceVbo);
    deleteMesh(heroHoodMesh_.vao, heroHoodMesh_.vbo, heroHoodMesh_.ebo, heroHoodMesh_.instanceVbo);
    deleteMesh(heroFrontBumperMesh_.vao, heroFrontBumperMesh_.vbo, heroFrontBumperMesh_.ebo, heroFrontBumperMesh_.instanceVbo);
    deleteMesh(heroRearBumperMesh_.vao, heroRearBumperMesh_.vbo, heroRearBumperMesh_.ebo, heroRearBumperMesh_.instanceVbo);
    deleteMesh(hatchMesh_.vao, hatchMesh_.vbo, hatchMesh_.ebo, hatchMesh_.instanceVbo);
    deleteMesh(sedanMesh_.vao, sedanMesh_.vbo, sedanMesh_.ebo, sedanMesh_.instanceVbo);
    deleteMesh(vanMesh_.vao, vanMesh_.vbo, vanMesh_.ebo, vanMesh_.instanceVbo);
    deleteMesh(suvMesh_.vao, suvMesh_.vbo, suvMesh_.ebo, suvMesh_.instanceVbo);
    deleteMesh(busMesh_.vao, busMesh_.vbo, busMesh_.ebo, busMesh_.instanceVbo);
    deleteMesh(truckMesh_.vao, truckMesh_.vbo, truckMesh_.ebo, truckMesh_.instanceVbo);
    deleteMesh(trafficBumperMesh_.vao, trafficBumperMesh_.vbo, trafficBumperMesh_.ebo, trafficBumperMesh_.instanceVbo);
    deleteMesh(trafficWheelMesh_.vao, trafficWheelMesh_.vbo, trafficWheelMesh_.ebo, trafficWheelMesh_.instanceVbo);
    deleteMesh(lightBarMesh_.vao, lightBarMesh_.vbo, lightBarMesh_.ebo, lightBarMesh_.instanceVbo);
    deleteMesh(wheelMesh_.vao, wheelMesh_.vbo, wheelMesh_.ebo, wheelMesh_.instanceVbo);
    deleteMesh(treeMesh_.vao, treeMesh_.vbo, treeMesh_.ebo, treeMesh_.instanceVbo);
    deleteMesh(rockMesh_.vao, rockMesh_.vbo, rockMesh_.ebo, rockMesh_.instanceVbo);
    deleteMesh(lampMesh_.vao, lampMesh_.vbo, lampMesh_.ebo, lampMesh_.instanceVbo);
    deleteMesh(buildingMesh_.vao, buildingMesh_.vbo, buildingMesh_.ebo, buildingMesh_.instanceVbo);
    deleteMesh(gantryMesh_.vao, gantryMesh_.vbo, gantryMesh_.ebo, gantryMesh_.instanceVbo);
    deleteMesh(bollardMesh_.vao, bollardMesh_.vbo, bollardMesh_.ebo, bollardMesh_.instanceVbo);
    deleteMesh(bridgeMesh_.vao, bridgeMesh_.vbo, bridgeMesh_.ebo, bridgeMesh_.instanceVbo);
    deleteMesh(tunnelMesh_.vao, tunnelMesh_.vbo, tunnelMesh_.ebo, tunnelMesh_.instanceVbo);
    deleteMesh(skylineMesh_.vao, skylineMesh_.vbo, skylineMesh_.ebo, skylineMesh_.instanceVbo);
    deleteMesh(speedTrapMesh_.vao, speedTrapMesh_.vbo, speedTrapMesh_.ebo, speedTrapMesh_.instanceVbo);
    deleteMesh(guardrailMesh_.vao, guardrailMesh_.vbo, guardrailMesh_.ebo, guardrailMesh_.instanceVbo);

    if (branchEbo_) { gl::deleteBuffers(1, &branchEbo_); branchEbo_ = 0; }
    if (branchVbo_) { gl::deleteBuffers(1, &branchVbo_); branchVbo_ = 0; }
    if (branchVao_) { gl::deleteVertexArrays(1, &branchVao_); branchVao_ = 0; }
    branchIndexCount_ = 0;
    if (roadEbo_) { gl::deleteBuffers(1, &roadEbo_); roadEbo_ = 0; }
    if (roadVbo_) { gl::deleteBuffers(1, &roadVbo_); roadVbo_ = 0; }
    if (roadVao_) { gl::deleteVertexArrays(1, &roadVao_); roadVao_ = 0; }
    if (terrainEbo_) { gl::deleteBuffers(1, &terrainEbo_); terrainEbo_ = 0; }
    if (skyVao_) { gl::deleteVertexArrays(1, &skyVao_); skyVao_ = 0; }
    if (fxVbo_) { gl::deleteBuffers(1, &fxVbo_); fxVbo_ = 0; }
    if (fxVao_) { gl::deleteVertexArrays(1, &fxVao_); fxVao_ = 0; }
    if (hudVbo_) { gl::deleteBuffers(1, &hudVbo_); hudVbo_ = 0; }
    if (hudVao_) { gl::deleteVertexArrays(1, &hudVao_); hudVao_ = 0; }

    if (skyProg_) { gl::deleteProgram(skyProg_); skyProg_ = 0; }
    if (terrainProg_) { gl::deleteProgram(terrainProg_); terrainProg_ = 0; }
    if (roadProg_) { gl::deleteProgram(roadProg_); roadProg_ = 0; }
    if (meshProg_) { gl::deleteProgram(meshProg_); meshProg_ = 0; }
    if (fxProg_) { gl::deleteProgram(fxProg_); fxProg_ = 0; }
    if (weatherProg_) { gl::deleteProgram(weatherProg_); weatherProg_ = 0; }
    if (blurProg_) { gl::deleteProgram(blurProg_); blurProg_ = 0; }
    if (speedProg_) { gl::deleteProgram(speedProg_); speedProg_ = 0; }
    if (hudProg_) { gl::deleteProgram(hudProg_); hudProg_ = 0; }
    destroySceneFbo();

    dirtyInstances_ = true;
    treeCount_ = rockCount_ = lampCount_ = buildingCount_ = gantryCount_ = bollardCount_ = 0;
    bridgeCount_ = tunnelCount_ = skylineCount_ = speedTrapCount_ = 0;
    gpuTerrainBytes_ = 0;
    gpuPropBytes_ = 0;
    camInitialized_ = false;
    camFovDeg_ = 58.0f;
    camPullBack_ = 0.0f;
    upshiftKick_ = 0.0f;
    nearMissPulse_ = 0.0f;
    nearMissSide_ = 0.0f;
    radialBlurStrength_ = 0.0f;
    tunnelExposure_ = 0.0f;
    prevGear_ = 1;
    resetEffects();
}

bool Renderer::compileShaders() {
    skyProg_     = linkProgram(shaders::kSkyVert,        shaders::kSkyFrag,        "Sky");
    terrainProg_ = linkProgram(shaders::kTerrainVert,    shaders::kTerrainFrag,    "Terrain");
    roadProg_    = linkProgram(shaders::kRoadVert,       shaders::kRoadFrag,       "Road");
    meshProg_    = linkProgram(shaders::kMeshVert,       shaders::kMeshFrag,       "Mesh");
    fxProg_      = linkProgram(shaders::kFxVert,         shaders::kFxFrag,         "FX");
    weatherProg_ = linkProgram(shaders::kWeatherVert,    shaders::kWeatherFrag,    "Weather");
    blurProg_    = linkProgram(shaders::kRadialBlurVert, shaders::kRadialBlurFrag, "RadialBlur");
    speedProg_   = linkProgram(shaders::kSpeedLinesVert, shaders::kSpeedLinesFrag, "Speed");
    hudProg_     = linkProgram(shaders::kHudVert,        shaders::kHudFrag,        "HUD");
    return skyProg_ && terrainProg_ && roadProg_ && meshProg_ && fxProg_ && weatherProg_ && blurProg_ && speedProg_ && hudProg_;
}

void Renderer::buildStaticMeshes(const World& world) {
    // 1. Shared index buffer for every 33x33 terrain chunk (zero duplicate index storage!)
    std::vector<uint32_t> indices;
    indices.reserve(static_cast<size_t>((kChunkVerts - 1) * (kChunkVerts - 1) * 6));
    for (int z = 0; z < kChunkVerts - 1; ++z) {
        for (int x = 0; x < kChunkVerts - 1; ++x) {
            uint32_t i00 = static_cast<uint32_t>(z * kChunkVerts + x);
            uint32_t i10 = i00 + 1;
            uint32_t i01 = i00 + kChunkVerts;
            uint32_t i11 = i01 + 1;
            indices.push_back(i00);
            indices.push_back(i01);
            indices.push_back(i10);
            indices.push_back(i10);
            indices.push_back(i01);
            indices.push_back(i11);
        }
    }
    terrainIndexCount_ = static_cast<GLsizei>(indices.size());
    gl::genBuffers(1, &terrainEbo_);
    gl::bindBuffer(GL_ELEMENT_ARRAY_BUFFER_V, terrainEbo_);
    gl::bufferData(GL_ELEMENT_ARRAY_BUFFER_V,
                   static_cast<GLsizeiptr>(indices.size() * sizeof(uint32_t)),
                   indices.data(), GL_STATIC_DRAW_V);

    // 2. Continuous 3D extruded highway ribbon (elevated crown, raised sloped curbs & recessed ditches!)
    const auto& samples = world.roadSamples();
    if (samples.size() >= 2) {
        struct RoadVert {
            float x, y, z;
            float nx, ny, nz;
            float u, v;
        };
        constexpr int kProf = 13;
        std::vector<RoadVert> rVerts;
        std::vector<uint32_t> rIdx;
        const size_t n = samples.size();
        rVerts.reserve((n + 1) * kProf);
        rIdx.reserve(n * (kProf - 1) * 6);

        for (size_t i = 0; i <= n; ++i) {
            const auto& s = samples[i % n];
            float distS = (i == n) ? world.roadTotalLength() : s.s;
            float hw = s.halfWidth;
            Vec3 up{0.0f, 1.0f, 0.0f};
            // Cross-section: ditch outer -> recessed gutter -> raised beveled concrete curb -> crowned asphalt -> mirror
            struct CS { float lat, dy, u; };
            const CS prof[kProf] = {
                { -hw - 5.20f, -0.58f, -1.62f },
                { -hw - 2.90f, -0.64f, -1.36f },
                { -hw - 1.35f,  0.14f, -1.14f }, // outer gutter shoulder
                { -hw - 0.55f,  0.19f, -1.04f }, // raised curb top
                { -hw - 0.14f,  0.15f, -0.99f }, // beveled concrete curb lip
                { -hw,          0.02f, -0.96f }, // recessed drainage gutter seam
                {  0.0f,        0.10f,  0.00f }, // elevated asphalt crown!
                {  hw,          0.02f,  0.96f }, // recessed drainage gutter seam
                {  hw + 0.14f,  0.15f,  0.99f }, // beveled concrete curb lip
                {  hw + 0.55f,  0.19f,  1.04f }, // raised curb top
                {  hw + 1.35f,  0.14f,  1.14f }, // outer gutter shoulder
                {  hw + 2.90f, -0.64f,  1.36f },
                {  hw + 5.20f, -0.58f,  1.62f },
            };
            for (int k = 0; k < kProf; ++k) {
                Vec3 p = s.pos + s.right * prof[k].lat + Vec3{0.0f, prof[k].dy, 0.0f};
                rVerts.push_back({p.x, p.y, p.z, up.x, up.y, up.z, prof[k].u, distS});
            }
        }
        for (size_t i = 0; i < n; ++i) {
            uint32_t row0 = static_cast<uint32_t>(i * kProf);
            uint32_t row1 = row0 + kProf;
            for (int k = 0; k < kProf - 1; ++k) {
                uint32_t a = row0 + k;
                uint32_t b = a + 1;
                uint32_t c = row1 + k;
                uint32_t d = c + 1;
                rIdx.push_back(a); rIdx.push_back(b); rIdx.push_back(c);
                rIdx.push_back(b); rIdx.push_back(d); rIdx.push_back(c);
            }
        }
        roadIndexCount_ = static_cast<GLsizei>(rIdx.size());

        gl::genVertexArrays(1, &roadVao_);
        gl::bindVertexArray(roadVao_);
        gl::genBuffers(1, &roadVbo_);
        gl::bindBuffer(GL_ARRAY_BUFFER_V, roadVbo_);
        gl::bufferData(GL_ARRAY_BUFFER_V,
                       static_cast<GLsizeiptr>(rVerts.size() * sizeof(RoadVert)),
                       rVerts.data(), GL_STATIC_DRAW_V);
        gl::genBuffers(1, &roadEbo_);
        gl::bindBuffer(GL_ELEMENT_ARRAY_BUFFER_V, roadEbo_);
        gl::bufferData(GL_ELEMENT_ARRAY_BUFFER_V,
                       static_cast<GLsizeiptr>(rIdx.size() * sizeof(uint32_t)),
                       rIdx.data(), GL_STATIC_DRAW_V);
        gl::enableVertexAttribArray(0);
        gl::vertexAttribPointer(0, 3, GL_FLOAT_V, GL_FALSE_V, sizeof(RoadVert), reinterpret_cast<const void*>(0));
        gl::enableVertexAttribArray(1);
        gl::vertexAttribPointer(1, 3, GL_FLOAT_V, GL_FALSE_V, sizeof(RoadVert), reinterpret_cast<const void*>(12));
        gl::enableVertexAttribArray(2);
        gl::vertexAttribPointer(2, 2, GL_FLOAT_V, GL_FALSE_V, sizeof(RoadVert), reinterpret_cast<const void*>(24));
        gl::bindVertexArray(0);

        // 2b. Corrugated steel W-beam guardrails along sharp highway curves (3-ridge profile!)
        meshgen::MeshData gr;
        const Vec3 railCol{0.73f, 0.76f, 0.80f};
        const Vec3 railVal{0.48f, 0.50f, 0.54f};
        const Vec3 postCol{0.31f, 0.34f, 0.38f};
        struct WPt { float dy, inOff; };
        constexpr int kW = 5;
        static constexpr WPt kWBeam[kW] = {
            { 0.52f,  0.00f }, // lower lip
            { 0.62f, -0.09f }, // lower ridge facing road
            { 0.73f,  0.01f }, // center W valley
            { 0.84f, -0.09f }, // upper ridge facing road
            { 0.94f,  0.00f }, // upper lip
        };
        for (size_t i = 0; i < n; ++i) {
            const auto& sPrev = samples[(i + n - 2) % n];
            const auto& sCurr = samples[i];
            const auto& sNext = samples[(i + 1) % n];
            const auto& sAhead = samples[(i + 2) % n];
            float curve = std::abs(wrapAngle(
                std::atan2(sAhead.tangent.x, sAhead.tangent.z) -
                std::atan2(sPrev.tangent.x, sPrev.tangent.z)));
            if (curve <= 0.16f) continue;

            for (int side = -1; side <= 1; side += 2) {
                float off0 = static_cast<float>(side) * (sCurr.halfWidth + 1.22f);
                float off1 = static_cast<float>(side) * (sNext.halfWidth + 1.22f);
                Vec3 out0 = sCurr.right * static_cast<float>(side);
                Vec3 out1 = sNext.right * static_cast<float>(side);
                for (int w = 0; w < kW - 1; ++w) {
                    Vec3 a0 = sCurr.pos + sCurr.right * off0 + out0 * kWBeam[w].inOff     + Vec3{0.0f, kWBeam[w].dy, 0.0f};
                    Vec3 a1 = sCurr.pos + sCurr.right * off0 + out0 * kWBeam[w + 1].inOff + Vec3{0.0f, kWBeam[w + 1].dy, 0.0f};
                    Vec3 b0 = sNext.pos + sNext.right * off1 + out1 * kWBeam[w].inOff     + Vec3{0.0f, kWBeam[w].dy, 0.0f};
                    Vec3 b1 = sNext.pos + sNext.right * off1 + out1 * kWBeam[w + 1].inOff + Vec3{0.0f, kWBeam[w + 1].dy, 0.0f};
                    Vec3 colW = (w == 1 || w == 2) ? railVal : railCol;
                    meshgen::addQuadOut(gr, a0, b0, b1, a1, out0 * -1.0f, colW, 0.0f, 0.28f);
                    // Back thickness face
                    Vec3 shift = out0 * 0.08f;
                    meshgen::addQuadOut(gr, a0 + shift, b0 + shift, b1 + shift, a1 + shift, out0, colW * 0.85f, 0.0f, 0.34f);
                }
                // Flanged steel support post
                Vec3 base = sCurr.pos + sCurr.right * off0 + out0 * 0.14f + Vec3{0.0f, 0.44f, 0.0f};
                meshgen::addBox(gr, base, {0.09f, 0.48f, 0.10f}, postCol, 0.0f, 0.56f);
            }
        }
        if (!gr.verts.empty()) {
            uploadMesh(gr, guardrailMesh_.vao, guardrailMesh_.vbo, guardrailMesh_.ebo, guardrailMesh_.indexCount, false, guardrailMesh_.instanceVbo);
        }

        // 2c. Static Y-fork branch exit spur ribbons (reuses roadProg_ & zero per-frame alloc!)
        if (!world.branches().empty()) {
            std::vector<RoadVert> bVerts;
            std::vector<uint32_t> bIdx;
            constexpr int kBProf = 7;
            for (const auto& br : world.branches()) {
                if (br.samples.size() < 2) continue;
                uint32_t baseV = static_cast<uint32_t>(bVerts.size());
                for (size_t i = 0; i < br.samples.size(); ++i) {
                    const auto& s = br.samples[i];
                    float hw = s.halfWidth;
                    Vec3 up{0.0f, 1.0f, 0.0f};
                    struct BCS { float lat, dy, u; };
                    const BCS prof[kBProf] = {
                        { -hw - 1.3f,  0.04f, -1.14f },
                        { -hw - 0.14f, 0.13f, -0.99f },
                        { -hw,         0.01f, -0.96f },
                        {  0.0f,       0.08f,  0.00f },
                        {  hw,         0.01f,  0.96f },
                        {  hw + 0.14f, 0.13f,  0.99f },
                        {  hw + 1.3f,  0.04f,  1.14f },
                    };
                    for (int k = 0; k < kBProf; ++k) {
                        Vec3 p = s.pos + s.right * prof[k].lat + Vec3{0.0f, prof[k].dy, 0.0f};
                        bVerts.push_back({p.x, p.y, p.z, up.x, up.y, up.z, prof[k].u, s.s});
                    }
                }
                for (size_t i = 0; i + 1 < br.samples.size(); ++i) {
                    uint32_t row0 = baseV + static_cast<uint32_t>(i * kBProf);
                    uint32_t row1 = row0 + kBProf;
                    for (int k = 0; k < kBProf - 1; ++k) {
                        uint32_t a = row0 + k, b = a + 1, c = row1 + k, d = c + 1;
                        bIdx.push_back(a); bIdx.push_back(b); bIdx.push_back(c);
                        bIdx.push_back(b); bIdx.push_back(d); bIdx.push_back(c);
                    }
                }
            }
            if (!bIdx.empty()) {
                branchIndexCount_ = static_cast<GLsizei>(bIdx.size());
                gl::genVertexArrays(1, &branchVao_);
                gl::bindVertexArray(branchVao_);
                gl::genBuffers(1, &branchVbo_);
                gl::bindBuffer(GL_ARRAY_BUFFER_V, branchVbo_);
                gl::bufferData(GL_ARRAY_BUFFER_V,
                               static_cast<GLsizeiptr>(bVerts.size() * sizeof(RoadVert)),
                               bVerts.data(), GL_STATIC_DRAW_V);
                gl::genBuffers(1, &branchEbo_);
                gl::bindBuffer(GL_ELEMENT_ARRAY_BUFFER_V, branchEbo_);
                gl::bufferData(GL_ELEMENT_ARRAY_BUFFER_V,
                               static_cast<GLsizeiptr>(bIdx.size() * sizeof(uint32_t)),
                               bIdx.data(), GL_STATIC_DRAW_V);
                gl::enableVertexAttribArray(0);
                gl::vertexAttribPointer(0, 3, GL_FLOAT_V, GL_FALSE_V, sizeof(RoadVert), reinterpret_cast<const void*>(0));
                gl::enableVertexAttribArray(1);
                gl::vertexAttribPointer(1, 3, GL_FLOAT_V, GL_FALSE_V, sizeof(RoadVert), reinterpret_cast<const void*>(12));
                gl::enableVertexAttribArray(2);
                gl::vertexAttribPointer(2, 2, GL_FLOAT_V, GL_FALSE_V, sizeof(RoadVert), reinterpret_cast<const void*>(24));
                gl::bindVertexArray(0);
            }
        }
    }

    // 3. Multi-part Hero VW Polo, 6-archetype traffic bank & landmark prop library (100% procedural C++)
    meshgen::CarPartMeshes hero = meshgen::buildHeroCarParts();
    meshgen::MeshData mHatch   = meshgen::buildTrafficHatchback();
    meshgen::MeshData mSedan   = meshgen::buildTrafficSedan();
    meshgen::MeshData mVan     = meshgen::buildTrafficVan();
    meshgen::MeshData mSuv     = meshgen::buildTrafficSuv();
    meshgen::MeshData mBus     = meshgen::buildTrafficBus();
    meshgen::MeshData mTruck   = meshgen::buildTrafficTruck();

    meshgen::MeshData mTBump     = meshgen::buildTrafficBumper();
    meshgen::MeshData mTWhl      = meshgen::buildTrafficWheel();
    meshgen::MeshData mLightBar  = meshgen::buildInterceptorLightBar();
    meshgen::MeshData mTree      = meshgen::buildPineTree();
    meshgen::MeshData mRock      = meshgen::buildRock();
    meshgen::MeshData mLamp      = meshgen::buildStreetlamp();
    meshgen::MeshData mBldg      = meshgen::buildBuilding();
    meshgen::MeshData mGant      = meshgen::buildGantry();
    meshgen::MeshData mBoll      = meshgen::buildBollard();
    meshgen::MeshData mBridge    = meshgen::buildBridgeTower();
    meshgen::MeshData mTunnel    = meshgen::buildTunnelArch();
    meshgen::MeshData mSkyline   = meshgen::buildSkylineCluster();
    meshgen::MeshData mSpeedTrap = meshgen::buildSpeedTrapGate();

    heroCarTris_      = hero.totalHeroTris();
    trafficHatchTris_ = mHatch.triCount() + mTWhl.triCount() * 4;
    trafficSedanTris_ = mSedan.triCount() + mTWhl.triCount() * 4;
    trafficVanTris_   = mVan.triCount()   + mTWhl.triCount() * 4;

    std::printf("[Meshes] Hero Polo=%zu tris | Traffic: Hatch=%zu Sedan=%zu Van=%zu SUV=%zu Bus=%zu Truck=%zu\n",
                heroCarTris_, trafficHatchTris_, trafficSedanTris_, trafficVanTris_,
                mSuv.triCount() + mTWhl.triCount() * 4,
                mBus.triCount() + mTWhl.triCount() * 4,
                mTruck.triCount() + mTWhl.triCount() * 6);
    std::printf("[Meshes] Landmarks: Bridge=%zu Tunnel=%zu Skyline=%zu Trap=%zu | Props: Tree=%zu Bldg=%zu Lamp=%zu Gantry=%zu\n",
                mBridge.triCount(), mTunnel.triCount(), mSkyline.triCount(), mSpeedTrap.triCount(),
                mTree.triCount(), mBldg.triCount(), mLamp.triCount(), mGant.triCount());

    uploadMesh(hero.chassis,     carMesh_.vao,             carMesh_.vbo,             carMesh_.ebo,             carMesh_.indexCount,             false, carMesh_.instanceVbo);
    uploadMesh(hero.hood,        heroHoodMesh_.vao,        heroHoodMesh_.vbo,        heroHoodMesh_.ebo,        heroHoodMesh_.indexCount,        false, heroHoodMesh_.instanceVbo);
    uploadMesh(hero.frontBumper, heroFrontBumperMesh_.vao, heroFrontBumperMesh_.vbo, heroFrontBumperMesh_.ebo, heroFrontBumperMesh_.indexCount, false, heroFrontBumperMesh_.instanceVbo);
    uploadMesh(hero.rearBumper,  heroRearBumperMesh_.vao,  heroRearBumperMesh_.vbo,  heroRearBumperMesh_.ebo,  heroRearBumperMesh_.indexCount,  false, heroRearBumperMesh_.instanceVbo);
    uploadMesh(hero.wheel,       wheelMesh_.vao,           wheelMesh_.vbo,           wheelMesh_.ebo,           wheelMesh_.indexCount,           false, wheelMesh_.instanceVbo);

    uploadMesh(mHatch,    hatchMesh_.vao,         hatchMesh_.vbo,         hatchMesh_.ebo,         hatchMesh_.indexCount,         false, hatchMesh_.instanceVbo);
    uploadMesh(mSedan,    sedanMesh_.vao,         sedanMesh_.vbo,         sedanMesh_.ebo,         sedanMesh_.indexCount,         false, sedanMesh_.instanceVbo);
    uploadMesh(mVan,      vanMesh_.vao,           vanMesh_.vbo,           vanMesh_.ebo,           vanMesh_.indexCount,           false, vanMesh_.instanceVbo);
    uploadMesh(mSuv,      suvMesh_.vao,           suvMesh_.vbo,           suvMesh_.ebo,           suvMesh_.indexCount,           false, suvMesh_.instanceVbo);
    uploadMesh(mBus,      busMesh_.vao,           busMesh_.vbo,           busMesh_.ebo,           busMesh_.indexCount,           false, busMesh_.instanceVbo);
    uploadMesh(mTruck,    truckMesh_.vao,         truckMesh_.vbo,         truckMesh_.ebo,         truckMesh_.indexCount,         false, truckMesh_.instanceVbo);
    uploadMesh(mTBump,    trafficBumperMesh_.vao, trafficBumperMesh_.vbo, trafficBumperMesh_.ebo, trafficBumperMesh_.indexCount, false, trafficBumperMesh_.instanceVbo);
    uploadMesh(mTWhl,     trafficWheelMesh_.vao,  trafficWheelMesh_.vbo,  trafficWheelMesh_.ebo,  trafficWheelMesh_.indexCount,  false, trafficWheelMesh_.instanceVbo);
    uploadMesh(mLightBar, lightBarMesh_.vao,      lightBarMesh_.vbo,      lightBarMesh_.ebo,      lightBarMesh_.indexCount,      false, lightBarMesh_.instanceVbo);

    uploadMesh(mTree,      treeMesh_.vao,      treeMesh_.vbo,      treeMesh_.ebo,      treeMesh_.indexCount,      true, treeMesh_.instanceVbo);
    uploadMesh(mRock,      rockMesh_.vao,      rockMesh_.vbo,      rockMesh_.ebo,      rockMesh_.indexCount,      true, rockMesh_.instanceVbo);
    uploadMesh(mLamp,      lampMesh_.vao,      lampMesh_.vbo,      lampMesh_.ebo,      lampMesh_.indexCount,      true, lampMesh_.instanceVbo);
    uploadMesh(mBldg,      buildingMesh_.vao,  buildingMesh_.vbo,  buildingMesh_.ebo,  buildingMesh_.indexCount,  true, buildingMesh_.instanceVbo);
    uploadMesh(mGant,      gantryMesh_.vao,    gantryMesh_.vbo,    gantryMesh_.ebo,    gantryMesh_.indexCount,    true, gantryMesh_.instanceVbo);
    uploadMesh(mBoll,      bollardMesh_.vao,   bollardMesh_.vbo,   bollardMesh_.ebo,   bollardMesh_.indexCount,   true, bollardMesh_.instanceVbo);
    uploadMesh(mBridge,    bridgeMesh_.vao,    bridgeMesh_.vbo,    bridgeMesh_.ebo,    bridgeMesh_.indexCount,    true, bridgeMesh_.instanceVbo);
    uploadMesh(mTunnel,    tunnelMesh_.vao,    tunnelMesh_.vbo,    tunnelMesh_.ebo,    tunnelMesh_.indexCount,    true, tunnelMesh_.instanceVbo);
    uploadMesh(mSkyline,   skylineMesh_.vao,   skylineMesh_.vbo,   skylineMesh_.ebo,   skylineMesh_.indexCount,   true, skylineMesh_.instanceVbo);
    uploadMesh(mSpeedTrap, speedTrapMesh_.vao, speedTrapMesh_.vbo, speedTrapMesh_.ebo, speedTrapMesh_.indexCount, true, speedTrapMesh_.instanceVbo);
}

void Renderer::buildChunkSlot(int /*slotIdx*/, int32_t cx, int32_t cz, ChunkGpuData& outData, const World& world) {
    // 10 floats per vertex: pos(3) + normal(3) + biomeWeights(4)
    const float minX = static_cast<float>(cx) * kChunkSize;
    const float minZ = static_cast<float>(cz) * kChunkSize;
    const float step = kChunkSize / static_cast<float>(kChunkVerts - 1);

    size_t idx = 0;
    for (int gz = 0; gz < kChunkVerts; ++gz) {
        float wz = minZ + static_cast<float>(gz) * step;
        for (int gx = 0; gx < kChunkVerts; ++gx) {
            float wx = minX + static_cast<float>(gx) * step;
            float wy = world.terrainHeight(wx, wz);
            Vec3 n = world.terrainNormal(wx, wz, 2.5f);
            float bw[4];
            world.biomeWeights(wx, wz, bw);

            chunkVertScratch_[idx++] = wx;
            chunkVertScratch_[idx++] = wy;
            chunkVertScratch_[idx++] = wz;
            chunkVertScratch_[idx++] = n.x;
            chunkVertScratch_[idx++] = n.y;
            chunkVertScratch_[idx++] = n.z;
            chunkVertScratch_[idx++] = bw[0];
            chunkVertScratch_[idx++] = bw[1];
            chunkVertScratch_[idx++] = bw[2];
            chunkVertScratch_[idx++] = bw[3];
        }
    }

    const GLsizeiptr byteSize = static_cast<GLsizeiptr>(chunkVertScratch_.size() * sizeof(float));
    // All 49 chunk VAOs/VBOs are pre-allocated in init() -> strictly in-place glBufferSubData!
    gl::bindBuffer(GL_ARRAY_BUFFER_V, outData.vbo);
    gl::bufferSubData(GL_ARRAY_BUFFER_V, 0, byteSize, chunkVertScratch_.data());

    // Regenerate deterministic instanced props & scale landmarks for this chunk (zero realloc!)
    world.generateChunkProps(cx, cz, rawTrees_, rawRocks_, rawLamps_,
                             &rawBuildings_, &rawGantries_, &rawBollards_,
                             &rawBridges_, &rawTunnels_, &rawSkylines_,
                             &rawSpeedTraps_);
    auto convert = [](const std::vector<PropInstance>& src, std::vector<PropGpuInstance>& dst, size_t maxCap) {
        dst.clear();
        const size_t n = std::min(src.size(), maxCap);
        for (size_t i = 0; i < n; ++i) {
            const auto& p = src[i];
            dst.push_back({p.pos.x, p.pos.y, p.pos.z, p.yaw, p.scale,
                           static_cast<float>(p.tint) / 255.0f});
        }
    };
    convert(rawTrees_,      outData.trees,      kChunkMaxTrees);
    convert(rawRocks_,      outData.rocks,      kChunkMaxRocks);
    convert(rawLamps_,      outData.lamps,      kChunkMaxLamps);
    convert(rawBuildings_,  outData.buildings,  kChunkMaxBuildings);
    convert(rawGantries_,   outData.gantries,   kChunkMaxGantries);
    convert(rawBollards_,   outData.bollards,   kChunkMaxBollards);
    convert(rawBridges_,    outData.bridges,    kChunkMaxBridges);
    convert(rawTunnels_,    outData.tunnels,    kChunkMaxTunnels);
    convert(rawSkylines_,   outData.skylines,   kChunkMaxSkylines);
    convert(rawSpeedTraps_, outData.speedTraps, kChunkMaxSpeedTraps);
    dirtyInstances_ = true;
}

void Renderer::rebuildInstanceBuffers() {
    allTrees_.clear();
    allRocks_.clear();
    allLamps_.clear();
    allBuildings_.clear();
    allGantries_.clear();
    allBollards_.clear();
    allBridges_.clear();
    allTunnels_.clear();
    allSkylines_.clear();
    allSpeedTraps_.clear();

    auto appendClamped = [](std::vector<PropGpuInstance>& dst, const std::vector<PropGpuInstance>& src, size_t maxCap) {
        size_t avail = (dst.size() < maxCap) ? (maxCap - dst.size()) : 0;
        size_t copyN = std::min(src.size(), avail);
        dst.insert(dst.end(), src.begin(), src.begin() + static_cast<std::ptrdiff_t>(copyN));
    };

    for (int i = 0; i < chunks_.kCapacity; ++i) {
        const auto& slot = chunks_.at(i);
        if (!slot.occupied) continue;
        appendClamped(allTrees_,      slot.data.trees,      kMaxAllTrees);
        appendClamped(allRocks_,      slot.data.rocks,      kMaxAllRocks);
        appendClamped(allLamps_,      slot.data.lamps,      kMaxAllLamps);
        appendClamped(allBuildings_,  slot.data.buildings,  kMaxAllBuildings);
        appendClamped(allGantries_,   slot.data.gantries,   kMaxAllGantries);
        appendClamped(allBollards_,   slot.data.bollards,   kMaxAllBollards);
        appendClamped(allBridges_,    slot.data.bridges,    kMaxAllBridges);
        appendClamped(allTunnels_,    slot.data.tunnels,    kMaxAllTunnels);
        appendClamped(allSkylines_,   slot.data.skylines,   kMaxAllSkylines);
        appendClamped(allSpeedTraps_, slot.data.speedTraps, kMaxAllSpeedTraps);
    }

    treeCount_      = static_cast<int>(allTrees_.size());
    rockCount_      = static_cast<int>(allRocks_.size());
    lampCount_      = static_cast<int>(allLamps_.size());
    buildingCount_  = static_cast<int>(allBuildings_.size());
    gantryCount_    = static_cast<int>(allGantries_.size());
    bollardCount_   = static_cast<int>(allBollards_.size());
    bridgeCount_    = static_cast<int>(allBridges_.size());
    tunnelCount_    = static_cast<int>(allTunnels_.size());
    skylineCount_   = static_cast<int>(allSkylines_.size());
    speedTrapCount_ = static_cast<int>(allSpeedTraps_.size());

    // Strictly in-place glBufferSubData into pre-allocated fixed-size GPU VBOs!
    auto uploadSub = [](GLuint vbo, const std::vector<PropGpuInstance>& v) {
        if (v.empty()) return;
        size_t bytes = v.size() * sizeof(PropGpuInstance);
        gl::bindBuffer(GL_ARRAY_BUFFER_V, vbo);
        gl::bufferSubData(GL_ARRAY_BUFFER_V, 0, static_cast<GLsizeiptr>(bytes), v.data());
    };
    uploadSub(treeMesh_.instanceVbo,      allTrees_);
    uploadSub(rockMesh_.instanceVbo,      allRocks_);
    uploadSub(lampMesh_.instanceVbo,      allLamps_);
    uploadSub(buildingMesh_.instanceVbo,  allBuildings_);
    uploadSub(gantryMesh_.instanceVbo,    allGantries_);
    uploadSub(bollardMesh_.instanceVbo,   allBollards_);
    uploadSub(bridgeMesh_.instanceVbo,    allBridges_);
    uploadSub(tunnelMesh_.instanceVbo,    allTunnels_);
    uploadSub(skylineMesh_.instanceVbo,   allSkylines_);
    uploadSub(speedTrapMesh_.instanceVbo, allSpeedTraps_);
    dirtyInstances_ = false;
}

void Renderer::updateEffects(const CarState& car, const World& world, bool brakeOrDrift, bool boost, float dt, float wetness) {
    if (dt <= 0.0f) return;

    // 1. Update active smoke/dust/boost/rain-spray/exhaust puffs
    smokeAlive_ = 0;
    for (auto& p : smoke_) {
        if (!p.alive) continue;
        p.age += dt;
        if (p.age >= p.life) {
            p.alive = false;
            continue;
        }
        p.pos += p.vel * dt;
        p.vel.x *= std::exp(-1.4f * dt);
        p.vel.z *= std::exp(-1.4f * dt);
        float grow = (p.kind == 2 || p.kind == 5) ? 0.55f : (p.kind == 3 ? 2.4f : (p.kind == 4 ? 1.15f : 1.7f));
        p.size += dt * grow;
        ++smokeAlive_;
    }

    // Fade old skidmarks slowly
    for (auto& s : skids_) {
        if (s.alpha > 0.0f) s.alpha = std::max(0.0f, s.alpha - dt * 0.035f);
    }

    const float sinYaw = std::sin(car.yaw);
    const float cosYaw = std::cos(car.yaw);
    static constexpr float kWx[4] = { 0.90f, -0.90f,  0.92f, -0.92f};
    static constexpr float kWz[4] = { 1.38f,  1.38f, -1.36f, -1.36f};
    const Vec3 right{cosYaw, 0.0f, -sinYaw};

    bool layMarks = !car.airborne && (car.driftFactor > 0.22f || (brakeOrDrift && car.speedKmh() > 18.0f));
    for (int i = 0; i < 4; ++i) {
        bool useWheel = (i >= 2) ? layMarks : (layMarks && brakeOrDrift);
        float wx = car.pos.x + kWx[i] * cosYaw + kWz[i] * sinYaw;
        float wz = car.pos.z - kWx[i] * sinYaw + kWz[i] * cosYaw;
        RoadQuery rq = world.queryRoad(wx, wz);
        float gY = (rq.valid && rq.dist <= rq.halfWidth + 1.15f) ? (rq.roadY + 0.065f) : (world.terrainHeight(wx, wz) + 0.06f);
        Vec3 cur{wx, gY, wz};

        if (useWheel && hasLastWheel_[i]) {
            float segLen = length(cur - lastWheelPos_[i]);
            if (segLen > 0.35f && segLen < 6.0f) {
                SkidSeg& sk = skids_[skidHead_];
                sk.a = lastWheelPos_[i];
                sk.b = cur;
                sk.right = right;
                sk.alpha = clampf(0.45f + car.driftFactor * 0.38f, 0.0f, 0.78f);
                skidHead_ = (skidHead_ + 1) % kMaxSkids;
                if (skidCount_ < kMaxSkids) ++skidCount_;
                lastWheelPos_[i] = cur;
            }
        } else {
            lastWheelPos_[i] = cur;
            hasLastWheel_[i] = useWheel;
        }
    }

    // 2. Spawn soft drift smoke, off-road dust, or turbo boost exhaust puffs
    bool offRoadDust = !car.airborne && !car.onRoad && car.speedKmh() > 24.0f;
    bool driftSmoke = !car.airborne && (car.driftFactor > 0.25f || (brakeOrDrift && car.speedKmh() > 30.0f));
    if (driftSmoke || offRoadDust || boost) {
        smokeSpawnAccum_ += dt;
        float interval = boost ? 0.025f : 0.038f;
        while (smokeSpawnAccum_ >= interval) {
            smokeSpawnAccum_ -= interval;
            auto spawn = [&](const Vec3& p, const Vec3& v, float sz, float life, uint8_t kind) {
                SmokePuff& sp = smoke_[smokeCursor_];
                smokeCursor_ = (smokeCursor_ + 1) % kMaxSmoke;
                if (!sp.alive) ++smokeAlive_;
                sp.pos = p;
                sp.vel = v;
                sp.size = sz;
                sp.age = 0.0f;
                sp.life = life;
                sp.kind = kind;
                sp.alive = true;
            };
            float j = (hashToUnit(static_cast<uint32_t>(smokeCursor_ * 2654435761u)) - 0.5f) * 0.4f;
            if (driftSmoke || offRoadDust) {
                for (int i = 2; i < 4; ++i) {
                    float wx = car.pos.x + kWx[i] * cosYaw + kWz[i] * sinYaw;
                    float wz = car.pos.z - kWx[i] * sinYaw + kWz[i] * cosYaw;
                    spawn({wx, car.pos.y - 0.25f, wz},
                          {j * 2.0f, 1.3f + std::abs(j) * 1.4f, j * 2.0f},
                          offRoadDust ? 0.65f : 0.52f,
                          offRoadDust ? 0.85f : 1.05f,
                          car.onRoad ? 0 : 1);
                }
            }
            if (boost) {
                float ex = car.pos.x - 2.35f * sinYaw;
                float ez = car.pos.z - 2.35f * cosYaw;
                spawn({ex, car.pos.y - 0.06f, ez},
                      {-sinYaw * 6.0f + j, 0.35f, -cosYaw * 6.0f + j},
                      0.38f, 0.24f, 2);
            }
        }
    }

    auto spawnPuff = [&](const Vec3& p, const Vec3& v, float sz, float life, uint8_t kind) {
        SmokePuff& sp = smoke_[smokeCursor_];
        smokeCursor_ = (smokeCursor_ + 1) % kMaxSmoke;
        if (!sp.alive) ++smokeAlive_;
        sp.pos = p;
        sp.vel = v;
        sp.size = sz;
        sp.age = 0.0f;
        sp.life = life;
        sp.kind = kind;
        sp.alive = true;
    };

    // High-RPM upshift dark exhaust puff + crisp flame pop right at the tailpipe!
    if (car.gear > fxPrevGear_ && fxPrevGear_ >= 1 && car.speedKmh() > 32.0f) {
        float ex = car.pos.x - 2.15f * sinYaw - 0.42f * cosYaw;
        float ez = car.pos.z - 2.15f * cosYaw + 0.42f * sinYaw;
        spawnPuff({ex, car.pos.y - 0.14f, ez}, {-sinYaw * 5.2f, 0.45f, -cosYaw * 5.2f}, 0.34f, 0.18f, 5);
        spawnPuff({ex, car.pos.y - 0.10f, ez}, {-sinYaw * 3.8f, 0.85f, -cosYaw * 3.8f}, 0.42f, 0.48f, 4);
    }
    fxPrevGear_ = car.gear;

    // Billowing cool water-spray mist plumes behind player rear tires in heavy rain!
    if (wetness > 0.35f && !car.airborne && car.onRoad && car.speedKmh() > 34.0f) {
        spraySpawnAccum_ += dt;
        float interval = lerpf(0.055f, 0.024f, clampf((car.speedKmh() - 34.0f) / 140.0f, 0.0f, 1.0f));
        while (spraySpawnAccum_ >= interval) {
            spraySpawnAccum_ -= interval;
            float spdMps = car.speedKmh() / 3.6f;
            float mistScale = clampf(wetness, 0.35f, 1.0f) * clampf(spdMps / 38.0f, 0.4f, 1.0f);
            float j = (hashToUnit(static_cast<uint32_t>(smokeCursor_ * 1664525u + 1013904223u)) - 0.5f) * 0.8f;
            for (int i = 2; i < 4; ++i) {
                float wx = car.pos.x + kWx[i] * cosYaw + (kWz[i] - 0.45f) * sinYaw;
                float wz = car.pos.z - kWx[i] * sinYaw + (kWz[i] - 0.45f) * cosYaw;
                spawnPuff({wx, car.pos.y - 0.22f, wz},
                          {-sinYaw * (spdMps * 0.18f) + j, 1.15f + mistScale * 0.9f, -cosYaw * (spdMps * 0.18f) + j},
                          0.58f + mistScale * 0.32f, 0.48f + mistScale * 0.22f, 3);
            }
        }
    }
    // 3. Update additive sparks & spinning low-poly debris shards
    for (auto& sp : sparks_) {
        if (!sp.alive) continue;
        sp.age += dt;
        if (sp.age >= sp.life) { sp.alive = false; continue; }
        sp.vel.y -= 18.0f * dt;
        sp.pos += sp.vel * dt;
        if (sp.pos.y < car.pos.y - 0.36f && sp.vel.y < 0.0f) {
            sp.pos.y = car.pos.y - 0.36f;
            sp.vel.y *= -0.45f;
            sp.vel.x *= 0.78f;
            sp.vel.z *= 0.78f;
        }
    }
    for (auto& d : debris_) {
        if (!d.alive) continue;
        d.age += dt;
        if (d.age >= d.life) { d.alive = false; continue; }
        d.vel.y -= 19.6f * dt;
        d.pos += d.vel * dt;
        d.angle += d.angVel * dt;
        if (d.pos.y < car.pos.y - 0.34f && d.vel.y < 0.0f) {
            d.pos.y = car.pos.y - 0.34f;
            d.vel.y *= -0.35f;
            d.vel.x *= 0.65f;
            d.vel.z *= 0.65f;
            d.angVel *= 0.6f;
        }
    }

    // 4. Update detached rigid-body car parts (hood, front/rear bumpers, traffic bumpers)
    for (auto& dp : detached_) {
        if (!dp.alive) continue;
        dp.age += dt;
        if (dp.age >= dp.life) { dp.alive = false; continue; }
        dp.vel.y -= 18.5f * dt;
        dp.pos += dp.vel * dt;
        dp.rot += dp.angVel * dt;

        RoadQuery rq = world.queryRoad(dp.pos.x, dp.pos.z);
        float gY = (rq.valid && rq.dist <= rq.halfWidth + 1.25f)
            ? (rq.roadY + 0.14f)
            : (world.terrainHeight(dp.pos.x, dp.pos.z) + 0.14f);
        if (dp.pos.y < gY && dp.vel.y < 0.0f) {
            dp.pos.y = gY;
            dp.vel.y *= -0.34f;
            dp.vel.x *= 0.72f;
            dp.vel.z *= 0.72f;
            dp.angVel = dp.angVel * 0.64f;
        }
    }
}

void Renderer::spawnDetachedPart(DetachedPartKind kind, const Vec3& pos, const Vec3& vel,
                                 const Vec3& rot, const Vec3& angVel, const Vec3& tint) {
    DetachedPart& dp = detached_[detachedCursor_];
    detachedCursor_ = (detachedCursor_ + 1) % kMaxDetachedParts;
    dp.kind = kind;
    dp.pos = pos;
    dp.vel = vel;
    dp.rot = rot;
    dp.angVel = angVel;
    dp.tint = tint;
    dp.age = 0.0f;
    dp.life = 6.2f;
    dp.alive = true;
}

void Renderer::updateTrafficEffects(const TrafficSystem& traffic, const CarState& car, float wetness, float dt) {
    if (wetness <= 0.35f || dt <= 0.0f) return;
    trafficSprayAccum_ += dt;
    if (trafficSprayAccum_ < 0.065f) return;
    trafficSprayAccum_ = 0.0f;

    int spawned = 0;
    for (const auto& ai : traffic.cars()) {
        if (ai.knocked || (ai.isPursuit && !ai.activePursuit) || ai.speed < 9.0f) continue;
        float dx = ai.pos.x - car.pos.x;
        float dz = ai.pos.z - car.pos.z;
        float dSq = dx * dx + dz * dz;
        if (dSq > 58.0f * 58.0f) continue;

        float sy = std::sin(ai.yaw), cy = std::cos(ai.yaw);
        float rearDist = TrafficSystem::archetypeHalfLength(ai.archetype) * 0.85f;
        float halfW = TrafficSystem::archetypeHalfWidth(ai.archetype) * 0.78f;
        float scale = (ai.archetype >= 4) ? 1.25f : 0.78f;
        for (int s = -1; s <= 1; s += 2) {
            SmokePuff& sp = smoke_[smokeCursor_];
            smokeCursor_ = (smokeCursor_ + 1) % kMaxSmoke;
            if (!sp.alive) ++smokeAlive_;
            sp.pos = {
                ai.pos.x - sy * rearDist + cy * (static_cast<float>(s) * halfW),
                ai.pos.y + 0.25f,
                ai.pos.z - cy * rearDist - sy * (static_cast<float>(s) * halfW)
            };
            sp.vel = {-sy * 3.5f, 1.35f * scale, -cy * 3.5f};
            sp.size = 0.65f * scale;
            sp.age = 0.0f;
            sp.life = 0.45f;
            sp.kind = 3; // cool rain mist spray
            sp.alive = true;
        }
        if (++spawned >= 6) break;
    }
}

void Renderer::syncTrafficDrops(TrafficSystem& traffic) {
    for (auto& ai : traffic.carsMutable()) {
        if (!ai.pendingBumperDrop) continue;
        ai.pendingBumperDrop = false;
        Vec3 pc = TrafficSystem::paintColor(ai.colorIdx);
        Vec3 n = normalize(ai.lastHitNormal + Vec3{0.0f, 0.35f, 0.0f});
        spawnDetachedPart(DetachedPartKind::TrafficBumper,
                          ai.lastHitPos,
                          ai.knockVel * 0.65f + n * 5.8f + Vec3{0.0f, 3.6f, 0.0f},
                          {0.0f, ai.yaw, 0.0f},
                          {3.8f, 5.2f, -2.6f},
                          pc);
    }
}

void Renderer::spawnImpactFX(const Vec3& pos, const Vec3& normal, float strength) {
    Vec3 n = normalize(normal);
    int sparkCount = static_cast<int>(18.0f + strength * 28.0f);
    for (int i = 0; i < sparkCount; ++i) {
        Spark& sp = sparks_[sparkCursor_];
        sparkCursor_ = (sparkCursor_ + 1) % kMaxSparks;
        float r1 = (hashToUnit(static_cast<uint32_t>((sparkCursor_ + i) * 747796405u)) - 0.5f) * 2.0f;
        float r2 = hashToUnit(static_cast<uint32_t>((sparkCursor_ + i * 3) * 2891336453u));
        float r3 = (hashToUnit(static_cast<uint32_t>((sparkCursor_ + i * 5) * 277803737u)) - 0.5f) * 2.0f;
        float spd = (6.0f + r2 * 14.0f) * (0.6f + strength * 0.6f);
        sp.pos = pos;
        sp.vel = (n * 0.85f + Vec3{r1 * 0.7f, 0.35f + r2 * 0.75f, r3 * 0.7f}) * spd;
        sp.age = 0.0f;
        sp.life = 0.32f + r2 * 0.42f;
        sp.alive = true;
    }

    int shardCount = static_cast<int>(5.0f + strength * 9.0f);
    for (int i = 0; i < shardCount; ++i) {
        DebrisShard& d = debris_[debrisCursor_];
        debrisCursor_ = (debrisCursor_ + 1) % kMaxDebris;
        float r1 = (hashToUnit(static_cast<uint32_t>((debrisCursor_ + i) * 1664525u + 1013904223u)) - 0.5f) * 2.0f;
        float r2 = hashToUnit(static_cast<uint32_t>((debrisCursor_ + i * 7) * 22695477u + 1u));
        float r3 = (hashToUnit(static_cast<uint32_t>((debrisCursor_ + i * 11) * 1103515245u + 12345u)) - 0.5f) * 2.0f;
        d.pos = pos + Vec3{r1 * 0.25f, 0.15f, r3 * 0.25f};
        d.vel = (n * 0.55f + Vec3{r1 * 0.8f, 0.65f + r2 * 0.8f, r3 * 0.8f}) * (4.0f + r2 * 7.5f);
        d.angle = r1 * kPi;
        d.angVel = (r1 >= 0.0f ? 1.0f : -1.0f) * (6.0f + r2 * 10.0f);
        d.size = 0.10f + r2 * 0.14f;
        d.age = 0.0f;
        d.life = 1.1f + r2 * 0.9f;
        d.alive = true;
    }
}

void Renderer::spawnContactSparks(const Vec3& pos, const Vec3& normal, float strength) {
    Vec3 n = normalize(normal + Vec3{0.001f, 0.25f, 0.001f});
    int sparkCount = static_cast<int>(6.0f + clampf(strength, 0.0f, 1.0f) * 14.0f);
    for (int i = 0; i < sparkCount; ++i) {
        Spark& sp = sparks_[sparkCursor_];
        sparkCursor_ = (sparkCursor_ + 1) % kMaxSparks;
        float r1 = (hashToUnit(static_cast<uint32_t>((sparkCursor_ + i * 3) * 747796405u)) - 0.5f) * 2.0f;
        float r2 = hashToUnit(static_cast<uint32_t>((sparkCursor_ + i * 5) * 2891336453u));
        float r3 = (hashToUnit(static_cast<uint32_t>((sparkCursor_ + i * 7) * 277803737u)) - 0.5f) * 2.0f;
        float spd = (5.0f + r2 * 11.5f) * (0.55f + strength * 0.65f);
        sp.pos = pos;
        sp.vel = (n * 0.90f + Vec3{r1 * 0.72f, 0.28f + r2 * 0.68f, r3 * 0.72f}) * spd;
        sp.age = 0.0f;
        sp.life = 0.22f + r2 * 0.28f;
        sp.alive = true;
    }
}

void Renderer::triggerMicroHitstop(float sec) {
    float s = clampf(sec, 0.0f, 0.032f);
    if (s > microHitstopTimer_) {
        microHitstopTimer_ = s;
        crashFlash_ = std::max(crashFlash_, clampf(s * 14.0f, 0.14f, 0.38f));
    }
}

float Renderer::updateCrashState(const CarState& car, float realDt, bool cancelPressed) {
    if (hazardTimer_ > 0.0f) hazardTimer_ = std::max(0.0f, hazardTimer_ - realDt);
    if (crashFlash_ > 0.0f)  crashFlash_  = std::max(0.0f, crashFlash_  - realDt * 2.6f);
    if (microHitstopTimer_ > 0.0f) {
        microHitstopTimer_ = std::max(0.0f, microHitstopTimer_ - realDt);
        if (!cancelPressed && crashTimer_ <= 0.0f) {
            crashTimeScale_ = 0.0f;
            return 0.0f;
        }
    }

    // Detect fresh high-G collision event
    if (car.impactSeq != seenImpactSeq_) {
        seenImpactSeq_ = car.impactSeq;
        if (car.lastImpactStrength >= 0.42f && crashTimer_ <= 0.15f) {
            crashStrength_ = clampf(car.lastImpactStrength, 0.42f, 1.0f);
            crashNormal_ = normalize(car.lastImpactNormal + Vec3{0.001f, 0.0f, 0.0f});
            crashDuration_ = 2.35f;
            crashTimer_ = crashDuration_;
            crashFlash_ = clampf(crashStrength_ * 0.95f, 0.35f, 1.0f);
            hazardTimer_ = 6.5f; // flash taillights/hazards briefly post-crash!
            crashOrbit_ = (car.yaw >= 0.0f) ? 1.0f : -1.0f;
            spawnImpactFX(car.lastImpactPos, crashNormal_, crashStrength_);

            // Pop/detach multi-part hero VW Polo body panels as tumbling free rigid bodies!
            Vec3 fwd = car.forward();
            Vec3 right = car.right();
            float hitFwd = dot(crashNormal_, fwd);
            if (!frontBumperLost_ && (hitFwd < 0.25f || crashStrength_ >= 0.60f)) {
                frontBumperLost_ = true;
                Vec3 fbPos = car.pos + fwd * 1.94f + Vec3{0.0f, 0.04f, 0.0f};
                Vec3 fbVel = car.vel * 0.45f + fwd * 5.2f + right * (crashOrbit_ * 3.8f) + Vec3{0.0f, 4.4f, 0.0f};
                spawnDetachedPart(DetachedPartKind::HeroFrontBumper, fbPos, fbVel,
                                  {0.0f, car.yaw, 0.0f}, {3.6f, 4.8f * crashOrbit_, -2.9f}, {1.0f, 1.0f, 1.0f});
            }
            if (!rearBumperLost_ && (hitFwd > 0.25f || crashStrength_ >= 0.85f)) {
                rearBumperLost_ = true;
                Vec3 rbPos = car.pos - fwd * 1.94f + Vec3{0.0f, 0.07f, 0.0f};
                Vec3 rbVel = car.vel * 0.35f - fwd * 4.5f - right * (crashOrbit_ * 2.8f) + Vec3{0.0f, 3.8f, 0.0f};
                spawnDetachedPart(DetachedPartKind::HeroRearBumper, rbPos, rbVel,
                                  {0.0f, car.yaw, 0.0f}, {-2.8f, -4.1f * crashOrbit_, 2.4f}, {1.0f, 1.0f, 1.0f});
            }
            if (!hoodLost_ && crashStrength_ >= 0.68f) {
                hoodLost_ = true;
                Vec3 hPos = car.pos + fwd * 1.28f + Vec3{0.0f, 0.50f, 0.0f};
                Vec3 hVel = car.vel * 0.52f + fwd * 3.8f + right * (-crashOrbit_ * 3.1f) + Vec3{0.0f, 5.8f, 0.0f};
                spawnDetachedPart(DetachedPartKind::HeroHood, hPos, hVel,
                                  {-0.25f, car.yaw, 0.0f}, {-5.4f, 2.2f * crashOrbit_, 3.1f}, {1.0f, 1.0f, 1.0f});
            } else if (!hoodLost_) {
                hoodPopAngle_ = std::max(hoodPopAngle_, 0.36f + crashStrength_ * 0.22f);
            }
        }
    }

    if (crashTimer_ <= 0.0f) {
        crashTimeScale_ = 1.0f;
        return 1.0f;
    }

    // Allow tapping throttle/reset after initial punch to exit Impact Time early
    float elapsed = crashDuration_ - crashTimer_;
    if (cancelPressed && elapsed > 0.35f) {
        crashTimer_ = 0.0f;
        crashTimeScale_ = 1.0f;
        return 1.0f;
    }

    crashTimer_ = std::max(0.0f, crashTimer_ - realDt);
    // Impact Time profile:
    //   0.00..0.05s : Hitstop freeze (0.0)
    //   0.05..1.85s : Dramatic slow-mo (0.25)
    //   1.85..2.35s : Smooth ramp back up to 1.0
    if (elapsed < 0.05f) {
        crashTimeScale_ = 0.0f;
    } else if (elapsed < 1.85f) {
        crashTimeScale_ = 0.25f;
    } else {
        float t = clampf((elapsed - 1.85f) / (crashDuration_ - 1.85f), 0.0f, 1.0f);
        crashTimeScale_ = lerpf(0.25f, 1.0f, smoothstep(0.0f, 1.0f, t));
    }
    return crashTimeScale_;
}

void Renderer::drawContactShadows(const World& world, const CarState& car, const TrafficSystem* traffic,
                                  const Mat4& viewProj, float nightFactor, bool showPlayer) {
    fxVerts_.clear();
    auto groundAt = [&](float px, float pz) -> float {
        RoadQuery rq = world.queryRoad(px, pz);
        if (rq.valid && rq.dist <= rq.halfWidth + 1.15f) {
            float absOff = std::abs(rq.signedOffset);
            float crown = 0.04f + (1.0f - clampf(absOff / std::max(rq.halfWidth, 1.0f), 0.0f, 1.0f)) * 0.06f;
            return rq.roadY + crown + 0.02f;
        }
        return world.terrainHeight(px, pz) + 0.05f;
    };

    auto pushShadow = [&](const Vec3& pos, float yaw, float rollTilt, float pitchTilt,
                          float latG, float longG, float refGroundY, float baseHw, float baseHl) {
        float altitude = std::max(0.0f, refGroundY);
        float airScale = 1.0f + clampf(altitude * 0.22f, 0.0f, 0.65f);
        float airFade = 1.0f / (1.0f + altitude * 0.68f);

        float hw = baseHw * (1.0f + std::abs(rollTilt) * 0.65f) * airScale;
        float hl = baseHl * (1.0f + std::abs(pitchTilt) * 0.55f) * airScale;

        // Weight-transfer shift: lean outward / dive forward shifts contact shadow subtly
        float latShift  = clampf(rollTilt * 0.95f - latG * 0.055f, -0.28f, 0.28f);
        float longShift = clampf(pitchTilt * 1.10f - longG * 0.05f, -0.32f, 0.32f);

        float s = std::sin(yaw);
        float c = std::cos(yaw);
        Vec3 fwd{s, 0.0f, c};
        Vec3 left{c, 0.0f, -s};
        Vec3 center = pos + left * latShift + fwd * longShift;

        Vec3 p0 = center - left * hw - fwd * hl;
        Vec3 p1 = center + left * hw - fwd * hl;
        Vec3 p2 = center + left * hw + fwd * hl;
        Vec3 p3 = center - left * hw + fwd * hl;
        p0.y = groundAt(p0.x, p0.z);
        p1.y = groundAt(p1.x, p1.z);
        p2.y = groundAt(p2.x, p2.z);
        p3.y = groundAt(p3.x, p3.z);
        p0 = origin_.toLocal(p0);
        p1 = origin_.toLocal(p1);
        p2 = origin_.toLocal(p2);
        p3 = origin_.toLocal(p3);

        // Darker grounded contact occlusion during day, subtle ambient pool at night
        float a = lerpf(0.76f, 0.42f, nightFactor) * airFade;
        fxVerts_.push_back({p0.x, p0.y, p0.z, 0, 0, 0.01f, 0.015f, 0.025f, a});
        fxVerts_.push_back({p1.x, p1.y, p1.z, 1, 0, 0.01f, 0.015f, 0.025f, a});
        fxVerts_.push_back({p2.x, p2.y, p2.z, 1, 1, 0.01f, 0.015f, 0.025f, a});
        fxVerts_.push_back({p0.x, p0.y, p0.z, 0, 0, 0.01f, 0.015f, 0.025f, a});
        fxVerts_.push_back({p2.x, p2.y, p2.z, 1, 1, 0.01f, 0.015f, 0.025f, a});
        fxVerts_.push_back({p3.x, p3.y, p3.z, 0, 1, 0.01f, 0.015f, 0.025f, a});
    };

    if (showPlayer) {
        float gY = groundAt(car.pos.x, car.pos.z);
        float alt = (car.pos.y - 0.42f) - gY;
        pushShadow({car.pos.x, gY, car.pos.z}, car.yaw, car.rollTilt, car.pitchTilt, car.lateralG, car.longG, alt, 1.32f, 2.74f);
    }
    if (traffic) {
        for (const auto& ai : traffic->cars()) {
            float gY = groundAt(ai.pos.x, ai.pos.z);
            float hw = TrafficSystem::archetypeHalfWidth(ai.archetype) * 1.34f;
            float hl = TrafficSystem::archetypeHalfLength(ai.archetype) * 1.24f;
            pushShadow({ai.pos.x, gY, ai.pos.z}, ai.yaw, ai.rollTilt, 0.0f, 0.0f, 0.0f, 0.0f, hw, hl);
        }
    }

    if (fxVerts_.empty()) return;
    gl::useProgram(fxProg_);
    gl::uniformMatrix4fv(gl::getUniformLocation(fxProg_, "uViewProj"), 1, GL_FALSE_V, viewProj.m);
    gl::uniform1i(gl::getUniformLocation(fxProg_, "uSoftCircle"), 2);
    gl::enable(GL_BLEND_V);
    gl::blendFunc(GL_SRC_ALPHA_V, GL_ONE_MINUS_SRC_ALPHA_V);
    gl::depthMask(GL_FALSE_V);

    gl::bindVertexArray(fxVao_);
    gl::bindBuffer(GL_ARRAY_BUFFER_V, fxVbo_);
    size_t shadowVerts = std::min(fxVerts_.size(), kMaxFxVerts);
    gl::bufferSubData(GL_ARRAY_BUFFER_V, 0, static_cast<GLsizeiptr>(shadowVerts * sizeof(FxVertex)), fxVerts_.data());
    gl::drawArrays(GL_TRIANGLES_V, 0, static_cast<GLsizei>(shadowVerts));

    gl::depthMask(GL_TRUE_V);
    gl::disable(GL_BLEND_V);
}

void Renderer::drawFx(const Mat4& viewProj, const Vec3& camRight, const Vec3& camUp) {
    gl::useProgram(fxProg_);
    gl::uniformMatrix4fv(gl::getUniformLocation(fxProg_, "uViewProj"), 1, GL_FALSE_V, viewProj.m);
    gl::enable(GL_BLEND_V);
    gl::blendFunc(GL_SRC_ALPHA_V, GL_ONE_MINUS_SRC_ALPHA_V);
    gl::depthMask(GL_FALSE_V);

    // Helper: strictly in-place glBufferSubData (ZERO GPU reallocation during gameplay!)
    auto flushFx = [&](int mode) {
        if (fxVerts_.empty()) return;
        size_t n = std::min(fxVerts_.size(), kMaxFxVerts);
        gl::uniform1i(gl::getUniformLocation(fxProg_, "uSoftCircle"), mode);
        gl::bindVertexArray(fxVao_);
        gl::bindBuffer(GL_ARRAY_BUFFER_V, fxVbo_);
        gl::bufferSubData(GL_ARRAY_BUFFER_V, 0, static_cast<GLsizeiptr>(n * sizeof(FxVertex)), fxVerts_.data());
        gl::drawArrays(GL_TRIANGLES_V, 0, static_cast<GLsizei>(n));
    };

    // 1. Tire skidmarks ribbon quads
    fxVerts_.clear();
    for (int i = 0; i < kMaxSkids; ++i) {
        const auto& s = skids_[i];
        if (s.alpha <= 0.01f) continue;
        Vec3 hw = s.right * 0.20f;
        Vec3 a0 = origin_.toLocal(s.a - hw), a1 = origin_.toLocal(s.a + hw);
        Vec3 b0 = origin_.toLocal(s.b - hw), b1 = origin_.toLocal(s.b + hw);
        float a = s.alpha;
        fxVerts_.push_back({a0.x, a0.y, a0.z, 0, 0, 0.04f, 0.04f, 0.05f, a});
        fxVerts_.push_back({a1.x, a1.y, a1.z, 1, 0, 0.04f, 0.04f, 0.05f, a});
        fxVerts_.push_back({b1.x, b1.y, b1.z, 1, 1, 0.04f, 0.04f, 0.05f, a});
        fxVerts_.push_back({a0.x, a0.y, a0.z, 0, 0, 0.04f, 0.04f, 0.05f, a});
        fxVerts_.push_back({b1.x, b1.y, b1.z, 1, 1, 0.04f, 0.04f, 0.05f, a});
        fxVerts_.push_back({b0.x, b0.y, b0.z, 0, 1, 0.04f, 0.04f, 0.05f, a});
    }
    flushFx(0);

    // 2. Soft billowing smoke / off-road dust / turbo flame billboards
    fxVerts_.clear();
    for (const auto& p : smoke_) {
        if (!p.alive) continue;
        float t = p.age / p.life;
        float a = (1.0f - t) * ((p.kind == 2 || p.kind == 5) ? 0.90f : (p.kind == 3 ? 0.34f : (p.kind == 4 ? 0.50f : 0.44f)));
        float r = 0.86f, g = 0.88f, b = 0.90f;
        if (p.kind == 1)      { r = 0.72f; g = 0.56f; b = 0.40f; } // dusty tan
        else if (p.kind == 2) { r = 0.30f; g = 0.82f; b = 1.0f;  } // blue turbo flare
        else if (p.kind == 3) { r = 0.78f; g = 0.86f; b = 0.95f; } // cool rain water spray mist
        else if (p.kind == 4) { r = 0.16f; g = 0.16f; b = 0.19f; } // dark exhaust soot puff
        else if (p.kind == 5) { r = 1.0f;  g = lerpf(0.76f, 0.25f, t); b = lerpf(0.28f, 0.06f, t); } // upshift flame pop!

        Vec3 rx = camRight * p.size;
        Vec3 uy = camUp * p.size;
        Vec3 lp = origin_.toLocal(p.pos);
        Vec3 p0 = lp - rx - uy;
        Vec3 p1 = lp + rx - uy;
        Vec3 p2 = lp + rx + uy;
        Vec3 p3 = lp - rx + uy;
        fxVerts_.push_back({p0.x, p0.y, p0.z, 0, 0, r, g, b, a});
        fxVerts_.push_back({p1.x, p1.y, p1.z, 1, 0, r, g, b, a});
        fxVerts_.push_back({p2.x, p2.y, p2.z, 1, 1, r, g, b, a});
        fxVerts_.push_back({p0.x, p0.y, p0.z, 0, 0, r, g, b, a});
        fxVerts_.push_back({p2.x, p2.y, p2.z, 1, 1, r, g, b, a});
        fxVerts_.push_back({p3.x, p3.y, p3.z, 0, 1, r, g, b, a});
    }
    flushFx(1);

    // 3. Spinning low-poly matte debris shards
    fxVerts_.clear();
    for (const auto& d : debris_) {
        if (!d.alive) continue;
        float t = d.age / d.life;
        float a = clampf((1.0f - t) * 1.4f, 0.0f, 0.95f);
        float cs = std::cos(d.angle) * d.size;
        float sn = std::sin(d.angle) * d.size;
        Vec3 u = camRight * cs + camUp * sn;
        Vec3 v = camUp * cs - camRight * sn;
        Vec3 ld = origin_.toLocal(d.pos);
        Vec3 p0 = ld - u - v * 0.5f;
        Vec3 p1 = ld + u - v * 0.5f;
        Vec3 p2 = ld + v;
        fxVerts_.push_back({p0.x, p0.y, p0.z, 0, 0, 0.14f, 0.14f, 0.16f, a});
        fxVerts_.push_back({p1.x, p1.y, p1.z, 1, 0, 0.14f, 0.14f, 0.16f, a});
        fxVerts_.push_back({p2.x, p2.y, p2.z, 0.5f, 1, 0.24f, 0.20f, 0.18f, a});
    }
    flushFx(0);

    // 4. Additive bright emissive spark streaks flying along collision reflection normal!
    fxVerts_.clear();
    for (const auto& sp : sparks_) {
        if (!sp.alive) continue;
        float t = sp.age / sp.life;
        float a = clampf((1.0f - t) * 1.1f, 0.0f, 1.0f);
        Vec3 lsp = origin_.toLocal(sp.pos);
        Vec3 tail = lsp - sp.vel * 0.045f;
        Vec3 side = camRight * 0.032f;
        float r = 1.0f, g = lerpf(0.92f, 0.36f, t), b = lerpf(0.55f, 0.06f, t);
        Vec3 p0 = tail - side, p1 = tail + side, p2 = lsp + side, p3 = lsp - side;
        fxVerts_.push_back({p0.x, p0.y, p0.z, 0, 0, r, g, b, a * 0.4f});
        fxVerts_.push_back({p1.x, p1.y, p1.z, 1, 0, r, g, b, a * 0.4f});
        fxVerts_.push_back({p2.x, p2.y, p2.z, 1, 1, r, g, b, a});
        fxVerts_.push_back({p0.x, p0.y, p0.z, 0, 0, r, g, b, a * 0.4f});
        fxVerts_.push_back({p2.x, p2.y, p2.z, 1, 1, r, g, b, a});
        fxVerts_.push_back({p3.x, p3.y, p3.z, 0, 1, r, g, b, a});
    }
    if (!fxVerts_.empty()) {
        gl::blendFunc(GL_SRC_ALPHA_V, static_cast<GLenum>(1)); // GL_ONE additive metal sparks!
        flushFx(0);
        gl::blendFunc(GL_SRC_ALPHA_V, GL_ONE_MINUS_SRC_ALPHA_V);
    }

    gl::depthMask(GL_TRUE_V);
    gl::disable(GL_BLEND_V);
}

void Renderer::drawWeather(const Mat4& viewProj, const Vec3& camPos, const Vec3& camRight,
                           const Vec3& camUp, const Vec3& carVel, const Telemetry& tel) {
    if (tel.weatherIntensity <= 0.02f) return;
    gl::enable(GL_BLEND_V);
    gl::blendFunc(GL_SRC_ALPHA_V, GL_ONE_MINUS_SRC_ALPHA_V);
    gl::depthMask(GL_FALSE_V);

    gl::useProgram(weatherProg_);
    gl::uniformMatrix4fv(gl::getUniformLocation(weatherProg_, "uViewProj"), 1, GL_FALSE_V, viewProj.m);
    gl::uniform3f(gl::getUniformLocation(weatherProg_, "uCamPos"), camPos.x, camPos.y, camPos.z);
    gl::uniform3f(gl::getUniformLocation(weatherProg_, "uCamRight"), camRight.x, camRight.y, camRight.z);
    gl::uniform3f(gl::getUniformLocation(weatherProg_, "uCamUp"), camUp.x, camUp.y, camUp.z);
    gl::uniform3f(gl::getUniformLocation(weatherProg_, "uCarVel"), carVel.x, carVel.y, carVel.z);
    gl::uniform1f(gl::getUniformLocation(weatherProg_, "uTime"), tel.elapsedSec);
    gl::uniform1i(gl::getUniformLocation(weatherProg_, "uIsSnow"), (tel.weather == Weather::Snow) ? 1 : 0);
    gl::uniform1f(gl::getUniformLocation(weatherProg_, "uIntensity"), tel.weatherIntensity);

    // Zero-VBO weather: 320 procedural streaks/flakes generated purely from gl_VertexID!
    gl::bindVertexArray(skyVao_);
    gl::drawArrays(GL_TRIANGLES_V, 0, 320 * 6);

    gl::depthMask(GL_TRUE_V);
    gl::disable(GL_BLEND_V);
}

void Renderer::triggerNearMiss(float strength, float side) {
    if (strength > nearMissPulse_) {
        nearMissPulse_ = clampf(strength, 0.0f, 1.0f);
        nearMissSide_ = side;
    }
}

bool Renderer::ensureSceneFbo(int width, int height) {
    if (width <= 0 || height <= 0) return false;
    if (sceneFbo_ && sceneFboW_ == width && sceneFboH_ == height) return true;
    destroySceneFbo();

    gl::genTextures(1, &sceneColorTex_);
    gl::bindTexture(GL_TEXTURE_2D_V, sceneColorTex_);
    gl::texParameteri(GL_TEXTURE_2D_V, GL_TEXTURE_MIN_FILTER_V, static_cast<GLint>(GL_LINEAR_V));
    gl::texParameteri(GL_TEXTURE_2D_V, GL_TEXTURE_MAG_FILTER_V, static_cast<GLint>(GL_LINEAR_V));
    gl::texParameteri(GL_TEXTURE_2D_V, GL_TEXTURE_WRAP_S_V, static_cast<GLint>(GL_CLAMP_TO_EDGE_V));
    gl::texParameteri(GL_TEXTURE_2D_V, GL_TEXTURE_WRAP_T_V, static_cast<GLint>(GL_CLAMP_TO_EDGE_V));
    gl::texImage2D(GL_TEXTURE_2D_V, 0, static_cast<GLint>(GL_RGBA8_V), width, height, 0,
                   GL_RGBA_V, GL_UNSIGNED_BYTE_V, nullptr);

    gl::genRenderbuffers(1, &sceneDepthRbo_);
    gl::bindRenderbuffer(GL_RENDERBUFFER_V, sceneDepthRbo_);
    gl::renderbufferStorage(GL_RENDERBUFFER_V, GL_DEPTH_COMPONENT24_V, width, height);

    gl::genFramebuffers(1, &sceneFbo_);
    gl::bindFramebuffer(GL_FRAMEBUFFER_V, sceneFbo_);
    gl::framebufferTexture2D(GL_FRAMEBUFFER_V, GL_COLOR_ATTACHMENT0_V, GL_TEXTURE_2D_V, sceneColorTex_, 0);
    gl::framebufferRenderbuffer(GL_FRAMEBUFFER_V, GL_DEPTH_ATTACHMENT_V, GL_RENDERBUFFER_V, sceneDepthRbo_);

    GLenum status = gl::checkFramebufferStatus(GL_FRAMEBUFFER_V);
    gl::bindFramebuffer(GL_FRAMEBUFFER_V, 0);
    if (status != GL_FRAMEBUFFER_COMPLETE_V) {
        destroySceneFbo();
        return false;
    }
    sceneFboW_ = width;
    sceneFboH_ = height;
    return true;
}

void Renderer::destroySceneFbo() {
    if (sceneFbo_) { gl::deleteFramebuffers(1, &sceneFbo_); sceneFbo_ = 0; }
    if (sceneDepthRbo_) { gl::deleteRenderbuffers(1, &sceneDepthRbo_); sceneDepthRbo_ = 0; }
    if (sceneColorTex_) { gl::deleteTextures(1, &sceneColorTex_); sceneColorTex_ = 0; }
    sceneFboW_ = sceneFboH_ = 0;
}

void Renderer::drawRadialBlur(float blurStrength, float boostFactor, float aspect,
                              float tunnelFactor, float lightningFlash) {
    gl::bindFramebuffer(GL_FRAMEBUFFER_V, 0);
    gl::disable(GL_DEPTH_TEST_V);
    gl::depthMask(GL_FALSE_V);
    gl::disable(GL_BLEND_V);

    gl::useProgram(blurProg_);
    gl::activeTexture(GL_TEXTURE0_V);
    gl::bindTexture(GL_TEXTURE_2D_V, sceneColorTex_);
    gl::uniform1i(gl::getUniformLocation(blurProg_, "uSceneTex"), 0);
    // Focus slightly above center -> keeps player car & road ahead razor-sharp!
    gl::uniform2f(gl::getUniformLocation(blurProg_, "uFocusCenter"), 0.50f, 0.44f);
    gl::uniform1f(gl::getUniformLocation(blurProg_, "uBlurStrength"), blurStrength);
    gl::uniform1f(gl::getUniformLocation(blurProg_, "uAspect"), aspect);
    gl::uniform1f(gl::getUniformLocation(blurProg_, "uBoostFactor"), boostFactor);
    gl::uniform1i(gl::getUniformLocation(blurProg_, "uEnableBlur"), postProcess_.radialBlur ? 1 : 0);
    gl::uniform1i(gl::getUniformLocation(blurProg_, "uEnableGrade"), postProcess_.highSpeedGrade ? 1 : 0);
    gl::uniform1f(gl::getUniformLocation(blurProg_, "uTunnelFactor"), tunnelFactor);
    gl::uniform1f(gl::getUniformLocation(blurProg_, "uLightningFlash"), lightningFlash);

    gl::bindVertexArray(skyVao_);
    gl::drawArrays(GL_TRIANGLES_V, 0, 3);

    gl::depthMask(GL_TRUE_V);
    gl::enable(GL_DEPTH_TEST_V);
}

Vec3 Renderer::clampCrashCamPos(const World& world, const CarState& car, Vec3 desiredPos) {
    RoadQuery rq = world.queryRoad(desiredPos.x, desiredPos.z);
    float terrY = world.terrainHeight(desiredPos.x, desiredPos.z);
    bool inBand = rq.valid && (rq.dist <= rq.halfWidth + 4.5f);
    return clampCrashCamClearance(desiredPos, inBand, rq.signedOffset, rq.halfWidth,
                                  rq.closestPos, rq.right, rq.roadY, terrY, car.pos.y);
}

void Renderer::drawSpeedLines(float speedFactor, float crashFlash, float crashVig, float timeSec, float aspect) {
    if (speedFactor <= 0.01f && crashFlash <= 0.01f && crashVig <= 0.01f) return;
    gl::disable(GL_DEPTH_TEST_V);
    gl::depthMask(GL_FALSE_V);
    gl::enable(GL_BLEND_V);
    gl::blendFunc(GL_SRC_ALPHA_V, GL_ONE_MINUS_SRC_ALPHA_V);

    gl::useProgram(speedProg_);
    gl::uniform1f(gl::getUniformLocation(speedProg_, "uSpeedFactor"), speedFactor);
    gl::uniform1f(gl::getUniformLocation(speedProg_, "uCrashFlash"), crashFlash);
    gl::uniform1f(gl::getUniformLocation(speedProg_, "uCrashVignette"), crashVig);
    gl::uniform1f(gl::getUniformLocation(speedProg_, "uTime"), timeSec);
    gl::uniform1f(gl::getUniformLocation(speedProg_, "uAspect"), aspect);

    // Zero-VBO full-screen post-process triangle
    gl::bindVertexArray(skyVao_);
    gl::drawArrays(GL_TRIANGLES_V, 0, 3);

    gl::disable(GL_BLEND_V);
    gl::depthMask(GL_TRUE_V);
    gl::enable(GL_DEPTH_TEST_V);
}

void Renderer::render(const World& world, const CarState& car, const TrafficSystem* traffic,
                      const Telemetry& tel, int width, int height, uint64_t frameIndex) {
    // 0. Snap floating origin in ~200m steps so float32 GPU math stays tightly bounded!
    origin_.update(static_cast<double>(car.pos.x), static_cast<double>(car.pos.z));

    // 1. Stream active 7x7 terrain chunks around the car inside the 1,073 km^2 world
    chunks_.update(car.pos.x, car.pos.z, kChunkSize, frameIndex,
                   [&](int idx, int32_t cx, int32_t cz, ChunkGpuData& d) {
                       buildChunkSlot(idx, cx, cz, d, world);
                   });
    if (dirtyInstances_) rebuildInstanceBuffers();

    // 2. Dynamic camera (closer VW Polo hatchback chase, hood, scenic high, OR Impact Time crash cam!)
    Vec3 fwd = car.forward();
    Vec3 left = car.left();
    float speedNorm = clampf(car.speedKmh() / 205.0f, 0.0f, 1.0f);
    float boostAmt = (tel.boostHeld && car.boostFuel > 0.02f) ? 1.0f : 0.0f;

    // Detect gear upshift for crisp momentary FOV/pull-back kick!
    if (car.gear > prevGear_ && prevGear_ >= 1 && car.speedKmh() > 25.0f) {
        upshiftKick_ = 1.0f;
    }
    prevGear_ = car.gear;
    upshiftKick_ *= 0.86f;
    nearMissPulse_ *= 0.89f;
    if (nearMissPulse_ < 0.005f) nearMissPulse_ = 0.0f;

    float targetPull = clampf(car.longG * 1.45f, -0.55f, 0.95f) + upshiftKick_ * 0.45f + boostAmt * 0.35f;
    camPullBack_ = lerpf(camPullBack_, targetPull, 0.14f);

    Vec3 desiredPos, desiredTarget;
    Vec3 camUpHint{0.0f, 1.0f, 0.0f};
    float targetFovDeg = 58.0f;
    bool inCrash = (crashTimer_ > 0.0f);

    // Sync NFSMW/GTA:SA radial speed blur strength smoothly with FOV, nitro & near-misses!
    float targetBlur = inCrash ? 0.0f : clampf(
        smoothstep(0.52f, 0.96f, speedNorm) * 0.92f + boostAmt * 0.22f * speedNorm + nearMissPulse_ * 0.30f,
        0.0f, 1.0f);
    radialBlurStrength_ = lerpf(radialBlurStrength_, targetBlur, 0.18f);

    // Tiny adrenaline lateral offset away from passed traffic car on near-miss
    Vec3 nearMissLat = left * (-nearMissSide_ * nearMissPulse_ * 0.18f);

    if (inCrash) {
        // Burnout / GTA 6 Impact Time: low dramatic tracking angle orbiting slowly around car CoM
        // with bollard clearance & road-center bias so roadside posts never block the shot!
        float elapsed = crashDuration_ - crashTimer_;
        float orbitAng = elapsed * 0.55f * crashOrbit_;
        float dist = 4.6f + elapsed * 0.85f;
        Vec3 baseDir = normalize(Vec3{crashNormal_.x * 0.7f + fwd.x * 0.65f, 0.0f, crashNormal_.z * 0.7f + fwd.z * 0.65f});
        float co = std::cos(orbitAng), so = std::sin(orbitAng);
        Vec3 sideDir{baseDir.x * co + baseDir.z * so, 0.0f, -baseDir.x * so + baseDir.z * co};
        desiredPos = car.pos + sideDir * dist + Vec3{0.0f, 1.32f + elapsed * 0.14f, 0.0f};
        desiredPos = clampCrashCamPos(world, car, desiredPos);
        desiredTarget = car.pos + Vec3{0.0f, 0.42f, 0.0f};
        targetFovDeg = 54.0f + clampf(crashStrength_ * 8.0f, 0.0f, 8.0f);

        // Subtle Dutch roll (~6 deg) tilting horizon dramatically during crash!
        float dutch = (6.0f * (kPi / 180.0f)) * crashOrbit_ * clampf(crashTimer_ / 0.8f, 0.0f, 1.0f);
        Vec3 lookDir = normalize(desiredTarget - desiredPos);
        Vec3 rgt = normalize(cross(lookDir, Vec3{0.0f, 1.0f, 0.0f}));
        camUpHint = normalize(Vec3{0.0f, 1.0f, 0.0f} * std::cos(dutch) + rgt * std::sin(dutch));
    } else if (tel.camMode == 0) {
        // Closer cinematic hatchback chase camera (58 -> 82 deg + near-miss pulse + boost pull!)
        desiredPos = car.pos - fwd * (5.65f + camPullBack_) + nearMissLat + Vec3{0.0f, 2.08f + upshiftKick_ * 0.08f, 0.0f};
        desiredTarget = car.pos + fwd * 14.5f + Vec3{0.0f, 1.02f, 0.0f};
        targetFovDeg = 58.0f + speedNorm * 24.0f + upshiftKick_ * 2.2f + nearMissPulse_ * 4.2f;
    } else if (tel.camMode == 1) {
        desiredPos = car.pos + fwd * 0.9f + Vec3{0.0f, 1.06f, 0.0f};
        desiredTarget = car.pos + fwd * 30.0f + Vec3{0.0f, 0.85f, 0.0f};
        targetFovDeg = 64.0f + speedNorm * 18.0f + nearMissPulse_ * 3.5f;
    } else {
        desiredPos = car.pos - fwd * 22.0f + Vec3{0.0f, 14.5f, 0.0f};
        desiredTarget = car.pos + fwd * 14.0f + Vec3{0.0f, 0.6f, 0.0f};
        targetFovDeg = 56.0f;
    }

    if (!inCrash) {
        float camGround = world.terrainHeight(desiredPos.x, desiredPos.z);
        float minY = camGround + 0.92f;
        if (tel.camMode == 0) {
            RoadQuery cRq = world.queryRoad(desiredPos.x, desiredPos.z);
            if (cRq.valid && cRq.dist <= cRq.halfWidth + 4.5f) {
                minY = std::max(minY, cRq.roadY + 1.82f);
            }
            // Keep chase camera height cleanly above roof line during hard bumps/impacts
            minY = std::max(minY, car.pos.y + 1.15f);
        }
        desiredPos.y = std::max(desiredPos.y, minY);
    }

    if (!camInitialized_ || (tel.camMode == 1 && !inCrash)) {
        camPos_ = desiredPos;
        camTarget_ = desiredTarget;
        camFovDeg_ = targetFovDeg;
        camInitialized_ = true;
    } else {
        float lerpRate = inCrash ? 0.16f : 0.18f;
        camPos_ = lerp(camPos_, desiredPos, lerpRate);
        camTarget_ = lerp(camTarget_, desiredTarget, 0.24f);
        camFovDeg_ = lerpf(camFovDeg_, targetFovDeg, 0.14f);
    }
    if (inCrash) {
        camPos_ = clampCrashCamPos(world, car, camPos_);
    } else if (tel.camMode == 0) {
        // Guard interpolated camera height too so heavy collision impulses never dip into road/HUD
        camPos_.y = std::max(camPos_.y, car.pos.y + 1.12f);
    }

    // Subtle damped micro-shake scaled by speed^2 + near-miss adrenaline bump (plus crash shake!)
    float shakeAmp = (inCrash ? (crashFlash_ * 0.26f) : (speedNorm * speedNorm * 0.048f + nearMissPulse_ * 0.065f));
    Vec3 shakeOff{
        std::sin(tel.elapsedSec * 47.0f) * shakeAmp,
        std::cos(tel.elapsedSec * 53.0f) * shakeAmp * 0.75f,
        0.0f
    };

    const Vec3 localCamPos = origin_.toLocal(camPos_);
    const Vec3 localCamTarget = origin_.toLocal(camTarget_);
    float aspect = (height > 0) ? static_cast<float>(width) / static_cast<float>(height) : 1.77f;
    float fovRad = camFovDeg_ * (kPi / 180.0f);
    Mat4 view = Mat4::lookAt(localCamPos + shakeOff, localCamTarget, camUpHint);
    Mat4 proj = Mat4::perspective(fovRad, aspect, 0.35f, 1600.0f);
    Mat4 viewProj = Mat4::multiply(proj, view);

    Vec3 camFwd = normalize(localCamTarget - localCamPos);
    Vec3 camRight = normalize(cross(camFwd, camUpHint));
    Vec3 camUp = cross(camRight, camFwd);

    TimeLighting tl = evalTimeLighting(tel.timeOfDayHours);
    // Smooth 4-biome atmosphere & fog tint transitions (every ~2-3 km around highway loop!)
    float bw[4]{};
    world.biomeWeights(car.pos.x, car.pos.z, bw);
    // 0: Coastal Meadow (cool desaturated slate-blue), 1: Red Canyon (muted dusty haze),
    // 2: Neon City Expressway (restrained violet-blue mist), 3: Industrial/Bridge (cool steel haze)
    Vec3 bHoriz = Vec3{0.48f, 0.58f, 0.70f} * bw[0]
                + Vec3{0.58f, 0.49f, 0.44f} * bw[1]
                + Vec3{0.22f, 0.21f, 0.36f} * bw[2]
                + Vec3{0.44f, 0.49f, 0.55f} * bw[3];
    float bTintAmt = (1.0f - tl.nightFactor * 0.65f) * 0.38f + bw[2] * 0.26f;
    tl.skyHorizon = lerp(tl.skyHorizon, bHoriz, clampf(bTintAmt, 0.0f, 0.55f));
    if (bw[2] > 0.25f) {
        tl.skyZenith = lerp(tl.skyZenith, Vec3{0.08f, 0.11f, 0.24f}, bw[2] * 0.34f);
    }

    // Stormy overcast tint when raining or snowing
    if (tel.weatherIntensity > 0.01f) {
        Vec3 stormCol = (tel.weather == Weather::Snow)
            ? Vec3{0.72f, 0.78f, 0.86f}
            : Vec3{0.34f, 0.40f, 0.48f};
        float overcast = tel.weatherIntensity * (1.0f - tl.nightFactor * 0.75f) * 0.55f;
        tl.skyHorizon = lerp(tl.skyHorizon, stormCol, overcast);
        tl.skyZenith = lerp(tl.skyZenith, stormCol * 0.75f, overcast);
        tl.lightColor = lerp(tl.lightColor, stormCol * 0.9f, overcast * 0.6f);
    }
    if (tel.lightningFlash > 0.02f) {
        tl.skyHorizon = lerp(tl.skyHorizon, Vec3{0.52f, 0.64f, 0.86f}, tel.lightningFlash * 0.45f);
        tl.lightColor = lerp(tl.lightColor, Vec3{0.92f, 0.96f, 1.0f}, tel.lightningFlash * 0.55f);
    }
    float rawTunnel = world.tunnelFactorAt(car.pos.x, car.pos.z);
    tunnelExposure_ = lerpf(tunnelExposure_, rawTunnel, 0.18f);
    float fogDensity = 0.00145f + tel.weatherIntensity * 0.00075f + bw[3] * 0.00028f;

    // Bind offscreen scene FBO (always on in chase/hood so ACES Filmic tone mapping runs cleanly!)
    bool usePostFbo = (blurProg_ != 0) && (tel.camMode != 2) && ensureSceneFbo(width, height);
    gl::bindFramebuffer(GL_FRAMEBUFFER_V, usePostFbo ? sceneFbo_ : 0);

    gl::viewport(0, 0, width, height);
    gl::clearColor(tl.skyHorizon.x, tl.skyHorizon.y, tl.skyHorizon.z, 1.0f);
    gl::clear(GL_COLOR_BUFFER_BIT_V | GL_DEPTH_BUFFER_BIT_V);
    gl::disable(GL_CULL_FACE_V);

    // 3. Draw procedural sky dome (depth write off)
    gl::disable(GL_DEPTH_TEST_V);
    gl::depthMask(GL_FALSE_V);
    gl::useProgram(skyProg_);
    gl::uniform3f(gl::getUniformLocation(skyProg_, "uCamRight"), camRight.x, camRight.y, camRight.z);
    gl::uniform3f(gl::getUniformLocation(skyProg_, "uCamUp"), camUp.x, camUp.y, camUp.z);
    gl::uniform3f(gl::getUniformLocation(skyProg_, "uCamFwd"), camFwd.x, camFwd.y, camFwd.z);
    gl::uniform1f(gl::getUniformLocation(skyProg_, "uTanHalfFov"), std::tan(fovRad * 0.5f));
    gl::uniform1f(gl::getUniformLocation(skyProg_, "uAspect"), aspect);
    gl::uniform3f(gl::getUniformLocation(skyProg_, "uSunDir"), tl.sunDir.x, tl.sunDir.y, tl.sunDir.z);
    gl::uniform3f(gl::getUniformLocation(skyProg_, "uSkyZenith"), tl.skyZenith.x, tl.skyZenith.y, tl.skyZenith.z);
    gl::uniform3f(gl::getUniformLocation(skyProg_, "uSkyHorizon"), tl.skyHorizon.x, tl.skyHorizon.y, tl.skyHorizon.z);
    gl::uniform1f(gl::getUniformLocation(skyProg_, "uNightFactor"), tl.nightFactor);
    gl::bindVertexArray(skyVao_);
    gl::drawArrays(GL_TRIANGLES_V, 0, 3);

    // 3b. Pack up to 12 nearest dynamic AI/pursuit lights onto fixed stack arrays (zero heap alloc!)
    constexpr int kMaxAiLights = 12;
    float aiLightPos[kMaxAiLights * 4]{};
    float aiLightDir[kMaxAiLights * 4]{};
    int numAiLights = 0;
    Vec3 pursuitBouncePos{0.0f, -999.0f, 0.0f};
    Vec3 pursuitBounceCol{0.0f, 0.0f, 0.0f};
    float bestPursuitDistSq = 1e30f;
    const float strobePhase = std::fmod(tel.elapsedSec * 7.5f, 1.0f);
    if (traffic) {
        auto pushAiLight = [&](const Vec3& wp, float kind, const Vec3& fwdDir, float intensity) {
            if (numAiLights >= kMaxAiLights) return;
            Vec3 lp = origin_.toLocal(wp);
            int o = numAiLights * 4;
            aiLightPos[o + 0] = lp.x;
            aiLightPos[o + 1] = lp.y;
            aiLightPos[o + 2] = lp.z;
            aiLightPos[o + 3] = kind;
            aiLightDir[o + 0] = fwdDir.x;
            aiLightDir[o + 1] = fwdDir.y;
            aiLightDir[o + 2] = fwdDir.z;
            aiLightDir[o + 3] = intensity;
            ++numAiLights;
        };
        // Pass 1: priority for active pursuit interceptors & flashing amber wrecks
        for (const auto& ai : traffic->cars()) {
            float dSq = dot(ai.pos - car.pos, ai.pos - car.pos);
            if (dSq > 68.0f * 68.0f) continue;
            Vec3 aFwd{std::sin(ai.yaw), 0.0f, std::cos(ai.yaw)};
            if (ai.isPursuit && ai.activePursuit) {
                bool isRed = (strobePhase < 0.5f);
                pushAiLight(ai.pos + Vec3{0.0f, 1.45f, 0.0f}, isRed ? 2.0f : 3.0f, aFwd, 1.85f);
                if (dSq < bestPursuitDistSq) {
                    bestPursuitDistSq = dSq;
                    pursuitBouncePos = origin_.toLocal(ai.pos + Vec3{0.0f, 1.55f, 0.0f});
                    pursuitBounceCol = isRed ? Vec3{1.0f, 0.14f, 0.16f} : Vec3{0.16f, 0.54f, 1.0f};
                }
            } else if (ai.state == AiState::Wrecked) {
                if (std::fmod(tel.elapsedSec + ai.hazardPhase, 0.62f) < 0.34f) {
                    pushAiLight(ai.pos + Vec3{0.0f, 0.55f, 0.0f}, 4.0f, aFwd, 1.15f);
                }
            }
        }
        // Pass 2: nearest healthy/braking traffic cars (headlight cone at night + crimson brake pools!)
        for (const auto& ai : traffic->cars()) {
            if (numAiLights >= kMaxAiLights) break;
            if (ai.state == AiState::Wrecked || (ai.isPursuit && !ai.activePursuit)) continue;
            float dSq = dot(ai.pos - car.pos, ai.pos - car.pos);
            if (dSq > 58.0f * 58.0f) continue;
            Vec3 aFwd{std::sin(ai.yaw), 0.0f, std::cos(ai.yaw)};
            float hl = TrafficSystem::archetypeHalfLength(ai.archetype);
            if (ai.braking || tl.nightFactor > 0.25f) {
                pushAiLight(ai.pos - aFwd * (hl + 0.35f) + Vec3{0.0f, 0.55f, 0.0f}, 1.0f, aFwd, ai.braking ? 1.15f : 0.48f);
            }
            if (tl.nightFactor > 0.08f && numAiLights < kMaxAiLights) {
                pushAiLight(ai.pos + aFwd * (hl + 0.25f) + Vec3{0.0f, 0.65f, 0.0f}, 0.0f, aFwd, ai.headlightDim * 0.95f);
            }
        }
    }

    // 4. Draw streamed terrain chunks (vertices translated cleanly in shader via uOriginOffset!)
    gl::enable(GL_DEPTH_TEST_V);
    gl::depthMask(GL_TRUE_V);
    gl::depthFunc(GL_LESS_V);
    gl::useProgram(terrainProg_);
    gl::uniformMatrix4fv(gl::getUniformLocation(terrainProg_, "uViewProj"), 1, GL_FALSE_V, viewProj.m);
    setCommonLighting(terrainProg_, tl, localCamPos, car, origin_, fogDensity);
    gl::uniform1f(gl::getUniformLocation(terrainProg_, "uSnowCover"), tel.snowCover);
    gl::uniform1i(gl::getUniformLocation(terrainProg_, "uNumAiLights"), numAiLights);
    if (numAiLights > 0) {
        gl::uniform4fv(gl::getUniformLocation(terrainProg_, "uAiLightPos"), numAiLights, aiLightPos);
        gl::uniform4fv(gl::getUniformLocation(terrainProg_, "uAiLightDir"), numAiLights, aiLightDir);
    }
    for (int i = 0; i < chunks_.kCapacity; ++i) {
        const auto& slot = chunks_.at(i);
        if (!slot.occupied || !slot.data.vao) continue;
        gl::bindVertexArray(slot.data.vao);
        gl::drawElements(GL_TRIANGLES_V, terrainIndexCount_, GL_UNSIGNED_INT_V, nullptr);
    }

    // 5. Draw procedural/ASTC-hybrid spline highway (with wet mirror puddles & dynamic AI/pursuit light pools!)
    if (roadVao_ && roadIndexCount_ > 0) {
        gl::useProgram(roadProg_);
        gl::uniformMatrix4fv(gl::getUniformLocation(roadProg_, "uViewProj"), 1, GL_FALSE_V, viewProj.m);
        setCommonLighting(roadProg_, tl, localCamPos, car, origin_, fogDensity);
        gl::uniform1f(gl::getUniformLocation(roadProg_, "uWetness"), tel.wetness);
        gl::uniform1f(gl::getUniformLocation(roadProg_, "uSnowCover"), tel.snowCover);
        gl::uniform1f(gl::getUniformLocation(roadProg_, "uTunnelFactor"), tunnelExposure_);
        gl::uniform1i(gl::getUniformLocation(roadProg_, "uNumAiLights"), numAiLights);
        if (numAiLights > 0) {
            gl::uniform4fv(gl::getUniformLocation(roadProg_, "uAiLightPos"), numAiLights, aiLightPos);
            gl::uniform4fv(gl::getUniformLocation(roadProg_, "uAiLightDir"), numAiLights, aiLightDir);
        }
        gl::bindVertexArray(roadVao_);
        gl::drawElements(GL_TRIANGLES_V, roadIndexCount_, GL_UNSIGNED_INT_V, nullptr);
        // 5a. Draw deterministic drivable Y-fork bypass loop ribbons
        if (branchVao_ && branchIndexCount_ > 0) {
            gl::bindVertexArray(branchVao_);
            gl::drawElements(GL_TRIANGLES_V, branchIndexCount_, GL_UNSIGNED_INT_V, nullptr);
        }
    }

    // 5b. Draw grounding contact shadows on road/terrain plane under player & rivals
    drawContactShadows(world, car, traffic, viewProj, tl.nightFactor, tel.camMode != 1);

    // 6. Draw instanced props & monumental landmarks
    gl::useProgram(meshProg_);
    gl::uniformMatrix4fv(gl::getUniformLocation(meshProg_, "uViewProj"), 1, GL_FALSE_V, viewProj.m);
    setCommonLighting(meshProg_, tl, localCamPos, car, origin_, fogDensity);
    gl::uniform3f(gl::getUniformLocation(meshProg_, "uSkyZenith"), tl.skyZenith.x, tl.skyZenith.y, tl.skyZenith.z);
    gl::uniform3f(gl::getUniformLocation(meshProg_, "uSkyHorizon"), tl.skyHorizon.x, tl.skyHorizon.y, tl.skyHorizon.z);
    gl::uniform1f(gl::getUniformLocation(meshProg_, "uWetness"), tel.wetness);
    gl::uniform1f(gl::getUniformLocation(meshProg_, "uBrakeLight"), 0.0f);
    gl::uniform1f(gl::getUniformLocation(meshProg_, "uHazardBlink"), 0.0f);
    gl::uniform1f(gl::getUniformLocation(meshProg_, "uHeadlightDim"), 1.0f);
    gl::uniform1i(gl::getUniformLocation(meshProg_, "uBlinkerDir"), 0);
    gl::uniform1f(gl::getUniformLocation(meshProg_, "uPursuitStrobe"), 0.0f);
    gl::uniform3f(gl::getUniformLocation(meshProg_, "uPursuitLightPos"), pursuitBouncePos.x, pursuitBouncePos.y, pursuitBouncePos.z);
    gl::uniform3f(gl::getUniformLocation(meshProg_, "uPursuitLightColor"), pursuitBounceCol.x, pursuitBounceCol.y, pursuitBounceCol.z);
    gl::uniform3f(gl::getUniformLocation(meshProg_, "uTintColor"), 1.0f, 1.0f, 1.0f);
    gl::uniform1i(gl::getUniformLocation(meshProg_, "uReplacePaint"), 0);
    gl::uniform1i(gl::getUniformLocation(meshProg_, "uDetailMode"), 0);
    gl::uniform1i(gl::getUniformLocation(meshProg_, "uInstanced"), 1);

    if (treeCount_ > 0) {
        gl::bindVertexArray(treeMesh_.vao);
        gl::drawElementsInstanced(GL_TRIANGLES_V, treeMesh_.indexCount, GL_UNSIGNED_INT_V, nullptr, treeCount_);
    }
    if (rockCount_ > 0) {
        gl::bindVertexArray(rockMesh_.vao);
        gl::drawElementsInstanced(GL_TRIANGLES_V, rockMesh_.indexCount, GL_UNSIGNED_INT_V, nullptr, rockCount_);
    }
    if (lampCount_ > 0) {
        gl::bindVertexArray(lampMesh_.vao);
        gl::drawElementsInstanced(GL_TRIANGLES_V, lampMesh_.indexCount, GL_UNSIGNED_INT_V, nullptr, lampCount_);
    }
    if (buildingCount_ > 0) {
        gl::uniform1i(gl::getUniformLocation(meshProg_, "uDetailMode"), 2); // procedural/ASTC window grids!
        gl::bindVertexArray(buildingMesh_.vao);
        gl::drawElementsInstanced(GL_TRIANGLES_V, buildingMesh_.indexCount, GL_UNSIGNED_INT_V, nullptr, buildingCount_);
        gl::uniform1i(gl::getUniformLocation(meshProg_, "uDetailMode"), 0);
    }
    if (skylineCount_ > 0) {
        gl::uniform1i(gl::getUniformLocation(meshProg_, "uDetailMode"), 2);
        gl::bindVertexArray(skylineMesh_.vao);
        gl::drawElementsInstanced(GL_TRIANGLES_V, skylineMesh_.indexCount, GL_UNSIGNED_INT_V, nullptr, skylineCount_);
        gl::uniform1i(gl::getUniformLocation(meshProg_, "uDetailMode"), 0);
    }
    if (gantryCount_ > 0) {
        gl::bindVertexArray(gantryMesh_.vao);
        gl::drawElementsInstanced(GL_TRIANGLES_V, gantryMesh_.indexCount, GL_UNSIGNED_INT_V, nullptr, gantryCount_);
    }
    if (bollardCount_ > 0) {
        gl::bindVertexArray(bollardMesh_.vao);
        gl::drawElementsInstanced(GL_TRIANGLES_V, bollardMesh_.indexCount, GL_UNSIGNED_INT_V, nullptr, bollardCount_);
    }
    if (bridgeCount_ > 0) {
        gl::bindVertexArray(bridgeMesh_.vao);
        gl::drawElementsInstanced(GL_TRIANGLES_V, bridgeMesh_.indexCount, GL_UNSIGNED_INT_V, nullptr, bridgeCount_);
    }
    if (tunnelCount_ > 0) {
        gl::bindVertexArray(tunnelMesh_.vao);
        gl::drawElementsInstanced(GL_TRIANGLES_V, tunnelMesh_.indexCount, GL_UNSIGNED_INT_V, nullptr, tunnelCount_);
    }
    if (speedTrapCount_ > 0) {
        gl::bindVertexArray(speedTrapMesh_.vao);
        gl::drawElementsInstanced(GL_TRIANGLES_V, speedTrapMesh_.indexCount, GL_UNSIGNED_INT_V, nullptr, speedTrapCount_);
    }

    // 6b. Draw continuous corrugated W-beam steel guardrails along sharp highway curves
    gl::uniform1i(gl::getUniformLocation(meshProg_, "uInstanced"), 0);
    if (guardrailMesh_.vao && guardrailMesh_.indexCount > 0) {
        Mat4 grShift = Mat4::translate(origin_.toLocal(0.0f, 0.0f, 0.0f));
        gl::uniformMatrix4fv(gl::getUniformLocation(meshProg_, "uModel"), 1, GL_FALSE_V, grShift.m);
        gl::bindVertexArray(guardrailMesh_.vao);
        gl::drawElements(GL_TRIANGLES_V, guardrailMesh_.indexCount, GL_UNSIGNED_INT_V, nullptr);
    }

    // 7. Draw AI highway traffic (6 sculpted silhouettes + persistent wrecks + blinkers + pursuit interceptors!)
    const float wx[4] = { 0.86f, -0.86f,  0.87f, -0.87f};
    const float wz[4] = { 1.38f,  1.38f, -1.36f, -1.36f};
    if (traffic) {
        for (const auto& ai : traffic->cars()) {
            Vec3 pc = TrafficSystem::paintColor(ai.colorIdx);
            bool isWreck = (ai.state == AiState::Wrecked);
            bool hazardOn = isWreck && (std::fmod(tel.elapsedSec + ai.hazardPhase, 0.62f) < 0.34f);
            bool blinkOn  = (!isWreck && ai.blinkerDir != 0) && (std::fmod(tel.elapsedSec + ai.hazardPhase, 0.56f) < 0.30f);
            gl::uniform1i(gl::getUniformLocation(meshProg_, "uDetailMode"), 1);
            gl::uniform1i(gl::getUniformLocation(meshProg_, "uReplacePaint"), 1);
            gl::uniform3f(gl::getUniformLocation(meshProg_, "uTintColor"), pc.x, pc.y, pc.z);
            gl::uniform1f(gl::getUniformLocation(meshProg_, "uBrakeLight"), ai.braking ? 1.0f : 0.0f);
            gl::uniform1f(gl::getUniformLocation(meshProg_, "uHazardBlink"), hazardOn ? 1.0f : 0.0f);
            gl::uniform1f(gl::getUniformLocation(meshProg_, "uHeadlightDim"), ai.headlightDim);
            gl::uniform1i(gl::getUniformLocation(meshProg_, "uBlinkerDir"), blinkOn ? static_cast<int>(ai.blinkerDir) : 0);

            const GpuMesh& aiMesh = (ai.archetype == 5) ? truckMesh_
                                  : (ai.archetype == 4) ? busMesh_
                                  : (ai.archetype == 3) ? suvMesh_
                                  : (ai.archetype == 2) ? vanMesh_
                                  : (ai.archetype == 1) ? sedanMesh_
                                                        : hatchMesh_;

            Mat4 aiBase = Mat4::translate(origin_.toLocal(ai.pos));
            aiBase = Mat4::multiply(aiBase, Mat4::rotateY(ai.yaw));
            aiBase = Mat4::multiply(aiBase, Mat4::rotateX(ai.pitchTilt));
            Mat4 aiBody = Mat4::multiply(aiBase, Mat4::rotateZ(ai.rollTilt));
            gl::uniformMatrix4fv(gl::getUniformLocation(meshProg_, "uModel"), 1, GL_FALSE_V, aiBody.m);
            gl::bindVertexArray(aiMesh.vao);
            gl::drawElements(GL_TRIANGLES_V, aiMesh.indexCount, GL_UNSIGNED_INT_V, nullptr);

            // Roof-mounted flashing red/blue pursuit interceptor light bar!
            if (ai.isPursuit && ai.activePursuit && lightBarMesh_.vao) {
                gl::uniform1i(gl::getUniformLocation(meshProg_, "uDetailMode"), 4);
                gl::uniform1i(gl::getUniformLocation(meshProg_, "uReplacePaint"), 0);
                gl::uniform3f(gl::getUniformLocation(meshProg_, "uTintColor"), 1.0f, 1.0f, 1.0f);
                gl::uniform1f(gl::getUniformLocation(meshProg_, "uHazardBlink"), 0.0f);
                gl::uniform1i(gl::getUniformLocation(meshProg_, "uBlinkerDir"), 0);
                gl::uniform1f(gl::getUniformLocation(meshProg_, "uPursuitStrobe"), strobePhase);
                Mat4 lbm = Mat4::multiply(aiBody, Mat4::translate({0.0f, 1.56f, -0.05f}));
                lbm = Mat4::multiply(lbm, Mat4::scale({1.24f, 1.38f, 1.25f}));
                gl::uniformMatrix4fv(gl::getUniformLocation(meshProg_, "uModel"), 1, GL_FALSE_V, lbm.m);
                gl::bindVertexArray(lightBarMesh_.vao);
                gl::drawElements(GL_TRIANGLES_V, lightBarMesh_.indexCount, GL_UNSIGNED_INT_V, nullptr);
            }

            // Archetype-matched wheel track, axle spacing & scale (6 wheels on Flatbed Truck!)
            gl::uniform1i(gl::getUniformLocation(meshProg_, "uDetailMode"), 0);
            gl::uniform1i(gl::getUniformLocation(meshProg_, "uReplacePaint"), 0);
            gl::uniform3f(gl::getUniformLocation(meshProg_, "uTintColor"), 1.0f, 1.0f, 1.0f);
            gl::uniform1f(gl::getUniformLocation(meshProg_, "uBrakeLight"), 0.0f);
            gl::uniform1f(gl::getUniformLocation(meshProg_, "uHazardBlink"), 0.0f);
            gl::uniform1f(gl::getUniformLocation(meshProg_, "uHeadlightDim"), 1.0f);
            gl::uniform1i(gl::getUniformLocation(meshProg_, "uBlinkerDir"), 0);
            gl::bindVertexArray(trafficWheelMesh_.vao);
            if (ai.archetype == 5) {
                const float az[3] = { 4.45f, -0.45f, -4.65f };
                for (int a = 0; a < 3; ++a) {
                    for (int s = -1; s <= 1; s += 2) {
                        Mat4 wm = Mat4::multiply(aiBase, Mat4::translate({s * 1.12f, 0.44f, az[a]}));
                        wm = Mat4::multiply(wm, Mat4::rotateX(ai.wheelSpin));
                        wm = Mat4::multiply(wm, Mat4::scale({1.22f, 1.25f, 1.25f}));
                        gl::uniformMatrix4fv(gl::getUniformLocation(meshProg_, "uModel"), 1, GL_FALSE_V, wm.m);
                        gl::drawElements(GL_TRIANGLES_V, trafficWheelMesh_.indexCount, GL_UNSIGNED_INT_V, nullptr);
                    }
                }
            } else if (ai.archetype == 4) {
                const float az[2] = { 3.35f, -3.25f };
                for (int a = 0; a < 2; ++a) {
                    for (int s = -1; s <= 1; s += 2) {
                        Mat4 wm = Mat4::multiply(aiBase, Mat4::translate({s * 1.12f, 0.44f, az[a]}));
                        wm = Mat4::multiply(wm, Mat4::rotateX(ai.wheelSpin));
                        wm = Mat4::multiply(wm, Mat4::scale({1.20f, 1.24f, 1.24f}));
                        gl::uniformMatrix4fv(gl::getUniformLocation(meshProg_, "uModel"), 1, GL_FALSE_V, wm.m);
                        gl::drawElements(GL_TRIANGLES_V, trafficWheelMesh_.indexCount, GL_UNSIGNED_INT_V, nullptr);
                    }
                }
            } else {
                float tw = (ai.archetype == 2 || ai.archetype == 3) ? 0.88f : 0.78f;
                float wF = (ai.archetype == 2 || ai.archetype == 3) ? 1.56f : ((ai.archetype == 1) ? 1.38f : 1.24f);
                float wR = (ai.archetype == 2 || ai.archetype == 3) ? -1.48f : ((ai.archetype == 1) ? -1.34f : -1.20f);
                float wy = (ai.archetype == 3) ? 0.40f : 0.35f;
                const float awx[4] = { tw, -tw, tw, -tw };
                const float awz[4] = { wF,  wF, wR,  wR };
                for (int w = 0; w < 4; ++w) {
                    Mat4 wm = Mat4::multiply(aiBase, Mat4::translate({awx[w], wy, awz[w]}));
                    wm = Mat4::multiply(wm, Mat4::rotateX(ai.wheelSpin));
                    if (ai.archetype == 3) wm = Mat4::multiply(wm, Mat4::scale({1.08f, 1.14f, 1.14f}));
                    gl::uniformMatrix4fv(gl::getUniformLocation(meshProg_, "uModel"), 1, GL_FALSE_V, wm.m);
                    gl::drawElements(GL_TRIANGLES_V, trafficWheelMesh_.indexCount, GL_UNSIGNED_INT_V, nullptr);
                }
            }
        }
    }

    // 8. Draw multi-part hero VW Polo (chassis + hinged hood + detachable bumpers + 5-spoke wheels!)
    if (tel.camMode != 1 || inCrash) {
        gl::uniform1i(gl::getUniformLocation(meshProg_, "uDetailMode"), 1);
        gl::uniform1i(gl::getUniformLocation(meshProg_, "uReplacePaint"), 0);
        gl::uniform3f(gl::getUniformLocation(meshProg_, "uTintColor"), 1.0f, 1.0f, 1.0f);
        bool hazardBlink = (hazardTimer_ > 0.0f) && (std::fmod(tel.elapsedSec, 0.55f) < 0.28f);
        float brakeLamp = (tel.brakeHeld || tel.driftHeld || hazardBlink) ? 1.0f : 0.0f;
        gl::uniform1f(gl::getUniformLocation(meshProg_, "uBrakeLight"), brakeLamp);
        gl::uniform1f(gl::getUniformLocation(meshProg_, "uHazardBlink"), hazardBlink ? 1.0f : 0.0f);
        gl::uniform1f(gl::getUniformLocation(meshProg_, "uHeadlightDim"), 1.0f);
        gl::uniform1i(gl::getUniformLocation(meshProg_, "uBlinkerDir"), 0);

        Mat4 carBase = Mat4::translate(origin_.toLocal(car.pos));
        carBase = Mat4::multiply(carBase, Mat4::rotateY(car.yaw));
        Mat4 bodyMat = Mat4::multiply(carBase, Mat4::rotateX(car.pitchTilt));
        bodyMat = Mat4::multiply(bodyMat, Mat4::rotateZ(car.rollTilt));
        bodyMat = Mat4::multiply(bodyMat, Mat4::translate({0.0f, -0.42f, 0.0f}));

        // Main lofted tub/greenhouse
        gl::uniformMatrix4fv(gl::getUniformLocation(meshProg_, "uModel"), 1, GL_FALSE_V, bodyMat.m);
        gl::bindVertexArray(carMesh_.vao);
        gl::drawElements(GL_TRIANGLES_V, carMesh_.indexCount, GL_UNSIGNED_INT_V, nullptr);

        // Hinged hood & wrap-around bumpers (hidden once detached into free tumbling rigid bodies!)
        gl::uniform1i(gl::getUniformLocation(meshProg_, "uDetailMode"), 3);
        if (!hoodLost_) {
            Mat4 hm = Mat4::multiply(bodyMat, Mat4::translate(meshgen::kHeroHoodPivot));
            hm = Mat4::multiply(hm, Mat4::rotateX(-hoodPopAngle_));
            gl::uniformMatrix4fv(gl::getUniformLocation(meshProg_, "uModel"), 1, GL_FALSE_V, hm.m);
            gl::bindVertexArray(heroHoodMesh_.vao);
            gl::drawElements(GL_TRIANGLES_V, heroHoodMesh_.indexCount, GL_UNSIGNED_INT_V, nullptr);
        }
        if (!frontBumperLost_) {
            Mat4 fbm = Mat4::multiply(bodyMat, Mat4::translate(meshgen::kHeroFrontBumperPos));
            gl::uniformMatrix4fv(gl::getUniformLocation(meshProg_, "uModel"), 1, GL_FALSE_V, fbm.m);
            gl::bindVertexArray(heroFrontBumperMesh_.vao);
            gl::drawElements(GL_TRIANGLES_V, heroFrontBumperMesh_.indexCount, GL_UNSIGNED_INT_V, nullptr);
        }
        if (!rearBumperLost_) {
            Mat4 rbm = Mat4::multiply(bodyMat, Mat4::translate(meshgen::kHeroRearBumperPos));
            gl::uniformMatrix4fv(gl::getUniformLocation(meshProg_, "uModel"), 1, GL_FALSE_V, rbm.m);
            gl::bindVertexArray(heroRearBumperMesh_.vao);
            gl::drawElements(GL_TRIANGLES_V, heroRearBumperMesh_.indexCount, GL_UNSIGNED_INT_V, nullptr);
        }

        // 4 beveled 5-spoke metallic wheels
        gl::uniform1i(gl::getUniformLocation(meshProg_, "uDetailMode"), 0);
        gl::uniform1f(gl::getUniformLocation(meshProg_, "uBrakeLight"), 0.0f);
        gl::bindVertexArray(wheelMesh_.vao);
        for (int i = 0; i < 4; ++i) {
            Mat4 wm = Mat4::multiply(carBase, Mat4::translate({wx[i], car.wheelOffsetY[i], wz[i]}));
            if (i < 2) wm = Mat4::multiply(wm, Mat4::rotateY(car.steerAngle));
            wm = Mat4::multiply(wm, Mat4::rotateX(car.wheelSpin));
            gl::uniformMatrix4fv(gl::getUniformLocation(meshProg_, "uModel"), 1, GL_FALSE_V, wm.m);
            gl::drawElements(GL_TRIANGLES_V, wheelMesh_.indexCount, GL_UNSIGNED_INT_V, nullptr);
        }
    }

    // 8b. Draw tumbling detached rigid-body parts (hero hood, front/rear bumpers, traffic bumpers)
    gl::uniform1i(gl::getUniformLocation(meshProg_, "uDetailMode"), 3);
    gl::uniform1i(gl::getUniformLocation(meshProg_, "uReplacePaint"), 0);
    gl::uniform1f(gl::getUniformLocation(meshProg_, "uBrakeLight"), 0.0f);
    gl::uniform1f(gl::getUniformLocation(meshProg_, "uHazardBlink"), 0.0f);
    gl::uniform1f(gl::getUniformLocation(meshProg_, "uHeadlightDim"), 1.0f);
    gl::uniform1i(gl::getUniformLocation(meshProg_, "uBlinkerDir"), 0);
    for (const auto& dp : detached_) {
        if (!dp.alive) continue;
        const GpuMesh* mesh = &heroFrontBumperMesh_;
        if (dp.kind == DetachedPartKind::HeroHood) mesh = &heroHoodMesh_;
        else if (dp.kind == DetachedPartKind::HeroRearBumper) mesh = &heroRearBumperMesh_;
        else if (dp.kind == DetachedPartKind::TrafficBumper) mesh = &trafficBumperMesh_;

        gl::uniform3f(gl::getUniformLocation(meshProg_, "uTintColor"), dp.tint.x, dp.tint.y, dp.tint.z);
        Mat4 dm = Mat4::translate(origin_.toLocal(dp.pos));
        dm = Mat4::multiply(dm, Mat4::rotateY(dp.rot.y));
        dm = Mat4::multiply(dm, Mat4::rotateX(dp.rot.x));
        dm = Mat4::multiply(dm, Mat4::rotateZ(dp.rot.z));
        gl::uniformMatrix4fv(gl::getUniformLocation(meshProg_, "uModel"), 1, GL_FALSE_V, dm.m);
        gl::bindVertexArray(mesh->vao);
        gl::drawElements(GL_TRIANGLES_V, mesh->indexCount, GL_UNSIGNED_INT_V, nullptr);
    }
    gl::uniform1i(gl::getUniformLocation(meshProg_, "uDetailMode"), 0);

    // 9. Draw skidmarks, smoke/dust, additive sparks, spinning debris & velocity-stretched rain/snow
    drawFx(viewProj, camRight, camUp);
    drawWeather(viewProj, localCamPos, camRight, camUp, car.vel, tel);

    // 9a. Single-pass NFSMW (2005) / GTA:SA radial zoom-blur resolve (toggleable, HUD stays razor-sharp!)
    if (usePostFbo) {
        drawRadialBlur(radialBlurStrength_, boostAmt, aspect, tunnelExposure_, tel.lightningFlash);
    }

    // 9b. Zero-VBO radial corner speed-lines (>62% max speed) + Impact Time crash vignette/flash
    float speedLineAmt = (!inCrash && postProcess_.speedLines) ? smoothstep(0.62f, 1.0f, speedNorm) : 0.0f;
    float crashVig = inCrash ? clampf(crashTimer_ / 0.8f, 0.0f, 1.0f) * crashStrength_ : 0.0f;
    drawSpeedLines(speedLineAmt, crashFlash_, crashVig, tel.elapsedSec, aspect);

    // 10. Draw crisp procedural HUD with storage/memory telemetry, mini-radar & gameplay popups
    if (tel.showHud) {
        drawHud(world, car, traffic, tel, width, height);
    }
}

void Renderer::pushRect(float x, float y, float w, float h, float r, float g, float b, float a) {
    hudVerts_.push_back({x,     y,     r, g, b, a});
    hudVerts_.push_back({x + w, y,     r, g, b, a});
    hudVerts_.push_back({x + w, y + h, r, g, b, a});
    hudVerts_.push_back({x,     y,     r, g, b, a});
    hudVerts_.push_back({x + w, y + h, r, g, b, a});
    hudVerts_.push_back({x,     y + h, r, g, b, a});
}

void Renderer::pushLine(float x0, float y0, float x1, float y1, float thick, float r, float g, float b, float a) {
    float dx = x1 - x0;
    float dy = y1 - y0;
    float len = std::sqrt(dx * dx + dy * dy);
    if (len < 0.25f) return;
    float nx = -dy * (thick * 0.5f / len);
    float ny =  dx * (thick * 0.5f / len);
    hudVerts_.push_back({x0 + nx, y0 + ny, r, g, b, a});
    hudVerts_.push_back({x1 + nx, y1 + ny, r, g, b, a});
    hudVerts_.push_back({x1 - nx, y1 - ny, r, g, b, a});
    hudVerts_.push_back({x0 + nx, y0 + ny, r, g, b, a});
    hudVerts_.push_back({x1 - nx, y1 - ny, r, g, b, a});
    hudVerts_.push_back({x0 - nx, y0 - ny, r, g, b, a});
}

void Renderer::pushText(float x, float y, float scale, const char* text,
                        float r, float g, float b, float a) {
    if (!text) return;
    float cx = x;
    for (const char* p = text; *p; ++p) {
        const Glyph& gl = findGlyph(*p);
        for (int col = 0; col < 5; ++col) {
            uint8_t bits = gl.cols[col];
            for (int row = 0; row < 7; ++row) {
                if (bits & (1u << row)) {
                    pushRect(cx + col * scale, y + row * scale, scale, scale, r, g, b, a);
                }
            }
        }
        cx += 6.0f * scale;
    }
}

void Renderer::drawTouchControls(const Telemetry& tel, int width, int height) {
    TouchLayout tl = computeTouchLayout(width, height);
    float s = tl.scale;

    auto drawBtn = [&](const TouchRect& r, const char* label, bool pressed,
                       float ar, float ag, float ab) {
        float bgA = pressed ? 0.56f : 0.28f;
        float bgR = pressed ? ar * 0.55f : 0.05f;
        float bgG = pressed ? ag * 0.55f : 0.08f;
        float bgB = pressed ? ab * 0.55f : 0.13f;
        pushRect(r.x, r.y, r.w, r.h, bgR, bgG, bgB, bgA);
        // Crisp border outline
        float b = std::max(2.0f, 3.0f * s);
        float ba = pressed ? 0.98f : 0.65f;
        pushRect(r.x, r.y, r.w, b, ar, ag, ab, ba);
        pushRect(r.x, r.y + r.h - b, r.w, b, ar, ag, ab, ba);
        pushRect(r.x, r.y, b, r.h, ar, ag, ab, ba);
        pushRect(r.x + r.w - b, r.y, b, r.h, ar, ag, ab, ba);

        float textScale = 1.9f * s;
        float len = static_cast<float>(std::strlen(label));
        if (len > 4.5f) textScale = 1.55f * s;
        float tw = len * 6.0f * textScale - textScale;
        float th = 7.0f * textScale;
        pushText(r.x + (r.w - tw) * 0.5f, r.y + (r.h - th) * 0.5f, textScale,
                 label, 0.98f, 0.99f, 1.0f, pressed ? 1.0f : 0.90f);
    };

    // Steering buttons (dim gracefully when gyro steering is active, still usable for override!)
    float dim = tel.gyroEnabled ? 0.50f : 1.0f;
    drawBtn(tl.steerLeft,  "LEFT",  tel.touch.left,  0.72f * dim, 0.86f * dim, 1.0f * dim);
    drawBtn(tl.steerRight, "RIGHT", tel.touch.right, 0.72f * dim, 0.86f * dim, 1.0f * dim);

    // Pedals & action buttons
    drawBtn(tl.gas,   "GAS",   tel.touch.gas,   0.35f, 0.95f, 0.55f);
    drawBtn(tl.brake, "BRK",   tel.touch.brake, 1.0f,  0.32f, 0.26f);
    drawBtn(tl.boost, "BOOST", tel.touch.boost, 0.25f, 0.80f, 1.0f);
    drawBtn(tl.drift, "DRIFT", tel.touch.drift, 1.0f,  0.76f, 0.24f);

    // Compact top-center utility pills
    drawBtn(tl.btnTime,    "TIME",  false, tel.weather != Weather::Clear ? 0.96f : 0.96f, 0.84f, 0.45f);
    drawBtn(tl.btnCam,     "CAM",   false, 0.78f, 0.88f, 1.0f);
    drawBtn(tl.btnWeather, "WX",    tel.weather != Weather::Clear, 0.42f, 0.85f, 1.0f);
    drawBtn(tl.btnGyro,    "GYRO",  tel.gyroEnabled, 0.42f, 0.96f, 0.68f);
    drawBtn(tl.btnReset,   "RESET", false, 0.98f, 0.52f, 0.36f);

    // Live precision gyro steering gauge right beneath top pills when enabled
    if (tel.gyroEnabled) {
        float gw = 220.0f * s;
        float gh = 10.0f * s;
        float gx = (static_cast<float>(width) - gw) * 0.5f;
        float gy = tl.btnGyro.y + tl.btnGyro.h + 10.0f * s;
        pushRect(gx, gy, gw, gh, 0.04f, 0.07f, 0.11f, 0.72f);
        float mid = gx + gw * 0.5f;
        pushRect(mid - 1.0f * s, gy - 2.0f * s, 2.0f * s, gh + 4.0f * s, 0.95f, 0.98f, 1.0f, 0.85f);
        float bar = clampf(tel.gyroSteer, -1.0f, 1.0f) * (gw * 0.48f);
        if (bar >= 0.0f) pushRect(mid - bar, gy + 1.0f * s, bar, gh - 2.0f * s, 0.38f, 0.96f, 0.66f, 0.95f);
        else             pushRect(mid,       gy + 1.0f * s, -bar, gh - 2.0f * s, 0.38f, 0.96f, 0.66f, 0.95f);
    }
}

void Renderer::drawMiniRadar(const World& world, const CarState& car, const TrafficSystem* traffic,
                             const Telemetry& tel, float rx, float ry, float size) {
    // Crisp top-down player-up procedural vector radar (zero textures, zero heap alloc!)
    const float cx = rx + size * 0.5f;
    const float cy = ry + size * 0.62f; // look further ahead than behind
    const float half = size * 0.46f;
    const float worldRange = 220.0f;    // meters radius shown
    const float pxPerM = half / worldRange;

    // Dark translucent frame + crisp cyan/slate border
    pushRect(rx, ry, size, size, 0.03f, 0.06f, 0.11f, 0.78f);
    pushRect(rx, ry, size, 2.0f, 0.34f, 0.78f, 0.96f, 0.85f);
    pushRect(rx, ry + size - 2.0f, size, 2.0f, 0.34f, 0.78f, 0.96f, 0.85f);
    pushRect(rx, ry, 2.0f, size, 0.34f, 0.78f, 0.96f, 0.85f);
    pushRect(rx + size - 2.0f, ry, 2.0f, size, 0.34f, 0.78f, 0.96f, 0.85f);
    pushText(rx + 6.0f, ry + 5.0f, 1.15f, "RADAR", 0.52f, 0.86f, 1.0f, 0.90f);

    // Player-up rotation basis
    const float sy = std::sin(car.yaw);
    const float cyaw = std::cos(car.yaw);
    auto toRadar = [&](const Vec3& wp, float& ox, float& oy) -> bool {
        float dx = wp.x - car.pos.x;
        float dz = wp.z - car.pos.z;
        float fwdD = dx * sy + dz * cyaw;       // +up on radar
        float rightD = -dx * cyaw + dz * sy;    // +right on radar
        ox = cx + rightD * pxPerM;
        oy = cy - fwdD * pxPerM;
        return ox >= rx + 3.0f && ox <= rx + size - 3.0f &&
               oy >= ry + 16.0f && oy <= ry + size - 3.0f;
    };

    // 1. Main highway ribbon ahead & behind
    float s0 = car.roadDistance - 80.0f;
    float pxPrev = 0.0f, pyPrev = 0.0f;
    bool prevOk = false;
    for (int i = 0; i <= 26; ++i) {
        RoadSample rs = world.sampleAtDistance(s0 + static_cast<float>(i) * 16.0f);
        float mx = 0.0f, my = 0.0f;
        bool ok = toRadar(rs.pos, mx, my);
        if (ok && prevOk) {
            pushLine(pxPrev, pyPrev, mx, my, 4.5f, 0.62f, 0.68f, 0.78f, 0.78f);
        }
        pxPrev = mx; pyPrev = my; prevOk = ok;
    }

    // 2. Upcoming Y-fork exit spurs highlighted in bright gold/teal!
    for (const auto& br : world.branches()) {
        if (br.samples.size() < 2) continue;
        float bxPrev = 0.0f, byPrev = 0.0f;
        bool bPrevOk = false;
        for (size_t i = 0; i < br.samples.size(); i += 2) {
            float mx = 0.0f, my = 0.0f;
            bool ok = toRadar(br.samples[i].pos, mx, my);
            if (ok && bPrevOk) {
                pushLine(bxPrev, byPrev, mx, my, 3.4f, 0.98f, 0.76f, 0.24f, 0.92f);
            }
            bxPrev = mx; byPrev = my; bPrevOk = ok;
        }
    }

    // 3. Speed-trap radar gate markers (glowing cyan bars across road!)
    for (const auto& trap : world.speedTraps()) {
        float tx = 0.0f, ty = 0.0f;
        if (toRadar(trap.pos, tx, ty)) {
            pushRect(tx - 4.0f, ty - 2.0f, 8.0f, 4.0f, 0.14f, 0.96f, 1.0f, 0.95f);
        }
    }

    // 4. Nearby AI traffic blips (white=normal, amber=wrecked, flashing red/blue=pursuit!)
    if (traffic) {
        bool strobeRed = (std::fmod(tel.elapsedSec * 7.5f, 1.0f) < 0.5f);
        for (const auto& ai : traffic->cars()) {
            if (ai.isPursuit && !ai.activePursuit) continue;
            float ax = 0.0f, ay = 0.0f;
            if (!toRadar(ai.pos, ax, ay)) continue;
            if (ai.isPursuit && ai.activePursuit) {
                if (strobeRed) pushRect(ax - 3.5f, ay - 3.5f, 7.0f, 7.0f, 1.0f, 0.16f, 0.18f, 1.0f);
                else           pushRect(ax - 3.5f, ay - 3.5f, 7.0f, 7.0f, 0.16f, 0.58f, 1.0f, 1.0f);
            } else if (ai.state == AiState::Wrecked) {
                pushRect(ax - 2.8f, ay - 2.8f, 5.6f, 5.6f, 1.0f, 0.62f, 0.08f, 0.98f);
            } else {
                pushRect(ax - 2.0f, ay - 2.0f, 4.0f, 4.0f, 0.90f, 0.94f, 0.98f, 0.85f);
            }
        }
    }

    // 5. Player triangle arrow at center
    pushLine(cx, cy - 5.0f, cx - 3.8f, cy + 4.0f, 2.0f, 0.25f, 1.0f, 0.55f, 1.0f);
    pushLine(cx, cy - 5.0f, cx + 3.8f, cy + 4.0f, 2.0f, 0.25f, 1.0f, 0.55f, 1.0f);
    pushRect(cx - 2.0f, cy - 2.0f, 4.0f, 4.0f, 0.95f, 1.0f, 0.95f, 1.0f);
}

void Renderer::drawHud(const World& world, const CarState& car, const TrafficSystem* traffic,
                       const Telemetry& tel, int width, int height) {
    hudVerts_.clear();
    char buf[96];

    float s = tel.touchUi ? clampf(static_cast<float>(height) / 720.0f, 0.70f, 2.2f) : 1.0f;

    TimeLighting tl = evalTimeLighting(tel.timeOfDayHours);
    int hh = static_cast<int>(std::fmod(tel.timeOfDayHours, 24.0f));
    if (hh < 0) hh += 24;
    int mm = static_cast<int>((std::fmod(tel.timeOfDayHours, 1.0f)) * 60.0f);

    // Top-left: Storage & Memory Telemetry Panel (zero heap allocations via stack snprintf!)
    pushRect(16*s, 16*s, 372*s, 148*s, 0.04f, 0.06f, 0.10f, 0.72f);
    pushRect(16*s, 16*s, 4*s,   148*s, 0.96f, 0.28f, 0.18f, 0.95f);
    pushText(30*s, 26*s, 2.0f*s, "OPENROAD 3D  1073 KM2 WORLD", 0.98f, 0.98f, 1.0f);

    double exeKb = static_cast<double>(tel.exeBytes) / 1024.0;
    double ramMb = static_cast<double>(chunkPoolRamBytes() + fxPoolRamBytes() + gpuTerrainBytes_ + gpuPropBytes_ + world.memoryBytes()) / (1024.0 * 1024.0);
    int totalProps = treeCount_ + rockCount_ + lampCount_;

    std::snprintf(buf, sizeof(buf), "BIN: %.0f KB   ORR: %zu B", exeKb, tel.packStats.binaryBytes);
    pushText(30*s, 52*s,  1.6f*s, buf, 0.56f, 0.92f, 0.72f);
    std::snprintf(buf, sizeof(buf), "CHUNKS: %d/%d  AI: %d", loadedChunks(), kTotalWorldChunks, TrafficSystem::kNumCars);
    pushText(30*s, 72*s,  1.6f*s, buf, 0.85f, 0.90f, 0.98f);
    std::snprintf(buf, sizeof(buf), "INST: %d  FX: %d/%d", totalProps, skidCount_, smokeAlive_);
    pushText(30*s, 92*s,  1.6f*s, buf, 0.85f, 0.90f, 0.98f);
    std::snprintf(buf, sizeof(buf), "POOL: %.2f MB  FPS: %.0f", ramMb, tel.fps);
    pushText(30*s, 112*s, 1.6f*s, buf, 0.98f, 0.84f, 0.45f);
    std::snprintf(buf, sizeof(buf), "AUDIO: %s  FX: %.0f KB", tel.audioActive ? "SYNTH ON" : "0B ASSETS", fxPoolRamBytes() / 1024.0);
    pushText(30*s, 134*s, 1.5f*s, buf, 0.65f, 0.82f, 1.0f);

    // Top-right: Time of Day, Weather, Biome, Coordinates + Vector Mini-Radar directly underneath!
    float rx = static_cast<float>(width) - 278.0f * s;
    pushRect(rx, 16*s, 262*s, 96*s, 0.04f, 0.06f, 0.10f, 0.72f);
    std::snprintf(buf, sizeof(buf), "%02d:%02d %s %s%s", hh, mm, tl.label, weatherName(tel.weather),
                  tel.autoWeather ? "*" : "");
    pushText(rx + 14*s, 28*s, 1.80f*s, buf, 1.0f, 0.88f, 0.58f);
    pushText(rx + 14*s, 54*s, 1.6f*s, biomeName(world.biomeAt(car.pos.x, car.pos.z)), 0.75f, 0.95f, 0.82f);
    std::snprintf(buf, sizeof(buf), "X:%.2f Z:%.2f KM", car.pos.x / 1000.0f, car.pos.z / 1000.0f);
    pushText(rx + 14*s, 74*s, 1.5f*s, buf, 0.82f, 0.86f, 0.94f);
    std::snprintf(buf, sizeof(buf), "DIST: %.2f KM", car.distanceDriven / 1000.0f);
    pushText(rx + 14*s, 92*s, 1.5f*s, buf, 0.82f, 0.86f, 0.94f);

    // Compact top-down procedural vector mini-radar (road ahead, Y-forks, AI, wrecks, traps, pursuit!)
    float radarSz = 128.0f * s;
    float radarX = static_cast<float>(width) - radarSz - 16.0f * s;
    float radarY = 120.0f * s;
    drawMiniRadar(world, car, traffic, tel, radarX, radarY, radarSz);

    // Live gameplay loop overlays: Heat bar / Pursuit alert, Near-Miss Combo & Speed-Trap popup!
    if (traffic) {
        float hLvl = traffic->heat();
        if (hLvl > 0.05f || traffic->pursuitEngaged()) {
            bool redPhase = (std::fmod(tel.elapsedSec * 7.5f, 1.0f) < 0.5f);
            float hx = radarX - 122.0f * s;
            float hy = radarY;
            pushRect(hx, hy, 114*s, 36*s, 0.05f, 0.06f, 0.11f, 0.80f);
            if (traffic->pursuitEngaged()) {
                std::snprintf(buf, sizeof(buf), "PURSUIT H%d", std::max(1, traffic->heatLevel()));
                pushText(hx + 6*s, hy + 6*s, 1.25f*s, buf,
                         redPhase ? 1.0f : 0.22f, redPhase ? 0.22f : 0.62f, redPhase ? 0.24f : 1.0f);
            } else {
                std::snprintf(buf, sizeof(buf), "HEAT %d", std::max(1, traffic->heatLevel()));
                pushText(hx + 8*s, hy + 6*s, 1.32f*s, buf, 1.0f, 0.72f, 0.22f);
            }
            pushRect(hx + 8*s, hy + 23*s, 98*s, 7*s, 0.18f, 0.20f, 0.26f, 0.92f);
            pushRect(hx + 8*s, hy + 23*s, 98*s * clampf(hLvl / 3.0f, 0.0f, 1.0f), 7*s,
                     traffic->pursuitEngaged() ? (redPhase ? 1.0f : 0.20f) : 1.0f,
                     traffic->pursuitEngaged() ? 0.24f : 0.54f,
                     traffic->pursuitEngaged() ? (redPhase ? 0.24f : 1.0f) : 0.16f, 0.98f);

            // BUSTED gauge directly under heat box when pinned slow (<25 km/h) with cruiser nearby
            if (traffic->bustedGauge() > 0.02f) {
                float by = hy + 42.0f * s;
                pushRect(hx, by, 114*s, 30*s, 0.18f, 0.04f, 0.04f, 0.86f);
                pushText(hx + 8*s, by + 4*s, 1.25f*s, "BUSTED!", 1.0f, redPhase ? 0.22f : 0.72f, 0.22f);
                pushRect(hx + 8*s, by + 19*s, 98*s, 6*s, 0.20f, 0.14f, 0.14f, 0.92f);
                pushRect(hx + 8*s, by + 19*s, 98*s * traffic->bustedGauge(), 6*s, 1.0f, 0.16f, 0.18f, 0.98f);
            } else if (traffic->evading()) {
                // COOLDOWN / EVADE cyan bar when beyond 180m from interceptors
                float ey = hy + 42.0f * s;
                pushRect(hx, ey, 114*s, 30*s, 0.04f, 0.11f, 0.16f, 0.86f);
                pushText(hx + 8*s, ey + 4*s, 1.25f*s, "EVADING", 0.28f, 0.94f, 1.0f);
                pushRect(hx + 8*s, ey + 19*s, 98*s, 6*s, 0.12f, 0.18f, 0.24f, 0.92f);
                pushRect(hx + 8*s, ey + 19*s, 98*s * traffic->evadeProgress(), 6*s, 0.22f, 0.92f, 1.0f, 0.98f);
            }
        }

        if (traffic->evadeFlash() > 0.0f) {
            float evX = static_cast<float>(width) * 0.5f - 122.0f * s;
            float evY = (tel.touchUi ? 156.0f : 82.0f) * s;
            pushRect(evX, evY, 244*s, 38*s, 0.04f, 0.16f, 0.14f, 0.84f);
            std::snprintf(buf, sizeof(buf), "EVADED! +$%d", traffic->lastEvadeBonus());
            pushText(evX + 14*s, evY + 11*s, 1.75f*s, buf, 0.28f, 1.0f, 0.72f);
        } else if (traffic->bustedFlash() > 0.0f) {
            float buX = static_cast<float>(width) * 0.5f - 96.0f * s;
            float buY = (tel.touchUi ? 156.0f : 82.0f) * s;
            pushRect(buX, buY, 192*s, 38*s, 0.24f, 0.04f, 0.04f, 0.88f);
            pushText(buX + 26*s, buY + 10*s, 1.95f*s, "BUSTED!", 1.0f, 0.26f, 0.22f);
        }

        if (traffic->comboCount() > 0) {
            float flash = traffic->comboFlash();
            float cmScale = (2.1f + flash * 0.45f) * s;
            float cmX = static_cast<float>(width) * 0.5f - 102.0f * s;
            float cmY = (tel.touchUi ? 112.0f : 32.0f) * s;
            pushRect(cmX, cmY, 204*s, 44*s, 0.06f, 0.08f, 0.14f, 0.78f);
            pushRect(cmX, cmY + 39*s, 204*s * clampf(traffic->comboTimer() / 4.5f, 0.0f, 1.0f), 5*s,
                     0.26f, 0.96f, 0.72f, 0.95f);
            std::snprintf(buf, sizeof(buf), "NEAR MISS x%d", traffic->comboCount());
            pushText(cmX + 12*s, cmY + 12*s, cmScale * 0.85f, buf,
                     lerpf(0.98f, 0.35f, flash * 0.3f), 0.94f, lerpf(0.32f, 1.0f, flash));
        }

        if (traffic->trapFlashTimer() > 0.0f) {
            float tpX = static_cast<float>(width) * 0.5f - 118.0f * s;
            float tpY = (tel.touchUi ? 164.0f : 86.0f) * s;
            pushRect(tpX, tpY, 236*s, 36*s, 0.03f, 0.12f, 0.18f, 0.86f);
            pushRect(tpX, tpY, 4*s, 36*s, 0.16f, 0.94f, 1.0f, 0.98f);
            std::snprintf(buf, sizeof(buf), "TRAP: %d KM/H", traffic->lastTrapKmh());
            pushText(tpX + 16*s, tpY + 10*s, 1.85f*s, buf, 0.32f, 0.98f, 1.0f);
        }
    }

    // Speedometer & Gear (centered near bottom on mobile so touch buttons stay clear)
    float bx = tel.touchUi ? (static_cast<float>(width) - 224.0f * s) * 0.5f : (static_cast<float>(width) - 240.0f * s);
    float by = static_cast<float>(height) - (tel.touchUi ? 136.0f : 132.0f) * s;
    pushRect(bx, by, 224*s, 118*s, 0.04f, 0.06f, 0.10f, 0.76f);
    int spd = static_cast<int>(std::round(car.speedKmh()));
    std::snprintf(buf, sizeof(buf), "%d", spd);
    pushText(bx + 18*s, by + 14*s, 4.0f*s, buf, 1.0f, 1.0f, 1.0f);
    pushText(bx + 142*s, by + 30*s, 1.7f*s, "KM/H", 0.72f, 0.78f, 0.88f);
    if (car.gear < 0)      std::snprintf(buf, sizeof(buf), "GEAR R");
    else if (car.gear == 0) std::snprintf(buf, sizeof(buf), "GEAR N");
    else                   std::snprintf(buf, sizeof(buf), "GEAR %d", car.gear);
    pushText(bx + 18*s, by + 58*s, 1.7f*s, buf, 0.98f, 0.78f, 0.32f);
    const char* surfLbl = car.airborne ? "AIR" : (car.onRoad ? "ROAD" : "OFFROAD");
    pushText(bx + 114*s, by + 58*s, 1.6f*s, surfLbl,
             car.airborne ? 0.35f : (car.onRoad ? 0.55f : 0.98f),
             car.airborne ? 0.88f : (car.onRoad ? 0.95f : 0.55f),
             car.airborne ? 1.0f  : (car.onRoad ? 0.68f : 0.35f));

    // Live GTA IV weight-transfer readout (front axle % + lateral G bar!)
    int wtF = static_cast<int>(std::round(car.weightFrontPct));
    std::snprintf(buf, sizeof(buf), "WT F:%d%%", wtF);
    pushText(bx + 18*s, by + 80*s, 1.4f*s, buf, 0.76f, 0.88f, 1.0f);
    float latBar = clampf(car.lateralG / 1.4f, -1.0f, 1.0f);
    float gMidX = bx + 158*s;
    pushRect(bx + 116*s, by + 82*s, 86*s, 8*s, 0.16f, 0.20f, 0.26f, 0.9f);
    pushRect(gMidX - 1*s, by + 80*s, 2*s, 12*s, 0.9f, 0.9f, 0.9f, 0.7f);
    if (latBar >= 0.0f) {
        pushRect(gMidX - latBar * 42*s, by + 82*s, latBar * 42*s, 8*s, 1.0f, 0.62f, 0.22f, 0.95f);
    } else {
        pushRect(gMidX, by + 82*s, -latBar * 42*s, 8*s, 1.0f, 0.62f, 0.22f, 0.95f);
    }

    // Boost bar
    pushRect(bx + 18*s, by + 98*s, 186*s, 8*s, 0.18f, 0.22f, 0.28f, 0.9f);
    pushRect(bx + 18*s, by + 98*s, 186*s * car.boostFuel, 8*s, 0.22f, 0.76f, 1.0f, 0.95f);

    if (tel.touchUi) {
        drawTouchControls(tel, width, height);
    } else {
        // Bottom-left: Compact keyboard controls
        float cy = static_cast<float>(height) - 42.0f;
        pushRect(16, cy, 622, 26, 0.04f, 0.06f, 0.10f, 0.68f);
        pushText(26, cy + 8, 1.4f, "WASD DRIVE  SPACE DRIFT  SHIFT BOOST  V WX  T TIME  C CAM  R RESET", 0.84f, 0.90f, 0.98f);
    }

    // Upload strictly via in-place glBufferSubData into pre-allocated HUD VBO!
    gl::disable(GL_DEPTH_TEST_V);
    gl::enable(GL_BLEND_V);
    gl::blendFunc(GL_SRC_ALPHA_V, GL_ONE_MINUS_SRC_ALPHA_V);

    gl::useProgram(hudProg_);
    gl::uniform2f(gl::getUniformLocation(hudProg_, "uScreenSize"),
                  static_cast<float>(width), static_cast<float>(height));
    size_t n = std::min(hudVerts_.size(), kMaxHudVerts);
    gl::bindVertexArray(hudVao_);
    gl::bindBuffer(GL_ARRAY_BUFFER_V, hudVbo_);
    gl::bufferSubData(GL_ARRAY_BUFFER_V, 0,
                      static_cast<GLsizeiptr>(n * sizeof(HudVertex)),
                      hudVerts_.data());
    gl::drawArrays(GL_TRIANGLES_V, 0, static_cast<GLsizei>(n));

    gl::disable(GL_BLEND_V);
    gl::enable(GL_DEPTH_TEST_V);
}

size_t Renderer::chunkPoolRamBytes() const {
    size_t bytes = sizeof(chunks_);
    for (int i = 0; i < chunks_.kCapacity; ++i) {
        const auto& d = chunks_.at(i).data;
        bytes += (d.trees.capacity() + d.rocks.capacity() + d.lamps.capacity() +
                  d.buildings.capacity() + d.gantries.capacity() + d.bollards.capacity() +
                  d.bridges.capacity() + d.tunnels.capacity() + d.skylines.capacity()) * sizeof(PropGpuInstance);
    }
    return bytes;
}

size_t Renderer::fxPoolRamBytes() const {
    return sizeof(skids_) + sizeof(smoke_) + sizeof(sparks_) + sizeof(debris_) +
           sizeof(detached_) + fxVerts_.capacity() * sizeof(FxVertex);
}

bool Renderer::saveScreenshotPPM(const std::string& path, int width, int height) {
    std::vector<uint8_t> pixels(static_cast<size_t>(width) * static_cast<size_t>(height) * 3);
    gl::pixelStorei(GL_PACK_ALIGNMENT_V, 1);
    gl::readPixels(0, 0, width, height, GL_RGB_V, GL_UNSIGNED_BYTE_V, pixels.data());

    FILE* fp = std::fopen(path.c_str(), "wb");
    if (!fp) return false;
    std::fprintf(fp, "P6\n%d %d\n255\n", width, height);
    // Flip vertically (OpenGL origin is bottom-left)
    size_t rowBytes = static_cast<size_t>(width) * 3;
    bool ok = true;
    for (int y = height - 1; y >= 0; --y) {
        if (std::fwrite(pixels.data() + static_cast<size_t>(y) * rowBytes, 1, rowBytes, fp) != rowBytes) {
            ok = false;
            break;
        }
    }
    return (std::fclose(fp) == 0) && ok;
}

} // namespace orr
