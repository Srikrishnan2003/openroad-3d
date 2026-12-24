#pragma once

#include "engine/core/math.hpp"

#include <cmath>
#include <cstdint>
#include <vector>

namespace orr::meshgen {

struct MeshVertex {
    float x, y, z;
    float nx, ny, nz;
    float r, g, b;
    float emissive;
    float roughness;
};

struct MeshData {
    std::vector<MeshVertex> verts;
    std::vector<uint32_t> indices;
    size_t triCount() const { return indices.size() / 3; }
};

inline void addTri(MeshData& m, const Vec3& a, const Vec3& b, const Vec3& c,
                   const Vec3& col, float emissive = 0.0f, float roughness = 0.85f) {
    Vec3 n = normalize(cross(b - a, c - a));
    uint32_t base = static_cast<uint32_t>(m.verts.size());
    m.verts.push_back({a.x, a.y, a.z, n.x, n.y, n.z, col.x, col.y, col.z, emissive, roughness});
    m.verts.push_back({b.x, b.y, b.z, n.x, n.y, n.z, col.x, col.y, col.z, emissive, roughness});
    m.verts.push_back({c.x, c.y, c.z, n.x, n.y, n.z, col.x, col.y, col.z, emissive, roughness});
    m.indices.push_back(base + 0);
    m.indices.push_back(base + 1);
    m.indices.push_back(base + 2);
}

inline void addQuad(MeshData& m, const Vec3& a, const Vec3& b, const Vec3& c, const Vec3& d,
                    const Vec3& col, float emissive = 0.0f, float roughness = 0.85f) {
    addTri(m, a, b, c, col, emissive, roughness);
    addTri(m, a, c, d, col, emissive, roughness);
}

// Ensures flat cross-product normal faces the intended outward direction
inline void addQuadOut(MeshData& m, const Vec3& a, const Vec3& b, const Vec3& c, const Vec3& d,
                       const Vec3& outHint, const Vec3& col, float emissive = 0.0f, float roughness = 0.85f) {
    Vec3 n = cross(b - a, c - a);
    if (dot(n, outHint) >= 0.0f) {
        addQuad(m, a, b, c, d, col, emissive, roughness);
    } else {
        addQuad(m, a, d, c, b, col, emissive, roughness);
    }
}

inline void addTriOut(MeshData& m, const Vec3& a, const Vec3& b, const Vec3& c,
                      const Vec3& outHint, const Vec3& col, float emissive = 0.0f, float roughness = 0.85f) {
    Vec3 n = cross(b - a, c - a);
    if (dot(n, outHint) >= 0.0f) {
        addTri(m, a, b, c, col, emissive, roughness);
    } else {
        addTri(m, a, c, b, col, emissive, roughness);
    }
}

// Smooth-normal indexed lofted grid (rows x cols): blends vertex normals across curved
// hood, roof, and fender panels while keeping hard creases separated into flat quads!
inline void addLoftedGridSmooth(MeshData& m, const Vec3* grid, int rows, int cols,
                                const Vec3& outHint, const Vec3& col,
                                float emissive = 0.0f, float roughness = 0.16f) {
    if (rows < 2 || cols < 2) return;
    const int total = rows * cols;
    std::vector<Vec3> acc(static_cast<size_t>(total), {0.0f, 0.0f, 0.0f});

    // Probe winding orientation from center quad
    int mr = (rows - 1) / 2;
    int mc = (cols - 1) / 2;
    Vec3 q00 = grid[mr * cols + mc];
    Vec3 q10 = grid[(mr + 1) * cols + mc];
    Vec3 q01 = grid[mr * cols + (mc + 1)];
    bool flip = (dot(cross(q10 - q00, q01 - q00), outHint) < 0.0f);

    auto emitQuadIdx = [&](int i0, int i1, int i2, int i3) {
        Vec3 n = cross(grid[i1] - grid[i0], grid[i2] - grid[i0]);
        acc[i0] += n; acc[i1] += n; acc[i2] += n; acc[i3] += n;
    };

    uint32_t base = static_cast<uint32_t>(m.verts.size());
    for (int r = 0; r < rows - 1; ++r) {
        for (int c = 0; c < cols - 1; ++c) {
            int i00 = r * cols + c;
            int i10 = (r + 1) * cols + c;
            int i11 = (r + 1) * cols + (c + 1);
            int i01 = r * cols + (c + 1);
            if (!flip) {
                emitQuadIdx(i00, i10, i11, i01);
                m.indices.push_back(base + i00);
                m.indices.push_back(base + i10);
                m.indices.push_back(base + i11);
                m.indices.push_back(base + i00);
                m.indices.push_back(base + i11);
                m.indices.push_back(base + i01);
            } else {
                emitQuadIdx(i00, i01, i11, i10);
                m.indices.push_back(base + i00);
                m.indices.push_back(base + i01);
                m.indices.push_back(base + i11);
                m.indices.push_back(base + i00);
                m.indices.push_back(base + i11);
                m.indices.push_back(base + i10);
            }
        }
    }

    for (int i = 0; i < total; ++i) {
        Vec3 n = acc[i];
        float lenSq = dot(n, n);
        n = (lenSq > 1e-8f) ? (n * (1.0f / std::sqrt(lenSq))) : normalize(outHint);
        const Vec3& p = grid[i];
        m.verts.push_back({p.x, p.y, p.z, n.x, n.y, n.z, col.x, col.y, col.z, emissive, roughness});
    }
}

inline void addBox(MeshData& m, const Vec3& center, const Vec3& half,
                   const Vec3& col, float emissive = 0.0f, float roughness = 0.85f) {
    Vec3 p000{center.x - half.x, center.y - half.y, center.z - half.z};
    Vec3 p100{center.x + half.x, center.y - half.y, center.z - half.z};
    Vec3 p110{center.x + half.x, center.y + half.y, center.z - half.z};
    Vec3 p010{center.x - half.x, center.y + half.y, center.z - half.z};
    Vec3 p001{center.x - half.x, center.y - half.y, center.z + half.z};
    Vec3 p101{center.x + half.x, center.y - half.y, center.z + half.z};
    Vec3 p111{center.x + half.x, center.y + half.y, center.z + half.z};
    Vec3 p011{center.x - half.x, center.y + half.y, center.z + half.z};

    addQuad(m, p001, p101, p111, p011, col, emissive, roughness); // +Z front
    addQuad(m, p100, p000, p010, p110, col, emissive, roughness); // -Z back
    addQuad(m, p101, p100, p110, p111, col, emissive, roughness); // +X right
    addQuad(m, p000, p001, p011, p010, col, emissive, roughness); // -X left
    addQuad(m, p011, p111, p110, p010, col, emissive, roughness); // +Y top
    addQuad(m, p000, p100, p101, p001, col, emissive, roughness); // -Y bottom
}

// Angled beam / truss strut between arbitrary 3D endpoints a -> b with half-thickness r
inline void addStrut(MeshData& m, const Vec3& a, const Vec3& b, float r,
                     const Vec3& col, float emissive = 0.0f, float roughness = 0.36f) {
    Vec3 d = b - a;
    float len = length(d);
    if (len < 1e-4f) return;
    Vec3 fwd = d * (1.0f / len);
    Vec3 ref = (std::abs(fwd.y) < 0.85f) ? Vec3{0.0f, 1.0f, 0.0f} : Vec3{1.0f, 0.0f, 0.0f};
    Vec3 side = normalize(cross(fwd, ref)) * r;
    Vec3 up = normalize(cross(side, fwd)) * r;

    Vec3 a0 = a - side - up, a1 = a + side - up, a2 = a + side + up, a3 = a - side + up;
    Vec3 b0 = b - side - up, b1 = b + side - up, b2 = b + side + up, b3 = b - side + up;
    addQuadOut(m, a0, b0, b1, a1, -up,   col, emissive, roughness);
    addQuadOut(m, a1, b1, b2, a2,  side, col, emissive, roughness);
    addQuadOut(m, a2, b2, b3, a3,  up,   col, emissive, roughness);
    addQuadOut(m, a3, b3, b0, a0, -side, col, emissive, roughness);
    addQuadOut(m, a0, a1, a2, a3, -fwd,  col, emissive, roughness);
    addQuadOut(m, b0, b3, b2, b1,  fwd,  col, emissive, roughness);
}

inline void addConeAt(MeshData& m, const Vec3& baseCenter, const Vec3& tiltOff,
                      float height, float radius, int segs,
                      const Vec3& col, float roughness = 0.92f) {
    Vec3 apex = baseCenter + tiltOff + Vec3{0.0f, height, 0.0f};
    for (int i = 0; i < segs; ++i) {
        float a0 = (static_cast<float>(i) / segs) * kTwoPi;
        float a1 = (static_cast<float>(i + 1) / segs) * kTwoPi;
        float w0 = 0.88f + 0.24f * (0.5f + 0.5f * std::sin(a0 * 3.0f + baseCenter.y));
        float w1 = 0.88f + 0.24f * (0.5f + 0.5f * std::sin(a1 * 3.0f + baseCenter.y));
        Vec3 p0{baseCenter.x + std::cos(a0) * radius * w0, baseCenter.y, baseCenter.z + std::sin(a0) * radius * w0};
        Vec3 p1{baseCenter.x + std::cos(a1) * radius * w1, baseCenter.y, baseCenter.z + std::sin(a1) * radius * w1};
        Vec3 out = normalize(Vec3{std::cos((a0 + a1) * 0.5f), 0.35f, std::sin((a0 + a1) * 0.5f)});
        addTriOut(m, p0, p1, apex, out, col, 0.0f, roughness);
        addTriOut(m, p0, p1, baseCenter, {0.0f, -1.0f, 0.0f}, col * 0.65f, 0.0f, roughness);
    }
}

inline void addCone(MeshData& m, float yBase, float height, float radius, int segs,
                    const Vec3& col, float roughness = 0.92f) {
    addConeAt(m, {0.0f, yBase, 0.0f}, {0.0f, 0.0f, 0.0f}, height, radius, segs, col, roughness);
}

// Tapered cylinder ring from p0 (radius r0) to p1 (radius r1) for curved trunks & lamp arms
inline void addTaperedSeg(MeshData& m, const Vec3& p0, const Vec3& p1, float r0, float r1, int segs,
                          const Vec3& col, float roughness = 0.90f) {
    Vec3 axis = p1 - p0;
    float len = length(axis);
    if (len < 1e-4f) return;
    Vec3 fwd = axis * (1.0f / len);
    Vec3 ref = (std::abs(fwd.y) < 0.85f) ? Vec3{0.0f, 1.0f, 0.0f} : Vec3{1.0f, 0.0f, 0.0f};
    Vec3 u = normalize(cross(fwd, ref));
    Vec3 v = normalize(cross(fwd, u));
    for (int i = 0; i < segs; ++i) {
        float a0 = (static_cast<float>(i) / segs) * kTwoPi;
        float a1 = (static_cast<float>(i + 1) / segs) * kTwoPi;
        Vec3 d0 = u * std::cos(a0) + v * std::sin(a0);
        Vec3 d1 = u * std::cos(a1) + v * std::sin(a1);
        addQuadOut(m, p0 + d0 * r0, p0 + d1 * r0, p1 + d1 * r1, p1 + d0 * r1,
                   d0 + d1, col, 0.0f, roughness);
    }
}

// Vertical tapered cylinder (used for poles, water tanks, pillars)
inline void addTaperedCylY(MeshData& m, float y0, float y1, float r0, float r1, int segs,
                           const Vec3& col, float roughness = 0.90f) {
    addTaperedSeg(m, {0.0f, y0, 0.0f}, {0.0f, y1, 0.0f}, r0, r1, segs, col, roughness);
}

// Detailed beveled tire + recessed 5-spoke metallic alloy rim + brake rotor disc!
// Target ~160-180 tris per wheel so 4 hero wheels stay well within the mobile hero budget.
inline void addBeveledSpokeWheelX(MeshData& m, float radius, float width, int segs,
                                  const Vec3& tireCol, const Vec3& rimCol) {
    const float hx = width * 0.5f;
    const float bX = hx * 0.78f;      // narrower tread crown for rounder tire shoulder
    const float rBevel = radius * 0.89f;
    const float rRim = radius * 0.64f;
    const float rRimLip = rRim * 0.91f;
    const float rHub = radius * 0.20f;
    const float rimRecessX = hx * 0.62f; // deeper metallic rim dish
    constexpr float kTireRough = 0.88f;
    constexpr float kRimRough  = 0.16f;
    constexpr float kDiscRough = 0.30f;
    const Vec3 innerDark{0.035f, 0.038f, 0.044f};
    const Vec3 discCol{0.42f, 0.44f, 0.48f};
    const Vec3 caliperCol{0.62f, 0.11f, 0.09f}; // restrained red performance caliper

    for (int i = 0; i < segs; ++i) {
        float a0 = (static_cast<float>(i) / segs) * kTwoPi;
        float a1 = (static_cast<float>(i + 1) / segs) * kTwoPi;
        float c0 = std::cos(a0), s0 = std::sin(a0);
        float c1 = std::cos(a1), s1 = std::sin(a1);

        // 1. Main tread band (flat radial normal)
        Vec3 tl0{-bX, c0 * radius, s0 * radius}, tl1{-bX, c1 * radius, s1 * radius};
        Vec3 tr0{ bX, c0 * radius, s0 * radius}, tr1{ bX, c1 * radius, s1 * radius};
        addQuadOut(m, tl0, tr0, tr1, tl1, {0.0f, c0 + c1, s0 + s1}, tireCol, 0.0f, kTireRough);

        // 2. Thicker rounded shoulder transition on both sides
        Vec3 bl0{-hx, c0 * rBevel, s0 * rBevel}, bl1{-hx, c1 * rBevel, s1 * rBevel};
        Vec3 br0{ hx, c0 * rBevel, s0 * rBevel}, br1{ hx, c1 * rBevel, s1 * rBevel};
        addQuadOut(m, bl0, tl0, tl1, bl1, {-0.62f, c0 + c1, s0 + s1}, tireCol * 1.12f, 0.0f, kTireRough);
        addQuadOut(m, tr0, br0, br1, tr1, { 0.62f, c0 + c1, s0 + s1}, tireCol * 1.12f, 0.0f, kTireRough);

        // 3. Tire sidewall -> rim lip bevel
        Vec3 rl0{-hx, c0 * rRim, s0 * rRim}, rl1{-hx, c1 * rRim, s1 * rRim};
        Vec3 rr0{ hx, c0 * rRim, s0 * rRim}, rr1{ hx, c1 * rRim, s1 * rRim};
        addQuadOut(m, bl0, bl1, rl1, rl0, {-1.0f, 0.0f, 0.0f}, tireCol * 1.18f, 0.0f, kTireRough);
        addQuadOut(m, br0, rr0, rr1, br1, { 1.0f, 0.0f, 0.0f}, tireCol * 1.18f, 0.0f, kTireRough);

        // 4. Deep recessed metallic rim dish barrel
        Vec3 il0{-rimRecessX, c0 * rRimLip, s0 * rRimLip};
        Vec3 il1{-rimRecessX, c1 * rRimLip, s1 * rRimLip};
        Vec3 ir0{ rimRecessX, c0 * rRimLip, s0 * rRimLip};
        Vec3 ir1{ rimRecessX, c1 * rRimLip, s1 * rRimLip};
        addQuadOut(m, rl0, rl1, il1, il0, {-0.55f, -c0, -s0}, rimCol * 0.88f, 0.0f, kRimRough);
        addQuadOut(m, rr0, ir0, ir1, rr1, { 0.55f, -c0, -s0}, rimCol * 0.88f, 0.0f, kRimRough);

        // 5. Recessed ventilated brake rotor disc & dark inner barrel backplate
        float discX = hx * 0.44f;
        Vec3 cL{-discX, 0.0f, 0.0f}, cR{discX, 0.0f, 0.0f};
        Vec3 rDL0{-discX, c0 * rRim * 0.78f, s0 * rRim * 0.78f};
        Vec3 rDL1{-discX, c1 * rRim * 0.78f, s1 * rRim * 0.78f};
        Vec3 rDR0{ discX, c0 * rRim * 0.78f, s0 * rRim * 0.78f};
        Vec3 rDR1{ discX, c1 * rRim * 0.78f, s1 * rRim * 0.78f};
        Vec3 bkCol = (i % 2 == 0) ? discCol : (discCol * 0.82f);
        addTriOut(m, cL, rDL0, rDL1, {-1.0f, 0.0f, 0.0f}, bkCol, 0.0f, kDiscRough);
        addTriOut(m, cR, rDR1, rDR0, { 1.0f, 0.0f, 0.0f}, bkCol, 0.0f, kDiscRough);

        // Dark ring gap between rotor edge and rim barrel
        Vec3 blB0{-discX * 0.85f, c0 * rRim * 0.88f, s0 * rRim * 0.88f};
        Vec3 blB1{-discX * 0.85f, c1 * rRim * 0.88f, s1 * rRim * 0.88f};
        Vec3 brB0{ discX * 0.85f, c0 * rRim * 0.88f, s0 * rRim * 0.88f};
        Vec3 brB1{ discX * 0.85f, c1 * rRim * 0.88f, s1 * rRim * 0.88f};
        addQuadOut(m, rDL0, rDL1, blB1, blB0, {-1.0f, 0.0f, 0.0f}, innerDark, 0.0f, kTireRough);
        addQuadOut(m, rDR0, brB0, brB1, rDR1, { 1.0f, 0.0f, 0.0f}, innerDark, 0.0f, kTireRough);
    }

    // 6. Painted brake caliper visible cleanly behind the alloy spokes on both faces
    for (int side = -1; side <= 1; side += 2) {
        float cx = static_cast<float>(side) * (hx * 0.56f);
        addBox(m, {cx, radius * 0.22f, radius * 0.34f}, {hx * 0.14f, radius * 0.15f, radius * 0.13f}, caliperCol, 0.0f, 0.36f);
    }

    // 7. Sculpted 5-spoke metallic alloy spokes (dished slightly inward) + dark center hub cap
    constexpr int kSpokes = 5;
    for (int side = -1; side <= 1; side += 2) {
        float sxOuter = static_cast<float>(side) * (hx * 0.84f);
        float sxInner = static_cast<float>(side) * (hx * 0.68f); // concave dish!
        Vec3 hubC{static_cast<float>(side) * (hx * 0.72f), 0.0f, 0.0f};
        for (int s = 0; s < kSpokes; ++s) {
            float a = (static_cast<float>(s) / kSpokes) * kTwoPi;
            float da = 0.20f;
            float daTip = 0.13f;
            Vec3 p0{sxInner, std::cos(a - da) * rHub, std::sin(a - da) * rHub};
            Vec3 p1{sxInner, std::cos(a + da) * rHub, std::sin(a + da) * rHub};
            Vec3 p2{sxOuter, std::cos(a + daTip) * (rRim * 0.94f), std::sin(a + daTip) * (rRim * 0.94f)};
            Vec3 p3{sxOuter, std::cos(a - daTip) * (rRim * 0.94f), std::sin(a - daTip) * (rRim * 0.94f)};
            addQuadOut(m, p0, p1, p2, p3, {static_cast<float>(side), 0.0f, 0.0f}, rimCol * 1.02f, 0.0f, kRimRough);
            float aNext = (static_cast<float>(s + 1) / kSpokes) * kTwoPi;
            Vec3 h0{sxInner * 0.96f, std::cos(a) * rHub * 0.90f, std::sin(a) * rHub * 0.90f};
            Vec3 h1{sxInner * 0.96f, std::cos(aNext) * rHub * 0.90f, std::sin(aNext) * rHub * 0.90f};
            addTriOut(m, hubC, h0, h1, {static_cast<float>(side), 0.0f, 0.0f}, rimCol * 0.42f, 0.0f, kRimRough);
        }
    }
}

// Pivot constants (in hero car body-local coordinates, before body's -0.42 Y offset)
inline constexpr Vec3 kHeroHoodPivot{0.0f, 0.90f, 0.92f};
inline constexpr Vec3 kHeroFrontBumperPos{0.0f, 0.46f, 1.94f};
inline constexpr Vec3 kHeroRearBumperPos{0.0f, 0.49f, -1.94f};

struct CarPartMeshes {
    MeshData chassis;
    MeshData hood;
    MeshData frontBumper;
    MeshData rearBumper;
    MeshData wheel;
    size_t totalHeroTris() const {
        return chassis.triCount() + hood.triCount() + frontBumper.triCount() +
               rearBumper.triCount() + wheel.triCount() * 4;
    }
};

// Detailed multi-section procedural VW Polo Mk6 hatchback (~1,350-1,650 tris total across parts!)
// Smooth vertex normals on curved roof/hood/fenders; crisp flat normals on creases, wells & bumpers!
inline CarPartMeshes buildHeroCarParts() {
    CarPartMeshes parts;
    const Vec3 paint{0.92f, 0.19f, 0.14f};    // Flash Red GT
    const Vec3 trim{0.09f, 0.10f, 0.12f};     // matte black plastic / inner wells / engine bay
    const Vec3 seam{0.05f, 0.05f, 0.06f};     // crisp recessed panel seam backing
    const Vec3 chrome{0.84f, 0.87f, 0.91f};   // emblem / grille strip / exhaust tips
    const Vec3 glass{0.07f, 0.13f, 0.21f};    // dark tinted reflective glass
    const Vec3 interior{0.13f, 0.13f, 0.15f}; // dark dash/seat silhouettes
    const Vec3 plate{0.91f, 0.92f, 0.94f};    // license plate cove
    const Vec3 headL{1.0f, 0.96f, 0.86f};     // warm LED headlights
    const Vec3 tailL{1.0f, 0.11f, 0.09f};     // iconic Polo LED taillights
    const Vec3 tailDark{0.38f, 0.03f, 0.03f}; // smoked inner tail lamp frame

    constexpr float kPaintRough  = 0.15f;
    constexpr float kGlassRough  = 0.04f;
    constexpr float kChromeRough = 0.11f;
    constexpr float kMatteRough  = 0.88f;

    // -------------------------------------------------------------------------
    // 1. MAIN CHASSIS / TUB (7 tapered cross-section stations, recessed window wells & wheel arches)
    // -------------------------------------------------------------------------
    MeshData& m = parts.chassis;
    struct Slice {
        float z;
        float yBot, ySill, yMid, yBelt;
        float wBot, wSill, wMid, wBelt;
    };
    constexpr int kS = 7;
    constexpr Slice kBody[kS] = {
        { 1.90f, 0.28f, 0.42f, 0.62f, 0.77f, 0.78f, 0.84f, 0.86f, 0.80f }, // 0: front fender edge (seam gap before bumper!)
        { 1.42f, 0.26f, 0.46f, 0.66f, 0.85f, 0.86f, 0.92f, 0.93f, 0.86f }, // 1: flared front wheel arch peak
        { 0.92f, 0.25f, 0.44f, 0.65f, 0.90f, 0.84f, 0.89f, 0.90f, 0.84f }, // 2: A-pillar / cowl base
        { 0.05f, 0.25f, 0.44f, 0.66f, 0.92f, 0.83f, 0.88f, 0.89f, 0.83f }, // 3: mid-doors (B-pillar)
        {-0.88f, 0.25f, 0.45f, 0.68f, 0.94f, 0.84f, 0.89f, 0.90f, 0.84f }, // 4: rear door edge
        {-1.38f, 0.26f, 0.48f, 0.69f, 0.95f, 0.86f, 0.92f, 0.93f, 0.86f }, // 5: flared rear wheel arch peak
        {-1.92f, 0.29f, 0.47f, 0.65f, 0.92f, 0.79f, 0.84f, 0.85f, 0.79f }, // 6: rear quarter edge (seam gap before rear bumper!)
    };

    // Smooth-normal curved upper shoulder/fender flanks (left +X and right -X)
    Vec3 flankL[kS * 3], flankR[kS * 3];
    for (int i = 0; i < kS; ++i) {
        const Slice& s = kBody[i];
        flankL[i * 3 + 0] = { s.wSill, s.ySill, s.z };
        flankL[i * 3 + 1] = { s.wMid,  s.yMid,  s.z };
        flankL[i * 3 + 2] = { s.wBelt, s.yBelt, s.z };

        flankR[i * 3 + 0] = {-s.wSill, s.ySill, s.z };
        flankR[i * 3 + 1] = {-s.wMid,  s.yMid,  s.z };
        flankR[i * 3 + 2] = {-s.wBelt, s.yBelt, s.z };
    }
    addLoftedGridSmooth(m, flankL, kS, 3, { 1.0f, 0.25f, 0.0f}, paint, 0.0f, kPaintRough);
    addLoftedGridSmooth(m, flankR, kS, 3, {-1.0f, 0.25f, 0.0f}, paint, 0.0f, kPaintRough);

    // Flat crisp lower skirts, underbody tub & front/rear seam bulkheads
    for (int i = 0; i < kS - 1; ++i) {
        const Slice& a = kBody[i];
        const Slice& b = kBody[i + 1];
        addQuadOut(m, { a.wBot, a.yBot, a.z}, { b.wBot, b.yBot, b.z}, { b.wSill, b.ySill, b.z}, { a.wSill, a.ySill, a.z},
                   { 1.0f, -0.2f, 0.0f}, paint, 0.0f, kPaintRough);
        addQuadOut(m, {-b.wBot, b.yBot, b.z}, {-a.wBot, a.yBot, a.z}, {-a.wSill, a.ySill, a.z}, {-b.wSill, b.ySill, b.z},
                   {-1.0f, -0.2f, 0.0f}, paint, 0.0f, kPaintRough);
        addQuadOut(m, { a.wBot, a.yBot, a.z}, {-a.wBot, a.yBot, a.z}, {-b.wBot, b.yBot, b.z}, { b.wBot, b.yBot, b.z},
                   {0.0f, -1.0f, 0.0f}, trim, 0.0f, kMatteRough);
        // Side beltline deck strips behind cowl (front hood area stays open to dark engine bay!)
        if (i >= 2) {
            addQuadOut(m, {-a.wBelt, a.yBelt, a.z}, { a.wBelt, a.yBelt, a.z},
                       { b.wBelt, b.yBelt, b.z}, {-b.wBelt, b.yBelt, b.z},
                       {0.0f, 1.0f, 0.0f}, paint, 0.0f, kPaintRough);
        } else {
            // Narrow front fender top shoulders framing the detachable hood panel!
            float innerW = 0.65f;
            addQuadOut(m, { innerW, a.yBelt, a.z}, { a.wBelt, a.yBelt, a.z},
                       { b.wBelt, b.yBelt, b.z}, { innerW, b.yBelt, b.z},
                       {0.0f, 1.0f, 0.0f}, paint, 0.0f, kPaintRough);
            addQuadOut(m, {-a.wBelt, a.yBelt, a.z}, {-innerW, a.yBelt, a.z},
                       {-innerW, b.yBelt, b.z}, {-b.wBelt, b.yBelt, b.z},
                       {0.0f, 1.0f, 0.0f}, paint, 0.0f, kPaintRough);
        }
    }

    // Dark recessed engine bay tub & engine block/radiator (revealed when hood pops or rips off!)
    addBox(m, {0.0f, 0.56f, 1.40f}, {0.64f, 0.20f, 0.48f}, trim, 0.0f, kMatteRough);
    addBox(m, {0.0f, 0.72f, 1.36f}, {0.36f, 0.12f, 0.30f}, {0.26f, 0.28f, 0.31f}, 0.0f, 0.55f); // valve cover
    addBox(m, {0.0f, 0.64f, 1.84f}, {0.58f, 0.16f, 0.04f}, {0.32f, 0.34f, 0.38f}, 0.0f, 0.45f); // radiator core
    addBox(m, {0.0f, 0.56f, 1.90f}, {0.79f, 0.24f, 0.03f}, seam, 0.0f, kMatteRough); // front seam backing
    addBox(m, {0.0f, 0.60f, -1.92f}, {0.78f, 0.26f, 0.03f}, seam, 0.0f, kMatteRough); // rear seam backing

    // Sculpted recessed rounded wheel-arch shells (4 corners, 7 smooth arch segments!)
    const float archX[4] = { 0.865f, -0.865f,  0.875f, -0.875f};
    const float archZ[4] = { 1.38f,   1.38f,  -1.36f,  -1.36f};
    for (int w = 0; w < 4; ++w) {
        float sx = (archX[w] > 0.0f) ? 1.0f : -1.0f;
        float xIn = archX[w] - sx * 0.25f;
        float xOut = archX[w] + sx * 0.036f; // tucked flush lip!
        constexpr int kA = 7;
        for (int i = 0; i < kA; ++i) {
            float a0 = -0.18f + (static_cast<float>(i) / kA) * (kPi + 0.36f);
            float a1 = -0.18f + (static_cast<float>(i + 1) / kA) * (kPi + 0.36f);
            float r = 0.402f;
            Vec3 p0{xOut, 0.36f + std::sin(a0) * r, archZ[w] + std::cos(a0) * r};
            Vec3 p1{xOut, 0.36f + std::sin(a1) * r, archZ[w] + std::cos(a1) * r};
            Vec3 q0{xIn,  0.36f + std::sin(a0) * r, archZ[w] + std::cos(a0) * r};
            Vec3 q1{xIn,  0.36f + std::sin(a1) * r, archZ[w] + std::cos(a1) * r};
            // Dark inner wheel-well arch liner facing inward toward tire
            addQuadOut(m, p0, p1, q1, q0, {0.0f, -std::sin(a0), -std::cos(a0)}, seam, 0.0f, kMatteRough);
            // Crisp tucked body-colored arch flare lip
            Vec3 l0{xOut - sx * 0.008f, 0.36f + std::sin(a0) * (r + 0.042f), archZ[w] + std::cos(a0) * (r + 0.042f)};
            Vec3 l1{xOut - sx * 0.008f, 0.36f + std::sin(a1) * (r + 0.042f), archZ[w] + std::cos(a1) * (r + 0.042f)};
            addQuadOut(m, p0, l0, l1, p1, {sx, 0.0f, 0.0f}, paint, 0.0f, kPaintRough);
        }
        // Solid dark wheel-well backing disc so zero light leaks through behind spokes
        addBox(m, {xIn + sx * 0.02f, 0.42f, archZ[w]}, {0.02f, 0.30f, 0.34f}, seam, 0.0f, kMatteRough);
    }

    // Greenhouse / Cabin with deep (~0.04m) recessed window wells + interior dash/seat silhouettes
    addBox(m, {0.0f, 0.99f, 0.45f}, {0.62f, 0.14f, 0.25f}, interior, 0.0f, kMatteRough); // dash cowl
    addBox(m, { 0.33f, 1.07f, -0.05f}, {0.20f, 0.18f, 0.18f}, interior, 0.0f, kMatteRough); // seat L
    addBox(m, {-0.33f, 1.07f, -0.05f}, {0.20f, 0.18f, 0.18f}, interior, 0.0f, kMatteRough); // seat R

    const Vec3 bfl{-0.77f, 0.90f,  0.94f}, bfr{ 0.77f, 0.90f,  0.94f};
    const Vec3 bbl{-0.77f, 0.94f, -1.86f}, bbr{ 0.77f, 0.94f, -1.86f};
    const Vec3 tfl{-0.63f, 1.42f,  0.22f}, tfr{ 0.63f, 1.42f,  0.22f};
    const Vec3 tbl{-0.60f, 1.42f, -1.50f}, tbr{ 0.60f, 1.42f, -1.50f};

    // Dark recessed window-well backing
    addQuadOut(m, bfl, bfr, tfr, tfl, {0.0f, 0.7f, 0.7f}, seam, 0.0f, kMatteRough);
    addQuadOut(m, bbr, bbl, tbl, tbr, {0.0f, 0.4f, -0.9f}, seam, 0.0f, kMatteRough);
    addQuadOut(m, bfr, bbr, tbr, tfr, { 1.0f, 0.25f, 0.0f}, seam, 0.0f, kMatteRough);
    addQuadOut(m, bbl, bfl, tfl, tbl, {-1.0f, 0.25f, 0.0f}, seam, 0.0f, kMatteRough);

    // Inset (~0.04m recessed!) glossy dark-tinted glazing panes for true physical window depth
    addQuadOut(m, {-0.69f, 0.94f, 0.87f}, {0.69f, 0.94f, 0.87f}, {0.56f, 1.37f, 0.24f}, {-0.56f, 1.37f, 0.24f},
               {0.0f, 0.7f, 0.7f}, glass, 0.0f, kGlassRough);
    addQuadOut(m, {0.69f, 0.98f, -1.81f}, {-0.69f, 0.98f, -1.81f}, {-0.55f, 1.38f, -1.49f}, {0.55f, 1.38f, -1.49f},
               {0.0f, 0.4f, -0.9f}, glass, 0.0f, kGlassRough);
    addQuadOut(m, { 0.745f, 0.95f, 0.71f}, { 0.745f, 0.97f, -1.46f}, { 0.605f, 1.38f, -1.23f}, { 0.605f, 1.37f, 0.13f},
               { 1.0f, 0.25f, 0.0f}, glass, 0.0f, kGlassRough);
    addQuadOut(m, {-0.745f, 0.97f, -1.46f}, {-0.745f, 0.95f, 0.71f}, {-0.605f, 1.37f, 0.13f}, {-0.605f, 1.38f, -1.23f},
               {-1.0f, 0.25f, 0.0f}, glass, 0.0f, kGlassRough);

    // Smooth crowned & rear-tapered hatchback roof (5 x 5 grid -> liquid clearcoat glide!)
    Vec3 roofGrid[5 * 5];
    const float rZ[5] = { 0.23f, -0.20f, -0.64f, -1.08f, -1.51f };
    const float rH[5] = { 1.42f, 1.445f, 1.45f,  1.44f,  1.415f };
    const float rW[5] = { 0.632f, 0.638f, 0.632f, 0.618f, 0.598f };
    for (int r = 0; r < 5; ++r) {
        for (int c = 0; c < 5; ++c) {
            float t = (static_cast<float>(c) / 4.0f) * 2.0f - 1.0f;
            float crown = (1.0f - t * t) * 0.056f;
            roofGrid[r * 5 + c] = { t * rW[r], rH[r] + crown, rZ[r] };
        }
    }
    addLoftedGridSmooth(m, roofGrid, 5, 5, {0.0f, 1.0f, 0.0f}, paint, 0.0f, kPaintRough);

    // Crisp sloped A-, thin matte-black B-, and sculpted C-pillars + shark-fin + angled spoiler
    addStrut(m, { 0.76f, 0.90f, 0.92f}, { 0.625f, 1.41f, 0.21f}, 0.036f, trim, 0.0f, kMatteRough);
    addStrut(m, {-0.76f, 0.90f, 0.92f}, {-0.625f, 1.41f, 0.21f}, 0.036f, trim, 0.0f, kMatteRough);
    addStrut(m, { 0.755f, 0.92f, -0.32f}, { 0.625f, 1.40f, -0.42f}, 0.028f, trim, 0.0f, kMatteRough); // sloped B-pillar!
    addStrut(m, {-0.755f, 0.92f, -0.32f}, {-0.625f, 1.40f, -0.42f}, 0.028f, trim, 0.0f, kMatteRough);
    addStrut(m, { 0.75f, 0.95f, -1.16f}, { 0.618f, 1.40f, -1.10f}, 0.022f, trim, 0.0f, kMatteRough); // C-window frame
    addStrut(m, {-0.75f, 0.95f, -1.16f}, {-0.618f, 1.40f, -1.10f}, 0.022f, trim, 0.0f, kMatteRough);
    addQuadOut(m, { 0.79f, 0.94f, -1.50f}, { 0.79f, 0.94f, -1.87f}, { 0.61f, 1.42f, -1.50f}, { 0.635f, 1.42f, -1.18f},
               { 1.0f, 0.12f, -0.1f}, paint, 0.0f, kPaintRough);
    addQuadOut(m, {-0.79f, 0.94f, -1.87f}, {-0.79f, 0.94f, -1.50f}, {-0.635f, 1.42f, -1.18f}, {-0.61f, 1.42f, -1.50f},
               {-1.0f, 0.12f, -0.1f}, paint, 0.0f, kPaintRough);
    addBox(m, {0.0f, 1.49f, -1.16f}, {0.036f, 0.056f, 0.12f}, trim, 0.0f, kMatteRough); // shark-fin antenna
    addBox(m, {0.0f, 1.43f, -1.62f}, {0.63f, 0.032f, 0.19f}, trim, 0.0f, 0.18f);         // sport roof spoiler
    addBox(m, { 0.59f, 1.39f, -1.65f}, {0.028f, 0.055f, 0.14f}, trim, 0.0f, 0.22f);      // spoiler endplate L
    addBox(m, {-0.59f, 1.39f, -1.65f}, {0.028f, 0.055f, 0.14f}, trim, 0.0f, 0.22f);      // spoiler endplate R

    // Angled wing mirrors on stalks, side skirts, door handles
    for (int side = -1; side <= 1; side += 2) {
        float sx = static_cast<float>(side);
        addStrut(m, {sx * 0.80f, 0.91f, 0.58f}, {sx * 0.91f, 0.97f, 0.52f}, 0.024f, trim, 0.0f, kMatteRough);
        addBox(m, {sx * 0.94f, 0.98f, 0.51f}, {0.090f, 0.048f, 0.068f}, paint, 0.0f, kPaintRough);
        addBox(m, {sx * 0.94f, 0.98f, 0.44f}, {0.072f, 0.036f, 0.012f}, glass, 0.0f, kGlassRough); // mirror glass
        addBox(m, {sx * 0.88f, 0.27f, 0.02f}, {0.028f, 0.045f, 0.91f}, trim, 0.0f, kMatteRough);
        addBox(m, {sx * 0.90f, 0.78f, 0.08f}, {0.016f, 0.024f, 0.11f}, trim, 0.0f, kMatteRough);
        addBox(m, {sx * 0.90f, 0.79f, -0.78f}, {0.016f, 0.024f, 0.11f}, trim, 0.0f, kMatteRough);
    }

    // Swept LED headlights & upper VW emblem bezel (mounted to front chassis frame)
    addBox(m, { 0.55f, 0.68f, 1.90f}, {0.20f, 0.072f, 0.085f}, headL, 1.0f, 0.06f);
    addBox(m, {-0.55f, 0.68f, 1.90f}, {0.20f, 0.072f, 0.085f}, headL, 1.0f, 0.06f);
    addBox(m, {0.0f, 0.67f, 1.93f}, {0.37f, 0.058f, 0.048f}, trim, 0.0f, kMatteRough);
    addBox(m, {0.0f, 0.685f, 1.96f}, {0.36f, 0.016f, 0.018f}, chrome, 0.0f, kChromeRough);
    addBox(m, {0.0f, 0.67f, 1.97f}, {0.072f, 0.072f, 0.02f}, chrome, 0.0f, kChromeRough);

    // Rear tailgate panel (above rear bumper seam), iconic square Polo LED taillights, wiper & badge
    addBox(m, {0.0f, 0.80f, -1.94f}, {0.72f, 0.13f, 0.055f}, paint, 0.0f, kPaintRough);
    addBox(m, { 0.58f, 0.78f, -1.96f}, {0.165f, 0.13f, 0.065f}, tailDark, 0.0f, 0.08f);
    addBox(m, {-0.58f, 0.78f, -1.96f}, {0.165f, 0.13f, 0.065f}, tailDark, 0.0f, 0.08f);
    addBox(m, { 0.58f, 0.78f, -2.01f}, {0.14f, 0.10f, 0.028f}, tailL, 0.52f, 0.08f);
    addBox(m, {-0.58f, 0.78f, -2.01f}, {0.14f, 0.10f, 0.028f}, tailL, 0.52f, 0.08f);
    addBox(m, {0.0f, 0.79f, -2.015f}, {0.068f, 0.068f, 0.02f}, chrome, 0.0f, kChromeRough);
    addBox(m, {0.16f, 1.00f, -1.87f}, {0.18f, 0.018f, 0.02f}, trim, 0.0f, kMatteRough);

    // -------------------------------------------------------------------------
    // 2. HINGED DETACHABLE HOOD (local origin at cowl hinge {0, 0.90, 0.92})
    // -------------------------------------------------------------------------
    {
        MeshData& h = parts.hood;
        Vec3 topGrid[4 * 5];
        const float hZ[4] = { 0.01f, 0.34f, 0.70f, 0.98f }; // forward from hinge!
        const float hY[4] = { 0.00f, -0.022f, -0.068f, -0.155f };
        const float hW[4] = { 0.64f, 0.645f, 0.62f, 0.55f };
        for (int r = 0; r < 4; ++r) {
            for (int c = 0; c < 5; ++c) {
                float t = (static_cast<float>(c) / 4.0f) * 2.0f - 1.0f;
                float dome = (1.0f - t * t) * 0.028f;
                topGrid[r * 5 + c] = { t * hW[r], hY[r] + dome, hZ[r] };
            }
        }
        addLoftedGridSmooth(h, topGrid, 4, 5, {0.0f, 1.0f, 0.15f}, paint, 0.0f, kPaintRough);
        // Dark underside liner & lip thickness so hood looks solid when popped open or tumbling!
        addQuadOut(h, {-0.62f, -0.015f, 0.03f}, {0.62f, -0.015f, 0.03f},
                   {0.52f, -0.175f, 0.96f}, {-0.52f, -0.175f, 0.96f},
                   {0.0f, -1.0f, 0.0f}, seam, 0.0f, kMatteRough);
        addBox(h, {0.0f, -0.175f, 0.97f}, {0.53f, 0.024f, 0.022f}, paint, 0.0f, kPaintRough);
    }

    // -------------------------------------------------------------------------
    // 3. DETACHABLE FRONT BUMPER (local origin at {0, 0.46, 1.94})
    // -------------------------------------------------------------------------
    {
        MeshData& fb = parts.frontBumper;
        constexpr int kU = 7;
        Vec3 uGrid[kU * 3];
        // Wrap-around U-curve hugging nose and flaring slightly back to wheel-arch seams
        const float px[kU] = { -0.84f, -0.78f, -0.52f,  0.00f,  0.52f,  0.78f,  0.84f };
        const float pz[kU] = { -0.18f,  0.03f,  0.15f,  0.19f,  0.15f,  0.03f, -0.18f };
        for (int i = 0; i < kU; ++i) {
            uGrid[i * 3 + 0] = { px[i] * 0.98f, -0.18f, pz[i] - 0.01f };
            uGrid[i * 3 + 1] = { px[i],         -0.01f, pz[i] + 0.02f };
            uGrid[i * 3 + 2] = { px[i] * 0.98f,  0.15f, pz[i] - 0.01f };
        }
        addLoftedGridSmooth(fb, uGrid, kU, 3, {0.0f, 0.1f, 1.0f}, paint, 0.0f, kPaintRough);
        // Dark inner backing, recessed lower honeycomb intake, fog housings, chin splitter
        addBox(fb, {0.0f, -0.02f, 0.02f}, {0.70f, 0.15f, 0.06f}, seam, 0.0f, kMatteRough);
        addBox(fb, {0.0f, -0.08f, 0.17f}, {0.50f, 0.075f, 0.045f}, trim, 0.0f, kMatteRough);
        addBox(fb, { 0.56f, -0.07f, 0.13f}, {0.11f, 0.068f, 0.05f}, trim, 0.0f, kMatteRough);
        addBox(fb, {-0.56f, -0.07f, 0.13f}, {0.11f, 0.068f, 0.05f}, trim, 0.0f, kMatteRough);
        addBox(fb, {0.0f, -0.18f, 0.17f}, {0.74f, 0.022f, 0.08f}, trim, 0.0f, kMatteRough); // splitter lip
        addBox(fb, {0.0f,  0.04f, 0.215f}, {0.25f, 0.06f, 0.016f}, plate, 0.0f, 0.45f);   // front plate
    }

    // -------------------------------------------------------------------------
    // 4. DETACHABLE REAR BUMPER (local origin at {0, 0.49, -1.94})
    // -------------------------------------------------------------------------
    {
        MeshData& rb = parts.rearBumper;
        constexpr int kU = 7;
        Vec3 uGrid[kU * 3];
        // Clean flat rear fascia across [-0.62..+0.62] so plate & diffuser never clip/pinch!
        const float px[kU] = { -0.84f, -0.78f, -0.60f,  0.00f,  0.60f,  0.78f,  0.84f };
        const float pz[kU] = {  0.18f, -0.02f, -0.12f, -0.135f, -0.12f, -0.02f,  0.18f };
        for (int i = 0; i < kU; ++i) {
            uGrid[i * 3 + 0] = { px[i] * 0.99f, -0.19f, pz[i] + 0.01f };
            uGrid[i * 3 + 1] = { px[i],         -0.01f, pz[i] - 0.02f };
            uGrid[i * 3 + 2] = { px[i] * 0.99f,  0.18f, pz[i] + 0.00f };
        }
        addLoftedGridSmooth(rb, uGrid, kU, 3, {0.0f, 0.1f, -1.0f}, paint, 0.0f, kPaintRough);
        // Dark backing, proud clean plate cove, diffuser valance, red reflectors & twin chrome exhaust!
        addBox(rb, {0.0f, 0.00f, -0.01f}, {0.72f, 0.17f, 0.06f}, seam, 0.0f, kMatteRough);
        addBox(rb, {0.0f, 0.04f, -0.165f}, {0.26f, 0.068f, 0.018f}, plate, 0.0f, 0.45f);
        addBox(rb, {0.0f, -0.14f, -0.155f}, {0.70f, 0.065f, 0.055f}, trim, 0.0f, kMatteRough);
        addBox(rb, { 0.56f, -0.10f, -0.165f}, {0.10f, 0.022f, 0.018f}, tailL, 0.38f, 0.12f);
        addBox(rb, {-0.56f, -0.10f, -0.165f}, {0.10f, 0.022f, 0.018f}, tailL, 0.38f, 0.12f);
        addBox(rb, {0.46f, -0.175f, -0.195f}, {0.042f, 0.032f, 0.045f}, chrome, 0.0f, kChromeRough);
        addBox(rb, {0.35f, -0.175f, -0.195f}, {0.042f, 0.032f, 0.045f}, chrome, 0.0f, kChromeRough);
    }

    // -------------------------------------------------------------------------
    // 5. BEVELED 5-SPOKE METALLIC WHEEL (sleeker 0.25m width to sit flush inside arches!)
    // -------------------------------------------------------------------------
    addBeveledSpokeWheelX(parts.wheel, 0.36f, 0.25f, 12, {0.10f, 0.10f, 0.11f}, {0.84f, 0.86f, 0.90f});
    return parts;
}

inline MeshData buildWheel() {
    MeshData m;
    addBeveledSpokeWheelX(m, 0.36f, 0.25f, 12, {0.10f, 0.10f, 0.11f}, {0.84f, 0.86f, 0.90f});
    return m;
}

// Multi-spoke beveled traffic wheel (tire bevel + recessed dark barrel + crisp 5-spoke metallic rim!)
inline MeshData buildTrafficWheel() {
    MeshData m;
    addBeveledSpokeWheelX(m, 0.35f, 0.24f, 10, {0.09f, 0.09f, 0.10f}, {0.82f, 0.85f, 0.90f});
    return m;
}

// -----------------------------------------------------------------------------
// SHARED SCULPTED TRAFFIC VEHICLE RECIPE GENERATOR (NO MORE BOXES!)
// Multi-section lofted hull, flared arches, recessed window wells, crowned roof,
// dark bumper seams, grille, mirrors, LED headlamps & brake lights.
// -----------------------------------------------------------------------------
struct TrafficSlice {
    float z;
    float yBot, yBelt;
    float wBot, wBelt;
};

struct VehicleRecipe {
    TrafficSlice slices[5];
    float gFrontBotZ, gFrontTopZ, gRearTopZ, gRearBotZ;
    float gBotY, gTopY;
    float gWBot, gWTop;
    float headY, headHalfW, headSpanX;
    float tailY, tailHalfW, tailHalfH, tailSpanX;
    float paintRough;
    bool hasCargoBox;
    float cargoFrontZ, cargoRearZ, cargoHalfW, cargoTopY;
};

inline MeshData buildVehicleFromRecipe(const VehicleRecipe& rec) {
    MeshData m;
    const Vec3 paint{0.92f, 0.19f, 0.14f}; // replaced per-car via uReplacePaint!
    const Vec3 trim{0.11f, 0.12f, 0.14f};
    const Vec3 seam{0.05f, 0.055f, 0.065f};
    const Vec3 glass{0.07f, 0.13f, 0.21f};
    const Vec3 chrome{0.82f, 0.85f, 0.90f};
    const Vec3 headL{1.0f, 0.96f, 0.86f};
    const Vec3 tailL{1.0f, 0.11f, 0.09f};
    const Vec3 cargo{0.86f, 0.88f, 0.91f};
    const float rG = 0.04f;
    const float rM = 0.86f;

    // 10 smooth longitudinal cross-sections interpolated from the 5 recipe stations!
    constexpr int kN = 10;
    auto evalSlice = [&](float u) -> TrafficSlice {
        float fIdx = clampf(u, 0.0f, 1.0f) * 4.0f;
        int i0 = std::min(static_cast<int>(fIdx), 3);
        float t = fIdx - static_cast<float>(i0);
        // Smooth cubic Hermite blend reduces faceted longitudinal kinks across hood/haunches
        float s = t * t * (3.0f - 2.0f * t);
        const TrafficSlice& a = rec.slices[i0];
        const TrafficSlice& b = rec.slices[i0 + 1];
        return {
            lerpf(a.z,     b.z,     t),
            lerpf(a.yBot,  b.yBot,  s),
            lerpf(a.yBelt, b.yBelt, s),
            lerpf(a.wBot,  b.wBot,  s),
            lerpf(a.wBelt, b.wBelt, s),
        };
    };

    TrafficSlice dens[kN];
    Vec3 flankL[kN * 3], flankR[kN * 3], deckGrid[kN * 5];
    for (int i = 0; i < kN; ++i) {
        float u = static_cast<float>(i) / static_cast<float>(kN - 1);
        const TrafficSlice& a = (dens[i] = evalSlice(u));
        float aMidY = (a.yBot + a.yBelt) * 0.53f;
        float aMidW = std::max(a.wBot, a.wBelt) + 0.048f; // sculpted tumblehome swell
        flankL[i * 3 + 0] = { a.wBot, a.yBot, a.z };
        flankL[i * 3 + 1] = { aMidW,  aMidY,  a.z };
        flankL[i * 3 + 2] = { a.wBelt, a.yBelt, a.z };

        flankR[i * 3 + 0] = {-a.wBot, a.yBot, a.z };
        flankR[i * 3 + 1] = {-aMidW,  aMidY,  a.z };
        flankR[i * 3 + 2] = {-a.wBelt, a.yBelt, a.z };

        // Compound-curve 5-column hood/belt/trunk deck crown
        float crownMax = rec.hasCargoBox ? 0.025f : 0.046f;
        for (int c = 0; c < 5; ++c) {
            float tc = (static_cast<float>(c) / 4.0f) * 2.0f - 1.0f;
            float cr = (1.0f - tc * tc) * crownMax;
            deckGrid[i * 5 + c] = { tc * a.wBelt, a.yBelt + cr, a.z };
        }
    }
    addLoftedGridSmooth(m, flankL, kN, 3, { 1.0f, 0.12f, 0.0f}, paint, 0.0f, rec.paintRough);
    addLoftedGridSmooth(m, flankR, kN, 3, {-1.0f, 0.12f, 0.0f}, paint, 0.0f, rec.paintRough);
    addLoftedGridSmooth(m, deckGrid, kN, 5, {0.0f, 1.0f, 0.0f}, paint, 0.0f, rec.paintRough);

    // Crisp matte underbody pan
    for (int i = 0; i < kN - 1; ++i) {
        const TrafficSlice& a = dens[i];
        const TrafficSlice& b = dens[i + 1];
        addQuadOut(m, { a.wBot, a.yBot, a.z}, {-a.wBot, a.yBot, a.z},
                   {-b.wBot, b.yBot, b.z}, { b.wBot, b.yBot, b.z},
                   {0.0f, -1.0f, 0.0f}, seam, 0.0f, rM);
    }

    // TRUE rounded tucked wheel-arch cutouts + dark inner wheel-well liners (NO boxy flares!)
    const TrafficSlice& f = rec.slices[0];
    const TrafficSlice& r = rec.slices[4];
    float archZ[2] = { rec.slices[1].z, rec.slices[3].z };
    float archW[2] = { rec.slices[1].wBot, rec.slices[3].wBot };
    for (int side = -1; side <= 1; side += 2) {
        float sx = static_cast<float>(side);
        for (int a = 0; a < 2; ++a) {
            float xOut = sx * (archW[a] + 0.032f); // tucked tightly flush with body swell!
            float xIn  = sx * (archW[a] - 0.22f);
            constexpr int kArch = 6;
            const float rad = 0.385f;
            for (int k = 0; k < kArch; ++k) {
                float a0 = -0.14f + (static_cast<float>(k) / kArch) * (kPi + 0.28f);
                float a1 = -0.14f + (static_cast<float>(k + 1) / kArch) * (kPi + 0.28f);
                Vec3 p0{xOut, 0.35f + std::sin(a0) * rad, archZ[a] + std::cos(a0) * rad};
                Vec3 p1{xOut, 0.35f + std::sin(a1) * rad, archZ[a] + std::cos(a1) * rad};
                Vec3 q0{xIn,  0.35f + std::sin(a0) * rad, archZ[a] + std::cos(a0) * rad};
                Vec3 q1{xIn,  0.35f + std::sin(a1) * rad, archZ[a] + std::cos(a1) * rad};
                addQuadOut(m, p0, p1, q1, q0, {0.0f, -std::sin(a0), -std::cos(a0)}, seam, 0.0f, rM);
                Vec3 l0{xOut - sx * 0.008f, 0.35f + std::sin(a0) * (rad + 0.036f), archZ[a] + std::cos(a0) * (rad + 0.036f)};
                Vec3 l1{xOut - sx * 0.008f, 0.35f + std::sin(a1) * (rad + 0.036f), archZ[a] + std::cos(a1) * (rad + 0.036f)};
                addQuadOut(m, p0, l0, l1, p1, {sx, 0.0f, 0.0f}, trim, 0.0f, rM);
            }
            addBox(m, {xIn + sx * 0.02f, 0.40f, archZ[a]}, {0.02f, 0.28f, 0.32f}, seam, 0.0f, rM);
        }
    }

    // Tapered front & rear fascias, chin splitter, rear diffuser + dual chrome exhausts & grille
    addQuadOut(m, {-f.wBot, f.yBot, f.z}, { f.wBot, f.yBot, f.z}, { f.wBelt, f.yBelt, f.z}, {-f.wBelt, f.yBelt, f.z},
               {0.0f, 0.1f, 1.0f}, paint, 0.0f, rec.paintRough);
    addQuadOut(m, { r.wBot, r.yBot, r.z}, {-r.wBot, r.yBot, r.z}, {-r.wBelt, r.yBelt, r.z}, { r.wBelt, r.yBelt, r.z},
               {0.0f, 0.1f, -1.0f}, paint, 0.0f, rec.paintRough);
    // Lower intake + projecting front chin splitter
    addBox(m, {0.0f, f.yBot + 0.09f, f.z + 0.03f}, {f.wBot * 0.94f, 0.085f, 0.062f}, trim, 0.0f, rM);
    addBox(m, {0.0f, f.yBot + 0.005f, f.z + 0.065f}, {f.wBot * 0.92f, 0.022f, 0.065f}, trim, 0.0f, rM);
    addBox(m, {0.0f, f.yBot + 0.19f, f.z + 0.012f}, {f.wBot * 0.97f, 0.018f, 0.025f}, seam, 0.0f, rM);
    addBox(m, {0.0f, rec.headY - 0.02f, f.z + 0.035f}, {f.wBot * 0.46f, 0.065f, 0.025f}, trim, 0.0f, rM);
    addBox(m, {0.0f, rec.headY, f.z + 0.048f}, {f.wBot * 0.44f, 0.015f, 0.015f}, chrome, 0.0f, 0.16f);
    // Rear diffuser valance + twin recessed chrome exhaust tips
    addBox(m, {0.0f, r.yBot + 0.08f, r.z - 0.03f}, {r.wBot * 0.94f, 0.085f, 0.062f}, trim, 0.0f, rM);
    addBox(m, {0.0f, r.yBot + 0.21f, r.z - 0.012f}, {r.wBot * 0.97f, 0.018f, 0.025f}, seam, 0.0f, rM);
    addBox(m, { 0.42f, r.yBot + 0.04f, r.z - 0.065f}, {0.042f, 0.030f, 0.045f}, chrome, 0.0f, 0.14f);
    addBox(m, {-0.42f, r.yBot + 0.04f, r.z - 0.065f}, {0.042f, 0.030f, 0.045f}, chrome, 0.0f, 0.14f);

    // Greenhouse cabin: dark window wells with glazing inset ~0.04m inside matte-black A/B/C pillars!
    Vec3 bfl{-rec.gWBot, rec.gBotY, rec.gFrontBotZ}, bfr{rec.gWBot, rec.gBotY, rec.gFrontBotZ};
    Vec3 bbl{-rec.gWBot, rec.gBotY, rec.gRearBotZ},  bbr{rec.gWBot, rec.gBotY, rec.gRearBotZ};
    Vec3 tfl{-rec.gWTop, rec.gTopY, rec.gFrontTopZ}, tfr{rec.gWTop, rec.gTopY, rec.gFrontTopZ};
    Vec3 tbl{-rec.gWTop, rec.gTopY, rec.gRearTopZ},  tbr{rec.gWTop, rec.gTopY, rec.gRearTopZ};

    addQuadOut(m, bfl, bfr, tfr, tfl, {0.0f, 0.6f, 0.8f}, seam, 0.0f, rM);
    addQuadOut(m, bbr, bbl, tbl, tbr, {0.0f, 0.5f, -0.8f}, seam, 0.0f, rM);
    addQuadOut(m, bfr, bbr, tbr, tfr, { 1.0f, 0.2f, 0.0f}, seam, 0.0f, rM);
    addQuadOut(m, bbl, bfl, tfl, tbl, {-1.0f, 0.2f, 0.0f}, seam, 0.0f, rM);

    // Recessed glossy dark-tinted glass panes inset ~0.04m inside shell contour
    auto inset = [](const Vec3& a, const Vec3& b, float t) { return lerp(a, b, t); };
    addQuadOut(m, inset(bfl, tfr, 0.08f) + Vec3{0,0,-0.036f}, inset(bfr, tfl, 0.08f) + Vec3{0,0,-0.036f},
               inset(tfr, bfl, 0.08f) + Vec3{0,0,-0.036f}, inset(tfl, bfr, 0.08f) + Vec3{0,0,-0.036f},
               {0.0f, 0.6f, 0.8f}, glass, 0.0f, rG);
    addQuadOut(m, inset(bbr, tbl, 0.08f) + Vec3{0,0,0.036f}, inset(bbl, tbr, 0.08f) + Vec3{0,0,0.036f},
               inset(tbl, bbr, 0.08f) + Vec3{0,0,0.036f}, inset(tbr, bbl, 0.08f) + Vec3{0,0,0.036f},
               {0.0f, 0.5f, -0.8f}, glass, 0.0f, rG);
    addQuadOut(m, inset(bfr, tbr, 0.08f) + Vec3{-0.036f,0,0}, inset(bbr, tfr, 0.08f) + Vec3{-0.036f,0,0},
               inset(tbr, bfr, 0.08f) + Vec3{-0.036f,0,0}, inset(tfr, bbr, 0.08f) + Vec3{-0.036f,0,0},
               { 1.0f, 0.2f, 0.0f}, glass, 0.0f, rG);
    addQuadOut(m, inset(bbl, tfl, 0.08f) + Vec3{0.036f,0,0}, inset(bfl, tbl, 0.08f) + Vec3{0.036f,0,0},
               inset(tfl, bbl, 0.08f) + Vec3{0.036f,0,0}, inset(tbl, bfl, 0.08f) + Vec3{0.036f,0,0},
               {-1.0f, 0.2f, 0.0f}, glass, 0.0f, rG);

    // Matte-black sloped A-, B-, and C-pillar window frames
    addStrut(m, bfr, tfr, 0.032f, trim, 0.0f, rM);
    addStrut(m, bfl, tfl, 0.032f, trim, 0.0f, rM);
    Vec3 bMidR = lerp(bfr, bbr, 0.44f), tMidR = lerp(tfr, tbr, 0.46f);
    Vec3 bMidL = lerp(bfl, bbl, 0.44f), tMidL = lerp(tfl, tbl, 0.46f);
    addStrut(m, bMidR, tMidR, 0.026f, trim, 0.0f, rM);
    addStrut(m, bMidL, tMidL, 0.026f, trim, 0.0f, rM);
    addStrut(m, bbr, tbr, 0.036f, paint, 0.0f, rec.paintRough);
    addStrut(m, bbl, tbl, 0.036f, paint, 0.0f, rec.paintRough);

    // Smooth-normal 4x5 crowned & rear-tapered roof cap + subtle rear lip spoiler/decklid kick!
    {
        Vec3 rGrid[4 * 5];
        for (int ri = 0; ri < 4; ++ri) {
            float tr = static_cast<float>(ri) / 3.0f;
            float z = lerpf(rec.gFrontTopZ, rec.gRearTopZ, tr);
            float archY = std::sin(tr * kPi) * 0.036f - tr * 0.018f; // slight downward rear taper
            float tw = rec.gWTop * (1.0f - tr * 0.04f);
            for (int ci = 0; ci < 5; ++ci) {
                float tc = (static_cast<float>(ci) / 4.0f) * 2.0f - 1.0f;
                float cr = (1.0f - tc * tc) * 0.052f;
                rGrid[ri * 5 + ci] = { tc * tw, rec.gTopY + archY + cr, z };
            }
        }
        addLoftedGridSmooth(m, rGrid, 4, 5, {0.0f, 1.0f, 0.0f}, paint, 0.0f, rec.paintRough);
        if (!rec.hasCargoBox) {
            // Subtle integrated roof spoiler lip / decklid kick
            addBox(m, {0.0f, rec.gTopY + 0.008f, rec.gRearTopZ - 0.09f}, {rec.gWTop * 0.90f, 0.026f, 0.11f}, trim, 0.0f, 0.22f);
        }
    }

    // Sculpted rear cargo shell (beveled roof shoulders instead of plain flat box!)
    if (rec.hasCargoBox) {
        float cz = (rec.cargoFrontZ + rec.cargoRearZ) * 0.5f;
        float chz = (rec.cargoFrontZ - rec.cargoRearZ) * 0.5f;
        float y0 = rec.gBotY - 0.06f;
        float y1 = rec.cargoTopY - 0.14f;
        float y2 = rec.cargoTopY;
        float hw = rec.cargoHalfW;
        float hwTop = hw - 0.14f;
        addBox(m, {0.0f, (y0 + y1) * 0.5f, cz}, {hw, (y1 - y0) * 0.5f, chz}, cargo, 0.0f, 0.36f);
        addQuadOut(m, {-hw, y1, rec.cargoFrontZ}, { hw, y1, rec.cargoFrontZ}, { hwTop, y2, rec.cargoFrontZ - 0.10f}, {-hwTop, y2, rec.cargoFrontZ - 0.10f}, {0, 0.6f, 0.8f}, cargo, 0.0f, 0.36f);
        addQuadOut(m, { hw, y1, rec.cargoRearZ},  {-hw, y1, rec.cargoRearZ},  {-hwTop, y2, rec.cargoRearZ + 0.08f},  { hwTop, y2, rec.cargoRearZ + 0.08f},  {0, 0.6f,-0.8f}, cargo, 0.0f, 0.36f);
        addQuadOut(m, { hw, y1, rec.cargoFrontZ}, { hw, y1, rec.cargoRearZ},  { hwTop, y2, rec.cargoRearZ + 0.08f},  { hwTop, y2, rec.cargoFrontZ - 0.10f}, {0.7f, 0.7f, 0}, cargo, 0.0f, 0.36f);
        addQuadOut(m, {-hw, y1, rec.cargoRearZ},  {-hw, y1, rec.cargoFrontZ}, {-hwTop, y2, rec.cargoFrontZ - 0.10f}, {-hwTop, y2, rec.cargoRearZ + 0.08f}, {-0.7f, 0.7f, 0}, cargo, 0.0f, 0.36f);
        addQuadOut(m, {-hwTop, y2, rec.cargoFrontZ - 0.10f}, { hwTop, y2, rec.cargoFrontZ - 0.10f},
                   { hwTop, y2, rec.cargoRearZ + 0.08f}, {-hwTop, y2, rec.cargoRearZ + 0.08f}, {0, 1, 0}, cargo, 0.0f, 0.36f);
        // Dark recessed perimeter frame, twin vertical steel latch bars, handles & marker lights!
        float rz = rec.cargoRearZ - 0.014f;
        float midY = (y0 + y1) * 0.5f;
        float halfH = (y1 - y0) * 0.5f;
        addBox(m, {0.0f, y1 - 0.04f, rz}, {hw - 0.01f, 0.045f, 0.025f}, seam, 0.0f, rM);  // top frame
        addBox(m, {0.0f, y0 + 0.04f, rz}, {hw - 0.01f, 0.045f, 0.025f}, seam, 0.0f, rM);  // bot frame
        addBox(m, { hw - 0.04f, midY, rz}, {0.045f, halfH, 0.025f}, seam, 0.0f, rM);      // right frame
        addBox(m, {-hw + 0.04f, midY, rz}, {0.045f, halfH, 0.025f}, seam, 0.0f, rM);      // left frame
        addBox(m, {0.0f, midY, rz - 0.008f}, {0.026f, halfH * 0.94f, 0.018f}, seam, 0.0f, rM); // center door split
        // Two vertical brushed-steel lock latch bars + horizontal handle catches
        addBox(m, { 0.24f, midY, rz - 0.024f}, {0.020f, halfH * 0.90f, 0.016f}, chrome, 0.0f, 0.22f);
        addBox(m, {-0.24f, midY, rz - 0.024f}, {0.020f, halfH * 0.90f, 0.016f}, chrome, 0.0f, 0.22f);
        addBox(m, { 0.24f, midY - 0.14f, rz - 0.036f}, {0.068f, 0.022f, 0.016f}, trim, 0.0f, rM);
        addBox(m, {-0.24f, midY - 0.14f, rz - 0.036f}, {0.068f, 0.022f, 0.016f}, trim, 0.0f, rM);
        // Corner hinges & upper red clearance marker LEDs
        for (int sgn = -1; sgn <= 1; sgn += 2) {
            float sx = static_cast<float>(sgn);
            addBox(m, {sx * (hw - 0.03f), midY + halfH * 0.50f, rz - 0.022f}, {0.032f, 0.048f, 0.018f}, trim, 0.0f, rM);
            addBox(m, {sx * (hw - 0.03f), midY - halfH * 0.50f, rz - 0.022f}, {0.032f, 0.048f, 0.018f}, trim, 0.0f, rM);
            addBox(m, {sx * (hw - 0.16f), y1 - 0.04f, rz - 0.026f}, {0.070f, 0.030f, 0.018f}, tailL, 0.72f, 0.10f);
        }
        addBox(m, {0.0f, y1 - 0.04f, rz - 0.026f}, {0.16f, 0.026f, 0.018f}, tailL, 0.65f, 0.10f); // center top brake bar
    }

    // Angled wing mirrors on stalks + LED headlights + brake lights
    for (int side = -1; side <= 1; side += 2) {
        float sx = static_cast<float>(side);
        addStrut(m, {sx * (f.wBelt + 0.03f), rec.gBotY + 0.03f, rec.gFrontBotZ - 0.18f},
                    {sx * (f.wBelt + 0.14f), rec.gBotY + 0.09f, rec.gFrontBotZ - 0.25f}, 0.022f, trim, 0.0f, rM);
        addBox(m, {sx * (f.wBelt + 0.16f), rec.gBotY + 0.10f, rec.gFrontBotZ - 0.25f}, {0.072f, 0.044f, 0.058f}, paint, 0.0f, rec.paintRough);
        addBox(m, {sx * (f.wBelt + 0.16f), rec.gBotY + 0.10f, rec.gFrontBotZ - 0.31f}, {0.058f, 0.032f, 0.010f}, glass, 0.0f, rG);
    }
    addBox(m, { rec.headSpanX, rec.headY, f.z + 0.035f}, {rec.headHalfW, 0.068f, 0.04f}, headL, 1.0f, 0.08f);
    addBox(m, {-rec.headSpanX, rec.headY, f.z + 0.035f}, {rec.headHalfW, 0.068f, 0.04f}, headL, 1.0f, 0.08f);
    float tailZ = rec.hasCargoBox ? (rec.cargoRearZ - 0.025f) : (r.z - 0.028f);
    addBox(m, { rec.tailSpanX, rec.tailY, tailZ}, {rec.tailHalfW, rec.tailHalfH, 0.04f}, tailL, 0.52f, 0.10f);
    addBox(m, {-rec.tailSpanX, rec.tailY, tailZ}, {rec.tailHalfW, rec.tailHalfH, 0.04f}, tailL, 0.52f, 0.10f);
    return m;
}

inline MeshData buildTrafficHatchback() {
    static constexpr VehicleRecipe kHatch = {
        {
            { 1.88f, 0.27f, 0.72f, 0.72f, 0.74f },
            { 1.24f, 0.26f, 0.85f, 0.84f, 0.83f },
            { 0.10f, 0.25f, 0.90f, 0.84f, 0.82f },
            {-1.18f, 0.26f, 0.93f, 0.85f, 0.83f },
            {-1.86f, 0.29f, 0.90f, 0.74f, 0.75f },
        },
        0.82f, 0.16f, -1.38f, -1.74f,
        0.89f, 1.43f, 0.75f, 0.61f,
        0.60f, 0.17f, 0.52f,
        0.76f, 0.15f, 0.10f, 0.54f,
        0.18f, false, 0.0f, 0.0f, 0.0f, 0.0f
    };
    return buildVehicleFromRecipe(kHatch);
}

inline MeshData buildTrafficSedan() {
    static constexpr VehicleRecipe kSedan = {
        {
            { 2.18f, 0.27f, 0.74f, 0.74f, 0.76f },
            { 1.42f, 0.26f, 0.87f, 0.87f, 0.85f },
            { 0.15f, 0.25f, 0.91f, 0.86f, 0.84f },
            {-1.25f, 0.26f, 0.92f, 0.87f, 0.85f },
            {-2.16f, 0.29f, 0.84f, 0.76f, 0.77f },
        },
        0.92f, 0.26f, -0.94f, -1.52f,
        0.90f, 1.42f, 0.78f, 0.63f,
        0.62f, 0.18f, 0.56f,
        0.72f, 0.19f, 0.08f, 0.56f,
        0.16f, false, 0.0f, 0.0f, 0.0f, 0.0f
    };
    return buildVehicleFromRecipe(kSedan);
}

inline MeshData buildTrafficVan() {
    static constexpr VehicleRecipe kVan = {
        {
            { 2.30f, 0.30f, 0.96f, 0.86f, 0.86f },
            { 1.72f, 0.29f, 1.16f, 0.94f, 0.92f },
            { 0.40f, 0.29f, 1.16f, 0.94f, 0.92f },
            {-1.15f, 0.30f, 1.16f, 0.94f, 0.92f },
            {-2.28f, 0.32f, 1.10f, 0.90f, 0.89f },
        },
        1.70f, 1.24f, 0.68f, 0.54f,
        1.12f, 1.94f, 0.88f, 0.79f,
        0.72f, 0.19f, 0.64f,
        0.80f, 0.14f, 0.20f, 0.74f,
        0.24f, true, 0.80f, -2.32f, 0.98f, 2.22f
    };
    return buildVehicleFromRecipe(kVan);
}

inline MeshData buildTrafficBumper() {
    MeshData m;
    addBox(m, {0.0f, 0.0f, 0.0f}, {0.78f, 0.10f, 0.085f}, {0.13f, 0.14f, 0.16f}, 0.0f, 0.75f);
    addBox(m, {0.0f, 0.02f, -0.085f}, {0.22f, 0.055f, 0.015f}, {0.90f, 0.91f, 0.93f}, 0.0f, 0.45f);
    return m;
}

// -----------------------------------------------------------------------------
// DETAILED PROCEDURAL ENVIRONMENT RECIPES (INSTANCED ALONG RING BUFFER)
// -----------------------------------------------------------------------------

// Curved, tapered multi-segment pine/conifer trunk topped with layered asymmetrical canopy clusters!
inline MeshData buildPineTree() {
    MeshData m;
    const Vec3 bark{0.31f, 0.19f, 0.11f};
    const Vec3 leafDark{0.09f, 0.29f, 0.12f};
    const Vec3 leafMid{0.13f, 0.38f, 0.16f};
    const Vec3 leafTop{0.18f, 0.46f, 0.20f};

    // Slightly curved 3-segment tapered trunk
    const Vec3 t0{ 0.00f, 0.0f,  0.00f};
    const Vec3 t1{ 0.14f, 1.5f,  0.06f};
    const Vec3 t2{ 0.24f, 3.0f, -0.05f};
    const Vec3 t3{ 0.12f, 4.4f, -0.10f};
    addTaperedSeg(m, t0, t1, 0.44f, 0.33f, 6, bark, 0.94f);
    addTaperedSeg(m, t1, t2, 0.33f, 0.24f, 6, bark, 0.94f);
    addTaperedSeg(m, t2, t3, 0.24f, 0.15f, 5, bark, 0.94f);

    // Asymmetrical layered canopy clusters (varied offsets & lean for organic silhouettes!)
    addConeAt(m, { 0.18f, 2.3f,  0.08f}, { 0.18f, 0.0f, -0.10f}, 3.6f, 2.55f, 7, leafDark, 0.92f);
    addConeAt(m, {-0.38f, 3.3f, -0.22f}, {-0.14f, 0.0f,  0.10f}, 2.9f, 1.85f, 6, leafDark * 1.12f, 0.92f);
    addConeAt(m, { 0.36f, 4.3f,  0.18f}, { 0.12f, 0.0f,  0.08f}, 3.1f, 1.95f, 7, leafMid, 0.92f);
    addConeAt(m, {-0.10f, 5.6f, -0.18f}, { 0.08f, 0.0f, -0.06f}, 2.8f, 1.48f, 6, leafMid * 1.10f, 0.92f);
    addConeAt(m, { 0.14f, 6.8f, -0.04f}, { 0.05f, 0.0f,  0.04f}, 2.5f, 1.02f, 6, leafTop, 0.91f);
    return m;
}

// Faceted low-poly boulder (sculpted octahedron-ring)
inline MeshData buildRock() {
    MeshData m;
    Vec3 col{0.34f, 0.25f, 0.20f}; // restrained muted sandstone/basalt reflectance
    constexpr int kSegs = 7;
    const float ringsY[3] = {-0.95f, 0.45f, 1.32f};
    const float ringsR[3] = {1.48f,  1.20f, 0.56f};
    Vec3 top{0.12f, 1.66f, -0.08f};
    Vec3 bot{0.0f, -1.25f, 0.0f};

    auto ringPt = [&](int r, int i) -> Vec3 {
        float a = (static_cast<float>(i % kSegs) / kSegs) * kTwoPi;
        float wobble = 0.84f + 0.32f * (0.5f + 0.5f * std::sin(a * 3.0f + r * 1.9f));
        float rad = ringsR[r] * wobble;
        return {std::cos(a) * rad, ringsY[r] + 0.12f * std::cos(a * 2.0f + r), std::sin(a) * rad};
    };

    for (int i = 0; i < kSegs; ++i) {
        float shade = 0.86f + 0.20f * std::sin(static_cast<float>(i) * 1.7f);
        Vec3 rc = col * shade;
        addTri(m, bot, ringPt(0, i), ringPt(0, i + 1), rc * 0.68f, 0.0f, 0.90f);
        addQuad(m, ringPt(0, i), ringPt(1, i), ringPt(1, i + 1), ringPt(0, i + 1), rc * 0.88f, 0.0f, 0.90f);
        addQuad(m, ringPt(1, i), ringPt(2, i), ringPt(2, i + 1), ringPt(1, i + 1), rc * 0.98f, 0.0f, 0.90f);
        addTri(m, ringPt(2, i), top, ringPt(2, i + 1), rc * 1.06f, 0.0f, 0.90f);
    }
    return m;
}

// Multi-tier stepped city building with deep foundation plinth, ground-floor awning,
// procedural GLSL facade window walls (emissive=0.28), hollow roof parapet & rooftop AC/water tank!
inline MeshData buildBuilding() {
    MeshData m;
    const Vec3 wall{0.42f, 0.40f, 0.38f};     // muted architectural concrete
    const Vec3 wallUpper{0.36f, 0.37f, 0.41f};// cooler restrained upper setback tier
    const Vec3 trim{0.19f, 0.20f, 0.23f};     // dark plinth, ledges & parapet
    const Vec3 awning{0.13f, 0.22f, 0.28f};   // recessed ground-floor storefront awning
    const Vec3 glassStore{0.08f, 0.13f, 0.19f};
    const Vec3 roof{0.14f, 0.15f, 0.18f};     // recessed tar roof (wet glints in rain!)
    const Vec3 tankCol{0.44f, 0.41f, 0.36f};  // rooftop water tank
    const Vec3 beacon{1.0f, 0.16f, 0.12f};    // red aviation rooftop beacon

    constexpr float kWallRough = 0.84f;
    constexpr float kRoofRough = 0.72f;
    constexpr float kWinEmiss  = 0.28f; // GLSL renders crisp tiled procedural window grids!

    // Deep foundation plinth (-6.0m .. +0.6m) anchors cleanly on steep canyon & alpine slopes!
    addBox(m, {0.0f, -2.7f, 0.0f}, {6.6f, 3.3f, 6.6f}, trim, 0.0f, kWallRough);

    // Tier 0: Ground-floor commercial podium + dark glazed lobby + wrap-around recessed awning!
    addBox(m, {0.0f, 2.3f, 0.0f}, {5.95f, 1.7f, 5.95f}, glassStore, 0.25f, 0.09f);
    addBox(m, {0.0f, 3.95f, 0.0f}, {6.75f, 0.22f, 6.75f}, awning, 0.0f, 0.48f); // projecting awning overhang!
    addBox(m, {0.0f, 4.30f, 0.0f}, {6.15f, 0.20f, 6.15f}, trim, 0.0f, kWallRough);

    // Tier 1: Mid-tower with clean facade quads tagged for GLSL procedural window grid!
    addBox(m, {0.0f, 8.6f, 0.0f}, {5.55f, 4.1f, 5.55f}, wall, kWinEmiss, kWallRough);
    addBox(m, {0.0f, 12.85f, 0.0f}, {5.85f, 0.28f, 5.85f}, trim, 0.0f, kWallRough);

    // Tier 2: Stepped upper setback penthouse tower (distinct silhouette, NOT a plain cube!)
    addBox(m, {-0.4f, 15.2f, 0.3f}, {4.35f, 2.15f, 4.35f}, wallUpper, kWinEmiss, kWallRough);

    // Recessed tar roof + hollow 4-sided parapet walls!
    addBox(m, {-0.4f, 17.35f, 0.3f}, {4.10f, 0.14f, 4.10f}, roof, 0.0f, kRoofRough);
    addBox(m, {-0.4f, 17.85f,  4.50f}, {4.65f, 0.48f, 0.24f}, trim, 0.0f, kWallRough); // parapet N
    addBox(m, {-0.4f, 17.85f, -3.90f}, {4.65f, 0.48f, 0.24f}, trim, 0.0f, kWallRough); // parapet S
    addBox(m, { 4.02f, 17.85f, 0.3f},  {0.24f, 0.48f, 4.35f}, trim, 0.0f, kWallRough); // parapet E
    addBox(m, {-4.82f, 17.85f, 0.3f},  {0.24f, 0.48f, 4.35f}, trim, 0.0f, kWallRough); // parapet W

    // Rooftop stair bulkhead, dual HVAC chiller units, twin antennas, elevated water tank on legs & aviation beacon!
    addBox(m, {-2.2f, 18.6f, -1.5f}, {1.35f, 1.15f, 1.35f}, trim * 1.15f, 0.0f, kWallRough);
    addBox(m, { 1.4f, 18.1f,  1.6f}, {1.10f, 0.62f, 0.85f}, {0.42f, 0.44f, 0.48f}, 0.0f, 0.50f); // AC unit 1
    addBox(m, {-1.1f, 17.9f,  2.2f}, {0.72f, 0.46f, 0.62f}, {0.36f, 0.38f, 0.42f}, 0.0f, 0.54f); // AC unit 2
    addTaperedSeg(m, {-2.5f, 19.7f, -1.8f}, {-2.5f, 23.6f, -1.8f}, 0.08f, 0.03f, 4, {0.58f, 0.60f, 0.64f}, 0.35f); // antenna mast
    addTaperedSeg(m, {-1.7f, 19.7f, -1.2f}, {-1.7f, 22.1f, -1.2f}, 0.06f, 0.025f, 4, {0.58f, 0.60f, 0.64f}, 0.35f);
    addStrut(m, { 1.6f, 17.5f, -1.8f}, { 1.6f, 18.8f, -1.8f}, 0.11f, trim, 0.0f, 0.55f);
    addStrut(m, { 2.4f, 17.5f, -1.0f}, { 2.4f, 18.8f, -1.0f}, 0.11f, trim, 0.0f, 0.55f);
    addTaperedSeg(m, {2.0f, 18.8f, -1.4f}, {2.0f, 20.5f, -1.4f}, 0.92f, 0.90f, 8, tankCol, 0.62f);
    addConeAt(m, {2.0f, 20.5f, -1.4f}, {0.0f, 0.0f, 0.0f}, 0.72f, 1.00f, 8, trim, 0.65f);
    addBox(m, {-2.5f, 23.7f, -1.8f}, {0.14f, 0.16f, 0.14f}, beacon, 0.95f, 0.15f);
    return m;
}

// Tapered streetlamp pole with concrete base collar, curved multi-segment arm & angled LED lamp head
inline MeshData buildStreetlamp() {
    MeshData m;
    const Vec3 pole{0.25f, 0.28f, 0.33f};
    const Vec3 base{0.44f, 0.44f, 0.46f};
    const Vec3 bulb{1.0f, 0.87f, 0.58f};
    addTaperedCylY(m, 0.0f, 0.62f, 0.24f, 0.18f, 6, base, 0.76f); // concrete footing
    addTaperedSeg(m, {0.0f, 0.60f, 0.0f}, {0.0f, 5.45f, 0.0f}, 0.145f, 0.095f, 6, pole, 0.34f);
    // Smoothly curved 3-segment cantilevered support arm!
    addTaperedSeg(m, {0.0f, 5.40f, 0.0f},  {0.0f, 6.45f, 0.34f}, 0.095f, 0.082f, 6, pole, 0.34f);
    addTaperedSeg(m, {0.0f, 6.42f, 0.32f}, {0.0f, 7.05f, 1.02f}, 0.082f, 0.068f, 6, pole, 0.34f);
    addTaperedSeg(m, {0.0f, 7.04f, 1.00f}, {0.0f, 7.12f, 1.68f}, 0.068f, 0.056f, 6, pole, 0.34f);
    // Angled cobra-head lamp housing + glowing warm LED panel
    addBox(m, {0.0f, 7.12f, 1.88f}, {0.24f, 0.095f, 0.40f}, pole * 0.85f, 0.0f, 0.28f);
    addBox(m, {0.0f, 7.19f, 1.80f}, {0.16f, 0.048f, 0.26f}, pole * 0.72f, 0.0f, 0.32f);
    addBox(m, {0.0f, 7.01f, 1.88f}, {0.19f, 0.032f, 0.32f}, bulb, 1.0f, 0.12f);
    return m;
}

// Truss-style highway overhead gantry with double-column braced stanchions, diagonal cross-bracing,
// framed green sign panels & overhead strip lights!
inline MeshData buildGantry() {
    MeshData m;
    const Vec3 steel{0.27f, 0.30f, 0.35f};
    const Vec3 sign{0.08f, 0.34f, 0.20f};
    const Vec3 frame{0.72f, 0.75f, 0.78f};
    const Vec3 lamp{1.0f, 0.93f, 0.72f};
    constexpr float kSpan = 12.2f;

    // Double-column steel stanchions with concrete base plates & cross-ties on both sides
    for (int side = -1; side <= 1; side += 2) {
        float x = static_cast<float>(side) * kSpan;
        addBox(m, {x, 0.35f, 0.0f}, {0.58f, 0.42f, 0.88f}, {0.42f, 0.43f, 0.46f}, 0.0f, 0.80f);
        addStrut(m, {x, 0.6f, -0.46f}, {x, 8.2f, -0.46f}, 0.14f, steel, 0.0f, 0.36f);
        addStrut(m, {x, 0.6f,  0.46f}, {x, 8.2f,  0.46f}, 0.14f, steel, 0.0f, 0.36f);
        for (int r = 0; r < 4; ++r) {
            float y0 = 1.0f + r * 1.75f;
            float y1 = y0 + 1.75f;
            addStrut(m, {x, y0, -0.46f}, {x, y1,  0.46f}, 0.055f, steel, 0.0f, 0.36f);
            addStrut(m, {x, y0,  0.46f}, {x, y0, -0.46f}, 0.055f, steel, 0.0f, 0.36f);
        }
    }

    // 4 horizontal main chords forming true 3D box-truss spanning across highway
    addStrut(m, {-kSpan, 8.15f, -0.46f}, {kSpan, 8.15f, -0.46f}, 0.12f, steel, 0.0f, 0.35f);
    addStrut(m, {-kSpan, 8.15f,  0.46f}, {kSpan, 8.15f,  0.46f}, 0.12f, steel, 0.0f, 0.35f);
    addStrut(m, {-kSpan, 7.15f, -0.46f}, {kSpan, 7.15f, -0.46f}, 0.12f, steel, 0.0f, 0.35f);
    addStrut(m, {-kSpan, 7.15f,  0.46f}, {kSpan, 7.15f,  0.46f}, 0.12f, steel, 0.0f, 0.35f);

    // Diagonal Warren cross-bracing struts along front & rear faces of truss!
    constexpr int kBays = 10;
    const float bayW = (kSpan * 2.0f) / kBays;
    for (int i = 0; i < kBays; ++i) {
        float x0 = -kSpan + i * bayW;
        float x1 = x0 + bayW;
        bool flip = (i % 2 == 1);
        float ya = flip ? 8.15f : 7.15f;
        float yb = flip ? 7.15f : 8.15f;
        addStrut(m, {x0, ya,  0.46f}, {x1, yb,  0.46f}, 0.055f, steel, 0.0f, 0.36f);
        addStrut(m, {x0, ya, -0.46f}, {x1, yb, -0.46f}, 0.055f, steel, 0.0f, 0.36f);
        addStrut(m, {x0, 7.15f, -0.46f}, {x0, 7.15f, 0.46f}, 0.05f, steel, 0.0f, 0.36f);
    }

    // Framed highway overhead sign panels (both directions) with crisp white lane legend & down arrows
    for (int side = -1; side <= 1; side += 2) {
        float sx = static_cast<float>(side) * 3.4f;
        for (int dir = -1; dir <= 1; dir += 2) {
            float df = static_cast<float>(dir);
            addBox(m, {sx, 7.62f, df * 0.56f}, {2.72f, 1.02f, 0.07f}, frame, 0.0f, 0.44f);
            addBox(m, {sx, 7.62f, df * 0.62f}, {2.56f, 0.88f, 0.04f}, sign,  0.0f, 0.52f);
            // White header text bars & vertical downward lane arrow
            addBox(m, {sx - 0.5f, 7.98f, df * 0.665f}, {1.25f, 0.11f, 0.015f}, frame, 0.14f, 0.42f);
            addBox(m, {sx + 0.2f, 7.66f, df * 0.665f}, {0.82f, 0.08f, 0.015f}, frame, 0.12f, 0.42f);
            addBox(m, {sx, 7.16f, df * 0.665f}, {0.10f, 0.22f, 0.015f}, frame, 0.18f, 0.38f);
            addTriOut(m, {sx - 0.26f, 7.18f, df * 0.68f}, {sx + 0.26f, 7.18f, df * 0.68f}, {sx, 6.92f, df * 0.68f},
                      {0.0f, 0.0f, df}, frame, 0.18f, 0.38f);
        }
        addBox(m, {sx, 6.96f,  0.0f},  {1.65f, 0.08f, 0.24f}, lamp,  1.0f, 0.12f);
    }
    return m;
}

// Roadside reflector bollard / delineator post placed tightly along both curbs for peripheral speed flow!
inline MeshData buildBollard() {
    MeshData m;
    addBox(m, {0.0f, 0.06f, 0.0f}, {0.11f, 0.06f, 0.11f}, {0.22f, 0.23f, 0.26f}, 0.0f, 0.82f); // base flange
    addBox(m, {0.0f, 0.46f, 0.0f}, {0.07f, 0.40f, 0.07f}, {0.88f, 0.89f, 0.91f}, 0.0f, 0.46f);
    addBox(m, {0.0f, 0.68f, 0.0f}, {0.082f, 0.09f, 0.082f}, {1.0f, 0.48f, 0.10f}, 1.0f, 0.12f); // amber reflector
    addBox(m, {0.0f, 0.88f, 0.0f}, {0.076f, 0.032f, 0.076f}, {0.18f, 0.19f, 0.22f}, 0.0f, 0.72f);
    return m;
}

// -----------------------------------------------------------------------------
// LARGER VEHICLE SCALE CONTRAST (SUV, CITY BUS & ARTICULATED / FLATBED TRUCK)
// -----------------------------------------------------------------------------

// 3 = Rugged Crossover / Full-Size SUV (tall stance, roof rails, wide twin lightbars)
inline MeshData buildTrafficSuv() {
    static constexpr VehicleRecipe kSuv = {
        {
            { 2.32f, 0.36f, 0.94f, 0.86f, 0.87f },
            { 1.56f, 0.34f, 1.08f, 0.96f, 0.94f },
            { 0.15f, 0.34f, 1.12f, 0.96f, 0.94f },
            {-1.48f, 0.34f, 1.12f, 0.96f, 0.94f },
            {-2.28f, 0.36f, 1.06f, 0.88f, 0.88f },
        },
        1.06f, 0.44f, -1.78f, -2.14f,
        1.08f, 1.84f, 0.88f, 0.78f,
        0.78f, 0.22f, 0.60f,
        0.94f, 0.28f, 0.075f, 0.56f,
        0.20f, false, 0.0f, 0.0f, 0.0f, 0.0f
    };
    MeshData m = buildVehicleFromRecipe(kSuv);
    // Silver roof rails & chunky lower skid cladding for unmistakable SUV silhouette
    const Vec3 rail{0.76f, 0.79f, 0.84f};
    const Vec3 clad{0.14f, 0.15f, 0.17f};
    addBox(m, { 0.68f, 1.89f, -0.70f}, {0.032f, 0.042f, 1.12f}, rail, 0.0f, 0.28f);
    addBox(m, {-0.68f, 1.89f, -0.70f}, {0.032f, 0.042f, 1.12f}, rail, 0.0f, 0.28f);
    addBox(m, {0.0f, 0.34f, 2.34f}, {0.58f, 0.08f, 0.05f}, clad, 0.0f, 0.72f);
    addBox(m, {0.0f, 0.34f, -2.30f}, {0.62f, 0.08f, 0.05f}, clad, 0.0f, 0.72f);
    return m;
}

// 4 = City Transit Bus (~10.6 m long x 3.1 m tall massive silhouette!)
inline MeshData buildTrafficBus() {
    MeshData m;
    const Vec3 paint{0.92f, 0.19f, 0.14f}; // replaced per-bus via uReplacePaint!
    const Vec3 skirt{0.13f, 0.14f, 0.17f};
    const Vec3 seam{0.05f, 0.055f, 0.065f};
    const Vec3 roof{0.62f, 0.64f, 0.67f};
    const Vec3 glass{0.06f, 0.11f, 0.18f};
    const Vec3 headL{1.0f, 0.95f, 0.82f};
    const Vec3 tailL{1.0f, 0.10f, 0.08f};
    const Vec3 dest{1.0f, 0.72f, 0.16f}; // glowing route header strip

    // Lower painted body hull & dark bumper skirt
    addBox(m, {0.0f, 0.88f, 0.0f}, {1.22f, 0.56f, 5.25f}, paint, 0.0f, 0.24f);
    addBox(m, {0.0f, 0.36f, 0.0f}, {1.24f, 0.14f, 5.30f}, skirt, 0.0f, 0.84f);
    // Dark wheel-arch cutout liners at front & rear axles
    for (int side = -1; side <= 1; side += 2) {
        float sx = static_cast<float>(side);
        for (int a = 0; a < 2; ++a) {
            float az = (a == 0) ? 3.25f : -3.25f;
            addBox(m, {sx * 1.18f, 0.54f, az}, {0.10f, 0.30f, 0.64f}, seam, 0.0f, 0.90f);
            addBox(m, {sx * 1.245f, 0.88f, az}, {0.025f, 0.065f, 0.66f}, skirt, 0.0f, 0.76f);
        }
        // Wing mirrors on bus front corners
        addStrut(m, {sx * 1.22f, 1.92f, 5.15f}, {sx * 1.38f, 1.88f, 5.42f}, 0.028f, skirt, 0.0f, 0.70f);
        addBox(m, {sx * 1.40f, 1.72f, 5.44f}, {0.045f, 0.20f, 0.09f}, skirt, 0.0f, 0.60f);
    }
    // Recessed dark tinted window bay core (~0.05m inset inside outer pillar frame!)
    addBox(m, {0.0f, 1.98f, 0.0f}, {1.14f, 0.56f, 5.14f}, glass, 0.0f, 0.05f);
    // Outer horizontal window sill & header rails framing recessed bays
    for (int side = -1; side <= 1; side += 2) {
        float sx = static_cast<float>(side);
        addBox(m, {sx * 1.20f, 1.42f, 0.0f}, {0.045f, 0.06f, 5.20f}, skirt, 0.0f, 0.68f);
        addBox(m, {sx * 1.20f, 2.54f, 0.0f}, {0.045f, 0.06f, 5.20f}, skirt, 0.0f, 0.68f);
        // Vertical matte-black mullion pillars creating deep recessed side window bays
        for (int i = -4; i <= 4; ++i) {
            float pz = static_cast<float>(i) * 1.12f;
            addBox(m, {sx * 1.20f, 1.98f, pz}, {0.042f, 0.59f, 0.085f}, skirt, 0.0f, 0.70f);
        }
    }
    // Front & rear dark window pillars + projecting windshield visor overhang
    addBox(m, { 1.16f, 1.98f, 5.18f}, {0.07f, 0.59f, 0.08f}, skirt, 0.0f, 0.70f);
    addBox(m, {-1.16f, 1.98f, 5.18f}, {0.07f, 0.59f, 0.08f}, skirt, 0.0f, 0.70f);
    addBox(m, {0.0f, 2.50f, 5.30f}, {1.22f, 0.07f, 0.16f}, skirt, 0.0f, 0.64f); // front sun visor
    // Roof cap & dual HVAC pods (~3.10 m peak height!)
    addBox(m, {0.0f, 2.74f, 0.0f}, {1.21f, 0.22f, 5.22f}, roof, 0.0f, 0.42f);
    addBox(m, {0.0f, 3.04f,  1.6f}, {0.68f, 0.14f, 1.10f}, roof * 0.86f, 0.0f, 0.52f);
    addBox(m, {0.0f, 3.04f, -1.7f}, {0.68f, 0.14f, 1.10f}, roof * 0.86f, 0.0f, 0.52f);
    // Destination header sign, headlights & crisp tall vertical rear brake-light columns
    addBox(m, {0.0f, 2.66f, 5.24f}, {0.76f, 0.12f, 0.045f}, dest, 0.90f, 0.12f);
    addBox(m, { 0.88f, 0.68f, 5.28f}, {0.22f, 0.10f, 0.04f}, headL, 1.0f, 0.08f);
    addBox(m, {-0.88f, 0.68f, 5.28f}, {0.22f, 0.10f, 0.04f}, headL, 1.0f, 0.08f);
    // Tall framed rear vertical LED brake-light columns flanking rear engine/glass panel
    addBox(m, { 1.08f, 1.12f, -5.27f}, {0.11f, 0.64f, 0.04f}, seam, 0.0f, 0.80f);
    addBox(m, {-1.08f, 1.12f, -5.27f}, {0.11f, 0.64f, 0.04f}, seam, 0.0f, 0.80f);
    addBox(m, { 1.08f, 1.12f, -5.30f}, {0.075f, 0.58f, 0.03f}, tailL, 0.62f, 0.10f);
    addBox(m, {-1.08f, 1.12f, -5.30f}, {0.075f, 0.58f, 0.03f}, tailL, 0.62f, 0.10f);
    addBox(m, {0.0f, 2.74f, -5.27f}, {0.58f, 0.065f, 0.04f}, tailL, 0.56f, 0.12f); // high stop bar
    return m;
}

// 5 = Articulated / Flatbed Semi Truck (~12.4 m long x 3.45 m cab/cargo peak!)
inline MeshData buildTrafficTruck() {
    MeshData m;
    const Vec3 paint{0.92f, 0.19f, 0.14f}; // tractor cab paint (replaced per-vehicle via uReplacePaint!)
    const Vec3 steel{0.18f, 0.20f, 0.24f};
    const Vec3 seam{0.05f, 0.055f, 0.065f};
    const Vec3 deck{0.28f, 0.22f, 0.17f};
    const Vec3 crateA{0.52f, 0.39f, 0.23f};
    const Vec3 crateB{0.18f, 0.31f, 0.44f};
    const Vec3 chrome{0.76f, 0.79f, 0.84f};
    const Vec3 glass{0.06f, 0.11f, 0.18f};
    const Vec3 headL{1.0f, 0.95f, 0.82f};
    const Vec3 tailL{1.0f, 0.10f, 0.08f};

    // Heavy twin-rail chassis spine running full 12.2 m length
    addBox(m, {0.0f, 0.62f, -0.10f}, {0.98f, 0.18f, 6.00f}, steel, 0.0f, 0.78f);
    // Tall semi tractor cab at front (z = +2.9..+6.0 m) + sloped aero sleeper roof fairing!
    addBox(m, {0.0f, 1.56f, 4.45f}, {1.20f, 0.88f, 1.55f}, paint, 0.0f, 0.22f);
    addQuadOut(m, {-1.16f, 2.42f, 5.75f}, { 1.16f, 2.42f, 5.75f}, { 1.12f, 3.30f, 4.82f}, {-1.12f, 3.30f, 4.82f}, {0, 0.7f, 0.7f}, paint, 0.0f, 0.22f);
    addBox(m, {0.0f, 2.86f, 3.88f}, {1.12f, 0.44f, 0.94f}, paint, 0.0f, 0.22f);
    // Recessed cab windshield + front sun visor overhang + recessed side door windows
    addBox(m, {0.0f, 2.02f, 5.93f}, {1.06f, 0.36f, 0.07f}, seam, 0.0f, 0.82f);
    addBox(m, {0.0f, 2.02f, 5.96f}, {1.00f, 0.31f, 0.04f}, glass, 0.0f, 0.05f);
    addBox(m, {0.0f, 2.40f, 6.08f}, {1.18f, 0.065f, 0.16f}, steel, 0.0f, 0.62f); // sun visor
    for (int side = -1; side <= 1; side += 2) {
        float sx = static_cast<float>(side);
        addBox(m, {sx * 1.19f, 2.00f, 4.88f}, {0.03f, 0.34f, 0.62f}, glass, 0.0f, 0.05f);
        // Wheel-arch cutout liners for tractor & tandem trailer axles
        for (int a = 0; a < 3; ++a) {
            float az = (a == 0) ? 4.45f : ((a == 1) ? -0.45f : -4.65f);
            addBox(m, {sx * 1.14f, 0.56f, az}, {0.10f, 0.30f, 0.62f}, seam, 0.0f, 0.90f);
        }
        // Wing mirrors flanking cab
        addStrut(m, {sx * 1.20f, 2.04f, 5.42f}, {sx * 1.38f, 2.04f, 5.42f}, 0.028f, steel, 0.0f, 0.65f);
        addBox(m, {sx * 1.40f, 1.92f, 5.42f}, {0.045f, 0.24f, 0.08f}, steel, 0.0f, 0.60f);
    }
    addBox(m, {0.0f, 1.18f, 6.01f}, {0.58f, 0.42f, 0.05f}, chrome, 0.0f, 0.14f); // chrome radiator grille
    addBox(m, { 0.88f, 0.78f, 6.02f}, {0.22f, 0.11f, 0.05f}, headL, 1.0f, 0.08f);
    addBox(m, {-0.88f, 0.78f, 6.02f}, {0.22f, 0.11f, 0.05f}, headL, 1.0f, 0.08f);
    // FIXED: Twin vertical chrome exhaust stacks cleanly mounted behind tractor cab (not at x=0,z=0!)
    addTaperedSeg(m, { 1.24f, 1.05f, 2.86f}, { 1.24f, 3.32f, 2.86f}, 0.072f, 0.068f, 6, chrome, 0.16f);
    addTaperedSeg(m, {-1.24f, 1.05f, 2.86f}, {-1.24f, 3.32f, 2.86f}, 0.072f, 0.068f, 6, chrome, 0.16f);
    // Flatbed timber/steel trailer deck + strapped industrial cargo crates
    addBox(m, {0.0f, 0.90f, -2.05f}, {1.26f, 0.14f, 4.08f}, deck, 0.0f, 0.86f);
    addBox(m, {0.0f, 1.72f, -0.35f}, {1.12f, 0.70f, 1.48f}, crateA, 0.0f, 0.74f);
    addBox(m, {0.0f, 1.88f, -3.55f}, {1.16f, 0.86f, 1.85f}, crateB, 0.0f, 0.56f);
    addBox(m, {0.0f, 1.88f, -3.00f}, {1.19f, 0.88f, 0.06f}, steel, 0.0f, 0.65f);
    addBox(m, {0.0f, 1.88f, -4.15f}, {1.19f, 0.88f, 0.06f}, steel, 0.0f, 0.65f);
    // Wide rear flatbed bumper bar with crisp vertical & center brake-light clusters
    addBox(m, { 1.06f, 0.96f, -6.14f}, {0.10f, 0.38f, 0.045f}, seam, 0.0f, 0.80f);
    addBox(m, {-1.06f, 0.96f, -6.14f}, {0.10f, 0.38f, 0.045f}, seam, 0.0f, 0.80f);
    addBox(m, { 1.06f, 0.96f, -6.17f}, {0.075f, 0.33f, 0.03f}, tailL, 0.62f, 0.10f);
    addBox(m, {-1.06f, 0.96f, -6.17f}, {0.075f, 0.33f, 0.03f}, tailL, 0.62f, 0.10f);
    addBox(m, { 0.00f, 0.74f, -6.17f}, {0.28f, 0.065f, 0.035f}, tailL, 0.56f, 0.12f);
    return m;
}

// -----------------------------------------------------------------------------
// HUGE WORLD SCALE LANDMARKS (SUSPENSION BRIDGE, TUNNEL ARCH & SKYLINE CLUSTER)
// -----------------------------------------------------------------------------

// Monumental twin-pylon suspension bridge tower (~44 m tall) with crossbeams & hanging catenary cables!
inline MeshData buildBridgeTower() {
    MeshData m;
    const Vec3 steel{0.72f, 0.23f, 0.16f}; // Golden-Gate / Industrial vermilion steel!
    const Vec3 concrete{0.44f, 0.46f, 0.50f};
    const Vec3 cable{0.26f, 0.29f, 0.34f};
    const Vec3 beacon{1.0f, 0.24f, 0.18f};
    constexpr float kLegX = 12.6f;

    for (int side = -1; side <= 1; side += 2) {
        float x = static_cast<float>(side) * kLegX;
        // Concrete pier footing
        addBox(m, {x, -4.0f, 0.0f}, {2.4f, 5.2f, 3.2f}, concrete, 0.0f, 0.86f);
        // Tapered soaring pylon legs
        addTaperedSeg(m, {x, 1.0f, 0.0f}, {x * 0.90f, 43.0f, 0.0f}, 1.55f, 0.92f, 4, steel, 0.40f);
        // Aviation warning beacons on pylon peaks
        addBox(m, {x * 0.90f, 43.8f, 0.0f}, {0.42f, 0.42f, 0.42f}, beacon, 1.0f, 0.12f);

        // Sweeping catenary main cables draping smoothly from tower saddle down toward deck/anchors
        Vec3 prevF{x * 0.90f, 41.2f, 0.0f};
        Vec3 prevB = prevF;
        for (int k = 1; k <= 6; ++k) {
            float t = static_cast<float>(k) / 6.0f;
            float zOff = t * 72.0f;
            // Realistic hanging catenary sag curve (concave UP — sags steep near tower, flattens toward mid-span!)
            float inv = 1.0f - t;
            float y = 7.8f + (inv * inv) * 33.4f;
            Vec3 curF{x * lerpf(0.90f, 0.96f, t), y,  zOff};
            Vec3 curB{x * lerpf(0.90f, 0.96f, t), y, -zOff};
            addStrut(m, prevF, curF, 0.22f, cable, 0.0f, 0.35f);
            addStrut(m, prevB, curB, 0.22f, cable, 0.0f, 0.35f);
            // Vertical suspender hanger cables every segment down to deck barrier
            if (k < 6) {
                addStrut(m, curF, {curF.x, 0.2f, curF.z}, 0.07f, cable, 0.0f, 0.45f);
                addStrut(m, curB, {curB.x, 0.2f, curB.z}, 0.07f, cable, 0.0f, 0.45f);
            } else {
                // Concrete anchor pedestal where cables meet deck level
                addBox(m, {curF.x, 3.8f,  zOff}, {1.2f, 4.4f, 1.8f}, concrete, 0.0f, 0.85f);
                addBox(m, {curB.x, 3.8f, -zOff}, {1.2f, 4.4f, 1.8f}, concrete, 0.0f, 0.85f);
            }
            prevF = curF;
            prevB = curB;
        }
    }
    // High structural cross-portal beams tying both pylons cleanly above highway
    addBox(m, {0.0f, 14.5f, 0.0f}, {kLegX * 0.96f, 1.35f, 1.25f}, steel, 0.0f, 0.40f);
    addBox(m, {0.0f, 28.0f, 0.0f}, {kLegX * 0.93f, 1.15f, 1.10f}, steel, 0.0f, 0.40f);
    addBox(m, {0.0f, 40.5f, 0.0f}, {kLegX * 0.90f, 1.30f, 1.18f}, steel, 0.0f, 0.40f);
    return m;
}

// Overhead concrete highway tunnel segment (15 m long x 20 m wide) with recessed warm ceiling LED strips!
inline MeshData buildTunnelArch() {
    MeshData m;
    const Vec3 wall{0.34f, 0.36f, 0.40f};
    const Vec3 roof{0.25f, 0.27f, 0.31f};
    const Vec3 portal{0.48f, 0.50f, 0.54f};
    const Vec3 strip{1.0f, 0.84f, 0.52f};
    constexpr float kHalfW = 10.6f;
    constexpr float kHalfL = 7.6f;
    constexpr float kWallH = 7.4f;

    // Thick side walls anchored below ditch level
    addBox(m, {-kHalfW, kWallH * 0.5f - 1.0f, 0.0f}, {0.95f, kWallH * 0.5f + 1.0f, kHalfL}, wall, 0.0f, 0.86f);
    addBox(m, { kHalfW, kWallH * 0.5f - 1.0f, 0.0f}, {0.95f, kWallH * 0.5f + 1.0f, kHalfL}, wall, 0.0f, 0.86f);
    // Haunched upper roof deck + outer earth/concrete cap
    addBox(m, {0.0f, kWallH + 0.65f, 0.0f}, {kHalfW + 1.2f, 0.95f, kHalfL}, roof, 0.0f, 0.88f);
    addBox(m, {-kHalfW + 1.2f, kWallH - 0.5f, 0.0f}, {1.6f, 0.6f, kHalfL}, portal, 0.0f, 0.82f);
    addBox(m, { kHalfW - 1.2f, kWallH - 0.5f, 0.0f}, {1.6f, 0.6f, kHalfL}, portal, 0.0f, 0.82f);
    // Recessed glowing ceiling light strips + amber safety wall reflectors
    addBox(m, {-4.2f, kWallH - 0.35f, 0.0f}, {0.42f, 0.08f, 4.6f}, strip, 1.0f, 0.10f);
    addBox(m, { 4.2f, kWallH - 0.35f, 0.0f}, {0.42f, 0.08f, 4.6f}, strip, 1.0f, 0.10f);
    addBox(m, {-kHalfW + 1.02f, 1.65f, 0.0f}, {0.08f, 0.16f, 1.2f}, strip, 0.85f, 0.15f);
    addBox(m, { kHalfW - 1.02f, 1.65f, 0.0f}, {0.08f, 0.16f, 1.2f}, strip, 0.85f, 0.15f);
    return m;
}

// Distant multi-tower skyscraper cluster (~60..135 m tall) for sweeping parallax skyline depth!
inline MeshData buildSkylineCluster() {
    MeshData m;
    const Vec3 winBody{0.34f, 0.38f, 0.46f};
    const Vec3 spire{0.68f, 0.72f, 0.78f};
    const Vec3 beacon{1.0f, 0.25f, 0.28f};
    struct Tower { float x, z, hw, hd, h; };
    static constexpr Tower kTowers[5] = {
        {   0.0f,   0.0f, 11.5f, 11.5f, 128.0f }, // central supertall spire
        { -24.0f,  10.0f,  9.5f,  9.5f,  88.0f },
        {  22.0f,  -8.0f, 10.0f,  9.0f,  98.0f },
        { -14.0f, -24.0f,  8.5f,  8.5f,  68.0f },
        {  28.0f,  18.0f,  9.0f,  9.0f,  74.0f },
    };
    for (const auto& t : kTowers) {
        addBox(m, {t.x, t.h * 0.5f, t.z}, {t.hw, t.h * 0.5f, t.hd}, winBody, 0.26f, 0.22f);
        addBox(m, {t.x, t.h + 4.0f, t.z}, {t.hw * 0.65f, 4.0f, t.hd * 0.65f}, winBody * 0.90f, 0.26f, 0.24f);
        if (t.h > 110.0f) {
            addTaperedCylY(m, t.x, t.h + 26.0f, 1.1f, 0.2f, 4, spire, 0.25f);
            addBox(m, {t.x, t.h + 26.5f, t.z}, {0.9f, 0.9f, 0.9f}, beacon, 1.0f, 0.12f);
        }
    }
    return m;
}

// Roadside glowing radar speed-trap gate flanking straightaways!
inline MeshData buildSpeedTrapGate() {
    MeshData m;
    const Vec3 steel{0.24f, 0.27f, 0.32f};
    const Vec3 glow{0.16f, 0.92f, 1.0f};
    const Vec3 amber{1.0f, 0.62f, 0.14f};
    constexpr float kX = 9.4f;
    for (int side = -1; side <= 1; side += 2) {
        float x = static_cast<float>(side) * kX;
        addBox(m, {x, 0.45f, 0.0f}, {0.42f, 0.55f, 0.42f}, {0.42f, 0.44f, 0.48f}, 0.0f, 0.80f);
        addTaperedSeg(m, {x, 0.9f, 0.0f}, {x * 0.96f, 6.2f, 0.0f}, 0.16f, 0.12f, 6, steel, 0.38f);
        // Side camera radar pod facing traffic
        addBox(m, {x * 0.96f - side * 0.42f, 5.2f, 0.18f}, {0.36f, 0.24f, 0.32f}, steel, 0.0f, 0.40f);
        addBox(m, {x * 0.96f - side * 0.42f, 5.2f, 0.36f}, {0.22f, 0.12f, 0.04f}, glow, 1.0f, 0.08f);
    }
    // Overhead sensor beam bar with dual glowing speed radar strips
    addStrut(m, {-kX * 0.96f, 6.15f, 0.0f}, {kX * 0.96f, 6.15f, 0.0f}, 0.16f, steel, 0.0f, 0.36f);
    addBox(m, {-2.4f, 5.95f, 0.18f}, {1.6f, 0.12f, 0.06f}, glow, 1.0f, 0.08f);
    addBox(m, { 2.4f, 5.95f, 0.18f}, {1.6f, 0.12f, 0.06f}, amber, 1.0f, 0.08f);
    addBox(m, {-2.4f, 5.95f, -0.18f}, {1.6f, 0.12f, 0.06f}, glow, 1.0f, 0.08f);
    addBox(m, { 2.4f, 5.95f, -0.18f}, {1.6f, 0.12f, 0.06f}, amber, 1.0f, 0.08f);
    return m;
}

// Compact roof-mounted pursuit interceptor light bar (left red, right blue emissive markers!)
inline MeshData buildInterceptorLightBar() {
    MeshData m;
    const Vec3 dark{0.10f, 0.11f, 0.13f};
    const Vec3 red{1.0f, 0.12f, 0.14f};
    const Vec3 blue{0.12f, 0.48f, 1.0f};
    addBox(m, {0.0f, 0.0f, 0.0f}, {0.58f, 0.04f, 0.13f}, dark, 0.0f, 0.40f);
    addBox(m, {-0.34f, 0.055f, 0.0f}, {0.22f, 0.055f, 0.10f}, red,  0.62f, 0.08f);
    addBox(m, { 0.34f, 0.055f, 0.0f}, {0.22f, 0.055f, 0.10f}, blue, 0.64f, 0.08f);
    return m;
}

} // namespace orr::meshgen
