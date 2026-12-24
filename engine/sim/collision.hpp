#pragma once

#include "engine/core/math.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

namespace orr::sim {

enum class ColliderKind : uint8_t {
    Vehicle   = 0,
    Guardrail = 1,
    Bollard   = 2,
    Pole      = 3,
    Rock      = 4,
    Bridge    = 5,
    Building  = 6,
    Gantry    = 7,
};

struct ObbCollider {
    float x = 0.0f;
    float z = 0.0f;
    float yBot = 0.0f;
    float yTop = 2.0f;
    float yaw = 0.0f;      // forward = (sin(yaw), 0, cos(yaw))
    float halfW = 0.9f;    // local X half-width
    float halfL = 2.0f;    // local Z half-length
    float mass = 1.2f;     // 0.0f = infinite static mass
    ColliderKind kind = ColliderKind::Vehicle;
    int16_t entityIdx = -1;
};

struct SatResult {
    bool hit = false;
    float nx = 0.0f;       // unit MTV normal pointing from B -> A (pushes A out of B)
    float nz = 0.0f;
    float depth = 0.0f;    // penetration depth (> 0 when overlapping)
    float cx = 0.0f;       // approximate world contact point X
    float cz = 0.0f;       // approximate world contact point Z
};

// Exact 4-axis 2D Oriented Bounding Box Separating Axis Theorem (SAT) + MTV!
// Zero allocations, branch-light, exact dimensions match procedural meshes.
inline SatResult testObbSat(const ObbCollider& a, const ObbCollider& b) {
    SatResult res;
    // Fast vertical band overlap & bounding-circle early reject
    if (a.yTop <= b.yBot || b.yTop <= a.yBot) return res;
    const float dx = a.x - b.x;
    const float dz = a.z - b.z;
    const float rA = a.halfW + a.halfL;
    const float rB = b.halfW + b.halfL;
    const float maxR = rA + rB;
    if (dx * dx + dz * dz > maxR * maxR) return res;

    const float sa = std::sin(a.yaw), ca = std::cos(a.yaw);
    const float sb = std::sin(b.yaw), cb = std::cos(b.yaw);

    // Local axes (right = (cos, -sin), fwd = (sin, cos))
    const float axX[4] = { ca, sa, cb, sb };
    const float axZ[4] = { -sa, ca, -sb, cb };

    float minOverlap = 1e9f;
    float bestNx = 1.0f;
    float bestNz = 0.0f;

    for (int i = 0; i < 4; ++i) {
        const float lx = axX[i];
        const float lz = axZ[i];

        // Projected half-extents of A and B onto candidate axis
        const float pA = std::fabs(lx * ca - lz * sa) * a.halfW + std::fabs(lx * sa + lz * ca) * a.halfL;
        const float pB = std::fabs(lx * cb - lz * sb) * b.halfW + std::fabs(lx * sb + lz * cb) * b.halfL;
        const float dist = dx * lx + dz * lz;
        const float overlap = (pA + pB) - std::fabs(dist);
        if (overlap <= 0.0f) return res; // separating axis found!

        if (overlap < minOverlap) {
            minOverlap = overlap;
            const float sgn = (dist >= 0.0f) ? 1.0f : -1.0f;
            bestNx = lx * sgn;
            bestNz = lz * sgn;
        }
    }

    res.hit = true;
    res.nx = bestNx;
    res.nz = bestNz;
    res.depth = minOverlap;

    // Approximate contact point midway across overlapping faces along MTV axis
    const float pA = std::fabs(bestNx * ca - bestNz * sa) * a.halfW + std::fabs(bestNx * sa + bestNz * ca) * a.halfL;
    const float pB = std::fabs(bestNx * cb - bestNz * sb) * b.halfW + std::fabs(bestNx * sb + bestNz * cb) * b.halfL;
    const float cAx = a.x - bestNx * pA;
    const float cAz = a.z - bestNz * pA;
    const float cBx = b.x + bestNx * pB;
    const float cBz = b.z + bestNz * pB;
    res.cx = 0.5f * (cAx + cBx);
    res.cz = 0.5f * (cAz + cBz);
    return res;
}

// Lightweight fixed-size static environment collider registry (ZERO heap allocations!).
struct StaticColliderRegistry {
    static constexpr size_t kMaxStatic = 320;
    std::array<ObbCollider, kMaxStatic> items{};
    size_t count = 0;

    void clear() { count = 0; }

    void push(const ObbCollider& c) {
        if (count < kMaxStatic) {
            items[count++] = c;
        }
    }

    void pushCylinder(float x, float z, float yBot, float yTop, float radius, ColliderKind kind) {
        if (count < kMaxStatic) {
            ObbCollider c;
            c.x = x;
            c.z = z;
            c.yBot = yBot;
            c.yTop = yTop;
            c.yaw = 0.0f;
            c.halfW = radius;
            c.halfL = radius;
            c.mass = 0.0f; // infinite static mass
            c.kind = kind;
            c.entityIdx = -1;
            items[count++] = c;
        }
    }
};

// Impulse & rotational torque result for a collision pair
struct ImpulseResult {
    float normalImpulse = 0.0f;
    float closingSpeed = 0.0f;
    float tangentSpeed = 0.0f;
    float dvAx = 0.0f, dvAz = 0.0f;
    float dvBx = 0.0f, dvBz = 0.0f;
    float dYawA = 0.0f; // rad/s torque impulse on A
    float dYawB = 0.0f; // rad/s torque impulse on B
};

// Conservation-of-momentum linear impulse + tangential friction + contact-offset yaw torque!
// invMass == 0 represents infinite-mass static props (buildings, bridge piers, boulders, walls).
inline ImpulseResult computeMomentumImpulse(
    const SatResult& sat,
    float ax, float az, float avx, float avz, float invMassA, float invInertiaA,
    float bx, float bz, float bvx, float bvz, float invMassB, float invInertiaB,
    float restitution = 0.34f, float friction = 0.16f) {
    ImpulseResult out;
    const float invSum = invMassA + invMassB;
    if (invSum <= 0.0f) return out;

    const float rvx = avx - bvx;
    const float rvz = avz - bvz;
    const float vn = rvx * sat.nx + rvz * sat.nz;
    out.closingSpeed = -vn;

    const float tx = -sat.nz;
    const float tz = sat.nx;
    const float vt = rvx * tx + rvz * tz;
    out.tangentSpeed = std::fabs(vt);

    if (vn >= 0.0f) return out;

    // Contact lever arms relative to center of mass (drives PIT-maneuver spinouts!)
    const float rAx = sat.cx - ax, rAz = sat.cz - az;
    const float rBx = sat.cx - bx, rBz = sat.cz - bz;
    const float rnA = rAx * sat.nz - rAz * sat.nx; // 2D cross(rA, n)
    const float rnB = rBx * sat.nz - rBz * sat.nx;

    const float denom = invSum + rnA * rnA * invInertiaA + rnB * rnB * invInertiaB;
    const float j = -(1.0f + restitution) * vn / std::max(denom, 0.001f);
    out.normalImpulse = j;

    out.dvAx =  sat.nx * (j * invMassA);
    out.dvAz =  sat.nz * (j * invMassA);
    out.dvBx = -sat.nx * (j * invMassB);
    out.dvBz = -sat.nz * (j * invMassB);

    // Rotational torque from off-center corner / rear-quarter hits
    out.dYawA =  rnA * j * invInertiaA;
    out.dYawB = -rnB * j * invInertiaB;

    // Coulombs tangential scraping friction
    if (out.tangentSpeed > 0.25f) {
        const float jtMax = j * friction;
        const float jt = clampf(-vt / invSum, -jtMax, jtMax);
        out.dvAx += tx * (jt * invMassA);
        out.dvAz += tz * (jt * invMassA);
        out.dvBx -= tx * (jt * invMassB);
        out.dvBz -= tz * (jt * invMassB);
    }
    return out;
}

} // namespace orr::sim
