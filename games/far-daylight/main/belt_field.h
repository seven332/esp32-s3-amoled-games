#pragma once

#include "survey.h"
#include <algorithm>
#include <cmath>
#include <cstdint>

namespace far_daylight {

// Reusable pure Layer 3 deterministic asteroid/debris belt spatial field.
// Shared between Survey close-range flight deflection, space_belt.cpp 3D fragment &
// distant cluster marker rendering, host tests, and future tidal debris rings (#52).
struct BeltFragment {
    Vec beltLocalPos{};
    float radius = 0.0f;
    float boundRadius = 0.0f;
    float scaleX = 1.0f;
    float scaleY = 1.0f;
    float scaleZ = 1.0f;
    float tumbleRate = 0.12f;
    float tumblePhase = 0.0f;
    std::uint32_t seed = 0;
    bool icy = false;
};

namespace belt_detail {

inline int beltFloorInt(float x)
{
    const int i = static_cast<int>(x);
    return i - (x < static_cast<float>(i) ? 1 : 0);
}

inline int beltCeilInt(float x)
{
    const int i = static_cast<int>(x);
    return i + (x > static_cast<float>(i) ? 1 : 0);
}

inline float beltSmooth01(float t)
{
    const float c = std::clamp(t, 0.0f, 1.0f);
    return c * c * (3.0f - 2.0f * c);
}

inline float beltUnitFromBits(std::uint64_t& h)
{
    h = splitMix64(h);
    return static_cast<float>(h >> 40) * (1.0f / 16777216.0f);
}

} // namespace belt_detail

inline Vec worldOffsetToBeltLocal(const Belt& belt, Vec relFromCenter)
{
    return {
        dot(relFromCenter, belt.curRight),
        dot(relFromCenter, belt.curForward),
        dot(relFromCenter, belt.planeNormal),
    };
}

inline Vec beltLocalToWorldOffset(const Belt& belt, Vec local)
{
    return belt.curRight * local.x + belt.curForward * local.y + belt.planeNormal * local.z;
}

inline float beltLocalClearance(const Belt& belt, Vec local)
{
    const float rho = std::sqrt(local.x * local.x + local.y * local.y);
    float dr = 0.0f;
    if (rho < belt.innerRadius) dr = belt.innerRadius - rho;
    else if (rho > belt.outerRadius) dr = rho - belt.outerRadius;
    const float dz = std::max(0.0f, std::abs(local.z) - belt.halfThickness);
    return std::sqrt(dr * dr + dz * dz);
}

struct BeltClumpBasis {
    float c1 = 1.0f;
    float s1 = 0.0f;
    float c2 = 1.0f;
    float s2 = 0.0f;
};

inline BeltClumpBasis makeBeltClumpBasis(std::uint32_t beltSeed)
{
    std::uint64_t h = splitMix64(static_cast<std::uint64_t>(beltSeed) ^ 0x243f6a8885a308d3ull);
    const float a1 = belt_detail::beltUnitFromBits(h) * 6.2831853f;
    const float a2 = belt_detail::beltUnitFromBits(h) * 6.2831853f;
    return {std::cos(a1), std::sin(a1), std::cos(a2), std::sin(a2)};
}

// Trig-free azimuthal clumping & broken-arc modulation in [0, ~1.42].
// Low clumpStrength (0) gives uniform belts; mid values (0.45..0.78) yield sparse clusters and
// dense route-marker arcs; high values (>0.85) carve clean tidal arcs for #52 white dwarf rings.
inline float beltClumpFactor(const BeltClumpBasis& basis, float clumpStrength, float ux, float uy)
{
    const float k = std::clamp(clumpStrength, 0.0f, 1.0f);
    if (k <= 1e-4f) return 1.0f;

    const float p1 = ux * basis.c1 + uy * basis.s1;
    const float p2 = ux * basis.c2 + uy * basis.s2;
    const float h2 = 2.0f * p1 * p1 - 1.0f;                     // 2-lobe cluster harmonic
    const float h3 = p2 * (4.0f * p2 * p2 - 3.0f);              // 3-lobe asymmetric knots
    const float h4 = 2.0f * h2 * h2 - 1.0f;                     // 4-lobe finer sub-clusters
    const float wave = 0.48f * h2 + 0.34f * h3 + 0.18f * h4;    // [-1, +1]

    if (k > 0.85f) {
        // Broken tidal-arc mode: smooth zero gaps between dense arcs.
        const float gapFloor = (k - 0.85f) * 3.5f - 0.20f;
        return 1.38f * belt_detail::beltSmooth01((wave - gapFloor) / std::max(0.18f, 0.90f - gapFloor));
    }
    const float modulated = 0.78f + k * (0.68f * wave);
    return std::clamp(modulated, 0.14f, 1.42f);
}

inline float beltClumpFactor(std::uint32_t beltSeed, float clumpStrength, float ux, float uy)
{
    if (clumpStrength <= 1e-4f) return 1.0f;
    return beltClumpFactor(makeBeltClumpBasis(beltSeed), clumpStrength, ux, uy);
}

inline float beltEnvelope(const Belt& belt, float rho, float absZ)
{
    if (rho <= belt.innerRadius || rho >= belt.outerRadius || absZ >= belt.halfThickness) return 0.0f;
    const float spanR = std::max(1.0f, belt.outerRadius - belt.innerRadius);
    const float edgeR = spanR * 0.14f;
    const float rFade = belt_detail::beltSmooth01((rho - belt.innerRadius) / edgeR) *
                        belt_detail::beltSmooth01((belt.outerRadius - rho) / edgeR);
    const float zEdge = std::max(1.0f, belt.halfThickness * 0.28f);
    const float zFade = belt_detail::beltSmooth01((belt.halfThickness - absZ) / zEdge);
    return rFade * zFade;
}

// Deterministic, approach-order-independent cell fragment generator.
// Guarantees at most one fragment per cell in [0.22, 0.78] * cellSize with boundRadius < 0.205 * cellSize,
// ensuring adjacent-cell fragments never interpenetrate for any belt.cellSize > 0.
inline bool evalBeltCellFragment(const Belt& belt, int cx, int cy, int cz, BeltFragment& out,
                                 const BeltClumpBasis* clumpBasis = nullptr)
{
    const float cs = belt.cellSize;
    if (cs <= 1.0f || belt.outerRadius <= belt.innerRadius || belt.halfThickness <= 0.0f) return false;

    const float x0 = static_cast<float>(cx) * cs;
    const float y0 = static_cast<float>(cy) * cs;
    const float z0 = static_cast<float>(cz) * cs;
    const float mz = z0 + 0.5f * cs;
    if (std::abs(mz) > belt.halfThickness + 0.5f * cs) return false;

    const float mx = x0 + 0.5f * cs;
    const float my = y0 + 0.5f * cs;
    const float rCenterSq = mx * mx + my * my;
    const float halfDiag = 0.71f * cs;
    const float minR = std::max(0.0f, belt.innerRadius - halfDiag);
    const float maxR = belt.outerRadius + halfDiag;
    if (rCenterSq < minR * minR || rCenterSq > maxR * maxR) return false;

    std::uint64_t h = splitMix64(static_cast<std::uint64_t>(belt.seed) ^ 0x9e3779b97f4a7c15ull);
    h = splitMix64(h ^ (static_cast<std::uint64_t>(static_cast<std::int64_t>(cx)) * 0x517cc1b727220a95ull));
    h = splitMix64(h ^ (static_cast<std::uint64_t>(static_cast<std::int64_t>(cy)) * 0x94d049bb133111ebull));
    h = splitMix64(h ^ (static_cast<std::uint64_t>(static_cast<std::int64_t>(cz)) * 0xbf58476d1ce4e5b9ull));

    const float jx = belt_detail::beltUnitFromBits(h);
    const float jy = belt_detail::beltUnitFromBits(h);
    const float jz = belt_detail::beltUnitFromBits(h);
    const float px = x0 + (0.22f + 0.56f * jx) * cs;
    const float py = y0 + (0.22f + 0.56f * jy) * cs;
    const float pz = z0 + (0.22f + 0.56f * jz) * cs;

    const float rhoSq = px * px + py * py;
    if (rhoSq <= belt.innerRadius * belt.innerRadius || rhoSq >= belt.outerRadius * belt.outerRadius) return false;
    const float absZ = std::abs(pz);
    if (absZ >= belt.halfThickness) return false;

    const float invRho = invSqrt(rhoSq);
    const float rho = rhoSq * invRho;
    const float env = beltEnvelope(belt, rho, absZ);
    if (env <= 0.01f) return false;

    const float clump = clumpBasis
        ? beltClumpFactor(*clumpBasis, belt.clumpStrength, px * invRho, py * invRho)
        : beltClumpFactor(belt.seed, belt.clumpStrength, px * invRho, py * invRho);
    const float prob = std::clamp(belt.density * env * clump, 0.0f, 0.92f);
    const float occRoll = belt_detail::beltUnitFromBits(h);
    if (occRoll >= prob) return false;

    const float sizeRoll = belt_detail::beltUnitFromBits(h);
    const float sizeSkew = sizeRoll * std::sqrt(sizeRoll); // Favors medium fragments with occasional large boulders.
    const float minFragR = cs * 0.052f;
    const float maxFragR = cs * 0.145f;
    const float radius = minFragR + (maxFragR - minFragR) * sizeSkew;

    const float sx = 0.72f + belt_detail::beltUnitFromBits(h) * 0.50f; // [0.72, 1.22]
    const float sy = 0.64f + belt_detail::beltUnitFromBits(h) * 0.44f; // [0.64, 1.08]
    const float sz = 0.72f + belt_detail::beltUnitFromBits(h) * 0.50f; // [0.72, 1.22]
    const float maxScale = std::max({sx, sy, sz});

    const float matRoll = belt_detail::beltUnitFromBits(h);
    const float tumbleRoll = belt_detail::beltUnitFromBits(h);
    const float tumblePhase = belt_detail::beltUnitFromBits(h) * 6.2831853f;
    h = splitMix64(h);

    out.beltLocalPos = {px, py, pz};
    out.radius = radius;
    out.boundRadius = radius * maxScale * 1.12f; // Strictly encloses <= +-0.11 perturbed unit icosahedron.
    out.scaleX = sx;
    out.scaleY = sy;
    out.scaleZ = sz;
    out.tumbleRate = 0.08f + tumbleRoll * 0.24f;
    out.tumblePhase = tumblePhase;
    out.seed = static_cast<std::uint32_t>(h ^ (h >> 32));
    out.icy = matRoll < belt.icyFraction;
    return true;
}

} // namespace far_daylight
