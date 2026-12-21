#include "belt_field.h"
#include "space_internal.h"

#include <algorithm>
#include <array>
#include <cmath>

namespace far_daylight::space_detail {
namespace {
using namespace scene;

// Normalized regular icosahedron (12 vertices, 20 outward-wound faces).
// Verified strictly convex under arbitrary positive triaxial scaling (sx, sy, sz) and
// per-vertex radial perturbation in [-0.11, +0.11], so back-face-culled front faces are
// mutually disjoint in screen space and require zero per-pixel Z-buffer.
constexpr float kIcoA = 0.52573111f;
constexpr float kIcoB = 0.85065081f;

constexpr Vec kIcoVerts[12]{
    {-kIcoA,  kIcoB,   0.0f}, { kIcoA,  kIcoB,   0.0f}, {-kIcoA, -kIcoB,   0.0f}, { kIcoA, -kIcoB,   0.0f},
    {  0.0f, -kIcoA,  kIcoB}, {  0.0f,  kIcoA,  kIcoB}, {  0.0f, -kIcoA, -kIcoB}, {  0.0f,  kIcoA, -kIcoB},
    { kIcoB,   0.0f, -kIcoA}, { kIcoB,   0.0f,  kIcoA}, {-kIcoB,   0.0f, -kIcoA}, {-kIcoB,   0.0f,  kIcoA},
};

constexpr std::uint8_t kIcoTris[20][3]{
    { 0, 11,  5}, { 0,  5,  1}, { 0,  1,  7}, { 0,  7, 10}, { 0, 10, 11},
    { 1,  5,  9}, { 5, 11,  4}, {11, 10,  2}, {10,  7,  6}, { 7,  1,  8},
    { 3,  9,  4}, { 3,  4,  2}, { 3,  2,  6}, { 3,  6,  8}, { 3,  8,  9},
    { 4,  9,  5}, { 2,  4, 11}, { 6,  2, 10}, { 8,  6,  7}, { 9,  8,  1},
};

inline float beltUnitRand(std::uint64_t& h)
{
    h = splitMix64(h);
    return static_cast<float>(h >> 40) * (1.0f / 16777216.0f);
}

inline float beltNearRange(BeltKind kind)
{
    return (kind == BeltKind::ringEdge) ? 115.0f : 210.0f;
}

inline void starLightTint(StarKind kind, float& tr, float& tg, float& tb)
{
    if (kind == StarKind::redM) {
        tr = 1.00f;
        tg = 0.72f;
        tb = 0.56f;
    } else {
        tr = 1.00f;
        tg = 0.96f;
        tb = 0.88f;
    }
}

inline void fragmentBaseAlbedo(bool icy, std::uint32_t seed, float& ar, float& ag, float& ab)
{
    std::uint64_t h = splitMix64(static_cast<std::uint64_t>(seed) ^ 0x517cc1b727220a95ull);
    const float u0 = beltUnitRand(h);
    const float u1 = beltUnitRand(h);
    if (icy) {
        // Frost-cyan to bright glacier-ice fragments.
        ar = 148.0f + u0 * 64.0f + u1 * 14.0f;
        ag = 186.0f + u0 * 44.0f + u1 * 12.0f;
        ab = 216.0f + u0 * 30.0f;
    } else {
        // Silicate chondrite, dark basalt, and warm iron-ochre asteroids.
        const float warm = u1;
        ar = 98.0f + u0 * 82.0f + warm * 28.0f;
        ag = 86.0f + u0 * 66.0f + warm * 14.0f;
        ab = 74.0f + u0 * 46.0f - warm * 6.0f;
    }
}

inline Color shadeBeltSurface(bool icy, float ar, float ag, float ab,
                              float tr, float tg, float tb,
                              float ndotl, float spec4, float faceVar)
{
    const float diff = 0.10f + 0.90f * std::max(0.0f, ndotl);
    const float mod = diff * (0.90f + 0.20f * faceVar);
    // Subtle deep-space ambient lift so shadowed facets keep a readable silhouette on AMOLED black.
    const float ambR = icy ? 18.0f : 14.0f;
    const float ambG = icy ? 24.0f : 15.0f;
    const float ambB = icy ? 36.0f : 21.0f;
    const float specBoost = icy ? (spec4 * 115.0f) : (spec4 * 22.0f);
    const int r = std::clamp(static_cast<int>(ar * mod * tr + ambR + specBoost * tr + 0.5f), 0, 255);
    const int g = std::clamp(static_cast<int>(ag * mod * tg + ambG + specBoost * tg + 0.5f), 0, 255);
    const int b = std::clamp(static_cast<int>(ab * mod * tb + ambB + specBoost * tb + 0.5f), 0, 255);
    return {r, g, b};
}

inline bool computeBeltFrontRing(const SpaceJob& job, const Survey& game, int parentWorld,
                                 Vec centerView, float surfaceDist, float boundR)
{
    if (parentWorld < 0 || static_cast<unsigned>(parentWorld) >= game.activeWorldCount()) return false;
    const unsigned pw = static_cast<unsigned>(parentWorld);
    const auto& p = job.planets[pw];
    if (!p.hasRing || !p.ringVisible || p.ringLutSlot < 0 || std::abs(p.planeD) < 1e-5f) return false;
    const auto& w = game.world(pw);
    const float pDistSq = dot(p.center, p.center);
    const float pSurfSq = pDistSq - w.radius * w.radius;
    const float pSurfDist = pSurfSq > 0.0f ? std::sqrt(pSurfSq) : 0.0f;
    if (surfaceDist >= pSurfDist) return false; // Drawn before planet+ring; renderRing handles occlusion.
    const Vec ringEqN = p.eqUp * (p.planeD > 0.0f ? 1.0f : -1.0f);
    const float pastPlane = dot(centerView - p.center, ringEqN);
    const float ringMinDist = std::sqrt(pDistSq) - w.ringOuterRadius;
    const bool strictlyInFrontOfRing = ringMinDist > 0.0f && surfaceDist < ringMinDist;
    return !strictlyInFrontOfRing && pastPlane > -boundR;
}

template<bool Native>
inline void drawSpeckDot(std::uint16_t* dst, int x, int y, Color col, int alpha,
                         const PlanetSetup* parent, const SpaceMaps::RingBlendEntry* ringBlend,
                         Vec centerView, int stripY0, int stripY1, int yOffset)
{
    if (y < stripY0 || y >= stripY1 || static_cast<unsigned>(x) >= static_cast<unsigned>(width)) return;
    if (alpha <= 0) return;
    if (parent != nullptr && ringBlend != nullptr &&
        x >= parent->ringBox.left && x < parent->ringBox.right &&
        y >= parent->ringBox.top && y < parent->ringBox.bottom) {
        const Vec ringEqN = parent->eqUp * (parent->planeD > 0.0f ? 1.0f : -1.0f);
        const float ringAbsD = std::abs(parent->planeD);
        const float rx = (static_cast<float>(x) + 0.5f - width * 0.5f) * pixelAngle;
        const float ry = (height * 0.5f - (static_cast<float>(y) + 0.5f)) * pixelAngle;
        const float w = rx * ringEqN.x + ry * ringEqN.y + ringEqN.z;
        if (w > 1e-6f) {
            const float d = rx * centerView.x + ry * centerView.y + centerView.z;
            const float q = rx * rx + ry * ry + 1.0f;
            if (d > nearPlane * q && ringAbsD * q < d * w) {
                const float tRing = ringAbsD * fastRecipPos(w);
                if (tRing > nearPlane) {
                    const float tR = tRing * parent->inverseRadius;
                    const Vec ray{rx, ry, 1.0f};
                    const float u = dot(ray, parent->eqRight) * tR - parent->ringCenterU;
                    const float v = dot(ray, parent->eqFwd) * tR - parent->ringCenterV;
                    const float rSq = u * u + v * v;
                    if (rSq >= parent->rInRatioSq && rSq <= parent->rOutRatioSq) {
                        const int idx = std::clamp(
                            static_cast<int>((rSq - parent->rInRatioSq) * parent->invRingRatioSqScale),
                            0, SpaceMaps::ringLutSize - 1);
                        // Attenuate speck behind already-composited front ring by ring transmittance keep5/32
                        // instead of re-compositing the ring a second time.
                        alpha = (alpha * static_cast<int>(ringBlend[idx].keep5)) >> 5;
                        if (alpha <= 0) return;
                    }
                }
            }
        }
    }
    auto* const row = dst + (y - yOffset) * width;
    const int round = ((x & 1) + ((y & 1) << 1)) * 64 + 32;
    row[x] = composite<Native>(row[x], col, std::min(255, alpha), round);
}

template<bool Native>
void renderSpeckCore(int cx, int cy, std::uint16_t colorNative, std::uint8_t alpha, std::uint8_t size,
                     Vec centerView, const PlanetSetup* parent, const SpaceMaps::RingLutSlot* parentRingSlot,
                     std::uint16_t* dst, int stripY0, int stripY1, int yOffset)
{
    if (size == 0u || alpha == 0u) return;
    if (cy + 1 < stripY0 || cy - 1 >= stripY1) return;
    const Color col{
        static_cast<int>(((colorNative >> 11) & 31u) << 3),
        static_cast<int>(((colorNative >> 5) & 63u) << 2),
        static_cast<int>((colorNative & 31u) << 3),
    };
    const SpaceMaps::RingBlendEntry* ringBlend =
        (parent != nullptr && parentRingSlot != nullptr) ? parentRingSlot->blend.data() : nullptr;
    if (size <= 1u) {
        drawSpeckDot<Native>(dst, cx, cy, col, alpha, parent, ringBlend, centerView, stripY0, stripY1, yOffset);
        return;
    }
    const int coreA = static_cast<int>(alpha);
    const int sideA = (coreA * 140) >> 8;
    const int diagA = (coreA * 88) >> 8;
    drawSpeckDot<Native>(dst, cx, cy, col, coreA, parent, ringBlend, centerView, stripY0, stripY1, yOffset);
    drawSpeckDot<Native>(dst, cx + 1, cy, col, sideA, parent, ringBlend, centerView, stripY0, stripY1, yOffset);
    drawSpeckDot<Native>(dst, cx, cy + 1, col, sideA, parent, ringBlend, centerView, stripY0, stripY1, yOffset);
    drawSpeckDot<Native>(dst, cx + 1, cy + 1, col, diagA, parent, ringBlend, centerView, stripY0, stripY1, yOffset);
}

// Watertight row-independent top-left scanline triangle rasterizer for flat-shaded convex fragments.
// Uses fastRecipPos for triangle edge slopes (zero __divsf3 / sqrtf) and 32-bit paired writes on fast spans.
template<bool Native, bool CheckFrontRing>
void rasterizeBeltTri(float x0, float y0, float x1, float y1, float x2, float y2,
                      std::uint16_t colorNative, Vec fragCenter,
                      const PlanetSetup* parent, const SpaceMaps::RingBlendEntry* ringBlend,
                      std::uint16_t* dst, int stripY0, int stripY1, int yOffset)
{
    if (y0 > y1) { std::swap(x0, x1); std::swap(y0, y1); }
    if (y1 > y2) { std::swap(x1, x2); std::swap(y1, y2); }
    if (y0 > y1) { std::swap(x0, x1); std::swap(y0, y1); }

    const float dy02 = y2 - y0;
    if (dy02 < 1e-4f) return;
    const int iy0 = std::max(stripY0, fastCeilInt(y0 - 0.5f));
    const int iy1 = std::min(stripY1, fastCeilInt(y2 - 0.5f));
    if (iy0 >= iy1) return;

    const float dx02 = (x2 - x0) * fastRecipPos(dy02);
    const float dy01 = y1 - y0;
    const float dy12 = y2 - y1;
    const bool hasUpper = dy01 > 1e-4f;
    const bool hasLower = dy12 > 1e-4f;
    const float dx01 = hasUpper ? (x1 - x0) * fastRecipPos(dy01) : 0.0f;
    const float dx12 = hasLower ? (x2 - x1) * fastRecipPos(dy12) : 0.0f;

    const std::uint16_t pxOut = Native ? colorNative : __builtin_bswap16(colorNative);
    const std::uint32_t pair32 = static_cast<std::uint32_t>(pxOut) | (static_cast<std::uint32_t>(pxOut) << 16);

    Vec ringEqN{};
    float ringAbsD = 0.0f;
    if constexpr (CheckFrontRing) {
        ringEqN = parent->eqUp * (parent->planeD > 0.0f ? 1.0f : -1.0f);
        ringAbsD = std::abs(parent->planeD);
    }

    for (int y = iy0; y < iy1; ++y) {
        const float py = static_cast<float>(y) + 0.5f;
        const float xa = x0 + (py - y0) * dx02;
        const float xb = (py < y1)
            ? (hasUpper ? (x0 + (py - y0) * dx01) : x1)
            : (hasLower ? (x1 + (py - y1) * dx12) : x1);
        const float xMin = xa < xb ? xa : xb;
        const float xMax = xa < xb ? xb : xa;
        const int xL = std::max(0, fastCeilInt(xMin - 0.5f));
        const int xR = std::min(width, fastCeilInt(xMax - 0.5f));
        if (xL >= xR) continue;
        auto* const row = dst + (y - yOffset) * width;

        if constexpr (CheckFrontRing) {
            if (y >= parent->ringBox.top && y < parent->ringBox.bottom &&
                xR > parent->ringBox.left && xL < parent->ringBox.right) {
                const float ry = (height * 0.5f - py) * pixelAngle;
                const float qy = ry * ry + 1.0f;
                const float cyz = ry * fragCenter.y + fragCenter.z;
                const float wy = ry * ringEqN.y + ringEqN.z;
                for (int x = xL; x < xR; ++x) {
                    row[x] = pxOut;
                    if (x < parent->ringBox.left || x >= parent->ringBox.right) continue;
                    const float rx = (static_cast<float>(x) + 0.5f - width * 0.5f) * pixelAngle;
                    const float w = rx * ringEqN.x + wy;
                    if (w <= 1e-6f) continue;
                    const float d = rx * fragCenter.x + cyz;
                    const float q = rx * rx + qy;
                    if (d > nearPlane * q && ringAbsD * q < d * w) {
                        blendBackRingPixel<Native>(*parent, ringBlend, {rx, ry, 1.0f}, q, w, x, y, row[x]);
                    }
                }
                continue;
            }
        }

        int x = xL;
        if ((reinterpret_cast<std::uintptr_t>(row + x) & 3u) != 0u) {
            row[x++] = pxOut;
        }
        while (x + 1 < xR) {
            scene::storeU32Aligned(row + x, pair32);
            x += 2;
        }
        if (x < xR) row[x] = pxOut;
    }
}

template<bool Native>
void renderBeltFragmentImpl(const BeltFragmentSetup& f, const BeltClippedTri* clippedTris,
                            const PlanetSetup* parent, const SpaceMaps::RingLutSlot* parentRingSlot,
                            std::uint16_t* dst, int stripY0, int stripY1, int yOffset)
{
    if (f.speckSize > 0u) {
        renderSpeckCore<Native>(f.speckX, f.speckY, f.speckColor, f.speckAlpha, f.speckSize,
                                f.center, parent, parentRingSlot, dst, stripY0, stripY1, yOffset);
        return;
    }
    if ((f.frontMask == 0u && f.clipCount == 0u) || f.box.bottom <= stripY0 || f.box.top >= stripY1) return;
    const bool doFrontRing = f.checkFrontRing && parent != nullptr && parentRingSlot != nullptr &&
                             stripY1 > parent->ringBox.top && stripY0 < parent->ringBox.bottom &&
                             f.box.right > parent->ringBox.left && f.box.left < parent->ringBox.right;
    const SpaceMaps::RingBlendEntry* ringBlend = doFrontRing ? parentRingSlot->blend.data() : nullptr;

    if (f.clipCount > 0u && clippedTris != nullptr) {
        const unsigned end = static_cast<unsigned>(f.clipStart) + static_cast<unsigned>(f.clipCount);
        for (unsigned ci = f.clipStart; ci < end; ++ci) {
            const auto& ct = clippedTris[ci];
            if (doFrontRing) {
                rasterizeBeltTri<Native, true>(ct.x0, ct.y0, ct.x1, ct.y1, ct.x2, ct.y2,
                                               ct.colorNative, f.center, parent, ringBlend,
                                               dst, stripY0, stripY1, yOffset);
            } else {
                rasterizeBeltTri<Native, false>(ct.x0, ct.y0, ct.x1, ct.y1, ct.x2, ct.y2,
                                                ct.colorNative, f.center, nullptr, nullptr,
                                                dst, stripY0, stripY1, yOffset);
            }
        }
        return;
    }

    std::uint32_t mask = f.frontMask;
    while (mask != 0u) {
        const unsigned ti = static_cast<unsigned>(__builtin_ctz(mask));
        mask &= mask - 1u;
        const unsigned i0 = kIcoTris[ti][0];
        const unsigned i1 = kIcoTris[ti][1];
        const unsigned i2 = kIcoTris[ti][2];
        if (doFrontRing) {
            rasterizeBeltTri<Native, true>(f.vx[i0], f.vy[i0], f.vx[i1], f.vy[i1], f.vx[i2], f.vy[i2],
                                           f.triColor[ti], f.center, parent, ringBlend,
                                           dst, stripY0, stripY1, yOffset);
        } else {
            rasterizeBeltTri<Native, false>(f.vx[i0], f.vy[i0], f.vx[i1], f.vy[i1], f.vx[i2], f.vy[i2],
                                            f.triColor[ti], f.center, nullptr, nullptr,
                                            dst, stripY0, stripY1, yOffset);
        }
    }
}

void pushSpeckCapped(SpaceJob& job, const BeltSpeckSetup& cand)
{
    if (job.beltSpeckCount < maxActiveBeltSpecks) {
        job.beltSpecks[job.beltSpeckCount++] = cand;
        return;
    }
    // Keep closer / brighter specks when saturated across multiple belts.
    unsigned worst = 0u;
    for (unsigned i = 1u; i < maxActiveBeltSpecks; ++i) {
        if (job.beltSpecks[i].depth > job.beltSpecks[worst].depth) worst = i;
    }
    if (cand.depth < job.beltSpecks[worst].depth) {
        job.beltSpecks[worst] = cand;
    }
}

void prepareBeltsImpl(const Camera& cam, const Survey& game, SpaceJob& job)
{
    job.beltFragmentCount = 0u;
    job.beltClippedTriCount = 0u;
    job.beltSpeckCount = 0u;
    const unsigned bc = game.activeBeltCount();
    if (bc == 0u) return;

    constexpr float halfW = width * 0.5f / focal;
    constexpr float halfH = height * 0.5f / focal;
    const float frustumCos = 1.0f / std::sqrt(1.0f + halfW * halfW + halfH * halfH);
    const float frustumSin = std::sqrt(std::max(0.0f, 1.0f - frustumCos * frustumCos));

    struct NearCand {
        int cx, cy, cz;
        float distSq;
        std::uint8_t beltIdx;
    };
    NearCand nearCands[maxActiveBeltFragments]{};
    unsigned nearCount = 0u;
    float minEvictedDistSq = 1e30f;
    auto pushNearCand = [&](const NearCand& c) {
        if (nearCount < maxActiveBeltFragments) {
            nearCands[nearCount++] = c;
            return;
        }
        unsigned worst = 0u;
        for (unsigned i = 1u; i < maxActiveBeltFragments; ++i) {
            if (nearCands[i].distSq > nearCands[worst].distSq) worst = i;
        }
        if (c.distSq < nearCands[worst].distSq) {
            minEvictedDistSq = std::min(minEvictedDistSq, nearCands[worst].distSq);
            nearCands[worst] = c;
        } else {
            minEvictedDistSq = std::min(minEvictedDistSq, c.distSq);
        }
    };

    BeltClumpBasis clumpBases[maxActiveBelts]{};
    const double clock = game.clock();

    for (unsigned bi = 0u; bi < bc; ++bi) {
        const auto& b = game.belt(bi);
        if (b.hostStar >= game.activeStarCount()) continue;
        clumpBases[bi] = makeBeltClumpBasis(b.seed);
        const BeltClumpBasis& clumpBasis = clumpBases[bi];
        const Vec relCamWorld = cam.position - b.center;
        const float centerDist = magnitude(relCamWorld);
        const float maxBeltDist = (b.kind == BeltKind::ringEdge) ? 9000.0f : 22000.0f;
        const float minSurfaceDist = std::max(0.0f, centerDist - b.outerRadius - b.halfThickness);
        if (minSurfaceDist >= maxBeltDist) continue;

        const Vec beltCenterView = cam.toView(b.center - cam.position);
        const float beltBoundR = b.outerRadius + b.halfThickness;
        if (sphereBounds(beltCenterView, beltBoundR).empty()) continue;

        const bool hasParentWorld =
            b.parentWorld >= 0 && static_cast<unsigned>(b.parentWorld) < game.activeWorldCount();
        // Compute parent planet center directly from Survey::world so umbra remains exact even
        // when the parent planet is behind the camera (where job.planets[pw].center is zeroed).
        const Vec parentCenterView = hasParentWorld
            ? cam.toView(game.world(static_cast<unsigned>(b.parentWorld)).center - cam.position)
            : Vec{};
        const float parentRadiusSq = hasParentWorld
            ? (game.world(static_cast<unsigned>(b.parentWorld)).radius *
               game.world(static_cast<unsigned>(b.parentWorld)).radius)
            : 0.0f;

        const auto& hostStar = game.star(b.hostStar);
        const Vec starCenterView = cam.toView(hostStar.center - cam.position);
        float tr = 1.0f, tg = 1.0f, tb = 1.0f;
        starLightTint(hostStar.kind, tr, tg, tb);

        const float nearRange = beltNearRange(b.kind);
        const float midRange = (b.kind == BeltKind::ringEdge) ? 750.0f : 2600.0f;
        const float speckFadeIn0 = nearRange * 0.65f;
        const float speckFadeIn1 = nearRange * 1.15f;
        const float farFade0 = maxBeltDist * 0.78f;

        const Vec bRightView = cam.toView(b.curRight);
        const Vec bFwdView = cam.toView(b.curForward);
        const Vec bNormView = cam.toView(b.planeNormal);

        const Vec camLocal = worldOffsetToBeltLocal(b, relCamWorld);
        const float slabClear = beltLocalClearance(b, camLocal);

        const auto emitSpeckAt = [&](Vec localPos, std::uint32_t sSeed, bool icy, float clumpW,
                                     float sizeBoost, float speckMaxDist, float speckFarFade0) {
            const Vec posView = beltCenterView + bRightView * localPos.x + bFwdView * localPos.y +
                                bNormView * localPos.z;
            if (posView.z <= nearPlane + 1.0f) return;
            const float invZ = focal * fastRecipPos(posView.z);
            const float sxF = width * 0.5f + posView.x * invZ;
            const float syF = height * 0.5f - posView.y * invZ;
            if (sxF < -1.0f || sxF >= static_cast<float>(width) + 1.0f ||
                syF < -1.0f || syF >= static_cast<float>(height) + 1.0f) {
                return;
            }
            const float distSq = dot(posView, posView);
            const float dist = std::sqrt(distSq);
            if (dist <= speckFadeIn0 || dist >= speckMaxDist) return;

            const float nearFade = belt_detail::beltSmooth01((dist - speckFadeIn0) / (speckFadeIn1 - speckFadeIn0));
            const float farFade = 1.0f - belt_detail::beltSmooth01((dist - speckFarFade0) / (speckMaxDist - speckFarFade0));
            const float visibility = nearFade * farFade;
            if (visibility <= 0.04f) return;

            const Vec toStar = unit(starCenterView - posView, {0.0f, 1.0f, 0.0f});
            const Vec toCam = posView * (-1.0f / dist);
            const float phase = 0.42f + 0.58f * std::max(0.0f, dot(toStar, toCam));

            // Optional parent-planet cylindrical umbra on ring-edge debris specks.
            float shadowMul = 1.0f;
            if (hasParentWorld) {
                const Vec relP = posView - parentCenterView;
                const float along = dot(relP, toStar);
                if (along < 0.0f) {
                    const Vec perp = relP - toStar * along;
                    if (dot(perp, perp) < parentRadiusSq) shadowMul = 0.16f;
                }
            }

            float ar = 150.0f, ag = 150.0f, ab = 150.0f;
            fragmentBaseAlbedo(icy, sSeed, ar, ag, ab);
            const float lit = std::min(1.25f, phase * shadowMul * (0.85f + 0.30f * clumpW));
            const Color col{
                std::clamp(static_cast<int>(ar * lit * tr + 26.0f), 0, 255),
                std::clamp(static_cast<int>(ag * lit * tg + 26.0f), 0, 255),
                std::clamp(static_cast<int>(ab * lit * tb + 32.0f), 0, 255),
            };
            const int alpha = std::clamp(
                static_cast<int>((105.0f + 115.0f * std::min(1.0f, clumpW * 0.85f)) * visibility * shadowMul + 0.5f),
                0, 232);
            if (alpha < 18) return;

            const int ix = fastFloorInt(sxF);
            const int iy = fastFloorInt(syF);
            if (static_cast<unsigned>(ix) >= static_cast<unsigned>(width) ||
                static_cast<unsigned>(iy) >= static_cast<unsigned>(height)) {
                return;
            }
            const std::uint8_t dotSize =
                (sizeBoost > 0.65f && dist < midRange * 0.65f && alpha >= 110) ? 2u : 1u;

            BeltSpeckSetup sp{};
            sp.center = posView;
            sp.depth = dist;
            sp.x = static_cast<std::int16_t>(ix);
            sp.y = static_cast<std::int16_t>(iy);
            sp.colorNative = packNative(col);
            sp.alpha = static_cast<std::uint8_t>(alpha);
            sp.size = dotSize;
            sp.parentWorld = static_cast<std::int8_t>(b.parentWorld);
            sp.checkFrontRing = computeBeltFrontRing(job, game, b.parentWorld, posView, dist, 1.0f);
            pushSpeckCapped(job, sp);
        };

        // Tier 1: Global orbital route-marker specks distributed across the full 360 deg belt.
        const unsigned globalSamples = (b.kind == BeltKind::ringEdge) ? 48u : 72u;
        constexpr float goldenAngle = 2.39996323f;
        for (unsigned si = 0u; si < globalSamples; ++si) {
            std::uint64_t sh = splitMix64(static_cast<std::uint64_t>(b.seed) ^
                                          (static_cast<std::uint64_t>(si) * 0x9e3779b97f4a7c15ull) ^
                                          0x3c6ef372fe94f82bull);
            const float ang = static_cast<float>(si) * goldenAngle + beltUnitRand(sh) * 0.08f;
            const float ux = std::cos(ang);
            const float uy = std::sin(ang);
            const float clump = beltClumpFactor(clumpBasis, b.clumpStrength, ux, uy);
            if (beltUnitRand(sh) > std::clamp(b.density * clump * 1.15f, 0.0f, 0.96f)) continue;
            const float rU = 0.08f + 0.84f * beltUnitRand(sh);
            const float r = b.innerRadius + (b.outerRadius - b.innerRadius) * rU;
            const float z = (beltUnitRand(sh) * 2.0f - 1.0f) * b.halfThickness * 0.82f;
            const bool icy = beltUnitRand(sh) < b.icyFraction;
            const float sizeBoost = beltUnitRand(sh);
            emitSpeckAt({ux * r, uy * r, z}, static_cast<std::uint32_t>(sh), icy, clump, sizeBoost,
                        maxBeltDist, farFade0);
        }

        // Tier 2: Mid-range approach cluster specks on a coarse 4x cellSize belt-local grid.
        // Inscribe tier2Range strictly inside the +-maxSpan coarse cell box so specks always
        // fade smoothly to zero before reaching the scan boundary (zero square-wall pops).
        const float coarseCs = b.cellSize * 4.0f;
        constexpr int maxSpan = 16;
        const float tier2Range = std::min(midRange, static_cast<float>(maxSpan - 1) * coarseCs);
        const float tier2FarFade0 = tier2Range * 0.72f;
        if (slabClear < tier2Range) {
            const float invCoarse = 1.0f / coarseCs;
            const Vec fwdLocal{dot(cam.forward, b.curRight), dot(cam.forward, b.curForward),
                               dot(cam.forward, b.planeNormal)};
            const Vec sideLocal{dot(cam.side, b.curRight), dot(cam.side, b.curForward),
                                dot(cam.side, b.planeNormal)};
            const Vec upLocal{dot(cam.up, b.curRight), dot(cam.up, b.curForward),
                              dot(cam.up, b.planeNormal)};
            Vec bMin = camLocal;
            Vec bMax = camLocal;
            for (int sy = -1; sy <= 1; sy += 2) {
                for (int sx = -1; sx <= 1; sx += 2) {
                    const Vec corner = camLocal + (fwdLocal + sideLocal * (halfW * static_cast<float>(sx)) +
                                                   upLocal * (halfH * static_cast<float>(sy))) * tier2Range;
                    bMin.x = std::min(bMin.x, corner.x);
                    bMin.y = std::min(bMin.y, corner.y);
                    bMin.z = std::min(bMin.z, corner.z);
                    bMax.x = std::max(bMax.x, corner.x);
                    bMax.y = std::max(bMax.y, corner.y);
                    bMax.z = std::max(bMax.z, corner.z);
                }
            }
            const float zLim = b.halfThickness + coarseCs;
            const int x0 = belt_detail::beltFloorInt((bMin.x - coarseCs) * invCoarse);
            const int x1 = belt_detail::beltFloorInt((bMax.x + coarseCs) * invCoarse);
            const int y0 = belt_detail::beltFloorInt((bMin.y - coarseCs) * invCoarse);
            const int y1 = belt_detail::beltFloorInt((bMax.y + coarseCs) * invCoarse);
            const int z0 = belt_detail::beltFloorInt(std::max(bMin.z - coarseCs, -zLim) * invCoarse);
            const int z1 = belt_detail::beltFloorInt(std::min(bMax.z + coarseCs, zLim) * invCoarse);
            // Pad cell-center distance bounds by max jitter offset (>0.606*coarseCs) so no speck pops early.
            const float coarsePadR = 0.65f * coarseCs;
            const float maxCellDist = tier2Range + coarsePadR;
            const float minCellDist = std::max(0.0f, speckFadeIn0 - coarsePadR);
            const float maxMidSq = maxCellDist * maxCellDist;
            const float minMidSq = minCellDist * minCellDist;
            const float rInPad = std::max(0.0f, b.innerRadius - coarseCs);
            const float rOutPad = b.outerRadius + coarseCs;

            const int cxMid = belt_detail::beltFloorInt(camLocal.x * invCoarse);
            const int cyMid = belt_detail::beltFloorInt(camLocal.y * invCoarse);
            const int sx0 = std::max(x0, cxMid - maxSpan);
            const int sx1 = std::min(x1, cxMid + maxSpan);
            const int sy0 = std::max(y0, cyMid - maxSpan);
            const int sy1 = std::min(y1, cyMid + maxSpan);
            for (int cz = z0; cz <= z1; ++cz) {
                for (int cy = sy0; cy <= sy1; ++cy) {
                    for (int cx = sx0; cx <= sx1; ++cx) {
                        const float mx = (static_cast<float>(cx) + 0.5f) * coarseCs;
                        const float my = (static_cast<float>(cy) + 0.5f) * coarseCs;
                        const float rSq = mx * mx + my * my;
                        if (rSq < rInPad * rInPad || rSq > rOutPad * rOutPad) continue;
                        const float mz = (static_cast<float>(cz) + 0.5f) * coarseCs;
                        const Vec delta{mx - camLocal.x, my - camLocal.y, mz - camLocal.z};
                        const float dSq = dot(delta, delta);
                        if (dSq > maxMidSq || dSq < minMidSq) continue;
                        const float along = dot(delta, fwdLocal);
                        if (along < -coarsePadR) continue;
                        const float radialSq = dSq - along * along;
                        const float coneLim = along * frustumSin + coarsePadR;
                        if (coneLim < 0.0f || radialSq * frustumCos * frustumCos > coneLim * coneLim) continue;

                        std::uint64_t ch = splitMix64(static_cast<std::uint64_t>(b.seed) ^ 0x6a09e667f3bcc908ull);
                        ch = splitMix64(ch ^ (static_cast<std::uint64_t>(static_cast<std::int64_t>(cx)) * 0x517cc1b727220a95ull));
                        ch = splitMix64(ch ^ (static_cast<std::uint64_t>(static_cast<std::int64_t>(cy)) * 0x94d049bb133111ebull));
                        ch = splitMix64(ch ^ (static_cast<std::uint64_t>(static_cast<std::int64_t>(cz)) * 0xbf58476d1ce4e5b9ull));
                        const Vec lp{
                            (static_cast<float>(cx) + 0.15f + 0.70f * beltUnitRand(ch)) * coarseCs,
                            (static_cast<float>(cy) + 0.15f + 0.70f * beltUnitRand(ch)) * coarseCs,
                            (static_cast<float>(cz) + 0.15f + 0.70f * beltUnitRand(ch)) * coarseCs,
                        };
                        const float rhoSq = lp.x * lp.x + lp.y * lp.y;
                        if (rhoSq <= b.innerRadius * b.innerRadius || rhoSq >= b.outerRadius * b.outerRadius) continue;
                        if (std::abs(lp.z) >= b.halfThickness) continue;
                        const float invRho = invSqrt(rhoSq);
                        const float env = beltEnvelope(b, rhoSq * invRho, std::abs(lp.z));
                        if (env <= 0.02f) continue;
                        const float clump = beltClumpFactor(clumpBasis, b.clumpStrength, lp.x * invRho, lp.y * invRho);
                        if (beltUnitRand(ch) >= std::clamp(b.density * env * clump * 0.95f, 0.0f, 0.90f)) continue;
                        const bool icy = beltUnitRand(ch) < b.icyFraction;
                        const float sizeBoost = beltUnitRand(ch);
                        emitSpeckAt(lp, static_cast<std::uint32_t>(ch), icy, clump, sizeBoost,
                                    tier2Range, tier2FarFade0);
                    }
                }
            }
        }

        // Nearby 3D faceted fragments via frustum/slab-clipped belt-local spatial cell hashing.
        if (slabClear >= nearRange) continue;
        const float cs = b.cellSize;
        const float invCs = 1.0f / cs;
        const Vec fwdLocal{dot(cam.forward, b.curRight), dot(cam.forward, b.curForward),
                           dot(cam.forward, b.planeNormal)};
        const Vec sideLocal{dot(cam.side, b.curRight), dot(cam.side, b.curForward),
                            dot(cam.side, b.planeNormal)};
        const Vec upLocal{dot(cam.up, b.curRight), dot(cam.up, b.curForward),
                          dot(cam.up, b.planeNormal)};

        Vec bMin = camLocal;
        Vec bMax = camLocal;
        for (int sy = -1; sy <= 1; sy += 2) {
            for (int sx = -1; sx <= 1; sx += 2) {
                const Vec corner = camLocal + (fwdLocal + sideLocal * (halfW * static_cast<float>(sx)) +
                                               upLocal * (halfH * static_cast<float>(sy))) * nearRange;
                bMin.x = std::min(bMin.x, corner.x);
                bMin.y = std::min(bMin.y, corner.y);
                bMin.z = std::min(bMin.z, corner.z);
                bMax.x = std::max(bMax.x, corner.x);
                bMax.y = std::max(bMax.y, corner.y);
                bMax.z = std::max(bMax.z, corner.z);
            }
        }
        const float zLim = b.halfThickness + cs * 0.5f;
        const int x0 = belt_detail::beltFloorInt((bMin.x - cs) * invCs);
        const int x1 = belt_detail::beltFloorInt((bMax.x + cs) * invCs);
        const int y0 = belt_detail::beltFloorInt((bMin.y - cs) * invCs);
        const int y1 = belt_detail::beltFloorInt((bMax.y + cs) * invCs);
        const int z0 = belt_detail::beltFloorInt(std::max(bMin.z - cs, -zLim) * invCs);
        const int z1 = belt_detail::beltFloorInt(std::min(bMax.z + cs, zLim) * invCs);
        const float maxDistSq = nearRange * nearRange;
        const float cellPadR = cs * 0.90f;

        for (int cz = z0; cz <= z1; ++cz) {
            for (int cy = y0; cy <= y1; ++cy) {
                for (int cx = x0; cx <= x1; ++cx) {
                    const float mx = (static_cast<float>(cx) + 0.5f) * cs;
                    const float my = (static_cast<float>(cy) + 0.5f) * cs;
                    const float mz = (static_cast<float>(cz) + 0.5f) * cs;
                    const Vec delta{mx - camLocal.x, my - camLocal.y, mz - camLocal.z};
                    const float dSq = dot(delta, delta);
                    if (dSq > (nearRange + cellPadR) * (nearRange + cellPadR)) continue;
                    const float along = dot(delta, fwdLocal);
                    if (along < -cellPadR) continue;
                    // Fast frustum-cone reject before hashing cell.
                    const float radialSq = dSq - along * along;
                    const float coneLim = along * frustumSin + cellPadR;
                    if (coneLim < 0.0f || radialSq * frustumCos * frustumCos > coneLim * coneLim) continue;

                    BeltFragment frag{};
                    if (!evalBeltCellFragment(b, cx, cy, cz, frag, &clumpBasis)) continue;
                    const Vec relFrag = frag.beltLocalPos - camLocal;
                    const float fDistSq = dot(relFrag, relFrag);
                    if (fDistSq > maxDistSq) continue;
                    const Vec centerView = beltCenterView + bRightView * frag.beltLocalPos.x +
                                           bFwdView * frag.beltLocalPos.y + bNormView * frag.beltLocalPos.z;
                    if (sphereBounds(centerView, frag.boundRadius).empty()) continue;
                    pushNearCand({cx, cy, cz, fDistSq, static_cast<std::uint8_t>(bi)});
                }
            }
        }
    }

    // Only narrow fadeOuter when a 49th visible fragment was actually evicted; when 0 fragments
    // are evicted, fadeOuter stays fixed at nearRange so panning never breathes or shrinks rocks.
    const float poolCapDist = (minEvictedDistSq < 1e29f) ? std::sqrt(minEvictedDistSq) : 1e9f;

    // Build full 3D convex polyhedron setups for the <= maxActiveBeltFragments surviving nearest rocks.
    for (unsigned ci = 0u; ci < nearCount; ++ci) {
        const auto& nc = nearCands[ci];
        const auto& b = game.belt(nc.beltIdx);
        BeltFragment frag{};
        if (!evalBeltCellFragment(b, nc.cx, nc.cy, nc.cz, frag, &clumpBases[nc.beltIdx])) continue;

        const Vec beltCenterView = cam.toView(b.center - cam.position);
        const Vec bRightView = cam.toView(b.curRight);
        const Vec bFwdView = cam.toView(b.curForward);
        const Vec bNormView = cam.toView(b.planeNormal);
        const Vec centerView = beltCenterView + bRightView * frag.beltLocalPos.x +
                               bFwdView * frag.beltLocalPos.y + bNormView * frag.beltLocalPos.z;
        const float distSq = dot(centerView, centerView);
        const float dist = std::sqrt(distSq);
        const float nearRange = beltNearRange(b.kind);
        const float fadeOuter = std::min(nearRange, poolCapDist);
        if (dist >= fadeOuter) continue;

        const auto& hostStar = game.star(b.hostStar);
        const Vec starCenterView = cam.toView(hostStar.center - cam.position);
        const Vec sunDirView = unit(starCenterView - centerView, {0.0f, 1.0f, 0.0f});
        const Vec viewDir = dist > 1e-4f ? (centerView * (-1.0f / dist)) : Vec{0.0f, 0.0f, -1.0f};
        float tr = 1.0f, tg = 1.0f, tb = 1.0f;
        starLightTint(hostStar.kind, tr, tg, tb);
        float ar = 150.0f, ag = 150.0f, ab = 150.0f;
        fragmentBaseAlbedo(frag.icy, frag.seed, ar, ag, ab);

        // Optional parent-planet cylindrical umbra for ring-edge debris fragments.
        float shadowMul = 1.0f;
        if (b.parentWorld >= 0 && static_cast<unsigned>(b.parentWorld) < game.activeWorldCount()) {
            const auto& pwWorld = game.world(static_cast<unsigned>(b.parentWorld));
            const Vec parentCenterView = cam.toView(pwWorld.center - cam.position);
            const Vec relP = centerView - parentCenterView;
            const float along = dot(relP, sunDirView);
            if (along < 0.0f) {
                const Vec perp = relP - sunDirView * along;
                if (dot(perp, perp) < pwWorld.radius * pwWorld.radius) shadowMul = 0.16f;
            }
        }

        // Smooth scale ramp across [0.72 * fadeOuter, fadeOuter] starting at 0.05*radius ensures even
        // the largest boulders always enter via alpha-faded specks before crossing appPx >= 2.6 px.
        const float fadeSpan = std::max(12.0f, fadeOuter * 0.28f);
        const float farT = belt_detail::beltSmooth01((fadeOuter - dist) / fadeSpan);
        const float effRadius = frag.radius * (0.05f + 0.95f * farT);
        const float effBoundR = frag.boundRadius * (0.05f + 0.95f * farT);
        const float pSurfSq = distSq - effBoundR * effBoundR;
        const float surfaceDist = pSurfSq > 0.0f ? std::sqrt(pSurfSq) : 0.0f;

        const float appPx = apparentDiameterPx(distSq, effBoundR);
        auto& out = job.beltFragments[job.beltFragmentCount];
        out.center = centerView;
        out.surfaceDist = surfaceDist;
        out.parentWorld = static_cast<std::int8_t>(b.parentWorld);
        out.checkFrontRing = computeBeltFrontRing(job, game, b.parentWorld, centerView, surfaceDist, effBoundR);

        // Sub-2.6 px fragments render as anti-flicker sunlit specks that blend smoothly from distant specks.
        if (appPx < 2.6f) {
            if (centerView.z <= nearPlane) continue;
            const float invZ = focal * fastRecipPos(centerView.z);
            const int ix = fastFloorInt(width * 0.5f + centerView.x * invZ);
            const int iy = fastFloorInt(height * 0.5f - centerView.y * invZ);
            if (static_cast<unsigned>(ix) >= static_cast<unsigned>(width) ||
                static_cast<unsigned>(iy) >= static_cast<unsigned>(height)) {
                continue;
            }
            const float phase = (0.38f + 0.62f * std::max(0.0f, dot(sunDirView, viewDir))) * shadowMul;
            const Color sc = shadeBeltSurface(frag.icy, ar, ag, ab, tr, tg, tb, phase, 0.0f, 0.5f);
            const float speckFade = belt_detail::beltSmooth01(farT / 0.35f);
            const int alpha = std::clamp(static_cast<int>(220.0f * speckFade * shadowMul + 0.5f), 0, 224);
            if (alpha < 14) continue;
            out.frontMask = 0u;
            out.clipStart = 0u;
            out.clipCount = 0u;
            out.box = {ix, iy, std::min(width, ix + 2), std::min(height, iy + 2)};
            out.speckColor = packNative(sc);
            out.speckX = static_cast<std::int16_t>(ix);
            out.speckY = static_cast<std::int16_t>(iy);
            out.speckAlpha = static_cast<std::uint8_t>(alpha);
            out.speckSize = appPx >= 1.5f ? 2u : 1u;
            ++job.beltFragmentCount;
            continue;
        }

        // Skip only if completely behind the near plane or camera is literally inside the boulder.
        if (centerView.z + effBoundR <= nearPlane || dist <= effBoundR + 0.05f) continue;

        // Deterministic rock orientation and slow tumble in belt-local space.
        std::uint64_t rh = splitMix64(static_cast<std::uint64_t>(frag.seed) ^ 0xbb67ae8584caa73bull);
        const Vec rawAxis{
            beltUnitRand(rh) * 2.0f - 1.0f,
            beltUnitRand(rh) * 2.0f - 1.0f,
            beltUnitRand(rh) * 2.0f - 1.0f,
        };
        const Vec axisL = unit(rawAxis, {0.0f, 0.0f, 1.0f});
        const Vec refL = std::abs(axisL.z) < 0.9f ? Vec{0.0f, 0.0f, 1.0f} : Vec{1.0f, 0.0f, 0.0f};
        const Vec u0L = unit(cross(refL, axisL), {1.0f, 0.0f, 0.0f});
        // Right-handed rock frame: cross(u0L, axisL) == +v0L so det(rX, rY, rZ) == +1 and
        // kIcoTris outward normals stay outward after rotation into view space.
        const Vec v0L = unit(cross(u0L, axisL), {0.0f, 1.0f, 0.0f});
        const float ang = wrapAngleRad(clock, frag.tumbleRate, frag.tumblePhase);
        const float ca = std::cos(ang);
        const float sa = std::sin(ang);
        const Vec uL = u0L * ca + v0L * sa;
        const Vec vL = v0L * ca - u0L * sa;

        const Vec rX = bRightView * uL.x + bFwdView * uL.y + bNormView * uL.z;
        const Vec rY = bRightView * axisL.x + bFwdView * axisL.y + bNormView * axisL.z;
        const Vec rZ = bRightView * vL.x + bFwdView * vL.y + bNormView * vL.z;

        Vec viewVerts[12];
        bool anyBehindNear = false;
        bool anyInFrontNear = false;
        for (int vi = 0; vi < 12; ++vi) {
            const std::uint64_t vh = splitMix64(static_cast<std::uint64_t>(frag.seed) ^
                                                (static_cast<std::uint64_t>(vi) * 0x9e3779b97f4a7c15ull));
            const float jitter = (static_cast<float>(vh >> 40) * (1.0f / 16777216.0f) * 2.0f - 1.0f) * 0.11f;
            const float rad = effRadius * (1.0f + jitter);
            const Vec lv{
                kIcoVerts[vi].x * rad * frag.scaleX,
                kIcoVerts[vi].y * rad * frag.scaleY,
                kIcoVerts[vi].z * rad * frag.scaleZ,
            };
            const Vec pv = centerView + rX * lv.x + rY * lv.y + rZ * lv.z;
            viewVerts[vi] = pv;
            if (pv.z <= nearPlane) anyBehindNear = true;
            else anyInFrontNear = true;
        }
        if (!anyInFrontNear) continue;

        auto projectPt = [](Vec pv, float& sx, float& sy) {
            const float invZ = focal * fastRecipPos(std::max(nearPlane, pv.z));
            sx = std::clamp(width * 0.5f + pv.x * invZ, -1e6f, 1e6f);
            sy = std::clamp(height * 0.5f - pv.y * invZ, -1e6f, 1e6f);
        };

        const Vec halfVec = unit(sunDirView + viewDir, sunDirView);
        float minX = 1e9f, maxX = -1e9f;
        float minY = 1e9f, maxY = -1e9f;

        if (!anyBehindNear) {
            for (int vi = 0; vi < 12; ++vi) {
                projectPt(viewVerts[vi], out.vx[vi], out.vy[vi]);
                minX = std::min(minX, out.vx[vi]);
                maxX = std::max(maxX, out.vx[vi]);
                minY = std::min(minY, out.vy[vi]);
                maxY = std::max(maxY, out.vy[vi]);
            }
            const int boxL = std::max(0, fastFloorInt(minX));
            const int boxR = std::min(width, fastCeilInt(maxX));
            const int boxT = std::max(0, fastFloorInt(minY));
            const int boxB = std::min(height, fastCeilInt(maxY));
            if (boxL >= boxR || boxT >= boxB) continue;

            std::uint32_t frontMask = 0u;
            for (unsigned ti = 0u; ti < 20u; ++ti) {
                const unsigned i0 = kIcoTris[ti][0];
                const unsigned i1 = kIcoTris[ti][1];
                const unsigned i2 = kIcoTris[ti][2];
                const Vec e1 = viewVerts[i1] - viewVerts[i0];
                const Vec e2 = viewVerts[i2] - viewVerts[i0];
                const Vec nOut = cross(e1, e2);
                if (dot(nOut, viewVerts[i0]) >= 0.0f) continue;
                const float area2 = (out.vx[i1] - out.vx[i0]) * (out.vy[i2] - out.vy[i0]) -
                                    (out.vy[i1] - out.vy[i0]) * (out.vx[i2] - out.vx[i0]);
                if (std::abs(area2) <= 1e-4f) continue;

                const Vec faceN = unit(nOut, viewDir);
                const float ndotl = std::max(0.0f, dot(faceN, sunDirView)) * shadowMul;
                const float ndoth = std::max(0.0f, dot(faceN, halfVec));
                const float s2 = ndoth * ndoth;
                const float spec4 = s2 * s2 * shadowMul;
                const std::uint64_t fh = splitMix64(static_cast<std::uint64_t>(frag.seed) ^
                                                    (static_cast<std::uint64_t>(ti) * 0x517cc1b727220a95ull));
                const float faceVar = static_cast<float>(fh >> 40) * (1.0f / 16777216.0f);
                const Color fc = shadeBeltSurface(frag.icy, ar, ag, ab, tr, tg, tb, ndotl, spec4, faceVar);
                out.triColor[ti] = packNative(fc);
                frontMask |= (1u << ti);
            }
            if (frontMask == 0u) continue;
            out.frontMask = frontMask;
            out.clipStart = 0u;
            out.clipCount = 0u;
            out.box = {boxL, boxT, boxR, boxB};
            out.speckSize = 0u;
            out.speckAlpha = 0u;
            ++job.beltFragmentCount;
            continue;
        }

        // Near-plane straddling boulder: clip each surviving front-facing 3D triangle against z = nearPlane
        // so close flyby boulders glide smoothly off viewport edges instead of popping out.
        const unsigned clipStart = job.beltClippedTriCount;
        unsigned clipCount = 0u;
        for (unsigned ti = 0u; ti < 20u; ++ti) {
            const unsigned i0 = kIcoTris[ti][0];
            const unsigned i1 = kIcoTris[ti][1];
            const unsigned i2 = kIcoTris[ti][2];
            const Vec p0 = viewVerts[i0], p1 = viewVerts[i1], p2 = viewVerts[i2];
            if (p0.z <= nearPlane && p1.z <= nearPlane && p2.z <= nearPlane) continue;
            const Vec nOut = cross(p1 - p0, p2 - p0);
            if (dot(nOut, p0) >= 0.0f) continue;

            Vec poly[4];
            int pCount = 0;
            const Vec triPts[3]{p0, p1, p2};
            Vec prev = triPts[2];
            float prevD = prev.z - nearPlane;
            for (int k = 0; k < 3; ++k) {
                const Vec cur = triPts[k];
                const float curD = cur.z - nearPlane;
                if ((prevD >= 0.0f) != (curD >= 0.0f)) {
                    const float denom = prevD - curD;
                    const float t = (std::abs(denom) > 1e-12f) ? (prevD / denom) : 0.0f;
                    Vec hit = prev + (cur - prev) * t;
                    hit.z = nearPlane;
                    poly[pCount++] = hit;
                }
                if (curD >= 0.0f) poly[pCount++] = cur;
                prev = cur;
                prevD = curD;
            }
            if (pCount < 3) continue;

            const Vec faceN = unit(nOut, viewDir);
            const float ndotl = std::max(0.0f, dot(faceN, sunDirView)) * shadowMul;
            const float ndoth = std::max(0.0f, dot(faceN, halfVec));
            const float s2 = ndoth * ndoth;
            const float spec4 = s2 * s2 * shadowMul;
            const std::uint64_t fh = splitMix64(static_cast<std::uint64_t>(frag.seed) ^
                                                (static_cast<std::uint64_t>(ti) * 0x517cc1b727220a95ull));
            const float faceVar = static_cast<float>(fh >> 40) * (1.0f / 16777216.0f);
            const std::uint16_t colNative = packNative(
                shadeBeltSurface(frag.icy, ar, ag, ab, tr, tg, tb, ndotl, spec4, faceVar));

            float px[4], py[4];
            for (int k = 0; k < pCount; ++k) {
                projectPt(poly[k], px[k], py[k]);
            }
            const unsigned neededTris = static_cast<unsigned>(pCount - 2);
            if (job.beltClippedTriCount + neededTris > maxClippedBeltTris) break;
            for (int k = 1; k + 1 < pCount; ++k) {
                const float area2 = (px[k] - px[0]) * (py[k + 1] - py[0]) -
                                    (py[k] - py[0]) * (px[k + 1] - px[0]);
                if (std::abs(area2) <= 1e-4f) continue;
                job.beltClippedTris[job.beltClippedTriCount++] = {
                    px[0], py[0], px[k], py[k], px[k + 1], py[k + 1], colNative, 0u};
                ++clipCount;
                minX = std::min({minX, px[0], px[k], px[k + 1]});
                maxX = std::max({maxX, px[0], px[k], px[k + 1]});
                minY = std::min({minY, py[0], py[k], py[k + 1]});
                maxY = std::max({maxY, py[0], py[k], py[k + 1]});
            }
        }
        if (clipCount == 0u) continue;
        const int boxL = std::max(0, fastFloorInt(minX));
        const int boxR = std::min(width, fastCeilInt(maxX));
        const int boxT = std::max(0, fastFloorInt(minY));
        const int boxB = std::min(height, fastCeilInt(maxY));
        if (boxL >= boxR || boxT >= boxB) {
            job.beltClippedTriCount = clipStart;
            continue;
        }
        out.frontMask = 0u;
        out.clipStart = static_cast<std::uint16_t>(clipStart);
        out.clipCount = static_cast<std::uint8_t>(clipCount);
        out.box = {boxL, boxT, boxR, boxB};
        out.speckSize = 0u;
        out.speckAlpha = 0u;
        ++job.beltFragmentCount;
    }

    std::sort(job.beltFragments.begin(), job.beltFragments.begin() + job.beltFragmentCount,
              [](const BeltFragmentSetup& a, const BeltFragmentSetup& b) {
                  return a.surfaceDist > b.surfaceDist;
              });
    std::sort(job.beltSpecks.begin(), job.beltSpecks.begin() + job.beltSpeckCount,
              [](const BeltSpeckSetup& a, const BeltSpeckSetup& b) {
                  return a.depth > b.depth;
              });
}

} // namespace

void prepareBelts(const Camera& cam, const Survey& game, SpaceJob& job)
{
    prepareBeltsImpl(cam, game, job);
}

void renderBeltFragmentNative(const BeltFragmentSetup& f, const BeltClippedTri* clippedTris,
                              const PlanetSetup* parent, const SpaceMaps::RingLutSlot* parentRingSlot,
                              std::uint16_t* dst, int stripY0, int stripY1, int yOffset)
{
    renderBeltFragmentImpl<true>(f, clippedTris, parent, parentRingSlot, dst, stripY0, stripY1, yOffset);
}

void renderBeltFragmentSwapped(const BeltFragmentSetup& f, const BeltClippedTri* clippedTris,
                               const PlanetSetup* parent, const SpaceMaps::RingLutSlot* parentRingSlot,
                               std::uint16_t* dst, int stripY0, int stripY1, int yOffset)
{
    renderBeltFragmentImpl<false>(f, clippedTris, parent, parentRingSlot, dst, stripY0, stripY1, yOffset);
}

void renderBeltSpeckNative(const BeltSpeckSetup& s, const PlanetSetup* parent,
                           const SpaceMaps::RingLutSlot* parentRingSlot,
                           std::uint16_t* dst, int stripY0, int stripY1, int yOffset)
{
    renderSpeckCore<true>(s.x, s.y, s.colorNative, s.alpha, s.size, s.center, parent, parentRingSlot,
                          dst, stripY0, stripY1, yOffset);
}

void renderBeltSpeckSwapped(const BeltSpeckSetup& s, const PlanetSetup* parent,
                            const SpaceMaps::RingLutSlot* parentRingSlot,
                            std::uint16_t* dst, int stripY0, int stripY1, int yOffset)
{
    renderSpeckCore<false>(s.x, s.y, s.colorNative, s.alpha, s.size, s.center, parent, parentRingSlot,
                           dst, stripY0, stripY1, yOffset);
}

} // namespace far_daylight::space_detail
