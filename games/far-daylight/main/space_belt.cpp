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

constexpr float kHalfW = width * 0.5f / focal;
constexpr float kHalfH = height * 0.5f / focal;

struct BeltViewFrame {
    const Belt* belt = nullptr;
    BeltClumpBasis clumpBasis{};
    Vec beltCenterView{};
    Vec bRightView{};
    Vec bFwdView{};
    Vec bNormView{};
    Vec starCenterView{};
    Vec parentCenterView{};
    Vec camLocal{};
    Vec fwdLocal{};
    Vec sideLocal{};
    Vec upLocal{};
    float parentRadiusSq = 0.0f;
    float tr = 1.0f, tg = 1.0f, tb = 1.0f;
    float maxBeltDist = 22000.0f;
    float farFade0 = 17160.0f;
    float nearRange = 210.0f;
    float fadeSpan = 58.8f;
    float midRange = 2600.0f;
    float speckFadeIn0 = 136.5f;
    float speckFadeIn1 = 241.5f;
    float slabClear = 0.0f;
    int parentWorld = -1;
    bool hasParentWorld = false;
};

inline float beltUnitRand(std::uint64_t& h)
{
    h = splitMix64(h);
    return static_cast<float>(h >> 40) * (1.0f / 16777216.0f);
}

inline float beltNearRange(const Belt& b)
{
    // Scale non-ribbon near-3D range with cellSize so the frustum cell count stays strictly below
    // maxActiveBeltFragments (48) across outerOrbit (44 m -> 195.8 m), innerMid (40 m -> 178.0 m),
    // and future #52 belts; ringEdge is a thin ribbon (14 m cells) that stays <= 40/48 at 115 m.
    return (b.kind == BeltKind::ringEdge) ? 115.0f : (b.cellSize * 4.45f);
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

inline float beltParentShadowMul(const BeltViewFrame& bf, Vec posView, Vec toStar)
{
    if (!bf.hasParentWorld) return 1.0f;
    const Vec relP = posView - bf.parentCenterView;
    const float along = dot(relP, toStar);
    if (along >= 0.0f) return 1.0f;
    const Vec perp = relP - toStar * along;
    return (dot(perp, perp) < bf.parentRadiusSq) ? 0.16f : 1.0f;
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

inline void projectBeltPoint(Vec pv, float& sx, float& sy)
{
    const float invZ = focal * fastRecipPos(std::max(nearPlane, pv.z));
    sx = std::clamp(width * 0.5f + pv.x * invZ, -1e6f, 1e6f);
    sy = std::clamp(height * 0.5f - pv.y * invZ, -1e6f, 1e6f);
}

inline void computeBeltFrustumAabb(const BeltViewFrame& bf, float range, Vec& bMin, Vec& bMax)
{
    bMin = bf.camLocal;
    bMax = bf.camLocal;
    for (int sy = -1; sy <= 1; sy += 2) {
        for (int sx = -1; sx <= 1; sx += 2) {
            const Vec corner = bf.camLocal +
                (bf.fwdLocal + bf.sideLocal * (kHalfW * static_cast<float>(sx)) +
                 bf.upLocal * (kHalfH * static_cast<float>(sy))) * range;
            bMin.x = std::min(bMin.x, corner.x);
            bMin.y = std::min(bMin.y, corner.y);
            bMin.z = std::min(bMin.z, corner.z);
            bMax.x = std::max(bMax.x, corner.x);
            bMax.y = std::max(bMax.y, corner.y);
            bMax.z = std::max(bMax.z, corner.z);
        }
    }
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
    // Keep closest specks when saturated across multiple belts so near far-edge specks always win.
    unsigned worst = 0u;
    for (unsigned i = 1u; i < maxActiveBeltSpecks; ++i) {
        if (job.beltSpecks[i].depth > job.beltSpecks[worst].depth) worst = i;
    }
    if (cand.depth < job.beltSpecks[worst].depth) {
        job.beltSpecks[worst] = cand;
    }
}

bool makeBeltViewFrame(const Camera& cam, const Survey& game, const Belt& b, BeltViewFrame& bf)
{
    if (b.hostStar >= game.activeStarCount()) return false;
    const Vec relCamWorld = cam.position - b.center;
    const float centerDist = magnitude(relCamWorld);
    const float maxBeltDist = (b.kind == BeltKind::ringEdge) ? 9000.0f : 22000.0f;
    const float minSurfaceDist = std::max(0.0f, centerDist - b.outerRadius - b.halfThickness);
    if (minSurfaceDist >= maxBeltDist) return false;

    const Vec beltCenterView = cam.toView(b.center - cam.position);
    if (sphereBounds(beltCenterView, b.outerRadius + b.halfThickness).empty()) return false;

    bf.belt = &b;
    bf.clumpBasis = makeBeltClumpBasis(b.seed);
    bf.beltCenterView = beltCenterView;
    bf.bRightView = cam.toView(b.curRight);
    bf.bFwdView = cam.toView(b.curForward);
    bf.bNormView = cam.toView(b.planeNormal);

    const auto& hostStar = game.star(b.hostStar);
    bf.starCenterView = cam.toView(hostStar.center - cam.position);
    starLightTint(hostStar.kind, bf.tr, bf.tg, bf.tb);

    bf.parentWorld = b.parentWorld;
    bf.hasParentWorld = (b.parentWorld >= 0 && static_cast<unsigned>(b.parentWorld) < game.activeWorldCount());
    if (bf.hasParentWorld) {
        // Compute parent center directly from Survey::world so umbra remains exact even off-screen.
        const auto& pw = game.world(static_cast<unsigned>(b.parentWorld));
        bf.parentCenterView = cam.toView(pw.center - cam.position);
        bf.parentRadiusSq = pw.radius * pw.radius;
    } else {
        bf.parentCenterView = {};
        bf.parentRadiusSq = 0.0f;
    }

    bf.maxBeltDist = maxBeltDist;
    bf.farFade0 = maxBeltDist * 0.78f;
    bf.nearRange = beltNearRange(b);
    bf.fadeSpan = std::max(12.0f, bf.nearRange * 0.28f);
    bf.midRange = (b.kind == BeltKind::ringEdge) ? 750.0f : 2600.0f;
    bf.speckFadeIn0 = bf.nearRange * 0.65f;
    bf.speckFadeIn1 = bf.nearRange * 1.15f;

    bf.camLocal = worldOffsetToBeltLocal(b, relCamWorld);
    bf.slabClear = beltLocalClearance(b, bf.camLocal);
    bf.fwdLocal = {dot(cam.forward, b.curRight), dot(cam.forward, b.curForward), dot(cam.forward, b.planeNormal)};
    bf.sideLocal = {dot(cam.side, b.curRight), dot(cam.side, b.curForward), dot(cam.side, b.planeNormal)};
    bf.upLocal = {dot(cam.up, b.curRight), dot(cam.up, b.curForward), dot(cam.up, b.planeNormal)};
    return true;
}

void emitDistantBeltSpeck(const BeltViewFrame& bf, const Survey& game, SpaceJob& job,
                          Vec localPos, std::uint32_t sSeed, bool icy, float clumpW,
                          float sizeBoost, float speckMaxDist, float speckFarFade0)
{
    const Vec posView = bf.beltCenterView + bf.bRightView * localPos.x +
                        bf.bFwdView * localPos.y + bf.bNormView * localPos.z;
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
    if (dist <= bf.speckFadeIn0 || dist >= speckMaxDist) return;

    const float nearFade = belt_detail::beltSmooth01((dist - bf.speckFadeIn0) / (bf.speckFadeIn1 - bf.speckFadeIn0));
    const float farFade = 1.0f - belt_detail::beltSmooth01((dist - speckFarFade0) / (speckMaxDist - speckFarFade0));
    const float visibility = nearFade * farFade;
    if (visibility <= 0.04f) return;

    const Vec toStar = unit(bf.starCenterView - posView, {0.0f, 1.0f, 0.0f});
    const Vec toCam = posView * (-1.0f / dist);
    const float phase = 0.42f + 0.58f * std::max(0.0f, dot(toStar, toCam));
    const float shadowMul = beltParentShadowMul(bf, posView, toStar);

    float ar = 150.0f, ag = 150.0f, ab = 150.0f;
    fragmentBaseAlbedo(icy, sSeed, ar, ag, ab);
    const float lit = std::min(1.25f, phase * shadowMul * (0.85f + 0.30f * clumpW));
    const Color col{
        std::clamp(static_cast<int>(ar * lit * bf.tr + 26.0f), 0, 255),
        std::clamp(static_cast<int>(ag * lit * bf.tg + 26.0f), 0, 255),
        std::clamp(static_cast<int>(ab * lit * bf.tb + 32.0f), 0, 255),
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
    BeltSpeckSetup sp{};
    sp.center = posView;
    sp.depth = dist;
    sp.x = static_cast<std::int16_t>(ix);
    sp.y = static_cast<std::int16_t>(iy);
    sp.colorNative = packNative(col);
    sp.alpha = static_cast<std::uint8_t>(alpha);
    sp.size = (sizeBoost > 0.65f && dist < bf.midRange * 0.65f && alpha >= 110) ? 2u : 1u;
    sp.parentWorld = static_cast<std::int8_t>(bf.parentWorld);
    sp.checkFrontRing = computeBeltFrontRing(job, game, bf.parentWorld, posView, dist, 1.0f);
    pushSpeckCapped(job, sp);
}

void emitBeltDistantAndMidSpecks(const BeltViewFrame& bf, const Survey& game, SpaceJob& job,
                                 float frustumCos, float frustumSin)
{
    const Belt& b = *bf.belt;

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
        const float clump = beltClumpFactor(bf.clumpBasis, b.clumpStrength, ux, uy);
        if (beltUnitRand(sh) > std::clamp(b.density * clump * 1.15f, 0.0f, 0.96f)) continue;
        const float rU = 0.08f + 0.84f * beltUnitRand(sh);
        const float r = b.innerRadius + (b.outerRadius - b.innerRadius) * rU;
        const float z = (beltUnitRand(sh) * 2.0f - 1.0f) * b.halfThickness * 0.82f;
        const bool icy = beltUnitRand(sh) < b.icyFraction;
        const float sizeBoost = beltUnitRand(sh);
        emitDistantBeltSpeck(bf, game, job, {ux * r, uy * r, z}, static_cast<std::uint32_t>(sh),
                             icy, clump, sizeBoost, bf.maxBeltDist, bf.farFade0);
    }

    // Tier 2: Mid-range approach cluster specks on a coarse 4x cellSize belt-local grid.
    // Inscribe tier2Range strictly inside the +-maxSpan coarse cell box so specks always
    // fade smoothly to zero before reaching the scan boundary (zero square-wall pops).
    const float coarseCs = b.cellSize * 4.0f;
    constexpr int maxSpan = 16;
    const float tier2Range = std::min(bf.midRange, static_cast<float>(maxSpan - 1) * coarseCs);
    if (bf.slabClear >= tier2Range) return;

    const float tier2FarFade0 = tier2Range * 0.72f;
    const float invCoarse = 1.0f / coarseCs;
    Vec bMin{}, bMax{};
    computeBeltFrustumAabb(bf, tier2Range, bMin, bMax);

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
    const float minCellDist = std::max(0.0f, bf.speckFadeIn0 - coarsePadR);
    const float maxMidSq = maxCellDist * maxCellDist;
    const float minMidSq = minCellDist * minCellDist;
    const float rInPad = std::max(0.0f, b.innerRadius - coarseCs);
    const float rOutPad = b.outerRadius + coarseCs;

    const int cxMid = belt_detail::beltFloorInt(bf.camLocal.x * invCoarse);
    const int cyMid = belt_detail::beltFloorInt(bf.camLocal.y * invCoarse);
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
                const Vec delta{mx - bf.camLocal.x, my - bf.camLocal.y, mz - bf.camLocal.z};
                const float dSq = dot(delta, delta);
                if (dSq > maxMidSq || dSq < minMidSq) continue;
                const float along = dot(delta, bf.fwdLocal);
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
                const float clump = beltClumpFactor(bf.clumpBasis, b.clumpStrength, lp.x * invRho, lp.y * invRho);
                if (beltUnitRand(ch) >= std::clamp(b.density * env * clump * 0.95f, 0.0f, 0.90f)) continue;
                const bool icy = beltUnitRand(ch) < b.icyFraction;
                const float sizeBoost = beltUnitRand(ch);
                emitDistantBeltSpeck(bf, game, job, lp, static_cast<std::uint32_t>(ch),
                                     icy, clump, sizeBoost, tier2Range, tier2FarFade0);
            }
        }
    }
}

void emitNearBeltSpeck(const BeltViewFrame& bf, const BeltFragment& frag, Vec centerView, float dist,
                       float effBoundR, float surfaceDist, float farT, float appPx,
                       const Survey& game, SpaceJob& job)
{
    if (centerView.z <= nearPlane) return;
    const float invZ = focal * fastRecipPos(centerView.z);
    const int ix = fastFloorInt(width * 0.5f + centerView.x * invZ);
    const int iy = fastFloorInt(height * 0.5f - centerView.y * invZ);
    if (static_cast<unsigned>(ix) >= static_cast<unsigned>(width) ||
        static_cast<unsigned>(iy) >= static_cast<unsigned>(height)) {
        return;
    }
    const Vec sunDirView = unit(bf.starCenterView - centerView, {0.0f, 1.0f, 0.0f});
    const Vec viewDir = dist > 1e-4f ? (centerView * (-1.0f / dist)) : Vec{0.0f, 0.0f, -1.0f};
    const float shadowMul = beltParentShadowMul(bf, centerView, sunDirView);
    float ar = 150.0f, ag = 150.0f, ab = 150.0f;
    fragmentBaseAlbedo(frag.icy, frag.seed, ar, ag, ab);
    const float phase = (0.38f + 0.62f * std::max(0.0f, dot(sunDirView, viewDir))) * shadowMul;
    const Color sc = shadeBeltSurface(frag.icy, ar, ag, ab, bf.tr, bf.tg, bf.tb, phase, 0.0f, 0.5f);
    const float speckFade = belt_detail::beltSmooth01(farT / 0.35f);
    const int alpha = std::clamp(static_cast<int>(220.0f * speckFade * shadowMul + 0.5f), 0, 224);
    if (alpha < 14) return;

    BeltSpeckSetup sp{};
    sp.center = centerView;
    sp.depth = surfaceDist;
    sp.x = static_cast<std::int16_t>(ix);
    sp.y = static_cast<std::int16_t>(iy);
    sp.colorNative = packNative(sc);
    sp.alpha = static_cast<std::uint8_t>(alpha);
    sp.size = appPx >= 1.5f ? 2u : 1u;
    sp.parentWorld = static_cast<std::int8_t>(bf.parentWorld);
    sp.checkFrontRing = computeBeltFrontRing(job, game, bf.parentWorld, centerView, surfaceDist, effBoundR);
    pushSpeckCapped(job, sp);
}

bool buildBeltFragmentPoly(const BeltViewFrame& bf, const BeltFragment& frag,
                           Vec centerView, float dist, float effRadius, float effBoundR,
                           float surfaceDist, double clock, const Survey& game,
                           SpaceJob& job, BeltFragmentSetup& out)
{
    const Vec sunDirView = unit(bf.starCenterView - centerView, {0.0f, 1.0f, 0.0f});
    const Vec viewDir = dist > 1e-4f ? (centerView * (-1.0f / dist)) : Vec{0.0f, 0.0f, -1.0f};
    const float shadowMul = beltParentShadowMul(bf, centerView, sunDirView);
    float ar = 150.0f, ag = 150.0f, ab = 150.0f;
    fragmentBaseAlbedo(frag.icy, frag.seed, ar, ag, ab);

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

    const Vec rX = bf.bRightView * uL.x + bf.bFwdView * uL.y + bf.bNormView * uL.z;
    const Vec rY = bf.bRightView * axisL.x + bf.bFwdView * axisL.y + bf.bNormView * axisL.z;
    const Vec rZ = bf.bRightView * vL.x + bf.bFwdView * vL.y + bf.bNormView * vL.z;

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
    if (!anyInFrontNear) return false;

    const Vec halfVec = unit(sunDirView + viewDir, sunDirView);
    const auto shadeFace = [&](Vec nOut, unsigned ti) -> std::uint16_t {
        const Vec faceN = unit(nOut, viewDir);
        const float ndotl = std::max(0.0f, dot(faceN, sunDirView)) * shadowMul;
        const float ndoth = std::max(0.0f, dot(faceN, halfVec));
        const float s2 = ndoth * ndoth;
        const float spec4 = s2 * s2 * shadowMul;
        const std::uint64_t fh = splitMix64(static_cast<std::uint64_t>(frag.seed) ^
                                            (static_cast<std::uint64_t>(ti) * 0x517cc1b727220a95ull));
        const float faceVar = static_cast<float>(fh >> 40) * (1.0f / 16777216.0f);
        return packNative(shadeBeltSurface(frag.icy, ar, ag, ab, bf.tr, bf.tg, bf.tb, ndotl, spec4, faceVar));
    };

    float minX = 1e9f, maxX = -1e9f;
    float minY = 1e9f, maxY = -1e9f;

    if (!anyBehindNear) {
        for (int vi = 0; vi < 12; ++vi) {
            projectBeltPoint(viewVerts[vi], out.vx[vi], out.vy[vi]);
            minX = std::min(minX, out.vx[vi]);
            maxX = std::max(maxX, out.vx[vi]);
            minY = std::min(minY, out.vy[vi]);
            maxY = std::max(maxY, out.vy[vi]);
        }
        const int boxL = std::max(0, fastFloorInt(minX));
        const int boxR = std::min(width, fastCeilInt(maxX));
        const int boxT = std::max(0, fastFloorInt(minY));
        const int boxB = std::min(height, fastCeilInt(maxY));
        if (boxL >= boxR || boxT >= boxB) return false;

        std::uint32_t frontMask = 0u;
        for (unsigned ti = 0u; ti < 20u; ++ti) {
            const unsigned i0 = kIcoTris[ti][0];
            const unsigned i1 = kIcoTris[ti][1];
            const unsigned i2 = kIcoTris[ti][2];
            const Vec nOut = cross(viewVerts[i1] - viewVerts[i0], viewVerts[i2] - viewVerts[i0]);
            if (dot(nOut, viewVerts[i0]) >= 0.0f) continue;
            const float area2 = (out.vx[i1] - out.vx[i0]) * (out.vy[i2] - out.vy[i0]) -
                                (out.vy[i1] - out.vy[i0]) * (out.vx[i2] - out.vx[i0]);
            if (std::abs(area2) <= 1e-4f) continue;
            out.triColor[ti] = shadeFace(nOut, ti);
            frontMask |= (1u << ti);
        }
        if (frontMask == 0u) return false;

        out.frontMask = frontMask;
        out.box = {boxL, boxT, boxR, boxB};
        out.center = centerView;
        out.surfaceDist = surfaceDist;
        out.clipStart = 0u;
        out.clipCount = 0u;
        out.parentWorld = static_cast<std::int8_t>(bf.parentWorld);
        out.checkFrontRing = computeBeltFrontRing(job, game, bf.parentWorld, centerView, surfaceDist, effBoundR);
        return true;
    }

    // Near-plane straddling boulder: clip each surviving front-facing 3D triangle against z = nearPlane
    // so close flyby boulders glide smoothly off viewport edges instead of popping out.
    const unsigned clipStart = job.beltClippedTriCount;
    unsigned clipCount = 0u;
    for (unsigned ti = 0u; ti < 20u; ++ti) {
        const Vec p0 = viewVerts[kIcoTris[ti][0]];
        const Vec p1 = viewVerts[kIcoTris[ti][1]];
        const Vec p2 = viewVerts[kIcoTris[ti][2]];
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

        const unsigned neededTris = static_cast<unsigned>(pCount - 2);
        if (job.beltClippedTriCount + neededTris > maxClippedBeltTris) {
            job.beltClippedTriCount = clipStart;
            return false;
        }

        const std::uint16_t colNative = shadeFace(nOut, ti);
        float px[4], py[4];
        for (int k = 0; k < pCount; ++k) {
            projectBeltPoint(poly[k], px[k], py[k]);
        }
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
    if (clipCount == 0u) return false;
    const int boxL = std::max(0, fastFloorInt(minX));
    const int boxR = std::min(width, fastCeilInt(maxX));
    const int boxT = std::max(0, fastFloorInt(minY));
    const int boxB = std::min(height, fastCeilInt(maxY));
    if (boxL >= boxR || boxT >= boxB) {
        job.beltClippedTriCount = clipStart;
        return false;
    }
    out.frontMask = 0u;
    out.box = {boxL, boxT, boxR, boxB};
    out.center = centerView;
    out.surfaceDist = surfaceDist;
    out.clipStart = static_cast<std::uint16_t>(clipStart);
    out.clipCount = static_cast<std::uint8_t>(clipCount);
    out.parentWorld = static_cast<std::int8_t>(bf.parentWorld);
    out.checkFrontRing = computeBeltFrontRing(job, game, bf.parentWorld, centerView, surfaceDist, effBoundR);
    return true;
}

void scanBeltNearFragments(const BeltViewFrame& bf, const Survey& game, SpaceJob& job,
                           double clock, float frustumCos, float frustumSin)
{
    const Belt& b = *bf.belt;
    if (bf.slabClear >= bf.nearRange) return;

    const float cs = b.cellSize;
    const float invCs = 1.0f / cs;
    Vec bMin{}, bMax{};
    computeBeltFrustumAabb(bf, bf.nearRange, bMin, bMax);

    const float zLim = b.halfThickness + cs * 0.5f;
    const int x0 = belt_detail::beltFloorInt((bMin.x - cs) * invCs);
    const int x1 = belt_detail::beltFloorInt((bMax.x + cs) * invCs);
    const int y0 = belt_detail::beltFloorInt((bMin.y - cs) * invCs);
    const int y1 = belt_detail::beltFloorInt((bMax.y + cs) * invCs);
    const int z0 = belt_detail::beltFloorInt(std::max(bMin.z - cs, -zLim) * invCs);
    const int z1 = belt_detail::beltFloorInt(std::min(bMax.z + cs, zLim) * invCs);
    const float maxDistSq = bf.nearRange * bf.nearRange;
    const float cellPadR = cs * 0.90f;
    const float maxCellDistSq = (bf.nearRange + cellPadR) * (bf.nearRange + cellPadR);

    for (int cz = z0; cz <= z1; ++cz) {
        for (int cy = y0; cy <= y1; ++cy) {
            for (int cx = x0; cx <= x1; ++cx) {
                const float mx = (static_cast<float>(cx) + 0.5f) * cs;
                const float my = (static_cast<float>(cy) + 0.5f) * cs;
                const float mz = (static_cast<float>(cz) + 0.5f) * cs;
                const Vec delta{mx - bf.camLocal.x, my - bf.camLocal.y, mz - bf.camLocal.z};
                const float dSq = dot(delta, delta);
                if (dSq > maxCellDistSq) continue;
                const float along = dot(delta, bf.fwdLocal);
                if (along < -cellPadR) continue;
                const float radialSq = dSq - along * along;
                const float coneLim = along * frustumSin + cellPadR;
                if (coneLim < 0.0f || radialSq * frustumCos * frustumCos > coneLim * coneLim) continue;

                BeltFragment frag{};
                if (!evalBeltCellFragment(b, cx, cy, cz, frag, &bf.clumpBasis)) continue;
                const Vec relFrag = frag.beltLocalPos - bf.camLocal;
                const float fDistSq = dot(relFrag, relFrag);
                if (fDistSq >= maxDistSq) continue;

                const Vec centerView = bf.beltCenterView + bf.bRightView * frag.beltLocalPos.x +
                                       bf.bFwdView * frag.beltLocalPos.y + bf.bNormView * frag.beltLocalPos.z;
                const float distSq = dot(centerView, centerView);
                const float dist = std::sqrt(distSq);
                if (dist >= bf.nearRange) continue;

                // Fixed-range smooth scale ramp across [0.72 * nearRange, nearRange] starting at 0.05*radius
                // ensures even large boulders enter via alpha-faded specks before crossing appPx >= 2.6 px.
                const float farT = belt_detail::beltSmooth01((bf.nearRange - dist) / bf.fadeSpan);
                const float effRadius = frag.radius * (0.05f + 0.95f * farT);
                const float effBoundR = frag.boundRadius * (0.05f + 0.95f * farT);
                if (sphereBounds(centerView, effBoundR).empty()) continue;

                const float pSurfSq = distSq - effBoundR * effBoundR;
                const float surfaceDist = pSurfSq > 0.0f ? std::sqrt(pSurfSq) : 0.0f;
                const float appPx = apparentDiameterPx(distSq, effBoundR);

                if (appPx < 2.6f) {
                    emitNearBeltSpeck(bf, frag, centerView, dist, effBoundR, surfaceDist, farT, appPx, game, job);
                    continue;
                }
                if (centerView.z + effBoundR <= nearPlane || dist <= effBoundR + 0.05f) continue;

                if (job.beltFragmentCount < maxActiveBeltFragments) {
                    if (buildBeltFragmentPoly(bf, frag, centerView, dist, effRadius, effBoundR, surfaceDist,
                                              clock, game, job, job.beltFragments[job.beltFragmentCount])) {
                        ++job.beltFragmentCount;
                    }
                    continue;
                }
                // Ultra-dense fallback: replace the farthest unclipped 3D fragment if this one is closer.
                unsigned worst = maxActiveBeltFragments;
                for (unsigned i = 0u; i < maxActiveBeltFragments; ++i) {
                    if (job.beltFragments[i].clipCount != 0u) continue;
                    if (worst == maxActiveBeltFragments ||
                        job.beltFragments[i].surfaceDist > job.beltFragments[worst].surfaceDist) {
                        worst = i;
                    }
                }
                if (worst < maxActiveBeltFragments && surfaceDist < job.beltFragments[worst].surfaceDist) {
                    BeltFragmentSetup tmp{};
                    if (buildBeltFragmentPoly(bf, frag, centerView, dist, effRadius, effBoundR, surfaceDist,
                                              clock, game, job, tmp)) {
                        job.beltFragments[worst] = tmp;
                    }
                }
            }
        }
    }
}

void prepareBeltsImpl(const Camera& cam, const Survey& game, SpaceJob& job)
{
    job.beltFragmentCount = 0u;
    job.beltClippedTriCount = 0u;
    job.beltSpeckCount = 0u;
    const unsigned bc = game.activeBeltCount();
    if (bc == 0u) return;

    const float frustumCos = 1.0f / std::sqrt(1.0f + kHalfW * kHalfW + kHalfH * kHalfH);
    const float frustumSin = std::sqrt(std::max(0.0f, 1.0f - frustumCos * frustumCos));
    const double clock = game.clock();

    for (unsigned bi = 0u; bi < bc; ++bi) {
        BeltViewFrame bf{};
        if (!makeBeltViewFrame(cam, game, game.belt(bi), bf)) continue;
        emitBeltDistantAndMidSpecks(bf, game, job, frustumCos, frustumSin);
        scanBeltNearFragments(bf, game, job, clock, frustumCos, frustumSin);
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
