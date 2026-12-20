#include "space_internal.h"

#include <algorithm>
#include <array>
#include <cmath>

namespace far_daylight::space_detail {
namespace {
using namespace scene;
using namespace procedural;

inline Rect unionRect(Rect a, Rect b)
{
    if (a.empty()) return b;
    if (b.empty()) return a;
    return {
        std::min(a.left, b.left),
        std::min(a.top, b.top),
        std::max(a.right, b.right),
        std::max(a.bottom, b.bottom),
    };
}

inline Rect expandRect(Rect r, int pad)
{
    if (r.empty()) return {};
    return {
        std::max(0, r.left - pad),
        std::max(0, r.top - pad),
        std::min(width, r.right + pad),
        std::min(height, r.bottom + pad),
    };
}

inline bool pointInRect(Rect r, int x, int y)
{
    return x >= r.left && x <= r.right && y >= r.top && y <= r.bottom;
}

inline int selectGlowStep(float featurePx, float step16Thresh, float step8Thresh, float step4Thresh)
{
    if (featurePx >= step16Thresh) return 16;
    if (featurePx >= step8Thresh) return 8;
    if (featurePx >= step4Thresh) return 4;
    return 2;
}

// Singularity-free closest distance z along segment [0, segLen] on line (origin + z * dir)
// to view ray (t * u, t >= nearPlane), where |u| == |dir| == 1.
inline float closestAxisDist(Vec u, Vec origin, Vec dir, float segLen)
{
    const float uc = dot(u, origin);
    const float dc = dot(dir, origin);
    const float k = dot(u, dir);
    const float denom = 1.0f - k * k;
    if (denom > 1e-4f) {
        const float invDen = fastRecipPos(denom);
        const float tBest = (uc - k * dc) * invDen;
        if (tBest >= nearPlane) {
            return std::clamp((k * uc - dc) * invDen, 0.0f, segLen);
        }
    }
    return std::clamp(k * nearPlane - dc, 0.0f, segLen);
}

void prepareCometImpl(const Camera& cam, const Survey& game, unsigned cometIndex, CometSetup& out)
{
    out.visible = false;
    const auto& comet = game.comet(cometIndex);
    const Vec center = cam.toView(comet.center - cam.position);
    const float act = std::clamp(comet.activity, 0.20f, 1.0f);
    const float scale = comet.tailScale > 0.0f ? comet.tailScale : 1.0f;

    const float comaRadius = comet.radius * (2.6f + 2.8f * act) * scale;
    const float ionLen = (320.0f + 580.0f * act) * scale;
    const float ionBaseR = comet.radius * (0.65f + 0.35f * act);
    constexpr float ionTan = 0.042f;
    const float dustLen = (240.0f + 440.0f * act) * scale;
    const float dustBaseR = comet.radius * (1.05f + 0.55f * act);
    const float dustSpreadR = dustLen * 0.145f;

    // Conservative bounding-sphere frustum check rejects off-screen comets before tail projection.
    const float maxReach = std::max(
        comaRadius,
        std::max(ionLen + ionBaseR + ionLen * ionTan,
                 dustLen + dustBaseR + dustSpreadR));
    const float coarseR = maxReach + 5.0f * pixelAngle * std::max(nearPlane, center.z + maxReach);
    if (sphereBounds(center, coarseR).empty()) return;

    const float distSq = dot(center, center);
    const float dist = std::sqrt(distSq);

    const Vec sun = cam.toView(game.cometStarLight(cometIndex));
    const Vec ionDir = unit(sun * -1.0f, {0.0f, 0.0f, 1.0f});
    const Vec wakeRaw = cam.toView(comet.velocityDir * -1.0f);
    Vec wakePerp = wakeRaw - ionDir * dot(wakeRaw, ionDir);
    const float wpLenSq = dot(wakePerp, wakePerp);
    if (wpLenSq > 1e-4f) {
        wakePerp = wakePerp * invSqrt(wpLenSq);
    } else {
        const Vec fb = std::abs(ionDir.y) < 0.9f ? Vec{0.0f, 1.0f, 0.0f} : Vec{1.0f, 0.0f, 0.0f};
        wakePerp = unit(cross(fb, ionDir), {1.0f, 0.0f, 0.0f});
    }
    const Vec ionPerpU = wakePerp;
    const Vec ionPerpV = unit(cross(ionDir, ionPerpU), {0.0f, 1.0f, 0.0f});

    // Quadratic dust centerline P(s) = center + dustA*s + dustB*s^2 curving from near anti-solar
    // (d0) into the orbital wake (d1) for a broad sunlit amber dust fan distinct from the straight blue ion beam.
    const Vec d0 = unit(ionDir * 0.94f + wakePerp * 0.34f, ionDir);
    const Vec d1 = unit(ionDir * 0.56f + wakePerp * 0.83f, wakePerp);

    const Vec dustA = d0 * dustLen;
    const Vec dustB = (d1 - d0) * (0.5f * dustLen);
    const Vec dustMidOff = dustA * 0.5f + dustB * 0.25f;
    const Vec dustEndOff = dustA + dustB;
    const Vec dustSeg1 = dustEndOff - dustMidOff;
    const float dustLen0 = std::max(1.0f, magnitude(dustMidOff));
    const float dustLen1 = std::max(1.0f, magnitude(dustSeg1));
    const Vec dustDir0 = dustMidOff * (1.0f / dustLen0);
    const Vec dustDir1 = dustSeg1 * (1.0f / dustLen1);
    const Vec dustChordDir = unit(dustEndOff, d0);

    const Rect nucleusBox = sphereBounds(center, comet.radius);
    const Rect comaBox = sphereBounds(center, comaRadius);

    // Clip each sub-segment's inflated tapered tube against nearPlane and all 4 expanded frustum
    // planes (Cyrus-Beck) so grazing or off-axis tails poking into screen edges never clip.
    constexpr float halfW = width * 0.5f / focal;
    constexpr float halfH = height * 0.5f / focal;
    const float invNormW = std::sqrt(1.0f + halfW * halfW);
    const float invNormH = std::sqrt(1.0f + halfH * halfH);
    struct FrustumPlane {
        Vec n;
        float rScale;
    };
    const FrustumPlane frustumPlanes[4]{
        {{ 1.0f,  0.0f, halfW}, invNormW},
        {{-1.0f,  0.0f, halfW}, invNormW},
        {{ 0.0f,  1.0f, halfH}, invNormH},
        {{ 0.0f, -1.0f, halfH}, invNormH},
    };
    auto includeSegmentBounds = [&](Rect& box, float& maxPx, Vec p0, float r0, Vec p1, float r1, float sagPad) {
        const float clipR0 = r0 + sagPad + 2.0f * pixelAngle * std::max(nearPlane, p0.z);
        const float clipR1 = r1 + sagPad + 2.0f * pixelAngle * std::max(nearPlane, p1.z);
        float tLo = 0.0f;
        float tHi = 1.0f;
        auto clipHalfSpace = [&](float g0, float g1) -> bool {
            if (g0 < 0.0f && g1 < 0.0f) return false;
            const float dg = g1 - g0;
            if (g0 < 0.0f && dg > 1e-6f) {
                tLo = std::max(tLo, -g0 / dg);
            } else if (g1 < 0.0f && dg < -1e-6f) {
                tHi = std::min(tHi, -g0 / dg);
            }
            return tLo <= tHi;
        };
        if (!clipHalfSpace(p0.z + clipR0 - nearPlane, p1.z + clipR1 - nearPlane)) return;
        for (const auto& fp : frustumPlanes) {
            if (!clipHalfSpace(dot(p0, fp.n) + clipR0 * fp.rScale,
                               dot(p1, fp.n) + clipR1 * fp.rScale)) {
                return;
            }
        }
        const Vec seg = p1 - p0;
        auto addAt = [&](float t) {
            const Vec p = p0 + seg * t;
            const float r = r0 + (r1 - r0) * t;
            const float clipR = clipR0 + (clipR1 - clipR0) * t;
            const float padR = clipR + 0.5f * pixelAngle * std::max(nearPlane, p.z) + 0.05f;
            const Rect sb = sphereBounds(p, padR);
            box = unionRect(box, sb);
            if (!sb.empty()) {
                maxPx = std::max(maxPx, apparentDiameterPx(dot(p, p), r));
            }
        };
        addAt(tLo);
        if (tHi > tLo + 1e-4f) {
            addAt(tHi);
            addAt(0.5f * (tLo + tHi));
        }
        const float segSq = dot(seg, seg);
        if (segSq > 1e-4f) {
            // Closest point on visible sub-segment to camera captures camera-grazing / interior tubes.
            const float tClose = std::clamp(-dot(p0, seg) / segSq, tLo, tHi);
            if (tClose > tLo + 1e-4f && tClose < tHi - 1e-4f) {
                addAt(tClose);
            }
        }
        if (std::abs(seg.z) > 1e-4f) {
            const float tNear = (nearPlane - p0.z) / seg.z;
            if (tNear > tLo + 1e-4f && tNear < tHi - 1e-4f) {
                addAt(tNear);
            }
        }
    };

    Rect ionBox{};
    float ionMaxPx = 0.0f;
    {
        Vec prevP = center;
        float prevR = ionBaseR;
        for (int i = 1; i <= 6; ++i) {
            const float z = (static_cast<float>(i) * (1.0f / 6.0f)) * ionLen;
            const Vec p = center + ionDir * z;
            const float r = ionBaseR + z * ionTan;
            includeSegmentBounds(ionBox, ionMaxPx, prevP, prevR, p, r, 0.0f);
            prevP = p;
            prevR = r;
        }
    }
    ionBox = expandRect(ionBox, 2);

    Rect dustBox{};
    float dustMaxPx = 0.0f;
    {
        const float dustSagPad = 0.0025f * dustLen;
        Vec prevP = center;
        float prevR = dustBaseR;
        for (int i = 1; i <= 6; ++i) {
            const float s = static_cast<float>(i) * (1.0f / 6.0f);
            const Vec p = center + dustA * s + dustB * (s * s);
            const float r = dustBaseR + s * dustSpreadR;
            includeSegmentBounds(dustBox, dustMaxPx, prevP, prevR, p, r, dustSagPad);
            prevP = p;
            prevR = r;
        }
    }
    dustBox = expandRect(dustBox, 2);

    const bool nucleusVisible = !nucleusBox.empty();
    const bool comaVisible = !comaBox.empty();
    const bool ionVisible = !ionBox.empty();
    const bool dustVisible = !dustBox.empty();
    if (!nucleusVisible && !comaVisible && !ionVisible && !dustVisible) return;

    const float edgeScale = dist * comet.radius * pixelAngle;
    const float alongMargin2 = 0.70710678f * dist * pixelAngle;

    out.center = center;
    out.sun = sun;
    out.ionDir = ionDir;
    out.ionPerpU = ionPerpU;
    out.ionPerpV = ionPerpV;
    out.dustA = dustA;
    out.dustB = dustB;
    out.dustDir0 = dustDir0;
    out.dustDir1 = dustDir1;
    out.bodyRightView = cam.toView(comet.bodyRight);
    out.bodyUpView = cam.toView(comet.bodyUp);
    out.bodyFwdView = cam.toView(comet.bodyForward);
    out.nucleusBox = nucleusBox;
    out.comaBox = comaBox;
    out.ionBox = ionBox;
    out.dustBox = dustBox;
    out.distSq = distSq;
    out.globe = comet.radius * comet.radius - distSq;
    out.invRadius = 1.0f / comet.radius;
    out.comaRadius = comaRadius;
    out.invComaR2 = 1.0f / (comaRadius * comaRadius);
    out.comaTerm = comaRadius * comaRadius - distSq;
    out.ionLen = ionLen;
    out.invIonLen = 1.0f / ionLen;
    out.ionBaseR = ionBaseR;
    out.ionTan = ionTan;
    out.dustLen0 = dustLen0;
    out.dustLen1 = dustLen1;
    out.invDustLen0Half = 0.5f / dustLen0;
    out.invDustLen1Half = 0.5f / dustLen1;
    out.dustBaseR = dustBaseR;
    out.dustSpreadR = dustSpreadR;
    out.activity = act;
    out.edgeMargin2 = 1.48f * edgeScale;
    out.alongMargin2 = alongMargin2;
    out.ionStepPx = ionMaxPx;
    out.dustStepPx = dustMaxPx;
    out.seed = comet.seed;
    out.visible = true;
    out.nucleusVisible = nucleusVisible;
    out.comaVisible = comaVisible;
    out.ionVisible = ionVisible;
    out.dustVisible = dustVisible;
    const float invDist = dist > 1e-3f ? (1.0f / dist) : 0.0f;
    const float ionFg = smooth(0.0f, 0.35f, -dot(ionDir, center) * invDist);
    const float dustToward = std::max(-dot(dustDir0, center), -dot(dustChordDir, center)) * invDist;
    const float dustFg = smooth(0.0f, 0.35f, dustToward);
    out.ionFgWeight = static_cast<std::uint8_t>(std::clamp(static_cast<int>(ionFg * 255.0f + 0.5f), 0, 255));
    out.dustFgWeight = static_cast<std::uint8_t>(std::clamp(static_cast<int>(dustFg * 255.0f + 0.5f), 0, 255));
    out.nucleusSafe = dist > comet.radius + nearPlane * 2.0f;
}

struct GlowRgb {
    std::uint8_t r, g, b;
};

inline GlowRgb packGlow(float r, float g, float b)
{
    return {
        static_cast<std::uint8_t>(std::clamp(static_cast<int>(r + 0.5f), 0, 255)),
        static_cast<std::uint8_t>(std::clamp(static_cast<int>(g + 0.5f), 0, 255)),
        static_cast<std::uint8_t>(std::clamp(static_cast<int>(b + 0.5f), 0, 255)),
    };
}

inline GlowRgb addGlow(GlowRgb a, GlowRgb b)
{
    return {
        static_cast<std::uint8_t>(std::min(255, static_cast<int>(a.r) + static_cast<int>(b.r))),
        static_cast<std::uint8_t>(std::min(255, static_cast<int>(a.g) + static_cast<int>(b.g))),
        static_cast<std::uint8_t>(std::min(255, static_cast<int>(a.b) + static_cast<int>(b.b))),
    };
}

inline float evalIonPoint(const CometSetup& c, Vec u, float z, float k, float& outCore)
{
    const Vec qPt = c.center + c.ionDir * z;
    const float rPhys = c.ionBaseR + z * c.ionTan;
    float tRay = dot(u, qPt);
    if (tRay + rPhys <= nearPlane) return 0.0f;
    if (tRay < nearPlane) tRay = nearPlane;
    const Vec perp = qPt - u * tRay;
    const float d2 = dot(perp, perp);
    const float rMin = 1.35f * pixelAngle * tRay;
    const float rEff = std::max(rPhys, rMin);
    const float rEffSq = rEff * rEff;
    if (d2 >= rEffSq) return 0.0f;
    const float rho2 = d2 * fastRecipPos(rEffSq);
    const float oneMinusRho = 1.0f - rho2;
    const float s = z * c.invIonLen;
    const float sIn = 0.42f + 0.58f * smooth(0.0f, 0.06f, s);
    const float sFade = sIn * (1.0f - s) * (1.0f - s);
    float streamer = 1.0f;
    if (d2 > 1e-4f) {
        const float invD = invSqrt(d2);
        const float ax = dot(perp, c.ionPerpU) * invD;
        const float ay = dot(perp, c.ionPerpV) * invD;
        const float cos2 = ax * ax - ay * ay;
        const float sin3 = (3.0f * ax * ax - ay * ay) * ay;
        const float radialMod = std::min(1.0f, rho2 * 6.0f);
        streamer = 1.0f + 0.14f * radialMod * (0.65f * cos2 + 0.35f * sin3);
    }
    const float pathBoost = std::min(1.55f, invSqrt(std::max(0.38f, 1.0f - k * k)));
    const float aaScale = (rPhys < rEff) ? (rPhys * fastRecipPos(rEff)) : 1.0f;
    const float inten = std::clamp(
        oneMinusRho * oneMinusRho * sFade * pathBoost * aaScale * streamer * (0.42f + 0.58f * c.activity) * 0.72f,
        0.0f, 1.0f);
    outCore = oneMinusRho * (1.0f - 0.52f * s);
    return inten;
}

inline GlowRgb evalIonSample(const CometSetup& c, Vec u)
{
    const float k = dot(u, c.ionDir);
    const float dc = dot(c.ionDir, c.center);
    const float zNear = std::clamp(k * nearPlane - dc, 0.0f, c.ionLen);
    const float zBest = closestAxisDist(u, c.center, c.ionDir, c.ionLen);
    float bestCore = 0.0f;
    float bestInten = evalIonPoint(c, u, zBest, k, bestCore);
    // For down-tail rays (k > 0), closest Euclidean approach can jump downstream toward the fading
    // tip (s -> 1); also evaluate the upstream half-cone crossing clamped to [zNear, zBest].
    // For up-tail rays (k < 0), parallel/diverging rays clamp at the faint downstream zNear; also
    // evaluate the brighter upstream cone crossing along [zPeak, zBest].
    const float zPeak = 0.06f * c.ionLen;
    if (k > 0.0f && zBest > zNear + 1.0f) {
        const float sinT = fastSqrtPos(std::max(0.0f, 1.0f - k * k));
        const float zBack = std::clamp(
            (zBest * sinT - 0.5f * c.ionBaseR) * fastRecipPos(sinT + 0.5f * c.ionTan),
            zNear, zBest);
        if (zBack < zBest - 1.0f) {
            float backCore = 0.0f;
            const float backInten = evalIonPoint(c, u, zBack, k, backCore);
            if (backInten > bestInten) {
                bestInten = backInten;
                bestCore = backCore;
            }
        }
    } else if (k < 0.0f && zBest > zPeak + 1.0f) {
        const Vec qBest = c.center + c.ionDir * zBest;
        const float tBest = std::max(nearPlane, dot(u, qBest));
        const Vec pBest = qBest - u * tBest;
        const float dBest = fastSqrtPos(dot(pBest, pBest));
        const float sinT = fastSqrtPos(std::max(0.0f, 1.0f - k * k));
        const float zUp = std::clamp(
            (dBest + zBest * sinT - 0.60f * c.ionBaseR) * fastRecipPos(sinT + 0.60f * c.ionTan),
            zPeak, zBest);
        if (zUp < zBest - 1.0f) {
            float upCore = 0.0f;
            const float upInten = evalIonPoint(c, u, zUp, k, upCore);
            if (upInten > bestInten) {
                bestInten = upInten;
                bestCore = upCore;
            }
        }
    }
    // Check the bright proximal peak (s = 0.06) so axial rays looking down-tail or back toward the
    // nucleus never miss the brightest foreground/mid-tail core.
    {
        float peakCore = 0.0f;
        const float peakInten = evalIonPoint(c, u, zPeak, k, peakCore);
        if (peakInten > bestInten) {
            bestInten = peakInten;
            bestCore = peakCore;
        }
    }
    if (bestInten <= 0.004f) return {0, 0, 0};
    return packGlow((24.0f + 112.0f * bestCore) * bestInten,
                    (116.0f + 112.0f * bestCore) * bestInten,
                    (238.0f + 17.0f * bestCore) * bestInten);
}

inline float evalDustPoint(const CometSetup& c, Vec u, float s, float& outCore)
{
    const Vec qPt = c.center + c.dustA * s + c.dustB * (s * s);
    const float rPhys = c.dustBaseR + s * c.dustSpreadR;
    float tRay = dot(u, qPt);
    if (tRay + rPhys <= nearPlane) return 0.0f;
    if (tRay < nearPlane) tRay = nearPlane;
    const Vec perp = qPt - u * tRay;
    const float d2 = dot(perp, perp);
    const float rMin = 1.45f * pixelAngle * tRay;
    const float rEff = std::max(rPhys, rMin);
    const float rEffSq = rEff * rEff;
    if (d2 >= rEffSq) return 0.0f;
    const float rho2 = d2 * fastRecipPos(rEffSq);
    const float oneMinusRho = 1.0f - rho2;
    const float rad = oneMinusRho * fastSqrtPos(oneMinusRho);
    const float sIn = 0.25f + 0.75f * smooth(0.0f, 0.10f, s);
    const float sFade = sIn * (1.0f - s) * (1.0f - s);
    const float aaScale = (rPhys < rEff) ? (rPhys * fastRecipPos(rEff)) : 1.0f;
    const float inten = std::clamp(
        rad * sFade * aaScale * (0.36f + 0.64f * c.activity) * 0.62f,
        0.0f, 1.0f);
    outCore = oneMinusRho * (1.0f - 0.45f * s);
    return inten;
}

inline void evalDustHalf(const CometSetup& c, Vec u, Vec origin, Vec dir, float segLen,
                         float invLenHalf, float sBase, float rBase, float rSlope,
                         float& bestInten, float& bestCore)
{
    const float k = dot(u, dir);
    const float dc = dot(dir, origin);
    const float zNear = std::clamp(k * nearPlane - dc, 0.0f, segLen);
    const float zBest = closestAxisDist(u, origin, dir, segLen);

    // Conservative half-chord distance bound skips distant off-half tangent refinement.
    const Vec qChord = origin + dir * zBest;
    const float tChord = std::max(nearPlane, dot(u, qChord));
    const Vec perpChord = qChord - u * tChord;
    const float rBound = rBase + segLen * (rSlope + 0.07f) + 1.45f * pixelAngle * (tChord + segLen);
    if (dot(perpChord, perpChord) >= rBound * rBound) return;

    // One tangent-line KKT Newton projection onto quadratic centerline P(s) = C + A*s + B*s^2.
    float s = sBase + zBest * invLenHalf;
    const Vec p0 = c.center + c.dustA * s + c.dustB * (s * s);
    const Vec tang = c.dustA + c.dustB * (2.0f * s);
    const float tangSq = dot(tang, tang);
    if (tangSq > 1e-4f) {
        const float invT = invSqrt(tangSq);
        const Vec tDir = tang * invT;
        const float kt = dot(u, tDir);
        const float dtDen = 1.0f - kt * kt;
        const float up = dot(u, p0);
        const float tp = dot(tDir, p0);
        float dz = kt * nearPlane - tp;
        if (dtDen > 1e-3f) {
            const float invDt = fastRecipPos(dtDen);
            if ((up - kt * tp) * invDt >= nearPlane) {
                dz = (kt * up - tp) * invDt;
            }
        }
        s = std::clamp(s + std::clamp(dz * invT, -0.25f, 0.25f), 0.0f, 1.0f);
    }
    float core = 0.0f;
    const float inten = evalDustPoint(c, u, s, core);
    if (inten > bestInten) {
        bestInten = inten;
        bestCore = core;
    }

    // For down-tail rays (k > 0), also evaluate the upstream half-cone crossing on this half-chord.
    if (k > 0.0f && zBest > zNear + 1.0f) {
        const float sinT = fastSqrtPos(std::max(0.0f, 1.0f - k * k));
        const float zBack = std::clamp(
            (zBest * sinT - 0.5f * rBase) * fastRecipPos(sinT + 0.5f * rSlope),
            zNear, zBest);
        if (zBack < zBest - 1.0f) {
            float backCore = 0.0f;
            const float backInten = evalDustPoint(c, u, sBase + zBack * invLenHalf, backCore);
            if (backInten > bestInten) {
                bestInten = backInten;
                bestCore = backCore;
            }
        }
    }
    // Sample bright curve anchors (s = 0.11 proximal peak & s = 0.25 bow midpoint on half 0;
    // s = 0.50 seam on half 1) so axial rays looking down-tail or back across the curved bow
    // never under-sample foreground or mid-curve dust.
    auto tryAnchor = [&](float sAnc) {
        float ancCore = 0.0f;
        const float ancInten = evalDustPoint(c, u, sAnc, ancCore);
        if (ancInten > bestInten) {
            bestInten = ancInten;
            bestCore = ancCore;
        }
    };
    if (sBase == 0.0f) {
        tryAnchor(0.11f);
        tryAnchor(0.25f);
    } else {
        tryAnchor(sBase);
    }
}

inline GlowRgb evalDustSample(const CometSetup& c, Vec u)
{
    const float rMid = c.dustBaseR + 0.5f * c.dustSpreadR;
    const float slope0 = c.dustSpreadR * c.invDustLen0Half;
    const float slope1 = c.dustSpreadR * c.invDustLen1Half;
    float bestInten = 0.0f;
    float bestCore = 0.0f;
    evalDustHalf(c, u, c.center, c.dustDir0, c.dustLen0, c.invDustLen0Half,
                 0.0f, c.dustBaseR, slope0, bestInten, bestCore);
    const Vec dustMid = c.center + c.dustDir0 * c.dustLen0;
    evalDustHalf(c, u, dustMid, c.dustDir1, c.dustLen1, c.invDustLen1Half,
                 0.5f, rMid, slope1, bestInten, bestCore);
    if (bestInten <= 0.004f) return {0, 0, 0};
    return packGlow((208.0f + 47.0f * bestCore) * bestInten,
                    (124.0f + 92.0f * bestCore) * bestInten,
                    (54.0f + 96.0f * bestCore) * bestInten);
}

inline GlowRgb evalComaSample(const CometSetup& c, Vec u)
{
    const float uc = dot(u, c.center);
    const float disc = uc * uc + c.comaTerm;
    if (disc <= 0.0f) return {0, 0, 0};
    const float halfChord = fastSqrtPos(disc);
    const float sExit = uc + halfChord;
    if (sExit <= nearPlane) return {0, 0, 0};
    const float sEnter = std::max(nearPlane, uc - halfChord);
    const float pathWeight = std::min(1.0f, (sExit - sEnter) * fastRecipPos(c.comaRadius * 1.55f));
    const float bSq = uc >= 0.0f ? std::max(0.0f, c.distSq - uc * uc) : c.distSq;
    const float taper = std::clamp(1.0f - bSq * c.invComaR2, 0.0f, 1.0f);
    if (taper <= 0.0f) return {0, 0, 0};
    const Vec pClose = uc >= 0.0f ? (u * uc - c.center) : (c.center * -1.0f);
    const float sunDot = std::clamp(dot(pClose, c.sun) * fastRecipPos(c.comaRadius), -0.6f, 1.0f);
    const float sunBias = 0.85f + 0.25f * sunDot;
    const float rad = taper * taper * (0.32f + 0.68f * taper);
    const float inten = std::clamp(
        rad * pathWeight * sunBias * (0.46f + 0.54f * c.activity) * 0.72f,
        0.0f, 1.0f);
    if (inten <= 0.004f) return {0, 0, 0};
    const float core = taper * taper;
    return packGlow((76.0f + 148.0f * core) * inten,
                    (164.0f + 78.0f * core) * inten,
                    (244.0f + 11.0f * core) * inten);
}

template<int Step, bool Native>
FAR_DAYLIGHT_ALWAYS_INLINE void blendGlowTileImpl(std::uint16_t* span, std::uint32_t pa, std::uint32_t pb,
                                                  std::uint32_t pc, std::uint32_t pd, int y)
{
    static_assert(Step == 2 || Step == 4 || Step == 8 || Step == 16, "unexpected comet glow tile step");
    // Pre-bias corners into Q8 RGB565 over spaceColor and cap at maxChannel*256+31 so adding the
    // 2x2 Bayer threshold (32..224) stays strictly within 5/6-bit RGB565 range without per-pixel clamps.
    auto toBgR = [](std::uint32_t p) -> int {
        return std::min(31 * 256 + 31, spaceRed * 256 + (static_cast<int>((p >> 16) & 255u) << 5));
    };
    auto toBgG = [](std::uint32_t p) -> int {
        return std::min(63 * 256 + 31, spaceGreen * 256 + (static_cast<int>((p >> 8) & 255u) << 6));
    };
    auto toBgB = [](std::uint32_t p) -> int {
        return std::min(31 * 256 + 31, spaceBlue * 256 + (static_cast<int>(p & 255u) << 5));
    };
    const int ar = toBgR(pa), ag = toBgG(pa), ab = toBgB(pa);
    const int br = toBgR(pb), bg = toBgG(pb), bb = toBgB(pb);
    const int cr = toBgR(pc), cg = toBgG(pc), cb = toBgB(pc);
    const int dr0 = toBgR(pd), dg0 = toBgG(pd), db0 = toBgB(pd);

    constexpr int axisScale = 2 * Step;
    constexpr int shift = (Step == 16) ? 10 : ((Step == 8) ? 8 : ((Step == 4) ? 6 : 4));
    const int dlr = cr - ar, dlg = cg - ag, dlb = cb - ab;
    const int drr = dr0 - br, drg = dg0 - bg, drb = db0 - bb;
    int lr = ar * axisScale + dlr, lg = ag * axisScale + dlg, lb = ab * axisScale + dlb;
    int rr = br * axisScale + drr, rg = bg * axisScale + drg, rb = bb * axisScale + drb;
    const int stepLr = 2 * dlr, stepLg = 2 * dlg, stepLb = 2 * dlb;
    const int stepRr = 2 * drr, stepRg = 2 * drg, stepRb = 2 * drb;

    const std::uint16_t bgPx = encodeColor<Native>(spaceColor);
    const std::uint32_t bgPair = static_cast<std::uint32_t>(bgPx) | (static_cast<std::uint32_t>(bgPx) << 16);
    const bool aligned = (reinterpret_cast<std::uintptr_t>(span) & 3u) == 0;

    auto blendOver = [bgPx](std::uint16_t px, int rQ8, int gQ8, int bQ8, int round) -> std::uint16_t {
        if (px == bgPx) {
            return encodeRgb565<Native>((rQ8 + round) >> 8, (gQ8 + round) >> 8, (bQ8 + round) >> 8);
        }
        const int base = decodeRgb565<Native>(px);
        const int r = std::clamp((base >> 11) + (((rQ8 + round) >> 8) - spaceRed), 0, 31);
        const int g = std::clamp(((base >> 5) & 63) + (((gQ8 + round) >> 8) - spaceGreen), 0, 63);
        const int b = std::clamp((base & 31) + (((bQ8 + round) >> 8) - spaceBlue), 0, 31);
        return encodeRgb565<Native>(r, g, b);
    };

    for (int dy = 0; dy < Step; ++dy, lr += stepLr, lg += stepLg, lb += stepLb,
                                       rr += stepRr, rg += stepRg, rb += stepRb, span += width) {
        const int gy = y + dy;
        const int dEven = (gy & 1) ? 224 : 32;
        const int dOdd = (gy & 1) ? 96 : 160;
        const int dEvenS = dEven << shift;
        const int dOddS = dOdd << shift;
        const int dr = rr - lr, dg = rg - lg, db = rb - lb;
        int pr = lr * axisScale + dr, pg = lg * axisScale + dg, pbv = lb * axisScale + db;
        const int sr = 2 * dr, sg = 2 * dg, sb = 2 * db;
        if (aligned) {
            auto* out32 = reinterpret_cast<SpaceU32*>(__builtin_assume_aligned(span, 4));
            constexpr int pairs = Step >> 1;
            constexpr int rShift = shift + 8 - 11;
            constexpr int gShift = shift + 8 - 5;
            constexpr int bShift = shift + 8;
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC unroll 1
#endif
            for (int k = 0; k < pairs; ++k) {
                const std::uint32_t cur = out32[k];
                if (cur == bgPair) {
                    const int pr0 = pr + dEvenS, pg0 = pg + dEvenS, pb0 = pbv + dEvenS;
                    pr += sr; pg += sg; pbv += sb;
                    const int pr1 = pr + dOddS, pg1 = pg + dOddS, pb1 = pbv + dOddS;
                    pr += sr; pg += sg; pbv += sb;
                    static_assert(rShift >= 0, "comet glow shift must cover RGB565 red bit position");
                    auto packFast = [](int rq, int gq, int bq) -> std::uint16_t {
                        const auto raw = static_cast<std::uint16_t>(
                            ((static_cast<std::uint32_t>(rq) >> rShift) & 0xf800u) |
                            ((static_cast<std::uint32_t>(gq) >> gShift) & 0x07e0u) |
                            (static_cast<std::uint32_t>(bq) >> bShift));
                        return Native ? raw : __builtin_bswap16(raw);
                    };
                    const std::uint16_t p0 = packFast(pr0, pg0, pb0);
                    const std::uint16_t p1 = packFast(pr1, pg1, pb1);
                    out32[k] = static_cast<std::uint32_t>(p0) | (static_cast<std::uint32_t>(p1) << 16);
                } else {
                    const int r0 = pr >> shift, g0 = pg >> shift, b0 = pbv >> shift;
                    pr += sr; pg += sg; pbv += sb;
                    const int r1 = pr >> shift, g1 = pg >> shift, b1 = pbv >> shift;
                    pr += sr; pg += sg; pbv += sb;
                    const std::uint16_t p0 = blendOver(static_cast<std::uint16_t>(cur & 0xffffu), r0, g0, b0, dEven);
                    const std::uint16_t p1 = blendOver(static_cast<std::uint16_t>(cur >> 16), r1, g1, b1, dOdd);
                    out32[k] = static_cast<std::uint32_t>(p0) | (static_cast<std::uint32_t>(p1) << 16);
                }
            }
        } else {
            const int dToggle = dEven ^ dOdd;
            int round = dEven;
            for (int dx = 0; dx < Step; ++dx, pr += sr, pg += sg, pbv += sb, round ^= dToggle) {
                span[dx] = blendOver(span[dx], pr >> shift, pg >> shift, pbv >> shift, round);
            }
        }
    }
}

#if defined(__GNUC__) || defined(__clang__)
FAR_DAYLIGHT_IRAM __attribute__((noinline))
#endif
void blendGlowTile16Native(std::uint16_t* span, std::uint32_t pa, std::uint32_t pb,
                           std::uint32_t pc, std::uint32_t pd, int y)
{
    blendGlowTileImpl<16, true>(span, pa, pb, pc, pd, y);
}

#if defined(__GNUC__) || defined(__clang__)
FAR_DAYLIGHT_IRAM __attribute__((noinline))
#endif
void blendGlowTile8Native(std::uint16_t* span, std::uint32_t pa, std::uint32_t pb,
                          std::uint32_t pc, std::uint32_t pd, int y)
{
    blendGlowTileImpl<8, true>(span, pa, pb, pc, pd, y);
}

template<int Step, bool Native>
inline void blendGlowTile(std::uint16_t* span, std::uint32_t pa, std::uint32_t pb,
                          std::uint32_t pc, std::uint32_t pd, int y)
{
    if constexpr (Native && Step == 16) {
        blendGlowTile16Native(span, pa, pb, pc, pd, y);
    } else if constexpr (Native && Step == 8) {
        blendGlowTile8Native(span, pa, pb, pc, pd, y);
    } else {
        blendGlowTileImpl<Step, Native>(span, pa, pb, pc, pd, y);
    }
}

struct GlowPass {
    const CometSetup* c;
    bool incComa;
    bool incDust;
    bool incIon;

    inline GlowRgb operator()(int px, int py, Vec u) const
    {
        GlowRgb sum{0, 0, 0};
        if (incDust && pointInRect(c->dustBox, px, py)) sum = addGlow(sum, evalDustSample(*c, u));
        if (incIon && pointInRect(c->ionBox, px, py)) sum = addGlow(sum, evalIonSample(*c, u));
        if (incComa && pointInRect(c->comaBox, px, py)) sum = addGlow(sum, evalComaSample(*c, u));
        return sum;
    }
};

template<int Step, bool Native>
void renderGlowGrid(Rect box, const CometSetup* occluder, const GlowPass& evalFn,
                    std::uint16_t* dst, int stripY0, int stripY1, int yOffset)
{
    static_assert(Step == 2 || Step == 4 || Step == 8 || Step == 16, "unexpected comet glow tile step");
    static_assert(width % Step == 0 && height % Step == 0 && bandHeight % Step == 0,
                  "comet glow step must divide viewport and bandHeight");
    const int xGrid0 = box.left & ~(Step - 1);
    const int xGrid1 = std::min(width, (box.right + Step - 1) & ~(Step - 1));
    const int yGridTop = box.top & ~(Step - 1);
    const int yGridBot = std::min(height, (box.bottom + Step - 1) & ~(Step - 1));
    const int yStart = std::max(yGridTop, stripY0);
    const int yEnd = std::min(yGridBot, stripY1);
    if (yStart >= yEnd || xGrid0 >= xGrid1) return;

    const bool checkOcc = occluder && occluder->nucleusVisible && occluder->nucleusSafe &&
                          occluder->nucleusBox.bottom > yStart && occluder->nucleusBox.top < yEnd &&
                          occluder->nucleusBox.right > xGrid0 && occluder->nucleusBox.left < xGrid1;
    const float occMargin = checkOcc ? (occluder->edgeMargin2 * (static_cast<float>(Step) * 0.55f)) : 0.0f;

    struct GridSample {
        std::uint8_t r, g, b, occ;
    };
    auto packSample = [](const GridSample& s) -> std::uint32_t {
        return (static_cast<std::uint32_t>(s.r) << 16) |
               (static_cast<std::uint32_t>(s.g) << 8) |
               static_cast<std::uint32_t>(s.b);
    };

    // Cap horizontal scratch width for Step == 2 so distant comets stay <= 528 B on worker/main stacks.
    constexpr int maxChunkCols = (Step == 2) ? 64 : (width / Step);
    std::array<GridSample, maxChunkCols + 2> rows[2];

    for (int chunkX = xGrid0; chunkX < xGrid1; chunkX += maxChunkCols * Step) {
        const int chunkEnd = std::min(xGrid1, chunkX + maxChunkCols * Step);
        const int columns = (chunkEnd - chunkX) / Step;
        const auto sampleRow = [&](auto& row, int py) {
            const float ry = (height * 0.5f - static_cast<float>(py)) * pixelAngle;
            const float qy = ry * ry + 1.0f;
            for (int i = 0; i <= columns; ++i) {
                const int px = chunkX + i * Step;
                const float rx = (static_cast<float>(px) - width * 0.5f) * pixelAngle;
                const float q = rx * rx + qy;
                std::uint8_t occ = 0u;
                if (checkOcc && pointInRect(occluder->nucleusBox, px, py)) {
                    const float d = rx * occluder->center.x + ry * occluder->center.y + occluder->center.z;
                    if (d > 0.0f && d * d + occluder->globe * q > occMargin) occ = 1u;
                }
                if (occ) {
                    row[i] = {0, 0, 0, 1u};
                    continue;
                }
                const float invL = invSqrt(q);
                const GlowRgb g = evalFn(px, py, Vec{rx * invL, ry * invL, invL});
                row[i] = {g.r, g.g, g.b, 0u};
            }
        };

        int near = 0, far = 1;
        sampleRow(rows[near], yStart);
        for (int y = yStart; y < yEnd; y += Step) {
            sampleRow(rows[far], y + Step);
            for (int i = 0; i < columns; ++i) {
                auto& ra = rows[near][i];
                auto& rb = rows[near][i + 1];
                auto& rc = rows[far][i];
                auto& rd = rows[far][i + 1];
                // Skip tiles completely behind the opaque nucleus (will be overwritten immediately).
                if (ra.occ && rb.occ && rc.occ && rd.occ) continue;
                const int x = chunkX + i * Step;
                auto resolveCorner = [&](GridSample& s, int px, int py) {
                    if (s.occ == 1u) {
                        const float rx = (static_cast<float>(px) - width * 0.5f) * pixelAngle;
                        const float ry = (height * 0.5f - static_cast<float>(py)) * pixelAngle;
                        const float invL = invSqrt(rx * rx + ry * ry + 1.0f);
                        const GlowRgb g = evalFn(px, py, Vec{rx * invL, ry * invL, invL});
                        s = {g.r, g.g, g.b, 2u};
                    }
                };
                if (ra.occ | rb.occ | rc.occ | rd.occ) {
                    resolveCorner(ra, x, y);
                    resolveCorner(rb, x + Step, y);
                    resolveCorner(rc, x, y + Step);
                    resolveCorner(rd, x + Step, y + Step);
                }
                if (!(ra.r | ra.g | ra.b | rb.r | rb.g | rb.b | rc.r | rc.g | rc.b | rd.r | rd.g | rd.b)) continue;
                blendGlowTile<Step, Native>(dst + (y - yOffset) * width + x,
                                            packSample(ra), packSample(rb), packSample(rc), packSample(rd), y);
            }
            std::swap(near, far);
        }
    }
}

template<bool Native>
void dispatchGlowStep(int step, Rect box, const CometSetup* occluder, const GlowPass& evalFn,
                      std::uint16_t* dst, int stripY0, int stripY1, int yOffset)
{
    if (box.empty() || box.bottom <= stripY0 || box.top >= stripY1) return;
    if (step == 16) renderGlowGrid<16, Native>(box, occluder, evalFn, dst, stripY0, stripY1, yOffset);
    else if (step == 8) renderGlowGrid<8, Native>(box, occluder, evalFn, dst, stripY0, stripY1, yOffset);
    else if (step == 4) renderGlowGrid<4, Native>(box, occluder, evalFn, dst, stripY0, stripY1, yOffset);
    else renderGlowGrid<2, Native>(box, occluder, evalFn, dst, stripY0, stripY1, yOffset);
}

inline Color shadeCometNucleus(const CometSetup& c, Vec nView, Vec rayUnit)
{
    const Vec bn{dot(nView, c.bodyRightView), dot(nView, c.bodyUpView), dot(nView, c.bodyFwdView)};
    const float macro = noise(bn * 4.2f, c.seed);
    const float fine = noise(bn * 11.5f, c.seed ^ 0x51a7b3c9u);
    const float iceMask = smooth(0.56f, 0.80f, macro * 0.68f + fine * 0.32f);
    const float rockTone = std::clamp(0.28f + 0.45f * macro + 0.22f * fine, 0.0f, 1.0f);
    constexpr Color crustDark{34, 38, 48};
    constexpr Color crustMid{96, 104, 118};
    constexpr Color frostBright{216, 236, 250};
    constexpr Color nightCol{7, 10, 18};
    constexpr Color comaRimCol{148, 220, 255};

    const Color rock = mix(crustDark, crustMid, weight(rockTone));
    const Color albedo = mix(rock, frostBright, weight(iceMask));
    const float ndl = std::clamp(dot(nView, c.sun), 0.0f, 1.0f);
    const float litWeight = 0.08f + 0.92f * std::sqrt(ndl) * (0.45f + 0.55f * ndl);
    Color lit = mix(nightCol, albedo, weight(litWeight));
    // Translucent foreground coma veil + sunlit rim baked directly into nucleus shading (0 overdraw).
    const float rim = std::clamp(1.0f - std::abs(nView.z), 0.0f, 1.0f);
    const float veil = (0.09f + rim * rim * (0.18f + 0.38f * ndl)) * c.activity;
    if (veil > 0.01f) lit = mix(lit, comaRimCol, weight(veil));
    // Fold camera-facing tail radiance smoothly into nucleus shading (C1 ramp across broadside
    // so orbiting past dot(tailDir, center) == 0 never flashes, with zero full-screen overdraw).
    if (c.dustFgWeight || c.ionFgWeight) {
        auto scaleGlow = [](GlowRgb g, std::uint8_t w) -> GlowRgb {
            if (w == 255u) return g;
            return {
                static_cast<std::uint8_t>((static_cast<unsigned>(g.r) * w + 128u) >> 8),
                static_cast<std::uint8_t>((static_cast<unsigned>(g.g) * w + 128u) >> 8),
                static_cast<std::uint8_t>((static_cast<unsigned>(g.b) * w + 128u) >> 8),
            };
        };
        GlowRgb fg{0, 0, 0};
        if (c.dustFgWeight && c.dustVisible) fg = addGlow(fg, scaleGlow(evalDustSample(c, rayUnit), c.dustFgWeight));
        if (c.ionFgWeight && c.ionVisible) fg = addGlow(fg, scaleGlow(evalIonSample(c, rayUnit), c.ionFgWeight));
        if (fg.r | fg.g | fg.b) {
            lit.r = std::min(255, lit.r + static_cast<int>(fg.r));
            lit.g = std::min(255, lit.g + static_cast<int>(fg.g));
            lit.b = std::min(255, lit.b + static_cast<int>(fg.b));
        }
    }
    return lit;
}

template<bool Native>
inline void nucleusSample(const CometSetup& c, std::uint16_t* dst, int x, int y, int yOffset)
{
    const Vec ray = rayAt(static_cast<float>(x) + 0.5f, static_cast<float>(y) + 0.5f);
    const float q = dot(ray, ray);
    const float d = dot(ray, c.center);
    if (d <= 0.0f) return;
    const float body = d * d + c.globe * q;
    if (body < 0.0f) return;
    const float tNuc = (d - fastSqrtPos(body)) * fastRecipPos(q);
    if (tNuc <= nearPlane) return;
    const Vec nView = (ray * tNuc - c.center) * c.invRadius;
    const Vec rayUnit = (c.dustFgWeight || c.ionFgWeight) ? (ray * invSqrt(q)) : Vec{};
    dst[(y - yOffset) * width + x] = encodeColor<Native>(shadeCometNucleus(c, nView, rayUnit));
}

template<bool Native>
inline void nucleusDrawCell2(const CometSetup& c, std::uint16_t* dst, int x, int y, int yOffset,
                             float rx, float ry, float qy, float d, float a2Sq)
{
    const float q = rx * rx + qy;
    const float body = d * d + c.globe * q;
    const float m2 = c.edgeMargin2 * (0.5f + 0.5f * q) + a2Sq;
    if (d <= -c.alongMargin2 || body < -m2) return;
    if (d > c.alongMargin2 && body > m2) {
        const float tNuc = (d - fastSqrtPos(body)) * fastRecipPos(q);
        const Vec ray{rx, ry, 1.0f};
        const Vec nView = (ray * tNuc - c.center) * c.invRadius;
        const Vec rayUnit = (c.dustFgWeight || c.ionFgWeight) ? (ray * invSqrt(q)) : Vec{};
        const std::uint16_t px = encodeColor<Native>(shadeCometNucleus(c, nView, rayUnit));
        auto* r0 = dst + (y - yOffset) * width + x;
        r0[0] = r0[1] = px;
        auto* r1 = r0 + width;
        r1[0] = r1[1] = px;
        return;
    }
    nucleusSample<Native>(c, dst, x, y, yOffset);
    nucleusSample<Native>(c, dst, x + 1, y, yOffset);
    nucleusSample<Native>(c, dst, x, y + 1, yOffset);
    nucleusSample<Native>(c, dst, x + 1, y + 1, yOffset);
}

struct NucleusCorner {
    std::uint8_t r, g, b, inside;
};

template<int Step, bool Native>
inline void fillNucleusPatch(Color ca, Color cb, Color cc, Color cd,
                             std::uint16_t* dst, int x, int y, int yOffset)
{
    static_assert(Step == 4 || Step == 8, "unexpected nucleus patch step");
    auto* span = dst + (y - yOffset) * width + x;
    constexpr int axisScale = 2 * Step;
    const int dlr = cc.r - ca.r, dlg = cc.g - ca.g, dlb = cc.b - ca.b;
    const int drr = cd.r - cb.r, drg = cd.g - cb.g, drb = cd.b - cb.b;
    int lr = ca.r * axisScale + dlr, lg = ca.g * axisScale + dlg, lb = ca.b * axisScale + dlb;
    int rr = cb.r * axisScale + drr, rg = cb.g * axisScale + drg, rb = cb.b * axisScale + drb;
    const int stepLr = 2 * dlr, stepLg = 2 * dlg, stepLb = 2 * dlb;
    const int stepRr = 2 * drr, stepRg = 2 * drg, stepRb = 2 * drb;
    for (int dy = 0; dy < Step; ++dy, lr += stepLr, lg += stepLg, lb += stepLb,
                                       rr += stepRr, rg += stepRg, rb += stepRb, span += width) {
        int pr, pg, pb, sr, sg, sb;
        if constexpr (Step == 8) {
            const int dr = rr - lr, dg = rg - lg, db = rb - lb;
            pr = (lr << 4) + dr; pg = (lg << 4) + dg; pb = (lb << 4) + db;
            sr = dr * 2; sg = dg * 2; sb = db * 2;
        } else {
            const int dr = (rr - lr) * 4, dg = (rg - lg) * 4, db = (rb - lb) * 4;
            pr = (lr << 5) + dr; pg = (lg << 5) + dg; pb = (lb << 5) + db;
            sr = dr * 2; sg = dg * 2; sb = db * 2;
        }
        for (int dx = 0; dx < Step; ++dx, pr += sr, pg += sg, pb += sb) {
            const auto raw = static_cast<std::uint16_t>(
                (static_cast<std::uint32_t>(pr) & 0xf800u) |
                ((static_cast<std::uint32_t>(pg) >> 5) & 0x07e0u) |
                (static_cast<std::uint32_t>(pb) >> 11));
            span[dx] = Native ? raw : __builtin_bswap16(raw);
        }
    }
}

template<bool Native>
void renderCometNucleus(const CometSetup& c, std::uint16_t* dst, int stripY0, int stripY1, int yOffset)
{
    if (!c.nucleusVisible || c.nucleusBox.bottom <= stripY0 || c.nucleusBox.top >= stripY1) return;
    const Rect box = c.nucleusBox;
    if (c.nucleusSafe) {
        const float a2Sq = c.alongMargin2 * c.alongMargin2;
        const int boxMax = std::max(box.right - box.left, box.bottom - box.top);
        auto evalCorner = [&](int px, int py, float margin4, float margin8) -> NucleusCorner {
            const float rx = (static_cast<float>(px) - width * 0.5f) * pixelAngle;
            const float ry = (height * 0.5f - static_cast<float>(py)) * pixelAngle;
            const float q = rx * rx + ry * ry + 1.0f;
            const float d = rx * c.center.x + ry * c.center.y + c.center.z;
            const float body = d * d + c.globe * q;
            if (d > 0.0f && body > margin4) {
                const float tNuc = (d - fastSqrtPos(body)) * fastRecipPos(q);
                if (tNuc > nearPlane) {
                    const Vec ray{rx, ry, 1.0f};
                    const Vec rayUnit = (c.dustFgWeight || c.ionFgWeight) ? (ray * invSqrt(q)) : Vec{};
                    const Color col = shadeCometNucleus(c, (ray * tNuc - c.center) * c.invRadius, rayUnit);
                    const std::uint8_t flags = static_cast<std::uint8_t>(1u | (body > margin8 ? 2u : 0u));
                    return {static_cast<std::uint8_t>(col.r), static_cast<std::uint8_t>(col.g),
                            static_cast<std::uint8_t>(col.b), flags};
                }
            }
            return {0, 0, 0, 0};
        };
        const float edgeMargin4 = 1.90f * c.edgeMargin2;
        const float edgeMargin8 = 4.40f * c.edgeMargin2;
        const float outerLin2 = 1.4707821f * (c.edgeMargin2 * (1.0f / 1.48f));
        const float outerQuad2 = (1.04f * c.alongMargin2) * (1.04f * c.alongMargin2);
        const float outerLin4 = 3.0f * outerLin2, outerQuad4 = 9.0f * outerQuad2, alongMargin4 = 3.0f * c.alongMargin2;

        auto drawSub4 = [&](NucleusCorner a, NucleusCorner b, NucleusCorner cc, NucleusCorner dd, int x, int y) {
            if ((a.inside & b.inside & cc.inside & dd.inside) & 1u) {
                fillNucleusPatch<4, Native>({a.r, a.g, a.b}, {b.r, b.g, b.b},
                                            {cc.r, cc.g, cc.b}, {dd.r, dd.g, dd.b}, dst, x, y, yOffset);
                return;
            }
            if (!(a.inside | b.inside | cc.inside | dd.inside)) {
                const Vec ray = rayAt(static_cast<float>(x) + 2.0f, static_cast<float>(y) + 2.0f);
                const float q = dot(ray, ray);
                const float along = dot(ray, c.center);
                if (along * along + c.globe * q < -(outerLin4 * (0.5f + 0.5f * q) + outerQuad4) ||
                    along <= -alongMargin4) {
                    return;
                }
            }
            for (int dy = 0; dy < 4; dy += 2) {
                const float ry = (height * 0.5f - (static_cast<float>(y + dy) + 1.0f)) * pixelAngle;
                const float qy = ry * ry + 1.0f;
                const float cyz = ry * c.center.y + c.center.z;
                for (int dx = 0; dx < 4; dx += 2) {
                    const float rx = (static_cast<float>(x + dx) + 1.0f - width * 0.5f) * pixelAngle;
                    nucleusDrawCell2<Native>(c, dst, x + dx, y + dy, yOffset,
                                             rx, ry, qy, rx * c.center.x + cyz, a2Sq);
                }
            }
        };

        if (boxMax >= 64) {
            constexpr int step = 8;
            const int xGrid0 = box.left & ~7;
            const int xGrid1 = std::min(width, (box.right + 7) & ~7);
            const int yGridTop = box.top & ~7;
            const int yGridBot = std::min(height, (box.bottom + 7) & ~7);
            const int yStart = std::max(yGridTop, stripY0);
            const int yEnd = std::min(yGridBot, stripY1);
            if (yStart >= yEnd || xGrid0 >= xGrid1) return;
            const int columns = (xGrid1 - xGrid0) >> 3;
            const float outerLin8 = 7.0f * outerLin2, outerQuad8 = 49.0f * outerQuad2, alongMargin8 = 7.0f * c.alongMargin2;
            std::array<NucleusCorner, width / 8 + 2> rows8[2];
            auto sampleRow = [&](auto& row, int py) {
                for (int i = 0; i <= columns; ++i) row[i] = evalCorner(xGrid0 + (i << 3), py, edgeMargin4, edgeMargin8);
            };
            int near = 0, far = 1;
            sampleRow(rows8[near], yStart);
            for (int y = yStart; y < yEnd; y += step) {
                sampleRow(rows8[far], y + step);
                int rightValidI = -1;
                NucleusCorner prevRightM{};
                for (int i = 0; i < columns; ++i) {
                    const int x = xGrid0 + (i << 3);
                    const auto a = rows8[near][i], b = rows8[near][i + 1];
                    const auto cc = rows8[far][i], dd = rows8[far][i + 1];
                    if ((a.inside & b.inside & cc.inside & dd.inside) & 2u) {
                        fillNucleusPatch<8, Native>({a.r, a.g, a.b}, {b.r, b.g, b.b},
                                                    {cc.r, cc.g, cc.b}, {dd.r, dd.g, dd.b}, dst, x, y, yOffset);
                        continue;
                    }
                    if (!(a.inside | b.inside | cc.inside | dd.inside)) {
                        const Vec ray = rayAt(static_cast<float>(x) + 4.0f, static_cast<float>(y) + 4.0f);
                        const float q = dot(ray, ray);
                        const float along = dot(ray, c.center);
                        if (along * along + c.globe * q < -(outerLin8 * (0.5f + 0.5f * q) + outerQuad8) ||
                            along <= -alongMargin8) {
                            continue;
                        }
                        constexpr NucleusCorner empty{0, 0, 0, 0};
                        drawSub4(empty, empty, empty, empty, x, y);
                        drawSub4(empty, empty, empty, empty, x + 4, y);
                        drawSub4(empty, empty, empty, empty, x, y + 4);
                        drawSub4(empty, empty, empty, empty, x + 4, y + 4);
                        continue;
                    }
                    const NucleusCorner topM = (a.inside | b.inside) ? evalCorner(x + 4, y, edgeMargin4, edgeMargin8) : NucleusCorner{0, 0, 0, 0};
                    const NucleusCorner leftM = (a.inside | cc.inside)
                        ? ((rightValidI == i) ? prevRightM : evalCorner(x, y + 4, edgeMargin4, edgeMargin8))
                        : NucleusCorner{0, 0, 0, 0};
                    const NucleusCorner midM = evalCorner(x + 4, y + 4, edgeMargin4, edgeMargin8);
                    NucleusCorner rightM{0, 0, 0, 0};
                    if (b.inside | dd.inside) {
                        rightM = evalCorner(x + 8, y + 4, edgeMargin4, edgeMargin8);
                        prevRightM = rightM;
                        rightValidI = i + 1;
                    }
                    const NucleusCorner botM = (cc.inside | dd.inside) ? evalCorner(x + 4, y + 8, edgeMargin4, edgeMargin8) : NucleusCorner{0, 0, 0, 0};
                    drawSub4(a, topM, leftM, midM, x, y);
                    drawSub4(topM, b, midM, rightM, x + 4, y);
                    drawSub4(leftM, midM, cc, botM, x, y + 4);
                    drawSub4(midM, rightM, botM, dd, x + 4, y + 4);
                }
                std::swap(near, far);
            }
            return;
        }
        if (boxMax >= 32) {
            constexpr int step = 4;
            const int xGrid0 = box.left & ~3;
            const int xGrid1 = std::min(width, (box.right + 3) & ~3);
            const int yGridTop = box.top & ~3;
            const int yGridBot = std::min(height, (box.bottom + 3) & ~3);
            const int yStart = std::max(yGridTop, stripY0);
            const int yEnd = std::min(yGridBot, stripY1);
            if (yStart >= yEnd || xGrid0 >= xGrid1) return;
            const int columns = (xGrid1 - xGrid0) >> 2;
            std::array<NucleusCorner, width / 4 + 2> rows4[2];
            auto sampleRow = [&](auto& row, int py) {
                for (int i = 0; i <= columns; ++i) row[i] = evalCorner(xGrid0 + (i << 2), py, edgeMargin4, edgeMargin8);
            };
            int near = 0, far = 1;
            sampleRow(rows4[near], yStart);
            for (int y = yStart; y < yEnd; y += step) {
                sampleRow(rows4[far], y + step);
                for (int i = 0; i < columns; ++i) {
                    drawSub4(rows4[near][i], rows4[near][i + 1], rows4[far][i], rows4[far][i + 1],
                             xGrid0 + (i << 2), y);
                }
                std::swap(near, far);
            }
            return;
        }
        const int xGrid0 = box.left & ~1;
        const int xGrid1 = std::min(width, (box.right + 1) & ~1);
        const int yGridTop = box.top & ~1;
        const int yGridBot = std::min(height, (box.bottom + 1) & ~1);
        const int yStart = std::max(yGridTop, stripY0);
        const int yEnd = std::min(yGridBot, stripY1);
        if (yStart >= yEnd || xGrid0 >= xGrid1) return;
        constexpr float rxStep2 = 2.0f * pixelAngle;
        const float dStep2 = rxStep2 * c.center.x;
        const float rxStart = (static_cast<float>(xGrid0) + 1.0f - width * 0.5f) * pixelAngle;
        for (int y = yStart; y < yEnd; y += 2) {
            const float ry = (height * 0.5f - (static_cast<float>(y) + 1.0f)) * pixelAngle;
            const float qy = ry * ry + 1.0f;
            float rx = rxStart;
            float d = rx * c.center.x + ry * c.center.y + c.center.z;
            for (int x = xGrid0; x < xGrid1; x += 2, rx += rxStep2, d += dStep2) {
                nucleusDrawCell2<Native>(c, dst, x, y, yOffset, rx, ry, qy, d, a2Sq);
            }
        }
        return;
    }
    const int y0 = std::max(box.top, stripY0);
    const int y1 = std::min(box.bottom, stripY1);
    for (int y = y0; y < y1; ++y) {
        for (int x = box.left; x < box.right; ++x) {
            nucleusSample<Native>(c, dst, x, y, yOffset);
        }
    }
}

template<bool Native>
void renderCometImpl(const CometSetup& c, std::uint16_t* dst, int stripY0, int stripY1, int yOffset)
{
    if (!c.visible) return;
    const float comaPx = c.comaVisible ? apparentDiameterPx(c.distSq, c.comaRadius) : 0.0f;
    const int comaStep = selectGlowStep(comaPx, 112.0f, 48.0f, 16.0f);
    const int dustStep = selectGlowStep(c.dustStepPx, 96.0f, 36.0f, 10.0f);
    const int ionStep = selectGlowStep(c.ionStepPx, 64.0f, 32.0f, 10.0f);
    const CometSetup* occ = c.nucleusVisible ? &c : nullptr;

    // 1. Fuse all glow layers (coma + dust + ion) sharing the same coarse step into a single
    //    additive pass (skipping nucleus-interior tiles). Camera-facing tail radiance on the
    //    nucleus face itself is folded directly into shadeCometNucleus().
    auto renderGlowStep = [&](int step) {
        const bool incComa = c.comaVisible && (comaStep == step);
        const bool incDust = c.dustVisible && (dustStep == step);
        const bool incIon = c.ionVisible && (ionStep == step);
        if (!incComa && !incDust && !incIon) return;
        Rect box{};
        if (incComa) box = unionRect(box, c.comaBox);
        if (incDust) box = unionRect(box, c.dustBox);
        if (incIon) box = unionRect(box, c.ionBox);
        dispatchGlowStep<Native>(step, box, occ, GlowPass{&c, incComa, incDust, incIon},
                                 dst, stripY0, stripY1, yOffset);
    };
    renderGlowStep(16);
    renderGlowStep(8);
    renderGlowStep(4);
    renderGlowStep(2);

    // 2. Opaque sunlit tumbling icy nucleus (with foreground coma veil and front tail folded in).
    if (c.nucleusVisible) {
        renderCometNucleus<Native>(c, dst, stripY0, stripY1, yOffset);
    }
}

} // namespace

void prepareComet(const Camera& cam, const Survey& game, unsigned cometIndex, CometSetup& out)
{
    prepareCometImpl(cam, game, cometIndex, out);
}

void renderCometNative(const CometSetup& c, std::uint16_t* dst, int stripY0, int stripY1, int yOffset)
{
    renderCometImpl<true>(c, dst, stripY0, stripY1, yOffset);
}

void renderCometSwapped(const CometSetup& c, std::uint16_t* dst, int stripY0, int stripY1, int yOffset)
{
    renderCometImpl<false>(c, dst, stripY0, stripY1, yOffset);
}

} // namespace far_daylight::space_detail
