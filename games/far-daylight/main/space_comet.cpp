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

inline int selectGlowStep(float featurePx, float step8Thresh, float step4Thresh)
{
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
        if (tBest < nearPlane) {
            return std::clamp(k * nearPlane - dc, 0.0f, segLen);
        }
        return std::clamp((k * uc - dc) * invDen, 0.0f, segLen);
    }
    // Nearly collinear ray & tail axis: pick midpoint of the forward-visible portion of [0, segLen].
    const float t0 = uc;
    const float t1 = uc + k * segLen;
    if (std::max(t0, t1) <= nearPlane) return -1.0f;
    float zLo = 0.0f;
    float zHi = segLen;
    if (t0 < nearPlane && k > 1e-4f) zLo = std::clamp((nearPlane - uc) * fastRecipPos(k), 0.0f, segLen);
    else if (t1 < nearPlane && k < -1e-4f) zHi = std::clamp((nearPlane - uc) * fastRecipPos(-k), 0.0f, segLen);
    return 0.5f * (zLo + zHi);
}

CometSetup prepareCometImpl(const Camera& cam, const Survey& game, unsigned cometIndex)
{
    CometSetup out{};
    const auto& comet = game.comet(cometIndex);
    const Vec center = cam.toView(comet.center - cam.position);
    const float distSq = dot(center, center);
    const float dist = std::sqrt(distSq);
    const float act = std::clamp(comet.activity, 0.20f, 1.0f);
    const float scale = comet.tailScale > 0.0f ? comet.tailScale : 1.0f;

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

    const float comaRadius = comet.radius * (2.6f + 2.8f * act) * scale;
    const float ionLen = (320.0f + 580.0f * act) * scale;
    const float ionBaseR = comet.radius * (0.65f + 0.35f * act);
    constexpr float ionTan = 0.042f;
    const float dustLen = (240.0f + 440.0f * act) * scale;
    const float dustBaseR = comet.radius * (1.05f + 0.55f * act);
    const float dustSpreadR = dustLen * 0.145f;
    const Vec dustA = d0 * dustLen;
    const Vec dustB = (d1 - d0) * (0.5f * dustLen);
    const Vec dustChord = dustA + dustB;
    const float dustChordLen = std::max(1.0f, magnitude(dustChord));
    const Vec dustChordDir = dustChord * (1.0f / dustChordLen);

    const Rect nucleusBox = sphereBounds(center, comet.radius);
    const Rect comaBox = sphereBounds(center, comaRadius);

    // Union conservative bounding spheres along each sub-segment, explicitly bounding z = nearPlane
    // and all 4 view-frustum plane crossings so close/head-on tails passing the camera never clip.
    constexpr float halfW = width * 0.5f / focal;
    constexpr float halfH = height * 0.5f / focal;
    constexpr Vec frustumNormals[4]{
        { 1.0f,  0.0f, halfW},
        {-1.0f,  0.0f, halfW},
        { 0.0f,  1.0f, halfH},
        { 0.0f, -1.0f, halfH},
    };
    auto includeSegmentBounds = [&](Rect& box, float& maxPx, Vec p0, float r0, Vec p1, float r1) {
        auto addSphere = [&](Vec p, float r) {
            const float padR = r + 2.0f * pixelAngle * std::max(nearPlane, p.z);
            const Rect sb = sphereBounds(p, padR);
            box = unionRect(box, sb);
            if (!sb.empty()) {
                maxPx = std::max(maxPx, apparentDiameterPx(dot(p, p), r));
            }
        };
        addSphere(p0, r0);
        addSphere(p1, r1);
        const Vec seg = p1 - p0;
        const float segSq = dot(seg, seg);
        if (segSq > 1e-4f) {
            // Closest point on segment to camera origin captures camera-grazing / interior tubes.
            const float tClose = std::clamp(-dot(p0, seg) / segSq, 0.0f, 1.0f);
            if (tClose > 0.0f && tClose < 1.0f) {
                addSphere(p0 + seg * tClose, r0 + (r1 - r0) * tClose);
            }
        }
        if ((p0.z > nearPlane) != (p1.z > nearPlane) && std::abs(seg.z) > 1e-4f) {
            const float t = std::clamp((nearPlane - p0.z) / seg.z, 0.0f, 1.0f);
            addSphere(p0 + seg * t, r0 + (r1 - r0) * t);
        }
        for (const Vec& n : frustumNormals) {
            const float f0 = dot(p0, n);
            const float f1 = dot(p1, n);
            if ((f0 > 0.0f) != (f1 > 0.0f)) {
                const float denom = f0 - f1;
                if (std::abs(denom) > 1e-4f) {
                    const float t = std::clamp(f0 / denom, 0.0f, 1.0f);
                    addSphere(p0 + seg * t, r0 + (r1 - r0) * t);
                }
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
            includeSegmentBounds(ionBox, ionMaxPx, prevP, prevR, p, r);
            prevP = p;
            prevR = r;
        }
    }
    ionBox = expandRect(ionBox, 2);

    Rect dustBox{};
    float dustMaxPx = 0.0f;
    {
        Vec prevP = center;
        float prevR = dustBaseR;
        for (int i = 1; i <= 6; ++i) {
            const float s = static_cast<float>(i) * (1.0f / 6.0f);
            const Vec p = center + dustA * s + dustB * (s * s);
            const float r = dustBaseR + s * dustSpreadR;
            includeSegmentBounds(dustBox, dustMaxPx, prevP, prevR, p, r);
            prevP = p;
            prevR = r;
        }
    }
    dustBox = expandRect(dustBox, 2);

    const bool nucleusVisible = !nucleusBox.empty();
    const bool comaVisible = !comaBox.empty();
    const bool ionVisible = !ionBox.empty();
    const bool dustVisible = !dustBox.empty();
    if (!nucleusVisible && !comaVisible && !ionVisible && !dustVisible) return out;

    const float edgeScale = dist * comet.radius * pixelAngle;
    const float alongMargin2 = 0.70710678f * dist * pixelAngle;

    out.center = center;
    out.sun = sun;
    out.ionDir = ionDir;
    out.ionPerpU = ionPerpU;
    out.ionPerpV = ionPerpV;
    out.dustA = dustA;
    out.dustB = dustB;
    out.dustChordDir = dustChordDir;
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
    out.dustChordLen = dustChordLen;
    out.invDustChordLen = 1.0f / dustChordLen;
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
    out.ionInFront = dot(ionDir, center) < 0.0f;
    out.dustInFront = dot(dustChordDir, center) < 0.0f;
    out.nucleusSafe = dist > comet.radius + nearPlane * 2.0f;
    return out;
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

inline GlowRgb evalIonSample(const CometSetup& c, Vec u)
{
    const float z = closestAxisDist(u, c.center, c.ionDir, c.ionLen);
    if (z < 0.0f) return {0, 0, 0};
    const Vec qPt = c.center + c.ionDir * z;
    const float rPhys = c.ionBaseR + z * c.ionTan;
    float tRay = dot(u, qPt);
    if (tRay + rPhys <= nearPlane) return {0, 0, 0};
    if (tRay < nearPlane) tRay = nearPlane;
    const Vec perp = qPt - u * tRay;
    const float d2 = dot(perp, perp);
    const float rMin = 1.35f * pixelAngle * tRay;
    const float rEff = std::max(rPhys, rMin);
    const float rEffSq = rEff * rEff;
    if (d2 >= rEffSq) return {0, 0, 0};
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
        streamer = 1.0f + 0.14f * (0.65f * cos2 + 0.35f * sin3);
    }
    const float k = dot(u, c.ionDir);
    const float pathBoost = std::min(1.55f, invSqrt(std::max(0.38f, 1.0f - k * k)));
    const float aaScale = (rPhys < rEff) ? (rPhys * fastRecipPos(rEff)) : 1.0f;
    const float inten = std::clamp(
        oneMinusRho * oneMinusRho * sFade * pathBoost * aaScale * streamer * (0.42f + 0.58f * c.activity) * 0.72f,
        0.0f, 1.0f);
    if (inten <= 0.004f) return {0, 0, 0};
    const float core = oneMinusRho * (1.0f - 0.52f * s);
    return packGlow((24.0f + 112.0f * core) * inten,
                    (116.0f + 112.0f * core) * inten,
                    (238.0f + 17.0f * core) * inten);
}

inline GlowRgb evalDustSample(const CometSetup& c, Vec u)
{
    const float z0 = closestAxisDist(u, c.center, c.dustChordDir, c.dustChordLen);
    if (z0 < 0.0f) return {0, 0, 0};
    float s = z0 * c.invDustChordLen;
    // One tangent-line Newton projection onto quadratic centerline P(s) = center + dustA*s + dustB*s^2.
    const Vec p0 = c.center + c.dustA * s + c.dustB * (s * s);
    const Vec tang = c.dustA + c.dustB * (2.0f * s);
    const float tangSq = dot(tang, tang);
    if (tangSq > 1e-4f) {
        const float invT = invSqrt(tangSq);
        const Vec tDir = tang * invT;
        const float kt = dot(u, tDir);
        const float dtDen = 1.0f - kt * kt;
        if (dtDen > 1e-3f) {
            const float invDt = fastRecipPos(dtDen);
            const float up = dot(u, p0);
            const float tp = dot(tDir, p0);
            const float dz = ((up - kt * tp) * invDt < nearPlane)
                ? (kt * nearPlane - tp)
                : ((kt * up - tp) * invDt);
            s = std::clamp(s + dz * invT, 0.0f, 1.0f);
        }
    }
    const Vec qPt = c.center + c.dustA * s + c.dustB * (s * s);
    const float rPhys = c.dustBaseR + s * c.dustSpreadR;
    float tRay = dot(u, qPt);
    if (tRay + rPhys <= nearPlane) return {0, 0, 0};
    if (tRay < nearPlane) tRay = nearPlane;
    const Vec perp = qPt - u * tRay;
    const float d2 = dot(perp, perp);
    const float rMin = 1.45f * pixelAngle * tRay;
    const float rEff = std::max(rPhys, rMin);
    const float rEffSq = rEff * rEff;
    if (d2 >= rEffSq) return {0, 0, 0};
    const float rho2 = d2 * fastRecipPos(rEffSq);
    const float oneMinusRho = 1.0f - rho2;
    const float rad = oneMinusRho * fastSqrtPos(oneMinusRho);
    const float sIn = 0.25f + 0.75f * smooth(0.0f, 0.10f, s);
    const float sFade = sIn * (1.0f - s) * (1.0f - s);
    const float aaScale = (rPhys < rEff) ? (rPhys * fastRecipPos(rEff)) : 1.0f;
    const float inten = std::clamp(
        rad * sFade * aaScale * (0.36f + 0.64f * c.activity) * 0.62f,
        0.0f, 1.0f);
    if (inten <= 0.004f) return {0, 0, 0};
    const float core = oneMinusRho * (1.0f - 0.45f * s);
    return packGlow((208.0f + 47.0f * core) * inten,
                    (124.0f + 92.0f * core) * inten,
                    (54.0f + 96.0f * core) * inten);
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

template<bool Native>
FAR_DAYLIGHT_ALWAYS_INLINE std::uint16_t addGlowOverSpace(int er, int eg, int eb, int round)
{
    const int r = std::min(31, spaceRed + (((er << 5) + round) >> 8));
    const int g = std::min(63, spaceGreen + (((eg << 6) + round) >> 8));
    const int b = std::min(31, spaceBlue + (((eb << 5) + round) >> 8));
    return encodeRgb565<Native>(r, g, b);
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
    static_assert(Step == 2 || Step == 4 || Step == 8, "unexpected comet glow tile step");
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
    const int columns = (xGrid1 - xGrid0) / Step;
    std::array<GridSample, width / Step + 2> rows[2];
    const auto sampleRow = [&](auto& row, int py) {
        const float ry = (height * 0.5f - static_cast<float>(py)) * pixelAngle;
        const float qy = ry * ry + 1.0f;
        for (int i = 0; i <= columns; ++i) {
            const int px = xGrid0 + i * Step;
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

    const std::uint16_t bgPx = encodeColor<Native>(spaceColor);
    const std::uint32_t bgPair = static_cast<std::uint32_t>(bgPx) | (static_cast<std::uint32_t>(bgPx) << 16);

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
            // Resolve any corner deferred on a nucleus-boundary tile.
            const int x = xGrid0 + i * Step;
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
            const Color ca{ra.r, ra.g, ra.b}, cb{rb.r, rb.g, rb.b}, cc{rc.r, rc.g, rc.b}, cd{rd.r, rd.g, rd.b};
            constexpr int yStepW = 256 / Step;
            constexpr int yHalfW = yStepW / 2;
            constexpr int xScale = Step * 2;
            constexpr int xShift = (Step == 8) ? 4 : (Step == 4 ? 3 : 2);
            for (int dy = 0; dy < Step; ++dy) {
                const int gy = y + dy;
                const int dEven = (gy & 1) ? 224 : 32;
                const int dOdd = (gy & 1) ? 96 : 160;
                const int wy = yHalfW + dy * yStepW;
                const Color left = mix(ca, cc, wy);
                const Color right = mix(cb, cd, wy);
                auto* span = dst + (gy - yOffset) * width + x;
                const int dr = right.r - left.r;
                const int dg = right.g - left.g;
                const int db = right.b - left.b;
                int pr = left.r * xScale + dr;
                int pg = left.g * xScale + dg;
                int pb = left.b * xScale + db;
                const int sr = 2 * dr, sg = 2 * dg, sb = 2 * db;
                if ((reinterpret_cast<std::uintptr_t>(span) & 3u) == 0) {
                    auto* out32 = reinterpret_cast<SpaceU32*>(__builtin_assume_aligned(span, 4));
                    constexpr int pairs = Step >> 1;
                    for (int k = 0; k < pairs; ++k) {
                        const int er0 = pr >> xShift, eg0 = pg >> xShift, eb0 = pb >> xShift;
                        pr += sr; pg += sg; pb += sb;
                        const int er1 = pr >> xShift, eg1 = pg >> xShift, eb1 = pb >> xShift;
                        pr += sr; pg += sg; pb += sb;
                        const std::uint32_t cur = out32[k];
                        if (cur == bgPair) {
                            const std::uint16_t p0 = (er0 | eg0 | eb0) ? addGlowOverSpace<Native>(er0, eg0, eb0, dEven) : bgPx;
                            const std::uint16_t p1 = (er1 | eg1 | eb1) ? addGlowOverSpace<Native>(er1, eg1, eb1, dOdd) : bgPx;
                            out32[k] = static_cast<std::uint32_t>(p0) | (static_cast<std::uint32_t>(p1) << 16);
                        } else {
                            std::uint16_t p0 = static_cast<std::uint16_t>(cur & 0xffffu);
                            std::uint16_t p1 = static_cast<std::uint16_t>(cur >> 16);
                            addCoronaPixel<Native>(p0, er0, eg0, eb0, dEven);
                            addCoronaPixel<Native>(p1, er1, eg1, eb1, dOdd);
                            out32[k] = static_cast<std::uint32_t>(p0) | (static_cast<std::uint32_t>(p1) << 16);
                        }
                    }
                } else {
                    const int dToggle = dEven ^ dOdd;
                    int round = (x & 1) ? dOdd : dEven;
                    for (int dx = 0; dx < Step; ++dx, pr += sr, pg += sg, pb += sb, round ^= dToggle) {
                        addCoronaPixel<Native>(span[dx], pr >> xShift, pg >> xShift, pb >> xShift, round);
                    }
                }
            }
        }
        std::swap(near, far);
    }
}

template<bool Native>
void dispatchGlowStep(int step, Rect box, const CometSetup* occluder, const GlowPass& evalFn,
                      std::uint16_t* dst, int stripY0, int stripY1, int yOffset)
{
    if (box.empty() || box.bottom <= stripY0 || box.top >= stripY1) return;
    if (step == 8) renderGlowGrid<8, Native>(box, occluder, evalFn, dst, stripY0, stripY1, yOffset);
    else if (step == 4) renderGlowGrid<4, Native>(box, occluder, evalFn, dst, stripY0, stripY1, yOffset);
    else renderGlowGrid<2, Native>(box, occluder, evalFn, dst, stripY0, stripY1, yOffset);
}

inline Color shadeCometNucleus(const CometSetup& c, Vec nView)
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
    dst[(y - yOffset) * width + x] = encodeColor<Native>(shadeCometNucleus(c, nView));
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
        const std::uint16_t px = encodeColor<Native>(shadeCometNucleus(c, nView));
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
                    const Color col = shadeCometNucleus(c, (ray * tNuc - c.center) * c.invRadius);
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
    const int comaStep = selectGlowStep(comaPx, 48.0f, 16.0f);
    const int dustStep = selectGlowStep(c.dustStepPx, 36.0f, 10.0f);
    const int ionStep = selectGlowStep(c.ionStepPx, 44.0f, 12.0f);
    const CometSetup* occ = c.nucleusVisible ? &c : nullptr;

    // 1. Back-of-nucleus glow layers (coma + away-facing tails): fuse any components sharing the
    //    same coarse step into a single additive strip pass (skipping nucleus-occluded tiles).
    const bool backDust = c.dustVisible && !c.dustInFront;
    const bool backIon = c.ionVisible && !c.ionInFront;
    const bool backComa = c.comaVisible;

    auto renderBackStep = [&](int step) {
        const bool incComa = backComa && (comaStep == step);
        const bool incDust = backDust && (dustStep == step);
        const bool incIon = backIon && (ionStep == step);
        if (!incComa && !incDust && !incIon) return;
        Rect box{};
        if (incComa) box = unionRect(box, c.comaBox);
        if (incDust) box = unionRect(box, c.dustBox);
        if (incIon) box = unionRect(box, c.ionBox);
        dispatchGlowStep<Native>(step, box, occ, GlowPass{&c, incComa, incDust, incIon},
                                 dst, stripY0, stripY1, yOffset);
    };
    renderBackStep(8);
    renderBackStep(4);
    renderBackStep(2);

    // 2. Opaque sunlit tumbling icy nucleus (with foreground coma veil folded into shading).
    if (c.nucleusVisible) {
        renderCometNucleus<Native>(c, dst, stripY0, stripY1, yOffset);
    }

    // 3. Camera-facing tail(s) extending toward the viewer in front of the nucleus.
    const bool frontDust = c.dustVisible && c.dustInFront;
    const bool frontIon = c.ionVisible && c.ionInFront;
    auto renderFrontStep = [&](int step) {
        const bool incDust = frontDust && (dustStep == step);
        const bool incIon = frontIon && (ionStep == step);
        if (!incDust && !incIon) return;
        Rect box{};
        if (incDust) box = unionRect(box, c.dustBox);
        if (incIon) box = unionRect(box, c.ionBox);
        dispatchGlowStep<Native>(step, box, nullptr, GlowPass{&c, false, incDust, incIon},
                                 dst, stripY0, stripY1, yOffset);
    };
    renderFrontStep(8);
    renderFrontStep(4);
    renderFrontStep(2);
}

} // namespace

CometSetup prepareComet(const Camera& cam, const Survey& game, unsigned cometIndex)
{
    return prepareCometImpl(cam, game, cometIndex);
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
