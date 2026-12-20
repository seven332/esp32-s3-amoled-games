#include "space_internal.h"

#include <algorithm>
#include <array>
#include <cmath>

namespace far_daylight::space_detail {
namespace {
using namespace scene;
using namespace procedural;

constexpr float kIonTan = 0.042f;
// Exact 2D rotation from (ionDir, wakePerp) into the dust chord/bow frame:
// d0 = unit(0.94, 0.34), d1 = unit(0.56, 0.83) => (d0 + d1) perp (d0 - d1).
// Quadratic centerline P(s) = A*s + B*s^2 = (A+B)*s - B*s*(1-s) maps exactly to:
//   u(s) = s * dustChordLen,  v(s) = +4 * dustBowAmp * s * (1 - s),  w(s) = 0.
constexpr float kDustChordCos      = 0.78866753f;
constexpr float kDustChordSin      = 0.61481992f;
constexpr float kDustChordLenScale = 0.95076663f; // 0.5 * |d0 + d1|
constexpr float kDustBowAmpScale   = 0.07747694f; // 0.125 * |d0 - d1|
constexpr float kDustBowRatio      = kDustBowAmpScale / kDustChordLenScale;
constexpr float kDustSlope         = 0.145f / kDustChordLenScale;
constexpr float kIonAaCoeff        = 1.35f * pixelAngle;
constexpr float kDustAaCoeff       = 1.45f * pixelAngle;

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

inline bool pointInRect(Rect r, int x, int y)
{
    return x >= r.left && x <= r.right && y >= r.top && y <= r.bottom;
}

inline bool rectsOverlap(Rect a, Rect b)
{
    return !a.empty() && !b.empty() &&
           a.left < b.right && a.right > b.left &&
           a.top < b.bottom && a.bottom > b.top;
}

inline int selectGlowStep(float featurePx, float step16Thresh, float step8Thresh, float step4Thresh)
{
    if (featurePx >= step16Thresh) return 16;
    if (featurePx >= step8Thresh) return 8;
    if (featurePx >= step4Thresh) return 4;
    return 2;
}

// Exact perspective bounding box of a convex 8-vertex tapered frustum clipped against all 5
// view-frustum half-spaces (nearPlane + 4 screen planes). Every vertex of (H intersect F) is
// either a clipped vertex of one of H's 6 quad faces or one of F's 4 near-plane corners inside H.
Rect taperedFrustumBox(Vec center, Vec ax, float len, Vec ay,
                       float yLo0, float yHi0, float yLo1, float yHi1,
                       Vec az, float r0, float r1)
{
    constexpr float halfW = width * 0.5f / focal;
    constexpr float halfH = height * 0.5f / focal;
    struct Plane {
        Vec n;
        float d;
    };
    static constexpr Plane planes[5]{
        {{ 0.0f,  0.0f,  1.0f}, -nearPlane},
        {{ 1.0f,  0.0f, halfW},  0.0f},
        {{-1.0f,  0.0f, halfW},  0.0f},
        {{ 0.0f,  1.0f, halfH},  0.0f},
        {{ 0.0f, -1.0f, halfH},  0.0f},
    };

    Vec pts[8];
    const float xs[2]{0.0f, len};
    const float yLs[2]{yLo0, yLo1};
    const float yHs[2]{yHi0, yHi1};
    const float rs[2]{r0, r1};
    int idx = 0;
    unsigned allOut = 0x1fu;
    unsigned anyOut = 0u;
    for (int ix = 0; ix < 2; ++ix) {
        for (int iy = 0; iy < 2; ++iy) {
            for (int iz = 0; iz < 2; ++iz) {
                const Vec p = center + ax * xs[ix] + ay * (iy ? yHs[ix] : yLs[ix]) + az * (iz ? rs[ix] : -rs[ix]);
                pts[idx++] = p;
                unsigned mask = 0u;
                for (int pl = 0; pl < 5; ++pl) {
                    if (dot(p, planes[pl].n) + planes[pl].d < 0.0f) mask |= (1u << pl);
                }
                allOut &= mask;
                anyOut |= mask;
            }
        }
    }
    if (allOut != 0u) return {};

    float minX = 1e9f, maxX = -1e9f;
    float minY = 1e9f, maxY = -1e9f;
    bool any = false;
    auto addScreen = [&](float sx, float sy) {
        minX = std::min(minX, sx);
        maxX = std::max(maxX, sx);
        minY = std::min(minY, sy);
        maxY = std::max(maxY, sy);
        any = true;
    };
    auto addPt = [&](Vec p) {
        const float invZ = focal * fastRecipPos(std::max(nearPlane, p.z));
        addScreen(width * 0.5f + p.x * invZ, height * 0.5f - p.y * invZ);
    };

    if (anyOut == 0u) {
        for (int i = 0; i < 8; ++i) addPt(pts[i]);
    } else {
        static constexpr int faces[6][4]{
            {0, 1, 3, 2}, {4, 5, 7, 6},
            {0, 1, 5, 4}, {2, 3, 7, 6},
            {0, 2, 6, 4}, {1, 3, 7, 5},
        };
        for (const auto& f : faces) {
            Vec polyA[10], polyB[10];
            int count = 4;
            for (int i = 0; i < 4; ++i) polyA[i] = pts[f[i]];
            Vec* src = polyA;
            Vec* dst = polyB;
            for (int pl = 0; pl < 5 && count > 0; ++pl) {
                if ((anyOut & (1u << pl)) == 0u) continue;
                int outCount = 0;
                Vec prev = src[count - 1];
                float prevD = dot(prev, planes[pl].n) + planes[pl].d;
                for (int i = 0; i < count; ++i) {
                    const Vec cur = src[i];
                    const float curD = dot(cur, planes[pl].n) + planes[pl].d;
                    if ((prevD >= 0.0f) != (curD >= 0.0f)) {
                        const float denom = prevD - curD;
                        const float t = (std::abs(denom) > 1e-12f) ? (prevD * fastRecipSigned(denom)) : 0.0f;
                        Vec hit = prev + (cur - prev) * t;
                        if (pl == 0) hit.z = nearPlane;
                        dst[outCount++] = hit;
                    }
                    if (curD >= 0.0f) dst[outCount++] = cur;
                    prev = cur;
                    prevD = curD;
                }
                count = outCount;
                std::swap(src, dst);
            }
            for (int i = 0; i < count; ++i) addPt(src[i]);
        }
        if (len > 1e-6f) {
            const float invLen = 1.0f / len;
            for (int cy = 0; cy < 2; ++cy) {
                for (int cx = 0; cx < 2; ++cx) {
                    const Vec p{(cx ? halfW : -halfW) * nearPlane, (cy ? -halfH : halfH) * nearPlane, nearPlane};
                    const Vec d = p - center;
                    const float lx = dot(d, ax);
                    if (lx < 0.0f || lx > len) continue;
                    const float s = lx * invLen;
                    const float ly = dot(d, ay);
                    if (ly < yLo0 + (yLo1 - yLo0) * s || ly > yHi0 + (yHi1 - yHi0) * s) continue;
                    if (std::abs(dot(d, az)) <= r0 + (r1 - r0) * s) {
                        addScreen(cx ? static_cast<float>(width) : 0.0f,
                                  cy ? static_cast<float>(height) : 0.0f);
                    }
                }
            }
        }
    }
    if (!any) return {};
    const int l = std::max(0, fastFloorInt(minX) - 2);
    const int r = std::min(width, fastCeilInt(maxX) + 2);
    const int t = std::max(0, fastFloorInt(minY) - 2);
    const int b = std::min(height, fastCeilInt(maxY) + 2);
    return (l < r && t < b) ? Rect{l, t, r, b} : Rect{};
}

inline float segmentMaxApparentPx(Vec p0, float r0, Vec p1, float r1)
{
    float best = std::max(apparentDiameterPx(dot(p0, p0), r0),
                          apparentDiameterPx(dot(p1, p1), r1));
    const Vec seg = p1 - p0;
    const float segSq = dot(seg, seg);
    if (segSq > 1e-4f) {
        const float t = std::clamp(-dot(p0, seg) / segSq, 0.0f, 1.0f);
        const Vec pc = p0 + seg * t;
        best = std::max(best, apparentDiameterPx(dot(pc, pc), r0 + (r1 - r0) * t));
    }
    return best;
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
    const float dustLen = (240.0f + 440.0f * act) * scale;
    const float dustChordLen = dustLen * kDustChordLenScale;
    const float dustBowAmp = dustLen * kDustBowAmpScale;
    const float dustBaseR = comet.radius * (1.05f + 0.55f * act);
    const float dustSpreadR = dustLen * 0.145f;

    // Conservative bounding-sphere frustum check rejects off-screen comets before tail projection.
    const float maxReach = std::max(
        comaRadius,
        std::max(ionLen + ionBaseR + ionLen * kIonTan,
                 dustChordLen + dustBaseR + dustSpreadR + dustBowAmp));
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
    const Vec sideDir = unit(cross(ionDir, wakePerp), {0.0f, 1.0f, 0.0f});

    const Rect nucleusBox = sphereBounds(center, comet.radius);
    const Rect comaBox = sphereBounds(center, comaRadius);

    // Enclosing tapered-frustum bounds strictly cover both physical radii and distant AA floor
    // because any point in the AA-padded volume obeys t <= (dist + len + physR1) / (1 - aaCoeff).
    constexpr float kIonAaInv = 1.0f / (1.0f - kIonAaCoeff);
    const float ionPhysR1 = ionBaseR + ionLen * kIonTan;
    const float ionAaPad = kIonAaCoeff * (dist + ionLen + ionPhysR1) * kIonAaInv;
    const float ionR0 = std::max(ionBaseR, ionAaPad);
    const float ionR1 = std::max(ionPhysR1, ionAaPad);
    const float ionBoundR = ionLen + ionR1;
    const Rect ionBox = taperedFrustumBox(center, ionDir, ionLen, wakePerp,
                                          -ionR0, ionR0, -ionR1, ionR1, sideDir, ionR0, ionR1);
    const float ionMaxPx = ionBox.empty()
        ? 0.0f
        : segmentMaxApparentPx(center, ionBaseR, center + ionDir * ionLen, ionPhysR1);

    const Vec dustChordDir = ionDir * kDustChordCos + wakePerp * kDustChordSin;
    const Vec dustBowDir = ionDir * kDustChordSin - wakePerp * kDustChordCos;
    constexpr float kDustAaInv = 1.0f / (1.0f - kDustAaCoeff);
    const float dustPhysR1 = dustBaseR + dustSpreadR;
    const float dustAaPad = kDustAaCoeff * (dist + dustChordLen + dustPhysR1 + dustBowAmp) * kDustAaInv;
    const float dustR0 = std::max(dustBaseR, dustAaPad);
    const float dustR1 = std::max(dustPhysR1, dustAaPad);
    const float dustBoundR = dustChordLen + dustR1 + dustBowAmp;
    const Rect dustBox = taperedFrustumBox(center, dustChordDir, dustChordLen, dustBowDir,
                                           -dustR0, dustR0 + dustBowAmp,
                                           -dustR1, dustR1 + dustBowAmp,
                                           sideDir, dustR0, dustR1);
    const Vec dustMidPt = center + dustChordDir * (0.5f * dustChordLen) + dustBowDir * dustBowAmp;
    const float dustMidR = dustBaseR + 0.5f * dustSpreadR;
    const float dustMaxPx = dustBox.empty()
        ? 0.0f
        : std::max(segmentMaxApparentPx(center, dustBaseR, dustMidPt, dustMidR),
                   segmentMaxApparentPx(dustMidPt, dustMidR, center + dustChordDir * dustChordLen, dustPhysR1));

    const bool nucleusVisible = !nucleusBox.empty();
    const bool comaVisible = !comaBox.empty();
    const bool ionVisible = !ionBox.empty();
    const bool dustVisible = !dustBox.empty();
    if (!nucleusVisible && !comaVisible && !ionVisible && !dustVisible) return;

    const float edgeScale = dist * comet.radius * pixelAngle;
    const float alongMargin2 = 0.70710678f * dist * pixelAngle;
    const float comaPx = comaVisible ? apparentDiameterPx(distSq, comaRadius) : 0.0f;

    out.center = center;
    out.sun = sun;
    out.ionDir = ionDir;
    out.wakePerp = wakePerp;
    out.sideDir = sideDir;
    out.ionOrigLocal = {-dot(center, ionDir), -dot(center, wakePerp), -dot(center, sideDir)};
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
    out.ionBoundR = ionBoundR;
    out.dustChordLen = dustChordLen;
    out.invDustChordLen = 1.0f / dustChordLen;
    out.dustBaseR = dustBaseR;
    out.dustBoundR = dustBoundR;
    out.activity = act;
    out.edgeMargin2 = 1.48f * edgeScale;
    out.alongMargin2 = alongMargin2;
    out.seed = comet.seed;
    out.comaStep = static_cast<std::uint8_t>(selectGlowStep(comaPx, 112.0f, 48.0f, 16.0f));
    out.dustStep = static_cast<std::uint8_t>(selectGlowStep(dustMaxPx, 96.0f, 36.0f, 10.0f));
    out.ionStep = static_cast<std::uint8_t>(selectGlowStep(ionMaxPx, 64.0f, 32.0f, 10.0f));
    out.visible = true;
    out.nucleusVisible = nucleusVisible;
    out.comaVisible = comaVisible;
    out.ionVisible = ionVisible;
    out.dustVisible = dustVisible;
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

struct LocalRay {
    float dx, dy, dz;
    float tClose;
    float tNear;
};

inline LocalRay makeLocalRay(const CometSetup& c, Vec u)
{
    return {
        dot(u, c.ionDir),
        dot(u, c.wakePerp),
        dot(u, c.sideDir),
        dot(u, c.center),
        nearPlane * fastRecipPos(u.z),
    };
}

inline bool clipSlab(float a, float b, float lo, float hi, float& t0, float& t1)
{
    if (std::abs(b) < 1e-7f) return a >= lo && a <= hi;
    const float inv = fastRecipSigned(b);
    float s0 = (lo - a) * inv;
    float s1 = (hi - a) * inv;
    if (s0 > s1) std::swap(s0, s1);
    t0 = std::max(t0, s0);
    t1 = std::min(t1, s1);
    return t0 < t1;
}

// Clip ray [t0, t1] (shifted around tRef to avoid distant float cancellation) against the
// positive nappe of tapered cone y(t)^2 + z(t)^2 <= (r0 + slope * x(t))^2.
// Precondition: r0 + slope * x(t) > 0 on [t0, t1]. Uses cancellation-free Citardauq roots so
// rays grazing the cone generator (A -> 0) stay numerically exact without software __divsf3.
inline bool clipTaperedCone(float x0, float dx, float y0, float dy, float z0, float dz,
                            float r0, float slope, float tRef, float& t0, float& t1)
{
    const float xR = x0 + dx * tRef;
    const float yR = y0 + dy * tRef;
    const float zR = z0 + dz * tRef;
    const float ra = r0 + slope * xR;
    const float rb = slope * dx;
    const float A = dy * dy + dz * dz - rb * rb;
    const float B = yR * dy + zR * dz - ra * rb;
    const float C = yR * yR + zR * zR - ra * ra;

    float s0 = t0 - tRef;
    float s1 = t1 - tRef;
    if (std::abs(A) < 1e-12f) {
        if (std::abs(B) < 1e-12f) return C <= 0.0f;
        const float root = -0.5f * C * fastRecipSigned(B);
        if (B > 0.0f) s1 = std::min(s1, root);
        else s0 = std::max(s0, root);
        if (s0 >= s1) return false;
        t0 = tRef + s0;
        t1 = tRef + s1;
        return true;
    }
    const float disc = B * B - A * C;
    if (A > 0.0f) {
        if (disc <= 0.0f) return false;
    } else if (disc <= 0.0f) {
        return true;
    }
    const float sd = fastSqrtPos(disc);
    const float invA = fastRecipSigned(A);
    const float q = (B >= 0.0f) ? -(B + sd) : (-B + sd);
    const float rBig = q * invA;
    const float rSmall = (std::abs(q) > 1e-12f) ? (C * fastRecipSigned(q)) : (-B * invA);
    const float rMinus = (B >= 0.0f) ? rBig : rSmall;
    const float rPlus = (B >= 0.0f) ? rSmall : rBig;
    if (A > 0.0f) {
        s0 = std::max(s0, rMinus);
        s1 = std::min(s1, rPlus);
    } else if (rb > 0.0f) {
        s0 = std::max(s0, rMinus);
    } else {
        s1 = std::min(s1, rPlus);
    }
    if (s0 >= s1) return false;
    t0 = tRef + s0;
    t1 = tRef + s1;
    return true;
}

inline GlowRgb evalIonSample(const CometSetup& c, const LocalRay& lr, float tMax)
{
    float t0 = std::max(lr.tNear, lr.tClose - c.ionBoundR);
    float t1 = std::min(tMax, lr.tClose + c.ionBoundR);
    if (t0 >= t1) return {0, 0, 0};
    const float x0 = c.ionOrigLocal.x;
    const float y0 = c.ionOrigLocal.y;
    const float z0 = c.ionOrigLocal.z;
    if (!clipSlab(x0, lr.dx, 0.0f, c.ionLen, t0, t1)) return {0, 0, 0};
    const float tRef = std::clamp(lr.tClose, t0, t1);
    const float rAa = kIonAaCoeff * tRef;
    if (!clipTaperedCone(x0, lr.dx, y0, lr.dy, z0, lr.dz,
                         std::max(c.ionBaseR, rAa), kIonTan, tRef, t0, t1)) {
        return {0, 0, 0};
    }

    constexpr int kIonSamples = 4;
    const float dt = (t1 - t0) * (1.0f / static_cast<float>(kIonSamples));
    const float tInit = t0 + 0.5f * dt;
    float x = x0 + lr.dx * tInit;
    float y = y0 + lr.dy * tInit;
    float z = z0 + lr.dz * tInit;
    const float dxDt = lr.dx * dt;
    const float dyDt = lr.dy * dt;
    const float dzDt = lr.dz * dt;
    float accumRaw = 0.0f;
    float coreRaw = 0.0f;
    for (int i = 0; i < kIonSamples; ++i, x += dxDt, y += dyDt, z += dzDt) {
        const float rPhys = c.ionBaseR + x * kIonTan;
        const float rEff = std::max(rPhys, rAa);
        const float d2 = y * y + z * z;
        const float rEff2 = rEff * rEff;
        if (d2 >= rEff2) continue;
        const float invR = fastRecipPos(rEff);
        const float rho2 = d2 * (invR * invR);
        const float omr = 1.0f - rho2;
        const float s = x * c.invIonLen;
        const float sIn = 0.42f + 0.58f * smooth(0.0f, 0.06f, s);
        const float sFade = sIn * (1.0f - s) * (1.0f - s);
        const float aa = (rPhys < rEff) ? (rPhys * invR) : 1.0f;
        const float contrib = omr * omr * sFade * aa * invR;
        accumRaw += contrib;
        coreRaw += contrib * omr * (1.0f - 0.52f * s);
    }
    const float accum = accumRaw * (0.5f * dt);
    if (accum <= 1e-4f) return {0, 0, 0};

    // Trig-free C1 azimuthal plasma filament modulation evaluated at the chord midpoint.
    const float tMid = 0.5f * (t0 + t1);
    const float yM = y0 + lr.dy * tMid;
    const float zM = z0 + lr.dz * tMid;
    const float d2M = yM * yM + zM * zM;
    float streamer = 1.0f;
    if (d2M > 1e-4f) {
        const float invD = invSqrt(d2M);
        const float ax = yM * invD;
        const float ay = zM * invD;
        const float cos2 = ax * ax - ay * ay;
        const float sin3 = (3.0f * ax * ax - ay * ay) * ay;
        const float rM = std::max(c.ionBaseR + (x0 + lr.dx * tMid) * kIonTan, rAa);
        const float radialMod = std::min(1.0f, d2M * fastRecipPos(rM * rM) * 6.0f);
        streamer = 1.0f + 0.14f * radialMod * (0.65f * cos2 + 0.35f * sin3);
    }
    const float tau = accum * streamer * (0.42f + 0.58f * c.activity) * 2.65f;
    const float inten = tau * fastRecipPos(1.0f + tau);
    if (inten <= 0.004f) return {0, 0, 0};
    const float bestCore = std::clamp(coreRaw * fastRecipPos(accumRaw), 0.0f, 1.0f);
    return packGlow((24.0f + 112.0f * bestCore) * inten,
                    (116.0f + 112.0f * bestCore) * inten,
                    (238.0f + 17.0f * bestCore) * inten);
}

inline GlowRgb evalDustSample(const CometSetup& c, const LocalRay& lr, float tMax)
{
    float t0 = std::max(lr.tNear, lr.tClose - c.dustBoundR);
    float t1 = std::min(tMax, lr.tClose + c.dustBoundR);
    if (t0 >= t1) return {0, 0, 0};
    const float u0 = kDustChordCos * c.ionOrigLocal.x + kDustChordSin * c.ionOrigLocal.y;
    const float v0 = kDustChordSin * c.ionOrigLocal.x - kDustChordCos * c.ionOrigLocal.y;
    const float w0 = c.ionOrigLocal.z;
    const float du = kDustChordCos * lr.dx + kDustChordSin * lr.dy;
    const float dv = kDustChordSin * lr.dx - kDustChordCos * lr.dy;
    const float dw = lr.dz;

    if (!clipSlab(u0, du, 0.0f, c.dustChordLen, t0, t1)) return {0, 0, 0};
    const float tRef = std::clamp(lr.tClose, t0, t1);
    const float rAa = kDustAaCoeff * tRef;
    const float halfBow = 0.5f * kDustBowRatio * c.dustChordLen;
    if (!clipTaperedCone(u0, du, v0 - halfBow, dv, w0, dw,
                         std::max(c.dustBaseR, rAa) + halfBow, kDustSlope, tRef, t0, t1)) {
        return {0, 0, 0};
    }

    constexpr int kDustSamples = 4;
    const float dt = (t1 - t0) * (1.0f / static_cast<float>(kDustSamples));
    const float tInit = t0 + 0.5f * dt;
    float uu = u0 + du * tInit;
    float vv = v0 + dv * tInit;
    float ww = w0 + dw * tInit;
    const float duDt = du * dt;
    const float dvDt = dv * dt;
    const float dwDt = dw * dt;
    constexpr float kFourBowRatio = 4.0f * kDustBowRatio;
    float accumRaw = 0.0f;
    float coreRaw = 0.0f;
    for (int i = 0; i < kDustSamples; ++i, uu += duDt, vv += dvDt, ww += dwDt) {
        const float s = uu * c.invDustChordLen;
        const float dvC = vv - kFourBowRatio * uu * (1.0f - s);
        const float d2 = dvC * dvC + ww * ww;
        const float rPhys = c.dustBaseR + uu * kDustSlope;
        const float rEff = std::max(rPhys, rAa);
        const float rEff2 = rEff * rEff;
        if (d2 >= rEff2) continue;
        const float invR = fastRecipPos(rEff);
        const float rho2 = d2 * (invR * invR);
        const float omr = 1.0f - rho2;
        const float sIn = 0.25f + 0.75f * smooth(0.0f, 0.10f, s);
        const float sFade = sIn * (1.0f - s) * (1.0f - s);
        const float aa = (rPhys < rEff) ? (rPhys * invR) : 1.0f;
        const float contrib = omr * omr * sFade * aa * invR;
        accumRaw += contrib;
        coreRaw += contrib * omr * (1.0f - 0.45f * s);
    }
    const float accum = accumRaw * (0.5f * dt);
    if (accum <= 1e-4f) return {0, 0, 0};
    const float tau = accum * (0.36f + 0.64f * c.activity) * 2.15f;
    const float inten = tau * fastRecipPos(1.0f + tau);
    if (inten <= 0.004f) return {0, 0, 0};
    const float bestCore = std::clamp(coreRaw * fastRecipPos(accumRaw), 0.0f, 1.0f);
    return packGlow((208.0f + 47.0f * bestCore) * inten,
                    (124.0f + 92.0f * bestCore) * inten,
                    (54.0f + 96.0f * bestCore) * inten);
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
        const bool doDust = incDust && pointInRect(c->dustBox, px, py);
        const bool doIon = incIon && pointInRect(c->ionBox, px, py);
        if (doDust || doIon) {
            const LocalRay lr = makeLocalRay(*c, u);
            if (doDust) sum = addGlow(sum, evalDustSample(*c, lr, 1e30f));
            if (doIon) sum = addGlow(sum, evalIonSample(*c, lr, 1e30f));
        }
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

inline Color shadeCometNucleus(const CometSetup& c, Vec nView, Vec ray, float q, float dmh,
                               bool checkDustFg, bool checkIonFg)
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
    const float litWeight = 0.08f + 0.92f * fastSqrtPos(ndl) * (0.45f + 0.55f * ndl);
    Color lit = mix(nightCol, albedo, weight(litWeight));
    // Translucent foreground coma veil + sunlit rim baked directly into nucleus shading (0 overdraw).
    const float rim = std::clamp(1.0f - std::abs(nView.z), 0.0f, 1.0f);
    const float veil = (0.09f + rim * rim * (0.18f + 0.38f * ndl)) * c.activity;
    if (veil > 0.01f) lit = mix(lit, comaRimCol, weight(veil));
    // Exact per-pixel foreground tail integration strictly in front of the opaque nucleus (t <= tNucDist).
    // Since x(t) and u(t) are linear along the ray, a tail with origin <= 0 and hit-point <= 0 never
    // enters [0, tailLen] before the nucleus and can be skipped without normalizing the ray.
    if (checkDustFg || checkIonFg) {
        const float nIon = dot(nView, c.ionDir);
        const bool doIon = checkIonFg && (c.ionOrigLocal.x > 0.0f || nIon > 0.0f);
        bool doDust = false;
        if (checkDustFg) {
            const float dustOrigU = kDustChordCos * c.ionOrigLocal.x + kDustChordSin * c.ionOrigLocal.y;
            doDust = dustOrigU > 0.0f ||
                     (kDustChordCos * nIon + kDustChordSin * dot(nView, c.wakePerp)) > 0.0f;
        }
        if (doDust || doIon) {
            const float invL = invSqrt(q);
            const LocalRay lr = makeLocalRay(c, ray * invL);
            const float tNucDist = dmh * invL;
            GlowRgb fg{0, 0, 0};
            if (doDust) fg = addGlow(fg, evalDustSample(c, lr, tNucDist));
            if (doIon) fg = addGlow(fg, evalIonSample(c, lr, tNucDist));
            if (fg.r | fg.g | fg.b) {
                lit.r = std::min(255, lit.r + static_cast<int>(fg.r));
                lit.g = std::min(255, lit.g + static_cast<int>(fg.g));
                lit.b = std::min(255, lit.b + static_cast<int>(fg.b));
            }
        }
    }
    return lit;
}

template<bool Native>
inline void nucleusSample(const CometSetup& c, std::uint16_t* dst, int x, int y, int yOffset,
                          bool checkDustFg, bool checkIonFg)
{
    const Vec ray = rayAt(static_cast<float>(x) + 0.5f, static_cast<float>(y) + 0.5f);
    const float q = dot(ray, ray);
    const float d = dot(ray, c.center);
    if (d <= 0.0f) return;
    const float body = d * d + c.globe * q;
    if (body < 0.0f) return;
    const float dmh = d - fastSqrtPos(body);
    const float tNuc = dmh * fastRecipPos(q);
    if (tNuc <= nearPlane) return;
    const Vec nView = (ray * tNuc - c.center) * c.invRadius;
    dst[(y - yOffset) * width + x] = encodeColor<Native>(
        shadeCometNucleus(c, nView, ray, q, dmh, checkDustFg, checkIonFg));
}

template<bool Native>
inline void nucleusDrawCell2(const CometSetup& c, std::uint16_t* dst, int x, int y, int yOffset,
                             float rx, float ry, float qy, float d, float a2Sq,
                             bool checkDustFg, bool checkIonFg)
{
    const float q = rx * rx + qy;
    const float body = d * d + c.globe * q;
    const float m2 = c.edgeMargin2 * (0.5f + 0.5f * q) + a2Sq;
    if (d <= -c.alongMargin2 || body < -m2) return;
    if (d > c.alongMargin2 && body > m2) {
        const float dmh = d - fastSqrtPos(body);
        const float tNuc = dmh * fastRecipPos(q);
        const Vec ray{rx, ry, 1.0f};
        const Vec nView = (ray * tNuc - c.center) * c.invRadius;
        const std::uint16_t px = encodeColor<Native>(
            shadeCometNucleus(c, nView, ray, q, dmh, checkDustFg, checkIonFg));
        auto* r0 = dst + (y - yOffset) * width + x;
        r0[0] = r0[1] = px;
        auto* r1 = r0 + width;
        r1[0] = r1[1] = px;
        return;
    }
    nucleusSample<Native>(c, dst, x, y, yOffset, checkDustFg, checkIonFg);
    nucleusSample<Native>(c, dst, x + 1, y, yOffset, checkDustFg, checkIonFg);
    nucleusSample<Native>(c, dst, x, y + 1, yOffset, checkDustFg, checkIonFg);
    nucleusSample<Native>(c, dst, x + 1, y + 1, yOffset, checkDustFg, checkIonFg);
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
    const bool checkDustFg = c.dustVisible && rectsOverlap(c.dustBox, box);
    const bool checkIonFg = c.ionVisible && rectsOverlap(c.ionBox, box);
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
                const float dmh = d - fastSqrtPos(body);
                const float tNuc = dmh * fastRecipPos(q);
                if (tNuc > nearPlane) {
                    const Vec ray{rx, ry, 1.0f};
                    const Color col = shadeCometNucleus(
                        c, (ray * tNuc - c.center) * c.invRadius, ray, q, dmh,
                        checkDustFg, checkIonFg);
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
                                             rx, ry, qy, rx * c.center.x + cyz, a2Sq,
                                             checkDustFg, checkIonFg);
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
                nucleusDrawCell2<Native>(c, dst, x, y, yOffset, rx, ry, qy, d, a2Sq,
                                         checkDustFg, checkIonFg);
            }
        }
        return;
    }
    const int y0 = std::max(box.top, stripY0);
    const int y1 = std::min(box.bottom, stripY1);
    for (int y = y0; y < y1; ++y) {
        for (int x = box.left; x < box.right; ++x) {
            nucleusSample<Native>(c, dst, x, y, yOffset, checkDustFg, checkIonFg);
        }
    }
}

template<bool Native>
void renderCometImpl(const CometSetup& c, std::uint16_t* dst, int stripY0, int stripY1, int yOffset)
{
    if (!c.visible) return;
    const CometSetup* occ = c.nucleusVisible ? &c : nullptr;

    // 1. Fuse all glow layers (coma + dust + ion) sharing the same coarse step into a single
    //    additive pass (skipping nucleus-interior tiles). Foreground tail segments strictly in
    //    front of the nucleus (t <= tNucDist) are integrated directly in shadeCometNucleus().
    auto renderGlowStep = [&](int step) {
        const bool incComa = c.comaVisible && (c.comaStep == step);
        const bool incDust = c.dustVisible && (c.dustStep == step);
        const bool incIon = c.ionVisible && (c.ionStep == step);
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
