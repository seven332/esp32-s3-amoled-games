#include "celestial_traits.h"
#include "frame_profiler.h"
#include "platform_mem.h"
#include "raster.h"
#include "view.h"
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstring>
#include <new>

namespace far_daylight {
namespace {
using namespace scene;
struct Palette { Color sky, fog, ground, high; };

inline constexpr Color toColor(TraitRgb c) { return {c.r, c.g, c.b}; }

inline constexpr Palette worldPalette(WorldKind kind)
{
    const auto& wt = worldTraits(kind);
    return {toColor(wt.sky), toColor(wt.fog), toColor(wt.ground), toColor(wt.high)};
}

template <bool Native>
inline std::uint16_t encodeSkyRgb565(int r, int g, int b)
{
    const auto raw = static_cast<std::uint16_t>((r << 11) | (g << 5) | b);
    return Native ? raw : __builtin_bswap16(raw);
}

template <bool Native>
inline std::uint16_t decodeSkyRgb565(std::uint16_t p)
{
    return Native ? p : __builtin_bswap16(p);
}

}

namespace scene {
namespace {
FAR_DAYLIGHT_DRAM const std::uint32_t mistBayerPack[4]{
    0x0a020800u, 0x060e040cu, 0x09010b03u, 0x050d070fu
};
}

FAR_DAYLIGHT_IRAM [[gnu::noinline]] void copyBandSwapped(std::uint16_t* dst, const std::uint16_t* src, int pixelCount)
{
    copyBandSwappedImpl(dst, src, pixelCount);
}

FAR_DAYLIGHT_IRAM [[gnu::noinline]] void copyBandBlendedSwapped(std::uint16_t* dst, const std::uint16_t* src,
                                                                int pixelCount, std::uint32_t targetPacked,
                                                                int weight, int yBegin)
{
    copyBandBlendedSwappedImpl(dst, src, pixelCount, targetPacked, weight, yBegin);
}

FAR_DAYLIGHT_IRAM [[gnu::noinline]] void Target::fillFlatTrapezoid(const FlatTrap& t)
{
    fillFlatTrapezoidImpl(t);
}

FAR_DAYLIGHT_IRAM [[gnu::noinline]] void Target::fillGouraudTrapezoidFastNative(const GouraudTrapFast& t)
{
    fillGouraudTrapezoidFastImpl<true>(t);
}

[[gnu::noinline]] void Target::fillGouraudTrapezoidFastSwapped(const GouraudTrapFast& t)
{
    fillGouraudTrapezoidFastImpl<false>(t);
}

FAR_DAYLIGHT_IRAM [[gnu::noinline]] void Target::mistPuffPreparedNative(const QueuedMist& m) const
{
    mistPuffPreparedImpl<true>(m, mistBayerPack);
}

[[gnu::noinline]] void Target::mistPuffPreparedSwapped(const QueuedMist& m) const
{
    mistPuffPreparedImpl<false>(m, mistBayerPack);
}

FAR_DAYLIGHT_IRAM [[gnu::noinline]] void fillSkyRowNative(std::uint16_t* row, const std::uint16_t* zRow,
                                                          std::uint16_t skyEven, std::uint16_t skyOdd)
{
    fillSkyRowSwarImpl(row, zRow, skyEven, skyOdd);
}

FAR_DAYLIGHT_IRAM [[gnu::noinline]] void Target::replayPhase0(const BandQueue& q, int band) const
{
    for (std::uint16_t node = q.head0[band]; node != BandQueue::empty; node = q.nodes[node].next) {
        const std::uint16_t ref = q.nodes[node].tri;
        if (ref & BandQueue::preparedNodeFlag) {
            replayPreparedGouraud(q.preparedGouraud[ref & ~BandQueue::preparedNodeFlag]);
            continue;
        }
        const auto& tri = q.tris[ref];
        const RasterVertex a = BandQueue::unpackVertex(tri.a);
        const RasterVertex b = BandQueue::unpackVertex(tri.b);
        const RasterVertex c = BandQueue::unpackVertex(tri.c);
        if (tri.kind == 0) rasterizeGouraudSorted<true>(a, b, c);
        else if (tri.kind == 1) rasterizeFlatSorted(a, b, c, tri.payload);
        else shadowRasterizeSorted<true>(a, b, c, tri.payload);
    }
}
}

namespace {

struct SkyMoon {
    Vec centerView;
    Vec sunDirView;
    Vec parentDirView;
    Vec bodyRightView, bodyUpView, bodyFwdView;
    Rect box;
    float distSq;
    float globe;
    float invRadius;
    float planetshine;
    float edgeMargin2;
    float alongMargin2;
    MoonEclipseParams eclipse;
    const SpaceMaps::MoonSurface* surface;
    std::uint32_t seed;
    MoonKind kind;
    bool cellSafe;
};

struct SkyContext {
    float forward;
    float up;
    float density;
    int densityWeight;
    Vec sunView;
    Rect sunBox;
    float distSq;
    float photoR2;
    float invPhotoR;
    float photoTerm;
    float haloTerm;
    float invHaloR2;
    StarKind starKind;
    Color sunCore;
    Color sunLimb;
    Color haloInner;
    Color haloOuter;
    float haloGain;
    Palette palette;
    unsigned moonCount;
    std::array<SkyMoon, maxMoonsPerWorld> moons;
};

float smoothstep01(float e0, float e1, float x)
{
    const float t = std::clamp((x - e0) / (e1 - e0), 0.0f, 1.0f);
    return t * t * (3.0f - 2.0f * t);
}

struct AtmoLighting {
    Palette palette;
    Color cloudColor;
    float daylight;
};

AtmoLighting computeAtmoLighting(const Survey& game, SectorPos camPos, const Palette& base)
{
    const auto& world = game.world();
    const auto& hostStar = game.hostStar();
    const Vec radial = unit(camPos - world.center);
    const float sunElev = dot(unit(hostStar.center - camPos), radial);
    // Preserve exact daytime palette for sunElev >= 0.34, glow warm at twilight, and darken smoothly at night.
    const float daylight = smoothstep01(-0.14f, 0.28f, sunElev);
    const float twilight = smoothstep01(-0.22f, 0.02f, sunElev) * (1.0f - smoothstep01(0.02f, 0.34f, sunElev));
    const Color nightSky{8, 12, 24};
    const Color nightFog{15, 19, 34};
    const Color duskHorizon = toColor(starTraits(hostStar.kind).duskHorizon);

    const int dayW = static_cast<int>(daylight * 256.0f + 0.5f);
    const int duskW = static_cast<int>(twilight * 150.0f + 0.5f);
    Palette eff = base;
    eff.sky = mix(nightSky, base.sky, dayW);
    eff.fog = mix(mix(nightFog, base.fog, dayW), duskHorizon, duskW);
    eff.ground = mix(mix(nightFog, base.ground, dayW), duskHorizon, duskW / 3);
    eff.high = mix(nightFog, base.high, dayW);
    const Color dayCloud = mix(base.fog, base.high, 145);
    const Color nightCloud{16, 20, 34};
    const Color cloudColor = mix(mix(nightCloud, dayCloud, dayW), duskHorizon, duskW / 2);
    return {eff, cloudColor, daylight};
}

void prepareSky(const Survey& game, const Camera& cam, const SpaceMaps& space,
                const Palette& p, float altitude, SkyContext& ctx)
{
    const auto& world = game.world();
    const auto& hostStar = game.hostStar();
    const auto& style = starTraits(hostStar.kind);
    const Vec radial = unit(cam.position - world.center);
    const float density = std::clamp((135.0f - altitude) * (1.0f / 125.0f), 0.0f, 1.0f);
    const Vec toStar = hostStar.center - cam.position;
    const Vec sunView = cam.toView(toStar);
    const float distSq = dot(sunView, sunView);
    const float photoR = hostStar.radius;
    const float photoR2 = photoR * photoR;
    // Match the 3.2x space corona at the atmosphere boundary and broaden softly through dense air.
    const float haloR = photoR * (3.2f + 0.5f * density);
    const float haloR2 = haloR * haloR;
    const Rect sunBox = sphereBounds(sunView, haloR);
    const float sunElev = dot(unit(toStar), radial);
    const float lowSun = std::clamp(1.0f - std::max(0.0f, sunElev) * 2.2f, 0.0f, 1.0f);
    const int redden = static_cast<int>(lowSun * lowSun * density * 256.0f);
    const Color sunCore = mix(toColor(style.skyCoreBase), toColor(style.skyCoreRedden), redden / 2);
    const Color sunLimb = mix(toColor(style.skyLimbBase), toColor(style.skyLimbRedden), redden);
    const Color haloInner = mix(sunLimb, p.fog, static_cast<int>(density * 48.0f));
    const Color haloOuter = mix(toColor(style.skyOuterBase), p.fog, static_cast<int>(density * 92.0f));
    ctx.forward = dot(cam.forward, radial);
    ctx.up = dot(cam.up, radial);
    ctx.density = density;
    ctx.densityWeight = static_cast<int>(256 * density);
    ctx.sunView = sunView;
    ctx.sunBox = sunBox;
    ctx.distSq = distSq;
    ctx.photoR2 = photoR2;
    ctx.invPhotoR = 1.0f / photoR;
    ctx.photoTerm = photoR2 - distSq;
    ctx.haloTerm = haloR2 - distSq;
    ctx.invHaloR2 = 1.0f / haloR2;
    ctx.starKind = hostStar.kind;
    ctx.sunCore = sunCore;
    ctx.sunLimb = sunLimb;
    ctx.haloInner = haloInner;
    ctx.haloOuter = haloOuter;
    ctx.haloGain = 0.74f + 0.24f * density;
    ctx.palette = p;
    ctx.moonCount = 0u;
    const unsigned activePlanet = game.planet();
    const unsigned mc = game.activeMoonCount();
    for (unsigned mi = 0; mi < mc && ctx.moonCount < maxMoonsPerWorld; ++mi) {
        const auto& moon = game.moon(mi);
        if (moon.parentWorld != activePlanet) continue;
        const Vec centerView = cam.toView(moon.center - cam.position);
        const Rect box = sphereBounds(centerView, moon.radius);
        if (box.empty()) continue;
        const float mDistSq = dot(centerView, centerView);
        const float mDist = std::sqrt(mDistSq);
        const Vec mSunDir = cam.toView(game.moonStarLight(mi));
        const Vec mParentDir = cam.toView(unit(world.center - moon.center));
        const float parentSunlit = std::max(0.0f, dot(mParentDir * -1.0f, mSunDir));
        ctx.moons[ctx.moonCount++] = {
            centerView,
            mSunDir,
            mParentDir,
            cam.toView(moon.bodyRight),
            cam.toView(moon.bodyUp),
            cam.toView(moon.bodyForward),
            box,
            mDistSq,
            moon.radius * moon.radius - mDistSq,
            1.0f / moon.radius,
            parentSunlit * worldTraits(world.kind).moonPlanetshineCoeff,
            1.48f * mDist * moon.radius * pixelAngle,
            0.70710678f * mDist * pixelAngle,
            prepareMoonEclipse(cam, world, hostStar, centerView, moon.radius),
            space.findReadyMoonSurface(moon),
            moon.seed,
            moon.kind,
            mDist > moon.radius + nearPlane * 2.0f,
        };
    }
    if (ctx.moonCount > 1u && ctx.moons[0].distSq < ctx.moons[1].distSq) {
        std::swap(ctx.moons[0], ctx.moons[1]);
    }
}

template <bool Native>
void atmosphereSunBand(const SkyContext& ctx, int yBegin, int yEnd, int yOffset,
                       std::uint16_t* out, const std::uint16_t* depth)
{
    if (ctx.sunBox.empty()) return;
    const int firstY = std::max(yBegin, ctx.sunBox.top);
    const int lastY = std::min(yEnd, ctx.sunBox.bottom);
    if (firstY >= lastY) return;
    const auto& style = starTraits(ctx.starKind);
    const float u1 = style.skyU1;
    const float u2 = style.skyU2;
    const float rxStart = (static_cast<float>(ctx.sunBox.left) + 0.5f - width * 0.5f) * pixelAngle;
    const float dStepX = pixelAngle * ctx.sunView.x;
    for (int y = firstY; y < lastY; ++y) {
        auto* row = out + (y - yOffset) * width;
        const auto* zRow = depth + (y - yOffset) * width;
        const float ry = (height * 0.5f - (static_cast<float>(y) + 0.5f)) * pixelAngle;
        const float qy = ry * ry + 1.0f;
        const float dY = ry * ctx.sunView.y + ctx.sunView.z;
        const int dEven = (y & 1) ? 224 : 32;
        const int dOdd = (y & 1) ? 96 : 160;
        const int dToggle = dEven ^ dOdd;
        int round = (ctx.sunBox.left & 1) ? dOdd : dEven;
        float rx = rxStart;
        float d = rx * ctx.sunView.x + dY;
        for (int x = ctx.sunBox.left; x < ctx.sunBox.right; ++x, round ^= dToggle, rx += pixelAngle, d += dStepX) {
            if (zRow[x] != 0) continue;
            if (d <= 0.0f) continue;
            const float q = rx * rx + qy;
            const float halo = d * d + ctx.haloTerm * q;
            if (halo <= 0.0f) continue;
            const float body = d * d + ctx.photoTerm * q;
            const float invLen = invSqrt(q);
            if (body >= 0.0f) {
                const float mu = std::clamp(std::sqrt(body) * ctx.invPhotoR * invLen, 0.0f, 1.0f);
                const float oneMinusMu = 1.0f - mu;
                const float limbT = std::clamp(oneMinusMu * (u1 + u2 * oneMinusMu) * 1.45f, 0.0f, 1.0f);
                const Color disc = mix(ctx.sunCore, ctx.sunLimb, static_cast<int>(limbT * 256.0f));
                row[x] = Native ? packNative(disc) : pixel(disc);
                continue;
            }
            const float bSq = std::max(ctx.photoR2, ctx.distSq - d * d * (invLen * invLen));
            const float taper = std::clamp(1.0f - bSq * ctx.invHaloR2, 0.0f, 1.0f);
            if (taper <= 0.0f) continue;
            const float invU = ctx.photoR2 * fastRecipPos(bSq);
            const float taper3 = taper * taper * taper;
            const float glow = taper3 * (0.20f * invU + 0.80f * invU * invU) * ctx.haloGain;
            const int w = static_cast<int>(std::clamp(glow, 0.0f, 1.0f) * 256.0f);
            if (w < 3) continue;
            const Color tint = mix(ctx.haloOuter, ctx.haloInner,
                                   static_cast<int>(std::clamp(invU * 1.15f, 0.0f, 1.0f) * 256.0f));
            const int er = (tint.r * w) >> 8;
            const int eg = (tint.g * w) >> 8;
            const int eb = (tint.b * w) >> 8;
            const int base = decodeSkyRgb565<Native>(row[x]);
            const int r = std::min(31, (base >> 11) + (((er << 5) + round) >> 8));
            const int g = std::min(63, ((base >> 5) & 63) + (((eg << 6) + round) >> 8));
            const int b = std::min(31, (base & 31) + (((eb << 5) + round) >> 8));
            row[x] = encodeSkyRgb565<Native>(r, g, b);
        }
    }
}

inline float skyFastSqrtPos(float x) { return x > 1e-12f ? x * invSqrt(x) : 0.0f; }

struct SkyRgbF { float r, g, b; };

inline SkyRgbF evalAtmoRgbF(const SkyContext& ctx, float elevation, float* fogTOut = nullptr)
{
    if (elevation >= 0.0f) {
        const float u = std::clamp(1.0f - elevation * 2.0f, 0.0f, 1.0f);
        // C1 smooth at both zenith (u = 0) and horizon (u = 1), matching baseline sky height at mid-elevation.
        const float fogT = u * u * u * (4.0f - 3.0f * u);
        if (fogTOut) *fogTOut = fogT;
        const float skyT = 1.0f - fogT;
        return {
            static_cast<float>(ctx.palette.sky.r) * skyT + static_cast<float>(ctx.palette.fog.r) * fogT,
            static_cast<float>(ctx.palette.sky.g) * skyT + static_cast<float>(ctx.palette.fog.g) * fogT,
            static_cast<float>(ctx.palette.sky.b) * skyT + static_cast<float>(ctx.palette.fog.b) * fogT,
        };
    }
    if (fogTOut) *fogTOut = 1.0f;
    // C1 smooth below-horizon atmospheric haze deepening gently toward daylight-modulated ground tone.
    const float belowW = 0.36f * smoothstep01(0.0f, 0.38f, -elevation);
    const float fogW = 1.0f - belowW;
    return {
        static_cast<float>(ctx.palette.fog.r) * fogW + static_cast<float>(ctx.palette.ground.r) * belowW,
        static_cast<float>(ctx.palette.fog.g) * fogW + static_cast<float>(ctx.palette.ground.g) * belowW,
        static_cast<float>(ctx.palette.fog.b) * fogW + static_cast<float>(ctx.palette.ground.b) * belowW,
    };
}

inline SkyRgbF evalSkyRgbF(const SkyContext& ctx, float y)
{
    const float elevation = ctx.forward + ctx.up * ((height * 0.5f - y) * (1.0f / focal));
    const SkyRgbF atmo = evalAtmoRgbF(ctx, elevation);
    const float d = ctx.density;
    const float invD = 1.0f - d;
    return {7.0f * invD + atmo.r * d, 11.0f * invD + atmo.g * d, 22.0f * invD + atmo.b * d};
}

template <bool Native>
void atmosphereMoonBand(const SkyContext& ctx, int yBegin, int yEnd, int yOffset,
                        std::uint16_t* out, const std::uint16_t* depth)
{
    if (ctx.moonCount == 0u) return;
    static_assert(width % 2 == 0 && height % 2 == 0 && bandHeight % 2 == 0,
                  "atmosphereMoonBand requires 2-aligned viewport and bands");
    const float invFocal = 1.0f / focal;
    auto rowAtmo = [&](int y, int& sr, int& sg, int& sb, int& tw) {
        const float elevation = ctx.forward + ctx.up * ((height * 0.5f - static_cast<float>(y)) * invFocal);
        float fogT = 1.0f;
        const SkyRgbF atmo = evalAtmoRgbF(ctx, elevation, &fogT);
        sr = (static_cast<int>(atmo.r + 0.5f) * ctx.densityWeight) >> 8;
        sg = (static_cast<int>(atmo.g + 0.5f) * ctx.densityWeight) >> 8;
        sb = (static_cast<int>(atmo.b + 0.5f) * ctx.densityWeight) >> 8;
        tw = static_cast<int>(
            std::clamp(1.0f - ctx.density * (0.10f + 0.42f * fogT), 0.0f, 1.0f) * 256.0f + 0.5f);
    };
    auto blendMoonPx = [](Color lit, int sr, int sg, int sb, int tw) -> std::uint16_t {
        const Color blended{
            std::min(255, sr + ((lit.r * tw) >> 8)),
            std::min(255, sg + ((lit.g * tw) >> 8)),
            std::min(255, sb + ((lit.b * tw) >> 8)),
        };
        return Native ? packNative(blended) : pixel(blended);
    };
    for (unsigned mi = 0; mi < ctx.moonCount; ++mi) {
        const auto& m = ctx.moons[mi];
        if (m.box.empty()) continue;
        const int xGrid0 = m.box.left & ~1;
        const int xGrid1 = std::min(width, (m.box.right + 1) & ~1);
        const int yGridTop = m.box.top & ~1;
        const int yGridBot = std::min(height, (m.box.bottom + 1) & ~1);
        const int firstY = std::max(yBegin, yGridTop);
        const int lastY = std::min(yEnd, yGridBot);
        if (firstY >= lastY || xGrid0 >= xGrid1) continue;
        const float a2Sq = m.alongMargin2 * m.alongMargin2;
        constexpr float rxStep2 = 2.0f * pixelAngle;
        const float dStep2 = rxStep2 * m.centerView.x;
        const float rxStart = (static_cast<float>(xGrid0) + 1.0f - width * 0.5f) * pixelAngle;
        auto shadeSkyMoonAt = [&](int px, int py, int sr, int sg, int sb, int tw, std::uint16_t* row) {
            const float rx = (static_cast<float>(px) + 0.5f - width * 0.5f) * pixelAngle;
            const float ry = (height * 0.5f - (static_cast<float>(py) + 0.5f)) * pixelAngle;
            const float q = rx * rx + ry * ry + 1.0f;
            const float d = rx * m.centerView.x + ry * m.centerView.y + m.centerView.z;
            if (d <= 0.0f) return;
            const float body = d * d + m.globe * q;
            if (body < 0.0f) return;
            const float tMoon = (d - skyFastSqrtPos(body)) * fastRecipPos(q);
            if (tMoon <= nearPlane) return;
            const Vec ray{rx, ry, 1.0f};
            const Vec hitPt = ray * tMoon;
            const Vec nView = (hitPt - m.centerView) * m.invRadius;
            const Vec bn{dot(nView, m.bodyRightView), dot(nView, m.bodyUpView), dot(nView, m.bodyFwdView)};
            const Color lit = shadeMoonPixel(m.kind, m.seed, m.surface, nView, bn, hitPt,
                                             m.sunDirView, m.parentDirView, m.planetshine, m.eclipse);
            row[px] = blendMoonPx(lit, sr, sg, sb, tw);
        };
        for (int y = firstY; y < lastY; y += 2) {
            int sr0, sg0, sb0, tw0, sr1, sg1, sb1, tw1;
            rowAtmo(y, sr0, sg0, sb0, tw0);
            rowAtmo(y + 1, sr1, sg1, sb1, tw1);
            auto* row0 = out + (y - yOffset) * width;
            auto* row1 = row0 + width;
            const auto* zRow0 = depth + (y - yOffset) * width;
            const auto* zRow1 = zRow0 + width;
            const float ry = (height * 0.5f - (static_cast<float>(y) + 1.0f)) * pixelAngle;
            const float qy = ry * ry + 1.0f;
            float rx = rxStart;
            float d = rx * m.centerView.x + ry * m.centerView.y + m.centerView.z;
            for (int x = xGrid0; x < xGrid1; x += 2, rx += rxStep2, d += dStep2) {
                const bool ok00 = (zRow0[x] == 0);
                const bool ok10 = (zRow0[x + 1] == 0);
                const bool ok01 = (zRow1[x] == 0);
                const bool ok11 = (zRow1[x + 1] == 0);
                if (!(ok00 || ok10 || ok01 || ok11)) continue;
                const float q = rx * rx + qy;
                const float body = d * d + m.globe * q;
                const float m2 = m.edgeMargin2 * (0.5f + 0.5f * q) + a2Sq;
                if (d <= -m.alongMargin2 || body < -m2) continue;
                if (m.cellSafe && ok00 && ok10 && ok01 && ok11 && d > m.alongMargin2 && body > m2) {
                    const float tMoon = (d - skyFastSqrtPos(body)) * fastRecipPos(q);
                    const Vec ray{rx, ry, 1.0f};
                    const Vec hitPt = ray * tMoon;
                    const Vec nView = (hitPt - m.centerView) * m.invRadius;
                    const Vec bn{dot(nView, m.bodyRightView), dot(nView, m.bodyUpView), dot(nView, m.bodyFwdView)};
                    const Color lit = shadeMoonPixel(m.kind, m.seed, m.surface, nView, bn, hitPt,
                                                     m.sunDirView, m.parentDirView, m.planetshine, m.eclipse);
                    const std::uint16_t px0 = blendMoonPx(lit, sr0, sg0, sb0, tw0);
                    const std::uint16_t px1 = blendMoonPx(lit, sr1, sg1, sb1, tw1);
                    row0[x] = row0[x + 1] = px0;
                    row1[x] = row1[x + 1] = px1;
                    continue;
                }
                if (ok00) shadeSkyMoonAt(x, y, sr0, sg0, sb0, tw0, row0);
                if (ok10) shadeSkyMoonAt(x + 1, y, sr0, sg0, sb0, tw0, row0);
                if (ok01) shadeSkyMoonAt(x, y + 1, sr1, sg1, sb1, tw1, row1);
                if (ok11) shadeSkyMoonAt(x + 1, y + 1, sr1, sg1, sb1, tw1, row1);
            }
        }
    }
}

template <bool Native>
void atmosphereSkyBand(const SkyContext& ctx, int yBegin, int yEnd, int yOffset,
                       std::uint16_t* out, const std::uint16_t* depth)
{
    const bool aligned4 = ((reinterpret_cast<std::uintptr_t>(out) | reinterpret_cast<std::uintptr_t>(depth)) & 3u) == 0;
    auto packSkyDithered = [](const SkyRgbF& rgb, float bayer) -> std::uint16_t {
        const int r = std::clamp(static_cast<int>(rgb.r * (31.0f / 255.0f) + bayer), 0, 31);
        const int g = std::clamp(static_cast<int>(rgb.g * (63.0f / 255.0f) + bayer), 0, 63);
        const int b = std::clamp(static_cast<int>(rgb.b * (31.0f / 255.0f) + bayer), 0, 31);
        return encodeSkyRgb565<Native>(r, g, b);
    };
    for (int y = yBegin; y < yEnd; ++y) {
        const SkyRgbF c = evalSkyRgbF(ctx, static_cast<float>(y));
        const float bEven = (y & 1) ? 0.875f : 0.125f;
        const float bOdd = (y & 1) ? 0.375f : 0.625f;
        const std::uint16_t skyEven = packSkyDithered(c, bEven);
        const std::uint16_t skyOdd = packSkyDithered(c, bOdd);
        auto* row = out + (y - yOffset) * width;
        const auto* zRow = depth + (y - yOffset) * width;
        if (aligned4) {
            if constexpr (Native) fillSkyRowNative(row, zRow, skyEven, skyOdd);
            else fillSkyRowSwarImpl(row, zRow, skyEven, skyOdd);
        } else {
            for (int x = 0; x < width; ++x) {
                if (zRow[x] == 0) row[x] = (x & 1) ? skyOdd : skyEven;
            }
        }
    }
    atmosphereSunBand<Native>(ctx, yBegin, yEnd, yOffset, out, depth);
    atmosphereMoonBand<Native>(ctx, yBegin, yEnd, yOffset, out, depth);
}

// Keep Camera basis evaluation out-of-line so View::draw and View::drawDirect produce bit-identical
// FMA/vectorization rounding regardless of surrounding inlining decisions.
[[gnu::noinline]] Camera makeViewCamera(const Survey& game)
{
    const Vec f = game.forward();
    const Vec r = unit(cross(game.up(), f), {1, 0, 0});
    return {game.position(), f, r, cross(f, r)};
}

inline int cloudCoverWeight(bool landableWorld, float altitude)
{
    if (!landableWorld) return 0;
    const float raw = std::clamp(1.0f - std::abs(altitude - 120.0f) * (1.0f / 21.0f), 0.0f, 1.0f);
    // C1 ease-out at 99 m / 141 m removes harsh cloud-exit flashes while preserving the exact 120 m
    // opaque whiteout threshold (cover >= 31.5/32) in 7-bit (0..128) Bayer-dithered steps.
    const float cover = raw * raw * (2.0f - raw);
    constexpr float opaqueCover = 31.5f / 32.0f;
    if (cover >= opaqueCover) return 128;
    return std::min(127, static_cast<int>(cover * (128.0f / opaqueCover) + 0.5f));
}

BandPostOp makeFramePostOp(Color cloudColor, int cloud, bool flying)
{
    BandPostOp op{};
    if (cloud > 0 && cloud < 128) {
        op.blendTargetPacked = expandRgb565(packNative(cloudColor));
        op.blendWeight = static_cast<std::uint8_t>(cloud);
    }
    if (flying) {
        op.crosshairPixel = pixel({197, 222, 226});
        op.crosshairX = static_cast<std::int16_t>(width / 2);
        op.crosshairY = static_cast<std::int16_t>(height / 2);
        op.crosshairRadius = 6u;
    }
    return op;
}
}

View::View(SpaceMaps& space, ParallelExecutor parallel) : space_(space), parallel_(parallel)
{
    constexpr std::size_t bandBytes = static_cast<std::size_t>(width) * bandHeight * sizeof(std::uint16_t);
    auto allocBand = []() -> std::uint16_t* {
        return static_cast<std::uint16_t*>(allocInternal(bandBytes));
    };
    void* qMem = allocPsram(sizeof(BandQueue));
    bandPixels_[0] = allocBand();
    bandDepth_[0] = allocBand();
    if (bandPixels_[0] && bandDepth_[0] && qMem) {
        bandQueue_ = new (qMem) BandQueue{};
        if (parallel_.run) {
            bandPixels_[1] = allocBand();
            bandDepth_[1] = allocBand();
            if (!bandPixels_[1] || !bandDepth_[1]) {
                freeBuffer(bandPixels_[1]);
                freeBuffer(bandDepth_[1]);
                bandPixels_[1] = nullptr;
                bandDepth_[1] = nullptr;
                parallel_ = {};
            }
        }
    } else {
        freeBuffer(bandPixels_[0]);
        freeBuffer(bandDepth_[0]);
        freeBuffer(qMem);
        bandPixels_[0] = nullptr;
        bandDepth_[0] = nullptr;
        bandQueue_ = nullptr;
        parallel_ = {};
    }
    terrainCache_ = createTerrainCache();
    stoneCache_ = createStoneCache();
    communityCache_ = createCommunityCache();
}

View::~View()
{
    destroyCommunityCache(communityCache_);
    destroyStoneCache(stoneCache_);
    destroyTerrainCache(terrainCache_);
    if (bandQueue_) {
        bandQueue_->~BandQueue();
        freeBuffer(bandQueue_);
    }
    for (int i = 0; i < ParallelExecutor::maxWorkers; ++i) {
        freeBuffer(bandPixels_[i]);
        freeBuffer(bandDepth_[i]);
    }
}

bool View::lastBandOverflowed() const
{
    return bandQueue_ && bandQueue_->overflowed();
}

void View::drawDirect(const Survey& game, std::uint16_t* out, std::uint16_t* depth)
{
    const float altitude = game.altitude();
    const bool hasWorld = game.activeWorldCount() > 0;
    const bool landableWorld = hasWorld && isLandableWorld(game.world().kind);
    const Palette base = worldPalette(hasWorld ? game.world().kind : WorldKind::canyonRocky);
    const int cloud = cloudCoverWeight(landableWorld, altitude);
    const AtmoLighting atmo = (landableWorld && (altitude <= 120.0f || cloud > 0))
        ? computeAtmoLighting(game, game.position(), base)
        : AtmoLighting{base, mix(base.fog, base.high, 145), 1.0f};
    const auto& p = atmo.palette;
    const auto cloudColor = atmo.cloudColor;
    const BandPostOp postOp = makeFramePostOp(cloudColor, cloud, game.mode() == Mode::flying);
    if (cloud == 128) {
        std::fill_n(out, width * height, pixel(cloudColor));
        if (postOp.crosshairRadius > 0u) applyCrosshairRange(out, 0, height, postOp);
    } else {
        const Camera cam = makeViewCamera(game);
        if (!landableWorld || altitude > 120) {
            drawSpace(game, cam, space_, out);
        } else {
            std::memset(depth, 0, width * height * sizeof(std::uint16_t));
            const Target target{out, depth, 0, height, 0, nullptr};
            drawTerrainPatches(game, cam, p.fog, altitude, atmo.daylight, target);
            SkyContext sky{};
            prepareSky(game, cam, space_, p, altitude, sky);
            atmosphereSkyBand<false>(sky, 0, height, 0, out, depth);
            drawTerrainStones(game, cam, p.fog, altitude, atmo.daylight, target, nullptr);
            drawCommunities(game, cam, p.fog, target, atmo.daylight, nullptr);
        }
        applySwappedPostOp(out, 0, height, postOp);
    }
}

void View::draw(const Survey& game, std::uint16_t* out, std::uint16_t* depth, bool keepDepth,
                RenderProfile* profile)
{
    const auto clock = profile ? profile->clockUs : nullptr;
    const std::uint32_t maxBakeUs = profile ? profile->maxBakeUs : 0u;
    if (profile) profile->reset(clock, maxBakeUs);
    if (!bandPixels_[0] || !bandDepth_[0] || !bandQueue_) {
        if (profile) profile->mode = RenderProfile::Mode::directFallback;
        drawDirect(game, out, depth);
        return;
    }
    const float altitude = game.altitude();
    const bool hasWorld = game.activeWorldCount() > 0;
    const bool landableWorld = hasWorld && isLandableWorld(game.world().kind);
    const Palette base = worldPalette(hasWorld ? game.world().kind : WorldKind::canyonRocky);
    // Use the same cloud color on both sides of the representation switch.
    const int cloud = cloudCoverWeight(landableWorld, altitude);
    const AtmoLighting atmo = (landableWorld && (altitude <= 120.0f || cloud > 0))
        ? computeAtmoLighting(game, game.position(), base)
        : AtmoLighting{base, mix(base.fog, base.high, 145), 1.0f};
    const auto& p = atmo.palette;
    const auto cloudColor = atmo.cloudColor;
    const BandPostOp postOp = makeFramePostOp(cloudColor, cloud, game.mode() == Mode::flying);
    if (cloud == 128) {
        if (profile) profile->mode = RenderProfile::Mode::cloudOpaque;
        std::fill_n(out, width * height, pixel(cloudColor));
        if (postOp.crosshairRadius > 0u) applyCrosshairRange(out, 0, height, postOp);
        if (landableWorld && terrainCache_) {
            const Camera cam = makeViewCamera(game);
            prewarmTerrainCache(game, cam, std::min(altitude, 119.0f));
        }
        return;
    }
    const Camera cam = makeViewCamera(game);
    if (!landableWorld || altitude > 120) {
        drawSpace(game, cam, space_, out, parallel_, bandPixels_, SpaceBakeMode::incremental, profile, postOp);
        return;
    }
    if (profile) profile->mode = RenderProfile::Mode::atmospheric;
    auto& q = *bandQueue_;
    q.reset();
    SkyContext sky{};
    const std::int64_t tFront0 = clock ? clock() : 0;
    TerrainFrameState terrainState{};
    const bool useParallelPatches =
        terrainCache_ != nullptr &&
        prepareTerrainFrame(game, cam, p.fog, altitude, atmo.daylight, terrainState);
    struct FrontEndJob {
        View* view;
        const Survey* game;
        const Camera* cam;
        const SpaceMaps* space;
        const Palette* palette;
        const TerrainFrameState* terrain;
        float altitude;
        float daylight;
        BandQueue* queue;
        SkyContext* sky;
        RenderProfile* profile;
        RenderProfile::ClockFn clock;

        void runPhase1() const
        {
            const std::int64_t t0 = clock ? clock() : 0;
            const Target phase1Recorder{nullptr, nullptr, 0, height, 0, queue, 1u};
            view->drawTerrainStones(*game, *cam, palette->fog, altitude, daylight,
                                    phase1Recorder, view->stoneCache_);
            drawCommunities(*game, *cam, palette->fog, phase1Recorder, daylight,
                            view->communityCache_);
            const std::int64_t t1 = clock ? clock() : 0;
            if (clock) profile->commUs = RenderProfile::elapsedUs(t0, t1);
            prepareSky(*game, *cam, *space, *palette, altitude, *sky);
            if (clock) profile->skyUs = RenderProfile::elapsedUs(t1, clock());
        }
    };
    FrontEndJob frontJob{this, &game, &cam, &space_, &p, useParallelPatches ? &terrainState : nullptr,
                         altitude, atmo.daylight, &q, &sky, profile, clock};
    if (useParallelPatches) {
        q.beginParallelPhase0();
        constexpr int patchesPerChunk = 4;
        const int patchChunks = (terrainState.patchCount + patchesPerChunk - 1) / patchesPerChunk;
        parallel_.dispatch(1 + patchChunks, [](void* raw, int idx, int) {
            const auto& j = *static_cast<const FrontEndJob*>(raw);
            if (idx == 0) {
                j.runPhase1();
                return;
            }
            const int chunk = idx - 1;
            const int begin = chunk * patchesPerChunk;
            const int end = std::min(j.terrain->patchCount, begin + patchesPerChunk);
            j.view->emitTerrainPatchRange(*j.game, *j.terrain, begin, end, *j.queue);
        }, &frontJob);
        linkTerrainPatchBatches(terrainState.patchCount, q);
        if (clock) profile->terrainUs = RenderProfile::elapsedUs(tFront0, clock());
    } else {
        parallel_.fork2(
            [](void* raw) {
                const auto& j = *static_cast<const FrontEndJob*>(raw);
                const std::int64_t t0 = j.clock ? j.clock() : 0;
                const Target terrainRecorder{nullptr, nullptr, 0, height, 0, j.queue, 0u};
                j.view->drawTerrainPatches(*j.game, *j.cam, j.palette->fog, j.altitude, j.daylight, terrainRecorder);
                if (j.clock) j.profile->terrainUs = RenderProfile::elapsedUs(t0, j.clock());
            },
            &frontJob,
            [](void* raw) { static_cast<const FrontEndJob*>(raw)->runPhase1(); },
            &frontJob);
    }
    if (profile) {
        profile->bandTris = static_cast<std::uint16_t>(q.triCount + q.preparedGouraudCount);
        profile->bandPreparedGouraud = q.preparedGouraudCount;
        profile->bandGouraudFallbacks = q.gouraudFallbackCount;
        profile->bandNodes = q.nodeCount;
        profile->bandCommTris = q.commTriCount;
        profile->bandCommNodes = q.commNodeCount;
        profile->bandMists = q.mistCount;
    }
    if (q.overflowed() && depth) {
        if (profile) profile->mode = RenderProfile::Mode::directFallback;
        std::memset(depth, 0, width * height * sizeof(std::uint16_t));
        const Target direct{out, depth, 0, height, 0, nullptr};
        drawTerrainPatches(game, cam, p.fog, altitude, atmo.daylight, direct);
        atmosphereSkyBand<false>(sky, 0, height, 0, out, depth);
        drawTerrainStones(game, cam, p.fog, altitude, atmo.daylight, direct, stoneCache_);
        drawCommunities(game, cam, p.fog, direct, atmo.daylight, communityCache_);
        if (postOp.blendWeight > 0u) {
            const std::int64_t tFade0 = clock ? clock() : 0;
            applySwappedBlend(out, width * height, postOp.blendTargetPacked, postOp.blendWeight, 0);
            if (clock) profile->fadeUs = RenderProfile::elapsedUs(tFade0, clock());
        }
        if (postOp.crosshairRadius > 0u) applyCrosshairRange(out, 0, height, postOp);
        return;
    }
    const std::int64_t tBands0 = clock ? clock() : 0;
    struct BandJob {
        const BandQueue* queue;
        const SkyContext* sky;
        std::uint16_t* const* bandPixels;
        std::uint16_t* const* bandDepth;
        std::uint16_t* out;
        std::uint16_t* depth;
        bool keepDepth;
        RenderProfile* profile;
        BandPostOp postOp;
    };
    BandJob job{&q, &sky, bandPixels_, bandDepth_, out, depth, keepDepth, profile, postOp};
    parallel_.dispatch(bandCount, [](void* raw, int idx, int worker) {
        assert(worker >= 0 && worker < ParallelExecutor::maxWorkers);
        const auto& j = *static_cast<const BandJob*>(raw);
        if (j.profile) ++j.profile->workerBands[worker];
        const int b = heavyFirstBand(idx);
        constexpr std::size_t bandBytes =
            static_cast<std::size_t>(width) * bandHeight * sizeof(std::uint16_t);
        auto* const pixels = j.bandPixels[worker];
        auto* const zBuf = j.bandDepth[worker];
        const int y0 = b * bandHeight;
        const int y1 = y0 + bandHeight;
        std::memset(zBuf, 0, bandBytes);
        const Target band{pixels, zBuf, y0, y1, y0, nullptr};
        band.replayPhase(*j.queue, 0, b);
        atmosphereSkyBand<true>(*j.sky, y0, y1, y0, pixels, zBuf);
        band.replayPhase(*j.queue, 1, b);
        band.replayMist(*j.queue);
        exportBand(j.out + y0 * width, pixels, y0, bandHeight, j.postOp);
        if (j.keepDepth && j.depth) std::memcpy(j.depth + y0 * width, zBuf, bandBytes);
    }, &job);
    if (clock) profile->bandReplayUs = RenderProfile::elapsedUs(tBands0, clock());
}
}
