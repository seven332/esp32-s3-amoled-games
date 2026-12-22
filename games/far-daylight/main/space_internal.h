#pragma once

#include "celestial_traits.h"
#include "frame_profiler.h"
#include "noise.h"
#include "platform_mem.h"
#include "space_view.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>

#if defined(__GNUC__) || defined(__clang__)
#define FAR_DAYLIGHT_ALWAYS_INLINE __attribute__((always_inline)) inline
#else
#define FAR_DAYLIGHT_ALWAYS_INLINE inline
#endif

namespace far_daylight::space_detail {

inline constexpr int dustSize = SpaceMaps::dustSize;
inline constexpr int mapSize = SpaceMaps::surfaceSize;
inline constexpr int starMapSize = SpaceMaps::starSurfaceSize;
inline constexpr int moonMapSize = SpaceMaps::moonSurfaceSize;
inline constexpr float starCoronaScale = 3.2f;
inline constexpr scene::Color spaceColor{3, 5, 13};
inline constexpr int spaceRed = spaceColor.r >> 3;
inline constexpr int spaceGreen = spaceColor.g >> 2;
inline constexpr int spaceBlue = spaceColor.b >> 3;
inline constexpr int maxProjectedStars = 192;
inline constexpr unsigned maxActiveBeltFragments = 48;
inline constexpr unsigned maxActiveBeltSpecks = 176;
inline constexpr unsigned maxClippedBeltTris = 32;

inline constexpr scene::Color toColor(TraitRgb c) { return {c.r, c.g, c.b}; }

struct Rgb8 {
    std::uint8_t r, g, b;
};

constexpr std::array<Rgb8, 256> makeStarLut(StarKind kind)
{
    struct Stop {
        int pos;
        int r, g, b;
    };
    constexpr Stop yellowStops[6]{
        // G-type warm yellow main-sequence photosphere blackbody ramp
        {0, 104, 30, 6},     {64, 204, 82, 16},   {128, 252, 158, 50},
        {184, 255, 214, 118}, {224, 255, 242, 194}, {255, 255, 254, 244},
    };
    constexpr Stop redStops[6]{
        // M-type cool crimson red dwarf photosphere blackbody ramp
        {0, 44, 6, 8},       {64, 132, 20, 16},   {128, 216, 48, 28},
        {184, 248, 102, 52}, {224, 255, 168, 96}, {255, 255, 232, 178},
    };
    const Stop* s = yellowStops;
    switch (kind) {
    case StarKind::yellowG: s = yellowStops; break;
    case StarKind::redM: s = redStops; break;
    }
    std::array<Rgb8, 256> lut{};
    for (int i = 0; i < 256; ++i) {
        int seg = 0;
        while (seg < 4 && i > s[seg + 1].pos) ++seg;
        const int span = s[seg + 1].pos - s[seg].pos;
        const int dt = i - s[seg].pos;
        const int r = s[seg].r + (s[seg + 1].r - s[seg].r) * dt / span;
        const int g = s[seg].g + (s[seg + 1].g - s[seg].g) * dt / span;
        const int b = s[seg].b + (s[seg + 1].b - s[seg].b) * dt / span;
        lut[i] = {static_cast<std::uint8_t>(r), static_cast<std::uint8_t>(g), static_cast<std::uint8_t>(b)};
    }
    return lut;
}

inline constexpr std::array<std::array<Rgb8, 256>, starKindCount> starBlackbody{
    makeStarLut(StarKind::yellowG),
    makeStarLut(StarKind::redM),
};

struct GasGiantPalette {
    scene::Color belt, band, zone, pole, storm, air, ringBright, ringDust;
};

inline constexpr GasGiantPalette gasGiantPalettes[4]{
    // 0: Saturn gold / ochre
    {{154, 108, 64}, {212, 172, 108}, {242, 224, 178}, {108, 92, 74},
     {236, 164, 98}, {238, 206, 148}, {236, 216, 178}, {168, 144, 112}},
    // 1: Jovian ivory / rust
    {{158, 82, 54}, {198, 144, 96}, {240, 232, 216}, {96, 86, 82},
     {216, 96, 62}, {232, 184, 140}, {218, 200, 174}, {146, 126, 108}},
    // 2: Cerulean ice-giant
    {{44, 96, 168}, {102, 176, 226}, {206, 238, 250}, {34, 62, 126},
     {168, 226, 252}, {146, 212, 255}, {198, 224, 244}, {118, 154, 188}},
    // 3: Rose-amber / copper
    {{138, 68, 62}, {206, 132, 108}, {244, 212, 184}, {78, 56, 72},
     {246, 174, 132}, {236, 168, 142}, {234, 204, 182}, {158, 126, 114}},
};

inline const GasGiantPalette& gasGiantPalette(std::uint32_t seed)
{
    return gasGiantPalettes[(seed >> 2) & 3u];
}

// Smooth trig-free periodic wave in [-1, +1] for non-negative bounded x.
inline float fastWave(float x)
{
    const float f = x - static_cast<float>(static_cast<int>(x));
    return f * (1.0f - f) * 8.0f - 1.0f;
}

struct RingSample {
    float opacity;
    float tone;
};

inline RingSample ringProfile(float u, std::uint32_t seed)
{
    using namespace procedural;
    const float edge = smooth(0.0f, 0.045f, u) * (1.0f - smooth(0.945f, 1.0f, u));
    if (edge <= 0.001f) return {0.0f, 0.0f};
    const float bStart = smooth(0.18f, 0.25f, u);
    const float aRegion = smooth(0.68f, 0.72f, u);
    const float cassini = 1.0f - 0.94f * smooth(0.605f, 0.630f, u) * (1.0f - smooth(0.685f, 0.710f, u));
    const float encke = 1.0f - 0.52f * smooth(0.858f, 0.868f, u) * (1.0f - smooth(0.878f, 0.888f, u));
    const float ph1 = static_cast<float>((seed >> 5) & 63u) * (1.0f / 64.0f);
    const float ph2 = static_cast<float>((seed >> 11) & 63u) * (1.0f / 64.0f);
    const float fine1 = fastWave(u * 19.0f + ph1);
    const float fine2 = fastWave(u * 43.0f + ph2);
    const float baseOpacity = lerp(0.22f, lerp(0.86f, 0.58f, aRegion), bStart);
    const float modulated = std::clamp(baseOpacity + (0.09f * fine1 + 0.045f * fine2) * bStart, 0.06f, 0.94f);
    const float opacity = edge * modulated * cassini * encke;
    const float baseTone = lerp(0.26f, lerp(0.84f, 0.66f, aRegion), bStart);
    const float tone = std::clamp(baseTone + 0.14f * fine1 + 0.06f * fine2, 0.0f, 1.0f);
    return {opacity, tone};
}

inline int weight(float t)
{
    return static_cast<int>(std::clamp(t, 0.0f, 1.0f) * 256);
}

inline float signOf(float v) { return v < 0 ? -1.0f : 1.0f; }

inline Vec mapNormal(float u, float v)
{
    const float z = 1.0f - std::abs(u) - std::abs(v);
    if (z < 0) return unit({(1.0f - std::abs(v)) * signOf(u), (1.0f - std::abs(u)) * signOf(v), z});
    return unit({u, v, z});
}

FAR_DAYLIGHT_ALWAYS_INLINE std::uint32_t expand565(std::uint16_t p)
{
    const std::uint32_t v = p;
    return (v | (v << 16)) & 0x07e0f81fu;
}

inline std::uint16_t packNativeRounded(scene::Color c)
{
    const unsigned r = static_cast<unsigned>(std::min(31, (std::clamp(c.r, 0, 255) + 4) >> 3));
    const unsigned g = static_cast<unsigned>(std::min(63, (std::clamp(c.g, 0, 255) + 2) >> 2));
    const unsigned b = static_cast<unsigned>(std::min(31, (std::clamp(c.b, 0, 255) + 4) >> 3));
    return static_cast<std::uint16_t>((r << 11) | (g << 5) | b);
}

inline float fastSqrtPos(float x) { return x > 1e-12f ? x * invSqrt(x) : 0.0f; }

inline int fastFloorInt(float x)
{
    const int i = static_cast<int>(x);
    return i - (x < static_cast<float>(i) ? 1 : 0);
}

inline int fastCeilInt(float x)
{
    const int i = static_cast<int>(x);
    return i + (x > static_cast<float>(i) ? 1 : 0);
}

#if defined(__GNUC__) || defined(__clang__)
using SpaceU32 __attribute__((may_alias)) = std::uint32_t;
#else
using SpaceU32 = std::uint32_t;
#endif

template<bool Native>
inline std::uint16_t encodeColor(scene::Color c)
{
    return Native ? scene::packNative(c) : scene::pixel(c);
}

template<bool Native>
inline std::uint16_t encodeRgb565(int r, int g, int b)
{
    const auto raw = static_cast<std::uint16_t>((r << 11) | (g << 5) | b);
    return Native ? raw : __builtin_bswap16(raw);
}

template<bool Native>
inline std::uint16_t decodeRgb565(std::uint16_t p)
{
    return Native ? p : __builtin_bswap16(p);
}

FAR_DAYLIGHT_ALWAYS_INLINE scene::Color surfaceLight(const SpaceMaps::Surface& map, Vec normal)
{
    // Octahedral coordinates store a whole sphere without a longitude seam.
    const float scale = fastRecipPos(std::abs(normal.x) + std::abs(normal.y) + std::abs(normal.z));
    float u = normal.x * scale, v = normal.y * scale;
    if (normal.z < 0) {
        const float folded = (1.0f - std::abs(v)) * signOf(u);
        v = (1.0f - std::abs(u)) * signOf(v);
        u = folded;
    }
    const float s = std::clamp((u + 1.0f) * mapSize * 0.5f - 0.5f, 0.0f, mapSize - 1.0f);
    const float t = std::clamp((v + 1.0f) * mapSize * 0.5f - 0.5f, 0.0f, mapSize - 1.0f);
    const int x = std::min(static_cast<int>(s), mapSize - 2), y = std::min(static_cast<int>(t), mapSize - 2);
    const auto* texel = map.data() + y * mapSize + x;
    const std::uint32_t dx = static_cast<std::uint32_t>((s - static_cast<float>(x)) * 32.0f);
    const std::uint32_t dy = static_cast<std::uint32_t>((t - static_cast<float>(y)) * 32.0f);
    const std::uint32_t idx = 32u - dx, idy = 32u - dy;
    const std::uint32_t top = ((expand565(texel[0]) * idx + expand565(texel[1]) * dx + 0x02008010u) >> 5) & 0x07e0f81fu;
    const std::uint32_t bot = ((expand565(texel[mapSize]) * idx + expand565(texel[mapSize + 1]) * dx + 0x02008010u) >> 5) & 0x07e0f81fu;
    const std::uint32_t c = top * idy + bot * dy + 0x00801002u;
    return {static_cast<int>((c >> 13) & 255u), static_cast<int>(c >> 24), static_cast<int>((c >> 2) & 255u)};
}

inline Vec starMapNormal(int x, int y)
{
    // Border-inclusive octahedral grid ([-1, +1] endpoints) keeps all four corners and
    // opposite folded boundary texels bit-identical so close-up stars have zero seam.
    constexpr float step = 2.0f / static_cast<float>(starMapSize - 1);
    const float u = static_cast<float>(x) * step - 1.0f;
    const float v = static_cast<float>(y) * step - 1.0f;
    const float z = 1.0f - std::abs(u) - std::abs(v);
    if (z < 0.0f) return unit({(1.0f - std::abs(v)) * signOf(u), (1.0f - std::abs(u)) * signOf(v), z});
    return unit({u, v, z});
}

inline float sampleStarTemp(const SpaceMaps::StarSurface& map, Vec normal)
{
    const float scale = fastRecipPos(std::abs(normal.x) + std::abs(normal.y) + std::abs(normal.z));
    float u = normal.x * scale, v = normal.y * scale;
    if (normal.z < 0.0f) {
        const float folded = (1.0f - std::abs(v)) * signOf(u);
        v = (1.0f - std::abs(u)) * signOf(v);
        u = folded;
    }
    constexpr float halfSpan = static_cast<float>(starMapSize - 1) * 0.5f;
    const float s = std::clamp((u + 1.0f) * halfSpan, 0.0f, static_cast<float>(starMapSize - 1));
    const float t = std::clamp((v + 1.0f) * halfSpan, 0.0f, static_cast<float>(starMapSize - 1));
    const int x = std::min(static_cast<int>(s), starMapSize - 2), y = std::min(static_cast<int>(t), starMapSize - 2);
    const auto* texel = map.data() + y * starMapSize + x;
    const int dx = static_cast<int>((s - x) * 256.0f), dy = static_cast<int>((t - y) * 256.0f);
    const int a = (static_cast<int>(texel[0]) << 8) + (static_cast<int>(texel[1]) - static_cast<int>(texel[0])) * dx;
    const int b = (static_cast<int>(texel[starMapSize]) << 8) +
                  (static_cast<int>(texel[starMapSize + 1]) - static_cast<int>(texel[starMapSize])) * dx;
    const int val = ((a << 8) + (b - a) * dy) >> 16;
    return static_cast<float>(val) * (1.0f / 255.0f);
}

inline Vec nebulaMapNormal(int x, int y)
{
    // Border-inclusive 128x128 octahedral grid ([-1, +1] endpoints) keeps opposite folded
    // boundary texels bit-identical so multi-shell nebulae have zero longitude or seam artifacts.
    constexpr float step = 2.0f / static_cast<float>(SpaceMaps::nebulaMapSize - 1);
    const float u = static_cast<float>(x) * step - 1.0f;
    const float v = static_cast<float>(y) * step - 1.0f;
    const float z = 1.0f - std::abs(u) - std::abs(v);
    const float nx = z < 0.0f ? (1.0f - std::abs(v)) * signOf(u) : u;
    const float ny = z < 0.0f ? (1.0f - std::abs(u)) * signOf(v) : v;
    const float invLen = invSqrt(nx * nx + ny * ny + z * z);
    return {nx * invLen, ny * invLen, z * invLen};
}

FAR_DAYLIGHT_ALWAYS_INLINE void sampleNebulaOct(const SpaceMaps& maps, Vec dir, int& out0, int& out1)
{
    constexpr int mapN = SpaceMaps::nebulaMapSize;
    constexpr float q7Half = static_cast<float>(mapN - 1) * 64.0f;
    constexpr int maxQ7 = (mapN - 1) * 128 - 1;
    const float scale = fastRecipPos(std::abs(dir.x) + std::abs(dir.y) + std::abs(dir.z));
    float u = dir.x * scale, v = dir.y * scale;
    if (dir.z < 0.0f) {
        const float folded = (1.0f - std::abs(v)) * signOf(u);
        v = (1.0f - std::abs(u)) * signOf(v);
        u = folded;
    }
    const int sq = std::clamp(static_cast<int>((u + 1.0f) * q7Half), 0, maxQ7);
    const int tq = std::clamp(static_cast<int>((v + 1.0f) * q7Half), 0, maxQ7);
    const int x = sq >> 7;
    const int y = tq >> 7;
    const int dx = sq & 127;
    const int dy = tq & 127;
    const std::uint8_t* const r0 = maps.dust.data() + ((y * mapN + x) << 1);
    const std::uint8_t* const r1 = r0 + (mapN << 1);
    const int wx0 = 128 - dx;
    // SWAR Q7 bilinear across both 8-bit channels simultaneously (max lane value 255*128 + 64 = 32704 < 65536).
    const std::uint32_t p00 = static_cast<std::uint32_t>(r0[0]) | (static_cast<std::uint32_t>(r0[1]) << 16);
    const std::uint32_t p10 = static_cast<std::uint32_t>(r0[2]) | (static_cast<std::uint32_t>(r0[3]) << 16);
    const std::uint32_t a = ((p00 * wx0 + p10 * dx + 0x00400040u) >> 7) & 0x00ff00ffu;
    const std::uint32_t p01 = static_cast<std::uint32_t>(r1[0]) | (static_cast<std::uint32_t>(r1[1]) << 16);
    const std::uint32_t p11 = static_cast<std::uint32_t>(r1[2]) | (static_cast<std::uint32_t>(r1[3]) << 16);
    const std::uint32_t b = ((p01 * wx0 + p11 * dx + 0x00400040u) >> 7) & 0x00ff00ffu;
    const std::uint32_t val = (a * (128 - dy) + b * dy + 0x00400040u) >> 7;
    out0 = static_cast<int>(val & 0xffu);
    out1 = static_cast<int>((val >> 16) & 0xffu);
}

inline int sampleNebulaOctSingle(const SpaceMaps& maps, Vec dir, int ch)
{
    constexpr int mapN = SpaceMaps::nebulaMapSize;
    constexpr float q7Half = static_cast<float>(mapN - 1) * 64.0f;
    constexpr int maxQ7 = (mapN - 1) * 128 - 1;
    const float scale = fastRecipPos(std::abs(dir.x) + std::abs(dir.y) + std::abs(dir.z));
    float u = dir.x * scale, v = dir.y * scale;
    if (dir.z < 0.0f) {
        const float folded = (1.0f - std::abs(v)) * signOf(u);
        v = (1.0f - std::abs(u)) * signOf(v);
        u = folded;
    }
    const int sq = std::clamp(static_cast<int>((u + 1.0f) * q7Half), 0, maxQ7);
    const int tq = std::clamp(static_cast<int>((v + 1.0f) * q7Half), 0, maxQ7);
    const int x = sq >> 7;
    const int y = tq >> 7;
    const int dx = sq & 127;
    const int dy = tq & 127;
    const std::uint8_t* const r0 = maps.dust.data() + ((y * mapN + x) << 1) + ch;
    const std::uint8_t* const r1 = r0 + (mapN << 1);
    const int wx0 = 128 - dx;
    const int a = (static_cast<int>(r0[0]) * wx0 + static_cast<int>(r0[2]) * dx + 64) >> 7;
    const int b = (static_cast<int>(r1[0]) * wx0 + static_cast<int>(r1[2]) * dx + 64) >> 7;
    return (a * (128 - dy) + b * dy + 64) >> 7;
}

template<int Ch>
FAR_DAYLIGHT_ALWAYS_INLINE int sampleNebulaOctCh(const SpaceMaps& maps, Vec dir)
{
    static_assert(Ch == 0 || Ch == 1, "octahedral nebula map has 2 channels");
    return sampleNebulaOctSingle(maps, dir, Ch);
}

inline float apparentDiameterPx(float distSq, float radius)
{
    const float denom = distSq - radius * radius;
    if (denom <= 1.0f) return static_cast<float>(width);
    return 2.0f * radius * scene::focal * invSqrt(denom);
}

inline Vec fromView(const scene::Camera& cam, Vec v)
{
    return cam.side * v.x + cam.up * v.y + cam.forward * v.z;
}

template<bool Native>
FAR_DAYLIGHT_ALWAYS_INLINE std::uint16_t composite(std::uint16_t base, scene::Color emission, int alpha, int round = 0)
{
    const int rgb = decodeRgb565<Native>(base);
    const int keep = 256 - alpha;
    const int r = std::min(31, ((rgb >> 11) * keep + (emission.r << 5) + round) >> 8);
    const int g = std::min(63, (((rgb >> 5) & 63) * keep + (emission.g << 6) + round) >> 8);
    const int b = std::min(31, ((rgb & 31) * keep + (emission.b << 5) + round) >> 8);
    return encodeRgb565<Native>(r, g, b);
}

template<bool Native>
inline void addCoronaPixel(std::uint16_t& pixelOut, int er, int eg, int eb, int round)
{
    if ((er | eg | eb) == 0) return;
    const int base = decodeRgb565<Native>(pixelOut);
    const int r = std::min(31, (base >> 11) + (((er << 5) + round) >> 8));
    const int g = std::min(63, ((base >> 5) & 63) + (((eg << 6) + round) >> 8));
    const int b = std::min(31, (base & 31) + (((eb << 5) + round) >> 8));
    pixelOut = encodeRgb565<Native>(r, g, b);
}

FAR_DAYLIGHT_ALWAYS_INLINE scene::Color sampleMoonSurfaceFast(const SpaceMaps::MoonSurface& map, Vec normal)
{
    const float scale = fastRecipPos(std::abs(normal.x) + std::abs(normal.y) + std::abs(normal.z));
    float u = normal.x * scale, v = normal.y * scale;
    if (normal.z < 0.0f) {
        const float folded = (1.0f - std::abs(v)) * signOf(u);
        v = (1.0f - std::abs(u)) * signOf(v);
        u = folded;
    }
    const float s = std::clamp((u + 1.0f) * moonMapSize * 0.5f - 0.5f, 0.0f, moonMapSize - 1.0f);
    const float t = std::clamp((v + 1.0f) * moonMapSize * 0.5f - 0.5f, 0.0f, moonMapSize - 1.0f);
    const int x = std::min(static_cast<int>(s), moonMapSize - 2), y = std::min(static_cast<int>(t), moonMapSize - 2);
    const auto* texel = map.data() + y * moonMapSize + x;
    const std::uint32_t dx = static_cast<std::uint32_t>((s - static_cast<float>(x)) * 32.0f);
    const std::uint32_t dy = static_cast<std::uint32_t>((t - static_cast<float>(y)) * 32.0f);
    const std::uint32_t idx = 32u - dx, idy = 32u - dy;
    const std::uint32_t top = ((expand565(texel[0]) * idx + expand565(texel[1]) * dx + 0x02008010u) >> 5) & 0x07e0f81fu;
    const std::uint32_t bot = ((expand565(texel[moonMapSize]) * idx + expand565(texel[moonMapSize + 1]) * dx + 0x02008010u) >> 5) & 0x07e0f81fu;
    const std::uint32_t c = top * idy + bot * dy + 0x00801002u;
    return {static_cast<int>((c >> 13) & 255u), static_cast<int>(c >> 24), static_cast<int>((c >> 2) & 255u)};
}

struct ProjectedStar {
    std::int16_t x, y;
    std::uint16_t color;
    std::uint16_t halo;
};

inline Vec nebulaRemnantArcAxis(std::uint32_t seed)
{
    std::uint32_t s = seed ^ 0x6a09e667u;
    const auto next = [&]() {
        s = s * 1664525u + 1013904223u;
        return static_cast<float>(s >> 8) * (2.0f / 16777216.0f) - 1.0f;
    };
    return unit({next(), next() * 0.72f, next()}, {0.72f, 0.28f, -0.63f});
}

struct NebulaShellLayout {
    Vec offset0;   // unit-sphere offset for outer shell 0
    Vec offset1;   // unit-sphere offset for eccentric inner shell 1 (strictly inside shell 0)
    Vec cluster;   // unit-sphere center of embedded OB cluster
    Vec lightDir;  // fallback galactic light direction for dark dust rim scatter
};

inline NebulaShellLayout nebulaShellLayout(std::uint32_t seed)
{
    std::uint32_t s = seed ^ 0x3c6ef372u;
    const auto nextSigned = [&]() {
        s = s * 1664525u + 1013904223u;
        return static_cast<float>(s >> 8) * (2.0f / 16777216.0f) - 1.0f;
    };
    const Vec spine = unit({nextSigned(), nextSigned() * 0.65f, nextSigned()}, {0.78f, -0.34f, 0.52f});
    const Vec ref = std::abs(spine.y) < 0.85f ? Vec{0.0f, 1.0f, 0.0f} : Vec{1.0f, 0.0f, 0.0f};
    const Vec perp1 = unit(cross(spine, ref), {1.0f, 0.0f, 0.0f});
    const Vec perp2 = cross(spine, perp1);
    const Vec off0 = spine * 0.03f;
    const Vec off1 = spine * 0.16f + perp1 * 0.09f - perp2 * 0.06f;
    const Vec cluster = off1 * 0.85f - perp1 * 0.14f + perp2 * 0.12f;
    const Vec ld = unit({nextSigned(), nextSigned() * 0.65f, nextSigned()}, {0.74f, 0.42f, -0.52f});
    return {off0, off1, cluster, ld};
}

struct NebulaShell {
    Vec viewCenter;
    Vec worldOffset;
    float invRadius;
    float invRadiusSq;
    float radiusTerm;
    float nearFadeInv;
};

using DustSample = SpaceMaps::DustSample;
static_assert(sizeof(DustSample) == 8u, "DustSample must stay 8 bytes");
static_assert((width / 8 + 1) * (height / 8 + 1) <= SpaceMaps::nebulaGridMaxSamples,
              "8x8 nebula sample grid must fit in SpaceMaps::dustGrid");
static_assert((width / 16 + 1) * (height / 8 + 1) <= SpaceMaps::nebulaGridMaxSamples,
              "16x8 nebula sample grid must fit in SpaceMaps::dustGrid");
static_assert(34 * 34 <= SpaceMaps::nebulaGridMaxSamples,
              "4x4 <=128x128 nebula sample grid must fit in SpaceMaps::dustGrid");

struct DustSetup {
    Vec arcAxis;
    Vec clusterView;   // view-space center of embedded OB cluster for linear ray projection
    Vec lightDir;      // world-space light direction for backlit dark-dust rim scatter
    NebulaShell shells[2];
    scene::Rect box;
    float distanceSquared;
    float radius, invRadius;
    float clusterOffSq;
    std::uint32_t seed;
    std::int16_t gridFirstX, gridEndX;
    std::int16_t gridY0, gridRowCount, gridRowStride;
    std::uint8_t gridStepX, gridStepY;
    NebulaKind kind;
    std::uint8_t hueShift;
    bool visible;
    bool bakedReady;
};

struct StarSetup {
    Vec center;
    Vec starRight, starUp, starFwd;
    scene::Rect box;
    float distSq;
    float coronaApparentPx;
    float photoR2, invRadius, photoTerm;
    float invCoronaR, invCoronaR2, coronaTerm;
    float edgeMargin4;
    StarKind kind;
    bool visible;
    std::int8_t cacheSlot;
};

struct PlanetSetup {
    Vec center, sun;
    Vec eqRight, eqUp, eqFwd;
    Vec channelAcross;
    scene::Rect box;
    scene::Rect ringBox;
    float globe, shell, inverseRadius, apparentPx;
    float edgeMargin2, edgeMargin4, edgeMargin8, edgeMargin16;
    float outerLin2, outerQuad2, alongMargin2;
    float planeD, invRingSunDot;
    float rInRatio, rInRatioSq, rOutRatio, rOutRatioSq, invRingRatioSqScale, ringShadowHalfU;
    float ringCenterU, ringCenterV, ringSunU, ringSunV, ringBaseLight;
    scene::Color nightColor, airColor;
    std::uint32_t seed;
    WorldKind kind;
    bool visible;
    bool ringVisible;
    bool hasRing;
    std::int8_t cacheSlot;
    std::int8_t ringLutSlot;
};

struct DistantStarProj {
    std::int16_t x, y;
    std::uint16_t coreColor;
    std::uint8_t hr, hg, hb;
    std::uint8_t radius;
};

inline constexpr unsigned maxNebulaEdgeStars = 28;

struct DistantNebulaProj {
    std::int16_t x, y;
    std::uint8_t radius;
    NebulaKind kind;
    std::uint8_t rOuter, gOuter, bOuter;
    std::uint8_t rInner, gInner, bInner;
    std::int8_t arcNx, arcNy, arcNz;
};

struct MoonSetup {
    Vec center;
    Vec sun;
    Vec parentDir;
    Vec bodyRightView, bodyUpView, bodyFwdView;
    scene::Rect box;
    float globe;
    float invRadius;
    float apparentPx;
    float planetshine;
    float edgeScale;
    float alongMargin2;
    MoonEclipseParams eclipse;
    std::uint32_t seed;
    MoonKind kind;
    std::uint8_t parentWorld;
    bool visible;
    bool checkFrontRing;
    bool patchSafe;
    std::int8_t cacheSlot;
};

enum class SpaceBodyKind : std::uint8_t { world = 0, star = 1, moon = 2, comet = 3 };

struct CometSetup {
    Vec center;
    Vec sun;
    Vec ionDir;
    Vec wakePerp, sideDir;
    Vec ionOrigLocal;
    Vec bodyRightView, bodyUpView, bodyFwdView;
    scene::Rect nucleusBox;
    scene::Rect comaBox;
    scene::Rect ionBox;
    scene::Rect dustBox;
    float distSq;
    float globe;
    float invRadius;
    float comaRadius;
    float invComaR2;
    float comaTerm;
    float ionLen;
    float invIonLen;
    float ionBaseR;
    float ionBoundR;
    float dustChordLen;
    float invDustChordLen;
    float dustBaseR;
    float dustBoundR;
    float activity;
    float edgeMargin2;
    float alongMargin2;
    std::uint32_t seed;
    std::uint8_t comaStep;
    std::uint8_t dustStep;
    std::uint8_t ionStep;
    bool visible;
    bool nucleusVisible;
    bool comaVisible;
    bool ionVisible;
    bool dustVisible;
    bool nucleusSafe;
};

struct BeltClippedTri {
    float x0, y0, x1, y1, x2, y2;
    std::uint16_t colorNative;
    std::uint16_t pad;
};

struct BeltFragmentSetup {
    float vx[12];
    float vy[12];
    std::uint16_t triColor[20];
    std::uint32_t frontMask;
    scene::Rect box;
    Vec center;
    float surfaceDist;
    std::uint16_t clipStart;
    std::uint8_t clipCount;
    std::int8_t parentWorld;
    bool checkFrontRing;
};

struct BeltSpeckSetup {
    Vec center;
    float depth;
    std::int16_t x;
    std::int16_t y;
    std::uint16_t colorNative;
    std::uint8_t alpha;
    std::uint8_t size; // 1 = 1x1, 2 = 2x2 soft marker
    std::int8_t parentWorld;
    bool checkFrontRing;
};

struct SpaceBody {
    float surfaceDist;
    unsigned slot;
    SpaceBodyKind kind;
};

struct SpaceJob {
    const scene::Camera* cam;
    const SpaceMaps* maps;
    std::uint16_t* out;
    std::uint16_t* const* bandPixels;
    scene::RenderProfile* profile;
    scene::BandPostOp postOp;
    std::array<SpaceBody, maxActiveWorlds + maxActiveStars + maxActiveMoons + maxActiveComets> bodies;
    unsigned bodyCount;
    std::array<PlanetSetup, maxActiveWorlds> planets;
    std::array<StarSetup, maxActiveStars> starDiscs;
    std::array<MoonSetup, maxActiveMoons> moons;
    std::array<CometSetup, maxActiveComets> comets;
    DustSetup dust;
    float dustSurfaceDist;
    std::array<ProjectedStar, maxProjectedStars> stars;
    int starCount;
    bool starsOverflow;
    std::array<DistantStarProj, maxDistantStars> distantStars;
    int distantStarCount;
    std::array<DistantNebulaProj, maxDistantNebulae> distantNebulae;
    int distantNebulaCount;
    std::array<DistantStarProj, maxNebulaEdgeStars> nebulaEdgeStars;
    int nebulaEdgeBackCount;
    int nebulaEdgeStarCount;
    std::array<BeltFragmentSetup, maxActiveBeltFragments> beltFragments;
    unsigned beltFragmentCount;
    std::array<BeltClippedTri, maxClippedBeltTris> beltClippedTris;
    unsigned beltClippedTriCount;
    std::array<BeltSpeckSetup, maxActiveBeltSpecks> beltSpecks;
    unsigned beltSpeckCount;
};

// space_bake.cpp
void prepareMaps(const Survey& game, SpaceMaps& maps,
                 std::array<PlanetSetup, maxActiveWorlds>& planets, unsigned wc,
                 std::array<StarSetup, maxActiveStars>& starDiscs, unsigned sc,
                 std::array<MoonSetup, maxActiveMoons>& moons, unsigned mc,
                 DustSetup& dust, SpaceBakeMode bakeMode, scene::ParallelExecutor parallel,
                 std::int64_t bakeStartUs, scene::RenderProfile::ClockFn clockUs,
                 std::uint32_t maxBakeUs);

// space_ring.cpp
void prepareRingLuts(SpaceMaps& maps, std::array<PlanetSetup, maxActiveWorlds>& planets, unsigned wc);
void blendBackRingPixelNative(const PlanetSetup& p, const SpaceMaps::RingBlendEntry* blendLut,
                              Vec ray, float q, float w, int x, int y, std::uint16_t& pixelOut);
void blendBackRingPixelSwapped(const PlanetSetup& p, const SpaceMaps::RingBlendEntry* blendLut,
                               Vec ray, float q, float w, int x, int y, std::uint16_t& pixelOut);
template<bool Native>
inline void blendBackRingPixel(const PlanetSetup& p, const SpaceMaps::RingBlendEntry* blendLut,
                               Vec ray, float q, float w, int x, int y, std::uint16_t& pixelOut)
{
    if constexpr (Native) blendBackRingPixelNative(p, blendLut, ray, q, w, x, y, pixelOut);
    else blendBackRingPixelSwapped(p, blendLut, ray, q, w, x, y, pixelOut);
}
void renderRingNative(const PlanetSetup& p, const SpaceMaps::RingLutSlot* slot,
                      std::uint16_t* dst, int stripY0, int stripY1, int yOffset);
void renderRingSwapped(const PlanetSetup& p, const SpaceMaps::RingLutSlot* slot,
                       std::uint16_t* dst, int stripY0, int stripY1, int yOffset);
template<bool Native>
inline void renderRing(const PlanetSetup& p, const SpaceMaps::RingLutSlot* slot,
                       std::uint16_t* dst, int stripY0, int stripY1, int yOffset)
{
    if constexpr (Native) renderRingNative(p, slot, dst, stripY0, stripY1, yOffset);
    else renderRingSwapped(p, slot, dst, stripY0, stripY1, yOffset);
}

// space_bodies.cpp
void projectStars(const scene::Camera& cam, ProjectedStar* stars, int& count, bool& overflow);
void starfieldStripNative(const scene::Camera& cam, const ProjectedStar* stars, int count, bool overflow,
                          std::uint16_t* dst, int stripY0, int stripY1, int yOffset);
void starfieldStripSwapped(const scene::Camera& cam, const ProjectedStar* stars, int count, bool overflow,
                           std::uint16_t* dst, int stripY0, int stripY1, int yOffset);
template<bool Native>
inline void starfieldStrip(const scene::Camera& cam, const ProjectedStar* stars, int count, bool overflow,
                           std::uint16_t* dst, int stripY0, int stripY1, int yOffset)
{
    if constexpr (Native) starfieldStripNative(cam, stars, count, overflow, dst, stripY0, stripY1, yOffset);
    else starfieldStripSwapped(cam, stars, count, overflow, dst, stripY0, stripY1, yOffset);
}

void prepareNebulaGrid(DustSetup& dust);
void sampleNebulaGrid(const DustSetup& dust, const scene::Camera& cam, SpaceMaps& maps,
                      scene::ParallelExecutor parallel);
void nebulaNative(const DustSetup& dust, const SpaceMaps& maps,
                  std::uint16_t* dst, int stripY0, int stripY1, int yOffset);
void nebulaSwapped(const DustSetup& dust, const SpaceMaps& maps,
                   std::uint16_t* dst, int stripY0, int stripY1, int yOffset);
template<bool Native>
inline void nebula(const DustSetup& dust, const SpaceMaps& maps,
                   std::uint16_t* dst, int stripY0, int stripY1, int yOffset)
{
    if constexpr (Native) nebulaNative(dust, maps, dst, stripY0, stripY1, yOffset);
    else nebulaSwapped(dust, maps, dst, stripY0, stripY1, yOffset);
}

struct StarOccluders {
    const PlanetSetup* planets[maxActiveWorlds]{};
    unsigned count = 0;
};

StarSetup prepareStar(const scene::Camera& cam, const Star& star, double clock);
void renderStarNative(const StarSetup& s, const SpaceMaps::StarSurface* map, const StarOccluders& occluders,
                      std::uint16_t* dst, int stripY0, int stripY1, int yOffset);
void renderStarSwapped(const StarSetup& s, const SpaceMaps::StarSurface* map, const StarOccluders& occluders,
                       std::uint16_t* dst, int stripY0, int stripY1, int yOffset);
template<bool Native>
inline void renderStar(const StarSetup& s, const SpaceMaps::StarSurface* map, const StarOccluders& occluders,
                       std::uint16_t* dst, int stripY0, int stripY1, int yOffset)
{
    if constexpr (Native) renderStarNative(s, map, occluders, dst, stripY0, stripY1, yOffset);
    else renderStarSwapped(s, map, occluders, dst, stripY0, stripY1, yOffset);
}

PlanetSetup preparePlanet(const scene::Camera& cam, const World& world, Vec starLight);
void planetNative(const PlanetSetup& p, const SpaceMaps::Surface* map, const SpaceMaps::RingLutSlot* ringSlot,
                  std::uint16_t* dst, int stripY0, int stripY1, int yOffset);
void planetSwapped(const PlanetSetup& p, const SpaceMaps::Surface* map, const SpaceMaps::RingLutSlot* ringSlot,
                   std::uint16_t* dst, int stripY0, int stripY1, int yOffset);
template<bool Native>
inline void planet(const PlanetSetup& p, const SpaceMaps::Surface* map, const SpaceMaps::RingLutSlot* ringSlot,
                   std::uint16_t* dst, int stripY0, int stripY1, int yOffset)
{
    if constexpr (Native) planetNative(p, map, ringSlot, dst, stripY0, stripY1, yOffset);
    else planetSwapped(p, map, ringSlot, dst, stripY0, stripY1, yOffset);
}

void projectDistantStars(const Survey& game, const scene::Camera& cam, DistantStarProj* out, int& count);
void renderDistantStarsNative(const DistantStarProj* stars, int count, std::uint16_t* dst,
                              int stripY0, int stripY1, int yOffset);
void renderDistantStarsSwapped(const DistantStarProj* stars, int count, std::uint16_t* dst,
                               int stripY0, int stripY1, int yOffset);
template<bool Native>
inline void renderDistantStars(const DistantStarProj* stars, int count, std::uint16_t* dst,
                               int stripY0, int stripY1, int yOffset)
{
    if constexpr (Native) renderDistantStarsNative(stars, count, dst, stripY0, stripY1, yOffset);
    else renderDistantStarsSwapped(stars, count, dst, stripY0, stripY1, yOffset);
}

void projectDistantNebulae(const Survey& game, const scene::Camera& cam, DistantNebulaProj* out, int& count);
void renderDistantNebulaeNative(const DistantNebulaProj* nebulae, int count, std::uint16_t* dst,
                                int stripY0, int stripY1, int yOffset);
void renderDistantNebulaeSwapped(const DistantNebulaProj* nebulae, int count, std::uint16_t* dst,
                                 int stripY0, int stripY1, int yOffset);
template<bool Native>
inline void renderDistantNebulae(const DistantNebulaProj* nebulae, int count, std::uint16_t* dst,
                                 int stripY0, int stripY1, int yOffset)
{
    if constexpr (Native) renderDistantNebulaeNative(nebulae, count, dst, stripY0, stripY1, yOffset);
    else renderDistantNebulaeSwapped(nebulae, count, dst, stripY0, stripY1, yOffset);
}

void projectNebulaEdgeStars(const Survey& game, const scene::Camera& cam, DistantStarProj* out,
                            int& backCount, int& totalCount);

scene::Color analyticMoonAlbedoFast(MoonKind kind, std::uint32_t seed, Vec bodyNormal);
scene::Color shadeMoonCorePublic(MoonKind kind, std::uint32_t seed, const SpaceMaps::MoonSurface* map,
                                 Vec worldNormalView, Vec bodyNormal, Vec hitPointView, Vec sunDirView,
                                 Vec parentDirView, float planetshineStrength,
                                 const MoonEclipseParams& eclipse);
MoonSetup prepareMoon(const scene::Camera& cam, const Survey& game, unsigned moonIndex);
void renderMoonNative(const MoonSetup& m, const SpaceMaps::MoonSurface* map, const PlanetSetup* parent,
                      const SpaceMaps::RingLutSlot* parentRingSlot,
                      std::uint16_t* dst, int stripY0, int stripY1, int yOffset);
void renderMoonSwapped(const MoonSetup& m, const SpaceMaps::MoonSurface* map, const PlanetSetup* parent,
                       const SpaceMaps::RingLutSlot* parentRingSlot,
                       std::uint16_t* dst, int stripY0, int stripY1, int yOffset);
template<bool Native>
inline void renderMoon(const MoonSetup& m, const SpaceMaps::MoonSurface* map, const PlanetSetup* parent,
                       const SpaceMaps::RingLutSlot* parentRingSlot,
                       std::uint16_t* dst, int stripY0, int stripY1, int yOffset)
{
    if constexpr (Native) renderMoonNative(m, map, parent, parentRingSlot, dst, stripY0, stripY1, yOffset);
    else renderMoonSwapped(m, map, parent, parentRingSlot, dst, stripY0, stripY1, yOffset);
}

// space_comet.cpp
void prepareComet(const scene::Camera& cam, const Survey& game, unsigned cometIndex, CometSetup& out);
void renderCometNative(const CometSetup& c, std::uint16_t* dst, int stripY0, int stripY1, int yOffset);
void renderCometSwapped(const CometSetup& c, std::uint16_t* dst, int stripY0, int stripY1, int yOffset);
template<bool Native>
inline void renderComet(const CometSetup& c, std::uint16_t* dst, int stripY0, int stripY1, int yOffset)
{
    if constexpr (Native) renderCometNative(c, dst, stripY0, stripY1, yOffset);
    else renderCometSwapped(c, dst, stripY0, stripY1, yOffset);
}

// space_belt.cpp
void prepareBelts(const scene::Camera& cam, const Survey& game, SpaceJob& job);
void renderBeltFragmentNative(const BeltFragmentSetup& f, const BeltClippedTri* clippedTris,
                              const PlanetSetup* parent, const SpaceMaps::RingLutSlot* parentRingSlot,
                              std::uint16_t* dst, int stripY0, int stripY1, int yOffset);
void renderBeltFragmentSwapped(const BeltFragmentSetup& f, const BeltClippedTri* clippedTris,
                               const PlanetSetup* parent, const SpaceMaps::RingLutSlot* parentRingSlot,
                               std::uint16_t* dst, int stripY0, int stripY1, int yOffset);
template<bool Native>
inline void renderBeltFragment(const BeltFragmentSetup& f, const BeltClippedTri* clippedTris,
                               const PlanetSetup* parent, const SpaceMaps::RingLutSlot* parentRingSlot,
                               std::uint16_t* dst, int stripY0, int stripY1, int yOffset)
{
    if constexpr (Native) renderBeltFragmentNative(f, clippedTris, parent, parentRingSlot, dst, stripY0, stripY1, yOffset);
    else renderBeltFragmentSwapped(f, clippedTris, parent, parentRingSlot, dst, stripY0, stripY1, yOffset);
}
void renderBeltSpeckNative(const BeltSpeckSetup& s, const PlanetSetup* parent,
                           const SpaceMaps::RingLutSlot* parentRingSlot,
                           std::uint16_t* dst, int stripY0, int stripY1, int yOffset);
void renderBeltSpeckSwapped(const BeltSpeckSetup& s, const PlanetSetup* parent,
                            const SpaceMaps::RingLutSlot* parentRingSlot,
                            std::uint16_t* dst, int stripY0, int stripY1, int yOffset);
template<bool Native>
inline void renderBeltSpeck(const BeltSpeckSetup& s, const PlanetSetup* parent,
                            const SpaceMaps::RingLutSlot* parentRingSlot,
                            std::uint16_t* dst, int stripY0, int stripY1, int yOffset)
{
    if constexpr (Native) renderBeltSpeckNative(s, parent, parentRingSlot, dst, stripY0, stripY1, yOffset);
    else renderBeltSpeckSwapped(s, parent, parentRingSlot, dst, stripY0, stripY1, yOffset);
}

} // namespace far_daylight::space_detail
