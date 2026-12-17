#include "space_view.h"
#include "frame_profiler.h"
#include "noise.h"
#include "platform_mem.h"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstring>
#include <new>
#include <type_traits>
#if defined(__GNUC__) || defined(__clang__)
#define FAR_DAYLIGHT_ALWAYS_INLINE __attribute__((always_inline)) inline
#else
#define FAR_DAYLIGHT_ALWAYS_INLINE inline
#endif

namespace far_daylight {
namespace {
using namespace scene;
using namespace procedural;

constexpr int dustSize = SpaceMaps::dustSize;
constexpr int mapSize = SpaceMaps::surfaceSize;
constexpr int starMapSize = SpaceMaps::starSurfaceSize;
constexpr int moonMapSize = SpaceMaps::moonSurfaceSize;
constexpr float starCoronaScale = 3.2f;
constexpr Color spaceColor{3,5,13};
constexpr int spaceRed=spaceColor.r>>3, spaceGreen=spaceColor.g>>2, spaceBlue=spaceColor.b>>3;
constexpr int maxProjectedStars = 192;

struct Rgb8 { std::uint8_t r, g, b; };

constexpr std::array<Rgb8,256> makeStarLut(StarKind kind)
{
    struct Stop { int pos; int r, g, b; };
    constexpr Stop stops[starKindCount][6]{
        // G-type warm yellow main-sequence photosphere blackbody ramp
        {{0,104,30,6},{64,204,82,16},{128,252,158,50},{184,255,214,118},{224,255,242,194},{255,255,254,244}},
        // M-type cool crimson red dwarf photosphere blackbody ramp
        {{0,44,6,8},{64,132,20,16},{128,216,48,28},{184,248,102,52},{224,255,168,96},{255,255,232,178}},
    };
    std::array<Rgb8,256> lut{};
    const auto& s = stops[starKindIndex(kind)];
    for (int i=0;i<256;++i) {
        int seg=0;
        while (seg<4 && i>s[seg+1].pos) ++seg;
        const int span=s[seg+1].pos-s[seg].pos;
        const int dt=i-s[seg].pos;
        const int r=s[seg].r+(s[seg+1].r-s[seg].r)*dt/span;
        const int g=s[seg].g+(s[seg+1].g-s[seg].g)*dt/span;
        const int b=s[seg].b+(s[seg+1].b-s[seg].b)*dt/span;
        lut[i]={static_cast<std::uint8_t>(r),static_cast<std::uint8_t>(g),static_cast<std::uint8_t>(b)};
    }
    return lut;
}

constexpr std::array<std::array<Rgb8,256>,starKindCount> starBlackbody{
    makeStarLut(StarKind::yellowG),
    makeStarLut(StarKind::redM),
};

struct StarStyle {
    float tilt;
    float u1;
    float u2;
    float chromo;
    Color coronaInner;
    Color coronaOuter;
};
constexpr StarStyle starStyles[starKindCount]{
    // Oblique stellar spin axis (~7.2 deg for G-type yellow star, ~14 deg for M-type red dwarf).
    {0.126f, 0.42f, 0.22f, 0.045f, {254, 174, 68}, {156, 68, 20}},
    {0.244f, 0.50f, 0.24f, 0.075f, {218, 52, 32}, {128, 22, 30}},
};

struct OrbitColors { Color basin, plain, ridge, night, air; float atmosphereScale; };
constexpr OrbitColors worlds[worldKindCount]{
    {{98,43,45},{181,96,58},{248,193,125},{12,9,19},{255,165,98},1.029f},
    {{32,76,118},{83,161,192},{230,251,247},{6,13,27},{121,216,255},1.020f},
    {{154,108,64},{212,172,108},{242,224,178},{10,9,18},{238,206,148},1.024f},
};

struct MoonPalette { Color dark, mid, bright, night; };
constexpr MoonPalette moonPalettes[moonKindCount]{
    // Basaltic: charcoal maria, dusty regolith highlands, pale crater ejecta rims.
    {{54,52,58},{134,130,126},{212,206,198},{4,5,9}},
    // Icy: slate-blue cryotectonic troughs, pale frost plains, bright ice ridges/ejecta.
    {{104,132,162},{186,204,220},{242,248,254},{5,8,14}},
};

struct GasGiantPalette {
    Color belt, band, zone, pole, storm, air, ringBright, ringDust;
};
constexpr GasGiantPalette gasGiantPalettes[4]{
    // 0: Saturn gold / ochre
    {{154,108,64},{212,172,108},{242,224,178},{108,92,74},{236,164,98},{238,206,148},{236,216,178},{168,144,112}},
    // 1: Jovian ivory / rust
    {{158,82,54},{198,144,96},{240,232,216},{96,86,82},{216,96,62},{232,184,140},{218,200,174},{146,126,108}},
    // 2: Cerulean ice-giant
    {{44,96,168},{102,176,226},{206,238,250},{34,62,126},{168,226,252},{146,212,255},{198,224,244},{118,154,188}},
    // 3: Rose-amber / copper
    {{138,68,62},{206,132,108},{244,212,184},{78,56,72},{246,174,132},{236,168,142},{234,204,182},{158,126,114}},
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

int weight(float t)
{
    return static_cast<int>(std::clamp(t,0.0f,1.0f)*256);
}

float signOf(float v) { return v<0 ? -1.0f : 1.0f; }

Vec mapNormal(float u,float v)
{
    const float z=1.0f-std::abs(u)-std::abs(v);
    if (z<0) return unit({(1.0f-std::abs(v))*signOf(u),(1.0f-std::abs(u))*signOf(v),z});
    return unit({u,v,z});
}

FAR_DAYLIGHT_ALWAYS_INLINE std::uint32_t expand565(std::uint16_t p)
{
    const std::uint32_t v=p;
    return (v|(v<<16))&0x07e0f81fu;
}

inline std::uint16_t packNativeRounded(Color c)
{
    const unsigned r=static_cast<unsigned>(std::min(31,(std::clamp(c.r,0,255)+4)>>3));
    const unsigned g=static_cast<unsigned>(std::min(63,(std::clamp(c.g,0,255)+2)>>2));
    const unsigned b=static_cast<unsigned>(std::min(31,(std::clamp(c.b,0,255)+4)>>3));
    return static_cast<std::uint16_t>((r<<11)|(g<<5)|b);
}

inline float fastSqrtPos(float x) { return x > 1e-12f ? x * invSqrt(x) : 0.0f; }

inline float fastRecipPos(float x)
{
#if defined(__GNUC__) || defined(__clang__)
    std::uint32_t bits = __builtin_bit_cast(std::uint32_t, x);
    bits = 0x7ef311c2u - bits;
    float y = __builtin_bit_cast(float, bits);
#else
    std::uint32_t bits;
    std::memcpy(&bits, &x, sizeof(bits));
    bits = 0x7ef311c2u - bits;
    float y;
    std::memcpy(&y, &bits, sizeof(y));
#endif
    y = y * (2.0f - x * y);
    y = y * (2.0f - x * y);
    return y;
}

inline float fastRecipSigned(float x)
{
    return x >= 0.0f ? fastRecipPos(x) : -fastRecipPos(-x);
}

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
inline std::uint16_t encodeColor(Color c)
{
    return Native ? packNative(c) : pixel(c);
}

template<bool Native>
inline std::uint16_t encodeRgb565(int r,int g,int b)
{
    const auto raw=static_cast<std::uint16_t>((r<<11)|(g<<5)|b);
    return Native ? raw : __builtin_bswap16(raw);
}

template<bool Native>
inline std::uint16_t decodeRgb565(std::uint16_t p)
{
    return Native ? p : __builtin_bswap16(p);
}

FAR_DAYLIGHT_ALWAYS_INLINE Color surfaceLight(const SpaceMaps::Surface& map,Vec normal)
{
    // Octahedral coordinates store a whole sphere without a longitude seam.
    const float scale=fastRecipPos(std::abs(normal.x)+std::abs(normal.y)+std::abs(normal.z));
    float u=normal.x*scale, v=normal.y*scale;
    if (normal.z<0) {
        const float folded=(1.0f-std::abs(v))*signOf(u);
        v=(1.0f-std::abs(u))*signOf(v);
        u=folded;
    }
    const float s=std::clamp((u+1.0f)*mapSize*0.5f-0.5f,0.0f,mapSize-1.0f);
    const float t=std::clamp((v+1.0f)*mapSize*0.5f-0.5f,0.0f,mapSize-1.0f);
    const int x=std::min(static_cast<int>(s),mapSize-2), y=std::min(static_cast<int>(t),mapSize-2);
    const auto* texel=map.data()+y*mapSize+x;
    const std::uint32_t dx=static_cast<std::uint32_t>((s-static_cast<float>(x))*32.0f);
    const std::uint32_t dy=static_cast<std::uint32_t>((t-static_cast<float>(y))*32.0f);
    const std::uint32_t idx=32u-dx, idy=32u-dy;
    const std::uint32_t top=((expand565(texel[0])*idx+expand565(texel[1])*dx+0x02008010u)>>5)&0x07e0f81fu;
    const std::uint32_t bot=((expand565(texel[mapSize])*idx+expand565(texel[mapSize+1])*dx+0x02008010u)>>5)&0x07e0f81fu;
    const std::uint32_t c=top*idy+bot*dy+0x00801002u;
    return {static_cast<int>((c>>13)&255u),static_cast<int>(c>>24),static_cast<int>((c>>2)&255u)};
}

Vec starMapNormal(int x,int y)
{
    // Border-inclusive octahedral grid ([-1, +1] endpoints) keeps all four corners and
    // opposite folded boundary texels bit-identical so close-up stars have zero seam.
    constexpr float step=2.0f/static_cast<float>(starMapSize-1);
    const float u=static_cast<float>(x)*step-1.0f;
    const float v=static_cast<float>(y)*step-1.0f;
    const float z=1.0f-std::abs(u)-std::abs(v);
    if (z<0.0f) return unit({(1.0f-std::abs(v))*signOf(u),(1.0f-std::abs(u))*signOf(v),z});
    return unit({u,v,z});
}

float sampleStarTemp(const SpaceMaps::StarSurface& map,Vec normal)
{
    const float scale=fastRecipPos(std::abs(normal.x)+std::abs(normal.y)+std::abs(normal.z));
    float u=normal.x*scale, v=normal.y*scale;
    if (normal.z<0.0f) {
        const float folded=(1.0f-std::abs(v))*signOf(u);
        v=(1.0f-std::abs(u))*signOf(v);
        u=folded;
    }
    constexpr float halfSpan=static_cast<float>(starMapSize-1)*0.5f;
    const float s=std::clamp((u+1.0f)*halfSpan,0.0f,static_cast<float>(starMapSize-1));
    const float t=std::clamp((v+1.0f)*halfSpan,0.0f,static_cast<float>(starMapSize-1));
    const int x=std::min(static_cast<int>(s),starMapSize-2), y=std::min(static_cast<int>(t),starMapSize-2);
    const auto* texel=map.data()+y*starMapSize+x;
    const int dx=static_cast<int>((s-x)*256.0f), dy=static_cast<int>((t-y)*256.0f);
    const int a=(static_cast<int>(texel[0])<<8)+(static_cast<int>(texel[1])-static_cast<int>(texel[0]))*dx;
    const int b=(static_cast<int>(texel[starMapSize])<<8)+
                (static_cast<int>(texel[starMapSize+1])-static_cast<int>(texel[starMapSize]))*dx;
    const int val=((a<<8)+(b-a)*dy)>>16;
    return static_cast<float>(val)*(1.0f/255.0f);
}

bool sameVec(Vec a,Vec b)
{
    return a.x==b.x && a.y==b.y && a.z==b.z;
}

bool sameWorldKey(const SpaceMaps::WorldKey& a,const SpaceMaps::WorldKey& b)
{
    return a.valid==b.valid && a.id==b.id && a.seed==b.seed && a.kind==b.kind &&
           a.communityCount==b.communityCount &&
           a.radius==b.radius && a.phase==b.phase &&
           sameVec(a.habitatNormal,b.habitatNormal) &&
           sameVec(a.channelAcross,b.channelAcross);
}

bool sameStarKey(const SpaceMaps::StarKey& a,const SpaceMaps::StarKey& b)
{
    return a.valid==b.valid && a.id==b.id && a.seed==b.seed && a.kind==b.kind;
}

bool sameMoonKey(const SpaceMaps::MoonKey& a,const SpaceMaps::MoonKey& b)
{
    return a.valid==b.valid && a.id==b.id && a.seed==b.seed && a.kind==b.kind;
}

struct MoonCrater {
    Vec center;
    float cosOuter;
    float invSpan;
    float depth;
    float rim;
};

constexpr unsigned moonCraterCount = 14u;

struct MoonCraterSet {
    MoonCrater craters[moonCraterCount];
};

MoonCraterSet buildMoonCraters(const Moon& moon)
{
    const bool icy = (moon.kind == MoonKind::icy);
    MoonCraterSet set{};
    std::uint64_t crng = splitMix64(static_cast<std::uint64_t>(moon.seed) ^ 0x3b8f2a91c4e71d53ull);
    auto nextU = [&]() {
        crng = splitMix64(crng);
        return static_cast<float>(crng >> 40) * (1.0f / 16777216.0f);
    };
    for (unsigned c = 0; c < moonCraterCount; ++c) {
        const float z = nextU() * 2.0f - 1.0f;
        const float rxy = std::sqrt(std::max(0.0f, 1.0f - z * z));
        const float lon = nextU() * 6.2831853f;
        const Vec ctr{rxy * std::cos(lon), z, rxy * std::sin(lon)};
        const bool macro = (c < 4u);
        const float ang = macro ? (0.24f + nextU() * 0.16f) : (0.09f + nextU() * 0.11f);
        const float cosO = std::cos(ang * 1.28f);
        set.craters[c] = {
            ctr,
            cosO,
            1.0f / std::max(1e-4f, 1.0f - cosO),
            macro ? (icy ? 0.22f : 0.34f) : (icy ? 0.16f : 0.24f),
            macro ? 0.18f : (icy ? 0.28f : 0.22f),
        };
    }
    return set;
}

void bakeMoonRowRange(const Moon& moon, const MoonCraterSet& craterSet, SpaceMaps::MoonSurface& dst,
                      int startRow, int endRow)
{
    const auto& pal = moonPalettes[moonKindIndex(moon.kind)];
    const bool icy = (moon.kind == MoonKind::icy);
    const std::uint32_t s = moon.seed;
    for (int y = startRow; y < endRow; ++y) {
        for (int x = 0; x < moonMapSize; ++x) {
            const Vec n = mapNormal((x + 0.5f) * 2.0f / moonMapSize - 1.0f, (y + 0.5f) * 2.0f / moonMapSize - 1.0f);
            const float macro = noise(n * 3.1f, s ^ 0x13579bdfu);
            const float mid = noise(n * 8.5f, s ^ 0x2468ace1u);
            const float fine = noise(n * 21.0f, s ^ 0x9e3779b9u);
            float tone;
            if (icy) {
                const float lineA = std::abs(2.0f * noise({n.x * 5.2f + n.z * 2.6f, n.y * 6.4f, n.z * 5.2f - n.x * 2.6f}, s ^ 0x61a3u) - 1.0f);
                const float lineB = std::abs(2.0f * noise({n.x * 7.8f - n.y * 3.0f, n.y * 4.5f, n.z * 7.8f + n.y * 3.0f}, s ^ 0xb74du) - 1.0f);
                const float cracks = (1.0f - smooth(0.02f, 0.16f, lineA)) * 0.42f + (1.0f - smooth(0.02f, 0.14f, lineB)) * 0.28f;
                tone = 0.58f + (macro - 0.5f) * 0.30f + (mid - 0.5f) * 0.18f + (fine - 0.5f) * 0.12f - cracks;
            } else {
                const float maria = smooth(0.38f, 0.62f, macro * 0.72f + mid * 0.28f);
                tone = 0.22f + 0.54f * maria + (mid - 0.5f) * 0.16f + (fine - 0.5f) * 0.14f;
            }
            for (unsigned c = 0; c < moonCraterCount; ++c) {
                const auto& cr = craterSet.craters[c];
                const float dp = dot(n, cr.center);
                if (dp <= cr.cosOuter) continue;
                const float u = std::clamp((1.0f - dp) * cr.invSpan, 0.0f, 1.0f); // 0 at center, 1 at outer rim
                if (u < 0.66f) {
                    const float bowl = 1.0f - smooth(0.18f, 0.66f, u);
                    tone -= cr.depth * bowl;
                }
                const float rim = smooth(0.50f, 0.74f, u) * (1.0f - smooth(0.74f, 1.0f, u));
                tone += cr.rim * rim;
            }
            const int t = static_cast<int>(std::clamp(tone, 0.0f, 1.0f) * 255.0f);
            const Color albedo = t < 128 ? mix(pal.dark, pal.mid, t * 2)
                                         : mix(pal.mid, pal.bright, (t - 128) * 2);
            dst[y * moonMapSize + x] = packNativeRounded(albedo);
        }
    }
}

void bakeMoonRows(const Moon& moon, SpaceMaps::MoonSurface& dst, int startRow, int endRow,
                  ParallelExecutor parallel)
{
    const int rows = endRow - startRow;
    if (rows <= 0) return;
    const MoonCraterSet craterSet = buildMoonCraters(moon);
    if (!parallel.run || rows <= 1) {
        bakeMoonRowRange(moon, craterSet, dst, startRow, endRow);
        return;
    }
    struct MoonBakeJob {
        const Moon* moon;
        const MoonCraterSet* craterSet;
        SpaceMaps::MoonSurface* dst;
        int startRow;
    };
    MoonBakeJob job{&moon, &craterSet, &dst, startRow};
    parallel.dispatch(rows, [](void* raw, int idx, int) {
        const auto& j = *static_cast<const MoonBakeJob*>(raw);
        const int y = j.startRow + idx;
        bakeMoonRowRange(*j.moon, *j.craterSet, *j.dst, y, y + 1);
    }, &job);
}

float apparentDiameterPx(float distSq,float radius)
{
    const float denom=distSq-radius*radius;
    if (denom<=1.0f) return static_cast<float>(width);
    return 2.0f*radius*focal*invSqrt(denom);
}

struct GasGiantBakeParams {
    struct StormOval {
        Vec center, east, north;
        float invLon, invLat;
    };
    StormOval storms[2];
    unsigned stormCount;
    float bandFreq;
    float phaseRad;
};

GasGiantBakeParams buildGasGiantBakeParams(const World& world)
{
    GasGiantBakeParams params{};
    std::uint64_t srng = splitMix64(static_cast<std::uint64_t>(world.seed) ^ 0x7137449123ef65cdull);
    auto nextU = [&]() {
        srng = splitMix64(srng);
        return static_cast<float>(srng >> 40) * (1.0f / 16777216.0f);
    };
    params.stormCount = (nextU() < 0.55f) ? 2u : 1u;
    const float hemi0 = (nextU() < 0.5f) ? -1.0f : 1.0f;
    for (unsigned s = 0; s < params.stormCount; ++s) {
        const float sign = (s == 0u) ? hemi0 : -hemi0;
        const float sinLat = sign * (0.20f + nextU() * 0.26f);
        const float cosLat = std::sqrt(std::max(0.01f, 1.0f - sinLat * sinLat));
        const float lon = nextU() * 6.2831853f;
        const float cl = std::cos(lon), sl = std::sin(lon);
        const Vec sc{cosLat * cl, sinLat, cosLat * sl};
        const Vec se{-sl, 0.0f, cl};
        const Vec sn = cross(se, sc);
        const float halfLon = (s == 0u) ? (0.19f + nextU() * 0.07f) : (0.12f + nextU() * 0.05f);
        const float halfLat = halfLon * (0.46f + nextU() * 0.12f);
        params.storms[s] = {sc, se, sn, 1.0f / halfLon, 1.0f / halfLat};
    }
    params.bandFreq = 16.0f + nextU() * 7.0f;
    params.phaseRad = world.phase * 6.2831853f;
    return params;
}

void bakeGasGiantRowRange(const World& world, const GasGiantBakeParams& params, SpaceMaps::Surface& dst,
                          int startRow, int endRow)
{
    const auto& pal = gasGiantPalette(world.seed);
    for (int y = startRow; y < endRow; ++y) {
        for (int x = 0; x < mapSize; ++x) {
            const Vec n = mapNormal((x + 0.5f) * 2 / mapSize - 1, (y + 0.5f) * 2 / mapSize - 1);
            const float swirl = noise({n.x * 5.2f, n.y * 13.5f, n.z * 5.2f}, world.seed ^ 0x4b1d7a31u);
            const float fine = noise({n.x * 12.5f, n.y * 26.0f, n.z * 12.5f}, world.seed ^ 0x91e52c87u);
            const float shear = noise({n.x * 8.0f + n.z * 4.0f, n.y * 34.0f, n.z * 8.0f - n.x * 4.0f}, world.seed ^ 0xc2b2ae35u);
            const float lat = n.y + (swirl - 0.5f) * 0.13f + (fine - 0.5f) * 0.045f;
            const float b1 = std::sin(lat * params.bandFreq + params.phaseRad);
            const float b2 = std::sin(lat * (params.bandFreq * 1.85f) - params.phaseRad * 1.4f);
            const float zone = std::clamp(0.50f + 0.33f * b1 + 0.15f * b2 + (shear - 0.5f) * 0.22f, 0.0f, 1.0f);
            const int tone = static_cast<int>(zone * 255.0f);
            Color albedo = tone < 128 ? mix(pal.belt, pal.band, tone * 2)
                                      : mix(pal.band, pal.zone, (tone - 128) * 2);
            const float polar = smooth(0.60f, 0.96f, std::abs(n.y) + (swirl - 0.5f) * 0.08f);
            if (polar > 0.0f) albedo = mix(albedo, pal.pole, weight(polar * 0.82f));
            for (unsigned s = 0; s < params.stormCount; ++s) {
                const auto& st = params.storms[s];
                if (dot(n, st.center) <= 0.72f) continue;
                const float du = dot(n, st.east) * st.invLon;
                const float dv = dot(n, st.north) * st.invLat;
                const float e2 = du * du + dv * dv;
                if (e2 < 1.0f) {
                    const float core = 1.0f - smooth(0.18f, 1.0f, e2);
                    const float rim = smooth(0.32f, 0.72f, e2) * (1.0f - smooth(0.72f, 1.0f, e2));
                    albedo = mix(albedo, pal.zone, weight(rim * 0.55f));
                    albedo = mix(albedo, pal.storm, weight(core * (0.76f + 0.20f * fine)));
                }
            }
            dst[y * mapSize + x] = packNativeRounded(albedo);
        }
    }
}

void bakeLandableWorldRowRange(const Survey& game, unsigned worldIndex, SpaceMaps::Surface& dst,
                               int startRow, int endRow)
{
    const auto& world = game.world(worldIndex);
    const bool rocky = world.kind == WorldKind::canyonRocky;
    const auto& colors = worlds[worldKindIndex(world.kind)];
    for (int y = startRow; y < endRow; ++y) {
        for (int x = 0; x < mapSize; ++x) {
            const Vec n = mapNormal((x + 0.5f) * 2 / mapSize - 1, (y + 0.5f) * 2 / mapSize - 1);
            const auto terrain = game.terrain(n, worldIndex);
            const float detail = noise(n * 31.0f, world.seed ^ 0x8f5d1dbbu);
            const float frost = smooth(0.61f, 0.93f, std::abs(n.y) + detail * 0.13f);
            const float material = rocky ? 0.26f + terrain.elevation * 0.016f + 0.15f * detail + 0.026f * terrain.grain
                                         : 0.07f + 0.76f * terrain.cover + 0.21f * frost + 0.10f * detail;
            const int tone = static_cast<int>(std::clamp(material, 0.0f, 1.0f) * 255);
            const auto albedo = tone < 128 ? mix(colors.basin, colors.plain, tone * 2)
                                           : mix(colors.plain, colors.ridge, (tone - 128) * 2);
            // Store lighting-independent planet-body RGB565 albedo (32 KiB) so rotation and orbits never invalidate the cache.
            dst[y * mapSize + x] = packNativeRounded(albedo);
        }
    }
}

void bakeWorldRows(const Survey& game, unsigned worldIndex, SpaceMaps::Surface& dst, int startRow, int endRow,
                   ParallelExecutor parallel)
{
    const int rows = endRow - startRow;
    if (rows <= 0) return;
    const auto& world = game.world(worldIndex);
    if (world.kind == WorldKind::gasGiant) {
        const GasGiantBakeParams params = buildGasGiantBakeParams(world);
        if (!parallel.run || rows <= 1) {
            bakeGasGiantRowRange(world, params, dst, startRow, endRow);
            return;
        }
        struct GasBakeJob {
            const World* world;
            const GasGiantBakeParams* params;
            SpaceMaps::Surface* dst;
            int startRow;
        };
        GasBakeJob job{&world, &params, &dst, startRow};
        parallel.dispatch(rows, [](void* raw, int idx, int) {
            const auto& j = *static_cast<const GasBakeJob*>(raw);
            const int y = j.startRow + idx;
            bakeGasGiantRowRange(*j.world, *j.params, *j.dst, y, y + 1);
        }, &job);
        return;
    }
    if (!parallel.run || rows <= 1) {
        bakeLandableWorldRowRange(game, worldIndex, dst, startRow, endRow);
        return;
    }
    struct LandableBakeJob {
        const Survey* game;
        unsigned worldIndex;
        SpaceMaps::Surface* dst;
        int startRow;
    };
    LandableBakeJob job{&game, worldIndex, &dst, startRow};
    parallel.dispatch(rows, [](void* raw, int idx, int) {
        const auto& j = *static_cast<const LandableBakeJob*>(raw);
        const int y = j.startRow + idx;
        bakeLandableWorldRowRange(*j.game, j.worldIndex, *j.dst, y, y + 1);
    }, &job);
}

void bakeStarRowRange(const Star& star, SpaceMaps::StarSurface& dst, int startRow, int endRow)
{
    const std::uint32_t starSeed = star.seed;
    const bool yellow = star.kind == StarKind::yellowG;
    for (int y = startRow; y < endRow; ++y) {
        for (int x = 0; x < starMapSize; ++x) {
            const Vec n = starMapNormal(x, y);
            float temp;
            if (yellow) {
                const float superGran = noise(n * 6.2f, starSeed);
                const float g1 = noise(n * 18.5f, starSeed ^ 0x31a5u);
                const float g2 = noise(n * 37.0f, starSeed ^ 0x89c3u);
                const float g3 = noise(n * 64.0f, starSeed ^ 0x4d7bu);
                const float ridge1 = 1.0f - std::abs(2.0f * g1 - 1.0f);
                const float ridge2 = 1.0f - std::abs(2.0f * g2 - 1.0f);
                const float gran = 0.42f * ridge1 + 0.30f * ridge2 + 0.16f * g3 + 0.12f * superGran;
                const float absLat = std::abs(n.y);
                const float belt = smooth(0.08f, 0.22f, absLat) * (1.0f - smooth(0.42f, 0.64f, absLat));
                const float active = noise(n * 7.2f, starSeed ^ 0x5f21u) * 0.66f + noise(n * 16.5f, starSeed ^ 0x2c47u) * 0.34f;
                const float penumbra = smooth(0.50f, 0.61f, active) * belt;
                const float umbra = smooth(0.61f, 0.71f, active) * belt;
                const float faculae = smooth(0.39f, 0.52f, active) * (1.0f - smooth(0.55f, 0.64f, active)) * belt;
                temp = std::clamp(0.62f + 0.25f * gran + 0.18f * faculae - 0.28f * penumbra - 0.46f * umbra, 0.03f, 1.0f);
            } else {
                const float superGran = noise(n * 4.4f, starSeed);
                const float g1 = noise(n * 10.5f, starSeed ^ 0x31a5u);
                const float g2 = noise(n * 23.0f, starSeed ^ 0x89c3u);
                const float g3 = noise(n * 44.0f, starSeed ^ 0x4d7bu);
                const float ridge1 = 1.0f - std::abs(2.0f * g1 - 1.0f);
                const float ridge2 = 1.0f - std::abs(2.0f * g2 - 1.0f);
                const float gran = 0.44f * ridge1 + 0.28f * ridge2 + 0.14f * g3 + 0.14f * superGran;
                const float spotBelt = 0.45f + 0.55f * (1.0f - smooth(0.58f, 0.90f, std::abs(n.y)));
                const float active = noise(n * 5.4f, starSeed ^ 0x5f21u) * 0.68f + noise(n * 13.5f, starSeed ^ 0x2c47u) * 0.32f;
                const float penumbra = smooth(0.49f, 0.61f, active) * spotBelt;
                const float umbra = smooth(0.61f, 0.71f, active) * spotBelt;
                const float plage = smooth(0.36f, 0.49f, active) * (1.0f - smooth(0.53f, 0.63f, active)) * spotBelt;
                temp = std::clamp(0.56f + 0.30f * gran + 0.22f * plage - 0.28f * penumbra - 0.42f * umbra, 0.02f, 1.0f);
            }
            dst[y * starMapSize + x] = static_cast<std::uint8_t>(temp * 255.0f + 0.5f);
        }
    }
}

void bakeStarRows(const Star& star, SpaceMaps::StarSurface& dst, int startRow, int endRow,
                  ParallelExecutor parallel)
{
    const int rows = endRow - startRow;
    if (rows <= 0) return;
    if (!parallel.run || rows <= 1) {
        bakeStarRowRange(star, dst, startRow, endRow);
        return;
    }
    struct StarBakeJob {
        const Star* star;
        SpaceMaps::StarSurface* dst;
        int startRow;
    };
    StarBakeJob job{&star, &dst, startRow};
    parallel.dispatch(rows, [](void* raw, int idx, int) {
        const auto& j = *static_cast<const StarBakeJob*>(raw);
        const int y = j.startRow + idx;
        bakeStarRowRange(*j.star, *j.dst, y, y + 1);
    }, &job);
}

void bakeDustSliceRange(std::uint32_t seed, SpaceMaps& maps, int startSlice, int endSlice)
{
    for (int z = startSlice; z < endSlice; ++z) {
        for (int y = 0; y < dustSize; ++y) {
            for (int x = 0; x < dustSize; ++x) {
                const Vec p = Vec{static_cast<float>(x), static_cast<float>(y), static_cast<float>(z)}
                            * (2.0f / (dustSize - 1)) - Vec{1, 1, 1};
                const Vec stretched{p.x * 0.81f, (p.y - p.x * 0.36f) * 1.52f, p.z * 1.08f};
                const float mass = noise(p * 2.7f, seed);
                const float wisps = noise({p.x * 3.9f + p.z * 1.9f, p.y * 12.8f - p.x * 3.6f, p.z * 4.0f}, seed ^ 0xfe8a45u);
                const float grit = noise(p * 15.5f, seed ^ 0x77031bu);
                const float envelope = 1.0f - smooth(0.16f, 1.03f, dot(stretched, stretched) - 0.32f * mass);
                const float curl = p.y - 0.34f * p.x + 0.34f * mass + wisps * 0.16f;
                const float band = 1.0f - smooth(0.016f, 0.25f, std::abs(curl + 0.19f));
                const float fringe = 1.0f - smooth(0.03f, 0.20f, std::abs(curl - 0.22f - p.z * 0.18f));
                const float density = envelope * std::clamp(0.06f + 0.29f * mass + 0.23f * wisps + 0.12f * grit
                                                            + 0.64f * band + 0.38f * fringe, 0.0f, 1.0f);
                maps.dust[(z * dustSize + y) * dustSize + x] = static_cast<std::uint8_t>(density * 255);
            }
        }
    }
}

void bakeDustSlices(std::uint32_t seed, SpaceMaps& maps, int startSlice, int endSlice,
                    ParallelExecutor parallel)
{
    const int slices = endSlice - startSlice;
    if (slices <= 0) return;
    if (!parallel.run || slices <= 1) {
        bakeDustSliceRange(seed, maps, startSlice, endSlice);
        return;
    }
    struct DustBakeJob {
        std::uint32_t seed;
        SpaceMaps* maps;
        int startSlice;
    };
    DustBakeJob job{seed, &maps, startSlice};
    parallel.dispatch(slices, [](void* raw, int idx, int) {
        const auto& j = *static_cast<const DustBakeJob*>(raw);
        const int z = j.startSlice + idx;
        bakeDustSliceRange(j.seed, *j.maps, z, z + 1);
    }, &job);
}

Vec fromView(const Camera& cam,Vec v)
{
    return cam.side*v.x+cam.up*v.y+cam.forward*v.z;
}

template<bool Native>
FAR_DAYLIGHT_ALWAYS_INLINE std::uint16_t composite(std::uint16_t base,Color emission,int alpha,int round=0)
{
    const int rgb=decodeRgb565<Native>(base);
    const int keep=256-alpha;
    const int r=std::min(31,((rgb>>11)*keep+(emission.r<<5)+round)>>8);
    const int g=std::min(63,(((rgb>>5)&63)*keep+(emission.g<<6)+round)>>8);
    const int b=std::min(31,((rgb&31)*keep+(emission.b<<5)+round)>>8);
    return encodeRgb565<Native>(r,g,b);
}

struct ProjectedStar {
    std::int16_t x, y;
    std::uint16_t color;
    std::uint16_t halo;
};

void projectStars(const Camera& cam,ProjectedStar* stars,int& count,bool& overflow)
{
    count=0;
    overflow=false;
    std::uint32_t seed=0xa305c81u;
    const auto sample=[&] {
        seed=seed*1664525u+1013904223u;
        return (seed>>8)*(2.0f/16777216.0f)-1.0f;
    };
    constexpr Color tints[]{{166,194,249},{223,235,255},{255,226,175},{218,200,255}};
    for (int i=0;i<1400;++i) {
        const Vec direction{sample(),sample(),sample()};
        const float length=dot(direction,direction);
        if (length>1 || length<0.005f) continue;
        const Vec view=cam.toView(direction);
        if (view.z<=0.0001f) continue;
        const float invZ=focal/view.z;
        const int sx=width/2+static_cast<int>(std::clamp(view.x*invZ,-5000.0f,5000.0f));
        const int sy=height/2-static_cast<int>(std::clamp(view.y*invZ,-5000.0f,5000.0f));
        if (static_cast<unsigned>(sx)>=width || static_cast<unsigned>(sy)>=height) continue;
        const unsigned brightness=(seed>>14)&255u;
        const unsigned tint=(seed>>4)&3u;
        const int exposure=brightness>246 ? 242 : 34+static_cast<int>(brightness*brightness/380);
        const std::uint16_t color=packNative(mix({2,3,9},tints[tint],exposure));
        std::uint16_t halo=0;
        if (brightness>249 && sx>0 && sx+1<width && sy>0 && sy+1<height) {
            halo=packNative(mix(spaceColor,tints[tint],32));
        }
        if (count<maxProjectedStars) {
            stars[count++]={static_cast<std::int16_t>(sx),static_cast<std::int16_t>(sy),color,halo};
        } else {
            overflow=true;
            return;
        }
    }
}

template<bool Native>
void stampStar(std::uint16_t* dst,int sx,int sy,std::uint16_t nativeColor,std::uint16_t nativeHalo,
               int stripY0,int stripY1,int yOffset)
{
    const std::uint16_t c=Native ? nativeColor : __builtin_bswap16(nativeColor);
    if (sy>=stripY0 && sy<stripY1) {
        dst[(sy-yOffset)*width+sx]=c;
    }
    if (nativeHalo) {
        const std::uint16_t h=Native ? nativeHalo : __builtin_bswap16(nativeHalo);
        if (sy>=stripY0 && sy<stripY1) {
            auto* row=dst+(sy-yOffset)*width;
            row[sx-1]=h;
            row[sx+1]=h;
        }
        if (sy-1>=stripY0 && sy-1<stripY1) dst[(sy-1-yOffset)*width+sx]=h;
        if (sy+1>=stripY0 && sy+1<stripY1) dst[(sy+1-yOffset)*width+sx]=h;
    }
}

template<bool Native>
void starfieldStrip(const Camera& cam,const ProjectedStar* stars,int starCount,bool overflow,
                    std::uint16_t* dst,int stripY0,int stripY1,int yOffset)
{
    const int pixelCount=(stripY1-stripY0)*width;
    auto* stripDst=dst+(stripY0-yOffset)*width;
    const std::uint16_t bg=encodeColor<Native>(spaceColor);
    if ((reinterpret_cast<std::uintptr_t>(stripDst)&3u)==0 && (pixelCount&1)==0) {
        auto* out32=reinterpret_cast<SpaceU32*>(__builtin_assume_aligned(stripDst,4));
        const std::uint32_t bgPair=static_cast<std::uint32_t>(bg)|(static_cast<std::uint32_t>(bg)<<16);
        for (int i=0;i<(pixelCount>>1);++i) out32[i]=bgPair;
    } else {
        std::fill_n(stripDst,pixelCount,bg);
    }
    if (!overflow) {
        const int yMin=stripY0-1, yMax=stripY1;
        for (int i=0;i<starCount;++i) {
            const auto& st=stars[i];
            if (st.y<yMin || st.y>yMax) continue;
            stampStar<Native>(dst,st.x,st.y,st.color,st.halo,stripY0,stripY1,yOffset);
        }
        return;
    }
    std::uint32_t seed=0xa305c81u;
    const auto sample=[&] {
        seed=seed*1664525u+1013904223u;
        return (seed>>8)*(2.0f/16777216.0f)-1.0f;
    };
    constexpr Color tints[]{{166,194,249},{223,235,255},{255,226,175},{218,200,255}};
    for (int i=0;i<1400;++i) {
        const Vec direction{sample(),sample(),sample()};
        const float length=dot(direction,direction);
        if (length>1 || length<0.005f) continue;
        const Vec view=cam.toView(direction);
        if (view.z<=0.0001f) continue;
        const float invZ=focal/view.z;
        const int sx=width/2+static_cast<int>(std::clamp(view.x*invZ,-5000.0f,5000.0f));
        const int sy=height/2-static_cast<int>(std::clamp(view.y*invZ,-5000.0f,5000.0f));
        if (static_cast<unsigned>(sx)>=width || static_cast<unsigned>(sy)>=height) continue;
        if (sy<stripY0-1 || sy>stripY1) continue;
        const unsigned brightness=(seed>>14)&255u;
        const unsigned tint=(seed>>4)&3u;
        const int exposure=brightness>246 ? 242 : 34+static_cast<int>(brightness*brightness/380);
        const std::uint16_t color=packNative(mix({2,3,9},tints[tint],exposure));
        std::uint16_t halo=0;
        if (brightness>249 && sx>0 && sx+1<width && sy>0 && sy+1<height) {
            halo=packNative(mix(spaceColor,tints[tint],32));
        }
        stampStar<Native>(dst,sx,sy,color,halo,stripY0,stripY1,yOffset);
    }
}

inline float densityAtQ8(const SpaceMaps& maps,int gx,int gy,int gz)
{
    constexpr int maxCoord=(dustSize-1)*256;
    gx=std::clamp(gx,0,maxCoord);
    gy=std::clamp(gy,0,maxCoord);
    gz=std::clamp(gz,0,maxCoord);
    const int x=std::min(gx>>8,dustSize-2);
    const int y=std::min(gy>>8,dustSize-2);
    const int z=std::min(gz>>8,dustSize-2);
    const int fx=gx-(x<<8);
    const int fy=gy-(y<<8);
    const int fz=gz-(z<<8);
    const auto* cell=maps.dust.data()+(z*dustSize+y)*dustSize+x;
    const auto plane=[&](const std::uint8_t* p) {
        const int a=(static_cast<int>(p[0])<<8)+(static_cast<int>(p[1])-static_cast<int>(p[0]))*fx;
        const int b=(static_cast<int>(p[dustSize])<<8)+
                    (static_cast<int>(p[dustSize+1])-static_cast<int>(p[dustSize]))*fx;
        return (a<<8)+(b-a)*fy;
    };
    const int p0=plane(cell)>>8;
    const int p1=plane(cell+dustSize*dustSize)>>8;
    const int val=(p0<<8)+(p1-p0)*fz;
    return static_cast<float>(val)*(1.0f/(255.0f*65536.0f));
}

inline float analyticDustDensityQ8(int gx,int gy,int gz)
{
    constexpr int maxCoord=(dustSize-1)*256;
    gx=std::clamp(gx,0,maxCoord);
    gy=std::clamp(gy,0,maxCoord);
    gz=std::clamp(gz,0,maxCoord);
    constexpr float invHalf=2.0f/static_cast<float>(maxCoord);
    const float px=static_cast<float>(gx)*invHalf-1.0f;
    const float py=static_cast<float>(gy)*invHalf-1.0f;
    const float pz=static_cast<float>(gz)*invHalf-1.0f;
    const float sx=px*0.81f;
    const float sy=(py-px*0.36f)*1.52f;
    const float sz=pz*1.08f;
    const float r2=sx*sx+sy*sy+sz*sz;
    return 0.42f*(1.0f-smooth(0.16f,1.03f,r2));
}

struct Mist {
    int alpha, red, green, blue;

    Mist operator+(Mist b) const { return {alpha+b.alpha,red+b.red,green+b.green,blue+b.blue}; }
    Mist operator-(Mist b) const { return {alpha-b.alpha,red-b.red,green-b.green,blue-b.blue}; }
    Mist operator*(int s) const { return {alpha*s,red*s,green*s,blue*s}; }
};

struct DustSample {
    std::int16_t alpha, red, green, blue;
    Mist expand() const { return {alpha,red,green,blue}; }
};

constexpr DustSample clearDust{0,spaceRed*256,spaceGreen*256,spaceBlue*256};

DustSample sampleDust(const SpaceMaps& maps,bool bakedReady,const Camera& cam,Vec viewCenter,Vec fromCenter,
                      float radiusTerm,float x,float y)
{
    const Vec viewRay=rayAt(x,y);
    const float square=dot(viewRay,viewRay), projected=dot(viewRay,viewCenter);
    const float disc=projected*projected+radiusTerm*square;
    if (disc<=0) return clearDust;
    const float half=fastSqrtPos(disc);
    const float inverse=fastRecipPos(square);
    const float front=std::max(0.0f,(projected-half)*inverse), back=(projected+half)*inverse;
    if (back<=front) return clearDust;
    constexpr int samples=6;
    constexpr float toGrid=(dustSize-1)/(2*dustRadius);
    constexpr Vec gridCenter{(dustSize-1)*0.5f,(dustSize-1)*0.5f,(dustSize-1)*0.5f};
    const float step=(back-front)*(1.0f/samples);
    const Vec beam=fromView(cam,viewRay);
    const Vec position=(fromCenter+beam*(front+step*0.5f))*toGrid+gridCenter;
    const Vec advance=beam*(step*toGrid);
    const float optical=step*(4.0f/dustRadius);
    constexpr Vec heatAxis{0.94f/dustSize,-0.68f/dustSize,0.18f/dustSize};
    float heat=0.21f+dot(position,heatAxis);
    const float heatStep=dot(advance,heatAxis);
    int px=static_cast<int>(std::clamp(position.x,-64.0f,96.0f)*65536.0f);
    int py=static_cast<int>(std::clamp(position.y,-64.0f,96.0f)*65536.0f);
    int pz=static_cast<int>(std::clamp(position.z,-64.0f,96.0f)*65536.0f);
    const int ax=static_cast<int>(std::clamp(advance.x,-64.0f,64.0f)*65536.0f);
    const int ay=static_cast<int>(std::clamp(advance.y,-64.0f,64.0f)*65536.0f);
    const int az=static_cast<int>(std::clamp(advance.z,-64.0f,64.0f)*65536.0f);
    float transmission=1, cool=0, warm=0;
    for (int i=0;i<samples;++i) {
        const float density=bakedReady ? densityAtQ8(maps,px>>8,py>>8,pz>>8)
                                       : analyticDustDensityQ8(px>>8,py>>8,pz>>8);
        const float covered=transmission*std::min(0.75f,optical*density);
        const float tint=std::clamp(heat,0.06f,0.95f);
        const float scatter=covered*(0.29f+0.71f*(1-density));
        warm+=scatter*tint;
        cool+=scatter*(1-tint);
        transmission-=covered;
        px+=ax;
        py+=ay;
        pz+=az;
        heat+=heatStep;
    }
    const int alpha=weight(1-transmission);
    const int keep=256-alpha;
    // Premultiply light over the empty sky in RGB565 channel units with eight fractional bits.
    return {static_cast<std::int16_t>(alpha),
            static_cast<std::int16_t>(static_cast<int>((cool*57+warm*182)*32)+spaceRed*keep),
            static_cast<std::int16_t>(static_cast<int>((cool*81+warm*73)*64)+spaceGreen*keep),
            static_cast<std::int16_t>(static_cast<int>((cool*163+warm*121)*32)+spaceBlue*keep)};
}

template<int step,bool Native>
void dustSpan(std::uint16_t* pixels,Mist left,Mist right,int x,int y)
{
    static_assert(step==4 || step==8 || step==16, "unexpected dust step");
    constexpr int shift=step==16 ? 8 : (step==8 ? 6 : 4);
    const std::uint16_t background=encodeColor<Native>(spaceColor);
    Mist fog=left*step;
    const Mist advance=right-left;
    const int d0=(y&1) ? ((x&1) ? 96 : 224) : ((x&1) ? 160 : 32);
    const int d1=(y&1) ? ((x&1) ? 224 : 96) : ((x&1) ? 32 : 160);
    if ((reinterpret_cast<std::uintptr_t>(pixels)&3u)==0) {
        const std::uint32_t bgPair=static_cast<std::uint32_t>(background)|
                                   (static_cast<std::uint32_t>(background)<<16);
        auto* out32=reinterpret_cast<SpaceU32*>(__builtin_assume_aligned(pixels,4));
        constexpr int pairs=step>>1;
        for (int k=0;k<pairs;++k) {
            const std::uint32_t pair=out32[k];
            if (pair==bgPair) {
                const int r0=(static_cast<unsigned>(fog.red)>>shift)+d0;
                const int g0=(static_cast<unsigned>(fog.green)>>shift)+d0;
                const int b0=(static_cast<unsigned>(fog.blue)>>shift)+d0;
                const std::uint16_t p0=encodeRgb565<Native>(r0>>8,g0>>8,b0>>8);
                fog=fog+advance;
                const int r1=(static_cast<unsigned>(fog.red)>>shift)+d1;
                const int g1=(static_cast<unsigned>(fog.green)>>shift)+d1;
                const int b1=(static_cast<unsigned>(fog.blue)>>shift)+d1;
                const std::uint16_t p1=encodeRgb565<Native>(r1>>8,g1>>8,b1>>8);
                fog=fog+advance;
                out32[k]=static_cast<std::uint32_t>(p0)|(static_cast<std::uint32_t>(p1)<<16);
            } else {
                const auto blendOne=[&](std::uint16_t base,int rounding) -> std::uint16_t {
                    int r=(static_cast<unsigned>(fog.red)>>shift)+rounding;
                    int g=(static_cast<unsigned>(fog.green)>>shift)+rounding;
                    int b=(static_cast<unsigned>(fog.blue)>>shift)+rounding;
                    if (base!=background) {
                        // Stars and planets behind the dust need their own transmitted light.
                        const int keep=256-(static_cast<unsigned>(fog.alpha)>>shift);
                        const int rgb=decodeRgb565<Native>(base);
                        r=std::clamp(r+((rgb>>11)-spaceRed)*keep,0,31*256+255);
                        g=std::clamp(g+(((rgb>>5)&63)-spaceGreen)*keep,0,63*256+255);
                        b=std::clamp(b+((rgb&31)-spaceBlue)*keep,0,31*256+255);
                    }
                    fog=fog+advance;
                    return encodeRgb565<Native>(r>>8,g>>8,b>>8);
                };
                const std::uint16_t p0=blendOne(static_cast<std::uint16_t>(pair&0xffffu),d0);
                const std::uint16_t p1=blendOne(static_cast<std::uint16_t>(pair>>16),d1);
                out32[k]=static_cast<std::uint32_t>(p0)|(static_cast<std::uint32_t>(p1)<<16);
            }
        }
        return;
    }
    for (int i=0;i<step;++i,fog=fog+advance) {
        const int rounding=(i&1) ? d1 : d0;
        int r=(static_cast<unsigned>(fog.red)>>shift)+rounding;
        int g=(static_cast<unsigned>(fog.green)>>shift)+rounding;
        int b=(static_cast<unsigned>(fog.blue)>>shift)+rounding;
        const auto base=pixels[i];
        if (base!=background) {
            const int keep=256-(static_cast<unsigned>(fog.alpha)>>shift);
            const int rgb=decodeRgb565<Native>(base);
            r=std::clamp(r+((rgb>>11)-spaceRed)*keep,0,31*256+255);
            g=std::clamp(g+(((rgb>>5)&63)-spaceGreen)*keep,0,63*256+255);
            b=std::clamp(b+((rgb&31)-spaceBlue)*keep,0,31*256+255);
        }
        pixels[i]=encodeRgb565<Native>(r>>8,g>>8,b>>8);
    }
}

template<int step,bool Native>
void renderDust(const Camera& cam,const SpaceMaps& maps,bool bakedReady,Vec center,Vec offset,float radiusTerm,
                Rect box,std::uint16_t* dst,int stripY0,int stripY1,int yOffset)
{
    static_assert(bandHeight % step == 0, "dust tile height must divide strip height");
    static_assert(width % step == 0, "dust tile width must divide framebuffer width");
    const int firstY=std::max(box.top/step*step,stripY0);
    const int endY=std::min(box.bottom,stripY1);
    if (firstY>=endY) return;
    constexpr int columns=width/step;
    std::array<DustSample,columns+1> rows[2];
    const int firstX=box.left/step, endX=(box.right+step-1)/step;
    const auto sampleRow=[&](auto& row,int y) {
        for (int col=firstX;col<=endX;++col)
            row[col]=sampleDust(maps,bakedReady,cam,center,offset,radiusTerm,
                                static_cast<float>(col*step),static_cast<float>(y));
    };
    int near=0, far=1;
    sampleRow(rows[near],firstY);
    for (int y=firstY;y<endY;y+=step) {
        sampleRow(rows[far],y+step);
        for (int col=firstX;col<endX;++col) {
            const auto sa=rows[near][col], sb=rows[near][col+1], sc=rows[far][col], sd=rows[far][col+1];
            if (!(sa.alpha|sb.alpha|sc.alpha|sd.alpha)) continue;
            const Mist a=sa.expand(), b=sb.expand(), c=sc.expand(), d=sd.expand();
            const int x=col*step;
            Mist left=a*step, right=b*step;
            const Mist leftStep=c-a, rightStep=d-b;
            for (int iy=y;iy<std::min(y+step,stripY1);++iy) {
                dustSpan<step,Native>(dst+(iy-yOffset)*width+x,left,right,x,iy);
                left=left+leftStep;
                right=right+rightStep;
            }
        }
        std::swap(near,far);
    }
}

struct DustSetup {
    Vec offset, center;
    Rect box;
    float distanceSquared, radiusTerm;
    bool visible;
    bool bakedReady;
};

template<bool Native>
void nebula(const DustSetup& dust,const Camera& cam,const SpaceMaps& maps,std::uint16_t* dst,
            int stripY0,int stripY1,int yOffset)
{
    if (!dust.visible || dust.box.bottom<=stripY0 || dust.box.top>=stripY1) return;
    // Keep more samples across a small silhouette and spend fewer rays on wide, diffuse fog.
    constexpr float approachRadius = dustRadius * 2.7f;
    if (dust.distanceSquared<dustRadius*dustRadius)
        renderDust<16,Native>(cam,maps,dust.bakedReady,dust.center,dust.offset,dust.radiusTerm,dust.box,dst,stripY0,stripY1,yOffset);
    else if (dust.distanceSquared<approachRadius*approachRadius)
        renderDust<8,Native>(cam,maps,dust.bakedReady,dust.center,dust.offset,dust.radiusTerm,dust.box,dst,stripY0,stripY1,yOffset);
    else
        renderDust<4,Native>(cam,maps,dust.bakedReady,dust.center,dust.offset,dust.radiusTerm,dust.box,dst,stripY0,stripY1,yOffset);
}

struct StarSetup {
    Vec center;
    Vec starRight, starUp, starFwd;
    Rect box;
    float distSq;
    float photoR2, invRadius, photoTerm;
    float invCoronaR, invCoronaR2, coronaTerm;
    float edgeMargin4;
    StarKind kind;
    bool visible;
    std::int8_t cacheSlot;
};

StarSetup prepareStar(const Camera& cam,const Star& star,double clock)
{
    constexpr double twoPiD=6.28318530717958647692;
    const Vec center=cam.toView(star.center-cam.position);
    const float coronaRadius=star.radius*starCoronaScale;
    const auto box=sphereBounds(center,coronaRadius);
    if (box.empty()) return {{},{},{},{},box,0,0,0,0,0,0,0,0,star.kind,false,-1};
    const float distSq=dot(center,center);
    const float dist=std::sqrt(distSq);
    const float photoR2=star.radius*star.radius;
    const float coronaR2=coronaRadius*coronaRadius;
    const float tilt=starStyles[starKindIndex(star.kind)].tilt;
    const float ct=std::cos(tilt), st=std::sin(tilt);
    double ang=std::fmod(clock*static_cast<double>(star.rotationRate),twoPiD);
    if (ang<0.0) ang+=twoPiD;
    const float ca=static_cast<float>(std::cos(ang)), sa=static_cast<float>(std::sin(ang));
    const Vec starX{ca,-st*sa,ct*sa};
    const Vec starY{0.0f,ct,st};
    const Vec starZ{-sa,-st*ca,ct*ca};
    const Vec starRight{dot(cam.side,starX),dot(cam.side,starY),dot(cam.side,starZ)};
    const Vec starUp{dot(cam.up,starX),dot(cam.up,starY),dot(cam.up,starZ)};
    const Vec starFwd{dot(cam.forward,starX),dot(cam.forward,starY),dot(cam.forward,starZ)};
    const float scale=dist*star.radius*pixelAngle;
    return {center,starRight,starUp,starFwd,box,distSq,photoR2,1.0f/star.radius,photoR2-distSq,
            1.0f/coronaRadius,1.0f/coronaR2,coronaR2-distSq,8.5f*scale,star.kind,true,-1};
}

Color shadeStarPhotosphere(const StarSetup& s,const SpaceMaps::StarSurface* map,
                           Vec ray,float d,float invLen,float body)
{
    const float hit=fastSqrtPos(body);
    float temp;
    if (map) {
        const float invQ=invLen*invLen;
        const Vec viewNormal=(ray*((d-hit)*invQ)-s.center)*s.invRadius;
        const Vec starNormal=s.starRight*viewNormal.x+s.starUp*viewNormal.y+s.starFwd*viewNormal.z;
        temp=sampleStarTemp(*map,starNormal);
    } else {
        temp=s.kind==StarKind::yellowG ? 0.76f : 0.72f;
    }
    const float mu=std::clamp(hit*s.invRadius*invLen,0.0f,1.0f);
    const float oneMinusMu=1.0f-mu;
    const unsigned kindIdx=starKindIndex(s.kind);
    const auto& style=starStyles[kindIdx];
    const float limb=1.0f-style.u1*oneMinusMu-style.u2*oneMinusMu*oneMinusMu;
    const float facularLift=std::max(0.0f,temp-0.78f)*oneMinusMu*0.58f;
    const float chromo=(1.0f-smooth(0.0f,0.14f,mu))*style.chromo;
    const float radiance=std::clamp(temp*(0.30f+0.86f*limb)+facularLift+chromo,0.0f,1.0f);
    const auto& c=starBlackbody[kindIdx][static_cast<int>(radiance*255.0f+0.5f)];
    return {c.r,c.g,c.b};
}

Color shadeStarCorona(const StarSetup& s,Vec ray,float d,float invLen,float coronaDisc)
{
    if (coronaDisc<=0.0f) return {0,0,0};
    const float s0=d*invLen;
    const float halfChord=fastSqrtPos(coronaDisc)*invLen;
    const float sExit=s0+halfChord;
    if (sExit<=0.0f) return {0,0,0};
    const float sEnter=std::max(0.0f,s0-halfChord);
    const float pathLen=sExit-sEnter;
    const float invQ=invLen*invLen;
    const float bSq=d>=0.0f ? std::max(s.photoR2,s.distSq-d*d*invQ) : s.distSq;
    const float taper=std::clamp(1.0f-bSq*s.invCoronaR2,0.0f,1.0f);
    if (taper<=0.0f) return {0,0,0};
    const float invU=s.photoR2*fastRecipPos(bSq);
    const float pathWeight=std::min(1.0f,pathLen*s.invCoronaR*0.65f);
    const Vec pClose=d>=0.0f ? (ray*(d*invQ)-s.center) : (s.center*-1.0f);
    const float invB=invSqrt(bSq);
    const Vec dirStar=(s.starRight*pClose.x+s.starUp*pClose.y+s.starFwd*pClose.z)*invB;
    const float eqWeight=std::max(0.0f,1.0f-dirStar.y*dirStar.y);
    const float eq2=eqWeight*eqWeight;
    const float eqLenSq=dirStar.x*dirStar.x+dirStar.z*dirStar.z;
    float azim=0.0f;
    if (eqLenSq>1e-4f) {
        const float invEq=invSqrt(eqLenSq);
        const float ex=dirStar.x*invEq;
        const float ez=dirStar.z*invEq;
        const float cos2=ex*ex-ez*ez;
        const float sin3=(3.0f*ex*ex-ez*ez)*ez;
        azim=0.20f*cos2+0.12f*sin3;
    }
    const float streamer=1.0f+eq2*(0.36f+azim);
    const float radial=taper*taper*(0.20f*invU+0.80f*invU*invU);
    const float intensity=std::clamp(radial*pathWeight*streamer,0.0f,1.0f);
    const int w=static_cast<int>(intensity*256.0f);
    if (w<=0) return {0,0,0};
    const auto& style=starStyles[starKindIndex(s.kind)];
    const Color tint=mix(style.coronaOuter,style.coronaInner,
                         static_cast<int>(std::clamp(invU*1.15f,0.0f,1.0f)*256.0f));
    return {(tint.r*w)>>8,(tint.g*w)>>8,(tint.b*w)>>8};
}

template<bool Native>
inline void addCoronaPixel(std::uint16_t& pixelOut,int er,int eg,int eb,int round)
{
    if ((er|eg|eb)==0) return;
    const int base=decodeRgb565<Native>(pixelOut);
    const int r=std::min(31,(base>>11)+(((er<<5)+round)>>8));
    const int g=std::min(63,((base>>5)&63)+(((eg<<6)+round)>>8));
    const int b=std::min(31,(base&31)+(((eb<<5)+round)>>8));
    pixelOut=encodeRgb565<Native>(r,g,b);
}

template<bool Native>
void renderStar(const StarSetup& s,const SpaceMaps::StarSurface* map,std::uint16_t* dst,
                int stripY0,int stripY1,int yOffset)
{
    if (!s.visible || s.box.bottom<=stripY0 || s.box.top>=stripY1) return;
    const Rect box=s.box;
    const auto samplePixel=[&](int x,int y) {
        const Vec ray=rayAt(x+0.5f,y+0.5f);
        const float q=dot(ray,ray);
        const float d=dot(ray,s.center);
        const float body=d*d+s.photoTerm*q;
        const float invLen=invSqrt(q);
        auto& out=dst[(y-yOffset)*width+x];
        if (d>0.0f && body>=0.0f) {
            out=encodeColor<Native>(shadeStarPhotosphere(s,map,ray,d,invLen,body));
            return;
        }
        const float coronaDisc=d*d+s.coronaTerm*q;
        if (coronaDisc<=0.0f) return;
        const Color emit=shadeStarCorona(s,ray,d,invLen,coronaDisc);
        const int round=(y&1) ? ((x&1) ? 96 : 224) : ((x&1) ? 160 : 32);
        addCoronaPixel<Native>(out,emit.r,emit.g,emit.b,round);
    };

    if (box.right-box.left>=48 && box.bottom-box.top>=48) {
        constexpr int step=8;
        const int yStart=box.top+(stripY0>box.top ? ((stripY0-box.top)/step)*step : 0);
        const int yEnd=std::min(box.bottom,stripY1);
        if (yStart>=yEnd) return;
        // kind: 0 = empty space, 1 = photosphere interior, 2 = smooth outer corona, 3 = limb/photosphere detail.
        struct StarCorner { std::uint8_t r, g, b, kind; };
        std::array<StarCorner,width/step+2> rows[2];
        const int columns=(box.right-box.left+step-1)/step;
        constexpr float rxStep=step*pixelAngle;
        const float dStep=rxStep*s.center.x;
        const float rx0=(box.left-width*0.5f)*pixelAngle;
        const float edgeMargin8=2.0f*s.edgeMargin4;
        const auto evalPoint=[&](int px,int py) -> StarCorner {
            const float rx=(px-width*0.5f)*pixelAngle;
            const float ry=(height*0.5f-py)*pixelAngle;
            const float q=rx*rx+ry*ry+1.0f;
            const float d=rx*s.center.x+ry*s.center.y+s.center.z;
            const float body=d*d+s.photoTerm*q;
            if (d>0.0f && body>s.edgeMargin4) {
                const Color c=shadeStarPhotosphere(s,map,{rx,ry,1.0f},d,invSqrt(q),body);
                return {static_cast<std::uint8_t>(c.r),static_cast<std::uint8_t>(c.g),
                        static_cast<std::uint8_t>(c.b),1};
            }
            if (d<=0.0f || body<-s.edgeMargin4) {
                const float coronaDisc=d*d+s.coronaTerm*q;
                if (coronaDisc<=0.0f) return {0,0,0,0};
                const Color emit=shadeStarCorona(s,{rx,ry,1.0f},d,invSqrt(q),coronaDisc);
                const std::uint8_t k=(emit.r|emit.g|emit.b) ? 2 : 0;
                return {static_cast<std::uint8_t>(emit.r),static_cast<std::uint8_t>(emit.g),
                        static_cast<std::uint8_t>(emit.b),k};
            }
            return {0,0,0,3};
        };
        const auto evalRow=[&](auto& samples,int y) {
            const float ry=(height*0.5f-y)*pixelAngle;
            const float qy=ry*ry+1.0f;
            float rx=rx0;
            float d=rx*s.center.x+ry*s.center.y+s.center.z;
            for (int i=0;i<=columns;++i,rx+=rxStep,d+=dStep) {
                const float q=rx*rx+qy;
                const float body=d*d+s.photoTerm*q;
                if (d>0.0f && body>edgeMargin8) {
                    const Color c=shadeStarPhotosphere(s,map,{rx,ry,1.0f},d,invSqrt(q),body);
                    samples[i]={static_cast<std::uint8_t>(c.r),static_cast<std::uint8_t>(c.g),
                                static_cast<std::uint8_t>(c.b),1};
                } else if (d<=0.0f || body<-edgeMargin8) {
                    const float coronaDisc=d*d+s.coronaTerm*q;
                    if (coronaDisc<=0.0f) {
                        samples[i]={0,0,0,0};
                    } else {
                        const Color emit=shadeStarCorona(s,{rx,ry,1.0f},d,invSqrt(q),coronaDisc);
                        const std::uint8_t k=(emit.r|emit.g|emit.b) ? 2 : 0;
                        samples[i]={static_cast<std::uint8_t>(emit.r),static_cast<std::uint8_t>(emit.g),
                                    static_cast<std::uint8_t>(emit.b),k};
                    }
                } else {
                    samples[i]={0,0,0,3};
                }
            }
        };
        const auto drawSub4=[&](StarCorner a,StarCorner b,StarCorner c,StarCorner d,int x,int y,int endX,int endY) {
            const int dy0=std::max(0,stripY0-y);
            const int dy1=std::min(endY,stripY1-y);
            if (dy0>=dy1 || endX<=0) return;
            if (a.kind==1 && b.kind==1 && c.kind==1 && d.kind==1) {
                const Color ca{a.r,a.g,a.b}, cb{b.r,b.g,b.b}, cc{c.r,c.g,c.b}, cd{d.r,d.g,d.b};
                for (int dy=dy0;dy<dy1;++dy) {
                    const Color left=mix(ca,cc,32+dy*64);
                    const Color right=mix(cb,cd,32+dy*64);
                    auto* span=dst+(y+dy-yOffset)*width+x;
                    const int dr=right.r-left.r, dg=right.g-left.g, db=right.b-left.b;
                    int pr=left.r*8+dr, pg=left.g*8+dg, pb=left.b*8+db;
                    for (int dx=0;dx<endX;++dx,pr+=2*dr,pg+=2*dg,pb+=2*db) {
                        span[dx]=encodeRgb565<Native>(pr>>6,pg>>5,pb>>6);
                    }
                }
            } else if ((a.kind==0 || a.kind==2) && (b.kind==0 || b.kind==2) &&
                       (c.kind==0 || c.kind==2) && (d.kind==0 || d.kind==2)) {
                if (!(a.kind|b.kind|c.kind|d.kind)) return;
                const Color ca{a.r,a.g,a.b}, cb{b.r,b.g,b.b}, cc{c.r,c.g,c.b}, cd{d.r,d.g,d.b};
                for (int dy=dy0;dy<dy1;++dy) {
                    const int gy=y+dy;
                    const int dEven=(gy&1) ? 224 : 32;
                    const int dOdd=(gy&1) ? 96 : 160;
                    const int dToggle=dEven^dOdd;
                    int round=(x&1) ? dOdd : dEven;
                    const Color left=mix(ca,cc,32+dy*64);
                    const Color right=mix(cb,cd,32+dy*64);
                    auto* span=dst+(gy-yOffset)*width+x;
                    const int dr=right.r-left.r, dg=right.g-left.g, db=right.b-left.b;
                    int pr=left.r*8+dr, pg=left.g*8+dg, pb=left.b*8+db;
                    for (int dx=0;dx<endX;++dx,pr+=2*dr,pg+=2*dg,pb+=2*db,round^=dToggle) {
                        addCoronaPixel<Native>(span[dx],pr>>3,pg>>3,pb>>3,round);
                    }
                }
            } else {
                for (int dy=dy0;dy<dy1;++dy) {
                    for (int dx=0;dx<endX;++dx) samplePixel(x+dx,y+dy);
                }
            }
        };
        int near=0, far=1;
        evalRow(rows[near],yStart);
        for (int y=yStart;y<yEnd;y+=step) {
            evalRow(rows[far],y+step);
            const int dy0=std::max(0,stripY0-y);
            const int endY=std::min(step,box.bottom-y);
            const int dy1=std::min(endY,stripY1-y);
            for (int i=0;i<columns;++i) {
                const int x=box.left+i*step;
                const auto a=rows[near][i], b=rows[near][i+1], c=rows[far][i], d=rows[far][i+1];
                const int endX=std::min(step,box.right-x);
                if ((a.kind==0 || a.kind==2) && (b.kind==0 || b.kind==2) &&
                    (c.kind==0 || c.kind==2) && (d.kind==0 || d.kind==2)) {
                    if (!(a.kind|b.kind|c.kind|d.kind)) continue;
                    const Color ca{a.r,a.g,a.b}, cb{b.r,b.g,b.b}, cc{c.r,c.g,c.b}, cd{d.r,d.g,d.b};
                    for (int dy=dy0;dy<dy1;++dy) {
                        const int gy=y+dy;
                        const int dEven=(gy&1) ? 224 : 32;
                        const int dOdd=(gy&1) ? 96 : 160;
                        const int dToggle=dEven^dOdd;
                        int round=(x&1) ? dOdd : dEven;
                        const Color left=mix(ca,cc,16+dy*32);
                        const Color right=mix(cb,cd,16+dy*32);
                        auto* span=dst+(gy-yOffset)*width+x;
                        const int dr=right.r-left.r, dg=right.g-left.g, db=right.b-left.b;
                        int pr=left.r*16+dr, pg=left.g*16+dg, pb=left.b*16+db;
                        for (int dx=0;dx<endX;++dx,pr+=2*dr,pg+=2*dg,pb+=2*db,round^=dToggle) {
                            addCoronaPixel<Native>(span[dx],pr>>4,pg>>4,pb>>4,round);
                        }
                    }
                    continue;
                }
                const int w0=std::min(4,endX), w1=endX-w0;
                const int h0=std::min(4,endY), h1=endY-h0;
                const StarCorner a4=(a.kind==3) ? evalPoint(x,y) : a;
                const StarCorner b4=(w1>0 && b.kind==3) ? evalPoint(x+8,y) : b;
                const StarCorner c4=(h1>0 && c.kind==3) ? evalPoint(x,y+8) : c;
                const StarCorner d4=(w1>0 && h1>0 && d.kind==3) ? evalPoint(x+8,y+8) : d;
                const StarCorner topM=evalPoint(x+4,y);
                const StarCorner leftM=evalPoint(x,y+4);
                const StarCorner midM=evalPoint(x+4,y+4);
                const StarCorner rightM=(w1>0) ? evalPoint(x+8,y+4) : StarCorner{0,0,0,0};
                const StarCorner botM=(h1>0) ? evalPoint(x+4,y+8) : StarCorner{0,0,0,0};
                drawSub4(a4,topM,leftM,midM,x,y,w0,h0);
                if (w1>0) drawSub4(topM,b4,midM,rightM,x+4,y,w1,h0);
                if (h1>0) {
                    drawSub4(leftM,midM,c4,botM,x,y+4,w0,h1);
                    if (w1>0) drawSub4(midM,rightM,botM,d4,x+4,y+4,w1,h1);
                }
            }
            std::swap(near,far);
        }
        return;
    }

    const int y0=std::max(stripY0,box.top);
    const int y1=std::min(stripY1,box.bottom);
    for (int y=y0;y<y1;++y) {
        for (int x=box.left;x<box.right;++x) samplePixel(x,y);
    }
}

struct PlanetSetup {
    Vec center, sun;
    Vec eqRight, eqUp, eqFwd;
    Rect box;
    Rect ringBox;
    float globe, shell, inverseRadius;
    float edgeMargin2, edgeMargin4, edgeMargin8, edgeMargin16;
    float outerLin2, outerQuad2, alongMargin2;
    float planeD, invRingSunDot;
    float rInRatio, rInRatioSq, rOutRatio, rOutRatioSq, invRingRatioSqScale;
    float ringCenterU, ringCenterV, ringSunU, ringSunV, ringBaseLight;
    Color nightColor, airColor;
    std::uint32_t seed;
    WorldKind kind;
    bool visible;
    bool ringVisible;
    bool hasRing;
    std::int8_t cacheSlot;
    std::int8_t ringLutSlot;
};

Rect ringScreenBounds(Vec center,Vec uAxis,Vec vAxis,float outerR)
{
    // Regular octagon circumscribing the outer ring circle (R8 = outerR / cos(pi/8)) clipped to z >= nearPlane.
    constexpr float kOctScale = 1.0823922f;
    constexpr float kDiag = 0.70710678f;
    constexpr float cosOct[8]{1.0f, kDiag, 0.0f, -kDiag, -1.0f, -kDiag, 0.0f, kDiag};
    constexpr float sinOct[8]{0.0f, kDiag, 1.0f, kDiag, 0.0f, -kDiag, -1.0f, -kDiag};
    const float r8 = outerR * kOctScale;
    Vec verts[8];
    for (int i=0;i<8;++i) {
        verts[i]=center+uAxis*(r8*cosOct[i])+vAxis*(r8*sinOct[i]);
    }
    float minX=1e9f, maxX=-1e9f;
    float minY=1e9f, maxY=-1e9f;
    bool any=false;
    auto include=[&](Vec p) {
        const float invZ=focal/p.z;
        const float sx=std::clamp(width*0.5f+p.x*invZ,-2.0f,static_cast<float>(width)+2.0f);
        const float sy=std::clamp(height*0.5f-p.y*invZ,-2.0f,static_cast<float>(height)+2.0f);
        minX=std::min(minX,sx);
        maxX=std::max(maxX,sx);
        minY=std::min(minY,sy);
        maxY=std::max(maxY,sy);
        any=true;
    };
    for (int i=0;i<8;++i) {
        const Vec a=verts[i];
        const Vec b=verts[(i+1)&7];
        const bool aIn=a.z>=nearPlane;
        const bool bIn=b.z>=nearPlane;
        if (aIn) include(a);
        if (aIn!=bIn) {
            const float t=(nearPlane-a.z)/(b.z-a.z);
            include({a.x+(b.x-a.x)*t,a.y+(b.y-a.y)*t,nearPlane});
        }
    }
    if (!any) return {0,0,0,0};
    const int left=std::clamp(static_cast<int>(std::floor(minX))-1,0,width);
    const int right=std::clamp(static_cast<int>(std::ceil(maxX))+1,0,width);
    const int top=std::clamp(static_cast<int>(std::floor(minY))-1,0,height);
    const int bottom=std::clamp(static_cast<int>(std::ceil(maxY))+1,0,height);
    if (left>=right || top>=bottom) return {0,0,0,0};
    return {left,top,right,bottom};
}

#if defined(__GNUC__) || defined(__clang__)
__attribute__((noinline))
#endif
Color analyticPlanetAlbedo(const PlanetSetup& p,Vec bodyNormal)
{
    const auto& colors=worlds[worldKindIndex(p.kind)];
    if (p.kind==WorldKind::gasGiant) {
        const auto& pal=gasGiantPalette(p.seed);
        const float absLat=std::abs(bodyNormal.y);
        const float wave=0.50f+0.38f*fastWave(absLat*5.0f+0.35f);
        const int tone=static_cast<int>(std::clamp(wave,0.0f,1.0f)*255.0f);
        Color albedo=tone<128 ? mix(pal.belt,pal.band,tone*2)
                              : mix(pal.band,pal.zone,(tone-128)*2);
        const float polar=smooth(0.60f,0.96f,absLat);
        if (polar>0.0f) albedo=mix(albedo,pal.pole,weight(polar*0.80f));
        return albedo;
    }
    const float absLat=std::abs(bodyNormal.y);
    const float toneF=p.kind==WorldKind::canyonRocky
        ? (0.34f+0.24f*(1.0f-absLat))
        : (0.28f+0.56f*smooth(0.55f,0.92f,absLat));
    const int tone=static_cast<int>(std::clamp(toneF,0.0f,1.0f)*255.0f);
    return tone<128 ? mix(colors.basin,colors.plain,tone*2)
                    : mix(colors.plain,colors.ridge,(tone-128)*2);
}

struct PlanetShadeExtra {
    // Packed lat (bits 0..11, signed Q11), day (bits 12..23, signed Q11), limb (bits 24..31, Q9).
    std::uint32_t geom;
    std::uint16_t albedo565;
};

#if defined(__GNUC__) || defined(__clang__)
FAR_DAYLIGHT_IRAM __attribute__((noinline))
#endif
Color shadePlanetSurface(const PlanetSetup& p,const SpaceMaps::Surface* map,
                         const SpaceMaps::RingLutSlot* ringSlot,
                         Vec ray,float projected,float square,float body,float air,
                         std::uint8_t* shadowTag=nullptr,PlanetShadeExtra* extra=nullptr)
{
    const float invHit=(body>1e-12f) ? invSqrt(body) : 0.0f;
    const float hit=body*invHit;
    const Vec normal=(ray*((projected-hit)*fastRecipPos(square))-p.center)*p.inverseRadius;
    const Vec bodyNormal{dot(normal,p.eqRight),dot(normal,p.eqUp),dot(normal,p.eqFwd)};
    const Color albedo=map ? surfaceLight(*map,bodyNormal) : analyticPlanetAlbedo(p,bodyNormal);
    const float rawDay=dot(normal,p.sun);
    float day=std::clamp(rawDay,0.0f,1.0f);
    // Monotonic radial shadow zone tags: 1 = unshadowed inner/night, 2..outerShadowZone-1 = smooth
    // LUT-baked opacity zones, outerShadowZone = unshadowed outer (beyond rOut).
    if (shadowTag) *shadowTag=1u;
    if (p.hasRing && ringSlot && day>0.0f && p.invRingSunDot!=0.0f) {
        const float uRay=-bodyNormal.y*p.invRingSunDot;
        if (uRay>0.0f) {
            const float qSq=1.0f+uRay*(2.0f*day+uRay);
            if (qSq>p.rInRatioSq && qSq<p.rOutRatioSq) {
                const int idx=std::clamp(static_cast<int>((qSq-p.rInRatioSq)*p.invRingRatioSqScale),
                                         0,SpaceMaps::ringLutSize-1);
                const unsigned alpha=ringSlot->texels[idx].alpha;
                day*=1.0f-static_cast<float>(alpha)*(0.88f/256.0f);
                if (shadowTag) *shadowTag=ringSlot->shadowZones[idx];
            } else if (shadowTag && qSq>=p.rOutRatioSq) {
                *shadowTag=ringSlot->outerShadowZone;
            }
        }
    }
    const Color lit=mix(p.nightColor,albedo,weight(0.055f+0.945f*day));
    const float airDiff=air-body;
    const float uAir=airDiff*(invHit*invHit);
    const float limb=(invHit>0.0f && uAir<=0.25f)
        ? (airDiff*invHit*(0.5f-uAir*(0.125f-0.0625f*uAir)))*p.inverseRadius
        : (fastSqrtPos(air)-hit)*p.inverseRadius;
    if (extra) {
        const int latQ11=std::clamp(static_cast<int>(std::clamp(bodyNormal.y,-1.0f,1.0f)*2047.0f),-2047,2047);
        const int dayQ11=std::clamp(static_cast<int>(std::clamp(rawDay,-1.0f,1.0f)*2047.0f),-2047,2047);
        const unsigned limbQ9=static_cast<unsigned>(std::clamp(static_cast<int>(limb*512.0f+0.5f),0,255));
        extra->geom=(static_cast<std::uint32_t>(latQ11)&0xfffu) |
                    ((static_cast<std::uint32_t>(dayQ11)&0xfffu)<<12) |
                    (limbQ9<<24);
        extra->albedo565=packNative(albedo);
    }
    return mix(lit,p.airColor,weight(limb*(0.25f+2.6f*day)));
}

PlanetSetup preparePlanet(const Camera& cam,const World& world,Vec starLight)
{
    PlanetSetup p{};
    p.kind=world.kind;
    p.seed=world.seed;
    p.cacheSlot=-1;
    p.ringLutSlot=-1;
    const Vec center=cam.toView(world.center-cam.position);
    const float atmosphereRadius=world.radius*worlds[worldKindIndex(world.kind)].atmosphereScale;
    const Rect box=sphereBounds(center,atmosphereRadius);
    const bool visible=!box.empty();
    const bool hasRing=hasWorldRings(world);

    // Orthonormal equatorial basis aligned with ringNormal and rotated by spinAngle (matches worldToBody for +Y).
    const Vec axisY=unit(world.ringNormal,{0.0f,1.0f,0.0f});
    const Vec baseX=unit(cross(axisY,{0.0f,0.0f,1.0f}),{1.0f,0.0f,0.0f});
    const Vec baseZ=cross(baseX,axisY);
    const Vec axisX=baseX*world.spinCos-baseZ*world.spinSin;
    const Vec axisZ=baseX*world.spinSin+baseZ*world.spinCos;
    const Vec eqRight=cam.toView(axisX);
    const Vec eqUp=cam.toView(axisY);
    const Vec eqFwd=cam.toView(axisZ);

    Rect ringBox{0,0,0,0};
    if (hasRing) ringBox=ringScreenBounds(center,eqRight,eqFwd,world.ringOuterRadius);
    const bool ringVisible=hasRing && !ringBox.empty();
    if (!visible && !ringVisible) return p;

    const float distanceSquared=dot(center,center);
    const float globe=world.radius*world.radius-distanceSquared;
    const float shell=atmosphereRadius*atmosphereRadius-distanceSquared;
    const float dist=std::sqrt(distanceSquared);
    const float scale=dist*world.radius*pixelAngle;
    const float invR=1.0f/world.radius;
    const Vec sun=cam.toView(starLight);
    // Exact conservative atmosphere culling bounds for 2x2 half-diagonal a2 = 0.5*sqrt(2)*|C|*pixelAngle;
    // 4x4 (1.5*sqrt(2)) and 8x8 (3.5*sqrt(2)) scale linearly by 3x and 7x (quad terms by 9x and 49x).
    const float a2=0.70710678f*dist*pixelAngle;

    p.center=center;
    p.sun=sun;
    p.eqRight=eqRight;
    p.eqUp=eqUp;
    p.eqFwd=eqFwd;
    p.box=box;
    p.ringBox=ringBox;
    p.globe=globe;
    p.shell=shell;
    p.inverseRadius=invR;
    // 2x2 limb guard scales by exact AM-GM q bound (0.5 + 0.5*q >= sqrt(q)) in drawCell;
    // 4x4/8x8 are limb-glow smoothness guards (convex sphere corners already guarantee interior containment).
    p.edgeMargin2=1.44f*scale;
    p.edgeMargin4=2.8f*scale;
    p.edgeMargin8=6.5f*scale;
    p.edgeMargin16=14.0f*scale;
    p.outerLin2=2.08f*atmosphereRadius*a2;
    p.outerQuad2=(1.04f*a2)*(1.04f*a2);
    p.alongMargin2=a2;
    const auto& wColors=worlds[worldKindIndex(world.kind)];
    p.nightColor=wColors.night;
    p.airColor=world.kind==WorldKind::gasGiant ? gasGiantPalette(world.seed).air : wColors.air;
    p.visible=visible;
    p.ringVisible=ringVisible;
    p.hasRing=hasRing;
    if (hasRing) {
        p.planeD=dot(center,eqUp);
        const float sunDotEqUp=dot(sun,eqUp);
        p.invRingSunDot=std::abs(sunDotEqUp)>1e-4f ? (1.0f/sunDotEqUp) : 0.0f;
        p.rInRatio=world.ringInnerRadius*invR;
        p.rInRatioSq=p.rInRatio*p.rInRatio;
        p.rOutRatio=world.ringOuterRadius*invR;
        p.rOutRatioSq=p.rOutRatio*p.rOutRatio;
        p.invRingRatioSqScale=static_cast<float>(SpaceMaps::ringLutSize)/(p.rOutRatioSq-p.rInRatioSq);
        const Vec centerR=center*invR;
        p.ringCenterU=dot(centerR,eqRight);
        p.ringCenterV=dot(centerR,eqFwd);
        p.ringSunU=dot(sun,eqRight);
        p.ringSunV=dot(sun,eqFwd);
        const float sunInc=0.38f+0.62f*std::min(1.0f,std::abs(sunDotEqUp)*2.4f);
        // Camera-from-center is -center, so dot(-center, eqUp) = -planeD; same sign as sunDotEqUp means front-lit.
        const float sideFactor=(sunDotEqUp*p.planeD<=0.0f) ? 1.0f : 0.62f;
        p.ringBaseLight=0.95f*sunInc*sideFactor;
    }
    return p;
}

#if defined(__GNUC__) || defined(__clang__)
__attribute__((noinline))
#endif
void prepareRingLuts(SpaceMaps& maps,std::array<PlanetSetup,maxActiveWorlds>& planets,unsigned wc)
{
    auto bakeRingTable=[](const std::array<SpaceMaps::RingBlendEntry,SpaceMaps::ringLutSize+1>& blend,
                          std::array<SpaceMaps::RingBakedEntry,SpaceMaps::ringLutSize+1>& out,
                          std::uint32_t lit) {
        static_assert(spaceRed==0 && spaceGreen==1 && spaceBlue==1, "spaceColor shortcut assumes (0,1,1) RGB565");
        const std::uint16_t bgNative=encodeColor<true>(spaceColor);
        const std::uint32_t bgPairNative=static_cast<std::uint32_t>(bgNative)|(static_cast<std::uint32_t>(bgNative)<<16);
        auto onSpaceNative=[](std::uint32_t emit32,std::uint32_t keep5,std::uint32_t round5) -> std::uint16_t {
            const std::uint32_t dither32=(round5<<21)|(round5<<11)|round5;
            const std::uint32_t res=((keep5<<21)+keep5+emit32+dither32)>>5;
            const std::uint32_t m=res&0x07e0f81fu;
            return static_cast<std::uint16_t>(m|(m>>16));
        };
        for (int k=0;k<SpaceMaps::ringLutSize;++k) {
            const auto& e=blend[k];
            if (e.keep5==32u) {
                out[k]={0u,32u,{bgPairNative,bgPairNative}};
            } else {
                const std::uint32_t rb=e.rbPremul*lit;
                const std::uint32_t g=static_cast<std::uint32_t>(e.gPremul)*lit;
                const std::uint32_t emit32=((g<<16)&0xffe00000u) |
                                           ((rb>>11)&0x001ff800u) |
                                           ((rb>>6)&0x000003ffu);
                const std::uint32_t row0=static_cast<std::uint32_t>(onSpaceNative(emit32,e.keep5,4u)) |
                                         (static_cast<std::uint32_t>(onSpaceNative(emit32,e.keep5,20u))<<16);
                const std::uint32_t row1=static_cast<std::uint32_t>(onSpaceNative(emit32,e.keep5,28u)) |
                                         (static_cast<std::uint32_t>(onSpaceNative(emit32,e.keep5,12u))<<16);
                out[k]={emit32,e.keep5,{row0,row1}};
            }
        }
        out[SpaceMaps::ringLutSize]={0u,32u,{bgPairNative,bgPairNative}};
    };
    for (unsigned i=0;i<wc;++i) {
        auto& p=planets[i];
        p.ringLutSlot=-1;
        if (!p.hasRing || (!p.visible && !p.ringVisible)) continue;
        auto& slot=maps.ringLuts[i];
        const bool match=slot.key.valid && slot.key.seed==p.seed &&
                         slot.key.rInRatio==p.rInRatio && slot.key.rOutRatio==p.rOutRatio;
        if (!match) {
            const auto& pal=gasGiantPalette(p.seed);
            const float invSpan=1.0f/(p.rOutRatio-p.rInRatio);
            const float rSqSpan=p.rOutRatioSq-p.rInRatioSq;
            for (int k=0;k<SpaceMaps::ringLutSize;++k) {
                const float rNormSq=p.rInRatioSq+((static_cast<float>(k)+0.5f)/SpaceMaps::ringLutSize)*rSqSpan;
                const float u=std::clamp((std::sqrt(rNormSq)-p.rInRatio)*invSpan,0.0f,1.0f);
                const auto rs=ringProfile(u,p.seed);
                if (rs.opacity<=0.004f) {
                    slot.texels[k]={0,0,0,0};
                    slot.blend[k]={0u,0u,32u,0u};
                } else {
                    const Color baseCol=mix(pal.ringDust,pal.ringBright,weight(rs.tone));
                    const int alpha=std::clamp(weight(rs.opacity),0,255);
                    slot.texels[k]={
                        static_cast<std::uint8_t>(std::clamp(baseCol.r,0,255)),
                        static_cast<std::uint8_t>(std::clamp(baseCol.g,0,255)),
                        static_cast<std::uint8_t>(std::clamp(baseCol.b,0,255)),
                        static_cast<std::uint8_t>(alpha)
                    };
                    if (alpha==0) {
                        slot.blend[k]={0u,0u,32u,0u};
                    } else {
                        // Floor keep5 = (256-alpha)>>3 ensures alpha <= 8*(32-keep5), so packed 0x07e0f81f
                        // base*keep5 + emit32 + dither32 never overflows any channel lane for any lit in [0..256].
                        const unsigned ua=static_cast<unsigned>(alpha);
                        const unsigned rA=(static_cast<unsigned>(std::clamp(baseCol.r,0,248))*ua)>>8;
                        const unsigned gA=(static_cast<unsigned>(std::clamp(baseCol.g,0,252))*ua)>>8;
                        const unsigned bA=(static_cast<unsigned>(std::clamp(baseCol.b,0,248))*ua)>>8;
                        const std::uint8_t keep5=static_cast<std::uint8_t>((256u-ua)>>3);
                        slot.blend[k]={
                            (rA<<16)|bA,
                            static_cast<std::uint16_t>(gA),
                            keep5,
                            0u
                        };
                    }
                }
            }
            slot.blend[SpaceMaps::ringLutSize]={0u,0u,32u,0u};
            // Segment 7-texel smoothed ring opacity into structural monotonic zones (2..outer-1)
            // with one split per major opacity jump (>= 96), biased toward low-opacity gaps so
            // broad plateaus (C/B/Cassini/A) merge in 16x16/8x8/4x4, single edges use 2x2, and narrow
            // shadows or skipped gaps (zone jump >= 2) automatically subdivide to 1x1.
            constexpr int lutN=SpaceMaps::ringLutSize;
            std::uint8_t sm[lutN];
            for (int k=0;k<lutN;++k) {
                int sum=0, cnt=0;
                const int j0=std::max(0,k-3), j1=std::min(lutN-1,k+3);
                for (int j=j0;j<=j1;++j) { sum+=slot.texels[j].alpha; ++cnt; }
                sm[k]=static_cast<std::uint8_t>((sum+(cnt>>1))/cnt);
            }
            constexpr int splitThresh=96;
            constexpr int settleDrop=14;
            std::uint8_t splits[64];
            int splitCount=0;
            int k=0, pMin=sm[0], pMax=sm[0];
            while (k<lutN) {
                const int a=sm[k];
                const int dir=((a-pMin>splitThresh) && (a>pMax)) ? 1
                            : (((pMax-a>splitThresh) && (a<pMin)) ? -1 : 0);
                if (dir==0) {
                    pMin=std::min(pMin,a);
                    pMax=std::max(pMax,a);
                    ++k;
                    continue;
                }
                const int fromVal=(dir>0) ? pMin : pMax;
                int startK=k;
                while (startK>0 && (static_cast<int>(sm[startK])-static_cast<int>(sm[startK-1]))*dir>=0 &&
                       (static_cast<int>(sm[startK-1])-fromVal)*dir>8) {
                    --startK;
                }
                int extK=k, extVal=a;
                for (int j=k+1;j<lutN;++j) {
                    const int d=(static_cast<int>(sm[j])-extVal)*dir;
                    if (d>=0) { extVal=sm[j]; extK=j; }
                    else if (-d>=settleDrop || (j-extK>=6 && -d<=6)) break;
                }
                // Bias split toward the lower-opacity side (0.25*high + 0.75*low) so gap zones never absorb dark walls.
                const int splitVal=(dir<0) ? ((fromVal+3*extVal)/4) : ((3*fromVal+extVal)/4);
                int splitK=startK;
                for (int m=startK;m<=extK;++m) {
                    if ((static_cast<int>(sm[m])-splitVal)*dir>=0) { splitK=m; break; }
                }
                if (splitK>0 && (splitCount==0 || splitK>splits[splitCount-1]) && splitCount<58) {
                    splits[splitCount++]=static_cast<std::uint8_t>(splitK);
                }
                k=extK+1;
                pMin=pMax=extVal;
            }
            std::uint8_t zone=2u;
            for (int idx=0, si=0;idx<lutN;++idx) {
                if (si<splitCount && idx>=splits[si]) { ++zone; ++si; }
                slot.shadowZones[idx]=zone;
            }
            // Merge a trailing fade-to-0 taper into outerShadowZone so the outer shadow edge stays a single 2x2 step.
            slot.outerShadowZone=(splitCount>0 && sm[lutN-1]<=24) ? zone : static_cast<std::uint8_t>(zone+1u);
            slot.key={p.seed,p.rInRatio,p.rOutRatio,true};
            slot.bakedLitVal=0xffffffffu;
            slot.bakedUmbraVal=0xffffffffu;
        }
        const std::uint32_t litFull0=static_cast<std::uint32_t>(
            std::clamp((0.05f+p.ringBaseLight)*0.90f,0.04f,1.0f)*256.0f);
        const std::uint32_t litUmbra0=static_cast<std::uint32_t>(
            std::clamp((0.05f+p.ringBaseLight*0.06f)*0.90f,0.04f,1.0f)*256.0f);
        if (slot.bakedLitVal!=litFull0) {
            bakeRingTable(slot.blend,slot.bakedLit,litFull0);
            slot.bakedLitVal=litFull0;
        }
        if (slot.bakedUmbraVal!=litUmbra0) {
            bakeRingTable(slot.blend,slot.bakedUmbra,litUmbra0);
            slot.bakedUmbraVal=litUmbra0;
        }
        p.ringLutSlot=static_cast<std::int8_t>(i);
    }
}

FAR_DAYLIGHT_ALWAYS_INLINE std::uint32_t ringDither32(std::uint32_t round5)
{
    return (round5<<21)|(round5<<11)|round5;
}

FAR_DAYLIGHT_ALWAYS_INLINE std::uint32_t ringEmit32(const SpaceMaps::RingBlendEntry& e,std::uint32_t lit)
{
    const std::uint32_t rb=e.rbPremul*lit;
    const std::uint32_t g=static_cast<std::uint32_t>(e.gPremul)*lit;
    return ((g>>5)<<21)|((rb>>22)<<11)|((rb>>6)&0x000003ffu);
}

template<bool Native>
FAR_DAYLIGHT_ALWAYS_INLINE std::uint16_t blendRingBaked(std::uint16_t base,const SpaceMaps::RingBakedEntry& e,
                                                        std::uint32_t dither32)
{
    const std::uint32_t k=e.keep5;
    if (k==32u) return base;
    const std::uint32_t rgb=decodeRgb565<Native>(base);
    const std::uint32_t s=(rgb|(rgb<<16))&0x07e0f81fu;
    const std::uint32_t res=(s*k+e.emit32+dither32)>>5;
    const std::uint32_t m=res&0x07e0f81fu;
    const auto raw=static_cast<std::uint16_t>(m|(m>>16));
    return Native ? raw : __builtin_bswap16(raw);
}

template<bool Native>
FAR_DAYLIGHT_ALWAYS_INLINE std::uint16_t blendRingEntryOnSpace(const SpaceMaps::RingBlendEntry& e,
                                                               std::uint32_t lit,std::uint32_t dither32)
{
    static_assert(spaceRed==0 && spaceGreen==1 && spaceBlue==1, "spaceColor shortcut assumes (0,1,1) RGB565");
    const std::uint32_t k=e.keep5;
    const std::uint32_t res=((k<<21)+k+ringEmit32(e,lit)+dither32)>>5;
    const std::uint32_t m=res&0x07e0f81fu;
    const auto raw=static_cast<std::uint16_t>(m|(m>>16));
    return Native ? raw : __builtin_bswap16(raw);
}

template<bool Native>
FAR_DAYLIGHT_ALWAYS_INLINE std::uint16_t blendRingEntry(std::uint16_t base,const SpaceMaps::RingBlendEntry& e,
                                                        std::uint32_t lit,std::uint32_t dither32)
{
    const std::uint32_t k=e.keep5;
    if (k==32u) return base;
    const std::uint32_t rgb=decodeRgb565<Native>(base);
    const std::uint32_t s=(rgb|(rgb<<16))&0x07e0f81fu;
    const std::uint32_t res=(s*k+ringEmit32(e,lit)+dither32)>>5;
    const std::uint32_t m=res&0x07e0f81fu;
    const auto raw=static_cast<std::uint16_t>(m|(m>>16));
    return Native ? raw : __builtin_bswap16(raw);
}

template<bool Native>
FAR_DAYLIGHT_ALWAYS_INLINE void writeRingPair(std::uint16_t* row,SpaceU32* out32,int k,int px,
                                              const SpaceMaps::RingBlendEntry& e0,std::uint32_t l0,
                                              const SpaceMaps::RingBlendEntry& e1,std::uint32_t l1,
                                              std::uint32_t dEven32,std::uint32_t dOdd32,std::uint32_t bgPair)
{
    if (out32) {
        const std::uint32_t pair=out32[k];
        if (pair==bgPair) {
            const std::uint16_t p0=blendRingEntryOnSpace<Native>(e0,l0,dEven32);
            const std::uint16_t p1=blendRingEntryOnSpace<Native>(e1,l1,dOdd32);
            out32[k]=static_cast<std::uint32_t>(p0)|(static_cast<std::uint32_t>(p1)<<16);
        } else {
            const std::uint16_t p0=blendRingEntry<Native>(static_cast<std::uint16_t>(pair&0xffffu),e0,l0,dEven32);
            const std::uint16_t p1=blendRingEntry<Native>(static_cast<std::uint16_t>(pair>>16),e1,l1,dOdd32);
            out32[k]=static_cast<std::uint32_t>(p0)|(static_cast<std::uint32_t>(p1)<<16);
        }
    } else {
        if (e0.keep5!=32u) row[px]=blendRingEntry<Native>(row[px],e0,l0,dEven32);
        if (e1.keep5!=32u) row[px+1]=blendRingEntry<Native>(row[px+1],e1,l1,dOdd32);
    }
}

#if defined(__GNUC__) || defined(__clang__)
template<bool Native>
__attribute__((noinline))
#else
template<bool Native>
#endif
void blendBackRingPixel(const PlanetSetup& p,const SpaceMaps::RingBlendEntry* blendLut,
                        Vec ray,float q,float w,int x,int y,std::uint16_t& pixelOut)
{
    const float tRing=std::abs(p.planeD)*fastRecipPos(w);
    if (tRing<=nearPlane) return;
    const float tR=tRing*p.inverseRadius;
    const float u=dot(ray,p.eqRight)*tR-p.ringCenterU;
    const float v=dot(ray,p.eqFwd)*tR-p.ringCenterV;
    const float rSq=u*u+v*v;
    if (rSq<p.rInRatioSq || rSq>p.rOutRatioSq) return;
    const auto& entry=blendLut[std::clamp(static_cast<int>((rSq-p.rInRatioSq)*p.invRingRatioSqScale),
                                          0,SpaceMaps::ringLutSize-1)];
    if (entry.keep5==32u) return;
    const float sunProj=u*p.ringSunU+v*p.ringSunV;
    float sunLit=1.0f;
    if (sunProj<0.0f) {
        sunLit=0.06f+0.94f*smooth(0.93f,1.07f,std::max(0.0f,rSq-sunProj*sunProj));
    }
    const float sdot=dot(ray,p.sun);
    const float phase=sdot>0.0f ? (0.90f+0.18f*sdot*invSqrt(q)) : 0.90f;
    const float litF=std::clamp((0.05f+p.ringBaseLight*sunLit)*phase,0.04f,1.0f);
    const std::uint32_t round5=static_cast<std::uint32_t>((y&1) ? ((x&1) ? 12u : 28u) : ((x&1) ? 20u : 4u));
    pixelOut=blendRingEntry<Native>(pixelOut,entry,static_cast<std::uint32_t>(litF*256.0f),ringDither32(round5));
}

inline float rxToPixelClamped(float rx)
{
    const float px=rx*focal+width*0.5f-0.5f;
    if (!(px>=-4.0f)) return -4.0f;
    return px>static_cast<float>(width)+4.0f ? static_cast<float>(width)+4.0f : px;
}

// Numerically stable Citardauq roots for a*x^2 + 2*b*x + c = 0 (a != 0, invA = 1/a), sorted rLo <= rHi.
// Conservative mode keeps grazing tangent scanlines from dropping on 1-ULP FP rounding.
#if defined(__GNUC__) || defined(__clang__)
__attribute__((noinline))
#endif
bool solveQuadHalfB(float a,float invA,float b,float c,bool conservative,float& rLo,float& rHi)
{
    float disc=b*b-a*c;
    if (conservative) {
        const float tol=1e-5f*(b*b+std::abs(a*c));
        if (disc<-tol) return false;
        if (disc<0.0f) disc=0.0f;
    } else if (disc<=0.0f) {
        return false;
    }
    const float sq=fastSqrtPos(disc);
    const float q=(b>=0.0f) ? -(b+sq) : (-b+sq);
    float r1=0.0f, r2=0.0f;
    if (std::abs(q)>1e-30f) {
        r1=q*invA;
        r2=c*fastRecipSigned(q);
    }
    if (r1<=r2) { rLo=r1; rHi=r2; }
    else { rLo=r2; rHi=r1; }
    return true;
}

struct RingRowCtx {
    const PlanetSetup* p;
    const SpaceMaps::RingLutSlot* ringSlot;
    const SpaceMaps::RingBlendEntry* blendLut;
    std::uint16_t* row;
    Vec eqN;
    float absD, absDR, nearR, invRingScaleQ16;
    float qy, wY, pUY, pVY, dY, sunYz;
    int atmX0, atmX1;
    int oddRow;
    bool q16Safe;
    bool rowConstPhase;
};

struct RingSpanDesc {
    float rxa;
    float au0, av0, arSq;
    float bu0, bv0, brSq;
    float mu0, mv0, mrSq;
    int bx, len;
    bool hasMid;
};

template<bool Native>
FAR_DAYLIGHT_ALWAYS_INLINE void drawRingQ16BakedImpl(std::uint16_t* dst,const SpaceMaps::RingBakedEntry* lut,
                                                     int pairsAndParity,int idxQ16,int dIdxQ16,int ddIdxQ16)
{
    const int pairs=pairsAndParity>>1;
    const int oddRow=pairsAndParity&1;
    const std::uint32_t dEven32=ringDither32(oddRow ? 28u : 4u);
    const std::uint32_t dOdd32=ringDither32(oddRow ? 12u : 20u);
    const std::uint16_t bgEncoded=encodeColor<Native>(spaceColor);
    const std::uint32_t bgPair=static_cast<std::uint32_t>(bgEncoded)|(static_cast<std::uint32_t>(bgEncoded)<<16);
    if ((reinterpret_cast<std::uintptr_t>(dst)&3u)==0) {
        auto* out32=reinterpret_cast<SpaceU32*>(__builtin_assume_aligned(dst,4));
        auto* const endOut=out32+pairs;
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC unroll 1
#endif
        for (;out32<endOut;++out32) {
            const unsigned i0=static_cast<unsigned>(idxQ16>>16);
            idxQ16+=dIdxQ16; dIdxQ16+=ddIdxQ16;
            const unsigned i1=static_cast<unsigned>(idxQ16>>16);
            idxQ16+=dIdxQ16; dIdxQ16+=ddIdxQ16;
            const auto& e0=lut[(i0<SpaceMaps::ringLutSize) ? i0 : SpaceMaps::ringLutSize];
            const auto& e1=lut[(i1<SpaceMaps::ringLutSize) ? i1 : SpaceMaps::ringLutSize];
            if ((e0.keep5&e1.keep5)==32u) continue;
            const std::uint32_t pair=*out32;
            if (pair==bgPair) {
                if constexpr (Native) {
                    *out32=(e0.spaceRow[oddRow]&0xffffu)|(e1.spaceRow[oddRow]&0xffff0000u);
                } else {
                    const std::uint16_t p0=__builtin_bswap16(static_cast<std::uint16_t>(e0.spaceRow[oddRow]&0xffffu));
                    const std::uint16_t p1=__builtin_bswap16(static_cast<std::uint16_t>(e1.spaceRow[oddRow]>>16));
                    *out32=static_cast<std::uint32_t>(p0)|(static_cast<std::uint32_t>(p1)<<16);
                }
            } else {
                const std::uint16_t p0=blendRingBaked<Native>(static_cast<std::uint16_t>(pair&0xffffu),e0,dEven32);
                const std::uint16_t p1=blendRingBaked<Native>(static_cast<std::uint16_t>(pair>>16),e1,dOdd32);
                *out32=static_cast<std::uint32_t>(p0)|(static_cast<std::uint32_t>(p1)<<16);
            }
        }
        return;
    }
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC unroll 1
#endif
    for (int k=0;k<pairs;++k) {
        const unsigned i0=static_cast<unsigned>(idxQ16>>16);
        idxQ16+=dIdxQ16; dIdxQ16+=ddIdxQ16;
        const unsigned i1=static_cast<unsigned>(idxQ16>>16);
        idxQ16+=dIdxQ16; dIdxQ16+=ddIdxQ16;
        const auto& e0=lut[(i0<SpaceMaps::ringLutSize) ? i0 : SpaceMaps::ringLutSize];
        if (e0.keep5!=32u) dst[k<<1]=blendRingBaked<Native>(dst[k<<1],e0,dEven32);
        const auto& e1=lut[(i1<SpaceMaps::ringLutSize) ? i1 : SpaceMaps::ringLutSize];
        if (e1.keep5!=32u) dst[(k<<1)+1]=blendRingBaked<Native>(dst[(k<<1)+1],e1,dOdd32);
    }
}

#if defined(__GNUC__) || defined(__clang__)
FAR_DAYLIGHT_IRAM __attribute__((noinline))
#endif
void drawRingQ16BakedNative(std::uint16_t* dst,const SpaceMaps::RingBakedEntry* lut,
                            int pairsAndParity,int idxQ16,int dIdxQ16,int ddIdxQ16)
{
    drawRingQ16BakedImpl<true>(dst,lut,pairsAndParity,idxQ16,dIdxQ16,ddIdxQ16);
}

#if defined(__GNUC__) || defined(__clang__)
__attribute__((noinline))
#endif
void drawRingQ16BakedSwapped(std::uint16_t* dst,const SpaceMaps::RingBakedEntry* lut,
                             int pairsAndParity,int idxQ16,int dIdxQ16,int ddIdxQ16)
{
    drawRingQ16BakedImpl<false>(dst,lut,pairsAndParity,idxQ16,dIdxQ16,ddIdxQ16);
}

template<bool Native>
FAR_DAYLIGHT_ALWAYS_INLINE void drawRingQ16LitImpl(std::uint16_t* dst,const SpaceMaps::RingBlendEntry* blendLut,
                                                   int pairsAndParity,int idxQ16,int dIdxQ16,int ddIdxQ16,
                                                   std::uint32_t lit)
{
    const int pairs=pairsAndParity>>1;
    const bool oddRow=(pairsAndParity&1)!=0;
    const std::uint32_t dEven32=ringDither32(oddRow ? 28u : 4u);
    const std::uint32_t dOdd32=ringDither32(oddRow ? 12u : 20u);
    if ((reinterpret_cast<std::uintptr_t>(dst)&3u)==0) {
        auto* out32=reinterpret_cast<SpaceU32*>(__builtin_assume_aligned(dst,4));
        auto* const endOut=out32+pairs;
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC unroll 1
#endif
        for (;out32<endOut;++out32) {
            const unsigned i0=static_cast<unsigned>(idxQ16>>16);
            idxQ16+=dIdxQ16; dIdxQ16+=ddIdxQ16;
            const unsigned i1=static_cast<unsigned>(idxQ16>>16);
            idxQ16+=dIdxQ16; dIdxQ16+=ddIdxQ16;
            const auto& e0=blendLut[(i0<SpaceMaps::ringLutSize) ? i0 : SpaceMaps::ringLutSize];
            const auto& e1=blendLut[(i1<SpaceMaps::ringLutSize) ? i1 : SpaceMaps::ringLutSize];
            if ((e0.keep5&e1.keep5)==32u) continue;
            const std::uint32_t pair=*out32;
            const std::uint16_t p0=blendRingEntry<Native>(static_cast<std::uint16_t>(pair&0xffffu),e0,lit,dEven32);
            const std::uint16_t p1=blendRingEntry<Native>(static_cast<std::uint16_t>(pair>>16),e1,lit,dOdd32);
            *out32=static_cast<std::uint32_t>(p0)|(static_cast<std::uint32_t>(p1)<<16);
        }
        return;
    }
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC unroll 1
#endif
    for (int k=0;k<pairs;++k) {
        const unsigned i0=static_cast<unsigned>(idxQ16>>16);
        idxQ16+=dIdxQ16; dIdxQ16+=ddIdxQ16;
        const unsigned i1=static_cast<unsigned>(idxQ16>>16);
        idxQ16+=dIdxQ16; dIdxQ16+=ddIdxQ16;
        const auto& e0=blendLut[(i0<SpaceMaps::ringLutSize) ? i0 : SpaceMaps::ringLutSize];
        if (e0.keep5!=32u) dst[k<<1]=blendRingEntry<Native>(dst[k<<1],e0,lit,dEven32);
        const auto& e1=blendLut[(i1<SpaceMaps::ringLutSize) ? i1 : SpaceMaps::ringLutSize];
        if (e1.keep5!=32u) dst[(k<<1)+1]=blendRingEntry<Native>(dst[(k<<1)+1],e1,lit,dOdd32);
    }
}

#if defined(__GNUC__) || defined(__clang__)
FAR_DAYLIGHT_IRAM __attribute__((noinline))
#endif
void drawRingQ16LitNative(std::uint16_t* dst,const SpaceMaps::RingBlendEntry* blendLut,
                          int pairsAndParity,int idxQ16,int dIdxQ16,int ddIdxQ16,std::uint32_t lit)
{
    drawRingQ16LitImpl<true>(dst,blendLut,pairsAndParity,idxQ16,dIdxQ16,ddIdxQ16,lit);
}

#if defined(__GNUC__) || defined(__clang__)
__attribute__((noinline))
#endif
void drawRingQ16LitSwapped(std::uint16_t* dst,const SpaceMaps::RingBlendEntry* blendLut,
                           int pairsAndParity,int idxQ16,int dIdxQ16,int ddIdxQ16,std::uint32_t lit)
{
    drawRingQ16LitImpl<false>(dst,blendLut,pairsAndParity,idxQ16,dIdxQ16,ddIdxQ16,lit);
}

template<bool Native>
FAR_DAYLIGHT_ALWAYS_INLINE void drawRingQ16RampImpl(std::uint16_t* dst,const SpaceMaps::RingBlendEntry* blendLut,
                                                    int pairsAndParity,int idxQ16,int dIdxQ16,int ddIdxQ16,
                                                    int litQ8,int dLitQ8)
{
    const int pairs=pairsAndParity>>1;
    const bool oddRow=(pairsAndParity&1)!=0;
    const std::uint32_t dEven32=ringDither32(oddRow ? 28u : 4u);
    const std::uint32_t dOdd32=ringDither32(oddRow ? 12u : 20u);
    if ((reinterpret_cast<std::uintptr_t>(dst)&3u)==0) {
        auto* out32=reinterpret_cast<SpaceU32*>(__builtin_assume_aligned(dst,4));
        auto* const endOut=out32+pairs;
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC unroll 1
#endif
        for (;out32<endOut;++out32) {
            const unsigned i0=static_cast<unsigned>(idxQ16>>16);
            idxQ16+=dIdxQ16; dIdxQ16+=ddIdxQ16;
            const unsigned i1=static_cast<unsigned>(idxQ16>>16);
            idxQ16+=dIdxQ16; dIdxQ16+=ddIdxQ16;
            const std::uint32_t la=static_cast<std::uint32_t>(litQ8)>>8;
            litQ8+=dLitQ8;
            const std::uint32_t lb=static_cast<std::uint32_t>(litQ8)>>8;
            litQ8+=dLitQ8;
            const auto& e0=blendLut[(i0<SpaceMaps::ringLutSize) ? i0 : SpaceMaps::ringLutSize];
            const auto& e1=blendLut[(i1<SpaceMaps::ringLutSize) ? i1 : SpaceMaps::ringLutSize];
            if ((e0.keep5&e1.keep5)==32u) continue;
            const std::uint32_t pair=*out32;
            const std::uint16_t p0=blendRingEntry<Native>(static_cast<std::uint16_t>(pair&0xffffu),e0,la,dEven32);
            const std::uint16_t p1=blendRingEntry<Native>(static_cast<std::uint16_t>(pair>>16),e1,lb,dOdd32);
            *out32=static_cast<std::uint32_t>(p0)|(static_cast<std::uint32_t>(p1)<<16);
        }
        return;
    }
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC unroll 1
#endif
    for (int k=0;k<pairs;++k) {
        const unsigned i0=static_cast<unsigned>(idxQ16>>16);
        idxQ16+=dIdxQ16; dIdxQ16+=ddIdxQ16;
        const unsigned i1=static_cast<unsigned>(idxQ16>>16);
        idxQ16+=dIdxQ16; dIdxQ16+=ddIdxQ16;
        const std::uint32_t la=static_cast<std::uint32_t>(litQ8)>>8;
        litQ8+=dLitQ8;
        const std::uint32_t lb=static_cast<std::uint32_t>(litQ8)>>8;
        litQ8+=dLitQ8;
        const auto& e0=blendLut[(i0<SpaceMaps::ringLutSize) ? i0 : SpaceMaps::ringLutSize];
        if (e0.keep5!=32u) dst[k<<1]=blendRingEntry<Native>(dst[k<<1],e0,la,dEven32);
        const auto& e1=blendLut[(i1<SpaceMaps::ringLutSize) ? i1 : SpaceMaps::ringLutSize];
        if (e1.keep5!=32u) dst[(k<<1)+1]=blendRingEntry<Native>(dst[(k<<1)+1],e1,lb,dOdd32);
    }
}

#if defined(__GNUC__) || defined(__clang__)
FAR_DAYLIGHT_IRAM __attribute__((noinline))
#endif
void drawRingQ16RampNative(std::uint16_t* dst,const SpaceMaps::RingBlendEntry* blendLut,
                           int pairsAndParity,int idxQ16,int dIdxQ16,int ddIdxQ16,int litQ8,int dLitQ8)
{
    drawRingQ16RampImpl<true>(dst,blendLut,pairsAndParity,idxQ16,dIdxQ16,ddIdxQ16,litQ8,dLitQ8);
}

#if defined(__GNUC__) || defined(__clang__)
__attribute__((noinline))
#endif
void drawRingQ16RampSwapped(std::uint16_t* dst,const SpaceMaps::RingBlendEntry* blendLut,
                            int pairsAndParity,int idxQ16,int dIdxQ16,int ddIdxQ16,int litQ8,int dLitQ8)
{
    drawRingQ16RampImpl<false>(dst,blendLut,pairsAndParity,idxQ16,dIdxQ16,ddIdxQ16,litQ8,dLitQ8);
}

template<bool Native>
FAR_DAYLIGHT_ALWAYS_INLINE void dispatchRingQ16Const(const RingRowCtx& rc,std::uint16_t* dst,int pairsAndParity,
                                                     int idxQ16,int dIdxQ16,int ddIdxQ16,std::uint32_t lit)
{
    const auto* slot=rc.ringSlot;
    if (lit==slot->bakedLitVal) {
        if constexpr (Native) drawRingQ16BakedNative(dst,slot->bakedLit.data(),pairsAndParity,idxQ16,dIdxQ16,ddIdxQ16);
        else drawRingQ16BakedSwapped(dst,slot->bakedLit.data(),pairsAndParity,idxQ16,dIdxQ16,ddIdxQ16);
    } else if (lit==slot->bakedUmbraVal) {
        if constexpr (Native) drawRingQ16BakedNative(dst,slot->bakedUmbra.data(),pairsAndParity,idxQ16,dIdxQ16,ddIdxQ16);
        else drawRingQ16BakedSwapped(dst,slot->bakedUmbra.data(),pairsAndParity,idxQ16,dIdxQ16,ddIdxQ16);
    } else {
        if constexpr (Native) drawRingQ16LitNative(dst,rc.blendLut,pairsAndParity,idxQ16,dIdxQ16,ddIdxQ16,lit);
        else drawRingQ16LitSwapped(dst,rc.blendLut,pairsAndParity,idxQ16,dIdxQ16,ddIdxQ16,lit);
    }
}

template<bool Native>
FAR_DAYLIGHT_ALWAYS_INLINE void shadeRingExactImpl(const RingRowCtx& rc,int xs,int xe,bool checkOcc)
{
    const auto& p=*rc.p;
    const Vec c=p.center, sun=p.sun, eqRight=p.eqRight, eqFwd=p.eqFwd, eqN=rc.eqN;
    const float absD=rc.absD, absDR=rc.absDR, nearR=rc.nearR;
    const float qy=rc.qy, wY=rc.wY, pUY=rc.pUY, pVY=rc.pVY, dY=rc.dY, sunYz=rc.sunYz;
    const float cU=p.ringCenterU, cV=p.ringCenterV, sunU=p.ringSunU, sunV=p.ringSunV;
    const float rInSq=p.rInRatioSq, rOutSq=p.rOutRatioSq, invScale=p.invRingRatioSqScale;
    const float baseLight=p.ringBaseLight, shell=p.shell;
    const auto* blendLut=rc.blendLut;
    auto* row=rc.row;
    const std::uint32_t dEven32=ringDither32(rc.oddRow ? 28u : 4u);
    const std::uint32_t dOdd32=ringDither32(rc.oddRow ? 12u : 20u);

    const bool constPhase=(xe-xs<=8);
    float sharedPhase=0.90f;
    if (constPhase && xs<xe) {
        const float rxM=(0.5f*static_cast<float>(xs+xe)-width*0.5f)*pixelAngle;
        const float sdot=rxM*sun.x+sunYz;
        if (sdot>0.0f) sharedPhase=0.90f+0.18f*sdot*invSqrt(rxM*rxM+qy);
    }
    for (int x=xs;x<xe;++x) {
        const float rx=(static_cast<float>(x)+0.5f-width*0.5f)*pixelAngle;
        const float w=rx*eqN.x+wY;
        if (w<=1e-6f) continue;
        const float tR=absDR*fastRecipPos(w);
        if (tR<=nearR) continue;
        const float u=(rx*eqRight.x+pUY)*tR-cU, v=(rx*eqFwd.x+pVY)*tR-cV;
        const float rSq=u*u+v*v;
        if (rSq<rInSq || rSq>rOutSq) continue;
        const float q=rx*rx+qy;
        if (checkOcc && x>=rc.atmX0 && x<rc.atmX1) {
            const float d=rx*c.x+dY;
            if (d>0.0f && absD*q>d*w && d*d+shell*q>0.0f) continue;
        }
        const auto& e=blendLut[std::clamp(static_cast<int>((rSq-rInSq)*invScale),0,SpaceMaps::ringLutSize-1)];
        if (e.keep5==32u) continue;
        const float sunProj=u*sunU+v*sunV;
        const float sunLit=(sunProj<0.0f)
            ? (0.06f+0.94f*smooth(0.93f,1.07f,std::max(0.0f,rSq-sunProj*sunProj))) : 1.0f;
        float phase=sharedPhase;
        if (!constPhase) {
            const float sdot=rx*sun.x+sunYz;
            phase=sdot>0.0f ? (0.90f+0.18f*sdot*invSqrt(q)) : 0.90f;
        }
        const float litF=std::clamp((0.05f+baseLight*sunLit)*phase,0.04f,1.0f);
        row[x]=blendRingEntry<Native>(row[x],e,static_cast<std::uint32_t>(litF*256.0f),(x&1) ? dOdd32 : dEven32);
    }
}

#if defined(__GNUC__) || defined(__clang__)
__attribute__((noinline))
#endif
void shadeRingExactNative(const RingRowCtx& rc,int xs,int xe,bool checkOcc)
{
    shadeRingExactImpl<true>(rc,xs,xe,checkOcc);
}

#if defined(__GNUC__) || defined(__clang__)
__attribute__((noinline))
#endif
void shadeRingExactSwapped(const RingRowCtx& rc,int xs,int xe,bool checkOcc)
{
    shadeRingExactImpl<false>(rc,xs,xe,checkOcc);
}

template<bool Native>
FAR_DAYLIGHT_ALWAYS_INLINE void shadeRingExact(const RingRowCtx& rc,int xs,int xe,bool checkOcc)
{
    if constexpr (Native) shadeRingExactNative(rc,xs,xe,checkOcc);
    else shadeRingExactSwapped(rc,xs,xe,checkOcc);
}

inline std::uint32_t ringPenumbraLit(float u,float v,float rSq,float sunU,float sunV,
                                     float baseLitPhase,float sunLitPhase,std::uint32_t litFull)
{
    const float sp=u*sunU+v*sunV;
    if (sp>=0.0f) return litFull;
    const float sl=0.06f+0.94f*smooth(0.93f,1.07f,std::max(0.0f,rSq-sp*sp));
    return static_cast<std::uint32_t>(std::clamp(baseLitPhase+sunLitPhase*sl,0.04f,1.0f)*256.0f);
}

#if defined(__GNUC__) || defined(__clang__)
template<bool Native>
__attribute__((noinline))
#else
template<bool Native>
#endif
void drawRingSpanPenumbra(const RingRowCtx& rc,const RingSpanDesc& sp,float invLen,
                          int idxQ16,int dIdxQ16,int ddIdxQ16)
{
    const auto& p=*rc.p;
    const int bx=sp.bx, len=sp.len;
    const float au0=sp.au0, av0=sp.av0, arSq=sp.arSq;
    const float bu0=sp.bu0, bv0=sp.bv0, brSq=sp.brSq;
    const bool hasMid=sp.hasMid;
    const float mu0=sp.mu0, mv0=sp.mv0, mrSq=sp.mrSq;
    const float sunU=p.ringSunU, sunV=p.ringSunV;
    const float duS=bu0-au0, dvS=bv0-av0;
    const float rxM=sp.rxa+static_cast<float>(len-1)*(0.5f*pixelAngle);
    const float sdot=rc.rowConstPhase ? -1.0f : (rxM*p.sun.x+rc.sunYz);
    const float phase=sdot>0.0f ? (0.90f+0.18f*sdot*invSqrt(rxM*rxM+rc.qy)) : 0.90f;
    const float baseLitPhase=0.05f*phase, sunLitPhase=p.ringBaseLight*phase;
    const std::uint32_t litConst=static_cast<std::uint32_t>(std::clamp(
        baseLitPhase+sunLitPhase,0.04f,1.0f)*256.0f);
    // Penumbra transition: sample endpoints + midpoint; smooth ramps dispatch into IRAM integer Q8 ramp.
    const std::uint32_t l0=ringPenumbraLit(au0,av0,arSq,sunU,sunV,baseLitPhase,sunLitPhase,litConst);
    const float mu=hasMid ? mu0 : (0.5f*(au0+bu0));
    const float mv=hasMid ? mv0 : (0.5f*(av0+bv0));
    const float mSq=hasMid ? mrSq : (mu*mu+mv*mv);
    const std::uint32_t lM=ringPenumbraLit(mu,mv,mSq,sunU,sunV,baseLitPhase,sunLitPhase,litConst);
    const std::uint32_t l1=ringPenumbraLit(bu0,bv0,brSq,sunU,sunV,baseLitPhase,sunLitPhase,litConst);
    const bool smallSpan=(duS*duS+dvS*dvS<0.25f);
    if (smallSpan && l0==lM && lM==l1) {
        dispatchRingQ16Const<Native>(rc,rc.row+bx,len|rc.oddRow,idxQ16,dIdxQ16,ddIdxQ16,l0);
        return;
    }
    if (smallSpan &&
        std::abs(static_cast<int>(lM)-static_cast<int>(l0))<=48 &&
        std::abs(static_cast<int>(l1)-static_cast<int>(lM))<=48) {
        const int errMid=std::abs(static_cast<int>(l0+l1)-2*static_cast<int>(lM));
        if (errMid<=6) {
            const int fullScale=(len==32) ? 8 : ((len==16) ? 16 : ((len==8) ? 32 : 64));
            const int dLit=(static_cast<int>(l1)-static_cast<int>(l0))*fullScale;
            if constexpr (Native) {
                drawRingQ16RampNative(rc.row+bx,rc.blendLut,len|rc.oddRow,idxQ16,dIdxQ16,ddIdxQ16,
                                      static_cast<int>(l0)<<8,dLit);
            } else {
                drawRingQ16RampSwapped(rc.row+bx,rc.blendLut,len|rc.oddRow,idxQ16,dIdxQ16,ddIdxQ16,
                                       static_cast<int>(l0)<<8,dLit);
            }
            return;
        }
        if (errMid<=24) {
            const int halfLen=len>>1;
            const int stepScale=(len==32) ? 16 : ((len==16) ? 32 : ((len==8) ? 64 : 128));
            const int dLitA=(static_cast<int>(lM)-static_cast<int>(l0))*stepScale;
            const int dLitB=(static_cast<int>(l1)-static_cast<int>(lM))*stepScale;
            const int idxMid=static_cast<int>(
                static_cast<std::int64_t>(idxQ16)+
                static_cast<std::int64_t>(halfLen)*static_cast<std::int64_t>(dIdxQ16)+
                static_cast<std::int64_t>((halfLen*(halfLen-1))>>1)*static_cast<std::int64_t>(ddIdxQ16));
            const int dIdxMid=static_cast<int>(
                static_cast<std::int64_t>(dIdxQ16)+
                static_cast<std::int64_t>(halfLen)*static_cast<std::int64_t>(ddIdxQ16));
            if constexpr (Native) {
                drawRingQ16RampNative(rc.row+bx,rc.blendLut,halfLen|rc.oddRow,idxQ16,dIdxQ16,ddIdxQ16,
                                      static_cast<int>(l0)<<8,dLitA);
                drawRingQ16RampNative(rc.row+bx+halfLen,rc.blendLut,halfLen|rc.oddRow,idxMid,dIdxMid,ddIdxQ16,
                                      static_cast<int>(lM)<<8,dLitB);
            } else {
                drawRingQ16RampSwapped(rc.row+bx,rc.blendLut,halfLen|rc.oddRow,idxQ16,dIdxQ16,ddIdxQ16,
                                       static_cast<int>(l0)<<8,dLitA);
                drawRingQ16RampSwapped(rc.row+bx+halfLen,rc.blendLut,halfLen|rc.oddRow,idxMid,dIdxMid,ddIdxQ16,
                                       static_cast<int>(lM)<<8,dLitB);
            }
            return;
        }
    }
    if (hasMid) {
        shadeRingExact<Native>(rc,bx,bx+len,false);
        return;
    }
    const int pairs=len>>1;
    const std::uint32_t dEven32=ringDither32(rc.oddRow ? 28u : 4u);
    const std::uint32_t dOdd32=ringDither32(rc.oddRow ? 12u : 20u);
    const std::uint16_t bgEncoded=encodeColor<Native>(spaceColor);
    const std::uint32_t bgPair=static_cast<std::uint32_t>(bgEncoded)|(static_cast<std::uint32_t>(bgEncoded)<<16);
    auto* dst=rc.row+bx;
    SpaceU32* out32=((reinterpret_cast<std::uintptr_t>(dst)&3u)==0)
        ? reinterpret_cast<SpaceU32*>(__builtin_assume_aligned(dst,4)) : nullptr;
    const auto* blendLut=rc.blendLut;
    const float du=duS*invLen, dv=dvS*invLen;
    float pu=au0, pv=av0;
    std::uint32_t lCur=l0;
    for (int k=0;k<pairs;++k) {
        const unsigned i0=static_cast<unsigned>(idxQ16>>16);
        idxQ16+=dIdxQ16; dIdxQ16+=ddIdxQ16;
        const unsigned i1=static_cast<unsigned>(idxQ16>>16);
        idxQ16+=dIdxQ16; dIdxQ16+=ddIdxQ16;
        const float nu=pu+2.0f*du, nv=pv+2.0f*dv;
        const std::uint32_t lNext=ringPenumbraLit(nu,nv,nu*nu+nv*nv,sunU,sunV,baseLitPhase,sunLitPhase,litConst);
        const auto& e0=blendLut[(i0<SpaceMaps::ringLutSize) ? i0 : SpaceMaps::ringLutSize];
        const auto& e1=blendLut[(i1<SpaceMaps::ringLutSize) ? i1 : SpaceMaps::ringLutSize];
        if ((e0.keep5&e1.keep5)!=32u) {
            const std::uint32_t lMid=(std::abs(static_cast<int>(lNext)-static_cast<int>(lCur))>48)
                ? ringPenumbraLit(pu+du,pv+dv,(pu+du)*(pu+du)+(pv+dv)*(pv+dv),
                                  sunU,sunV,baseLitPhase,sunLitPhase,litConst)
                : ((lCur+lNext)>>1);
            writeRingPair<Native>(dst,out32,k,k<<1,e0,lCur,e1,lMid,dEven32,dOdd32,bgPair);
        }
        pu=nu; pv=nv; lCur=lNext;
    }
}

template<bool Native>
FAR_DAYLIGHT_ALWAYS_INLINE void drawRingSpanImpl(const RingRowCtx& rc,const RingSpanDesc& sp)
{
    const auto& p=*rc.p;
    const int bx=sp.bx, len=sp.len;
    const float au0=sp.au0, av0=sp.av0, arSq=sp.arSq;
    const float bu0=sp.bu0, bv0=sp.bv0, brSq=sp.brSq;
    const bool hasMid=sp.hasMid;
    const float mu0=sp.mu0, mv0=sp.mv0, mrSq=sp.mrSq;
    const float rInSq=p.rInRatioSq, rOutSqQuadLimit=p.rOutRatioSq*4.0f;
    if (!rc.q16Safe || arSq>=rOutSqQuadLimit || brSq>=rOutSqQuadLimit || (hasMid && mrSq>=rOutSqQuadLimit)) {
        shadeRingExact<Native>(rc,bx,bx+len,false);
        return;
    }
    const float sunU=p.ringSunU, sunV=p.ringSunV;
    const float s0=au0*sunU+av0*sunV, s1=bu0*sunU+bv0*sunV;
    const float duS=bu0-au0, dvS=bv0-av0;
    bool fullLit=false, fullUmbra=false;
    if (!hasMid) {
        if (s0>=0.0f && s1>=0.0f) {
            fullLit=true;
        } else {
            const float f0=arSq-s0*s0, f1=brSq-s1*s1;
            if (f0>=1.075f && f1>=1.075f) {
                const float dsS=s1-s0;
                const float dF0=au0*duS+av0*dvS-s0*dsS;
                const float aF=duS*duS+dvS*dvS-dsS*dsS;
                fullLit=(dF0>=0.0f || dF0+aF<=0.0f || (f0-1.075f)*aF>=dF0*dF0);
            }
            fullUmbra=!fullLit && (s0<0.0f && s1<0.0f) && (f0<0.93f) && (f1<0.93f);
        }
    } else {
        const float sM=mu0*sunU+mv0*sunV;
        if (s0>=0.0f && sM>=0.0f && s1>=0.0f) {
            fullLit=true;
        } else {
            const float cS0=au0*sunV-av0*sunU, cSM=mu0*sunV-mv0*sunU, cS1=bu0*sunV-bv0*sunU;
            fullLit=(cS0>1.045f && cSM>1.045f && cS1>1.045f) ||
                    (cS0<-1.045f && cSM<-1.045f && cS1<-1.045f);
            if (!fullLit && s0<0.0f && sM<0.0f && s1<0.0f) {
                const float f0=arSq-s0*s0, fM=mrSq-sM*sM, f1=brSq-s1*s1;
                fullUmbra=(f0<0.93f) && (fM<0.93f) && (f1<0.93f);
            }
        }
    }
    const float invLen=(len==32) ? 0.03125f : ((len==16) ? 0.0625f : ((len==8) ? 0.125f : 0.25f));
    const float sScale=rc.invRingScaleQ16;
    const float idxF0=(arSq-rInSq)*sScale;
    int idxQ16=(idxF0<0.0f) ? (static_cast<int>(idxF0)-1) : static_cast<int>(idxF0);
    int dIdxQ16, ddIdxQ16;
    if (!hasMid) {
        const float du=duS*invLen, dv=dvS*invLen;
        const float dStepSq=du*du+dv*dv;
        dIdxQ16=static_cast<int>((2.0f*(au0*du+av0*dv)+dStepSq)*sScale);
        ddIdxQ16=static_cast<int>(2.0f*dStepSq*sScale);
    } else {
        // 3-point Lagrange quadratic fit P(t) through (0, r0Sq), (0.5, rMSq), (1, r1Sq) captures perspective r^2 curvature.
        const float c2=2.0f*(arSq-2.0f*mrSq+brSq);
        const float c1=-3.0f*arSq+4.0f*mrSq-brSq;
        const float dt2=invLen*invLen;
        dIdxQ16=static_cast<int>((c1*invLen+c2*dt2)*sScale);
        ddIdxQ16=static_cast<int>((2.0f*c2*dt2)*sScale);
    }
    if (fullLit || fullUmbra) {
        if (rc.rowConstPhase) {
            const auto* lut=fullUmbra ? rc.ringSlot->bakedUmbra.data() : rc.ringSlot->bakedLit.data();
            if constexpr (Native) drawRingQ16BakedNative(rc.row+bx,lut,len|rc.oddRow,idxQ16,dIdxQ16,ddIdxQ16);
            else drawRingQ16BakedSwapped(rc.row+bx,lut,len|rc.oddRow,idxQ16,dIdxQ16,ddIdxQ16);
            return;
        }
        const float rxM=sp.rxa+static_cast<float>(len-1)*(0.5f*pixelAngle);
        const float sdot=rxM*p.sun.x+rc.sunYz;
        const float phase=sdot>0.0f ? (0.90f+0.18f*sdot*invSqrt(rxM*rxM+rc.qy)) : 0.90f;
        const std::uint32_t litConst=static_cast<std::uint32_t>(std::clamp(
            (0.05f+p.ringBaseLight*(fullUmbra ? 0.06f : 1.0f))*phase,0.04f,1.0f)*256.0f);
        dispatchRingQ16Const<Native>(rc,rc.row+bx,len|rc.oddRow,idxQ16,dIdxQ16,ddIdxQ16,litConst);
        return;
    }
    drawRingSpanPenumbra<Native>(rc,sp,invLen,idxQ16,dIdxQ16,ddIdxQ16);
}

#if defined(__GNUC__) || defined(__clang__)
FAR_DAYLIGHT_IRAM __attribute__((noinline))
#endif
void drawRingSpanNative(const RingRowCtx& rc,const RingSpanDesc& sp)
{
    drawRingSpanImpl<true>(rc,sp);
}

#if defined(__GNUC__) || defined(__clang__)
__attribute__((noinline))
#endif
void drawRingSpanSwapped(const RingRowCtx& rc,const RingSpanDesc& sp)
{
    drawRingSpanImpl<false>(rc,sp);
}

template<bool Native>
FAR_DAYLIGHT_ALWAYS_INLINE void drawRingSpan(const RingRowCtx& rc,const RingSpanDesc& sp)
{
    if constexpr (Native) drawRingSpanNative(rc,sp);
    else drawRingSpanSwapped(rc,sp);
}

template<bool Native>
void renderRing(const PlanetSetup& p,const SpaceMaps::RingLutSlot* ringSlot,
                std::uint16_t* dst,int stripY0,int stripY1,int yOffset)
{
    if (!p.ringVisible || !ringSlot || p.ringBox.bottom<=stripY0 || p.ringBox.top>=stripY1) return;
    const SpaceMaps::RingBlendEntry* blendLut=ringSlot->blend.data();
    const float planeD=p.planeD;
    if (std::abs(planeD)<1e-5f) return;
    const int y0=std::max(stripY0,p.ringBox.top), y1=std::min(stripY1,p.ringBox.bottom);
    const int x0=p.ringBox.left, x1=p.ringBox.right;
    if (y0>=y1 || x0>=x1) return;

    // Single-pass perspective ring renderer in ring-plane coordinates (u, v) = (pU, pV) * (absDR / w) - (cU, cV).
    // Conservative O(1) per-scanline bounds clip to w in (0, maxW) and r <= rOut and skip empty inner-hole /
    // behind-planet spans (for all qa); 32/16/8/4-px blocks evaluate per-pixel r^2 via Q16 2nd-order differencing
    // (affine or 3-point Lagrange quadratic) with pre-baked IRAM compositing and zero crest flattening.
    const Vec c=p.center, sun=p.sun, eqRight=p.eqRight, eqFwd=p.eqFwd;
    const Vec eqN=p.eqUp*(planeD>0.0f ? 1.0f : -1.0f);
    const float absD=std::abs(planeD), invR=p.inverseRadius;
    const float absDR=absD*invR, nearR=nearPlane*invR, maxW=absDR*(1.0f/nearR)*1.0001f;
    const float shell=p.shell, qa=c.x*c.x+shell;
    const float cU=p.ringCenterU, cV=p.ringCenterV;
    const float rInSq=p.rInRatioSq, rOutSq=p.rOutRatioSq, rOutSqQuadLimit=rOutSq*4.0f;
    const bool q16Safe=(rOutSqQuadLimit*p.invRingRatioSqScale<4096.0f);

    const float au=eqRight.x*absDR-cU*eqN.x, av=eqFwd.x*absDR-cV*eqN.x;
    const float aUV=au*au+av*av, aW=eqN.x*eqN.x;
    const float aOut=aUV-rOutSq*aW, aIn=aUV-rInSq*aW;
    const float invEqX=(std::abs(eqN.x)>1e-8f) ? (1.0f/eqN.x) : 0.0f;
    const float invAOut=(std::abs(aOut)>1e-8f) ? (1.0f/aOut) : 0.0f;
    const float invAIn=(aIn>1e-8f) ? (1.0f/aIn) : 0.0f;
    const float invQa=(std::abs(qa)>1e-6f) ? (1.0f/qa) : 0.0f;
    constexpr float kBlockSpan8=7.0f*pixelAngle;
    constexpr float kBlockSpan16=15.0f*pixelAngle;
    constexpr float kBlockSpan32=31.0f*pixelAngle;
    // Exact quadratic sagitta of h(rx) = aH*rx^2 + bH*rx + cH over L is 0.25*|aH|*L^2.
    constexpr float kSagFactor8=0.26f*kBlockSpan8*kBlockSpan8;
    constexpr float kSagFactor16=0.26f*kBlockSpan16*kBlockSpan16;
    constexpr float kSagFactor32=0.26f*kBlockSpan32*kBlockSpan32;
    const float aH=absD-c.x*eqN.x;
    const float invAH=(aH>1e-8f) ? (1.0f/aH) : 0.0f;
    const float sagHPos8=std::max(0.0f,aH)*kSagFactor8;
    const float sagHNeg8=std::max(0.0f,-aH)*kSagFactor8;
    const float sagHPos16=std::max(0.0f,aH)*kSagFactor16;
    const float sagHNeg16=std::max(0.0f,-aH)*kSagFactor16;
    const float sagHPos32=std::max(0.0f,aH)*kSagFactor32;
    const float sagHNeg32=std::max(0.0f,-aH)*kSagFactor32;

    RingRowCtx rc{};
    rc.p=&p;
    rc.ringSlot=ringSlot;
    rc.blendLut=blendLut;
    rc.eqN=eqN;
    rc.absD=absD;
    rc.absDR=absDR;
    rc.nearR=nearR;
    rc.invRingScaleQ16=p.invRingRatioSqScale*65536.0f;
    rc.q16Safe=q16Safe;

    auto evalEnd=[&](float we,float pUe,float pVe,float& ue,float& ve,float& rSqe) -> bool {
        if (we<=1e-6f || we>=maxW) return false;
        const float tR=absDR*fastRecipPos(we);
        if (tR<=nearR) return false;
        ue=pUe*tR-cU; ve=pVe*tR-cV; rSqe=ue*ue+ve*ve;
        return true;
    };

    for (int y=y0;y<y1;++y) {
        const float ry=(height*0.5f-(static_cast<float>(y)+0.5f))*pixelAngle;
        const float qy=ry*ry+1.0f;
        const float wY=ry*eqN.y+eqN.z;

        // O(1) clip to forward ray-plane interval 1e-6 < w(x) < maxW.
        int rowX0=x0, rowX1=x1;
        if (invEqX==0.0f) {
            if (wY<=1e-6f || wY>=maxW) continue;
        } else {
            float rxLo=(1e-6f-wY)*invEqX, rxHi=(maxW-wY)*invEqX;
            if (rxLo>rxHi) std::swap(rxLo,rxHi);
            const float xLo=rxToPixelClamped(rxLo), xHi=rxToPixelClamped(rxHi);
            rowX0=std::clamp(fastFloorInt(xLo)-1,x0,x1);
            rowX1=std::clamp(fastCeilInt(xHi)+2,rowX0,x1);
            if (rowX0>=rowX1) continue;
        }

        const float pUY=ry*eqRight.y+eqRight.z, pVY=ry*eqFwd.y+eqFwd.z;
        int skipA0=0, skipA1=0, skipB0=0, skipB1=0;
        if (rowX1-rowX0>32) {
            // Conservative O(1) clip to outer ring circle r^2 <= rOutSq and strict inner-hole / hyperbola skips.
            const float bu=pUY*absDR-cU*wY, bv=pVY*absDR-cV*wY;
            const float bUV=au*bu+av*bv, cUV=bu*bu+bv*bv;
            const float bW=eqN.x*wY, cW=wY*wY;
            const float bOut=bUV-rOutSq*bW, cOut=cUV-rOutSq*cW;
            float rLo=0.0f, rHi=0.0f;
            if (aOut>1e-8f) {
                if (!solveQuadHalfB(aOut,invAOut,bOut,cOut,true,rLo,rHi)) continue;
                rowX0=std::max(rowX0,fastFloorInt(rxToPixelClamped(rLo))-2);
                rowX1=std::min(rowX1,fastCeilInt(rxToPixelClamped(rHi))+3);
                if (rowX0>=rowX1) continue;
            } else if (aOut<-1e-8f) {
                if (solveQuadHalfB(aOut,invAOut,bOut,cOut,false,rLo,rHi)) {
                    skipA0=std::clamp(fastCeilInt(rxToPixelClamped(rLo))+2,rowX0,rowX1);
                    skipA1=std::clamp(fastFloorInt(rxToPixelClamped(rHi))-2,skipA0,rowX1);
                }
            }
            if (aIn>1e-8f) {
                const float bIn=bUV-rInSq*bW, cIn=cUV-rInSq*cW;
                if (solveQuadHalfB(aIn,invAIn,bIn,cIn,false,rLo,rHi)) {
                    skipB0=std::clamp(fastCeilInt(rxToPixelClamped(rLo))+2,rowX0,rowX1);
                    skipB1=std::clamp(fastFloorInt(rxToPixelClamped(rHi))-2,skipB0,rowX1);
                }
            }
        }

        const float dY=ry*c.y+c.z, sunYz=ry*sun.y+sun.z;
        int atmX0=0, atmX1=0, atmIn0=0, atmIn1=0, occX0=0, occX1=0;
        if (p.visible && y>=p.box.top && y<p.box.bottom) {
            if (shell<-1e-6f && qa<-1e-6f) {
                float rLo=0.0f, rHi=0.0f;
                if (solveQuadHalfB(qa,invQa,c.x*dY,dY*dY+shell*qy,true,rLo,rHi)) {
                    if (0.5f*(rLo+rHi)*c.x+dY>0.0f) {
                        const float xL=rxToPixelClamped(rLo);
                        const float xR=rxToPixelClamped(rHi);
                        atmX0=std::clamp(fastFloorInt(xL)-1,p.box.left,p.box.right);
                        atmX1=std::clamp(fastCeilInt(xR)+2,atmX0,p.box.right);
                        atmIn0=std::max(std::max(rowX0,p.box.left),fastCeilInt(xL)+1);
                        atmIn1=std::min(std::min(rowX1,p.box.right),fastFloorInt(xR)-1);
                    }
                }
            } else if (shell<-1e-6f && qa>1e-6f) {
                float rLo=0.0f, rHi=0.0f;
                if (solveQuadHalfB(qa,invQa,c.x*dY,dY*dY+shell*qy,false,rLo,rHi)) {
                    if (c.x>0.0f) {
                        const float xEdge=rxToPixelClamped(rHi);
                        atmX0=std::clamp(fastFloorInt(xEdge)-1,p.box.left,p.box.right);
                        atmX1=p.box.right;
                        atmIn0=std::clamp(fastCeilInt(xEdge)+1,
                                          std::max(rowX0,p.box.left),std::min(rowX1,p.box.right));
                        atmIn1=std::min(rowX1,p.box.right);
                    } else {
                        const float xEdge=rxToPixelClamped(rLo);
                        atmX0=p.box.left;
                        atmX1=std::clamp(fastCeilInt(xEdge)+2,p.box.left,p.box.right);
                        atmIn0=std::max(rowX0,p.box.left);
                        atmIn1=std::clamp(fastFloorInt(xEdge)-1,
                                          atmIn0,std::min(rowX1,p.box.right));
                    }
                } else {
                    atmX0=p.box.left;
                    atmX1=p.box.right;
                }
            } else {
                atmX0=p.box.left;
                atmX1=p.box.right;
            }
            if (atmIn0<atmIn1) {
                const float rxA=(static_cast<float>(atmIn0)+0.5f-width*0.5f)*pixelAngle;
                const float rxB=(static_cast<float>(atmIn1-1)+0.5f-width*0.5f)*pixelAngle;
                if (rxA*c.x+dY>0.0f && rxB*c.x+dY>0.0f) {
                    const float bH=-(c.x*wY+dY*eqN.x), cH=absD*qy-dY*wY;
                    if ((aH*rxA+bH)*rxA+cH>1e-4f && (aH*rxB+bH)*rxB+cH>1e-4f) {
                        const float rxV=(invAH!=0.0f) ? (-0.5f*bH*invAH) : rxA;
                        if (invAH==0.0f || rxV<=rxA || rxV>=rxB || (0.5f*bH*rxV+cH)>1e-4f) {
                            occX0=atmIn0; occX1=atmIn1;
                        }
                    }
                } else {
                    atmIn0=atmIn1=0;
                }
            }
        }
        if (occX0<=rowX0 && occX1>=rowX1) continue;
        const bool rowHasAtm=(atmX0<atmX1);
        rc.row=dst+(y-yOffset)*width;
        rc.qy=qy;
        rc.wY=wY;
        rc.pUY=pUY;
        rc.pVY=pVY;
        rc.dY=dY;
        rc.sunYz=sunYz;
        rc.atmX0=atmX0;
        rc.atmX1=atmX1;
        rc.oddRow=y&1;
        const float rxMin=(static_cast<float>(rowX0)+0.5f-width*0.5f)*pixelAngle;
        const float rxMax=(static_cast<float>(rowX1-1)+0.5f-width*0.5f)*pixelAngle;
        rc.rowConstPhase=(rxMin*sun.x+sunYz<=0.0f && rxMax*sun.x+sunYz<=0.0f);

        if (rowX1-rowX0<=32) {
            shadeRingExact<Native>(rc,rowX0,rowX1,rowHasAtm);
            continue;
        }
        int x=rowX0;
        if (x&1) { shadeRingExact<Native>(rc,x,x+1,rowHasAtm); ++x; }

        auto drawSeg4=[&](int bx,float rxa,float wa,float au0,float av0,float arSq,
                          float wb,float bu0,float bv0,float brSq) {
            const float dw=std::abs(wb-wa), minW=std::min(wa,wb);
            if (dw<=0.11f*minW) {
                drawRingSpan<Native>(rc,{rxa,au0,av0,arSq,bu0,bv0,brSq,0.0f,0.0f,0.0f,bx,4,false});
            } else if (dw<=0.50f*minW) {
                const float rx2=rxa+2.0f*pixelAngle;
                float u2=0.0f, v2=0.0f, r2Sq=0.0f;
                if (evalEnd(rx2*eqN.x+wY,rx2*eqRight.x+pUY,rx2*eqFwd.x+pVY,u2,v2,r2Sq)) {
                    drawRingSpan<Native>(rc,{rxa,au0,av0,arSq,bu0,bv0,brSq,u2,v2,r2Sq,bx,4,true});
                } else {
                    shadeRingExact<Native>(rc,bx,bx+4,false);
                }
            } else {
                shadeRingExact<Native>(rc,bx,bx+4,false);
            }
        };

        auto drawSeg8=[&](int bx,float rxa,float wa,bool oka,float au0,float av0,float arSq,
                          float wb,bool okb,float bu0,float bv0,float brSq) {
            if (!oka && !okb) {
                if (!((wa<=1e-6f && wb<=1e-6f) || (wa>=maxW && wb>=maxW))) shadeRingExact<Native>(rc,bx,bx+8,rowHasAtm);
                return;
            }
            if (!(oka && okb)) {
                shadeRingExact<Native>(rc,bx,bx+8,rowHasAtm);
                return;
            }
            if (arSq<rInSq && brSq<rInSq) return;
            if (arSq>rOutSq && brSq>rOutSq) {
                const float du=bu0-au0, dv=bv0-av0, cr=au0*bv0-av0*bu0;
                if (au0*du+av0*dv>=0.0f || bu0*du+bv0*dv<=0.0f ||
                    (arSq<1e12f && brSq<1e12f && cr*cr>rOutSq*(du*du+dv*dv))) return;
            }
            if (rowHasAtm && bx+8>atmX0 && bx<atmX1) {
                const float rx7=rxa+kBlockSpan8;
                const float d0=rxa*c.x+dY, q0=rxa*rxa+qy, h0=absD*q0-d0*wa;
                const float w7=rx7*eqN.x+wY, d7=rx7*c.x+dY, q7=rx7*rx7+qy, h7=absD*q7-d7*w7;
                if (bx>=atmIn0 && bx+8<=atmIn1 && h0>sagHPos8 && h7>sagHPos8) return;
                if (!(h0<=-sagHNeg8 && h7<=-sagHNeg8)) {
                    shadeRingExact<Native>(rc,bx,bx+8,true);
                    return;
                }
            }
            const float dw=std::abs(wb-wa), minW=std::min(wa,wb);
            if (dw<=0.10f*minW) {
                drawRingSpan<Native>(rc,{rxa,au0,av0,arSq,bu0,bv0,brSq,0.0f,0.0f,0.0f,bx,8,false});
            } else {
                const float rxM=rxa+4.0f*pixelAngle;
                const float wM=rxM*eqN.x+wY, pUM=rxM*eqRight.x+pUY, pVM=rxM*eqFwd.x+pVY;
                float uM=0.0f, vM=0.0f, rMSq=0.0f;
                if (evalEnd(wM,pUM,pVM,uM,vM,rMSq)) {
                    if (dw<=0.50f*minW) {
                        drawRingSpan<Native>(rc,{rxa,au0,av0,arSq,bu0,bv0,brSq,uM,vM,rMSq,bx,8,true});
                    } else {
                        drawSeg4(bx,rxa,wa,au0,av0,arSq,wM,uM,vM,rMSq);
                        drawSeg4(bx+4,rxM,wM,uM,vM,rMSq,wb,bu0,bv0,brSq);
                    }
                } else {
                    shadeRingExact<Native>(rc,bx,bx+8,false);
                }
            }
        };

        auto drawSeg16=[&](int bx,float rxa,float wa,bool oka,float au0,float av0,float arSq,
                           float wb,bool okb,float bu0,float bv0,float brSq) {
            if (!oka && !okb) {
                if (!((wa<=1e-6f && wb<=1e-6f) || (wa>=maxW && wb>=maxW))) shadeRingExact<Native>(rc,bx,bx+16,rowHasAtm);
                return;
            }
            if (oka && okb) {
                if (arSq<rInSq && brSq<rInSq) return;
                if (arSq>rOutSq && brSq>rOutSq) {
                    const float du=bu0-au0, dv=bv0-av0, cr=au0*bv0-av0*bu0;
                    if (au0*du+av0*dv>=0.0f || bu0*du+bv0*dv<=0.0f ||
                        (arSq<1e12f && brSq<1e12f && cr*cr>rOutSq*(du*du+dv*dv))) return;
                }
                bool split8=false;
                if (rowHasAtm && bx+16>atmX0 && bx<atmX1) {
                    const float rx15=rxa+kBlockSpan16;
                    const float d0=rxa*c.x+dY, q0=rxa*rxa+qy, h0=absD*q0-d0*wa;
                    const float w15=rx15*eqN.x+wY, d15=rx15*c.x+dY, q15=rx15*rx15+qy, h15=absD*q15-d15*w15;
                    if (bx>=atmIn0 && bx+16<=atmIn1 && h0>sagHPos16 && h15>sagHPos16) return;
                    if (!(h0<=-sagHNeg16 && h15<=-sagHNeg16)) split8=true;
                }
                const float dw=std::abs(wb-wa), minW=std::min(wa,wb);
                if (!split8 && dw<=0.08f*minW) {
                    drawRingSpan<Native>(rc,{rxa,au0,av0,arSq,bu0,bv0,brSq,0.0f,0.0f,0.0f,bx,16,false});
                    return;
                }
                const float rxM=rxa+8.0f*pixelAngle;
                const float wM=rxM*eqN.x+wY, pUM=rxM*eqRight.x+pUY, pVM=rxM*eqFwd.x+pVY;
                float uM=0.0f, vM=0.0f, rMSq=0.0f;
                const bool okM=evalEnd(wM,pUM,pVM,uM,vM,rMSq);
                if (!split8 && okM && dw<=0.45f*minW) {
                    drawRingSpan<Native>(rc,{rxa,au0,av0,arSq,bu0,bv0,brSq,uM,vM,rMSq,bx,16,true});
                    return;
                }
                drawSeg8(bx,rxa,wa,oka,au0,av0,arSq,wM,okM,uM,vM,rMSq);
                drawSeg8(bx+8,rxM,wM,okM,uM,vM,rMSq,wb,okb,bu0,bv0,brSq);
                return;
            }
            const float rxM=rxa+8.0f*pixelAngle;
            const float wM=rxM*eqN.x+wY, pUM=rxM*eqRight.x+pUY, pVM=rxM*eqFwd.x+pVY;
            float uM=0.0f, vM=0.0f, rMSq=0.0f;
            const bool okM=evalEnd(wM,pUM,pVM,uM,vM,rMSq);
            drawSeg8(bx,rxa,wa,oka,au0,av0,arSq,wM,okM,uM,vM,rMSq);
            drawSeg8(bx+8,rxM,wM,okM,uM,vM,rMSq,wb,okb,bu0,bv0,brSq);
        };

        float rx0=(static_cast<float>(x)+0.5f-width*0.5f)*pixelAngle;
        float w0=rx0*eqN.x+wY, pU0=rx0*eqRight.x+pUY, pV0=rx0*eqFwd.x+pVY;
        float u0=0.0f, v0=0.0f, r0Sq=0.0f;
        bool ok0=false, have0=false;

        while (x+32<=rowX1) {
            int skipEnd=0;
            if (x>=occX0 && x+2<=occX1) skipEnd=std::max(skipEnd,occX1);
            if (x>=skipB0 && x+2<=skipB1) skipEnd=std::max(skipEnd,skipB1);
            if (x>=skipA0 && x+2<=skipA1) skipEnd=std::max(skipEnd,skipA1);
            const int alignedSkip=skipEnd&~1;
            if (alignedSkip>x) {
                x=std::min(alignedSkip,rowX1&~1);
                rx0=(static_cast<float>(x)+0.5f-width*0.5f)*pixelAngle;
                w0=rx0*eqN.x+wY; pU0=rx0*eqRight.x+pUY; pV0=rx0*eqFwd.x+pVY;
                have0=false;
                continue;
            }
            const float rx1=(static_cast<float>(x+32)+0.5f-width*0.5f)*pixelAngle;
            const float w1=rx1*eqN.x+wY, pU1=rx1*eqRight.x+pUY, pV1=rx1*eqFwd.x+pVY;
            if (!have0) { ok0=evalEnd(w0,pU0,pV0,u0,v0,r0Sq); have0=true; }
            float u1=0.0f, v1=0.0f, r1Sq=0.0f;
            const bool ok1=evalEnd(w1,pU1,pV1,u1,v1,r1Sq);

            if (!ok0 && !ok1) {
                if (!((w0<=1e-6f && w1<=1e-6f) || (w0>=maxW && w1>=maxW))) shadeRingExact<Native>(rc,x,x+32,rowHasAtm);
            } else if (ok0 && ok1) {
                bool skipBlock=(r0Sq<rInSq && r1Sq<rInSq);
                if (!skipBlock && r0Sq>rOutSq && r1Sq>rOutSq) {
                    const float du=u1-u0, dv=v1-v0, cr=u0*v1-v0*u1;
                    if (u0*du+v0*dv>=0.0f || u1*du+v1*dv<=0.0f ||
                        (r0Sq<1e12f && r1Sq<1e12f && cr*cr>rOutSq*(du*du+dv*dv))) skipBlock=true;
                }
                if (!skipBlock) {
                    bool split16=false;
                    if (rowHasAtm && x+32>atmX0 && x<atmX1) {
                        const float rx31=rx0+kBlockSpan32;
                        const float d0=rx0*c.x+dY, q0=rx0*rx0+qy, h0=absD*q0-d0*w0;
                        const float w31=rx31*eqN.x+wY, d31=rx31*c.x+dY, q31=rx31*rx31+qy, h31=absD*q31-d31*w31;
                        if (x>=atmIn0 && x+32<=atmIn1 && h0>sagHPos32 && h31>sagHPos32) {
                            skipBlock=true;
                        } else if (!(h0<=-sagHNeg32 && h31<=-sagHNeg32)) {
                            split16=true;
                        }
                    }
                    if (!skipBlock) {
                        const float dw=std::abs(w1-w0), minW=std::min(w0,w1);
                        if (!split16 && dw<=0.05f*minW) {
                            drawRingSpan<Native>(rc,{rx0,u0,v0,r0Sq,u1,v1,r1Sq,0.0f,0.0f,0.0f,x,32,false});
                        } else {
                            const float rxM=rx0+16.0f*pixelAngle;
                            const float wM=rxM*eqN.x+wY, pUM=rxM*eqRight.x+pUY, pVM=rxM*eqFwd.x+pVY;
                            float uM=0.0f, vM=0.0f, rMSq=0.0f;
                            const bool okM=evalEnd(wM,pUM,pVM,uM,vM,rMSq);
                            if (!split16 && okM && dw<=0.35f*minW) {
                                drawRingSpan<Native>(rc,{rx0,u0,v0,r0Sq,u1,v1,r1Sq,uM,vM,rMSq,x,32,true});
                            } else {
                                drawSeg16(x,rx0,w0,ok0,u0,v0,r0Sq,wM,okM,uM,vM,rMSq);
                                drawSeg16(x+16,rxM,wM,okM,uM,vM,rMSq,w1,ok1,u1,v1,r1Sq);
                            }
                        }
                    }
                }
            } else {
                const float rxM=rx0+16.0f*pixelAngle;
                const float wM=rxM*eqN.x+wY, pUM=rxM*eqRight.x+pUY, pVM=rxM*eqFwd.x+pVY;
                float uM=0.0f, vM=0.0f, rMSq=0.0f;
                const bool okM=evalEnd(wM,pUM,pVM,uM,vM,rMSq);
                drawSeg16(x,rx0,w0,ok0,u0,v0,r0Sq,wM,okM,uM,vM,rMSq);
                drawSeg16(x+16,rxM,wM,okM,uM,vM,rMSq,w1,ok1,u1,v1,r1Sq);
            }
            x+=32;
            rx0=rx1; w0=w1; pU0=pU1; pV0=pV1; ok0=ok1; u0=u1; v0=v1; r0Sq=r1Sq;
        }
        if (x+16<=rowX1) {
            const float rx1=(static_cast<float>(x+16)+0.5f-width*0.5f)*pixelAngle;
            const float w1=rx1*eqN.x+wY, pU1=rx1*eqRight.x+pUY, pV1=rx1*eqFwd.x+pVY;
            if (!have0) { ok0=evalEnd(w0,pU0,pV0,u0,v0,r0Sq); have0=true; }
            float u1=0.0f, v1=0.0f, r1Sq=0.0f;
            const bool ok1=evalEnd(w1,pU1,pV1,u1,v1,r1Sq);
            drawSeg16(x,rx0,w0,ok0,u0,v0,r0Sq,w1,ok1,u1,v1,r1Sq);
            x+=16;
            rx0=rx1; w0=w1; pU0=pU1; pV0=pV1; ok0=ok1; u0=u1; v0=v1; r0Sq=r1Sq;
        }
        if (x+8<=rowX1) {
            const float rx1=(static_cast<float>(x+8)+0.5f-width*0.5f)*pixelAngle;
            const float w1=rx1*eqN.x+wY, pU1=rx1*eqRight.x+pUY, pV1=rx1*eqFwd.x+pVY;
            if (!have0) { ok0=evalEnd(w0,pU0,pV0,u0,v0,r0Sq); have0=true; }
            float u1=0.0f, v1=0.0f, r1Sq=0.0f;
            const bool ok1=evalEnd(w1,pU1,pV1,u1,v1,r1Sq);
            drawSeg8(x,rx0,w0,ok0,u0,v0,r0Sq,w1,ok1,u1,v1,r1Sq);
            x+=8;
        }
        if (x<rowX1) shadeRingExact<Native>(rc,x,rowX1,rowHasAtm);
    }
}

template<int Step,bool Native>
FAR_DAYLIGHT_ALWAYS_INLINE void fillPlanetPatchImpl(std::uint16_t* span,std::uint32_t a,std::uint32_t b,
                                                    std::uint32_t c,std::uint32_t d,int endX,int dy0,int dy1)
{
    static_assert(Step==4 || Step==8 || Step==16, "unexpected planet patch step");
    if (a==b && a==c && a==d) {
        const Color ca{static_cast<int>((a>>16)&255u),static_cast<int>((a>>8)&255u),static_cast<int>(a&255u)};
        const std::uint16_t flat=encodeColor<Native>(ca);
        if (endX==Step && (reinterpret_cast<std::uintptr_t>(span)&3u)==0) {
            const std::uint32_t pair=static_cast<std::uint32_t>(flat)|(static_cast<std::uint32_t>(flat)<<16);
            for (int dy=dy0;dy<dy1;++dy,span+=width) {
                auto* out32=reinterpret_cast<SpaceU32*>(__builtin_assume_aligned(span,4));
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC unroll 1
#endif
                for (int k=0;k<(Step>>1);++k) out32[k]=pair;
            }
            return;
        }
        for (int dy=dy0;dy<dy1;++dy,span+=width) {
            for (int dx=0;dx<endX;++dx) span[dx]=flat;
        }
        return;
    }
    const int ar=static_cast<int>((a>>16)&255u), ag=static_cast<int>((a>>8)&255u), ab=static_cast<int>(a&255u);
    const int br=static_cast<int>((b>>16)&255u), bg=static_cast<int>((b>>8)&255u), bb=static_cast<int>(b&255u);
    const int cr=static_cast<int>((c>>16)&255u), cg=static_cast<int>((c>>8)&255u), cb=static_cast<int>(c&255u);
    const int dr0=static_cast<int>((d>>16)&255u), dg0=static_cast<int>((d>>8)&255u), db0=static_cast<int>(d&255u);
    constexpr int axisScale=2*Step;
    const int dlr=cr-ar, dlg=cg-ag, dlb=cb-ab;
    const int drr=dr0-br, drg=dg0-bg, drb=db0-bb;
    int lr=ar*axisScale+dlr*(2*dy0+1);
    int lg=ag*axisScale+dlg*(2*dy0+1);
    int lb=ab*axisScale+dlb*(2*dy0+1);
    int rr=br*axisScale+drr*(2*dy0+1);
    int rg=bg*axisScale+drg*(2*dy0+1);
    int rb=bb*axisScale+drb*(2*dy0+1);
    const int stepLr=2*dlr, stepLg=2*dlg, stepLb=2*dlb;
    const int stepRr=2*drr, stepRg=2*drg, stepRb=2*drb;
    for (int dy=dy0;dy<dy1;++dy,lr+=stepLr,lg+=stepLg,lb+=stepLb,rr+=stepRr,rg+=stepRg,rb+=stepRb,span+=width) {
        int pr, pg, pb, sr, sg, sb;
        if constexpr (Step==16) {
            const int lrs=lr>>2, lgs=lg>>2, lbs=lb>>2;
            const int rrs=rr>>2, rgs=rg>>2, rbs=rb>>2;
            const int dr=rrs-lrs, dg=rgs-lgs, db=rbs-lbs;
            pr=(lrs<<5)+dr; pg=(lgs<<5)+dg; pb=(lbs<<5)+db;
            sr=dr*2; sg=dg*2; sb=db*2;
        } else if constexpr (Step==8) {
            const int dr=rr-lr, dg=rg-lg, db=rb-lb;
            pr=(lr<<4)+dr; pg=(lg<<4)+dg; pb=(lb<<4)+db;
            sr=dr*2; sg=dg*2; sb=db*2;
        } else {
            const int dr=(rr-lr)*4, dg=(rg-lg)*4, db=(rb-lb)*4;
            pr=(lr<<5)+dr; pg=(lg<<5)+dg; pb=(lb<<5)+db;
            sr=dr*2; sg=dg*2; sb=db*2;
        }
        if constexpr (Native) {
            if (endX==Step && (reinterpret_cast<std::uintptr_t>(span)&3u)==0) {
                // Exact 2's-complement packed RB stepping: pb stays in [0..65280], so negative sb carry cancels -1 borrow.
                std::uint32_t rbPack=(static_cast<std::uint32_t>(pr)<<16)|static_cast<std::uint32_t>(pb);
                const std::uint32_t drbPack=(static_cast<std::uint32_t>(sr)<<16)+static_cast<std::uint32_t>(sb);
                auto* out32=reinterpret_cast<SpaceU32*>(__builtin_assume_aligned(span,4));
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC unroll 1
#endif
                for (int k=0;k<(Step>>1);++k) {
                    const std::uint32_t p0=((rbPack>>16)&0xf800u)|
                                           ((static_cast<std::uint32_t>(pg)>>5)&0x07e0u)|
                                           ((rbPack>>11)&0x001fu);
                    rbPack+=drbPack; pg+=sg;
                    const std::uint32_t p1=((rbPack>>16)&0xf800u)|
                                           ((static_cast<std::uint32_t>(pg)>>5)&0x07e0u)|
                                           ((rbPack>>11)&0x001fu);
                    rbPack+=drbPack; pg+=sg;
                    out32[k]=p0|(p1<<16);
                }
                continue;
            }
            for (int dx=0;dx<endX;++dx,pr+=sr,pg+=sg,pb+=sb) {
                span[dx]=static_cast<std::uint16_t>(
                    (static_cast<std::uint32_t>(pr)&0xf800u) |
                    ((static_cast<std::uint32_t>(pg)>>5)&0x07e0u) |
                    (static_cast<std::uint32_t>(pb)>>11));
            }
        } else {
            for (int dx=0;dx<endX;++dx,pr+=sr,pg+=sg,pb+=sb) {
                const auto raw=static_cast<std::uint16_t>(
                    (static_cast<std::uint32_t>(pr)&0xf800u) |
                    ((static_cast<std::uint32_t>(pg)>>5)&0x07e0u) |
                    (static_cast<std::uint32_t>(pb)>>11));
                span[dx]=__builtin_bswap16(raw);
            }
        }
    }
}

#if defined(__GNUC__) || defined(__clang__)
FAR_DAYLIGHT_IRAM __attribute__((noinline))
#endif
void fillPlanetPatch8Native(std::uint16_t* span,std::uint32_t a,std::uint32_t b,
                            std::uint32_t c,std::uint32_t d,int cfg)
{
    fillPlanetPatchImpl<8,true>(span,a,b,c,d,cfg&0xff,(cfg>>16)&0xff,(cfg>>8)&0xff);
}

#if defined(__GNUC__) || defined(__clang__)
FAR_DAYLIGHT_IRAM __attribute__((noinline))
#endif
void fillPlanetPatch16Native(std::uint16_t* span,std::uint32_t a,std::uint32_t b,
                             std::uint32_t c,std::uint32_t d,int cfg)
{
    fillPlanetPatchImpl<16,true>(span,a,b,c,d,cfg&0xff,(cfg>>16)&0xff,(cfg>>8)&0xff);
}

template<int Step,bool Native>
inline void fillPlanetPatch(Color ca,Color cb,Color cc,Color cd,
                            std::uint16_t* dst,int x,int y,int endX,int dy0,int dy1,int yOffset)
{
    auto pack=[](Color c) -> std::uint32_t {
        return (static_cast<std::uint32_t>(c.r)<<16)|(static_cast<std::uint32_t>(c.g)<<8)|static_cast<std::uint32_t>(c.b);
    };
    auto* span=dst+(y+dy0-yOffset)*width+x;
    const std::uint32_t pa=pack(ca), pb=pack(cb), pc=pack(cc), pd=pack(cd);
    if constexpr (Native && Step==8) {
        fillPlanetPatch8Native(span,pa,pb,pc,pd,(dy0<<16)|(dy1<<8)|endX);
    } else if constexpr (Native && Step==16) {
        fillPlanetPatch16Native(span,pa,pb,pc,pd,(dy0<<16)|(dy1<<8)|endX);
    } else {
        fillPlanetPatchImpl<Step,Native>(span,pa,pb,pc,pd,endX,dy0,dy1);
    }
}

template<bool Native>
FAR_DAYLIGHT_ALWAYS_INLINE std::uint16_t shadeShadowCell(float lat,float dayRaw,int ar,int ag,int ab,float limb,
                                                         float invRingSunDot,float rInRatioSq,float rOutRatioSq,
                                                         float invScale,const SpaceMaps::RingTexel* texels,
                                                         Color nightCol,Color airCol)
{
    float day=std::clamp(dayRaw,0.0f,1.0f);
    if (day>0.0f) {
        const float uRay=-lat*invRingSunDot;
        if (uRay>0.0f) {
            const float qSq=1.0f+uRay*(2.0f*day+uRay);
            if (qSq>rInRatioSq && qSq<rOutRatioSq) {
                const int idx=std::clamp(static_cast<int>((qSq-rInRatioSq)*invScale),
                                         0,SpaceMaps::ringLutSize-1);
                day*=1.0f-static_cast<float>(texels[idx].alpha)*(0.88f/256.0f);
            }
        }
    }
    const Color lit=mix(nightCol,{ar,ag,ab},weight(0.055f+0.945f*day));
    return encodeColor<Native>(mix(lit,airCol,weight(limb*(0.25f+2.6f*day))));
}

struct PlanetShadowBlockDesc {
    std::uint32_t ga, gb, gc, gd;
    std::uint16_t aa, ab, ac, ad;
    std::uint16_t* dst;
    int x, y, endX, endY, stripY0, stripY1, yOffset;
    bool fine1x1;
};

template<bool Native>
FAR_DAYLIGHT_ALWAYS_INLINE void drawPlanetShadowBlock8Impl(const PlanetSetup& p,const SpaceMaps::RingLutSlot* ringSlot,
                                                           const PlanetShadowBlockDesc& b)
{
    const Color nightCol=p.nightColor;
    const Color airCol=p.airColor;
    constexpr float kInvQ11=1.0f/2047.0f;
    constexpr float kInvQ9=1.0f/512.0f;
    auto dec12=[](std::uint32_t u) -> float {
        const int v=static_cast<int>(u&0xfffu);
        return static_cast<float>(v>=2048 ? v-4096 : v)*kInvQ11;
    };
    const float latA=dec12(b.ga), latB=dec12(b.gb), latC=dec12(b.gc), latD=dec12(b.gd);
    const float dayA=dec12(b.ga>>12), dayB=dec12(b.gb>>12), dayC=dec12(b.gc>>12), dayD=dec12(b.gd>>12);
    const float limbA=static_cast<float>(b.ga>>24)*kInvQ9, limbB=static_cast<float>(b.gb>>24)*kInvQ9;
    const float limbC=static_cast<float>(b.gc>>24)*kInvQ9, limbD=static_cast<float>(b.gd>>24)*kInvQ9;
    const float invRingSunDot=p.invRingSunDot;
    const float rInRatioSq=p.rInRatioSq, rOutRatioSq=p.rOutRatioSq, invScale=p.invRingRatioSqScale;
    const auto* texels=ringSlot->texels.data();

    const int arA=((b.aa>>11)&31)<<3, agA=((b.aa>>5)&63)<<2, abA=(b.aa&31)<<3;
    const int arB=((b.ab>>11)&31)<<3, agB=((b.ab>>5)&63)<<2, abB=(b.ab&31)<<3;
    const int arC=((b.ac>>11)&31)<<3, agC=((b.ac>>5)&63)<<2, abC=(b.ac&31)<<3;
    const int arD=((b.ad>>11)&31)<<3, agD=((b.ad>>5)&63)<<2, abD=(b.ad&31)<<3;
    auto* dst=b.dst;
    const int x=b.x, y=b.y, endX=b.endX, endY=b.endY, stripY0=b.stripY0, stripY1=b.stripY1, yOffset=b.yOffset;
    const int dy0=std::max(0,stripY0-y);
    const int dy1=std::min(endY,stripY1-y);
    const int step=b.fine1x1 ? 1 : 2;
    const float fHalf=0.5f*static_cast<float>(step);
    const float fStep=0.125f*static_cast<float>(step);

    for (int dy=b.fine1x1 ? dy0 : (dy0&~1);dy<dy1;dy+=step) {
        const int py0=y+dy;
        const bool r0Vis=(py0>=stripY0 && py0<stripY1);
        const bool r1Vis=(step==2 && dy+1<endY && py0+1>=stripY0 && py0+1<stripY1);
        if (!r0Vis && !r1Vis) continue;
        const float fy=(static_cast<float>(dy)+fHalf)*0.125f;
        const int wy=2*dy+step; // out of 16
        const int lr=arA*16+(arC-arA)*wy, lg=agA*16+(agC-agA)*wy, lb=abA*16+(abC-abA)*wy;
        const int rr=arB*16+(arD-arB)*wy, rg=agB*16+(agD-agB)*wy, rb=abB*16+(abD-abB)*wy;
        const float latL=latA+(latC-latA)*fy, latR=latB+(latD-latB)*fy;
        const float dayL=dayA+(dayC-dayA)*fy, dayR=dayB+(dayD-dayB)*fy;
        const float lmbL=limbA+(limbC-limbA)*fy, lmbR=limbB+(limbD-limbB)*fy;
        const float dLat=(latR-latL)*fStep, dDay=(dayR-dayL)*fStep, dLmb=(lmbR-lmbL)*fStep;
        float lat=latL+0.5f*dLat, day=dayL+0.5f*dDay, lmb=lmbL+0.5f*dLmb;
        const int dr=rr-lr, dg=rg-lg, db=rb-lb;
        int pr=lr*16+dr*step, pg=lg*16+dg*step, pb=lb*16+db*step;
        const int sr=2*dr*step, sg=2*dg*step, sb=2*db*step;
        auto* r0=r0Vis ? (dst+(py0-yOffset)*width+x) : nullptr;
        auto* r1=r1Vis ? (dst+(py0+1-yOffset)*width+x) : nullptr;
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC unroll 1
#endif
        for (int dx=0;dx<endX;dx+=step,lat+=dLat,day+=dDay,lmb+=dLmb,pr+=sr,pg+=sg,pb+=sb) {
            const auto px=shadeShadowCell<Native>(lat,day,pr>>8,pg>>8,pb>>8,lmb,
                                                  invRingSunDot,rInRatioSq,rOutRatioSq,invScale,texels,nightCol,airCol);
            if (step==1) {
                r0[dx]=px;
            } else {
                const bool twoX=(dx+1<endX);
                if (r0) { r0[dx]=px; if (twoX) r0[dx+1]=px; }
                if (r1) { r1[dx]=px; if (twoX) r1[dx+1]=px; }
            }
        }
    }
}

#if defined(__GNUC__) || defined(__clang__)
FAR_DAYLIGHT_IRAM __attribute__((noinline))
#endif
void drawPlanetShadowBlock8Native(const PlanetSetup& p,const SpaceMaps::RingLutSlot* ringSlot,
                                  const PlanetShadowBlockDesc& b)
{
    drawPlanetShadowBlock8Impl<true>(p,ringSlot,b);
}

#if defined(__GNUC__) || defined(__clang__)
__attribute__((noinline))
#endif
void drawPlanetShadowBlock8Swapped(const PlanetSetup& p,const SpaceMaps::RingLutSlot* ringSlot,
                                   const PlanetShadowBlockDesc& b)
{
    drawPlanetShadowBlock8Impl<false>(p,ringSlot,b);
}

template<bool Native>
FAR_DAYLIGHT_ALWAYS_INLINE void drawPlanetShadowBlock8(const PlanetSetup& p,const SpaceMaps::RingLutSlot* ringSlot,
                                                       const PlanetShadowBlockDesc& b)
{
    if constexpr (Native) drawPlanetShadowBlock8Native(p,ringSlot,b);
    else drawPlanetShadowBlock8Swapped(p,ringSlot,b);
}

struct PatchCorner { std::uint8_t r, g, b, inside; };

inline PatchCorner unpackCorner(std::uint32_t packed)
{
    return {static_cast<std::uint8_t>((packed>>16)&255u),
            static_cast<std::uint8_t>((packed>>8)&255u),
            static_cast<std::uint8_t>(packed&255u),
            static_cast<std::uint8_t>(packed>>24)};
}

struct PlanetCtx {
    const PlanetSetup* p;
    const SpaceMaps::Surface* map;
    const SpaceMaps::RingLutSlot* ringSlot;
    const SpaceMaps::RingBlendEntry* ringBlend;
    std::uint16_t* dst;
    Vec ringEqN;
    float ringAbsD, ringHaloMargin, a2Sq;
    float outerLin4, outerQuad4, alongMargin4;
    float outerLin8, outerQuad8, alongMargin8;
    float outerLin16, outerQuad16, alongMargin16;
    int stripY0, stripY1, yOffset;
    bool hasRingHalo, hasRingShadow, thinRingShadow;
};

struct Sub4Tile {
    PatchCorner a, b, c, d;
    int x, y, endX, endY;
};

struct Sub8Tile {
    PatchCorner a, b, c, d;
    PlanetShadeExtra ea, eb, ec, ed;
    int x, y, endX, endY;
};

#if defined(__GNUC__) || defined(__clang__)
FAR_DAYLIGHT_IRAM __attribute__((noinline))
#endif
std::uint32_t planetEvalCorner(const PlanetCtx& ctx,int px,int py,PlanetShadeExtra* extraOut=nullptr)
{
    const auto& p=*ctx.p;
    const float rx=(px-width*0.5f)*pixelAngle;
    const float ry=(height*0.5f-py)*pixelAngle;
    const float q=rx*rx+ry*ry+1.0f;
    const float d=rx*p.center.x+ry*p.center.y+p.center.z;
    const float body=d*d+p.globe*q;
    if (d<=0.0f || body<=p.edgeMargin4) return 0u;
    std::uint8_t tag=1u;
    const Color c=shadePlanetSurface(p,ctx.map,ctx.ringSlot,{rx,ry,1.0f},d,q,body,d*d+p.shell*q,&tag,extraOut);
    const std::uint8_t flags=static_cast<std::uint8_t>(
        tag | (body>p.edgeMargin8 ? 0x40u : 0u) | (body>p.edgeMargin16 ? 0x80u : 0u));
    return (static_cast<std::uint32_t>(flags)<<24)|(static_cast<std::uint32_t>(c.r)<<16)|
           (static_cast<std::uint32_t>(c.g)<<8)|static_cast<std::uint32_t>(c.b);
}

template<bool Native>
FAR_DAYLIGHT_ALWAYS_INLINE void planetSampleImpl(const PlanetCtx& ctx,int x,int y)
{
    const auto& p=*ctx.p;
    const Vec ray=rayAt(x+0.5f,y+0.5f);
    const float q=dot(ray,ray), d=dot(ray,p.center);
    const float body=d*d+p.globe*q, air=d*d+p.shell*q;
    if (air<=0 || d<=0) return;
    auto& pixelOut=ctx.dst[(y-ctx.yOffset)*width+x];
    if (body>=0) {
        pixelOut=encodeColor<Native>(shadePlanetSurface(p,ctx.map,ctx.ringSlot,ray,d,q,body,air));
    } else {
        if (ctx.hasRingHalo && x>=p.ringBox.left && x<p.ringBox.right &&
            y>=p.ringBox.top && y<p.ringBox.bottom) {
            const float w=dot(ray,ctx.ringEqN);
            if (w>1e-6f && ctx.ringAbsD*q>d*w) {
                blendBackRingPixel<Native>(p,ctx.ringBlend,ray,q,w,x,y,pixelOut);
            }
        }
        const Vec tangent=ray*(d*fastRecipPos(q))-p.center;
        const float day=std::clamp(0.35f+dot(tangent,p.sun)*p.inverseRadius,0.08f,1.0f);
        const int glare=weight(fastSqrtPos(air)*p.inverseRadius*1.85f*day);
        pixelOut=composite<Native>(pixelOut,mix({0,0,0},p.airColor,glare),glare/4);
    }
}

#if defined(__GNUC__) || defined(__clang__)
FAR_DAYLIGHT_IRAM __attribute__((noinline))
#endif
void planetSampleNative(const PlanetCtx& ctx,int x,int y)
{
    planetSampleImpl<true>(ctx,x,y);
}

#if defined(__GNUC__) || defined(__clang__)
__attribute__((noinline))
#endif
void planetSampleSwapped(const PlanetCtx& ctx,int x,int y)
{
    planetSampleImpl<false>(ctx,x,y);
}

template<bool Native>
FAR_DAYLIGHT_ALWAYS_INLINE void planetSample(const PlanetCtx& ctx,int x,int y)
{
    if constexpr (Native) planetSampleNative(ctx,x,y);
    else planetSampleSwapped(ctx,x,y);
}

#if defined(__GNUC__) || defined(__clang__)
template<bool Native>
__attribute__((noinline))
#else
template<bool Native>
#endif
void planetDrawCellBackRing(const PlanetCtx& ctx,int x,int row0,int row1,float rx,float ry,float q,float d,float air)
{
    const auto& p=*ctx.p;
    const Vec tangent=Vec{rx,ry,1.0f}*(d*fastRecipPos(q))-p.center;
    const float day=std::clamp(0.35f+dot(tangent,p.sun)*p.inverseRadius,0.08f,1.0f);
    const int glare=weight(fastSqrtPos(air)*p.inverseRadius*1.85f*day);
    const int alpha=glare/4;
    const Color emit=mix({0,0,0},p.airColor,glare);
    for (int py=row0;py<row1;++py) {
        auto* r=ctx.dst+(py-ctx.yOffset)*width+x;
        for (int dx=0;dx<2;++dx) {
            const Vec rP=rayAt(x+dx+0.5f,py+0.5f);
            const float qP=dot(rP,rP), dP=dot(rP,p.center), wP=dot(rP,ctx.ringEqN);
            if (wP>1e-6f && ctx.ringAbsD*qP>dP*wP) {
                blendBackRingPixel<Native>(p,ctx.ringBlend,rP,qP,wP,x+dx,py,r[dx]);
            }
            if (alpha>0) r[dx]=composite<Native>(r[dx],emit,alpha);
        }
    }
}

template<bool Native>
FAR_DAYLIGHT_ALWAYS_INLINE void planetDrawCellImpl(const PlanetCtx& ctx,int x,int y,int endX,int endY,float rx,float ry,float qy,float d)
{
    if (y>=ctx.stripY1 || std::min(y+2,endY)<=ctx.stripY0) return;
    const auto& p=*ctx.p;
    const float q=rx*rx+qy;
    const float body=d*d+p.globe*q, air=d*d+p.shell*q;
    const float qBound=0.5f+0.5f*q;
    const float airMargin2=p.outerLin2*qBound+p.outerQuad2;
    if (air<-airMargin2 || d<=-p.alongMargin2) return;
    const float m2=p.edgeMargin2*qBound+ctx.a2Sq;
    if (body>m2 && x+1<endX && y+1<endY) {
        const auto color=encodeColor<Native>(
            shadePlanetSurface(p,ctx.map,ctx.ringSlot,{rx,ry,1.0f},d,q,body,air));
        if (y>=ctx.stripY0 && y<ctx.stripY1) {
            auto* r0=ctx.dst+(y-ctx.yOffset)*width+x;
            r0[0]=r0[1]=color;
        }
        if (y+1>=ctx.stripY0 && y+1<ctx.stripY1) {
            auto* r1=ctx.dst+(y+1-ctx.yOffset)*width+x;
            r1[0]=r1[1]=color;
        }
        return;
    }
    if (body<-m2 && x+1<endX && y+1<endY) {
        const bool cellBackRing=ctx.hasRingHalo &&
            x+1>=p.ringBox.left && x<p.ringBox.right && y+1>=p.ringBox.top && y<p.ringBox.bottom &&
            [&]() {
                const float w=rx*ctx.ringEqN.x+ry*ctx.ringEqN.y+ctx.ringEqN.z;
                return w>-pixelAngle && ctx.ringAbsD*q+ctx.ringHaloMargin+std::abs(d)*pixelAngle>d*w;
            }();
        const int row0=std::max(y,ctx.stripY0);
        const int row1=std::min(y+2,ctx.stripY1);
        const bool cellInAir=(air>airMargin2 && d>p.alongMargin2);
        if (!cellBackRing && (cellInAir || d>0.0f)) {
            const Vec tangent=Vec{rx,ry,1.0f}*(d*fastRecipPos(q))-p.center;
            const float day=std::clamp(0.35f+dot(tangent,p.sun)*p.inverseRadius,0.08f,1.0f);
            const float scale=p.inverseRadius*1.85f*day;
            if (cellInAir) {
                const int glare=weight(fastSqrtPos(air)*scale);
                const int alpha=glare/4;
                if (alpha<=0) return;
                const Color emit=mix({0,0,0},p.airColor,glare);
                const std::uint16_t bg=encodeColor<Native>(spaceColor);
                const std::uint16_t haloBg=composite<Native>(bg,emit,alpha);
                for (int py=row0;py<row1;++py) {
                    auto* r=ctx.dst+(py-ctx.yOffset)*width+x;
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC unroll 1
#endif
                    for (int dx=0;dx<2;++dx) {
                        r[dx]=(r[dx]==bg) ? haloBg : composite<Native>(r[dx],emit,alpha);
                    }
                }
                return;
            }
            constexpr float halfStep=0.5f*pixelAngle;
            const float rxP[2]={rx-halfStep,rx+halfStep};
            const float rxSq[2]={rxP[0]*rxP[0],rxP[1]*rxP[1]};
            const float dxC[2]={rxP[0]*p.center.x,rxP[1]*p.center.x};
            for (int py=row0;py<row1;++py) {
                const float ryP=(py==y) ? (ry+halfStep) : (ry-halfStep);
                const float qyP=ryP*ryP+1.0f;
                const float cyzP=ryP*p.center.y+p.center.z;
                auto* r=ctx.dst+(py-ctx.yOffset)*width+x;
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC unroll 1
#endif
                for (int dx=0;dx<2;++dx) {
                    const float dP=dxC[dx]+cyzP;
                    const float aP=dP*dP+p.shell*(rxSq[dx]+qyP);
                    if (aP>0.0f && dP>0.0f) {
                        const int g=weight(fastSqrtPos(aP)*scale);
                        const int a=g>>2;
                        if (a>0) r[dx]=composite<Native>(r[dx],mix({0,0,0},p.airColor,g),a);
                    }
                }
            }
            return;
        }
        if (cellInAir) {
            planetDrawCellBackRing<Native>(ctx,x,row0,row1,rx,ry,q,d,air);
            return;
        }
    }
    const int iy0=std::max(y,ctx.stripY0);
    const int iy1=std::min(std::min(y+2,endY),ctx.stripY1);
    for (int iy=iy0;iy<iy1;++iy)
        for (int ix=x;ix<std::min(x+2,endX);++ix) planetSample<Native>(ctx,ix,iy);
}

#if defined(__GNUC__) || defined(__clang__)
FAR_DAYLIGHT_IRAM __attribute__((noinline))
#endif
void planetDrawCellNative(const PlanetCtx& ctx,int x,int y,int endX,int endY,float rx,float ry,float qy,float d)
{
    planetDrawCellImpl<true>(ctx,x,y,endX,endY,rx,ry,qy,d);
}

#if defined(__GNUC__) || defined(__clang__)
__attribute__((noinline))
#endif
void planetDrawCellSwapped(const PlanetCtx& ctx,int x,int y,int endX,int endY,float rx,float ry,float qy,float d)
{
    planetDrawCellImpl<false>(ctx,x,y,endX,endY,rx,ry,qy,d);
}

template<bool Native>
FAR_DAYLIGHT_ALWAYS_INLINE void planetDrawCell(const PlanetCtx& ctx,int x,int y,int endX,int endY,float rx,float ry,float qy,float d)
{
    if constexpr (Native) planetDrawCellNative(ctx,x,y,endX,endY,rx,ry,qy,d);
    else planetDrawCellSwapped(ctx,x,y,endX,endY,rx,ry,qy,d);
}

#if defined(__GNUC__) || defined(__clang__)
template<bool Native>
__attribute__((noinline))
#else
template<bool Native>
#endif
void planetDrawSub4(const PlanetCtx& ctx,const Sub4Tile& t)
{
    const int x=t.x, y=t.y, endX=t.endX, endY=t.endY;
    const int dy0=std::max(0,ctx.stripY0-y);
    const int dy1=std::min(endY,ctx.stripY1-y);
    if (dy0>=dy1 || endX<=0) return;
    const PatchCorner a=t.a, b=t.b, c=t.c, d=t.d;
    const std::uint8_t c0=a.inside&0x3fu, c1=b.inside&0x3fu, c2=c.inside&0x3fu, c3=d.inside&0x3fu;
    if (c0 && c0==c1 && c0==c2 && c0==c3) {
        fillPlanetPatch<4,Native>({a.r,a.g,a.b},{b.r,b.g,b.b},{c.r,c.g,c.b},{d.r,d.g,d.b},
                                  ctx.dst,x,y,endX,dy0,dy1,ctx.yOffset);
        return;
    }
    const auto& p=*ctx.p;
    const Vec ray=rayAt(x+2.0f,y+2.0f);
    const float q=dot(ray,ray);
    const float along=dot(ray,p.center);
    if (along*along+p.shell*q<-(ctx.outerLin4*(0.5f+0.5f*q)+ctx.outerQuad4) || along<=-ctx.alongMargin4) return;
    if (ctx.hasRingShadow) {
        const std::uint8_t minC=std::min({static_cast<std::uint8_t>(c0?c0:255u),
                                          static_cast<std::uint8_t>(c1?c1:255u),
                                          static_cast<std::uint8_t>(c2?c2:255u),
                                          static_cast<std::uint8_t>(c3?c3:255u)});
        const std::uint8_t maxC=std::max({c0,c1,c2,c3});
        if (minC+2u<=maxC || (ctx.thinRingShadow && (c0|c1|c2|c3)!=0u && !(c0 && c1 && c2 && c3))) {
            for (int dy=dy0;dy<dy1;++dy)
                for (int dx=0;dx<endX;++dx) planetSample<Native>(ctx,x+dx,y+dy);
            return;
        }
    }
    for (int dy=dy0&~1;dy<dy1;dy+=2) {
        const float ry=(height*0.5f-(y+dy+1.0f))*pixelAngle;
        const float qy=ry*ry+1.0f;
        const float cyz=ry*p.center.y+p.center.z;
        for (int dx=0;dx<endX;dx+=2) {
            const float rx=(x+dx+1.0f-width*0.5f)*pixelAngle;
            planetDrawCell<Native>(ctx,x+dx,y+dy,x+endX,y+endY,rx,ry,qy,rx*p.center.x+cyz);
        }
    }
}

#if defined(__GNUC__) || defined(__clang__)
template<bool Native>
__attribute__((noinline))
#else
template<bool Native>
#endif
void planetDrawSub8(const PlanetCtx& ctx,const Sub8Tile& t)
{
    const int x=t.x, y=t.y, endX=t.endX, endY=t.endY;
    const int dy0=std::max(0,ctx.stripY0-y);
    const int dy1=std::min(endY,ctx.stripY1-y);
    if (dy0>=dy1 || endX<=0) return;
    const PatchCorner a=t.a, b=t.b, c=t.c, d=t.d;
    if ((a.inside&0x40u) &&
        ((a.inside^b.inside)&0x7fu)==0 &&
        ((a.inside^c.inside)&0x7fu)==0 &&
        ((a.inside^d.inside)&0x7fu)==0) {
        fillPlanetPatch<8,Native>({a.r,a.g,a.b},{b.r,b.g,b.b},{c.r,c.g,c.b},{d.r,d.g,d.b},
                                  ctx.dst,x,y,endX,dy0,dy1,ctx.yOffset);
        return;
    }
    const auto& p=*ctx.p;
    if (ctx.hasRingShadow && ((a.inside&b.inside&c.inside&d.inside)&0x40u)) {
        const std::uint8_t t0=a.inside&0x3fu, t1=b.inside&0x3fu;
        const std::uint8_t t2=c.inside&0x3fu, t3=d.inside&0x3fu;
        const std::uint8_t minT=std::min({t0,t1,t2,t3});
        const std::uint8_t maxT=std::max({t0,t1,t2,t3});
        drawPlanetShadowBlock8<Native>(p,ctx.ringSlot,{
            t.ea.geom,t.eb.geom,t.ec.geom,t.ed.geom,
            t.ea.albedo565,t.eb.albedo565,t.ec.albedo565,t.ed.albedo565,
            ctx.dst,x,y,endX,endY,ctx.stripY0,ctx.stripY1,ctx.yOffset,minT+2u<=maxT});
        return;
    }
    const Vec ray=rayAt(x+4.0f,y+4.0f);
    const float q=dot(ray,ray);
    const float along=dot(ray,p.center);
    if (along*along+p.shell*q<-(ctx.outerLin8*(0.5f+0.5f*q)+ctx.outerQuad8) || along<=-ctx.alongMargin8) return;
    const int w0=std::min(4,endX), w1=endX-w0;
    const int h0=std::min(4,endY), h1=endY-h0;
    if (!(a.inside|b.inside|c.inside|d.inside)) {
        constexpr PatchCorner empty{0,0,0,0};
        planetDrawSub4<Native>(ctx,{empty,empty,empty,empty,x,y,w0,h0});
        if (w1>0) planetDrawSub4<Native>(ctx,{empty,empty,empty,empty,x+4,y,w1,h0});
        if (h1>0) {
            planetDrawSub4<Native>(ctx,{empty,empty,empty,empty,x,y+4,w0,h1});
            if (w1>0) planetDrawSub4<Native>(ctx,{empty,empty,empty,empty,x+4,y+4,w1,h1});
        }
        return;
    }
    const PatchCorner topM=(a.inside|b.inside) ? unpackCorner(planetEvalCorner(ctx,x+4,y)) : PatchCorner{0,0,0,0};
    const PatchCorner leftM=(a.inside|c.inside) ? unpackCorner(planetEvalCorner(ctx,x,y+4)) : PatchCorner{0,0,0,0};
    const PatchCorner midM=unpackCorner(planetEvalCorner(ctx,x+4,y+4));
    const PatchCorner rightM=(w1>0 && (b.inside|d.inside)) ? unpackCorner(planetEvalCorner(ctx,x+8,y+4)) : PatchCorner{0,0,0,0};
    const PatchCorner botM=(h1>0 && (c.inside|d.inside)) ? unpackCorner(planetEvalCorner(ctx,x+4,y+8)) : PatchCorner{0,0,0,0};
    planetDrawSub4<Native>(ctx,{a,topM,leftM,midM,x,y,w0,h0});
    if (w1>0) planetDrawSub4<Native>(ctx,{topM,b,midM,rightM,x+4,y,w1,h0});
    if (h1>0) {
        planetDrawSub4<Native>(ctx,{leftM,midM,c,botM,x,y+4,w0,h1});
        if (w1>0) planetDrawSub4<Native>(ctx,{midM,rightM,botM,d,x+4,y+4,w1,h1});
    }
}

#if defined(__GNUC__) || defined(__clang__)
template<bool Native>
__attribute__((noinline))
#else
template<bool Native>
#endif
void planetTier16(const PlanetCtx& ctx)
{
    // Strip-aligned 16x16 adaptive interior tier for huge close-up disks (oversampling 128x128 maps 4-6x):
    // aligns grid to multiples of 16 (matching bandHeight) for 2 corner rows/strip and always-aligned 32-bit stores,
    // subdividing high-contrast features, shadow transitions, and limbs to 8x8 -> 4x4 -> 2x2 -> 1x1.
    static_assert(width%16==0 && height%16==0 && bandHeight==16, "planetTier16 requires 16-aligned viewport and bands");
    const auto& p=*ctx.p;
    const Rect box=p.box;
    constexpr int step=16;
    constexpr int smooth16Thresh=72;
    constexpr int twist16Thresh=20;
    constexpr int mid16ErrThresh=6;
    const int xGrid0=box.left&~15;
    const int xGrid1=std::min(width,(box.right+15)&~15);
    const int yGridTop=box.top&~15;
    const int yGridBot=std::min(height,(box.bottom+15)&~15);
    const int yStart=std::max(yGridTop,ctx.stripY0);
    const int yEnd=std::min(yGridBot,ctx.stripY1);
    if (yStart>=yEnd || xGrid0>=xGrid1) return;
    const int columns=(xGrid1-xGrid0)>>4;
    constexpr float rxStep=step*pixelAngle;
    const float dStep=rxStep*p.center.x;
    const float rx0=(xGrid0-width*0.5f)*pixelAngle;
    std::array<PatchCorner,width/16+2> rows16[2];
    std::array<PlanetShadeExtra,width/16+2> extra16[2];
    const auto row=[&](int buf,int y) {
        auto& samples=rows16[buf];
        auto* sExtra=ctx.hasRingShadow ? extra16[buf].data() : nullptr;
        const float ry=(height*0.5f-y)*pixelAngle;
        const float qy=ry*ry+1.0f;
        float rx=rx0;
        float d=rx*p.center.x+ry*p.center.y+p.center.z;
        for (int i=0;i<=columns;++i,rx+=rxStep,d+=dStep) {
            const float q=rx*rx+qy;
            const float body=d*d+p.globe*q;
            if (d>0.0f && body>p.edgeMargin4) {
                std::uint8_t tag=1u;
                PlanetShadeExtra extra{};
                const Color c=shadePlanetSurface(p,ctx.map,ctx.ringSlot,{rx,ry,1.0f},d,q,body,d*d+p.shell*q,
                                                 &tag,sExtra ? &extra : nullptr);
                if (sExtra) sExtra[i]=extra;
                const std::uint8_t flags=static_cast<std::uint8_t>(
                    tag | (body>p.edgeMargin8 ? 0x40u : 0u) | (body>p.edgeMargin16 ? 0x80u : 0u));
                samples[i]={static_cast<std::uint8_t>(c.r),static_cast<std::uint8_t>(c.g),
                            static_cast<std::uint8_t>(c.b),flags};
            } else {
                samples[i]={0,0,0,0};
                if (sExtra) sExtra[i]={0u,0u};
            }
        }
    };
    auto smooth16=[](PatchCorner a,PatchCorner b,PatchCorner c,PatchCorner d) -> bool {
        const int rMin=std::min({a.r,b.r,c.r,d.r}), rMax=std::max({a.r,b.r,c.r,d.r});
        if (rMax-rMin>smooth16Thresh || std::abs((a.r+d.r)-(b.r+c.r))>twist16Thresh) return false;
        const int gMin=std::min({a.g,b.g,c.g,d.g}), gMax=std::max({a.g,b.g,c.g,d.g});
        if (gMax-gMin>smooth16Thresh || std::abs((a.g+d.g)-(b.g+c.g))>twist16Thresh) return false;
        const int bMin=std::min({a.b,b.b,c.b,d.b}), bMax=std::max({a.b,b.b,c.b,d.b});
        return bMax-bMin<=smooth16Thresh && std::abs((a.b+d.b)-(b.b+c.b))<=twist16Thresh;
    };
    int near=0, far=1;
    row(near,yStart);
    for (int y=yStart;y<yEnd;y+=step) {
        row(far,y+step);
        const int dy0=std::max(0,ctx.stripY0-y);
        const int dy1=std::min(step,ctx.stripY1-y);
        int rightValidI=-1;
        PatchCorner prevRightM{};
        PlanetShadeExtra prevRightE{};
        for (int i=0;i<columns;++i) {
            const int x=xGrid0+(i<<4);
            const auto a=rows16[near][i], b=rows16[near][i+1], c=rows16[far][i], d=rows16[far][i+1];
            PlanetShadeExtra eMid{};
            PatchCorner midM{0,0,0,0};
            bool haveMid=false;
            if ((a.inside&0x80u) &&
                a.inside==b.inside && a.inside==c.inside && a.inside==d.inside &&
                smooth16(a,b,c,d)) {
                midM=unpackCorner(planetEvalCorner(ctx,x+8,y+8,ctx.hasRingShadow ? &eMid : nullptr));
                haveMid=true;
                const int ar=(a.r+b.r+c.r+d.r+2)>>2;
                const int ag=(a.g+b.g+c.g+d.g+2)>>2;
                const int ab=(a.b+b.b+c.b+d.b+2)>>2;
                if (midM.inside==a.inside &&
                    std::abs(static_cast<int>(midM.r)-ar)<=mid16ErrThresh &&
                    std::abs(static_cast<int>(midM.g)-ag)<=mid16ErrThresh &&
                    std::abs(static_cast<int>(midM.b)-ab)<=mid16ErrThresh) {
                    fillPlanetPatch<16,Native>({a.r,a.g,a.b},{b.r,b.g,b.b},{c.r,c.g,c.b},{d.r,d.g,d.b},
                                               ctx.dst,x,y,16,dy0,dy1,ctx.yOffset);
                    continue;
                }
            }
            if (!(a.inside|b.inside|c.inside|d.inside)) {
                const Vec ray=rayAt(x+8.0f,y+8.0f);
                const float q=dot(ray,ray);
                const float along=dot(ray,p.center);
                if (along*along+p.shell*q<-(ctx.outerLin16*(0.5f+0.5f*q)+ctx.outerQuad16) || along<=-ctx.alongMargin16) continue;
            }
            const PlanetShadeExtra ea=ctx.hasRingShadow ? extra16[near][i] : PlanetShadeExtra{};
            const PlanetShadeExtra eb=ctx.hasRingShadow ? extra16[near][i+1] : PlanetShadeExtra{};
            const PlanetShadeExtra ec=ctx.hasRingShadow ? extra16[far][i] : PlanetShadeExtra{};
            const PlanetShadeExtra ed=ctx.hasRingShadow ? extra16[far][i+1] : PlanetShadeExtra{};
            PlanetShadeExtra eTop{}, eLeft{}, eRight{}, eBot{};
            const PatchCorner topM=(a.inside|b.inside)
                ? unpackCorner(planetEvalCorner(ctx,x+8,y,ctx.hasRingShadow ? &eTop : nullptr))
                : PatchCorner{0,0,0,0};
            PatchCorner leftM{0,0,0,0};
            if (a.inside|c.inside) {
                if (rightValidI==i) { leftM=prevRightM; eLeft=prevRightE; }
                else leftM=unpackCorner(planetEvalCorner(ctx,x,y+8,ctx.hasRingShadow ? &eLeft : nullptr));
            }
            if (!haveMid && (a.inside|b.inside|c.inside|d.inside)) {
                midM=unpackCorner(planetEvalCorner(ctx,x+8,y+8,ctx.hasRingShadow ? &eMid : nullptr));
            }
            PatchCorner rightM{0,0,0,0};
            if (b.inside|d.inside) {
                rightM=unpackCorner(planetEvalCorner(ctx,x+16,y+8,ctx.hasRingShadow ? &eRight : nullptr));
                prevRightM=rightM;
                prevRightE=eRight;
                rightValidI=i+1;
            }
            const PatchCorner botM=(c.inside|d.inside)
                ? unpackCorner(planetEvalCorner(ctx,x+8,y+16,ctx.hasRingShadow ? &eBot : nullptr))
                : PatchCorner{0,0,0,0};
            planetDrawSub8<Native>(ctx,{a,topM,leftM,midM,ea,eTop,eLeft,eMid,x,y,8,8});
            planetDrawSub8<Native>(ctx,{topM,b,midM,rightM,eTop,eb,eMid,eRight,x+8,y,8,8});
            planetDrawSub8<Native>(ctx,{leftM,midM,c,botM,eLeft,eMid,ec,eBot,x,y+8,8,8});
            planetDrawSub8<Native>(ctx,{midM,rightM,botM,d,eMid,eRight,eBot,ed,x+8,y+8,8,8});
        }
        std::swap(near,far);
    }
}

#if defined(__GNUC__) || defined(__clang__)
template<bool Native>
__attribute__((noinline))
#else
template<bool Native>
#endif
void planetTier8(const PlanetCtx& ctx)
{
    // Large close-up disks: shade smooth same-zone interiors in 8x8 blocks, resolve interior
    // ring-shadow boundaries directly from bilinear corner surface data, and subdivide limbs.
    const auto& p=*ctx.p;
    const Rect box=p.box;
    constexpr int step=8;
    const int xGrid0=box.left&~1;
    const int yStart=box.top+(ctx.stripY0>box.top ? ((ctx.stripY0-box.top)/step)*step : 0);
    const int yEnd=std::min(box.bottom,ctx.stripY1);
    if (yStart>=yEnd) return;
    const int columns=(box.right-xGrid0+step-1)/step;
    constexpr float rxStep=step*pixelAngle;
    const float dStep=rxStep*p.center.x;
    const float rx0=(xGrid0-width*0.5f)*pixelAngle;
    std::array<PatchCorner,width/8+2> rows8[2];
    std::array<std::uint32_t,width/8+2> shadowGeom[2];
    std::array<std::uint16_t,width/8+2> shadowAlb[2];
    const auto row=[&](int buf,int y) {
        auto& samples=rows8[buf];
        auto* sGeom=ctx.hasRingShadow ? shadowGeom[buf].data() : nullptr;
        auto* sAlb=ctx.hasRingShadow ? shadowAlb[buf].data() : nullptr;
        const float ry=(height*0.5f-y)*pixelAngle;
        const float qy=ry*ry+1.0f;
        float rx=rx0;
        float d=rx*p.center.x+ry*p.center.y+p.center.z;
        for (int i=0;i<=columns;++i,rx+=rxStep,d+=dStep) {
            const float q=rx*rx+qy;
            const float body=d*d+p.globe*q;
            if (d>0.0f && body>p.edgeMargin4) {
                std::uint8_t tag=1u;
                PlanetShadeExtra extra{};
                const Color c=shadePlanetSurface(p,ctx.map,ctx.ringSlot,{rx,ry,1.0f},d,q,body,d*d+p.shell*q,
                                                 &tag,sGeom ? &extra : nullptr);
                if (sGeom) {
                    sGeom[i]=extra.geom;
                    sAlb[i]=extra.albedo565;
                }
                const std::uint8_t flags=static_cast<std::uint8_t>(tag|(body>p.edgeMargin8 ? 0x40u : 0u));
                samples[i]={static_cast<std::uint8_t>(c.r),static_cast<std::uint8_t>(c.g),
                            static_cast<std::uint8_t>(c.b),flags};
            } else {
                samples[i]={0,0,0,0};
            }
        }
    };
    int near=0, far=1;
    row(near,yStart);
    for (int y=yStart;y<yEnd;y+=step) {
        row(far,y+step);
        const int endY=std::min(step,box.bottom-y);
        const int dy0=std::max(0,ctx.stripY0-y);
        const int dy1=std::min(endY,ctx.stripY1-y);
        int rightValidI=-1;
        PatchCorner prevRightM{};
        for (int i=0;i<columns;++i) {
            const int x=xGrid0+i*step;
            const auto a=rows8[near][i], b=rows8[near][i+1], c=rows8[far][i], d=rows8[far][i+1];
            const int endX=std::min(step,box.right-x);
            if ((a.inside&0x40u) &&
                ((a.inside^b.inside)&0x7fu)==0 &&
                ((a.inside^c.inside)&0x7fu)==0 &&
                ((a.inside^d.inside)&0x7fu)==0) {
                fillPlanetPatch<8,Native>({a.r,a.g,a.b},{b.r,b.g,b.b},{c.r,c.g,c.b},{d.r,d.g,d.b},
                                          ctx.dst,x,y,endX,dy0,dy1,ctx.yOffset);
            } else if (ctx.hasRingShadow && ((a.inside&b.inside&c.inside&d.inside)&0x40u)) {
                const std::uint8_t t0=a.inside&0x3fu, t1=b.inside&0x3fu;
                const std::uint8_t t2=c.inside&0x3fu, t3=d.inside&0x3fu;
                const std::uint8_t minT=std::min({t0,t1,t2,t3});
                const std::uint8_t maxT=std::max({t0,t1,t2,t3});
                drawPlanetShadowBlock8<Native>(p,ctx.ringSlot,{
                    shadowGeom[near][i],shadowGeom[near][i+1],shadowGeom[far][i],shadowGeom[far][i+1],
                    shadowAlb[near][i],shadowAlb[near][i+1],shadowAlb[far][i],shadowAlb[far][i+1],
                    ctx.dst,x,y,endX,endY,ctx.stripY0,ctx.stripY1,ctx.yOffset,minT+2u<=maxT});
            } else {
                const Vec ray=rayAt(x+4.0f,y+4.0f);
                const float q=dot(ray,ray);
                const float along=dot(ray,p.center);
                if (along*along+p.shell*q<-(ctx.outerLin8*(0.5f+0.5f*q)+ctx.outerQuad8) || along<=-ctx.alongMargin8) continue;
                const int w0=std::min(4,endX), w1=endX-w0;
                const int h0=std::min(4,endY), h1=endY-h0;
                if (!(a.inside|b.inside|c.inside|d.inside)) {
                    // All four corners lie outside edgeMargin4: skip midpoint evals but retain 4x4 conservative atmosphere culling.
                    constexpr PatchCorner empty{0,0,0,0};
                    planetDrawSub4<Native>(ctx,{empty,empty,empty,empty,x,y,w0,h0});
                    if (w1>0) planetDrawSub4<Native>(ctx,{empty,empty,empty,empty,x+4,y,w1,h0});
                    if (h1>0) {
                        planetDrawSub4<Native>(ctx,{empty,empty,empty,empty,x,y+4,w0,h1});
                        if (w1>0) planetDrawSub4<Native>(ctx,{empty,empty,empty,empty,x+4,y+4,w1,h1});
                    }
                    continue;
                }
                const PatchCorner topM=(a.inside|b.inside) ? unpackCorner(planetEvalCorner(ctx,x+4,y)) : PatchCorner{0,0,0,0};
                const PatchCorner leftM=(a.inside|c.inside)
                    ? ((rightValidI==i) ? prevRightM : unpackCorner(planetEvalCorner(ctx,x,y+4)))
                    : PatchCorner{0,0,0,0};
                const PatchCorner midM=unpackCorner(planetEvalCorner(ctx,x+4,y+4));
                PatchCorner rightM{0,0,0,0};
                if (w1>0 && (b.inside|d.inside)) {
                    rightM=unpackCorner(planetEvalCorner(ctx,x+8,y+4));
                    prevRightM=rightM;
                    rightValidI=i+1;
                }
                const PatchCorner botM=(h1>0 && (c.inside|d.inside)) ? unpackCorner(planetEvalCorner(ctx,x+4,y+8)) : PatchCorner{0,0,0,0};
                planetDrawSub4<Native>(ctx,{a,topM,leftM,midM,x,y,w0,h0});
                if (w1>0) planetDrawSub4<Native>(ctx,{topM,b,midM,rightM,x+4,y,w1,h0});
                if (h1>0) {
                    planetDrawSub4<Native>(ctx,{leftM,midM,c,botM,x,y+4,w0,h1});
                    if (w1>0) planetDrawSub4<Native>(ctx,{midM,rightM,botM,d,x+4,y+4,w1,h1});
                }
            }
        }
        std::swap(near,far);
    }
}

#if defined(__GNUC__) || defined(__clang__)
template<bool Native>
__attribute__((noinline))
#else
template<bool Native>
#endif
void planetTier4(const PlanetCtx& ctx)
{
    // Reuse the shaded corners of neighboring blocks on medium and large disks.
    const auto& p=*ctx.p;
    const Rect box=p.box;
    std::array<PatchCorner,width/4+2> rows[2];
    constexpr int step=4;
    const int xStart=box.left;
    const int yStart=box.top+(ctx.stripY0>box.top ? ((ctx.stripY0-box.top)/step)*step : 0);
    const int yEnd=std::min(box.bottom,ctx.stripY1);
    if (yStart>=yEnd) return;
    const int columns=(box.right-xStart+step-1)/step;
    constexpr float rxStep=step*pixelAngle;
    const float dStep=rxStep*p.center.x;
    const float rx0=(xStart-width*0.5f)*pixelAngle;
    const auto row=[&](auto& samples,int y) {
        const float ry=(height*0.5f-y)*pixelAngle;
        const float qy=ry*ry+1.0f;
        float rx=rx0;
        float d=rx*p.center.x+ry*p.center.y+p.center.z;
        for (int i=0;i<=columns;++i,rx+=rxStep,d+=dStep) {
            const float q=rx*rx+qy;
            const float body=d*d+p.globe*q;
            if (d>0.0f && body>p.edgeMargin4) {
                std::uint8_t tag=1u;
                const Color c=shadePlanetSurface(p,ctx.map,ctx.ringSlot,{rx,ry,1.0f},d,q,body,d*d+p.shell*q,&tag);
                samples[i]={static_cast<std::uint8_t>(c.r),static_cast<std::uint8_t>(c.g),
                            static_cast<std::uint8_t>(c.b),tag};
            } else {
                samples[i]={0,0,0,0};
            }
        }
    };
    int near=0, far=1;
    row(rows[near],yStart);
    for (int y=yStart;y<yEnd;y+=step) {
        row(rows[far],y+step);
        const int endY=std::min(step,box.bottom-y);
        for (int i=0;i<columns;++i) {
            const int x=xStart+i*step;
            const int endX=std::min(step,box.right-x);
            planetDrawSub4<Native>(ctx,{rows[near][i],rows[near][i+1],rows[far][i],rows[far][i+1],x,y,endX,endY});
        }
        std::swap(near,far);
    }
}

#if defined(__GNUC__) || defined(__clang__)
template<bool Native>
__attribute__((noinline))
#else
template<bool Native>
#endif
void planetTier2(const PlanetCtx& ctx)
{
    // Shade the bulk of small disks in 2x2 blocks and resolve the limb per pixel.
    const auto& p=*ctx.p;
    const Rect box=p.box;
    const int yStart=box.top+(ctx.stripY0>box.top ? ((ctx.stripY0-box.top)/2)*2 : 0);
    const int yEnd=std::min(box.bottom,ctx.stripY1);
    constexpr float rxStep2=2.0f*pixelAngle;
    const float dStep2=rxStep2*p.center.x;
    const float rxStart=(box.left+1.0f-width*0.5f)*pixelAngle;
    for (int y=yStart;y<yEnd;y+=2) {
        const float ry=(height*0.5f-(y+1.0f))*pixelAngle;
        const float qy=ry*ry+1.0f;
        float rx=rxStart;
        float d=rx*p.center.x+ry*p.center.y+p.center.z;
        for (int x=box.left;x<box.right;x+=2,rx+=rxStep2,d+=dStep2) {
            planetDrawCell<Native>(ctx,x,y,box.right,box.bottom,rx,ry,qy,d);
        }
    }
}

template<bool Native>
void planet(const PlanetSetup& p,const SpaceMaps::Surface* map,const SpaceMaps::RingLutSlot* ringSlot,
            std::uint16_t* dst,int stripY0,int stripY1,int yOffset)
{
    if (!p.visible || p.box.bottom<=stripY0 || p.box.top>=stripY1) return;
    const SpaceMaps::RingBlendEntry* ringBlend=ringSlot ? ringSlot->blend.data() : nullptr;
    const bool hasRingShadow=(p.hasRing && ringSlot!=nullptr && p.invRingSunDot!=0.0f);
    const PlanetCtx ctx{
        &p,map,ringSlot,ringBlend,dst,
        p.eqUp*(p.planeD>0.0f ? 1.0f : -1.0f),
        std::abs(p.planeD),
        p.alongMargin2*5.7f,
        p.alongMargin2*p.alongMargin2,
        3.0f*p.outerLin2,9.0f*p.outerQuad2,3.0f*p.alongMargin2,
        7.0f*p.outerLin2,49.0f*p.outerQuad2,7.0f*p.alongMargin2,
        15.0f*p.outerLin2,225.0f*p.outerQuad2,15.0f*p.alongMargin2,
        stripY0,stripY1,yOffset,
        p.ringVisible && ringBlend!=nullptr && std::abs(p.planeD)>=1e-5f,
        hasRingShadow,
        hasRingShadow && std::abs(p.invRingSunDot)>10.0f,
    };
    const int w=p.box.right-p.box.left, h=p.box.bottom-p.box.top;
    if (w>=224 && h>=224) planetTier16<Native>(ctx);
    else if (w>=192 && h>=192) planetTier8<Native>(ctx);
    else if (w>=64 && h>=64) planetTier4<Native>(ctx);
    else planetTier2<Native>(ctx);
}

struct DistantStarProj {
    std::int16_t x, y;
    std::uint16_t coreColor;
    std::uint8_t hr, hg, hb;
    std::uint8_t radius;
};

void projectDistantStars(const Survey& game,const Camera& cam,DistantStarProj* out,int& count)
{
    count=0;
    const unsigned n=game.distantStarCount();
    for (unsigned i=0;i<n && count<static_cast<int>(maxDistantStars);++i) {
        const DistantStar ds=game.distantStar(i);
        const Vec rel=ds.center-cam.position;
        const Vec view=cam.toView(rel);
        if (view.z<=nearPlane) continue;
        const float invZ=focal/view.z;
        const int sx=width/2+static_cast<int>(std::clamp(view.x*invZ,-5000.0f,5000.0f));
        const int sy=height/2-static_cast<int>(std::clamp(view.y*invZ,-5000.0f,5000.0f));
        if (sx<-4 || sx>=width+4 || sy<-4 || sy>=height+4) continue;
        const float dist=magnitude(rel);
        const float angularPx=ds.radius*focal/std::max(dist,1.0f);
        const float lum=std::clamp(0.45f+angularPx*0.22f,0.45f,1.0f);
        const bool yellow=ds.kind==StarKind::yellowG;
        const Color baseCore=yellow ? Color{255,246,206} : Color{255,198,134};
        const Color baseHalo=yellow ? Color{254,174,68} : Color{226,56,36};
        const Color coreC=mix(spaceColor,baseCore,static_cast<int>(lum*256.0f));
        const int haloScale=static_cast<int>(lum*210.0f);
        const std::uint8_t rad=angularPx>=3.2f ? 3u : (angularPx>=1.8f ? 2u : 1u);
        out[count++]={
            static_cast<std::int16_t>(sx),
            static_cast<std::int16_t>(sy),
            packNative(coreC),
            static_cast<std::uint8_t>((baseHalo.r*haloScale)>>8),
            static_cast<std::uint8_t>((baseHalo.g*haloScale)>>8),
            static_cast<std::uint8_t>((baseHalo.b*haloScale)>>8),
            rad,
        };
    }
}

template<bool Native>
void renderDistantStars(const DistantStarProj* stars,int count,std::uint16_t* dst,
                        int stripY0,int stripY1,int yOffset)
{
    // Draw back-to-front (distantStars_ is sorted nearest-first) so closer landmarks overwrite farther ones.
    for (int i=count-1;i>=0;--i) {
        const auto& s=stars[i];
        const int r=static_cast<int>(s.radius);
        if (s.y+r<stripY0 || s.y-r>=stripY1) continue;
        const int y0=std::max(stripY0,static_cast<int>(s.y)-r);
        const int y1=std::min(stripY1,static_cast<int>(s.y)+r+1);
        const int x0=std::max(0,static_cast<int>(s.x)-r);
        const int x1=std::min(width,static_cast<int>(s.x)+r+1);
        const int r2=r*r;
        const std::uint16_t corePx=Native ? s.coreColor : __builtin_bswap16(s.coreColor);
        for (int y=y0;y<y1;++y) {
            auto* row=dst+(y-yOffset)*width;
            const int dy=y-s.y;
            const int dy2=dy*dy;
            for (int x=x0;x<x1;++x) {
                const int dx=x-s.x;
                const int d2=dx*dx+dy2;
                if (d2==0) {
                    row[x]=corePx;
                } else if (d2<=r2) {
                    const int w=((r2+1-d2)*256)/(r2+1);
                    const int round=(y&1) ? ((x&1) ? 96 : 224) : ((x&1) ? 160 : 32);
                    addCoronaPixel<Native>(row[x],(s.hr*w)>>8,(s.hg*w)>>8,(s.hb*w)>>8,round);
                }
            }
        }
    }
}

FAR_DAYLIGHT_ALWAYS_INLINE Color sampleMoonSurfaceFast(const SpaceMaps::MoonSurface& map,Vec normal)
{
    const float scale=fastRecipPos(std::abs(normal.x)+std::abs(normal.y)+std::abs(normal.z));
    float u=normal.x*scale, v=normal.y*scale;
    if (normal.z<0.0f) {
        const float folded=(1.0f-std::abs(v))*signOf(u);
        v=(1.0f-std::abs(u))*signOf(v);
        u=folded;
    }
    const float s=std::clamp((u+1.0f)*moonMapSize*0.5f-0.5f,0.0f,moonMapSize-1.0f);
    const float t=std::clamp((v+1.0f)*moonMapSize*0.5f-0.5f,0.0f,moonMapSize-1.0f);
    const int x=std::min(static_cast<int>(s),moonMapSize-2), y=std::min(static_cast<int>(t),moonMapSize-2);
    const auto* texel=map.data()+y*moonMapSize+x;
    const std::uint32_t dx=static_cast<std::uint32_t>((s-static_cast<float>(x))*32.0f);
    const std::uint32_t dy=static_cast<std::uint32_t>((t-static_cast<float>(y))*32.0f);
    const std::uint32_t idx=32u-dx, idy=32u-dy;
    const std::uint32_t top=((expand565(texel[0])*idx+expand565(texel[1])*dx+0x02008010u)>>5)&0x07e0f81fu;
    const std::uint32_t bot=((expand565(texel[moonMapSize])*idx+expand565(texel[moonMapSize+1])*dx+0x02008010u)>>5)&0x07e0f81fu;
    const std::uint32_t c=top*idy+bot*dy+0x00801002u;
    return {static_cast<int>((c>>13)&255u),static_cast<int>(c>>24),static_cast<int>((c>>2)&255u)};
}

#if defined(__GNUC__) || defined(__clang__)
__attribute__((noinline))
#endif
Color analyticMoonAlbedoFast(MoonKind kind,std::uint32_t seed,Vec bodyNormal)
{
    const auto& pal=moonPalettes[moonKindIndex(kind)];
    const float macro=noise(bodyNormal*3.1f,seed^0x13579bdfu);
    const float mid=noise(bodyNormal*8.5f,seed^0x2468ace1u);
    float tone;
    if (kind==MoonKind::icy) {
        tone=0.56f+(macro-0.5f)*0.30f+(mid-0.5f)*0.18f;
    } else {
        const float maria=smooth(0.38f,0.62f,macro*0.72f+mid*0.28f);
        tone=0.24f+0.52f*maria+(mid-0.5f)*0.16f;
    }
    const int t=static_cast<int>(std::clamp(tone,0.0f,1.0f)*255.0f);
    return t<128 ? mix(pal.dark,pal.mid,t*2)
                 : mix(pal.mid,pal.bright,(t-128)*2);
}

FAR_DAYLIGHT_ALWAYS_INLINE Color shadeMoonCore(MoonKind kind,std::uint32_t seed,const SpaceMaps::MoonSurface* map,
                                               Vec worldNormalView,Vec bodyNormal,Vec hitPointView,Vec sunDirView,
                                               Vec parentDirView,float planetshineStrength,
                                               const MoonEclipseParams& eclipse,std::uint8_t* zoneTagOut=nullptr)
{
    const Color albedo=map ? sampleMoonSurfaceFast(*map,bodyNormal) : analyticMoonAlbedoFast(kind,seed,bodyNormal);
    const auto& pal=moonPalettes[moonKindIndex(kind)];
    const float ndotl=dot(worldNormalView,sunDirView);
    const float rawDay=std::max(0.0f,ndotl);
    // Airless regolith scatters softly across the lit hemisphere while keeping a crisp night terminator.
    const float regolithDay=rawDay>0.0f ? std::min(1.0f,0.20f*fastSqrtPos(rawDay)+0.88f*rawDay) : 0.0f;
    std::uint8_t tag=1u;
    if (ndotl>0.0f) tag|=0x02u;
    if (ndotl>0.06f) tag|=0x04u;
    float eclipseLit=1.0f;
    float umbraFactor=0.0f;
    if (eclipse.active && regolithDay>0.0f) {
        const Vec pRel=hitPointView-eclipse.parentCenterView;
        const float dBehind=-dot(pRel,eclipse.sunDirView);
        if (dBehind>0.0f) {
            const Vec perpVec=pRel+eclipse.sunDirView*dBehind;
            const float perp=fastSqrtPos(dot(perpVec,perpVec));
            const float rPenumbra=eclipse.parentRadius+dBehind*eclipse.tanStarAngle;
            if (perp<rPenumbra) {
                const float rUmbra=std::max(0.0f,eclipse.parentRadius-dBehind*eclipse.tanStarAngle);
                const float litT=smooth(rUmbra,rPenumbra,perp);
                eclipseLit=0.035f+0.965f*litT;
                umbraFactor=1.0f-litT;
                tag|=(perp<=rUmbra) ? 0x10u : 0x08u;
            }
        }
    }
    if (zoneTagOut) *zoneTagOut=tag;
    const float pShine=planetshineStrength>0.0f
        ? (std::max(0.0f,dot(worldNormalView,parentDirView))*planetshineStrength)
        : 0.0f;
    const float direct=regolithDay*eclipseLit+pShine;
    int r=pal.night.r+static_cast<int>(static_cast<float>(albedo.r)*direct+0.5f);
    int g=pal.night.g+static_cast<int>(static_cast<float>(albedo.g)*direct+0.5f);
    int b=pal.night.b+static_cast<int>(static_cast<float>(albedo.b)*direct+0.5f);
    if (eclipse.atmosphericParent && umbraFactor>0.01f && regolithDay>0.0f) {
        const float glow=regolithDay*umbraFactor;
        r+=static_cast<int>(static_cast<float>(albedo.r)*glow*0.14f);
        g+=static_cast<int>(static_cast<float>(albedo.g)*glow*0.045f);
        b+=static_cast<int>(static_cast<float>(albedo.b)*glow*0.02f);
    }
    return {std::min(255,r),std::min(255,g),std::min(255,b)};
}

struct MoonSetup {
    Vec center;
    Vec sun;
    Vec parentDir;
    Vec bodyRightView, bodyUpView, bodyFwdView;
    Rect box;
    float globe;
    float invRadius;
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

MoonSetup prepareMoon(const Camera& cam,const Survey& game,unsigned moonIndex)
{
    const auto& moon=game.moon(moonIndex);
    const auto& parent=game.world(moon.parentWorld);
    const auto& hostStar=game.star(moon.hostStar);
    const Vec center=cam.toView(moon.center-cam.position);
    const Rect box=sphereBounds(center,moon.radius);
    if (box.empty()) {
        return {{},{},{},{},{},{},box,0,0,0,0,0,{},moon.seed,moon.kind,
                static_cast<std::uint8_t>(moon.parentWorld),false,false,false,-1};
    }
    const float distSq=dot(center,center);
    const float dist=std::sqrt(distSq);
    const Vec sun=cam.toView(game.moonStarLight(moonIndex));
    const Vec parentDir=cam.toView(unit(parent.center-moon.center));
    const float parentSunlit=std::max(0.0f,dot(parentDir*-1.0f,sun));
    const float planetshine=parentSunlit*(parent.kind==WorldKind::gasGiant ? 0.055f : 0.045f);
    const MoonEclipseParams eclipse=prepareMoonEclipse(cam,parent,hostStar,center,moon.radius);
    return {
        center,
        sun,
        parentDir,
        cam.toView(moon.bodyRight),
        cam.toView(moon.bodyUp),
        cam.toView(moon.bodyForward),
        box,
        moon.radius*moon.radius-distSq,
        1.0f/moon.radius,
        planetshine,
        dist*moon.radius*pixelAngle,
        0.70710678f*dist*pixelAngle,
        eclipse,
        moon.seed,
        moon.kind,
        static_cast<std::uint8_t>(moon.parentWorld),
        true,
        false,
        dist>moon.radius+nearPlane*2.0f,
        -1,
    };
}

struct MoonCtx {
    const MoonSetup* m;
    const SpaceMaps::MoonSurface* map;
    std::uint16_t* dst;
    float edgeMargin2, edgeMargin4, edgeMargin8, edgeMargin16;
    float alongMargin2, a2Sq;
    float outerLin4, outerQuad4, alongMargin4;
    float outerLin8, outerQuad8, alongMargin8;
    float outerLin16, outerQuad16, alongMargin16;
    int stripY0, stripY1, yOffset;
};

struct MoonTile {
    PatchCorner a, b, c, d;
    int x, y;
};

inline bool smoothMoonPatch(PatchCorner a,PatchCorner b,PatchCorner c,PatchCorner d,int maxDelta,int maxTwist)
{
    const int rMin=std::min({a.r,b.r,c.r,d.r}), rMax=std::max({a.r,b.r,c.r,d.r});
    if (rMax-rMin>maxDelta || std::abs((a.r+d.r)-(b.r+c.r))>maxTwist) return false;
    const int gMin=std::min({a.g,b.g,c.g,d.g}), gMax=std::max({a.g,b.g,c.g,d.g});
    if (gMax-gMin>maxDelta || std::abs((a.g+d.g)-(b.g+c.g))>maxTwist) return false;
    const int bMin=std::min({a.b,b.b,c.b,d.b}), bMax=std::max({a.b,b.b,c.b,d.b});
    return bMax-bMin<=maxDelta && std::abs((a.b+d.b)-(b.b+c.b))<=maxTwist;
}

#if defined(__GNUC__) || defined(__clang__)
__attribute__((noinline))
#endif
std::uint32_t moonEvalCorner(const MoonCtx& ctx,int px,int py)
{
    const auto& m=*ctx.m;
    const float rx=(static_cast<float>(px)-width*0.5f)*pixelAngle;
    const float ry=(height*0.5f-static_cast<float>(py))*pixelAngle;
    const float q=rx*rx+ry*ry+1.0f;
    const float d=rx*m.center.x+ry*m.center.y+m.center.z;
    const float body=d*d+m.globe*q;
    if (d<=0.0f || body<=ctx.edgeMargin4) return 0u;
    const float tMoon=(d-fastSqrtPos(body))*fastRecipPos(q);
    if (tMoon<=nearPlane) return 0u;
    const Vec ray{rx,ry,1.0f};
    const Vec hitPt=ray*tMoon;
    const Vec nView=(hitPt-m.center)*m.invRadius;
    const Vec bn{dot(nView,m.bodyRightView),dot(nView,m.bodyUpView),dot(nView,m.bodyFwdView)};
    std::uint8_t tag=1u;
    const Color c=shadeMoonCore(m.kind,m.seed,ctx.map,nView,bn,hitPt,
                                m.sun,m.parentDir,m.planetshine,m.eclipse,&tag);
    const std::uint8_t flags=static_cast<std::uint8_t>(
        tag | (body>ctx.edgeMargin8 ? 0x40u : 0u) | (body>ctx.edgeMargin16 ? 0x80u : 0u));
    return (static_cast<std::uint32_t>(flags)<<24)|(static_cast<std::uint32_t>(c.r)<<16)|
           (static_cast<std::uint32_t>(c.g)<<8)|static_cast<std::uint32_t>(c.b);
}

template<bool Native>
#if defined(__GNUC__) || defined(__clang__)
__attribute__((noinline))
#endif
void moonSample(const MoonCtx& ctx,int x,int y)
{
    const auto& m=*ctx.m;
    const Vec ray=rayAt(static_cast<float>(x)+0.5f,static_cast<float>(y)+0.5f);
    const float q=dot(ray,ray);
    const float d=dot(ray,m.center);
    if (d<=0.0f) return;
    const float body=d*d+m.globe*q;
    if (body<0.0f) return;
    const float tMoon=(d-fastSqrtPos(body))*fastRecipPos(q);
    if (tMoon<=nearPlane) return;
    const Vec hitPt=ray*tMoon;
    const Vec nView=(hitPt-m.center)*m.invRadius;
    const Vec bn{dot(nView,m.bodyRightView),dot(nView,m.bodyUpView),dot(nView,m.bodyFwdView)};
    const Color col=shadeMoonCore(m.kind,m.seed,ctx.map,nView,bn,hitPt,
                                  m.sun,m.parentDir,m.planetshine,m.eclipse);
    ctx.dst[(y-ctx.yOffset)*width+x]=encodeColor<Native>(col);
}

template<bool Native>
FAR_DAYLIGHT_ALWAYS_INLINE void moonDrawCell(const MoonCtx& ctx,int x,int y,float rx,float ry,float qy,float d)
{
    const auto& m=*ctx.m;
    const float q=rx*rx+qy;
    const float body=d*d+m.globe*q;
    const float qBound=0.5f+0.5f*q;
    const float m2=ctx.edgeMargin2*qBound+ctx.a2Sq;
    if (d<=-ctx.alongMargin2 || body<-m2) return;
    if (d>ctx.alongMargin2 && body>m2) {
        const float tMoon=(d-fastSqrtPos(body))*fastRecipPos(q);
        const Vec ray{rx,ry,1.0f};
        const Vec hitPt=ray*tMoon;
        const Vec nView=(hitPt-m.center)*m.invRadius;
        const Vec bn{dot(nView,m.bodyRightView),dot(nView,m.bodyUpView),dot(nView,m.bodyFwdView)};
        const std::uint16_t px=encodeColor<Native>(
            shadeMoonCore(m.kind,m.seed,ctx.map,nView,bn,hitPt,
                          m.sun,m.parentDir,m.planetshine,m.eclipse));
        auto* r0=ctx.dst+(y-ctx.yOffset)*width+x;
        r0[0]=r0[1]=px;
        auto* r1=r0+width;
        r1[0]=r1[1]=px;
        return;
    }
    moonSample<Native>(ctx,x,y);
    moonSample<Native>(ctx,x+1,y);
    moonSample<Native>(ctx,x,y+1);
    moonSample<Native>(ctx,x+1,y+1);
}

#if defined(__GNUC__) || defined(__clang__)
template<bool Native>
__attribute__((noinline))
#else
template<bool Native>
#endif
void moonDrawSub4(const MoonCtx& ctx,const MoonTile& t)
{
    const int x=t.x, y=t.y;
    const PatchCorner a=t.a, b=t.b, c=t.c, d=t.d;
    const std::uint8_t c0=a.inside&0x3fu, c1=b.inside&0x3fu, c2=c.inside&0x3fu, c3=d.inside&0x3fu;
    if (c0 && c0==c1 && c0==c2 && c0==c3) {
        fillPlanetPatch<4,Native>({a.r,a.g,a.b},{b.r,b.g,b.b},{c.r,c.g,c.b},{d.r,d.g,d.b},
                                  ctx.dst,x,y,4,0,4,ctx.yOffset);
        return;
    }
    const auto& m=*ctx.m;
    const Vec ray=rayAt(static_cast<float>(x)+2.0f,static_cast<float>(y)+2.0f);
    const float q=dot(ray,ray);
    const float along=dot(ray,m.center);
    if (along*along+m.globe*q<-(ctx.outerLin4*(0.5f+0.5f*q)+ctx.outerQuad4) || along<=-ctx.alongMargin4) return;
    for (int dy=0;dy<4;dy+=2) {
        const float ry=(height*0.5f-(static_cast<float>(y+dy)+1.0f))*pixelAngle;
        const float qy=ry*ry+1.0f;
        const float cyz=ry*m.center.y+m.center.z;
        for (int dx=0;dx<4;dx+=2) {
            const float rx=(static_cast<float>(x+dx)+1.0f-width*0.5f)*pixelAngle;
            moonDrawCell<Native>(ctx,x+dx,y+dy,rx,ry,qy,rx*m.center.x+cyz);
        }
    }
}

#if defined(__GNUC__) || defined(__clang__)
template<bool Native>
__attribute__((noinline))
#else
template<bool Native>
#endif
void moonDrawSub8(const MoonCtx& ctx,const MoonTile& t)
{
    const int x=t.x, y=t.y;
    const PatchCorner a=t.a, b=t.b, c=t.c, d=t.d;
    if ((a.inside&0x40u) &&
        ((a.inside^b.inside)&0x7fu)==0 &&
        ((a.inside^c.inside)&0x7fu)==0 &&
        ((a.inside^d.inside)&0x7fu)==0 &&
        smoothMoonPatch(a,b,c,d,48,16)) {
        fillPlanetPatch<8,Native>({a.r,a.g,a.b},{b.r,b.g,b.b},{c.r,c.g,c.b},{d.r,d.g,d.b},
                                  ctx.dst,x,y,8,0,8,ctx.yOffset);
        return;
    }
    const auto& m=*ctx.m;
    const Vec ray=rayAt(static_cast<float>(x)+4.0f,static_cast<float>(y)+4.0f);
    const float q=dot(ray,ray);
    const float along=dot(ray,m.center);
    if (along*along+m.globe*q<-(ctx.outerLin8*(0.5f+0.5f*q)+ctx.outerQuad8) || along<=-ctx.alongMargin8) return;
    if (!(a.inside|b.inside|c.inside|d.inside)) {
        constexpr PatchCorner empty{0,0,0,0};
        moonDrawSub4<Native>(ctx,{empty,empty,empty,empty,x,y});
        moonDrawSub4<Native>(ctx,{empty,empty,empty,empty,x+4,y});
        moonDrawSub4<Native>(ctx,{empty,empty,empty,empty,x,y+4});
        moonDrawSub4<Native>(ctx,{empty,empty,empty,empty,x+4,y+4});
        return;
    }
    const PatchCorner topM=(a.inside|b.inside) ? unpackCorner(moonEvalCorner(ctx,x+4,y)) : PatchCorner{0,0,0,0};
    const PatchCorner leftM=(a.inside|c.inside) ? unpackCorner(moonEvalCorner(ctx,x,y+4)) : PatchCorner{0,0,0,0};
    const PatchCorner midM=unpackCorner(moonEvalCorner(ctx,x+4,y+4));
    const PatchCorner rightM=(b.inside|d.inside) ? unpackCorner(moonEvalCorner(ctx,x+8,y+4)) : PatchCorner{0,0,0,0};
    const PatchCorner botM=(c.inside|d.inside) ? unpackCorner(moonEvalCorner(ctx,x+4,y+8)) : PatchCorner{0,0,0,0};
    moonDrawSub4<Native>(ctx,{a,topM,leftM,midM,x,y});
    moonDrawSub4<Native>(ctx,{topM,b,midM,rightM,x+4,y});
    moonDrawSub4<Native>(ctx,{leftM,midM,c,botM,x,y+4});
    moonDrawSub4<Native>(ctx,{midM,rightM,botM,d,x+4,y+4});
}

#if defined(__GNUC__) || defined(__clang__)
template<bool Native>
__attribute__((noinline))
#else
template<bool Native>
#endif
void moonTier16(const MoonCtx& ctx)
{
    static_assert(width%16==0 && height%16==0 && bandHeight==16, "moonTier16 requires 16-aligned viewport and bands");
    const auto& m=*ctx.m;
    const Rect box=m.box;
    constexpr int step=16;
    constexpr int mid16ErrThresh=6;
    const int xGrid0=box.left&~15;
    const int xGrid1=std::min(width,(box.right+15)&~15);
    const int yGridTop=box.top&~15;
    const int yGridBot=std::min(height,(box.bottom+15)&~15);
    const int yStart=std::max(yGridTop,ctx.stripY0);
    const int yEnd=std::min(yGridBot,ctx.stripY1);
    if (yStart>=yEnd || xGrid0>=xGrid1) return;
    const int columns=(xGrid1-xGrid0)>>4;
    constexpr float rxStep=step*pixelAngle;
    const float dStep=rxStep*m.center.x;
    const float rx0=(static_cast<float>(xGrid0)-width*0.5f)*pixelAngle;
    std::array<PatchCorner,width/16+2> rows16[2];
    const auto row=[&](int buf,int y) {
        auto& samples=rows16[buf];
        const float ry=(height*0.5f-static_cast<float>(y))*pixelAngle;
        const float qy=ry*ry+1.0f;
        float rx=rx0;
        float d=rx*m.center.x+ry*m.center.y+m.center.z;
        for (int i=0;i<=columns;++i,rx+=rxStep,d+=dStep) {
            const float q=rx*rx+qy;
            const float body=d*d+m.globe*q;
            if (d>0.0f && body>ctx.edgeMargin4) {
                const float tMoon=(d-fastSqrtPos(body))*fastRecipPos(q);
                const Vec ray{rx,ry,1.0f};
                const Vec hitPt=ray*tMoon;
                const Vec nView=(hitPt-m.center)*m.invRadius;
                const Vec bn{dot(nView,m.bodyRightView),dot(nView,m.bodyUpView),dot(nView,m.bodyFwdView)};
                std::uint8_t tag=1u;
                const Color c=shadeMoonCore(m.kind,m.seed,ctx.map,nView,bn,hitPt,
                                            m.sun,m.parentDir,m.planetshine,m.eclipse,&tag);
                const std::uint8_t flags=static_cast<std::uint8_t>(
                    tag | (body>ctx.edgeMargin8 ? 0x40u : 0u) | (body>ctx.edgeMargin16 ? 0x80u : 0u));
                samples[i]={static_cast<std::uint8_t>(c.r),static_cast<std::uint8_t>(c.g),
                            static_cast<std::uint8_t>(c.b),flags};
            } else {
                samples[i]={0,0,0,0};
            }
        }
    };
    int near=0, far=1;
    row(near,yStart);
    for (int y=yStart;y<yEnd;y+=step) {
        row(far,y+step);
        int rightValidI=-1;
        PatchCorner prevRightM{};
        for (int i=0;i<columns;++i) {
            const int x=xGrid0+(i<<4);
            const auto a=rows16[near][i], b=rows16[near][i+1], c=rows16[far][i], d=rows16[far][i+1];
            PatchCorner midM{0,0,0,0};
            bool haveMid=false;
            if ((a.inside&0x80u) &&
                a.inside==b.inside && a.inside==c.inside && a.inside==d.inside &&
                smoothMoonPatch(a,b,c,d,48,16)) {
                midM=unpackCorner(moonEvalCorner(ctx,x+8,y+8));
                haveMid=true;
                const int ar=(a.r+b.r+c.r+d.r+2)>>2;
                const int ag=(a.g+b.g+c.g+d.g+2)>>2;
                const int ab=(a.b+b.b+c.b+d.b+2)>>2;
                if (midM.inside==a.inside &&
                    std::abs(static_cast<int>(midM.r)-ar)<=mid16ErrThresh &&
                    std::abs(static_cast<int>(midM.g)-ag)<=mid16ErrThresh &&
                    std::abs(static_cast<int>(midM.b)-ab)<=mid16ErrThresh) {
                    fillPlanetPatch<16,Native>({a.r,a.g,a.b},{b.r,b.g,b.b},{c.r,c.g,c.b},{d.r,d.g,d.b},
                                               ctx.dst,x,y,16,0,16,ctx.yOffset);
                    continue;
                }
            }
            if (!(a.inside|b.inside|c.inside|d.inside)) {
                const Vec ray=rayAt(static_cast<float>(x)+8.0f,static_cast<float>(y)+8.0f);
                const float q=dot(ray,ray);
                const float along=dot(ray,m.center);
                if (along*along+m.globe*q<-(ctx.outerLin16*(0.5f+0.5f*q)+ctx.outerQuad16) ||
                    along<=-ctx.alongMargin16) continue;
            }
            const PatchCorner topM=(a.inside|b.inside) ? unpackCorner(moonEvalCorner(ctx,x+8,y)) : PatchCorner{0,0,0,0};
            PatchCorner leftM{0,0,0,0};
            if (a.inside|c.inside) {
                leftM=(rightValidI==i) ? prevRightM : unpackCorner(moonEvalCorner(ctx,x,y+8));
            }
            if (!haveMid && (a.inside|b.inside|c.inside|d.inside)) {
                midM=unpackCorner(moonEvalCorner(ctx,x+8,y+8));
            }
            PatchCorner rightM{0,0,0,0};
            if (b.inside|d.inside) {
                rightM=unpackCorner(moonEvalCorner(ctx,x+16,y+8));
                prevRightM=rightM;
                rightValidI=i+1;
            }
            const PatchCorner botM=(c.inside|d.inside) ? unpackCorner(moonEvalCorner(ctx,x+8,y+16)) : PatchCorner{0,0,0,0};
            moonDrawSub8<Native>(ctx,{a,topM,leftM,midM,x,y});
            moonDrawSub8<Native>(ctx,{topM,b,midM,rightM,x+8,y});
            moonDrawSub8<Native>(ctx,{leftM,midM,c,botM,x,y+8});
            moonDrawSub8<Native>(ctx,{midM,rightM,botM,d,x+8,y+8});
        }
        std::swap(near,far);
    }
}

#if defined(__GNUC__) || defined(__clang__)
template<bool Native>
__attribute__((noinline))
#else
template<bool Native>
#endif
void moonTier8(const MoonCtx& ctx)
{
    static_assert(width%8==0 && height%8==0 && bandHeight%8==0, "moonTier8 requires 8-aligned viewport and bands");
    const auto& m=*ctx.m;
    const Rect box=m.box;
    constexpr int step=8;
    const int xGrid0=box.left&~7;
    const int xGrid1=std::min(width,(box.right+7)&~7);
    const int yGridTop=box.top&~7;
    const int yGridBot=std::min(height,(box.bottom+7)&~7);
    const int yStart=std::max(yGridTop,ctx.stripY0);
    const int yEnd=std::min(yGridBot,ctx.stripY1);
    if (yStart>=yEnd || xGrid0>=xGrid1) return;
    const int columns=(xGrid1-xGrid0)>>3;
    constexpr float rxStep=step*pixelAngle;
    const float dStep=rxStep*m.center.x;
    const float rx0=(static_cast<float>(xGrid0)-width*0.5f)*pixelAngle;
    std::array<PatchCorner,width/8+2> rows8[2];
    const auto row=[&](int buf,int y) {
        auto& samples=rows8[buf];
        const float ry=(height*0.5f-static_cast<float>(y))*pixelAngle;
        const float qy=ry*ry+1.0f;
        float rx=rx0;
        float d=rx*m.center.x+ry*m.center.y+m.center.z;
        for (int i=0;i<=columns;++i,rx+=rxStep,d+=dStep) {
            const float q=rx*rx+qy;
            const float body=d*d+m.globe*q;
            if (d>0.0f && body>ctx.edgeMargin4) {
                const float tMoon=(d-fastSqrtPos(body))*fastRecipPos(q);
                const Vec ray{rx,ry,1.0f};
                const Vec hitPt=ray*tMoon;
                const Vec nView=(hitPt-m.center)*m.invRadius;
                const Vec bn{dot(nView,m.bodyRightView),dot(nView,m.bodyUpView),dot(nView,m.bodyFwdView)};
                std::uint8_t tag=1u;
                const Color c=shadeMoonCore(m.kind,m.seed,ctx.map,nView,bn,hitPt,
                                            m.sun,m.parentDir,m.planetshine,m.eclipse,&tag);
                const std::uint8_t flags=static_cast<std::uint8_t>(tag|(body>ctx.edgeMargin8 ? 0x40u : 0u));
                samples[i]={static_cast<std::uint8_t>(c.r),static_cast<std::uint8_t>(c.g),
                            static_cast<std::uint8_t>(c.b),flags};
            } else {
                samples[i]={0,0,0,0};
            }
        }
    };
    int near=0, far=1;
    row(near,yStart);
    for (int y=yStart;y<yEnd;y+=step) {
        row(far,y+step);
        int rightValidI=-1;
        PatchCorner prevRightM{};
        for (int i=0;i<columns;++i) {
            const int x=xGrid0+(i<<3);
            const auto a=rows8[near][i], b=rows8[near][i+1], c=rows8[far][i], d=rows8[far][i+1];
            if ((a.inside&0x40u) &&
                ((a.inside^b.inside)&0x7fu)==0 &&
                ((a.inside^c.inside)&0x7fu)==0 &&
                ((a.inside^d.inside)&0x7fu)==0 &&
                smoothMoonPatch(a,b,c,d,48,16)) {
                fillPlanetPatch<8,Native>({a.r,a.g,a.b},{b.r,b.g,b.b},{c.r,c.g,c.b},{d.r,d.g,d.b},
                                          ctx.dst,x,y,8,0,8,ctx.yOffset);
                continue;
            }
            const Vec ray=rayAt(static_cast<float>(x)+4.0f,static_cast<float>(y)+4.0f);
            const float q=dot(ray,ray);
            const float along=dot(ray,m.center);
            if (along*along+m.globe*q<-(ctx.outerLin8*(0.5f+0.5f*q)+ctx.outerQuad8) || along<=-ctx.alongMargin8) continue;
            if (!(a.inside|b.inside|c.inside|d.inside)) {
                constexpr PatchCorner empty{0,0,0,0};
                moonDrawSub4<Native>(ctx,{empty,empty,empty,empty,x,y});
                moonDrawSub4<Native>(ctx,{empty,empty,empty,empty,x+4,y});
                moonDrawSub4<Native>(ctx,{empty,empty,empty,empty,x,y+4});
                moonDrawSub4<Native>(ctx,{empty,empty,empty,empty,x+4,y+4});
                continue;
            }
            const PatchCorner topM=(a.inside|b.inside) ? unpackCorner(moonEvalCorner(ctx,x+4,y)) : PatchCorner{0,0,0,0};
            const PatchCorner leftM=(a.inside|c.inside)
                ? ((rightValidI==i) ? prevRightM : unpackCorner(moonEvalCorner(ctx,x,y+4)))
                : PatchCorner{0,0,0,0};
            const PatchCorner midM=unpackCorner(moonEvalCorner(ctx,x+4,y+4));
            PatchCorner rightM{0,0,0,0};
            if (b.inside|d.inside) {
                rightM=unpackCorner(moonEvalCorner(ctx,x+8,y+4));
                prevRightM=rightM;
                rightValidI=i+1;
            }
            const PatchCorner botM=(c.inside|d.inside) ? unpackCorner(moonEvalCorner(ctx,x+4,y+8)) : PatchCorner{0,0,0,0};
            moonDrawSub4<Native>(ctx,{a,topM,leftM,midM,x,y});
            moonDrawSub4<Native>(ctx,{topM,b,midM,rightM,x+4,y});
            moonDrawSub4<Native>(ctx,{leftM,midM,c,botM,x,y+4});
            moonDrawSub4<Native>(ctx,{midM,rightM,botM,d,x+4,y+4});
        }
        std::swap(near,far);
    }
}

#if defined(__GNUC__) || defined(__clang__)
template<bool Native>
__attribute__((noinline))
#else
template<bool Native>
#endif
void moonTier4(const MoonCtx& ctx)
{
    static_assert(width%4==0 && height%4==0 && bandHeight%4==0, "moonTier4 requires 4-aligned viewport and bands");
    const auto& m=*ctx.m;
    const Rect box=m.box;
    constexpr int step=4;
    const int xGrid0=box.left&~3;
    const int xGrid1=std::min(width,(box.right+3)&~3);
    const int yGridTop=box.top&~3;
    const int yGridBot=std::min(height,(box.bottom+3)&~3);
    const int yStart=std::max(yGridTop,ctx.stripY0);
    const int yEnd=std::min(yGridBot,ctx.stripY1);
    if (yStart>=yEnd || xGrid0>=xGrid1) return;
    const int columns=(xGrid1-xGrid0)>>2;
    constexpr float rxStep=step*pixelAngle;
    const float dStep=rxStep*m.center.x;
    const float rx0=(static_cast<float>(xGrid0)-width*0.5f)*pixelAngle;
    std::array<PatchCorner,width/4+2> rows4[2];
    const auto row=[&](auto& samples,int y) {
        const float ry=(height*0.5f-static_cast<float>(y))*pixelAngle;
        const float qy=ry*ry+1.0f;
        float rx=rx0;
        float d=rx*m.center.x+ry*m.center.y+m.center.z;
        for (int i=0;i<=columns;++i,rx+=rxStep,d+=dStep) {
            const float q=rx*rx+qy;
            const float body=d*d+m.globe*q;
            if (d>0.0f && body>ctx.edgeMargin4) {
                const float tMoon=(d-fastSqrtPos(body))*fastRecipPos(q);
                const Vec ray{rx,ry,1.0f};
                const Vec hitPt=ray*tMoon;
                const Vec nView=(hitPt-m.center)*m.invRadius;
                const Vec bn{dot(nView,m.bodyRightView),dot(nView,m.bodyUpView),dot(nView,m.bodyFwdView)};
                std::uint8_t tag=1u;
                const Color c=shadeMoonCore(m.kind,m.seed,ctx.map,nView,bn,hitPt,
                                            m.sun,m.parentDir,m.planetshine,m.eclipse,&tag);
                samples[i]={static_cast<std::uint8_t>(c.r),static_cast<std::uint8_t>(c.g),
                            static_cast<std::uint8_t>(c.b),tag};
            } else {
                samples[i]={0,0,0,0};
            }
        }
    };
    int near=0, far=1;
    row(rows4[near],yStart);
    for (int y=yStart;y<yEnd;y+=step) {
        row(rows4[far],y+step);
        for (int i=0;i<columns;++i) {
            const int x=xGrid0+(i<<2);
            moonDrawSub4<Native>(ctx,{rows4[near][i],rows4[near][i+1],rows4[far][i],rows4[far][i+1],x,y});
        }
        std::swap(near,far);
    }
}

#if defined(__GNUC__) || defined(__clang__)
template<bool Native>
__attribute__((noinline))
#else
template<bool Native>
#endif
void moonTier2(const MoonCtx& ctx)
{
    static_assert(width%2==0 && height%2==0 && bandHeight%2==0, "moonTier2 requires 2-aligned viewport and bands");
    const auto& m=*ctx.m;
    const Rect box=m.box;
    const int xGrid0=box.left&~1;
    const int xGrid1=std::min(width,(box.right+1)&~1);
    const int yGridTop=box.top&~1;
    const int yGridBot=std::min(height,(box.bottom+1)&~1);
    const int yStart=std::max(yGridTop,ctx.stripY0);
    const int yEnd=std::min(yGridBot,ctx.stripY1);
    if (yStart>=yEnd || xGrid0>=xGrid1) return;
    constexpr float rxStep2=2.0f*pixelAngle;
    const float dStep2=rxStep2*m.center.x;
    const float rxStart=(static_cast<float>(xGrid0)+1.0f-width*0.5f)*pixelAngle;
    for (int y=yStart;y<yEnd;y+=2) {
        const float ry=(height*0.5f-(static_cast<float>(y)+1.0f))*pixelAngle;
        const float qy=ry*ry+1.0f;
        float rx=rxStart;
        float d=rx*m.center.x+ry*m.center.y+m.center.z;
        for (int x=xGrid0;x<xGrid1;x+=2,rx+=rxStep2,d+=dStep2) {
            moonDrawCell<Native>(ctx,x,y,rx,ry,qy,d);
        }
    }
}

#if defined(__GNUC__) || defined(__clang__)
template<bool Native>
__attribute__((noinline))
#else
template<bool Native>
#endif
void renderMoonFrontRing(const MoonSetup& m,const PlanetSetup& parent,
                         const SpaceMaps::RingBlendEntry* ringBlend,
                         std::uint16_t* dst,int stripY0,int stripY1,int yOffset)
{
    const int y0=std::max({stripY0,m.box.top,parent.ringBox.top});
    const int y1=std::min({stripY1,m.box.bottom,parent.ringBox.bottom});
    const int x0=std::max(m.box.left,parent.ringBox.left);
    const int x1=std::min(m.box.right,parent.ringBox.right);
    if (y0>=y1 || x0>=x1) return;
    const Vec ringEqN=parent.eqUp*(parent.planeD>0.0f ? 1.0f : -1.0f);
    const float ringAbsD=std::abs(parent.planeD);
    for (int y=y0;y<y1;++y) {
        auto* row=dst+(y-yOffset)*width;
        const float ry=(height*0.5f-(static_cast<float>(y)+0.5f))*pixelAngle;
        const float qy=ry*ry+1.0f;
        const float cyz=ry*m.center.y+m.center.z;
        const float wy=ry*ringEqN.y+ringEqN.z;
        for (int x=x0;x<x1;++x) {
            const float rx=(static_cast<float>(x)+0.5f-width*0.5f)*pixelAngle;
            const float w=rx*ringEqN.x+wy;
            if (w<=1e-6f) continue;
            const float d=rx*m.center.x+cyz;
            if (d<=0.0f) continue;
            const float q=rx*rx+qy;
            if (ringAbsD*q>=d*w) continue;
            const float body=d*d+m.globe*q;
            if (body<0.0f) continue;
            const float dmh=d-fastSqrtPos(body);
            if (dmh<=nearPlane*q || ringAbsD*q>=dmh*w) continue;
            blendBackRingPixel<Native>(parent,ringBlend,{rx,ry,1.0f},q,w,x,y,row[x]);
        }
    }
}

template<bool Native>
void renderMoon(const MoonSetup& m,const SpaceMaps::MoonSurface* map,
                const PlanetSetup* parent,const SpaceMaps::RingLutSlot* parentRingSlot,
                std::uint16_t* dst,int stripY0,int stripY1,int yOffset)
{
    if (!m.visible || m.box.bottom<=stripY0 || m.box.top>=stripY1) return;
    if (m.patchSafe) {
        const float outerLin2=1.4707821f*m.edgeScale;
        const float outerQuad2=(1.04f*m.alongMargin2)*(1.04f*m.alongMargin2);
        const MoonCtx ctx{
            &m,map,dst,
            1.48f*m.edgeScale,2.8f*m.edgeScale,6.5f*m.edgeScale,14.0f*m.edgeScale,
            m.alongMargin2,m.alongMargin2*m.alongMargin2,
            3.0f*outerLin2,9.0f*outerQuad2,3.0f*m.alongMargin2,
            7.0f*outerLin2,49.0f*outerQuad2,7.0f*m.alongMargin2,
            15.0f*outerLin2,225.0f*outerQuad2,15.0f*m.alongMargin2,
            stripY0,stripY1,yOffset,
        };
        const int w=m.box.right-m.box.left, h=m.box.bottom-m.box.top;
        if (w>=144 && h>=144) moonTier16<Native>(ctx);
        else if (w>=80 && h>=80) moonTier8<Native>(ctx);
        else if (w>=28 && h>=28) moonTier4<Native>(ctx);
        else moonTier2<Native>(ctx);
    } else {
        const int y0=std::max(m.box.top,stripY0);
        const int y1=std::min(m.box.bottom,stripY1);
        for (int y=y0;y<y1;++y) {
            auto* row=dst+(y-yOffset)*width;
            const float ry=(height*0.5f-(static_cast<float>(y)+0.5f))*pixelAngle;
            const float qy=ry*ry+1.0f;
            const float cyz=ry*m.center.y+m.center.z;
            for (int x=m.box.left;x<m.box.right;++x) {
                const float rx=(static_cast<float>(x)+0.5f-width*0.5f)*pixelAngle;
                const float q=rx*rx+qy;
                const float d=rx*m.center.x+cyz;
                if (d<=0.0f) continue;
                const float body=d*d+m.globe*q;
                if (body<0.0f) continue;
                const float tMoon=(d-fastSqrtPos(body))*fastRecipPos(q);
                if (tMoon<=nearPlane) continue;
                const Vec ray{rx,ry,1.0f};
                const Vec hitPt=ray*tMoon;
                const Vec nView=(hitPt-m.center)*m.invRadius;
                const Vec bn{dot(nView,m.bodyRightView),dot(nView,m.bodyUpView),dot(nView,m.bodyFwdView)};
                const Color col=shadeMoonCore(m.kind,m.seed,map,nView,bn,hitPt,
                                              m.sun,m.parentDir,m.planetshine,m.eclipse);
                row[x]=encodeColor<Native>(col);
            }
        }
    }
    if (m.checkFrontRing && parent!=nullptr && parentRingSlot!=nullptr) {
        renderMoonFrontRing<Native>(m,*parent,parentRingSlot->blend.data(),dst,stripY0,stripY1,yOffset);
    }
}

enum class SpaceBodyKind : std::uint8_t { world = 0, star = 1, moon = 2 };

struct SpaceBody {
    float surfaceDist;
    unsigned slot;
    SpaceBodyKind kind;
};

struct SpaceJob {
    const Camera* cam;
    const SpaceMaps* maps;
    std::uint16_t* out;
    std::uint16_t* const* bandPixels;
    RenderProfile* profile;
    BandPostOp postOp;
    std::array<SpaceBody,maxActiveWorlds+maxActiveStars+maxActiveMoons> bodies;
    unsigned bodyCount;
    std::array<PlanetSetup,maxActiveWorlds> planets;
    std::array<StarSetup,maxActiveStars> starDiscs;
    std::array<MoonSetup,maxActiveMoons> moons;
    DustSetup dust;
    float dustSurfaceDist;
    std::array<ProjectedStar,maxProjectedStars> stars;
    int starCount;
    bool starsOverflow;
    std::array<DistantStarProj,maxDistantStars> distantStars;
    int distantStarCount;
};

#if defined(__GNUC__) || defined(__clang__)
__attribute__((noinline))
#endif
void prepareMaps(const Survey& game,SpaceMaps& maps,
                 std::array<PlanetSetup,maxActiveWorlds>& planets,unsigned wc,
                 std::array<StarSetup,maxActiveStars>& starDiscs,unsigned sc,
                 std::array<MoonSetup,maxActiveMoons>& moons,unsigned mc,
                 DustSetup& dust,SpaceBakeMode bakeMode,ParallelExecutor parallel)
{
    for (unsigned i=0;i<wc;++i) planets[i].cacheSlot=-1;
    for (unsigned i=0;i<sc;++i) starDiscs[i].cacheSlot=-1;
    for (unsigned i=0;i<mc;++i) moons[i].cacheSlot=-1;
    dust.bakedReady=false;

    auto makeWorldKey=[&](unsigned i) -> SpaceMaps::WorldKey {
        const auto& world=game.world(i);
        return {world.id,world.seed,world.kind,world.communityCount,world.radius,world.phase,
                world.habitatNormal,world.channelAcross,true};
    };
    auto makeStarKey=[&](unsigned i) -> SpaceMaps::StarKey {
        const auto& star=game.star(i);
        return {star.id,star.seed,star.kind,true};
    };
    auto makeMoonKey=[&](unsigned i) -> SpaceMaps::MoonKey {
        const auto& moon=game.moon(i);
        return {moon.id,moon.seed,moon.kind,true};
    };

    if (bakeMode==SpaceBakeMode::none) {
        for (unsigned i=0;i<wc;++i) {
            if (!planets[i].visible) continue;
            const auto key=makeWorldKey(i);
            for (unsigned s=0;s<SpaceMaps::worldCacheSlots;++s) {
                const auto& slot=maps.worldSlots[s];
                if (sameWorldKey(slot.key,key) && slot.bakedRows==mapSize) {
                    planets[i].cacheSlot=static_cast<std::int8_t>(s);
                    break;
                }
            }
        }
        for (unsigned i=0;i<sc;++i) {
            if (!starDiscs[i].visible) continue;
            const auto key=makeStarKey(i);
            for (unsigned s=0;s<SpaceMaps::starCacheSlots;++s) {
                const auto& slot=maps.starSlots[s];
                if (sameStarKey(slot.key,key) && slot.bakedRows==starMapSize) {
                    starDiscs[i].cacheSlot=static_cast<std::int8_t>(s);
                    break;
                }
            }
        }
        for (unsigned i=0;i<mc;++i) {
            if (!moons[i].visible) continue;
            const auto key=makeMoonKey(i);
            for (unsigned s=0;s<SpaceMaps::moonCacheSlots;++s) {
                const auto& slot=maps.moonSlots[s];
                if (sameMoonKey(slot.key,key) && slot.bakedRows==moonMapSize) {
                    moons[i].cacheSlot=static_cast<std::int8_t>(s);
                    break;
                }
            }
        }
        if (game.hasDust() && dust.visible) dust.bakedReady=maps.dustReadyFor(game.dustSeed());
        return;
    }

    const std::uint64_t tick=++maps.lruClock;
    int assignedWorld[maxActiveWorlds]{-1,-1,-1,-1};
    int assignedStar[maxActiveStars]{-1,-1,-1,-1};
    int assignedMoon[maxActiveMoons]{-1,-1,-1,-1,-1,-1,-1,-1};
    float worldApparent[maxActiveWorlds]{};
    float starApparent[maxActiveStars]{};
    float moonApparent[maxActiveMoons]{};

    // Pass 1 (worlds): lookup by BodyId, touch hits, and reuse slot in-place on key mismatch.
    for (unsigned i=0;i<wc;++i) {
        if (!planets[i].visible) continue;
        const auto& world=game.world(i);
        const auto key=makeWorldKey(i);
        worldApparent[i]=apparentDiameterPx(dot(planets[i].center,planets[i].center),world.radius);
        int found=-1;
        for (unsigned s=0;s<SpaceMaps::worldCacheSlots;++s) {
            const auto& slot=maps.worldSlots[s];
            if (!slot.key.valid) continue;
            if ((world.id!=0ull && slot.key.id==world.id) || (world.id==0ull && sameWorldKey(slot.key,key))) {
                found=static_cast<int>(s);
                break;
            }
        }
        if (found>=0) {
            auto& slot=maps.worldSlots[static_cast<unsigned>(found)];
            if (sameWorldKey(slot.key,key)) {
                slot.lastUsed=tick;
                if (slot.bakedRows==mapSize) ++maps.worldHits;
            } else {
                slot.key=key;
                slot.bakedRows=0;
                slot.lastUsed=tick;
            }
            assignedWorld[i]=found;
        }
    }

    // Pass 2 (worlds): allocate empty or LRU slot for visible misses above threshold (or full bake).
    for (unsigned i=0;i<wc;++i) {
        if (!planets[i].visible || assignedWorld[i]>=0) continue;
        if (bakeMode!=SpaceBakeMode::full && worldApparent[i]<SpaceMaps::minPlanetBakePx) continue;
        unsigned victim=SpaceMaps::worldCacheSlots;
        for (unsigned s=0;s<SpaceMaps::worldCacheSlots;++s) {
            if (!maps.worldSlots[s].key.valid) {
                victim=s;
                break;
            }
        }
        if (victim==SpaceMaps::worldCacheSlots) {
            victim=0;
            for (unsigned s=1;s<SpaceMaps::worldCacheSlots;++s) {
                if (maps.worldSlots[s].lastUsed<maps.worldSlots[victim].lastUsed) victim=s;
            }
            ++maps.worldEvictions;
        }
        maps.worldSlots[victim]={makeWorldKey(i),0,tick};
        assignedWorld[i]=static_cast<int>(victim);
    }

    // Pass 1 (stars): lookup by BodyId, touch hits, and reuse slot in-place on key mismatch.
    for (unsigned i=0;i<sc;++i) {
        if (!starDiscs[i].visible) continue;
        const auto& star=game.star(i);
        const auto key=makeStarKey(i);
        starApparent[i]=apparentDiameterPx(starDiscs[i].distSq,star.radius);
        int found=-1;
        for (unsigned s=0;s<SpaceMaps::starCacheSlots;++s) {
            const auto& slot=maps.starSlots[s];
            if (!slot.key.valid) continue;
            if ((star.id!=0ull && slot.key.id==star.id) || (star.id==0ull && sameStarKey(slot.key,key))) {
                found=static_cast<int>(s);
                break;
            }
        }
        if (found>=0) {
            auto& slot=maps.starSlots[static_cast<unsigned>(found)];
            if (sameStarKey(slot.key,key)) {
                slot.lastUsed=tick;
                if (slot.bakedRows==starMapSize) ++maps.starHits;
            } else {
                slot.key=key;
                slot.bakedRows=0;
                slot.lastUsed=tick;
            }
            assignedStar[i]=found;
        }
    }

    // Pass 2 (stars): allocate empty or LRU slot for visible misses above threshold (or full bake).
    for (unsigned i=0;i<sc;++i) {
        if (!starDiscs[i].visible || assignedStar[i]>=0) continue;
        if (bakeMode!=SpaceBakeMode::full && starApparent[i]<SpaceMaps::minStarBakePx) continue;
        unsigned victim=SpaceMaps::starCacheSlots;
        for (unsigned s=0;s<SpaceMaps::starCacheSlots;++s) {
            if (!maps.starSlots[s].key.valid) {
                victim=s;
                break;
            }
        }
        if (victim==SpaceMaps::starCacheSlots) {
            victim=0;
            for (unsigned s=1;s<SpaceMaps::starCacheSlots;++s) {
                if (maps.starSlots[s].lastUsed<maps.starSlots[victim].lastUsed) victim=s;
            }
            ++maps.starEvictions;
        }
        maps.starSlots[victim]={makeStarKey(i),0,tick};
        assignedStar[i]=static_cast<int>(victim);
    }

    // Pass 1 (moons): lookup by BodyId, touch hits, and reuse slot in-place on key mismatch.
    bool moonSlotUsed[SpaceMaps::moonCacheSlots]{};
    float moonSlotMaxApparent[SpaceMaps::moonCacheSlots]{};
    bool moonHitReady[maxActiveMoons]{};
    for (unsigned i=0;i<mc;++i) {
        if (!moons[i].visible) continue;
        const auto& moon=game.moon(i);
        const auto key=makeMoonKey(i);
        moonApparent[i]=apparentDiameterPx(dot(moons[i].center,moons[i].center),moon.radius);
        int found=-1;
        for (unsigned s=0;s<SpaceMaps::moonCacheSlots;++s) {
            const auto& slot=maps.moonSlots[s];
            if (!slot.key.valid) continue;
            if ((moon.id!=0ull && slot.key.id==moon.id) || (moon.id==0ull && sameMoonKey(slot.key,key))) {
                found=static_cast<int>(s);
                break;
            }
        }
        if (found>=0) {
            const unsigned su=static_cast<unsigned>(found);
            auto& slot=maps.moonSlots[su];
            if (sameMoonKey(slot.key,key)) {
                slot.lastUsed=tick;
                moonHitReady[i]=(slot.bakedRows==moonMapSize);
            } else {
                slot.key=key;
                slot.bakedRows=0;
                slot.lastUsed=tick;
            }
            assignedMoon[i]=found;
            moonSlotUsed[su]=true;
            moonSlotMaxApparent[su]=std::max(moonSlotMaxApparent[su],moonApparent[i]);
        }
    }

    // Pass 2 (moons): allocate empty, off-frame LRU, or strictly smaller on-screen slot in
    // descending apparent-size order so maxActiveMoons (8) > moonCacheSlots (6) never aliases slots.
    unsigned moonMissOrder[maxActiveMoons]{};
    unsigned moonMissCount=0;
    for (unsigned i=0;i<mc;++i) {
        if (!moons[i].visible || assignedMoon[i]>=0) continue;
        if (bakeMode!=SpaceBakeMode::full && moonApparent[i]<SpaceMaps::minMoonBakePx) continue;
        moonMissOrder[moonMissCount++]=i;
    }
    for (unsigned k=1;k<moonMissCount;++k) {
        const unsigned idx=moonMissOrder[k];
        unsigned j=k;
        while (j>0 && moonApparent[moonMissOrder[j-1]]<moonApparent[idx]) {
            moonMissOrder[j]=moonMissOrder[j-1];
            --j;
        }
        moonMissOrder[j]=idx;
    }
    for (unsigned k=0;k<moonMissCount;++k) {
        const unsigned i=moonMissOrder[k];
        unsigned victim=SpaceMaps::moonCacheSlots;
        for (unsigned s=0;s<SpaceMaps::moonCacheSlots;++s) {
            if (!maps.moonSlots[s].key.valid) {
                victim=s;
                break;
            }
        }
        if (victim==SpaceMaps::moonCacheSlots) {
            for (unsigned s=0;s<SpaceMaps::moonCacheSlots;++s) {
                if (moonSlotUsed[s]) continue;
                if (victim==SpaceMaps::moonCacheSlots ||
                    maps.moonSlots[s].lastUsed<maps.moonSlots[victim].lastUsed) {
                    victim=s;
                }
            }
        }
        if (victim==SpaceMaps::moonCacheSlots) {
            for (unsigned s=0;s<SpaceMaps::moonCacheSlots;++s) {
                if (moonSlotMaxApparent[s]<moonApparent[i] &&
                    (victim==SpaceMaps::moonCacheSlots ||
                     moonSlotMaxApparent[s]<moonSlotMaxApparent[victim])) {
                    victim=s;
                }
            }
            if (victim==SpaceMaps::moonCacheSlots) break;
            for (unsigned j=0;j<mc;++j) {
                if (assignedMoon[j]==static_cast<int>(victim)) assignedMoon[j]=-1;
            }
        }
        if (maps.moonSlots[victim].key.valid) ++maps.moonEvictions;
        maps.moonSlots[victim]={makeMoonKey(i),0,tick};
        assignedMoon[i]=static_cast<int>(victim);
        moonSlotUsed[victim]=true;
        moonSlotMaxApparent[victim]=moonApparent[i];
    }
    for (unsigned i=0;i<mc;++i) {
        if (assignedMoon[i]>=0 && moonHitReady[i]) ++maps.moonHits;
    }

    // Dust tracking: only reset/bake when visible and above threshold (or full bake).
    float dustApparent=0.0f;
    bool dustEligible=false;
    if (game.hasDust() && dust.visible) {
        dustApparent=apparentDiameterPx(dust.distanceSquared,dustRadius);
        const std::uint32_t seed=game.dustSeed();
        if (maps.dustValid && maps.dustSeed==seed) {
            dustEligible=(maps.dustBakedSlices<dustSize) &&
                         (bakeMode==SpaceBakeMode::full || dustApparent>=SpaceMaps::minDustBakePx);
        } else if (bakeMode==SpaceBakeMode::full || dustApparent>=SpaceMaps::minDustBakePx) {
            maps.dustSeed=seed;
            maps.dustBakedSlices=0;
            maps.dustValid=true;
            dustEligible=true;
        }
    }

    // Pass 3: execute either full synchronous bake or unified per-frame incremental budget.
    if (bakeMode==SpaceBakeMode::full) {
        for (unsigned i=0;i<wc;++i) {
            if (assignedWorld[i]<0) continue;
            const unsigned s=static_cast<unsigned>(assignedWorld[i]);
            auto& slot=maps.worldSlots[s];
            if (slot.bakedRows<mapSize) {
                const int rows=mapSize-slot.bakedRows;
                bakeWorldRows(game,i,maps.surfaces[s],slot.bakedRows,mapSize,parallel);
                slot.bakedRows=mapSize;
                maps.worldBakeRowsTotal+=static_cast<std::uint32_t>(rows);
            }
        }
        for (unsigned i=0;i<sc;++i) {
            if (assignedStar[i]<0) continue;
            const unsigned s=static_cast<unsigned>(assignedStar[i]);
            auto& slot=maps.starSlots[s];
            if (slot.bakedRows<starMapSize) {
                const int rows=starMapSize-slot.bakedRows;
                bakeStarRows(game.star(i),maps.stars[s],slot.bakedRows,starMapSize,parallel);
                slot.bakedRows=starMapSize;
                maps.starBakeRowsTotal+=static_cast<std::uint32_t>(rows);
            }
        }
        for (unsigned i=0;i<mc;++i) {
            if (assignedMoon[i]<0) continue;
            const unsigned s=static_cast<unsigned>(assignedMoon[i]);
            auto& slot=maps.moonSlots[s];
            if (slot.bakedRows<moonMapSize) {
                const int rows=moonMapSize-slot.bakedRows;
                bakeMoonRows(game.moon(i),maps.moons[s],slot.bakedRows,moonMapSize,parallel);
                slot.bakedRows=moonMapSize;
                maps.moonBakeRowsTotal+=static_cast<std::uint32_t>(rows);
            }
        }
        if (dustEligible && maps.dustBakedSlices<dustSize) {
            const int slices=dustSize-maps.dustBakedSlices;
            bakeDustSlices(maps.dustSeed,maps,maps.dustBakedSlices,dustSize,parallel);
            maps.dustBakedSlices=dustSize;
            maps.dustBakeSlicesTotal+=static_cast<std::uint32_t>(slices);
        }
    } else {
        int budget=SpaceMaps::frameBakeBudgetUnits;
        while (budget>0) {
            int bestKind=0; // 1=world, 2=star, 3=dust, 4=moon
            unsigned bestIdx=0;
            float bestScore=-1.0f;
            for (unsigned i=0;i<wc;++i) {
                if (assignedWorld[i]<0 || worldApparent[i]<SpaceMaps::minPlanetBakePx) continue;
                const auto& slot=maps.worldSlots[static_cast<unsigned>(assignedWorld[i])];
                if (slot.bakedRows<mapSize && worldApparent[i]>bestScore) {
                    bestKind=1;
                    bestIdx=i;
                    bestScore=worldApparent[i];
                }
            }
            for (unsigned i=0;i<sc;++i) {
                if (assignedStar[i]<0 || starApparent[i]<SpaceMaps::minStarBakePx) continue;
                const auto& slot=maps.starSlots[static_cast<unsigned>(assignedStar[i])];
                if (slot.bakedRows<starMapSize && starApparent[i]>bestScore) {
                    bestKind=2;
                    bestIdx=i;
                    bestScore=starApparent[i];
                }
            }
            for (unsigned i=0;i<mc;++i) {
                if (assignedMoon[i]<0 || moonApparent[i]<SpaceMaps::minMoonBakePx) continue;
                const auto& slot=maps.moonSlots[static_cast<unsigned>(assignedMoon[i])];
                if (slot.bakedRows<moonMapSize && moonApparent[i]>bestScore) {
                    bestKind=4;
                    bestIdx=i;
                    bestScore=moonApparent[i];
                }
            }
            if (dustEligible && maps.dustBakedSlices<dustSize &&
                budget>=SpaceMaps::dustBakeUnitsPerSlice && dustApparent>bestScore) {
                bestKind=3;
                bestScore=dustApparent;
            }
            if (bestKind==0) break;
            if (bestKind==1) {
                const unsigned s=static_cast<unsigned>(assignedWorld[bestIdx]);
                auto& slot=maps.worldSlots[s];
                const int rows=std::min(mapSize-slot.bakedRows,budget*SpaceMaps::planetBakeRowsPerUnit);
                bakeWorldRows(game,bestIdx,maps.surfaces[s],slot.bakedRows,slot.bakedRows+rows,parallel);
                slot.bakedRows+=rows;
                maps.worldBakeRowsTotal+=static_cast<std::uint32_t>(rows);
                budget-=(rows+SpaceMaps::planetBakeRowsPerUnit-1)/SpaceMaps::planetBakeRowsPerUnit;
            } else if (bestKind==2) {
                const unsigned s=static_cast<unsigned>(assignedStar[bestIdx]);
                auto& slot=maps.starSlots[s];
                const int rows=std::min(starMapSize-slot.bakedRows,budget*SpaceMaps::starBakeRowsPerUnit);
                bakeStarRows(game.star(bestIdx),maps.stars[s],slot.bakedRows,slot.bakedRows+rows,parallel);
                slot.bakedRows+=rows;
                maps.starBakeRowsTotal+=static_cast<std::uint32_t>(rows);
                budget-=(rows+SpaceMaps::starBakeRowsPerUnit-1)/SpaceMaps::starBakeRowsPerUnit;
            } else if (bestKind==4) {
                const unsigned s=static_cast<unsigned>(assignedMoon[bestIdx]);
                auto& slot=maps.moonSlots[s];
                const int rows=std::min(moonMapSize-slot.bakedRows,budget*SpaceMaps::moonBakeRowsPerUnit);
                bakeMoonRows(game.moon(bestIdx),maps.moons[s],slot.bakedRows,slot.bakedRows+rows,parallel);
                slot.bakedRows+=rows;
                maps.moonBakeRowsTotal+=static_cast<std::uint32_t>(rows);
                budget-=(rows+SpaceMaps::moonBakeRowsPerUnit-1)/SpaceMaps::moonBakeRowsPerUnit;
            } else {
                const int slices=std::min(dustSize-maps.dustBakedSlices,budget/SpaceMaps::dustBakeUnitsPerSlice);
                bakeDustSlices(maps.dustSeed,maps,maps.dustBakedSlices,maps.dustBakedSlices+slices,parallel);
                maps.dustBakedSlices+=slices;
                maps.dustBakeSlicesTotal+=static_cast<std::uint32_t>(slices);
                budget-=slices*SpaceMaps::dustBakeUnitsPerSlice;
            }
        }
    }

    // Pass 4: bind only completed slots so workers never read partially baked surfaces.
    for (unsigned i=0;i<wc;++i) {
        if (assignedWorld[i]>=0 && maps.worldSlots[static_cast<unsigned>(assignedWorld[i])].bakedRows==mapSize) {
            planets[i].cacheSlot=static_cast<std::int8_t>(assignedWorld[i]);
        }
    }
    for (unsigned i=0;i<sc;++i) {
        if (assignedStar[i]>=0 && maps.starSlots[static_cast<unsigned>(assignedStar[i])].bakedRows==starMapSize) {
            starDiscs[i].cacheSlot=static_cast<std::int8_t>(assignedStar[i]);
        }
    }
    for (unsigned i=0;i<mc;++i) {
        if (assignedMoon[i]>=0 && maps.moonSlots[static_cast<unsigned>(assignedMoon[i])].bakedRows==moonMapSize) {
            moons[i].cacheSlot=static_cast<std::int8_t>(assignedMoon[i]);
        }
    }
    if (game.hasDust() && dust.visible) dust.bakedReady=maps.dustReadyFor(game.dustSeed());
}

template<bool Native>
void renderSpaceRange(const SpaceJob& job,std::uint16_t* dst,int stripY0,int stripY1,int yOffset)
{
    starfieldStrip<Native>(*job.cam,job.stars.data(),job.starCount,job.starsOverflow,dst,stripY0,stripY1,yOffset);
    renderDistantStars<Native>(job.distantStars.data(),job.distantStarCount,dst,stripY0,stripY1,yOffset);
    bool drewDust=!job.dust.visible;
    for (unsigned bi=0;bi<job.bodyCount;++bi) {
        const auto& body=job.bodies[bi];
        if (!drewDust && job.dustSurfaceDist>=body.surfaceDist) {
            nebula<Native>(job.dust,*job.cam,*job.maps,dst,stripY0,stripY1,yOffset);
            drewDust=true;
        }
        if (body.kind==SpaceBodyKind::star) {
            const auto& s=job.starDiscs[body.slot];
            const SpaceMaps::StarSurface* map=s.cacheSlot>=0
                ? &job.maps->stars[static_cast<unsigned>(s.cacheSlot)] : nullptr;
            renderStar<Native>(s,map,dst,stripY0,stripY1,yOffset);
        } else if (body.kind==SpaceBodyKind::world) {
            const auto& p=job.planets[body.slot];
            const SpaceMaps::Surface* map=p.cacheSlot>=0
                ? &job.maps->surfaces[static_cast<unsigned>(p.cacheSlot)] : nullptr;
            const SpaceMaps::RingLutSlot* ringSlot=p.ringLutSlot>=0
                ? &job.maps->ringLuts[static_cast<unsigned>(p.ringLutSlot)] : nullptr;
            planet<Native>(p,map,ringSlot,dst,stripY0,stripY1,yOffset);
            if (p.ringVisible) renderRing<Native>(p,ringSlot,dst,stripY0,stripY1,yOffset);
        } else {
            const auto& m=job.moons[body.slot];
            const SpaceMaps::MoonSurface* map=m.cacheSlot>=0
                ? &job.maps->moons[static_cast<unsigned>(m.cacheSlot)] : nullptr;
            const PlanetSetup* parent=&job.planets[m.parentWorld];
            const SpaceMaps::RingLutSlot* ringSlot=(m.checkFrontRing && parent->ringLutSlot>=0)
                ? &job.maps->ringLuts[static_cast<unsigned>(parent->ringLutSlot)] : nullptr;
            renderMoon<Native>(m,map,parent,ringSlot,dst,stripY0,stripY1,yOffset);
        }
    }
    if (!drewDust) nebula<Native>(job.dust,*job.cam,*job.maps,dst,stripY0,stripY1,yOffset);
}
}

MoonEclipseParams prepareMoonEclipse(const Camera& cam,const World& parent,
                                     const Star& hostStar,Vec moonCenterView,float moonRadius)
{
    MoonEclipseParams out{};
    const Vec toStarWorld=hostStar.center-parent.center;
    const float dStar=magnitude(toStarWorld);
    if (dStar<=hostStar.radius+parent.radius) return out;
    out.parentCenterView=cam.toView(parent.center-cam.position);
    out.sunDirView=cam.toView(toStarWorld*(1.0f/dStar));
    out.parentRadius=parent.radius;
    out.tanStarAngle=hostStar.radius/dStar;
    out.atmosphericParent=isLandableWorld(parent.kind);
    const Vec relM=moonCenterView-out.parentCenterView;
    const float dBehind=-dot(relM,out.sunDirView);
    if (dBehind+moonRadius<=0.0f) return out;
    const float maxPenumbraR=out.parentRadius+(dBehind+moonRadius)*out.tanStarAngle;
    const Vec perpVec=relM+out.sunDirView*dBehind;
    const float thresh=maxPenumbraR+moonRadius;
    out.active=dot(perpVec,perpVec)<thresh*thresh;
    return out;
}

Color sampleMoonSurface(const SpaceMaps::MoonSurface& map,Vec normal)
{
    return sampleMoonSurfaceFast(map,normal);
}

Color analyticMoonAlbedo(MoonKind kind,std::uint32_t seed,Vec bodyNormal)
{
    return analyticMoonAlbedoFast(kind,seed,bodyNormal);
}

Color shadeMoonPixel(MoonKind kind,std::uint32_t seed,const SpaceMaps::MoonSurface* map,
                     Vec worldNormalView,Vec bodyNormal,Vec hitPointView,Vec sunDirView,
                     Vec parentDirView,float planetshineStrength,
                     const MoonEclipseParams& eclipse)
{
    return shadeMoonCore(kind,seed,map,worldNormalView,bodyNormal,hitPointView,
                         sunDirView,parentDirView,planetshineStrength,eclipse);
}

void drawSpace(const Survey& game,const Camera& cam,SpaceMaps& maps,std::uint16_t* out,
               ParallelExecutor parallel,std::uint16_t* const* bandPixels,SpaceBakeMode bakeMode,
               RenderProfile* profile,BandPostOp postOp)
{
    static_assert(sizeof(SpaceJob)<=sizeof(maps.jobScratch.bytes),"SpaceJob exceeds SpaceMaps::jobScratch");
    static_assert(alignof(SpaceJob)<=alignof(SpaceMaps::JobScratch),"SpaceJob alignment exceeds SpaceMaps::jobScratch");
    static_assert(std::is_trivially_destructible_v<SpaceJob>,"SpaceJob must stay trivially destructible");
    const auto clock = profile ? profile->clockUs : nullptr;
    if (profile) {
        profile->reset(clock);
        profile->mode = RenderProfile::Mode::space;
    }
    const std::int64_t tStart = clock ? clock() : 0;
    auto& job=*new (maps.jobScratch.bytes) SpaceJob{};
    job.cam=&cam;
    job.maps=&maps;
    job.out=out;
    job.bandPixels=bandPixels;
    job.profile=profile;
    job.postOp=postOp;
    const unsigned wc=game.activeWorldCount();
    const unsigned sc=game.activeStarCount();
    const unsigned mc=game.activeMoonCount();
    job.bodyCount=0;
    auto powerDist=[](float distSq,float radius) {
        const float p=distSq-radius*radius;
        return p>0.0f ? std::sqrt(p) : 0.0f;
    };
    for (unsigned i=0;i<wc;++i) {
        const auto& world=game.world(i);
        const Vec rel=world.center-cam.position;
        job.bodies[job.bodyCount++]={powerDist(dot(rel,rel),world.radius),i,SpaceBodyKind::world};
        job.planets[i]=preparePlanet(cam,world,game.starLight(i));
    }
    for (unsigned i=0;i<sc;++i) {
        const auto& star=game.star(i);
        const Vec rel=star.center-cam.position;
        job.bodies[job.bodyCount++]={powerDist(dot(rel,rel),star.radius),i,SpaceBodyKind::star};
        job.starDiscs[i]=prepareStar(cam,star,game.clock());
    }
    for (unsigned i=0;i<mc;++i) {
        const auto& moon=game.moon(i);
        const Vec rel=moon.center-cam.position;
        job.bodies[job.bodyCount++]={powerDist(dot(rel,rel),moon.radius),i,SpaceBodyKind::moon};
        job.moons[i]=prepareMoon(cam,game,i);
    }
    std::sort(job.bodies.begin(),job.bodies.begin()+job.bodyCount,[](const SpaceBody& a,const SpaceBody& b) {
        return a.surfaceDist>b.surfaceDist;
    });
    unsigned worldOrder[maxActiveWorlds]{};
    unsigned moonOrder[maxActiveMoons]{};
    for (unsigned bi=0;bi<job.bodyCount;++bi) {
        if (job.bodies[bi].kind==SpaceBodyKind::world) worldOrder[job.bodies[bi].slot]=bi;
        else if (job.bodies[bi].kind==SpaceBodyKind::moon) moonOrder[job.bodies[bi].slot]=bi;
    }
    if (game.hasDust()) {
        const Vec offset=cam.position-game.dust();
        const Vec center=cam.toView(offset*(-1));
        const auto box=sphereBounds(center,dustRadius);
        const float distanceSquared=dot(offset,offset);
        job.dust={offset,center,box,distanceSquared,dustRadius*dustRadius-distanceSquared,!box.empty(),false};
        job.dustSurfaceDist=distanceSquared>dustRadius*dustRadius
            ? std::sqrt(distanceSquared-dustRadius*dustRadius)
            : -1.0f;
    } else {
        job.dust.visible=false;
        job.dust.bakedReady=false;
        job.dustSurfaceDist=1e30f;
    }
    const std::int64_t tPrepStart = clock ? clock() : 0;
    prepareMaps(game,maps,job.planets,wc,job.starDiscs,sc,job.moons,mc,job.dust,bakeMode,parallel);
    const std::int64_t tPrepEnd = clock ? clock() : 0;
    prepareRingLuts(maps,job.planets,wc);
    for (unsigned i=0;i<mc;++i) {
        auto& m=job.moons[i];
        if (!m.visible || m.parentWorld>=wc) continue;
        const auto& p=job.planets[m.parentWorld];
        if (p.hasRing && p.ringVisible && p.ringLutSlot>=0 &&
            std::abs(p.planeD)>=1e-5f && moonOrder[i]>worldOrder[m.parentWorld]) {
            const Vec ringEqN=p.eqUp*(p.planeD>0.0f ? 1.0f : -1.0f);
            const float moonPastPlane=dot(m.center-p.center,ringEqN);
            const float ringMinDist=std::sqrt(dot(p.center,p.center))-game.world(m.parentWorld).ringOuterRadius;
            const bool strictlyInFrontOfRing=ringMinDist>0.0f && -m.globe<=ringMinDist*ringMinDist;
            m.checkFrontRing=!strictlyInFrontOfRing && moonPastPlane>-game.moon(i).radius;
        }
    }
    projectStars(cam,job.stars.data(),job.starCount,job.starsOverflow);
    projectDistantStars(game,cam,job.distantStars.data(),job.distantStarCount);
    const std::int64_t tBandsStart = clock ? clock() : 0;
    if (clock) {
        profile->prepareMapsUs = RenderProfile::elapsedUs(tPrepStart, tPrepEnd);
        const std::uint64_t setupUs =
            static_cast<std::uint64_t>(RenderProfile::elapsedUs(tStart, tPrepStart)) +
            static_cast<std::uint64_t>(RenderProfile::elapsedUs(tPrepEnd, tBandsStart));
        profile->spaceSetupUs = setupUs > 0xffffffffULL ? 0xffffffffu : static_cast<std::uint32_t>(setupUs);
    }

    const bool useBands=bandPixels && bandPixels[0];
    if (useBands) {
        if (parallel.run && !bandPixels[1]) parallel={};
        parallel.dispatch(bandCount,[](void* raw,int idx,int worker) {
            assert(worker>=0 && worker<ParallelExecutor::maxWorkers);
            const auto& j=*static_cast<const SpaceJob*>(raw);
            if (j.profile) ++j.profile->workerBands[worker];
            const int strip=centerOutBand(idx);
            auto* const band=j.bandPixels[worker];
            const int y0=strip*bandHeight;
            renderSpaceRange<true>(j,band,y0,y0+bandHeight,y0);
            exportBand(j.out+y0*width,band,y0,bandHeight,j.postOp);
        },&job);
        if (clock) profile->bandReplayUs = RenderProfile::elapsedUs(tBandsStart, clock());
        return;
    }
    if (!parallel.run) {
        renderSpaceRange<false>(job,out,0,height,0);
        applySwappedPostOp(out,0,height,job.postOp);
        if (profile) profile->workerBands[0] += static_cast<std::uint32_t>(bandCount);
        if (clock) profile->bandReplayUs = RenderProfile::elapsedUs(tBandsStart, clock());
        return;
    }
    parallel.dispatch(bandCount,[](void* raw,int idx,int worker) {
        assert(worker>=0 && worker<ParallelExecutor::maxWorkers);
        const auto& j=*static_cast<const SpaceJob*>(raw);
        if (j.profile) ++j.profile->workerBands[worker];
        const int strip=centerOutBand(idx);
        const int y0=strip*bandHeight;
        renderSpaceRange<false>(j,j.out,y0,y0+bandHeight,0);
        applySwappedPostOp(j.out+y0*width,y0,bandHeight,j.postOp);
    },&job);
    if (clock) profile->bandReplayUs = RenderProfile::elapsedUs(tBandsStart, clock());
}
}
