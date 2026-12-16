#include "space_view.h"
#include "noise.h"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstring>

namespace far_daylight {
namespace {
using namespace scene;
using namespace procedural;

constexpr int dustSize = SpaceMaps::dustSize;
constexpr int mapSize = SpaceMaps::surfaceSize;
constexpr int starMapSize = SpaceMaps::starSurfaceSize;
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

std::uint32_t mixSurface(std::uint32_t a,std::uint32_t b,unsigned blend)
{
    constexpr std::uint32_t mask=0x00ff00ffu;
    const unsigned inverse=256-blend;
    const auto rb=(((a&mask)*inverse+(b&mask)*blend)>>8)&mask;
    const auto dayGreen=((((a>>8)&mask)*inverse+((b>>8)&mask)*blend)>>8)&mask;
    return rb|(dayGreen<<8);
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

std::uint32_t surfaceLight(const SpaceMaps::Surface& map,Vec normal)
{
    // Octahedral coordinates store a whole sphere without a longitude seam.
    const float scale=fastRecipPos(std::abs(normal.x)+std::abs(normal.y)+std::abs(normal.z));
    float u=normal.x*scale, v=normal.y*scale;
    if (normal.z<0) {
        const float folded=(1.0f-std::abs(v))*signOf(u);
        v=(1.0f-std::abs(u))*signOf(v);
        u=folded;
    }
    const float s=std::clamp((u+1)*mapSize*0.5f-0.5f,0.0f,mapSize-1.0f);
    const float t=std::clamp((v+1)*mapSize*0.5f-0.5f,0.0f,mapSize-1.0f);
    const int x=std::min(static_cast<int>(s),mapSize-2), y=std::min(static_cast<int>(t),mapSize-2);
    const auto* texel=map.data()+y*mapSize+x;
    const auto dx=static_cast<unsigned>((s-x)*256), dy=static_cast<unsigned>((t-y)*256);
    return mixSurface(mixSurface(texel[0],texel[1],dx),
                      mixSurface(texel[mapSize],texel[mapSize+1],dx),dy);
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

float apparentDiameterPx(float distSq,float radius)
{
    const float denom=distSq-radius*radius;
    if (denom<=1.0f) return static_cast<float>(width);
    return 2.0f*radius*focal*invSqrt(denom);
}

void bakeWorldRows(const Survey& game,unsigned worldIndex,SpaceMaps::Surface& dst,int startRow,int endRow)
{
    const auto& world=game.world(worldIndex);
    if (world.kind==WorldKind::gasGiant) {
        const auto& pal=gasGiantPalette(world.seed);
        struct StormOval {
            Vec center, east, north;
            float invLon, invLat;
        };
        StormOval storms[2]{};
        std::uint64_t srng=splitMix64(static_cast<std::uint64_t>(world.seed)^0x7137449123ef65cdull);
        auto nextU=[&]() {
            srng=splitMix64(srng);
            return static_cast<float>(srng>>40)*(1.0f/16777216.0f);
        };
        const unsigned stormCount=(nextU()<0.55f) ? 2u : 1u;
        const float hemi0=(nextU()<0.5f) ? -1.0f : 1.0f;
        for (unsigned s=0;s<stormCount;++s) {
            const float sign=(s==0u) ? hemi0 : -hemi0;
            const float sinLat=sign*(0.20f+nextU()*0.26f);
            const float cosLat=std::sqrt(std::max(0.01f,1.0f-sinLat*sinLat));
            const float lon=nextU()*6.2831853f;
            const float cl=std::cos(lon), sl=std::sin(lon);
            const Vec sc{cosLat*cl,sinLat,cosLat*sl};
            const Vec se{-sl,0.0f,cl};
            const Vec sn=cross(se,sc);
            const float halfLon=(s==0u) ? (0.19f+nextU()*0.07f) : (0.12f+nextU()*0.05f);
            const float halfLat=halfLon*(0.46f+nextU()*0.12f);
            storms[s]={sc,se,sn,1.0f/halfLon,1.0f/halfLat};
        }
        const float bandFreq=16.0f+nextU()*7.0f;
        const float phaseRad=world.phase*6.2831853f;
        for (int y=startRow;y<endRow;++y) {
            for (int x=0;x<mapSize;++x) {
                const Vec n=mapNormal((x+0.5f)*2/mapSize-1,(y+0.5f)*2/mapSize-1);
                const float swirl=noise({n.x*5.2f,n.y*13.5f,n.z*5.2f},world.seed^0x4b1d7a31u);
                const float fine=noise({n.x*12.5f,n.y*26.0f,n.z*12.5f},world.seed^0x91e52c87u);
                const float shear=noise({n.x*8.0f+n.z*4.0f,n.y*34.0f,n.z*8.0f-n.x*4.0f},world.seed^0xc2b2ae35u);
                const float lat=n.y+(swirl-0.5f)*0.13f+(fine-0.5f)*0.045f;
                const float b1=std::sin(lat*bandFreq+phaseRad);
                const float b2=std::sin(lat*(bandFreq*1.85f)-phaseRad*1.4f);
                const float zone=std::clamp(0.50f+0.33f*b1+0.15f*b2+(shear-0.5f)*0.22f,0.0f,1.0f);
                const int tone=static_cast<int>(zone*255.0f);
                Color albedo=tone<128 ? mix(pal.belt,pal.band,tone*2)
                                      : mix(pal.band,pal.zone,(tone-128)*2);
                const float polar=smooth(0.60f,0.96f,std::abs(n.y)+(swirl-0.5f)*0.08f);
                if (polar>0.0f) albedo=mix(albedo,pal.pole,weight(polar*0.82f));
                for (unsigned s=0;s<stormCount;++s) {
                    const auto& st=storms[s];
                    if (dot(n,st.center)<=0.72f) continue;
                    const float du=dot(n,st.east)*st.invLon;
                    const float dv=dot(n,st.north)*st.invLat;
                    const float e2=du*du+dv*dv;
                    if (e2<1.0f) {
                        const float core=1.0f-smooth(0.18f,1.0f,e2);
                        const float rim=smooth(0.32f,0.72f,e2)*(1.0f-smooth(0.72f,1.0f,e2));
                        albedo=mix(albedo,pal.zone,weight(rim*0.55f));
                        albedo=mix(albedo,pal.storm,weight(core*(0.76f+0.20f*fine)));
                    }
                }
                dst[y*mapSize+x]=(static_cast<std::uint32_t>(albedo.r)<<16) |
                    (static_cast<std::uint32_t>(albedo.g)<<8) | albedo.b;
            }
        }
        return;
    }
    const bool rocky=world.kind==WorldKind::canyonRocky;
    const auto& colors=worlds[worldKindIndex(world.kind)];
    for (int y=startRow;y<endRow;++y) {
        for (int x=0;x<mapSize;++x) {
            const Vec n=mapNormal((x+0.5f)*2/mapSize-1,(y+0.5f)*2/mapSize-1);
            const auto terrain=game.terrain(n,worldIndex);
            const float detail=noise(n*31.0f,world.seed^0x8f5d1dbbu);
            const float frost=smooth(0.61f,0.93f,std::abs(n.y)+detail*0.13f);
            const float material=rocky ? 0.26f+terrain.elevation*0.016f+0.15f*detail+0.026f*terrain.grain
                                       : 0.07f+0.76f*terrain.cover+0.21f*frost+0.10f*detail;
            const int tone=static_cast<int>(std::clamp(material,0.0f,1.0f)*255);
            const auto albedo=tone<128 ? mix(colors.basin,colors.plain,tone*2)
                                       : mix(colors.plain,colors.ridge,(tone-128)*2);
            // Store lighting-independent planet-body RGB albedo so rotation and orbits never invalidate the cache.
            dst[y*mapSize+x]=(static_cast<std::uint32_t>(albedo.r)<<16) |
                (static_cast<std::uint32_t>(albedo.g)<<8) | albedo.b;
        }
    }
}

void bakeStarRows(const Star& star,SpaceMaps::StarSurface& dst,int startRow,int endRow)
{
    const std::uint32_t starSeed=star.seed;
    const bool yellow=star.kind==StarKind::yellowG;
    for (int y=startRow;y<endRow;++y) {
        for (int x=0;x<starMapSize;++x) {
            const Vec n=starMapNormal(x,y);
            float temp;
            if (yellow) {
                const float superGran=noise(n*6.2f,starSeed);
                const float g1=noise(n*18.5f,starSeed^0x31a5u);
                const float g2=noise(n*37.0f,starSeed^0x89c3u);
                const float g3=noise(n*64.0f,starSeed^0x4d7bu);
                const float ridge1=1.0f-std::abs(2.0f*g1-1.0f);
                const float ridge2=1.0f-std::abs(2.0f*g2-1.0f);
                const float gran=0.42f*ridge1+0.30f*ridge2+0.16f*g3+0.12f*superGran;
                const float absLat=std::abs(n.y);
                const float belt=smooth(0.08f,0.22f,absLat)*(1.0f-smooth(0.42f,0.64f,absLat));
                const float active=noise(n*7.2f,starSeed^0x5f21u)*0.66f+noise(n*16.5f,starSeed^0x2c47u)*0.34f;
                const float penumbra=smooth(0.50f,0.61f,active)*belt;
                const float umbra=smooth(0.61f,0.71f,active)*belt;
                const float faculae=smooth(0.39f,0.52f,active)*(1.0f-smooth(0.55f,0.64f,active))*belt;
                temp=std::clamp(0.62f+0.25f*gran+0.18f*faculae-0.28f*penumbra-0.46f*umbra,0.03f,1.0f);
            } else {
                const float superGran=noise(n*4.4f,starSeed);
                const float g1=noise(n*10.5f,starSeed^0x31a5u);
                const float g2=noise(n*23.0f,starSeed^0x89c3u);
                const float g3=noise(n*44.0f,starSeed^0x4d7bu);
                const float ridge1=1.0f-std::abs(2.0f*g1-1.0f);
                const float ridge2=1.0f-std::abs(2.0f*g2-1.0f);
                const float gran=0.44f*ridge1+0.28f*ridge2+0.14f*g3+0.14f*superGran;
                const float spotBelt=0.45f+0.55f*(1.0f-smooth(0.58f,0.90f,std::abs(n.y)));
                const float active=noise(n*5.4f,starSeed^0x5f21u)*0.68f+noise(n*13.5f,starSeed^0x2c47u)*0.32f;
                const float penumbra=smooth(0.49f,0.61f,active)*spotBelt;
                const float umbra=smooth(0.61f,0.71f,active)*spotBelt;
                const float plage=smooth(0.36f,0.49f,active)*(1.0f-smooth(0.53f,0.63f,active))*spotBelt;
                temp=std::clamp(0.56f+0.30f*gran+0.22f*plage-0.28f*penumbra-0.42f*umbra,0.02f,1.0f);
            }
            dst[y*starMapSize+x]=static_cast<std::uint8_t>(temp*255.0f+0.5f);
        }
    }
}

void bakeDustSlices(std::uint32_t seed,SpaceMaps& maps,int startSlice,int endSlice)
{
    for (int z=startSlice;z<endSlice;++z) {
        for (int y=0;y<dustSize;++y) {
            for (int x=0;x<dustSize;++x) {
                const Vec p=Vec{static_cast<float>(x),static_cast<float>(y),static_cast<float>(z)}
                           *(2.0f/(dustSize-1))-Vec{1,1,1};
                const Vec stretched{p.x*0.81f,(p.y-p.x*0.36f)*1.52f,p.z*1.08f};
                const float mass=noise(p*2.7f,seed);
                const float wisps=noise({p.x*3.9f+p.z*1.9f,p.y*12.8f-p.x*3.6f,p.z*4.0f},seed^0xfe8a45u);
                const float grit=noise(p*15.5f,seed^0x77031bu);
                const float envelope=1.0f-smooth(0.16f,1.03f,dot(stretched,stretched)-0.32f*mass);
                const float curl=p.y-0.34f*p.x+0.34f*mass+wisps*0.16f;
                const float band=1.0f-smooth(0.016f,0.25f,std::abs(curl+0.19f));
                const float fringe=1.0f-smooth(0.03f,0.20f,std::abs(curl-0.22f-p.z*0.18f));
                const float density=envelope*std::clamp(0.06f+0.29f*mass+0.23f*wisps+0.12f*grit
                                                        +0.64f*band+0.38f*fringe,0.0f,1.0f);
                maps.dust[(z*dustSize+y)*dustSize+x]=static_cast<std::uint8_t>(density*255);
            }
        }
    }
}

Vec fromView(const Camera& cam,Vec v)
{
    return cam.side*v.x+cam.up*v.y+cam.forward*v.z;
}

template<bool Native>
std::uint16_t composite(std::uint16_t base,Color emission,int alpha,int round=0)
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

    if (box.right-box.left>=64 && box.bottom-box.top>=64) {
        constexpr int step=4;
        const int yStart=box.top+(stripY0>box.top ? ((stripY0-box.top)/step)*step : 0);
        const int yEnd=std::min(box.bottom,stripY1);
        if (yStart>=yEnd) return;
        // kind: 0 = empty space, 1 = photosphere interior, 2 = smooth outer corona, 3 = limb boundary.
        struct StarCorner { std::uint8_t r, g, b, kind; };
        std::array<StarCorner,width/step+2> rows[2];
        const int columns=(box.right-box.left+step-1)/step;
        constexpr float rxStep=step*pixelAngle;
        const float dStep=rxStep*s.center.x;
        const float rx0=(box.left-width*0.5f)*pixelAngle;
        const auto evalRow=[&](auto& samples,int y) {
            const float ry=(height*0.5f-y)*pixelAngle;
            const float qy=ry*ry+1.0f;
            float rx=rx0;
            float d=rx*s.center.x+ry*s.center.y+s.center.z;
            for (int i=0;i<=columns;++i,rx+=rxStep,d+=dStep) {
                const float q=rx*rx+qy;
                const float body=d*d+s.photoTerm*q;
                if (d>0.0f && body>s.edgeMargin4) {
                    const Color c=shadeStarPhotosphere(s,map,{rx,ry,1.0f},d,invSqrt(q),body);
                    samples[i]={static_cast<std::uint8_t>(c.r),static_cast<std::uint8_t>(c.g),
                                static_cast<std::uint8_t>(c.b),1};
                } else if (d<=0.0f || body<-s.edgeMargin4) {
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
                    if (!(a.kind|b.kind|c.kind|d.kind)) continue;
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
    float edgeMargin2, edgeMargin4, edgeMargin8;
    float outerLin2, outerQuad2, alongMargin2;
    float planeD, invRingSunDot;
    float rInRatio, rInRatioSq, rOutRatio, rOutRatioSq, invRingRatioSqScale;
    float ringCenterU, ringCenterV, ringSunU, ringSunV, ringBaseLight;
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

Color shadePlanetSurface(const PlanetSetup& p,const SpaceMaps::Surface* map,
                         const SpaceMaps::RingLutSlot* ringSlot,
                         Vec ray,float projected,float square,float body,float air,
                         std::uint8_t* shadowTag=nullptr)
{
    const auto& colors=worlds[worldKindIndex(p.kind)];
    const float hit=fastSqrtPos(body);
    const Vec normal=(ray*((projected-hit)*fastRecipPos(square))-p.center)*p.inverseRadius;
    const Vec bodyNormal{dot(normal,p.eqRight),dot(normal,p.eqUp),dot(normal,p.eqFwd)};
    Color albedo;
    if (map) {
        const auto texel=surfaceLight(*map,bodyNormal);
        albedo={static_cast<int>((texel>>16)&255),static_cast<int>((texel>>8)&255),
                static_cast<int>(texel&255)};
    } else if (p.kind==WorldKind::gasGiant) {
        const auto& pal=gasGiantPalette(p.seed);
        const float absLat=std::abs(bodyNormal.y);
        const float wave=0.50f+0.38f*fastWave(absLat*5.0f+0.35f);
        const int tone=static_cast<int>(std::clamp(wave,0.0f,1.0f)*255.0f);
        albedo=tone<128 ? mix(pal.belt,pal.band,tone*2)
                        : mix(pal.band,pal.zone,(tone-128)*2);
        const float polar=smooth(0.60f,0.96f,absLat);
        if (polar>0.0f) albedo=mix(albedo,pal.pole,weight(polar*0.80f));
    } else {
        const float absLat=std::abs(bodyNormal.y);
        const float toneF=p.kind==WorldKind::canyonRocky
            ? (0.34f+0.24f*(1.0f-absLat))
            : (0.28f+0.56f*smooth(0.55f,0.92f,absLat));
        const int tone=static_cast<int>(std::clamp(toneF,0.0f,1.0f)*255.0f);
        albedo=tone<128 ? mix(colors.basin,colors.plain,tone*2)
                        : mix(colors.plain,colors.ridge,(tone-128)*2);
    }
    float day=std::clamp(dot(normal,p.sun),0.0f,1.0f);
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
    const Color lit=mix(colors.night,albedo,weight(0.055f+0.945f*day));
    const Color airColor=p.kind==WorldKind::gasGiant ? gasGiantPalette(p.seed).air : colors.air;
    const float limb=(fastSqrtPos(air)-hit)*p.inverseRadius;
    return mix(lit,airColor,weight(limb*(0.25f+2.6f*day)));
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
    // 2x2 limb guard covers max 384x320 viewport corner sqrt(q) ~= 1.56 without per-pixel q scaling;
    // 4x4/8x8 are limb-glow smoothness guards (convex sphere corners already guarantee interior containment).
    p.edgeMargin2=2.28f*scale+a2*a2;
    p.edgeMargin4=2.8f*scale;
    p.edgeMargin8=6.5f*scale;
    p.outerLin2=2.08f*atmosphereRadius*a2;
    p.outerQuad2=(1.04f*a2)*(1.04f*a2);
    p.alongMargin2=a2;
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
                } else {
                    const Color baseCol=mix(pal.ringDust,pal.ringBright,weight(rs.tone));
                    const int alpha=std::clamp(weight(rs.opacity),0,255);
                    slot.texels[k]={
                        static_cast<std::uint8_t>(std::clamp(baseCol.r,0,255)),
                        static_cast<std::uint8_t>(std::clamp(baseCol.g,0,255)),
                        static_cast<std::uint8_t>(std::clamp(baseCol.b,0,255)),
                        static_cast<std::uint8_t>(alpha)
                    };
                }
            }
            // Segment 7-texel smoothed ring opacity into structural monotonic zones (2..outer-1)
            // with one split per major opacity jump (>= 96), biased toward low-opacity gaps so
            // broad plateaus (C/B/Cassini/A) merge in 8x8/4x4, single edges use 2x2, and narrow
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
                if (splitK>0 && (splitCount==0 || splitK>splits[splitCount-1]) && splitCount<63) {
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
        }
        p.ringLutSlot=static_cast<std::int8_t>(i);
    }
}

template<bool Native>
inline std::uint16_t blendRingOnSpace(SpaceMaps::RingTexel tex,int litQ8,int round)
{
    const int keep=256-tex.alpha;
    const int scale=(litQ8*tex.alpha)>>8;
    const int r=std::min(31,(spaceRed*keep+((tex.r*scale)>>3)+round)>>8);
    const int g=std::min(63,(spaceGreen*keep+((tex.g*scale)>>2)+round)>>8);
    const int b=std::min(31,(spaceBlue*keep+((tex.b*scale)>>3)+round)>>8);
    return encodeRgb565<Native>(r,g,b);
}

template<bool Native>
inline std::uint16_t blendRingTexel(std::uint16_t base,SpaceMaps::RingTexel tex,int litQ8,int round,
                                    std::uint16_t bgEncoded)
{
    const int alpha=tex.alpha;
    if (alpha==0) return base;
    if (base==bgEncoded) return blendRingOnSpace<Native>(tex,litQ8,round);
    const int keep=256-alpha;
    const int scale=(litQ8*alpha)>>8;
    const int rgb=decodeRgb565<Native>(base);
    const int r=std::min(31,((rgb>>11)*keep+((tex.r*scale)>>3)+round)>>8);
    const int g=std::min(63,(((rgb>>5)&63)*keep+((tex.g*scale)>>2)+round)>>8);
    const int b=std::min(31,((rgb&31)*keep+((tex.b*scale)>>3)+round)>>8);
    return encodeRgb565<Native>(r,g,b);
}

template<bool Native>
inline void writeRingPair(std::uint16_t* row,SpaceU32* out32,int k,int px,
                          SpaceMaps::RingTexel t0,int l0,SpaceMaps::RingTexel t1,int l1,
                          int dEven,int dOdd,std::uint16_t bgEncoded,std::uint32_t bgPair)
{
    if (out32) {
        const std::uint32_t pair=out32[k];
        if (pair==bgPair) {
            const std::uint16_t p0=t0.alpha ? blendRingOnSpace<Native>(t0,l0,dEven) : bgEncoded;
            const std::uint16_t p1=t1.alpha ? blendRingOnSpace<Native>(t1,l1,dOdd) : bgEncoded;
            out32[k]=static_cast<std::uint32_t>(p0)|(static_cast<std::uint32_t>(p1)<<16);
        } else {
            const std::uint16_t p0=blendRingTexel<Native>(
                static_cast<std::uint16_t>(pair&0xffffu),t0,l0,dEven,bgEncoded);
            const std::uint16_t p1=blendRingTexel<Native>(
                static_cast<std::uint16_t>(pair>>16),t1,l1,dOdd,bgEncoded);
            out32[k]=static_cast<std::uint32_t>(p0)|(static_cast<std::uint32_t>(p1)<<16);
        }
    } else {
        if (t0.alpha) row[px]=blendRingTexel<Native>(row[px],t0,l0,dEven,bgEncoded);
        if (t1.alpha) row[px+1]=blendRingTexel<Native>(row[px+1],t1,l1,dOdd,bgEncoded);
    }
}

#if defined(__GNUC__) || defined(__clang__)
template<bool Native>
__attribute__((noinline))
#else
template<bool Native>
#endif
void blendBackRingPixel(const PlanetSetup& p,const SpaceMaps::RingTexel* lut,
                        Vec ray,float q,float d,int x,int y,std::uint16_t& pixelOut)
{
    const float planeD=p.planeD;
    if (std::abs(planeD)<1e-5f) return;
    const float absD=std::abs(planeD);
    const float w=dot(ray,p.eqUp)*(planeD>0.0f ? 1.0f : -1.0f);
    if (w<=1e-6f || !(absD*q>d*w)) return;
    const float tRing=absD*fastRecipPos(w);
    if (tRing<=nearPlane) return;
    const float tR=tRing*p.inverseRadius;
    const float u=dot(ray,p.eqRight)*tR-p.ringCenterU;
    const float v=dot(ray,p.eqFwd)*tR-p.ringCenterV;
    const float rSq=u*u+v*v;
    if (rSq<p.rInRatioSq || rSq>p.rOutRatioSq) return;
    const auto tex=lut[std::clamp(static_cast<int>((rSq-p.rInRatioSq)*p.invRingRatioSqScale),
                                  0,SpaceMaps::ringLutSize-1)];
    if (tex.alpha==0) return;
    const float sunProj=u*p.ringSunU+v*p.ringSunV;
    float sunLit=1.0f;
    if (sunProj<0.0f) {
        sunLit=0.06f+0.94f*smooth(0.93f,1.07f,std::max(0.0f,rSq-sunProj*sunProj));
    }
    const float sdot=dot(ray,p.sun);
    const float phase=sdot>0.0f ? (0.90f+0.18f*sdot*invSqrt(q)) : 0.90f;
    const float litF=std::clamp((0.05f+p.ringBaseLight*sunLit)*phase,0.04f,1.0f);
    const int round=(y&1) ? ((x&1) ? 96 : 224) : ((x&1) ? 160 : 32);
    pixelOut=blendRingTexel<Native>(pixelOut,tex,static_cast<int>(litF*256.0f),
                                    round,encodeColor<Native>(spaceColor));
}

inline float rxToPixelClamped(float rx)
{
    const float px=rx*focal+width*0.5f-0.5f;
    if (!(px>=-4.0f)) return -4.0f;
    return px>static_cast<float>(width)+4.0f ? static_cast<float>(width)+4.0f : px;
}

// Numerically stable Citardauq roots for a*x^2 + 2*b*x + c = 0 (a != 0), sorted rLo <= rHi.
// Conservative mode keeps grazing tangent scanlines from dropping on 1-ULP FP rounding.
inline bool solveQuadHalfB(float a,float b,float c,bool conservative,float& rLo,float& rHi)
{
    float disc=b*b-a*c;
    if (conservative) {
        const float tol=1e-5f*(b*b+std::abs(a*c));
        if (disc<-tol) return false;
        if (disc<0.0f) disc=0.0f;
    } else if (disc<=0.0f) {
        return false;
    }
    const float sq=std::sqrt(disc);
    const float q=(b>=0.0f) ? -(b+sq) : (-b+sq);
    float r1=0.0f, r2=0.0f;
    if (q!=0.0f) {
        r1=q/a;
        r2=c/q;
    }
    if (r1<=r2) { rLo=r1; rHi=r2; }
    else { rLo=r2; rHi=r1; }
    return true;
}

template<bool Native>
void renderRing(const PlanetSetup& p,const SpaceMaps::RingTexel* lut,
                std::uint16_t* dst,int stripY0,int stripY1,int yOffset)
{
    if (!p.ringVisible || !lut || p.ringBox.bottom<=stripY0 || p.ringBox.top>=stripY1) return;
    const float planeD=p.planeD;
    if (std::abs(planeD)<1e-5f) return;
    const int y0=std::max(stripY0,p.ringBox.top), y1=std::min(stripY1,p.ringBox.bottom);
    const int x0=p.ringBox.left, x1=p.ringBox.right;
    if (y0>=y1 || x0>=x1) return;

    // Single-pass perspective ring renderer in ring-plane coordinates (u, v) = (pU, pV) * (absDR / w) - (cU, cV).
    // Conservative O(1) per-scanline bounds clip to w in (0, maxW) and r <= rOut and skip empty inner-hole /
    // behind-planet spans; exact 8-px/4-px blocks evaluate per-pixel r^2 (2nd-order integer forward differencing
    // on constant-lit affine runs, exact perspective fallback elsewhere) with zero crest flattening.
    const Vec c=p.center, sun=p.sun, eqRight=p.eqRight, eqFwd=p.eqFwd;
    const Vec eqN=p.eqUp*(planeD>0.0f ? 1.0f : -1.0f);
    const float absD=std::abs(planeD), invR=p.inverseRadius;
    const float absDR=absD*invR, nearR=nearPlane*invR, maxW=absDR*(1.0f/nearR)*1.0001f;
    const float shell=p.shell, qa=c.x*c.x+shell;
    const float cU=p.ringCenterU, cV=p.ringCenterV, sunU=p.ringSunU, sunV=p.ringSunV;
    const float rInSq=p.rInRatioSq, rOutSq=p.rOutRatioSq, rOutSqQuadLimit=rOutSq*4.0f;
    const float invScale=p.invRingRatioSqScale, baseLight=p.ringBaseLight;
    const bool q16Safe=(rOutSqQuadLimit*invScale<8192.0f);

    const float au=eqRight.x*absDR-cU*eqN.x, av=eqFwd.x*absDR-cV*eqN.x;
    const float aUV=au*au+av*av, aW=eqN.x*eqN.x;
    const float aOut=aUV-rOutSq*aW, aIn=aUV-rInSq*aW;
    constexpr float kBlockSpan=7.0f*pixelAngle;
    // Exact quadratic sagitta of h(rx) = aH*rx^2 + bH*rx + cH over L = kBlockSpan is 0.25*|aH|*L^2.
    constexpr float kSagFactor=0.26f*kBlockSpan*kBlockSpan;
    const float aH=absD-c.x*eqN.x;
    const float sagHPos=std::max(0.0f,aH)*kSagFactor;
    const float sagHNeg=std::max(0.0f,-aH)*kSagFactor;

    const std::uint16_t bgEncoded=encodeColor<Native>(spaceColor);
    const std::uint32_t bgPair=static_cast<std::uint32_t>(bgEncoded)|(static_cast<std::uint32_t>(bgEncoded)<<16);

    for (int y=y0;y<y1;++y) {
        const float ry=(height*0.5f-(static_cast<float>(y)+0.5f))*pixelAngle;
        const float qy=ry*ry+1.0f;
        const float wY=ry*eqN.y+eqN.z;

        // O(1) clip to forward ray-plane interval 1e-6 < w(x) < maxW.
        int rowX0=x0, rowX1=x1;
        if (std::abs(eqN.x)<=1e-8f) {
            if (wY<=1e-6f || wY>=maxW) continue;
        } else {
            const float invEqX=1.0f/eqN.x;
            float rxLo=(1e-6f-wY)*invEqX, rxHi=(maxW-wY)*invEqX;
            if (rxLo>rxHi) std::swap(rxLo,rxHi);
            const float xLo=rxToPixelClamped(rxLo), xHi=rxToPixelClamped(rxHi);
            rowX0=std::clamp(static_cast<int>(std::floor(xLo))-1,x0,x1);
            rowX1=std::clamp(static_cast<int>(std::ceil(xHi))+2,rowX0,x1);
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
                if (!solveQuadHalfB(aOut,bOut,cOut,true,rLo,rHi)) continue;
                rowX0=std::max(rowX0,static_cast<int>(std::floor(rxToPixelClamped(rLo)))-2);
                rowX1=std::min(rowX1,static_cast<int>(std::ceil(rxToPixelClamped(rHi)))+3);
                if (rowX0>=rowX1) continue;
            } else if (aOut<-1e-8f) {
                if (solveQuadHalfB(aOut,bOut,cOut,false,rLo,rHi)) {
                    skipA0=std::clamp(static_cast<int>(std::ceil(rxToPixelClamped(rLo)))+2,rowX0,rowX1);
                    skipA1=std::clamp(static_cast<int>(std::floor(rxToPixelClamped(rHi)))-2,skipA0,rowX1);
                }
            }
            if (aIn>1e-8f) {
                const float bIn=bUV-rInSq*bW, cIn=cUV-rInSq*cW;
                if (solveQuadHalfB(aIn,bIn,cIn,false,rLo,rHi)) {
                    skipB0=std::clamp(static_cast<int>(std::ceil(rxToPixelClamped(rLo)))+2,rowX0,rowX1);
                    skipB1=std::clamp(static_cast<int>(std::floor(rxToPixelClamped(rHi)))-2,skipB0,rowX1);
                }
            }
        }

        const float dY=ry*c.y+c.z, sunYz=ry*sun.y+sun.z;
        int atmX0=0, atmX1=0, occX0=0, occX1=0;
        if (p.visible && y>=p.box.top && y<p.box.bottom) {
            if (qa<-1e-6f) {
                float rLo=0.0f, rHi=0.0f;
                if (solveQuadHalfB(qa,c.x*dY,dY*dY+shell*qy,true,rLo,rHi)) {
                    const float xL=rxToPixelClamped(rLo);
                    const float xR=rxToPixelClamped(rHi);
                    atmX0=std::clamp(static_cast<int>(std::floor(xL))-1,p.box.left,p.box.right);
                    atmX1=std::clamp(static_cast<int>(std::ceil(xR))+2,atmX0,p.box.right);
                    const int s0=std::max(rowX0,std::clamp(static_cast<int>(std::ceil(xL))+1,p.box.left,p.box.right));
                    const int s1=std::min(rowX1,std::clamp(static_cast<int>(std::floor(xR))-1,s0,p.box.right));
                    if (s0<s1) {
                        const float rxA=(static_cast<float>(s0)+0.5f-width*0.5f)*pixelAngle;
                        const float rxB=(static_cast<float>(s1-1)+0.5f-width*0.5f)*pixelAngle;
                        if (rxA*c.x+dY>0.0f && rxB*c.x+dY>0.0f) {
                            const float bH=-(c.x*wY+dY*eqN.x), cH=absD*qy-dY*wY;
                            if ((aH*rxA+bH)*rxA+cH>1e-4f && (aH*rxB+bH)*rxB+cH>1e-4f) {
                                const float rxV=(aH>1e-8f) ? (-0.5f*bH/aH) : rxA;
                                if (aH<=1e-8f || rxV<=rxA || rxV>=rxB || (0.5f*bH*rxV+cH)>1e-4f) {
                                    occX0=s0; occX1=s1;
                                }
                            }
                        }
                    }
                }
            } else {
                atmX0=p.box.left;
                atmX1=p.box.right;
            }
        }
        if (occX0<=rowX0 && occX1>=rowX1) continue;
        const bool rowHasAtm=(atmX0<atmX1);
        auto* row=dst+(y-yOffset)*width;
        const bool rowAligned=(reinterpret_cast<std::uintptr_t>(row)&3u)==0;
        const int dEven=(y&1) ? 224 : 32;
        const int dOdd=(y&1) ? 96 : 160;

        auto shadeExact=[&](int xs,int xe,bool checkOcc) {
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
                if (checkOcc && x>=atmX0 && x<atmX1) {
                    const float d=rx*c.x+dY;
                    if (d>0.0f && absD*q>d*w && d*d+shell*q>0.0f) continue;
                }
                const auto tex=lut[std::clamp(static_cast<int>((rSq-rInSq)*invScale),0,SpaceMaps::ringLutSize-1)];
                if (tex.alpha==0) continue;
                const float sunProj=u*sunU+v*sunV;
                const float sunLit=(sunProj<0.0f)
                    ? (0.06f+0.94f*smooth(0.93f,1.07f,std::max(0.0f,rSq-sunProj*sunProj))) : 1.0f;
                const float sdot=rx*sun.x+sunYz;
                const float phase=sdot>0.0f ? (0.90f+0.18f*sdot*invSqrt(q)) : 0.90f;
                const float litF=std::clamp((0.05f+baseLight*sunLit)*phase,0.04f,1.0f);
                row[x]=blendRingTexel<Native>(row[x],tex,static_cast<int>(litF*256.0f),(x&1)?dOdd:dEven,bgEncoded);
            }
        };

        if (rowX1-rowX0<=32) {
            shadeExact(rowX0,rowX1,rowHasAtm);
            continue;
        }
        int x=rowX0;
        if (x&1) { shadeExact(x,x+1,rowHasAtm); ++x; }

        auto evalEnd=[&](float we,float pUe,float pVe,float& ue,float& ve,float& rSqe) -> bool {
            if (we<=1e-6f || we>=maxW) return false;
            const float tR=absDR*fastRecipPos(we);
            if (tR<=nearR) return false;
            ue=pUe*tR-cU; ve=pVe*tR-cV; rSqe=ue*ue+ve*ve;
            return true;
        };

        auto drawAffineSegment=[&](int bx,int len,float rxa,float wa,float au0,float av0,float arSq,
                                   float wb,float bu0,float bv0,float brSq) {
            const float affineThresh=(len==8) ? 0.025f : 0.04f;
            if (std::abs(wb-wa)>affineThresh*std::min(wa,wb)) {
                shadeExact(bx,bx+len,false);
                return;
            }
            const float rxM=rxa+static_cast<float>(len-1)*(0.5f*pixelAngle);
            const float sdot=rxM*sun.x+sunYz;
            const float phase=sdot>0.0f ? (0.90f+0.18f*sdot*invSqrt(rxM*rxM+qy)) : 0.90f;
            const float baseLitPhase=0.05f*phase, sunLitPhase=baseLight*phase;
            const float s0=au0*sunU+av0*sunV, s1=bu0*sunU+bv0*sunV;
            const float cS0=au0*sunV-av0*sunU, cS1=bu0*sunV-bv0*sunU;
            // Lagrange bound r^2 - s^2 >= (u*sunV - v*sunU)^2 certifies unshadowed wings; convex r^2 - s^2 < 0.93 certifies umbra.
            const bool fullLit=(s0>=0.0f && s1>=0.0f) || (cS0>1.04f && cS1>1.04f) || (cS0<-1.04f && cS1<-1.04f);
            const bool fullUmbra=!fullLit && (s0<0.0f && s1<0.0f) &&
                                 (arSq-s0*s0<0.93f) && (brSq-s1*s1<0.93f);
            const int litConst=static_cast<int>(std::clamp(
                baseLitPhase+sunLitPhase*(fullUmbra ? 0.06f : 1.0f),0.04f,1.0f)*256.0f);
            const float invLen=(len==8) ? 0.125f : 0.25f;
            const float du=(bu0-au0)*invLen, dv=(bv0-av0)*invLen;
            auto* out32=rowAligned
                ? reinterpret_cast<SpaceU32*>(__builtin_assume_aligned(row+bx,4)) : nullptr;
            const int pairs=len>>1;
            if (q16Safe && (fullLit || fullUmbra) && arSq<rOutSqQuadLimit && brSq<rOutSqQuadLimit) {
                // Exact 2nd-order integer forward differencing for quadratic r^2(k) = (u0+k*du)^2 + (v0+k*dv)^2.
                const float f0=(arSq-rInSq)*invScale*65536.0f;
                const float dStepSq=du*du+dv*dv;
                int idxQ16=(f0<0.0f) ? (static_cast<int>(f0)-1) : static_cast<int>(f0);
                int dIdxQ16=static_cast<int>((2.0f*(au0*du+av0*dv)+dStepSq)*invScale*65536.0f);
                const int ddIdxQ16=static_cast<int>(2.0f*dStepSq*invScale*65536.0f);
                for (int k=0;k<pairs;++k) {
                    const unsigned i0=static_cast<unsigned>(idxQ16>>16);
                    idxQ16+=dIdxQ16; dIdxQ16+=ddIdxQ16;
                    const unsigned i1=static_cast<unsigned>(idxQ16>>16);
                    idxQ16+=dIdxQ16; dIdxQ16+=ddIdxQ16;
                    const auto t0=(i0<SpaceMaps::ringLutSize) ? lut[i0] : SpaceMaps::RingTexel{0,0,0,0};
                    const auto t1=(i1<SpaceMaps::ringLutSize) ? lut[i1] : SpaceMaps::RingTexel{0,0,0,0};
                    if ((t0.alpha|t1.alpha)==0) continue;
                    writeRingPair<Native>(row,out32,k,bx+(k<<1),t0,litConst,t1,litConst,dEven,dOdd,bgEncoded,bgPair);
                }
                return;
            }
            float pu=au0, pv=av0;
            auto penumbraLit=[&](float u,float v,float rSq) -> int {
                const float sp=u*sunU+v*sunV;
                if (sp>=0.0f) return litConst;
                const float sl=0.06f+0.94f*smooth(0.93f,1.07f,std::max(0.0f,rSq-sp*sp));
                return static_cast<int>(std::clamp(baseLitPhase+sunLitPhase*sl,0.04f,1.0f)*256.0f);
            };
            for (int k=0;k<pairs;++k) {
                const float pu0=pu, pv0=pv; pu+=du; pv+=dv;
                const float pu1=pu, pv1=pv; pu+=du; pv+=dv;
                const float rSq0=pu0*pu0+pv0*pv0, rSq1=pu1*pu1+pv1*pv1;
                const auto t0=(rSq0>=rInSq && rSq0<=rOutSq)
                    ? lut[std::clamp(static_cast<int>((rSq0-rInSq)*invScale),0,SpaceMaps::ringLutSize-1)]
                    : SpaceMaps::RingTexel{0,0,0,0};
                const auto t1=(rSq1>=rInSq && rSq1<=rOutSq)
                    ? lut[std::clamp(static_cast<int>((rSq1-rInSq)*invScale),0,SpaceMaps::ringLutSize-1)]
                    : SpaceMaps::RingTexel{0,0,0,0};
                if ((t0.alpha|t1.alpha)==0) continue;
                const int l0=(t0.alpha && !fullLit && !fullUmbra) ? penumbraLit(pu0,pv0,rSq0) : litConst;
                const int l1=(t1.alpha && !fullLit && !fullUmbra) ? penumbraLit(pu1,pv1,rSq1) : litConst;
                writeRingPair<Native>(row,out32,k,bx+(k<<1),t0,l0,t1,l1,dEven,dOdd,bgEncoded,bgPair);
            }
        };

        float rx0=(static_cast<float>(x)+0.5f-width*0.5f)*pixelAngle;
        float w0=rx0*eqN.x+wY, pU0=rx0*eqRight.x+pUY, pV0=rx0*eqFwd.x+pVY;
        float u0=0.0f, v0=0.0f, r0Sq=0.0f;
        bool ok0=false, have0=false;

        for (;x+8<=rowX1;x+=8) {
            int skipEnd=0;
            if (x>=occX0 && x+8<=occX1) skipEnd=std::max(skipEnd,occX1);
            if (x>=skipB0 && x+8<=skipB1) skipEnd=std::max(skipEnd,skipB1);
            if (x>=skipA0 && x+8<=skipA1) skipEnd=std::max(skipEnd,skipA1);
            if (skipEnd>x) {
                const int jump=(skipEnd-x)&~7;
                if (jump>=8) {
                    x+=jump-8;
                    rx0=(static_cast<float>(x+8)+0.5f-width*0.5f)*pixelAngle;
                    w0=rx0*eqN.x+wY; pU0=rx0*eqRight.x+pUY; pV0=rx0*eqFwd.x+pVY;
                    have0=false;
                    continue;
                }
            }
            const float rx1=(static_cast<float>(x+8)+0.5f-width*0.5f)*pixelAngle;
            const float w1=rx1*eqN.x+wY, pU1=rx1*eqRight.x+pUY, pV1=rx1*eqFwd.x+pVY;
            if (!have0) { ok0=evalEnd(w0,pU0,pV0,u0,v0,r0Sq); have0=true; }
            float u1=0.0f, v1=0.0f, r1Sq=0.0f;
            const bool ok1=evalEnd(w1,pU1,pV1,u1,v1,r1Sq);

            if (!ok0 && !ok1) {
                if (!((w0<=1e-6f && w1<=1e-6f) || (w0>=maxW && w1>=maxW))) shadeExact(x,x+8,rowHasAtm);
            } else if (ok0 && ok1) {
                bool skipBlock=(r0Sq<rInSq && r1Sq<rInSq);
                if (!skipBlock && r0Sq>rOutSq && r1Sq>rOutSq) {
                    const float du=u1-u0, dv=v1-v0, cr=u0*v1-v0*u1;
                    if (u0*du+v0*dv>=0.0f || u1*du+v1*dv<=0.0f ||
                        (r0Sq<1e12f && r1Sq<1e12f && cr*cr>rOutSq*(du*du+dv*dv))) skipBlock=true;
                }
                if (!skipBlock) {
                    bool needExactOcc=false;
                    if (rowHasAtm && x+8>atmX0 && x<atmX1) {
                        const float rx7=rx0+kBlockSpan;
                        const float d0=rx0*c.x+dY, q0=rx0*rx0+qy, h0=absD*q0-d0*w0;
                        const float w7=rx7*eqN.x+wY, d7=rx7*c.x+dY, q7=rx7*rx7+qy, h7=absD*q7-d7*w7;
                        if (qa<-1e-6f && x>=p.box.left && x+8<=p.box.right &&
                            d0>0.0f && d7>0.0f && (d0*d0+shell*q0>0.0f) && (d7*d7+shell*q7>0.0f) &&
                            h0>sagHPos && h7>sagHPos) {
                            skipBlock=true;
                        } else if (!(h0<=-sagHNeg && h7<=-sagHNeg)) {
                            needExactOcc=true;
                        }
                    }
                    if (!skipBlock) {
                        if (needExactOcc) {
                            shadeExact(x,x+8,true);
                        } else if (std::abs(w1-w0)<=0.025f*std::min(w0,w1)) {
                            drawAffineSegment(x,8,rx0,w0,u0,v0,r0Sq,w1,u1,v1,r1Sq);
                        } else {
                            const float rxM=rx0+4.0f*pixelAngle;
                            const float wM=rxM*eqN.x+wY, pUM=rxM*eqRight.x+pUY, pVM=rxM*eqFwd.x+pVY;
                            float uM=0.0f, vM=0.0f, rMSq=0.0f;
                            if (evalEnd(wM,pUM,pVM,uM,vM,rMSq)) {
                                drawAffineSegment(x,4,rx0,w0,u0,v0,r0Sq,wM,uM,vM,rMSq);
                                drawAffineSegment(x+4,4,rxM,wM,uM,vM,rMSq,w1,u1,v1,r1Sq);
                            } else {
                                shadeExact(x,x+8,false);
                            }
                        }
                    }
                }
            } else {
                shadeExact(x,x+8,rowHasAtm);
            }
            rx0=rx1; w0=w1; pU0=pU1; pV0=pV1; ok0=ok1; u0=u1; v0=v1; r0Sq=r1Sq;
        }
        if (x<rowX1) shadeExact(x,rowX1,rowHasAtm);
    }
}

template<int Step,bool Native>
inline void fillPlanetPatch(Color ca,Color cb,Color cc,Color cd,
                            std::uint16_t* dst,int x,int y,int endX,int dy0,int dy1,int yOffset)
{
    static_assert(Step==4 || Step==8, "unexpected planet patch step");
    // Step==4 uses scale 2*4=8 per axis (total 64 -> *4 to 256); Step==8 uses 2*8=16 per axis (total 256).
    constexpr int axisScale=2*Step;
    constexpr int postMul=(Step==4) ? 4 : 1;
    constexpr int rowScale=axisScale*postMul;
    const int dlr=cc.r-ca.r, dlg=cc.g-ca.g, dlb=cc.b-ca.b;
    const int drr=cd.r-cb.r, drg=cd.g-cb.g, drb=cd.b-cb.b;
    int lr=ca.r*axisScale+dlr*(2*dy0+1);
    int lg=ca.g*axisScale+dlg*(2*dy0+1);
    int lb=ca.b*axisScale+dlb*(2*dy0+1);
    int rr=cb.r*axisScale+drr*(2*dy0+1);
    int rg=cb.g*axisScale+drg*(2*dy0+1);
    int rb=cb.b*axisScale+drb*(2*dy0+1);
    const int stepLr=2*dlr, stepLg=2*dlg, stepLb=2*dlb;
    const int stepRr=2*drr, stepRg=2*drg, stepRb=2*drb;
    for (int dy=dy0;dy<dy1;++dy,lr+=stepLr,lg+=stepLg,lb+=stepLb,rr+=stepRr,rg+=stepRg,rb+=stepRb) {
        auto* span=dst+(y+dy-yOffset)*width+x;
        const int dr=(rr-lr)*postMul;
        const int dg=(rg-lg)*postMul;
        const int db=(rb-lb)*postMul;
        int pr=lr*rowScale+dr;
        int pg=lg*rowScale+dg;
        int pb=lb*rowScale+db;
        const int sr=2*dr, sg=2*dg, sb=2*db;
        if constexpr (Native) {
            if (endX==Step && (reinterpret_cast<std::uintptr_t>(span)&3u)==0) {
                auto* out32=reinterpret_cast<SpaceU32*>(__builtin_assume_aligned(span,4));
                for (int k=0;k<(Step>>1);++k) {
                    const std::uint32_t p0=(static_cast<std::uint32_t>(pr)&0xf800u) |
                                           ((static_cast<std::uint32_t>(pg)>>5)&0x07e0u) |
                                           (static_cast<std::uint32_t>(pb)>>11);
                    pr+=sr; pg+=sg; pb+=sb;
                    const std::uint32_t p1=(static_cast<std::uint32_t>(pr)&0xf800u) |
                                           ((static_cast<std::uint32_t>(pg)>>5)&0x07e0u) |
                                           (static_cast<std::uint32_t>(pb)>>11);
                    pr+=sr; pg+=sg; pb+=sb;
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

template<bool Native>
void planet(const PlanetSetup& p,const SpaceMaps::Surface* map,const SpaceMaps::RingLutSlot* ringSlot,
            std::uint16_t* dst,int stripY0,int stripY1,int yOffset)
{
    if (!p.visible || p.box.bottom<=stripY0 || p.box.top>=stripY1) return;
    const Vec center=p.center;
    const Vec sun=p.sun;
    const Rect box=p.box;
    const float globe=p.globe, shell=p.shell;
    const float edgeMargin2=p.edgeMargin2, edgeMargin4=p.edgeMargin4, edgeMargin8=p.edgeMargin8;
    const float outerLin2=p.outerLin2, outerQuad2=p.outerQuad2, alongMargin2=p.alongMargin2;
    const float outerLin4=3.0f*outerLin2, outerQuad4=9.0f*outerQuad2, alongMargin4=3.0f*alongMargin2;
    const float outerLin8=7.0f*outerLin2, outerQuad8=49.0f*outerQuad2, alongMargin8=7.0f*alongMargin2;
    const float inverseRadius=p.inverseRadius;
    const SpaceMaps::RingTexel* ringLut=ringSlot ? ringSlot->texels.data() : nullptr;
    const bool hasRingHalo=(p.ringVisible && ringLut!=nullptr && std::abs(p.planeD)>=1e-5f);
    const Vec ringEqN=p.eqUp*(p.planeD>0.0f ? 1.0f : -1.0f);
    const float ringAbsD=std::abs(p.planeD);
    const float ringHaloMargin=p.alongMargin2*5.7f; // >= 4 * |C| * pixelAngle conservative 2x2 behind-limb check
    const bool hasRingShadow=(p.hasRing && ringSlot!=nullptr && p.invRingSunDot!=0.0f);
    const auto& colors=worlds[worldKindIndex(p.kind)];
    const Color airColor=p.kind==WorldKind::gasGiant ? gasGiantPalette(p.seed).air : colors.air;

    const auto sample=[&](int x,int y) {
        const Vec ray=rayAt(x+0.5f,y+0.5f);
        const float q=dot(ray,ray), d=dot(ray,center);
        const float body=d*d+globe*q, air=d*d+shell*q;
        if (air<=0 || d<=0) return;
        auto& pixelOut=dst[(y-yOffset)*width+x];
        if (body>=0) {
            pixelOut=encodeColor<Native>(shadePlanetSurface(p,map,ringSlot,ray,d,q,body,air));
        } else {
            if (hasRingHalo) blendBackRingPixel<Native>(p,ringLut,ray,q,d,x,y,pixelOut);
            const Vec tangent=ray*(d*fastRecipPos(q))-center;
            const float day=std::clamp(0.35f+dot(tangent,sun)*inverseRadius,0.08f,1.0f);
            const int glare=weight(fastSqrtPos(air)*inverseRadius*1.85f*day);
            pixelOut=composite<Native>(pixelOut,mix({0,0,0},airColor,glare),glare/4);
        }
    };
    const auto drawCell=[&](int x,int y,int endX,int endY,float rx,float ry,float qy,float d) {
        if (y>=stripY1 || std::min(y+2,endY)<=stripY0) return;
        const float q=rx*rx+qy;
        const float body=d*d+globe*q, air=d*d+shell*q;
        if (air<-(outerLin2*(0.5f+0.5f*q)+outerQuad2) || d<=-alongMargin2) return;
        if (body>edgeMargin2 && x+1<endX && y+1<endY) {
            const auto color=encodeColor<Native>(
                shadePlanetSurface(p,map,ringSlot,{rx,ry,1.0f},d,q,body,air));
            if (y>=stripY0 && y<stripY1) {
                auto* r0=dst+(y-yOffset)*width+x;
                r0[0]=r0[1]=color;
            }
            if (y+1>=stripY0 && y+1<stripY1) {
                auto* r1=dst+(y+1-yOffset)*width+x;
                r1[0]=r1[1]=color;
            }
        } else if (body<-edgeMargin2 && air>edgeMargin2 && x+1<endX && y+1<endY) {
            const Vec tangent=Vec{rx,ry,1.0f}*(d*fastRecipPos(q))-center;
            const float day=std::clamp(0.35f+dot(tangent,sun)*inverseRadius,0.08f,1.0f);
            const int glare=weight(fastSqrtPos(air)*inverseRadius*1.85f*day);
            const int alpha=glare/4;
            const bool cellBackRing=hasRingHalo &&
                x+1>=p.ringBox.left && x<p.ringBox.right && y+1>=p.ringBox.top && y<p.ringBox.bottom &&
                [&]() {
                    const float w=rx*ringEqN.x+ry*ringEqN.y+ringEqN.z;
                    return w>-pixelAngle && ringAbsD*q+ringHaloMargin+std::abs(d)*pixelAngle>d*w;
                }();
            if (alpha<=0 && !cellBackRing) return;
            const Color emit=mix({0,0,0},airColor,glare);
            auto drawHaloRow=[&](int py) {
                auto* r=dst+(py-yOffset)*width+x;
                if (cellBackRing) {
                    const Vec rA=rayAt(x+0.5f,py+0.5f), rB=rayAt(x+1.5f,py+0.5f);
                    blendBackRingPixel<Native>(p,ringLut,rA,dot(rA,rA),dot(rA,center),x,py,r[0]);
                    blendBackRingPixel<Native>(p,ringLut,rB,dot(rB,rB),dot(rB,center),x+1,py,r[1]);
                }
                if (alpha>0) {
                    r[0]=composite<Native>(r[0],emit,alpha);
                    r[1]=composite<Native>(r[1],emit,alpha);
                }
            };
            if (y>=stripY0 && y<stripY1) drawHaloRow(y);
            if (y+1>=stripY0 && y+1<stripY1) drawHaloRow(y+1);
        } else {
            const int iy0=std::max(y,stripY0);
            const int iy1=std::min(std::min(y+2,endY),stripY1);
            for (int iy=iy0;iy<iy1;++iy)
                for (int ix=x;ix<std::min(x+2,endX);++ix) sample(ix,iy);
        }
    };
    const auto evalCorner=[&](int px,int py) -> std::uint32_t {
        const float rx=(px-width*0.5f)*pixelAngle;
        const float ry=(height*0.5f-py)*pixelAngle;
        const float q=rx*rx+ry*ry+1.0f;
        const float d=rx*center.x+ry*center.y+center.z;
        const float body=d*d+globe*q;
        if (d<=0.0f || body<=edgeMargin4) return 0u;
        std::uint8_t tag=1u;
        const Color c=shadePlanetSurface(p,map,ringSlot,{rx,ry,1.0f},d,q,body,d*d+shell*q,&tag);
        const std::uint8_t flags=static_cast<std::uint8_t>(tag|(body>edgeMargin8 ? 0x80u : 0u));
        return (static_cast<std::uint32_t>(flags)<<24)|(static_cast<std::uint32_t>(c.r)<<16)|
               (static_cast<std::uint32_t>(c.g)<<8)|static_cast<std::uint32_t>(c.b);
    };
    struct PatchCorner { std::uint8_t r, g, b, inside; };
    auto unpackCorner=[](std::uint32_t packed) -> PatchCorner {
        return {static_cast<std::uint8_t>((packed>>16)&255u),
                static_cast<std::uint8_t>((packed>>8)&255u),
                static_cast<std::uint8_t>(packed&255u),
                static_cast<std::uint8_t>(packed>>24)};
    };
    auto drawSub4=[&](int x,int y,int endX,int endY,PatchCorner a,PatchCorner b,PatchCorner c,PatchCorner d) {
        const int dy0=std::max(0,stripY0-y);
        const int dy1=std::min(endY,stripY1-y);
        if (dy0>=dy1 || endX<=0) return;
        const std::uint8_t c0=a.inside&0x7fu, c1=b.inside&0x7fu, c2=c.inside&0x7fu, c3=d.inside&0x7fu;
        if (c0 && c0==c1 && c0==c2 && c0==c3) {
            fillPlanetPatch<4,Native>({a.r,a.g,a.b},{b.r,b.g,b.b},{c.r,c.g,c.b},{d.r,d.g,d.b},
                                      dst,x,y,endX,dy0,dy1,yOffset);
            return;
        }
        const Vec ray=rayAt(x+2.0f,y+2.0f);
        const float q=dot(ray,ray);
        const float along=dot(ray,center);
        if (along*along+shell*q<-(outerLin4*(0.5f+0.5f*q)+outerQuad4) || along<=-alongMargin4) return;
        if (hasRingShadow) {
            const std::uint8_t minC=std::min({static_cast<std::uint8_t>(c0?c0:255u),
                                              static_cast<std::uint8_t>(c1?c1:255u),
                                              static_cast<std::uint8_t>(c2?c2:255u),
                                              static_cast<std::uint8_t>(c3?c3:255u)});
            const std::uint8_t maxC=std::max({c0,c1,c2,c3});
            if (minC+2u<=maxC) {
                for (int dy=dy0;dy<dy1;++dy)
                    for (int dx=0;dx<endX;++dx) sample(x+dx,y+dy);
                return;
            }
        }
        for (int dy=0;dy<endY;dy+=2) {
            const float ry=(height*0.5f-(y+dy+1.0f))*pixelAngle;
            const float qy=ry*ry+1.0f;
            const float cyz=ry*center.y+center.z;
            for (int dx=0;dx<endX;dx+=2) {
                const float rx=(x+dx+1.0f-width*0.5f)*pixelAngle;
                drawCell(x+dx,y+dy,x+endX,y+endY,rx,ry,qy,rx*center.x+cyz);
            }
        }
    };
    const int xStart=box.left;
    if (box.right-box.left>=64 && box.bottom-box.top>=64) {
        std::array<PatchCorner,width/4+2> rows[2];
        if (box.right-box.left>=192 && box.bottom-box.top>=192) {
            // Huge close-up disks oversample the 128x128 surface map: shade smooth same-zone interiors in 8x8
            // blocks, subdivide ring-shadow boundaries into 4x4/2x2/1x1 using baked opacity zones, and resolve limbs per pixel.
            constexpr int step=8;
            const int yStart=box.top+(stripY0>box.top ? ((stripY0-box.top)/step)*step : 0);
            const int yEnd=std::min(box.bottom,stripY1);
            if (yStart>=yEnd) return;
            const int columns=(box.right-xStart+step-1)/step;
            constexpr float rxStep=step*pixelAngle;
            const float dStep=rxStep*center.x;
            const float rx0=(xStart-width*0.5f)*pixelAngle;
            const auto row=[&](auto& samples,int y) {
                const float ry=(height*0.5f-y)*pixelAngle;
                const float qy=ry*ry+1.0f;
                float rx=rx0;
                float d=rx*center.x+ry*center.y+center.z;
                for (int i=0;i<=columns;++i,rx+=rxStep,d+=dStep) {
                    const float q=rx*rx+qy;
                    const float body=d*d+globe*q;
                    if (d>0.0f && body>edgeMargin4) {
                        std::uint8_t tag=1u;
                        const Color c=shadePlanetSurface(p,map,ringSlot,{rx,ry,1.0f},d,q,body,d*d+shell*q,&tag);
                        const std::uint8_t flags=static_cast<std::uint8_t>(tag|(body>edgeMargin8 ? 0x80u : 0u));
                        samples[i]={static_cast<std::uint8_t>(c.r),static_cast<std::uint8_t>(c.g),
                                    static_cast<std::uint8_t>(c.b),flags};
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
                const int dy0=std::max(0,stripY0-y);
                const int dy1=std::min(endY,stripY1-y);
                for (int i=0;i<columns;++i) {
                    const int x=xStart+i*step;
                    const auto a=rows[near][i], b=rows[near][i+1], c=rows[far][i], d=rows[far][i+1];
                    const int endX=std::min(step,box.right-x);
                    if ((a.inside&0x80u) &&
                        a.inside==b.inside && a.inside==c.inside && a.inside==d.inside) {
                        fillPlanetPatch<8,Native>({a.r,a.g,a.b},{b.r,b.g,b.b},{c.r,c.g,c.b},{d.r,d.g,d.b},
                                                  dst,x,y,endX,dy0,dy1,yOffset);
                    } else {
                        const Vec ray=rayAt(x+4.0f,y+4.0f);
                        const float q=dot(ray,ray);
                        const float along=dot(ray,center);
                        if (along*along+shell*q<-(outerLin8*(0.5f+0.5f*q)+outerQuad8) || along<=-alongMargin8) continue;
                        const int w0=std::min(4,endX), w1=endX-w0;
                        const int h0=std::min(4,endY), h1=endY-h0;
                        if (!(a.inside|b.inside|c.inside|d.inside)) {
                            // All four corners lie outside edgeMargin4: skip midpoint evals but retain 4x4 conservative atmosphere culling.
                            constexpr PatchCorner empty{0,0,0,0};
                            drawSub4(x,y,w0,h0,empty,empty,empty,empty);
                            if (w1>0) drawSub4(x+4,y,w1,h0,empty,empty,empty,empty);
                            if (h1>0) {
                                drawSub4(x,y+4,w0,h1,empty,empty,empty,empty);
                                if (w1>0) drawSub4(x+4,y+4,w1,h1,empty,empty,empty,empty);
                            }
                            continue;
                        }
                        const PatchCorner topM=(a.inside|b.inside) ? unpackCorner(evalCorner(x+4,y)) : PatchCorner{0,0,0,0};
                        const PatchCorner leftM=(a.inside|c.inside) ? unpackCorner(evalCorner(x,y+4)) : PatchCorner{0,0,0,0};
                        const PatchCorner midM=unpackCorner(evalCorner(x+4,y+4));
                        const PatchCorner rightM=(b.inside|d.inside) ? unpackCorner(evalCorner(x+8,y+4)) : PatchCorner{0,0,0,0};
                        const PatchCorner botM=(c.inside|d.inside) ? unpackCorner(evalCorner(x+4,y+8)) : PatchCorner{0,0,0,0};
                        drawSub4(x,y,w0,h0,a,topM,leftM,midM);
                        if (w1>0) drawSub4(x+4,y,w1,h0,topM,b,midM,rightM);
                        if (h1>0) {
                            drawSub4(x,y+4,w0,h1,leftM,midM,c,botM);
                            if (w1>0) drawSub4(x+4,y+4,w1,h1,midM,rightM,botM,d);
                        }
                    }
                }
                std::swap(near,far);
            }
            return;
        }
        // Reuse the shaded corners of neighboring blocks on medium and large disks.
        constexpr int step=4;
        const int yStart=box.top+(stripY0>box.top ? ((stripY0-box.top)/step)*step : 0);
        const int yEnd=std::min(box.bottom,stripY1);
        if (yStart>=yEnd) return;
        const int columns=(box.right-xStart+step-1)/step;
        constexpr float rxStep=step*pixelAngle;
        const float dStep=rxStep*center.x;
        const float rx0=(xStart-width*0.5f)*pixelAngle;
        const auto row=[&](auto& samples,int y) {
            const float ry=(height*0.5f-y)*pixelAngle;
            const float qy=ry*ry+1.0f;
            float rx=rx0;
            float d=rx*center.x+ry*center.y+center.z;
            for (int i=0;i<=columns;++i,rx+=rxStep,d+=dStep) {
                const float q=rx*rx+qy;
                const float body=d*d+globe*q;
                if (d>0.0f && body>edgeMargin4) {
                    std::uint8_t tag=1u;
                    const Color c=shadePlanetSurface(p,map,ringSlot,{rx,ry,1.0f},d,q,body,d*d+shell*q,&tag);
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
                drawSub4(x,y,endX,endY,rows[near][i],rows[near][i+1],rows[far][i],rows[far][i+1]);
            }
            std::swap(near,far);
        }
        return;
    }
    // Shade the bulk of small disks in 2x2 blocks and resolve the limb per pixel.
    const int yStart=box.top+(stripY0>box.top ? ((stripY0-box.top)/2)*2 : 0);
    const int yEnd=std::min(box.bottom,stripY1);
    constexpr float rxStep2=2.0f*pixelAngle;
    const float dStep2=rxStep2*center.x;
    const float rxStart=(box.left+1.0f-width*0.5f)*pixelAngle;
    for (int y=yStart;y<yEnd;y+=2) {
        const float ry=(height*0.5f-(y+1.0f))*pixelAngle;
        const float qy=ry*ry+1.0f;
        float rx=rxStart;
        float d=rx*center.x+ry*center.y+center.z;
        for (int x=box.left;x<box.right;x+=2,rx+=rxStep2,d+=dStep2) {
            drawCell(x,y,box.right,box.bottom,rx,ry,qy,d);
        }
    }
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

struct SpaceBody {
    float surfaceDist;
    unsigned slot;
    bool star;
};

struct SpaceJob {
    const Camera* cam;
    const SpaceMaps* maps;
    std::uint16_t* out;
    std::uint16_t* const* bandPixels;
    std::array<SpaceBody,maxActiveWorlds+maxActiveStars> bodies;
    unsigned bodyCount;
    std::array<PlanetSetup,maxActiveWorlds> planets;
    std::array<StarSetup,maxActiveStars> starDiscs;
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
                 DustSetup& dust,SpaceBakeMode bakeMode)
{
    for (unsigned i=0;i<wc;++i) planets[i].cacheSlot=-1;
    for (unsigned i=0;i<sc;++i) starDiscs[i].cacheSlot=-1;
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
        if (game.hasDust() && dust.visible) dust.bakedReady=maps.dustReadyFor(game.dustSeed());
        return;
    }

    const std::uint64_t tick=++maps.lruClock;
    int assignedWorld[maxActiveWorlds]{-1,-1,-1,-1};
    int assignedStar[maxActiveStars]{-1,-1,-1,-1};
    float worldApparent[maxActiveWorlds]{};
    float starApparent[maxActiveStars]{};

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
                bakeWorldRows(game,i,maps.surfaces[s],slot.bakedRows,mapSize);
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
                bakeStarRows(game.star(i),maps.stars[s],slot.bakedRows,starMapSize);
                slot.bakedRows=starMapSize;
                maps.starBakeRowsTotal+=static_cast<std::uint32_t>(rows);
            }
        }
        if (dustEligible && maps.dustBakedSlices<dustSize) {
            const int slices=dustSize-maps.dustBakedSlices;
            bakeDustSlices(maps.dustSeed,maps,maps.dustBakedSlices,dustSize);
            maps.dustBakedSlices=dustSize;
            maps.dustBakeSlicesTotal+=static_cast<std::uint32_t>(slices);
        }
    } else {
        int budget=SpaceMaps::frameBakeBudgetUnits;
        while (budget>0) {
            int bestKind=0; // 1=world, 2=star, 3=dust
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
                bakeWorldRows(game,bestIdx,maps.surfaces[s],slot.bakedRows,slot.bakedRows+rows);
                slot.bakedRows+=rows;
                maps.worldBakeRowsTotal+=static_cast<std::uint32_t>(rows);
                budget-=(rows+SpaceMaps::planetBakeRowsPerUnit-1)/SpaceMaps::planetBakeRowsPerUnit;
            } else if (bestKind==2) {
                const unsigned s=static_cast<unsigned>(assignedStar[bestIdx]);
                auto& slot=maps.starSlots[s];
                const int rows=std::min(starMapSize-slot.bakedRows,budget*SpaceMaps::starBakeRowsPerUnit);
                bakeStarRows(game.star(bestIdx),maps.stars[s],slot.bakedRows,slot.bakedRows+rows);
                slot.bakedRows+=rows;
                maps.starBakeRowsTotal+=static_cast<std::uint32_t>(rows);
                budget-=(rows+SpaceMaps::starBakeRowsPerUnit-1)/SpaceMaps::starBakeRowsPerUnit;
            } else {
                const int slices=std::min(dustSize-maps.dustBakedSlices,budget/SpaceMaps::dustBakeUnitsPerSlice);
                bakeDustSlices(maps.dustSeed,maps,maps.dustBakedSlices,maps.dustBakedSlices+slices);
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
        if (body.star) {
            const auto& s=job.starDiscs[body.slot];
            const SpaceMaps::StarSurface* map=s.cacheSlot>=0
                ? &job.maps->stars[static_cast<unsigned>(s.cacheSlot)] : nullptr;
            renderStar<Native>(s,map,dst,stripY0,stripY1,yOffset);
        } else {
            const auto& p=job.planets[body.slot];
            const SpaceMaps::Surface* map=p.cacheSlot>=0
                ? &job.maps->surfaces[static_cast<unsigned>(p.cacheSlot)] : nullptr;
            const SpaceMaps::RingLutSlot* ringSlot=p.ringLutSlot>=0
                ? &job.maps->ringLuts[static_cast<unsigned>(p.ringLutSlot)] : nullptr;
            const SpaceMaps::RingTexel* ringLut=ringSlot ? ringSlot->texels.data() : nullptr;
            planet<Native>(p,map,ringSlot,dst,stripY0,stripY1,yOffset);
            if (p.ringVisible) renderRing<Native>(p,ringLut,dst,stripY0,stripY1,yOffset);
        }
    }
    if (!drewDust) nebula<Native>(job.dust,*job.cam,*job.maps,dst,stripY0,stripY1,yOffset);
}
}

void drawSpace(const Survey& game,const Camera& cam,SpaceMaps& maps,std::uint16_t* out,
               ParallelExecutor parallel,std::uint16_t* const* bandPixels,SpaceBakeMode bakeMode)
{
    SpaceJob job{};
    job.cam=&cam;
    job.maps=&maps;
    job.out=out;
    job.bandPixels=bandPixels;
    const unsigned wc=game.activeWorldCount();
    const unsigned sc=game.activeStarCount();
    job.bodyCount=0;
    for (unsigned i=0;i<wc;++i) {
        const auto& world=game.world(i);
        const float outerExtent=std::max(world.radius,world.ringOuterRadius);
        job.bodies[job.bodyCount++]={magnitude(world.center-cam.position)-outerExtent,i,false};
        job.planets[i]=preparePlanet(cam,world,game.starLight(i));
    }
    for (unsigned i=0;i<sc;++i) {
        const auto& star=game.star(i);
        job.bodies[job.bodyCount++]={magnitude(star.center-cam.position)-star.radius,i,true};
        job.starDiscs[i]=prepareStar(cam,star,game.clock());
    }
    std::sort(job.bodies.begin(),job.bodies.begin()+job.bodyCount,[](const SpaceBody& a,const SpaceBody& b) {
        return a.surfaceDist>b.surfaceDist;
    });
    if (game.hasDust()) {
        const Vec offset=cam.position-game.dust();
        const Vec center=cam.toView(offset*(-1));
        const auto box=sphereBounds(center,dustRadius);
        const float distanceSquared=dot(offset,offset);
        job.dust={offset,center,box,distanceSquared,dustRadius*dustRadius-distanceSquared,!box.empty(),false};
        job.dustSurfaceDist=std::sqrt(distanceSquared)-dustRadius;
    } else {
        job.dust.visible=false;
        job.dust.bakedReady=false;
        job.dustSurfaceDist=1e30f;
    }
    prepareMaps(game,maps,job.planets,wc,job.starDiscs,sc,job.dust,bakeMode);
    prepareRingLuts(maps,job.planets,wc);
    projectStars(cam,job.stars.data(),job.starCount,job.starsOverflow);
    projectDistantStars(game,cam,job.distantStars.data(),job.distantStarCount);

    const bool useBands=bandPixels && bandPixels[0];
    if (useBands) {
        if (parallel.run && !bandPixels[1]) parallel={};
        parallel.dispatch(bandCount,[](void* raw,int strip,int worker) {
            assert(worker>=0 && worker<ParallelExecutor::maxWorkers);
            const auto& j=*static_cast<const SpaceJob*>(raw);
            auto* const band=j.bandPixels[worker];
            const int y0=strip*bandHeight;
            renderSpaceRange<true>(j,band,y0,y0+bandHeight,y0);
            copyBandSwapped(j.out+y0*width,band,width*bandHeight);
        },&job);
        return;
    }
    if (!parallel.run) {
        renderSpaceRange<false>(job,out,0,height,0);
        return;
    }
    parallel.dispatch(bandCount,[](void* raw,int strip,int) {
        const auto& j=*static_cast<const SpaceJob*>(raw);
        const int y0=strip*bandHeight;
        renderSpaceRange<false>(j,j.out,y0,y0+bandHeight,0);
    },&job);
}
}
