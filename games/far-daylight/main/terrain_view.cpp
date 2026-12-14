#include "raster.h"
#include "view.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <new>
#ifdef ESP_PLATFORM
#include "esp_heap_caps.h"
#endif

namespace far_daylight {
namespace scene {

struct PatchVertex {
    Vec relPos;             // World-center-relative displaced vertex: n * (R + elevation).
    std::uint16_t lit565;   // Pre-lit native RGB565 surface color before view-dependent distance haze.
    std::uint16_t scaleQ;   // Quantized R / (R + elevation) across [0.75, 1.25] for undisplaced sphere distance.
};
static_assert(sizeof(PatchVertex) == 16, "PatchVertex must stay compact for L1/PSRAM cache fit");

struct PatchEntry {
    static constexpr std::uint32_t emptyKey = 0xffffffffu;
    std::array<PatchVertex, 9> verts; // 3x3 grid (2x2 cells, 8 inward-wound triangles).
    std::uint32_t key;
    std::uint32_t stamp;
    std::int16_t minElevQ;            // Minimum vertex elevation * 16 (floored).
    std::int16_t maxElevQ;            // Maximum vertex elevation * 16 (ceiled).
    std::uint32_t reserved;
};
static_assert(sizeof(PatchEntry) == 160, "PatchEntry must align cleanly to 32-byte cache lines");

struct TerrainCache {
    static constexpr unsigned numSets = 256;
    static constexpr unsigned numWays = 4;
    static constexpr unsigned capacity = numSets * numWays;

    struct WorldSig {
        std::uint32_t seed = 0;
        unsigned planet = 0;
        float radius = 0.0f;
        float phase = 0.0f;
        float channelX = 0.0f;
        bool valid = false;
    };

    WorldSig sig{};
    std::uint32_t frameStamp = 0;
    std::array<PatchEntry, capacity> entries{};

    void clear()
    {
        for (auto& e : entries) {
            e.key = PatchEntry::emptyKey;
            e.stamp = 0;
        }
        frameStamp = 0;
    }

    void beginFrame(const World& world, unsigned planetIndex)
    {
        if (!sig.valid || sig.seed != world.seed || sig.planet != planetIndex ||
            sig.radius != world.radius || sig.phase != world.phase ||
            sig.channelX != world.channelAcross.x || frameStamp >= 0xfffffff0u) {
            clear();
            sig = {world.seed, planetIndex, world.radius, world.phase, world.channelAcross.x, true};
        }
        ++frameStamp;
    }

    static unsigned setOf(std::uint32_t key)
    {
        std::uint32_t h = key;
        h ^= h >> 16;
        h *= 0x7feb352du;
        h ^= h >> 15;
        return h & (numSets - 1u);
    }

    PatchEntry* find(std::uint32_t key)
    {
        PatchEntry* base = &entries[setOf(key) * numWays];
        for (unsigned w = 0; w < numWays; ++w) {
            if (base[w].key == key) {
                base[w].stamp = frameStamp;
                return &base[w];
            }
        }
        return nullptr;
    }

    PatchEntry* allocate(std::uint32_t key)
    {
        PatchEntry* base = &entries[setOf(key) * numWays];
        unsigned victim = 0;
        std::uint32_t oldest = base[0].stamp;
        for (unsigned w = 0; w < numWays; ++w) {
            if (base[w].key == PatchEntry::emptyKey) {
                victim = w;
                break;
            }
            if (base[w].stamp < oldest) {
                oldest = base[w].stamp;
                victim = w;
            }
        }
        base[victim].key = key;
        base[victim].stamp = frameStamp;
        return &base[victim];
    }
};

TerrainCache* createTerrainCache()
{
#ifdef ESP_PLATFORM
    void* mem = heap_caps_malloc(sizeof(TerrainCache), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!mem) mem = heap_caps_malloc(sizeof(TerrainCache), MALLOC_CAP_8BIT);
#else
    void* mem = std::malloc(sizeof(TerrainCache));
#endif
    if (!mem) return nullptr;
    auto* cache = new (mem) TerrainCache{};
    cache->clear();
    return cache;
}

void destroyTerrainCache(TerrainCache* cache)
{
    if (!cache) return;
    cache->~TerrainCache();
#ifdef ESP_PLATFORM
    heap_caps_free(cache);
#else
    std::free(cache);
#endif
}

} // namespace scene

namespace {
using namespace scene;

struct Materials { Color floor, crest, strata, shade; };
constexpr Materials rock{{103,53,41},{235,161,104},{164,86,66},{39,31,48}};
constexpr Materials ice{{40,111,150},{209,236,239},{74,134,164},{23,47,82}};

constexpr int maxLodLevel = 8;
constexpr float splitK = 4.7f;        // > 3*sqrt(2) = 4.243: guarantees 2:1 balance and seam-free CDLOD morphing.
constexpr float morphStartK = 6.14f;  // > splitK + sqrt(2) = 6.114: zero morph on edges touching finer patches.
constexpr float morphEndK = 6.54f;    // < 2*splitK - 2*sqrt(2) = 6.572: full morph before touching coarser patches.
constexpr float chordScale = 1.41421356f;
constexpr float scaleMin = 0.75f;
constexpr float scaleSpan = 0.50f;

inline std::uint32_t patchKey(unsigned face, unsigned level, unsigned ix, unsigned iy)
{
    return (face << 20) | (level << 16) | (iy << 8) | ix;
}

// Right-handed outward cube faces (cross(U, V) == N) sharing exact dyadic coordinates along all 12 cube edges.
inline Vec cubePoint(unsigned face, float u, float v)
{
    switch (face) {
        case 0: return { 1.0f,    v,   -u}; // +X: U=(0,0,-1), V=(0,1,0)
        case 1: return {-1.0f,    v,    u}; // -X: U=(0,0, 1), V=(0,1,0)
        case 2: return {    u, 1.0f,   -v}; // +Y: U=(1,0, 0), V=(0,0,-1)
        case 3: return {    u,-1.0f,    v}; // -Y: U=(1,0, 0), V=(0,0, 1)
        case 4: return {    u,    v, 1.0f}; // +Z: U=(1,0, 0), V=(0,1,0)
        default:return {   -u,    v,-1.0f}; // -Z: U=(-1,0,0), V=(0,1,0)
    }
}

struct CubeFaceAxes {
    Vec normal;
    Vec uAxis;
    Vec vAxis;
};

constexpr CubeFaceAxes cubeFaceAxes[6]{
    {{ 1.0f,  0.0f,  0.0f}, { 0.0f, 0.0f, -1.0f}, {0.0f, 1.0f,  0.0f}},
    {{-1.0f,  0.0f,  0.0f}, { 0.0f, 0.0f,  1.0f}, {0.0f, 1.0f,  0.0f}},
    {{ 0.0f,  1.0f,  0.0f}, { 1.0f, 0.0f,  0.0f}, {0.0f, 0.0f, -1.0f}},
    {{ 0.0f, -1.0f,  0.0f}, { 1.0f, 0.0f,  0.0f}, {0.0f, 0.0f,  1.0f}},
    {{ 0.0f,  0.0f,  1.0f}, { 1.0f, 0.0f,  0.0f}, {0.0f, 1.0f,  0.0f}},
    {{ 0.0f,  0.0f, -1.0f}, {-1.0f, 0.0f,  0.0f}, {0.0f, 1.0f,  0.0f}},
};

inline Color unpackNative(std::uint16_t native)
{
    const int r5 = (native >> 11) & 31;
    const int g6 = (native >> 5) & 63;
    const int b5 = native & 31;
    return {(r5 << 3) | (r5 >> 2), (g6 << 2) | (g6 >> 4), (b5 << 3) | (b5 >> 2)};
}

inline Color groundLitColor(const Materials& m, float cover, float grain, float macroElevation,
                            Vec normal, Vec radial, Vec light)
{
    const float incline = 1.0f - std::clamp(dot(normal, radial), 0.0f, 1.0f);
    const float exposed = std::clamp(incline * 2.7f, 0.0f, 1.0f);
    const float layer = macroElevation * 0.27f;
    const float bed = 1.0f - std::abs(2.0f * (layer - static_cast<float>(floorInt(layer))) - 1.0f);
    const int material = static_cast<int>(std::clamp(cover + grain * 0.12f, 0.0f, 1.0f) * 256.0f);
    const auto base = mix(mix(m.floor, m.crest, material), m.strata, static_cast<int>(exposed * bed * 210.0f));
    const int sun = static_cast<int>(70.0f + 186.0f * std::max(0.0f, dot(normal, light)));
    return mix(m.shade, base, sun);
}

[[gnu::noinline]] void buildPatch(const Survey& game, unsigned planetIndex, const Materials& mat, Vec light,
                                  unsigned face, unsigned level, unsigned ix, unsigned iy, PatchEntry& out)
{
    const auto& world = game.world();
    const float R = world.radius;
    const float invR = 1.0f / R;
    constexpr float normalStepM = 0.40f;
    const float normalEps = normalStepM * invR;
    constexpr float invNormalStepM = 1.0f / normalStepM;
    const float h = 1.0f / static_cast<float>(1u << level);
    const float baseU = -1.0f + static_cast<float>(ix * 2u) * h;
    const float baseV = -1.0f + static_cast<float>(iy * 2u) * h;

    float minE = 1e9f;
    float maxE = -1e9f;
    for (unsigned dv = 0; dv < 3u; ++dv) {
        const float v = baseV + static_cast<float>(dv) * h;
        for (unsigned du = 0; du < 3u; ++du) {
            const float u = baseU + static_cast<float>(du) * h;
            const Vec n = unit(cubePoint(face, u, v));
            const auto sample = game.terrain(n, planetIndex);
            const float elev = sample.elevation;
            if (elev < minE) minE = elev;
            if (elev > maxE) maxE = elev;

            // Global axis-aligned 3D macro gradient projected onto the tangent plane: branchless,
            // seam-free across the whole sphere, and bit-identical on shared patch vertices.
            const float macro0 = elev - 0.40f * sample.grain;
            const float gx = (game.terrainMacroElevation(unit({n.x + normalEps, n.y, n.z}), planetIndex) - macro0) * invNormalStepM;
            const float gy = (game.terrainMacroElevation(unit({n.x, n.y + normalEps, n.z}), planetIndex) - macro0) * invNormalStepM;
            const float gz = (game.terrainMacroElevation(unit({n.x, n.y, n.z + normalEps}), planetIndex) - macro0) * invNormalStepM;
            const Vec grad{gx, gy, gz};
            const Vec surfNormal = unit(n - (grad - n * dot(grad, n)), n);

            const Color lit = groundLitColor(mat, sample.cover, sample.grain, macro0, surfNormal, n, light);
            const float radius = R + elev;
            const float invScale = std::clamp(R / radius, scaleMin, scaleMin + scaleSpan);
            const int q = std::clamp(roundInt((invScale - scaleMin) * (65535.0f / scaleSpan)), 0, 65535);
            out.verts[dv * 3u + du] = {n * radius, packNative(lit), static_cast<std::uint16_t>(q)};
        }
    }
    out.minElevQ = static_cast<std::int16_t>(std::clamp(floorInt(minE * 16.0f), -32000, 32000));
    out.maxElevQ = static_cast<std::int16_t>(std::clamp(ceilInt(maxE * 16.0f), -32000, 32000));
    out.reserved = 0;
}

struct FrustumPlanes {
    Vec normal[5];
    float dist[5];
};

inline FrustumPlanes buildFrustumPlanes(const Camera& cam)
{
    constexpr float halfW = width * 0.5f / focal;
    constexpr float halfH = height * 0.5f / focal;
    const float invL = invSqrt(1.0f + halfW * halfW);
    const float invT = invSqrt(1.0f + halfH * halfH);
    return {{
        cam.forward,
        (cam.side + cam.forward * halfW) * invL,
        (cam.forward * halfW - cam.side) * invL,
        (cam.up + cam.forward * halfH) * invT,
        (cam.forward * halfH - cam.up) * invT,
    }, {nearPlane, 0.0f, 0.0f, 0.0f, 0.0f}};
}

inline bool inFrustumCap(const FrustumPlanes& frustum, Vec fromCenter, Vec cDir, float R,
                         float chordUnit, float minE, float maxE, float extraMargin)
{
    const float cosMin = std::max(0.0f, 1.0f - 0.5f * chordUnit * chordUnit);
    const float rMin = std::max(0.0f, (R + minE) * cosMin);
    const float rMax = R + maxE;
    const float midR = 0.5f * (rMin + rMax);
    const float radH = 0.5f * (rMax - rMin) + extraMargin;
    const float tangR = rMax * std::min(1.0f, chordUnit) + extraMargin;
    const Vec rel = cDir * midR - fromCenter;
    for (int i = 0; i < 5; ++i) {
        const Vec& P = frustum.normal[i];
        const float cDot = dot(cDir, P);
        const float sinSq = std::max(0.0f, 1.0f - cDot * cDot);
        const float sinC = sinSq > 1e-8f ? sinSq * invSqrt(sinSq) : 0.0f;
        const float extent = radH * std::abs(cDot) + tangR * sinC;
        if (dot(rel, P) + extent < frustum.dist[i]) return false;
    }
    return true;
}

[[gnu::noinline]] void emitPatch(const PatchEntry& patch, const Camera& cam, const Vec& fromCenter,
                                 const Vec& lodEye, Color fog, const Target& target, float morphStart,
                                 float invMorphSpan, bool canMorph)
{
    LitVertex projected[9];
    Color unpacked[9];
    for (int i = 0; i < 9; ++i) unpacked[i] = unpackNative(patch.verts[i].lit565);

    auto projectVertex = [&](int idx, Vec relPos, Color lit) {
        const Vec offset = relPos - fromCenter;
        const float d2 = dot(offset, offset);
        const float viewDist = d2 > 1e-6f ? d2 * invSqrt(d2) : 0.0f;
        const int haze = std::min(255, static_cast<int>(222.0f * viewDist / (viewDist + 151.0f)));
        projectInto(projected[idx], cam.toView(offset), mix(lit, fog, haze));
    };

    // Corners (0, 2, 6, 8) align directly with the parent level and never morph.
    for (int idx : {0, 2, 6, 8}) {
        projectVertex(idx, patch.verts[idx].relPos, unpacked[idx]);
    }

    // Odd edge midpoints and center diagonal (0 <-> 8) morph continuously toward parent triangles.
    struct OddPartner { int idx, a, b; };
    constexpr OddPartner odds[5]{{1, 0, 2}, {3, 0, 6}, {4, 0, 8}, {5, 2, 8}, {7, 6, 8}};
    for (const auto& odd : odds) {
        const auto& v = patch.verts[odd.idx];
        Vec relPos = v.relPos;
        Color lit = unpacked[odd.idx];
        if (canMorph) {
            const float invScale = scaleMin + static_cast<float>(v.scaleQ) * (scaleSpan / 65535.0f);
            const Vec sphereDelta = relPos * invScale - lodEye;
            const float dSq = dot(sphereDelta, sphereDelta);
            const float dSphere = dSq > 1e-6f ? dSq * invSqrt(dSq) : 0.0f;
            if (dSphere > morphStart) {
                const float m = std::min(1.0f, (dSphere - morphStart) * invMorphSpan);
                const Vec parentPos = (patch.verts[odd.a].relPos + patch.verts[odd.b].relPos) * 0.5f;
                relPos = relPos + (parentPos - relPos) * m;
                const Color& ca = unpacked[odd.a];
                const Color& cb = unpacked[odd.b];
                const Color parentLit{(ca.r + cb.r) >> 1, (ca.g + cb.g) >> 1, (ca.b + cb.b) >> 1};
                lit = mix(lit, parentLit, static_cast<int>(m * 256.0f));
            }
        }
        projectVertex(odd.idx, relPos, lit);
    }

    unsigned allClip = projected[0].clip;
    for (int i = 1; i < 9; ++i) allClip &= projected[i].clip;
    if (allClip) return;

    // Emit 8 inward-wound triangles (shared diagonal (u,v) <-> (u+1,v+1) matches odd center morph (0 <-> 8)).
    for (int dv = 0; dv < 2; ++dv) {
        for (int du = 0; du < 2; ++du) {
            const int i00 = dv * 3 + du;
            const int i10 = i00 + 1;
            const int i01 = i00 + 3;
            const int i11 = i01 + 1;
            target.triangle(projected[i00], projected[i11], projected[i10], true);
            target.triangle(projected[i00], projected[i01], projected[i11], true);
        }
    }
}

void stones(const Survey& game,const Camera& cam,const Target& target,const Materials& m,Color fog,Vec light,
            float altitude,float centerElevation)
{
    constexpr float grid=8.0f, invGrid=1.0f/grid, range=34.0f, invLodSpan=1.0f/460.0f;
    const auto& world=game.world();
    const bool frozen=game.planet()==1;
    const float surfaceRadius = world.radius + centerElevation;
    const float minElev = frozen ? -22.0f : -28.0f;
    const float maxElev = frozen ? 40.0f : 56.0f;
    const float maxRise = std::max(0.0f, maxElev - centerElevation);
    const float maxDrop = std::min(0.0f, minElev - centerElevation);
    const Vec fromCenter=cam.position-world.center;
    const Vec foot=unit(fromCenter)*world.radius;
    const auto cellIndex=[](float p) { return floorInt(p*invGrid); };
    const int xEnd=cellIndex(foot.x+range), yEnd=cellIndex(foot.y+range), zEnd=cellIndex(foot.z+range);
    const float nearby=std::clamp((29.0f-altitude)*0.1f,0.0f,1.0f);
    const float rMin = world.radius - grid * 0.40f;
    const float rMax = world.radius + grid * 0.40f;
    const float rMinSq = rMin * rMin;
    const float rMaxSq = rMax * rMax;
    for (int z=cellIndex(foot.z-range);z<=zEnd;++z) {
        for (int y=cellIndex(foot.y-range);y<=yEnd;++y) {
            for (int x=cellIndex(foot.x-range);x<=xEnd;++x) {
                std::uint32_t key=world.seed+x*0x8da6b343u+y*0xd8163841u+z*0xcb1ab31fu;
                key=(key^(key>>16))*0x7feb352du;
                key^=key>>15;
                if ((key&3u)==0) continue;
                const Vec cell=Vec{x+((key>>2)&63u)*(1.0f/64.0f),y+((key>>8)&63u)*(1.0f/64.0f),
                                   z+((key>>14)&63u)*(1.0f/64.0f)}*grid;
                const Vec offset=cell-foot;
                const float distanceSquared=dot(offset,offset);
                if (distanceSquared>range*range) continue;
                const float cellDot=dot(cell,cell);
                if (cellDot<rMinSq || cellDot>rMaxSq) continue;
                const Vec up=cell*invSqrt(cellDot);
                // Reject cells guaranteed behind the near plane even at the world's extreme elevation.
                const float upFwd = dot(up, cam.forward);
                const float maxViewZ = dot(up * surfaceRadius - fromCenter, cam.forward) +
                                       (upFwd >= 0.0f ? maxRise : maxDrop) * upFwd;
                if (maxViewZ < nearPlane) continue;
                const auto sample=game.terrain(up,game.planet());
                const Vec position=up*(world.radius+sample.elevation)-fromCenter;
                const Vec view=cam.toView(position);
                const float lod=std::min(1.0f,(range*range-distanceSquared)*invLodSpan)*nearby;
                const float size=(0.32f+((key>>20)&255u)*(1.22f/255))*lod;
                if (view.z<nearPlane || size*focal<view.z*2.5f) continue;
                if (std::abs(view.x)>view.z*width*0.5f/focal+size*2 ||
                    std::abs(view.y)>view.z*height*0.5f/focal+size*2) continue;
                if (game.landingGrade(up,game.planet())>0.48f) continue;

                const Vec east=unit(cross(up,{0,0,1}),{1,0,0});
                const Vec north=cross(east,up);
                const Vec across=(east+north*(sample.grain*0.7f))*size;
                const Vec along=(north-east*(sample.grain*0.7f))*(size*(frozen?0.63f:1.11f));
                const Vec base=position-up*(size*0.42f);
                const Vec ridge=position+across*(sample.grain*0.45f)+up*(size*(frozen?1.05f:0.55f));
                const Vec vertices[]{base-across-along,base-across+along,base+across+along,base+across-along,
                                     ridge-along*0.53f,ridge+along*0.33f-up*(size*0.26f)};
                LitVertex projected[6];
                for (int vi = 0; vi < 6; ++vi) {
                    projectInto(projected[vi], cam.toView(vertices[vi]), {});
                }
                constexpr unsigned faces[][3]{{0,1,4},{1,5,4},{1,2,5},{2,3,5},{3,4,5},{3,0,4}};
                const auto stone=mix(m.strata,m.crest,frozen?135:69);
                const int stoneHaze=static_cast<int>(view.z*0.78f);
                for (const auto& face : faces) {
                    auto& pa = projected[face[0]];
                    auto& pb = projected[face[1]];
                    auto& pc = projected[face[2]];
                    if (pa.clip & pb.clip & pc.clip) continue;
                    const Vec a=vertices[face[0]], b=vertices[face[1]], c=vertices[face[2]];
                    const auto normal=unit(cross(b-a,c-a),up);
                    const auto sun=static_cast<int>(60+196*std::max(0.0f,dot(normal,light)));
                    const auto color=mix(mix(m.shade,stone,sun),fog,stoneHaze);
                    pa.screen.color = color;
                    pb.screen.color = color;
                    pc.screen.color = color;
                    target.triangle(pa,pb,pc,false,true);
                }
            }
        }
    }
}
} // namespace

void View::drawTerrain(const Survey& game, const Camera& cam, Color fog, float altitude,
                       const Target& target)
{
    const auto& world = game.world();
    const unsigned index = game.planet();
    const bool frozen = index == 1;
    const auto& material = frozen ? ice : rock;
    const float R = world.radius;
    const Vec fromCenter = cam.position - world.center;
    const float camDist = magnitude(fromCenter);
    const Vec camDir = camDist > 1e-4f ? fromCenter * (1.0f / camDist) : Vec{0.0f, 1.0f, 0.0f};
    const Vec light = unit(sunOffset);
    const FrustumPlanes frustum = buildFrustumPlanes(cam);

    const float worldMinE = frozen ? -22.0f : -28.0f;
    const float worldMaxE = frozen ? 40.0f : 56.0f;
    // Project the LOD reference point to true ground clearance above the undisplaced sphere so mesas and
    // canyon floors keep uniform ~1.2-1.5 m detail underfoot while preserving exact 2:1 CDLOD balance.
    const float lodR = R + std::max(0.0f, altitude);
    const Vec lodEye = camDir * lodR;
    // Exact chord from lodEye to the undisplaced sphere at the geometric horizon of a worldMaxE peak
    // tangent to worldMinE, capped at 1.60 * R so levels 0..1 unconditionally split (1.60 + sqrt(2)/2 < 2.35).
    const float rMin = R + worldMinE;
    const float rMax = R + worldMaxE;
    const float camR = std::max(rMin, camDist);
    const float cosCam = rMin / camR;
    const float cosPeak = rMin / rMax;
    const float sinCam = std::sqrt(std::max(0.0f, 1.0f - cosCam * cosCam));
    const float sinPeak = std::sqrt(std::max(0.0f, 1.0f - cosPeak * cosPeak));
    const float cosHorizon = cosCam * cosPeak - sinCam * sinPeak;
    const float horizonDist = std::sqrt(std::max(0.0f, lodR * lodR + R * R - 2.0f * lodR * R * cosHorizon));
    const float maxRange = std::min(1.60f * R, horizonDist);

    if (terrainCache_) terrainCache_->beginFrame(world, index);

    struct Node {
        std::uint8_t face;
        std::uint8_t level;
        std::uint8_t ix;
        std::uint8_t iy;
    };
    // Push cube faces farthest-first onto the LIFO stack so front-to-back traversal feeds early-Z rejection.
    std::uint8_t faceOrder[6]{0, 1, 2, 3, 4, 5};
    float faceScore[6];
    for (unsigned f = 0; f < 6u; ++f) {
        faceScore[f] = dot(cubeFaceAxes[f].normal, fromCenter);
    }
    for (int i = 1; i < 6; ++i) {
        const std::uint8_t keyFace = faceOrder[i];
        const float keyScore = faceScore[keyFace];
        int j = i - 1;
        while (j >= 0 && faceScore[faceOrder[j]] > keyScore) {
            faceOrder[j + 1] = faceOrder[j];
            --j;
        }
        faceOrder[j + 1] = keyFace;
    }

    // Maximum occupancy for depth 0..8 starting from 6 faces is 6 + 8 * 3 = 30 nodes.
    Node stack[48];
    int sp = 0;
    for (int i = 0; i < 6; ++i) {
        stack[sp++] = {faceOrder[i], 0, 0, 0};
    }

    PatchEntry scratch{};
    while (sp > 0) {
        const Node node = stack[--sp];
        const float h = 1.0f / static_cast<float>(1u << node.level);
        const float u0 = -1.0f + static_cast<float>(node.ix * 2u + 1u) * h;
        const float v0 = -1.0f + static_cast<float>(node.iy * 2u + 1u) * h;
        const Vec cDir = unit(cubePoint(node.face, u0, v0));
        const Vec delta = cDir * R - lodEye;
        const float distSq = dot(delta, delta);
        const float dist = distSq > 1e-6f ? distSq * invSqrt(distSq) : 0.0f;
        const float chordUnit = chordScale * h;
        const float chord = chordUnit * R;

        if (dist - chord > maxRange) continue;
        if (node.level > 0 &&
            !inFrustumCap(frustum, fromCenter, cDir, R, chordUnit, worldMinE, worldMaxE, 1.5f)) {
            continue;
        }

        const float splitR = splitK * h * R;
        if (node.level < maxLodLevel && dist < splitR) {
            const std::uint8_t childLevel = static_cast<std::uint8_t>(node.level + 1u);
            const std::uint8_t cx = static_cast<std::uint8_t>(node.ix * 2u);
            const std::uint8_t cy = static_cast<std::uint8_t>(node.iy * 2u);
            const auto& axes = cubeFaceAxes[node.face];
            const float centerProj = dot(fromCenter, cDir);
            const float uGrad = dot(fromCenter, axes.uAxis) - centerProj * dot(cDir, axes.uAxis);
            const float vGrad = dot(fromCenter, axes.vAxis) - centerProj * dot(cDir, axes.vAxis);
            const std::uint8_t nearU = uGrad >= 0.0f ? 1u : 0u;
            const std::uint8_t nearV = vGrad >= 0.0f ? 1u : 0u;
            const std::uint8_t farU = nearU ^ 1u;
            const std::uint8_t farV = nearV ^ 1u;
            // Push farthest child first so nearest child is popped and rasterized first.
            stack[sp++] = {node.face, childLevel, static_cast<std::uint8_t>(cx + farU), static_cast<std::uint8_t>(cy + farV)};
            if (std::abs(uGrad) >= std::abs(vGrad)) {
                stack[sp++] = {node.face, childLevel, static_cast<std::uint8_t>(cx + farU), static_cast<std::uint8_t>(cy + nearV)};
                stack[sp++] = {node.face, childLevel, static_cast<std::uint8_t>(cx + nearU), static_cast<std::uint8_t>(cy + farV)};
            } else {
                stack[sp++] = {node.face, childLevel, static_cast<std::uint8_t>(cx + nearU), static_cast<std::uint8_t>(cy + farV)};
                stack[sp++] = {node.face, childLevel, static_cast<std::uint8_t>(cx + farU), static_cast<std::uint8_t>(cy + nearV)};
            }
            stack[sp++] = {node.face, childLevel, static_cast<std::uint8_t>(cx + nearU), static_cast<std::uint8_t>(cy + nearV)};
            continue;
        }

        const std::uint32_t key = patchKey(node.face, node.level, node.ix, node.iy);
        PatchEntry* entry = terrainCache_ ? terrainCache_->find(key) : nullptr;
        if (!entry) {
            entry = terrainCache_ ? terrainCache_->allocate(key) : &scratch;
            buildPatch(game, index, material, light, node.face, node.level, node.ix, node.iy, *entry);
        }

        // Tight per-leaf frustum check using cached elevation bounds + inter-vertex slope margin.
        const float cellWidth = h * R;
        const float leafMargin = 1.5f + std::min(16.0f, 0.35f * cellWidth);
        if (!inFrustumCap(frustum, fromCenter, cDir, R, chordUnit,
                          static_cast<float>(entry->minElevQ) * (1.0f / 16.0f),
                          static_cast<float>(entry->maxElevQ) * (1.0f / 16.0f), leafMargin)) {
            continue;
        }

        const float morphStart = morphStartK * h * R;
        const float morphEnd = morphEndK * h * R;
        const float invMorphSpan = 1.0f / (morphEnd - morphStart);
        // maxRange <= 1.60 * R guarantees levels 0..1 always split, so level 2 is the coarsest leaf and never morphs.
        const bool canMorph = node.level > 2 && (dist + chord + 0.05f > morphStart);
        emitPatch(*entry, cam, fromCenter, lodEye, fog, target, morphStart, invMorphSpan, canMorph);
    }

    if (altitude < 29.0f) {
        const float centerElevation = game.terrain(camDir, index).elevation;
        stones(game, cam, target, material, fog, light, altitude, centerElevation);
    }
}
} // namespace far_daylight
