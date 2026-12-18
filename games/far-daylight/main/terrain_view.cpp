#include "celestial_traits.h"
#include "platform_mem.h"
#include "raster.h"
#include "view.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <new>

namespace far_daylight {
namespace scene {

struct PatchVertex {
    Vec relPos;             // Planet-body-relative displaced vertex: n * (R + elevation).
    std::uint16_t base565;  // Unlit native RGB565 surface albedo before sunlight and haze.
    std::uint16_t scaleQ;   // Quantized R / (R + elevation) across [0.75, 1.25] for undisplaced sphere distance.
    std::int8_t nx;         // Quantized planet-body unit surface normal X ([-127, 127]).
    std::int8_t ny;         // Quantized planet-body unit surface normal Y ([-127, 127]).
    std::int8_t nz;         // Quantized planet-body unit surface normal Z ([-127, 127]).
    std::uint8_t pad;
};
static_assert(sizeof(PatchVertex) == 20, "PatchVertex must stay compact for L1/PSRAM cache fit");

struct PatchEntry {
    std::array<PatchVertex, 9> verts; // 3x3 grid (2x2 cells, 8 inward-wound triangles).
    Vec boundCenter{};                // Convex-hull AABB center (planet-body-relative) for tight frustum culling.
    float boundRadius = 0.0f;         // Max vertex radius from boundCenter (+ safety margin); valid for all morph m in [0, 1].
};
static_assert(sizeof(PatchEntry) == 196, "PatchEntry must stay compact");

struct TerrainCache {
    static constexpr std::uint32_t emptyKey = 0xffffffffu;
    static constexpr unsigned numSets = 256;
    static constexpr unsigned numWays = 8;
    static constexpr unsigned capacity = numSets * numWays;
    static constexpr int maxPatchTasks = 512;
    static constexpr int maxPrewarmPatches = 128;

    struct PatchTask {
        PatchEntry* entry = nullptr;
        float morphStart = 0.0f;
        float morphStartSq = 0.0f;
        float invMorphSpan = 0.0f;
        std::uint16_t slotIndex = 0;
        std::uint8_t face = 0;
        std::uint8_t level = 0;
        std::uint8_t ix = 0;
        std::uint8_t iy = 0;
        bool canMorph = false;
        bool needsBuild = false;
    };

    WorldSig sig{};
    std::uint32_t frameStamp = 0;
    std::uint32_t clearCount = 0;
    // Separate contiguous tag/stamp arrays fit all 8 ways of a set into a single 32-byte block.
    std::array<std::uint32_t, capacity> keys{};
    std::array<std::uint32_t, capacity> stamps{};
    std::array<PatchEntry, capacity> entries{};
    // Parallel front-end scratch owned by TerrainCache in PSRAM (zero stack / zero internal SRAM).
    std::array<PatchTask, maxPatchTasks> tasks{};
    std::array<BandQueue::Phase0Batch, maxPatchTasks> batches{};

    void clear()
    {
        keys.fill(emptyKey);
        stamps.fill(0);
        frameStamp = 0;
    }

    void beginFrame(const World& world)
    {
        if (!sig.matches(world) || frameStamp >= 0xfffffff0u) {
            clear();
            ++clearCount;
            sig.assign(world);
        }
        ++frameStamp;
    }

    static unsigned setOf(std::uint32_t key)
    {
        // Spatial 16x16 tiling keeps nearby same-level patches collision-free across the 256 sets.
        const unsigned tile = ((key >> 4) & 0xf0u) | (key & 0x0fu);
        return (tile ^ ((key >> 16) * 73u)) & (numSets - 1u);
    }

    PatchEntry* find(std::uint32_t key)
    {
        const unsigned base = setOf(key) * numWays;
        for (unsigned w = 0; w < numWays; ++w) {
            if (keys[base + w] == key) {
                stamps[base + w] = frameStamp;
                return &entries[base + w];
            }
        }
        return nullptr;
    }

    PatchEntry* allocate(std::uint32_t key)
    {
        const unsigned base = setOf(key) * numWays;
        unsigned victim = 0;
        std::uint32_t oldest = stamps[base];
        for (unsigned w = 0; w < numWays; ++w) {
            if (keys[base + w] == emptyKey) {
                victim = w;
                break;
            }
            if (stamps[base + w] < oldest) {
                oldest = stamps[base + w];
                victim = w;
            }
        }
        keys[base + victim] = key;
        stamps[base + victim] = frameStamp;
        return &entries[base + victim];
    }

    // Reserve a unique cache slot for parallel buildPatch only if no same-frame entry is evicted.
    PatchEntry* allocateDisjoint(std::uint32_t key, std::uint16_t& slotOut)
    {
        const unsigned base = setOf(key) * numWays;
        unsigned victim = 0;
        std::uint32_t oldest = stamps[base];
        for (unsigned w = 0; w < numWays; ++w) {
            if (keys[base + w] == emptyKey) {
                victim = w;
                oldest = 0u;
                break;
            }
            if (stamps[base + w] < oldest) {
                oldest = stamps[base + w];
                victim = w;
            }
        }
        if (oldest == frameStamp) return nullptr;
        const unsigned slot = base + victim;
        keys[slot] = key;
        stamps[slot] = frameStamp;
        slotOut = static_cast<std::uint16_t>(slot);
        return &entries[slot];
    }
};

TerrainCache* createTerrainCache()
{
    void* mem = allocPsram(sizeof(TerrainCache));
    if (!mem) return nullptr;
    auto* cache = new (mem) TerrainCache{};
    cache->clear();
    return cache;
}

void destroyTerrainCache(TerrainCache* cache)
{
    if (!cache) return;
    cache->~TerrainCache();
    freeBuffer(cache);
}

struct StoneCacheEntry {
    std::int16_t cx = 0;
    std::int16_t cy = 0;
    std::int16_t cz = 0;
    // 0 = empty, 1 = terrain sampled only, 2 = grade pass (<= 0.48), 3 = grade reject (> 0.48)
    std::uint8_t state = 0;
    std::uint8_t pad = 0;
    float elevation = 0.0f;
    float grain = 0.0f;
};
static_assert(sizeof(StoneCacheEntry) == 16, "StoneCacheEntry must stay compact");

struct StoneCache {
    static constexpr unsigned capacity = 512;

    WorldSig sig{};
    std::array<StoneCacheEntry, capacity> entries{};

    void clear()
    {
        for (auto& e : entries) e.state = 0;
    }

    void beginFrame(const World& world)
    {
        if (!sig.matches(world)) {
            clear();
            sig.assign(world);
        }
    }
};

StoneCache* createStoneCache()
{
    void* mem = allocPsram(sizeof(StoneCache));
    if (!mem) return nullptr;
    auto* cache = new (mem) StoneCache{};
    cache->clear();
    return cache;
}

void destroyStoneCache(StoneCache* cache)
{
    if (!cache) return;
    cache->~StoneCache();
    freeBuffer(cache);
}

} // namespace scene

namespace {
using namespace scene;

struct Materials { Color floor, crest, strata, shade; };

inline constexpr Color toColor(TraitRgb c) { return {c.r, c.g, c.b}; }

inline constexpr Materials worldMaterials(const WorldTraits& wt)
{
    return {toColor(wt.matFloor), toColor(wt.matCrest), toColor(wt.matStrata), toColor(wt.matShade)};
}

constexpr int maxLodLevel = 8;
constexpr float chordScale = 1.41421356f;
// Ground/walking CDLOD baseline (alt <= 4 m) preserves A-WALK's compact triangle budget and <=0.25 m drift;
// in clear atmospheric flight (4..12 m up to 80 m), splitK scales smoothly to flightSplitK for finer L5/L6/L7
// meshes and a 3.2x wider morph span across the entire A-LOD dive/pull-up (14..74 m) while keeping average
// aerial triangles near A-WALK's baseline, then eases back to groundSplitK over 80..102 m for <=128-patch prewarm.
constexpr float groundSplitK = 5.20f;
constexpr float flightSplitK = 7.20f;
constexpr float morphStartOffset = 1.45f; // > sqrt(2) = 1.4142: zero morph on edges touching finer patches.
constexpr float morphEndMargin = 2.85f;   // > 2*sqrt(2) = 2.8284: full morph before touching coarser patches.
// Compact underfoot L8 ring: preserves <0.12 m steep-down ground fidelity right underfoot while avoiding excess L8 patches.
constexpr float leafSplitK = 2.70f;
constexpr float leafMorphStartK = 1.90f;
constexpr float leafMorphEndK = 2.55f;
static_assert(groundSplitK > 3.0f * chordScale && flightSplitK >= groundSplitK,
              "CDLOD splitK bounds must satisfy 2:1 balance across ground and flight");
static_assert(morphStartOffset > chordScale && morphEndMargin > 2.0f * chordScale,
              "CDLOD morph margins must clear sqrt(2) / 2*sqrt(2) patch chord bounds");
static_assert(2.0f * groundSplitK - morphEndMargin > groundSplitK + morphStartOffset,
              "CDLOD morph span must stay strictly positive at groundSplitK");
static_assert(leafSplitK < 2.0f * groundSplitK - 3.0f * chordScale, "leafSplitK must preserve 2:1 L8/L7 balance");
static_assert(leafMorphEndK < 2.0f * leafSplitK - 2.0f * chordScale, "leafMorphEndK must finish before L7 neighbor edges");
static_assert(leafMorphStartK > 0.0f && leafMorphEndK > leafMorphStartK, "L8 morph span must be strictly positive");
constexpr float scaleMin = 0.75f;
constexpr float scaleSpan = 0.50f;
constexpr float invPow2[maxLodLevel + 1]{
    1.0f, 0.5f, 0.25f, 0.125f, 0.0625f, 0.03125f, 0.015625f, 0.0078125f, 0.00390625f
};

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

inline Color groundBaseColor(const Materials& m, float cover, float grain, float macroElevation,
                             Vec normal, Vec radial)
{
    const float incline = 1.0f - std::clamp(dot(normal, radial), 0.0f, 1.0f);
    const float exposed = std::clamp(incline * 2.7f, 0.0f, 1.0f);
    const float layer = macroElevation * 0.27f;
    const float bed = 1.0f - std::abs(2.0f * (layer - static_cast<float>(floorInt(layer))) - 1.0f);
    const int material = static_cast<int>(std::clamp(cover + grain * 0.12f, 0.0f, 1.0f) * 256.0f);
    return mix(mix(m.floor, m.crest, material), m.strata, static_cast<int>(exposed * bed * 210.0f));
}

[[gnu::noinline]] void buildPatch(const Survey& game, unsigned planetIndex, const Materials& mat,
                                  unsigned face, unsigned level, unsigned ix, unsigned iy, PatchEntry& out)
{
    const auto& world = game.world(planetIndex);
    const float R = world.radius;
    const float invR = fastRecipPos(R);
    constexpr float normalStepM = 0.40f;
    const float normalEps = normalStepM * invR;
    constexpr float invNormalStepM = 1.0f / normalStepM;
    const float h = invPow2[level];
    const float baseU = -1.0f + static_cast<float>(ix * 2u) * h;
    const float baseV = -1.0f + static_cast<float>(iy * 2u) * h;

    const auto qNorm = [](float c) -> std::int8_t {
        return static_cast<std::int8_t>(std::clamp(roundInt(c * 127.0f), -127, 127));
    };

    for (unsigned dv = 0; dv < 3u; ++dv) {
        const float v = baseV + static_cast<float>(dv) * h;
        for (unsigned du = 0; du < 3u; ++du) {
            const float u = baseU + static_cast<float>(du) * h;
            const Vec n = unit(cubePoint(face, u, v));
            const auto sample = game.terrain(n, planetIndex);
            const float elev = sample.elevation;

            // Global axis-aligned 3D macro gradient projected onto the tangent plane: branchless,
            // seam-free across the whole sphere, and bit-identical on shared patch vertices.
            const float macro0 = elev - 0.40f * sample.grain;
            const float gx = (game.terrainMacroElevation(unit({n.x + normalEps, n.y, n.z}), planetIndex) - macro0) * invNormalStepM;
            const float gy = (game.terrainMacroElevation(unit({n.x, n.y + normalEps, n.z}), planetIndex) - macro0) * invNormalStepM;
            const float gz = (game.terrainMacroElevation(unit({n.x, n.y, n.z + normalEps}), planetIndex) - macro0) * invNormalStepM;
            const Vec grad{gx, gy, gz};
            const Vec surfNormal = unit(n - (grad - n * dot(grad, n)), n);

            const Color base = groundBaseColor(mat, sample.cover, sample.grain, macro0, surfNormal, n);
            const float radius = R + elev;
            const float invScale = std::clamp(R * fastRecipPos(radius), scaleMin, scaleMin + scaleSpan);
            const int q = std::clamp(roundInt((invScale - scaleMin) * (65535.0f / scaleSpan)), 0, 65535);
            out.verts[dv * 3u + du] = {
                n * radius, packNative(base), static_cast<std::uint16_t>(q),
                qNorm(surfNormal.x), qNorm(surfNormal.y), qNorm(surfNormal.z), 0u
            };
        }
    }
    Vec bMin = out.verts[0].relPos;
    Vec bMax = bMin;
    for (int i = 1; i < 9; ++i) {
        const Vec& p = out.verts[i].relPos;
        bMin = {std::min(bMin.x, p.x), std::min(bMin.y, p.y), std::min(bMin.z, p.z)};
        bMax = {std::max(bMax.x, p.x), std::max(bMax.y, p.y), std::max(bMax.z, p.z)};
    }
    const Vec bc = (bMin + bMax) * 0.5f;
    float maxR2 = 0.0f;
    for (int i = 0; i < 9; ++i) {
        const Vec d = out.verts[i].relPos - bc;
        maxR2 = std::max(maxR2, dot(d, d));
    }
    out.boundCenter = bc;
    out.boundRadius = std::sqrt(maxR2) + 0.05f;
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

inline bool inFrustumSphere(const Vec* normals, const float* dists, Vec fromCenter, Vec center, float radius)
{
    const Vec rel = center - fromCenter;
    for (int i = 0; i < 5; ++i) {
        if (dot(rel, normals[i]) + radius < dists[i]) return false;
    }
    return true;
}

inline bool inFrustumCapPre(const FrustumPlanes& frustum, Vec fromCenter, Vec cDir,
                            float midR, float radH, float tangR)
{
    const Vec rel = cDir * midR - fromCenter;
    for (int i = 0; i < 5; ++i) {
        const Vec& P = frustum.normal[i];
        const float relDot = dot(rel, P);
        if (relDot >= frustum.dist[i]) continue;
        const float cDot = dot(cDir, P);
        const float sinSq = std::max(0.0f, 1.0f - cDot * cDot);
        const float sinC = sinSq > 1e-8f ? sinSq * invSqrt(sinSq) : 0.0f;
        const float extent = radH * std::abs(cDot) + tangR * sinC;
        if (relDot + extent < frustum.dist[i]) return false;
    }
    return true;
}

[[gnu::noinline]] void emitPatch(const PatchEntry& patch, const Camera& cam, const Vec& fromCenter,
                                 const Vec& lodEye, const Vec& lightScaled, Color shade, int ambient,
                                 float diffuseScale, Color fog, const Target& target, float morphStart,
                                 float morphStartSq, float invMorphSpan, bool canMorph)
{
    LitVertex projected[9];
    int oddMorphW[5]{0, 0, 0, 0, 0};

    // Corners (0, 2, 6, 8) align directly with the parent level and never morph.
    for (int idx : {0, 2, 6, 8}) {
        projectPosInto(projected[idx], cam.toView(patch.verts[idx].relPos - fromCenter));
    }

    // Odd edge midpoints and center diagonal (0 <-> 8) morph continuously toward parent triangles.
    struct OddPartner { int idx, a, b; };
    constexpr OddPartner odds[5]{{1, 0, 2}, {3, 0, 6}, {4, 0, 8}, {5, 2, 8}, {7, 6, 8}};
    for (int k = 0; k < 5; ++k) {
        const auto& odd = odds[k];
        const auto& v = patch.verts[odd.idx];
        Vec relPos = v.relPos;
        if (canMorph) {
            const float invScale = scaleMin + static_cast<float>(v.scaleQ) * (scaleSpan / 65535.0f);
            const Vec sphereDelta = relPos * invScale - lodEye;
            const float dSq = dot(sphereDelta, sphereDelta);
            if (dSq > morphStartSq) {
                const float dSphere = dSq * invSqrt(dSq);
                if (dSphere > morphStart) {
                    const float m = std::min(1.0f, (dSphere - morphStart) * invMorphSpan);
                    const Vec parentPos = (patch.verts[odd.a].relPos + patch.verts[odd.b].relPos) * 0.5f;
                    relPos = relPos + (parentPos - relPos) * m;
                    oddMorphW[k] = static_cast<int>(m * 256.0f);
                }
            }
        }
        projectPosInto(projected[odd.idx], cam.toView(relPos - fromCenter));
    }

    unsigned allClip = projected[0].clip;
    for (int i = 1; i < 9; ++i) allClip &= projected[i].clip;
    if (allClip) return;

    // Cull clipped and back-facing triangles before unpacking albedo, lighting, or computing haze.
    struct TriIdx { std::uint8_t a, b, c; };
    TriIdx visibleTris[8];
    int visibleCount = 0;
    unsigned usedMask = 0u;
    auto testTri = [&](int ia, int ib, int ic) __attribute__((always_inline)) {
        const auto& a = projected[ia];
        const auto& b = projected[ib];
        const auto& c = projected[ic];
        if (a.clip & b.clip & c.clip) return;
        if (((a.clip | b.clip | c.clip) & behind) == 0u) {
            if ((b.screen.x - a.screen.x) * (c.screen.y - a.screen.y) -
                (b.screen.y - a.screen.y) * (c.screen.x - a.screen.x) >= 0.0f) return;
        } else {
            if (dot(cross(b.position - a.position, c.position - a.position), a.position) <= 0.0f) return;
        }
        visibleTris[visibleCount++] = {static_cast<std::uint8_t>(ia),
                                       static_cast<std::uint8_t>(ib),
                                       static_cast<std::uint8_t>(ic)};
        usedMask |= (1u << ia) | (1u << ib) | (1u << ic);
    };
    // Test 8 inward-wound triangles (shared diagonal (u,v) <-> (u+1,v+1) matches odd center morph (0 <-> 8)).
    for (int dv = 0; dv < 2; ++dv) {
        for (int du = 0; du < 2; ++du) {
            const int i00 = dv * 3 + du;
            const int i10 = i00 + 1;
            const int i01 = i00 + 3;
            const int i11 = i01 + 1;
            testTri(i00, i11, i10);
            testTri(i00, i01, i11);
        }
    }
    if (visibleCount == 0) return;

    unsigned lightMask = usedMask;
    for (int k = 0; k < 5; ++k) {
        if (oddMorphW[k] != 0 && (usedMask & (1u << odds[k].idx))) {
            lightMask |= (1u << odds[k].a) | (1u << odds[k].b);
        }
    }
    Color unpacked[9];
    for (int i = 0; i < 9; ++i) {
        if ((lightMask & (1u << i)) == 0u) continue;
        const auto& v = patch.verts[i];
        const float ndl = std::max(0.0f, static_cast<float>(v.nx) * lightScaled.x +
                                         static_cast<float>(v.ny) * lightScaled.y +
                                         static_cast<float>(v.nz) * lightScaled.z);
        const int sun = std::min(256, ambient + static_cast<int>(diffuseScale * ndl));
        unpacked[i] = mix(shade, unpackNative(v.base565), sun);
    }
    for (int k = 0; k < 5; ++k) {
        const int w = oddMorphW[k];
        if (w != 0 && (usedMask & (1u << odds[k].idx))) {
            const Color& ca = unpacked[odds[k].a];
            const Color& cb = unpacked[odds[k].b];
            const Color parentLit{(ca.r + cb.r) >> 1, (ca.g + cb.g) >> 1, (ca.b + cb.b) >> 1};
            unpacked[odds[k].idx] = mix(unpacked[odds[k].idx], parentLit, w);
        }
    }
    for (int i = 0; i < 9; ++i) {
        if ((usedMask & (1u << i)) == 0u) continue;
        const Vec& vp = projected[i].position;
        const float d2 = dot(vp, vp);
        const float viewDist = d2 > 1e-6f ? d2 * invSqrt(d2) : 0.0f;
        const int haze = std::min(255, static_cast<int>(222.0f * viewDist * fastRecipPos(viewDist + 151.0f)));
        projected[i].screen.color = mix(unpacked[i], fog, haze);
    }

    for (int ti = 0; ti < visibleCount; ++ti) {
        const auto& t = visibleTris[ti];
        target.triangle(projected[t.a], projected[t.b], projected[t.c], true);
    }
}

void stones(const Survey& game, const Camera& bodyCam, const Vec& fromCenter, const Target& target,
            const WorldTraits& wt, const Materials& m, Color shade, Color fog, Vec light, float daylight,
            float altitude, float centerElevation, StoneCache* stoneCache)
{
    constexpr float grid = 8.0f, invGrid = 1.0f / grid, range = 34.0f, invLodSpan = 1.0f / 460.0f;
    const auto& world = game.world();
    const unsigned planet = game.planet();
    if (stoneCache) stoneCache->beginFrame(world);
    const float surfaceRadius = world.radius + centerElevation;
    const float minElev = wt.minElevation;
    const float maxElev = wt.maxElevation;
    const float maxRise = std::max(0.0f, maxElev - centerElevation);
    const float maxDrop = std::min(0.0f, minElev - centerElevation);
    const Vec foot = unit(fromCenter) * world.radius;
    const int stoneAmbient = 20 + roundInt(40.0f * daylight);
    const float stoneDiffuse = 196.0f * daylight;
    const auto cellIndex = [](float p) { return floorInt(p * invGrid); };
    const int xEnd = cellIndex(foot.x + range), yEnd = cellIndex(foot.y + range), zEnd = cellIndex(foot.z + range);
    const float nearby = std::clamp((29.0f - altitude) * 0.1f, 0.0f, 1.0f);
    const float rMin = world.radius - grid * 0.40f;
    const float rMax = world.radius + grid * 0.40f;
    const float rMinSq = rMin * rMin;
    const float rMaxSq = rMax * rMax;
    const Color stone = mix(m.strata, m.crest, wt.stoneCrestMix);
    for (int z = cellIndex(foot.z - range); z <= zEnd; ++z) {
        for (int y = cellIndex(foot.y - range); y <= yEnd; ++y) {
            for (int x = cellIndex(foot.x - range); x <= xEnd; ++x) {
                std::uint32_t key = world.seed + x * 0x8da6b343u + y * 0xd8163841u + z * 0xcb1ab31fu;
                key = (key ^ (key >> 16)) * 0x7feb352du;
                key ^= key >> 15;
                if ((key & 3u) == 0) continue;
                const Vec cell = Vec{x + ((key >> 2) & 63u) * (1.0f / 64.0f),
                                     y + ((key >> 8) & 63u) * (1.0f / 64.0f),
                                     z + ((key >> 14) & 63u) * (1.0f / 64.0f)} * grid;
                const Vec offset = cell - foot;
                const float distanceSquared = dot(offset, offset);
                if (distanceSquared > range * range) continue;
                const float cellDot = dot(cell, cell);
                if (cellDot < rMinSq || cellDot > rMaxSq) continue;
                const Vec up = cell * invSqrt(cellDot);
                // Reject cells guaranteed behind the near plane even at the world's extreme elevation.
                const float upFwd = dot(up, bodyCam.forward);
                const float maxViewZ = dot(up * surfaceRadius - fromCenter, bodyCam.forward) +
                                       (upFwd >= 0.0f ? maxRise : maxDrop) * upFwd;
                if (maxViewZ < nearPlane) continue;

                StoneCacheEntry* slot = nullptr;
                bool slotHit = false;
                if (stoneCache && x >= -32768 && x <= 32767 && y >= -32768 && y <= 32767 &&
                    z >= -32768 && z <= 32767) {
                    slot = &stoneCache->entries[(key >> 2) & (StoneCache::capacity - 1u)];
                    slotHit = slot->state != 0u && slot->cx == static_cast<std::int16_t>(x) &&
                              slot->cy == static_cast<std::int16_t>(y) &&
                              slot->cz == static_cast<std::int16_t>(z);
                    if (slotHit && slot->state == 3u) continue;
                }

                float elevation = 0.0f;
                float grain = 0.0f;
                if (slotHit) {
                    elevation = slot->elevation;
                    grain = slot->grain;
                } else {
                    const auto sample = game.terrain(up, planet);
                    elevation = sample.elevation;
                    grain = sample.grain;
                    if (slot) {
                        slot->cx = static_cast<std::int16_t>(x);
                        slot->cy = static_cast<std::int16_t>(y);
                        slot->cz = static_cast<std::int16_t>(z);
                        slot->state = 1u;
                        slot->elevation = elevation;
                        slot->grain = grain;
                    }
                }

                const Vec position = up * (world.radius + elevation) - fromCenter;
                const Vec view = bodyCam.toView(position);
                const float lod = std::min(1.0f, (range * range - distanceSquared) * invLodSpan) * nearby;
                const float size = (0.32f + ((key >> 20) & 255u) * (1.22f / 255)) * lod;
                if (view.z < nearPlane || size * focal < view.z * 1.1f) continue;
                if (std::abs(view.x) > view.z * width * 0.5f / focal + size * 2 ||
                    std::abs(view.y) > view.z * height * 0.5f / focal + size * 2) continue;

                if (!(slotHit && slot->state == 2u)) {
                    const bool steep = game.landingGrade(up, planet) > 0.48f;
                    if (slot) slot->state = steep ? 3u : 2u;
                    if (steep) continue;
                }

                const Vec east = unit(cross(up, {0, 0, 1}), {1, 0, 0});
                const Vec north = cross(east, up);
                const Vec across = (east + north * (grain * 0.7f)) * size;
                const Vec along = (north - east * (grain * 0.7f)) * (size * wt.stoneAlongScale);
                const Vec base = position - up * (size * 0.42f);
                const Vec ridge = position + across * (grain * 0.45f) + up * (size * wt.stoneRidgeScale);
                const Vec vertices[]{base - across - along, base - across + along, base + across + along,
                                     base + across - along, ridge - along * 0.53f,
                                     ridge + along * 0.33f - up * (size * 0.26f)};
                LitVertex projected[6];
                for (int vi = 0; vi < 6; ++vi) {
                    projectInto(projected[vi], bodyCam.toView(vertices[vi]), {});
                }
                constexpr unsigned faces[][3]{{0, 1, 4}, {1, 5, 4}, {1, 2, 5}, {2, 3, 5}, {3, 4, 5}, {3, 0, 4}};
                const int distHaze = std::min(240, static_cast<int>(view.z * 0.78f));
                const int fadeHaze = static_cast<int>((1.0f - lod) * 240.0f);
                const int stoneHaze = std::max(distHaze, fadeHaze);
                for (const auto& face : faces) {
                    auto& pa = projected[face[0]];
                    auto& pb = projected[face[1]];
                    auto& pc = projected[face[2]];
                    if (pa.clip & pb.clip & pc.clip) continue;
                    const Vec a = vertices[face[0]], b = vertices[face[1]], c = vertices[face[2]];
                    const auto normal = unit(cross(b - a, c - a), up);
                    const auto sun = std::min(256, stoneAmbient +
                                                   static_cast<int>(stoneDiffuse * std::max(0.0f, dot(normal, light))));
                    const auto color = mix(mix(shade, stone, sun), fog, stoneHaze);
                    pa.screen.color = color;
                    pb.screen.color = color;
                    pc.screen.color = color;
                    target.triangle(pa, pb, pc, false, true);
                }
            }
        }
    }
}
struct TerrainTraverseContext {
    Camera bodyCam;
    Vec fromCenter;
    Vec lodEye;
    Vec lightScaled;
    Color shade;
    Materials material;
    int ambient;
    float diffuseScale;
    unsigned planetIndex;
    FrustumPlanes frustum;
};

struct TerrainLeafVisit {
    std::uint8_t face;
    std::uint8_t level;
    std::uint8_t ix;
    std::uint8_t iy;
    float morphStart;
    float invMorphSpan;
    bool canMorph;
};

// Shared front-to-back CDLOD cube-sphere quadtree traversal used by both serial drawTerrainPatches
// (View::drawDirect / fallback) and parallel prepareTerrainFrame (View::draw) so ordering stays bit-exact.
template <typename OnLeaf>
bool traverseTerrainPatches(const Survey& game, const Camera& cam, float altitude, float daylight,
                            TerrainTraverseContext& ctx, OnLeaf&& onLeaf)
{
    const auto& world = game.world();
    const unsigned index = game.planet();
    const auto& wt = worldTraits(world.kind);
    const Materials material = worldMaterials(wt);
    const float R = world.radius;
    const Vec fromCenter = game.worldToBody(cam.position - world.center, index);
    const Camera bodyCam{
        cam.position,
        game.worldToBody(cam.forward, index),
        game.worldToBody(cam.side, index),
        game.worldToBody(cam.up, index),
    };
    const float camDist = magnitude(fromCenter);
    const Vec camDir = camDist > 1e-4f ? fromCenter * (1.0f / camDist) : Vec{0.0f, 1.0f, 0.0f};
    const Vec light = game.starLightBody(index);
    const Vec lightScaled = light * (1.0f / 127.0f);
    const float clampedDay = std::clamp(daylight, 0.0f, 1.0f);
    const int ambient = 24 + roundInt(46.0f * clampedDay);
    const float diffuseScale = 186.0f * clampedDay;
    const Color shade = mix(Color{8, 10, 18}, material.shade, 96 + roundInt(160.0f * clampedDay));
    const FrustumPlanes frustum = buildFrustumPlanes(bodyCam);

    const float worldMinE = wt.minElevation;
    const float worldMaxE = wt.maxElevation;
    // Project the LOD reference point to true ground clearance above the undisplaced sphere so mesas and
    // canyon floors keep uniform ~1.2-1.5 m detail underfoot while preserving exact 2:1 CDLOD balance.
    const float lodR = R + std::max(0.0f, altitude);
    const Vec lodEye = camDir * lodR;
    // Exact chord from lodEye to the undisplaced sphere at the geometric horizon of a worldMaxE peak
    // tangent to worldMinE.
    const float rMin = R + worldMinE;
    const float rMax = R + worldMaxE;
    const float camR = std::max(rMin, camDist);
    const float cosCam = rMin / camR;
    const float cosPeak = rMin / rMax;
    const float sinCam = std::sqrt(std::max(0.0f, 1.0f - cosCam * cosCam));
    const float sinPeak = std::sqrt(std::max(0.0f, 1.0f - cosPeak * cosPeak));
    const float cosHorizon = cosCam * cosPeak - sinCam * sinPeak;
    const float horizonDist = std::sqrt(std::max(0.0f, lodR * lodR + R * R - 2.0f * lodR * R * cosHorizon));

    ctx = {bodyCam, fromCenter, lodEye, lightScaled, shade, material, ambient, diffuseScale, index, frustum};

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

    // Precompute per-level spherical cap, split, and morph constants once per frame (zero __divsf3 in traversal).
    struct LevelGeom {
        float chord;
        float midR;
        float radH;
        float tangR;
        float splitR;
        float morphStart;
        float invMorphSpan;
    };
    const float invR = fastRecipPos(R);
    const float riseU = std::clamp((altitude - 4.0f) * (1.0f / 8.0f), 0.0f, 1.0f);
    const float fallU = std::clamp((102.0f - altitude) * (1.0f / 22.0f), 0.0f, 1.0f);
    const float flightU = std::min(riseU, fallU);
    const float flightT = flightU * flightU * (3.0f - 2.0f * flightU);
    const float splitK = groundSplitK + (flightSplitK - groundSplitK) * flightT;
    const float morphStartK = splitK + morphStartOffset;
    const float morphEndK = 2.0f * splitK - morphEndMargin;
    const float invMorphK = fastRecipPos(morphEndK - morphStartK);
    constexpr float invLeafMorphK = 1.0f / (leafMorphEndK - leafMorphStartK);
    LevelGeom levelGeom[maxLodLevel + 1];
    for (int lv = 0; lv <= maxLodLevel; ++lv) {
        const float h = invPow2[lv];
        const float chordUnit = chordScale * h;
        const float cosMin = std::max(0.0f, 1.0f - 0.5f * chordUnit * chordUnit);
        const float capRMin = std::max(0.0f, rMin * cosMin);
        const float mK0 = (lv == maxLodLevel) ? leafMorphStartK : morphStartK;
        const float invMK = (lv == maxLodLevel) ? invLeafMorphK : invMorphK;
        const float pow2 = static_cast<float>(1u << lv);
        levelGeom[lv] = {
            chordUnit * R,
            0.5f * (capRMin + rMax),
            0.5f * (rMax - capRMin) + 1.5f,
            rMax * std::min(1.0f, chordUnit) + 1.5f,
            (lv + 1 == maxLodLevel ? leafSplitK : splitK) * h * R,
            mK0 * h * R,
            invMK * invR * pow2,
        };
    }

    // Maximum occupancy for depth 0..8 starting from 6 faces is 6 + 8 * 3 = 30 nodes.
    Node stack[48];
    int sp = 0;
    for (int i = 0; i < 6; ++i) {
        stack[sp++] = {faceOrder[i], 0, 0, 0};
    }

    while (sp > 0) {
        const Node node = stack[--sp];
        const float h = invPow2[node.level];
        const auto& lg = levelGeom[node.level];
        const float u0 = -1.0f + static_cast<float>(node.ix * 2u + 1u) * h;
        const float v0 = -1.0f + static_cast<float>(node.iy * 2u + 1u) * h;
        const Vec cDir = unit(cubePoint(node.face, u0, v0));
        const Vec delta = cDir * R - lodEye;
        const float distSq = dot(delta, delta);
        const float dist = distSq > 1e-6f ? distSq * invSqrt(distSq) : 0.0f;

        if (dist - lg.chord > horizonDist) continue;
        if (node.level > 0 &&
            !inFrustumCapPre(frustum, fromCenter, cDir, lg.midR, lg.radH, lg.tangR)) {
            continue;
        }

        if (node.level < maxLodLevel && dist < lg.splitR) {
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

        // Level 0 always splits in atmosphere (splitR = splitK * R > 2 * R + 120), so level 1 is the coarsest possible leaf.
        const bool canMorph = node.level > 1 && (dist + lg.chord + 0.05f > lg.morphStart);
        if (!onLeaf(TerrainLeafVisit{node.face, node.level, node.ix, node.iy, lg.morphStart, lg.invMorphSpan, canMorph})) {
            return false;
        }
    }
    return true;
}
} // namespace

std::uint32_t View::terrainCacheClears() const
{
    return terrainCache_ ? terrainCache_->clearCount : 0u;
}

void View::prewarmTerrainCache(const Survey& game, const Camera& cam, float altitude)
{
    if (!terrainCache_) return;
    terrainCache_->beginFrame(game.world());
    TerrainTraverseContext ctx{};
    int missCount = 0;
    traverseTerrainPatches(game, cam, altitude, 1.0f, ctx, [&](const TerrainLeafVisit& leaf) {
        if (missCount >= TerrainCache::maxPrewarmPatches) return false;
        const std::uint32_t key = patchKey(leaf.face, leaf.level, leaf.ix, leaf.iy);
        if (terrainCache_->find(key)) return true;
        std::uint16_t slotIndex = 0;
        PatchEntry* entry = terrainCache_->allocateDisjoint(key, slotIndex);
        if (!entry) return false;
        terrainCache_->tasks[missCount++] = {
            entry,
            leaf.morphStart,
            leaf.morphStart * leaf.morphStart,
            leaf.invMorphSpan,
            slotIndex,
            leaf.face,
            leaf.level,
            leaf.ix,
            leaf.iy,
            leaf.canMorph,
            true,
        };
        return true;
    });
    if (missCount <= 0) return;

    struct PrewarmJob {
        const Survey* game;
        TerrainCache* cache;
        unsigned planetIndex;
        Materials material;
        int missCount;
    };
    PrewarmJob job{&game, terrainCache_, ctx.planetIndex, ctx.material, missCount};
    constexpr int patchesPerChunk = 4;
    const int chunks = (missCount + patchesPerChunk - 1) / patchesPerChunk;
    parallel_.dispatch(chunks, [](void* raw, int chunk, int) {
        const auto& j = *static_cast<const PrewarmJob*>(raw);
        const int begin = chunk * patchesPerChunk;
        const int end = std::min(j.missCount, begin + patchesPerChunk);
        for (int i = begin; i < end; ++i) {
            const auto& task = j.cache->tasks[i];
            buildPatch(*j.game, j.planetIndex, j.material, task.face, task.level, task.ix, task.iy, *task.entry);
        }
    }, &job);
}

void View::drawTerrainPatches(const Survey& game, const Camera& cam, Color fog, float altitude,
                              float daylight, const Target& target)
{
    if (terrainCache_) terrainCache_->beginFrame(game.world());
    TerrainTraverseContext ctx{};
    PatchEntry scratch{};
    traverseTerrainPatches(game, cam, altitude, daylight, ctx, [&](const TerrainLeafVisit& leaf) {
        const std::uint32_t key = patchKey(leaf.face, leaf.level, leaf.ix, leaf.iy);
        PatchEntry* entry = terrainCache_ ? terrainCache_->find(key) : nullptr;
        if (!entry) {
            entry = terrainCache_ ? terrainCache_->allocate(key) : &scratch;
            buildPatch(game, ctx.planetIndex, ctx.material, leaf.face, leaf.level, leaf.ix, leaf.iy, *entry);
        }
        if (!inFrustumSphere(ctx.frustum.normal, ctx.frustum.dist, ctx.fromCenter,
                             entry->boundCenter, entry->boundRadius)) {
            return true;
        }
        emitPatch(*entry, ctx.bodyCam, ctx.fromCenter, ctx.lodEye, ctx.lightScaled, ctx.shade, ctx.ambient,
                  ctx.diffuseScale, fog, target, leaf.morphStart, leaf.morphStart * leaf.morphStart,
                  leaf.invMorphSpan, leaf.canMorph);
        return true;
    });
}

bool View::prepareTerrainFrame(const Survey& game, const Camera& cam, Color fog, float altitude,
                               float daylight, TerrainFrameState& state)
{
    if (!terrainCache_) return false;
    terrainCache_->beginFrame(game.world());
    TerrainTraverseContext ctx{};
    int count = 0;
    const bool ok = traverseTerrainPatches(game, cam, altitude, daylight, ctx, [&](const TerrainLeafVisit& leaf) {
        const std::uint32_t key = patchKey(leaf.face, leaf.level, leaf.ix, leaf.iy);
        PatchEntry* entry = terrainCache_->find(key);
        if (entry && !inFrustumSphere(ctx.frustum.normal, ctx.frustum.dist, ctx.fromCenter,
                                      entry->boundCenter, entry->boundRadius)) {
            return true;
        }
        if (count >= TerrainCache::maxPatchTasks) return false;
        std::uint16_t slotIndex = 0;
        bool needsBuild = false;
        if (!entry) {
            entry = terrainCache_->allocateDisjoint(key, slotIndex);
            if (!entry) return false;
            needsBuild = true;
        }
        terrainCache_->tasks[count++] = {
            entry,
            leaf.morphStart,
            leaf.morphStart * leaf.morphStart,
            leaf.invMorphSpan,
            slotIndex,
            leaf.face,
            leaf.level,
            leaf.ix,
            leaf.iy,
            leaf.canMorph,
            needsBuild,
        };
        return true;
    });
    if (!ok) {
        for (int i = 0; i < count; ++i) {
            if (terrainCache_->tasks[i].needsBuild) {
                const unsigned slot = terrainCache_->tasks[i].slotIndex;
                terrainCache_->keys[slot] = TerrainCache::emptyKey;
                terrainCache_->stamps[slot] = 0u;
            }
        }
        return false;
    }
    state = {};
    state.bodyCam = ctx.bodyCam;
    state.fromCenter = ctx.fromCenter;
    state.lodEye = ctx.lodEye;
    state.lightScaled = ctx.lightScaled;
    for (int i = 0; i < 5; ++i) {
        state.frustumNormal[i] = ctx.frustum.normal[i];
        state.frustumDist[i] = ctx.frustum.dist[i];
    }
    state.shade = ctx.shade;
    state.fog = fog;
    state.ambient = ctx.ambient;
    state.diffuseScale = ctx.diffuseScale;
    state.planetIndex = ctx.planetIndex;
    state.patchCount = count;
    return true;
}

void View::emitTerrainPatchRange(const Survey& game, const TerrainFrameState& state, int begin, int end,
                                 BandQueue& queue)
{
    const auto& wt = worldTraits(game.world(state.planetIndex).kind);
    const Materials material = worldMaterials(wt);
    for (int i = begin; i < end; ++i) {
        const auto& task = terrainCache_->tasks[i];
        if (task.needsBuild) {
            buildPatch(game, state.planetIndex, material, task.face, task.level, task.ix, task.iy, *task.entry);
        }
        auto& batch = terrainCache_->batches[i];
        batch.count = 0;
        if (task.needsBuild &&
            !inFrustumSphere(state.frustumNormal, state.frustumDist, state.fromCenter,
                             task.entry->boundCenter, task.entry->boundRadius)) {
            continue;
        }
        const Target batchTarget{nullptr, nullptr, 0, height, 0, &queue, 0u, &batch};
        emitPatch(*task.entry, state.bodyCam, state.fromCenter, state.lodEye, state.lightScaled,
                  state.shade, state.ambient, state.diffuseScale, state.fog, batchTarget,
                  task.morphStart, task.morphStartSq, task.invMorphSpan, task.canMorph);
    }
}

void View::linkTerrainPatchBatches(int patchCount, BandQueue& queue)
{
    queue.linkPhase0Batches(terrainCache_->batches.data(), patchCount);
}

void View::drawTerrainStones(const Survey& game, const Camera& cam, Color fog, float altitude,
                             float daylight, const Target& target, StoneCache* stoneCache)
{
    if (altitude >= 29.0f) return;
    const auto& world = game.world();
    const unsigned index = game.planet();
    const auto& wt = worldTraits(world.kind);
    const Materials material = worldMaterials(wt);
    const Vec fromCenter = game.worldToBody(cam.position - world.center, index);
    const Camera bodyCam{
        cam.position,
        game.worldToBody(cam.forward, index),
        game.worldToBody(cam.side, index),
        game.worldToBody(cam.up, index),
    };
    const float camDist = magnitude(fromCenter);
    const Vec camDir = camDist > 1e-4f ? fromCenter * (1.0f / camDist) : Vec{0.0f, 1.0f, 0.0f};
    const Vec light = game.starLightBody(index);
    const float clampedDay = std::clamp(daylight, 0.0f, 1.0f);
    const Color shade = mix(Color{8, 10, 18}, material.shade, 96 + roundInt(160.0f * clampedDay));
    const float centerElevation = game.terrain(camDir, index).elevation;
    stones(game, bodyCam, fromCenter, target, wt, material, shade, fog, light, clampedDay,
           altitude, centerElevation, stoneCache);
}
} // namespace far_daylight
