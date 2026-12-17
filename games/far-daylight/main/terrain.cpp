#include "celestial_traits.h"
#include "noise.h"
#include "survey.h"
#include <algorithm>
#include <cmath>
#include <memory>

namespace far_daylight {
namespace {
using namespace procedural;

struct NicheSample {
    TerrainSample terrain;
    float suitability;
};

std::uint32_t mixSeed(std::uint32_t x)
{
    x ^= x >> 16;
    x *= 0x7feb352du;
    x ^= x >> 15;
    x *= 0x846ca68bu;
    return x ^ (x >> 16);
}

float nextUnit(std::uint32_t& s)
{
    s = s * 1664525u + 1013904223u;
    return (s >> 8) * (1.0f / 16777216.0f);
}

inline int floorInt(float x)
{
    const int i = static_cast<int>(x);
    return i - (x < static_cast<float>(i) ? 1 : 0);
}

template <bool WithGrain>
NicheSample landscapeImpl(const World& world, Vec n, WorldKind kind)
{
    // Sampling the direction in 3D keeps the poles and longitude seam continuous.
    const float region = noise(n * 5.2f, world.seed);
    const float folds = noise(n * 18.0f, world.seed ^ 0xf23a911du);
    const float grain = WithGrain ? noise(n * 183.0f, world.seed ^ 0x619d3b21u) : 0.0f;
    const float across = dot(n, world.channelAcross);
    switch (kind) {
    case WorldKind::geothermalIce: {
        const float basin = smooth(0.030f, 0.205f, std::abs(across + 0.03f + region * 0.092f));
        const float fissure = 1.0f - smooth(0.020f, 0.17f, std::abs(folds + region * 0.45f + 0.14f));
        const float shelf = smooth(-0.28f, 0.49f, region - folds * 0.24f);
        const float elevation = -10.0f + basin * 27.0f + shelf * 15.0f + folds * 5.0f - fissure * 6.0f;
        const float cover = WithGrain ? std::clamp(0.31f + basin * 0.49f + shelf * 0.21f - fissure * 0.49f, 0.0f, 1.0f) : 0.0f;
        // Prefer warm fissure margins inside the lower glacier basin.
        const float suitability = WithGrain ? (fissure * 1.45f + (1.0f - basin) * 0.90f - shelf * 0.35f) : 0.0f;
        return {{elevation, cover, grain}, suitability};
    }
    case WorldKind::canyonRocky: {
        const float bank = smooth(0.024f, 0.118f, std::abs(across - 0.108f - region * 0.095f - folds * 0.026f));
        const float mesa = smooth(-0.26f, 0.42f, region + folds * 0.40f);
        const float slope = -13.0f + bank * (33.0f + mesa * 19.0f) + region * 10.0f + folds * 3.0f;
        const float layers = slope * (1.0f / 5.2f);
        const float layer = static_cast<float>(floorInt(layers));
        const float shelf = (layer + cubic(std::clamp((layers - layer - 0.22f) * 1.75f, 0.0f, 1.0f))) * 5.2f;
        const float elevation = lerp(slope, shelf, 0.55f);
        const float cover = WithGrain ? std::clamp(0.16f + bank * 0.41f + mesa * 0.24f + folds * 0.18f, 0.0f, 1.0f) : 0.0f;
        // Prefer sheltered low canyon terraces flanked by canyon walls.
        const float suitability = WithGrain
            ? ((1.0f - bank) * 1.50f + (1.0f - std::abs(mesa - 0.35f)) * 0.45f - std::max(0.0f, elevation) * 0.025f)
            : 0.0f;
        return {{elevation, cover, grain}, suitability};
    }
    case WorldKind::gasGiant:
        return {{0.0f, 0.0f, 0.0f}, 0.0f};
    }
    return {{0.0f, 0.0f, 0.0f}, 0.0f};
}

inline NicheSample landscape(const World& world, Vec n, WorldKind kind)
{
    return landscapeImpl<true>(world, n, kind);
}

inline float applyTerraces(const World& w, Vec normal, float elevation)
{
    const float invR2 = w.invRadiusSq;
    const float outerPrimary = (26.0f * 26.0f) * invR2;
    const float outerOther = (18.0f * 18.0f) * invR2;
    for (unsigned c = 0; c < w.communityCount; ++c) {
        const auto& comm = w.communities[c];
        const float dx = normal.x - comm.normal.x;
        const float dy = normal.y - comm.normal.y;
        const float dz = normal.z - comm.normal.z;
        const float unitD2 = dx * dx + dy * dy + dz * dz;
        const float outer = c == 0 ? outerPrimary : outerOther;
        if (unitD2 < outer) {
            const float inner = (c == 0 ? 9.0f * 9.0f : 7.0f * 7.0f) * invR2;
            return lerp(comm.elevation, elevation, smooth(inner, outer, unitD2));
        }
    }
    return elevation;
}

SpeciesTraits deriveTraits(std::uint32_t worldSeed, WorldKind kind, unsigned communityIndex)
{
    const unsigned kindIdx = worldKindIndex(kind);
    const auto& wt = worldTraits(kind);
    std::uint32_t baseRng = mixSeed(worldSeed ^ wt.speciesSeedSalt);
    const float baseFloraScale = 0.86f + nextUnit(baseRng) * 0.42f;
    const float baseFaunaScale = 0.88f + nextUnit(baseRng) * 0.40f;
    const float baseWingAspect = 0.78f + nextUnit(baseRng) * 0.54f;
    const float baseCrestFlare = 0.80f + nextUnit(baseRng) * 0.48f;
    const float basePeriod = 20.5f + nextUnit(baseRng) * 3.0f;
    const unsigned baseFronds = wt.baseFrondMin + (baseRng % 3u);
    const int baseHue = static_cast<int>(nextUnit(baseRng) * 255.0f);
    const int baseAccent = static_cast<int>(nextUnit(baseRng) * 255.0f);

    std::uint32_t localRng = mixSeed(worldSeed ^ (kindIdx * 0x85ebca6bu) ^ ((communityIndex + 1u) * 0xc2b2ae35u));
    const auto jitter = [&](float spread) { return 1.0f + (nextUnit(localRng) - 0.5f) * spread; };
    const int hueOffset = static_cast<int>((nextUnit(localRng) - 0.5f) * 36.0f);
    const int accentOffset = static_cast<int>((nextUnit(localRng) - 0.5f) * 40.0f);

    SpeciesTraits t{};
    t.floraScale = std::clamp(baseFloraScale * jitter(0.20f), 0.78f, 1.38f);
    t.faunaScale = std::clamp(baseFaunaScale * jitter(0.20f), 0.80f, 1.38f);
    t.wingAspect = std::clamp(baseWingAspect * jitter(0.16f), 0.72f, 1.40f);
    t.crestFlare = std::clamp(baseCrestFlare * jitter(0.18f), 0.74f, 1.36f);
    t.cyclePeriod = std::clamp(basePeriod * jitter(0.10f), 20.0f, 24.0f);
    t.floraCount = static_cast<std::uint8_t>(8u + (localRng % 5u));
    nextUnit(localRng);
    t.faunaCount = static_cast<std::uint8_t>(5u + (localRng % 3u));
    t.frondCount = static_cast<std::uint8_t>(baseFronds);
    t.hueShift = static_cast<std::uint8_t>(std::clamp(baseHue + hueOffset, 0, 255));
    t.accentShift = static_cast<std::uint8_t>(std::clamp(baseAccent + accentOffset, 0, 255));
    return t;
}

float rawSlope(const World& world, Vec n, WorldKind kind)
{
    const Vec east = unit(cross(n, {0, 0, 1}), {1, 0, 0});
    const Vec north = cross(east, n);
    const float eps = 4.0f / world.radius;
    const float c = landscape(world, n, kind).terrain.elevation;
    const float de = std::abs(landscape(world, unit(n + east * eps), kind).terrain.elevation - c);
    const float dn = std::abs(landscape(world, unit(n + north * eps), kind).terrain.elevation - c);
    return std::max(de, dn) / 4.0f;
}
}

void Survey::initWorldMetadata(unsigned index)
{
    auto& w = worlds_[index];
    w.invRadiusSq = 1.0f / (w.radius * w.radius);
    if (!worldTraits(w.kind).landable) {
        w.channelAcross = {};
        w.habitatElevation = 0.0f;
        w.communityCount = 0;
        w.terrainPrepared = false;
        w.site = w.habitatNormal * w.radius;
        return;
    }
    const Vec east = unit(cross(w.habitatNormal, {0, 0, 1}), {1, 0, 0});
    w.channelAcross = east * std::cos(w.channelBearing) + cross(east, w.habitatNormal) * std::sin(w.channelBearing);
    const auto sample = landscape(w, w.habitatNormal, w.kind).terrain;
    w.habitatElevation = sample.elevation;
    w.communityCount = 0;
    w.terrainPrepared = false;
    w.site = w.habitatNormal * (w.radius + sample.elevation + 0.40f * sample.grain);
}

void Survey::prepareTerrain(unsigned index)
{
    auto& w = worlds_[index];
    const auto& wt = worldTraits(w.kind);
    if (!wt.landable || w.terrainPrepared) return;
    if (w.invRadiusSq <= 0.0f) initWorldMetadata(index);
    const unsigned kindIdx = worldKindIndex(w.kind);

    // Community 0 anchors the primary survey site; additional communities occupy distinct niches.
    w.communityCount = 1;
    w.communities[0] = {
        w.habitatNormal, {}, w.habitatElevation, w.phase,
        mixSeed(w.seed ^ (kindIdx * 0x7f4a7c15u) ^ 0x13579bdfu),
        deriveTraits(w.seed, w.kind, 0)
    };

    std::uint32_t rng = mixSeed(w.seed ^ wt.nicheSeedSalt);
    const Vec axisA = unit({nextUnit(rng) - 0.5f, nextUnit(rng) - 0.5f, nextUnit(rng) - 0.5f}, {1, 0, 0});
    const Vec axisB = unit(cross(axisA, {0, 1, 0}), {0, 0, 1});
    const Vec axisC = cross(axisA, axisB);

    constexpr int candidateCount = 320;
    constexpr float goldenAngle = 2.39996323f;
    constexpr float minSpacing = 115.0f;
    constexpr float spreadBias = 1.2f;
    const float invR = 1.0f / w.radius;
    const float minUnitChordSq = (minSpacing * invR) * (minSpacing * invR);

    struct Candidate {
        Vec normal;
        float elevation;
        float baseScore;
    };
    auto candidates = std::make_unique<Candidate[]>(candidateCount);
    for (int i = 0; i < candidateCount; ++i) {
        const float y = 1.0f - (2.0f * i + 1.0f) / static_cast<float>(candidateCount);
        const float r = std::sqrt(std::max(0.0f, 1.0f - y * y));
        const float theta = goldenAngle * static_cast<float>(i);
        const Vec normal = unit(axisA * (std::cos(theta) * r) + axisB * y + axisC * (std::sin(theta) * r));
        const auto sample = landscape(w, normal, w.kind);
        const float slope = rawSlope(w, normal, w.kind);
        candidates[i] = {normal, sample.terrain.elevation, sample.suitability - slope * 1.15f};
    }

    while (w.communityCount < maxCommunities) {
        int bestIndex = -1;
        float bestScore = -1e9f;
        for (int i = 0; i < candidateCount; ++i) {
            float nearestUnitSq = 1e9f;
            for (unsigned existing = 0; existing < w.communityCount; ++existing) {
                const Vec diff = candidates[i].normal - w.communities[existing].normal;
                const float d2 = dot(diff, diff);
                if (d2 < nearestUnitSq) nearestUnitSq = d2;
            }
            if (nearestUnitSq < minUnitChordSq) continue;

            // Balance local habitat niche quality with spherical spread so no hemisphere is barren.
            const float spread = std::min(std::sqrt(nearestUnitSq), 1.5f);
            const float score = candidates[i].baseScore + spreadBias * spread;
            if (score > bestScore) {
                bestScore = score;
                bestIndex = i;
            }
        }
        if (bestIndex < 0) break;
        const unsigned slot = w.communityCount++;
        const std::uint32_t commSeed = mixSeed(w.seed ^ (kindIdx * 0x7f4a7c15u) ^ ((slot + 1u) * 0x9e3779b1u));
        std::uint32_t phaseRng = commSeed;
        w.communities[slot] = {
            candidates[bestIndex].normal, {}, candidates[bestIndex].elevation, nextUnit(phaseRng), commSeed,
            deriveTraits(w.seed, w.kind, slot)
        };
    }

    for (unsigned c = 0; c < w.communityCount; ++c) {
        w.communities[c].site = surfaceRel(w.communities[c].normal, index);
    }
    w.site = w.communities[0].site;
    w.terrainPrepared = true;
    ++prepareTerrainCalls_;
}

TerrainSample Survey::terrain(Vec normal, unsigned index) const
{
    const auto& w = worlds_[index];
    if (!worldTraits(w.kind).landable) return {0.0f, 0.0f, 0.0f};
    auto sample = landscape(w, normal, w.kind).terrain;
    const float elevation = applyTerraces(w, normal, sample.elevation);
    sample.elevation = elevation + 0.40f * sample.grain;
    return sample;
}

float Survey::terrainMacroElevation(Vec normal, unsigned index) const
{
    const auto& w = worlds_[index];
    if (!worldTraits(w.kind).landable) return 0.0f;
    const float raw = landscapeImpl<false>(w, normal, w.kind).terrain.elevation;
    return applyTerraces(w, normal, raw);
}
}
