#include "space_internal.h"

namespace far_daylight::space_detail {
namespace {
using namespace scene;
using namespace procedural;

bool sameVec(Vec a, Vec b)
{
    return a.x == b.x && a.y == b.y && a.z == b.z;
}

bool sameWorldKey(const SpaceMaps::WorldKey& a, const SpaceMaps::WorldKey& b)
{
    return a.valid == b.valid && a.id == b.id && a.seed == b.seed && a.kind == b.kind &&
           a.communityCount == b.communityCount &&
           a.radius == b.radius && a.phase == b.phase &&
           sameVec(a.habitatNormal, b.habitatNormal) &&
           sameVec(a.channelAcross, b.channelAcross);
}

bool sameStarKey(const SpaceMaps::StarKey& a, const SpaceMaps::StarKey& b)
{
    return a.valid == b.valid && a.id == b.id && a.seed == b.seed && a.kind == b.kind;
}

bool sameMoonKey(const SpaceMaps::MoonKey& a, const SpaceMaps::MoonKey& b)
{
    return a.valid == b.valid && a.id == b.id && a.seed == b.seed && a.kind == b.kind;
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
    const auto& mt = moonTraits(moon.kind);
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
            macro ? mt.craterDepthMacro : mt.craterDepthMicro,
            macro ? mt.craterRimMacro : mt.craterRimMicro,
        };
    }
    return set;
}

void bakeMoonRowRange(const Moon& moon, const MoonCraterSet& craterSet, SpaceMaps::MoonSurface& dst,
                      int startRow, int endRow)
{
    const auto& mt = moonTraits(moon.kind);
    const Color dark = toColor(mt.dark);
    const Color midC = toColor(mt.mid);
    const Color bright = toColor(mt.bright);
    const std::uint32_t s = moon.seed;
    for (int y = startRow; y < endRow; ++y) {
        for (int x = 0; x < moonMapSize; ++x) {
            const Vec n = mapNormal((x + 0.5f) * 2.0f / moonMapSize - 1.0f, (y + 0.5f) * 2.0f / moonMapSize - 1.0f);
            const float macro = noise(n * 3.1f, s ^ 0x13579bdfu);
            const float mid = noise(n * 8.5f, s ^ 0x2468ace1u);
            const float fine = noise(n * 21.0f, s ^ 0x9e3779b9u);
            float tone = 0.5f;
            switch (moon.kind) {
            case MoonKind::icy: {
                const float lineA = std::abs(2.0f * noise({n.x * 5.2f + n.z * 2.6f, n.y * 6.4f, n.z * 5.2f - n.x * 2.6f}, s ^ 0x61a3u) - 1.0f);
                const float lineB = std::abs(2.0f * noise({n.x * 7.8f - n.y * 3.0f, n.y * 4.5f, n.z * 7.8f + n.y * 3.0f}, s ^ 0xb74du) - 1.0f);
                const float cracks = (1.0f - smooth(0.02f, 0.16f, lineA)) * 0.42f + (1.0f - smooth(0.02f, 0.14f, lineB)) * 0.28f;
                tone = 0.58f + (macro - 0.5f) * 0.30f + (mid - 0.5f) * 0.18f + (fine - 0.5f) * 0.12f - cracks;
                break;
            }
            case MoonKind::basaltic: {
                const float maria = smooth(0.38f, 0.62f, macro * 0.72f + mid * 0.28f);
                tone = 0.22f + 0.54f * maria + (mid - 0.5f) * 0.16f + (fine - 0.5f) * 0.14f;
                break;
            }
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
            const Color albedo = t < 128 ? mix(dark, midC, t * 2)
                                         : mix(midC, bright, (t - 128) * 2);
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
    const auto& wt = worldTraits(world.kind);
    const Color basin = toColor(wt.orbitBasin);
    const Color plain = toColor(wt.orbitPlain);
    const Color ridge = toColor(wt.orbitRidge);
    for (int y = startRow; y < endRow; ++y) {
        for (int x = 0; x < mapSize; ++x) {
            const Vec n = mapNormal((x + 0.5f) * 2 / mapSize - 1, (y + 0.5f) * 2 / mapSize - 1);
            const auto terrain = game.terrain(n, worldIndex);
            const float detail = noise(n * 31.0f, world.seed ^ 0x8f5d1dbbu);
            const float frost = smooth(0.61f, 0.93f, std::abs(n.y) + detail * 0.13f);
            float material = 0.5f;
            switch (world.kind) {
            case WorldKind::canyonRocky:
                material = 0.26f + terrain.elevation * 0.016f + 0.15f * detail + 0.026f * terrain.grain;
                break;
            case WorldKind::geothermalIce:
            case WorldKind::gasGiant:
                material = 0.07f + 0.76f * terrain.cover + 0.21f * frost + 0.10f * detail;
                break;
            }
            const int tone = static_cast<int>(std::clamp(material, 0.0f, 1.0f) * 255);
            const auto albedo = tone < 128 ? mix(basin, plain, tone * 2)
                                           : mix(plain, ridge, (tone - 128) * 2);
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
    for (int y = startRow; y < endRow; ++y) {
        for (int x = 0; x < starMapSize; ++x) {
            const Vec n = starMapNormal(x, y);
            float temp = 0.5f;
            switch (star.kind) {
            case StarKind::yellowG: {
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
                break;
            }
            case StarKind::redM: {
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
                break;
            }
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

void bakeDustRowRange(std::uint32_t seed, NebulaKind kind, SpaceMaps& maps, int z, int yStart, int yEnd)
{
    constexpr float invSpan = 2.0f / (dustSize - 1);
    const float pz = static_cast<float>(z) * invSpan - 1.0f;
    if (kind == NebulaKind::darkDust) {
        const float sz = pz * 1.08f;
        for (int y = yStart; y < yEnd; ++y) {
            const float py = static_cast<float>(y) * invSpan - 1.0f;
            auto* const row = maps.dust.data() + (z * dustSize + y) * dustSize;
            for (int x = 0; x < dustSize; ++x) {
                const float px = static_cast<float>(x) * invSpan - 1.0f;
                const float sx = px * 0.81f;
                const float sy = (py - px * 0.36f) * 1.52f;
                const float r2 = sx * sx + sy * sy + sz * sz;
                // noise() stays within [-1, +1] (+<=1e-5 FP rounding), so r2 >= 1.351 guarantees
                // r2 - 0.32 * mass > 1.03 => envelope == 0 without evaluating any 3D noise octaves.
                if (r2 >= 1.351f) {
                    row[x] = 0u;
                    continue;
                }
                const Vec p{px, py, pz};
                const float mass = noise(p * 2.7f, seed);
                const float envelope = 1.0f - smooth(0.16f, 1.03f, r2 - 0.32f * mass);
                if (envelope <= 0.0f) {
                    row[x] = 0u;
                    continue;
                }
                const float wisps = noise({px * 3.9f + pz * 1.9f, py * 12.8f - px * 3.6f, pz * 4.0f}, seed ^ 0xfe8a45u);
                const float grit = noise(p * 15.5f, seed ^ 0x77031bu);
                const float curl = py - 0.34f * px + 0.34f * mass + wisps * 0.16f;
                const float band = 1.0f - smooth(0.016f, 0.25f, std::abs(curl + 0.19f));
                const float fringe = 1.0f - smooth(0.03f, 0.20f, std::abs(curl - 0.22f - pz * 0.18f));
                const float density = envelope * std::clamp(0.06f + 0.29f * mass + 0.23f * wisps + 0.12f * grit
                                                            + 0.64f * band + 0.38f * fringe, 0.0f, 1.0f);
                row[x] = static_cast<std::uint8_t>(density * 255);
            }
        }
        return;
    }

    if (kind == NebulaKind::emissionFilament) {
        const EmissionNebulaShape sh = nebulaEmissionShape(seed);
        const float sz = pz * sh.ez;
        const float pz2 = pz * pz;
        for (int y = yStart; y < yEnd; ++y) {
            const float py = static_cast<float>(y) * invSpan - 1.0f;
            const float pyz2 = py * py + pz2;
            auto* const row = maps.dust.data() + (z * dustSize + y) * dustSize;
            for (int x = 0; x < dustSize; ++x) {
                const float px = static_cast<float>(x) * invSpan - 1.0f;
                const float sphereR2 = px * px + pyz2;
                if (sphereR2 >= 0.98f) {
                    row[x] = 0u;
                    continue;
                }
                const float sx = px * sh.ex;
                const float sy = (py - px * sh.tilt) * sh.ey;
                const float r2 = sx * sx + sy * sy + sz * sz;
                if (r2 >= 1.24f) {
                    row[x] = 0u;
                    continue;
                }
                const Vec p{px, py, pz};
                const float n0 = noise(p * 2.3f, seed);
                const float sphereMask = 1.0f - smooth(0.76f, 0.98f, sphereR2);
                const float envelope = sphereMask * (1.0f - smooth(0.16f, 0.98f, r2 - 0.24f * n0));
                if (envelope <= 0.0f) {
                    row[x] = 0u;
                    continue;
                }
                const float n1 = noise({px * 3.8f + pz * 1.4f + n0 * 0.82f,
                                        py * 5.4f - px * 1.9f + n0 * 0.56f,
                                        pz * 4.0f - n0 * 0.72f}, seed ^ 0x71b4d3u);
                const float n2 = noise({px * 7.6f - pz * 2.8f + n1 * 0.62f,
                                        py * 7.2f + n0 * 0.50f,
                                        pz * 7.8f + py * 2.4f}, seed ^ 0xc59a1du);
                const float f1 = 1.0f - std::abs(n1);
                const float f2 = 1.0f - std::abs(n2);
                // Carve crisp dark voids between layered 3D filament curtains for clear parallax.
                const float ridge1 = smooth(0.32f, 0.96f, f1) * f1;
                const float ridge2 = smooth(0.42f, 0.98f, f2) * f2;
                const float rimShell = smooth(0.24f, 0.66f, sphereR2) * (1.0f - smooth(0.70f, 0.98f, sphereR2));
                const float coreVeil = 0.045f * (1.0f - smooth(0.10f, 0.55f, sphereR2)) * std::max(0.0f, 0.55f + 0.45f * n0);
                const float density = envelope * std::clamp(
                    coreVeil + 0.56f * ridge1 + 0.28f * ridge2 + 0.34f * rimShell * (0.28f + 0.72f * f1),
                    0.0f, 1.0f);
                row[x] = static_cast<std::uint8_t>(density * 255.0f);
            }
        }
        return;
    }

    // Thin-shell supernova remnant: hollow interior + anisotropic luminous crescent shell + 4 tight shock knots.
    const Vec arcAxis = nebulaRemnantArcAxis(seed);
    const Vec ref = std::abs(arcAxis.y) < 0.85f ? Vec{0.0f, 1.0f, 0.0f} : Vec{1.0f, 0.0f, 0.0f};
    const Vec t1 = unit(cross(arcAxis, ref), {1.0f, 0.0f, 0.0f});
    const Vec t2 = cross(arcAxis, t1);
    std::uint32_t ks = seed ^ 0xbb67ae85u;
    const auto kNext = [&]() {
        ks = ks * 1664525u + 1013904223u;
        return static_cast<float>(ks >> 8) * (1.0f / 16777216.0f);
    };
    const float baseAng = kNext() * 6.2831853f;
    constexpr float knotElev[4]{0.74f, 0.46f, 0.32f, 0.14f};
    constexpr float knotAzOff[4]{0.0f, 1.58f, 3.18f, 4.72f};
    Vec knotDir[4]{};
    for (int k = 0; k < 4; ++k) {
        const float elev = knotElev[k] + (kNext() - 0.5f) * 0.08f;
        const float ringR = std::sqrt(std::max(0.0f, 1.0f - elev * elev));
        const float az = baseAng + knotAzOff[k] + (kNext() - 0.5f) * 0.30f;
        knotDir[k] = unit(arcAxis * elev + (t1 * std::cos(az) + t2 * std::sin(az)) * ringR, arcAxis);
    }

    const float pz2 = pz * pz;
    for (int y = yStart; y < yEnd; ++y) {
        const float py = static_cast<float>(y) * invSpan - 1.0f;
        const float pyz2 = py * py + pz2;
        auto* const row = maps.dust.data() + (z * dustSize + y) * dustSize;
        for (int x = 0; x < dustSize; ++x) {
            const float px = static_cast<float>(x) * invSpan - 1.0f;
            const float r2 = px * px + pyz2;
            // Hollow interior (r < 0.60) and outer corners (r > 1.0) have zero density.
            if (r2 < 0.36f || r2 > 1.00f) {
                row[x] = 0u;
                continue;
            }
            const float invR = invSqrt(r2);
            const float r = r2 * invR;
            const Vec p{px, py, pz};
            const float nWarp = noise(p * 2.8f, seed);
            const float rw = r + 0.045f * nWarp;
            const float shell = 1.0f - smooth(0.030f, 0.145f, std::abs(rw - 0.80f));
            if (shell <= 0.0f) {
                row[x] = 0u;
                continue;
            }
            const Vec u{px * invR, py * invR, pz * invR};
            const float arcDot = dot(u, arcAxis);
            const float arcGain = 0.08f + 0.92f * smooth(-0.18f, 0.52f, arcDot + 0.14f * nWarp);
            const float nFil = noise({px * 6.8f + nWarp * 0.55f,
                                      py * 6.8f - nWarp * 0.45f,
                                      pz * 6.8f + nWarp * 0.40f}, seed ^ 0x4b7d29u);
            const float lacy = 1.0f - std::abs(nFil);
            const float filament = 0.18f + 0.82f * smooth(0.28f, 0.96f, lacy) * lacy;
            float knotMax = 0.0f;
            for (int k = 0; k < 4; ++k) {
                knotMax = std::max(knotMax, smooth(0.955f, 0.996f, dot(u, knotDir[k])));
            }
            float knotBoost = 0.0f;
            if (knotMax > 0.0f) {
                const float nKnot = 0.5f + 0.5f * noise(p * 11.2f, seed ^ 0x91e3a5u);
                knotBoost = knotMax * (0.68f + 0.32f * nKnot);
            }
            const float density = shell * std::clamp(arcGain * (0.60f * filament + 0.12f) + 0.52f * knotBoost,
                                                     0.0f, 1.0f);
            row[x] = static_cast<std::uint8_t>(density * 255.0f);
        }
    }
}

void bakeDustSlices(std::uint32_t seed, NebulaKind kind, SpaceMaps& maps, int startSlice, int endSlice,
                    ParallelExecutor parallel)
{
    const int slices = endSlice - startSlice;
    if (slices <= 0) return;
    if (!parallel.run) {
        for (int z = startSlice; z < endSlice; ++z) bakeDustRowRange(seed, kind, maps, z, 0, dustSize);
        return;
    }
    constexpr int rowsPerStrip = 8;
    static_assert(dustSize % rowsPerStrip == 0, "dustSize must be divisible by rowsPerStrip");
    constexpr int stripsPerSlice = dustSize / rowsPerStrip;
    struct DustBakeJob {
        std::uint32_t seed;
        NebulaKind kind;
        SpaceMaps* maps;
        int startSlice;
    };
    DustBakeJob job{seed, kind, &maps, startSlice};
    parallel.dispatch(slices * stripsPerSlice, [](void* raw, int idx, int) {
        const auto& j = *static_cast<const DustBakeJob*>(raw);
        const int z = j.startSlice + (idx / stripsPerSlice);
        const int y0 = (idx % stripsPerSlice) * rowsPerStrip;
        bakeDustRowRange(j.seed, j.kind, *j.maps, z, y0, y0 + rowsPerStrip);
    }, &job);
}

} // namespace

#if defined(__GNUC__) || defined(__clang__)
__attribute__((noinline))
#endif
void prepareMaps(const Survey& game, SpaceMaps& maps,
                 std::array<PlanetSetup, maxActiveWorlds>& planets, unsigned wc,
                 std::array<StarSetup, maxActiveStars>& starDiscs, unsigned sc,
                 std::array<MoonSetup, maxActiveMoons>& moons, unsigned mc,
                 DustSetup& dust, SpaceBakeMode bakeMode, ParallelExecutor parallel,
                 std::int64_t bakeStartUs, RenderProfile::ClockFn clockUs,
                 std::uint32_t maxBakeUs)
{
    for (unsigned i = 0; i < wc; ++i) planets[i].cacheSlot = -1;
    for (unsigned i = 0; i < sc; ++i) starDiscs[i].cacheSlot = -1;
    for (unsigned i = 0; i < mc; ++i) moons[i].cacheSlot = -1;
    dust.bakedReady = false;

    auto makeWorldKey = [&](unsigned i) -> SpaceMaps::WorldKey {
        const auto& world = game.world(i);
        return {world.id, world.seed, world.kind, world.communityCount, world.radius, world.phase,
                world.habitatNormal, world.channelAcross, true};
    };
    auto makeStarKey = [&](unsigned i) -> SpaceMaps::StarKey {
        const auto& star = game.star(i);
        return {star.id, star.seed, star.kind, true};
    };
    auto makeMoonKey = [&](unsigned i) -> SpaceMaps::MoonKey {
        const auto& moon = game.moon(i);
        return {moon.id, moon.seed, moon.kind, true};
    };

    if (bakeMode == SpaceBakeMode::none) {
        for (unsigned i = 0; i < wc; ++i) {
            if (!planets[i].visible) continue;
            const auto key = makeWorldKey(i);
            for (unsigned s = 0; s < SpaceMaps::worldCacheSlots; ++s) {
                const auto& slot = maps.worldSlots[s];
                if (sameWorldKey(slot.key, key) && slot.bakedRows == mapSize) {
                    planets[i].cacheSlot = static_cast<std::int8_t>(s);
                    break;
                }
            }
        }
        for (unsigned i = 0; i < sc; ++i) {
            if (!starDiscs[i].visible) continue;
            const auto key = makeStarKey(i);
            for (unsigned s = 0; s < SpaceMaps::starCacheSlots; ++s) {
                const auto& slot = maps.starSlots[s];
                if (sameStarKey(slot.key, key) && slot.bakedRows == starMapSize) {
                    starDiscs[i].cacheSlot = static_cast<std::int8_t>(s);
                    break;
                }
            }
        }
        for (unsigned i = 0; i < mc; ++i) {
            if (!moons[i].visible) continue;
            const auto key = makeMoonKey(i);
            for (unsigned s = 0; s < SpaceMaps::moonCacheSlots; ++s) {
                const auto& slot = maps.moonSlots[s];
                if (sameMoonKey(slot.key, key) && slot.bakedRows == moonMapSize) {
                    moons[i].cacheSlot = static_cast<std::int8_t>(s);
                    break;
                }
            }
        }
        if (game.hasDust() && dust.visible) dust.bakedReady = maps.dustReadyFor(game.dustSeed(), game.dustKind());
        return;
    }

    const std::uint64_t tick = ++maps.lruClock;
    int assignedWorld[maxActiveWorlds]{-1, -1, -1, -1};
    int assignedStar[maxActiveStars]{-1, -1, -1, -1};
    int assignedMoon[maxActiveMoons]{-1, -1, -1, -1, -1, -1, -1, -1};
    float worldApparent[maxActiveWorlds]{};
    float starApparent[maxActiveStars]{};
    float moonApparent[maxActiveMoons]{};

    // Pass 1 (worlds): lookup by BodyId, touch hits, and reuse slot in-place on key mismatch.
    for (unsigned i = 0; i < wc; ++i) {
        if (!planets[i].visible) continue;
        const auto& world = game.world(i);
        const auto key = makeWorldKey(i);
        worldApparent[i] = apparentDiameterPx(dot(planets[i].center, planets[i].center), world.radius);
        int found = -1;
        for (unsigned s = 0; s < SpaceMaps::worldCacheSlots; ++s) {
            const auto& slot = maps.worldSlots[s];
            if (!slot.key.valid) continue;
            if ((world.id != 0ull && slot.key.id == world.id) || (world.id == 0ull && sameWorldKey(slot.key, key))) {
                found = static_cast<int>(s);
                break;
            }
        }
        if (found >= 0) {
            auto& slot = maps.worldSlots[static_cast<unsigned>(found)];
            if (sameWorldKey(slot.key, key)) {
                slot.lastUsed = tick;
                if (slot.bakedRows == mapSize) ++maps.worldHits;
            } else {
                slot.key = key;
                slot.bakedRows = 0;
                slot.lastUsed = tick;
            }
            assignedWorld[i] = found;
        }
    }

    // Pass 2 (worlds): allocate empty or LRU slot for visible misses above threshold (or full bake).
    for (unsigned i = 0; i < wc; ++i) {
        if (!planets[i].visible || assignedWorld[i] >= 0) continue;
        if (bakeMode != SpaceBakeMode::full && worldApparent[i] < SpaceMaps::minPlanetBakePx) continue;
        unsigned victim = SpaceMaps::worldCacheSlots;
        for (unsigned s = 0; s < SpaceMaps::worldCacheSlots; ++s) {
            if (!maps.worldSlots[s].key.valid) {
                victim = s;
                break;
            }
        }
        if (victim == SpaceMaps::worldCacheSlots) {
            victim = 0;
            for (unsigned s = 1; s < SpaceMaps::worldCacheSlots; ++s) {
                if (maps.worldSlots[s].lastUsed < maps.worldSlots[victim].lastUsed) victim = s;
            }
            ++maps.worldEvictions;
        }
        maps.worldSlots[victim] = {makeWorldKey(i), 0, tick};
        assignedWorld[i] = static_cast<int>(victim);
    }

    // Pass 1 (stars): lookup by BodyId, touch hits, and reuse slot in-place on key mismatch.
    for (unsigned i = 0; i < sc; ++i) {
        if (!starDiscs[i].visible) continue;
        const auto& star = game.star(i);
        const auto key = makeStarKey(i);
        starApparent[i] = apparentDiameterPx(starDiscs[i].distSq, star.radius);
        int found = -1;
        for (unsigned s = 0; s < SpaceMaps::starCacheSlots; ++s) {
            const auto& slot = maps.starSlots[s];
            if (!slot.key.valid) continue;
            if ((star.id != 0ull && slot.key.id == star.id) || (star.id == 0ull && sameStarKey(slot.key, key))) {
                found = static_cast<int>(s);
                break;
            }
        }
        if (found >= 0) {
            auto& slot = maps.starSlots[static_cast<unsigned>(found)];
            if (sameStarKey(slot.key, key)) {
                slot.lastUsed = tick;
                if (slot.bakedRows == starMapSize) ++maps.starHits;
            } else {
                slot.key = key;
                slot.bakedRows = 0;
                slot.lastUsed = tick;
            }
            assignedStar[i] = found;
        }
    }

    // Pass 2 (stars): allocate empty or LRU slot for visible misses above threshold (or full bake).
    for (unsigned i = 0; i < sc; ++i) {
        if (!starDiscs[i].visible || assignedStar[i] >= 0) continue;
        if (bakeMode != SpaceBakeMode::full && starApparent[i] < SpaceMaps::minStarBakePx) continue;
        unsigned victim = SpaceMaps::starCacheSlots;
        for (unsigned s = 0; s < SpaceMaps::starCacheSlots; ++s) {
            if (!maps.starSlots[s].key.valid) {
                victim = s;
                break;
            }
        }
        if (victim == SpaceMaps::starCacheSlots) {
            victim = 0;
            for (unsigned s = 1; s < SpaceMaps::starCacheSlots; ++s) {
                if (maps.starSlots[s].lastUsed < maps.starSlots[victim].lastUsed) victim = s;
            }
            ++maps.starEvictions;
        }
        maps.starSlots[victim] = {makeStarKey(i), 0, tick};
        assignedStar[i] = static_cast<int>(victim);
    }

    // Pass 1 (moons): lookup by BodyId, touch hits, and reuse slot in-place on key mismatch.
    bool moonSlotUsed[SpaceMaps::moonCacheSlots]{};
    float moonSlotMaxApparent[SpaceMaps::moonCacheSlots]{};
    bool moonHitReady[maxActiveMoons]{};
    for (unsigned i = 0; i < mc; ++i) {
        if (!moons[i].visible) continue;
        const auto& moon = game.moon(i);
        const auto key = makeMoonKey(i);
        moonApparent[i] = moons[i].apparentPx;
        int found = -1;
        for (unsigned s = 0; s < SpaceMaps::moonCacheSlots; ++s) {
            const auto& slot = maps.moonSlots[s];
            if (!slot.key.valid) continue;
            if ((moon.id != 0ull && slot.key.id == moon.id) || (moon.id == 0ull && sameMoonKey(slot.key, key))) {
                found = static_cast<int>(s);
                break;
            }
        }
        if (found >= 0) {
            const unsigned su = static_cast<unsigned>(found);
            auto& slot = maps.moonSlots[su];
            if (sameMoonKey(slot.key, key)) {
                slot.lastUsed = tick;
                moonHitReady[i] = (slot.bakedRows == moonMapSize);
            } else {
                slot.key = key;
                slot.bakedRows = 0;
                slot.lastUsed = tick;
            }
            assignedMoon[i] = found;
            moonSlotUsed[su] = true;
            moonSlotMaxApparent[su] = std::max(moonSlotMaxApparent[su], moonApparent[i]);
        }
    }

    // Pass 2 (moons): allocate empty, off-frame LRU, or strictly smaller on-screen slot in
    // descending apparent-size order so maxActiveMoons (8) > moonCacheSlots (6) never aliases slots.
    unsigned moonMissOrder[maxActiveMoons]{};
    unsigned moonMissCount = 0;
    for (unsigned i = 0; i < mc; ++i) {
        if (!moons[i].visible || assignedMoon[i] >= 0) continue;
        if (bakeMode != SpaceBakeMode::full && moonApparent[i] < SpaceMaps::minMoonBakePx) continue;
        moonMissOrder[moonMissCount++] = i;
    }
    for (unsigned k = 1; k < moonMissCount; ++k) {
        const unsigned idx = moonMissOrder[k];
        unsigned j = k;
        while (j > 0 && moonApparent[moonMissOrder[j - 1]] < moonApparent[idx]) {
            moonMissOrder[j] = moonMissOrder[j - 1];
            --j;
        }
        moonMissOrder[j] = idx;
    }
    for (unsigned k = 0; k < moonMissCount; ++k) {
        const unsigned i = moonMissOrder[k];
        unsigned victim = SpaceMaps::moonCacheSlots;
        for (unsigned s = 0; s < SpaceMaps::moonCacheSlots; ++s) {
            if (!maps.moonSlots[s].key.valid) {
                victim = s;
                break;
            }
        }
        if (victim == SpaceMaps::moonCacheSlots) {
            for (unsigned s = 0; s < SpaceMaps::moonCacheSlots; ++s) {
                if (moonSlotUsed[s]) continue;
                if (victim == SpaceMaps::moonCacheSlots ||
                    maps.moonSlots[s].lastUsed < maps.moonSlots[victim].lastUsed) {
                    victim = s;
                }
            }
        }
        if (victim == SpaceMaps::moonCacheSlots) {
            for (unsigned s = 0; s < SpaceMaps::moonCacheSlots; ++s) {
                if (moonSlotMaxApparent[s] < moonApparent[i] &&
                    (victim == SpaceMaps::moonCacheSlots ||
                     moonSlotMaxApparent[s] < moonSlotMaxApparent[victim])) {
                    victim = s;
                }
            }
            if (victim == SpaceMaps::moonCacheSlots) break;
            for (unsigned j = 0; j < mc; ++j) {
                if (assignedMoon[j] == static_cast<int>(victim)) assignedMoon[j] = -1;
            }
        }
        if (maps.moonSlots[victim].key.valid) ++maps.moonEvictions;
        maps.moonSlots[victim] = {makeMoonKey(i), 0, tick};
        assignedMoon[i] = static_cast<int>(victim);
        moonSlotUsed[victim] = true;
        moonSlotMaxApparent[victim] = moonApparent[i];
    }
    for (unsigned i = 0; i < mc; ++i) {
        if (assignedMoon[i] >= 0 && moonHitReady[i]) ++maps.moonHits;
    }

    // Dust tracking: only reset/bake when visible and above threshold (or full bake).
    float dustApparent = 0.0f;
    bool dustEligible = false;
    if (game.hasDust() && dust.visible) {
        dustApparent = apparentDiameterPx(dust.distanceSquared, dust.radius);
        const std::uint32_t seed = game.dustSeed();
        const NebulaKind kind = game.dustKind();
        if (maps.dustValid && maps.dustSeed == seed && maps.dustKind == kind) {
            dustEligible = (maps.dustBakedSlices < dustSize) &&
                           (bakeMode == SpaceBakeMode::full || dustApparent >= SpaceMaps::minDustBakePx);
        } else if (bakeMode == SpaceBakeMode::full || dustApparent >= SpaceMaps::minDustBakePx) {
            maps.dustSeed = seed;
            maps.dustKind = kind;
            maps.dustBakedSlices = 0;
            maps.dustValid = true;
            dustEligible = true;
        }
    }

    // Pass 3: execute either full synchronous bake or unified per-frame incremental budget.
    if (bakeMode == SpaceBakeMode::full) {
        for (unsigned i = 0; i < wc; ++i) {
            if (assignedWorld[i] < 0) continue;
            const unsigned s = static_cast<unsigned>(assignedWorld[i]);
            auto& slot = maps.worldSlots[s];
            if (slot.bakedRows < mapSize) {
                const int rows = mapSize - slot.bakedRows;
                bakeWorldRows(game, i, maps.surfaces[s], slot.bakedRows, mapSize, parallel);
                slot.bakedRows = mapSize;
                maps.worldBakeRowsTotal += static_cast<std::uint32_t>(rows);
            }
        }
        for (unsigned i = 0; i < sc; ++i) {
            if (assignedStar[i] < 0) continue;
            const unsigned s = static_cast<unsigned>(assignedStar[i]);
            auto& slot = maps.starSlots[s];
            if (slot.bakedRows < starMapSize) {
                const int rows = starMapSize - slot.bakedRows;
                bakeStarRows(game.star(i), maps.stars[s], slot.bakedRows, starMapSize, parallel);
                slot.bakedRows = starMapSize;
                maps.starBakeRowsTotal += static_cast<std::uint32_t>(rows);
            }
        }
        for (unsigned i = 0; i < mc; ++i) {
            if (assignedMoon[i] < 0) continue;
            const unsigned s = static_cast<unsigned>(assignedMoon[i]);
            auto& slot = maps.moonSlots[s];
            if (slot.bakedRows < moonMapSize) {
                const int rows = moonMapSize - slot.bakedRows;
                bakeMoonRows(game.moon(i), maps.moons[s], slot.bakedRows, moonMapSize, parallel);
                slot.bakedRows = moonMapSize;
                maps.moonBakeRowsTotal += static_cast<std::uint32_t>(rows);
            }
        }
        if (dustEligible && maps.dustBakedSlices < dustSize) {
            const int slices = dustSize - maps.dustBakedSlices;
            bakeDustSlices(maps.dustSeed, maps.dustKind, maps, maps.dustBakedSlices, dustSize, parallel);
            maps.dustBakedSlices = dustSize;
            maps.dustBakeSlicesTotal += static_cast<std::uint32_t>(slices);
        }
    } else {
        const bool useTimeCap = (maxBakeUs > 0u && clockUs != nullptr);
        bool bakedAny = false;
        bool bakedDust = false;
        int budget = SpaceMaps::frameBakeBudgetUnits;
        while (budget > 0) {
            // Always allow at least one chunk per frame for forward progress, then stop once wall-clock cap is met.
            if (bakedAny && useTimeCap && RenderProfile::elapsedUs(bakeStartUs, clockUs()) >= maxBakeUs) {
                break;
            }
            int bestKind = 0; // 1=world, 2=star, 3=dust, 4=moon
            unsigned bestIdx = 0;
            float bestScore = -1.0f;
            for (unsigned i = 0; i < wc; ++i) {
                if (assignedWorld[i] < 0 || worldApparent[i] < SpaceMaps::minPlanetBakePx) continue;
                const auto& slot = maps.worldSlots[static_cast<unsigned>(assignedWorld[i])];
                if (slot.bakedRows < mapSize && worldApparent[i] > bestScore) {
                    bestKind = 1;
                    bestIdx = i;
                    bestScore = worldApparent[i];
                }
            }
            if (budget >= SpaceMaps::starBakeUnitsPerRow) {
                for (unsigned i = 0; i < sc; ++i) {
                    if (assignedStar[i] < 0 || starApparent[i] < SpaceMaps::minStarBakePx) continue;
                    const auto& slot = maps.starSlots[static_cast<unsigned>(assignedStar[i])];
                    if (slot.bakedRows < starMapSize && starApparent[i] > bestScore) {
                        bestKind = 2;
                        bestIdx = i;
                        bestScore = starApparent[i];
                    }
                }
            }
            for (unsigned i = 0; i < mc; ++i) {
                if (assignedMoon[i] < 0 || moonApparent[i] < SpaceMaps::minMoonBakePx) continue;
                const auto& slot = maps.moonSlots[static_cast<unsigned>(assignedMoon[i])];
                if (slot.bakedRows < moonMapSize && moonApparent[i] > bestScore) {
                    bestKind = 4;
                    bestIdx = i;
                    bestScore = moonApparent[i];
                }
            }
            if (dustEligible && !bakedDust && maps.dustBakedSlices < dustSize &&
                budget >= SpaceMaps::dustBakeUnitsPerSlice && dustApparent > bestScore) {
                bestKind = 3;
                bestScore = dustApparent;
            }
            if (bestKind == 0) break;
            if (bestKind == 1) {
                const unsigned s = static_cast<unsigned>(assignedWorld[bestIdx]);
                auto& slot = maps.worldSlots[s];
                int maxRows = budget * SpaceMaps::planetBakeRowsPerUnit;
                if (useTimeCap) maxRows = std::min(maxRows, 4);
                const int rows = std::min(mapSize - slot.bakedRows, maxRows);
                bakeWorldRows(game, bestIdx, maps.surfaces[s], slot.bakedRows, slot.bakedRows + rows, parallel);
                slot.bakedRows += rows;
                maps.worldBakeRowsTotal += static_cast<std::uint32_t>(rows);
                budget -= (rows + SpaceMaps::planetBakeRowsPerUnit - 1) / SpaceMaps::planetBakeRowsPerUnit;
            } else if (bestKind == 2) {
                const unsigned s = static_cast<unsigned>(assignedStar[bestIdx]);
                auto& slot = maps.starSlots[s];
                int maxRows = budget / SpaceMaps::starBakeUnitsPerRow;
                if (useTimeCap) maxRows = std::min(maxRows, 2);
                const int rows = std::min(starMapSize - slot.bakedRows, maxRows);
                bakeStarRows(game.star(bestIdx), maps.stars[s], slot.bakedRows, slot.bakedRows + rows, parallel);
                slot.bakedRows += rows;
                maps.starBakeRowsTotal += static_cast<std::uint32_t>(rows);
                budget -= rows * SpaceMaps::starBakeUnitsPerRow;
            } else if (bestKind == 4) {
                const unsigned s = static_cast<unsigned>(assignedMoon[bestIdx]);
                auto& slot = maps.moonSlots[s];
                int maxRows = budget * SpaceMaps::moonBakeRowsPerUnit;
                if (useTimeCap) maxRows = std::min(maxRows, 8);
                const int rows = std::min(moonMapSize - slot.bakedRows, maxRows);
                bakeMoonRows(game.moon(bestIdx), maps.moons[s], slot.bakedRows, slot.bakedRows + rows, parallel);
                slot.bakedRows += rows;
                maps.moonBakeRowsTotal += static_cast<std::uint32_t>(rows);
                budget -= (rows + SpaceMaps::moonBakeRowsPerUnit - 1) / SpaceMaps::moonBakeRowsPerUnit;
            } else {
                int maxSlices = budget / SpaceMaps::dustBakeUnitsPerSlice;
                if (useTimeCap) maxSlices = std::min(maxSlices, 1);
                const int slices = std::min(dustSize - maps.dustBakedSlices, maxSlices);
                bakeDustSlices(maps.dustSeed, maps.dustKind, maps, maps.dustBakedSlices, maps.dustBakedSlices + slices, parallel);
                maps.dustBakedSlices += slices;
                maps.dustBakeSlicesTotal += static_cast<std::uint32_t>(slices);
                budget -= slices * SpaceMaps::dustBakeUnitsPerSlice;
                // Under wall-clock capping, cap nebula baking to one slice per frame so equatorial slices
                // cannot stack multiple chunks past maxBakeUs during heavy space frames.
                if (useTimeCap) bakedDust = true;
            }
            bakedAny = true;
        }
    }

    // Pass 4: bind only completed slots so workers never read partially baked surfaces.
    for (unsigned i = 0; i < wc; ++i) {
        if (assignedWorld[i] >= 0 && maps.worldSlots[static_cast<unsigned>(assignedWorld[i])].bakedRows == mapSize) {
            planets[i].cacheSlot = static_cast<std::int8_t>(assignedWorld[i]);
        }
    }
    for (unsigned i = 0; i < sc; ++i) {
        if (assignedStar[i] >= 0 && maps.starSlots[static_cast<unsigned>(assignedStar[i])].bakedRows == starMapSize) {
            starDiscs[i].cacheSlot = static_cast<std::int8_t>(assignedStar[i]);
        }
    }
    for (unsigned i = 0; i < mc; ++i) {
        if (assignedMoon[i] >= 0 && maps.moonSlots[static_cast<unsigned>(assignedMoon[i])].bakedRows == moonMapSize) {
            moons[i].cacheSlot = static_cast<std::int8_t>(assignedMoon[i]);
        }
    }
    if (game.hasDust() && dust.visible) dust.bakedReady = maps.dustReadyFor(game.dustSeed(), game.dustKind());
}

} // namespace far_daylight::space_detail
