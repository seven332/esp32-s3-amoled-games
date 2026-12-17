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

struct CommunityCache {
    static constexpr unsigned maxCachedFlora = 16;
    static constexpr unsigned maxCachedVents = 3;

    struct WorldSig {
        BodyId id = 0;
        std::uint32_t seed = 0;
        WorldKind kind = WorldKind::canyonRocky;
        unsigned communityCount = 0;
        float radius = 0.0f;
        float phase = 0.0f;
        Vec habitatNormal{};
        Vec channelAcross{};
        bool valid = false;
    };

    struct SiteCache {
        std::uint32_t floraMask = 0;
        std::uint8_t ventMask = 0;
        std::array<Vec, maxCachedFlora> floraPos{};
        std::array<Vec, maxCachedFlora> floraNormal{};
        std::array<Vec, maxCachedVents> ventPos{};
        std::array<Vec, maxCachedVents> ventNormal{};
    };

    WorldSig sig{};
    std::array<SiteCache, maxCommunities> sites{};

    void clear()
    {
        for (auto& s : sites) {
            s.floraMask = 0;
            s.ventMask = 0;
        }
    }

    void beginFrame(const World& world)
    {
        auto sameVec = [](Vec a, Vec b) { return a.x == b.x && a.y == b.y && a.z == b.z; };
        if (!sig.valid || sig.id != world.id || sig.seed != world.seed || sig.kind != world.kind ||
            sig.communityCount != world.communityCount ||
            sig.radius != world.radius || sig.phase != world.phase ||
            !sameVec(sig.habitatNormal, world.habitatNormal) ||
            !sameVec(sig.channelAcross, world.channelAcross)) {
            clear();
            sig = {world.id, world.seed, world.kind, world.communityCount, world.radius, world.phase,
                   world.habitatNormal, world.channelAcross, true};
        }
    }
};

CommunityCache* createCommunityCache()
{
    void* mem = allocPsram(sizeof(CommunityCache));
    if (!mem) return nullptr;
    auto* cache = new (mem) CommunityCache{};
    cache->clear();
    return cache;
}

void destroyCommunityCache(CommunityCache* cache)
{
    if (!cache) return;
    cache->~CommunityCache();
    freeBuffer(cache);
}

} // namespace scene

namespace {
using namespace scene;

constexpr float twoPi = 6.28318531f;
constexpr float invTwoPi = 1.0f / twoPi;
constexpr double twoPiD = 6.28318530717958647692;

float phaseRad(double clock, float freq, float offset = 0.0f)
{
    if (clock >= 0.0 && clock < 4096.0) {
        const float prod = static_cast<float>(clock) * freq;
        float raw = prod - std::floor(prod * invTwoPi) * twoPi;
        if (raw < 0.0f) raw += twoPi;
        else if (raw >= twoPi) raw -= twoPi;
        return raw + offset;
    }
    double raw = std::fmod(clock * static_cast<double>(freq), twoPiD);
    if (raw < 0.0) raw += twoPiD;
    return static_cast<float>(raw) + offset;
}

float phaseUnit(double clock, float rate, float offset = 0.0f)
{
    if (clock >= 0.0 && clock < 4096.0) {
        const float prod = static_cast<float>(clock) * rate + offset;
        float u = prod - std::floor(prod);
        if (u < 0.0f) u += 1.0f;
        else if (u >= 1.0f) u -= 1.0f;
        return u;
    }
    double u = std::fmod(clock * static_cast<double>(rate) + static_cast<double>(offset), 1.0);
    if (u < 0.0) u += 1.0;
    return static_cast<float>(u);
}

float smoothstep(float e0, float e1, float x)
{
    const float t = std::clamp((x - e0) / (e1 - e0), 0.0f, 1.0f);
    return t * t * (3.0f - 2.0f * t);
}

std::uint32_t hash32(std::uint32_t x)
{
    x ^= x >> 16;
    x *= 0x7feb352du;
    x ^= x >> 15;
    x *= 0x846ca68bu;
    return x ^ (x >> 16);
}

float unitRand(std::uint32_t& s)
{
    s = s * 1664525u + 1013904223u;
    return (s >> 8) * (1.0f / 16777216.0f);
}

Color arcColor(Color a, Color b, Color c, std::uint8_t shift)
{
    if (shift < 128) return mix(a, b, static_cast<int>(shift) * 2);
    return mix(b, c, static_cast<int>(shift - 128) * 2);
}

struct LocalCamera {
    Vec position, forward, side, up;
    float daylight = 1.0f;

    Vec toView(Vec offset) const
    {
        return {dot(offset, side), dot(offset, up), dot(offset, forward)};
    }
};

bool inFrustum(const LocalCamera& cam, Vec relPos, float boundRadius, float maxDist)
{
    const Vec v = cam.toView(relPos - cam.position);
    if (v.z < -boundRadius || v.z > maxDist + boundRadius) return false;
    if (v.z <= nearPlane) return true;
    constexpr float halfW = width * 0.5f / focal;
    constexpr float halfH = height * 0.5f / focal;
    return std::abs(v.x) <= v.z * halfW + boundRadius * 1.4f &&
           std::abs(v.y) <= v.z * halfH + boundRadius * 1.4f;
}

int fogAmount(float dist, float scale = 1.0f)
{
    return std::clamp(static_cast<int>(222.0f * scale * dist / (dist + 151.0f)), 0, 232);
}

void drawFacet(const Target& target, const LocalCamera& cam, Vec a, Vec b, Vec c,
               Color base, Color shade, Vec light, Color fog, int haze,
               bool twoSided = false, int emissive = 0)
{
    LitVertex pa, pb, pc;
    projectInto(pa, cam.toView(a - cam.position), {});
    projectInto(pb, cam.toView(b - cam.position), {});
    projectInto(pc, cam.toView(c - cam.position), {});
    if (pa.clip & pb.clip & pc.clip) return;
    const Vec n = unit(cross(b - a, c - a), {0, 1, 0});
    const float ndl = dot(n, light);
    const float diffuse = twoSided ? (0.30f + 0.70f * std::abs(ndl)) : std::max(0.0f, ndl);
    const float day = std::clamp(cam.daylight, 0.0f, 1.0f);
    const int ambient = 24 + roundInt(44.0f * day);
    const float diffuseSpan = 188.0f * day;
    const int lit = std::clamp(std::max(emissive, ambient + static_cast<int>(diffuseSpan * diffuse)), 0, 256);
    const Color effShade = mix(Color{8, 10, 18}, shade, 96 + roundInt(160.0f * day));
    const Color shaded = mix(mix(effShade, base, lit), fog, haze);
    pa.screen.color = shaded;
    pb.screen.color = shaded;
    pc.screen.color = shaded;
    target.triangle(pa, pb, pc, false, true);
}

void drawShadow(const Target& target, const LocalCamera& cam, Vec groundPos,
                Vec east, Vec north, Vec up, float rx, float rz, int keep)
{
    const Vec lift = groundPos + up * 0.08f;
    const LitVertex p0 = project(cam.toView(lift + east * rx - cam.position), {});
    const LitVertex p1 = project(cam.toView(lift + north * rz - cam.position), {});
    const LitVertex p2 = project(cam.toView(lift - east * rx - cam.position), {});
    const LitVertex p3 = project(cam.toView(lift - north * rz - cam.position), {});
    target.shadowTriangle(p0, p1, p2, keep);
    target.shadowTriangle(p0, p2, p3, keep);
}

struct GroundPoint {
    Vec position, normal;
};

GroundPoint groundAt(const Survey& game, unsigned worldIndex, const Community& comm,
                     Vec east, Vec north, float ox, float oz)
{
    const auto& w = game.world(worldIndex);
    const Vec normal = unit(comm.normal * w.radius + east * ox + north * oz);
    return {game.surfaceRel(normal, worldIndex), normal};
}

GroundPoint cachedFloraGround(const Survey& game, unsigned worldIndex, const Community& comm,
                              Vec east, Vec north, float ox, float oz, unsigned floraIdx,
                              CommunityCache::SiteCache* siteCache)
{
    if (siteCache && floraIdx < CommunityCache::maxCachedFlora) {
        const std::uint32_t bit = 1u << floraIdx;
        if (siteCache->floraMask & bit) {
            return {siteCache->floraPos[floraIdx], siteCache->floraNormal[floraIdx]};
        }
        const auto pt = groundAt(game, worldIndex, comm, east, north, ox, oz);
        siteCache->floraPos[floraIdx] = pt.position;
        siteCache->floraNormal[floraIdx] = pt.normal;
        siteCache->floraMask |= bit;
        return pt;
    }
    return groundAt(game, worldIndex, comm, east, north, ox, oz);
}

GroundPoint cachedVentGround(const Survey& game, unsigned worldIndex, const Community& comm,
                             Vec east, Vec north, float ox, float oz, unsigned ventIdx,
                             CommunityCache::SiteCache* siteCache)
{
    if (siteCache && ventIdx < CommunityCache::maxCachedVents) {
        const std::uint8_t bit = static_cast<std::uint8_t>(1u << ventIdx);
        if (siteCache->ventMask & bit) {
            return {siteCache->ventPos[ventIdx], siteCache->ventNormal[ventIdx]};
        }
        const auto pt = groundAt(game, worldIndex, comm, east, north, ox, oz);
        siteCache->ventPos[ventIdx] = pt.position;
        siteCache->ventNormal[ventIdx] = pt.normal;
        siteCache->ventMask = static_cast<std::uint8_t>(siteCache->ventMask | bit);
        return pt;
    }
    return groundAt(game, worldIndex, comm, east, north, ox, oz);
}

struct FrameBasis {
    Vec up, east, north;
};

FrameBasis siteBasis(const Community& comm)
{
    const Vec up = comm.normal;
    const Vec east = unit(cross(up, {0, 0, 1}), {1, 0, 0});
    const Vec north = cross(east, up);
    return {up, east, north};
}

// --- Canyon Rocky (canyonRocky): Amber Fans & Sailwings ---

[[gnu::noinline]] void drawAmberFans(const Survey& game, unsigned worldIndex, const LocalCamera& cam, const Target& target,
                                     const Community& comm, const FrameBasis& basis,
                                     float activeBlend, float windStrength, Vec light, Color fog, float commDist,
                                     CommunityCache::SiteCache* siteCache)
{
    if (commDist > 106.0f) return;
    const auto& t = comm.traits;
    const Vec& channelAcross = game.world(worldIndex).channelAcross;
    const Vec windDir = unit(channelAcross - basis.up * dot(channelAcross, basis.up), basis.east);
    const Color baseFlora = arcColor({255, 198, 62}, {248, 130, 58}, {224, 212, 74}, t.hueShift);
    const Color tipGlow = mix(baseFlora, {255, 246, 204}, static_cast<int>(60 + 115 * activeBlend));
    const Color stemColor{146, 78, 48};
    const Color shadeColor{44, 30, 44};

    const float openBase = 0.40f + 0.60f * activeBlend;
    const double clock = game.clock();

    for (unsigned i = 0; i < t.floraCount; ++i) {
        std::uint32_t rng = hash32(comm.seed ^ (i * 0x9e3779b1u) ^ 0x10203040u);
        const float angle = (static_cast<float>(i) / static_cast<float>(t.floraCount)) * twoPi +
                            (unitRand(rng) - 0.5f) * 0.62f;
        const float radialDist = 2.0f + unitRand(rng) * 10.5f;
        const float ox = std::cos(angle) * radialDist;
        const float oz = std::sin(angle) * radialDist;
        const float scale = t.floraScale * (0.82f + unitRand(rng) * 0.48f);
        const float yawOffset = (unitRand(rng) - 0.5f) * 1.25f;
        const float swayPhase = unitRand(rng) * twoPi;

        const Vec approx = comm.site + basis.east * ox + basis.north * oz + basis.up * (1.4f * scale);
        if (!inFrustum(cam, approx, 2.5f * scale + 16.0f, 92.0f)) continue;

        const auto pt = cachedFloraGround(game, worldIndex, comm, basis.east, basis.north, ox, oz, i, siteCache);
        const Vec root = pt.position;
        const Vec up = pt.normal;
        const float dist = magnitude(root - cam.position);
        if (dist > 92.0f || !inFrustum(cam, root + up * (1.4f * scale), 2.5f * scale, 92.0f)) continue;

        const Vec localEast = unit(windDir - up * dot(windDir, up), basis.east);
        const Vec localNorth = cross(up, localEast);
        const Vec face = unit(localEast * std::cos(yawOffset) + localNorth * std::sin(yawOffset));
        const Vec fanRight = cross(up, face);

        const float gustFreq = 1.85f + (swayPhase / twoPi) * 0.65f;
        const float gust = std::sin(phaseRad(clock, gustFreq, swayPhase)) * (0.12f + 0.24f * windStrength) +
                           std::sin(phaseRad(clock, gustFreq * 1.9f, swayPhase * 2.0f)) * (0.07f * windStrength);
        const Vec sway = localEast * (gust * scale) + face * (0.14f * windStrength * scale);
        const Vec crown = root + up * (1.06f * scale) + sway * 0.45f;
        const int haze = fogAmount(dist);

        if (dist > 34.0f) {
            // Medium LOD: 1 stem triangle + 2 broad fan silhouette triangles.
            const float spread = (1.28f + 0.48f * openBase) * scale * t.crestFlare;
            const Vec stemL = root - fanRight * (0.24f * scale) - up * 0.14f;
            const Vec stemR = root + fanRight * (0.24f * scale) - up * 0.14f;
            drawFacet(target, cam, stemL, stemR, crown, stemColor, shadeColor, light, fog, haze, true);
            const Vec tipTop = crown + up * (1.45f * scale) + sway;
            const Vec wingL = crown - fanRight * spread + up * (0.82f * scale) + sway * 0.8f;
            const Vec wingR = crown + fanRight * spread + up * (0.82f * scale) + sway * 0.8f;
            drawFacet(target, cam, crown, wingL, tipTop, baseFlora, shadeColor, light, fog, haze, true,
                      static_cast<int>(65 * activeBlend));
            drawFacet(target, cam, crown, tipTop, wingR, tipGlow, shadeColor, light, fog, haze, true,
                      static_cast<int>(80 * activeBlend));
            continue;
        }

        // Close LOD: soft ground shadow, sturdy 3-sided tapered trunk, and 3-5 articulated cupped 3D fronds.
        drawShadow(target, cam, root, fanRight, face, up, 0.72f * scale, 0.62f * scale, 26);

        const float stemR = 0.27f * scale;
        const Vec basePos = root - up * 0.20f;
        static constexpr float stemCos[3]{0.95533649f, -0.73359592f, -0.22174057f};
        static constexpr float stemSin[3]{0.29552021f, 0.67958592f, -0.97510613f};
        Vec baseRing[3];
        for (int k = 0; k < 3; ++k) {
            baseRing[k] = basePos + (fanRight * stemCos[k] + face * stemSin[k]) * stemR;
        }
        for (int k = 0; k < 3; ++k) {
            drawFacet(target, cam, baseRing[k], baseRing[(k + 1) % 3], crown,
                      stemColor, shadeColor, light, fog, haze, true, 24);
        }

        const unsigned fronds = t.frondCount;
        const float maxArc = (0.68f + 0.48f * openBase) * t.crestFlare;
        for (unsigned f = 0; f < fronds; ++f) {
            const float frac = fronds > 1 ? (static_cast<float>(f) / static_cast<float>(fronds - 1) - 0.5f) * 2.0f : 0.0f;
            const float centerBoost = 1.0f - 0.28f * std::abs(frac);
            const float theta = frac * maxArc;
            const float flutter = std::sin(phaseRad(clock, 2.8f + static_cast<float>(f) * 0.25f,
                                                    swayPhase + static_cast<float>(f) * 1.1f)) *
                                  (0.06f + 0.14f * windStrength);
            const float frondLen = (1.28f + 0.36f * centerBoost) * scale;
            const float frondWid = (0.31f + 0.10f * openBase) * scale;

            const Vec along = unit(up * (std::cos(theta) * (0.95f - 0.18f * openBase)) +
                                   fanRight * std::sin(theta) +
                                   face * (0.24f * openBase + 0.16f * windStrength + flutter));
            const Vec side = unit(cross(along, face), fanRight);
            const Vec cup = unit(cross(side, along), face);

            const Vec midCenter = crown + along * (frondLen * 0.56f) + sway * 0.55f;
            const Vec midL = midCenter - side * frondWid + cup * (0.14f * scale);
            const Vec midR = midCenter + side * frondWid + cup * (0.14f * scale);
            const Vec tip = crown + along * frondLen + sway * 1.05f - cup * (0.08f * scale);

            const Color frondCol = mix(baseFlora, tipGlow, static_cast<int>(70 + 135 * centerBoost * activeBlend));
            const int glowFloor = static_cast<int>(65 + 75 * activeBlend);
            drawFacet(target, cam, crown, midL, tip, frondCol, shadeColor, light, fog, haze, true, glowFloor);
            drawFacet(target, cam, crown, tip, midR, mix(frondCol, tipGlow, 75), shadeColor, light, fog, haze,
                      true, glowFloor);
        }
    }
}

struct SailwingOrbit {
    float ox, oz, agl;
};

SailwingOrbit sailwingOrbit(std::uint32_t seed, unsigned idx, double clock, float diveBlend, float disturbance)
{
    std::uint32_t rng = hash32(seed ^ (idx * 0x85ebca6bu) ^ 0x55aa1122u);
    const float phase0 = unitRand(rng) * twoPi;
    const float speedMul = 0.78f + unitRand(rng) * 0.44f;
    const float orbitSign = (idx & 1u) == 0 ? 1.0f : -1.0f;
    const float highRadius = 17.0f + unitRand(rng) * 16.0f;
    const float lowRadius = 5.0f + unitRand(rng) * 9.5f;
    const float highAlt = 14.5f + unitRand(rng) * 10.5f;
    const float lowAlt = 2.6f + unitRand(rng) * 4.2f;
    const float figMix = 0.25f + unitRand(rng) * 0.35f;

    const float effectiveDive = diveBlend * (1.0f - disturbance * 0.85f);
    // Keep angular velocity constant so phase stays smooth at arbitrarily large elapsed time.
    const float omega = 0.44f * speedMul * orbitSign;
    const float theta = phaseRad(clock, omega, phase0 + disturbance * 0.45f * orbitSign);

    const float radius = highRadius + (lowRadius - highRadius) * effectiveDive + disturbance * 14.0f;
    const float ox = std::cos(theta) * radius + std::sin(theta * 2.0f) * (radius * figMix * effectiveDive);
    const float oz = std::sin(theta) * (radius * (0.82f + 0.18f * std::cos(phase0)));
    const float bob = std::sin(theta * 2.0f + phase0) * (1.4f - 0.55f * effectiveDive);
    const float agl = std::max(1.8f, highAlt + (lowAlt - highAlt) * effectiveDive + bob + disturbance * 10.0f);
    return {ox, oz, agl};
}

Vec sailwingRelPos(const World& world, const Community& comm, const FrameBasis& basis,
                   SailwingOrbit orbit, float baseRadius, bool avoidPlayer, Vec playerRel)
{
    const Vec up = unit(comm.normal * world.radius + basis.east * orbit.ox + basis.north * orbit.oz);
    Vec pos = up * (baseRadius + orbit.agl);
    if (avoidPlayer) {
        const Vec fromPlayer = pos - playerRel;
        const float d = magnitude(fromPlayer);
        if (d < 7.0f) {
            const float push = smoothstep(7.0f, 0.0f, d);
            const Vec away = unit(fromPlayer - up * dot(fromPlayer, up), basis.east);
            pos = pos + up * (push * 3.8f) + away * (push * 2.4f);
        }
    }
    return pos;
}

[[gnu::noinline]] void drawSailwings(const Survey& game, unsigned worldIndex, const LocalCamera& cam, Vec playerRel,
                                     const Target& target, const Community& comm, const FrameBasis& basis,
                                     float activeBlend, float disturbance, Vec light, Color fog, float commDist)
{
    if (commDist > 235.0f) return;
    const auto& world = game.world(worldIndex);
    const auto& t = comm.traits;
    const Color wingMain{250, 236, 204};
    const Color wingTip = arcColor({246, 128, 48}, {214, 76, 62}, {255, 206, 72}, t.accentShift);
    const Color bodyColor{66, 40, 56};
    const Color shadeColor{42, 28, 44};

    const bool avoidPlayer = game.mode() == Mode::walking && game.planet() == worldIndex && commDist < 55.0f;
    const double clock = game.clock();

    for (unsigned i = 0; i < t.faunaCount; ++i) {
        std::uint32_t rng = hash32(comm.seed ^ (i * 0xc2b2ae35u) ^ 0x31415926u);
        const float scale = t.faunaScale * (0.82f + unitRand(rng) * 0.36f);
        const float flapOffset = unitRand(rng) * twoPi;
        const float span = 1.65f * scale * t.wingAspect;
        const float len = 1.25f * scale;

        const auto curOrbit = sailwingOrbit(comm.seed, i, clock, activeBlend, disturbance);
        // Copper Canyon elevation stays within [-28, +56] m (midpoint +14 m, half-span 42 m), plus <=4.5 m player push.
        const Vec approxPos = sailwingRelPos(world, comm, basis, curOrbit, world.radius + 14.0f,
                                             false, playerRel);
        if (!inFrustum(cam, approxPos, span * 1.4f + 48.0f, 235.0f)) continue;

        // Sample terrain once at the bird's current ground point and evaluate finite differences at that
        // surface radius so off-screen birds pay zero terrain() calls and visible birds pay 1 instead of 3.
        const auto curGround = groundAt(game, worldIndex, comm, basis.east, basis.north, curOrbit.ox, curOrbit.oz);
        Vec pos = curGround.position + curGround.normal * curOrbit.agl;
        bool shifted = false;
        if (avoidPlayer) {
            const Vec fromPlayer = pos - playerRel;
            const float dSq = dot(fromPlayer, fromPlayer);
            if (dSq < 49.0f) {
                const float d = std::sqrt(dSq);
                const float push = smoothstep(7.0f, 0.0f, d);
                const Vec away = unit(fromPlayer - curGround.normal * dot(fromPlayer, curGround.normal), basis.east);
                pos = pos + curGround.normal * (push * 3.8f) + away * (push * 2.4f);
                shifted = true;
            }
        }
        const float dist = magnitude(pos - cam.position);
        if (dist > 230.0f || !inFrustum(cam, pos, span * 1.4f, 230.0f)) continue;

        const float surfaceRadius = magnitude(curGround.position);
        constexpr float dt = 0.08f;
        const Vec prev = sailwingRelPos(world, comm, basis,
                                        sailwingOrbit(comm.seed, i, clock - static_cast<double>(dt), activeBlend, disturbance),
                                        surfaceRadius, avoidPlayer, playerRel);
        const Vec next = sailwingRelPos(world, comm, basis,
                                        sailwingOrbit(comm.seed, i, clock + static_cast<double>(dt), activeBlend, disturbance),
                                        surfaceRadius, avoidPlayer, playerRel);

        const Vec localUp = unit(pos);
        const Vec vel = (next - prev) * (0.5f / dt);
        const Vec acc = (next - pos * 2.0f + prev) * (1.0f / (dt * dt));
        const Vec fwd = unit(vel, basis.east);
        const Vec flatRight = unit(cross(localUp, fwd), basis.east);
        const Vec flatUp = cross(fwd, flatRight);

        const float bank = std::clamp(-dot(acc, flatRight) * 0.095f, -0.78f, 0.78f);
        const Vec right = unit(flatRight * std::cos(bank) + flatUp * std::sin(bank));
        const Vec up = cross(fwd, right);

        // Alternate active wingbeats (when climbing or startled) with graceful gliding.
        const float climb = dot(fwd, localUp);
        const float burst = smoothstep(0.05f, 0.65f, std::sin(phaseRad(clock, 0.85f, flapOffset)));
        const float flapAmp = std::clamp(0.16f + 0.42f * burst + std::max(0.0f, climb) * 0.55f + disturbance * 0.45f,
                                         0.12f, 0.85f);
        const float flapFreq = 5.8f + (flapOffset / twoPi) * 1.2f;
        const float flapPhase = phaseRad(clock, flapFreq, flapOffset);
        const float startleBeat = std::sin(phaseRad(clock, flapFreq * 1.5f, flapOffset * 1.5f)) * (disturbance * 0.24f);
        const float innerLift = std::sin(flapPhase) * flapAmp + startleBeat + 0.14f;
        const float outerLift = std::sin(flapPhase - 0.75f) * flapAmp * 1.30f + startleBeat * 1.2f + 0.06f;

        if (dist > 95.0f) {
            // Far aerial landmark LOD: crisp sweeping V-wing silhouette.
            const float farScale = 1.0f + std::clamp((dist - 95.0f) / 140.0f, 0.0f, 0.9f);
            const float farSpan = span * farScale;
            const float farLen = len * farScale;
            const Vec nose = pos + fwd * (farLen * 0.85f);
            const Vec tail = pos - fwd * (farLen * 0.75f);
            const Vec tipR = pos + right * farSpan - fwd * (farLen * 0.42f) + up * (innerLift * farSpan * 0.55f);
            const Vec tipL = pos - right * farSpan - fwd * (farLen * 0.42f) + up * (innerLift * farSpan * 0.55f);
            const int haze = fogAmount(dist, 0.72f);
            drawFacet(target, cam, nose, tipR, tail, wingTip, shadeColor, light, fog, haze, true, 50);
            drawFacet(target, cam, nose, tail, tipL, wingMain, shadeColor, light, fog, haze, true, 50);
            continue;
        }

        const int haze = fogAmount(dist, 0.88f);
        const Vec nose = pos + fwd * (len * 0.96f);
        const Vec tail = pos - fwd * (len * 0.86f);
        const Vec rootR = pos + right * (0.16f * scale);
        const Vec rootL = pos - right * (0.16f * scale);
        const Vec leadR = rootR + fwd * (0.38f * len);
        const Vec leadL = rootL + fwd * (0.38f * len);
        const Vec trailR = rootR - fwd * (0.34f * len);
        const Vec trailL = rootL - fwd * (0.34f * len);

        if (dist > 36.0f) {
            // Medium LOD: 4 triangles (fuselage spine + left/right swept wings + tail).
            const Vec tipR = pos + right * span - fwd * (0.46f * len) + up * (innerLift * span * 0.65f);
            const Vec tipL = pos - right * span - fwd * (0.46f * len) + up * (innerLift * span * 0.65f);
            const Vec dorsal = pos + up * (0.24f * scale);
            drawFacet(target, cam, nose, dorsal, tail, bodyColor, shadeColor, light, fog, haze, true);
            drawFacet(target, cam, leadR, tipR, trailR, wingMain, shadeColor, light, fog, haze, true);
            drawFacet(target, cam, leadL, trailL, tipL, wingMain, shadeColor, light, fog, haze, true);
            drawFacet(target, cam, tail + fwd * (0.22f * len), tail - fwd * (0.32f * len) + up * (0.20f * scale),
                      pos - fwd * (0.40f * len), wingTip, shadeColor, light, fog, haze, true);
            continue;
        }

        // Close LOD: low-altitude ground shadow + 10 articulated triangles.
        const Vec ground = shifted ? game.surfaceRel(localUp, worldIndex) : curGround.position;
        const float agl = shifted ? dot(pos - ground, localUp) : curOrbit.agl;
        if (agl > 0.4f && agl < 9.5f) {
            const float shadowFade = 1.0f - agl / 9.5f;
            const int keep = std::clamp(static_cast<int>(29.0f - 8.0f * shadowFade), 21, 30);
            drawShadow(target, cam, ground, flatRight, unit(fwd - localUp * dot(fwd, localUp), flatRight),
                       localUp, span * 0.62f, len * 0.55f, keep);
        }

        const Vec dorsal = pos + fwd * (0.12f * len) + up * (0.24f * scale);
        const Vec midR = pos + right * (span * 0.54f) - fwd * (0.10f * len) + up * (innerLift * span * 0.52f);
        const Vec midL = pos - right * (span * 0.54f) - fwd * (0.10f * len) + up * (innerLift * span * 0.52f);
        const Vec tipR = midR + right * (span * 0.46f) - fwd * (0.42f * len) + up * (outerLift * span * 0.44f);
        const Vec tipL = midL - right * (span * 0.46f) - fwd * (0.42f * len) + up * (outerLift * span * 0.44f);
        const Vec tailR = tail - fwd * (0.36f * len) + right * (0.36f * scale) + up * (0.18f * scale);
        const Vec tailL = tail - fwd * (0.36f * len) - right * (0.36f * scale) + up * (0.18f * scale);

        // Streamlined fuselage (4 tris)
        drawFacet(target, cam, nose, rootR, dorsal, bodyColor, shadeColor, light, fog, haze, true);
        drawFacet(target, cam, nose, dorsal, rootL, bodyColor, shadeColor, light, fog, haze, true);
        drawFacet(target, cam, tail, dorsal, rootR, bodyColor, shadeColor, light, fog, haze, true);
        drawFacet(target, cam, tail, rootL, dorsal, bodyColor, shadeColor, light, fog, haze, true);
        // Inner wings (2 tris, ivory-cream)
        drawFacet(target, cam, leadR, midR, trailR, wingMain, shadeColor, light, fog, haze, true, 30);
        drawFacet(target, cam, leadL, trailL, midL, wingMain, shadeColor, light, fog, haze, true, 30);
        // Articulated swept wingtips (2 tris, accent markings)
        drawFacet(target, cam, midR, tipR, trailR, wingTip, shadeColor, light, fog, haze, true, 45);
        drawFacet(target, cam, midL, trailL, tipL, wingTip, shadeColor, light, fog, haze, true, 45);
        // Forked tail fins (2 tris)
        const Vec tailBase = tail + fwd * (0.28f * len);
        drawFacet(target, cam, tailBase, tailR, tail, wingTip, shadeColor, light, fog, haze, true, 30);
        drawFacet(target, cam, tailBase, tail, tailL, wingTip, shadeColor, light, fog, haze, true, 30);
    }
}

// --- Geothermal Ice (geothermalIce): Rim Colonies, Tripod Grazers, Vent Mist ---

[[gnu::noinline]] void drawRimColonies(const Survey& game, unsigned worldIndex, const LocalCamera& cam, const Target& target,
                                       const Community& comm, const FrameBasis& basis,
                                       float activeBlend, Vec light, Color fog, float commDist,
                                       CommunityCache::SiteCache* siteCache)
{
    if (commDist > 152.0f) return;
    const auto& t = comm.traits;
    const Color glowBase = arcColor({44, 248, 224}, {94, 222, 255}, {96, 250, 178}, t.hueShift);
    const Color glowBright = mix(glowBase, {236, 255, 252}, 110);
    const Color rimRock{30, 48, 68};
    const Color shadeColor{18, 34, 58};

    const double clock = game.clock();
    const float glowStrength = 0.35f + 0.65f * activeBlend;

    for (unsigned i = 0; i < t.floraCount; ++i) {
        std::uint32_t rng = hash32(comm.seed ^ (i * 0x9e3779b1u) ^ 0x2468ace0u);
        const float angle = (static_cast<float>(i) / static_cast<float>(t.floraCount)) * twoPi +
                            (unitRand(rng) - 0.5f) * 0.38f;
        const float radialDist = 2.0f + unitRand(rng) * 8.5f;
        const float ox = std::cos(angle) * radialDist;
        const float oz = std::sin(angle) * radialDist;
        const float scale = t.floraScale * (0.76f + unitRand(rng) * 0.46f);
        const float pulseOffset = unitRand(rng) * twoPi;

        const Vec approx = comm.site + basis.east * ox + basis.north * oz + basis.up * (0.7f * scale);
        if (!inFrustum(cam, approx, 1.6f * scale + 6.5f, 140.0f)) continue;

        const auto pt = cachedFloraGround(game, worldIndex, comm, basis.east, basis.north, ox, oz, i, siteCache);
        const Vec root = pt.position;
        const Vec up = pt.normal;
        const float dist = magnitude(root - cam.position);
        if (dist > 140.0f || !inFrustum(cam, root + up * (0.7f * scale), 1.6f * scale, 140.0f)) continue;

        const Vec localEast = unit(basis.east - up * dot(basis.east, up), basis.north);
        const Vec localNorth = cross(up, localEast);
        const float pulse = 0.5f + 0.5f * std::sin(phaseRad(clock, 2.1f, pulseOffset));
        const float brightness = std::clamp(glowStrength * (0.78f + 0.22f * pulse), 0.25f, 1.0f);
        const Color petalColor = mix(glowBase, glowBright, static_cast<int>(brightness * 150.0f));
        const int emissive = static_cast<int>(135.0f + 115.0f * brightness);
        const int haze = fogAmount(dist, 0.80f);

        if (dist > 85.0f) {
            // Far LOD: crisp bioluminescent fissure glint.
            const float r = 0.72f * scale;
            const Vec c0 = root + up * (0.32f * scale);
            drawFacet(target, cam, c0 - localEast * r, c0 + localEast * r, c0 + up * (0.65f * scale),
                      petalColor, shadeColor, light, fog, haze, true, emissive);
            continue;
        }

        if (dist > 32.0f) {
            // Medium LOD: dark basalt base + luminous crown (4 tris).
            const float baseR = 0.92f * scale;
            const float topH = (0.72f + 0.22f * brightness) * scale;
            const Vec b0 = root + localEast * baseR - up * 0.14f;
            const Vec b1 = root + localNorth * baseR - up * 0.14f;
            const Vec b2 = root - localEast * baseR - up * 0.14f;
            const Vec b3 = root - localNorth * baseR - up * 0.14f;
            const Vec crown = root + up * topH;
            drawFacet(target, cam, b0, b1, crown, rimRock, shadeColor, light, fog, haze, true);
            drawFacet(target, cam, b2, b3, crown, rimRock, shadeColor, light, fog, haze, true);
            const Vec gL = root - localEast * (baseR * 0.85f) + up * (topH * 0.85f);
            const Vec gR = root + localEast * (baseR * 0.85f) + up * (topH * 0.85f);
            const Vec gN = root + localNorth * (baseR * 0.85f) + up * (topH * 0.85f);
            drawFacet(target, cam, gL, gR, crown + up * (0.25f * scale), petalColor, shadeColor,
                      light, fog, haze, true, emissive);
            drawFacet(target, cam, gN, gL, crown + up * (0.25f * scale), glowBright, shadeColor,
                      light, fog, haze, true, emissive);
            continue;
        }

        // Close LOD: soft ground shadow + solid dark mineral chimney + 5-7 sculpted glowing petals + core.
        const float outerR = 0.86f * scale;
        const float innerR = 0.44f * scale;
        const float rimH = 0.34f * scale;
        drawShadow(target, cam, root, localEast, localNorth, up, outerR * 0.92f, outerR * 0.92f, 26);

        static constexpr float skirtCos[4]{0.93937271f, -0.34289781f, -0.93937271f, 0.34289781f};
        static constexpr float skirtSin[4]{0.34289781f, 0.93937271f, -0.34289781f, -0.93937271f};
        Vec skirtBase[4], skirtTop[4];
        for (int k = 0; k < 4; ++k) {
            const Vec dir = localEast * skirtCos[k] + localNorth * skirtSin[k];
            skirtBase[k] = root + dir * outerR - up * 0.20f;
            skirtTop[k] = root + dir * innerR + up * rimH;
        }
        for (int k = 0; k < 4; ++k) {
            const int kn = (k + 1) & 3;
            drawFacet(target, cam, skirtBase[k], skirtBase[kn], skirtTop[k],
                      rimRock, shadeColor, light, fog, haze, true);
            drawFacet(target, cam, skirtBase[kn], skirtTop[kn], skirtTop[k],
                      rimRock, shadeColor, light, fog, haze, true);
        }

        const unsigned petals = t.frondCount;
        const float flare = (0.62f + 0.28f * brightness) * t.crestFlare;
        const Vec core = root + up * (rimH + 0.14f * scale);
        const float step = twoPi / static_cast<float>(petals);
        const float stepCos = std::cos(step), stepSin = std::sin(step);
        const float spanAngle = step * 0.84f;
        const float spanCos = std::cos(spanAngle), spanSin = std::sin(spanAngle);
        const float midCos = std::cos(spanAngle * 0.5f), midSin = std::sin(spanAngle * 0.5f);
        float c0 = std::cos(pulseOffset * 0.2f), s0 = std::sin(pulseOffset * 0.2f);
        for (unsigned p = 0; p < petals; ++p) {
            const float c1 = c0 * spanCos - s0 * spanSin;
            const float s1 = s0 * spanCos + c0 * spanSin;
            const float cM = c0 * midCos - s0 * midSin;
            const float sM = s0 * midCos + c0 * midSin;
            const Vec d0 = localEast * c0 + localNorth * s0;
            const Vec d1 = localEast * c1 + localNorth * s1;
            const Vec dM = localEast * cM + localNorth * sM;
            const float nextC0 = c0 * stepCos - s0 * stepSin;
            s0 = s0 * stepCos + c0 * stepSin;
            c0 = nextC0;

            const Vec p0 = root + d0 * innerR + up * (rimH - 0.02f * scale);
            const Vec p1 = root + d1 * innerR + up * (rimH - 0.02f * scale);
            const Vec spine = root + dM * (innerR * 0.52f) + up * (rimH + 0.16f * scale);
            const Vec tip = root + dM * (innerR + 0.42f * flare * scale) +
                            up * (rimH + (0.50f + 0.24f * brightness) * scale);
            const Color cA = (p & 1u) == 0 ? petalColor : mix(petalColor, glowBright, 65);
            const Color cB = mix(cA, glowBright, 95);
            drawFacet(target, cam, p0, spine, tip, cA, shadeColor, light, fog, haze, true, emissive);
            drawFacet(target, cam, spine, p1, tip, cB, shadeColor, light, fog, haze, true, emissive);
        }
        // Luminous inner core disc
        drawFacet(target, cam, core + localEast * (0.34f * scale),
                  core - localEast * (0.20f * scale) + localNorth * (0.30f * scale),
                  core - localEast * (0.20f * scale) - localNorth * (0.30f * scale),
                  glowBright, shadeColor, light, fog, haze, true, 250);
    }
}

[[gnu::noinline]] void drawTripodGrazers(const Survey& game, unsigned worldIndex, const LocalCamera& cam, Vec playerRel,
                                         const Target& target, const Community& comm, const FrameBasis& basis,
                                         float activeBlend, float disturbance, Vec light, Color fog, float commDist)
{
    if (commDist > 174.0f) return;
    const auto& world = game.world(worldIndex);
    const auto& t = comm.traits;
    const Color carapace{228, 238, 246};
    const Color crestColor = arcColor({244, 154, 86}, {64, 234, 214}, {244, 216, 114}, t.accentShift);
    const Color legColor{44, 60, 86};
    const Color bellyColor{32, 46, 68};
    const Color shadeColor{20, 34, 58};

    const bool avoidPlayer = game.mode() == Mode::walking && game.planet() == worldIndex && commDist < 32.0f;
    const double clock = game.clock();

    for (unsigned i = 0; i < t.faunaCount; ++i) {
        std::uint32_t rng = hash32(comm.seed ^ (i * 0x85ebca6bu) ^ 0x77339911u);
        const float baseAngle = (static_cast<float>(i) / static_cast<float>(t.faunaCount)) * twoPi +
                                (unitRand(rng) - 0.5f) * 0.4f;
        const float scale = t.faunaScale * (0.84f + unitRand(rng) * 0.34f);
        const float pace = 0.14f + unitRand(rng) * 0.08f;
        const float outerR = 9.5f + unitRand(rng) * 5.0f;
        const float innerR = 2.8f + unitRand(rng) * 4.2f;
        const float phaseSeed = unitRand(rng) * twoPi;

        const float effectiveInward = activeBlend * (1.0f - disturbance * 0.90f);
        const float orbitDir = (i & 1u) == 0 ? 1.0f : -1.0f;
        const auto samplePos = [&](double sampleTime) {
            const float ang = phaseRad(sampleTime, pace * orbitDir, baseAngle);
            const float r = outerR + (innerR - outerR) * effectiveInward + disturbance * 6.5f +
                            std::sin(phaseRad(sampleTime, 0.5f, phaseSeed)) * 0.8f;
            return Vec{std::cos(ang) * r, 0.0f, std::sin(ang) * r};
        };

        const Vec offset = samplePos(clock);
        // Glacier Basin elevation stays within [-22, +40] m (midpoint +9 m, half-span 31 m), plus <=2.2 m sidestep.
        const Vec approx = comm.site + basis.east * offset.x + basis.north * offset.z +
                           basis.up * (9.0f - comm.elevation + 1.1f * scale);
        if (!inFrustum(cam, approx, 2.2f * scale + 34.0f, 155.0f)) continue;

        const auto curPt = groundAt(game, worldIndex, comm, basis.east, basis.north, offset.x, offset.z);
        Vec up = curPt.normal;
        Vec ground = curPt.position;

        const float preDist = magnitude(ground - cam.position);
        if (preDist > 153.0f || !inFrustum(cam, ground + up * (1.1f * scale), 2.2f * scale + 2.5f, 153.0f)) continue;

        const Vec nextOffset = samplePos(clock + 0.15);
        const Vec deltaOffset = nextOffset - offset;
        Vec moveVec = basis.east * deltaOffset.x + basis.north * deltaOffset.z;
        float moveSpeed = magnitude(moveVec) * (1.0f / 0.15f);
        float waryBlend = 0.0f;

        // Close walking reaction: smoothly pause grazing and sidestep rather than clipping the camera.
        if (avoidPlayer) {
            const Vec fromPlayer = ground - playerRel;
            const Vec horiz = fromPlayer - up * dot(fromPlayer, up);
            const float playerDist = magnitude(horiz);
            if (playerDist < 6.5f) {
                waryBlend = smoothstep(6.5f, 3.8f, playerDist);
                const float push = smoothstep(6.5f, 0.0f, playerDist) * 2.2f;
                const Vec away = unit(horiz, basis.east);
                const Vec sideStep = unit(cross(up, away), basis.north);
                const Vec shifted = ground + (away * 0.65f + sideStep * 0.75f * orbitDir) * push;
                up = unit(shifted);
                ground = game.surfaceRel(up, worldIndex);
                const Vec evadeDir = unit(sideStep * orbitDir + away * 0.35f, basis.east);
                const Vec baseDir = unit(moveVec - up * dot(moveVec, up), evadeDir);
                moveVec = baseDir * (1.0f - waryBlend) + evadeDir * waryBlend;
                moveSpeed = std::max(moveSpeed, 0.9f * waryBlend);
            }
        }

        const float dist = magnitude(ground - cam.position);
        if (dist > 150.0f || !inFrustum(cam, ground + up * (1.1f * scale), 2.2f * scale, 150.0f)) continue;

        const Vec inwardDir = unit(comm.site - ground - up * dot(comm.site - ground, up), basis.east);
        const Vec travelFwd = moveSpeed > 0.12f ? unit(moveVec - up * dot(moveVec, up), inwardDir) : inwardDir;
        const float grazeReady = (activeBlend > 0.55f && disturbance < 0.15f)
            ? smoothstep(0.55f, 0.78f, activeBlend) * (1.0f - waryBlend) : 0.0f;
        const float grazeCycle = 0.5f + 0.5f * std::sin(phaseRad(clock, 1.4f, phaseSeed));
        const float grazeDip = grazeReady * (0.45f + 0.55f * grazeCycle);

        const Vec fwd = unit(travelFwd * (1.0f - grazeReady * 0.7f) + inwardDir * (grazeReady * 0.7f), basis.east);
        const Vec right = unit(cross(up, fwd), basis.north);
        const float hipHeight = (1.06f * t.wingAspect - grazeDip * 0.34f) * scale;
        const Vec bodyCenter = ground + up * hipHeight;
        const int haze = fogAmount(dist, 0.88f);

        if (dist > 92.0f) {
            // Far LOD: small contrasting body silhouette.
            const Vec pTop = bodyCenter + up * (0.55f * scale);
            drawFacet(target, cam, bodyCenter - right * (0.6f * scale), bodyCenter + right * (0.6f * scale),
                      pTop, carapace, shadeColor, light, fog, haze, true);
            continue;
        }

        const float tilt = grazeDip * 0.38f;
        const Vec bodyFwd = unit(fwd * std::cos(tilt) - up * std::sin(tilt));
        const Vec bodyUp = cross(bodyFwd, right);

        const Vec nose = bodyCenter + bodyFwd * (0.68f * scale);
        const Vec rearL = bodyCenter - bodyFwd * (0.46f * scale) - right * (0.52f * scale);
        const Vec rearR = bodyCenter - bodyFwd * (0.46f * scale) + right * (0.52f * scale);
        const Vec top = bodyCenter + bodyUp * (0.50f * scale) + bodyFwd * (0.08f * scale);

        const float invWorldR = 1.0f / world.radius;
        if (dist > 34.0f) {
            // Medium LOD: 3 dome tris + 3 single-segment leg tris (6 tris).
            drawFacet(target, cam, nose, rearR, top, carapace, shadeColor, light, fog, haze, true, 55);
            drawFacet(target, cam, nose, top, rearL, crestColor, shadeColor, light, fog, haze, true, 65);
            drawFacet(target, cam, rearR, rearL, top, carapace, shadeColor, light, fog, haze, true, 55);
            static constexpr float medLegSin[3]{0.14943813f, 0.78158180f, -0.93101993f};
            static constexpr float medLegCos[3]{0.98877108f, -0.62380276f, -0.36496832f};
            const float reach = 0.94f * scale * t.wingAspect;
            const float drop = reach * reach * 0.5f * invWorldR;
            for (int leg = 0; leg < 3; ++leg) {
                const Vec dir = right * medLegSin[leg] + fwd * medLegCos[leg];
                const Vec hip = bodyCenter + dir * (0.34f * scale);
                const Vec foot = ground + dir * reach - up * drop;
                const Vec side = unit(cross(up, dir), right) * (0.11f * scale);
                drawFacet(target, cam, hip + side, hip - side, foot, legColor, shadeColor, light, fog, haze, true);
            }
            continue;
        }

        // Close LOD: soft ground shadow + 6-tri domed body + 3 two-segment articulated legs (12 tris).
        drawShadow(target, cam, ground, right, fwd, up, 0.72f * scale, 0.72f * scale, 26);

        const Vec bot = bodyCenter - bodyUp * (0.24f * scale);
        // Upper domed carapace (3 tris, warm species dorsal accent + bright sunlit dome)
        drawFacet(target, cam, nose, rearR, top, carapace, shadeColor, light, fog, haze, true, 75);
        drawFacet(target, cam, nose, top, rearL, mix(carapace, crestColor, 185), shadeColor, light, fog, haze, true, 85);
        drawFacet(target, cam, rearR, rearL, top, mix(carapace, crestColor, 65), shadeColor, light, fog, haze, true, 70);
        // Lower chassis (3 tris)
        drawFacet(target, cam, nose, bot, rearR, bellyColor, shadeColor, light, fog, haze, true);
        drawFacet(target, cam, nose, rearL, bot, bellyColor, shadeColor, light, fog, haze, true);
        drawFacet(target, cam, rearR, bot, rearL, bellyColor, shadeColor, light, fog, haze, true);

        // Alternating 3-legged tripod gait with constant base frequency and speed-scaled stride.
        const float stridePhase = phaseRad(clock, 2.6f + pace * 4.0f, phaseSeed);
        const float strideAmp = std::clamp((moveSpeed * 0.24f + disturbance * 0.25f) * (1.0f - grazeDip * 0.65f),
                                           0.03f, 0.42f) * scale;
        const float liftScale = (0.30f * (1.0f - grazeDip * 0.55f)) * scale;
        const float legReach = 0.92f * scale * t.wingAspect;
        static constexpr float legSin[3]{0.0f, 0.86602540f, -0.86602540f};
        static constexpr float legCos[3]{1.0f, -0.5f, -0.5f};

        for (int leg = 0; leg < 3; ++leg) {
            const Vec dir = right * legSin[leg] + fwd * legCos[leg];
            const Vec hip = bodyCenter + dir * (0.34f * scale) - bodyUp * (0.04f * scale);

            const float gp = stridePhase + static_cast<float>(leg) * (twoPi / 3.0f);
            const float swing = std::max(0.0f, std::sin(gp));
            const float sweep = std::cos(gp) * strideAmp;

            const Vec footOffset = dir * legReach + fwd * sweep;
            const Vec foot = ground + footOffset + up * (swing * liftScale - dot(footOffset, footOffset) * 0.5f * invWorldR);

            const Vec knee = (hip + foot) * 0.5f + dir * (0.38f * scale * t.wingAspect) +
                             up * ((0.44f + 0.14f * swing) * scale);
            const Vec perp = unit(cross(up, dir), right);

            // Sculpted femur (with thickness along both tangent and vertical so joints never disappear edge-on)
            const Color upperLeg = mix(legColor, crestColor, leg == 0 ? 115 : 55);
            drawFacet(target, cam, hip + up * (0.12f * scale), hip - up * (0.09f * scale), knee,
                      upperLeg, shadeColor, light, fog, haze, true, 40);
            drawFacet(target, cam, hip + perp * (0.11f * scale), hip - perp * (0.11f * scale), knee,
                      upperLeg, shadeColor, light, fog, haze, true, 40);
            // Tapered lower tibia planted firmly on local terrain
            drawFacet(target, cam, knee + perp * (0.095f * scale), knee - perp * (0.095f * scale), foot,
                      legColor, shadeColor, light, fog, haze, true, 25);
            drawFacet(target, cam, knee + dir * (0.085f * scale), knee - dir * (0.085f * scale), foot,
                      legColor, shadeColor, light, fog, haze, true, 25);
        }
    }
}

[[gnu::noinline]] void drawVentMist(const Survey& game, unsigned worldIndex, const LocalCamera& cam, const Target& target,
                                    const Community& comm, const FrameBasis& basis,
                                    float activeBlend, Color fog, float commDist,
                                    CommunityCache::SiteCache* siteCache)
{
    if (commDist > 228.0f) return;
    const float mistStrength = 0.88f - 0.58f * activeBlend;
    const Color steamLight = mix(Color{64, 78, 100}, Color{234, 248, 252},
                                 roundInt(256.0f * std::clamp(cam.daylight, 0.0f, 1.0f)));
    const Color mistTint = mix(fog, steamLight, 155);
    const double clock = game.clock();
    const float distFade = 1.0f - smoothstep(175.0f, 228.0f, commDist);
    if (distFade <= 0.02f) return;

    constexpr int ventCount = 3;
    constexpr int puffsPerVent = 8;
    for (int v = 0; v < ventCount; ++v) {
        std::uint32_t rng = hash32(comm.seed ^ (static_cast<std::uint32_t>(v) * 0x517cc1b7u) ^ 0xabcdef01u);
        const float ox = v == 0 ? 0.0f : (unitRand(rng) - 0.5f) * 9.5f;
        const float oz = v == 0 ? 0.0f : (unitRand(rng) - 0.5f) * 9.5f;
        const float rate = 0.10f + unitRand(rng) * 0.035f;
        const float driftSeed = unitRand(rng) * twoPi;

        const auto ventPt = cachedVentGround(game, worldIndex, comm, basis.east, basis.north, ox, oz,
                                             static_cast<unsigned>(v), siteCache);
        const Vec up = ventPt.normal;
        const Vec ventBase = ventPt.position;
        const float riseHeight = (16.0f + 16.0f * mistStrength) * (v == 0 ? 1.15f : 0.85f);
        const float driftCos = std::cos(driftSeed);

        for (int p = 0; p < puffsPerVent; ++p) {
            const float u = phaseUnit(clock, rate, static_cast<float>(p) / static_cast<float>(puffsPerVent) + driftSeed);
            const float rise = 0.5f + u * riseHeight;
            const float drift = u * (2.4f + 1.8f * mistStrength);
            const Vec puffPos = ventBase + up * rise +
                                basis.east * (drift * driftCos) +
                                basis.north * (std::sin(u * 4.2f + driftSeed) * (0.8f + u * 1.5f));
            const Vec viewPos = cam.toView(puffPos - cam.position);
            if (viewPos.z <= nearPlane + 0.5f || viewPos.z > 230.0f) continue;

            const float envelope = smoothstep(0.0f, 0.16f, u) * (1.0f - smoothstep(0.55f, 1.0f, u));
            const float radius = (1.65f + u * 3.8f) * (0.82f + 0.42f * mistStrength) * (v == 0 ? 1.15f : 0.92f);
            const float alpha = envelope * mistStrength * distFade * (v == 0 ? 0.68f : 0.52f);
            target.mistPuff(viewPos, radius, mistTint, alpha);
        }
    }
}
}

void drawCommunities(const Survey& game, const scene::Camera& cam, scene::Color fog,
                     const scene::Target& target, float daylight, scene::CommunityCache* cache)
{
    if (game.activeWorldCount() == 0) return;
    const unsigned worldIndex = game.planet();
    const auto& world = game.world(worldIndex);
    const unsigned count = game.communityCount(worldIndex);
    if (count == 0) return;
    if (cache) cache->beginFrame(world);
    const auto& wt = worldTraits(world.kind);
    const Vec light = game.starLightBody(worldIndex);
    const LocalCamera localCam{
        game.worldToBody(cam.position - world.center, worldIndex),
        game.worldToBody(cam.forward, worldIndex),
        game.worldToBody(cam.side, worldIndex),
        game.worldToBody(cam.up, worldIndex),
        std::clamp(daylight, 0.0f, 1.0f),
    };
    const Vec playerRel = game.worldToBody(game.position() - world.center, worldIndex);

    struct DeferredMist {
        unsigned index;
        float activeBlend;
        float dist;
    };
    std::array<DeferredMist, maxCommunities> mists{};
    unsigned mistCount = 0;

    for (unsigned c = 0; c < count; ++c) {
        const auto& comm = game.community(worldIndex, c);
        const float commDist = magnitude(comm.site - localCam.position);
        if (commDist > 240.0f) continue;

        const float disturbance = game.communityDisturbance(worldIndex, c);
        const Vec commCenter = comm.site + comm.normal * wt.commCenterHeight;
        const float commBound = disturbance > 0.01f ? wt.commBoundDisturbed : wt.commBoundNormal;
        if (!inFrustum(localCam, commCenter, commBound, 240.0f)) continue;

        const FrameBasis basis = siteBasis(comm);
        const float u = game.communityPhase(worldIndex, c);
        const float activeBlend = smoothstep(0.26f, 0.46f, u) * (1.0f - smoothstep(0.78f, 0.96f, u));
        auto* siteCache = (cache && c < maxCommunities) ? &cache->sites[c] : nullptr;

        switch (world.kind) {
        case WorldKind::canyonRocky: {
            const float windStrength = 0.25f + 0.75f * smoothstep(0.22f, 0.44f, u) *
                                       (1.0f - smoothstep(0.76f, 0.96f, u));
            drawAmberFans(game, worldIndex, localCam, target, comm, basis, activeBlend, windStrength, light, fog,
                          commDist, siteCache);
            drawSailwings(game, worldIndex, localCam, playerRel, target, comm, basis, activeBlend, disturbance, light,
                          fog, commDist);
            break;
        }
        case WorldKind::geothermalIce:
            drawRimColonies(game, worldIndex, localCam, target, comm, basis, activeBlend, light, fog, commDist,
                            siteCache);
            drawTripodGrazers(game, worldIndex, localCam, playerRel, target, comm, basis, activeBlend, disturbance,
                              light, fog, commDist);
            mists[mistCount++] = {c, activeBlend, commDist};
            break;
        case WorldKind::gasGiant:
            break;
        }
    }

    // Draw geothermal ice vent mist after every visible community's opaque colonies and grazers so direct
    // and banded rendering apply the same read-only-depth compositing across overlapping sites.
    for (unsigned m = 0; m < mistCount; ++m) {
        const auto& entry = mists[m];
        const auto& comm = game.community(worldIndex, entry.index);
        auto* siteCache = (cache && entry.index < maxCommunities) ? &cache->sites[entry.index] : nullptr;
        drawVentMist(game, worldIndex, localCam, target, comm, siteBasis(comm), entry.activeBlend, fog, entry.dist,
                     siteCache);
    }
}

void drawCommunities(const Survey& game, const scene::Camera& cam, scene::Color fog,
                     std::uint16_t* pixels, std::uint16_t* depth, float daylight)
{
    drawCommunities(game, cam, fog, Target{pixels, depth}, daylight, nullptr);
}
}
