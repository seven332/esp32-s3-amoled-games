#include "celestial_traits.h"
#include "sector.h"
#include <algorithm>
#include <cmath>
#include <cstdio>

namespace far_daylight {
namespace {

constexpr std::uint8_t starSlotBase = 0u;
constexpr std::uint8_t worldSlotBase = 16u;
constexpr std::uint8_t moonSlotBase = 32u;
constexpr std::uint8_t cometSlotBase = 48u;
constexpr std::uint8_t beltSlotBase = 64u;

constexpr std::uint64_t saltCluster = 0x1a2b3c4d5e6f7081ull;
constexpr std::uint64_t saltOccupancy = 0x6a09e667f3bcc908ull;
constexpr std::uint64_t saltPriority = 0xbb67ae8584caa73bull;
constexpr std::uint64_t saltSystem = 0x3c6ef372fe94f82bull;
constexpr std::uint64_t saltNebulaField = 0xa54ff53a5f1d36f1ull;
constexpr std::uint64_t saltNebulaTone = 0x5b8e3d19a47c2f61ull;
constexpr std::uint64_t saltNebulaHue = 0x9c4d7e21b3851a4full;
constexpr std::uint64_t saltDust = 0x510e527fade682d1ull;
constexpr std::uint64_t saltDynamics = 0x9b05688c2b3e6c1full;
constexpr std::uint64_t saltGasGiant = 0x5be0cd19137e2179ull;
constexpr std::uint64_t saltMoons = 0x5d9a1c3f8b4e2711ull;
constexpr std::uint64_t saltComets = 0x6b3e9d4c2a17f805ull;
constexpr std::uint64_t saltBelts = 0x7c4e2a91d5b83f0dull;
constexpr float twoPi = 6.28318530718f;

constexpr const char* starPrefixes[]{
    "Vela", "Kestrel", "Ochre", "Sable", "Lyra", "Cinder",
    "Tarsus", "Halcyon", "Boreal", "Solis", "Nadir", "Carina",
    "Vesper", "Aurelia", "Pyxis", "Caelum", "Draco", "Talis",
    "Orin", "Kova", "Sera", "Argo", "Corvus", "Cygnus",
};
constexpr unsigned starPrefixCount = static_cast<unsigned>(sizeof(starPrefixes) / sizeof(starPrefixes[0]));

float lcgUnit(std::uint32_t& seed)
{
    seed = seed * 1664525u + 1013904223u;
    return (seed >> 8) * (1.0f / 16777216.0f);
}

float nextUnit64(std::uint64_t& state)
{
    state = splitMix64(state);
    return static_cast<float>(state >> 40) * (1.0f / 16777216.0f);
}

std::uint64_t nextBits64(std::uint64_t& state)
{
    state = splitMix64(state);
    return state;
}

std::int64_t wrapAdd(std::int64_t a, std::int64_t b)
{
    return static_cast<std::int64_t>(static_cast<std::uint64_t>(a) + static_cast<std::uint64_t>(b));
}

std::int64_t floorDiv4(std::int64_t v)
{
    return v >= 0 ? (v / 4) : -((-(v + 1)) / 4 + 1);
}

std::uint64_t sectorHash(std::uint64_t universeSeed, std::uint32_t genVersion,
                         SectorCoord coord, std::uint64_t salt)
{
    std::uint64_t h = splitMix64(universeSeed ^ (static_cast<std::uint64_t>(genVersion) << 32) ^ salt);
    h = splitMix64(h ^ static_cast<std::uint64_t>(coord.x));
    h = splitMix64(h ^ static_cast<std::uint64_t>(coord.y));
    h = splitMix64(h ^ static_cast<std::uint64_t>(coord.z));
    return h;
}

float smooth01(float t)
{
    return t * t * (3.0f - 2.0f * t);
}

float coarseField(std::uint64_t universeSeed, std::uint32_t genVersion,
                  SectorCoord coord, std::uint64_t salt)
{
    const std::int64_t bx = floorDiv4(coord.x);
    const std::int64_t by = floorDiv4(coord.y);
    const std::int64_t bz = floorDiv4(coord.z);
    const float fx = smooth01(static_cast<float>(static_cast<std::uint64_t>(coord.x) & 3ull) * 0.25f);
    const float fy = smooth01(static_cast<float>(static_cast<std::uint64_t>(coord.y) & 3ull) * 0.25f);
    const float fz = smooth01(static_cast<float>(static_cast<std::uint64_t>(coord.z) & 3ull) * 0.25f);

    auto corner = [&](int dx, int dy, int dz) {
        const std::uint64_t h = sectorHash(
            universeSeed, genVersion, {wrapAdd(bx, dx), wrapAdd(by, dy), wrapAdd(bz, dz)}, salt);
        return static_cast<float>(h >> 40) * (1.0f / 16777216.0f);
    };

    const float c000 = corner(0, 0, 0), c100 = corner(1, 0, 0);
    const float c010 = corner(0, 1, 0), c110 = corner(1, 1, 0);
    const float c001 = corner(0, 0, 1), c101 = corner(1, 0, 1);
    const float c011 = corner(0, 1, 1), c111 = corner(1, 1, 1);

    const float c00 = c000 + (c100 - c000) * fx;
    const float c10 = c010 + (c110 - c010) * fx;
    const float c01 = c001 + (c101 - c001) * fx;
    const float c11 = c011 + (c111 - c011) * fx;
    const float c0 = c00 + (c10 - c00) * fy;
    const float c1 = c01 + (c11 - c01) * fy;
    return c0 + (c1 - c0) * fz;
}

bool isCuratedOrigin(SectorCoord c) { return c.x == 0 && c.y == 0 && c.z == 0; }
bool isCuratedCompanion(SectorCoord c) { return c.x == 1 && c.y == 0 && c.z == 1; }
bool isCuratedSector(SectorCoord c) { return isCuratedOrigin(c) || isCuratedCompanion(c); }

std::uint64_t candidatePriority(std::uint64_t universeSeed, std::uint32_t genVersion, SectorCoord coord)
{
    if (isCuratedSector(coord)) return UINT64_MAX;
    const float density = coarseField(universeSeed, genVersion, coord, saltCluster);
    const float threshold = 0.16f + 0.22f * density;
    const std::uint64_t occ = sectorHash(universeSeed, genVersion, coord, saltOccupancy);
    const float roll = static_cast<float>(occ >> 40) * (1.0f / 16777216.0f);
    if (roll >= threshold) return 0ull;
    const std::uint64_t prio = sectorHash(universeSeed, genVersion, coord, saltPriority) | 1ull;
    return prio == UINT64_MAX ? (UINT64_MAX - 1ull) : prio;
}

bool beatsNeighbor(std::uint64_t pA, SectorCoord a, std::uint64_t pB, SectorCoord b)
{
    if (pA != pB) return pA > pB;
    if (a.x != b.x) return a.x > b.x;
    if (a.y != b.y) return a.y > b.y;
    return a.z > b.z;
}

bool sectorHostsSystem(std::uint64_t universeSeed, std::uint32_t genVersion, SectorCoord coord)
{
    if (isCuratedSector(coord)) return true;
    const std::uint64_t prio = candidatePriority(universeSeed, genVersion, coord);
    if (prio == 0ull) return false;
    constexpr std::int64_t dirs[6][3]{
        { 1,  0,  0}, {-1,  0,  0},
        { 0,  1,  0}, { 0, -1,  0},
        { 0,  0,  1}, { 0,  0, -1},
    };
    for (const auto& d : dirs) {
        const SectorCoord neighbor{wrapAdd(coord.x, d[0]), wrapAdd(coord.y, d[1]), wrapAdd(coord.z, d[2])};
        const std::uint64_t nPrio = candidatePriority(universeSeed, genVersion, neighbor);
        if (nPrio > 0ull && !beatsNeighbor(prio, coord, nPrio, neighbor)) return false;
    }
    return true;
}

const char* habitatLabel(WorldKind kind)
{
    return worldTraits(kind).habitatLabel;
}

const char* behaviorLabel(WorldKind kind)
{
    return worldTraits(kind).behaviorLabel;
}

void assignWorldDynamics(SectorWorld& w, SectorCoord homeSector, const SectorStar& star,
                         float orbitPeriodSec, float spinPeriodSec, bool tidallyLocked)
{
    w.homeSector = homeSector;
    const Vec rel0 = w.center - star.center;
    w.orbitRadius = magnitude(rel0);
    // Radius-scaled orthogonal orbital basis: orbitRight == rel0 preserves bit-exact t = 0 center,
    // and right-handed +Y orbitForward revolves in the same sense as bodyToWorld(+spinAngle).
    w.orbitRight = rel0;
    const Vec fwdRaw = cross({0.0f, 1.0f, 0.0f}, rel0);
    const float fwdLen = magnitude(fwdRaw);
    w.orbitForward = fwdLen > 1e-3f ? (fwdRaw * (w.orbitRadius / fwdLen)) : Vec{w.orbitRadius, 0.0f, 0.0f};
    w.orbitRate = orbitPeriodSec > 0.0f ? (twoPi / orbitPeriodSec) : 0.0f;
    w.tidallyLocked = tidallyLocked;
    w.spinRate = tidallyLocked ? w.orbitRate : (spinPeriodSec > 0.0f ? (twoPi / spinPeriodSec) : 0.0f);
}

void assignMoonDynamics(SectorMoon& m, SectorCoord homeSector, Vec orbitNormal, Vec initialDir,
                        float orbitRadius, float orbitPeriodSec, float orbitPhase0)
{
    m.homeSector = homeSector;
    Vec n = unit(orbitNormal, {0.0f, 1.0f, 0.0f});
    if (n.y < 0.0f) n = n * -1.0f;
    Vec proj = initialDir - n * dot(initialDir, n);
    if (dot(proj, proj) <= 1e-6f) {
        const Vec fallback = std::abs(n.y) < 0.9f ? Vec{0.0f, 1.0f, 0.0f} : Vec{1.0f, 0.0f, 0.0f};
        proj = cross(n, fallback);
    }
    const Vec uRight = unit(proj, {1.0f, 0.0f, 0.0f});
    // Cross(n, uRight) satisfies cross(uRight, uForward) == n so tidally locked body axes stay right-handed.
    const Vec uForward = unit(cross(n, uRight), {0.0f, 0.0f, -1.0f});
    m.orbitNormal = n;
    m.orbitRight = uRight * orbitRadius;
    m.orbitForward = uForward * orbitRadius;
    m.orbitRadius = orbitRadius;
    m.orbitRate = orbitPeriodSec > 0.0f ? (twoPi / orbitPeriodSec) : 0.0f;
    m.orbitPhase0 = orbitPhase0;
}

Vec tiltNormal(Vec baseNormal, float tiltRad, float azRad)
{
    const Vec n = unit(baseNormal, {0.0f, 1.0f, 0.0f});
    const Vec ref = std::abs(n.y) < 0.9f ? Vec{0.0f, 1.0f, 0.0f} : Vec{1.0f, 0.0f, 0.0f};
    const Vec u = unit(cross(ref, n), {1.0f, 0.0f, 0.0f});
    const Vec v = unit(cross(n, u), {0.0f, 0.0f, 1.0f});
    const float st = std::sin(tiltRad);
    const float ct = std::cos(tiltRad);
    return unit(n * ct + (u * std::cos(azRad) + v * std::sin(azRad)) * st, n);
}

void formatMoonName(char (&out)[maxNameLength], const char* worldName, unsigned moonIndex)
{
    const char suffix = static_cast<char>('a' + moonIndex);
    std::snprintf(out, sizeof(out), "%.22s%c", worldName, suffix);
}

void formatCometName(char (&out)[maxNameLength], const char* starName)
{
    std::snprintf(out, sizeof(out), "C/%.21s", starName);
}

void formatBeltName(char (&out)[maxNameLength], const char* hostName, BeltKind kind)
{
    if (kind == BeltKind::ringEdge) {
        std::snprintf(out, sizeof(out), "%.16s Debris", hostName);
    } else {
        std::snprintf(out, sizeof(out), "%.18s Belt", hostName);
    }
}

void assignBeltPlane(SectorBelt& b, SectorCoord homeSector, Vec planeNormalHint,
                     float orbitPeriodSec, float phase0)
{
    b.homeSector = homeSector;
    auto unitExact = [](Vec v, Vec fb) {
        const float l2 = dot(v, v);
        return l2 > 1e-8f ? (v * (1.0f / std::sqrt(l2))) : fb;
    };
    Vec n = unitExact(planeNormalHint, {0.0f, 1.0f, 0.0f});
    if (n.y < 0.0f) n = n * -1.0f;
    const Vec ref = std::abs(n.y) < 0.9f ? Vec{0.0f, 1.0f, 0.0f} : Vec{1.0f, 0.0f, 0.0f};
    const Vec u = unitExact(cross(ref, n), {1.0f, 0.0f, 0.0f});
    // Cross(n, u) ensures cross(u, v) == n (right-handed orbital plane basis).
    const Vec v = unitExact(cross(n, u), {0.0f, 0.0f, -1.0f});
    b.planeRight = u;
    b.planeForward = v;
    b.planeNormal = n;
    b.orbitRate = orbitPeriodSec > 0.0f ? (twoPi / orbitPeriodSec) : 0.0f;
    b.phase0 = phase0;
}

void assignCometDynamics(SectorComet& c, SectorCoord homeSector, Vec periDir, Vec orbNormalHint,
                         float semiMajor, float eccentricity, float orbitPeriodSec, float meanAnomaly0)
{
    c.homeSector = homeSector;
    const Vec pDir = unit(periDir, {1.0f, 0.0f, 0.0f});
    Vec n = orbNormalHint - pDir * dot(orbNormalHint, pDir);
    if (dot(n, n) <= 1e-6f) {
        const Vec fallback = std::abs(pDir.y) < 0.9f ? Vec{0.0f, 1.0f, 0.0f} : Vec{1.0f, 0.0f, 0.0f};
        n = cross(pDir, fallback);
    }
    n = unit(n, {0.0f, 1.0f, 0.0f});
    // Cross(n, pDir) yields right-handed orbital plane basis with cross(pDir, orbPerp) == n.
    const Vec oPerp = unit(cross(n, pDir), {0.0f, 0.0f, -1.0f});
    c.periDir = pDir;
    c.orbPerp = oPerp;
    c.semiMajor = semiMajor;
    c.eccentricity = std::clamp(eccentricity, 0.0f, 0.72f);
    c.orbitRate = orbitPeriodSec > 0.0f ? (twoPi / orbitPeriodSec) : 0.0f;
    c.meanAnomaly0 = meanAnomaly0;
}

void buildCuratedSector(std::uint64_t universeSeed, SectorCoord coord, SectorData& out)
{
    // Preserve exact baseline starting layout derived from universeSeed (32-bit folded so 32-bit
    // seeds such as 0x46a4d9u and 42u match the prototype LCG sequence verbatim).
    std::uint32_t seed = static_cast<std::uint32_t>(universeSeed ^ (universeSeed >> 32));
    const std::uint32_t world0Seed = seed;
    const float distance = 21000.0f + lcgUnit(seed) * 1600.0f;
    const float side = 19500.0f + lcgUnit(seed) * 1600.0f;
    const std::uint32_t world1Seed = seed;

    float radii[2]{340.0f, 300.0f};
    float bearings[2]{};
    float phases[2]{};
    Vec normals[2]{};
    for (unsigned i = 0; i < 2; ++i) {
        radii[i] += lcgUnit(seed) * 45.0f;
        bearings[i] = (lcgUnit(seed) - 0.5f) * 1.8f;
        phases[i] = lcgUnit(seed);
        normals[i] = unit({(lcgUnit(seed) - 0.5f) * 0.52f, 1.0f, (lcgUnit(seed) - 0.5f) * 0.30f});
    }

    const Vec amberDir = unit({-490.0f, 310.0f, 570.0f});
    const Vec emberDir = unit({520.0f, 310.0f, 360.0f});
    const Vec glacierGlobal{side, 260.0f, distance};

    out.hasSystem = true;
    if (isCuratedOrigin(coord)) {
        out.worldCount = 2;
        copyLabel(out.star.name, "Amber Sun");
        out.star.kind = StarKind::yellowG;
        out.star.id = makeBodyId({0, 0, 0}, starSlotBase);
        out.star.center = normalize({{0, 0, 0}, amberDir * 16000.0f});
        out.star.radius = 1020.0f;
        out.star.exclusionRadius = 1480.0f;
        out.star.rotationRate = 0.045f;
        out.star.seed = world0Seed ^ 0x51a7b3c9u;

        auto& w = out.worlds[0];
        copyLabel(w.name, "Copper Canyon");
        copyLabel(w.star, "Amber Sun");
        w.habitat = habitatLabel(WorldKind::canyonRocky);
        w.behavior = behaviorLabel(WorldKind::canyonRocky);
        w.kind = WorldKind::canyonRocky;
        w.id = makeBodyId({0, 0, 0}, worldSlotBase);
        w.center = {{0, 0, 0}, {0.0f, 0.0f, 0.0f}};
        w.radius = radii[0];
        w.exclusionRadius = 0.0f;
        w.ringNormal = {0.0f, 1.0f, 0.0f};
        w.ringInnerRadius = 0.0f;
        w.ringOuterRadius = 0.0f;
        w.seed = world0Seed;
        w.phase = phases[0];
        w.habitatNormal = normals[0];
        w.channelBearing = bearings[0];
        assignWorldDynamics(w, {0, 0, 0}, out.star, 900.0f, 240.0f, false);

        // Curated ringed gas giant in Amber Sun's outer orbit so all implemented celestial body types
        // are immediately reachable in the starting active window without altering baseline RNG draws.
        auto& g = out.worlds[1];
        copyLabel(g.name, "Saffron Ring");
        copyLabel(g.star, "Amber Sun");
        g.habitat = habitatLabel(WorldKind::gasGiant);
        g.behavior = behaviorLabel(WorldKind::gasGiant);
        g.kind = WorldKind::gasGiant;
        g.id = makeBodyId({0, 0, 0}, static_cast<std::uint8_t>(worldSlotBase + 1u));
        // Negative-Y initial direction tilts the opposite orbital apex above (-1, 0, 1)'s
        // ecliptic plane so Saffron Ring stays > 1.1 km clear of diagonal procedural systems.
        const Vec ringOrbitDir = unit({8.0f, -5.0f, -1.0f});
        g.center = normalize({{0, 0, 0}, amberDir * 16000.0f + ringOrbitDir * 18800.0f});
        g.radius = 470.0f;
        g.exclusionRadius = std::max(g.radius * 1.30f, g.radius + 145.0f);
        g.ringNormal = unit({0.127f, 0.929f, -0.349f});
        g.ringInnerRadius = g.radius * 1.50f;
        g.ringOuterRadius = g.radius * 2.12f;
        g.seed = world0Seed ^ 0x7b39e259u;
        g.phase = 0.37f;
        g.habitatNormal = {0.0f, 1.0f, 0.0f};
        g.channelBearing = 0.0f;
        assignWorldDynamics(g, {0, 0, 0}, out.star, 1140.0f, 180.0f, false);

        // Curated orbiting moons on Copper Canyon (Ash Moon) and Saffron Ring (Ivory Moon),
        // derived via independent hashes so baseline world LCG draws remain bit-identical.
        out.moonCount = 2;
        {
            auto& m = out.moons[0];
            copyLabel(m.name, "Ash Moon");
            m.kind = MoonKind::basaltic;
            m.id = makeBodyId({0, 0, 0}, static_cast<std::uint8_t>(moonSlotBase + 0u));
            m.parentWorldId = w.id;
            m.parentWorldIndex = 0u;
            m.radius = 42.0f;
            m.exclusionRadius = 64.0f;
            m.seed = static_cast<std::uint32_t>(splitMix64(m.id ^ (static_cast<std::uint64_t>(world0Seed) << 32) ^ saltMoons));
            // Orbital plane contains amberDir and dir0 so t=0 sits at 93.5 deg half phase high above
            // Copper Canyon's northern hemisphere while every orbit sweeps through solar transit & lunar eclipse.
            const Vec dir0 = unit({0.78f, 0.56f, 0.28f});
            const Vec orbNorm = unit(cross(amberDir, dir0));
            assignMoonDynamics(m, {0, 0, 0}, orbNorm, dir0, 920.0f, 220.0f, 0.0f);
        }
        {
            auto& m = out.moons[1];
            copyLabel(m.name, "Ivory Moon");
            m.kind = MoonKind::icy;
            m.id = makeBodyId({0, 0, 0}, static_cast<std::uint8_t>(moonSlotBase + maxMoonsPerWorld));
            m.parentWorldId = g.id;
            m.parentWorldIndex = 1u;
            m.radius = 48.0f;
            m.exclusionRadius = 68.0f;
            m.seed = static_cast<std::uint32_t>(splitMix64(m.id ^ (static_cast<std::uint64_t>(g.seed) << 32) ^ saltMoons));
            // Inclined ~6 deg to Saffron Ring's equatorial plane outside ringOuterRadius (996.4 m)
            // so each orbit sweeps through front/back ring occultations and planet shadow.
            const Vec orbNorm = tiltNormal(g.ringNormal, 0.105f, 1.15f);
            const Vec dir0 = unit({-0.62f, 0.18f, 0.76f});
            assignMoonDynamics(m, {0, 0, 0}, orbNorm, dir0, 1240.0f, 190.0f, 0.0f);
        }

        // Curated system-crossing comet in Amber Sun's inner shell (q = 3,952 m, Q = 11,248 m) so
        // comets are immediately reachable in the starting window without altering baseline LCG draws
        // or intruding on startup / baseline benchmark sightlines.
        out.hasComet = true;
        {
            auto& cm = out.comet;
            copyLabel(cm.name, "Opal Comet");
            cm.id = makeBodyId({0, 0, 0}, cometSlotBase);
            cm.radius = 18.0f;
            cm.exclusionRadius = 46.0f;
            cm.tailScale = 1.05f;
            cm.seed = static_cast<std::uint32_t>(
                splitMix64(cm.id ^ (static_cast<std::uint64_t>(world0Seed) << 32) ^ saltComets));
            const Vec cPeri = unit({-0.52f, 0.74f, 0.42f});
            const Vec cPerpWant = unit(cross({0.0f, 1.0f, 0.0f}, cPeri), {1.0f, 0.0f, 0.0f});
            const Vec cOrbNorm = unit(cross(cPeri, cPerpWant), {0.0f, 1.0f, 0.0f});
            assignCometDynamics(cm, {0, 0, 0}, cPeri, cOrbNorm, 7600.0f, 0.48f, 780.0f, 4.712389f);
        }

        out.hasDust = true;
        out.dust.center = normalize({{0, 0, 0}, glacierGlobal * 0.50f + Vec{-600.0f, 900.0f, 0.0f}});
        out.dust.seed = world0Seed ^ 0xa9711627u;
        out.dust.radius = dustRadius;
        out.dust.kind = NebulaKind::darkDust;
        out.dust.hueShift = 128u;
        return;
    }

    out.worldCount = 1;

    copyLabel(out.star.name, "Ember Dwarf");
    out.star.kind = StarKind::redM;
    out.star.id = makeBodyId({1, 0, 1}, starSlotBase);
    out.star.center = normalize({{0, 0, 0}, glacierGlobal + emberDir * 11400.0f});
    out.star.radius = 720.0f;
    out.star.exclusionRadius = 1045.0f;
    out.star.rotationRate = 0.068f;
    out.star.seed = world1Seed ^ 0x9e3779b1u;

    auto& w = out.worlds[0];
    copyLabel(w.name, "Glacier Basin");
    copyLabel(w.star, "Ember Dwarf");
    w.habitat = habitatLabel(WorldKind::geothermalIce);
    w.behavior = behaviorLabel(WorldKind::geothermalIce);
    w.kind = WorldKind::geothermalIce;
    w.id = makeBodyId({1, 0, 1}, worldSlotBase);
    w.center = normalize({{0, 0, 0}, glacierGlobal});
    w.radius = radii[1];
    w.exclusionRadius = 0.0f;
    w.ringNormal = {0.0f, 1.0f, 0.0f};
    w.ringInnerRadius = 0.0f;
    w.ringOuterRadius = 0.0f;
    w.seed = world1Seed;
    w.phase = phases[1];
    w.habitatNormal = normals[1];
    w.channelBearing = bearings[1];
    assignWorldDynamics(w, {1, 0, 1}, out.star, 720.0f, 720.0f, true);
}

void formatStarName(char (&out)[maxNameLength], std::uint64_t& rng)
{
    const unsigned prefix = static_cast<unsigned>(nextBits64(rng) % starPrefixCount);
    const unsigned number = 1u + static_cast<unsigned>(nextBits64(rng) % 9u);
    const char letter = static_cast<char>('A' + static_cast<unsigned>(nextBits64(rng) % 6u));
    std::snprintf(out, sizeof(out), "%s-%u%c", starPrefixes[prefix], number, letter);
}

void formatWorldName(char (&out)[maxNameLength], const char* starName, unsigned index)
{
    const char* roman = (index == 0) ? "I" : "II";
    std::snprintf(out, sizeof(out), "%.20s %s", starName, roman);
}

} // namespace

void generateSectorInto(std::uint64_t universeSeed, std::uint32_t genVersion, SectorCoord coord, SectorData& data)
{
    data = SectorData{};
    if (isCuratedSector(coord)) {
        buildCuratedSector(universeSeed, coord, data);
        return;
    }

    if (sectorHostsSystem(universeSeed, genVersion, coord)) {
        data.hasSystem = true;
        std::uint64_t rng = sectorHash(universeSeed, genVersion, coord, saltSystem);
        const StarKind starKind = nextUnit64(rng) < 0.55f ? StarKind::yellowG : StarKind::redM;
        const auto& sTraits = starTraits(starKind);

        formatStarName(data.star.name, rng);
        data.star.kind = starKind;
        data.star.id = makeBodyId(coord, starSlotBase);
        const Vec starLocal{
            (nextUnit64(rng) * 2.0f - 1.0f) * 1400.0f,
            (nextUnit64(rng) * 2.0f - 1.0f) * 1400.0f,
            (nextUnit64(rng) * 2.0f - 1.0f) * 1400.0f,
        };
        data.star.center = {coord, starLocal};
        data.star.radius = sTraits.procRadiusMin + nextUnit64(rng) * sTraits.procRadiusSpan;
        data.star.exclusionRadius = data.star.radius * 1.45f;
        data.star.rotationRate = sTraits.procRotRateMin + nextUnit64(rng) * sTraits.procRotRateSpan;
        data.star.seed = static_cast<std::uint32_t>(nextBits64(rng));

        data.worldCount = nextUnit64(rng) < 0.35f ? 2u : 1u;
        const float az0 = nextUnit64(rng) * 6.2831853f;
        const float elev0 = (nextUnit64(rng) * 2.0f - 1.0f) * 0.42f;
        const Vec dir0 = unit({std::cos(az0) * std::cos(elev0), std::sin(elev0), std::sin(az0) * std::cos(elev0)});
        const float az1 = az0 + 3.14159265f + (nextUnit64(rng) * 2.0f - 1.0f) * 0.45f;
        const float elev1 = -elev0 * 0.6f + (nextUnit64(rng) * 2.0f - 1.0f) * 0.25f;
        const Vec dir1 = unit({std::cos(az1) * std::cos(elev1), std::sin(elev1), std::sin(az1) * std::cos(elev1)});

        const float maxLandableRadius = std::min(365.0f, data.star.radius * 0.46f);
        for (unsigned wi = 0; wi < data.worldCount; ++wi) {
            auto& w = data.worlds[wi];
            WorldKind kind;
            if (wi == 0) {
                kind = nextUnit64(rng) < sTraits.procRockyChance ? WorldKind::canyonRocky : WorldKind::geothermalIce;
            } else {
                if (nextUnit64(rng) < sTraits.procGasGiantChance) {
                    kind = WorldKind::gasGiant;
                } else {
                    const WorldKind opposite = (data.worlds[0].kind == WorldKind::canyonRocky)
                        ? WorldKind::geothermalIce : WorldKind::canyonRocky;
                    kind = nextUnit64(rng) < 0.70f ? opposite : data.worlds[0].kind;
                }
            }
            const auto& wTraits = worldTraits(kind);
            formatWorldName(w.name, data.star.name, wi);
            copyLabel(w.star, data.star.name);
            w.habitat = habitatLabel(kind);
            w.behavior = behaviorLabel(kind);
            w.kind = kind;
            w.id = makeBodyId(coord, static_cast<std::uint8_t>(worldSlotBase + wi));

            const bool isGasGiant = !wTraits.landable;
            const float orbitDist = (wi == 0)
                ? (10450.0f + nextUnit64(rng) * 100.0f)
                : (isGasGiant ? (13340.0f + nextUnit64(rng) * 60.0f)
                              : (13000.0f + nextUnit64(rng) * 400.0f));
            const Vec orbitDir = (wi == 0) ? dir0 : dir1;
            // Star local <= 1400 and orbitDist + outerMoonExtent <= 14900 keep every full circular orbit,
            // ring system, and moon system strictly inside [-16300, +16300]^3 < halfSector, with >= 308 m
            // all-phase radial clearance between inner world+moon and outer gas-giant+ring+moon shells.
            w.center = normalize({coord, starLocal + orbitDir * orbitDist});
            if (isGasGiant) {
                w.radius = sTraits.procGasGiantRadiusMin + nextUnit64(rng) * sTraits.procGasGiantRadiusSpan;
                w.exclusionRadius = std::max(w.radius * 1.30f, w.radius + 145.0f);
            } else {
                const float baseR = wTraits.baseLandableRadius;
                const float spanR = std::max(0.0f, maxLandableRadius - baseR);
                w.radius = baseR + nextUnit64(rng) * spanR;
                w.exclusionRadius = 0.0f;
            }
            w.seed = static_cast<std::uint32_t>(nextBits64(rng));
            w.phase = nextUnit64(rng);
            w.habitatNormal = unit({(nextUnit64(rng) - 0.5f) * 0.52f, 1.0f, (nextUnit64(rng) - 0.5f) * 0.30f});
            w.channelBearing = (nextUnit64(rng) - 0.5f) * 1.8f;

            if (isGasGiant) {
                std::uint64_t ringRng = splitMix64(w.id ^ (static_cast<std::uint64_t>(w.seed) << 32) ^ saltGasGiant);
                const float tilt = 0.28f + nextUnit64(ringRng) * 0.21f; // ~16..28 deg axial obliquity
                const float az = nextUnit64(ringRng) * twoPi;
                w.ringNormal = unit({std::sin(tilt) * std::cos(az), std::cos(tilt), std::sin(tilt) * std::sin(az)});
                if (nextUnit64(ringRng) < 0.85f) {
                    w.ringInnerRadius = w.radius * (1.46f + nextUnit64(ringRng) * 0.08f);
                    w.ringOuterRadius = w.radius * (2.06f + nextUnit64(ringRng) * 0.08f);
                } else {
                    w.ringInnerRadius = 0.0f;
                    w.ringOuterRadius = 0.0f;
                }
            } else {
                w.ringNormal = {0.0f, 1.0f, 0.0f};
                w.ringInnerRadius = 0.0f;
                w.ringOuterRadius = 0.0f;
            }

            // Derive orbital/rotational cadence from an independent hash so baseline RNG draws stay unchanged.
            std::uint64_t dynRng = splitMix64(w.id ^ (static_cast<std::uint64_t>(w.seed) << 32) ^ saltDynamics);
            const float orbitPeriod = (wi == 0) ? (620.0f + nextUnit64(dynRng) * 280.0f)
                                                : (940.0f + nextUnit64(dynRng) * 300.0f);
            const float spinPeriod = isGasGiant ? (150.0f + nextUnit64(dynRng) * 90.0f)
                                                : (190.0f + nextUnit64(dynRng) * 230.0f);
            assignWorldDynamics(w, coord, data.star, orbitPeriod, spinPeriod,
                                !isGasGiant && sTraits.procLandableTidallyLocked);

            // Generate orbiting moons from an independent hash so world RNG draws stay clean.
            std::uint64_t moonRng = splitMix64(w.id ^ (static_cast<std::uint64_t>(w.seed) << 32) ^ saltMoons);
            unsigned countForWorld = 0u;
            if (isGasGiant) {
                const float roll = nextUnit64(moonRng);
                countForWorld = (roll < 0.40f) ? 2u : (roll < 0.85f ? 1u : 0u);
            } else {
                countForWorld = (nextUnit64(moonRng) < 0.60f) ? 1u : 0u;
            }
            const Vec planetOrbNormal = unit(cross(w.orbitRight, w.orbitForward), {0.0f, 1.0f, 0.0f});
            float prevMoonOrbit = 0.0f;
            for (unsigned mi = 0; mi < countForWorld && data.moonCount < maxMoonsPerSector; ++mi) {
                auto& m = data.moons[data.moonCount++];
                formatMoonName(m.name, w.name, mi);
                if (isGasGiant) {
                    m.kind = (nextUnit64(moonRng) < 0.55f) ? MoonKind::icy : MoonKind::basaltic;
                } else {
                    m.kind = wTraits.defaultMoonKind;
                }
                m.id = makeBodyId(coord, static_cast<std::uint8_t>(moonSlotBase + wi * maxMoonsPerWorld + mi));
                m.parentWorldId = w.id;
                m.parentWorldIndex = wi;
                m.seed = static_cast<std::uint32_t>(nextBits64(moonRng));

                float mRadius = 40.0f;
                float mExcl = 64.0f;
                float mOrbit = 860.0f;
                float mPeriod = 220.0f;
                Vec mOrbNorm = planetOrbNormal;
                if (isGasGiant) {
                    if (mi == 0) {
                        mRadius = 34.0f + nextUnit64(moonRng) * 14.0f;
                        mExcl = std::max(mRadius * 1.30f, mRadius + 20.0f);
                        const float innerBase = (w.ringOuterRadius > w.radius) ? w.ringOuterRadius : (w.radius * 1.75f);
                        mOrbit = innerBase + 130.0f + nextUnit64(moonRng) * 35.0f;
                        mPeriod = 150.0f + nextUnit64(moonRng) * 90.0f;
                        const float inc = 0.035f + nextUnit64(moonRng) * 0.140f; // 2..10 deg to ringNormal
                        mOrbNorm = tiltNormal(w.ringNormal, inc, nextUnit64(moonRng) * twoPi);
                    } else {
                        mRadius = 36.0f + nextUnit64(moonRng) * 16.0f;
                        mExcl = std::max(mRadius * 1.30f, mRadius + 20.0f);
                        mOrbit = prevMoonOrbit + 180.0f + nextUnit64(moonRng) * 40.0f;
                        mPeriod = 240.0f + nextUnit64(moonRng) * 140.0f;
                        const float inc = 0.035f + nextUnit64(moonRng) * 0.175f; // 2..12 deg to ringNormal
                        mOrbNorm = tiltNormal(w.ringNormal, inc, nextUnit64(moonRng) * twoPi);
                    }
                    prevMoonOrbit = mOrbit;
                } else {
                    mRadius = 36.0f + nextUnit64(moonRng) * 20.0f;
                    mExcl = std::max(mRadius * 1.35f, mRadius + 22.0f);
                    mOrbit = 800.0f + nextUnit64(moonRng) * 140.0f;
                    mPeriod = 180.0f + nextUnit64(moonRng) * 140.0f;
                    const bool lowInc = nextUnit64(moonRng) < 0.40f;
                    const float inc = lowInc ? (nextUnit64(moonRng) * 0.070f)
                                             : (0.087f + nextUnit64(moonRng) * 0.192f);
                    mOrbNorm = tiltNormal(planetOrbNormal, inc, nextUnit64(moonRng) * twoPi);
                }
                m.radius = mRadius;
                m.exclusionRadius = mExcl;
                const float initAz = nextUnit64(moonRng) * twoPi;
                const Vec initDir{std::cos(initAz), 0.15f * std::sin(initAz * 2.0f), std::sin(initAz)};
                const float phase0 = nextUnit64(moonRng) * twoPi;
                assignMoonDynamics(m, coord, mOrbNorm, initDir, mOrbit, mPeriod, phase0);
            }
        }

        // Generate an optional deterministic comet from an independent hash so star/world/moon RNG
        // streams stay untouched. Disjoint inner-zone radial shell (q >= 3,690 m outside star corona,
        // Q <= 8,688 m >= 766 m inside world0+moon shells) guarantees all-phase clearance & confinement.
        std::uint64_t cometRng =
            splitMix64(data.star.id ^ (static_cast<std::uint64_t>(data.star.seed) << 32) ^ saltComets);
        if (nextUnit64(cometRng) < 0.55f) {
            data.hasComet = true;
            auto& cm = data.comet;
            formatCometName(cm.name, data.star.name);
            cm.id = makeBodyId(coord, cometSlotBase);
            cm.seed = static_cast<std::uint32_t>(nextBits64(cometRng));
            cm.radius = 14.0f + nextUnit64(cometRng) * 8.0f;
            cm.exclusionRadius = std::max(cm.radius * 2.4f, cm.radius + 28.0f);
            cm.tailScale = 0.85f + nextUnit64(cometRng) * 0.35f;
            const float semiMajor = 6050.0f + nextUnit64(cometRng) * 200.0f;
            const float ecc = 0.35f + nextUnit64(cometRng) * 0.04f;
            const float period = 540.0f + nextUnit64(cometRng) * 300.0f;
            const float m0 = nextUnit64(cometRng) * twoPi;
            const float inc = 0.314f + nextUnit64(cometRng) * 0.908f; // ~18..70 deg inclination
            const float ascNode = nextUnit64(cometRng) * twoPi;
            const Vec orbNorm = tiltNormal({0.0f, 1.0f, 0.0f}, inc, ascNode);
            const Vec refAxis = std::abs(orbNorm.y) < 0.9f ? Vec{0.0f, 1.0f, 0.0f} : Vec{1.0f, 0.0f, 0.0f};
            const Vec u0 = unit(cross(refAxis, orbNorm), {1.0f, 0.0f, 0.0f});
            const Vec v0 = unit(cross(orbNorm, u0), {0.0f, 0.0f, 1.0f});
            const float argPeri = nextUnit64(cometRng) * twoPi;
            const Vec periDir = unit(u0 * std::cos(argPeri) + v0 * std::sin(argPeri), u0);
            assignCometDynamics(cm, coord, periDir, orbNorm, semiMajor, ecc, period, m0);
        }

        // Generate optional deterministic asteroid / debris belts from an independent hash so
        // star/world/moon/comet RNG streams and curated (0,0,0)/(1,0,1) remain untouched.
        std::uint64_t beltRng =
            splitMix64(data.star.id ^ (static_cast<std::uint64_t>(data.star.seed) << 32) ^ saltBelts);
        if (data.worldCount == 1u) {
            // Single-world systems leave [12,250, 14,500] m empty inside homeSector (>= 700 m outside world0+moon).
            if (nextUnit64(beltRng) < 0.78f && data.beltCount < maxBeltsPerSector) {
                auto& b = data.belts[data.beltCount++];
                formatBeltName(b.name, data.star.name, BeltKind::outerOrbit);
                b.kind = BeltKind::outerOrbit;
                b.id = makeBodyId(coord, beltSlotBase);
                b.parentWorldId = 0ull;
                b.parentWorldIndex = -1;
                b.seed = static_cast<std::uint32_t>(nextBits64(beltRng));
                const float rIn = 12450.0f + nextUnit64(beltRng) * 500.0f;
                const float span = 950.0f + nextUnit64(beltRng) * 400.0f;
                b.innerRadius = rIn;
                b.outerRadius = rIn + span;
                b.halfThickness = 130.0f + nextUnit64(beltRng) * 70.0f;
                b.cellSize = 44.0f;
                b.icyFraction = (data.star.kind == StarKind::redM)
                    ? (0.45f + nextUnit64(beltRng) * 0.38f)
                    : (0.28f + nextUnit64(beltRng) * 0.44f);
                b.density = 0.48f + nextUnit64(beltRng) * 0.22f;
                b.clumpStrength = 0.45f + nextUnit64(beltRng) * 0.32f;
                const float period = 1800.0f + nextUnit64(beltRng) * 800.0f;
                const float phase0 = nextUnit64(beltRng) * twoPi;
                const float inc = 0.035f + nextUnit64(beltRng) * 0.210f; // ~2..14 deg
                const float az = nextUnit64(beltRng) * twoPi;
                assignBeltPlane(b, coord, tiltNormal({0.0f, 1.0f, 0.0f}, inc, az), period, phase0);
            }
        } else if (data.worldCount >= 2u) {
            const auto& w1 = data.worlds[1];
            const bool hasRingedOuter =
                (w1.kind == WorldKind::gasGiant && w1.ringOuterRadius > w1.ringInnerRadius && w1.ringInnerRadius > w1.radius);
            if (hasRingedOuter) {
                // Ring-edge debris belt hugs the outer ring edge while staying >= 20 m inside moon0 exclusion.
                if (nextUnit64(beltRng) < 0.85f && data.beltCount < maxBeltsPerSector) {
                    auto& b = data.belts[data.beltCount++];
                    formatBeltName(b.name, w1.name, BeltKind::ringEdge);
                    b.kind = BeltKind::ringEdge;
                    b.id = makeBodyId(coord, static_cast<std::uint8_t>(beltSlotBase + 1u));
                    b.parentWorldId = w1.id;
                    b.parentWorldIndex = 1;
                    b.seed = static_cast<std::uint32_t>(nextBits64(beltRng));
                    b.innerRadius = w1.ringOuterRadius - 18.0f;
                    b.outerRadius = w1.ringOuterRadius + 40.0f;
                    b.halfThickness = 14.0f + nextUnit64(beltRng) * 5.0f;
                    b.cellSize = 14.0f;
                    b.icyFraction = 0.68f + nextUnit64(beltRng) * 0.26f;
                    b.density = 0.54f + nextUnit64(beltRng) * 0.20f;
                    b.clumpStrength = 0.42f + nextUnit64(beltRng) * 0.28f;
                    const float period = 210.0f + nextUnit64(beltRng) * 110.0f;
                    const float phase0 = nextUnit64(beltRng) * twoPi;
                    assignBeltPlane(b, coord, w1.ringNormal, period, phase0);
                }
            } else if (nextUnit64(beltRng) < 0.50f && data.beltCount < maxBeltsPerSector) {
                // Disjoint inner-mid shell [8,880, 9,260] m (>= 192 m outside comet Q, >= 194 m inside world0+moon).
                auto& b = data.belts[data.beltCount++];
                formatBeltName(b.name, data.star.name, BeltKind::outerOrbit);
                b.kind = BeltKind::outerOrbit;
                b.id = makeBodyId(coord, beltSlotBase);
                b.parentWorldId = 0ull;
                b.parentWorldIndex = -1;
                b.seed = static_cast<std::uint32_t>(nextBits64(beltRng));
                b.innerRadius = 8880.0f + nextUnit64(beltRng) * 60.0f;
                b.outerRadius = b.innerRadius + 300.0f + nextUnit64(beltRng) * 20.0f;
                b.halfThickness = 85.0f + nextUnit64(beltRng) * 30.0f;
                b.cellSize = 40.0f;
                b.icyFraction = 0.18f + nextUnit64(beltRng) * 0.37f;
                b.density = 0.50f + nextUnit64(beltRng) * 0.20f;
                b.clumpStrength = 0.45f + nextUnit64(beltRng) * 0.30f;
                const float period = 1400.0f + nextUnit64(beltRng) * 600.0f;
                const float phase0 = nextUnit64(beltRng) * twoPi;
                const float inc = 0.035f + nextUnit64(beltRng) * 0.175f; // ~2..12 deg
                const float az = nextUnit64(beltRng) * twoPi;
                assignBeltPlane(b, coord, tiltNormal({0.0f, 1.0f, 0.0f}, inc, az), period, phase0);
            }
        }
        return;
    }

    // Star-free sectors may host an interstellar nebula inside [-8000, +8000]^3 (>= 4.5 km from any seam).
    const float nebulaDensity = coarseField(universeSeed, genVersion, coord, saltNebulaField);
    const float dustChance = 0.06f + 0.14f * nebulaDensity;
    std::uint64_t drng = sectorHash(universeSeed, genVersion, coord, saltDust);
    if (nextUnit64(drng) < dustChance) {
        data.hasDust = true;
        data.dust.center = {coord, {
            (nextUnit64(drng) * 2.0f - 1.0f) * 8000.0f,
            (nextUnit64(drng) * 2.0f - 1.0f) * 8000.0f,
            (nextUnit64(drng) * 2.0f - 1.0f) * 8000.0f,
        }};
        data.dust.seed = static_cast<std::uint32_t>(nextBits64(drng));
        const float regionTone = coarseField(universeSeed, genVersion, coord, saltNebulaTone);
        const float regionHue = coarseField(universeSeed, genVersion, coord, saltNebulaHue);
        const float localJitter = (nextUnit64(drng) - 0.5f) * 0.14f;
        const float archetypeScore = nebulaDensity * 0.55f + regionTone * 0.45f + localJitter;
        if (archetypeScore < 0.49f) {
            data.dust.kind = NebulaKind::darkDust;
            data.dust.radius = dustRadius;
        } else if (archetypeScore < 0.65f) {
            data.dust.kind = NebulaKind::emissionFilament;
            data.dust.radius = 3000.0f + 800.0f * nebulaDensity;
        } else {
            data.dust.kind = NebulaKind::thinShellRemnant;
            data.dust.radius = 2800.0f + 800.0f * nebulaDensity;
        }
        const float hueVal = std::clamp(regionHue + (nextUnit64(drng) - 0.5f) * 0.10f, 0.0f, 1.0f);
        data.dust.hueShift = static_cast<std::uint8_t>(hueVal * 255.0f + 0.5f);
    }
}

SectorData generateSector(std::uint64_t universeSeed, std::uint32_t genVersion, SectorCoord coord)
{
    SectorData data{};
    generateSectorInto(universeSeed, genVersion, coord, data);
    return data;
}

} // namespace far_daylight
