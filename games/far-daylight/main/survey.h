#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>

namespace far_daylight {

struct Vec {
    float x, y, z;
    Vec operator+(Vec b) const { return {x+b.x,y+b.y,z+b.z}; }
    Vec operator-(Vec b) const { return {x-b.x,y-b.y,z-b.z}; }
    Vec operator*(float s) const { return {x*s,y*s,z*s}; }
};

inline float dot(Vec a, Vec b) { return a.x*b.x+a.y*b.y+a.z*b.z; }
inline Vec cross(Vec a, Vec b) { return {a.y*b.z-a.z*b.y,a.z*b.x-a.x*b.z,a.x*b.y-a.y*b.x}; }
inline float magnitude(Vec v) { return std::sqrt(dot(v,v)); }

inline float invSqrt(float x)
{
#if defined(__GNUC__) || defined(__clang__)
    std::uint32_t bits = __builtin_bit_cast(std::uint32_t, x);
    bits = 0x5f375a86u - (bits >> 1);
    float y = __builtin_bit_cast(float, bits);
#else
    std::uint32_t bits;
    std::memcpy(&bits, &x, sizeof(bits));
    bits = 0x5f375a86u - (bits >> 1);
    float y;
    std::memcpy(&y, &bits, sizeof(y));
#endif
    const float halfX = 0.5f * x;
    y = y * (1.5f - halfX * y * y);
    y = y * (1.5f - halfX * y * y);
    return y;
}

inline Vec unit(Vec v, Vec fallback = {0,1,0})
{
    const float lenSq = dot(v, v);
    return lenSq > 1e-8f ? v * invSqrt(lenSq) : fallback;
}

// Right-handed rotation around local +Y (cosSpin = cos(spinAngle), sinSpin = sin(spinAngle)).
inline Vec rotateY(Vec v, float c, float s)
{
    return {v.x * c + v.z * s, v.y, -v.x * s + v.z * c};
}

inline Vec bodyToWorld(Vec v, float cosSpin, float sinSpin)
{
    return rotateY(v, cosSpin, sinSpin);
}

inline Vec worldToBody(Vec v, float cosSpin, float sinSpin)
{
    return {v.x * cosSpin - v.z * sinSpin, v.y, v.x * sinSpin + v.z * cosSpin};
}

inline constexpr float sectorSize = 32768.0f;
inline constexpr float halfSector = 16384.0f;
inline constexpr std::uint64_t defaultUniverseSeed = 0x46a4d9ull;
inline constexpr std::uint32_t currentGenVersion = 3u;

inline constexpr unsigned maxActiveWorlds = 4;
inline constexpr unsigned maxActiveStars = 4;
inline constexpr unsigned maxMoonsPerWorld = 2;
inline constexpr unsigned maxActiveMoons = 8;
inline constexpr unsigned maxDistantStars = 32;
inline constexpr unsigned maxCommunities = 16;
inline constexpr unsigned maxNameLength = 24;
inline constexpr float atmosphere = 90;
inline constexpr float eyeHeight = 1.7f;
inline constexpr float dustRadius = 2400.0f;
inline constexpr float dustCoreRadius = 1900.0f;
inline constexpr float terrainPrepareDistance = 2500.0f;

using BodyId = std::uint64_t;

struct SectorCoord {
    std::int64_t x = 0;
    std::int64_t y = 0;
    std::int64_t z = 0;

    bool operator==(const SectorCoord& b) const { return x == b.x && y == b.y && z == b.z; }
    bool operator!=(const SectorCoord& b) const { return !(*this == b); }
};

struct SectorPos {
    SectorCoord sector{};
    Vec local{};
};

inline void advanceSectorAxis(std::int64_t& sector, float& local, float delta)
{
    if (!std::isfinite(local) || !std::isfinite(delta)) {
        local += delta;
        return;
    }
    double sum = static_cast<double>(local) + static_cast<double>(delta);
    if (sum >= -static_cast<double>(halfSector) && sum < static_cast<double>(halfSector)) {
        local = static_cast<float>(sum);
        if (local >= halfSector) {
            sector = static_cast<std::int64_t>(static_cast<std::uint64_t>(sector) + 1ull);
            local -= sectorSize;
        }
        return;
    }
    const double shifted = std::floor((sum + static_cast<double>(halfSector)) /
                                      static_cast<double>(sectorSize));
    constexpr double maxStep = 9223372036854774784.0; // Largest double strictly below 2^63.
    if (!std::isfinite(shifted) || shifted > maxStep || shifted < -maxStep) {
        local = static_cast<float>(sum);
        return;
    }
    const std::int64_t step = static_cast<std::int64_t>(shifted);
    sector = static_cast<std::int64_t>(static_cast<std::uint64_t>(sector) +
                                       static_cast<std::uint64_t>(step));
    sum -= shifted * static_cast<double>(sectorSize);
    local = static_cast<float>(sum);
    if (local >= halfSector) {
        sector = static_cast<std::int64_t>(static_cast<std::uint64_t>(sector) + 1ull);
        local -= sectorSize;
    } else if (local < -halfSector) {
        sector = static_cast<std::int64_t>(static_cast<std::uint64_t>(sector) - 1ull);
        local += sectorSize;
    }
}

inline SectorPos normalize(SectorPos p)
{
    advanceSectorAxis(p.sector.x, p.local.x, 0.0f);
    advanceSectorAxis(p.sector.y, p.local.y, 0.0f);
    advanceSectorAxis(p.sector.z, p.local.z, 0.0f);
    return p;
}

inline SectorPos advancePos(SectorPos base, Vec delta)
{
    advanceSectorAxis(base.sector.x, base.local.x, delta.x);
    advanceSectorAxis(base.sector.y, base.local.y, delta.y);
    advanceSectorAxis(base.sector.z, base.local.z, delta.z);
    return base;
}

inline float offsetAxis(std::int64_t sa, float la, std::int64_t sb, float lb)
{
    if (sa == sb) return la - lb;
    constexpr std::uint64_t maxDiff = 1000000000ull;
    const std::int64_t ds = (sa >= sb)
        ? static_cast<std::int64_t>(std::min<std::uint64_t>(
              static_cast<std::uint64_t>(sa) - static_cast<std::uint64_t>(sb), maxDiff))
        : -static_cast<std::int64_t>(std::min<std::uint64_t>(
              static_cast<std::uint64_t>(sb) - static_cast<std::uint64_t>(sa), maxDiff));
    return static_cast<float>(static_cast<double>(ds) * static_cast<double>(sectorSize) +
                              (static_cast<double>(la) - static_cast<double>(lb)));
}

inline Vec offset(const SectorPos& a, const SectorPos& b)
{
    return {
        offsetAxis(a.sector.x, a.local.x, b.sector.x, b.local.x),
        offsetAxis(a.sector.y, a.local.y, b.sector.y, b.local.y),
        offsetAxis(a.sector.z, a.local.z, b.sector.z, b.local.z),
    };
}

inline Vec operator-(const SectorPos& a, const SectorPos& b) { return offset(a, b); }
inline SectorPos operator+(const SectorPos& a, Vec delta) { return advancePos(a, delta); }
inline SectorPos operator-(const SectorPos& a, Vec delta) { return advancePos(a, delta * -1.0f); }

inline std::uint64_t splitMix64(std::uint64_t x)
{
    x += 0x9e3779b97f4a7c15ull;
    x = (x ^ (x >> 30)) * 0xbf58476d1ce4e5b9ull;
    x = (x ^ (x >> 27)) * 0x94d049bb133111ebull;
    return x ^ (x >> 31);
}

inline BodyId makeBodyId(SectorCoord coord, std::uint8_t slot)
{
    std::uint64_t h = 0x243f6a8885a308d3ull;
    h = splitMix64(h ^ static_cast<std::uint64_t>(coord.x));
    h = splitMix64(h ^ static_cast<std::uint64_t>(coord.y));
    h = splitMix64(h ^ static_cast<std::uint64_t>(coord.z));
    h = splitMix64(h ^ (static_cast<std::uint64_t>(slot) * 0x9e3779b97f4a7c15ull));
    return h != 0 ? h : 1ull;
}

inline void copyLabel(char (&dst)[maxNameLength], const char* src)
{
    if (!src) {
        dst[0] = '\0';
        return;
    }
    std::size_t i = 0;
    for (; i + 1 < maxNameLength && src[i] != '\0'; ++i) dst[i] = src[i];
    dst[i] = '\0';
}

enum class StarKind : std::uint8_t {
    yellowG = 0,
    redM = 1,
};
inline constexpr unsigned starKindCount = 2;
constexpr unsigned starKindIndex(StarKind kind) { return static_cast<unsigned>(kind); }

enum class WorldKind : std::uint8_t {
    canyonRocky = 0,
    geothermalIce = 1,
    gasGiant = 2,
};
inline constexpr unsigned worldKindCount = 3;
constexpr unsigned worldKindIndex(WorldKind kind) { return static_cast<unsigned>(kind); }
constexpr bool isLandableWorld(WorldKind kind) { return kind != WorldKind::gasGiant; }

enum class MoonKind : std::uint8_t {
    basaltic = 0,
    icy = 1,
};
inline constexpr unsigned moonKindCount = 2;
constexpr unsigned moonKindIndex(MoonKind kind) { return static_cast<unsigned>(kind); }

struct StarSpec {
    const char* name;
    StarKind kind;
    BodyId id;
    SectorPos center;
    float radius;
    float exclusionRadius;
    float rotationRate;
    std::uint32_t seed;
};

struct Star {
    char name[maxNameLength];
    StarKind kind;
    BodyId id;
    SectorPos center;
    float radius;
    float exclusionRadius;
    float rotationRate;
    std::uint32_t seed;
};

struct DistantStar {
    SectorPos center;
    float radius;
    StarKind kind;
};

struct SpeciesTraits {
    float floraScale;
    float faunaScale;
    float wingAspect;
    float crestFlare;
    float cyclePeriod;
    std::uint8_t floraCount;
    std::uint8_t faunaCount;
    std::uint8_t frondCount;
    std::uint8_t hueShift;
    std::uint8_t accentShift;
};

struct Community {
    Vec normal;
    Vec site; // Planet-center-relative displaced position: normal * (radius + elevation).
    float elevation;
    float phase;
    std::uint32_t seed;
    SpeciesTraits traits;
};

struct WorldSpec {
    const char* name;
    const char* star;
    const char* habitat;
    const char* behavior;
    WorldKind kind;
    BodyId id;
    unsigned hostStar;
    SectorPos center;
    float radius;
    std::uint32_t seed;
    float phase;
    Vec habitatNormal;
    float channelBearing;
    SectorCoord homeSector{};
    // Radius-scaled orthogonal orbital basis vectors (|orbitRight| == |orbitForward| == orbitRadius).
    Vec orbitRight{1.0f, 0.0f, 0.0f};
    Vec orbitForward{0.0f, 0.0f, -1.0f};
    float orbitRadius = 0.0f;
    float orbitRate = 0.0f;
    float spinRate = 0.0f;
    bool tidallyLocked = false;
    float exclusionRadius = 0.0f;
    Vec ringNormal{0.0f, 1.0f, 0.0f};
    float ringInnerRadius = 0.0f;
    float ringOuterRadius = 0.0f;
};

struct World {
    char name[maxNameLength];
    char star[maxNameLength];
    const char* habitat;
    const char* behavior;
    WorldKind kind;
    BodyId id;
    unsigned hostStar;
    SectorCoord homeSector;
    SectorPos center;
    Vec orbitRight;
    Vec orbitForward;
    float orbitRadius;
    float orbitRate;
    float spinRate;
    float spinAngle;
    float spinCos;
    float spinSin;
    bool tidallyLocked;
    Vec site; // Planet-body-relative primary habitat site.
    Vec habitatNormal;
    float radius;
    float exclusionRadius;
    Vec ringNormal;
    float ringInnerRadius;
    float ringOuterRadius;
    std::uint32_t seed;
    float phase;
    float channelBearing;
    Vec channelAcross;
    float habitatElevation;
    std::array<Community, maxCommunities> communities;
    unsigned communityCount;
    float invRadiusSq;
    bool terrainPrepared;
};

inline bool hasWorldRings(const World& w)
{
    return w.ringOuterRadius > w.ringInnerRadius && w.ringInnerRadius > w.radius;
}

struct MoonSpec {
    const char* name;
    MoonKind kind;
    BodyId id;
    unsigned parentWorld;
    SectorCoord homeSector{};
    // Radius-scaled orthogonal parent-relative orbital basis (|orbitRight| == |orbitForward| == orbitRadius).
    Vec orbitRight{1.0f, 0.0f, 0.0f};
    Vec orbitForward{0.0f, 0.0f, -1.0f};
    Vec orbitNormal{0.0f, 1.0f, 0.0f};
    float orbitRadius = 0.0f;
    float orbitRate = 0.0f;
    float orbitPhase0 = 0.0f;
    float radius = 40.0f;
    float exclusionRadius = 64.0f;
    std::uint32_t seed = 0;
};

struct Moon {
    char name[maxNameLength];
    MoonKind kind;
    BodyId id;
    BodyId parentWorldId;
    unsigned parentWorld;
    unsigned hostStar;
    SectorCoord homeSector;
    SectorPos center;
    Vec orbitRight;
    Vec orbitForward;
    Vec orbitNormal;
    float orbitRadius;
    float orbitRate;
    float orbitPhase0;
    float spinAngle;
    // Right-handed tidally locked body basis: -bodyRight always faces parent planet center.
    Vec bodyRight;
    Vec bodyUp;
    Vec bodyForward;
    float radius;
    float exclusionRadius;
    float invRadiusSq;
    std::uint32_t seed;
};

struct TerrainSample { float elevation, cover, grain; };
enum class Mode { flying, walking };
struct Controls { bool move; float turn; float pitch; };
struct GroundPose {
    SectorCoord sector{};
    BodyId worldId = 0;
    Vec localOffset{}; // Planet-center-relative offset.
    Vec forward{};
    unsigned world = 0;
};

inline constexpr unsigned maxDiscoveryRecords = 64;
inline constexpr std::uint32_t universeSaveMagic = 0x33554446u; // "FDU3"
inline constexpr std::uint32_t universeSaveVersion = 3u;
inline constexpr std::size_t minUniverseSaveBytes = 92;
inline constexpr std::size_t maxUniverseSaveBytes = minUniverseSaveBytes + maxDiscoveryRecords * 9;
inline constexpr double maxSavedClockSeconds = 1e12;

struct DiscoveryRecord {
    BodyId worldId = 0;
    std::uint8_t flags = 0;
};

struct LandingPose {
    SectorCoord sector{};
    BodyId worldId = 0;
    Vec normal{};
    Vec forward{};
};

struct UniverseSave {
    std::uint64_t universeSeed = defaultUniverseSeed;
    std::uint32_t genVersion = currentGenVersion;
    bool hasLanding = false;
    LandingPose landing{};
    double clockSeconds = 0.0;
    unsigned recordCount = 0;
    std::array<BodyId, maxDiscoveryRecords> recordIds{};
    std::array<std::uint8_t, maxDiscoveryRecords> recordFlags{};
};

std::size_t encodeUniverseSave(const UniverseSave& save, std::uint8_t* out, std::size_t capacity);
bool decodeUniverseSave(const std::uint8_t* data, std::size_t size, UniverseSave& out);

class Survey {
public:
    explicit Survey(std::uint8_t discoveries = 0,
                    std::uint64_t universeSeed = defaultUniverseSeed,
                    std::uint32_t genVersion = currentGenVersion);
    Survey(const StarSpec* stars, unsigned starCount,
           const WorldSpec* worlds, unsigned worldCount,
           SectorPos dustCenter, std::uint32_t dustSeed, std::uint8_t discoveries = 0,
           const MoonSpec* moons = nullptr, unsigned moonCount = 0);
    void step(float seconds, Controls controls);
    bool restore(GroundPose pose);
    void teleport(SectorPos pos, Vec forward = {0, 0, 1});
    GroundPose pose() const;
    LandingPose landingPose() const;
    void exportSave(UniverseSave& out, bool hasLanding, const LandingPose* landing = nullptr) const;
    bool loadSave(const UniverseSave& save);
    float clearance(SectorPos position, unsigned world) const;
    TerrainSample terrain(Vec normal, unsigned world) const;
    float terrainMacroElevation(Vec normal, unsigned world) const;
    float landingGrade(Vec normal, unsigned world) const;
    Vec surfaceRel(Vec direction, unsigned world) const;
    SectorPos surface(Vec direction, unsigned world) const;
    Vec up() const { return cameraUp_; }
    bool inCloud() const;
    bool hasDust() const { return hasDust_; }
    unsigned activeWorldCount() const { return worldCount_; }
    unsigned activeStarCount() const { return starCount_; }
    unsigned activeMoonCount() const { return moonCount_; }
    unsigned distantStarCount() const { return distantStarCount_; }
    DistantStar distantStar(unsigned index) const;
    bool terrainPrepared(unsigned world) const { return worlds_[world].terrainPrepared; }
    void ensureTerrain(unsigned world);
    unsigned prepareTerrainCalls() const { return prepareTerrainCalls_; }
    unsigned communityCount(unsigned world) const { return worlds_[world].communityCount; }
    const Community& community(unsigned world, unsigned index) const { return worlds_[world].communities[index]; }
    unsigned nearestCommunity() const;
    float communityPhase(unsigned world, unsigned index) const;
    bool communityActive(unsigned world, unsigned index) const;
    float communityDisturbance(unsigned world, unsigned index) const;
    bool nearHabitat() const;
    bool habitatActive() const;
    float altitude() const { return worldCount_ > 0 ? clearance(position_, planet_) : 1e6f; }
    float speed() const { return magnitude(velocity_); }
    float time() const { return time_; }
    double clock() const { return clock_; }
    Mode mode() const { return mode_; }
    unsigned planet() const { return planet_; }
    const World& world(unsigned index) const { return worlds_[index]; }
    const World& world() const { return world(planet_); }
    const Star& star(unsigned index) const { return stars_[index]; }
    const Star& hostStar(unsigned worldIndex) const { return stars_[worlds_[worldIndex].hostStar]; }
    const Star& hostStar() const { return hostStar(planet_); }
    const Moon& moon(unsigned index) const { return moons_[index]; }
    Vec moonBodyToWorld(Vec v, unsigned moonIndex) const
    {
        const auto& m = moons_[moonIndex];
        return m.bodyRight * v.x + m.bodyUp * v.y + m.bodyForward * v.z;
    }
    Vec moonWorldToBody(Vec v, unsigned moonIndex) const
    {
        const auto& m = moons_[moonIndex];
        return {dot(v, m.bodyRight), dot(v, m.bodyUp), dot(v, m.bodyForward)};
    }
    Vec moonStarLight(unsigned moonIndex) const;
    float moonClearance(SectorPos position, unsigned moonIndex) const;
    float moonExclusionClearance(SectorPos position, unsigned moonIndex) const;
    unsigned nearestMoon() const;
    bool nearMoonExclusion(unsigned moonIndex) const;
    Vec bodyToWorld(Vec v, unsigned worldIndex) const
    {
        const auto& w = worlds_[worldIndex];
        return far_daylight::bodyToWorld(v, w.spinCos, w.spinSin);
    }
    Vec worldToBody(Vec v, unsigned worldIndex) const
    {
        const auto& w = worlds_[worldIndex];
        return far_daylight::worldToBody(v, w.spinCos, w.spinSin);
    }
    Vec starLight(unsigned worldIndex) const;
    Vec starLightBody(unsigned worldIndex) const;
    float starClearance(SectorPos position, unsigned starIndex) const;
    unsigned nearestStar() const;
    bool nearStarExclusion(unsigned starIndex) const;
    float worldExclusionClearance(SectorPos position, unsigned worldIndex) const;
    bool nearWorldExclusion(unsigned worldIndex) const;
    SectorPos position() const { return position_; }
    SectorCoord sector() const { return position_.sector; }
    std::uint64_t universeSeed() const { return universeSeed_; }
    std::uint32_t genVersion() const { return genVersion_; }
    Vec forward() const { return forward_; }
    SectorPos dust() const { return dust_; }
    std::uint32_t dustSeed() const { return dustSeed_; }
    std::uint8_t discoveries() const;
    unsigned records() const;
    unsigned worldRecords(BodyId id) const;
    unsigned discoveryCount() const { return discoveryCount_; }
    DiscoveryRecord discoveryRecord(unsigned index) const;
    std::uint32_t discoveryRevision() const { return discoveryRevision_; }

private:
    struct DistantStarSlot {
        std::int8_t dx;
        std::int8_t dy;
        std::int8_t dz;
        StarKind kind;
        Vec local;
        float radius;
    };

    void initSystem(const StarSpec* stars, unsigned starCount,
                    const WorldSpec* worlds, unsigned worldCount,
                    SectorPos dustCenter, std::uint32_t dustSeed, bool hasDust,
                    const MoonSpec* moons = nullptr, unsigned moonCount = 0);
    void initStreamingStart();
    void seedLegacyDiscoveries(std::uint8_t mask);
    void upsertDiscovery(BodyId id, std::uint8_t flags, bool bumpRevision);
    void refreshActiveWindow(BodyId forcePinId = 0ull);
    void updateWorldMotion();
    void initWorldMetadata(unsigned index);
    void prepareTerrain(unsigned index);
    void updateCommunities(float dt);
    void record(unsigned flag);
    void orient(Controls controls, float dt);
    void advance(Controls controls, float dt);
    void fly(Controls controls, float dt);
    Vec referenceUp() const;
    void updateCameraUp(float dt);
    Vec radial(SectorPos position, unsigned world) const;

    std::array<World, maxActiveWorlds> worlds_{};
    std::array<Star, maxActiveStars> stars_{};
    std::array<Moon, maxActiveMoons> moons_{};
    std::array<DistantStarSlot, maxDistantStars> distantStars_{};
    std::array<std::array<float, maxCommunities>, maxActiveWorlds> disturbance_{};
    std::array<BodyId, maxDiscoveryRecords> discoveryIds_{};
    std::array<std::uint8_t, maxDiscoveryRecords> discoveryFlags_{};
    unsigned worldCount_ = 0;
    unsigned starCount_ = 0;
    unsigned moonCount_ = 0;
    unsigned distantStarCount_ = 0;
    unsigned discoveryCount_ = 0;
    std::uint32_t discoveryRevision_ = 0;
    std::uint64_t universeSeed_ = defaultUniverseSeed;
    std::uint32_t genVersion_ = currentGenVersion;
    SectorCoord activeSector_{};
    SectorPos position_{};
    Vec velocity_{}, forward_{}, cameraUp_{}, walkNormalBody_{0.0f, 1.0f, 0.0f};
    SectorPos dust_{};
    std::uint32_t dustSeed_ = 0;
    unsigned planet_ = 0;
    unsigned prepareTerrainCalls_ = 0;
    Mode mode_ = Mode::flying;
    bool streaming_ = false;
    bool hasDust_ = false;
    double clock_ = 0.0;
    float time_ = 0.0f;
};
}
