#pragma once
#define FAR_DAYLIGHT_SURVEY_HEADER 1

#include "geom.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>

namespace far_daylight {

inline constexpr std::uint64_t defaultUniverseSeed = 0x46a4d9ull;
inline constexpr std::uint32_t currentGenVersion = 3u;

inline constexpr unsigned maxActiveWorlds = 4;
inline constexpr unsigned maxActiveStars = 4;
inline constexpr unsigned maxMoonsPerWorld = 2;
inline constexpr unsigned maxActiveMoons = 8;
inline constexpr unsigned maxActiveComets = 4;
inline constexpr unsigned maxActiveBelts = 6;
inline constexpr unsigned maxDistantStars = 32;
inline constexpr unsigned maxDistantNebulae = 6;
inline constexpr unsigned maxCommunities = 16;
inline constexpr unsigned maxNameLength = 24;
inline constexpr float atmosphere = 90;
inline constexpr float eyeHeight = 1.7f;
inline constexpr float dustRadius = 2400.0f;
inline constexpr float dustCoreRadius = 1900.0f;
inline constexpr float terrainPrepareDistance = 2500.0f;

using BodyId = std::uint64_t;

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

enum class BeltKind : std::uint8_t {
    outerOrbit = 0,
    ringEdge = 1,
};
inline constexpr unsigned beltKindCount = 2;
constexpr unsigned beltKindIndex(BeltKind kind) { return static_cast<unsigned>(kind); }

enum class NebulaKind : std::uint8_t {
    darkDust = 0,
    emissionFilament = 1,
    thinShellRemnant = 2,
};
inline constexpr unsigned nebulaKindCount = 3;
constexpr unsigned nebulaKindIndex(NebulaKind kind) { return static_cast<unsigned>(kind); }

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

struct DistantNebula {
    SectorPos center;
    float radius;
    std::uint32_t seed;
    NebulaKind kind;
    std::uint8_t hueShift;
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

struct CometSpec {
    const char* name;
    BodyId id;
    unsigned hostStar;
    SectorCoord homeSector{};
    // Orthonormal orbital plane basis: periDir points from host star to perihelion;
    // orbPerp lies 90 deg ahead in the prograde direction.
    Vec periDir{1.0f, 0.0f, 0.0f};
    Vec orbPerp{0.0f, 0.0f, -1.0f};
    float semiMajor = 6000.0f;
    float eccentricity = 0.38f;
    float orbitRate = 0.0f;
    float meanAnomaly0 = 0.0f;
    float radius = 18.0f;
    float exclusionRadius = 46.0f;
    float tailScale = 1.0f;
    std::uint32_t seed = 0;
};

struct Comet {
    char name[maxNameLength];
    BodyId id;
    unsigned hostStar;
    SectorCoord homeSector;
    SectorPos center;
    Vec periDir;
    Vec orbPerp;
    Vec velocityDir;
    Vec bodyRight;
    Vec bodyUp;
    Vec bodyForward;
    float semiMajor;
    float eccentricity;
    float orbitRate;
    float meanAnomaly0;
    float radius;
    float exclusionRadius;
    float tailScale;
    float activity;
    float speed;
    std::uint32_t seed;
};

struct BeltSpec {
    const char* name;
    BeltKind kind;
    BodyId id;
    unsigned hostStar;
    int parentWorld = -1; // -1 for star-hosted belts; >= 0 for world-hosted ring-edge debris belts.
    SectorCoord homeSector{};
    // Orthonormal belt plane basis: cross(planeRight, planeForward) == planeNormal.
    Vec planeRight{1.0f, 0.0f, 0.0f};
    Vec planeForward{0.0f, 0.0f, -1.0f};
    Vec planeNormal{0.0f, 1.0f, 0.0f};
    float innerRadius = 12600.0f;
    float outerRadius = 13800.0f;
    float halfThickness = 150.0f;
    float cellSize = 44.0f;
    float orbitRate = 0.0f;
    float phase0 = 0.0f;
    float icyFraction = 0.5f;
    float density = 0.55f;
    float clumpStrength = 0.60f;
    std::uint32_t seed = 0;
};

struct Belt {
    char name[maxNameLength];
    BeltKind kind;
    BodyId id;
    BodyId parentWorldId;
    unsigned hostStar;
    int parentWorld;
    SectorCoord homeSector;
    SectorPos center;
    Vec planeRight;
    Vec planeForward;
    Vec planeNormal;
    // Co-moving orthonormal plane basis rotated by wrapAngleRad(clock_, orbitRate, phase0).
    Vec curRight;
    Vec curForward;
    float innerRadius;
    float outerRadius;
    float halfThickness;
    float cellSize;
    float orbitRate;
    float phase0;
    float icyFraction;
    float density;
    float clumpStrength;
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

namespace detail {
bool validClockSeconds(double s);
bool validLandingPose(const LandingPose& pose);
bool validDiscoveryTable(unsigned count, const std::array<BodyId, maxDiscoveryRecords>& ids,
                         const std::array<std::uint8_t, maxDiscoveryRecords>& flags);
}

class Survey {
public:
    explicit Survey(std::uint8_t discoveries = 0,
                    std::uint64_t universeSeed = defaultUniverseSeed,
                    std::uint32_t genVersion = currentGenVersion);
    Survey(const StarSpec* stars, unsigned starCount,
           const WorldSpec* worlds, unsigned worldCount,
           SectorPos dustCenter, std::uint32_t dustSeed, std::uint8_t discoveries = 0,
           const MoonSpec* moons = nullptr, unsigned moonCount = 0,
           const CometSpec* comets = nullptr, unsigned cometCount = 0,
           const BeltSpec* belts = nullptr, unsigned beltCount = 0,
           NebulaKind dustKind = NebulaKind::darkDust,
           float dustRadiusOverride = dustRadius,
           std::uint8_t dustHueShift = 128u);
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
    unsigned activeCometCount() const { return cometCount_; }
    unsigned activeBeltCount() const { return beltCount_; }
    unsigned distantStarCount() const { return distantStarCount_; }
    DistantStar distantStar(unsigned index) const;
    unsigned distantNebulaCount() const { return distantNebulaCount_; }
    DistantNebula distantNebula(unsigned index) const;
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
    const Comet& comet(unsigned index) const { return comets_[index]; }
    Vec cometStarLight(unsigned cometIndex) const;
    float cometExclusionClearance(SectorPos position, unsigned cometIndex) const;
    unsigned nearestComet() const;
    bool nearCometExclusion(unsigned cometIndex) const;
    const Belt& belt(unsigned index) const { return belts_[index]; }
    Vec beltStarLight(unsigned beltIndex) const;
    float beltClearance(SectorPos position, unsigned beltIndex) const;
    unsigned nearestBelt() const;
    bool inBelt() const;
    unsigned activeBeltIndex() const;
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
    NebulaKind dustKind() const { return dustKind_; }
    float nebulaRadius() const { return dustRadius_; }
    std::uint8_t dustHueShift() const { return dustHueShift_; }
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

    struct DistantNebulaSlot {
        std::int8_t dx;
        std::int8_t dy;
        std::int8_t dz;
        NebulaKind kind;
        std::uint8_t hueShift;
        Vec local;
        float radius;
        std::uint32_t seed;
    };

    void initSystem(const StarSpec* stars, unsigned starCount,
                    const WorldSpec* worlds, unsigned worldCount,
                    SectorPos dustCenter, std::uint32_t dustSeed, bool hasDust,
                    const MoonSpec* moons = nullptr, unsigned moonCount = 0,
                    const CometSpec* comets = nullptr, unsigned cometCount = 0,
                    const BeltSpec* belts = nullptr, unsigned beltCount = 0,
                    NebulaKind dustKind = NebulaKind::darkDust,
                    float dustRadiusOverride = dustRadius,
                    std::uint8_t dustHueShift = 128u);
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
    std::array<Comet, maxActiveComets> comets_{};
    std::array<Belt, maxActiveBelts> belts_{};
    std::array<DistantStarSlot, maxDistantStars> distantStars_{};
    std::array<DistantNebulaSlot, maxDistantNebulae> distantNebulae_{};
    std::array<std::array<float, maxCommunities>, maxActiveWorlds> disturbance_{};
    std::array<BodyId, maxDiscoveryRecords> discoveryIds_{};
    std::array<std::uint8_t, maxDiscoveryRecords> discoveryFlags_{};
    unsigned worldCount_ = 0;
    unsigned starCount_ = 0;
    unsigned moonCount_ = 0;
    unsigned cometCount_ = 0;
    unsigned beltCount_ = 0;
    unsigned distantStarCount_ = 0;
    unsigned distantNebulaCount_ = 0;
    unsigned discoveryCount_ = 0;
    std::uint32_t discoveryRevision_ = 0;
    std::uint64_t universeSeed_ = defaultUniverseSeed;
    std::uint32_t genVersion_ = currentGenVersion;
    SectorCoord activeSector_{};
    SectorPos position_{};
    Vec velocity_{}, forward_{}, cameraUp_{}, walkNormalBody_{0.0f, 1.0f, 0.0f};
    SectorPos dust_{};
    std::uint32_t dustSeed_ = 0;
    float dustRadius_ = dustRadius;
    float dustCoreRadius_ = dustCoreRadius;
    NebulaKind dustKind_ = NebulaKind::darkDust;
    std::uint8_t dustHueShift_ = 128u;
    unsigned planet_ = 0;
    unsigned prepareTerrainCalls_ = 0;
    Mode mode_ = Mode::flying;
    bool streaming_ = false;
    bool hasDust_ = false;
    double clock_ = 0.0;
    float time_ = 0.0f;
};
}
