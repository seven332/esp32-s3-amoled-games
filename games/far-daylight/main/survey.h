#pragma once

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

inline constexpr unsigned maxActiveWorlds = 4;
inline constexpr unsigned maxActiveStars = 4;
inline constexpr unsigned maxCommunities = 16;
inline constexpr float atmosphere = 90;
inline constexpr float eyeHeight = 1.7f;
inline constexpr float dustRadius = 2400.0f;
inline constexpr float dustCoreRadius = 1900.0f;

using BodyId = std::uint64_t;

enum class StarKind : std::uint8_t {
    yellowG = 0,
    redM = 1,
};
inline constexpr unsigned starKindCount = 2;
constexpr unsigned starKindIndex(StarKind kind) { return static_cast<unsigned>(kind); }

enum class WorldKind : std::uint8_t {
    canyonRocky = 0,
    geothermalIce = 1,
};
inline constexpr unsigned worldKindCount = 2;
constexpr unsigned worldKindIndex(WorldKind kind) { return static_cast<unsigned>(kind); }

struct StarSpec {
    const char* name;
    StarKind kind;
    BodyId id;
    Vec center;
    float radius;
    float exclusionRadius;
    float rotationRate;
    std::uint32_t seed;
};

struct Star {
    const char* name;
    StarKind kind;
    BodyId id;
    Vec center;
    float radius;
    float exclusionRadius;
    float rotationRate;
    std::uint32_t seed;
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
    Vec site;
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
    Vec center;
    float radius;
    std::uint32_t seed;
    float phase;
    Vec habitatNormal;
    float channelBearing;
};

struct World {
    const char* name;
    const char* star;
    const char* habitat;
    const char* behavior;
    WorldKind kind;
    BodyId id;
    unsigned hostStar;
    Vec center;
    Vec site;
    Vec habitatNormal;
    float radius;
    std::uint32_t seed;
    float phase;
    float channelBearing;
    Vec channelAcross;
    float habitatElevation;
    std::array<Community, maxCommunities> communities;
    unsigned communityCount;
    float invRadiusSq;
};

struct TerrainSample { float elevation, cover, grain; };
enum class Mode { flying, walking };
struct Controls { bool move; float turn; float pitch; };
struct GroundPose { Vec position, forward; unsigned world; };

class Survey {
public:
    explicit Survey(std::uint8_t discoveries = 0, std::uint32_t seed = 0x46a4d9u);
    Survey(const StarSpec* stars, unsigned starCount,
           const WorldSpec* worlds, unsigned worldCount,
           Vec dustCenter, std::uint32_t dustSeed, std::uint8_t discoveries = 0);
    void step(float seconds, Controls controls);
    bool restore(GroundPose pose);
    GroundPose pose() const { return {position_,forward_,planet_}; }
    float clearance(Vec position, unsigned world) const;
    TerrainSample terrain(Vec normal, unsigned world) const;
    float terrainMacroElevation(Vec normal, unsigned world) const;
    float landingGrade(Vec normal, unsigned world) const;
    Vec surface(Vec direction, unsigned world) const;
    Vec up() const { return cameraUp_; }
    bool inCloud() const;
    unsigned activeWorldCount() const { return worldCount_; }
    unsigned activeStarCount() const { return starCount_; }
    unsigned communityCount(unsigned world) const { return worlds_[world].communityCount; }
    const Community& community(unsigned world, unsigned index) const { return worlds_[world].communities[index]; }
    unsigned nearestCommunity() const;
    float communityPhase(unsigned world, unsigned index) const;
    bool communityActive(unsigned world, unsigned index) const;
    float communityDisturbance(unsigned world, unsigned index) const;
    bool nearHabitat() const;
    bool habitatActive() const;
    float altitude() const { return clearance(position_, planet_); }
    float speed() const { return magnitude(velocity_); }
    float time() const { return time_; }
    Mode mode() const { return mode_; }
    unsigned planet() const { return planet_; }
    const World& world(unsigned index) const { return worlds_[index]; }
    const World& world() const { return world(planet_); }
    const Star& star(unsigned index) const { return stars_[index]; }
    const Star& hostStar(unsigned worldIndex) const { return stars_[worlds_[worldIndex].hostStar]; }
    const Star& hostStar() const { return hostStar(planet_); }
    Vec starLight(unsigned worldIndex) const;
    float starClearance(Vec position, unsigned starIndex) const;
    unsigned nearestStar() const;
    bool nearStarExclusion(unsigned starIndex) const;
    Vec position() const { return position_; }
    Vec forward() const { return forward_; }
    Vec dust() const { return dust_; }
    std::uint32_t dustSeed() const { return dustSeed_; }
    std::uint8_t discoveries() const { return discoveries_; }
    unsigned records() const { return planet_ < 2 ? ((discoveries_ >> (planet_*3)) & 7u) : 0u; }

private:
    void initSystem(const StarSpec* stars, unsigned starCount,
                    const WorldSpec* worlds, unsigned worldCount,
                    Vec dustCenter, std::uint32_t dustSeed);
    void prepareTerrain(unsigned index);
    void updateCommunities(float dt);
    void record(unsigned flag);
    void orient(Controls controls, float dt);
    void advance(Controls controls, float dt);
    void fly(Controls controls, float dt);
    Vec referenceUp() const;
    void updateCameraUp(float dt);
    Vec radial(Vec position, unsigned world) const;
    std::array<World, maxActiveWorlds> worlds_{};
    std::array<Star, maxActiveStars> stars_{};
    std::array<std::array<float, maxCommunities>, maxActiveWorlds> disturbance_{};
    unsigned worldCount_ = 0;
    unsigned starCount_ = 0;
    Vec position_{}, velocity_{}, forward_{}, dust_{}, cameraUp_{};
    std::uint32_t dustSeed_ = 0;
    unsigned planet_ = 0;
    std::uint8_t discoveries_;
    Mode mode_ = Mode::flying;
    float time_ = 0;
};
}
