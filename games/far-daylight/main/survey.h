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

inline constexpr unsigned worldCount = 2;
inline constexpr unsigned maxCommunities = 16;
inline constexpr float atmosphere = 90;
inline constexpr float eyeHeight = 1.7f;
inline constexpr float dustRadius = 2400.0f;
inline constexpr float dustCoreRadius = 1900.0f;

struct Star {
    const char* name;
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

struct World {
    const char* name;
    const char* star;
    const char* habitat;
    const char* behavior;
    Vec center;
    Vec site;
    Vec habitatNormal;
    float radius;
    std::uint32_t seed;
    float phase;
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
    Vec starLight(unsigned worldIndex) const;
    float starClearance(Vec position, unsigned starIndex) const;
    unsigned nearestStar() const;
    bool nearStarExclusion(unsigned starIndex) const;
    Vec position() const { return position_; }
    Vec forward() const { return forward_; }
    Vec dust() const { return dust_; }
    std::uint8_t discoveries() const { return discoveries_; }
    unsigned records() const { return (discoveries_ >> (planet_*3)) & 7; }

private:
    void prepareTerrain(unsigned index, float bearing);
    void updateCommunities(float dt);
    void record(unsigned flag);
    void orient(Controls controls, float dt);
    void advance(Controls controls, float dt);
    void fly(Controls controls, float dt);
    Vec referenceUp() const;
    void updateCameraUp(float dt);
    Vec radial(Vec position, unsigned world) const;
    std::array<World, worldCount> worlds_;
    std::array<Star, worldCount> stars_;
    std::array<std::array<float, maxCommunities>, worldCount> disturbance_{};
    Vec position_, velocity_{}, forward_, dust_, cameraUp_;
    unsigned planet_ = 0;
    std::uint8_t discoveries_;
    Mode mode_ = Mode::flying;
    float time_ = 0;
};
}
