#pragma once

#include <array>
#include <cstdint>

namespace far_daylight {

struct Vec {
    float x, y, z;
    Vec operator+(Vec b) const { return {x+b.x,y+b.y,z+b.z}; }
    Vec operator-(Vec b) const { return {x-b.x,y-b.y,z-b.z}; }
    Vec operator*(float s) const { return {x*s,y*s,z*s}; }
};

float dot(Vec a, Vec b);
Vec cross(Vec a, Vec b);
float magnitude(Vec v);
Vec unit(Vec v, Vec fallback = {0,1,0});

inline constexpr unsigned worldCount = 2;
inline constexpr float atmosphere = 90;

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
};

struct TerrainSample { float elevation, cover, grain; };
enum class Mode { flying, parked, walking };
struct Controls { bool move; float turn; float pitch; };
struct Parking { Vec position, forward; unsigned world; };

class Survey {
public:
    explicit Survey(std::uint8_t discoveries = 0, std::uint32_t seed = 0x46a4d9u);
    void step(float seconds, Controls controls);
    void action(bool right);
    bool restore(Parking parked);
    Parking parking() const { return {ship_,shipForward_,planet_}; }
    float clearance(Vec position, unsigned world) const;
    TerrainSample terrain(Vec normal, unsigned world) const;
    float landingGrade(Vec normal, unsigned world) const;
    Vec surface(Vec direction, unsigned world) const;
    Vec up() const;
    bool inCloud() const;
    bool canBoard() const;
    bool nearHabitat() const;
    bool habitatActive() const;
    bool cruise() const { return cruise_; }
    float altitude() const { return clearance(ship_, planet_); }
    float speed() const { return magnitude(velocity_); }
    float time() const { return time_; }
    float walkDistance() const { return walkDistance_; }
    Mode mode() const { return mode_; }
    unsigned planet() const { return planet_; }
    const World& world(unsigned index) const { return worlds_[index]; }
    const World& world() const { return world(planet_); }
    Vec position() const { return mode_ == Mode::walking ? walker_ : ship_; }
    Vec ship() const { return ship_; }
    Vec forward() const { return forward_; }
    Vec shipForward() const { return shipForward_; }
    Vec dust() const { return dust_; }
    std::uint8_t discoveries() const { return discoveries_; }
    unsigned records() const { return (discoveries_ >> (planet_*3)) & 7; }
    const char* message() const { return message_; }

private:
    void prepareTerrain(unsigned index, float bearing);
    void record(unsigned flag);
    void orient(Controls controls, float dt);
    void fly(Controls controls, float dt);
    Vec radial(Vec position, unsigned world) const;
    std::array<World, worldCount> worlds_;
    Vec ship_, walker_{}, velocity_{}, forward_, shipForward_, dust_;
    unsigned planet_ = 0;
    std::uint8_t discoveries_;
    Mode mode_ = Mode::flying;
    float time_ = 0;
    float walkDistance_ = 0;
    bool cruise_ = false;
    const char* message_ = "";
};
}
