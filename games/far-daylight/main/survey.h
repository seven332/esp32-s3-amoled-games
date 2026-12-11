#pragma once
#include <array>
#include <cstdint>

namespace far_daylight {
enum class Phase { orbit, entry, flight, landed, ascent };

struct World {
    const char* name;
    const char* habitat;
    const char* behavior;
    float siteX;
    float siteZ;
};
inline constexpr std::array<World, 2> worlds{{
    {"Copper Canyon", "Amber fans / sailwings", "Sailwings feeding", 18.0f, 120.0f},
    {"Glacier Basin", "Rim colonies / tripod grazers", "Grazers at the vent", -20.0f, 115.0f},
}};

class Survey {
public:
    explicit Survey(std::uint8_t discoveries = 0);
    void step(float seconds, bool thrust, float steering);
    void action(bool right);
    bool canLand() const;
    bool canDescend() const { return phase_ == Phase::orbit && approach_ >= 1; }
    float approach() const { return approach_; }
    bool habitatActive() const;
    unsigned records() const;
    std::uint8_t discoveries() const { return discoveries_; }
    unsigned planet() const { return planet_; }
    Phase phase() const { return phase_; }
    const World& world() const { return worlds[planet_]; }
    float x() const { return x_; }
    float z() const { return z_; }
    float heading() const { return heading_; }
    float speed() const { return speed_; }
    float time() const { return time_; }
    float transit() const { return transition_; }
    const char* message() const { return message_; }

private:
    void record(unsigned flag);
    Phase phase_ = Phase::orbit;
    unsigned planet_ = 0;
    std::uint8_t discoveries_;
    float time_ = 0;
    float transition_ = 0;
    float approach_ = 0;
    float x_ = 0;
    float z_ = 0;
    float heading_ = 0;
    float speed_ = 0;
    const char* message_ = "";
};
}
