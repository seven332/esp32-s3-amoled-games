#pragma once

#include <array>
#include <cstdint>
#include <optional>

#include "touch-hold.h"
#include "touch-report.h"

namespace signal_vault {

using waveshare_amoled::screenSize;
inline constexpr int actionTop = 388;

using Contact = waveshare_amoled::TouchContact;
using waveshare_amoled::TouchReport;
using waveshare_amoled::decodeTouch;

struct Motion {
    float move;
    float turn;
};

class Gesture {
public:
    bool update(Contact point, std::int64_t timeUs);
    Motion motion(std::int64_t timeUs) const;

private:
    Contact current_{};
    Contact origin_{};
    waveshare_amoled::TouchHold hold_;
};

struct Vec {
    float x;
    float y;
};

struct RayHit {
    float depth;
    char tile;
    bool side;
};

enum class DoorStatus { unavailable, locked, ready };

class Game {
public:
    void step(Motion input, float seconds);
    void interact();
    RayHit cast(Vec ray) const;
    Vec direction() const;

    Vec position() const { return position_; }
    bool scanned() const { return scan_ >= scanTime; }
    DoorStatus doorStatus() const;
    bool doorOpen() const { return doorOpen_; }
    bool complete() const { return position_.x >= 8.0f; }

private:
    char tileAt(int x, int y) const;
    bool canStand(Vec p) const;

    static constexpr float scanTime = 0.35f;
    Vec position_{2.5f, 6.5f};
    float heading_ = -1.57079633f;
    float scan_ = 0;
    bool doorOpen_ = false;
};

}
