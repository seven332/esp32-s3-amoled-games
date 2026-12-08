#pragma once

#include <array>
#include <cstdint>
#include <optional>

#include "touch-hold.h"

namespace signal_vault {

inline constexpr int screenSize = 466;
inline constexpr int actionTop = 388;

struct Contact {
    bool down;
    int x;
    int y;
};

using TouchReport = std::array<std::uint8_t, 15>;
std::optional<Contact> decodeTouch(const TouchReport& report);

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
