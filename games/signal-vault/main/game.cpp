#include "game.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <string_view>

namespace signal_vault {
namespace {

constexpr std::array<std::string_view, 9> map{
    "###########",
    "#.B...#...#",
    "#.....#...#",
    "#.....D...#",
    "#.....#...#",
    "#...#.#...#",
    "#.....#...#",
    "#.....#...#",
    "###########",
};

float axis(int delta)
{
    const float magnitude = std::clamp((std::abs(delta) - 6) / 36.0f, 0.0f, 1.0f);
    return std::copysign(magnitude, static_cast<float>(delta));
}

}

std::optional<Contact> decodeTouch(const TouchReport& report)
{
    if (report[6] != 0xab) {
        return {};
    }
    const int status = report[0] & 0x0f;
    if ((report[5] & 0x7f) == 0 || status == 0) {
        return Contact{false, 0, 0};
    }
    const int x = (report[1] << 4) | (report[3] >> 4);
    const int y = (report[2] << 4) | (report[3] & 15);
    if (status != 6 || x >= screenSize || y >= screenSize) {
        return {};
    }
    return Contact{true, screenSize - 1 - x, screenSize - 1 - y};
}

bool Gesture::update(Contact point, std::int64_t timeUs)
{
    const bool began = hold_.update(point.down, timeUs);
    if (began) {
        origin_ = point;
    }
    current_ = point;
    return began && origin_.y >= actionTop;
}

Motion Gesture::motion(std::int64_t timeUs) const
{
    if (!hold_.active(timeUs) || origin_.y >= actionTop) {
        return {};
    }
    return {axis(origin_.y - current_.y), axis(current_.x - origin_.x)};
}

char Game::tileAt(int x, int y) const
{
    if (y < 0 || y >= static_cast<int>(map.size()) || x < 0 || x >= static_cast<int>(map.front().size())) {
        return '#';
    }
    const char tile = map[y][x];
    return tile == 'D' && doorOpen_ ? '.' : tile;
}

Vec Game::direction() const
{
    return {std::cos(heading_), std::sin(heading_)};
}

RayHit Game::cast(Vec ray) const
{
    int x = static_cast<int>(position_.x);
    int y = static_cast<int>(position_.y);
    const int stepX = ray.x < 0 ? -1 : 1;
    const int stepY = ray.y < 0 ? -1 : 1;
    const float inf = std::numeric_limits<float>::infinity();
    const float deltaX = ray.x == 0 ? inf : std::abs(1.0f / ray.x);
    const float deltaY = ray.y == 0 ? inf : std::abs(1.0f / ray.y);
    float nextX = ray.x == 0 ? inf : (stepX < 0 ? position_.x - x : x + 1 - position_.x) * deltaX;
    float nextY = ray.y == 0 ? inf : (stepY < 0 ? position_.y - y : y + 1 - position_.y) * deltaY;
    for (;;) {
        const bool side = nextY < nextX;
        const float depth = side ? nextY : nextX;
        if (side) {
            nextY += deltaY;
            y += stepY;
        } else {
            nextX += deltaX;
            x += stepX;
        }
        const char tile = tileAt(x, y);
        if (tile != '.') {
            return {depth, tile, side};
        }
    }
}

bool Game::canStand(Vec p) const
{
    constexpr float radius = 0.19f;
    const int left = static_cast<int>(p.x - radius);
    const int right = static_cast<int>(p.x + radius);
    const int top = static_cast<int>(p.y - radius);
    const int bottom = static_cast<int>(p.y + radius);
    return tileAt(left, top) == '.' && tileAt(right, top) == '.' &&
           tileAt(left, bottom) == '.' && tileAt(right, bottom) == '.';
}

void Game::step(Motion input, float seconds)
{
    if (complete()) {
        return;
    }
    seconds = std::clamp(seconds, 0.0f, 0.05f);
    heading_ = std::remainder(heading_ + input.turn * 1.57079633f * seconds, 6.28318531f);
    const auto facing = direction();
    const float travel = input.move * 2.5f * seconds;
    const Vec horizontal{position_.x + facing.x * travel, position_.y};
    if (canStand(horizontal)) {
        position_.x = horizontal.x;
    }
    const Vec vertical{position_.x, position_.y + facing.y * travel};
    if (canStand(vertical)) {
        position_.y = vertical.y;
    }
    if (!scanned()) {
        const auto hit = cast(facing);
        scan_ = hit.tile == 'B' ? scan_ + seconds : 0.0f;
    }
}

DoorStatus Game::doorStatus() const
{
    if (doorOpen_) {
        return DoorStatus::unavailable;
    }
    const auto hit = cast(direction());
    if (hit.tile != 'D' || hit.depth >= 1.45f) {
        return DoorStatus::unavailable;
    }
    return scanned() ? DoorStatus::ready : DoorStatus::locked;
}

void Game::interact()
{
    if (complete()) {
        *this = Game{};
    } else if (doorStatus() == DoorStatus::ready) {
        doorOpen_ = true;
    }
}

}
