// SPDX-License-Identifier: GPL-2.0-or-later
#pragma once

#include "touch-hold.h"
#include "touch-report.h"

#include <array>
#include <cstdint>
#include <optional>

namespace doom_runtime {

enum class Mode { game, menu, confirm };
enum class Key {
    up, down, left, right, strafeLeft, strafeRight, run, fire,
    use, map, weapon, menu, select, yes, no, count
};

struct KeyEvent {
    Key key;
    bool down;
};

struct Rect {
    int x;
    int y;
    int width;
    int height;

    bool contains(waveshare_amoled::TouchContact point) const
    {
        return point.x >= x && point.x < x + width &&
               point.y >= y && point.y < y + height;
    }
};

inline constexpr Rect menuButton{104, 50, 64, 32};
inline constexpr Rect mapButton{168, 50, 64, 32};
inline constexpr Rect weaponButton{232, 50, 64, 32};
inline constexpr Rect strafeButton{296, 50, 64, 32};
inline constexpr Rect useButton{112, 382, 110, 36};
inline constexpr Rect fireButton{244, 382, 110, 36};

class Controls {
public:
    void touch(waveshare_amoled::TouchContact contact, std::int64_t timeUs, Mode mode);
    std::optional<KeyEvent> next(std::int64_t now, Mode mode, bool boot);
    bool strafing() const { return strafe_; }

private:
    static constexpr auto keyCount = static_cast<unsigned>(Key::count);
    waveshare_amoled::TouchHold hold_;
    waveshare_amoled::TouchContact origin_{};
    waveshare_amoled::TouchContact point_{};
    std::array<bool, keyCount> pendingTaps_{};
    std::array<std::int64_t, keyCount> tapUntil_{};
    std::array<bool, keyCount> sent_{};
    bool drag_ = false;
    bool touchFire_ = false;
    bool strafe_ = false;
};

}
