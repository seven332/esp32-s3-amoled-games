#pragma once

#include <array>
#include <cstddef>
#include <optional>

#include "panel_window.h"

namespace water_ring {

inline constexpr std::array pumpCenters{148, 318};
inline constexpr int pumpCenterY = 401;
inline constexpr int pumpHalfWidth = 52;
inline constexpr int pumpTop = pumpCenterY - 22;
inline constexpr int pumpBottom = pumpCenterY + 25;

constexpr std::optional<std::size_t> pumpAt(int x, int y)
{
    if (x < 0 || x >= screenSize || y < 0 || y >= screenSize) {
        return {};
    }
    return x < screenSize / 2 ? 0 : 1;
}

}
