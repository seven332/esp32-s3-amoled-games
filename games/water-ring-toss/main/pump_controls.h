#pragma once

#include <array>
#include <cstddef>
#include <optional>

namespace water_ring {

inline constexpr std::array pumpCenters{148, 318};
inline constexpr int pumpCenterY = 401;
inline constexpr int pumpHalfWidth = 52;
inline constexpr int pumpTop = pumpCenterY - 22;
inline constexpr int pumpBottom = pumpCenterY + 25;

constexpr std::optional<std::size_t> pumpAt(int x, int y)
{
    // Use the lower housing as the tap target, with a gap around the score.
    constexpr int touchTop = 368;
    constexpr int touchBottom = 448;
    constexpr int touchHalfWidth = 73;
    if (y < touchTop || y >= touchBottom) {
        return {};
    }
    for (std::size_t side = 0; side < pumpCenters.size(); ++side) {
        if (x >= pumpCenters[side] - touchHalfWidth && x < pumpCenters[side] + touchHalfWidth) {
            return side;
        }
    }
    return {};
}

}
