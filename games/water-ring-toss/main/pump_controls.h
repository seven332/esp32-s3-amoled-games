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
    if (y < pumpTop || y >= pumpBottom) {
        return {};
    }
    for (std::size_t side = 0; side < pumpCenters.size(); ++side) {
        if (x >= pumpCenters[side] - pumpHalfWidth && x < pumpCenters[side] + pumpHalfWidth) {
            return side;
        }
    }
    return {};
}

}
