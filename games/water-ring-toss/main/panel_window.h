#pragma once

#include <algorithm>

namespace water_ring {

inline constexpr int screenSize = 466;

// The CO5300 accepts writes only at even columns and with even pixel widths.
// Expand the exclusive right edge so the full dirty rectangle is covered.
constexpr int firstPanelColumn(int x)
{
    return std::clamp(x, 0, screenSize) & ~1;
}

constexpr int afterLastPanelColumn(int x)
{
    return (std::clamp(x, 0, screenSize) + 1) & ~1;
}

}
