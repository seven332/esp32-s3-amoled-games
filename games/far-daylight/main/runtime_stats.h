#pragma once

#include <cstddef>
#include <cstdint>

namespace far_daylight {

struct PresentStats {
    std::uint32_t frames = 0;
    std::uint64_t totalUs = 0;
    std::uint32_t maxUs = 0;
};

struct MemorySnapshot {
    std::size_t largestFreeDmaInternal = 0;
    std::size_t freeInternal = 0;
    std::size_t minFreeInternal = 0;
    std::size_t freeSpiram = 0;
    std::size_t hwmMain = 0;
    std::size_t hwmRender = 0;
    std::size_t hwmDisplay = 0;
    std::size_t hwmTouch = 0;
};

namespace runtime {

inline constexpr std::int64_t defaultHudBottomIntervalUs = 120000; // ~8.3 Hz for continuous flight ticks

inline std::uint32_t elapsedUs(std::int64_t startUs, std::int64_t endUs)
{
    if (endUs <= startUs) return 0u;
    const std::uint64_t delta =
        static_cast<std::uint64_t>(endUs) - static_cast<std::uint64_t>(startUs);
    return delta > 0xffffffffULL ? 0xffffffffu : static_cast<std::uint32_t>(delta);
}

// Refresh HUD immediately on the first frame or when the top hint/warning line changes;
// throttle bottom-only numeric ticks (distance/speed) so continuous flight keeps QSPI bandwidth
// and Core 0 headroom steady.
inline bool shouldRefreshHud(bool hasDrawnOnce, bool topChanged, bool bottomChanged,
                             std::int64_t nowUs, std::int64_t lastDrawUs,
                             std::int64_t minBottomIntervalUs = defaultHudBottomIntervalUs)
{
    if (!hasDrawnOnce || topChanged) return true;
    if (!bottomChanged) return false;
    if (minBottomIntervalUs <= 0) return true;
    if (nowUs <= lastDrawUs) return false;
    return static_cast<std::uint64_t>(nowUs) - static_cast<std::uint64_t>(lastDrawUs) >=
           static_cast<std::uint64_t>(minBottomIntervalUs);
}

} // namespace runtime
} // namespace far_daylight
