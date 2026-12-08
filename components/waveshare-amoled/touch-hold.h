#pragma once

#include <cstdint>

namespace waveshare_amoled {

inline constexpr std::int64_t touchSilenceUs = 120000;

class TouchHold {
public:
    bool update(bool down, std::int64_t timeUs)
    {
        const bool began = down && !active(timeUs);
        down_ = down;
        lastReport_ = timeUs;
        return began;
    }

    // Silence expires the hold so a later press can recover from a lost release.
    bool active(std::int64_t timeUs) const
    {
        return down_ && timeUs - lastReport_ <= touchSilenceUs;
    }

private:
    std::int64_t lastReport_ = 0;
    bool down_ = false;
};

}
