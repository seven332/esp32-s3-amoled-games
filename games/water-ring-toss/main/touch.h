#pragma once

#include <array>
#include <cstdint>
#include <optional>

#include "panel_window.h"
#include "touch-hold.h"

namespace water_ring {

struct TouchPoint {
    int x;
    int y;
};

// Called only after successful I2C read and acknowledgement.
class TouchInput {
public:
    using Report = std::array<std::uint8_t, 15>;

    std::optional<TouchPoint> read(const Report& report, std::int64_t timeUs)
    {
        if (report[6] != 0xab) {
            return {};
        }
        const int event = report[0] & 0x0f;
        if ((report[5] & 0x7f) == 0 || event == 0) {
            hold_.update(false, timeUs);
            return {};
        }
        if (event != 0x06) {
            return {};
        }

        const int x = (report[1] << 4) | (report[3] >> 4);
        const int y = (report[2] << 4) | (report[3] & 0x0f);
        if (x >= screenSize || y >= screenSize || !hold_.update(true, timeUs)) {
            return {};
        }
        // Display rotation zero. No BSP or other layer remaps these raw coordinates.
        return TouchPoint{screenSize - 1 - x, screenSize - 1 - y};
    }

private:
    waveshare_amoled::TouchHold hold_;
};

}
