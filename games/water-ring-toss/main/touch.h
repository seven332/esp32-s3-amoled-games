#pragma once

#include <array>
#include <cstdint>
#include <optional>

namespace water_ring {

inline constexpr int screenSize = 466;

struct TouchPoint {
    int x;
    int y;
};

// Called only after successful I2C read and acknowledgement.
class TouchInput {
public:
    using Report = std::array<std::uint8_t, 15>;

    std::optional<TouchPoint> read(const Report& report)
    {
        if (report[6] != 0xab) {
            return {};
        }
        const int event = report[0] & 0x0f;
        if ((report[5] & 0x7f) == 0 || event == 0) {
            pressed_ = false;
            return {};
        }
        if (event != 0x06) {
            return {};
        }

        const int x = (report[1] << 4) | (report[3] >> 4);
        const int y = (report[2] << 4) | (report[3] & 0x0f);
        if (pressed_ || x >= screenSize || y >= screenSize) {
            return {};
        }
        pressed_ = true;
        // Display rotation zero. No BSP or other layer remaps these raw coordinates.
        return TouchPoint{screenSize - 1 - x, screenSize - 1 - y};
    }

private:
    bool pressed_ = false;
};

}
