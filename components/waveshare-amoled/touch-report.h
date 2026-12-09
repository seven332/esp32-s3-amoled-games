#pragma once

#include <array>
#include <cstdint>
#include <optional>

namespace waveshare_amoled {

inline constexpr int screenSize = 466;

struct TouchContact {
    bool down;
    int x;
    int y;
};

using TouchReport = std::array<std::uint8_t, 15>;

// Decode only a successfully read and acknowledged report.
inline std::optional<TouchContact> decodeTouch(const TouchReport& report)
{
    if (report[6] != 0xab) {
        return {};
    }
    const int event = report[0] & 0x0f;
    if ((report[5] & 0x7f) == 0 || event == 0) {
        return TouchContact{false, 0, 0};
    }
    const int x = (report[1] << 4) | (report[3] >> 4);
    const int y = (report[2] << 4) | (report[3] & 0x0f);
    if (event != 6 || x >= screenSize || y >= screenSize) {
        return {};
    }
    return TouchContact{true, screenSize - 1 - x, screenSize - 1 - y};
}

}
