#pragma once

#include <array>
#include <cstdint>
#include <optional>

#include "touch-hold.h"
#include "touch-report.h"

namespace water_ring {

struct TouchPoint {
    int x;
    int y;
};

// Called only after successful I2C read and acknowledgement.
class TouchInput {
public:
    using Report = waveshare_amoled::TouchReport;

    std::optional<TouchPoint> read(const Report& report, std::int64_t timeUs)
    {
        if (const auto contact = waveshare_amoled::decodeTouch(report)) {
            if (hold_.update(contact->down, timeUs)) {
                return TouchPoint{contact->x, contact->y};
            }
        }
        return {};
    }

private:
    waveshare_amoled::TouchHold hold_;
};

}
