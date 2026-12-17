#pragma once

#include "touch-hold.h"
#include "touch-report.h"
#include <cstdint>

namespace far_daylight {

struct TouchDragSample {
    waveshare_amoled::TouchContact contact{};
    bool active = false;
    int dx = 0;
    int dy = 0;
    std::int64_t timeUs = 0;

    bool isActive(std::int64_t nowUs) const
    {
        return active && nowUs - timeUs <= waveshare_amoled::touchSilenceUs;
    }
};

// Game-agnostic viewport drag origin tracker shared by Layer 1 touch polling and Layer 3 input mapping.
class TouchDrag {
public:
    TouchDragSample update(waveshare_amoled::TouchContact contact, std::int64_t timeUs, bool insideView)
    {
        if (hold_.update(contact.down, timeUs)) {
            beganInView_ = insideView;
            originX_ = contact.x;
            originY_ = contact.y;
        }
        const bool moving = contact.down && beganInView_;
        return {
            contact,
            moving,
            moving ? contact.x - originX_ : 0,
            moving ? originY_ - contact.y : 0,
            timeUs,
        };
    }

private:
    waveshare_amoled::TouchHold hold_;
    bool beganInView_ = false;
    int originX_ = 0;
    int originY_ = 0;
};

} // namespace far_daylight
