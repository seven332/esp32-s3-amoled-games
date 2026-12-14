#pragma once

#include "survey.h"
#include "touch-hold.h"
#include "touch-report.h"

namespace far_daylight {

struct TouchSample {
    Controls controls{};
    std::int64_t time{};

    Controls at(std::int64_t now) const
    {
        return now-time<=waveshare_amoled::touchSilenceUs ? controls : Controls{};
    }
};

class ViewTouch {
public:
    TouchSample update(waveshare_amoled::TouchContact contact,std::int64_t time,bool insideView)
    {
        if (hold_.update(contact.down,time)) {
            beganInView_=insideView;
            originX_=contact.x;
            originY_=contact.y;
        }
        const bool moving=contact.down && beganInView_;
        return {{moving,moving?(contact.x-originX_)/76.0f:0,
                        moving?(originY_-contact.y)/72.0f:0},time};
    }

private:
    waveshare_amoled::TouchHold hold_;
    bool beganInView_ = false;
    int originX_ = 0, originY_ = 0;
};
}
