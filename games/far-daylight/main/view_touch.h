#pragma once

#include "survey.h"
#include "touch_drag.h"

namespace far_daylight {

struct TouchSample {
    Controls controls{};
    std::int64_t time{};

    Controls at(std::int64_t now) const
    {
        return now-time<=waveshare_amoled::touchSilenceUs ? controls : Controls{};
    }
};

inline Controls controlsFromDrag(const TouchDragSample& sample, std::int64_t nowUs)
{
    if (!sample.isActive(nowUs)) return {};
    return {true, sample.dx / 76.0f, sample.dy / 72.0f};
}

class ViewTouch {
public:
    TouchSample update(waveshare_amoled::TouchContact contact, std::int64_t time, bool insideView)
    {
        const auto drag = drag_.update(contact, time, insideView);
        return {{drag.active, drag.active ? drag.dx / 76.0f : 0.0f,
                 drag.active ? drag.dy / 72.0f : 0.0f}, drag.timeUs};
    }

private:
    TouchDrag drag_;
};
}
