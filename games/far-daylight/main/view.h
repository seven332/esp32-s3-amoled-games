#pragma once
#include "survey.h"

namespace far_daylight {
inline constexpr int width = 384;
inline constexpr int height = 320;

class View {
public:
    void draw(const Survey& game, std::uint16_t* pixels);
};
}
