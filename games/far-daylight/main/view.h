#pragma once
#include "survey.h"

namespace far_daylight {
inline constexpr int width = 384;
inline constexpr int height = 320;

class View {
public:
    void draw(const Survey& game, std::uint16_t* pixels);
private:
    static constexpr int gridSize = 128;
    float elevation(float x, float z) const;
    void prepare(unsigned world);
    unsigned prepared_ = worlds.size();
    std::array<std::int8_t, gridSize * gridSize> terrain_{};
};
}
