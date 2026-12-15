#pragma once

#include "scene.h"

namespace far_daylight {

struct SpaceMaps {
    static constexpr int surfaceSize = 128;
    static constexpr int starSurfaceSize = 256;
    static constexpr int dustSize = 32;
    using Surface = std::array<std::uint32_t,surfaceSize*surfaceSize>;
    using StarSurface = std::array<std::uint8_t,starSurfaceSize*starSurfaceSize>;

    std::array<Surface,worldCount> surfaces;
    std::array<StarSurface,worldCount> stars;
    std::array<std::uint8_t,dustSize*dustSize*dustSize> dust;
    std::array<std::uint32_t,worldCount> seeds{};
    bool ready = false;
};

void drawSpace(const Survey& game,const scene::Camera& cam,SpaceMaps& maps,std::uint16_t* pixels,
               scene::ParallelExecutor parallel={},std::uint16_t* const* bandPixels=nullptr);
}
