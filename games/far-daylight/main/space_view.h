#pragma once

#include "scene.h"

namespace far_daylight {

struct SpaceMaps {
    static constexpr int surfaceSize = 128;
    static constexpr int starSurfaceSize = 256;
    static constexpr int dustSize = 32;
    using Surface = std::array<std::uint32_t,surfaceSize*surfaceSize>;
    using StarSurface = std::array<std::uint8_t,starSurfaceSize*starSurfaceSize>;

    struct WorldKey {
        BodyId id = 0;
        std::uint32_t seed = 0;
        WorldKind kind = WorldKind::canyonRocky;
        unsigned communityCount = 0;
        float radius = 0.0f;
        float phase = 0.0f;
        Vec habitatNormal{};
        Vec channelAcross{};
        Vec sun{};
        bool valid = false;
    };

    struct StarKey {
        BodyId id = 0;
        std::uint32_t seed = 0;
        StarKind kind = StarKind::yellowG;
        bool valid = false;
    };

    std::array<Surface,maxActiveWorlds> surfaces;
    std::array<StarSurface,maxActiveStars> stars;
    std::array<std::uint8_t,dustSize*dustSize*dustSize> dust;
    std::array<WorldKey,maxActiveWorlds> worldKeys{};
    std::array<StarKey,maxActiveStars> starKeys{};
    std::uint32_t dustSeed = 0;
    bool dustReady = false;
};

void drawSpace(const Survey& game,const scene::Camera& cam,SpaceMaps& maps,std::uint16_t* pixels,
               scene::ParallelExecutor parallel={},std::uint16_t* const* bandPixels=nullptr);
}
