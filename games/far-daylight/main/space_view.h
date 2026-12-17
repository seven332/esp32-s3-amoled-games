#pragma once

#include "scene.h"

namespace far_daylight {

enum class SpaceBakeMode { incremental, full, none };

struct SpaceMaps {
    static constexpr int surfaceSize = 128;
    static constexpr int starSurfaceSize = 256;
    static constexpr int dustSize = 32;
    static constexpr int ringLutSize = 256;
    static constexpr unsigned worldCacheSlots = 6;
    static constexpr unsigned starCacheSlots = 6;
    static constexpr int planetBakeRowsPerUnit = 1;
    static constexpr int starBakeRowsPerUnit = 2;
    static constexpr int dustBakeUnitsPerSlice = 4;
    static constexpr int frameBakeBudgetUnits = 16;
    static constexpr float minPlanetBakePx = 16.0f;
    static constexpr float minStarBakePx = 16.0f;
    static constexpr float minDustBakePx = 24.0f;
    using Surface = std::array<std::uint16_t,surfaceSize*surfaceSize>;
    using StarSurface = std::array<std::uint8_t,starSurfaceSize*starSurfaceSize>;

    struct RingTexel {
        std::uint8_t r = 0;
        std::uint8_t g = 0;
        std::uint8_t b = 0;
        std::uint8_t alpha = 0;
    };

    struct RingBlendEntry {
        std::uint32_t rbPremul = 0;
        std::uint16_t gPremul = 0;
        std::uint8_t keep5 = 32;
        std::uint8_t pad = 0;
    };

    struct RingBakedEntry {
        std::uint32_t emit32 = 0;
        std::uint32_t keep5 = 32;
        std::uint32_t spaceRow[2] = {0u, 0u};
    };

    struct RingLutKey {
        std::uint32_t seed = 0;
        float rInRatio = 0.0f;
        float rOutRatio = 0.0f;
        bool valid = false;
    };

    struct RingLutSlot {
        RingLutKey key{};
        std::array<RingTexel,ringLutSize> texels{};
        std::array<RingBlendEntry,ringLutSize+1> blend{};
        std::array<RingBakedEntry,ringLutSize+1> bakedLit{};
        std::array<RingBakedEntry,ringLutSize+1> bakedUmbra{};
        std::array<std::uint8_t,ringLutSize> shadowZones{};
        std::uint32_t bakedLitVal = 0xffffffffu;
        std::uint32_t bakedUmbraVal = 0xffffffffu;
        std::uint8_t outerShadowZone = 2u;
    };

    struct WorldKey {
        BodyId id = 0;
        std::uint32_t seed = 0;
        WorldKind kind = WorldKind::canyonRocky;
        unsigned communityCount = 0;
        float radius = 0.0f;
        float phase = 0.0f;
        Vec habitatNormal{};
        Vec channelAcross{};
        bool valid = false;
    };

    struct StarKey {
        BodyId id = 0;
        std::uint32_t seed = 0;
        StarKind kind = StarKind::yellowG;
        bool valid = false;
    };

    struct WorldSlot {
        WorldKey key{};
        int bakedRows = 0;
        std::uint64_t lastUsed = 0;
    };

    struct StarSlot {
        StarKey key{};
        int bakedRows = 0;
        std::uint64_t lastUsed = 0;
    };

    std::array<Surface,worldCacheSlots> surfaces;
    std::array<StarSurface,starCacheSlots> stars;
    std::array<std::uint8_t,dustSize*dustSize*dustSize> dust;
    std::array<RingLutSlot,maxActiveWorlds> ringLuts{};
    std::array<WorldSlot,worldCacheSlots> worldSlots{};
    std::array<StarSlot,starCacheSlots> starSlots{};
    std::uint32_t dustSeed = 0;
    int dustBakedSlices = 0;
    bool dustValid = false;
    std::uint64_t lruClock = 0;
    std::uint32_t worldBakeRowsTotal = 0;
    std::uint32_t starBakeRowsTotal = 0;
    std::uint32_t dustBakeSlicesTotal = 0;
    std::uint32_t worldEvictions = 0;
    std::uint32_t starEvictions = 0;
    std::uint32_t worldHits = 0;
    std::uint32_t starHits = 0;

    int findWorldSlot(BodyId id) const
    {
        for (unsigned i = 0; i < worldCacheSlots; ++i) {
            if (worldSlots[i].key.valid && worldSlots[i].key.id == id) return static_cast<int>(i);
        }
        return -1;
    }

    int findStarSlot(BodyId id) const
    {
        for (unsigned i = 0; i < starCacheSlots; ++i) {
            if (starSlots[i].key.valid && starSlots[i].key.id == id) return static_cast<int>(i);
        }
        return -1;
    }

    bool worldReady(BodyId id) const
    {
        const int slot = findWorldSlot(id);
        return slot >= 0 && worldSlots[static_cast<unsigned>(slot)].bakedRows == surfaceSize;
    }

    bool starReady(BodyId id) const
    {
        const int slot = findStarSlot(id);
        return slot >= 0 && starSlots[static_cast<unsigned>(slot)].bakedRows == starSurfaceSize;
    }

    bool dustReadyFor(std::uint32_t seed) const
    {
        return dustValid && dustSeed == seed && dustBakedSlices == dustSize;
    }
};

void drawSpace(const Survey& game,const scene::Camera& cam,SpaceMaps& maps,std::uint16_t* pixels,
               scene::ParallelExecutor parallel={},std::uint16_t* const* bandPixels=nullptr,
               SpaceBakeMode bakeMode=SpaceBakeMode::incremental);
}
