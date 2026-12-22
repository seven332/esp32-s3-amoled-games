#pragma once

#include "scene.h"
#include "survey.h"

namespace far_daylight {
namespace scene {
struct RenderProfile;
}

enum class SpaceBakeMode { incremental, full, none };

struct SpaceMaps {
    static constexpr int surfaceSize = 128;
    static constexpr int starSurfaceSize = 256;
    static constexpr int moonSurfaceSize = 64;
    static constexpr int dustSize = 32;
    static constexpr int nebulaMapSize = 128;
    static constexpr int nebulaRowsPerSlice = nebulaMapSize / dustSize;
    static_assert(nebulaMapSize % dustSize == 0, "nebulaMapSize must be divisible by dustSize");
    static_assert(nebulaMapSize * nebulaMapSize * 2 == dustSize * dustSize * dustSize,
                  "interleaved 128x128x2 octahedral nebula map must match 32 KiB dust buffer");
    static constexpr int ringLutSize = 256;
    static constexpr int nebulaGridMaxSamples = 41 * 49;
    static constexpr std::size_t spaceJobScratchBytes = 21504;
    static constexpr unsigned worldCacheSlots = 6;
    static constexpr unsigned starCacheSlots = 6;
    static constexpr unsigned moonCacheSlots = 6;
    static constexpr int planetBakeRowsPerUnit = 1;
    static constexpr int starBakeUnitsPerRow = 2;
    static constexpr int moonBakeRowsPerUnit = 2;
    static constexpr int dustBakeUnitsPerSlice = 4;
    static constexpr int frameBakeBudgetUnits = 16;
    static constexpr float minPlanetBakePx = 16.0f;
    static constexpr float minStarBakePx = 16.0f;
    static constexpr float minMoonBakePx = 16.0f;
    static constexpr float minDustBakePx = 24.0f;
    using Surface = std::array<std::uint16_t,surfaceSize*surfaceSize>;
    using StarSurface = std::array<std::uint8_t,starSurfaceSize*starSurfaceSize>;
    using MoonSurface = std::array<std::uint16_t,moonSurfaceSize*moonSurfaceSize>;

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
        std::array<std::uint16_t,ringLutSize+1> shadowAlphaPrefix{};
        std::uint32_t bakedLitVal = 0xffffffffu;
        std::uint32_t bakedUmbraVal = 0xffffffffu;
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

    struct MoonKey {
        BodyId id = 0;
        std::uint32_t seed = 0;
        MoonKind kind = MoonKind::basaltic;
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

    struct MoonSlot {
        MoonKey key{};
        int bakedRows = 0;
        std::uint64_t lastUsed = 0;
    };

    struct DustSample {
        std::int16_t alpha, red, green, blue;
    };

    struct alignas(std::uint64_t) JobScratch {
        unsigned char bytes[spaceJobScratchBytes];
    };

    std::array<Surface,worldCacheSlots> surfaces;
    std::array<StarSurface,starCacheSlots> stars;
    std::array<MoonSurface,moonCacheSlots> moons;
    std::array<std::uint8_t,dustSize*dustSize*dustSize> dust;
    JobScratch jobScratch;
    std::array<DustSample,nebulaGridMaxSamples> dustGrid;
    std::array<RingLutSlot,maxActiveWorlds> ringLuts{};
    std::array<WorldSlot,worldCacheSlots> worldSlots{};
    std::array<StarSlot,starCacheSlots> starSlots{};
    std::array<MoonSlot,moonCacheSlots> moonSlots{};
    std::uint32_t dustSeed = 0;
    int dustBakedSlices = 0;
    NebulaKind dustKind = NebulaKind::darkDust;
    bool dustValid = false;
    std::uint64_t lruClock = 0;
    std::uint32_t worldBakeRowsTotal = 0;
    std::uint32_t starBakeRowsTotal = 0;
    std::uint32_t moonBakeRowsTotal = 0;
    std::uint32_t dustBakeSlicesTotal = 0;
    std::uint32_t worldEvictions = 0;
    std::uint32_t starEvictions = 0;
    std::uint32_t moonEvictions = 0;
    std::uint32_t worldHits = 0;
    std::uint32_t starHits = 0;
    std::uint32_t moonHits = 0;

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

    int findMoonSlot(BodyId id) const
    {
        for (unsigned i = 0; i < moonCacheSlots; ++i) {
            if (moonSlots[i].key.valid && moonSlots[i].key.id == id) return static_cast<int>(i);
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

    bool moonReady(BodyId id) const
    {
        const int slot = findMoonSlot(id);
        return slot >= 0 && moonSlots[static_cast<unsigned>(slot)].bakedRows == moonSurfaceSize;
    }

    const MoonSurface* findReadyMoonSurface(const Moon& moon) const
    {
        for (unsigned i = 0; i < moonCacheSlots; ++i) {
            const auto& slot = moonSlots[i];
            if (!slot.key.valid || slot.bakedRows != moonSurfaceSize) continue;
            if (slot.key.seed == moon.seed && slot.key.kind == moon.kind &&
                (moon.id == 0ull || slot.key.id == moon.id)) {
                return &moons[i];
            }
        }
        return nullptr;
    }

    bool dustReadyFor(std::uint32_t seed, NebulaKind kind = NebulaKind::darkDust) const
    {
        return dustValid && dustSeed == seed && dustKind == kind && dustBakedSlices == dustSize;
    }

    // Clear cache metadata and bake counters without reallocating or zeroing large PSRAM texture arrays.
    void reset()
    {
        for (auto& r : ringLuts) {
            r.key = {};
            r.bakedLitVal = 0xffffffffu;
            r.bakedUmbraVal = 0xffffffffu;
        }
        worldSlots.fill({});
        starSlots.fill({});
        moonSlots.fill({});
        dustSeed = 0;
        dustBakedSlices = 0;
        dustKind = NebulaKind::darkDust;
        dustValid = false;
        lruClock = 0;
        worldBakeRowsTotal = 0;
        starBakeRowsTotal = 0;
        moonBakeRowsTotal = 0;
        dustBakeSlicesTotal = 0;
        worldEvictions = 0;
        starEvictions = 0;
        moonEvictions = 0;
        worldHits = 0;
        starHits = 0;
        moonHits = 0;
    }
};

struct MoonEclipseParams {
    Vec parentCenterView{};
    Vec sunDirView{};
    float parentRadius = 0.0f;
    float tanStarAngle = 0.0f;
    bool active = false;
    bool atmosphericParent = false;
};

MoonEclipseParams prepareMoonEclipse(const scene::Camera& cam, const World& parent,
                                     const Star& hostStar, Vec moonCenterView, float moonRadius);
scene::Color sampleMoonSurface(const SpaceMaps::MoonSurface& map, Vec bodyNormal);
scene::Color analyticMoonAlbedo(MoonKind kind, std::uint32_t seed, Vec bodyNormal);
scene::Color shadeMoonPixel(MoonKind kind, std::uint32_t seed, const SpaceMaps::MoonSurface* map,
                            Vec worldNormalView, Vec bodyNormal, Vec hitPointView, Vec sunDirView,
                            Vec parentDirView, float planetshineStrength,
                            const MoonEclipseParams& eclipse);

void drawSpace(const Survey& game,const scene::Camera& cam,SpaceMaps& maps,std::uint16_t* pixels,
               scene::ParallelExecutor parallel={},std::uint16_t* const* bandPixels=nullptr,
               SpaceBakeMode bakeMode=SpaceBakeMode::incremental,
               scene::RenderProfile* profile=nullptr,
               scene::BandPostOp postOp={});
}
