#pragma once
#include "space_view.h"

namespace far_daylight {
namespace scene {
struct Target;
struct BandQueue;
struct TerrainCache;
TerrainCache* createTerrainCache();
void destroyTerrainCache(TerrainCache* cache);
}

void drawCommunities(const Survey& game, const scene::Camera& cam, scene::Color fog,
                     const scene::Target& target, float daylight = 1.0f);
void drawCommunities(const Survey& game, const scene::Camera& cam, scene::Color fog,
                     std::uint16_t* pixels, std::uint16_t* depth, float daylight = 1.0f);

class View {
public:
    explicit View(SpaceMaps& space, scene::ParallelExecutor parallel = {});
    ~View();
    View(const View&) = delete;
    View& operator=(const View&) = delete;

    void draw(const Survey& game, std::uint16_t* pixels, std::uint16_t* depth, bool keepDepth = true,
              scene::RenderProfile* profile = nullptr);
    void drawDirect(const Survey& game, std::uint16_t* pixels, std::uint16_t* depth);
    bool lastBandOverflowed() const;
    std::uint32_t terrainCacheClears() const;

private:
    void drawTerrain(const Survey& game, const scene::Camera& cam, scene::Color fog, float altitude,
                     float daylight, const scene::Target& target);
    SpaceMaps& space_;
    scene::ParallelExecutor parallel_{};
    std::uint16_t* bandPixels_[scene::ParallelExecutor::maxWorkers]{};
    std::uint16_t* bandDepth_[scene::ParallelExecutor::maxWorkers]{};
    scene::BandQueue* bandQueue_ = nullptr;
    scene::TerrainCache* terrainCache_ = nullptr;
};
}
