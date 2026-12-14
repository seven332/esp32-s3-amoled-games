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
                     const scene::Target& target);
void drawCommunities(const Survey& game, const scene::Camera& cam, scene::Color fog,
                     std::uint16_t* pixels, std::uint16_t* depth);

class View {
public:
    explicit View(SpaceMaps& space);
    ~View();
    View(const View&) = delete;
    View& operator=(const View&) = delete;

    void draw(const Survey& game, std::uint16_t* pixels, std::uint16_t* depth, bool keepDepth = true);
    void drawDirect(const Survey& game, std::uint16_t* pixels, std::uint16_t* depth);

private:
    void drawTerrain(const Survey& game, const scene::Camera& cam, scene::Color fog, float altitude,
                     const scene::Target& target);
    SpaceMaps& space_;
    std::uint16_t* bandPixels_ = nullptr;
    std::uint16_t* bandDepth_ = nullptr;
    scene::BandQueue* bandQueue_ = nullptr;
    scene::TerrainCache* terrainCache_ = nullptr;
};
}
