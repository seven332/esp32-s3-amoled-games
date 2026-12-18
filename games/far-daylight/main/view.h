#pragma once
#include "space_view.h"

namespace far_daylight {
namespace scene {
struct Target;
struct BandQueue;
struct TerrainCache;
struct StoneCache;
struct CommunityCache;

struct WorldSig {
    BodyId id = 0;
    std::uint32_t seed = 0;
    WorldKind kind = WorldKind::canyonRocky;
    unsigned communityCount = 0;
    float radius = 0.0f;
    float phase = 0.0f;
    Vec habitatNormal{};
    Vec channelAcross{};
    bool valid = false;

    static bool sameVec(Vec a, Vec b)
    {
        return a.x == b.x && a.y == b.y && a.z == b.z;
    }

    bool matches(const World& world) const
    {
        return valid && id == world.id && seed == world.seed && kind == world.kind &&
               communityCount == world.communityCount &&
               radius == world.radius && phase == world.phase &&
               sameVec(habitatNormal, world.habitatNormal) &&
               sameVec(channelAcross, world.channelAcross);
    }

    void assign(const World& world)
    {
        id = world.id;
        seed = world.seed;
        kind = world.kind;
        communityCount = world.communityCount;
        radius = world.radius;
        phase = world.phase;
        habitatNormal = world.habitatNormal;
        channelAcross = world.channelAcross;
        valid = true;
    }
};

TerrainCache* createTerrainCache();
void destroyTerrainCache(TerrainCache* cache);
StoneCache* createStoneCache();
void destroyStoneCache(StoneCache* cache);
CommunityCache* createCommunityCache();
void destroyCommunityCache(CommunityCache* cache);
}

void drawCommunities(const Survey& game, const scene::Camera& cam, scene::Color fog,
                     const scene::Target& target, float daylight = 1.0f,
                     scene::CommunityCache* cache = nullptr);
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
    struct TerrainFrameState {
        scene::Camera bodyCam{};
        Vec fromCenter{};
        Vec lodEye{};
        Vec lightScaled{};
        Vec frustumNormal[5]{};
        float frustumDist[5]{};
        scene::Color shade{};
        scene::Color fog{};
        int ambient = 0;
        float diffuseScale = 0.0f;
        unsigned planetIndex = 0;
        int patchCount = 0;
    };

    void prewarmTerrainCache(const Survey& game, const scene::Camera& cam, float altitude);
    void drawTerrainPatches(const Survey& game, const scene::Camera& cam, scene::Color fog, float altitude,
                            float daylight, const scene::Target& target);
    bool prepareTerrainFrame(const Survey& game, const scene::Camera& cam, scene::Color fog, float altitude,
                             float daylight, TerrainFrameState& state);
    void emitTerrainPatchRange(const Survey& game, const TerrainFrameState& state, int begin, int end,
                               scene::BandQueue& queue);
    void linkTerrainPatchBatches(int patchCount, scene::BandQueue& queue);
    void drawTerrainStones(const Survey& game, const scene::Camera& cam, scene::Color fog, float altitude,
                           float daylight, const scene::Target& target, scene::StoneCache* stoneCache);
    SpaceMaps& space_;
    scene::ParallelExecutor parallel_{};
    std::uint16_t* bandPixels_[scene::ParallelExecutor::maxWorkers]{};
    std::uint16_t* bandDepth_[scene::ParallelExecutor::maxWorkers]{};
    scene::BandQueue* bandQueue_ = nullptr;
    scene::TerrainCache* terrainCache_ = nullptr;
    scene::StoneCache* stoneCache_ = nullptr;
    scene::CommunityCache* communityCache_ = nullptr;
};
}
