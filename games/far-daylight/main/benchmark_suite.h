#pragma once

#include "space_view.h"
#include "survey.h"
#include <cstddef>
#include <cstdint>

namespace far_daylight {

inline constexpr float benchmarkFixedDt = 1.0f / 30.0f;

enum class BenchmarkCategory : std::uint8_t {
    space = 0,
    transition = 1,
    atmospheric = 2,
};

struct BenchmarkSceneSpec {
    const char* id = "";
    const char* title = "";
    BenchmarkCategory category = BenchmarkCategory::space;
    std::uint16_t warmupFrames = 0;
    std::uint16_t measureFrames = 120;
    float targetMinFps = 30.0f;
    float targetMaxMs = 40.0f;
    bool resetSpaceMaps = false;
    bool checkTerrainDrift = false;
};

// Shared Layer 3 deterministic animation benchmark runner used identically on ESP32-S3
// (-DFAR_DAYLIGHT_BENCHMARK=1) and Host (far-daylight-bench-capture / survey-test).
class BenchmarkRunner {
public:
    static constexpr unsigned totalScenes = 14u;

    static unsigned sceneCount() { return totalScenes; }
    static const BenchmarkSceneSpec& spec(unsigned index);
    static int findSceneById(const char* id);

    void beginScene(unsigned index, Survey& game, SpaceMaps* maps = nullptr);
    Controls stepFrame(Survey& game);
    void advanceFrame();

    unsigned sceneIndex() const { return sceneIndex_; }
    const BenchmarkSceneSpec& currentSpec() const { return spec(sceneIndex_); }
    unsigned frameInScene() const { return frameInScene_; }
    unsigned totalFramesInScene() const
    {
        const auto& s = currentSpec();
        return static_cast<unsigned>(s.warmupFrames) + static_cast<unsigned>(s.measureFrames);
    }
    bool inWarmup() const { return frameInScene_ < currentSpec().warmupFrames; }
    bool inMeasure() const
    {
        const auto& s = currentSpec();
        return frameInScene_ >= s.warmupFrames && frameInScene_ < totalFramesInScene();
    }
    unsigned measureFrameIndex() const
    {
        const auto& s = currentSpec();
        return frameInScene_ >= s.warmupFrames ? (frameInScene_ - s.warmupFrames) : 0u;
    }
    bool sceneComplete() const { return frameInScene_ >= totalFramesInScene(); }

    void formatHud(char* top, std::size_t topSize, char* bottom, std::size_t bottomSize,
                   unsigned cycle, double liveFps, double liveRenderMs) const;

private:
    unsigned sceneIndex_ = 0;
    unsigned frameInScene_ = 0;
    UniverseSave scratchSave_{}; // Keeps ~640 B save scratch off ESP32-S3 app_main task stack.
};

} // namespace far_daylight
