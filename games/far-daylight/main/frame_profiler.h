#pragma once

#include "scene.h"
#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cstdio>

namespace far_daylight {
namespace scene {

struct RenderProfile {
    using ClockFn = std::int64_t(*)();

    enum class Mode : std::uint8_t {
        none = 0,
        space = 1,
        atmospheric = 2,
        cloudOpaque = 3,
        directFallback = 4,
    };

    ClockFn clockUs = nullptr;
    Mode mode = Mode::none;
    std::uint32_t terrainUs = 0;
    std::uint32_t commUs = 0;
    std::uint32_t skyUs = 0;
    std::uint32_t spaceSetupUs = 0;
    std::uint32_t prepareMapsUs = 0;
    std::uint32_t bandReplayUs = 0;
    std::uint32_t fadeUs = 0;
    std::uint32_t workerBands[ParallelExecutor::maxWorkers]{};

    void reset(ClockFn clock = nullptr)
    {
        *this = RenderProfile{};
        clockUs = clock;
    }

    static std::uint32_t elapsedUs(std::int64_t startUs, std::int64_t endUs)
    {
        if (endUs <= startUs) return 0u;
        const std::uint64_t delta =
            static_cast<std::uint64_t>(endUs) - static_cast<std::uint64_t>(startUs);
        return delta > 0xffffffffULL ? 0xffffffffu : static_cast<std::uint32_t>(delta);
    }
};

} // namespace scene

struct FrameSample {
    std::uint32_t waitUs = 0;
    std::uint32_t stepUs = 0;
    std::uint32_t renderUs = 0;
    std::uint32_t hudUs = 0;
    scene::RenderProfile render{};
};

struct PresentStats {
    std::uint32_t frames = 0;
    std::uint64_t totalUs = 0;
    std::uint32_t maxUs = 0;
};

struct MemorySnapshot {
    std::size_t largestFreeDmaInternal = 0;
    std::size_t freeInternal = 0;
    std::size_t minFreeInternal = 0;
    std::size_t freeSpiram = 0;
    std::size_t hwmMain = 0;
    std::size_t hwmRender = 0;
    std::size_t hwmDisplay = 0;
    std::size_t hwmTouch = 0;
};

class FrameProfiler {
public:
    void reset() { *this = FrameProfiler{}; }

    void recordFrame(const FrameSample& sample)
    {
        ++frames_;
        waitSumUs_ += sample.waitUs;
        waitMaxUs_ = std::max(waitMaxUs_, sample.waitUs);
        stepSumUs_ += sample.stepUs;
        renderSumUs_ += sample.renderUs;
        renderMaxUs_ = std::max(renderMaxUs_, sample.renderUs);
        hudSumUs_ += sample.hudUs;
        // Worker 0 runs on the calling core (Core 1); worker 1 runs on the helper core (Core 0).
        core1Bands_ += sample.render.workerBands[0];
        core0Bands_ += sample.render.workerBands[1];

        switch (sample.render.mode) {
        case scene::RenderProfile::Mode::space:
            ++spaceFrames_;
            spacePrepSumUs_ += sample.render.prepareMapsUs;
            spaceSetupSumUs_ += sample.render.spaceSetupUs;
            spaceBandSumUs_ += sample.render.bandReplayUs;
            spaceFadeSumUs_ += sample.render.fadeUs;
            break;
        case scene::RenderProfile::Mode::atmospheric:
            ++atmoFrames_;
            atmoTerrainSumUs_ += sample.render.terrainUs;
            atmoCommSumUs_ += sample.render.commUs;
            atmoSkySumUs_ += sample.render.skyUs;
            atmoBandSumUs_ += sample.render.bandReplayUs;
            atmoFadeSumUs_ += sample.render.fadeUs;
            break;
        case scene::RenderProfile::Mode::cloudOpaque:
            ++cloudOpaqueFrames_;
            break;
        case scene::RenderProfile::Mode::directFallback:
            ++directFallbackFrames_;
            break;
        case scene::RenderProfile::Mode::none:
            break;
        }
    }

    std::uint32_t frames() const { return frames_; }
    std::uint32_t spaceFrames() const { return spaceFrames_; }
    std::uint32_t atmoFrames() const { return atmoFrames_; }
    std::uint32_t cloudOpaqueFrames() const { return cloudOpaqueFrames_; }
    std::uint32_t directFallbackFrames() const { return directFallbackFrames_; }
    std::uint32_t renderMaxUs() const { return renderMaxUs_; }
    std::uint32_t waitMaxUs() const { return waitMaxUs_; }
    std::uint64_t core0Bands() const { return core0Bands_; }
    std::uint64_t core1Bands() const { return core1Bands_; }

    int formatCadence(char* out, std::size_t size, std::int64_t elapsedUs, const PresentStats& present) const
    {
        const double fps = elapsedUs > 0
            ? static_cast<double>(present.frames) * 1000000.0 / static_cast<double>(elapsedUs)
            : 0.0;
        const double renAvg = avgMs(renderSumUs_, frames_);
        const double renMax = static_cast<double>(renderMaxUs_) * 0.001;
        const double presAvg = avgMs(present.totalUs, present.frames);
        const double presMax = static_cast<double>(present.maxUs) * 0.001;
        const double waitAvg = avgMs(waitSumUs_, frames_);
        const double waitMax = static_cast<double>(waitMaxUs_) * 0.001;
        const double stepAvg = avgMs(stepSumUs_, frames_);
        const double hudAvg = avgMs(hudSumUs_, frames_);
        const std::uint64_t totalBands = core0Bands_ + core1Bands_;
        const double c0Pct = totalBands > 0
            ? static_cast<double>(core0Bands_) * 100.0 / static_cast<double>(totalBands)
            : 0.0;
        return std::snprintf(
            out, size,
            "fps=%.1f n=%lu(s=%lu,a=%lu,c=%lu,fb=%lu) ren=%.1f/%.1fms pres=%.1f/%.1fms "
            "wait=%.1f/%.1fms step=%.1fms hud=%.2fms c0=%lu/%lu(%.0f%%)",
            fps,
            static_cast<unsigned long>(frames_),
            static_cast<unsigned long>(spaceFrames_),
            static_cast<unsigned long>(atmoFrames_),
            static_cast<unsigned long>(cloudOpaqueFrames_),
            static_cast<unsigned long>(directFallbackFrames_),
            renAvg, renMax, presAvg, presMax, waitAvg, waitMax, stepAvg, hudAvg,
            static_cast<unsigned long>(core0Bands_),
            static_cast<unsigned long>(totalBands),
            c0Pct);
    }

    int formatStages(char* out, std::size_t size) const
    {
        if (atmoFrames_ > 0 && spaceFrames_ > 0) {
            return std::snprintf(
                out, size,
                "atmo[terr=%.1f comm=%.1f sky=%.1f band=%.1f fade=%.1f]ms "
                "space[prep=%.1f setup=%.1f band=%.1f fade=%.1f]ms",
                avgMs(atmoTerrainSumUs_, atmoFrames_),
                avgMs(atmoCommSumUs_, atmoFrames_),
                avgMs(atmoSkySumUs_, atmoFrames_),
                avgMs(atmoBandSumUs_, atmoFrames_),
                avgMs(atmoFadeSumUs_, atmoFrames_),
                avgMs(spacePrepSumUs_, spaceFrames_),
                avgMs(spaceSetupSumUs_, spaceFrames_),
                avgMs(spaceBandSumUs_, spaceFrames_),
                avgMs(spaceFadeSumUs_, spaceFrames_));
        }
        if (atmoFrames_ > 0) {
            return std::snprintf(
                out, size,
                "atmo[terr=%.1f comm=%.1f sky=%.1f band=%.1f fade=%.1f]ms",
                avgMs(atmoTerrainSumUs_, atmoFrames_),
                avgMs(atmoCommSumUs_, atmoFrames_),
                avgMs(atmoSkySumUs_, atmoFrames_),
                avgMs(atmoBandSumUs_, atmoFrames_),
                avgMs(atmoFadeSumUs_, atmoFrames_));
        }
        if (spaceFrames_ > 0) {
            return std::snprintf(
                out, size,
                "space[prep=%.1f setup=%.1f band=%.1f fade=%.1f]ms",
                avgMs(spacePrepSumUs_, spaceFrames_),
                avgMs(spaceSetupSumUs_, spaceFrames_),
                avgMs(spaceBandSumUs_, spaceFrames_),
                avgMs(spaceFadeSumUs_, spaceFrames_));
        }
        return std::snprintf(out, size, "stages[none]");
    }

    static int formatMemory(char* out, std::size_t size, const MemorySnapshot& mem)
    {
        return std::snprintf(
            out, size,
            "mem dma_blk=%lu fi=%lu mi=%lu psram=%lu hwm[m=%lu r=%lu d=%lu t=%lu]",
            static_cast<unsigned long>(mem.largestFreeDmaInternal),
            static_cast<unsigned long>(mem.freeInternal),
            static_cast<unsigned long>(mem.minFreeInternal),
            static_cast<unsigned long>(mem.freeSpiram),
            static_cast<unsigned long>(mem.hwmMain),
            static_cast<unsigned long>(mem.hwmRender),
            static_cast<unsigned long>(mem.hwmDisplay),
            static_cast<unsigned long>(mem.hwmTouch));
    }

private:
    static double avgMs(std::uint64_t sumUs, std::uint32_t count)
    {
        return count > 0 ? static_cast<double>(sumUs) * 0.001 / static_cast<double>(count) : 0.0;
    }

    std::uint32_t frames_ = 0;
    std::uint32_t spaceFrames_ = 0;
    std::uint32_t atmoFrames_ = 0;
    std::uint32_t cloudOpaqueFrames_ = 0;
    std::uint32_t directFallbackFrames_ = 0;
    std::uint64_t waitSumUs_ = 0;
    std::uint32_t waitMaxUs_ = 0;
    std::uint64_t stepSumUs_ = 0;
    std::uint64_t renderSumUs_ = 0;
    std::uint32_t renderMaxUs_ = 0;
    std::uint64_t hudSumUs_ = 0;
    std::uint64_t atmoTerrainSumUs_ = 0;
    std::uint64_t atmoCommSumUs_ = 0;
    std::uint64_t atmoSkySumUs_ = 0;
    std::uint64_t atmoBandSumUs_ = 0;
    std::uint64_t atmoFadeSumUs_ = 0;
    std::uint64_t spacePrepSumUs_ = 0;
    std::uint64_t spaceSetupSumUs_ = 0;
    std::uint64_t spaceBandSumUs_ = 0;
    std::uint64_t spaceFadeSumUs_ = 0;
    std::uint64_t core0Bands_ = 0;
    std::uint64_t core1Bands_ = 0;
};

} // namespace far_daylight
