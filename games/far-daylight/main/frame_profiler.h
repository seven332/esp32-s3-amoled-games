#pragma once

#include "parallel_executor.h"
#include "runtime_stats.h"
#include <algorithm>
#include <array>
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
    std::uint32_t maxBakeUs = 0; // Optional wall-clock cap for incremental SpaceMaps baking (0 = unit budget only)
    Mode mode = Mode::none;
    std::uint32_t terrainUs = 0;
    std::uint32_t commUs = 0;
    std::uint32_t skyUs = 0;
    std::uint32_t spaceSetupUs = 0;
    std::uint32_t prepareMapsUs = 0;
    std::uint32_t bandReplayUs = 0;
    std::uint32_t fadeUs = 0;
    std::uint32_t workerBands[ParallelExecutor::maxWorkers]{};
    // Per-frame BandQueue occupancy telemetry (atmospheric path).
    std::uint16_t bandTris = 0;
    std::uint16_t bandPreparedGouraud = 0;
    std::uint16_t bandGouraudFallbacks = 0;
    std::uint16_t bandNodes = 0;
    std::uint16_t bandCommTris = 0;
    std::uint16_t bandCommNodes = 0;
    std::uint16_t bandMists = 0;

    void reset(ClockFn clock = nullptr, std::uint32_t bakeCapUs = 0u)
    {
        *this = RenderProfile{};
        clockUs = clock;
        maxBakeUs = bakeCapUs;
    }

    static std::uint32_t elapsedUs(std::int64_t startUs, std::int64_t endUs)
    {
        return runtime::elapsedUs(startUs, endUs);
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

class FrameProfiler {
public:
    static constexpr unsigned histBins = 256u;
    static constexpr unsigned histShift = 8u; // 256 us per bin -> 0..65.28+ ms
    static constexpr std::uint32_t dropThresholdUs = 33333u; // > 33.333 ms misses 30 FPS budget

    void reset() { *this = FrameProfiler{}; }

    void recordFrame(const FrameSample& sample)
    {
        const std::uint32_t frameIdx = frames_;
        ++frames_;
        waitSumUs_ += sample.waitUs;
        waitMaxUs_ = std::max(waitMaxUs_, sample.waitUs);
        stepSumUs_ += sample.stepUs;
        renderSumUs_ += sample.renderUs;
        if (frameIdx == 0u || sample.renderUs > renderMaxUs_) {
            renderMaxUs_ = sample.renderUs;
            renderMaxFrame_ = frameIdx;
        }
        if (sample.renderUs > dropThresholdUs) ++droppedFrames_;
        const std::uint32_t bin = std::min<std::uint32_t>(histBins - 1u, sample.renderUs >> histShift);
        if (renderHist_[bin] < 65535u) ++renderHist_[bin];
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
            peakBandTris_ = std::max(peakBandTris_, sample.render.bandTris);
            peakBandPrepared_ = std::max(peakBandPrepared_, sample.render.bandPreparedGouraud);
            peakBandFallbacks_ = std::max(peakBandFallbacks_, sample.render.bandGouraudFallbacks);
            peakBandNodes_ = std::max(peakBandNodes_, sample.render.bandNodes);
            peakBandCommTris_ = std::max(peakBandCommTris_, sample.render.bandCommTris);
            peakBandCommNodes_ = std::max(peakBandCommNodes_, sample.render.bandCommNodes);
            peakBandMists_ = std::max(peakBandMists_, sample.render.bandMists);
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
    std::uint32_t renderMaxFrame() const { return renderMaxFrame_; }
    std::uint32_t droppedFrames() const { return droppedFrames_; }
    std::uint32_t renderP95Us() const
    {
        std::uint64_t total = 0;
        for (std::uint16_t count : renderHist_) total += count;
        if (total == 0u) return 0u;
        const std::uint64_t target = (total * 95u + 99u) / 100u;
        std::uint64_t accum = 0;
        for (unsigned bin = 0; bin < histBins; ++bin) {
            accum += renderHist_[bin];
            if (accum >= target) {
                const std::uint32_t upperUs = (bin + 1u) << histShift;
                return std::min(upperUs, renderMaxUs_);
            }
        }
        return renderMaxUs_;
    }
    double renderAvgMs() const { return avgMs(renderSumUs_, frames_); }
    std::uint32_t waitMaxUs() const { return waitMaxUs_; }
    std::uint64_t core0Bands() const { return core0Bands_; }
    std::uint64_t core1Bands() const { return core1Bands_; }
    std::uint16_t peakBandTris() const { return peakBandTris_; }
    std::uint16_t peakBandPrepared() const { return peakBandPrepared_; }
    std::uint16_t peakBandFallbacks() const { return peakBandFallbacks_; }
    std::uint16_t peakBandNodes() const { return peakBandNodes_; }
    std::uint16_t peakBandCommTris() const { return peakBandCommTris_; }
    std::uint16_t peakBandCommNodes() const { return peakBandCommNodes_; }
    std::uint16_t peakBandMists() const { return peakBandMists_; }

    int formatCadence(char* out, std::size_t size, std::int64_t elapsedUs, const PresentStats& present) const
    {
        const double fps = elapsedUs > 0
            ? static_cast<double>(present.frames) * 1000000.0 / static_cast<double>(elapsedUs)
            : 0.0;
        const double renAvg = avgMs(renderSumUs_, frames_);
        const double renP95 = static_cast<double>(renderP95Us()) * 0.001;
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
            "fps=%.1f n=%lu(s=%lu,a=%lu,c=%lu,fb=%lu) ren=%.1f/%.1fms p95=%.1fms drop=%lu "
            "pres=%.1f/%.1fms wait=%.1f/%.1fms step=%.1fms hud=%.2fms c0=%lu/%lu(%.0f%%)",
            fps,
            static_cast<unsigned long>(frames_),
            static_cast<unsigned long>(spaceFrames_),
            static_cast<unsigned long>(atmoFrames_),
            static_cast<unsigned long>(cloudOpaqueFrames_),
            static_cast<unsigned long>(directFallbackFrames_),
            renAvg, renMax, renP95,
            static_cast<unsigned long>(droppedFrames_),
            presAvg, presMax, waitAvg, waitMax, stepAvg, hudAvg,
            static_cast<unsigned long>(core0Bands_),
            static_cast<unsigned long>(totalBands),
            c0Pct);
    }

    double windowFps(std::int64_t elapsedUs) const
    {
        return elapsedUs > 0
            ? static_cast<double>(frames_) * 1000000.0 / static_cast<double>(elapsedUs)
            : 0.0;
    }

    bool benchPassed(std::int64_t elapsedUs, float targetMinFps, float targetMaxMs) const
    {
        if (frames_ == 0u || elapsedUs <= 0) return false;
        const double fps = windowFps(elapsedUs);
        const double maxMs = static_cast<double>(renderMaxUs_) * 0.001;
        return fps >= static_cast<double>(targetMinFps) && maxMs <= static_cast<double>(targetMaxMs);
    }

    int formatBenchRow(char* out, std::size_t size, const char* id,
                       std::int64_t elapsedUs, const PresentStats& present,
                       std::uint32_t coldUs, float targetMinFps, float targetMaxMs) const
    {
        const double fps = windowFps(elapsedUs);
        const double renAvg = avgMs(renderSumUs_, frames_);
        const double renP95 = static_cast<double>(renderP95Us()) * 0.001;
        const double renMax = static_cast<double>(renderMaxUs_) * 0.001;
        const double coldMs = static_cast<double>(coldUs) * 0.001;
        const double presAvg = avgMs(present.totalUs, present.frames);
        const double waitAvg = avgMs(waitSumUs_, frames_);
        const std::uint64_t totalBands = core0Bands_ + core1Bands_;
        const double c0Pct = totalBands > 0
            ? static_cast<double>(core0Bands_) * 100.0 / static_cast<double>(totalBands)
            : 0.0;
        const bool pass = benchPassed(elapsedUs, targetMinFps, targetMaxMs);
        return std::snprintf(
            out, size,
            "BENCH_SCENE %-10s %s fps=%4.1f n=%lu(s=%lu,a=%lu,c=%lu,fb=%lu) "
            "ren=%.1f/%.1f/%.1fms@f%lu cold=%.1fms drop=%lu pres=%.1fms wait=%.1fms c0=%.0f%%",
            id ? id : "?",
            pass ? "PASS" : "FAIL",
            fps,
            static_cast<unsigned long>(frames_),
            static_cast<unsigned long>(spaceFrames_),
            static_cast<unsigned long>(atmoFrames_),
            static_cast<unsigned long>(cloudOpaqueFrames_),
            static_cast<unsigned long>(directFallbackFrames_),
            renAvg, renP95, renMax,
            static_cast<unsigned long>(renderMaxFrame_),
            coldMs,
            static_cast<unsigned long>(droppedFrames_),
            presAvg, waitAvg, c0Pct);
    }

    int formatStages(char* out, std::size_t size) const
    {
        if (atmoFrames_ > 0 && spaceFrames_ > 0) {
            return std::snprintf(
                out, size,
                "atmo[terr=%.1f comm=%.1f sky=%.1f band=%.1f fade=%.1f]ms "
                "q[t=%u p=%u fb=%u n=%u c=%u cn=%u m=%u] "
                "space[prep=%.1f setup=%.1f band=%.1f fade=%.1f]ms",
                avgMs(atmoTerrainSumUs_, atmoFrames_),
                avgMs(atmoCommSumUs_, atmoFrames_),
                avgMs(atmoSkySumUs_, atmoFrames_),
                avgMs(atmoBandSumUs_, atmoFrames_),
                avgMs(atmoFadeSumUs_, atmoFrames_),
                static_cast<unsigned>(peakBandTris_),
                static_cast<unsigned>(peakBandPrepared_),
                static_cast<unsigned>(peakBandFallbacks_),
                static_cast<unsigned>(peakBandNodes_),
                static_cast<unsigned>(peakBandCommTris_),
                static_cast<unsigned>(peakBandCommNodes_),
                static_cast<unsigned>(peakBandMists_),
                avgMs(spacePrepSumUs_, spaceFrames_),
                avgMs(spaceSetupSumUs_, spaceFrames_),
                avgMs(spaceBandSumUs_, spaceFrames_),
                avgMs(spaceFadeSumUs_, spaceFrames_));
        }
        if (atmoFrames_ > 0) {
            return std::snprintf(
                out, size,
                "atmo[terr=%.1f comm=%.1f sky=%.1f band=%.1f fade=%.1f]ms "
                "q[t=%u p=%u fb=%u n=%u c=%u cn=%u m=%u]",
                avgMs(atmoTerrainSumUs_, atmoFrames_),
                avgMs(atmoCommSumUs_, atmoFrames_),
                avgMs(atmoSkySumUs_, atmoFrames_),
                avgMs(atmoBandSumUs_, atmoFrames_),
                avgMs(atmoFadeSumUs_, atmoFrames_),
                static_cast<unsigned>(peakBandTris_),
                static_cast<unsigned>(peakBandPrepared_),
                static_cast<unsigned>(peakBandFallbacks_),
                static_cast<unsigned>(peakBandNodes_),
                static_cast<unsigned>(peakBandCommTris_),
                static_cast<unsigned>(peakBandCommNodes_),
                static_cast<unsigned>(peakBandMists_));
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
    std::uint32_t renderMaxFrame_ = 0;
    std::uint32_t droppedFrames_ = 0;
    std::array<std::uint16_t, histBins> renderHist_{};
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
    std::uint16_t peakBandTris_ = 0;
    std::uint16_t peakBandPrepared_ = 0;
    std::uint16_t peakBandFallbacks_ = 0;
    std::uint16_t peakBandNodes_ = 0;
    std::uint16_t peakBandCommTris_ = 0;
    std::uint16_t peakBandCommNodes_ = 0;
    std::uint16_t peakBandMists_ = 0;
};

} // namespace far_daylight
