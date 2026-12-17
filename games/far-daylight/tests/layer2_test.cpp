// Compile-time and unit verification that Layer 2 headers stay strictly decoupled from Layer 3 (survey.h)
// and ESP-IDF / FreeRTOS / LovyanGFX dependencies.
#include "fps_meter.h"
#include "frame_profiler.h"
#include "geom.h"
#include "noise.h"
#include "platform_mem.h"
#include "raster.h"
#include "scene.h"
#include "touch_drag.h"

#ifdef FAR_DAYLIGHT_SURVEY_HEADER
#error "Layer 2 headers must not include survey.h"
#endif

#include <cassert>
#include <cmath>
#include <cstring>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

int main()
{
    using namespace far_daylight;

    // 1. Verify Layer 2 geometry and camera projection without survey.h.
    const SectorPos origin{{0, 0, 0}, {0.0f, 0.0f, 0.0f}};
    const SectorPos ahead = origin + Vec{0.0f, 0.0f, 100.0f};
    const scene::Camera cam{origin, {0.0f, 0.0f, 1.0f}, {1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}};
    const scene::Point pt = cam.project(ahead);
    assert(pt.x == width / 2 && pt.y == height / 2 && std::abs(pt.depth - 100.0f) < 0.01f);
    assert(!scene::sphereBounds({0.0f, 0.0f, 100.0f}, 10.0f).empty());
    assert(std::isfinite(procedural::noise({1.5f, 2.5f, 3.5f}, 42u)));

    // 2. Verify Layer 2 platform memory helpers on host.
    void* pInternal = scene::allocInternal(128);
    void* pPsram = scene::allocPsram(256);
    void* pStrict = scene::allocPsramStrict(512);
    assert(pInternal != nullptr && pPsram != nullptr && pStrict != nullptr);
    std::memset(pInternal, 0x5a, 128);
    std::memset(pPsram, 0xa5, 256);
    std::memset(pStrict, 0x3c, 512);
    scene::freeBuffer(pInternal);
    scene::freeBuffer(pPsram);
    scene::freeBuffer(pStrict);
    scene::freeBuffer(nullptr);

    // 3. Verify game-agnostic TouchDrag viewport origin tracking and silence expiration.
    TouchDrag drag;
    const auto outside = drag.update({true, 10, 10}, 1000, false);
    assert(!outside.active && outside.dx == 0 && outside.dy == 0);
    const auto slidIn = drag.update({true, 100, 100}, 7000, true);
    assert(!slidIn.active);
    const auto released = drag.update({false, 0, 0}, 13000, false);
    assert(!released.active);

    const auto began = drag.update({true, 100, 180}, 20000, true);
    assert(began.active && began.dx == 0 && began.dy == 0 && began.isActive(20000));
    const auto moved = drag.update({true, 176, 144}, 80000, true);
    assert(moved.active && moved.dx == 76 && moved.dy == 36);
    assert(moved.isActive(80000 + waveshare_amoled::touchSilenceUs));
    assert(!moved.isActive(80000 + waveshare_amoled::touchSilenceUs + 1));

    // 4. Verify RenderProfile elapsedUs clamping and FrameProfiler accumulation/formatting.
    assert(scene::RenderProfile::elapsedUs(100, 100) == 0u);
    assert(scene::RenderProfile::elapsedUs(200, 100) == 0u);
    assert(scene::RenderProfile::elapsedUs(100, 1500) == 1400u);

    FrameProfiler profiler;
    char buf[256];
    profiler.formatCadence(buf, sizeof(buf), 0, {});
    assert(std::string(buf).find("fps=0.0 n=0") != std::string::npos);
    profiler.formatStages(buf, sizeof(buf));
    assert(std::strcmp(buf, "stages[none]") == 0);

    FrameSample atmo{};
    atmo.waitUs = 1000;
    atmo.stepUs = 500;
    atmo.renderUs = 28000;
    atmo.hudUs = 200;
    atmo.render.mode = scene::RenderProfile::Mode::atmospheric;
    atmo.render.terrainUs = 8000;
    atmo.render.commUs = 3000;
    atmo.render.skyUs = 1000;
    atmo.render.bandReplayUs = 14000;
    atmo.render.fadeUs = 2000;
    atmo.render.workerBands[0] = 14;
    atmo.render.workerBands[1] = 6;
    profiler.recordFrame(atmo);
    profiler.formatStages(buf, sizeof(buf));
    assert(std::strcmp(buf, "atmo[terr=8.0 comm=3.0 sky=1.0 band=14.0 fade=2.0]ms") == 0);

    FrameSample space{};
    space.waitUs = 3000;
    space.stepUs = 700;
    space.renderUs = 34000;
    space.hudUs = 400;
    space.render.mode = scene::RenderProfile::Mode::space;
    space.render.prepareMapsUs = 4000;
    space.render.spaceSetupUs = 2000;
    space.render.bandReplayUs = 18000;
    space.render.fadeUs = 1000;
    space.render.workerBands[0] = 10;
    space.render.workerBands[1] = 10;
    {
        FrameProfiler spaceOnly;
        spaceOnly.recordFrame(space);
        spaceOnly.formatStages(buf, sizeof(buf));
        assert(std::strcmp(buf, "space[prep=4.0 setup=2.0 band=18.0 fade=1.0]ms") == 0);
    }
    profiler.recordFrame(space);

    FrameSample cloud{};
    cloud.render.mode = scene::RenderProfile::Mode::cloudOpaque;
    profiler.recordFrame(cloud);

    assert(profiler.frames() == 3u);
    assert(profiler.spaceFrames() == 1u);
    assert(profiler.atmoFrames() == 1u);
    assert(profiler.cloudOpaqueFrames() == 1u);
    assert(profiler.directFallbackFrames() == 0u);
    assert(profiler.core0Bands() == 16u);
    assert(profiler.core1Bands() == 24u);
    assert(profiler.renderMaxUs() == 34000u);
    assert(profiler.waitMaxUs() == 3000u);

    PresentStats present{150u, 2940000u, 20500u};
    profiler.formatCadence(buf, sizeof(buf), 5000000, present);
    const std::string cadence(buf);
    assert(cadence.find("fps=30.0") != std::string::npos);
    assert(cadence.find("n=3(s=1,a=1,c=1,fb=0)") != std::string::npos);
    assert(cadence.find("pres=19.6/20.5ms") != std::string::npos);
    assert(cadence.find("c0=16/40(40%)") != std::string::npos);

    profiler.formatStages(buf, sizeof(buf));
    const std::string stages(buf);
    assert(stages.find("atmo[terr=8.0 comm=3.0 sky=1.0 band=14.0 fade=2.0]") != std::string::npos);
    assert(stages.find("space[prep=4.0 setup=2.0 band=18.0 fade=1.0]") != std::string::npos);

    const MemorySnapshot mem{45056u, 61440u, 32768u, 5976004u, 864u, 2956u, 1332u, 1120u};
    FrameProfiler::formatMemory(buf, sizeof(buf), mem);
    const std::string memStr(buf);
    assert(memStr == "mem dma_blk=45056 fi=61440 mi=32768 psram=5976004 hwm[m=864 r=2956 d=1332 t=1120]");

    profiler.reset();
    assert(profiler.frames() == 0u && profiler.core0Bands() == 0u && profiler.core1Bands() == 0u);

    // 5. Verify Layer 2 BandPostOp, fused SRAM blend-and-swap, clipped crosshair, and swapped fallback parity.
    static_assert(std::is_trivially_copyable_v<scene::BandPostOp>, "BandPostOp must stay POD");
    constexpr int bandPixels = width * scene::bandHeight;
    alignas(4) std::uint16_t srcBand[bandPixels + 3]{};
    alignas(4) std::uint16_t dstAligned[bandPixels + 3]{};
    alignas(4) std::uint16_t dstSwapped[bandPixels + 3]{};
    // Mix repeated runs (empty sky, flat fills), edge RGB565 values, and varying Gouraud pixels.
    for (int i = 0; i < bandPixels + 3; ++i) {
        if (i < 64) srcBand[i] = 0x0000u;
        else if (i < 128) srcBand[i] = 0xffffu;
        else if (i < 256) srcBand[i] = 0x8410u;
        else srcBand[i] = static_cast<std::uint16_t>((i * 257u + 19u) & 0xffffu);
    }

    const scene::Color targets[]{{208, 130, 96}, {16, 20, 34}, {0, 0, 0}, {255, 255, 255}};
    for (const auto target : targets) {
        const std::uint32_t targetPacked = scene::expandRgb565(scene::packNative(target));
        for (int weight = 0; weight <= 32; ++weight) {
            scene::copyBandBlendedSwappedImpl(dstAligned, srcBand, bandPixels, targetPacked, weight);
            for (int i = 0; i < bandPixels; ++i) {
                const std::uint16_t expected =
                    scene::blendPixelPacked(__builtin_bswap16(srcBand[i]), targetPacked, weight);
                assert(dstAligned[i] == expected);
            }
            // Also verify unaligned + odd pixel count fallback path.
            scene::copyBandBlendedSwappedImpl(dstAligned + 1, srcBand + 1, 77, targetPacked, weight);
            for (int i = 0; i < 77; ++i) {
                const std::uint16_t expected =
                    scene::blendPixelPacked(__builtin_bswap16(srcBand[i + 1]), targetPacked, weight);
                assert(dstAligned[i + 1] == expected);
            }
            // Verify applySwappedBlend matches copyBandBlendedSwappedImpl identically.
            scene::copyBandSwappedImpl(dstSwapped, srcBand, bandPixels);
            scene::applySwappedBlend(dstSwapped, bandPixels, targetPacked, static_cast<std::uint8_t>(weight));
            if (weight == 0) {
                scene::copyBandSwappedImpl(dstAligned, srcBand, bandPixels);
            } else {
                scene::copyBandBlendedSwappedImpl(dstAligned, srcBand, bandPixels, targetPacked, weight);
            }
            assert(std::memcmp(dstSwapped, dstAligned, sizeof(std::uint16_t) * bandPixels) == 0);
        }
    }

    // Verify per-band clipped crosshair equals full-frame crosshair across all 20 bands (including band 9/10 split).
    scene::BandPostOp reticleOp{};
    reticleOp.crosshairPixel = scene::pixel({197, 222, 226});
    reticleOp.crosshairX = static_cast<std::int16_t>(width / 2);
    reticleOp.crosshairY = static_cast<std::int16_t>(height / 2);
    reticleOp.crosshairRadius = 6u;
    std::vector<std::uint16_t> fullCross(width * height, 0x1234u);
    std::vector<std::uint16_t> bandedCross(width * height, 0x1234u);
    scene::applyCrosshairRange(fullCross.data(), 0, height, reticleOp);
    for (int b = 0; b < scene::bandCount; ++b) {
        const int y0 = b * scene::bandHeight;
        scene::applyCrosshairRange(bandedCross.data() + y0 * width, y0, y0 + scene::bandHeight, reticleOp);
    }
    assert(bandedCross == fullCross);
    int reticlePixels = 0;
    for (std::uint16_t p : fullCross) {
        if (p == reticleOp.crosshairPixel) ++reticlePixels;
    }
    assert(reticlePixels == 25);

    // Verify empty/negative counts and out-of-range weight clamping are safe no-ops / clamped cleanly.
    {
        alignas(4) std::uint16_t sentinel[4]{0xaaaa, 0xbbbb, 0xcccc, 0xdddd};
        alignas(4) std::uint16_t copyBuf[4]{0x1111, 0x2222, 0x3333, 0x4444};
        scene::copyBandSwappedImpl(sentinel, copyBuf, 0);
        scene::copyBandSwappedImpl(sentinel, copyBuf, -4);
        scene::copyBandBlendedSwappedImpl(sentinel, copyBuf, 0, scene::expandRgb565(0xffffu), 16);
        scene::copyBandBlendedSwappedImpl(sentinel, copyBuf, -4, scene::expandRgb565(0xffffu), 16);
        assert(sentinel[0] == 0xaaaa && sentinel[1] == 0xbbbb && sentinel[2] == 0xcccc && sentinel[3] == 0xdddd);
        const std::uint32_t tgt = scene::expandRgb565(scene::packNative({208, 130, 96}));
        scene::copyBandBlendedSwappedImpl(sentinel, copyBuf, 4, tgt, -5);
        for (int i = 0; i < 4; ++i) assert(sentinel[i] == __builtin_bswap16(copyBuf[i]));
        scene::copyBandBlendedSwappedImpl(sentinel, copyBuf, 4, tgt, 40);
        const std::uint16_t solid = __builtin_bswap16(scene::compactRgb565(tgt));
        for (int i = 0; i < 4; ++i) assert(sentinel[i] == solid);
    }

    // Verify viewport-edge and off-screen crosshair clipping, plus applySwappedPostOp blend-then-crosshair ordering.
    scene::BandPostOp cornerOp{};
    cornerOp.crosshairPixel = scene::pixel({255, 255, 255});
    cornerOp.crosshairX = 0;
    cornerOp.crosshairY = 0;
    cornerOp.crosshairRadius = 6u;
    std::vector<std::uint16_t> cornerBuf(width * scene::bandHeight, 0u);
    scene::applyCrosshairRange(cornerBuf.data(), 0, scene::bandHeight, cornerOp);
    assert(cornerBuf[0] == cornerOp.crosshairPixel && cornerBuf[6] == cornerOp.crosshairPixel &&
           cornerBuf[7] == 0u && cornerBuf[6 * width] == cornerOp.crosshairPixel &&
           cornerBuf[7 * width] == 0u);

    // Bottom-right corner inside the final band (y in [height - bandHeight, height)).
    cornerOp.crosshairX = static_cast<std::int16_t>(width - 1);
    cornerOp.crosshairY = static_cast<std::int16_t>(height - 1);
    std::fill(cornerBuf.begin(), cornerBuf.end(), 0u);
    scene::applyCrosshairRange(cornerBuf.data(), height - scene::bandHeight, height, cornerOp);
    const int lastRow = scene::bandHeight - 1;
    assert(cornerBuf[lastRow * width + (width - 1)] == cornerOp.crosshairPixel &&
           cornerBuf[lastRow * width + (width - 7)] == cornerOp.crosshairPixel &&
           cornerBuf[lastRow * width + (width - 8)] == 0u &&
           cornerBuf[(lastRow - 6) * width + (width - 1)] == cornerOp.crosshairPixel &&
           cornerBuf[(lastRow - 7) * width + (width - 1)] == 0u);

    // Completely off-screen crosshairs leave band untouched.
    std::fill(cornerBuf.begin(), cornerBuf.end(), 0x5555u);
    for (const auto& [ox, oy] : std::array<std::pair<int, int>, 4>{{{-20, 4}, {width + 20, 4}, {16, -20}, {16, height + 20}}}) {
        cornerOp.crosshairX = static_cast<std::int16_t>(ox);
        cornerOp.crosshairY = static_cast<std::int16_t>(oy);
        scene::applyCrosshairRange(cornerBuf.data(), 0, scene::bandHeight, cornerOp);
    }
    for (std::uint16_t p : cornerBuf) assert(p == 0x5555u);

    // applySwappedPostOp with weight == 32 fills solid cloud color and leaves crosshair unfaded on top.
    scene::BandPostOp solidWithReticle{};
    solidWithReticle.blendTargetPacked = scene::expandRgb565(scene::packNative({200, 137, 109}));
    solidWithReticle.blendWeight = 32u;
    solidWithReticle.crosshairPixel = scene::pixel({197, 222, 226});
    solidWithReticle.crosshairX = 16;
    solidWithReticle.crosshairY = 8;
    solidWithReticle.crosshairRadius = 6u;
    std::fill(cornerBuf.begin(), cornerBuf.end(), 0x1234u);
    scene::applySwappedPostOp(cornerBuf.data(), 0, scene::bandHeight, solidWithReticle);
    const std::uint16_t expectedSolid = __builtin_bswap16(scene::compactRgb565(solidWithReticle.blendTargetPacked));
    assert(cornerBuf[0] == expectedSolid);
    assert(cornerBuf[8 * width + 16] == solidWithReticle.crosshairPixel);
    assert(cornerBuf[8 * width + 10] == solidWithReticle.crosshairPixel);
    assert(cornerBuf[8 * width + 22] == solidWithReticle.crosshairPixel);
    assert(cornerBuf[2 * width + 16] == solidWithReticle.crosshairPixel);
    assert(cornerBuf[14 * width + 16] == solidWithReticle.crosshairPixel);
    return 0;
}
