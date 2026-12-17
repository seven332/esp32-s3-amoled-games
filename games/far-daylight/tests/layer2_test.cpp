// Compile-time and unit verification that Layer 2 headers stay strictly decoupled from Layer 3 (survey.h)
// and ESP-IDF / FreeRTOS / LovyanGFX dependencies.
#include "fps_meter.h"
#include "frame_profiler.h"
#include "geom.h"
#include "noise.h"
#include "platform_mem.h"
#include "qspi_panel_plan.h"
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

    // 6. Verify Layer 1 QSPI panel planner: CO5300 framing, dynamic DMA bounce tiers, and strip partitioning.
    {
        namespace qspi = far_daylight::runtime::qspi;

        // Standalone USB headroom (~140 KiB free, 100 KiB largest) picks all 4 tiers starting at 32 rows (24 KiB).
        const auto usbTiers = qspi::collectBounceTiers(384, 320, 140u * 1024u, 100u * 1024u);
        assert(usbTiers.count == 4u);
        assert(usbTiers.items[0].rows == 32 && usbTiers.items[0].bytes == 24576u);
        assert(usbTiers.items[1].rows == 20 && usbTiers.items[1].bytes == 15360u);
        assert(usbTiers.items[2].rows == 16 && usbTiers.items[2].bytes == 12288u);
        assert(usbTiers.items[3].rows == 8 && usbTiers.items[3].bytes == 6144u);

        // Tight EspHub OTA headroom (~46 KiB free, 12 KiB largest) picks only 8-row tier (2x6 KiB + 28 KiB reserve <= 46 KiB).
        const auto otaTiers = qspi::collectBounceTiers(384, 320, 46u * 1024u, 12u * 1024u);
        assert(otaTiers.count == 1u);
        assert(otaTiers.items[0].rows == 8 && otaTiers.items[0].bytes == 6144u);

        // Fragmented heap (100 KiB free total, 14 KiB largest block) skips 24 KiB and 15 KiB, starts at 16 rows (12 KiB).
        const auto fragTiers = qspi::collectBounceTiers(384, 320, 100u * 1024u, 14u * 1024u);
        assert(fragTiers.count == 2u);
        assert(fragTiers.items[0].rows == 16 && fragTiers.items[0].bytes == 12288u);
        assert(fragTiers.items[1].rows == 8 && fragTiers.items[1].bytes == 6144u);

        // Insufficient DMA headroom falls back cleanly (0 tiers -> sync LovyanGFX).
        assert(qspi::collectBounceTiers(384, 320, 36u * 1024u, 36u * 1024u).empty());
        assert(qspi::collectBounceTiers(384, 320, 100u * 1024u, 4096u).empty());
        assert(qspi::collectBounceTiers(383, 320, 200u * 1024u, 100u * 1024u).empty());
        assert(qspi::collectBounceTiers(384, 320, 100u * 1024u, 100u * 1024u,
                                        std::numeric_limits<std::size_t>::max()).empty());

        // Small viewport height clamps candidate rows without duplicates.
        const auto tinyTiers = qspi::collectBounceTiers(384, 12, 140u * 1024u, 100u * 1024u);
        assert(tinyTiers.count == 2u);
        assert(tinyTiers.items[0].rows == 12 && tinyTiers.items[0].bytes == 9216u);
        assert(tinyTiers.items[1].rows == 8 && tinyTiers.items[1].bytes == 6144u);

        // minRequiredRowBytes excludes smaller tiers that cannot hold a full row of a wider overlay.
        const auto filteredTiers = qspi::collectBounceTiers(384, 320, 140u * 1024u, 100u * 1024u,
                                                            qspi::minInternalReserveBytes, 15000u);
        assert(filteredTiers.count == 2u);
        assert(filteredTiers.items[0].rows == 32 && filteredTiers.items[0].bytes == 24576u);
        assert(filteredTiers.items[1].rows == 20 && filteredTiers.items[1].bytes == 15360u);

        // Exact CO5300 CASET/RASET/RAMWR bytes for Far Daylight viewport (42, 56, 384x320, offset_x=6, offset_y=0).
        qspi::WindowCommands cmds{};
        assert(qspi::buildWindowCommands(42, 56, 384, 320, 6, 0, cmds));
        // xs = 48 (0x0030), xe = 431 (0x01AF), ys = 56 (0x0038), ye = 375 (0x0177).
        const std::array<std::uint8_t, 8> expectedCaset{0x02u, 0x00u, 0x2Au, 0x00u, 0x00u, 0x30u, 0x01u, 0xAFu};
        const std::array<std::uint8_t, 8> expectedRaset{0x02u, 0x00u, 0x2Bu, 0x00u, 0x00u, 0x38u, 0x01u, 0x77u};
        const std::array<std::uint8_t, 4> expectedRamwr{0x32u, 0x00u, 0x2Cu, 0x00u};
        assert(cmds.caset == expectedCaset);
        assert(cmds.raset == expectedRaset);
        assert(qspi::WindowCommands::ramwr == expectedRamwr);

        // HUD (42, 376, 384x34) and FPS (184, 32, 98x18) windows succeed; odd x/width/overflow fail.
        assert(qspi::buildWindowCommands(42, 376, 384, 34, 6, 0, cmds));
        assert(qspi::buildWindowCommands(184, 32, 98, 18, 6, 0, cmds));
        assert(!qspi::buildWindowCommands(41, 56, 384, 320, 6, 0, cmds));
        assert(!qspi::buildWindowCommands(42, 56, 383, 320, 6, 0, cmds));
        assert(!qspi::buildWindowCommands(-2, 56, 384, 320, 6, 0, cmds));
        assert(!qspi::buildWindowCommands(65530, 0, 20, 10, 6, 0, cmds));

        // Verify strip coverage, 4B alignment, <= bounceBytes, and ping-pong slot alternation across all 3 surfaces.
        auto verifyPlan = [](int w, int h, std::size_t bounceBytes, int expectedStrips) {
            const qspi::StripPlanner plan(w, h, bounceBytes);
            assert(plan.valid());
            assert(plan.stripCount() == expectedStrips);
            assert(plan.totalBytes() == static_cast<std::size_t>(w) * static_cast<std::size_t>(h) * 2u);
            std::size_t coveredBytes = 0;
            int coveredRows = 0;
            for (int i = 0; i < plan.stripCount(); ++i) {
                const auto s = plan.strip(i);
                assert(s.rowStart == coveredRows);
                assert(s.rowCount > 0);
                assert(s.byteOffset == coveredBytes);
                assert(s.byteLength == static_cast<std::size_t>(s.rowCount) * static_cast<std::size_t>(w) * 2u);
                assert(s.byteLength <= bounceBytes && s.byteLength <= qspi::maxSingleTransferBytes);
                assert((s.byteLength & 3u) == 0u);
                assert(s.slot == (i & 1));
                coveredRows += s.rowCount;
                coveredBytes += s.byteLength;
            }
            assert(coveredRows == h);
            assert(coveredBytes == plan.totalBytes());
            assert(plan.strip(-1).byteLength == 0u);
            assert(plan.strip(plan.stripCount()).byteLength == 0u);
        };
        verifyPlan(384, 320, 24576u, 10);
        verifyPlan(384, 320, 15360u, 16);
        verifyPlan(384, 320, 12288u, 20);
        verifyPlan(384, 320, 6144u, 40);
        verifyPlan(384, 34, 24576u, 2);
        verifyPlan(384, 34, 6144u, 5);
        verifyPlan(98, 18, 6144u, 1);
        verifyPlan(98, 18, 24576u, 1);
        // Reject too-small bounce buffer or odd width.
        assert(!qspi::StripPlanner(384, 320, 512u).valid());
        assert(!qspi::StripPlanner(383, 320, 24576u).valid());
    }
    return 0;
}
