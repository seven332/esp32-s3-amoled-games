// Compile-time and unit verification that Layer 2 headers stay strictly decoupled from Layer 3 (survey.h)
// and ESP-IDF / FreeRTOS / LovyanGFX dependencies.
#include "fps_meter.h"
#include "frame_profiler.h"
#include "geom.h"
#include "noise.h"
#include "parallel_executor.h"
#include "platform_mem.h"
#include "qspi_panel_plan.h"
#include "raster.h"
#include "runtime_stats.h"
#include "scene.h"
#include "touch_drag.h"

#ifdef FAR_DAYLIGHT_SURVEY_HEADER
#error "Layer 2 headers must not include survey.h"
#endif

#include <atomic>
#include <cassert>
#include <cmath>
#include <cstring>
#include <limits>
#include <memory>
#include <string>
#include <thread>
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
    // Verify singularity-free sphereBounds: off-axis z <= r rejection, grazing clip, inside-sphere, and pixel soundness.
    {
        // A-WALK overhead sun case (z < haloR, ~24 deg above top frustum): must reject cleanly instead of full screen.
        assert(scene::sphereBounds({6025.0f, 13985.0f, 3677.0f}, 3774.0f).empty());
        // Symmetric off-axis z <= r rejections (left, right, bottom, negative z).
        assert(scene::sphereBounds({-14000.0f, 0.0f, 2000.0f}, 3500.0f).empty());
        assert(scene::sphereBounds({14000.0f, 0.0f, -1500.0f}, 3500.0f).empty());
        assert(scene::sphereBounds({0.0f, -14000.0f, 1000.0f}, 3500.0f).empty());
        // Behind near plane and non-positive radius.
        assert(scene::sphereBounds({0.0f, 0.0f, -10.0f}, 10.0f).empty());
        assert(scene::sphereBounds({0.0f, 0.0f, 100.0f}, 0.0f).empty());
        assert(scene::sphereBounds({0.0f, 0.0f, 100.0f}, -5.0f).empty());
        // Camera inside sphere returns full viewport.
        const auto inside = scene::sphereBounds({1.0f, -2.0f, 3.0f}, 10.0f);
        assert(inside.left == 0 && inside.top == 0 && inside.right == width && inside.bottom == height);
        // Grazing z <= r sphere on top edge must return a tight strip, not full screen.
        const auto grazingTop = scene::sphereBounds({0.0f, 4150.0f, 2400.0f}, 2600.0f);
        assert(!grazingTop.empty() && grazingTop.top == 0 && grazingTop.bottom < height / 2);

        // Exhaustive ray-sphere soundness check across forward, straddling (-r < z <= r), corner, and grazing spheres.
        const struct SphereCase { Vec c; float r; } cases[]{
            {{0.0f, 0.0f, 50.0f}, 10.0f},
            {{60.0f, 40.0f, 80.0f}, 30.0f},
            {{-90.0f, -60.0f, 70.0f}, 50.0f},
            {{797.6f, 0.0f, 406.0f}, 532.48f},
            {{-797.6f, 200.0f, 406.0f}, 532.48f},
            {{0.0f, 4150.0f, 2400.0f}, 2600.0f},
            {{6025.0f, 13985.0f, 3677.0f}, 3774.0f},
            {{-104.0f, 10886.0f, 2460.0f}, 2639.0f},
            {{1200.0f, 0.0f, -200.0f}, 900.0f},
            {{0.0f, -900.0f, -100.0f}, 700.0f},
            {{350.0f, 300.0f, 100.0f}, 400.0f},
            {{-350.0f, -300.0f, 0.0f}, 420.0f},
            {{500.0f, 0.0f, -499.0f}, 500.0f},
        };
        for (const auto& sc : cases) {
            const auto box = scene::sphereBounds(sc.c, sc.r);
            const float term = sc.r * sc.r - dot(sc.c, sc.c);
            for (int y = 0; y < height; ++y) {
                for (int x = 0; x < width; ++x) {
                    if (x >= box.left && x < box.right && y >= box.top && y < box.bottom) continue;
                    const Vec ray = scene::rayAt(static_cast<float>(x) + 0.5f, static_cast<float>(y) + 0.5f);
                    const float d = dot(ray, sc.c);
                    const bool hit = (d > 0.0f) && (d * d + term * dot(ray, ray) >= 0.0f);
                    assert(!hit);
                }
            }
        }
    }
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
    atmo.render.bandTris = 420;
    atmo.render.bandPreparedGouraud = 412;
    atmo.render.bandGouraudFallbacks = 3;
    atmo.render.bandNodes = 980;
    atmo.render.bandCommTris = 140;
    atmo.render.bandCommNodes = 260;
    atmo.render.bandMists = 18;
    profiler.recordFrame(atmo);
    profiler.formatStages(buf, sizeof(buf));
    assert(std::strcmp(buf,
        "atmo[terr=8.0 comm=3.0 sky=1.0 band=14.0 fade=2.0]ms q[t=420 p=412 fb=3 n=980 c=140 cn=260 m=18]") == 0);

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
    assert(profiler.renderMaxFrame() == 1u);
    assert(profiler.droppedFrames() == 1u);
    assert(profiler.renderP95Us() == 34000u);
    assert(profiler.waitMaxUs() == 3000u);

    PresentStats present{150u, 2940000u, 20500u};
    profiler.formatCadence(buf, sizeof(buf), 5000000, present);
    const std::string cadence(buf);
    assert(cadence.find("fps=30.0") != std::string::npos);
    assert(cadence.find("n=3(s=1,a=1,c=1,fb=0)") != std::string::npos);
    assert(cadence.find("p95=34.0ms drop=1") != std::string::npos);
    assert(cadence.find("pres=19.6/20.5ms") != std::string::npos);
    assert(cadence.find("c0=16/40(40%)") != std::string::npos);

    // Verify 256-bin latency histogram p95 accuracy, drop threshold (33333 us), renderMaxFrame,
    // and formatBenchRow PASS/FAIL thresholds.
    {
        FrameProfiler hist;
        assert(hist.renderP95Us() == 0u && hist.droppedFrames() == 0u && hist.renderMaxFrame() == 0u);
        assert(hist.windowFps(0) == 0.0 && hist.windowFps(1000000) == 0.0);
        assert(!hist.benchPassed(1000000, 30.0f, 40.0f));

        // 95 frames at 20.0 ms (not dropped) + 5 frames at 38.0 ms (dropped; first max at frame 95).
        FrameSample s{};
        s.render.mode = scene::RenderProfile::Mode::atmospheric;
        s.render.workerBands[0] = 10;
        s.render.workerBands[1] = 10;
        for (int i = 0; i < 95; ++i) {
            s.renderUs = (i == 0) ? 33333u : 20000u; // 33333 us is exact 30 FPS boundary (not dropped)
            hist.recordFrame(s);
        }
        assert(hist.droppedFrames() == 0u);
        for (int i = 0; i < 5; ++i) {
            s.renderUs = 38000u;
            hist.recordFrame(s);
        }
        assert(hist.frames() == 100u);
        assert(hist.droppedFrames() == 5u);
        assert(hist.renderMaxUs() == 38000u);
        assert(hist.renderMaxFrame() == 95u);
        // 95th of 100 samples is 33333 us (bin 130 -> upper 33536 us).
        assert(hist.renderP95Us() >= 33280u && hist.renderP95Us() <= 33536u);

        // Clean distribution: 95 @ 20000 us + 5 @ 38000 us -> p95 in [20000, 20256].
        hist.reset();
        for (int i = 0; i < 95; ++i) {
            s.renderUs = 20000u;
            hist.recordFrame(s);
        }
        for (int i = 0; i < 5; ++i) {
            s.renderUs = 38000u;
            hist.recordFrame(s);
        }
        assert(hist.renderP95Us() >= 20000u && hist.renderP95Us() <= 20256u);
        assert(hist.renderMaxFrame() == 95u);

        // One more slow frame (94 @ 20000, 6 @ 38000) pushes 95th percentile into the 38000 us bin (clamped to max).
        FrameProfiler hist2;
        for (int i = 0; i < 94; ++i) {
            s.renderUs = 20000u;
            hist2.recordFrame(s);
        }
        for (int i = 0; i < 6; ++i) {
            s.renderUs = 38000u;
            hist2.recordFrame(s);
        }
        assert(hist2.renderP95Us() == 38000u);
        assert(hist2.droppedFrames() == 6u);

        // Overflow bin (> 65.5 ms) stays bounded while renderMaxUs tracks exact spike and benchPassed fails.
        FrameProfiler over;
        s.renderUs = 80000u;
        over.recordFrame(s);
        assert(over.renderMaxUs() == 80000u && over.renderMaxFrame() == 0u && over.droppedFrames() == 1u);
        assert(over.renderP95Us() == 65536u);

        const PresentStats laggingPres{98u, 1274000u, 14500u}; // async presenter may trail by 1-2 in-flight frames
        assert(std::abs(hist.windowFps(3200000) - 31.25) < 1e-6);
        assert(hist.benchPassed(3200000, 30.0f, 40.0f)); // 31.25 FPS (100/3.2s), max 38.0 ms -> PASS
        assert(!hist.benchPassed(3500000, 30.0f, 40.0f)); // 28.57 FPS < 30.0 -> FAIL
        assert(!hist.benchPassed(3200000, 30.0f, 35.0f)); // max 38.0 > 35.0 -> FAIL
        assert(!hist.benchPassed(0, 30.0f, 40.0f));

        hist.formatBenchRow(buf, sizeof(buf), "A-WALK", 3200000, laggingPres, 29400u, 30.0f, 40.0f);
        const std::string passRow(buf);
        assert(passRow.find("BENCH_SCENE A-WALK") != std::string::npos);
        assert(passRow.find(" PASS ") != std::string::npos);
        assert(passRow.find(",fb=0)") != std::string::npos);
        assert(passRow.find("fps=31.2") != std::string::npos || passRow.find("fps=31.3") != std::string::npos);
        assert(passRow.find("@f95") != std::string::npos);
        assert(passRow.find("cold=29.4ms") != std::string::npos);
        assert(passRow.find("drop=5") != std::string::npos);
        assert(passRow.find("pres=13.0ms") != std::string::npos);

        hist.formatBenchRow(buf, sizeof(buf), "A-WALK", 3500000, laggingPres, 29400u, 30.0f, 40.0f);
        assert(std::string(buf).find(" FAIL ") != std::string::npos);
    }

    profiler.formatStages(buf, sizeof(buf));
    const std::string stages(buf);
    assert(stages.find("atmo[terr=8.0 comm=3.0 sky=1.0 band=14.0 fade=2.0]ms q[t=420 p=412 fb=3 n=980 c=140 cn=260 m=18]") != std::string::npos);
    assert(stages.find("space[prep=4.0 setup=2.0 band=18.0 fade=1.0]") != std::string::npos);

    // Verify RenderProfile::reset preserves maxBakeUs and peak queue counters track maximum across frames.
    scene::RenderProfile resetCheck{};
    resetCheck.bandTris = 999;
    resetCheck.reset(nullptr, 4500u);
    assert(resetCheck.maxBakeUs == 4500u && resetCheck.bandTris == 0u);

    FrameProfiler peakProf;
    FrameSample a1 = atmo;
    a1.render.bandTris = 300;
    a1.render.bandCommTris = 200;
    peakProf.recordFrame(a1);
    FrameSample a2 = atmo;
    a2.render.bandTris = 500;
    a2.render.bandCommTris = 100;
    peakProf.recordFrame(a2);
    peakProf.formatStages(buf, sizeof(buf));
    assert(std::string(buf).find("q[t=500 p=412 fb=3 n=980 c=200 cn=260 m=18]") != std::string::npos);

    // Verify Layer 2 runtime HUD bottom-row throttle helper (args: drawn, topChg, botChg, nowUs, lastDrawUs).
    assert(runtime::shouldRefreshHud(false, false, false, 0, 0));
    assert(!runtime::shouldRefreshHud(true, false, false, 500000, 0));
    assert(runtime::shouldRefreshHud(true, true, false, 100001, 100000));
    assert(!runtime::shouldRefreshHud(true, false, true, 100000 + runtime::defaultHudBottomIntervalUs - 1, 100000));
    assert(runtime::shouldRefreshHud(true, false, true, 100000 + runtime::defaultHudBottomIntervalUs, 100000));
    assert(!runtime::shouldRefreshHud(true, false, true, 150000, 200000)); // monotonic clamp

    // Verify adjacent-sector Sterbenz-exact float fast path in offsetAxis matches double reference.
    {
        const float samples[] = {-halfSector + 0.125f, -halfSector + 31.75f, -12.5f, 0.0f, 19.25f,
                                 halfSector - 31.75f, halfSector - 0.125f};
        for (float ax : samples) {
            for (float bx : samples) {
                for (std::int64_t ds : {-2LL, -1LL, 0LL, 1LL, 2LL}) {
                    const SectorPos a{{ds, 0, 0}, {ax, 0.0f, 0.0f}};
                    const SectorPos b{{0, 0, 0}, {bx, 0.0f, 0.0f}};
                    const Vec diff = a - b;
                    const double ref = static_cast<double>(ds) * static_cast<double>(sectorSize) +
                                       (static_cast<double>(ax) - static_cast<double>(bx));
                    const double tol = (std::abs(ds) <= 1) ? 0.02 : 0.1;
                    assert(std::abs(static_cast<double>(diff.x) - ref) <= tol);
                }
            }
        }
    }

    // Verify fastRecipPos and fastRecipSigned accuracy across wide magnitudes.
    for (float x : {1e-4f, 0.25f, 1.0f, 2.5f, 151.0f, 320.0f, 1234.5f, 1e5f, 1e7f}) {
        const float expected = 1.0f / x;
        const float actual = fastRecipPos(x);
        assert(std::abs(actual - expected) <= expected * 2e-5f);
        assert(std::abs(fastRecipSigned(x) - expected) <= expected * 2e-5f);
        assert(std::abs(fastRecipSigned(-x) - (-expected)) <= expected * 2e-5f);
    }

    // Verify wrapAngleRad / wrapUnitPhase bit-level reduction across negative, 4096 s seam,
    // real NVS-persisted clocks (31466.5 s), and extreme clocks up to 1e12 s.
    {
        constexpr double twoPiD = 6.28318530717958647692;
        const double clocks[] = {
            -12.5, -0.08, -0.0, 0.0, 1e-6, 3.25, 1024.5, 4095.9, 4096.0, 31466.5,
            100000.25, 1e6, 1e9, 1e11, 1e12
        };
        const float rates[] = {-5.8f, -0.44f, -0.0001f, 0.0f, 1e-5f, 0.042f, 0.11f, 2.8f, 10.5f};
        const float offsets[] = {-0.75f, 0.0f, 1.5f, 5.9f};
        for (double clk : clocks) {
            for (float rate : rates) {
                for (float off : offsets) {
                    const float ang = wrapAngleRad(clk, rate, off);
                    assert(ang >= 0.0f && ang < 6.28318531f);
                    double refA = std::fmod(static_cast<double>(off) + clk * static_cast<double>(rate), twoPiD);
                    if (refA < 0.0) refA += twoPiD;
                    const double errA = std::min(std::abs(static_cast<double>(ang) - refA),
                                                 twoPiD - std::abs(static_cast<double>(ang) - refA));
                    assert(errA < (std::abs(clk) <= 1e9 ? 2e-5 : 2e-3));

                    const float u = wrapUnitPhase(clk, rate, off);
                    assert(u >= 0.0f && u < 1.0f);
                    double refU = std::fmod(clk * static_cast<double>(rate) + static_cast<double>(off), 1.0);
                    if (refU < 0.0) refU += 1.0;
                    const double errU = std::min(std::abs(static_cast<double>(u) - refU),
                                                 1.0 - std::abs(static_cast<double>(u) - refU));
                    assert(errU < (std::abs(clk) <= 1e9 ? 1e-5 : 1e-3));
                }
            }
        }
        // Verify exact Q66 constant (0xa2f9836e4e44152a) at the upper fast-path boundary (fracBits = 98).
        {
            const float ang = wrapAngleRad(std::ldexp(1.999999999999, 43), 1.999999f, 0.0f);
            assert(std::abs(ang - 2.95141393f) < 1e-6f);
        }
        // Verify IEEE-754 special operands (including 0 * Inf and 0 * NaN) match the FP64 fallback.
        {
            const double infD = std::numeric_limits<double>::infinity();
            const double nanD = std::numeric_limits<double>::quiet_NaN();
            const float infF = std::numeric_limits<float>::infinity();
            const float nanF = std::numeric_limits<float>::quiet_NaN();
            assert(std::isnan(wrapAngleRad(0.0, infF, 0.5f)));
            assert(std::isnan(wrapAngleRad(0.0, nanF, 0.5f)));
            assert(std::isnan(wrapAngleRad(infD, 0.0f, 0.5f)));
            assert(std::isnan(wrapAngleRad(nanD, 0.0f, 0.5f)));
            assert(std::isnan(wrapAngleRad(1.0, 1.0f, nanF)));
            assert(std::isnan(wrapAngleRad(1.0, 1.0f, infF)));
            assert(std::isnan(wrapUnitPhase(0.0, infF, 0.5f)));
            assert(std::isnan(wrapUnitPhase(0.0, nanF, 0.5f)));
            assert(std::isnan(wrapUnitPhase(infD, 0.0f, 0.5f)));
            assert(std::isnan(wrapUnitPhase(nanD, 0.0f, 0.5f)));
            assert(std::isnan(wrapUnitPhase(1.0, 1.0f, nanF)));
            assert(std::isnan(wrapUnitPhase(1.0, 1.0f, infF)));
        }
        // Astronomical products (|clock * rate| >= 2^44, including fracBits <= 0) must fall back to FP64 fmod.
        for (double bigClk : {1e20, -1e20, 1e50}) {
            const float ang = wrapAngleRad(bigClk, 1.5f, 0.25f);
            assert(ang >= 0.0f && ang < 6.28318531f);
            double refA = std::fmod(0.25 + bigClk * 1.5, twoPiD);
            if (refA < 0.0) refA += twoPiD;
            const double errA = std::min(std::abs(static_cast<double>(ang) - refA),
                                         twoPiD - std::abs(static_cast<double>(ang) - refA));
            assert(errA < 1e-4);
        }
        // Step continuity across the former 4096 s cliff and at 1e11 s.
        for (double baseClk : {4095.98, 31466.5, 1e11}) {
            const float u0 = wrapUnitPhase(baseClk, 0.125f, 0.3f);
            const float u1 = wrapUnitPhase(baseClk + 0.04, 0.125f, 0.3f);
            float du = u1 - u0;
            if (du < 0.0f) du += 1.0f;
            assert(std::abs(du - 0.005f) < 1e-4f);

            const float a0 = wrapAngleRad(baseClk, 2.5f, 0.7f);
            const float a1 = wrapAngleRad(baseClk + 0.04, 2.5f, 0.7f);
            float da = a1 - a0;
            if (da < 0.0f) da += 6.28318531f;
            assert(std::abs(da - 0.10f) < 2e-4f);
        }
    }

    // Verify SWAR zero-halfword sky-row fill across all edge depth pairs.
    {
        alignas(4) std::uint16_t rowSwar[width];
        alignas(4) std::uint16_t rowRef[width];
        alignas(4) std::uint16_t zRow[width];
        const std::uint16_t edgeZ[] = {0u, 1u, 2u, 0x00ffu, 0x0100u, 0x7fffu, 0x8000u, 0x8001u, 0xfffeu, 0xffffu};
        constexpr std::size_t nz = sizeof(edgeZ) / sizeof(edgeZ[0]);
        std::size_t idx = 0;
        for (int i = 0; i < width / 2; ++i) {
            const std::uint16_t z0 = edgeZ[idx % nz];
            const std::uint16_t z1 = edgeZ[(idx / nz) % nz];
            ++idx;
            zRow[i * 2] = z0;
            zRow[i * 2 + 1] = z1;
            rowSwar[i * 2] = rowRef[i * 2] = static_cast<std::uint16_t>(0x1234u + i);
            rowSwar[i * 2 + 1] = rowRef[i * 2 + 1] = static_cast<std::uint16_t>(0x5678u + i);
        }
        const std::uint16_t skyEven = 0x3b9fu;
        const std::uint16_t skyOdd = 0x3bc0u;
        scene::fillSkyRowSwarImpl(rowSwar, zRow, skyEven, skyOdd);
        for (int x = 0; x < width; ++x) {
            if (zRow[x] == 0u) rowRef[x] = (x & 1) ? skyOdd : skyEven;
            assert(rowSwar[x] == rowRef[x]);
        }
    }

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
        for (int yBegin : {0, 1}) {
            for (int weight = 0; weight <= 128; ++weight) {
                scene::copyBandBlendedSwappedImpl(dstAligned, srcBand, bandPixels, targetPacked, weight, yBegin);
                for (int i = 0; i < bandPixels; ++i) {
                    const int y = yBegin + i / width;
                    const int x = i % width;
                    const std::uint16_t expected = __builtin_bswap16(
                        scene::blendCloudPixelNative(srcBand[i], targetPacked, static_cast<unsigned>(weight), x, y));
                    assert(dstAligned[i] == expected);
                }
                // Also verify unaligned + odd pixel count fallback path.
                scene::copyBandBlendedSwappedImpl(dstAligned + 1, srcBand + 1, 77, targetPacked, weight, yBegin);
                for (int i = 0; i < 77; ++i) {
                    const int y = yBegin + i / width;
                    const int x = i % width;
                    const std::uint16_t expected = __builtin_bswap16(
                        scene::blendCloudPixelNative(srcBand[i + 1], targetPacked, static_cast<unsigned>(weight), x, y));
                    assert(dstAligned[i + 1] == expected);
                }
                // Verify applySwappedBlend matches copyBandBlendedSwappedImpl identically.
                scene::copyBandSwappedImpl(dstSwapped, srcBand, bandPixels);
                scene::applySwappedBlend(dstSwapped, bandPixels, targetPacked, static_cast<std::uint8_t>(weight), yBegin);
                if (weight == 0) {
                    scene::copyBandSwappedImpl(dstAligned, srcBand, bandPixels);
                } else {
                    scene::copyBandBlendedSwappedImpl(dstAligned, srcBand, bandPixels, targetPacked, weight, yBegin);
                }
                assert(std::memcmp(dstSwapped, dstAligned, sizeof(std::uint16_t) * bandPixels) == 0);
            }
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
        scene::copyBandBlendedSwappedImpl(sentinel, copyBuf, 4, tgt, 140);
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

    // applySwappedPostOp with weight == 128 fills solid cloud color and leaves crosshair unfaded on top.
    scene::BandPostOp solidWithReticle{};
    solidWithReticle.blendTargetPacked = scene::expandRgb565(scene::packNative({200, 137, 109}));
    solidWithReticle.blendWeight = 128u;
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

    // 7. Verify Layer 2 ParallelExecutor::fork2, heavy-first / center-out band bijections,
    //    and lock-free dual-lane BandQueue concurrent recording under TSan.
    {
        // 7a. Band-order bijections: exact sequences for 20 bands and bijections for count in [1..32].
        for (int i = 0; i < scene::bandCount; ++i) {
            assert(scene::heavyFirstBand(i) == scene::bandCount - 1 - i);
        }
        const std::array<int, 20> expectedCenterOut{
            9, 10, 8, 11, 7, 12, 6, 13, 5, 14, 4, 15, 3, 16, 2, 17, 1, 18, 0, 19
        };
        for (int i = 0; i < scene::bandCount; ++i) {
            assert(scene::centerOutBand(i) == expectedCenterOut[static_cast<std::size_t>(i)]);
        }
        for (int n = 1; n <= 32; ++n) {
            std::vector<int> seenHeavy(static_cast<std::size_t>(n), 0);
            std::vector<int> seenCenter(static_cast<std::size_t>(n), 0);
            for (int i = 0; i < n; ++i) {
                const int hb = scene::heavyFirstBand(i, n);
                const int cb = scene::centerOutBand(i, n);
                assert(hb >= 0 && hb < n);
                assert(cb >= 0 && cb < n);
                ++seenHeavy[static_cast<std::size_t>(hb)];
                ++seenCenter[static_cast<std::size_t>(cb)];
            }
            for (int i = 0; i < n; ++i) {
                assert(seenHeavy[static_cast<std::size_t>(i)] == 1);
                assert(seenCenter[static_cast<std::size_t>(i)] == 1);
            }
        }

        // 7b. ParallelExecutor::fork2 serial fallback, null-task bypass, reverse execution, and real 2-thread TSan run.
        struct ForkTrace {
            int order[2]{};
            int step = 0;
            int aRuns = 0;
            int bRuns = 0;
        };
        ForkTrace serialTrace{};
        const scene::ParallelExecutor serialExec{};
        serialExec.fork2(
            [](void* raw) {
                auto& t = *static_cast<ForkTrace*>(raw);
                t.order[t.step++] = 1;
                ++t.aRuns;
            },
            &serialTrace,
            [](void* raw) {
                auto& t = *static_cast<ForkTrace*>(raw);
                t.order[t.step++] = 2;
                ++t.bRuns;
            },
            &serialTrace);
        assert(serialTrace.step == 2 && serialTrace.order[0] == 1 && serialTrace.order[1] == 2);
        assert(serialTrace.aRuns == 1 && serialTrace.bRuns == 1);

        // Reverse-order executor runs index 1 before index 0; null task skips run() altogether.
        int runCalls = 0;
        const scene::ParallelExecutor revExec{
            [](void* ctx, int count, scene::ParallelExecutor::TaskFn fn, void* job) {
                ++(*static_cast<int*>(ctx));
                for (int i = count - 1; i >= 0; --i) fn(job, i, i & 1);
            },
            &runCalls
        };
        ForkTrace revTrace{};
        revExec.fork2(
            [](void* raw) {
                auto& t = *static_cast<ForkTrace*>(raw);
                t.order[t.step++] = 1;
                ++t.aRuns;
            },
            &revTrace,
            [](void* raw) {
                auto& t = *static_cast<ForkTrace*>(raw);
                t.order[t.step++] = 2;
                ++t.bRuns;
            },
            &revTrace);
        assert(runCalls == 1 && revTrace.step == 2 && revTrace.order[0] == 2 && revTrace.order[1] == 1);
        int singleRun = 0;
        revExec.fork2([](void* raw) { ++(*static_cast<int*>(raw)); }, &singleRun, nullptr, nullptr);
        revExec.fork2(nullptr, nullptr, [](void* raw) { ++(*static_cast<int*>(raw)); }, &singleRun);
        assert(singleRun == 2 && runCalls == 1);

        // Real 2-thread work-stealing executor for TSan verification of fork2 and BandQueue phase isolation.
        const scene::ParallelExecutor threadedExec{
            [](void*, int count, scene::ParallelExecutor::TaskFn fn, void* job) {
                std::atomic<int> next{0};
                std::thread worker([&] {
                    for (;;) {
                        const int idx = next.fetch_add(1, std::memory_order_relaxed);
                        if (idx >= count) break;
                        fn(job, idx, 1);
                    }
                });
                for (;;) {
                    const int idx = next.fetch_add(1, std::memory_order_relaxed);
                    if (idx >= count) break;
                    fn(job, idx, 0);
                }
                worker.join();
            },
            nullptr
        };

        // 7c. Concurrent lock-free Phase-0 + Phase-1 recording into one BandQueue must match serial recording
        //     field-for-field with zero TSan data races, plus verify cache-line lane separation and independent
        //     Phase-1 triangle/node/mist overflow & reset.
        auto serialQ = std::make_unique<scene::BandQueue>();
        auto parallelQ = std::make_unique<scene::BandQueue>();
        serialQ->reset();
        parallelQ->reset();
        assert(reinterpret_cast<const char*>(&parallelQ->commTris) -
               reinterpret_cast<const char*>(&parallelQ->parallelOverflow0) >= 64);

        const scene::ParallelExecutor::ForkTaskFn emitPhase0 = [](void* raw) {
            auto& q = *static_cast<scene::BandQueue*>(raw);
            for (int i = 0; i < 160; ++i) {
                const float x0 = 12.0f + static_cast<float>((i * 23) % 280);
                const float y0 = 6.0f + static_cast<float>((i * 11) % 260);
                const float z0 = 350.0f + static_cast<float>(i * 3);
                const scene::RasterVertex a{x0, y0, z0, {40 + (i % 150), 80, 120}};
                const scene::RasterVertex b{x0 + 28.0f, y0 + 7.0f, z0 + 15.0f, {190 - (i % 120), 140, 90}};
                const scene::RasterVertex c{x0 + 10.0f, y0 + 24.0f, z0 + 8.0f, {90, 160, 210}};
                q.pushTriPhase(0u, a, b, c, (i & 3) == 0);
            }
        };
        const scene::ParallelExecutor::ForkTaskFn emitPhase1 = [](void* raw) {
            auto& q = *static_cast<scene::BandQueue*>(raw);
            for (int i = 0; i < 120; ++i) {
                const float x0 = 16.0f + static_cast<float>((i * 19) % 290);
                const float y0 = 8.0f + static_cast<float>((i * 13) % 265);
                const float z0 = 500.0f + static_cast<float>(i * 4);
                const scene::Color col{180, 110 + (i % 80), 70};
                const scene::RasterVertex a{x0, y0, z0, col};
                const scene::RasterVertex b{x0 + 18.0f, y0 + 4.0f, z0 + 10.0f, col};
                const scene::RasterVertex c{x0 + 9.0f, y0 + 19.0f, z0 + 5.0f, col};
                if ((i & 3) == 0) q.pushShadowPhase(1u, a, b, c, 21);
                else q.pushTriPhase(1u, a, b, c, true);
            }
            for (int m = 0; m < 16; ++m) {
                const float mx = -2.4f + 0.32f * static_cast<float>(m);
                const float my = -1.2f + 0.16f * static_cast<float>(m);
                q.pushMist({mx, my, 9.0f}, 1.4f, {210, 230, 245}, 0.7f);
            }
        };

        emitPhase0(serialQ.get());
        emitPhase1(serialQ.get());
        threadedExec.fork2(emitPhase0, parallelQ.get(), emitPhase1, parallelQ.get());

        assert(!serialQ->overflowed() && !parallelQ->overflowed());
        assert(parallelQ->triCount == serialQ->triCount);
        assert(parallelQ->preparedGouraudCount == serialQ->preparedGouraudCount &&
               parallelQ->preparedGouraudCount > 0u);
        assert(parallelQ->triCount + parallelQ->preparedGouraudCount == 160u);
        // Verify Phase-0 prepared Gouraud nodes carry preparedNodeFlag directly in BandNode::tri.
        unsigned flaggedNodes = 0u;
        for (unsigned n = 0; n < parallelQ->nodeCount; ++n) {
            const std::uint16_t tag = parallelQ->nodes[n].tri;
            if ((tag & scene::BandQueue::preparedNodeFlag) != 0u) {
                const std::uint16_t prepIdx = static_cast<std::uint16_t>(tag & ~scene::BandQueue::preparedNodeFlag);
                assert(prepIdx < parallelQ->preparedGouraudCount);
                ++flaggedNodes;
            }
        }
        assert(flaggedNodes > 0u);
        assert(parallelQ->nodeCount == serialQ->nodeCount && parallelQ->nodeCount > 0u);
        assert(parallelQ->commTriCount == serialQ->commTriCount && parallelQ->commTriCount == 120u);
        assert(parallelQ->commNodeCount == serialQ->commNodeCount && parallelQ->commNodeCount > 0u);
        assert(parallelQ->mistCount == serialQ->mistCount && parallelQ->mistCount == 16u);
        assert(parallelQ->head0 == serialQ->head0 && parallelQ->tail0 == serialQ->tail0);
        assert(parallelQ->head1 == serialQ->head1 && parallelQ->tail1 == serialQ->tail1);
        assert(std::memcmp(parallelQ->tris.data(), serialQ->tris.data(),
                           sizeof(scene::QueuedTri) * parallelQ->triCount) == 0);
        assert(std::memcmp(parallelQ->commTris.data(), serialQ->commTris.data(),
                           sizeof(scene::QueuedTri) * parallelQ->commTriCount) == 0);
        assert(std::memcmp(parallelQ->mists.data(), serialQ->mists.data(),
                           sizeof(scene::QueuedMist) * parallelQ->mistCount) == 0);

        // Verify Phase-1 independent triangle, node, and mist overflow detection and clean reset.
        parallelQ->reset();
        const scene::RasterVertex smallA{10.0f, 10.0f, 400.0f, {100, 120, 140}};
        const scene::RasterVertex smallB{30.0f, 10.0f, 400.0f, {100, 120, 140}};
        const scene::RasterVertex smallC{20.0f, 22.0f, 400.0f, {100, 120, 140}};
        for (unsigned i = 0; i <= scene::BandQueue::maxCommTris; ++i) {
            parallelQ->pushTriPhase(1u, smallA, smallB, smallC, true);
        }
        assert(!parallelQ->overflow0 && parallelQ->overflow1 && parallelQ->overflowed());
        assert(parallelQ->commTriCount == scene::BandQueue::maxCommTris);
        parallelQ->reset();
        assert(!parallelQ->overflowed() && parallelQ->commTriCount == 0u && parallelQ->commNodeCount == 0u);

        const scene::RasterVertex tallA{40.0f, 0.0f, 400.0f, {100, 120, 140}};
        const scene::RasterVertex tallB{70.0f, 0.0f, 400.0f, {100, 120, 140}};
        const scene::RasterVertex tallC{55.0f, static_cast<float>(height), 400.0f, {100, 120, 140}};
        const unsigned maxTallComm = scene::BandQueue::maxCommNodes / scene::bandCount;
        assert(maxTallComm < scene::BandQueue::maxCommTris);
        for (unsigned i = 0; i <= maxTallComm; ++i) {
            parallelQ->pushTriPhase(1u, tallA, tallB, tallC, true);
        }
        assert(!parallelQ->overflow0 && parallelQ->overflow1 && parallelQ->overflowed());
        assert(parallelQ->commTriCount == maxTallComm);
        assert(parallelQ->commNodeCount <= scene::BandQueue::maxCommNodes);
        parallelQ->reset();
        for (unsigned i = 0; i <= scene::BandQueue::maxMists; ++i) {
            parallelQ->pushMist({0.0f, 0.0f, 10.0f}, 1.5f, {210, 230, 245}, 0.7f);
        }
        assert(!parallelQ->overflow0 && parallelQ->overflow1 && parallelQ->overflowed());
        assert(parallelQ->mistCount == scene::BandQueue::maxMists);
        parallelQ->reset();
        assert(!parallelQ->overflowed() && parallelQ->mistCount == 0u);

        // 7d. Concurrent parallel Phase-0 batch recording + Phase-1 recording must replay bit-identically
        //     to serial recording across both forward and reverse worker dispatch orders (TSan-clean).
        constexpr int batchCount = 24;
        constexpr int trisPerBatch = 6;
        auto batchSerialQ = std::make_unique<scene::BandQueue>();
        auto batchParallelQ = std::make_unique<scene::BandQueue>();
        std::array<scene::BandQueue::Phase0Batch, batchCount> batches{};
        batchSerialQ->reset();
        batchParallelQ->reset();
        batchParallelQ->beginParallelPhase0();

        auto makeTri = [](int b, int k, scene::RasterVertex& a, scene::RasterVertex& bv, scene::RasterVertex& c,
                          bool& forceFlat) {
            const float x0 = 12.0f + static_cast<float>((b * 13 + k * 7) % 280);
            const float y0 = 8.0f + static_cast<float>((b * 11 + k * 5) % 250);
            const float z0 = 260.0f + static_cast<float>(b * 8 + k * 3);
            const int r = 40 + ((b * 9 + k * 5) & 127);
            const int g = 60 + ((b * 7 + k * 11) & 127);
            const int bl = 80 + ((b * 5 + k * 13) & 127);
            a = {x0, y0, z0, {r, g, bl}};
            bv = {x0 + 36.0f, y0 + 18.0f, z0 + 9.0f, {r + 18, g + 10, bl + 6}};
            c = {x0 + 14.0f, y0 + 44.0f, z0 - 6.0f, {r + 6, g + 22, bl + 14}};
            forceFlat = ((b + k) % 5) == 0;
        };

        for (int b = 0; b < batchCount; ++b) {
            for (int k = 0; k < trisPerBatch; ++k) {
                scene::RasterVertex a{}, bv{}, c{};
                bool flat = false;
                makeTri(b, k, a, bv, c, flat);
                batchSerialQ->pushTriPhase(0u, a, bv, c, flat);
            }
        }
        emitPhase1(batchSerialQ.get());

        struct BatchJob {
            scene::BandQueue* q;
            scene::BandQueue::Phase0Batch* batches;
            decltype(makeTri)* gen;
            decltype(emitPhase1)* p1;
        };
        BatchJob bJob{batchParallelQ.get(), batches.data(), &makeTri, &emitPhase1};
        threadedExec.dispatch(1 + batchCount, [](void* raw, int idx, int) {
            const auto& j = *static_cast<const BatchJob*>(raw);
            if (idx == 0) {
                (*j.p1)(j.q);
                return;
            }
            const int b = idx - 1;
            auto& batch = j.batches[b];
            batch.count = 0;
            for (int k = 0; k < trisPerBatch; ++k) {
                scene::RasterVertex a{}, bv{}, c{};
                bool flat = false;
                (*j.gen)(b, k, a, bv, c, flat);
                j.q->pushTriToBatch(a, bv, c, flat, batch);
            }
        }, &bJob);
        batchParallelQ->linkPhase0Batches(batches.data(), batchCount);

        assert(!batchSerialQ->overflowed() && !batchParallelQ->overflowed());
        assert(batchParallelQ->triCount == batchSerialQ->triCount);
        assert(batchParallelQ->preparedGouraudCount == batchSerialQ->preparedGouraudCount);
        assert(batchParallelQ->nodeCount == batchSerialQ->nodeCount);
        assert(batchParallelQ->commTriCount == batchSerialQ->commTriCount);
        assert(batchParallelQ->mistCount == batchSerialQ->mistCount);
        // Verify exact front-to-back band order: every band's linked triangle payload matches serial order.
        for (int band = 0; band < scene::bandCount; ++band) {
            std::uint16_t ns = batchSerialQ->head0[band];
            std::uint16_t np = batchParallelQ->head0[band];
            while (ns != scene::BandQueue::empty && np != scene::BandQueue::empty) {
                const std::uint16_t rs = batchSerialQ->nodes[ns].tri;
                const std::uint16_t rp = batchParallelQ->nodes[np].tri;
                const bool ps = (rs & scene::BandQueue::preparedNodeFlag) != 0u;
                const bool pp = (rp & scene::BandQueue::preparedNodeFlag) != 0u;
                assert(ps == pp);
                if (ps) {
                    const auto& gs = batchSerialQ->preparedGouraud[rs & ~scene::BandQueue::preparedNodeFlag];
                    const auto& gp = batchParallelQ->preparedGouraud[rp & ~scene::BandQueue::preparedNodeFlag];
                    assert(std::memcmp(&gs, &gp, sizeof(gs)) == 0);
                } else {
                    assert(std::memcmp(&batchSerialQ->tris[rs], &batchParallelQ->tris[rp],
                                       sizeof(scene::QueuedTri)) == 0);
                }
                ns = batchSerialQ->nodes[ns].next;
                np = batchParallelQ->nodes[np].next;
            }
            assert(ns == scene::BandQueue::empty && np == scene::BandQueue::empty);
        }

        // Verify per-batch overflow and linkPhase0Batches maxNodes overflow set overflow0 cleanly.
        batchParallelQ->reset();
        batchParallelQ->beginParallelPhase0();
        scene::BandQueue::Phase0Batch ovBatch{};
        for (int k = 0; k < scene::BandQueue::Phase0Batch::maxEntries + 3; ++k) {
            batchParallelQ->pushTriToBatch(smallA, smallB, smallC, true, ovBatch);
        }
        batchParallelQ->linkPhase0Batches(&ovBatch, 1);
        assert(ovBatch.count == scene::BandQueue::Phase0Batch::maxEntries);
        assert(batchParallelQ->overflow0 && batchParallelQ->overflowed());

        batchParallelQ->reset();
        batchParallelQ->beginParallelPhase0();
        std::array<scene::BandQueue::Phase0Batch, 80> tallBatches{};
        for (auto& tb : tallBatches) {
            tb.count = 0;
            for (int k = 0; k < scene::BandQueue::Phase0Batch::maxEntries; ++k) {
                batchParallelQ->pushTriToBatch(tallA, tallB, tallC, true, tb);
            }
        }
        batchParallelQ->linkPhase0Batches(tallBatches.data(), static_cast<int>(tallBatches.size()));
        assert(batchParallelQ->overflow0 && batchParallelQ->overflowed());
        assert(batchParallelQ->nodeCount <= scene::BandQueue::maxNodes);
    }
    return 0;
}
