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
    return 0;
}
