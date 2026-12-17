#include "frame_profiler.h"
#include "hud.h"
#include "platform_mem.h"
#include "runtime.h"
#include "survey.h"
#include "view.h"
#include "view_touch.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "nvs.h"
#include "nvs_flash.h"
#include <cstring>
#include <new>

namespace {
using namespace far_daylight;

constexpr int left = 42;
constexpr int hudHeight = 34;
constexpr int top = (waveshare_amoled::screenSize - height - hudHeight) / 2;
constexpr int hudY = top + height;
constexpr int fpsWidth = 98;
constexpr int fpsHeight = 18;
constexpr int fpsLeft = ((waveshare_amoled::screenSize - fpsWidth) / 2 + 1) & ~1;
constexpr int fpsTop = 32;
static_assert(fpsLeft % 2 == 0 && fpsWidth % 2 == 0 && fpsTop % 2 == 0 && fpsHeight % 2 == 0);
static_assert(fpsTop >= 0 && fpsTop + fpsHeight <= top);
constexpr int screenRadius = waveshare_amoled::screenSize / 2;
constexpr int fpsLeftDx = screenRadius - fpsLeft;
constexpr int fpsRightDx = fpsLeft + fpsWidth - screenRadius;
constexpr int fpsTopDy = screenRadius - fpsTop;
static_assert(fpsLeftDx * fpsLeftDx + fpsTopDy * fpsTopDy < screenRadius * screenRadius);
static_assert(fpsRightDx * fpsRightDx + fpsTopDy * fpsTopDy < screenRadius * screenRadius);

static_assert(sizeof(HudText::hint) == sizeof(runtime::HudLines::top));
static_assert(sizeof(HudText::detail) == sizeof(runtime::HudLines::bottom));

constexpr char tag[] = "far-daylight";
// Versioned atomic NVS blob holding universeSeed, genVersion, clockSeconds, landing pose, and BodyId discoveries.
constexpr char universeSaveKey[] = "universe-v3";
constexpr std::int64_t reportIntervalUs = 5000000;
constexpr std::int64_t idleYieldIntervalUs = 500000;
// Cap incremental SpaceMaps baking per frame on ESP32-S3 so new-body / sector transitions stay <= 40 ms.
constexpr std::uint32_t maxSpaceBakeUs = 4500u;

runtime::HudLines toHudLines(const HudText& hud)
{
    runtime::HudLines lines{};
    std::memcpy(lines.top, hud.hint, sizeof(lines.top));
    std::memcpy(lines.bottom, hud.detail, sizeof(lines.bottom));
    return lines;
}

} // namespace

extern "C" void app_main()
{
    constexpr std::size_t depthBytes = static_cast<std::size_t>(width) * height * sizeof(std::uint16_t);
    auto* const terrainDepth = static_cast<std::uint16_t*>(scene::allocPsramStrict(depthBytes));
    ESP_ERROR_CHECK(terrainDepth ? ESP_OK : ESP_ERR_NO_MEM);

    nvs_handle_t history{};
    const auto init = nvs_flash_init();
    const bool writable = init == ESP_OK && nvs_open("far-daylight", NVS_READWRITE, &history) == ESP_OK;
    static Survey game;
    static UniverseSave saveState{};
    static std::uint8_t saveBlob[maxUniverseSaveBytes]{};
    bool hasLoadedLanding = false;
    LandingPose loadedLanding{};
    if (writable) {
        std::size_t blobSize = 0;
        const auto probe = nvs_get_blob(history, universeSaveKey, nullptr, &blobSize);
        if (probe == ESP_OK && blobSize >= minUniverseSaveBytes && blobSize <= maxUniverseSaveBytes) {
            if (nvs_get_blob(history, universeSaveKey, saveBlob, &blobSize) == ESP_OK &&
                decodeUniverseSave(saveBlob, blobSize, saveState) && game.loadSave(saveState)) {
                hasLoadedLanding = saveState.hasLanding;
                if (hasLoadedLanding) loadedLanding = saveState.landing;
            } else {
                ESP_LOGW(tag, "Ignoring invalid %s state; starting fresh", universeSaveKey);
            }
        } else if (probe != ESP_ERR_NVS_NOT_FOUND) {
            ESP_LOGW(tag, "Ignoring incompatible %s blob (%u bytes); starting fresh",
                     universeSaveKey, static_cast<unsigned>(blobSize));
        }
    } else {
        ESP_LOGW(tag, "Discovery storage unavailable");
    }

    void* const spaceMemory = scene::allocPsramStrict(sizeof(SpaceMaps));
    ESP_ERROR_CHECK(spaceMemory ? ESP_OK : ESP_ERR_NO_MEM);

    static runtime::DualCoreScheduler scheduler;
    if (!scheduler.start()) ESP_LOGW(tag, "Render worker unavailable; using single core");
    // Allocate View's contiguous internal-SRAM bands before spawning display/touch tasks and sprites.
    static View view(*new (spaceMemory) SpaceMaps, scheduler.executor());

    runtime::DisplayConfig displayCfg{};
    displayCfg.left = left;
    displayCfg.top = top;
    displayCfg.viewportWidth = width;
    displayCfg.viewportHeight = height;
    displayCfg.hudY = hudY;
    displayCfg.hudHeight = hudHeight;
    displayCfg.fpsLeft = fpsLeft;
    displayCfg.fpsTop = fpsTop;
    displayCfg.fpsWidth = fpsWidth;
    displayCfg.fpsHeight = fpsHeight;
    displayCfg.clockHz = 40000000;

    static runtime::DisplayPresenter display;
    ESP_ERROR_CHECK(display.start(displayCfg) ? ESP_OK : ESP_FAIL);

    static runtime::TouchService touch;
    ESP_ERROR_CHECK(touch.start(left, top, left + width, hudY) ? ESP_OK : ESP_ERR_NO_MEM);

    static SaveTracker saveTracker;
    static FrameProfiler profiler;
    static FrameSample frameSample{};
    static char logLine[256];

    auto previous = esp_timer_get_time();
    auto report = previous;
    auto lastYield = previous;
    saveTracker.initialize(game.discoveryRevision(), hasLoadedLanding, loadedLanding, previous);

    for (;;) {
        frameSample = {};
        std::uint16_t* const pixels = display.acquireFrame(&frameSample.waitUs);
        TouchDragSample drag{};
        touch.peek(drag);

        const auto now = esp_timer_get_time();
        const auto before = game.mode();
        const bool inputActive = drag.isActive(now);
        game.step((now - previous) * 0.000001f, controlsFromDrag(drag, now));
        previous = now;
        const auto afterStep = esp_timer_get_time();
        frameSample.stepUs = scene::RenderProfile::elapsedUs(now, afterStep);

        const bool shouldSave = writable && saveTracker.observeStep(game, before, now, inputActive);

        frameSample.render.reset(esp_timer_get_time, maxSpaceBakeUs);
        const auto renderStart = esp_timer_get_time();
        view.draw(game, pixels, terrainDepth, false, &frameSample.render);
        const auto renderEnd = esp_timer_get_time();
        frameSample.renderUs = scene::RenderProfile::elapsedUs(renderStart, renderEnd);

        const auto hud = toHudLines(describeHud(game));
        const auto hudEnd = esp_timer_get_time();
        frameSample.hudUs = scene::RenderProfile::elapsedUs(renderEnd, hudEnd);

        display.submitFrame(pixels, hud);
        profiler.recordFrame(frameSample);

        // Persist after submitting the current frame so async QSPI DMA receives pixels first.
        // ESP32-S3 SPI Flash writes call spi_flash_disable_interrupts_caches_and_other_cpu(),
        // stalling both cores regardless of FreeRTOS task; coalescing away from active touch in
        // SaveTracker avoids motion hitches without spending scarce internal SRAM on an NVS task.
        if (shouldSave) {
            game.exportSave(saveState, saveTracker.hasLastLanding(), saveTracker.lastLanding());
            const std::size_t encodedBytes = encodeUniverseSave(saveState, saveBlob, sizeof(saveBlob));
            const auto writeErr = encodedBytes > 0
                ? nvs_set_blob(history, universeSaveKey, saveBlob, encodedBytes) : ESP_ERR_INVALID_ARG;
            const auto commitErr = writeErr == ESP_OK ? nvs_commit(history) : writeErr;
            const auto saveDoneUs = esp_timer_get_time();
            if (commitErr == ESP_OK) {
                saveTracker.markSaved(game.discoveryRevision(), saveDoneUs);
            } else {
                ESP_LOGW(tag, "Survey save failed");
                saveTracker.markFailed(saveDoneUs);
            }
        }

        if (hudEnd - report >= reportIntervalUs) {
            const auto presentStats = display.takePresentStats();
            const auto mem = runtime::sampleMemorySnapshot(
                nullptr, scheduler.taskHandle(), display.taskHandle(), touch.taskHandle());
            profiler.formatCadence(logLine, sizeof(logLine), hudEnd - report, presentStats);
            ESP_LOGI(tag, "%s", logLine);
            profiler.formatStages(logLine, sizeof(logLine));
            ESP_LOGI(tag, "%s", logLine);
            FrameProfiler::formatMemory(logLine, sizeof(logLine), mem);
            ESP_LOGI(tag, "%s", logLine);
            profiler.reset();
            report = hudEnd;
        }
        runtime::yieldCoreIfDue(lastYield, idleYieldIntervalUs);
    }
}
