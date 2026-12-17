#include "runtime.h"
#include "fps_meter.h"
#include "platform_mem.h"
#include "esp_err.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include <cstring>

namespace far_daylight::runtime {

bool DisplayPresenter::start(const DisplayConfig& config)
{
    config_ = config;
    portMUX_INITIALIZE(&statsMux_);
    stats_ = {};

    if (!waveshare_amoled::initDisplay(display_, panel_, bus_)) {
        return false;
    }
    bus_.setClock(config_.clockHz);
    display_.fillScreen(0);

    available_ = xQueueCreate(2, sizeof(std::uint16_t*));
    ready_ = xQueueCreate(1, sizeof(Frame));
    if (!available_ || !ready_) {
        if (available_) vQueueDelete(available_);
        if (ready_) vQueueDelete(ready_);
        available_ = nullptr;
        ready_ = nullptr;
        return false;
    }

    const std::size_t bufferBytes =
        static_cast<std::size_t>(config_.viewportWidth) *
        static_cast<std::size_t>(config_.viewportHeight) * sizeof(std::uint16_t);
    std::uint16_t* buffers[2]{};
    for (int i = 0; i < 2; ++i) {
        buffers[i] = static_cast<std::uint16_t*>(scene::allocPsramStrict(bufferBytes));
        if (!buffers[i]) {
            for (int j = 0; j < i; ++j) scene::freeBuffer(buffers[j]);
            vQueueDelete(available_);
            vQueueDelete(ready_);
            available_ = nullptr;
            ready_ = nullptr;
            return false;
        }
    }
    for (int i = 0; i < 2; ++i) {
        xQueueSend(available_, &buffers[i], 0);
    }

    if (xTaskCreatePinnedToCore(taskEntry, "display", config_.taskStackBytes, this,
                                config_.taskPriority, &task_, config_.taskCore) != pdPASS) {
        for (int i = 0; i < 2; ++i) scene::freeBuffer(buffers[i]);
        vQueueDelete(available_);
        vQueueDelete(ready_);
        available_ = nullptr;
        ready_ = nullptr;
        task_ = nullptr;
        return false;
    }
    return true;
}

std::uint16_t* DisplayPresenter::acquireFrame(std::uint32_t* outWaitUs)
{
    const std::int64_t t0 = outWaitUs ? esp_timer_get_time() : 0;
    std::uint16_t* pixels = nullptr;
    xQueueReceive(available_, &pixels, portMAX_DELAY);
    if (outWaitUs) {
        *outWaitUs = scene::RenderProfile::elapsedUs(t0, esp_timer_get_time());
    }
    return pixels;
}

void DisplayPresenter::submitFrame(std::uint16_t* pixels, const HudLines& hud)
{
    const Frame frame{pixels, hud};
    xQueueSend(ready_, &frame, portMAX_DELAY);
}

PresentStats DisplayPresenter::takePresentStats()
{
    PresentStats snapshot{};
    portENTER_CRITICAL(&statsMux_);
    snapshot = stats_;
    stats_ = {};
    portEXIT_CRITICAL(&statsMux_);
    return snapshot;
}

void DisplayPresenter::taskEntry(void* opaque)
{
    auto& self = *static_cast<DisplayPresenter*>(opaque);
    auto& display = self.display_;
    const auto& cfg = self.config_;

    lgfx::LGFX_Sprite hud(&display);
    hud.setColorDepth(16);
    ESP_ERROR_CHECK(hud.createSprite(cfg.viewportWidth, cfg.hudHeight) ? ESP_OK : ESP_ERR_NO_MEM);
    hud.setFont(&fonts::Font2);
    hud.setTextDatum(textdatum_t::middle_center);
    hud.setTextColor(0xd6bb);

    lgfx::LGFX_Sprite fps(&display);
    fps.setColorDepth(16);
    ESP_ERROR_CHECK(fps.createSprite(cfg.fpsWidth, cfg.fpsHeight) ? ESP_OK : ESP_ERR_NO_MEM);
    fps.setFont(&fonts::Font2);
    fps.setTextDatum(textdatum_t::middle_center);
    fps.setTextColor(0x3f0b);

    HudLines last{};
    FpsMeter fpsMeter;
    for (;;) {
        Frame frame{};
        xQueueReceive(self.ready_, &frame, portMAX_DELAY);
        const std::int64_t presentStart = esp_timer_get_time();
        const bool fpsDirty = fpsMeter.recordFrame(presentStart);
        display.startWrite();
        display.pushImage(cfg.left, cfg.top, cfg.viewportWidth, cfg.viewportHeight,
                          reinterpret_cast<const lgfx::swap565_t*>(frame.pixels));
        if (std::strcmp(frame.hud.top, last.top) != 0 || std::strcmp(frame.hud.bottom, last.bottom) != 0) {
            hud.fillScreen(0x0843);
            hud.drawString(frame.hud.top, cfg.viewportWidth / 2, 8);
            hud.drawString(frame.hud.bottom, cfg.viewportWidth / 2, 24);
            hud.pushSprite(cfg.left, cfg.hudY);
            last = frame.hud;
        }
        if (fpsDirty) {
            char fpsText[16];
            fpsMeter.format(fpsText, sizeof(fpsText));
            fps.fillScreen(0x0000);
            fps.drawString(fpsText, cfg.fpsWidth / 2, cfg.fpsHeight / 2);
            fps.pushSprite(cfg.fpsLeft, cfg.fpsTop);
        }
        display.endWrite();
        const std::uint32_t presentUs = scene::RenderProfile::elapsedUs(presentStart, esp_timer_get_time());
        portENTER_CRITICAL(&self.statsMux_);
        ++self.stats_.frames;
        self.stats_.totalUs += presentUs;
        if (presentUs > self.stats_.maxUs) self.stats_.maxUs = presentUs;
        portEXIT_CRITICAL(&self.statsMux_);
        // Rendering owns this buffer again only after the display has consumed it.
        xQueueSend(self.available_, &frame.pixels, portMAX_DELAY);
    }
}

bool DualCoreScheduler::start()
{
    done_ = xSemaphoreCreateBinary();
    if (!done_) return false;
    // Priority 1 sits strictly below touch (5) and display (3) so Core 0 renders only while idle.
    if (xTaskCreatePinnedToCore(entry, "render", stackBytes, this, taskPriority, &task_, taskCore) != pdPASS) {
        vSemaphoreDelete(done_);
        done_ = nullptr;
        task_ = nullptr;
        return false;
    }
    return true;
}

scene::ParallelExecutor DualCoreScheduler::executor()
{
    return task_ ? scene::ParallelExecutor{run, this} : scene::ParallelExecutor{};
}

void DualCoreScheduler::run(void* ctx, int count, scene::ParallelExecutor::TaskFn fn, void* job)
{
    auto& self = *static_cast<DualCoreScheduler*>(ctx);
    self.count_ = count;
    self.fn_ = fn;
    self.job_ = job;
    self.next_.store(0, std::memory_order_relaxed);
    xTaskNotifyGive(self.task_);
    for (;;) {
        const int idx = self.next_.fetch_add(1, std::memory_order_relaxed);
        if (idx >= count) break;
        fn(job, idx, 0);
    }
    xSemaphoreTake(self.done_, portMAX_DELAY);
}

void DualCoreScheduler::entry(void* opaque)
{
    auto& self = *static_cast<DualCoreScheduler*>(opaque);
    auto lastYield = esp_timer_get_time();
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        const int count = self.count_;
        const auto fn = self.fn_;
        void* const job = self.job_;
        for (;;) {
            const int idx = self.next_.fetch_add(1, std::memory_order_relaxed);
            if (idx >= count) break;
            fn(job, idx, 1);
        }
        xSemaphoreGive(self.done_);
        // Yield periodically after signaling completion so IDLE0 stays fed without stalling Core 1 join.
        if (esp_timer_get_time() - lastYield >= idleYieldIntervalUs) {
            vTaskDelay(1);
            lastYield = esp_timer_get_time();
        }
    }
}

bool TouchService::start(int viewLeft, int viewTop, int viewRight, int viewBottom)
{
    viewLeft_ = viewLeft;
    viewTop_ = viewTop;
    viewRight_ = viewRight;
    viewBottom_ = viewBottom;
    bus_ = waveshare_amoled::initTouch();
    samples_ = xQueueCreate(1, sizeof(TouchDragSample));
    if (!samples_) return false;
    if (xTaskCreatePinnedToCore(taskEntry, "touch", stackBytes, this, taskPriority, &task_, taskCore) != pdPASS) {
        vQueueDelete(samples_);
        samples_ = nullptr;
        task_ = nullptr;
        return false;
    }
    return true;
}

bool TouchService::peek(TouchDragSample& out) const
{
    return samples_ && xQueuePeek(samples_, &out, 0) == pdTRUE;
}

void TouchService::taskEntry(void* opaque)
{
    const auto& self = *static_cast<const TouchService*>(opaque);
    TouchDrag gesture;
    for (;;) {
        waveshare_amoled::TouchReport report{};
        if (waveshare_amoled::readTouchReport(self.bus_, report)) {
            if (auto contact = waveshare_amoled::decodeTouch(report)) {
                const bool inside = contact->x >= self.viewLeft_ && contact->x < self.viewRight_ &&
                                    contact->y >= self.viewTop_ && contact->y < self.viewBottom_;
                const auto sample = gesture.update(*contact, esp_timer_get_time(), inside);
                // Keep the gesture origin on the polling task even when rendering misses reports.
                xQueueOverwrite(self.samples_, &sample);
            }
        }
        vTaskDelay(pdMS_TO_TICKS(pollPeriodMs));
    }
}

MemorySnapshot sampleMemorySnapshot(TaskHandle_t mainTask, TaskHandle_t renderTask,
                                    TaskHandle_t displayTask, TaskHandle_t touchTask)
{
    auto stackHwmBytes = [](TaskHandle_t handle) -> std::size_t {
        return handle ? static_cast<std::size_t>(uxTaskGetStackHighWaterMark(handle)) * sizeof(StackType_t) : 0u;
    };
    MemorySnapshot snap{};
    snap.largestFreeDmaInternal = heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA);
    snap.freeInternal = heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
    snap.minFreeInternal = heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL);
    snap.freeSpiram = heap_caps_get_free_size(MALLOC_CAP_SPIRAM);
    snap.hwmMain = stackHwmBytes(mainTask ? mainTask : xTaskGetCurrentTaskHandle());
    snap.hwmRender = stackHwmBytes(renderTask);
    snap.hwmDisplay = stackHwmBytes(displayTask);
    snap.hwmTouch = stackHwmBytes(touchTask);
    return snap;
}

void yieldCoreIfDue(std::int64_t& lastYieldUs, std::int64_t intervalUs)
{
    if (esp_timer_get_time() - lastYieldUs >= intervalUs) {
        vTaskDelay(1);
        lastYieldUs = esp_timer_get_time();
    }
}

} // namespace far_daylight::runtime
