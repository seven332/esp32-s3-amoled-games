#include "runtime.h"
#include "fps_meter.h"
#include "platform_mem.h"
#include "qspi_panel_plan.h"
#include "esp_err.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include <algorithm>
#include <cstring>
#include <limits>

namespace far_daylight::runtime {

namespace {
constexpr char runtimeTag[] = "far-daylight";
} // namespace

bool DisplayPresenter::configurePresentBackend()
{
    const auto busCfg = bus_.config();
    const auto panelCfg = panel_.config();
    const bool validPins = busCfg.pin_sclk >= 0 && busCfg.pin_io0 >= 0 && busCfg.pin_io1 >= 0 &&
                           busCfg.pin_io2 >= 0 && busCfg.pin_io3 >= 0 && panelCfg.pin_cs >= 0;
    const bool validClock = config_.clockHz > 0u &&
                            config_.clockHz <= static_cast<std::uint32_t>(std::numeric_limits<int>::max());
    const int offsetX = static_cast<int>(panelCfg.offset_x);
    const int offsetY = static_cast<int>(panelCfg.offset_y);
    qspi::WindowCommands probeCmds{};
    const bool validWindows =
        qspi::buildWindowCommands(config_.left, config_.top, config_.viewportWidth, config_.viewportHeight,
                                  offsetX, offsetY, probeCmds) &&
        qspi::buildWindowCommands(config_.left, config_.hudY, config_.viewportWidth, config_.hudHeight,
                                  offsetX, offsetY, probeCmds) &&
        qspi::buildWindowCommands(config_.fpsLeft, config_.fpsTop, config_.fpsWidth, config_.fpsHeight,
                                  offsetX, offsetY, probeCmds);
    if (!validPins || !validClock || !validWindows) {
        ESP_LOGW(runtimeTag, "Display async QSPI DMA skipped (invalid bus/geometry config); using sync LovyanGFX");
        return true;
    }

    const int widestOverlay = std::max(config_.viewportWidth, config_.fpsWidth);
    const std::size_t minRowBytes = widestOverlay > 0
                                        ? static_cast<std::size_t>(widestOverlay) * sizeof(std::uint16_t)
                                        : 0u;
    const std::size_t minBounceBytes = std::max(minRowBytes, probeCmds.caset.size());
    const std::size_t freeDma = heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA);
    const std::size_t largestDma = heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA);
    const auto tiers = qspi::collectBounceTiers(config_.viewportWidth, config_.viewportHeight,
                                                freeDma, largestDma, qspi::minInternalReserveBytes, minBounceBytes);

    // Allocate both internal-SRAM DMA bounce buffers before touching LovyanGFX's Bus_SPI so allocation
    // failure or heap fragmentation falls back to synchronous LovyanGFX without disturbing the bus.
    for (std::size_t i = 0; i < tiers.count; ++i) {
        const auto tier = tiers.items[i];
        auto* const buf0 = static_cast<std::uint8_t*>(
            heap_caps_aligned_alloc(qspi::dmaAlignmentBytes, tier.bytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA));
        if (!buf0) continue;
        auto* const buf1 = static_cast<std::uint8_t*>(
            heap_caps_aligned_alloc(qspi::dmaAlignmentBytes, tier.bytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA));
        if (!buf1) {
            heap_caps_free(buf0);
            continue;
        }
        bounce_[0] = buf0;
        bounce_[1] = buf1;
        bounceBytes_ = tier.bytes;
        bounceRows_ = tier.rows;
        break;
    }

    if (!bounce_[0] || !bounce_[1]) {
        ESP_LOGW(runtimeTag, "Display async QSPI DMA unavailable (free_dma=%u B, largest=%u B); using sync LovyanGFX",
                 static_cast<unsigned>(freeDma), static_cast<unsigned>(largestDma));
        return true;
    }

    spiHost_ = static_cast<spi_host_device_t>(busCfg.spi_host);
    csPin_ = static_cast<gpio_num_t>(panelCfg.pin_cs);
    panelOffsetX_ = offsetX;
    panelOffsetY_ = offsetY;

    // Keep panel CS deasserted while transferring SPI2 ownership from LovyanGFX to ESP-IDF spi_master.
    gpio_set_level(csPin_, 1);
    bus_.release();

    spi_bus_config_t spiBusCfg{};
    spiBusCfg.mosi_io_num = busCfg.pin_io0;
    spiBusCfg.miso_io_num = busCfg.pin_io1;
    spiBusCfg.sclk_io_num = busCfg.pin_sclk;
    spiBusCfg.quadwp_io_num = busCfg.pin_io2;
    spiBusCfg.quadhd_io_num = busCfg.pin_io3;
    spiBusCfg.data4_io_num = -1;
    spiBusCfg.data5_io_num = -1;
    spiBusCfg.data6_io_num = -1;
    spiBusCfg.data7_io_num = -1;
    spiBusCfg.max_transfer_sz = static_cast<int>(bounceBytes_);
    spiBusCfg.flags = SPICOMMON_BUSFLAG_MASTER | SPICOMMON_BUSFLAG_QUAD | SPICOMMON_BUSFLAG_GPIO_PINS;
    // Pin SPI2 DMA completion interrupts to the display task's core so strip completions do not
    // preempt Core 1 rendering or trigger cross-core yield IPIs to Core 0.
    spiBusCfg.isr_cpu_id = (config_.taskCore == 0)   ? ESP_INTR_CPU_AFFINITY_0
                           : (config_.taskCore == 1) ? ESP_INTR_CPU_AFFINITY_1
                                                     : ESP_INTR_CPU_AFFINITY_AUTO;

    esp_err_t err = spi_bus_initialize(spiHost_, &spiBusCfg, SPI_DMA_CH_AUTO);
    if (err == ESP_OK) {
        spiBusOwned_ = true;
        spi_device_interface_config_t devCfg{};
        devCfg.mode = 0;
        devCfg.clock_speed_hz = static_cast<int>(config_.clockHz);
        devCfg.spics_io_num = -1;
        devCfg.flags = SPI_DEVICE_HALFDUPLEX | SPI_DEVICE_NO_DUMMY;
        devCfg.queue_size = 2;
        err = spi_bus_add_device(spiHost_, &devCfg, &spiDev_);
    }

    if (err != ESP_OK) {
        ESP_LOGW(runtimeTag, "Display async QSPI DMA setup failed (%s); restoring sync LovyanGFX",
                 esp_err_to_name(err));
        releaseAsyncSpi();
        if (!bus_.init()) {
            ESP_LOGE(runtimeTag, "Failed to restore LovyanGFX Bus_SPI after async DMA rollback");
            return false;
        }
        bus_.setClock(config_.clockHz);
        return true;
    }

    asyncSpi_ = true;
    int actualKhz = 0;
    if (spi_device_get_actual_freq(spiDev_, &actualKhz) != ESP_OK) {
        actualKhz = static_cast<int>(config_.clockHz / 1000u);
    }
    ESP_LOGI(runtimeTag, "Display async QSPI DMA active: %d kHz, 2x%u B (%d rows/strip, free_dma=%u B)",
             actualKhz, static_cast<unsigned>(bounceBytes_), bounceRows_,
             static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA)));
    return true;
}

void DisplayPresenter::releaseAsyncSpi()
{
    if (spiDev_) {
        spi_bus_remove_device(spiDev_);
        spiDev_ = nullptr;
    }
    if (spiBusOwned_) {
        spi_bus_free(spiHost_);
        spiBusOwned_ = false;
    }
    for (auto*& buf : bounce_) {
        if (buf) {
            heap_caps_free(buf);
            buf = nullptr;
        }
    }
    bounceBytes_ = 0;
    bounceRows_ = 0;
    csPin_ = GPIO_NUM_NC;
    panelOffsetX_ = 0;
    panelOffsetY_ = 0;
    asyncSpi_ = false;
}

bool DisplayPresenter::presentRectAsync(int x, int y, int width, int height, const std::uint16_t* pixels)
{
    if (!pixels || !spiDev_ || !bounce_[0] || !bounce_[1] || csPin_ == GPIO_NUM_NC ||
        bounceBytes_ < sizeof(qspi::WindowCommands::caset)) {
        return false;
    }
    qspi::WindowCommands cmds{};
    if (!qspi::buildWindowCommands(x, y, width, height, panelOffsetX_, panelOffsetY_, cmds)) {
        return false;
    }
    const qspi::StripPlanner planner(width, height, bounceBytes_);
    if (!planner.valid()) {
        return false;
    }

    // Reuse 64B-aligned internal-SRAM bounce_[0] for 4B/8B 1-bit command packets so spi_master never
    // dynamically allocates a temporary DMA buffer in setup_dma_priv_buffer().
    auto sendCmd1Bit = [&](const std::uint8_t* bytes, std::size_t len) -> bool {
        std::memcpy(bounce_[0], bytes, len);
        spi_transaction_t cmdTrans{};
        cmdTrans.length = len * 8u;
        cmdTrans.tx_buffer = bounce_[0];
        return spi_device_polling_transmit(spiDev_, &cmdTrans) == ESP_OK;
    };

    gpio_set_level(csPin_, 0);
    const bool casetOk = sendCmd1Bit(cmds.caset.data(), cmds.caset.size());
    gpio_set_level(csPin_, 1);
    if (!casetOk) return false;

    gpio_set_level(csPin_, 0);
    const bool rasetOk = sendCmd1Bit(cmds.raset.data(), cmds.raset.size());
    gpio_set_level(csPin_, 1);
    if (!rasetOk) return false;

    gpio_set_level(csPin_, 0);
    if (!sendCmd1Bit(qspi::WindowCommands::ramwr.data(), qspi::WindowCommands::ramwr.size())) {
        gpio_set_level(csPin_, 1);
        return false;
    }

    const auto* const srcBytes = reinterpret_cast<const std::uint8_t*>(pixels);
    spi_transaction_t trans[2]{};
    int inflight = 0;
    bool ok = true;
    const int totalStrips = planner.stripCount();
    for (int i = 0; i < totalStrips; ++i) {
        if (inflight == 2) {
            spi_transaction_t* done = nullptr;
            const esp_err_t res = spi_device_get_trans_result(spiDev_, &done, portMAX_DELAY);
            if (done) --inflight;
            if (res != ESP_OK) {
                ok = false;
                break;
            }
        }
        const auto strip = planner.strip(i);
        const int slot = strip.slot;
        std::memcpy(bounce_[slot], srcBytes + strip.byteOffset, strip.byteLength);
        trans[slot] = {};
        trans[slot].flags = SPI_TRANS_MODE_QIO;
        trans[slot].length = strip.byteLength * 8u;
        trans[slot].tx_buffer = bounce_[slot];
        if (spi_device_queue_trans(spiDev_, &trans[slot], portMAX_DELAY) != ESP_OK) {
            ok = false;
            break;
        }
        ++inflight;
    }
    while (inflight > 0) {
        spi_transaction_t* done = nullptr;
        const esp_err_t res = spi_device_get_trans_result(spiDev_, &done, portMAX_DELAY);
        if (res != ESP_OK) {
            ok = false;
        }
        if (!done) {
            break;
        }
        --inflight;
    }
    gpio_set_level(csPin_, 1);
    return ok;
}

bool DisplayPresenter::start(const DisplayConfig& config)
{
    if (config.viewportWidth <= 0 || config.viewportHeight <= 0) {
        return false;
    }
    config_ = config;
    portMUX_INITIALIZE(&statsMux_);
    stats_ = {};

    if (!waveshare_amoled::initDisplay(display_, panel_, bus_)) {
        return false;
    }
    bus_.setClock(config_.clockHz);
    display_.fillScreen(0);
    display_.waitDisplay();

    if (!configurePresentBackend()) {
        return false;
    }

    available_ = xQueueCreate(2, sizeof(std::uint16_t*));
    ready_ = xQueueCreate(1, sizeof(Frame));
    if (!available_ || !ready_) {
        if (available_) vQueueDelete(available_);
        if (ready_) vQueueDelete(ready_);
        available_ = nullptr;
        ready_ = nullptr;
        releaseAsyncSpi();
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
            releaseAsyncSpi();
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
        releaseAsyncSpi();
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
        *outWaitUs = elapsedUs(t0, esp_timer_get_time());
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

    // In async DMA mode, sprites never call LovyanGFX pushSprite(use_dma=true); placing them in
    // PSRAM reclaims 29.6 KiB of internal DMA SRAM while streaming through our internal bounce pair.
    // In synchronous fallback mode, keep default internal DMA sprites to avoid PSRAM GDMA underflow.
    auto createSpriteForMode = [&](lgfx::LGFX_Sprite& sprite, int w, int h) {
        sprite.setColorDepth(16);
        if (self.asyncSpi_) {
            sprite.setPsram(true);
            if (sprite.createSprite(w, h)) return;
            sprite.setPsram(false);
        }
        ESP_ERROR_CHECK(sprite.createSprite(w, h) ? ESP_OK : ESP_ERR_NO_MEM);
    };

    lgfx::LGFX_Sprite hud(&display);
    createSpriteForMode(hud, cfg.viewportWidth, cfg.hudHeight);
    hud.setFont(&fonts::Font2);
    hud.setTextDatum(textdatum_t::middle_center);
    hud.setTextColor(0xd6bb);

    lgfx::LGFX_Sprite fps(&display);
    createSpriteForMode(fps, cfg.fpsWidth, cfg.fpsHeight);
    fps.setFont(&fonts::Font2);
    fps.setTextDatum(textdatum_t::middle_center);
    fps.setTextColor(0x3f0b);

    HudLines last{};
    bool hudDrawnOnce = false;
    std::int64_t lastHudDrawUs = 0;
    FpsMeter fpsMeter;
    bool warnedAsyncError = false;
    for (;;) {
        Frame frame{};
        xQueueReceive(self.ready_, &frame, portMAX_DELAY);
        const std::int64_t presentStart = esp_timer_get_time();
        const bool fpsDirty = fpsMeter.recordFrame(presentStart);
        const bool topChanged = std::strcmp(frame.hud.top, last.top) != 0;
        const bool bottomChanged = std::strcmp(frame.hud.bottom, last.bottom) != 0;
        const bool hudDirty = shouldRefreshHud(hudDrawnOnce, topChanged, bottomChanged,
                                               presentStart, lastHudDrawUs, cfg.hudBottomIntervalUs);
        bool released = false;
        if (self.asyncSpi_) {
            bool ok = self.presentRectAsync(cfg.left, cfg.top, cfg.viewportWidth, cfg.viewportHeight, frame.pixels);
            // Viewport DMA has fully drained: return frame.pixels to Core 1 before drawing/pushing overlays.
            xQueueSend(self.available_, &frame.pixels, portMAX_DELAY);
            released = true;
            if (hudDirty) {
                hud.fillScreen(0x0843);
                hud.drawString(frame.hud.top, cfg.viewportWidth / 2, 8);
                hud.drawString(frame.hud.bottom, cfg.viewportWidth / 2, 24);
                const bool hudOk = self.presentRectAsync(cfg.left, cfg.hudY, cfg.viewportWidth, cfg.hudHeight,
                                                         static_cast<const std::uint16_t*>(hud.getBuffer()));
                if (hudOk) {
                    last = frame.hud;
                    hudDrawnOnce = true;
                    lastHudDrawUs = presentStart;
                }
                ok = hudOk && ok;
            }
            if (fpsDirty) {
                char fpsText[16];
                fpsMeter.format(fpsText, sizeof(fpsText));
                fps.fillScreen(0x0000);
                fps.drawString(fpsText, cfg.fpsWidth / 2, cfg.fpsHeight / 2);
                ok = self.presentRectAsync(cfg.fpsLeft, cfg.fpsTop, cfg.fpsWidth, cfg.fpsHeight,
                                           static_cast<const std::uint16_t*>(fps.getBuffer())) &&
                     ok;
            }
            if (!ok && !warnedAsyncError) {
                ESP_LOGW(runtimeTag, "Display async QSPI DMA transfer error");
                warnedAsyncError = true;
            }
        } else {
            display.startWrite();
            display.pushImage(cfg.left, cfg.top, cfg.viewportWidth, cfg.viewportHeight,
                              reinterpret_cast<const lgfx::swap565_t*>(frame.pixels));
            if (hudDirty) {
                hud.fillScreen(0x0843);
                hud.drawString(frame.hud.top, cfg.viewportWidth / 2, 8);
                hud.drawString(frame.hud.bottom, cfg.viewportWidth / 2, 24);
                hud.pushSprite(cfg.left, cfg.hudY);
                last = frame.hud;
                hudDrawnOnce = true;
                lastHudDrawUs = presentStart;
            }
            if (fpsDirty) {
                char fpsText[16];
                fpsMeter.format(fpsText, sizeof(fpsText));
                fps.fillScreen(0x0000);
                fps.drawString(fpsText, cfg.fpsWidth / 2, cfg.fpsHeight / 2);
                fps.pushSprite(cfg.fpsLeft, cfg.fpsTop);
            }
            display.endWrite();
        }
        const std::uint32_t presentUs = elapsedUs(presentStart, esp_timer_get_time());
        portENTER_CRITICAL(&self.statsMux_);
        ++self.stats_.frames;
        self.stats_.totalUs += presentUs;
        if (presentUs > self.stats_.maxUs) self.stats_.maxUs = presentUs;
        portEXIT_CRITICAL(&self.statsMux_);
        // Rendering owns this buffer again only after the display has consumed it.
        if (!released) {
            xQueueSend(self.available_, &frame.pixels, portMAX_DELAY);
        }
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
