#include <algorithm>
#include <array>
#include <cinttypes>
#include <cstdint>

#include "board.h"
#include "esp_err.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

#include "tank.h"
#include "pump_controls.h"
#include "touch.h"
#include "view.h"

namespace {
using namespace water_ring;

constexpr char tag[] = "water-rings";
using waveshare_amoled::touchTimeoutMs;
#ifdef CONFIG_WATER_RING_PHYSICS_60HZ
constexpr int physicsHz = 60;
#else
constexpr int physicsHz = 120;
#endif
constexpr int frameHz = 30;
constexpr int maxCatchUp = 3;

struct TouchEvent {
    std::int64_t time;
    TouchPoint point;
};

struct TouchTask {
    i2c_master_dev_handle_t device;
    QueueHandle_t queue;
};

void pollTouch(void* context)
{
    const auto& task = *static_cast<const TouchTask*>(context);
    constexpr std::uint8_t address[]{0xd0, 0x00};
    constexpr std::uint8_t acknowledge[]{0xd0, 0x00, 0xab};
    TouchInput input;
    for (;;) {
        TouchInput::Report report;
        const auto time = esp_timer_get_time();
        if (i2c_master_transmit_receive(task.device, address, sizeof(address), report.data(),
                                       report.size(), touchTimeoutMs) == ESP_OK &&
            i2c_master_transmit(task.device, acknowledge, sizeof(acknowledge), touchTimeoutMs) == ESP_OK) {
            if (const auto point = input.read(report, esp_timer_get_time())) {
                const TouchEvent event{time, *point};
                if (xQueueSend(task.queue, &event, 0) != pdTRUE) {
                    ESP_LOGW(tag, "Touch queue full");
                }
            }
        }
        vTaskDelay(pdMS_TO_TICKS(6));
    }
}

class Times {
public:
    void observe(std::int64_t micros)
    {
        const auto index = std::min<std::int64_t>(micros / 1000, bins_.size() - 1);
        ++bins_[index];
        ++samples_;
    }

    unsigned p95() const
    {
        if (samples_ == 0) {
            return 0;
        }
        const auto rank = (samples_ * 95 + 99) / 100;
        unsigned accumulated = 0;
        for (unsigned i = 0; i < bins_.size(); ++i) {
            accumulated += bins_[i];
            if (accumulated >= rank) {
                return i + 1;
            }
        }
        return bins_.size();
    }

private:
    std::array<unsigned, 128> bins_{};
    unsigned samples_ = 0;
};

}

extern "C" void app_main()
{
    static lgfx::LGFX_Device display;
    static lgfx::Panel_CO5300 panel;
    static lgfx::Bus_SPI bus;
    ESP_ERROR_CHECK(waveshare_amoled::initDisplay(display, panel, bus) ? ESP_OK : ESP_FAIL);

    static lgfx::LGFX_Sprite canvas(&display);
    canvas.setColorDepth(16);
    canvas.setPsram(true);
    ESP_ERROR_CHECK(canvas.createSprite(screenSize, screenSize) ? ESP_OK : ESP_ERR_NO_MEM);
    const auto initialInternal = heap_caps_get_total_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    const auto initialExternal = heap_caps_get_total_size(MALLOC_CAP_SPIRAM);
    static TouchTask touch{waveshare_amoled::initTouch(), xQueueCreate(16, sizeof(TouchEvent))};
    ESP_ERROR_CHECK(touch.queue ? ESP_OK : ESP_ERR_NO_MEM);
    ESP_ERROR_CHECK(xTaskCreatePinnedToCore(pollTouch, "cst9217", 3072, &touch, 5, nullptr, 0)
                    == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);

    static Tank tank;
    ESP_LOGI(tag, "Physics step %d Hz, target %d frames/s", physicsHz, frameHz);
    static Times physicsTimes, drawTimes, flushTimes, inputTimes;
    unsigned frames = 0;
    int manifolds = 0, algorithms = 0;
    constexpr std::int64_t frameBudget = 1000000 / frameHz;
    auto now = esp_timer_get_time();
    const auto started = now;
    auto previous = now;
    auto nextFrame = now;
    auto nextReport = now + 5000000;
    std::int64_t simulationCredit = 0;
    std::int64_t firstTap = 0;
    std::optional<TankSnapshot> previousFrame;
    std::int64_t celebrationStart = 0;
    float previousCelebrationSeconds = -1.0f;
    while (true) {
        now = esp_timer_get_time();
        TouchEvent event{};
        if (xQueueReceive(touch.queue, &event, 0) == pdTRUE) {
            ESP_LOGD(tag, "Tap at %d,%d", event.point.x, event.point.y);
            if (const auto side = pumpAt(event.point.x, event.point.y)) {
                if (tank.won()) {
                    tank.restart();
                } else {
                    tank.pump(*side);
                }
                if (firstTap == 0) {
                    firstTap = event.time;
                }
            }
        }

        // Scaled integer accumulator keeps a fixed step independent of the display cadence.
        simulationCredit = std::min(simulationCredit + (now - previous) * physicsHz,
                                   std::int64_t{1000000} * maxCatchUp);
        previous = now;
        while (simulationCredit >= 1000000) {
            const auto start = esp_timer_get_time();
            tank.step(1.0f / physicsHz);
            physicsTimes.observe(esp_timer_get_time() - start);
            simulationCredit -= 1000000;
            manifolds = std::max(manifolds, tank.manifoldCount());
            algorithms = std::max(algorithms, tank.algorithmCount());
            if (esp_timer_get_time() >= nextFrame) {
                break;
            }
        }
        if (esp_timer_get_time() < nextFrame) {
            vTaskDelay(1);
            continue;
        }

        const auto drawStart = esp_timer_get_time();
        const auto frame = tank.snapshot();
        if (frame.won && (!previousFrame || !previousFrame->won)) {
            celebrationStart = drawStart;
        }
        const float celebrationSeconds = frame.won ? (drawStart - celebrationStart) / 1000000.0f : -1.0f;
        const auto drawing = presentTank(display, canvas, frame, previousFrame ? &*previousFrame : nullptr,
                                         (now - started) / 1000000.0f, celebrationSeconds,
                                         previousCelebrationSeconds);
        previousFrame = frame;
        previousCelebrationSeconds = celebrationSeconds;
        const auto finished = esp_timer_get_time();
        drawTimes.observe(drawing);
        flushTimes.observe(finished - drawStart - drawing);
        if (firstTap != 0) {
            inputTimes.observe(finished - firstTap);
            firstTap = 0;
        }
        ++frames;
        // Give idle time even when a frame misses its deadline.
        nextFrame = std::max(nextFrame + frameBudget, finished + 1000);
        if (finished >= nextReport) {
            ESP_LOGI(tag, "%u frames in %.2fs, p95 physics/draw/flush/tap+flush %u/%u/%u/%u ms, "
                     "heap peaks internal/external %zu/%zu bytes, Bullet slots %d/%d",
                     frames, (finished - (nextReport - 5000000)) / 1000000.0,
                     physicsTimes.p95(), drawTimes.p95(), flushTimes.p95(), inputTimes.p95(),
                     initialInternal - heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
                     initialExternal - heap_caps_get_minimum_free_size(MALLOC_CAP_SPIRAM), manifolds, algorithms);
            physicsTimes = {};
            drawTimes = {};
            flushTimes = {};
            inputTimes = {};
            frames = 0;
            nextReport = finished + 5000000;
        }
        vTaskDelay(1);
    }
}
