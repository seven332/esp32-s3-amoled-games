#include <algorithm>
#include <array>
#include <cinttypes>
#include <cstdint>

#include "driver/gpio.h"
#include "driver/i2c_master.h"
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
constexpr int touchTimeoutMs = 20;
#ifdef CONFIG_WATER_RING_PHYSICS_60HZ
constexpr int physicsHz = 60;
#else
constexpr int physicsHz = 120;
#endif
constexpr int frameHz = 30;
constexpr int maxCatchUp = 3;

bool initDisplay(lgfx::LGFX_Device& display, lgfx::Panel_CO5300& panel, lgfx::Bus_SPI& bus)
{
    auto spi = bus.config();
    spi.spi_host = SPI2_HOST;
    // Match the board's verified CO5300 configuration.
    spi.freq_write = 20000000;
    spi.pin_sclk = 38;
    spi.pin_io0 = 4;
    spi.pin_io1 = 5;
    spi.pin_io2 = 6;
    spi.pin_io3 = 7;
    bus.config(spi);

    auto lcd = panel.config();
    lcd.pin_cs = 12;
    lcd.pin_rst = -1;
    lcd.panel_width = screenSize;
    lcd.panel_height = screenSize;
    lcd.memory_width = screenSize + 12;
    lcd.memory_height = screenSize;
    lcd.offset_x = 6;
    lcd.readable = false;
    lcd.invert = false;
    panel.config(lcd);
    panel.setBus(&bus);
    display.setPanel(&panel);

    constexpr auto reset = GPIO_NUM_1;
    ESP_ERROR_CHECK(gpio_set_level(reset, 1));
    ESP_ERROR_CHECK(gpio_set_direction(reset, GPIO_MODE_OUTPUT));
    vTaskDelay(pdMS_TO_TICKS(10));
    ESP_ERROR_CHECK(gpio_set_level(reset, 0));
    vTaskDelay(pdMS_TO_TICKS(200));
    ESP_ERROR_CHECK(gpio_set_level(reset, 1));
    vTaskDelay(pdMS_TO_TICKS(200));
    if (!display.init_without_reset()) {
        return false;
    }
    vTaskDelay(pdMS_TO_TICKS(120));
    display.setBrightness(110);
    return true;
}

i2c_master_dev_handle_t initTouch()
{
    i2c_master_bus_config_t busConfig{};
    busConfig.i2c_port = I2C_NUM_0;
    busConfig.sda_io_num = GPIO_NUM_15;
    busConfig.scl_io_num = GPIO_NUM_14;
    busConfig.clk_source = I2C_CLK_SRC_DEFAULT;
    busConfig.glitch_ignore_cnt = 7;
    busConfig.flags.enable_internal_pullup = true;
    i2c_master_bus_handle_t bus = nullptr;
    ESP_ERROR_CHECK(i2c_new_master_bus(&busConfig, &bus));

    constexpr auto reset = GPIO_NUM_2;
    ESP_ERROR_CHECK(gpio_set_level(reset, 0));
    ESP_ERROR_CHECK(gpio_set_direction(reset, GPIO_MODE_OUTPUT));
    vTaskDelay(pdMS_TO_TICKS(10));
    ESP_ERROR_CHECK(gpio_set_level(reset, 1));
    vTaskDelay(pdMS_TO_TICKS(50));

    i2c_device_config_t config{};
    config.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    config.device_address = 0x5a;
    config.scl_speed_hz = 100000;
    i2c_master_dev_handle_t touch = nullptr;
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus, &config, &touch));
    const std::uint8_t normalMode[] = {0xd1, 0x09};
    ESP_ERROR_CHECK(i2c_master_transmit(touch, normalMode, sizeof(normalMode), touchTimeoutMs));
    return touch;
}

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
            if (const auto point = input.read(report)) {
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
    ESP_ERROR_CHECK(initDisplay(display, panel, bus) ? ESP_OK : ESP_FAIL);

    static lgfx::LGFX_Sprite canvas(&display);
    canvas.setColorDepth(16);
    canvas.setPsram(true);
    ESP_ERROR_CHECK(canvas.createSprite(screenSize, screenSize) ? ESP_OK : ESP_ERR_NO_MEM);
    const auto initialInternal = heap_caps_get_total_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    const auto initialExternal = heap_caps_get_total_size(MALLOC_CAP_SPIRAM);
    static TouchTask touch{initTouch(), xQueueCreate(16, sizeof(TouchEvent))};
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
