#include "board.h"
#include "game.h"

#include <algorithm>
#include <array>
#include <cinttypes>
#include <cstdio>
#include <optional>

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/queue.h"

namespace {
using namespace signal_vault;

constexpr char tag[] = "signal-vault";
constexpr int width = 320;
constexpr int height = 200;
// Round the centered origin up to an even column for the CO5300.
constexpr int left = ((screenSize - width) / 2 + 1) & ~1;
constexpr int top = 86;
constexpr int controlsTop = 294;
constexpr int controlsHeight = 132;
constexpr std::int64_t frameBudget = 1000000 / 30;
static_assert(left % 2 == 0 && width % 2 == 0);
static_assert(screenSize == waveshare_amoled::screenSize);

constexpr std::uint16_t rgb(int r, int g, int b)
{
    return ((r & 248) << 8) | ((g & 252) << 3) | (b >> 3);
}

struct Sample {
    Contact contact;
    std::int64_t timeUs;
};

#ifdef CONFIG_SIGNAL_VAULT_TOUCH_DEBUG
constexpr int debugWidth = 232;
constexpr int debugHeight = 36;
constexpr int debugLeft = ((screenSize - debugWidth) / 2 + 1) & ~1;
constexpr int debugTop = 44;
constexpr std::int64_t debugIntervalUs = 100000;

class TouchDebug {
public:
    void record(const Sample& sample, bool action)
    {
        if (sample.contact.down) {
            point = sample.contact;
        } else {
            point.down = false;
        }
        sampleTime = sample.timeUs;
        actionTaps += action;
    }

    void draw(lgfx::LGFX_Sprite& canvas, std::int64_t now)
    {
        if (now < nextDraw) {
            return;
        }
        nextDraw = now + debugIntervalUs;
        std::array<char, 32> touchLabel{};
        if (point.x < 0) {
            std::snprintf(touchLabel.data(), touchLabel.size(), "Touch --");
        } else {
            const char* state = !point.down ? "UP"
                              : now - sampleTime > waveshare_amoled::touchSilenceUs ? "TIMEOUT"
                                                                                : "DOWN";
            std::snprintf(touchLabel.data(), touchLabel.size(), "Touch %d,%d  %s", point.x, point.y, state);
        }
        if (touchLabel == previousLabel && actionTaps == previousTaps) {
            return;
        }
        previousLabel = touchLabel;
        previousTaps = actionTaps;
        char actionLabel[24];
        std::snprintf(actionLabel, sizeof(actionLabel), "Action taps %u", actionTaps);
        canvas.fillScreen(rgb(0, 0, 0));
        canvas.setTextDatum(textdatum_t::middle_center);
        canvas.setFont(&fonts::Font2);
        canvas.setTextColor(rgb(170, 192, 210));
        canvas.drawString(touchLabel.data(), debugWidth / 2, 9);
        canvas.drawString(actionLabel, debugWidth / 2, 26);
        canvas.pushSprite(debugLeft, debugTop);
    }

private:
    Contact point{false, -1, -1};
    std::int64_t sampleTime = 0;
    std::int64_t nextDraw = 0;
    unsigned actionTaps = 0;
    unsigned previousTaps = 0;
    std::array<char, 32> previousLabel{};
};
#endif

struct TouchTask {
    i2c_master_dev_handle_t device;
    QueueHandle_t queue;
};

void pollTouch(void* context)
{
    const auto& task = *static_cast<TouchTask*>(context);
    constexpr std::uint8_t address[]{0xd0, 0x00};
    constexpr std::uint8_t acknowledge[]{0xd0, 0x00, 0xab};
    constexpr int timeout = waveshare_amoled::touchTimeoutMs;
    for (;;) {
        TouchReport report;
        if (i2c_master_transmit_receive(task.device, address, sizeof(address), report.data(), report.size(), timeout) == ESP_OK &&
            i2c_master_transmit(task.device, acknowledge, sizeof(acknowledge), timeout) == ESP_OK) {
            if (const auto contact = decodeTouch(report)) {
                const Sample sample{*contact, esp_timer_get_time()};
                xQueueSend(task.queue, &sample, 0);
            }
        }
        vTaskDelay(pdMS_TO_TICKS(6));
    }
}

void drawScene(lgfx::LGFX_Sprite& canvas, const Game& game)
{
    canvas.fillRect(0, 0, width, height / 2, rgb(12, 22, 38));
    canvas.fillRect(0, height / 2, width, height / 2, rgb(31, 39, 50));
    const auto facing = game.direction();
    for (int x = 0; x < width; x += 2) {
        // Use the interaction ray for the stripe under the crosshair.
        const float lens = (2.0f * x / width - 1.0f) * 0.66f;
        const auto hit = game.cast({facing.x - facing.y * lens, facing.y + facing.x * lens});
        const int half = static_cast<int>(std::min(height / 2.0f, 86.0f / std::max(0.1f, hit.depth)));
        const float light = (hit.side ? 0.74f : 1.0f) / (1.0f + 0.18f * hit.depth);
        const auto color = hit.tile == 'B' ? rgb(29 * light, 234 * light, 208 * light)
                         : hit.tile == 'D' ? rgb(244 * light, 149 * light, 62 * light)
                                           : rgb(93 * light, 137 * light, 171 * light);
        canvas.fillRect(x, height / 2 - half, 2, 2 * half, color);
    }
    const auto crosshair = game.scanned() ? rgb(123, 255, 191) : rgb(230, 235, 244);
    canvas.drawFastHLine(width / 2 - 5, height / 2, 11, crosshair);
    canvas.drawFastVLine(width / 2, height / 2 - 5, 11, crosshair);
}

enum class Controls { scanSignal, lockedDoor, approachDoor, useDoor, walkThrough, replay };

void drawControls(lgfx::LGFX_Sprite& canvas, Controls state)
{
    canvas.fillScreen(rgb(0, 0, 0));
    canvas.setTextDatum(textdatum_t::middle_center);
    canvas.setFont(&fonts::Font2);
    canvas.setTextColor(rgb(200, 224, 240));
    const char* objective = state == Controls::replay ? "SIGNAL VAULT CLEAR"
                           : state == Controls::walkThrough ? "Walk through the doorway"
                           : state == Controls::useDoor ? "Door in reach"
                           : state == Controls::lockedDoor ? "Door locked. Scan the cyan signal"
                           : state == Controls::approachDoor ? "Get close and aim at the amber door"
                                                           : "Aim at the cyan signal";
    canvas.drawString(objective, width / 2, 17);
    canvas.drawString("Drag to move and turn", width / 2, 52);
    if (state == Controls::useDoor || state == Controls::replay) {
        const int buttonY = actionTop - controlsTop;
        canvas.fillRoundRect(97, buttonY, 126, 34, 10, rgb(167, 230, 218));
        canvas.setTextColor(rgb(11, 29, 38));
        canvas.drawString(state == Controls::replay ? "Replay" : "Use door", width / 2, buttonY + 17);
    }
}

}

extern "C" void app_main()
{
    static lgfx::LGFX_Device display;
    static lgfx::Panel_CO5300 panel;
    static lgfx::Bus_SPI bus;
    ESP_ERROR_CHECK(waveshare_amoled::initDisplay(display, panel, bus) ? ESP_OK : ESP_FAIL);
    display.fillScreen(0);

    lgfx::LGFX_Sprite scene(&display);
    scene.setColorDepth(16);
    scene.setPsram(true);
    ESP_ERROR_CHECK(scene.createSprite(width, height) ? ESP_OK : ESP_ERR_NO_MEM);
    lgfx::LGFX_Sprite controls(&display);
    controls.setColorDepth(16);
    controls.setPsram(true);
    ESP_ERROR_CHECK(controls.createSprite(width, controlsHeight) ? ESP_OK : ESP_ERR_NO_MEM);

#ifdef CONFIG_SIGNAL_VAULT_TOUCH_DEBUG
    lgfx::LGFX_Sprite debugCanvas(&display);
    debugCanvas.setColorDepth(16);
    debugCanvas.setPsram(true);
    ESP_ERROR_CHECK(debugCanvas.createSprite(debugWidth, debugHeight) ? ESP_OK : ESP_ERR_NO_MEM);
    TouchDebug debug;
#endif

    static TouchTask touch{waveshare_amoled::initTouch(), xQueueCreate(32, sizeof(Sample))};
    ESP_ERROR_CHECK(touch.queue ? ESP_OK : ESP_ERR_NO_MEM);
    ESP_ERROR_CHECK(xTaskCreatePinnedToCore(pollTouch, "cst9217", 3072, &touch, 5, nullptr, 0) == pdPASS
                    ? ESP_OK : ESP_ERR_NO_MEM);

    Gesture gesture;
    Game game;
    std::optional<Controls> previousControls;
    auto previous = esp_timer_get_time();
    auto windowStart = previous;
    unsigned frames = 0;
    std::int64_t peakRender = 0;
    for (;;) {
        const auto now = esp_timer_get_time();
        Sample sample;
        while (xQueueReceive(touch.queue, &sample, 0) == pdTRUE) {
            const bool action = gesture.update(sample.contact, sample.timeUs) &&
                                now - sample.timeUs <= waveshare_amoled::touchSilenceUs;
#ifdef CONFIG_SIGNAL_VAULT_TOUCH_DEBUG
            debug.record(sample, action);
#endif
            if (action) {
                game.interact();
            }
        }
        game.step(gesture.motion(now), (now - previous) / 1000000.0f);
        previous = now;
        drawScene(scene, game);
        scene.pushSprite(left, top);
        const auto door = game.doorStatus();
        const auto controlState = game.complete() ? Controls::replay
                                : game.doorOpen() ? Controls::walkThrough
                                : door == DoorStatus::ready ? Controls::useDoor
                                : door == DoorStatus::locked ? Controls::lockedDoor
                                : game.scanned() ? Controls::approachDoor : Controls::scanSignal;
        if (controlState != previousControls) {
            drawControls(controls, controlState);
            controls.pushSprite(left, controlsTop);
            previousControls = controlState;
        }
#ifdef CONFIG_SIGNAL_VAULT_TOUCH_DEBUG
        debug.draw(debugCanvas, now);
#endif
        const auto end = esp_timer_get_time();
        peakRender = std::max(peakRender, end - now);
        ++frames;
        if (end - windowStart >= 5000000) {
            ESP_LOGI(tag, "%.1f fps, peak update and flush %" PRId64 " us",
                     frames * 1000000.0 / (end - windowStart), peakRender);
            windowStart = end;
            frames = 0;
            peakRender = 0;
        }
        vTaskDelay(pdMS_TO_TICKS(std::max<std::int64_t>(1, (frameBudget - (end - now) + 999) / 1000)));
    }
}
