// SPDX-License-Identifier: GPL-2.0-or-later
#include "board.h"
#include "controls.h"
#include "doomgeneric.h"
#include "wad_store.h"

#include <algorithm>
#include <array>

#include "doomkeys.h"
#include "esp_littlefs.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/queue.h"

extern "C" {
#include "doomtype.h"
#include "m_fixed.h"
extern fixed_t angleturn[3];
extern boolean menuactive;
extern int messageToPrint;
extern boolean messageNeedsInput;
extern int key_nextweapon;
void __real_M_SetConfigDir(char*);
}

namespace {
using namespace doom_runtime;

constexpr int width = DOOMGENERIC_RESX;
constexpr int height = DOOMGENERIC_RESY;
constexpr int viewX = ((waveshare_amoled::screenSize - width) / 2 + 1) & ~1;
constexpr int viewY = 88;
constexpr int controlsLeft = menuButton.x;
constexpr int controlsWidth = 256;
constexpr int bottomTop = 318;
constexpr int bottomHeight = fireButton.y + fireButton.height - bottomTop;
constexpr auto firePin = GPIO_NUM_0;
char configPath[] = "/doom-data/doom/";
char wadPath[] = "/doom-data/doom/game.wad";

struct Sample {
    waveshare_amoled::TouchContact contact;
    std::int64_t timeUs;
};

struct TouchTask {
    i2c_master_dev_handle_t device;
    QueueHandle_t queue;
};

lgfx::LGFX_Device display;
lgfx::LGFX_Sprite topControls(&display);
lgfx::LGFX_Sprite bottomControls(&display);
QueueHandle_t touchQueue;
Controls controls;

void pollTouch(void* context)
{
    const auto& task = *static_cast<TouchTask*>(context);
    for (;;) {
        waveshare_amoled::TouchReport report;
        if (waveshare_amoled::readTouchReport(task.device, report)) {
            if (const auto point = waveshare_amoled::decodeTouch(report)) {
                const Sample sample{*point, esp_timer_get_time()};
                xQueueSend(task.queue, &sample, 0);
            }
        }
        vTaskDelay(pdMS_TO_TICKS(6));
    }
}

Mode mode()
{
    if (messageToPrint && messageNeedsInput) {
        return Mode::confirm;
    }
    return menuactive || messageToPrint ? Mode::menu : Mode::game;
}

bool bootPressed(std::int64_t now)
{
    static bool previous = false;
    static bool pressed = false;
    static std::int64_t changeTime = 0;
    const bool sample = gpio_get_level(firePin) == 0;
    if (sample != previous) {
        previous = sample;
        changeTime = now;
    }
    if (now - changeTime >= 15000) {
        pressed = sample;
    }
    return pressed;
}

bool createOverlay(lgfx::LGFX_Sprite& canvas, int width, int height)
{
    canvas.setColorDepth(16);
    canvas.setPsram(true);
    if (!canvas.createSprite(width, height)) {
        return false;
    }
    canvas.setTextDatum(textdatum_t::middle_center);
    canvas.setFont(&fonts::Font2);
    canvas.setTextColor(0xe71c);
    return true;
}

void drawButton(lgfx::LGFX_Sprite& canvas, int top, Rect rect, const char* label, bool selected = false)
{
    const int x = rect.x - controlsLeft;
    const int y = rect.y - top;
    canvas.fillRoundRect(x + 2, y, rect.width - 4, rect.height, 7, selected ? 0x2ca8 : 0x10a4);
    canvas.drawString(label, x + rect.width / 2, y + rect.height / 2);
}

void drawControls(Mode current, bool strafe)
{
    topControls.fillScreen(0);
    bottomControls.fillScreen(0);
    drawButton(topControls, menuButton.y, menuButton, "Menu");
    if (current == Mode::game) {
        drawButton(topControls, menuButton.y, mapButton, "Map");
        drawButton(topControls, menuButton.y, weaponButton, "Arms");
        drawButton(topControls, menuButton.y, strafeButton, "Strafe", strafe);
        drawButton(bottomControls, bottomTop, fireButton, "Fire");
        bottomControls.drawString("Drag to move and aim", controlsWidth / 2, 19);
    } else if (current == Mode::confirm) {
        drawButton(topControls, menuButton.y, mapButton, "No");
    } else {
        bottomControls.drawString("Drag up or down", controlsWidth / 2, 19);
    }
    drawButton(bottomControls, bottomTop, useButton,
               current == Mode::game ? "Use" : current == Mode::menu ? "Select" : "Yes");
    topControls.pushSprite(controlsLeft, menuButton.y);
    bottomControls.pushSprite(controlsLeft, bottomTop);
}

void showProblem(const char* message)
{
    ESP_LOGW("doom-runtime", "%s", message);
    lgfx::LGFX_Sprite notice(&display);
    if (createOverlay(notice, width, 65)) {
        notice.fillScreen(0);
        notice.drawString(message, width / 2, 16);
        notice.drawString("Install doom/game.wad and restart", width / 2, 46);
        notice.pushSprite(viewX, 196);
    }
}

constexpr std::array<unsigned char, static_cast<unsigned>(Key::count)> engineKeys{
    KEY_UPARROW, KEY_DOWNARROW, KEY_LEFTARROW, KEY_RIGHTARROW, KEY_STRAFE_L, KEY_STRAFE_R,
    KEY_RSHIFT, KEY_FIRE, KEY_USE, KEY_TAB, 'q', KEY_ESCAPE, KEY_ENTER, 'y', 'n'
};
}

extern "C" void __wrap_M_SetConfigDir(char*)
{
    __real_M_SetConfigDir(configPath);
}

extern "C" void DG_Init() {}
extern "C" void DG_SetWindowTitle(const char*) {}

extern "C" std::uint32_t DG_GetTicksMs()
{
    return static_cast<std::uint32_t>(esp_timer_get_time() / 1000);
}

extern "C" void DG_SleepMs(std::uint32_t ms)
{
    vTaskDelay(pdMS_TO_TICKS(ms == 0 ? 1 : ms));
}

extern "C" int DG_GetKey(int* pressed, unsigned char* key)
{
    const auto current = mode();
    Sample sample;
    while (xQueueReceive(touchQueue, &sample, 0) == pdTRUE) {
        if (esp_timer_get_time() - sample.timeUs <= waveshare_amoled::touchSilenceUs) {
            controls.touch(sample.contact, sample.timeUs, current);
        }
    }
    const auto now = esp_timer_get_time();
    if (const auto event = controls.next(now, current, bootPressed(now))) {
        *pressed = event->down;
        *key = engineKeys[static_cast<unsigned>(event->key)];
        return 1;
    }
    return 0;
}

extern "C" void DG_DrawFrame()
{
    // DoomGeneric writes native-endian RGB565 when booted with -gfxmode rgb565.
    const auto* pixels = reinterpret_cast<const std::uint16_t*>(DG_ScreenBuffer);
    // LovyanGFX restarts RAMWR when it splits a converted transfer above 32767 pixels.
    // Set a separate panel window for each band to keep its rows at the correct position.
    constexpr int rowsPerTransfer = 32767 / width;
    for (int row = 0; row < height; row += rowsPerTransfer) {
        const int rows = std::min(rowsPerTransfer, height - row);
        display.pushImage(viewX, viewY + row, width, rows, pixels + row * width);
    }

    static std::optional<Mode> previousMode;
    static bool previousStrafe = false;
    const auto current = mode();
    const bool strafe = controls.strafing();
    if (previousMode != current || previousStrafe != strafe) {
        drawControls(current, strafe);
        previousMode = current;
        previousStrafe = strafe;
    }
}

extern "C" void app_main()
{
    static lgfx::Panel_CO5300 panel;
    static lgfx::Bus_SPI bus;
    ESP_ERROR_CHECK(waveshare_amoled::initDisplay(display, panel, bus) ? ESP_OK : ESP_FAIL);
    display.setSwapBytes(true);
    display.fillScreen(0);

    esp_vfs_littlefs_conf_t fs{};
    fs.base_path = "/doom-data";
    fs.partition_label = "data";
    if (esp_vfs_littlefs_register(&fs) != ESP_OK || !validIwad(wadPath)) {
        showProblem("Missing or invalid IWAD");
        return;
    }
    ESP_ERROR_CHECK(createOverlay(topControls, controlsWidth, menuButton.height) &&
                    createOverlay(bottomControls, controlsWidth, bottomHeight) ? ESP_OK : ESP_ERR_NO_MEM);

    gpio_config_t gpio{};
    gpio.pin_bit_mask = 1ULL << firePin;
    gpio.mode = GPIO_MODE_INPUT;
    gpio.pull_up_en = GPIO_PULLUP_ENABLE;
    ESP_ERROR_CHECK(gpio_config(&gpio));
    touchQueue = xQueueCreate(32, sizeof(Sample));
    ESP_ERROR_CHECK(touchQueue ? ESP_OK : ESP_ERR_NO_MEM);
    static TouchTask touch{waveshare_amoled::initTouch(), touchQueue};
    ESP_ERROR_CHECK(xTaskCreatePinnedToCore(pollTouch, "cst9217", 3072, &touch, 5, nullptr, 0) == pdPASS
                    ? ESP_OK : ESP_ERR_NO_MEM);

    char program[] = "doom-runtime";
    char iwad[] = "-iwad";
    char memory[] = "-mb";
    char megabytes[] = "5";
    char silent[] = "-nosound";
    char graphics[] = "-gfxmode";
    char rgb565[] = "rgb565";
    char* args[]{program, iwad, wadPath, memory, megabytes, silent, graphics, rgb565, nullptr};
    doomgeneric_Create(8, args);
    key_nextweapon = 'q';
    // Touch drags hold the engine's turn keys. Soften their turn at every speed.
    for (auto& turn : angleturn) {
        turn /= 2;
    }
    for (;;) {
        doomgeneric_Tick();
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}
