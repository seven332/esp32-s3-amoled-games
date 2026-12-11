#include "board.h"
#include "survey.h"
#include "touch-hold.h"
#include "view.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/queue.h"
#include "nvs.h"
#include "nvs_flash.h"
#include <algorithm>
#include <cmath>
#include <cstdio>

namespace {
using namespace far_daylight;
constexpr int left = 42;
constexpr int top = 41;
constexpr int controlsHeight = 64;
constexpr int controlY = top + height;
constexpr char tag[] = "far-daylight";

struct Sample {
    waveshare_amoled::TouchContact contact;
    std::int64_t time;
};
struct Input {
    i2c_master_dev_handle_t bus;
    QueueHandle_t samples;
};

void poll(void* opaque)
{
    const auto& input = *static_cast<const Input*>(opaque);
    for (;;) {
        waveshare_amoled::TouchReport report{};
        if (waveshare_amoled::readTouchReport(input.bus, report)) {
            if (auto contact = waveshare_amoled::decodeTouch(report)) {
                Sample sample{*contact,esp_timer_get_time()};
                xQueueSend(input.samples,&sample,0);
            }
        }
        vTaskDelay(pdMS_TO_TICKS(6));
    }
}

struct Hud {
    const char* text;
    const char* leftAction;
    const char* rightAction;
};

Hud hud(const Survey& game)
{
    switch (game.phase()) {
    case Phase::orbit: return {game.canDescend() ? "Entry corridor in range" : "Hold view to approach",
                              "Next world",game.canDescend() ? "Descend" : ""};
    case Phase::entry: return {"ATMOSPHERIC ENTRY","",""};
    case Phase::ascent: return {"RETURN TO ORBIT","",""};
    case Phase::flight: return {game.canLand() ? "Landing site in range" : "Hold and drag to fly",
                               "",game.canLand() ? "Land" : ""};
    case Phase::landed: return {game.message(),"Observe","Lift off"};
    }
    return {};
}

void drawHud(lgfx::LGFX_Sprite& screen,const Survey& game)
{
    const auto h = hud(game);
    screen.fillScreen(0x0843);
    screen.setTextDatum(textdatum_t::middle_center);
    screen.setTextColor(0xd6bb);
    screen.drawString(h.text,width/2,11);
    if (game.phase() == Phase::orbit) {
        char text[48];
        const auto bits = game.records();
        std::snprintf(text,sizeof(text),"%s  %u/3",game.world().name,
                      (bits&1u)+((bits>>1)&1u)+((bits>>2)&1u));
        screen.drawString(text,width/2,28);
    } else if (game.phase() == Phase::flight) {
        const float dx = game.world().siteX-game.x(), dz = game.world().siteZ-game.z();
        const float bearing = std::remainder(std::atan2(dx,dz)-game.heading(),6.2831853f);
        const char* cue = bearing < -0.26f ? "<" : bearing > 0.26f ? ">" : "^";
        char text[65];
        std::snprintf(text,sizeof(text),"%s  Signal %.0f m   Speed %.0f",cue,std::hypot(dx,dz),game.speed());
        screen.drawString(text,width/2,32);
        if (!game.canLand()) screen.drawString("Release to brake",width/2,51);
    } else if (game.phase() == Phase::landed) {
        screen.drawString(game.habitatActive() ? game.world().habitat : "Quiet interval",width/2,28);
    }
    for (int i = 0; i < 2; ++i) {
        const char* label = i ? h.rightAction : h.leftAction;
        if (!*label) continue;
        screen.fillRoundRect(i*192+10,38,172,24,5,0x9e56);
        screen.setTextColor(0x0843);
        screen.drawString(label,i*192+96,50);
    }
}
}

extern "C" void app_main()
{
    static lgfx::LGFX_Device display;
    static lgfx::Panel_CO5300 panel;
    static lgfx::Bus_SPI bus;
    ESP_ERROR_CHECK(waveshare_amoled::initDisplay(display,panel,bus) ? ESP_OK : ESP_FAIL);
    display.fillScreen(0);
    lgfx::LGFX_Sprite scene(&display), controls(&display);
    scene.setColorDepth(16);
    scene.setPsram(true);
    ESP_ERROR_CHECK(scene.createSprite(width,height) ? ESP_OK : ESP_ERR_NO_MEM);
    controls.setColorDepth(16);
    ESP_ERROR_CHECK(controls.createSprite(width,controlsHeight) ? ESP_OK : ESP_ERR_NO_MEM);
    controls.setFont(&fonts::Font2);

    nvs_handle_t history{};
    const auto init = nvs_flash_init();
    const bool writable = init == ESP_OK && nvs_open("far-daylight",NVS_READWRITE,&history) == ESP_OK;
    std::uint8_t saved = 0;
    if (writable) nvs_get_u8(history,"records",&saved);
    else ESP_LOGW(tag,"Discovery storage unavailable");
    Survey game(saved);
    static View view;
    static Input input{waveshare_amoled::initTouch(),xQueueCreate(32,sizeof(Sample))};
    ESP_ERROR_CHECK(input.samples ? ESP_OK : ESP_ERR_NO_MEM);
    ESP_ERROR_CHECK(xTaskCreatePinnedToCore(poll,"touch",3072,&input,5,nullptr,0)==pdPASS ? ESP_OK : ESP_ERR_NO_MEM);
    waveshare_amoled::TouchHold hold;
    bool flightGesture = false;
    int origin = 0, x = 0;
    auto previous = esp_timer_get_time();
    auto report = previous;
    unsigned frames = 0;
    for (;;) {
        const auto now = esp_timer_get_time();
        Sample sample{};
        while (xQueueReceive(input.samples,&sample,0)==pdTRUE) {
            const auto& pt = sample.contact;
            if (hold.update(pt.down,sample.time) && now-sample.time <= waveshare_amoled::touchSilenceUs) {
                const bool inWidth = pt.x >= left && pt.x < left+width;
                flightGesture = inWidth && pt.y >= top && pt.y < controlY &&
                                (game.phase()==Phase::flight || game.phase()==Phase::orbit);
                origin = pt.x;
                if (inWidth && pt.y >= controlY+36 && pt.y < controlY+controlsHeight) {
                    game.action(pt.x >= left+width/2);
                }
            }
            if (pt.down) x = pt.x;
        }
        game.step((now-previous)*0.000001f,flightGesture && hold.active(now),(x-origin)/76.0f);
        previous = now;
        if (saved != game.discoveries()) {
            saved = game.discoveries();
            if (writable) {
                const auto err = nvs_set_u8(history,"records",saved);
                if (err != ESP_OK || nvs_commit(history) != ESP_OK) ESP_LOGW(tag,"Discovery save failed");
            }
        }
        view.draw(game,static_cast<std::uint16_t*>(scene.getBuffer()));
        scene.pushSprite(left,top);
        drawHud(controls,game);
        controls.pushSprite(left,controlY);
        ++frames;
        if (now-report >= 5000000) {
            ESP_LOGI(tag,"%.1f viewport updates/s",frames*1000000.0/(now-report));
            frames = 0;
            report = now;
        }
        vTaskDelay(1);
    }
}
