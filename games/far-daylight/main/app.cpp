#include "board.h"
#include "survey.h"
#include "touch-hold.h"
#include "view.h"
#include "esp_heap_caps.h"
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

Hud hud(const Survey& game, unsigned target)
{
    switch (game.mode()) {
    case Mode::parked: return {"Drag up and hold to lift off",game.nearHabitat()?"Observe":"", "Leave ship"};
    case Mode::walking: return {game.nearHabitat()?game.message():"Hold to walk / drag to look",
                               game.nearHabitat()?"Observe":"",game.canBoard()?"Board":""};
    case Mode::flying:
        if (game.altitude() > atmosphere) {
            return {game.inCloud()?"Crossing the dust cloud":game.world(target).star,
                    "Next bearing",game.cruise()?"Cruise off":"Cruise on"};
        }
        return {game.altitude()<4 && *game.message() ? game.message() : "Drag down at low speed to land","",""};
    }
    return {};
}

void drawHud(lgfx::LGFX_Sprite& screen,const Survey& game,unsigned target)
{
    const auto h=hud(game,target);
    screen.fillScreen(0x0843);
    screen.setTextDatum(textdatum_t::middle_center);
    screen.setTextColor(0xd6bb);
    screen.drawString(h.text,width/2,10);
    char text[92]{};
    if (game.mode()==Mode::flying && game.altitude()>atmosphere) {
        const auto& destination=game.world(target);
        const Vec delta=destination.center-game.position();
        const Vec right=unit(cross(game.up(),game.forward()),{1,0,0});
        const float lateral=dot(unit(delta),right);
        const char* arrow=lateral < -0.16f ? "<" : lateral > 0.16f ? ">" :
                          dot(delta,game.forward())<0 ? "TURN" : "^";
        std::snprintf(text,sizeof(text),"%s %s  %.0f m / %.0f m/s",
                      arrow,destination.name,magnitude(delta)-destination.radius,game.speed());
    } else if (game.mode()==Mode::flying) {
        const Vec delta=game.world().site-game.position();
        const Vec right=unit(cross(game.up(),game.forward()),{1,0,0});
        const float lateral=dot(unit(delta),right);
        const char* arrow=lateral < -0.18f ? "<" : lateral > 0.18f ? ">" :
                          dot(delta,game.forward())<0 ? "TURN" : "^";
        std::snprintf(text,sizeof(text),"ALT %.0f  SPD %.0f   %s habitat %.0f m",
                      game.altitude(),game.speed(),arrow,magnitude(delta));
    } else if (game.nearHabitat()) {
        std::snprintf(text,sizeof(text),"%s",game.habitatActive()?game.world().habitat:"Quiet interval");
    } else if (game.mode()==Mode::walking) {
        const Vec delta=game.ship()-game.position();
        const Vec right=unit(cross(game.up(),game.forward()),{1,0,0});
        const float lateral=dot(unit(delta),right);
        const char* arrow=lateral < -0.18f ? "<" : lateral > 0.18f ? ">" :
                          dot(delta,game.forward())<0 ? "TURN" : "^";
        std::snprintf(text,sizeof(text),"%s Probe  %.0f m",arrow,magnitude(delta));
    } else {
        std::snprintf(text,sizeof(text),"%s",game.world().name);
    }
    screen.drawString(text,width/2,27);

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
    auto* const terrainDepth=static_cast<std::uint16_t*>(
        heap_caps_malloc(width*height*sizeof(std::uint16_t),MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    ESP_ERROR_CHECK(terrainDepth ? ESP_OK : ESP_ERR_NO_MEM);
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
    Parking parking{};
    std::size_t parkingSize = sizeof(parking);
    if (writable && nvs_get_blob(history,"parking-v1",&parking,&parkingSize)==ESP_OK &&
        parkingSize==sizeof(parking)) game.restore(parking);
    static View view;
    static Input input{waveshare_amoled::initTouch(),xQueueCreate(32,sizeof(Sample))};
    ESP_ERROR_CHECK(input.samples ? ESP_OK : ESP_ERR_NO_MEM);
    ESP_ERROR_CHECK(xTaskCreatePinnedToCore(poll,"touch",3072,&input,5,nullptr,0)==pdPASS ? ESP_OK : ESP_ERR_NO_MEM);
    waveshare_amoled::TouchHold hold;
    bool flightGesture = false;
    int originX = 0, originY = 0, x = 0, y = 0;
    unsigned target = 0;
    auto previous = esp_timer_get_time();
    auto report = previous;
    unsigned frames = 0;
    bool parkingDirty = false;
    std::int64_t nextSave = 0;
    for (;;) {
        const auto now = esp_timer_get_time();
        Sample sample{};
        while (xQueueReceive(input.samples,&sample,0)==pdTRUE) {
            const auto& pt = sample.contact;
            if (hold.update(pt.down,sample.time) && now-sample.time <= waveshare_amoled::touchSilenceUs) {
                const bool inWidth = pt.x >= left && pt.x < left+width;
                flightGesture = inWidth && pt.y >= top && pt.y < controlY;
                originX = pt.x;
                originY = pt.y;
                if (inWidth && pt.y >= controlY+36 && pt.y < controlY+controlsHeight) {
                    const bool right = pt.x >= left+width/2;
                    if (!right && game.mode()==Mode::flying && game.altitude()>atmosphere)
                        target = (target+1)%worldCount;
                    else
                        game.action(right);
                }
            }
            if (pt.down) { x = pt.x; y = pt.y; }
        }
        const bool moving = flightGesture && hold.active(now);
        const auto before = game.mode();
        game.step((now-previous)*0.000001f,{moving,moving?(x-originX)/76.0f:0,
                                          moving?(originY-y)/72.0f:0});
        previous = now;
        const bool touchedDown = before == Mode::flying && game.mode() == Mode::parked;
        if (touchedDown) {
            parking = game.parking();
            parkingDirty = true;
        }
        if (writable && now >= nextSave && (saved != game.discoveries() || parkingDirty)) {
            const auto records = nvs_set_u8(history,"records",game.discoveries());
            const auto stopped = parkingDirty
                ? nvs_set_blob(history,"parking-v1",&parking,sizeof(parking)) : ESP_OK;
            const auto commit = nvs_commit(history);
            if (records == ESP_OK && stopped == ESP_OK && commit == ESP_OK) {
                saved = game.discoveries();
                parkingDirty = false;
            } else {
                ESP_LOGW(tag,"Survey save failed");
                nextSave = now+2000000;
            }
        }
        view.draw(game,static_cast<std::uint16_t*>(scene.getBuffer()),terrainDepth);
        scene.pushSprite(left,top);
        drawHud(controls,game,target);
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
