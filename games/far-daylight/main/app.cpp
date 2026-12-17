#include "board.h"
#include "fps_meter.h"
#include "survey.h"
#include "view.h"
#include "view_touch.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "nvs.h"
#include "nvs_flash.h"
#include <algorithm>
#include <atomic>
#include <cstdio>
#include <cstring>
#include <new>

namespace {
using namespace far_daylight;
constexpr int left = 42;
constexpr int hudHeight = 34;
constexpr int top = (waveshare_amoled::screenSize-height-hudHeight)/2;
constexpr int hudY = top + height;
constexpr int fpsWidth = 98;
constexpr int fpsHeight = 18;
constexpr int fpsLeft = ((waveshare_amoled::screenSize-fpsWidth)/2+1)&~1;
constexpr int fpsTop = 32;
static_assert(fpsLeft%2==0 && fpsWidth%2==0 && fpsTop%2==0 && fpsHeight%2==0);
static_assert(fpsTop>=0 && fpsTop+fpsHeight<=top);
constexpr int screenRadius = waveshare_amoled::screenSize/2;
constexpr int fpsLeftDx = screenRadius-fpsLeft;
constexpr int fpsRightDx = fpsLeft+fpsWidth-screenRadius;
constexpr int fpsTopDy = screenRadius-fpsTop;
static_assert(fpsLeftDx*fpsLeftDx+fpsTopDy*fpsTopDy < screenRadius*screenRadius);
static_assert(fpsRightDx*fpsRightDx+fpsTopDy*fpsTopDy < screenRadius*screenRadius);
constexpr char tag[] = "far-daylight";
// Versioned atomic NVS blob holding universeSeed, genVersion, clockSeconds, landing pose, and BodyId discoveries.
constexpr char universeSaveKey[] = "universe-v3";
constexpr std::int64_t walkingSaveIntervalUs = 30000000;

struct Input {
    i2c_master_dev_handle_t bus;
    QueueHandle_t samples;
};

void poll(void* opaque)
{
    const auto& input = *static_cast<const Input*>(opaque);
    ViewTouch gesture;
    for (;;) {
        waveshare_amoled::TouchReport report{};
        if (waveshare_amoled::readTouchReport(input.bus, report)) {
            if (auto contact = waveshare_amoled::decodeTouch(report)) {
                const bool inside=contact->x>=left && contact->x<left+width &&
                                  contact->y>=top && contact->y<hudY;
                const auto sample=gesture.update(*contact,esp_timer_get_time(),inside);
                // Keep the gesture origin on the polling task even when rendering misses reports.
                xQueueOverwrite(input.samples,&sample);
            }
        }
        vTaskDelay(pdMS_TO_TICKS(6));
    }
}

unsigned viewedWorldIndex(const Survey& game, float& bestAlignment)
{
    unsigned target=0;
    bestAlignment=-2.0f;
    for (unsigned i=0;i<game.activeWorldCount();++i) {
        const float alignment=dot(unit(game.world(i).center-game.position()),game.forward());
        if (alignment>bestAlignment) {
            bestAlignment=alignment;
            target=i;
        }
    }
    return target;
}

unsigned viewedStarIndex(const Survey& game, float& bestAlignment)
{
    unsigned target=0;
    bestAlignment=-2.0f;
    for (unsigned i=0;i<game.activeStarCount();++i) {
        const float alignment=dot(unit(game.star(i).center-game.position()),game.forward());
        if (alignment>bestAlignment) {
            bestAlignment=alignment;
            target=i;
        }
    }
    return target;
}

unsigned viewedMoonIndex(const Survey& game, float& bestAlignment)
{
    unsigned target=0;
    bestAlignment=-2.0f;
    for (unsigned i=0;i<game.activeMoonCount();++i) {
        const float alignment=dot(unit(game.moon(i).center-game.position()),game.forward());
        if (alignment>bestAlignment) {
            bestAlignment=alignment;
            target=i;
        }
    }
    return target;
}

const char* starKindHint(StarKind kind)
{
    return kind==StarKind::yellowG ? "G-type yellow star" : "M-type red dwarf";
}

const char* moonKindHint(MoonKind kind)
{
    return kind==MoonKind::basaltic ? "Basaltic moon" : "Icy moon";
}

void formatSpaceTarget(char* text, std::size_t size, const char* arrow, const char* name,
                       float distance, float speed)
{
    const float clamped = std::max(0.0f, distance);
    if (clamped >= 10000.0f) {
        std::snprintf(text,size,"%s %s  %.1f km / %.0f m/s",arrow,name,clamped*0.001f,speed);
    } else {
        std::snprintf(text,size,"%s %s  %.0f m / %.0f m/s",arrow,name,clamped,speed);
    }
}

struct HudText {
    char hint[40];
    char detail[92];
};

void setHint(HudText& hud, const char* text)
{
    std::snprintf(hud.hint,sizeof(hud.hint),"%s",text ? text : "");
}

HudText describeHud(const Survey& game)
{
    const bool flying=game.mode()==Mode::flying;
    const bool hasWorlds=game.activeWorldCount()>0;
    const bool hasStars=game.activeStarCount()>0;
    const bool hasMoons=game.activeMoonCount()>0;
    const bool landableWorld=hasWorlds && isLandableWorld(game.world().kind);
    const float altitude=game.altitude();
    const bool inSpace=flying && (!landableWorld || altitude>atmosphere);
    const bool nearHabitat=!flying && game.nearHabitat();
    HudText hud{{}, {}};
    auto& text=hud.detail;
    if (inSpace) {
        const Vec right=unit(cross(game.up(),game.forward()),{1,0,0});
        const auto arrowFor=[&](Vec delta) {
            const float lateral=dot(unit(delta),right);
            return lateral < -0.16f ? "<" : lateral > 0.16f ? ">" :
                   dot(delta,game.forward())<0 ? "TURN" : "^";
        };
        if (hasStars) {
            const unsigned nearestStar=game.nearestStar();
            if (game.nearStarExclusion(nearestStar)) {
                const auto& star=game.star(nearestStar);
                const Vec delta=star.center-game.position();
                setHint(hud,game.starClearance(game.position(),nearestStar)<60.0f
                    ? "Corona thermal limit" : "Inside star corona");
                formatSpaceTarget(text,sizeof(text),arrowFor(delta),star.name,
                                  magnitude(delta)-star.radius,game.speed());
                return hud;
            }
        }
        if (hasWorlds && game.nearWorldExclusion(game.planet())) {
            const auto& world=game.world();
            const Vec delta=world.center-game.position();
            setHint(hud,game.worldExclusionClearance(game.position(),game.planet())<30.0f
                ? "Upper atmosphere limit" : "Gas giant cloud deck");
            formatSpaceTarget(text,sizeof(text),arrowFor(delta),world.name,
                              magnitude(delta)-world.radius,game.speed());
            return hud;
        }
        if (hasMoons) {
            const unsigned nearestMoon=game.nearestMoon();
            if (game.nearMoonExclusion(nearestMoon)) {
                const auto& moon=game.moon(nearestMoon);
                const Vec delta=moon.center-game.position();
                setHint(hud,game.moonExclusionClearance(game.position(),nearestMoon)<18.0f
                    ? "Moon surface clearance" : moonKindHint(moon.kind));
                formatSpaceTarget(text,sizeof(text),arrowFor(delta),moon.name,
                                  magnitude(delta)-moon.radius,game.speed());
                return hud;
            }
        }
        float worldAlign=-2.0f, starAlign=-2.0f, moonAlign=-2.0f;
        const unsigned worldIdx=hasWorlds ? viewedWorldIndex(game,worldAlign) : 0u;
        const unsigned starIdx=hasStars ? viewedStarIndex(game,starAlign) : 0u;
        const unsigned moonIdx=hasMoons ? viewedMoonIndex(game,moonAlign) : 0u;
        if (hasMoons && moonAlign>0.96f && (!hasWorlds || moonAlign>worldAlign) &&
            (!hasStars || moonAlign>starAlign)) {
            const auto& moon=game.moon(moonIdx);
            const Vec delta=moon.center-game.position();
            setHint(hud,moonKindHint(moon.kind));
            formatSpaceTarget(text,sizeof(text),arrowFor(delta),moon.name,
                              magnitude(delta)-moon.radius,game.speed());
            return hud;
        }
        if (hasStars && (!hasWorlds || (starAlign>0.90f && starAlign>worldAlign))) {
            const auto& star=game.star(starIdx);
            const Vec delta=star.center-game.position();
            setHint(hud,starKindHint(star.kind));
            formatSpaceTarget(text,sizeof(text),arrowFor(delta),star.name,
                              magnitude(delta)-star.radius,game.speed());
            return hud;
        }
        if (hasWorlds) {
            const auto& destination=game.world(worldIdx);
            const Vec delta=destination.center-game.position();
            const char* hint = destination.star;
            if (game.inCloud()) {
                hint = "Crossing the dust cloud";
            } else if (destination.kind == WorldKind::gasGiant) {
                hint = hasWorldRings(destination) ? "Ringed gas giant" : "Gas giant";
            }
            setHint(hud,hint);
            formatSpaceTarget(text,sizeof(text),arrowFor(delta),destination.name,
                              magnitude(delta)-destination.radius,game.speed());
            return hud;
        }
        setHint(hud,game.inCloud() ? "Crossing the dust cloud" : "Deep space");
        if (game.distantStarCount()>0) {
            const DistantStar ds=game.distantStar(0);
            const Vec delta=ds.center-game.position();
            formatSpaceTarget(text,sizeof(text),arrowFor(delta),"Distant star",
                              magnitude(delta)-ds.radius,game.speed());
        } else {
            std::snprintf(text,sizeof(text),"SPD %.0f m/s",game.speed());
        }
    } else if (flying) {
        setHint(hud,"Descend to walk / release to brake");
        if (game.communityCount(game.planet())>0) {
            const Vec target=game.bodyToWorld(game.community(game.planet(),game.nearestCommunity()).site,game.planet());
            const Vec delta=target-(game.position()-game.world().center);
            const Vec right=unit(cross(game.up(),game.forward()),{1,0,0});
            const float lateral=dot(unit(delta),right);
            const char* arrow=lateral < -0.18f ? "<" : lateral > 0.18f ? ">" :
                              dot(delta,game.forward())<0 ? "TURN" : "^";
            std::snprintf(text,sizeof(text),"ALT %.0f  SPD %.0f   %s habitat %.0f m",
                          altitude,game.speed(),arrow,magnitude(delta));
        } else {
            std::snprintf(text,sizeof(text),"ALT %.0f  SPD %.0f",altitude,game.speed());
        }
    } else if (nearHabitat) {
        setHint(hud,"Hold to walk / drag up to lift off");
        std::snprintf(text,sizeof(text),"%s",game.habitatActive()?game.world().behavior:game.world().habitat);
    } else {
        setHint(hud,"Hold to walk / drag up to lift off");
        std::snprintf(text,sizeof(text),"%s",game.world().name);
    }
    return hud;
}

struct Frame {
    std::uint16_t* pixels;
    HudText hud;
};

struct Presentation {
    lgfx::LGFX_Device& display;
    QueueHandle_t available;
    QueueHandle_t ready;
    std::atomic<unsigned> presented{0};
};

void present(void* opaque)
{
    auto& output=*static_cast<Presentation*>(opaque);
    auto& display=output.display;
    lgfx::LGFX_Sprite hud(&display);
    hud.setColorDepth(16);
    ESP_ERROR_CHECK(hud.createSprite(width,hudHeight) ? ESP_OK : ESP_ERR_NO_MEM);
    hud.setFont(&fonts::Font2);
    hud.setTextDatum(textdatum_t::middle_center);
    hud.setTextColor(0xd6bb);
    lgfx::LGFX_Sprite fps(&display);
    fps.setColorDepth(16);
    ESP_ERROR_CHECK(fps.createSprite(fpsWidth,fpsHeight) ? ESP_OK : ESP_ERR_NO_MEM);
    fps.setFont(&fonts::Font2);
    fps.setTextDatum(textdatum_t::middle_center);
    fps.setTextColor(0x3f0b);
    HudText last{};
    FpsMeter fpsMeter;
    for (;;) {
        Frame frame;
        xQueueReceive(output.ready,&frame,portMAX_DELAY);
        const bool fpsDirty=fpsMeter.recordFrame(esp_timer_get_time());
        display.startWrite();
        display.pushImage(left,top,width,height,reinterpret_cast<const lgfx::swap565_t*>(frame.pixels));
        if (std::strcmp(frame.hud.hint,last.hint)!=0 || std::strcmp(frame.hud.detail,last.detail)!=0) {
            hud.fillScreen(0x0843);
            hud.drawString(frame.hud.hint,width/2,8);
            hud.drawString(frame.hud.detail,width/2,24);
            hud.pushSprite(left,hudY);
            last=frame.hud;
        }
        if (fpsDirty) {
            char fpsText[16];
            fpsMeter.format(fpsText,sizeof(fpsText));
            fps.fillScreen(0x0000);
            fps.drawString(fpsText,fpsWidth/2,fpsHeight/2);
            fps.pushSprite(fpsLeft,fpsTop);
        }
        display.endWrite();
        // Rendering owns this buffer again only after the display has consumed it.
        output.presented.fetch_add(1,std::memory_order_relaxed);
        xQueueSend(output.available,&frame.pixels,portMAX_DELAY);
    }
}

struct RenderWorker {
    static constexpr std::int64_t idleYieldIntervalUs = 500000;
    static constexpr std::uint32_t stackBytes = 6144;

    TaskHandle_t task = nullptr;
    SemaphoreHandle_t done = nullptr;
    std::atomic<int> next{0};
    int count = 0;
    scene::ParallelExecutor::TaskFn fn = nullptr;
    void* job = nullptr;

    bool start()
    {
        done = xSemaphoreCreateBinary();
        if (!done) return false;
        // Priority 1 sits strictly below touch (5) and display (3) so Core 0 renders only while idle.
        if (xTaskCreatePinnedToCore(entry,"render",stackBytes,this,1,&task,0)!=pdPASS) {
            vSemaphoreDelete(done);
            done = nullptr;
            task = nullptr;
            return false;
        }
        return true;
    }

    scene::ParallelExecutor executor()
    {
        return task ? scene::ParallelExecutor{run,this} : scene::ParallelExecutor{};
    }

    static void run(void* ctx,int count,scene::ParallelExecutor::TaskFn fn,void* job)
    {
        auto& self = *static_cast<RenderWorker*>(ctx);
        self.count = count;
        self.fn = fn;
        self.job = job;
        self.next.store(0,std::memory_order_relaxed);
        xTaskNotifyGive(self.task);
        for (;;) {
            const int idx = self.next.fetch_add(1,std::memory_order_relaxed);
            if (idx>=count) break;
            fn(job,idx,0);
        }
        xSemaphoreTake(self.done,portMAX_DELAY);
    }

    static void entry(void* opaque)
    {
        auto& self = *static_cast<RenderWorker*>(opaque);
        auto lastYield = esp_timer_get_time();
        for (;;) {
            ulTaskNotifyTake(pdTRUE,portMAX_DELAY);
            // Yield periodically after present() has blocked on output.ready so IDLE0 stays fed under the WDT.
            if (esp_timer_get_time()-lastYield >= idleYieldIntervalUs) {
                vTaskDelay(1);
                lastYield = esp_timer_get_time();
            }
            const int count = self.count;
            const auto fn = self.fn;
            void* const job = self.job;
            for (;;) {
                const int idx = self.next.fetch_add(1,std::memory_order_relaxed);
                if (idx>=count) break;
                fn(job,idx,1);
            }
            xSemaphoreGive(self.done);
        }
    }
};
}

extern "C" void app_main()
{
    static lgfx::LGFX_Device display;
    static lgfx::Panel_CO5300 panel;
    static lgfx::Bus_SPI bus;
    ESP_ERROR_CHECK(waveshare_amoled::initDisplay(display,panel,bus) ? ESP_OK : ESP_FAIL);
    constexpr std::uint32_t displayClockHz = 40000000;
    bus.setClock(displayClockHz);
    display.fillScreen(0);
    static Presentation output{display,xQueueCreate(2,sizeof(std::uint16_t*)),xQueueCreate(1,sizeof(Frame))};
    ESP_ERROR_CHECK(output.available && output.ready ? ESP_OK : ESP_ERR_NO_MEM);
    constexpr auto bufferBytes=width*height*sizeof(std::uint16_t);
    for (int i=0;i<2;++i) {
        auto* const pixels=static_cast<std::uint16_t*>(heap_caps_malloc(bufferBytes,MALLOC_CAP_SPIRAM|MALLOC_CAP_8BIT));
        ESP_ERROR_CHECK(pixels ? ESP_OK : ESP_ERR_NO_MEM);
        xQueueSend(output.available,&pixels,0);
    }
    auto* const terrainDepth=static_cast<std::uint16_t*>(heap_caps_malloc(bufferBytes,MALLOC_CAP_SPIRAM|MALLOC_CAP_8BIT));
    ESP_ERROR_CHECK(terrainDepth ? ESP_OK : ESP_ERR_NO_MEM);

    nvs_handle_t history{};
    const auto init = nvs_flash_init();
    const bool writable = init == ESP_OK && nvs_open("far-daylight",NVS_READWRITE,&history) == ESP_OK;
    static Survey game;
    static UniverseSave saveState{};
    static std::uint8_t saveBlob[maxUniverseSaveBytes]{};
    bool hasLastLanding = false;
    LandingPose lastLanding{};
    if (writable) {
        std::size_t blobSize = 0;
        const auto probe = nvs_get_blob(history,universeSaveKey,nullptr,&blobSize);
        if (probe == ESP_OK && blobSize >= minUniverseSaveBytes && blobSize <= maxUniverseSaveBytes) {
            if (nvs_get_blob(history,universeSaveKey,saveBlob,&blobSize) == ESP_OK &&
                decodeUniverseSave(saveBlob,blobSize,saveState) && game.loadSave(saveState)) {
                hasLastLanding = saveState.hasLanding;
                if (hasLastLanding) lastLanding = saveState.landing;
            } else {
                ESP_LOGW(tag,"Ignoring invalid %s state; starting fresh",universeSaveKey);
            }
        } else if (probe != ESP_ERR_NVS_NOT_FOUND) {
            ESP_LOGW(tag,"Ignoring incompatible %s blob (%u bytes); starting fresh",
                     universeSaveKey,static_cast<unsigned>(blobSize));
        }
    } else {
        ESP_LOGW(tag,"Discovery storage unavailable");
    }
    void* const spaceMemory=heap_caps_malloc(sizeof(SpaceMaps),MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    ESP_ERROR_CHECK(spaceMemory ? ESP_OK : ESP_ERR_NO_MEM);
    static RenderWorker worker;
    if (!worker.start()) ESP_LOGW(tag,"Render worker unavailable; using single core");
    static View view(*new (spaceMemory) SpaceMaps,worker.executor());
    static Input input{waveshare_amoled::initTouch(),xQueueCreate(1,sizeof(TouchSample))};
    ESP_ERROR_CHECK(input.samples ? ESP_OK : ESP_ERR_NO_MEM);
    ESP_ERROR_CHECK(xTaskCreatePinnedToCore(poll,"touch",3072,&input,5,nullptr,0)==pdPASS ? ESP_OK : ESP_ERR_NO_MEM);
    ESP_ERROR_CHECK(xTaskCreatePinnedToCore(present,"display",4096,&output,3,nullptr,0)==pdPASS ? ESP_OK : ESP_ERR_NO_MEM);
    constexpr std::int64_t idleYieldIntervalUs = 500000;
    auto previous = esp_timer_get_time();
    auto report = previous;
    auto lastYield = previous;
    std::uint32_t savedRevision = game.discoveryRevision();
    bool landingDirty = false;
    std::int64_t lastSaveUs = previous;
    std::int64_t nextSave = 0;
    for (;;) {
        std::uint16_t* pixels=nullptr;
        xQueueReceive(output.available,&pixels,portMAX_DELAY);
        TouchSample sample;
        xQueuePeek(input.samples,&sample,0);
        const auto now = esp_timer_get_time();
        const auto before = game.mode();
        game.step((now-previous)*0.000001f,sample.at(now));
        previous = now;
        const bool touchedDown = before == Mode::flying && game.mode() == Mode::walking;
        const bool walkingCheckpoint = game.mode() == Mode::walking && (now - lastSaveUs >= walkingSaveIntervalUs);
        const bool discoveryChanged = savedRevision != game.discoveryRevision();
        if (touchedDown || (game.mode() == Mode::walking && (walkingCheckpoint || discoveryChanged))) {
            const LandingPose pose = game.landingPose();
            if (pose.worldId != 0ull) {
                lastLanding = pose;
                hasLastLanding = true;
                landingDirty = true;
            }
        }
        if (writable && now >= nextSave && (discoveryChanged || landingDirty)) {
            game.exportSave(saveState,hasLastLanding,hasLastLanding ? &lastLanding : nullptr);
            const std::size_t encodedBytes = encodeUniverseSave(saveState,saveBlob,sizeof(saveBlob));
            const auto writeErr = encodedBytes > 0
                ? nvs_set_blob(history,universeSaveKey,saveBlob,encodedBytes) : ESP_ERR_INVALID_ARG;
            const auto commitErr = writeErr == ESP_OK ? nvs_commit(history) : writeErr;
            if (commitErr == ESP_OK) {
                savedRevision = game.discoveryRevision();
                landingDirty = false;
                lastSaveUs = now;
            } else {
                ESP_LOGW(tag,"Survey save failed");
                nextSave = now+2000000;
            }
        }
        view.draw(game,pixels,terrainDepth,false);
        const Frame frame{pixels,describeHud(game)};
        xQueueSend(output.ready,&frame,portMAX_DELAY);
        if (now-report >= 5000000) {
            const auto frames=output.presented.exchange(0,std::memory_order_relaxed);
            ESP_LOGI(tag,"%.1f viewport updates/s",frames*1000000.0/(now-report));
            report = now;
        }
        if (esp_timer_get_time()-lastYield >= idleYieldIntervalUs) {
            vTaskDelay(1);
            lastYield = esp_timer_get_time();
        }
    }
}
