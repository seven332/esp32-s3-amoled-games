#include "board.h"
#include "scene.h"

#include <array>
#include <new>

#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"

extern const std::uint8_t earthDayStart[] asm("_binary_earth_day_jpg_start");
extern const std::uint8_t earthDayEnd[] asm("_binary_earth_day_jpg_end");
extern const std::uint8_t earthNightStart[] asm("_binary_earth_night_jpg_start");
extern const std::uint8_t earthNightEnd[] asm("_binary_earth_night_jpg_end");
extern const std::uint8_t moonStart[] asm("_binary_moon_jpg_start");
extern const std::uint8_t moonEnd[] asm("_binary_moon_jpg_end");
extern const std::uint8_t marsStart[] asm("_binary_mars_jpg_start");
extern const std::uint8_t marsEnd[] asm("_binary_mars_jpg_end");
extern const std::uint8_t jupiterStart[] asm("_binary_jupiter_jpg_start");
extern const std::uint8_t jupiterEnd[] asm("_binary_jupiter_jpg_end");

namespace {

using moon_demo::textureHeight;
using moon_demo::textureWidth;
using moon_demo::viewportSize;

constexpr char tag[] = "man-on-the-moon";
constexpr int panelMargin = (waveshare_amoled::screenSize - viewportSize) / 2;
constexpr int viewportX = (panelMargin + 1) & ~1; // CO5300 requires an even X offset.
constexpr int bandHeight = 16;
constexpr int mapPixels = textureWidth * textureHeight;
constexpr std::int64_t frameIntervalUs = 1000000 / 30;
constexpr auto psramCaps = MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT;
static_assert(viewportSize % bandHeight == 0);

struct Jpeg {
    const std::uint8_t* start;
    const std::uint8_t* end;
};

moon_demo::Textures decodeTextures()
{
    constexpr std::array<Jpeg, static_cast<unsigned>(moon_demo::Texture::count)> images{{
        {earthDayStart, earthDayEnd}, {earthNightStart, earthNightEnd},
        {moonStart, moonEnd}, {marsStart, marsEnd}, {jupiterStart, jupiterEnd},
    }};
    auto* pixels = static_cast<std::uint16_t*>(
        heap_caps_malloc(images.size() * mapPixels * sizeof(std::uint16_t), psramCaps));
    ESP_ERROR_CHECK(pixels != nullptr ? ESP_OK : ESP_ERR_NO_MEM);

    moon_demo::Textures textures{};
    lgfx::LGFX_Sprite sprite;
    for (std::size_t i = 0; i < images.size(); ++i) {
        auto* map = pixels + i * mapPixels;
        sprite.setBuffer(map, textureWidth, textureHeight, 16);
        const auto& image = images[i];
        const auto bytes = reinterpret_cast<std::uintptr_t>(image.end) -
                           reinterpret_cast<std::uintptr_t>(image.start);
        ESP_ERROR_CHECK(sprite.drawJpg(image.start, bytes, 0, 0) ? ESP_OK : ESP_FAIL);
        // LovyanGFX stores a 16-bit sprite in display byte order.
        for (int p = 0; p < mapPixels; ++p) {
            map[p] = __builtin_bswap16(map[p]);
        }
        textures[i] = map;
    }
    return textures;
}

} // namespace

extern "C" void app_main()
{
    static lgfx::LGFX_Device display;
    static lgfx::Panel_CO5300 panel;
    static lgfx::Bus_SPI bus;
    ESP_ERROR_CHECK(waveshare_amoled::initDisplay(display, panel, bus) ? ESP_OK : ESP_FAIL);
    display.setSwapBytes(true);
    display.fillScreen(0);

    using moon_demo::Renderer;
    auto* storage = heap_caps_malloc(sizeof(Renderer), psramCaps);
    auto* band = static_cast<std::uint16_t*>(heap_caps_malloc(
        viewportSize * bandHeight * sizeof(std::uint16_t), MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA));
    ESP_ERROR_CHECK(storage != nullptr && band != nullptr ? ESP_OK : ESP_ERR_NO_MEM);
    auto& renderer = *new (storage) Renderer(decodeTextures());

    auto previous = moon_demo::Scene::transit;
    const auto start = esp_timer_get_time();
    auto reportStart = start;
    unsigned frames = 0;
    for (;;) {
        const auto frameStart = esp_timer_get_time();
        const auto scene = renderer.beginFrame((frameStart - start) / 1000);
        if (scene != previous) {
            ESP_LOGI(tag, "%s", moon_demo::sceneName(scene));
            previous = scene;
        }
        for (int y = 0; y < viewportSize; y += bandHeight) {
            renderer.drawBand(y, bandHeight, band);
            display.pushImage(viewportX, panelMargin + y, viewportSize, bandHeight, band);
        }
        ++frames;

        const auto now = esp_timer_get_time();
        if (now - reportStart >= 5000000) {
            ESP_LOGI(tag, "%.1f viewport updates/s", frames * 1000000.0 / (now - reportStart));
            frames = 0;
            reportStart = now;
        }
        const auto remainingMs = (frameIntervalUs - (now - frameStart)) / 1000;
        vTaskDelay(remainingMs > 1 ? pdMS_TO_TICKS(remainingMs) : 1);
    }
}
