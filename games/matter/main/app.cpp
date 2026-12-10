// SPDX-License-Identifier: MIT
#include "board.h"
#include "JetConfig.hpp"
#include "Exhibition.hpp"
#include "S3RasterWorker.hpp"

#include <algorithm>
#include <array>
#include <vector>

#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"

namespace {

constexpr int viewportWidth = 384;
constexpr int viewportHeight = 256;
constexpr int viewportX = ((waveshare_amoled::screenSize - viewportWidth) / 2 + 1) & ~1;
constexpr int viewportY = (waveshare_amoled::screenSize - viewportHeight) / 2;
constexpr int bandHeight = 16;
constexpr int fieldStride = Matter::width / 2;
constexpr int fieldPixels = fieldStride * (Matter::height / 2);
constexpr auto loopUs = static_cast<std::int64_t>(Matter::duration + 1) * 1000000;
constexpr char tag[] = "matter";

static_assert(FIELD_BUFFERS && HALF_WIDTH_BUFFERS);
static_assert(Matter::width * viewportHeight == Matter::height * viewportWidth);
static_assert(viewportHeight % bandHeight == 0);

void present(lgfx::LGFX_Device& display, const std::array<std::uint16_t*, 2>& fields,
             const std::vector<Renderer::Sprite2D*>& sprites, std::uint16_t* band)
{
    std::array<std::uint16_t, Matter::width> row;
    for (int y = 0; y < viewportHeight; y += bandHeight) {
        for (int dy = 0; dy < bandHeight; ++dy) {
            const int sourceY = (y + dy) * Matter::height / viewportHeight;
            const auto* source = fields[sourceY % 2] + (sourceY / 2) * fieldStride;
            for (int x = 0; x < Matter::width; ++x) {
                row[x] = source[x / 2];
            }
            Renderer::compositeSprites(row.data(), Matter::width, sourceY, sprites.data(),
                                       static_cast<int>(sprites.size()));
            for (int x = 0; x < viewportWidth; ++x) {
                band[dy * viewportWidth + x] = row[x * Matter::width / viewportWidth];
            }
        }
        display.pushImage(viewportX, viewportY + y, viewportWidth, bandHeight, band);
    }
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

    std::array<std::uint16_t*, 2> fields{};
    for (auto& field : fields) {
        field = static_cast<std::uint16_t*>(heap_caps_calloc(fieldPixels, sizeof(*field),
                                                            MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
        ESP_ERROR_CHECK(field ? ESP_OK : ESP_ERR_NO_MEM);
    }
    auto* band = static_cast<std::uint16_t*>(heap_caps_malloc(
        viewportWidth * bandHeight * sizeof(std::uint16_t), MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA));
    ESP_ERROR_CHECK(band ? ESP_OK : ESP_ERR_NO_MEM);

    static Renderer::Scene scene(fields[0], nullptr, Matter::width, Matter::height);
    scene.getRenderer()->interlacedMode = true;
    Matter::init(scene);
    const auto raster = S3RasterWorker::init(Matter::height) ? S3RasterWorker::execute : nullptr;
    std::vector<Renderer::Sprite2D*> sprites;
    const auto started = esp_timer_get_time();
    auto reportStart = started;
    unsigned frames = 0;
    for (;;) {
        const auto now = esp_timer_get_time();
        Matter::seek(static_cast<float>((now - started) % loopUs) / 1000000.0f);
        // Jet writes the odd field on an even frame counter.
        const int field = 1 - (scene.frameCounter % 2);
        scene.setFramebuffer(fields[field]);
        scene.getRenderer()->reflectBuffer = fields[1 - field];
        scene.render(raster);
        sprites = scene.getSprites();
        std::stable_sort(sprites.begin(), sprites.end(), [](const auto* a, const auto* b) {
            return a->zOrder < b->zOrder;
        });
        present(display, fields, sprites, band);
        ++frames;

        if (now - reportStart >= 5000000) {
            ESP_LOGI(tag, "Scene %d/%d, %.1f viewport updates/s", Matter::chapter + 1,
                     Matter::chapterCount, frames * 1000000.0 / (now - reportStart));
            frames = 0;
            reportStart = now;
        }
        vTaskDelay(1);
    }
}
