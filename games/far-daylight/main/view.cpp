#include "raster.h"
#include "view.h"
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <new>
#ifdef ESP_PLATFORM
#include "esp_attr.h"
#include "esp_heap_caps.h"
#define FAR_DAYLIGHT_IRAM IRAM_ATTR
#define FAR_DAYLIGHT_DRAM DRAM_ATTR
#else
#define FAR_DAYLIGHT_IRAM
#define FAR_DAYLIGHT_DRAM
#endif

namespace far_daylight {
namespace {
using namespace scene;
struct Palette { Color sky, fog, ground, high; };
constexpr Palette palettes[]{
    {{49,47,78}, {200,137,109}, {89,38,48}, {214,120,68}},
    {{19,48,91}, {130,187,209}, {28,71,98}, {173,227,235}},
};

void mark(std::uint16_t* out, int x, int y, std::uint16_t c)
{
    if (static_cast<unsigned>(x) < width && static_cast<unsigned>(y) < height) {
        out[y * width + x] = c;
    }
}

void line(std::uint16_t* out, int x, int y, int w, int h, std::uint16_t c)
{
    const int steps = std::max(std::abs(w), std::abs(h));
    for (int i = 0; i <= steps; ++i) {
        mark(out, x + w * i / std::max(1,steps), y + h * i / std::max(1,steps), c);
    }
}

void fadeToCloud(std::uint16_t* out, Color color, int amount)
{
    const std::uint32_t targetPacked = expandRgb565(packNative(color));
    for (int i = 0; i < width * height; ++i) {
        out[i] = blendPixelPacked(out[i], targetPacked, amount);
    }
}

template <bool Native>
void sunDiscBand(std::uint16_t* out, const std::uint16_t* depth, Point p, int radius, Color light,
                 int yBegin, int yEnd, int yOffset)
{
    if (p.depth < 1) return;
    const int firstY = std::max(yBegin, p.y - radius);
    const int lastY = std::min(yEnd, p.y + radius + 1);
    if (firstY >= lastY) return;
    const auto color = Native ? packNative(light) : pixel(light);
    for (int y = firstY; y < lastY; ++y) {
        const int dy = y - p.y;
        const int span = static_cast<int>(std::sqrt(static_cast<float>(radius * radius - dy * dy)));
        const int first = std::max(0, p.x - span), last = std::min(width, p.x + span + 1);
        auto* row = out + (y - yOffset) * width;
        const auto* zRow = depth + (y - yOffset) * width;
        for (int x = first; x < last; ++x) {
            if (zRow[x] == 0) row[x] = color;
        }
    }
}

}

namespace scene {
namespace {
FAR_DAYLIGHT_DRAM const std::uint32_t mistBayerPack[4]{
    0x0a020800u, 0x060e040cu, 0x09010b03u, 0x050d070fu
};
}

FAR_DAYLIGHT_IRAM [[gnu::noinline]] void copyBandSwapped(std::uint16_t* dst, const std::uint16_t* src, int pixelCount)
{
    const bool aligned4 = ((reinterpret_cast<std::uintptr_t>(dst) | reinterpret_cast<std::uintptr_t>(src)) & 3u) == 0;
    if (aligned4 && (pixelCount & 1) == 0) {
        auto* dst32 = reinterpret_cast<U32Alias*>(__builtin_assume_aligned(dst, 4));
        const auto* src32 = reinterpret_cast<const U32Alias*>(__builtin_assume_aligned(src, 4));
        const int words = pixelCount >> 1;
        for (int i = 0; i < words; ++i) {
            const std::uint32_t w = src32[i];
            dst32[i] = ((w & 0x00ff00ffu) << 8) | ((w >> 8) & 0x00ff00ffu);
        }
        return;
    }
    for (int i = 0; i < pixelCount; ++i) {
        dst[i] = __builtin_bswap16(src[i]);
    }
}

FAR_DAYLIGHT_IRAM [[gnu::noinline]] void Target::fillFlatTrapezoid(const FlatTrap& t)
{
    fillFlatTrapezoidImpl(t);
}

FAR_DAYLIGHT_IRAM [[gnu::noinline]] void Target::fillGouraudTrapezoidFastNative(const GouraudTrapFast& t)
{
    fillGouraudTrapezoidFastImpl<true>(t);
}

[[gnu::noinline]] void Target::fillGouraudTrapezoidFastSwapped(const GouraudTrapFast& t)
{
    fillGouraudTrapezoidFastImpl<false>(t);
}

FAR_DAYLIGHT_IRAM [[gnu::noinline]] void Target::mistPuffPreparedNative(const QueuedMist& m) const
{
    mistPuffPreparedImpl<true>(m, mistBayerPack);
}

[[gnu::noinline]] void Target::mistPuffPreparedSwapped(const QueuedMist& m) const
{
    mistPuffPreparedImpl<false>(m, mistBayerPack);
}
}

namespace {

struct SkyContext {
    float forward;
    float up;
    int densityWeight;
    Point sun;
    int sunRadius;
    Color sunLight;
    Palette palette;
};

SkyContext prepareSky(const Survey& game, const Camera& cam, const Palette& p, float altitude)
{
    const Vec radial = unit(cam.position - game.world().center);
    const float density = std::clamp((135.0f - altitude) * (1.0f / 125.0f), 0.0f, 1.0f);
    return {
        dot(cam.forward, radial),
        dot(cam.up, radial),
        static_cast<int>(256 * density),
        cam.project(cam.position + sunOffset),
        game.planet() == 0 ? 9 : 6,
        game.planet() == 0 ? Color{255, 232, 154} : Color{247, 106, 84},
        p
    };
}

template <bool Native>
void atmosphereSkyBand(const SkyContext& ctx, int yBegin, int yEnd, int yOffset,
                       std::uint16_t* out, const std::uint16_t* depth)
{
    const float invFocal = 1.0f / focal;
    const bool aligned4 = ((reinterpret_cast<std::uintptr_t>(out) | reinterpret_cast<std::uintptr_t>(depth)) & 3u) == 0;
    for (int y = yBegin; y < yEnd; ++y) {
        const float elevation = ctx.forward + ctx.up * ((height * 0.5f - y) * invFocal);
        const float haze = std::clamp(1.0f - elevation * 2.0f, 0.0f, 1.0f);
        const auto color = mix({7, 11, 22}, mix(ctx.palette.sky, ctx.palette.fog,
                                                static_cast<int>(256 * haze * haze)),
                               ctx.densityWeight);
        const std::uint16_t sky = Native ? packNative(color) : pixel(color);
        auto* row = out + (y - yOffset) * width;
        const auto* zRow = depth + (y - yOffset) * width;
        if (aligned4) {
            auto* row32 = reinterpret_cast<U32Alias*>(__builtin_assume_aligned(row, 4));
            const auto* z32 = reinterpret_cast<const U32Alias*>(__builtin_assume_aligned(zRow, 4));
            const std::uint32_t skyPair = static_cast<std::uint32_t>(sky) | (static_cast<std::uint32_t>(sky) << 16);
            for (int i = 0; i < width / 2; ++i) {
                const std::uint32_t zPair = z32[i];
                if (zPair == 0) {
                    row32[i] = skyPair;
                } else if ((zPair & 0xffffu) == 0) {
                    row[i * 2] = sky;
                } else if ((zPair >> 16) == 0) {
                    row[i * 2 + 1] = sky;
                }
            }
        } else {
            for (int x = 0; x < width; ++x) {
                if (zRow[x] == 0) row[x] = sky;
            }
        }
    }
    sunDiscBand<Native>(out, depth, ctx.sun, ctx.sunRadius, ctx.sunLight, yBegin, yEnd, yOffset);
}

void drawReticle(std::uint16_t* out)
{
    const auto reticle = pixel({197, 222, 226});
    line(out, width / 2 - 6, height / 2, 12, 0, reticle);
    line(out, width / 2, height / 2 - 6, 0, 12, reticle);
}

void freeBuffer(void* ptr)
{
    if (!ptr) return;
#ifdef ESP_PLATFORM
    heap_caps_free(ptr);
#else
    std::free(ptr);
#endif
}
}

View::View(SpaceMaps& space, ParallelExecutor parallel) : space_(space), parallel_(parallel)
{
    constexpr std::size_t bandBytes = static_cast<std::size_t>(width) * bandHeight * sizeof(std::uint16_t);
    auto allocBand = []() -> std::uint16_t* {
#ifdef ESP_PLATFORM
        return static_cast<std::uint16_t*>(heap_caps_malloc(bandBytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
#else
        return static_cast<std::uint16_t*>(std::malloc(bandBytes));
#endif
    };
#ifdef ESP_PLATFORM
    void* qMem = heap_caps_malloc(sizeof(BandQueue), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!qMem) qMem = heap_caps_malloc(sizeof(BandQueue), MALLOC_CAP_8BIT);
#else
    void* qMem = std::malloc(sizeof(BandQueue));
#endif
    bandPixels_[0] = allocBand();
    bandDepth_[0] = allocBand();
    if (bandPixels_[0] && bandDepth_[0] && qMem) {
        bandQueue_ = new (qMem) BandQueue{};
        if (parallel_.run) {
            bandPixels_[1] = allocBand();
            bandDepth_[1] = allocBand();
            if (!bandPixels_[1] || !bandDepth_[1]) {
                freeBuffer(bandPixels_[1]);
                freeBuffer(bandDepth_[1]);
                bandPixels_[1] = nullptr;
                bandDepth_[1] = nullptr;
                parallel_ = {};
            }
        }
    } else {
        freeBuffer(bandPixels_[0]);
        freeBuffer(bandDepth_[0]);
        freeBuffer(qMem);
        bandPixels_[0] = nullptr;
        bandDepth_[0] = nullptr;
        bandQueue_ = nullptr;
        parallel_ = {};
    }
    terrainCache_ = createTerrainCache();
}

View::~View()
{
    destroyTerrainCache(terrainCache_);
    if (bandQueue_) {
        bandQueue_->~BandQueue();
        freeBuffer(bandQueue_);
    }
    for (int i = 0; i < ParallelExecutor::maxWorkers; ++i) {
        freeBuffer(bandPixels_[i]);
        freeBuffer(bandDepth_[i]);
    }
}

bool View::lastBandOverflowed() const
{
    return bandQueue_ && bandQueue_->overflowed();
}

void View::drawDirect(const Survey& game, std::uint16_t* out, std::uint16_t* depth)
{
    const float altitude = game.altitude();
    const auto& p = palettes[game.planet()];
    const float cover = std::clamp(1 - std::abs(altitude - 120.0f) / 21.0f, 0.0f, 1.0f);
    const int cloud = static_cast<int>(cover * 32 + 0.5f);
    const auto cloudColor = mix(p.fog, p.high, 145);
    if (cloud == 32) {
        std::fill_n(out, width * height, pixel(cloudColor));
    } else {
        const Vec f = game.forward();
        const Vec r = unit(cross(game.up(), f), {1, 0, 0});
        const Camera cam{game.position(), f, r, cross(f, r)};
        if (altitude > 120) {
            drawSpace(game, cam, space_, out);
        } else {
            std::memset(depth, 0, width * height * sizeof(std::uint16_t));
            const Target target{out, depth, 0, height, 0, nullptr};
            drawTerrain(game, cam, p.fog, altitude, target);
            const auto sky = prepareSky(game, cam, p, altitude);
            atmosphereSkyBand<false>(sky, 0, height, 0, out, depth);
            drawCommunities(game, cam, p.fog, target);
        }
        if (cloud > 0) fadeToCloud(out, cloudColor, cloud);
    }
    if (game.mode() == Mode::flying) drawReticle(out);
}

void View::draw(const Survey& game, std::uint16_t* out, std::uint16_t* depth, bool keepDepth)
{
    if (!bandPixels_[0] || !bandDepth_[0] || !bandQueue_) {
        drawDirect(game, out, depth);
        return;
    }
    const float altitude = game.altitude();
    const auto& p = palettes[game.planet()];
    // Use the same cloud color on both sides of the representation switch.
    const float cover = std::clamp(1 - std::abs(altitude - 120.0f) / 21.0f, 0.0f, 1.0f);
    const int cloud = static_cast<int>(cover * 32 + 0.5f);
    const auto cloudColor = mix(p.fog, p.high, 145);
    if (cloud == 32) {
        std::fill_n(out, width * height, pixel(cloudColor));
    } else {
        const Vec f = game.forward();
        const Vec r = unit(cross(game.up(), f), {1, 0, 0});
        const Camera cam{game.position(), f, r, cross(f, r)};
        if (altitude > 120) {
            drawSpace(game, cam, space_, out, parallel_, bandPixels_);
        } else {
            auto& q = *bandQueue_;
            q.reset();
            const Target recorder{nullptr, nullptr, 0, height, 0, &q};
            q.setPhase(0);
            drawTerrain(game, cam, p.fog, altitude, recorder);
            q.setPhase(1);
            drawCommunities(game, cam, p.fog, recorder);
            if (q.overflowed() && depth) {
                std::memset(depth, 0, width * height * sizeof(std::uint16_t));
                const Target direct{out, depth, 0, height, 0, nullptr};
                drawTerrain(game, cam, p.fog, altitude, direct);
                const auto sky = prepareSky(game, cam, p, altitude);
                atmosphereSkyBand<false>(sky, 0, height, 0, out, depth);
                drawCommunities(game, cam, p.fog, direct);
            } else {
                const auto sky = prepareSky(game, cam, p, altitude);
                struct BandJob {
                    const BandQueue* queue;
                    const SkyContext* sky;
                    std::uint16_t* const* bandPixels;
                    std::uint16_t* const* bandDepth;
                    std::uint16_t* out;
                    std::uint16_t* depth;
                    bool keepDepth;
                };
                BandJob job{&q, &sky, bandPixels_, bandDepth_, out, depth, keepDepth};
                parallel_.dispatch(bandCount, [](void* raw, int b, int worker) {
                    assert(worker >= 0 && worker < ParallelExecutor::maxWorkers);
                    const auto& j = *static_cast<const BandJob*>(raw);
                    constexpr std::size_t bandBytes =
                        static_cast<std::size_t>(width) * bandHeight * sizeof(std::uint16_t);
                    constexpr int bandPixelsCount = width * bandHeight;
                    auto* const pixels = j.bandPixels[worker];
                    auto* const zBuf = j.bandDepth[worker];
                    const int y0 = b * bandHeight;
                    const int y1 = y0 + bandHeight;
                    std::memset(zBuf, 0, bandBytes);
                    const Target band{pixels, zBuf, y0, y1, y0, nullptr};
                    band.replayPhase(*j.queue, 0, b);
                    atmosphereSkyBand<true>(*j.sky, y0, y1, y0, pixels, zBuf);
                    band.replayPhase(*j.queue, 1, b);
                    band.replayMist(*j.queue);
                    copyBandSwapped(j.out + y0 * width, pixels, bandPixelsCount);
                    if (j.keepDepth && j.depth) std::memcpy(j.depth + y0 * width, zBuf, bandBytes);
                }, &job);
            }
        }
        if (cloud > 0) fadeToCloud(out, cloudColor, cloud);
    }
    if (game.mode() == Mode::flying) drawReticle(out);
}
}
