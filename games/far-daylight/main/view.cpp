#include "raster.h"
#include "view.h"
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <new>
#ifdef ESP_PLATFORM
#include "esp_heap_caps.h"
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

[[gnu::noinline]] void copyBandSwapped(std::uint16_t* dst, const std::uint16_t* src, int pixelCount)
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

View::View(SpaceMaps& space) : space_(space)
{
    constexpr std::size_t bandBytes = static_cast<std::size_t>(width) * bandHeight * sizeof(std::uint16_t);
#ifdef ESP_PLATFORM
    bandPixels_ = static_cast<std::uint16_t*>(heap_caps_malloc(bandBytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    bandDepth_ = static_cast<std::uint16_t*>(heap_caps_malloc(bandBytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    void* qMem = heap_caps_malloc(sizeof(BandQueue), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!qMem) qMem = heap_caps_malloc(sizeof(BandQueue), MALLOC_CAP_8BIT);
#else
    bandPixels_ = static_cast<std::uint16_t*>(std::malloc(bandBytes));
    bandDepth_ = static_cast<std::uint16_t*>(std::malloc(bandBytes));
    void* qMem = std::malloc(sizeof(BandQueue));
#endif
    if (bandPixels_ && bandDepth_ && qMem) {
        bandQueue_ = new (qMem) BandQueue{};
    } else {
        freeBuffer(bandPixels_);
        freeBuffer(bandDepth_);
        freeBuffer(qMem);
        bandPixels_ = nullptr;
        bandDepth_ = nullptr;
        bandQueue_ = nullptr;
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
    freeBuffer(bandPixels_);
    freeBuffer(bandDepth_);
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
    if (!bandPixels_ || !bandDepth_ || !bandQueue_) {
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
            drawSpace(game, cam, space_, out);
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
                constexpr std::size_t bandBytes = static_cast<std::size_t>(width) * bandHeight * sizeof(std::uint16_t);
                constexpr int bandPixelsCount = width * bandHeight;
                for (int b = 0; b < bandCount; ++b) {
                    const int y0 = b * bandHeight;
                    const int y1 = y0 + bandHeight;
                    std::memset(bandDepth_, 0, bandBytes);
                    const Target band{bandPixels_, bandDepth_, y0, y1, y0, nullptr};
                    band.replayPhase(q, 0, b);
                    atmosphereSkyBand<true>(sky, y0, y1, y0, bandPixels_, bandDepth_);
                    band.replayPhase(q, 1, b);
                    band.replayMist(q);
                    copyBandSwapped(out + y0 * width, bandPixels_, bandPixelsCount);
                    if (keepDepth && depth) std::memcpy(depth + y0 * width, bandDepth_, bandBytes);
                }
            }
        }
        if (cloud > 0) fadeToCloud(out, cloudColor, cloud);
    }
    if (game.mode() == Mode::flying) drawReticle(out);
}
}
