// SPDX-License-Identifier: MIT
// Globe projection adapted from HomeVox's jarvis_earth.cpp.
// Copyright (c) 2026 HomeVox. See LICENSE.homevox.
#include "scene.h"

#include <algorithm>
#include <cmath>

namespace moon_demo {
namespace {

constexpr int weightOne = 32;
constexpr int longitudePeriod = textureWidth * weightOne;
constexpr int longitudeMask = longitudePeriod - 1;
constexpr float pi = 3.14159265358979323846f;

struct SceneTiming {
    const char* name;
    Texture texture;
    unsigned duration;
    int startDiameter;
    int endDiameter;
    int drift;
    float firstTurn;
    float turns;
};

constexpr SceneTiming scenes[]{
    {"Earth",     Texture::earthDay, 12000, 242, 285, 19,  0.05f, -0.11f},
    {"Starfield", Texture::count,     6000,   0,   0,  0,  0.0f,   0.0f},
    {"Moon",      Texture::moon,      8000, 208, 232, 12,  0.00f,  0.07f},
    {"Mars",      Texture::mars,     11000, 180, 282, 16,  0.24f, -0.19f},
    {"Jupiter",   Texture::jupiter,  13000, 252, 286,  9,  0.00f, -0.35f},
};
constexpr unsigned transitStart = scenes[0].duration;
constexpr unsigned transitDuration = scenes[1].duration;
static_assert(transitStart + transitDuration + scenes[2].duration + scenes[3].duration +
                  scenes[4].duration == loopDurationMs);

float ease(float x)
{
    x = std::clamp(x, 0.0f, 1.0f);
    return x * x * (3.0f - 2.0f * x);
}

int weight(float fraction)
{
    return static_cast<int>(0.5f + fraction * weightOne);
}

constexpr std::uint16_t rgb565(int red, int green, int blue)
{
    return ((red >> 3) << 11) | ((green >> 2) << 5) | (blue >> 3);
}

// The gaps in this packed value keep the channels independent during a Q5 multiply.
constexpr std::uint32_t channelMask = 0x07e0f81f;

std::uint32_t expand(std::uint16_t color)
{
    return (color | (std::uint32_t{color} << 16)) & channelMask;
}

std::uint16_t contract(std::uint32_t weighted)
{
    const auto color = (weighted >> 5) & channelMask;
    return static_cast<std::uint16_t>(color | (color >> 16));
}

std::uint16_t shade(std::uint16_t color, int light)
{
    return contract(expand(color) * light);
}

std::uint16_t mix(std::uint16_t first, std::uint16_t second, int amount)
{
    return contract(expand(first) * (weightOne - amount) + expand(second) * amount);
}

std::uint16_t sample(const std::uint16_t* row, int longitude)
{
    const int column = longitude / weightOne;
    return mix(row[column], row[(column + 1) & (textureWidth - 1)], longitude % weightOne);
}

float randomUnit(std::uint32_t& state)
{
    state ^= state << 13;
    state ^= state >> 17;
    state ^= state << 5;
    return (state >> 8) * (1.0f / 16777216.0f);
}

} // namespace

Shot shotAt(std::uint64_t elapsedMs)
{
    const auto loopMs = static_cast<unsigned>(elapsedMs % loopDurationMs);
    unsigned local = loopMs;
    unsigned index = 0;
    while (local >= scenes[index].duration) {
        local -= scenes[index].duration;
        ++index;
    }
    const auto& timing = scenes[index];
    const float progress = static_cast<float>(local) / timing.duration;
    const float travel = ease((static_cast<float>(loopMs) - transitStart) / transitDuration);
    const float motion = ease(progress);
    const float fade = ease(std::min(local, timing.duration - local) / 1200.0f);
    const int longitude = static_cast<int>((timing.firstTurn + timing.turns * progress) * longitudePeriod);
    return {
        static_cast<Scene>(index),
        static_cast<int>(std::lround(timing.startDiameter + (timing.endDiameter - timing.startDiameter) * motion)),
        viewportSize / 2 + static_cast<int>(std::lround(timing.drift * (2.0f * motion - 1.0f))),
        longitude & longitudeMask,
        weight(fade),
        0.20f * loopMs / loopDurationMs + 0.80f * travel,
        4.0f * travel * (1.0f - travel),
    };
}

const char* sceneName(Scene scene)
{
    return scenes[static_cast<unsigned>(scene)].name;
}

Renderer::Renderer(Textures textures) : textures_(textures)
{
    buildSphere();
    constexpr std::uint16_t colors[]{
        rgb565(174, 198, 245), rgb565(209, 219, 247),
        rgb565(244, 230, 210), rgb565(249, 198, 151),
    };
    std::uint32_t seed = 0x425a17cd;
    for (int i = 0; i < starCount; ++i) {
        const float x = (randomUnit(seed) - 0.5f) * viewportSize * 1.4f;
        const float y = i < starCount / 3
            ? -x * 0.52f + (randomUnit(seed) + randomUnit(seed) - 1.0f) * 65.0f
            : (randomUnit(seed) - 0.5f) * viewportSize * 1.4f;
        const float brightness = randomUnit(seed);
        stars_[i] = {x, y, randomUnit(seed), 0.15f + 0.85f * brightness * brightness, colors[i % 4]};
    }
}

void Renderer::buildSphere()
{
    constexpr float radius = sphereSize * 0.5f;
    constexpr float tilt = 0.28f;
    const float cosTilt = std::cos(tilt);
    const float sinTilt = std::sin(tilt);
    for (int y = 0; y < sphereSize; ++y) {
        auto& span = spans_[y];
        span = {sphereSize, 0};
        const float ny = (radius - y - 0.5f) / radius;
        for (int x = 0; x < sphereSize; ++x) {
            const float nx = (x + 0.5f - radius) / radius;
            const float distance = nx * nx + ny * ny;
            const float coverage = std::clamp((1.0f - std::sqrt(distance)) * radius + 0.5f, 0.0f, 1.0f);
            if (coverage == 0.0f) {
                continue;
            }
            span.first = std::min(span.first, x);
            span.end = x + 1;
            const float nz = std::sqrt(std::max(0.0f, 1.0f - distance));
            const float tiltedY = std::clamp(ny * cosTilt + nz * sinTilt, -1.0f, 1.0f);
            const float tiltedZ = nz * cosTilt - ny * sinTilt;
            const float latitude = std::asin(tiltedY);
            const float longitude = std::atan2(nx, tiltedZ);

            const float sun = -0.88f * nx + 0.24f * ny + 0.40f * nz;
            const float daylight = 0.06f + 0.94f * std::sqrt(std::clamp(sun, 0.0f, 1.0f));
            const float night = 1.0f - ease((sun + 0.12f) / 0.26f);
            const float limb = 1.0f - nz;
            const float haze = 0.40f * limb * limb * ease((sun + 0.15f) / 0.67f);
            auto& point = sphere_[y * sphereSize + x];
            point = {
                static_cast<std::uint16_t>(static_cast<int>((longitude / (2.0f * pi) + 0.5f) * longitudePeriod)
                                           & longitudeMask),
                static_cast<std::uint8_t>(std::clamp(static_cast<int>((0.5f - latitude / pi) * textureHeight),
                                                       0, textureHeight - 1)),
                static_cast<std::uint8_t>(weight(daylight)),
                static_cast<std::uint8_t>(weight(night)),
                static_cast<std::uint8_t>(weight(haze)),
                static_cast<std::uint8_t>(weight(coverage)),
            };
        }
    }
}

Scene Renderer::beginFrame(std::uint64_t elapsedMs)
{
    shot_ = shotAt(elapsedMs);
    constexpr int center = viewportSize / 2;
    for (int i = 0; i < starCount; ++i) {
        const auto& star = stars_[i];
        float phase = star.depth - shot_.starTravel;
        if (phase < 0.0f) {
            phase += 1.0f;
        }
        const float depth = 0.35f + phase * 1.18f;
        const float head = 1.0f / depth;
        const float tail = 1.0f / (depth + shot_.streak * 0.23f);
        // Fade at both depth boundaries to hide stars being recycled.
        const float fade = std::min({1.0f, phase * 12.0f, (1.0f - phase) * 6.0f});
        projectedStars_[i] = {
            center + static_cast<int>(star.x * head), center + static_cast<int>(star.y * head),
            center + static_cast<int>(star.x * tail), center + static_cast<int>(star.y * tail),
            shade(star.color, weight(star.brightness * fade * (1.0f - phase * 0.56f))),
        };
    }
    return shot_.scene;
}

void Renderer::drawBand(int firstRow, int rows, std::uint16_t* output) const
{
    std::fill_n(output, viewportSize * rows, 0);
    drawStars(firstRow, rows, output);
    if (shot_.diameter != 0 && shot_.opacity != 0) {
        drawPlanet(firstRow, rows, output);
    }
}

void Renderer::drawStars(int firstRow, int rows, std::uint16_t* output) const
{
    const int endRow = firstRow + rows;
    const auto plot = [&](int x, int y, std::uint16_t color) {
        if (x >= 0 && x < viewportSize && y >= firstRow && y < endRow) {
            auto& pixel = output[(y - firstRow) * viewportSize + x];
            pixel = std::max(pixel, color);
        }
    };
    for (const auto& star : projectedStars_) {
        if (star.color == 0 || std::max(star.y, star.tailY) < firstRow ||
            std::min(star.y, star.tailY) >= endRow || std::max(star.x, star.tailX) < 0 ||
            std::min(star.x, star.tailX) >= viewportSize) {
            continue;
        }
        int x = star.tailX;
        int y = star.tailY;
        const int dx = std::abs(star.x - x);
        const int dy = -std::abs(star.y - y);
        const int stepX = x < star.x ? 1 : -1;
        const int stepY = y < star.y ? 1 : -1;
        const auto tailColor = shade(star.color, 20);
        int error = dx + dy;
        while (x != star.x || y != star.y) {
            plot(x, y, tailColor);
            const int twice = error * 2;
            if (twice >= dy) {
                error += dy;
                x += stepX;
            }
            if (twice <= dx) {
                error += dx;
                y += stepY;
            }
        }
        plot(star.x, star.y, star.color);
    }
}

void Renderer::drawPlanet(int firstRow, int rows, std::uint16_t* output) const
{
    constexpr int coordinateOne = 1 << 16;
    constexpr auto atmosphere = rgb565(47, 135, 235);
    const int left = shot_.centerX - shot_.diameter / 2;
    const int top = (viewportSize - shot_.diameter) / 2;
    const int step = sphereSize * coordinateOne / shot_.diameter;
    const auto map = scenes[static_cast<unsigned>(shot_.scene)].texture;
    const auto* day = textures_[static_cast<unsigned>(map)];
    const auto* night = shot_.scene == Scene::earth
        ? textures_[static_cast<unsigned>(Texture::earthNight)] : nullptr;
    for (int y = std::max(firstRow, top); y < std::min(firstRow + rows, top + shot_.diameter); ++y) {
        const int sourceY = (y - top) * step / coordinateOne;
        const auto& span = spans_[sourceY];
        const auto* points = sphere_.data() + sourceY * sphereSize;
        const int start = (span.first * coordinateOne + step - 1) / step;
        const int end = std::min(shot_.diameter, (span.end * coordinateOne + step - 1) / step);
        auto* row = output + (y - firstRow) * viewportSize + left;
        int sourceX = start * step;
        for (int x = start; x < end; ++x, sourceX += step) {
            const auto& point = points[sourceX / coordinateOne];
            const int longitude = (point.longitude + shot_.longitude) & longitudeMask;
            const int mapRow = point.latitude * textureWidth;
            auto color = shade(sample(day + mapRow, longitude), point.light);
            if (night != nullptr) {
                if (point.night != 0) {
                    color = mix(color, sample(night + mapRow, longitude), point.night);
                }
                color = mix(color, atmosphere, point.haze);
            }
            const int opacity = (point.coverage * shot_.opacity) / weightOne;
            row[x] = mix(row[x], color, opacity);
        }
    }
}

} // namespace moon_demo
