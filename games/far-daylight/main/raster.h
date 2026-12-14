#pragma once

#include "scene.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

namespace far_daylight::scene {

inline constexpr unsigned behind = 16;

inline RasterVertex rasterVertex(Vec v, Color color)
{
    const float inv = 1.0f / v.z;
    return {width * 0.5f + v.x * focal * inv, height * 0.5f - v.y * focal * inv, depthScale * inv, color};
}

inline LitVertex project(Vec v, Color color)
{
    if (v.z < nearPlane) {
        constexpr float halfWidth = width * 0.5f / focal, halfHeight = height * 0.5f / focal;
        const unsigned clip = (v.x < -halfWidth * v.z ? 1u : 0u) | (v.x > halfWidth * v.z ? 2u : 0u) |
                              (v.y > halfHeight * v.z ? 4u : 0u) | (v.y < -halfHeight * v.z ? 8u : 0u);
        return {v, {0, 0, 0, color}, behind | clip};
    }
    const auto screen = rasterVertex(v, color);
    const unsigned clip = (screen.x < 0 ? 1u : 0u) | (screen.x > width ? 2u : 0u) |
                          (screen.y < 0 ? 4u : 0u) | (screen.y > height ? 8u : 0u);
    return {v, screen, clip};
}

inline std::uint16_t packNative(Color c)
{
    const int r = std::clamp(c.r, 0, 255);
    const int g = std::clamp(c.g, 0, 255);
    const int b = std::clamp(c.b, 0, 255);
    return static_cast<std::uint16_t>(((r >> 3) << 11) | ((g >> 2) << 5) | (b >> 3));
}

inline std::uint16_t blendPixel(std::uint16_t raw, std::uint16_t targetNative, int weight)
{
    const auto src = __builtin_bswap16(raw);
    const int inv = 32 - weight;
    const auto r = ((src >> 11) * inv + (targetNative >> 11) * weight) >> 5;
    const auto g = (((src >> 5) & 63) * inv + ((targetNative >> 5) & 63) * weight) >> 5;
    const auto b = ((src & 31) * inv + (targetNative & 31) * weight) >> 5;
    return __builtin_bswap16(static_cast<std::uint16_t>((r << 11) | (g << 5) | b));
}

inline std::uint16_t darkenPixel(std::uint16_t raw, int keep)
{
    const auto src = __builtin_bswap16(raw);
    const auto r = ((src >> 11) * keep) >> 5;
    const auto g = (((src >> 5) & 63) * keep) >> 5;
    const auto b = ((src & 31) * keep) >> 5;
    return __builtin_bswap16(static_cast<std::uint16_t>((r << 11) | (g << 5) | b));
}

struct Target {
    std::uint16_t* pixels;
    std::uint16_t* depth;

    void rasterize(RasterVertex a, RasterVertex b, RasterVertex c) const
    {
        if (b.y < a.y) std::swap(a, b);
        if (c.y < a.y) std::swap(a, c);
        if (c.y < b.y) std::swap(b, c);
        if (c.y - a.y < 0.001f) return;

        const float invY = 1.0f / (c.y - a.y);
        const float longDx = (c.x - a.x) * invY;
        const float across = b.x - (a.x + longDx * (b.y - a.y));
        if (std::abs(across) < 0.001f) return;
        const float invX = 1.0f / across;
        const float zDy = (c.z - a.z) * invY, zDx = (b.z - a.z - zDy * (b.y - a.y)) * invX;
        constexpr float zUnit = 8192.0f;
        const int dz = static_cast<int>(std::clamp(zDx, -64000.0f, 64000.0f) * zUnit);

        const bool flat = a.color.r == b.color.r && a.color.g == b.color.g && a.color.b == b.color.b &&
                          a.color.r == c.color.r && a.color.g == c.color.g && a.color.b == c.color.b;
        const std::uint16_t flatPixel = flat ? __builtin_bswap16(packNative(a.color)) : 0;

        constexpr float rgbUnit = 65536.0f;
        const float rDy = flat ? 0.0f : (c.color.r - a.color.r) * invY;
        const float rDx = flat ? 0.0f : (b.color.r - a.color.r - rDy * (b.y - a.y)) * invX;
        const float gDy = flat ? 0.0f : (c.color.g - a.color.g) * invY;
        const float gDx = flat ? 0.0f : (b.color.g - a.color.g - gDy * (b.y - a.y)) * invX;
        const float bDy = flat ? 0.0f : (c.color.b - a.color.b) * invY;
        const float bDx = flat ? 0.0f : (b.color.b - a.color.b - bDy * (b.y - a.y)) * invX;
        const int dr = flat ? 0 : static_cast<int>(std::clamp(rDx, -255.0f, 255.0f) * rgbUnit);
        const int dg = flat ? 0 : static_cast<int>(std::clamp(gDx, -255.0f, 255.0f) * rgbUnit);
        const int db = flat ? 0 : static_cast<int>(std::clamp(bDx, -255.0f, 255.0f) * rgbUnit);

        const auto fill = [&](RasterVertex first, RasterVertex last) {
            const float clampedFirstY = std::clamp(first.y, -1.0f, static_cast<float>(height + 1));
            const float clampedLastY = std::clamp(last.y, -1.0f, static_cast<float>(height + 1));
            const int y0 = std::clamp(static_cast<int>(std::ceil(clampedFirstY - 0.5f)), 0, height);
            const int y1 = std::clamp(static_cast<int>(std::ceil(clampedLastY - 0.5f)), 0, height);
            if (y0 >= y1 || last.y - first.y < 0.0001f) return;
            const float shortDx = (last.x - first.x) / (last.y - first.y);
            for (int y = y0; y < y1; ++y) {
                const float dy = y + 0.5f - a.y;
                const float longX = a.x + longDx * dy;
                const float shortX = first.x + shortDx * (y + 0.5f - first.y);
                const float xMin = std::clamp(std::min(longX, shortX), -1.0f, static_cast<float>(width + 1));
                const float xMax = std::clamp(std::max(longX, shortX), -1.0f, static_cast<float>(width + 1));
                const int left = std::max(0, static_cast<int>(std::ceil(xMin - 0.5f)));
                const int right = std::min(width, static_cast<int>(std::ceil(xMax - 0.5f)));
                if (left >= right) continue;
                const float dx = left + 0.5f - longX;
                int z = static_cast<int>(std::clamp(a.z + zDy * dy + zDx * dx, 0.0f, 65535.0f) * zUnit);
                auto* row = pixels + y * width;
                auto* zRow = depth + y * width;
                int firstVisible = left;
                while (firstVisible < right && (z >> 13) <= zRow[firstVisible]) {
                    ++firstVisible;
                    z += dz;
                }
                if (firstVisible == right) continue;
                if (flat) {
                    for (int x = firstVisible; x < right; ++x, z += dz) {
                        const int inverse = z >> 13;
                        if (inverse <= zRow[x]) continue;
                        zRow[x] = static_cast<std::uint16_t>(inverse > 65535 ? 65535 : inverse);
                        row[x] = flatPixel;
                    }
                    continue;
                }
                const int skipped = firstVisible - left;
                int r = static_cast<int>(std::clamp(a.color.r + rDy * dy + rDx * dx, -255.0f, 510.0f) * rgbUnit) +
                        dr * skipped;
                int g = static_cast<int>(std::clamp(a.color.g + gDy * dy + gDx * dx, -255.0f, 510.0f) * rgbUnit) +
                        dg * skipped;
                int b = static_cast<int>(std::clamp(a.color.b + bDy * dy + bDx * dx, -255.0f, 510.0f) * rgbUnit) +
                        db * skipped;
                for (int x = firstVisible; x < right; ++x, z += dz, r += dr, g += dg, b += db) {
                    const int inverse = z >> 13;
                    if (inverse <= zRow[x]) continue;
                    zRow[x] = static_cast<std::uint16_t>(inverse > 65535 ? 65535 : inverse);
                    const int rc = r < 0 ? 0 : (r > 0xff0000 ? 0xff0000 : r);
                    const int gc = g < 0 ? 0 : (g > 0xff0000 ? 0xff0000 : g);
                    const int bc = b < 0 ? 0 : (b > 0xff0000 ? 0xff0000 : b);
                    const auto color = static_cast<std::uint16_t>(
                        ((rc >> 8) & 0xf800) | ((gc >> 13) & 0x07e0) | ((bc >> 19) & 0x001f));
                    row[x] = __builtin_bswap16(color);
                }
            }
        };
        fill(a, b);
        fill(b, c);
    }

    void triangle(const LitVertex& a, const LitVertex& b, const LitVertex& c, bool surface = false) const
    {
        if (a.clip & b.clip & c.clip) return;
        // The spherical terrain is wound inward and only its exterior is visible.
        if (surface && dot(cross(b.position - a.position, c.position - a.position), a.position) <= 0) return;
        if (((a.clip | b.clip | c.clip) & behind) == 0) {
            rasterize(a.screen, b.screen, c.screen);
            return;
        }

        // Clip the near plane before dividing by depth, including when looking down.
        std::array<RasterVertex, 4> clipped;
        unsigned count = 0;
        const auto clip = [&](const LitVertex& begin, const LitVertex& end) {
            const bool front = (begin.clip & behind) == 0, endFront = (end.clip & behind) == 0;
            if (front) clipped[count++] = begin.screen;
            if (front != endFront) {
                const float t = (nearPlane - begin.position.z) / (end.position.z - begin.position.z);
                auto p = begin.position + (end.position - begin.position) * t;
                p.z = nearPlane;
                clipped[count++] = rasterVertex(
                    p, mix(begin.screen.color, end.screen.color, static_cast<int>(t * 256)));
            }
        };
        clip(a, b);
        clip(b, c);
        clip(c, a);
        if (count >= 3) rasterize(clipped[0], clipped[1], clipped[2]);
        if (count == 4) rasterize(clipped[0], clipped[2], clipped[3]);
    }

    void shadowRasterize(RasterVertex a, RasterVertex b, RasterVertex c, int keep) const
    {
        if (b.y < a.y) std::swap(a, b);
        if (c.y < a.y) std::swap(a, c);
        if (c.y < b.y) std::swap(b, c);
        if (c.y - a.y < 0.001f) return;

        const float invY = 1.0f / (c.y - a.y);
        const float longDx = (c.x - a.x) * invY;
        const float across = b.x - (a.x + longDx * (b.y - a.y));
        if (std::abs(across) < 0.001f) return;
        const float invX = 1.0f / across;
        const float zDy = (c.z - a.z) * invY, zDx = (b.z - a.z - zDy * (b.y - a.y)) * invX;
        constexpr float zUnit = 8192.0f;
        const int dz = static_cast<int>(std::clamp(zDx, -64000.0f, 64000.0f) * zUnit);

        const auto fill = [&](RasterVertex first, RasterVertex last) {
            const float clampedFirstY = std::clamp(first.y, -1.0f, static_cast<float>(height + 1));
            const float clampedLastY = std::clamp(last.y, -1.0f, static_cast<float>(height + 1));
            const int y0 = std::clamp(static_cast<int>(std::ceil(clampedFirstY - 0.5f)), 0, height);
            const int y1 = std::clamp(static_cast<int>(std::ceil(clampedLastY - 0.5f)), 0, height);
            if (y0 >= y1 || last.y - first.y < 0.0001f) return;
            const float shortDx = (last.x - first.x) / (last.y - first.y);
            for (int y = y0; y < y1; ++y) {
                const float dy = y + 0.5f - a.y;
                const float longX = a.x + longDx * dy;
                const float shortX = first.x + shortDx * (y + 0.5f - first.y);
                const float xMin = std::clamp(std::min(longX, shortX), -1.0f, static_cast<float>(width + 1));
                const float xMax = std::clamp(std::max(longX, shortX), -1.0f, static_cast<float>(width + 1));
                const int left = std::max(0, static_cast<int>(std::ceil(xMin - 0.5f)));
                const int right = std::min(width, static_cast<int>(std::ceil(xMax - 0.5f)));
                if (left >= right) continue;
                const float dx = left + 0.5f - longX;
                int z = static_cast<int>(std::clamp(a.z + zDy * dy + zDx * dx, 0.0f, 65535.0f) * zUnit);
                auto* row = pixels + y * width;
                const auto* zRow = depth + y * width;
                for (int x = left; x < right; ++x, z += dz) {
                    const int inverse = z >> 13;
                    const int bias = std::max(3, inverse >> 5);
                    if (zRow[x] == 0 || inverse + bias <= zRow[x]) continue;
                    // Only darken surfaces close to the shadow plane; far background terrain keeps its color.
                    if (zRow[x] < inverse - bias * 4) continue;
                    row[x] = darkenPixel(row[x], keep);
                }
            }
        };
        fill(a, b);
        fill(b, c);
    }

    void shadowTriangle(const LitVertex& a, const LitVertex& b, const LitVertex& c, int keep = 21) const
    {
        if (a.clip & b.clip & c.clip) return;
        if (((a.clip | b.clip | c.clip) & behind) == 0) {
            shadowRasterize(a.screen, b.screen, c.screen, keep);
            return;
        }
        std::array<RasterVertex, 4> clipped;
        unsigned count = 0;
        const auto clip = [&](const LitVertex& begin, const LitVertex& end) {
            const bool front = (begin.clip & behind) == 0, endFront = (end.clip & behind) == 0;
            if (front) clipped[count++] = begin.screen;
            if (front != endFront) {
                const float t = (nearPlane - begin.position.z) / (end.position.z - begin.position.z);
                auto p = begin.position + (end.position - begin.position) * t;
                p.z = nearPlane;
                clipped[count++] = rasterVertex(p, {});
            }
        };
        clip(a, b);
        clip(b, c);
        clip(c, a);
        if (count >= 3) shadowRasterize(clipped[0], clipped[1], clipped[2], keep);
        if (count == 4) shadowRasterize(clipped[0], clipped[2], clipped[3], keep);
    }

    void mistPuff(Vec viewCenter, float radius, Color tint, float strength) const
    {
        if (viewCenter.z <= nearPlane + 0.4f || strength <= 0.02f) return;
        const float invZ = 1.0f / viewCenter.z;
        const float cx = width * 0.5f + viewCenter.x * focal * invZ;
        const float cy = height * 0.5f - viewCenter.y * focal * invZ;
        const float rawR = radius * focal * invZ;
        if (rawR < 1.2f) return;
        const int rx = static_cast<int>(std::min(52.0f, rawR * 1.48f + 0.5f));
        const int ry = static_cast<int>(std::min(32.0f, rawR * 0.70f + 0.5f));
        if (rx < 1 || ry < 1) return;
        const int icx = static_cast<int>(std::clamp(cx, -500.0f, static_cast<float>(width + 500)));
        const int icy = static_cast<int>(std::clamp(cy, -500.0f, static_cast<float>(height + 500)));
        const int x0 = std::max(0, icx - rx), x1 = std::min(width, icx + rx + 1);
        const int y0 = std::max(0, icy - ry), y1 = std::min(height, icy + ry + 1);
        if (x0 >= x1 || y0 >= y1) return;

        const int puffZ = static_cast<int>(std::min(65535.0f, depthScale * invZ));
        const std::uint16_t tintNative = packNative(tint);
        const int maxWeight = std::clamp(static_cast<int>(strength * 24.0f + 0.5f), 1, 24);
        const float invRx2 = 1.0f / static_cast<float>(rx * rx);
        const float invRy2 = 1.0f / static_cast<float>(ry * ry);
        static constexpr std::uint8_t bayer[4][4]{
            {0, 8, 2, 10}, {12, 4, 14, 6}, {3, 11, 1, 9}, {15, 7, 13, 5}
        };
        for (int y = y0; y < y1; ++y) {
            const float dy = static_cast<float>(y - icy);
            const float dy2 = dy * dy * invRy2;
            if (dy2 >= 1.0f) continue;
            auto* row = pixels + y * width;
            const auto* zRow = depth + y * width;
            const auto& ditherRow = bayer[y & 3];
            for (int x = x0; x < x1; ++x) {
                if (zRow[x] >= puffZ) continue;
                const float dx = static_cast<float>(x - icx);
                const float d2 = dx * dx * invRx2 + dy2;
                if (d2 >= 1.0f) continue;
                const float falloff = 1.0f - d2;
                const int level = static_cast<int>(falloff * falloff * maxWeight * 16.0f);
                const int weight = (level + ditherRow[x & 3]) >> 4;
                if (weight > 0) row[x] = blendPixel(row[x], tintNative, weight);
            }
        }
    }
};

}
