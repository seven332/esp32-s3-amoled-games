#pragma once

#include "geom.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

namespace far_daylight {
inline constexpr int width = 384;
inline constexpr int height = 320;

namespace scene {
inline constexpr int bandHeight = 16;
inline constexpr int bandCount = height / bandHeight;
static_assert(height % bandHeight == 0, "height must be divisible by bandHeight");
static_assert(bandHeight % 16 == 0, "bandHeight must align with space dust tiles");

struct ParallelExecutor {
    static constexpr int maxWorkers = 2;
    using TaskFn = void(*)(void* job, int index, int worker);
    using RunFn = void(*)(void* ctx, int count, TaskFn fn, void* job);

    RunFn run = nullptr;
    void* ctx = nullptr;

    void dispatch(int count, TaskFn fn, void* job) const
    {
        if (run && count > 1) {
            run(ctx, count, fn, job);
            return;
        }
        for (int i = 0; i < count; ++i) fn(job, i, 0);
    }
};

inline constexpr float focal = 210;
inline constexpr float pixelAngle = 1.0f / focal;
inline constexpr float nearPlane = 0.25f;
inline constexpr float depthScale = 16000.0f;

struct Rect {
    int left, top, right, bottom;
    bool empty() const { return left >= right || top >= bottom; }
};

inline Rect sphereBounds(Vec center, float radius)
{
    if (center.z + radius <= nearPlane) return {};
    if (center.z <= radius + nearPlane) return {0, 0, width, height};
    const float denominator = center.z * center.z - radius * radius;
    const auto limits = [&](float axis, float origin, int end) {
        const float tangent = radius * std::sqrt(axis * axis + denominator);
        const float mid = origin + axis * center.z * focal / denominator;
        const float half = tangent * focal / denominator;
        return std::array<int, 2>{
            static_cast<int>(std::clamp(std::floor(mid - half), 0.0f, static_cast<float>(end))),
            static_cast<int>(std::clamp(std::ceil(mid + half), 0.0f, static_cast<float>(end)))
        };
    };
    const auto x = limits(center.x, width * 0.5f, width);
    const auto y = limits(-center.y, height * 0.5f, height);
    return {x[0], y[0], x[1], y[1]};
}

inline Vec rayAt(float x, float y)
{
    return {(x - width * 0.5f) * pixelAngle, (height * 0.5f - y) * pixelAngle, 1.0f};
}

struct Color { int r, g, b; };

inline Color mix(Color a, Color b, int t)
{
    return {a.r+(b.r-a.r)*t/256,a.g+(b.g-a.g)*t/256,a.b+(b.b-a.b)*t/256};
}

inline std::uint16_t packNative(Color c)
{
    const int r = std::clamp(c.r, 0, 255);
    const int g = std::clamp(c.g, 0, 255);
    const int b = std::clamp(c.b, 0, 255);
    return static_cast<std::uint16_t>(((r >> 3) << 11) | ((g >> 2) << 5) | (b >> 3));
}

inline std::uint16_t pixel(Color c)
{
    // Pack RGB565 in big-endian panel byte order for direct and band-export output.
    return __builtin_bswap16(static_cast<std::uint16_t>((c.r>>3)<<11 | (c.g>>2)<<5 | (c.b>>3)));
}

void copyBandSwapped(std::uint16_t* dst, const std::uint16_t* src, int pixelCount);

struct Point { int x, y; float depth; };
struct Camera {
    SectorPos position;
    Vec forward, side, up;

    Vec toView(Vec offset) const
    {
        return {dot(offset,side),dot(offset,up),dot(offset,forward)};
    }

    Point project(SectorPos p) const
    {
        const Vec v=toView(p-position);
        if (v.z < 0.15f) return {0,0,-1};
        return {width/2+static_cast<int>(std::clamp(v.x*focal/v.z,-5000.0f,5000.0f)),
                height/2-static_cast<int>(std::clamp(v.y*focal/v.z,-5000.0f,5000.0f)),v.z};
    }
};

struct RasterVertex { float x, y, z; Color color; };
struct LitVertex { Vec position; RasterVertex screen; unsigned clip; };
}
}
