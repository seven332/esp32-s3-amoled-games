#pragma once

#include "survey.h"
#include <algorithm>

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
inline constexpr float nearPlane = 0.25f;
inline constexpr float depthScale = 16000.0f;
inline constexpr Vec sunOffset{-490,310,570};

struct Color { int r, g, b; };

inline Color mix(Color a, Color b, int t)
{
    return {a.r+(b.r-a.r)*t/256,a.g+(b.g-a.g)*t/256,a.b+(b.b-a.b)*t/256};
}

inline std::uint16_t pixel(Color c)
{
    // LovyanGFX sprites store RGB565 in panel byte order.
    return __builtin_bswap16(static_cast<std::uint16_t>((c.r>>3)<<11 | (c.g>>2)<<5 | (c.b>>3)));
}

struct Point { int x, y; float depth; };
struct Camera {
    Vec position, forward, side, up;

    Vec toView(Vec offset) const
    {
        return {dot(offset,side),dot(offset,up),dot(offset,forward)};
    }

    Point project(Vec p) const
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
