#pragma once

#include "geom.h"
#include <algorithm>
#include <cstdint>

namespace far_daylight::procedural {
inline float lerp(float from,float to,float t) { return from+(to-from)*t; }
inline float cubic(float t) { return t*t*(3.0f-2.0f*t); }
inline float smooth(float from,float to,float x)
{
    return cubic(std::clamp((x-from)*(1.0f/(to-from)),0.0f,1.0f));
}

inline float lattice(std::uint32_t key)
{
    key ^= key >> 16;
    key *= 0x7feb352du;
    key ^= key >> 15;
    return (key >> 16)*(2.0f/65535.0f)-1.0f;
}

inline float noise(Vec p,std::uint32_t seed)
{
    // Bias the sample into positive lattice coordinates for the frequencies used by the terrain and dust fields.
    p=p+Vec{256.37f,256.19f,256.71f};
    const int x=static_cast<int>(p.x), y=static_cast<int>(p.y), z=static_cast<int>(p.z);
    const float u=cubic(p.x-x), v=cubic(p.y-y), w=cubic(p.z-z);
    constexpr std::uint32_t dx=0x9e3779b1u, dy=0x85ebca77u, dz=0xc2b2ae3du;
    const std::uint32_t key=seed+x*dx+y*dy+z*dz;
    const auto plane=[&](std::uint32_t k) {
        return lerp(lerp(lattice(k),lattice(k+dx),u),lerp(lattice(k+dy),lattice(k+dy+dx),u),v);
    };
    return lerp(plane(key),plane(key+dz),w);
}
}
