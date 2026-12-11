#include "survey.h"
#include <algorithm>
#include <cmath>

namespace far_daylight {
namespace {
float lerp(float from,float to,float t) { return from+(to-from)*t; }
float cubic(float t) { return t*t*(3.0f-2.0f*t); }
float smooth(float from,float to,float x)
{
    return cubic(std::clamp((x-from)/(to-from),0.0f,1.0f));
}

float lattice(std::uint32_t key)
{
    key ^= key >> 16;
    key *= 0x7feb352du;
    key ^= key >> 15;
    return (key >> 16)*(2.0f/65535.0f)-1.0f;
}

float noise(Vec p,std::uint32_t seed)
{
    // Bias the sample into positive lattice coordinates for all three frequencies.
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

TerrainSample landscape(const World& world,Vec n,bool ice)
{
    // Sampling the direction in 3D keeps the poles and longitude seam continuous.
    const float region=noise(n*5.2f,world.seed);
    const float folds=noise(n*18.0f,world.seed^0xf23a911du);
    const float grain=noise(n*183.0f,world.seed^0x619d3b21u);
    const float across=dot(n,world.channelAcross);
    if (ice) {
        const float basin=smooth(0.030f,0.205f,std::abs(across+0.03f+region*0.092f));
        const float fissure=1.0f-smooth(0.020f,0.17f,std::abs(folds+region*0.45f+0.14f));
        const float shelf=smooth(-0.28f,0.49f,region-folds*0.24f);
        const float elevation=-10.0f+basin*27.0f+shelf*15.0f+folds*5.0f-fissure*6.0f;
        return {elevation, std::clamp(0.31f+basin*0.49f+shelf*0.21f-fissure*0.49f,0.0f,1.0f), grain};
    }
    const float bank=smooth(0.024f,0.118f,std::abs(across-0.108f-region*0.095f-folds*0.026f));
    const float mesa=smooth(-0.26f,0.42f,region+folds*0.40f);
    const float slope=-13.0f+bank*(33.0f+mesa*19.0f)+region*10.0f+folds*3.0f;
    const float layers=slope/5.2f;
    const float layer=std::floor(layers);
    const float shelf=(layer+cubic(std::clamp((layers-layer-0.22f)*1.75f,0.0f,1.0f)))*5.2f;
    const float elevation=lerp(slope,shelf,0.55f);
    return {elevation, std::clamp(0.16f+bank*0.41f+mesa*0.24f+folds*0.18f,0.0f,1.0f), grain};
}
}

void Survey::prepareTerrain(unsigned index,float bearing)
{
    auto& w=worlds_[index];
    const Vec east=unit(cross(w.habitatNormal,{0,0,1}),{1,0,0});
    w.channelAcross=east*std::cos(bearing)+cross(east,w.habitatNormal)*std::sin(bearing);
    w.habitatElevation=landscape(w,w.habitatNormal,index==1).elevation;
    w.site=surface(w.habitatNormal,index);
}

TerrainSample Survey::terrain(Vec normal,unsigned index) const
{
    const auto& w=worlds_[index];
    auto sample=landscape(w,normal,index==1);
    const Vec fromSite=(normal-w.habitatNormal)*w.radius;
    const float blend=smooth(9.0f*9.0f,26.0f*26.0f,dot(fromSite,fromSite));
    sample.elevation=lerp(w.habitatElevation,sample.elevation,blend)+0.40f*sample.grain;
    return sample;
}
}
