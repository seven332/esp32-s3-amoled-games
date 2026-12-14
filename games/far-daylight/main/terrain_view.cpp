#include "raster.h"
#include "view.h"
#include <cmath>
#include <cstring>

namespace far_daylight {
namespace {
using namespace scene;

struct Materials { Color floor, crest, strata, shade; };
constexpr Materials rock{{103,53,41},{235,161,104},{164,86,66},{39,31,48}};
constexpr Materials ice{{40,111,150},{209,236,239},{74,134,164},{23,47,82}};

struct SectorUnit { float x, y; };

const std::array<SectorUnit, 48>& sectorTable()
{
    static const auto table = [] {
        std::array<SectorUnit, 48> t{};
        constexpr float arc = 6.28318530718f / 48.0f;
        for (int j = 0; j < 48; ++j) {
            t[j] = {std::cos(arc * j), std::sin(arc * j)};
        }
        return t;
    }();
    return table;
}

inline Color groundColor(const Materials& m,float cover,float grain,float elevation,
                         Vec normal,Vec radial,Vec light,Color fog,int haze)
{
    const float incline=1.0f-std::clamp(dot(normal,radial),0.0f,1.0f);
    const float exposed=std::clamp(incline*2.7f,0.0f,1.0f);
    const float layer=elevation*0.27f+grain*0.15f;
    const float bed=1.0f-std::abs(2.0f*(layer-static_cast<float>(floorInt(layer)))-1.0f);
    const int material=static_cast<int>(std::clamp(cover+grain*0.15f,0.0f,1.0f)*256);
    const auto base=mix(mix(m.floor,m.crest,material),m.strata,static_cast<int>(exposed*bed*210));
    const int sun=static_cast<int>(70+186*std::max(0.0f,dot(normal,light)));
    return mix(mix(m.shade,base,sun),fog,haze);
}

void stones(const Survey& game,const Camera& cam,const Target& target,const Materials& m,Color fog,Vec light,
            float altitude,float centerElevation)
{
    constexpr float grid=8.0f, invGrid=1.0f/grid, range=34.0f, invLodSpan=1.0f/460.0f;
    const auto& world=game.world();
    const bool frozen=game.planet()==1;
    const float surfaceRadius = world.radius + centerElevation;
    const float minElev = frozen ? -22.0f : -28.0f;
    const float maxElev = frozen ? 40.0f : 56.0f;
    const float maxRise = std::max(0.0f, maxElev - centerElevation);
    const float maxDrop = std::min(0.0f, minElev - centerElevation);
    const Vec fromCenter=cam.position-world.center;
    const Vec foot=unit(fromCenter)*world.radius;
    const auto cellIndex=[](float p) { return floorInt(p*invGrid); };
    const int xEnd=cellIndex(foot.x+range), yEnd=cellIndex(foot.y+range), zEnd=cellIndex(foot.z+range);
    const float nearby=std::clamp((29.0f-altitude)*0.1f,0.0f,1.0f);
    const float rMin = world.radius - grid * 0.40f;
    const float rMax = world.radius + grid * 0.40f;
    const float rMinSq = rMin * rMin;
    const float rMaxSq = rMax * rMax;
    for (int z=cellIndex(foot.z-range);z<=zEnd;++z) {
        for (int y=cellIndex(foot.y-range);y<=yEnd;++y) {
            for (int x=cellIndex(foot.x-range);x<=xEnd;++x) {
                std::uint32_t key=world.seed+x*0x8da6b343u+y*0xd8163841u+z*0xcb1ab31fu;
                key=(key^(key>>16))*0x7feb352du;
                key^=key>>15;
                if ((key&3u)==0) continue;
                const Vec cell=Vec{x+((key>>2)&63u)*(1.0f/64.0f),y+((key>>8)&63u)*(1.0f/64.0f),
                                   z+((key>>14)&63u)*(1.0f/64.0f)}*grid;
                const Vec offset=cell-foot;
                const float distanceSquared=dot(offset,offset);
                if (distanceSquared>range*range) continue;
                const float cellDot=dot(cell,cell);
                if (cellDot<rMinSq || cellDot>rMaxSq) continue;
                const Vec up=cell*invSqrt(cellDot);
                // Reject cells guaranteed behind the near plane even at the world's extreme elevation.
                const float upFwd = dot(up, cam.forward);
                const float maxViewZ = dot(up * surfaceRadius - fromCenter, cam.forward) +
                                       (upFwd >= 0.0f ? maxRise : maxDrop) * upFwd;
                if (maxViewZ < nearPlane) continue;
                const auto sample=game.terrain(up,game.planet());
                const Vec position=up*(world.radius+sample.elevation)-fromCenter;
                const Vec view=cam.toView(position);
                const float lod=std::min(1.0f,(range*range-distanceSquared)*invLodSpan)*nearby;
                const float size=(0.32f+((key>>20)&255u)*(1.22f/255))*lod;
                if (view.z<nearPlane || size*focal<view.z*2.5f) continue;
                if (std::abs(view.x)>view.z*width*0.5f/focal+size*2 ||
                    std::abs(view.y)>view.z*height*0.5f/focal+size*2) continue;
                if (game.landingGrade(up,game.planet())>0.48f) continue;

                const Vec east=unit(cross(up,{0,0,1}),{1,0,0});
                const Vec north=cross(east,up);
                const Vec across=(east+north*(sample.grain*0.7f))*size;
                const Vec along=(north-east*(sample.grain*0.7f))*(size*(frozen?0.63f:1.11f));
                const Vec base=position-up*(size*0.42f);
                const Vec ridge=position+across*(sample.grain*0.45f)+up*(size*(frozen?1.05f:0.55f));
                const Vec vertices[]{base-across-along,base-across+along,base+across+along,base+across-along,
                                     ridge-along*0.53f,ridge+along*0.33f-up*(size*0.26f)};
                LitVertex projected[6];
                for (int vi = 0; vi < 6; ++vi) {
                    projectInto(projected[vi], cam.toView(vertices[vi]), {});
                }
                constexpr unsigned faces[][3]{{0,1,4},{1,5,4},{1,2,5},{2,3,5},{3,4,5},{3,0,4}};
                const auto stone=mix(m.strata,m.crest,frozen?135:69);
                const int stoneHaze=static_cast<int>(view.z*0.78f);
                for (const auto& face : faces) {
                    auto& pa = projected[face[0]];
                    auto& pb = projected[face[1]];
                    auto& pc = projected[face[2]];
                    if (pa.clip & pb.clip & pc.clip) continue;
                    const Vec a=vertices[face[0]], b=vertices[face[1]], c=vertices[face[2]];
                    const auto normal=unit(cross(b-a,c-a),up);
                    const auto sun=static_cast<int>(60+196*std::max(0.0f,dot(normal,light)));
                    const auto color=mix(mix(m.shade,stone,sun),fog,stoneHaze);
                    pa.screen.color = color;
                    pb.screen.color = color;
                    pc.screen.color = color;
                    target.triangle(pa,pb,pc,false,true);
                }
            }
        }
    }
}
}

void View::drawTerrain(const Survey& game,const Camera& cam,Color fog,float altitude,
                       const Target& target)
{
    const auto& world=game.world();
    const auto index=game.planet();
    const auto& material=index==0 ? rock : ice;
    const Vec fromCenter=cam.position-world.center;
    const Vec radial=unit(fromCenter);
    const Vec east=unit(cross(radial,{0,0,1}),{1,0,0});
    const Vec north=cross(east,radial);
    const Vec light=unit(sunOffset);

    // Rings are centered on the camera's radial axis, so every ring vertex has exact horizontal
    // azimuth equal to its sector angle regardless of terrain height or distance. When the frustum
    // does not contain the vertical axis, only sectors inside the corner-ray azimuth span can enter.
    int drawStart = 0;
    int drawCount = sectors;
    const float fwdRad = dot(cam.forward, radial);
    const float sideRad = dot(cam.side, radial);
    if (std::abs(fwdRad) < 0.58f && std::abs(sideRad) < 0.35f) {
        const float fwdE = dot(cam.forward, east);
        const float fwdN = dot(cam.forward, north);
        if (fwdE * fwdE + fwdN * fwdN > 0.16f) {
            const float centerAng = std::atan2(fwdN, fwdE);
            constexpr float halfW = width * 0.5f / focal;
            constexpr float halfH = height * 0.5f / focal;
            float minRel = 0.0f, maxRel = 0.0f;
            bool valid = true;
            for (int sx = -1; sx <= 1; sx += 2) {
                for (int sy = -1; sy <= 1; sy += 2) {
                    const Vec ray = cam.forward + cam.side * (sx * halfW) + cam.up * (sy * halfH);
                    const float re = dot(ray, east);
                    const float rn = dot(ray, north);
                    if (re * re + rn * rn < 0.04f) {
                        valid = false;
                        break;
                    }
                    float rel = std::atan2(rn, re) - centerAng;
                    if (rel > 3.14159265f) rel -= 6.28318531f;
                    if (rel < -3.14159265f) rel += 6.28318531f;
                    if (rel < minRel) minRel = rel;
                    if (rel > maxRel) maxRel = rel;
                }
                if (!valid) break;
            }
            if (valid && (maxRel - minRel) < 4.5f) {
                constexpr float invArc = static_cast<float>(sectors) / 6.28318530718f;
                const int sMin = floorInt((centerAng + minRel) * invArc) - 2;
                const int sMax = ceilInt((centerAng + maxRel) * invArc) + 2;
                const int quadCount = sMax - sMin;
                if (quadCount > 0 && quadCount + 3 < sectors) {
                    drawStart = ((sMin % sectors) + sectors) % sectors;
                    drawCount = quadCount;
                }
            }
        }
    }
    const bool fullRing = drawCount == sectors;
    const int shadeStart = fullRing ? 0 : drawStart;
    const int shadeCount = fullRing ? sectors : drawCount + 1;
    const int buildStart = fullRing ? 0 : (drawStart + sectors - 1) % sectors;
    const int buildCount = fullRing ? sectors : drawCount + 3;
    const auto& table = sectorTable();
    const float invWorldR = 1.0f / world.radius;

    // A spherical mesh goes from sub-meter spacing underfoot to widely spaced
    // rings in the distance. The ring basis is independent of the look direction.
    const auto build=[&](Ring& ring,float distance) {
        const float theta=distance*invWorldR;
        const float sine=std::sin(theta);
        const Vec center=radial*std::cos(theta);
        const Vec u=east*sine, v=north*sine;
        int j=buildStart;
        for (int k=0;k<buildCount;++k) {
            const auto& sc=table[j];
            const Vec n=center+u*sc.x+v*sc.y;
            const auto sample=game.terrain(n,index);
            ring[j]={n*(world.radius+sample.elevation)-fromCenter,n,sample.elevation,sample.cover,sample.grain};
            if (++j==sectors) j=0;
        }
    };
    const auto shade=[&](const Ring& before,const Ring& ring,const Ring& after,LitRing& output,float distance) {
        const int haze=static_cast<int>(222*distance/(distance+151.0f));
        int j=shadeStart;
        for (int k=0;k<shadeCount;++k) {
            const auto& v=ring[j];
            const int prevJ=j==0 ? sectors-1 : j-1;
            const int nextJ=j==sectors-1 ? 0 : j+1;
            const Vec side=ring[nextJ].position-ring[prevJ].position;
            const Vec along=after[j].position-before[j].position;
            const Vec normal=unit(cross(side,along),v.normal);
            const auto color=groundColor(material,v.cover,v.grain,v.elevation,normal,v.normal,light,fog,haze);
            projectInto(output[j],cam.toView(v.position),color);
            j=nextJ;
        }
    };

    int before=0, current=1, after=2, litBefore=0, litCurrent=1;
    const float step=std::max(0.54f,altitude*0.065f);
    float distance=step*1.2f;
    const auto next=[&](float d) { return d+step+d*0.155f; };
    const auto center=game.terrain(radial,index);
    const auto centerPoint=radial*(world.radius+center.elevation)-fromCenter;
    {
        int j=shadeStart;
        for (int k=0;k<shadeCount;++k) {
            rings_[before][j]={centerPoint,radial,center.elevation,center.cover,center.grain};
            if (++j==sectors) j=0;
        }
    }
    const auto centerColor=groundColor(material,center.cover,center.grain,center.elevation,
                                       radial,radial,light,fog,0);
    const auto centerLit=project(cam.toView(centerPoint),centerColor);
    build(rings_[current],distance);
    build(rings_[after],next(distance));
    shade(rings_[before],rings_[current],rings_[after],lit_[litBefore],distance);
    {
        int j=drawStart;
        for (int k=0;k<drawCount;++k) {
            const int nextJ=j==sectors-1 ? 0 : j+1;
            target.triangle(centerLit,lit_[litBefore][j],lit_[litBefore][nextJ],true);
            j=nextJ;
        }
    }

    const float range=186.0f+altitude*1.66f;
    while (distance<range) {
        const int unused=before;
        before=current;
        current=after;
        after=unused;
        distance=next(distance);
        build(rings_[after],next(distance));
        shade(rings_[before],rings_[current],rings_[after],lit_[litCurrent],distance);
        const auto& near=lit_[litBefore];
        const auto& far=lit_[litCurrent];
        int j=drawStart;
        for (int k=0;k<drawCount;++k) {
            const int nextJ=j==sectors-1 ? 0 : j+1;
            target.triangle(near[j],far[j],far[nextJ],true);
            target.triangle(near[j],far[nextJ],near[nextJ],true);
            j=nextJ;
        }
        std::swap(litBefore,litCurrent);
    }
    if (altitude<29.0f) stones(game,cam,target,material,fog,light,altitude,center.elevation);
}
}
