#include "raster.h"
#include "view.h"
#include <cmath>

namespace far_daylight {
namespace {
using namespace scene;

struct Materials { Color floor, crest, strata, shade; };
constexpr Materials rock{{103,53,41},{235,161,104},{164,86,66},{39,31,48}};
constexpr Materials ice{{40,111,150},{209,236,239},{74,134,164},{23,47,82}};

Color groundColor(const Materials& m,float cover,float grain,float elevation,
                  Vec normal,Vec radial,Vec light,Color fog,int haze)
{
    const float incline=1.0f-std::clamp(dot(normal,radial),0.0f,1.0f);
    const float exposed=std::clamp(incline*2.7f,0.0f,1.0f);
    const float layer=elevation*0.27f+grain*0.15f;
    const float bed=1.0f-std::abs(2.0f*(layer-std::floor(layer))-1.0f);
    const int material=static_cast<int>(std::clamp(cover+grain*0.15f,0.0f,1.0f)*256);
    const auto base=mix(mix(m.floor,m.crest,material),m.strata,static_cast<int>(exposed*bed*210));
    const int sun=static_cast<int>(70+186*std::max(0.0f,dot(normal,light)));
    return mix(mix(m.shade,base,sun),fog,haze);
}

void stones(const Survey& game,const Camera& cam,const Target& target,const Materials& m,Color fog,Vec light)
{
    constexpr float grid=8.0f, range=34.0f;
    const auto& world=game.world();
    const bool frozen=game.planet()==1;
    const Vec fromCenter=cam.position-world.center;
    const Vec foot=unit(fromCenter)*world.radius;
    const auto cellIndex=[](float p) { return static_cast<int>(std::floor(p/grid)); };
    const int xEnd=cellIndex(foot.x+range), yEnd=cellIndex(foot.y+range), zEnd=cellIndex(foot.z+range);
    const float nearby=std::clamp((29.0f-game.altitude())/10.0f,0.0f,1.0f);
    for (int z=cellIndex(foot.z-range);z<=zEnd;++z) {
        for (int y=cellIndex(foot.y-range);y<=yEnd;++y) {
            for (int x=cellIndex(foot.x-range);x<=xEnd;++x) {
                std::uint32_t key=world.seed+x*0x8da6b343u+y*0xd8163841u+z*0xcb1ab31fu;
                key=(key^(key>>16))*0x7feb352du;
                key^=key>>15;
                if ((key&3u)==0) continue;
                const Vec cell=Vec{x+((key>>2)&63u)/64.0f,y+((key>>8)&63u)/64.0f,
                                   z+((key>>14)&63u)/64.0f}*grid;
                const Vec offset=cell-foot;
                const float distanceSquared=dot(offset,offset);
                if (distanceSquared>range*range) continue;
                const float radius=magnitude(cell);
                if (std::abs(radius-world.radius)>grid*0.40f) continue;
                const Vec up=cell*(1.0f/radius);
                const auto sample=game.terrain(up,game.planet());
                const Vec position=up*(world.radius+sample.elevation)-fromCenter;
                const Vec view=cam.toView(position);
                const float lod=std::min(1.0f,(range*range-distanceSquared)/460.0f)*nearby;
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
                constexpr unsigned faces[][3]{{0,1,4},{1,5,4},{1,2,5},{2,3,5},{3,4,5},{3,0,4}};
                const auto stone=mix(m.strata,m.crest,frozen?135:69);
                for (const auto& face : faces) {
                    const Vec a=vertices[face[0]], b=vertices[face[1]], c=vertices[face[2]];
                    const auto normal=unit(cross(b-a,c-a),up);
                    const auto sun=static_cast<int>(60+196*std::max(0.0f,dot(normal,light)));
                    const auto color=mix(mix(m.shade,stone,sun),fog,static_cast<int>(view.z*0.78f));
                    target.triangle(project(cam.toView(a),color),project(cam.toView(b),color),
                                    project(cam.toView(c),color));
                }
            }
        }
    }
}
}

void View::drawTerrain(const Survey& game,const Camera& cam,Color fog,
                       std::uint16_t* pixels,std::uint16_t* depth)
{
    const auto& world=game.world();
    const auto index=game.planet();
    const auto& material=index==0 ? rock : ice;
    const Vec fromCenter=cam.position-world.center;
    const Vec radial=unit(fromCenter);
    const Vec east=unit(cross(radial,{0,0,1}),{1,0,0});
    const Vec north=cross(east,radial);
    const Vec light=unit(sunOffset);
    const Target target{pixels,depth};
    std::fill_n(depth,width*height,0);

    // A spherical mesh goes from sub-meter spacing underfoot to widely spaced
    // rings in the distance. The ring basis is independent of the look direction.
    const auto build=[&](Ring& ring,float distance) {
        constexpr float arc=6.28318530718f/sectors;
        const float advanceX=std::cos(arc), advanceY=std::sin(arc);
        const float sine=std::sin(distance/world.radius);
        const Vec center=radial*std::cos(distance/world.radius);
        const Vec u=east*sine, v=north*sine;
        float x=1,y=0;
        for (auto& vertex : ring) {
            const Vec n=center+u*x+v*y;
            const auto sample=game.terrain(n,index);
            vertex={n*(world.radius+sample.elevation)-fromCenter,sample.cover,sample.grain};
            const float nextX=x*advanceX-y*advanceY;
            y=y*advanceX+x*advanceY;
            x=nextX;
        }
    };
    const auto shade=[&](const Ring& before,const Ring& ring,const Ring& after,LitRing& output,float distance) {
        const int haze=static_cast<int>(222*distance/(distance+151.0f));
        for (int j=0;j<sectors;++j) {
            const auto& v=ring[j];
            const Vec side=ring[(j+1)%sectors].position-ring[(j+sectors-1)%sectors].position;
            const Vec along=after[j].position-before[j].position;
            const Vec fromWorldCenter=fromCenter+v.position;
            const float radius=magnitude(fromWorldCenter);
            const Vec up=fromWorldCenter*(1.0f/radius);
            const Vec normal=unit(cross(side,along),up);
            const auto color=groundColor(material,v.cover,v.grain,radius-world.radius,normal,up,light,fog,haze);
            output[j]=project(cam.toView(v.position),color);
        }
    };

    int before=0, current=1, after=2, litBefore=0, litCurrent=1;
    const float altitude=game.altitude();
    const float step=std::max(0.54f,altitude*0.065f);
    float distance=step*1.2f;
    const auto next=[&](float d) { return d+step+d*0.155f; };
    const auto center=game.terrain(radial,index);
    const auto centerPoint=radial*(world.radius+center.elevation)-fromCenter;
    for (auto& v : rings_[before]) v={centerPoint,center.cover,center.grain};
    const auto centerColor=groundColor(material,center.cover,center.grain,center.elevation,
                                       radial,radial,light,fog,0);
    const auto centerLit=project(cam.toView(centerPoint),centerColor);
    build(rings_[current],distance);
    build(rings_[after],next(distance));
    shade(rings_[before],rings_[current],rings_[after],lit_[litBefore],distance);
    for (int j=0;j<sectors;++j) {
        target.triangle(centerLit,lit_[litBefore][j],lit_[litBefore][(j+1)%sectors],true);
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
        for (int j=0;j<sectors;++j) {
            const int k=(j+1)%sectors;
            const auto& near=lit_[litBefore];
            const auto& far=lit_[litCurrent];
            target.triangle(near[j],far[j],far[k],true);
            target.triangle(near[j],far[k],near[k],true);
        }
        std::swap(litBefore,litCurrent);
    }
    if (altitude<29.0f) stones(game,cam,target,material,fog,light);
}
}
