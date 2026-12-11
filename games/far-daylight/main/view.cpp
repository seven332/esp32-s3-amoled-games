#include "view.h"
#include <algorithm>
#include <cmath>

namespace far_daylight {
namespace {
using namespace scene;
struct Palette { Color sky, fog, ground, high, colony, fauna; };
constexpr Palette palettes[]{
    {{49,47,78}, {200,137,109}, {89,38,48}, {214,120,68}, {255,182,59}, {255,242,206}},
    {{19,48,91}, {130,187,209}, {28,71,98}, {173,227,235}, {38,249,209}, {228,244,250}},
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
    const auto target = __builtin_bswap16(pixel(color));
    for (int i=0;i<width*height;++i) {
        const auto src=__builtin_bswap16(out[i]);
        const auto r=((src>>11)*(32-amount)+(target>>11)*amount)>>5;
        const auto g=(((src>>5)&63)*(32-amount)+((target>>5)&63)*amount)>>5;
        const auto b=((src&31)*(32-amount)+(target&31)*amount)>>5;
        out[i]=__builtin_bswap16(static_cast<std::uint16_t>(r<<11|g<<5|b));
    }
}

void disc(std::uint16_t* out, Point p, int radius, Color light, Color dark, bool planet)
{
    if (p.depth < 1 || p.x+radius < 0 || p.x-radius >= width ||
        p.y+radius < 0 || p.y-radius >= height) return;
    for (int y=std::max(0,p.y-radius);y<std::min(height,p.y+radius+1);++y) {
        const int dy=y-p.y;
        const int span=static_cast<int>(std::sqrt(static_cast<float>(radius*radius-dy*dy)));
        const int start=std::max(0,p.x-span), end=std::min(width,p.x+span+1);
        for (int x=start;x<end;++x) {
            const int dx=x-p.x;
            const int shading=planet ? std::clamp(188-dx*160/radius+(y/4%9)*5,46,256) : 256;
            const bool rim=planet && span-std::abs(dx) < 2 && dx<0;
            out[y*width+x]=pixel(rim ? light : mix(dark,light,shading));
        }
    }
}

void sky(const Survey& game, const Camera& cam, std::uint16_t* out)
{
    std::fill_n(out,width*height,pixel({3,5,13}));
    const auto nebula=cam.project(game.dust());
    const float distance=magnitude(game.dust()-cam.position);
    if (game.inCloud()) {
        for (int y=0;y<height;++y) {
            const int w=(y*3+static_cast<int>(std::fmod(game.time()*39,64.0f)))&63;
            std::fill_n(out+y*width,width,pixel(mix({10,9,21},{58,43,74},50+w)));
        }
    } else if (nebula.depth > 1) {
        const int r=std::clamp(static_cast<int>(44000/std::max(1.0f,distance)),12,148);
        for(int i=3;i>=0;--i) {
            const int band=r*(i+2)/5;
            disc(out,{nebula.x+i*r/5,nebula.y+i*r/9,nebula.depth},band,
                 {19+i*4,18+i*2,35+i*7},{8,9,21},true);
        }
    }
    std::uint32_t seed=0xa305c81u;
    const int count=game.inCloud()?42:200;
    for (int i=0;i<count;++i) {
        auto sample=[&] {
            seed=seed*1664525u+1013904223u;
            return (seed>>8)*(2.0f/16777216.0f)-1.0f;
        };
        const Vec star=unit({sample(),sample(),sample()});
        const auto p=cam.project(cam.position+star*5000);
        if (p.depth>1) mark(out,p.x,p.y,pixel(i%7==0?Color{213,221,239}:Color{77,90,116}));
    }
    // Draw the distant body first when both worlds overlap.
    const bool reverse=magnitude(game.world(0).center-cam.position)<magnitude(game.world(1).center-cam.position);
    for (unsigned index : reverse ? std::array<unsigned,2>{1,0} : std::array<unsigned,2>{0,1}) {
        const auto& w=game.world(index);
        const auto& palette=palettes[index];
        const auto sun=cam.project(w.center+sunOffset);
        disc(out,sun,index==0?9:6,index==0?Color{255,232,154}:Color{247,106,84},{0,0,0},false);
        const auto planet=cam.project(w.center);
        const int r=std::clamp(static_cast<int>(focal*w.radius/std::max(10.0f,planet.depth)),2,270);
        disc(out,planet,r,palette.high,palette.ground,true);
    }
}

void animal(std::uint16_t* out,int x,int y,int size,bool ice,bool beat,std::uint16_t color)
{
    if (ice) {
        line(out,x-size,y,2*size,-size/2,color);
        for (int leg=-1;leg<=1;++leg)
            line(out,x+leg*size/2,y,leg*size/3+(beat?2:-2),size,color);
    } else {
        line(out,x,y,-size,beat?-size/2:size/3,color);
        line(out,x,y,size,beat?-size/2:size/3,color);
    }
}

void atmosphereSky(const Survey& game,const Camera& cam,const Palette& p,std::uint16_t* out)
{
    const Vec radial=unit(cam.position-game.world().center);
    const float forward=dot(cam.forward,radial);
    const float up=dot(cam.up,radial);
    const float density=std::clamp((135.0f-game.altitude())/125.0f,0.0f,1.0f);
    for (int y=0;y<height;++y) {
        const float elevation=forward+up*(height*0.5f-y)/focal;
        const float haze=std::clamp(1.0f-elevation*2.0f,0.0f,1.0f);
        const auto color=mix({7,11,22},mix(p.sky,p.fog,static_cast<int>(256*haze*haze)),
                             static_cast<int>(256*density));
        std::fill_n(out+y*width,width,pixel(color));
    }
    const auto sun=cam.project(cam.position+sunOffset);
    disc(out,sun,game.planet()==0?9:6,game.planet()==0?Color{255,232,154}:Color{247,106,84},{0,0,0},false);
}

void habitat(const Survey& game,const Camera& cam,const Palette& p,std::uint16_t* out,
             const std::uint16_t* depth)
{
    const unsigned index=game.planet();
    const auto& w=game.world();
    const Vec siteUp=unit(w.site-w.center);
    const Vec siteEast=unit(cross(siteUp,{0,0,1}),{1,0,0});
    const Vec siteNorth=cross(siteEast,siteUp);
    const bool active=game.habitatActive(), ice=index==1;
    const auto flora=pixel(p.colony), fauna=pixel(p.fauna);
    const auto visible=[&](Point q) {
        if (q.depth<nearPlane) return false;
        if (static_cast<unsigned>(q.x)>=width || static_cast<unsigned>(q.y)>=height) return true;
        return depth[q.y*width+q.x]<=depthScale/std::max(nearPlane,q.depth-0.8f);
    };
    const auto atSite=[&](float x,float z,float h){
        const Vec n=unit(w.site-w.center+siteEast*x+siteNorth*z);
        return game.surface(n,index)+n*h;
    };
    for (int i=0;i<11;++i) {
        const auto position=atSite((i%4-2)*6.0f,(i/4-1)*6.0f,1.0f);
        const auto q=cam.project(position);
        if (q.depth<3 || q.depth>200 || !visible(q)) continue;
        const int size=std::clamp(static_cast<int>(470/q.depth),2,20);
        line(out,q.x,q.y,0,-size,flora);
        line(out,q.x,q.y-size,-size/2,ice?0:-size/2,flora);
        line(out,q.x,q.y-size,size/2,ice?0:-size/2,flora);
        if (ice && active && i%4==0) line(out,q.x-size/2,q.y-size-size/3,size,0,pixel(p.fog));
    }
    for (int i=0;i<9;++i) {
        const float phase=std::fmod(game.time()+w.phase*14,14.0f);
        const float travel=active?std::clamp((phase-4)*0.17f-i*0.035f,0.0f,1.0f):0;
        const auto position=atSite((i%3-1)*5+(1-travel)*22,(i/3-1)*5-(1-travel)*(ice?13:65),
                                   ice?1.4f:(active?9.0f:4.0f));
        const auto q=cam.project(position);
        if (q.depth<3 || q.depth>235 || !visible(q)) continue;
        animal(out,q.x,q.y,std::clamp(static_cast<int>(430/q.depth),2,18),ice,
               (static_cast<int>(std::fmod(game.time()*6,2.0f))+i)%2==0,fauna);
    }
}
}

void View::draw(const Survey& game,std::uint16_t* out,std::uint16_t* depth)
{
    const Vec f=game.forward();
    const Vec r=unit(cross(game.up(),f),{1,0,0});
    const Vec cameraUp=cross(f,r);
    const Camera cam{game.position(),f,r,cameraUp};
    const float altitude=game.altitude();
    if (altitude>120) {
        sky(game,cam,out);
    } else {
        const auto& p=palettes[game.planet()];
        atmosphereSky(game,cam,p,out);
        drawTerrain(game,cam,p.fog,out,depth);
        habitat(game,cam,p,out,depth);
    }
    // Fade through the same cloud color on both sides of the representation switch.
    const float cover=std::clamp(1-std::abs(altitude-120.0f)/21.0f,0.0f,1.0f);
    if (cover>0) {
        const auto& p=palettes[game.planet()];
        fadeToCloud(out,mix(p.fog,p.high,145),static_cast<int>(cover*32+0.5f));
    }
    if (game.mode()==Mode::flying) {
        const auto reticle=pixel({197,222,226});
        line(out,width/2-6,height/2,12,0,reticle);
        line(out,width/2,height/2-6,0,12,reticle);
    }
}
}
