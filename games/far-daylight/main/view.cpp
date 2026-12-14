#include "view.h"
#include <algorithm>
#include <cmath>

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
    const auto target = __builtin_bswap16(pixel(color));
    for (int i=0;i<width*height;++i) {
        const auto src=__builtin_bswap16(out[i]);
        const auto r=((src>>11)*(32-amount)+(target>>11)*amount)>>5;
        const auto g=(((src>>5)&63)*(32-amount)+((target>>5)&63)*amount)>>5;
        const auto b=((src&31)*(32-amount)+(target&31)*amount)>>5;
        out[i]=__builtin_bswap16(static_cast<std::uint16_t>(r<<11|g<<5|b));
    }
}

void sunDisc(std::uint16_t* out,Point p,int radius,Color light)
{
    if (p.depth<1) return;
    const auto color=pixel(light);
    for (int y=std::max(0,p.y-radius);y<std::min(height,p.y+radius+1);++y) {
        const int dy=y-p.y;
        const int span=static_cast<int>(std::sqrt(static_cast<float>(radius*radius-dy*dy)));
        const int first=std::max(0,p.x-span), last=std::min(width,p.x+span+1);
        if (first<last) std::fill(out+y*width+first,out+y*width+last,color);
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
    sunDisc(out,sun,game.planet()==0?9:6,game.planet()==0?Color{255,232,154}:Color{247,106,84});
}
}

void View::draw(const Survey& game,std::uint16_t* out,std::uint16_t* depth)
{
    const float altitude=game.altitude();
    const auto& p=palettes[game.planet()];
    // Use the same cloud color on both sides of the representation switch.
    const float cover=std::clamp(1-std::abs(altitude-120.0f)/21.0f,0.0f,1.0f);
    const int cloud=static_cast<int>(cover*32+0.5f);
    const auto cloudColor=mix(p.fog,p.high,145);
    if (cloud==32) {
        std::fill_n(out,width*height,pixel(cloudColor));
    } else {
        const Vec f=game.forward();
        const Vec r=unit(cross(game.up(),f),{1,0,0});
        const Camera cam{game.position(),f,r,cross(f,r)};
        if (altitude>120) {
            drawSpace(game,cam,space_,out);
        } else {
            atmosphereSky(game,cam,p,out);
            drawTerrain(game,cam,p.fog,out,depth);
            drawCommunities(game,cam,p.fog,out,depth);
        }
        if (cloud>0) fadeToCloud(out,cloudColor,cloud);
    }
    if (game.mode()==Mode::flying) {
        const auto reticle=pixel({197,222,226});
        line(out,width/2-6,height/2,12,0,reticle);
        line(out,width/2,height/2-6,0,12,reticle);
    }
}
}
