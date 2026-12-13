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
    sunDisc(out,sun,game.planet()==0?9:6,game.planet()==0?Color{255,232,154}:Color{247,106,84});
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
    const auto visible=[&](Point q,int margin) {
        if (q.depth<nearPlane) return false;
        if (q.x<-margin || q.x>=width+margin || q.y<-margin || q.y>=height+margin) return false;
        const int x=std::clamp(q.x,0,width-1), y=std::clamp(q.y,0,height-1);
        return depth[y*width+x]<=depthScale/std::max(nearPlane,q.depth-0.8f);
    };
    const auto atSite=[&](float x,float z,float h){
        const Vec n=unit(w.site-w.center+siteEast*x+siteNorth*z);
        return game.surface(n,index)+n*h;
    };
    for (int i=0;i<11;++i) {
        const auto position=atSite((i%4-2)*6.0f,(i/4-1)*6.0f,1.0f);
        const auto q=cam.project(position);
        if (q.depth<3 || q.depth>200) continue;
        const int size=std::clamp(static_cast<int>(470/q.depth),2,20);
        if (!visible(q,size*2)) continue;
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
        if (q.depth<3 || q.depth>235) continue;
        const int size=std::clamp(static_cast<int>(430/q.depth),2,18);
        if (!visible(q,size+2)) continue;
        animal(out,q.x,q.y,size,ice,
               (static_cast<int>(std::fmod(game.time()*6,2.0f))+i)%2==0,fauna);
    }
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
            habitat(game,cam,p,out,depth);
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
