#include "view.h"
#include <algorithm>
#include <cmath>

namespace far_daylight {
namespace {
struct Color { int r, g, b; };
struct Palette { Color space, rim, sky, fog, ground, high, colony, fauna; };
constexpr Palette palettes[]{
    {{8,5,13}, {243,141,77}, {38,21,52}, {146,77,96}, {89,38,48}, {214,120,68}, {255,182,59}, {255,242,206}},
    {{3,7,17}, {124,222,244}, {13,34,72}, {89,150,179}, {28,71,98}, {173,227,235}, {38,249,209}, {228,244,250}},
};

Color mix(Color a, Color b, int t)
{
    return {a.r + ((b.r-a.r)*t)/256, a.g + ((b.g-a.g)*t)/256, a.b + ((b.b-a.b)*t)/256};
}

std::uint16_t pixel(Color c)
{
    // LovyanGFX sprites store RGB565 in panel byte order.
    return __builtin_bswap16(static_cast<std::uint16_t>((c.r >> 3) << 11 | (c.g >> 2) << 5 | (c.b >> 3)));
}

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

constexpr float focal = 210;
constexpr Vec origin{0,0,0};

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

struct Point { int x, y; float depth; };
struct Camera {
    Vec position, forward, side, up;

    Point project(Vec p) const
    {
        const Vec delta=p-position;
        const float d=dot(delta,forward);
        if (d < 0.15f) return {0,0,d};
        return {width/2+static_cast<int>(std::clamp(dot(delta,side)*focal/d,-5000.0f,5000.0f)),
                height/2-static_cast<int>(std::clamp(dot(delta,up)*focal/d,-5000.0f,5000.0f)),d};
    }
};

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
        const auto sun=cam.project(w.center+Vec{-490,310,570});
        disc(out,sun,index==0?9:6,index==0?Color{255,232,154}:Color{247,106,84},{0,0,0},false);
        const auto planet=cam.project(w.center);
        const int r=std::clamp(static_cast<int>(focal*w.radius/std::max(10.0f,planet.depth)),2,270);
        disc(out,planet,r,palette.high,palette.ground,true);
    }
}

int edge(Point a, Point b, int x, int y)
{
    return (b.x-a.x)*(y-a.y)-(b.y-a.y)*(x-a.x);
}

void triangle(std::uint16_t* out, Point a, Point b, Point c, std::uint16_t color)
{
    if (a.depth < 0.15f || b.depth < 0.15f || c.depth < 0.15f) return;
    const int winding = edge(a,b,c.x,c.y);
    if (winding == 0) return;
    const int sign=winding>0?1:-1;
    const int firstX=std::max(0,std::min({a.x,b.x,c.x}));
    const int endX=std::min(width-1,std::max({a.x,b.x,c.x}));
    for (int y=std::max(0,std::min({a.y,b.y,c.y})); y<=std::min(height-1,std::max({a.y,b.y,c.y}));++y) {
        for (int x=firstX;x<=endX;++x) {
            if (edge(a,b,x,y)*sign>=0 && edge(b,c,x,y)*sign>=0 && edge(c,a,x,y)*sign>=0)
                out[y*width+x]=color;
        }
    }
}

void ship(const Survey& game,const Camera& cam,std::uint16_t* out)
{
    const Vec position=game.ship(), up=unit(position-game.world().center);
    const Vec forward=game.shipForward(), side=unit(cross(up,forward));
    constexpr std::array<Vec,16> mesh{{
        {-2,0,3},{2,0,3},{-3,0,-2.5f},{3,0,-2.5f},
        {-1.6f,1.5f,1},{1.6f,1.5f,1},{-1.7f,1.4f,-2},{1.7f,1.4f,-2},
        {-3.3f,0.55f,-2.3f},{-2.2f,0.55f,-3},{3.3f,0.55f,-2.3f},{2.2f,0.55f,-3},
        {-2,-1,1.8f},{2,-1,1.8f},{-2,-1,-2},{2,-1,-2}
    }};
    struct Face { unsigned a,b,c; Color color; };
    constexpr std::array<Face,20> faces{{
        {0,1,4,{65,132,160}}, {1,5,4,{102,174,197}},
        {4,5,6,{224,228,213}}, {5,7,6,{194,203,190}},
        {0,4,2,{233,165,86}}, {2,4,6,{213,155,81}},
        {1,3,5,{221,148,69}}, {3,7,5,{184,104,47}},
        {2,6,3,{110,133,144}}, {3,6,7,{90,109,124}},
        {0,2,1,{125,149,163}}, {1,2,3,{106,128,149}},
        {2,8,9,{176,182,170}}, {2,9,6,{145,166,170}},
        {3,11,10,{176,182,170}}, {3,7,11,{145,166,170}},
        {0,12,2,{107,127,136}}, {1,3,13,{107,127,136}},
        {2,14,6,{107,127,136}}, {3,7,15,{107,127,136}},
    }};
    std::array<Point,mesh.size()> projected{};
    for (unsigned i=0;i<mesh.size();++i)
        projected[i]=cam.project(position+side*mesh[i].x+up*mesh[i].y+forward*mesh[i].z);
    std::array<unsigned,faces.size()> order{};
    for (unsigned i=0;i<order.size();++i) order[i]=i;
    const auto depth=[&](unsigned i){const auto& f=faces[i];return projected[f.a].depth+projected[f.b].depth+projected[f.c].depth;};
    std::sort(order.begin(),order.end(),[&](unsigned a,unsigned b){return depth(a)>depth(b);});
    for (unsigned index:order) {
        const auto& f=faces[index];
        triangle(out,projected[f.a],projected[f.b],projected[f.c],pixel(f.color));
    }
}

void suit(const Survey& game,const Camera& cam,std::uint16_t* out)
{
    const Vec vertical=game.up();
    const Vec forward=unit(cam.forward-vertical*dot(cam.forward,vertical),{0,0,1});
    const Vec side=unit(cross(vertical,forward),cam.side);
    const Vec feet=game.position()-vertical*1.65f;
    const auto box=[&](Vec center,Vec half,Color color) {
        std::array<Point,8> v{};
        for (unsigned i=0;i<v.size();++i) {
            v[i]=cam.project(center+side*((i&1)?half.x:-half.x)+
                             vertical*((i&2)?half.y:-half.y)+forward*((i&4)?half.z:-half.z));
        }
        constexpr unsigned quads[][4]{{0,1,3,2},{5,4,6,7},{4,0,2,6},{1,5,7,3},{2,3,7,6},{4,5,1,0}};
        std::array<unsigned,6> order{0,1,2,3,4,5};
        const auto z=[&](unsigned i){return v[quads[i][0]].depth+v[quads[i][2]].depth;};
        std::sort(order.begin(),order.end(),[&](unsigned a,unsigned b){return z(a)>z(b);});
        for (unsigned i:order) {
            const auto& face=quads[i];
            const auto shade=pixel(mix({28,44,59},color,120+i*23));
            triangle(out,v[face[0]],v[face[1]],v[face[2]],shade);
            triangle(out,v[face[0]],v[face[2]],v[face[3]],shade);
        }
    };
    const float stride=std::sin(game.walkDistance()*4.7f)*0.13f;
    for (int sign : {-1,1}) {
        const Vec hip=feet+side*(sign*0.14f);
        box(hip+vertical*0.39f+forward*(stride*sign),{0.084f,0.31f,0.095f},{156,169,165});
        box(hip+vertical*0.09f+forward*(0.15f+stride*sign),{0.105f,0.09f,0.18f},{42,58,72});
        box(feet+side*(sign*0.29f)+vertical*0.97f+forward*(0.19f-stride*sign),
            {0.08f,0.31f,0.095f},{221,202,166});
        box(feet+side*(sign*0.29f)+vertical*0.64f+forward*(0.21f-stride*sign),
            {0.075f,0.078f,0.105f},{222,149,63});
    }
    box(feet+vertical*1.10f,{0.22f,0.32f,0.12f},{215,213,183});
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

void ground(const Survey& game,const Camera& cam,std::uint16_t* out)
{
    const unsigned index=game.planet();
    const auto& w=game.world();
    const auto& p=palettes[index];
    const float altitude=game.altitude();
    const Vec vertical=unit(cam.position-w.center);
    const Vec ahead=unit(cam.forward-vertical*dot(cam.forward,vertical),cam.up);
    const Vec right=unit(cross(vertical,ahead),cam.side);
    const int horizon=height/2+static_cast<int>(dot(cam.forward,vertical)*focal);
    const float haze=std::clamp((120-altitude)/100,0.0f,1.0f);
    for (int y=0;y<height;++y) {
        const int nearHorizon=std::clamp(235-std::abs(y-horizon)*2,0,250);
        const auto color=mix({3,5,13},mix(p.sky,p.fog,nearHorizon),static_cast<int>(haze*256));
        std::fill_n(out+y*width,width,pixel(color));
    }
    for (int col=0;col<width;col+=3) {
        const Vec ray=ahead+right*((col-width/2)/focal);
        int bottom=height;
        for (float d=4;d<280 && bottom>0;d+=2.6f+d*0.075f) {
            const Vec footprint=game.surface(cam.position-w.center+ray*d,index);
            const float displacement=dot(cam.position-footprint,vertical);
            const int top=std::clamp(horizon+static_cast<int>(displacement*focal/d),0,height);
            if (top>=bottom) continue;
            const float band=game.relief(unit(footprint-w.center),index);
            const auto color=pixel(mix(mix(p.ground,p.high,std::clamp(static_cast<int>(band*9),0,256)),
                                       p.fog,std::min(static_cast<int>(d),230)));
            for (int y=top;y<bottom;++y) std::fill_n(out+y*width+col,3,color);
            bottom=top;
        }
    }

    const Vec siteUp=unit(w.site-w.center);
    const Vec siteEast=unit(cross(siteUp,{0,0,1}),{1,0,0});
    const Vec siteNorth=cross(siteEast,siteUp);
    const bool active=game.habitatActive(), ice=index==1;
    const auto flora=pixel(p.colony), fauna=pixel(p.fauna);
    const auto visible=[&](Vec p) {
        const Vec ray=p-cam.position;
        for (float t : {0.24f,0.48f,0.72f,0.90f}) {
            if (game.clearance(cam.position+ray*t,index)<-0.2f) return false;
        }
        return true;
    };
    const auto atSite=[&](float x,float z,float h){
        const Vec n=unit(w.site-w.center+siteEast*x+siteNorth*z);
        return game.surface(n,index)+n*h;
    };
    for (int i=0;i<11;++i) {
        const auto position=atSite((i%4-2)*6.0f,(i/4-1)*6.0f,1.0f);
        const auto q=cam.project(position);
        if (q.depth<3 || q.depth>200 || !visible(position)) continue;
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
        if (q.depth<3 || q.depth>235 || !visible(position)) continue;
        animal(out,q.x,q.y,std::clamp(static_cast<int>(430/q.depth),2,18),ice,
               (static_cast<int>(std::fmod(game.time()*6,2.0f))+i)%2==0,fauna);
    }
    if (game.mode()==Mode::walking && visible(game.ship()+unit(game.ship()-w.center)*1.5f)) ship(game,cam,out);
}
}

void View::draw(const Survey& game,std::uint16_t* out)
{
    const Vec f=game.forward();
    const Vec r=unit(cross(game.up(),f),{1,0,0});
    const Vec cameraUp=cross(f,r);
    const Vec cameraPosition=game.position()+(game.mode()==Mode::walking ? origin : game.up()*2.3f);
    const Camera cam{cameraPosition,f,r,cameraUp};
    const float altitude=game.altitude();
    if (altitude>120) {
        sky(game,cam,out);
    } else {
        ground(game,cam,out);
    }
    // Fade through the same cloud color on both sides of the representation switch.
    const float cover=std::clamp(1-std::abs(altitude-120.0f)/21.0f,0.0f,1.0f);
    if (cover>0) {
        const auto& p=palettes[game.planet()];
        fadeToCloud(out,mix(p.fog,p.high,145),static_cast<int>(cover*32+0.5f));
    }
    if (game.mode()==Mode::walking) {
        suit(game,cam,out);
    } else {
        const auto frame=pixel({38,47,61});
        const Point a{0,height,1},b{width-1,height,1}, c{width/2,height-16,1};
        triangle(out,a,b,c,frame);
        line(out,1,height-29,73,28,frame);
        line(out,width-2,height-29,-73,28,frame);
        const auto reticle=pixel({197,222,226});
        line(out,width/2-6,height/2,12,0,reticle);
        line(out,width/2,height/2-6,0,12,reticle);
    }
}
}
