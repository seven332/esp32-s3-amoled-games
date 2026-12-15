#include "space_view.h"
#include "noise.h"

#include <algorithm>
#include <cmath>

namespace far_daylight {
namespace {
using namespace scene;
using namespace procedural;

constexpr float dustRadius = 330.0f;
constexpr int dustSize = SpaceMaps::dustSize;
constexpr int mapSize = SpaceMaps::surfaceSize;
constexpr float pixelAngle = 1.0f/focal;
constexpr Color spaceColor{3,5,13};
constexpr int spaceRed=spaceColor.r>>3, spaceGreen=spaceColor.g>>2, spaceBlue=spaceColor.b>>3;

struct OrbitColors { Color basin, plain, ridge, night, air; };
constexpr OrbitColors worlds[]{
    {{98,43,45},{181,96,58},{248,193,125},{12,9,19},{255,165,98}},
    {{32,76,118},{83,161,192},{230,251,247},{6,13,27},{121,216,255}},
};

int weight(float t)
{
    return static_cast<int>(std::clamp(t,0.0f,1.0f)*256);
}

float signOf(float v) { return v<0 ? -1.0f : 1.0f; }

Vec mapNormal(float u,float v)
{
    const float z=1.0f-std::abs(u)-std::abs(v);
    if (z<0) return unit({(1.0f-std::abs(v))*signOf(u),(1.0f-std::abs(u))*signOf(v),z});
    return unit({u,v,z});
}

std::uint32_t mixSurface(std::uint32_t a,std::uint32_t b,unsigned blend)
{
    constexpr std::uint32_t mask=0x00ff00ffu;
    const unsigned inverse=256-blend;
    const auto rb=(((a&mask)*inverse+(b&mask)*blend)>>8)&mask;
    const auto dayGreen=((((a>>8)&mask)*inverse+((b>>8)&mask)*blend)>>8)&mask;
    return rb|(dayGreen<<8);
}

inline float fastSqrtPos(float x) { return x > 1e-12f ? x * invSqrt(x) : 0.0f; }
inline float fastRecipPos(float x) { return 1.0f / x; }

#if defined(__GNUC__) || defined(__clang__)
using SpaceU32 __attribute__((may_alias)) = std::uint32_t;
#else
using SpaceU32 = std::uint32_t;
#endif

std::uint32_t surfaceLight(const SpaceMaps::Surface& map,Vec normal)
{
    // Octahedral coordinates store a whole sphere without a longitude seam.
    const float scale=fastRecipPos(std::abs(normal.x)+std::abs(normal.y)+std::abs(normal.z));
    float u=normal.x*scale, v=normal.y*scale;
    if (normal.z<0) {
        const float folded=(1.0f-std::abs(v))*signOf(u);
        v=(1.0f-std::abs(u))*signOf(v);
        u=folded;
    }
    const float s=std::clamp((u+1)*mapSize*0.5f-0.5f,0.0f,mapSize-1.0f);
    const float t=std::clamp((v+1)*mapSize*0.5f-0.5f,0.0f,mapSize-1.0f);
    const int x=std::min(static_cast<int>(s),mapSize-2), y=std::min(static_cast<int>(t),mapSize-2);
    const auto* texel=map.data()+y*mapSize+x;
    const auto dx=static_cast<unsigned>((s-x)*256), dy=static_cast<unsigned>((t-y)*256);
    return mixSurface(mixSurface(texel[0],texel[1],dx),
                      mixSurface(texel[mapSize],texel[mapSize+1],dx),dy);
}

void prepareMaps(const Survey& game,SpaceMaps& maps)
{
    std::array<std::uint32_t,worldCount> seeds;
    for (unsigned i=0;i<worldCount;++i) seeds[i]=game.world(i).seed;
    if (maps.ready && maps.seeds==seeds) return;
    const Vec sun=unit(sunOffset);
    for (unsigned i=0;i<worldCount;++i) {
        const auto& colors=worlds[i];
        for (int y=0;y<mapSize;++y) {
            for (int x=0;x<mapSize;++x) {
                const Vec n=mapNormal((x+0.5f)*2/mapSize-1,(y+0.5f)*2/mapSize-1);
                const auto terrain=game.terrain(n,i);
                const float detail=noise(n*31.0f,seeds[i]^0x8f5d1dbbu);
                const float frost=smooth(0.61f,0.93f,std::abs(n.y)+detail*0.13f);
                const float material=i==0 ? 0.26f+terrain.elevation*0.016f+0.15f*detail+0.026f*terrain.grain
                                          : 0.07f+0.76f*terrain.cover+0.21f*frost+0.10f*detail;
                const int tone=static_cast<int>(std::clamp(material,0.0f,1.0f)*255);
                const auto albedo=tone<128 ? mix(colors.basin,colors.plain,tone*2)
                                           : mix(colors.plain,colors.ridge,(tone-128)*2);
                const float day=std::clamp(dot(n,sun),0.0f,1.0f);
                const auto lit=mix(colors.night,albedo,weight(0.055f+0.945f*day));
                // The high byte stores daylight for the view-dependent atmospheric rim.
                maps.surfaces[i][y*mapSize+x]=(static_cast<std::uint32_t>(day*255)<<24) |
                    (static_cast<std::uint32_t>(lit.r)<<16) | (static_cast<std::uint32_t>(lit.g)<<8) | lit.b;
            }
        }
    }

    const auto seed=seeds[0]^0xa9711627u;
    for (int z=0;z<dustSize;++z) {
        for (int y=0;y<dustSize;++y) {
            for (int x=0;x<dustSize;++x) {
                const Vec p=Vec{static_cast<float>(x),static_cast<float>(y),static_cast<float>(z)}
                           *(2.0f/(dustSize-1))-Vec{1,1,1};
                const Vec stretched{p.x*0.81f,(p.y-p.x*0.36f)*1.52f,p.z*1.08f};
                const float mass=noise(p*2.7f,seed);
                const float wisps=noise({p.x*3.9f+p.z*1.9f,p.y*12.8f-p.x*3.6f,p.z*4.0f},seed^0xfe8a45u);
                const float grit=noise(p*15.5f,seed^0x77031bu);
                const float envelope=1.0f-smooth(0.16f,1.03f,dot(stretched,stretched)-0.32f*mass);
                const float curl=p.y-0.34f*p.x+0.34f*mass+wisps*0.16f;
                const float band=1.0f-smooth(0.016f,0.25f,std::abs(curl+0.19f));
                const float fringe=1.0f-smooth(0.03f,0.20f,std::abs(curl-0.22f-p.z*0.18f));
                const float density=envelope*std::clamp(0.06f+0.29f*mass+0.23f*wisps+0.12f*grit
                                                        +0.64f*band+0.38f*fringe,0.0f,1.0f);
                maps.dust[(z*dustSize+y)*dustSize+x]=static_cast<std::uint8_t>(density*255);
            }
        }
    }
    maps.seeds=seeds;
    maps.ready=true;
}

struct Rect {
    int left, top, right, bottom;
    bool empty() const { return left>=right || top>=bottom; }
};

Rect bounds(Vec center,float radius)
{
    if (center.z+radius<=nearPlane) return {};
    if (center.z<=radius+nearPlane) return {0,0,width,height};
    const float denominator=center.z*center.z-radius*radius;
    const auto limits=[&](float axis,float origin,int end) {
        const float tangent=radius*std::sqrt(axis*axis+denominator);
        const float mid=origin+axis*center.z*focal/denominator;
        const float half=tangent*focal/denominator;
        return std::array<int,2>{static_cast<int>(std::clamp(std::floor(mid-half),0.0f,static_cast<float>(end))),
                                 static_cast<int>(std::clamp(std::ceil(mid+half),0.0f,static_cast<float>(end)))};
    };
    const auto x=limits(center.x,width*0.5f,width);
    const auto y=limits(-center.y,height*0.5f,height);
    return {x[0],y[0],x[1],y[1]};
}

Vec rayAt(float x,float y) { return {(x-width*0.5f)*pixelAngle,(height*0.5f-y)*pixelAngle,1}; }

Vec fromView(const Camera& cam,Vec v)
{
    return cam.side*v.x+cam.up*v.y+cam.forward*v.z;
}

int dither(int x,int y)
{
    constexpr int thresholds[]{32,160,224,96};
    return thresholds[(y&1)*2+(x&1)];
}

std::uint16_t composite(std::uint16_t base,Color emission,int alpha,int round=0)
{
    base=__builtin_bswap16(base);
    const int keep=256-alpha;
    const int r=std::min(31,((base>>11)*keep+(emission.r<<5)+round)>>8);
    const int g=std::min(63,(((base>>5)&63)*keep+(emission.g<<6)+round)>>8);
    const int b=std::min(31,((base&31)*keep+(emission.b<<5)+round)>>8);
    return __builtin_bswap16(static_cast<std::uint16_t>((r<<11)|(g<<5)|b));
}

void starfield(const Camera& cam,std::uint16_t* out)
{
    const std::uint16_t bg=pixel(spaceColor);
    if ((reinterpret_cast<std::uintptr_t>(out)&3u)==0) {
        auto* out32=reinterpret_cast<SpaceU32*>(__builtin_assume_aligned(out,4));
        const std::uint32_t bgPair=static_cast<std::uint32_t>(bg)|(static_cast<std::uint32_t>(bg)<<16);
        for (int i=0;i<(width*height)/2;++i) out32[i]=bgPair;
    } else {
        std::fill_n(out,width*height,bg);
    }
    std::uint32_t seed=0xa305c81u;
    const auto sample=[&] {
        seed=seed*1664525u+1013904223u;
        return (seed>>8)*(2.0f/16777216.0f)-1.0f;
    };
    for (int i=0;i<1400;++i) {
        const Vec direction{sample(),sample(),sample()};
        const float length=dot(direction,direction);
        if (length>1 || length<0.005f) continue;
        const Vec view = cam.toView(direction);
        if (view.z <= 0.0001f) continue;
        const float invZ = focal / view.z;
        const int sx = width / 2 + static_cast<int>(std::clamp(view.x * invZ, -5000.0f, 5000.0f));
        const int sy = height / 2 - static_cast<int>(std::clamp(view.y * invZ, -5000.0f, 5000.0f));
        if (static_cast<unsigned>(sx)>=width || static_cast<unsigned>(sy)>=height) continue;
        const unsigned brightness=(seed>>14)&255u;
        const unsigned tint=(seed>>4)&3u;
        constexpr Color tints[]{{166,194,249},{223,235,255},{255,226,175},{218,200,255}};
        const int exposure=brightness>246 ? 242 : 34+static_cast<int>(brightness*brightness/380);
        out[sy*width+sx]=pixel(mix({2,3,9},tints[tint],exposure));
        if (brightness>249 && sx>0 && sx+1<width && sy>0 && sy+1<height) {
            const auto halo=pixel(mix(spaceColor,tints[tint],32));
            out[sy*width+sx-1]=halo;
            out[sy*width+sx+1]=halo;
            out[(sy-1)*width+sx]=halo;
            out[(sy+1)*width+sx]=halo;
        }
    }
}

float densityAt(const SpaceMaps& maps,Vec grid)
{
    const int x=std::clamp(static_cast<int>(grid.x),0,dustSize-2);
    const int y=std::clamp(static_cast<int>(grid.y),0,dustSize-2);
    const int z=std::clamp(static_cast<int>(grid.z),0,dustSize-2);
    const float u=std::clamp(grid.x-x,0.0f,1.0f), v=std::clamp(grid.y-y,0.0f,1.0f);
    const auto* cell=maps.dust.data()+(z*dustSize+y)*dustSize+x;
    const auto plane=[&](const std::uint8_t* p) {
        return lerp(lerp(p[0],p[1],u),lerp(p[dustSize],p[dustSize+1],u),v);
    };
    return lerp(plane(cell),plane(cell+dustSize*dustSize),std::clamp(grid.z-z,0.0f,1.0f))*(1.0f/255);
}

struct Mist {
    int alpha, red, green, blue;

    Mist operator+(Mist b) const { return {alpha+b.alpha,red+b.red,green+b.green,blue+b.blue}; }
    Mist operator-(Mist b) const { return {alpha-b.alpha,red-b.red,green-b.green,blue-b.blue}; }
    Mist operator*(int s) const { return {alpha*s,red*s,green*s,blue*s}; }
};

constexpr Mist clearMist{0,spaceRed*256,spaceGreen*256,spaceBlue*256};

Mist sampleDust(const SpaceMaps& maps,const Camera& cam,Vec viewCenter,Vec fromCenter,
                float radiusTerm,float x,float y)
{
    const Vec viewRay=rayAt(x,y);
    const float square=dot(viewRay,viewRay), projected=dot(viewRay,viewCenter);
    const float disc=projected*projected+radiusTerm*square;
    if (disc<=0) return clearMist;
    const float half=fastSqrtPos(disc);
    const float inverse=fastRecipPos(square);
    const float front=std::max(0.0f,(projected-half)*inverse), back=(projected+half)*inverse;
    if (back<=front) return clearMist;
    constexpr int samples=6;
    constexpr float toGrid=(dustSize-1)/(2*dustRadius);
    constexpr Vec gridCenter{(dustSize-1)*0.5f,(dustSize-1)*0.5f,(dustSize-1)*0.5f};
    const float step=(back-front)/samples;
    const Vec beam=fromView(cam,viewRay);
    Vec position=(fromCenter+beam*(front+step*0.5f))*toGrid+gridCenter;
    const Vec advance=beam*(step*toGrid);
    const float optical=step*(4.0f/dustRadius);
    constexpr Vec heatAxis{0.94f/dustSize,-0.68f/dustSize,0.18f/dustSize};
    float heat=0.21f+dot(position,heatAxis);
    const float heatStep=dot(advance,heatAxis);
    float transmission=1, cool=0, warm=0;
    for (int i=0;i<samples;++i) {
        const float density=densityAt(maps,position);
        const float covered=transmission*std::min(0.75f,optical*density);
        const float tint=std::clamp(heat,0.06f,0.95f);
        const float scatter=covered*(0.29f+0.71f*(1-density));
        warm+=scatter*tint;
        cool+=scatter*(1-tint);
        transmission-=covered;
        position=position+advance;
        heat+=heatStep;
    }
    const int alpha=weight(1-transmission);
    const int keep=256-alpha;
    // Premultiply light over the empty sky in RGB565 channel units with eight fractional bits.
    return {alpha,static_cast<int>((cool*57+warm*182)*32)+spaceRed*keep,
                  static_cast<int>((cool*81+warm*73)*64)+spaceGreen*keep,
                  static_cast<int>((cool*163+warm*121)*32)+spaceBlue*keep};
}

template<int step>
void dustSpan(std::uint16_t* pixels,Mist left,Mist right,int x,int y,int count)
{
    constexpr int scale=step*step;
    const auto background=pixel(spaceColor);
    Mist fog=left*step;
    const Mist advance=right-left;
    for (int i=0;i<count;++i,fog=fog+advance) {
        const int rounding=dither(x+i,y);
        int r=static_cast<unsigned>(fog.red)/scale+rounding;
        int g=static_cast<unsigned>(fog.green)/scale+rounding;
        int b=static_cast<unsigned>(fog.blue)/scale+rounding;
        const auto base=pixels[i];
        if (base!=background) {
            // Stars and planets behind the dust need their own transmitted light.
            const int keep=256-static_cast<unsigned>(fog.alpha)/scale;
            const int rgb=__builtin_bswap16(base);
            r=std::clamp(r+((rgb>>11)-spaceRed)*keep,0,31*256+255);
            g=std::clamp(g+(((rgb>>5)&63)-spaceGreen)*keep,0,63*256+255);
            b=std::clamp(b+((rgb&31)-spaceBlue)*keep,0,31*256+255);
        }
        pixels[i]=__builtin_bswap16(static_cast<std::uint16_t>(((r>>8)<<11)|((g>>8)<<5)|(b>>8)));
    }
}

template<int step>
void renderDust(const Camera& cam,const SpaceMaps& maps,Vec center,Vec offset,float radiusTerm,
                Rect box,std::uint16_t* out,int stripY0,int stripY1)
{
    static_assert(bandHeight % step == 0, "dust tile height must divide strip height");
    const int firstY=std::max(box.top/step*step,stripY0);
    const int endY=std::min(box.bottom,stripY1);
    if (firstY>=endY) return;
    constexpr int columns=(width+step-1)/step;
    std::array<Mist,columns+1> rows[2];
    const int firstX=box.left/step, endX=(box.right+step-1)/step;
    const auto sampleRow=[&](auto& row,int y) {
        for (int col=firstX;col<=endX;++col)
            row[col]=sampleDust(maps,cam,center,offset,radiusTerm,col*step,y);
    };
    int near=0, far=1;
    sampleRow(rows[near],firstY);
    for (int y=firstY;y<endY;y+=step) {
        sampleRow(rows[far],y+step);
        for (int col=firstX;col<endX;++col) {
            const auto a=rows[near][col], b=rows[near][col+1], c=rows[far][col], d=rows[far][col+1];
            if (!(a.alpha|b.alpha|c.alpha|d.alpha)) continue;
            const int x=col*step, count=std::min(step,width-x);
            Mist left=a*step, right=b*step;
            for (int iy=y;iy<std::min(y+step,stripY1);++iy) {
                dustSpan<step>(out+iy*width+x,left,right,x,iy,count);
                left=left+(c-a);
                right=right+(d-b);
            }
        }
        std::swap(near,far);
    }
}

void nebula(const Survey& game,const Camera& cam,const SpaceMaps& maps,std::uint16_t* out,int stripY0,int stripY1)
{
    const Vec offset=cam.position-game.dust();
    const Vec center=cam.toView(offset*(-1));
    const auto box=bounds(center,dustRadius);
    if (box.empty() || box.bottom<=stripY0 || box.top>=stripY1) return;
    const float distanceSquared=dot(offset,offset);
    const float radiusTerm=dustRadius*dustRadius-distanceSquared;
    // Keep more samples across a small silhouette and spend fewer rays on wide, diffuse fog.
    if (distanceSquared<dustRadius*dustRadius) renderDust<16>(cam,maps,center,offset,radiusTerm,box,out,stripY0,stripY1);
    else if (distanceSquared<900.0f*900.0f) renderDust<8>(cam,maps,center,offset,radiusTerm,box,out,stripY0,stripY1);
    else renderDust<4>(cam,maps,center,offset,radiusTerm,box,out,stripY0,stripY1);
}

void stellarDisc(const Camera& cam,unsigned index,Vec position,std::uint16_t* out,int stripY0,int stripY1)
{
    const auto point=cam.project(position);
    if (point.depth<=0) return;
    const float distance=magnitude(position-cam.position);
    const int core=std::clamp(static_cast<int>(focal*(index==0?27.0f:20.0f)/std::max(nearPlane,distance)),3,42);
    const int extent=std::min(108,core*3+14);
    const int y0 = std::max(stripY0, point.y - extent);
    const int y1 = std::min(stripY1, point.y + extent + 1);
    if (y0 >= y1) return;
    const Color hot=index==0?Color{255,252,224}:Color{255,224,183};
    const Color edge=index==0?Color{253,180,86}:Color{251,113,85};
    const Color glow=index==0?Color{170,82,30}:Color{147,43,57};
    const int coreSq = core * core;
    const int extentSq = extent * extent;
    const float invCoreSq = 1.0f / static_cast<float>(coreSq);
    const float invExtentSq = 1.0f / static_cast<float>(extentSq);
    const float coreSqScaled = 0.85f * static_cast<float>(coreSq);
    for (int y = y0; y < y1; ++y) {
        const int dy = y - point.y;
        const int dySq = dy * dy;
        const int remSq = extentSq - dySq;
        if (remSq <= 0) continue;
        const int spanX = static_cast<int>(std::sqrt(static_cast<float>(remSq - 1)));
        const int x0 = std::max(0, point.x - spanX);
        const int x1 = std::min(width, point.x + spanX + 1);
        const float dyStreak = (1.0f - smooth(0.0f, 3.5f, static_cast<float>(std::abs(dy)))) * 0.12f;
        auto* row = out + y * width;
        for (int x = x0; x < x1; ++x) {
            const int dx = x - point.x;
            const int square = dx * dx + dySq;
            if (square >= extentSq) continue;
            auto& p = row[x];
            if (square <= coreSq) {
                const float radiusSquared = static_cast<float>(square) * invCoreSq;
                const float grain = core >= 11 ? 0.087f * noise({dx * 0.19f, dy * 0.19f, 0}, 0xb45d2du + index) : 0.0f;
                p = pixel(mix(hot, edge, weight(radiusSquared * (0.28f + 0.52f * radiusSquared) + grain)));
            } else {
                const float tail = 1.0f - static_cast<float>(square) * invExtentSq;
                const float halo = tail * tail * (0.08f + coreSqScaled * fastRecipPos(static_cast<float>(square)));
                const float streak = tail * dyStreak;
                const int w = weight(halo + streak);
                if (w > 0) {
                    const int round = dither(x, y);
                    const int base = __builtin_bswap16(p);
                    const int er = (glow.r * w) >> 8;
                    const int eg = (glow.g * w) >> 8;
                    const int eb = (glow.b * w) >> 8;
                    const int r = std::min(31, ((base >> 11) * 256 + (er << 5) + round) >> 8);
                    const int g = std::min(63, (((base >> 5) & 63) * 256 + (eg << 6) + round) >> 8);
                    const int b = std::min(31, ((base & 31) * 256 + (eb << 5) + round) >> 8);
                    p = __builtin_bswap16(static_cast<std::uint16_t>((r << 11) | (g << 5) | b));
                }
            }
        }
    }
}

void planet(const Camera& cam,const World& world,unsigned index,const SpaceMaps::Surface& map,std::uint16_t* out,
            int stripY0,int stripY1)
{
    const Vec center=cam.toView(world.center-cam.position);
    const float atmosphereRadius=world.radius*(index==0?1.029f:1.020f);
    const auto box=bounds(center,atmosphereRadius);
    if (box.empty() || box.bottom<=stripY0 || box.top>=stripY1) return;
    const float distanceSquared=dot(center,center);
    const float globe=world.radius*world.radius-distanceSquared;
    const float shell=atmosphereRadius*atmosphereRadius-distanceSquared;
    const float dist=std::sqrt(distanceSquared);
    const float edgeMargin2=3.8f*dist*world.radius*(1.0f/focal);
    const float edgeMargin4=5.5f*dist*world.radius*(1.0f/focal);
    const float inverseRadius=1.0f/world.radius;
    const auto& colors=worlds[index];
    const Vec sun=cam.toView(unit(sunOffset));
    const auto surface=[&](Vec ray,float projected,float square,float body,float air) {
        const float hit=fastSqrtPos(body);
        const Vec normal=(ray*((projected-hit)*fastRecipPos(square))-center)*inverseRadius;
        const auto texel=surfaceLight(map,fromView(cam,normal));
        const Color lit{static_cast<int>((texel>>16)&255),static_cast<int>((texel>>8)&255),
                        static_cast<int>(texel&255)};
        const float day=(texel>>24)*(1.0f/255);
        const float limb=(fastSqrtPos(air)-hit)*inverseRadius;
        return mix(lit,colors.air,weight(limb*(0.25f+2.6f*day)));
    };
    const auto sample=[&](int x,int y) {
        const Vec ray=rayAt(x+0.5f,y+0.5f);
        const float q=dot(ray,ray), d=dot(ray,center);
        const float body=d*d+globe*q, air=d*d+shell*q;
        if (air<=0 || d<=0) return;
        auto& pixelOut=out[y*width+x];
        if (body>=0) {
            pixelOut=pixel(surface(ray,d,q,body,air));
        } else {
            const Vec tangent=ray*(d*fastRecipPos(q))-center;
            const float day=std::clamp(0.35f+dot(tangent,sun)*inverseRadius,0.08f,1.0f);
            const int glare=weight(fastSqrtPos(air)*inverseRadius*1.85f*day);
            pixelOut=composite(pixelOut,mix({0,0,0},colors.air,glare),glare/4);
        }
    };
    const auto drawCell=[&](int x,int y,int endX,int endY) {
        if (y>=stripY1 || std::min(y+2,endY)<=stripY0) return;
        const Vec ray=rayAt(x+1.0f,y+1.0f);
        const float q=dot(ray,ray), d=dot(ray,center);
        const float body=d*d+globe*q, air=d*d+shell*q;
        if (air<-edgeMargin2 || d<=0) return;
        if (body>edgeMargin2 && x+1<endX && y+1<endY) {
            const auto color=pixel(surface(ray,d,q,body,air));
            if (y>=stripY0 && y<stripY1) out[y*width+x]=out[y*width+x+1]=color;
            if (y+1>=stripY0 && y+1<stripY1) out[(y+1)*width+x]=out[(y+1)*width+x+1]=color;
        } else {
            const int iy0=std::max(y,stripY0);
            const int iy1=std::min(std::min(y+2,endY),stripY1);
            for (int iy=iy0;iy<iy1;++iy)
                for (int ix=x;ix<std::min(x+2,endX);++ix) sample(ix,iy);
        }
    };
    if (box.right-box.left>=160 && box.bottom-box.top>=120) {
        // Reuse the shaded corners of neighboring blocks on large disks.
        constexpr int step=4;
        const int yStart=box.top+(stripY0>box.top ? ((stripY0-box.top)/step)*step : 0);
        const int yEnd=std::min(box.bottom,stripY1);
        if (yStart>=yEnd) return;
        struct PatchCorner { Color color; bool inside; };
        std::array<PatchCorner,width/step+2> rows[2];
        const int columns=(box.right-box.left+step-1)/step;
        const auto row=[&](auto& samples,int y) {
            for (int i=0;i<=columns;++i) {
                const Vec ray=rayAt(box.left+i*step,y);
                const float q=dot(ray,ray), d=dot(ray,center);
                const float body=d*d+globe*q;
                const bool inside=d>0 && body>edgeMargin4;
                samples[i]={inside?surface(ray,d,q,body,d*d+shell*q):Color{},inside};
            }
        };
        int near=0, far=1;
        row(rows[near],yStart);
        for (int y=yStart;y<yEnd;y+=step) {
            row(rows[far],y+step);
            for (int i=0;i<columns;++i) {
                const int x=box.left+i*step;
                const auto a=rows[near][i], b=rows[near][i+1], c=rows[far][i], d=rows[far][i+1];
                const int endX=std::min(step,box.right-x), endY=std::min(step,box.bottom-y);
                if (a.inside && b.inside && c.inside && d.inside) {
                    const int dy0=std::max(0,stripY0-y);
                    const int dy1=std::min(endY,stripY1-y);
                    for (int dy=dy0;dy<dy1;++dy) {
                        const Color left=mix(a.color,c.color,32+dy*64);
                        const Color right=mix(b.color,d.color,32+dy*64);
                        auto* span=out+(y+dy)*width+x;
                        const int dr=right.r-left.r, dg=right.g-left.g, db=right.b-left.b;
                        int r=left.r*8+dr, g=left.g*8+dg, b=left.b*8+db;
                        for (int dx=0;dx<endX;++dx,r+=2*dr,g+=2*dg,b+=2*db) {
                            span[dx]=__builtin_bswap16(static_cast<std::uint16_t>(((r>>6)<<11)|((g>>5)<<5)|(b>>6)));
                        }
                    }
                } else {
                    const Vec ray=rayAt(x+2.0f,y+2.0f);
                    const float along=dot(ray,center);
                    if (along*along+shell*dot(ray,ray)<-edgeMargin4*2 || along<=0) continue;
                    for (int dy=0;dy<endY;dy+=2)
                        for (int dx=0;dx<endX;dx+=2) drawCell(x+dx,y+dy,x+endX,y+endY);
                }
            }
            std::swap(near,far);
        }
        return;
    }
    // Shade the bulk of the disk in 2×2 blocks and resolve the limb per pixel.
    const int yStart=box.top+(stripY0>box.top ? ((stripY0-box.top)/2)*2 : 0);
    const int yEnd=std::min(box.bottom,stripY1);
    for (int y=yStart;y<yEnd;y+=2)
        for (int x=box.left;x<box.right;x+=2) drawCell(x,y,box.right,box.bottom);
}

struct SpaceBody {
    Vec position;
    float distSq;
    unsigned world;
    bool star;
};

struct SpaceJob {
    const Survey* game;
    const Camera* cam;
    const SpaceMaps* maps;
    std::uint16_t* out;
    std::array<SpaceBody,worldCount*2> bodies;
    float dustDistance;
};

void renderSpaceRange(const SpaceJob& job,int stripY0,int stripY1)
{
    bool drewDust=false;
    for (const auto& body : job.bodies) {
        if (!drewDust && job.dustDistance>=body.distSq) {
            nebula(*job.game,*job.cam,*job.maps,job.out,stripY0,stripY1);
            drewDust=true;
        }
        if (body.star) stellarDisc(*job.cam,body.world,body.position,job.out,stripY0,stripY1);
        else planet(*job.cam,job.game->world(body.world),body.world,job.maps->surfaces[body.world],job.out,
                    stripY0,stripY1);
    }
    if (!drewDust) nebula(*job.game,*job.cam,*job.maps,job.out,stripY0,stripY1);
}
}

void drawSpace(const Survey& game,const Camera& cam,SpaceMaps& maps,std::uint16_t* out,ParallelExecutor parallel)
{
    prepareMaps(game,maps);
    starfield(cam,out);
    SpaceJob job{&game,&cam,&maps,out,{},0.0f};
    const auto distSq=[&](Vec position) {
        const Vec delta=position-cam.position;
        return dot(delta,delta);
    };
    for (unsigned i=0;i<worldCount;++i) {
        const Vec planetPos=game.world(i).center;
        const Vec starPos=planetPos+sunOffset;
        job.bodies[i*2]={planetPos,distSq(planetPos),i,false};
        job.bodies[i*2+1]={starPos,distSq(starPos),i,true};
    }
    std::sort(job.bodies.begin(),job.bodies.end(),[](const SpaceBody& a,const SpaceBody& b) {
        return a.distSq>b.distSq;
    });
    job.dustDistance=distSq(game.dust());
    if (!parallel.run) {
        renderSpaceRange(job,0,height);
        return;
    }
    parallel.dispatch(bandCount,[](void* raw,int strip,int) {
        const int y0=strip*bandHeight;
        renderSpaceRange(*static_cast<const SpaceJob*>(raw),y0,y0+bandHeight);
    },&job);
}
}
