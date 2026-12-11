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

void orbit(const Survey& game, std::uint16_t* out, const Palette& p)
{
    std::fill_n(out, width * height, pixel(p.space));
    std::uint32_t seed = 0xa305c81u;
    for (int i = 0; i < 160; ++i) {
        seed = seed * 1664525u + 1013904223u;
        const int x = (seed >> 8) % width, y = (seed >> 18) % height;
        mark(out, x, y, pixel(i % 7 == 0 ? Color{183,205,232} : Color{85,91,112}));
    }
    const int radius = game.phase() == Phase::orbit ? static_cast<int>(52+42*game.approach()) :
                       static_cast<int>(94 + (1 - std::abs(game.transit() * 2 - 1)) * 126);
    const int centerX = 203, centerY = 155;
    for (int y = std::max(0, centerY-radius); y < std::min(height,centerY+radius); ++y) {
        const int dy = y - centerY;
        const int span = static_cast<int>(std::sqrt(static_cast<float>(radius*radius-dy*dy)));
        const int drift = static_cast<int>(std::fmod(game.time()*7, 256.0f));
        for (int x = std::max(0,centerX-span); x < std::min(width,centerX+span); ++x) {
            const int nx = (x-centerX)*256/radius;
            const int lit = std::clamp(156-nx, 27, 256);
            const unsigned tile = static_cast<unsigned>((x+drift)/13 + y/11*37);
            const unsigned noise = (tile ^ (tile >> 3)) * 2654435761u;
            const int relief = static_cast<int>((noise >> 27) & 31) * 3;
            const int stratum = ((y + ((nx * nx) >> 11)) % 19) * 4;
            const auto base = mix(p.ground,p.high,72 + relief + stratum);
            const int limb = std::min(centerX+span-x,x-centerX+span);
            out[y*width+x] = pixel(limb < 2 && nx < 110 ? p.rim : mix(p.space,base,lit));
        }
    }
}

void drawAnimal(std::uint16_t* out, int x, int y, int size, bool ice, bool beat, std::uint16_t color)
{
    if (ice) {
        line(out, x-size, y, 2*size, -size/2, color);
        for (int leg = -1; leg <= 1; ++leg) {
            line(out,x+leg*size/2,y,leg*size/3+(beat ? 2 : -2),size,color);
        }
    } else {
        line(out,x,y,-size,beat ? -size/2 : size/3,color);
        line(out,x,y,size,beat ? -size/2 : size/3,color);
    }
}
}

void View::prepare(unsigned world)
{
    if (prepared_ == world) return;
    prepared_ = world;
    for (int j = 0; j < gridSize; ++j) {
        for (int i = 0; i < gridSize; ++i) {
            const float x = (i - 64) * 4.0f, z = (j - 32) * 4.0f;
            const float valley = 12 * std::sin(z * 0.028f);
            const float rim = std::clamp((std::abs(x-valley)-26)/38, 0.0f, 1.0f);
            const float rock = world == 0
                ? rim * (23 + 15 * std::sin(x*0.11f + z*0.03f))
                : rim * (16 + 11 * std::sin(x*0.05f - z*0.09f));
            terrain_[j*gridSize+i] = static_cast<std::int8_t>(rock +
                3 * std::sin(z*0.085f + x*0.018f) + 2 * std::cos(x*0.073f-z*0.073f));
        }
    }
}

float View::elevation(float x, float z) const
{
    const float gx = std::clamp(x*0.25f + 64, 0.0f, 126.99f);
    const float gz = std::clamp(z*0.25f + 32, 0.0f, 126.99f);
    const int i = static_cast<int>(gx), j = static_cast<int>(gz);
    const float fx = gx-i, fz = gz-j;
    const auto* row = terrain_.data() + j*gridSize + i;
    const float near = row[0] + (row[1]-row[0])*fx;
    const float far = row[gridSize] + (row[gridSize+1]-row[gridSize])*fx;
    return near + (far-near)*fz;
}

void View::draw(const Survey& game, std::uint16_t* out)
{
    const auto& p = palettes[game.planet()];
    const bool entry = game.phase() == Phase::entry;
    const bool ascent = game.phase() == Phase::ascent;
    const float t = game.transit();
    if ((entry || ascent) && t >= 0.37f && t <= 0.63f) {
        for (int y = 0; y < height; ++y) {
            const int band = (y*3 + static_cast<int>(game.time()*110)) & 63;
            std::fill_n(out+y*width, width, pixel(mix(p.fog,p.high,120+band)));
        }
        return;
    }
    if (game.phase() == Phase::orbit || (entry && t < 0.37f) || (ascent && t > 0.63f)) {
        orbit(game,out,p);
        return;
    }

    prepare(game.planet());
    constexpr float focal = 210;
    constexpr int horizon = 131;
    const bool grounded = game.phase() == Phase::landed || ascent;
    const float eye = elevation(game.x(),game.z()) + (grounded ? 6.0f : 21.0f);
    for (int y = 0; y < height; ++y) {
        std::fill_n(out+y*width,width,pixel(mix(p.sky,p.fog,std::min(y*2,256))));
    }
    const float sn = std::sin(game.heading()), cs = std::cos(game.heading());
    for (int col = 0; col < width; col += 3) {
        const float side = (col - width/2)/focal;
        const float dx = sn + cs*side, dz = cs - sn*side;
        int bottom = height;
        for (float d = 4; d < 255 && bottom > 0; d += 2.5f + d*0.065f) {
            const float wx = game.x()+dx*d, wz = game.z()+dz*d;
            const float h = elevation(wx,wz);
            const int top = std::clamp(static_cast<int>(horizon+(eye-h)*focal/d), 0, height);
            if (top >= bottom) continue;
            const int shade = std::clamp(104+static_cast<int>(h*4 + (elevation(wx+3,wz+1)-h)*13), 0,256);
            const auto color = pixel(mix(mix(p.ground,p.high,shade),p.fog,std::min(static_cast<int>(d),232)));
            for (int y = top; y < bottom; ++y) {
                std::fill_n(out+y*width+col,3,color);
            }
            bottom = top;
        }
    }

    const auto project = [&](float x, float z, float above, auto draw) {
        const float dx = x-game.x(), dz = z-game.z();
        const float depth = dx*sn+dz*cs;
        if (depth <= 4 || depth >= 255) return;
        const float ratio = focal/depth;
        const float h = elevation(x,z)+above;
        const int sx = width/2 + static_cast<int>((dx*cs-dz*sn)*ratio);
        const int sy = horizon + static_cast<int>((eye-h)*ratio);
        if (sx < -30 || sx >= width+30 || sy < -30 || sy >= height+30) return;
        for (float f : {0.25f,0.5f,0.75f}) {
            if (elevation(game.x()+dx*f,game.z()+dz*f) > eye+(h-eye)*f+0.5f) return;
        }
        draw(sx,sy,std::clamp(static_cast<int>(ratio*2.2f),2,20));
    };
    const auto& w = game.world();
    const bool active = game.habitatActive();
    const bool ice = game.planet() == 1;
    const auto plant = pixel(p.colony), animal = pixel(p.fauna);
    for (int i = 0; i < 11; ++i) {
        project(w.siteX+(i%4-2)*5.0f, w.siteZ+(i/4)*5.0f, 1.5f, [&](int x,int y,int size) {
            line(out,x,y,0,-size,plant);
            const int spread = active || ice ? size/2 : size/5;
            line(out,x,y-size,-spread,ice ? 0 : -size/2,plant);
            line(out,x,y-size,spread,ice ? 0 : -size/2,plant);
            if (ice) line(out,x-size/2,y, size,0,plant);
        });
    }
    if (ice && active) {
        for (int plume = 0; plume < 3; ++plume) {
            project(w.siteX + plume*5.0f, w.siteZ+8, 3.5f, [&](int x,int y,int size) {
                const int drift = static_cast<int>(std::sin(game.time()*1.6f+plume)*size);
                for (int row=0; row<3; ++row) {
                    line(out,x+row*drift/3,y-row*size/2, size+row*2,0,pixel(mix(p.fog,p.high,70)));
                }
            });
        }
    }
    for (int i = 0; i < 9; ++i) {
        const float phase = std::fmod(game.time(),14.0f);
        const float cycle = active ? std::clamp((phase-4.0f)*0.19f-i*0.046f,0.0f,1.0f) : 0.0f;
        const float z = w.siteZ - (1.0f-cycle)*(ice ? 14.0f : 70.0f) + 4;
        const float x = w.siteX + (i%3-1)*5 + (i/3-1)*3 + (1.0f-cycle)*(ice ? 9.0f : -27.0f);
        project(x,z,ice ? 1.0f : (active ? 8.0f : 3.0f),[&](int sx,int sy,int size) {
            drawAnimal(out,sx,sy,size,ice,static_cast<int>(game.time()*5+i)%2==0,animal);
        });
    }
}
}
