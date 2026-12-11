#include "survey.h"
#include <algorithm>
#include <cmath>

namespace far_daylight {
namespace {
constexpr Vec north{0,0,1};
constexpr Vec vertical{0,1,0};
constexpr float hover = 1.5f;
constexpr float walkHeight = 1.7f;
constexpr float departureSpeed = 3.0f;

float random(std::uint32_t& seed)
{
    seed = seed*1664525u+1013904223u;
    return (seed >> 8)*(1.0f/16777216.0f);
}

float wave(float angle)
{
    const float x = angle - std::floor(angle);
    return 1 - 16*(x-0.5f)*(x-0.5f)*std::abs(x-0.5f);
}

Vec tangent(Vec v, Vec up)
{
    return unit(v-up*dot(v,up),unit(cross({1,0,0},up),north));
}

Vec approach(Vec value, Vec target, float distance)
{
    const Vec delta = target-value;
    const float length = magnitude(delta);
    return length <= distance ? target : value+delta*(distance/length);
}
}

float dot(Vec a, Vec b) { return a.x*b.x+a.y*b.y+a.z*b.z; }
Vec cross(Vec a, Vec b) { return {a.y*b.z-a.z*b.y,a.z*b.x-a.x*b.z,a.x*b.y-a.y*b.x}; }
float magnitude(Vec v) { return std::sqrt(dot(v,v)); }

Vec unit(Vec v, Vec fallback)
{
    const auto length = magnitude(v);
    return length > 0.0001f ? v*(1.0f/length) : fallback;
}

Survey::Survey(std::uint8_t discoveries, std::uint32_t seed)
    : discoveries_(discoveries & 0x3f)
{
    worlds_[0] = {"Copper Canyon","Amber Sun","Amber fans / sailwings","Sailwings feeding",
                  {0,0,0},{},{},340,seed,0,0};
    const float distance = 2000+random(seed)*380;
    const float side = 230+random(seed)*240;
    worlds_[1] = {"Glacier Basin","Ember Dwarf","Rim colonies / tripod grazers","Grazers at the vent",
                  {side,50,distance},{},{},300,seed,0,0};
    for (unsigned i=0;i<worldCount;++i) {
        auto& w = worlds_[i];
        w.radius += random(seed)*45;
        w.wave = 2.0f+random(seed)*4.0f;
        w.phase = random(seed);
        w.habitatNormal = unit({(random(seed)-0.5f)*0.52f,1,(random(seed)-0.5f)*0.30f});
        w.site = surface(w.habitatNormal,i);
    }
    dust_ = worlds_[1].center*0.52f + Vec{-90,210,0};
    const auto& start = worlds_[0];
    ship_ = start.site+vertical*125+Vec{0,0,-170};
    forward_ = unit(start.site-ship_);
    shipForward_ = forward_;
}

Vec Survey::radial(Vec p, unsigned world) const { return unit(p-worlds_[world].center); }

float Survey::relief(Vec n, unsigned index) const
{
    const auto& w = worlds_[index];
    const float broad = wave(n.x*w.wave+n.z*3.9f+w.phase);
    const float ridge = wave(n.y*6.1f-n.z*8+n.x*3.8f+w.phase);
    const float grain = wave(n.x*25+n.z*19-n.y*14+w.phase);
    // Broad landforms plus short surface ripples. Collision and rendering share the function.
    const float profile = (broad*0.7f+ridge*0.3f)*(index==0 ? 22.0f : 16.0f)+grain*0.55f;
    const float basin=std::clamp((1-dot(n,w.habitatNormal))*140.0f,0.0f,1.0f);
    return profile*basin;
}

Vec Survey::surface(Vec n, unsigned i) const
{
    n=unit(n);
    return worlds_[i].center+n*(worlds_[i].radius+relief(n,i));
}

float Survey::landingGrade(Vec normal,unsigned index) const
{
    const Vec center=surface(normal,index);
    const Vec east=tangent({1,0,0},normal);
    const Vec north=cross(normal,east);
    const auto rise=[&](Vec d) {
        return std::abs(dot(surface(center-worlds_[index].center+d*3.0f,index)-center,normal));
    };
    return std::max({rise(east),rise(east*(-1)),rise(north),rise(north*(-1))})/3.0f;
}

float Survey::clearance(Vec p, unsigned i) const
{
    return magnitude(p-worlds_[i].center)-worlds_[i].radius-relief(radial(p,i),i);
}

Vec Survey::up() const
{
    const Vec local = radial(position(),planet_);
    const float blend = std::clamp((altitude()-atmosphere)/160.0f,0.0f,1.0f);
    // Keep a horizon near the planet. Deep space uses a stable flight frame.
    // Use an intermediate axis near the antipode to avoid a zero-length interpolation.
    if (local.y < -0.95f && blend > 0) {
        const Vec middle = unit(cross(local,{1,0,0}),north);
        return blend < 0.5f ? unit(local*(1-2*blend)+middle*(2*blend))
                            : unit(middle*(2-2*blend)+vertical*(2*blend-1));
    }
    return unit(local*(1-blend)+vertical*blend);
}

bool Survey::inCloud() const { return magnitude(ship_-dust_) < 260; }
bool Survey::canBoard() const { return mode_ == Mode::walking && magnitude(walker_-ship_) < 9; }
bool Survey::nearHabitat() const { return magnitude(position()-world().site) < 38; }
bool Survey::habitatActive() const { return std::fmod(time_+world().phase*14,14.0f) >= 4; }

void Survey::orient(Controls c, float dt)
{
    const Vec axis = up();
    const Vec level = tangent(forward_,axis);
    const float yaw = std::clamp(c.turn,-1.0f,1.0f)*1.7f*dt;
    const Vec horizontal = level*std::cos(yaw)+cross(axis,level)*std::sin(yaw);
    const float oldPitch = std::asin(std::clamp(dot(axis,forward_),-1.0f,1.0f));
    const float pitch = std::clamp(oldPitch+std::clamp(c.pitch,-1.0f,1.0f)*1.16f*dt,-1.2f,1.2f);
    forward_ = unit(horizontal*std::cos(pitch)+axis*std::sin(pitch));
}

void Survey::fly(Controls c,float dt)
{
    const float height = altitude();
    const Vec local = radial(ship_,planet_);
    const float climb = dot(local,forward_);
    if (mode_ == Mode::parked) {
        if (!c.move || climb < 0.25f) return;
        mode_ = Mode::flying;
        velocity_ = local*departureSpeed;
    }
    if (height < atmosphere) cruise_ = false;
    const float cruiseSpeed = cruise_ ? 210.0f : 55.0f;
    const float nearSpeed = climb < -0.20f ? 5.0f : 24.0f;
    const float cap = nearSpeed+(cruiseSpeed-nearSpeed)*std::clamp((height-9.0f)/140.0f,0.0f,1.0f);
    velocity_ = approach(velocity_,forward_*(c.move ? cap : 0),dt*(cruise_ ? 94.0f : 34.0f));
    const Vec next = ship_+velocity_*dt;
    unsigned closest = 0;
    for (unsigned i=1;i<worldCount;++i) {
        if (clearance(next,i) < clearance(next,closest)) closest = i;
    }
    planet_ = closest;
    const Vec upNext = radial(next,planet_);
    if (clearance(next,planet_) <= hover && dot(velocity_,upNext) <= 0) {
        ship_ = surface(upNext,planet_)+upNext*hover;
        const float grade=landingGrade(upNext,planet_);
        if (speed() <= 7.0f && grade < 0.70f) {
            mode_ = Mode::parked;
            shipForward_ = tangent(forward_,upNext);
            record(1);
            message_ = "Touchdown";
        } else {
            message_ = grade >= 0.70f ? "Steep ground / climb out" : "Too fast / pitch up or brake";
        }
        velocity_ = {};
    } else {
        ship_ = next;
    }
}

void Survey::step(float seconds, Controls c)
{
    const float dt = std::clamp(seconds,0.0f,0.10f);
    time_ += dt;
    orient(c,dt);
    if (mode_ == Mode::walking) {
        if (c.move) {
            walkDistance_ += dt*5.4f;
            const Vec up = radial(walker_,planet_);
            const Vec next = walker_+tangent(forward_,up)*(dt*5.4f);
            const Vec n = radial(next,planet_);
            walker_ = surface(n,planet_)+n*walkHeight;
        }
    } else {
        fly(c,dt);
    }
}

bool Survey::restore(Parking parked)
{
    const auto& p = parked.position;
    const float orientation = magnitude(parked.forward);
    if (parked.world >= worldCount || !std::isfinite(p.x) || !std::isfinite(p.y) ||
        !std::isfinite(p.z) || !(orientation > 0.9f && orientation < 1.1f) ||
        std::abs(clearance(p,parked.world)-hover) > 0.1f) return false;
    planet_ = parked.world;
    ship_ = p;
    forward_ = shipForward_ = tangent(parked.forward,radial(ship_,planet_));
    mode_ = Mode::parked;
    velocity_ = {};
    cruise_ = false;
    return true;
}

void Survey::record(unsigned flag) { discoveries_ |= flag << (planet_*3); }

void Survey::action(bool right)
{
    if (right) {
        switch (mode_) {
        case Mode::flying:
            if (altitude() > atmosphere) cruise_ = !cruise_;
            break;
        case Mode::parked: {
            const Vec n = radial(ship_,planet_);
            const Vec exit = ship_+cross(n,shipForward_)*4.0f;
            const Vec radialExit = radial(exit,planet_);
            walker_ = surface(radialExit,planet_)+radialExit*walkHeight;
            forward_ = shipForward_;
            mode_ = Mode::walking;
            break;
        }
        case Mode::walking:
            if (canBoard()) {
                mode_ = Mode::parked;
                forward_ = shipForward_;
            }
            break;
        }
    } else if (mode_ != Mode::flying && nearHabitat()) {
        record(habitatActive() ? 6 : 2);
        message_ = habitatActive() ? world().behavior : "Species logged / watch for activity";
    }
}
}
