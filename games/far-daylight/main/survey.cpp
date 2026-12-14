#include "survey.h"
#include <algorithm>
#include <cmath>

namespace far_daylight {
namespace {
constexpr Vec north{0,0,1};
constexpr Vec vertical{0,1,0};

float random(std::uint32_t& seed)
{
    seed = seed*1664525u+1013904223u;
    return (seed >> 8)*(1.0f/16777216.0f);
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
                  {0,0,0},{},{},340,seed,0,{},0,{},0};
    const float distance = 2000+random(seed)*380;
    const float side = 230+random(seed)*240;
    worlds_[1] = {"Glacier Basin","Ember Dwarf","Rim colonies / tripod grazers","Grazers at the vent",
                  {side,50,distance},{},{},300,seed,0,{},0,{},0};
    for (unsigned i=0;i<worldCount;++i) {
        auto& w = worlds_[i];
        w.radius += random(seed)*45;
        const float bearing = (random(seed)-0.5f)*1.8f;
        w.phase = random(seed);
        w.habitatNormal = unit({(random(seed)-0.5f)*0.52f,1,(random(seed)-0.5f)*0.30f});
        prepareTerrain(i,bearing);
    }
    dust_ = worlds_[1].center*0.52f + Vec{-90,210,0};
    const auto& start = worlds_[0];
    position_ = start.site+vertical*125+Vec{0,0,-170};
    forward_ = unit(start.site-position_);
    cameraUp_ = referenceUp();
}

Vec Survey::radial(Vec p, unsigned world) const { return unit(p-worlds_[world].center); }

Vec Survey::surface(Vec n, unsigned i) const
{
    n=unit(n);
    return worlds_[i].center+n*(worlds_[i].radius+terrain(n,i).elevation);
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
    const Vec radialOffset=p-worlds_[i].center;
    const float radius=magnitude(radialOffset);
    const Vec normal=radius>0.0001f ? radialOffset*(1.0f/radius) : vertical;
    return radius-worlds_[i].radius-terrain(normal,i).elevation;
}

Vec Survey::referenceUp() const
{
    const Vec local = radial(position(),planet_);
    const float blend = std::clamp((altitude()-atmosphere)/160.0f,0.0f,1.0f);
    // Keep a horizon near the planet. Deep space uses a stable flight frame.
    if (blend==0) return local;
    if (blend==1) return vertical;
    // Rotate toward space up along the current meridian through the atmosphere.
    const Vec toward=vertical-local*local.y;
    const float angle=std::atan2(magnitude(toward),local.y)*blend;
    return unit(local*std::cos(angle)+unit(toward,north)*std::sin(angle));
}

void Survey::updateCameraUp(float dt)
{
    const Vec target=referenceUp();
    // At a pole, the meridian can change sides abruptly. Keep the camera rotation continuous.
    const float turn=2.0f*dt;
    const float cosine=std::cos(turn);
    if (dot(cameraUp_,target)>=cosine) {
        cameraUp_=target;
    } else {
        cameraUp_=unit(cameraUp_*cosine+tangent(target,cameraUp_)*std::sin(turn));
    }
}

bool Survey::inCloud() const { return magnitude(position_-dust_) < 260; }

unsigned Survey::nearestCommunity() const
{
    const auto& w = worlds_[planet_];
    unsigned best = 0;
    float bestSq = dot(position_ - w.communities[0].site, position_ - w.communities[0].site);
    for (unsigned c = 1; c < w.communityCount; ++c) {
        const Vec delta = position_ - w.communities[c].site;
        const float d2 = dot(delta, delta);
        if (d2 < bestSq) {
            bestSq = d2;
            best = c;
        }
    }
    return best;
}

float Survey::communityPhase(unsigned world, unsigned index) const
{
    const auto& comm = worlds_[world].communities[index];
    const float period = comm.traits.cyclePeriod;
    const float cycle = std::fmod(time_ + comm.phase * period, period);
    return (cycle < 0.0f ? cycle + period : cycle) / period;
}

bool Survey::communityActive(unsigned world, unsigned index) const
{
    const float u = communityPhase(world, index);
    return u >= 0.35f && u < 0.85f;
}

float Survey::communityDisturbance(unsigned world, unsigned index) const
{
    return disturbance_[world][index];
}

bool Survey::nearHabitat() const
{
    const auto& comm = worlds_[planet_].communities[nearestCommunity()];
    return magnitude(position_ - comm.site) < 38.0f;
}

bool Survey::habitatActive() const
{
    return communityActive(planet_, nearestCommunity());
}

void Survey::updateCommunities(float dt)
{
    const float currentSpeed = speed();
    for (unsigned w = 0; w < worldCount; ++w) {
        for (unsigned c = 0; c < worlds_[w].communityCount; ++c) {
            float& level = disturbance_[w][c];
            level = std::max(0.0f, level - dt * 0.22f);
            if (w == planet_ && mode_ == Mode::flying && currentSpeed > 11.0f) {
                const float dist = magnitude(position_ - worlds_[w].communities[c].site);
                if (dist < 42.0f) {
                    const float proximity = 1.0f - dist / 42.0f;
                    const float intensity = std::clamp((currentSpeed - 11.0f) / 13.0f, 0.0f, 1.0f);
                    level = std::min(1.0f, std::max(level, proximity * 0.65f + intensity * 0.55f));
                }
            }
        }
    }
}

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
    const Vec local = radial(position_,planet_);
    const float climb = dot(local,forward_);
    constexpr float spaceSpeed = 55.0f;
    const float nearSpeed = climb < -0.20f ? 5.0f : 24.0f;
    const float cap = nearSpeed+(spaceSpeed-nearSpeed)*std::clamp((height-9.0f)/140.0f,0.0f,1.0f);
    velocity_ = approach(velocity_,forward_*(c.move ? cap : 0),dt*34.0f);
    const Vec next = position_+velocity_*dt;
    unsigned closest = 0;
    for (unsigned i=1;i<worldCount;++i) {
        if (clearance(next,i) < clearance(next,closest)) closest = i;
    }
    planet_ = closest;
    const Vec upNext = radial(next,planet_);
    if (clearance(next,planet_) <= eyeHeight) {
        position_ = surface(upNext,planet_)+upNext*eyeHeight;
        if (dot(velocity_,upNext)<=0) {
            mode_ = Mode::walking;
            record(1);
        }
        velocity_ = {};
    } else {
        position_ = next;
    }
}

void Survey::step(float seconds, Controls c)
{
    constexpr float maxStep=0.10f;
    // Catch up after expensive frames while keeping collision steps bounded.
    float remaining=std::clamp(seconds,0.0f,0.25f);
    while (remaining>maxStep) {
        advance(c,maxStep);
        remaining-=maxStep;
    }
    if (remaining>0) advance(c,remaining);
}

void Survey::advance(Controls c,float dt)
{
    time_ += dt;
    orient(c,dt);
    if (mode_ == Mode::flying) {
        fly(c,dt);
    } else if (c.move) {
        const Vec normal=radial(position_,planet_);
        if (c.pitch>0.35f) {
            if (dot(forward_,normal)>0.42f) {
                mode_=Mode::flying;
                velocity_=normal*3.0f;
                fly(c,dt);
            }
        } else {
            const Vec next=position_+tangent(forward_,normal)*(dt*5.4f);
            const Vec n=radial(next,planet_);
            position_=surface(n,planet_)+n*eyeHeight;
        }
    }
    updateCameraUp(dt);
    updateCommunities(dt);
    if (mode_==Mode::walking && nearHabitat()) record(habitatActive() ? 6 : 2);
}

bool Survey::restore(GroundPose pose)
{
    const float orientation = magnitude(pose.forward);
    if (pose.world >= worldCount || !(orientation > 0.9f && orientation < 1.1f)) return false;
    const auto& w=worlds_[pose.world];
    const Vec offset=pose.position-w.center;
    const float radius=magnitude(offset);
    if (!(std::abs(radius-w.radius)<65.0f)) return false;
    // Older terrain can have a different elevation at the saved landing coordinates.
    const Vec normal=offset*(1.0f/radius);
    const Vec forward=pose.forward*(1.0f/orientation);
    if (!(std::abs(dot(forward,normal))<0.98f)) return false;
    planet_ = pose.world;
    position_ = surface(normal,planet_)+normal*eyeHeight;
    forward_ = forward;
    cameraUp_ = normal;
    mode_ = Mode::walking;
    velocity_ = {};
    disturbance_ = {};
    return true;
}

void Survey::record(unsigned flag) { discoveries_ |= flag << (planet_*3); }

}
