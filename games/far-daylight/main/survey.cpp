#include "survey.h"
#include <algorithm>
#include <cassert>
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

Survey::Survey(std::uint8_t discoveries, std::uint32_t seed)
    : discoveries_(discoveries & 0x3f)
{
    const std::uint32_t world0Seed = seed;
    const float distance = 21000.0f+random(seed)*1600.0f;
    const float side = 19500.0f+random(seed)*1600.0f;
    const std::uint32_t world1Seed = seed;
    WorldSpec worldSpecs[2]{
        {"Copper Canyon","Amber Sun","Amber fans / sailwings","Sailwings feeding",
         WorldKind::canyonRocky,101u,0u,{0,0,0},340.0f,world0Seed,0.0f,{},0.0f},
        {"Glacier Basin","Ember Dwarf","Rim colonies / tripod grazers","Grazers at the vent",
         WorldKind::geothermalIce,102u,1u,{side,260.0f,distance},300.0f,world1Seed,0.0f,{},0.0f},
    };
    for (unsigned i=0;i<2;++i) {
        auto& w = worldSpecs[i];
        w.radius += random(seed)*45;
        w.channelBearing = (random(seed)-0.5f)*1.8f;
        w.phase = random(seed);
        w.habitatNormal = unit({(random(seed)-0.5f)*0.52f,1,(random(seed)-0.5f)*0.30f});
    }
    const Vec amberDir = unit({-490.0f,310.0f,570.0f});
    const Vec emberDir = unit({520.0f,310.0f,360.0f});
    const StarSpec starSpecs[2]{
        {"Amber Sun",StarKind::yellowG,1u,worldSpecs[0].center+amberDir*16000.0f,1020.0f,1480.0f,0.045f,
         worldSpecs[0].seed^0x51a7b3c9u},
        {"Ember Dwarf",StarKind::redM,2u,worldSpecs[1].center+emberDir*11400.0f,720.0f,1045.0f,0.068f,
         worldSpecs[1].seed^0x9e3779b1u},
    };
    const Vec dustCenter = worldSpecs[1].center*0.50f + Vec{-600.0f,900.0f,0.0f};
    initSystem(starSpecs,2,worldSpecs,2,dustCenter,worldSpecs[0].seed^0xa9711627u);
}

Survey::Survey(const StarSpec* stars, unsigned starCount,
               const WorldSpec* worlds, unsigned worldCount,
               Vec dustCenter, std::uint32_t dustSeed, std::uint8_t discoveries)
    : discoveries_(discoveries & 0x3f)
{
    initSystem(stars,starCount,worlds,worldCount,dustCenter,dustSeed);
}

void Survey::initSystem(const StarSpec* stars, unsigned starCount,
                        const WorldSpec* worlds, unsigned worldCount,
                        Vec dustCenter, std::uint32_t dustSeed)
{
    assert(stars!=nullptr && starCount>=1 && starCount<=maxActiveStars);
    assert(worlds!=nullptr && worldCount>=1 && worldCount<=maxActiveWorlds);
    starCount_ = starCount;
    worldCount_ = worldCount;
    for (unsigned i=0;i<starCount_;++i) {
        const auto& s = stars[i];
        assert(starKindIndex(s.kind)<starKindCount);
        assert(s.radius>0.0f && s.exclusionRadius>=s.radius);
        stars_[i] = {s.name,s.kind,s.id,s.center,s.radius,s.exclusionRadius,s.rotationRate,s.seed};
    }
    for (unsigned i=0;i<worldCount_;++i) {
        const auto& w = worlds[i];
        assert(worldKindIndex(w.kind)<worldKindCount);
        assert(w.hostStar<starCount_);
        assert(w.radius>0.0f);
        assert(std::abs(magnitude(w.habitatNormal)-1.0f)<1e-3f);
        worlds_[i] = {w.name,w.star,w.habitat,w.behavior,w.kind,w.id,w.hostStar,
                      w.center,{},w.habitatNormal,w.radius,w.seed,w.phase,w.channelBearing,{},0.0f,{},0,0.0f};
        prepareTerrain(i);
    }
    dust_ = dustCenter;
    dustSeed_ = dustSeed;
    planet_ = 0;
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

bool Survey::inCloud() const { return magnitude(position_-dust_) < dustCoreRadius; }

Vec Survey::starLight(unsigned worldIndex) const
{
    const auto& w = worlds_[worldIndex];
    return unit(stars_[w.hostStar].center - w.center);
}

float Survey::starClearance(Vec position, unsigned starIndex) const
{
    return magnitude(position - stars_[starIndex].center) - stars_[starIndex].exclusionRadius;
}

unsigned Survey::nearestStar() const
{
    unsigned best = 0;
    float bestClear = starClearance(position_, 0);
    for (unsigned i = 1; i < starCount_; ++i) {
        const float c = starClearance(position_, i);
        if (c < bestClear) {
            bestClear = c;
            best = i;
        }
    }
    return best;
}

bool Survey::nearStarExclusion(unsigned starIndex) const
{
    return starClearance(position_, starIndex) < stars_[starIndex].radius * 0.60f;
}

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
    for (unsigned w = 0; w < worldCount_; ++w) {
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
    constexpr float orbitSpeed = 55.0f;
    const float nearSpeed = climb < -0.20f ? 5.0f : 24.0f;
    float planetCap;
    if (height <= 150.0f) {
        planetCap = nearSpeed+(orbitSpeed-nearSpeed)*std::clamp((height-9.0f)/140.0f,0.0f,1.0f);
    } else {
        const float mid = std::clamp((height-150.0f)/1050.0f,0.0f,1.0f);
        const float deep = std::clamp((height-1200.0f)/4800.0f,0.0f,1.0f);
        planetCap = orbitSpeed + 245.0f*mid + 1200.0f*deep;
    }
    float minStarClear = starClearance(position_,0);
    for (unsigned i=1;i<starCount_;++i) {
        minStarClear = std::min(minStarClear,starClearance(position_,i));
    }
    const float starMid = std::clamp(minStarClear/1200.0f,0.0f,1.0f);
    const float starDeep = std::clamp((minStarClear-1200.0f)/3600.0f,0.0f,1.0f);
    const float starCap = 110.0f + 270.0f*starMid + 1120.0f*starDeep;
    float cap = std::min(planetCap,starCap);
    const float dustDist = magnitude(position_-dust_);
    if (dustDist < dustRadius) {
        const float t = std::clamp((dustRadius-dustDist)/(dustRadius*0.45f),0.0f,1.0f);
        const float s = t*t*(3.0f-2.0f*t);
        const float dustCap = cap+(420.0f-cap)*s;
        cap = std::min(cap,dustCap);
    }
    const float accel = std::max(34.0f,std::max(cap,magnitude(velocity_))*0.85f);
    velocity_ = approach(velocity_,forward_*(c.move ? cap : 0),dt*accel);
    Vec next = position_+velocity_*dt;
    for (unsigned i=0;i<starCount_;++i) {
        const auto& star = stars_[i];
        const Vec startOff = position_-star.center;
        const Vec endOff = next-star.center;
        const float endDist = magnitude(endOff);
        const float safeRadius = star.exclusionRadius+0.01f;
        if (endDist < star.exclusionRadius) {
            const Vec radialOut = endDist>1e-4f ? endOff*(1.0f/endDist) : unit(startOff,vertical);
            next = star.center+radialOut*safeRadius;
            const float inward = dot(velocity_,radialOut);
            if (inward<0.0f) velocity_ = velocity_-radialOut*inward;
            continue;
        }
        const Vec seg = next-position_;
        const float segSq = dot(seg,seg);
        if (segSq > 1e-8f) {
            const float tClosest = std::clamp(-dot(startOff,seg)/segSq,0.0f,1.0f);
            if (tClosest>0.0f && tClosest<1.0f) {
                const Vec closestOff = startOff+seg*tClosest;
                const float closestSq = dot(closestOff,closestOff);
                const float exclSq = star.exclusionRadius*star.exclusionRadius;
                if (closestSq < exclSq) {
                    const float halfChord = std::sqrt((exclSq-closestSq)/segSq);
                    const float tEnter = std::max(0.0f,tClosest-halfChord);
                    const Vec radialOut = unit(startOff+seg*tEnter,vertical);
                    next = star.center+radialOut*safeRadius;
                    const float inward = dot(velocity_,radialOut);
                    if (inward<0.0f) velocity_ = velocity_-radialOut*inward;
                }
            }
        }
    }
    unsigned closest = 0;
    float closestClear = clearance(next,0);
    for (unsigned i=1;i<worldCount_;++i) {
        const float cNext = clearance(next,i);
        if (cNext < closestClear) {
            closestClear = cNext;
            closest = i;
        }
    }
    planet_ = closest;
    const Vec upNext = radial(next,planet_);
    if (closestClear <= eyeHeight) {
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
    if (pose.world >= worldCount_ || !(orientation > 0.9f && orientation < 1.1f)) return false;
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

void Survey::record(unsigned flag)
{
    if (planet_ < 2) discoveries_ |= static_cast<std::uint8_t>((flag & 7u) << (planet_*3));
}

}
