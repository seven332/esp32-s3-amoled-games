#include "survey.h"
#include <algorithm>
#include <cmath>

namespace far_daylight {
namespace {
constexpr float landingRadius = 20;
constexpr float landingSpeed = 4;
constexpr float transitSeconds = 2.5f;
}

Survey::Survey(std::uint8_t discoveries) : discoveries_(discoveries & 0x3f) {}

void Survey::step(float seconds, bool thrust, float steering)
{
    const float dt = std::clamp(seconds, 0.0f, 0.12f);
    time_ += dt;
    if (phase_ == Phase::orbit && thrust) {
        approach_ = std::min(1.0f, approach_ + dt / 3.0f);
    } else if (phase_ == Phase::entry || phase_ == Phase::ascent) {
        transition_ = std::min(1.0f, transition_ + dt / transitSeconds);
        if (transition_ >= 1) {
            phase_ = phase_ == Phase::entry ? Phase::flight : Phase::orbit;
        }
    } else if (phase_ == Phase::flight) {
        const float target = thrust ? 24.0f : 0.0f;
        speed_ += std::clamp(target - speed_, -32.0f * dt, 17.0f * dt);
        if (thrust) {
            heading_ = std::remainder(heading_ + std::clamp(steering, -1.0f, 1.0f) * 1.5f * dt,
                                      6.2831853f);
        }
        x_ = std::clamp(x_ + std::sin(heading_) * speed_ * dt, -200.0f, 200.0f);
        z_ = std::clamp(z_ + std::cos(heading_) * speed_ * dt, -100.0f, 290.0f);
    }
}

bool Survey::canLand() const
{
    const float dx = world().siteX - x_;
    const float dz = world().siteZ - z_;
    return phase_ == Phase::flight && speed_ <= landingSpeed &&
           dx * dx + dz * dz <= landingRadius * landingRadius;
}

bool Survey::habitatActive() const
{
    return std::fmod(time_, 14.0f) >= 4.0f;
}

unsigned Survey::records() const
{
    return (discoveries_ >> (planet_ * 3)) & 7;
}

void Survey::record(unsigned flag)
{
    discoveries_ |= flag << (planet_ * 3);
}

void Survey::action(bool right)
{
    switch (phase_) {
    case Phase::orbit:
        if (!right) {
            planet_ = (planet_ + 1) % worlds.size();
            approach_ = 0;
            break;
        }
        if (!canDescend()) break;
        x_ = z_ = speed_ = 0;
        heading_ = 0;
        transition_ = 0;
        phase_ = Phase::entry;
        break;
    case Phase::flight:
        if (right && canLand()) {
            phase_ = Phase::landed;
            heading_ = std::atan2(world().siteX - x_,world().siteZ - z_);
            // Settle on the site perimeter with the habitat in view.
            constexpr float observationDistance = 16;
            x_ = world().siteX - std::sin(heading_) * observationDistance;
            z_ = world().siteZ - std::cos(heading_) * observationDistance;
            speed_ = 0;
            message_ = "Habitat logged";
            record(1);
        }
        break;
    case Phase::landed:
        if (right) {
            phase_ = Phase::ascent;
            transition_ = 0;
        } else {
            record(2);
            if (habitatActive()) {
                record(4);
                message_ = world().behavior;
            } else {
                message_ = "Species logged / watch the habitat";
            }
        }
        break;
    case Phase::entry:
    case Phase::ascent:
        break;
    }
}
}
