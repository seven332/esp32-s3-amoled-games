#pragma once

#include <cstdint>

#include <LovyanGFX.hpp>

#include "tank.h"

namespace water_ring {

std::int64_t presentTank(lgfx::LGFX_Device& display, lgfx::LGFX_Sprite& canvas,
                         const TankSnapshot& frame, const TankSnapshot* previous, float seconds,
                         float celebrationSeconds, float previousCelebrationSeconds);

}
