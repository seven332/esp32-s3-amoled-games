#pragma once

#include <LovyanGFX.hpp>

#include "tank.h"

namespace water_ring {

void presentTank(lgfx::LGFX_Device& display, lgfx::LGFX_Sprite& canvas,
                 const TankSnapshot& frame, const TankSnapshot* previous, float seconds);

}
