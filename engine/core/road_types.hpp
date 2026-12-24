#pragma once

#include "engine/core/math.hpp"

#include <cstdint>

namespace orr {

struct RoadControlPoint {
    Vec3 pos;
    float halfWidth = 9.0f;
    uint8_t flags = 0; // bit 0..1: preferred biome tint, bit 2: streetlamps enabled
};

} // namespace orr
