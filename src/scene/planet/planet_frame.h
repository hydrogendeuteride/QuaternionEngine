#pragma once

#include <glm/mat3x3.hpp>

#include <numbers>

namespace planet
{
    // Planet maps use -Z for longitude 0, +Y for north, and -X for 90 degrees east.
    // Body-fixed coordinates use +X for longitude 0, +Z for north, and +Y for 90 degrees east.
    inline constexpr glm::dmat3 k_map_to_fixed{
        {0.0, -1.0, 0.0},
        {0.0, 0.0, 1.0},
        {-1.0, 0.0, 0.0},
    };

    // With a +Y pole, this keeps the default map axes aligned to the world axes.
    inline constexpr double k_default_spin_angle_rad = std::numbers::pi / 2.0;
}
