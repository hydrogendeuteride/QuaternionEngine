#pragma once

#include <cmath>
#include <cstddef>
#include <vector>

// Body-frame features of a fluid planet. Longitude and latitude match the cloud coverage
// map: longitude = atan2(z, x) and latitude = asin(y) of a body-frame direction, in degrees.
struct PlanetVortex
{
    float latitude_deg{0.0f};
    float longitude_deg{0.0f};
    float radius_deg{0.0f}; // North-south half-width.
    float aspect{1.0f};     // East-west half-width over north-south half-width.
    float swirl_rad{0.0f};  // Core rotation; positive turns counterclockwise seen from above.
};

// Polar jet with six-fold symmetry, such as Saturn's north polar hexagon.
struct PlanetHexagon
{
    float latitude_deg{0.0f}; // Jet latitude; the sign selects the hemisphere, 0 disables.
    float phase_deg{0.0f};    // Longitude of a vertex.
    float width_deg{1.5f};    // Half-width of the jet.
    float strength{0.0f};     // Cloud and albedo contrast in [0, 1].

    bool enabled() const { return latitude_deg != 0.0f && strength > 0.0f; }
};

struct PlanetShape
{
    // 1 - polar radius / equatorial radius. Radius values refer to the equator.
    float flattening{0.0f};
    std::vector<PlanetVortex> vortices;
    PlanetHexagon hexagon{};

    float polar_scale() const { return 1.0f - flattening; }
};

namespace planet
{
    // Must match MAX_CLOUD_VORTICES in shaders/atmosphere/include/cloud_features.glsl.
    inline constexpr size_t k_max_vortices = 4;

    // Ellipsoid radius along a unit body-frame direction.
    inline double shape_radius(double equatorial_radius, double polar_scale, double x, double y, double z)
    {
        const double ys = y / polar_scale;
        return equatorial_radius / std::sqrt(x * x + ys * ys + z * z);
    }
} // namespace planet
