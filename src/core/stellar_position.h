#pragma once

#include <glm/vec3.hpp>

#include <array>
#include <cstdint>

inline constexpr double LIGHT_YEAR_M = 9'460'730'472'580'800.0;
inline constexpr double ASTRONOMICAL_UNIT_M = 149'597'870'700.0;

// Absolute position: per axis, an int64 index of 2^32 m cells plus a double offset within the cell.
// Treat it as opaque. Subtract an origin before narrowing to local metres.
// Arithmetic lives in stellar_position.cpp, which is built without fast-math.
class StellarPosition
{
public:
    StellarPosition() = default;
    explicit StellarPosition(glm::dvec3 metres);

    static StellarPosition from_light_years(glm::dvec3 light_years);
    static StellarPosition compose(glm::dvec3 origin, glm::dvec3 offset);
    StellarPosition translated(glm::dvec3 metres) const;
    glm::dvec3 relative_to(const StellarPosition &origin) const;
    glm::dvec3 relative_to(glm::dvec3 origin) const;
    glm::dvec3 rounded() const;
    // Older simulation and camera APIs can overwrite their double-precision mirror.
    StellarPosition synced_to(glm::dvec3 mirror) const;

    struct Axis
    {
        std::int64_t cell{0};
        double local{0.0};
    };

private:
    std::array<Axis, 3> _axes{};
};
