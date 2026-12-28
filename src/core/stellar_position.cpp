#include "stellar_position.h"

#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>

namespace
{
    using Axis = StellarPosition::Axis;

    constexpr double cell_width = 0x1p32;

    Axis split(double metres)
    {
        const double cell = std::nearbyint(metres / cell_width);
        if (!(cell >= -0x1p63 && cell < 0x1p63))
            throw std::out_of_range("position exceeds stellar cell range");
        return {static_cast<std::int64_t>(cell), metres - cell * cell_width};
    }

    std::int64_t add_cells(std::int64_t a, std::int64_t b)
    {
        if ((b > 0 && a > std::numeric_limits<std::int64_t>::max() - b) ||
            (b < 0 && a < std::numeric_limits<std::int64_t>::min() - b))
            throw std::out_of_range("position exceeds stellar cell range");
        return a + b;
    }

    Axis shift(Axis a, double offset)
    {
        const Axis b = split(offset);
        const Axis remainder = split(a.local + b.local);
        // Apply a carry of opposite sign first, even at the edge of the index range.
        if ((b.cell > 0 && remainder.cell < 0) || (b.cell < 0 && remainder.cell > 0))
            return {add_cells(a.cell, b.cell + remainder.cell), remainder.local};
        return {add_cells(add_cells(a.cell, b.cell), remainder.cell), remainder.local};
    }

    double difference(Axis a, Axis b)
    {
        // Subtract integer indices before conversion. Their distance can span all 64 bits.
        const auto i = static_cast<std::uint64_t>(a.cell);
        const auto j = static_cast<std::uint64_t>(b.cell);
        const double cells = a.cell >= b.cell ? static_cast<double>(i - j) : -static_cast<double>(j - i);
        return cells * cell_width + (a.local - b.local);
    }

    double rounded_axis(Axis a)
    {
        // Recover bits lost when converting a large index to double before adding the offset.
        constexpr std::int64_t block = std::int64_t{1} << 32;
        const double index = static_cast<double>(a.cell);
        const double missing = (static_cast<double>(a.cell / block) * cell_width - index)
                             + static_cast<double>(a.cell % block);
        return index * cell_width + (missing * cell_width + a.local);
    }
}

StellarPosition::StellarPosition(glm::dvec3 metres)
{
    _axes = {split(metres.x), split(metres.y), split(metres.z)};
}

StellarPosition StellarPosition::from_light_years(glm::dvec3 light_years)
{
    const glm::dvec3 metres = light_years * LIGHT_YEAR_M;
    glm::dvec3 residual;
    for (int i = 0; i < 3; ++i) residual[i] = std::fma(light_years[i], LIGHT_YEAR_M, -metres[i]);
    return compose(metres, residual);
}

StellarPosition StellarPosition::compose(glm::dvec3 origin, glm::dvec3 offset)
{
    return StellarPosition(origin).translated(offset);
}

StellarPosition StellarPosition::translated(glm::dvec3 metres) const
{
    StellarPosition result = *this;
    for (int i = 0; i < 3; ++i) result._axes[i] = shift(_axes[i], metres[i]);
    return result;
}

glm::dvec3 StellarPosition::relative_to(const StellarPosition &origin) const
{
    const auto &a = _axes;
    const auto &b = origin._axes;
    return {difference(a[0], b[0]), difference(a[1], b[1]), difference(a[2], b[2])};
}

glm::dvec3 StellarPosition::relative_to(glm::dvec3 origin) const
{
    return relative_to(StellarPosition(origin));
}

glm::dvec3 StellarPosition::rounded() const
{
    return {rounded_axis(_axes[0]), rounded_axis(_axes[1]), rounded_axis(_axes[2])};
}

StellarPosition StellarPosition::synced_to(glm::dvec3 mirror) const
{
    return rounded() == mirror ? *this : StellarPosition(mirror);
}
