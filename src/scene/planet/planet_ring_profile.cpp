#include "planet_ring_profile.h"

#include <glm/common.hpp>
#include <glm/geometric.hpp>

#include <algorithm>
#include <cmath>
#include <limits>

namespace
{
    constexpr uint32_t kSubsamples = 4;
    constexpr uint32_t kPadTexels = 4;

    float hash01(uint32_t seed, int64_t cell)
    {
        uint64_t x = static_cast<uint64_t>(cell) * 0x9E3779B97F4A7C15ull;
        x ^= (static_cast<uint64_t>(seed) << 32) | seed;
        x ^= x >> 33;
        x *= 0xff51afd7ed558ccdull;
        x ^= x >> 33;
        x *= 0xc4ceb9fe1a85ec53ull;
        x ^= x >> 33;
        return static_cast<float>(x >> 40) / static_cast<float>(1u << 24);
    }

    float value_noise(double r_m, double wavelength_m, uint32_t seed)
    {
        const double x = r_m / wavelength_m;
        const double cell = std::floor(x);
        const double t = x - cell;
        const double s = t * t * (3.0 - 2.0 * t);
        const auto c = static_cast<int64_t>(cell);
        const double v = glm::mix(double(hash01(seed, c)), double(hash01(seed, c + 1)), s);
        return static_cast<float>(v * 2.0 - 1.0);
    }

    // Ringlet-like radial variation from ~2000 km down to ~20 km, roughly in [-1, 1].
    float structure_noise(double r_m, uint32_t seed)
    {
        constexpr double kWavelengthsM[] = {1800.0e3, 620.0e3, 210.0e3, 70.0e3, 24.0e3};
        float sum = 0.0f;
        float norm = 0.0f;
        float amp = 1.0f;
        uint32_t octave_seed = seed;
        for (double wavelength : kWavelengthsM)
        {
            sum += amp * value_noise(r_m, wavelength, octave_seed);
            norm += amp;
            amp *= 0.75f;
            octave_seed = octave_seed * 747796405u + 2891336453u;
        }
        return 2.0f * sum / norm;
    }

    bool band_valid(const PlanetRingBand &band)
    {
        return band.outer_radius_m > band.inner_radius_m && std::isfinite(band.inner_radius_m) &&
               std::isfinite(band.outer_radius_m);
    }

    const PlanetRingBand *find_band(const PlanetRingDesc &desc, double r_m)
    {
        for (auto it = desc.bands.rbegin(); it != desc.bands.rend(); ++it)
        {
            if (band_valid(*it) && r_m >= it->inner_radius_m && r_m < it->outer_radius_m)
            {
                return &*it;
            }
        }
        return nullptr;
    }

    // Empty texels take the nearest occupied texel's albedo so bilinear/mip
    // filtering at band edges does not blend toward black.
    void dilate_albedo(PlanetRingProfile &p)
    {
        const size_t n = p.width;
        constexpr size_t kNone = std::numeric_limits<size_t>::max();
        std::vector<size_t> left(n, kNone);
        size_t last = kNone;
        for (size_t i = 0; i < n; ++i)
        {
            if (p.optics[i].x > 0.0f) last = i;
            left[i] = last;
        }
        last = kNone;
        for (size_t i = n; i-- > 0;)
        {
            if (p.optics[i].x > 0.0f)
            {
                last = i;
                continue;
            }
            const size_t l = left[i];
            size_t pick = last;
            if (l != kNone && (pick == kNone || i - l <= pick - i))
            {
                pick = l;
            }
            if (pick != kNone)
            {
                p.albedo[i] = p.albedo[pick];
            }
        }
    }
} // namespace

bool PlanetRingDesc::enabled() const
{
    const float n2 = glm::dot(normal, normal);
    if (!(n2 > 0.0f) || !std::isfinite(n2))
    {
        return false;
    }
    return std::any_of(bands.begin(), bands.end(), [](const PlanetRingBand &b) {
        return band_valid(b) && (b.optical_depth > 0.0f || b.optical_depth_outer > 0.0f);
    });
}

double PlanetRingDesc::inner_radius_m() const
{
    double r = std::numeric_limits<double>::infinity();
    for (const PlanetRingBand &b : bands)
    {
        if (band_valid(b)) r = std::min(r, b.inner_radius_m);
    }
    return std::isfinite(r) ? r : 0.0;
}

double PlanetRingDesc::outer_radius_m() const
{
    double r = 0.0;
    for (const PlanetRingBand &b : bands)
    {
        if (band_valid(b)) r = std::max(r, b.outer_radius_m);
    }
    return r;
}

PlanetRingProfile bake_ring_profile(const PlanetRingDesc &desc, uint32_t width, uint32_t seed)
{
    PlanetRingProfile p{};
    if (!desc.enabled() || width < 2 * kPadTexels + 2)
    {
        return p;
    }

    const double inner = desc.inner_radius_m();
    const double outer = desc.outer_radius_m();
    const double texel_m = (outer - inner) / double(width - 2 * kPadTexels);
    p.inner_radius_m = inner - kPadTexels * texel_m;
    p.outer_radius_m = outer + kPadTexels * texel_m;
    p.width = width;
    p.optics.assign(width, glm::vec4(0.0f));
    p.albedo.assign(width, glm::vec4(0.0f));
    for (auto &row : p.shadow)
    {
        row.assign(width, glm::vec4(0.0f));
    }

    for (uint32_t i = 0; i < width; ++i)
    {
        float tau_sum = 0.0f;
        float dust_sum = 0.0f;
        float structure_sum = 0.0f;
        float wake_sum = 0.0f;
        glm::vec3 albedo_sum{0.0f};
        glm::vec3 albedo_plain{0.0f};
        uint32_t hits = 0;
        for (uint32_t s = 0; s < kSubsamples; ++s)
        {
            const double r = p.inner_radius_m + (double(i) + (double(s) + 0.5) / kSubsamples) * texel_m;
            const PlanetRingBand *band = find_band(desc, r);
            if (!band)
            {
                continue;
            }
            const float t = float((r - band->inner_radius_m) / (band->outer_radius_m - band->inner_radius_m));
            const float tau_outer = band->optical_depth_outer < 0.0f ? band->optical_depth : band->optical_depth_outer;
            float tau = std::max(glm::mix(band->optical_depth, tau_outer, t), 0.0f);
            if (band->structure > 0.0f)
            {
                tau *= std::exp(band->structure * structure_noise(r, seed));
            }
            // Average per-ray opacity even when an individual texel covers a band edge.
            float opacity = -std::expm1(-tau);
            for (auto &row : p.shadow)
            {
                for (glm::length_t c = 0; c < row[i].length(); ++c)
                {
                    row[i][c] += opacity;
                    opacity *= 2.0f - opacity; // Double the path by squaring transmittance.
                }
            }
            tau_sum += tau;
            dust_sum += tau * glm::clamp(band->dust, 0.0f, 1.0f);
            structure_sum += tau * glm::clamp(band->structure, 0.0f, 1.0f);
            wake_sum += tau * glm::clamp(band->wakes, 0.0f, 1.0f);
            albedo_sum += tau * band->albedo;
            albedo_plain += band->albedo;
            ++hits;
        }

        const glm::vec3 albedo = tau_sum > 0.0f ? albedo_sum / tau_sum
                                                : (hits > 0 ? albedo_plain / float(hits) : glm::vec3(0.0f));
        const float inv_tau = tau_sum > 0.0f ? 1.0f / tau_sum : 0.0f;
        p.optics[i] = glm::vec4(tau_sum / kSubsamples, dust_sum * inv_tau, structure_sum * inv_tau, 0.0f);
        p.albedo[i] = glm::vec4(glm::clamp(albedo, glm::vec3(0.0f), glm::vec3(1.0f)), wake_sum * inv_tau);
        for (auto &row : p.shadow)
        {
            row[i] /= float(kSubsamples);
        }
    }

    dilate_albedo(p);
    return p;
}

PlanetRingProfile downsample_ring_profile(const PlanetRingProfile &src)
{
    PlanetRingProfile dst{};
    dst.inner_radius_m = src.inner_radius_m;
    dst.outer_radius_m = src.outer_radius_m;
    dst.width = std::max(1u, src.width / 2);
    dst.optics.assign(dst.width, glm::vec4(0.0f));
    dst.albedo.assign(dst.width, glm::vec4(0.0f));

    for (uint32_t i = 0; i < dst.width; ++i)
    {
        const uint32_t a = std::min(2 * i, src.width - 1);
        const uint32_t b = std::min(2 * i + 1, src.width - 1);
        const float ta = src.optics[a].x;
        const float tb = src.optics[b].x;
        const float tau_sum = ta + tb;
        if (tau_sum > 0.0f)
        {
            const glm::vec4 weighted = (ta * src.optics[a] + tb * src.optics[b]) / tau_sum;
            dst.optics[i] = glm::vec4(0.5f * tau_sum, weighted.y, weighted.z, 0.0f);
            dst.albedo[i] = (ta * src.albedo[a] + tb * src.albedo[b]) / tau_sum;
        }
        else
        {
            dst.albedo[i] = 0.5f * (src.albedo[a] + src.albedo[b]);
        }
    }
    for (size_t layer = 0; layer < dst.shadow.size(); ++layer)
    {
        const auto &row = src.shadow[layer];
        auto &filtered = dst.shadow[layer];
        filtered.resize(dst.width);
        for (uint32_t i = 0; i < dst.width; ++i)
        {
            filtered[i] = 0.5f * (row[2 * i] + row[std::min(2 * i + 1, src.width - 1)]);
        }
    }
    return dst;
}
