#pragma once

#include <glm/vec3.hpp>
#include <glm/vec4.hpp>

#include <array>
#include <cstdint>
#include <vector>

// One radial band of a planetary ring system. Bands are applied in order, so later
// bands overwrite earlier ones (a gap is a band with optical_depth = 0).
struct PlanetRingBand
{
    double inner_radius_m{0.0};
    double outer_radius_m{0.0};
    float optical_depth{0.0f};        // Normal optical depth at the inner edge.
    float optical_depth_outer{-1.0f}; // Optical depth at the outer edge; < 0 keeps optical_depth.
    glm::vec3 albedo{0.5f};           // Single-scattering albedo.
    float dust{0.0f};                 // Forward-scattering dust fraction [0, 1].
    float structure{0.0f};            // Radial fine-structure amplitude [0, 1].
    float wakes{0.0f};                // Self-gravity wake strength [0, 1] (azimuthal transparency asymmetry).
};

struct PlanetRingDesc
{
    glm::vec3 normal{0.0f};       // Ring plane normal in the planet's local frame.
    float planet_albedo{0.5f};    // Parent geometric albedo, used for planetshine.
    std::vector<PlanetRingBand> bands;

    bool enabled() const;
    double inner_radius_m() const;
    double outer_radius_m() const;
};

// Radial optics baked into a fixed-width texel row.
struct PlanetRingProfile
{
    static constexpr uint32_t kShadowRows = 5;

    double inner_radius_m{0.0}; // Radius at u = 0 (includes empty padding).
    double outer_radius_m{0.0}; // Radius at u = 1.
    uint32_t width{0};
    std::vector<glm::vec4> optics; // x: optical depth, y: dust fraction, z: structure amplitude.
    std::vector<glm::vec4> albedo; // rgb: single-scattering albedo, a: wake strength.
    // Blocked sunlight at successive powers-of-two optical path scales, packed four per row.
    std::array<std::vector<glm::vec4>, kShadowRows> shadow;
};

PlanetRingProfile bake_ring_profile(const PlanetRingDesc &desc, uint32_t width, uint32_t seed);

// Box-filter optical depth and shadow opacity. Weight material properties by optical depth.
PlanetRingProfile downsample_ring_profile(const PlanetRingProfile &src);
