#pragma once

#include <glm/vec3.hpp>
#include <string>

struct PlanetCloudDeck
{
    std::string albedo_dir;  // Six sRGB faces on a shell above the solid terrain.
    float base_m{};
    float thickness_m{};
};

// Sunlight that the atmosphere bends into the body's shadow, which reddens eclipses.
struct PlanetRefraction
{
    float optical_depth{0.0f};    // Grazing ray at the surface at 550 nm, from entry to exit.
    float scale_height_m{8000.0f};
    float deflection_rad{0.0f};   // Total bending of a grazing ray at the surface.
    float floor_m{0.0f};          // Cloud tops: rays passing lower are blocked.

    bool enabled() const { return optical_depth > 0.0f && deflection_rad > 0.0f && scale_height_m > 0.0f; }
};

// Light a body sends to its surroundings besides its own shading.
struct PlanetOptics
{
    glm::vec3 albedo{0.0f};       // Geometric albedo for planetshine; zero disables it.
    // Planetshine and refracted eclipse light are ~1e-4 of sunlight, below the exposure range.
    // Values above 1 lift that faint light while leaving strong planetshine near physical.
    float faint_light_gain{1.0f};
    PlanetRefraction refraction{};

    bool shines() const { return albedo.x > 0.0f || albedo.y > 0.0f || albedo.z > 0.0f; }
};
