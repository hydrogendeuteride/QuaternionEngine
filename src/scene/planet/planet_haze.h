#pragma once

struct PlanetHazeLayer
{
    float altitude_m{0.0f};
    float sigma_m{0.0f};
    float scattering_per_m{0.0f};
    float min_latitude_deg{0.0f}; // Haze fades in poleward of this latitude; 0 covers the whole body.
    float equator_fraction{0.0f}; // Share of the polar haze kept equatorward of min_latitude_deg.
};
