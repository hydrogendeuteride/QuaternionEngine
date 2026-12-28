#ifndef ATMOSPHERE_OCEAN_BOUNDS_GLSL
#define ATMOSPHERE_OCEAN_BOUNDS_GLSL

#include "planet_gbuffer_payload.glsl"

const float PLANET_OCEAN_MASK_THRESHOLD = 0.5;

bool gbuffer_pixel_has_ocean_surface(float posW)
{
    return decode_planet_gbuffer_is_planet(posW) &&
           decode_planet_gbuffer_water_mask(posW) >= PLANET_OCEAN_MASK_THRESHOLD;
}

#endif
