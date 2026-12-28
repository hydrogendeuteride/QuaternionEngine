#ifndef PLANET_HEXAGON_GLSL
#define PLANET_HEXAGON_GLSL

// Hexagonal polar jet such as Saturn's. hex: x = vertex colatitude (rad, < 0 for the
// south pole), y = vertex longitude, z = jet half-width (rad), w = strength.
// Returns (jet, inside) weights for a unit body-frame direction, longitude = atan(z, x).
vec2 polar_hexagon(vec3 dir, vec4 hex)
{
    if (hex.w <= 0.0) return vec2(0.0);
    float colatitude = acos(clamp(sign(hex.x) * dir.y, -1.0, 1.0));
    if (colatitude > abs(hex.x) + 4.0 * hex.z) return vec2(0.0);

    const float SECTOR = 1.0471975512; // pi / 3
    float sector = mod(atan(dir.z, dir.x) - hex.y, SECTOR) - 0.5 * SECTOR;
    // Equals the vertex colatitude along every edge.
    float distance = colatitude * cos(sector) / cos(0.5 * SECTOR);
    float offset = (distance - abs(hex.x)) / hex.z;
    return vec2(exp(-offset * offset), 1.0 - smoothstep(-1.5, 0.0, offset));
}

#endif
