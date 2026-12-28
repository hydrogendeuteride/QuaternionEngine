#ifndef ATMOSPHERE_BODY_SHAPE_GLSL
#define ATMOSPHERE_BODY_SHAPE_GLSL

// Oblate bodies are marched in sphere space: stretched along the pole so that the
// ellipsoid becomes its equatorial sphere. Rays, the Sun direction and G-buffer
// positions enter that space once; shadows from other bodies need real positions.
// Requires pc.planet_center_radius and pc.body_shape (xyz: pole, w: polar / equatorial radius).

bool body_is_oblate()
{
    return pc.body_shape.w > 0.0 && pc.body_shape.w < 1.0;
}

vec3 shape_stretch(vec3 v, float factor)
{
    return v + pc.body_shape.xyz * (factor * dot(pc.body_shape.xyz, v));
}

vec3 shape_to_sphere(vec3 v)
{
    return body_is_oblate() ? shape_stretch(v, 1.0 / pc.body_shape.w - 1.0) : v;
}

vec3 shape_to_real(vec3 v)
{
    return body_is_oblate() ? shape_stretch(v, pc.body_shape.w - 1.0) : v;
}

vec3 sphere_point(vec3 p)
{
    vec3 center = pc.planet_center_radius.xyz;
    return center + shape_to_sphere(p - center);
}

vec3 real_point(vec3 p)
{
    vec3 center = pc.planet_center_radius.xyz;
    return center + shape_to_real(p - center);
}

#endif
