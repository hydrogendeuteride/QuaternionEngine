#ifndef ATMOSPHERE_BODY_FRAME_GLSL
#define ATMOSPHERE_BODY_FRAME_GLSL

vec3 body_to_world(vec4 rotation, vec3 direction)
{
    vec3 t = 2.0 * cross(rotation.xyz, direction);
    return direction + rotation.w * t + cross(rotation.xyz, t);
}

vec3 world_to_body(vec4 rotation, vec3 direction)
{
    return body_to_world(vec4(-rotation.xyz, rotation.w), direction);
}

#endif
