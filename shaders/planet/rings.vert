#version 450
#extension GL_GOOGLE_include_directive : require

#include "input_structures.glsl"

layout(location = 0) out vec3 out_offset;
layout(location = 1) flat out int out_ring;

void main()
{
    GPUPlanetRing ring = sceneData.planetRings[gl_InstanceIndex];
    vec3 normal = ring.normal_slot.xyz;
    vec3 reference = abs(normal.y) < 0.9 ? vec3(0, 1, 0) : vec3(1, 0, 0);
    vec3 axis_x = normalize(cross(reference, normal));
    vec3 axis_y = cross(normal, axis_x);

    const int segments = 256; // Matches PlanetRingsPass.
    int segment = (gl_VertexIndex / 2) % segments;
    float angle = float(segment) * (6.28318530718 / float(segments));
    // The outer polygon circumscribes the profile's outer circle; fragments outside the profile discard.
    float outer = ring.extent.y / cos(3.14159265359 / float(segments));
    float radius = (gl_VertexIndex & 1) == 0 ? ring.extent.x : outer;
    out_offset = radius * (cos(angle) * axis_x + sin(angle) * axis_y);
    out_ring = gl_InstanceIndex;

    vec3 center_view = (sceneData.view * vec4(ring.center_radius.xyz, 1.0)).xyz;
    vec3 offset_view = mat3(sceneData.view) * (out_offset * ring.center_radius.w);
    gl_Position = sceneData.proj * vec4(center_view + offset_view, 1.0);
}
