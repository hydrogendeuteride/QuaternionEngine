#version 450
#extension GL_GOOGLE_include_directive : require
#extension GL_EXT_buffer_reference : require

#include "input_structures.glsl"

layout(location = 0) out float outSurfaceRadius;
layout(location = 1) out vec2 outUV;
layout(location = 2) out vec3 outWorldPos;

struct Vertex
{
    vec3 position;
    float uv_x;
    vec3 normal;
    float uv_y;
    vec4 color;
    vec4 tangent;
};

layout(buffer_reference, std430) readonly buffer VertexBuffer
{
    Vertex vertices[];
};

layout(push_constant) uniform constants
{
    mat4 render_matrix;
    vec4 body_center_radius;
    vec4 atmosphere_center_radius;
    vec4 atmosphere_params;
    vec4 beta_rayleigh;
    vec4 beta_mie;
    vec4 beta_absorption;
    VertexBuffer vertexBuffer;
} PushConstants;

invariant gl_Position;

void main()
{
    Vertex v = PushConstants.vertexBuffer.vertices[gl_VertexIndex];

    // Rasterize the same surface and UVs as the terrain, including elevated lakes.
    vec4 worldPos = PushConstants.render_matrix * vec4(v.position, 1.0);
    gl_Position = sceneData.viewproj * worldPos;

    vec3 radial = worldPos.xyz - PushConstants.body_center_radius.xyz;
    outUV = vec2(v.uv_x, v.uv_y);
    outWorldPos = worldPos.xyz;
    outSurfaceRadius = length(radial);
}
