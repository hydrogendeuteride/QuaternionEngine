#version 450

layout(push_constant) uniform PlanetPoint
{
    vec4 center_depth;
    vec4 color;
    vec2 half_size_ndc;
} pc;

layout(location = 0) out vec2 outOffset;

void main()
{
    const vec2 corners[6] = vec2[6](
        vec2(-1, -1), vec2(1, -1), vec2(-1, 1),
        vec2(-1, 1), vec2(1, -1), vec2(1, 1));
    outOffset = corners[gl_VertexIndex];
    gl_Position = pc.center_depth;
    gl_Position.xy += outOffset * pc.half_size_ndc;
}
