#version 450

layout(push_constant) uniform PlanetPoint
{
    vec4 center_depth;
    vec4 color;
    vec2 half_size_ndc;
} pc;

layout(location = 0) in vec2 inOffset;
layout(location = 0) out vec4 outColor;

vec2 tent_integral(vec2 x)
{
    vec2 a = clamp(abs(x), 0.0, 1.0);
    return 0.5 + 0.5 * sign(x) * a * (2.0 - a);
}

void main()
{
    // Integrate the glow over one pixel to keep its total brightness as it moves.
    vec2 pixel = inOffset * 2.0;
    vec2 coverage = tent_integral((pixel + 0.5) / 1.5) - tent_integral((pixel - 0.5) / 1.5);
    outColor = vec4(pc.color.rgb, coverage.x * coverage.y);
}
