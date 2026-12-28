#version 450
#extension GL_GOOGLE_include_directive : require
#include "bloom_prefilter.glsl"
#include "color_space.glsl"

layout(location=0) in vec2 inUV;
layout(location=0) out vec4 outColor;

layout(set=0, binding=0) uniform sampler2D uHdr;
layout(set=1, binding=0) uniform sampler2D uBloom;

layout(push_constant) uniform Push
{
    vec4 background; // flat sky RGB and bloom threshold
    float exposure;
    int   mode;
    float bloomIntensity;
    float headroom;
    float shoulder;
    float white;
    int target; // TonemapPass::Target
} pc;

float reinhard(float x)
{
    return x / (1.0 + x);
}

float aces_tonemap(float x)
{
    const float a = 2.51;
    const float b = 0.03;
    const float c = 2.43;
    const float d = 0.59;
    const float e = 0.14;
    return clamp((x*(a*x+b))/(x*(c*x+d)+e), 0.0, 1.0);
}

vec3 half_rgb(vec3 v)
{
    return vec3(unpackHalf2x16(packHalf2x16(v.xy)), unpackHalf2x16(packHalf2x16(v.zz)).x);
}

void main()
{
    vec3 hdr = texture(uHdr, inUV).rgb;
    if (pc.bloomIntensity > 0.0)
        hdr += texture(uBloom, inUV).rgb * pc.bloomIntensity;

    if (pc.headroom > 0.0 && any(greaterThan(pc.background.rgb, vec3(0.0))))
    {
        // Match the FP16 sky and subtract its uniform bloom contribution.
        vec3 sky = half_rgb(pc.background.rgb);
        hdr -= sky + half_rgb(bloom_prefilter(sky, pc.background.a)) * pc.bloomIntensity;
    }

    // Preserve chromaticity, including negative extended-sRGB components.
    vec3 rgb = clamp(hdr * max(pc.exposure, 0.0001), -1e12, 1e12);
    float Y = dot(rgb, vec3(0.2126729, 0.7151522, 0.0721750));
    if (Y <= 0.0)
    {
        outColor = vec4(0.0, 0.0, 0.0, 1.0);
        return;
    }

    const float knee = 0.75;
    float mapped = Y;
    if (pc.headroom <= 0.0)
        mapped = pc.mode == 1 ? aces_tonemap(Y) : reinhard(Y);
    else if (Y > knee)
    {
        float range = max(pc.headroom - knee, 0.001);
        float x = (Y - knee) / range;
        mapped = knee + range * x / pow(1.0 + pow(x, pc.shoulder), 1.0 / pc.shoulder);
    }

    rgb *= mapped / Y;
    if (pc.target == 1) // sRGB capture
        rgb = display_color(rgb, 0, 1.0, true);
    else if (pc.target == 2) // BT.709 video
    {
        rgb = display_color(rgb, 0, 1.0, false);
        rgb = mix(1.099 * pow(rgb, vec3(0.45)) - 0.099, 4.5 * rgb, lessThan(rgb, vec3(0.018)));
    }
    else if (pc.target == 3) // BT.2020 PQ video
        rgb = display_color(rgb * pc.white, HDR10, pc.white * pc.headroom, false);

    outColor = vec4(rgb, 1.0);
}
