#version 450
#extension GL_GOOGLE_include_directive : require
#include "bloom_prefilter.glsl"

layout(location=0) in vec2 uv;
layout(location=0) out vec4 color;
layout(set=0, binding=0) uniform sampler2D source;
layout(set=1, binding=0) uniform sampler2D detail;
layout(push_constant) uniform Bloom {
    float threshold;
    int phase; // 0 prefilter, 1 reduce, 2 expand
} pc;

vec3 sample_light(vec2 p)
{
    vec3 c = texture(source, p).rgb;
    if (pc.phase != 0) return c;

    return bloom_prefilter(c, pc.threshold);
}

void main()
{
    vec2 t = 1.0 / vec2(textureSize(source, 0));
    vec2 d = t * (pc.phase == 2 ? 0.75 : 0.5);
    vec3 glow = 0.25 * (sample_light(uv + d) + sample_light(uv - d)
                     + sample_light(uv + vec2(d.x, -d.y)) + sample_light(uv + vec2(-d.x, d.y)));
    if (pc.phase == 2)
        glow = mix(texture(detail, uv).rgb, glow, 0.68);
    color = vec4(glow, 1.0);
}
