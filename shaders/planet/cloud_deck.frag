#version 450
#extension GL_GOOGLE_include_directive : require
#include "planet_gbuffer_payload.glsl"

layout(set = 1, binding = 0) uniform sampler2D cloudFace;
layout(push_constant) uniform DeckPush
{
    vec4 center_radius;
    vec4 rotation;
    float polar_scale;
    float opacity;
    int face;
    uint object_id;
} pc;
layout(location = 0) in vec2 uv;
layout(location = 1) in vec3 pos;
layout(location = 2) in vec3 normal;
layout(location = 0) out vec4 outPos;
layout(location = 1) out vec4 outNormal;
layout(location = 2) out vec4 outAlbedo;
layout(location = 3) out uint outID;
layout(location = 4) out vec4 outExtra;

void main()
{
    vec3 color = texture(cloudFace, uv).rgb;
    float threshold = fract(52.9829189 * fract(dot(gl_FragCoord.xy, vec2(0.06711056, 0.00583715))));
    if (pc.opacity <= threshold) discard;
    outPos = vec4(pos, encode_planet_gbuffer_pos_w(1.0, 0.0, 1.0));
    outNormal = vec4(normalize(normal), 1.0);
    outAlbedo = vec4(color, 0.0);
    outID = pc.object_id;
    outExtra = vec4(1.0, 0.0, 0.0, 0.0);
}
