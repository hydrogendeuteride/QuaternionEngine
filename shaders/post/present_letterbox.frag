#version 450
#extension GL_GOOGLE_include_directive : require
#include "color_space.glsl"

layout(location=0) in vec2 inUV;
layout(location=0) out vec4 outColor;

layout(set=0, binding=0) uniform sampler2D uSrc;
layout(set=1, binding=0) uniform sampler2D uOverlay;

layout(push_constant) uniform Push
{
    vec2 rect_min;   // normalized (0..1) min corner in swapchain UV space
    vec2 rect_size;  // normalized size in swapchain UV space
    float white;
    float ui_white;
    float peak;
    int mode;        // SwapchainManager::Output
    int has_overlay;
    int encode_srgb;
} pc;

void main()
{
    vec2 uv = inUV;
    vec2 rect_max = pc.rect_min + pc.rect_size;
    // The scene is letterboxed, but the UI covers the whole window.
    vec3 color = vec3(0.0);
    if (all(greaterThan(pc.rect_size, vec2(0.0))) &&
        all(greaterThanEqual(uv, pc.rect_min)) && all(lessThanEqual(uv, rect_max)))
    {
        vec2 local = (uv - pc.rect_min) / pc.rect_size;
        color = textureLod(uSrc, local, 0.0).rgb;
    }
    bool hdr = pc.mode == SCRGB || pc.mode == HDR10;
    if (hdr) color *= pc.white;
    if (pc.has_overlay != 0)
    {
        vec4 ui = texture(uOverlay, uv);
        vec3 straight = clamp(ui.rgb / max(ui.a, 1e-5), 0.0, 1.0);
        color = mix(color, decode_srgb(straight) * (hdr ? pc.ui_white : 1.0), ui.a);
    }
    outColor = vec4(display_color(color, pc.mode, pc.peak, pc.encode_srgb != 0), 1.0);
}
