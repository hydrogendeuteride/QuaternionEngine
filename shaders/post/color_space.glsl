#include "hdr10.glsl"

const int SCRGB = 1;
const int HDR10 = 2;
const int DISPLAY_P3 = 3;
const mat3 to_p3 = mat3(0.822462, 0.033194, 0.017083,
                        0.177538, 0.966806, 0.072397,
                        0.000000, 0.000000, 0.910520);

vec3 decode_srgb(vec3 x)
{
    return mix(pow((x + 0.055) / 1.055, vec3(2.4)), x / 12.92, lessThanEqual(x, vec3(0.04045)));
}

vec3 encode_srgb(vec3 x)
{
    return mix(1.055 * pow(x, vec3(1.0 / 2.4)) - 0.055, 12.92 * x, lessThanEqual(x, vec3(0.0031308)));
}

// Move out-of-gamut colors toward neutral at the same luminance.
vec3 fit_gamut(vec3 rgb, float Y)
{
    float low = min(rgb.r, min(rgb.g, rgb.b));
    if (low < 0.0)
        rgb = mix(vec3(Y), rgb, Y / (Y - low));
    return max(rgb, 0.0);
}

vec3 display_color(vec3 rgb, int mode, float peak, bool encode)
{
    float Y = max(dot(rgb, vec3(0.2126729, 0.7151522, 0.0721750)), 0.0);
    if (mode == SCRGB || mode == HDR10)
    {
        // Match highlight limits in BT.2020. scRGB can carry signed channels.
        vec3 wide = to2020 * rgb;
        float scale = peak / max(peak, max(wide.r, max(wide.g, wide.b)));
        if (mode == SCRGB) return rgb * (scale / 80.0);
        return hdr10(fit_gamut(wide, Y) * scale);
    }

    vec3 color = fit_gamut(mode == DISPLAY_P3 ? to_p3 * rgb : rgb, Y);
    float high = max(color.r, max(color.g, color.b));
    if (high > 1.0)
    {
        Y = min(Y, 1.0);
        color = mix(vec3(Y), color, (1.0 - Y) / (high - Y));
    }
    return encode ? encode_srgb(color) : color;
}
