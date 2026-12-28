#ifndef IBL_COMMON_GLSL
#define IBL_COMMON_GLSL

// IBL bindings (set=3): specular equirect 2D, BRDF LUT, SH UBO, optional background map.
layout(set=3, binding=0) uniform sampler2D iblSpec2D;
layout(set=3, binding=1) uniform sampler2D iblBRDF;
layout(std140, set=3, binding=2) uniform IBL_SH { vec4 sh[9]; } iblSH;
layout(set=3, binding=3) uniform sampler2D iblBackground2D;

// Evaluate diffuse irradiance from 2nd-order SH coefficients (9 coeffs).
// Coefficients are pre-convolved with the Lambert kernel on the CPU.
vec3 sh_eval_irradiance(vec3 n)
{
    // Compressed panoramas (including the bundled BC6H star field) have no
    // CPU-projected SH. Integrate eight equal-area sky patches instead of
    // dropping all diffuse light and leaving only star reflections on the hull.
    if (all(equal(iblSH.sh[0].rgb, vec3(0.0))))
    {
        if (textureSize(iblSpec2D, 0).x == 1) return 3.14159265 * texelFetch(iblSpec2D, ivec2(0), 0).rgb;
        float lod = max(log2(float(textureSize(iblSpec2D, 0).x) / 4.0), 0.0);
        vec3 sum = vec3(0.0);
        float weights = 0.0;
        for (int i = 0; i < 8; ++i)
        {
            vec2 uv = vec2((float(i % 4) + 0.5) * 0.25, i < 4 ? 1.0 / 3.0 : 2.0 / 3.0);
            float phi = (uv.x - 0.5) * 6.28318531;
            vec3 dir = vec3(0.8660254 * cos(phi), i < 4 ? 0.5 : -0.5, 0.8660254 * sin(phi));
            float w = max(dot(n, dir), 0.0);
            sum += w * textureLod(iblSpec2D, uv, lod).rgb;
            weights += w;
        }
        return 3.14159265 * sum / max(weights, 1e-5);
    }
    float x = n.x, y = n.y, z = n.z;
    const float c0 = 0.2820947918;
    const float c1 = 0.4886025119;
    const float c2 = 1.0925484306;
    const float c3 = 0.3153915653;
    const float c4 = 0.5462742153;

    float x2 = x * x;
    float y2 = y * y;
    float z2 = z * z;

    vec3 r = vec3(0.0);
    r += iblSH.sh[0].rgb * c0;
    r += iblSH.sh[1].rgb * (c1 * y);
    r += iblSH.sh[2].rgb * (c1 * z);
    r += iblSH.sh[3].rgb * (c1 * x);
    r += iblSH.sh[4].rgb * (c2 * x * y);
    r += iblSH.sh[5].rgb * (c2 * y * z);
    r += iblSH.sh[6].rgb * (c3 * (3.0 * z2 - 1.0));
    r += iblSH.sh[7].rgb * (c2 * x * z);
    r += iblSH.sh[8].rgb * (c4 * (x2 - y2));
    return r;
}

// Map direction to equirectangular UV (same convention across shaders).
vec2 dir_to_equirect_normalized(vec3 d)
{
    float phi = atan(d.z, d.x);
    float theta = acos(clamp(d.y, -1.0, 1.0));
    // 1/(2*pi) = 0.15915494309, 1/pi = 0.31830988618
    return vec2(phi * 0.15915494309 + 0.5, theta * 0.31830988618);
}

vec2 dir_to_equirect(vec3 d)
{
    return dir_to_equirect_normalized(normalize(d));
}

// Helper for selecting mip LOD from roughness and available levels.
// Prefilter levels are indexed by perceptual roughness, not GGX alpha (r²).
float ibl_lod_from_roughness(float roughness, float levels)
{
    float maxLevel = max(levels - 1.0, 0.0);
    float r = clamp(roughness, 0.0, 1.0);
    return r * maxLevel;
}

// A pixel may cover many bright stars even on a smooth material (normal map
// or curved silhouette). Do not sample a sharper mip than that footprint.
vec3 specular_uv_lod(vec3 reflection, bool covered)
{
    vec2 uv = dir_to_equirect_normalized(reflection);
    vec3 coord = vec3(uv, float(covered));
    vec3 du = dFdxFine(coord), dv = dFdyFine(coord);
    vec2 dx = du.z == 0.0 ? du.xy : vec2(0.0);
    vec2 dy = dv.z == 0.0 ? dv.xy : vec2(0.0);
    dx.x -= round(dx.x);
    dy.x -= round(dy.x);
    vec2 size = vec2(textureSize(iblSpec2D, 0));
    dx *= size;
    dy *= size;
    float pixel_lod = 0.5 * log2(max(1.0, max(dot(dx, dx), dot(dy, dy))));
    return vec3(uv, pixel_lod);
}

vec3 sample_specular_env(vec3 uv_lod, float roughness)
{
    float material_lod = ibl_lod_from_roughness(roughness, float(textureQueryLevels(iblSpec2D)));
    return textureLod(iblSpec2D, uv_lod.xy, max(material_lod, uv_lod.z)).rgb;
}

#endif // IBL_COMMON_GLSL
