//Why RT: Because CSM is shit

#version 460
#extension GL_GOOGLE_include_directive : require
#extension GL_EXT_ray_query : require
#include "input_structures.glsl"
#include "ibl_common.glsl"
#include "lighting_common.glsl"
#include "planet_shadow.glsl"
#include "planet_shine.glsl"
#include "planet_gbuffer_payload.glsl"

layout(location=0) in vec2 inUV;
layout(location=0) out vec4 outColor;

layout(set=1, binding=0) uniform sampler2D posTex;
layout(set=1, binding=1) uniform sampler2D normalTex;
layout(set=1, binding=2) uniform sampler2D albedoTex;
layout(set=1, binding=3) uniform sampler2D extraTex;
layout(set=2, binding=0) uniform sampler2D shadowTex[4];
layout(set=4, binding=0) uniform sampler2D spotShadowTex[MAX_SHADOWED_SPOT_LIGHTS];
layout(set=5, binding=0) uniform sampler2D pointShadowTex[MAX_POINT_SHADOW_FACES];
// TLAS for ray query (optional, guarded by sceneData.rtOptions.x)

#ifdef GL_EXT_ray_query
layout(set=0, binding=1) uniform accelerationStructureEXT topLevelAS;
#endif

// Tunables for shadow quality and blending
// Split smoothing width as a fraction of each camera-depth cascade range.
const float SHADOW_SPLIT_BLEND_FRACTION = 0.08;
// Base PCF radius in texels for cascade 0; higher cascades scale this up slightly.
const float SHADOW_PCF_BASE_RADIUS = 1.05;
// Additional per-cascade radius scale for coarser cascades (0..1 factor added across levels)
const float SHADOW_PCF_CASCADE_GAIN = 2.0;// extra radius at far end
// Receiver normal-based offset to reduce acne (in local units)
const float SHADOW_NORMAL_OFFSET = 0.0015;
// Scale for receiver-plane depth bias term (tweak if over/under biased)
const float SHADOW_RPDB_SCALE = 1.0;
const float SHADOW_SLOPE_BIAS = 0.00035;
// Minimum clamp to keep a tiny bias even on perpendicular receivers
const float SHADOW_MIN_BIAS = 1e-5;
// Ray query safety params
const float SHADOW_RAY_TMIN = 0.02;// start a bit away from the surface
const float SHADOW_RAY_ORIGIN_BIAS = 0.01;// local units
// Skip RT punctual shadow queries for lights with negligible BRDF contribution.
// This avoids firing rays for back-facing/distant lights that evaluate to ~0.
const float PUNCTUAL_RT_SHADOW_MIN_LUMA = 1e-4;

float luminance(vec3 c)
{
    return dot(max(c, vec3(0.0)), vec3(0.2126, 0.7152, 0.0722));
}

// Estimate the float ULP scale at this local position magnitude, used to keep
// ray bias and tMin effective even when render-local coordinates are very large.
float local_pos_ulp(vec3 p)
{
    float m = max(max(abs(p.x), abs(p.y)), abs(p.z));
    // For IEEE-754 float, relative precision is ~2^-23 (~1.192e-7). Clamp to a small baseline to avoid tiny values near the origin.
    return max(1e-4, m * 1.1920929e-7);
}

float shadow_ray_origin_bias(vec3 p)
{
    return max(SHADOW_RAY_ORIGIN_BIAS, local_pos_ulp(p) * 8.0);
}

float shadow_ray_tmin(vec3 p)
{
    return max(SHADOW_RAY_TMIN, local_pos_ulp(p) * 16.0);
}

vec3 getCameraLocalPosition()   // Derived from sceneData.view (render-local coordinates).
{
    // view = [ R^T  -R^T*C ]
    //        [ 0       1   ]
    // => C = -R * T, where T is view[3].xyz and R = transpose(mat3(view))
    mat3 rotT = mat3(sceneData.view);
    mat3 rot  = transpose(rotT);
    vec3 T    = sceneData.view[3].xyz;
    return -rot * T;
}

float hash12(vec2 p)
{
    vec3 p3 = fract(vec3(p.xyx) * 0.1031);
    p3 += dot(p3, p3.yzx + 33.33); return fract((p3.x + p3.y) * p3.z);
}

const vec2 POISSON_16[16] = vec2[16](
vec2(0.2852, -0.1883), vec2(-0.1464, 0.2591),
vec2(-0.3651, -0.0974), vec2(0.0901, 0.3807),
vec2(0.4740, 0.0679), vec2(-0.0512, -0.4466),
vec2(-0.4497, 0.1673), vec2(0.3347, 0.3211),
vec2(0.1948, -0.4196), vec2(-0.2919, -0.3291),
vec2(-0.0763, 0.4661), vec2(0.4421, -0.2217),
vec2(0.0281, -0.2468), vec2(-0.2104, 0.0573),
vec2(0.1197, 0.0779), vec2(-0.0905, -0.1203)
);

// Precomputed per-tap weights: w = 1 - smoothstep(0, 0.65, length(POISSON_16[i])).
// (Rotation preserves length, so these are invariant.)
const float POISSON_16_WEIGHT[16] = float[16](
0.46137072, 0.56308092, 0.37907144, 0.34930667,
0.17150249, 0.22669642, 0.16976301, 0.19912809,
0.20140948, 0.24589236, 0.18334537, 0.14418702,
0.67350789, 0.73787198, 0.87638682, 0.86392944
);

float fetchCascadeDepthTexel(uint ci, ivec2 p, ivec2 dim)
{
    if (p.x < 0 || p.y < 0 || p.x >= dim.x || p.y >= dim.y)
    {
        return 1.0;
    }
    return texelFetch(shadowTex[ci], p, 0).r;
}

float sampleCascadeCompare(uint ci, vec2 uv, float compareDepth)
{
    ivec2 dim = textureSize(shadowTex[ci], 0);
    if (dim.x <= 0 || dim.y <= 0)
    {
        return 1.0;
    }

    vec2 p = uv * vec2(dim) - vec2(0.5);
    ivec2 p0 = ivec2(floor(p));
    vec2 f = fract(p);

    float s00 = step(compareDepth, fetchCascadeDepthTexel(ci, p0, dim));
    float s10 = step(compareDepth, fetchCascadeDepthTexel(ci, p0 + ivec2(1, 0), dim));
    float s01 = step(compareDepth, fetchCascadeDepthTexel(ci, p0 + ivec2(0, 1), dim));
    float s11 = step(compareDepth, fetchCascadeDepthTexel(ci, p0 + ivec2(1, 1), dim));

    return mix(mix(s00, s10, f.x), mix(s01, s11, f.x), f.y);
}

vec3 shadowReceiverNormal(vec3 localPos, vec3 shadingN)
{
    vec3 dx = dFdx(localPos);
    vec3 dy = dFdy(localPos);
    vec3 ng = cross(dx, dy);
    float len2 = dot(ng, ng);
    if (len2 <= 1.0e-12)
    {
        return shadingN;
    }

    ng *= inversesqrt(len2);
    return (dot(ng, shadingN) < 0.0) ? -ng : ng;
}

// Compute primary cascade and an optional neighbor for cross-fade near borders
struct CascadeMix { uint i0; uint i1; float w1; };

bool insideCascade(uint ci, vec3 localPos)
{
    vec4 lclip = sceneData.lightViewProjCascades[ci] * vec4(localPos, 1.0);
    vec3 ndc = lclip.xyz / max(lclip.w, 1e-6);
    return abs(ndc.x) <= 1.0 && abs(ndc.y) <= 1.0 && ndc.z >= 0.0 && ndc.z <= 1.0;
}

CascadeMix computeCascadeMix(vec3 localPos)
{
    float depth = max(-(sceneData.view * vec4(localPos, 1.0)).z, 0.0);
    uint primary = 0u;
    if (depth > sceneData.cascadeSplitsView.x)
    {
        primary = (depth <= sceneData.cascadeSplitsView.y) ? 1u :
        ((depth <= sceneData.cascadeSplitsView.z) ? 2u : 3u);
    }

    if (!insideCascade(primary, localPos))
    {
        for (uint i = primary + 1u; i < 4u; ++i)
        {
            if (insideCascade(i, localPos))
            {
                primary = i;
                break;
            }
        }
    }

    CascadeMix cm; cm.i0 = primary; cm.i1 = primary; cm.w1 = 0.0;

    if (primary < 3u)
    {
        float split0 = (primary == 0u) ? 0.0 : sceneData.cascadeSplitsView[int(primary) - 1];
        float split1 = sceneData.cascadeSplitsView[int(primary)];
        float band = max(0.5, (split1 - split0) * SHADOW_SPLIT_BLEND_FRACTION);
        float t = clamp((depth - (split1 - band)) / band, 0.0, 1.0);
        float w = smoothstep(0.0, 1.0, t);

        if (w > 0.0)
        {
            uint neighbor = primary + 1u;
            if (insideCascade(neighbor, localPos))
            {
                cm.i1 = neighbor;
                cm.w1 = w;
            }
        }
    }

    return cm;
}

// Compute receiver-plane depth gradient dz/duv using derivatives of shadow NDC
// Reference: Akenine-Möller et al., "Receiver Plane Depth Bias" (PCF-friendly)
vec2 receiverPlaneDepthGradient(vec3 ndc, vec3 dndc_dx, vec3 dndc_dy)
{
    // Convert XY to shadow map UV derivatives (ndc -> uv: u = 0.5*x + 0.5)
    vec2 duv_dx = 0.5 * dndc_dx.xy;
    vec2 duv_dy = 0.5 * dndc_dy.xy;

    // Build Jacobian J = [du/dx du/dy; dv/dx dv/dy] (column-major)
    mat2 J = mat2(duv_dx.x, duv_dy.x,
    duv_dx.y, duv_dy.y);

    // Depth derivatives w.r.t screen pixels
    vec2 dz_dxdy = vec2(dndc_dx.z, dndc_dy.z);

    // Invert J to obtain dz/du and dz/dv. Guard against near-singular Jacobian.
    float det = J[0][0] * J[1][1] - J[1][0] * J[0][1];
    if (abs(det) < 1e-8)
    {
        // Degenerate mapping; return zero gradient so only slope/const bias applies
        return vec2(0.0);
    }

    // Manual inverse for stability/perf on some drivers
    mat2 invJ = (1.0 / det) * mat2(J[1][1], -J[0][1],
    -J[1][0], J[0][0]);
    return invJ * dz_dxdy;// (dz/du, dz/dv)
}

float sampleCascadeShadow(uint ci, vec3 localPos, vec3 N, vec3 L)
{
    mat4 lightMat = sceneData.lightViewProjCascades[ci];

    vec4 lclip = lightMat * vec4(localPos, 1.0);
    vec3 ndc  = lclip.xyz / lclip.w;
    vec2 suv  = ndc.xy * 0.5 + 0.5;

    if (any(lessThan(suv, vec2(0.0))) || any(greaterThan(suv, vec2(1.0))) ||
        ndc.z < 0.0 || ndc.z > 1.0)
    return 1.0;

    float current = clamp(ndc.z, 0.0, 1.0);

    // Slope-based tiny baseline bias (cheap safety net)
    float NoL       = max(dot(N, L), 0.0);
    float slopeBias = max(SHADOW_SLOPE_BIAS * (1.0 - NoL), SHADOW_MIN_BIAS);
    float currentBias = current - slopeBias;

    // Receiver-plane depth gradient in shadow UV space
    vec3 dndc_dx = dFdx(ndc);
    vec3 dndc_dy = dFdy(ndc);
    vec2 dz_duv  = receiverPlaneDepthGradient(ndc, dndc_dx, dndc_dy);
    vec2 abs_dz_duv = abs(dz_duv) * SHADOW_RPDB_SCALE;

    ivec2 dim       = textureSize(shadowTex[ci], 0);
    vec2  texelSize = 1.0 / vec2(dim);

    float baseRadius = SHADOW_PCF_BASE_RADIUS;
    float radius     = mix(baseRadius, baseRadius + SHADOW_PCF_CASCADE_GAIN, float(ci) / 3.0);

    int tile = int(mod(gl_FragCoord.x, 4.0)) + int(mod(gl_FragCoord.y, 4.0)) * 4;
    float ang = float((tile * 5) % 16) * 0.3926990817;
    vec2  r   = vec2(cos(ang), sin(ang));
    mat2  rot = mat2(r.x, -r.y, r.y, r.x);

    const int TAP_COUNT = 16;
    float visible = 0.0;
    float wsum    = 0.0;

    for (int i = 0; i < TAP_COUNT; ++i)
    {
        vec2  pu   = rot * POISSON_16[i];
        vec2  off  = pu * radius * texelSize;// uv-space offset of this tap

        float w    = POISSON_16_WEIGHT[i];

        // Receiver-plane depth bias: conservative depth delta over this tap's offset
        // Approximate |Δz| ≈ |dz/du|*|Δu| + |dz/dv|*|Δv|
        float rpdb = dot(abs_dz_duv, abs(off));

        float vis  = sampleCascadeCompare(ci, suv + off, currentBias - rpdb);

        visible += vis * w;
        wsum    += w;
    }

    float visibility = (wsum > 0.0) ? (visible / wsum) : 1.0;
    return visibility;
}

float calcShadowVisibility(vec3 localPos, vec3 N, vec3 L, bool forceClipmapShadows)
{
    float minVis = clamp(sceneData.shadowTuning.x, 0.0, 1.0);

    // Early out: shadows are globally disabled.
    if (sceneData.rtParams.y <= 0.0)
    {
        return 1.0;
    }

    vec3 wp = localPos + N * SHADOW_NORMAL_OFFSET * (0.5 + 0.5 * (1.0 - max(dot(N, L), 0.0)));
    float planetVis = planet_analytic_shadow_visibility(wp, L);
    if (planetVis <= 0.0)
    {
        return minVis;
    }

    // RT-only mode: by default cast a ray and skip clipmap sampling entirely.
    // Some materials (e.g. planet terrain) opt into clipmap sampling to get stable
    // near-range shadows without requiring planet geometry in the TLAS.
    if (sceneData.rtOptions.z == 2u)
    {
        if (forceClipmapShadows)
        {
            CascadeMix cm = computeCascadeMix(wp);
            float v0 = sampleCascadeShadow(cm.i0, wp, N, L);
            if (cm.w1 <= 0.0)
            {
                return max(minVis, min(planetVis, v0));
            }
            float v1 = sampleCascadeShadow(cm.i1, wp, N, L);
            float vis = mix(v0, v1, clamp(cm.w1, 0.0, 1.0));
            return max(minVis, min(planetVis, vis));
        }

        #ifdef GL_EXT_ray_query
        float farR = max(max(sceneData.cascadeSplitsView.x, sceneData.cascadeSplitsView.y),
        max(sceneData.cascadeSplitsView.z, sceneData.cascadeSplitsView.w));
        float originBias = shadow_ray_origin_bias(wp);
        float tmin = shadow_ray_tmin(wp);
        rayQueryEXT rq;
        rayQueryInitializeEXT(rq, topLevelAS, gl_RayFlagsTerminateOnFirstHitEXT | gl_RayFlagsOpaqueEXT,
        0xFF, wp + N * originBias, tmin, L, farR);
        while (rayQueryProceedEXT(rq)) { }
        bool hit = (rayQueryGetIntersectionTypeEXT(rq, true) != gl_RayQueryCommittedIntersectionNoneEXT);
        return max(minVis, min(planetVis, hit ? 0.0 : 1.0));
        #else
        // Fallback to clipmap PCF if ray query is not available at compile time
        return max(minVis, min(planetVis, sampleCascadeShadow(0u, wp, N, L)));
        #endif
    }

    CascadeMix cm = computeCascadeMix(wp);
    float v0 = sampleCascadeShadow(cm.i0, wp, N, L);
    if (cm.w1 <= 0.0)
    {
        // Hybrid ray query assist (terminate-on-first-hit along -L)
        #ifdef GL_EXT_ray_query
        if (sceneData.rtOptions.x == 1u)
        {
            float NoL = max(dot(N, L), 0.0);
            uint mask = sceneData.rtOptions.y;
            bool cascadeEnabled = ((mask >> cm.i0) & 1u) == 1u;
            if (cascadeEnabled && NoL < sceneData.rtParams.x)
            {
                float maxT = sceneData.cascadeSplitsView[cm.i0];
                float originBias = shadow_ray_origin_bias(wp);
                float tmin = shadow_ray_tmin(wp);
                rayQueryEXT rq;
                // tmin: small offset to avoid self-hits
                rayQueryInitializeEXT(rq, topLevelAS, gl_RayFlagsTerminateOnFirstHitEXT | gl_RayFlagsOpaqueEXT,
                0xFF, wp + N * originBias, tmin, L, maxT);
                bool hit = false;
                while (rayQueryProceedEXT(rq)) { }
                hit = (rayQueryGetIntersectionTypeEXT(rq, true) != gl_RayQueryCommittedIntersectionNoneEXT);
                if (hit) v0 = min(v0, 0.0);
            }
        }
        #endif
        return max(minVis, min(planetVis, v0));
    }

    float v1 = sampleCascadeShadow(cm.i1, wp, N, L);
    float vis = mix(v0, v1, clamp(cm.w1, 0.0, 1.0));
    // Hybrid assist across blended border: take min if a ray hits in either cascade
    #ifdef GL_EXT_ray_query
    if (sceneData.rtOptions.x == 1u)
    {
        float NoL = max(dot(N, L), 0.0);
        uint mask = sceneData.rtOptions.y;
        bool e0 = ((mask >> cm.i0) & 1u) == 1u;
        bool e1 = ((mask >> cm.i1) & 1u) == 1u;
        if (NoL < sceneData.rtParams.x && (e0 || e1))
        {
            float maxT0 = sceneData.cascadeSplitsView[cm.i0];
            float maxT1 = sceneData.cascadeSplitsView[cm.i1];
            float maxT = max(maxT0, maxT1);
            float originBias = shadow_ray_origin_bias(wp);
            float tmin = shadow_ray_tmin(wp);
            rayQueryEXT rq;
            rayQueryInitializeEXT(rq, topLevelAS, gl_RayFlagsTerminateOnFirstHitEXT | gl_RayFlagsOpaqueEXT,
            0xFF, wp + N * originBias, tmin, L, maxT);
            while (rayQueryProceedEXT(rq)) { }
            bool hit = (rayQueryGetIntersectionTypeEXT(rq, true) != gl_RayQueryCommittedIntersectionNoneEXT);
            if (hit) vis = min(vis, 0.0);
        }
    }
    #endif
    return max(minVis, min(planetVis, vis));
}

#include "punctual_shadow_common.glsl"

#include "cloud_shadow.glsl"

void main(){
    vec4 posSample = texture(posTex, inUV);
    bool covered = posSample.w != 0.0;
    vec3 pos = posSample.xyz;
    bool isPlanet = decode_planet_gbuffer_is_planet(posSample.w);
    bool forceClipmapShadows = isPlanet && (sceneData.rtParams.z > 0.5);
    vec4 normalSample = texture(normalTex, inUV);
    vec3 N = covered ? normalize(normalSample.xyz) : vec3(0.0, 0.0, 1.0);
    vec3 camLocal = getCameraLocalPosition();
    vec3 V = covered ? normalize(camLocal - pos) : N;
    // Compute screen derivatives while all four lanes of the quad are active.
    vec3 specular = specular_uv_lod(reflect(-V, N), covered);
    vec3 Ns = shadowReceiverNormal(pos, N);
    if (!covered)
    {
        outColor = vec4(0.0);
        return;
    }

    float roughness = clamp(normalSample.w, 0.04, 1.0);

    vec4 albedoSample = texture(albedoTex, inUV);
    vec3 albedo = albedoSample.rgb;
    float metallic = clamp(albedoSample.a, 0.0, 1.0);

    vec4 extraSample = texture(extraTex, inUV);
    float ao = extraSample.x;
    vec3 emissive = extraSample.yzw;

    vec3 Lsun = sunlight_direction_at(pos);

    // Planet night emission: only show emission on the dark side of planet surfaces
    float oceanMask = decode_planet_gbuffer_water_mask(posSample.w);
    float terrainSunVis = decode_planet_gbuffer_terrain_sun_vis(posSample.w);
    if (isPlanet)
    {
        float NdotL = max(dot(N, Lsun), 0.0);
        float nightFactor = 1.0 - smoothstep(0.0, 0.15, NdotL);
        float emissiveLuma = dot(emissive, vec3(0.2126, 0.7152, 0.0722));
        float brightMask = smoothstep(0.08, 0.30, emissiveLuma);
        emissive *= nightFactor * brightMask;
    }
    float sunVis = calcShadowVisibility(pos, Ns, Lsun, forceClipmapShadows);
    vec3 sunBRDF = evaluate_brdf(N, V, Lsun, albedo, roughness, metallic);
    float solarScale = sunlight_irradiance_scale(pos);
    vec3 sunlight = sceneData.sunlightColor.rgb * (sceneData.sunlightColor.a * solarScale);
    vec3 sunTransmission = vec3(1.0);
    vec3 skyLight = vec3(0.0);
    bool hasSkyLight = isPlanet && atmosphere_terrain_light(pos, N, Lsun, sunTransmission, skyLight);
    // Atmospheres of eclipsing bodies refract reddened sunlight into their shadows.
    vec3 sunReach = min(vec3(sunVis) + planet_umbra_light(pos, Lsun), vec3(1.0));
    vec3 direct = sunBRDF * sunlight * sunTransmission * sunReach * terrainSunVis * cloud_shadow_visibility(pos);
    direct += planet_shine(pos, N, V, albedo, roughness, metallic, isPlanet) * sunlight * ao;

    uint punctualMode = sceneData.punctualShadowConfig.x;
    bool punctualMapEnabled = (punctualMode == 1u) || (punctualMode == 3u);
    bool punctualRTEnabled = (punctualMode == 2u) || (punctualMode == 3u);
    uint rtSpotBudget = sceneData.punctualShadowRtBudget.x;
    uint rtPointBudget = sceneData.punctualShadowRtBudget.y;

    // ---------------------------- //
    // point light
    uint pointCount = sceneData.lightCounts.x;
    for (uint i = 0u; i < pointCount; ++i)
    {
        vec3 contrib = eval_point_light(sceneData.punctualLights[i], pos, N, V, albedo, roughness, metallic);
        float contribLuma = luminance(contrib);
        vec3 lightPos = sceneData.punctualLights[i].position_radius.xyz;
        vec3 contribBeforeShadow = contrib;

        if (punctualMapEnabled && i < sceneData.punctualShadowConfig.z)
        {
            float vis = sample_point_shadow_visibility(i, lightPos, pos, N);
            contrib *= vis;
            contribLuma = luminance(contrib);
        }

        // Optional RT shadow for punctual lights (RT-only or hybrid mode)
        #ifdef GL_EXT_ray_query
        if (punctualRTEnabled && i < rtPointBudget && contribLuma > PUNCTUAL_RT_SHADOW_MIN_LUMA)
        {
            vec3 toL = lightPos - pos;
            float maxT = length(toL);
            if (maxT > 0.01)
            {
                vec3 dir = toL / maxT;
                bool shouldTrace = true;
                if (punctualMode == 3u)
                {
                    float NoL = max(dot(N, dir), 0.0);
                    shouldTrace = (NoL < sceneData.punctualShadowParams.x);
                }
                if (!shouldTrace)
                {
                    direct += contrib;
                    continue;
                }

                float originBias = shadow_ray_origin_bias(pos);
                float tmin = shadow_ray_tmin(pos);
                vec3 origin = pos + N * originBias;

                rayQueryEXT rq;
                rayQueryInitializeEXT(
                    rq,
                    topLevelAS,
                    gl_RayFlagsTerminateOnFirstHitEXT | gl_RayFlagsOpaqueEXT,
                    0xFF,
                    origin,
                    tmin,
                    dir,
                    maxT
                );
                while (rayQueryProceedEXT(rq)) { }
                bool hit = (rayQueryGetIntersectionTypeEXT(rq, true) != gl_RayQueryCommittedIntersectionNoneEXT);
                if (hit)
                {
                    contrib = vec3(0.0);
                }
                else if (punctualMode == 3u)
                {
                    // RT says lit - override shadow map false-shadows
                    contrib = contribBeforeShadow;
                }
            }
        }
        #endif

        direct += contrib;
    }

    // ------------------------------ //
    // spot light
    uint spotCount = sceneData.lightCounts.y;
    for (uint i = 0u; i < spotCount; ++i)
    {
        vec3 contrib = eval_spot_light(sceneData.spotLights[i], pos, N, V, albedo, roughness, metallic);
        float contribLuma = luminance(contrib);
        vec3 lightPos = sceneData.spotLights[i].position_radius.xyz;
        vec3 contribBeforeShadow = contrib;

        if (punctualMapEnabled && i < sceneData.punctualShadowConfig.y)
        {
            float vis = sample_spot_shadow_visibility(i, pos, N);
            contrib *= vis;
            contribLuma = luminance(contrib);
        }

        // Optional RT shadow for punctual lights (RT-only or hybrid mode)
        #ifdef GL_EXT_ray_query
        if (punctualRTEnabled && i < rtSpotBudget && contribLuma > PUNCTUAL_RT_SHADOW_MIN_LUMA)
        {
            vec3 toL = lightPos - pos;
            float maxT = length(toL);
            if (maxT > 0.01)
            {
                vec3 L = toL / maxT;
                vec3 dir = sceneData.spotLights[i].direction_cos_outer.xyz;
                float cosTheta = dot(-L, dir);
                if (cosTheta > sceneData.spotLights[i].direction_cos_outer.w)
                {
                    bool shouldTrace = true;
                    if (punctualMode == 3u)
                    {
                        float NoL = max(dot(N, L), 0.0);
                        shouldTrace = (NoL < sceneData.punctualShadowParams.x);
                    }
                    if (!shouldTrace)
                    {
                        direct += contrib;
                        continue;
                    }

                    float originBias = shadow_ray_origin_bias(pos);
                    float tmin = shadow_ray_tmin(pos);
                    vec3 origin = pos + N * originBias;

                    rayQueryEXT rq;
                    rayQueryInitializeEXT(
                        rq,
                        topLevelAS,
                        gl_RayFlagsTerminateOnFirstHitEXT | gl_RayFlagsOpaqueEXT,
                        0xFF,
                        origin,
                        tmin,
                        L,
                        maxT
                    );
                    while (rayQueryProceedEXT(rq)) { }
                    bool hit = (rayQueryGetIntersectionTypeEXT(rq, true) != gl_RayQueryCommittedIntersectionNoneEXT);
                    if (hit)
                    {
                        contrib = vec3(0.0);
                    }
                    else if (punctualMode == 3u)
                    {
                        // RT says lit - override shadow map false-shadows
                        contrib = contribBeforeShadow;
                    }
                }
            }
        }
        #endif

        direct += contrib;
    }

    // Image-Based Lighting: split-sum approximation
    float NdotV = max(dot(N, V), 0.0);
    vec3 prefiltered = sample_specular_env(specular, roughness);
    vec2 brdf = texture(iblBRDF, vec2(NdotV, roughness)).rg;
    vec3 F0 = mix(vec3(0.04), albedo, metallic);
    vec3 specIBL = prefiltered * (F0 * brdf.x + brdf.y);
    vec3 diffIBL = (1.0 - metallic) * albedo * (sh_eval_irradiance(N) / 3.14159265);
    float iblWeight = 1.0 - oceanMask;
    float planetIndirectFactor = 1.0;
    if (isPlanet)
    {
        float sunFacing = dot(N, Lsun);
        float dayBlend = smoothstep(-0.08, 0.16, sunFacing);
        planetIndirectFactor = mix(0.05, 1.0, dayBlend) * solarScale;
    }

    vec3 indirect = (diffIBL + specIBL) * iblWeight * planetIndirectFactor;
    if (hasSkyLight)
    {
        indirect = albedo * (1.0 - metallic) * sunlight * skyLight * iblWeight;
    }
    vec3 color = direct + indirect * ao + emissive;

    outColor = vec4(color, 1.0);
}
