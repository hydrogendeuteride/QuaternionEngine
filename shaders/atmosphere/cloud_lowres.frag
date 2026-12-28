#version 460
#extension GL_GOOGLE_include_directive : require

#include "input_structures.glsl"

layout(location = 0) in vec2 inUV;
layout(location = 1) in vec3 inWorldRay;
layout(location = 2) flat in vec3 inCamLocal;

layout(location = 0) out vec4 outCloudLighting;
layout(location = 1) out vec4 outCloudSegment;
layout(location = 2) out float outCloudDepth;

layout(set = 1, binding = 0) uniform sampler2D posTex;
layout(set = 1, binding = 1) uniform sampler2D transmittanceLut;
layout(set = 1, binding = 2) uniform sampler2D cloudOverlayTex;
layout(set = 1, binding = 3) uniform sampler2D cloudNoiseTex;
layout(set = 1, binding = 4) uniform sampler3D cloudNoiseTex3D;
layout(set = 1, binding = 5) uniform sampler3D jitterNoiseTex;
layout(set = 1, binding = 6) uniform sampler2D planetHeightTexPX;
layout(set = 1, binding = 7) uniform sampler2D planetHeightTexNX;
layout(set = 1, binding = 8) uniform sampler2D planetHeightTexPY;
layout(set = 1, binding = 9) uniform sampler2D planetHeightTexNY;
layout(set = 1, binding = 10) uniform sampler2D planetHeightTexPZ;
layout(set = 1, binding = 11) uniform sampler2D planetHeightTexNZ;

layout(set = 1, binding = 13) uniform sampler2D cloudFacePX;
layout(set = 1, binding = 14) uniform sampler2D cloudFaceNX;
layout(set = 1, binding = 15) uniform sampler2D cloudFacePY;
layout(set = 1, binding = 16) uniform sampler2D cloudFaceNY;
layout(set = 1, binding = 17) uniform sampler2D cloudFacePZ;
layout(set = 1, binding = 18) uniform sampler2D cloudFaceNZ;

layout(push_constant) uniform AtmospherePush
{
    vec4 planet_center_radius;
    vec4 atmosphere_params;
    vec4 beta_rayleigh;
    vec4 beta_mie;
    vec4 jitter_params;
    vec4 terrain_params; // xy: terrain, z: blue Mie g, w: cloud type bias
    vec4 cloud_layer;
    vec4 cloud_params;
    vec4 cloud_animation; // xy: evolution periods, z: step scale, w: twilight glow reduction
    vec4 cloud_optics;   // rgb: lighting tint, w: extinction (1/m)
    ivec4 misc;
    vec4 body_to_world;
    vec4 detached_haze;
    vec4 body_shape; // xyz: unit pole, w: polar / equatorial radius
    vec4 haze_band;  // xy: |sin latitude| where the polar haze starts and saturates, z: equator share
} pc;

#include "atmosphere/include/body_shape.glsl"

#define CLOUD_FEATURES_SET 1
#define CLOUD_FEATURES_BINDING 12
#include "atmosphere/include/common.glsl"

const float CLOUD_LOWRES_PREGAP_STEP_SCALE = 0.35;
const int CLOUD_LOWRES_PREGAP_MAX_STEPS = 8;
const int CLOUD_LOWRES_CLOUD_STEP_MIN = 3;

// Use the same body-fixed photograph as the distant shell. Direction gradients
// stay continuous at face boundaries when selecting a mip for the scattered light.
vec3 cloud_deck_color(vec3 radial)
{
    vec3 dir = normalize(world_to_body(pc.body_to_world, radial));
    int face;
    vec2 uv;
    cubesphere_direction_to_face_uv(dir, face, uv);
    float major = max(max(abs(dir.x), abs(dir.y)), abs(dir.z));
    float footprint = max(length(dFdx(dir)), length(dFdy(dir))) / (2.0 * major * major);
    float lod = log2(max(1.0, footprint * float(textureSize(cloudFacePX, 0).x)));
    switch (face)
    {
        case 0: return textureLod(cloudFacePX, uv, lod).rgb;
        case 1: return textureLod(cloudFaceNX, uv, lod).rgb;
        case 2: return textureLod(cloudFacePY, uv, lod).rgb;
        case 3: return textureLod(cloudFaceNY, uv, lod).rgb;
        case 4: return textureLod(cloudFacePZ, uv, lod).rgb;
        default: return textureLod(cloudFaceNZ, uv, lod).rgb;
    }
}

bool segment_valid(vec2 seg)
{
    return seg.x < seg.y;
}

void distribute_steps_scalar_2(float len0,
                               float len1,
                               int count,
                               int totalSteps,
                               out int steps0,
                               out int steps1)
{
    steps0 = 0;
    steps1 = 0;

    float totalLen = 0.0;
    int activeCount = 0;
    if (count >= 1 && len0 > 0.0)
    {
        totalLen += len0;
        activeCount++;
    }
    if (count >= 2 && len1 > 0.0)
    {
        totalLen += len1;
        activeCount++;
    }

    if (totalSteps <= 0 || activeCount == 0)
    {
        return;
    }

    totalSteps = max(totalSteps, activeCount);
    if (count >= 1 && len0 > 0.0)
    {
        if (activeCount == 1)
        {
            steps0 = max(1, totalSteps);
            return;
        }

        steps0 = int(round(float(totalSteps) * (len0 / totalLen)));
        steps0 = clamp(steps0, 1, totalSteps - (activeCount - 1));
        totalSteps -= steps0;
        activeCount--;
    }

    if (count >= 2 && len1 > 0.0)
    {
        steps1 = max(1, totalSteps);
    }
}

void main()
{
    outCloudLighting = vec4(0.0, 0.0, 0.0, 1.0);
    outCloudSegment = vec4(0.0);
    outCloudDepth = 0.0;

    float planetRadius = pc.planet_center_radius.w;
    if (planetRadius <= 0.0) return;

    uint miscPacked = uint(pc.misc.w);
    int flags = int(miscPacked & MISC_FLAGS_MASK);
    bool wantAtmosphere = (flags & FLAG_ATMOSPHERE) != 0;
    bool wantClouds = (flags & FLAG_CLOUDS) != 0;
    bool cloudFlipV = (flags & FLAG_CLOUD_FLIP_V) != 0;

    float atmRadius = pc.atmosphere_params.x;
    float Hr = max(pc.atmosphere_params.y, 1.0);
    float Hm = max(pc.atmosphere_params.z, 1.0);
    float mieG = clamp(pc.atmosphere_params.w, -0.99, 0.99);

    vec3 betaR = max(pc.beta_rayleigh.rgb, vec3(0.0));
    vec3 betaM = max(pc.beta_mie.rgb, vec3(0.0));
    float atmIntensity = max(pc.beta_rayleigh.w, 0.0);

    vec3 absorptionColor = clamp(unpackUnorm4x8(uint(pc.misc.y)).rgb, vec3(0.0), vec3(1.0));
    float absorptionStrength = max(pc.beta_mie.w, 0.0);
    vec3 betaA = absorptionColor * absorptionStrength;

    bool atmActive = wantAtmosphere && (atmRadius > planetRadius) && (atmIntensity > 0.0) &&
                     (pc.detached_haze.z > 0.0 || any(greaterThan(betaR + betaM + betaA, vec3(0.0))));

    float cloudBaseM = max(pc.cloud_layer.x, 0.0);
    float cloudThicknessM = max(pc.cloud_layer.y, 0.0);
    float cloudDensScale = max(pc.cloud_layer.z, 0.0);
    float rBase = planetRadius + cloudBaseM;
    float rTop = rBase + cloudThicknessM;
    bool cloudsActive = wantClouds && (cloudThicknessM > 0.0) && (cloudDensScale > 0.0) && (rTop > planetRadius);
    if (!cloudsActive) return;

    vec3 camLocal = sphere_point(inCamLocal);
    vec3 rd = normalize(shape_to_sphere(inWorldRay));
    vec3 sunDir = normalize(shape_to_sphere(real_sun_dir()));
    atmIntensity *= twilight_glow_transmission(rd, sunDir);
    vec3 center = pc.planet_center_radius.xyz;

    float boundRadius = atmActive ? atmRadius : rTop;
    if (boundRadius <= planetRadius) return;

    float tStart;
    float tEnd;
    if (!compute_primary_ray_bounds_cloud_hybrid(camLocal, rd, center, planetRadius, boundRadius, tStart, tEnd))
    {
        return;
    }

    vec2 cloudSeg0;
    vec2 cloudSeg1;
    int cloudSegCount = compute_cloud_segments(camLocal, rd, center, rBase, rTop, tStart, tEnd, cloudSeg0, cloudSeg1);
    if (cloudSegCount == 0 || !segment_valid(cloudSeg0))
    {
        return;
    }

    vec3 rdDx = dFdx(rd);
    vec3 rdDy = dFdy(rd);
    float jitter = resolve_jitter_sample(inUV);

    float irradiance = sunlight_irradiance_scale(center);
    vec3 sunCol = sceneData.sunlightColor.rgb * sceneData.sunlightColor.a;
    vec3 ambCol = sceneData.ambientColor.rgb;
    vec3 cloudTint = max(pc.cloud_optics.rgb, vec3(0.0));

    float sunLuma = luminance(sunCol);
    vec3 cloudSunCol = mix(sunCol, vec3(max(sunLuma, 1e-3)), CLOUD_SUN_WHITEN) *
                       cloudTint * irradiance;
    float ambLuma = luminance(ambCol);
    vec3 cloudAmbNeutral = vec3(max(ambLuma, CLOUD_AMBIENT_MIN_LUMA));
    vec3 cloudAmbCol = mix(ambCol, cloudAmbNeutral, CLOUD_AMBIENT_WHITEN) * cloudTint * irradiance;

    float cosTheta = dot(rd, sunDir);

    MarchParams mp;
    mp.camLocal = camLocal;
    mp.rd = rd;
    mp.center = center;
    mp.planetRadius = planetRadius;
    mp.atmRadius = atmActive ? atmRadius : 0.0;
    mp.Hr = Hr;
    mp.Hm = Hm;
    mp.betaR = atmActive ? betaR : vec3(0.0);
    mp.betaM = atmActive ? betaM : vec3(0.0);
    mp.betaA = atmActive ? betaA : vec3(0.0);
    mp.sunDir = sunDir;
    mp.eclipseMask = eclipse_segment_mask(camLocal, rd, tStart, tEnd, center);
    mp.ringShadow = ring_shadow_segment(camLocal, rd, tStart, tEnd);
    mp.phaseR = phase_rayleigh(cosTheta);
    mp.phaseM = phase_mie(cosTheta, mieG, pc.terrain_params.z);
    mp.phaseC = phase_cloud_octaves(cosTheta);
    mp.jitter = jitter;
    mp.atmActive = atmActive;
    mp.cloudsActive = true;
    mp.cloudFlipV = cloudFlipV;
    mp.cloudWindHeading = vec2(1.0, 0.0);
    mp.cloudWindSC = vec2(0.0, 1.0);
    mp.cloudEvolution = resolve_cloud_evolution_offsets();
    mp.cloudExtinction = max(pc.cloud_optics.w, 1.0e-6);
    mp.cloudRTop = rTop;
    mp.cloudOverlayRotSC = pc.jitter_params.zw;
    mp.cloudSunColor = cloudSunCol;
    mp.cloudAmbColor = cloudAmbCol * CLOUD_AMBIENT_SCALE;
    mp.rayDx = rdDx;
    mp.rayDy = rdDy;

    float cloudR = planetRadius + cloudBaseM + 0.5 * cloudThicknessM;
    cloudR = max(cloudR, planetRadius);
    float windAngle = pc.cloud_params.w;
    mp.cloudWindHeading = vec2(cos(windAngle), sin(windAngle));
    float arc = (pc.cloud_params.z * max(sceneData.timeParams.x, 0.0)) / max(cloudR, 1.0);
    mp.cloudWindSC = vec2(sin(arc), cos(arc));

    MarchState state = march_state_init();
    bool hasSecondCloud = (cloudSegCount == 2 && segment_valid(cloudSeg1));

    float cloud0Len = max(cloudSeg0.y - cloudSeg0.x, 0.0);
    float cloud1Len = hasSecondCloud ? max(cloudSeg1.y - cloudSeg1.x, 0.0) : 0.0;

    float preGap0Start = tStart;
    float preGap0End = cloudSeg0.x;
    float preGap0Len = max(preGap0End - preGap0Start, 0.0);

    float preGap1Start = cloudSeg0.y;
    float preGap1End = hasSecondCloud ? cloudSeg1.x : cloudSeg0.y;
    float preGap1Len = hasSecondCloud ? max(preGap1End - preGap1Start, 0.0) : 0.0;

    int preGapCount = hasSecondCloud ? 2 : 1;
    float cloudLenTotal = cloud0Len + cloud1Len;
    float preGapLenTotal = preGap0Len + preGap1Len;
    float consideredLen = max(cloudLenTotal + preGapLenTotal, 1e-3);
    int preGapStepsTotal = 0;
    if (atmActive && preGapLenTotal > 0.0)
    {
        int preGapBudget = clamp(int(round(float(pc.misc.x) * (preGapLenTotal / consideredLen))), 0, pc.misc.x);
        preGapStepsTotal = clamp(int(round(float(preGapBudget) * CLOUD_LOWRES_PREGAP_STEP_SCALE)),
                                 1,
                                 min(pc.misc.x, CLOUD_LOWRES_PREGAP_MAX_STEPS));
    }
    int cloudStepBudget = compute_adaptive_cloud_steps(cloudLenTotal, cloudThicknessM, clamp(pc.misc.z, 4, 128));
    int cloudStepsTotal = 0;
    if (cloudStepBudget > 0)
    {
        float cloudStepScale = clamp(pc.cloud_animation.z, 0.25, 1.0);
        if (cloudStepScale > 0.99)
        {
            float cameraAltitude = max(length(camLocal - center) - planetRadius, 0.0);
            float nearQuality = 1.0 - smoothstep(750000.0, 2500000.0, cameraAltitude);
            cloudStepScale *= mix(2.0 / 3.0, 1.0, nearQuality);
        }
        cloudStepsTotal = clamp(int(round(float(cloudStepBudget) * cloudStepScale)),
                                min(CLOUD_LOWRES_CLOUD_STEP_MIN, cloudStepBudget),
                                clamp(pc.misc.z, 4, 128));
    }

    int preGap0Steps;
    int preGap1Steps;
    distribute_steps_scalar_2(preGap0Len, preGap1Len, preGapCount, preGapStepsTotal, preGap0Steps, preGap1Steps);

    int cloud0Steps;
    int cloud1Steps;
    distribute_steps_scalar_2(cloud0Len, cloud1Len, cloudSegCount, cloudStepsTotal, cloud0Steps, cloud1Steps);

    if (preGap0Len > 0.0 && preGap0Steps > 0)
    {
        integrate_optical_depth_segment(preGap0Start, preGap0End, preGap0Steps, mp, state);
    }

    if (cloud0Len > 0.0 && cloud0Steps > 0)
    {
        integrate_segment(cloudSeg0.x, cloudSeg0.y, cloud0Steps, true, mp, state);
    }

    if (hasSecondCloud)
    {
        if (preGap1Len > 0.0 && preGap1Steps > 0)
        {
            integrate_optical_depth_segment(preGap1Start, preGap1End, preGap1Steps, mp, state);
        }

        if (cloud1Len > 0.0 && cloud1Steps > 0)
        {
            integrate_segment(cloudSeg1.x, cloudSeg1.y, cloud1Steps, true, mp, state);
        }
    }

    // Dark clouds still occlude the background, so retain an opacity-weighted fallback.
    outCloudDepth = state.cloudLightWeight > 1e-6
        ? state.cloudLightDepth / state.cloudLightWeight
        : (state.cloudOpacityWeight > 1e-6 ? state.cloudOpacityDepth / state.cloudOpacityWeight : 0.0);
    vec3 cloudRadiance = state.scatterCloudSun * cloudSunCol +
                         state.scatterCloudAmb * (cloudAmbCol * CLOUD_AMBIENT_SCALE);
    if ((flags & FLAG_DECK_ALBEDO) != 0)
        cloudRadiance *= cloud_deck_color(camLocal - center + rd * outCloudDepth);

    vec3 cloudIntervalAtmRadiance = state.scatterAtm * (sunCol * irradiance * atmIntensity);
    outCloudLighting = vec4(cloudRadiance + cloudIntervalAtmRadiance, exp(-mp.cloudExtinction * state.odC));
    outCloudSegment = vec4(cloudSeg0, (cloudSegCount == 2 && segment_valid(cloudSeg1)) ? cloudSeg1 : vec2(0.0));
}
