#version 450
#extension GL_GOOGLE_include_directive : require

#include "input_structures.glsl"
#include "planet_shadow.glsl"

layout(location = 0) in vec2 inUV;
layout(location = 0) out vec4 outColor;

layout(push_constant) uniform SunDiskPush
{
    vec4 params0; // Disk intensity, halo intensity, starburst intensity, halo radius (deg).
    vec4 params1; // Starburst radius (deg), spike count, sharpness, anamorphic streak.
    uint diskOnly;
    float exposure;
} pc;

const float PI = 3.14159265359;
// Exposed-space ceilings. The photosphere and glare saturate smoothly as exposure rises.
const float DISK_WHITE = 8.0;
const float GLARE_WHITE = 8.0;
const float GLARE_EXPOSURE = 4.0;
const float REFERENCE_VIEWPORT_HEIGHT = 1080.0;

float soft_clip(float x, float ceiling)
{
    return x / (1.0 + x / ceiling);
}

float hash11(float p)
{
    return fract(sin(p * 127.1 + 311.7) * 43758.5453123);
}

vec3 photosphere(float mu)
{
    // Blue continuum darkens a little faster toward the solar limb.
    float limb = 1.0 - mu;
    return vec3(1.0) - limb * (vec3(0.48, 0.51, 0.55) + 0.10 * limb);
}

// Angular falloff from the limb, tinted by the same sunlight as the disk.
float halo_profile(float gap, float radius)
{
    float s = gap * gap / max(radius * radius, 1.0e-12);
    return exp(-16.0 * s) + 0.15 * exp(-1.5 * s) + 0.078 * exp(-0.53 * s) +
           0.143 * exp(-222.0 * s) + 0.052 * exp(-2.667 * s) + 0.015 * exp(-0.22 * s);
}

float unresolved_glow(vec2 offsetRef, float diskRadiusRef)
{
    // Lens scatter gives a distant, unresolved disk a compact white center.
    float weight = 1.0 - smoothstep(0.75, 3.0, diskRadiusRef);
    if (weight <= 0.0) return 0.0;

    float r2 = dot(offsetRef, offsetRef);
    return weight * (10.0 * exp2(-r2 / (2.5 * 2.5)) + 3.0 * exp2(-r2 / (7.5 * 7.5)));
}

// Opposing long rays share an axis. Short rays fill the gaps around the limb.
float diffraction(vec2 offset, float diskRadius, float lengthRef, float rays, float sharpness)
{
    const vec2 longReach = vec2(0.8, 1.25) * (2.0 / 3.0);
    float radius = length(offset);
    float gap = radius - diskRadius;
    if (gap <= 1.0 || gap >= longReach.y * lengthRef) return 0.0;

    float sector = 2.0 * PI / rays;
    float angle = atan(offset.y, offset.x) - PI * 0.10;
    float nearest = floor(angle / sector + 0.5);
    float angularLimit = min(sector, 0.5 * PI);
    float primaryRays = rays >= 4.0 ? 4.0 : 2.0;
    float primaryStep = rays / primaryRays;
    float baseWidth2 = 1.25 * 1.25 + 15.68 / sharpness;
    // A larger apparent disk spreads each spike across its width.
    float diskSpread = min(0.20 * diskRadius, 4.5);
    float sum = 0.0;

    // Include neighbors so shifted rays blend across sector boundaries.
    for (int i = -1; i <= 1; ++i)
    {
        float spoke = nearest + float(i);
        float index = mod(spoke, rays);
        float primary = floor(index / primaryStep + 0.5);
        float primaryIndex = primary * primaryStep;
        bool longRay = index == floor(primaryIndex + 0.5);
        float seed = longRay ? mod(primary, 0.5 * primaryRays) + 67.0 : index;

        float lengthJitter = hash11(seed);
        float reach = lengthRef * (longRay ? mix(longReach.x, longReach.y, lengthJitter) : mix(0.2, 0.58, lengthJitter));
        float along = gap / reach;
        if (along >= 1.0) continue;

        float rayOffset = longRay ? primaryIndex - index : (hash11(seed + 47.0) - 0.5) * 0.60;
        float rayAngle = angle - (spoke + rayOffset) * sector;
        float angularFade = 1.0 - smoothstep(0.7 * angularLimit, angularLimit, abs(rayAngle));
        float across = radius * sin(rayAngle);
        float widthJitter = hash11(seed + 31.0);
        float width2 = baseWidth2 * (longRay ? mix(1.1, 2.5, widthJitter) : mix(1.7, 4.0, widthJitter));
        float spreadWidth2 = width2 + diskSpread * diskSpread;
        float ampJitter = hash11(seed + 17.0);
        float amp = longRay ? mix(0.60, 1.0, ampJitter) : mix(0.12, 0.38, ampJitter);
        float fade = 1.0 - smoothstep(0.0, 1.0, along);
        float profile = sqrt(width2 / spreadWidth2) * exp2(-across * across / spreadWidth2 - along);
        sum += amp * fade * angularFade * profile;
    }
    return sum * smoothstep(1.0, 9.0, gap);
}

void main()
{
    gl_FragDepth = 0.0;
    float diskIntensity = max(pc.params0.x, 0.0);
    float haloIntensity = max(pc.params0.y, 0.0);
    float starIntensity = max(pc.params0.z, 0.0);
    float haloRadius = radians(max(pc.params0.w, 0.0));
    float starRadius = radians(max(pc.params1.x, 0.0));
    bool diskOnly = pc.diskOnly != 0u;
    bool positional = sceneData.sunPositionRadius.w > 0.0;
    float exposure = max(pc.exposure, 1.0e-4);

    vec2 ndc = inUV * 2.0 - 1.0;
    vec3 viewDir = normalize(vec3(ndc.x / sceneData.proj[0][0],
                                  ndc.y / sceneData.proj[1][1], -1.0));
    vec3 sunDir = -sceneData.sunlightDirection.xyz;
    vec3 sunViewDir = normalize(mat3(sceneData.view) * sunDir);
    vec3 deltaDir = viewDir - sunViewDir;
    float chord2 = dot(deltaDir, deltaDir);
    float chord = sqrt(chord2);
    float sinAngle2 = chord2 * (1.0 - 0.25 * chord2);
    float halfPixel = max(0.5 * max(length(dFdx(viewDir)), length(dFdy(viewDir))), 1.0e-6);

    // Angular radius and solar irradiance at the camera.
    float radiusRatio = sin(min(max(sceneData.rtParams.w, 0.0), 1.55));
    float irradiance = max(sceneData.sunlightColor.a, 0.0);
    float distanceAU = 1.0;
    if (positional)
    {
        vec3 centerView = (sceneData.view * vec4(sceneData.sunPositionRadius.xyz, 1.0)).xyz;
        float distance = length(centerView);
        float cosAngle = 1.0 - 0.5 * chord2;
        if (cosAngle <= 0.0 || distance <= sceneData.sunPositionRadius.w) discard;

        radiusRatio = sceneData.sunPositionRadius.w / distance;
        float halfChord = sqrt(max(radiusRatio * radiusRatio - sinAngle2, 0.0));
        float viewDepth = distance * (cosAngle - halfChord) * -viewDir.z;
        float nearPlane = sceneData.proj[3][2];
        gl_FragDepth = nearPlane / max(nearPlane, viewDepth);
        distanceAU = distance / SUN_REFERENCE_DISTANCE_M;
        irradiance /= max(distanceAU * distanceAU, 1.0e-12);
    }
    float theta = asin(clamp(radiusRatio, 0.0, 1.0));
    float diskEdge = 2.0 * sin(0.5 * theta);

    // An unresolved Sun spreads its flux over a pixel-sized footprint.
    float edge = max(diskEdge, 1.5 * halfPixel);
    float diskMask = 0.0;
    if (theta > 0.0 && diskIntensity > 0.0)
    {
        diskMask = 1.0 - smoothstep(max(edge - halfPixel, 0.0), edge + halfPixel, chord);
    }
    if (diskOnly && diskMask <= 0.0) discard;

    vec3 tint = max(sceneData.sunlightColor.rgb, vec3(0.0));
    vec3 result = vec3(0.0);
    if ((diskOnly || !positional) && diskMask > 0.0)
    {
        // Surface brightness is distance independent. Only the footprint changes.
        float solidAngle = PI * radiusRatio * radiusRatio;
        float radiance = irradiance / max(solidAngle, 1.0e-20) * (diskEdge * diskEdge) / (edge * edge);
        float level = diskIntensity * soft_clip(radiance * exposure, DISK_WHITE) / exposure;
        float mu = sqrt(clamp(1.0 - chord2 / (edge * edge), 0.0, 1.0));
        result = tint * level * photosphere(mu);
        if (diskOnly)
        {
            outColor = vec4(result, diskMask);
            return;
        }
        result *= diskMask;
    }

    float glare = 0.0;
    float glareLevel = 0.0;
    if (haloIntensity > 0.0 || starIntensity > 0.0)
    {
        // A gentler optical falloff keeps the distant Sun readable through exposure changes.
        float glareFlux = irradiance * exposure;
        if (positional)
        {
            float gain = clamp(pow(exposure / GLARE_EXPOSURE, 0.25), 0.75, 1.5);
            glareFlux = irradiance * distanceAU * GLARE_EXPOSURE * gain;
        }
        vec3 camera = -transpose(mat3(sceneData.view)) * sceneData.view[3].xyz;
        vec3 toSun = positional ? normalize(sceneData.sunPositionRadius.xyz - camera) : sunDir;
        float visibility = planet_analytic_shadow_visibility(camera, toSun);
        glareLevel = visibility * soft_clip(glareFlux, GLARE_WHITE) / exposure;
    }

    if (glareLevel > 0.0)
    {
        if (haloIntensity > 0.0 && haloRadius > 0.0)
        {
            glare += haloIntensity * halo_profile(max(chord - diskEdge, 0.0), haloRadius);
        }

        if (sunViewDir.z < -1.0e-6)
        {
            vec2 pixelUV = max(abs(vec2(dFdx(inUV.x), dFdy(inUV.y))), vec2(1.0e-6));
            vec2 sunNdc = (sunViewDir.xy / -sunViewDir.z) * vec2(sceneData.proj[0][0], sceneData.proj[1][1]);
            vec2 offsetPx = (ndc - sunNdc) * 0.5 / pixelUV;
            // Reference pixels keep the lens effects consistent across internal render scales.
            float focalRef = 0.5 * abs(sceneData.proj[1][1]) * REFERENCE_VIEWPORT_HEIGHT;
            vec2 offsetRef = offsetPx * (pixelUV.y * REFERENCE_VIEWPORT_HEIGHT);
            float diskRadiusRef = focalRef * tan(theta);

            if (haloIntensity > 0.0 && haloRadius > 0.0)
            {
                glare += haloIntensity * unresolved_glow(offsetRef, diskRadiusRef);
            }

            if (starIntensity > 0.0 && starRadius > 0.0)
            {
                float rays = max(pc.params1.y, 2.0);
                float sharpness = max(pc.params1.z, 1.0);
                glare += starIntensity * diffraction(offsetRef, diskRadiusRef, focalRef * starRadius, rays, sharpness);
            }

            if (pc.params1.w > 0.5 && haloIntensity > 0.0)
            {
                vec2 offset = offsetPx * pixelUV.y;
                float streak = exp(-offset.y * offset.y * 24000.0 - offset.x * offset.x * 32.0) * 0.35;
                glare += haloIntensity * streak;
            }
        }
    }

    result += tint * glare * glareLevel;
    outColor = vec4(result, 1.0);
}
