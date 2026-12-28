#ifndef CLOUD_FEATURES_GLSL
#define CLOUD_FEATURES_GLSL

// Storms and polar jets of a fluid planet, in the cloud map frame (unit directions).
// Define CLOUD_FEATURES_SET and CLOUD_FEATURES_BINDING before including; without
// them the features are disabled. Keep in sync with CloudFeaturesUBO.

#include "planet_hexagon.glsl"

#define MAX_CLOUD_VORTICES 4

#ifdef CLOUD_FEATURES_SET
layout(set = CLOUD_FEATURES_SET, binding = CLOUD_FEATURES_BINDING, std140) uniform CloudFeaturesBlock
{
    vec4 vortexCenter[MAX_CLOUD_VORTICES]; // xyz: unit center, w: north-south half-width (rad)
    vec4 vortexEast[MAX_CLOUD_VORTICES];   // xyz: unit east at the center, w: east-west / north-south ratio
    vec4 vortexParams[MAX_CLOUD_VORTICES]; // x: core swirl (rad, + counterclockwise from above), y: cos(reach)
    vec4 hexagon; // x: vertex colatitude (rad, < 0 south), y: vertex longitude, z: jet half-width, w: strength
    ivec4 counts; // x: vortex count
} cloudFeatures;
#endif

// Winds the direction around storm centers so that the noise sampled there forms
// spirals. Returns the largest LOD stretch the winding introduced.
float vortex_warp(inout vec3 dir)
{
    float stretch = 1.0;
#ifdef CLOUD_FEATURES_SET
    for (int i = 0; i < min(cloudFeatures.counts.x, MAX_CLOUD_VORTICES); ++i)
    {
        vec3 center = cloudFeatures.vortexCenter[i].xyz;
        float cosAngle = dot(dir, center);
        if (cosAngle < cloudFeatures.vortexParams[i].y) continue;

        vec3 east = cloudFeatures.vortexEast[i].xyz;
        vec3 north = cross(center, east);
        vec2 extent = cloudFeatures.vortexCenter[i].w * vec2(cloudFeatures.vortexEast[i].w, 1.0);
        vec2 q = vec2(dot(dir, east), dot(dir, north)) / extent;
        float r2 = dot(q, q);
        float core = exp(-r2);
        // Sample backwards along the flow: the pattern turns with the storm.
        float angle = -cloudFeatures.vortexParams[i].x * core;
        float s = sin(angle);
        float c = cos(angle);
        q = vec2(c * q.x - s * q.y, s * q.x + c * q.y) * extent;
        dir = normalize(center * cosAngle + east * q.x + north * q.y);
        // Differential rotation shears the noise by up to |swirl| * 2 r^2 e^-r^2.
        stretch = max(stretch, 1.0 + abs(cloudFeatures.vortexParams[i].x) * 2.0 * r2 * core);
    }
#endif
    return stretch;
}

// Coverage change from a hexagonal polar jet: a bright cloud band on the jet over a
// clearer interior.
float hexagon_coverage(vec3 dir, float coverage)
{
#ifdef CLOUD_FEATURES_SET
    vec4 hex = cloudFeatures.hexagon;
    vec2 jet = polar_hexagon(dir, hex);
    coverage = mix(coverage, coverage * 0.65, jet.y * hex.w);
    return clamp(coverage + 0.45 * hex.w * jet.x, 0.0, 1.0);
#else
    return coverage;
#endif
}

#endif
