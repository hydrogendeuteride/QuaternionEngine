#version 450
#extension GL_GOOGLE_include_directive : require

#include "input_structures.glsl"
#include "planet_shadow.glsl"

layout(location = 0) in vec3 in_offset;
layout(location = 1) flat in int in_ring;
layout(push_constant) uniform RingLayer
{
    int atmosphere_slot;
    int behind_atmosphere;
} layer;
// Premultiplied: rgb = ring radiance, a = fraction of the background blocked.
layout(location = 0) out vec4 out_color;

void main()
{
    GPUPlanetRing ring = sceneData.planetRings[in_ring];
    float radius = length(in_offset);
    // Derivatives and filtered samples before the range test so they stay valid across the quad.
    float footprint = fwidth(radius);
    RingOptics optics = ring_optics(ring, radius);
    if (!ring_in_range(ring, radius) || optics.tau <= 0.0)
    {
        discard;
    }
    vec3 normal = ring.normal_slot.xyz;
    vec3 local_pos = ring.center_radius.xyz + in_offset * ring.center_radius.w;
    vec3 to_sun = sunlight_direction_at(local_pos);
    vec3 camera_pos = -transpose(mat3(sceneData.view)) * sceneData.view[3].xyz;
    vec3 to_eye = normalize(camera_pos - local_pos);
    // Outside the atmosphere, a far-side ring ray passes its closest approach to the planet before the ring.
    bool behind = ring_slot(ring) == layer.atmosphere_slot && dot(in_offset, to_eye) < 0.0;
    if (behind != (layer.behind_atmosphere != 0))
    {
        discard;
    }
    optics.tau *= ring_detail(ring, radius, footprint, optics.structure);
    float sun_cos = dot(normal, to_sun);
    float view_cos = dot(normal, to_eye);
    float mu0 = max(abs(sun_cos), 1e-3);
    float mu = max(abs(view_cos), 1e-3);

    vec3 radial = in_offset / radius;
    float sun_k = ring_wake_factor(normal, radial, to_sun, mu0, optics.wakes) / mu0;
    float view_k = ring_wake_factor(normal, radial, to_eye, mu, optics.wakes) / mu;
    float coverage = 1.0 - exp(-optics.tau * view_k);

    // Shadow of the parent planet on the rings.
    float visibility = 1.0;
    float along = -dot(in_offset, to_sun);
    if (along > 0.0 && sceneData.rtParams.y > 0.0)
    {
        float sun_distance = length(sceneData.sunPositionRadius.xyz - local_pos);
        float sun_radius = along * planet_sun_slope(sun_distance);
        visibility = sun_disk_visibility(length(cross(in_offset, to_sun)), 1.0, sun_radius);
    }

    vec3 sun_irradiance = sceneData.sunlightColor.rgb * (sceneData.sunlightColor.a * sunlight_irradiance_scale(local_pos));
    bool lit_side = sun_cos * view_cos >= 0.0;
    float phase = ring_phase(dot(-to_sun, to_eye), optics.dust);
    vec3 sun_reflectance = ring_reflectance(optics, mu0, mu, sun_k, view_k, phase, lit_side);

    // Planetshine reaches both faces; treat it as diffuse light scattered back toward the viewer.
    vec3 shine = ring_planetshine_irradiance(ring, in_offset, to_sun, sun_irradiance);
    vec3 shine_reflectance = optics.albedo * 0.5 * coverage;

    vec3 radiance = (sun_irradiance * visibility * sun_reflectance + shine * shine_reflectance) / 3.14159265359;
    out_color = vec4(radiance, coverage);
}
