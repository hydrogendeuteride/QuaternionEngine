#ifndef PLANET_SHADOW_GLSL
#define PLANET_SHADOW_GLSL

#include "planet_ring.glsl"

float disk_segment_area(float angle)
{
    // Unit circle segment area. The series avoids cancellation near tangency.
    if (angle < 0.1)
    {
        float angle2 = angle * angle;
        return (2.0 / 3.0) * angle * angle2 * (1.0 - angle2 / 5.0);
    }
    return angle - sin(angle) * cos(angle);
}

float sun_disk_visibility(float separation, float occluder_radius, float sun_radius)
{
    if (separation >= occluder_radius + sun_radius)
    {
        return 1.0;
    }
    if (separation <= occluder_radius - sun_radius)
    {
        return 0.0;
    }

    float ratio = occluder_radius / sun_radius;
    if (separation <= sun_radius - occluder_radius)
    {
        return 1.0 - ratio * ratio;
    }

    // Chord of the two projected disks, measured in units of the Sun radius.
    float chord = (sun_radius + (separation - occluder_radius) * ((separation + occluder_radius) / sun_radius))
                  / (2.0 * separation);
    float half_chord = sqrt(max(1.0 - chord * chord, 0.0));
    float sun_angle = acos(clamp(chord, -1.0, 1.0));
    float occluder_axis = separation / sun_radius - chord;
    float occluder_angle = occluder_axis == 0.0 ? 1.570796327 : atan(half_chord, occluder_axis);
    float overlap = disk_segment_area(sun_angle) + ratio * ratio * disk_segment_area(occluder_angle);
    return clamp(1.0 - overlap * 0.3183098862, 0.0, 1.0);
}

uint planet_occluder_mask()
{
    return (1u << min(sceneData.lightCounts.z, uint(MAX_PLANET_OCCLUDERS))) - 1u;
}

float planet_sun_slope(float sun_distance)
{
    float radius = sceneData.sunPositionRadius.w;
    if (radius > 0.0)
    {
        return radius / sqrt(max((sun_distance - radius) * (sun_distance + radius), 1.0));
    }
    return tan(max(sceneData.rtParams.w, 0.0));
}

float planet_shadow_visibility(vec3 p, vec3 sun_dir, uint mask)
{
    float sun_radius = sceneData.sunPositionRadius.w;
    float sun_distance = 0.0;
    if (sun_radius > 0.0)
    {
        sun_distance = length(sceneData.sunPositionRadius.xyz - p);
        if (sun_distance <= sun_radius)
        {
            return 1.0;
        }
    }
    float sun_slope = planet_sun_slope(sun_distance);
    float visibility = 1.0;
    while (mask != 0u)
    {
        int index = findLSB(mask);
        vec4 occluder = sceneData.planetOccluders[index];
        vec4 shape = sceneData.planetOccluderShapes[index];
        mask &= mask - 1u;
        vec3 to_occluder = occluder.xyz - p;
        vec3 ray_dir = sun_dir;
        if (shape.w > 0.0 && shape.w < 1.0)
        {
            // Stretch along the pole so the ellipsoid becomes its equatorial sphere.
            float stretch = 1.0 / shape.w - 1.0;
            to_occluder += shape.xyz * (stretch * dot(shape.xyz, to_occluder));
            ray_dir = normalize(ray_dir + shape.xyz * (stretch * dot(shape.xyz, ray_dir)));
        }
        float along = dot(to_occluder, ray_dir);
        if (along <= 0.0 || (sun_distance > 0.0 && along >= sun_distance))
        {
            continue;
        }
        // The cross product retains precision when the Sun and Moon nearly align.
        float separation = length(cross(to_occluder, ray_dir));
        visibility = min(visibility, sun_disk_visibility(separation, occluder.w, along * sun_slope));
        if (visibility <= 0.0)
        {
            return 0.0;
        }
    }
    return visibility;
}

// Faint light (planetshine, refracted eclipse light) is ~1e-4 of sunlight, below the exposure
// range. The gain lifts it toward this share of sunlight and fades out for strong light.
const float FAINT_LIGHT_CEILING = 0.02;

vec3 faint_light_lift(vec3 light, float gain)
{
    vec3 boost = light * (gain - 1.0);
    return light + boost / (1.0 + boost / FAINT_LIGHT_CEILING);
}

// Sunlight that occluder atmospheres bend into their shadows (the red of lunar eclipses), as a
// fraction of direct sunlight. A ray grazing at altitude h is bent by deflection * exp(-h / H)
// and lands at distance r(h) from the shadow axis. The flux of each limb annulus spreads over
// the circle it lands on; the solar disk blurs the focus on the axis.
vec3 planet_umbra_light(vec3 p, vec3 sun_dir)
{
    float sun_distance = sceneData.sunPositionRadius.w > 0.0 ? length(sceneData.sunPositionRadius.xyz - p) : 0.0;
    float sun_slope = planet_sun_slope(sun_distance);
    vec3 total = vec3(0.0);
    uint count = min(sceneData.lightCounts.z, uint(MAX_PLANET_OCCLUDERS));
    for (uint i = 0u; i < count; ++i)
    {
        vec4 refraction = sceneData.planetOccluderRefraction[i];
        if (refraction.x <= 0.0)
        {
            continue;
        }
        vec4 occluder = sceneData.planetOccluders[i];
        vec4 shape = sceneData.planetOccluderShapes[i];
        vec3 to_occluder = occluder.xyz - p;
        vec3 ray_dir = sun_dir;
        if (shape.w > 0.0 && shape.w < 1.0)
        {
            float stretch = 1.0 / shape.w - 1.0;
            to_occluder += shape.xyz * (stretch * dot(shape.xyz, to_occluder));
            ray_dir = normalize(ray_dir + shape.xyz * (stretch * dot(shape.xyz, ray_dir)));
        }
        float along = dot(to_occluder, ray_dir);
        if (along <= 0.0 || (sun_distance > 0.0 && along >= sun_distance))
        {
            continue;
        }
        float radius = occluder.w;
        float axis_distance = length(cross(to_occluder, ray_dir));
        float blur = max(along * sun_slope, 1.0);
        float blocked = 1.0 - sun_disk_visibility(axis_distance, radius, blur);
        if (blocked <= 0.0)
        {
            continue;
        }

        float scale_height = refraction.y;
        float reach = refraction.z * along;
        float focus_radius = sqrt(axis_distance * axis_distance + blur * blur);
        vec3 fill = vec3(0.0);
        // The near limb lands at +r, the far limb crosses the axis and lands at -r.
        for (int side = 0; side < 2; ++side)
        {
            float bend = side == 0 ? radius - axis_distance : radius + axis_distance;
            if (bend <= 0.0 || reach <= bend)
            {
                continue;
            }
            float height = scale_height * log(reach / bend);
            float clear = refraction.w > 0.0 ? smoothstep(0.5 * refraction.w, 1.5 * refraction.w, height) : 1.0;
            // Rayleigh optical depth at 680, 550 and 440 nm.
            vec3 depth = refraction.x * vec3(0.43, 1.0, 2.44) * exp(-height / scale_height);
            // The solar disk also smears the sharp rim that nearly unbent rays form at the shadow edge.
            float focus = radius * scale_height / ((scale_height + length(vec2(bend, blur))) * focus_radius);
            fill += exp(-depth) * (focus * clear);
        }
        vec3 light = min(fill, vec3(1.0)) * blocked;
        total += faint_light_lift(light, sceneData.planetOccluderShine[i].w);
    }
    return min(total, vec3(1.0));
}

float planet_ring_shadow_visibility(vec3 p, vec3 sun_dir)
{
    float visibility = 1.0;
    for (uint i = 0u; i < sceneData.lightCounts.w && visibility > 0.0; ++i)
    {
        GPUPlanetRing ring = sceneData.planetRings[i];
        vec3 normal = ring.normal_slot.xyz;
        vec3 relative_pos = (p - ring.center_radius.xyz) / ring.center_radius.w;
        float sun_cos = dot(normal, sun_dir);
        if (abs(sun_cos) < 1e-5)
        {
            continue;
        }
        float along = -dot(normal, relative_pos) / sun_cos;
        if (along <= 0.0)
        {
            continue;
        }
        vec3 hit = relative_pos + along * sun_dir;
        float radius = length(hit);
        if (!ring_in_range(ring, radius))
        {
            continue;
        }
        float sun_distance = length(sceneData.sunPositionRadius.xyz - p);
        if (sceneData.sunPositionRadius.w > 0.0 && along * ring.center_radius.w >= sun_distance)
        {
            continue;
        }
        // Project the solar disk onto the radial direction in the ring plane and sample
        // the mean transmittance over that footprint.
        vec3 radial = hit / radius;
        vec3 gradient = radial - normal * (dot(radial, sun_dir) / sun_cos);
        float width = along * planet_sun_slope(sun_distance) * length(gradient);
        float lod = ring_profile_lod(ring, width);
        float mu0 = abs(sun_cos);
        float wakes = ring_wakes_lod(ring, radius, lod);
        float path_scale = ring_wake_factor(normal, radial, sun_dir, mu0, wakes) / mu0;
        visibility *= ring_shadow_transmittance(ring, radius, lod, path_scale);
    }
    return visibility;
}

float planet_analytic_shadow_visibility(vec3 p, vec3 sun_dir)
{
    float visibility = planet_shadow_visibility(p, sun_dir, planet_occluder_mask());
    return visibility > 0.0 ? visibility * planet_ring_shadow_visibility(p, sun_dir) : 0.0;
}

// True when part of segment a-b lies in the shadow cylinder of a ring annulus.
bool planet_ring_shadow_segment(vec3 a, vec3 b, vec3 sun_dir)
{
    for (uint i = 0u; i < sceneData.lightCounts.w; ++i)
    {
        GPUPlanetRing ring = sceneData.planetRings[i];
        vec3 normal = ring.normal_slot.xyz;
        float sun_cos = dot(normal, sun_dir);
        if (abs(sun_cos) < 1e-5)
        {
            continue;
        }
        vec3 ra = (a - ring.center_radius.xyz) / ring.center_radius.w;
        vec3 rb = (b - ring.center_radius.xyz) / ring.center_radius.w;
        // Keep the part on the far side of the ring plane from the Sun.
        float sa = dot(normal, ra) * sun_cos;
        float sb = dot(normal, rb) * sun_cos;
        if (sa >= 0.0 && sb >= 0.0)
        {
            continue;
        }
        if (sa >= 0.0)
        {
            ra = mix(ra, rb, sa / (sa - sb));
        }
        else if (sb >= 0.0)
        {
            rb = mix(ra, rb, sa / (sa - sb));
        }
        // Project along the Sun direction onto the ring plane.
        vec3 pa = ra - (dot(normal, ra) / sun_cos) * sun_dir;
        vec3 pb = rb - (dot(normal, rb) / sun_cos) * sun_dir;
        vec3 ab = pb - pa;
        float k = clamp(-dot(pa, ab) / max(dot(ab, ab), 1e-12), 0.0, 1.0);
        float near_r = length(pa + ab * k);
        float far_r = max(length(pa), length(pb));
        if (near_r < ring.extent.y && far_r > ring.extent.x)
        {
            return true;
        }
    }
    return false;
}

// Keep only external bodies whose penumbra can reach the volume.
uint planet_eclipse_mask(vec3 center, float radius, vec3 body_center, vec3 sun_dir)
{
    if (sceneData.rtParams.y <= 0.0)
    {
        return 0u;
    }

    uint mask = 0u;
    float sun_slope = tan(max(sceneData.rtParams.w, 0.0));
    uint count = min(sceneData.lightCounts.z, uint(MAX_PLANET_OCCLUDERS));
    for (uint i = 0u; i < count; ++i)
    {
        vec4 occluder = sceneData.planetOccluders[i];
        // Distinct bodies cannot overlap, so a nearby center is the volume's own body.
        vec3 from_body = occluder.xyz - body_center;
        bool is_self = dot(from_body, from_body) < occluder.w * occluder.w;
        vec3 to_occluder = occluder.xyz - center;
        float max_along = dot(to_occluder, sun_dir) + radius;
        if (!is_self && max_along > 0.0 &&
            length(cross(to_occluder, sun_dir)) < occluder.w + max_along * sun_slope + radius)
        {
            mask |= 1u << i;
        }
    }
    return mask;
}

#endif

