#ifndef PLANET_SHINE_GLSL
#define PLANET_SHINE_GLSL

// Sunlight reflected by nearby bodies onto ships and moons. Each analytic occluder with an
// albedo acts as a sphere light whose mean radiance follows its sunlit phase.
// Requires lighting_common.glsl (evaluate_brdf) and planet_shadow.glsl.

// Lambert sphere brightness against phase angle, 1 at full phase.
float lambert_phase(float cos_phase)
{
    float angle = acos(clamp(cos_phase, -1.0, 1.0));
    return (sin(angle) + (3.14159265 - angle) * cos(angle)) / 3.14159265;
}

// Irradiance from a uniform sphere of unit radiance, clipped by the receiver's horizon
// (Lagarde and de Rousiers 2014). sin_size2 is sin^2 of its angular radius.
float sphere_light_irradiance(float cos_theta, float sin_size2)
{
    if (cos_theta * cos_theta > sin_size2)
    {
        return 3.14159265 * sin_size2 * max(cos_theta, 0.0);
    }
    float sin_theta = sqrt(max(1.0 - cos_theta * cos_theta, 0.0));
    float x = sqrt(max(1.0 / sin_size2 - 1.0, 0.0));
    float y = -x * cos_theta / max(sin_theta, 1e-6);
    float sin_theta_y = sin_theta * sqrt(max(1.0 - y * y, 0.0));
    float irradiance = (cos_theta * acos(clamp(y, -1.0, 1.0)) - x * sin_theta_y) * sin_size2 +
                       atan(sin_theta_y, x);
    return max(irradiance, 0.0);
}

// Other occluders hiding part of the source disk, such as a moon between a ship and its planet.
float planet_shine_visibility(vec3 p, vec3 dir, float distance, float slope, uint source, uint count)
{
    float visibility = 1.0;
    for (uint j = 0u; j < count; ++j)
    {
        if (j == source)
        {
            continue;
        }
        vec4 occluder = sceneData.planetOccluders[j];
        vec3 to_occluder = occluder.xyz - p;
        float along = dot(to_occluder, dir);
        if (along <= 0.0 || along >= distance)
        {
            continue;
        }
        float separation = length(cross(to_occluder, dir));
        visibility = min(visibility, sun_disk_visibility(separation, occluder.w, max(along * slope, 1.0)));
    }
    return visibility;
}

// Reflected light at p as a multiple of the local sunlight color. on_planet skips the body p
// belongs to, which already gets its own sky and ground light.
vec3 planet_shine(vec3 p, vec3 N, vec3 V, vec3 albedo, float roughness, float metallic, bool on_planet)
{
    vec3 total = vec3(0.0);
    uint count = min(sceneData.lightCounts.z, uint(MAX_PLANET_OCCLUDERS));
    float receiver_sun = sunlight_irradiance_scale(p);
    for (uint i = 0u; i < count; ++i)
    {
        vec4 shine = sceneData.planetOccluderShine[i];
        if (max(shine.r, max(shine.g, shine.b)) <= 0.0)
        {
            continue;
        }
        vec4 occluder = sceneData.planetOccluders[i];
        vec3 to_center = occluder.xyz - p;
        float distance2 = dot(to_center, to_center);
        float radius2 = occluder.w * occluder.w;
        if (on_planet && distance2 < radius2 * 1.1025)
        {
            continue;
        }
        float distance = sqrt(max(distance2, 1.0));
        vec3 L = to_center / distance;
        float sin_size2 = min(radius2 / max(distance2, 1.0), 1.0);
        float irradiance = sphere_light_irradiance(dot(N, L), sin_size2);
        if (irradiance <= 0.0)
        {
            continue;
        }
        float cos_phase = dot(-L, sunlight_direction_at(occluder.xyz));
        // The visible surface cap ends at acos(radius / distance) from the subpoint.
        // Its sunward edge must reach the terminator for any sunlight to reflect.
        float sin_cap = sqrt(max(1.0 - sin_size2, 0.0));
        if (cos_phase <= -sin_cap)
        {
            continue;
        }
        float phase = mix(lambert_phase(cos_phase), max(cos_phase, 0.0), sin_size2);
        if (cos_phase < 0.0)
        {
            // Fade the last crescent without dimming distant bodies at ordinary phases.
            float width = min(sin_cap, occluder.w / distance);
            phase *= smoothstep(0.0, width, cos_phase + sin_cap);
        }
        if (phase <= 0.0)
        {
            continue;
        }
        float slope = sqrt(sin_size2 / max(1.0 - sin_size2, 1e-6));
        float visibility = planet_shine_visibility(p, L, distance, slope, i, count);
        if (visibility <= 0.0)
        {
            continue;
        }
        float sun_ratio = sunlight_irradiance_scale(occluder.xyz) / max(receiver_sun, 1e-12);
        vec3 light = shine.rgb * (phase * irradiance * visibility * sun_ratio / 3.14159265);
        light = faint_light_lift(light, shine.w);

        // Diffuse over the whole disk; specular along its center with roughness widened by its size.
        float NoL = dot(N, L);
        vec3 brdf = (1.0 - metallic) * albedo / 3.14159265;
        if (NoL > 0.0)
        {
            float wide = sqrt(clamp(roughness * roughness + 0.5 * sqrt(sin_size2), 0.0, 1.0));
            vec3 full = evaluate_brdf(N, V, L, albedo, wide, metallic) / NoL;
            brdf = mix(brdf, full, smoothstep(0.0, 0.2, NoL));
        }
        total += brdf * light;
    }
    return total;
}

#endif
