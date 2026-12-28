vec3 diffuse_sky_irradiance(float sunCos, float strength)
{
    return vec3(1.0, 0.55, 0.24) * (strength * smoothstep(-0.15, 0.65, sunCos));
}

vec3 diffuse_sky_scattering(float sunCos, float strength, float mieDensity, vec3 scattering)
{
    // Approximate multiple scattering as a diffuse field concentrated in the lower haze.
    return diffuse_sky_irradiance(sunCos, strength) * (mieDensity / 3.14159265359) * scattering;
}
