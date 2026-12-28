#ifndef PLANET_RING_GLSL
#define PLANET_RING_GLSL

// Requires input_structures.glsl. Radii below are in units of the parent planet radius.

// Each slot starts with optics and albedo, followed by shadow opacity rows.
// Keep the layout in sync with PlanetRingAtlas and PlanetRingProfile.
layout(set = 0, binding = 2) uniform sampler2DArray planetRingProfiles;
const int RING_SHADOW_ROWS = 5;
const int RING_LAYERS_PER_SLOT = 2 + RING_SHADOW_ROWS;

struct RingOptics
{
    float tau;
    float dust;
    float structure;
    float wakes;
    vec3 albedo;
};

int ring_slot(GPUPlanetRing ring)
{
    return int(ring.normal_slot.w + 0.5);
}

bool ring_in_range(GPUPlanetRing ring, float radius)
{
    return radius > ring.extent.x && radius < ring.extent.y;
}

float ring_profile_u(GPUPlanetRing ring, float radius)
{
    return (radius - ring.extent.x) / (ring.extent.y - ring.extent.x);
}

// Mip level whose texel matches a radial filter width (planet radii).
float ring_profile_lod(GPUPlanetRing ring, float width)
{
    float texel = (ring.extent.y - ring.extent.x) / float(textureSize(planetRingProfiles, 0).x);
    return log2(max(width / texel, 1.0));
}

float ring_shadow_transmittance(GPUPlanetRing ring, float radius, float lod, float path_scale)
{
    const int last_sample = 4 * RING_SHADOW_ROWS - 1;
    float sample_index = clamp(log2(path_scale), 0.0, float(last_sample));
    int lo = int(sample_index);
    int hi = min(lo + 1, last_sample);
    int layer = RING_LAYERS_PER_SLOT * ring_slot(ring) + 2;
    vec3 uv = vec3(ring_profile_u(ring, radius), 0.5, float(layer + lo / 4));
    vec4 lower = textureLod(planetRingProfiles, uv, lod);
    vec4 upper = lower;
    if (lo / 4 != hi / 4)
    {
        uv.z += 1.0;
        upper = textureLod(planetRingProfiles, uv, lod);
    }
    return 1.0 - mix(lower[lo % 4], upper[hi % 4], fract(sample_index));
}

float ring_wakes_lod(GPUPlanetRing ring, float radius, float lod)
{
    vec3 uv = vec3(ring_profile_u(ring, radius), 0.5, float(RING_LAYERS_PER_SLOT * ring_slot(ring) + 1));
    return textureLod(planetRingProfiles, uv, lod).a;
}

// Derivative-filtered lookup for rasterized ring fragments.
RingOptics ring_optics(GPUPlanetRing ring, float radius)
{
    float u = ring_profile_u(ring, radius);
    float layer = float(RING_LAYERS_PER_SLOT * ring_slot(ring));
    vec4 optics = texture(planetRingProfiles, vec3(u, 0.5, layer));
    vec4 albedo = texture(planetRingProfiles, vec3(u, 0.5, layer + 1.0));
    return RingOptics(optics.x, optics.y, optics.z, albedo.a, albedo.rgb);
}

float ring_hash(uint x)
{
    x ^= x >> 16;
    x *= 0x7feb352du;
    x ^= x >> 15;
    x *= 0x846ca68bu;
    x ^= x >> 16;
    return float(x) * (1.0 / 4294967296.0);
}

float ring_value_noise(float x, uint seed)
{
    float cell = floor(x);
    float t = x - cell;
    t = t * t * (3.0 - 2.0 * t);
    uint i = uint(cell);
    return mix(ring_hash(i ^ seed), ring_hash((i + 1u) ^ seed), t) * 2.0 - 1.0;
}

// Ringlet structure below the profile texel (~9 km), continuing the baked spectrum down to
// ~150 m. Each octave fades out once the pixel footprint (planet radii) approaches its wavelength.
// Returns a multiplier for the optical depth.
float ring_detail(GPUPlanetRing ring, float radius, float footprint, float structure)
{
    if (structure <= 0.0)
    {
        return 1.0;
    }
    float planet_radius = ring.center_radius.w;
    float r_m = max(radius - ring.extent.x, 0.0) * planet_radius;
    float footprint_m = footprint * planet_radius;
    uint seed = uint(ring_slot(ring)) * 0x9e3779b9u + 0x85ebca6bu;
    float sum = 0.0;
    float amp = 1.0;
    float wavelength = 8000.0;
    for (int k = 0; k < 5; ++k)
    {
        float fade = 1.0 - smoothstep(0.35, 0.7, footprint_m / wavelength);
        if (fade <= 0.0)
        {
            break;
        }
        sum += amp * fade * ring_value_noise(r_m / wavelength, seed + uint(k) * 0x632be5abu);
        amp *= 0.65;
        wavelength /= 2.7;
    }
    return exp(1.2 * structure * sum);
}

// Self-gravity wakes: elongated particle clumps trailing ~21 deg from the orbital direction.
// Oblique paths running along the wakes see through the gaps between them, paths across them
// see more material. Returns a multiplier for the optical depth along `dir`.
float ring_wake_factor(vec3 normal, vec3 radial, vec3 dir, float mu, float wakes)
{
    if (wakes <= 0.0)
    {
        return 1.0;
    }
    vec3 azimuthal = cross(normal, radial);
    vec3 along = azimuthal * 0.934 - radial * 0.358;
    vec3 across = cross(normal, along);
    vec2 proj = vec2(dot(dir, along), dot(dir, across));
    float len2 = dot(proj, proj);
    if (len2 < 1e-8)
    {
        return 1.0;
    }
    float cos2 = (proj.x * proj.x - proj.y * proj.y) / len2;
    return 1.0 - wakes * (1.0 - mu) * cos2;
}

// Henyey-Greenstein, normalized so its average over the sphere is 1.
float ring_hg(float cos_scatter, float g)
{
    float g2 = g * g;
    return (1.0 - g2) / pow(max(1.0 + g2 - 2.0 * g * cos_scatter, 1e-4), 1.5);
}

// cos_scatter = dot(propagation in, propagation out) = dot(-to_sun, to_eye).
float ring_phase(float cos_scatter, float dust)
{
    // Macroscopic icy particles backscatter, with a narrow opposition surge.
    float half_phase = 0.5 * acos(clamp(-cos_scatter, -1.0, 1.0));
    float surge = 1.0 + 0.6 / (1.0 + tan(min(half_phase, 1.5)) / 0.02);
    float ice = ring_hg(cos_scatter, -0.35) * surge;
    // Micron dust scatters strongly forward.
    float dust_phase = ring_hg(cos_scatter, 0.75);
    return mix(ice, dust_phase, dust);
}

vec3 ring_chandrasekhar_h(float mu, vec3 albedo)
{
    return (1.0 + 2.0 * mu) / (1.0 + 2.0 * mu * sqrt(max(1.0 - albedo, 0.0)));
}

// Reflectance factor I/F of a plane-parallel particle slab. Single scattering is exact for the
// slab (lit side: diffuse reflection; unlit side: diffuse transmission); multiple scattering uses
// Hapke's isotropic H-function term scaled by the same slab kernel.
// sun_k / view_k: extinction per unit normal optical depth along each path (1/mu without wakes).
// Radiance = I/F * irradiance / PI.
vec3 ring_reflectance(RingOptics o, float mu0, float mu, float sun_k, float view_k, float phase, bool lit_side)
{
    float slab;
    if (lit_side)
    {
        slab = (1.0 - exp(-o.tau * (sun_k + view_k))) / (mu * (sun_k + view_k));
    }
    else
    {
        float d = sun_k - view_k;
        slab = abs(d) * o.tau < 1e-3 ? o.tau / mu * exp(-o.tau * sun_k)
                                     : (exp(-o.tau * view_k) - exp(-o.tau * sun_k)) / (mu * d);
    }
    vec3 multiple = ring_chandrasekhar_h(mu0, o.albedo) * ring_chandrasekhar_h(mu, o.albedo) - 1.0;
    return o.albedo * 0.25 * max(slab, 0.0) * (phase + multiple);
}

// Approximate sunlight reflected by the parent planet onto either ring face, as irradiance.
// local_pos is relative to the planet center in planet radii.
vec3 ring_planetshine_irradiance(GPUPlanetRing ring, vec3 local_pos, vec3 to_sun, vec3 sun_irradiance)
{
    float r = length(local_pos);
    float cos_phase = dot(to_sun, local_pos / r);
    float phase = acos(clamp(cos_phase, -1.0, 1.0));
    // Lambert sphere phase law at the planet, normalized to 1 at full phase.
    float lambert = (sin(phase) + (3.14159265359 - phase) * cos(phase)) / 3.14159265359;
    // Planet disk centered in the ring plane: each face sees half of it at a mean elevation of 4θ/3π.
    float disk = asin(clamp(1.0 / r, 0.0, 1.0));
    float face = 2.0 * disk / (3.0 * 3.14159265359);
    return sun_irradiance * ring.extent.z * lambert * face / (r * r);
}

#endif
