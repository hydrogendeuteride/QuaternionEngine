#ifndef PLANET_TERRAIN_COMMON_GLSL
#define PLANET_TERRAIN_COMMON_GLSL

#include "planet_hexagon.glsl"

bool terrain_material_enabled()
{
    return materialData.extra[3].x > 0.5;
}

// Saturn-like polar hexagon painted into the albedo: extra[8] holds the hexagon (see
// planet_hexagon.glsl). The interior is clearer and bluer; the jet carries bright cloud.
vec3 terrain_hexagon_albedo(vec3 albedo, vec3 bodyDir)
{
    vec4 hex = materialData.extra[8];
    vec2 jet = polar_hexagon(bodyDir, hex);
    albedo = mix(albedo, albedo * vec3(0.84, 0.88, 0.94), jet.y * hex.w);
    return mix(albedo, min(albedo * 1.25 + 0.03, vec3(1.0)), jet.x * hex.w);
}

float terrain_planet_radius_m()
{
    return max(materialData.extra[4].w, 1.0);
}

int terrain_face_index()
{
    return int(materialData.extra[5].x + 0.5);
}

float terrain_detail_normal_strength()
{
    return materialData.extra[5].y;
}

bool terrain_terminator_enabled()
{
    return (materialData.extra[5].w > 0.5) && (materialData.extra[6].x > 0.0);
}

float terrain_height_max_m()
{
    return max(materialData.extra[6].x, 0.0);
}

float terrain_height_offset_m()
{
    return materialData.extra[6].y;
}

#include "planet/cube_face.glsl"

bool cubesphere_direction_to_face_uv(vec3 dir, out int faceIndex, out vec2 uv01)
{
    vec3 d = normalize(dir);
    vec3 ad = abs(d);
    float ma = 1.0;
    vec2 uv = vec2(0.0);

    if (ad.x >= ad.y && ad.x >= ad.z)
    {
        ma = ad.x;
        if (d.x >= 0.0)
        {
            faceIndex = 0;
            uv = vec2(-d.z / ma, -d.y / ma);
        }
        else
        {
            faceIndex = 1;
            uv = vec2(d.z / ma, -d.y / ma);
        }
    }
    else if (ad.y >= ad.x && ad.y >= ad.z)
    {
        ma = ad.y;
        if (d.y >= 0.0)
        {
            faceIndex = 2;
            uv = vec2(d.x / ma, d.z / ma);
        }
        else
        {
            faceIndex = 3;
            uv = vec2(d.x / ma, -d.z / ma);
        }
    }
    else
    {
        ma = ad.z;
        if (d.z >= 0.0)
        {
            faceIndex = 4;
            uv = vec2(d.x / ma, -d.y / ma);
        }
        else
        {
            faceIndex = 5;
            uv = vec2(-d.x / ma, -d.y / ma);
        }
    }

    uv01 = clamp(uv * 0.5 + 0.5, vec2(0.0), vec2(1.0));
    return true;
}

float terrain_sample_height01(vec2 uv, vec2 uv_dx, vec2 uv_dy)
{
    return textureGrad(metalRoughTex, uv, uv_dx, uv_dy).r;
}

vec3 terrain_surface_position_from_height(int faceIndex,
                                          vec2 uv,
                                          float radiusM,
                                          float heightOffset,
                                          float heightScale,
                                          vec2 uv_dx,
                                          vec2 uv_dy)
{
    vec3 dir = cubesphere_face_uv_to_direction(faceIndex, uv);
    float heightM = terrain_sample_height01(uv, uv_dx, uv_dy) * heightScale;
    return dir * (radiusM + heightOffset + heightM);
}

vec3 terrain_shading_normal_from_height(vec2 uv, vec3 radialDir)
{
    float heightScale = terrain_height_max_m();
    if (heightScale <= 0.0)
    {
        return radialDir;
    }

    vec2 texelSize = 1.0 / max(vec2(textureSize(metalRoughTex, 0)), vec2(1.0));
    vec2 uv_dx = dFdx(uv);
    vec2 uv_dy = dFdy(uv);
    float radiusM = terrain_planet_radius_m();
    float heightOffset = terrain_height_offset_m();
    int faceIndex = terrain_face_index();

    // At a face border the clamped taps give a one-sided slope.
    vec2 uvL = vec2(max(uv.x - texelSize.x, 0.0), uv.y);
    vec2 uvR = vec2(min(uv.x + texelSize.x, 1.0), uv.y);
    vec2 uvU = vec2(uv.x, max(uv.y - texelSize.y, 0.0));
    vec2 uvD = vec2(uv.x, min(uv.y + texelSize.y, 1.0));

    vec3 pL = terrain_surface_position_from_height(faceIndex, uvL, radiusM, heightOffset, heightScale, uv_dx, uv_dy);
    vec3 pR = terrain_surface_position_from_height(faceIndex, uvR, radiusM, heightOffset, heightScale, uv_dx, uv_dy);
    vec3 pU = terrain_surface_position_from_height(faceIndex, uvU, radiusM, heightOffset, heightScale, uv_dx, uv_dy);
    vec3 pD = terrain_surface_position_from_height(faceIndex, uvD, radiusM, heightOffset, heightScale, uv_dx, uv_dy);

    vec3 n = cross(pD - pU, pR - pL);
    float len2 = dot(n, n);
    if (len2 <= 1e-8)
    {
        return radialDir;
    }

    n *= inversesqrt(len2);
    if (dot(n, radialDir) < 0.0)
    {
        n = -n;
    }

    // Clamp extreme deviations against the continuous radial direction.
    // Only suppress normals nearly perpendicular to or facing away from the
    // surface - legitimate steep terrain (up to ~80°) passes through untouched.
    float radialAgreement = clamp(dot(n, radialDir), 0.0, 1.0);
    float radialBias = 1.0 - smoothstep(0.0, 0.15, radialAgreement);
    return normalize(mix(n, radialDir, radialBias));
}

vec3 terrain_surface_normal(vec2 uv, vec3 radial, float detailWeight, vec3 bodyGeometricNormal)
{
    vec3 coarse = terrain_shading_normal_from_height(uv, radial);
    vec3 normal = bodyGeometricNormal;
    float magnitude = length(normal);
    if (detailWeight <= 0.0 || magnitude <= 0.0)
    {
        return coarse;
    }
    normal *= (dot(normal, radial) < 0.0 ? -1.0 : 1.0) / magnitude;
    return normalize(mix(coarse, normal, detailWeight));
}

vec3 apply_terrain_detail_normal(vec3 baseNormal, vec2 uv)
{
    if (!terrain_material_enabled())
    {
        return baseNormal;
    }

    float strength = clamp(terrain_detail_normal_strength(), 0.0, 1.0);
    if (abs(strength) <= 1e-4)
    {
        return baseNormal;
    }

    vec3 detail_normal_obj = texture(normalMap, uv).xyz * 2.0 - 1.0;
    float len2 = dot(detail_normal_obj, detail_normal_obj);
    if (len2 <= 1e-5)
    {
        return baseNormal;
    }

    detail_normal_obj *= inversesqrt(len2);
    vec3 mixed_normal = normalize(mix(baseNormal, detail_normal_obj, strength));
    return (dot(mixed_normal, baseNormal) > 0.0) ? mixed_normal : baseNormal;
}

// Analytic gradient of smooth 3D value noise, sampled in planet space.
float rock_hash(uvec3 cell)
{
    uint h = cell.x * 1597334677u;
    h ^= cell.y * 3812015801u ^ cell.z * 2798796415u;
    h = (h ^ (h >> 16)) * 2246822519u;
    return float(h ^ (h >> 13)) * (1.0 / 4294967296.0);
}

float terrain_value_noise(vec3 p)
{
    uvec3 cell = uvec3(ivec3(floor(p)));
    vec3 w = smoothstep(vec3(0.0), vec3(1.0), fract(p));
    float noise = 0.0;
    for (uint i = 0u; i < 8u; ++i)
    {
        uvec3 corner = uvec3(i, i >> 1, i >> 2) & 1u;
        vec3 weights = mix(1.0 - w, w, vec3(corner));
        noise += rock_hash(cell + corner) * weights.x * weights.y * weights.z;
    }
    return noise;
}

float terrain_plain_roughness(float roughness, vec3 radial, vec3 slopeNormal, float oceanCoverage)
{
    float strength = materialData.extra[7].z;
    if (strength <= 0.0)
    {
        return roughness;
    }

    vec3 p = radial * (terrain_planet_radius_m() / 360.0);
    float footprint = max(length(dFdx(p)), length(dFdy(p)));
    float slope = length(cross(slopeNormal, radial));
    float weight = strength * (1.0 - oceanCoverage) * (1.0 - smoothstep(0.04, 0.30, slope));
    if (weight <= 0.0)
    {
        return roughness;
    }

    // Unresolved noise converges to its mean, preserving the distant material.
    float noise = 0.5;
    float coarse = 1.0 - smoothstep(0.22, 0.5, footprint);
    float fine = 1.0 - smoothstep(0.22, 0.5, footprint * 2.3);
    if (coarse > 0.0)
    {
        noise += 0.73 * coarse * (terrain_value_noise(p) - 0.5);
    }
    if (fine > 0.0)
    {
        noise += 0.27 * fine * (terrain_value_noise(p * 2.3 + 13.7) - 0.5);
    }
    return mix(roughness, max(0.04, roughness * 0.92), weight * noise);
}

vec3 rock_gradient(vec3 p)
{
    uvec3 cell = uvec3(ivec3(floor(p)));
    vec3 f = fract(p);
    vec3 w = f * f * (3.0 - 2.0 * f);
    vec3 gradient = vec3(0.0);
    for (uint i = 0u; i < 8u; ++i)
    {
        uvec3 corner = uvec3(i, i >> 1, i >> 2) & 1u;
        vec3 weights = mix(1.0 - w, w, vec3(corner));
        gradient += rock_hash(cell + corner) * (2.0 * vec3(corner) - 1.0)
                    * weights.yzx * weights.zxy;
    }
    return gradient * (6.0 * f * (1.0 - f));
}

vec3 terrain_rock_normal(vec3 normal, vec3 slopeNormal, vec3 radial)
{
    vec3 p = radial * terrain_planet_radius_m();
    float footprint = max(length(dFdx(p)), length(dFdy(p)));
    float slope = length(cross(slopeNormal, radial));
    float mask = smoothstep(0.04, 0.30, slope);
    vec3 gradient = rock_gradient(p / 45.0) * (1.0 - smoothstep(10.0, 22.5, footprint))
                  + rock_gradient(p / 11.0) * (0.55 * (1.0 - smoothstep(2.5, 5.5, footprint)));
    float reliefScale = materialData.extra[7].x;
    float reliefWeight = materialData.extra[7].y * (1.0 - smoothstep(0.22, 0.5, footprint / reliefScale));
    if (reliefWeight > 0.0)
    {
        gradient += reliefWeight * rock_gradient(p / reliefScale);
    }
    return normalize(normal - 0.5 * mask * (gradient - normal * dot(gradient, normal)));
}

vec3 terrain_view_normal(vec3 shadingNormal, vec3 viewDir)
{
    // Height/detail normals can face away from the camera on visible terrain.
    // Keep their tangential detail, but smoothly lift the view component above
    // zero so the BRDF cannot abruptly reject the entire direct-light term.
    const float minFacing = 0.05;
    float facing = dot(shadingNormal, viewDir);
    if (facing >= minFacing)
    {
        return shadingNormal;
    }

    // Matches both value and slope at minFacing; stays positive below it.
    float safeFacing = minFacing * minFacing / (2.0 * minFacing - facing);
    return normalize(shadingNormal + viewDir * (safeFacing - facing));
}

float terrain_terminator_visibility(vec2 uv,
                                    vec3 shadedNormal,
                                    vec3 radialDir,
                                    vec3 sunLocalDir)
{
    if (!terrain_material_enabled() || !terrain_terminator_enabled())
    {
        return 1.0;
    }

    // Use the more sun-facing of the two normals so sloped terrain that is
    // genuinely lit (heightmap normal faces the sun) is not incorrectly
    // shadowed just because the radial normal doesn't.
    vec2 uvDx = dFdx(uv);
    vec2 uvDy = dFdy(uv);
    float NdotL = max(dot(radialDir, sunLocalDir), dot(shadedNormal, sunLocalDir));
    if (NdotL >= 0.35)
    {
        return 1.0;
    }

    vec3 sunTangent = sunLocalDir - radialDir * dot(radialDir, sunLocalDir);
    float sunTanLen = length(sunTangent);
    if (sunTanLen <= 1e-4)
    {
        return 1.0;
    }
    sunTangent /= sunTanLen;

    int faceIndex = terrain_face_index();
    int probeFace = faceIndex;
    vec2 probeUv = uv;
    cubesphere_direction_to_face_uv(normalize(radialDir + sunTangent * 0.01), probeFace, probeUv);
    if (probeFace != faceIndex)
    {
        return 1.0;
    }

    vec2 uvDir = probeUv - uv;
    float uvDirLen = length(uvDir);
    if (uvDirLen <= 1e-5)
    {
        return 1.0;
    }
    uvDir /= uvDirLen;

    vec2 texelSize = 1.0 / max(vec2(textureSize(metalRoughTex, 0)), vec2(1.0));
    float edgeDist = min(min(uv.x, uv.y), min(1.0 - uv.x, 1.0 - uv.y));
    float edgeFade = smoothstep(0.0, 2.0 * max(texelSize.x, texelSize.y), edgeDist);
    if (edgeFade <= 0.0)
    {
        return 1.0;
    }

    float texelStep = max(texelSize.x, texelSize.y);
    float heightScale = terrain_height_max_m();
    float heightOffset = terrain_height_offset_m();
    float radiusM = terrain_planet_radius_m();
    vec3 currentPos = terrain_surface_position_from_height(faceIndex, uv, radiusM, heightOffset,
                                                          heightScale, uvDx, uvDy);
    float sunSlope = dot(sunLocalDir, radialDir) / max(sunTanLen, 1e-4);
    float maxSlope = -1e6;

    for (int tap = 1; tap <= 8; ++tap)
    {
        vec2 sampleUv = uv + uvDir * (float(tap) * 2.0 * texelStep);
        if (any(lessThan(sampleUv, vec2(0.0))) || any(greaterThan(sampleUv, vec2(1.0))))
        {
            return 1.0;
        }

        vec3 samplePos = terrain_surface_position_from_height(faceIndex, sampleUv, radiusM, heightOffset,
                                                             heightScale, uvDx, uvDy);
        vec3 delta = samplePos - currentPos;
        float vertical = dot(delta, radialDir);
        float horizontal = length(delta - radialDir * vertical);
        float slope = vertical / max(horizontal, 1.0);
        maxSlope = max(maxSlope, slope);
    }

    float visibility = 1.0 - smoothstep(sunSlope - 0.02, sunSlope + 0.02, maxSlope);
    return mix(1.0, clamp(visibility, 0.0, 1.0), edgeFade);
}

#endif
