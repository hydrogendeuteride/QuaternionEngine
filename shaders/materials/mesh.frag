// For transparent. Also can be used for normal meshes

#version 450

#extension GL_GOOGLE_include_directive : require
#extension GL_EXT_buffer_reference : require
#include "input_structures.glsl"
#include "ibl_common.glsl"
#include "lighting_common.glsl"
#include "planet_shadow.glsl"
#include "blackbody.glsl"
#include "planet_terrain_common.glsl"
#include "planet_ocean_mask_common.glsl"

layout (location = 0) in vec3 inNormal;
layout (location = 1) in vec3 inColor;
layout (location = 2) in vec2 inUV;
layout (location = 3) in vec3 inWorldPos;
layout (location = 4) in vec4 inTangent;
layout (location = 5) in vec3 inObjectPos;
layout (location = 6) in vec3 inObjectNormal;
layout (location = 7) in float inHeightDetail;

layout (location = 0) out vec4 outFragColor;

struct Vertex {
    vec3 position; float uv_x;
    vec3 normal;   float uv_y;
    vec4 color;
    vec4 tangent;
};

layout(buffer_reference, std430) readonly buffer VertexBuffer{
    Vertex vertices[];
};

layout(push_constant) uniform constants
{
    mat4 render_matrix;
    mat3 normal_matrix;
    VertexBuffer vertexBuffer;
    uint objectID;
} PushConstants;

vec3 getCameraLocalPosition() // Derived from sceneData.view (render-local coordinates).
{
    // view = [ R^T  -R^T*C ]
    //        [ 0       1   ]
    // => C = -R * T, where T is view[3].xyz and R = transpose(mat3(view))
    mat3 rotT = mat3(sceneData.view);
    mat3 rot  = transpose(rotT);
    vec3 T    = sceneData.view[3].xyz;
    return -rot * T;
}

void apply_planet_water_override(inout vec3 albedo, inout float roughness, float oceanCoverage)
{
    if (oceanCoverage <= 0.0)
    {
        return;
    }

    float oceanRoughness = clamp(materialData.extra[3].w, 0.04, 1.0);
    roughness = mix(roughness, oceanRoughness, oceanCoverage * oceanCoverage);

    float luma = dot(albedo, vec3(0.2126, 0.7152, 0.0722));
    vec3 oceanTarget = max(mix(vec3(luma), vec3(0.08, 0.11, 0.15), 0.6), vec3(0.05, 0.06, 0.07));
    albedo = mix(albedo, oceanTarget, oceanCoverage * 0.45);
}

void main()
{
    // Base color with material factor and texture
    vec4 baseTex = texture(colorTex, inUV);
    // Alpha from baseColor texture and factor (glTF spec)
    float alpha = clamp(baseTex.a * materialData.colorFactors.a, 0.0, 1.0);
    // Optional alpha-cutout support for MASK materials (alphaCutoff > 0)
    float alphaCutoff = materialData.extra[2].x;
    if (alphaCutoff > 0.0 && alpha < alphaCutoff)
    {
        discard;
    }
    vec3 albedo = inColor * baseTex.rgb * materialData.colorFactors.rgb;
    bool isTerrain = terrain_material_enabled();
    float roughness = clamp(materialData.metal_rough_factors.y, 0.04, 1.0);
    float metallic  = clamp(materialData.metal_rough_factors.x, 0.0, 1.0);
    if (!isTerrain)
    {
        // glTF: metallicRoughnessTexture uses G=roughness, B=metallic
        vec2 mrTex = texture(metalRoughTex, inUV).gb;
        roughness = clamp(mrTex.x * materialData.metal_rough_factors.y, 0.04, 1.0);
        metallic = clamp(mrTex.y * materialData.metal_rough_factors.x, 0.0, 1.0);
    }
    float oceanCoverage = isTerrain ? sample_planet_ocean_coverage(inUV) : 0.0;

    // Normal mapping path for forward/transparent pipeline
    // Expect UNORM normal map; support BC5 (RG) by reconstructing Z from XY.
    vec3 Nn = normalize(inNormal);
    vec3 N = Nn;
    vec3 terrainRadialNormal = Nn;
    vec3 terrainTerminatorNormal = Nn;
    mat3 worldToBody = transpose(PushConstants.normal_matrix);

    if (isTerrain)
    {
        terrainRadialNormal = cubesphere_face_uv_to_direction(terrain_face_index(), inUV);
        albedo = terrain_hexagon_albedo(albedo, terrainRadialNormal);
        vec3 bodyGeometricNormal = worldToBody * cross(dFdx(inWorldPos), dFdy(inWorldPos));
        terrainTerminatorNormal = terrain_surface_normal(inUV, terrainRadialNormal,
                                                         inHeightDetail, bodyGeometricNormal);
        roughness = terrain_plain_roughness(roughness, terrainRadialNormal, terrainTerminatorNormal, oceanCoverage);
        N = apply_terrain_detail_normal(terrainTerminatorNormal, inUV);
        if (materialData.extra[6].z > 0.5)
        {
            N = terrain_rock_normal(N, terrainTerminatorNormal, terrainRadialNormal);
        }
        N = normalize(PushConstants.normal_matrix * N);
    }
    else
    {
        float normalScale = max(materialData.extra[0].x, 0.0);
        if (normalScale > 0.0)
        {
            vec2 enc = texture(normalMap, inUV).xy * 2.0 - 1.0;
            enc *= normalScale;
            float z2 = 1.0 - dot(enc, enc);
            float nz = z2 > 0.0 ? sqrt(z2) : 0.0;
            vec3 Nm = vec3(enc, nz);

            vec3 T = normalize(inTangent.xyz);
            vec3 B = normalize(cross(Nn, T)) * inTangent.w;
            N = normalize(T * Nm.x + B * Nm.y + Nn * Nm.z);
        }
    }
    apply_planet_water_override(albedo, roughness, oceanCoverage);

    vec3 camLocal = getCameraLocalPosition();
    vec3 V = normalize(camLocal - inWorldPos);
    if (isTerrain)
    {
        N = terrain_view_normal(N, V);
    }

    vec3 Lsun = sunlight_direction_at(inWorldPos);
    float sunVis = 1.0;
    if (sceneData.rtParams.y > 0.0)
    {
        // Use a small receiver offset to reduce precision issues near the boundary.
        vec3 wp = inWorldPos + N * 0.0025;
        sunVis = planet_analytic_shadow_visibility(wp, Lsun);
        sunVis = max(sunVis, clamp(sceneData.shadowTuning.x, 0.0, 1.0));
    }
    if (isTerrain)
    {
        sunVis *= terrain_terminator_visibility(inUV, terrainTerminatorNormal, terrainRadialNormal,
                                                worldToBody * Lsun);
    }
    vec3 sunBRDF = evaluate_brdf(N, V, Lsun, albedo, roughness, metallic);
    float solarScale = sunlight_irradiance_scale(inWorldPos);
    vec3 sunlight = sceneData.sunlightColor.rgb * (sceneData.sunlightColor.a * solarScale);
    vec3 direct = sunBRDF * sunlight * sunVis;

    //point lights
    uint pointCount = sceneData.lightCounts.x;
    for (uint i = 0u; i < pointCount; ++i)
    {
        direct += eval_point_light(sceneData.punctualLights[i], inWorldPos, N, V, albedo, roughness, metallic);
    }

    // Spot lights
    uint spotCount = sceneData.lightCounts.y;
    for (uint i = 0u; i < spotCount; ++i)
    {
        direct += eval_spot_light(sceneData.spotLights[i], inWorldPos, N, V, albedo, roughness, metallic);
    }

    // IBL: specular from equirect 2D mips; diffuse from SH
    vec3 R = reflect(-V, N);
    float NdotV = max(dot(N, V), 0.0);
    vec3 prefiltered = sample_specular_env(specular_uv_lod(R, true), roughness);
    vec2 brdf = texture(iblBRDF, vec2(NdotV, roughness)).rg;
    vec3 F0 = mix(vec3(0.04), albedo, metallic);
    vec3 specIBL = prefiltered * (F0 * brdf.x + brdf.y);
    vec3 diffIBL = (1.0 - metallic) * albedo * (sh_eval_irradiance(N) / 3.14159265);
    bool isPlanet = (materialData.extra[2].y > 0.0);
    float planetIndirectFactor = 1.0;
    if (isPlanet)
    {
        float sunFacing = dot(N, Lsun);
        float dayBlend = smoothstep(-0.08, 0.16, sunFacing);
        planetIndirectFactor = mix(0.05, 1.0, dayBlend) * solarScale;
    }

    // Ambient occlusion from texture + strength (indirect only)
    // extra[0].y = AO strength, extra[0].z = hasAO flag (1 = use AO texture)
    float hasAO = materialData.extra[0].z;
    float aoStrength = clamp(materialData.extra[0].y, 0.0, 1.0);
    float ao = 1.0;
    if (hasAO > 0.5 && aoStrength > 0.0)
    {
        float aoTex = texture(occlusionTex, inUV).r;
        ao = 1.0 - aoStrength + aoStrength * aoTex;
    }

    // Emissive:
    // - default: emissive texture * emissiveFactor
    // - optional: object-space blackbody emission (emissiveTex reused as noise)
    vec3 emissive = evaluate_blackbody_emissive(emissiveTex,
        materialData.extra[9], materialData.extra[10], materialData.extra[11],
        materialData.extra[12], materialData.extra[13],
        inObjectPos, inObjectNormal, inUV, sceneData.timeParams.x);
    if (emissive == vec3(0.0) && materialData.extra[9].x <= 0.5)
    {
        vec3 emissiveFactor = materialData.extra[1].rgb;
        if (any(greaterThan(emissiveFactor, vec3(0.0))))
        {
            vec3 emissiveSample = texture(emissiveTex, inUV).rgb;
            emissive = emissiveSample * emissiveFactor;

            // Planet night emission: only show emission on the dark side of planet surfaces
            // Convention: extra[2].y > 0 => planet material
            if (isPlanet)
            {
                float NdotL = max(dot(N, Lsun), 0.0);
                float nightFactor = 1.0 - smoothstep(0.0, 0.15, NdotL);
                float emissiveLuma = dot(emissive, vec3(0.2126, 0.7152, 0.0722));
                float brightMask = smoothstep(0.08, 0.30, emissiveLuma);
                emissive *= nightFactor * brightMask;
            }
        }
    }

    vec3 indirect = (diffIBL + specIBL) * planetIndirectFactor;
    vec3 color = direct + indirect * ao + emissive;

    outFragColor = vec4(color, alpha);
}
