#include "scene/vk_scene.h"
#include "scene/planet/planet_system.h"
#include "core/context.h"

#include <algorithm>
#include <cmath>
#include <glm/gtx/norm.hpp>

namespace
{
    bool in_planet_umbra(const PlanetSystem &planets, const PlanetSystem::PlanetBody &sun,
                         const WorldVec3 &position)
    {
        const WorldVec3 to_sun = sun.center_world() - position;
        const double sun_dist = glm::length(to_sun);
        if (!(sun_dist > sun.radius_m)) return false;
        const WorldVec3 axis = to_sun / sun_dist;
        const double sun_angle = std::asin(sun.radius_m / sun_dist);
        return std::ranges::any_of(planets.bodies(), [&](const auto &body) {
            if (&body == &sun || !body.in_view() || body.radius_m <= 0.0) return false;
            const WorldVec3 offset = body.center_world() - position;
            const double depth = glm::dot(offset, axis);
            if (depth <= 0.0 || depth >= sun_dist) return false;
            const double distance = glm::length(offset);
            if (distance <= body.radius_m) return true;
            const double separation = std::atan2(glm::length(glm::cross(offset, axis)), depth);
            return separation + sun_angle < std::asin(body.radius_m / distance);
        });
    }
}

std::optional<SceneManager::PlanetBounds> SceneManager::planet_bounds(std::string_view name) const
{
    const auto *body = _planetSystem ? _planetSystem->find_body_by_name(name) : nullptr;
    if (!body) return std::nullopt;
    return PlanetBounds{body->center_world(), body->radius_m, body->terrain};
}

void SceneManager::update_planet_light(glm::vec3 &direction)
{
    const auto *source = _planetSystem->find_body_by_name(_sunlight_body);
    if (source && source->stellar)
    {
        if (const auto *star = _planetSystem->nearest_star(mainCamera.position_world)) _sunlight_body = star->name;
    }
    if (!_sunlight_body.empty() && _planetSystem->enabled())
    {
        const auto *sun = _planetSystem->find_body_by_name(_sunlight_body);
        if (sun && sun->radius_m > 0.0)
        {
            sceneData.sunlightColor *= glm::vec4(sun->stellar_color, static_cast<float>(sun->luminosity_solar));
            sceneData.sunPositionRadius = glm::vec4(sun->position.relative_to(_render_origin), sun->radius_m);
            // Camera-local shadow cascades use parallel rays along the local sunlight direction.
            const WorldVec3 from_sun = mainCamera.world_position().relative_to(sun->position);
            const double distance = glm::length(from_sun);
            if (distance > 0.0)
            {
                direction = glm::vec3(from_sun / distance);
            }
        }
    }
    if (_context->renderer.atmosphere && _context->enableAtmosphere && _planetSystem->enabled())
    {
        const auto &atmosphere = _context->atmosphere;
        const auto *body = atmosphere.diffuseSky > 0.0f
            ? _planetSystem->find_body_by_name(atmosphere.bodyName) : nullptr;
        if (body && body->in_view() && body->radius_m > 0.0 && atmosphere.atmosphereHeightM > 0.0f &&
            atmosphere.intensity > 0.0f)
        {
            const glm::vec3 absorption = atmosphere.absorptionColor * atmosphere.absorptionStrength;
            const glm::vec3 zenith_depth = (atmosphere.rayleighScattering + absorption) * atmosphere.rayleighScaleHeightM +
                                           atmosphere.mieScattering * atmosphere.mieScaleHeightM;
            sceneData.atmosphereSurface = glm::vec4(body->position.relative_to(_render_origin), body->radius_m);
            sceneData.atmosphereIrradiance = glm::vec4(zenith_depth, atmosphere.diffuseSky);
            double min_height = 0.0;
            double max_height = 0.0;
            if (body->terrain && !body->terrain_height_dir.empty())
            {
                min_height = std::min(0.0, body->terrain_height_offset_m);
                max_height = std::max(0.0, body->terrain_height_offset_m + body->terrain_height_max_m);
            }
            // The poles of an oblate body lie below its equatorial radius.
            min_height -= body->radius_m * body->shape.flattening;
            sceneData.atmosphereTerrain = glm::vec4(min_height, max_height, 0.0f, 0.0f);
        }
    }
}

bool SceneManager::planet_in_cascades() const
{
    if (!_planetSystem || !_planetSystem->enabled()) return false;
    auto point_in_any_cascade = [&](const glm::vec3 &p_local) -> bool
    {
        for (int ci = 0; ci < kShadowCascadeCount; ++ci)
        {
            const glm::vec4 clip = sceneData.lightViewProjCascades[ci] * glm::vec4(p_local, 1.0f);
            if (std::abs(clip.w) < 1.0e-6f)
            {
                continue;
            }

            const glm::vec3 ndc = glm::vec3(clip) * (1.0f / clip.w);
            if (std::abs(ndc.x) <= 1.0f &&
                std::abs(ndc.y) <= 1.0f &&
                ndc.z >= 0.0f &&
                ndc.z <= 1.0f)
            {
                return true;
            }
        }
        return false;
    };

    for (const PlanetSystem::PlanetBody &body : _planetSystem->bodies())
    {
        if (!body.in_view() || body.radius_m <= 0.0)
        {
            continue;
        }

        const WorldVec3 to_cam = mainCamera.world_position().relative_to(body.position);
        const double dist2 = glm::dot(to_cam, to_cam);
        if (!(dist2 > 1.0e-16))
        {
            continue;
        }

        const double dist = std::sqrt(dist2);
        const WorldVec3 dir = to_cam * (1.0 / dist);
        const glm::vec3 surface_local(body.position.relative_to(_render_origin) + dir * body.radius_m);

        if (point_in_any_cascade(surface_local))
        {
            return true;
        }
    }
    return false;
}

void SceneManager::addInspectionLight(float exposure)
{
    const auto &target = cameraRig.orbit_settings().target;
    const auto mode = cameraRig.mode();
    if (!target.inspection_light || sceneData.lightCounts.x >= kMaxPunctualLights ||
        (mode != CameraMode::Orbit && mode != CameraMode::Explore) ||
        !_planetSystem || !_planetSystem->enabled())
        return;

    CameraTrackingPose pose{};
    const auto *sun = _planetSystem->find_body_by_name(_sunlight_body);
    if (!sun || sun->radius_m <= 0.0 || !cameraRig.resolve_tracking_target(*this, target, pose))
        return;

    const double distance = glm::length(mainCamera.position_world - pose.position);
    if (!(distance > 0.0 && distance < 2000.0) || !in_planet_umbra(*_planetSystem, *sun, pose.position))
        return;

    // Cancel the current frame's night exposure boost for the camera light only.
    const float intensity = float(0.4 * distance * distance) / std::max(1.0f, exposure);
    const auto offset = glm::dquat(mainCamera.orientation) * WorldVec3(-0.32, 0.25, 0.0) * distance;
    auto &light = sceneData.punctualLights[sceneData.lightCounts.x++];
    light.position_radius = glm::vec4(_camera_position_local + glm::vec3(offset), float(distance * 2.0 + 8.0));
    light.color_intensity = glm::vec4(1.0f, 0.97f, 0.92f, intensity);
}

SceneManager::PlanetShadowSummary SceneManager::updatePlanets(const WorldVec3 &origin_world)
{
    for (glm::vec4 &occluder : sceneData.planetOccluders)
    {
        occluder = glm::vec4(0.0f);
    }
    for (glm::vec4 &shape : sceneData.planetOccluderShapes)
    {
        shape = glm::vec4(0.0f, 1.0f, 0.0f, 1.0f);
    }
    for (uint32_t i = 0; i < 4; ++i)
    {
        sceneData.planetOccluderShine[i] = glm::vec4(0.0f, 0.0f, 0.0f, 1.0f);
        sceneData.planetOccluderRefraction[i] = glm::vec4(0.0f);
    }

    PlanetShadowSummary summary{};
    if (!_planetSystem)
    {
        return summary;
    }
    _planetSystem->update_and_emit(*this, mainDrawContext);
    _planetSystem->ring_atlas().update();
    if (!_planetSystem->enabled())
    {
        return summary;
    }

    struct PlanetCandidate
    {
        const PlanetSystem::PlanetBody *body = nullptr;
        double score = 0.0;
    };

    std::vector<PlanetCandidate> candidates;
    candidates.reserve(_planetSystem->bodies().size());

    for (const PlanetSystem::PlanetBody &body : _planetSystem->bodies())
    {
        if (!body.in_view() || !(body.radius_m > 0.0) || body.name == _sunlight_body)
        {
            continue;
        }

        const WorldVec3 to_cam = mainCamera.world_position().relative_to(body.position);
        const double dist2 = glm::dot(to_cam, to_cam);
        const double dist = (dist2 > 1.0e-16) ? std::sqrt(dist2) : 0.0;
        const double score = (dist > 0.0) ? (body.radius_m / dist) : 1.0e30;
        candidates.push_back(PlanetCandidate{&body, score});
    }

    std::sort(candidates.begin(), candidates.end(),
              [](const PlanetCandidate &a, const PlanetCandidate &b)
              {
                  return a.score > b.score;
              });

    summary.occluder_count = static_cast<uint32_t>(std::min<size_t>(4, candidates.size()));
    for (uint32_t i = 0; i < summary.occluder_count; ++i)
    {
        const PlanetSystem::PlanetBody &body = *candidates[i].body;
        const glm::vec3 center_local = glm::vec3(body.position.relative_to(_render_origin));
        const float radius_m = static_cast<float>(std::max(0.0, body.radius_m));
        sceneData.planetOccluders[i] = glm::vec4(center_local, radius_m);
        const glm::dvec3 pole = body.body_to_world * glm::dvec3(0.0, 1.0, 0.0);
        sceneData.planetOccluderShapes[i] = glm::vec4(glm::vec3(pole), static_cast<float>(body.polar_scale()));
        const PlanetOptics &optics = body.optics;
        sceneData.planetOccluderShine[i] = glm::vec4(optics.albedo, std::max(optics.faint_light_gain, 1.0f));
        if (optics.refraction.enabled())
        {
            const PlanetRefraction &refr = optics.refraction;
            sceneData.planetOccluderRefraction[i] =
                    glm::vec4(refr.optical_depth, refr.scale_height_m, refr.deflection_rad, refr.floor_m);
        }
    }

    for (const PlanetCandidate &candidate : candidates)
    {
        if (summary.ring_count == kMaxPlanetRings)
        {
            break;
        }
        const PlanetSystem::PlanetBody &body = *candidate.body;
        const glm::dvec2 range = _planetSystem->ring_atlas().radius_range(body.ring_slot);
        if (body.ring_slot < 0 || !(range.y > range.x))
        {
            continue;
        }
        GPUPlanetRing &ring = sceneData.planetRings[summary.ring_count++];
        ring.center_radius = glm::vec4(glm::vec3(body.position.relative_to(_render_origin)), body.radius_m);
        ring.normal_slot = glm::vec4(glm::quat(body.body_to_world) * body.ring_normal, static_cast<float>(body.ring_slot));
        ring.extent = glm::vec4(glm::vec2(range / body.radius_m), body.ring_planet_albedo, 0.0f);
    }

    return summary;
}
