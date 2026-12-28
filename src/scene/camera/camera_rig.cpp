#include "camera_rig.h"

#include <scene/camera/mode_chase.h>
#if VKR_PLANET
#include <scene/camera/mode_explore.h>
#endif

#include <scene/camera/mode_fixed.h>
#include <scene/camera/mode_follow.h>
#include <scene/camera/mode_free.h>
#include <scene/camera/mode_orbit.h>
#include <scene/camera.h>
#if VKR_PLANET
#include <scene/planet/planet_system.h>
#endif
#include <scene/vk_scene.h>

#include <core/input/input_system.h>

#include <algorithm>
#include <cmath>
#include <limits>

namespace
{
    std::unique_ptr<ICameraMode> make_mode(CameraMode mode,
                                           FreeCameraSettings &free_settings,
                                           OrbitCameraSettings &orbit_settings,
                                           FollowCameraSettings &follow_settings,
                                           ChaseCameraSettings &chase_settings,
                                           FixedCameraSettings &fixed_settings)
    {
        switch (mode)
        {
#if VKR_PLANET
            case CameraMode::Surface:
            case CameraMode::Explore: return std::make_unique<ExploreCameraMode>(orbit_settings, free_settings);
#endif

            case CameraMode::Free: return std::make_unique<FreeCameraMode>(free_settings);
            case CameraMode::Orbit: return std::make_unique<OrbitCameraMode>(orbit_settings);
            case CameraMode::Follow: return std::make_unique<FollowCameraMode>(follow_settings);
            case CameraMode::Chase: return std::make_unique<ChaseCameraMode>(chase_settings);
            case CameraMode::Fixed: return std::make_unique<FixedCameraMode>(fixed_settings);
            default: return std::make_unique<FreeCameraMode>(free_settings);
        }
    }

#if VKR_PLANET
    bool is_surface_body(const PlanetSystem::PlanetBody &body)
    {
        return body.visible && body.terrain && body.radius_m > 0.0;
    }

    const PlanetSystem::PlanetBody *find_surface_body(SceneManager &scene, std::string_view name)
    {
        PlanetSystem *planets = scene.get_planet_system();
        const auto *body = planets && planets->enabled() ? planets->find_body_by_name(name) : nullptr;
        return body && is_surface_body(*body) ? body : nullptr;
    }

    const PlanetSystem::PlanetBody *nearest_surface(SceneManager &scene, const Camera &camera)
    {
        const PlanetSystem *planets = scene.get_planet_system();
        if (!planets || !planets->enabled())
        {
            return nullptr;
        }
        const PlanetSystem::PlanetBody *nearest = nullptr;
        double distance = std::numeric_limits<double>::infinity();
        for (const auto &body : planets->bodies())
        {
            if (!is_surface_body(body))
            {
                continue;
            }
            const double altitude = std::abs(glm::length(camera.world_position().relative_to(body.position)) - body.radius_m);
            if (altitude < distance)
            {
                nearest = &body;
                distance = altitude;
            }
        }
        return nearest;
    }

    void place_above_surface(PlanetSystem &planets, const PlanetSystem::PlanetBody &body,
                             Camera &camera, double altitude_m)
    {
        const WorldVec3 offset = camera.world_position().relative_to(body.position);
        const double distance = glm::length(offset);
        const WorldVec3 up = distance > 0.0 ? offset / distance : body.body_to_world * WorldVec3(0.0, 0.0, 1.0);
        planets.prepare_terrain_height(body);
        const double height = planets.sample_terrain_displacement_m(body, up);
        camera.precise_position = body.position.translated(up * (body.radius_m + height + altitude_m));
        camera.position_world = camera.precise_position.rounded();

        const WorldVec3 forward = glm::dquat(camera.orientation) * WorldVec3(0.0, 0.0, -1.0);
        WorldVec3 tangent = forward - glm::dot(forward, up) * up;
        if (glm::dot(tangent, tangent) < 1e-8)
        {
            const WorldVec3 axis = std::abs(up.y) < 0.9 ? WorldVec3(0.0, 1.0, 0.0) : WorldVec3(0.0, 0.0, 1.0);
            tangent = axis - glm::dot(axis, up) * up;
        }
        const WorldVec3 view = glm::normalize(glm::normalize(tangent) - 0.25 * up);
        camera.orientation = glm::quat(glm::quatLookAtRH(view, up));
    }

    void clamp_camera_above_terrain(SceneManager &scene, Camera &camera, double surface_clearance_m)
    {
        PlanetSystem *planets = scene.get_planet_system();
        if (!planets || !planets->enabled())
        {
            return;
        }

        const double clearance_m = std::max(0.0, surface_clearance_m);

        const PlanetSystem::PlanetBody *best_body = nullptr;
        WorldVec3 best_dir{0.0, 0.0, 1.0};
        double best_min_dist = 0.0;
        double best_penetration = 0.0;

        for (const PlanetSystem::PlanetBody &body : planets->bodies())
        {
            if (!body.in_view() || !body.terrain || !(body.radius_m > 0.0))
            {
                continue;
            }

            const WorldVec3 to_cam = camera.position_world - body.relative_to(scene.getCameraRig().update_origin());
            const double dist2 = glm::dot(to_cam, to_cam);
            const double dist = (dist2 > 0.0) ? std::sqrt(dist2) : 0.0;
            const WorldVec3 dir = (dist > 1.0e-12) ? (to_cam * (1.0 / dist)) : WorldVec3(0.0, 0.0, 1.0);

            const double displacement_m = planets->sample_terrain_displacement_m(body, dir);
            const double min_dist = body.radius_m + displacement_m + clearance_m;
            const double penetration = min_dist - dist;
            if (penetration > best_penetration)
            {
                best_penetration = penetration;
                best_body = &body;
                best_dir = dir;
                best_min_dist = min_dist;
            }
        }

        if (best_body && best_penetration > 0.0)
        {
            camera.position_world = best_body->relative_to(scene.getCameraRig().update_origin()) + best_dir * best_min_dist;
        }
    }
#endif

} // namespace

CameraRig::CameraRig() = default;
CameraRig::~CameraRig() = default;

void CameraRig::init(SceneManager &scene, Camera &camera)
{
    _scene = &scene;
    _camera = &camera;
    recreate_mode(scene, camera);
}

void CameraRig::set_mode(CameraMode mode, SceneManager &scene, Camera &camera)
{
    if (_mode == mode)
    {
        return;
    }
#if VKR_PLANET
    if (mode == CameraMode::Surface)
    {
        CameraTrackingPose pose{};
        const bool uses_current_target = (_mode == CameraMode::Orbit || _mode == CameraMode::Explore) &&
                !_orbit.target.name.empty() && resolve_tracking_target(scene, _orbit.target, pose);
        if (!uses_current_target)
        {
            if (const auto *body = nearest_surface(scene, camera))
            {
                set_surface_body(body->name, scene, camera);
            }
            return;
        }
        _orbit.sync_rotation = true;
    }
#else
    if (mode == CameraMode::Surface || mode == CameraMode::Explore) return;
#endif
    _mode = mode;
    recreate_mode(scene, camera);
}

#if VKR_PLANET
bool CameraRig::flying() const
{
    return uses_explore_input() && _mode_impl && static_cast<const ExploreCameraMode &>(*_mode_impl).flying();
}

bool CameraRig::fly_to_body(SceneManager &scene, Camera &camera, std::string_view name, double altitude_m)
{
    auto *planets = scene.get_planet_system();
    const auto *body = planets ? planets->find_body_by_name(name) : nullptr;
    if (!body || !body->visible || !std::isfinite(altitude_m) || altitude_m < 0.0) return false;
    _orbit.target = {CameraTargetType::MeshInstance, body->name};
    _orbit.sync_rotation.reset();
    set_mode(CameraMode::Explore, scene, camera);
    static_cast<ExploreCameraMode &>(*_mode_impl).start_flight(body->radius_m + altitude_m);
    return true;
}

void CameraRig::focus_explore(SceneManager &scene, Camera &camera, double distance)
{
    CameraTrackingPose target{};
    if (!resolve_tracking_target(scene, _orbit.target, target)) return;

    // A focus jump can cross systems. Place the eye in the destination cell.
    _update_origin = snap_world(target.position, 0x1p32);
    camera.position_world = camera.relative_to(_update_origin);
    OrbitCameraMode orbit(_orbit);
    orbit.on_activate(scene, camera);
    _orbit.distance = distance;
    _orbit.sync_rotation.reset();
    _surface_free.move_speed = explore_move_speed;
    orbit.update(scene, camera, 0.0f);
    _mode = CameraMode::Explore;
    recreate_mode(scene, camera);
    camera.precise_position = StellarPosition::compose(_update_origin, camera.position_world);
    camera.position_world = camera.precise_position.rounded();
    _update_origin = WorldVec3(0.0);
}

bool CameraRig::set_surface_body(std::string_view name, SceneManager &scene, Camera &camera,
                                 std::optional<double> altitude_m)
{
    const PlanetSystem::PlanetBody *body = find_surface_body(scene, name);
    if (!body || (altitude_m && (!std::isfinite(*altitude_m) || *altitude_m < 0.0)))
    {
        return false;
    }
    if (altitude_m)
    {
        place_above_surface(*scene.get_planet_system(), *body, camera, *altitude_m);
    }
    _orbit.target = {CameraTargetType::MeshInstance, body->name};
    _orbit.sync_rotation = true;
    _mode = CameraMode::Surface;
    recreate_mode(scene, camera);
    return true;
}
#endif

const char *CameraRig::mode_name() const
{
    if (_mode == CameraMode::Surface)
    {
        return "Surface";
    }
    if (_mode_impl)
    {
        return _mode_impl->name();
    }
    return "None";
}

void CameraRig::process_input(InputSystem &input, bool ui_capture_keyboard, bool ui_capture_mouse)
{
    if (_mode_impl && _scene && _camera)
    {
        _mode_impl->process_input(*_scene, *_camera, input, ui_capture_keyboard, ui_capture_mouse);
    }
}

void CameraRig::update(SceneManager &scene, Camera &camera, float dt)
{
    if (_mode == CameraMode::Surface)
    {
        CameraTrackingPose pose{};
        if (!resolve_tracking_target(scene, _orbit.target, pose))
        {
            set_mode(CameraMode::Free, scene, camera);
        }
    }
    WorldVec3 eye = camera.position_world;
#if VKR_PLANET
    if (_mode == CameraMode::Orbit && scene.get_planet_system())
    {
        const auto *target = scene.get_planet_system()->find_body_by_name(_orbit.target.name);
        if (target) eye = target->center_world();
    }
#endif

    const WorldVec3 origin = snap_world(eye, 0x1p32);
    Camera local = camera;
    local.position_world = camera.relative_to(origin);
    _update_origin = origin;
    if (_mode_impl) _mode_impl->update(scene, local, dt);

#if VKR_PLANET
    if (_terrain_surface_clamp_enabled)
    {
        clamp_camera_above_terrain(scene, local, _terrain_surface_clearance_m);
    }
#endif

    camera = local;
    camera.precise_position = StellarPosition::compose(origin, local.position_world);
    camera.position_world = camera.precise_position.rounded();
    _update_origin = WorldVec3(0.0);
}

bool CameraRig::resolve_tracking_target(SceneManager &scene, const CameraTarget &target, CameraTrackingPose &pose) const
{
#if VKR_PLANET
    if (target.type == CameraTargetType::MeshInstance)
    {
        if (PlanetSystem *planets = scene.get_planet_system())
        {
            if (const auto *body = planets->find_body_by_name(target.name))
            {
                pose.rotation = body->body_to_world;
                pose.position = body->relative_to(_update_origin) + pose.rotation * WorldVec3(target.local_offset);
                pose.body_radius_m = body->radius_m;
                return planets->enabled() && body->visible;
            }
        }
    }
#endif

    glm::quat orientation{};
    const bool resolved = resolve_target(scene, target, pose.position, orientation);
    pose.rotation = glm::dquat(orientation);
    pose.body_radius_m = 0.0;
    return resolved;
}

bool CameraRig::resolve_target(SceneManager &scene,
                               const CameraTarget &target,
                               WorldVec3 &out_position_world,
                               glm::quat &out_rotation) const
{
    // Subtract the camera origin before narrowing the render instance to local metres.
    const auto apply_offset = [&](const StellarPosition &position, const glm::quat &rotation) {
        out_position_world = position.relative_to(_update_origin) + WorldVec3(rotation * target.local_offset);
        out_rotation = rotation;
        return true;
    };

    const glm::quat identity(1.0f, 0.0f, 0.0f, 0.0f);
    switch (target.type)
    {
        case CameraTargetType::WorldPoint:
            return apply_offset(StellarPosition(target.world_point), identity);
#if VKR_MESH
        case CameraTargetType::MeshInstance:
            if (const auto *mesh = scene.findMeshInstance(target.name))
                return apply_offset(mesh->position, mesh->rotation);
#if VKR_PLANET
            if (auto *planets = scene.get_planet_system())
                if (const auto *body = planets->find_body_by_name(target.name))
                    return apply_offset(body->position, identity);
#endif

            return false;
        case CameraTargetType::GLTFInstance:
            if (const auto *model = scene.findGLTFInstance(target.name))
                return apply_offset(model->position, model->rotation);
            return false;
#endif

        default:
            return false;
    }
}

void CameraRig::recreate_mode(SceneManager &scene, Camera &camera)
{
    auto &free = uses_explore_input() ? _surface_free : _free;
    _mode_impl = make_mode(_mode, free, _orbit, _follow, _chase, _fixed);
    if (_mode_impl)
    {
        _mode_impl->on_activate(scene, camera);
    }
}

void CameraRig::align_orbit_up_to_target()
{
    if (!_scene)
    {
        return;
    }

    WorldVec3 target_pos{};
    glm::quat target_rot{};
    if (!resolve_target(*_scene, _orbit.target, target_pos, target_rot))
    {
        return;
    }

    // Extract the local up vector (Y axis) from the target's rotation
    const glm::vec3 up = target_rot * glm::vec3(0.0f, 1.0f, 0.0f);
    const float len2 = glm::dot(up, up);
    if (std::isfinite(len2) && len2 > 1.0e-12f)
    {
        _orbit.reference_up = up * (1.0f / std::sqrt(len2));
    }
    else
    {
        _orbit.reference_up = glm::vec3(0.0f, 1.0f, 0.0f);
    }

    if (_mode == CameraMode::Orbit && _mode_impl && _camera)
    {
        _mode_impl->on_activate(*_scene, *_camera);
    }
}

void CameraRig::set_orbit_reference_up(const glm::vec3 &up)
{
    const float len2 = glm::dot(up, up);
    if (std::isfinite(len2) && len2 > 1.0e-12f)
    {
        _orbit.reference_up = up * (1.0f / std::sqrt(len2));
    }
    else
    {
        _orbit.reference_up = glm::vec3(0.0f, 1.0f, 0.0f);
    }

    if (_mode == CameraMode::Orbit && _mode_impl && _scene && _camera)
    {
        _mode_impl->on_activate(*_scene, *_camera);
    }
}
