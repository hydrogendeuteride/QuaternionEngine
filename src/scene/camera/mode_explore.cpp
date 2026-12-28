#include "mode_explore.h"

#include <scene/camera.h>
#include <scene/planet/planet_system.h>
#include <scene/vk_scene.h>

#include <algorithm>
#include <cmath>

ExploreCameraMode::ExploreCameraMode(OrbitCameraSettings &tracking, FreeCameraSettings &flight)
    : _tracking(tracking), _flight(flight), _movement(flight)
{
}

void ExploreCameraMode::on_activate(SceneManager &scene, Camera &camera)
{
    _movement.on_activate(scene, camera);
    update_target(scene, camera);
}

void ExploreCameraMode::release_mouse(InputSystem &input)
{
    if (_dragging)
    {
        input.set_mouse_capture(false);
    }
    _button.reset();
    _dragging = false;
}

void ExploreCameraMode::process_input(SceneManager &scene, Camera &camera, InputSystem &input,
                                      bool ui_capture_keyboard, bool ui_capture_mouse)
{
    for (const InputEvent &event : input.events())
    {
        if (event.type == InputEvent::Type::MouseButtonUp && _button == event.mouse_button)
        {
            release_mouse(input);
        }
        else if (ui_capture_mouse && !_dragging)
        {
            continue;
        }
        else if (event.type == InputEvent::Type::MouseButtonDown && !_button &&
                 (event.mouse_button == MouseButton::Right ||
                  (event.mouse_button == MouseButton::Left && !event.mods.shift)))
        {
            _button = event.mouse_button;
            _press_pos = event.mouse_pos;
        }
        else if (event.type == InputEvent::Type::MouseMove && _button)
        {
            glm::vec2 delta = event.mouse_delta;
            if (!_dragging)
            {
                delta = event.mouse_pos - _press_pos;
                constexpr float threshold = CameraRig::drag_threshold_px;
                if (glm::dot(delta, delta) <= threshold * threshold)
                {
                    continue;
                }
                input.set_mouse_capture(true);
                _dragging = true;
            }
            if (_button == MouseButton::Left)
            {
                _look_delta += delta;
            }
            else
            {
                _orbit_delta += delta;
            }
        }
        else if (event.type == InputEvent::Type::MouseWheel)
        {
            _flight.adjust_move_speed(event.wheel_delta.y);
        }
    }

    const InputState &state = input.state();
    if (_button && (!state.focused() || !state.mouse_down(*_button)))
    {
        release_mouse(input);
    }
    if ((!ui_capture_keyboard && (state.key_down(Key::W) || state.key_down(Key::A) ||
                                  state.key_down(Key::S) || state.key_down(Key::D) ||
                                  state.key_down(Key::Q) || state.key_down(Key::E))) ||
        _dragging || _look_delta != glm::vec2(0.0f) || _orbit_delta != glm::vec2(0.0f))
        _arrival_distance.reset();
    _movement.process_input(scene, camera, input, ui_capture_keyboard || !state.focused(), true);
}

void ExploreCameraMode::update_target(SceneManager &scene, Camera &camera)
{
    const WorldVec3 origin = scene.getCameraRig().update_origin();
    // Keep the previous target in the same frame as the eye across cell boundaries.
    if (_frame && origin != _previous_origin)
        _frame->pose.position = StellarPosition::compose(_previous_origin, _frame->pose.position).relative_to(origin);
    _previous_origin = origin;
    TargetFrame next{};
    if (!scene.getCameraRig().resolve_tracking_target(scene, _tracking.target, next.pose))
    {
        _frame.reset();
        _arrival_distance.reset();
        return;
    }
    next.target = _tracking.target;
    const bool same_target = _frame && _frame->target == next.target;
    if (_tracking.sync_rotation.has_value())
    {
        next.synced = *_tracking.sync_rotation;
    }
    else if (next.pose.body_radius_m > 0.0)
    {
        // Until the camera pose is transported, measure it against the last frame's body center.
        const CameraTrackingPose &previous = same_target ? _frame->pose : next.pose;
        const WorldVec3 center = previous.position - previous.rotation * WorldVec3(next.target.local_offset);
        // Enter below one body radius of altitude; leave above 1.1 radii to avoid toggling at the boundary.
        const double limit = (same_target && _frame->synced ? 2.1 : 2.0) * next.pose.body_radius_m;
        next.synced = glm::distance(camera.position_world, center) < limit;
    }
    if (same_target)
    {
        if (next.synced && _frame->synced)
        {
            const auto turn = next.pose.rotation * glm::conjugate(_frame->pose.rotation);
            camera.position_world = next.pose.position + turn * (camera.position_world - _frame->pose.position);
            camera.orientation = glm::normalize(glm::quat(turn * glm::dquat(camera.orientation)));
        }
        else if (!_arrival_distance || glm::distance(camera.position_world, next.pose.position) < 100.0 * next.pose.body_radius_m)
            camera.position_world += next.pose.position - _frame->pose.position;
    }
    _frame = std::move(next);
}

void ExploreCameraMode::orbit(Camera &camera, const WorldVec3 &center) const
{
    const WorldVec3 offset = camera.position_world - center;
    if (!(glm::dot(offset, offset) > 0.0))
    {
        return;
    }

    // Keep the pivot fixed on screen even when the tracking frame rolls beneath the camera.
    const glm::dquat view = glm::normalize(glm::dquat(camera.orientation));
    const glm::dvec2 delta = glm::dvec2(_orbit_delta) * double(_tracking.look_sensitivity);
    const glm::dquat yaw = glm::angleAxis(delta.x, WorldVec3(0, 1, 0));
    const glm::dquat pitch = glm::angleAxis(delta.y, WorldVec3(1, 0, 0));
    const glm::dquat next = glm::normalize(view * yaw * pitch);
    camera.position_world = center + next * (glm::conjugate(view) * offset);
    camera.orientation = glm::quat(next);
}

void ExploreCameraMode::update(SceneManager &scene, Camera &camera, float dt)
{
    update_target(scene, camera);
    if (_arrival_distance && _frame)
    {
        const WorldVec3 offset = camera.position_world - _frame->pose.position;
        const double distance = glm::length(offset);
        const WorldVec3 outward = distance > 0.0 ? offset / distance : WorldVec3(0, 0, 1);
        double arrival = *_arrival_distance;
        WorldVec3 forward = -outward;
        auto *planets = scene.get_planet_system();
        const auto *body = planets ? planets->find_body_by_name(_tracking.target.name) : nullptr;
        if (body && body->terrain && distance < 1.1 * body->radius_m)
        {
            const double surface = body->radius_m + planets->sample_terrain_displacement_m(*body, outward);
            if (scene.getCameraRig().terrain_surface_clamp_enabled())
                arrival = std::max(arrival, surface + scene.getCameraRig().terrain_surface_clearance_m());
            // At low altitude tilt from a nadir view toward the local horizon.
            const WorldVec3 north = body->body_to_world * WorldVec3(0, 1, 0);
            const WorldVec3 tangent = north - outward * glm::dot(outward, north);
            if (glm::length(tangent) > 1e-6)
            {
                const double tilt = 1.35 * (1.0 - glm::smoothstep(0.0, 0.1, (distance - surface) / body->radius_m));
                forward = std::cos(tilt) * forward + std::sin(tilt) * glm::normalize(tangent);
            }
        }
        const double remaining = distance - arrival;
        const double step = remaining * -std::expm1(-2.5 * dt);
        if (std::abs(remaining) < 0.05)
        {
            camera.position_world = _frame->pose.position + outward * arrival;
            _arrival_distance.reset();
        }
        else
            camera.position_world -= outward * step;
        const WorldVec3 up = std::abs(forward.y) < 0.98 ? WorldVec3(0, 1, 0) : WorldVec3(0, 0, 1);
        const glm::quat facing(glm::quatLookAtRH(forward, up));
        camera.orientation = glm::normalize(glm::slerp(camera.orientation, facing, 1.0f - std::exp(-8.0f * dt)));
        _tracking.distance = glm::length(camera.position_world - _frame->pose.position);
        return;
    }
    if (_frame && _orbit_delta != glm::vec2(0.0f))
    {
        orbit(camera, _frame->pose.position);
    }
    if (_look_delta != glm::vec2(0.0f))
    {
        const glm::quat yaw = glm::angleAxis(_look_delta.x * _flight.look_sensitivity, glm::vec3(0, 1, 0));
        const glm::quat pitch = glm::angleAxis(-_look_delta.y * _flight.look_sensitivity, glm::vec3(1, 0, 0));
        camera.orientation = glm::normalize(camera.orientation * yaw * pitch);
    }
    _look_delta = glm::vec2(0.0f);
    _orbit_delta = glm::vec2(0.0f);
    _movement.update(scene, camera, dt);
    if (_frame)
    {
        _tracking.distance = glm::length(camera.position_world - _frame->pose.position);
    }
}
