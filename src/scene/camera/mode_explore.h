#pragma once

#include <scene/camera/camera_rig.h>
#include <scene/camera/mode_free.h>

#include <core/input/input_system.h>

class ExploreCameraMode : public ICameraMode
{
public:
    ExploreCameraMode(OrbitCameraSettings &tracking, FreeCameraSettings &flight);

    const char *name() const override { return "Explore"; }
    bool flying() const { return _arrival_distance.has_value(); }
    void start_flight(double distance) { _arrival_distance = distance; }
    void on_activate(SceneManager &scene, Camera &camera) override;
    void process_input(SceneManager &scene, Camera &camera, InputSystem &input,
                       bool ui_capture_keyboard, bool ui_capture_mouse) override;
    void update(SceneManager &scene, Camera &camera, float dt) override;

private:
    struct TargetFrame
    {
        CameraTarget target{};
        CameraTrackingPose pose{};
        bool synced = false;
    };

    void update_target(SceneManager &scene, Camera &camera);
    void release_mouse(InputSystem &input);
    void orbit(Camera &camera, const WorldVec3 &center) const;

    OrbitCameraSettings &_tracking;
    FreeCameraSettings &_flight;
    FreeCameraMode _movement;
    std::optional<TargetFrame> _frame;
    std::optional<MouseButton> _button;
    glm::vec2 _press_pos{0.0f};
    glm::vec2 _look_delta{0.0f};
    glm::vec2 _orbit_delta{0.0f};
    WorldVec3 _previous_origin{0.0};
    std::optional<double> _arrival_distance;
    bool _dragging = false;
};
