#include "game_runtime.h"
#include "core/engine.h"
#include "core/input/input_system.h"
#include "core/ui/imgui_system.h"
#include "physics/physics_world.h"
#include "scene/vk_scene.h"

#include "SDL2/SDL.h"

#include <thread>
#include <chrono>

namespace GameRuntime
{
    Runtime::Runtime(VulkanEngine *renderer)
        : _renderer(renderer)
    {
        _api = std::make_unique<GameAPI::Engine>(renderer);
    }

    Runtime::~Runtime() = default;

    void Runtime::set_physics_world(Physics::PhysicsWorld *physics)
    {
        _physics = physics;
    }

    void Runtime::set_audio_system(IAudioSystem *audio)
    {
        _audio = audio;
    }

    void Runtime::update_audio_listener()
    {
        if (!_audio || !_renderer || !_renderer->_sceneManager)
        {
            return;
        }

        auto &cam = _renderer->_sceneManager->getMainCamera();
        glm::vec3 pos = _renderer->_sceneManager->get_camera_local_position();

        glm::vec3 forward = glm::normalize(cam.orientation * glm::vec3(0.0f, 0.0f, -1.0f));
        glm::vec3 up = glm::normalize(cam.orientation * glm::vec3(0.0f, 1.0f, 0.0f));

        _audio->set_listener(pos, forward, up);
    }

    void Runtime::run(IGameCallbacks *game)
    {
        if (!game || !_renderer)
        {
            return;
        }

        _quit_requested = false;

        game->on_init(*this);

        while (!_quit_requested)
        {
            // --- Begin frame: time, input --- //
            _time.begin_frame();
            _renderer->_frame_delta_time_s = _time.delta_time();

            InputSystem *input = _renderer->input();
            if (input)
            {
                input->begin_frame();
                input->pump_events();

                if (input->quit_requested())
                {
                    _quit_requested = true;
                }

                _renderer->freeze_rendering = input->window_minimized();

                if (input->resize_requested())
                {
                    _renderer->resize_requested = true;
                    input->clear_resize_request();
                }
            }

            // --- Process UI and input capture --- //
            const bool ui_capture_mouse = _renderer->ui() && input &&
                    _renderer->ui()->capturesMouseAt(input->state().mouse_position());
            bool ui_capture_keyboard = _renderer->ui() && _renderer->ui()->wantCaptureKeyboard();

            // Native events to UI and picking
            if (input)
            {
                struct DispatchCtx
                {
                    VulkanEngine *engine;
                } ctx{_renderer};

                input->for_each_native_event([](void *user, InputSystem::NativeEventView view) {
                    auto *c = static_cast<DispatchCtx *>(user);
                    if (!c || !c->engine || view.backend != InputSystem::NativeBackend::SDL2 || view.data == nullptr)
                    {
                        return;
                    }
                    const SDL_Event &e = *static_cast<const SDL_Event *>(view.data);
                    if (c->engine->ui())
                    {
                        c->engine->ui()->processEvent(e);
                    }
                }, &ctx);
            }

            uint32_t consumed_mouse_button_mask = 0;
            if (game && input)
            {
                consumed_mouse_button_mask = game->on_pre_input();
            }

            const uint32_t right_mouse_mask = mouse_button_mask(MouseButton::Right);
            CameraRig *rig = _renderer->_sceneManager ? &_renderer->_sceneManager->getCameraRig() : nullptr;
            const bool explore = rig && rig->uses_explore_input();
#if VKR_MESH
            if (_renderer->picking() && input)
            {
                _renderer->picking()->process_input(*input,
                                                    ui_capture_mouse,
                                                    consumed_mouse_button_mask,
                                                    explore);
            }
#endif

            // --- Camera input (if not captured by UI) --- //
            if (rig && input)
            {
                const bool game_capture_mouse =
                        (explore ? consumed_mouse_button_mask : consumed_mouse_button_mask & ~right_mouse_mask) != 0u;
                const auto &pointer = input->state();
                const bool camera_press = pointer.mouse_pressed(MouseButton::Right) ||
                        (explore && pointer.mouse_pressed(MouseButton::Left) && !pointer.modifiers().shift);
                if (rig->uses_free_input() && camera_press &&
                    !ui_capture_mouse && consumed_mouse_button_mask == 0 &&
                    _renderer->ui() && _renderer->ui()->releaseKeyboardFocus())
                {
                    // The scene owns this gesture; finish UI editing before camera movement.
                    ui_capture_keyboard = false;
                }
                rig->process_input(*input, ui_capture_keyboard, ui_capture_mouse || game_capture_mouse);
            }

            // --- Throttle when minimized --- //
            if (_renderer->freeze_rendering)
            {
                std::this_thread::sleep_for(std::chrono::milliseconds(100));
                continue;
            }

            // --- Handle resize --- //
            if (_renderer->resize_requested && game->render_enabled())
            {
                if (_renderer->_swapchainManager)
                {
                    _renderer->_swapchainManager->resize_swapchain(_renderer->_window);
                    if (_renderer->ui())
                    {
                        _renderer->ui()->onSwapchainRecreated();
                    }
                    _renderer->resize_requested = false;
                }
            }

            // --- Fixed update loop --- //
            while (_time.consume_fixed_step())
            {
                game->on_fixed_update(_time.fixed_delta_time());

                if (_physics)
                {
                    _physics->step(_time.fixed_delta_time());
                }
            }

            // --- Variable update --- //
            game->on_update(_time.delta_time());
            if (!game->render_enabled())
            {
                std::this_thread::sleep_for(std::chrono::milliseconds(5));
                continue;
            }

            // --- Audio listener update --- //
            update_audio_listener();
            if (_audio)
            {
                _audio->update();
            }

            // --- Wait for GPU and prepare frame --- //
            VK_CHECK(vkWaitForFences(_renderer->_deviceManager->device(), 1,
                &_renderer->get_current_frame()._renderFence, true, 1000000000));

#if VKR_MESH
            // Commit completed async asset jobs on the main thread.
            if (_renderer->_asyncLoader && _renderer->_sceneManager)
            {
                _renderer->_asyncLoader->pumpMainThread(*_renderer->_sceneManager);
            }

            if (_renderer->_rayManager)
            {
                _renderer->_rayManager->flushPendingDeletes();
                _renderer->_rayManager->pumpBlasBuilds(1);
            }
#endif

            // Commit any completed async IBL load now that the GPU is idle.
            if (_renderer->_iblManager && _renderer->_pendingIBLRequest.active)
            {
                IBLManager::AsyncResult iblRes = _renderer->_iblManager->pumpAsync();
                if (iblRes.completed)
                {
                    if (iblRes.success)
                    {
                        if (_renderer->_pendingIBLRequest.targetVolume >= 0)
                        {
                            _renderer->_activeIBLVolume = _renderer->_pendingIBLRequest.targetVolume;
                        }
                        else
                        {
                            _renderer->_activeIBLVolume = -1;
                            _renderer->_hasGlobalIBL = true;
                        }
                    }
                    else
                    {
                        Logger::warn("[Runtime] Warning: async IBL load failed (specular='{}')",
                                     _renderer->_pendingIBLRequest.paths.specularCube);
                    }
                    _renderer->_pendingIBLRequest.active = false;
                }
            }

            // --- Flush per-frame resources --- ///
            // Invalidate per-frame descriptor sets before destroying resources they reference.
            _renderer->get_current_frame()._frameDescriptors.clear_pools(_renderer->_deviceManager->device());
            _renderer->get_current_frame()._deletionQueue.flush();
            if (_renderer->_renderGraph)
            {
                _renderer->_renderGraph->resolve_timings(
                    static_cast<uint32_t>(_renderer->_frameNumber % FRAME_OVERLAP));
            }

            game->on_prepare_render();
            _renderer->prepare_scene_for_frame();

            // --- ImGui --- //
            if (_renderer->ui())
            {
                _renderer->ui()->beginFrame();
                _renderer->ui()->endFrame();
            }

            // --- Draw --- //
            _renderer->draw();

            // --- Update frame stats --- //
            _renderer->stats.frametime = _time.delta_time() * 1000.0f;
        }

        // App shutdown can destroy descriptor layouts used by reload jobs.
        if (_renderer->_pipelineManager) _renderer->_pipelineManager->stopWorker();
        game->on_before_shutdown();

        // Ensure submitted command buffers are finished before game shutdown code
        // frees ImGui descriptor sets or GPU-backed resources.
        if (_renderer->_deviceManager)
        {
            VK_CHECK(vkDeviceWaitIdle(_renderer->_deviceManager->device()));
        }

        // Call game shutdown
        game->on_shutdown();
    }
} // namespace GameRuntime
