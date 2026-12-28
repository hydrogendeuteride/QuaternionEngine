list(APPEND VULKAN_ENGINE_SOURCES
  # core root
  core/types.h
  core/world.h
  core/stellar_position.h
  core/config.h
  core/display.h
  core/context.h
  core/context.cpp
  core/engine.h
  core/engine.cpp
  core/frame/capture.h
  core/frame/capture.cpp
  core/engine_ui.cpp
  core/engine_ui/panels.h
  core/engine_ui/common.h
  core/engine_ui/asset_panels.cpp
  core/engine_ui/camera_panel.cpp
  core/engine_ui/postfx_panel.cpp
  core/engine_ui/render_controls.cpp
  core/engine_ui/render_inspector.cpp
  core/game_api.h
  core/render_viewport.h
  core/render_viewport.cpp

  # core/math
  core/math/finite.h

  # core/input
  core/input/input_system.h
  core/input/input_system.cpp
  core/input/keybinds.h
  core/input/keybinds.cpp

  # core/ui
  core/ui/imgui_style.h
  core/ui/imgui_style.cpp
  core/ui/imgui_system.h
  core/ui/imgui_system.cpp

  # core/game_api
  core/game_api/game_api.cpp
  core/game_api/game_api_textures.cpp
  core/game_api/game_api_lighting.cpp
  core/game_api/game_api_camera.cpp
  core/game_api/game_api_postfx.cpp

  # core/device
  core/device/device.h
  core/device/device.cpp
  core/device/swapchain.h
  core/device/swapchain.cpp
  core/device/resource.h
  core/device/resource.cpp
  core/device/images.h
  core/device/images.cpp

  # core/descriptor
  core/descriptor/descriptors.h
  core/descriptor/descriptors.cpp
  core/descriptor/manager.h
  core/descriptor/manager.cpp

  # core/pipeline
  core/pipeline/manager.h
  core/pipeline/manager.cpp
  core/pipeline/sampler.h
  core/pipeline/sampler.cpp

  # core/assets
  core/assets/locator.h
  core/assets/locator.cpp
  core/assets/manager.h
  core/assets/texture_cache.h
  core/assets/texture_cache.cpp
  core/assets/ktx_loader.h
  core/assets/ktx_loader.cpp
  core/assets/ibl_manager.h
  core/assets/ibl_manager.cpp

  # core/frame
  core/frame/resources.h
  core/frame/resources.cpp

  # core/util
  core/util/initializers.h
  core/util/initializers.cpp
  core/util/debug.h
  core/util/debug.cpp
  core/util/logger.h
  core/util/logger.cpp
)
