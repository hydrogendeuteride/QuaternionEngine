list(APPEND VULKAN_ENGINE_SOURCES
  # scene
  scene/vk_scene.h
  scene/vk_scene_internal.h
  scene/vk_scene.cpp
  scene/vk_scene_update.cpp
  scene/camera.h
  scene/camera.cpp

  # scene/camera
  scene/camera/icamera_mode.h
  scene/camera/camera_rig.h
  scene/camera/camera_rig.cpp
  scene/camera/mode_free.h
  scene/camera/mode_free.cpp
  scene/camera/mode_orbit.h
  scene/camera/mode_orbit.cpp
  scene/camera/mode_follow.h
  scene/camera/mode_follow.cpp
  scene/camera/mode_chase.h
  scene/camera/mode_chase.cpp
  scene/camera/mode_fixed.h
  scene/camera/mode_fixed.cpp
)
if(VKR_PLANET)
    list(APPEND VULKAN_ENGINE_SOURCES scene/camera/mode_explore.h scene/camera/mode_explore.cpp)
endif()
