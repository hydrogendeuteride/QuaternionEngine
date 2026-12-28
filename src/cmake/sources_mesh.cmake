list(APPEND VULKAN_ENGINE_SOURCES
  # core/picking
  core/picking/line_pick_segment.h
  core/picking/picking_system.h
  core/picking/picking_system_internal.h
  core/picking/picking_system.cpp
  core/picking/picking_system_input.cpp
  core/picking/picking_system_line.cpp
  core/picking/picking_system_owner.cpp
  core/picking/picking_system_selection.cpp

  # core/debug_draw
  core/debug_draw/debug_draw.h
  core/debug_draw/debug_draw.cpp
  core/assets/manager.cpp
  core/assets/async_loader.h
  core/assets/async_loader.cpp

  # core/raytracing
  core/raytracing/raytracing.h
  core/raytracing/raytracing.cpp
  scene/vk_scene_instances.cpp
  scene/vk_scene_physics.cpp
  scene/vk_scene_picking.cpp
  scene/mesh_bvh.h
  scene/mesh_bvh.cpp
  scene/vk_loader.h
  scene/vk_loader.cpp
  scene/vk_loader_load.cpp
  scene/tangent_space.h
  scene/tangent_space.cpp
  render/materials.cpp
  physics/gltf_collider_parser.h
  physics/gltf_collider_parser.cpp
  render/mesh_graph.cpp
  render/passes/geometry.h
  render/passes/geometry.cpp
  render/passes/lighting.h
  render/passes/lighting.cpp
  render/passes/cloud_shadow.h
  render/passes/transparent.h
  render/passes/transparent.cpp
  render/passes/hover_outline.h
  render/passes/hover_outline.cpp
  render/passes/debug_draw.h
  render/passes/debug_draw.cpp
  core/engine_ui/scene_panels.cpp
  core/debug_draw/engine_debug_draw.h
  core/debug_draw/engine_debug_draw.cpp
  core/game_api/game_api_scene.cpp
  core/game_api/game_api_blackbody.cpp
  core/game_api/game_api_debug.cpp
  core/engine_ui/debug_draw_panel.cpp
)
list(APPEND renderer_shaders
    materials/mesh.vert
    materials/mesh.frag
    materials/gbuffer.frag
    lighting/deferred_lighting.frag
    lighting/deferred_lighting_nort.frag
    effects/hover_outline_mask.frag
    effects/hover_outline_blur.frag
    effects/hover_outline_composite.frag
    debug/debug_draw_lines.vert
    debug/debug_lines.frag
)

if(VKR_SHADOWS)
    list(APPEND VULKAN_ENGINE_SOURCES
      render/passes/shadow.h
      render/passes/shadow.cpp
      render/passes/punctual_shadow.h
      render/passes/punctual_shadow.cpp
    )
    list(APPEND renderer_shaders
        lighting/shadow.vert
        lighting/shadow.frag
        lighting/punctual_shadow.vert
        lighting/punctual_shadow.frag
    )
endif()

if(VKR_SSR)
    list(APPEND VULKAN_ENGINE_SOURCES
      render/passes/ssr.h
      render/passes/ssr.cpp
    )
    list(APPEND renderer_shaders
        post/ssr.frag
        post/ssr_rt.frag
    )
endif()
