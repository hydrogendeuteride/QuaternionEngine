list(APPEND VULKAN_ENGINE_SOURCES
  # scene/planet
  scene/planet/cubesphere.h
  scene/planet/cubesphere.cpp
  scene/planet/planet_frame.h
  scene/planet/planet_shape.h
  scene/planet/planet_optics.h
  scene/planet/planet_heightmap.h
  scene/planet/planet_heightmap.cpp
  scene/planet/planet_quadtree.h
  scene/planet/planet_quadtree.cpp
  scene/planet/planet_patch_helpers.h
  scene/planet/planet_patch_helpers.cpp
  scene/planet/planet_ring_profile.h
  scene/planet/planet_ring_profile.cpp
  scene/planet/planet_ring_atlas.h
  scene/planet/planet_ring_atlas.cpp
  scene/planet/planet_system.h
  scene/planet/planet_system.cpp
  scene/planet/planet_terrain.cpp
  core/engine_ui/planet_debug_panels.cpp
  # core/orbit_plot
  core/orbit_plot/orbit_plot.h
  core/orbit_plot/orbit_plot.cpp
  core/game_api/game_api_planets.cpp
  render/passes/cloud_deck.cpp
  render/passes/planet_points.h
  render/passes/planet_points.cpp
  render/passes/planet_rings.h
  render/passes/planet_rings.cpp
  render/passes/sun_disk.h
  render/passes/sun_disk.cpp
  render/passes/orbit_plot.h
  render/passes/orbit_plot.cpp
  scene/planet/planet_scene.cpp
)
list(APPEND renderer_shaders
    planet/cloud_deck.vert
    planet/cloud_deck.frag
    planet/points.vert
    planet/points.frag
    planet/rings.vert
    planet/rings.frag
    background/sun_disk.frag
    debug/debug_lines.vert
)

if(VKR_OCEAN)
    list(APPEND VULKAN_ENGINE_SOURCES
      render/passes/ocean.h
      render/passes/ocean.cpp
    )
    list(APPEND renderer_shaders
        planet/ocean.vert
        planet/ocean.frag
    )
endif()
if(VKR_OCEAN OR VKR_ATMOSPHERE)
    list(APPEND renderer_shaders atmosphere/transmittance_lut.comp)
endif()

if(VKR_ATMOSPHERE)
    list(APPEND VULKAN_ENGINE_SOURCES
      render/passes/atmosphere.h
      render/passes/atmosphere/atmosphere_internal.h
      render/passes/atmosphere/atmosphere_setup.cpp
      render/passes/atmosphere/atmosphere_textures.cpp
      render/passes/atmosphere/atmosphere_history.cpp
      render/passes/atmosphere/atmosphere_graph.cpp
      render/passes/atmosphere/atmosphere_draw.cpp
      render/passes/atmosphere/atmosphere_shadow.cpp
      core/engine_ui/atmosphere_panel.cpp
    )
    list(APPEND renderer_shaders
        atmosphere/aerial_lut.comp
        atmosphere/sky_view_lut.comp
        atmosphere/atmosphere.vert
        atmosphere/atmosphere.frag
        atmosphere/cloud_lowres.frag
        atmosphere/cloud_shadow.frag
        atmosphere/cloud_temporal.frag
        atmosphere/cloud_upscale.frag
    )
endif()
