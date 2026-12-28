if(VKR_EFFECTS)
    list(APPEND VULKAN_ENGINE_SOURCES
      render/passes/decal.h
      render/passes/decal.cpp
      render/passes/clouds.h
      render/passes/clouds.cpp
      render/passes/rocket_plume.h
      render/passes/rocket_plume.cpp
      render/passes/mesh_vfx.h
      render/passes/mesh_vfx.cpp
      core/game_api/game_api_mesh_vfx.cpp
      core/game_api/game_api_volumetrics.cpp
      core/game_api/game_api_rocket_plumes.cpp
      core/engine_ui/effects_panel.cpp
    )
    list(APPEND renderer_shaders
        materials/mesh_vfx.frag
        effects/decal.vert
        effects/decal.frag
        effects/clouds.frag
        effects/cloud_voxel_advect.comp
        effects/rocket_plume.frag
    )
endif()

if(VKR_PARTICLES)
    list(APPEND VULKAN_ENGINE_SOURCES
      render/passes/particles.h
      render/passes/particles.cpp
      core/game_api/game_api_particles.cpp
      core/engine_ui/particles_panel.cpp
    )
    list(APPEND renderer_shaders
        particles/particles.frag
        particles/particles.vert
        particles/particles_build_indices.comp
        particles/particles_sort_blocks.comp
        particles/particles_update.comp
    )
endif()
