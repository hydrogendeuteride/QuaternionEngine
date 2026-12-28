list(APPEND VULKAN_ENGINE_SOURCES
  # render
  render/pipelines.h
  render/pipelines.cpp
  render/renderpass.h
  render/renderpass.cpp
  render/materials.h
  render/primitives.h

  # render/passes
  render/passes/background.h
  render/passes/background.cpp
  render/output/frame_capture.h
  render/output/frame_capture.cpp
  render/output/recording.h
  render/output/recording.cpp
  render/passes/fxaa.h
  render/passes/fxaa.cpp
  render/passes/imgui_pass.h
  render/passes/imgui_pass.cpp
  render/passes/auto_exposure.h
  render/passes/auto_exposure.cpp
  render/passes/post_pipeline.h
  render/passes/tonemap.h
  render/passes/tonemap.cpp

  # render/graph
  render/graph/types.h
  render/graph/graph.h
  render/graph/graph.cpp
  render/graph/builder.h
  render/graph/builder.cpp
  render/graph/resources.h
  render/graph/resources.cpp
)

set(renderer_shaders
    common/fullscreen.vert
    background/gradient_color.comp
    background/sky.comp
    background/background_env.frag
    post/auto_exposure.comp
    post/bloom.frag
    post/fxaa.frag
    post/tonemap.frag
    post/present_letterbox.frag
)
