get_target_property(shader_sources vulkan_renderer::renderer VKR_SHADERS)
get_target_property(renderer_src vulkan_renderer::renderer SOURCE_DIR)
get_filename_component(renderer_shaders "${renderer_src}/../shaders" ABSOLUTE)
list(APPEND shader_sources ${VKR_APP_SHADERS})

# The same list drives installation and packaging, even in a reused output folder.
list(REMOVE_DUPLICATES shader_sources)
string(REPLACE ";" "\n" manifest "${shader_sources}")
# A different renderer may have older source files than the previous SPIR-V.
set(renderer_path "${CMAKE_CURRENT_BINARY_DIR}/CMakeFiles/renderer-shaders.txt")
file(GENERATE OUTPUT "${renderer_path}" CONTENT "${renderer_shaders}\n")
set(shader_manifest "${CMAKE_CURRENT_BINARY_DIR}/CMakeFiles/shaders.txt")
file(GENERATE OUTPUT "${shader_manifest}" CONTENT "${manifest}\n")

set(SPIRV_BINARY_FILES "")
foreach(source IN LISTS shader_sources)
    if(source IN_LIST VKR_APP_SHADERS)
        set(shader_root "${PROJECT_SOURCE_DIR}/shaders")
    else()
        set(shader_root "${renderer_shaders}")
    endif()
    set(glsl "${shader_root}/${source}")
    set(spirv "${VULKAN_ENGINE_SHADER_OUTPUT_DIR}/${source}.spv")
    get_filename_component(folder "${spirv}" DIRECTORY)
    string(REPLACE "/" "_" depname "${source}")
    set(depfile "${CMAKE_CURRENT_BINARY_DIR}/CMakeFiles/${depname}.d")
    add_custom_command(
        OUTPUT "${spirv}"
        COMMAND "${CMAKE_COMMAND}" -E make_directory "${folder}"
        COMMAND "${GLSL_VALIDATOR}" -V --target-env vulkan1.2 --target-env spirv1.5
                "-I${shader_root}" --depfile "${depfile}" "${glsl}" -o "${spirv}"
        DEPENDS "${glsl}" "${renderer_path}"
        DEPFILE "${depfile}"
        VERBATIM
    )
    list(APPEND SPIRV_BINARY_FILES "${spirv}")
endforeach()

add_custom_target(shaders_spirv
    COMMAND "${CMAKE_COMMAND}" -E copy_if_different "${shader_manifest}" "${renderer_path}"
            "${VULKAN_ENGINE_SHADER_OUTPUT_DIR}"
    DEPENDS ${SPIRV_BINARY_FILES}
    VERBATIM)
