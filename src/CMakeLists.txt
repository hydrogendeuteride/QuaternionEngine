include(cmake/renderer_features.cmake)
set(VULKAN_ENGINE_SOURCES)
include(cmake/sources_core.cmake)
include(cmake/sources_render.cmake)
include(cmake/sources_scene.cmake)
include(cmake/sources_compute.cmake)
include(cmake/sources_runtime.cmake)
include(cmake/sources_physics.cmake)
if(VKR_AUDIO)
    include(cmake/sources_audio.cmake)
endif()
if(VKR_MESH)
    include(cmake/sources_mesh.cmake)
endif()
if(VKR_PLANET)
    include(cmake/sources_planet.cmake)
endif()
if(VKR_PARTICLES OR VKR_EFFECTS)
    include(cmake/sources_effects.cmake)
endif()

add_library(vulkan_renderer STATIC ${VULKAN_ENGINE_SOURCES})
include(cmake/display.cmake)
add_library(vulkan_renderer::renderer ALIAS vulkan_renderer)
set_property(TARGET vulkan_renderer PROPERTY VKR_SHADERS "${renderer_shaders}")
set_property(TARGET vulkan_renderer PROPERTY VKR_MESH "${VKR_MESH}")
foreach(feature IN LISTS renderer_modules)
    target_compile_definitions(vulkan_renderer PUBLIC "VKR_${feature}=$<BOOL:${VKR_${feature}}>")
endforeach()
add_library(engine_build_options INTERFACE)
target_link_libraries(engine_build_options INTERFACE vulkan_engine::cpu_options)
target_link_libraries(vulkan_renderer PRIVATE engine_build_options PUBLIC stellar_coordinates)
if(VKR_PLANET)
    target_link_libraries(vulkan_renderer PRIVATE orbitsim)
endif()
target_compile_features(vulkan_renderer PUBLIC cxx_std_20)
target_compile_definitions(vulkan_renderer PUBLIC GLM_FORCE_DEPTH_ZERO_TO_ONE)

# ==============================================================================
# Compiler/OS-specific optimization flags
# ==============================================================================

# clang-cl
if (CMAKE_CXX_COMPILER_ID STREQUAL "Clang" AND CMAKE_CXX_SIMULATE_ID STREQUAL "MSVC")
    set(USING_CLANG_CL TRUE)
else()
    set(USING_CLANG_CL FALSE)
endif()

# build optim
if (CMAKE_BUILD_TYPE STREQUAL "Release" OR CMAKE_BUILD_TYPE STREQUAL "RelWithDebInfo")

    if (MSVC AND NOT USING_CLANG_CL)
        # MSVC
        target_compile_options(engine_build_options INTERFACE
            /O2             # Maximum speed optimization
            /Ob2            # Inline expansion (any suitable)
            /Oi             # Enable intrinsic functions
            /Ot             # Favor fast code
            /Oy             # Omit frame pointers
            /GL             # Whole program optimization
            /fp:fast        # Fast floating-point
            /GS-            # Disable buffer security checks (perf)
        )
        target_link_options(vulkan_renderer INTERFACE /LTCG /OPT:REF /OPT:ICF)
    elseif (USING_CLANG_CL)
        # Clang-cl (Clang with MSVC-compatible flags)
        target_compile_options(engine_build_options INTERFACE
            /O2
            /Ob2
            /Oi
            /Ot
            /fp:fast
            /clang:-fno-finite-math-only # Preserve NaN/Inf checks used by orbit coverage
            -flto=thin      # ThinLTO for faster link times
            -fno-strict-aliasing
        )
        target_link_options(vulkan_renderer INTERFACE -flto=thin /OPT:REF /OPT:ICF)

    elseif (CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
        # GCC (g++)
        target_compile_options(engine_build_options INTERFACE
            -O3                     # High optimization level
            -mtune=native           # Tune for host CPU
            -flto                   # Link-time optimization
            -ffast-math             # Fast floating-point
            -fno-finite-math-only   # Preserve NaN/Inf checks such as std::isfinite
            -funroll-loops          # Loop unrolling
            -fomit-frame-pointer    # Omit frame pointers
            -fno-strict-aliasing
        )
        target_link_options(vulkan_renderer INTERFACE -flto)

    elseif (CMAKE_CXX_COMPILER_ID STREQUAL "Clang")
        # Clang (non-Windows / Linux/macOS)
        target_compile_options(engine_build_options INTERFACE
            -O3
            -mtune=native
            -flto=thin
            -ffast-math
            -fno-finite-math-only   # Preserve NaN/Inf checks such as std::isfinite
            -funroll-loops
            -fomit-frame-pointer
            -fno-strict-aliasing
        )
        target_link_options(vulkan_renderer INTERFACE -flto=thin)
    endif()

endif()

# --- Debug build options ---
if (CMAKE_BUILD_TYPE STREQUAL "Debug")

    if (MSVC)
        # MSVC / Clang-cl debug
        target_compile_options(engine_build_options INTERFACE
            /Od             # Disable optimization
            /Zi             # Debug information
            /RTC1           # Runtime checks
            /GS             # Buffer security checks
        )
    elseif (CMAKE_CXX_COMPILER_ID STREQUAL "GNU" OR CMAKE_CXX_COMPILER_ID STREQUAL "Clang")
        # GCC / Clang debug
        target_compile_options(engine_build_options INTERFACE
            -O0                     # No optimization
            -g3                     # Maximum debug info
            -fno-omit-frame-pointer # Keep frame pointers for debugging
            -fsanitize=address,undefined   # Optional: sanitizers
        )
        target_link_options(vulkan_renderer INTERFACE -fsanitize=address,undefined)
        # Marks sanitized Debug builds so runtime can avoid the known NVIDIA
        # RayQuery/AccelerationStructure vkCreateDevice failure. Release builds
        # do not define this and keep the ray-query path enabled.
        target_compile_definitions(engine_build_options INTERFACE VULKAN_ENGINE_DEBUG_SANITIZERS_ENABLED=1)
    endif()

endif()

if (WIN32)
    target_compile_definitions(engine_build_options INTERFACE
        WIN32_LEAN_AND_MEAN
        NOMINMAX
        _CRT_SECURE_NO_WARNINGS
    )
    target_compile_options(engine_build_options INTERFACE /Zi)
endif()

if (UNIX AND NOT APPLE)
    target_link_libraries(vulkan_renderer PRIVATE pthread dl)
endif()

if (APPLE)
    target_compile_options(engine_build_options INTERFACE
        -Wno-deprecated-declarations
    )
endif()

# Vulkan structs are intentionally partially initialized in many places
# (set sType + only required fields). Suppress this noisy warning category.
if (CMAKE_CXX_COMPILER_ID STREQUAL "GNU" OR CMAKE_CXX_COMPILER_ID STREQUAL "Clang")
    target_compile_options(engine_build_options INTERFACE
        -Wno-missing-field-initializers
    )
endif()

target_include_directories(vulkan_renderer PUBLIC
  "${CMAKE_CURRENT_SOURCE_DIR}"
  "${CMAKE_CURRENT_SOURCE_DIR}/core"
  "${CMAKE_CURRENT_SOURCE_DIR}/core/device"
  "${CMAKE_CURRENT_SOURCE_DIR}/core/descriptor"
  "${CMAKE_CURRENT_SOURCE_DIR}/core/pipeline"
  "${CMAKE_CURRENT_SOURCE_DIR}/core/assets"
  "${CMAKE_CURRENT_SOURCE_DIR}/core/frame"
  "${CMAKE_CURRENT_SOURCE_DIR}/core/util"
  "${CMAKE_CURRENT_SOURCE_DIR}/core/raytracing"
  "${CMAKE_CURRENT_SOURCE_DIR}/render"
  "${CMAKE_CURRENT_SOURCE_DIR}/render/passes"
  "${CMAKE_CURRENT_SOURCE_DIR}/render/graph"
  "${CMAKE_CURRENT_SOURCE_DIR}/scene"
  "${CMAKE_CURRENT_SOURCE_DIR}/compute"
  "${CMAKE_CURRENT_SOURCE_DIR}/runtime"
  "${CMAKE_CURRENT_SOURCE_DIR}/physics"
  "${CMAKE_CURRENT_SOURCE_DIR}/audio"
  "${CMAKE_CURRENT_SOURCE_DIR}/../third_party/taskflow/3rd-party"
)

option(ENABLE_MIKKTS "Use MikkTSpace for tangent generation" ON)

target_link_libraries(vulkan_renderer PUBLIC vma glm Vulkan::Vulkan fmt::fmt stb_image SDL2::SDL2 vkbootstrap imgui ImGuizmo)
if(VKR_MESH)
  # Treat BVH headers as system headers to avoid third-party warning noise.
  target_include_directories(vulkan_renderer SYSTEM PUBLIC
    "${CMAKE_CURRENT_SOURCE_DIR}/../third_party/BVH/include"
  )
  target_link_libraries(vulkan_renderer PUBLIC fastgltf::fastgltf BVH2)
endif()
if(VKR_AUDIO)
  target_link_libraries(vulkan_renderer PUBLIC miniaudio)
  if (TARGET miniaudio_libvorbis)
    target_link_libraries(vulkan_renderer PUBLIC miniaudio_libvorbis)
    target_compile_definitions(vulkan_renderer PUBLIC VULKAN_ENGINE_AUDIO_LIBVORBIS=1)
  endif()
  if (TARGET miniaudio_libopus)
    target_link_libraries(vulkan_renderer PUBLIC miniaudio_libopus)
    target_compile_definitions(vulkan_renderer PUBLIC VULKAN_ENGINE_AUDIO_LIBOPUS=1)
  endif()
endif()
if (VULKAN_ENGINE_USE_JOLT)
  target_link_libraries(vulkan_renderer PUBLIC Jolt::Jolt)
  target_compile_definitions(vulkan_renderer PUBLIC VULKAN_ENGINE_USE_JOLT=1)
endif()
if (VKR_MESH AND ENABLE_MIKKTS)
  target_link_libraries(vulkan_renderer PUBLIC mikktspace)
  target_compile_definitions(vulkan_renderer PUBLIC MIKKTS_ENABLE=1)
endif()

add_library(vma_impl OBJECT vma_impl.cpp)
target_link_libraries(vma_impl PRIVATE vulkan_engine::cpu_options)
target_include_directories(vma_impl PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}/../third_party/vma")
target_link_libraries(vma_impl PRIVATE Vulkan::Vulkan)
target_link_libraries(vulkan_renderer PUBLIC $<TARGET_OBJECTS:vma_impl>)

target_precompile_headers(vulkan_renderer PRIVATE
  <optional>
  <vector>
  <memory>
  <string>
  <unordered_map>
  <glm/mat4x4.hpp>
  <glm/vec4.hpp>
  <vulkan/vulkan.h>
)

# KTX (libktx)
find_package(ktx CONFIG QUIET)

set(_KTX_CMAKE_TARGET "")
if(TARGET ktx::ktx)
  set(_KTX_CMAKE_TARGET ktx::ktx)
elseif(TARGET KTX::ktx)
  set(_KTX_CMAKE_TARGET KTX::ktx)
elseif(TARGET ktx)
  set(_KTX_CMAKE_TARGET ktx)
endif()

set(_KTX_USE_FALLBACK OFF)
if(_KTX_CMAKE_TARGET STREQUAL "")
  set(_KTX_USE_FALLBACK ON)
else()
  get_target_property(_KTX_IMPORTED "${_KTX_CMAKE_TARGET}" IMPORTED)
  if(_KTX_IMPORTED)
    set(_KTX_IMPORTED_LOCATION "")
    get_target_property(_KTX_IMPORTED_LOCATION "${_KTX_CMAKE_TARGET}" IMPORTED_LOCATION)
    if(NOT _KTX_IMPORTED_LOCATION)
      get_target_property(_KTX_IMPORTED_LOCATION "${_KTX_CMAKE_TARGET}" IMPORTED_LOCATION_RELEASE)
    endif()
    if(NOT _KTX_IMPORTED_LOCATION)
      get_target_property(_KTX_IMPORTED_LOCATION "${_KTX_CMAKE_TARGET}" IMPORTED_LOCATION_DEBUG)
    endif()

    if(NOT _KTX_IMPORTED_LOCATION)
      set(_KTX_USE_FALLBACK ON)
    elseif(NOT WIN32 AND _KTX_IMPORTED_LOCATION MATCHES "\\.dll$|\\.lib$")
      set(_KTX_USE_FALLBACK ON)
    endif()
  endif()
endif()

if(_KTX_USE_FALLBACK)
  find_path(KTX_INCLUDE_DIR NAMES ktx.h)
  find_library(KTX_LIBRARY NAMES ktx)
  if(NOT KTX_INCLUDE_DIR OR NOT KTX_LIBRARY)
    message(FATAL_ERROR "libktx not found; please install KTX v2 and make it discoverable via ktx_DIR or CMAKE_PREFIX_PATH")
  endif()
  target_include_directories(vulkan_renderer PUBLIC "${KTX_INCLUDE_DIR}")
  target_link_libraries(vulkan_renderer PUBLIC "${KTX_LIBRARY}")
else()
  target_link_libraries(vulkan_renderer PUBLIC "${_KTX_CMAKE_TARGET}")
endif()

# TARGET_RUNTIME_DLLS cannot infer a DLL from a raw KTX import library.
if(WIN32 AND _KTX_USE_FALLBACK)
    get_filename_component(ktx_lib_dir "${KTX_LIBRARY}" DIRECTORY)
    find_file(KTX_DLL ktx.dll PATHS "${ktx_lib_dir}/../bin" "${ktx_lib_dir}" NO_DEFAULT_PATH)
    if(KTX_DLL)
        set_property(TARGET vulkan_renderer PROPERTY VKR_KTX_DLL "${KTX_DLL}")
    endif()
endif()

function(vkr_copy_runtime target)
    if(NOT WIN32)
        return()
    endif()
    if(CMAKE_VERSION VERSION_GREATER_EQUAL 3.21)
        add_custom_command(TARGET ${target} POST_BUILD
            COMMAND "${CMAKE_COMMAND}" -E copy_if_different $<TARGET_RUNTIME_DLLS:${target}> $<TARGET_FILE_DIR:${target}>
            COMMAND_EXPAND_LISTS VERBATIM)
    endif()
    get_target_property(ktx_dll vulkan_renderer::renderer VKR_KTX_DLL)
    if(ktx_dll)
        add_custom_command(TARGET ${target} POST_BUILD
            COMMAND "${CMAKE_COMMAND}" -E copy_if_different "${ktx_dll}" $<TARGET_FILE_DIR:${target}>
            VERBATIM)
    endif()
endfunction()

if(CMAKE_SOURCE_DIR STREQUAL PROJECT_SOURCE_DIR)
    option(VULKAN_ENGINE_BUILD_APP "Build the standalone QuaternionEngine viewer" ON)
    if(VULKAN_ENGINE_BUILD_APP)
        add_executable(vulkan_engine main.cpp)
        target_link_libraries(vulkan_engine PRIVATE vulkan_renderer::renderer engine_build_options)
        vkr_copy_runtime(vulkan_engine)
    endif()
endif()
