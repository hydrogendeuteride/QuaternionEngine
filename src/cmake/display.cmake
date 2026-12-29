if(WIN32)
    target_sources(vulkan_renderer PRIVATE core/display/windows.cpp)
    target_link_libraries(vulkan_renderer PRIVATE dxgi user32)
    return()
endif()

target_sources(vulkan_renderer PRIVATE core/display/wayland.cpp)
if(NOT CMAKE_SYSTEM_NAME STREQUAL "Linux")
    return()
endif()

# Older Wayland installations and X11 builds retain manual Vulkan output modes.
find_package(PkgConfig QUIET)
if(PkgConfig_FOUND)
    pkg_check_modules(VKR_WAYLAND QUIET IMPORTED_TARGET wayland-client)
    pkg_get_variable(protocols wayland-protocols pkgdatadir)
endif()
find_program(VKR_WAYLAND_SCANNER wayland-scanner)
set(color_xml "${protocols}/staging/color-management/color-management-v1.xml")
if(TARGET PkgConfig::VKR_WAYLAND AND VKR_WAYLAND_SCANNER AND EXISTS "${color_xml}")
    set(protocol "${CMAKE_CURRENT_BINARY_DIR}/color-v1")
    add_custom_command(OUTPUT "${protocol}.h" "${protocol}.c"
        COMMAND "${VKR_WAYLAND_SCANNER}" client-header "${color_xml}" "${protocol}.h"
        COMMAND "${VKR_WAYLAND_SCANNER}" private-code "${color_xml}" "${protocol}.c"
        DEPENDS "${color_xml}" VERBATIM)
    add_library(vkr_wayland_color STATIC "${protocol}.c" "${protocol}.h")
    target_include_directories(vkr_wayland_color PUBLIC "${CMAKE_CURRENT_BINARY_DIR}")
    target_link_libraries(vkr_wayland_color PUBLIC PkgConfig::VKR_WAYLAND)
    target_link_libraries(vulkan_renderer PRIVATE vkr_wayland_color)
    set_source_files_properties(core/display/wayland.cpp PROPERTIES COMPILE_DEFINITIONS VKR_WAYLAND_COLOR)
else()
    message(STATUS "Wayland HDR detection unavailable. Auto will select SDR.")
endif()
