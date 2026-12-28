# QuaternionEngine

Modular C++20 Vulkan renderer. Requires CMake 3.20+, the Vulkan SDK with glslangValidator, and KTX v2.
Initialize dependencies with `git submodule update --init --recursive`.

```cmake
set(VULKAN_RENDERER_FEATURES MESH SHADOWS SSR)
add_subdirectory(renderer)
target_link_libraries(my_app PRIVATE vulkan_renderer::renderer)
```

Choose `BASE`, `ALL` (default), or a list of modules from [renderer_features.cmake](src/cmake/renderer_features.cmake).
The previous standalone application is on the [legacy](https://github.com/hydrogendeuteride/QuaternionEngine/tree/legacy) branch.
