// Engine bootstrap, frame loop, and render-graph wiring.
//
// Responsibilities
// - Initialize SDL + Vulkan managers (device, resources, descriptors, samplers, pipelines).
// - Create swapchain + default images and build the Render Graph each frame.
// - Publish an EngineContext so passes and subsystems access per‑frame state uniformly.
// - Drive ImGui + debug UIs and optional ray‑tracing TLAS rebuilds.
//
// See also:
//  - docs/EngineContext.md
//  - docs/RenderGraph.md
//  - docs/FrameResources.md
//  - docs/RayTracing.md
//
//> includes
#include "engine.h"
#include "core/frame/capture.h"

#include "core/input/input_system.h"

#include "SDL2/SDL.h"
#include "SDL2/SDL_vulkan.h"

#include <core/util/initializers.h>
#include <core/types.h>

#include "VkBootstrap.h"

#include <chrono>
#include <thread>
#include <span>
#include <array>

#include <filesystem>

#include <cmath>
#include <algorithm>
#include <glm/gtx/transform.hpp>

#include "config.h"
#include "render/primitives.h"

#include "vk_mem_alloc.h"
#include "core/ui/imgui_system.h"
#include "core/picking/picking_system.h"
#include "core/debug_draw/debug_draw.h"
#include "core/orbit_plot/orbit_plot.h"
#include "render/passes/imgui_pass.h"
#include <imgui.h>
#include "render/passes/fxaa.h"
#include "render/passes/tonemap.h"
#include "render/passes/auto_exposure.h"
#include "device/resource.h"
#include "device/images.h"
#include "context.h"
#include "core/pipeline/manager.h"
#include "core/assets/texture_cache.h"
#include "core/assets/ibl_manager.h"

void vk_engine_draw_debug_ui(VulkanEngine *eng);

VulkanEngine *loadedEngine = nullptr;

VulkanEngine::~VulkanEngine() = default;

void DebugDrawDeleter::operator()(DebugDrawSystem *p) const
{
    delete p;
}

void OrbitPlotDeleter::operator()(OrbitPlotSystem *p) const
{
    delete p;
}

static VkExtent2D clamp_nonzero_extent(VkExtent2D extent)
{
    if (extent.width == 0) extent.width = 1;
    if (extent.height == 0) extent.height = 1;
    return extent;
}

static VkExtent2D scaled_extent(VkExtent2D logicalExtent, float scale)
{
    logicalExtent = clamp_nonzero_extent(logicalExtent);
    if (!std::isfinite(scale)) scale = 1.0f;
    scale = std::clamp(scale, 0.1f, 4.0f);

    const float fw = static_cast<float>(logicalExtent.width) * scale;
    const float fh = static_cast<float>(logicalExtent.height) * scale;

    VkExtent2D out{};
    out.width = static_cast<uint32_t>(std::max(1.0f, std::floor(fw)));
    out.height = static_cast<uint32_t>(std::max(1.0f, std::floor(fh)));
    return out;
}

static SDL_Rect usable_display_bounds(int display_index)
{
    SDL_Rect bounds{0, 0, 0, 0};
    if (SDL_GetDisplayUsableBounds(display_index, &bounds) != 0 || bounds.w <= 0 || bounds.h <= 0)
    {
        if (SDL_GetDisplayBounds(display_index, &bounds) != 0)
        {
            bounds = SDL_Rect{0, 0, 1920, 1080};
        }
    }
    return bounds;
}

struct WindowFrameMargins
{
    int left{0};
    int top{0};
    int right{0};
    int bottom{0};
};

static WindowFrameMargins window_frame_margins(SDL_Window *window)
{
    WindowFrameMargins margins{};
    if (!window)
    {
        return margins;
    }

    int top = 0;
    int left = 0;
    int bottom = 0;
    int right = 0;
    if (SDL_GetWindowBordersSize(window, &top, &left, &bottom, &right) == 0)
    {
        margins.left = std::max(0, left);
        margins.top = std::max(0, top);
        margins.right = std::max(0, right);
        margins.bottom = std::max(0, bottom);
    }
    return margins;
}

static void clamp_window_rect_to_display(SDL_Window *window, int display_index, int &x, int &y, int &w, int &h)
{
    w = std::max(1, w);
    h = std::max(1, h);

    const SDL_Rect bounds = usable_display_bounds(display_index);
    if (bounds.w <= 0 || bounds.h <= 0)
    {
        return;
    }

    const WindowFrameMargins frame = window_frame_margins(window);
    w = std::min(w, std::max(1, bounds.w - frame.left - frame.right));
    h = std::min(h, std::max(1, bounds.h - frame.top - frame.bottom));

    const int min_x = bounds.x + frame.left;
    const int min_y = bounds.y + frame.top;
    const int max_x = bounds.x + bounds.w - w - frame.right;
    const int max_y = bounds.y + bounds.h - h - frame.bottom;
    x = std::clamp(x, min_x, std::max(min_x, max_x));
    y = std::clamp(y, min_y, std::max(min_y, max_y));
}

static bool file_exists_nothrow(const std::string &path)
{
    if (path.empty()) return false;
    std::error_code ec;
    return std::filesystem::exists(path, ec) && !ec;
}

static void print_vma_stats(DeviceManager* dev, const char* tag)
{
    if (!vmaDebugEnabled()) return;
    if (!dev) return;
    VmaAllocator alloc = dev->allocator();
    if (!alloc) return;
    VmaTotalStatistics stats{};
    vmaCalculateStatistics(alloc, &stats);
    const VmaStatistics &s = stats.total.statistics;
    Logger::info("[VMA][{}] Blocks:{} Allocs:{} BlockBytes:{} AllocBytes:{}",
               tag,
               (size_t)s.blockCount,
               (size_t)s.allocationCount,
               (unsigned long long)s.blockBytes,
               (unsigned long long)s.allocationBytes);
}

static void dump_vma_json(DeviceManager* dev, const char* tag)
{
    if (!vmaDebugEnabled()) return;
    if (!dev) return;
    VmaAllocator alloc = dev->allocator();
    if (!alloc) return;
    char* json = nullptr;
    vmaBuildStatsString(alloc, &json, VK_TRUE);
    if (json)
    {
        // Write to a small temp file beside the binary
        std::string fname = std::string("vma_") + tag + ".json";
        FILE* f = fopen(fname.c_str(), "wb");
        if (f)
        {
            fwrite(json, 1, strlen(json), f);
            fclose(f);
            Logger::info("[VMA] Wrote {}", fname);
        }
        vmaFreeStatsString(alloc, json);
    }
}

size_t VulkanEngine::queryTextureBudgetBytes() const
{
    DeviceManager *dev = _deviceManager.get();
    if (!dev) return kTextureBudgetFallbackBytes; // fallback
    VmaAllocator alloc = dev->allocator();
    if (!alloc) return kTextureBudgetFallbackBytes;

    const VkPhysicalDeviceMemoryProperties *memProps = nullptr;
    vmaGetMemoryProperties(alloc, &memProps);
    if (!memProps) return kTextureBudgetFallbackBytes;

    VmaBudget budgets[VK_MAX_MEMORY_HEAPS] = {};
    vmaGetHeapBudgets(alloc, budgets);

    unsigned long long totalBudget = 0;
    unsigned long long totalUsage = 0;
    for (uint32_t i = 0; i < memProps->memoryHeapCount; ++i)
    {
        if (memProps->memoryHeaps[i].flags & VK_MEMORY_HEAP_DEVICE_LOCAL_BIT)
        {
            totalBudget += budgets[i].budget;
            totalUsage  += budgets[i].usage;
        }
    }
    if (totalBudget == 0) return kTextureBudgetFallbackBytes;

    unsigned long long cap = static_cast<unsigned long long>(double(totalBudget) * kTextureBudgetFraction);

    // If usage is already near the cap, still allow current textures to live; eviction will trim.
    // Clamp to at least a minimum budget, at most totalBudget.
    unsigned long long minCap = static_cast<unsigned long long>(kTextureBudgetMinBytes);
    if (cap < minCap) cap = minCap;
    if (cap > totalBudget) cap = totalBudget;
    return static_cast<size_t>(cap);
}

void VulkanEngine::init(bool headless, SwapchainManager::Output output, const char *title,
                        RendererConfig config)
{
    // DPI awareness and HiDPI behavior must be configured before initializing the video subsystem.
#if defined(_WIN32)
#ifdef SDL_HINT_WINDOWS_DPI_AWARENESS
    SDL_SetHint(SDL_HINT_WINDOWS_DPI_AWARENESS, "permonitorv2");
#endif
#endif

#if defined(__linux__)
    // SDL prefers X11 when both backends are available. Prefer native Wayland
    // in a Wayland session so compositor text-input protocols can deliver IME
    // composition, while retaining X11 as a fallback and honoring user choice.
    const char *session_type = SDL_getenv("XDG_SESSION_TYPE");
    const char *wayland_display = SDL_getenv("WAYLAND_DISPLAY");
    if (!SDL_getenv("SDL_VIDEODRIVER") &&
        session_type && SDL_strcasecmp(session_type, "wayland") == 0 &&
        wayland_display && wayland_display[0] != '\0')
    {
        SDL_SetHint(SDL_HINT_VIDEODRIVER, "wayland,x11");
    }
#endif

    // Keep SDL text input UTF-8 based and expose IME composition to the
    // application on both Windows and Linux. These must be set before the
    // video subsystem and window are created.
    SDL_SetHint(SDL_HINT_IME_SHOW_UI, "1");
    SDL_SetHint(SDL_HINT_IME_INTERNAL_EDITING, "0");
    SDL_SetHint(SDL_HINT_IME_SUPPORT_EXTENDED_TEXT, "1");

    // We initialize SDL and create a window with it.
    if (SDL_InitSubSystem(SDL_INIT_VIDEO) != 0)
        throw std::runtime_error(std::string("[Engine] Failed to initialize SDL video: ") + SDL_GetError());

    // Initialize default logical render resolution for the engine.
    _logicalRenderExtent.width = kRenderWidth;
    _logicalRenderExtent.height = kRenderHeight;
    _logicalRenderExtent = clamp_nonzero_extent(_logicalRenderExtent);
    _drawExtent = scaled_extent(_logicalRenderExtent, renderScale);

    SDL_WindowFlags window_flags = static_cast<SDL_WindowFlags>(
        SDL_WINDOW_RESIZABLE | (headless ? SDL_WINDOW_HIDDEN : SDL_WINDOW_VULKAN));
    if (_hiDpiEnabled)
    {
        window_flags = static_cast<SDL_WindowFlags>(window_flags | SDL_WINDOW_ALLOW_HIGHDPI);
    }

    _swapchainManager = std::make_unique<SwapchainManager>();

    _window = SDL_CreateWindow(
        title,
        SDL_WINDOWPOS_UNDEFINED,
        SDL_WINDOWPOS_UNDEFINED,
        _swapchainManager->windowExtent().width,
        _swapchainManager->windowExtent().height,
        window_flags
    );
    if (!_window)
    {
        const std::string error = SDL_GetError();
        SDL_QuitSubSystem(SDL_INIT_VIDEO);
        throw std::runtime_error("[Engine] Failed to create SDL window: " + error);
    }

    if (_swapchainManager)
    {
        _swapchainManager->set_window_extent_from_window(_window);
    }

    _windowMode = WindowMode::Windowed;
    _windowDisplayIndex = SDL_GetWindowDisplayIndex(_window);
    if (_windowDisplayIndex < 0) _windowDisplayIndex = 0;
    {
        int wx = 0, wy = 0, ww = 0, wh = 0;
        SDL_GetWindowPosition(_window, &wx, &wy);
        SDL_GetWindowSize(_window, &ww, &wh);
        if (ww > 0 && wh > 0)
        {
            _windowedRect.x = wx;
            _windowedRect.y = wy;
            _windowedRect.w = ww;
            _windowedRect.h = wh;
            _windowedRect.valid = true;
        }
    }

    _deviceManager = std::make_shared<DeviceManager>();
    _deviceManager->init_vulkan(headless ? nullptr : _window);

    _resourceManager = std::make_shared<ResourceManager>();
    _resourceManager->init(_deviceManager.get());

    _descriptorManager = std::make_unique<DescriptorManager>();
    _descriptorManager->init(_deviceManager.get());

    _samplerManager = std::make_unique<SamplerManager>();
    _samplerManager->init(_deviceManager.get());

    // Build dependency-injection context
    config.mesh = config.mesh && VKR_MESH;
    config.shadows = config.shadows && config.mesh && VKR_SHADOWS;
    config.ssr = config.ssr && config.mesh && VKR_SSR;
    config.planets = config.planets && config.mesh && VKR_PLANET;
    config.ocean = config.ocean && config.planets && VKR_OCEAN;
    config.atmosphere = config.atmosphere && config.planets && VKR_ATMOSPHERE;
    config.particles = config.particles && config.mesh && VKR_PARTICLES;
    config.effects = config.effects && config.mesh && VKR_EFFECTS;

    _context = std::make_shared<EngineContext>();
    _context->renderer = config;
    _context->shadowSettings.enabled = config.shadows;
    _context->enableSSR = config.ssr;
    _input = std::make_unique<InputSystem>();
    _context->input = _input.get();

    if (config.mesh)
    {
        _debugDraw.reset(new DebugDrawSystem());
        _context->debug_draw = _debugDraw.get();
    }
    if (config.planets)
    {
        _orbitPlot.reset(new OrbitPlotSystem());
        _context->orbit_plot = _orbitPlot.get();
    }

    _context->device = _deviceManager;
    _context->resources = _resourceManager;
    _context->descriptors = std::make_shared<DescriptorAllocatorGrowable>(); {
        std::vector<DescriptorAllocatorGrowable::PoolSizeRatio> sizes = {
            {VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, 1},
            {VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, 1},
            {VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 4},
        };
        _context->descriptors->init(_deviceManager->device(), 10, sizes);
    }
    _context->logicalRenderExtent = _logicalRenderExtent;

    // Default voxel volumetric presets (up to 4 volumes for performance).
    // Slot 0 is the canonical cloud preset.
    if (_context->voxelVolumes.size() >= 1)
    {
        VoxelVolumeSettings &v = _context->voxelVolumes[0];
        v.enabled = false;
        v.type = VoxelVolumeType::Clouds;
        v.followCameraXZ = true;
        v.animateVoxels = false;
        v.volumeCenterLocal = glm::vec3(0.0f, 80.0f, 0.0f);
        v.volumeHalfExtents = glm::vec3(128.0f, 20.0f, 128.0f);
        v.volumeVelocityLocal = glm::vec3(0.0f);
        v.densityScale = 1.25f;
        v.coverage = 0.45f;
        v.extinction = 1.0f;
        v.stepCount = 64;
        v.gridResolution = 64;
        v.windVelocityLocal = glm::vec3(6.0f, 0.0f, 2.0f);
        v.dissipation = 0.35f;
        v.noiseStrength = 1.0f;
        v.noiseScale = 6.0f;
        v.noiseSpeed = 0.15f;
        v.emitterUVW = glm::vec3(0.5f, 0.05f, 0.5f);
        v.emitterRadius = 0.18f;
        v.albedo = glm::vec3(1.0f);
        v.scatterStrength = 1.0f;
        v.emissionColor = glm::vec3(1.0f, 0.6f, 0.25f);
        v.emissionStrength = 0.0f;
    }
    if (_context->voxelVolumes.size() >= 2)
    {
        VoxelVolumeSettings &v = _context->voxelVolumes[1];
        v.enabled = false;
        v.type = VoxelVolumeType::Smoke;
        v.followCameraXZ = false;
        v.animateVoxels = true;
        v.volumeCenterLocal = glm::vec3(0.0f, 2.0f, 0.0f);
        v.volumeHalfExtents = glm::vec3(6.0f, 6.0f, 6.0f);
        v.volumeVelocityLocal = glm::vec3(0.0f);
        v.densityScale = 1.0f;
        v.coverage = 0.0f;
        v.extinction = 2.5f;
        v.stepCount = 48;
        v.gridResolution = 48;
        v.windVelocityLocal = glm::vec3(0.5f, 3.0f, 0.0f);
        v.dissipation = 1.5f;
        v.noiseStrength = 2.0f;
        v.noiseScale = 10.0f;
        v.noiseSpeed = 1.0f;
        v.emitterUVW = glm::vec3(0.5f, 0.08f, 0.5f);
        v.emitterRadius = 0.22f;
        v.albedo = glm::vec3(0.25f);
        v.scatterStrength = 0.25f;
        v.emissionStrength = 0.0f;
    }
    if (_context->voxelVolumes.size() >= 3)
    {
        VoxelVolumeSettings &v = _context->voxelVolumes[2];
        v.enabled = false;
        v.type = VoxelVolumeType::Flame;
        v.followCameraXZ = false;
        v.animateVoxels = true;
        v.volumeCenterLocal = glm::vec3(0.0f, 1.0f, 0.0f);
        v.volumeHalfExtents = glm::vec3(3.0f, 5.0f, 3.0f);
        v.volumeVelocityLocal = glm::vec3(0.0f);
        v.densityScale = 1.5f;
        v.coverage = 0.0f;
        v.extinction = 1.0f;
        v.stepCount = 56;
        v.gridResolution = 48;
        v.windVelocityLocal = glm::vec3(0.0f, 4.5f, 0.0f);
        v.dissipation = 3.0f;
        v.noiseStrength = 3.0f;
        v.noiseScale = 14.0f;
        v.noiseSpeed = 3.0f;
        v.emitterUVW = glm::vec3(0.5f, 0.10f, 0.5f);
        v.emitterRadius = 0.18f;
        v.albedo = glm::vec3(1.0f);
        v.scatterStrength = 0.0f;
        v.emissionColor = glm::vec3(1.0f, 0.5f, 0.1f);
        v.emissionStrength = 12.0f;
    }

    _swapchainManager->init(_deviceManager.get(), _resourceManager.get(), config.mesh);
    _swapchainManager->set_render_extent(_drawExtent);
    _swapchainManager->display.requested = output;
    _swapchainManager->init_swapchain(headless ? nullptr : _window);

    // Fill remaining context pointers now that managers exist
    _context->descriptorLayouts = _descriptorManager.get();
    _context->samplers = _samplerManager.get();
    _context->swapchain = _swapchainManager.get();

    // Create graphics pipeline manager (after swapchain is ready)
    _pipelineManager = std::make_unique<PipelineManager>();
    _pipelineManager->init(_context.get());
    _context->pipelines = _pipelineManager.get();

    // Create central AssetManager for paths and asset caching
    _assetManager = std::make_unique<AssetManager>();
    _assetManager->init(this);
    _context->assets = _assetManager.get();

    // Create texture cache (engine-owned, accessible via EngineContext)
    _textureCache = std::make_unique<TextureCache>();
    _textureCache->init(_context.get());
    _context->textures = _textureCache.get();
    // Conservative defaults to avoid CPU/RAM/VRAM spikes during heavy glTF loads.
    _textureCache->setMaxLoadsPerPump(3);
    _textureCache->setKeepSourceBytes(false);
    _textureCache->setCpuSourceBudget(64ull * 1024ull * 1024ull); // 64 MiB
    _textureCache->setMaxBytesPerPump(128ull * 1024ull * 1024ull); // 128 MiB/frame
    _textureCache->setMaxUploadDimension(4096);

#if VKR_MESH
    if (config.mesh)
    {
        // Async asset loader for background glTF + texture jobs
        _asyncLoader = std::make_unique<AsyncAssetLoader>();
        _asyncLoader->init(this, _assetManager.get(), _textureCache.get(), 4);
    }

    // Optional ray tracing manager if supported and extensions enabled
    if ((config.shadows || config.ssr) && _deviceManager->supportsRayQuery() &&
        _deviceManager->supportsAccelerationStructure())
    {
        _rayManager = std::make_unique<RayTracingManager>();
        _rayManager->init(_deviceManager.get(), _resourceManager.get());
        _context->ray = _rayManager.get();
    }
#endif

    _sceneManager = std::make_unique<SceneManager>();
    _sceneManager->init(_context.get());
    _context->scene = _sceneManager.get();

    compute.init(_context.get());
    // Publish engine-owned subsystems into context for modules
    _context->compute = &compute;
    _context->window = _window;
    _context->stats = &stats;

#if VKR_MESH
    if (config.mesh)
    {
        _picking = std::make_unique<PickingSystem>();
        _picking->init(_context.get());
        _context->picking = _picking.get();
    }
#endif

    // Render graph skeleton
    _renderGraph = std::make_unique<RenderGraph>();
    _renderGraph->init(_context.get());
    _context->renderGraph = _renderGraph.get();

    // Create IBL manager early so set=3 layout exists before pipelines are built
    _iblManager = std::make_unique<IBLManager>();
    _iblManager->init(_context.get());
    if (_textureCache)
    {
        _iblManager->setTextureCache(_textureCache.get());
    }
    // Publish to context for passes and pipeline layout assembly
    _context->ibl = _iblManager.get();

    // Try to load default IBL assets if present (async)
    if (config.mesh)
    {
        IBLPaths ibl{};
        ibl.specularCube = _assetManager->assetPath("ibl/docklands.ktx2");
        ibl.diffuseCube  = _assetManager->assetPath("ibl/docklands.ktx2"); // temporary: reuse if separate diffuse not provided
        ibl.brdfLut2D    = _assetManager->assetPath("ibl/brdf_lut.ktx2");
        // By default, use the same texture for lighting and background; users can point background2D
        // at a different .ktx2 to decouple them.
        ibl.background2D = ibl.specularCube;
        // Treat this as the global/fallback IBL used outside any local volume.
        _globalIBLPaths = ibl;
        _activeIBLVolume = -1;
        _hasGlobalIBL = false;
        if (file_exists_nothrow(ibl.specularCube) && file_exists_nothrow(ibl.brdfLut2D))
        {
            if (_iblManager->loadAsync(ibl))
            {
                _pendingIBLRequest.active = true;
                _pendingIBLRequest.targetVolume = -1;
                _pendingIBLRequest.paths = ibl;
            }
            else
            {
                Logger::warn("[Engine] Warning: failed to enqueue default IBL load (specular='{}', brdfLut='{}'). IBL lighting will be disabled until a valid IBL is loaded.",
                             ibl.specularCube,
                             ibl.brdfLut2D);
            }
        }
    }

    initFrameResources();

#if VKR_MESH
    if (config.mesh)
    {
        // Build material pipelines early so materials can be created
        metalRoughMaterial.build_pipelines(this);
        _context->pbrMaterialLayout = metalRoughMaterial.materialLayout;
        _context->pbrUnusedSetLayout = metalRoughMaterial.emptySetLayout;

        initDefaultData();
    }
#endif

    _renderPassManager = std::make_unique<RenderPassManager>();
    _renderPassManager->init(_context.get());

    auto imguiPass = std::make_unique<ImGuiPass>();
    _renderPassManager->setImGuiPass(std::move(imguiPass));

    _ui = std::make_unique<ImGuiSystem>();
    _ui->init(_context.get());
    _ui->addDrawCallback([this]() { vk_engine_draw_debug_ui(this); });

    _resourceManager->set_deferred_uploads(true);

    //everything went fine
    _isInitialized = true;
}

void VulkanEngine::setWindowMode(WindowMode mode, int display_index)
{
    if (!_window) return;

    const int num_displays = SDL_GetNumVideoDisplays();
    int current_display = SDL_GetWindowDisplayIndex(_window);
    if (current_display < 0) current_display = 0;

    if (num_displays <= 0)
    {
        display_index = 0;
    }
    else
    {
        if (display_index < 0) display_index = current_display;
        display_index = std::clamp(display_index, 0, num_displays - 1);
    }

    const WindowMode prev_mode = _windowMode;
    const bool entering_fullscreen = (prev_mode == WindowMode::Windowed) && (mode != WindowMode::Windowed);

    if (entering_fullscreen)
    {
        int wx = 0, wy = 0, ww = 0, wh = 0;
        SDL_GetWindowPosition(_window, &wx, &wy);
        SDL_GetWindowSize(_window, &ww, &wh);
        if (ww > 0 && wh > 0)
        {
            _windowedRect.x = wx;
            _windowedRect.y = wy;
            _windowedRect.w = ww;
            _windowedRect.h = wh;
            _windowedRect.valid = true;
        }
    }

    // If we are currently in any fullscreen mode, leave fullscreen first so we can safely
    // move the window to the target display before re-entering fullscreen.
    if (prev_mode != WindowMode::Windowed)
    {
        if (SDL_SetWindowFullscreen(_window, 0) != 0)
        {
            Logger::error("[Window] SDL_SetWindowFullscreen(0) failed: {}", SDL_GetError());
        }
    }

    if (mode == WindowMode::Windowed)
    {
        SDL_SetWindowBordered(_window, SDL_TRUE);
        SDL_SetWindowResizable(_window, SDL_TRUE);
        SDL_PumpEvents();

        int target_x = 0;
        int target_y = 0;
        int target_w = 0, target_h = 0;
        const bool has_saved_rect = _windowedRect.valid;
        if (has_saved_rect)
        {
            target_x = _windowedRect.x;
            target_y = _windowedRect.y;
            target_w = _windowedRect.w;
            target_h = _windowedRect.h;
        }
        if (target_w <= 0 || target_h <= 0)
        {
            SDL_GetWindowSize(_window, &target_w, &target_h);
        }
        if (target_w > 0 && target_h > 0)
        {
            if (!has_saved_rect)
            {
                const SDL_Rect bounds = usable_display_bounds(display_index);
                target_x = bounds.x + std::max(0, (bounds.w - target_w) / 2);
                target_y = bounds.y + std::max(0, (bounds.h - target_h) / 2);
            }
            clamp_window_rect_to_display(_window, display_index, target_x, target_y, target_w, target_h);
            SDL_SetWindowSize(_window, target_w, target_h);
            SDL_SetWindowPosition(_window, target_x, target_y);
        }
    }
    else
    {
        // Move the window to the selected display before entering fullscreen.
        SDL_SetWindowPosition(_window,
                              SDL_WINDOWPOS_CENTERED_DISPLAY(display_index),
                              SDL_WINDOWPOS_CENTERED_DISPLAY(display_index));
        SDL_SetWindowBordered(_window, SDL_FALSE);

        const Uint32 fullscreen_flag =
            (mode == WindowMode::FullscreenDesktop) ? SDL_WINDOW_FULLSCREEN_DESKTOP : SDL_WINDOW_FULLSCREEN;

        if (mode == WindowMode::FullscreenExclusive)
        {
            SDL_DisplayMode desktop{};
            if (SDL_GetDesktopDisplayMode(display_index, &desktop) == 0)
            {
                // Request desktop mode by default. Future UI can add explicit mode selection.
                SDL_SetWindowDisplayMode(_window, &desktop);
            }
        }

        if (SDL_SetWindowFullscreen(_window, fullscreen_flag) != 0)
        {
            Logger::error("[Window] SDL_SetWindowFullscreen({}) failed: {}",
                         static_cast<unsigned>(fullscreen_flag),
                         SDL_GetError());
        }
    }

    _windowMode = mode;
    _windowDisplayIndex = SDL_GetWindowDisplayIndex(_window);
    if (_windowDisplayIndex < 0) _windowDisplayIndex = display_index;

    // Make sure SDL has processed the fullscreen/move requests before we query drawable size for swapchain recreation.
    SDL_PumpEvents();

    // Recreate swapchain immediately so the very next draw uses correct extent.
    if (_swapchainManager)
    {
        _swapchainManager->resize_swapchain(_window);
        if (_ui)
        {
            _ui->onSwapchainRecreated();
        }
        if (_swapchainManager->resize_requested)
        {
            resize_requested = true;
            _last_resize_event_ms = 0;
        }
        else
        {
            resize_requested = false;
        }
    }
}

void VulkanEngine::setLogicalRenderExtent(VkExtent2D extent)
{
    extent = clamp_nonzero_extent(extent);
    if (_logicalRenderExtent.width == extent.width && _logicalRenderExtent.height == extent.height)
    {
        return;
    }

    _logicalRenderExtent = extent;
    if (_context)
    {
        _context->logicalRenderExtent = _logicalRenderExtent;
    }

    VkExtent2D newDraw = scaled_extent(_logicalRenderExtent, renderScale);
    if (_swapchainManager)
    {
        _swapchainManager->resize_render_targets(newDraw);
    }
}

void VulkanEngine::setRenderScale(float scale)
{
    if (!std::isfinite(scale)) scale = 1.0f;
    scale = std::clamp(scale, 0.1f, 4.0f);
    if (std::abs(renderScale - scale) < 1e-4f)
    {
        return;
    }

    renderScale = scale;

    VkExtent2D newDraw = scaled_extent(_logicalRenderExtent, renderScale);
    if (_swapchainManager)
    {
        _swapchainManager->resize_render_targets(newDraw);
    }
}

#if VKR_MESH
void VulkanEngine::initDefaultData()
{
    //> default_img
    //3 default textures, white, grey, black. 1 pixel each
    uint32_t white = glm::packUnorm4x8(glm::vec4(1, 1, 1, 1));
    _whiteImage = _resourceManager->create_image((void *) &white, VkExtent3D{1, 1, 1}, VK_FORMAT_R8G8B8A8_UNORM,
                                                 VK_IMAGE_USAGE_SAMPLED_BIT);

    uint32_t grey = glm::packUnorm4x8(glm::vec4(0.66f, 0.66f, 0.66f, 1));
    _greyImage = _resourceManager->create_image((void *) &grey, VkExtent3D{1, 1, 1}, VK_FORMAT_R8G8B8A8_UNORM,
                                                VK_IMAGE_USAGE_SAMPLED_BIT);

    uint32_t black = glm::packUnorm4x8(glm::vec4(0, 0, 0, 0));
    _blackImage = _resourceManager->create_image((void *) &black, VkExtent3D{1, 1, 1}, VK_FORMAT_R8G8B8A8_UNORM,
                                                 VK_IMAGE_USAGE_SAMPLED_BIT);

    // Flat normal (0.5, 0.5, 1.0) for missing normal maps
    uint32_t flatN = glm::packUnorm4x8(glm::vec4(0.5f, 0.5f, 1.0f, 1.0f));
    _flatNormalImage = _resourceManager->create_image((void *) &flatN, VkExtent3D{1, 1, 1}, VK_FORMAT_R8G8B8A8_UNORM,
                                                      VK_IMAGE_USAGE_SAMPLED_BIT);

    //checkerboard image
    uint32_t magenta = glm::packUnorm4x8(glm::vec4(1, 0, 1, 1));
    std::array<uint32_t, 16 * 16> pixels{}; //for 16x16 checkerboard texture
    for (int x = 0; x < 16; x++)
    {
        for (int y = 0; y < 16; y++)
        {
            pixels[y * 16 + x] = ((x % 2) ^ (y % 2)) ? magenta : black;
        }
    }
    _errorCheckerboardImage = _resourceManager->create_image(pixels.data(), VkExtent3D{16, 16, 1},
                                                             VK_FORMAT_R8G8B8A8_UNORM,
                                                             VK_IMAGE_USAGE_SAMPLED_BIT);

    // build default primitive meshes via generic AssetManager API
    {
        AssetManager::MeshCreateInfo ci{};
        ci.name = "Cube";
        ci.geometry.type = AssetManager::MeshGeometryDesc::Type::Cube;
        ci.material.kind = AssetManager::MeshMaterialDesc::Kind::Default;
        cubeMesh = _assetManager->createMesh(ci);
    }
    {
        AssetManager::MeshCreateInfo ci{};
        ci.name = "Sphere";
        ci.geometry.type = AssetManager::MeshGeometryDesc::Type::Sphere;
        ci.geometry.sectors = 32;
        ci.geometry.stacks = 32;
        ci.material.kind = AssetManager::MeshMaterialDesc::Kind::Default;
        sphereMesh = _assetManager->createMesh(ci);
    }

    // Note: Default primitive meshes (cubeMesh, sphereMesh) are created above
    // but no longer spawned as scene instances. Use GameRuntime callbacks
    // or GameAPI to add objects to the scene at runtime.

    // Mesh shaders share a sampler2DArray binding with the planet shaders.
    if (!_context->renderer.planets)
    {
        auto view = vkinit::imageview_create_info(_blackImage.imageFormat, _blackImage.image, VK_IMAGE_ASPECT_COLOR_BIT);
        view.viewType = VK_IMAGE_VIEW_TYPE_2D_ARRAY;
        VK_CHECK(vkCreateImageView(_deviceManager->device(), &view, nullptr, &_context->emptyRingView));
    }

    _mainDeletionQueue.push_function([&]() {
        if (_context->emptyRingView) vkDestroyImageView(_deviceManager->device(), _context->emptyRingView, nullptr);
        _resourceManager->destroy_image(_whiteImage);
        _resourceManager->destroy_image(_greyImage);
        _resourceManager->destroy_image(_blackImage);
        _resourceManager->destroy_image(_errorCheckerboardImage);
        _resourceManager->destroy_image(_flatNormalImage);
    });
    //< default_img
}

bool VulkanEngine::addGLTFInstance(const std::string &instanceName,
                                   const std::string &modelRelativePath,
                                   const glm::mat4 &transform,
                                   bool preloadTextures)
{
    if (!_assetManager || !_sceneManager || !_context->renderer.mesh)
    {
        return false;
    }

    const std::string resolvedPath = _assetManager->modelPath(modelRelativePath);
    if (!file_exists_nothrow(resolvedPath))
    {
        Logger::error("[Engine] Failed to add glTF instance '{}' -- model file not found (requested='{}', resolved='{}')",
                     instanceName,
                     modelRelativePath,
                     resolvedPath);
        return false;
    }

    auto gltf = _assetManager->loadGLTF(resolvedPath);
    if (!gltf.has_value() || !gltf.value())
    {
        Logger::error("[Engine] Failed to add glTF instance '{}' -- AssetManager::loadGLTF('{}') returned empty scene",
                     instanceName,
                     resolvedPath);
        return false;
    }

    // Provide a readable debug name for UI/picking when missing.
    if ((*gltf)->debugName.empty())
    {
        (*gltf)->debugName = modelRelativePath;
    }

    _sceneManager->addGLTFInstance(instanceName, *gltf, transform);

    // Optionally preload textures for runtime-added instances
    if (preloadTextures && _textureCache && _resourceManager)
    {
        uint32_t frame = static_cast<uint32_t>(_frameNumber);
        uint32_t count = 0;

        for (const auto &[name, material] : (*gltf)->materials)
        {
            if (material && material->data.materialSet)
            {
                _textureCache->markMaterialUsed(material->data, frame);
                ++count;
            }
        }

        if (count > 0)
        {
            Logger::info("[Engine] Marked {} materials for preloading in instance '{}'",
                         count, instanceName);

            // Trigger immediate texture loading pump to start upload
            _textureCache->pumpLoads(*_resourceManager, get_current_frame());
        }
    }

    return true;
}

bool VulkanEngine::addPrimitiveInstance(const std::string &instanceName,
                                        AssetManager::MeshGeometryDesc::Type geomType,
                                        const glm::mat4 &transform,
                                        const AssetManager::MeshMaterialDesc &material,
                                        std::optional<BoundsType> boundsTypeOverride)
{
    if (!_assetManager || !_sceneManager || !_context->renderer.mesh)
    {
        return false;
    }

    // Build a cache key for the primitive mesh so multiple instances
    // share the same GPU buffers.
    std::string meshName;
    switch (geomType)
    {
    case AssetManager::MeshGeometryDesc::Type::Cube:
        meshName = "Primitive.Cube";
        break;
    case AssetManager::MeshGeometryDesc::Type::Sphere:
        meshName = "Primitive.Sphere";
        break;
    case AssetManager::MeshGeometryDesc::Type::Plane:
        meshName = "Primitive.Plane";
        break;
    case AssetManager::MeshGeometryDesc::Type::Capsule:
        meshName = "Primitive.Capsule";
        break;
    case AssetManager::MeshGeometryDesc::Type::Provided:
    default:
        // Provided geometry requires explicit vertex/index data; not supported here.
        return false;
    }

    AssetManager::MeshCreateInfo ci{};
    ci.name = meshName;
    ci.geometry.type = geomType;
    if (geomType == AssetManager::MeshGeometryDesc::Type::Sphere)
    {
        ci.geometry.sectors = 32;
        ci.geometry.stacks = 32;
    }
    else if (geomType == AssetManager::MeshGeometryDesc::Type::Capsule)
    {
        ci.geometry.sectors = 32;
        ci.geometry.stacks = 24;
    }
    ci.material = material;
    ci.boundsType = boundsTypeOverride;

    auto mesh = _assetManager->createMesh(ci);
    if (!mesh)
    {
        return false;
    }

    _sceneManager->addMeshInstance(instanceName, mesh, transform, boundsTypeOverride);
    return true;
}

uint32_t VulkanEngine::loadGLTFAsync(const std::string &sceneName,
                                     const std::string &modelRelativePath,
                                     const glm::mat4 &transform,
                                     bool preloadTextures)
{
    if (!_asyncLoader || !_assetManager || !_sceneManager)
    {
        return 0;
    }

    const std::string resolvedPath = _assetManager->modelPath(modelRelativePath);
    if (!file_exists_nothrow(resolvedPath))
    {
        Logger::error("[Engine] Failed to enqueue async glTF load for scene '{}' -- model file not found (requested='{}', resolved='{}')",
                     sceneName,
                     modelRelativePath,
                     resolvedPath);
        return 0;
    }

    return _asyncLoader->loadGltfAsync(sceneName, resolvedPath, transform, preloadTextures);
}

uint32_t VulkanEngine::loadGLTFAsync(const std::string &sceneName,
                                     const std::string &modelRelativePath,
                                     const WorldVec3 &translationWorld,
                                     const glm::quat &rotation,
                                     const glm::vec3 &scale,
                                     bool preloadTextures)
{
    if (!_asyncLoader || !_assetManager || !_sceneManager)
    {
        return 0;
    }

    const std::string resolvedPath = _assetManager->modelPath(modelRelativePath);
    if (!file_exists_nothrow(resolvedPath))
    {
        Logger::error("[Engine] Failed to enqueue async glTF load for scene '{}' -- model file not found (requested='{}', resolved='{}')",
                     sceneName,
                     modelRelativePath,
                     resolvedPath);
        return 0;
    }

    return _asyncLoader->loadGltfAsync(sceneName,
                                         resolvedPath,
                                         translationWorld,
                                         rotation,
                                         scale,
                                         preloadTextures);
}

void VulkanEngine::preloadInstanceTextures(const std::string &instanceName)
{
    if (!_textureCache || !_sceneManager)
    {
        return;
    }

    auto gltfScene = _sceneManager->getGLTFInstanceScene(instanceName);
    if (!gltfScene)
    {
        return;
    }

    uint32_t frame = static_cast<uint32_t>(_frameNumber);
    uint32_t count = 0;

    // Mark all materials in this glTF scene as used so TextureCache will
    // schedule their textures for upload before the object is visible.
    for (const auto &[name, material] : gltfScene->materials)
    {
        if (material && material->data.materialSet)
        {
            _textureCache->markMaterialUsed(material->data, frame);
            ++count;
        }
    }

    Logger::info("[Engine] Preloaded {} material sets for instance '{}'", count, instanceName);
}
#endif

void VulkanEngine::cleanup()
{
    if (!_isInitialized) return;

    // Pipeline builders capture render passes and use their descriptor layouts.
    if (_pipelineManager) _pipelineManager->stopWorker();

#if VKR_MESH
    if (_asyncLoader)
    {
        _asyncLoader->shutdown();
        _asyncLoader.reset();
    }
#endif

    vkDeviceWaitIdle(_deviceManager->device());

    print_vma_stats(_deviceManager.get(), "begin");

    _sceneManager->cleanup();
    print_vma_stats(_deviceManager.get(), "after SceneManager");
    dump_vma_json(_deviceManager.get(), "after_SceneManager");

    if (_isInitialized)
    {
        //make sure the gpu has stopped doing its things
        vkDeviceWaitIdle(_deviceManager->device());

        if (_ui)
        {
            _ui->cleanup();
            _ui.reset();
        }
#if VKR_MESH
        if (_picking)
        {
            _picking->cleanup();
            if (_context)
            {
                _context->picking = nullptr;
            }
            _picking.reset();
        }
        if (_debugDraw)
        {
            if (_context)
            {
                _context->debug_draw = nullptr;
            }
            _debugDraw.reset();
        }
#endif

        if (_orbitPlot)
        {
            if (_context)
            {
                _context->orbit_plot = nullptr;
            }
            _orbitPlot.reset();
        }

        // Invalidate per-frame descriptor sets before destroying frame-owned
        // resources referenced by those sets.
        _deviceManager->wait_for_submitted_frame();
        for (unsigned int i = 0; i < FRAME_OVERLAP; ++i)
        {
            _frames[i]._frameDescriptors.clear_pools(_deviceManager->device());
        }

        // Flush all frame deletion queues first while VMA allocator is still alive
        for (unsigned int i = 0; i < FRAME_OVERLAP; ++i)
        {
            _frames[i]._deletionQueue.flush();
        }
        for (unsigned int i = 0; i < FRAME_OVERLAP; ++i)
        {
            _frames[i].cleanup(_deviceManager.get());
        }

#if VKR_MESH
        if (_context->renderer.mesh) metalRoughMaterial.clear_resources(_deviceManager->device());
#endif

        _mainDeletionQueue.flush();
        print_vma_stats(_deviceManager.get(), "after MainDQ flush");
        dump_vma_json(_deviceManager.get(), "after_MainDQ");

        // Destroy persistent descriptor pools before freeing resources referenced
        // by long-lived descriptor sets (materials, cached textures, etc.).
        if (_context && _context->descriptors)
        {
            _context->descriptors->destroy_pools(_deviceManager->device());
        }

        if (_textureCache) { _textureCache->cleanup(); }

        _renderPassManager->cleanup();
        print_vma_stats(_deviceManager.get(), "after RenderPassManager");
        dump_vma_json(_deviceManager.get(), "after_RenderPassManager");

        _pipelineManager->cleanup();
        print_vma_stats(_deviceManager.get(), "after PipelineManager");
        dump_vma_json(_deviceManager.get(), "after_PipelineManager");

        compute.cleanup();
        print_vma_stats(_deviceManager.get(), "after Compute");
        dump_vma_json(_deviceManager.get(), "after_Compute");

        // Ensure RenderGraph's timestamp query pool is destroyed before the device.
        if (_renderGraph)
        {
            _renderGraph->shutdown();
        }

        _swapchainManager->cleanup();
        print_vma_stats(_deviceManager.get(), "after Swapchain");
        dump_vma_json(_deviceManager.get(), "after_Swapchain");

#if VKR_MESH
        if (_assetManager) _assetManager->cleanup();
#endif
        print_vma_stats(_deviceManager.get(), "after AssetManager");
        dump_vma_json(_deviceManager.get(), "after_AssetManager");

        // Release IBL GPU resources (spec/diffuse cubes + BRDF LUT)
        if (_iblManager)
        {
            _iblManager->unload();
        }
        print_vma_stats(_deviceManager.get(), "after IBLManager");
        dump_vma_json(_deviceManager.get(), "after_IBLManager");

        // Ensure ray tracing resources (BLAS/TLAS/instance buffers) are freed before VMA is destroyed
#if VKR_MESH
        if (_rayManager) { _rayManager->cleanup(); }
#endif
        print_vma_stats(_deviceManager.get(), "after RTManager");
        dump_vma_json(_deviceManager.get(), "after_RTManager");

        _resourceManager->cleanup();
        print_vma_stats(_deviceManager.get(), "after ResourceManager");
        dump_vma_json(_deviceManager.get(), "after_ResourceManager");

        _samplerManager->cleanup();
        _descriptorManager->cleanup();
        print_vma_stats(_deviceManager.get(), "after Samplers+Descriptors");
        dump_vma_json(_deviceManager.get(), "after_Samplers_Descriptors");

        // Extra safety: flush frame deletion queues once more before destroying VMA
        for (unsigned int i = 0; i < FRAME_OVERLAP; ++i)
        {
            _frames[i]._deletionQueue.flush();
        }

        print_vma_stats(_deviceManager.get(), "before DeviceManager");
        dump_vma_json(_deviceManager.get(), "before_DeviceManager");
        _deviceManager->cleanup();

        if (_input)
        {
            _input->set_mouse_capture(false);
            _input->set_cursor_mode(CursorMode::Normal);
            _input.reset();
        }
        if (_context)
        {
            _context->input = nullptr;
        }

        SDL_DestroyWindow(_window);
        _window = nullptr;
        SDL_QuitSubSystem(SDL_INIT_VIDEO);
        _isInitialized = false;
    }
}

void VulkanEngine::prepare_scene_for_frame()
{
    if (!_sceneManager)
    {
        return;
    }

    _sceneManager->update_scene();
    _scenePreparedForFrame = true;
}

void VulkanEngine::draw()
{
    if (!_scenePreparedForFrame)
    {
        prepare_scene_for_frame();
    }
    _scenePreparedForFrame = false;

    // Auto exposure readback: resolve last luminance for this frame slot now that the GPU is idle.
    // This drives TonemapPass exposure for the current frame.
    if (_renderPassManager)
    {
        if (auto *tm = _renderPassManager->getPass<TonemapPass>())
        {
            if (auto *ae = _renderPassManager->getPass<AutoExposurePass>())
            {
                const float dt = _sceneManager ? _sceneManager->getDeltaTime() : 0.0f;
                ae->begin_frame(static_cast<uint32_t>(_frameNumber % FRAME_OVERLAP), dt, *tm);
            }
#if VKR_PLANET
            if (_sceneManager) _sceneManager->addInspectionLight(tm->exposure());
#endif
        }
    }

#if VKR_MESH
    if (_debugDraw)
    {
        float debug_dt_s = _frame_delta_time_s;
        if (!std::isfinite(debug_dt_s) || debug_dt_s < 0.0f)
        {
            debug_dt_s = 0.0f;
        }
        if (debug_dt_s <= 0.0f && _sceneManager)
        {
            debug_dt_s = _sceneManager->getDeltaTime();
        }
        _debugDraw->begin_frame(debug_dt_s);
        _frame_delta_time_s = 0.0f;
    }
#endif

#if VKR_PLANET
    if (_orbitPlot)
    {
        _orbitPlot->begin_frame();
    }
#endif

    // Update IBL based on camera position and user-defined reflection volumes.
    if (_iblManager && _sceneManager)
    {
	        WorldVec3 camPosWorld = _sceneManager->getMainCamera().position_world;
	        int newVolume = -1;
	        for (size_t i = 0; i < _iblVolumes.size(); ++i)
	        {
	            const IBLVolume &v = _iblVolumes[i];
	            if (!v.enabled) continue;
	            WorldVec3 local = camPosWorld - v.center_world;
	            bool inside = false;
	            switch (v.shape)
	            {
	            case IBLVolumeShape::Box:
	                inside = (std::abs(local.x) <= static_cast<double>(v.halfExtents.x) &&
	                          std::abs(local.y) <= static_cast<double>(v.halfExtents.y) &&
	                          std::abs(local.z) <= static_cast<double>(v.halfExtents.z));
	                break;
	            case IBLVolumeShape::Sphere:
	            {
	                const double r = static_cast<double>(std::max(v.radius, 0.0f));
	                const double d2 = (local.x * local.x) + (local.y * local.y) + (local.z * local.z);
	                inside = d2 <= (r * r);
	                break;
	            }
	            default:
	                inside = (std::abs(local.x) <= static_cast<double>(v.halfExtents.x) &&
	                          std::abs(local.y) <= static_cast<double>(v.halfExtents.y) &&
	                          std::abs(local.z) <= static_cast<double>(v.halfExtents.z));
	                break;
	            }

	            if (inside)
	            {
	                newVolume = static_cast<int>(i);
	                break;
	            }
	        }

        if (newVolume != _activeIBLVolume)
        {
            IBLPaths *paths = nullptr;
            if (newVolume >= 0)
            {
                paths = &_iblVolumes[newVolume].paths;
            }
            else if (_hasGlobalIBL)
            {
                paths = &_globalIBLPaths;
            }

            // Avoid enqueueing duplicate jobs for the same target volume.
            const bool alreadyPendingForTarget =
                _pendingIBLRequest.active && _pendingIBLRequest.targetVolume == newVolume;

            if (paths && !alreadyPendingForTarget)
            {
                IBLPaths resolved = *paths;
                if (_assetManager)
                {
                    if (!resolved.specularCube.empty()) resolved.specularCube = _assetManager->assetPath(resolved.specularCube);
                    if (!resolved.diffuseCube.empty()) resolved.diffuseCube = _assetManager->assetPath(resolved.diffuseCube);
                    if (!resolved.brdfLut2D.empty()) resolved.brdfLut2D = _assetManager->assetPath(resolved.brdfLut2D);
                    if (!resolved.background2D.empty()) resolved.background2D = _assetManager->assetPath(resolved.background2D);
                }
                *paths = resolved;

                if (_iblManager->loadAsync(resolved))
                {
                    _pendingIBLRequest.active = true;
                    _pendingIBLRequest.targetVolume = newVolume;
                    _pendingIBLRequest.paths = resolved;
                }
                else
                {
                    Logger::warn("[Engine] Warning: failed to enqueue IBL load for {} (specular='{}')",
                                 (newVolume >= 0) ? "volume" : "global environment",
                                 resolved.specularCube);
                }
            }
        }
    }

#if VKR_MESH
    if (_picking)
    {
        const bool ui_capture_mouse = _ui && _ui->wantCaptureMouse();
        _picking->update_hover(ui_capture_mouse);
    }
#endif

    // Compute desired internal render-target extent from logical extent + render scale.
    _drawExtent = scaled_extent(_logicalRenderExtent, renderScale);
    if (_swapchainManager)
    {
        VkExtent2D current = _swapchainManager->renderExtent();
        if (current.width != _drawExtent.width || current.height != _drawExtent.height)
        {
            _swapchainManager->resize_render_targets(_drawExtent);
        }
    }

    uint32_t swapchainImageIndex;

    VkResult e = vkAcquireNextImageKHR(_deviceManager->device(),
                                       _swapchainManager->swapchain(),
                                       1000000000,
                                       get_current_frame()._swapchainSemaphore,
                                       nullptr,
                                       &swapchainImageIndex);
    if (e == VK_ERROR_OUT_OF_DATE_KHR)
    {
        resize_requested = true;
        return;
    }
    if (e == VK_SUBOPTIMAL_KHR)
    {
        // Acquire succeeded and signaled the semaphore. Keep rendering this frame
        // so the semaphore gets waited on, but schedule a resize soon.
        resize_requested = true;
    }
    else
    {
        VK_CHECK(e);
    }


    //now that we are sure that the commands finished executing, we can safely reset the command buffer to begin recording again.
    VK_CHECK(vkResetCommandBuffer(get_current_frame()._mainCommandBuffer, 0));

#if VKR_MESH
    // Build or update TLAS for current frame now that the previous frame is idle.
    // TLAS is used for hybrid/full RT shadows and RT-assisted SSR reflections.
    // For reflections, only build TLAS when RT is actually enabled (reflectionMode != 0).
    // For shadows, only build TLAS when shadows are enabled and an RT shadow mode is selected.
    const bool rtShadowsActive =
        _context->shadowSettings.enabled && (_context->shadowSettings.mode != 0u);
    const bool rtPunctualShadowsActive =
        _context->shadowSettings.enabled &&
        (_context->shadowSettings.punctualMode == 2u || _context->shadowSettings.punctualMode == 3u);
    const bool rtReflectionsActive =
        _context->enableSSR && (_context->reflectionMode != 0u);
    if (_rayManager && (rtShadowsActive || rtPunctualShadowsActive || rtReflectionsActive))
    {
        _rayManager->buildTLASFromDrawContext(_context->getMainDrawContext(), get_current_frame()._deletionQueue);
    }
#endif

    //naming it cmd for shorter writing
    VkCommandBuffer cmd = get_current_frame()._mainCommandBuffer;

    //begin the command buffer recording. We will use this command buffer exactly once, so we want to let vulkan know that
    VkCommandBufferBeginInfo cmdBeginInfo = vkinit::command_buffer_begin_info(
        VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT);

    //---------------------------
    VK_CHECK(vkBeginCommandBuffer(cmd, &cmdBeginInfo));

    VkSemaphoreSubmitInfo scene_wait{};

    // publish per-frame pointers and draw extent to context for passes
    _context->currentFrame = &get_current_frame();
    _context->frameIndex = static_cast<uint32_t>(_frameNumber);
    _context->drawExtent = _drawExtent;

    // Inform VMA of current frame for improved internal stats/aging (optional).
    vmaSetCurrentFrameIndex(_deviceManager->allocator(), _context->frameIndex);

    // Optional: check for shader changes and hot-reload pipelines
    if (_pipelineManager)
    {
        _pipelineManager->pumpMainThread(get_current_frame()._deletionQueue);
        _pipelineManager->hotReloadChanged();
    }

    // --- RenderGraph frame build ---
    if (_renderGraph)
    {
        _renderGraph->clear();

        RGImageHandle hDraw = _renderGraph->import_draw_image();
        RGImageHandle hSwapchain = _renderGraph->import_swapchain_image(swapchainImageIndex);
        RGImageHandle hDepth{};
        if (_context->renderer.mesh) hDepth = _renderGraph->import_depth_image();

        // Prior to building passes, pump texture loads for this frame.
        if (_textureCache)
        {
            size_t budget = queryTextureBudgetBytes();
            _textureCache->setGpuBudgetBytes(budget);
            _textureCache->evictToBudget(budget);
            _textureCache->pumpLoads(*_resourceManager, get_current_frame());
        }

        if (_renderPassManager) _renderPassManager->preload_textures();
        _resourceManager->register_upload_pass(*_renderGraph, get_current_frame());

        ImGuiPass *imguiPass = nullptr;
        RGImageHandle finalColor = hDraw;
        RGImageHandle controlColor{};

        if (_renderPassManager)
        {
            if (auto *background = _renderPassManager->getPass<BackgroundPass>())
            {
                background->register_graph(_renderGraph.get(), hDraw, hDepth);
            }
            RGImageHandle hdrTarget = hDraw;
#if VKR_MESH
            if (_context->renderer.mesh)
                hdrTarget = _renderPassManager->register_mesh(*_renderGraph, hDraw, hDepth);
#endif

            if (scene_pass)
                scene_wait = scene_pass(*_renderGraph, hdrTarget, hDepth);

            imguiPass = _renderPassManager->getImGuiPass();

            // Preview, SDR screenshots and video share the linear bloom pyramid.
            if (auto *tonemap = _renderPassManager->getPass<TonemapPass>())
            {
                using Target = TonemapPass::Target;
                const auto bloom = tonemap->register_bloom(_renderGraph.get(), hdrTarget);
                if (tonemap->videoOutput)
                {
                    auto video = tonemap->register_graph(_renderGraph.get(), hdrTarget, bloom,
                        tonemap->videoHDR ? Target::VideoHDR : Target::VideoSDR);
                    tonemap->videoOutput(*_renderGraph, video);
                }
                if (output_pass)
                {
                    auto sdr = tonemap->register_graph(_renderGraph.get(), hdrTarget, bloom, Target::Capture);
                    output_pass(*_renderGraph, sdr);
                }
                if (pending_capture && _swapchainManager->hdr())
                    controlColor = tonemap->register_graph(_renderGraph.get(), hdrTarget, bloom, Target::LinearSDR);
                finalColor = tonemap->register_graph(_renderGraph.get(), hdrTarget, bloom, Target::Preview);
            }
            else
            {
                finalColor = hdrTarget;
            }

#if VKR_MESH
            if (_context->renderer.mesh) _renderPassManager->emit_debug_draw();
#endif
            auto finish = [&](RGImageHandle color) {
#if VKR_MESH
                if (_context->renderer.mesh)
                    color = _renderPassManager->register_overlays(*_renderGraph, color, hDepth);
#endif
                if (auto *fxaa = _renderPassManager->getPass<FxaaPass>())
                    color = fxaa->register_graph(_renderGraph.get(), color);
                return color;
            };
            finalColor = finish(finalColor);
            if (controlColor) controlColor = finish(controlColor);
        }

        RGImageHandle overlay{};
        if ((pending_capture && pending_capture->include_ui) ||
            _swapchainManager->output() != SwapchainManager::Output::SDR ||
            _swapchainManager->swapchainImageFormat() != SwapchainManager::sdr_format)
        {
            // ImGui blends gamma-encoded colors. Composite its transparent layer
            // in display light before PQ encoding, never directly into PQ pixels.
            if (imguiPass && ImGui::GetDrawData() && ImGui::GetDrawData()->TotalVtxCount)
            {
                RGImageDesc desc{};
                desc.name = "display.ui";
                desc.format = SwapchainManager::sdr_format;
                desc.extent = _swapchainManager->swapchainExtent();
                desc.usage = VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT;
                overlay = _renderGraph->create_image(desc);
                imguiPass->register_graph(_renderGraph.get(), overlay, true);
            }
            imguiPass = nullptr;
        }
        if (pending_capture)
        {
            register_frame_capture(*_renderGraph, controlColor ? controlColor : finalColor, overlay,
                                   *_context, std::move(pending_capture));
        }
        auto appendPresentExtras = [imguiPass, hSwapchain](RenderGraph &graph)
        {
            if (imguiPass) imguiPass->register_graph(&graph, hSwapchain);
        };

        _renderGraph->add_present_chain(finalColor, hSwapchain, appendPresentExtras, overlay);

        // Apply persistent pass enable overrides
        for (size_t i = 0; i < _renderGraph->pass_count(); ++i)
        {
            const char* name = _renderGraph->pass_name(i);
            auto it = _rgPassToggles.find(name);
            if (it != _rgPassToggles.end())
            {
                _renderGraph->set_pass_enabled(i, it->second);
            }
        }

        if (_renderGraph->compile())
        {
            _renderGraph->execute(cmd, static_cast<uint32_t>(_frameNumber % FRAME_OVERLAP));
        }
    }

    VK_CHECK(vkEndCommandBuffer(cmd));

    VkCommandBufferSubmitInfo cmdinfo = vkinit::command_buffer_submit_info(cmd);

    const std::array waits{
        vkinit::semaphore_submit_info(RenderGraph::swapchain_acquire_stages,
                                      get_current_frame()._swapchainSemaphore),
        scene_wait,
    };
    const VkSemaphore presentSemaphore = _swapchainManager->present_semaphore(swapchainImageIndex);
    VkSemaphoreSubmitInfo signalInfo = vkinit::semaphore_submit_info(VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT,
                                                                     presentSemaphore);

    VkSubmitInfo2 submit = vkinit::submit_info(&cmdinfo, &signalInfo, nullptr);
    submit.waitSemaphoreInfoCount = scene_wait.semaphore ? 2u : 1u;
    submit.pWaitSemaphoreInfos = waits.data();
    //------------
    _deviceManager->submit_frame(submit, get_current_frame()._renderFence);

    VkPresentInfoKHR presentInfo = vkinit::present_info();

    VkSwapchainKHR swapchain = _swapchainManager->swapchain();
    presentInfo.pSwapchains = &swapchain;
    presentInfo.swapchainCount = 1;

    presentInfo.pWaitSemaphores = &presentSemaphore;
    presentInfo.waitSemaphoreCount = 1;

    presentInfo.pImageIndices = &swapchainImageIndex;

    VkResult presentResult = vkQueuePresentKHR(_deviceManager->graphicsQueue(), &presentInfo);
    if (_swapchainManager)
    {
        _swapchainManager->set_swapchain_image_layout(swapchainImageIndex, VK_IMAGE_LAYOUT_PRESENT_SRC_KHR);
    }
    if (presentResult == VK_ERROR_OUT_OF_DATE_KHR || presentResult == VK_SUBOPTIMAL_KHR)
    {
        resize_requested = true;
    }
    else
    {
        VK_CHECK(presentResult);
    }

    if (_swapchainManager->poll_display()) resize_requested = true;
    _frameNumber++;
}

namespace
{
    struct NativeEventDispatchCtx
    {
        VulkanEngine *engine = nullptr;
    };

    void dispatch_native_event(void *user, InputSystem::NativeEventView view)
    {
        auto *ctx = static_cast<NativeEventDispatchCtx *>(user);
        if (!ctx || !ctx->engine || view.backend != InputSystem::NativeBackend::SDL2 || view.data == nullptr)
        {
            return;
        }

        const SDL_Event &e = *static_cast<const SDL_Event *>(view.data);

        if (ctx->engine->ui())
        {
            ctx->engine->ui()->processEvent(e);
        }
    }
} // namespace

void VulkanEngine::run()
{
    bool bQuit = false;

    //main loop
    while (!bQuit)
    {
        auto start = std::chrono::system_clock::now();

        if (_input)
        {
            _input->begin_frame();
            _input->pump_events();

            if (_input->quit_requested())
            {
                bQuit = true;
            }

            freeze_rendering = _input->window_minimized();

            if (_input->resize_requested())
            {
                resize_requested = true;
                _last_resize_event_ms = _input->last_resize_event_ms();
                _input->clear_resize_request();
            }
        }

        const bool ui_capture_mouse = _ui && _ui->wantCaptureMouse();
        bool ui_capture_keyboard = _ui && _ui->wantCaptureKeyboard();

        if (_input)
        {
            NativeEventDispatchCtx ctx{};
            ctx.engine = this;
            _input->for_each_native_event(dispatch_native_event, &ctx);
        }

        CameraRig *rig = _sceneManager ? &_sceneManager->getCameraRig() : nullptr;
        const bool explore = rig && rig->uses_explore_input();
#if VKR_MESH
        if (_picking && _input)
        {
            _picking->process_input(*_input, ui_capture_mouse, 0u, explore);
        }
#endif

        if (rig && _input)
        {
            const auto &pointer = _input->state();
            const bool camera_press = pointer.mouse_pressed(MouseButton::Right) ||
                    (explore && pointer.mouse_pressed(MouseButton::Left) && !pointer.modifiers().shift);
            if (rig->uses_free_input() && camera_press && !ui_capture_mouse &&
                _ui && _ui->releaseKeyboardFocus())
            {
                ui_capture_keyboard = false;
            }
            rig->process_input(*_input, ui_capture_keyboard, ui_capture_mouse);
        }

        if (freeze_rendering)
        {
            //throttle the speed to avoid the endless spinning
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            continue;
        }
        if (resize_requested)
        {
            const uint32_t now_ms = SDL_GetTicks();
            if (now_ms - _last_resize_event_ms >= RESIZE_DEBOUNCE_MS)
            {
                _swapchainManager->resize_swapchain(_window);
                if (_ui)
                {
                    _ui->onSwapchainRecreated();
                }
                resize_requested = false;
            }
        }

        // Begin frame: wait for the GPU, resolve pending ID-buffer picks,
        // and clear per-frame resources before building UI and recording commands.
        VK_CHECK(vkWaitForFences(_deviceManager->device(), 1, &get_current_frame()._renderFence, true, 1000000000));

#if VKR_MESH
        // Commit async asset loads immediately after fence wait every frame.
        if (_asyncLoader && _sceneManager)
        {
            _asyncLoader->pumpMainThread(*_sceneManager);
        }

        // Safe to destroy any BLAS queued for deletion now that the previous frame is idle.
        if (_rayManager) { _rayManager->flushPendingDeletes(); }

        // Progress queued BLAS builds over multiple frames to avoid large
        // stalls when many meshes require ray tracing structures at once.
        if (_rayManager) { _rayManager->pumpBlasBuilds(1); }
#endif

        // Commit any completed async IBL load now that the GPU is idle.
        if (_iblManager && _pendingIBLRequest.active)
        {
            IBLManager::AsyncResult iblRes = _iblManager->pumpAsync();
            if (iblRes.completed)
            {
                if (iblRes.success)
                {
                    if (_pendingIBLRequest.targetVolume >= 0)
                    {
                        _activeIBLVolume = _pendingIBLRequest.targetVolume;
                    }
                    else
                    {
                        _activeIBLVolume = -1;
                        _hasGlobalIBL = true;
                    }
                }
                else
                {
                    Logger::warn("[Engine] Warning: async IBL load failed (specular='{}')",
                                 _pendingIBLRequest.paths.specularCube);
                }
                _pendingIBLRequest.active = false;
            }
        }

#if VKR_MESH
        if (_picking)
        {
            _picking->begin_frame();
        }
#endif

        // Invalidate descriptor sets in this frame slot before destroying
        // resources they may reference from the same slot's deletion queue.
        get_current_frame()._frameDescriptors.clear_pools(_deviceManager->device());
        get_current_frame()._deletionQueue.flush();
        if (_renderGraph)
        {
            _renderGraph->resolve_timings(static_cast<uint32_t>(_frameNumber % FRAME_OVERLAP));
        }

        prepare_scene_for_frame();

        if (_ui)
        {
            _ui->beginFrame();
            _ui->endFrame();
        }
        draw();

        auto end = std::chrono::system_clock::now();

        //convert to microseconds (integer), and then come back to miliseconds
        auto elapsed = std::chrono::duration_cast<std::chrono::microseconds>(end - start);
        stats.frametime = elapsed.count() / 1000.f;
    }
}

void VulkanEngine::initFrameResources()
{
    // descriptor pool sizes per-frame
    std::vector<DescriptorAllocatorGrowable::PoolSizeRatio> frame_sizes = {
        {VK_DESCRIPTOR_TYPE_STORAGE_IMAGE, 3},
        {VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 3},
        {VK_DESCRIPTOR_TYPE_UNIFORM_BUFFER, 3},
        {VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER, 4},
        {VK_DESCRIPTOR_TYPE_ACCELERATION_STRUCTURE_KHR, 1},
    };

    for (unsigned int i = 0; i < FRAME_OVERLAP; ++i)
    {
        _frames[i].init(_deviceManager.get(), frame_sizes);
    }
}

#if VKR_MESH
void VulkanEngine::initPipelines()
{
    metalRoughMaterial.build_pipelines(this);
}

namespace
{
    // Rebuild a node's world transform in glTF local space, layering per-instance
    // local offsets on top of the base localTransform at each node in the chain.
    glm::mat4 build_node_world_with_overrides(const Node *node,
                                              const std::unordered_map<const Node*, glm::mat4> &overrides)
    {
        if (!node)
        {
            return glm::mat4(1.0f);
        }

        std::vector<const Node*> chain;
        const Node *cur = node;
        while (cur)
        {
            chain.push_back(cur);
            std::shared_ptr<Node> parent = cur->parent.lock();
            cur = parent ? parent.get() : nullptr;
        }

        glm::mat4 world(1.0f);
        for (auto it = chain.rbegin(); it != chain.rend(); ++it)
        {
            const Node *n = *it;
            glm::mat4 local = n->localTransform;
            auto ovIt = overrides.find(n);
            if (ovIt != overrides.end())
            {
                // Layer the override in local space for this instance.
                local = local * ovIt->second;
            }
            world = world * local;
        }
        return world;
    }
}

void MeshNode::Draw(const glm::mat4 &topMatrix, DrawContext &ctx)
{
    glm::mat4 nodeMatrix;
    if (ctx.gltfNodeLocalOverrides && !ctx.gltfNodeLocalOverrides->empty())
    {
        glm::mat4 world = build_node_world_with_overrides(this, *ctx.gltfNodeLocalOverrides);
        nodeMatrix = topMatrix * world;
    }
    else
    {
        nodeMatrix = topMatrix * worldTransform;
    }

    if (!mesh)
    {
        Node::Draw(topMatrix, ctx);
        return;
    }

    for (uint32_t i = 0; i < mesh->surfaces.size(); ++i)
    {
        const auto &s = mesh->surfaces[i];

        RenderObject def{};
        def.indexCount = s.count;
        def.firstIndex = s.startIndex;
        def.indexBuffer = mesh->meshBuffers.indexBuffer.buffer;
        def.vertexBuffer = mesh->meshBuffers.vertexBuffer.buffer;
        def.bounds = s.bounds; // ensure culling uses correct mesh-local AABB
        def.material = &s.material->data;

        def.transform = nodeMatrix;
        def.vertexBufferAddress = mesh->meshBuffers.vertexBufferAddress;
        def.sourceMesh = mesh.get();
        def.surfaceIndex = i;
        def.objectID = ctx.nextID++;
        def.sourceScene = scene;
        def.sourceNode = this;

        if (s.material->data.passType == MaterialPass::Transparent)
        {
            ctx.TransparentSurfaces.push_back(def);
        }
        else if (s.material->data.passType == MaterialPass::MeshVFX)
        {
            ctx.MeshVfxSurfaces.push_back(def);
        }
        else
        {
            ctx.OpaqueSurfaces.push_back(def);
        }
    }

    // recurse down
    Node::Draw(topMatrix, ctx);
}
#endif
