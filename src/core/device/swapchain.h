#pragma once

#include <core/types.h>
#include <core/config.h>
#include <core/display.h>
#include <core/display/monitor.h>

class ResourceManager;
class DeviceManager;

class SwapchainManager
{
public:
    static constexpr VkFormat sdr_format = VK_FORMAT_B8G8R8A8_UNORM;
    static constexpr VkFormat hdr_format = VK_FORMAT_R16G16B16A16_SFLOAT;
    using Output = render_output::Output;
    static bool is_hdr(Output mode) { return mode == Output::ScRGB || mode == Output::HDR10; }
    struct DisplaySettings
    {
        Output requested = Output::Auto;
        float paper_white = 160.f;
        float peak = 0.f; // Zero follows the monitor.
        float ui_white = 0.f;
        float shoulder = 1.f;

        // An export must not change when the preview moves between monitors.
        float video_peak() const { return peak > 0.f ? peak : 1000.f; }
    } display;

    float peak_nits() const;
    float ui_nits() const;
    bool poll_display();
    Output output() const { return _output; }
    bool hdr() const { return is_hdr(_output); }
    bool encode_srgb() const { return _encode_srgb; }
    float sc_rgb_scale() const { return _sc_rgb_scale; }
    void update_hdr_metadata();

    void init(DeviceManager *deviceManager, ResourceManager *resourceManager, bool meshTargets)
    {
        _deviceManager = deviceManager;
        _resourceManager = resourceManager;
        _meshTargets = meshTargets;
    }

    void cleanup();

    void set_window_extent_from_window(struct SDL_Window *window);
    void init_swapchain(SDL_Window *window);
    void create_swapchain(uint32_t width, uint32_t height);
    void destroy_swapchain();
    void resize_swapchain(struct SDL_Window *window);
    void resize_render_targets(VkExtent2D renderExtent);

    VkSwapchainKHR swapchain() const { return _swapchain; }
    VkFormat swapchainImageFormat() const { return _swapchainImageFormat; }
    VkExtent2D swapchainExtent() const { return _swapchainExtent; }
    const std::vector<VkImage> &swapchainImages() const { return _swapchainImages; }
    const std::vector<VkImageView> &swapchainImageViews() const { return _swapchainImageViews; }
    VkSemaphore present_semaphore(uint32_t index) const { return _presentSemaphores.at(index); }
    VkImageLayout swapchain_image_layout(uint32_t index) const;
    void set_swapchain_image_layout(uint32_t index, VkImageLayout layout);

    AllocatedImage drawImage() const { return _drawImage; }
    AllocatedImage depthImage() const { return _depthImage; }
    AllocatedImage gBufferPosition() const { return _gBufferPosition; }
    AllocatedImage gBufferNormal() const { return _gBufferNormal; }
    AllocatedImage gBufferAlbedo() const { return _gBufferAlbedo; }
    AllocatedImage gBufferExtra() const { return _gBufferExtra; }
    AllocatedImage idBuffer() const { return _idBuffer; }
    VkExtent2D windowExtent() const { return _windowExtent; }
    VkExtent2D renderExtent() const { return _renderExtent; }
    void set_render_extent(VkExtent2D extent) { _renderExtent = extent; }

    bool resize_requested{false};

private:
    DeviceManager *_deviceManager = nullptr;
    ResourceManager* _resourceManager = nullptr;

    VkSwapchainKHR _swapchain = nullptr;
    std::unique_ptr<render_output::MonitorProbe> _probe;
    render_output::Monitor _monitor;
    Output _output = Output::SDR;
    bool _encode_srgb = false;
    float _sc_rgb_scale = 1.f;
    VkFormat _swapchainImageFormat = {};
    VkExtent2D _swapchainExtent = {};
    VkExtent2D _windowExtent{kRenderWidth, kRenderHeight};
    VkExtent2D _renderExtent{kRenderWidth, kRenderHeight};

    std::vector<VkImage> _swapchainImages;
    std::vector<VkImageView> _swapchainImageViews;
    std::vector<VkImageLayout> _swapchainImageLayouts;
    // Presentation may outlive a frame fence. Reuse only after acquiring the same image.
    std::vector<VkSemaphore> _presentSemaphores;

    bool _meshTargets = true;
    AllocatedImage _drawImage = {};
    AllocatedImage _depthImage = {};
    AllocatedImage _gBufferPosition = {};
    AllocatedImage _gBufferNormal = {};
    AllocatedImage _gBufferAlbedo = {};
    AllocatedImage _gBufferExtra = {};
    AllocatedImage _idBuffer = {};

    DeletionQueue _deletionQueue;
};
