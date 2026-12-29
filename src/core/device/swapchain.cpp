#include "swapchain.h"

#include <SDL_video.h>
#include "SDL2/SDL_vulkan.h"

#include "device.h"
#include "core/util/initializers.h"
#include "resource.h"
#include <stdexcept>
#include <algorithm>

float SwapchainManager::peak_nits() const
{
    if (display.peak > 0.f) return display.peak;
    return _monitor.peak >= 80.f && _monitor.peak <= 10000.f ? _monitor.peak : 1000.f;
}

float SwapchainManager::ui_nits() const
{
    const float white = display.ui_white > 0.f ? display.ui_white : _monitor.sdr_white;
    return std::min(white >= 40.f && white <= 10000.f ? white : 140.f, peak_nits());
}

bool SwapchainManager::poll_display()
{
    if (!_probe) return false;
    const auto next = _probe->poll();
    if (next == _monitor) return false;
    const bool recreate = display.requested == Output::Auto && next.hdr != _monitor.hdr;
    _monitor = next;
    Logger::info("[Display] Monitor {} | peak {} nits | SDR white {} nits",
                 next.hdr ? "HDR" : "SDR", next.peak, next.sdr_white);
    if (!recreate && _swapchain) update_hdr_metadata();
    return recreate;
}

// Swapchain + per-frame targets (HDR draw, depth, GBuffer) management.
//
// Create/resize/destroy logic keeps per-frame images in a local deletion queue
// so they are cleaned up with the swapchain. The engine imports those images
// into the Render Graph each frame.
void SwapchainManager::init_swapchain(SDL_Window *window)
{
    if (window) _probe = render_output::watch_monitor(window);
    poll_display();
    create_swapchain(_windowExtent.width, _windowExtent.height);

    // Create images used across the frame (draw, depth, GBuffer).
    // These are sized to _renderExtent (independent of the swapchain extent)
    // so the engine can render at a different internal resolution and then
    // upscale/letterbox into the swapchain.
    if (_renderExtent.width == 0 || _renderExtent.height == 0)
    {
        _renderExtent = _windowExtent;
    }
    resize_render_targets(_renderExtent);
}

void SwapchainManager::set_window_extent_from_window(struct SDL_Window *window)
{
    if (!window)
    {
        return;
    }

    int w = 0, h = 0;
    SDL_Vulkan_GetDrawableSize(window, &w, &h);
    if (w <= 0 || h <= 0)
    {
        SDL_GetWindowSize(window, &w, &h);
    }
    if (w > 0 && h > 0)
    {
        _windowExtent.width = static_cast<uint32_t>(w);
        _windowExtent.height = static_cast<uint32_t>(h);
    }
}

void SwapchainManager::cleanup()
{
    _probe.reset();
    _deletionQueue.flush();
    destroy_swapchain();
    Logger::info("SwapchainManager::cleanup()");
}

void SwapchainManager::resize_render_targets(VkExtent2D renderExtent)
{
    if (!_deviceManager || !_resourceManager) return;
    if (renderExtent.width == 0 || renderExtent.height == 0) return;

    // Avoid doing work when nothing changes (common when called every frame).
    if (_renderExtent.width == renderExtent.width &&
        _renderExtent.height == renderExtent.height &&
        _drawImage.image != VK_NULL_HANDLE &&
        (!_meshTargets || _depthImage.image != VK_NULL_HANDLE))
    {
        return;
    }

    // These render targets are shared across frame slots. Waiting only for the
    // current frame fence is not enough because the previous frame can still be
    // using them when the runtime render resolution changes.
    const bool has_existing_targets =
        _drawImage.image != VK_NULL_HANDLE ||
        _depthImage.image != VK_NULL_HANDLE ||
        _gBufferPosition.image != VK_NULL_HANDLE ||
        _gBufferNormal.image != VK_NULL_HANDLE ||
        _gBufferAlbedo.image != VK_NULL_HANDLE ||
        _gBufferExtra.image != VK_NULL_HANDLE ||
        _idBuffer.image != VK_NULL_HANDLE;
    if (has_existing_targets)
    {
        VK_CHECK(vkQueueWaitIdle(_deviceManager->graphicsQueue()));
    }

    // Destroy previous targets (if any), then recreate at the new extent.
    _deletionQueue.flush();
    _renderExtent = renderExtent;

    VkExtent3D drawImageExtent = { _renderExtent.width, _renderExtent.height, 1 };

    // Draw HDR target
    _drawImage = {};
    _drawImage.imageFormat = VK_FORMAT_R16G16B16A16_SFLOAT;
    _drawImage.imageExtent = drawImageExtent;

    VkImageUsageFlags drawImageUsages{};
    drawImageUsages |= VK_IMAGE_USAGE_TRANSFER_SRC_BIT;
    drawImageUsages |= VK_IMAGE_USAGE_STORAGE_BIT;
    drawImageUsages |= VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT;
    // Post-processing (tonemap) samples HDR; allow sampling.
    drawImageUsages |= VK_IMAGE_USAGE_SAMPLED_BIT;

    VkImageCreateInfo rimg_info = vkinit::image_create_info(_drawImage.imageFormat, drawImageUsages, drawImageExtent);

    VmaAllocationCreateInfo rimg_allocinfo = {};
    rimg_allocinfo.usage = VMA_MEMORY_USAGE_GPU_ONLY;
    rimg_allocinfo.requiredFlags = static_cast<VkMemoryPropertyFlags>(VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT);

    vmaCreateImage(_deviceManager->allocator(), &rimg_info, &rimg_allocinfo,
                   &_drawImage.image, &_drawImage.allocation, nullptr);

    VkImageViewCreateInfo rview_info = vkinit::imageview_create_info(_drawImage.imageFormat, _drawImage.image,
                                                                     VK_IMAGE_ASPECT_COLOR_BIT);
    VK_CHECK(vkCreateImageView(_deviceManager->device(), &rview_info, nullptr, &_drawImage.imageView));

    if (_meshTargets)
    {
        // Depth
        _depthImage = {};
        _depthImage.imageFormat = VK_FORMAT_D32_SFLOAT;
        _depthImage.imageExtent = drawImageExtent;
        VkImageUsageFlags depthImageUsages{};
        depthImageUsages |= VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT;
        depthImageUsages |= VK_IMAGE_USAGE_SAMPLED_BIT;
        VkImageCreateInfo dimg_info = vkinit::image_create_info(_depthImage.imageFormat, depthImageUsages, drawImageExtent);
        vmaCreateImage(_deviceManager->allocator(), &dimg_info, &rimg_allocinfo, &_depthImage.image,
                       &_depthImage.allocation, nullptr);
        VkImageViewCreateInfo dview_info = vkinit::imageview_create_info(_depthImage.imageFormat, _depthImage.image,
                                                                         VK_IMAGE_ASPECT_DEPTH_BIT);
        VK_CHECK(vkCreateImageView(_deviceManager->device(), &dview_info, nullptr, &_depthImage.imageView));

        // GBuffer (SRGB not used to keep linear lighting)
        _gBufferPosition = _resourceManager->create_image(drawImageExtent, VK_FORMAT_R32G32B32A32_SFLOAT,
                                                          VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT);
        _gBufferNormal = _resourceManager->create_image(drawImageExtent, VK_FORMAT_R16G16B16A16_SFLOAT,
                                                        VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT);
        _gBufferAlbedo = _resourceManager->create_image(drawImageExtent, VK_FORMAT_R8G8B8A8_UNORM,
                                                        VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT);
        _gBufferExtra = _resourceManager->create_image(drawImageExtent, VK_FORMAT_R16G16B16A16_SFLOAT,
                                                       VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT);
        _idBuffer = _resourceManager->create_image(drawImageExtent, VK_FORMAT_R32_UINT,
                                                   VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT |
                                                   VK_IMAGE_USAGE_TRANSFER_SRC_BIT |
                                                   VK_IMAGE_USAGE_SAMPLED_BIT);
    }

    _deletionQueue.push_function([this]() {
        if (_drawImage.imageView) vkDestroyImageView(_deviceManager->device(), _drawImage.imageView, nullptr);
        if (_drawImage.image) vmaDestroyImage(_deviceManager->allocator(), _drawImage.image, _drawImage.allocation);

        if (_depthImage.imageView) vkDestroyImageView(_deviceManager->device(), _depthImage.imageView, nullptr);
        if (_depthImage.image) vmaDestroyImage(_deviceManager->allocator(), _depthImage.image, _depthImage.allocation);

        if (_gBufferPosition.image) _resourceManager->destroy_image(_gBufferPosition);
        if (_gBufferNormal.image) _resourceManager->destroy_image(_gBufferNormal);
        if (_gBufferAlbedo.image) _resourceManager->destroy_image(_gBufferAlbedo);
        if (_gBufferExtra.image) _resourceManager->destroy_image(_gBufferExtra);
        if (_idBuffer.image) _resourceManager->destroy_image(_idBuffer);

        _drawImage = {};
        _depthImage = {};
        _gBufferPosition = {};
        _gBufferNormal = {};
        _gBufferAlbedo = {};
        _gBufferExtra = {};
        _idBuffer = {};
    });
}

void SwapchainManager::create_swapchain(uint32_t width, uint32_t height)
{
    vkb::SwapchainBuilder swapchainBuilder{
        _deviceManager->physicalDevice(), _deviceManager->device(), _deviceManager->surface()
    };

    const auto build = [&](Output requested) {
        auto builder = swapchainBuilder;
        if (requested == Output::ScRGB)
            builder.add_fallback_format({hdr_format, VK_COLOR_SPACE_EXTENDED_SRGB_LINEAR_EXT});
        if (requested == Output::HDR10 || (requested == Output::ScRGB && display.requested == Output::Auto))
        {
            builder.add_fallback_format({VK_FORMAT_A2B10G10R10_UNORM_PACK32, VK_COLOR_SPACE_HDR10_ST2084_EXT});
            builder.add_fallback_format({VK_FORMAT_A2R10G10B10_UNORM_PACK32, VK_COLOR_SPACE_HDR10_ST2084_EXT});
        }
        if (requested == Output::DisplayP3)
        {
            builder.add_fallback_format({hdr_format, VK_COLOR_SPACE_DISPLAY_P3_LINEAR_EXT});
            for (VkFormat format : {VK_FORMAT_A2B10G10R10_UNORM_PACK32, VK_FORMAT_A2R10G10B10_UNORM_PACK32,
                                    sdr_format, VK_FORMAT_R8G8B8A8_UNORM, VK_FORMAT_B8G8R8A8_SRGB, VK_FORMAT_R8G8B8A8_SRGB})
                builder.add_fallback_format({format, VK_COLOR_SPACE_DISPLAY_P3_NONLINEAR_EXT});
        }
        return builder
            .add_fallback_format({sdr_format, VK_COLOR_SPACE_SRGB_NONLINEAR_KHR})
            .add_fallback_format({VK_FORMAT_R8G8B8A8_UNORM, VK_COLOR_SPACE_SRGB_NONLINEAR_KHR})
            .add_fallback_format({VK_FORMAT_B8G8R8A8_SRGB, VK_COLOR_SPACE_SRGB_NONLINEAR_KHR})
            .add_fallback_format({VK_FORMAT_R8G8B8A8_SRGB, VK_COLOR_SPACE_SRGB_NONLINEAR_KHR})
            .set_desired_present_mode(VK_PRESENT_MODE_FIFO_KHR)
            .set_desired_extent(width, height)
            .add_image_usage_flags(VK_IMAGE_USAGE_TRANSFER_DST_BIT | VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT)
            .build();
    };
    const auto preferred = render_output::preferred_output(display.requested, _monitor.hdr);
    auto result = build(preferred);
    if (!result && preferred == Output::ScRGB && display.requested == Output::Auto)
        result = build(Output::HDR10);
    if (!result && preferred != Output::SDR)
        result = build(Output::SDR);
    if (!result)
        throw std::runtime_error("Swapchain creation failed: " + result.error().message());
    auto &vkbSwapchain = result.value();
    _swapchainImageFormat = vkbSwapchain.image_format;
    _output = Output::SDR;
    if (vkbSwapchain.color_space == VK_COLOR_SPACE_EXTENDED_SRGB_LINEAR_EXT && _swapchainImageFormat == hdr_format)
        _output = Output::ScRGB;
    else if (vkbSwapchain.color_space == VK_COLOR_SPACE_HDR10_ST2084_EXT)
        _output = Output::HDR10;
    else if (vkbSwapchain.color_space == VK_COLOR_SPACE_DISPLAY_P3_LINEAR_EXT ||
             vkbSwapchain.color_space == VK_COLOR_SPACE_DISPLAY_P3_NONLINEAR_EXT)
        _output = Output::DisplayP3;
    // sRGB attachments apply the transfer function in hardware.
    _encode_srgb = (vkbSwapchain.color_space == VK_COLOR_SPACE_SRGB_NONLINEAR_KHR ||
                    vkbSwapchain.color_space == VK_COLOR_SPACE_DISPLAY_P3_NONLINEAR_EXT) &&
                   _swapchainImageFormat != VK_FORMAT_B8G8R8A8_SRGB && _swapchainImageFormat != VK_FORMAT_R8G8B8A8_SRGB;
    _sc_rgb_scale = _output == Output::ScRGB ? _monitor.sc_rgb_scale : 1.f;
    constexpr const char *names[] = {"SDR", "scRGB", "HDR10 PQ", "Display P3"};
    Logger::info("[Display] {} | format {} | color space {}{}", names[static_cast<int>(_output)],
                 int(_swapchainImageFormat), int(vkbSwapchain.color_space),
                 display.requested == Output::Auto ? " (auto)" :
                 _output == display.requested ? "" : " (requested output unavailable)");

    _swapchainExtent = vkbSwapchain.extent;
    //store swapchain and its related images
    _swapchain = vkbSwapchain.swapchain;
    update_hdr_metadata();
    _swapchainImages = vkbSwapchain.get_images().value();
    _swapchainImageViews = vkbSwapchain.get_image_views().value();
    _swapchainImageLayouts.assign(_swapchainImages.size(), VK_IMAGE_LAYOUT_UNDEFINED);
    _presentSemaphores.assign(_swapchainImages.size(), VK_NULL_HANDLE);
    const VkSemaphoreCreateInfo semaphoreInfo = vkinit::semaphore_create_info();
    for (VkSemaphore &semaphore : _presentSemaphores)
    {
        VK_CHECK(vkCreateSemaphore(_deviceManager->device(), &semaphoreInfo, nullptr, &semaphore));
    }
}

void SwapchainManager::update_hdr_metadata()
{
    if ((_output != Output::HDR10 && _sc_rgb_scale == 1.f) || !_swapchain) return;
    const VkDevice device = _deviceManager->device();
    auto set = reinterpret_cast<PFN_vkSetHdrMetadataEXT>(vkGetDeviceProcAddr(device, "vkSetHdrMetadataEXT"));
    if (!set) return;
    const bool linear = _output == Output::ScRGB;
    const float peak = peak_nits() * _sc_rgb_scale;
    const VkHdrMetadataEXT metadata{
        .sType = VK_STRUCTURE_TYPE_HDR_METADATA_EXT,
        .displayPrimaryRed = linear ? VkXYColorEXT{0.64f, 0.33f} : VkXYColorEXT{0.708f, 0.292f},
        .displayPrimaryGreen = linear ? VkXYColorEXT{0.30f, 0.60f} : VkXYColorEXT{0.170f, 0.797f},
        .displayPrimaryBlue = linear ? VkXYColorEXT{0.15f, 0.06f} : VkXYColorEXT{0.131f, 0.046f},
        .whitePoint = {0.3127f, 0.3290f},
        .maxLuminance = peak,
        .maxContentLightLevel = peak,
    };
    set(device, 1, &_swapchain, &metadata);
}

void SwapchainManager::destroy_swapchain()
{
    for (VkSemaphore semaphore : _presentSemaphores)
    {
        vkDestroySemaphore(_deviceManager->device(), semaphore, nullptr);
    }
    // Destroy image views before the swapchain for stricter driver orderliness.
    // (Most drivers tolerate either order, but views reference swapchain images.)
    for (auto view : _swapchainImageViews)
    {
        vkDestroyImageView(_deviceManager->device(), view, nullptr);
    }
    vkDestroySwapchainKHR(_deviceManager->device(), _swapchain, nullptr);
    _swapchain = VK_NULL_HANDLE;
    _presentSemaphores.clear();
    _swapchainImageViews.clear();
}

void SwapchainManager::resize_swapchain(struct SDL_Window *window)
{
    int w, h;
    // HiDPI-aware drawable size for correct pixel dimensions
    SDL_Vulkan_GetDrawableSize(window, &w, &h);
    if (w <= 0 || h <= 0)
    {
        // Window may be minimized or in a transient resize state; keep current swapchain.
        resize_requested = true;
        return;
    }

    // OUT_OF_DATE/SUBOPTIMAL can require recreation even at the same extent.

    // Swapchain images can still be owned by present; waiting for the graphics/present queue
    // is much cheaper than blocking the whole device.
    VK_CHECK(vkQueueWaitIdle(_deviceManager->graphicsQueue()));

    poll_display();
    destroy_swapchain();

    _windowExtent.width = w;
    _windowExtent.height = h;

    create_swapchain(_windowExtent.width, _windowExtent.height);

    resize_requested = false;
}

VkImageLayout SwapchainManager::swapchain_image_layout(uint32_t index) const
{
    if (index >= _swapchainImageLayouts.size()) return VK_IMAGE_LAYOUT_UNDEFINED;
    return _swapchainImageLayouts[index];
}

void SwapchainManager::set_swapchain_image_layout(uint32_t index, VkImageLayout layout)
{
    if (index >= _swapchainImageLayouts.size()) return;
    _swapchainImageLayouts[index] = layout;
}
