#pragma once
#include <core/types.h>
#include "VkBootstrap.h"
#include <mutex>


class DeviceManager
{
public:
    void init_vulkan(struct SDL_Window *window, bool compute_only = false, bool request_float64 = false);
    bool shaderFloat64Enabled() const { return _shaderFloat64; }

    void cleanup();

    void submit_frame(const VkSubmitInfo2 &submit, VkFence fence);
    void wait_for_submitted_frame();

    VkDevice device() const { return _device; }
    VkInstance instance() const { return _instance; }
    VkPhysicalDevice physicalDevice() const { return _chosenGPU; }
    VkSurfaceKHR surface() const { return _surface; }
    VkQueue graphicsQueue() const { return _graphicsQueue; }
    uint32_t graphicsQueueFamily() const { return _graphicsQueueFamily; }
    VkQueue backgroundComputeQueue() const { return _computeQueue; }
    uint32_t backgroundComputeFamily() const { return _computeQueueFamily; }
    VmaAllocator allocator() const { return _allocator; }
    VkDebugUtilsMessengerEXT debugMessenger() { return _debug_messenger; }

    // Ray tracing capabilities (queried at init; not necessarily enabled)
    bool supportsRayQuery() const { return _rayQuerySupported; }
    bool supportsAccelerationStructure() const { return _accelStructSupported; }

private:
    VkInstance _instance = nullptr;
    VkDebugUtilsMessengerEXT _debug_messenger = nullptr;
    VkPhysicalDevice _chosenGPU = nullptr;
    VkDevice _device = nullptr;
    VkSurfaceKHR _surface = nullptr;
    VkQueue _graphicsQueue = nullptr;
    uint32_t _graphicsQueueFamily = 0;
    VkQueue _computeQueue = VK_NULL_HANDLE;
    uint32_t _computeQueueFamily = VK_QUEUE_FAMILY_IGNORED;
    VmaAllocator _allocator = nullptr;
    std::mutex _frameMutex;
    VkFence _lastFrameFence = VK_NULL_HANDLE;

    DeletionQueue _deletionQueue;

    // Cached feature support flags
    bool _shaderFloat64{false};
    bool _rayQuerySupported{false};
    bool _accelStructSupported{false};
};
