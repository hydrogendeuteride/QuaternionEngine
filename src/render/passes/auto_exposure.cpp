#include "auto_exposure.h"

#include "tonemap.h"

#include <core/context.h>
#include <core/frame/resources.h>
#include <core/assets/manager.h>
#include <core/device/device.h>
#include <core/device/resource.h>
#include <core/pipeline/manager.h>
#include <core/pipeline/sampler.h>

#include <render/graph/graph.h>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <numeric>
#include <utility>

namespace
{
    // Match the tile size and histogram layout in post/auto_exposure.comp.
    constexpr uint32_t TILE_SIZE = 32;
    constexpr uint32_t BIN_COUNT = 64;
    constexpr double MIN_EV = -16.0;
    constexpr double BIN_EV = 0.5;
    constexpr uint32_t MIN_LIT_PIXELS = 64;

    struct ExposureHistogram
    {
        std::array<uint32_t, BIN_COUNT> bins;
        uint32_t lit_pixels;
        uint32_t day_weight;
    };
    static_assert(sizeof(ExposureHistogram) == (BIN_COUNT + 2) * sizeof(uint32_t));
    constexpr VkDeviceSize k_readback_size = sizeof(ExposureHistogram);

    float surface_luminance(const ExposureHistogram &histogram, float &day_fraction)
    {
        if (histogram.lit_pixels < MIN_LIT_PIXELS) return 0.0f;
        const uint64_t total = std::accumulate(histogram.bins.begin(), histogram.bins.end(), uint64_t{0});
        if (total == 0) return 0.0f;
        day_fraction = static_cast<float>(histogram.day_weight) / static_cast<float>(total);

        // Favor lit surfaces while trimming deep shadows and isolated highlights.
        const double low = 0.55 * total;
        const double high = 0.90 * total;
        double sum = 0.0;
        double cumulative = 0.0;
        for (uint32_t i = 0; i < BIN_COUNT; ++i)
        {
            const double next = cumulative + histogram.bins[i];
            const double weight = std::max(0.0, std::min(next, high) - std::max(cumulative, low));
            sum += weight * (MIN_EV + (i + 0.5) * BIN_EV);
            cumulative = next;
        }
        return static_cast<float>(std::exp2(sum / (high - low)));
    }

    static bool finite_positive(float v)
    {
        return std::isfinite(v) && v > 0.0f;
    }

    static float lerp(float a, float b, float t)
    {
        return a + (b - a) * t;
    }

    static float exp_smooth_alpha(float speed, float dt)
    {
        if (!std::isfinite(speed) || speed <= 0.0f) return 1.0f;
        if (!std::isfinite(dt) || dt <= 0.0f) return 0.0f;
        return 1.0f - std::exp(-speed * dt);
    }

} // namespace

void AutoExposurePass::init(EngineContext *context)
{
    _context = context;
    if (!_context || !_context->pipelines || !_context->getAssets() || !_context->getResources() || !_context->
        getDevice())
    {
        return;
    }

    ComputePipelineCreateInfo createInfo{};
    createInfo.shaderPath = _context->getAssets()->shaderPath("post/auto_exposure.comp.spv");
    createInfo.descriptorTypes = {VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER,
                                  VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER,
                                  VK_DESCRIPTOR_TYPE_STORAGE_BUFFER,
                                  VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER};
    createInfo.pushConstantSize = sizeof(glm::vec4);
    _context->pipelines->createComputePipeline("auto_exposure", createInfo);
    _context->pipelines->createComputeInstance("auto_exposure", "auto_exposure");

    // Allocate per-frame-slot readback buffers (host-visible).
    for (ReadbackSlot &slot : _readback_slots)
    {
        slot.histogram = _context->getResources()->create_buffer(
            k_readback_size,
            VK_BUFFER_USAGE_STORAGE_BUFFER_BIT | VK_BUFFER_USAGE_TRANSFER_DST_BIT,
            VMA_MEMORY_USAGE_CPU_TO_GPU);
    }
}

void AutoExposurePass::cleanup()
{
    if (_context && _context->pipelines)
    {
        _context->pipelines->destroyComputeInstance("auto_exposure");
        _context->pipelines->destroyComputePipeline("auto_exposure");
    }

    if (_context && _context->getResources())
    {
        for (ReadbackSlot &slot : _readback_slots)
        {
            if (slot.histogram.buffer != VK_NULL_HANDLE)
            {
                _context->getResources()->destroy_buffer(slot.histogram);
            }
            slot = {};
        }
    }

    _context = nullptr;
}

void AutoExposurePass::execute(VkCommandBuffer)
{
    // Executed via render graph.
}

void AutoExposurePass::set_enabled(bool enabled, float current_exposure)
{
    _enabled = enabled;
    _metering_surface = false;
    for (ReadbackSlot &slot : _readback_slots) slot.pending = false;
    if (_enabled)
    {
        if (std::isfinite(current_exposure) && current_exposure > 0.0f)
        {
            _exposure = current_exposure;
            _target_exposure = current_exposure;
            _have_exposure = true;
        }
        else
        {
            _have_exposure = false;
        }
    }
}

void AutoExposurePass::begin_frame(uint32_t frame_slot, float dt_sec, TonemapPass &tonemap)
{
    if (!_enabled || !_context || !_context->getDevice()) return;
    _metering_surface = false;

    float min_e = _min_exposure;
    float max_e = _max_exposure;
    if (!finite_positive(min_e)) min_e = 0.0001f;
    if (!finite_positive(max_e)) max_e = min_e;
    if (max_e < min_e) std::swap(max_e, min_e);
    if (_have_exposure && _exposure > max_e)
    {
        _exposure = max_e;
        tonemap.setExposure(_exposure);
    }
    _target_exposure = _exposure;

    ReadbackSlot &slot = _readback_slots[frame_slot % k_frame_overlap];
    if (!std::exchange(slot.pending, false)) return;
    const AllocatedBuffer &buf = slot.histogram;
    if (buf.buffer == VK_NULL_HANDLE || buf.allocation == VK_NULL_HANDLE || buf.info.pMappedData == nullptr)
    {
        return;
    }

    dt_sec = std::clamp(dt_sec, 0.0f, 0.1f);

    // Ensure GPU writes are visible on the CPU.
    if (vmaInvalidateAllocation(_context->getDevice()->allocator(), buf.allocation, 0, k_readback_size) != VK_SUCCESS)
        return;

    ExposureHistogram histogram{};
    std::memcpy(&histogram, buf.info.pMappedData, sizeof(histogram));
    float day_fraction = 0.0f;
    const float lum = surface_luminance(histogram, day_fraction);
    if (!finite_positive(lum)) return;

    _metering_surface = true;
    _last_luminance = lum;

    float key = _key_value;
    if (!std::isfinite(key) || key <= 0.0f) key = 0.18f;

    float comp = _compensation;
    if (!std::isfinite(comp) || comp < 0.0f) comp = 0.0f;

    // Recover 80% of the missing stops on sun-facing planets, 50% in shadow.
    const float gain = key / lum;
    const float adapted = gain > 1.0f ? std::pow(gain, lerp(0.5f, 0.8f, day_fraction)) : gain;
    const float target = std::clamp(adapted * comp, min_e, max_e);
    _target_exposure = target;

    if (!_have_exposure || !finite_positive(_exposure))
    {
        _exposure = target;
        _have_exposure = true;
    }
    else
    {
        const float speed = (target > _exposure) ? _speed_up : _speed_down;
        const float alpha = exp_smooth_alpha(speed, dt_sec);
        _exposure = std::exp2(lerp(std::log2(_exposure), std::log2(target), alpha));
    }

    tonemap.setExposure(_exposure);
}

void AutoExposurePass::register_graph(RenderGraph *graph, RGImageHandle hdrInput, RGImageHandle surfacePosition,
                                      RGImageHandle surfaceNormal)
{
    if (!_enabled || !_context || !graph || !hdrInput.valid() || !surfacePosition.valid() || !surfaceNormal.valid()) return;

    const uint32_t slot = _context->frameIndex % k_frame_overlap;
    const VkBuffer out_buf = _readback_slots[slot].histogram.buffer;
    if (out_buf == VK_NULL_HANDLE) return;

    const std::string buf_name = "auto_exposure.readback." + std::to_string(slot);

    graph->add_pass(
        "AutoExposureClear",
        RGPassType::Transfer,
        [out_buf, buf_name](RGPassBuilder &builder, EngineContext *) {
            builder.write_buffer(out_buf, RGBufferUsage::TransferDst, k_readback_size, buf_name.c_str());
        },
        [out_buf](VkCommandBuffer cmd, const RGPassResources &, EngineContext *) {
            vkCmdFillBuffer(cmd, out_buf, 0, k_readback_size, 0u);
        });

    graph->add_pass(
        "AutoExposure",
        RGPassType::Compute,
        [hdrInput, surfacePosition, surfaceNormal, out_buf, buf_name](RGPassBuilder &builder, EngineContext *) {
            builder.read(hdrInput, RGImageUsage::SampledCompute);
            builder.read(surfacePosition, RGImageUsage::SampledCompute);
            builder.read(surfaceNormal, RGImageUsage::SampledCompute);
            builder.write_buffer(out_buf, RGBufferUsage::StorageReadWrite, k_readback_size, buf_name.c_str());
        },
        [this, hdrInput, surfacePosition, surfaceNormal, slot](VkCommandBuffer cmd, const RGPassResources &res, EngineContext *ctx) {
            dispatch_measure(cmd, ctx, res, hdrInput, surfacePosition, surfaceNormal, slot);
        });
}

void AutoExposurePass::dispatch_measure(VkCommandBuffer cmd,
                                        EngineContext *ctx,
                                        const RGPassResources &res,
                                        RGImageHandle hdrInput,
                                        RGImageHandle surfacePosition,
                                        RGImageHandle surfaceNormal,
                                        uint32_t frame_slot)
{
    EngineContext *ctxLocal = ctx ? ctx : _context;
    if (!ctxLocal || !ctxLocal->pipelines || !ctxLocal->getSamplers()) return;

    VkImageView hdrView = res.image_view(hdrInput);
    VkImageView positionView = res.image_view(surfacePosition);
    VkImageView normalView = res.image_view(surfaceNormal);
    if (!hdrView || !positionView || !normalView) return;

    ReadbackSlot &slot = _readback_slots[frame_slot];
    const VkBuffer out_buf = slot.histogram.buffer;
    const VkExtent2D extent = ctxLocal->getDrawExtent();
    if (out_buf == VK_NULL_HANDLE || extent.width == 0 || extent.height == 0) return;

    const VkSampler nearest = ctxLocal->getSamplers()->defaultNearest();
    if (!ctxLocal->pipelines->setComputeInstanceSampledImage("auto_exposure", 0, hdrView, nearest) ||
        !ctxLocal->pipelines->setComputeInstanceSampledImage("auto_exposure", 1, positionView, nearest) ||
        !ctxLocal->pipelines->setComputeInstanceSampledImage("auto_exposure", 3, normalView, nearest) ||
        !ctxLocal->pipelines->setComputeInstanceBuffer("auto_exposure", 2, out_buf, k_readback_size,
                                                       VK_DESCRIPTOR_TYPE_STORAGE_BUFFER, 0)) return;

    const glm::vec4 sun = -ctxLocal->getSceneData().sunlightDirection;
    ComputeDispatchInfo di{};
    di.pushConstants = &sun;
    di.pushConstantSize = sizeof(sun);
    di.groupCountX = (extent.width + TILE_SIZE - 1) / TILE_SIZE;
    di.groupCountY = (extent.height + TILE_SIZE - 1) / TILE_SIZE;
    di.groupCountZ = 1;
    ctxLocal->pipelines->dispatchComputeInstance(cmd, "auto_exposure", di);

    VkBufferMemoryBarrier2 to_host{.sType = VK_STRUCTURE_TYPE_BUFFER_MEMORY_BARRIER_2};
    to_host.srcStageMask = VK_PIPELINE_STAGE_2_TRANSFER_BIT | VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT;
    to_host.srcAccessMask = VK_ACCESS_2_TRANSFER_WRITE_BIT | VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT;
    to_host.dstStageMask = VK_PIPELINE_STAGE_2_HOST_BIT;
    to_host.dstAccessMask = VK_ACCESS_2_HOST_READ_BIT;
    to_host.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    to_host.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
    to_host.buffer = out_buf;
    to_host.size = k_readback_size;
    VkDependencyInfo dependency{.sType = VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
    dependency.bufferMemoryBarrierCount = 1;
    dependency.pBufferMemoryBarriers = &to_host;
    vkCmdPipelineBarrier2(cmd, &dependency);
    slot.pending = true;
}
