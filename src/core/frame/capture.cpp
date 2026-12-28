#include "capture.h"

#include "core/context.h"
#include "core/device/device.h"
#include "core/device/resource.h"
#include "core/device/swapchain.h"
#include "core/frame/resources.h"
#include "render/graph/graph.h"

void register_frame_capture(RenderGraph &graph, RGImageHandle color, RGImageHandle overlay, EngineContext &ctx,
                            std::shared_ptr<FrameCapture> capture)
{
    const auto *swap = ctx.getSwapchain();
    try
    {
        if (capture->on_frame) capture->on_frame();
    }
    catch (const std::exception &e)
    {
        capture->error = e.what();
        capture->complete = true;
        return;
    }
    const auto extent = swap->swapchainExtent();
    // A transient SDR target keeps control captures independent of swapchain
    // transfer support, bit depth and the monitor color space.
    RGImageDesc output{};
    output.name = "capture.sdr";
    output.format = SwapchainManager::sdr_format;
    output.extent = extent;
    output.usage = VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT;
    const auto image = graph.create_image(output);
    graph.add_letterbox(color, image, capture->include_ui ? overlay : RGImageHandle{}, true);

    auto *resources = ctx.getResources();
    const size_t bytes = size_t(extent.width) * extent.height * 4;
    const auto buffer = resources->create_buffer(bytes, VK_BUFFER_USAGE_TRANSFER_DST_BIT, VMA_MEMORY_USAGE_GPU_TO_CPU);
    capture->width = extent.width;
    capture->height = extent.height;
    capture->frame = ctx.frameIndex;
    capture->format = "bgra8";
    capture->error = "Frame capture pass did not execute";

    RGImportedBufferDesc desc{};
    desc.name = "capture.readback";
    desc.buffer = buffer.buffer;
    desc.size = bytes;
    const auto target = graph.import_buffer(desc);
    graph.add_pass("FrameCapture", RGPassType::Transfer,
        [image, target](RGPassBuilder &b, EngineContext *) {
            b.read(image, RGImageUsage::TransferSrc);
            b.write_buffer(target, RGBufferUsage::TransferDst);
        },
        [image, target, extent, capture](VkCommandBuffer cmd, const RGPassResources &res, EngineContext *) {
            VkBufferImageCopy region{};
            region.imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
            region.imageExtent = {extent.width, extent.height, 1};
            vkCmdCopyImageToBuffer(cmd, res.image(image), VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
                                   res.buffer(target), 1, &region);
            capture->error.clear();
        });
    // Frame resources are flushed after this submission's fence signals.
    const auto allocator = ctx.getDevice()->allocator();
    ctx.currentFrame->_deletionQueue.push_function([capture, resources, allocator, buffer, bytes]() {
        if (capture->error.empty())
        {
            const auto *data = static_cast<const uint8_t *>(buffer.info.pMappedData);
            if (data && vmaInvalidateAllocation(allocator, buffer.allocation, 0, bytes) == VK_SUCCESS)
                capture->pixels.assign(data, data + bytes);
            else
                capture->error = "Could not read the captured frame";
        }
        resources->destroy_buffer(buffer);
        capture->complete = true;
    });
}
