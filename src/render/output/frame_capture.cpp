#include "frame_capture.h"

#include <core/context.h>
#include <core/device/device.h>
#include <core/device/resource.h>
#include <core/device/swapchain.h>
#include <core/frame/resources.h>
#include <render/graph/graph.h>

#include <array>
#include <fstream>
#include <iostream>
#include <vector>

namespace render_output
{
    bool DisplayCheck::advance(Output active, FrameCapture &frame, Output &next)
    {
        constexpr std::array modes{Output::SDR, Output::ScRGB, Output::HDR10, Output::DisplayP3, Output::Auto, Output::SDR};
        std::cout << "Preview " << output_names[int(active)] << " for "
                  << output_names[int(modes[_phase])] << " request\n";
        if (frame.rgb.empty() || (_phase && frame.rgb != _reference) ||
            (modes[_phase] == Output::SDR && active != Output::SDR))
        {
            frame.error = "Display check failed: SDR capture changed or SDR mode unavailable";
            return false;
        }
        if (_phase == 0) _reference = std::move(frame.rgb);
        if (++_phase == modes.size())
        {
            std::cout << "Display check passed: identical SDR captures across preview changes\n";
            return false;
        }
        next = modes[_phase];
        return true;
    }

    void register_capture(RenderGraph &graph, RGImageHandle color, EngineContext &context,
                          const std::shared_ptr<FrameCapture> &capture)
    {
        static_assert(SwapchainManager::sdr_format == VK_FORMAT_B8G8R8A8_UNORM);
        const auto extent = context.getDrawExtent();
        const size_t pixels = size_t(extent.width) * extent.height;
        const size_t bytes = pixels * (capture->rgba16 ? 8 : 4);
        auto *resources = context.getResources();
        auto allocator = context.getDevice()->allocator();
        const auto buffer = resources->create_buffer(bytes, VK_BUFFER_USAGE_TRANSFER_DST_BIT,
                                                     VMA_MEMORY_USAGE_GPU_TO_CPU);
        const auto target = graph.import_buffer({
            .name = "output.capture",
            .buffer = buffer.buffer,
            .size = bytes,
        });

        graph.add_pass("Output.Capture", RGPassType::Transfer,
            [color, target](RGPassBuilder &builder, EngineContext *) {
                builder.read(color, RGImageUsage::TransferSrc);
                builder.write_buffer(target, RGBufferUsage::TransferDst);
            },
            [color, target, extent, capture](VkCommandBuffer cmd, const RGPassResources &res, EngineContext *) {
                const VkBufferImageCopy copy{
                    .imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1},
                    .imageExtent = {extent.width, extent.height, 1},
                };
                vkCmdCopyImageToBuffer(cmd, res.image(color), VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
                                       res.buffer(target), 1, &copy);
                const VkMemoryBarrier2 barrier{
                    .sType = VK_STRUCTURE_TYPE_MEMORY_BARRIER_2,
                    .srcStageMask = VK_PIPELINE_STAGE_2_COPY_BIT,
                    .srcAccessMask = VK_ACCESS_2_TRANSFER_WRITE_BIT,
                    .dstStageMask = VK_PIPELINE_STAGE_2_HOST_BIT,
                    .dstAccessMask = VK_ACCESS_2_HOST_READ_BIT,
                };
                const VkDependencyInfo dep{
                    .sType = VK_STRUCTURE_TYPE_DEPENDENCY_INFO,
                    .memoryBarrierCount = 1,
                    .pMemoryBarriers = &barrier,
                };
                vkCmdPipelineBarrier2(cmd, &dep);
                capture->recorded = true;
            });
        context.currentFrame->_deletionQueue.push_function(
            [capture, resources, allocator, buffer, extent, pixels, bytes] {
                const auto *data = static_cast<const uint8_t *>(buffer.info.pMappedData);
                if (!capture->recorded || !data ||
                    vmaInvalidateAllocation(allocator, buffer.allocation, 0, bytes) != VK_SUCCESS)
                    capture->error = "Could not read the rendered frame";
                else if (capture->rgba16)
                    capture->rgb.assign(data, data + bytes);
                else
                {
                    auto &rgb = capture->rgb;
                    rgb.resize(pixels * 3);
                    for (size_t i = 0; i < pixels; ++i)
                    {
                        rgb[i * 3] = data[i * 4 + 2];
                        rgb[i * 3 + 1] = data[i * 4 + 1];
                        rgb[i * 3 + 2] = data[i * 4];
                    }
                }
                if (!capture->path.empty() && capture->error.empty())
                {
                    const auto &rgb = capture->rgb;
                    std::ofstream image(capture->path, std::ios::binary);
                    image << "P6\n" << extent.width << ' ' << extent.height << "\n255\n";
                    image.write(reinterpret_cast<const char *>(rgb.data()), static_cast<std::streamsize>(rgb.size()));
                    image.close();
                    if (!image)
                        capture->error = "Could not write " + capture->path;
                }
                resources->destroy_buffer(buffer);
                capture->complete = true;
            });
    }
}
