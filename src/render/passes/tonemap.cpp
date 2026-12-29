#include "tonemap.h"
#include "post_pipeline.h"

#include <core/assets/manager.h>
#include <core/context.h>
#include <core/descriptor/manager.h>
#include <core/device/swapchain.h>
#include <core/frame/resources.h>
#include <core/pipeline/manager.h>
#include <core/pipeline/sampler.h>
#include <render/graph/graph.h>

#include <array>
#include <stdexcept>

namespace
{
    struct TonemapPush
    {
        glm::vec4 background;
        float exposure;
        int mode;
        float intensity;
        float headroom;
        float shoulder;
        float white;
        TonemapPass::Target target;
    };
    static_assert(offsetof(TonemapPush, target) == 40);

    struct BloomPush
    {
        float threshold;
        int phase;
    };

    template<class Push>
    RGImageHandle filter(RenderGraph &graph, const char *name, const char *pipeline_name,
                         RGImageHandle input, RGImageHandle extra, VkExtent2D size, VkFormat format, Push push)
    {
        RGImageDesc desc{};
        desc.name = name;
        desc.format = format;
        desc.extent = size;
        desc.usage = VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT;
        if (format == SwapchainManager::sdr_format || format == VK_FORMAT_R16G16B16A16_UNORM)
            desc.usage |= VK_IMAGE_USAGE_TRANSFER_SRC_BIT;
        const auto output = graph.create_image(desc);
        graph.add_pass(name, RGPassType::Graphics,
            [=](RGPassBuilder &builder, EngineContext *) {
                builder.read(input, RGImageUsage::SampledFragment);
                if (extra) builder.read(extra, RGImageUsage::SampledFragment);
                builder.write_color(output, true);
            },
            [=](VkCommandBuffer cmd, const RGPassResources &res, EngineContext *ctx) {
                VkPipeline pipeline;
                VkPipelineLayout layout;
                if (!ctx->pipelines->getGraphics(pipeline_name, pipeline, layout)) return;
                const auto bind = [&](RGImageHandle image) {
                    auto device = ctx->getDevice()->device();
                    auto set = ctx->currentFrame->_frameDescriptors.allocate(device,
                        ctx->getDescriptorLayouts()->singleImageLayout());
                    DescriptorWriter writer;
                    writer.write_image(0, res.image_view(image), ctx->getSamplers()->linearClampEdge(),
                        VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER);
                    writer.update_set(device, set);
                    return set;
                };
                const auto source = bind(input);
                const VkDescriptorSet sets[] = {source, extra ? bind(extra) : source};
                vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, pipeline);
                vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, layout, 0, 2, sets, 0, nullptr);
                vkCmdPushConstants(cmd, layout, VK_SHADER_STAGE_FRAGMENT_BIT, 0, sizeof(push), &push);
                const VkViewport viewport{0.f, 0.f, float(size.width), float(size.height), 0.f, 1.f};
                const VkRect2D rect{{0, 0}, size};
                vkCmdSetViewport(cmd, 0, 1, &viewport);
                vkCmdSetScissor(cmd, 0, 1, &rect);
                vkCmdDraw(cmd, 3, 1, 0, 0);
            });
        return output;
    }
}

void TonemapPass::init(EngineContext *context)
{
    _context = context;
    _inputSetLayout = context->getDescriptorLayouts()->singleImageLayout();
    const auto create = [&](const char *name, const char *shader, VkFormat format, uint32_t push_size) {
        GraphicsPipelineCreateInfo info{};
        info.vertexShaderPath = context->getAssets()->shaderPath("common/fullscreen.vert.spv");
        info.fragmentShaderPath = context->getAssets()->shaderPath(shader);
        info.setLayouts = {_inputSetLayout, _inputSetLayout};
        info.pushConstants = {{VK_SHADER_STAGE_FRAGMENT_BIT, 0, push_size}};
        info.configure = vkutil::fullscreen_config(format);
        if (!context->pipelines->createGraphicsPipeline(name, info))
            throw std::runtime_error(std::string("Could not create ") + name);
    };
    create("tonemap", "post/tonemap.frag.spv", SwapchainManager::sdr_format, sizeof(TonemapPush));
    create("tonemap.hdr", "post/tonemap.frag.spv", SwapchainManager::hdr_format, sizeof(TonemapPush));
    create("tonemap.video", "post/tonemap.frag.spv", VK_FORMAT_R16G16B16A16_UNORM, sizeof(TonemapPush));
    create("bloom", "post/bloom.frag.spv", SwapchainManager::hdr_format, sizeof(BloomPush));
}

void TonemapPass::cleanup()
{
    _deletionQueue.flush();
}

void TonemapPass::execute(VkCommandBuffer)
{
    // Executed via render graph.
}

RGImageHandle TonemapPass::register_bloom(RenderGraph *graph, RGImageHandle input)
{
    if (!_bloomEnabled || _bloomIntensity <= 0.f || !graph || !input) return {};
    std::array<RGImageHandle, 5> levels{};
    std::array<VkExtent2D, 5> sizes{};
    auto size = _context->getDrawExtent();
    int count = 0;
    while (count < int(levels.size()) && (size.width > 1 || size.height > 1))
    {
        size = {(size.width + 1) / 2, (size.height + 1) / 2};
        sizes[count] = size;
        input = filter(*graph, count ? "Bloom.Down" : "Bloom.Prefilter", "bloom", input, {}, size,
                       SwapchainManager::hdr_format, BloomPush{_bloomThreshold, count ? 1 : 0});
        levels[count++] = input;
    }
    if (!count) return {};
    for (int i = count - 2; i >= 0; --i)
        input = filter(*graph, "Bloom.Up", "bloom", input, levels[i], sizes[i],
                       SwapchainManager::hdr_format, BloomPush{0.f, 2});
    return input;
}

RGImageHandle TonemapPass::register_graph(RenderGraph *graph, RGImageHandle input, RGImageHandle bloom, Target target)
{
    if (!graph || !input) return {};
    const bool video = target == Target::VideoSDR || target == Target::VideoHDR;
    const bool hdr = target == Target::VideoHDR || (target == Target::Preview && _context->getSwapchain()->hdr());
    const auto &display = _context->getSwapchain()->display;
    const float peak = video ? display.video_peak() : _context->getSwapchain()->peak_nits();
    const float white = std::min(display.paper_white, peak);
    const auto background = hdr && _hdrBlackBackground && _context->plainBackground
        ? glm::vec4(_context->backgroundColor, _bloomThreshold) : glm::vec4(0.f);
    const TonemapPush push{background, _exposure, _mode, bloom ? _bloomIntensity : 0.f,
                           hdr ? peak / white : 0.f, display.shoulder, white, target};
    if (video)
        return filter(*graph, "Tonemap.Video", "tonemap.video", input, bloom,
                      _context->getDrawExtent(), VK_FORMAT_R16G16B16A16_UNORM, push);
    if (target == Target::Capture)
        return filter(*graph, "Tonemap.Capture", "tonemap", input, bloom,
                      _context->getDrawExtent(), SwapchainManager::sdr_format, push);
    return filter(*graph, target == Target::LinearSDR ? "Tonemap.SDR" : "Tonemap", "tonemap.hdr", input, bloom,
                  _context->getDrawExtent(), SwapchainManager::hdr_format, push);
}
