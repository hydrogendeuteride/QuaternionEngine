#include "geometry.h"
#include "core/assets/manager.h"
#include "core/assets/texture_cache.h"
#include "core/context.h"
#include "core/descriptor/manager.h"
#include "core/device/device.h"
#include "core/device/swapchain.h"
#include "core/frame/resources.h"
#include "core/pipeline/manager.h"
#include "core/pipeline/sampler.h"
#include "render/pipelines.h"
#include "scene/vk_scene.h"

namespace
{
    struct DeckPush
    {
        glm::vec4 center_radius;
        glm::vec4 rotation;
        float polar_scale;
        float opacity;
        int face;
        uint32_t object_id;
    };
    constexpr auto deck_stages = VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT;
}

void GeometryPass::init_cloud_decks()
{
    auto *swapchain = _context->getSwapchain();
    auto *layouts = _context->getDescriptorLayouts();
    GraphicsPipelineCreateInfo info{};
    info.vertexShaderPath = _context->getAssets()->shaderPath("planet/cloud_deck.vert.spv");
    info.fragmentShaderPath = _context->getAssets()->shaderPath("planet/cloud_deck.frag.spv");
    info.setLayouts = {layouts->gpuSceneDataLayout(), layouts->singleImageLayout()};
    info.pushConstants = {{deck_stages, 0, sizeof(DeckPush)}};
    info.configure = [swapchain](PipelineBuilder &b) {
        b.set_input_topology(VK_PRIMITIVE_TOPOLOGY_TRIANGLE_STRIP);
        b.set_polygon_mode(VK_POLYGON_MODE_FILL);
        b.set_cull_mode(VK_CULL_MODE_NONE, VK_FRONT_FACE_CLOCKWISE);
        b.set_multisampling_none();
        b.enable_depthtest(true, VK_COMPARE_OP_GREATER_OR_EQUAL);
        b.disable_blending();
        std::array formats{swapchain->gBufferPosition().imageFormat, swapchain->gBufferNormal().imageFormat,
                                 swapchain->gBufferAlbedo().imageFormat, swapchain->idBuffer().imageFormat,
                                 swapchain->gBufferExtra().imageFormat};
        b.set_color_attachment_formats(formats);
        b.set_depth_format(swapchain->depthImage().imageFormat);
    };
    _context->pipelines->createGraphicsPipeline("planet.cloud_deck", info);
}

void GeometryPass::draw_cloud_decks(VkCommandBuffer cmd, EngineContext &ctx, VkDescriptorSet scene_set) const
{
    const auto &decks = ctx.getMainDrawContext().CloudDecks;
    VkPipeline pipeline{};
    VkPipelineLayout layout{};
    if (decks.empty() || !ctx.textures || !ctx.pipelines->getGraphics("planet.cloud_deck", pipeline, layout))
        return;

    const VkExtent2D extent = ctx.getDrawExtent();
    const VkViewport viewport{0.0f, 0.0f, float(extent.width), float(extent.height), 0.0f, 1.0f};
    const VkRect2D scissor{{0, 0}, extent};
    vkCmdSetViewport(cmd, 0, 1, &viewport);
    vkCmdSetScissor(cmd, 0, 1, &scissor);
    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, pipeline);
    vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, layout, 0, 1, &scene_set, 0, nullptr);
    const VkDevice device = ctx.getDevice()->device();
    for (const auto &deck : decks)
    {
        const auto &q = deck.rotation;
        DeckPush push{deck.center_radius, {q.x, q.y, q.z, q.w}, deck.polar_scale, deck.opacity, 0, deck.object_id};
        for (uint32_t handle : deck.faces)
        {
            VkImageView face = ctx.textures->imageView(handle);
            if (!face) face = ctx.getAssets()->fallbackWhiteView();
            const VkDescriptorSet set = ctx.currentFrame->_frameDescriptors.allocate(
                    device, ctx.getDescriptorLayouts()->singleImageLayout());
            DescriptorWriter writer;
            writer.write_image(0, face, ctx.getSamplers()->linearClampEdge(), VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
                               VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER);
            writer.update_set(device, set);
            vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, layout, 1, 1, &set, 0, nullptr);
            vkCmdPushConstants(cmd, layout, deck_stages, 0, sizeof(push), &push);
            vkCmdDraw(cmd, 2 * (64 + 1), 64, 0, 0);
            ++push.face;
        }
    }
}
