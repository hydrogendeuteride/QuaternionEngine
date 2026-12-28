#include "planet_rings.h"

#include "core/assets/manager.h"
#include "core/context.h"
#include "core/descriptor/manager.h"
#include "core/device/swapchain.h"
#include "core/pipeline/manager.h"
#include "render/graph/graph.h"
#include "render/pipelines.h"
#include "scene/planet/planet_system.h"
#include "scene/vk_scene.h"

namespace
{
    constexpr const char *PIPELINE_NAME = "planet_rings";
    constexpr uint32_t RING_SEGMENTS = 256; // Matches rings.vert.
}

void PlanetRingsPass::init(EngineContext *context)
{
    _context = context;
    if (!context || !context->getAssets() || !context->getSwapchain() ||
        !context->getDescriptorLayouts() || !context->pipelines)
    {
        return;
    }

    GraphicsPipelineCreateInfo info{};
    info.vertexShaderPath = context->getAssets()->shaderPath("planet/rings.vert.spv");
    info.fragmentShaderPath = context->getAssets()->shaderPath("planet/rings.frag.spv");
    info.setLayouts = {context->getDescriptorLayouts()->gpuSceneDataLayout()};
    info.pushConstants = {{VK_SHADER_STAGE_FRAGMENT_BIT, 0, sizeof(glm::ivec2)}};
    info.configure = [context](PipelineBuilder &builder) {
        builder.set_input_topology(VK_PRIMITIVE_TOPOLOGY_TRIANGLE_STRIP);
        builder.set_polygon_mode(VK_POLYGON_MODE_FILL);
        builder.set_cull_mode(VK_CULL_MODE_NONE, VK_FRONT_FACE_CLOCKWISE);
        builder.set_multisampling_none();
        builder.enable_depthtest(false, VK_COMPARE_OP_GREATER_OR_EQUAL);
        builder.enable_blending_premultiplied();
        builder.set_color_write_mask(VK_COLOR_COMPONENT_R_BIT | VK_COLOR_COMPONENT_G_BIT | VK_COLOR_COMPONENT_B_BIT);
        builder.set_color_attachment_format(context->getSwapchain()->drawImage().imageFormat);
        builder.set_depth_format(context->getSwapchain()->depthImage().imageFormat);
    };
    context->pipelines->createGraphicsPipeline(PIPELINE_NAME, info);
}

int PlanetRingsPass::atmosphere_ring_slot() const
{
    if (!_context || !_context->scene || !_context->enableAtmosphere || !_context->getSceneData().lightCounts.w)
    {
        return -1;
    }
    auto *planets = _context->scene->get_planet_system();
    const auto *body = planets ? planets->find_body_by_name(_context->atmosphere.bodyName) : nullptr;
    return (body && body->in_view()) ? body->ring_slot : -1;
}

void PlanetRingsPass::register_graph(RenderGraph *graph, RGImageHandle hdr, RGImageHandle depth,
                                     int atmosphere_slot, bool behind_atmosphere)
{
    if (!graph || !hdr.valid() || !depth.valid() || !_context || !_context->scene ||
        _context->getSceneData().lightCounts.w == 0u)
    {
        return;
    }

    graph->add_pass(
        behind_atmosphere ? "PlanetRings.BehindAtmosphere" : getName(), RGPassType::Graphics,
        [hdr, depth](RGPassBuilder &builder, EngineContext *) {
            builder.write_color(hdr);
            builder.write_depth(depth);
        },
        [this, atmosphere_slot, behind_atmosphere](VkCommandBuffer cmd, const RGPassResources &, EngineContext *context) {
            draw_rings(cmd, *context, atmosphere_slot, behind_atmosphere);
        });
}

void PlanetRingsPass::draw_rings(VkCommandBuffer cmd, EngineContext &context,
                                 int atmosphere_slot, bool behind_atmosphere)
{
    VkPipeline pipeline = VK_NULL_HANDLE;
    VkPipelineLayout layout = VK_NULL_HANDLE;
    if (!context.pipelines || !context.pipelines->getGraphics(PIPELINE_NAME, pipeline, layout))
    {
        return;
    }

    const VkDescriptorSet scene_set = context.getOrCreateSceneDataDescriptor();
    const VkExtent2D extent = context.getDrawExtent();
    if (scene_set == VK_NULL_HANDLE || extent.width == 0 || extent.height == 0)
    {
        return;
    }

    const VkViewport viewport{0.0f, 0.0f, float(extent.width), float(extent.height), 0.0f, 1.0f};
    const VkRect2D scissor{{0, 0}, extent};
    vkCmdSetViewport(cmd, 0, 1, &viewport);
    vkCmdSetScissor(cmd, 0, 1, &scissor);
    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, pipeline);
    vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, layout, 0, 1, &scene_set, 0, nullptr);
    const glm::ivec2 layer{atmosphere_slot, behind_atmosphere ? 1 : 0};
    vkCmdPushConstants(cmd, layout, VK_SHADER_STAGE_FRAGMENT_BIT, 0, sizeof(layer), &layer);
    vkCmdDraw(cmd, 2u * (RING_SEGMENTS + 1u), context.getSceneData().lightCounts.w, 0, 0);
}
