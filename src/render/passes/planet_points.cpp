#include "planet_points.h"

#include "core/assets/manager.h"
#include "core/context.h"
#include "core/device/swapchain.h"
#include "core/pipeline/manager.h"
#include "render/graph/graph.h"
#include "render/pipelines.h"
#include "scene/vk_scene.h"

namespace
{
    constexpr const char *PIPELINE_NAME = "planet_points";

    struct PointPush
    {
        glm::vec4 center_depth;
        glm::vec4 color;
        glm::vec2 half_size_ndc;
    };
}

void PlanetPointsPass::init(EngineContext *context)
{
    _context = context;
    if (!context || !context->getAssets() || !context->getSwapchain() || !context->pipelines)
    {
        return;
    }

    GraphicsPipelineCreateInfo info{};
    info.vertexShaderPath = context->getAssets()->shaderPath("planet/points.vert.spv");
    info.fragmentShaderPath = context->getAssets()->shaderPath("planet/points.frag.spv");
    info.pushConstants = {{VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT, 0, sizeof(PointPush)}};
    info.configure = [context](PipelineBuilder &builder) {
        builder.set_input_topology(VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST);
        builder.set_polygon_mode(VK_POLYGON_MODE_FILL);
        builder.set_cull_mode(VK_CULL_MODE_NONE, VK_FRONT_FACE_CLOCKWISE);
        builder.set_multisampling_none();
        builder.enable_depthtest(false, VK_COMPARE_OP_GREATER_OR_EQUAL);
        builder.enable_blending_additive();
        builder.set_color_attachment_format(context->getSwapchain()->drawImage().imageFormat);
        builder.set_depth_format(context->getSwapchain()->depthImage().imageFormat);
    };
    context->pipelines->createGraphicsPipeline(PIPELINE_NAME, info);
}

void PlanetPointsPass::register_graph(RenderGraph *graph, RGImageHandle hdr, RGImageHandle depth)
{
    if (!graph || !hdr.valid() || !depth.valid() || !_context ||
        _context->getMainDrawContext().PlanetPoints.empty())
    {
        return;
    }

    graph->add_pass(
        "PlanetPoints", RGPassType::Graphics,
        [hdr, depth](RGPassBuilder &builder, EngineContext *) {
            builder.write_color(hdr);
            builder.write_depth(depth);
        },
        [this](VkCommandBuffer cmd, const RGPassResources &, EngineContext *context) {
            draw_points(cmd, *context);
        });
}

void PlanetPointsPass::draw_points(VkCommandBuffer cmd, EngineContext &context)
{
    VkPipeline pipeline = VK_NULL_HANDLE;
    VkPipelineLayout layout = VK_NULL_HANDLE;
    if (!context.pipelines || !context.pipelines->getGraphics(PIPELINE_NAME, pipeline, layout))
    {
        return;
    }

    const VkExtent2D extent = context.getDrawExtent();
    if (extent.width == 0 || extent.height == 0)
    {
        return;
    }
    const VkViewport viewport{0.0f, 0.0f, float(extent.width), float(extent.height), 0.0f, 1.0f};
    const VkRect2D scissor{{0, 0}, extent};
    vkCmdSetViewport(cmd, 0, 1, &viewport);
    vkCmdSetScissor(cmd, 0, 1, &scissor);
    vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, pipeline);

    PointPush push{};
    push.half_size_ndc = glm::vec2(4.0f / extent.width, 4.0f / extent.height);
    for (const PlanetPoint &point : context.getMainDrawContext().PlanetPoints)
    {
        push.center_depth = glm::vec4(point.ndc, 1.0f);
        push.color = glm::vec4(point.color, 1.0f);
        vkCmdPushConstants(cmd, layout, VK_SHADER_STAGE_VERTEX_BIT | VK_SHADER_STAGE_FRAGMENT_BIT,
                           0, sizeof(push), &push);
        vkCmdDraw(cmd, 6, 1, 0, 0);
    }
}
