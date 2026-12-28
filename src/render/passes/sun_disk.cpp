#include "sun_disk.h"

#include "core/assets/manager.h"
#include "core/context.h"
#include "core/descriptor/manager.h"
#include "core/device/swapchain.h"
#include "core/pipeline/manager.h"

#include "render/graph/graph.h"
#include "render/pipelines.h"

#include <algorithm>

namespace
{
    struct alignas(16) SunDiskPush
    {
        glm::vec4 params0; // Disk intensity, halo intensity, starburst intensity, halo radius.
        glm::vec4 params1; // Starburst radius, spike count, spike sharpness, anamorphic streak.
        uint32_t diskOnly = 0;
        float exposure = 1.0f;
    };
} // namespace

void SunDiskPass::init(EngineContext *context)
{
    _context = context;
    if (!_context || !_context->getDescriptorLayouts() || !_context->pipelines ||
        !_context->getSwapchain() || !_context->getAssets())
    {
        return;
    }

    GraphicsPipelineCreateInfo info{};
    info.vertexShaderPath = _context->getAssets()->shaderPath("common/fullscreen.vert.spv");
    info.fragmentShaderPath = _context->getAssets()->shaderPath("background/sun_disk.frag.spv");
    info.setLayouts = {_context->getDescriptorLayouts()->gpuSceneDataLayout()};

    VkPushConstantRange pcr{};
    pcr.stageFlags = VK_SHADER_STAGE_FRAGMENT_BIT;
    pcr.size = sizeof(SunDiskPush);
    info.pushConstants = {pcr};

    for (const bool body : {false, true})
    {
        info.configure = [this, body](PipelineBuilder &b)
        {
            b.set_input_topology(VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST);
            b.set_polygon_mode(VK_POLYGON_MODE_FILL);
            b.set_cull_mode(VK_CULL_MODE_NONE, VK_FRONT_FACE_CLOCKWISE);
            b.set_multisampling_none();
            b.enable_depthtest(body, VK_COMPARE_OP_GREATER_OR_EQUAL);
            if (body)
            {
                b.enable_blending_alphablend();
            }
            else
            {
                b.enable_blending_additive();
            }
            b.set_color_attachment_format(_context->getSwapchain()->drawImage().imageFormat);
            b.set_depth_format(_context->getSwapchain()->depthImage().imageFormat);
        };
        _context->pipelines->createGraphicsPipeline(body ? "sun_disk.body" : "sun_disk", info);
    }
}

void SunDiskPass::cleanup()
{
    _context = nullptr;
}

void SunDiskPass::execute(VkCommandBuffer)
{
    // Executed via render graph.
}

void SunDiskPass::register_graph(RenderGraph *graph, RGImageHandle hdrTarget, RGImageHandle depth, float exposure)
{
    if (!graph || !hdrTarget.valid() || !depth.valid() || !_context)
    {
        return;
    }

    const AtmosphereSettings &s = _context->atmosphere;
    if (s.sunDiskIntensity <= 0.0f && s.sunHaloIntensity <= 0.0f && s.sunStarburstIntensity <= 0.0f)
    {
        return;
    }

    graph->add_pass(
        "SunDisk",
        RGPassType::Graphics,
        [hdrTarget, depth](RGPassBuilder &builder, EngineContext *)
        {
            builder.write_color(hdrTarget);
            builder.write_depth(depth);
        },
        [this, exposure](VkCommandBuffer cmd, const RGPassResources &, EngineContext *ctx)
        {
            if (ctx)
            {
                draw_sun_disk(cmd, *ctx, exposure);
            }
        });
}

void SunDiskPass::draw_sun_disk(VkCommandBuffer cmd, EngineContext &context, float exposure)
{
    const VkDescriptorSet scene_set = context.getOrCreateSceneDataDescriptor();
    if (scene_set == VK_NULL_HANDLE || !context.pipelines)
    {
        return;
    }

    const VkExtent2D extent = context.getDrawExtent();
    const VkViewport viewport{0.f, 0.f, float(extent.width), float(extent.height), 0.f, 1.f};
    const VkRect2D scissor{{0, 0}, extent};
    vkCmdSetViewport(cmd, 0, 1, &viewport);
    vkCmdSetScissor(cmd, 0, 1, &scissor);

    const AtmosphereSettings &s = context.atmosphere;
    SunDiskPush pc{};
    pc.params0 = glm::vec4(s.sunDiskIntensity, s.sunHaloIntensity, s.sunStarburstIntensity, s.sunHaloRadiusDeg);
    pc.params1 = glm::vec4(s.sunStarburstRadiusDeg, std::clamp(s.sunStarburstSpikes, 2, 64),
                          s.sunStarburstSharpness, s.sunAnamorphicStreakEnabled ? 1.0f : 0.0f);
    pc.exposure = exposure;

    const auto draw = [&](const char *name) {
        VkPipeline pipeline = VK_NULL_HANDLE;
        VkPipelineLayout layout = VK_NULL_HANDLE;
        if (context.pipelines->getGraphics(name, pipeline, layout))
        {
            vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, pipeline);
            vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, layout, 0, 1, &scene_set, 0, nullptr);
            vkCmdPushConstants(cmd, layout, VK_SHADER_STAGE_FRAGMENT_BIT, 0, sizeof(pc), &pc);
            vkCmdDraw(cmd, 3, 1, 0, 0);
        }
    };

    const bool positional = context.getSceneData().sunPositionRadius.w > 0.0f;
    if (positional && s.sunDiskIntensity > 0.0f)
    {
        // The disk writes depth. Glare only tests it.
        pc.diskOnly = 1;
        draw("sun_disk.body");
        pc.diskOnly = 0;
    }
    if ((!positional && s.sunDiskIntensity > 0.0f) || s.sunHaloIntensity > 0.0f || s.sunStarburstIntensity > 0.0f)
    {
        draw("sun_disk");
    }
}
