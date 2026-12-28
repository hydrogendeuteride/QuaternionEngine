#pragma once

#include "render/renderpass.h"
#include "render/graph/types.h"

class RenderGraph;

class SunDiskPass : public IRenderPass
{
public:
    void init(EngineContext *context) override;
    void cleanup() override;
    void execute(VkCommandBuffer cmd) override;

    const char *getName() const override { return "SunDisk"; }

    void register_graph(RenderGraph *graph, RGImageHandle hdrTarget, RGImageHandle depth, float exposure);

private:
    void draw_sun_disk(VkCommandBuffer cmd, EngineContext &context, float exposure);

    EngineContext *_context = nullptr;
};

