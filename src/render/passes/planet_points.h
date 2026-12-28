#pragma once

#include "render/graph/types.h"
#include "render/renderpass.h"

class RenderGraph;

class PlanetPointsPass : public IRenderPass
{
public:
    void init(EngineContext *context) override;
    void cleanup() override { _context = nullptr; }
    void execute(VkCommandBuffer) override {}
    const char *getName() const override { return "PlanetPoints"; }

    void register_graph(RenderGraph *graph, RGImageHandle hdr, RGImageHandle depth);

private:
    void draw_points(VkCommandBuffer cmd, EngineContext &context);

    EngineContext *_context = nullptr;
};
