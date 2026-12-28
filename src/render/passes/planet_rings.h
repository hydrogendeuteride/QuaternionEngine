#pragma once

#include "render/graph/types.h"
#include "render/renderpass.h"

class RenderGraph;

class PlanetRingsPass : public IRenderPass
{
public:
    void init(EngineContext *context) override;
    void cleanup() override { _context = nullptr; }
    void execute(VkCommandBuffer) override {}
    const char *getName() const override { return "PlanetRings"; }

    int atmosphere_ring_slot() const;
    void register_graph(RenderGraph *graph, RGImageHandle hdr, RGImageHandle depth,
                        int atmosphere_slot, bool behind_atmosphere);

private:
    void draw_rings(VkCommandBuffer cmd, EngineContext &context, int atmosphere_slot, bool behind_atmosphere);

    EngineContext *_context = nullptr;
};
