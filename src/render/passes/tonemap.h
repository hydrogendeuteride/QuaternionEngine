#pragma once

#include <core/types.h>
#include <functional>
#include <render/renderpass.h>
#include <render/graph/types.h>

class EngineContext;
class RenderGraph;
class RGPassResources;

class TonemapPass final : public IRenderPass
{
public:
    void init(EngineContext *context) override;
    void cleanup() override;
    void execute(VkCommandBuffer) override; // Not used directly; executed via render graph
    const char *getName() const override { return "Tonemap"; }

    enum class Target { Preview, Capture, VideoSDR, VideoHDR, LinearSDR };

    // Share one linear-light pyramid between the monitor and recording.
    RGImageHandle register_bloom(RenderGraph *graph, RGImageHandle input);
    RGImageHandle register_graph(RenderGraph *graph, RGImageHandle input, RGImageHandle bloom, Target target);

    // Full-range RGBA16 UNORM, before overlays and independent of the swapchain.
    bool videoHDR = false;
    std::function<void(RenderGraph &, RGImageHandle)> videoOutput;

    // Runtime parameters
    void setExposure(float e) { _exposure = e; }
    float exposure() const { return _exposure; }
    void setMode(int m) { _mode = m; }
    int mode() const { return _mode; }

    void setBloomEnabled(bool b) { _bloomEnabled = b; }
    bool bloomEnabled() const { return _bloomEnabled; }
    void setBloomThreshold(float t) { _bloomThreshold = t; }
    float bloomThreshold() const { return _bloomThreshold; }
    void setBloomIntensity(float i) { _bloomIntensity = i; }
    float bloomIntensity() const { return _bloomIntensity; }
    void setHdrBlackBackground(bool enabled) { _hdrBlackBackground = enabled; }
    bool hdrBlackBackground() const { return _hdrBlackBackground; }

private:
    EngineContext *_context = nullptr;
    VkDescriptorSetLayout _inputSetLayout = VK_NULL_HANDLE;

    float _exposure = 1.0f;
    int _mode = 1; // default to ACES

    bool _bloomEnabled = true;
    bool _hdrBlackBackground = false;
    float _bloomThreshold = 1.0f;
    float _bloomIntensity = 0.7f;

    DeletionQueue _deletionQueue;
};
