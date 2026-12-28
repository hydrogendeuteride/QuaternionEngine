#pragma once

#include <cstdint>
#include <memory>
#include <functional>
#include <string>
#include <vector>

class RenderGraph;
class EngineContext;
struct RGImageHandle;

struct FrameCapture
{
    bool include_ui = true;
    bool complete = false;
    uint32_t width = 0;
    uint32_t height = 0;
    uint32_t frame = 0;
    std::string format;
    std::string error;
    std::function<void()> on_frame;
    std::vector<uint8_t> pixels;
};

void register_frame_capture(RenderGraph &graph, RGImageHandle color, RGImageHandle overlay, EngineContext &ctx,
                            std::shared_ptr<FrameCapture> capture);
