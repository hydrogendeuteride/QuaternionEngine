#pragma once

#include <core/display.h>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

class EngineContext;
class RenderGraph;
struct RGImageHandle;

namespace render_output
{
    struct FrameCapture
    {
        std::string path;
        std::string error;
        uint64_t tick = 0;
        bool recorded = false;
        bool complete = false;
        bool rgba16 = false; // Video is already transfer-encoded by the GPU.
        std::vector<uint8_t> rgb;
    };

    class DisplayCheck
    {
    public:
        // Returns the next preview to request, or finishes with the result in frame.error.
        bool advance(Output active, FrameCapture &frame, Output &next);

    private:
        std::size_t _phase = 0;
        std::vector<uint8_t> _reference;
    };

    void register_capture(RenderGraph &graph, RGImageHandle color, EngineContext &context,
                          const std::shared_ptr<FrameCapture> &capture);
}
