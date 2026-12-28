#pragma once

#include "frame_capture.h"

#include <chrono>
#include <deque>

namespace render_output
{
    class Recording
    {
    public:
        explicit Recording(const char *prefix) : _prefix(prefix) {}
        ~Recording();
        Recording(const Recording &) = delete;
        Recording &operator=(const Recording &) = delete;

        void start(uint32_t width, uint32_t height, bool hdr, bool offline, const std::string &path = {});
        uint64_t frame_count() const { return uint64_t(_last_index + 1); }
        bool saved() const { return !busy() && !_failed && _last_index >= 0; }
        void stop();
        void capture(RenderGraph &graph, RGImageHandle color, EngineContext &context);
        void update();
        bool active() const { return _socket >= 0 && !_stopping; }
        bool busy() const { return _socket >= 0; }
        const std::string &status() const { return _status; }

    private:
        using Clock = std::chrono::steady_clock;
        struct Sample
        {
            int64_t index;
            std::shared_ptr<FrameCapture> frame;
        };
        std::deque<Sample> _pending;
        std::string _prefix, _path, _status;
        int _socket = -1;
        int _pid = -1;
        uint32_t _width = 0, _height = 0;
        Clock::time_point _origin;
        int64_t _last_index = -1;
        bool _offline = false;
        bool _stopping = false;
        bool _failed = false;

        void finish();
        bool send_frame(const std::vector<uint8_t> &rgb);
    };
}
