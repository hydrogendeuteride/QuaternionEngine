#include "recording.h"

#include <core/context.h>
#include <render/graph/graph.h>

#include <cerrno>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <iostream>

#ifdef __linux__
#include <spawn.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <unistd.h>
#endif

namespace render_output
{
    Recording::~Recording()
    {
        if (busy()) finish();
    }

    void Recording::start(uint32_t width, uint32_t height, bool hdr, bool offline, const std::string &path)
    {
        if (busy()) return;
        _last_index = -1;
        _offline = offline;
#ifdef __linux__
        if (!width || !height || (width % 2))
        {
            _status = "Recording needs a positive, even image width";
            return;
        }
        const auto stamp = std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::system_clock::now().time_since_epoch()).count();
        std::error_code ec;
        const auto file = std::filesystem::absolute(path.empty()
            ? "recordings/" + _prefix + "-" + std::to_string(stamp) + ".mov" : path, ec);
        if (!ec) std::filesystem::create_directories(file.parent_path(), ec);
        if (!ec && std::filesystem::exists(file, ec))
        {
            _status = "Output already exists: " + file.string();
            return;
        }
        if (ec)
        {
            _status = ec.message();
            return;
        }
        _path = file.string();
        const std::string size = std::to_string(width) + "x" + std::to_string(height);
        const char *args[] = {
            "ffmpeg", "-nostdin", "-hide_banner", "-loglevel", "error", "-n",
            "-f", "rawvideo", "-pixel_format", "rgba64le", "-video_size", size.c_str(),
            "-framerate", "60", "-i", "pipe:0",
            "-vf", hdr ? "scale=out_color_matrix=bt2020:in_range=full:out_range=tv,format=yuv422p10le"
                       : "scale=out_color_matrix=bt709:in_range=full:out_range=tv,format=yuv422p10le",
            "-c:v", "prores_ks", "-profile:v", hdr ? "3" : "2", "-threads", "6",
            "-color_range", "tv", "-color_primaries", hdr ? "bt2020" : "bt709",
            "-color_trc", hdr ? "smpte2084" : "bt709", "-colorspace", hdr ? "bt2020nc" : "bt709",
            "-bsf:v", hdr ? "prores_metadata=color_primaries=bt2020:color_trc=smpte2084:colorspace=bt2020nc"
                          : "prores_metadata=color_primaries=bt709:color_trc=bt709:colorspace=bt709",
            "-movflags", "+write_colr", "-f", "mov", _path.c_str(), nullptr
        };

        // A private socket keeps encoder failures local: MSG_NOSIGNAL never
        // changes the process-wide SIGPIPE handler. No shell or shell quoting.
        int fds[2];
        if (socketpair(AF_UNIX, SOCK_STREAM | SOCK_CLOEXEC, 0, fds) != 0)
        {
            _status = std::strerror(errno);
            return;
        }
        posix_spawn_file_actions_t actions;
        int error = posix_spawn_file_actions_init(&actions);
        if (!error)
        {
            error = posix_spawn_file_actions_adddup2(&actions, fds[1], STDIN_FILENO);
            if (!error)
                error = posix_spawnp(&_pid, "ffmpeg", &actions, nullptr, const_cast<char **>(args), environ);
            posix_spawn_file_actions_destroy(&actions);
        }
        close(fds[1]);
        if (error)
        {
            close(fds[0]);
            _status = std::string("Cannot start FFmpeg: ") + std::strerror(error);
            return;
        }
        _socket = fds[0];
        _width = width;
        _height = height;
        _stopping = _failed = false;
        _status = "REC  " + size + (hdr ? "  60 fps  PQ" : "  60 fps  Rec.709");
#else
        _status = "Recording requires Linux and FFmpeg";
#endif
    }

    void Recording::capture(RenderGraph &graph, RGImageHandle color, EngineContext &context)
    {
        if (!active()) return;
        const auto extent = context.getDrawExtent();
        if (extent.width != _width || extent.height != _height)
        {
            _failed = _offline;
            stop();
            return;
        }
        int64_t index = _last_index + 1;
        if (!_offline)
        {
            const auto now = Clock::now();
            if (_last_index < 0) _origin = now;
            index = std::llround(std::chrono::duration<double>(now - _origin).count() * 60);
            if (index <= _last_index) return;
        }
        auto frame = std::make_shared<FrameCapture>();
        frame->rgba16 = true;
        register_capture(graph, color, context, frame);
        _pending.push_back({index, std::move(frame)});
        _last_index = index;
    }

    bool Recording::send_frame(const std::vector<uint8_t> &rgb)
    {
#ifdef __linux__
        size_t sent = 0;
        while (sent < rgb.size())
        {
            const auto n = send(_socket, rgb.data() + sent, rgb.size() - sent, MSG_NOSIGNAL);
            if (n < 0 && errno == EINTR) continue;
            if (n <= 0) return false;
            sent += size_t(n);
        }
        return true;
#else
        return false;
#endif
    }

    void Recording::update()
    {
        if (!busy()) return;
        // Keep one completed sample until the next timestamp is known. A
        // missed refresh repeats the preceding picture instead of speeding up time.
        while (!_pending.empty() && _pending.front().frame->complete && (_offline || _stopping || _pending.size() > 1))
        {
            auto &sample = _pending.front();
            auto &frame = *sample.frame;
            if (!frame.error.empty()) _failed = true;
            const auto end = _pending.size() > 1 ? _pending[1].index : sample.index + 1;
            for (auto i = sample.index; i < end && !_failed; ++i)
                _failed = !send_frame(frame.rgb);
            _pending.pop_front();
            if (_failed)
            {
                _stopping = true;
                _pending.clear();
            }
        }
        if (_stopping && _pending.empty()) finish();
    }

    void Recording::stop()
    {
        _stopping = true;
        update();
    }

    void Recording::finish()
    {
#ifdef __linux__
        close(_socket);
        _socket = -1;
        int status = 0;
        pid_t result;
        do { result = waitpid(_pid, &status, 0); } while (result < 0 && errno == EINTR);
        _failed |= result < 0 || !WIFEXITED(status) || WEXITSTATUS(status) != 0 || _last_index < 0;
        _status = (_failed ? "Recording failed: " : "Saved ") + _path;
        std::cout << _status << std::endl;
#endif
    }
}
