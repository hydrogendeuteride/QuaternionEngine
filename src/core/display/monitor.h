#pragma once

#include <memory>

struct SDL_Window;

namespace render_output
{
    struct Monitor
    {
        bool hdr = false;
        float peak = 0.f;       // Nits. Zero means no usable measurement.
        float sdr_white = 0.f;
        float sc_rgb_scale = 1.f;

        bool operator==(const Monitor &) const = default;
    };

    // Owned by the swapchain, queried on the SDL thread.
    struct MonitorProbe
    {
        virtual ~MonitorProbe() = default;
        virtual Monitor poll() = 0;
    };

    std::unique_ptr<MonitorProbe> watch_monitor(SDL_Window *window);
}
