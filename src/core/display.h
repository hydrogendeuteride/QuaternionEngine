#pragma once

namespace render_output
{
    // Values 0..3 are also used in saved settings and post/color_space.glsl.
    // Auto is a request only. It must never reach a shader as the active mode.
    enum class Output { SDR, ScRGB, HDR10, DisplayP3, Auto };
    inline constexpr const char *output_names[] = {"SDR", "HDR - scRGB", "HDR10 - PQ", "Display P3", "Auto"};

    constexpr Output preferred_output(Output requested, bool hdr)
    {
        if (requested != Output::Auto) return requested;
        return hdr ? Output::ScRGB : Output::SDR;
    }
}
