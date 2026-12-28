#pragma once

namespace render_output
{
    enum class Output { SDR, ScRGB, HDR10, DisplayP3 };
    inline constexpr const char *output_names[] = {"SDR", "HDR - scRGB", "HDR10 - PQ", "Display P3"};
}
