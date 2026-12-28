#pragma once

#include <render/pipelines.h>

namespace vkutil
{
    inline auto fullscreen_config(VkFormat format)
    {
        return [format](PipelineBuilder &builder) {
            builder.set_input_topology(VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST);
            builder.set_polygon_mode(VK_POLYGON_MODE_FILL);
            builder.set_cull_mode(VK_CULL_MODE_NONE, VK_FRONT_FACE_CLOCKWISE);
            builder.set_multisampling_none();
            builder.disable_depthtest();
            builder.disable_blending();
            builder.set_color_attachment_format(format);
        };
    }
}
