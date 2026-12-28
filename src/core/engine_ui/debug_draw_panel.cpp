#include "core/engine_ui/common.h"

namespace vk_engine::debug_ui
{
    void ui_debug_draw(VulkanEngine *eng)
    {
        if (!eng || !eng->_context)
        {
            ImGui::TextUnformatted("Engine context not available");
            return;
        }

        DebugDrawSystem *dd = eng->_debugDraw.get();
        if (dd)
        {
            ImGui::SeparatorText("Debug Draw");

            bool enabled = dd->settings().enabled;
            if (ImGui::Checkbox("Enabled", &enabled))
            {
                dd->settings().enabled = enabled;
            }

            ImGui::SameLine();
            ImGui::Checkbox("Depth-tested", &dd->settings().show_depth_tested);
            ImGui::SameLine();
            ImGui::Checkbox("Overlay", &dd->settings().show_overlay);

            bool physics_layer = (dd->settings().layer_mask & static_cast<uint32_t>(DebugDrawLayer::Physics)) != 0u;
            if (ImGui::Checkbox("Layer: Physics", &physics_layer))
            {
                if (physics_layer)
                {
                    dd->settings().layer_mask |= static_cast<uint32_t>(DebugDrawLayer::Physics);
                }
                else
                {
                    dd->settings().layer_mask &= ~static_cast<uint32_t>(DebugDrawLayer::Physics);
                }
            }

            ImGui::SliderInt("Segments", &dd->settings().segments, 8, 128);
            ImGui::SliderFloat("Line width (px)", &dd->settings().line_width_px, 1.0f, 8.0f, "%.1f");
            ImGui::SliderFloat("Line AA (px)", &dd->settings().line_aa_px, 0.0f, 4.0f, "%.1f");
        }
    }
} // namespace vk_engine::debug_ui
