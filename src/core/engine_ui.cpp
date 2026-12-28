// ImGui debug UI entry point for VulkanEngine.

#include "engine.h"
#include "core/engine_ui/panels.h"

#include "imgui.h"
#include "ImGuizmo.h"

#include <algorithm>
#include <cstdio>
#include <cstring>

namespace
{
    bool g_show_debug_window = false;

    void draw_stat(const char *value, const char *label, const int digits)
    {
        float digit_width = 0.0f;
        for (char digit = '0'; digit <= '9'; ++digit)
            digit_width = std::max(digit_width, ImGui::CalcTextSize(&digit, &digit + 1).x);

        const ImVec2 pos = ImGui::GetCursorScreenPos();
        const float width = digit_width * digits;
        const float length = static_cast<float>(std::strlen(value));
        float x = pos.x + width - length * digit_width;
        for (const char *ch = value; *ch; ++ch)
        {
            const float glyph_width = ImGui::CalcTextSize(ch, ch + 1).x;
            ImGui::GetWindowDrawList()->AddText(
                    ImVec2(x + (digit_width - glyph_width) * 0.5f,
                           pos.y + ImGui::GetStyle().FramePadding.y),
                    ImGui::GetColorU32(ImGuiCol_Text), ch, ch + 1);
            x += digit_width;
        }
        ImGui::Dummy(ImVec2(width, ImGui::GetFrameHeight()));
        ImGui::SameLine();
        ImGui::TextUnformatted(label);
    }
} // namespace

void vk_engine_draw_debug_ui(VulkanEngine *eng)
{
    if (!eng || !eng->_context) return;

    ImGuizmo::BeginFrame();

    if (ImGui::BeginMainMenuBar())
    {
        if (ImGui::BeginMenu("Debug"))
        {
            ImGui::MenuItem("Engine Debug", nullptr, &g_show_debug_window);
            ImGui::EndMenu();
        }

        ImGui::Separator();
        char value[64];
        std::snprintf(value, sizeof(value), "%.1f", eng->stats.frametime);
        draw_stat(value, "ms", 7);
        ImGui::Separator();
        std::snprintf(value, sizeof(value), "%d", eng->stats.triangle_count);
        draw_stat(value, "tris", 10);
        ImGui::Separator();
        std::snprintf(value, sizeof(value), "%d", eng->stats.drawcall_count);
        draw_stat(value, "draws", 10);

        ImGui::EndMainMenuBar();
    }

    if (!g_show_debug_window)
    {
        return;
    }

    namespace ui = vk_engine::debug_ui;

    ImGui::SetNextWindowSize(ImVec2(800, 600), ImGuiCond_FirstUseEver);
    if (ImGui::Begin("Engine Debug", &g_show_debug_window))
    {
        if (ImGui::BeginTabBar("DebugTabs", ImGuiTabBarFlags_None))
        {
            auto tab = [eng](const char *label, void (*draw)(VulkanEngine *)) {
                if (ImGui::BeginTabItem(label))
                {
                    draw(eng);
                    ImGui::EndTabItem();
                }
            };
            tab("Overview", ui::ui_overview);
#if VKR_MESH
            const auto &config = eng->_context->renderer;
            if (config.mesh)
            {
                tab("Scene Editor", ui::ui_scene_editor);
                tab("Lights", ui::ui_lights);
                tab("Picking & Gizmo", ui::ui_picking_gizmo);
            }
#endif
            tab("Camera", ui::ui_camera);
#if VKR_PLANET
            if (config.planets) tab("Planets", ui::ui_planets);
#endif
            tab("Render Graph", ui::ui_render_graph);
            tab("Pipelines", ui::ui_pipelines);
#if VKR_SHADOWS
            if (config.shadows) tab("Shadows", ui::ui_shadows);
#endif
            tab("IBL", ui::ui_ibl);
            tab("PostFX", ui::ui_postfx);
            tab("Background", ui::ui_background);
#if VKR_PARTICLES
            if (config.particles) tab("Particles", ui::ui_particles);
#endif
#if VKR_MESH
            if (config.mesh) tab("Debug Draw", ui::ui_debug_draw);
#endif
            tab("Window", ui::ui_window);
            tab("Textures", ui::ui_textures);
#if VKR_MESH
            if (config.mesh) tab("Async Assets", ui::ui_async_assets);
#endif
            ImGui::EndTabBar();
        }
    }
    ImGui::End();
}
