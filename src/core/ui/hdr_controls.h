#pragma once

#include <core/device/swapchain.h>
#include <imgui.h>
#include <algorithm>

namespace render_output
{
    // Editing the displayed value opts into a manual setting. Merely opening
    // the panel must not pin this monitor's luminance on the next display.
    inline void hdr_controls(SwapchainManager &swap, bool hdr_video)
    {
        if ((!swap.hdr() && !hdr_video) || !ImGui::TreeNode("HDR brightness")) return;
        auto &settings = swap.display;
        constexpr auto clamp = ImGuiSliderFlags_AlwaysClamp;
        ImGui::PushItemWidth(ImGui::GetContentRegionAvail().x * 0.52f);
        float peak = swap.hdr() ? swap.peak_nits() : settings.video_peak();
        if (ImGui::SliderFloat("Peak", &peak, 80.f, 10000.f, "%.0f nits", clamp | ImGuiSliderFlags_Logarithmic))
        {
            settings.peak = peak;
            swap.update_hdr_metadata();
        }
        if (hdr_video) ImGui::TextDisabled("HDR video peak: %.0f nits", settings.video_peak());
        ImGui::SliderFloat("Paper white", &settings.paper_white, 60.f, std::min(400.f, peak), "%.0f nits", clamp);
        float white = swap.ui_nits();
        if (swap.hdr() && ImGui::SliderFloat("UI white", &white, 40.f, std::min(1000.f, peak), "%.0f nits", clamp))
            settings.ui_white = white;
        ImGui::SliderFloat("Shoulder", &settings.shoulder, 0.5f, 2.f, "%.2f", clamp);
        if ((settings.peak > 0.f || settings.ui_white > 0.f) && ImGui::SmallButton("Reset peak and UI white"))
        {
            settings.peak = settings.ui_white = 0.f;
            swap.update_hdr_metadata();
        }
        ImGui::PopItemWidth();
        ImGui::TreePop();
    }
}
