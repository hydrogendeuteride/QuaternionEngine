#include "core/engine_ui/common.h"

namespace vk_engine::debug_ui
{
#if VKR_SSR
    static void ui_reflections(VulkanEngine *eng)
    {
        EngineContext *ctx = eng->_context.get();

        ImGui::TextUnformatted("Reflections");
        bool ssrEnabled = ctx->enableSSR;
        if (ImGui::Checkbox("Enable Screen-Space Reflections", &ssrEnabled))
        {
            ctx->enableSSR = ssrEnabled;
        }

        int reflMode = static_cast<int>(ctx->reflectionMode);
        ImGui::TextUnformatted("Reflection Mode");
        ImGui::RadioButton("SSR only", &reflMode, 0);
        ImGui::SameLine();
        ImGui::RadioButton("SSR + RT fallback", &reflMode, 1);
        ImGui::SameLine();
        ImGui::RadioButton("RT only", &reflMode, 2);

        const bool rq = eng->_deviceManager->supportsRayQuery();
        const bool as = eng->_deviceManager->supportsAccelerationStructure();
        if (!(rq && as) && reflMode != 0)
        {
            reflMode = 0; // guard for unsupported HW
        }
        ctx->reflectionMode = static_cast<uint32_t>(reflMode);
    }
#endif

    void ui_postfx(VulkanEngine *eng)
    {
        if (!eng || !eng->_context) return;
        EngineContext *ctx = eng->_context.get();
#if VKR_SSR
        if (ctx->renderer.ssr) ui_reflections(eng);
#endif
#if VKR_EFFECTS
        if (ctx->renderer.effects) ui_effects(ctx);
#endif
#if VKR_ATMOSPHERE
        if (ctx->renderer.atmosphere) ui_atmosphere(ctx);
#endif

        ImGui::Separator();
        if (auto *tm = eng->_renderPassManager ? eng->_renderPassManager->getPass<TonemapPass>() : nullptr)
        {
            AutoExposurePass *ae = eng->_renderPassManager->getPass<AutoExposurePass>();
            bool autoExpEnabled = (ae != nullptr) ? ae->enabled() : false;
            if (ae)
            {
                if (ImGui::Checkbox("Auto Exposure", &autoExpEnabled))
                {
                    ae->set_enabled(autoExpEnabled, tm->exposure());
                }
                if (autoExpEnabled)
                {
                    float comp = ae->compensation();
                    if (ImGui::SliderFloat("Exposure Compensation", &comp, 0.05f, 8.0f, "%.3f"))
                    {
                        ae->set_compensation(comp);
                    }
                    float key = ae->key_value();
                    if (ImGui::SliderFloat("Key (middle grey)", &key, 0.02f, 0.5f, "%.3f"))
                    {
                        ae->set_key_value(key);
                    }
                    float minExp = ae->min_exposure();
                    if (ImGui::SliderFloat("Min Exposure", &minExp, 0.01f, 8.0f, "%.3f"))
                    {
                        ae->set_min_exposure(minExp);
                    }
                    float maxExp = ae->max_exposure();
                    if (ImGui::SliderFloat("Max Exposure", &maxExp, 0.01f, 4096.0f, "%.3f",
                                           ImGuiSliderFlags_Logarithmic))
                    {
                        ae->set_max_exposure(maxExp);
                    }
                    float speedUp = ae->speed_up();
                    if (ImGui::SliderFloat("Speed Up", &speedUp, 0.0f, 10.0f, "%.2f"))
                    {
                        ae->set_speed_up(speedUp);
                    }
                    float speedDown = ae->speed_down();
                    if (ImGui::SliderFloat("Speed Down", &speedDown, 0.0f, 10.0f, "%.2f"))
                    {
                        ae->set_speed_down(speedDown);
                    }

                    if (ae->metering_surface())
                        ImGui::Text("Surface luminance %.6g", ae->last_luminance());
                    else
                        ImGui::TextUnformatted("Exposure held (no lit surface)");
                    ImGui::Text("Exposure %.3f (target %.3f)", ae->exposure(), ae->target_exposure());
                }
            }

            float exp = tm->exposure();
            int mode = tm->mode();
            if (!autoExpEnabled)
            {
                const float maximum = ae ? std::max(8.0f, ae->max_exposure()) : 8.0f;
                if (ImGui::SliderFloat("Exposure", &exp, 0.05f, maximum, "%.3f", ImGuiSliderFlags_Logarithmic))
                    tm->setExposure(exp);
            }
            ImGui::TextUnformatted("Operator");
            ImGui::SameLine();
            if (ImGui::RadioButton("Reinhard", mode == 0))
            {
                mode = 0;
                tm->setMode(mode);
            }
            ImGui::SameLine();
            if (ImGui::RadioButton("ACES", mode == 1))
            {
                mode = 1;
                tm->setMode(mode);
            }

            // Bloom controls
            bool bloomEnabled = tm->bloomEnabled();
            if (ImGui::Checkbox("Bloom", &bloomEnabled))
            {
                tm->setBloomEnabled(bloomEnabled);
            }
            float bloomThreshold = tm->bloomThreshold();
            if (ImGui::SliderFloat("Bloom Threshold", &bloomThreshold, 0.0f, 5.0f))
            {
                tm->setBloomThreshold(bloomThreshold);
            }
            float bloomIntensity = tm->bloomIntensity();
            if (ImGui::SliderFloat("Bloom Intensity", &bloomIntensity, 0.0f, 2.0f))
            {
                tm->setBloomIntensity(bloomIntensity);
            }
        }
        else
        {
            ImGui::TextUnformatted("Tonemap pass not available");
        }
    }

} // namespace vk_engine::debug_ui
