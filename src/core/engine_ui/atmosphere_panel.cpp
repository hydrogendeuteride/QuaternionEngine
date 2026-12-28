#include "core/engine_ui/common.h"
#include "scene/planet/planet_system.h"

namespace vk_engine::debug_ui
{
    void ui_atmosphere(EngineContext *ctx)
    {
        ImGui::Separator();
        ImGui::TextUnformatted("Atmosphere");
        bool atmEnabled = ctx->enableAtmosphere;
        if (ImGui::Checkbox("Enable Atmosphere Scattering", &atmEnabled))
        {
            ctx->enableAtmosphere = atmEnabled;
        }

        AtmosphereSettings &atm = ctx->atmosphere;
        if (ImGui::BeginCombo("Planet", atm.bodyName.empty() ? "Auto (closest)" : atm.bodyName.c_str()))
        {
            const bool autoSelected = atm.bodyName.empty();
            if (ImGui::Selectable("Auto (closest)", autoSelected))
            {
                atm.bodyName.clear();
            }

            if (ctx->scene)
            {
                if (PlanetSystem *planets = ctx->scene->get_planet_system())
                {
                    for (const PlanetSystem::PlanetBody &b : planets->bodies())
                    {
                        const bool selected = (!atm.bodyName.empty() && atm.bodyName == b.name);
                        if (ImGui::Selectable(b.name.c_str(), selected))
                        {
                            atm.bodyName = b.name;
                        }
                    }
                }
            }

            ImGui::EndCombo();
        }

        if (ImGui::Button("Reset Earth Params"))
        {
            std::string keepName = atm.bodyName;
            atm = AtmosphereSettings{};
            atm.bodyName = std::move(keepName);
        }

        float atmHeightKm = atm.atmosphereHeightM / 1000.0f;
        float HrKm = atm.rayleighScaleHeightM / 1000.0f;
        float HmKm = atm.mieScaleHeightM / 1000.0f;

        if (ImGui::SliderFloat("Atmosphere Height (km)", &atmHeightKm, 1.0f, 200.0f, "%.2f"))
        {
            atm.atmosphereHeightM = std::max(0.0f, atmHeightKm * 1000.0f);
        }
        if (ImGui::SliderFloat("Rayleigh Scale Height (km)", &HrKm, 1.0f, 20.0f, "%.2f"))
        {
            atm.rayleighScaleHeightM = std::max(1.0f, HrKm * 1000.0f);
        }
        if (ImGui::SliderFloat("Mie Scale Height (km)", &HmKm, 0.1f, 10.0f, "%.2f"))
        {
            atm.mieScaleHeightM = std::max(1.0f, HmKm * 1000.0f);
        }

        ImGui::SliderFloat("Mie g", &atm.mieG, -0.2f, 0.99f, "%.3f");
        ImGui::SliderFloat("Intensity", &atm.intensity, 0.0f, 4.0f, "%.2f");
        ImGui::ColorEdit3("Absorption Color", &atm.absorptionColor.x);
        float absMicro = atm.absorptionStrength * 1.0e6f;
        if (ImGui::SliderFloat("Absorption Strength (x1e-6 1/m)", &absMicro, 0.0f, 100.0f, "%.2f"))
        {
            atm.absorptionStrength = std::max(0.0f, absMicro) * 1.0e-6f;
        }
        ImGui::SliderFloat("Sun Disk", &atm.sunDiskIntensity, 0.0f, 10.0f, "%.2f");
        ImGui::SliderFloat("Sun Halo", &atm.sunHaloIntensity, 0.0f, 4.0f, "%.3f", ImGuiSliderFlags_Logarithmic);
        ImGui::SliderFloat("Halo Radius (deg)", &atm.sunHaloRadiusDeg, 0.0f, 20.0f, "%.2f");
        ImGui::Checkbox("Anamorphic Streak", &atm.sunAnamorphicStreakEnabled);
        ImGui::SliderFloat("Sun Starburst", &atm.sunStarburstIntensity, 0.0f, 4.0f, "%.3f",
                           ImGuiSliderFlags_Logarithmic);
        ImGui::SliderFloat("Starburst Radius (deg)", &atm.sunStarburstRadiusDeg, 0.0f, 30.0f, "%.2f");
        int spikes = std::clamp(atm.sunStarburstSpikes, 2, 64);
        if (ImGui::SliderInt("Starburst Spikes", &spikes, 2, 32))
        {
            // Keep it even by default to produce a symmetrical ray pattern.
            spikes = std::max(2, spikes);
            spikes &= ~1;
            atm.sunStarburstSpikes = spikes;
        }
        ImGui::SliderFloat("Starburst Sharpness", &atm.sunStarburstSharpness, 1.0f, 64.0f, "%.1f");
        ImGui::SliderFloat("Jitter", &atm.jitterStrength, 0.0f, 1.0f, "%.2f");
        static char jitterPathBuf[256]{};
        const std::string &jitterPathRef = atm.jitterTexturePath;
        if (std::strncmp(jitterPathBuf, jitterPathRef.c_str(), sizeof(jitterPathBuf)) != 0)
        {
            std::snprintf(jitterPathBuf, sizeof(jitterPathBuf), "%s", jitterPathRef.c_str());
        }
        if (ImGui::InputText("Jitter Noise Path (assets/)", jitterPathBuf, sizeof(jitterPathBuf)))
        {
            atm.jitterTexturePath = jitterPathBuf;
        }
        ImGui::SliderFloat("Planet Snap (m)", &atm.planetSurfaceSnapM, 0.0f, 2000.0f, "%.1f");
        ImGui::SliderInt("View Steps", &atm.viewSteps, 4, 64);
        ImGui::SliderInt("Light Steps", &atm.lightSteps, 2, 32);

        ImGui::Separator();
        ImGui::TextUnformatted("Planet Clouds");
        bool planetCloudsEnabled = ctx->enablePlanetClouds;
        if (ImGui::Checkbox("Enable Planet Clouds", &planetCloudsEnabled))
        {
            ctx->enablePlanetClouds = planetCloudsEnabled;
        }

        PlanetCloudSettings &clouds = ctx->planetClouds;
        if (ImGui::Button("Reset Cloud Params"))
        {
            clouds = PlanetCloudSettings{};
        }

        static char overlayPathBuf[256]{};
        const std::string &pathRef = clouds.overlayTexturePath;
        if (std::strncmp(overlayPathBuf, pathRef.c_str(), sizeof(overlayPathBuf)) != 0)
        {
            std::snprintf(overlayPathBuf, sizeof(overlayPathBuf), "%s", pathRef.c_str());
        }

        if (ImGui::InputText("Overlay Path (assets/)", overlayPathBuf, sizeof(overlayPathBuf)))
        {
            clouds.overlayTexturePath = overlayPathBuf;
        }

        static char noisePathBuf[256]{};
        const std::string &noisePathRef = clouds.noiseTexturePath;
        if (std::strncmp(noisePathBuf, noisePathRef.c_str(), sizeof(noisePathBuf)) != 0)
        {
            std::snprintf(noisePathBuf, sizeof(noisePathBuf), "%s", noisePathRef.c_str());
        }
        if (ImGui::InputText("Noise Path (assets/)", noisePathBuf, sizeof(noisePathBuf)))
        {
            clouds.noiseTexturePath = noisePathBuf;
        }

        static char noise3DPathBuf[256]{};
        const std::string &noise3DPathRef = clouds.noiseTexture3DPath;
        if (std::strncmp(noise3DPathBuf, noise3DPathRef.c_str(), sizeof(noise3DPathBuf)) != 0)
        {
            std::snprintf(noise3DPathBuf, sizeof(noise3DPathBuf), "%s", noise3DPathRef.c_str());
        }
        if (ImGui::InputText("Noise 3D Path (assets/)", noise3DPathBuf, sizeof(noise3DPathBuf)))
        {
            clouds.noiseTexture3DPath = noise3DPathBuf;
        }
        ImGui::TextUnformatted("Overlay drives coverage; weather R shapes breakup and G (or legacy R) selects cloud type.");

        float rotDeg = glm::degrees(clouds.overlayRotationRad);
        if (ImGui::SliderFloat("Overlay Rotation (deg)", &rotDeg, -180.0f, 180.0f, "%.1f"))
        {
            clouds.overlayRotationRad = glm::radians(rotDeg);
        }
        ImGui::Checkbox("Overlay Flip V", &clouds.overlayFlipV);

        float baseKm = clouds.baseHeightM / 1000.0f;
        float thickKm = clouds.thicknessM / 1000.0f;
        if (ImGui::SliderFloat("Base Height (km)", &baseKm, 0.0f, 50.0f, "%.2f"))
        {
            clouds.baseHeightM = std::max(0.0f, baseKm * 1000.0f);
        }
        if (ImGui::SliderFloat("Thickness (km)", &thickKm, 0.1f, 50.0f, "%.2f"))
        {
            clouds.thicknessM = std::max(0.0f, thickKm * 1000.0f);
        }

        ImGui::SliderFloat("Density Scale", &clouds.densityScale, 0.0f, 8.0f, "%.2f");
        clouds.densityScale = std::max(0.0f, clouds.densityScale);
        float extinctionPerKm = clouds.extinction * 1000.0f;
        if (ImGui::SliderFloat("Extinction (/km)", &extinctionPerKm, 0.01f, 2.0f, "%.3f"))
        {
            clouds.extinction = std::max(0.0f, extinctionPerKm * 1.0e-3f);
        }
        ImGui::ColorEdit3("Cloud Color", &clouds.color.x);
        clouds.color = glm::clamp(clouds.color, glm::vec3(0.0f), glm::vec3(1.0f));

        ImGui::SliderFloat("Coverage", &clouds.coverage, 0.0f, 0.99f, "%.3f");
        clouds.coverage = std::clamp(clouds.coverage, 0.0f, 0.999f);
        ImGui::SliderFloat("Cloud Type Bias", &clouds.typeBias, 0.0f, 1.0f, "%.2f");
        clouds.typeBias = std::clamp(clouds.typeBias, 0.0f, 1.0f);
        ImGui::TextUnformatted("0 = More stratus, 0.5 = Mixed, 1 = More towering");

        ImGui::SliderFloat("Weather Scale", &clouds.noiseScale, 0.05f, 16.0f, "%.3f");
        clouds.noiseScale = std::max(0.001f, clouds.noiseScale);
        ImGui::SliderFloat("Internal Detail Scale", &clouds.detailScale, 0.25f, 64.0f, "%.3f");
        clouds.detailScale = std::max(0.001f, clouds.detailScale);
        ImGui::SliderFloat("Noise Blend", &clouds.noiseBlend, 0.0f, 1.0f, "%.3f");
        clouds.noiseBlend = std::clamp(clouds.noiseBlend, 0.0f, 1.0f);
        ImGui::SliderFloat("Internal Erosion", &clouds.detailErode, 0.0f, 1.0f, "%.3f");
        clouds.detailErode = std::clamp(clouds.detailErode, 0.0f, 1.0f);

        float weatherEvolutionMin = clouds.weatherEvolutionPeriodS / 60.0f;
        if (ImGui::SliderFloat("Weather Evolution (min)", &weatherEvolutionMin, 0.0f, 120.0f, "%.1f"))
        {
            clouds.weatherEvolutionPeriodS = std::max(0.0f, weatherEvolutionMin * 60.0f);
        }
        float detailEvolutionMin = clouds.detailEvolutionPeriodS / 60.0f;
        if (ImGui::SliderFloat("Detail Evolution (min)", &detailEvolutionMin, 0.0f, 60.0f, "%.1f"))
        {
            clouds.detailEvolutionPeriodS = std::max(0.0f, detailEvolutionMin * 60.0f);
        }
        ImGui::TextUnformatted("Evolution 0 disables that layer; wind moves the whole cloud field.");

        ImGui::SliderFloat("Wind Speed (m/s)", &clouds.windSpeed, -200.0f, 200.0f, "%.1f");
        float windDeg = glm::degrees(clouds.windAngleRad);
        if (ImGui::SliderFloat("Wind Angle (deg)", &windDeg, 0.0f, 360.0f, "%.1f"))
        {
            clouds.windAngleRad = glm::radians(windDeg);
        }

        ImGui::Checkbox("Cloud Shadows", &clouds.shadowsEnabled);
        if (clouds.shadowsEnabled)
        {
            ImGui::SliderFloat("Cloud Shadow Strength", &clouds.shadowStrength, 0.0f, 2.0f);
            ImGui::TextUnformatted("Strength 1 is neutral; above 1 deepens cloud shadows.");
            float shadowRangeKm = clouds.shadowExtentM * 0.001f;
            if (ImGui::SliderFloat("Near Shadow Range (km)", &shadowRangeKm, 8.0f, 2048.0f, "%.0f"))
                clouds.shadowExtentM = shadowRangeKm * 1000.0f;
            ImGui::TextUnformatted("One local shadow map; shadows fade outside its range.");
            ImGui::SliderInt("Cloud Shadow Steps", &clouds.shadowSteps, 4, 16);
        }

        ImGui::SliderInt("Cloud Steps", &clouds.cloudSteps, 4, 128);
        clouds.cloudSteps = std::clamp(clouds.cloudSteps, 4, 128);

        const char *cloudResItems[] = {"Full", "Half", "Quarter"};
        int cloudResIndex = (clouds.resolutionDiv >= 4) ? 2 : ((clouds.resolutionDiv >= 2) ? 1 : 0);
        if (ImGui::Combo("Cloud Resolution", &cloudResIndex, cloudResItems, 3))
        {
            clouds.resolutionDiv = (cloudResIndex == 2) ? 4 : ((cloudResIndex == 1) ? 2 : 1);
        }
    }
} // namespace vk_engine::debug_ui
