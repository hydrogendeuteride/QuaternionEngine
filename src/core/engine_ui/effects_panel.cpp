#include "core/engine_ui/common.h"

namespace vk_engine::debug_ui
{
    void ui_effects(EngineContext *ctx)
    {
        ImGui::Separator();
        ImGui::TextUnformatted("Volumetrics");
        bool voxEnabled = ctx->enableVolumetrics;
        if (ImGui::Checkbox("Enable Voxel Volumetrics (Cloud/Smoke/Flame)", &voxEnabled))
        {
            ctx->enableVolumetrics = voxEnabled;
        }

        const char *typeLabels[] = {"Clouds", "Smoke", "Flame"};

        for (uint32_t i = 0; i < EngineContext::MAX_VOXEL_VOLUMES; ++i)
        {
            VoxelVolumeSettings &vs = ctx->voxelVolumes[i];

            std::string header = "Voxel Volume " + std::to_string(i);
            if (!ImGui::TreeNode(header.c_str()))
            {
                continue;
            }

            std::string id = "##vox" + std::to_string(i);
            ImGui::Checkbox(("Enabled" + id).c_str(), &vs.enabled);

            int type = static_cast<int>(vs.type);
            if (ImGui::Combo(("Type" + id).c_str(), &type, typeLabels, IM_ARRAYSIZE(typeLabels)))
            {
                type = std::clamp(type, 0, 2);
                vs.type = static_cast<VoxelVolumeType>(type);
            }

            ImGui::Checkbox(("Follow Camera XZ" + id).c_str(), &vs.followCameraXZ);
            ImGui::Checkbox(("Animate Voxels" + id).c_str(), &vs.animateVoxels);

            if (vs.followCameraXZ)
            {
                ImGui::InputFloat3(("Volume Offset (local)" + id).c_str(), &vs.volumeCenterLocal.x);
            }
            else
            {
                ImGui::InputFloat3(("Volume Center (local)" + id).c_str(), &vs.volumeCenterLocal.x);
            }
            ImGui::InputFloat3(("Volume Velocity (local)" + id).c_str(), &vs.volumeVelocityLocal.x);
            ImGui::InputFloat3(("Volume Half Extents" + id).c_str(), &vs.volumeHalfExtents.x);
            vs.volumeHalfExtents.x = std::max(vs.volumeHalfExtents.x, 0.01f);
            vs.volumeHalfExtents.y = std::max(vs.volumeHalfExtents.y, 0.01f);
            vs.volumeHalfExtents.z = std::max(vs.volumeHalfExtents.z, 0.01f);

            ImGui::SliderFloat(("Density Scale" + id).c_str(), &vs.densityScale, 0.0f, 6.0f);
            ImGui::SliderFloat(("Coverage" + id).c_str(), &vs.coverage, 0.0f, 0.95f);
            ImGui::SliderFloat(("Extinction" + id).c_str(), &vs.extinction, 0.0f, 8.0f);
            ImGui::SliderInt(("Steps" + id).c_str(), &vs.stepCount, 8, 256);

            int gridRes = static_cast<int>(vs.gridResolution);
            if (ImGui::SliderInt(("Grid Resolution" + id).c_str(), &gridRes, 16, 128))
            {
                vs.gridResolution = static_cast<uint32_t>(std::max(4, gridRes));
            }

            if (vs.animateVoxels)
            {
                ImGui::InputFloat3(("Wind Velocity (local)" + id).c_str(), &vs.windVelocityLocal.x);
                ImGui::SliderFloat(("Dissipation" + id).c_str(), &vs.dissipation, 0.0f, 6.0f);
                ImGui::SliderFloat(("Noise Strength" + id).c_str(), &vs.noiseStrength, 0.0f, 6.0f);
                ImGui::SliderFloat(("Noise Scale" + id).c_str(), &vs.noiseScale, 0.25f, 32.0f);
                ImGui::SliderFloat(("Noise Speed" + id).c_str(), &vs.noiseSpeed, 0.0f, 8.0f);

                if (vs.type != VoxelVolumeType::Clouds)
                {
                    ImGui::InputFloat3(("Emitter UVW" + id).c_str(), &vs.emitterUVW.x);
                    ImGui::SliderFloat(("Emitter Radius" + id).c_str(), &vs.emitterRadius, 0.01f, 0.5f);
                }
            }

            ImGui::ColorEdit3(("Albedo/Tint" + id).c_str(), &vs.albedo.x);
            ImGui::SliderFloat(("Scatter Strength" + id).c_str(), &vs.scatterStrength, 0.0f, 2.0f);

            if (vs.type == VoxelVolumeType::Flame)
            {
                ImGui::ColorEdit3(("Emission Color" + id).c_str(), &vs.emissionColor.x);
                ImGui::SliderFloat(("Emission Strength" + id).c_str(), &vs.emissionStrength, 0.0f, 25.0f);
            }
            else
            {
                vs.emissionStrength = 0.0f;
            }

            ImGui::TreePop();
        }

        ImGui::Separator();
        ImGui::TextUnformatted("Rocket Plumes");
        bool plumesEnabled = ctx->enableRocketPlumes;
        if (ImGui::Checkbox("Enable Rocket Plumes (Analytic Raymarch)", &plumesEnabled))
        {
            ctx->enableRocketPlumes = plumesEnabled;
        }

        ImGui::SliderInt("Plume Steps##rocketplume", &ctx->rocketPlumeSteps, 8, 256);

        {
            // Noise texture selection (relative to assets/).
            static const char *noiseOptions[] = {"vfx/simplex.ktx2", "vfx/perlin.ktx2"};
            int cur = -1;
            for (int i = 0; i < IM_ARRAYSIZE(noiseOptions); ++i)
            {
                if (ctx->rocketPlumeNoiseTexturePath == noiseOptions[i])
                {
                    cur = i;
                    break;
                }
            }

            const char *curLabel = (cur >= 0) ? noiseOptions[cur] : "Custom";
            if (ImGui::BeginCombo("Noise Preset##rocketplume", curLabel))
            {
                for (int i = 0; i < IM_ARRAYSIZE(noiseOptions); ++i)
                {
                    const bool selected = (cur == i);
                    if (ImGui::Selectable(noiseOptions[i], selected))
                    {
                        ctx->rocketPlumeNoiseTexturePath = noiseOptions[i];
                    }
                    if (selected)
                    {
                        ImGui::SetItemDefaultFocus();
                    }
                }
                ImGui::EndCombo();
            }

            static char plumeNoisePathBuf[256]{};
            const std::string &pathRef = ctx->rocketPlumeNoiseTexturePath;
            if (std::strncmp(plumeNoisePathBuf, pathRef.c_str(), sizeof(plumeNoisePathBuf)) != 0)
            {
                std::snprintf(plumeNoisePathBuf, sizeof(plumeNoisePathBuf), "%s", pathRef.c_str());
            }
            if (ImGui::InputText("Noise Path (assets/)##rocketplume", plumeNoisePathBuf, sizeof(plumeNoisePathBuf)))
            {
                ctx->rocketPlumeNoiseTexturePath = plumeNoisePathBuf;
            }
        }

        for (size_t i = 0; i < ctx->rocketPlumes.size(); ++i)
        {
            RocketPlumeSettings &ps = ctx->rocketPlumes[i];

            std::string header = "Rocket Plume " + std::to_string(i);
            if (!ImGui::TreeNode(header.c_str()))
            {
                continue;
            }

            std::string id = "##rplume" + std::to_string(i);

            ImGui::Checkbox(("Enabled" + id).c_str(), &ps.enabled);

            ImGui::SliderFloat(("Length" + id).c_str(), &ps.length, 0.1f, 250.0f);
            ImGui::SliderFloat(("Nozzle Radius" + id).c_str(), &ps.nozzleRadius, 0.0f, 5.0f);

            float angDeg = glm::degrees(ps.expansionAngleRad);
            if (ImGui::SliderFloat(("Expansion Angle (deg)" + id).c_str(), &angDeg, 0.0f, 89.0f))
            {
                ps.expansionAngleRad = glm::radians(angDeg);
            }
            ImGui::SliderFloat(("Radius Exp" + id).c_str(), &ps.radiusExp, 0.0f, 4.0f);

            ImGui::SliderFloat(("Intensity" + id).c_str(), &ps.intensity, 0.0f, 50.0f);
            ImGui::ColorEdit3(("Core Color" + id).c_str(), &ps.coreColor.x);
            ImGui::ColorEdit3(("Plume Color" + id).c_str(), &ps.plumeColor.x);
            ImGui::SliderFloat(("Core Length" + id).c_str(), &ps.coreLength, 0.0f, 50.0f);
            ImGui::SliderFloat(("Core Strength" + id).c_str(), &ps.coreStrength, 0.0f, 10.0f);

            ImGui::SliderFloat(("Radial Falloff" + id).c_str(), &ps.radialFalloff, 0.0f, 16.0f);
            ImGui::SliderFloat(("Axial Falloff" + id).c_str(), &ps.axialFalloff, 0.0f, 16.0f);

            ImGui::SliderFloat(("Noise Strength" + id).c_str(), &ps.noiseStrength, 0.0f, 2.0f);
            ImGui::SliderFloat(("Noise Scale" + id).c_str(), &ps.noiseScale, 0.1f, 32.0f);
            ImGui::SliderFloat(("Noise Speed" + id).c_str(), &ps.noiseSpeed, 0.0f, 8.0f);

            ImGui::SliderFloat(("Sheath Strength" + id).c_str(), &ps.sheathStrength, 0.0f, 3.0f);
            ImGui::SliderFloat(("Sheath Radius" + id).c_str(), &ps.sheathRadius, 0.0f, 1.0f);
            ImGui::SliderFloat(("Sheath Width" + id).c_str(), &ps.sheathWidth, 0.01f, 0.5f);

            ImGui::SliderFloat(("Shock Strength" + id).c_str(), &ps.shockStrength, 0.0f, 2.0f);
            ImGui::SliderFloat(("Shock Frequency" + id).c_str(), &ps.shockFrequency, 0.0f, 64.0f);
            ImGui::SliderFloat(("Shock Width" + id).c_str(), &ps.shockWidth, 0.005f, 0.5f);
            ImGui::SliderFloat(("Shock Decay" + id).c_str(), &ps.shockDecay, 0.0f, 12.0f);

            ImGui::SliderFloat(("Soft Absorption" + id).c_str(), &ps.softAbsorption, 0.0f, 10.0f);

            ImGui::TreePop();
        }
    }
} // namespace vk_engine::debug_ui
