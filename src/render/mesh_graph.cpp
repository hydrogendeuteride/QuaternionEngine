#include "render/renderpass.h"
#include "core/context.h"
#include "core/debug_draw/debug_draw.h"
#include "core/debug_draw/engine_debug_draw.h"
#include "core/device/swapchain.h"
#include "core/picking/picking_system.h"
#include "render/graph/graph.h"
#include "scene/vk_scene.h"

#include "passes/auto_exposure.h"
#include "passes/debug_draw.h"
#include "passes/geometry.h"
#include "passes/hover_outline.h"
#include "passes/lighting.h"
#include "passes/transparent.h"
#if VKR_SHADOWS
#include "passes/shadow.h"
#include "passes/punctual_shadow.h"
#endif
#if VKR_SSR
#include "passes/ssr.h"
#endif
#if VKR_PLANET
#include "passes/sun_disk.h"
#include "passes/tonemap.h"
#include "passes/planet_points.h"
#include "passes/planet_rings.h"
#include "passes/orbit_plot.h"
#endif
#if VKR_OCEAN
#include "passes/ocean.h"
#endif
#if VKR_ATMOSPHERE
#include "passes/atmosphere.h"
#endif
#if VKR_PARTICLES
#include "passes/particles.h"
#endif
#if VKR_EFFECTS
#include "passes/clouds.h"
#include "passes/rocket_plume.h"
#include "passes/decal.h"
#include "passes/mesh_vfx.h"
#endif

void RenderPassManager::init_mesh()
{
    const auto &config = _context->renderer;
    init_pass<GeometryPass>();
    init_pass<LightingPass>();
    init_pass<DebugDrawPass>();
    init_pass<TransparentPass>();
    init_pass<HoverOutlinePass>();
#if VKR_SHADOWS
    if (config.shadows)
    {
        init_pass<ShadowPass>();
        init_pass<PunctualShadowPass>();
    }
#endif
#if VKR_SSR
    if (config.ssr) init_pass<SSRPass>();
#endif
#if VKR_PLANET
    if (config.planets)
    {
        init_pass<SunDiskPass>();
        init_pass<PlanetPointsPass>();
        init_pass<PlanetRingsPass>();
        init_pass<OrbitPlotPass>();
    }
#endif
#if VKR_OCEAN
    if (config.ocean) init_pass<OceanPass>();
#endif
#if VKR_ATMOSPHERE
    if (config.atmosphere) init_pass<AtmospherePass>();
#endif
#if VKR_PARTICLES
    if (config.particles) init_pass<ParticlePass>();
#endif
#if VKR_EFFECTS
    if (config.effects)
    {
        init_pass<DecalPass>();
        init_pass<CloudPass>();
        init_pass<RocketPlumePass>();
        init_pass<MeshVfxPass>();
    }
#endif
}

RGImageHandle RenderPassManager::register_mesh(RenderGraph &graph, RGImageHandle hDraw, RGImageHandle hDepth)
{
    const VkExtent2D extent = _context->getDrawExtent();
    auto *swapchain = _context->getSwapchain();
    const auto &scene = _context->getSceneData();
    const auto &shadows = _context->shadowSettings;
    const auto hGBufferPosition = graph.import_gbuffer_position();
    const auto hGBufferNormal = graph.import_gbuffer_normal();
    const auto hGBufferAlbedo = graph.import_gbuffer_albedo();
    const auto hGBufferExtra = graph.import_gbuffer_extra();

    // Lighting binds a depth texture per cascade even with the shadows disabled.
    // RT-only mode still needs cascades for nearby planet receivers.
    const bool needShadowMaps = shadows.enabled && (shadows.mode != 2u || scene.rtParams.z > 0.5f);
    const uint32_t size = needShadowMaps ? _context->getShadowMapResolution() : 1u;
    const VkExtent2D shadowExtent{size, size};
    LightingPass::ShadowMaps maps;
    for (int i = 0; i < kShadowCascadeCount; ++i)
    {
        const std::string name = "shadow.cascade." + std::to_string(i);
        maps.cascades[i] = graph.create_depth_image(name.c_str(), shadowExtent, VK_FORMAT_D32_SFLOAT);
    }

#if VKR_SHADOWS
    VkExtent2D spotShadowExtent{0, 0};
    VkExtent2D pointShadowExtent{0, 0};
    if (shadows.enabled)
    {
        const uint32_t punctualMode = shadows.punctualMode;
        const bool punctualUseMaps = (punctualMode == 1u) || (punctualMode == 3u);
        const uint32_t requestedSpotShadowMaps = std::min<uint32_t>(scene.punctualShadowConfig.y, kMaxShadowedSpotLights);
        const uint32_t requestedPointShadowLights = std::min<uint32_t>(scene.punctualShadowConfig.z, kMaxShadowedPointLights);
        if (punctualUseMaps)
        {
            const uint32_t spotRes = std::clamp(shadows.spotShadowMapResolution, 128u, 8192u);
            const uint32_t pointRes = std::clamp(shadows.pointShadowMapResolution, 128u, 8192u);
            spotShadowExtent = VkExtent2D{spotRes, spotRes};
            pointShadowExtent = VkExtent2D{pointRes, pointRes};

            maps.spots.reserve(requestedSpotShadowMaps);
            for (uint32_t i = 0; i < requestedSpotShadowMaps; ++i)
            {
                std::string name = std::string("shadow.spot.") + std::to_string(i);
                maps.spots.push_back(graph.create_depth_image(name.c_str(), spotShadowExtent, VK_FORMAT_D32_SFLOAT));
            }

            const uint32_t pointFaceCount = requestedPointShadowLights * kPointShadowFaceCount;
            maps.points.reserve(pointFaceCount);
            for (uint32_t i = 0; i < requestedPointShadowLights; ++i)
            {
                for (uint32_t face = 0; face < kPointShadowFaceCount; ++face)
                {
                    std::string name = std::string("shadow.point.")
                                       + std::to_string(i)
                                       + "."
                                       + std::to_string(face);
                    maps.points.push_back(graph.create_depth_image(name.c_str(), pointShadowExtent, VK_FORMAT_D32_SFLOAT));
                }
            }
        }
    }
#endif

#if VKR_SHADOWS
    if (needShadowMaps)
    {
        if (auto *shadow = getPass<ShadowPass>())
        {
            shadow->register_graph(&graph, maps.cascades, shadowExtent);
        }
    }
    if (!maps.spots.empty() || !maps.points.empty())
    {
        if (auto *punctualShadow = getPass<PunctualShadowPass>())
        {
            punctualShadow->register_graph(
                &graph,
                maps.spots,
                maps.points,
                spotShadowExtent,
                pointShadowExtent);
        }
    }
#endif

    if (auto *geometry = getPass<GeometryPass>())
    {
        RGImageHandle hID = graph.import_id_buffer();
        geometry->register_graph(&graph, hGBufferPosition, hGBufferNormal, hGBufferAlbedo, hGBufferExtra, hID, hDepth);

        if (_context->picking)
            _context->picking->register_id_buffer_readback(graph, hID, extent, swapchain->swapchainExtent());
    }
#if VKR_EFFECTS
    if (auto *decal = getPass<DecalPass>())
    {
        decal->register_graph(&graph, hGBufferPosition, hGBufferNormal, hGBufferAlbedo);
    }
#endif

    CloudShadowMap cloudShadow{};
#if VKR_ATMOSPHERE
    if (auto *atmosphere = getPass<AtmospherePass>())
        cloudShadow = atmosphere->register_cloud_shadow(&graph);
#endif

    if (auto *lighting = getPass<LightingPass>())
    {
        lighting->register_graph(&graph, hDraw, hGBufferPosition, hGBufferNormal, hGBufferAlbedo, hGBufferExtra,
                                 maps, cloudShadow);
    }

#if VKR_PLANET
    if (auto *sunDisk = getPass<SunDiskPass>())
    {
        auto *tonemap = getPass<TonemapPass>();
        sunDisk->register_graph(&graph, hDraw, hDepth, tonemap ? tonemap->exposure() : 1.0f);
    }
    if (auto *points = getPass<PlanetPointsPass>())
        points->register_graph(&graph, hDraw, hDepth);
#endif

    RGImageHandle hdrTarget = hDraw;
#if VKR_SSR
    if (auto *ssr = getPass<SSRPass>(); ssr && _context->enableSSR)
    {
        RGImageDesc desc{};
        desc.name = "hdr.ssr";
        desc.format = swapchain->drawImage().imageFormat;
        desc.extent = extent;
        desc.usage = VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_STORAGE_BIT;
        hdrTarget = graph.create_image(desc);
        ssr->register_graph(&graph, hDraw, hGBufferPosition, hGBufferNormal, hGBufferAlbedo, hdrTarget);
    }
#endif

#if VKR_OCEAN
    if (auto *ocean = getPass<OceanPass>())
    {
        // Ocean updates G-buffer position for visible water so downstream volume bounds read the current surface.
        ocean->register_graph(&graph, hdrTarget, hDepth, hGBufferPosition, {}, cloudShadow);
    }
#endif

#if VKR_EFFECTS
    // Optional voxel volumetrics pass: reads hdrTarget + gbufferPosition and outputs a new HDR target.
    if (_context && _context->enableVolumetrics)
    {
        if (auto *clouds = getPass<CloudPass>())
        {
            hdrTarget = clouds->register_graph(&graph, hdrTarget, hGBufferPosition);
        }
    }

    // Optional analytic rocket plume pass: reads hdrTarget + gbufferPosition and outputs a new HDR target.
    if (_context && _context->enableRocketPlumes)
    {
        if (auto *plumes = getPass<RocketPlumePass>())
        {
            hdrTarget = plumes->register_graph(&graph, hdrTarget, hGBufferPosition);
        }
    }
#endif

#if VKR_PLANET
    auto *rings = getPass<PlanetRingsPass>();
    int atmosphere_ring = -1;
#if VKR_ATMOSPHERE
    if (_context->enableAtmosphere || _context->enablePlanetClouds)
    {
        if (auto *atmosphere = getPass<AtmospherePass>())
        {
            atmosphere_ring = rings ? rings->atmosphere_ring_slot() : -1;
            if (atmosphere_ring >= 0)
                rings->register_graph(&graph, hdrTarget, hDepth, atmosphere_ring, true);
            hdrTarget = atmosphere->register_graph(&graph, hdrTarget, hGBufferPosition);
        }
    }
#endif
    if (rings) rings->register_graph(&graph, hdrTarget, hDepth, atmosphere_ring, false);
#endif

#if VKR_PARTICLES
    if (auto *particles = getPass<ParticlePass>())
    {
        particles->register_graph(&graph, hdrTarget, hDepth, hGBufferPosition);
    }
#endif

#if VKR_EFFECTS
    if (auto *meshVfx = getPass<MeshVfxPass>())
    {
        meshVfx->register_graph(&graph, hdrTarget, hDepth);
    }
#endif

    if (auto *transparent = getPass<TransparentPass>())
    {
        transparent->register_graph(&graph, hdrTarget, hDepth);
    }

    if (auto *exposure = getPass<AutoExposurePass>())
        exposure->register_graph(&graph, hdrTarget, hGBufferPosition, hGBufferNormal);
    return hdrTarget;
}

void RenderPassManager::emit_debug_draw()
{
    if (auto *dd = _context->debug_draw; dd && dd->settings().enabled)
    {
        debug_draw_engine_layers(dd, _context->scene->get_world_origin(), _context,
                                 _context->scene, _context->picking, this);
    }
}

RGImageHandle RenderPassManager::register_overlays(RenderGraph &graph, RGImageHandle color, RGImageHandle depth)
{
    if (auto *outline = getPass<HoverOutlinePass>())
        color = outline->register_graph(&graph, color, depth);
#if VKR_PLANET
    if (auto *orbit = getPass<OrbitPlotPass>())
        orbit->register_graph(&graph, color, depth, false);
#endif
    if (auto *debug = getPass<DebugDrawPass>())
        debug->register_graph(&graph, color, depth, false);
    return color;
}
