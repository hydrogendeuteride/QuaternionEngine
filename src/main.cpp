#include "core/engine.h"
#include "core/game_api.h"
#include "core/util/logger.h"

#include <stdexcept>

#if VKR_MESH
static void open_scene(VulkanEngine &engine, const char *model)
{
    GameAPI::Engine api(&engine);
    GameAPI::OrbitCameraSettings orbit;
    orbit.target.type = GameAPI::CameraTargetType::WorldPoint;
    orbit.distance = 4.0;

    if (model)
    {
        if (!api.add_gltf_instance("Model", model))
            throw std::runtime_error("Could not load the glTF model");
    }
#if VKR_PLANET
    else
    {
        GameAPI::PlanetTerrain planet;
        planet.name = "Planet";
        planet.radius_m = 6371000.0;
        planet.base_color = {0.24f, 0.13f, 0.065f, 1.0f};
        const double r = planet.radius_m;
        planet.rings.normal = glm::normalize(glm::vec3(-0.23f, 1.0f, 0.33f));
        planet.rings.bands = {
            {1.25 * r, 1.52 * r, 0.03f, 0.25f, {0.60f, 0.49f, 0.37f}, 0.1f, 0.6f},
            {1.52 * r, 1.91 * r, 0.65f, 1.7f, {0.87f, 0.75f, 0.59f}, 0.05f, 0.8f},
            {1.97 * r, 2.28 * r, 0.7f, 0.25f, {0.71f, 0.66f, 0.58f}, 0.1f, 0.5f},
        };
        if (!api.add_planet_terrain(planet))
            throw std::runtime_error("Could not initialize planet terrain");
        orbit.distance = 4.1 * r;
#if VKR_ATMOSPHERE
        api.set_atmosphere_enabled(true);
#endif
    }
#else
    else if (!api.add_primitive_instance("Sphere", GameAPI::PrimitiveType::Sphere))
        throw std::runtime_error("Could not initialize sphere");
#endif

    api.set_plain_background(true, glm::vec3(0.002f, 0.003f, 0.007f));
    api.set_sunlight_direction(glm::normalize(glm::vec3(-0.8f, -0.6f, -0.5f)));
    api.set_sunlight_color(glm::vec3(1.0f), 3.0f);
    api.set_camera_position(glm::dvec3(0.0, 0.0, orbit.distance));
    api.set_orbit_camera_settings(orbit);
    api.set_camera_mode(GameAPI::CameraMode::Orbit);
}
#endif

int main(int argc, char **argv)
{
    Logger::init();
    VulkanEngine engine;
    int result = 0;
    try
    {
        engine.init(false, SwapchainManager::Output::Auto, "QuaternionEngine",
                    {.particles = false, .effects = false});
#if VKR_MESH
        open_scene(engine, argc > 1 ? argv[1] : nullptr);
#endif
        engine.run();
    }
    catch (const std::exception &error)
    {
        Logger::error("{}", error.what());
        result = 1;
    }
    engine.cleanup();
    Logger::shutdown();
    return result;
}
