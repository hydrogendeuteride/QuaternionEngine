#include "planet_system.h"
#include "planet_patch_helpers.h"

#include <core/context.h>
#include <core/util/logger.h>
#include <core/device/resource.h>
#include <core/frame/resources.h>
#include <core/types.h>
#include <core/assets/manager.h>
#include <render/materials.h>
#include <render/primitives.h>
#include <core/pipeline/sampler.h>
#include <scene/planet/cubesphere.h>
#include <scene/planet/planet_heightmap.h>
#include <scene/frustum_culling.h>
#include <scene/tangent_space.h>
#include <scene/vk_scene.h>

#include <glm/gtc/quaternion.hpp>
#include <orbitsim/coordinate_frames.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <numbers>
#include <unordered_map>
#include <unordered_set>

#include "device.h"

namespace
{
    glm::dquat zero_spin_orientation(const glm::dvec3 &axis)
    {
        const glm::dvec3 up{0.0, 1.0, 0.0};
        const double length = std::hypot(axis.x, axis.y, axis.z);
        orbitsim::State state{};
        state.spin.axis = length > 0.0 && std::isfinite(length) ? axis / length : up;
        const auto frame = orbitsim::make_body_fixed_frame(state);
        if (!frame)
        {
            return {1.0, 0.0, 0.0, 0.0};
        }

        const glm::dmat3 fixed_to_world(frame->ex_i, frame->ey_i, frame->ez_i);
        return glm::normalize(glm::quat_cast(fixed_to_world * planet::k_map_to_fixed));
    }

    using PatchKey = planet::PatchKey;
    using PatchKeySet = std::unordered_set<PatchKey, planet::PatchKeyHash>;
    using PatchLevelMap = std::unordered_map<PatchKey, uint32_t, planet::PatchKeyHash>;

    constexpr std::array<planet::CubeFace, 6> k_cube_faces{
        planet::CubeFace::PosX,
        planet::CubeFace::NegX,
        planet::CubeFace::PosY,
        planet::CubeFace::NegY,
        planet::CubeFace::PosZ,
        planet::CubeFace::NegZ,
    };

    PatchKey make_parent_key(const PatchKey &child)
    {
        return PatchKey{child.face, child.level - 1u, child.x >> 1u, child.y >> 1u};
    }

    void append_child_keys(const PatchKey &parent, std::vector<PatchKey> &out)
    {
        const uint32_t child_level = parent.level + 1u;
        const uint32_t child_x = parent.x * 2u;
        const uint32_t child_y = parent.y * 2u;

        out.push_back(PatchKey{parent.face, child_level, child_x + 0u, child_y + 0u});
        out.push_back(PatchKey{parent.face, child_level, child_x + 1u, child_y + 0u});
        out.push_back(PatchKey{parent.face, child_level, child_x + 0u, child_y + 1u});
        out.push_back(PatchKey{parent.face, child_level, child_x + 1u, child_y + 1u});
    }

    PatchKey child_on_leaf_path(const PatchKey &parent, const PatchKey &leaf)
    {
        const uint32_t child_level = parent.level + 1u;
        const uint32_t shift = leaf.level - child_level;
        const uint32_t child_x = parent.x * 2u + ((leaf.x >> shift) & 1u);
        const uint32_t child_y = parent.y * 2u + ((leaf.y >> shift) & 1u);
        return PatchKey{parent.face, child_level, child_x, child_y};
    }

    void append_pinned_patch_keys(uint32_t max_level, std::vector<PatchKey> &out)
    {
        for (planet::CubeFace face: k_cube_faces)
        {
            for (uint32_t level = 0u; level <= max_level; ++level)
            {
                const uint32_t tiles = 1u << level;
                for (uint32_t y = 0; y < tiles; ++y)
                {
                    for (uint32_t x = 0; x < tiles; ++x)
                    {
                        out.push_back(PatchKey{face, level, x, y});
                    }
                }
            }
        }
    }

    void append_required_split_groups_for_leaf(const PatchKey &leaf, std::vector<PatchKey> &out)
    {
        PatchKey current{leaf.face, 0u, 0u, 0u};
        while (current.level < leaf.level)
        {
            append_child_keys(current, out);
            current = child_on_leaf_path(current, leaf);
        }
    }

    void emit_cloud_deck(EngineContext &ctx, const PlanetSystem::PlanetBody &body, glm::vec3 center,
                         double diameter_px, uint32_t object_id, DrawContext &draw)
    {
        const bool active = ctx.atmosphere.bodyName == body.name;
        if (!ctx.textures || (active && !ctx.enablePlanetClouds)) return;

        const PlanetCloudDeck &deck = body.cloud_deck;
        const auto offset = ctx.scene->getMainCamera().world_position().relative_to(body.position);
        const auto relative = glm::conjugate(body.body_to_world) * offset;
        const double altitude = glm::length(relative / body.shape_scale()) - body.radius_m;
        // Blend out the photographic base while the resolved volume above it takes over.
        const double top = deck.base_m + deck.thickness_m;
        const float opacity = active ? float(glm::smoothstep(top, top + 4.0 * deck.thickness_m, altitude)) : 1.0f;
        if (opacity <= 0.0f || altitude <= deck.base_m) return;

        const bool high_res = diameter_px > 1.5 * PlanetSystem::k_lod_tier_dims[0];
        bool ready = high_res;
        for (size_t i = 0; i < body.cloud_faces.size(); ++i)
        {
            ctx.textures->markUsed(body.cloud_previews[i], ctx.frameIndex);
            if (high_res)
            {
                ctx.textures->markUsed(body.cloud_faces[i], ctx.frameIndex);
                ready &= ctx.textures->state(body.cloud_faces[i]) == TextureCache::EntryState::Resident;
            }
        }
        const float radius = static_cast<float>(body.radius_m + deck.base_m);
        draw.CloudDecks.push_back({glm::vec4(center, radius), glm::quat(body.body_to_world),
                                   float(body.polar_scale()), opacity, object_id,
                                   ready ? body.cloud_faces : body.cloud_previews});
    }

    uint32_t ocean_patch_index_count(uint32_t resolution)
    {
        if (resolution < 2u)
        {
            return 0u;
        }

        return (resolution - 1u) * (resolution - 1u) * 6u;
    }

    PatchLevelMap build_desired_max_levels(const std::vector<PatchKey> &desired_leaves)
    {
        PatchLevelMap desired_max_levels;
        desired_max_levels.reserve(desired_leaves.size() * 4u + 32u);

        for (const PatchKey &leaf: desired_leaves)
        {
            PatchKey current = leaf;
            while (true)
            {
                auto [it, inserted] = desired_max_levels.emplace(current, leaf.level);
                if (!inserted)
                {
                    it->second = std::max(it->second, leaf.level);
                }

                if (current.level == 0u)
                {
                    break;
                }
                current = make_parent_key(current);
            }
        }

        return desired_max_levels;
    }

    template<typename ReadyFn>
    bool all_children_ready(const PatchKey &parent, ReadyFn &&is_ready)
    {
        std::vector<PatchKey> children;
        children.reserve(4u);
        append_child_keys(parent, children);
        for (const PatchKey &child: children)
        {
            if (!is_ready(child))
            {
                return false;
            }
        }
        return true;
    }

    template<typename ReadyFn>
    std::vector<PatchKey> build_ready_render_cut(const std::vector<PatchKey> &desired_leaves, ReadyFn &&is_ready)
    {
        std::vector<PatchKey> render_keys;
        if (desired_leaves.empty())
        {
            return render_keys;
        }

        const PatchLevelMap desired_max_levels = build_desired_max_levels(desired_leaves);
        render_keys.reserve(k_cube_faces.size());
        for (planet::CubeFace face: k_cube_faces)
        {
            const PatchKey root{face, 0u, 0u, 0u};
            if (!desired_max_levels.contains(root) || !is_ready(root))
            {
                continue;
            }
            render_keys.push_back(root);
        }

        if (render_keys.empty())
        {
            return render_keys;
        }

        constexpr uint32_t k_max_balance_passes = 32u;
        for (uint32_t pass = 0u; pass < k_max_balance_passes; ++pass)
        {
            PatchKeySet render_set;
            render_set.reserve(render_keys.size() * 2u);
            uint32_t max_level_in_render = 0u;
            for (const PatchKey &key: render_keys)
            {
                render_set.insert(key);
                max_level_in_render = std::max(max_level_in_render, key.level);
            }

            bool changed = false;
            std::vector<PatchKey> next_render_cut;
            next_render_cut.reserve(render_keys.size() * 2u);
            for (const PatchKey &key: render_keys)
            {
                const auto desired_it = desired_max_levels.find(key);
                const bool wants_split = desired_it != desired_max_levels.end() && desired_it->second > key.level;
                const bool needs_balance =
                        planet_helpers::patch_needs_balance_split(key, render_set, max_level_in_render);

                if ((wants_split || needs_balance) && all_children_ready(key, is_ready))
                {
                    append_child_keys(key, next_render_cut);
                    changed = true;
                    continue;
                }

                next_render_cut.push_back(key);
            }

            render_keys = std::move(next_render_cut);
            if (!changed)
            {
                break;
            }
        }

        return render_keys;
    }
} // namespace

void PlanetSystem::init(EngineContext *context)
{
    _context = context;
    _ring_atlas.init(context);
    start_terrain_patch_workers();
}

void PlanetSystem::PlanetBody::set_temperature(double kelvin)
{
    // Same blackbody fit as shaders/blackbody.glsl, white-balanced to the Sun.
    const auto blackbody = [](double temperature) {
        const double t = std::clamp(temperature, 1000.0, 40000.0) * 0.01;
        const double r = t <= 66.0 ? 255.0 : 329.698727446 * std::pow(t - 60.0, -0.1332047592);
        const double g = t <= 66.0 ? 99.4708025861 * std::log(t) - 161.1195681661
                                   : 288.1221695283 * std::pow(t - 60.0, -0.0755148492);
        const double b = t >= 66.0 ? 255.0 : t <= 19.0 ? 0.0 : 138.5177312231 * std::log(t - 10.0) - 305.0447927307;
        return glm::pow(glm::clamp(glm::dvec3(r, g, b) / 255.0, 0.0, 1.0), glm::dvec3(2.2));
    };
    static const auto solar_white = blackbody(5772.0);
    const glm::dvec3 tint = blackbody(kelvin) / solar_white;
    stellar_color = glm::vec3(tint / glm::dot(tint, glm::dvec3(0.2126, 0.7152, 0.0722)));
    const double radius_solar = radius_m / 695700000.0;
    luminosity_solar = radius_solar * radius_solar * std::pow(kelvin / 5772.0, 4.0);
}

double PlanetSystem::PlanetBody::apparent_flux(double distance_m) const
{
    const double distance_ly = std::max(distance_m, radius_m) / LIGHT_YEAR_M;
    return luminosity_solar / (distance_ly * distance_ly);
}

void PlanetSystem::PlanetBody::set_spin_angle(double angle_rad)
{
    constexpr glm::dvec3 up{0.0, 1.0, 0.0};
    const double angle = std::isfinite(angle_rad) ? angle_rad : planet::k_default_spin_angle_rad;
    const double phase = std::remainder(angle, 2.0 * std::numbers::pi);
    body_to_world = zero_spin_to_world * glm::angleAxis(phase, up);
}

void PlanetSystem::assign_rings(PlanetBody &body, const PlanetRingDesc &rings)
{
    _ring_atlas.release(body.ring_slot);
    body.ring_slot = -1;
    body.ring_normal = glm::vec3(0.0f);
    body.ring_planet_albedo = 0.0f;
    if (!rings.enabled())
    {
        return;
    }

    body.ring_slot = _ring_atlas.acquire(rings, static_cast<uint32_t>(std::hash<std::string>{}(body.name)));
    if (body.ring_slot < 0)
    {
        Logger::warn("[PlanetSystem] No free ring slot for '{}' (max {}).", body.name, kMaxPlanetRings);
        return;
    }
    body.ring_normal = glm::normalize(rings.normal);
    body.ring_planet_albedo = rings.planet_albedo;
}

void PlanetSystem::set_earth_debug_tint_patches_by_lod(bool enabled)
{
    if (_earth_debug_tint_patches_by_lod == enabled)
    {
        return;
    }
    _earth_debug_tint_patches_by_lod = enabled;
    _earth_patch_cache_dirty = true;
}

void PlanetSystem::set_earth_patch_resolution(uint32_t resolution)
{
    const uint32_t clamped = std::max(2u, resolution);
    if (_earth_patch_resolution == clamped)
    {
        return;
    }

    _earth_patch_resolution = clamped;
    _earth_patch_cache_dirty = true;
}

void PlanetSystem::cleanup()
{
    stop_terrain_patch_workers();

    if (!_context)
    {
        return;
    }

    if (DeviceManager *device = _context->getDevice())
    {
        VK_CHECK(vkDeviceWaitIdle(device->device()));
    }

    TextureCache *textures = _context->textures;
    if (textures)
    {
        for (auto &kv: _terrain_states)
        {
            TerrainState &state = *kv.second;
            for (MaterialInstance &mat: state.face_materials)
            {
                if (mat.materialSet != VK_NULL_HANDLE)
                {
                    textures->unwatch(mat);
                }
            }
        }
    }

    if (_earth_patch_material_allocator_initialized)
    {
        if (DeviceManager *device = _context->getDevice())
        {
            _earth_patch_material_allocator.destroy_pools(device->device());
        }
        _earth_patch_material_allocator_initialized = false;
    }

    ResourceManager *rm = _context->getResources();
    if (rm)
    {
        for (auto &kv: _terrain_states)
        {
            TerrainState &state = *kv.second;
            for (TerrainPatch &p: state.patches)
            {
                if (p.vertex_buffer.buffer != VK_NULL_HANDLE)
                {
                    rm->destroy_buffer(p.vertex_buffer);
                    p.vertex_buffer = {};
                    p.vertex_buffer_address = 0;
                }
            }

            state.patch_lookup.clear();
            state.patch_lru.clear();
            state.patch_free.clear();
            state.patches.clear();
            state.current_render_cut.clear();

            if (state.material_constants_buffer.buffer != VK_NULL_HANDLE)
            {
                rm->destroy_buffer(state.material_constants_buffer);
                state.material_constants_buffer = {};
                state.material_constants_stride = 0;
            }

            if (state.patch_index_buffer.buffer != VK_NULL_HANDLE)
            {
                rm->destroy_buffer(state.patch_index_buffer);
                state.patch_index_buffer = {};
                state.patch_index_count = 0;
                state.patch_index_resolution = 0;
                state.patch_indices_cpu.clear();
                state.patch_indices_cpu_snapshot.reset();
            }
        }
    }

    if (_earth_patch_material_layout != VK_NULL_HANDLE)
    {
        if (DeviceManager *device = _context->getDevice())
        {
            vkDestroyDescriptorSetLayout(device->device(), _earth_patch_material_layout, nullptr);
        }
        _earth_patch_material_layout = VK_NULL_HANDLE;
    }

    _terrain_states.clear();

    _body_indices.clear();
    _bodies.clear();
    _ring_atlas.cleanup();
}

const PlanetSystem::PlanetBody *PlanetSystem::nearest_star(const WorldVec3 &position) const
{
    const PlanetBody *nearest = nullptr;
    double minimum = std::numeric_limits<double>::infinity();
    for (const auto &body : _bodies)
    {
        if (!body.stellar || !body.visible) continue;
        const auto offset = body.relative_to(position);
        const double distance_squared = glm::dot(offset, offset);
        if (distance_squared < minimum)
        {
            minimum = distance_squared;
            nearest = &body;
        }
    }
    return nearest;
}

PlanetSystem::PlanetBody *PlanetSystem::find_body_by_name(std::string_view name)
{
    auto it = _body_indices.find(std::string(name));
    return it == _body_indices.end() ? nullptr : &_bodies[it->second];
}

double PlanetSystem::PlanetBody::shape_radius_m(const glm::dvec3 &dir_world) const
{
    if (!(shape.flattening > 0.0f))
    {
        return radius_m;
    }
    const glm::dvec3 d = glm::conjugate(body_to_world) * dir_world;
    return planet::shape_radius(radius_m, polar_scale(), d.x, d.y, d.z);
}

double PlanetSystem::sample_terrain_displacement_m(const PlanetBody &body, const glm::dvec3 &dir_from_center) const
{
    // Flattening lowers the surface below the equatorial radius away from the equator.
    const double shape_offset = body.shape_radius_m(dir_from_center) - body.radius_m;
    if (!body.terrain || !(body.terrain_height_max_m > 0.0 || body.terrain_height_offset_m != 0.0))
    {
        return shape_offset;
    }

    const TerrainState *state = find_terrain_state(body.name);
    if (!state)
    {
        return shape_offset;
    }

    planet::CubeFace face = planet::CubeFace::PosX;
    double u01 = 0.0;
    double v01 = 0.0;
    const glm::dvec3 body_dir = glm::conjugate(body.body_to_world) * dir_from_center;
    if (!planet::cubesphere_direction_to_face_uv(body_dir, face, u01, v01))
    {
        return shape_offset;
    }

    const uint32_t face_index = static_cast<uint32_t>(face);
    if (face_index >= state->height_faces.size())
    {
        return shape_offset;
    }

    const planet::HeightFace &height_face = state->height_faces[face_index];
    if (height_face.width == 0 || height_face.height == 0 || height_face.texels.empty())
    {
        return shape_offset;
    }

    const float h01 = planet::sample_surface_height(height_face, static_cast<float>(u01), static_cast<float>(v01)).height;
    return shape_offset + body.terrain_height_offset_m + static_cast<double>(h01) * body.terrain_height_max_m;
}

bool PlanetSystem::terrain_ready(std::string_view name) const
{
    const auto *state = find_terrain_state(name);
    if (!state || state->current_render_cut.empty() || !_context || !_context->textures) return false;
    if (state->height_job.valid()) return false;
    const auto &leaves = state->quadtree.visible_leaves();
    if (leaves.empty()) return false;
    const PatchKeySet cut(state->current_render_cut.begin(), state->current_render_cut.end());
    for (auto key : leaves)
    {
        // A balancing split may refine the requested leaf. A coarser ancestor
        // in the current cut means its requested children are still loading.
        if (!is_terrain_patch_ready(*state, key)) return false;
        while (key.level > 0)
        {
            key = make_parent_key(key);
            if (cut.contains(key)) return false;
        }
    }
    if (state->lod_tier != state->target_tier) return false;
    for (const auto &map : state->map_tiers)
    {
        const auto &tier = map[state->lod_tier];
        for (auto handle : tier.handles)
            if (handle != TextureCache::InvalidHandle &&
                _context->textures->state(handle) != TextureCache::EntryState::Resident) return false;
    }
    return true;
}

const PlanetSystem::EarthDebugStats &PlanetSystem::terrain_debug_stats(std::string_view name) const
{
    const TerrainState *state = find_terrain_state(name);
    return state ? state->debug_stats : _empty_debug_stats;
}

const PlanetSystem::EarthDebugStats &PlanetSystem::earth_debug_stats() const
{
    const PlanetBody *body = find_terrain_body();
    return body ? terrain_debug_stats(body->name) : _empty_debug_stats;
}

uint32_t PlanetSystem::terrain_patch_resolution_for_body(const PlanetBody &body) const
{
    return std::max(2u, body.patch_resolution_override != 0u ? body.patch_resolution_override : _earth_patch_resolution);
}

float PlanetSystem::terrain_target_sse_for_body(const PlanetBody &body) const
{
    const float base_target = std::max(_earth_quadtree_settings.target_sse_px, 0.1f);
    return (body.target_sse_px_override > 0.0f) ? body.target_sse_px_override : base_target;
}

PlanetSystem::PlanetBody *PlanetSystem::create_mesh_planet(const MeshPlanetCreateInfo &info)
{
    if (info.name.empty() || find_body_by_name(info.name))
    {
        return nullptr;
    }

    PlanetBody body{};
    body.name = info.name;
    body.position = StellarPosition(info.center_world);
    body.zero_spin_to_world = zero_spin_orientation(info.spin_axis);
    body.set_spin_angle(info.spin_angle_rad);
    body.radius_m = info.radius_m;
    body.shape = info.shape;
    body.optics = info.optics;
    body.visible = info.visible;
    body.terrain = false;
    body.distance_lod = info.distance_lod;
    body.base_color = info.base_color;
    body.metallic = info.metallic;
    body.roughness = info.roughness;

    if (_context && _context->assets)
    {
        AssetManager *assets = _context->assets;
        const std::string asset_name = fmt::format("Planet_{}", info.name);
        const GLTFMetallic_Roughness::MaterialConstants mc =
                planet_helpers::make_planet_constants(info.base_color, info.metallic, info.roughness);

        body.material = assets->createMaterialFromConstants(asset_name, mc, MaterialPass::MainColor);

        std::vector<Vertex> verts;
        std::vector<uint32_t> inds;
        primitives::buildSphere(verts, inds,
                                static_cast<int>(std::max(3u, info.sectors)),
                                static_cast<int>(std::max(2u, info.stacks)));
        geom::generate_tangents(verts, inds);

        body.mesh = assets->createMesh(asset_name,
                                       std::span<Vertex>(verts),
                                       std::span<uint32_t>(inds),
                                       body.material);
        if (body.mesh)
        {
            for (GeoSurface &surface : body.mesh->surfaces)
            {
                surface.bounds.type = BoundsType::Sphere;
                surface.bounds.sphereRadius = std::max({
                    surface.bounds.extents.x,
                    surface.bounds.extents.y,
                    surface.bounds.extents.z,
                });
            }
        }
    }

    assign_rings(body, info.rings);
    _body_indices.emplace(body.name, _bodies.size());
    _bodies.push_back(std::move(body));
    return &_bodies.back();
}

PlanetSystem::PlanetBody *PlanetSystem::create_terrain_planet(const TerrainPlanetCreateInfo &info)
{
    if (info.name.empty() || find_body_by_name(info.name))
    {
        return nullptr;
    }
    if (!info.height_dir.empty() &&
        (!std::isfinite(info.height_offset_m) || info.height_offset_m <= -info.radius_m))
    {
        return nullptr;
    }

    PlanetBody body{};
    body.name = info.name;
    body.position = StellarPosition(info.center_world);
    body.zero_spin_to_world = zero_spin_orientation(info.spin_axis);
    body.set_spin_angle(info.spin_angle_rad);
    body.radius_m = info.radius_m;
    body.shape = info.shape;
    body.optics = info.optics;
    body.visible = info.visible;

    body.stream_height = info.stream_height;
    body.terrain = true;
    body.distance_lod = info.distance_lod;
    body.base_color = info.base_color;
    body.metallic = info.metallic;
    body.roughness = info.roughness;
    body.cloud_deck = info.cloud_deck;
    body.terrain_albedo_dir = info.albedo_dir;
    body.terrain_albedo_preview_dir = info.albedo_preview_dir;
    body.terrain_height_dir = info.height_dir;
    body.terrain_height_max_m = (!info.height_dir.empty()) ? std::max(0.0, info.height_max_m) : 0.0;
    body.terrain_height_offset_m = (!info.height_dir.empty()) ? info.height_offset_m : 0.0;
    body.terrain_detail_normal_dir = info.detail_normal_dir;
    body.terrain_detail_normal_strength = info.detail_normal_strength;
    body.terrain_cavity_dir = info.cavity_dir;
    body.terrain_cavity_strength = info.cavity_strength;
    body.terrain_enable_terminator_shadow = info.enable_terminator_shadow;
    body.patch_resolution_override = info.patch_resolution_override;
    body.target_sse_px_override = info.target_sse_px_override;
    body.terrain_emission_dir = info.emission_dir;
    body.emission_factor = info.emission_factor;
    body.terrain_specular_dir = info.specular_dir;
    body.specular_strength = info.specular_strength;
    body.specular_roughness = info.specular_roughness;
    body.rock_detail = info.rock_detail;
    body.relief_scale_m = info.relief_scale_m;
    body.relief_strength = info.relief_strength;
    body.plain_roughness_strength = info.plain_roughness_strength;

    if (_context && _context->assets)
    {
        AssetManager *assets = _context->assets;

        const std::string asset_name = fmt::format("Planet_{}_TerrainMaterial", info.name);
        const GLTFMetallic_Roughness::MaterialConstants mc =
                planet_helpers::make_planet_constants(info.base_color, info.metallic, info.roughness, info.emission_factor);
        body.material = assets->createMaterialFromConstants(asset_name, mc, MaterialPass::MainColor);

        if (_context->textures && _context->getSamplers() && !info.cloud_deck.albedo_dir.empty())
        {
            for (const auto face : k_cube_faces)
            {
                TextureCache::TextureKey key{};
                key.path = assets->assetPath(fmt::format("{}/{}.ktx2", info.cloud_deck.albedo_dir,
                                                        planet::cube_face_name(face)));
                key.srgb = true;
                const size_t i = static_cast<size_t>(face);
                const VkSampler sampler = _context->getSamplers()->linearClampEdge();
                body.cloud_faces[i] = _context->textures->request(key, sampler);
                key.maxDimension = lod_tier_dim(0, _context->textures->maxUploadDimension());
                body.cloud_previews[i] = _context->textures->request(key, sampler);
            }
        }

        if (_context->textures && _context->getSamplers() && !info.bathymetry_path.empty())
        {
            TextureCache::TextureKey key{};
            key.path = assets->assetPath(info.bathymetry_path);
            key.channels = TextureCache::TextureKey::ChannelsHint::R;
            std::error_code error;
            if (std::filesystem::is_regular_file(key.path, error))
            {
                body.bathymetry_handle = _context->textures->request(key, _context->getSamplers()->linearRepeatClampEdge());
            }
        }
    }

    assign_rings(body, info.rings);
    _body_indices.emplace(body.name, _bodies.size());
    _bodies.push_back(std::move(body));
    return &_bodies.back();
}

bool PlanetSystem::destroy_planet(std::string_view name)
{
    if (name.empty())
    {
        return false;
    }

    auto it = std::find_if(_bodies.begin(), _bodies.end(), [&](const PlanetBody &b) { return b.name == name; });
    if (it == _bodies.end())
    {
        return false;
    }

    // Clean up any terrain state for this planet (even if not currently marked as terrain).
    if (TerrainState *state = find_terrain_state(it->name))
    {
        clear_terrain_patch_cache(*state);
        clear_terrain_materials(*state);
        if (_context && state->material_constants_buffer.buffer != VK_NULL_HANDLE)
        {
            ResourceManager *rm = _context->getResources();
            FrameResources *frame = _context->currentFrame;
            const AllocatedBuffer buf = state->material_constants_buffer;
            if (rm)
            {
                if (frame)
                {
                    frame->_deletionQueue.push_function([rm, buf]() { rm->destroy_buffer(buf); });
                }
                else
                {
                    rm->destroy_buffer(buf);
                }
            }
            state->material_constants_buffer = {};
            state->material_constants_stride = 0;
        }

        if (_context && state->patch_index_buffer.buffer != VK_NULL_HANDLE)
        {
            ResourceManager *rm = _context->getResources();
            FrameResources *frame = _context->currentFrame;
            const AllocatedBuffer buf = state->patch_index_buffer;
            if (rm)
            {
                if (frame)
                {
                    frame->_deletionQueue.push_function([rm, buf]() { rm->destroy_buffer(buf); });
                }
                else
                {
                    rm->destroy_buffer(buf);
                }
            }
            state->patch_index_buffer = {};
            state->patch_index_count = 0;
            state->patch_index_resolution = 0;
            state->patch_indices_cpu.clear();
            state->patch_indices_cpu_snapshot.reset();
        }
    }
    _terrain_states.erase(std::string{name});

    if (it->terrain && _context && _context->assets)
    {
        _context->assets->removeMaterialBuffer(fmt::format("Planet_{}_TerrainMaterial", it->name),
                _context->currentFrame ? &_context->currentFrame->_deletionQueue : nullptr);
    }
    if (it->mesh && _context && _context->assets)
    {
        AssetManager *assets = _context->assets;
        if (_context->currentFrame)
        {
            assets->removeMeshDeferred(it->mesh->name, _context->currentFrame->_deletionQueue);
        }
        else
        {
            assets->removeMesh(it->mesh->name);
        }
    }

    _ring_atlas.release(it->ring_slot);
    _body_indices.erase(it->name);
    for (auto next = _bodies.erase(it); next != _bodies.end(); ++next)
        _body_indices[next->name] = static_cast<std::size_t>(next - _bodies.begin());
    return true;
}

void PlanetSystem::clear_planets(bool destroy_mesh_assets)
{
    if (destroy_mesh_assets && _context && _context->assets)
    {
        AssetManager *assets = _context->assets;
        for (const PlanetBody &b: _bodies)
        {
            if (b.terrain)
            {
                assets->removeMaterialBuffer(fmt::format("Planet_{}_TerrainMaterial", b.name),
                        _context->currentFrame ? &_context->currentFrame->_deletionQueue : nullptr);
            }
            if (!b.mesh) continue;
            if (_context->currentFrame)
            {
                assets->removeMeshDeferred(b.mesh->name, _context->currentFrame->_deletionQueue);
            }
            else
            {
                assets->removeMesh(b.mesh->name);
            }
        }
    }

    // Terrain patches can be very large; clear them even if we keep the
    // shared index/material resources around.
    for (auto &kv: _terrain_states)
    {
        TerrainState &state = *kv.second;
        clear_terrain_patch_cache(state);
        clear_terrain_materials(state);
        if (_context && state.material_constants_buffer.buffer != VK_NULL_HANDLE)
        {
            ResourceManager *rm = _context->getResources();
            FrameResources *frame = _context->currentFrame;
            const AllocatedBuffer buf = state.material_constants_buffer;
            if (rm)
            {
                if (frame)
                {
                    frame->_deletionQueue.push_function([rm, buf]() { rm->destroy_buffer(buf); });
                }
                else
                {
                    rm->destroy_buffer(buf);
                }
            }
            state.material_constants_buffer = {};
            state.material_constants_stride = 0;
        }

        if (_context && state.patch_index_buffer.buffer != VK_NULL_HANDLE)
        {
            ResourceManager *rm = _context->getResources();
            FrameResources *frame = _context->currentFrame;
            const AllocatedBuffer buf = state.patch_index_buffer;
            if (rm)
            {
                if (frame)
                {
                    frame->_deletionQueue.push_function([rm, buf]() { rm->destroy_buffer(buf); });
                }
                else
                {
                    rm->destroy_buffer(buf);
                }
            }
            state.patch_index_buffer = {};
            state.patch_index_count = 0;
            state.patch_index_resolution = 0;
            state.patch_indices_cpu.clear();
            state.patch_indices_cpu_snapshot.reset();
        }
    }
    _terrain_states.clear();

    _body_indices.clear();
    _bodies.clear();
    _ring_atlas.release_all();
}

bool PlanetSystem::set_planet_center(std::string_view name, const WorldVec3 &center_world)
{
    PlanetBody *b = find_body_by_name(name);
    if (!b) return false;
    b->position = StellarPosition(center_world);
    return true;
}

bool PlanetSystem::set_planet_spin(std::string_view name, double angle_rad)
{
    PlanetBody *body = find_body_by_name(name);
    if (!body || !std::isfinite(angle_rad)) return false;
    body->set_spin_angle(angle_rad);
    return true;
}

bool PlanetSystem::set_planet_radius(std::string_view name, double radius_m)
{
    PlanetBody *b = find_body_by_name(name);
    if (!b) return false;

    const double safe_radius = std::max(1.0, radius_m);
    if (b->radius_m == safe_radius) return true;

    b->radius_m = safe_radius;
    if (b->terrain)
    {
        if (TerrainState *state = find_terrain_state(b->name))
        {
            clear_terrain_patch_cache(*state);
            state->debug_stats = {};
        }
    }
    return true;
}

bool PlanetSystem::set_planet_visible(std::string_view name, bool visible)
{
    PlanetBody *b = find_body_by_name(name);
    if (!b) return false;
    b->visible = visible;
    return true;
}

bool PlanetSystem::set_planet_terrain(std::string_view name, bool terrain)
{
    PlanetBody *target = find_body_by_name(name);
    if (!target) return false;

    if (target->terrain == terrain)
    {
        return true;
    }

    target->terrain = terrain;
    if (terrain)
    {
        if (TerrainState *state = get_or_create_terrain_state(target->name))
        {
            state->patch_cache_dirty = true;
        }
    }
    else
    {
        if (TerrainState *state = find_terrain_state(target->name))
        {
            clear_terrain_patch_cache(*state);
            clear_terrain_materials(*state);
            state->debug_stats = {};
        }
    }
    return true;
}

PlanetSystem::PlanetBody *PlanetSystem::find_terrain_body()
{
    auto it = std::find_if(_bodies.begin(), _bodies.end(),
                           [](const PlanetBody &b) { return b.terrain; });
    return it != _bodies.end() ? &(*it) : nullptr;
}

const PlanetSystem::PlanetBody *PlanetSystem::find_terrain_body() const
{
    auto it = std::find_if(_bodies.begin(), _bodies.end(),
                           [](const PlanetBody &b) { return b.terrain; });
    return it != _bodies.end() ? &(*it) : nullptr;
}

void PlanetSystem::update_and_emit(const SceneManager &scene, DrawContext &draw_context)
{
    if (!_enabled || !_context)
    {
        return;
    }

    const auto &render_origin = scene.render_origin();
    const auto &scene_data = scene.getSceneData();
    const WorldVec3 camera_local = scene.getMainCamera().world_position().relative_to(render_origin);
    const glm::dmat3 world_to_view(scene_data.view);
    const auto frustum = scene::frustum::extract_clip_planes(scene_data.viewproj);
    const double focal_px = std::abs(scene_data.proj[1][1]) * _context->getDrawExtent().height * 0.5;
    const double near_z = scene_data.proj[3][2];
    const PlanetBody *sun = scene_data.sunPositionRadius.w > 0.0f
            ? find_body_by_name(scene.getSunlightBody()) : nullptr;
    std::vector<double> diameters(_bodies.size(), INFINITY);

    for (size_t i = 0; i < _bodies.size(); ++i)
    {
        PlanetBody &body = _bodies[i];
        body.sky_visible = body.in_view() && !body.distance_lod;
        if (!body.distance_lod || !body.in_view())
        {
            continue;
        }

        if (body.stream_height && glm::distance(body.center_world(), scene.getMainCamera().position_world) < 32.0 * ASTRONOMICAL_UNIT_M)
        {
            if (auto *state = get_or_create_terrain_state(body.name))
                ensure_terrain_height_maps(*state, body);
        }
        const glm::vec3 center_local(body.position.relative_to(render_origin));
        const double cloud_top = body.cloud_deck.albedo_dir.empty() ? 0.0
                : body.cloud_deck.base_m + body.cloud_deck.thickness_m;
        if (!scene::frustum::intersects_sphere(frustum, center_local, static_cast<float>(body.radius_m + cloud_top)))
        {
            diameters[i] = 0.0;
            continue;
        }
        const glm::dvec3 to_body = body.position.relative_to(render_origin) - camera_local;
        const glm::dvec3 view_center = world_to_view * to_body;
        const double depth = -view_center.z;
        const double distance = glm::length(to_body);
        // Angular size keeps the display stage stable as the camera turns.
        const double diameter_px = 2.0 * focal_px * body.radius_m / std::max(distance, near_z);
        diameters[i] = diameter_px;
        body.sky_visible = diameter_px > 2.0;
        if (diameter_px < 4.0 && depth > near_z + body.radius_m)
        {
            const glm::vec3 ndc{
                view_center.x * scene_data.proj[0][0] / depth,
                view_center.y * scene_data.proj[1][1] / depth,
                near_z / (depth - body.radius_m),
            };
            // Fade the faintest points and use the same cutoff for their cursor targets.
            constexpr float min_flux = 0.001f;
            glm::vec3 radiance{};
            if (body.stellar)
            {
                const double flux = std::min(8.0, body.apparent_flux(distance));
                radiance = body.stellar_color * static_cast<float>(flux * (1.0 - glm::smoothstep(1.0, 4.0, diameter_px)));
            }
            else
            {
                const PlanetBody *host = body.host_star.empty() ? sun : find_body_by_name(body.host_star);
                glm::dvec3 sun_dir = -glm::dvec3(scene_data.sunlightDirection);
                glm::vec3 light = scene.getSunlightColor() * scene.getSunlightIntensity();
                double incident_flux = 0.25 * diameter_px * diameter_px;
                if (host)
                {
                    const glm::dvec3 to_sun = host->position.relative_to(body.position);
                    const double sun_distance = glm::length(to_sun);
                    if (sun_distance > 0.0) sun_dir = to_sun / sun_distance;
                    // Reflected/star flux ratio is Ag * phase * (planet radius / orbital distance)^2.
                    // Evaluate the host flux at the planet-to-observer distance, also valid up close.
                    const double ratio = body.radius_m / std::max(sun_distance, host->radius_m);
                    incident_flux = host->apparent_flux(distance) * ratio * ratio;
                    light = host->stellar_color;
                    const glm::dvec3 to_host = host->position.relative_to(render_origin) - camera_local;
                    const double host_distance = glm::length(to_host);
                    if (diameter_px <= 2.0 && host_distance > host->radius_m && glm::dot(to_body, to_host) > 0.0)
                    {
                        const double separation = focal_px * glm::length(glm::cross(to_body / distance, to_host / host_distance));
                        const double stellar_radius_px = focal_px * host->radius_m / host_distance;
                        incident_flux *= glm::smoothstep(stellar_radius_px + 1.5, stellar_radius_px + 3.5, separation);
                    }
                }
                const double phase_cos = std::clamp(glm::dot(-to_body / distance, sun_dir), -1.0, 1.0);
                const double angle = std::acos(phase_cos);
                const double phase = std::max(0.0, (std::sin(angle) + (std::numbers::pi - angle) * phase_cos) / std::numbers::pi);
                const double weight = 1.0 - glm::smoothstep(2.0, 4.0, diameter_px);
                const bool textured = !body.terrain_albedo_dir.empty() || !body.terrain_albedo_preview_dir.empty();
                const auto albedo = body.optics.albedo != glm::vec3(0.0f) ? body.optics.albedo
                        : glm::vec3(body.base_color) * (textured ? 0.30f : 1.0f);
                radiance = albedo * light * static_cast<float>(weight * std::min(8.0, phase * incident_flux));
            }
            const float brightness = glm::dot(radiance, glm::vec3(0.2126f, 0.7152f, 0.0722f));
            if (brightness > min_flux)
            {
                body.sky_visible = true;
                // HDR calibration for an unresolved solar twin at one light-year, shared by reflected light.
                constexpr float point_intensity = 16.0f;
                const float fade = glm::smoothstep(min_flux, 3.0f * min_flux, brightness);
                draw_context.PlanetPoints.push_back({ndc, radiance * (point_intensity * fade)});
            }
        }
    }

    // Terrain bodies: quadtree patches (each terrain planet has independent cache/state).
    {
        using Clock = std::chrono::steady_clock;

        if (_earth_patch_cache_dirty)
        {
            clear_all_terrain_patch_caches();
            _earth_patch_cache_dirty = false;
        }

        const VkExtent2D logical_extent = _context->getLogicalRenderExtent();

        for (size_t i = 0; i < _bodies.size(); ++i)
        {
            PlanetBody &body = _bodies[i];
            const double diameter_px = diameters[i];
            if (body.stream_height && glm::distance(body.center_world(), scene.getMainCamera().position_world) > 64.0 * ASTRONOMICAL_UNIT_M)
            {
                if (auto *state = find_terrain_state(body.name); state && !state->bound_height_dir.empty() &&
                    (!state->height_job.valid() || state->height_job.wait_for(std::chrono::seconds(0)) == std::future_status::ready))
                {
                    clear_terrain_patch_cache(*state);
                    clear_terrain_materials(*state);
                    state->height_job = {};
                    state->requested_height_dir.clear();
                    state->bound_height_dir.clear();
                    state->height_faces = {};
                    state->height_faces_snapshot.reset();
                    state->debug_stats = {};
                }
            }
            if (!body.terrain || !body.in_view() || !body.material || diameter_px <= 2.0)
            {
                continue;
            }

            TerrainState *state = get_or_create_terrain_state(body.name);
            if (!state)
            {
                continue;
            }

            if (state->patch_cache_dirty)
            {
                clear_terrain_patch_cache(*state);
                state->patch_cache_dirty = false;
            }

            const uint32_t effective_patch_resolution = terrain_patch_resolution_for_body(body);
            const float effective_target_sse_px = terrain_target_sse_for_body(body);
            state->effective_patch_resolution = effective_patch_resolution;
            state->effective_target_sse_px = effective_target_sse_px;
            ensure_terrain_patch_index_buffer(*state, effective_patch_resolution);

            const Clock::time_point t0 = Clock::now();

            ensure_terrain_height_maps(*state, body);

            planet::PlanetQuadtree::Settings effective_quadtree_settings = _earth_quadtree_settings;
            effective_quadtree_settings.target_sse_px = effective_target_sse_px;
            state->quadtree.set_settings(effective_quadtree_settings);

            const Clock::time_point t_q0 = Clock::now();
            const WorldVec3 center_local = body.position.relative_to(render_origin);
            state->quadtree.update(center_local,
                                   body.body_to_world,
                                   body.radius_m,
                                   body.terrain_height_offset_m,
                                   body.terrain_height_offset_m + body.terrain_height_max_m,
                                   camera_local,
                                   WorldVec3(0.0),
                                   scene.getSceneData(),
                                   logical_extent,
                                   effective_patch_resolution,
                                   &state->height_faces,
                                   body.polar_scale());
            const Clock::time_point t_q1 = Clock::now();

            const glm::vec3 body_center_local(center_local);
            // Ground texels keep growing while descending even after the disk fills the screen.
            const double surface_distance = std::max(glm::distance(camera_local, center_local) - body.radius_m, near_z);
            const double texture_pixels = 2.0 * focal_px * body.radius_m / surface_distance;
            ensure_terrain_face_materials(*state, body, texture_pixels);
            const bool ocean_enabled = _context->renderer.ocean && !body.terrain_specular_dir.empty() &&
                                       body.specular_strength > 0.0f;
            if (_context->textures)
            {
                if (ocean_enabled && body.bathymetry_handle != TextureCache::InvalidHandle)
                {
                    _context->textures->markUsed(body.bathymetry_handle, _context->frameIndex);
                }
                for (const MaterialInstance &mat: state->face_materials)
                {
                    if (mat.materialSet != VK_NULL_HANDLE)
                    {
                        _context->textures->markMaterialUsed(mat, _context->frameIndex);
                    }
                }
            }

            size_t desired_capacity =
                    static_cast<size_t>(state->patches.size()) +
                    static_cast<size_t>(_earth_patch_create_budget_per_frame) +
                    32u;
            if (_earth_patch_cache_max != 0)
            {
                desired_capacity = std::max(
                    desired_capacity,
                    static_cast<size_t>(_earth_patch_cache_max) +
                    static_cast<size_t>(_earth_patch_create_budget_per_frame) +
                    32u);
            }
            if (state->patches.capacity() < desired_capacity)
            {
                state->patches.reserve(desired_capacity);
            }

            uint32_t created_patches = 0;
            double ms_patch_create = 0.0;
            const uint32_t max_create = _earth_patch_create_budget_per_frame;
            const double max_create_ms =
                    (_earth_patch_create_budget_ms > 0.0f) ? static_cast<double>(_earth_patch_create_budget_ms) : 0.0;
            const uint32_t frame_index = ++state->patch_frame_stamp;

            const Clock::time_point t_emit0 = Clock::now();

            pump_completed_terrain_patch_builds(*state,
                                                body.name,
                                                created_patches,
                                                ms_patch_create,
                                                max_create,
                                                max_create_ms);

            const std::vector<planet::PatchKey> &desired_leaves = state->quadtree.visible_leaves();
            PatchKeySet create_seen;
            std::vector<planet::PatchKey> create_queue;
            create_seen.reserve(desired_leaves.size() * 8u + 160u);
            create_queue.reserve(desired_leaves.size() * 8u + 160u);

            auto enqueue_patch = [&](const planet::PatchKey &key) {
                if (create_seen.emplace(key).second)
                {
                    create_queue.push_back(key);
                }
            };

            std::vector<planet::PatchKey> scratch_keys;
            scratch_keys.reserve(32u);
            append_pinned_patch_keys(body.distance_lod ? 0u : k_pinned_patch_level, scratch_keys);
            for (const planet::PatchKey &key: scratch_keys)
            {
                enqueue_patch(key);
            }

            for (const planet::PatchKey &leaf: desired_leaves)
            {
                scratch_keys.clear();
                append_required_split_groups_for_leaf(leaf, scratch_keys);
                for (const planet::PatchKey &key: scratch_keys)
                {
                    enqueue_patch(key);
                }
            }

            std::sort(create_queue.begin(), create_queue.end(),
                      [](const planet::PatchKey &a, const planet::PatchKey &b) {
                          if (a.level != b.level) return a.level < b.level;
                          if (a.face != b.face) return a.face < b.face;
                          if (a.x != b.x) return a.x < b.x;
                          return a.y < b.y;
                      });

            for (const planet::PatchKey &k: create_queue)
            {
                if (is_terrain_patch_ready(*state, k))
                {
                    continue;
                }
                request_terrain_patch_build(*state, body, k, frame_index, 0u);
            }

            const std::vector<planet::PatchKey> render_keys =
                    build_ready_render_cut(desired_leaves,
                                           [&](const planet::PatchKey &key) { return is_terrain_patch_ready(*state, key); });
            state->current_render_cut = render_keys;

            PatchKeySet render_set;
            render_set.reserve(render_keys.size() * 2u);
            uint32_t max_level_in_render = 0u;
            for (const planet::PatchKey &key: render_keys)
            {
                render_set.insert(key);
                max_level_in_render = std::max(max_level_in_render, key.level);
            }

            std::unordered_map<planet::PatchKey, uint8_t, planet::PatchKeyHash> edge_stitch_masks;
            edge_stitch_masks.reserve(render_keys.size());
            for (const planet::PatchKey &key: render_keys)
            {
                const uint8_t mask = planet_helpers::compute_patch_edge_stitch_mask(key, render_set, max_level_in_render);
                if (mask != 0u)
                {
                    edge_stitch_masks.emplace(key, mask);
                }
            }

            auto stitch_mask_for = [&](const planet::PatchKey &key) -> uint8_t {
                auto it = edge_stitch_masks.find(key);
                return (it != edge_stitch_masks.end()) ? it->second : 0u;
            };

            std::vector<uint32_t> ready_patch_indices;
            ready_patch_indices.reserve(render_keys.size());

            for (const planet::PatchKey &k: render_keys)
            {
                const uint8_t stitch_mask = stitch_mask_for(k);
                TerrainPatch *patch = find_terrain_patch(*state, k);
                if (!patch)
                {
                    request_terrain_patch_build(*state, body, k, frame_index, stitch_mask);
                    continue;
                }

                if (patch->edge_stitch_mask != stitch_mask)
                {
                    request_terrain_patch_build(*state, body, k, frame_index, stitch_mask);
                }

                if (patch->state != TerrainPatchState::Ready ||
                    patch->vertex_buffer.buffer == VK_NULL_HANDLE ||
                    patch->vertex_buffer_address == 0)
                {
                    continue;
                }

                patch->last_used_frame = frame_index;
                state->patch_lru.splice(state->patch_lru.begin(), state->patch_lru, patch->lru_it); {
                    const uint32_t idx = static_cast<uint32_t>(patch - state->patches.data());
                    ready_patch_indices.push_back(idx);
                }
            }

            const uint32_t first_patch_id = draw_context.nextID;
            for (uint32_t idx: ready_patch_indices)
            {
                if (idx >= state->patches.size())
                {
                    continue;
                }

                TerrainPatch &patch = state->patches[idx];
                if (patch.state != TerrainPatchState::Ready ||
                    patch.vertex_buffer.buffer == VK_NULL_HANDLE ||
                    patch.vertex_buffer_address == 0 ||
                    state->patch_index_buffer.buffer == VK_NULL_HANDLE ||
                    state->patch_index_count == 0)
                {
                    continue;
                }

                const uint32_t face_index = static_cast<uint32_t>(patch.key.face);
                if (face_index >= state->face_materials.size())
                {
                    continue;
                }
                MaterialInstance *material = &state->face_materials[face_index];
                if (material->materialSet == VK_NULL_HANDLE || material->pipeline == nullptr)
                {
                    continue;
                }

                // Patches are built on the equatorial sphere; the body-frame scale makes the ellipsoid.
                const glm::dvec3 shape_scale = body.shape_scale();
                const WorldVec3 patch_center =
                        center_local + (body.body_to_world * (shape_scale * patch.patch_center_dir)) * body.radius_m;
                const glm::vec3 patch_center_local(patch_center);
                const glm::mat4 transform = make_trs_matrix(patch_center_local, glm::quat(body.body_to_world),
                                                            glm::vec3(shape_scale));

                Bounds b{};
                b.origin = patch.bounds_origin;
                b.extents = patch.bounds_extents;
                b.sphereRadius = patch.bounds_sphere_radius;
                b.type = patch.pick_bvh ? BoundsType::Mesh : BoundsType::Box;

                RenderObject obj{};
                obj.indexCount = state->patch_index_count;
                obj.firstIndex = 0;
                obj.indexBuffer = state->patch_index_buffer.buffer;
                obj.vertexBuffer = patch.vertex_buffer.buffer;
                obj.vertexBufferAddress = patch.vertex_buffer_address;
                obj.material = material;
                obj.bounds = b;
                obj.transform = transform;
                obj.planet_center_local = body_center_local;
                // Planet terrain patches are not meaningful RT occluders; skip BLAS/TLAS builds.
                obj.sourceMesh = nullptr;
                obj.pickBVH = patch.pick_bvh.get();
                obj.surfaceIndex = 0;
                obj.objectID = draw_context.nextID++;
                obj.ownerType = RenderObject::OwnerType::MeshInstance;
                obj.ownerName = body.name;

                draw_context.OpaqueSurfaces.push_back(obj);

                if (ocean_enabled)
                {
                    OceanRenderObject ocean{};
                    ocean.surface = obj;
                    // The inward-facing crack skirts are not water surfaces.
                    const uint32_t ocean_index_count = ocean_patch_index_count(state->patch_index_resolution);
                    if (ocean_index_count > 0u)
                    {
                        ocean.surface.indexCount = std::min(ocean_index_count, state->patch_index_count);
                    }
                    ocean.body_center_local = body_center_local;
                    ocean.sea_level_radius = static_cast<float>(body.radius_m + body.terrain_height_offset_m);
                    ocean.bathymetry_handle = body.bathymetry_handle;
                    draw_context.OceanSurfaces.push_back(ocean);
                }
            }
            if (!body.cloud_deck.albedo_dir.empty())
            {
                const uint32_t id = draw_context.nextID > first_patch_id ? first_patch_id : 0u;
                emit_cloud_deck(*_context, body, body_center_local, diameter_px, id, draw_context);
            }
            const Clock::time_point t_emit1 = Clock::now();

            trim_terrain_patch_cache(*state);

            const uint32_t visible_patches = static_cast<uint32_t>(state->quadtree.visible_leaves().size());
            const uint32_t n = effective_patch_resolution;
            const uint32_t patch_tris = (n >= 2u) ? (2u * (n - 1u) * (n + 3u)) : 0u;
            const uint32_t estimated_tris = patch_tris * visible_patches;

            state->debug_stats = {};
            state->debug_stats.quadtree = state->quadtree.stats();
            state->debug_stats.visible_patches = visible_patches;
            state->debug_stats.rendered_patches = static_cast<uint32_t>(ready_patch_indices.size());
            state->debug_stats.created_patches = created_patches;
            state->debug_stats.patch_cache_size = static_cast<uint32_t>(state->patch_lookup.size());
            state->debug_stats.estimated_triangles = estimated_tris;
            state->debug_stats.ms_quadtree = static_cast<float>(std::chrono::duration<double, std::milli>(t_q1 - t_q0).
                count());
            state->debug_stats.ms_patch_create = static_cast<float>(ms_patch_create);
            const double ms_emit_total = std::chrono::duration<double, std::milli>(t_emit1 - t_emit0).count();
            state->debug_stats.ms_emit = static_cast<float>(std::max(0.0, ms_emit_total - ms_patch_create));
            state->debug_stats.ms_total = static_cast<float>(std::chrono::duration<double, std::milli>(
                Clock::now() - t0).count());
        }
    }

    for (size_t i = 0; i < _bodies.size(); ++i)
    {
        PlanetBody &b = _bodies[i];
        if (b.terrain || !b.in_view() || !b.mesh || b.mesh->surfaces.empty() ||
            b.name == scene.getSunlightBody() || diameters[i] <= 2.0)
        {
            continue;
        }

        const glm::vec3 t_local = glm::vec3(b.position.relative_to(render_origin));
        const float radius = static_cast<float>(b.radius_m);
        const float sphere_weight = glm::smoothstep(2.0f, 4.0f, static_cast<float>(diameters[i]));
        if (sphere_weight <= 0.0f)
        {
            continue;
        }
        const float r = radius * std::sqrt(sphere_weight);
        // Keep the physical bounds even while the visible sphere fades in.
        const float bounds_scale = sphere_weight < 1.0f ? std::nextafter(radius / r, INFINITY) : 1.0f;
        glm::vec3 s = glm::vec3(r * 2.0f); // primitive sphere radius is 0.5
        s.y *= static_cast<float>(b.polar_scale());
        const glm::mat4 transform = make_trs_matrix(t_local, glm::quat(b.body_to_world), s);

        uint32_t surface_index = 0;
        for (const GeoSurface &surf: b.mesh->surfaces)
        {
            RenderObject obj{};
            obj.indexCount = surf.count;
            obj.firstIndex = surf.startIndex;
            obj.indexBuffer = b.mesh->meshBuffers.indexBuffer.buffer;
            obj.vertexBuffer = b.mesh->meshBuffers.vertexBuffer.buffer;
            obj.vertexBufferAddress = b.mesh->meshBuffers.vertexBufferAddress;
            obj.material = surf.material ? &surf.material->data : nullptr;
            obj.bounds = surf.bounds;
            obj.bounds.sphereRadius *= bounds_scale;
            obj.transform = transform;
            obj.planet_center_local = t_local;
            obj.sourceMesh = b.mesh.get();
            obj.surfaceIndex = surface_index++;
            obj.objectID = draw_context.nextID++;
            obj.ownerType = RenderObject::OwnerType::MeshInstance;
            obj.ownerName = b.name;

            if (obj.material && obj.material->passType == MaterialPass::Transparent)
            {
                draw_context.TransparentSurfaces.push_back(obj);
            }
            else if (obj.material && obj.material->passType == MaterialPass::MeshVFX)
            {
                draw_context.MeshVfxSurfaces.push_back(obj);
            }
            else
            {
                draw_context.OpaqueSurfaces.push_back(obj);
            }
        }
    }
}
