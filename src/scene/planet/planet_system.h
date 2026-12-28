#pragma once

#include <core/stellar_position.h>
#include <core/types.h>
#include <core/world.h>
#include <core/descriptor/descriptors.h>
#include <scene/planet/planet_frame.h>
#include <scene/planet/planet_heightmap.h>
#include <scene/planet/planet_quadtree.h>
#include <scene/planet/planet_ring_atlas.h>
#include <scene/planet/planet_shape.h>
#include <scene/planet/planet_optics.h>

#include <cstdint>
#include <array>
#include <condition_variable>
#include <deque>
#include <future>
#include <list>
#include <memory>
#include <mutex>
#include <string>
#include <string_view>
#include <thread>
#include <unordered_map>
#include <vector>

class EngineContext;
class SceneManager;
struct DrawContext;
struct MeshAsset;
struct MeshBVH;
struct GLTFMaterial;

class PlanetSystem
{
public:
    // Distance-LOD texture tiers as per-request max upload dimension (0 = global cap).
    static constexpr uint32_t k_lod_tier_count = 3u;
    static constexpr std::array<uint32_t, k_lod_tier_count> k_lod_tier_dims{256u, 1024u, 0u};

    // Tier dimension as a TextureKey::maxDimension; tiers at or above the global cap share its key.
    static constexpr uint32_t lod_tier_dim(uint32_t tier, uint32_t global_cap)
    {
        const uint32_t dim = k_lod_tier_dims[tier];
        return (global_cap > 0 && dim >= global_cap) ? 0u : dim;
    }

    struct MeshPlanetCreateInfo
    {
        std::string name;
        WorldVec3 center_world{0.0, 0.0, 0.0};
        double radius_m = 1.0;
        bool visible = true;

        // Simple PBR constants (uses engine default white/flat/black textures).
        glm::vec4 base_color{1.0f, 1.0f, 1.0f, 1.0f};
        float metallic = 0.0f;
        float roughness = 1.0f;

        // Sphere tessellation (only used when generating a new mesh).
        uint32_t sectors = 48;
        uint32_t stacks = 24;
        bool distance_lod = false;
        PlanetRingDesc rings{};
        PlanetShape shape{};
        PlanetOptics optics{};
        glm::dvec3 spin_axis{0.0, 1.0, 0.0};
        double spin_angle_rad{planet::k_default_spin_angle_rad};
    };

    struct TerrainPlanetCreateInfo
    {
        bool stream_height{false};
        std::string name;
        WorldVec3 center_world{0.0, 0.0, 0.0};
        double radius_m = 1.0;
        bool visible = true;
        bool distance_lod = false;
        PlanetRingDesc rings{};
        PlanetShape shape{};
        PlanetOptics optics{};
        glm::dvec3 spin_axis{0.0, 1.0, 0.0};
        double spin_angle_rad{planet::k_default_spin_angle_rad};

        // Simple PBR constants (uses engine default white/flat/black textures).
        glm::vec4 base_color{1.0f, 1.0f, 1.0f, 1.0f};
        float metallic = 0.0f;
        float roughness = 1.0f;

        // Optional terrain texture root (relative to assets/). If empty, terrain
        // uses fallback textures.
        std::string albedo_dir;
        // Optional low-res albedo kept resident for distance LOD.
        std::string albedo_preview_dir;
        PlanetCloudDeck cloud_deck{};

        // Optional height map root (relative to assets/). If empty, terrain has no displacement.
        // Expected files: {px,nx,py,ny,pz,nz}.ktx2 (BC4/R8, linear).
        std::string height_dir;
        // Height map range in meters for [0..1] texel values.
        double height_max_m = 6400.0;
        // Constant displacement added before sampled height, in meters.
        double height_offset_m = 0.0;
        std::string detail_normal_dir;
        float detail_normal_strength = 0.0f;
        std::string cavity_dir;
        float cavity_strength = 0.0f;
        bool enable_terminator_shadow = false;
        uint32_t patch_resolution_override = 0;
        float target_sse_px_override = 0.0f;

        // Optional emission texture root (relative to assets/). If empty, no emission.
        // Expected files: {px,nx,py,ny,pz,nz}.ktx2 or .png (sRGB).
        std::string emission_dir;
        // Emission intensity multiplier (vec3 factor applied to texture RGB).
        glm::vec3 emission_factor{0.0f, 0.0f, 0.0f};

        // Optional cube-face specular mask root (relative to assets/). If empty, no ocean-specular override.
        // Expected files: {px,nx,py,ny,pz,nz}.ktx2 or .png (linear).
        std::string specular_dir;
        float specular_strength = 1.0f;
        float specular_roughness = 0.06f;
        std::string bathymetry_path;
        bool rock_detail = false;
        float relief_scale_m = 180.0f;
        float relief_strength = 0.0f;
        float plain_roughness_strength = 0.0f;
    };

    struct EarthDebugStats
    {
        planet::PlanetQuadtree::Stats quadtree{};
        uint32_t visible_patches = 0;
        uint32_t rendered_patches = 0;
        uint32_t created_patches = 0;
        uint32_t patch_cache_size = 0;
        uint32_t estimated_triangles = 0;
        float ms_quadtree = 0.0f;
        float ms_patch_create = 0.0f;
        float ms_emit = 0.0f;
        float ms_total = 0.0f;
    };

    struct PlanetBody
    {
        std::string name;
        StellarPosition position{};
        WorldVec3 center_world() const { return position.rounded(); } // Rounded; prefer relative_to().
        bool stream_height = false;
        bool stellar = false;
        bool system_resolved = true;
        bool in_view() const { return visible && system_resolved; }
        bool sky_visible = false; // A resolved disk or a detectable point in the last rendered view.
        std::string host_star;
        glm::vec3 stellar_color{1.0f};
        double luminosity_solar{1.0};
        void set_temperature(double kelvin);
        double apparent_flux(double distance_m) const;
        glm::dvec3 relative_to(glm::dvec3 origin) const { return position.relative_to(origin); }
        glm::dquat zero_spin_to_world{1.0, 0.0, 0.0, 0.0};
        glm::dquat body_to_world{1.0, 0.0, 0.0, 0.0};
        void set_spin_angle(double angle_rad);
        double radius_m = 1.0;
        bool visible = true;

        // If true, this body is rendered as a cube-sphere quadtree terrain using the Earth patch path.
        // Otherwise, it is rendered as a regular mesh instance (sphere mesh etc.).
        bool terrain = false;
        bool distance_lod = false;
        // Ring plane normal, planetshine albedo and atlas slot (-1 = no rings).
        glm::vec3 ring_normal{0.0f}; // Body-local.
        float ring_planet_albedo = 0.0f;
        int ring_slot = -1;
        // Render shape. radius_m is the equatorial radius of the ellipsoid.
        PlanetShape shape{};
        PlanetOptics optics{};

        double polar_scale() const { return shape.polar_scale(); }
        // Ellipsoid surface radius along a world-space unit direction from the center.
        double shape_radius_m(const glm::dvec3 &dir_world) const;
        // Body-frame scale that turns the unit-radius sphere into the ellipsoid.
        glm::dvec3 shape_scale() const { return glm::dvec3(1.0, polar_scale(), 1.0); }

        // Shared PBR constants (used for mesh planets and terrain patch constants).
        glm::vec4 base_color{1.0f, 1.0f, 1.0f, 1.0f};
        float metallic = 0.0f;
        float roughness = 1.0f;

        // Terrain-only: cube-face texture root for albedo, relative to assets/.
        // Expected files: {px,nx,py,ny,pz,nz}.ktx2 (legacy names used by current asset pack).
        std::string terrain_albedo_dir;
        std::string terrain_albedo_preview_dir;
        PlanetCloudDeck cloud_deck{};
        using FaceHandles = std::array<uint32_t, 6>;
        FaceHandles cloud_faces{UINT32_MAX, UINT32_MAX, UINT32_MAX, UINT32_MAX, UINT32_MAX, UINT32_MAX};
        FaceHandles cloud_previews = cloud_faces;

        // Terrain-only: cube-face texture root for height, relative to assets/.
        // Expected files: {px,nx,py,ny,pz,nz}.ktx2 (BC4/R8, linear).
        std::string terrain_height_dir;
        double terrain_height_max_m = 0.0;
        double terrain_height_offset_m = 0.0;
        std::string terrain_detail_normal_dir;
        float terrain_detail_normal_strength = 0.0f;
        bool rock_detail = false;
        float relief_scale_m = 180.0f;
        float relief_strength = 0.0f;
        float plain_roughness_strength = 0.0f;
        std::string terrain_cavity_dir;
        float terrain_cavity_strength = 0.0f;
        bool terrain_enable_terminator_shadow = false;
        uint32_t patch_resolution_override = 0;
        float target_sse_px_override = 0.0f;

        // Terrain-only: cube-face texture root for emission, relative to assets/.
        // Expected files: {px,nx,py,ny,pz,nz}.ktx2 or .png (sRGB).
        std::string terrain_emission_dir;
        // Emission intensity multiplier (vec3 factor applied to texture RGB).
        glm::vec3 emission_factor{0.0f, 0.0f, 0.0f};
        // Terrain-only: cube-face specular mask root, relative to assets/.
        std::string terrain_specular_dir;
        float specular_strength = 1.0f;
        float specular_roughness = 0.06f;
        uint32_t bathymetry_handle = UINT32_MAX;

        std::shared_ptr<MeshAsset> mesh;
        std::shared_ptr<GLTFMaterial> material;
    };

    void init(EngineContext *context);

    void cleanup();

    void update_and_emit(const SceneManager &scene, DrawContext &draw_context);

    bool enabled() const { return _enabled; }
    void set_enabled(bool enabled) { _enabled = enabled; }

    PlanetBody *find_body_by_name(std::string_view name);
    const PlanetBody *nearest_star(const WorldVec3 &position) const;

    const std::vector<PlanetBody> &bodies() const { return _bodies; }
    PlanetRingAtlas &ring_atlas() { return _ring_atlas; }
    const PlanetRingAtlas &ring_atlas() const { return _ring_atlas; }

    // Returns the terrain displacement height (meters) at the given direction from the planet center.
    // If height mapping is disabled/unavailable, returns 0.
    double sample_terrain_displacement_m(const PlanetBody &body, const glm::dvec3 &dir_from_center) const;
    void prepare_terrain_height(const PlanetBody &body);

    // Runtime planet management
    // - Planets are identified by 'name' (must be unique).
    PlanetBody *create_mesh_planet(const MeshPlanetCreateInfo &info);

    PlanetBody *create_terrain_planet(const TerrainPlanetCreateInfo &info);

    bool destroy_planet(std::string_view name);

    void clear_planets(bool destroy_mesh_assets = true);

    bool set_planet_center(std::string_view name, const WorldVec3 &center_world);
    bool set_planet_spin(std::string_view name, double angle_rad);

    bool set_planet_radius(std::string_view name, double radius_m);

    bool set_planet_visible(std::string_view name, bool visible);

    bool set_planet_terrain(std::string_view name, bool terrain);

    const planet::PlanetQuadtree::Settings &earth_quadtree_settings() const { return _earth_quadtree_settings; }

    void set_earth_quadtree_settings(const planet::PlanetQuadtree::Settings &settings)
    {
        _earth_quadtree_settings = settings;
    }

    // Terrain debug stats for a specific planet name (returns empty stats if not found).
    bool terrain_ready(std::string_view name) const;
    const EarthDebugStats &terrain_debug_stats(std::string_view name) const;

    // Back-compat: returns debug stats for the first terrain planet, if any.
    const EarthDebugStats &earth_debug_stats() const;

    uint32_t earth_patch_create_budget_per_frame() const { return _earth_patch_create_budget_per_frame; }
    void set_earth_patch_create_budget_per_frame(uint32_t budget) { _earth_patch_create_budget_per_frame = budget; }

    float earth_patch_create_budget_ms() const { return _earth_patch_create_budget_ms; }
    void set_earth_patch_create_budget_ms(float budget_ms) { _earth_patch_create_budget_ms = budget_ms; }

    uint32_t earth_patch_resolution() const { return _earth_patch_resolution; }

    void set_earth_patch_resolution(uint32_t resolution);

    uint32_t earth_patch_cache_max() const { return _earth_patch_cache_max; }
    void set_earth_patch_cache_max(uint32_t max_patches) { _earth_patch_cache_max = max_patches; }

    bool earth_debug_tint_patches_by_lod() const { return _earth_debug_tint_patches_by_lod; }

    void set_earth_debug_tint_patches_by_lod(bool enabled);

private:
    static constexpr uint32_t k_pinned_patch_level = 2u;

    void assign_rings(PlanetBody &body, const PlanetRingDesc &rings);

    PlanetRingAtlas _ring_atlas;

    PlanetBody *find_terrain_body();

    const PlanetBody *find_terrain_body() const;

    enum class TerrainPatchState : uint8_t
    {
        Allocating = 0,
        Ready = 1,
    };

    struct TerrainPatch
    {
        planet::PatchKey key{};
        TerrainPatchState state = TerrainPatchState::Allocating;
        uint8_t edge_stitch_mask = 0;
        uint8_t pending_edge_stitch_mask = 0;
        uint64_t pending_request_id = 0;
        bool build_requested = false;

        AllocatedBuffer vertex_buffer{};
        VkDeviceAddress vertex_buffer_address = 0;
        std::shared_ptr<MeshBVH> pick_bvh{};

        glm::vec3 bounds_origin{0.0f};
        glm::vec3 bounds_extents{0.5f};
        float bounds_sphere_radius = 0.5f;

        WorldVec3 patch_center_dir{0.0, 0.0, 1.0};
        uint32_t last_used_frame = 0;
        std::list<uint32_t>::iterator lru_it{};
    };

    struct TerrainState
    {
        static constexpr uint32_t k_face_count = 6u;

        std::string terrain_name;
        planet::PlanetQuadtree quadtree{};
        EarthDebugStats debug_stats{};
        std::vector<planet::PatchKey> current_render_cut;

        std::unordered_map<planet::PatchKey, uint32_t, planet::PatchKeyHash> patch_lookup;
        std::vector<TerrainPatch> patches;
        std::vector<uint32_t> patch_free;
        std::list<uint32_t> patch_lru;
        AllocatedBuffer patch_index_buffer{};
        uint32_t patch_index_count = 0;
        uint32_t patch_index_resolution = 0;
        std::vector<uint32_t> patch_indices_cpu{};
        std::shared_ptr<const std::vector<uint32_t>> patch_indices_cpu_snapshot{};
        uint32_t effective_patch_resolution = 0;
        float effective_target_sse_px = 0.0f;

        AllocatedBuffer material_constants_buffer{};
        VkDeviceSize material_constants_stride = 0;
        glm::vec4 bound_base_color{1.0f, 1.0f, 1.0f, 1.0f};
        float bound_metallic = 0.0f;
        float bound_roughness = 1.0f;
        glm::vec3 bound_emission_factor{0.0f, 0.0f, 0.0f};
        bool bound_specular_enabled = false;
        float bound_specular_strength = 1.0f;
        float bound_specular_roughness = 0.06f;
        // Texture maps in binding order 1..6: albedo, height, detail normal, cavity, emission, specular.
        static constexpr uint32_t k_map_count = 6u;
        struct MapTier
        {
            std::string dir;
            uint32_t max_dim = 0;
            std::array<uint32_t, k_face_count> handles{UINT32_MAX, UINT32_MAX, UINT32_MAX,
                                                       UINT32_MAX, UINT32_MAX, UINT32_MAX};
        };
        std::array<std::array<MapTier, k_lod_tier_count>, k_map_count> map_tiers{};
        std::array<std::string, k_map_count> bound_maps{}; // "dir@max_dim" currently bound per map
        uint32_t lod_tier = 0;
        uint32_t target_tier = 0;
        std::future<planet::HeightFaceSet> height_job;
        std::string requested_height_dir;
        std::string bound_height_dir;
        double bound_height_max_m = 0.0;
        double bound_height_offset_m = 0.0;
        std::array<planet::HeightFace, 6> height_faces{};
        std::shared_ptr<const std::array<planet::HeightFace, 6>> height_faces_snapshot{};
        std::array<MaterialInstance, 6> face_materials{};

        uint64_t terrain_generation = 1;
        uint32_t patch_frame_stamp = 0;
        bool patch_cache_dirty = false;
    };

    struct TerrainBuildSnapshot
    {
        double radius_m = 1.0;
        double height_max_m = 0.0;
        double height_offset_m = 0.0;
        uint32_t patch_resolution = 33;
        bool debug_tint_by_lod = false;
        std::shared_ptr<const std::array<planet::HeightFace, 6>> height_faces{};
        std::shared_ptr<const std::vector<uint32_t>> patch_indices{};
    };

    struct TerrainBuildRequest
    {
        std::string terrain_name;
        planet::PatchKey key{};
        uint8_t edge_stitch_mask = 0;
        uint64_t request_id = 0;
        uint64_t terrain_generation = 0;
        TerrainBuildSnapshot snapshot{};
    };

    struct TerrainBuildResult
    {
        std::string terrain_name;
        planet::PatchKey key{};
        uint8_t edge_stitch_mask = 0;
        uint64_t request_id = 0;
        uint64_t terrain_generation = 0;
        bool success = false;
        std::vector<Vertex> vertices{};
        std::shared_ptr<MeshBVH> pick_bvh{};
        glm::vec3 bounds_origin{0.0f};
        glm::vec3 bounds_extents{0.5f};
        float bounds_sphere_radius = 0.5f;
        WorldVec3 patch_center_dir{0.0, 0.0, 1.0};
    };

    struct TerrainBuildJobKey
    {
        std::string terrain_name;
        planet::PatchKey key{};

        bool operator==(const TerrainBuildJobKey &other) const
        {
            return terrain_name == other.terrain_name && key == other.key;
        }
    };

    struct TerrainBuildJobKeyHash
    {
        size_t operator()(const TerrainBuildJobKey &value) const noexcept
        {
            size_t h = std::hash<std::string>{}(value.terrain_name);
            h ^= planet::PatchKeyHash{}(value.key) + 0x9e3779b9u + (h << 6u) + (h >> 2u);
            return h;
        }
    };

    struct TerrainAsyncState
    {
        std::mutex mutex{};
        std::condition_variable cv{};
        bool running = false;
        uint64_t next_request_id = 1;
        std::deque<TerrainBuildRequest> pending_requests{};
        std::deque<TerrainBuildResult> completed_results{};
        std::unordered_map<TerrainBuildJobKey, uint64_t, TerrainBuildJobKeyHash> latest_request_ids{};
        std::vector<std::thread> workers{};
    };

    TerrainState *get_or_create_terrain_state(std::string_view name);

    TerrainState *find_terrain_state(std::string_view name);

    const TerrainState *find_terrain_state(std::string_view name) const;

    TerrainPatch *find_terrain_patch(TerrainState &state, const planet::PatchKey &key);
    const TerrainPatch *find_terrain_patch(const TerrainState &state, const planet::PatchKey &key) const;

    bool is_terrain_patch_ready(const TerrainState &state, const planet::PatchKey &key) const;
    static bool is_pinned_patch_key(const planet::PatchKey &key) { return key.level <= k_pinned_patch_level; }
    TerrainPatch *ensure_terrain_patch(TerrainState &state, const planet::PatchKey &key, uint32_t frame_index);
    TerrainBuildSnapshot make_terrain_build_snapshot(const TerrainState &state, const PlanetBody &body) const;
    uint64_t request_terrain_patch_build(TerrainState &state,
                                         const PlanetBody &body,
                                         const planet::PatchKey &key,
                                         uint32_t frame_index,
                                         uint8_t edge_stitch_mask);
    void pump_completed_terrain_patch_builds(TerrainState &state,
                                             std::string_view terrain_name,
                                             uint32_t &created_patches,
                                             double &ms_patch_create,
                                             uint32_t max_create,
                                             double max_create_ms);
    bool commit_terrain_patch_result(TerrainState &state, const TerrainBuildResult &result);
    void refresh_terrain_height_snapshot(TerrainState &state);
    void start_terrain_patch_workers();
    void stop_terrain_patch_workers();
    void terrain_patch_worker_loop();
    static bool build_terrain_patch_cpu(const TerrainBuildRequest &request, TerrainBuildResult &out_result);

    void ensure_terrain_patch_index_buffer(TerrainState &state, uint32_t resolution);

    void ensure_earth_patch_material_layout();

    void ensure_terrain_material_constants_buffer(TerrainState &state,
                                                  const PlanetBody &body,
                                                  bool detail_normals_ready);

    void ensure_terrain_face_materials(TerrainState &state,
                                       const PlanetBody &body,
                                       double diameter_px);

    void ensure_terrain_height_maps(TerrainState &state, const PlanetBody &body);

    void clear_terrain_patch_cache(TerrainState &state);

    void trim_terrain_patch_cache(TerrainState &state);

    void clear_all_terrain_patch_caches();

    void clear_terrain_materials(TerrainState &state);

    void release_map_tiers(TerrainState &state);

    uint32_t terrain_patch_resolution_for_body(const PlanetBody &body) const;
    float terrain_target_sse_for_body(const PlanetBody &body) const;

    EngineContext *_context = nullptr;
    bool _enabled = true;
    std::vector<PlanetBody> _bodies;
    std::unordered_map<std::string, std::size_t> _body_indices;

    planet::PlanetQuadtree::Settings _earth_quadtree_settings{};
    std::unordered_map<std::string, std::unique_ptr<TerrainState> > _terrain_states;
    EarthDebugStats _empty_debug_stats{};
    TerrainAsyncState _terrain_async{};

    VkDescriptorSetLayout _earth_patch_material_layout = VK_NULL_HANDLE;
    DescriptorAllocatorGrowable _earth_patch_material_allocator{};
    bool _earth_patch_material_allocator_initialized = false;
    uint32_t _earth_patch_resolution = 33;
    uint32_t _earth_patch_create_budget_per_frame = 16;
    float _earth_patch_create_budget_ms = 2.0f;
    uint32_t _earth_patch_cache_max = 2048;

    bool _earth_debug_tint_patches_by_lod = false;
    bool _earth_patch_cache_dirty = false;
};
