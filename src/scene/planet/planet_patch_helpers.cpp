#include "planet_patch_helpers.h"

#include <scene/planet/cubesphere.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <unordered_set>

namespace
{
    constexpr uint8_t kEdgeTop = 1u << 0u;
    constexpr uint8_t kEdgeRight = 1u << 1u;
    constexpr uint8_t kEdgeBottom = 1u << 2u;
    constexpr uint8_t kEdgeLeft = 1u << 3u;

    bool find_leaf_containing(const std::unordered_set<planet::PatchKey, planet::PatchKeyHash> &leaf_set,
                              planet::CubeFace face,
                              double u01,
                              double v01,
                              uint32_t max_level,
                              planet::PatchKey &out_key)
    {
        const double uu = glm::clamp(u01, 0.0, std::nextafter(1.0, 0.0));
        const double vv = glm::clamp(v01, 0.0, std::nextafter(1.0, 0.0));

        for (int32_t level = static_cast<int32_t>(max_level); level >= 0; --level)
        {
            const uint32_t l = static_cast<uint32_t>(level);
            const uint32_t tiles = (l < 31u) ? (1u << l) : 0u;
            if (tiles == 0u)
            {
                continue;
            }

            const uint32_t xi = std::min(tiles - 1u, static_cast<uint32_t>(uu * static_cast<double>(tiles)));
            const uint32_t yi = std::min(tiles - 1u, static_cast<uint32_t>(vv * static_cast<double>(tiles)));

            const planet::PatchKey key{face, l, xi, yi};
            if (leaf_set.contains(key))
            {
                out_key = key;
                return true;
            }
        }

        return false;
    }

    bool sample_neighbor_patch_across_edge(const planet::PatchKey &key,
                                           double u_face,
                                           double v_face,
                                           const std::unordered_set<planet::PatchKey, planet::PatchKeyHash> &leaf_set,
                                           uint32_t max_level_in_set,
                                           planet::PatchKey &out_neighbor)
    {
        const glm::dvec3 dir = planet::cubesphere_unit_direction(key.face, u_face, v_face);
        planet::CubeFace sample_face = planet::CubeFace::PosX;
        double sample_u01 = 0.0;
        double sample_v01 = 0.0;
        if (!planet::cubesphere_direction_to_face_uv(dir, sample_face, sample_u01, sample_v01))
        {
            return false;
        }

        if (!find_leaf_containing(leaf_set, sample_face, sample_u01, sample_v01, max_level_in_set, out_neighbor))
        {
            return false;
        }

        return true;
    }
} // namespace

namespace planet_helpers
{
    PatchBoundsData compute_patch_bounds(const std::vector<Vertex> &vertices)
    {
        PatchBoundsData b{};
        if (vertices.empty())
        {
            return b;
        }

        glm::vec3 minpos = vertices[0].position;
        glm::vec3 maxpos = vertices[0].position;
        for (const auto &v: vertices)
        {
            minpos = glm::min(minpos, v.position);
            maxpos = glm::max(maxpos, v.position);
        }
        b.origin = (maxpos + minpos) * 0.5f;
        b.extents = (maxpos - minpos) * 0.5f;
        b.sphere_radius = glm::length(b.extents);
        return b;
    }

    GLTFMetallic_Roughness::MaterialConstants make_planet_constants(
        const glm::vec4 &base_color,
        float metallic,
        float roughness,
        const glm::vec3 &emission_factor)
    {
        GLTFMetallic_Roughness::MaterialConstants c{};
        c.colorFactors = base_color;
        c.metal_rough_factors = glm::vec4(metallic, roughness, 0.0f, 0.0f);
        // extra[1].rgb = emissive factor (sampled in mesh.frag)
        c.extra[1] = glm::vec4(emission_factor, 0.0f);
        // Mark planet materials so the deferred lighting pass can apply a special
        // shadowing path when RT-only shadows are enabled (avoid relying on TLAS
        // intersections with planet geometry).
        // Convention: extra[2].y > 0 => "force CSM receiver"
        c.extra[2].y = 1.0f;
        return c;
    }

    glm::vec4 debug_color_for_level(uint32_t level)
    {
        const float t = static_cast<float>(level) * 0.37f;
        const float r = 0.35f + 0.65f * std::sin(t + 0.0f);
        const float g = 0.35f + 0.65f * std::sin(t + 2.1f);
        const float b = 0.35f + 0.65f * std::sin(t + 4.2f);
        return glm::vec4(r, g, b, 1.0f);
    }

    void reinforce_patch_skirts(std::vector<Vertex> &vertices,
                                uint32_t resolution,
                                const glm::dvec3 &patch_center_dir,
                                double radius_m,
                                uint32_t level)
    {
        const uint32_t res = std::max(2u, resolution);
        const uint32_t base_count = res * res;
        const uint32_t skirt_count = 4u * res;
        if (vertices.size() < base_count + skirt_count || !(radius_m > 0.0))
        {
            return;
        }

        const uint32_t top_skirt_start = base_count + 0u * res;
        const uint32_t right_skirt_start = base_count + 1u * res;
        const uint32_t bottom_skirt_start = base_count + 2u * res;
        const uint32_t left_skirt_start = base_count + 3u * res;

        const double edge_m = planet::cubesphere_patch_edge_m(radius_m, level);
        const double base_depth = planet::cubesphere_skirt_depth_m(radius_m, level);
        const double min_depth = std::max(base_depth * 2.5, edge_m * 0.06);
        const double max_depth = std::max(min_depth * 4.0, min_depth + 1500.0);

        auto absolute_from_local = [&](const glm::vec3 &p_local) -> glm::dvec3 {
            return patch_center_dir * radius_m +
                   glm::dvec3(static_cast<double>(p_local.x),
                              static_cast<double>(p_local.y),
                              static_cast<double>(p_local.z));
        };

        auto edge_depth_m = [&](uint32_t edge_index, uint32_t inner_index) -> double {
            const glm::dvec3 p_edge = absolute_from_local(vertices[edge_index].position);
            const glm::dvec3 p_inner = absolute_from_local(vertices[inner_index].position);
            const double r_edge = glm::length(p_edge);
            const double r_inner = glm::length(p_inner);
            const double radial_delta = std::abs(r_edge - r_inner);
            const double depth = min_depth + radial_delta * 3.0;
            return glm::clamp(depth, min_depth, max_depth);
        };

        auto place_skirt_vertex = [&](uint32_t edge_index, uint32_t inner_index, uint32_t skirt_index) {
            const glm::dvec3 edge_abs = absolute_from_local(vertices[edge_index].position);
            const double len2 = glm::dot(edge_abs, edge_abs);
            if (!(len2 > 0.0))
            {
                return;
            }

            const glm::dvec3 dir = edge_abs * (1.0 / std::sqrt(len2));
            const double depth = edge_depth_m(edge_index, inner_index);
            const glm::dvec3 skirt_abs = edge_abs - dir * depth;
            const glm::dvec3 skirt_local = skirt_abs - patch_center_dir * radius_m;

            vertices[skirt_index] = vertices[edge_index];
            vertices[skirt_index].position = glm::vec3(static_cast<float>(skirt_local.x),
                                                       static_cast<float>(skirt_local.y),
                                                       static_cast<float>(skirt_local.z));
            vertices[skirt_index].normal = vertices[edge_index].normal;
        };

        for (uint32_t i = 0; i < res; ++i)
        {
            const uint32_t top_edge = 0u * res + i;
            const uint32_t top_inner = ((res > 1u) ? 1u : 0u) * res + i;
            place_skirt_vertex(top_edge, top_inner, top_skirt_start + i);

            const uint32_t bottom_row = (res > 1u) ? (res - 1u) : 0u;
            const uint32_t bottom_inner_row = (res > 1u) ? (res - 2u) : bottom_row;
            const uint32_t bottom_edge = bottom_row * res + i;
            const uint32_t bottom_inner = bottom_inner_row * res + i;
            place_skirt_vertex(bottom_edge, bottom_inner, bottom_skirt_start + i);
        }

        for (uint32_t j = 0; j < res; ++j)
        {
            const uint32_t left_edge = j * res + 0u;
            const uint32_t left_inner = j * res + ((res > 1u) ? 1u : 0u);
            place_skirt_vertex(left_edge, left_inner, left_skirt_start + j);

            const uint32_t right_col = (res > 1u) ? (res - 1u) : 0u;
            const uint32_t right_inner_col = (res > 1u) ? (res - 2u) : right_col;
            const uint32_t right_edge = j * res + right_col;
            const uint32_t right_inner = j * res + right_inner_col;
            place_skirt_vertex(right_edge, right_inner, right_skirt_start + j);
        }

        auto seal_corner = [&](uint32_t base_index, uint32_t skirt_a, uint32_t skirt_b) {
            const glm::dvec3 a_abs = absolute_from_local(vertices[skirt_a].position);
            const glm::dvec3 b_abs = absolute_from_local(vertices[skirt_b].position);
            const glm::vec3 sealed_position =
                    (glm::dot(a_abs, a_abs) <= glm::dot(b_abs, b_abs))
                            ? vertices[skirt_a].position
                            : vertices[skirt_b].position;

            const Vertex corner = vertices[base_index];
            vertices[skirt_a] = corner;
            vertices[skirt_b] = corner;
            vertices[skirt_a].position = sealed_position;
            vertices[skirt_b].position = sealed_position;
        };

        // Corner skirt vertices are duplicated per edge strip. Keep each pair at the same
        // position so the adjacent skirt quads share a single edge instead of leaving a slit.
        seal_corner(0u, top_skirt_start + 0u, left_skirt_start + 0u);
        seal_corner(res - 1u, top_skirt_start + (res - 1u), right_skirt_start + 0u);
        seal_corner((res - 1u) * res + 0u, bottom_skirt_start + 0u, left_skirt_start + (res - 1u));
        seal_corner(res * res - 1u,
                    bottom_skirt_start + (res - 1u),
                    right_skirt_start + (res - 1u));
    }

    uint8_t compute_patch_edge_stitch_mask(const planet::PatchKey &key,
                                           const std::unordered_set<planet::PatchKey, planet::PatchKeyHash> &leaf_set,
                                           uint32_t max_level_in_set)
    {
        if (key.level == 0u)
        {
            return 0u;
        }

        double u0 = 0.0, u1 = 0.0, v0 = 0.0, v1 = 0.0;
        planet::cubesphere_tile_uv_bounds(key.level, key.x, key.y, u0, u1, v0, v1);

        const double du = std::abs(u1 - u0);
        const double dv = std::abs(v1 - v0);
        const double eps_u = glm::max(1e-9, du * 5e-4);
        const double eps_v = glm::max(1e-9, dv * 5e-4);
        constexpr std::array<double, 3> samples{0.25, 0.5, 0.75};

        auto edge_has_coarser_neighbor = [&](double sample_u, double sample_v, bool horizontal) -> bool {
            for (const double t: samples)
            {
                const double uf = horizontal ? glm::mix(u0, u1, t) : sample_u;
                const double vf = horizontal ? sample_v : glm::mix(v0, v1, t);
                planet::PatchKey neighbor{};
                if (sample_neighbor_patch_across_edge(key, uf, vf, leaf_set, max_level_in_set, neighbor) &&
                    neighbor.level < key.level)
                {
                    return true;
                }
            }
            return false;
        };

        uint8_t mask = 0u;
        if (edge_has_coarser_neighbor(0.0, v0 - eps_v, true))
        {
            mask |= kEdgeTop;
        }
        if (edge_has_coarser_neighbor(u1 + eps_u, 0.0, false))
        {
            mask |= kEdgeRight;
        }
        if (edge_has_coarser_neighbor(0.0, v1 + eps_v, true))
        {
            mask |= kEdgeBottom;
        }
        if (edge_has_coarser_neighbor(u0 - eps_u, 0.0, false))
        {
            mask |= kEdgeLeft;
        }
        return mask;
    }

    bool patch_needs_balance_split(const planet::PatchKey &key,
                                   const std::unordered_set<planet::PatchKey, planet::PatchKeyHash> &leaf_set,
                                   uint32_t max_level_in_set)
    {
        double u0 = 0.0, u1 = 0.0, v0 = 0.0, v1 = 0.0;
        planet::cubesphere_tile_uv_bounds(key.level, key.x, key.y, u0, u1, v0, v1);

        const double du = std::abs(u1 - u0);
        const double dv = std::abs(v1 - v0);
        const double eps_u = glm::max(1e-9, du * 1e-3);
        const double eps_v = glm::max(1e-9, dv * 1e-3);
        constexpr std::array<double, 3> samples{0.2, 0.5, 0.8};

        auto neighbor_is_more_than_one_level_finer = [&](double sample_u, double sample_v, bool horizontal) -> bool {
            for (const double t: samples)
            {
                const double uf = horizontal ? glm::mix(u0, u1, t) : sample_u;
                const double vf = horizontal ? sample_v : glm::mix(v0, v1, t);
                planet::PatchKey neighbor{};
                if (!sample_neighbor_patch_across_edge(key, uf, vf, leaf_set, max_level_in_set, neighbor))
                {
                    continue;
                }

                const bool crosses_cube_face = (neighbor.face != key.face);
                const uint32_t allowed_delta = crosses_cube_face ? 0u : 1u;
                if (neighbor.level > key.level + allowed_delta)
                {
                    return true;
                }
            }
            return false;
        };

        return neighbor_is_more_than_one_level_finer(u0 - eps_u, 0.0, false) ||
               neighbor_is_more_than_one_level_finer(u1 + eps_u, 0.0, false) ||
               neighbor_is_more_than_one_level_finer(0.0, v0 - eps_v, true) ||
               neighbor_is_more_than_one_level_finer(0.0, v1 + eps_v, true);
    }

    void stitch_patch_edges_to_parent_grid(std::vector<Vertex> &vertices, uint32_t resolution, uint8_t edge_mask)
    {
        if (edge_mask == 0u)
        {
            return;
        }

        const uint32_t res = std::max(2u, resolution);
        const uint32_t base_count = res * res;
        if (vertices.size() < base_count || res < 3u)
        {
            return;
        }

        auto blend_edge_vertex = [&](uint32_t center, uint32_t prev, uint32_t next) {
            vertices[center].position = 0.5f * (vertices[prev].position + vertices[next].position);
            const glm::vec3 blended = 0.5f * (vertices[prev].normal + vertices[next].normal);
            const float len2 = glm::dot(blended, blended);
            vertices[center].normal =
                    (len2 > 1e-12f) ? blended * (1.0f / std::sqrt(len2)) : vertices[prev].normal;
        };

        if ((edge_mask & kEdgeTop) != 0u)
        {
            for (uint32_t i = 1u; i + 1u < res; i += 2u)
            {
                const uint32_t c = 0u * res + i;
                blend_edge_vertex(c, c - 1u, c + 1u);
            }
        }

        if ((edge_mask & kEdgeBottom) != 0u)
        {
            const uint32_t row = res - 1u;
            for (uint32_t i = 1u; i + 1u < res; i += 2u)
            {
                const uint32_t c = row * res + i;
                blend_edge_vertex(c, c - 1u, c + 1u);
            }
        }

        if ((edge_mask & kEdgeLeft) != 0u)
        {
            for (uint32_t j = 1u; j + 1u < res; j += 2u)
            {
                const uint32_t c = j * res + 0u;
                blend_edge_vertex(c, c - res, c + res);
            }
        }

        if ((edge_mask & kEdgeRight) != 0u)
        {
            const uint32_t col = res - 1u;
            for (uint32_t j = 1u; j + 1u < res; j += 2u)
            {
                const uint32_t c = j * res + col;
                blend_edge_vertex(c, c - res, c + res);
            }
        }
    }
} // namespace planet_helpers
