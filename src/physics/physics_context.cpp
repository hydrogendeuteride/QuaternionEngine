#include "physics_context.h"
#include "physics_world.h"
#include "physics_body.h"

#include <glm/gtx/norm.hpp>

namespace Physics
{
    bool PhysicsContext::set_origin(const StellarPosition &new_origin)
    {
        if (is_zero(new_origin.relative_to(_origin)))
        {
            return false;
        }
        _origin = new_origin;
        ++_origin_revision;
        return true;
    }

    bool PhysicsContext::set_velocity_origin_world(const glm::dvec3 &new_velocity)
    {
        if (is_zero(new_velocity - _velocity_origin_world))
        {
            return false;
        }
        _velocity_origin_world = new_velocity;
        ++_velocity_origin_revision;
        return true;
    }

    void PhysicsContext::set_anchor_world(const WorldVec3 &anchor)
    {
        _anchor_world = anchor;
        _anchor_enabled = true;
    }

    void PhysicsContext::clear_anchor()
    {
        _anchor_enabled = false;
    }

    bool PhysicsContext::maybe_rebase_origin_to_body(uint32_t body_value, double threshold_m, double snap_m)
    {
        PhysicsWorld &physics = physics_world();

        BodyId body_id{body_value};
        if (!physics.is_body_valid(body_id))
        {
            return false;
        }

        const glm::dvec3 p_local = physics.get_position(body_id);
        const double dist2 = glm::dot(p_local, p_local);
        const double threshold2 = (threshold_m <= 0.0) ? 0.0 : (threshold_m * threshold_m);
        if (dist2 <= threshold2)
        {
            return false;
        }

        StellarPosition next = _origin.translated(p_local);
        if (snap_m > 0.0)
        {
            // Snap to the world grid, retaining the part below one absolute double ULP.
            const auto high = next.rounded();
            const auto low = next.relative_to(high);
            glm::dvec3 correction{};
            for (int axis = 0; axis < 3; ++axis)
            {
                const double phase = std::remainder(high[axis], snap_m) + std::remainder(low[axis], snap_m);
                const double offset = std::remainder(phase, snap_m);
                correction[axis] = std::abs(offset) == snap_m * 0.5
                        ? std::copysign(std::abs(offset), high[axis]) : -offset;
            }
            next = next.translated(correction);
        }
        const auto shift = _origin.relative_to(next);
        if (!set_origin(next)) return false;
        physics.shift_origin(shift);
        return true;
    }

    bool PhysicsContext::maybe_rebase_velocity_to_body(uint32_t body_value, double threshold_mps)
    {
        PhysicsWorld &physics = physics_world();

        BodyId body_id{body_value};
        if (!physics.is_body_valid(body_id))
        {
            return false;
        }

        const glm::vec3 v_local_f = physics.get_linear_velocity(body_id);
        const double speed2 = static_cast<double>(glm::dot(v_local_f, v_local_f));
        const double threshold2 = (threshold_mps <= 0.0) ? 0.0 : (threshold_mps * threshold_mps);
        if (speed2 <= threshold2)
        {
            return false;
        }

        const glm::dvec3 delta_v_local(v_local_f);
        physics.shift_velocity_origin(delta_v_local);

        _velocity_origin_world += delta_v_local;
        ++_velocity_origin_revision;
        return true;
    }
} // namespace Physics
