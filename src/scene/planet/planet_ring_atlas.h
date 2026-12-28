#pragma once

#include "core/types.h"
#include "scene/planet/planet_ring_profile.h"

#include <array>
#include <optional>

class EngineContext;

// Owns the radial ring profile texture shared by every pass through set 0, binding 2.
// Layout: 2D array, width kWidth, height 1, full mip chain.
// Each slot stores optics, albedo, then shadow opacity at different path scales.
class PlanetRingAtlas
{
public:
    static constexpr uint32_t kWidth = 8192;
    static constexpr uint32_t kLayersPerSlot = 2 + PlanetRingProfile::kShadowRows;
    static constexpr uint32_t kLayers = kLayersPerSlot * kMaxPlanetRings;

    void init(EngineContext *context);
    void cleanup();

    // Returns a slot index, or -1 when all slots are taken or the rings are disabled.
    int acquire(const PlanetRingDesc &desc, uint32_t seed);
    void release(int slot);
    void release_all();

    // Rebuilds and queues the upload when slots changed. Call before the frame graph is built.
    void update();

    VkImageView view() const { return _image.imageView; }
    // Profile radius range in meters (x: u = 0, y: u = 1) for a slot.
    glm::dvec2 radius_range(int slot) const;

private:
    struct Slot
    {
        PlanetRingProfile profile;
    };

    void destroy_image();

    EngineContext *_context = nullptr;
    AllocatedImage _image{};
    std::array<std::optional<Slot>, kMaxPlanetRings> _slots{};
    bool _dirty = true;
};
