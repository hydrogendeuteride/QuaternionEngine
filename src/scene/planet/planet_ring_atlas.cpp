#include "planet_ring_atlas.h"

#include "core/context.h"
#include "core/device/resource.h"
#include "core/frame/resources.h"

#include <glm/gtc/packing.hpp>

#include <bit>
#include <cstring>

namespace
{
    using Half4 = std::array<uint16_t, 4>;

    Half4 pack_half4(const glm::vec4 &v)
    {
        return {glm::packHalf1x16(v.x), glm::packHalf1x16(v.y), glm::packHalf1x16(v.z), glm::packHalf1x16(v.w)};
    }
} // namespace

void PlanetRingAtlas::init(EngineContext *context)
{
    _context = context;
    _dirty = true;
    update();
}

void PlanetRingAtlas::cleanup()
{
    if (_context && _context->getResources() && _image.image != VK_NULL_HANDLE)
    {
        _context->getResources()->destroy_image(_image);
    }
    _image = {};
    _slots = {};
    _context = nullptr;
}

int PlanetRingAtlas::acquire(const PlanetRingDesc &desc, uint32_t seed)
{
    if (!desc.enabled())
    {
        return -1;
    }
    for (size_t i = 0; i < _slots.size(); ++i)
    {
        if (!_slots[i])
        {
            _slots[i] = Slot{bake_ring_profile(desc, kWidth, seed)};
            _dirty = true;
            return static_cast<int>(i);
        }
    }
    return -1;
}

void PlanetRingAtlas::release(int slot)
{
    if (slot >= 0 && slot < static_cast<int>(_slots.size()) && _slots[slot])
    {
        _slots[slot].reset();
        _dirty = true;
    }
}

void PlanetRingAtlas::release_all()
{
    for (auto &slot : _slots)
    {
        if (slot)
        {
            slot.reset();
            _dirty = true;
        }
    }
}

glm::dvec2 PlanetRingAtlas::radius_range(int slot) const
{
    if (slot < 0 || slot >= static_cast<int>(_slots.size()) || !_slots[slot])
    {
        return glm::dvec2(0.0);
    }
    const PlanetRingProfile &p = _slots[slot]->profile;
    return glm::dvec2(p.inner_radius_m, p.outer_radius_m);
}

void PlanetRingAtlas::destroy_image()
{
    if (_image.image == VK_NULL_HANDLE)
    {
        return;
    }
    ResourceManager *rm = _context ? _context->getResources() : nullptr;
    const AllocatedImage image = _image;
    _image = {};
    if (!rm)
    {
        return;
    }
    if (_context->currentFrame)
    {
        _context->currentFrame->_deletionQueue.push_function([rm, image]() { rm->destroy_image(image); });
    }
    else
    {
        rm->destroy_image(image);
    }
}

void PlanetRingAtlas::update()
{
    if (!_dirty || !_context || !_context->getResources())
    {
        return;
    }

    constexpr uint32_t kMipLevels = std::bit_width(kWidth);
    std::array<std::vector<PlanetRingProfile>, kMaxPlanetRings> chains;
    for (size_t s = 0; s < _slots.size(); ++s)
    {
        PlanetRingProfile base{};
        if (_slots[s] && _slots[s]->profile.width == kWidth)
        {
            base = _slots[s]->profile;
        }
        else
        {
            base.width = kWidth;
            base.optics.assign(kWidth, glm::vec4(0.0f));
            base.albedo.assign(kWidth, glm::vec4(0.0f));
            for (auto &row : base.shadow)
            {
                row.assign(kWidth, glm::vec4(0.0f));
            }
        }
        chains[s].reserve(kMipLevels);
        chains[s].push_back(std::move(base));
        for (uint32_t m = 1; m < kMipLevels; ++m)
        {
            chains[s].push_back(downsample_ring_profile(chains[s].back()));
        }
    }

    std::vector<Half4> texels;
    std::vector<VkBufferImageCopy> regions;
    regions.reserve(kMipLevels * kLayers);
    for (uint32_t m = 0; m < kMipLevels; ++m)
    {
        for (uint32_t layer = 0; layer < kLayers; ++layer)
        {
            const PlanetRingProfile &p = chains[layer / kLayersPerSlot][m];
            const uint32_t slot_layer = layer % kLayersPerSlot;
            const auto &row = slot_layer == 0 ? p.optics : slot_layer == 1 ? p.albedo : p.shadow[slot_layer - 2];

            VkBufferImageCopy region{};
            region.bufferOffset = texels.size() * sizeof(Half4);
            region.imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, m, layer, 1};
            region.imageExtent = {p.width, 1, 1};
            regions.push_back(region);

            for (const glm::vec4 &v : row)
            {
                texels.push_back(pack_half4(v));
            }
        }
    }

    destroy_image();
    _image = _context->getResources()->create_image_compressed_layers(
            texels.data(), texels.size() * sizeof(Half4), VK_FORMAT_R16G16B16A16_SFLOAT, kMipLevels, kLayers,
            regions);
    _dirty = false;
}
