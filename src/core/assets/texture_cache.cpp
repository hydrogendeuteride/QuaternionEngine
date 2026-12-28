#include "texture_cache.h"

#include <core/context.h>
#include <core/device/resource.h>
#include <core/descriptor/descriptors.h>
#include <core/config.h>
#include <algorithm>
#include "stb_image.h"
#include <ktx.h>
#include <ktxvulkan.h>
#include <algorithm>
#include "core/device/device.h"
#include "core/engine.h"
#include <cstring>
#include <filesystem>
#include <fstream>
#include <limits>
#include <cmath>

void TextureCache::init(EngineContext *ctx)
{
    _context = ctx;
    _lastPumpUploadedBytes.store(0, std::memory_order_relaxed);
    _running = true;
    unsigned int threads = std::max(1u, std::min(4u, std::thread::hardware_concurrency()));
    _decodeThreads.reserve(threads);
    for (unsigned int i = 0; i < threads; ++i)
    {
        _decodeThreads.emplace_back([this]() { workerLoop(); });
    }
}

void TextureCache::cleanup()
{
    // Stop worker thread first
    if (_running.exchange(false))
    {
        {
            std::lock_guard<std::mutex> lk(_qMutex);
        }
        _qCV.notify_all();
        for (auto &t : _decodeThreads) if (t.joinable()) t.join();
        _decodeThreads.clear();
    }
    // Clear any pending decode/upload work (freeing decode heap pointers)
    {
        std::lock_guard<std::mutex> lk(_qMutex);
        _queue.clear();
    }
    {
        std::lock_guard<std::mutex> lk(_readyMutex);
        for (auto &r : _ready)
        {
            if (r.heap)
            {
                stbi_image_free(r.heap);
                r.heap = nullptr;
            }
        }
        _ready.clear();
    }
    if (!_context || !_context->getResources()) return;
    auto *rm = _context->getResources();
    std::lock_guard<std::mutex> entriesLock(_entriesMutex);
    for (TextureHandle h = 0; h < _entries.size(); ++h)
    {
        auto &e = _entries[h];
        if (e.state == EntryState::Resident && e.image.image)
        {
            Logger::debug("[TextureCache] cleanup destroy handle={} path='{}' bytes={}",
                          h,
                          e.path.empty() ? "<bytes>" : e.path,
                          e.sizeBytes);
            rm->destroy_image(e.image);
            e.image = {};
        }
        e.state = EntryState::Evicted;
    }
    // The engine waits for the device before cleanup.
    for (RetiredImage &r : _retiredImages)
    {
        rm->destroy_image(r.image);
    }
    _retiredImages.clear();
    _pendingWrites.clear();
    _swapFrames.clear();
    _residentBytes = 0;
    _lastPumpUploadedBytes.store(0, std::memory_order_relaxed);
    _lookup.clear();
    _materialHandles.clear();
}

TextureCache::TextureHandle TextureCache::request(const TextureKey &key, VkSampler sampler)
{
    std::lock_guard<std::mutex> lock(_entriesMutex);

    // Ensure we have a valid, stable hash for deduplication.
    TextureKey normKey = key;
    if (normKey.hash == 0)
    {
        if (normKey.kind == TextureKey::SourceKind::FilePath)
        {
            std::string id = std::string("PATH:") + normKey.path + (normKey.srgb ? "#sRGB" : "#UNORM");
            if (normKey.maxDimension > 0)
            {
                id += "#max" + std::to_string(normKey.maxDimension);
            }
            normKey.hash = texcache::fnv1a64(id);
        }
        else if (!normKey.bytes.empty())
        {
            uint64_t h = texcache::fnv1a64(normKey.bytes.data(), normKey.bytes.size());
            normKey.hash = h ^ (normKey.srgb ? 0x9E3779B97F4A7C15ull : 0ull) ^
                           (static_cast<uint64_t>(normKey.maxDimension) * 0xC2B2AE3D27D4EB4Full);
        }
    }

    auto it = _lookup.find(normKey.hash);
    if (it != _lookup.end())
    {
        TextureHandle h = it->second;
        if (h < _entries.size())
        {
            Entry &e = _entries[h];
            // Keep most recent sampler for future patches if provided
            if (sampler != VK_NULL_HANDLE)
            {
                e.sampler = sampler;
            }
            // Allow re-supplying CPU source bytes for Bytes-backed textures after an unload.
            if (normKey.kind == TextureKey::SourceKind::Bytes && !normKey.bytes.empty() &&
                e.key.kind == TextureKey::SourceKind::Bytes && e.bytes.empty() && e.state != EntryState::Resident)
            {
                e.bytes = normKey.bytes;
                _cpuSourceBytes += e.bytes.size();
            }
        }
        return h;
    }

    TextureHandle h = static_cast<TextureHandle>(_entries.size());
    _lookup.emplace(normKey.hash, h);

    Entry e{};
    e.key = normKey;
    // Keep only metadata in the key to avoid duplicating potentially large payloads.
    e.key.path.clear();
    e.key.bytes.clear();
    e.key.bytes.shrink_to_fit();
    e.sampler = sampler;
    e.state = EntryState::Unloaded;
    if (normKey.kind == TextureKey::SourceKind::FilePath)
    {
        e.path = normKey.path;
    }
    else
    {
        e.bytes = normKey.bytes;
        _cpuSourceBytes += e.bytes.size();
    }
    Logger::debug("[TextureCache] request handle={} kind={} path='{}' srgb={} mipmapped={} hash=0x{:016x}",
                  h,
                  (normKey.kind == TextureKey::SourceKind::FilePath ? "FilePath" : "Bytes"),
                  normKey.kind == TextureKey::SourceKind::FilePath ? normKey.path : "<bytes>",
                  normKey.srgb,
                  normKey.mipmapped,
                  normKey.hash);
    _entries.push_back(std::move(e));
    return h;
}

void TextureCache::watchBinding(TextureHandle handle, MaterialInstance &mat, uint32_t binding,
                                VkSampler sampler, VkImageView fallbackView)
{
    std::lock_guard<std::mutex> lock(_entriesMutex);
    if (handle == InvalidHandle) return;
    if (handle >= _entries.size()) return;
    if (mat.materialSet == VK_NULL_HANDLE) return;
    Entry &e = _entries[handle];
    // Track patch
    Patch p{};
    p.mat = &mat;
    p.binding = binding;
    p.sampler = sampler ? sampler : e.sampler;
    p.fallbackView = fallbackView;
    e.patches.push_back(p);

    // Back-reference for fast per-material markUsed
    _materialHandles[&mat].push_back(handle);

    // If the texture is already resident, patch the new binding so re-spawned
    // models using cached textures get the correct bindings.
    if (e.state == EntryState::Resident && e.image.imageView != VK_NULL_HANDLE)
    {
        queueWrite(&mat, binding, e.image.imageView, p.sampler);
    }
}

void TextureCache::watchBindingReplace(TextureHandle handle, MaterialInstance &mat, uint32_t binding,
                                       VkSampler sampler, VkImageView fallbackView)
{
    std::lock_guard<std::mutex> lock(_entriesMutex);
    if (mat.materialSet == VK_NULL_HANDLE) return;

    // Remove any existing watches for this exact binding so future uploads won't re-patch it.
    for (Entry &e : _entries)
    {
        auto &patches = e.patches;
        patches.erase(std::remove_if(patches.begin(), patches.end(),
                                     [&](const Patch &p) { return p.mat == &mat && p.binding == binding; }),
                      patches.end());
    }

    // Rewrite the binding to fallback to avoid leaving a stale binding active.
    VkSampler effectiveSampler = sampler;
    if (effectiveSampler == VK_NULL_HANDLE && handle != InvalidHandle && handle < _entries.size())
    {
        effectiveSampler = _entries[handle].sampler;
    }
    if (fallbackView != VK_NULL_HANDLE && effectiveSampler != VK_NULL_HANDLE)
    {
        queueWrite(&mat, binding, fallbackView, effectiveSampler);
    }

    // Rebuild per-material back-references so markMaterialUsed() stays correct and doesn't accumulate duplicates.
    std::vector<TextureHandle> handles;
    handles.reserve(8);
    for (TextureHandle h = 0; h < _entries.size(); ++h)
    {
        const Entry &e = _entries[h];
        const bool watched = std::any_of(e.patches.begin(), e.patches.end(),
                                         [&](const Patch &p) { return p.mat == &mat; });
        if (watched) handles.push_back(h);
    }
    if (handles.empty())
    {
        _materialHandles.erase(&mat);
    }
    else
    {
        _materialHandles[&mat] = std::move(handles);
    }

    // Register the new watch (or act as a clear-only operation if handle is invalid).
    if (handle == InvalidHandle) return;
    if (handle >= _entries.size()) return;

    Entry &e = _entries[handle];
    Patch p{};
    p.mat = &mat;
    p.binding = binding;
    p.sampler = sampler ? sampler : e.sampler;
    p.fallbackView = fallbackView;
    e.patches.push_back(p);

    auto &matHandles = _materialHandles[&mat];
    if (std::find(matHandles.begin(), matHandles.end(), handle) == matHandles.end())
    {
        matHandles.push_back(handle);
    }

    if (e.state == EntryState::Resident && e.image.imageView != VK_NULL_HANDLE)
    {
        queueWrite(&mat, binding, e.image.imageView, p.sampler);
    }
}

void TextureCache::unwatch(MaterialInstance &mat)
{
    std::lock_guard<std::mutex> lock(_entriesMutex);

    // Callers may destroy the material next, so queued writes cannot wait.
    auto pending = _pendingWrites.find(&mat);
    if (pending != _pendingWrites.end())
    {
        applyWrites(mat, pending->second, true);
        _pendingWrites.erase(pending);
    }

    auto it = _materialHandles.find(&mat);
    if (it == _materialHandles.end()) return;

    for (TextureHandle h : it->second)
    {
        if (h >= _entries.size()) continue;
        auto &patches = _entries[h].patches;
        patches.erase(std::remove_if(patches.begin(), patches.end(),
                                     [&](const Patch &p){ return p.mat == &mat; }),
                      patches.end());
    }
    _materialHandles.erase(it);
}

void TextureCache::markUsed(TextureHandle handle, uint32_t frameIndex)
{
    std::lock_guard<std::mutex> lock(_entriesMutex);
    if (handle == InvalidHandle) return;
    if (handle >= _entries.size()) return;
    _entries[handle].lastUsedFrame = frameIndex;
}

void TextureCache::markMaterialUsed(const MaterialInstance &mat, uint32_t frameIndex)
{
    std::lock_guard<std::mutex> lock(_entriesMutex);
    auto it = _materialHandles.find(&mat);
    if (it == _materialHandles.end()) return;
    for (TextureHandle h : it->second)
    {
        if (h < _entries.size())
        {
            _entries[h].lastUsedFrame = frameIndex;
        }
    }
}

void TextureCache::pin(TextureHandle handle)
{
    std::lock_guard<std::mutex> lock(_entriesMutex);
    if (handle == InvalidHandle) return;
    if (handle >= _entries.size()) return;
    _entries[handle].pinned = true;
}

void TextureCache::unpin(TextureHandle handle)
{
    std::lock_guard<std::mutex> lock(_entriesMutex);
    if (handle == InvalidHandle) return;
    if (handle >= _entries.size()) return;
    _entries[handle].pinned = false;
}

bool TextureCache::isPinned(TextureHandle handle) const
{
    std::lock_guard<std::mutex> lock(_entriesMutex);
    if (handle == InvalidHandle) return false;
    if (handle >= _entries.size()) return false;
    return _entries[handle].pinned;
}

static inline bool file_has_data(const std::filesystem::path &path)
{
    if (path.empty())
    {
        return false;
    }

    std::error_code ec;
    if (!std::filesystem::is_regular_file(path, ec) || ec)
    {
        return false;
    }

    ec.clear();
    return std::filesystem::file_size(path, ec) > 0 && !ec;
}

static inline size_t bytes_per_texel(VkFormat fmt)
{
    switch (fmt)
    {
        case VK_FORMAT_R8_UNORM:
        case VK_FORMAT_R8_SRGB:
            return 1;
        case VK_FORMAT_R8G8_UNORM:
        case VK_FORMAT_R8G8_SRGB:
            return 2;
        case VK_FORMAT_R16_UNORM:
            return 2;
        case VK_FORMAT_R8G8B8A8_UNORM:
        case VK_FORMAT_R8G8B8A8_SRGB:
        case VK_FORMAT_B8G8R8A8_UNORM:
        case VK_FORMAT_B8G8R8A8_SRGB:
            return 4;
        default:
            return 4;
    }
}

static inline VkFormat to_srgb_variant(VkFormat fmt)
{
    switch (fmt)
    {
        case VK_FORMAT_BC1_RGB_UNORM_BLOCK:   return VK_FORMAT_BC1_RGB_SRGB_BLOCK;
        case VK_FORMAT_BC1_RGBA_UNORM_BLOCK:  return VK_FORMAT_BC1_RGBA_SRGB_BLOCK;
        case VK_FORMAT_BC2_UNORM_BLOCK:       return VK_FORMAT_BC2_SRGB_BLOCK;
        case VK_FORMAT_BC3_UNORM_BLOCK:       return VK_FORMAT_BC3_SRGB_BLOCK;
        case VK_FORMAT_BC7_UNORM_BLOCK:       return VK_FORMAT_BC7_SRGB_BLOCK;
        case VK_FORMAT_R8G8B8A8_UNORM:        return VK_FORMAT_R8G8B8A8_SRGB;
        case VK_FORMAT_B8G8R8A8_UNORM:        return VK_FORMAT_B8G8R8A8_SRGB;
        case VK_FORMAT_R8_UNORM:              return VK_FORMAT_R8_SRGB;
        case VK_FORMAT_R8G8_UNORM:            return VK_FORMAT_R8G8_SRGB;
        default: return fmt;
    }
}

static inline VkFormat to_unorm_variant(VkFormat fmt)
{
    switch (fmt)
    {
        case VK_FORMAT_BC1_RGB_SRGB_BLOCK:   return VK_FORMAT_BC1_RGB_UNORM_BLOCK;
        case VK_FORMAT_BC1_RGBA_SRGB_BLOCK:  return VK_FORMAT_BC1_RGBA_UNORM_BLOCK;
        case VK_FORMAT_BC2_SRGB_BLOCK:       return VK_FORMAT_BC2_UNORM_BLOCK;
        case VK_FORMAT_BC3_SRGB_BLOCK:       return VK_FORMAT_BC3_UNORM_BLOCK;
        case VK_FORMAT_BC7_SRGB_BLOCK:       return VK_FORMAT_BC7_UNORM_BLOCK;
        case VK_FORMAT_R8G8B8A8_SRGB:        return VK_FORMAT_R8G8B8A8_UNORM;
        case VK_FORMAT_B8G8R8A8_SRGB:        return VK_FORMAT_B8G8R8A8_UNORM;
        case VK_FORMAT_R8_SRGB:              return VK_FORMAT_R8_UNORM;
        case VK_FORMAT_R8G8_SRGB:            return VK_FORMAT_R8G8_UNORM;
        default: return fmt;
    }
}

static inline float mip_factor_for_levels(uint32_t levels)
{
    if (levels <= 1) return 1.0f;
    // Sum of geometric series for area across mips (base * (1 + 1/4 + ...))
    // factor = (1 - 4^{-L}) / (1 - 1/4) = 4/3 * (1 - 4^{-L})
    float L = static_cast<float>(levels);
    return 1.3333333f * (1.0f - std::pow(0.25f, L));
}

static inline VkFormat choose_format(TextureCache::TextureKey::ChannelsHint hint, bool srgb)
{
    using CH = TextureCache::TextureKey::ChannelsHint;
    switch (hint)
    {
        case CH::R:  return srgb ? VK_FORMAT_R8_SRGB     : VK_FORMAT_R8_UNORM;
        case CH::RG: return srgb ? VK_FORMAT_R8G8_SRGB   : VK_FORMAT_R8G8_UNORM;
        case CH::RGBA:
        case CH::Auto:
        default:     return srgb ? VK_FORMAT_R8G8B8A8_SRGB : VK_FORMAT_R8G8B8A8_UNORM;
    }
}

// Nearest-neighbor downscale-by-2 in-place helper (returns newly allocated buffer)
static std::vector<uint8_t> downscale_half(const unsigned char* src, int w, int h, int comps)
{
    int nw = std::max(1, w / 2);
    int nh = std::max(1, h / 2);
    std::vector<uint8_t> out(static_cast<size_t>(nw) * nh * comps);
    for (int y = 0; y < nh; ++y)
    {
        for (int x = 0; x < nw; ++x)
        {
            int sx = std::min(w - 1, x * 2);
            int sy = std::min(h - 1, y * 2);
            const unsigned char* sp = src + (static_cast<size_t>(sy) * w + sx) * comps;
            unsigned char* dp = out.data() + (static_cast<size_t>(y) * nw + x) * comps;
            std::memcpy(dp, sp, comps);
        }
    }
    return out;
}

static uint32_t effective_cap(uint32_t key_cap, uint32_t global_cap)
{
    if (key_cap == 0) return global_cap;
    if (global_cap == 0) return key_cap;
    return std::min(key_cap, global_cap);
}

// First mip whose larger side fits `cap` (0 = no cap); never skips the last level.
static uint32_t first_level_within(uint32_t w, uint32_t h, uint32_t levels, uint32_t cap)
{
    uint32_t first = 0;
    while (cap > 0 && first + 1 < levels && std::max(w >> first, h >> first) > cap)
    {
        ++first;
    }
    return first;
}

static uint64_t align16(uint64_t v)
{
    return (v + 15u) & ~uint64_t{15u};
}

static bool is_uploadable_ktx_format(VkFormat fmt)
{
    switch (fmt)
    {
        case VK_FORMAT_BC1_RGB_UNORM_BLOCK:
        case VK_FORMAT_BC1_RGB_SRGB_BLOCK:
        case VK_FORMAT_BC1_RGBA_UNORM_BLOCK:
        case VK_FORMAT_BC1_RGBA_SRGB_BLOCK:
        case VK_FORMAT_BC2_UNORM_BLOCK:
        case VK_FORMAT_BC2_SRGB_BLOCK:
        case VK_FORMAT_BC3_UNORM_BLOCK:
        case VK_FORMAT_BC3_SRGB_BLOCK:
        case VK_FORMAT_BC4_UNORM_BLOCK:
        case VK_FORMAT_BC4_SNORM_BLOCK:
        case VK_FORMAT_BC5_UNORM_BLOCK:
        case VK_FORMAT_BC5_SNORM_BLOCK:
        case VK_FORMAT_BC6H_UFLOAT_BLOCK:
        case VK_FORMAT_BC6H_SFLOAT_BLOCK:
        case VK_FORMAT_BC7_UNORM_BLOCK:
        case VK_FORMAT_BC7_SRGB_BLOCK:
        case VK_FORMAT_R8_UNORM:
        case VK_FORMAT_R8_SRGB:
        case VK_FORMAT_R8G8_UNORM:
        case VK_FORMAT_R8G8_SRGB:
        case VK_FORMAT_R8G8B8A8_UNORM:
        case VK_FORMAT_R8G8B8A8_SRGB:
        case VK_FORMAT_B8G8R8A8_UNORM:
        case VK_FORMAT_B8G8R8A8_SRGB:
        case VK_FORMAT_R16_UNORM:
        case VK_FORMAT_R16G16_SFLOAT:
        case VK_FORMAT_R16G16B16A16_SFLOAT:
            return true;
        default:
            return false;
    }
}

struct KtxLevel
{
    uint64_t offset{0};
    uint64_t length{0};
    uint32_t width{0};
    uint32_t height{0};
};

struct KtxPayload
{
    VkFormat format{VK_FORMAT_UNDEFINED};
    uint32_t source_dim{0};
    std::vector<uint8_t> bytes;
    std::vector<KtxLevel> levels;
};

// Copies mips [first, levels) into a packed payload; `level_at` yields {offset, length} in `src`.
template <typename LevelAt>
static void pack_ktx_levels(const uint8_t *src, uint32_t w, uint32_t h, uint32_t first, uint32_t levels,
                            LevelAt level_at, KtxPayload &out)
{
    uint64_t total = 0;
    for (uint32_t l = first; l < levels; ++l) total = align16(total) + level_at(l).second;
    out.bytes.resize(total);
    out.levels.clear();
    uint64_t dst = 0;
    for (uint32_t l = first; l < levels; ++l)
    {
        dst = align16(dst);
        const auto [offset, length] = level_at(l);
        if (src) std::memcpy(out.bytes.data() + dst, src + offset, length);
        out.levels.push_back({dst, length, std::max(1u, w >> l), std::max(1u, h >> l)});
        dst += length;
    }
}

// Reads only the mips that fit `cap` from an uncompressed 2D KTX2. False means fall back to libktx.
static bool read_ktx2_levels(const std::filesystem::path &path, uint32_t cap, KtxPayload &out)
{
    std::ifstream file(path, std::ios::binary);
    uint8_t header[80];
    if (!file.read(reinterpret_cast<char *>(header), sizeof(header))) return false;

    static constexpr uint8_t k_ident[12] = {0xAB, 'K', 'T', 'X', ' ', '2', '0', 0xBB, '\r', '\n', 0x1A, '\n'};
    if (std::memcmp(header, k_ident, sizeof(k_ident)) != 0) return false;

    const auto u32 = [&](size_t offset) {
        uint32_t v = 0;
        std::memcpy(&v, header + offset, sizeof(v));
        return v;
    };
    const auto format = static_cast<VkFormat>(u32(12));
    const uint32_t w = u32(20), h = u32(24), depth = u32(28), layers = u32(32), faces = u32(36);
    const uint32_t levels = std::max(1u, u32(40));
    const uint32_t scheme = u32(44);
    if (scheme != 0 || depth > 0 || layers > 1 || faces != 1 || w == 0 || h == 0 ||
        !is_uploadable_ktx_format(format))
    {
        return false;
    }

    std::vector<uint64_t> index(static_cast<size_t>(levels) * 3u); // {offset, length, uncompressed}
    if (!file.read(reinterpret_cast<char *>(index.data()), static_cast<std::streamsize>(index.size() * 8u)))
    {
        return false;
    }

    const auto level_at = [&](uint32_t l) { return std::pair{index[l * 3u], index[l * 3u + 1u]}; };
    const uint32_t first = first_level_within(w, h, levels, cap);
    pack_ktx_levels(nullptr, w, h, first, levels, level_at, out);
    for (uint32_t i = 0; i < out.levels.size(); ++i)
    {
        const KtxLevel &lv = out.levels[i];
        file.seekg(static_cast<std::streamoff>(level_at(first + i).first));
        if (!file.read(reinterpret_cast<char *>(out.bytes.data() + lv.offset), static_cast<std::streamsize>(lv.length)))
        {
            return false;
        }
    }
    out.format = format;
    out.source_dim = std::max(w, h);
    return true;
}

// Larger side after mip-halving `source_dim` until it fits `cap` (0 = no cap).
static uint32_t capped_dim(uint32_t source_dim, uint32_t cap)
{
    while (cap > 0 && source_dim > cap && source_dim > 1) source_dim >>= 1;
    return source_dim;
}

bool TextureCache::needsReload(const Entry &e) const
{
    const bool has_source = e.key.kind == TextureKey::SourceKind::FilePath || !e.bytes.empty();
    if (e.sourceDim == 0 || !has_source) return false;

    const uint32_t loaded = std::max(e.image.imageExtent.width, e.image.imageExtent.height);
    const uint32_t cap = effective_cap(e.key.maxDimension, _maxUploadDimension);
    return capped_dim(e.sourceDim, cap) != loaded;
}

void TextureCache::patchReadyEntry(const Entry &e)
{
    if (e.state != EntryState::Resident) return;
    for (const Patch &p : e.patches)
    {
        queueWrite(p.mat, p.binding, e.image.imageView, p.sampler ? p.sampler : e.sampler);
    }
}

void TextureCache::patchToFallback(const Entry &e)
{
    for (const Patch &p : e.patches)
    {
        if (p.fallbackView == VK_NULL_HANDLE) continue;
        queueWrite(p.mat, p.binding, p.fallbackView, p.sampler ? p.sampler : e.sampler);
    }
}

uint32_t TextureCache::currentFrame() const
{
    return _context ? _context->frameIndex : 0u;
}

void TextureCache::queueWrite(MaterialInstance *mat, uint32_t binding, VkImageView view, VkSampler sampler)
{
    if (!mat || view == VK_NULL_HANDLE) return;
    auto &writes = _pendingWrites[mat];
    auto it = std::find_if(writes.begin(), writes.end(),
                           [&](const SetWrite &w) { return w.binding == binding; });
    if (it != writes.end())
    {
        // Retired images still depend on the first pending write to this binding.
        it->view = view;
        it->sampler = sampler;
    }
    else
    {
        writes.push_back(SetWrite{binding, view, sampler, ++_writeSeq});
    }
}

bool TextureCache::applyWrites(MaterialInstance &mat, const std::vector<SetWrite> &writes, bool force)
{
    if (!_context || !_context->getDevice() || mat.materialSet == VK_NULL_HANDLE) return true;
    const VkDevice device = _context->getDevice()->device();
    const uint32_t now = currentFrame();

    VkDescriptorSet target = mat.materialSet;
    bool swap = false;
    if (mat.spareSet != VK_NULL_HANDLE && mat.bindingCount > 0)
    {
        // Frames up to the swap frame may use the old set; frame N waits for N-FRAME_OVERLAP.
        auto stamp = _swapFrames.find(&mat);
        swap = stamp == _swapFrames.end() || now - stamp->second >= FRAME_OVERLAP;
        if (!swap && !force) return false;
    }

    if (swap)
    {
        std::vector<VkCopyDescriptorSet> copies(mat.bindingCount);
        for (uint32_t b = 0; b < mat.bindingCount; ++b)
        {
            copies[b] = VkCopyDescriptorSet{
                .sType = VK_STRUCTURE_TYPE_COPY_DESCRIPTOR_SET,
                .srcSet = mat.materialSet,
                .srcBinding = b,
                .dstSet = mat.spareSet,
                .dstBinding = b,
                .descriptorCount = 1,
            };
        }
        vkUpdateDescriptorSets(device, 0, nullptr, static_cast<uint32_t>(copies.size()), copies.data());
        target = mat.spareSet;
    }
    else
    {
        // No idle set to write: wait until no submitted frame reads this one.
        _context->getDevice()->wait_for_submitted_frame();
    }

    DescriptorWriter writer;
    for (const SetWrite &w : writes)
    {
        writer.write_image(static_cast<int>(w.binding), w.view, w.sampler,
                           VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
                           VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER);
    }
    writer.update_set(device, target);

    if (swap)
    {
        std::swap(mat.materialSet, mat.spareSet);
        _swapFrames[&mat] = now;
    }
    return true;
}

void TextureCache::flushWrites()
{
    const uint32_t now = currentFrame();
    uint64_t minPending = std::numeric_limits<uint64_t>::max();
    for (auto it = _pendingWrites.begin(); it != _pendingWrites.end();)
    {
        if (applyWrites(*it->first, it->second, false))
        {
            it = _pendingWrites.erase(it);
            continue;
        }
        for (const SetWrite &w : it->second) minPending = std::min(minPending, w.seq);
        ++it;
    }

    for (auto it = _swapFrames.begin(); it != _swapFrames.end();)
    {
        if (now - it->second >= FRAME_OVERLAP) it = _swapFrames.erase(it);
        else ++it;
    }

    for (auto it = _retiredImages.begin(); it != _retiredImages.end();)
    {
        if (!it->applied && it->seq < minPending)
        {
            it->applied = true;
            it->appliedFrame = now;
        }
        if (it->applied && now - it->appliedFrame >= FRAME_OVERLAP)
        {
            if (_context && _context->getResources()) _context->getResources()->destroy_image(it->image);
            it = _retiredImages.erase(it);
            continue;
        }
        ++it;
    }
}

void TextureCache::retireImage(AllocatedImage &image)
{
    if (image.image != VK_NULL_HANDLE)
    {
        _retiredImages.push_back(RetiredImage{image, _writeSeq});
    }
    image = {};
}

void TextureCache::pumpLoads(ResourceManager &rm, FrameResources &)
{
    std::lock_guard<std::mutex> lock(_entriesMutex);
    // Simple throttle to avoid massive spikes.
    int started = 0;
    const uint32_t now = _context ? _context->frameIndex : 0u;
    // First, drain decoded results with a byte budget.
    size_t admitted = drainReadyUploads(rm, _maxBytesPerPump);

    // If we exhausted the budget, avoid scheduling more decodes this frame.
    bool budgetRemaining = (admitted < _maxBytesPerPump);

    for (auto &e : _entries)
    {
        // Allow both Unloaded and Evicted entries to start work if seen again.
        if (e.state == EntryState::Unloaded || e.state == EntryState::Evicted)
        {
            // Visibility-driven residency: start uploads for recently-used textures,
            // but always allow pinned textures (UI/critical assets).
            bool recentlyUsed = e.pinned;
            if (_context)
            {
                // Schedule when first seen (previous frame) or if seen again.
                recentlyUsed = recentlyUsed || (now == 0u) || (now - e.lastUsedFrame <= 1u);
            }
            // Gate reload attempts to avoid rapid oscillation right after eviction.
            bool cooldownPassed = (now >= e.nextAttemptFrame);
            if (recentlyUsed && cooldownPassed && budgetRemaining)
            {
                e.state = EntryState::Loading;
                e.reloading = false;
                enqueueDecode(e);
                if (++started >= _maxLoadsPerPump) break;
            }
        }
    }

    // Drain any remaining decoded results if we still have headroom.
    if (budgetRemaining)
    {
        admitted += drainReadyUploads(rm, _maxBytesPerPump - admitted);
    }
    _lastPumpUploadedBytes.store(admitted, std::memory_order_relaxed);

    // Optionally trim retained compressed sources to CPU budget.
    evictCpuToBudget();

    flushWrites();
}

void TextureCache::evictToBudget(size_t budgetBytes)
{
    std::lock_guard<std::mutex> lock(_entriesMutex);
    if (_residentBytes <= budgetBytes) return;

    // Gather candidates
    std::vector<std::pair<TextureHandle, uint32_t>> order;
    order.reserve(_entries.size());
    for (TextureHandle h = 0; h < _entries.size(); ++h)
    {
        const auto &e = _entries[h];
        if (e.state == EntryState::Resident && !e.pinned)
        {
            order.emplace_back(h, e.lastUsedFrame);
        }
    }
    std::sort(order.begin(), order.end(), [](auto &a, auto &b) { return a.second < b.second; });

    const uint32_t now = _context ? _context->frameIndex : 0u;
    for (auto &pair : order)
    {
        if (_residentBytes <= budgetBytes) break;
        TextureHandle h = pair.first;
        Entry &e = _entries[h];
        if (e.state != EntryState::Resident) continue;
        // Never evict pinned textures
        if (e.pinned) continue;
        // Prefer not to evict textures used this frame unless strictly necessary.
        if (e.lastUsedFrame == now) continue;

        // Rewrite watchers back to fallback before destroying
        patchToFallback(e);

        Logger::debug("[TextureCache] evictToBudget retire handle={} path='{}' bytes={} residentBytesBefore={}",
                      h,
                      e.path.empty() ? "<bytes>" : e.path,
                      e.sizeBytes,
                      _residentBytes);
        retireImage(e.image);
        e.state = EntryState::Evicted;
        e.lastEvictedFrame = now;
        e.nextAttemptFrame = std::max(e.nextAttemptFrame, now + _reloadCooldownFrames);
        if (_residentBytes >= e.sizeBytes) _residentBytes -= e.sizeBytes; else _residentBytes = 0;
    }
}

bool TextureCache::unload(TextureHandle handle, bool drop_source_bytes)
{
    std::lock_guard<std::mutex> lock(_entriesMutex);
    if (handle == InvalidHandle) return false;
    if (handle >= _entries.size()) return false;

    Entry &e = _entries[handle];
    const uint32_t now = _context ? _context->frameIndex : 0u;

    // Invalidate any in-flight decode results for this entry.
    e.generation++;

    // Drop queued decode requests for this handle.
    {
        std::lock_guard<std::mutex> lk(_qMutex);
        _queue.erase(std::remove_if(_queue.begin(), _queue.end(),
                                    [&](const DecodeRequest &rq) { return rq.handle == handle; }),
                     _queue.end());
    }

    // Drop already-decoded results waiting for upload for this handle.
    {
        std::lock_guard<std::mutex> lk(_readyMutex);
        for (auto it = _ready.begin(); it != _ready.end();)
        {
            if (it->handle == handle)
            {
                if (it->heap)
                {
                    stbi_image_free(it->heap);
                    it->heap = nullptr;
                }
                it = _ready.erase(it);
            }
            else
            {
                ++it;
            }
        }
    }

    // If resident, patch watchers back to fallback and destroy the image.
    if (e.state == EntryState::Resident && e.image.image != VK_NULL_HANDLE)
    {
        patchToFallback(e);

        if (_context && _context->getResources())
        {
            Logger::debug("[TextureCache] unload retire handle={} path='{}' bytes={} residentBytesBefore={}",
                          handle,
                          e.path.empty() ? "<bytes>" : e.path,
                          e.sizeBytes,
                          _residentBytes);
        }

        retireImage(e.image);
        if (_residentBytes >= e.sizeBytes) _residentBytes -= e.sizeBytes; else _residentBytes = 0;
    }

    e.state = EntryState::Evicted;
    e.lastEvictedFrame = now;
    e.nextAttemptFrame = std::max(e.nextAttemptFrame, now + _reloadCooldownFrames);

    if (drop_source_bytes)
    {
        this->dropSourceBytes(e);
    }

    return true;
}

void TextureCache::enqueueDecode(Entry &e)
{
    // Callers hold _entriesMutex. Workers use the cap captured here for the entire decode.
    DecodeRequest rq{};
    rq.handle = static_cast<TextureHandle>(&e - _entries.data());
    rq.generation = ++e.generation;
    rq.maxDimension = effective_cap(e.key.maxDimension, _maxUploadDimension);
    rq.key = e.key;
    if (e.key.kind == TextureKey::SourceKind::FilePath) rq.path = e.path; else rq.bytes = e.bytes;
    {
        std::lock_guard<std::mutex> lk(_qMutex);
        _queue.push_back(std::move(rq));
    }
    _qCV.notify_one();
}

void TextureCache::workerLoop()
{
    while (_running)
    {
        DecodeRequest rq{};
        {
            std::unique_lock<std::mutex> lk(_qMutex);
            _qCV.wait(lk, [this]{ return !_running || !_queue.empty(); });
            if (!_running) break;
            rq = std::move(_queue.front());
            _queue.pop_front();
        }

        DecodedResult out{};
        out.handle = rq.handle;
        out.generation = rq.generation;
        out.maxDimension = rq.maxDimension;
        out.mipmapped = rq.key.mipmapped;
        out.srgb = rq.key.srgb;
        out.channels = rq.key.channels;
        out.mipClampLevels = rq.key.mipClampLevels;
        const uint32_t cap = rq.maxDimension;

        // 1) Prefer KTX2 when source is a file path and a .ktx2 version exists
        if (rq.key.kind == TextureKey::SourceKind::FilePath)
        {
            std::filesystem::path p = rq.path;
            std::filesystem::path ktxPath;
            if (p.extension() == ".ktx2")
            {
                ktxPath = p;
            }
            else
            {
                ktxPath = p;
                ktxPath.replace_extension(".ktx2");
            }
            bool hasKTX2 = file_has_data(ktxPath);
            KtxPayload payload{};
            bool loaded = hasKTX2 && read_ktx2_levels(ktxPath, cap, payload);
            if (hasKTX2 && !loaded)
            {
                // Supercompressed, Basis, or array/cube layouts go through libktx.
                ktxTexture2* ktex = nullptr;
                ktxResult kres = ktxTexture2_CreateFromNamedFile(ktxPath.string().c_str(), KTX_TEXTURE_CREATE_LOAD_IMAGE_DATA_BIT, &ktex);
                if (kres != KTX_SUCCESS || !ktex)
                {
                    Logger::error("[TextureCache] libktx open failed for '{}': {}", ktxPath.string(), ktxErrorString(kres));
                }
                else
                {
                    if (ktxTexture2_NeedsTranscoding(ktex))
                    {
                        ktx_transcode_fmt_e target = KTX_TTF_BC7_RGBA;
                        if (rq.key.channels == TextureKey::ChannelsHint::R)
                        {
                            target = KTX_TTF_BC4_R;
                        }
                        else if (rq.key.channels == TextureKey::ChannelsHint::RG)
                        {
                            target = KTX_TTF_BC5_RG;
                        }
                        kres = ktxTexture2_TranscodeBasis(ktex, target, 0);
                        if (kres != KTX_SUCCESS)
                        {
                            Logger::error("[TextureCache] libktx transcode failed for '{}': {}", ktxPath.string(), ktxErrorString(kres));
                        }
                    }

                    const VkFormat vkfmt = static_cast<VkFormat>(ktex->vkFormat);
                    if (kres == KTX_SUCCESS && !is_uploadable_ktx_format(vkfmt))
                    {
                        Logger::warn("[TextureCache] libktx returned unsupported KTX2 format {} -- skipping KTX2", string_VkFormat(vkfmt));
                    }
                    else if (kres == KTX_SUCCESS)
                    {
                        const uint32_t mipLevels = ktex->numLevels;
                        const uint32_t first = first_level_within(ktex->baseWidth, ktex->baseHeight, mipLevels, cap);
                        const auto level_at = [&](uint32_t mip) {
                            ktx_size_t off = 0;
                            ktxTexture_GetImageOffset(ktxTexture(ktex), mip, 0, 0, &off);
                            return std::pair{static_cast<uint64_t>(off),
                                             static_cast<uint64_t>(ktxTexture_GetImageSize(ktxTexture(ktex), mip))};
                        };
                        pack_ktx_levels(ktxTexture_GetData(ktxTexture(ktex)), ktex->baseWidth, ktex->baseHeight,
                                        first, mipLevels, level_at, payload);
                        payload.format = vkfmt;
                        payload.source_dim = std::max(ktex->baseWidth, ktex->baseHeight);
                        loaded = true;
                    }
                    ktxTexture_Destroy(ktxTexture(ktex));
                }
            }

            if (loaded && !payload.levels.empty())
            {
                out.isKTX2 = true;
                out.ktxFormat = payload.format;
                out.ktxMipLevels = static_cast<uint32_t>(payload.levels.size());
                out.sourceDim = payload.source_dim;
                out.width = static_cast<int>(payload.levels[0].width);
                out.height = static_cast<int>(payload.levels[0].height);
                out.ktx.bytes = std::move(payload.bytes);
                out.ktx.levels.clear();
                out.ktx.levels.reserve(payload.levels.size());
                for (const KtxLevel &lv : payload.levels)
                {
                    out.ktx.levels.push_back({lv.offset, lv.length, lv.width, lv.height});
                }
            }
            else if (!hasKTX2 && p.extension() == ".ktx2")
            {
                Logger::warn("[TextureCache] Requested .ktx2 '{}' but file missing or empty", p.string());
            }
        }

        // 2) Raster fallback via stb_image if not KTX2 or unsupported
        if (!out.isKTX2)
        {
            int w = 0, h = 0, comp = 0;
            unsigned char *data = nullptr;
            if (rq.key.kind == TextureKey::SourceKind::FilePath)
            {
                data = stbi_load(rq.path.c_str(), &w, &h, &comp, 4);
            }
            else if (!rq.bytes.empty())
            {
                data = stbi_load_from_memory(rq.bytes.data(), static_cast<int>(rq.bytes.size()), &w, &h, &comp, 4);
            }

            out.width = w;
            out.height = h;
            out.sourceDim = static_cast<uint32_t>(std::max(w, h));
            if (data && w > 0 && h > 0)
            {
                // Progressive downscale if requested
                if (cap > 0 && (w > static_cast<int>(cap) || h > static_cast<int>(cap)))
                {
                    std::vector<uint8_t> scaled;
                    scaled.assign(data, data + static_cast<size_t>(w) * h * 4);
                    int cw = w, ch = h;
                    while (cw > static_cast<int>(cap) || ch > static_cast<int>(cap))
                    {
                        auto tmp = downscale_half(scaled.data(), cw, ch, 4);
                        scaled.swap(tmp);
                        cw = std::max(1, cw / 2);
                        ch = std::max(1, ch / 2);
                    }
                    stbi_image_free(data);
                    out.rgba = std::move(scaled);
                    out.width = cw;
                    out.height = ch;
                }
                else
                {
                    out.heap = data;
                    out.heapBytes = static_cast<size_t>(w) * static_cast<size_t>(h) * 4u;
                }
            }
            else if (data)
            {
                stbi_image_free(data);
            }
        }

        {
            std::lock_guard<std::mutex> lk(_readyMutex);
            _ready.push_back(std::move(out));
        }
    }
}

size_t TextureCache::drainReadyUploads(ResourceManager &rm, size_t budgetBytes)
{
    std::deque<DecodedResult> local;
    {
        std::lock_guard<std::mutex> lk(_readyMutex);
        if (_ready.empty()) return 0;
        local.swap(_ready);
    }

    size_t admitted = 0;
    for (auto &res : local)
    {
        const uint32_t now = _context ? _context->frameIndex : 0u;
        if (res.handle == InvalidHandle || res.handle >= _entries.size())
        {
            if (res.heap) { stbi_image_free(res.heap); res.heap = nullptr; }
            continue;
        }

        Entry &e = _entries[res.handle];

        // Drop stale results from cancelled, evicted, or unloaded requests.
        // A reload keeps the old image bound until its replacement is uploaded.
        const bool reload = e.reloading && e.state == EntryState::Resident;
        if (res.generation != e.generation || (e.state != EntryState::Loading && !reload))
        {
            if (res.heap) { stbi_image_free(res.heap); res.heap = nullptr; }
            continue;
        }
        if (res.maxDimension != effective_cap(e.key.maxDimension, _maxUploadDimension))
        {
            if (res.heap) { stbi_image_free(res.heap); res.heap = nullptr; }
            if (reload && !needsReload(e))
            {
                e.reloading = false;
            }
            else
            {
                enqueueDecode(e);
            }
            continue;
        }
        const auto fail = [&]() {
            if (res.heap) { stbi_image_free(res.heap); res.heap = nullptr; }
            if (reload)
            {
                e.reloading = false; // keep the old image
                return;
            }
            e.state = EntryState::Evicted;
            e.lastEvictedFrame = now;
            e.nextAttemptFrame = std::max(e.nextAttemptFrame, now + _reloadCooldownFrames);
        };

        if (!res.isKTX2 && ((res.heap == nullptr && res.rgba.empty()) || res.width <= 0 || res.height <= 0))
        {
            fail(); // failed decode; keep fallback
            continue;
        }

        VkExtent3D extent{static_cast<uint32_t>(std::max(0, res.width)), static_cast<uint32_t>(std::max(0, res.height)), 1u};
        TextureKey::ChannelsHint hint = (e.key.channels == TextureKey::ChannelsHint::Auto)
                                            ? TextureKey::ChannelsHint::Auto
                                            : e.key.channels;

        size_t expectedBytes = 0;
        VkFormat fmt = VK_FORMAT_UNDEFINED;
        uint32_t desiredLevels = 1;
        if (res.isKTX2)
        {
            fmt = res.ktxFormat;
            // Nudge format to sRGB/UNORM variant based on request to avoid gamma mistakes
            VkFormat reqFmt = e.key.srgb ? to_srgb_variant(fmt) : to_unorm_variant(fmt);
            if (reqFmt != fmt)
            {
                fmt = reqFmt;
                Logger::debug("[TextureCache] Overriding KTX2 format to {} based on request (original {})",
                              string_VkFormat(fmt), string_VkFormat(res.ktxFormat));
            }
            desiredLevels = res.ktxMipLevels;
            for (const auto &lv : res.ktx.levels) expectedBytes += static_cast<size_t>(lv.length);
        }
        else
        {
            fmt = choose_format(hint, res.srgb);
            if (res.mipmapped)
            {
                if (res.mipClampLevels > 0) desiredLevels = res.mipClampLevels;
                else desiredLevels = static_cast<uint32_t>(std::floor(std::log2(std::max(extent.width, extent.height)))) + 1u;
            }
            const float mipFactor = res.mipmapped ? mip_factor_for_levels(desiredLevels) : 1.0f;
            expectedBytes = static_cast<size_t>(extent.width) * extent.height * bytes_per_texel(fmt) * mipFactor;
        }

        // Byte budget for this pump (frame)
        if (admitted + expectedBytes > budgetBytes)
        {
            // push back to be retried next frame/pump
            std::lock_guard<std::mutex> lk(_readyMutex);
            _ready.push_front(std::move(res));
            continue;
        }

        if (_gpuBudgetBytes != std::numeric_limits<size_t>::max())
        {
            // A reload frees the image it replaces.
            const size_t replaced = reload ? std::min(e.sizeBytes, _residentBytes) : 0u;
            const auto projected = [&]() { return _residentBytes - std::min(replaced, _residentBytes) + expectedBytes; };
            if (projected() > _gpuBudgetBytes)
            {
                size_t need = projected() - _gpuBudgetBytes;
                (void)tryMakeSpace(need, now);
            }
            if (projected() > _gpuBudgetBytes)
            {
                // Not enough space even after eviction → back off; free decode heap
                fail();
                continue;
            }
        }

        AllocatedImage replaced_image{};
        if (reload)
        {
            replaced_image = e.image;
            e.image = {};
            if (_residentBytes >= e.sizeBytes) _residentBytes -= e.sizeBytes; else _residentBytes = 0;
            e.reloading = false;
        }
        e.sourceDim = res.sourceDim;

        if (res.isKTX2)
        {
            // Basic format support check: ensure the GPU can sample this format
            bool supported = true;
            if (_context && _context->getDevice())
            {
                VkFormatProperties props{};
                vkGetPhysicalDeviceFormatProperties(_context->getDevice()->physicalDevice(), fmt, &props);
                supported = (props.optimalTilingFeatures & VK_FORMAT_FEATURE_SAMPLED_IMAGE_BIT) != 0;
            }

            if (!supported)
            {
                VkFormatProperties props{};
                if (_context && _context->getDevice())
                {
                    vkGetPhysicalDeviceFormatProperties(_context->getDevice()->physicalDevice(), fmt, &props);
                }
                Logger::warn("[TextureCache] KTX2 format unsupported: format={} (optimalFeatures=0x{:08x}) -- fallback raster for {}",
                              string_VkFormat(fmt), props.optimalTilingFeatures, e.path);
                // Fall back to raster path: requeue by synthesizing a non-KTX result
                // Attempt synchronous fallback decode from file if available.
                int fw = 0, fh = 0, comp = 0;
                unsigned char *fdata = nullptr;
                if (e.key.kind == TextureKey::SourceKind::FilePath)
                {
                    fdata = stbi_load(e.path.c_str(), &fw, &fh, &comp, 4);
                }
                if (!fdata)
                {
                    if (reload)
                    {
                        e.image = replaced_image; // keep the old image
                        _residentBytes += e.sizeBytes;
                        continue;
                    }
                    e.state = EntryState::Evicted;
                    continue;
                }
                VkExtent3D fext{ (uint32_t)fw, (uint32_t)fh, 1 };
                VkFormat ffmt = choose_format(hint, res.srgb);
                uint32_t mips = (res.mipmapped) ? static_cast<uint32_t>(std::floor(std::log2(std::max(fext.width, fext.height)))) + 1u : 1u;
                e.image = rm.create_image(fdata, fext, ffmt, VK_IMAGE_USAGE_SAMPLED_BIT, res.mipmapped, mips);
                stbi_image_free(fdata);
                e.sizeBytes = static_cast<size_t>(fext.width) * fext.height * bytes_per_texel(ffmt) * (res.mipmapped ? mip_factor_for_levels(mips) : 1.0f);
            }
            else
            {
                // Prepare level table for ResourceManager
                std::vector<ResourceManager::MipLevelCopy> levels;
                levels.reserve(res.ktx.levels.size());
                for (const auto &lv : res.ktx.levels)
                {
                    levels.push_back(ResourceManager::MipLevelCopy{ lv.offset, lv.length, lv.width, lv.height });
                }
                Logger::debug("[TextureCache] upload KTX2 handle={} fmt={} levels={} size={}x{} srgb={} path='{}'",
                              res.handle,
                              string_VkFormat(fmt),
                              res.ktxMipLevels,
                              extent.width,
                              extent.height,
                              res.srgb,
                              e.path);
                e.image = rm.create_image_compressed(res.ktx.bytes.data(), res.ktx.bytes.size(), fmt, levels);
                e.sizeBytes = expectedBytes;
            }
        }
        else
        {
            // Optionally repack channels to R or RG to save memory
            std::vector<uint8_t> packed;
            const void *src = nullptr;
            if (hint == TextureKey::ChannelsHint::R)
            {
                packed.resize(static_cast<size_t>(extent.width) * extent.height);
                const uint8_t* in = res.heap ? res.heap : res.rgba.data();
                for (size_t i = 0, px = static_cast<size_t>(extent.width) * extent.height; i < px; ++i)
                {
                    packed[i] = in[i * 4 + 0];
                }
                src = packed.data();
            }
            else if (hint == TextureKey::ChannelsHint::RG)
            {
                packed.resize(static_cast<size_t>(extent.width) * extent.height * 2);
                const uint8_t* in = res.heap ? res.heap : res.rgba.data();
                for (size_t i = 0, px = static_cast<size_t>(extent.width) * extent.height; i < px; ++i)
                {
                    packed[i * 2 + 0] = in[i * 4 + 0];
                    packed[i * 2 + 1] = in[i * 4 + 1];
                }
                src = packed.data();
            }
            else
            {
                src = res.heap ? static_cast<const void *>(res.heap)
                               : static_cast<const void *>(res.rgba.data());
            }

            uint32_t mipOverride = (res.mipmapped ? desiredLevels : 1);
            Logger::debug("[TextureCache] upload raster handle={} fmt={} levels={} size={}x{} srgb={} path='{}'",
                          res.handle,
                          string_VkFormat(fmt),
                          mipOverride,
                          extent.width,
                          extent.height,
                          res.srgb,
                          e.path);
            e.image = rm.create_image(src, extent, fmt, VK_IMAGE_USAGE_SAMPLED_BIT, res.mipmapped, mipOverride);
            e.sizeBytes = expectedBytes;
        }

        if (vmaDebugEnabled())
        {
            std::string name = e.key.kind == TextureKey::SourceKind::FilePath ? e.path : std::string("tex.bytes");
            vmaSetAllocationName(_context->getDevice()->allocator(), e.image.allocation, name.c_str());
        }

        _residentBytes += e.sizeBytes;
        e.state = EntryState::Resident;
        e.lastUsedFrame = now; // Keep the image alive through this frame's queued upload.
        e.nextAttemptFrame = 0; // clear backoff after success

        // Drop source bytes if policy says so (only for Bytes-backed keys).
        if (!_keepSourceBytes && e.key.kind == TextureKey::SourceKind::Bytes)
        {
            dropSourceBytes(e);
        }

        // Free temporary decode heap if present
        if (res.heap)
        {
            stbi_image_free(res.heap);
        }

        // Patch descriptors now; data becomes valid before sampling due to RG upload pass
        patchReadyEntry(e);
        // Retire after the new writes are queued so the old view outlives them.
        retireImage(replaced_image);
        admitted += expectedBytes;
    }
    return admitted;
}

void TextureCache::dropSourceBytes(Entry &e)
{
    if (e.bytes.empty()) return;
    if (e.key.kind != TextureKey::SourceKind::Bytes) return;
    if (_cpuSourceBytes >= e.bytes.size()) _cpuSourceBytes -= e.bytes.size();
    e.bytes.clear();
    e.bytes.shrink_to_fit();
    e.path.clear();
}

void TextureCache::evictCpuToBudget()
{
    if (_cpuSourceBytes <= _cpuSourceBudget) return;
    // Collect candidates: Resident entries with retained bytes
    std::vector<TextureHandle> cands;
    cands.reserve(_entries.size());
    for (TextureHandle h = 0; h < _entries.size(); ++h)
    {
        const Entry &e = _entries[h];
        if (e.state == EntryState::Resident && !e.bytes.empty() && e.key.kind == TextureKey::SourceKind::Bytes)
        {
            cands.push_back(h);
        }
    }
    // LRU-ish: sort by lastUsed ascending
    std::sort(cands.begin(), cands.end(), [&](TextureHandle a, TextureHandle b){
        return _entries[a].lastUsedFrame < _entries[b].lastUsedFrame;
    });
    for (TextureHandle h : cands)
    {
        if (_cpuSourceBytes <= _cpuSourceBudget) break;
        dropSourceBytes(_entries[h]);
    }
}

bool TextureCache::tryMakeSpace(size_t bytesNeeded, uint32_t now)
{
    if (bytesNeeded == 0) return true;
    if (_residentBytes == 0) return false;

    // Collect candidates that were not used this frame, oldest first
    std::vector<std::pair<TextureHandle, uint32_t>> order;
    order.reserve(_entries.size());
    for (TextureHandle h = 0; h < _entries.size(); ++h)
    {
        const auto &e = _entries[h];
        if (e.state == EntryState::Resident && e.lastUsedFrame != now && !e.pinned)
        {
            order.emplace_back(h, e.lastUsedFrame);
        }
    }
    std::sort(order.begin(), order.end(), [](auto &a, auto &b) { return a.second < b.second; });

    size_t freed = 0;
    for (auto &pair : order)
    {
        if (freed >= bytesNeeded) break;
        TextureHandle h = pair.first;
        Entry &e = _entries[h];
        if (e.state != EntryState::Resident) continue;
        // Never evict pinned textures
        if (e.pinned) continue;

        patchToFallback(e);
        Logger::debug("[TextureCache] tryMakeSpace retire handle={} path='{}' bytes={} residentBytesBefore={}",
                      h,
                      e.path.empty() ? "<bytes>" : e.path,
                      e.sizeBytes,
                      _residentBytes);
        retireImage(e.image);
        e.state = EntryState::Evicted;
        e.lastEvictedFrame = now;
        e.nextAttemptFrame = std::max(e.nextAttemptFrame, now + _reloadCooldownFrames);
        if (_residentBytes >= e.sizeBytes) _residentBytes -= e.sizeBytes; else _residentBytes = 0;
        freed += e.sizeBytes;
    }
    return freed >= bytesNeeded;
}

void TextureCache::debugSnapshot(std::vector<DebugRow> &outRows, DebugStats &outStats) const
{
    std::lock_guard<std::mutex> lock(_entriesMutex);
    outRows.clear();
    outStats = DebugStats{};
    outStats.residentBytes = _residentBytes;

    for (const auto &e : _entries)
    {
        switch (e.state)
        {
            case EntryState::Resident: outStats.countResident++; break;
            case EntryState::Evicted:  outStats.countEvicted++;  break;
            case EntryState::Unloaded: outStats.countUnloaded++; break;
            case EntryState::Loading: /* ignore */ break;
        }

        DebugRow row{};
        if (e.key.kind == TextureKey::SourceKind::FilePath)
        {
            row.name = e.path.empty() ? std::string("<path>") : e.path;
        }
        else
        {
            row.name = std::string("<bytes> (") + std::to_string(e.bytes.size()) + ")";
        }
        if (e.state == EntryState::Resident && e.image.image)
        {
            row.name += std::string(" [") + string_VkFormat(e.image.imageFormat) + "]";
        }
        row.bytes = e.sizeBytes;
        row.lastUsed = e.lastUsedFrame;
        row.state = static_cast<uint8_t>(e.state);
        outRows.push_back(std::move(row));
    }
    std::sort(outRows.begin(), outRows.end(), [](const DebugRow &a, const DebugRow &b) {
        return a.bytes > b.bytes;
    });
}

TextureCache::EntryState TextureCache::state(TextureHandle handle) const
{
    std::lock_guard<std::mutex> lock(_entriesMutex);
    if (handle == InvalidHandle) return EntryState::Unloaded;
    if (handle >= _entries.size()) return EntryState::Unloaded;
    return _entries[handle].state;
}

size_t TextureCache::residentBytes() const
{
    std::lock_guard<std::mutex> lock(_entriesMutex);
    return _residentBytes;
}

size_t TextureCache::cpuSourceBytes() const
{
    std::lock_guard<std::mutex> lock(_entriesMutex);
    return _cpuSourceBytes;
}

VkImageView TextureCache::imageView(TextureHandle handle) const
{
    std::lock_guard<std::mutex> lock(_entriesMutex);
    if (handle == InvalidHandle) return VK_NULL_HANDLE;
    if (handle >= _entries.size()) return VK_NULL_HANDLE;

    const Entry &e = _entries[handle];
    if (e.state != EntryState::Resident) return VK_NULL_HANDLE;
    return e.image.imageView;
}

void TextureCache::setMaxUploadDimension(uint32_t dim)
{
    std::lock_guard<std::mutex> lock(_entriesMutex);
    if (dim == _maxUploadDimension) return;
    _maxUploadDimension = dim;

    size_t queued = 0;
    for (Entry &e : _entries)
    {
        // Pending decodes are checked against the latest cap before upload.
        if (e.state != EntryState::Resident || e.reloading || !needsReload(e)) continue;
        e.reloading = true;
        enqueueDecode(e);
        ++queued;
    }
    if (queued > 0)
    {
        Logger::info("[TextureCache] max upload dimension {} -> reloading {} textures", dim, queued);
    }
}

uint32_t TextureCache::maxUploadDimension() const
{
    std::lock_guard<std::mutex> lock(_entriesMutex);
    return _maxUploadDimension;
}

VkExtent3D TextureCache::extent(TextureHandle handle) const
{
    std::lock_guard<std::mutex> lock(_entriesMutex);
    if (handle >= _entries.size() || _entries[handle].state != EntryState::Resident) return {};
    return _entries[handle].image.imageExtent;
}

bool TextureCache::loading() const
{
    std::lock_guard<std::mutex> lock(_entriesMutex);
    return !_pendingWrites.empty() || std::any_of(_entries.begin(), _entries.end(),
                       [](const Entry &entry) { return entry.state == EntryState::Loading || entry.reloading; });
}

size_t TextureCache::decode_queue_depth() const
{
    std::lock_guard<std::mutex> lk(_qMutex);
    return _queue.size();
}

size_t TextureCache::ready_queue_depth() const
{
    std::lock_guard<std::mutex> lk(_readyMutex);
    return _ready.size();
}
