#pragma once

#include <core/types.h>
#include <cstdint>
#include <string>
#include <vector>
#include <unordered_map>
#include <deque>
#include <thread>
#include <mutex>
#include <condition_variable>
#include <atomic>
#include <limits>

class EngineContext;
class ResourceManager;
struct FrameResources;

// Lightweight texture streaming cache.
// - Requests are deduplicated by a hashable TextureKey.
// - Loads happen via ResourceManager (deferred uploads supported).
// - Material bindings registered via watchBinding() are rewritten when the
//   image becomes Resident; evictToBudget() rewrites them to fallbacks.
// - Writes are queued and applied in pumpLoads() by copying the material's
//   current set into its idle spare, writing the spare and swapping the two.
//   Replaced images are destroyed once no in-flight frame can reference them.
class TextureCache
{
public:
    struct TextureKey
    {
        enum class SourceKind : uint8_t { FilePath, Bytes };
        enum class ChannelsHint : uint8_t { Auto, R, RG, RGBA };
        SourceKind kind{SourceKind::FilePath};
        std::string path;                 // used when kind==FilePath
        std::vector<uint8_t> bytes;       // used when kind==Bytes
        bool srgb{false};                 // desired sampling format
        bool mipmapped{true};             // generate full mip chain
        ChannelsHint channels{ChannelsHint::Auto}; // prefer narrower formats when possible
        uint32_t mipClampLevels{0};       // 0 = full chain, otherwise limit to N mips
        uint32_t maxDimension{0};         // 0 = global cap, otherwise cap base size (min with global)
        uint64_t hash{0};                 // stable dedup key
    };

    using TextureHandle = uint32_t;
    static constexpr TextureHandle InvalidHandle = 0xFFFFFFFFu;

    enum class EntryState : uint8_t { Unloaded = 0, Loading = 1, Resident = 2, Evicted = 3 };

    void init(EngineContext *ctx);
    void cleanup();

    // Deduplicated request; returns a stable handle.
    TextureHandle request(const TextureKey &key, VkSampler sampler);

    // Register a material binding to patch when the texture is ready. The
    // material must stay at the same address until unwatch().
    void watchBinding(TextureHandle handle, MaterialInstance &mat, uint32_t binding,
                      VkSampler sampler, VkImageView fallbackView);

    // Replace an existing watch for (mat,binding) with a new handle.
    // This removes any prior watches for that binding (across all handles), rewrites the
    // descriptor to fallback, and then registers the new watch.
    void watchBindingReplace(TextureHandle handle, MaterialInstance &mat, uint32_t binding,
                             VkSampler sampler, VkImageView fallbackView);

    // Remove all watches for a material (call before destroying it or the
    // pool that owns its sets). Applies any queued writes first.
    void unwatch(MaterialInstance &mat);

    // Mark a texture as used this frame (for LRU).
    void markUsed(TextureHandle handle, uint32_t frameIndex);
    // Convenience: mark all handles watched by a material.
    void markMaterialUsed(const MaterialInstance &mat, uint32_t frameIndex);

    // Pin a texture to prevent eviction (useful for UI elements, critical assets).
    // Pinned textures are never evicted by LRU or budget constraints.
    void pin(TextureHandle handle);
    // Unpin a texture, allowing it to be evicted normally.
    void unpin(TextureHandle handle);
    // Check if a texture is currently pinned.
    bool isPinned(TextureHandle handle) const;

    // Schedule pending loads and patch descriptors for newly created images.
    void pumpLoads(ResourceManager &rm, FrameResources &frame);

    // Evict least-recently-used entries to fit within a budget in bytes.
    void evictToBudget(size_t budgetBytes);

    // Manually unload a texture. This immediately frees GPU memory (if resident),
    // patches watched descriptor bindings back to their fallbacks, and cancels any
    // in-flight decode/upload work for the handle. The handle remains valid and
    // can be re-requested/reloaded later.
    bool unload(TextureHandle handle, bool drop_source_bytes = true);

    // Debug snapshot for UI
    struct DebugRow
    {
        std::string name;
        size_t bytes{0};
        uint32_t lastUsed{0};
        uint8_t state{0}; // cast of EntryState
    };
    struct DebugStats
    {
        size_t residentBytes{0};
        size_t countResident{0};
        size_t countEvicted{0};
        size_t countUnloaded{0};
    };
    void debugSnapshot(std::vector<DebugRow>& outRows, DebugStats& outStats) const;
    // Read-only per-handle state query (main-thread only).
    EntryState state(TextureHandle handle) const;
    // Returns the default image view for a Resident texture, otherwise VK_NULL_HANDLE.
    VkImageView imageView(TextureHandle handle) const;
    // Base extent of a Resident texture, otherwise {0,0,0}.
    VkExtent3D extent(TextureHandle handle) const;
    size_t residentBytes() const;
    // CPU-side source bytes currently retained (compressed image payloads kept
    // for potential re-decode). Only applies to entries created with Bytes keys.
    size_t cpuSourceBytes() const;
    // Bytes uploaded during the most recent pumpLoads() call.
    size_t uploaded_bytes_last_pump() const { return _lastPumpUploadedBytes.load(std::memory_order_relaxed); }
    bool loading() const;
    // Pending decode jobs waiting on worker threads.
    size_t decode_queue_depth() const;
    // Decoded uploads waiting to be admitted to GPU upload.
    size_t ready_queue_depth() const;

    // Runtime controls
    void setMaxLoadsPerPump(int n) { _maxLoadsPerPump = (n > 0) ? n : 1; }
    int  maxLoadsPerPump() const { return _maxLoadsPerPump; }
    // Limit total bytes admitted for uploads per pump (frame).
    void setMaxBytesPerPump(size_t bytes) { _maxBytesPerPump = bytes; }
    size_t maxBytesPerPump() const { return _maxBytesPerPump; }
    // Clamp decoded image dimensions before upload (progressive resolution).
    // 0 disables clamping. When >0, images larger than this dimension on any axis
    // are downscaled by powers of 2 on the decode thread until within limit.
    // Resident textures whose size changes under the new cap reload in the background,
    // keeping the old image bound until the replacement is uploaded.
    void setMaxUploadDimension(uint32_t dim);
    uint32_t maxUploadDimension() const;

    // If false (default), compressed source bytes are dropped once an image is
    // uploaded to the GPU and descriptors patched. Set true to retain sources
    // for potential re-decode after eviction.
    void setKeepSourceBytes(bool keep) { _keepSourceBytes = keep; }
    bool keepSourceBytes() const { return _keepSourceBytes; }

    // Set a soft CPU budget (in bytes) for retained compressed sources. After
    // each upload drain, the cache will try to free source bytes for Resident
    // entries until under budget.
    void setCpuSourceBudget(size_t bytes) { _cpuSourceBudget = bytes; }
    size_t cpuSourceBudget() const { return _cpuSourceBudget; }

    // Optional GPU residency budget, used to avoid immediate thrashing when
    // accepting new uploads. The engine should refresh this each frame.
    void setGpuBudgetBytes(size_t bytes) { _gpuBudgetBytes = bytes; }
    size_t gpuBudgetBytes() const { return _gpuBudgetBytes; }

private:
    struct Patch
    {
        MaterialInstance *mat{nullptr};
        uint32_t binding{0};
        VkSampler sampler{VK_NULL_HANDLE};
        VkImageView fallbackView{VK_NULL_HANDLE};
    };

    struct SetWrite
    {
        uint32_t binding{0};
        VkImageView view{VK_NULL_HANDLE};
        VkSampler sampler{VK_NULL_HANDLE};
        uint64_t seq{0};
    };

    struct RetiredImage
    {
        AllocatedImage image{};
        uint64_t seq{0};         // writes up to this seq must be applied first
        uint32_t appliedFrame{0};
        bool applied{false};
    };

    struct Entry
    {
        TextureKey key{};
        VkSampler sampler{VK_NULL_HANDLE};
        EntryState state{EntryState::Unloaded};
        uint32_t generation{1};    // bumps to invalidate in-flight decode results
        bool pinned{false};        // if true, never evict (for UI, critical assets)
        AllocatedImage image{};     // valid when Resident
        size_t sizeBytes{0};        // approximate VRAM cost
        uint32_t lastUsedFrame{0};
        uint32_t lastEvictedFrame{0};
        uint32_t nextAttemptFrame{0}; // gate reload attempts to reduce churn
        uint32_t sourceDim{0};        // larger side of the source before any cap
        bool reloading{false};        // Resident entry re-decoding under a new cap
        std::vector<Patch> patches; // descriptor patches to rewrite

        // Source payload for deferred load
        std::string path;                // for FilePath
        std::vector<uint8_t> bytes;      // for Bytes
    };

    EngineContext *_context{nullptr};
    std::vector<Entry> _entries;
    std::unordered_map<uint64_t, TextureHandle> _lookup; // key.hash -> handle
    std::unordered_map<const MaterialInstance *, std::vector<TextureHandle>> _materialHandles;
    std::unordered_map<MaterialInstance *, std::vector<SetWrite>> _pendingWrites;
    std::unordered_map<const MaterialInstance *, uint32_t> _swapFrames; // frame of last swap
    std::vector<RetiredImage> _retiredImages;
    uint64_t _writeSeq{0};
    size_t _residentBytes{0};
    size_t _cpuSourceBytes{0};
    std::atomic<size_t> _lastPumpUploadedBytes{0};
    mutable std::mutex _entriesMutex;

    // Controls
    int _maxLoadsPerPump{4};
    bool _keepSourceBytes{false};
    size_t _cpuSourceBudget{64ull * 1024ull * 1024ull}; // 64 MiB default
    size_t _gpuBudgetBytes{std::numeric_limits<size_t>::max()}; // unlimited unless set
    uint32_t _reloadCooldownFrames{2};
    size_t _maxBytesPerPump{128ull * 1024ull * 1024ull}; // 128 MiB/frame upload budget
    uint32_t _maxUploadDimension{4096}; // guarded by _entriesMutex

    bool needsReload(const Entry &e) const;
    void patchReadyEntry(const Entry &e);
    void patchToFallback(const Entry &e);

    uint32_t currentFrame() const;
    void queueWrite(MaterialInstance *mat, uint32_t binding, VkImageView view, VkSampler sampler);
    // Returns false if the spare set is still in flight and force is false.
    bool applyWrites(MaterialInstance &mat, const std::vector<SetWrite> &writes, bool force);
    void flushWrites();
    // Destroy after queued writes stop referencing the image and frames drain.
    void retireImage(AllocatedImage &image);

    // --- Async decode backend ---
    struct DecodeRequest
    {
        TextureHandle handle{InvalidHandle};
        uint32_t generation{0};
        uint32_t maxDimension{0};
        TextureKey key{};
        std::string path;
        std::vector<uint8_t> bytes;
    };
    struct DecodedResult
    {
        TextureHandle handle{InvalidHandle};
        uint32_t generation{0};
        uint32_t maxDimension{0};
        int width{0};
        int height{0};
        // Prefer heap pointer from stb to avoid an extra memcpy into a vector.
        // If 'heap' is non-null, it must be freed with stbi_image_free() after
        // the upload has copied the data. 'rgba' remains as a fallback path.
        unsigned char *heap{nullptr};
        size_t heapBytes{0};
        std::vector<uint8_t> rgba;
        bool mipmapped{true};
        bool srgb{false};
        TextureKey::ChannelsHint channels{TextureKey::ChannelsHint::Auto};
        uint32_t mipClampLevels{0};
        uint32_t sourceDim{0};

        // Compressed path (KTX2 pre-transcoded BCn). When true, 'rgba/heap'
        // are ignored and the fields below describe the payload.
        bool isKTX2{false};
        VkFormat ktxFormat{VK_FORMAT_UNDEFINED};
        uint32_t ktxMipLevels{0};
        struct KTXPack {
            struct L { uint64_t offset{0}, length{0}; uint32_t width{0}, height{0}; };
            std::vector<uint8_t> bytes;     // full file content
            std::vector<L> levels;           // per-mip region description
        } ktx;
    };

    void workerLoop();
    void enqueueDecode(Entry &e);
    // Returns total resident bytes admitted this pump (after GPU budget gate).
    size_t drainReadyUploads(ResourceManager &rm, size_t budgetBytes);
    void dropSourceBytes(Entry &e);
    void evictCpuToBudget();

    // Try to free at least 'bytesNeeded' by evicting least-recently-used
    // Resident entries that were not used in the current frame. Returns true
    // if enough space was reclaimed. Does not evict textures used this frame.
    bool tryMakeSpace(size_t bytesNeeded, uint32_t now);

    std::vector<std::thread> _decodeThreads;
    mutable std::mutex _qMutex;
    std::condition_variable _qCV;
    std::deque<DecodeRequest> _queue;
    mutable std::mutex _readyMutex;
    std::deque<DecodedResult> _ready;
    std::atomic<bool> _running{false};
};

// Helpers to build/digest keys
namespace texcache
{
    // 64-bit FNV-1a
    inline uint64_t fnv1a64(std::string_view s)
    {
        const uint64_t FNV_OFFSET = 1469598103934665603ull;
        const uint64_t FNV_PRIME  = 1099511628211ull;
        uint64_t h = FNV_OFFSET;
        for (unsigned char c : s) { h ^= c; h *= FNV_PRIME; }
        return h;
    }
    inline uint64_t fnv1a64(const uint8_t *data, size_t n)
    {
        const uint64_t FNV_OFFSET = 1469598103934665603ull;
        const uint64_t FNV_PRIME  = 1099511628211ull;
        uint64_t h = FNV_OFFSET;
        for (size_t i = 0; i < n; ++i) { h ^= data[i]; h *= FNV_PRIME; }
        return h;
    }
}
