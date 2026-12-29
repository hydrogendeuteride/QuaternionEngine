#include "graph.h"
#include "render/passes/post_pipeline.h"
#include <core/context.h>
#include <core/device/images.h>
#include <core/util/initializers.h>
#include <core/pipeline/manager.h>
#include <core/descriptor/descriptors.h>
#include <core/descriptor/manager.h>
#include <core/frame/resources.h>
#include <core/pipeline/sampler.h>
#include <render/graph/resources.h>
#include <render/graph/builder.h>

#include <unordered_map>
#include <unordered_set>
#include <queue>
#include <algorithm>
#include <cstdio>
#include <glm/glm.hpp>

#include <core/device/swapchain.h>
#include <core/util/initializers.h>
#include <core/util/debug.h>


#include "core/device/device.h"
#include <chrono>

#include "assets/manager.h"

struct RenderGraph::Impl
{
    struct Pass
    {
        std::string name;
        RGPassType type{};
        RecordCallback record;

        // Declarations
        std::vector<RGPassImageAccess> imageReads;
        std::vector<RGPassImageAccess> imageWrites;
        std::vector<RGPassBufferAccess> bufferReads;
        std::vector<RGPassBufferAccess> bufferWrites;
        std::vector<RGAttachmentInfo> colorAttachments;
        bool hasDepth = false;
        RGAttachmentInfo depthAttachment{};

        std::vector<VkImageMemoryBarrier2> preImageBarriers;
        std::vector<VkBufferMemoryBarrier2> preBufferBarriers;

        // Cached rendering info derived from declared attachments (filled at execute)
        bool hasRendering = false;
        VkExtent2D renderExtent{};

        bool enabled = true;
    };

    EngineContext *context = nullptr;
    RGResourceRegistry resources;
    std::vector<Pass> passes;

    struct FrameTimingState
    {
        VkQueryPool timestampPool = VK_NULL_HANDLE; // holds 2 queries per pass (begin/end)
        std::vector<bool> wroteTimestamps; // per pass; true if queries were written in this frame slot
        std::vector<RenderGraph::RGDebugPassInfo> passInfos; // snapshot for this frame slot
    };

    std::vector<FrameTimingState> frameTimings;
    std::vector<RenderGraph::RGDebugPassInfo> lastResolvedPassInfos;

    FrameTimingState &ensure_frame_timing(const uint32_t frame_slot)
    {
        if (frameTimings.size() <= frame_slot)
        {
            frameTimings.resize(frame_slot + 1);
        }
        return frameTimings[frame_slot];
    }

    void destroy_timestamp_pool(FrameTimingState &timing)
    {
        if (timing.timestampPool == VK_NULL_HANDLE || !context || !context->getDevice())
        {
            timing.timestampPool = VK_NULL_HANDLE;
            return;
        }

        vkDestroyQueryPool(context->getDevice()->device(), timing.timestampPool, nullptr);
        timing.timestampPool = VK_NULL_HANDLE;
    }
};

RenderGraph::RenderGraph()
    : _impl(std::make_unique<Impl>())
{
}

RenderGraph::~RenderGraph() = default;

void RenderGraph::init(EngineContext *ctx)
{
	_impl->context = ctx;
	_impl->resources.init(ctx);
}

void RenderGraph::clear()
{
	_impl->passes.clear();
	_impl->resources.reset();
}

void RenderGraph::shutdown()
{
	bool waitedForIdle = false;
	for (auto &timing : _impl->frameTimings)
	{
		if (timing.timestampPool == VK_NULL_HANDLE)
		{
			continue;
		}
		if (!waitedForIdle && _impl->context && _impl->context->getDevice())
		{
			vkQueueWaitIdle(_impl->context->getDevice()->graphicsQueue());
			waitedForIdle = true;
		}
		_impl->destroy_timestamp_pool(timing);
	}
	_impl->resources.shutdown();
}

RGImageHandle RenderGraph::import_image(const RGImportedImageDesc &desc)
{
	return _impl->resources.add_imported(desc);
}

RGBufferHandle RenderGraph::import_buffer(const RGImportedBufferDesc &desc)
{
	return _impl->resources.add_imported(desc);
}

RGImageHandle RenderGraph::create_image(const RGImageDesc &desc)
{
	return _impl->resources.add_transient(desc);
}

RGImageHandle RenderGraph::create_depth_image(const char *name, VkExtent2D extent, VkFormat format)
{
	RGImageDesc d{};
	d.name = name ? name : "depth.transient";
	d.format = format;
	d.extent = extent;
	d.usage = VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT | VK_IMAGE_USAGE_SAMPLED_BIT;
	return create_image(d);
}

RGBufferHandle RenderGraph::create_buffer(const RGBufferDesc &desc)
{
	return _impl->resources.add_transient(desc);
}

// Render Graph: builds a per-frame DAG from declared image/buffer accesses,
// inserts precise barriers and layouts, and records passes using dynamic rendering.
//
// Key steps:
//  - add_pass(): store declarations and callbacks (build to declare, record to issue commands)
//  - compile():  topologically sort by read/write hazards and generate Vk*Barrier2 sequences
//  - execute():  emit pre-pass barriers, begin dynamic rendering if attachments exist, invoke record()
//
// See docs/RenderGraph.md for API overview and pass patterns.
void RenderGraph::add_pass(const char *name, RGPassType type, BuildCallback build, RecordCallback record)
{
	Impl::Pass p{};
	p.name = name;
	p.type = type;
	p.record = std::move(record);

	// Build declarations via builder
	RGAttachmentInfo *depthRef = nullptr;
	RGPassBuilder builder(&_impl->resources,
	                      p.imageReads,
	                      p.imageWrites,
	                      p.bufferReads,
	                      p.bufferWrites,
	                      p.colorAttachments,
	                      depthRef);
	if (build) build(builder, _impl->context);
	if (depthRef)
	{
		p.hasDepth = true;
		p.depthAttachment = *depthRef; // copy declared depth attachment
	}

	_impl->passes.push_back(std::move(p));
}

void RenderGraph::add_pass(const char *name, RGPassType type, RecordCallback record)
{
	// No declarations
	add_pass(name, type, nullptr, std::move(record));
}

size_t RenderGraph::pass_count() const
{
    return _impl->passes.size();
}

const char *RenderGraph::pass_name(size_t i) const
{
    return i < _impl->passes.size() ? _impl->passes[i].name.c_str() : "";
}

bool RenderGraph::pass_enabled(size_t i) const
{
    return i < _impl->passes.size() ? _impl->passes[i].enabled : false;
}

void RenderGraph::set_pass_enabled(size_t i, bool e)
{
    if (i < _impl->passes.size())
    {
        _impl->passes[i].enabled = e;
    }
}

bool RenderGraph::compile()
{
	if (!_impl->context) return false;

    _impl->resources.trim_cache();

	// --- Build dependency graph (topological sort) from declared reads/writes ---
	const int n = static_cast<int>(_impl->passes.size());
	if (n <= 1)
	{
		// trivial order; still compute barriers below
	}
	else
	{
		std::vector<std::unordered_set<int> > adjSet(n);
		std::vector<int> indeg(n, 0);

		auto add_edge = [&](int u, int v) {
			if (u == v) return;
			if (u < 0 || v < 0 || u >= n || v >= n) return;
			if (adjSet[u].insert(v).second) indeg[v]++;
		};

		std::unordered_map<uint32_t, int> lastWriterImage;
		std::unordered_map<uint32_t, std::vector<int> > lastReadersImage;
		std::unordered_map<uint32_t, int> lastWriterBuffer;
		std::unordered_map<uint32_t, std::vector<int> > lastReadersBuffer;

		for (int i = 0; i < n; ++i)
		{
			const auto &p = _impl->passes[i];
			if (!p.enabled) continue;

			// Image reads
			for (const auto &r: p.imageReads)
			{
				if (!r.image.valid()) continue;
				auto it = lastWriterImage.find(r.image.id);
				if (it != lastWriterImage.end()) add_edge(it->second, i);
				lastReadersImage[r.image.id].push_back(i);
			}

			// Image writes
			for (const auto &w: p.imageWrites)
			{
				if (!w.image.valid()) continue;
				auto itW = lastWriterImage.find(w.image.id);
				if (itW != lastWriterImage.end()) add_edge(itW->second, i); // WAW
				auto itR = lastReadersImage.find(w.image.id);
				if (itR != lastReadersImage.end())
				{
					for (int rIdx: itR->second) add_edge(rIdx, i); // WAR
					itR->second.clear();
				}
				lastWriterImage[w.image.id] = i;
			}

			// Buffer reads
			for (const auto &r: p.bufferReads)
			{
				if (!r.buffer.valid()) continue;
				auto it = lastWriterBuffer.find(r.buffer.id);
				if (it != lastWriterBuffer.end()) add_edge(it->second, i);
				lastReadersBuffer[r.buffer.id].push_back(i);
			}

			// Buffer writes
			for (const auto &w: p.bufferWrites)
			{
				if (!w.buffer.valid()) continue;
				auto itW = lastWriterBuffer.find(w.buffer.id);
				if (itW != lastWriterBuffer.end()) add_edge(itW->second, i); // WAW
				auto itR = lastReadersBuffer.find(w.buffer.id);
				if (itR != lastReadersBuffer.end())
				{
					for (int rIdx: itR->second) add_edge(rIdx, i); // WAR
					itR->second.clear();
				}
				lastWriterBuffer[w.buffer.id] = i;
			}
		}

		// Kahn's algorithm
		std::queue<int> q;
		for (int i = 0; i < n; ++i) if (indeg[i] == 0) q.push(i);
		std::vector<int> order;
		order.reserve(n);
		while (!q.empty())
		{
			int u = q.front();
			q.pop();
			order.push_back(u);
			for (int v: adjSet[u])
			{
				if (--indeg[v] == 0) q.push(v);
			}
		}

			if (static_cast<int>(order.size()) == n)
			{
				// Reorder passes by topological order
				std::vector<Impl::Pass> sorted;
			sorted.reserve(n);
			for (int idx: order) sorted.push_back(std::move(_impl->passes[idx]));
			_impl->passes = std::move(sorted);
		}
		else
		{
			// Cycle detected; keep insertion order but still compute barriers
		}
	}

	struct ImageState
	{
		VkImageLayout layout = VK_IMAGE_LAYOUT_UNDEFINED;
		// Accumulate read stages/accesses since last barrier or write.
		VkPipelineStageFlags2 readStage = VK_PIPELINE_STAGE_2_NONE;
		VkAccessFlags2 readAccess = 0;
		// Track last write since last barrier.
		VkPipelineStageFlags2 writeStage = VK_PIPELINE_STAGE_2_NONE;
		VkAccessFlags2 writeAccess = 0;
	};

	struct BufferState
	{
		VkPipelineStageFlags2 readStage = VK_PIPELINE_STAGE_2_NONE;
		VkAccessFlags2 readAccess = 0;
		VkPipelineStageFlags2 writeStage = VK_PIPELINE_STAGE_2_NONE;
		VkAccessFlags2 writeAccess = 0;
	};

	auto access_has_write = [](VkAccessFlags2 access) -> bool {
		constexpr VkAccessFlags2 WRITE_MASK =
				VK_ACCESS_2_TRANSFER_WRITE_BIT |
				VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT |
				VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT |
				VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT |
				VK_ACCESS_2_HOST_WRITE_BIT |
				VK_ACCESS_2_MEMORY_WRITE_BIT;
		return (access & WRITE_MASK) != 0;
	};

	auto is_depth_format = [](VkFormat format) {
		switch (format)
		{
			case VK_FORMAT_D16_UNORM:
			case VK_FORMAT_D16_UNORM_S8_UINT:
			case VK_FORMAT_D24_UNORM_S8_UINT:
			case VK_FORMAT_D32_SFLOAT:
			case VK_FORMAT_D32_SFLOAT_S8_UINT:
				return true;
			default:
				return false;
		}
	};

	auto usage_requires_flag = [](RGImageUsage usage) -> VkImageUsageFlags {
		switch (usage)
		{
			case RGImageUsage::SampledFragment:
			case RGImageUsage::SampledCompute:
				return VK_IMAGE_USAGE_SAMPLED_BIT;
			case RGImageUsage::TransferSrc:
				return VK_IMAGE_USAGE_TRANSFER_SRC_BIT;
			case RGImageUsage::TransferDst:
				return VK_IMAGE_USAGE_TRANSFER_DST_BIT;
			case RGImageUsage::ColorAttachment:
				return VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT;
			case RGImageUsage::DepthAttachment:
				return VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT;
			case RGImageUsage::ComputeWrite:
				return VK_IMAGE_USAGE_STORAGE_BIT;
			case RGImageUsage::Present:
				return 0; // swapchain image
			default:
				return 0;
		}
	};

	struct ImageUsageInfo
	{
		VkPipelineStageFlags2 stage;
		VkAccessFlags2 access;
		VkImageLayout layout;
	};

	struct BufferUsageInfo
	{
		VkPipelineStageFlags2 stage;
		VkAccessFlags2 access;
	};

	auto usage_info_image = [](RGImageUsage usage) {
		ImageUsageInfo info{};
		switch (usage)
		{
			case RGImageUsage::SampledFragment:
				info.stage = VK_PIPELINE_STAGE_2_FRAGMENT_SHADER_BIT;
				info.access = VK_ACCESS_2_SHADER_SAMPLED_READ_BIT;
				info.layout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
				break;
			case RGImageUsage::SampledCompute:
				info.stage = VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT;
				info.access = VK_ACCESS_2_SHADER_SAMPLED_READ_BIT;
				info.layout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
				break;
			case RGImageUsage::TransferSrc:
				info.stage = VK_PIPELINE_STAGE_2_TRANSFER_BIT;
				info.access = VK_ACCESS_2_TRANSFER_READ_BIT;
				info.layout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;
				break;
			case RGImageUsage::TransferDst:
				info.stage = VK_PIPELINE_STAGE_2_TRANSFER_BIT;
				info.access = VK_ACCESS_2_TRANSFER_WRITE_BIT;
				info.layout = VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL;
				break;
			case RGImageUsage::ColorAttachment:
				info.stage = VK_PIPELINE_STAGE_2_COLOR_ATTACHMENT_OUTPUT_BIT;
				info.access = VK_ACCESS_2_COLOR_ATTACHMENT_WRITE_BIT | VK_ACCESS_2_COLOR_ATTACHMENT_READ_BIT;
				info.layout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
				break;
			case RGImageUsage::DepthAttachment:
				info.stage = VK_PIPELINE_STAGE_2_EARLY_FRAGMENT_TESTS_BIT | VK_PIPELINE_STAGE_2_LATE_FRAGMENT_TESTS_BIT;
				info.access = VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT |
				              VK_ACCESS_2_DEPTH_STENCIL_ATTACHMENT_READ_BIT;
				info.layout = VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL;
				break;
			case RGImageUsage::ComputeWrite:
				info.stage = VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT;
				info.access = VK_ACCESS_2_SHADER_STORAGE_READ_BIT | VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT;
				info.layout = VK_IMAGE_LAYOUT_GENERAL;
				break;
			case RGImageUsage::Present:
				info.stage = VK_PIPELINE_STAGE_2_BOTTOM_OF_PIPE_BIT;
				info.access = VK_ACCESS_2_MEMORY_READ_BIT;
				info.layout = VK_IMAGE_LAYOUT_PRESENT_SRC_KHR;
				break;
			default:
				info.stage = VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT;
				info.access = VK_ACCESS_2_MEMORY_READ_BIT | VK_ACCESS_2_MEMORY_WRITE_BIT;
				info.layout = VK_IMAGE_LAYOUT_GENERAL;
				break;
		}
		return info;
	};

	auto usage_info_buffer = [](RGBufferUsage usage) {
		BufferUsageInfo info{};
		switch (usage)
		{
			case RGBufferUsage::TransferSrc:
				info.stage = VK_PIPELINE_STAGE_2_TRANSFER_BIT;
				info.access = VK_ACCESS_2_TRANSFER_READ_BIT;
				break;
			case RGBufferUsage::TransferDst:
				info.stage = VK_PIPELINE_STAGE_2_TRANSFER_BIT;
				info.access = VK_ACCESS_2_TRANSFER_WRITE_BIT;
				break;
			case RGBufferUsage::VertexRead:
				info.stage = VK_PIPELINE_STAGE_2_VERTEX_INPUT_BIT;
				info.access = VK_ACCESS_2_VERTEX_ATTRIBUTE_READ_BIT;
				break;
			case RGBufferUsage::IndexRead:
				info.stage = VK_PIPELINE_STAGE_2_INDEX_INPUT_BIT;
				info.access = VK_ACCESS_2_INDEX_READ_BIT;
				break;
			case RGBufferUsage::UniformRead:
				info.stage = VK_PIPELINE_STAGE_2_ALL_GRAPHICS_BIT | VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT;
				info.access = VK_ACCESS_2_UNIFORM_READ_BIT;
				break;
			case RGBufferUsage::StorageRead:
				// Storage buffers can be read from compute and any graphics stage (including vertex).
				info.stage = VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT | VK_PIPELINE_STAGE_2_ALL_GRAPHICS_BIT;
				info.access = VK_ACCESS_2_SHADER_STORAGE_READ_BIT;
				break;
			case RGBufferUsage::StorageReadWrite:
				// Storage buffers can be read/write from compute and read in graphics stages.
				info.stage = VK_PIPELINE_STAGE_2_COMPUTE_SHADER_BIT | VK_PIPELINE_STAGE_2_ALL_GRAPHICS_BIT;
				info.access = VK_ACCESS_2_SHADER_STORAGE_READ_BIT | VK_ACCESS_2_SHADER_STORAGE_WRITE_BIT;
				break;
			case RGBufferUsage::IndirectArgs:
				info.stage = VK_PIPELINE_STAGE_2_DRAW_INDIRECT_BIT;
				info.access = VK_ACCESS_2_INDIRECT_COMMAND_READ_BIT;
				break;
			default:
				info.stage = VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT;
				info.access = VK_ACCESS_2_MEMORY_READ_BIT | VK_ACCESS_2_MEMORY_WRITE_BIT;
				break;
		}
		return info;
	};

	auto buffer_usage_requires_flag = [](RGBufferUsage usage) -> VkBufferUsageFlags {
		switch (usage)
		{
			case RGBufferUsage::TransferSrc: return VK_BUFFER_USAGE_TRANSFER_SRC_BIT;
			case RGBufferUsage::TransferDst: return VK_BUFFER_USAGE_TRANSFER_DST_BIT;
			case RGBufferUsage::VertexRead: return VK_BUFFER_USAGE_VERTEX_BUFFER_BIT;
			case RGBufferUsage::IndexRead: return VK_BUFFER_USAGE_INDEX_BUFFER_BIT;
			case RGBufferUsage::UniformRead: return VK_BUFFER_USAGE_UNIFORM_BUFFER_BIT;
			case RGBufferUsage::StorageRead:
			case RGBufferUsage::StorageReadWrite: return VK_BUFFER_USAGE_STORAGE_BUFFER_BIT;
			case RGBufferUsage::IndirectArgs: return VK_BUFFER_USAGE_INDIRECT_BUFFER_BIT;
			default: return 0;
		}
	};

	const size_t imageCount = _impl->resources.image_count();
	const size_t bufferCount = _impl->resources.buffer_count();
	std::vector<ImageState> imageStates(imageCount);
	std::vector<BufferState> bufferStates(bufferCount);

	// Seed initial states from imported/transient records. If an imported image has a known
	// starting layout but no stage/access, be conservative and assume an unknown prior write.
	for (size_t i = 0; i < imageCount; ++i)
	{
		const RGImageRecord *rec = _impl->resources.get_image(RGImageHandle{static_cast<uint32_t>(i)});
		if (!rec) continue;
		imageStates[i].layout = rec->initialLayout;

		VkPipelineStageFlags2 st = rec->initialStage;
		VkAccessFlags2 ac = rec->initialAccess;
		if (rec->initialLayout != VK_IMAGE_LAYOUT_UNDEFINED && st == VK_PIPELINE_STAGE_2_NONE && ac == 0)
		{
			if (rec->initialLayout == VK_IMAGE_LAYOUT_UNDEFINED) continue;
			st = VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT;
			ac = VK_ACCESS_2_MEMORY_READ_BIT | VK_ACCESS_2_MEMORY_WRITE_BIT;
		}
		if (access_has_write(ac))
		{
			imageStates[i].writeStage = st;
			imageStates[i].writeAccess = ac;
		}
		else
		{
			imageStates[i].readStage = st;
			imageStates[i].readAccess = ac;
		}
	}

	for (size_t i = 0; i < bufferCount; ++i)
	{
		const RGBufferRecord *rec = _impl->resources.get_buffer(RGBufferHandle{static_cast<uint32_t>(i)});
		if (!rec) continue;
		VkPipelineStageFlags2 st = rec->initialStage;
		VkAccessFlags2 ac = rec->initialAccess;
		if (st == VK_PIPELINE_STAGE_2_NONE) st = VK_PIPELINE_STAGE_2_TOP_OF_PIPE_BIT;
		if (access_has_write(ac))
		{
			bufferStates[i].writeStage = st;
			bufferStates[i].writeAccess = ac;
		}
		else if (ac != 0)
		{
			bufferStates[i].readStage = st;
			bufferStates[i].readAccess = ac;
		}
	}

	// Track first/last use for lifetime diagnostics and future aliasing
	std::vector<int> imageFirst(imageCount, -1), imageLast(imageCount, -1);
	std::vector<int> bufferFirst(bufferCount, -1), bufferLast(bufferCount, -1);

	for (auto &pass: _impl->passes)
	{
		pass.preImageBarriers.clear();
		pass.preBufferBarriers.clear();
		if (!pass.enabled) { continue; }

		struct DesiredImageAccess
		{
			ImageUsageInfo info{};
			RGImageUsage canonical = RGImageUsage::SampledFragment;
			bool hasAny = false;
			bool hasDepthUsage = false;
			bool warnedLayoutMismatch = false;
		};

		auto image_usage_priority = [](RGImageUsage usage) -> int {
			switch (usage)
			{
				case RGImageUsage::DepthAttachment: return 30;
				case RGImageUsage::ColorAttachment: return 25;
				case RGImageUsage::ComputeWrite: return 20;
				case RGImageUsage::TransferDst: return 15;
				case RGImageUsage::TransferSrc: return 10;
				case RGImageUsage::Present: return 5;
				case RGImageUsage::SampledCompute: return 1;
				case RGImageUsage::SampledFragment: return 1;
				default: return 0;
			}
		};

		std::unordered_map<uint32_t, DesiredImageAccess> desiredImages;
		desiredImages.reserve(pass.imageReads.size() + pass.imageWrites.size());

		auto merge_desired_image = [&](uint32_t id, RGImageUsage usage) {
			ImageUsageInfo u = usage_info_image(usage);
			DesiredImageAccess &d = desiredImages[id];
			if (!d.hasAny)
			{
				d.info = u;
				d.canonical = usage;
				d.hasAny = true;
				d.hasDepthUsage = (usage == RGImageUsage::DepthAttachment);
				return;
			}

			d.info.stage |= u.stage;
			d.info.access |= u.access;
			d.hasDepthUsage = d.hasDepthUsage || (usage == RGImageUsage::DepthAttachment);

			if (d.info.layout != u.layout)
			{
				// Conflicting usages/layouts for the same image within one pass is almost
				// always a bug in the pass declarations (the graph cannot insert mid-pass barriers).
				if (!d.warnedLayoutMismatch)
				{
					Logger::warn("[RG] Pass '{}' declares multiple layouts for image id {} ({} vs {}).",
					             pass.name, id, (int) d.info.layout, (int) u.layout);
					d.warnedLayoutMismatch = true;
				}
			}

			if (image_usage_priority(usage) >= image_usage_priority(d.canonical))
			{
				d.canonical = usage;
				// Layout is derived from the canonical (highest priority) usage; stages/access are unioned.
				d.info.layout = u.layout;
			}
		};

		for (const auto &access: pass.imageReads)
		{
			if (!access.image.valid()) continue;
			merge_desired_image(access.image.id, access.usage);
			if (access.image.id < imageCount)
			{
				if (imageFirst[access.image.id] == -1) imageFirst[access.image.id] = (int) (&pass - _impl->passes.data());
				imageLast[access.image.id] = (int) (&pass - _impl->passes.data());
			}
		}
		for (const auto &access: pass.imageWrites)
		{
			if (!access.image.valid()) continue;
			merge_desired_image(access.image.id, access.usage);
			if (access.image.id < imageCount)
			{
				if (imageFirst[access.image.id] == -1) imageFirst[access.image.id] = (int) (&pass - _impl->passes.data());
				imageLast[access.image.id] = (int) (&pass - _impl->passes.data());
			}
		}

		// Validation: basic layout/format/usage checks for images used by this pass
		// Also build barriers
		for (const auto &[id, d]: desiredImages)
		{
			if (id >= imageCount) continue;

			const RGImageUsage usage = d.canonical;
			const ImageUsageInfo desired = d.info;

			ImageState &state = imageStates[id];
			const VkImageLayout prevLayout = state.layout;
			const bool layoutChange = prevLayout != desired.layout;
			const bool desiredWrite = access_has_write(desired.access);
			const bool prevHasWrite = state.writeAccess != 0;
			const bool prevHasReads = state.readStage != VK_PIPELINE_STAGE_2_NONE;

			// Hazards requiring a barrier:
			//  - Any layout change
			//  - Any prior write before a new read or write (RAW/WAW)
			//  - Prior reads before a new write (WAR)
			bool needBarrier = layoutChange || prevHasWrite || (prevHasReads && desiredWrite);

			if (needBarrier)
			{
				VkPipelineStageFlags2 srcStage = VK_PIPELINE_STAGE_2_NONE;
				VkAccessFlags2 srcAccess = 0;
				if (prevHasWrite)
				{
					srcStage = state.writeStage;
					srcAccess = state.writeAccess;
				}
				else if (prevHasReads)
				{
					srcStage = state.readStage;
					srcAccess = state.readAccess;
				}
				else if (prevLayout == VK_IMAGE_LAYOUT_UNDEFINED)
				{
					srcStage = VK_PIPELINE_STAGE_2_TOP_OF_PIPE_BIT;
					srcAccess = 0;
				}
				else
				{
					// Known layout but unknown access; be conservative.
					srcStage = VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT;
					srcAccess = VK_ACCESS_2_MEMORY_READ_BIT | VK_ACCESS_2_MEMORY_WRITE_BIT;
				}
				if (srcStage == VK_PIPELINE_STAGE_2_NONE) srcStage = VK_PIPELINE_STAGE_2_TOP_OF_PIPE_BIT;

				VkImageMemoryBarrier2 barrier{.sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER_2};
				barrier.srcStageMask = srcStage;
				barrier.srcAccessMask = srcAccess;
				barrier.dstStageMask = desired.stage;
				barrier.dstAccessMask = desired.access;
				barrier.oldLayout = prevLayout;
				barrier.newLayout = desired.layout;
				barrier.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
				barrier.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;

				const RGImageRecord *rec = _impl->resources.get_image(RGImageHandle{id});
				barrier.image = rec ? rec->image : VK_NULL_HANDLE;

				VkImageAspectFlags aspect = VK_IMAGE_ASPECT_COLOR_BIT;
				if (d.hasDepthUsage || (rec && is_depth_format(rec->format)))
				{
					aspect = VK_IMAGE_ASPECT_DEPTH_BIT;
				}
				barrier.subresourceRange = vkinit::image_subresource_range(aspect);
				pass.preImageBarriers.push_back(barrier);

				// Validation messages (debug-only style):
				if (rec)
				{
					// Color attachments should not be depth formats and vice versa
					if (usage == RGImageUsage::ColorAttachment && is_depth_format(rec->format))
					{
						Logger::warn("[RG] Pass '{}' binds depth-format image '{}' as color attachment.",
						             pass.name, rec->name);
					}
					if (usage == RGImageUsage::DepthAttachment && !is_depth_format(rec->format))
					{
						Logger::warn("[RG] Pass '{}' binds non-depth image '{}' as depth attachment.",
						             pass.name, rec->name);
					}
					// Usage flag sanity for transients we created
					if (!rec->imported)
					{
						VkImageUsageFlags need = usage_requires_flag(usage);
						if ((need & rec->creationUsage) != need)
						{
							Logger::warn(
								"[RG] Image '{}' used as '{}' but created without needed usage flags (0x{:x}).",
								rec->name, (int) usage, (unsigned) need);
						}
					}
				}
			}

			if (needBarrier)
			{
				state.readStage = VK_PIPELINE_STAGE_2_NONE;
				state.readAccess = 0;
				state.writeStage = VK_PIPELINE_STAGE_2_NONE;
				state.writeAccess = 0;
			}
			state.layout = desired.layout;
			if (desiredWrite)
			{
				state.readStage = VK_PIPELINE_STAGE_2_NONE;
				state.readAccess = 0;
				state.writeStage = desired.stage;
				state.writeAccess = desired.access;
			}
			else
			{
				state.writeStage = VK_PIPELINE_STAGE_2_NONE;
				state.writeAccess = 0;
				state.readStage |= desired.stage;
				state.readAccess |= desired.access;
			}
		}

		if (bufferCount == 0) continue;

		struct DesiredBufferAccess
		{
			BufferUsageInfo info{};
			RGBufferUsage canonical = RGBufferUsage::UniformRead;
			bool hasAny = false;
		};

		auto buffer_usage_priority = [](RGBufferUsage usage) -> int {
			switch (usage)
			{
				case RGBufferUsage::TransferDst: return 30;
				case RGBufferUsage::TransferSrc: return 25;
				case RGBufferUsage::StorageReadWrite: return 20;
				case RGBufferUsage::StorageRead: return 15;
				case RGBufferUsage::IndirectArgs: return 10;
				case RGBufferUsage::VertexRead: return 5;
				case RGBufferUsage::IndexRead: return 5;
				case RGBufferUsage::UniformRead: return 1;
				default: return 0;
			}
		};

		std::unordered_map<uint32_t, DesiredBufferAccess> desiredBuffers;
		desiredBuffers.reserve(pass.bufferReads.size() + pass.bufferWrites.size());

		auto merge_desired_buffer = [&](uint32_t id, RGBufferUsage usage) {
			BufferUsageInfo u = usage_info_buffer(usage);
			DesiredBufferAccess &d = desiredBuffers[id];
			if (!d.hasAny)
			{
				d.info = u;
				d.canonical = usage;
				d.hasAny = true;
				return;
			}
			d.info.stage |= u.stage;
			d.info.access |= u.access;
			if (buffer_usage_priority(usage) >= buffer_usage_priority(d.canonical))
			{
				d.canonical = usage;
			}
		};

		for (const auto &access: pass.bufferReads)
		{
			if (!access.buffer.valid()) continue;
			merge_desired_buffer(access.buffer.id, access.usage);
			if (access.buffer.id < bufferCount)
			{
				if (bufferFirst[access.buffer.id] == -1) bufferFirst[access.buffer.id] = (int) (&pass - _impl->passes.data());
				bufferLast[access.buffer.id] = (int) (&pass - _impl->passes.data());
			}
		}
		for (const auto &access: pass.bufferWrites)
		{
			if (!access.buffer.valid()) continue;
			merge_desired_buffer(access.buffer.id, access.usage);
			if (access.buffer.id < bufferCount)
			{
				if (bufferFirst[access.buffer.id] == -1) bufferFirst[access.buffer.id] = (int) (&pass - _impl->passes.data());
				bufferLast[access.buffer.id] = (int) (&pass - _impl->passes.data());
			}
		}

		for (const auto &[id, d]: desiredBuffers)
		{
			if (id >= bufferCount) continue;

			const RGBufferUsage usage = d.canonical;
			const BufferUsageInfo desired = d.info;

			BufferState &state = bufferStates[id];
			const bool desiredWrite = access_has_write(desired.access);
			const bool prevHasWrite = state.writeAccess != 0;
			const bool prevHasReads = state.readAccess != 0;

			// Hazards requiring a barrier:
			//  - Any prior write before a new read or write (RAW/WAW)
			//  - Prior reads before a new write (WAR)
			bool needBarrier = prevHasWrite || (prevHasReads && desiredWrite);

			if (needBarrier)
			{
				VkPipelineStageFlags2 srcStage = VK_PIPELINE_STAGE_2_NONE;
				VkAccessFlags2 srcAccess = 0;
				if (prevHasWrite)
				{
					srcStage = state.writeStage;
					srcAccess = state.writeAccess;
				}
				else if (prevHasReads)
				{
					srcStage = state.readStage;
					srcAccess = state.readAccess;
				}
				if (srcStage == VK_PIPELINE_STAGE_2_NONE) srcStage = VK_PIPELINE_STAGE_2_TOP_OF_PIPE_BIT;

				VkBufferMemoryBarrier2 barrier{.sType = VK_STRUCTURE_TYPE_BUFFER_MEMORY_BARRIER_2};
				barrier.srcStageMask = srcStage;
				barrier.srcAccessMask = srcAccess;
				barrier.dstStageMask = desired.stage;
				barrier.dstAccessMask = desired.access;
				barrier.srcQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;
				barrier.dstQueueFamilyIndex = VK_QUEUE_FAMILY_IGNORED;

				const RGBufferRecord *rec = _impl->resources.get_buffer(RGBufferHandle{id});
				barrier.buffer = rec ? rec->buffer : VK_NULL_HANDLE;
				barrier.offset = 0;
				// For imported buffers we don't always know the exact VkBuffer size, so use WHOLE_SIZE
				// to avoid violating VUID-VkBufferMemoryBarrier2-size-01189. For transient buffers
				// created by the graph, we track the exact size.
				if (rec && !rec->imported && rec->size > 0)
				{
					barrier.size = rec->size;
				}
				else
				{
					barrier.size = VK_WHOLE_SIZE;
				}
				pass.preBufferBarriers.push_back(barrier);

				if (rec && !rec->imported)
				{
					VkBufferUsageFlags need = buffer_usage_requires_flag(usage);
					if ((need & rec->usage) != need)
					{
						Logger::warn(
							"[RG] Buffer '{}' used as '{}' but created without needed usage flags (0x{:x}).",
							rec->name, (int) usage, (unsigned) need);
					}
				}
			}

			if (needBarrier)
			{
				state.readStage = VK_PIPELINE_STAGE_2_NONE;
				state.readAccess = 0;
				state.writeStage = VK_PIPELINE_STAGE_2_NONE;
				state.writeAccess = 0;
			}
			if (desiredWrite)
			{
				state.readStage = VK_PIPELINE_STAGE_2_NONE;
				state.readAccess = 0;
				state.writeStage = desired.stage;
				state.writeAccess = desired.access;
			}
			else
			{
				state.writeStage = VK_PIPELINE_STAGE_2_NONE;
				state.writeAccess = 0;
				state.readStage |= desired.stage;
				state.readAccess |= desired.access;
			}
		}
	}

	// Store lifetimes into records for diagnostics/aliasing
	for (size_t i = 0; i < imageCount; ++i)
	{
		if (auto *rec = _impl->resources.get_image(RGImageHandle{static_cast<uint32_t>(i)}))
		{
			rec->firstUse = imageFirst[i];
			rec->lastUse = imageLast[i];
		}
	}
	for (size_t i = 0; i < bufferCount; ++i)
	{
		if (auto *rec = _impl->resources.get_buffer(RGBufferHandle{static_cast<uint32_t>(i)}))
		{
			rec->firstUse = bufferFirst[i];
			rec->lastUse = bufferLast[i];
		}
	}

	return true;
}

void RenderGraph::execute(VkCommandBuffer cmd, uint32_t frame_slot)
{
	Impl::FrameTimingState &timing = _impl->ensure_frame_timing(frame_slot);
	_impl->destroy_timestamp_pool(timing);

	timing.passInfos.clear();
	timing.passInfos.reserve(_impl->passes.size());
	for (const auto &p : _impl->passes)
	{
		RGDebugPassInfo info{};
		info.name = p.name;
		info.type = p.type;
		info.enabled = p.enabled;
		info.imageReads = static_cast<uint32_t>(p.imageReads.size());
		info.imageWrites = static_cast<uint32_t>(p.imageWrites.size());
		info.bufferReads = static_cast<uint32_t>(p.bufferReads.size());
		info.bufferWrites = static_cast<uint32_t>(p.bufferWrites.size());
		info.colorAttachmentCount = static_cast<uint32_t>(p.colorAttachments.size());
		info.hasDepth = p.hasDepth;
		timing.passInfos.push_back(std::move(info));
	}

	const uint32_t queryCount = static_cast<uint32_t>(_impl->passes.size() * 2);
	if (queryCount > 0)
	{
		VkQueryPoolCreateInfo qpci{.sType = VK_STRUCTURE_TYPE_QUERY_POOL_CREATE_INFO};
		qpci.queryType = VK_QUERY_TYPE_TIMESTAMP;
		qpci.queryCount = queryCount;
		VK_CHECK(vkCreateQueryPool(_impl->context->getDevice()->device(), &qpci, nullptr, &timing.timestampPool));
		vkCmdResetQueryPool(cmd, timing.timestampPool, 0, queryCount);
	}

	timing.wroteTimestamps.assign(_impl->passes.size(), false);

	for (size_t passIndex = 0; passIndex < _impl->passes.size(); ++passIndex)
	{
		auto &p = _impl->passes[passIndex];
		if (!p.enabled) continue;

		// Debug label per pass
		if (_impl->context && _impl->context->getDevice())
		{
			char labelName[128];
			std::snprintf(labelName, sizeof(labelName), "RG: %s", p.name.c_str());
			vkdebug::cmd_begin_label(_impl->context->getDevice()->device(), cmd, labelName);
		}

		if (!p.preImageBarriers.empty() || !p.preBufferBarriers.empty())
		{
			VkDependencyInfo dep{.sType = VK_STRUCTURE_TYPE_DEPENDENCY_INFO};
			dep.imageMemoryBarrierCount = static_cast<uint32_t>(p.preImageBarriers.size());
			dep.pImageMemoryBarriers = p.preImageBarriers.empty() ? nullptr : p.preImageBarriers.data();
			dep.bufferMemoryBarrierCount = static_cast<uint32_t>(p.preBufferBarriers.size());
			dep.pBufferMemoryBarriers = p.preBufferBarriers.empty() ? nullptr : p.preBufferBarriers.data();
			vkCmdPipelineBarrier2(cmd, &dep);
		}

		// Timestamp begin and CPU start after barriers
		if (timing.timestampPool != VK_NULL_HANDLE)
		{
			const uint32_t qidx = static_cast<uint32_t>(passIndex * 2 + 0);
			vkCmdWriteTimestamp2(cmd, VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT, timing.timestampPool, qidx);
		}
		auto cpuStart = std::chrono::high_resolution_clock::now();

		// Begin dynamic rendering if the pass declared attachments
		bool doRendering = (!p.colorAttachments.empty() || p.hasDepth);
		if (doRendering)
		{
			std::vector<VkRenderingAttachmentInfo> colorInfos;
			colorInfos.reserve(p.colorAttachments.size());
			VkRenderingAttachmentInfo depthInfo{};
			bool hasDepth = false;

			// Choose renderArea as the min of all attachment extents.
			// Do not pre-clamp to drawExtent here: swapchain passes (ImGui, present)
			// should be able to use the full window extent.
			VkExtent2D chosenExtent{0, 0};
			auto clamp_min = [](VkExtent2D a, VkExtent2D b) {
				return VkExtent2D{std::min(a.width, b.width), std::min(a.height, b.height)};
			};
			auto set_or_clamp = [&](VkExtent2D e) {
				if (chosenExtent.width == 0 || chosenExtent.height == 0) chosenExtent = e;
				else chosenExtent = clamp_min(chosenExtent, e);
			};

			// Resolve color attachments
			VkExtent2D firstColorExtent{0, 0};
			bool warnedExtentMismatch = false;
			for (const auto &a: p.colorAttachments)
			{
				const RGImageRecord *rec = _impl->resources.get_image(a.image);
				if (!rec || rec->imageView == VK_NULL_HANDLE) continue;
				VkClearValue *pClear = nullptr;
				VkClearValue clear = a.clear;
				if (a.clearOnLoad) pClear = &clear;
				VkRenderingAttachmentInfo info = vkinit::attachment_info(rec->imageView, pClear,
				                                                         VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL);
				if (!a.store) info.storeOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
				colorInfos.push_back(info);
				if (rec->extent.width && rec->extent.height) set_or_clamp(rec->extent);
				if (firstColorExtent.width == 0 && firstColorExtent.height == 0)
				{
					firstColorExtent = rec->extent;
				}
				else if (!warnedExtentMismatch && (
					         rec->extent.width != firstColorExtent.width || rec->extent.height != firstColorExtent.
					         height))
				{
					Logger::warn(
						"[RG] Pass '{}' has color attachments with mismatched extents ({}x{} vs {}x{}). Using min().",
						p.name,
						firstColorExtent.width, firstColorExtent.height,
						rec->extent.width, rec->extent.height);
					warnedExtentMismatch = true;
				}
			}

			if (p.hasDepth)
			{
				const RGImageRecord *rec = _impl->resources.get_image(p.depthAttachment.image);
				if (rec && rec->imageView != VK_NULL_HANDLE)
				{
					depthInfo = vkinit::depth_attachment_info(rec->imageView, VK_IMAGE_LAYOUT_DEPTH_ATTACHMENT_OPTIMAL);
					if (p.depthAttachment.clearOnLoad)
					{
						depthInfo.loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
						depthInfo.clearValue = p.depthAttachment.clear;
					}
					else
					{
						depthInfo.loadOp = VK_ATTACHMENT_LOAD_OP_LOAD;
					}
					if (!p.depthAttachment.store) depthInfo.storeOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
					hasDepth = true;
					if (rec->extent.width && rec->extent.height) set_or_clamp(rec->extent);
				}
			}

			if (chosenExtent.width == 0 || chosenExtent.height == 0)
			{
				chosenExtent = _impl->context->getDrawExtent();
			}

			VkRenderingInfo ri{};
			ri.sType = VK_STRUCTURE_TYPE_RENDERING_INFO;
			ri.renderArea = VkRect2D{VkOffset2D{0, 0}, chosenExtent};
			ri.layerCount = 1;
			ri.colorAttachmentCount = static_cast<uint32_t>(colorInfos.size());
			ri.pColorAttachments = colorInfos.empty() ? nullptr : colorInfos.data();
			ri.pDepthAttachment = hasDepth ? &depthInfo : nullptr;
			ri.pStencilAttachment = nullptr;

			vkCmdBeginRendering(cmd, &ri);
		}

		if (p.record)
		{
			RGPassResources res(&_impl->resources);
			p.record(cmd, res, _impl->context);
		}

		if (doRendering)
		{
			vkCmdEndRendering(cmd);
		}

		// CPU end and timestamp end
		auto cpuEnd = std::chrono::high_resolution_clock::now();
		if (passIndex < timing.passInfos.size())
		{
			timing.passInfos[passIndex].cpuMillis = std::chrono::duration<float, std::milli>(cpuEnd - cpuStart).count();
		}
		if (timing.timestampPool != VK_NULL_HANDLE)
		{
			const uint32_t qidx = static_cast<uint32_t>(passIndex * 2 + 1);
			vkCmdWriteTimestamp2(cmd, VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT, timing.timestampPool, qidx);
			timing.wroteTimestamps[passIndex] = true;
		}

		if (_impl->context && _impl->context->getDevice())
		{
			vkdebug::cmd_end_label(_impl->context->getDevice()->device(), cmd);
		}
	}
}

// --- Import helpers ---
void RenderGraph::add_letterbox(RGImageHandle sourceDraw, RGImageHandle targetSwapchain,
                                RGImageHandle overlay, bool capture)
{
    if (!sourceDraw || !targetSwapchain) return;

    struct PresentPush
    {
        glm::vec4 rect;
        float white, ui_white, peak;
        int mode, has_overlay, encode_srgb;
    };

	add_pass(
        capture ? "CaptureLetterbox" : "PresentLetterbox",
		RGPassType::Graphics,
        [sourceDraw, targetSwapchain, overlay](RGPassBuilder &builder, EngineContext *) {
			builder.read(sourceDraw, RGImageUsage::SampledFragment);
            if (overlay) builder.read(overlay, RGImageUsage::SampledFragment);
			VkClearValue clear{};
			clear.color = {{0.f, 0.f, 0.f, 1.f}};
			builder.write_color(targetSwapchain, true, clear);
		},
        [sourceDraw, targetSwapchain, overlay, capture](VkCommandBuffer cmd, const RGPassResources &res, EngineContext *ctx) {
			if (!ctx || !ctx->currentFrame || !ctx->pipelines) return;

			VkImageView srcView = res.image_view(sourceDraw);
			VkImageView dstView = res.image_view(targetSwapchain);
			if (srcView == VK_NULL_HANDLE || dstView == VK_NULL_HANDLE) return;

			VkPipeline pipeline = VK_NULL_HANDLE;
			VkPipelineLayout layout = VK_NULL_HANDLE;
            auto *swap = ctx->getSwapchain();
            const VkFormat swapFmt = capture ? SwapchainManager::sdr_format : swap->swapchainImageFormat();
            const std::string name = "present_letterbox." + std::to_string(swapFmt);
            if (!ctx->pipelines->getGraphics(name, pipeline, layout))
			{
				GraphicsPipelineCreateInfo info{};
				info.vertexShaderPath = ctx->getAssets()->shaderPath("common/fullscreen.vert.spv");
				info.fragmentShaderPath = ctx->getAssets()->shaderPath("post/present_letterbox.frag.spv");
                info.setLayouts = {ctx->getDescriptorLayouts()->singleImageLayout(),
                                   ctx->getDescriptorLayouts()->singleImageLayout()};

				VkPushConstantRange pcr{};
				pcr.stageFlags = VK_SHADER_STAGE_FRAGMENT_BIT;
				pcr.offset = 0;
                pcr.size = sizeof(PresentPush);
				info.pushConstants = {pcr};

                info.configure = vkutil::fullscreen_config(swapFmt);

                if (!ctx->pipelines->createGraphicsPipeline(name, info))
				{
					return;
				}
                if (!ctx->pipelines->getGraphics(name, pipeline, layout))
				{
					return;
				}
			}

			VkDevice device = ctx->getDevice()->device();
			VkDescriptorSetLayout setLayout = ctx->getDescriptorLayouts()->singleImageLayout();
            const auto bindImage = [&](VkImageView view) {
                VkDescriptorSet set = ctx->currentFrame->_frameDescriptors.allocate(device, setLayout);
                DescriptorWriter writer;
                writer.write_image(0, view, ctx->getSamplers()->defaultLinear(),
                                   VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
                                   VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER);
                writer.update_set(device, set);
                return set;
            };
            VkDescriptorSet scene = bindImage(srcView);
            VkDescriptorSet sets[] = {scene, overlay ? bindImage(res.image_view(overlay)) : scene};

			vkCmdBindPipeline(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, pipeline);
            vkCmdBindDescriptorSets(cmd, VK_PIPELINE_BIND_POINT_GRAPHICS, layout, 0, 2, sets, 0, nullptr);

			VkExtent2D srcSize = ctx->getDrawExtent();
			VkExtent2D dstSize = ctx->getSwapchain()->swapchainExtent();
			VkRect2D dstRect = vkutil::compute_letterbox_rect(srcSize, dstSize);

			float minX = dstSize.width > 0 ? float(dstRect.offset.x) / float(dstSize.width) : 0.f;
			float minY = dstSize.height > 0 ? float(dstRect.offset.y) / float(dstSize.height) : 0.f;
			float sizeX = dstSize.width > 0 ? float(dstRect.extent.width) / float(dstSize.width) : 1.f;
			float sizeY = dstSize.height > 0 ? float(dstRect.extent.height) / float(dstSize.height) : 1.f;

            const auto &display = swap->display;
            const float scale = swap->sc_rgb_scale();
            const PresentPush pc{{minX, minY, sizeX, sizeY}, std::min(display.paper_white, swap->peak_nits()) * scale,
                                 swap->ui_nits() * scale, swap->peak_nits() * scale,
                                 static_cast<int>(capture ? SwapchainManager::Output::SDR : swap->output()),
                                 overlay.valid(), capture || swap->encode_srgb()};
            vkCmdPushConstants(cmd, layout, VK_SHADER_STAGE_FRAGMENT_BIT, 0, sizeof(pc), &pc);

			VkViewport vp{0.f, 0.f, float(dstSize.width), float(dstSize.height), 0.f, 1.f};
			VkRect2D sc{{0, 0}, dstSize};
			vkCmdSetViewport(cmd, 0, 1, &vp);
			vkCmdSetScissor(cmd, 0, 1, &sc);
			vkCmdDraw(cmd, 3, 1, 0, 0);
		});

}

void RenderGraph::add_present_chain(RGImageHandle sourceDraw,
                                    RGImageHandle targetSwapchain,
                                    std::function<void(RenderGraph &)> appendExtra,
                                    RGImageHandle overlay)
{
	if (!sourceDraw.valid() || !targetSwapchain.valid()) return;

    add_letterbox(sourceDraw, targetSwapchain, overlay, false);

	if (appendExtra)
	{
		appendExtra(*this);
	}

	add_pass(
		"PreparePresent",
		RGPassType::Transfer,
		[targetSwapchain](RGPassBuilder &builder, EngineContext *) {
			builder.write(targetSwapchain, RGImageUsage::Present);
		},
		[](VkCommandBuffer, const RGPassResources &, EngineContext *) {
		});
}

static RGImageHandle import_shared_target(RenderGraph &graph, const char *name, const AllocatedImage &image,
                                          VkExtent2D extent)
{
    RGImportedImageDesc desc{};
    desc.name = name;
    desc.image = image.image;
    desc.imageView = image.imageView;
    desc.format = image.imageFormat;
    desc.extent = extent;
    // Discard the contents after the preceding frame's accesses complete.
    desc.currentStage = VK_PIPELINE_STAGE_2_ALL_COMMANDS_BIT;
    desc.currentAccess = VK_ACCESS_2_MEMORY_WRITE_BIT;
    return graph.import_image(desc);
}

RGImageHandle RenderGraph::import_draw_image()
{
    return import_shared_target(*this, "drawImage", _impl->context->getSwapchain()->drawImage(),
                                _impl->context->getDrawExtent());
}

namespace
{
	const char *debug_image_usage_name(RGImageUsage usage)
	{
		switch (usage)
		{
			case RGImageUsage::SampledFragment: return "SampledFragment";
			case RGImageUsage::SampledCompute: return "SampledCompute";
			case RGImageUsage::TransferSrc: return "TransferSrc";
			case RGImageUsage::ColorAttachment: return "ColorAttachment";
			case RGImageUsage::DepthAttachment: return "DepthAttachment";
			case RGImageUsage::ComputeWrite: return "ComputeWrite";
			case RGImageUsage::TransferDst: return "TransferDst";
			case RGImageUsage::Present: return "Present";
			default: return "?";
		}
	}

	const char *debug_buffer_usage_name(RGBufferUsage usage)
	{
		switch (usage)
		{
			case RGBufferUsage::TransferSrc: return "TransferSrc";
			case RGBufferUsage::TransferDst: return "TransferDst";
			case RGBufferUsage::VertexRead: return "VertexRead";
			case RGBufferUsage::IndexRead: return "IndexRead";
			case RGBufferUsage::UniformRead: return "UniformRead";
			case RGBufferUsage::StorageRead: return "StorageRead";
			case RGBufferUsage::StorageReadWrite: return "StorageReadWrite";
			case RGBufferUsage::IndirectArgs: return "IndirectArgs";
			default: return "?";
		}
	}
}

// --- Debug helpers ---
void RenderGraph::debug_get_passes(std::vector<RGDebugPassInfo> &out) const
{
	if (!_impl->lastResolvedPassInfos.empty())
	{
		out = _impl->lastResolvedPassInfos;
		return;
	}

	out.clear();
	out.reserve(_impl->passes.size());
	for (const auto &p: _impl->passes)
	{
		RGDebugPassInfo info{};
		info.name = p.name;
		info.type = p.type;
		info.enabled = p.enabled;
		info.imageReads = static_cast<uint32_t>(p.imageReads.size());
		info.imageWrites = static_cast<uint32_t>(p.imageWrites.size());
		info.bufferReads = static_cast<uint32_t>(p.bufferReads.size());
		info.bufferWrites = static_cast<uint32_t>(p.bufferWrites.size());
		info.colorAttachmentCount = static_cast<uint32_t>(p.colorAttachments.size());
		info.hasDepth = p.hasDepth;
		out.push_back(std::move(info));
	}
}

void RenderGraph::debug_get_images(std::vector<RGDebugImageInfo> &out) const
{
	out.clear();
	out.reserve(_impl->resources.image_count());
	for (uint32_t i = 0; i < _impl->resources.image_count(); ++i)
	{
		const RGImageRecord *rec = _impl->resources.get_image(RGImageHandle{i});
		if (!rec) continue;
		RGDebugImageInfo info{};
		info.id = i;
		info.name = rec->name;
		info.imported = rec->imported;
		info.format = rec->format;
		info.extent = rec->extent;
		info.depth = rec->depth;
		info.creationUsage = rec->creationUsage;
		info.firstUse = rec->firstUse;
		info.lastUse = rec->lastUse;
		if (rec->firstUse >= 0 && static_cast<size_t>(rec->firstUse) < _impl->passes.size())
		{
			info.firstUsePass = _impl->passes[rec->firstUse].name;
		}
		if (rec->lastUse >= 0 && static_cast<size_t>(rec->lastUse) < _impl->passes.size())
		{
			info.lastUsePass = _impl->passes[rec->lastUse].name;
		}
		for (const auto &p : _impl->passes)
		{
			for (const auto &read : p.imageReads)
			{
				if (!read.image.valid() || read.image.id != i) continue;
				info.readers.push_back(p.name + " (" + debug_image_usage_name(read.usage) + ")");
			}
			for (const auto &write : p.imageWrites)
			{
				if (!write.image.valid() || write.image.id != i) continue;
				info.writers.push_back(p.name + " (" + debug_image_usage_name(write.usage) + ")");
			}
		}
		out.push_back(std::move(info));
	}
}

void RenderGraph::debug_get_buffers(std::vector<RGDebugBufferInfo> &out) const
{
	out.clear();
	out.reserve(_impl->resources.buffer_count());
	for (uint32_t i = 0; i < _impl->resources.buffer_count(); ++i)
	{
		const RGBufferRecord *rec = _impl->resources.get_buffer(RGBufferHandle{i});
		if (!rec) continue;
		RGDebugBufferInfo info{};
		info.id = i;
		info.name = rec->name;
		info.imported = rec->imported;
		info.size = rec->size;
		info.usage = rec->usage;
		info.firstUse = rec->firstUse;
		info.lastUse = rec->lastUse;
		if (rec->firstUse >= 0 && static_cast<size_t>(rec->firstUse) < _impl->passes.size())
		{
			info.firstUsePass = _impl->passes[rec->firstUse].name;
		}
		if (rec->lastUse >= 0 && static_cast<size_t>(rec->lastUse) < _impl->passes.size())
		{
			info.lastUsePass = _impl->passes[rec->lastUse].name;
		}
		for (const auto &p : _impl->passes)
		{
			for (const auto &read : p.bufferReads)
			{
				if (!read.buffer.valid() || read.buffer.id != i) continue;
				info.readers.push_back(p.name + " (" + debug_buffer_usage_name(read.usage) + ")");
			}
			for (const auto &write : p.bufferWrites)
			{
				if (!write.buffer.valid() || write.buffer.id != i) continue;
				info.writers.push_back(p.name + " (" + debug_buffer_usage_name(write.usage) + ")");
			}
		}
		out.push_back(std::move(info));
	}
}

RGImageHandle RenderGraph::import_depth_image()
{
    return import_shared_target(*this, "depthImage", _impl->context->getSwapchain()->depthImage(),
                                _impl->context->getDrawExtent());
}

RGImageHandle RenderGraph::import_gbuffer_position()
{
    return import_shared_target(*this, "gBuffer.position", _impl->context->getSwapchain()->gBufferPosition(),
                                _impl->context->getDrawExtent());
}

RGImageHandle RenderGraph::import_gbuffer_normal()
{
    return import_shared_target(*this, "gBuffer.normal", _impl->context->getSwapchain()->gBufferNormal(),
                                _impl->context->getDrawExtent());
}

RGImageHandle RenderGraph::import_gbuffer_albedo()
{
    return import_shared_target(*this, "gBuffer.albedo", _impl->context->getSwapchain()->gBufferAlbedo(),
                                _impl->context->getDrawExtent());
}

RGImageHandle RenderGraph::import_gbuffer_extra()
{
    return import_shared_target(*this, "gBuffer.extra", _impl->context->getSwapchain()->gBufferExtra(),
                                _impl->context->getDrawExtent());
}

RGImageHandle RenderGraph::import_id_buffer()
{
    return import_shared_target(*this, "idBuffer.objectID", _impl->context->getSwapchain()->idBuffer(),
                                _impl->context->getDrawExtent());
}

RGImageHandle RenderGraph::import_swapchain_image(uint32_t index)
{
	RGImportedImageDesc d{};
	d.name = "swapchain.image";
	const auto &views = _impl->context->getSwapchain()->swapchainImageViews();
	const auto &imgs = _impl->context->getSwapchain()->swapchainImages();
	d.image = imgs[index];
	d.imageView = views[index];
	d.format = _impl->context->getSwapchain()->swapchainImageFormat();
	d.extent = _impl->context->getSwapchain()->swapchainExtent();
	// Track actual layout across frames. After present, images are in PRESENT_SRC_KHR.
	d.currentLayout = _impl->context->getSwapchain()->swapchain_image_layout(index);
	d.currentStage = swapchain_acquire_stages;
	d.currentAccess = VK_ACCESS_2_MEMORY_READ_BIT;
	return import_image(d);
}

void RenderGraph::resolve_timings(uint32_t frame_slot)
{
	Impl::FrameTimingState &timing = _impl->ensure_frame_timing(frame_slot);
	if (timing.timestampPool == VK_NULL_HANDLE || timing.passInfos.empty())
	{
		_impl->lastResolvedPassInfos.clear();
		return;
	}

	VkPhysicalDeviceProperties props{};
	vkGetPhysicalDeviceProperties(_impl->context->getDevice()->physicalDevice(), &props);
	const double tickNs = props.limits.timestampPeriod;

	for (auto &info : timing.passInfos)
	{
		info.gpuMillis = -1.0f;
	}

	for (size_t i = 0; i < timing.passInfos.size(); ++i)
	{
		if (i >= timing.wroteTimestamps.size() || !timing.wroteTimestamps[i])
		{
			continue;
		}

		uint64_t results[2] = {};
		const VkResult queryResult = vkGetQueryPoolResults(
			_impl->context->getDevice()->device(), timing.timestampPool,
			static_cast<uint32_t>(i * 2), 2,
			sizeof(results), results, sizeof(uint64_t),
			VK_QUERY_RESULT_64_BIT | VK_QUERY_RESULT_WAIT_BIT);
		if (queryResult != VK_SUCCESS)
		{
			Logger::warn("[RenderGraph] vkGetQueryPoolResults failed: {}", string_VkResult(queryResult));
			continue;
		}

		const uint64_t t0 = results[0];
		const uint64_t t1 = results[1];
		if (t1 > t0)
		{
			double ns = double(t1 - t0) * tickNs;
			timing.passInfos[i].gpuMillis = static_cast<float>(ns / 1.0e6);
		}
	}

	_impl->lastResolvedPassInfos = timing.passInfos;
	_impl->destroy_timestamp_pool(timing);
}
