//*********************************************
// View 3d
//  Copyright (c) Rylogic Ltd 2026
//*********************************************
#include "pr/view3d-12/population/population.h"
#include "pr/view3d-12/main/renderer.h"
#include "pr/view3d-12/model/model.h"
#include "pr/view3d-12/model/nugget.h"
#include "pr/view3d-12/material/material.h"
#include "pr/view3d-12/material/material_pass.h"
#include "pr/view3d-12/material/components/shader_overlays.h"
#include "pr/view3d-12/shaders/shader.h"
#include "pr/view3d-12/shaders/shader_procedural.h"

namespace pr::rdr12
{
	using namespace ::pr::compute;

	namespace
	{
		// Constants of one classification. Mirrors 'CullConstants' in 'population_cull.hlsl'.
		struct CullConstants
		{
			v4 planes[4];
			v4 eye;
			v4 range_origin;
			float size_scale;
			uint32_t arg_count;
			uint32_t list_base;
			uint32_t list_count;
			uint32_t prototype_count;
			uint32_t header_size;
			float coverage;
			uint32_t min_lod;
			v4 projection_x;
			v4 projection_y;
			v4 projection_w;
			v4 envelope_centre;
			v4 envelope_radius;
		};
		static_assert(sizeof(CullConstants) == 208, "Must match CullConstants in population_cull.hlsl");

		// Include displaced geometry in both view rejection and shadow bounds without changing the stored block.
		BBox BlockBounds(BBox box, BBox const& envelope)
		{
			// Only vertical motion is allowed within the footprint.
			if (envelope.m_radius.x >= 0 && std::abs(box.m_centre.x - envelope.m_centre.x) <= box.m_radius.x + envelope.m_radius.x && std::abs(box.m_centre.y - envelope.m_centre.y) <= box.m_radius.y + envelope.m_radius.y)
			{
				// Keep the horizontal extent and cover both ends of the displacement.
				auto const lo = std::min(box.m_centre.z - box.m_radius.z, envelope.m_centre.z - envelope.m_radius.z);
				auto const hi = std::max(box.m_centre.z + box.m_radius.z, envelope.m_centre.z + envelope.m_radius.z);
				box.m_centre.z = (lo + hi) * 0.5f;
				box.m_radius.z = (hi - lo) * 0.5f;
			}
			return box;
		}

		// The classification constants of one prototype. Mirrors 'PrototypeConstants' in 'population_cull.hlsl'.
		struct PrototypeConstants
		{
			v4 bound;
			v4 lod_size[PopulationMaxLods / 4];
			v4 lod_fade[PopulationMaxLods / 4];
			v4 fade;
			float draw_distance;
			uint32_t lod_count;
			uint32_t list_first;
			uint32_t pad;
		};
		static_assert(sizeof(PrototypeConstants) == 112, "Must match PrototypeConstants in population_cull.hlsl");

		// A block that passed the CPU culling test. Mirrors 'VisibleBlock' in 'population_cull.hlsl'.
		struct VisibleBlock
		{
			uint32_t first;
			uint32_t capacity;
			uint32_t block;
			uint32_t pad;
		};

		// The template of an indirect draw argument record. Mirrors 'ArgTemplate' in 'population_cull.hlsl'.
		struct ArgTemplate
		{
			uint32_t list;
			uint32_t count;
			uint32_t start;
			uint32_t span;
		};

		// Root parameters of the classification kernels.
		enum class ECullParam
		{
			Constants,
			Instances,
			Blocks,
			LiveCounts,
			Args,
			Prototypes,
			View,
		};

		// Root parameters of population producers. See the producer bindings in 'population.hlsli'.
		enum class EProduceParam
		{
			Constants,
			Instances,
			LiveCounts,
			Payload,
		};

		// The state that shaders read population buffers in.
		constexpr auto ShaderReadState = D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE | D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE;

		// The byte offset of the first list entry in a classification of 'pop' with 'arg_count' argument records. The header and the records come first.
		int64_t ListBase(Population const& pop, int64_t arg_count)
		{
			// List entries are 16-byte aligned
			return PadTo<int64_t>(pop.HeaderSize() + arg_count * PopulationCuller::ArgStride, 16);
		}

		// The size of a classification of 'pop' whose list entries start at 'list_base'. Each instance has up to two list entries, because a LOD
		// transition adds a complementary entry.
		int64_t ClassificationSize(Population const& pop, int64_t list_base)
		{
			// The entries follow the header and argument records
			return list_base + int64_t(pop.m_instance_capacity) * 2 * sizeof(PopulationEntry);
		}

		// Create a buffer of 'size' bytes. Default-heap buffers return to the common state; upload buffers stay readable.
		D3DPtr<ID3D12Resource> CreateBuffer(ID3D12Device4* device, int64_t size, D3D12_RESOURCE_FLAGS flags, char const* name, D3D12_HEAP_TYPE heap_type = D3D12_HEAP_TYPE_DEFAULT)
		{
			// Describe a plain buffer. Buffers must use the row-major layout.
			auto heap = D3D12_HEAP_PROPERTIES{ .Type = heap_type };
			auto state = heap_type == D3D12_HEAP_TYPE_UPLOAD ? D3D12_RESOURCE_STATE_GENERIC_READ : D3D12_RESOURCE_STATE_COMMON;
			auto desc = D3D12_RESOURCE_DESC{
				.Dimension = D3D12_RESOURCE_DIMENSION_BUFFER,
				.Alignment = 0,
				.Width = s_cast<uint64_t>(PadTo<int64_t>(std::max<int64_t>(size, 4), 4)),
				.Height = 1,
				.DepthOrArraySize = 1,
				.MipLevels = 1,
				.Format = DXGI_FORMAT_UNKNOWN,
				.SampleDesc = { .Count = 1, .Quality = 0 },
				.Layout = D3D12_TEXTURE_LAYOUT_ROW_MAJOR,
				.Flags = flags,
			};

			// Create the resource and register its default state for command list state tracking.
			D3DPtr<ID3D12Resource> res;
			Check(device->CreateCommittedResource(&heap, D3D12_HEAP_FLAG_NONE, &desc, state, nullptr, __uuidof(ID3D12Resource), (void**)res.address_of()));
			DefaultResState(res.get(), state);
			DebugName(res, name);
			PR_GPU_MEMORY_TRACK(res.get(), name);
			return res;
		}

		// True if a world-space box may hold instances that are visible: it is on the inside of all four 'planes', its closest point is within 'far_limit'
		// of 'origin', and its furthest point is at least 'near_limit' from 'origin'. The distance tests assume the box contains the instance origins and
		// bounding spheres. The test is conservative: a box crossing a plane or a distance limit counts as visible.
		// This runs for every block of every population in every view, so it uses plain scalar maths, which stays cheap in unoptimised builds.
		bool BlockVisible(v4 const (&planes)[4], v4 const& origin, float near_limit, float far_limit, BBox const& bbox)
		{
			// Compare the box's projected half-size along each plane normal with the signed distance of its centre.
			auto const& c = bbox.m_centre;
			auto const& r = bbox.m_radius;
			for (auto const& p : planes)
			{
				if (p.x * c.x + p.y * c.y + p.z * c.z + p.w + std::abs(p.x) * r.x + std::abs(p.y) * r.y + std::abs(p.z) * r.z < 0)
					return false;
			}

			// Instance spheres and origins are inside the box, so the box is beyond the far_limit limit only when its closest point is.
			if (far_limit != std::numeric_limits<float>::infinity())
			{
				auto dx = std::max(std::abs(c.x - origin.x) - r.x, 0.0f);
				auto dy = std::max(std::abs(c.y - origin.y) - r.y, 0.0f);
				auto dz = std::max(std::abs(c.z - origin.z) - r.z, 0.0f);
				if (dx * dx + dy * dy + dz * dz > far_limit * far_limit)
					return false;
			}

			// Every instance origin is nearer than the box's furthest point, so the whole box is too near_limit when its furthest point is.
			if (near_limit > 0)
			{
				auto dx = std::abs(c.x - origin.x) + r.x;
				auto dy = std::abs(c.y - origin.y) + r.y;
				auto dz = std::abs(c.z - origin.z) + r.z;
				if (dx * dx + dy * dy + dz * dz < near_limit * near_limit)
					return false;
			}
			return true;
		}

		// Reject materials that population draws cannot honour. Population draws are opaque, so blended transparency is not supported. Alpha testing is supported.
		// Forward and shadow overlays must keep the stock root signature, because it holds the population bindings. Their vertex shaders must come from
		// procedural overlays, which are written for the population contract; other vertex shader overlays do not place vertices at instances.
		void ValidateMaterials(Population::Proxy const& proxy, Model const& model)
		{
			// Check every nugget, including dependents.
			for (auto& nugget : Enumerate(model.m_nuggets))
			{
				for (auto& nug : nugget.Dependents())
				{
					// Blending only matters for nuggets that have a forward pass. The proxy's material override replaces every nugget's material.
					auto const& material = proxy.m_material != nullptr ? *proxy.m_material.get() : nug.mat();
					auto const* pass = material.Pass(ERenderStep::RenderForward);
					if (pass != nullptr && pass->RequiresAlpha(proxy.m_base, material, nug))
						throw std::invalid_argument(std::format("Population model '{}' has a material that requires alpha blending", model.m_name));

					// Only the forward and shadow passes draw populations
					if (auto const* overlays = material.Component<materials::ShaderOverlays>())
					{
						for (auto const& entry : overlays->m_overlays)
						{
							if (entry.m_rdr_step != ERenderStep::RenderForward && entry.m_rdr_step != ERenderStep::ShadowMap)
								continue;
							if (entry.m_overlay->m_signature)
								throw std::invalid_argument(std::format("Population model '{}' has a material with a forward or shadow overlay that replaces the root signature", model.m_name));
							if (entry.m_overlay->m_code.VS && dynamic_cast<ProceduralShader const*>(entry.m_overlay.get()) == nullptr)
								throw std::invalid_argument(std::format("Population model '{}' has a material with a non-procedural forward or shadow vertex shader overlay", model.m_name));
							if (entry.m_overlay->m_code.VS && model.m_skin)
								throw std::invalid_argument(std::format("Population model '{}' is skinned, so its materials cannot replace the vertex shader that poses it", model.m_name));
						}
					}
				}
			}
		}
	}

	// Return the dither word that an ordinary object at 'origin' uses to draw 'coverage' of its pixels.
	uint32_t PopulationDitherWord(v4 const& origin, float coverage, bool complement)
	{
		// Hash the origin bits exactly as 'DitherSeed' in 'population_cull.hlsl' does, so the object and instance masks line up
		auto bx = std::bit_cast<uint32_t>(origin.x);
		auto by = std::bit_cast<uint32_t>(origin.y);
		auto bz = std::bit_cast<uint32_t>(origin.z);
		auto h = (bx * 0x9E3779B1u) ^ (by * 0x85EBCA77u) ^ (bz * 0xC2B2AE3Du);
		h ^= h >> 15;
		h *= 0x85EBCA77u;
		h ^= h >> 13;
		auto seed = h & PopulationDitherSeedMask;

		// Pack the seed and the unorm16 coverage as 'DitherWord' does
		auto cov = static_cast<uint32_t>(std::clamp(coverage, 0.0f, 1.0f) * 65535.0f + 0.5f);
		return PopulationDitherActive | (seed << PopulationDitherSeedShift) | cov | (complement ? PopulationDitherComplement : 0u);
	}

	// Validate 'lods' and create a prototype.
	PopulationPrototype::PopulationPrototype(std::span<PopulationLod const> lods, float draw_distance, PopulationFade fade_in, PopulationFade fade_out)
		: RefCounted<PopulationPrototype>()
		, m_lods(lods.begin(), lods.end())
		, m_draw_distance(draw_distance)
		, m_fade_in(fade_in)
		, m_fade_out(fade_out)
		, m_bound()
	{
		// Check the LOD count and the draw range.
		if (lods.empty() || isize(lods) > PopulationMaxLods)
			throw std::invalid_argument(std::format("A population prototype needs 1 to {} LODs", PopulationMaxLods));
		if (!(draw_distance >= 0) || !std::isfinite(draw_distance))
			throw std::invalid_argument("Population draw distance must be finite and non-negative");

		// Check the fade bands. Bands must not overlap, because an instance has one distance dither at a time.
		for (auto const& fade : { fade_in, fade_out })
		{
			// Reject negative or non-finite values.
			if (!(fade.m_start >= 0) || !std::isfinite(fade.m_start) || !(fade.m_width >= 0) || !std::isfinite(fade.m_width))
				throw std::invalid_argument("Population fade bands must have finite, non-negative starts and widths");
		}
		if (fade_in.used() && fade_out.used() && !(fade_in.end() <= fade_out.m_start))
			throw std::invalid_argument("Population fade-in band must end before the fade-out band starts");
		if (fade_in.used() && draw_distance > 0 && !(fade_in.m_start < draw_distance))
			throw std::invalid_argument("Population fade-in band must start within the draw distance");

		// Check each LOD, and that thresholds decrease without overlapping transition bands.
		for (int i = 0, iend = isize(lods); i != iend; ++i)
		{
			auto const& lod = lods[i];
			if (lod.m_model == nullptr)
				throw std::invalid_argument(std::format("Population LOD {} has no model", i));
			if (!(lod.m_min_size >= 0) || !std::isfinite(lod.m_min_size) || !(lod.m_transition >= 0) || !std::isfinite(lod.m_transition))
				throw std::invalid_argument(std::format("Population LOD {} has an invalid size threshold or transition", i));
			if (i != 0 && !(lod.m_min_size < lods[i - 1].m_min_size))
				throw std::invalid_argument(std::format("Population LOD {} threshold must be less than LOD {}'s", i, i - 1));
			if (i != 0 && lod.m_min_size * (1 + lod.m_transition) > lods[i - 1].m_min_size)
				throw std::invalid_argument(std::format("Population LOD {} transition band overlaps LOD {}'s threshold", i, i - 1));
		}

		// Bound all LODs with one sphere around the union of their boxes.
		auto bbox = BBox::Reset();
		for (auto const& lod : lods)
			Grow(bbox, lod.m_model->m_bbox);

		if (!bbox.valid())
			throw std::invalid_argument("Population LOD models have no valid bounds");

		m_bound = bbox.Centre().w0() + v4{ 0, 0, 0, Length(bbox.Radius().xyz) };

		// Block culling for the fade bands treats block bounds as bounds of the instance origins.
		if ((fade_in.used() || fade_out.used()) && !(Length(m_bound.xyz) <= m_bound.w))
			throw std::invalid_argument("Population fade bands need the instance origin inside the prototype bounding sphere");
	}

	// Ref-counting clean up function
	void PopulationPrototype::RefCountZero(RefCounted<PopulationPrototype>* doomed)
	{
		delete static_cast<PopulationPrototype*>(doomed);
	}

	// Create a population of 'prototypes' with fixed capacities.
	Population::Population(Renderer& rdr, std::span<PopulationPrototypePtr const> prototypes, int instance_capacity, int block_capacity, int payload_size, ESortGroup sort_group)
		: RefCounted<Population>()
		, m_rdr(&rdr)
		, m_prototypes(prototypes.begin(), prototypes.end())
		, m_lists()
		, m_block_near()
		, m_block_far()
		, m_sort_group(sort_group)
		, m_instance_capacity(instance_capacity)
		, m_payload_size(payload_size)
		, m_coverage(1.0f)
		, m_reflected(true)
		, m_instances()
		, m_live_counts()
		, m_payload()
		, m_prototype_table()
		, m_blocks(s_cast<size_t>(std::max(block_capacity, 0)))
		, m_proxies()
		, m_views()
		, m_pending()
		, m_produce_cs()
		, m_produce_sig()
		, m_produce_pso()
		, m_revision()
		, m_scratch_bytes()
		, m_scratch_high_water()
		, m_upload_bytes()
		, m_producer_dispatches()
		, m_mutex()
	{
		// Check the description. The payload is addressed in 4-byte words by shaders, so its size is a whole number of words.
		if (prototypes.empty())
			throw std::invalid_argument("A population requires at least one prototype");
		if (std::ranges::any_of(prototypes, [](PopulationPrototypePtr const& p) { return p == nullptr; }))
			throw std::invalid_argument("Population prototypes must not be null");
		if (instance_capacity <= 0 || block_capacity <= 0 || payload_size < 0)
			throw std::invalid_argument("Population capacities must be positive, and the payload size non-negative");
		if (payload_size % 4 != 0)
			throw std::invalid_argument("The population payload size must be a multiple of 4 bytes");

		// Create the GPU buffers up front, so capacity failures happen here rather than mid-frame. GPU producers write them through unordered access.
		auto device = rdr.d3d();
		m_instances = CreateBuffer(device, int64_t(instance_capacity) * sizeof(PopulationInstance), D3D12_RESOURCE_FLAG_ALLOW_UNORDERED_ACCESS, "Population:Instances");
		m_live_counts = CreateBuffer(device, int64_t(block_capacity) * sizeof(uint32_t), D3D12_RESOURCE_FLAG_ALLOW_UNORDERED_ACCESS, "Population:LiveCounts");
		if (payload_size != 0)
			m_payload = CreateBuffer(device, payload_size, D3D12_RESOURCE_FLAG_ALLOW_UNORDERED_ACCESS, "Population:Payload");

		// Give each (prototype, LOD) a steady and a dithered visible list, and record each prototype's classification constants. Prototypes are
		// immutable, so the table is uploaded once. An unused fade-out band starts beyond any distance. An unused fade-in band is already [0, 0],
		// which rejects nothing.
		auto table = std::vector<PrototypeConstants>{};
		for (int p = 0, pend = isize(m_prototypes); p != pend; ++p)
		{
			auto const& proto = *m_prototypes[p].get();
			auto constants = PrototypeConstants{
				.bound = proto.m_bound,
				.lod_size = {},
				.lod_fade = {},
				.fade = v4{ proto.m_fade_in.m_start, proto.m_fade_in.m_width, proto.m_fade_out.used() ? proto.m_fade_out.m_start : std::numeric_limits<float>::max(), proto.m_fade_out.m_width },
				.draw_distance = proto.m_draw_distance,
				.lod_count = s_cast<uint32_t>(proto.m_lods.size()),
				.list_first = s_cast<uint32_t>(m_lists.size()),
				.pad = 0,
			};
			for (int lod = 0, lend = isize(proto.m_lods); lod != lend; ++lod)
			{
				constants.lod_size[lod / 4][lod % 4] = proto.m_lods[lod].m_min_size;
				constants.lod_fade[lod / 4][lod % 4] = proto.m_lods[lod].m_transition;
				m_lists.push_back(List{ .m_prototype = p, .m_lod = lod, .m_dithered = false });
				m_lists.push_back(List{ .m_prototype = p, .m_lod = lod, .m_dithered = true });
			}
			table.push_back(constants);
		}
		m_prototype_table = CreateBuffer(device, isize(table) * sizeof(PrototypeConstants), D3D12_RESOURCE_FLAG_NONE, "Population:Prototypes");
		Enqueue(m_prototype_table.get(), 0, std::as_bytes(std::span{ table }));

		// The CPU block test classifies all prototypes at once, so it uses the loosest limits of any prototype. A block can only be too near
		// when every prototype fades in, and is unlimited when any prototype is.
		constexpr auto unlimited = std::numeric_limits<float>::infinity();
		m_block_near = unlimited;
		m_block_far = 0;
		for (auto const& ptr : m_prototypes)
		{
			auto const& proto = *ptr.get();
			auto far_limit = std::min(proto.m_draw_distance > 0 ? proto.m_draw_distance : unlimited, proto.m_fade_out.used() ? proto.m_fade_out.end() : unlimited);
			m_block_far = std::max(m_block_far, far_limit);
			m_block_near = std::min(m_block_near, proto.m_fade_in.used() ? proto.m_fade_in.m_start : 0.0f);
		}

		// Each list draws through a proxy at the origin. Population vertices are placed by the instance records, not by the proxy transform.
		m_proxies.resize(m_lists.size());
		for (int i = 0, iend = isize(m_proxies); i != iend; ++i)
		{
			m_proxies[i].m_model = m_prototypes[m_lists[i].m_prototype]->m_lods[m_lists[i].m_lod].m_model;
			m_proxies[i].m_material = m_prototypes[m_lists[i].m_prototype]->m_lods[m_lists[i].m_lod].m_material;
			m_proxies[i].m_i2w = m4x4::Identity();
			ValidateMaterials(m_proxies[i], *m_proxies[i].m_model.get());

			// Skinned LODs read their instance poses from the payload
			if (m_proxies[i].m_model->m_skin && payload_size == 0)
				throw std::invalid_argument(std::format("Population model '{}' is skinned, so the population needs a payload for its poses", m_proxies[i].m_model->m_name));
		}

		// Blocks have no live instances until they are defined.
		auto bytes = s_cast<size_t>(block_capacity) * sizeof(uint32_t);
		std::memset(Stage({ .m_dst = m_live_counts.get() }, bytes, alignof(uint32_t)), 0, bytes);
	}

	// Release the GPU buffers once the GPU has finished with them.
	Population::~Population()
	{
		m_rdr->DeferRelease(m_instances);
		m_rdr->DeferRelease(m_live_counts);
		m_rdr->DeferRelease(m_prototype_table);
		if (m_payload != nullptr)
			m_rdr->DeferRelease(m_payload);
		if (m_produce_pso != nullptr)
			m_rdr->DeferRelease(m_produce_pso);
		if (m_produce_sig != nullptr)
			m_rdr->DeferRelease(m_produce_sig);

		for (auto& [key, view] : m_views)
		{
			// The readback buffer stays mapped for its lifetime.
			m_rdr->DeferRelease(view.m_res);
			if (view.m_readback != nullptr)
			{
				view.m_readback->Unmap(0, nullptr);
				m_rdr->DeferRelease(view.m_readback);
			}
		}
	}

	// The number of block slots.
	int Population::BlockCapacity() const
	{
		return isize(m_blocks);
	}

	// The size of the list header of a classification.
	int Population::HeaderSize() const
	{
		return PopulationHeaderSize(isize(m_lists));
	}

	// Define block 'index'.
	void Population::SetBlock(int index, BBox const& bbox, int first, int capacity, int live_count)
	{
		// A single block uses the same range and bounds checks as a contiguous batch.
		auto block = PopulationBlockDesc{ bbox, first, capacity, live_count };
		SetBlocks(index, { &block, 1 });
	}

	// Publish a consecutive set of blocks and one GPU live-count range.
	void Population::SetBlocks(int first_block, std::span<PopulationBlockDesc const> blocks)
	{
		// Validate every record before changing any CPU or queued GPU state.
		if (first_block < 0 || first_block > BlockCapacity() || blocks.size() > s_cast<size_t>(BlockCapacity() - first_block))
			throw std::out_of_range(std::format("Population block range starting at {} is out of range [0,{})", first_block, BlockCapacity()));

		for (auto const& b : blocks)
		{
			// Live slots must fit their block and every block must fit the population and culling dispatch.
			if (b.m_first < 0 || b.m_capacity <= 0 || b.m_capacity > PopulationCuller::MaxBlockCapacity || int64_t(b.m_first) + b.m_capacity > m_instance_capacity)
				throw std::out_of_range(std::format("Population block slots [{},{}) are outside the instance capacity {}", b.m_first, int64_t(b.m_first) + b.m_capacity, m_instance_capacity));
			if (b.m_live_count < 0 || b.m_live_count > b.m_capacity)
				throw std::out_of_range(std::format("Population block live count {} is outside [0,{}]", b.m_live_count, b.m_capacity));
			if (!b.m_bbox.valid())
				throw std::invalid_argument("Population block bounds are invalid");
		}
		if (blocks.empty())
			return;

		// Publish the CPU bounds and their GPU counts together, after reserving the only operation that can fail.
		std::lock_guard lock(m_mutex);
		auto counts = reinterpret_cast<uint32_t*>(Stage({ .m_dst = m_live_counts.get(), .m_ofs = int64_t(first_block) * 4 }, blocks.size() * sizeof(uint32_t), alignof(uint32_t)));
		for (int i = 0; i != isize(blocks); ++i)
		{
			// Count i controls the same dense block index used by the CPU culler.
			auto const& b = blocks[i];
			m_blocks[first_block + i] = PopulationBlock{ .m_bbox = b.m_bbox, .m_first = b.m_first, .m_capacity = b.m_capacity, .m_active = true };
			counts[i] = s_cast<uint32_t>(b.m_live_count);
		}
		++m_revision;
	}

	// Stop drawing block 'index'.
	void Population::RemoveBlock(int index)
	{
		// Inactive blocks are skipped by the CPU block test, so their GPU live count does not matter.
		if (index < 0 || index >= BlockCapacity())
			throw std::out_of_range(std::format("Population block index {} is out of range [0,{})", index, BlockCapacity()));

		std::lock_guard lock(m_mutex);
		m_blocks[index].m_active = false;
		++m_revision;
	}

	// Draw a fraction 'coverage' of the pixels of every instance.
	void Population::SetCoverage(float coverage)
	{
		// The revision changes only with the coverage, so cached shadow views are redrawn only while it changes.
		if (!(coverage >= 0.0f && coverage <= 1.0f))
			throw std::invalid_argument(std::format("Population coverage {} is outside [0,1]", coverage));

		std::lock_guard lock(m_mutex);
		if (m_coverage == coverage)
			return;

		m_coverage = coverage;
		++m_revision;
	}

	// Publish the same transient bounds to the block and instance cullers.
	void Population::SetHeightEnvelope(BBox const& envelope)
	{
		// Repeated bounds, including repeated clears, leave cached shadow views valid.
		std::lock_guard lock(m_mutex);
		if (m_height_envelope == envelope)
			return;

		// Invalidate cached views without staging a new GPU live count.
		m_height_envelope = envelope;
		++m_revision;
	}

	// True if the population is drawn in reflection views.
	bool Population::Reflected() const
	{
		// Reflection views are drawn every frame, so the flag needs no revision change
		return m_reflected.load(std::memory_order_relaxed);
	}
	void Population::SetReflected(bool reflected)
	{
		// Reflection views are drawn every frame, so the flag needs no revision change
		m_reflected.store(reflected, std::memory_order_relaxed);
	}

	// Call 'fn' with the bounds of each active block, and return the content revision read under the same lock.
	uint64_t Population::ActiveBlocks(std::function<void(BBox const&)> fn)
	{
		// The lock keeps the blocks and the revision consistent with each other.
		std::lock_guard lock(m_mutex);
		for (auto const& blk : m_blocks)
		{
			if (blk.m_active)
				fn(BlockBounds(blk.m_bbox, m_height_envelope));
		}
		return m_revision;
	}

	// Copy 'instances' into slots [first, first + instances.size()).
	void Population::UpdateInstances(int first, std::span<PopulationInstance const> instances)
	{
		// Validate the slot range.
		if (first < 0 || int64_t(first) + isize(instances) > m_instance_capacity)
			throw std::out_of_range(std::format("Population instance slots [{},{}) are outside the capacity {}", first, int64_t(first) + isize(instances), m_instance_capacity));
		if (instances.empty())
			return;

		std::lock_guard lock(m_mutex);
		Enqueue(m_instances.get(), int64_t(first) * sizeof(PopulationInstance), byte_span(instances));
		++m_revision;
	}

	// Copy 'data' into the payload buffer at byte offset 'ofs'.
	void Population::UpdatePayload(int64_t ofs, std::span<uint8_t const> data)
	{
		// Validate the byte range.
		if (ofs < 0 || ofs + isize(data) > m_payload_size)
			throw std::out_of_range(std::format("Population payload range [{},{}) is outside the payload size {}", ofs, ofs + isize(data), m_payload_size));
		if (data.empty())
			return;

		std::lock_guard lock(m_mutex);
		Enqueue(m_payload.get(), ofs, std::as_bytes(data));
		++m_revision;
	}

	// Queue a producer dispatch for the next frame.
	void Population::Produce(std::span<uint8_t const> cs, std::span<std::byte const> constants, iv3 groups)
	{
		// Validate the dispatch before recording any GPU work.
		if (cs.empty())
			throw std::invalid_argument("A population producer requires compute bytecode");
		if (constants.empty() || constants.size() > D3D12_REQ_CONSTANT_BUFFER_ELEMENT_COUNT * 16ULL)
			throw std::invalid_argument("Population producer constants must contain 1 to 65536 bytes");
		for (int i = 0; i != 3; ++i)
		{
			// Each dimension must be a positive count within the D3D12 limit.
			if (groups[i] <= 0 || groups[i] > D3D12_CS_DISPATCH_MAX_THREAD_GROUPS_PER_DIMENSION)
				throw std::invalid_argument("Population producer thread-group counts are invalid");
		}

		std::lock_guard lock(m_mutex);

		// All producers share one binding layout, so the root signature is created once.
		if (m_produce_sig == nullptr)
		{
			m_produce_sig = RootSig(ERootSigFlags::ComputeOnly)
				.CBuf(hlsl::ECBufReg::b0)
				.UAV(hlsl::EUAVReg::u0, 1)
				.UAV(hlsl::EUAVReg::u1, 1)
				.UAV(hlsl::EUAVReg::u2, 1)
				.Create(m_rdr->d3d(), "PopulationProducerSig");
		}

		// Rebuild the pipeline only when the bytecode changes. Queued dispatches hold their own reference to the old pipeline.
		if (!std::ranges::equal(cs, m_produce_cs))
		{
			if (m_produce_pso != nullptr)
				m_rdr->DeferRelease(m_produce_pso);

			m_produce_cs.assign(cs.begin(), cs.end());
			m_produce_pso = ComputePSO(m_produce_sig.get(), std::span<uint8_t const>(m_produce_cs)).Create(m_rdr->d3d(), "PopulationProducerPSO");
		}

		// The root CBV points directly into the queued page, so reserve a CBV-aligned range.
		auto dst = Stage({ .m_pso = m_produce_pso, .m_groups = groups }, isize(constants), D3D12_CONSTANT_BUFFER_DATA_PLACEMENT_ALIGNMENT);
		std::memcpy(dst, constants.data(), constants.size());
		++m_revision;
	}

	// Record the pending uploads and producer dispatches into 'cmd_list'.
	void Population::Flush(GfxCmdList& cmd_list, GpuViewHeap& heap, GpuSync const& gsync)
	{
		// Take the pending work, so callers can queue more while this frame records. The diagnostics count the work as it is taken.
		// Upload pages are recycled even when there is no pending work, so idle populations still free and retire their pages.
		std::vector<PendingWork> pending;
		{
			std::lock_guard lock(m_mutex);
			RecycleUploadPages(gsync);
			pending.swap(m_pending);
			for (auto const& p : pending)
			{
				if (p.m_pso == nullptr)
					m_upload_bytes += p.m_size;
				else
					++m_producer_dispatches;
			}
		}
		if (pending.empty())
			return;

		// Record the work in submission order, so a later update of the same bytes wins, whether it is a copy or a dispatch.
		BarrierBatch barriers(cmd_list);
		auto heap_set = false;
		for (auto i = pending.begin(); i != pending.end();)
		{
			// Record a run of copies with one batch of barriers on each side.
			if (i->m_pso == nullptr)
			{
				// Move every destination to the copy state in one batch.
				auto end = std::find_if(i, pending.end(), [](PendingWork const& p) { return p.m_pso != nullptr; });
				for (auto p = i; p != end; ++p)
					barriers.Transition(p->m_dst, D3D12_RESOURCE_STATE_COPY_DEST);

				barriers.Commit();

				// Copy each range in order. CopyBufferRegion retains both resources on this command list's allocator fence.
				for (auto p = i; p != end; ++p)
					cmd_list.CopyBufferRegion(p->m_dst, s_cast<uint64_t>(p->m_ofs), p->m_src.get(), s_cast<uint64_t>(p->m_src_ofs), s_cast<uint64_t>(p->m_size));

				// Leave the buffers readable by the culling and drawing shaders.
				for (auto p = i; p != end; ++p)
					barriers.Transition(p->m_dst, ShaderReadState);

				barriers.Commit();
				i = end;
				continue;
			}

			// Record a producer dispatch. Descriptor tables bound the views to the buffer sizes, so writes outside the buffers are discarded.
			{
				if (!heap_set)
				{
					auto heaps = { heap.get() };
					cmd_list.SetDescriptorHeaps({ heaps.begin(), heaps.size() });
					heap_set = true;
				}

				auto instances_uav = D3D12_UNORDERED_ACCESS_VIEW_DESC{
					.Format = DXGI_FORMAT_UNKNOWN,
					.ViewDimension = D3D12_UAV_DIMENSION_BUFFER,
					.Buffer = { .FirstElement = 0, .NumElements = s_cast<UINT>(m_instance_capacity), .StructureByteStride = sizeof(PopulationInstance), .CounterOffsetInBytes = 0, .Flags = D3D12_BUFFER_UAV_FLAG_NONE },
				};
				auto live_counts_uav = D3D12_UNORDERED_ACCESS_VIEW_DESC{
					.Format = DXGI_FORMAT_UNKNOWN,
					.ViewDimension = D3D12_UAV_DIMENSION_BUFFER,
					.Buffer = { .FirstElement = 0, .NumElements = s_cast<UINT>(BlockCapacity()), .StructureByteStride = sizeof(uint32_t), .CounterOffsetInBytes = 0, .Flags = D3D12_BUFFER_UAV_FLAG_NONE },
				};

				// Populations without a payload bind a null view, which reads zero and discards writes.
				auto payload_uav = D3D12_UNORDERED_ACCESS_VIEW_DESC{
					.Format = DXGI_FORMAT_R32_TYPELESS,
					.ViewDimension = D3D12_UAV_DIMENSION_BUFFER,
					.Buffer = { .FirstElement = 0, .NumElements = s_cast<UINT>(std::max(m_payload_size / 4, 1)), .StructureByteStride = 0, .CounterOffsetInBytes = 0, .Flags = D3D12_BUFFER_UAV_FLAG_RAW },
				};

				barriers.Transition(m_instances.get(), D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
				barriers.Transition(m_live_counts.get(), D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
				if (m_payload != nullptr)
					barriers.Transition(m_payload.get(), D3D12_RESOURCE_STATE_UNORDERED_ACCESS);

				barriers.Commit();

				// Binding the CBV through GpuAddress retains its page just like an explicit copy source.
				auto cbuf = GpuAddress(i->m_src, i->m_src_ofs);
				cmd_list.SetComputeRootSignature(m_produce_sig.get());
				cmd_list.SetPipelineState(i->m_pso.get());
				cmd_list.SetComputeRootConstantBufferView(EProduceParam::Constants, cbuf);
				cmd_list.SetComputeRootDescriptorTable(EProduceParam::Instances, heap.Add(m_instances.get(), instances_uav));
				cmd_list.SetComputeRootDescriptorTable(EProduceParam::LiveCounts, heap.Add(m_live_counts.get(), live_counts_uav));
				cmd_list.SetComputeRootDescriptorTable(EProduceParam::Payload, heap.Add(m_payload.get(), payload_uav));
				cmd_list.Dispatch(i->m_groups);

				// Return the buffers to the state that consumers read them in. The transition also orders the writes before later reads.
				barriers.Transition(m_instances.get(), ShaderReadState);
				barriers.Transition(m_live_counts.get(), ShaderReadState);
				if (m_payload != nullptr)
					barriers.Transition(m_payload.get(), ShaderReadState);

				barriers.Commit();

				// The command list may execute after the cached pipeline is replaced, so this reference is released once the GPU is done with it.
				m_rdr->DeferRelease(i->m_pso);
				++i;
			}
		}
	}

	// Return the classification scratch buffer for 'view_key'.
	ID3D12Resource* Population::ViewBuffer(uint64_t view_key, int64_t size)
	{
		// Views are created on first use
		std::lock_guard lock(m_mutex);
		return GrowViewBuffer(m_views[view_key], size);
	}

	// Create the classification resources of 'view_keys' ahead of their first use.
	void Population::ReserveViews(std::span<uint64_t const> view_keys, int64_t size)
	{
		// Each key gets its scratch buffer and its readback ring. Keys that already have them keep them.
		std::lock_guard lock(m_mutex);
		for (auto key : view_keys)
		{
			auto& view = m_views[key];
			GrowViewBuffer(view, size);
			CreateReadback(view);
		}
	}

	// Return the scratch buffer of 'view', growing it to at least 'size' bytes.
	ID3D12Resource* Population::GrowViewBuffer(ViewScratch& view, int64_t size)
	{
		// Grow the view's buffer when it is too small. The old buffer may still be in use by frames in flight.
		// The view layout changes a little with the drawn nuggets and grows with the instance capacity, so the buffer grows by at least half
		// and is rounded up to the 64 KB buffer allocation granularity. Small layout changes then reuse the buffer instead of replacing it.
		if (view.m_res == nullptr || view.m_size < size)
		{
			if (view.m_res != nullptr)
				m_rdr->DeferRelease(view.m_res);

			auto new_size = PadTo<int64_t>(std::max(size, view.m_size + view.m_size / 2), D3D12_DEFAULT_RESOURCE_PLACEMENT_ALIGNMENT);
			m_scratch_bytes += new_size - view.m_size;
			m_scratch_high_water = std::max(m_scratch_high_water, m_scratch_bytes);
			view.m_res = CreateBuffer(m_rdr->d3d(), new_size, D3D12_RESOURCE_FLAG_ALLOW_UNORDERED_ACCESS, "Population:View");
			view.m_size = new_size;
		}
		return view.m_res.get();
	}

	// Record a copy of a classification's list header into the view's readback ring.
	void Population::ReadBackDiagnostics(GfxCmdList& cmd_list, GpuSync const& gsync, uint64_t view_key, PopulationViewStats const& cpu)
	{
		std::lock_guard lock(m_mutex);
		auto& view = m_views.at(view_key);
		CreateReadback(view);

		// Publish completed slots first, so the slot reused below is the oldest. If every slot is still pending, the oldest result is superseded.
		// Copies on one queue complete in order, so the slot's earlier copy cannot land after this one.
		PollDiagnostics();
		auto slot_index = 0;
		for (int i = 1; i != ReadbackSlots; ++i)
		{
			if (view.m_slots[i].m_sequence < view.m_slots[slot_index].m_sequence)
				slot_index = i;
		}

		// The copy completes with the next sync point on 'gsync'.
		auto& slot = view.m_slots[slot_index];
		slot.m_fence = gsync.m_fence;
		slot.m_sync_point = gsync.NextSyncPoint();
		slot.m_sequence = ++view.m_sequence;
		slot.m_cpu = cpu;
		cmd_list.CopyBufferRegion(view.m_readback.get(), s_cast<uint64_t>(slot_index * HeaderSize()), view.m_res.get(), 0, HeaderSize());
	}

	// Create the diagnostics readback ring of 'view' if it has none.
	void Population::CreateReadback(ViewScratch& view)
	{
		// Readback buffers stay mapped, because the GPU only writes them and the CPU reads completed slots.
		if (view.m_readback != nullptr)
			return;

		auto heap = D3D12_HEAP_PROPERTIES{ .Type = D3D12_HEAP_TYPE_READBACK };
		auto desc = D3D12_RESOURCE_DESC{
			.Dimension = D3D12_RESOURCE_DIMENSION_BUFFER,
			.Alignment = 0,
			.Width = s_cast<uint64_t>(ReadbackSlots * HeaderSize()),
			.Height = 1,
			.DepthOrArraySize = 1,
			.MipLevels = 1,
			.Format = DXGI_FORMAT_UNKNOWN,
			.SampleDesc = { .Count = 1, .Quality = 0 },
			.Layout = D3D12_TEXTURE_LAYOUT_ROW_MAJOR,
			.Flags = D3D12_RESOURCE_FLAG_NONE,
		};
		Check(m_rdr->d3d()->CreateCommittedResource(&heap, D3D12_HEAP_FLAG_NONE, &desc, D3D12_RESOURCE_STATE_COPY_DEST, nullptr, __uuidof(ID3D12Resource), (void**)view.m_readback.address_of()));
		DefaultResState(view.m_readback.get(), D3D12_RESOURCE_STATE_COPY_DEST);
		DebugName(view.m_readback, "Population:Diagnostics");
		PR_GPU_MEMORY_TRACK(view.m_readback.get(), "Population:Diagnostics");

		void* mapped = nullptr;
		Check(view.m_readback->Map(0, nullptr, &mapped));
		view.m_mapped = static_cast<std::byte const*>(mapped);
	}

	// Return the current diagnostics.
	PopulationStats Population::Stats()
	{
		// Publish completed readbacks, then report the CPU state with them.
		std::lock_guard lock(m_mutex);
		PollDiagnostics();

		auto stats = PopulationStats{
			.m_instance_capacity = m_instance_capacity,
			.m_block_capacity = BlockCapacity(),
			.m_active_blocks = 0,
			.m_admitted_instances = 0,
			.m_resident_bytes = s_cast<int64_t>(m_instance_capacity * sizeof(PopulationInstance) + BlockCapacity() * sizeof(uint32_t) + m_payload_size + m_prototypes.size() * sizeof(PrototypeConstants)),
			.m_scratch_bytes = m_scratch_bytes,
			.m_scratch_high_water = m_scratch_high_water,
			.m_upload_bytes = m_upload_bytes,
			.m_producer_dispatches = m_producer_dispatches,
			.m_views = 0,
			.m_classified = {},
		};
		for (auto const& blk : m_blocks)
		{
			if (!blk.m_active)
				continue;

			++stats.m_active_blocks;
			stats.m_admitted_instances += blk.m_capacity;
		}

		// Sum the latest completed classification of each view.
		for (auto const& [key, view] : m_views)
		{
			if (view.m_latest_sequence == 0)
				continue;

			auto const& v = view.m_latest;
			auto& sum = stats.m_classified;
			++stats.m_views;
			sum.m_blocks_rejected += v.m_blocks_rejected;
			sum.m_blocks_overflow += v.m_blocks_overflow;
			sum.m_instances_tested += v.m_instances_tested;
			sum.m_entries_emitted += v.m_entries_emitted;
			for (int lod = 0; lod != PopulationMaxLods; ++lod)
				sum.m_entries_per_lod[lod] += v.m_entries_per_lod[lod];

			sum.m_indirect_draws += v.m_indirect_draws;
			sum.m_live_count_violations += v.m_live_count_violations;
		}
		return stats;
	}

	// Publish readback slots whose copies have completed.
	void Population::PollDiagnostics()
	{
		for (auto& [key, view] : m_views)
		{
			for (int i = 0; i != ReadbackSlots; ++i)
			{
				// Skip empty slots and copies that the GPU has not finished.
				auto& slot = view.m_slots[i];
				if (slot.m_fence == nullptr || slot.m_fence->GetCompletedValue() < slot.m_sync_point)
					continue;

				// Combine the CPU counters with the header's GPU counters, keeping only the newest classification.
				if (slot.m_sequence > view.m_latest_sequence)
				{
					// Header words: per-list entry counts at COUNTS, and the tested/emitted/live-count counters at DIAG. See 'population_cull.hlsl'.
					auto const* header = reinterpret_cast<uint32_t const*>(view.m_mapped + int64_t(i) * HeaderSize());
					auto stats = slot.m_cpu;
					for (int list = 0, lend = isize(m_lists); list != lend; ++list)
						stats.m_entries_per_lod[m_lists[list].m_lod] += header[PopulationHeaderCounts / 4 + list];

					stats.m_instances_tested = header[PopulationHeaderDiag / 4 + 0];
					stats.m_entries_emitted = header[PopulationHeaderDiag / 4 + 1];
					stats.m_live_count_violations = header[PopulationHeaderDiag / 4 + 2];
					view.m_latest = stats;
					view.m_latest_sequence = slot.m_sequence;
				}
				slot.m_fence = nullptr;
			}
		}
	}

	// Ref-counting clean up function
	void Population::RefCountZero(RefCounted<Population>* doomed)
	{
		delete static_cast<Population*>(doomed);
	}

	// Queue a copy of 'data' to 'dst' at byte offset 'ofs'. Callers hold 'm_mutex' or have exclusive access.
	void Population::Enqueue(ID3D12Resource* dst, int64_t ofs, std::span<std::byte const> data)
	{
		// Copy the borrowed caller bytes once, while the managed pin or native span is still valid.
		auto mem = Stage({ .m_dst = dst, .m_ofs = ofs }, isize(data), 1);
		std::memcpy(mem, data.data(), data.size());
	}

	// Reserve write-only bytes in an immutable queue entry. The active small page is appended to, never rewound, until the next flush seals it.
	std::byte* Population::Stage(PendingWork work, int64_t size, int alignment)
	{
		// Pack ordinary uploads into pages of the minimum committed buffer granularity.
		constexpr int64_t page_size = D3D12_DEFAULT_RESOURCE_PLACEMENT_ALIGNMENT;
		std::byte* mem = nullptr;
		int64_t ofs = 0;
		if (size >= page_size)
		{
			// A large upload gets a page of its own. Rounding the size up to a power of two lets later uploads of a similar size reuse the page.
			auto page = AcquireUploadPage(s_cast<int64_t>(std::bit_ceil(s_cast<uint64_t>(size))));
			mem = page.m_mem;
			work.m_src = page.m_res;
			m_pages_unflushed.push_back(std::move(page));
		}
		else
		{
			// Start a new active page when the upload does not fit. The full page is read by pending work, so it waits for the next flush to tag it.
			ofs = PadTo<int64_t>(m_stage_used, alignment);
			if (m_stage.m_res == nullptr || size > page_size - ofs)
			{
				if (m_stage.m_res != nullptr)
					m_pages_unflushed.push_back(std::move(m_stage));

				m_stage = AcquireUploadPage(page_size);
				ofs = 0;
			}

			// GPU work on the same page reads earlier, disjoint ranges only.
			mem = m_stage.m_mem;
			work.m_src = m_stage.m_res;
			m_stage_used = ofs + size;
		}

		// Reserve the immutable range before returning writable bytes; no window, speculative fence value or managed pointer is stored.
		work.m_src_ofs = ofs;
		work.m_size = size;
		m_pending.push_back(std::move(work));
		return mem + ofs;
	}

	// Return a free upload page of exactly 'capacity' bytes, creating one if none is free.
	Population::UploadPage Population::AcquireUploadPage(int64_t capacity)
	{
		// Reuse the most recently freed matching page, so pages that stay unused age out and are retired by 'RecycleUploadPages'.
		for (auto i = m_pages_free.size(); i-- != 0;)
		{
			if (m_pages_free[i].m_capacity != capacity)
				continue;

			auto page = std::move(m_pages_free[i]);
			m_pages_free.erase(m_pages_free.begin() + i);
			return page;
		}

		// Create and map a new page. The persistent mapping is valid until the resource is destroyed. This CPU never reads an upload page.
		auto res = CreateBuffer(m_rdr->d3d(), capacity, D3D12_RESOURCE_FLAG_NONE, "Population:Upload", D3D12_HEAP_TYPE_UPLOAD);
		auto read_range = D3D12_RANGE{};
		std::byte* mem = nullptr;
		Check(res->Map(0, &read_range, reinterpret_cast<void**>(&mem)));
		return UploadPage{
			.m_res = std::move(res),
			.m_mem = mem,
			.m_capacity = capacity,
			.m_fence = nullptr,
			.m_sync_point = 0,
			.m_freed_at = 0,
		};
	}

	// Seal the active page, tag the staging pages with the next sync point of 'gsync', free the pages that the GPU has finished reading, and retire idle free pages.
	void Population::RecycleUploadPages(GpuSync const& gsync)
	{
		// Free pages that stay unused for this many flushes are destroyed, so a burst of uploads does not keep its memory forever.
		constexpr int64_t IdleFlushLimit = 300;

		// Seal the active page, so later uploads go to a new page. Each page is tagged once, by the only flush that reads it. Re-tagging a page
		// with a later flush would drop this flush's dependency, because flushes for different windows may submit in a different order than they record.
		if (m_stage.m_res != nullptr)
		{
			m_pages_unflushed.push_back(std::move(m_stage));
			m_stage = {};
			m_stage_used = 0;
		}

		// The commands recorded by this flush execute before the next sync point is added to 'gsync', so that sync point marks when the GPU has
		// finished reading these pages.
		auto sync_point = gsync.NextSyncPoint();
		for (auto& page : m_pages_unflushed)
		{
			page.m_fence = gsync.m_fence;
			page.m_sync_point = sync_point;
			m_pages_in_flight.push_back(std::move(page));
		}
		m_pages_unflushed.clear();
		++m_flush_count;

		// Free the in-flight pages that the GPU has finished reading. Neighbouring pages usually share a fence, so its completed value is read
		// once per run of pages. Recorded command lists hold their own references, so a page freed here is never destroyed while in use.
		ID3D12Fence* fence = nullptr;
		uint64_t completed = 0;
		size_t keep = 0;
		for (size_t i = 0; i != m_pages_in_flight.size(); ++i)
		{
			// Keep pages that the GPU may still read, compacting them to the front of the list.
			auto& page = m_pages_in_flight[i];
			assert(page.m_fence != nullptr && "Only pages read by flushed work are in flight");
			if (page.m_fence.get() != fence)
			{
				fence = page.m_fence.get();
				completed = fence->GetCompletedValue();
			}
			if (completed < page.m_sync_point)
			{
				if (keep != i)
					m_pages_in_flight[keep] = std::move(page);

				++keep;
				continue;
			}

			// Move the finished page to the free list, stamped with the flush count for retirement.
			page.m_fence = nullptr;
			page.m_freed_at = m_flush_count;
			m_pages_free.push_back(std::move(page));
		}
		m_pages_in_flight.resize(keep);

		// Retire free pages that have been idle too long.
		std::erase_if(m_pages_free, [&](UploadPage const& page) { return m_flush_count - page.m_freed_at > IdleFlushLimit; });
	}

	// Create the classification pipeline.
	PopulationCuller::PopulationCuller(Renderer& rdr)
		: m_signature()
		, m_pso_clear()
		, m_pso_count()
		, m_pso_prefix()
		, m_pso_scatter()
	{
		auto device = rdr.d3d();

		// The kernels share one root signature. See 'population_cull.hlsl' for the bindings.
		m_signature = RootSig(ERootSigFlags::ComputeOnly)
			.CBuf(hlsl::ECBufReg::b0)
			.SRV(hlsl::ESRVReg::t0)
			.SRV(hlsl::ESRVReg::t1)
			.SRV(hlsl::ESRVReg::t2)
			.SRV(hlsl::ESRVReg::t3)
			.SRV(hlsl::ESRVReg::t4)
			.UAV(hlsl::EUAVReg::u0)
			.Create(device, "PopulationCullSig");

		m_pso_clear = ComputePSO(m_signature.get(), shader_code::population_clear_cs).Create(device, "PopulationClearPSO");
		m_pso_count = ComputePSO(m_signature.get(), shader_code::population_count_cs).Create(device, "PopulationCountPSO");
		m_pso_prefix = ComputePSO(m_signature.get(), shader_code::population_prefix_cs).Create(device, "PopulationPrefixPSO");
		m_pso_scatter = ComputePSO(m_signature.get(), shader_code::population_scatter_cs).Create(device, "PopulationScatterPSO");
	}

	// Classify 'pop' for 'view'.
	PopulationViewLists PopulationCuller::Cull(GfxCmdList& cmd_list, GpuUploadBuffer& upload, GpuSync const& gsync, Population& pop, PopulationViewDesc const& view, ERenderStep step, PopulationSteadySplit split_steady)
	{
		// The world-space side planes of the frustum, from the rows of the world to clip transform. Inside means 'dot(n, p) + d >= 0'.
		v4 planes[4];
		{
			auto row = [&](int i)
			{
				return v4{ view.m_w2s.x[i], view.m_w2s.y[i], view.m_w2s.z[i], view.m_w2s.w[i] };
			};
			auto r0 = row(0), r1 = row(1), r3 = row(3);
			planes[0] = r3 + r0;
			planes[1] = r3 - r0;
			planes[2] = r3 + r1;
			planes[3] = r3 - r1;
			for (auto& p : planes)
				p /= Length(p.xyz);
		}

		// Select the blocks that can contain visible instances. The GPU tests individual instances within these.
		auto visible = std::vector<VisibleBlock>{};
		auto block_depth = std::vector<float>{};
		auto max_capacity = 0;
		auto cpu_stats = PopulationViewStats{};
		auto coverage = 1.0f;
		auto envelope = BBox::Reset();
		{
			// Index the raw block array, because checked vector indexing dominates this loop in unoptimised builds.
			std::lock_guard lock(pop.m_mutex);
			coverage = pop.m_coverage;
			envelope = pop.m_height_envelope;
			auto const* blocks = pop.m_blocks.data();
			visible.reserve(std::min<size_t>(pop.m_blocks.size(), MaxVisibleBlocks));
			block_depth.reserve(visible.capacity());
			for (int b = 0, bend = isize(pop.m_blocks); b != bend; ++b)
			{
				auto const& blk = blocks[b];
				if (!blk.m_active)
					continue;
				if (!BlockVisible(planes, view.m_range_origin, pop.m_block_near, pop.m_block_far, BlockBounds(blk.m_bbox, envelope)))
				{
					++cpu_stats.m_blocks_rejected;
					continue;
				}

				// One dispatch row per visible block. Blocks beyond the dispatch limit are not drawn, and are reported.
				if (isize(visible) == MaxVisibleBlocks)
				{
					++cpu_stats.m_blocks_overflow;
					continue;
				}

				visible.push_back(VisibleBlock{ .first = s_cast<uint32_t>(blk.m_first), .capacity = s_cast<uint32_t>(blk.m_capacity), .block = s_cast<uint32_t>(b), .pad = 0 });
				block_depth.push_back(LengthSq(blk.m_bbox.m_centre - view.m_eye.w1()));
				max_capacity = std::max(max_capacity, blk.m_capacity);
			}
		}

		// Order perspective views' blocks from near to far. Each block is one dispatch row, and the GPU fills the lists roughly in dispatch order,
		// so nearer instances tend to draw first and depth testing skips hidden pixels. Parallel views have no finite eye to order from.
		if (view.m_projection == EPopulationProjection::Perspective && visible.size() > 1)
		{
			// Sort an index order by depth, then permute the blocks.
			auto order = std::vector<int>(visible.size());
			std::iota(order.begin(), order.end(), 0);
			std::sort(order.begin(), order.end(), [&](int lhs, int rhs) { return block_depth[lhs] < block_depth[rhs]; });
			auto sorted = std::vector<VisibleBlock>{};
			sorted.reserve(visible.size());
			for (auto i : order)
				sorted.push_back(visible[i]);

			visible.swap(sorted);
		}

		// Build the draw list: an indexed and a non-indexed argument record for each drawable nugget of each list.
		// The steady and dithered lists of a (prototype, LOD) are adjacent in the view buffer, so one draw can cover both by spanning two lists.
		// Every draw costs GPU time even when its lists are empty, so the lists are drawn separately only for nuggets whose steady entries
		// draw with different shaders. Both lists' proxies draw the same LOD model, so they have the same nuggets.
		auto header_size = pop.HeaderSize();
		auto lists = PopulationViewLists{ .m_population = &pop, .m_scratch = nullptr, .m_list_base = 0, .m_offsets = s_cast<uint32_t>(PopulationHeaderOffsets(isize(pop.m_lists))), .m_draws = {} };
		auto args = std::vector<ArgTemplate>{};
		args.reserve(pop.m_lists.size() * 4);
		lists.m_draws.reserve(isize(pop.m_lists) * 2);
		for (int list = 0, lend = isize(pop.m_lists); list != lend; ++list)
		{
			auto const& [prototype, lod, dithered] = pop.m_lists[list];
			PopulationNuggets(pop.m_proxies[list], step, [&](Nugget const& nug, Material const& material)
			{
				// A steady list draws alone only when its nugget splits, and then the dithered list draws alone too. Otherwise the steady
				// list's draw spans the dithered list, which follows it, and draws its entries with the dithered list's shaders.
				auto split = split_steady != nullptr && split_steady(nug, material);
				if (dithered && !split)
					return;

				auto span = dithered || split ? 1U : 2U;
				auto draw_list = span == 2 ? list + 1 : list;

				// Records 2k and 2k+1 are the indexed and non-indexed draws of the nugget.
				auto i = isize(args);
				args.push_back(ArgTemplate{ .list = s_cast<uint32_t>(list), .count = s_cast<uint32_t>(nug.m_irange.size()), .start = s_cast<uint32_t>(nug.m_irange.m_beg), .span = span });
				args.push_back(ArgTemplate{ .list = s_cast<uint32_t>(list), .count = s_cast<uint32_t>(nug.m_vrange.size()), .start = s_cast<uint32_t>(nug.m_vrange.m_beg), .span = span });
				lists.m_draws.push_back(PopulationViewDraw{
					.m_proxy = &pop.m_proxies[draw_list],
					.m_nugget = &nug,
					.m_prototype = prototype,
					.m_lod = lod,
					.m_list = list,
					.m_dithered = dithered || span == 2,
					.m_args_indexed = header_size + int64_t(i + 0) * ArgStride,
					.m_args_vertex = header_size + int64_t(i + 1) * ArgStride,
				});
			});
		}

		// Size the view buffer: header, argument records, then up to two list entries per instance (a transition adds a complementary entry).
		auto list_base = ListBase(pop, isize(args));
		auto view_size = ClassificationSize(pop, list_base);
		auto scratch = pop.ViewBuffer(view.m_key, view_size);
		lists.m_scratch = scratch;
		lists.m_list_base = s_cast<uint32_t>(list_base);

		// Classification constants. The per-prototype constants are in the population's prototype table.
		auto cb = CullConstants{};
		for (int i = 0; i != 4; ++i)
			cb.planes[i] = planes[i];

		cb.eye = v4{ view.m_eye.x, view.m_eye.y, view.m_eye.z, static_cast<float>(view.m_projection) };
		cb.range_origin = view.m_range_origin.w1();
		cb.range_origin.w = view.m_min_radius_ratio;
		cb.size_scale = view.m_size_scale;
		cb.arg_count = s_cast<uint32_t>(args.size());
		cb.list_base = s_cast<uint32_t>(list_base);
		cb.list_count = s_cast<uint32_t>(pop.m_lists.size());
		cb.prototype_count = s_cast<uint32_t>(pop.m_prototypes.size());
		cb.header_size = s_cast<uint32_t>(header_size);
		cb.coverage = coverage;
		cb.envelope_centre = envelope.m_centre;
		cb.envelope_radius = envelope.m_radius;
		cb.min_lod = s_cast<uint32_t>(view.m_min_lod);
		cb.projection_x = v4{ view.m_w2s.x.x, view.m_w2s.y.x, view.m_w2s.z.x, view.m_w2s.w.x };
		cb.projection_y = v4{ view.m_w2s.x.y, view.m_w2s.y.y, view.m_w2s.z.y, view.m_w2s.w.y };
		cb.projection_w = v4{ view.m_w2s.x.w, view.m_w2s.y.w, view.m_w2s.z.w, view.m_w2s.w.w };

		// Upload the per-view inputs. Root SRVs need a valid address even when a table is empty.
		auto upload_table = [&]<typename T>(std::vector<T> const& table)
		{
			auto alloc = upload.Alloc(std::max<int64_t>(isize(table), 1) * sizeof(T), 16);
			if (!table.empty())
				memcpy(alloc.m_mem + alloc.m_ofs, table.data(), table.size() * sizeof(T));

			return GpuAddress(alloc);
		};
		auto cb_addr = upload.Add(cb, D3D12_CONSTANT_BUFFER_DATA_PLACEMENT_ALIGNMENT, false);
		auto blocks_addr = upload_table(visible);
		auto args_addr = upload_table(args);

		// The kernels read the population buffers and write the view buffer. The payload is read only by the draws that follow.
		BarrierBatch barriers(cmd_list);
		barriers.Transition(pop.m_instances.get(), ShaderReadState);
		barriers.Transition(pop.m_live_counts.get(), ShaderReadState);
		barriers.Transition(pop.m_prototype_table.get(), ShaderReadState);
		if (pop.m_payload != nullptr)
			barriers.Transition(pop.m_payload.get(), ShaderReadState);

		barriers.Transition(scratch, D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
		barriers.Commit();

		cmd_list.SetComputeRootSignature(m_signature.get());
		cmd_list.SetComputeRootConstantBufferView(ECullParam::Constants, cb_addr);
		cmd_list.SetComputeRootShaderResourceView(ECullParam::Instances, GpuAddress(pop.m_instances));
		cmd_list.SetComputeRootShaderResourceView(ECullParam::Blocks, blocks_addr);
		cmd_list.SetComputeRootShaderResourceView(ECullParam::LiveCounts, GpuAddress(pop.m_live_counts));
		cmd_list.SetComputeRootShaderResourceView(ECullParam::Args, args_addr);
		cmd_list.SetComputeRootShaderResourceView(ECullParam::Prototypes, GpuAddress(pop.m_prototype_table));
		cmd_list.SetComputeRootUnorderedAccessView(ECullParam::View, GpuAddress(scratch));

		// Zero the header, count the visible entries, lay out the lists, then write the entries. Each kernel reads the previous kernel's writes.
		auto groups_x = DispatchCount(max_capacity, 64);
		auto blocks_y = isize(visible);
		cmd_list.SetPipelineState(m_pso_clear.get());
		cmd_list.Dispatch(DispatchCount(header_size / 4, 64), 1, 1);
		barriers.UAV(scratch);
		barriers.Commit();

		if (blocks_y != 0)
		{
			cmd_list.SetPipelineState(m_pso_count.get());
			cmd_list.Dispatch(groups_x, blocks_y, 1);
			barriers.UAV(scratch);
			barriers.Commit();
		}

		cmd_list.SetPipelineState(m_pso_prefix.get());
		cmd_list.Dispatch(1, 1, 1);
		barriers.UAV(scratch);
		barriers.Commit();

		if (blocks_y != 0)
		{
			cmd_list.SetPipelineState(m_pso_scatter.get());
			cmd_list.Dispatch(groups_x, blocks_y, 1);
			barriers.UAV(scratch);
			barriers.Commit();
		}

		// Copy the list header to the diagnostics readback ring, then leave the view buffer readable as draw arguments and by the vertex and pixel shaders.
		cpu_stats.m_indirect_draws = isize(lists.m_draws);
		barriers.Transition(scratch, D3D12_RESOURCE_STATE_COPY_SOURCE);
		barriers.Commit();
		pop.ReadBackDiagnostics(cmd_list, gsync, view.m_key, cpu_stats);

		barriers.Transition(scratch, D3D12_RESOURCE_STATE_INDIRECT_ARGUMENT | ShaderReadState);
		barriers.Commit();
		return lists;
	}

	// The size of the classification scratch buffer that 'Cull' uses for 'pop' and 'step'.
	int64_t PopulationCuller::ViewSize(Population const& pop, ERenderStep step) const
	{
		// Allow an indexed and a non-indexed argument record for each drawn nugget of each list. 'Cull' uses fewer when one draw spans two lists.
		auto arg_count = int64_t{};
		for (auto const& proxy : pop.m_proxies)
			PopulationNuggets(proxy, step, [&](Nugget const&, Material const&) { arg_count += 2; });

		return ClassificationSize(pop, ListBase(pop, arg_count));
	}

	// Return the overlay whose vertex shader 'material' applies for 'step', or null if the stock vertex shader is used.
	Shader const* PopulationVertexOverlay(Material const& material, ERenderStep step)
	{
		// Overlays are applied in order, so the last vertex shader overlay for the step is the one in effect
		Shader const* result = nullptr;
		if (auto const* overlays = material.Component<materials::ShaderOverlays>())
		{
			for (auto const& entry : overlays->m_overlays)
			{
				if (entry.m_rdr_step == step && entry.m_overlay->m_code.VS)
					result = entry.m_overlay.get();
			}
		}
		return result;
	}

	// Describe the view of 'cam' rendered into a viewport 'viewport_height' pixels high.
	PopulationViewDesc PopulationCameraView(uint64_t key, Camera const& cam, float viewport_height)
	{
		// The projected radius in pixels is 'radius * c2s.y.y * height / 2', divided by the distance for perspective projections.
		auto c2s = cam.CameraToScreen();
		auto c2w = cam.CameraToWorld();
		return PopulationViewDesc{
			.m_key = key,
			.m_w2s = c2s * InvertOrthonormal(c2w),
			.m_eye = c2w.pos,
			.m_range_origin = c2w.pos,
			.m_size_scale = 0.5f * viewport_height * c2s.y.y,
			.m_projection = cam.Orthographic() ? EPopulationProjection::Orthographic : EPopulationProjection::Perspective,
		};
	}

	// Describe a view given by its world to clip transform.
	PopulationViewDesc PopulationProjectionView(uint64_t key, m4x4 const& w2s, float viewport_height, v4 range_origin, bool warped_parallel)
	{
		// A warped parallel view has varying W but no finite eye. Measure size from the clip transform instead.
		if (warped_parallel)
		{
			// The shader needs the viewport scale without any projection scale folded into it.
			return PopulationViewDesc{
				.m_key = key,
				.m_w2s = w2s,
				.m_eye = range_origin.w1(),
				.m_range_origin = range_origin.w1(),
				.m_size_scale = 0.5f * viewport_height,
				.m_projection = EPopulationProjection::WarpedParallel,
			};
		}

		// Clip w is the fourth row. Orthographic projections have a constant clip w, so the row has no xyz part.
		auto row3 = v4{ w2s.x.w, w2s.y.w, w2s.z.w, w2s.w.w };
		auto orthographic = Length(row3.xyz) <= 1e-6f * Abs(row3.w);

		// A perspective eye maps to clip x = y = w = 0, so the inverse maps the clip direction (0,0,1,0) to a homogeneous multiple of the eye.
		// Orthographic projections have no eye position, and their projected size does not depend on distance.
		auto eye = range_origin.w1();
		if (!orthographic)
		{
			auto h = Invert(w2s) * v4{ 0, 0, 1, 0 };
			eye = h / h.w;
		}

		// Clip y is the second row. Its xyz length is the projection's y scale because the view part of 'w2s' is orthonormal.
		auto row1 = v4{ w2s.x.y, w2s.y.y, w2s.z.y, w2s.w.y };
		return PopulationViewDesc{
			.m_key = key,
			.m_w2s = w2s,
			.m_eye = eye,
			.m_range_origin = range_origin.w1(),
			.m_size_scale = 0.5f * viewport_height * Length(row1.xyz),
			.m_projection = orthographic ? EPopulationProjection::Orthographic : EPopulationProjection::Perspective,
		};
	}

	// Throw if 'prototype' is null.
	void Validate(PopulationPrototype const* prototype)
	{
		if (prototype == nullptr)
			throw std::runtime_error("Population prototype pointer is null");
	}

	// Throw if 'population' is null.
	void Validate(Population const* population)
	{
		if (population == nullptr)
			throw std::runtime_error("Population pointer is null");
	}
}
