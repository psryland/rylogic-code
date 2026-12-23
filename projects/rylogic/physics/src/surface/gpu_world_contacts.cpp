//*********************************************
// Physics Engine
//  Copyright (C) Rylogic Ltd 2026
//*********************************************
#include "src/surface/gpu_world_contacts.h"
#include "src/compute/gpu_capacity.h"
#include "src/collision/shape_cache.h"
#include "src/compute/shader_code.h"
#include "src/utility/shader_recipes.h"
#include "src/utility/parallel.h"
#include "pr/physics/materials/material.h"

namespace pr::physics
{
	using namespace pr::compute;
	namespace
	{
		// Root constants shared with the sampled world-contact shader; modes select terrain or cylinder.
		struct Constants
		{
			uint32_t m_endpoint, m_max_contacts, m_pad;
			float m_height_upper;
			int m_sleeping_enabled, m_island_count;
			uint32_t m_mode, m_material;
			double m_centre_x, m_centre_y, m_radius;
			float m_wall_max_spacing;
			uint32_t m_chunk_blocks;
			float m_dt;
			uint32_t m_speculative_only;
			uint32_t m_instance_base;
			uint32_t m_instance_count;
			uint32_t m_batch_index;
		};
		static_assert(sizeof(Constants) == 88, "Constants must match the HLSL Params cbuffer");
		static_assert(sizeof(GpuWorldContacts::BlockBound) == 32, "BlockBound must match the HLSL WorldBlockBound stride");
		static_assert(sizeof(GpuWorldContacts::Candidate) == 36, "Candidate must match the HLSL WorldCandidate stride");
		static_assert(sizeof(GpuWorldContacts::Instance) == 36, "Instance must match the HLSL WorldInstance stride");

		// Number of 64-sample blocks in one sample chunk. The sample stage launches one group per chunk, so the work per group is bounded and the
		// same for every leaf, while a leaf that is asleep or away from the surface costs one eligibility test per chunk rather than per block.
		// The terrain culls each half of a block on its own and samples only the surviving halves, so its chunk is one block. Most boundary samples are far
		// from the wall and exit early, so large chunks launch fewer groups for the same result.
		constexpr uint32_t ChunkBlocks[2] = { 1, 64 };

		// Extra distance added to every side of a block bound. It covers the difference between this CPU emission of the sample positions and the
		// GPU's, which can round differently.
		constexpr double BlockSlackAbs = 1e-4;
		constexpr double BlockSlackRel = 1e-6;

		// Identify the sampling variant without creating another entry in the collision shape or vertex streams.
		uint64_t InstancePlanKey(GpuRigidBody const& body)
		{
			// Scale is fixed at spawn; the packed root index is stable until the shape cache changes layout.
			return (static_cast<uint64_t>(body.shape_id) << 32) | std::bit_cast<uint32_t>(body.shape_scale);
		}

		// Dispatch dimension limit, which bounds the chunks of one batch.
		constexpr uint32_t MaxGroups = 65535;

		// Upload a bounded stream; callers retain buffers until the recorded job completes.
		// Elements before 'first' are assumed to already be on the GPU from an earlier upload into the same resource, so only the tail is copied.
		// A reallocated resource holds nothing, so it receives the whole stream. Empty input reserves one addressable element without defining its contents.
		template <typename T> void UploadStream(Gpu& gpu, GpuJob& job, D3DPtr<ID3D12Resource>& resource, std::span<T const> data, char const* name, size_t first = 0)
		{
			if (data.size_bytes() > INT_MAX)
				throw std::runtime_error("World-contact stream exceeds addressable resource size");

			// Keep even an empty stream bindable, growing storage geometrically only when the existing allocation is too small,
			// because streams that grow one element at a time would otherwise reallocate every frame.
			auto const count = std::max(size_t{1}, data.size());
			auto const bytes = count * sizeof(T);
			if (!resource || resource->GetDesc().Width < bytes)
			{
				auto const capacity = resource ? s_cast<int>(resource->GetDesc().Width / sizeof(T)) : 0;
				auto const grown = std::min(GrowCapacity(s_cast<int>(count), capacity), INT_MAX / s_cast<int>(sizeof(T)));
				resource = gpu.CreateResource(ResDesc::Buf<T>(grown, {}), job, name);
				first = 0;
			}

			// Nothing beyond what the resource already holds needs copying.
			if (first >= count)
				return;

			// Stage the source bytes and make the recorded copy visible to subsequent shader reads.
			job.m_barriers.Transition(resource.get(), D3D12_RESOURCE_STATE_COPY_DEST);
			job.m_barriers.Commit();
			auto upload = job.m_upload.Alloc<T>(s_cast<int>(count - first));
			if (!data.empty())
				memcpy(upload.template ptr<T>(), data.data() + first, (data.size() - first) * sizeof(T));

			// Copy the reserved range; shaders must not read beyond the supplied element count.
			job.m_cmd_list.CopyBufferRegion(resource.get(), first * sizeof(T), upload);
			job.m_barriers.Transition(resource.get(), D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
			job.m_barriers.Commit();
		}

		// Compile one sampled world-contact kernel. The pipeline and precompilation share this so their cache keys match.
		std::vector<uint8_t> CompileWorldContactKernel(wchar_t const* entry_point, IShaderCache* shader_cache)
		{
			// The optional cache skips DXC when the source is unchanged.
			auto resolver = shader_cache::ResourceSourceResolver{};
			return ShaderCompiler().Source("src/surface/gpu_world_contacts.hlsl", resolver).Cache(shader_cache).EntryPoint(entry_point).ShaderModel(L"cs_6_0").HlslVersion(EHlslVersion::Hlsl2021).Arg(L"-Gis").Optimise(true).Compile();
		}

		// Build the cull-unit bounds of a resolved primitive lattice. Independent lattices can be bounded concurrently.
		GpuWorldContacts::CachedPlan BuildCachedPlan(surface::Plan plan)
		{
			// Bound the shape-local positions of each run of 'CullSamples' sample ordinals, which is the unit the GPU culls as one. The positions come
			// from the same emitter the shader uses, so the bound holds for the GPU samples up to rounding, which the slack covers.
			constexpr auto CullSamples = GpuWorldContacts::CullSamples;
			auto blocks = std::vector<GpuWorldContacts::BlockBound>((plan.m_count + CullSamples - 1) / CullSamples);
			auto lower = v4{}, upper = v4{};
			auto ordinal = uint32_t{0};
			for (auto const& patch : plan.m_patches)
			{
				// Patch-local indices run from zero up to the patch's share of the plan's ordinals.
				auto const first = ordinal;
				for (; ordinal != patch.m_sample_end; ++ordinal)
				{
					// Start a new bound at each unit boundary, and close it at the last ordinal of the unit or the plan.
					auto const sample = surface::EmitSurfaceSample(patch, ordinal - first);
					auto const position = v4{sample.m_pos_local.x, sample.m_pos_local.y, sample.m_pos_local.z, 0};
					lower = ordinal % CullSamples == 0 ? position : Min(lower, position);
					upper = ordinal % CullSamples == 0 ? position : Max(upper, position);
					if (ordinal % CullSamples != CullSamples - 1 && ordinal + 1 != plan.m_count)
						continue;

					// Widen the bound by the slack, scaled by the magnitude of the coordinates involved.
					auto const centre = (lower + upper) * 0.5f;
					auto const half = (upper - lower) * 0.5f;
					auto const slack_abs = static_cast<float>(BlockSlackAbs);
					auto const slack = static_cast<float>(BlockSlackRel) * (Abs(centre) + half) + v4{slack_abs, slack_abs, slack_abs, 0};
					auto& block = blocks[ordinal / CullSamples];
					block = GpuWorldContacts::BlockBound{{centre.x, centre.y, centre.z, 0}, {half.x + slack.x, half.y + slack.y, half.z + slack.z, 0}};
				}
			}
			return GpuWorldContacts::CachedPlan{.m_plan = std::move(plan), .m_blocks = std::move(blocks), .m_generation = 0};
		}

		// Call 'fn' for every leaf of 'shape' in packed shape-cache order, descending through compound arrays. Empty leaves pass null because they
		// occupy a packed slot without being sampled.
		template <typename Fn> void ForEachLeaf(Shape const& shape, Fn&& fn)
		{
			// Arrays contribute their children's leaves rather than a slot of their own.
			switch (shape.m_type)
			{
				case collision::EShape::Array:
				{
					auto const& array = shape_cast<collision::ShapeArray>(shape);
					for (auto child = array.begin(); child != array.end(); child = collision::next(child))
						ForEachLeaf(*child, fn);

					return;
				}
				case collision::EShape::NoShape:
				{
					fn(static_cast<Shape const*>(nullptr));
					return;
				}
				default:
				{
					fn(&shape);
					return;
				}
			}
		}
	}

	// Compile the source-independent kernels once for every set of world sources.
	GpuWorldContactPipeline::GpuWorldContactPipeline(Gpu& gpu, IShaderCache* shader_cache)
		: m_cull()
		, m_samples()
		, m_survivors()
		, m_step()
		, m_dispatch()
		, m_indirect()
	{
		// The pipeline includes the canonical terrain evaluator and requires double arithmetic and 64-bit integer shader operations.
		auto options = D3D12_FEATURE_DATA_D3D12_OPTIONS{};
		auto options1 = D3D12_FEATURE_DATA_D3D12_OPTIONS1{};
		Check(gpu->CheckFeatureSupport(D3D12_FEATURE_D3D12_OPTIONS, &options, sizeof(options)));
		Check(gpu->CheckFeatureSupport(D3D12_FEATURE_D3D12_OPTIONS1, &options1, sizeof(options1)));
		if (!options.DoublePrecisionFloatShaderOps || !options1.Int64ShaderOps)
			throw std::runtime_error("Sampled world collision requires FP64 and Int64ShaderOps");

		// Compile the cull, sample and selection stages, which share one root layout, and the shared dispatch update against its own layout.
		m_step.m_sig = RootSig(ERootSigFlags::ComputeOnly).U32<Constants>(ECBufReg::b0)
			.SRV(ESRVReg::t0).SRV(ESRVReg::t1).SRV(ESRVReg::t2).SRV(ESRVReg::t3).SRV(ESRVReg::t4).SRV(ESRVReg::t5).SRV(ESRVReg::t6).SRV(ESRVReg::t7).SRV(ESRVReg::t8).SRV(ESRVReg::t9).SRV(ESRVReg::t10).SRV(ESRVReg::t11)
			.UAV(EUAVReg::u0).UAV(EUAVReg::u1).UAV(EUAVReg::u2).UAV(EUAVReg::u3).UAV(EUAVReg::u4).UAV(EUAVReg::u5).UAV(EUAVReg::u6).UAV(EUAVReg::u7).Create(gpu, "WorldContacts:Signature");
		m_step.m_pso = ComputePSO(m_step.m_sig.get(), CompileWorldContactKernel(L"CSWorldContacts", shader_cache)).Cache(shader_cache).Create(gpu, "WorldContacts:Contacts");
		m_samples.m_sig = m_step.m_sig;
		m_samples.m_pso = ComputePSO(m_samples.m_sig.get(), CompileWorldContactKernel(L"CSWorldSamples", shader_cache)).Cache(shader_cache).Create(gpu, "WorldContacts:Samples");
		m_cull.m_sig = m_step.m_sig;
		m_cull.m_pso = ComputePSO(m_cull.m_sig.get(), CompileWorldContactKernel(L"CSWorldCull", shader_cache)).Cache(shader_cache).Create(gpu, "WorldContacts:Cull");
		m_survivors.m_sig = m_step.m_sig;
		m_survivors.m_pso = ComputePSO(m_survivors.m_sig.get(), CompileWorldContactKernel(L"CSWorldSurvivors", shader_cache)).Cache(shader_cache).Create(gpu, "WorldContacts:Survivors");
		m_dispatch.m_sig = RootSig(ERootSigFlags::ComputeOnly).U32<Constants>(ECBufReg::b0).UAV(EUAVReg::u0).UAV(EUAVReg::u2).Create(gpu, "WorldContacts:DispatchSignature");
		m_dispatch.m_pso = ComputePSO(m_dispatch.m_sig.get(), shader_code::calc_resolve_dispatch).Cache(shader_cache).Create(gpu, "WorldContacts:Dispatch");

		// The terrain samples only the cull units that survive culling, so its sample stage is launched with a group count written by the GPU.
		auto arg = D3D12_INDIRECT_ARGUMENT_DESC{
			.Type = D3D12_INDIRECT_ARGUMENT_TYPE_DISPATCH,
		};
		auto desc = D3D12_COMMAND_SIGNATURE_DESC{
			.ByteStride = sizeof(D3D12_DISPATCH_ARGUMENTS),
			.NumArgumentDescs = 1,
			.pArgumentDescs = &arg,
		};
		Check(gpu->CreateCommandSignature(&desc, nullptr, __uuidof(ID3D12CommandSignature), (void**)m_indirect.address_of()));
	}

	// Add recipes for the runtime-compiled sampled world-contact kernels.
	void AppendWorldContactShaderRecipes(std::vector<ShaderRecipe>& recipes)
	{
		// The dispatch kernel is compiled at build time, so only the cull, sample and selection stages need recipes.
		for (auto entry_point : { L"CSWorldContacts", L"CSWorldSamples", L"CSWorldCull", L"CSWorldSurvivors" })
		{
			recipes.push_back({
				.m_name = std::format("WorldContacts.{}", Narrow(std::wstring_view(entry_point))),
				.m_compile = [entry_point](IShaderCache* cache) { return CompileWorldContactKernel(entry_point, cache); },
			});
		}
	}

	// Own validated world sources that use a shared sampled contact pipeline.
	GpuWorldContacts::GpuWorldContacts(Gpu& gpu, GpuWorldContactPipeline& pipeline, std::optional<terrain::landscape::BaselineSurface> surface, surface::SamplePolicy const& terrain, std::optional<CylindricalBoundaryConfig> boundary)
		: m_gpu(gpu), m_pipeline(pipeline), m_surface(std::move(surface)), m_boundary(boundary), m_terrain_policy(terrain)
		, m_primary_policy(m_surface || !boundary ? terrain : boundary->Policy()), m_height_upper(), m_endpoint()
	{
		terrain.Validate();
		if (m_boundary)
			m_boundary->Validate();
		if (m_surface && (m_surface->Config().m_material_id < 0 || m_surface->Config().m_material_id >= Material::MaxMaterialId))
			throw std::runtime_error("Terrain material ID is outside the engine material table");

		// Terrain samples use the single-precision evaluator around the world origin over the whole supported domain. Sample positions are
		// single-precision world coordinates, so 'local' is exactly the sample position and the evaluator adds only single-precision lattice rounding.
		// Preparing it here reports an unsupported range at construction rather than during a step. A cylinder-only source never evaluates terrain.
		m_local_recipe_host = m_surface ? m_surface->LocalRecipe({0, 0}, m_surface->Config().m_supported_coordinate_abs_m) : terrain::landscape::shared::BaselineLocalRecipe{};

		// Decals use the same world-origin frame as the local recipe. The blob is a whole number of 32-bit words; see BaselineSurface::LocalDecals.
		auto const decals = m_surface ? m_surface->LocalDecals({0, 0}) : terrain::landscape::BaselineSurface{}.LocalDecals({0, 0});
		m_local_decals_host.resize(decals.size() / sizeof(uint32_t));
		memcpy(m_local_decals_host.data(), decals.data(), decals.size());

		// Terrain exclusion volumes use the same frame. A surface without exclusions gives a header-only blob that the shader rejects at once.
		auto const exclusions = m_surface ? m_surface->LocalExclusions({0, 0}) : terrain::landscape::BaselineSurface{}.LocalExclusions({0, 0});
		m_local_exclusions_host.resize(exclusions.size() / sizeof(uint32_t));
		memcpy(m_local_exclusions_host.data(), exclusions.data(), exclusions.size());

		// The shapeless world endpoint participates in solving but not in physical shape sampling.
		m_endpoint.SetMassProperties(Inertia::Infinite());

		// Every corner gradient component is in [-1,2], and interpolation is convex. Eight bounds one noise octave.
		auto const recipe = m_surface ? m_surface->Recipe() : terrain::landscape::BaselineSurface{}.Recipe();

		// Bound one field independently of position by summing absolute octave amplitudes.
		auto bound = [&](int index)
		{
			auto const& band = recipe.m_fields[index];
			auto amplitude = std::abs(band.m_amplitude);
			auto sum = 0.0;
			for (int i = 0; i != band.m_octave_count; ++i)
			{
				sum += amplitude;
				amplitude *= std::abs(band.m_persistence);
			}
			return 8 * sum;
		};

		// Include every terrain-family offset and a margin for the normalized blend and rounding.
		auto const local_bound = bound(0) + std::abs(recipe.m_uplift_height_m) + std::abs(recipe.m_mountain_base_height_m) + 35 + std::max({bound(3), bound(4), bound(5)});
		auto const upper = recipe.m_sea_level_bias_m + 2 * local_bound + 1;
		if (!std::isfinite(upper) || std::abs(upper) > std::numeric_limits<float>::max() / 2)
			throw std::runtime_error("Terrain height bound is not representable by the physics engine");

		// Round the rejection height outward so float conversion cannot lower the bound.
		m_height_upper = std::nextafter(static_cast<float>(upper), std::numeric_limits<float>::infinity());
	}

	// Invalidate shape-indexed plans after their submitted work has retired.
	void GpuWorldContacts::Reset()
	{
		m_layout = 0;
		m_shape_count = 0;
	}

	// Return the ID of the plan-relevant content of one primitive, interning it on first use.
	uint64_t GpuWorldContacts::GeometryKey(Shape const& shape)
	{
		// Only the type and the data after the shape header affect the primitive lattice. Identical immutable geometry shares an ID across repacks.
		auto const data_size = static_cast<size_t>(shape.m_size) - sizeof(Shape);
		auto content = std::string(sizeof(shape.m_type) + data_size, '\0');
		memcpy(content.data(), &shape.m_type, sizeof(shape.m_type));
		memcpy(content.data() + sizeof(shape.m_type), reinterpret_cast<std::byte const*>(&shape) + sizeof(Shape), data_size);
		auto [entry, added] = m_geometry_keys.try_emplace(std::move(content), GeometryId{m_next_geometry_id, m_plan_generation});
		if (added)
			++m_next_geometry_id;

		entry->second.m_generation = m_plan_generation;
		return entry->second.m_id;
	}

	// Identify the density of one primitive without copying its topology into every sampling variant's key.
	std::string GpuWorldContacts::PlanKey(uint64_t geometry_id, surface::Plan const& plan)
	{
		// For fixed geometry, the effective grid (including the number of strips on triangular faces) determines the patches, weights and bounds.
		// Distinct continuous scales that quantise to the same grid therefore share one resident stream.
		auto key = std::string(reinterpret_cast<char const*>(&geometry_id), sizeof(geometry_id));
		for (auto const& patch : plan.m_patches)
		{
			// Include both directions; equal population alone need not mean equal sample positions.
			key.append(reinterpret_cast<char const*>(&patch.m_nu), sizeof(patch.m_nu));
			key.append(reinterpret_cast<char const*>(&patch.m_nv), sizeof(patch.m_nv));
		}
		return key;
	}

	// Identify one plan request by its geometry and the exact bits of its sampling request.
	std::string GpuWorldContacts::RequestKey(uint64_t geometry_id, surface::SampleRequest const& request)
	{
		// The request is four floats with no padding, so its bytes identify it exactly.
		static_assert(sizeof(surface::SampleRequest) == 4 * sizeof(float));
		auto key = std::string(sizeof(geometry_id) + sizeof(request), '\0');
		memcpy(key.data(), &geometry_id, sizeof(geometry_id));
		memcpy(key.data() + sizeof(geometry_id), &request, sizeof(request));
		return key;
	}

	// Return the plan for a primitive leaf, sharing it between every leaf with identical plan-relevant content.
	GpuWorldContacts::CachedPlan& GpuWorldContacts::PlanFor(Shape const& shape, surface::SampleRequest const& request)
	{
		// A known request resolves to its plan without rebuilding the plan to find its key. BuildPlan is deterministic, so the memo cannot go stale.
		auto const geometry_id = GeometryKey(shape);
		auto request_key = RequestKey(geometry_id, request);
		auto memo = m_request_keys.find(request_key);
		if (memo != m_request_keys.end())
		{
			// The memo and the cache are evicted together, so a memoised key always has its plan.
			auto it = m_plan_cache.find(memo->second.m_plan_key);
			assert(it != m_plan_cache.end() && "A memoised plan key must have a cached plan");
			memo->second.m_generation = m_plan_generation;
			it->second.m_generation = m_plan_generation;
			return it->second;
		}

		// Build missing plans once, inserting only after a successful build, and mark every lookup as used by the current replan generation.
		auto plan = surface::BuildPlan(shape, request);
		auto key = PlanKey(geometry_id, plan);
		auto it = m_plan_cache.find(key);
		if (it == m_plan_cache.end())
			it = m_plan_cache.emplace(key, BuildCachedPlan(std::move(plan))).first;

		m_request_keys.emplace(std::move(request_key), RequestPlan{std::move(key), m_plan_generation});
		it->second.m_generation = m_plan_generation;
		return it->second;
	}

	// Build, in parallel, the missing plans of every shape that Upload will plan for 'bodies'.
	void GpuWorldContacts::PrebuildPlans(std::span<GpuRigidBody const> bodies, uint32_t world_layer, uint32_t world_mask)
	{
		// One distinct request that has no memoised plan.
		struct Missing
		{
			Shape const* m_leaf;
			surface::SampleRequest m_request;
			uint64_t m_geometry_id;
			std::string m_request_key;
		};

		// Queue each distinct unknown request of a shape's leaves.
		auto missing = std::vector<Missing>{};
		auto queued = std::unordered_set<std::string>{};
		auto queue = [&](Shape const& source, surface::SampleRequest const& request)
		{
			// Empty leaves have no plan, and memoised or already queued requests need no build.
			ForEachLeaf(source, [&](Shape const* leaf)
			{
				// Only new requests are queued.
				if (leaf == nullptr)
					return;

				auto const geometry_id = GeometryKey(*leaf);
				auto request_key = RequestKey(geometry_id, request);
				if (m_request_keys.contains(request_key) || !queued.insert(request_key).second)
					return;

				missing.push_back(Missing{leaf, request, geometry_id, std::move(request_key)});
			});
		};

		// Select the same bodies and requests as the planning step of Upload, so every prebuilt plan is one that Upload looks up.
		auto queued_shapes = std::unordered_set<uint64_t>{};
		for (auto const& body : bodies)
		{
			// Only dynamic, world-colliding shapes that are not planned yet get plans.
			if (body.os_com_and_invmass.w == 0 || body.shape_id < 0)
				continue;
			if (!CollisionFilterPasses(body.collision_layer, body.collision_mask, world_layer, world_mask))
				continue;
			auto const variant = InstancePlanKey(body);
			if (m_planned.contains(variant))
				continue;

			// Bodies sharing an unplanned shape need only one leaf traversal and set of geometry keys.
			if (!queued_shapes.insert(variant).second)
				continue;

			auto const& source = *m_sources[body.shape_id];
			auto const extent = surface::BodyExtent(source);
			queue(source, m_primary_policy.Request(extent, body.shape_scale));
			if (m_boundary && m_primary_policy != m_boundary->Policy())
				queue(source, m_boundary->Policy().Request(extent, body.shape_scale));
		}

		// Resolve requests before bounding samples: distinct requests can produce an already cached lattice or the same new lattice.
		auto plans = ParallelMap(std::span<Missing const>(missing), [](Missing const& item)
		{
			// Resolving a lattice depends only on the leaf and its request.
			return surface::BuildPlan(*item.m_leaf, item.m_request);
		});
		auto keys = std::vector<std::string>{};
		auto lattices = std::vector<size_t>{};
		auto queued_plans = std::unordered_set<std::string>{};
		for (size_t i = 0; i != missing.size(); ++i)
		{
			// Only the first request for a missing lattice needs its sample bounds built.
			keys.push_back(PlanKey(missing[i].m_geometry_id, plans[i]));
			if (!m_plan_cache.contains(keys.back()) && queued_plans.insert(keys.back()).second)
				lattices.push_back(i);
		}
		auto cached = ParallelMap(std::span<size_t const>(lattices), [&](size_t i)
		{
			// Each worker owns a different lattice; the caches remain on this thread.
			return BuildCachedPlan(std::move(plans[i]));
		});
		for (size_t i = 0; i != lattices.size(); ++i)
			m_plan_cache.emplace(keys[lattices[i]], std::move(cached[i]));

		// Publish request memos only after every required lattice has been cached successfully.
		for (size_t i = 0; i != missing.size(); ++i)
		{
			// Equivalent requests share the same cached plan.
			m_request_keys.emplace(std::move(missing[i].m_request_key), RequestPlan{std::move(keys[i]), m_plan_generation});
		}
	}

	// Prepare cached primitive plans, this frame's instances, and timing capacity for the requested substeps.
	void GpuWorldContacts::Upload(GpuJob& job, ShapeCache const& shapes, std::span<GpuRigidBody const> bodies, int substeps, uint32_t world_layer, uint32_t world_mask)
	{
		// Query each substep separately so intervening solver/other physics commands do not inflate terrain GPU time.
		if (substeps < 1 || uint64_t(substeps) * 2 * sizeof(uint64_t) > INT_MAX)
			throw std::runtime_error("World-contact timestamp substep range is not representable");

		// Grow timestamp storage before recording any of the frame's world-contact work. The extra pair times the frame's drift-clamp refresh.
		auto const query_count = m_surface ? 2u * s_cast<uint32_t>(substeps + 1) : 0u;
		if (m_query_capacity < query_count)
		{
			auto desc = D3D12_QUERY_HEAP_DESC{.Type = D3D12_QUERY_HEAP_TYPE_TIMESTAMP, .Count = query_count};
			auto queries = D3DPtr<ID3D12QueryHeap>{};
			Check(m_gpu->CreateQueryHeap(&desc, __uuidof(ID3D12QueryHeap), (void**)queries.address_of()));
			auto buffer = ResDesc::Buf<uint64_t>(query_count, {});
			buffer.HeapProps = HeapProps(D3D12_HEAP_TYPE_READBACK);
			buffer.DefaultState = D3D12_RESOURCE_STATE_COPY_DEST;
			m_query_readback = m_gpu.CreateResource(buffer, job, "WorldContacts:Timestamps");
			Check(job.m_queue->GetTimestampFrequency(&m_frequency));
			m_queries = std::move(queries);
			m_query_capacity = query_count;
		}
		m_query_count = 0;

		// A repack changes the shape identifiers in the plan keys. Appending a new shape leaves all existing ranges valid.
		auto const shape_count = shapes.m_shapes.size();
		auto const separate_boundary = m_surface && m_boundary && m_primary_policy != m_boundary->Policy();
		// Only existing variants can retire. Mark those directly instead of building a second set of all live keys.
		auto missing_variant = false;
		for (auto& entry : m_planned)
			entry.second.m_live = false;

		// Preserve awake input order at the front. The sleeping suffix is sorted below, so it can grow backwards.
		m_body_order.resize(bodies.size());
		auto awake_count = size_t{};
		auto first_sleeper = bodies.size();
		for (size_t i = 0; i != bodies.size(); ++i)
		{
			// Include filtered bodies too: each must receive a clamp range, even if it is empty.
			auto const& body = bodies[i];
			auto const sleeping = (body.state_flags & ERigidBodyStateFlags_Sleeping) != 0;
			m_body_order[sleeping ? --first_sleeper : awake_count++] = s_cast<uint32_t>(i);

			// Retired sizes do not own collision geometry, so shape retirement alone cannot retire their sampling ranges.
			if (body.os_com_and_invmass.w != 0 && body.shape_id >= 0 && CollisionFilterPasses(body.collision_layer, body.collision_mask, world_layer, world_mask))
			{
				// Newly encountered variants are planned below, after deciding whether to compact.
				auto iter = m_planned.find(InstancePlanKey(body));
				if (iter != m_planned.end())
					iter->second.m_live = true;
				else
					missing_variant = true;
			}
		}

		// Retired variants leave orphaned patch and range data in the append-only streams, which is harmless because no instance references it.
		// Compacting on every retirement would replan every live variant whenever any body stops being dynamic, so the streams are repacked only
		// when shape identities move or the orphans are at least as many as the live variants. Compaction work is therefore amortised over the
		// retirements.
		m_retired_variants += std::erase_if(m_planned, [](auto const& variant)
		{
			// Leave orphaned ranges for amortised compaction.
			return !variant.second.m_live;
		});
		auto const full_replan = shapes.m_layout != m_layout || (m_retired_variants != 0 && m_retired_variants >= m_planned.size());
		auto upload_plans = full_replan;
		if (full_replan)
		{
			// Plans outlive packed indices, so a new generation only marks which cached plans the current bodies still use.
			++m_plan_generation;

			// Repack live sampling variants when shape identities move or too many planned sizes have retired.
			m_patches.clear();
			m_uploaded_patch_count = 0;
			m_block_bounds.clear();
			m_uploaded_block_count = 0;
			m_ranges.clear();
			m_sources.assign(shape_count, nullptr);
			m_planned.clear();
			m_retired_variants = 0;
			for (auto const& [shape, entry] : shapes.m_entries)
				m_sources[entry.gpu_index] = shape;

			// Preserve packed-index correspondence until the next layout change.
			m_layout = shapes.m_layout;
			m_shape_count = shape_count;
		}
		else if (shape_count != m_shape_count)
		{
			// Within one layout the cache only appends, so existing slots, ranges and patches stay valid and only the new slots need sources.
			assert(shape_count > m_shape_count && "A shape cache layout never shrinks");
			m_sources.resize(shape_count, nullptr);
			for (auto const& [shape, entry] : shapes.m_entries)
			{
				if (s_cast<size_t>(entry.gpu_index) >= m_shape_count)
					m_sources[entry.gpu_index] = shape;
			}
			m_shape_count = shape_count;
		}

		// Append primitive plans in packed leaf order. Empty leaves keep their packed slot without a plan.
		auto append = [&](Shape const& source, surface::SampleRequest const& request)
		{
			// Instance leaf order matches the packed collision leaves but their sampling ranges can differ between scales.
			auto const first = s_cast<uint32_t>(m_ranges.size());
			ForEachLeaf(source, [&](Shape const* leaf)
			{
				// Append each physical leaf in the same order as the packed shape cache.
				if (m_ranges.size() >= INT_MAX / sizeof(Range))
					throw std::runtime_error("World-contact plan ranges exceed addressable resource size");
				if (leaf == nullptr)
				{
					m_ranges.emplace_back();
					return;
				}
				auto& cached = PlanFor(*leaf, request);
				if (cached.m_resident_generation == m_plan_generation)
				{
					// A different physical size or leaf can select exactly the same grid.
					m_ranges.push_back(cached.m_range);
					return;
				}
				auto const& plan = cached.m_plan;
				if ((m_patches.size() + plan.m_patches.size()) * sizeof(surface::SurfacePatch) > INT_MAX || (m_block_bounds.size() + cached.m_blocks.size()) * sizeof(BlockBound) > INT_MAX)
					throw std::runtime_error("World-contact patch stream exceeds addressable resource size");

				// Publish the range only after its additional patch and block storage has passed the resource bound.
				cached.m_range = Range{s_cast<uint32_t>(m_patches.size()), s_cast<uint32_t>(plan.m_patches.size()), plan.m_count, s_cast<uint32_t>(m_block_bounds.size())};
				cached.m_resident_generation = m_plan_generation;
				m_ranges.push_back(cached.m_range);
				m_patches.insert(m_patches.end(), plan.m_patches.begin(), plan.m_patches.end());
				m_block_bounds.insert(m_block_bounds.end(), cached.m_blocks.begin(), cached.m_blocks.end());
			});
			return first;
		};

		// The immutable recipe needs only one upload for this terrain source.
		if (!m_recipe)
		{
			auto const recipe = m_surface ? m_surface->Recipe() : terrain::landscape::BaselineSurface{}.Recipe();
			UploadStream(m_gpu, job, m_recipe, std::span(&recipe, 1), "WorldContacts:Recipe");
			UploadStream(m_gpu, job, m_local_recipe, std::span<terrain::landscape::shared::BaselineLocalRecipe const>(&m_local_recipe_host, 1), "WorldContacts:LocalRecipe");
			UploadStream(m_gpu, job, m_local_decals, std::span<uint32_t const>(m_local_decals_host), "WorldContacts:LocalDecals");
			UploadStream(m_gpu, job, m_local_exclusions, std::span<uint32_t const>(m_local_exclusions_host), "WorldContacts:LocalExclusions");
		}

		// Build this frame's missing plans in parallel, so the serial planning below only looks them up.
		if (full_replan || missing_variant)
			PrebuildPlans(bodies, world_layer, world_mask);

		// Emit awake bodies first and sleepers last, grouped by island. Every stage skips the leaves of an undisturbed sleeper, so batches that hold
		// only sleepers do almost no work, while the awake leaves are packed into as few batches as possible. A disturbed island touches few batches.
		std::sort(m_body_order.begin() + first_sleeper, m_body_order.end(), [&](uint32_t lhs, uint32_t rhs)
		{
			// Sleepers without an island never take part, so they go last. Break ties by original index to preserve input order within islands.
			auto const l = static_cast<uint32_t>(bodies[lhs].sleep.island_id);
			auto const r = static_cast<uint32_t>(bodies[rhs].sleep.island_id);
			return l != r ? l < r : lhs < rhs;
		});

		// Skip infinite-mass bodies and bodies whose collision filter rejects the world. Generate missing plans only when a shape first becomes dynamic.
		m_instances.clear();
		m_clamp_ranges.assign(bodies.size(), GpuDriftClampRange{});
		m_batches[0].clear();
		m_batches[1].clear();
		uint32_t batch_candidates[2] = {0, 0};
		bool const mode_active[2] = {m_surface.has_value(), m_boundary.has_value()};
		bool split_batch[2] = {false, false};
		auto candidate_count = uint32_t{64};
		auto max_samples = uint32_t{0};
		for (size_t order = 0; order != m_body_order.size(); ++order)
		{
			// The first sleeper starts new batches, so no batch mixes awake leaves with sleeping ones.
			auto const i = m_body_order[order];
			auto const& body = bodies[i];
			if (order == first_sleeper)
				split_batch[0] = split_batch[1] = true;

			m_clamp_ranges[i].first = s_cast<uint32_t>(m_instances.size());
			if (body.os_com_and_invmass.w == 0 || body.shape_id < 0)
				continue;
			if (!CollisionFilterPasses(body.collision_layer, body.collision_mask, world_layer, world_mask))
				continue;

			// Compound leaves retain their packed indices and child identities in the per-frame stream.
			auto const& root = shapes.m_shapes[body.shape_id];
			auto const count = root.child_count != 0 ? root.child_count : 1;
			auto const begin = root.child_count != 0 ? root.child_offset : body.shape_id;
			auto const variant = InstancePlanKey(body);
			auto plan = m_planned.find(variant);
			if (plan == m_planned.end())
			{
				// Every leaf of the body uses requests from the size of the whole body, so a large compound gets coarser plans.
				auto const& source = *m_sources[body.shape_id];
				auto const extent = surface::BodyExtent(source);
				auto const first = append(source, m_primary_policy.Request(extent, body.shape_scale));
				auto const wall = separate_boundary ? append(source, m_boundary->Policy().Request(extent, body.shape_scale)) : first;
				plan = m_planned.emplace(variant, PlannedVariant{.m_first = {first, wall}}).first;
				upload_plans = true;
			}
			for (int child = 0; child != count; ++child)
			{
				if (m_ranges[plan->second.m_first[0] + child].m_sample_count != 0)
				{
					if (m_instances.size() == 65535)
						throw std::runtime_error("World contacts exceed 65535 convex instance groups");

					// One selection group per sampled leaf in X, within the API's dimension limit.
					// Each mode gives the leaf consecutive candidate slots for its own plan, rounded up to whole 64-sample blocks so each block has
					// its own valid-mask words, and consecutive sample chunks. Slots and chunks are claimed only within the mode's current batch, and a
					// leaf that would overflow the budget or the chunk limit starts a new batch that reuses the same storage after the previous batch
					// is dispatched. Storage therefore stays bounded however many large leaves are awake, and a mode with small plans is not split
					// into the batches of a mode with large ones.
					auto instance = Instance{i, s_cast<uint32_t>(begin + child), s_cast<uint32_t>(child), {0, 0}, {0, 0}, {plan->second.m_first[0] + child, plan->second.m_first[1] + child}};
					for (int mode = 0; mode != 2; ++mode)
					{
						// A mode without its surface is never dispatched, so its batches and dispatch limits do not apply.
						if (!mode_active[mode])
							continue;

						auto const samples = m_ranges[instance.m_plan[mode]].m_sample_count;
						auto const leaf_candidates = (samples + 63) & ~63u;
						auto const chunk_samples = ChunkBlocks[mode] * 64;
						auto const leaf_chunks = (samples + chunk_samples - 1) / chunk_samples;

						// Culled terrain launches two survivor groups per chunk. Exhaustive sampling and the boundary launch one group per chunk.
						// A terrain leaf too large for one survivor dispatch is sampled exhaustively, so culling never lowers the per-leaf limit.
						if (leaf_chunks > MaxGroups)
							throw std::runtime_error("A world-contact leaf has more sample chunks than one dispatch can launch");

						auto const culled = mode == 0 && m_cull_terrain && leaf_chunks <= MaxGroups / 2;
						auto const max_chunks = culled ? MaxGroups / 2 : MaxGroups;

						// Start a new batch when the leaf does not fit the current one, needs the other sampling path, or is the first sleeper.
						auto& batches = m_batches[mode];
						if (batches.empty() || split_batch[mode] || batches.back().m_culled != culled || uint64_t(batch_candidates[mode]) + leaf_candidates > m_candidate_budget || batches.back().m_chunks + leaf_chunks > max_chunks)
						{
							batches.push_back(Batch{s_cast<uint32_t>(m_instances.size()), 0, 0, culled});
							batch_candidates[mode] = 0;
							split_batch[mode] = false;
						}

						// Claim this mode's slots and chunks and widen its batch to include the leaf.
						auto& batch = batches.back();
						instance.m_candidate_offset[mode] = batch_candidates[mode];
						instance.m_chunk_first[mode] = batch.m_chunks;
						batch.m_count = s_cast<uint32_t>(m_instances.size()) + 1 - batch.m_first;
						batch.m_chunks += leaf_chunks;
						batch_candidates[mode] += leaf_candidates;
						candidate_count = std::max(candidate_count, batch_candidates[mode]);
						max_samples = std::max(max_samples, samples);
					}
					m_instances.push_back(instance);
				}
			}
			m_clamp_ranges[i].count = s_cast<uint32_t>(m_instances.size()) - m_clamp_ranges[i].first;
		}

		// Every current dynamic shape has now been planned, so cached plans that no current body uses belong to retired geometry.
		if (full_replan)
		{
			// Forget plans, memoised requests and interned content for retired geometry; none holds a pointer into caller-owned memory.
			std::erase_if(m_plan_cache, [this](auto const& entry) { return entry.second.m_generation != m_plan_generation; });
			std::erase_if(m_request_keys, [this](auto const& entry) { return entry.second.m_generation != m_plan_generation; });
			std::erase_if(m_geometry_keys, [this](auto const& entry) { return entry.second.m_generation != m_plan_generation; });
		}

		// Each dispatch's 64-sample blocks must fit within the API's Y-dimension limit. A single leaf within that limit also fits
		// addressable candidate storage, so the largest batch, which exceeds the budget only when it holds one such leaf, always fits too.
		if ((uint64_t(max_samples) + 63) / 64 > 65535)
			throw std::runtime_error("World-contact sample blocks exceed the dispatch Y-dimension limit");

		// Reserve the candidate slots of the largest batch; every batch reuses them in turn.
		if (!m_candidates || m_candidates->GetDesc().Width < uint64_t(candidate_count) * sizeof(Candidate))
		{
			// Grow geometrically, within the addressable limit, so that slowly increasing instance counts rarely reallocate.
			auto const capacity = m_candidates ? s_cast<int>(m_candidates->GetDesc().Width / sizeof(Candidate)) : 0;
			auto const grown = std::min(GrowCapacity(s_cast<int>(candidate_count), capacity), INT_MAX / s_cast<int>(sizeof(Candidate)));
			m_candidates = m_gpu.CreateResource(ResDesc::Buf<Candidate>(grown, {}).usage(EUsage::UnorderedAccess), job, "WorldContacts:Candidates");
			job.m_barriers.Transition(m_candidates.get(), D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
			job.m_barriers.Commit();
		}

		// Reserve two valid-mask words for every 64 candidate slots. 'candidate_count' is a multiple of 64.
		auto const mask_count = candidate_count / 32;
		if (!m_candidate_masks || m_candidate_masks->GetDesc().Width < uint64_t(mask_count) * sizeof(uint32_t))
		{
			auto const capacity = m_candidate_masks ? s_cast<int>(m_candidate_masks->GetDesc().Width / sizeof(uint32_t)) : 0;
			m_candidate_masks = m_gpu.CreateResource(ResDesc::Buf<uint32_t>(GrowCapacity(s_cast<int>(mask_count), capacity), {}).usage(EUsage::UnorderedAccess), job, "WorldContacts:CandidateMasks");
			job.m_barriers.Transition(m_candidate_masks.get(), D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
			job.m_barriers.Commit();
		}

		// Refresh plan streams only when packed indices or prepared plans have changed. Plans are only ever appended to the patch stream between full
		// replans, so only its new tail needs copying. The range table is small and newly planned slots can be anywhere in it, so it is copied whole.
		if (upload_plans)
		{
			UploadStream(m_gpu, job, m_plans, std::span<Range const>(m_ranges), "WorldContacts:Plans");
			UploadStream(m_gpu, job, m_patch_buffer, std::span<surface::SurfacePatch const>(m_patches), "WorldContacts:Patches", m_uploaded_patch_count);
			UploadStream(m_gpu, job, m_block_buffer, std::span<BlockBound const>(m_block_bounds), "WorldContacts:BlockBounds", m_uploaded_block_count);
			m_uploaded_patch_count = m_patches.size();
			m_uploaded_block_count = m_block_bounds.size();
		}

		// Upload the current instance list and reserve a status word shared by all internal substeps.
		UploadStream(m_gpu, job, m_instance_buffer, std::span<Instance const>(m_instances), "WorldContacts:Instances");
		UploadStream(m_gpu, job, m_clamp_range_buffer, std::span<GpuDriftClampRange const>(m_clamp_ranges), "WorldContacts:DriftClampRanges");
		if (!m_status)
			m_status = m_gpu.CreateResource(ResDesc::Buf<uint32_t>(StatusWordCount, {}).usage(EUsage::UnorderedAccess), job, "WorldContacts:Status");

		// Reserve drift-clamp slots for every instance. Their contents are undefined until the frame's first world-contact dispatch replaces them.
		auto const clamp_count = std::max<size_t>(1, m_instances.size() * DriftClampSlotsPerInstance);
		if (!m_clamps || m_clamps->GetDesc().Width < clamp_count * sizeof(GpuDriftClampPlane))
		{
			auto const capacity = m_clamps ? s_cast<int>(m_clamps->GetDesc().Width / sizeof(GpuDriftClampPlane)) : 0;
			m_clamps = m_gpu.CreateResource(ResDesc::Buf<GpuDriftClampPlane>(GrowCapacity(s_cast<int>(clamp_count), capacity), {}).usage(EUsage::UnorderedAccess), job, "WorldContacts:DriftClamps");
		}

		// Clear status before the first world-contact dispatch can report a failure.
		job.m_barriers.Transition(m_status.get(), D3D12_RESOURCE_STATE_COPY_DEST);
		job.m_barriers.Commit();
		auto zero = job.m_upload.Alloc<uint32_t>(StatusWordCount);
		std::fill_n(zero.ptr<uint32_t>(), StatusWordCount, 0u);
		job.m_cmd_list.CopyBufferRegion(m_status.get(), 0, zero);

		// Build the terrain slope pages around the current leaves; the cull stage only rejects blocks whose pages are built.
		UpdatePages(job, shapes, bodies);

		// Reserve one set of indirect dispatch arguments per terrain batch and a survivor slot for every cull unit (two per block) of the largest culled
		// terrain batch. Both stay bindable when there is no terrain, because every stage shares one root layout.
		auto survivor_count = uint32_t{1};
		for (auto const& batch : m_batches[0])
		{
			// Exhaustive batches have no survivors.
			if (batch.m_culled)
				survivor_count = std::max(survivor_count, batch.m_chunks * 2);
		}

		auto const args_count = std::max<size_t>(1, m_batches[0].size()) * 3;
		if (!m_cull_args || m_cull_args->GetDesc().Width < args_count * sizeof(uint32_t))
		{
			auto const capacity = m_cull_args ? s_cast<int>(m_cull_args->GetDesc().Width / sizeof(uint32_t)) : 0;
			m_cull_args = m_gpu.CreateResource(ResDesc::Buf<uint32_t>(GrowCapacity(s_cast<int>(args_count), capacity), {}).usage(EUsage::UnorderedAccess), job, "WorldContacts:CullArgs");
		}
		if (!m_survivors || m_survivors->GetDesc().Width < survivor_count * sizeof(uint32_t))
		{
			auto const capacity = m_survivors ? s_cast<int>(m_survivors->GetDesc().Width / sizeof(uint32_t)) : 0;
			m_survivors = m_gpu.CreateResource(ResDesc::Buf<uint32_t>(GrowCapacity(s_cast<int>(survivor_count), capacity), {}).usage(EUsage::UnorderedAccess), job, "WorldContacts:Survivors");
		}
	}

	// Add the previously requested slope pages, request the missing pages near every current leaf, and upload the page blob when it changes.
	void GpuWorldContacts::UpdatePages(GpuJob& job, ShapeCache const& shapes, std::span<GpuRigidBody const> bodies)
	{
		// Pages describe the terrain only. A source without terrain still binds a valid empty blob.
		auto changed = m_page_blob.empty();
		if (m_surface)
		{
			// Add the pages of a finished build without waiting for one still running. Culling only skips blocks that sampling would find empty, so
			// the frame is the same whichever pages are ready, and the step never waits for terrain bounds.
			if (m_page_build.valid() && m_page_build.wait_for(std::chrono::seconds(0)) == std::future_status::ready)
			{
				auto build = m_page_build.get();
				for (auto const& key : build.m_keys)
					m_pages.emplace(key, s_cast<uint32_t>(m_pages.size()));

				m_page_pool.insert(m_page_pool.end(), build.m_pool.begin(), build.m_pool.end());
				changed = true;
			}

			// Request missing pages only while no build is running, so each page is requested once.
			if (!m_page_build.valid())
			{
				// Pages are only built inside the supported range. Integer limits also leave room for the inclusive loops' final increment.
				auto const page_size = PageCells * CellSize;
				auto const limit = m_surface->Config().m_supported_coordinate_abs_m;
				auto const page_min = std::max(std::floor(-limit / page_size), double(INT_MIN));
				auto const page_max = std::min(std::floor(limit / page_size), double(INT_MAX - 1));

				// Cover each awake leaf's current world bounds with a margin, so a leaf moving within a frame or two still finds its pages. Sleeping
				// leaves are never sampled, and they follow every awake leaf in 'm_instances', so the scan stops at the first one. A body that wakes
				// requests its pages then and is sampled without culling until they are built.
				constexpr double Margin = 4.0;
				auto requested = std::vector<uint64_t>{};
				for (auto const& instance : m_instances)
				{
					// Skip leaves whose bounds are not finite; the shader reports those itself.
					auto const& body = bodies[instance.m_body];
					if ((body.state_flags & ERigidBodyStateFlags_Sleeping) != 0 || isize(requested) == MaxNewPagesPerUpload)
						break;

					auto const bounds = body.o2w * ShapeInstanceBounds(shapes.m_shapes[instance.m_shape].rb_bbox, body.shape_scale);
					auto const lower = bounds.Lower();
					auto const upper = bounds.Upper();
					if (!std::isfinite(lower.x) || !std::isfinite(lower.y) || !std::isfinite(upper.x) || !std::isfinite(upper.y))
						continue;

					// Clamp in floating point before conversion so distant finite bodies cannot overflow the page indices.
					auto const px0 = static_cast<int>(std::clamp(std::floor((lower.x - Margin) / page_size), page_min, page_max));
					auto const py0 = static_cast<int>(std::clamp(std::floor((lower.y - Margin) / page_size), page_min, page_max));
					auto const px1 = static_cast<int>(std::clamp(std::floor((upper.x + Margin) / page_size), page_min, page_max));
					auto const py1 = static_cast<int>(std::clamp(std::floor((upper.y + Margin) / page_size), page_min, page_max));
					for (auto py = py0; py <= py1 && isize(requested) != MaxNewPagesPerUpload; ++py)
					{
						for (auto px = px0; px <= px1 && isize(requested) != MaxNewPagesPerUpload; ++px)
						{
							// Request each missing page once. Built pages are kept, because the terrain does not change.
							auto const key = (uint64_t(uint32_t(px)) << 32) | uint32_t(py);
							if (!m_pages.contains(key) && std::ranges::find(requested, key) == requested.end())
								requested.push_back(key);
						}
					}
				}

				// Build the requested pages while the GPU step and the caller's frame run. 'm_surface' is immutable and outlives the build.
				if (!requested.empty())
				{
					m_page_build = std::async(std::launch::async, [surface = &*m_surface, keys = std::move(requested)]() mutable
					{
						// Pages are independent, so they are built in parallel, each into its own run of the pool. Each cell stores its slope bound rounded
						// up to float. An unbounded cell stores infinity, which the shader never culls against.
						constexpr auto page_cells = size_t{PageCells} * PageCells;
						auto build = PageBuild{.m_keys = std::move(keys), .m_pool = {}};
						build.m_pool.resize(build.m_keys.size() * page_cells);
						std::for_each(std::execution::par, build.m_keys.begin(), build.m_keys.end(), [&](uint64_t const& key)
						{
							// Fill this page's run of the pool.
							auto const px = static_cast<int>(static_cast<uint32_t>(key >> 32));
							auto const py = static_cast<int>(static_cast<uint32_t>(key));
							auto const page_size = PageCells * CellSize;
							auto const grid = terrain::landscape::SurfaceBounds(*surface, {px * page_size, py * page_size}, CellSize, PageCells);
							auto out = build.m_pool.begin() + (&key - build.m_keys.data()) * page_cells;
							for (auto const& cell : grid.Cells())
								*out++ = std::isfinite(cell.m_slope_max) ? std::nextafter(static_cast<float>(cell.m_slope_max), std::numeric_limits<float>::infinity()) : std::numeric_limits<float>::infinity();
						});
						return build;
					});
				}
			}
		}		if (!changed)
			return;

		// Lay out the blob as gpu_world_contacts.hlsl reads it: the table capacity, an open-addressed table of {page x, page y, pool index} entries
		// whose capacity is a power of two at least twice the page count, then the pool of cell slope bounds. The spare capacity keeps probe runs short.
		auto capacity = uint32_t{1};
		while (capacity < 2 * m_pages.size())
			capacity <<= 1;

		constexpr uint32_t Empty = 0xFFFFFFFFu;
		auto const table_words = 1 + 3 * size_t{capacity};
		if ((table_words + m_page_pool.size()) * sizeof(uint32_t) > INT_MAX)
			throw std::runtime_error("World-contact terrain pages exceed addressable resource size");

		m_page_blob.assign(table_words + m_page_pool.size(), Empty);
		m_page_blob[0] = capacity;
		for (auto const& [key, index] : m_pages)
		{
			// Probe linearly from the hashed slot. The hash must match CellSlopeBound in the shader.
			auto const px = static_cast<uint32_t>(key >> 32);
			auto const py = static_cast<uint32_t>(key);
			auto slot = ((px * 73856093u) ^ (py * 19349663u)) & (capacity - 1);
			while (m_page_blob[1 + 3 * slot + 2] != Empty)
				slot = (slot + 1) & (capacity - 1);

			m_page_blob[1 + 3 * slot + 0] = px;
			m_page_blob[1 + 3 * slot + 1] = py;
			m_page_blob[1 + 3 * slot + 2] = index;
		}
		memcpy(m_page_blob.data() + table_words, m_page_pool.data(), m_page_pool.size() * sizeof(float));
		UploadStream(m_gpu, job, m_page_buffer, std::span<uint32_t const>(m_page_blob), "WorldContacts:TerrainPages");
	}

	// Append active world contacts and refresh the shared solver dispatch for one substep.
	void GpuWorldContacts::Collide(GpuJob& job, float dt, int endpoint, int max_contacts, bool sleeping_enabled, int island_count, ID3D12Resource* sleep_islands,
		ID3D12Resource* bodies, ID3D12Resource* shapes, ID3D12Resource* contacts, ID3D12Resource* counters, ID3D12Resource* dispatch)
	{
		// A null 'dispatch' would select the clamp-only refresh, so the solver's dispatch arguments are required here.
		assert(dispatch != nullptr);
		if (m_surface)
			Dispatch(job, 0, dt, endpoint, max_contacts, sleeping_enabled, island_count, sleep_islands, bodies, shapes, contacts, counters, dispatch);
		if (m_boundary)
			Dispatch(job, 1, dt, endpoint, max_contacts, sleeping_enabled, island_count, sleep_islands, bodies, shapes, contacts, counters, dispatch);
	}

	// Replace the drift clamps of every active surface without appending contacts or touching the solver dispatch.
	void GpuWorldContacts::RefreshDriftClamps(GpuJob& job, float dt, int endpoint, int max_contacts, bool sleeping_enabled, int island_count, ID3D12Resource* sleep_islands,
		ID3D12Resource* bodies, ID3D12Resource* shapes, ID3D12Resource* contacts, ID3D12Resource* counters)
	{
		// The contact stream and counters stay bound because both stages share one root layout, but the clamp-only kernel never writes them.
		if (m_surface)
			Dispatch(job, 0, dt, endpoint, max_contacts, sleeping_enabled, island_count, sleep_islands, bodies, shapes, contacts, counters, nullptr);
		if (m_boundary)
			Dispatch(job, 1, dt, endpoint, max_contacts, sleeping_enabled, island_count, sleep_islands, bodies, shapes, contacts, counters, nullptr);
	}

	// Drift-clamp planes, written by the most recent Collide or RefreshDriftClamps for each active surface mode.
	ID3D12Resource* GpuWorldContacts::DriftClamps()
	{
		return m_clamps.get();
	}

	// Per-body instance ranges into the drift-clamp planes, uploaded with this frame's instances.
	ID3D12Resource* GpuWorldContacts::DriftClampRanges()
	{
		return m_clamp_range_buffer.get();
	}

	// The number of bodies covered by DriftClampRanges.
	int GpuWorldContacts::DriftClampBodyCount() const
	{
		return s_cast<int>(m_clamp_ranges.size());
	}

	// Bit 0 is set when the terrain writes clamp slots and bit 1 when the cylinder does. Slots of other modes are never written.
	uint32_t GpuWorldContacts::DriftClampModes() const
	{
		return (m_surface ? 1u : 0u) | (m_boundary ? 2u : 0u);
	}

	// Share surface sampling, reduction, endpoint lifetime and solver append infrastructure between world surfaces.
	void GpuWorldContacts::Dispatch(GpuJob& job, int mode, float dt, int endpoint, int max_contacts, bool sleeping_enabled, int island_count, ID3D12Resource* sleep_islands,
		ID3D12Resource* bodies, ID3D12Resource* shapes, ID3D12Resource* contacts, ID3D12Resource* counters, ID3D12Resource* dispatch)
	{
		if (m_instances.empty())
			return;

		// Reserve both timestamps before recording any work for this substep.
		if (mode == 0 && m_query_count + 2 > m_query_capacity)
			throw std::runtime_error("World-contact timestamp capacity exceeded");

		// Make packed input and the shared contact stream accessible to the sampled surface shader.
		if (mode == 0)
			job.m_cmd_list.get()->EndQuery(m_queries.get(), D3D12_QUERY_TYPE_TIMESTAMP, m_query_count++);

		job.m_barriers.Transition(bodies, D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
		job.m_barriers.Transition(shapes, D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
		job.m_barriers.Transition(sleep_islands, D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
		job.m_barriers.Transition(contacts, D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
		job.m_barriers.Transition(counters, D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
		job.m_barriers.Transition(m_status.get(), D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
		job.m_barriers.Transition(m_clamps.get(), D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
		job.m_barriers.Commit();

		// Name each surface mode and pass separately so GPU timestamps attribute the terrain, cylinder and clamp-only work.
		static char const* const RegionNames[2][2] = {{"WorldContacts::Terrain", "WorldContacts::TerrainClamps"}, {"WorldContacts::Boundary", "WorldContacts::BoundaryClamps"}};
		auto const region_name = RegionNames[mode][dispatch == nullptr ? 1 : 0];
		auto pix_mode = pix::EventScope<ID3D12GraphicsCommandList>(job.m_cmd_list.get(), 0xFF5FD38A, "%s", region_name);

		// Reset every terrain batch's indirect arguments to an empty X dimension, which the cull stage then counts up, one group per surviving cull unit.
		auto const& batches = m_batches[mode];
		if (mode == 0 && !batches.empty())
		{
			// Copy the initial arguments in one region, then return the arguments to UAV access for the cull stage.
			job.m_barriers.Transition(m_cull_args.get(), D3D12_RESOURCE_STATE_COPY_DEST);
			job.m_barriers.Commit();
			auto args = job.m_upload.Alloc<D3D12_DISPATCH_ARGUMENTS>(s_cast<int>(batches.size()));
			std::fill_n(args.ptr<D3D12_DISPATCH_ARGUMENTS>(), batches.size(), D3D12_DISPATCH_ARGUMENTS{0, 1, 1});
			job.m_cmd_list.CopyBufferRegion(m_cull_args.get(), 0, args);
		}
		job.m_barriers.Transition(m_cull_args.get(), D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
		job.m_barriers.Transition(m_survivors.get(), D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
		job.m_barriers.Transition(m_block_buffer.get(), D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
		job.m_barriers.Transition(m_page_buffer.get(), D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
		job.m_barriers.Commit();

		// The sample stage launches one group per chunk of a leaf's 64-sample blocks, so every group has the same bounded work however unequal the leaves
		// are. A large population whose leaves mostly fail the eligibility test pays launch and eligibility costs once per chunk, not once per block.
		auto const boundary = m_boundary.value_or(CylindricalBoundaryConfig{});
		for (uint32_t batch_index = 0; batch_index != batches.size(); ++batch_index)
		{
			// Each batch names its own instance range; groups find their leaf within it.
			auto const& batch = batches[batch_index];
			auto const constants = Constants{
				.m_endpoint = s_cast<uint32_t>(endpoint), .m_max_contacts = s_cast<uint32_t>(max_contacts),
				.m_height_upper = m_height_upper, .m_sleeping_enabled = sleeping_enabled ? 1 : 0, .m_island_count = island_count,
				.m_mode = s_cast<uint32_t>(mode), .m_material = s_cast<uint32_t>(boundary.m_material_id),
				.m_centre_x = boundary.m_centre_x, .m_centre_y = boundary.m_centre_y, .m_radius = boundary.m_radius,
				.m_wall_max_spacing = boundary.m_max_spacing, .m_chunk_blocks = ChunkBlocks[mode], .m_dt = dt,
				.m_speculative_only = dispatch == nullptr ? 1u : 0u, .m_instance_base = batch.m_first, .m_instance_count = batch.m_count,
				.m_batch_index = batch_index};

			// Every stage binds the same constants and resources. The terrain first culls the cull units that cannot touch the surface, appending the
			// survivors and counting them into the batch's indirect arguments, then samples only the survivors. The cylinder, and terrain batches that
			// are not culled, sample every chunk.
			// Selection then reads the stored candidates and their block masks after a UAV barrier, so results match a serial walk of each plan.
			// The barrier after selection also lets the next batch overwrite the shared candidate storage.
			ComputeStep* terrain_stages[] = {&m_pipeline.m_cull, &m_pipeline.m_survivors, &m_pipeline.m_step};
			ComputeStep* exhaustive_stages[] = {&m_pipeline.m_samples, &m_pipeline.m_step};
			auto const stages = batch.m_culled ? std::span<ComputeStep* const>(terrain_stages) : std::span<ComputeStep* const>(exhaustive_stages);
			for (auto* step : stages)
			{
				// Time each stage separately.
				auto const stage_name = step == &m_pipeline.m_cull ? "Cull" : step == &m_pipeline.m_step ? "Select" : "Samples";
				auto pix_step = pix::EventScope<ID3D12GraphicsCommandList>(job.m_cmd_list.get(), 0xFF5FD38A, "%s::%s", region_name, stage_name);

				// The survivor stage reads the cull stage's arguments as an indirect dispatch.
				if (step == &m_pipeline.m_survivors)
				{
					job.m_barriers.Transition(m_cull_args.get(), D3D12_RESOURCE_STATE_INDIRECT_ARGUMENT);
					job.m_barriers.Commit();
				}

				// Bind the read-only streams, then append destinations and candidate storage, in root-signature order.
				job.m_cmd_list.SetPipelineState(step->m_pso.get());
				job.m_cmd_list.SetComputeRootSignature(step->m_sig.get());
				job.m_cmd_list.AddComputeRoot32BitConstants(constants);
				for (auto resource : {bodies, shapes, m_recipe.get(), m_plans.get(), m_patch_buffer.get(), m_instance_buffer.get(), sleep_islands, m_local_recipe.get(), m_local_decals.get(), m_local_exclusions.get(), m_block_buffer.get(), m_page_buffer.get()})
					job.m_cmd_list.AddComputeRootShaderResourceView(resource);
				for (auto resource : {counters, contacts, m_status.get(), m_candidates.get(), m_clamps.get(), m_candidate_masks.get(), m_cull_args.get(), m_survivors.get()})
					job.m_cmd_list.AddComputeRootUnorderedAccessView(resource);

				// Cull one thread per terrain cull unit (two per block), sample one group per chunk or surviving cull unit, and select one group per leaf.
				if (step == &m_pipeline.m_survivors)
					job.m_cmd_list.ExecuteIndirect(m_pipeline.m_indirect.get(), 1, m_cull_args.get(), static_cast<UINT64>(batch_index) * sizeof(D3D12_DISPATCH_ARGUMENTS));
				else if (step == &m_pipeline.m_cull)
					job.m_cmd_list.Dispatch(s_cast<int>((batch.m_chunks * 2 + 63) / 64), 1, 1);
				else
					job.m_cmd_list.Dispatch(s_cast<int>(step == &m_pipeline.m_samples ? batch.m_chunks : batch.m_count), 1, 1);

				// Make this stage's writes visible to the next, and return the indirect arguments to UAV access for the next batch.
				if (step == &m_pipeline.m_survivors)
					job.m_barriers.Transition(m_cull_args.get(), D3D12_RESOURCE_STATE_UNORDERED_ACCESS);

				job.m_barriers.UAV(m_candidates.get());
				job.m_barriers.UAV(m_candidate_masks.get());
				job.m_barriers.UAV(m_status.get());
				job.m_barriers.UAV(m_clamps.get());
				job.m_barriers.UAV(m_cull_args.get());
				job.m_barriers.UAV(m_survivors.get());
				job.m_barriers.Commit();
			}
		}

		// A clamp-only refresh appends no contacts, so the solver's dispatch arguments are unchanged.
		if (dispatch != nullptr)
		{
			// Finish world-contact writes before deriving the solver's indirect dispatch from the combined count.
			job.m_barriers.UAV(counters);
			job.m_barriers.UAV(contacts);
			job.m_barriers.Transition(dispatch, D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
			job.m_barriers.Commit();
			job.m_cmd_list.SetPipelineState(m_pipeline.m_dispatch.m_pso.get());
			job.m_cmd_list.SetComputeRootSignature(m_pipeline.m_dispatch.m_sig.get());
			job.m_cmd_list.AddComputeRoot32BitConstants(Constants{s_cast<uint32_t>(max_contacts), 0, 0, 0});
			job.m_cmd_list.AddComputeRootUnorderedAccessView(counters);
			job.m_cmd_list.AddComputeRootUnorderedAccessView(dispatch);
			job.m_cmd_list.Dispatch(1, 1, 1);
			job.m_barriers.UAV(dispatch);
			job.m_barriers.Commit();
		}
		if (mode == 0)
			job.m_cmd_list.get()->EndQuery(m_queries.get(), D3D12_QUERY_TYPE_TIMESTAMP, m_query_count++);
	}

	// Record timing and failure-status copies without submitting or waiting for the job.
	ReadbackAlloc GpuWorldContacts::Readback(GpuJob& job)
	{
		if (m_query_count != 0)
			job.m_cmd_list.get()->ResolveQueryData(m_queries.get(), D3D12_QUERY_TYPE_TIMESTAMP, 0, m_query_count, m_query_readback.get(), 0);

		// Preserve frame failure status for the host's pre-publication validation.
		job.m_barriers.Transition(m_status.get(), D3D12_RESOURCE_STATE_COPY_SOURCE);
		job.m_barriers.Commit();
		auto readback = job.m_readback.Alloc<uint32_t>(StatusWordCount);
		job.m_cmd_list.CopyBufferRegion(readback, m_status.get(), 0);
		return readback;
	}

	// Read only after the owning frame completes. This is queue time, not host recording or waiting time.
	double GpuWorldContacts::GpuTimeMs() const
	{
		if (m_query_count == 0)
			return 0;

		// Sum paired terrain intervals without including intervening GPU stages.
		void* mapped = nullptr;
		auto range = D3D12_RANGE{0, sizeof(uint64_t) * m_query_count};
		Check(m_query_readback->Map(0, &range, &mapped));
		auto const* ticks = static_cast<uint64_t const*>(mapped);
		auto elapsed = uint64_t{};
		for (uint32_t i = 0; i != m_query_count; i += 2)
			elapsed += ticks[i + 1] - ticks[i];

		// Release the read-only mapping and convert queue ticks to milliseconds.
		auto written = D3D12_RANGE{};
		m_query_readback->Unmap(0, &written);
		return 1000.0 * static_cast<double>(elapsed) / m_frequency;
	}
}
