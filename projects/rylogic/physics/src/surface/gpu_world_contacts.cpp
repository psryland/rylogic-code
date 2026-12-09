//*********************************************
// Physics Engine
//  Copyright (C) Rylogic Ltd 2026
//*********************************************
#include "src/surface/gpu_world_contacts.h"
#include "src/compute/gpu_capacity.h"
#include "src/collision/shape_cache.h"
#include "src/compute/shader_code.h"
#include "src/utility/shader_recipes.h"
#include "pr/physics/materials/material.h"

namespace pr::physics
{
	using namespace pr::compute;
	namespace
	{
		// Root constants shared with the sampled world-contact shader; modes select terrain or cylinder.
		struct Constants
		{
			uint32_t m_endpoint, m_max_contacts, m_plan_offset;
			float m_height_upper;
			int m_sleeping_enabled, m_island_count;
			uint32_t m_mode, m_material;
			double m_centre_x, m_centre_y, m_radius;
			float m_spacing;
			uint32_t m_block_groups;
			float m_dt;
			uint32_t m_speculative_only;
			uint32_t m_instance_base;
		};
		static_assert(sizeof(GpuWorldContacts::Candidate) == 36, "Candidate must match the HLSL WorldCandidate stride");

		// Approximate number of sample groups per dispatch that keeps the GPU occupied. Fewer instances than this receive one group per sample block.
		constexpr uint32_t TargetSampleGroups = 4096;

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
	}

	// Compile the source-independent kernels once for every set of world sources.
	GpuWorldContactPipeline::GpuWorldContactPipeline(Gpu& gpu, IShaderCache* shader_cache)
		: m_samples()
		, m_step()
		, m_dispatch()
	{
		// The pipeline includes the canonical terrain evaluator and requires double arithmetic and 64-bit integer shader operations.
		auto options = D3D12_FEATURE_DATA_D3D12_OPTIONS{};
		auto options1 = D3D12_FEATURE_DATA_D3D12_OPTIONS1{};
		Check(gpu->CheckFeatureSupport(D3D12_FEATURE_D3D12_OPTIONS, &options, sizeof(options)));
		Check(gpu->CheckFeatureSupport(D3D12_FEATURE_D3D12_OPTIONS1, &options1, sizeof(options1)));
		if (!options.DoublePrecisionFloatShaderOps || !options1.Int64ShaderOps)
			throw std::runtime_error("Sampled world collision requires FP64 and Int64ShaderOps");

		// Compile the sample and selection stages, which share one root layout, and the shared dispatch update against its own layout.
		m_step.m_sig = RootSig(ERootSigFlags::ComputeOnly).U32<Constants>(ECBufReg::b0)
			.SRV(ESRVReg::t0).SRV(ESRVReg::t1).SRV(ESRVReg::t2).SRV(ESRVReg::t3).SRV(ESRVReg::t4).SRV(ESRVReg::t5).SRV(ESRVReg::t6).SRV(ESRVReg::t7).SRV(ESRVReg::t8).SRV(ESRVReg::t9)
			.UAV(EUAVReg::u0).UAV(EUAVReg::u1).UAV(EUAVReg::u2).UAV(EUAVReg::u3).UAV(EUAVReg::u4).Create(gpu, "WorldContacts:Signature");
		m_step.m_pso = ComputePSO(m_step.m_sig.get(), CompileWorldContactKernel(L"CSWorldContacts", shader_cache)).Cache(shader_cache).Create(gpu, "WorldContacts:Contacts");
		m_samples.m_sig = m_step.m_sig;
		m_samples.m_pso = ComputePSO(m_samples.m_sig.get(), CompileWorldContactKernel(L"CSWorldSamples", shader_cache)).Cache(shader_cache).Create(gpu, "WorldContacts:Samples");
		m_dispatch.m_sig = RootSig(ERootSigFlags::ComputeOnly).U32<Constants>(ECBufReg::b0).UAV(EUAVReg::u0).UAV(EUAVReg::u2).Create(gpu, "WorldContacts:DispatchSignature");
		m_dispatch.m_pso = ComputePSO(m_dispatch.m_sig.get(), shader_code::calc_resolve_dispatch).Cache(shader_cache).Create(gpu, "WorldContacts:Dispatch");
	}

	// Add recipes for the runtime-compiled sampled world-contact kernels.
	void AppendWorldContactShaderRecipes(std::vector<ShaderRecipe>& recipes)
	{
		// The dispatch kernel is compiled at build time, so only the sample and selection stages need recipes.
		for (auto entry_point : { L"CSWorldContacts", L"CSWorldSamples" })
		{
			recipes.push_back({
				.m_name = std::format("WorldContacts.{}", Narrow(std::wstring_view(entry_point))),
				.m_compile = [entry_point](IShaderCache* cache) { return CompileWorldContactKernel(entry_point, cache); },
			});
		}
	}

	// Own validated world sources that use a shared sampled contact pipeline.
	GpuWorldContacts::GpuWorldContacts(Gpu& gpu, GpuWorldContactPipeline& pipeline, std::optional<terrain::landscape::BaselineSurface> surface, float spacing, std::optional<CylindricalBoundaryConfig> boundary)
		: m_gpu(gpu), m_pipeline(pipeline), m_surface(std::move(surface)), m_boundary(boundary), m_terrain_spacing(spacing)
		, m_spacing(m_surface ? spacing : boundary ? boundary->m_surface_spacing : spacing), m_height_upper(), m_endpoint()
	{
		surface::ValidateSpacing(spacing);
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

	// Return the plan for a primitive leaf, sharing it between every leaf with identical plan-relevant content.
	surface::Plan const& GpuWorldContacts::PlanFor(Shape const& shape, float spacing)
	{
		// A plan depends only on the leaf type, the spacing, and the type-specific data after the shape header. It does not depend on the
		// shape's address, transform, bounds or material, so keying on content stays valid when shapes are repacked, reset or reallocated.
		auto const data_size = static_cast<size_t>(shape.m_size) - sizeof(Shape);
		auto key = std::string(sizeof(shape.m_type) + sizeof(spacing) + data_size, '\0');
		memcpy(key.data(), &shape.m_type, sizeof(shape.m_type));
		memcpy(key.data() + sizeof(shape.m_type), &spacing, sizeof(spacing));
		memcpy(key.data() + sizeof(shape.m_type) + sizeof(spacing), reinterpret_cast<std::byte const*>(&shape) + sizeof(Shape), data_size);

		// Build missing plans once, inserting only after a successful build, and mark every lookup as used by the current replan generation.
		auto it = m_plan_cache.find(key);
		if (it == m_plan_cache.end())
			it = m_plan_cache.emplace(std::move(key), CachedPlan{.m_plan = surface::BuildPlan(shape, spacing), .m_generation = 0}).first;

		it->second.m_generation = m_plan_generation;
		return it->second.m_plan;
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

		// Plans are indexed by packed shape slot. A new cache layout may have moved every slot, so it needs a full replan. A separate boundary density
		// keeps its ranges at a fixed offset after the terrain ranges, so appending beyond that offset also needs a full replan to move them.
		auto const shape_count = shapes.m_shapes.size();
		auto const separate_boundary = m_surface && m_boundary && m_spacing != m_boundary->m_surface_spacing;
		auto const full_replan = shapes.m_layout != m_layout || (separate_boundary && shape_count > m_boundary_plan_offset);
		auto upload_plans = full_replan;
		if (full_replan)
		{
			// Plans outlive packed indices, so a new generation only marks which cached plans the current bodies still use.
			++m_plan_generation;

			// Different source densities retain independent ranges in the same cached patch stream. Spare slots before the boundary ranges
			// let later appended shapes keep the current offset, and doubling limits how often appends force a full replan.
			if (!separate_boundary)
				m_boundary_plan_offset = 0;
			else if (shape_count > m_boundary_plan_offset)
				m_boundary_plan_offset = s_cast<uint32_t>(std::min<size_t>(2 * shape_count, INT_MAX));

			auto const range_count = separate_boundary ? 2 * size_t{m_boundary_plan_offset} : shape_count;
			if (range_count > INT_MAX / sizeof(Range))
				throw std::runtime_error("World-contact plan ranges exceed addressable resource size");

			// Rebuild ranges only when their packed shape identities have changed.
			m_patches.clear();
			m_uploaded_patch_count = 0;
			m_ranges.assign(range_count, {});
			m_sources.assign(shape_count, nullptr);
			m_planned.assign(shape_count, false);
			for (auto const& [shape, entry] : shapes.m_entries)
				m_sources[entry.gpu_index] = shape;

			// Preserve packed-index correspondence until the next layout change.
			m_layout = shapes.m_layout;
			m_shape_count = shape_count;
		}
		else if (shape_count != m_shape_count)
		{
			// Within one layout the cache only appends, so existing slots, ranges and patches stay valid and only the new slots need sources.
			// The boundary ranges start at a fixed offset with spare room, so only the terrain ranges grow when the boundary is not separate.
			assert(shape_count > m_shape_count && "A shape cache layout never shrinks");
			if (!separate_boundary)
				m_ranges.resize(shape_count);

			m_sources.resize(shape_count, nullptr);
			m_planned.resize(shape_count, false);
			for (auto const& [shape, entry] : shapes.m_entries)
			{
				if (s_cast<size_t>(entry.gpu_index) >= m_shape_count)
					m_sources[entry.gpu_index] = shape;
			}
			m_shape_count = shape_count;
		}

		// Append primitive plans in packed leaf order, descending through compound arrays.
		auto append = [&](auto&& self, Shape const& shape, int& index, float spacing) -> void
		{
			switch (shape.m_type)
			{
				case collision::EShape::Array:
				{
					auto const& array = shape_cast<collision::ShapeArray>(shape);
					for (auto child = array.begin(); child != array.end(); child = collision::next(child))
						self(self, *child, index, spacing);
					return;
				}
				case collision::EShape::NoShape: { ++index; return; }
				default: { break; }
			}

			// Append each physical leaf in the same order as the packed shape cache.
			auto const& plan = PlanFor(shape, spacing);
			if ((m_patches.size() + plan.m_patches.size()) * sizeof(surface::SurfacePatch) > INT_MAX)
				throw std::runtime_error("World-contact patch stream exceeds addressable resource size");

			// Publish the range only after its additional patch storage has passed the resource bound.
			m_ranges[index++] = Range{s_cast<uint32_t>(m_patches.size()), s_cast<uint32_t>(plan.m_patches.size()), plan.m_count, 0};
			m_patches.insert(m_patches.end(), plan.m_patches.begin(), plan.m_patches.end());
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

		// Skip infinite-mass bodies and bodies whose collision filter rejects the world. Generate missing plans only when a shape first becomes dynamic.
		m_instances.clear();
		m_clamp_ranges.assign(bodies.size(), GpuDriftClampRange{});
		m_batches.clear();
		auto batch_candidates = uint32_t{0};
		auto candidate_count = uint32_t{1};
		auto max_samples = uint32_t{0};
		for (uint32_t i = 0; i != bodies.size(); ++i)
		{
			auto const& body = bodies[i];
			m_clamp_ranges[i].first = s_cast<uint32_t>(m_instances.size());
			if (body.os_com_and_invmass.w == 0 || body.shape_id < 0)
				continue;
			if (!CollisionFilterPasses(body.collision_layer, body.collision_mask, world_layer, world_mask))
				continue;

			// Compound leaves retain their packed indices and child identities in the per-frame stream.
			auto const& root = shapes.m_shapes[body.shape_id];
			auto const count = root.child_count != 0 ? root.child_count : 1;
			auto const begin = root.child_count != 0 ? root.child_offset : body.shape_id;
			if (!m_planned[body.shape_id])
			{
				auto index = begin;
				append(append, *m_sources[body.shape_id], index, m_spacing);
				if (m_boundary_plan_offset != 0)
				{
					index = begin + s_cast<int>(m_boundary_plan_offset);
					append(append, *m_sources[body.shape_id], index, m_boundary->m_surface_spacing);
				}
				m_planned[body.shape_id] = true;
				upload_plans = true;
			}
			for (int child = 0; child != count; ++child)
			{
				if (m_ranges[begin + child].m_sample_count != 0)
				{
					if (m_instances.size() == 65535)
						throw std::runtime_error("World contacts exceed 65535 convex instance groups");

					// One dispatch group per sampled leaf in X, within the API's dimension limit; sample blocks use Y.
					// Each leaf owns enough consecutive candidate slots for the larger of its two plans. Slots are claimed only within the current
					// batch, and a leaf that would overflow the budget starts a new batch that reuses the same storage after the previous batch
					// is dispatched. Storage therefore stays bounded however many large leaves are awake.
					auto const terrain_samples = m_ranges[begin + child].m_sample_count;
					auto const boundary_samples = m_ranges[begin + child + m_boundary_plan_offset].m_sample_count;
					auto const leaf_candidates = std::max(terrain_samples, boundary_samples);
					if (m_batches.empty() || uint64_t(batch_candidates) + leaf_candidates > m_candidate_budget)
					{
						m_batches.push_back(Batch{s_cast<uint32_t>(m_instances.size()), 0, {0, 0}});
						batch_candidates = 0;
					}

					auto& batch = m_batches.back();
					m_instances.push_back(Instance{i, s_cast<uint32_t>(begin + child), s_cast<uint32_t>(child), batch_candidates});
					batch.m_count += 1;
					batch.m_max_samples[0] = std::max(batch.m_max_samples[0], terrain_samples);
					batch.m_max_samples[1] = std::max(batch.m_max_samples[1], boundary_samples);
					batch_candidates += leaf_candidates;
					candidate_count = std::max(candidate_count, batch_candidates);
					max_samples = std::max(max_samples, leaf_candidates);
				}
			}
			m_clamp_ranges[i].count = s_cast<uint32_t>(m_instances.size()) - m_clamp_ranges[i].first;
		}

		// Every current dynamic shape has now been planned, so cached plans that no current body uses belong to retired geometry.
		if (full_replan)
			std::erase_if(m_plan_cache, [this](auto const& entry) { return entry.second.m_generation != m_plan_generation; });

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

		// Refresh plan streams only when packed indices or prepared plans have changed. Plans are only ever appended to the patch stream between full
		// replans, so only its new tail needs copying. The range table is small and newly planned slots can be anywhere in it, so it is copied whole.
		if (upload_plans)
		{
			UploadStream(m_gpu, job, m_plans, std::span<Range const>(m_ranges), "WorldContacts:Plans");
			UploadStream(m_gpu, job, m_patch_buffer, std::span<surface::SurfacePatch const>(m_patches), "WorldContacts:Patches", m_uploaded_patch_count);
			m_uploaded_patch_count = m_patches.size();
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
		// Launch enough sample groups to fill the GPU, but no more. Each group strides over the leaf's 64-sample blocks, so a large population
		// whose leaves mostly fail the eligibility test does not pay launch and eligibility costs once per block.
		auto const boundary = m_boundary.value_or(CylindricalBoundaryConfig{});
		for (auto const& batch : m_batches)
		{
			// Size the sample groups per batch because batches differ in leaf count and plan size.
			auto const block_count = std::max<uint32_t>(1, (batch.m_max_samples[mode] + 63) / 64);
			auto const block_groups = std::clamp<uint32_t>((TargetSampleGroups + batch.m_count - 1) / batch.m_count, 1, block_count);
			auto const constants = Constants{
				.m_endpoint = s_cast<uint32_t>(endpoint), .m_max_contacts = s_cast<uint32_t>(max_contacts), .m_plan_offset = mode == 0 ? 0 : m_boundary_plan_offset,
				.m_height_upper = m_height_upper, .m_sleeping_enabled = sleeping_enabled ? 1 : 0, .m_island_count = island_count,
				.m_mode = s_cast<uint32_t>(mode), .m_material = s_cast<uint32_t>(boundary.m_material_id),
				.m_centre_x = boundary.m_centre_x, .m_centre_y = boundary.m_centre_y, .m_radius = boundary.m_radius,
				.m_spacing = boundary.m_surface_spacing, .m_block_groups = block_groups, .m_dt = dt,
				.m_speculative_only = dispatch == nullptr ? 1u : 0u, .m_instance_base = batch.m_first};

			// Both stages bind the same constants and resources. The sample stage evaluates every sample in parallel; selection then
			// reads the stored candidates after a UAV barrier, so results match a serial walk of each plan. The barrier after selection
			// also lets the next batch overwrite the shared candidate storage.
			for (auto* step : {&m_pipeline.m_samples, &m_pipeline.m_step})
			{
				job.m_cmd_list.SetPipelineState(step->m_pso.get());
				job.m_cmd_list.SetComputeRootSignature(step->m_sig.get());
				job.m_cmd_list.AddComputeRoot32BitConstants(constants);
				for (auto resource : {bodies, shapes, m_recipe.get(), m_plans.get(), m_patch_buffer.get(), m_instance_buffer.get(), sleep_islands, m_local_recipe.get(), m_local_decals.get(), m_local_exclusions.get()})
					job.m_cmd_list.AddComputeRootShaderResourceView(resource);

				// Bind append destinations and candidate storage after the read-only streams in root-signature order.
				for (auto resource : {counters, contacts, m_status.get(), m_candidates.get(), m_clamps.get()})
					job.m_cmd_list.AddComputeRootUnorderedAccessView(resource);

				// One group per leaf for selection; the sample stage adds 'block_groups' Y groups that share the leaf's 64-sample blocks.
				auto const blocks = step == &m_pipeline.m_samples ? s_cast<int>(block_groups) : 1;
				job.m_cmd_list.Dispatch(s_cast<int>(batch.m_count), blocks, 1);
				job.m_barriers.UAV(m_candidates.get());
				job.m_barriers.UAV(m_status.get());
				job.m_barriers.UAV(m_clamps.get());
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
