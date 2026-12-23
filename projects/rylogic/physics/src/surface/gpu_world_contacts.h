//*********************************************
// Physics Engine
//  Copyright (C) Rylogic Ltd 2026
//*********************************************
#pragma once
#include "pr/physics/terrain/landscape/baseline_surface.h"
#include "pr/physics/terrain/landscape/surface_bounds.h"
#include "pr/physics/surface/surface_sampling.h"
#include "pr/physics/surface/cylindrical_boundary.h"
#include "pr/physics/rigid_body/rigid_body.h"
#include "src/utility/gpu.h"
#include "src/compute/physics_types.h"

namespace pr::physics
{
	// The compiled sampled world-contact kernels. They do not depend on the world sources, so one pipeline serves every set of sources on a device.
	struct GpuWorldContactPipeline
	{
		ComputeStep m_cull;
		ComputeStep m_samples;
		ComputeStep m_survivors;
		ComputeStep m_step;
		ComputeStep m_dispatch;
		D3DPtr<ID3D12CommandSignature> m_indirect; // Indirect dispatch of the surviving terrain cull units.

		// Compile the kernels and create their pipelines. 'shader_cache' is optional; when given, compiled kernels are reused across runs.
		// Throws if the device lacks the FP64 and Int64 shader operations the kernels need.
		GpuWorldContactPipeline(Gpu& gpu, IShaderCache* shader_cache);
	};

	// Sampled world surfaces share primitive plans and one owned static solver endpoint.
	struct GpuWorldContacts
	{
		// Failure flags, first cause, body/leaf indices, sample ordinal, source-specific detail, then the tested and culled terrain cull-unit counts.
		static constexpr int StatusWordCount = 8;

		// Patch span and total sample count for one packed primitive shape. 'm_block_first' is the index of the shape's first BlockBound.
		struct Range
		{
			uint32_t m_begin, m_patch_count, m_sample_count, m_block_first;
		};

		// Shape-local box that contains every sample position of one cull unit of a plan; matches WorldBlockBound in gpu_world_contacts.hlsl.
		// A cull unit is 'CullSamples' consecutive sample ordinals, half of a 64-sample mask block, so each unit owns one valid-mask word.
		// Smaller units bound fewer, closer samples, so more of them can be proven clear of the terrain.
		static constexpr uint32_t CullSamples = 32;
		struct BlockBound
		{
			float m_centre[4];
			float m_half[4];
		};

		// Terrain slope bounds are kept in square pages of 'PageCells' x 'PageCells' cells, each 'CellSize' metres wide. A page is requested the first
		// time an awake leaf comes near it and is built on worker threads. It is used from the first Upload after the build finishes; Upload never
		// waits for it. Leaves without their pages are sampled without culling, which gives the same contacts. One build runs at a time, of at most
		// 'MaxNewPagesPerUpload' pages, so a large move fills its pages over several builds.
		static constexpr int PageCells = 16;
		static constexpr double CellSize = 4.0;
		static constexpr int MaxNewPagesPerUpload = 16;

		// Slope pages built by the worker: the packed page keys and their cell bounds, 'PageCells' squared per page, in key order.
		struct PageBuild
		{
			std::vector<uint64_t> m_keys;
			std::vector<float> m_pool;
		};

		// Packed body and primitive indices, with the child identity retained for contact matching.
		// 'm_candidate_offset[mode]' is the first of this leaf's candidate slots for that mode, one per sample of the mode's plan, relative to the start
		// of the leaf's batch for that mode. Offsets are multiples of 64, so every 64-sample block has its own pair of valid-mask words.
		// 'm_chunk_first[mode]' is the leaf's first sample chunk within that batch; a chunk is a fixed run of 64-sample blocks that one group evaluates.
		struct Instance
		{
			uint32_t m_body, m_shape, m_child;
			uint32_t m_candidate_offset[2];
			uint32_t m_chunk_first[2];
			uint32_t m_plan[2]; // Each source's plan range for the physical size of this leaf.
		};

		// A run of consecutive instances whose candidate slots for one mode fit the shared candidate storage together. Each mode has its own batches
		// over the same instance order, because the terrain and cylinder plans of a leaf can differ greatly in size. Batches are dispatched in turn and
		// reuse the same storage, so its size is bounded by the largest batch rather than by the whole population's surface.
		struct Batch
		{
			uint32_t m_first, m_count; // Instance range.
			uint32_t m_chunks;         // Sample chunks of this mode's plans in this batch; the sample stage launches one group per chunk.
			bool m_culled;             // Terrain cull units are culled before sampling. False samples every chunk.
		};

		// Default candidate slots shared by every batch. A single leaf with more samples gets a batch of its own and grows the storage to fit.
		static constexpr uint32_t DefaultCandidateBudget = 1u << 21;

		// Stored sample result; matches WorldCandidate in gpu_world_contacts.hlsl.
		struct Candidate
		{
			float m_position[4];
			float m_normal_depth[4];
			uint32_t m_valid;
		};

		// A cached primitive plan, the bounds of its cull units, and the last full replan that used it.
		struct CachedPlan
		{
			surface::Plan m_plan;
			std::vector<BlockBound> m_blocks;
			uint64_t m_generation;
			uint64_t m_resident_generation;
			Range m_range;
		};

		Gpu& m_gpu;
		GpuWorldContactPipeline& m_pipeline;
		std::optional<terrain::landscape::BaselineSurface> m_surface;
		std::optional<CylindricalBoundaryConfig> m_boundary;
		surface::SamplePolicy m_terrain_policy;           // How bodies are sampled against the terrain; see surface::SamplePolicy.
		surface::SamplePolicy m_primary_policy;           // The policy of the plans at offset zero: the terrain's, or the wall's when there is no terrain.
		float m_height_upper;
		RigidBody m_endpoint;
		std::vector<surface::SurfacePatch> m_patches;
		std::vector<BlockBound> m_block_bounds;           // Cull-unit bounds of every planned shape, in the same order as 'm_patches'.
		size_t m_uploaded_block_count = 0;                // Leading elements of 'm_block_bounds' that the GPU block buffer already holds.
		std::unordered_map<uint64_t, uint32_t> m_pages;   // Built terrain slope pages, keyed by packed page coordinates, giving the page's pool index.
		std::vector<float> m_page_pool;                   // Cell slope bounds of every built page, 'PageCells' squared per page, rows along +Y.
		std::vector<uint32_t> m_page_blob;                // Page hash table and pool in the layout read by gpu_world_contacts.hlsl.
		std::future<PageBuild> m_page_build;              // The running or unclaimed page build, if any. Declared after 'm_surface', which it reads.
		std::vector<Range> m_ranges;
		std::vector<Instance> m_instances;
		std::vector<GpuDriftClampRange> m_clamp_ranges; // Instance range of every uploaded body, indexed by body. Each body's instances are consecutive.
		std::vector<uint32_t> m_body_order;               // Order in which Upload emits bodies' instances: awake bodies first, then sleepers by island.
		std::vector<Shape const*> m_sources;
		// First leaf range per mode and a mark for retirement during the next Upload.
		struct PlannedVariant
		{
			std::array<uint32_t, 2> m_first;
			bool m_live = false;
		};
		std::unordered_map<uint64_t, PlannedVariant> m_planned; // Keyed by packed root and instance scale.
		// One owned content key per distinct prototype leaf; sampling variants reference its ID without copying its geometry.
		struct GeometryId
		{
			uint64_t m_id, m_generation;
		};
		std::unordered_map<std::string, GeometryId> m_geometry_keys;
		uint64_t m_next_geometry_id = 0;
		std::unordered_map<std::string, CachedPlan> m_plan_cache; // Primitive plans keyed by plan-relevant shape content and sample request (see PlanFor).
		// The plan key that a request key (see RequestKey) resolves to, so a lookup of a known request does not rebuild its plan to find the key.
		struct RequestPlan
		{
			std::string m_plan_key;
			uint64_t m_generation;
		};
		std::unordered_map<std::string, RequestPlan> m_request_keys;
		size_t m_retired_variants = 0;                             // Variants dropped from 'm_planned' since the last full replan; their streams are orphaned until it.
		uint64_t m_plan_generation = 0;                            // Incremented on every full replan; entries not used by the latest one are dropped.
		uint64_t m_layout = 0;                                     // ShapeCache layout that the packed-index plan state matches, or zero for none.
		size_t m_shape_count = 0;                                  // Packed shape slots that the plan state covers within 'm_layout'.
		size_t m_uploaded_patch_count = 0;                         // Leading elements of 'm_patches' that the GPU patch buffer already holds.
		std::vector<Batch> m_batches[2];                           // This frame's instance batches for terrain (0) and cylinder (1), each in instance order.
		uint32_t m_candidate_budget = DefaultCandidateBudget;      // Candidate slots a batch may claim before the next batch starts.
		bool m_cull_terrain = true;                                // Cull terrain cull units before sampling; false samples every block (see EngineConfig::terrain_block_culling). Leaves too large for one survivor dispatch are always sampled exhaustively.
		terrain::landscape::shared::BaselineLocalRecipe m_local_recipe_host; // Single-precision terrain recipe, prepared at construction and uploaded on first use.
		std::vector<uint32_t> m_local_decals_host; // Single-precision terrain decal blob in the same frame as 'm_local_recipe_host', uploaded with it.
		std::vector<uint32_t> m_local_exclusions_host; // Single-precision terrain exclusion blob in the same frame, uploaded with it.
		D3DPtr<ID3D12Resource> m_recipe, m_local_recipe, m_local_decals, m_local_exclusions, m_plans, m_patch_buffer, m_instance_buffer, m_status, m_candidates;
		D3DPtr<ID3D12Resource> m_candidate_masks;    // RWStructuredBuffer<uint>, two valid-mask words per 64 candidate slots.
		D3DPtr<ID3D12Resource> m_block_buffer;       // StructuredBuffer<WorldBlockBound>, the GPU copy of 'm_block_bounds'.
		D3DPtr<ID3D12Resource> m_page_buffer;        // ByteAddressBuffer, the GPU copy of 'm_page_blob'.
		D3DPtr<ID3D12Resource> m_cull_args;          // Indirect dispatch arguments, one set per terrain batch, counting that batch's surviving cull units.
		D3DPtr<ID3D12Resource> m_survivors;          // Surviving terrain cull units of the current batch, as 'chunk * 2 + half' within the batch.
		D3DPtr<ID3D12Resource> m_clamp_range_buffer; // StructuredBuffer<GpuDriftClampRange>, one per uploaded body.
		D3DPtr<ID3D12Resource> m_clamps;             // RWStructuredBuffer<GpuDriftClampPlane>, 'DriftClampSlotsPerInstance' per instance.
		D3DPtr<ID3D12QueryHeap> m_queries;
		D3DPtr<ID3D12Resource> m_query_readback;
		uint32_t m_query_capacity = 0, m_query_count = 0;
		uint64_t m_frequency = 0;

		// Validate and own independent world sources. 'pipeline' must outlive this object. Each body is sampled against the terrain with a request
		// from 'terrain' and against the boundary with a request from its own policy, both scaled by the size of the body's whole shape.
		// Terrain is sampled in single precision over the surface's whole supported range, so construction throws out_of_range when a terrain octave's
		// lattice cells over that range do not fit in 30 bits (see BaselineSurface::LocalRecipe). Reduce the supported range or lengthen the shortest wavelength.
		GpuWorldContacts(Gpu& gpu, GpuWorldContactPipeline& pipeline, std::optional<terrain::landscape::BaselineSurface> surface, surface::SamplePolicy const& terrain, std::optional<CylindricalBoundaryConfig> boundary = {});
		GpuWorldContacts(GpuWorldContacts&&) = delete;

		// Invalidate shape-indexed plans after the engine has retired their GPU work.
		void Reset();

		// Prepare immutable plans on first dynamic use and upload this frame's participating instances.
		// A body takes part only when its collision filter passes against the world's 'world_layer' and 'world_mask' (see CollisionFilterPasses).
		void Upload(GpuJob& job, ShapeCache const& shapes, std::span<GpuRigidBody const> bodies, int substeps, uint32_t world_layer, uint32_t world_mask);

		// Append world constraints for awake or disturbed bodies and update the ordinary contact stream's indirect dispatch.
		// Also replace every instance's drift clamps (see DriftClamps). 'dt' is the duration (seconds) of the next integration drift;
		// clear samples that can cross the surface within it produce drift clamps. Zero 'dt' clears every drift clamp.
		void Collide(GpuJob& job, float dt, int endpoint, int max_contacts, bool sleeping_enabled, int island_count, ID3D12Resource* sleep_islands,
			ID3D12Resource* bodies, ID3D12Resource* shapes, ID3D12Resource* contacts, ID3D12Resource* counters, ID3D12Resource* dispatch);

		// Replace every instance's drift clamps for an integration drift of 'dt' seconds from the current poses, without appending contacts.
		// Use this when the next integration is not preceded by Collide, such as the first substep of a frame.
		void RefreshDriftClamps(GpuJob& job, float dt, int endpoint, int max_contacts, bool sleeping_enabled, int island_count, ID3D12Resource* sleep_islands,
			ID3D12Resource* bodies, ID3D12Resource* shapes, ID3D12Resource* contacts, ID3D12Resource* counters);

		// Drift-clamp planes and per-body instance ranges for integration. Valid after Upload and a later Collide or RefreshDriftClamps
		// in the same frame; the ranges cover the first 'DriftClampBodyCount' bodies.
		ID3D12Resource* DriftClamps();
		ID3D12Resource* DriftClampRanges();
		int DriftClampBodyCount() const;

		// Bit 0 is set when the terrain writes drift clamps and bit 1 when the cylinder does. Integration must ignore the slots of other modes.
		uint32_t DriftClampModes() const;

		// Record status and timestamp readbacks without submitting or waiting.
		ReadbackAlloc Readback(GpuJob& job);

		// Return terrain queue time only after this frame's submitted work has completed.
		double GpuTimeMs() const;

		// Return the plan and block bounds for a primitive leaf built from 'request', building them only when no leaf with the same geometry has them.
		CachedPlan& PlanFor(Shape const& shape, surface::SampleRequest const& request);

		// Return the ID of the plan-relevant content of one primitive, interning it on first use. Identical geometry shares one ID.
		uint64_t GeometryKey(Shape const& shape);

		// Identify the density of one primitive without copying its topology into every sampling variant's key.
		static std::string PlanKey(uint64_t geometry_id, surface::Plan const& plan);

		// Identify one plan request: a primitive's geometry and the sampling request applied to it.
		static std::string RequestKey(uint64_t geometry_id, surface::SampleRequest const& request);

		// Build, in parallel, every plan that this frame's Upload of 'bodies' will request but the cache lacks. The resulting cache is the same as
		// when Upload builds the plans one at a time. Must be called after Upload has prepared the shape slots for the current layout.
		void PrebuildPlans(std::span<GpuRigidBody const> bodies, uint32_t world_layer, uint32_t world_mask);

		// Add the pages requested by the previous call, then request the missing pages near this frame's terrain leaves. Uploads the page blob
		// when it changes. A cell without a page is never culled, so a page arriving a frame later changes only the work, not the contacts.
		void UpdatePages(GpuJob& job, ShapeCache const& shapes, std::span<GpuRigidBody const> bodies);

		// Record one surface-contact dispatch using the current poses and cached sampled streams. A null 'dispatch' refreshes only the drift clamps.
		void Dispatch(GpuJob& job, int mode, float dt, int endpoint, int max_contacts, bool sleeping_enabled, int island_count, ID3D12Resource* sleep_islands,
			ID3D12Resource* bodies, ID3D12Resource* shapes, ID3D12Resource* contacts, ID3D12Resource* counters, ID3D12Resource* dispatch);
	};
}
