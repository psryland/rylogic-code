//*********************************************
// Physics Engine
//  Copyright (C) Rylogic Ltd 2026
//*********************************************
#pragma once
#include "pr/physics/integrator/engine_water.h"
#include "pr/physics/buoyancy/buoyancy_sampler.h"
#include "pr/physics/surface/surface_sampling.h"
#include "src/utility/gpu.h"

namespace pr::physics
{
	// Sampled water forces for the engine's dynamic shaped bodies and articulation links. See WaterConfig for the force model.
	// Water reads the engine's resident collision shapes. Only sampling plans and visibility masks are water-specific.
	// Once per frame the host selects the hulls that may touch the water and stages their headers and local water elements. Each internal
	// substep then evaluates every selected hull's surface cells on the GPU from the hull's current pose, so the forces follow the body between
	// substeps. A bound wind field adds a single velocity lookup per body per frame, including dry bodies.
	struct GpuWater
	{
		// Identifies a body or articulation link for diagnostics: the rigid body with link -1, or the articulation and link index.
		struct HullKey
		{
			void const* m_owner;
			int m_link;

			friend bool operator ==(HullKey const&, HullKey const&) = default;
		};
		struct HullKeyHash
		{
			size_t operator()(HullKey const& key) const noexcept
			{
				return std::hash<void const*>{}(key.m_owner) ^ (std::hash<int>{}(key.m_link) * 0x9e3779b97f4a7c15ULL);
			}
		};

		// The state of one body or articulation link needed to select and stage it.
		struct Hull
		{
			// The collision shape that bounds the displaced water. Must outlive the step.
			collision::Shape const* m_shape;

			// Length of one prototype unit in physical body space.
			float m_shape_scale;

			// World-space bounds of the shape, centre of mass, and linear speed of the centre of mass.
			BBox m_bbox_ws;
			v4 m_com_ws;
			float m_speed;

			// Magnitude of the gravity acting on the body (m/s^2). It only bounds how far the body can move towards the water in a frame;
			// the water forces use the water's own gravity (see WaterConfig::m_gravity).
			float m_fall_acceleration;

			// Index of the hull's body in the GPU body buffer.
			int m_step_index;

			HullKey m_key;

			// Wind-only hulls: they receive air drag but never water samples. Sleepers stay out of the water because 'WakeInSurfaceBand'
			// has already woken any sleeper the water can reach, and the packed force of a sleeper omits gravity. 			Sleepers wholly under water get no air drag,
						// unless a water exclusion volume may open an air pocket around them.
			// Sleeping articulation links receive no drag either; they only test whether the wind should wake their tree (see 'WindWakes').
			// They must follow all other hulls in the list given to 'BeginFrame'.
			bool m_ignore_water = false;
			bool m_sleeping = false;
		};

		// Per-primitive cumulative surface counts, compact patch range, half of the largest cell height (for the dry early-out), and the first word of the
		// primitive's sample visibility mask in the resident mask array (see buoyancy::HullPrimitivePlan). Mirrors HLSL BuoySurfPrimRecord.
		struct PrimRecord
		{
			int m_sample_end;
			int m_patch_begin;
			int m_patch_count;
			float m_half_cell_height;
			int m_visible_base;
		};
		static_assert(sizeof(PrimRecord) == 20);

		// A grow-only GPU copy of a host array. Entries from 'm_uploaded' onwards are uploaded at the next sync, so an entry changed in place
		// lowers 'm_uploaded' to its index.
		template <typename T>
		struct ResidentArray
		{
			std::vector<T> m_cpu;
			D3DPtr<ID3D12Resource> m_res;
			int m_capacity = 0;
			int m_uploaded = 0;
		};

		// Sampling variant of an immutable hull: the same shape can need different lattices at different physical sizes.
		using PlanKey = std::pair<collision::Shape const*, float>;

		// Values used to stage the hulls that share a sampling variant. Only the sample records depend on the variant.
		struct CompositeShape
		{
			// The variant's block of plan records and its total sample count, in collision leaf order.
			int m_prim_base = 0;
			int m_prim_count = 0;
			int m_total_surface_samples = 0;

			// Half of the largest surface cell height over the whole hull. A surface cell is partly wet while its sample is less than this far above
			// the surface, so the hull is only certainly dry when its lowest point is this far above the water.
			float m_max_half_cell_height = 0.0f;

			// Scale-relative slack for the host-side dry cull.
			float m_eps = 0.0f;
			bool m_live = false; // Marked while selecting the current frame's wet variants.
		};

		// A shape's data and geometry built from the shape alone, before its geometry is placed in the resident arrays.
		struct PreparedShape
		{
			// The per-shape values. The block offsets are set when the geometry is appended.
			CompositeShape m_data;

			// Surface plans in collision leaf order, and the half height of each primitive's largest surface cell.
			std::vector<buoyancy::HullPrimitivePlan> m_plans;
			std::vector<float> m_half_cell_heights;

			// The total patches over all plans.
			size_t m_patch_count = 0;
		};

		// A hull selected for this frame's GPU work.
		struct ActiveHull
		{
			int m_step_index;
			CompositeShape const* m_shape;
			int m_element_base;
			int m_element_count;
			float m_water_max_height;
			int m_group_base;
			int m_group_count;
			HullKey m_key;
			int m_wind_index;
		};

		Gpu& m_gpu;
		WaterConfig m_config;

		// The lowest and highest still-water levels since sleeping objects were last tested against the surface band.
		// Both equal the current level when the level has not moved.
		double m_level_sweep_lo;
		double m_level_sweep_hi;

		ComputeStep m_project_step;
		ComputeStep m_wind_step;
		WindField m_wind = {};
		GpuAddress m_wind_indices = nullptr;
		D3DPtr<ID3D12Resource> m_body_wind;
		int m_wind_capacity = 0;
		int m_wind_count = 0;
		bool m_sample_wind = false;

		// Speed change per half substep at which wind wakes a sleeping articulation. Set with the wind field before 'BeginFrame'.
		float m_wake_speed = 0.0f;

		// The first wind entry that is a sleeping articulation link, the keys of those links, their final wake flags, and the articulations
		// that the last completed step found should wake.
		int m_wake_begin = 0;
		std::vector<HullKey> m_wake_keys;
		ReadbackAlloc m_wake_readback;
		std::vector<Articulation const*> m_wind_wakes;
		ComputeStep m_surface_step;
		ComputeStep m_reduce_step;

		// Shape-derived data keyed by the caller-owned shape. Entries are removed before their shape is destroyed (see Engine::ForgetShape), and all are
		// cleared whenever caller shapes may have changed or been destroyed (see Engine::ResetCaches).
		std::map<PlanKey, CompositeShape> m_shapes;

		// The sample plans of every cached variant, resident on the GPU. Each is appended once when it is first built, with its patch and
		// visibility-mask offsets already rebased into these arrays, so frames only upload the per-hull headers and water elements. A forgotten
		// shape's blocks are erased and later entries move down (see ForgetShape), so the arrays hold only the shapes in 'm_shapes'.
		ResidentArray<uint32_t> m_visible;
		ResidentArray<PrimRecord> m_records;
		ResidentArray<surface::SurfacePatch> m_patches;

		// This frame's selected hulls and their local water elements.
		std::vector<ActiveHull> m_active;
		std::vector<terrain::water::WaterFieldElement> m_elements;

		// The total number of sample groups over all active hulls, and the width of the 2D grid they are dispatched as.
		int m_group_count;
		int m_dispatch_width;

		// Upload addresses of the frame's per-hull inputs and of the hull index of each sample group. Upload memory stays valid for the whole
		// recorded frame, so every substep reuses them.
		GpuAddress m_elements_addr;
		GpuAddress m_headers_addr;
		GpuAddress m_group_hulls_addr;

		// Upload addresses of the frame's static and dynamic water exclusion blobs.
		GpuAddress m_exclusions_static_addr;
		GpuAddress m_exclusions_dynamic_addr;
		ResidentArray<uint32_t> m_body_masks;

		// Packed mask ownership and the sampling lattice that determines each body's dry sample bits.
		struct MaskKey
		{
			int m_index;
			uint64_t m_revision;
			PlanKey m_plan;
			friend bool operator ==(MaskKey const&, MaskKey const&) = default;
		};
		std::vector<MaskKey> m_mask_keys;
		std::vector<MaskKey> m_next_keys;
		float m_mask_reach = 0;

		// Grow-only outputs of the sample and reduce passes.
		D3DPtr<ID3D12Resource> m_r_partials;
		D3DPtr<ID3D12Resource> m_r_diagnostics;
		int m_partial_capacity;
		int m_diagnostic_capacity;

		// Diagnostics recorded in the final substep, and the values published by the last completed step.
		ReadbackAlloc m_pending_readback;
		std::vector<HullKey> m_pending_keys;
		pr::vector_hash_map<HullKey, WaterDiagnostics, HullKeyHash> m_diagnostics;

		// GPU timestamps around each substep's water dispatches, and the GPU time they measured in the last completed step (ms).
		// This is queue time, so it excludes host recording and waiting.
		D3DPtr<ID3D12QueryHeap> m_queries;
		D3DPtr<ID3D12Resource> m_query_readback;
		int m_query_capacity;
		int m_query_count;
		uint64_t m_frequency;
		double m_gpu_ms;

		// Compile the water pipelines. 'shader_cache' is optional; when given, compiled kernels are reused across runs.
		GpuWater(Gpu& gpu, WaterConfig config, IShaderCache* shader_cache);

		// Replace the water parameters. Cached shape data is rebuilt when the surface spacing changes.
		// A change of still-water level widens the band that the next 'WakeInSurfaceBand' tests by the levels passed through.
		void Config(WaterConfig config);

		// Forget all cached shape data and diagnostics. Call when caller-owned shapes may have changed or been destroyed.
		void Reset();

		// Forget the cached data of 'shape' before its caller destroys it. Shapes not in the cache need nothing. Other cached shapes stay
		// valid; entries after the removed geometry are uploaded again at the next sync. Call only between steps.
		void ForgetShape(collision::Shape const& shape);

		// Reclassify the samples of 'shape' against its owner's cavity after its shape-to-root transform changed. Call only between steps.
		void RefreshShapeTransform(collision::Shape const& shape);

		// One body-local spatial index, the packed rigid body that supplies its pose, and the world position of that body's origin this frame.
		struct BodyMask
		{
			int m_index;
			std::span<std::byte const> m_blob;
			uint64_t m_revision;
			v4 m_origin_ws;
		};

		// Frame scratch. The engine fills the packed inputs before BeginFrame, which borrows them until it finishes staging.
		std::vector<Hull> m_hulls;
		std::vector<BodyMask> m_owners;
		std::vector<Hull const*> m_wet;

		// Select the hulls that may be wet during a frame of 'elapsed_s' seconds and stage their inputs for each of its 'substeps' substeps.
		// 'exclusions_static' and 'exclusions_dynamic' are the water exclusion blobs around the world origin (see geometry::ExclusionSet::Local).
		void BeginFrame(GpuJob& job, std::span<Hull const> hulls, float elapsed_s, int substeps, std::span<std::byte const> exclusions_static, std::span<std::byte const> exclusions_dynamic, std::span<BodyMask const> masks);

		// Record one substep's force evaluation into the body force accumulators. Must run after every other force has been accumulated,
		// because the implicit response treats them as part of the body's load. Dry frames need only the optional wind pass.
		void Apply(GpuJob& job, GpuIntegrator& integrator, GpuSortAndSweep& broadphase, int axis, ID3D12Resource* shapes, float dt, double time_s, bool final_substep);

		// Publish the diagnostics and GPU time read back by the completed step.
		void CompleteStep();

		// Return the GPU time of the water dispatches in the last completed step (ms). Zero for dry frames.
		double GpuTimeMs() const
		{
			return m_gpu_ms;
		}

		// Return the diagnostics of a hull from the last completed step, or null when the hull was not evaluated (dry, asleep, or diagnostics off).
		WaterDiagnostics const* Diagnostics(HullKey key) const;

		// Return the sleeping articulations whose wind impulse in the last completed step exceeded the wake speed. The caller wakes them.
		std::span<Articulation const* const> WindWakes() const
		{
			return m_wind_wakes;
		}

		// Wake sleeping bodies and articulations whose bounds overlap the band of heights that the moving surface can reach under them,
		// including the still-water levels passed through since the last call with nonempty input. Does nothing for a flat field whose level has not moved.
		void WakeInSurfaceBand(std::span<RigidBody* const> bodies, std::span<Articulation* const> articulations);

		// Make the water hull of a rigid body. Returns false when the body cannot receive water forces (static, asleep, or shapeless).
		static bool MakeHull(RigidBody const& body, int step_index, Hull& hull, bool wind = false);

		// Make the water hull of an articulation link. Returns false when the link has no shape. A sleeping tree's links are wind-only (see 'Hull').
		static bool MakeHull(Articulation const& articulation, LinkHandle link, int step_index, Hull& hull);

		// Return true when any point of 'hull' might be below the surface of 'field' during the next 'elapsed_s' seconds.
		static bool MayBeWet(Hull const& hull, terrain::water::WaterField const& field, float elapsed_s);

	private:

		// Prepare missing densities in parallel and retire unused variants. New lattices are appended in first-use order.
		void CacheShapes(std::span<Hull const* const> hulls);

		// Build the data and geometry of 'shape' with 'policy'. Depends only on its arguments, so it can run concurrently for different shapes.
		static PreparedShape PrepareShape(PlanKey key, surface::SamplePolicy const& policy);

		// Remove unreferenced lattice blocks and rebase surviving variants in their original resident order.
		void CompactPlans();

		// Forget every cached shape and its resident geometry. The GPU buffers are kept for reuse.
		void ClearShapes();

		// Upload the entries of 'arr' added since its last sync, replacing its GPU buffer when it is too small.
		template <typename T>
		void SyncResident(GpuJob& job, ResidentArray<T>& arr, std::string_view name);

		// Ensure the partials and diagnostics buffers can hold this frame's output.
		void EnsureGpuCapacity(GpuJob& job, int partial_capacity, int diagnostic_capacity);
	};
}
