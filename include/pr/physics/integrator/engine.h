//*********************************************
// Physics Engine
//  Copyright (C) Rylogic Ltd 2016
//*********************************************
#pragma once
#include "pr/physics/forward.h"
#include "pr/physics/collision/contact.h"
#include "pr/physics/integrator/engine_config.h"
#include "pr/physics/integrator/engine_diagnostics.h"
#include "pr/physics/integrator/engine_water.h"
#include "pr/physics/surface/forward.h"
#include "pr/physics/surface/cylindrical_boundary.h"
#include "pr/physics/terrain/landscape/baseline_surface.h"

namespace pr::physics
{
	struct Engine
	{
		// Notes:
		//  - The engine does not own bodies or articulations. The caller must keep them alive and
		//    unchanged until each BeginStep call is paired with CompleteStep or a successful TryClose.
		//  - The engine does not have a universal gravity setting, Gravity should be applied
		//    as a force to bodies each frame before calling Step().
		//  - Collision resolution and 'sleeping objects' require a concept of "down" however,
		//    even if it is a zero vector.
		//  - Only supporting step on the GPU, if you want a CPU step, use HLSL interop.

		// Timing and GPU-boundary counts collected for the most recent submitted frame.
		struct StepProfile
		{
			double m_new_frame_ms = 0;
			double m_pack_ms = 0;
			double m_constraint_pack_ms = 0;
			double m_articulation_pack_ms = 0;
			double m_upload_ms = 0;
			double m_constraint_upload_ms = 0;
			double m_articulation_upload_ms = 0;
			double m_external_forces_ms = 0;
			double m_integrate_ms = 0;
			double m_articulation_integrate_ms = 0;
			double m_sleepwake_ms = 0;
			double m_broadphase_ms = 0;
			double m_collide_ms = 0;
			double m_terrain_gpu_ms = 0; // GPU timestamp sum across terrain substeps; other timings measure host work/waits.
			int m_terrain_cull_units_tested = 0; // Terrain 32-sample cull units tested by the cull stage, summed across substeps.
			int m_terrain_cull_units_culled = 0; // Tested cull units proven out of reach of the terrain, whose samples were skipped.
			double m_water_gpu_ms = 0; // GPU timestamp sum across water substeps.
			double m_resolve_ms = 0;
			double m_selective_ms = 0;
			int m_selective_refresh_pass_count = 0; // Recorded across all internal substeps.
			double m_sleepupdate_ms = 0;
			double m_readback_ms = 0;
			double m_gpu_run_ms = 0;
			double m_gpu_prepare_ms = 0;
			double m_gpu_execute_ms = 0;
			double m_gpu_wait_ms = 0; // Host time blocked on the step's GPU work. Other host timings need PR_PHYSICS_PROFILE or PR_PHYSICS_TRACE.
			double m_gpu_reset_ms = 0;
			double m_unpack_ms = 0;
			double m_readback_access_ms = 0;
			double m_body_readback_copy_ms = 0;
			double m_contact_readback_copy_ms = 0;
			double m_collision_events_ms = 0;
			double m_sleep_island_unpack_ms = 0;
			double m_body_unpack_ms = 0;
			double m_articulation_unpack_ms = 0;
			int m_substep_count = 0;
			int m_submission_count = 0;
			int m_flush_count = 0; // Submitted prefixes covered by the final submission's completion handle.
			int m_wait_count = 0;
			int m_readback_copy_count = 0;
		};
		// Peak collision demand and bounded event-queue status across one submitted frame.
		struct CollisionStats
		{
			int m_pair_count = 0;
			int m_contact_count = 0;
			int m_max_pairs = 0;
			int m_max_contacts = 0;
			int m_event_count = 0;
			int m_event_capacity = 0;
			int m_pair_limit_substep = -1;
			int m_contact_limit_substep = -1;
			int m_event_overflow_substep = -1;

			// Peak number of solver contacts retained by any internal substep.
			int LastContactCount() const
			{
				return std::min(m_contact_count, m_max_contacts);
			}
			bool PairLimitReached() const
			{
				return m_max_pairs != 0 && m_pair_count >= m_max_pairs;
			}
			bool PairLimitExceeded() const
			{
				return m_max_pairs != 0 && m_pair_count > m_max_pairs;
			}
			bool ContactLimitReached() const
			{
				return m_max_contacts != 0 && m_contact_count >= m_max_contacts;
			}
			bool ContactLimitExceeded() const
			{
				return m_max_contacts != 0 && m_contact_count > m_max_contacts;
			}
			bool EventLimitReached() const
			{
				return m_event_overflow_substep >= 0;
			}
		};
		// GPU command-recording context for one pre-integration internal substep.
		struct ExternalForceArgs
		{
			GpuJob& m_job;
			ID3D12Resource* m_bodies;
			int m_body_count;
			int m_rigid_body_count;
			float m_dt;
			double m_time_s;
			int m_substep_index;
			int m_substep_count;
		};

		// An unordered pair of rigid bodies that never make contacts with each other.
		struct CollisionIgnorePair
		{
			RigidBody const* m_body_a;
			RigidBody const* m_body_b;
		};

		// Complete input for one submitted frame. Intermediate substeps remain GPU-resident and do not permit CPU state inspection.
		// 'm_collision_ignore_pairs' may name bodies that are not in 'm_bodies'; those pairs have no effect for this frame.
		struct StepInput
		{
			std::span<RigidBody*> m_bodies;
			std::span<Articulation*> m_articulations;
			ConstraintSet const* m_constraints = nullptr;
			std::span<CollisionIgnorePair const> m_collision_ignore_pairs;
			float m_elapsed_seconds = 0.0f;
			int m_substep_count = 1;
			double m_time_s = 0.0;
		};

	private:
		// Internal diagnostics use the engine's own queue and scratch lifetime, without extending the public step contract.
		friend struct StepTrace;

		// Caller-owned simulation objects and GPU output that remain live between BeginStep and CompleteStep.
		struct PendingStep
		{
			// Expected packed ranges bind each compact readback record to one stable caller-owned articulation.
			struct ArticulationOutputRange
			{
				uint64_t m_identity = 0;
				int m_position_offset = 0;
				int m_position_count = 0;
				int m_velocity_offset = 0;
				int m_velocity_count = 0;
				int m_proxy_body_offset = 0;
				int m_link_count = 0;
			};

			std::vector<RigidBody*> m_bodies;
			std::vector<Articulation*> m_articulations;
			std::vector<Articulation*> m_sleep_rollback;
			std::vector<ArticulationOutputRange> m_articulation_ranges;
			ConstraintSet const* m_constraints;
			uint64_t m_constraint_topology_revision;
			uint64_t m_constraint_parameter_revision;
			std::unique_ptr<GpuBuffers, Deleter<GpuBuffers>> m_buffers;
			GpuJob::RunHandle m_run;
			float m_substep_seconds = 0.0f;
			float m_elapsed_seconds = 0.0f;
			bool m_active = false;
			bool m_submitted = false;

			PendingStep();

			// Replace the staged body list with pointers to a range of caller-owned rigid bodies.
			void AssignBodies(RigidBodyRange auto&& bodies)
			{
				m_bodies.clear();
				m_bodies.reserve(static_cast<std::size_t>(std::ranges::distance(bodies)) + 1);
				for (auto& body : bodies)
					m_bodies.push_back(&body);
			}

			// Start tracking a begin/complete step pair using stable copies of every caller-owned object pointer.
			void Begin(std::span<RigidBody*> bodies, std::span<Articulation*> articulations, ConstraintSet const* constraints, float substep_seconds, float elapsed_seconds, bool sleeping_enabled, pr::vector_hash_map<uint64_t, int>& tree_indices);

			// Restore trees that were asleep before a frame whose CPU-visible result is rejected.
			void RestoreRejectedSleepState();

			// Clear all per-step state once the GPU result has been consumed.
			void Clear();
		};

		// Engine configuration parameters.
		EngineConfig m_config;

		// Optional caller-owned cache of compiled kernels for lazily created pipelines. It must outlive the engine.
		IShaderCache* m_shader_cache;

		// Keep the bound buffer alive through GPU queue teardown, even with an outstanding step.
		D3DPtr<ID3D12Resource> m_wind_resource;
		WindField m_wind_field;

		// GPU device and command queue wrapper, shared by the integrator and collision detector.
		GpuPtr m_gpu;

		// GPU integrator
		GpuIntegratorPtr m_gpu_integrator;

		// GPU sleep/wake management
		GpuSleepManagerPtr m_gpu_sleep_manager;

		// GPU broadphase
		GpuSortAndSweepPtr m_gpu_sort_and_sweep;

		// GPU collision detector
		GpuCollisionDetectorPtr m_gpu_collision_detector;

		// Lazily created world-contact kernels, kept while the world sources are replaced or removed so a replacement does not recompile them.
		std::unique_ptr<struct GpuWorldContactPipeline, Deleter<struct GpuWorldContactPipeline>> m_gpu_world_contact_pipeline;

		// Return the world-contact kernels, creating them on first use.
		GpuWorldContactPipeline& WorldContactPipeline();

		// Owned sampled world surfaces and deferred wake request for the next nonempty frame.
		std::unique_ptr<struct GpuWorldContacts, Deleter<struct GpuWorldContacts>> m_gpu_world_contacts;
		bool m_world_surfaces_changed = false;

		// Install 'replacement' (possibly null) as the world sources, retire contact impulses that refer to the previous world geometry, and request
		// a wake when any world source is added, removed or replaced. Shape-derived caches, such as the shape cache and water hull plans, are kept.
		void ReplaceWorldContacts(std::unique_ptr<struct GpuWorldContacts, Deleter<struct GpuWorldContacts>> replacement);

		// Lazily created water pipeline, retained while water is disabled so re-enabling it does not recompile.
		std::unique_ptr<struct GpuWater, Deleter<struct GpuWater>> m_gpu_water;
		bool m_water_active = false;
		// Water-only support changes do not wake bodies that ignore water.
		bool m_water_surfaces_changed = false;

		// One set of water exclusion volumes and its single-precision blob around the world origin. 'm_staging' validates a replacement so a
		// rejected one leaves the current set unchanged; the two sets swap on success, so repeated updates reuse both sets' storage.
		struct WaterExclusionState
		{
			geometry::ExclusionSet m_set;
			geometry::ExclusionSet m_staging;
			std::vector<geometry::ExclusionVolume> m_filtered;
			std::vector<std::byte> m_blob;
		};

		// Static and dynamic water exclusion volumes. They are independent of the water configuration, so they persist across water replacement.
		WaterExclusionState m_water_exclusions_static;
		WaterExclusionState m_water_exclusions_dynamic;

		// Local geometry persists between steps. Body indices are valid only for the current packed frame.
		struct BodyWaterMask
		{
			// Geometry has a unique revision even when a replacement reuses the same body and allocation.
			uint64_t m_revision;
			geometry::ExclusionSet m_set;
			std::vector<std::byte> m_blob;
			m4x4 m_previous;
		};
		std::unordered_map<RigidBody const*, BodyWaterMask> m_body_water_exclusions;
		uint64_t m_mask_revision = 0;

		// World region where dynamic water exclusions changed since sleeping bodies were last tested against it, or empty bounds when none did.
		geometry::ExclusionBounds m_dynamic_water_wake = {.m_min = {1, 1, 1}, .m_max = {-1, -1, -1}};

		// Replace the volumes of 'state' with the water-excluding members of 'volumes'. Throws invalid_argument and keeps 'state' unchanged on failure.
		static void AssignWaterExclusions(WaterExclusionState& state, std::span<geometry::ExclusionVolume const> volumes);

		// Wake sleeping bodies and articulations that overlap the region where dynamic water exclusions changed, or will sweep through during the
		// next 'elapsed_seconds' at their owners' current velocities, then clear that region.
		void WakeInDynamicWaterExclusions(std::span<RigidBody* const> bodies, std::span<Articulation* const> articulations, float elapsed_seconds);

		// GPU collision resolver
		GpuResolverPtr m_gpu_resolver;

		// Lazily created GPU persistent-constraint solver.
		GpuConstraintSolverPtr m_gpu_constraint_solver;

		// Lazily created articulation-coupled constraint orchestration and transaction lanes.
		GpuCoupledConstraintSolverPtr m_gpu_coupled_constraint_solver;

		// Lazily created transient whole-tree contact response lane.
		GpuCoupledContactSolverPtr m_gpu_coupled_contact_solver;

		// Lazily created shared articulation dynamics resources.
		GpuArticulationForceAbaPtr m_gpu_articulation_force_aba;

		// Lazily created hidden link-proxy force and kinematics lane.
		GpuArticulationLinkProxiesPtr m_gpu_articulation_link_proxies;

		// Lazily created fused pure-tree midpoint integration lane.
		GpuArticulationMidpointPtr m_gpu_articulation_midpoint;

		// Gathered frame output and bounded substep event queue.
		GpuFrameOutputPtr m_gpu_frame_output;

		// GPU resolver for compact selective-refresh work sets
		GpuResolverPtr m_gpu_selective_resolver;

		// GPU selective contact refresher
		GpuSelectiveRefresherPtr m_gpu_selective_refresher;

		// Material map for looking up combined material properties during collision resolution.
		MaterialMapPtr m_materials;

		// Buffers for preparing GPU data
		CachePtr m_cache;

		// State for a BeginStep/CompleteStep pair.
		PendingStep m_pending_step;
		bool m_constraints_active;
		bool m_coupled_constraints_active;
		bool m_coupled_contacts_active;
		int m_selective_refresh_hold_steps = 0;
		int m_selective_refresh_previous_contact_count = 0;

		// Peak contact count of the previous completed step, or int max when no step has completed since the last reset. Chooses the contact colour-sweep form.
		int m_colour_sweep_contact_estimate = std::numeric_limits<int>::max();

		// Diagnostics
		StepProfile m_last_step_profile;
		CollisionStats m_last_collision_stats;
		EngineFeatureStats m_last_feature_stats;
		
		friend struct DbgPhysics;

		// Submit one frame containing optional rigid bodies, pure-tree articulations, and persistent constraints.
		void BeginStepInternal(StepInput const& input);

	public:

		// Create an engine with independent GPU ownership, or borrow a matching device and compute queue from a longer-lived host.
		explicit Engine(EngineConfig const& config = {}, IShaderCache* shader_cache = nullptr, ID3D12Device4* existing_device = nullptr, ID3D12CommandQueue* existing_queue = nullptr);

		// Engine configuration in use by this instance.
		EngineConfig const& Config() const;
		void Config(EngineConfig const& config);

		// Replace or disable the owned static terrain between completed frames. Each body is sampled against it with a request from 'policy' (see
		// surface::SamplePolicy); the default samples every body at the shared default spacing.
		void Terrain(std::optional<terrain::landscape::BaselineSurface> surface, surface::SamplePolicy const& policy = {});

		// Replace the decals on the owned terrain between completed frames, keeping its recipe and sample policy. See BaselineSurface::WithDecals.
		// Like a terrain replacement, this wakes sleeping bodies on the next step. Throws if the engine has no terrain.
		void TerrainDecals(std::span<terrain::landscape::TerrainDecal const> decals);

		// Replace the terrain exclusion volumes on the owned terrain between completed frames, keeping its recipe, decals and sample policy.
		// See BaselineSurface::WithExclusions. Like a terrain replacement, this wakes sleeping bodies on the next step. Throws if the engine has no terrain.
		void TerrainExclusions(std::span<geometry::ExclusionVolume const> volumes);

		// Replace or disable an inward-facing, infinite-height cylindrical world boundary between completed frames.
		void CylindricalBoundary(std::optional<CylindricalBoundaryConfig> boundary);

		// Replace or disable the water environment between completed frames. See WaterConfig. Changing its body response or depth correction wakes
		// sleeping bodies that respond to water on the next step; changing only the waves or the still-water level wakes only sleepers that the moving surface can reach.
		void Water(std::optional<WaterConfig> water);

		// Return the active water environment, or null when there is none.
		WaterConfig const* Water() const;

		// Bind or clear wind between completed frames. Configured water applies air drag even to fully dry bodies; without water there is no air pass.
		void SetWindField(WindField const& field)
		{
			// Retain the new resource before releasing the previous binding, which may refer to the same buffer.
			m_wind_resource = D3DPtr<ID3D12Resource>(field.m_resource, true);
			m_wind_field = field;
		}

		// Replace the static water exclusion volumes between completed frames. Only volumes whose mask includes terrain::shared::ExclusionMaskWater are kept.
		// Water inside a volume is absent: body surface cells there are dry, so they get no buoyancy, water drag or added mass (air drag still acts).
		// The volumes persist across Water() replacement and removal. Throws invalid_argument for an invalid volume (see ExclusionSet::Assign) and
		// then keeps the current volumes. A change wakes sleeping bodies that respond to water on the next step.
		void WaterExclusions(std::span<geometry::ExclusionVolume const> volumes);

		// Replace the dynamic water exclusion volumes between completed frames, for volumes that move, such as hulls of boats. This set is separate
		// from the static set, so updating it does not rebuild the static data, and it reuses its storage, so a per-frame update stops allocating once
		// its capacity is reached. Semantics and validation are as for the static set. Only sleeping bodies that respond to water and overlap the old or new volumes wake.
		void DynamicWaterExclusions(std::span<geometry::ExclusionVolume const> volumes);

		// Replace water exclusions in rigid object metres. Submit the owner with every step and clear its volumes before destroying it.
		void BodyWaterExclusions(RigidBody const& body, std::span<geometry::ExclusionVolume const> volumes);

		// Return the static or dynamic water exclusion set.
		geometry::ExclusionSet const& WaterExclusions() const;
		geometry::ExclusionSet const& DynamicWaterExclusions() const;

		// Return true if a world or body-local volume keeps 'point' dry whatever the water surface does there.
		bool WaterExcludes(terrain::v3d point) const noexcept;

		// Return true if 'point' is wet at simulation time 'time_s': below the water surface that buoyancy uses, and not in a water exclusion volume.
		// Throws if the engine has no water.
		bool WaterWet(terrain::v3d point, double time_s) const;

		// Return the water forces applied to a body or articulation link in the final substep of the last completed step. Returns null unless
		// WaterConfig::m_enable_diagnostics is set and the body or link was wet and awake in that step.
		WaterDiagnostics const* WaterDiagnosticsFor(RigidBody const& body) const;
		WaterDiagnostics const* WaterDiagnosticsFor(Articulation const& articulation, LinkHandle link) const;

		// Identify the owned static endpoint used by terrain and boundary contacts; it is not a caller-owned body.
		bool IsWorldContactBody(RigidBody const* body) const;

		// Return the D3D12 device used by the physics compute engine.
		ID3D12Device4* Device() const;

		// Evolve the physics objects forward in time and resolve any collisions.
		void Step(float dt, std::span<RigidBody*> bodies, double time_s = 0.0);

		// Evolve bodies with persistent constraints; every enabled rigid endpoint must occur in 'bodies'.
		void Step(float dt, std::span<RigidBody*> bodies, ConstraintSet const& constraints, double time_s = 0.0);

		// Evolve a complete frame with one GPU wait and readback regardless of the requested internal substep count.
		void Step(StepInput const& input);
		void Step(float dt, RigidBodyRange auto&& bodies, double time_s = 0.0)
		{
			BeginStep(dt, bodies, time_s);
			CompleteStep();
		}
		void Step(float dt, RigidBodyRange auto&& bodies, ConstraintSet const& constraints, double time_s = 0.0)
		{
			BeginStep(dt, bodies, constraints, time_s);
			CompleteStep();
		}

		// Supply a concrete body range for a StepInput while preserving the engine's stable pending-step pointer copy.
		void Step(StepInput input, RigidBodyRange auto&& bodies)
		{
			BeginStep(input, bodies);
			CompleteStep();
		}

		// Begin evolving the physics objects by submitting GPU work without waiting for it to finish.
		void BeginStep(float dt, std::span<RigidBody*> bodies, double time_s = 0.0);

		// Submit constrained work without waiting; every enabled rigid endpoint must occur in 'bodies' until completion.
		void BeginStep(float dt, std::span<RigidBody*> bodies, ConstraintSet const& constraints, double time_s = 0.0);

		// Submit a complete frame without waiting; all input topology and endpoints must remain valid until completion.
		void BeginStep(StepInput const& input);
		void BeginStep(float dt, RigidBodyRange auto&& bodies, double time_s = 0.0)
		{
			if (m_pending_step.m_active)
				throw std::runtime_error("Engine::BeginStep called while a previous step is pending");

			m_pending_step.AssignBodies(bodies);
			BeginStep(dt, std::span{ m_pending_step.m_bodies }, time_s);
		}
		void BeginStep(float dt, RigidBodyRange auto&& bodies, ConstraintSet const& constraints, double time_s = 0.0)
		{
			if (m_pending_step.m_active)
				throw std::runtime_error("Engine::BeginStep called while a previous step is pending");

			m_pending_step.AssignBodies(bodies);
			BeginStep(dt, std::span{ m_pending_step.m_bodies }, constraints, time_s);
		}

		// Supply a concrete body range for a StepInput without exposing a transient pointer container to the caller.
		void BeginStep(StepInput input, RigidBodyRange auto&& bodies)
		{
			if (m_pending_step.m_active)
				throw std::runtime_error("Engine::BeginStep called while a previous step is pending");

			m_pending_step.AssignBodies(bodies);
			input.m_bodies = std::span{ m_pending_step.m_bodies };
			BeginStep(input);
		}

		// Complete a previously-begun step and unpack the GPU results into the caller-owned bodies.
		void CompleteStep();

		// Report whether a submitted or recorded frame still owns pending engine state.
		bool StepPending() const;

		// Permanently stop this engine and retire GPU work without publishing results. S_OK permits destruction; S_FALSE means timeout;
		// a failed HRESULT leaves the engine and pending input lifetimes owned for retry. The caller supplies the millisecond wait budget.
		HRESULT TryClose(DWORD timeout) noexcept;

		// True once closure or a partial GPU-operation failure has stopped further work.
		bool Closing() const;

		// Build missing sleep-island ids for bodies created directly in the sleeping state.
		// Call this after loading/creating sleeping bodies; Step() assumes sleep islands have already been established when needed.
		void UpdateSleepIslands(std::span<RigidBody*> bodies);
		void UpdateSleepIslands(RigidBodyRange auto&& bodies)
		{
			auto body_ptrs = std::vector<RigidBody*>{};
			body_ptrs.reserve(static_cast<std::size_t>(std::ranges::distance(bodies)));
			for (auto& body : bodies)
				body_ptrs.push_back(&body);

			UpdateSleepIslands(body_ptrs);
		}

		// Raised at the end of step, just before object dynamics are updated
		EventHandler<Engine&, std::span<RbContact const>> Collisions;
		
		// Raised after body upload and before integration so subscribers can add GPU-resident forces.
		EventHandler<Engine&, ExternalForceArgs const&> ExternalForces;

		// Raised once for each frame that newly breaks one or more persistent constraints.
		EventHandler<Engine&, std::span<ConstraintBreakEvent const>> ConstraintsBroken;

		// Raised after publication for coupled islands that exhausted bounded backtracking during the frame.
		EventHandler<Engine&, std::span<CoupledConstraintFailureEvent const>> CoupledConstraintFailures;

		// Resolve a stable articulation link to its hidden body index during ExternalForces, or return -1 when its tree is absent.
		int ArticulationLinkStepIndex(ArticulationId articulation_id, LinkHandle link) const;

		// Get/set the physics material properties for a given material ID.
		physics::Material Material(int id) const;
		void Material(physics::Material mat);

		// Drop all internally-cached references to caller-supplied data.
		// Specifically: the shape cache (which keys entries by Shape pointer) is cleared
		// so that any pointers it still holds to caller-owned shapes are forgotten, and
		// the per-frame staging buffers (rb dynamics, contacts, contacts_cpu) are cleared.
		// GPU resources owned by the engine are *not* recreated.
		// Call this whenever the set of Shape objects the engine has previously seen may
		// have been destroyed, e.g. between independent unit-test scenarios that share a
		// single engine via SharedEngine().
		void ResetCaches();

		// Forget cached data derived from 'shape' before the caller destroys it, so a shape later created at the same address is never
		// mistaken for it. No body or articulation may still use the shape. Other cached state, such as warm starts, is kept.
		void ForgetShape(collision::Shape const& shape);

		// Refresh cached data derived from a leaf shape's transform after the caller changed its 'm_s2r' in place.
		// Bodies that use the shape collide with the new placement from the next step. Mass properties are not
		// derived from shapes, so they are unchanged; callers update them with 'RigidBody::SetMassProperties' if needed.
		void RefreshShapeTransform(collision::Shape const& shape);

		// Timing from the most recent call to Step().
		StepProfile const& LastStepProfile() const
		{
			return m_last_step_profile;
		}

		// Raw collision counts from the most recent call to Step().
		CollisionStats const& LastCollisionStats() const
		{
			return m_last_collision_stats;
		}

		// Optional-lane counts, retained capacities, resource costs, and bounded failure status for the most recent frame.
		EngineFeatureStats const& LastFeatureStats() const
		{
			return m_last_feature_stats;
		}

	private:

		// Wake the sleeping islands that bodies left when their motion type changed, and clear the record of them.
		void WakeLeftSleepIslands(std::span<RigidBody*> rigid_bodies);

		// Pack the body data into GPU buffers for the current frame.
		void Pack(std::span<RigidBody*> rigid_bodies);

		// Snapshot optional GPU lane capacities and work without exposing implementation-specific resource types.
		void UpdateFeatureResourceStats(bool include_frame_output);

		// Upload staged body data and retain immutable forces only when later internal substeps need them.
		void Upload(bool retain_frame_forces);

		// Apply forces, evolve body dynamics forward in time, and generate AABBs for broadphase.
		// 'drift_clamped' applies the world-contact drift clamps, which must have been written for this 'dt' from the current poses.
		void Integrate(float dt, bool drift_clamped);
		
		// Apply user-supplied GPU forces before integration.
		void ApplyExternalForces(float dt, double time_s, int substep_index, int substep_count);

		// Mark sleeping islands disturbed by awake bodies before broadphase filtering.
		void SleepWake();

		// Broadphase collision detection with optional connected-body pair suppression.
		void BroadPhase(bool sleeping_enabled, std::span<GpuCollisionExclusion const> collision_exclusions = {});

		// Narrow phase collision detection to generate contact points. 'dt' is the duration of the next integration drift, used for world-contact drift clamps.
		void Collide(float dt);

		// Write world-contact drift clamps for an integration drift of 'dt' seconds from the current poses, without generating contacts.
		void RefreshDriftClamps(float dt);

		// Apply impulses to resolve collisions and update body dynamics.
		void Resolve(float dt, int substep_index);

		// Extra narrowphase/resolve passes over problematic contacts.
		void SelectiveRefresh(float dt, int substep_index, int capacity);

		// Persist wake-ups and update sleep state after collision resolution.
		void SleepUpdate(float dt);

		// Append aggregate counters and optional collision records for one completed GPU substep.
		void CaptureSubstepOutput(int substep_index, int substep_count, bool collect_events);

		// Record one packed readback with only the optional streams included in this frame's layout.
		void Readback(GpuBuffers& buffers, GpuArticulationMidpointOutput const& articulations, bool include_constraints);

		// Validate the complete gathered frame before publishing rigid or articulation state, and report when rollback is no longer safe.
		void Unpack(GpuBuffers const& buffers, std::span<RigidBody*> rigid_bodies, std::span<Articulation*> articulations, std::span<PendingStep::ArticulationOutputRange const> articulation_ranges, ConstraintSet const* constraints, float articulation_substep_seconds, float articulation_elapsed_seconds, bool& output_committed);

		// Narrow phase collision detection.
		// Tests whether the two bodies in 'c' are geometrically in contact using GJK/SAT.
		bool NarrowPhaseCollision(float dt, RbContact& c);

		// Calculate and apply the restitution impulse to resolve a collision.
		void ResolveCollision(RbContact& c);
	};
}
