//*********************************************
// Physics Engine
//  Copyright (C) Rylogic Ltd 2016
//*********************************************
#pragma once
#include "pr/physics/forward.h"
#include "pr/physics/integrator/engine_diagnostics.h"
#include "pr/physics/constraint/constraint_set.h"
#include "src/articulation/articulation_gpu_data.h"
#include "src/articulation/articulation_internal.h"
#include "src/constraint/constraint_gpu.h"
#include "src/compute/physics_types.h"
#include "src/collision/shape_cache.h"
#include "src/diagnostics/physics_log.h"
#include "src/diagnostics/step_trace.h"

namespace pr::physics
{
	struct NullPhysicsLog
	{
		int m_frame = 0;

		template <typename... Args> void Open(Args&&...)
		{
		}
		void Close()
		{
		}
		bool IsActive() const
		{
			return false;
		}
		template <typename... Args> void LogIntegrate(Args&&...)
		{
		}
		template <typename... Args> void LogBroadphase(Args&&...)
		{
		}
		template <typename... Args> void LogNarrowPhase(Args&&...)
		{
		}
		void EndFrame()
		{
		}
	};
	using PhysicsLogT = std::conditional_t<PR_PHYSICS_DIAGNOSTICS != 0, PhysicsLog, NullPhysicsLog>;

	struct EngineBufferCache
	{
		// Per-engine timestamp storage must outlive submitted prefixes and be released before the GPU job.
		std::unique_ptr<StepTrace> m_trace;

		// Persists across frames
		ShapeCache m_shape_cache;

		// One engine has at most one pending step. Keep CPU capacities at the engine's high-water mark;
		// the command stream references separate upload allocations, never these vectors.
		struct StepPacking
		{
			ArticulationPacking m_forest;
			ConstraintPacking m_constraints;
			BodyRemap m_remap;
			pr::vector_hash_map<RigidBody const*, int> m_ignore_indices;
			std::vector<GpuCollisionExclusion> m_exclusions;
			std::vector<int> m_left_islands;
		} m_packing;

		// Detached results are validated as a group before synchronous publication.
		struct StepResults
		{
			std::vector<detail::ArticulationIntegrationOutput> m_trees;
			std::vector<ConstraintBreakEvent> m_breaks;
			std::vector<CoupledConstraintFailureEvent> m_failures;
		} m_results;

		// Staging buffer for packing body dynamics
		std::vector<GpuRigidBody> m_rb_dynamics;
		int m_rigid_body_count;

		// Contact information in CPU format
		std::vector<RbContact> m_contacts_cpu;

		// Staging buffer for sleeping islands and the frame-local dense-id mapping.
		// 'm_sleep_island_members' holds the body indices of each island's members in contiguous per-island ranges (see GpuSleepIsland::member_offset).
		// 'm_sleep_island_member_staging' records (gpu island id, body index) as bodies are packed, before the ranges are known.
		std::vector<GpuSleepIsland> m_sleep_islands;
		std::vector<int> m_sleep_island_members;
		std::vector<std::pair<int, int>> m_sleep_island_member_staging;
		std::vector<int> m_sleep_gpu_to_cpu_island_id;
		pr::vector_hash_map<int, int> m_sleep_cpu_to_gpu_island_id;
		int m_next_sleep_island_id;
		int m_moving_body_count;
		double m_broadphase_axis_sum[3] = {};
		double m_broadphase_axis_sum_sq[3] = {};
		double m_broadphase_axis_extent[3] = {};
		int m_broadphase_axis_sample_count;
		int m_broadphase_sort_axis;

		// Diagnostics
		PhysicsLogT m_log;

		EngineBufferCache()
			: m_shape_cache()
			, m_rb_dynamics()
			, m_rigid_body_count()
			, m_contacts_cpu()
			, m_sleep_islands()
			, m_sleep_island_members()
			, m_sleep_island_member_staging()
			, m_sleep_gpu_to_cpu_island_id()
			, m_sleep_cpu_to_gpu_island_id()
			, m_next_sleep_island_id()
			, m_moving_body_count()
			, m_broadphase_axis_sample_count()
			, m_broadphase_sort_axis()
			, m_log()
		{
		}

		// Prepare for a new Engine::Step()
		void NewFrame()
		{
			// Purge unused shapes from the cache
			m_shape_cache.BeginFrame();
			
			// Reset the GPU staging buffer for body dynamics.
			m_rb_dynamics.resize(0);
			m_rigid_body_count = 0;
			m_moving_body_count = 0;
			m_broadphase_axis_sum[0] = 0.0;
			m_broadphase_axis_sum[1] = 0.0;
			m_broadphase_axis_sum[2] = 0.0;
			m_broadphase_axis_sum_sq[0] = 0.0;
			m_broadphase_axis_sum_sq[1] = 0.0;
			m_broadphase_axis_sum_sq[2] = 0.0;
			m_broadphase_axis_extent[0] = 0.0;
			m_broadphase_axis_extent[1] = 0.0;
			m_broadphase_axis_extent[2] = 0.0;
			m_broadphase_axis_sample_count = 0;
			m_broadphase_sort_axis = 0;

			// Reset per-frame sleeping-island staging.
			m_sleep_islands.resize(0);
			m_sleep_island_members.resize(0);
			m_sleep_island_member_staging.resize(0);
			m_sleep_gpu_to_cpu_island_id.resize(0);
			m_sleep_cpu_to_gpu_island_id.clear();
		}

		// Drop all cached state.
		void Reset()
		{
			// Called when the previously-seen shapes/bodies may no longer be valid (e.g. between independent unit-test scenarios that share a single engine).
			m_shape_cache.Reset();
			m_rb_dynamics.clear();
			m_rigid_body_count = 0;
			m_contacts_cpu.clear();
			m_sleep_islands.clear();
			m_sleep_island_members.clear();
			m_sleep_island_member_staging.clear();
			m_sleep_gpu_to_cpu_island_id.clear();
			m_sleep_cpu_to_gpu_island_id.clear();
			m_next_sleep_island_id = 0;
			m_moving_body_count = 0;
			m_broadphase_axis_sum[0] = 0.0;
			m_broadphase_axis_sum[1] = 0.0;
			m_broadphase_axis_sum[2] = 0.0;
			m_broadphase_axis_sum_sq[0] = 0.0;
			m_broadphase_axis_sum_sq[1] = 0.0;
			m_broadphase_axis_sum_sq[2] = 0.0;
			m_broadphase_axis_extent[0] = 0.0;
			m_broadphase_axis_extent[1] = 0.0;
			m_broadphase_axis_extent[2] = 0.0;
			m_broadphase_axis_sample_count = 0;
			m_broadphase_sort_axis = 0;
			m_log.Close();
		}

		// Number of cached rigid bodies staged for GPU upload this frame.
		int RigidBodyCount() const
		{
			return m_rigid_body_count;
		}

		// Number of ordinary bodies plus hidden articulation link proxies staged for GPU upload.
		int BodyCount() const
		{
			return static_cast<int>(m_rb_dynamics.size());
		}

		// Freeze the ordinary rigid prefix before optional articulation proxies are appended.
		void FinaliseRigidBodyPack()
		{
			m_rigid_body_count = static_cast<int>(m_rb_dynamics.size());
		}

		// Number of dense frame-local GPU sleep islands staged this frame.
		int SleepIslandCount() const
		{
			return static_cast<int>(m_sleep_islands.size());
		}

		// Number of bodies that can move this frame (see CountMovingBody).
		int MovingBodyCount() const
		{
			return m_moving_body_count;
		}

		// Accumulate the spread of world bounding-box centres and the total box extent along each axis, so the broadphase can choose its sort axis.
		void AddBroadphaseSortSample(GpuRigidBody const& dyn)
		{
			auto const ws_bbox = dyn.o2w * dyn.os_bbox;
			auto const centre = ws_bbox.m_centre;
			auto const radius = ws_bbox.m_radius;
			m_broadphase_axis_sum[0] += centre.x;
			m_broadphase_axis_sum[1] += centre.y;
			m_broadphase_axis_sum[2] += centre.z;
			m_broadphase_axis_sum_sq[0] += centre.x * centre.x;
			m_broadphase_axis_sum_sq[1] += centre.y * centre.y;
			m_broadphase_axis_sum_sq[2] += centre.z * centre.z;
			m_broadphase_axis_extent[0] += 2.0 * radius.x;
			m_broadphase_axis_extent[1] += 2.0 * radius.y;
			m_broadphase_axis_extent[2] += 2.0 * radius.z;
			++m_broadphase_axis_sample_count;
		}

		// Choose the sort axis expected to give the sweep the fewest interval visits.
		void FinaliseBroadphaseSortAxis()
		{
			// The number of intervals each body's interval overlaps grows with its extent and shrinks with the spread of body centres along the axis.
			// The axis with the smallest (total extent / centre standard deviation) is therefore the one with the fewest expected visits.
			// An axis with no spread cannot separate any bodies, so it is never chosen while another axis has spread.
			m_broadphase_sort_axis = 0;
			if (m_broadphase_axis_sample_count < 2)
				return;

			auto const inv_count = 1.0 / m_broadphase_axis_sample_count;
			auto best_score = std::numeric_limits<double>::infinity();
			for (int axis = 0; axis != 3; ++axis)
			{
				// Score this axis, skipping axes whose centres have no spread.
				auto const mean = m_broadphase_axis_sum[axis] * inv_count;
				auto const variance = m_broadphase_axis_sum_sq[axis] * inv_count - mean * mean;
				if (!(variance > 0.0))
					continue;

				auto const score = m_broadphase_axis_extent[axis] / std::sqrt(variance);
				if (score < best_score)
				{
					best_score = score;
					m_broadphase_sort_axis = axis;
				}
			}
		}

		int BroadphaseSortAxis() const
		{
			return m_broadphase_sort_axis;
		}

		// Track whether the body requires GPU work this frame. Awake dynamic bodies and kinematic bodies with a non-zero twist both move.
		void CountMovingBody(RigidBody const& body)
		{
			// Classify the body by its motion type
			switch (body.Motion())
			{
				case ERigidBodyMotion::Static:
				{
					return;
				}
				case ERigidBodyMotion::Dynamic:
				{
					if (!body.Sleeping())
						++m_moving_body_count;

					return;
				}
				case ERigidBodyMotion::Kinematic:
				{
					if (body.KinematicTwistWS() != v8motion{})
						++m_moving_body_count;

					return;
				}
				default:
				{
					throw std::runtime_error("Unknown rigid body motion type");
				}
			}
		}

		// Map a sleeping dynamic body onto a dense GPU island, grow that island's bounds, and record 'body_idx' as one of its members.
		// 'body_idx' is the GPU index that 'dyn' will have. Call 'FinaliseSleepIslands' after all bodies are packed.
		void PackSleepIsland(RigidBody& body, GpuRigidBody& dyn, int body_idx)
		{
			dyn.sleep.island_id = -1;
			if (!body.Sleeping() || body.NeverSleep() || body.InvMass() <= 0.0f || AllSet(body.m_state_flags, ERigidBodyStateFlags::Static))
				return;

			if (body.m_sleep.m_island_id < 0)
				return;

			m_next_sleep_island_id = std::max(m_next_sleep_island_id, body.m_sleep.m_island_id + 1);

			auto const cpu_id = body.m_sleep.m_island_id;
			auto const [iter, inserted] = m_sleep_cpu_to_gpu_island_id.try_emplace(cpu_id, static_cast<int>(m_sleep_islands.size()));
			auto const gpu_id = iter->second;
			if (inserted)
			{
				m_sleep_gpu_to_cpu_island_id.push_back(cpu_id);
				m_sleep_islands.push_back(GpuSleepIsland{
					.bbox_ws = body.BBoxWS(),
					.flags = GpuSleepIslandFlags_Valid | GpuSleepIslandFlags_Sleeping,
					.body_count = 1,
					.generation = body.m_sleep.m_generation,
					.member_offset = 0,
				});
			}
			else
			{
				auto& island = m_sleep_islands[gpu_id];
				island.bbox_ws = Union(island.bbox_ws, body.BBoxWS());
				island.body_count += 1;
				island.generation = std::max(island.generation, body.m_sleep.m_generation);
			}

			m_sleep_island_member_staging.push_back({gpu_id, body_idx});
			dyn.sleep.island_id = gpu_id;
		}

		// Build the island member list from the members recorded by 'PackSleepIsland'.
		void FinaliseSleepIslands()
		{
			// Give each island a contiguous range of the member list.
			auto offset = 0u;
			for (auto& island : m_sleep_islands)
			{
				island.member_offset = offset;
				offset += island.body_count;
			}

			// Scatter the members into their island's range. 'body_count' is reused as the fill cursor, so it ends at its packed value.
			m_sleep_island_members.resize(offset);
			for (auto& island : m_sleep_islands)
				island.body_count = 0;

			for (auto [island_id, body_idx] : m_sleep_island_member_staging)
			{
				auto& island = m_sleep_islands[island_id];
				m_sleep_island_members[island.member_offset + island.body_count] = body_idx;
				island.body_count += 1;
			}
		}

		// Convert frame-local GPU island ids back to persistent CPU ids before unpacking.
		void UnpackSleepIsland(GpuRigidBody& dyn)
		{
			auto const gpu_id = dyn.sleep.island_id;
			if (gpu_id < 0)
				return;

			if (gpu_id >= std::ssize(m_sleep_gpu_to_cpu_island_id))
			{
				m_sleep_gpu_to_cpu_island_id.resize(gpu_id + 1, -1);
			}
			if (m_sleep_gpu_to_cpu_island_id[gpu_id] < 0)
				m_sleep_gpu_to_cpu_island_id[gpu_id] = m_next_sleep_island_id++;

			dyn.sleep.island_id = m_sleep_gpu_to_cpu_island_id[gpu_id];
		}
	};
}
