//*********************************************
// Physics Engine
//  Copyright (C) Rylogic Ltd 2026
//*********************************************
#pragma once
#include "src/constraint/constraint_compiler.h"
#include "src/compute/physics_types.h"

namespace pr::physics
{
	// Open-addressed GPU hash table for enabled constrained body pairs whose mutual collisions are disabled.
	struct GpuCollisionExclusionTable
	{
		std::vector<GpuCollisionExclusion> m_slots;
		size_t m_count = 0;

		// The power-of-two table mask, or zero when the table is empty.
		uint32_t Mask() const
		{
			return m_slots.empty() ? 0U : s_cast<uint32_t>(m_slots.size() - 1);
		}
	};

	// Stable host-side endpoint identities used to invalidate only the warm-start rows whose connected bodies changed.
	struct ConstraintEndpointIdentity
	{
		BodyRef m_body_a;
		BodyRef m_body_b;

		// Compare the stable identities of both endpoints.
		friend bool operator==(ConstraintEndpointIdentity const&, ConstraintEndpointIdentity const&) = default;
	};

	// Sparse stable-slot streams used to upload persistent D6 descriptors and frame-local endpoint remaps.
	struct GpuConstraintUpload
	{
		ConstraintSet const* m_source = nullptr;
		std::vector<GpuConstraintEndpoint> m_endpoints;
		std::vector<ConstraintEndpointIdentity> m_endpoint_identities;
		std::vector<GpuD6ConstraintDesc> m_descriptors;
		std::vector<GpuCoupledConstraintEndpoint> m_coupled_endpoints;
		std::vector<int> m_coupled_articulation_indices;
		std::vector<int> m_coupled_articulation_islands;
		std::vector<GpuCoupledConstraintBlockTopology> m_coupled_block_topology;
		std::vector<GpuCoupledConstraintTarget> m_coupled_targets;
		std::vector<uint32_t> m_coupled_target_adjacency;
		std::vector<GpuCoupledConstraintIsland> m_coupled_islands;
		std::vector<uint32_t> m_coupled_island_blocks;
		GpuCollisionExclusionTable m_collision_exclusions;
		size_t m_rigid_active_count = 0;
		size_t m_coupled_active_count = 0;
		size_t m_breakable_count = 0;
		uint64_t m_topology_revision = 0;
		uint64_t m_parameter_revision = 0;
	};

	// Frame-local CPU packing storage. Only the upload image is consumed by the GPU recording code.
	struct ConstraintPacking
	{
		GpuConstraintUpload m_upload;
		std::vector<GpuCollisionExclusion> m_candidates;
		std::vector<int> m_mobility_offsets;
		pr::vector_hash_map<uint64_t, int> m_node_indices;
		std::vector<int> m_parents;
		std::vector<int> m_island_by_root;
		std::vector<int> m_island_counts;
		std::vector<int> m_cursors;

		// Replace all streams, including an exclusions-only frame when no constraint set is supplied.
		void Build(ConstraintSet const* constraints, BodyRemap const& remap, std::span<GpuCollisionExclusion const> additional_pairs = {});
	};

	// True when an enabled descriptor with solver rows touches at least one articulation link.
	bool HasCoupledConstraintWork(ConstraintSet const& constraints);

	// Wake complete articulation trees referenced by active coupled rows before sleeping trees are omitted from frame packing.
	void WakeCoupledConstraintArticulations(ConstraintSet const& constraints, std::span<Articulation*> articulations, pr::vector_hash_map<uint64_t, int>& indices);

	// Pack persistent descriptors, resolve current endpoints, and merge frame-local collision exclusions.
	GpuConstraintUpload PackGpuConstraints(ConstraintSet const& constraints, BodyRemap const& remap, std::span<GpuCollisionExclusion const> additional_collision_exclusions = {});

	// Build one deterministic collision-exclusion table from persistent constraints and additional canonical body pairs.
	GpuCollisionExclusionTable BuildGpuCollisionExclusions(std::span<GpuConstraintEndpoint const> endpoints, std::span<GpuCollisionExclusion const> additional_pairs = {});

	// Dependency-level schedule that lets the GPU colour independent rigid slots in parallel while reproducing the serial greedy colouring.
	// Each level contains slots that share no body. Every slot is in a later level than each earlier slot that shares one of its bodies.
	// The storage is retained between builds so a steady constraint set does not allocate.
	struct ConstraintColourSchedule
	{
		// Scheduled slots ordered by level, and by slot index within each level.
		std::vector<GpuConstraintColourTask> m_tasks;

		// 'm_tasks[m_level_offsets[i], m_level_offsets[i+1])' is level 'i'. Has one more entry than there are levels.
		std::vector<int> m_level_offsets;

		// Scratch state for the build.
		std::vector<GpuConstraintColourTask> m_unsorted;
		std::vector<int> m_task_levels;
		std::vector<int> m_body_last_ref;
		std::vector<int> m_body_last_level;

		// The number of dependency levels.
		int LevelCount() const
		{
			return isize(m_level_offsets) - 1;
		}

		// Rebuild the schedule for enabled, non-coupled slots in 'endpoints'. Negative body indices are world endpoints and never create a dependency.
		void Build(std::span<GpuConstraintEndpoint const> endpoints);
	};
}
