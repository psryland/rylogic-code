//*********************************************
// Physics Engine
//  Copyright (C) Rylogic Ltd 2025
//*********************************************
#pragma once
#include "pr/physics/forward.h"
#include "src/utility/gpu.h"

namespace pr::physics
{
	// How the colour-batched solver phases are recorded. Both forms process the colours in the same order and give the same results.
	enum class EColourSweep
	{
		// One indirect dispatch and one UAV barrier per colour. Suits large contact sets that need many thread groups.
		PerColour,

		// One single-group dispatch per sweep that walks the occupied colours internally. Removes per-colour dispatch and barrier
		// overhead, but all work runs in one thread group, so it suits small contact sets only.
		Fused,
	};

	struct GpuResolver
	{
		Gpu& m_gpu;                               // Lightweight D3D12 wrapper (device + command queue)
		EngineConfig const& m_config;             // Engine configuration parameters
		ContactSorter m_contact_sorter;           // Stable merge sort: key=collision_time (float), payload=contact_index (uint32)
		ComputeStep m_cs_compute_times;           // Parallel: compute collision times per contact
		ComputeStep m_cs_clear_shock_lists;       // Parallel: clear body->contact adjacency heads
		ComputeStep m_cs_seed_shock_priority;     // Parallel: seed contact priority and build adjacency
		ComputeStep m_cs_propagate_shock_priority;// Parallel: propagate shock priority over adjacency
		ComputeStep m_cs_commit_shock_priority;   // Parallel: commit propagated priority for the next pass
		ComputeStep m_cs_finalize_shock_priority; // Parallel: finalise shock-biased sort keys
		ComputeStep m_cs_assign_colours;          // One group: greedy graph colouring on sorted contacts
		ComputeStep m_cs_warm_start_clear;        // Parallel: clear current-frame warm-start cache
		ComputeStep m_cs_load_warm_start;         // Parallel: load cached impulses into every current contact
		ComputeStep m_cs_apply_warm_start;        // Parallel by colour: apply cached physical impulses
		ComputeStep m_cs_store_warm_start;        // Parallel: store final physical impulses for next frame
		ComputeStep m_cs_position_solve;          // Parallel: split position correction in colour batches
		ComputeStep m_cs_resolve;                 // Parallel: resolve contacts in colour batches
		ComputeStep m_cs_apply_warm_start_fused;  // Single group: apply cached impulses for every colour
		ComputeStep m_cs_position_solve_fused;    // Single group: one position sweep over every colour
		ComputeStep m_cs_resolve_fused;           // Single group: one velocity sweep over every colour
		D3DPtr<ID3D12CommandSignature> m_cmd_sig; // Command signature for indirect dispatch
		D3DPtr<ID3D12Resource> m_r_materials;     // GPU buffer: StructuredBuffer<GpuMaterial>
		D3DPtr<ID3D12Resource> m_r_colours;       // GPU buffer: RWStructuredBuffer<uint> per-contact colour assignment
		D3DPtr<ID3D12Resource> m_r_colour_dispatch; // Dispatch-only arguments: unchanged live grid for occupied colours, zero groups otherwise
		D3DPtr<ID3D12Resource> m_r_contact_times; // GPU buffer: float keys (collision_time) for the contact sort
		D3DPtr<ID3D12Resource> m_r_contact_order; // GPU buffer: uint32 payloads (contact indices) for the contact sort
		D3DPtr<ID3D12Resource> m_r_body_contact_head;
		D3DPtr<ID3D12Resource> m_r_contact_next_a;
		D3DPtr<ID3D12Resource> m_r_contact_next_b;
		D3DPtr<ID3D12Resource> m_r_warm_start_prev;
		D3DPtr<ID3D12Resource> m_r_warm_start_curr;
		int m_max_materials;
		int m_max_contacts;
		int m_body_capacity;
		int m_warm_start_capacity;
		bool m_reset_warm_start_cache;
		bool m_materials_dirty;

		// The sweep form used by the next Resolve call. Callers choose Fused only when they expect a small contact count; see EColourSweep.
		EColourSweep m_colour_sweep;

		// Record colours [0, head) separately and finish every remaining occupied colour in one group.
		// This is an estimate, not a coverage limit; valid values are [0, MaxColours].
		int m_colour_head;

		explicit GpuResolver(Gpu& gpu, EngineConfig const& config, IShaderCache* shader_cache);

		// Resolve ordinary rigid contacts while retaining proxy-touching contacts for the coupled articulation lane.
		void Resolve(GpuJob& job, float dt, int body_count, int rigid_body_count, int max_contacts, D3DPtr<ID3D12Resource> dispatch, D3DPtr<ID3D12Resource> counters, D3DPtr<ID3D12Resource> contacts, D3DPtr<ID3D12Resource> bodies, std::span<GpuMaterial const> materials, float bias_scale = 1.0f, int solver_iterations = -1, int position_iterations = -1, float restitution_scale = 1.0f, bool support_only = false, GpuConstraintSolver* constraint_solver = nullptr, GpuCoupledConstraintSolver* coupled_constraint_solver = nullptr, GpuCoupledContactSolver* coupled_contact_solver = nullptr, bool retain_constraint_impulses = false, int substep_index = 0);

		// Mark the material buffer dirty so it is re-uploaded on the next resolve.
		void MaterialsDirty();

		// Discard retained contact impulses after rejected recorded work or a topology reset.
		void InvalidateWarmStart();

		// CPU-side testing: upload contacts and bodies, run graph colouring + resolve on GPU, readback bodies. Calls job.Run() internally.
		void Resolve(GpuJob& job, float dt, std::span<GpuResolveContact const> contacts, std::span<GpuRigidBody> bodies, std::span<GpuMaterial const> materials);

		// Readback bodies after GPU resolve (for CPU-side testing).
		void Readback(GpuJob& job, D3DPtr<ID3D12Resource> r_bodies, std::span<GpuRigidBody> out_bodies);

		// Sorted contact index order from the most recent resolve.
		ID3D12Resource* ContactOrder();

		// Copy the most recent resolve's occupied-colour mask into a caller-owned four-byte readback allocation.
		void CopyOccupiedColours(GpuJob& job, ReadbackAlloc const& allocation);

	private:

		// Resize the GPU buffers to support ???
		void ResizeBuffers(GpuJob& job, int body_count, int max_contacts, int max_materials);
	};
}
