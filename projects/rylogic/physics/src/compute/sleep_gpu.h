//*********************************************
// Physics Engine
//  Copyright (C) Rylogic Ltd 2026
//*********************************************
#pragma once
#include "pr/physics/forward.h"
#include "src/utility/gpu.h"

namespace pr::physics
{
	struct GpuSleepManager
	{
		Gpu& m_gpu;                              // Lightweight D3D12 wrapper (device + command queue)
		EngineConfig const& m_config;            // Engine configuration parameters
		ComputeStep m_cs_disturb_islands;        // Root signature + PSO for awake-body vs sleeping-island disturbance
		ComputeStep m_cs_init_sleep_state;       // Root signature + PSO for initialising body-parent and per-root stats scratch buffers
		ComputeStep m_cs_union_sleep_contacts;   // Root signature + PSO for unioning contacted dynamic bodies into components
		ComputeStep m_cs_canonicalise_roots;     // Root signature + PSO for compressing component parent links
		ComputeStep m_cs_reduce_sleep_stats;     // Root signature + PSO for reducing per-body sleep state into component stats
		ComputeStep m_cs_apply_sleep_state;      // Root signature + PSO for applying component sleep/wake decisions to bodies
		D3DPtr<ID3D12CommandSignature> m_cmd_sig;// Command signature for indirect contact-count dispatches
		D3DPtr<ID3D12Resource> m_r_sleep_islands;// GPU buffer: RWStructuredBuffer<GpuSleepIsland>
		D3DPtr<ID3D12Resource> m_r_island_members;// GPU buffer: StructuredBuffer<int> of island member body indices (see GpuSleepIsland::member_offset)
		D3DPtr<ID3D12Resource> m_r_sleep_parents;// GPU buffer: RWStructuredBuffer<int> for union-find parent links
		D3DPtr<ID3D12Resource> m_r_sleep_stats;  // GPU buffer: RWStructuredBuffer<GpuSleepIslandStats>
		int m_island_capacity;                   // Maximum number of islands the island buffer can hold
		int m_member_capacity;                   // Maximum number of island members the member buffer can hold
		int m_body_capacity;                     // Maximum number of bodies the scratch buffers can hold

		explicit GpuSleepManager(Gpu& gpu, EngineConfig const& config);

		// Upload staged sleep islands and their member body indices to the GPU.
		void Upload(GpuJob& job, std::span<GpuSleepIsland const> islands, std::span<int const> members);

		// Mark sleeping islands that have a member whose world-space bounds ('aabb_box') overlap an actually-awake or moving kinematic body.
		void SleepWake(GpuJob& job, int body_count, int island_count, D3DPtr<ID3D12Resource> bodies, D3DPtr<ID3D12Resource> aabb_box);

		// Persist wake-ups and update automatic sleeping from the resolved contact graph.
		void SleepUpdate(GpuJob& job, float dt, int body_count, int island_count, int max_contacts, D3DPtr<ID3D12Resource> counters, D3DPtr<ID3D12Resource> contacts, D3DPtr<ID3D12Resource> contact_dispatch, D3DPtr<ID3D12Resource> bodies);

		// Get the GPU resources
		D3DPtr<ID3D12Resource> SleepIslands() { return m_r_sleep_islands; }

	private:

		// Resize the buffers to support 'capacity' sleep islands and 'member_capacity' island members.
		void ResizeIslandBuffers(GpuJob& job, int capacity, int member_capacity);

		// Resize scratch buffers to support 'capacity' bodies.
		void ResizeBodyBuffers(GpuJob& job, int capacity);
	};
}
