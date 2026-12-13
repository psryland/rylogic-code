//*********************************************
// Physics Engine
//  Copyright (C) Rylogic Ltd 2026
//*********************************************
#include "pr/physics/integrator/engine_config.h"
#include "src/compute/sleep_gpu.h"
#include "src/compute/gpu_capacity.h"
#include "src/compute/physics_types.h"
#include "src/compute/shader_code.h"

namespace pr::physics
{
	using namespace ::pr::compute;

	struct alignas(16) cbSleep
	{
		float dt;
		float sleep_velocity_threshold_lin;
		float sleep_velocity_threshold_ang;
		float sleep_delay_s;
		int body_count;
		int island_count;
		int max_contacts;
		int sleeping_enabled;
	};
	static_assert(sizeof(cbSleep) == 32);

	struct EReg
	{
		inline static constexpr auto Params = ECBufReg::b0;
		inline static constexpr auto SleepIslands = EUAVReg::u0;
		inline static constexpr auto BodiesRW = EUAVReg::u1;
		inline static constexpr auto SleepParents = EUAVReg::u2;
		inline static constexpr auto SleepStats = EUAVReg::u3;
		inline static constexpr auto Bodies = ESRVReg::t0;
		inline static constexpr auto Counters = ESRVReg::t1;
		inline static constexpr auto Contacts = ESRVReg::t2;
		inline static constexpr auto AABBBoxes = ESRVReg::t3;
		inline static constexpr auto IslandMembers = ESRVReg::t4;
	};

	GpuSleepManager::GpuSleepManager(Gpu& gpu, EngineConfig const& config)
		: m_gpu(gpu)
		, m_config(config)
		, m_cs_disturb_islands()
		, m_cs_init_sleep_state()
		, m_cs_union_sleep_contacts()
		, m_cs_canonicalise_roots()
		, m_cs_reduce_sleep_stats()
		, m_cs_apply_sleep_state()
		, m_cmd_sig()
		, m_r_sleep_islands()
		, m_r_island_members()
		, m_r_sleep_parents()
		, m_r_sleep_stats()
		, m_island_capacity()
		, m_member_capacity()
		, m_body_capacity()
	{
		{
			auto sig = RootSig(ERootSigFlags::ComputeOnly)
				.U32<cbSleep>(EReg::Params)
				.UAV(EReg::SleepIslands)
				.SRV(EReg::Bodies)
				.SRV(EReg::AABBBoxes)
				.SRV(EReg::IslandMembers)
				;

			m_cs_disturb_islands.m_sig = sig.Create(m_gpu, "Physics:SleepWakeSig");
			m_cs_disturb_islands.m_pso = ComputePSO(m_cs_disturb_islands.m_sig.get(), shader_code::disturb_islands).Create(m_gpu, "Physics:SleepWakePSO");
		}
		auto make_update_sig = [&]()
		{
			return RootSig(ERootSigFlags::ComputeOnly)
				.U32<cbSleep>(EReg::Params)
				.UAV(EReg::SleepIslands)
				.UAV(EReg::BodiesRW)
				.UAV(EReg::SleepParents)
				.UAV(EReg::SleepStats)
				.SRV(EReg::Counters)
				.SRV(EReg::Contacts)
				;
		};
		auto compile_update = [&](ComputeStep& step, shader_code::ByteCode const& bytecode, char const* sig_name, char const* pso_name)
		{
			auto sig = make_update_sig();

			step.m_sig = sig.Create(m_gpu, sig_name);
			step.m_pso = ComputePSO(step.m_sig.get(), bytecode).Create(m_gpu, pso_name);
		};

		compile_update(m_cs_init_sleep_state, shader_code::init_sleep_state, "Physics:InitSleepStateSig", "Physics:InitSleepStatePSO");
		compile_update(m_cs_union_sleep_contacts, shader_code::union_sleep_contacts, "Physics:UnionSleepContactsSig", "Physics:UnionSleepContactsPSO");
		compile_update(m_cs_canonicalise_roots, shader_code::canonicalise_sleep_roots, "Physics:CanonicaliseSleepRootsSig", "Physics:CanonicaliseSleepRootsPSO");
		compile_update(m_cs_reduce_sleep_stats, shader_code::reduce_sleep_stats, "Physics:ReduceSleepStatsSig", "Physics:ReduceSleepStatsPSO");
		compile_update(m_cs_apply_sleep_state, shader_code::apply_sleep_state, "Physics:ApplySleepStateSig", "Physics:ApplySleepStatePSO");

		D3D12_INDIRECT_ARGUMENT_DESC arg = {
			.Type = D3D12_INDIRECT_ARGUMENT_TYPE_DISPATCH
		};
		D3D12_COMMAND_SIGNATURE_DESC desc = {
			.ByteStride = sizeof(D3D12_DISPATCH_ARGUMENTS),
			.NumArgumentDescs = 1,
			.pArgumentDescs = &arg,
		};
		Check(m_gpu->CreateCommandSignature(&desc, nullptr, __uuidof(ID3D12CommandSignature), (void**)m_cmd_sig.address_of()));
	}

	// Resize the buffers to support 'capacity' sleep islands and 'member_capacity' island members.
	void GpuSleepManager::ResizeIslandBuffers(GpuJob& job, int capacity, int member_capacity)
	{
		// Grow geometrically so that slowly changing island counts rarely reallocate.
		if (m_r_sleep_islands == nullptr || m_island_capacity < capacity)
		{
			m_island_capacity = GrowCapacity(capacity, m_island_capacity);
			m_r_sleep_islands = m_gpu.CreateResource(ResDesc::Buf<GpuSleepIsland>(m_island_capacity, {}).usage(EUsage::UnorderedAccess), job, "Physics:SleepIslands");
		}
		if (m_r_island_members == nullptr || m_member_capacity < member_capacity)
		{
			m_member_capacity = GrowCapacity(member_capacity, m_member_capacity);
			m_r_island_members = m_gpu.CreateResource(ResDesc::Buf<int>(m_member_capacity, {}), job, "Physics:SleepIslandMembers");
		}
	}
	void GpuSleepManager::ResizeBodyBuffers(GpuJob& job, int capacity)
	{
		// Grow geometrically so that bodies added one at a time rarely reallocate.
		if (m_r_sleep_parents == nullptr || m_body_capacity < capacity)
		{
			m_body_capacity = GrowCapacity(capacity, m_body_capacity);
			m_r_sleep_parents = m_gpu.CreateResource(ResDesc::Buf<int>(m_body_capacity, {}).usage(EUsage::UnorderedAccess), job, "Physics:SleepParents");
			m_r_sleep_stats = m_gpu.CreateResource(ResDesc::Buf<GpuSleepIslandStats>(m_body_capacity, {}).usage(EUsage::UnorderedAccess), job, "Physics:SleepStats");
		}
	}

	// Upload staged sleep islands and their member body indices to the GPU.
	void GpuSleepManager::Upload(GpuJob& job, std::span<GpuSleepIsland const> islands, std::span<int const> members)
	{
		ResizeIslandBuffers(job, static_cast<int>(islands.size()), static_cast<int>(members.size()));
		if (islands.empty())
			return;

		job.m_barriers.Transition(m_r_sleep_islands.get(), D3D12_RESOURCE_STATE_COPY_DEST);
		job.m_barriers.Transition(m_r_island_members.get(), D3D12_RESOURCE_STATE_COPY_DEST);
		job.m_barriers.Commit();

		auto upload = job.m_upload.template Alloc<GpuSleepIsland>(static_cast<int>(islands.size()));
		memcpy(upload.template ptr<GpuSleepIsland>(), islands.data(), islands.size_bytes());
		job.m_cmd_list.CopyBufferRegion(m_r_sleep_islands.get(), 0, upload);

		// Every valid island has at least one member, so the member list is never empty here.
		auto upload_members = job.m_upload.template Alloc<int>(static_cast<int>(members.size()));
		memcpy(upload_members.template ptr<int>(), members.data(), members.size_bytes());
		job.m_cmd_list.CopyBufferRegion(m_r_island_members.get(), 0, upload_members);

		job.m_barriers.Transition(m_r_sleep_islands.get(), D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
		job.m_barriers.Transition(m_r_island_members.get(), D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
		job.m_barriers.Commit();
	}

	// Mark sleeping islands that have a member whose world-space bounds overlap an actually-awake or moving kinematic body.
	void GpuSleepManager::SleepWake(GpuJob& job, int body_count, int island_count, D3DPtr<ID3D12Resource> bodies, D3DPtr<ID3D12Resource> aabb_box)
	{
		if (body_count == 0 || island_count == 0 || !m_config.sleeping_enabled)
			return;

		assert(m_r_sleep_islands != nullptr && m_island_capacity >= island_count);
		assert(m_r_island_members != nullptr);
		assert(bodies != nullptr);
		assert(aabb_box != nullptr);

		pix::BeginEvent(job.m_cmd_list.get(), 0xFFf2bc45, "Physics::SleepWake");

		cbSleep cb_sleep = {
			.dt = 0.0f,
			.sleep_velocity_threshold_lin = m_config.sleep_velocity_threshold_lin,
			.sleep_velocity_threshold_ang = m_config.sleep_velocity_threshold_ang,
			.sleep_delay_s = m_config.sleep_delay_s,
			.body_count = body_count,
			.island_count = island_count,
			.max_contacts = 0,
			.sleeping_enabled = m_config.sleeping_enabled ? 1 : 0,
		};

		{
			job.m_barriers.Transition(m_r_sleep_islands.get(), D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
			job.m_barriers.Transition(bodies.get(), D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
			job.m_barriers.Transition(aabb_box.get(), D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
			job.m_barriers.Transition(m_r_island_members.get(), D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
			job.m_barriers.Commit();
		}
		{
			job.m_cmd_list.SetPipelineState(m_cs_disturb_islands.m_pso.get());
			job.m_cmd_list.SetComputeRootSignature(m_cs_disturb_islands.m_sig.get());
			job.m_cmd_list.AddComputeRoot32BitConstants(cb_sleep);
			job.m_cmd_list.AddComputeRootUnorderedAccessView(m_r_sleep_islands);
			job.m_cmd_list.AddComputeRootShaderResourceView(bodies);
			job.m_cmd_list.AddComputeRootShaderResourceView(aabb_box);
			job.m_cmd_list.AddComputeRootShaderResourceView(m_r_island_members);

			auto pair_count = body_count * island_count;
			auto dispatch_count = (pair_count + SleepThreadCount - 1) / SleepThreadCount;
			job.m_cmd_list.Dispatch(dispatch_count, 1, 1);

			job.m_barriers.UAV(m_r_sleep_islands.get());
			job.m_barriers.Commit();
		}

		pix::EndEvent(job.m_cmd_list.get());
	}

	// Persist wake-ups and update automatic sleeping from the resolved contact graph.
	void GpuSleepManager::SleepUpdate(GpuJob& job, float dt, int body_count, int island_count, int max_contacts, D3DPtr<ID3D12Resource> counters, D3DPtr<ID3D12Resource> contacts, D3DPtr<ID3D12Resource> contact_dispatch, D3DPtr<ID3D12Resource> bodies)
	{
		if (body_count == 0 || !m_config.sleeping_enabled)
			return;

		ResizeBodyBuffers(job, body_count);
		assert(bodies != nullptr);
		assert(counters != nullptr);
		assert(contacts != nullptr);
		assert(contact_dispatch != nullptr);
		assert(m_r_sleep_islands != nullptr && m_island_capacity >= island_count);

		pix::BeginEvent(job.m_cmd_list.get(), 0xFFf2a545, "Physics::SleepUpdate");

		cbSleep cb_sleep = {
			.dt = dt,
			.sleep_velocity_threshold_lin = m_config.sleep_velocity_threshold_lin,
			.sleep_velocity_threshold_ang = m_config.sleep_velocity_threshold_ang,
			.sleep_delay_s = m_config.sleep_delay_s,
			.body_count = body_count,
			.island_count = island_count,
			.max_contacts = max_contacts,
			.sleeping_enabled = m_config.sleeping_enabled ? 1 : 0,
		};

		{
			job.m_barriers.Transition(m_r_sleep_islands.get(), D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
			job.m_barriers.Transition(bodies.get(), D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
			job.m_barriers.Transition(m_r_sleep_parents.get(), D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
			job.m_barriers.Transition(m_r_sleep_stats.get(), D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
			job.m_barriers.Transition(counters.get(), D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
			job.m_barriers.Transition(contacts.get(), D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
			job.m_barriers.Transition(contact_dispatch.get(), D3D12_RESOURCE_STATE_INDIRECT_ARGUMENT);
			job.m_barriers.Commit();
		}
		auto bind_update = [&](ComputeStep& step)
		{
			job.m_cmd_list.SetPipelineState(step.m_pso.get());
			job.m_cmd_list.SetComputeRootSignature(step.m_sig.get());
			job.m_cmd_list.AddComputeRoot32BitConstants(cb_sleep);
			job.m_cmd_list.AddComputeRootUnorderedAccessView(m_r_sleep_islands);
			job.m_cmd_list.AddComputeRootUnorderedAccessView(bodies);
			job.m_cmd_list.AddComputeRootUnorderedAccessView(m_r_sleep_parents);
			job.m_cmd_list.AddComputeRootUnorderedAccessView(m_r_sleep_stats);
			job.m_cmd_list.AddComputeRootShaderResourceView(counters);
			job.m_cmd_list.AddComputeRootShaderResourceView(contacts);
		};
		auto commit_scratch_barriers = [&]()
		{
			job.m_barriers.UAV(m_r_sleep_parents.get());
			job.m_barriers.UAV(m_r_sleep_stats.get());
			job.m_barriers.Commit();
		};

		auto body_dispatch_count = (body_count + SleepThreadCount - 1) / SleepThreadCount;

		{
			bind_update(m_cs_init_sleep_state);
			job.m_cmd_list.Dispatch(body_dispatch_count, 1, 1);
			commit_scratch_barriers();
		}
		{
			// One union pass joins every contact component (see 'UnionSleepRoots'), then one sweep points every body directly at its root.
			bind_update(m_cs_union_sleep_contacts);
			job.m_cmd_list.ExecuteIndirect(m_cmd_sig.get(), 1, contact_dispatch.get());

			job.m_barriers.UAV(m_r_sleep_parents.get());
			job.m_barriers.Commit();

			bind_update(m_cs_canonicalise_roots);
			job.m_cmd_list.Dispatch(body_dispatch_count, 1, 1);

			job.m_barriers.UAV(m_r_sleep_parents.get());
			job.m_barriers.Commit();
		}
		{
			bind_update(m_cs_reduce_sleep_stats);
			job.m_cmd_list.Dispatch(body_dispatch_count, 1, 1);
			commit_scratch_barriers();
		}
		{
			bind_update(m_cs_apply_sleep_state);
			job.m_cmd_list.Dispatch(body_dispatch_count, 1, 1);

			job.m_barriers.UAV(bodies.get());
			job.m_barriers.Commit();
		}

		pix::EndEvent(job.m_cmd_list.get());
	}

	void Deleter<GpuSleepManager>::operator()(GpuSleepManager* p) const
	{
		delete p;
	}
}
