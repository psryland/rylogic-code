//*********************************************
// Physics Engine — GPU Integration Implementation
//  Copyright (C) Rylogic Ltd 2025
//*********************************************
#include "pr/physics/integrator/engine_config.h"
#include "src/compute/integrate_gpu.h"
#include "src/compute/gpu_capacity.h"
#include "src/compute/physics_types.h"
#include "src/compute/shader_code.h"

namespace pr::physics
{
	using namespace ::pr::compute;

	// Integrate constants
	struct alignas(16) cbIntegrate
	{
		float g_dt;
		int g_body_count;
		int g_sleeping_enabled;
		float g_broadphase_aabb_margin;
		float g_sleep_velocity_threshold_lin;
		float g_sleep_velocity_threshold_ang;
		int g_broadphase_sort_axis;
		int g_clamp_body_count;
		uint32_t g_clamp_modes;
		float pad0;
		float pad1;
		float pad2;
	};
	static_assert(sizeof(cbIntegrate) == 48);

	// Register assignments for the root signature
	struct EReg
	{
		inline static constexpr auto Params = ECBufReg::b0;
		inline static constexpr auto FrameForces = ESRVReg::t0;
		inline static constexpr auto ClampRanges = ESRVReg::t1;
		inline static constexpr auto Clamps = ESRVReg::t2;
		inline static constexpr auto Shapes = ESRVReg::t3;
		inline static constexpr auto Counters = EUAVReg::u0;
		inline static constexpr auto Bodies = EUAVReg::u1;
		inline static constexpr auto AABB_Idx = EUAVReg::u2;
		inline static constexpr auto AABB_Sort = EUAVReg::u3;
		inline static constexpr auto AABB_Box = EUAVReg::u4;
	};

	GpuIntegrator::GpuIntegrator(Gpu& gpu, EngineConfig const& config)
		: m_gpu(gpu)
		, m_config(config)
		, m_cs_seed_forces()
		, m_cs_integrate()
		, m_r_counters()
		, m_r_bodies()
		, m_r_frame_forces()
		, m_r_aabb_sort()
		, m_r_aabb_idx()
		, m_r_aabb_box()
		, m_r_no_clamps()
		, m_capacity()
		, m_frame_force_capacity()
	{
		// The core integration pipeline remains available for every rigid-body frame.
		{
			auto sig = RootSig(ERootSigFlags::ComputeOnly)
				.U32<cbIntegrate>(EReg::Params)
				.SRV(EReg::ClampRanges)
				.SRV(EReg::Clamps)
				.SRV(EReg::Shapes)
				.UAV(EReg::Counters)
				.UAV(EReg::Bodies)
				.UAV(EReg::AABB_Idx)
				.UAV(EReg::AABB_Sort)
				.UAV(EReg::AABB_Box)
				;

			m_cs_integrate.m_sig = sig.Create(m_gpu, "Physics:IntegrateSig");
			m_cs_integrate.m_pso = ComputePSO(m_cs_integrate.m_sig.get(), shader_code::integrate).Create(m_gpu, "Physics:IntegratePSO");
		}
	}

	// Create the optional force-restoration pipeline when a frame first requests multiple internal substeps.
	void GpuIntegrator::EnsureSeedForcesPipeline()
	{
		if (m_cs_seed_forces.m_pso != nullptr)
			return;

		auto sig = RootSig(ERootSigFlags::ComputeOnly)
			.U32<cbIntegrate>(EReg::Params)
			.SRV(EReg::FrameForces)
			.UAV(EReg::Bodies)
			;

		m_cs_seed_forces.m_sig = sig.Create(m_gpu, "Physics:SeedWorkingForcesSig");
		m_cs_seed_forces.m_pso = ComputePSO(m_cs_seed_forces.m_sig.get(), shader_code::seed_working_forces).Create(m_gpu, "Physics:SeedWorkingForcesPSO");
	}

	// Resize the core buffers and optional immutable force storage to hold 'capacity' bodies.
	// Storage grows geometrically, because bodies are often added one at a time and each reallocation is expensive.
	void GpuIntegrator::ResizeBuffers(GpuJob& job, int capacity, bool retain_frame_forces)
	{
		capacity = std::max(1, capacity);

		if (m_r_counters == nullptr)
		{
			m_r_counters = m_gpu.CreateResource(ResDesc::Buf<GpuCollisionCounters>(1, {}).usage(EUsage::UnorderedAccess), job, "Physics:CollisionCounters");
		}
		if (m_r_no_clamps == nullptr)
		{
			// Root descriptors cannot be null, so integration without drift clamps binds this unread placeholder to both clamp registers.
			m_r_no_clamps = m_gpu.CreateResource(ResDesc::Buf<GpuDriftClampPlane>(1, {}), job, "Physics:NoDriftClamps");
		}
		if (m_r_bodies == nullptr || m_capacity < capacity)
		{
			// The body and bound buffers share one capacity.
			auto const grown = GrowCapacity(capacity, m_capacity);
			m_r_bodies = m_gpu.CreateResource(ResDesc::Buf<GpuRigidBody>(grown, {}).usage(EUsage::UnorderedAccess), job, "Physics:BodyDynamics");
			m_r_aabb_sort = m_gpu.CreateResource(ResDesc::Buf<float>(2 * grown, {}).usage(EUsage::UnorderedAccess), job, "Physics:IntegrateAABB_Sort");
			m_r_aabb_idx = m_gpu.CreateResource(ResDesc::Buf<int>(2 * grown, {}).usage(EUsage::UnorderedAccess), job, "Physics:IntegrateAABB_Idx");
			m_r_aabb_box = m_gpu.CreateResource(ResDesc::Buf<BBox>(grown, {}).usage(EUsage::UnorderedAccess), job, "Physics:IntegrateAABB_Box");
			m_capacity = grown;
		}
		if (retain_frame_forces && (m_r_frame_forces == nullptr || m_frame_force_capacity < capacity))
		{
			m_frame_force_capacity = GrowCapacity(capacity, m_frame_force_capacity);
			m_r_frame_forces = m_gpu.CreateResource(ResDesc::Buf<GpuFrameForce>(m_frame_force_capacity, {}), job, "Physics:FrameForces");
		}
	}

	// Reset the collision counters without changing the body buffer.
	void GpuIntegrator::ResetCounters(GpuJob& job)
	{
		if (m_r_counters == nullptr)
			return;

		{
			job.m_barriers.Transition(m_r_counters.get(), D3D12_RESOURCE_STATE_COPY_DEST);
			job.m_barriers.Commit();

			auto upload_counters = job.m_upload.Alloc<GpuCollisionCounters>(1);
			*upload_counters.ptr<GpuCollisionCounters>() = GpuCollisionCounters{
				.pair_count = 0,
				.contact_count = 0,
			};
			job.m_cmd_list.CopyBufferRegion(m_r_counters.get(), 0, upload_counters);

			job.m_barriers.Transition(m_r_counters.get(), D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
			job.m_barriers.Commit();
		}
	}

	// Upload staged body dynamics and optionally retain immutable forces for later internal substeps.
	void GpuIntegrator::Upload(GpuJob& job, std::span<GpuRigidBody> bodies, bool retain_frame_forces)
	{
		auto body_count = static_cast<int>(bodies.size());
		if (body_count == 0)
			return;

		pix::BeginEvent(job.m_cmd_list.get(), 0xFF9a6ce7, "Physics::Upload");

		// Keep the force replay resources absent unless this frame will actually consume them.
		if (retain_frame_forces)
			EnsureSeedForcesPipeline();
		ResizeBuffers(job, body_count, retain_frame_forces);

		ResetCounters(job);

		// The body upload is the working force seed for the first substep.
		{
			job.m_barriers.Transition(m_r_bodies.get(), D3D12_RESOURCE_STATE_COPY_DEST);
			if (retain_frame_forces)
				job.m_barriers.Transition(m_r_frame_forces.get(), D3D12_RESOURCE_STATE_COPY_DEST);
			job.m_barriers.Commit();

			auto upload_bodies = job.m_upload.template Alloc<GpuRigidBody>(body_count);
			memcpy(upload_bodies.template ptr<GpuRigidBody>(), bodies.data(), body_count * sizeof(GpuRigidBody));
			job.m_cmd_list.CopyBufferRegion(m_r_bodies.get(), 0, upload_bodies);

			// Later substeps restore the CPU-authored force before GPU producers add their state-dependent contributions.
			if (retain_frame_forces)
			{
				auto upload_forces = job.m_upload.template Alloc<GpuFrameForce>(body_count);
				auto frame_forces = upload_forces.template ptr<GpuFrameForce>();
				for (int body_index = 0; body_index != body_count; ++body_index)
				{
					// Sleepers are packed without gravity. Mark their seed (force_lin.w = 1) so CSSeedWorkingForces can correct gravity if the sleep state changes mid-frame.
					auto const& body = bodies[body_index];
					auto force_lin = body.force_lin;
					force_lin.w = (body.state_flags & ERigidBodyStateFlags_Sleeping) != 0 ? 1.0f : 0.0f;
					frame_forces[body_index] = GpuFrameForce{
						.force_ang = body.force_ang,
						.force_lin = force_lin,
					};
				}
				job.m_cmd_list.CopyBufferRegion(m_r_frame_forces.get(), 0, upload_forces);
			}

			job.m_barriers.Transition(m_r_bodies.get(), D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
			if (retain_frame_forces)
				job.m_barriers.Transition(m_r_frame_forces.get(), D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
			job.m_barriers.Commit();
		}

		pix::EndEvent(job.m_cmd_list.get());
	}

	// Restore frame-constant forces before one internal substep.
	void GpuIntegrator::SeedWorkingForces(GpuJob& job, int body_count)
	{
		if (body_count == 0)
			return;

		assert(m_r_bodies != nullptr && m_capacity >= body_count);
		assert(m_r_frame_forces != nullptr);
		assert(m_cs_seed_forces.m_pso != nullptr);

		auto cb_integrate = cbIntegrate{
			.g_body_count = body_count,
		};

		// The seed is read-only for the complete frame while the body accumulator is overwritten for this substep.
		job.m_barriers.Transition(m_r_frame_forces.get(), D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
		job.m_barriers.Transition(m_r_bodies.get(), D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
		job.m_barriers.Commit();

		job.m_cmd_list.SetPipelineState(m_cs_seed_forces.m_pso.get());
		job.m_cmd_list.SetComputeRootSignature(m_cs_seed_forces.m_sig.get());
		job.m_cmd_list.AddComputeRoot32BitConstants(cb_integrate);
		job.m_cmd_list.AddComputeRootShaderResourceView(m_r_frame_forces);
		job.m_cmd_list.AddComputeRootUnorderedAccessView(m_r_bodies);
		job.m_cmd_list.Dispatch((body_count + IntegrateThreadCount - 1) / IntegrateThreadCount, 1, 1);

		job.m_barriers.UAV(m_r_bodies.get()).Commit();
	}

	// Integrate bodies on GPU
	void GpuIntegrator::Integrate(GpuJob& job, int body_count, float dt, int broadphase_sort_axis, DriftClamps const& clamps, ID3D12Resource* shapes)
	{
		if (body_count == 0)
			return;

		assert(m_r_counters != nullptr);
		assert(m_r_bodies != nullptr && m_capacity >= body_count);
		assert(shapes != nullptr);
		assert((clamps.m_body_count == 0) == (clamps.m_ranges == nullptr) && (clamps.m_ranges == nullptr) == (clamps.m_planes == nullptr));

		pix::BeginEvent(job.m_cmd_list.get(), 0xFFbc45f2, "Physics::Integrate");

		cbIntegrate cb_integrate = {
			.g_dt = dt,
			.g_body_count = body_count,
			.g_sleeping_enabled = m_config.sleeping_enabled ? 1 : 0,
			.g_broadphase_aabb_margin = m_config.broadphase_aabb_margin,
			.g_sleep_velocity_threshold_lin = m_config.sleep_velocity_threshold_lin,
			.g_sleep_velocity_threshold_ang = m_config.sleep_velocity_threshold_ang,
			.g_broadphase_sort_axis = broadphase_sort_axis,
			.g_clamp_body_count = clamps.m_body_count,
			.g_clamp_modes = clamps.m_modes,
			.pad0 = 0,
			.pad1 = 0,
			.pad2 = 0,
		};
		auto* clamp_ranges = clamps.m_ranges != nullptr ? clamps.m_ranges : m_r_no_clamps.get();
		auto* clamp_planes = clamps.m_planes != nullptr ? clamps.m_planes : m_r_no_clamps.get();

		// Switch states for resources
		{
			job.m_barriers.Transition(clamp_ranges, D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
			job.m_barriers.Transition(clamp_planes, D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
			job.m_barriers.Transition(shapes, D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
			job.m_barriers.Transition(m_r_counters.get(), D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
			job.m_barriers.Transition(m_r_bodies.get(), D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
			job.m_barriers.Transition(m_r_aabb_idx.get(), D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
			job.m_barriers.Transition(m_r_aabb_sort.get(), D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
			job.m_barriers.Transition(m_r_aabb_box.get(), D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
			job.m_barriers.Commit();
		}

		// Dispatch the compute shader
		{
			job.m_cmd_list.SetPipelineState(m_cs_integrate.m_pso.get());
			job.m_cmd_list.SetComputeRootSignature(m_cs_integrate.m_sig.get());
			job.m_cmd_list.AddComputeRoot32BitConstants(cb_integrate);
			job.m_cmd_list.AddComputeRootShaderResourceView(clamp_ranges);
			job.m_cmd_list.AddComputeRootShaderResourceView(clamp_planes);
			job.m_cmd_list.AddComputeRootShaderResourceView(shapes);
			job.m_cmd_list.AddComputeRootUnorderedAccessView(m_r_counters);
			job.m_cmd_list.AddComputeRootUnorderedAccessView(m_r_bodies);
			job.m_cmd_list.AddComputeRootUnorderedAccessView(m_r_aabb_idx);
			job.m_cmd_list.AddComputeRootUnorderedAccessView(m_r_aabb_sort);
			job.m_cmd_list.AddComputeRootUnorderedAccessView(m_r_aabb_box);

			auto dispatch = (body_count + IntegrateThreadCount - 1) / IntegrateThreadCount;
			job.m_cmd_list.Dispatch(dispatch, 1, 1);

			job.m_barriers.UAV(m_r_counters.get());
			job.m_barriers.UAV(m_r_bodies.get());
			job.m_barriers.UAV(m_r_aabb_idx.get());
			job.m_barriers.UAV(m_r_aabb_sort.get());
			job.m_barriers.UAV(m_r_aabb_box.get());
			job.m_barriers.Commit();
		}

		pix::EndEvent(job.m_cmd_list.get());
	}

	// CPU-side testing: upload bodies, integrate on GPU, readback results. Calls job.Run() internally.
	void GpuIntegrator::Integrate(GpuJob& job, std::span<GpuRigidBody> bodies, std::span<GpuShape const> shapes, float dt, std::span<BBox> aabbs)
	{
		// The shape buffer only needs to outlive this call, because the readback runs the job.
		auto r_shapes = m_gpu.CreateResource(ResDesc::Buf<GpuShape>(std::ssize(shapes), shapes), job, "Physics:IntegrateTestShapes");
		Upload(job, bodies);
		Integrate(job, static_cast<int>(bodies.size()), dt, 0, {}, r_shapes.get());
		Readback(job, bodies, aabbs);
	}

	// Readback data into the provided buffers. 0-length means "don't readback".
	void GpuIntegrator::Readback(GpuJob& job, std::span<GpuRigidBody> bodies, std::span<BBox> aabbs)
	{
		GpuReadbackBuffer::Allocation readback_bodies;
		GpuReadbackBuffer::Allocation readback_aabb_box;

		// Readback bodies and aabbs (if requested)
		{
			if (!bodies.empty())
			{
				job.m_barriers.Transition(m_r_bodies.get(), D3D12_RESOURCE_STATE_COPY_SOURCE);
			}
			if (!aabbs.empty())
			{
				job.m_barriers.Transition(m_r_aabb_box.get(), D3D12_RESOURCE_STATE_COPY_SOURCE);
			}
			job.m_barriers.Commit();

			if (!bodies.empty())
			{
				readback_bodies = job.m_readback.template Alloc<GpuRigidBody>(static_cast<int>(bodies.size()));
				job.m_cmd_list.CopyBufferRegion(readback_bodies, m_r_bodies.get(), 0);
			}
			if (!aabbs.empty())
			{
				readback_aabb_box = job.m_readback.template Alloc<BBox>(static_cast<int>(aabbs.size()));
				job.m_cmd_list.CopyBufferRegion(readback_aabb_box, m_r_aabb_box.get(), 0);
			}
			if (!bodies.empty())
			{
				job.m_barriers.Transition(m_r_bodies.get(), D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
			}
			if (!aabbs.empty())
			{
				job.m_barriers.Transition(m_r_aabb_box.get(), D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
			}
			job.m_barriers.Commit();
		}

		job.Run();

		if (!bodies.empty())
		{
			memcpy(bodies.data(), readback_bodies.template ptr<GpuRigidBody>(), bodies.size() * sizeof(GpuRigidBody));
		}
		if (!aabbs.empty())
		{
			memcpy(aabbs.data(), readback_aabb_box.template ptr<BBox>(), aabbs.size() * sizeof(BBox));
		}
	}

	// Custom deleter implementation (GpuIntegrator is complete here)
	void Deleter<GpuIntegrator>::operator()(GpuIntegrator* p) const
	{
		delete p;
	}
}
