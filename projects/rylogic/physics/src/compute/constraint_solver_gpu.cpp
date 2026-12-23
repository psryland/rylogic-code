//*********************************************
// Physics Engine
//  Copyright (C) Rylogic Ltd 2026
//*********************************************
#include "pr/physics/integrator/engine_config.h"
#include "src/compute/constraint_solver_gpu.h"
#include "src/compute/gpu_capacity.h"
#include "src/compute/shader_code.h"

namespace pr::physics
{
	using namespace ::pr::compute;

	namespace
	{
		// Constant buffer shared by the compiler, colourer, warm-start, and block solver kernels.
		struct alignas(16) cbConstraintSolve
		{
			int block_count;
			int body_count;
			int colour;
			int position_iterations;
			float timestep;
			float relaxation;
			float position_relaxation;
			float position_beta;
			float max_position_speed;
			float regularization;
			float warm_start_factor;
			float warm_start_scale;
			int retain_current_impulses;
			int breakable_count;
			int break_substep_index;
			int schedule_begin;
			int schedule_count;
			int pad0;
			int pad1;
			int pad2;
		};
		static_assert(sizeof(cbConstraintSolve) == 80);

		// Register assignments shared by every persistent-constraint compute entry point.
		struct EReg
		{
			inline static constexpr auto Params = ECBufReg::b0;
			inline static constexpr auto Bodies = EUAVReg::u0;
			inline static constexpr auto Endpoints = ESRVReg::t0;
			inline static constexpr auto Descriptors = ESRVReg::t1;
			inline static constexpr auto Blocks = EUAVReg::u1;
			inline static constexpr auto Rows = EUAVReg::u2;
			inline static constexpr auto State = EUAVReg::u3;
			inline static constexpr auto PseudoVelocities = EUAVReg::u4;
			inline static constexpr auto BreakStates = EUAVReg::u5;
			inline static constexpr auto ColourDispatch = EUAVReg::u6;
			inline static constexpr auto SolveCache = EUAVReg::u7;
			inline static constexpr auto ColourSchedule = ESRVReg::t2;
			inline static constexpr auto ColourMasks = EUAVReg::u8;
		};

		// Compare endpoint semantics while ignoring frame-local body-index changes caused only by submission order.
		bool EndpointChanged(GpuConstraintEndpoint const& lhs, GpuConstraintEndpoint const& rhs)
		{
			auto const semantic_flags = ~GpuConstraintEndpointFlags_ResetWarmStart;
			return
				(lhs.flags & semantic_flags) != (rhs.flags & semantic_flags) ||
				lhs.generation != rhs.generation ||
				lhs.break_force != rhs.break_force ||
				lhs.break_torque != rhs.break_torque;
		}
	}

	// Create pipeline state without allocating feature-dependent buffers.
	GpuConstraintSolver::GpuConstraintSolver(Gpu& gpu, EngineConfig const& config)
		: m_gpu(gpu)
		, m_config(config)
		, m_cs_compile()
		, m_cs_reset_colours()
		, m_cs_assign_colour_level()
		, m_cs_finish_colours()
		, m_cs_apply_warm_start()
		, m_cs_clear_pseudo_velocity()
		, m_cs_prepare_position_solve()
		, m_cs_solve_position()
		, m_cs_apply_position()
		, m_cs_prepare_velocity_solve()
		, m_cs_solve_velocity()
		, m_cs_detect_breakage()
		, m_cs_apply_warm_start_fused()
		, m_cs_solve_position_fused()
		, m_cs_solve_velocity_fused()
		, m_r_endpoints()
		, m_r_descriptors()
		, m_r_blocks()
		, m_r_rows()
		, m_r_state()
		, m_r_pseudo_velocities()
		, m_r_break_states()
		, m_r_colour_dispatch()
		, m_r_solve_cache()
		, m_r_colour_schedule()
		, m_r_colour_masks()
		, m_cmd_sig()
		, m_endpoint_shadow()
		, m_endpoint_identity_shadow()
		, m_descriptor_shadow()
		, m_body_degrees()
		, m_colour_schedule()
		, m_source()
		, m_capacity()
		, m_body_capacity()
		, m_break_capacity()
		, m_slot_count()
		, m_active_count()
		, m_breakable_count()
		, m_colour_count(MaxColours)
		, m_colour_head(MaxColours)
		, m_body_count()
		, m_dispatch_count()
		, m_previous_timestep()
		, m_frame_warm_start_scale()
		, m_retain_current_impulses()
		, m_break_substep_index(-1)
	{
		// Every entry point uses one root layout so phase changes only replace pipeline state.
		auto sig = RootSig(ERootSigFlags::ComputeOnly)
			.U32<cbConstraintSolve>(EReg::Params)
			.UAV(EReg::Bodies)
			.SRV(EReg::Endpoints)
			.SRV(EReg::Descriptors)
			.UAV(EReg::Blocks)
			.UAV(EReg::Rows)
			.UAV(EReg::State)
			.UAV(EReg::PseudoVelocities)
			.UAV(EReg::BreakStates)
			.UAV(EReg::ColourDispatch)
			.UAV(EReg::SolveCache)
			.SRV(EReg::ColourSchedule)
			.UAV(EReg::ColourMasks);
		auto const root_sig = sig.Create(m_gpu, "Physics:ConstraintSolverSig");

		auto compile_step = [&](ComputeStep& step, shader_code::ByteCode const& bytecode, char const* name)
		{
			auto const pso_name = FmtS("Physics:%sPSO", name);
			step.m_sig = root_sig;
			step.m_pso = ComputePSO(step.m_sig.get(), bytecode).Create(m_gpu, pso_name);
		};
		compile_step(m_cs_compile, shader_code::compile_constraints, "CompileConstraints");
		compile_step(m_cs_reset_colours, shader_code::reset_constraint_colours, "ResetConstraintColours");
		compile_step(m_cs_assign_colour_level, shader_code::assign_constraint_colour_level, "AssignConstraintColourLevel");
		compile_step(m_cs_finish_colours, shader_code::finish_constraint_colours, "FinishConstraintColours");
		compile_step(m_cs_apply_warm_start, shader_code::apply_constraint_warm_start, "ApplyConstraintWarmStart");
		compile_step(m_cs_clear_pseudo_velocity, shader_code::clear_constraint_pseudo_velocity, "ClearConstraintPseudoVelocity");
		compile_step(m_cs_prepare_position_solve, shader_code::prepare_constraint_position_solve, "PrepareConstraintPositionSolve");
		compile_step(m_cs_solve_position, shader_code::solve_constraint_position, "SolveConstraintPosition");
		compile_step(m_cs_apply_position, shader_code::apply_constraint_position, "ApplyConstraintPosition");
		compile_step(m_cs_prepare_velocity_solve, shader_code::prepare_constraint_velocity_solve, "PrepareConstraintVelocitySolve");
		compile_step(m_cs_solve_velocity, shader_code::solve_constraint_velocity, "SolveConstraintVelocity");
		compile_step(m_cs_detect_breakage, shader_code::detect_broken_constraints, "DetectBrokenConstraints");
		compile_step(m_cs_apply_warm_start_fused, shader_code::apply_constraint_warm_start_fused, "ApplyConstraintWarmStartFused");
		compile_step(m_cs_solve_position_fused, shader_code::solve_constraint_position_fused, "SolveConstraintPositionFused");
		compile_step(m_cs_solve_velocity_fused, shader_code::solve_constraint_velocity_fused, "SolveConstraintVelocityFused");

		// Colour sweeps read their per-colour group counts from the colouring pass output.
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

	// Create or grow feature-dependent buffers while preserving stable-slot capacity.
	bool GpuConstraintSolver::ResizeBuffers(GpuJob& job, int capacity)
	{
		// Dispatch arguments have fixed size, independent of retained slot capacity.
		if (m_r_colour_dispatch == nullptr)
			m_r_colour_dispatch = m_gpu.CreateResource(ResDesc::Buf<DispatchArguments>(MaxColours, {}).usage(EUsage::UnorderedAccess), job, "Physics:ConstraintColourDispatch");

		capacity = std::max(1, capacity);
		if (m_r_endpoints != nullptr && m_capacity >= capacity)
			return false;

		m_r_endpoints = m_gpu.CreateResource(ResDesc::Buf<GpuConstraintEndpoint>(capacity, {}), job, "Physics:ConstraintEndpoints");
		m_r_descriptors = m_gpu.CreateResource(ResDesc::Buf<GpuD6ConstraintDesc>(capacity, {}), job, "Physics:ConstraintDescriptors");
		m_r_blocks = m_gpu.CreateResource(ResDesc::Buf<GpuConstraintBlock>(capacity, {}).usage(EUsage::UnorderedAccess), job, "Physics:ConstraintBlocks");
		m_r_rows = m_gpu.CreateResource(ResDesc::Buf<GpuConstraintRow>(GpuConstraintRowsPerBlock * capacity, {}).usage(EUsage::UnorderedAccess), job, "Physics:ConstraintRows");
		m_r_state = m_gpu.CreateResource(ResDesc::Buf<GpuConstraintSolverState>(1, {}).usage(EUsage::UnorderedAccess), job, "Physics:ConstraintSolverState");
		m_r_solve_cache = m_gpu.CreateResource(ResDesc::Buf<GpuConstraintSolveCache>(capacity, {}).usage(EUsage::UnorderedAccess), job, "Physics:ConstraintSolveCache");
		m_r_colour_schedule = m_gpu.CreateResource(ResDesc::Buf<GpuConstraintColourTask>(capacity, {}), job, "Physics:ConstraintColourSchedule");
		m_r_colour_masks = m_gpu.CreateResource(ResDesc::Buf<uint32_t>(2 * capacity, {}).usage(EUsage::UnorderedAccess), job, "Physics:ConstraintColourMasks");
		m_capacity = capacity;
		return true;
	}

	// Build the colouring schedule for 'endpoints' and upload it. The schedule buffer has one entry per stable slot.
	void GpuConstraintSolver::UploadColourSchedule(GpuJob& job, std::span<GpuConstraintEndpoint const> endpoints)
	{
		// The caller has detected a changed graph or invalidated storage; retain the rebuilt CPU levels beside the uploaded tasks.
		m_colour_schedule.Build(endpoints);
		auto const task_count = isize(m_colour_schedule.m_tasks);
		if (task_count == 0)
			return;

		// Copy the tasks; the level offsets stay on the CPU and become per-dispatch constants.
		job.m_barriers.Transition(m_r_colour_schedule.get(), D3D12_RESOURCE_STATE_COPY_DEST).Commit();
		auto schedule_upload = job.m_upload.Alloc<GpuConstraintColourTask>(task_count);
		memcpy(schedule_upload.ptr<GpuConstraintColourTask>(), m_colour_schedule.m_tasks.data(), task_count * sizeof(GpuConstraintColourTask));
		job.m_cmd_list.CopyBufferRegion(m_r_colour_schedule.get(), 0, schedule_upload);
		job.m_barriers.Transition(m_r_colour_schedule.get(), D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE).Commit();
	}

	// Create or grow shared rigid pseudo-twist storage for either independent or coupled position correction.
	void GpuConstraintSolver::EnsurePseudoVelocityStorage(GpuJob& job, int body_count)
	{
		if (body_count < 0)
			throw std::invalid_argument("Constraint pseudo-velocity body count cannot be negative");

		m_body_count = body_count;
		if (m_r_pseudo_velocities != nullptr && m_body_capacity >= body_count)
			return;

		// Grow geometrically so that bodies added one at a time rarely reallocate.
		m_body_capacity = GrowCapacity(body_count, m_body_capacity);
		m_r_pseudo_velocities = m_gpu.CreateResource(ResDesc::Buf<GpuConstraintPseudoVelocity>(m_body_capacity, {}).usage(EUsage::UnorderedAccess), job, "Physics:ConstraintPseudoVelocities");
	}

	// Return adequately sized rigid pseudo storage for a shared position solve.
	D3DPtr<ID3D12Resource> GpuConstraintSolver::PseudoVelocityStorage(GpuJob& job, int body_count)
	{
		EnsurePseudoVelocityStorage(job, body_count);
		return m_r_pseudo_velocities;
	}

	// Create or geometrically grow the optional per-slot overload latch.
	void GpuConstraintSolver::EnsureBreakStateStorage(GpuJob& job, int slot_count)
	{
		if (slot_count < 0)
			throw std::invalid_argument("Constraint break-state slot count cannot be negative");
		if (m_r_break_states != nullptr && m_break_capacity >= slot_count)
			return;

		auto const doubled_capacity = m_break_capacity <= std::numeric_limits<int>::max() / 2
			? 2 * m_break_capacity
			: std::numeric_limits<int>::max();
		m_break_capacity = std::max(slot_count, std::max(1, doubled_capacity));
		m_r_break_states = m_gpu.CreateResource(ResDesc::Buf<GpuConstraintBreakState>(m_break_capacity, {}).usage(EUsage::UnorderedAccess), job, "Physics:ConstraintBreakStates");
	}

	// Upload shared frame-local endpoints and changed persistent descriptors, returning whether independent rigid work is active.
	bool GpuConstraintSolver::Upload(GpuJob& job, GpuConstraintUpload const& upload)
	{
		// Record this submission's counts without transferring retained storage ownership for an empty stream.
		m_slot_count = static_cast<int>(upload.m_endpoints.size());
		m_active_count = static_cast<int>(upload.m_rigid_active_count);
		m_breakable_count = static_cast<int>(upload.m_breakable_count);
		m_body_count = 0;
		m_dispatch_count = 0;
		if (m_slot_count == 0)
		{
			// Retained blocks and shadows still belong to their last nonempty source, including pending invalidation.
			m_r_break_states = nullptr;
			m_break_capacity = 0;
			m_breakable_count = 0;
			m_previous_timestep = 0.0f;
			m_frame_warm_start_scale = 0.0f;
			return false;
		}
		if (upload.m_descriptors.size() != upload.m_endpoints.size())
			throw std::invalid_argument("GPU constraint endpoint and descriptor slot counts must match");

		if (upload.m_endpoint_identities.size() != upload.m_endpoints.size())
			throw std::invalid_argument("GPU constraint endpoint identities and endpoint slot counts must match");

		if (m_breakable_count < 0 || m_breakable_count > m_slot_count)
			throw std::invalid_argument("GPU breakable constraint count is outside the stable-slot range");

		// A new descriptor storage shape needs a full copy, independently of exact per-slot warm-start invalidation.
		auto const resized = ResizeBuffers(job, m_slot_count);
		auto const& endpoints = upload.m_endpoints;
		auto endpoint_upload = job.m_upload.Alloc<GpuConstraintEndpoint>(m_slot_count);
		auto const full_descriptor_upload = resized || m_descriptor_shadow.size() != upload.m_descriptors.size();
		auto descriptor_begin = full_descriptor_upload ? 0 : m_slot_count;
		auto descriptor_end = full_descriptor_upload ? m_slot_count : 0;
		auto const reset_all = resized || m_source != upload.m_source;
		auto& runtime_reset_ranges = m_runtime_reset_ranges;
		runtime_reset_ranges.clear();
		auto graph_changed = reset_all || m_endpoint_shadow.size() != endpoints.size() || m_colour_schedule.m_level_offsets.empty();
		auto const graph_flags = GpuConstraintEndpointFlags_Enabled | GpuConstraintEndpointFlags_Coupled;

		// Mark only semantically changed stable slots for warm-start invalidation; packed-body reordering is harmless.
		for (int index = 0; index != m_slot_count; ++index)
		{
			// Slot order, both packed indices, and participation flags define the CPU graph. Disabled indices still affect ColourBound.
			// A shape mismatch already marks the graph changed, so short-circuiting also protects accesses beyond the retained shadow.
			graph_changed = graph_changed ||
				m_endpoint_shadow[index].body_idx_a != endpoints[index].body_idx_a ||
				m_endpoint_shadow[index].body_idx_b != endpoints[index].body_idx_b ||
				((m_endpoint_shadow[index].flags ^ endpoints[index].flags) & graph_flags) != 0;

			// Compare against the retained owner and exact descriptor/endpoint identities before accumulating transfer ranges.
			// A different generation is a new occupant, even when the retained shadow is stale because the set was briefly empty.
			auto const previously_enabled =
				!reset_all &&
				index < isize(m_endpoint_shadow) &&
				m_endpoint_shadow[index].generation == endpoints[index].generation &&
				AllSet(m_endpoint_shadow[index].flags, GpuConstraintEndpointFlags_Enabled);
			auto const currently_enabled = AllSet(endpoints[index].flags, GpuConstraintEndpointFlags_Enabled);
			auto const descriptor_changed =
				resized ||
				index >= isize(m_descriptor_shadow) ||
				std::memcmp(&m_descriptor_shadow[index], &upload.m_descriptors[index], sizeof(GpuD6ConstraintDesc)) != 0;
			auto const endpoint_identity_changed =
				index >= isize(m_endpoint_identity_shadow) ||
				m_endpoint_identity_shadow[index] != upload.m_endpoint_identities[index];
			if (descriptor_changed)
			{
				// Widen, never replace, the envelope so an existing full-copy seed remains full.
				descriptor_begin = std::min(descriptor_begin, index);
				descriptor_end = std::max(descriptor_end, index + 1);
			}
			auto const endpoint_changed =
				reset_all ||
				index >= isize(m_endpoint_shadow) ||
				EndpointChanged(m_endpoint_shadow[index], endpoints[index]) ||
				endpoint_identity_changed;

			// Write the final value once to upload memory. Reset flags never enter the persistent endpoint shadow.
			auto endpoint = endpoints[index];
			if (descriptor_changed || endpoint_changed)
				endpoint.flags |= GpuConstraintEndpointFlags_ResetWarmStart;

			// The upload allocator keeps this range alive through submission.
			endpoint_upload.ptr<GpuConstraintEndpoint>()[index] = endpoint;

			// A newly active slot must not inherit a break latch or row state from an earlier occupant or an immediately repaired constraint.
			if (reset_all || (currently_enabled && !previously_enabled))
			{
				// Consecutive slots share one copy; a gap ends the run without allocating per-slot bookkeeping.
				if (runtime_reset_ranges.empty() || runtime_reset_ranges.back().second != index)
					runtime_reset_ranges.emplace_back(index, index + 1);
				else
					runtime_reset_ranges.back().second = index + 1;
			}
		}

		// Reuse only CPU graph preparation and its transfer; Prepare still executes native colouring for current body dynamics every time.
		if (graph_changed)
		{
			// No second graph key is retained: the endpoint shadow and nonempty level offsets describe the completed preparation.
			m_colour_count = ColourBound(upload.m_endpoints);
			UploadColourSchedule(job, upload.m_endpoints);
		}

		// Clear only newly valid runtime ranges, while a source or capacity replacement resets every retained slot.
		if (!runtime_reset_ranges.empty())
		{
			// Transition once for all accumulated contiguous runs.
			job.m_barriers.Transition(m_r_blocks.get(), D3D12_RESOURCE_STATE_COPY_DEST);
			job.m_barriers.Transition(m_r_rows.get(), D3D12_RESOURCE_STATE_COPY_DEST);
			job.m_barriers.Commit();
			for (auto const& [begin, end] : runtime_reset_ranges)
			{
				// Reset exactly this run's blocks and canonical rows, preserving every intervening retained slot.
				auto const count = end - begin;
				auto block_upload = job.m_upload.Alloc<GpuConstraintBlock>(count);
				std::fill_n(block_upload.ptr<GpuConstraintBlock>(), count, GpuConstraintBlock{
					.body_idx_a = -1,
					.body_idx_b = -1,
					.colour = MaxColours,
				});
				job.m_cmd_list.CopyBufferRegion(m_r_blocks.get(), static_cast<uint64_t>(begin) * sizeof(GpuConstraintBlock), block_upload);
				auto const row_count = GpuConstraintRowsPerBlock * count;
				auto row_upload = job.m_upload.Alloc<GpuConstraintRow>(row_count);
				std::fill_n(row_upload.ptr<GpuConstraintRow>(), row_count, GpuConstraintRow{});
				job.m_cmd_list.CopyBufferRegion(m_r_rows.get(), static_cast<uint64_t>(GpuConstraintRowsPerBlock * begin) * sizeof(GpuConstraintRow), row_upload);
			}
			job.m_barriers.Transition(m_r_blocks.get(), D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
			job.m_barriers.Transition(m_r_rows.get(), D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
			job.m_barriers.Commit();
		}

		// Endpoint indices are frame-local, so upload the complete compact endpoint stream every submitted constrained frame.
		auto const any_descriptor_dirty = descriptor_begin < descriptor_end;
		job.m_barriers.Transition(m_r_endpoints.get(), D3D12_RESOURCE_STATE_COPY_DEST);
		job.m_barriers.Transition(m_r_state.get(), D3D12_RESOURCE_STATE_COPY_DEST);
		if (any_descriptor_dirty)
			job.m_barriers.Transition(m_r_descriptors.get(), D3D12_RESOURCE_STATE_COPY_DEST);

		// Keep the full endpoint upload independent of the persistent descriptor envelope.
		job.m_barriers.Commit();
		job.m_cmd_list.CopyBufferRegion(m_r_endpoints.get(), 0, endpoint_upload);

		// Reset both frame-local words once; later preparation and colouring must preserve all previously reported failures.
		auto state_upload = job.m_upload.Alloc<GpuConstraintSolverState>(1);
		state_upload.ptr<GpuConstraintSolverState>()[0] = GpuConstraintSolverState{};
		job.m_cmd_list.CopyBufferRegion(m_r_state.get(), 0, state_upload);

		// Cover the dirty slots with one upload, trading unchanged interior bytes for fewer allocator and driver submissions.
		if (any_descriptor_dirty)
		{
			// Copying clean interior slots does not change their independently computed warm-start flags.
			auto const count = descriptor_end - descriptor_begin;
			auto descriptor_upload = job.m_upload.Alloc<GpuD6ConstraintDesc>(count);
			memcpy(descriptor_upload.ptr<GpuD6ConstraintDesc>(), upload.m_descriptors.data() + descriptor_begin, count * sizeof(GpuD6ConstraintDesc));
			job.m_cmd_list.CopyBufferRegion(m_r_descriptors.get(), static_cast<uint64_t>(descriptor_begin) * sizeof(GpuD6ConstraintDesc), descriptor_upload);
		}
		job.m_barriers.Transition(m_r_endpoints.get(), D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
		job.m_barriers.Transition(m_r_state.get(), D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
		if (any_descriptor_dirty)
			job.m_barriers.Transition(m_r_descriptors.get(), D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);

		// Finish the stream transitions before initializing optional frame-local latches.
		job.m_barriers.Commit();

		// Break latches are frame-local and exist only when at least one active descriptor has a finite threshold.
		if (m_breakable_count != 0)
		{
			// Start each current generation with no overload or substep recorded.
			EnsureBreakStateStorage(job, m_slot_count);
			auto break_upload = job.m_upload.Alloc<GpuConstraintBreakState>(m_slot_count);
			for (int index = 0; index != m_slot_count; ++index)
			{
				// Stable-slot generations distinguish a new occupant from an earlier break event.
				break_upload.ptr<GpuConstraintBreakState>()[index] = GpuConstraintBreakState{
					.generation = upload.m_endpoints[index].generation,
					.substep_index = -1,
				};
			}
			job.m_barriers.Transition(m_r_break_states.get(), D3D12_RESOURCE_STATE_COPY_DEST).Commit();
			job.m_cmd_list.CopyBufferRegion(m_r_break_states.get(), 0, break_upload);
			job.m_barriers.Transition(m_r_break_states.get(), D3D12_RESOURCE_STATE_UNORDERED_ACCESS).Commit();
		}
		else
		{
			// No active finite threshold needs an overload stream.
			m_r_break_states = nullptr;
			m_break_capacity = 0;
		}

		// Commit the owner and shadows after all required stream writes have been recorded.
		m_endpoint_shadow = upload.m_endpoints;
		m_endpoint_identity_shadow = upload.m_endpoint_identities;
		m_descriptor_shadow = upload.m_descriptors;
		m_source = upload.m_source;
		return m_active_count != 0;
	}

	// Bind the common constraint root signature and resources for one compute step.
	void GpuConstraintSolver::Bind(GpuJob& job, ComputeStep& step, float timestep, int body_count, int colour, int position_iterations, D3DPtr<ID3D12Resource> bodies, ID3D12Resource* colour_dispatch)
	{
		auto const constants = cbConstraintSolve{
			.block_count = m_slot_count,
			.body_count = body_count,
			.colour = colour,
			.position_iterations = position_iterations,
			.timestep = timestep,
			.relaxation = m_config.constraint_relaxation,
			.position_relaxation = m_config.constraint_position_relaxation,
			.position_beta = m_config.constraint_position_beta,
			.max_position_speed = m_config.constraint_max_position_speed,
			.regularization = m_config.constraint_regularization,
			.warm_start_factor = m_config.constraint_warm_start_factor,
			.warm_start_scale = m_frame_warm_start_scale,
			.retain_current_impulses = m_retain_current_impulses ? 1 : 0,
			.breakable_count = m_breakable_count,
			.break_substep_index = m_break_substep_index,
			.schedule_begin = 0,
			.schedule_count = isize(m_colour_schedule.m_tasks),
			.pad0 = 0,
			.pad1 = 0,
			.pad2 = 0,
		};
		job.m_cmd_list.SetPipelineState(step.m_pso.get());
		job.m_cmd_list.SetComputeRootSignature(step.m_sig.get());
		job.m_cmd_list.AddComputeRoot32BitConstants(constants);
		job.m_cmd_list.AddComputeRootUnorderedAccessView(bodies);
		job.m_cmd_list.AddComputeRootShaderResourceView(m_r_endpoints);
		job.m_cmd_list.AddComputeRootShaderResourceView(m_r_descriptors);
		job.m_cmd_list.AddComputeRootUnorderedAccessView(m_r_blocks);
		job.m_cmd_list.AddComputeRootUnorderedAccessView(m_r_rows);
		job.m_cmd_list.AddComputeRootUnorderedAccessView(m_r_state);
		auto* pseudo_velocities = m_r_pseudo_velocities != nullptr ? m_r_pseudo_velocities.get() : m_r_state.get();
		job.m_cmd_list.AddComputeRootUnorderedAccessView(pseudo_velocities);
		auto* break_states = m_r_break_states != nullptr ? m_r_break_states.get() : m_r_state.get();
		job.m_cmd_list.AddComputeRootUnorderedAccessView(break_states);
		job.m_cmd_list.AddComputeRootUnorderedAccessView(colour_dispatch);
		job.m_cmd_list.AddComputeRootUnorderedAccessView(m_r_solve_cache);
		job.m_cmd_list.AddComputeRootShaderResourceView(m_r_colour_schedule);
		job.m_cmd_list.AddComputeRootUnorderedAccessView(m_r_colour_masks);
	}

	// Insert UAV ordering between dependent compiler, colouring, and solver passes.
	void GpuConstraintSolver::CommitUavBarriers(GpuJob& job, D3DPtr<ID3D12Resource> bodies)
	{
		job.m_barriers.UAV(bodies.get());
		job.m_barriers.UAV(m_r_blocks.get());
		job.m_barriers.UAV(m_r_rows.get());
		job.m_barriers.UAV(m_r_state.get());
		job.m_barriers.UAV(m_r_pseudo_velocities.get());
		job.m_barriers.UAV(m_r_solve_cache.get());
		job.m_barriers.Commit();
	}

	// Return an upper bound on the number of colours that greedy colouring can use for 'endpoints'.
	int GpuConstraintSolver::ColourBound(std::span<GpuConstraintEndpoint const> endpoints)
	{
		// The GPU schedule reproduces serial slot-order first-free colouring (see ConstraintColourSchedule::Build). At a slot, each preceding
		// incident slot can occupy at most one colour. The union of the endpoint masks therefore has at most prior_a + prior_b bits, so its
		// first free colour index is at most that sum. Counting inactive slots and treating static bodies as dynamic can only raise the bound.
		m_body_degrees.clear();
		auto bound = 1;
		for (auto const& endpoint : endpoints)
		{
			// Coupled slots belong to the coupled solver and never occupy a rigid colour.
			if (AllSet(endpoint.flags, GpuConstraintEndpointFlags_Coupled))
				continue;

			// Read both preceding counts before counting this slot. A world endpoint (negative index) never limits a colour.
			auto const a = endpoint.body_idx_a;
			auto const b = endpoint.body_idx_b;
			auto const last_body = std::max(a, b);
			if (last_body >= isize(m_body_degrees))
				m_body_degrees.resize(last_body + 1, 0);

			// Future incident slots cannot occupy colours yet, so they do not belong in this bound.
			auto const prior_a = a >= 0 ? m_body_degrees[a] : 0;
			auto const prior_b = b >= 0 ? m_body_degrees[b] : 0;
			bound = std::max(bound, prior_a + prior_b + 1);
			if (a >= 0)
				++m_body_degrees[a];

			// Count each endpoint incidence after measuring the current slot, including repeated endpoint indices.
			if (b >= 0)
				++m_body_degrees[b];
		}

		// Exhaustion uses the existing serial fallback in colour zero, which remains covered even by an otherwise empty bound.
		return std::min(bound, int(MaxColours));
	}

	// Record one colour sweep in the established colour order. Small slot sets use the single-group fused step; larger sets use one pass for each
	// colour below the colour head and one single-group pass for the remaining colours that the colour bound allows.
	void GpuConstraintSolver::RecordColourSweep(GpuJob& job, ComputeStep& per_colour_step, ComputeStep& fused_step, float timestep, int body_count, int position_iterations, D3DPtr<ID3D12Resource> bodies)
	{
		// The slot count is exact on the CPU, so the form is chosen without a GPU readback. Both forms visit the colours in the same order.
		auto const fused = m_config.fused_colour_sweep_limit > 0 && m_slot_count <= m_config.fused_colour_sweep_limit;
		auto& step = fused ? fused_step : per_colour_step;

		// Bind once and flush pending transitions. Only the colour root constant changes between colours.
		Bind(job, step, timestep, body_count, 0, position_iterations, bodies, m_r_state.get());
		job.m_barriers.Commit();

		// Each colour depends on every UAV that earlier colours write (bodies, blocks, rows, state, pseudo velocities and solve cache). One global UAV
		// barrier orders all of them. It records much less driver work than one barrier per resource, and the GPU waits in the same way.
		auto const barriers = std::array{
			D3D12_RESOURCE_BARRIER{
				.Type = D3D12_RESOURCE_BARRIER_TYPE_UAV,
				.Flags = D3D12_RESOURCE_BARRIER_FLAG_NONE,
				.UAV = {.pResource = nullptr},
			},
		};

		// The fused kernel walks every occupied colour inside one group; the trailing barrier orders the whole sweep before later work.
		auto* cmd_list = job.m_cmd_list.get();
		if (fused)
		{
			cmd_list->Dispatch(1, 1, 1);
			cmd_list->ResourceBarrier(static_cast<UINT>(barriers.size()), barriers.data());
			++m_dispatch_count;
			return;
		}

		// Colour zero is occupied whenever any slot is active, so it uses a direct full-grid dispatch. This avoids the high driver cost of
		// recording an indirect dispatch. Serial fallback after colour exhaustion also runs in colour zero; its shader guard lets only thread zero work.
		auto const group_count = static_cast<UINT>((m_slot_count + ConstraintThreadCount - 1) / ConstraintThreadCount);
		cmd_list->Dispatch(group_count, 1, 1);
		cmd_list->ResourceBarrier(static_cast<UINT>(barriers.size()), barriers.data());
		++m_dispatch_count;

		// Later colours may be empty, and empty colours have zero indirect groups. Occupied colours keep the full stable-slot grid, so the solve
		// order and results are unchanged. Colours past the bound are always empty, so they are not recorded. Colours from the head estimate up
		// to the bound run in one single-group tail pass instead, because each indirect pass costs CPU recording time even when it is empty.
		auto const head = std::min(m_colour_head, m_colour_count);
		if (head > 1)
			job.m_cmd_list.Use(m_r_colour_dispatch.get());

		for (int colour = 1; colour < head; ++colour)
		{
			cmd_list->SetComputeRoot32BitConstants(0, 1, &colour, offsetof(cbConstraintSolve, colour) / sizeof(uint32_t));
			cmd_list->ExecuteIndirect(m_cmd_sig.get(), 1, m_r_colour_dispatch.get(), colour * sizeof(DispatchArguments), nullptr, 0);
			cmd_list->ResourceBarrier(static_cast<UINT>(barriers.size()), barriers.data());
			++m_dispatch_count;
		}

		// The fused kernel visits the occupied colours at or above its 'colour' constant in the same ascending order. The estimate is normally
		// one spare colour above the occupied colours, so the tail is normally empty and only covers growth since the estimate was made.
		if (head < m_colour_count)
		{
			Bind(job, fused_step, timestep, body_count, head, position_iterations, bodies, m_r_state.get());
			job.m_barriers.Commit();
			cmd_list->Dispatch(1, 1, 1);
			cmd_list->ResourceBarrier(static_cast<UINT>(barriers.size()), barriers.data());
			++m_dispatch_count;
		}
	}

	// Record the colouring passes, which also write the per-colour indirect arguments that every later sweep in this frame reads.
	void GpuConstraintSolver::RecordColouring(GpuJob& job, float timestep, int body_count, D3DPtr<ID3D12Resource> bodies)
	{
		// Clear body masks, slot colours, and the overflow words. One thread covers one body and one slot.
		auto const groups = [](int count)
		{
			return static_cast<UINT>((std::max(1, count) + ConstraintThreadCount - 1) / ConstraintThreadCount);
		};
		auto const iterations = std::max(1, m_config.push_out_iterations);
		Bind(job, m_cs_reset_colours, timestep, body_count, 0, iterations, bodies, m_r_colour_dispatch.get());
		job.m_cmd_list.Dispatch(groups(std::max(body_count, m_slot_count)), 1, 1);
		++m_dispatch_count;
		CommitUavBarriers(job, bodies);

		// Colour the levels in order. Each level reads the masks written by earlier levels, so only those buffers need ordering between levels.
		auto const uav_barrier = [](ID3D12Resource* resource)
		{
			// UAV ordering does not need the state tracking done by BarrierBatch.
			return D3D12_RESOURCE_BARRIER{
				.Type = D3D12_RESOURCE_BARRIER_TYPE_UAV,
				.Flags = D3D12_RESOURCE_BARRIER_FLAG_NONE,
				.UAV = {.pResource = resource},
			};
		};
		auto const barriers = std::array{
			uav_barrier(m_r_blocks.get()),
			uav_barrier(m_r_state.get()),
			uav_barrier(m_r_colour_masks.get()),
		};
		Bind(job, m_cs_assign_colour_level, timestep, body_count, 0, iterations, bodies, m_r_colour_dispatch.get());
		job.m_barriers.Commit();
		auto* cmd_list = job.m_cmd_list.get();
		auto const& offsets = m_colour_schedule.m_level_offsets;
		for (int level = 0; level != m_colour_schedule.LevelCount(); ++level)
		{
			// Only the level range changes between dispatches.
			auto const range = std::array<int, 2>{ offsets[level], offsets[level + 1] - offsets[level] };
			cmd_list->SetComputeRoot32BitConstants(0, 2, range.data(), offsetof(cbConstraintSolve, schedule_begin) / sizeof(uint32_t));
			cmd_list->Dispatch(groups(range[1]), 1, 1);
			cmd_list->ResourceBarrier(static_cast<UINT>(barriers.size()), barriers.data());
			++m_dispatch_count;
		}

		// Publish the body masks and the indirect arguments. The arguments then become read-only for the rest of the frame.
		Bind(job, m_cs_finish_colours, timestep, body_count, 0, iterations, bodies, m_r_colour_dispatch.get());
		job.m_barriers.Commit();
		job.m_cmd_list.Dispatch(groups(isize(m_colour_schedule.m_tasks)), 1, 1);
		++m_dispatch_count;
		job.m_barriers.Transition(m_r_colour_dispatch.get(), D3D12_RESOURCE_STATE_INDIRECT_ARGUMENT);
		CommitUavBarriers(job, bodies);
	}

	// Compile rows, assign colours, and clear pseudo velocity before any position producer writes; optionally retain applied physical impulses.
	void GpuConstraintSolver::Prepare(GpuJob& job, float timestep, int body_count, D3DPtr<ID3D12Resource> bodies, bool retain_current_impulses)
	{
		if (!Active())
			return;

		pix::BeginEvent(job.m_cmd_list.get(), 0xFF8A5FD3, "Physics::CompileConstraints");

		// Allocate split-correction state only after the optional lane has active work.
		EnsurePseudoVelocityStorage(job, body_count);

		// A continuation recompiles changed geometry but retains the accumulator that has already been applied to authoritative momentum.
		m_retain_current_impulses = retain_current_impulses;
		m_body_count = body_count;
		if (m_retain_current_impulses)
		{
			m_frame_warm_start_scale = 1.0f;
		}
		else
		{
			// Cross-frame warm starts are scaled only across ordinary timestep changes.
			m_frame_warm_start_scale = 0.0f;
			if (m_previous_timestep > 0.0f)
			{
				auto const timestep_ratio = timestep / m_previous_timestep;
				if (timestep_ratio >= 0.25f && timestep_ratio <= 4.0f)
					m_frame_warm_start_scale = m_config.constraint_warm_start_factor * timestep_ratio;
			}
			m_previous_timestep = timestep;
		}

		job.m_barriers.Transition(bodies.get(), D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
		job.m_barriers.Transition(m_r_endpoints.get(), D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
		job.m_barriers.Transition(m_r_descriptors.get(), D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
		job.m_barriers.Transition(m_r_blocks.get(), D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
		job.m_barriers.Transition(m_r_rows.get(), D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
		job.m_barriers.Transition(m_r_state.get(), D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
		job.m_barriers.Transition(m_r_pseudo_velocities.get(), D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
		job.m_barriers.Transition(m_r_colour_dispatch.get(), D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
		job.m_barriers.Transition(m_r_solve_cache.get(), D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
		job.m_barriers.Transition(m_r_colour_masks.get(), D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
		job.m_barriers.Transition(m_r_colour_schedule.get(), D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
		job.m_barriers.Commit();

		auto const group_count = static_cast<UINT>((m_slot_count + ConstraintThreadCount - 1) / ConstraintThreadCount);
		Bind(job, m_cs_compile, timestep, body_count, 0, std::max(1, m_config.push_out_iterations), bodies, m_r_state.get());
		job.m_cmd_list.Dispatch(group_count, 1, 1);
		++m_dispatch_count;
		CommitUavBarriers(job, bodies);

		// Colouring also writes the per-colour indirect arguments that every later sweep in this frame reads.
		RecordColouring(job, timestep, body_count, bodies);

		// Each constrained frame starts with zero pseudo velocity independently of physical momentum.
		Bind(job, m_cs_clear_pseudo_velocity, timestep, body_count, 0, std::max(1, m_config.push_out_iterations), bodies, m_r_state.get());
		job.m_cmd_list.Dispatch(static_cast<UINT>((body_count + ConstraintThreadCount - 1) / ConstraintThreadCount), 1, 1);
		++m_dispatch_count;
		CommitUavBarriers(job, bodies);
		pix::EndEvent(job.m_cmd_list.get());
	}

	// Apply retained physical impulses before the new velocity solve.
	void GpuConstraintSolver::ApplyWarmStart(GpuJob& job, float timestep, int body_count, D3DPtr<ID3D12Resource> bodies)
	{
		if (!Active() || m_retain_current_impulses || m_config.constraint_warm_start_factor <= 0.0f)
			return;

		RecordColourSweep(job, m_cs_apply_warm_start, m_cs_apply_warm_start_fused, timestep, body_count, std::max(1, m_config.push_out_iterations), bodies);
	}

	// Build each block's split-position response once, because transforms and rows are fixed during the position iterations.
	void GpuConstraintSolver::PreparePositionSolve(GpuJob& job, float timestep, int body_count, int position_iterations, D3DPtr<ID3D12Resource> bodies)
	{
		// Skip the build when no position sweep will read it.
		if (!Active() || position_iterations <= 0)
			return;

		Bind(job, m_cs_prepare_position_solve, timestep, body_count, 0, position_iterations, bodies, m_r_state.get());
		job.m_barriers.Commit();
		job.m_cmd_list.Dispatch(static_cast<UINT>((m_slot_count + ConstraintThreadCount - 1) / ConstraintThreadCount), 1, 1);
		++m_dispatch_count;
		CommitUavBarriers(job, bodies);
	}

	// Execute one coloured split-position sweep against initialized shared pseudo velocity without clearing accumulated corrections.
	void GpuConstraintSolver::SolvePositionIteration(GpuJob& job, float timestep, int body_count, int position_iterations, D3DPtr<ID3D12Resource> bodies)
	{
		if (!Active() || position_iterations <= 0)
			return;

		RecordColourSweep(job, m_cs_solve_position, m_cs_solve_position_fused, timestep, body_count, position_iterations, bodies);
	}

	// Integrate converged split pseudo twists once while preserving physical momentum.
	void GpuConstraintSolver::ApplyPosition(GpuJob& job, float timestep, int body_count, int position_iterations, D3DPtr<ID3D12Resource> bodies)
	{
		if (!Active() || position_iterations <= 0 || body_count == 0)
			return;

		Bind(job, m_cs_apply_position, timestep, body_count, 0, position_iterations, bodies, m_r_state.get());
		job.m_cmd_list.Dispatch(static_cast<UINT>((body_count + ConstraintThreadCount - 1) / ConstraintThreadCount), 1, 1);
		++m_dispatch_count;
		CommitUavBarriers(job, bodies);
	}

	// Build each block's physical response once, because transforms and rows are fixed during the velocity iterations.
	void GpuConstraintSolver::PrepareVelocitySolve(GpuJob& job, float timestep, int body_count, D3DPtr<ID3D12Resource> bodies)
	{
		// The cache is only read by the velocity sweeps of an active lane.
		if (!Active())
			return;

		Bind(job, m_cs_prepare_velocity_solve, timestep, body_count, 0, std::max(1, m_config.push_out_iterations), bodies, m_r_state.get());
		job.m_barriers.Commit();
		job.m_cmd_list.Dispatch(static_cast<UINT>((m_slot_count + ConstraintThreadCount - 1) / ConstraintThreadCount), 1, 1);
		++m_dispatch_count;
		CommitUavBarriers(job, bodies);
	}

	// Execute one complete coloured physical block-PGS sweep.
	void GpuConstraintSolver::SolveVelocityIteration(GpuJob& job, float timestep, int body_count, D3DPtr<ID3D12Resource> bodies)
	{
		if (!Active())
			return;

		RecordColourSweep(job, m_cs_solve_velocity, m_cs_solve_velocity_fused, timestep, body_count, std::max(1, m_config.push_out_iterations), bodies);
	}

	// Latch force or torque threshold crossings after one main or selective velocity solve.
	void GpuConstraintSolver::DetectBreakage(GpuJob& job, float timestep, int substep_index, int body_count, D3DPtr<ID3D12Resource> bodies)
	{
		if (m_breakable_count == 0)
			return;
		if (!(timestep > 0.0f) || !std::isfinite(timestep))
			throw std::invalid_argument("Constraint break detection requires a finite positive timestep");
		if (substep_index < 0)
			throw std::invalid_argument("Constraint break detection requires a non-negative substep index");
		if (m_r_break_states == nullptr)
			throw std::logic_error("Constraint break detection requires its optional state resource");

		// All six canonical impulses are already committed before this pass, so one lane can compute and latch each block's load independently.
		m_break_substep_index = substep_index;
		job.m_barriers.Transition(bodies.get(), D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
		job.m_barriers.Transition(m_r_endpoints.get(), D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
		job.m_barriers.Transition(m_r_blocks.get(), D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
		job.m_barriers.Transition(m_r_rows.get(), D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
		job.m_barriers.Transition(m_r_break_states.get(), D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
		job.m_barriers.Commit();

		Bind(job, m_cs_detect_breakage, timestep, body_count, 0, std::max(1, m_config.push_out_iterations), bodies, m_r_state.get());
		auto const group_count = static_cast<UINT>((m_slot_count + ConstraintThreadCount - 1) / ConstraintThreadCount);
		job.m_cmd_list.Dispatch(group_count, 1, 1);
		++m_dispatch_count;
		job.m_barriers.UAV(m_r_blocks.get());
		job.m_barriers.UAV(m_r_break_states.get());
		job.m_barriers.Commit();
		m_break_substep_index = -1;
	}

	// Return the optional full stable-slot break stream for the final frame gather.
	GpuConstraintBreakOutput GpuConstraintSolver::BreakOutput()
	{
		if (m_breakable_count != 0)
		{
			return GpuConstraintBreakOutput{
				.m_states = m_r_break_states.get(),
				.m_slot_count = m_slot_count,
			};
		}

		return {};
	}

	// Return the current nonempty upload's frame-local solver state, or null when no slot stream was submitted.
	ID3D12Resource* GpuConstraintSolver::FrameState()
	{
		return m_slot_count != 0 ? m_r_state.get() : nullptr;
	}

	// Set the number of leading colours that later sweeps record as separate passes.
	void GpuConstraintSolver::SetColourHead(int head)
	{
		// Colour zero always has its own pass because it also hosts the serial fallback after colour exhaustion.
		if (head < 1 || head > MaxColours)
			throw std::invalid_argument(std::format("Constraint colour head {} is outside [1, {}]", head, MaxColours));

		m_colour_head = head;
	}

	// Mirror completed breaks for the next Upload, preserving repair resets and invalidating changed colour graphs.
	void GpuConstraintSolver::AcknowledgeBreaks(std::span<GpuConstraintBreakState const> states)
	{
		// Completed break reports update the retained endpoint shadow before the next Upload compares its graph inputs.
		if (states.empty())
			return;

		if (states.size() != m_endpoint_shadow.size())
			throw std::invalid_argument("Constraint break acknowledgement does not match the retained stable-slot stream");

		for (auto [state, index] : with_index(states))
		{
			// Reject stale reports before changing either graph validity or the warm-start shadow.
			if (!AllSet(state.flags, GpuConstraintBreakFlags_Broken))
				continue;

			if (state.generation != m_endpoint_shadow[index].generation)
				throw std::runtime_error("Constraint break acknowledgement generation does not match the uploaded endpoint");

			// A later disabled upload may match this mutated shadow while the retained tasks still include the broken slot.
			if (AllSet(m_endpoint_shadow[index].flags, GpuConstraintEndpointFlags_Enabled))
				m_colour_schedule.m_level_offsets.clear();

			m_endpoint_shadow[index].flags = SetFlag(m_endpoint_shadow[index].flags, GpuConstraintEndpointFlags_Enabled, false);
		}
	}

	// Force the next upload to clear retained blocks and rebuild the colour graph after an abandoned or failed frame.
	void GpuConstraintSolver::InvalidateRuntimeState()
	{
		// An abandoned recording cannot establish valid schedule storage, including when retained and incoming sources are both null.
		m_colour_schedule.m_level_offsets.clear();
		m_source = nullptr;
		m_previous_timestep = 0.0f;
		m_frame_warm_start_scale = 0.0f;
		m_retain_current_impulses = false;
		m_break_substep_index = -1;
		m_r_break_states = nullptr;
		m_break_capacity = 0;
		m_breakable_count = 0;
		m_body_count = 0;
		m_dispatch_count = 0;
	}

	// True when the most recently uploaded set contains enabled persistent constraints.
	bool GpuConstraintSolver::Active() const
	{
		return m_active_count != 0;
	}

	// Return current logical usage, retained capacities, and the most recent frame dispatch count.
	GpuConstraintSolverStats GpuConstraintSolver::Stats() const
	{
		auto const slot_bytes =
			sizeof(GpuConstraintEndpoint) +
			sizeof(GpuD6ConstraintDesc) +
			sizeof(GpuConstraintBlock) +
			GpuConstraintRowsPerBlock * sizeof(GpuConstraintRow) +
			sizeof(GpuConstraintSolveCache) +
			sizeof(GpuConstraintColourTask) +
			2 * sizeof(uint32_t);
		auto const logical_bytes =
			static_cast<size_t>(m_slot_count) * slot_bytes +
			(m_slot_count != 0 ? sizeof(GpuConstraintSolverState) : 0) +
			static_cast<size_t>(m_body_count) * sizeof(GpuConstraintPseudoVelocity) +
			(m_breakable_count != 0 ? static_cast<size_t>(m_slot_count) * sizeof(GpuConstraintBreakState) : 0);
		auto const allocated_bytes =
			static_cast<size_t>(m_capacity) * slot_bytes +
			(m_r_state != nullptr ? sizeof(GpuConstraintSolverState) : 0) +
			static_cast<size_t>(m_body_capacity) * sizeof(GpuConstraintPseudoVelocity) +
			static_cast<size_t>(m_break_capacity) * sizeof(GpuConstraintBreakState);
		return GpuConstraintSolverStats{
			.m_slot_count = m_slot_count,
			.m_active_count = m_active_count,
			.m_breakable_count = m_breakable_count,
			.m_slot_capacity = m_capacity,
			.m_body_capacity = m_body_capacity,
			.m_break_capacity = m_break_capacity,
			.m_dispatch_count = m_dispatch_count,
			.m_pad0 = 0,
			.m_logical_bytes = logical_bytes,
			.m_allocated_feature_bytes = allocated_bytes,
		};
	}

	// Invalidate retained frame timing when a step does not submit this optional solver lane.
	void GpuConstraintSolver::Deactivate()
	{
		m_slot_count = 0;
		m_active_count = 0;
		m_breakable_count = 0;
		m_previous_timestep = 0.0f;
		m_frame_warm_start_scale = 0.0f;
		m_retain_current_impulses = false;
		m_break_substep_index = -1;
		m_r_break_states = nullptr;
		m_break_capacity = 0;
		m_body_count = 0;
		m_dispatch_count = 0;
	}

	// CPU-side testing: upload, solve, and read back bodies and runtime state in one GPU job.
	void GpuConstraintSolver::Solve(GpuJob& job, float timestep, GpuConstraintUpload const& upload, std::span<GpuRigidBody> bodies, std::span<GpuConstraintBlock> blocks, std::span<GpuConstraintRow> rows, std::span<GpuConstraintBreakState> break_states)
	{
		if (blocks.size() != 0 && blocks.size() < upload.m_endpoints.size())
			throw std::invalid_argument("Constraint block readback span is smaller than the stable-slot stream");
		if (rows.size() != 0 && rows.size() < GpuConstraintRowsPerBlock * upload.m_endpoints.size())
			throw std::invalid_argument("Constraint row readback span is smaller than the canonical stable-slot stream");
		if (break_states.size() != 0 && break_states.size() < upload.m_endpoints.size())
			throw std::invalid_argument("Constraint break-state readback span is smaller than the stable-slot stream");

		auto const body_count = static_cast<int>(bodies.size());
		auto r_bodies = m_gpu.CreateResource(ResDesc::Buf<GpuRigidBody>(std::max(1, body_count), {}).usage(EUsage::UnorderedAccess), job, "Physics:ConstraintTestBodies");
		job.m_barriers.Transition(r_bodies.get(), D3D12_RESOURCE_STATE_COPY_DEST);
		job.m_barriers.Commit();
		auto body_upload = job.m_upload.Alloc<GpuRigidBody>(std::max(1, body_count));
		memcpy(body_upload.ptr<GpuRigidBody>(), bodies.data(), bodies.size_bytes());
		job.m_cmd_list.CopyBufferRegion(r_bodies.get(), 0, body_upload);
		job.m_barriers.Transition(r_bodies.get(), D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
		job.m_barriers.Commit();

		if (Upload(job, upload))
		{
			Prepare(job, timestep, body_count, r_bodies);
			ApplyWarmStart(job, timestep, body_count, r_bodies);
			PreparePositionSolve(job, timestep, body_count, m_config.push_out_iterations, r_bodies);
			for (int iteration = 0; iteration != std::max(0, m_config.push_out_iterations); ++iteration)
				SolvePositionIteration(job, timestep, body_count, m_config.push_out_iterations, r_bodies);
			ApplyPosition(job, timestep, body_count, m_config.push_out_iterations, r_bodies);
			PrepareVelocitySolve(job, timestep, body_count, r_bodies);
			for (int iteration = 0; iteration != std::max(0, m_config.solver_iterations); ++iteration)
				SolveVelocityIteration(job, timestep, body_count, r_bodies);
			DetectBreakage(job, timestep, 0, body_count, r_bodies);
		}
		// Gather optional body, block, row, and break diagnostics into the same readback transaction.
		job.m_barriers.Transition(r_bodies.get(), D3D12_RESOURCE_STATE_COPY_SOURCE);
		if (!blocks.empty())
			job.m_barriers.Transition(m_r_blocks.get(), D3D12_RESOURCE_STATE_COPY_SOURCE);
		if (!rows.empty())
			job.m_barriers.Transition(m_r_rows.get(), D3D12_RESOURCE_STATE_COPY_SOURCE);
		if (!break_states.empty() && m_r_break_states != nullptr)
			job.m_barriers.Transition(m_r_break_states.get(), D3D12_RESOURCE_STATE_COPY_SOURCE);
		job.m_barriers.Commit();
		auto body_readback = job.m_readback.Alloc<GpuRigidBody>(std::max(1, body_count));
		job.m_cmd_list.CopyBufferRegion(body_readback, r_bodies.get(), 0);
		auto block_readback = ReadbackAlloc{};
		auto row_readback = ReadbackAlloc{};
		auto break_readback = ReadbackAlloc{};
		if (!blocks.empty())
		{
			block_readback = job.m_readback.Alloc<GpuConstraintBlock>(static_cast<int>(upload.m_endpoints.size()));
			job.m_cmd_list.CopyBufferRegion(block_readback, m_r_blocks.get(), 0);
		}
		if (!rows.empty())
		{
			row_readback = job.m_readback.Alloc<GpuConstraintRow>(GpuConstraintRowsPerBlock * static_cast<int>(upload.m_endpoints.size()));
			job.m_cmd_list.CopyBufferRegion(row_readback, m_r_rows.get(), 0);
		}
		if (!break_states.empty() && m_r_break_states != nullptr)
		{
			break_readback = job.m_readback.Alloc<GpuConstraintBreakState>(static_cast<int>(upload.m_endpoints.size()));
			job.m_cmd_list.CopyBufferRegion(break_readback, m_r_break_states.get(), 0);
		}
		job.Run();

		memcpy(bodies.data(), body_readback.ptr<GpuRigidBody>(), bodies.size_bytes());
		if (!blocks.empty())
			memcpy(blocks.data(), block_readback.ptr<GpuConstraintBlock>(), upload.m_endpoints.size() * sizeof(GpuConstraintBlock));
		if (!rows.empty())
			memcpy(rows.data(), row_readback.ptr<GpuConstraintRow>(), GpuConstraintRowsPerBlock * upload.m_endpoints.size() * sizeof(GpuConstraintRow));
		if (!break_states.empty())
		{
			if (m_r_break_states == nullptr)
				std::fill(break_states.begin(), break_states.end(), GpuConstraintBreakState{});
			else
				memcpy(break_states.data(), break_readback.ptr<GpuConstraintBreakState>(), upload.m_endpoints.size() * sizeof(GpuConstraintBreakState));
		}
	}

	// Custom deleter implementation keeps the incomplete type out of public Engine headers.
	void Deleter<GpuConstraintSolver>::operator()(GpuConstraintSolver* solver) const
	{
		delete solver;
	}
}
