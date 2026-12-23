//*********************************************
// Physics Engine
//  Copyright (C) Rylogic Ltd 2026
//*********************************************
#pragma once
#include "pr/physics/forward.h"
#include "src/constraint/constraint_gpu.h"
#include "src/utility/gpu.h"

namespace pr::physics
{
	struct GpuCoupledConstraintPrepare;
	struct GpuCoupledConstraintPosition;
	struct GpuCoupledConstraintVelocity;
#if PR_UNITTESTS
	namespace tests
	{
		// Native fixtures observe completed uploads and retained graph preparation.
		struct TestClass_ConstraintUploadBookkeepingTests;
		struct TestClass_ConstraintColourBoundTests;
		struct TestClass_ConstraintColourReuseTests;
	}
#endif

	// Observable stable-slot storage and dispatch costs for the optional persistent-constraint lane.
	struct GpuConstraintSolverStats
	{
		int m_slot_count;
		int m_active_count;
		int m_breakable_count;
		int m_slot_capacity;
		int m_body_capacity;
		int m_break_capacity;
		int m_dispatch_count;
		int m_pad0;
		size_t m_logical_bytes;
		size_t m_allocated_feature_bytes;
	};

	// Optional stable-slot overload stream copied into the frame's single packed readback.
	struct GpuConstraintBreakOutput
	{
		ID3D12Resource* m_states = nullptr;
		int m_slot_count = 0;
	};

	// Lazily allocated GPU lane for persistent rigid D6 constraints.
	struct GpuConstraintSolver
	{
	private:
		friend GpuCoupledConstraintPrepare;
		friend GpuCoupledConstraintPosition;
		friend GpuCoupledConstraintVelocity;
#if PR_UNITTESTS
		friend tests::TestClass_ConstraintUploadBookkeepingTests;
		friend tests::TestClass_ConstraintColourBoundTests;
		friend tests::TestClass_ConstraintColourReuseTests;
#endif

		Gpu& m_gpu;
		EngineConfig const& m_config;
		ComputeStep m_cs_compile;
		ComputeStep m_cs_reset_colours;
		ComputeStep m_cs_assign_colour_level;
		ComputeStep m_cs_finish_colours;
		ComputeStep m_cs_apply_warm_start;
		ComputeStep m_cs_clear_pseudo_velocity;
		ComputeStep m_cs_prepare_position_solve;
		ComputeStep m_cs_solve_position;
		ComputeStep m_cs_apply_position;
		ComputeStep m_cs_prepare_velocity_solve;
		ComputeStep m_cs_solve_velocity;
		ComputeStep m_cs_detect_breakage;
		ComputeStep m_cs_apply_warm_start_fused;
		ComputeStep m_cs_solve_position_fused;
		ComputeStep m_cs_solve_velocity_fused;
		D3DPtr<ID3D12Resource> m_r_endpoints;
		D3DPtr<ID3D12Resource> m_r_descriptors;
		D3DPtr<ID3D12Resource> m_r_blocks;
		D3DPtr<ID3D12Resource> m_r_rows;
		D3DPtr<ID3D12Resource> m_r_state;
		D3DPtr<ID3D12Resource> m_r_pseudo_velocities;
		D3DPtr<ID3D12Resource> m_r_break_states;
		D3DPtr<ID3D12Resource> m_r_colour_dispatch;
		D3DPtr<ID3D12Resource> m_r_solve_cache;
		D3DPtr<ID3D12Resource> m_r_colour_schedule;
		D3DPtr<ID3D12Resource> m_r_colour_masks;
		D3DPtr<ID3D12CommandSignature> m_cmd_sig;
		std::vector<GpuConstraintEndpoint> m_endpoint_shadow;
		std::vector<ConstraintEndpointIdentity> m_endpoint_identity_shadow;
		std::vector<GpuD6ConstraintDesc> m_descriptor_shadow;
		std::vector<std::pair<int, int>> m_runtime_reset_ranges;
		std::vector<int> m_body_degrees;

		// Empty level offsets mean invalid preparation; a built graph with no tasks has the valid offsets {0}.
		ConstraintColourSchedule m_colour_schedule;

		// Owner of retained slot shadows and runtime blocks; empty uploads do not transfer their ownership.
		ConstraintSet const* m_source;
		int m_capacity;
		int m_body_capacity;
		int m_break_capacity;
		int m_slot_count;
		int m_active_count;
		int m_breakable_count;
		int m_colour_count;
		int m_colour_head;
		int m_body_count;
		int m_dispatch_count;
		float m_previous_timestep;
		float m_frame_warm_start_scale;
		bool m_retain_current_impulses;
		int m_break_substep_index;

	public:

		// Create pipeline state without allocating feature-dependent buffers.
		explicit GpuConstraintSolver(Gpu& gpu, EngineConfig const& config);

		// Upload shared frame-local endpoints and changed persistent descriptors, returning whether independent rigid work is active.
		bool Upload(GpuJob& job, GpuConstraintUpload const& upload);

		// Compile rows, assign colours, and clear pseudo velocity before any position producer writes; optionally retain applied physical impulses.
		void Prepare(GpuJob& job, float timestep, int body_count, D3DPtr<ID3D12Resource> bodies, bool retain_current_impulses = false);

		// Apply retained physical impulses before the new velocity solve.
		void ApplyWarmStart(GpuJob& job, float timestep, int body_count, D3DPtr<ID3D12Resource> bodies);

		// Build each block's split-position response once before the position iterations. Call after every position producer is initialized.
		void PreparePositionSolve(GpuJob& job, float timestep, int body_count, int position_iterations, D3DPtr<ID3D12Resource> bodies);

		// Execute one coloured split-position sweep using already initialized shared pseudo velocity, without clearing it or changing physical momentum.
		void SolvePositionIteration(GpuJob& job, float timestep, int body_count, int position_iterations, D3DPtr<ID3D12Resource> bodies);

		// Apply converged pseudo twists to body transforms after all split-position iterations.
		void ApplyPosition(GpuJob& job, float timestep, int body_count, int position_iterations, D3DPtr<ID3D12Resource> bodies);

		// Return adequately sized rigid pseudo storage for a shared position solve; the caller initializes it before use.
		D3DPtr<ID3D12Resource> PseudoVelocityStorage(GpuJob& job, int body_count);

		// Build each block's physical response once before the velocity iterations. Call after the last body transform change in the substep.
		void PrepareVelocitySolve(GpuJob& job, float timestep, int body_count, D3DPtr<ID3D12Resource> bodies);

		// Execute one complete coloured physical block-PGS sweep.
		void SolveVelocityIteration(GpuJob& job, float timestep, int body_count, D3DPtr<ID3D12Resource> bodies);

		// Latch force or torque threshold crossings after one main or selective velocity solve.
		void DetectBreakage(GpuJob& job, float timestep, int substep_index, int body_count, D3DPtr<ID3D12Resource> bodies);

		// Return the optional full stable-slot break stream for the final frame gather.
		GpuConstraintBreakOutput BreakOutput();

		// Return the current nonempty upload's frame-local solver state, or null when no slot stream was submitted.
		ID3D12Resource* FrameState();

		// Set the number of leading colours that later sweeps record as separate passes. Colours at or above 'head' run in one single-group pass,
		// so any head in [1, MaxColours] gives the same results; a head close to the occupied colour count records the least work.
		void SetColourHead(int head);

		// Mirror completed breaks for the next Upload, preserving repair resets and invalidating changed colour graphs.
		void AcknowledgeBreaks(std::span<GpuConstraintBreakState const> states);

		// Force the next upload to clear retained blocks and rebuild the colour graph after an abandoned or failed frame.
		void InvalidateRuntimeState();

		// True when the most recently uploaded set contains enabled independent rigid constraints.
		bool Active() const;

		// Return current logical usage, retained capacities, and the most recent frame dispatch count.
		GpuConstraintSolverStats Stats() const;

		// Invalidate retained frame timing when a step does not submit this optional solver lane.
		void Deactivate();

		// CPU-side testing: upload, solve, and read back bodies and runtime state in one GPU job.
		void Solve(GpuJob& job, float timestep, GpuConstraintUpload const& upload, std::span<GpuRigidBody> bodies, std::span<GpuConstraintBlock> blocks = {}, std::span<GpuConstraintRow> rows = {}, std::span<GpuConstraintBreakState> break_states = {});

	private:

		// Create or grow feature-dependent buffers while preserving stable-slot capacity.
		bool ResizeBuffers(GpuJob& job, int capacity);

		// Create or grow shared rigid pseudo-twist storage for either independent or coupled position correction.
		void EnsurePseudoVelocityStorage(GpuJob& job, int body_count);

		// Create or geometrically grow the optional per-slot overload latch.
		void EnsureBreakStateStorage(GpuJob& job, int slot_count);

		// Build the colouring schedule for 'endpoints' and upload it. The schedule buffer has one entry per stable slot.
		void UploadColourSchedule(GpuJob& job, std::span<GpuConstraintEndpoint const> endpoints);

		// Record the colouring passes, which also write the per-colour indirect arguments that every later sweep in this frame reads.
		void RecordColouring(GpuJob& job, float timestep, int body_count, D3DPtr<ID3D12Resource> bodies);

		// Bind the common constraint root signature and resources for one compute step.
		// 'colour_dispatch' is written only by the colouring step. Other steps must pass a UAV-state placeholder, because the arguments buffer is
		// in the indirect-argument state while the colour sweeps read it.
		void Bind(GpuJob& job, ComputeStep& step, float timestep, int body_count, int colour, int position_iterations, D3DPtr<ID3D12Resource> bodies, ID3D12Resource* colour_dispatch);

		// Insert UAV ordering between dependent compiler, colouring, and solver passes.
		void CommitUavBarriers(GpuJob& job, D3DPtr<ID3D12Resource> bodies);

		// Return an upper bound on the number of colours that greedy colouring can use for 'endpoints'.
		int ColourBound(std::span<GpuConstraintEndpoint const> endpoints);

		// Record one colour sweep in the established colour order. Small slot sets use the single-group fused step; larger sets use one indirect pass for
		// each colour that the colour bound allows.
		void RecordColourSweep(GpuJob& job, ComputeStep& per_colour_step, ComputeStep& fused_step, float timestep, int body_count, int position_iterations, D3DPtr<ID3D12Resource> bodies);
	};
}
