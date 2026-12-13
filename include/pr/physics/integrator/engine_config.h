//*********************************************
// Physics Engine
//  Copyright (C) Rylogic Ltd 2016
//*********************************************
#pragma once
#include <cstdint>

namespace pr::compute::shader_cache
{
	struct IShaderCache;
}

namespace pr::physics
{
	struct EngineConfig
	{
		// Maximum number of collision pairs that the engine can handle per frame.
		int max_collision_pairs = 65536;

		// Maximum number of collision events retained across all internal substeps. Storage is
		// allocated only while the Collisions event has subscribers.
		int max_collision_events = 65536;

		// Bound command recording and force-module invocations for a single submitted frame.
		int max_internal_substeps = 64;
		
		// Sleep thresholds: a body can be put to sleep after it stays slow for 'sleep_delay_s'. A body is slow when its centre of mass moves slower than
		// 'sleep_velocity_threshold_lin' (m/s) and its rotation is slow. The rotation is slow when the angular speed is below 'sleep_velocity_threshold_ang'
		// (rad/s), or when rotation moves no point of the body's bounding box faster than 'sleep_velocity_threshold_lin'. The second test lets thin bodies
		// that spin about their long axis come to rest, since contact noise can give them a large angular speed with almost no surface motion.
		bool sleeping_enabled = true;
		float sleep_velocity_threshold_lin = 0.25f;
		float sleep_velocity_threshold_ang = 1.50f;
		float sleep_delay_s = 1.0f;

		// Number of coloured Gauss-Seidel contact solver iterations.
		int solver_iterations = 8;

		// Largest work set that runs each colour sweep as one single-group dispatch instead of one dispatch and barrier per colour.
		// Both forms give the same results; the single-group form is faster for small sets but runs all work in one thread group.
		// Contacts are compared using the previous frame's contact count; constraints use their exact slot count. Zero or less disables the single-group form.
		int fused_colour_sweep_limit = 256;

		// Number of iterations that push-out is distributed over. Each coloured group pushes
		// apart a small amount each iteration so that push out is spread out more evenly.
		int push_out_iterations = 4;

		// Bias contact ordering within near-equal collision-time buckets so impulses propagate
		// through contact dependency chains before downstream/free contacts are solved.
		float broadphase_aabb_margin = 0.0001f;

		// Contact sorting parameters. Contacts are sorted by time of impact (TOI) into discrete buckets,
		// then solved in sorted order. This allows impulses to propagate through long chains of contacts
		float contact_sort_propagation_scale = 1e-3f;
		int contact_sort_shock_iterations = 4;
		float contact_sort_shock_alignment = 1e-5f;
		float contact_sort_shock_min_strength = 1e-5f;
		float contact_sort_shock_decay = 0.98f;

		// Velocity-level Baumgarte bias for shallow penetrations. The bias is real separating momentum that is never removed, so it adds kinetic energy
		// in proportion to penetration depth. It is off by default because the split position correction below clears penetration without changing momentum.
		float penetration_slop = 0.005f;
		float velocity_baumgarte = 0.0f;

		// Position-level split correction. This moves bodies only; momenta are unchanged.
		float position_slop = 0.005f;
		float position_baumgarte = 0.2f;
		float contact_slop_scale = 0.01f;

		// Support contacts use a lower proportional slop so thin stacks do not accumulate
		// visible compression, while non-support impacts keep the more forgiving default.
		float support_contact_slop_scale = 0.005f;
		float warm_start_scale = 0.90f;

		// Persistent D6 constraints share the fixed outer iteration counts above while retaining independent numerical controls.
		float constraint_relaxation = 1.0f;
		float constraint_coupled_relaxation = 0.9f;
		int constraint_coupled_backtrack_limit = 4;
		float constraint_position_relaxation = 1.0f;
		float constraint_position_beta = 0.2f;
		float constraint_max_position_speed = 2.0f;
		float constraint_regularization = 1.0e-6f;
		float constraint_warm_start_factor = 0.85f;

		// Existing deep-penetration positional correction parameters.
		float deep_penetration_threshold = 0.3f;
		float deep_penetration_range = 0.4f;
		float deep_penetration_baumgarte_min = 0.2f;
		float deep_penetration_baumgarte_max = 0.8f;

		// Selective contact refresh runs extra narrowphase/resolve passes over a compacted
		// subset of problematic pairs after the full contact graph has been resolved. Admission uses the final substep's
		// contacts: a dynamic support stack or substantial solved isolated penetration/closing speed enables
		// refresh on the next frame. Four clean frames keep the gate open to avoid toggling near the threshold.
		int selective_refresh_passes = 1;
		int selective_refresh_max_pairs = 512;
		int selective_refresh_body_limit = 256;
		int selective_refresh_contact_limit = 512;
		int selective_refresh_solver_iterations = 12;
		int selective_refresh_position_iterations = 1;
		float selective_refresh_bias_scale = 1.0f;
		float selective_refresh_restitution_scale = 0.0f;

		// Small/medium scenes can afford a stiffer residual solve without making large stress
		// scenes pay the same cost for every selected support contact.
		int selective_refresh_adaptive_body_limit = 256;
		int selective_refresh_adaptive_solver_iterations = 48;

		// Seed selective refresh from support contacts by default, but resolve the refreshed local
		// contact neighbourhood so lateral/friction constraints can still converge with the stack.
		bool selective_refresh_support_only = true;
		bool selective_refresh_resolve_support_only = false;
		float selective_refresh_depth_slop = 0.015f;
		float selective_refresh_support_depth_slop = 0.002f;
		float selective_refresh_closing_speed_slop = 0.02f;
		float selective_refresh_support_alignment = 0.65f;
		float selective_refresh_aabb_margin = 0.03f;

		// Collision filter of the world surfaces (terrain and cylindrical boundary). A body touches them only when its own filter passes
		// against this one (see CollisionFilterPasses). Bit values have no built-in meaning; the defaults match the default body filter.
		std::uint32_t world_collision_layer = 1U;
		std::uint32_t world_collision_mask = 0xFFFFFFFFU;

		// Skip the terrain samples of each 64-sample block that provably cannot touch the terrain within the step. Both settings give the same
		// contacts and drift clamps; disabling it samples every block, which is slower and exists so the two forms can be compared.
		bool terrain_block_culling = true;

		// Enable the D3D12 debug layer on the device the engine creates. It has no effect when the engine borrows a device,
		// whose diagnostics belong to its owner. The debug layer is process-wide and adds a large CPU cost to every GPU call.
		bool device_debug = false;
	};
}
