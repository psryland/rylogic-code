//*********************************************
// Physics Engine — Gathered GPU Frame Output
//  Copyright (C) Rylogic Ltd 2026
//*********************************************
#include "pr/hlsl/core.hlsli"
#include "pr/hlsl/interop.hlsli"
#include "pr/hlsl/spatial_algebra.hlsli"
#include "pr/hlsl/vector.hlsli"
#include "physics/src/compute/physics_types.hlsli"
#include "physics/src/compute/body_twist.hlsli"

#ifdef __cplusplus
namespace pr::physics {
#endif

// Per-dispatch bounds and frame/substep identity.
struct cbFrameOutput
{
	int max_pairs;
	int max_contacts;
	int event_capacity;
	int filter_hidden_proxies;
	int substep_index;
	int substep_count;
	int body_count;
	int articulation_proxy_count;
	int articulation_count;
	int position_count;
	int velocity_count;
	uint frame_stamp;
};

ConstantBuffer<cbFrameOutput> resource(g, b0);
RWStructuredBuffer<GpuCollisionCounters> resource(g_counters, u0);
RWStructuredBuffer<GpuResolveContact> resource(g_contacts, u1);
RWStructuredBuffer<uint> resource(g_contact_order, u2);
RWStructuredBuffer<GpuFrameOutputHeader> resource(g_header, u3);
RWStructuredBuffer<GpuSubstepOutputState> resource(g_substep_state, u4);
RWStructuredBuffer<GpuCollisionEvent> resource(g_events, u5);
RWStructuredBuffer<GpuRigidBody> resource(g_bodies, u6);
RWStructuredBuffer<GpuArticulation> resource(g_articulations, u8);
RWStructuredBuffer<GpuArticulationIntegrationState> resource(g_articulation_states, u9);
RWStructuredBuffer<float> resource(g_articulation_positions, u10);
RWStructuredBuffer<float> resource(g_articulation_velocities, u11);
RWStructuredBuffer<float> resource(g_articulation_accelerations, u12);
RWStructuredBuffer<GpuArticulationFrameOutput> resource(g_output_articulations, u13);
RWStructuredBuffer<float> resource(g_output_positions, u14);
RWStructuredBuffer<float> resource(g_output_velocities, u15);
RWStructuredBuffer<float> resource(g_output_accelerations, u16);

// 16-byte word views of the event stream (u5) and its readback destination (u7), used only by the event copy.
RWStructuredBuffer<uint4> resource(g_event_words, u5);
RWStructuredBuffer<uint4> resource(g_event_readback_words, u7);

// Capture B's post-solve velocity field relative to A at A's model origin, expressed in A space.
void CollisionEventRelativeVelocity(GpuRigidBody body_a, GpuRigidBody body_b, out_(float4) relative_angular, out_(float4) relative_linear)
{
	// Move each centre-of-mass twist to A's model origin, then express the difference in A space
	float3x3 rot_a = (float3x3)body_a.o2w;
	float3x3 rot_b = (float3x3)body_b.o2w;
	BodyTwist twist_a = BodyTwistWS(body_a);
	BodyTwist twist_b = BodyTwistWS(body_b);
	float3 origin_a_ws = body_a.o2w[3].xyz;
	float3 com_a_ws = body_a.o2w[3].xyz + mul(body_a.os_com_and_invmass.xyz, rot_a);
	float3 com_b_ws = body_b.o2w[3].xyz + mul(body_b.os_com_and_invmass.xyz, rot_b);
	float3 velocity_a_ws = twist_a.lin + cross(twist_a.ang, origin_a_ws - com_a_ws);
	float3 velocity_b_ws = twist_b.lin + cross(twist_b.ang, origin_a_ws - com_b_ws);

	relative_angular = float4(mul(rot_a, twist_b.ang - twist_a.ang), 0.0f);
	relative_linear = float4(mul(rot_a, velocity_b_ws - velocity_a_ws), 0.0f);
}

// Snapshot capacity diagnostics and initialise the deterministic event range for one completed substep.
void PrepareSubstepState(inout GpuFrameOutputHeader header, inout GpuSubstepOutputState state)
{
	GpuCollisionCounters counters = g_counters[0];
	int pair_count = max(counters.pair_count, 0);
	int contact_count = max(counters.contact_count, 0);

	header.final_counters = counters;
	header.max_pair_count = max(header.max_pair_count, pair_count);
	header.max_contact_count = max(header.max_contact_count, contact_count);
	header.substep_count = g.substep_count;
	if (header.pair_limit_substep < 0 && g.max_pairs > 0 && pair_count >= g.max_pairs)
		header.pair_limit_substep = g.substep_index;
	if (header.contact_limit_substep < 0 && g.max_contacts > 0 && contact_count >= g.max_contacts)
		header.contact_limit_substep = g.substep_index;

	state = (GpuSubstepOutputState)0;
	state.substep_index = g.substep_index;
}

// Retain capacity diagnostics without binding optional resolver-owned event resources.
numthreads(CSPrepareSubstepOutput, 1, 1, 1)
void CSPrepareSubstepOutput(int3 DTID(dtid))
{
	GpuFrameOutputHeader header = g_header[0];
	GpuSubstepOutputState state = (GpuSubstepOutputState)0;
	PrepareSubstepState(header, state);
	g_header[0] = header;
	g_substep_state[0] = state;
}

// Snapshot counters, compact public contacts when hidden proxies exist, and reserve one deterministic event range.
numthreads(CSCompactCollisionEvents, 1, 1, 1)
void CSCompactCollisionEvents(int3 DTID(dtid))
{
	GpuFrameOutputHeader header = g_header[0];
	GpuSubstepOutputState state = (GpuSubstepOutputState)0;
	PrepareSubstepState(header, state);
	int contact_count = max(header.final_counters.contact_count, 0);
	int retained_contacts = min(contact_count, g.max_contacts);

	// Rigid-only contact order is already public. Articulation frames compact the rigid subset so hidden proxy indices never escape through this ABI.
	int rigid_contact_count = retained_contacts;
	if (g.filter_hidden_proxies != 0)
	{
		rigid_contact_count = 0;
		for (int contact_order_index = 0; contact_order_index != retained_contacts; ++contact_order_index)
		{
			int contact_index = (int)g_contact_order[contact_order_index];
			if (contact_index < 0 || contact_index >= g.max_contacts)
				continue;

			GpuResolveContact contact = g_contacts[contact_index];
			if (
				contact.body_idx_a >= 0 && contact.body_idx_a < g.body_count &&
				contact.body_idx_b >= 0 && contact.body_idx_b < g.body_count)
				g_contact_order[rigid_contact_count++] = (uint)contact_index;
		}
	}

	int event_base = header.event_count;
	int available = max(header.event_capacity - event_base, 0);
	int event_count = min(rigid_contact_count, available);
	if (rigid_contact_count > available)
	{
		header.event_overflow = 1;
		if (header.event_overflow_substep < 0)
			header.event_overflow_substep = g.substep_index;
	}
	header.event_count = event_base + event_count;

	g_header[0] = header;
	state.event_base = event_base;
	state.event_count = event_count;
	g_substep_state[0] = state;
}

// Copy resolved contacts in their deterministic solver order into the frame-wide event stream.
numthreads(CSAppendCollisionEvents, FrameOutputThreadCount, 1, 1)
void CSAppendCollisionEvents(int3 DTID(dtid))
{
	GpuSubstepOutputState state = g_substep_state[0];
	int local_index = dtid.x;
	if (local_index >= state.event_count)
		return;

	int contact_index = (int)g_contact_order[local_index];

	// Every reserved slot is written. An invalid order entry produces an event with no endpoints, so the CPU can report it instead of reading stale data.
	if (contact_index < 0 || contact_index >= g.max_contacts)
	{
		GpuCollisionEvent invalid_event = (GpuCollisionEvent)0;
		invalid_event.body_idx_a = -1;
		invalid_event.body_idx_b = -1;
		invalid_event.substep_index = state.substep_index;
		invalid_event.contact_index = contact_index;
		invalid_event.frame_stamp = g.frame_stamp;
		g_events[state.event_base + local_index] = invalid_event;
		return;
	}

	GpuResolveContact contact = g_contacts[contact_index];
	GpuRigidBody body_a = g_bodies[contact.body_idx_a];
	GpuRigidBody body_b = g_bodies[contact.body_idx_b];
	GpuCollisionEvent collision_event = (GpuCollisionEvent)0;
	collision_event.axis = contact.axis;
	collision_event.contact_point = contact.contact_point;
	for (int manifold_index = 0; manifold_index != GpuContactMaxPoints; ++manifold_index)
		collision_event.manifold[manifold_index] = contact.manifold[manifold_index];
	// Geometry and its frame must come from the same collision sample, before positional correction moves the bodies.
	collision_event.b2a = contact.b2a;
	CollisionEventRelativeVelocity(body_a, body_b, collision_event.relative_velocity_ang, collision_event.relative_velocity_lin);

	// The event reports the whole momentum change the contact caused: the solver accumulator (warm start, normal and friction) plus the uncached bias impulse.
	collision_event.impulse = float4(contact.warmstart_impulse.xyz + contact.bias_impulse * contact.axis.xyz, 0.0f);
	collision_event.body_idx_a = contact.body_idx_a;
	collision_event.body_idx_b = contact.body_idx_b;
	collision_event.mat_id_a = contact.mat_id_a;
	collision_event.mat_id_b = contact.mat_id_b;
	collision_event.depth = contact.depth;
	collision_event.collision_time = contact.collision_time;
	collision_event.feature = contact.feature;
	collision_event.child_idx_a = contact.child_idx_a;
	collision_event.child_idx_b = contact.child_idx_b;
	collision_event.substep_index = state.substep_index;
	collision_event.contact_index = contact_index;
	collision_event.frame_stamp = g.frame_stamp;
	g_events[state.event_base + local_index] = collision_event;
}

// Gather final generalized state and one compact identity/root/status record per articulation.
numthreads(CSGatherFrameArticulations, FrameOutputThreadCount, 1, 1)
void CSGatherFrameArticulations(int3 DTID(dtid))
{
	int index = dtid.x;
	if (index < g.articulation_count)
	{
		GpuArticulation articulation = g_articulations[index];
		GpuArticulationIntegrationState state = g_articulation_states[index];
		GpuArticulationFrameOutput output = (GpuArticulationFrameOutput)0;
		output.root_to_world = articulation.root_to_world;
		output.identity_low = articulation.identity_low;
		output.identity_high = articulation.identity_high;
		output.status = state.status;
		output.iteration_count = state.iteration_count;
		output.residual = state.residual;
		if (g.articulation_proxy_count != 0)
		{
			// Only complete canonical ranges may read root proxy flags; invalid metadata remains observable in the gathered record.
			bool valid_range = articulation.link_offset >= 0 && articulation.link_count > 0 &&
				articulation.link_count <= g.articulation_proxy_count &&
				articulation.link_offset <= g.articulation_proxy_count - articulation.link_count;
			output.sleeping = 2;
			if (valid_range)
				output.sleeping = AllSet(g_bodies[g.body_count + articulation.link_offset].state_flags, ERigidBodyStateFlags_Sleeping) ? 1 : 0;

		}
		g_output_articulations[index] = output;
	}
	if (index < g.position_count)
		g_output_positions[index] = g_articulation_positions[index];
	if (index < g.velocity_count)
	{
		g_output_velocities[index] = g_articulation_velocities[index];
		g_output_accelerations[index] = g_articulation_accelerations[index];
	}
}

// Copy exactly the frame's retained events into CPU-readable memory. The GPU-side count sets the copy length, so the CPU never reads unwritten slots.
// A fixed grid strides over the events, so the dispatch size does not depend on the event count.
// The destination is CPU-cached system memory. Adjacent threads copy adjacent 16-byte words so each wave writes one contiguous span.
// Copying whole events per thread spreads a wave's writes across many separate cache lines, which is many times slower over the bus.
numthreads(CSCopyCollisionEvents, FrameOutputThreadCount, 1, 1)
void CSCopyCollisionEvents(int3 DTID(dtid))
{
	// The header count is final when the readback pass runs. Clamp it so a bad count cannot write past the destination.
	int event_count = clamp(g_header[0].event_count, 0, g.event_capacity);
	int word_count = event_count * (int)(sizeof(GpuCollisionEvent) / 16);
	for (int index = dtid.x; index < word_count; index += FrameOutputThreadCount * FrameOutputEventCopyGroupCount)
		g_event_readback_words[index] = g_event_words[index];
}

#ifdef __cplusplus
}
#endif
