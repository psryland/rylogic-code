//*********************************************
// Physics Engine — GPU Sort and Sweep Compute Shader
//  Copyright (C) Rylogic Ltd 2025
//*********************************************
// This shader performs the 'sweep' step of a sort and sweep.
// It takes a sorted index list, performs AABB overlap tests,
// and outputs a list of potential collision pairs.
#include "pr/hlsl/core.hlsli"
#include "pr/hlsl/vector.hlsli"
#include "pr/hlsl/interop.hlsli"
#include "pr/hlsl/spatial_algebra.hlsli"
#include "pr/hlsl/bounding_box.hlsli"
#include "physics/src/compute/physics_types.hlsli"
#include "physics/src/compute/body_twist.hlsli"

#ifdef __cplusplus
namespace pr::physics {
#endif

// Shader parameters
struct cbSweep
{
	int max_pair_count; // The maximum length of the g_collision_pairs buffer
	int body_count;
	int sleeping_enabled;
	int sleep_island_count;
	int deferred_group_count;
	int pad0;
	int pad1;
	int pad2;
};

// Limit serial work per thread; cooperative groups finish longer intervals.
static const int SweepSerialWalkLength = SweepThreadCount;

// One bit per surviving leaf in StorePair's uint mask.
static const int SweepLeafChunkSize = 32;

// Optional constants for the filtered entry point. Keeping these in b1 lets the ordinary entry point retain its exact root contract.
struct cbSweepFilter
{
	uint collision_exclusion_mask;
	uint pad0;
	uint pad1;
	uint pad2;
};

// Shader Resources
ConstantBuffer<cbSweep> resource(g, b0);
ConstantBuffer<cbSweepFilter> resource(g_filter, b1);
RWStructuredBuffer<GpuCollisionCounters> resource(g_counters, u0);
RWStructuredBuffer<GpuCollisionPair> resource(g_collision_pairs, u1);
RWStructuredBuffer<DispatchArguments> resource(g_dispatch_args, u2);
RWStructuredBuffer<GpuDeferredSweep> resource(g_deferred_sweeps, u3);
StructuredBuffer<GpuRigidBody> resource(g_bodies, t0);
StructuredBuffer<int> resource(g_aabb_idx, t1);
StructuredBuffer<BBox> resource(g_aabb_box, t2);
StructuredBuffer<GpuSleepIsland> resource(g_sleep_islands, t3);
StructuredBuffer<GpuShape> resource(g_shapes, t4);
StructuredBuffer<GpuCollisionExclusion> resource(g_collision_exclusions, t5);

odr bool DynamicBody(in_(GpuRigidBody) body)
{
	return body.os_com_and_invmass.w > 0.0f &&
		!AllSet(body.state_flags, ERigidBodyStateFlags_Static);
}

odr bool EffectiveAwake(in_(GpuRigidBody) body)
{
	if (!DynamicBody(body))
		return false;

	if (g.sleeping_enabled == 0 || !AllSet(body.state_flags, ERigidBodyStateFlags_Sleeping))
		return true;

	int island_id = body.sleep.island_id;
	return island_id >= 0 && island_id < g.sleep_island_count &&
		AnySet(g_sleep_islands[island_id].flags, GpuSleepIslandFlags_Disturbed);
}

odr bool CachedBoundsOverlap(int body_a, int body_b)
{
	return g_aabb_box[body_a].IsIntersection(g_aabb_box[body_b]);
}

// Suppress non-adjacent same-tree pairs when either link opts out; adjacent pairs are governed independently by the linear parent-exclusion table.
odr bool ArticulationSelfCollisionExcluded(int body_idx_a, int body_idx_b, in_(GpuRigidBody) body_a, in_(GpuRigidBody) body_b)
{
	uint metadata_a = body_a.articulation_collision;
	uint metadata_b = body_b.articulation_collision;
	if (!AllSet(metadata_a, GpuBodyArticulationCollision_Proxy) || !AllSet(metadata_b, GpuBodyArticulationCollision_Proxy))
		return false;

	uint identity_a = metadata_a & GpuBodyArticulationCollision_IdentityMask;
	uint identity_b = metadata_b & GpuBodyArticulationCollision_IdentityMask;
	if (identity_a != identity_b)
		return false;

	bool adjacent =
		body_a.colour_used == (uint)body_idx_b + 1U ||
		body_b.colour_used == (uint)body_idx_a + 1U;
	return
		!adjacent &&
		(!AllSet(metadata_a, GpuBodyArticulationCollision_CollideSelf) ||
		 !AllSet(metadata_b, GpuBodyArticulationCollision_CollideSelf));
}

// Mix the encoded canonical body pair using the same 32-bit operations as the CPU table builder.
odr uint CollisionExclusionHash(uint body_idx_a_plus_one, uint body_idx_b_plus_one)
{
	uint hash = body_idx_a_plus_one * 0x9E3779B9U;
	hash ^= body_idx_b_plus_one + 0x85EBCA6BU + (hash << 6) + (hash >> 2);
	hash ^= hash >> 16;
	hash *= 0x7FEB352DU;
	hash ^= hash >> 15;
	return hash;
}

// Return true when this canonical body pair appears in the half-full open-addressed exclusion table.
odr bool CollisionExcluded(int body_idx_a, int body_idx_b)
{
	uint key_a = (uint)min(body_idx_a, body_idx_b) + 1U;
	uint key_b = (uint)max(body_idx_a, body_idx_b) + 1U;
	uint slot = CollisionExclusionHash(key_a, key_b) & g_filter.collision_exclusion_mask;
	for (uint probe = 0; probe <= g_filter.collision_exclusion_mask; ++probe)
	{
		GpuCollisionExclusion entry = g_collision_exclusions[slot];
		if (entry.body_idx_a_plus_one == 0)
			return false;
		if (entry.body_idx_a_plus_one == key_a && entry.body_idx_b_plus_one == key_b)
			return true;
		slot = (slot + 1U) & g_filter.collision_exclusion_mask;
	}
	return false;
}

// Append one narrowphase pair. Returns false when the pair buffer is full.
odr bool EmitPair(int idxA, int idxB, int shape_idx_a, int shape_idx_b, int child_idx_a, int child_idx_b, float4x4 b2a, float scale_a, float scale_b)
{
	// Allocate a slot in the collision pairs buffer atomically.
	uint slot;
	InterlockedAdd(g_counters[0].pair_count, 1, slot);
	if (slot >= g.max_pair_count)
		return false;

	// The leaf indices are the stable half of the contact identity that distinguishes leaves of the same body pair from one another.
	GpuCollisionPair pair;
	pair.body_idx_a = idxA;
	pair.body_idx_b = idxB;
	pair.shape_idx_a = shape_idx_a;
	pair.shape_idx_b = shape_idx_b;
	pair.b2a = b2a;
	pair.child_idx_a = child_idx_a;
	pair.child_idx_b = child_idx_b;
	pair.scale_a = scale_a;
	pair.scale_b = scale_b;
	g_collision_pairs[slot] = pair;
	return true;
}

// Emit the narrowphase pairs for two bodies whose bounds overlap.
// The narrowphase only understands convex operands, so a compound body is expanded here into its
// flattened convex leaves. A body with a single convex shape has one leaf and therefore emits
// exactly one pair, which keeps the common case identical to a non-compound scene.
// Returns false when the pair buffer is full, telling the caller to stop emitting.
odr bool StorePair(int rbA_idx, int rbB_idx, in_(GpuRigidBody) rb, in_(GpuRigidBody) other_rb, bool filter_connected)
{
	// Collision filters are a cheap bit test, so check them before the exclusion table lookup
	if (!CollisionFilterPasses(rb.collision_layer, rb.collision_mask, other_rb.collision_layer, other_rb.collision_mask))
		return true;
	if (filter_connected && CollisionExcluded(rbA_idx, rbB_idx))
		return true;

	// Contacts need at least one body that the solver can move, so static and kinematic bodies never pair with each other.
	// A pair is also skipped when nothing in it moves. A moving kinematic body counts as moving, so it can push undisturbed sleepers.
	if (!DynamicBody(rb) && !DynamicBody(other_rb))
		return true;
	if (!EffectiveAwake(rb) && !EffectiveAwake(other_rb) && !MovingKinematicBody(rb) && !MovingKinematicBody(other_rb))
		return true;

	int idxA = min(rbA_idx, rbB_idx);
	int idxB = max(rbA_idx, rbB_idx);

	int root_idx_a = g_bodies[idxA].shape_id;
	int root_idx_b = g_bodies[idxB].shape_id;
	GpuShape root_a = g_shapes[root_idx_a];
	GpuShape root_b = g_shapes[root_idx_b];

	// A compound contributes its leaves, anything else contributes itself. A compound with no leaves
	// has nothing to collide with, so the body pair is silently dropped.
	bool compound_a = root_a.type == SHAPE_ARRAY;
	bool compound_b = root_b.type == SHAPE_ARRAY;
	int count_a = compound_a ? root_a.child_count : 1;
	int count_b = compound_b ? root_b.child_count : 1;
	if (count_a == 0 || count_b == 0)
		return true;

	float4x4 a2w = g_bodies[idxA].o2w;
	float4x4 b2a = mul(g_bodies[idxB].o2w, InvertOrthonormal(a2w));
	float scale_a = g_bodies[idxA].shape_scale;
	float scale_b = g_bodies[idxB].shape_scale;

	// The caller has already established that the two bodies overlap, so a 1x1 expansion must not pay for a second test.
	// A one-leaf compound still has an array root, which the narrowphase cannot dispatch.
	if (count_a * count_b == 1)
		return EmitPair(idxA, idxB, compound_a ? root_a.child_offset : root_idx_a, compound_b ? root_b.child_offset : root_idx_b, 0, 0, b2a, scale_a, scale_b);

	// Long bodies can overlap in world axes while separated along either body's axes. Reject those pairs before visiting any leaves.
	BBox bounds_a = ShapeInstanceBounds(root_a.rb_bbox, scale_a);
	BBox bounds_b = ShapeInstanceBounds(root_b.rb_bbox, scale_b);
	BBox bounds_b_in_a = bounds_b.Transform(b2a);
	if (!bounds_a.IsIntersection(bounds_b_in_a) || !bounds_b.IsIntersection(bounds_a.Transform(InvertOrthonormal(b2a))))
		return true;

	// Each world box contains every leaf shape of its body, so any point where a leaf of A touches a leaf of B lies inside both world boxes.
	// Their intersection, re-bounded in A's frame, therefore culls the leaves on both sides that cannot touch the other body before the pairwise tests.
	// Pairwise testing is done for up to 32 leaves of A at a time so that the surviving A leaves fit in one bit mask.
	BBox ws_overlap = BBox_FromMinMax(max(g_aabb_box[idxA].Min(), g_aabb_box[idxB].Min()), min(g_aabb_box[idxA].Max(), g_aabb_box[idxB].Max()));
	BBox overlap_a = ws_overlap.Transform(InvertOrthonormal(a2w));
	float4 lo = max(overlap_a.Min(), max(bounds_a.Min(), bounds_b_in_a.Min()));
	float4 hi = min(overlap_a.Max(), min(bounds_a.Max(), bounds_b_in_a.Max()));
	if (any(lo.xyz > hi.xyz))
		return true;

	// Only the intersection of all three conservative bounds can contain a contact.
	overlap_a = BBox_FromMinMax(lo, hi);
	for (int chunk = 0; chunk < count_a; chunk += SweepLeafChunkSize)
	{
		// Find the leaves of A in this chunk that reach into the overlap region.
		uint mask_a = 0;
		int chunk_count = min(count_a - chunk, SweepLeafChunkSize);
		for (int k = 0; k != chunk_count; ++k)
		{
			int shape_idx_a = compound_a ? (root_a.child_offset + chunk + k) : root_idx_a;
			if (ShapeInstanceBounds(g_shapes[shape_idx_a].rb_bbox, scale_a).IsIntersection(overlap_a))
				mask_a |= 1U << k;
		}
		if (mask_a == 0)
			continue;

		// Test each leaf of B that reaches into the overlap region against the surviving leaves of A.
		for (int j = 0; j != count_b; ++j)
		{
			int shape_idx_b = compound_b ? (root_b.child_offset + j) : root_idx_b;
			BBox bbox_b = ShapeInstanceBounds(g_shapes[shape_idx_b].rb_bbox, scale_b).Transform(b2a);
			if (!bbox_b.IsIntersection(overlap_a))
				continue;

			for (uint bits = mask_a; bits != 0; bits &= bits - 1)
			{
				int i = chunk + (int)firstbitlow(bits);
				int shape_idx_a = compound_a ? (root_a.child_offset + i) : root_idx_a;
				if (!ShapeInstanceBounds(g_shapes[shape_idx_a].rb_bbox, scale_a).IsIntersection(bbox_b))
					continue;
				if (!EmitPair(idxA, idxB, shape_idx_a, shape_idx_b, i, j, b2a, scale_a, scale_b))
					return false;
			}
		}
	}
	return true;
}

// Test a start bound encountered within body A's interval. Returns false when pair capacity is exhausted.
odr bool SweepCandidate(int rbA_idx, in_(GpuRigidBody) rb, int payload, bool filter_connected)
{
	if ((payload & 1) == 1)
		return true;

	// Reject disjoint cached bounds before loading the candidate body's larger state.
	int rbB_idx = payload >> 1;
	if (!CachedBoundsOverlap(rbA_idx, rbB_idx))
		return true;

	GpuRigidBody other_rb = g_bodies[rbB_idx];
	if (other_rb.shape_id < 0 || ArticulationSelfCollisionExcluded(rbA_idx, rbB_idx, rb, other_rb))
		return true;

	return StorePair(rbA_idx, rbB_idx, rb, other_rb, filter_connected);
}

// Enumerate overlaps for one bound using the selected connected-body filtering mode.
odr void SweepBound(int3 dtid, bool filter_connected)
{
	// 'aabb_idx' is a list of encoded body indices sorted on some axes.
	// There is one thread per aabb_idx array element. Indexes that are 'end' bounds, return early.
	// For indexes that are start bounds, search forward in the index buffer, adding pairs for any overlap that
	// is a full 3D overlap.
	// Since if A overlaps B, then B overlaps A, only add a collision pair if A < B
	// Note: indices are encoded as:
	//   start = (body_index << 1) | 0
	//   end = (body_index << 1) | 1
	
	// The number of bounds in the 'g_aabb_idx' buffer.
	int bounds_count = 2 * g.body_count;

	// The index into 'g_aabb_idx'
	int idx = dtid.x;
	if (idx >= bounds_count)
		return;

	// Only threads on 'start' bounds are needed
	if ((g_aabb_idx[idx] & 1) == 1)
		return;

	// Get the object we're testing against the other objects
	int rbA_idx = g_aabb_idx[idx] >> 1;
	GpuRigidBody rb = g_bodies[rbA_idx];
	if (rb.shape_id < 0)
		return;
	
	// Get the index value that ends our search
	int end_idx = g_aabb_idx[idx] | 1;

	// For compounds larger than one leaf mask, even a short interval can require several expensive expansions.
	// Give each candidate its own lane from the first bound instead of serialising those expansions on one thread.
	int start_bound = idx;
	int prefix = g_shapes[rb.shape_id].child_count > SweepLeafChunkSize ? 0 : SweepSerialWalkLength;
	int walk_limit = min(bounds_count, idx + 1 + prefix);
	for (++idx; idx != walk_limit && g_aabb_idx[idx] != end_idx; ++idx)
	{
		if (!SweepCandidate(rbA_idx, rb, g_aabb_idx[idx], filter_connected))
			return;
	}

	// Every start bound can defer at most once, so body_count slots suffice.
	if (idx == walk_limit && idx != bounds_count)
	{
		uint slot;
		InterlockedAdd(g_counters[0].deferred_sweep_count, 1, slot);
		GpuDeferredSweep deferred;
		deferred.start_bound = start_bound;
		deferred.resume_bound = idx;
		g_deferred_sweeps[slot] = deferred;
	}
}

// The swept body's end bound within the cooperative group's current window.
groupshared int gs_walk_end;

// Finish deferred intervals one group-wide window at a time, retaining every candidate exactly once.
odr void SweepDeferredWalks(int group_id, int group_index, bool filter_connected)
{
	int bounds_count = 2 * g.body_count;
	int deferred_count = min(g_counters[0].deferred_sweep_count, g.body_count);
	for (int item = group_id; item < deferred_count; item += g.deferred_group_count)
	{
		// Recover the body and its end marker from the original start bound.
		GpuDeferredSweep deferred = g_deferred_sweeps[item];
		int payload_a = g_aabb_idx[deferred.start_bound];
		int rbA_idx = payload_a >> 1;
		int end_idx = payload_a | 1;
		GpuRigidBody rb = g_bodies[rbA_idx];
		for (int base = deferred.resume_bound; base < bounds_count; base += SweepThreadCount)
		{
			// The unique end marker determines which lanes still belong to this interval.
			if (group_index == 0)
				gs_walk_end = bounds_count;

			GroupMemoryBarrierWithGroupSync();
			int pos = base + group_index;
			int payload = pos < bounds_count ? g_aabb_idx[pos] : end_idx;
			if (pos < bounds_count && payload == end_idx)
				gs_walk_end = pos;

			GroupMemoryBarrierWithGroupSync();
			int walk_end = gs_walk_end;
			if (pos < walk_end)
				SweepCandidate(rbA_idx, rb, payload, filter_connected);

			// All lanes finish reading the marker before the next window resets it.
			GroupMemoryBarrierWithGroupSync();
			if (walk_end != bounds_count)
				break;
		}
	}
}

// Preserve the original collision-only entry point and resource contract.
numthreads(CSSweep, SweepThreadCount, 1, 1)
void CSSweep(int3 dtid : SV_DispatchThreadID)
{
	SweepBound(dtid, false);
}

// Apply the optional connected-body collision-exclusion table.
numthreads(CSSweepFiltered, SweepThreadCount, 1, 1)
void CSSweepFiltered(int3 dtid : SV_DispatchThreadID)
{
	SweepBound(dtid, true);
}

// Finish deferred walks without connected-body filtering.
numthreads(CSSweepDeferred, SweepThreadCount, 1, 1)
void CSSweepDeferred(int3 gid : SV_GroupID, int gi : SV_GroupIndex)
{
	SweepDeferredWalks(gid.x, gi, false);
}

// Finish deferred walks with the connected-body collision-exclusion table.
numthreads(CSSweepDeferredFiltered, SweepThreadCount, 1, 1)
void CSSweepDeferredFiltered(int3 gid : SV_GroupID, int gi : SV_GroupIndex)
{
	SweepDeferredWalks(gid.x, gi, true);
}

// This shader is dispatched with 1 thread. It calculates the number of thread groups needed for the collision detection
// shader based on the number of pairs found in the sweep step, and writes that to the dispatch arguments buffer.
numthreads(CSCalcCDDispatch, 1,1,1)
void CSCalcCDDispatch(int3 dtid : SV_DispatchThreadID)
{
	uint pair_count = min(g_counters[0].pair_count, g.max_pair_count);
	g_dispatch_args[0].ThreadGroupCountX = (pair_count + CollideThreadCount - 1) / CollideThreadCount;
	g_dispatch_args[0].ThreadGroupCountY = 1;
	g_dispatch_args[0].ThreadGroupCountZ = 1;
}

#ifdef __cplusplus
}
#endif
