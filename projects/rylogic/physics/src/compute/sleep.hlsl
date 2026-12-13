//*********************************************
// Physics Engine — GPU Sleep/Wake Compute Shader
//  Copyright (C) Rylogic Ltd 2026
//*********************************************
#include "pr/hlsl/core.hlsli"
#include "pr/hlsl/interop.hlsli"
#include "pr/hlsl/spatial_algebra.hlsli"
#include "pr/hlsl/bounding_box.hlsli"
#include "physics/src/compute/physics_types.hlsli"
#include "physics/src/compute/body_twist.hlsli"

#ifdef __cplusplus
namespace pr::physics {
#endif

struct cbSleep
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

ConstantBuffer<cbSleep> resource(g, b0);
RWStructuredBuffer<GpuSleepIsland> resource(g_sleep_islands, u0);
RWStructuredBuffer<GpuRigidBody> resource(g_rw_bodies, u1);
RWStructuredBuffer<int> resource(g_sleep_parents, u2);
RWStructuredBuffer<GpuSleepIslandStats> resource(g_sleep_stats, u3);
StructuredBuffer<GpuRigidBody> resource(g_bodies, t0);
StructuredBuffer<GpuCollisionCounters> resource(g_counters, t1);
StructuredBuffer<GpuResolveContact> resource(g_contacts, t2);
StructuredBuffer<BBox> resource(g_aabb_box, t3);
StructuredBuffer<int> resource(g_sleep_island_members, t4);

// Sleeping is split into two GPU stages. 'CSDisturbIslands' runs before broadphase and marks existing sleeping islands that have a member whose bounding
// box overlaps an awake body's bounding box. These are the same boxes that broadphase pairs on, so any awake-sleeper broadphase pair belongs to a
// disturbed island. The update kernels run after narrowphase/resolve, using real contacts to build the next set of islands.
static const int SleepIslandNoId = 2147483647;

// True if 'body' is dynamic (ie can go to sleep) as opposed to static (never sleeps)
odr bool DynamicBody(in_(GpuRigidBody) body)
{
	return body.os_com_and_invmass.w > 0.0f &&
		!AllSet(body.state_flags, ERigidBodyStateFlags_Static);
}

// True if 'body' is awake (ie not sleeping)
odr bool ActuallyAwake(in_(GpuRigidBody) body)
{
	return DynamicBody(body) &&
		!AllSet(body.state_flags, ERigidBodyStateFlags_Sleeping);
}

// True if 'body' is below the sleep velocity threshold and can potentially go to sleep
odr bool LowVelocity(in_(GpuRigidBody) body)
{
	// Only bodies with finite mass can sleep
	float inv_mass = body.os_com_and_invmass.w;
	return inv_mass > 0.0f && BelowSleepSpeed(body, g.sleep_velocity_threshold_lin, g.sleep_velocity_threshold_ang);
}

// Find the representative body for a dynamic connected component. Static bodies are stored as parent -1 and are never part of a sleep island.
odr int FindSleepRootNoCompress(int body_idx)
{
	int parent = g_sleep_parents[body_idx];
	if (parent < 0)
		return -1;

	// Walk up the union-find parent chain. The bounded loop avoids a malformed chain becoming an unbounded GPU loop.
	int root = parent;
	for (int i = 0; i != g.body_count; ++i)
	{
		int next = g_sleep_parents[root];
		if (next == root)
			break;

		root = next;
	}

	return root;
}

odr int FindSleepRoot(int body_idx)
{
	int root = FindSleepRootNoCompress(body_idx);
	if (root < 0)
		return -1;

	// Path-compress while walking back from 'body_idx'. This keeps later root lookups cheap in the following update kernels.
	int node = body_idx;
	for (int i = 0; i != g.body_count; ++i)
	{
		int next = g_sleep_parents[node];
		if (next == root)
			break;

		g_sleep_parents[node] = root;
		node = next;
	}

	return root;
}

// Merge the contact components containing 'body_idx_a' and 'body_idx_b'. Only dynamic-dynamic contacts reach this function.
odr void UnionSleepRoots(int body_idx_a, int body_idx_b)
{
	// Link the higher root under the lower one, but only while it is still a root. A compare-exchange never replaces a link that another thread made,
	// so no contact edge is lost and one pass over the contacts joins every component. Links only point to lower body indices, so each component's root
	// is its lowest body index whatever order the threads run in. A failed exchange returns the true parent of the higher node, which is a lower index,
	// so continuing from it always makes progress even if the plain reads in the root walk saw stale links.
	int root_a = FindSleepRootNoCompress(body_idx_a);
	int root_b = FindSleepRootNoCompress(body_idx_b);
	if (root_a < 0 || root_b < 0)
		return;

	for (int i = 0; i != g.body_count && root_a != root_b; ++i)
	{
		int root = min(root_a, root_b);
		int child = max(root_a, root_b);
		int original_parent;
		InterlockedCompareExchange(g_sleep_parents[child], child, root, original_parent);
		if (original_parent == child)
			return;

		int next = FindSleepRootNoCompress(original_parent);
		if (child == root_a)
			root_a = next;
		else
			root_b = next;
	}
}

odr int SleepStatsIslandId(in_(GpuSleepIslandStats) stats, int root)
{
	return stats.island_id != SleepIslandNoId ? stats.island_id : g.island_count + root;
}

numthreads(CSDisturbIslands, SleepThreadCount, 1, 1)
void CSDisturbIslands(int3 dtid : SV_DispatchThreadID)
{
	if (g.sleeping_enabled == 0 || g.island_count == 0)
		return;

	// One thread tests one awake-body/existing-sleeping-island pair. A disturbed island is allowed to enter broadphase, but the island only becomes
	// awake later if narrowphase/resolve finds real contact.
	int pair_idx = dtid.x;
	int pair_count = g.body_count * g.island_count;
	if (pair_idx >= pair_count)
		return;

	int body_idx = pair_idx / g.island_count;
	int island_idx = pair_idx - body_idx * g.island_count;

	// A moving kinematic body disturbs islands like an awake dynamic body. A still one does not, so bodies can sleep on it like on static ground.
	GpuRigidBody body = g_bodies[body_idx];
	if (!ActuallyAwake(body) && !MovingKinematicBody(body))
		return;

	// Ignore invalid, awake, or already-disturbed-free islands. Only valid sleeping islands can be disturbed by moving awake bodies.
	GpuSleepIsland island = g_sleep_islands[island_idx];
	if (!AllSet(island.flags, GpuSleepIslandFlags_Valid | GpuSleepIslandFlags_Sleeping))
		return;

	// The island box contains every member's box, so a miss here rejects the whole island without visiting its members.
	BBox body_bbox_ws = g_aabb_box[body_idx];
	if (!body_bbox_ws.IsIntersection(island.bbox_ws))
		return;

	// The island is disturbed only if a member's own box overlaps the awake body, using the same box and filter tests as broadphase.
	// Testing members individually stops a large or spread-out island being disturbed by a body that only overlaps the gaps between its members.
	for (uint i = 0; i != island.body_count; ++i)
	{
		int member_idx = g_sleep_island_members[island.member_offset + i];
		GpuRigidBody member = g_bodies[member_idx];
		if (!CollisionFilterPasses(body.collision_layer, body.collision_mask, member.collision_layer, member.collision_mask))
			continue;
		if (!g_aabb_box[member_idx].IsIntersection(body_bbox_ws))
			continue;

		InterlockedOr(g_sleep_islands[island_idx].flags, GpuSleepIslandFlags_Disturbed);
		return;
	}
}

numthreads(CSInitSleepState, SleepThreadCount, 1, 1)
void CSInitSleepState(int3 dtid : SV_DispatchThreadID)
{
	if (g.sleeping_enabled == 0)
		return;

	int body_idx = dtid.x;
	if (body_idx >= g.body_count)
		return;

	// Start with every dynamic body as a singleton island candidate. Static bodies get parent -1, so they can collide without joining stacks together.
	GpuRigidBody body = g_rw_bodies[body_idx];
	g_sleep_parents[body_idx] = DynamicBody(body) ? body_idx : -1;
	GpuSleepIslandStats stats = (GpuSleepIslandStats)0;
	stats.flags = GpuSleepIslandStatsFlags_AllLow | GpuSleepIslandStatsFlags_AllReady;
	stats.island_id = SleepIslandNoId;
	g_sleep_stats[body_idx] = stats;
}

numthreads(CSUnionSleepContacts, SleepThreadCount, 1, 1)
void CSUnionSleepContacts(int3 dtid : SV_DispatchThreadID)
{
	if (g.sleeping_enabled == 0)
		return;

	// Union bodies that actually contacted this frame. This builds connected components from real narrowphase contacts, not broadphase overlaps.
	int contact_idx = dtid.x;
	int contact_count = min(g_counters[0].contact_count, g.max_contacts);
	if (contact_idx >= contact_count)
		return;

	GpuResolveContact contact = g_contacts[contact_idx];
	if (
		contact.body_idx_a < 0 || contact.body_idx_a >= g.body_count ||
		contact.body_idx_b < 0 || contact.body_idx_b >= g.body_count)
		return;

	GpuRigidBody body_a = g_rw_bodies[contact.body_idx_a];
	GpuRigidBody body_b = g_rw_bodies[contact.body_idx_b];
	if (DynamicBody(body_a) && DynamicBody(body_b))
		UnionSleepRoots(contact.body_idx_a, contact.body_idx_b);
}

numthreads(CSCanonicaliseSleepRoots, SleepThreadCount, 1, 1)
void CSCanonicaliseSleepRoots(int3 dtid : SV_DispatchThreadID)
{
	if (g.sleeping_enabled == 0)
		return;

	int body_idx = dtid.x;
	if (body_idx >= g.body_count)
		return;

	// Canonicalise the parent array so later loops can use g_sleep_parents[body_idx] directly as the island root/stat index.
	if (g_sleep_parents[body_idx] >= 0)
		g_sleep_parents[body_idx] = FindSleepRoot(body_idx);
}

numthreads(CSReduceSleepStats, SleepThreadCount, 1, 1)
void CSReduceSleepStats(int3 dtid : SV_DispatchThreadID)
{
	if (g.sleeping_enabled == 0)
		return;

	int body_idx = dtid.x;
	if (body_idx >= g.body_count)
		return;

	// Reduce per-body state into per-island stats. An island can only sleep when every member is below the thresholds for long enough. Any member that is
	// moving or never-sleep wakes the whole island, including sleepers accelerated by contact impulses.
	GpuRigidBody body = g_rw_bodies[body_idx];
	int root = g_sleep_parents[body_idx];
	if (root < 0)
		return;

	bool sleeping = AllSet(body.state_flags, ERigidBodyStateFlags_Sleeping);
	bool never_sleep = AllSet(body.state_flags, ERigidBodyStateFlags_NeverSleep);

	// A sleeper moved by position correction (see GpuBodySleepFlags_Displaced) counts as moving, even though its momentum is still zero.
	bool displaced = AnySet(body.sleep.flags, GpuBodySleepFlags_Displaced);
	bool low_velocity = LowVelocity(body) && !displaced;
	float timer_s = low_velocity ? body.sleep.timer_s + g.dt : 0.0f;

	// Ordinary rigid-contact impulses retain the sleeping flag until this decision, so intermediate support impulses cannot reset resting history.
	InterlockedOr(g_sleep_stats[root].flags, GpuSleepIslandStatsFlags_Valid);
	InterlockedAdd(g_sleep_stats[root].body_count, 1);
	if (!low_velocity || never_sleep)
		InterlockedAnd(g_sleep_stats[root].flags, ~GpuSleepIslandStatsFlags_AllLow);
	if ((!sleeping && timer_s < g.sleep_delay_s) || never_sleep)
		InterlockedAnd(g_sleep_stats[root].flags, ~GpuSleepIslandStatsFlags_AllReady);
	if (!low_velocity || never_sleep)
		InterlockedOr(g_sleep_stats[root].flags, GpuSleepIslandStatsFlags_Wake);

	int island_id = body.sleep.island_id;
	if (sleeping && island_id >= 0)
		InterlockedMin(g_sleep_stats[root].island_id, island_id);
}

numthreads(CSApplySleepState, SleepThreadCount, 1, 1)
void CSApplySleepState(int3 dtid : SV_DispatchThreadID)
{
	if (g.sleeping_enabled == 0)
		return;

	int body_idx = dtid.x;
	if (body_idx >= g.body_count)
		return;

	// Apply the island decision back to each body. This is where the transient contact components become persistent sleeping island ids for the next frame.
	GpuRigidBody body = g_rw_bodies[body_idx];
	int root = g_sleep_parents[body_idx];
	if (root < 0)
		return;

	GpuSleepIslandStats stats = g_sleep_stats[root];
	bool sleeping = AllSet(body.state_flags, ERigidBodyStateFlags_Sleeping);
	bool low_velocity = LowVelocity(body);
	bool wake = AnySet(stats.flags, GpuSleepIslandStatsFlags_Wake);
	bool sleep = AllSet(stats.flags, GpuSleepIslandStatsFlags_Valid | GpuSleepIslandStatsFlags_AllLow | GpuSleepIslandStatsFlags_AllReady);

	if (wake)
	{
		// Waking invalidates persisted sleep-island membership, but low awake bodies in the same contact component should keep accumulating sleep time. A
		// single moving neighbour should not erase the settled history for every other body in the island candidate.
		if (sleeping || body.sleep.island_id >= 0)
			body.sleep.generation++;

		body.state_flags = SetFlag(body.state_flags, ERigidBodyStateFlags_Sleeping, false);
		body.sleep.timer_s = (!sleeping && low_velocity) ? body.sleep.timer_s + g.dt : 0.0f;
		body.sleep.island_id = -1;
		body.sleep.flags = 0;
	}
	else if (sleeping)
	{
		// A still-sleeping body stays inert. If it was created asleep, use the contact component to create its first island id.
		body.momentum_ang = float4(0, 0, 0, 0);
		body.momentum_lin = float4(0, 0, 0, 0);
		body.force_ang = float4(0, 0, 0, 0);
		body.force_lin = float4(0, 0, 0, 0);
		body.sleep.timer_s = 0.0f;

		int island_id = SleepStatsIslandId(stats, root);
		if (body.sleep.island_id != island_id)
		{
			body.sleep.island_id = island_id;
			body.sleep.generation++;
		}
	}
	else if (sleep)
	{
		// New sleeping islands use ids above the uploaded island range. The CPU remaps these frame-local GPU ids to stable ids after readback.
		int island_id = SleepStatsIslandId(stats, root);
		body.state_flags = SetFlag(body.state_flags, ERigidBodyStateFlags_Sleeping, true);
		body.momentum_ang = float4(0, 0, 0, 0);
		body.momentum_lin = float4(0, 0, 0, 0);
		body.force_ang = float4(0, 0, 0, 0);
		body.force_lin = float4(0, 0, 0, 0);
		body.sleep.timer_s = 0.0f;
		body.sleep.island_id = island_id;
		body.sleep.generation++;
		body.sleep.flags = 0;
	}
	else
	{
		body.state_flags = SetFlag(body.state_flags, ERigidBodyStateFlags_Sleeping, false);
		body.sleep.timer_s = low_velocity ? body.sleep.timer_s + g.dt : 0.0f;
		body.sleep.island_id = -1;
		body.sleep.flags = 0;
	}

	g_rw_bodies[body_idx] = body;
}

#ifdef __cplusplus
}
#endif
