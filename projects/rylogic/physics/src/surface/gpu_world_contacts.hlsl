//*********************************************
// Physics Engine
//  Copyright (C) Rylogic Ltd 2026
//*********************************************
#include "pr/hlsl/core.hlsli"
#include "pr/hlsl/vector.hlsli"
#include "pr/hlsl/spatial_algebra.hlsli"
#include "src/compute/physics_types.hlsli"
#include "physics/src/compute/shape_contact_feature.hlsli"
#include "physics/src/compute/body_twist.hlsli"
#include "pr/physics/surface/surface_sampling.hlsli"
#include "pr/physics/terrain/landscape/baseline_surface.hlsli"
#include "pr/physics/terrain/landscape/baseline_surface_local.hlsli"
#include "pr/geometry/exclusion_volumes.hlsli"
#include "pr/physics/terrain/exclusion_masks.hlsli"

// Generate contacts between physical shapes and two optional, shapeless world surfaces:
//   mode 0: the procedural heightfield z = height(x,y);
//   mode 1: the inside of a vertical cylinder, centred at (centre_x, centre_y), with no top, bottom, or outer face.
// Ordinary shape-versus-shape collision is handled elsewhere. Both world surfaces feed the ordinary rigid-body solver;
// this shader does not integrate motion, apply impulses, move a body back inside, or clamp its velocity.
//
// A compound body has one instance per primitive leaf, and articulation proxies use the same path. Cached shape-local surface plans supply points.
// Contact generation has two passes. CSWorldSamples evaluates every sample of every leaf in parallel, one lane per sample. It stores each valid
// candidate at its sample ordinal and, for each 64-sample block, a 64-bit mask of the stored slots. CSWorldContacts then runs one 64-lane group per
// leaf, skips the blocks whose mask is empty, and selects contacts from the stored candidates in ordinal order. Its cost therefore follows the number
// of candidates, not the number of samples. A contact-producing leaf retains at most eight normal directions and four representative points per direction.
//
// The terrain adds a cull pass first. CSWorldCull tests one 32-sample cull unit (half a block, owning one mask word) per thread against proven bounds
// of the terrain's slope near the unit (see TerrainAbsent). A unit that cannot reach the surface within 'dt' gets an empty mask word and is not sampled.
// The surviving units are appended to a list, and their count becomes the X dimension of an indirect dispatch of CSWorldSurvivors, which samples each
// with one 32-lane group exactly as CSWorldSamples would. Units smaller than blocks keep the bounds tight on thin, spread-out shapes.
// The cull only removes units that would store no candidate, so the contacts and drift clamps are the same as sampling every block.
//
// Invariant: valid finite shape geometry and a rigid current pose determine touching contact geometry, independently of speed or step size.
// Positive depth means a sample is on the forbidden side. Any representable depth is submitted to the ordinary solver.
// Collision is discrete at the predicted pose, not a continuous time-of-impact search: contacts that appear and disappear between
// poses are not detected. No previous pose or assumed maximum penetration enters this calculation.
//
// Drift clamps: a sample that is still clear of the surface, but whose current point velocity would carry it across the gap within the next
// 'dt', becomes a drift-clamp candidate instead of a contact. Each leaf keeps, per surface and spatial quadrant, the candidate that would cross
// furthest, and stores it as a static plane at half the 1 mm contact tolerance. The next integration drift moves the body back along the plane
// normal so the point stops on that plane. The clamp changes position only: it never enters the solver and never changes momentum, so the body
// reaches the following collision pass touching the surface with its full approach velocity, and the solver applies the normal impact response
// (restitution, friction) to it then. Every dispatch rewrites its mode's slots for every instance, so a slot never describes an older pose.
// A zero 'dt' writes only empty slots, and then velocity has no effect. 'speculative_only' refreshes the slots without appending contacts.
// Distances are metres. The caller owns shape/configuration validity; integration and resolution own the body pose.
//
// status[0] accumulates failure flags; status[1..5] identifies the first failing source and its body, shape, sample and detail.
// These are invariant/domain/resource diagnostics, never a normal response to fast motion or a large overlap.
// status[6] and status[7] count the terrain cull units that the cull stage tested and culled across the frame's dispatches.
// Engine::CompleteStep checks this after GPU completion and rejects the frame before publishing caller-visible body state.

// Patch span, total sample count and first cull-unit bound for one packed primitive; matches GpuWorldContacts::Range.
struct WorldRange
{
	uint begin, patch_count, sample_count, block_first;
};

// Shape-local box containing every sample position of one 32-sample cull unit of a plan; matches GpuWorldContacts::BlockBound.
struct WorldBlockBound
{
	float4 centre;
	float4 extent;
};

// Packed body, shape, and child identity; matches GpuWorldContacts::Instance.
// candidate_offset[mode] is the first of this leaf's candidate slots for that mode, one per sample of the mode's plan, relative to the start of
// the leaf's batch for that mode. It is a multiple of 64, so each 64-sample block has its own pair of valid-mask words.
// chunk_first[mode] is the leaf's first sample chunk within that batch. A chunk is 'chunk_blocks' consecutive 64-sample blocks.
struct WorldInstance
{
	uint body, shape, child;
	uint candidate_offset[2];
	uint chunk_first[2];
	uint plan[2];
};

// A sampled world-space position and its surface normal and contact depth. Depth is negative only for a drift-clamp candidate, which is
// clear of the surface by minus that depth beyond the contact tolerance; its 'position.w' then holds how far it would cross within 'dt'.
struct WorldCandidate
{
	float4 position;
	float4 normal_depth;
	uint valid;
};

// Dispatch constants; layout must match GpuWorldContacts::Constants.
// height_upper bounds the entire terrain recipe, not just the current patch. wall_max_spacing bounds physical sample spacing in metres.
// dt is the time (seconds) until the next integration drift that the drift clamps must cover; zero writes empty clamps.
// speculative_only is nonzero when only the drift clamps are refreshed and no contacts are appended.
// instance_base and instance_count give the instances of the batch being dispatched. Selection indexes them with group.x; the sample stage
// launches one group per sample chunk and finds the chunk's leaf from chunk_first. batch_index selects the batch's indirect arguments in cull_args.
cbuffer Params : register(b0)
{
	uint endpoint, max_contacts, pad;
	float height_upper;
	int sleeping_enabled, island_count;
	uint mode, boundary_material;
	double centre_x, centre_y, radius;
	float wall_max_spacing;
	uint chunk_blocks;
	float dt;
	uint speculative_only;
	uint instance_base;
	uint instance_count;
	uint batch_index;
};
StructuredBuffer<GpuRigidBody> bodies : register(t0);
StructuredBuffer<GpuShape> shapes : register(t1);
StructuredBuffer<BaselineRecipe> recipes : register(t2);
StructuredBuffer<WorldRange> plans : register(t3);
StructuredBuffer<SurfacePatch> patches : register(t4);
StructuredBuffer<WorldInstance> instances : register(t5);
StructuredBuffer<GpuSleepIsland> sleep_islands : register(t6);
ByteAddressBuffer local_recipe : register(t7);
ByteAddressBuffer local_decals : register(t8);
ByteAddressBuffer local_exclusions : register(t9);
StructuredBuffer<WorldBlockBound> block_bounds : register(t10);
ByteAddressBuffer pages : register(t11); // Terrain slope pages; see GpuWorldContacts::UpdatePages for the layout.
RWStructuredBuffer<GpuCollisionCounters> counters : register(u0);
RWStructuredBuffer<GpuResolveContact> contacts : register(u1);
RWStructuredBuffer<uint> status : register(u2);
RWStructuredBuffer<WorldCandidate> candidates : register(u3);
RWStructuredBuffer<GpuDriftClampPlane> clamps : register(u4);
RWStructuredBuffer<uint> masks : register(u5);
RWStructuredBuffer<uint> cull_args : register(u6); // Indirect dispatch arguments, three words per terrain batch.
RWStructuredBuffer<uint> survivors : register(u7); // Cull unit indices ('chunk * 2 + half') of the current batch's surviving terrain units.

groupshared WorldCandidate batch[64];
groupshared uint block_mask[2][2];
groupshared uint chunk_masks[64];
groupshared WorldCandidate selected[32];
groupshared WorldCandidate speculative[DriftClampSlotsPerMode];
groupshared float3 normals[8];
groupshared uint cluster_count;

// Retain the origin of a failed invariant/query or exhausted storage; never substitute a fabricated contact.
// Causes: 1 predicted leaf bounds, 2 terrain domain, 3 terrain evaluation, 4 sample arithmetic, 5 normal-group capacity.
void ReportFailure(uint cause, WorldInstance instance, uint sample, uint detail)
{
	InterlockedOr(status[0], 1u << (cause - 1));
	uint previous;
	InterlockedCompareExchange(status[1], 0, cause, previous);
	if (previous == 0)
	{
		status[2] = instance.body;
		status[3] = instance.shape;
		status[4] = sample;
		status[5] = detail;
	}
}

// Scale before squaring so a finite position does not overflow the float square-root seed.
// One double refinement retains accurate radial depth while HLSL provides only a float square root.
double RadialDistance(double2 radial)
{
	double scale = max(abs(radial.x), abs(radial.y));
	if (scale == 0)
		return 0;

	// The scaled squared length lies in [1,2], independent of world distance.
	double2 unit = radial / scale;
	double square = unit.x * unit.x + unit.y * unit.y;
	double seed = (double)sqrt((float)square);
	return scale * (0.5 * (seed + square / seed));
}

// Return the largest speed (m/s) of any point within a leaf's world bounds. Drift-clamp candidates must reach this far beyond the surface.
float LeafSpeedBound(GpuRigidBody body, BBox bounds)
{
	// The bounds centre is not the centre of mass, so add the centre-of-mass offset to the lever arm.
	BodyTwist twist = BodyTwistWS(body);
	float3 com_ws = mul(float4(body.os_com_and_invmass.xyz, 1), body.o2w).xyz;
	float lever = length(bounds.centre.xyz - com_ws) + length(bounds.radius.xyz);
	return length(twist.lin) + length(twist.ang) * lever;
}

// Return whether a leaf at its current pose can touch the selected world surface within 'dt'. Both passes apply this same test, so a leaf that the
// sample pass skips is also skipped by selection. 'report' records invalid queries; only one lane of the sample pass sets it.
bool LeafParticipates(WorldInstance instance, GpuRigidBody body, BBox bounds, BaselineRecipe recipe, bool report)
{
	// Reject nonfinite bounds and terrain-domain overflow before the height early-out, so distant invalid queries cannot look successful.
	if (!all(isfinite(bounds.centre)) || !all(isfinite(bounds.radius)))
	{
		// The pose/shape producer has violated its finite-geometry invariant; identify it before using its bounds.
		if (report) ReportFailure(1, instance, 0, 0);
		return false;
	}
	if (mode == 0 && (
		abs((double)bounds.centre.x) + bounds.radius.x > recipe.m_supported_coordinate_abs_m ||
		abs((double)bounds.centre.y) + bounds.radius.y > recipe.m_supported_coordinate_abs_m))
	{
		// The procedural evaluator, unlike the cylinder, has a configured finite query domain.
		if (report) ReportFailure(2, instance, 0, 0);
		return false;
	}
	// The bounds may only touch the surface after moving for 'dt', so widen both absence tests by how far any point of the leaf can move.
	float reach = dt > 0 ? LeafSpeedBound(body, bounds) * dt : 0.0f;
	if (mode == 0 && bounds.centre.z - bounds.radius.z - reach > height_upper)
		return false;

	// The cylinder depends only on current XY geometry. A fully interior bounding rectangle cannot contain a wall contact.
	// Its margin covers the sample spacing, the 1 mm contact tolerance, and the drift-clamp reach; this is a geometric absence test, not a motion limit.
	if (mode != 0)
	{
		double2 furthest = abs((double2)bounds.centre.xy - double2(centre_x, centre_y)) + (double2)bounds.radius.xy;
		double inner_radius = radius - wall_max_spacing - 0.001 - reach;
		if (inner_radius > 0 && furthest.x * furthest.x + furthest.y * furthest.y < inner_radius * inner_radius)
			return false;
	}

	// Skip contact generation for an undisturbed sleeper, matching ordinary broadphase eligibility. Re-solving unchanged support
	// could inject bias impulses and wake it. Changing a body pose or the world surface wakes affected bodies at the owning boundary.
	if (sleeping_enabled != 0 && AllSet(body.state_flags, ERigidBodyStateFlags_Sleeping))
	{
		int island_id = body.sleep.island_id;
		if (island_id < 0 || island_id >= island_count ||
			!AnySet(sleep_islands[island_id].flags, GpuSleepIslandFlags_Disturbed))
			return false;
	}
	return true;
}

// Evaluate one plan sample against the selected world surface. Returns an invalid candidate when the sample is clear of the surface and cannot reach it
// within 'dt' at its current velocity. 'twist' and 'com_ws' give the velocity of the sample's body.
WorldCandidate EvaluateSample(WorldInstance instance, WorldRange plan, uint ordinal, float shape_scale, float4x4 s2w, BaselineRecipe recipe, BodyTwist twist, float3 com_ws)
{
	// Each compact patch describes a consecutive range of sample ordinals. Binary-search its exclusive end, then ask
	// EmitSurfaceSample to reconstruct just this sample's shape-local point.
	WorldCandidate candidate = (WorldCandidate)0;
	uint lo = 0, hi = plan.patch_count;
	while (lo < hi)
	{
		uint mid = lo + (hi - lo) / 2;
		if (ordinal < patches[plan.begin + mid].m_sample_end) hi = mid;
		else lo = mid + 1;
	}

	// Evaluate the selected world surface at the fully transformed shape sample.
	uint first = lo == 0 ? 0 : patches[plan.begin + lo - 1].m_sample_end;
	SurfaceSample sample = EmitSurfaceSample(patches[plan.begin + lo], ordinal - first);
	float4 position = mul(float4(sample.m_pos_local.xyz * shape_scale, 1), s2w);
	float3 normal = float3(0, 0, 1);
	float depth = 0;
	if (mode != 0)
	{
		// Cylinder interior is the permitted side. A point outside radius has positive depth; its normal points inward.
		// This is the radial depth of this sampled point, not an exact deepest point of the whole shape. Height is irrelevant.
		double2 radial = (double2)position.xy - double2(centre_x, centre_y);
		double distance = RadialDistance(radial);
		depth = (float)(distance - radius);
		if (distance > 0)
			normal = float3(-(float2)(radial / distance), 0);

	}
	else
	{
		// The terrain is the authoritative procedural field, not a rendered triangle mesh. Evaluate height and derivatives
		// at the sample's XY, then construct the upward normal to the local tangent plane. The local recipe's origin is the
		// world origin, so the single-precision sample position is already the evaluator's local coordinate. Terrain decals
		// share that origin and replace the height and derivatives where they reach.
		// A sample inside a terrain exclusion volume is in removed solid, so it gives neither a contact nor a drift clamp. The exclusion blob
		// shares the world origin too. Volumes remove the surface only, so a body can move freely inside them.
		if (ExclusionContains(local_exclusions, 0, position.xyz, ExclusionMaskTerrain))
			return candidate;

		float4 region_weights;
		BaselineLocalResult field = BaselineEvaluateLocal(local_recipe, 0, position.xy, region_weights);
		BaselineApplyDecalsLocal(local_decals, 0, position.xy, field);
		if (field.m_status != 0)
			ReportFailure(3, instance, ordinal, field.m_status);

		// Project the vertical height gap onto that normal. This is a local tangent-plane approximation, not a global
		// closest-point search. The common test below keeps points within 1 mm of contact and gives them zero negative depth.
		float scale = max(1.0f, max(abs(field.m_dx), abs(field.m_dy)));
		normal = normalize(float3(-field.m_dx / scale, -field.m_dy / scale, 1.0f / scale));
		depth = (field.m_height - position.z) * normal.z;
	}

	// Keep finite samples within 1 mm of contact; report nonfinite arithmetic instead of fabricating a contact.
	if (!all(isfinite(position)) || !all(isfinite(normal)) || !isfinite(depth))
		ReportFailure(4, instance, ordinal, mode);
	else if (depth >= -0.001f)
	{
		candidate.position = position;
		candidate.normal_depth = float4(normal, max(0, depth));
		candidate.valid = 1;
	}
	else if (dt > 0)
	{
		// Keep a clear sample whose approach along the normal would close the gap beyond the tolerance within 'dt', as a drift-clamp candidate.
		// The normal points to the permitted side, so motion against it approaches the surface. 'position.w' records the predicted crossing distance,
		// which selection uses to choose the point that most needs the clamp; the clamp itself is evaluated at the integrated pose.
		float3 velocity = twist.lin + cross(twist.ang, position.xyz - com_ws);
		float approach = max(0.0f, -dot(velocity, normal));
		float gap = -depth - 0.001f;
		if (gap <= approach * dt)
		{
			candidate.position = float4(position.xyz, approach * dt - gap);
			candidate.normal_depth = float4(normal, -gap);
			candidate.valid = 1;
		}
	}
	return candidate;
}

// Evaluate one sample per lane per block. group.x selects one chunk of the batch's sample blocks; its leaf is the last instance of the batch whose
// first chunk is at or before it. Every group has the same bounded number of blocks, so leaves of very different sizes share the GPU evenly.
// Return the index, within the current batch, of the leaf that owns sample chunk 'chunk_index'. A leaf without samples in this mode owns no chunk
// and shares its first chunk with the next leaf, so taking the last instance whose first chunk is at or before 'chunk_index' selects the owner.
// An index past the batch's chunks returns the last leaf.
uint FindChunkLeaf(uint chunk_index)
{
	// Binary search over the batch's ascending first chunks.
	uint lo = 0, hi = instance_count;
	while (hi - lo > 1)
	{
		uint mid = lo + (hi - lo) / 2;
		if (instances[instance_base + mid].chunk_first[mode] <= chunk_index) lo = mid;
		else hi = mid;
	}
	return lo;
}

// Find the slope bound of terrain cell (ix, iy), where cell (ix, iy) covers [ix, ix + 1] x [iy, iy + 1] times the 4 m cell size. Returns infinity
// when the cell's page is not built or the cell has no proven bound, so the caller never culls against it.
float CellSlopeBound(int ix, int iy)
{
	// The blob starts with the hash table capacity, a power of two, followed by {page x, page y, pool index} slots. An empty slot has an all-ones
	// pool index. The table always has an empty slot, so the linear probe ends.
	uint capacity = pages.Load(0);
	int px = ix >> 4, py = iy >> 4;
	uint slot = (((uint)px * 73856093u) ^ ((uint)py * 19349663u)) & (capacity - 1);
	for (;;)
	{
		// Stop at the matching page or the first empty slot.
		uint3 entry = pages.Load3((1 + 3 * slot) * 4);
		if (entry.z == 0xFFFFFFFFu)
			return asfloat(0x7F800000u);
		if (entry.x == (uint)px && entry.y == (uint)py)
		{
			// Each page holds 16 x 16 cell bounds in rows along +Y, after the table.
			uint word = 1 + 3 * capacity + entry.z * 256 + (uint)(iy & 15) * 16 + (uint)(ix & 15);
			return asfloat(pages.Load(word * 4));
		}
		slot = (slot + 1) & (capacity - 1);
	}
}

// Return true if no sample in the block bounded by 'bound' can be on or near the terrain at the current pose, or reach it within 'dt'.
// 'reach' is how far any point of the leaf can move within 'dt'. Such a block would store no candidate, so it can be skipped.
// Returns false when the bounds needed to prove this are missing, so the block is sampled as usual.
bool TerrainAbsent(WorldBlockBound bound, float shape_scale, float4x4 s2w, float reach)
{
	// Place the shape-local block bound in world space. The world box contains the rotated box; the slack covers the rounding of the transform.
	float3 c = mul(float4(bound.centre.xyz * shape_scale, 1), s2w).xyz;
	float3 ext = shape_scale * (abs(bound.extent.x * s2w[0].xyz) + abs(bound.extent.y * s2w[1].xyz) + abs(bound.extent.z * s2w[2].xyz));
	ext += 1e-4f + 1e-6f * (abs(c) + ext);
	if (!all(isfinite(c)) || !all(isfinite(ext)))
		return false;

	// Find the 4 m cells under the box. Blocks are small, so a box over many cells is unusual and is simply sampled.
	// The cell range is checked in float before conversion, so a huge or distant box cannot overflow the integer cell indices or their count.
	float fx0 = floor((c.x - ext.x) * 0.25f), fx1 = floor((c.x + ext.x) * 0.25f);
	float fy0 = floor((c.y - ext.y) * 0.25f), fy1 = floor((c.y + ext.y) * 0.25f);
	if ((fx1 - fx0 + 1) * (fy1 - fy0 + 1) > 16 || max(max(abs(fx0), abs(fx1)), max(abs(fy0), abs(fy1))) > 1e9f)
		return false;

	int ix0 = (int)fx0, ix1 = (int)fx1;
	int iy0 = (int)fy0, iy1 = (int)fy1;

	// Take the largest slope bound over those cells. Every segment from the box centre to a sample lies in them.
	float slope = 0;
	for (int iy = iy0; iy <= iy1; ++iy)
	{
		// Scan one row of cells.
		for (int ix = ix0; ix <= ix1; ++ix)
			slope = max(slope, CellSlopeBound(ix, iy));
	}
	if (!isfinite(slope))
		return false;

	// Evaluate the terrain at the box centre the same way the samples do. A failed evaluation is left for the samples to report.
	float4 region_weights;
	BaselineLocalResult field = BaselineEvaluateLocal(local_recipe, 0, c.xy, region_weights);
	BaselineApplyDecalsLocal(local_decals, 0, c.xy, field);
	if (field.m_status != 0 || !isfinite(field.m_height))
		return false;

	// The terrain under any sample is at most the centre height plus the slope bound times the horizontal distance. The 0.02 m covers the
	// single-precision evaluator's height error at the centre and at the sample, up to 0.01 m each. A sample stores no candidate when its depth,
	// the height gap times the normal's Z component, is below -(0.001 + reach). That component is at least 1 / sqrt(1 + slope^2), where 0.1 covers the
	// single-precision gradient error; the test also keeps an extra millimetre of margin.
	// These fixed allowances assume the recipe is evaluated within the local evaluator's validated accuracy (see landscape/README.md). An
	// ill-conditioned recipe, whose large terms cancel, has no fixed float error bound; its per-sample evaluations are then equally unreliable,
	// so culling it may differ from exhaustive sampling. Keeping recipes well conditioned is the recipe author's responsibility.
	float height = field.m_height + slope * length(ext.xy) + 0.02f;
	float nz = rsqrt(1 + (slope + 0.1f) * (slope + 0.1f)) * (1 - 1e-4f);
	return (c.z - ext.z - height) * nz > 0.002f + reach;
}

// Evaluate one sample per lane per block of sample chunk 'chunk_index' of the current batch. Every lane of the group must call this with the same
// chunk, because its block loop holds group barriers. 'report' lets the leaf's first chunk record invalid queries.
void SampleChunk(uint chunk_index, uint lane)
{
	// shape.s2rb maps the leaf into body space; body.o2w then places it in world space. rb_bbox already includes the leaf placement.
	uint instance_index = instance_base + FindChunkLeaf(chunk_index);
	WorldInstance instance = instances[instance_index];
	uint chunk = chunk_index - instance.chunk_first[mode];
	GpuRigidBody body = bodies[instance.body];
	GpuShape shape = ShapeInstance(shapes[instance.shape], body.shape_scale);
	float4x4 s2w = mul(shape.s2rb, body.o2w);
	BBox bounds = shape.rb_bbox.Transform(body.o2w);
	BaselineRecipe recipe = recipes[0];
	if (!LeafParticipates(instance, body, bounds, recipe, lane == 0 && chunk == 0))
		return;

	// Start with empty masks in both halves of the double buffer.
	if (lane < 4) block_mask[lane >> 1][lane & 1] = 0;
	GroupMemoryBarrierWithGroupSync();

	// Blocks beyond this leaf's sample count exist only because another leaf has more samples. Store only valid candidates, at the sample's ordinal,
	// so selection sees the same order as a serial walk of the plan. Each block also publishes a 64-bit mask of its valid lanes, which lets
	// selection skip blocks with no candidates and read only the stored slots. The block loop is uniform across the group, so it may hold barriers.
	WorldRange plan = plans[instance.plan[mode]];
	BodyTwist twist = BodyTwistWS(body);
	float3 com_ws = mul(float4(body.os_com_and_invmass.xyz, 1), body.o2w).xyz;
	uint offset = instance.candidate_offset[mode];
	uint block_count = (plan.sample_count + 63) / 64;
	uint block_end = min(block_count, (chunk + 1) * chunk_blocks);
	for (uint block = chunk * chunk_blocks, parity = 0; block < block_end; ++block, parity ^= 1)
	{
		// Evaluate this lane's sample and store it only when selection may use it.
		uint ordinal = block * 64 + lane;
		WorldCandidate candidate = (WorldCandidate)0;
		if (ordinal < plan.sample_count)
			candidate = EvaluateSample(instance, plan, ordinal, body.shape_scale, s2w, recipe, twist, com_ws);
		if (candidate.valid)
		{
			candidates[offset + ordinal] = candidate;
			InterlockedOr(block_mask[parity][lane >> 5], 1u << (lane & 31));
		}
		GroupMemoryBarrierWithGroupSync();

		// Publish the block's mask, including an empty one, and clear this half. The next iteration writes the other half, and this half is not
		// written again until after the next barrier, so the clear cannot race with a later block's bits.
		if (lane < 2)
		{
			masks[offset / 32 + block * 2 + lane] = block_mask[parity][lane];
			block_mask[parity][lane] = 0;
		}
	}
}

// Evaluate every sample of every leaf of the batch, one group per sample chunk.
numthreads(CSWorldSamples, 64, 1, 1)
void CSWorldSamples(uint3 group : SV_GroupID, uint lane : SV_GroupIndex)
{
	// Every chunk is sampled.
	SampleChunk(group.x, lane);
}

// Decide, one thread per terrain cull unit of the batch, whether the unit can store a candidate. A terrain chunk is one 64-sample block, and a cull
// unit is either half of it, so it owns one valid-mask word. Culled units get an empty mask word; the others are appended to 'survivors' as
// 'chunk * 2 + half', and their count is added to the X dimension of the batch's indirect arguments.
numthreads(CSWorldCull, 64, 1, 1)
void CSWorldCull(uint3 group : SV_GroupID, uint lane : SV_GroupIndex)
{
	// Find this thread's unit, chunk and leaf. Threads past the batch's units map to the last leaf beyond its own blocks, so the block test excludes them.
	uint unit_index = group.x * 64 + lane;
	uint chunk_index = unit_index >> 1;
	uint instance_index = instance_base + FindChunkLeaf(chunk_index);
	WorldInstance instance = instances[instance_index];
	WorldRange plan = plans[instance.plan[mode]];
	uint block = chunk_index - instance.chunk_first[mode];
	uint unit = block * 2 + (unit_index & 1);
	uint block_count = (plan.sample_count + 63) / 64;
	uint unit_count = (plan.sample_count + 31) / 32;
	bool valid = block < block_count;

	// A non-participating leaf is skipped by sampling and selection anyway. Report invalid queries from the leaf's first unit only, as sampling would.
	bool survive = false, tested = false;
	if (valid)
	{
		// Keep the unit unless the terrain is provably out of reach of all its samples. The second half of a leaf's last block can hold no samples;
		// it is not tested, but still publishes the empty mask word that sampling the block would have written.
		GpuRigidBody body = bodies[instance.body];
		GpuShape shape = ShapeInstance(shapes[instance.shape], body.shape_scale);
		BBox bounds = shape.rb_bbox.Transform(body.o2w);
		BaselineRecipe recipe = recipes[0];
		if (LeafParticipates(instance, body, bounds, recipe, unit == 0))
		{
			// A culled unit publishes the empty mask word that sampling would have written.
			if (unit < unit_count)
			{
				float4x4 s2w = mul(shape.s2rb, body.o2w);
				float reach = dt > 0 ? LeafSpeedBound(body, bounds) * dt : 0;
				tested = true;
				survive = !TerrainAbsent(block_bounds[plan.block_first + unit], body.shape_scale, s2w, reach);
			}
			if (!survive)
				masks[instance.candidate_offset[mode] / 32 + unit] = 0;
		}
	}

	// Append the survivors with one atomic per wave. Every lane reaches this point, as the wave operations require.
	uint count = WaveActiveCountBits(survive);
	uint prefix = WavePrefixCountBits(survive);
	uint tested_count = WaveActiveCountBits(tested);
	uint culled_count = tested_count - WaveActiveCountBits(tested && survive);
	uint base = 0;
	if (WaveIsFirstLane() && count != 0)
		InterlockedAdd(cull_args[batch_index * 3], count, base);

	// Count the tested and culled units for diagnostics.
	if (WaveIsFirstLane() && tested_count != 0)
	{
		InterlockedAdd(status[6], tested_count);
		InterlockedAdd(status[7], culled_count);
	}

	base = WaveReadLaneFirst(base);
	if (survive)
		survivors[base + prefix] = unit_index;
}

// Evaluate one sample per lane of cull unit 'unit_index' ('chunk * 2 + half') of the current batch, and publish the unit's mask word. Every lane of the
// group must call this with the same unit, because it holds group barriers. Only the terrain samples by cull unit, and its chunk is one block.
void SampleUnit(uint unit_index, uint lane)
{
	// Find the unit's leaf and its place in the leaf's plan. Survivors come from the cull, so the unit lies within the leaf's samples.
	uint chunk_index = unit_index >> 1;
	uint instance_index = instance_base + FindChunkLeaf(chunk_index);
	WorldInstance instance = instances[instance_index];
	uint unit = (chunk_index - instance.chunk_first[mode]) * 2 + (unit_index & 1);
	GpuRigidBody body = bodies[instance.body];
	GpuShape shape = ShapeInstance(shapes[instance.shape], body.shape_scale);
	float4x4 s2w = mul(shape.s2rb, body.o2w);
	BBox bounds = shape.rb_bbox.Transform(body.o2w);
	BaselineRecipe recipe = recipes[0];
	if (!LeafParticipates(instance, body, bounds, recipe, false))
		return;

	// Start with an empty mask word.
	if (lane == 0) block_mask[0][0] = 0;
	GroupMemoryBarrierWithGroupSync();

	// Evaluate this lane's sample and store it at its ordinal only when selection may use it, exactly as SampleChunk would.
	WorldRange plan = plans[instance.plan[mode]];
	BodyTwist twist = BodyTwistWS(body);
	float3 com_ws = mul(float4(body.os_com_and_invmass.xyz, 1), body.o2w).xyz;
	uint offset = instance.candidate_offset[mode];
	uint ordinal = unit * 32 + lane;
	WorldCandidate candidate = (WorldCandidate)0;
	if (ordinal < plan.sample_count)
		candidate = EvaluateSample(instance, plan, ordinal, body.shape_scale, s2w, recipe, twist, com_ws);
	if (candidate.valid)
	{
		candidates[offset + ordinal] = candidate;
		InterlockedOr(block_mask[0][0], 1u << lane);
	}
	GroupMemoryBarrierWithGroupSync();

	// Publish the unit's mask word, including an empty one.
	if (lane == 0)
		masks[offset / 32 + unit] = block_mask[0][0];
}

// Evaluate the samples of the surviving terrain cull units, one 32-lane group per survivor.
numthreads(CSWorldSurvivors, 32, 1, 1)
void CSWorldSurvivors(uint3 group : SV_GroupID, uint lane : SV_GroupIndex)
{
	// The survivor list holds cull unit indices within the batch.
	SampleUnit(survivors[group.x], lane);
}

// Return the 2D coordinates that place a candidate in one of four spatial quadrants around the leaf's bounds centre.
// Terrain uses world XY; cylinder candidates use the circumferential tangent of 'normal' and height.
float2 SelectionOffset(float3 position, float3 normal, BBox bounds)
{
	// The cylinder normal is horizontal, so its perpendicular in XY runs around the wall.
	float3 offset = position - bounds.centre.xyz;
	if (mode == 1)
		return float2(dot(offset.xy, float2(-normal.y, normal.x)), offset.z);

	return offset.xy;
}

// Store one drift clamp of this leaf for the current mode. An invalid candidate stores an empty slot.
void StoreDriftClamp(uint instance_index, uint quadrant, WorldCandidate candidate, float4x4 w2a)
{
	// Place the plane half the 1 mm contact tolerance outside the surface. A point stopped on the plane is then classified as touching by the next
	// collision pass, which gives the solver the real impact instead of leaving the body hovering in the tolerance band while momentum is unchanged.
	// The point is stored in body space so the clamp still follows the body after position correction moves it before integration.
	GpuDriftClampPlane clamp = (GpuDriftClampPlane)0;
	if (candidate.valid)
	{
		float3 normal = candidate.normal_depth.xyz;
		float gap = -candidate.normal_depth.w;
		clamp.plane_ws = float4(normal, dot(normal, candidate.position.xyz) - (gap + 0.0005f));
		clamp.point_bs = float4(mul(float4(candidate.position.xyz, 1), w2a).xyz, 1);
	}
	clamps[instance_index * DriftClampSlotsPerInstance + mode * DriftClampSlotsPerMode + quadrant] = clamp;
}

// Merge one valid candidate into the group's selected contacts and drift-clamp candidates. Call it from one lane, in sample ordinal order,
// because ties keep the earlier candidate. 'ordinal' identifies the sample in failure reports.
void SelectCandidate(WorldCandidate c, uint ordinal, WorldInstance instance, BBox bounds)
{
	// Keep one representative in each of four spatial quadrants so a face can resist rotation as well as translation.
	float2 offset = SelectionOffset(c.position.xyz, c.normal_depth.xyz, bounds);
	uint quadrant = (offset.x >= 0 ? 1 : 0) + (offset.y >= 0 ? 2 : 0);

	// A clear candidate only limits drift. Keep the one predicted to cross furthest in its quadrant; ties keep the earlier ordinal.
	if (c.normal_depth.w < 0)
	{
		if (!speculative[quadrant].valid || c.position.w > speculative[quadrant].position.w)
			speculative[quadrant] = c;

		return;
	}
	if (speculative_only != 0)
		return;

	// Group nearby normal directions (cos(10 degrees) = 0.98480775). Keep distinct slopes separate rather than averaging
	// them into a fictional surface. Selection order is deterministic for a given sample plan.
	uint cluster = 0;
	for (; cluster != cluster_count; ++cluster)
		if (dot(normals[cluster], c.normal_depth.xyz) >= 0.98480775f) break;
	if (cluster == cluster_count)
	{
		if (cluster_count == 8)
		{
			ReportFailure(5, instance, ordinal, mode);
			return;
		}
		normals[cluster_count++] = c.normal_depth.xyz;
	}

	// Prefer deeper points, then farther points for nearly tied depth, to preserve useful leverage. These are reduced samples,
	// not an exact manifold.
	uint slot = 4 * cluster + quadrant;
	WorldCandidate old = selected[slot];
	float2 old_offset = SelectionOffset(old.position.xyz, c.normal_depth.xyz, bounds);
	bool replace = old.valid == 0 || c.normal_depth.w > old.normal_depth.w + 0.0001f;
	if (abs(c.normal_depth.w - old.normal_depth.w) <= 0.0001f)
		replace = replace || dot(offset, offset) > dot(old_offset, old_offset);
	if (replace) selected[slot] = c;
}

// Append selected surface contacts and store drift clamps for one primitive per group from the candidates of CSWorldSamples.
// Report excess slope groups through status.
numthreads(CSWorldContacts, 64, 1, 1)
void CSWorldContacts(uint3 group : SV_GroupID, uint lane : SV_GroupIndex)
{
	// Repeat the sample pass's eligibility test. Skipped leaves have no stored candidates for this dispatch, but their drift clamps are still
	// cleared so integration never applies a plane from an older pose or instance list.
	uint instance_index = instance_base + group.x;
	WorldInstance instance = instances[instance_index];
	GpuRigidBody body = bodies[instance.body];
	GpuShape shape = ShapeInstance(shapes[instance.shape], body.shape_scale);
	BBox bounds = shape.rb_bbox.Transform(body.o2w);
	BaselineRecipe recipe = recipes[0];
	float4x4 w2a = InvertOrthonormal(body.o2w);
	if (!LeafParticipates(instance, body, bounds, recipe, false))
	{
		if (lane < DriftClampSlotsPerMode)
			StoreDriftClamp(instance_index, lane, (WorldCandidate)0, w2a);

		return;
	}

	// Stream stored candidates one 64-sample block at a time. 'selected' and 'speculative' persist across blocks; 'batch' is scratch.
	// The fixed 8 x 4 capacity bounds solver output per leaf. Exceeding the normal-group capacity is an error, not silent truncation.
	if (lane < 32) selected[lane] = (WorldCandidate)0;
	if (lane < DriftClampSlotsPerMode) speculative[lane] = (WorldCandidate)0;
	if (lane == 0) cluster_count = 0;
	GroupMemoryBarrierWithGroupSync();
	WorldRange plan = plans[instance.plan[mode]];
	uint offset = instance.candidate_offset[mode];
	uint block_count = (plan.sample_count + 63) / 64;
	for (uint chunk = 0; chunk < block_count; chunk += 32)
	{
		// Load the valid masks of up to 32 blocks together. Most blocks of a resting leaf hold no candidates, so reading the masks first
		// lets the group skip those blocks without loading any candidate. The first barrier keeps the previous chunk's masks until every lane has read them.
		GroupMemoryBarrierWithGroupSync();
		uint chunk_blocks = min(32u, block_count - chunk);
		chunk_masks[lane] = lane < chunk_blocks * 2 ? masks[offset / 32 + chunk * 2 + lane] : 0;
		GroupMemoryBarrierWithGroupSync();
		for (uint b = 0; b != chunk_blocks; ++b)
		{
			// Every lane reads the same mask, so skipping an empty block is uniform across the group.
			uint2 mask = uint2(chunk_masks[b * 2 + 0], chunk_masks[b * 2 + 1]);
			if (all(mask == 0))
				continue;

			// Load only the stored candidates. The sample pass leaves the other slots unwritten, and selection never reads them.
			uint base = (chunk + b) * 64;
			if ((mask[lane >> 5] >> (lane & 31)) & 1)
				batch[lane] = candidates[offset + base + lane];
			GroupMemoryBarrierWithGroupSync();

			// Select from the valid lanes in ordinal order, which matches a serial walk of the plan.
			if (lane == 0)
			{
				for (uint word = 0; word != 2; ++word)
				{
					for (uint bits = mask[word]; bits != 0; bits &= bits - 1)
					{
						uint i = word * 32 + firstbitlow(bits);
						SelectCandidate(batch[i], base + i, instance, bounds);
					}
				}
			}
			GroupMemoryBarrierWithGroupSync();
		}
	}

	// Publish this mode's drift clamps for the next integration, including empty quadrants.
	if (lane < DriftClampSlotsPerMode)
		StoreDriftClamp(instance_index, lane, speculative[lane], w2a);

	// Convert selected contacts to body-A space, as the ordinary solver expects. World normals point toward the body, so negate
	// them for the solver's A-to-B axis. The world endpoint is static and shapeless; materials still come from both participants.
	// The shared atomic counter reserves output slots. Keep attempted counts even on overflow so the engine rejects lost contacts;
	// never write past capacity. The separate solver owns friction, restitution, impulses and position correction.
	// A drift-clamp refresh selects no contacts, so it appends nothing.
	if (lane == 0)
	{
		for (uint i = 0; i != 32; ++i)
		{
			WorldCandidate candidate = selected[i];
			if (!candidate.valid) continue;
			uint slot;
			InterlockedAdd(counters[0].contact_count, 1, slot);
			if (slot >= max_contacts) continue;
			GpuResolveContact contact = (GpuResolveContact)0;
			float4 normal = float4(candidate.normal_depth.xyz, 0);
			float depth = candidate.normal_depth.w;
			contact.axis = mul(-normal, w2a);
			contact.rolling_support_a = ContactRollingSupport(shape, contact.axis.xyz);
			contact.contact_point = mul(candidate.position + normal * (0.5f * depth), w2a);
			contact.manifold[0] = contact.contact_point;
			contact.b2a = w2a;
			contact.body_idx_a = instance.body;
			contact.body_idx_b = endpoint;
			contact.mat_id_a = shape.material_id;
			contact.mat_id_b = mode == 0 ? recipe.m_material_id : boundary_material;
			contact.depth = depth;
			contact.feature = FEATURE_VERT;
			contact.child_idx_a = instance.child;
			contact.child_idx_b = 0;
			contacts[slot] = contact;
		}
	}
}