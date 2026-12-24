//************************************
// Physics Engine
//  Copyright (c) Rylogic Ltd 2026
//************************************
// Water-field buoyancy pass for composite collision-shape hulls. Buoyancy and drag are both integrated over surface samples
// of the hull: water pressure on each wet surface cell gives the buoyancy, and the relative flow gives the drag.

#include "pr/hlsl/core.hlsli"
#include "pr/hlsl/interop.hlsli"
#include "pr/hlsl/vector.hlsli"
#include "pr/hlsl/spatial_algebra.hlsli"
#include "physics/src/compute/physics_types.hlsli"
#include "physics/src/buoyancy/buoyancy_sampler.hlsli"
#include "pr/physics/surface/surface_sampling.hlsli"

#define BUOYANCY_SAMPLE_THREAD_COUNT 256
#define BUOYANCY_REDUCE_THREAD_COUNT 128

struct CBufGpuWater
{
	int hull_count;
	int group_count;                // total sample groups over all hulls
	int dispatch_width;             // x dimension of the 2D grid the sample groups are tiled over
	float time_s;                   // water-field time, already wrapped by WaterField::LocalTime
	float water_level;
	float fluid_density;
	float linear_drag_coefficient;  // fluid_density / linear_drag_time_constant, applied per wet water-column volume
	float angular_drag_coefficient; // fluid_density / angular_drag_time_constant, applied per wet water-column volume
	float quadratic_drag_coefficient;
	float tangential_drag_coefficient;
	float added_mass_coefficient;   // Ca: each wet water column adds Ca*rho*dV of translational inertia
	float radiation_damping;        // scale of the wave-radiation damping applied by the implicit solve
	float time_step_s;
	int enable_diagnostics;
	float wave_resistance;          // scale of the steady wave-making resistance applied by the implicit solve
	float air_density;              // density of the air acting on the dry part of each cell
	float gravity;                  // magnitude of the gravity acting on the water (m/s^2), along -WaterUp
	int axis;
	float mask_reach;
	int wind_count;
	int nx, ny, nz;
	int sample_wind;
	float origin_x, origin_y, cell_size;
	int wake_begin;                 // wind entries from here on are sleeping articulation links that only test whether the wind wakes their tree
	float wake_speed;               // speed change per half substep that wakes a sleeping tree, matching the integrator's sleep threshold
};

// The water surface is a height field over world XY, so the water's up is always world +Z, whatever gravity each body feels.
static const float3 WaterUp = float3(0.0f, 0.0f, 1.0f);

#include "pr/physics/terrain/water/water_field.hlsli"
#include "pr/physics/buoyancy/wave_resistance.hlsli"
#include "pr/geometry/exclusion_volumes.hlsli"
#include "pr/physics/terrain/exclusion_masks.hlsli"

// One threadgroup's (or one hull's) sums over its samples. Each sample at offset r from the centre of mass contributes a
// damping rate d that resists the velocity of its point, and wet samples contribute a waterline stiffness k that resists
// the vertical displacement of their point, up.(dx + dtheta x r) = up.dx + s.dtheta with s = r x up. The pressure change
// caused by that displacement acts along the sample's normal n, so its torque is k*t with t = (r x n)/(n.up), which is zero
// for a sphere. The 6x6 Jacobians of these terms (linear and angular, including the coupling between them) are exactly
// described by the moments of d and k below, so the implicit solve does not need per-sample matrices.
//   force_ws, torque_ws        - hydrodynamic force and torque about the body's centre of mass.
//   volume                     - sum of dV over the wet water columns, which is the displaced volume (m^3).
//   volume_moment              - sum of r*dV over the wet water columns, with r the column centroid relative to the centre of mass.
//   volume_rr_diag/off         - second moment of the same columns about the centre of mass, sum of (r*r^T + (len^2/12)*up*up^T)*dV:
//                                (xx, yy, zz) and (xy, xz, yz). The volume angular damping and the wave-making resistance use it.
//   volume_depth               - sum of (column centroid depth below the surface)*dV, so divided by the volume it is the mean depth
//                                of the displaced volume (m).
//   volume_water_velocity      - sum of (water velocity)*dV, so divided by the volume it is the mean water velocity over the
//                                displaced volume (m/s). The wave-making resistance is relative to it.
//   predictor                  - change in the waterline wrench over the step, linearised in the current relative velocity:
//                                xyz = torque, w = force along up.
//   damping_lin                - sum of d over damping that resists the body's linear velocity (N.s/m).
//   damping_lin_moment         - sum of d*r over the same damping. It describes the torque caused by linear velocity.
//   damping_ang_moment         - sum of d*r over damping that resists the point velocity due to rotation, cross(w, r).
//                                It describes the force caused by angular velocity.
//   damping_ang_rr_diag/off    - sum of d*r*r^T over the same damping: (xx, yy, zz) and (xy, xz, yz).
//   stiffness                  - sum of waterline stiffness k (N/m).
//   stiffness_moment           - sum of k*s. It describes the vertical force caused by angular velocity.
//   stiffness_torque_moment    - sum of k*t. It describes the torque caused by linear velocity.
//   stiffness_ts_x/y/z         - rows of sum of k*t*s^T. It describes the torque caused by angular velocity.
//   added_mass                 - mass of water that must accelerate with the body, Ca*rho*(wet volume) (kg). It is
//                                treated as isotropic translational inertia at the centre of mass.
//   heave_rate                 - sum of k*(rate the waterline rises out of the water due to the body's linear velocity) (N/s).
//                                Radiation damping resists it.
struct BuoyancySums
{
	float3 force_ws;
	float3 torque_ws;
	float volume;
	float3 volume_moment;
	float3 volume_rr_diag;
	float3 volume_rr_off;
	float volume_depth;
	float3 volume_water_velocity;
	float4 predictor;
	float damping_lin;
	float3 damping_lin_moment;
	float3 damping_ang_moment;
	float3 damping_ang_rr_diag;
	float3 damping_ang_rr_off;
	float stiffness;
	float3 stiffness_moment;
	float3 stiffness_torque_moment;
	float3 stiffness_ts_x;
	float3 stiffness_ts_y;
	float3 stiffness_ts_z;
	float added_mass;
	float heave_rate;
};

struct GpuWaterDiagnostic
{
	float4 force_ws;
	float4 torque_ws;
	float4 centre_buoyancy_ws;
	float volume_m3;
	int valid;
	float pad0;
	float pad1;
};

ConstantBuffer<CBufGpuWater> resource(g, b0);
RWStructuredBuffer<GpuRigidBody> resource(g_bodies, u0);
StructuredBuffer<WaterFieldElement> resource(g_water_field, t1);
RWStructuredBuffer<BuoyancySums> resource(g_partials, u1);
RWStructuredBuffer<GpuWaterDiagnostic> resource(g_diagnostics, u2);

// --- Sampled-composite bindings ---
// Per-hull header: one record per hull in the dispatch. It locates the hull's plan variant in g_surf_prim_records and its
// local water elements in g_water_field.
struct BuoySurfHeader
{
	int body_index;             // index into g_bodies
	int prim_base;              // start of this hull's sampling variant in g_surf_prim_records
	int prim_count;             // number of convex primitives in this hull
	int total_surface_samples;  // actual emitted surface sample count (sum of per-primitive counts)
	int element_base;           // start of this hull's water elements in g_water_field
	int element_count;          // number of water elements acting on this hull
	float water_max_height;     // conservative upper bound of the water surface the hull can reach this frame
	int group_base;             // first of this hull's sample groups, and of its partials in g_partials
	int group_count;            // number of sample groups (and partials) of this hull
	int wind_index;
};

// Per-primitive cumulative counts and compact patch ranges, in collision leaf order. 'half_cell_height' is half the largest surface cell
// height of the primitive; a cell can be partly wet while its sample is up to this far above the water. 'visible_base' is the
// first word of the primitive's sample visibility mask in g_surf_visible.
struct BuoySurfPrimRecord
{
	int sample_end;
	int patch_begin;
	int patch_count;
	float half_cell_height;
	int visible_base;
};

StructuredBuffer<GpuShape> resource(g_shapes, t3);
StructuredBuffer<uint> resource(g_surf_visible, t6);
StructuredBuffer<BuoySurfHeader> resource(g_surf_headers, t8);
StructuredBuffer<SurfacePatch> resource(g_surface_patches, t9);
StructuredBuffer<BuoySurfPrimRecord> resource(g_surf_prim_records, t11);
StructuredBuffer<int> resource(g_group_hulls, t12);

// Static and dynamic water exclusion blobs around the world origin (see pr/geometry/exclusion_volumes.hlsli). Water inside either is absent.
ByteAddressBuffer resource(g_water_exclusions_static, t2);
ByteAddressBuffer resource(g_water_exclusions_dynamic, t4);
ByteAddressBuffer resource(g_body_masks, t5);
RWStructuredBuffer<float> resource(g_positions_out, u3);
RWStructuredBuffer<uint> resource(g_indices_out, u4);
StructuredBuffer<float> resource(g_positions, t13);
StructuredBuffer<uint> resource(g_indices, t14);
StructuredBuffer<float4> resource(g_wind, t0);
StructuredBuffer<int> resource(g_wind_indices, t7);
RWStructuredBuffer<float4> resource(g_body_wind, u5);
groupshared float3 s_air_velocity;

// Sample the nearest column at the body's centre of mass. Layer heights vary with terrain; interpolate only between adjacent centres.
float3 LocalWind(float3 p)
{
	// Clamp to the edge values outside the published grid. Most bodies use just the lowest cell.
	int2 xy = int2(clamp(floor((p.xy - float2(g.origin_x, g.origin_y)) / g.cell_size + 0.5f), 0.0f, float2(g.nx - 1, g.ny - 1)));
	int index = xy.x + g.nx * xy.y;
	float4 lower = g_wind[index];
	for (int z = 1; z < g.nz && p.z > lower.w; ++z)
	{
		// The atmosphere supplies increasing world heights within each column.
		index += g.nx * g.ny;
		float4 upper = g_wind[index];
		if (p.z <= upper.w)
			return lerp(lower.xyz, upper.xyz, (p.z - lower.w) / (upper.w - lower.w));

		lower = upper;
	}
	return lower.xyz;
}

// Give each dynamic body one local air velocity per frame. Wet candidates use it in the surface integral instead of receiving a second force.
numthreads(CSWind, 64, 1, 1)
void CSWind(uint3 DTID(dtid))
{
	// The compact list stores complemented indices for surface candidates.
	int i = int(dtid.x);
	if (i >= g.wind_count)
		return;

	int entry = g_wind_indices[i];
	int idx = entry < 0 ? ~entry : entry;
	GpuRigidBody body = g_bodies[idx];
	float3 air;
	if (g.sample_wind)
	{
		// Keep the sample fixed across the substeps, not the drag force.
		air = LocalWind(mul(float4(body.os_com_and_invmass.xyz, 1), body.o2w).xyz);
		g_body_wind[i] = float4(air, 0);
	}
	else
	{
		// Only dry bodies need a second calculation here.
		air = g_body_wind[i].xyz;
	}
	if (entry < 0 || body.os_com_and_invmass.w <= 0)
		return;

	// The projected area of the oriented collision box is the sum of its three visible face projections. Using the unnormalised
	// relative velocity folds speed into that sum. The box overestimates rounded and sparse shapes, but needs no surface mesh.
	float inv_mass = body.os_com_and_invmass.w;
	float3 relative = air - inv_mass * body.momentum_lin.xyz;
	float3 size = 2 * body.os_bbox.radius.xyz;
	float area_speed = dot(size.yzx * size.zxy, abs(mul((float3x3)body.o2w, relative)));
	float drag = 0.5f * g.air_density * g.quadratic_drag_coefficient * area_speed;

	// A sleeping tree ignores its proxy forces and the host owns its sleep state. Flag the link when its wind impulse over half a substep would
	// exceed the sleep speed, like the integrator's wake test for a sleeping rigid body. The flag stays set until the next frame samples the air again.
	if (i >= g.wake_begin)
	{
		float3 wind_force = drag * relative / (1 + drag * inv_mass * g.time_step_s);
		if (length(wind_force) * inv_mass * 0.5f * g.time_step_s >= g.wake_speed)
			g_body_wind[i].w = 1;

		return;
	}

	// Hold the drag coefficient fixed over this substep and solve for the end velocity so light objects cannot overshoot the air speed.
	// The solve includes the accumulated force (gravity etc.) so that the force balance, and therefore the terminal speed, does not depend on the step.
	body.force_lin.xyz = (body.force_lin.xyz + drag * relative) / (1 + drag * inv_mass * g.time_step_s);
	g_bodies[idx] = body;
}

// Supply the shared broadphase with the current substep's projected owner origins.
numthreads(CSProjectOwners, 64, 1, 1)
void CSProjectOwners(uint3 id : SV_DispatchThreadID)
{
	// A one-dimensional dispatch covers at most 65535 groups.
	for (uint i = id.x; i < g_body_masks.Load(0); i += 65535u * 64u)
	{
		// The payload names the local grid, not the body's collision shape.
		uint owner = g_body_masks.Load(4 + 12 * i);
		g_positions_out[i] = g_bodies[owner].o2w[3][g.axis];
		g_indices_out[i] = i;
	}
}

groupshared uint s_dry_bits;
groupshared uint s_other_masks;
groupshared uint s_begin;
groupshared uint s_end;

// A singleton has no sort pass or index buffer contents.
uint MaskIndex(uint i, uint count)
{
	// Do not access the projection streams for an unsorted singleton.
	if (count <= 1)
		return 0;

	return g_indices[i];
}

// The owner never moves relative to its own samples. Only overlapping neighbours need point tests.
bool BodyExcludesWater(int body_index, uint ordinal, float3 sample_ws)
{
	// Dry samples still receive air drag.
	if (s_dry_bits != 0 && (g_body_masks.Load(s_dry_bits + 4 * (ordinal >> 5)) & (1u << (ordinal & 31))) != 0)
		return true;
	if (s_other_masks == 0)
		return false;

	// The sample pass reads poses before the integrator moves any owner.
	uint count = g_body_masks.Load(0);
	for (uint i = s_begin; i != s_end; ++i)
	{
		// The final bit covers every remaining owner, so the filter never limits the number of masks.
		if ((s_other_masks & (1u << min(i - s_begin, 31u))) == 0)
			continue;

		// World axes are rows in the shader matrix.
		uint2 entry = g_body_masks.Load2(4 + 12 * MaskIndex(i, count));
		if (entry.x == (uint)body_index)
			continue;
		float4x4 pose = g_bodies[entry.x].o2w;
		float3 local = mul((float3x3)pose, sample_ws - pose[3].xyz);
		if (ExclusionContains(g_body_masks, entry.y, local, ExclusionMaskWater))
			return true;
	}
	return false;
}

// Project the original shape bounds directly into each owner's frame to avoid expanding the box twice as bodies turn.
void FindBodyMasks(int body_index, float3 centre, float3 radius_os, float3x3 axes, float radius_axis)
{
	// Pressure clipping must not remove a constant head from an open surface.
	s_dry_bits = 0;
	s_other_masks = 0;
	uint count = g_body_masks.Load(0);
	s_begin = 0;
	s_end = count;
	if (count > 1)
	{
		// Any overlapping grid has its origin within one maximum grid reach of the projected sample box.
		float reach = radius_axis + g.mask_reach;
		uint hi = count;
		while (s_begin < hi)
		{
			// Keep ties at both ends for touching bounds.
			uint mid = s_begin + (hi - s_begin) / 2;
			if (g_positions[mid] < centre[g.axis] - reach)
				s_begin = mid + 1;
			else
				hi = mid;
		}
		s_end = s_begin;
		while (s_end < count)
		{
			// Do not read past the sorted prefix when the last owner is in range.
			if (g_positions[s_end] > centre[g.axis] + reach)
				break;

			++s_end;
		}
	}
	for (uint i = s_begin; i != s_end; ++i)
	{
		// Absolute axis projections include every corner of the oriented box.
		uint3 entry = g_body_masks.Load3(4 + 12 * MaskIndex(i, count));
		if (entry.x == (uint)body_index)
		{
			// All samples in this group use the same body-local bitset.
			s_dry_bits = entry.z;
			continue;
		}
		float4x4 pose = g_bodies[entry.x].o2w;
		float3 c = mul((float3x3)pose, centre - pose[3].xyz);
		float3 r = mul(radius_os, abs(mul(axes, transpose((float3x3)pose))));
		if (ExclusionMayOverlap(g_body_masks, entry.y, c - r, c + r, ExclusionMaskWater))
			s_other_masks |= 1u << min(i - s_begin, 31u);
	}
}

// One record per wave for the group reduction. Waves have at least 4 lanes.
groupshared BuoyancySums s_wave_sums[BUOYANCY_SAMPLE_THREAD_COUNT / 4];
groupshared float3 s_body_linear_velocity_ws;
groupshared float3 s_body_angular_velocity_ws;
groupshared float s_hull_top;
groupshared float s_pressure_clip;

// Evaluate the water flow state at a world-space position: height, dynamic pressure gradient, surface rates, and orbital velocity.
// See WaterFieldAccumulateFlow. For a dispersion-consistent gravity wave (omega^2 = g*k), the lateral pressure gradient equals its geometric slope.
// The sample pass subtracts the orbital velocity from the body velocity to form the relative flow at each wetted surface sample.
// Each hull evaluates its own local elements, which the host has already localised for the wind sea and corrected for depth.
WaterFieldFlowSample EvaluateWaterFlow(BuoySurfHeader header, float3 pos_ws, float gravity)
{
	WaterFieldFlowSample flow = WaterFieldFlowSampleZero();
	flow.height_pressure_gradient.x = g.water_level;
	for (int element_index = 0; element_index != header.element_count; ++element_index)
		WaterFieldAccumulateFlow(g_water_field[header.element_base + element_index], pos_ws, g.time_s, g.water_level, gravity, flow);

	return flow;
}

// Matrix helpers for column vectors, mul(m, v).
float3x3 BuoySkew(float3 r)
{
	// mul(BuoySkew(r), v) = cross(r, v)
	return float3x3(float3(0.0f, -r.z, r.y), float3(r.z, 0.0f, -r.x), float3(-r.y, r.x, 0.0f));
}
float3x3 BuoyOuter(float3 a, float3 b)
{
	// mul(BuoyOuter(a, b), v) = a * dot(b, v)
	return float3x3(a.x * b, a.y * b, a.z * b);
}

// Replace the body's accumulated force and torque with the effective values of a linearly implicit step. The buoyancy wrench is
// evaluated once per step, but the waterline and drag terms change much faster than the step can resolve for light bodies, so an
// explicit step overshoots and launches the body off the waves. The solve treats the hydrodynamic wrench W = (force, torque) as
//   W(v + dv) ~= W + predictor - D*dv - (h/2)*K*dv
// where v = (linear, angular) velocity, D is the 6x6 damping Jacobian and K the 6x6 waterline stiffness Jacobian, and finds the
// effective wrench W_eff whose velocity change dv = h*M^-1*W_eff satisfies it:
//   (I + (h*(D + (h/2)*K + beta*K_heave + C_wave) + M_a)*M^-1)*W_eff = W + predictor + F_rad + F_wave
// where M_a is the added mass of the water that accelerates with the body (see BuoyancySums::added_mass), beta*K_heave and
// F_rad are the wave-radiation damping of heave, and C_wave and F_wave are the wave-making resistance (see below).
// The (h^2/2) factor matches the integrator's position update, x' = x + h*v + (h/2)*dv. The predictor (-h*K*v_rel) is
// required for stability: it accounts for the waterline moving during the step. Every other force in the accumulator,
// including gravity, goes through the same solve, so the result is consistent at equilibrium (dv = 0 when the net force is 0).
// D and K include the coupling between linear and angular motion. Drag at points away from the centre of mass turns spin into
// force and translation into torque; for light bodies this coupling is as stiff as the direct terms, and leaving it explicit
// pumps energy between spin and translation. Each sample's damping is treated as isotropic at its point. This only changes the
// amount of numerical damping of motion the step cannot resolve; resolved motion converges to the explicit result.
void ApplyImplicitResponse(inout GpuRigidBody body, BuoyancySums terms)
{
	// The solve needs a step length. The water's up and gravity belong to the water, not to the body.
	float h = g.time_step_s;
	if (h <= 0.0f)
		return;

	float g_mag = g.gravity;
	float3 up = WaterUp;
	float inv_mass = body.os_com_and_invmass.w;
	float3x3 os_iinv = inv_mass * build_symmetric_3x3(body.inertia_inv_diagonal.xyz, body.inertia_inv_products.xyz);
	float3x3 ws_iinv = rotate_inertia_inv(os_iinv, (float3x3)body.o2w);

	// Wave-radiation damping. A waterline moving up and down relative to the water makes surface waves that carry energy away.
	// The long-wave estimate for heave (Haskind relation, deep water) is B = rho*w^3*A^2/(2g), where A is the waterplane area and
	// w the heave frequency. The waterline stiffness is K = rho*g*A, so B = beta*K with beta = w^3*A/(2g^2). w is the heave
	// frequency sqrt(K/(m + M_a)). The estimate is only valid while the radiated wavelength is long compared with the waterplane,
	// so w is limited to sqrt(g/a), where a = sqrt(A/pi) is the waterplane radius; at higher frequencies the real damping falls,
	// but the motion is already overdamped there. Only heave is damped: the sampled waterline is not symmetric, so applying
	// beta to its roll and pitch terms turns vertical motion into false spin. The damping force is -beta*heave_rate, which
	// resists the waterline's mean rate of rising out of the water due to the body's linear velocity.
	float beta = 0.0f;
	float heave_damping_force = 0.0f;
	if (g.radiation_damping > 0.0f && terms.stiffness > 0.0f && g.fluid_density > 0.0f)
	{
		float area = terms.stiffness / (g.fluid_density * g_mag);
		float w2_heave = terms.stiffness * inv_mass / (1.0f + terms.added_mass * inv_mass);
		float w2_limit = g_mag / sqrt(2.0f * area / tau);
		float w2 = min(w2_heave, w2_limit);
		beta = g.radiation_damping * w2 * sqrt(w2) * area / (2.0f * g_mag * g_mag);
		heave_damping_force = -beta * terms.heave_rate;
	}

	// Wave-making resistance. A body moving horizontally relative to the water leaves a wake of waves behind it, and the energy
	// they carry away resists the motion (see wave_resistance.hlsli). The body is modelled as a Gaussian pressure patch whose load is
	// the displaced volume, whose shape has the horizontal second moments of the displaced volume, and which acts at the mean depth
	// of the displaced volume. Volume moments are used rather than waterplane moments because they stay well defined as the body
	// submerges, where the waterplane shrinks to nothing. The force acts horizontally at the centre of mass, against the velocity
	// relative to the mean water velocity over the displaced volume. It is applied through its secant damping rate R/U, so the
	// implicit step reduces the relative speed without reversing it, like the quadratic drag.
	float wave_damping = 0.0f;
	float3 wave_velocity = float3(0.0f, 0.0f, 0.0f);
	if (g.wave_resistance > 0.0f && terms.volume > BUOY_TINY && g.fluid_density > 0.0f)
	{
		float inv_volume = 1.0f / terms.volume;
		wave_velocity = inv_mass * body.momentum_lin.xyz - terms.volume_water_velocity * inv_volume;
		wave_velocity -= dot(wave_velocity, up) * up;
		float speed = length(wave_velocity);
		if (speed > BUOY_TINY)
		{
			// Central second moments of the displaced volume along and across the direction of motion. The column sums are
			// signed, so sampling noise can make a tiny spread negative; such a body makes no waves.
			float3 along = wave_velocity / speed;
			float3 across = cross(up, along);
			float3x3 vrr = build_symmetric_3x3(terms.volume_rr_diag, terms.volume_rr_off);
			float3 volume_centre = terms.volume_moment * inv_volume;
			float var_along = dot(along, mul(vrr, along)) * inv_volume - dot(volume_centre, along) * dot(volume_centre, along);
			float var_across = dot(across, mul(vrr, across)) * inv_volume - dot(volume_centre, across) * dot(volume_centre, across);
			float depth = max(terms.volume_depth * inv_volume, 0.0f);
			if (var_across > 0.0f && (var_along > 0.0f || depth > 0.0f))
			{
				float resistance = WaveResistance(g.fluid_density, g_mag, terms.volume, speed, sqrt(max(var_along, 0.0f)), sqrt(var_across), depth);
				wave_damping = g.wave_resistance * resistance / speed;
			}
		}
	}

	// Assemble A = D + (h/2)*K + beta*K_heave + C_wave in 3x3 blocks: a_fv is the force caused by linear velocity, a_fw the force caused by
	// angular velocity, a_tv the torque caused by linear velocity, and a_tw the torque caused by angular velocity. A point at r moving
	// with cross(w, r) has force -d*cross(w, r) = d*cross(r, w) and torque -d*cross(r, cross(w, r)) = -d*(|r|^2*I - r*r^T)*w.
	float hk = 0.5f * h;
	float3x3 identity = Identity3x3();
	float3x3 rr = build_symmetric_3x3(terms.damping_ang_rr_diag, terms.damping_ang_rr_off);
	float3x3 a_fv = terms.damping_lin * identity + ((hk + beta) * terms.stiffness) * BuoyOuter(up, up) + wave_damping * (identity - BuoyOuter(up, up));
	float3x3 a_fw = -BuoySkew(terms.damping_ang_moment) + hk * BuoyOuter(up, terms.stiffness_moment);
	float3x3 a_tv = BuoySkew(terms.damping_lin_moment) + hk * BuoyOuter(terms.stiffness_torque_moment, up);
	float3x3 a_tw = (rr._11 + rr._22 + rr._33) * identity - rr + hk * float3x3(terms.stiffness_ts_x, terms.stiffness_ts_y, terms.stiffness_ts_z);

	// Form N = I + (h*A + M_a)*M^-1 in blocks, where M_a is the added mass. The body's momentum change is h*W_eff, but
	// the hydrodynamic wrench also contains -M_a*dv/h because the attached water must change velocity too, so the
	// effective inertia for the step is M + M_a. Locked rotation axes have zero rows and columns in ws_iinv, so the inertia is never inverted.
	float3x3 n_ff = (1.0f + terms.added_mass * inv_mass) * identity + (h * inv_mass) * a_fv;
	float3x3 n_ft = h * mul(a_fw, ws_iinv);
	float3x3 n_tf = (h * inv_mass) * a_tv;
	float3x3 n_tt = identity + h * mul(a_tw, ws_iinv);

	// Solve N*(force, torque) = (force', torque') by eliminating the force block. n_ff = I + (positive semi-definite) is
	// always invertible, and so is its Schur complement because N's eigenvalues are at least one for physical damping.
	// The radiation damping force is added along up, and the wave-making resistance horizontally.
	float3 force = body.force_lin.xyz + (terms.predictor.w + heave_damping_force) * up - wave_damping * wave_velocity;
	float3 torque = body.force_ang.xyz + terms.predictor.xyz;
	float3x3 n_ff_inv = Invert(n_ff);
	float3x3 schur = n_tt - mul(n_tf, mul(n_ff_inv, n_ft));
	float3 torque_eff = mul(Invert(schur), torque - mul(n_tf, mul(n_ff_inv, force)));
	float3 force_eff = mul(n_ff_inv, force - mul(n_ft, torque_eff));
	body.force_lin.xyz = force_eff;
	body.force_ang.xyz = torque_eff;
}

// Add the damping of a sample at offset 'r' from the centre of mass. 'd_lin' resists the body's linear velocity at the point and
// 'd_ang' resists the point velocity due to rotation; drag on the full point velocity uses the same rate for both.
void AddPointDamping(inout BuoyancySums sums, float3 r, float d_lin, float d_ang)
{
	sums.damping_lin += d_lin;
	sums.damping_lin_moment += d_lin * r;
	sums.damping_ang_moment += d_ang * r;
	sums.damping_ang_rr_diag += d_ang * r * r;
	sums.damping_ang_rr_off += d_ang * float3(r.x * r.y, r.x * r.z, r.y * r.z);
}

// Return the nearest positive semi-definite matrix to the symmetric matrix 'm': its eigen-decomposition with negative eigenvalues set to zero.
float3x3 BuoyProjectPsd(float3x3 m)
{
	// Cyclic Jacobi rotations diagonalise 'm' as v*diag(a)*v^T. Each rotation zeroes one off-diagonal element; a few sweeps
	// converge to float precision for a 3x3 matrix.
	float3x3 a = m;
	float3x3 v = Identity3x3();
	[unroll] for (int sweep = 0; sweep != 5; ++sweep)
	{
		[unroll] for (int pair = 0; pair != 3; ++pair)
		{
			// Rotate in the (p, q) plane by the angle that zeroes a[p][q].
			int p = pair == 2 ? 1 : 0;
			int q = pair == 0 ? 1 : 2;
			float apq = a[p][q];
			if (abs(apq) > 1e-30f)
			{
				float theta = (a[q][q] - a[p][p]) / (2.0f * apq);
				float t = (theta >= 0.0f ? 1.0f : -1.0f) / (abs(theta) + sqrt(theta * theta + 1.0f));
				float c = rsqrt(t * t + 1.0f);
				float s = t * c;
				float3x3 j = Identity3x3();
				j[p][p] = c;
				j[q][q] = c;
				j[p][q] = s;
				j[q][p] = -s;
				a = mul(transpose(j), mul(a, j));
				v = mul(v, j);
			}
		}
	}

	// Rebuild the matrix from the non-negative eigenvalues.
	float3 lambda = max(float3(a[0][0], a[1][1], a[2][2]), 0.0f);
	return mul(v, mul(float3x3(lambda.x, 0, 0, 0, lambda.y, 0, 0, 0, lambda.z), transpose(v)));
}

// Add the angular volume damping of the wet volume: a resistance of 'coefficient' per unit volume to the point velocity due to rotation,
// cross(w, r), integrated over the wet volume. The wet volume's moments are sums of signed water columns, and when the columns are much longer
// than the body (a deep body whose bounding box top is far above parts of it) their sampling error can exceed the body's true moments and make
// the summed damping negative about some axis, which injects spin. The damping is therefore rebuilt as that of a solid with the summed volume
// and centroid and with its central second moment projected to the nearest valid (positive semi-definite) one, so it can only remove energy.
void AddVolumeAngularDamping(inout BuoyancySums sums, float coefficient, float3 w)
{
	// A body with no net wet volume has no volume damping.
	float volume = sums.volume;
	if (coefficient <= 0.0f || volume <= 0.0f)
		return;

	// Second moment about the centre of mass: the centroid's part plus the valid central part.
	float3 c = sums.volume_moment / volume;
	float3x3 cc = BuoyOuter(c, c);
	float3x3 central = build_symmetric_3x3(sums.volume_rr_diag, sums.volume_rr_off) / volume - cc;
	float3x3 rr = (coefficient * volume) * (BuoyProjectPsd(central) + cc);

	// The wrench of the damping: force -k*V*cross(w, c) and torque -(trace(rr)*I - rr)*w. Its Jacobian goes into the damping moments.
	float3 moment = (coefficient * volume) * c;
	sums.force_ws += cross(moment, w);
	sums.torque_ws -= (rr._11 + rr._22 + rr._33) * w - mul(rr, w);
	sums.damping_ang_moment += moment;
	sums.damping_ang_rr_diag += float3(rr._11, rr._22, rr._33);
	sums.damping_ang_rr_off += float3(rr._12, rr._13, rr._23);
}

// Add the waterline stiffness 'k' of a wet sample with s = cross(r, up) and torque moment kt = k*t (see BuoyancySums).
void AddWaterlineStiffness(inout BuoyancySums sums, float3 s, float k, float3 kt)
{
	sums.stiffness += k;
	sums.stiffness_moment += k * s;
	sums.stiffness_torque_moment += kt;
	sums.stiffness_ts_x += kt.x * s;
	sums.stiffness_ts_y += kt.y * s;
	sums.stiffness_ts_z += kt.z * s;
}

// Component-wise sum of two records.
BuoyancySums AddSums(BuoyancySums a, BuoyancySums b)
{
	a.force_ws += b.force_ws;
	a.torque_ws += b.torque_ws;
	a.volume += b.volume;
	a.volume_moment += b.volume_moment;
	a.volume_rr_diag += b.volume_rr_diag;
	a.volume_rr_off += b.volume_rr_off;
	a.volume_depth += b.volume_depth;
	a.volume_water_velocity += b.volume_water_velocity;
	a.predictor += b.predictor;
	a.damping_lin += b.damping_lin;
	a.damping_lin_moment += b.damping_lin_moment;
	a.damping_ang_moment += b.damping_ang_moment;
	a.damping_ang_rr_diag += b.damping_ang_rr_diag;
	a.damping_ang_rr_off += b.damping_ang_rr_off;
	a.stiffness += b.stiffness;
	a.stiffness_moment += b.stiffness_moment;
	a.stiffness_torque_moment += b.stiffness_torque_moment;
	a.stiffness_ts_x += b.stiffness_ts_x;
	a.stiffness_ts_y += b.stiffness_ts_y;
	a.stiffness_ts_z += b.stiffness_ts_z;
	a.added_mass += b.added_mass;
	a.heave_rate += b.heave_rate;
	return a;
}

// Sum a record over all threads of the group. Every thread must call this; the result is only valid in thread 0.
// Lanes are summed with wave intrinsics, so shared memory holds one record per wave instead of one per thread.
BuoyancySums ReduceGroup(BuoyancySums sums, uint thread_index, uint thread_count)
{
	// Sum within each wave and publish one record per wave.
	{
		sums.force_ws = WaveActiveSum(sums.force_ws);
		sums.torque_ws = WaveActiveSum(sums.torque_ws);
		sums.volume = WaveActiveSum(sums.volume);
		sums.volume_moment = WaveActiveSum(sums.volume_moment);
		sums.volume_rr_diag = WaveActiveSum(sums.volume_rr_diag);
		sums.volume_rr_off = WaveActiveSum(sums.volume_rr_off);
		sums.volume_depth = WaveActiveSum(sums.volume_depth);
		sums.volume_water_velocity = WaveActiveSum(sums.volume_water_velocity);
		sums.predictor = WaveActiveSum(sums.predictor);
		sums.damping_lin = WaveActiveSum(sums.damping_lin);
		sums.damping_lin_moment = WaveActiveSum(sums.damping_lin_moment);
		sums.damping_ang_moment = WaveActiveSum(sums.damping_ang_moment);
		sums.damping_ang_rr_diag = WaveActiveSum(sums.damping_ang_rr_diag);
		sums.damping_ang_rr_off = WaveActiveSum(sums.damping_ang_rr_off);
		sums.stiffness = WaveActiveSum(sums.stiffness);
		sums.stiffness_moment = WaveActiveSum(sums.stiffness_moment);
		sums.stiffness_torque_moment = WaveActiveSum(sums.stiffness_torque_moment);
		sums.stiffness_ts_x = WaveActiveSum(sums.stiffness_ts_x);
		sums.stiffness_ts_y = WaveActiveSum(sums.stiffness_ts_y);
		sums.stiffness_ts_z = WaveActiveSum(sums.stiffness_ts_z);
		sums.added_mass = WaveActiveSum(sums.added_mass);
		sums.heave_rate = WaveActiveSum(sums.heave_rate);
	}
	uint lane_count = WaveGetLaneCount();
	if (WaveIsFirstLane())
		s_wave_sums[thread_index / lane_count] = sums;

	GroupMemoryBarrierWithGroupSync();

	// Thread 0 is the first lane of wave 0, so it already holds that wave's sum and adds the others.
	if (thread_index == 0)
	{
		uint wave_count = (thread_count + lane_count - 1) / lane_count;
		for (uint wave_index = 1; wave_index < wave_count; ++wave_index)
			sums = AddSums(sums, s_wave_sums[wave_index]);
	}
	return sums;
}

// Evaluate a block of composite-hull surface samples and write one partial record for the reducer. Samples (point + outward
// normal + area) cover the union boundary of the hull's primitives; samples inside another sibling primitive are culled.
// Each wet sample contributes:
//   - water pressure on its cell, which gives the buoyancy force and torque,
//   - the vertical water column between the cell and the water surface, which carries the volume terms: added mass, the
//     wave's lateral dynamic pressure, linear and angular volume damping, and the diagnostic wet volume,
//   - the waterline stiffness, predictor and heave rate used by the implicit solve,
//   - quadratic form drag on windward cells and tangential skin drag.
// The dry part of each cell feels the same form drag relative to the local air.
// The math mirrors the CPU oracle SampleHull (include/pr/physics/buoyancy/buoyancy_sampler.h).
//
// Sample indexing: each hull owns a contiguous range of 'header.group_count' groups starting at 'header.group_base', sized for its own
// sample count. The flat group index is tiled over the dispatch's x and y because one dimension is limited to 65535 groups, and
// g_group_hulls maps it to the owning hull. Each thread streams flat sample indices with a stride of the hull's thread population, so
// hulls with more samples than threads are fully covered. The flat sample index within a hull selects a primitive by searching the
// per-primitive cumulative counts.
numthreads(CSBuoyancySurfaceSamples, BUOYANCY_SAMPLE_THREAD_COUNT, 1, 1)
void CSBuoyancySurfaceSamples(uint3 GID(group_id), uint3 GTID(group_thread_id))
{
	// Groups past the end of the tiled grid have no hull. The test is uniform across the group, so returning before any barrier is safe.
	int global_group_index = int(group_id.x + group_id.y * uint(g.dispatch_width));
	if (global_group_index >= g.group_count)
		return;

	int hull_index = g_group_hulls[global_group_index];
	int thread_index = int(group_thread_id.x);
	int hull_group_index = global_group_index - g_surf_headers[hull_index].group_base;
	int sample_index = hull_group_index * BUOYANCY_SAMPLE_THREAD_COUNT + thread_index;

	BuoyancySums sums = (BuoyancySums)0;

	// The surface pass evaluates independent dimensionless normal and tangential drag coefficients.
	float c_quad = g.quadratic_drag_coefficient;
	float c_tangent = g.tangential_drag_coefficient;

	// The same body state applies to all samples in this group, so reconstruct its velocities once.
	if (thread_index == 0)
	{
		s_body_linear_velocity_ws = float3(0.0f, 0.0f, 0.0f);
		s_body_angular_velocity_ws = float3(0.0f, 0.0f, 0.0f);
		s_hull_top = 0.0f;
		s_pressure_clip = 0.0f;
		if (hull_index < g.hull_count)
		{
			BuoySurfHeader header = g_surf_headers[hull_index];
			s_air_velocity = 0;
			if (g.wind_count != 0)
				s_air_velocity = g_body_wind[header.wind_index].xyz;

			GpuRigidBody body = g_bodies[header.body_index];
			float inv_mass = body.os_com_and_invmass.w;
			if ((body.state_flags & ERigidBodyStateFlags_Static) == 0 && inv_mass > 0.0f)
			{
				float3x3 os_iinv = inv_mass * build_symmetric_3x3(body.inertia_inv_diagonal.xyz, body.inertia_inv_products.xyz);
				float3x3 ws_iinv = rotate_inertia_inv(os_iinv, (float3x3)body.o2w);
				s_body_linear_velocity_ws = inv_mass * body.momentum_lin.xyz;
				s_body_angular_velocity_ws = mul(ws_iinv, body.momentum_ang.xyz);
			}

			// The highest point of the hull's bounding box along the water's up in its current pose. The water columns end there (see the column terms below).
			float3 up = WaterUp;
			float3 centre_ws = mul(body.os_bbox.centre, body.o2w).xyz;
			float3 extent = abs(mul((float3x3)body.o2w, up)) * body.os_bbox.radius.xyz;
			s_hull_top = dot(centre_ws, up) + extent.x + extent.y + extent.z;

			// Remove only a spatially constant hydrostatic head below every local wave surface and above the entire hull.
			// The existing localised elements bound the surface without evaluating waves again at every sample.
			float min_water_height = g.water_level;
			for (int element_index = 0; element_index != header.element_count; ++element_index)
				min_water_height -= WaterFieldElementAmplitudeBound(g_water_field[header.element_base + element_index]);

			s_pressure_clip = max(0.0f, min_water_height - s_hull_top);
			float3 radius_ws = mul(body.os_bbox.radius.xyz, abs((float3x3)body.o2w));
			FindBodyMasks(header.body_index, centre_ws, body.os_bbox.radius.xyz, (float3x3)body.o2w, radius_ws[g.axis]);
			if (s_pressure_clip > 0.0f)
			{
				// Exclusions can open the contributing surface, so its constant pressure head no longer cancels.
				// Test the world-aligned hull bounds once per group, not once per surface sample.
				if (ExclusionMayOverlap(g_water_exclusions_static, 0, centre_ws - radius_ws, centre_ws + radius_ws, ExclusionMaskWater) ||
					ExclusionMayOverlap(g_water_exclusions_dynamic, 0, centre_ws - radius_ws, centre_ws + radius_ws, ExclusionMaskWater) ||
					s_dry_bits != 0 || s_other_masks != 0)
					s_pressure_clip = 0.0f;
			}
		}
	}
	GroupMemoryBarrierWithGroupSync();

	if (hull_index < g.hull_count)
	{
		BuoySurfHeader header = g_surf_headers[hull_index];
		// Stream every ordinal while retaining a bounded number of reduction partials per hull.
		for (; sample_index < header.total_surface_samples; sample_index += header.group_count * BUOYANCY_SAMPLE_THREAD_COUNT)
		{
			GpuRigidBody body = g_bodies[header.body_index];

			// Static / zero-mass bodies have no hydrodynamic response.
			bool dynamic = (body.state_flags & ERigidBodyStateFlags_Static) == 0 && body.os_com_and_invmass.w > 0.0f;
			if (dynamic)
			{
				// Find the first primitive whose exclusive sample end exceeds the ordinal. Equal ends belong to
				// fully hidden primitives and are skipped; a single-primitive hull needs no search.
				int lo_prim = 0;
				int hi_prim = header.prim_count - 1;
				while (lo_prim < hi_prim)
				{
					int mid = lo_prim + (hi_prim - lo_prim) / 2;
					if (sample_index < g_surf_prim_records[header.prim_base + mid].sample_end)
						hi_prim = mid;
					else
						lo_prim = mid + 1;
				}
				int k = lo_prim;
				BuoySurfPrimRecord rec = g_surf_prim_records[header.prim_base + k];
				int local_i = sample_index - (k == 0 ? 0 : g_surf_prim_records[header.prim_base + k - 1].sample_end);
				int patch_begin = rec.patch_begin;
				int patch_count = rec.patch_count;
				float half_cell_height = rec.half_cell_height * body.shape_scale;
				int visible_base = rec.visible_base;

				// Only samples on the hull's union boundary contribute; samples that a sibling primitive hides are interior and never wetted.
				// The classification depends only on the shape, so it was made once when the shape was cached (see buoyancy::HullPrimitivePlan).
				if (((g_surf_visible[visible_base + (local_i >> 5)] >> (local_i & 31)) & 1) != 0)
				{
					// The plan identifies a leaf ordinal, not a second copy of the collision geometry.
					GpuShape prim = g_shapes[body.shape_id];
					if (prim.child_count != 0)
						prim = g_shapes[prim.child_offset + k];

					prim = ShapeInstance(prim, body.shape_scale);

					// Fully-dry early-out. A per-sample skip, not an early return, so every thread still reaches ReduceGroup below.
					// Every sample of the primitive lies at or above its lowest support point, and a cell can only be wet while its
					// sample is less than half a cell height above the water, so a primitive whose lowest point is that far above
					// water_max_height is entirely dry.
					bool fully_dry = false;
					{
						float4x4 s2w = mul(prim.s2rb, body.o2w);
						float lo, hi;
						fully_dry = BuoySupportAlongUp(prim, s2w, WaterUp, lo, hi) && lo >= header.water_max_height + half_cell_height;
					}

					// A dry primitive above a wet keel still catches the wind.
					if (!fully_dry || g.wind_count != 0)
					{
						// Emit a surface sample (point + outward normal) in shape-local space, then lift to
						// COM-root and world. The normal is rotated by s2rb (w=0) and renormalised.
						int lo_patch = 0;
						int hi_patch = patch_count;
						while (lo_patch < hi_patch)
						{
							int mid = lo_patch + (hi_patch - lo_patch) / 2;
							if ((uint) local_i < g_surface_patches[patch_begin + mid].m_sample_end)
								hi_patch = mid;
							else
								lo_patch = mid + 1;
						}
						uint ordinal_begin = lo_patch == 0 ? 0 : g_surface_patches[patch_begin + lo_patch - 1].m_sample_end;
						SurfaceSample sample = EmitSurfaceSample(g_surface_patches[patch_begin + lo_patch], (uint) local_i - ordinal_begin);
						float4 pos_local = float4(sample.m_pos_local.xyz * body.shape_scale, 1);
						float4 normal_local = sample.m_normal_local;
						float weight = sample.m_darea * body.shape_scale * body.shape_scale;
						float3 p_root = mul(float4(pos_local.xyz, 1.0f), prim.s2rb).xyz;
						float3 n_root = BuoyNormaliseOrZero(mul(float4(normal_local.xyz, 0.0f), prim.s2rb).xyz);

						float3 up = WaterUp;
						float3 sample_ws = mul(float4(p_root, 1.0f), body.o2w).xyz;
						float3 normal_ws = BuoyNormaliseOrZero(mul(float4(n_root, 0.0f), body.o2w).xyz);

						// Each sample stands for a surface cell, so forces act on the cell's submerged area (see buoyancy::CellWetFraction).
						float signed_height = dot(sample_ws, up);
						float n_up = dot(normal_ws, up);
						float cell_height = BuoySurfaceCellHeight(weight, n_up);

						// A cell whose bottom is above the highest surface the hull's water can reach is dry wherever the surface is, so skip
						// evaluating the water there. The margin keeps float rounding in BuoyWetFraction from ever giving such a cell a wet part.
						float dry_margin = 0.5f * max(cell_height, 1e-6f) * 1.001f + 1e-6f * abs(signed_height);
						bool above_water = signed_height - header.water_max_height > dry_margin;

						// A cell centred inside a water exclusion volume is wholly dry, so it gets only air drag. Exclusions only remove water,
						// so this is tested after the cheap height cull.
						if (!above_water)
						{
							above_water =
								ExclusionContains(g_water_exclusions_static, 0, sample_ws, ExclusionMaskWater) ||
								ExclusionContains(g_water_exclusions_dynamic, 0, sample_ws, ExclusionMaskWater) ||
								BodyExcludesWater(header.body_index, sample_index, sample_ws);
						}

						// Samples that may be wet evaluate the whole flow state in one pass over the elements, sharing each element's phase and crest profile.
						WaterFieldFlowSample flow = WaterFieldFlowSampleZero();
						flow.height_pressure_gradient.x = header.water_max_height;
						if (!above_water)
							flow = EvaluateWaterFlow(header, sample_ws, g.gravity);

						float4 hg = flow.height_pressure_gradient;
						float wet_fraction = above_water ? 0.0f : BuoyWetFraction(signed_height, hg.x, cell_height);
						float wet_weight = weight * wet_fraction;
						float dry_weight = weight - wet_weight;
						float3 com_ws = mul(float4(body.os_com_and_invmass.xyz, 1.0f), body.o2w).xyz;
						float3 r = sample_ws - com_ws;
						float3 v_point = s_body_linear_velocity_ws + cross(s_body_angular_velocity_ws, r);

						// Air form drag on the dry part of the cell, which matters for light bodies with a large area above the water.
						// It uses the water's windward model and coefficient, relative to the air at the centre of mass.
						float v_n_air = dot(v_point - s_air_velocity, normal_ws);
						if (c_quad > 0.0f && g.air_density > 0.0f && dry_weight > 0.0f && v_n_air > 0.0f)
						{
							float d_air = 0.5f * g.air_density * c_quad * dry_weight * v_n_air;
							float3 dF_air = -(d_air * v_n_air) * normal_ws;
							sums.force_ws += dF_air;
							sums.torque_ws += cross(r, dF_air);
							AddPointDamping(sums, r, d_air, d_air);
						}

						if (wet_weight > 0.0f)
						{
							// Relative flow at the sample (body velocity minus wave-orbital water flow).
							float3 water_velocity_ws = flow.velocity;
							float3 v_rel = v_point - water_velocity_ws;
							float v_n = dot(v_rel, normal_ws);

							// Hydrostatic pressure under the local wave surface acts along the inward normal. 'wet_depth' is the mean depth
							// of the wet part of the cell: the cell spans depths (depth +/- cell_height/2), so a
							// partly wet cell has mean wet depth (depth + cell_height/2)/2, which equals 'depth' when it becomes fully wet.
							// Acting along the normal, the pressure gives the exact torque for any sample count.
							float depth = hg.x - signed_height;
							float wet_depth = wet_fraction < 1.0f ? 0.5f * (depth + 0.5f * cell_height) : depth;

							// A zero-thickness triangle carries surface drag only. It cannot supply pressure, water columns, or waterline stiffness.
							float pressure_weight = prim.type != SHAPE_TRIANGLE ? wet_weight : 0.0f;

							// The vertical water column between this sample and the surface has signed volume depth_area*(-n.up).
							// These columns sum to the wet volume (divergence theorem; there is no pressure at the waterplane), so they
							// carry the volume terms: added mass, the wave's dynamic pressure, and volume damping.
							// Each column ends at the lower of the surface and the hull's top. This removes the same length 'col_clip' from the
							// top and bottom columns at the same horizontal position, so their sums are unchanged on the closed surface, and
							// no cap exists where the clip is non-zero because the hull lies wholly below the surface there. Without the clip, a
							// deep body's volume moments are differences of terms that grow with the depth, and their sampling error can far
							// exceed the body's true moments, which makes the volume damping inject spin.
							float col_clip = max(0.0f, hg.x - s_hull_top);
							float col_len = max(0.0f, wet_depth - col_clip);
							float depth_area = pressure_weight * col_len;
							float dvol = -n_up * depth_area;
							float3 r_col = r + (0.5f * col_len) * up;
							float3 grad_ws = hg.yzw;
							float grad_up = dot(grad_ws, up);
							float3 surface_rates = flow.surface_rates;
							float3 slope_ws = float3(surface_rates.xy, 0.0f);

							// The wave's vertical acceleration scales the pressure: water under a crest supports less than still water.
							// The horizontal resultant of the pressure is evaluated from the columns instead of the sampled normals:
							// by the divergence theorem it is exactly -rho*g*(integral of the surface slope over the wet volume), and the
							// few cells near the waterline of a light body do not cancel accurately. The Froude-Krylov force uses
							// (1 + Ca)*grad instead of the slope, so the attached water is accelerated by the wave as well. The torque uses
							// only the sampled pressure, which acts along the normals, so pressure cannot spin a sphere about its centre.
							// The difference between the column force and the sampled lateral pressure is also a pressure effect, but how it is
							// spread over the surface is not known. Applying it at the columns would put it through the centre of buoyancy,
							// which would make a floating sphere spin in waves, so it adds force only.
							float rho_g = g.fluid_density * g.gravity;
							// Pressure retains the local wave height independently of the clipped volume columns. A constant hydrostatic head
							// has zero force and torque on a closed hull; removing it limits depth-amplified sampling error on composite hulls.
							// Hulls that may intersect water exclusions retain that head because their contributing surface may be open.
							// The wave's dynamic pressure is not constant across the hull, so it is not part of the removed head.
							float pressure_depth = (wet_depth - s_pressure_clip) - (1.0f + g.added_mass_coefficient) * grad_up * wet_depth;
							float3 dF_pressure = -(rho_g * pressure_weight * pressure_depth) * normal_ws;
							float3 grad_lat = grad_ws - grad_up * up;
							float3 dF_lateral = -(rho_g * dvol * (1.0f + g.added_mass_coefficient)) * grad_lat;
							sums.force_ws += dot(dF_pressure, up) * up + dF_lateral;
							sums.torque_ws += cross(r, dF_pressure);
							sums.added_mass += g.added_mass_coefficient * g.fluid_density * dvol;

							// Linear volume damping of the column resists translation relative to the water. The angular volume damping
							// is added once per hull from the volume moments (see AddVolumeAngularDamping).
							if (g.linear_drag_coefficient > 0.0f)
							{
								float d_lin = g.linear_drag_coefficient * dvol;
								float3 f_lin = -d_lin * (s_body_linear_velocity_ws - water_velocity_ws);
								sums.force_ws += f_lin;
								sums.torque_ws += cross(r_col, f_lin);
								sums.damping_lin += d_lin;
								sums.damping_lin_moment += d_lin * r_col;
							}

							// Waterline stiffness: raising the sample by dz reduces depth_area by wet_weight*dz, so the pressure force
							// changes by rho*g*wet_weight*n*dz. Its vertical part, -rho*g*wet_weight*(-n.up)*dz, sums to rho*g*(waterplane
							// area) over the wet surface, and fully submerged bodies get zero. Its torque, rho*g*wet_weight*cross(r, n)*dz,
							// passes through the centre of a sphere. The predictor is the change in this waterline force over the step
							// for the point's velocity relative to the moving water surface, and the heave rate is the same rate for the
							// body's linear velocity only (see ApplyImplicitResponse).
							float stiffness = rho_g * pressure_weight * -n_up;
							float3 r_up = cross(r, up);
							float3 k_torque = -rho_g * pressure_weight * cross(r, normal_ws);
							float3 surface_normal = up - slope_ws;
							float rise_rate = -g.time_step_s * (dot(v_point, surface_normal) - surface_rates.z);
							AddWaterlineStiffness(sums, r_up, stiffness, k_torque);
							sums.predictor += float4(rise_rate * k_torque, rise_rate * stiffness);
							sums.heave_rate += stiffness * (dot(s_body_linear_velocity_ws, surface_normal) - surface_rates.z);

							// Volume moments of the column, for the wave-making resistance and the diagnostic centre of buoyancy.
							sums.volume += dvol;
							sums.volume_moment += dvol * r_col;
							float3 r_len = (col_len * 0.28867513f) * up; // col_len / sqrt(12)
							sums.volume_rr_diag += dvol * (r_col * r_col + r_len * r_len);
							sums.volume_rr_off += dvol * (float3(r_col.x * r_col.y, r_col.x * r_col.z, r_col.y * r_col.z) + float3(r_len.x * r_len.y, r_len.x * r_len.z, r_len.y * r_len.z));
							sums.volume_depth += dvol * (col_clip + 0.5f * col_len);
							sums.volume_water_velocity += dvol * water_velocity_ws;

							// Quadratic form drag acts only on faces moving outward into the fluid. The implicit solve uses
							// its secant damping rate, 0.5*rho*Cd*dA*v_n (force / speed). For pure quadratic drag this makes
							// the step v' = v / (1 + h*c*v/m), which is the exact solution and never reverses the velocity.
							float3 dF = float3(0.0f, 0.0f, 0.0f);
							float damping = 0.0f;
							if (c_quad > 0.0f && v_n > 0.0f)
							{
								float d_quad = 0.5f * g.fluid_density * c_quad * wet_weight * v_n;
								dF -= (d_quad * v_n) * normal_ws;
								damping += d_quad;
							}

							// Tangential drag opposes the complete in-plane relative velocity. The
							// length(v_t) * v_t form is quadratic in speed and continuous through zero.
							if (c_tangent > 0.0f)
							{
								float3 v_t = v_rel - v_n * normal_ws;
								float d_tangent = 0.5f * g.fluid_density * c_tangent * wet_weight * length(v_t);
								dF -= d_tangent * v_t;
								damping += d_tangent;
							}

							// Each sample's drag damping rate resists the full velocity of its point, treated as isotropic.
							sums.force_ws += dF;
							sums.torque_ws += cross(r, dF);
							AddPointDamping(sums, r, damping, damping);
						}
					}
				}
			}
		}
	}

	sums = ReduceGroup(sums, uint(thread_index), BUOYANCY_SAMPLE_THREAD_COUNT);
	if (thread_index == 0)
		g_partials[global_group_index] = sums;
}

// Reduce all surface partials for one composite hull, add the hydrodynamic force/torque to the body accumulator, and apply
// the implicit solve. Diagnostics report the sampled wrench (buoyancy + drag) before the implicit solve, with the wet volume
// and centre of buoyancy recovered from the water columns.
numthreads(CSBuoyancySurfaceReduce, BUOYANCY_REDUCE_THREAD_COUNT, 1, 1)
void CSBuoyancySurfaceReduce(uint3 GID(group_id), uint3 GTID(group_thread_id))
{
	int hull_index = int(group_id.x);
	int thread_index = int(group_thread_id.x);

	// Each thread reads at most one of the hull's partials; the host bounds a hull's group count by the thread count.
	BuoyancySums sums = (BuoyancySums)0;
	if (hull_index < g.hull_count)
	{
		BuoySurfHeader header = g_surf_headers[hull_index];
		if (thread_index < header.group_count)
			sums = g_partials[header.group_base + thread_index];
	}

	sums = ReduceGroup(sums, uint(thread_index), BUOYANCY_REDUCE_THREAD_COUNT);
	if (thread_index == 0 && hull_index < g.hull_count)
	{
		// Apply the hull's wrench through the implicit solve.
		BuoySurfHeader header = g_surf_headers[hull_index];
		GpuRigidBody body = g_bodies[header.body_index];
		bool dynamic = (body.state_flags & ERigidBodyStateFlags_Static) == 0 && body.os_com_and_invmass.w > 0.0f;
		if (dynamic)
		{
			// The angular volume damping needs the hull's complete volume moments, so it is added here rather than per sample.
			float inv_mass = body.os_com_and_invmass.w;
			float3x3 ws_iinv = rotate_inertia_inv(inv_mass * build_symmetric_3x3(body.inertia_inv_diagonal.xyz, body.inertia_inv_products.xyz), (float3x3)body.o2w);
			AddVolumeAngularDamping(sums, g.angular_drag_coefficient, mul(ws_iinv, body.momentum_ang.xyz));

			body.force_lin.xyz += sums.force_ws;
			body.force_ang.xyz += sums.torque_ws;
			ApplyImplicitResponse(body, sums);
			g_bodies[header.body_index] = body;
		}

		// Wet volume and centre of buoyancy are validation outputs and do not participate in force application.
		if (g.enable_diagnostics != 0)
		{
			float volume = sums.volume;
			float has_volume = volume > BUOY_TINY ? 1.0f : 0.0f;
			float3 com_ws = mul(float4(body.os_com_and_invmass.xyz, 1.0f), body.o2w).xyz;
			float3 centre_buoyancy_ws = has_volume != 0.0f ? com_ws + sums.volume_moment / volume : float3(0.0f, 0.0f, 0.0f);
			g_diagnostics[hull_index].force_ws = float4(sums.force_ws, 0.0f);
			g_diagnostics[hull_index].torque_ws = float4(sums.torque_ws, 0.0f);
			g_diagnostics[hull_index].centre_buoyancy_ws = float4(centre_buoyancy_ws, has_volume);
			g_diagnostics[hull_index].volume_m3 = volume;
			g_diagnostics[hull_index].valid = 1;
			g_diagnostics[hull_index].pad0 = 0.0f;
			g_diagnostics[hull_index].pad1 = 0.0f;
		}
	}
}
