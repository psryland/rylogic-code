//*********************************************
// Physics Engine — GPU Integration Compute Shader
//  Copyright (C) Rylogic Ltd 2025
//*********************************************
// Störmer-Verlet (kick-drift-kick) symplectic integrator running on the GPU.
// Each thread processes one rigid body. The algorithm is identical to the CPU
// Evolve() function in integrator.cpp — see that file for detailed comments.
//
// Buffer layout:
//   t0: StructuredBuffer<GpuFrameForce>       — frame-constant force seed
//   t1: StructuredBuffer<GpuDriftClampRange>  — per-body drift-clamp instance range (CSIntegrate only)
//   t2: StructuredBuffer<GpuDriftClampPlane>  — drift-clamp planes, 'DriftClampSlotsPerInstance' per instance (CSIntegrate only)
//   t3: StructuredBuffer<GpuShape>            — packed shapes, used to bound compound bodies by their leaves (CSIntegrate only)
//   u0: RWStructuredBuffer<GpuCollisionCounters> - shared step counters
//   u1: RWStructuredBuffer<GpuRigidBody>      — per-body dynamic state (read/write)
//   u2: RWStructuredBuffer<int>               — per-body encoded BodyIndex (write)
//   u3: RWStructuredBuffer<float>             — expanded sort-axis AABB value (write)
//   u4: RWStructuredBuffer<BBox>              — per-body exact world-space bounding box (write)
//   b0: cbuffer with time step and body count
//
// Matrix convention (row-vector / DirectX-style):
//   C++ m4x4 stores columns contiguously as x, y, z, w members.
//   HLSL 'row_major float4x4' maps each row to one C++ column.
//   For vector transforms: mul(v, M) applies the rotation/transform.
//   For matrix compose:    mul(A, B) composes A then B (C++ equivalent: B_cpp * A_cpp).
//   See spatial_algebra.hlsli for full convention documentation.

#include "pr/hlsl/core.hlsli"
#include "pr/hlsl/interop.hlsli"
#include "pr/hlsl/spatial_algebra.hlsli"
#include "pr/hlsl/bounding_box.hlsli"
#include "physics/src/compute/physics_types.hlsli"
#include "physics/src/compute/body_twist.hlsli"

#ifdef __cplusplus
namespace pr::physics {
#endif

// Integration parameters
struct cbIntegrate
{
	float dt;
	int body_count;
	int sleeping_enabled;
	float broadphase_aabb_margin;
	float sleep_velocity_threshold_lin;
	float sleep_velocity_threshold_ang;
	int broadphase_sort_axis;
	int clamp_body_count; // Bodies [0, clamp_body_count) have drift-clamp ranges in t1. Zero disables drift clamps.
	uint clamp_modes;     // Bit 'm' set when the slots of world-contact mode 'm' hold current clamps.
	float pad0;
	float pad1;
	float pad2;
};

// Shader resources
ConstantBuffer<cbIntegrate> resource(g, b0);
StructuredBuffer<GpuFrameForce> resource(g_frame_forces, t0);
StructuredBuffer<GpuDriftClampRange> resource(g_clamp_ranges, t1);
StructuredBuffer<GpuDriftClampPlane> resource(g_clamps, t2);
StructuredBuffer<GpuShape> resource(g_shapes, t3);
RWStructuredBuffer<GpuCollisionCounters> resource(g_counters, u0);
RWStructuredBuffer<GpuRigidBody> resource(g_bodies, u1);
RWStructuredBuffer<int> resource(g_aabb_idx, u2);
RWStructuredBuffer<float> resource(g_aabb_sort, u3);
RWStructuredBuffer<BBox> resource(g_aabb_box, u4);

static const int AngularDriftSubstepMax = 32;
static const float AngularDriftMaxRadians = 0.25f;
static const int PrincipalAxesSweepCount = 4;
static const float PrincipalAxesTolerance = 1e-7f;
static const int DriftClampPassCount = 4;

// Keep the drifted body on the permitted side of its drift-clamp planes by translating the end-of-drift centre of mass. Only the integrated
// position changes; momentum is untouched, so the following collision pass sees the body touching the surface with its full approach velocity
// and the contact solver applies the real impact, including restitution and friction. Rotation is kept, and each plane pushes the body along
// its own normal, so a few passes are used to settle several planes that push in different directions.
void ApplyDriftClamps(inout float3 new_com_pos, float3x3 new_rot, float3 os_com, int idx)
{
	// Bodies without ranges, and integrations that are not followed by a collision pass, have no current clamps.
	if (idx >= g.clamp_body_count || g.clamp_modes == 0)
		return;

	GpuDriftClampRange range = g_clamp_ranges[idx];
	for (int pass = 0; pass != DriftClampPassCount; ++pass)
	{
		// Visit the valid slots of each active mode. Slots of inactive modes are never written, so they must not be read as empty.
		for (uint i = 0; i != range.count; ++i)
		{
			for (uint mode = 0; mode != 2; ++mode)
			{
				if ((g.clamp_modes & (1u << mode)) == 0)
					continue;

				for (uint quadrant = 0; quadrant != DriftClampSlotsPerMode; ++quadrant)
				{
					// Measure the clamped point at the drifted pose and move the body back onto the plane if the point crossed it.
					GpuDriftClampPlane clamp = g_clamps[(range.first + i) * DriftClampSlotsPerInstance + mode * DriftClampSlotsPerMode + quadrant];
					if (clamp.point_bs.w == 0)
						continue;

					float3 new_pos = new_com_pos - mul(os_com, new_rot);
					float3 point_ws = mul(clamp.point_bs.xyz, new_rot) + new_pos;
					float separation = dot(clamp.plane_ws.xyz, point_ws) - clamp.plane_ws.w;
					if (separation < 0)
						new_com_pos -= clamp.plane_ws.xyz * separation;
				}
			}
		}
	}
}

// Restore frame-constant forces before per-substep GPU force modules add state-dependent contributions.
numthreads(CSSeedWorkingForces, IntegrateThreadCount, 1, 1)
void CSSeedWorkingForces(int3 DTID(dtid))
{
	int idx = dtid.x;
	if (idx >= g.body_count)
		return;

	GpuRigidBody body = g_bodies[idx];
	GpuFrameForce frame_force = g_frame_forces[idx];
	body.force_ang = frame_force.force_ang;
	body.force_lin = float4(frame_force.force_lin.xyz, 0);

	// A sleeper's working force omits gravity and an awake body's includes it, matching the packing rule. 'force_lin.w != 0' marks a seed packed while
	// the body slept. When the sleep state has changed since upload, add or remove gravity so the invariant holds and the wake in CSIntegrate can restore it.
	float inv_mass = body.os_com_and_invmass.w;
	bool packed_asleep = frame_force.force_lin.w != 0;
	bool sleeping = AllSet(body.state_flags, ERigidBodyStateFlags_Sleeping);
	if (packed_asleep != sleeping && inv_mass > 0.0f)
		body.force_lin.xyz += (packed_asleep ? 1.0f : -1.0f) * body.ws_gravity.xyz / inv_mass;

	g_bodies[idx] = body;
}

// Build an axis-angle vector for a principal-axis rotation.
float3 PrincipalAxisAngle(int axis, float angle)
{
	switch (axis)
	{
		case 0:
		{
			return float3(angle, 0, 0);
		}
		case 1:
		{
			return float3(0, angle, 0);
		}
		case 2:
		{
			return float3(0, 0, angle);
		}
		default:
		{
			return float3(0, 0, 0);
		}
	}
}

// Return the component of 'vec' selected by a principal-axis index.
float PrincipalAxisComponent(float3 vec, int axis)
{
	switch (axis)
	{
		case 0:
		{
			return vec.x;
		}
		case 1:
		{
			return vec.y;
		}
		case 2:
		{
			return vec.z;
		}
		default:
		{
			return 0.0f;
		}
	}
}

// Apply the exact flow for one diagonal inertia principal-axis Hamiltonian term.
void SymplecticAxisDrift(inout float3x3 rot, inout float3 momentum_os, float3 inertia_inv_diagonal, float inv_mass, int axis, float elapsed_seconds)
{
	float omega = inv_mass * PrincipalAxisComponent(inertia_inv_diagonal, axis) * PrincipalAxisComponent(momentum_os, axis);
	float3 axis_angle = PrincipalAxisAngle(axis, omega * elapsed_seconds);
	float3x3 axis_rot = rodrigues_rotation(axis_angle);
	float3x3 axis_inv = rodrigues_rotation(-axis_angle);
	rot = mul(axis_rot, rot);
	momentum_os = mul(momentum_os, axis_inv);
}

// Integrate a torque-free diagonal-inertia angular drift using symmetric principal-axis splitting.
void SymplecticAngularDrift(inout float3x3 rot, float3 momentum_ang, float3 inertia_inv_diagonal, float inv_mass, float elapsed_seconds, int angular_steps)
{
	float3 momentum_os = mul(rot, momentum_ang);
	float angular_dt = elapsed_seconds / (float)angular_steps;
	for (int angular_step = 0; angular_step != angular_steps; ++angular_step)
	{
		// Strang-split the free-rigid-body Hamiltonian into exact principal-axis flows. Each axis flow rotates the orientation in the body frame
		// and counter-rotates body-space angular momentum, preserving the fixed world angular momentum without solving an implicit midpoint.
		SymplecticAxisDrift(rot, momentum_os, inertia_inv_diagonal, inv_mass, 0, angular_dt * 0.5f);
		SymplecticAxisDrift(rot, momentum_os, inertia_inv_diagonal, inv_mass, 1, angular_dt * 0.5f);
		SymplecticAxisDrift(rot, momentum_os, inertia_inv_diagonal, inv_mass, 2, angular_dt);
		SymplecticAxisDrift(rot, momentum_os, inertia_inv_diagonal, inv_mass, 1, angular_dt * 0.5f);
		SymplecticAxisDrift(rot, momentum_os, inertia_inv_diagonal, inv_mass, 0, angular_dt * 0.5f);

		rot = orthonorm3x3(rot);
		if (angular_step + 1 != angular_steps)
			momentum_os = mul(rot, momentum_ang);
	}
}

// Apply one Jacobi rotation that zeroes the (p,q) element of the symmetric matrix 'a' and accumulates the rotation into the eigenvectors 'v'.
// 'v[k]' is the k'th eigenvector. Mirrors 'JacobiRotate' in integrator.cpp.
void JacobiRotate(inout float a[3][3], inout float v[3][3], int p, int q)
{
	// Treat elements that are negligible relative to the diagonal as zero. This also bounds 'theta' so its square cannot overflow.
	float apq = a[p][q];
	if (abs(apq) <= PrincipalAxesTolerance * (abs(a[p][p]) + abs(a[q][q])))
	{
		a[p][q] = 0.0f;
		a[q][p] = 0.0f;
		return;
	}

	// Choose the smaller rotation angle that zeroes the element, expressed as t = tan(angle), c = cos(angle), s = sin(angle).
	float theta = (a[q][q] - a[p][p]) / (2.0f * apq);
	float t = (theta >= 0.0f ? 1.0f : -1.0f) / (abs(theta) + sqrt(theta * theta + 1.0f));
	float c = 1.0f / sqrt(t * t + 1.0f);
	float s = t * c;

	// Rotate the matrix in the (p,q) plane. 'r' is the remaining index.
	int r = 3 - p - q;
	float arp = a[r][p];
	float arq = a[r][q];
	a[p][p] -= t * apq;
	a[q][q] += t * apq;
	a[p][q] = 0.0f;
	a[q][p] = 0.0f;
	a[r][p] = c * arp - s * arq;
	a[p][r] = a[r][p];
	a[r][q] = s * arp + c * arq;
	a[q][r] = a[r][q];

	// Accumulate the same rotation into the eigenvectors
	for (int k = 0; k != 3; ++k)
	{
		float vp = v[p][k];
		float vq = v[q][k];
		v[p][k] = c * vp - s * vq;
		v[q][k] = s * vp + c * vq;
	}
}

// Find the principal axes of a symmetric object-space inverse inertia. Returns a proper rotation 'axes' whose rows are the principal axes
// in object space, and the inverse inertia about each axis in 'diag', with a largest inverse inertia on the final axis.
void PrincipalAxes(float3x3 iinv, out float3x3 axes, out float3 diag)
{
	// Diagonalise with a fixed number of cyclic Jacobi sweeps, matching the CPU integrator so both produce the same result for the same input.
	float a[3][3];
	float v[3][3];
	for (int i = 0; i != 3; ++i)
	{
		for (int j = 0; j != 3; ++j)
		{
			a[i][j] = iinv[i][j];
			v[i][j] = i == j ? 1.0f : 0.0f;
		}
	}
	for (int sweep = 0; sweep != PrincipalAxesSweepCount; ++sweep)
	{
		JacobiRotate(a, v, 0, 1);
		JacobiRotate(a, v, 0, 2);
		JacobiRotate(a, v, 1, 2);
	}

	// Jacobi rotations preserve handedness, so the eigenvector basis is already a proper rotation
	axes = float3x3(v[0][0], v[0][1], v[0][2], v[1][0], v[1][1], v[1][2], v[2][0], v[2][1], v[2][2]);
	diag = float3(a[0][0], a[1][1], a[2][2]);

	// Match the CPU's cyclic principal-axis ordering; see PrincipalAxes in integrator.cpp for the split and handedness constraints.
	if (diag.x > diag.y && diag.x > diag.z)
	{
		axes = float3x3(axes[1], axes[2], axes[0]);
		diag = diag.yzx;
	}
	else if (diag.y > diag.z)
	{
		axes = float3x3(axes[2], axes[0], axes[1]);
		diag = diag.zxy;
	}
}

// True when the body's current twist is below the configured sleep thresholds.
bool LowVelocity(GpuRigidBody body)
{
	// See 'BelowSleepSpeed'
	return BelowSleepSpeed(body, g.sleep_velocity_threshold_lin, g.sleep_velocity_threshold_ang);
}

// Return the world-space bounds of a body's shape. Compound shapes are bounded by the union of their leaves' world-space boxes.
odr BBox BodyWorldBounds(in_(GpuRigidBody) body)
{
	// Shape-less bodies, convex shapes and empty compounds use the whole-body box.
	if (body.shape_id < 0)
		return body.os_bbox.Transform(body.o2w);

	// Only a compound root has leaves to bound.
	GpuShape root = g_shapes[body.shape_id];
	if (root.type != SHAPE_ARRAY || root.child_count == 0)
		return body.os_bbox.Transform(body.o2w);

	// Rotating a compound's whole-body box inflates it on every axis, while each leaf box only inflates by its own extent.
	// The leaf boxes are body-space boxes inside the whole-body box, so their union is never larger than the rotated whole-body box.
	BBox ws_bbox = ShapeInstanceBounds(g_shapes[root.child_offset].rb_bbox, body.shape_scale).Transform(body.o2w);
	for (int i = 1; i != root.child_count; ++i)
		ws_bbox = ws_bbox.Union(ShapeInstanceBounds(g_shapes[root.child_offset + i].rb_bbox, body.shape_scale).Transform(body.o2w));

	return ws_bbox;
}

// Compute the world-space AABB for a body and write it to the output buffers.
odr void UpdateAABB(in_(GpuRigidBody) body, int idx)
{
	BBox ws_bbox = BodyWorldBounds(body);
	float3 ws_centre = ws_bbox.centre.xyz;
	float3 ws_radius = ws_bbox.radius.xyz;
	float margin = max(g.broadphase_aabb_margin, 0.0f);
	float sort_centre = ws_centre.x;
	float sort_radius = ws_radius.x;
	switch (g.broadphase_sort_axis)
	{
		case 1:
		{
			sort_centre = ws_centre.y;
			sort_radius = ws_radius.y;
			break;
		}
		case 2:
		{
			sort_centre = ws_centre.z;
			sort_radius = ws_radius.z;
			break;
		}
		default:
		{
			break;
		}
	}

	// Write exact bounds for final broadphase filtering and readback, plus a conservative
	// expanded sort-axis interval so just-touching chains are considered candidates.
	g_aabb_box[idx] = ws_bbox;
	g_aabb_sort[2 * idx + 0] = sort_centre - sort_radius - margin;
	g_aabb_sort[2 * idx + 1] = sort_centre + sort_radius + margin;
	g_aabb_idx[2 * idx + 0] = (idx << 1) | 0;
	g_aabb_idx[2 * idx + 1] = (idx << 1) | 1;
}

numthreads(CSIntegrate, IntegrateThreadCount, 1, 1)
void CSIntegrate(int3 DTID(dtid))
{
	int idx = dtid.x;
	if (idx >= g.body_count)
		return;

	// Load the body's dynamic state
	GpuRigidBody body = g_bodies[idx];

	// Kinematic bodies follow their twist and ignore forces. They have no sleep state of their own.
	if (KinematicBody(body))
	{
		KinematicDrift(body, g.dt);
		g_bodies[idx] = body;
		UpdateAABB(body, idx);
		return;
	}

	float half_dt = g.dt * 0.5f;
	float inv_mass = body.os_com_and_invmass.w;
	float3 os_com = body.os_com_and_invmass.xyz;

	// ---- Step 1: Half-kick — advance momentum by half the force impulse ----
	body.momentum_ang += body.force_ang * half_dt;
	body.momentum_lin += body.force_lin * half_dt;

	// ---- Sleep check: if body is sleeping and momentum is below thresholds, skip dynamics ----
	bool low_velocity = inv_mass > 0.0f && LowVelocity(body);
	bool was_asleep = AllSet(body.state_flags, ERigidBodyStateFlags_Sleeping);

	bool force_awake = !g.sleeping_enabled || AllSet(body.state_flags, ERigidBodyStateFlags_NeverSleep);
	if (force_awake)
		body.state_flags = SetFlag(body.state_flags, ERigidBodyStateFlags_Sleeping, false);

	bool stay_asleep = !force_awake && AllSet(body.state_flags, ERigidBodyStateFlags_Sleeping) && low_velocity;
	if (stay_asleep)
	{
		// Sleeping body: zero momentum and forces, keep position unchanged.
		body.momentum_ang = float4(0, 0, 0, 0);
		body.momentum_lin = float4(0, 0, 0, 0);
		body.force_ang = float4(0, 0, 0, 0);
		body.force_lin = float4(0, 0, 0, 0);
		g_bodies[idx] = body;

		// Still need to output the AABBs so the broadphase can detect collisions that wake us
		UpdateAABB(body, idx);
		return;
	}
	if (AllSet(body.state_flags, ERigidBodyStateFlags_Sleeping))
	{
		body.state_flags = SetFlag(body.state_flags, ERigidBodyStateFlags_Sleeping, false);
		body.sleep.timer_s = 0.0f;
		body.sleep.island_id = -1;
		body.sleep.generation++;
		body.sleep.flags = 0;
	}

	// A sleeper's working force omits gravity (see CSSeedWorkingForces). Restore it now that the body is awake, including the half-kick it missed above.
	if (was_asleep && inv_mass > 0.0f)
	{
		float3 gravity_force = body.ws_gravity.xyz / inv_mass;
		body.force_lin.xyz += gravity_force;
		body.momentum_lin.xyz += gravity_force * half_dt;
	}

	// ---- Step 2: Drift — update position and orientation ----
	float3 inertia_diag = body.inertia_inv_diagonal.xyz;
	float3 inertia_prod = body.inertia_inv_products.xyz;
	bool isotropic_inertia =
		inertia_prod.x == 0.0f &&
		inertia_prod.y == 0.0f &&
		inertia_prod.z == 0.0f &&
		inertia_diag.x == inertia_diag.y &&
		inertia_diag.x == inertia_diag.z;

	// Build the object-space unit inverse inertia (not mass-scaled).
	float3x3 os_iinv_unit = build_symmetric_3x3(
		inertia_diag,
		inertia_prod);

	// Extract the 3x3 rotation from the transform (rows = basis vectors in row-vector convention)
	float3x3 rot = (float3x3)body.o2w;

	// Compute velocity from momentum (block-diagonal — no coupling terms).
	// omega = Ic_inv * h_ang, v_com = h_lin / m.
	float3 vel_ang;
	if (isotropic_inertia)
	{
		vel_ang = (inv_mass * inertia_diag.x) * body.momentum_ang.xyz;
	}
	else
	{
		float3x3 ws_iinv_unit = rotate_inertia_inv(os_iinv_unit, rot);
		float3x3 ws_iinv = inv_mass * ws_iinv_unit;
		vel_ang = mul(ws_iinv, body.momentum_ang.xyz);
	}
	float3 vel_lin = inv_mass * body.momentum_lin.xyz;

	float3x3 new_rot = rot;
	float angular_speed_sq = dot(vel_ang, vel_ang);
	if (angular_speed_sq != 0.0f)
	{
		if (isotropic_inertia)
		{
			float3x3 dR = rodrigues_rotation(vel_ang * g.dt);
			new_rot = mul(new_rot, dR);
			new_rot = orthonorm3x3(new_rot);
		}
		else
		{
			// Drift the body's principal frame with the exact principal-axis split. This stays stable for slender bodies at any spin rate,
			// unlike an implicit midpoint solved by fixed-point iteration, which stops converging once the spin is fast relative to the step.
			float3x3 axes;
			float3 principal_iinv;
			PrincipalAxes(os_iinv_unit, axes, principal_iinv);

			int angular_steps = clamp((int)ceil(sqrt(angular_speed_sq) * g.dt / AngularDriftMaxRadians), 1, AngularDriftSubstepMax);
			float3x3 principal_rot = mul(axes, new_rot);
			SymplecticAngularDrift(principal_rot, body.momentum_ang.xyz, principal_iinv, inv_mass, g.dt, angular_steps);
			new_rot = orthonorm3x3(mul(transpose(axes), principal_rot));
		}
	}

	// CoM-based position update: translate CoM, derive model origin from new rotation.
	float3 com_ws = mul(os_com, rot);          // world-space CoM offset
	float3 com_pos = body.o2w[3].xyz + com_ws; // world-space CoM position
	float3 new_com_pos = com_pos + vel_lin * g.dt;
	ApplyDriftClamps(new_com_pos, new_rot, os_com, idx);
	float3 new_pos = new_com_pos - mul(os_com, new_rot);

	// Write back the updated transform
	body.o2w[0] = float4(new_rot[0], 0);
	body.o2w[1] = float4(new_rot[1], 0);
	body.o2w[2] = float4(new_rot[2], 0);
	body.o2w[3] = float4(new_pos, 1);

	// ---- Step 3: Half-kick — advance momentum by second half ----
	body.momentum_ang += body.force_ang * half_dt;
	body.momentum_lin += body.force_lin * half_dt;

	// Zero forces (they must be re-applied each frame)
	body.force_ang = float4(0, 0, 0, 0);
	body.force_lin = float4(0, 0, 0, 0);

	// Write results
	g_bodies[idx] = body;

	// Compute world-space AABB from object-space bbox and the updated transform.
	UpdateAABB(body, idx);
}

#ifdef __cplusplus
}
#endif
