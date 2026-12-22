//*********************************************
// Physics Engine — Specialised Collision Functions
//  Copyright (C) Rylogic Ltd 2026
//*********************************************
// Analytic and semi-analytic collision tests for shape pairs where GJK/EPA
// would produce poor results due to implicit curved surfaces.
//
// WARNING: GJK/EPA should NOT be used when either shape is implicitly curved
// (sphere, thick line). EPA approximates the Minkowski boundary with a polytope,
// which cannot accurately represent curved surfaces. This leads to:
//   - Inaccurate contact normals (off-axis by many degrees)
//   - Poor EPA convergence (hitting iteration limits → TDR on GPU)
//   - Energy drift in the physics simulation
//
// For pairs involving implicit shapes (sphere, thick line), use either:
//   - Direct analytic tests (sphere-sphere, box-sphere, line-sphere, line-line)
//   - "GJK with margins": run closest-point GJK on the core shape (sphere centre
//     or line skeleton) vs the convex shape, then add the radius/thickness margin
//     analytically. This avoids EPA entirely and gives exact normals.
//
// Collision dispatch matrix (15 unique pairs from 5 shape types):
//
//   Analytic (no GJK):
//     Sphere vs Sphere         — distance test
//     Box vs Sphere            — closest point on OBB
//     Line vs Sphere           — closest point on segment + combined radii
//     Line vs Line             — closest segment-segment + combined thickness
//     Line vs Box              — iterative closest point on OBB + thickness
//     Triangle vs Line         — closest segment-triangle + thickness
//     Box vs Box               — SAT (15 axes)
//     Triangle vs Box          — SAT (13 axes)
//     Triangle vs Triangle     — SAT (2 face + 9 edge axes)
//
//   GJK with margins (GJK on core shape, add radius analytically):
//     Triangle vs Sphere       — GJK point-vs-triangle + radius
//     Polytope vs Sphere       — GJK point-vs-polytope + radius
//     Polytope vs Line         — GJK skeleton-vs-polytope + thickness
//
//   Topology SAT:
//     Polytope vs Box
//     Polytope vs Triangle
//     Polytope vs Polytope
//
//   Cylinder SAT (exact projections onto axes chosen from the cylinder's caps, side and rims):
//     Cylinder vs Box
//     Cylinder vs Triangle
//     Cylinder vs Polytope
//
//   Cylinder vs Sphere and Cylinder vs Line use GJK with margins. Cylinder vs Cylinder uses cheap exact tests (separation, exactly parallel axes,
//   crossed sides) and falls back to GJK + EPA for the remaining poses.
#ifndef PR_PHYSICS_COLLISION_HLSLI
#define PR_PHYSICS_COLLISION_HLSLI
#include "pr/hlsl/core.hlsli"
#include "pr/hlsl/vector.hlsli"
#include "pr/hlsl/interop.hlsli"
#include "pr/hlsl/closest_point.hlsli"
#include "physics/src/compute/physics_types.hlsli"
#include "physics/src/compute/gjk.hlsli"

#ifdef __cplusplus
namespace pr::physics {
#endif

// ---- Constants ----
static const float Eps = 1e-8f;
static const float ContactStrictFeatureTol = 1e-4f;
static const float ContactFaceFeatureTol = 2e-2f;
static const float ContactParallelFaceTol = 1.0f - 0.5f * ContactFaceFeatureTol * ContactFaceFeatureTol;

// ---- Helpers ----
// Get the world-space vertices of a triangle shape
odr void GetTriangleVerts(in_(GpuShape) tri, float4x4 tri_w, in_(StructuredBuffer<float4>) verts, out_(float4) v0, out_(float4) v1, out_(float4) v2)
{
	v0 = mul(ShapeVertex(tri, 0, verts), tri_w);
	v1 = mul(ShapeVertex(tri, 1, verts), tri_w);
	v2 = mul(ShapeVertex(tri, 2, verts), tri_w);
}

// Clip a line segment's parametric range [t0,t1] against a half-plane.
// Half-plane: dot(P - plane_pt, plane_n) >= 0. Returns false if fully clipped.
odr bool ClipSegmentToHalfPlane(float3 seg_s, float3 seg_e, float3 plane_pt, float3 plane_n, inout_(float) t0, inout_(float) t1)
{
	if (t0 >= t1)
		return false;

	float ds = dot(seg_s - plane_pt, plane_n);
	float de = dot(seg_e - plane_pt, plane_n);

	if (ds >= 0 && de >= 0) return true;
	if (ds < 0 && de < 0) { t1 = t0; return false; }

	float t_cross = ds / (ds - de);
	if (ds < 0)
		t0 = max(t0, t_cross);
	else
		t1 = min(t1, t_cross);

	return t0 < t1;
}

// Determine the support feature of a box in a given direction.
// Returns the feature vertex count (1=vert, 2=edge, 4=quad) and fills 'pts'.
// Mirrors the CPU SupportFeature() in support.h.
odr int BoxSupportFeature(float3 pos, float3x3 rot, float3 h, float3 dir, float feature_tol, arrayout_(float3, pts, 4))
{
	pts[0] = pts[1] = pts[2] = pts[3] = pos;
	int count = 1;

	for (int i = 0; i != 3; ++i)
	{
		float d = dot(rot[i], dir);
		if (d > feature_tol)
		{
			for (int f = 0; f < count; ++f)
				pts[f] += rot[i] * h[i];
		}
		else if (d < -feature_tol)
		{
			for (int f = 0; f < count; ++f)
				pts[f] -= rot[i] * h[i];
		}
		else if (count == 1)
		{
			// Vert → Edge
			pts[1] = pts[0];
			pts[0] += rot[i] * h[i];
			pts[1] -= rot[i] * h[i];
			count = 2;
		}
		else if (count == 2)
		{
			// Edge → Quad
			pts[3] = pts[0];
			pts[2] = pts[1];
			pts[0] += rot[i] * h[i];
			pts[1] += rot[i] * h[i];
			pts[2] -= rot[i] * h[i];
			pts[3] -= rot[i] * h[i];

			// Fix winding so face normal matches 'dir'
			if (dot(dir, cross(pts[1] - pts[0], pts[2] - pts[0])) < 0)
			{
				float3 tmp = pts[1];
				pts[1] = pts[3];
				pts[3] = tmp;
			}
			count = 4;
		}
	}
	return count;
}
odr bool BoxHasSupportFace(float3x3 rot, float3 dir)
{
	float len_sq = dot(dir, dir);
	if (len_sq < Eps * Eps)
		return false;

	dir *= rsqrt(len_sq);
	float3 local_dir = float3(dot(rot[0], dir), dot(rot[1], dir), dot(rot[2], dir));
	return max(max(abs(local_dir.x), abs(local_dir.y)), abs(local_dir.z)) > ContactParallelFaceTol;
}
odr int BoxSupportFeatureContact(float3 pos, float3x3 rot_a, float3x3 rot_b, float3 h, float3 dir, arrayout_(float3, pts, 4))
{
	// Resting face contacts need a little angular slack so tiny rotations do not collapse the manifold to an edge or a vertex.
	// Gate it on a matching face from the other box so arbitrary corner contacts keep the strict support feature.
	float feature_tol = BoxHasSupportFace(rot_a, dir) && BoxHasSupportFace(rot_b, -dir) ? ContactFaceFeatureTol : ContactStrictFeatureTol;
	return BoxSupportFeature(pos, rot_a, h, dir, feature_tol, pts);
}

// Determine the support feature of a line segment (possibly with thickness) in a given direction.
// Returns 1 (vert) or 2 (edge). 'line_dir' should be unit length, 'axis' may be unnormalised.
// Mirrors the CPU SupportFeature(ShapeLine) in support.h.
odr int LineSupportFeature(float3 line_pos, float3 line_dir, float hlength, float line_r, float3 axis, arrayout_(float3, pts, 4))
{
	// Relaxed tolerance for the "axis perpendicular to line" case: the edge feature
	// includes both endpoints, so we want to fall through to it whenever the dot
	// product is small. Matches CPU SupportFeature(ShapeLine) and SupportFeature_Line in gjk.hlsli.
	float threshold = 1e-3f;
	float d = dot(axis, line_dir);

	// Hemispherical thickness offset: add line_r * axis_hat (axis normalised).
	// A thick ShapeLine is a sphere-swept segment (a capsule), so its support point is the segment support shifted by the radius along the axis.
	float3 thick_off = float3(0, 0, 0);
	if (line_r > 0)
	{
		float len_sq = dot(axis, axis);
		if (len_sq > 1e-12f)
			thick_off = line_r * axis * rsqrt(len_sq);
	}

	if (d > threshold)
	{
		pts[0] = line_pos + hlength * line_dir + thick_off;
		return 1;
	}
	if (d < -threshold)
	{
		pts[0] = line_pos - hlength * line_dir + thick_off;
		return 1;
	}

	// Axis perpendicular to line direction — both endpoints form the edge feature
	pts[0] = line_pos - hlength * line_dir + thick_off;
	pts[1] = line_pos + hlength * line_dir + thick_off;
	return 2;
}

// ---- Sphere vs Sphere ----
// Direct distance test between two sphere centres.
odr bool SphereVsSphere(
	in_(GpuShape) sa, float4x4 a2w_,
	in_(GpuShape) sb, float4x4 b2w_,
	out_(GpuContact) out_contact)
{
	ContactClear(out_contact);
	float4x4 a2w = mul(sa.s2rb, a2w_);
	float4x4 b2w = mul(sb.s2rb, b2w_);

	float3 ca = a2w[3].xyz;
	float3 cb = b2w[3].xyz;
	float ra = sa.data.x;
	float rb = sb.data.x;
	float3 diff = cb - ca;
	float dist_sq = dot(diff, diff);
	float radii_sum = ra + rb;

	if (dist_sq >= radii_sum * radii_sum || dist_sq < 1e-12f)
		return false;

	float dist = sqrt(dist_sq);
	float3 normal = diff / dist;
	float depth = radii_sum - dist;
	float3 pt = ca + normal * (ra - depth * 0.5f);
	ContactSetPoint(out_contact, float4(normal, 0), float4(pt, 1), depth);
	return true;
}

// ---- Box vs Sphere ----
// Find the closest point on the OBB to the sphere centre.
// If the distance is less than the sphere radius, there's a collision.
odr bool BoxVsSphere(
	in_(GpuShape) box, float4x4 box_w_,
	in_(GpuShape) sphere, float4x4 sphere_w_,
	out_(GpuContact) out_contact)
{
	ContactClear(out_contact);
	float4x4 box_w = mul(box.s2rb, box_w_);
	float4x4 sphere_w = mul(sphere.s2rb, sphere_w_);

	float4 sphere_centre = sphere_w[3];
	float radius = sphere.data.x;
	float4 half_ext = box.data;
	float4 box_centre = box_w[3];

	// Transform sphere centre into box's local frame
	float4 local = float4(
		dot(sphere_centre - box_centre, box_w[0]),
		dot(sphere_centre - box_centre, box_w[1]),
		dot(sphere_centre - box_centre, box_w[2]),
		0);

	// Clamp to box extents to find closest point on box surface
	float4 clamped = clamp(local, -half_ext, half_ext);

	// Distance from sphere centre to closest point on box
	float4 delta = local - clamped;
	float dist_sq = dot(delta, delta);

	if (dist_sq >= radius * radius)
		return false;

	// Sphere centre is outside the box (normal case)
	if (dist_sq > 1e-12f)
	{
		float dist = sqrt(dist_sq);
		float4 local_normal = delta / dist;

		// Transform normal back to world space
		float4 world_normal = local_normal.x * box_w[0]
		                    + local_normal.y * box_w[1]
		                    + local_normal.z * box_w[2];

		// Axis from box toward sphere.
		float4 axis = world_normal;
		float depth = radius - dist;

		// Contact point: midpoint between box surface and sphere surface
		float4 closest_world = box_centre
			+ clamped.x * box_w[0]
			+ clamped.y * box_w[1]
			+ clamped.z * box_w[2];
		ContactSetPoint(out_contact, axis, closest_world - (0.5f * depth) * axis, depth);
		return true;
	}

	// Sphere centre is inside the box — find the shortest axis to push out
	float4 face_dist = half_ext - abs(local);
	int min_axis = 0;
	if (face_dist.y < face_dist.x) min_axis = 1;
	if (face_dist.z < face_dist[min_axis]) min_axis = 2;

	float4 local_normal = float4(0, 0, 0, 0);
	local_normal[min_axis] = local[min_axis] > 0 ? 1.0f : -1.0f;

	float4 world_normal = local_normal.x * box_w[0]
	                    + local_normal.y * box_w[1]
	                    + local_normal.z * box_w[2];

	// Axis from box toward sphere.
	float4 axis = world_normal;
	float depth = radius + face_dist[min_axis];

	// Contact point: midpoint between box face and sphere surface
	float4 face_pt = local;
	face_pt[min_axis] = local_normal[min_axis] * half_ext[min_axis];
	float4 face_world = box_centre
		+ face_pt.x * box_w[0]
		+ face_pt.y * box_w[1]
		+ face_pt.z * box_w[2];
	ContactSetPoint(out_contact, axis, face_world - (0.5f * depth) * axis, depth);
	return true;
}

// ---- Line vs Sphere ----
// Find the closest point on the line segment to the sphere centre.
// The line has hemispherical end-caps of thickness 'data.y'.
odr bool LineVsSphere(
	in_(GpuShape) seg, float4x4 seg_w_,
	in_(GpuShape) sphere, float4x4 sphere_w_,
	out_(GpuContact) out_contact)
{
	ContactClear(out_contact);
	float4x4 seg_w = mul(seg.s2rb, seg_w_);
	float4x4 sphere_w = mul(sphere.s2rb, sphere_w_);

	float4 sphere_centre = sphere_w[3];
	float sphere_r = sphere.data.x;
	float hlength = seg.data.x;
	float thickness = seg.data.y;
	float4 seg_centre = seg_w[3];
	float4 seg_dir = seg_w[2]; // Z axis is the line direction

	// Project sphere centre onto line axis
	float4 to_sphere = sphere_centre - seg_centre;
	float t = dot(to_sphere, seg_dir);
	t = clamp(t, -hlength, hlength);

	// Closest point on line segment
	float4 closest = seg_centre + t * seg_dir;
	float4 diff = sphere_centre - closest;
	float dist_sq = dot(diff, diff);
	float combined_r = sphere_r + thickness;

	if (dist_sq >= combined_r * combined_r || dist_sq < 1e-12f)
		return false;

	float dist = sqrt(dist_sq);
	// Normal points from line toward sphere.
	float4 normal = diff / dist;
	float depth = combined_r - dist;
	// Contact point is the midpoint between the sphere surface and the line surface.
	//   line_surface   = closest + thickness * normal       (line surface toward sphere)
	//   sphere_surface = sphere_centre - sphere_r * normal  (sphere surface toward line)
	//   midpoint       = 0.5 * (closest + sphere_centre + (thickness - sphere_r) * normal)
	float4 mid = 0.5f * (closest + sphere_centre + (thickness - sphere_r) * normal);
	ContactSetPoint(out_contact, normal, float4(mid.xyz, 1), depth);
	return true;
}

// ---- Line vs Line ----
// SAT-style contact between two capsules (line segments with optional cylindrical thickness).
//
// Algorithm (mirrors CPU col_line_vs_line.h + support.h FindContactManifold):
//   1. Run segment-to-segment closest-point to find the candidate contact axis.
//   2. Determine the contact axis with three fallback levels:
//        a. closest points distinct  → axis = (pb - pa) / dist          (already A→B)
//        b. lines intersect (cross of directions valid) → axis = normalised cross
//        c. parallel coincident      → arbitrary perpendicular to line direction
//   3. Reject if the closest distance exceeds the combined thickness envelope.
//   4. Build support features for both lines via LineSupportFeature (perpendicular axis
//      yields a 2-point edge feature, allowing the manifold builder to emit a parallel
//      overlap segment instead of collapsing to a single midpoint).
//   5. Hand the feature pair to FindContactManifold.
odr bool LineVsLine(
	in_(GpuShape) la, float4x4 la_w_,
	in_(GpuShape) lb, float4x4 lb_w_,
	out_(GpuContact) out_contact)
{
	ContactClear(out_contact);
	float4x4 la_w = mul(la.s2rb, la_w_);
	float4x4 lb_w = mul(lb.s2rb, lb_w_);

	float4 ca = la_w[3], cb = lb_w[3];
	float4 da = la_w[2], db = lb_w[2];
	float ha = la.data.x, hb = lb.data.x;
	float ta = la.data.y, tb = lb.data.y;

	// Match CPU semantics (col_line_vs_line.h:54-57): zero-thickness lines register near-contact.
	const float tol = 1e-4f;
	float effective_r = max(ta + tb, tol);

	float2 t = ClosestPoint_SegmentToSegment(ca, da, ha, cb, db, hb);
	float4 pa = ca + t.x * da;
	float4 pb = cb + t.y * db;
	float3 diff = (pb - pa).xyz;
	float dist_sq = dot(diff, diff);

	if (dist_sq >= effective_r * effective_r)
		return false;

	float dist = sqrt(dist_sq);
	float depth = effective_r - dist;

	// Determine the contact axis (oriented A→B).
	float3 axis;
	if (dist_sq > 1e-12f)
	{
		axis = diff / dist;
	}
	else
	{
		// Lines intersect — use the cross of the two line directions.
		float3 cr = cross(da.xyz, db.xyz);
		float cr_sq = dot(cr, cr);
		if (cr_sq > 1e-12f)
		{
			axis = cr * rsqrt(cr_sq);

			// Tie-break orientation only when centres are clearly separated along this
			// axis. When they are not, the cross-product sign is itself the canonical
			// answer and centre-based flipping just adds noise.
			float orient = dot(axis, (cb - ca).xyz);
			if (abs(orient) > 1e-4f && orient < 0)
				axis = -axis;
		}
		else
		{
			// Parallel and coincident — pick any perpendicular to the line direction.
			float3 alt = abs(da.x) < 0.9f ? float3(1, 0, 0) : float3(0, 1, 0);
			axis = normalize(cross(da.xyz, alt));
		}
	}

	// Build support features (axis convention: +axis for A's exterior, -axis for B's exterior).
	// LineSupportFeature returns 2 points (the full edge) when the axis is perpendicular to the line,
	// which lets FindContactManifold's edge-edge path emit a parallel-overlap manifold.
	float3 ptsA[4], ptsB[4];
	int countA = LineSupportFeature(ca.xyz, da.xyz, ha, ta, +axis, ptsA);
	int countB = LineSupportFeature(cb.xyz, db.xyz, hb, tb, -axis, ptsB);

	GpuFeature featA, featB;
	FeatureClear(featA);
	FeatureClear(featB);
	featA.count = countA;
	featB.count = countB;
	for (int i = 0; i != countA; ++i) featA.points[i] = float4(ptsA[i], 1);
	for (int j = 0; j != countB; ++j) featB.points[j] = float4(ptsB[j], 1);
	FindContactManifold(featA, featB, float4(axis, 0), depth, out_contact);
	return true;
}

// ---- Triangle Vs Box ----
// SAT contact between a triangle and an OBB, mirrors the CPU col_triangle_vs_box.h algorithm.
//
// Tests 13 candidate separating axes:
//   - 1 triangle face normal
//   - 3 box face normals
//   - 9 triangle-edge x box-edge axes
odr bool TriangleVsBox(
	in_(GpuShape) tri, float4x4 tri_w_,
	in_(GpuShape) box, float4x4 box_w_,
	in_(StructuredBuffer<float4>) verts,
	out_(GpuContact) out_contact)
{
	ContactClear(out_contact);
	float4x4 tri_w = mul(tri.s2rb, tri_w_);
	float4x4 box_w = mul(box.s2rb, box_w_);

	float4 w0, w1, w2;
	GetTriangleVerts(tri, tri_w, verts, w0, w1, w2);

	float3 hb = box.data.xyz;
	float3 box_pos = box_w[3].xyz;
	float3x3 rot_b = (float3x3)box_w;

	float3 d0 = w0.xyz - box_pos;
	float3 d1 = w1.xyz - box_pos;
	float3 d2 = w2.xyz - box_pos;
	float3 v0 = float3(dot(d0, rot_b[0]), dot(d0, rot_b[1]), dot(d0, rot_b[2]));
	float3 v1 = float3(dot(d1, rot_b[0]), dot(d1, rot_b[1]), dot(d1, rot_b[2]));
	float3 v2 = float3(dot(d2, rot_b[0]), dot(d2, rot_b[1]), dot(d2, rot_b[2]));

	float3 tri_edges[3] = { v1 - v0, v2 - v1, v0 - v2 };
	float best_depth = 1e30f;
	float3 best_axis = float3(1, 0, 0);

	#define TEST_AXIS(axis_expr) { \
		float3 ax = (axis_expr); \
		float ax_len_sq = dot(ax, ax); \
		if (ax_len_sq >= 1e-16f) { \
			ax *= rsqrt(ax_len_sq); \
			float p0 = dot(ax, v0); \
			float p1 = dot(ax, v1); \
			float p2 = dot(ax, v2); \
			float tri_min = min(min(p0, p1), p2); \
			float tri_max = max(max(p0, p1), p2); \
			float radius = dot(abs(ax), hb); \
			float depth = min(tri_max + radius, radius - tri_min); \
			if (depth < 0) return false; \
			if (depth < best_depth) { \
				best_depth = depth; \
				best_axis = (tri_min + tri_max <= 0.0f) ? ax : -ax; \
			} \
		} \
	}

	TEST_AXIS(cross(tri_edges[0], tri_edges[1]))

	for (int i = 0; i != 3; ++i)
	{
		float3 box_axis = float3(i == 0 ? 1.0f : 0.0f, i == 1 ? 1.0f : 0.0f, i == 2 ? 1.0f : 0.0f);
		TEST_AXIS(box_axis)
	}

	for (int i = 0; i != 3; ++i)
	{
		for (int j = 0; j != 3; ++j)
		{
			float3 box_axis = float3(j == 0 ? 1.0f : 0.0f, j == 1 ? 1.0f : 0.0f, j == 2 ? 1.0f : 0.0f);
			TEST_AXIS(cross(tri_edges[i], box_axis))
		}
	}

	#undef TEST_AXIS

	if (best_depth <= 0)
		return false;

	float3 axis_w = best_axis.x * rot_b[0] + best_axis.y * rot_b[1] + best_axis.z * rot_b[2];
	float4 axis = NormaliseSafe(float4(axis_w, 0), float4(1, 0, 0, 0));
	FindContactManifold(tri, tri_w, box, box_w, axis, best_depth, verts, out_contact);
	return true;
}

// ---- Triangle vs Line ----
// SAT-based contact, mirrors the CPU col_triangle_vs_line.h algorithm.
//
// Tests 4 candidate separating axes:
//   - 1 triangle face normal             (face-vs-anything contact)
//   - 3 triangle edges × line direction  (edge-vs-edge contact; degenerate axes are skipped)
//
// For each axis, projects the triangle's 3 vertices and the line interval
// (centre ± half-length·dir, expanded by the line radius) onto the axis. Any axis with
// negative overlap is a separating axis. Otherwise the axis with the smallest overlap is
// the MTV. The axis is oriented immediately at the test step using the projected interval
// centres — global centroid orientation does NOT match the per-axis SAT result.
//
// Strict positive depth required for contact (matches CPU ContactPenetration semantics).
odr bool TriangleVsLine(
	in_(GpuShape) tri, float4x4 tri_w_,
	in_(GpuShape) seg, float4x4 seg_w_,
	in_(StructuredBuffer<float4>) verts,
	out_(GpuContact) out_contact)
{
	ContactClear(out_contact);
	float4x4 tri_w = mul(tri.s2rb, tri_w_);
	float4x4 seg_w = mul(seg.s2rb, seg_w_);

	float4 v0, v1, v2;
	GetTriangleVerts(tri, tri_w, verts, v0, v1, v2);

	float3 seg_centre = seg_w[3].xyz;
	float3 seg_dir = seg_w[2].xyz; // unit (column of orthonormal transform)
	float hlength = seg.data.x;
	float line_radius = seg.data.y;
	float3 seg_half = hlength * seg_dir;

	float best_depth = 1e30f;
	float3 best_axis = float3(0, 0, 0);

	// Project the triangle and the (thickness-expanded) line interval onto a normalised
	// axis. Update best_depth/best_axis with the minimum overlap and orient the chosen
	// axis from the triangle's projected interval toward the line's projected interval.
	// Returns false (via the caller's return) if the axis fully separates the shapes.
	#define TEST_AXIS(axis_expr) { \
		float3 ax = (axis_expr); \
		float ax_len_sq = dot(ax, ax); \
		if (ax_len_sq >= 1e-16f) { \
			ax *= rsqrt(ax_len_sq); \
			float d0 = dot(ax, v0.xyz); \
			float d1 = dot(ax, v1.xyz); \
			float d2 = dot(ax, v2.xyz); \
			float t_min = min(min(d0, d1), d2); \
			float t_max = max(max(d0, d1), d2); \
			float lm = dot(ax, seg_centre); \
			float lr = abs(dot(ax, seg_half)) + line_radius; \
			float l_min = lm - lr; \
			float l_max = lm + lr; \
			float overlap = min(t_max - l_min, l_max - t_min); \
			if (overlap < 0) return false; \
			if (overlap < best_depth) { \
				best_depth = overlap; \
				best_axis = (t_min + t_max <= l_min + l_max) ? ax : -ax; \
			} \
		} \
	}

	// Triangle face normal
	TEST_AXIS(cross((v1 - v0).xyz, (v2 - v1).xyz))

	// Triangle edges × line direction
	TEST_AXIS(cross((v1 - v0).xyz, seg_dir))
	TEST_AXIS(cross((v2 - v1).xyz, seg_dir))
	TEST_AXIS(cross((v0 - v2).xyz, seg_dir))

	#undef TEST_AXIS

	// Strict positive depth — touching/coplanar zero-overlap is not a contact.
	if (best_depth <= 0)
		return false;

	// Build the manifold via the templated helper. It transforms the world axis into each
	// shape's local space, calls SupportFeature (Triangle and Line), brings the resulting
	// features back to world space, and runs the manifold reducer.
	FindContactManifold(tri, tri_w, seg, seg_w, float4(best_axis, 0), best_depth, verts, out_contact);
	return true;
}

// ---- Triangle vs Triangle (SAT) ----
// Tests 11 separating axes: 2 face normals + 9 edge cross products.
// Both shapes are polyhedral so EPA would also work, but SAT is faster
// and gives exact results with fixed cost (no iteration).
odr bool TriangleVsTriangle(
	in_(GpuShape) ta, float4x4 ta_w_,
	in_(GpuShape) tb, float4x4 tb_w_,
	in_(StructuredBuffer<float4>) verts,
	out_(GpuContact) out_contact)
{
	ContactClear(out_contact);
	float4x4 ta_w = mul(ta.s2rb, ta_w_);
	float4x4 tb_w = mul(tb.s2rb, tb_w_);

	float4 a0, a1, a2, b0, b1, b2;
	GetTriangleVerts(ta, ta_w, verts, a0, a1, a2);
	GetTriangleVerts(tb, tb_w, verts, b0, b1, b2);

	float4 a_edges[3] = { a1 - a0, a2 - a1, a0 - a2 };
	float4 b_edges[3] = { b1 - b0, b2 - b1, b0 - b2 };
	float4 a_verts[3] = { a0, a1, a2 };
	float4 b_verts[3] = { b0, b1, b2 };

	float best_depth = 1e30f;
	float3 best_axis = float3(0, 0, 0);

	// Helper: test a separating axis
	// Projects both triangles onto the axis and checks for overlap.
	// Returns false if separated, true if overlapping (updating best_depth/best_axis).
	#define TEST_AXIS(axis_expr) { \
		float3 ax = (axis_expr); \
		float ax_len = length(ax); \
		if (ax_len < 1e-8f) {} else { \
			ax /= ax_len; \
			float a_min = 1e30f, a_max = -1e30f, b_min = 1e30f, b_max = -1e30f; \
			for (int _i = 0; _i < 3; ++_i) { \
				float da = dot(a_verts[_i].xyz, ax); a_min = min(a_min, da); a_max = max(a_max, da); \
				float db = dot(b_verts[_i].xyz, ax); b_min = min(b_min, db); b_max = max(b_max, db); \
			} \
			float overlap = min(a_max - b_min, b_max - a_min); \
			if (overlap < 0) return false; \
			if (overlap < best_depth) { best_depth = overlap; best_axis = (a_max + a_min < b_max + b_min) ? ax : -ax; } \
		} }

	// Face normals
	TEST_AXIS(cross(a_edges[0].xyz, a_edges[1].xyz))
	TEST_AXIS(cross(b_edges[0].xyz, b_edges[1].xyz))

	// Edge cross products (9 axes)
	for (int i = 0; i < 3; ++i)
		for (int j = 0; j < 3; ++j)
			TEST_AXIS(cross(a_edges[i].xyz, b_edges[j].xyz))

	#undef TEST_AXIS

	// Ensure axis points sa→sb (from triangle A toward triangle B)
	float4 centre_a = (a0 + a1 + a2) / 3.0f;
	float4 centre_b = (b0 + b1 + b2) / 3.0f;
	if (dot(best_axis, (centre_b - centre_a).xyz) < 0)
		best_axis = -best_axis;

	FindContactManifold(ta, ta_w, tb, tb_w, float4(best_axis, 0), best_depth, verts, out_contact);
	return true;
}

// ---- Box vs Box (SAT) ----
// The Minkowski difference of two boxes is a larger box, and EPA struggles
// to resolve the face normal precisely. SAT gives the exact separating axis.
odr bool BoxVsBox(
	in_(GpuShape) sa, float4x4 a2w_,
	in_(GpuShape) sb, float4x4 b2w_,
	out_(GpuContact) out_contact)
{
	ContactClear(out_contact);
	float4x4 a2w = mul(sa.s2rb, a2w_);
	float4x4 b2w = mul(sb.s2rb, b2w_);

	int i;
	
	float3 ha = sa.data.xyz;
	float3 hb = sb.data.xyz;
	float3x3 rot_a = (float3x3) a2w;
	float3x3 rot_b = (float3x3) b2w;
	float3 pos_a = a2w[3].xyz;
	float3 pos_b = b2w[3].xyz;
	float3 d = pos_b - pos_a;

	// Rotation of B relative to A
	float3x3 R;
	float3x3 absR;
	for (i = 0; i < 3; ++i)
	{
		for (int j = 0; j < 3; ++j)
		{
			R[i][j] = dot(rot_a[i], rot_b[j]);
			absR[i][j] = abs(R[i][j]) + 1e-6f;
		}
	}

	// Translation in A's frame
	float3 t = float3(dot(d, rot_a[0]), dot(d, rot_a[1]), dot(d, rot_a[2]));
	float best_depth = 1e30f;
	float3 best_axis = float3(0, 0, 0);

	// Face axes of A
	for (i = 0; i < 3; ++i)
	{
		float ra_proj = ha[i];
		float rb_proj = hb[0] * absR[i][0] + hb[1] * absR[i][1] + hb[2] * absR[i][2];
		float sep = abs(t[i]) - (ra_proj + rb_proj);
		if (sep > 0)
			return false;
		if (-sep < best_depth)
		{
			best_depth = -sep;
			float3 axis = float3(0, 0, 0);
			axis[i] = t[i] > 0 ? 1.0f : -1.0f;
			best_axis = mul(axis, rot_a);
		}
	}

	// Face axes of B
	for (i = 0; i < 3; ++i)
	{
		float ra_proj = ha[0] * absR[0][i] + ha[1] * absR[1][i] + ha[2] * absR[2][i];
		float rb_proj = hb[i];
		float sep_val = dot(float3(R[0][i], R[1][i], R[2][i]), t);
		float sep = abs(sep_val) - (ra_proj + rb_proj);
		if (sep > 0)
			return false;
		if (-sep < best_depth)
		{
			best_depth = -sep;
			float3 axis = float3(0, 0, 0);
			axis[i] = sep_val > 0 ? -1.0f : 1.0f;
			best_axis = mul(axis, rot_b);
		}
	}

	// Edge-edge cross product axes (9 axes: each edge of A × each edge of B).
	// Required for correct SAT — face axes alone miss edge-edge separating planes.
	for (i = 0; i < 3; ++i)
	{
		for (int j = 0; j < 3; ++j)
		{
			float3 cross_axis = cross(rot_a[i], rot_b[j]);
			float len_sq = dot(cross_axis, cross_axis);

			// Skip near-parallel edges (degenerate cross product)
			if (len_sq < 1e-6f)
				continue;

			float inv_len = rsqrt(len_sq);
			cross_axis *= inv_len;

			// Project half-extents onto the cross axis
			float ra_proj = 0;
			float rb_proj = 0;
			for (int k = 0; k < 3; ++k)
			{
				ra_proj += ha[k] * abs(dot(rot_a[k], cross_axis));
				rb_proj += hb[k] * abs(dot(rot_b[k], cross_axis));
			}

			float sp = abs(dot(d, cross_axis));
			float sep = sp - (ra_proj + rb_proj);
			if (sep > 0)
				return false;

			// Prefer face axes over edge axes when depths are similar,
			// to avoid noisy edge contacts on nearly-flat surfaces.
			if (-sep + 1e-4f < best_depth)
			{
				best_depth = -sep;
				best_axis = dot(d, cross_axis) > 0 ? cross_axis : -cross_axis;
			}
		}
	}

	// Ensure axis points sa→sb (from box A toward box B)
	if (dot(best_axis, d) < 0)
		best_axis = -best_axis;

	float4 axis = float4(normalize(best_axis), 0);

	// Compute support features for both boxes and derive the contact manifold.
	float3 ptsA[4], ptsB[4];
	int countA = BoxSupportFeatureContact(pos_a, rot_a, rot_b, ha, +axis.xyz, ptsA);
	int countB = BoxSupportFeatureContact(pos_b, rot_b, rot_a, hb, -axis.xyz, ptsB);

	GpuFeature featA, featB;
	FeatureClear(featA);
	FeatureClear(featB);
	featA.count = countA;
	featB.count = countB;
	for (int j = 0; j != countA; ++j) featA.points[j] = float4(ptsA[j], 1);
	for (int k = 0; k != countB; ++k) featB.points[k] = float4(ptsB[k], 1);
	FindContactManifold(featA, featB, axis, best_depth, out_contact);
	return true;
}

// ---- Line vs Box ----
// SAT between a capsule (line segment with cylindrical thickness + spherical end caps) and an OBB.
// Mirrors the CPU LineVsBox() algorithm in col_line_vs_box.h.
//
// For each candidate separating axis 'n' (unit, in box space):
//   box projection radius:      rb = |n.x|*hb.x + |n.y|*hb.y + |n.z|*hb.z
//   segment projection radius:  rs = |n . line_axis| * hlength
//   signed centre separation:   d  = n . mid     (box centre is at origin)
//   penetration depth:          rb + rs + line_radius - |d|
// If any axis gives depth <= 0 the shapes are separated. Otherwise the axis with the smallest
// depth is the MTV.
//
// Candidate axes (7 total):
//   - 3 box face normals           (face contacts)
//   - 3 line_axis x box_axis       (edge-edge contacts; skipped if parallel)
//   - 1 closest-corner axis        (corner contacts; the other 6 can't produce this direction)
odr bool LineVsBox(
	in_(GpuShape) seg, float4x4 seg_w_,
	in_(GpuShape) box, float4x4 box_w_,
	out_(GpuContact) out_contact)
{
	ContactClear(out_contact);
	float4x4 seg_w = mul(seg.s2rb, seg_w_);
	float4x4 box_w = mul(box.s2rb, box_w_);

	float hlength = seg.data.x;
	float line_r = seg.data.y;
	float3 hb = box.data.xyz;

	float3 line_pos_w = seg_w[3].xyz;
	float3 line_dir_w = seg_w[2].xyz;
	float3 box_pos_w = box_w[3].xyz;
	float3x3 rot_b = (float3x3) box_w;

	// Work in box space: box is an AABB centred at the origin, line centre at 'mid' with unit direction 'line_axis'.
	float3 d_w = line_pos_w - box_pos_w;
	float3 mid = float3(dot(d_w, rot_b[0]), dot(d_w, rot_b[1]), dot(d_w, rot_b[2]));
	float3 line_axis = float3(dot(line_dir_w, rot_b[0]), dot(line_dir_w, rot_b[1]), dot(line_dir_w, rot_b[2]));

	float best_depth = 1e30f;
	float3 best_axis = float3(1, 0, 0); // unit, in box space

	// Test one unit axis 'n' (in box space) and track the minimum penetration depth.
	#define TEST_AXIS(n) { \
		float3 _n = (n); \
		float _rb = abs(_n.x) * hb.x + abs(_n.y) * hb.y + abs(_n.z) * hb.z; \
		float _rs = abs(dot(_n, line_axis)) * hlength; \
		float _d  = dot(_n, mid); \
		float _depth = _rb + _rs + line_r - abs(_d); \
		if (_depth < best_depth) { best_depth = _depth; best_axis = _n; } \
	}

	// 3 box face normals
	TEST_AXIS(float3(1, 0, 0));
	TEST_AXIS(float3(0, 1, 0));
	TEST_AXIS(float3(0, 0, 1));

	// 3 cross products of line axis with box axes (edge-edge)
	for (int i = 0; i < 3; ++i)
	{
		float3 e = float3(i == 0 ? 1.0f : 0.0f, i == 1 ? 1.0f : 0.0f, i == 2 ? 1.0f : 0.0f);
		float3 n = cross(line_axis, e);
		float len_sq = dot(n, n);

		// Skip if the line is parallel to this box axis — the face axis already covers this case
		if (len_sq <= 1e-12f) continue;
		TEST_AXIS(n * rsqrt(len_sq));
	}

	// Test an axis from the closest box corner to the line.
	// Identifying the corner without scanning all 8: take the closest point on the segment to the box centre,
	// then pick the corner in that octant. Then form the axis between that corner and the closest segment
	// point to the corner. The extra Clamp on box_pt handles the case where a line end sits near a corner.
	{
		float t0 = clamp(-dot(mid, line_axis), -hlength, hlength);
		float3 seg_pt = mid + t0 * line_axis;
		float3 box_pt = float3(
			seg_pt.x >= 0 ? hb.x : -hb.x,
			seg_pt.y >= 0 ? hb.y : -hb.y,
			seg_pt.z >= 0 ? hb.z : -hb.z);
		float t1 = clamp(dot(box_pt - mid, line_axis), -hlength, hlength);
		seg_pt = mid + t1 * line_axis;
		box_pt = clamp(seg_pt, -hb, hb);
		float3 sep = seg_pt - box_pt;
		float len_sq = dot(sep, sep);
		if (len_sq > 1e-12f)
			TEST_AXIS(sep * rsqrt(len_sq));
	}
	#undef TEST_AXIS

	// Negative depth means a separating axis was found
	if (best_depth <= 0)
		return false;

	// Convert axis to world space and orient it to point box -> line (sign from centre separation)
	float3 axis_w = best_axis.x * rot_b[0] + best_axis.y * rot_b[1] + best_axis.z * rot_b[2];
	float sign_m = dot(mid, best_axis) >= 0 ? 1.0f : -1.0f;
	float3 best_axis_b2a_w = axis_w * sign_m;

	// Contact axis convention: from shape A (line) toward shape B (box) — flip the box-to-line axis.
	float3 contact_axis = -best_axis_b2a_w;
	float4 axis = float4(contact_axis, 0);

	// Derive the contact manifold from support features (same pipeline as the CPU).
	// For each shape, pass the axis pointing *into* that shape's exterior.
	float3 ptsA[4], ptsB[4];
	int countA = LineSupportFeature(line_pos_w, line_dir_w, hlength, line_r, +contact_axis, ptsA);
	int countB = BoxSupportFeature(box_pos_w, rot_b, hb, -contact_axis, ContactStrictFeatureTol, ptsB);

	GpuFeature featA, featB;
	FeatureClear(featA);
	FeatureClear(featB);
	featA.count = countA;
	featB.count = countB;
	for (int i = 0; i != countA; ++i) featA.points[i] = float4(ptsA[i], 1);
	for (int j = 0; j != countB; ++j) featB.points[j] = float4(ptsB[j], 1);
	FindContactManifold(featA, featB, axis, best_depth, out_contact);
	return true;
}

// ---- Polytope vs Polytope ----
odr float4 PolytopeFaceNormal(in_(GpuShape) shape, float4x4 s2w, uint face_index, in_(StructuredBuffer<GpuPolytopeFace>) faces)
{
	GpuPolytopeFace face = faces[shape.face_offset + face_index];
	return NormaliseSafe(mul(face.normal, s2w), float4(1, 0, 0, 0));
}

// Return the vertex index of the triangle 'face' that is not an end of its edge 'v0'-'v1'
odr int PolytopeFaceVertNotOnEdge(in_(GpuPolytopeFace) face, int v0, int v1)
{
	// Exactly one of the three corners is off the edge
	if (face.index0 != v0 && face.index0 != v1)
		return face.index0;
	if (face.index1 != v0 && face.index1 != v1)
		return face.index1;

	return face.index2;
}

// Map 'dir' through the transpose of the rotation part of 's2w'. For a rigid 's2w' this maps a direction from the space of 's2w' into shape space.
odr float3 PolytopeTransposeRotate(float4x4 s2w, float3 dir)
{
	// Row 'k' of 's2w' is the image of shape axis 'k', so dotting with each row gives the shape-space components
	return float3(dot(s2w[0].xyz, dir), dot(s2w[1].xyz, dir), dot(s2w[2].xyz, dir));
}

// Project the vertices of 'shape', transformed by 's2w', onto 'axis' (expressed in the space of 's2w').
odr void PolytopeProject(in_(GpuShape) shape, float4x4 s2w, float4 axis, in_(StructuredBuffer<float4>) verts, out_(float) min_dist, out_(float) max_dist)
{
	// dot(axis, v*M + t) == dot(v, transpose(M)*axis) + dot(axis, t) for any linear M, so map the axis once instead of transforming every vertex.
	// This identity holds for any 's2w', not only rigid ones.
	float3 axis_s = PolytopeTransposeRotate(s2w, axis.xyz) * shape.vertex_scale;
	float ofs = dot(axis.xyz, s2w[3].xyz);

	// The scaled axis already measures physical distances, so each projection reads the original vertex without expanding it.
	float lo = +1e30f;
	float hi = -1e30f;
	for (int i = 0; i != shape.vert_count; ++i)
	{
		// Each vertex costs only a dot product
		float dist = dot(verts[shape.vert_offset + i].xyz, axis_s);
		lo = min(lo, dist);
		hi = max(hi, dist);
	}
	min_dist = lo + ofs;
	max_dist = hi + ofs;
}

// The best candidate separating axis found by a polytope-vs-polytope SAT over some subset of the candidate axes.
// 'order' is the axis's position in the full test sequence: A's face axes, then B's face axes, then the edge-pair axes with A's edge in the outer loop.
// Merging the results of several subsets by the least (depth, order) therefore selects the same axis as testing every candidate in sequence.
struct PolytopeSat
{
	float4 axis;    // Unit axis pointing from A toward B, in projection space
	float depth;    // Overlap of the shapes along 'axis'
	uint order;     // Test-sequence position of 'axis', or 0xFFFFFFFF if no axis has been kept
	bool separated; // True if any tested axis separates the shapes
};

// Prepare the transforms and the empty result for a polytope SAT.
// 'a2w' and 'b2w' include each shape's offset and are the transforms for contact generation. 'a2p' and 'b2p' are the same transforms
// recentred on the midpoint of the shapes ("projection space"), which reduces cancellation when projecting onto the candidate axes.
odr void PolytopeSatBegin(
	in_(GpuShape) shape_a, float4x4 a2w_,
	in_(GpuShape) shape_b, float4x4 b2w_,
	out_(float4x4) a2w, out_(float4x4) b2w,
	out_(float4x4) a2p, out_(float4x4) b2p,
	out_(PolytopeSat) sat)
{
	// Recentre only the projection transforms; contact generation must use the unshifted transforms
	a2w = mul(shape_a.s2rb, a2w_);
	b2w = mul(shape_b.s2rb, b2w_);
	float4 ofs = 0.5f * float4((a2w[3] + b2w[3]).xyz, 0);
	a2p = a2w;
	b2p = b2w;
	a2p[3] -= ofs;
	b2p[3] -= ofs;

	sat.axis = float4(1, 0, 0, 0);
	sat.depth = +1e30f;
	sat.order = 0xFFFFFFFFu;
	sat.separated = false;
}

// Test one candidate axis (any length, in projection space) at test-sequence position 'order'.
// A separating axis sets 'sat.separated'. Otherwise the axis is kept only if it is strictly shallower, so the earliest of equally deep axes wins.
odr void PolytopeSatTestAxis(in_(GpuShape) shape_a, float4x4 a2p, in_(GpuShape) shape_b, float4x4 b2p, float4 axis, uint order, in_(StructuredBuffer<float4>) verts, inout_(PolytopeSat) sat)
{
	// Zero-length axes cannot separate
	float axis_len_sq = length_sq(axis.xyz);
	if (axis_len_sq < 1e-12f)
		return;

	axis = float4(axis.xyz * rsqrt(axis_len_sq), 0);

	// Measure the overlap of the shapes' projections onto the axis
	float a_min, a_max, b_min, b_max;
	PolytopeProject(shape_a, a2p, axis, verts, a_min, a_max);
	PolytopeProject(shape_b, b2p, axis, verts, b_min, b_max);
	float depth = min(a_max - b_min, b_max - a_min);
	if (depth < 0)
	{
		sat.separated = true;
		return;
	}

	// Keep the shallowest axis, oriented from A toward B
	if (depth < sat.depth)
	{
		sat.depth = depth;
		sat.axis = (a_min + a_max <= b_min + b_max) ? axis : -axis;
		sat.order = order;
	}
}
odr void BoxProject(in_(GpuShape) box, float4x4 box2w, float4 axis, out_(float) min_dist, out_(float) max_dist)
{
	float centre = dot(axis.xyz, box2w[3].xyz);
	float radius =
		box.data.x * abs(dot(axis.xyz, box2w[0].xyz)) +
		box.data.y * abs(dot(axis.xyz, box2w[1].xyz)) +
		box.data.z * abs(dot(axis.xyz, box2w[2].xyz));
	min_dist = centre - radius;
	max_dist = centre + radius;
}
odr bool PolytopeBoxTestAxis(in_(GpuShape) poly, float4x4 poly2w, in_(GpuShape) box, float4x4 box2w, float4 axis, in_(StructuredBuffer<float4>) verts, inout_(float) best_depth, inout_(float4) best_axis)
{
	float axis_len_sq = length_sq(axis.xyz);
	if (axis_len_sq < 1e-12f)
		return true;

	axis = float4(axis.xyz * rsqrt(axis_len_sq), 0);

	float poly_min, poly_max, box_min, box_max;
	PolytopeProject(poly, poly2w, axis, verts, poly_min, poly_max);
	BoxProject(box, box2w, axis, box_min, box_max);

	float depth = min(poly_max - box_min, box_max - poly_min);
	if (depth < 0)
		return false;

	if (depth < best_depth)
	{
		best_depth = depth;
		best_axis = (poly_min + poly_max <= box_min + box_max) ? axis : -axis;
	}

	return true;
}
odr void TriangleProject(float4 v0, float4 v1, float4 v2, float4 axis, out_(float) min_dist, out_(float) max_dist)
{
	float d0 = dot(axis.xyz, v0.xyz);
	float d1 = dot(axis.xyz, v1.xyz);
	float d2 = dot(axis.xyz, v2.xyz);
	min_dist = min(min(d0, d1), d2);
	max_dist = max(max(d0, d1), d2);
}
odr bool PolytopeTriangleTestAxis(in_(GpuShape) poly, float4x4 poly2w, float4 v0, float4 v1, float4 v2, float4 axis, in_(StructuredBuffer<float4>) verts, inout_(float) best_depth, inout_(float4) best_axis)
{
	float axis_len_sq = length_sq(axis.xyz);
	if (axis_len_sq < 1e-12f)
		return true;

	axis = float4(axis.xyz * rsqrt(axis_len_sq), 0);

	float poly_min, poly_max, tri_min, tri_max;
	PolytopeProject(poly, poly2w, axis, verts, poly_min, poly_max);
	TriangleProject(v0, v1, v2, axis, tri_min, tri_max);

	float depth = min(poly_max - tri_min, tri_max - poly_min);
	if (depth < 0)
		return false;

	if (depth < best_depth)
	{
		best_depth = depth;
		best_axis = (poly_min + poly_max <= tri_min + tri_max) ? axis : -axis;
	}

	return true;
}
// The normal cone of a polytope edge: the arc of directions between the normals of the edge's two adjacent faces.
// An edge-edge axis is only a candidate separating axis when it lies in the normal cones of both edges (with opposite signs).
struct PolytopeEdgeCone
{
	float3 normal0;
	float3 normal1;
	float cos_angle;
	float det; // 1 - cos_angle^2; the cone is degenerate when the adjacent faces are parallel
};
odr PolytopeEdgeCone PolytopeEdgeConeMake(float3 normal0, float3 normal1)
{
	// Precompute the terms shared by every axis tested against this cone
	PolytopeEdgeCone cone;
	cone.normal0 = normal0;
	cone.normal1 = normal1;
	cone.cos_angle = clamp(dot(normal0, normal1), -1.0f, +1.0f);
	cone.det = 1.0f - cone.cos_angle * cone.cos_angle;
	return cone;
}

// Express the unit vector 'axis' in terms of the two face normals of 'cone'. Negating the axis negates both weights exactly.
// Returns false for a degenerate cone (parallel faces), which contains no axis.
odr bool PolytopeEdgeConeWeights(in_(PolytopeEdgeCone) cone, float3 axis, out_(float) weight0, out_(float) weight1)
{
	// Solve axis = weight0 * normal0 + weight1 * normal1 for the in-plane part of the axis
	weight0 = 0;
	weight1 = 0;
	if (cone.det < 1e-10f)
		return false;

	float dot0 = dot(axis, cone.normal0);
	float dot1 = dot(axis, cone.normal1);
	weight0 = (dot0 - cone.cos_angle * dot1) / cone.det;
	weight1 = (dot1 - cone.cos_angle * dot0) / cone.det;
	return true;
}

// Test whether the unit vector 'axis' lies in 'cone' ('in_pos') and whether '-axis' does ('in_neg').
// Both normals and 'axis' must be in the same space, and 'axis' must be normalised.
odr void PolytopeEdgeConeContains(in_(PolytopeEdgeCone) cone, float3 axis, out_(bool) in_pos, out_(bool) in_neg)
{
	// One evaluation of the weights answers the test for both signs
	const float Tol = 1e-5f;
	float weight0, weight1;
	bool valid = PolytopeEdgeConeWeights(cone, axis, weight0, weight1);
	in_pos = valid && weight0 >= -Tol && weight1 >= -Tol;
	in_neg = valid && weight0 <= +Tol && weight1 <= +Tol;
}

// Return the normal cone of 'edge', with face normals expressed in the space of 's2w'
odr PolytopeEdgeCone PolytopeEdgeConeFromEdge(in_(GpuShape) shape, float4x4 s2w, in_(GpuPolytopeEdge) edge, in_(StructuredBuffer<GpuPolytopeFace>) faces)
{
	// Transform and normalise the normals of the two faces adjacent to the edge
	float4 normal0 = PolytopeFaceNormal(shape, s2w, edge.face0, faces);
	float4 normal1 = PolytopeFaceNormal(shape, s2w, edge.face1, faces);
	return PolytopeEdgeConeMake(normal0.xyz, normal1.xyz);
}

// Return true if 'axis' (any length) or '-axis' lies in the polytope edge's normal cone. Used where the other shape's edges have no cone restriction.
odr bool PolytopeEdgeConeAcceptsEitherSign(in_(PolytopeEdgeCone) cone, float4 axis)
{
	// Zero-length axes cannot separate
	float axis_len_sq = length_sq(axis.xyz);
	if (axis_len_sq < 1e-12f)
		return false;

	bool in_pos, in_neg;
	PolytopeEdgeConeContains(cone, axis.xyz * rsqrt(axis_len_sq), in_pos, in_neg);
	return in_pos || in_neg;
}

// Test the face-normal axes of both polytopes, sharing them between 'lane_count' cooperating callers.
// Caller 'lane' tests every 'lane_count'th axis of the combined sequence (A's faces then B's faces) and stops once it finds a separating axis.
odr void PolytopeSatFaces(
	uint lane, uint lane_count,
	in_(GpuShape) shape_a, float4x4 a2p,
	in_(GpuShape) shape_b, float4x4 b2p,
	in_(StructuredBuffer<float4>) verts,
	in_(StructuredBuffer<GpuPolytopeFace>) faces,
	inout_(PolytopeSat) sat)
{
	// The combined index doubles as the axis's test-sequence position
	uint face_count_a = (uint)shape_a.face_count;
	uint face_count = face_count_a + (uint)shape_b.face_count;
	for (uint k = lane; k < face_count && !sat.separated; k += lane_count)
	{
		// Select the face and the transform of the polytope that owns it
		GpuPolytopeFace face;
		float4x4 s2p;
		if (k < face_count_a)
		{
			face = faces[shape_a.face_offset + k];
			s2p = a2p;
		}
		else
		{
			face = faces[shape_b.face_offset + (k - face_count_a)];
			s2p = b2p;
		}
		if (AnySet(face.flags, POLY_FACE_IGNORE_AXIS))
			continue;

		float4 axis = mul(face.normal, s2p);
		PolytopeSatTestAxis(shape_a, a2p, shape_b, b2p, axis, k, verts, sat);
	}
}

// Test the edge-pair axes formed by A's edges in ['edge_a_begin', 'edge_a_end') with all of B's edges, sharing B's edges between 'lane_count'
// cooperating callers. Caller 'lane' tests B edges 'lane', 'lane + lane_count', ... against each A edge, and stops once it finds a separating axis.
// The axes are formed in B's shape space, which requires 'b2p' to be rigid, as rigid-body shape transforms are.
odr void PolytopeSatEdges(
	uint lane, uint lane_count,
	uint edge_a_begin, uint edge_a_end,
	in_(GpuShape) shape_a, float4x4 a2p,
	in_(GpuShape) shape_b, float4x4 b2p,
	in_(StructuredBuffer<float4>) verts,
	in_(StructuredBuffer<GpuPolytopeFace>) faces,
	in_(StructuredBuffer<GpuPolytopeEdge>) edges,
	inout_(PolytopeSat) sat)
{
	// Edge-pair axes follow all face axes in the test sequence
	uint order_base = (uint)shape_a.face_count + (uint)shape_b.face_count;
	uint edge_count_b = (uint)shape_b.edge_count;
	for (uint i = edge_a_begin; i < edge_a_end && !sat.separated; ++i)
	{
		// Map A's edge direction and normal cone into B's shape space, so that B's edge data can be used straight from the buffers.
		// The normal-cone test compares unit vectors, which is only invariant under rotation, hence the rigid 'b2p' requirement.
		GpuPolytopeEdge edge_a = edges[shape_a.edge_offset + i];
		if (AnySet(edge_a.flags, POLY_EDGE_IGNORE_AXES))
			continue;

		float3 dir_a = PolytopeTransposeRotate(b2p, mul(edge_a.direction, a2p).xyz);
		PolytopeEdgeCone cone_a_p = PolytopeEdgeConeFromEdge(shape_a, a2p, edge_a, faces);
		PolytopeEdgeCone cone_a = PolytopeEdgeConeMake(PolytopeTransposeRotate(b2p, cone_a_p.normal0), PolytopeTransposeRotate(b2p, cone_a_p.normal1));
		for (uint j = lane; j < edge_count_b && !sat.separated; j += lane_count)
		{
			// Form the candidate axis from the pair of edge directions, skipping parallel edges
			GpuPolytopeEdge edge_b = edges[shape_b.edge_offset + j];
			if (AnySet(edge_b.flags, POLY_EDGE_IGNORE_AXES))
				continue;

			float3 axis = cross(dir_a, edge_b.direction.xyz);
			float axis_len_sq = length_sq(axis);
			if (axis_len_sq < 1e-12f)
				continue;

			// Only edge pairs that form a face of the Minkowski difference can give the separating axis.
			// That requires the axis in A's normal cone and its negation in B's, or the reverse.
			axis *= rsqrt(axis_len_sq);
			bool in_a_pos, in_a_neg, in_b_pos, in_b_neg;
			PolytopeEdgeConeContains(cone_a, axis, in_a_pos, in_a_neg);
			if (!in_a_pos && !in_a_neg)
				continue;

			PolytopeEdgeCone cone_b = PolytopeEdgeConeMake(faces[shape_b.face_offset + edge_b.face0].normal.xyz, faces[shape_b.face_offset + edge_b.face1].normal.xyz);
			PolytopeEdgeConeContains(cone_b, axis, in_b_pos, in_b_neg);
			if (!(in_a_pos && in_b_neg) && !(in_a_neg && in_b_pos))
				continue;

			// Test the axis in the projection space
			float4 axis_p = float4(mul(float4(axis, 0), b2p).xyz, 0);
			PolytopeSatTestAxis(shape_a, a2p, shape_b, b2p, axis_p, order_base + i * edge_count_b + j, verts, sat);
		}
	}
}

// Return true if the polytopes overlap, with the contact in 'out_contact'. The cooperative GPU kernel in 'collide.hlsl' runs the same SAT stages
// split across a thread group, and must select the same axis.
odr bool PolytopeVsPolytope(
	in_(GpuShape) shape_a, float4x4 a2w_,
	in_(GpuShape) shape_b, float4x4 b2w_,
	in_(StructuredBuffer<float4>) verts,
	in_(StructuredBuffer<GpuPolytopeFace>) faces,
	in_(StructuredBuffer<GpuPolytopeEdge>) edges,
	out_(GpuContact) out_contact)
{
	// Polytopes without faces or edges have no SAT axes
	ContactClear(out_contact);
	if (shape_a.face_count == 0 || shape_b.face_count == 0 || shape_a.edge_count == 0 || shape_b.edge_count == 0)
		return false;

	// Test every candidate axis in sequence, as a single caller
	float4x4 a2w, b2w, a2p, b2p;
	PolytopeSat sat;
	PolytopeSatBegin(shape_a, a2w_, shape_b, b2w_, a2w, b2w, a2p, b2p, sat);
	PolytopeSatFaces(0, 1, shape_a, a2p, shape_b, b2p, verts, faces, sat);
	PolytopeSatEdges(0, 1, 0, (uint)shape_a.edge_count, shape_a, a2p, shape_b, b2p, verts, faces, edges, sat);
	if (sat.separated)
		return false;

	FindContactManifold(shape_a, a2w, shape_b, b2w, sat.axis, sat.depth, verts, out_contact);
	return true;
}

// Distance between the nearest and farthest feature points along a unit axis.
odr float FeatureSpread(in_(GpuFeature) feature, float4 axis)
{
	// Work relative to a corner so a large world offset does not dominate the projection.
	float lo = 0, hi = 0;
	for (int i = 1; i < feature.count; ++i)
	{
		// The reference corner itself contributes zero.
		float distance = dot((feature.points[i] - feature.points[0]).xyz, axis.xyz);
		lo = min(lo, distance);
		hi = max(hi, distance);
	}
	return hi - lo;
}

odr bool PolytopeVsBox(
	in_(GpuShape) poly, float4x4 poly2w_,
	in_(GpuShape) box, float4x4 box2w_,
	in_(StructuredBuffer<float4>) verts,
	in_(StructuredBuffer<GpuPolytopeFace>) faces,
	in_(StructuredBuffer<GpuPolytopeEdge>) edges,
	out_(GpuContact) out_contact)
{
	ContactClear(out_contact);
	if (poly.face_count == 0 || poly.edge_count == 0)
		return false;

	float4x4 poly2w = mul(poly.s2rb, poly2w_);
	float4x4 box2w = mul(box.s2rb, box2w_);
	float4x4 poly2p = poly2w;
	float4x4 box2p = box2w;

	// Recentre only the projection transforms to reduce cancellation; contact generation must still use the unshifted transforms.
	float4 ofs = 0.5f * float4((poly2p[3] + box2p[3]).xyz, 0);
	poly2p[3] -= ofs;
	box2p[3] -= ofs;

	float best_depth = +1e30f;
	float4 best_axis = float4(1, 0, 0, 0);

	for (int i = 0; i != poly.face_count; ++i)
	{
		GpuPolytopeFace face = faces[poly.face_offset + i];
		if (AnySet(face.flags, POLY_FACE_IGNORE_AXIS))
			continue;

		float4 axis = mul(face.normal, poly2p);
		if (!PolytopeBoxTestAxis(poly, poly2p, box, box2p, axis, verts, best_depth, best_axis))
			return false;
	}

	for (int i = 0; i != 3; ++i)
	{
		float4 axis = float4(box2p[i].xyz, 0);
		if (!PolytopeBoxTestAxis(poly, poly2p, box, box2p, axis, verts, best_depth, best_axis))
			return false;
	}

	for (int i = 0; i != poly.edge_count; ++i)
	{
		GpuPolytopeEdge edge = edges[poly.edge_offset + i];
		if (AnySet(edge.flags, POLY_EDGE_IGNORE_AXES))
			continue;

		float4 poly_dir = mul(edge.direction, poly2p);
		PolytopeEdgeCone cone = PolytopeEdgeConeFromEdge(poly, poly2p, edge, faces);
		for (int j = 0; j != 3; ++j)
		{
			float4 box_dir = float4(box2p[j].xyz, 0);
			float4 axis = float4(cross(poly_dir.xyz, box_dir.xyz), 0);
			if (length_sq(axis.xyz) < 1e-12f)
				continue;

			if (!PolytopeEdgeConeAcceptsEitherSign(cone, axis))
				continue;

			if (!PolytopeBoxTestAxis(poly, poly2p, box, box2p, axis, verts, best_depth, best_axis))
				return false;
		}
	}

	// Keep the exact SAT axis and depth. When both shapes present a face, use each face's own normal to collect its corners.
	// Otherwise even a slight tilt can reduce a resting contact to a single point that alternates between opposite ends.
	float4 poly_axis = float4(PolytopeTransposeRotate(poly2w, best_axis.xyz), 0);
	float4 box_axis = float4(PolytopeTransposeRotate(box2w, -best_axis.xyz), 0);
	if (BoxHasSupportFace((float3x3)box2w, best_axis.xyz))
	{
		// Include faces omitted from SAT as duplicate axes: only the outward face on the contacting side is relevant here.
		float alignment = ContactParallelFaceTol;
		float4 face_axis = poly_axis;
		for (int i = 0; i != poly.face_count; ++i)
		{
			// Select the closest face without combining vertices from adjacent, nearly parallel planes.
			float4 normal = faces[poly.face_offset + i].normal;
			float facing = dot(normal.xyz, poly_axis.xyz);
			if (facing > alignment)
			{
				// Keep the search relative to the original contact direction.
				alignment = facing;
				face_axis = normal;
			}
		}
		if (alignment > ContactParallelFaceTol)
		{
			// Only the dominant local box component is normal to its supporting face.
			poly_axis = face_axis;
			for (int j = 0; j != 3; ++j)
			{
				// Discard only the tangential components allowed by the box face tolerance.
				if (abs(box_axis[j]) <= ContactFaceFeatureTol)
					box_axis[j] = 0;
			}
		}
	}

	// Clip in the original world frame, not the shifted SAT projection frame.
	GpuFeature poly_feature, box_feature;
	SupportFeature_Polytope(poly, poly_axis, verts, poly_feature);
	SupportFeature_Box(box, box_axis, box_feature);
	TransformFeature(poly_feature, poly2w);
	TransformFeature(box_feature, box2w);
	if (poly_feature.count >= 3 && box_feature.count >= 3)
	{
		// A small angle can still lift one end of a long face well clear of the other shape. Only share the impulse across
		// the two faces if their combined variation along the contact normal fits inside the measured penetration.
		float spread = FeatureSpread(poly_feature, best_axis) + FeatureSpread(box_feature, best_axis);
		if (spread > best_depth)
		{
			// Use the actual supporting corner or edge until the other end lands.
			FindContactManifold(poly, poly2w, box, box2w, best_axis, best_depth, verts, out_contact);
			return true;
		}
	}
	FindContactManifold(poly_feature, box_feature, best_axis, best_depth, out_contact);
	return true;
}
odr bool PolytopeVsTriangle(
	in_(GpuShape) poly, float4x4 poly2w_,
	in_(GpuShape) tri, float4x4 tri2w_,
	in_(StructuredBuffer<float4>) verts,
	in_(StructuredBuffer<GpuPolytopeFace>) faces,
	in_(StructuredBuffer<GpuPolytopeEdge>) edges,
	out_(GpuContact) out_contact)
{
	ContactClear(out_contact);
	if (poly.face_count == 0 || poly.edge_count == 0)
		return false;

	float4x4 poly2w = mul(poly.s2rb, poly2w_);
	float4x4 tri2w = mul(tri.s2rb, tri2w_);
	float4x4 poly2p = poly2w;
	float4x4 tri2p = tri2w;

	// Recentre only the projection transforms to reduce cancellation; contact generation must still use the unshifted transforms.
	float4 ofs = 0.5f * float4((poly2p[3] + tri2p[3]).xyz, 0);
	poly2p[3] -= ofs;
	tri2p[3] -= ofs;

	float4 v0, v1, v2;
	GetTriangleVerts(tri, tri2p, verts, v0, v1, v2);
	float4 tri_edges[3] = { v1 - v0, v2 - v1, v0 - v2 };

	float best_depth = +1e30f;
	float4 best_axis = float4(1, 0, 0, 0);

	for (int i = 0; i != poly.face_count; ++i)
	{
		GpuPolytopeFace face = faces[poly.face_offset + i];
		if (AnySet(face.flags, POLY_FACE_IGNORE_AXIS))
			continue;

		float4 axis = mul(face.normal, poly2p);
		if (!PolytopeTriangleTestAxis(poly, poly2p, v0, v1, v2, axis, verts, best_depth, best_axis))
			return false;
	}

	float4 tri_axis = float4(cross(tri_edges[0].xyz, tri_edges[1].xyz), 0);
	if (!PolytopeTriangleTestAxis(poly, poly2p, v0, v1, v2, tri_axis, verts, best_depth, best_axis))
		return false;

	for (int i = 0; i != poly.edge_count; ++i)
	{
		GpuPolytopeEdge edge = edges[poly.edge_offset + i];
		if (AnySet(edge.flags, POLY_EDGE_IGNORE_AXES))
			continue;

		float4 poly_dir = mul(edge.direction, poly2p);
		PolytopeEdgeCone cone = PolytopeEdgeConeFromEdge(poly, poly2p, edge, faces);
		for (int j = 0; j != 3; ++j)
		{
			float4 axis = float4(cross(poly_dir.xyz, tri_edges[j].xyz), 0);
			if (length_sq(axis.xyz) < 1e-12f)
				continue;

			if (!PolytopeEdgeConeAcceptsEitherSign(cone, axis))
				continue;

			if (!PolytopeTriangleTestAxis(poly, poly2p, v0, v1, v2, axis, verts, best_depth, best_axis))
				return false;
		}
	}

	FindContactManifold(poly, poly2w, tri, tri2w, best_axis, best_depth, verts, out_contact);
	return true;
}

// ---- Cylinder vs Box/Triangle/Polytope (SAT) ----
// Exact SAT between a cylinder and a flat-faced partner, computed in the cylinder frame (centre at the origin, axis along +Z).
// A curved shape has infinitely many candidate axes, so the candidates come from the feature pairs that can define the depth or the separation:
//   - partner face normals
//   - the cylinder caps (+Z and -Z)
//   - the radial axis through the partner vertex nearest the cylinder axis
//   - the direction from the cylinder to the partner vertex nearest its surface (only when every vertex is outside)
//   - cylinder side vs partner edge (horizontal axes perpendicular to the edge)
//   - cylinder rim vs partner edge (common normal found by a short Newton search along the edge)
// Every candidate overlap is exact, so a missed candidate can only make the reported depth deeper, never shallower.
// The rim-edge search finds a local minimum of distance; in rare poses this gives a slightly non-optimal axis, not a wrong one.

// The best candidate axis found so far
struct CylinderSat
{
	float3 axis;    // Unit axis pointing from the cylinder toward the partner, in cylinder space
	float depth;    // Overlap of the shapes along 'axis'
	bool separated; // True if any tested axis separates the shapes
};

// Summary of the partner's vertices in cylinder space, gathered in one pass
struct CylinderSatVerts
{
	float z_min;     // Lowest vertex height
	float z_max;     // Highest vertex height
	float rho_min;   // Smallest distance from the cylinder axis
	float3 rho_vert; // Vertex at 'rho_min'
	float sdf_min;   // Smallest signed distance to the cylinder surface (negative inside)
	float3 sdf_vert; // Vertex at 'sdf_min'
};

// The normal cone of a partner edge, in cylinder space, described by the partner's local shape at the edge.
// Each wing is a direction from the edge into one adjacent face (any length, need not be perpendicular to the edge).
// 'outward' is the sum of the adjacent face normals, or zero for a two-sided triangle, whose two wings are equal.
struct CylinderSatEdgeCone
{
	float3 wing0;
	float3 wing1;
	float3 outward;
};

// Return the extent of a cylinder (half length 'h', radius 'r', centred at the origin along Z) along the unit direction 'n'. Symmetric in 'n'.
odr float CylinderSatSupport(float h, float r, float3 n)
{
	// The cap contributes along Z and the rim contributes perpendicular to it
	return h * abs(n.z) + r * length(n.xy);
}

// Prepare the transforms and the empty result. 'cyl2w' and 'part2w' include each shape's offset; 'p2c' maps partner space into cylinder space.
odr void CylinderSatBegin(
	in_(GpuShape) cyl, float4x4 cyl2w_,
	in_(GpuShape) part, float4x4 part2w_,
	out_(float4x4) cyl2w, out_(float4x4) part2w, out_(float4x4) p2c,
	out_(CylinderSat) sat)
{
	// Both transforms are rigid, so the cylinder frame is an orthonormal inverse
	cyl2w = mul(cyl.s2rb, cyl2w_);
	part2w = mul(part.s2rb, part2w_);
	p2c = mul(part2w, InvertOrthonormal(cyl2w));

	sat.axis = float3(0, 0, 1);
	sat.depth = +1e30f;
	sat.separated = false;
}

// Record 'overlap' along the unit axis 'n' (pointing from the cylinder toward the partner)
odr void CylinderSatKeep(float3 n, float overlap, inout_(CylinderSat) sat)
{
	// A negative overlap is a separating axis; otherwise keep the shallowest axis
	if (overlap < 0)
	{
		sat.separated = true;
		return;
	}
	if (overlap < sat.depth)
	{
		sat.depth = overlap;
		sat.axis = n;
	}
}

// Test the unit axis 'n' (pointing from the cylinder toward the partner) given the partner's minimum projection onto it
odr void CylinderSatTestAxis(float h, float r, float3 n, float partner_min, inout_(CylinderSat) sat)
{
	// The cylinder's extent toward the partner is its support distance along 'n'
	CylinderSatKeep(n, CylinderSatSupport(h, r, n) - partner_min, sat);
}

// Test the partner face with outward unit normal 'n_face', where 'face_max' is the partner's maximum projection onto 'n_face'
odr void CylinderSatTestFace(float h, float r, float3 n_face, float face_max, inout_(CylinderSat) sat)
{
	// The partner is pushed along its inward normal, and its minimum along '-n_face' is '-face_max'
	CylinderSatKeep(-n_face, CylinderSatSupport(h, r, n_face) + face_max, sat);
}

// Start an empty vertex summary
odr void CylinderSatVertsBegin(out_(CylinderSatVerts) acc)
{
	// Use extreme values so the first vertex replaces every field
	acc.z_min = +1e30f;
	acc.z_max = -1e30f;
	acc.rho_min = +1e30f;
	acc.rho_vert = float3(0, 0, 0);
	acc.sdf_min = +1e30f;
	acc.sdf_vert = float3(0, 0, 0);
}

// Add the cylinder-space vertex 'v' to the summary
odr void CylinderSatVertsAdd(float h, float r, float3 v, inout_(CylinderSatVerts) acc)
{
	// Track the height range for the cap axes
	acc.z_min = min(acc.z_min, v.z);
	acc.z_max = max(acc.z_max, v.z);

	// Track the vertex nearest the axis for the radial axis
	float rho = length(v.xy);
	if (rho < acc.rho_min)
	{
		acc.rho_min = rho;
		acc.rho_vert = v;
	}

	// Track the vertex nearest the cylinder surface. Outside, the signed distance is the true distance to the cylinder.
	float dr = rho - r;
	float dz = abs(v.z) - h;
	float sdf = length(float2(max(dr, 0.0f), max(dz, 0.0f))) + min(max(dr, dz), 0.0f);
	if (sdf < acc.sdf_min)
	{
		acc.sdf_min = sdf;
		acc.sdf_vert = v;
	}
}

// Test the cap axes. The partner's extent along Z is exact from its vertices.
odr void CylinderSatTestCaps(float h, in_(CylinderSatVerts) acc, inout_(CylinderSat) sat)
{
	// The +Z axis pushes the partner up past the top cap, the -Z axis pushes it down past the bottom cap
	CylinderSatKeep(float3(0, 0, +1), h - acc.z_min, sat);
	if (sat.separated)
		return;

	CylinderSatKeep(float3(0, 0, -1), h + acc.z_max, sat);
}

// Get the radial axis through the vertex nearest the cylinder axis. This is the depth axis whenever the deepest contact is the cylinder side vs a vertex.
odr bool CylinderSatRadialAxis(float r, in_(CylinderSatVerts) acc, out_(float3) n)
{
	// A vertex on the axis has no defined radial direction
	n = float3(0, 0, 1);
	if (acc.rho_min <= 1e-6f * r)
		return false;

	n = float3(acc.rho_vert.xy / acc.rho_min, 0);
	return true;
}

// Get the axis from the cylinder to the vertex nearest its surface, when every vertex is outside the cylinder.
// If the shapes are separated and that vertex is the closest partner feature, this axis separates them.
odr bool CylinderSatGradientAxis(float h, float r, in_(CylinderSatVerts) acc, out_(float3) n)
{
	// Only useful when no vertex is inside the cylinder
	n = float3(0, 0, 1);
	if (acc.sdf_min <= 0)
		return false;

	// The nearest cylinder point is on the rim, the side, or a cap. The cap axes are already tested.
	float3 v = acc.sdf_vert;
	float rho = length(v.xy);
	float dr = rho - r;
	float dz = abs(v.z) - h;
	if (dr <= 0)
		return false;

	float3 radial = float3(v.xy / rho, 0);
	n = dz > 0 ? normalize(v - float3(r * radial.xy, sign(v.z) * h)) : radial;
	return true;
}

// Test whether the unit axis 'axis' lies in the edge's normal cone ('in_pos') and whether '-axis' does ('in_neg'). 'axis' must be perpendicular to the edge.
// An axis is in the cone when the edge is the partner's local maximum along it: the axis does not point into either adjacent face, and it points out of the solid.
// The test uses only signs of well-conditioned dot products, so it stays exact for flat edges between coplanar faces, whose cone is just the face normal.
// There is no outward slack: outside the cone the edge is not the partner's minimum, and the error grows with the partner's size.
odr void CylinderSatEdgeConeContains(in_(CylinderSatEdgeCone) cone, float3 axis, out_(bool) in_pos, out_(bool) in_neg)
{
	// Negating the axis negates every sign, so one set of dot products answers both tests
	float s0 = dot(axis, cone.wing0);
	float s1 = dot(axis, cone.wing1);
	float so = dot(axis, cone.outward);
	in_pos = s0 <= 0 && s1 <= 0 && so >= 0;
	in_neg = s0 >= 0 && s1 >= 0 && so <= 0;
}

// Test the unit axis 'n', perpendicular to the edge starting at 'p0', for both signs.
// A sign is only tested when the edge supports the partner in that direction, so the edge's projection is the partner's exact minimum.
odr void CylinderSatTestEdgeAxis(float h, float r, float3 n, float3 p0, in_(CylinderSatEdgeCone) cone, inout_(CylinderSat) sat)
{
	// The partner minimum along 'n' is at the edge when '-n' is an outward normal of the edge, and vice versa
	bool in_pos, in_neg;
	CylinderSatEdgeConeContains(cone, n, in_pos, in_neg);
	float proj = dot(n, p0);
	float support = CylinderSatSupport(h, r, n);
	if (in_neg)
		CylinderSatKeep(n, support - proj, sat);
	if (in_pos && !sat.separated)
		CylinderSatKeep(-n, support + proj, sat);
}

// Search along the edge 'p0 + t*d' for the point nearest the rim circle at height 'zc', starting from 't', then test the common normal there
odr void CylinderSatTestRimEdge(float h, float r, float zc, float3 p0, float3 d, float t, in_(CylinderSatEdgeCone) cone, inout_(CylinderSat) sat)
{
	// Newton iterations on g(t) = dot(p(t) - q(t), d), where q(t) is the rim point nearest p(t).
	// g'(t) = |d|^2 - (r/rho)|d_tan|^2, where d_tan is the part of d along the rim tangent. Where g' is small or negative
	// (the distance is not locally convex), the step falls back to the plain projection step g/|d|^2.
	float dd = dot(d, d);
	for (int i = 0; i != 8; ++i)
	{
		// Stop at the axis, where every rim point is equally near
		float3 p = p0 + t * d;
		float rho = length(p.xy);
		if (rho <= 1e-6f * r)
			return;

		float2 rhat = p.xy / rho;
		float3 q = float3(r * rhat, zc);
		float2 d_tan = d.xy - dot(d.xy, rhat) * rhat;
		float denom = dd - (r / rho) * dot(d_tan, d_tan);
		if (denom < 0.25f * dd)
			denom = dd;

		float t_next = saturate(t - dot(p - q, d) / denom);
		bool converged = abs(t_next - t) < 1e-6f;
		t = t_next;
		if (converged)
			break;
	}

	// The common normal of the edge and the rim tangent at the nearest pair
	float3 p = p0 + t * d;
	float rho = length(p.xy);
	if (rho <= 1e-6f * r)
		return;

	float2 rhat = p.xy / rho;
	float3 tangent = float3(-rhat.y, rhat.x, 0);
	float3 n = cross(d, tangent);
	if (length_sq(n) <= 1e-12f * dd)
	{
		// The edge is parallel to the rim tangent: use the offset to the rim, made perpendicular to the edge
		float3 q = float3(r * rhat, zc);
		n = (q - p) - (dot(q - p, d) / dd) * d;
		if (length_sq(n) <= 1e-12f * dd)
			return;
	}
	CylinderSatTestEdgeAxis(h, r, normalize(n), p0, cone, sat);
}

// Test the side and rim axes for the partner edge 'p0'-'p1' (cylinder space). 'sdf_min' is from the vertex summary.
odr void CylinderSatTestEdge(float h, float r, float3 p0, float3 p1, in_(CylinderSatEdgeCone) cone, float sdf_min, inout_(CylinderSat) sat)
{
	// Zero-length edges have no axes
	float3 d = p1 - p0;
	float dd = dot(d, d);
	if (dd < 1e-12f)
		return;

	// Side vs edge: the horizontal axis perpendicular to the edge. Vertical edges are covered by the radial vertex axis.
	float bb = dot(d.xy, d.xy);
	if (bb > 1e-8f * dd)
	{
		float3 n = float3(-d.y, d.x, 0) * rsqrt(bb);
		CylinderSatTestEdgeAxis(h, r, n, p0, cone, sat);
		if (sat.separated)
			return;
	}

	// Rim vs edge, for each cap
	for (int c = 0; c != 2; ++c)
	{
		// Every rim-edge axis has an overlap of at least the rim-edge distance when overlapping, and the separation distance is at most 'sdf_min'
		// when every vertex is outside. Skip the rim when a lower bound on that distance cannot beat either.
		float zc = c == 0 ? +h : -h;
		float floor_dist = max(sat.depth, sdf_min);
		{
			// Lower bound from the cap plane: both endpoints on the same side
			float z0 = p0.z - zc;
			float z1 = p1.z - zc;
			float slab = z0 * z1 > 0 ? min(abs(z0), abs(z1)) : 0.0f;

			// Lower bound from the sphere through the rim, centred at the cap centre
			float3 c0 = p0 - float3(0, 0, zc);
			float3 c1 = p1 - float3(0, 0, zc);
			float3 nearest = c0 + saturate(-dot(c0, d) / dd) * d;
			float dist_min = length(nearest);
			float dist_max = sqrt(max(dot(c0, c0), dot(c1, c1)));
			float shell = r < dist_min ? dist_min - r : r > dist_max ? r - dist_max : 0.0f;
			if (max(slab, shell) >= floor_dist)
				continue;
		}

		// Seed the search where the edge passes nearest the axis, where it crosses the cylinder's infinite surface, and where it crosses the cap plane.
		// The distance to the rim can have more than one local minimum, so each seed is searched separately.
		float2 a = p0.xy;
		float2 b = d.xy;
		float ab = dot(a, b);
		if (bb > 1e-12f)
		{
			// Nearest approach to the axis
			CylinderSatTestRimEdge(h, r, zc, p0, d, saturate(-ab / bb), cone, sat);
			if (sat.separated)
				return;

			// Crossings of the infinite cylinder: |a + t*b|^2 = r^2
			float disc = ab * ab - bb * (dot(a, a) - r * r);
			if (disc >= 0)
			{
				float root = sqrt(disc);
				float t0 = (-ab - root) / bb;
				float t1 = (-ab + root) / bb;
				if (t0 >= 0 && t0 <= 1)
				{
					CylinderSatTestRimEdge(h, r, zc, p0, d, t0, cone, sat);
					if (sat.separated)
						return;
				}
				if (t1 >= 0 && t1 <= 1)
				{
					CylinderSatTestRimEdge(h, r, zc, p0, d, t1, cone, sat);
					if (sat.separated)
						return;
				}
			}
		}
		else
		{
			// A vertical edge is equally near the axis everywhere
			CylinderSatTestRimEdge(h, r, zc, p0, d, 0.5f, cone, sat);
			if (sat.separated)
				return;
		}

		// Crossing of the cap plane
		if (abs(d.z) > 1e-12f)
		{
			float tz = (zc - p0.z) / d.z;
			if (tz >= 0 && tz <= 1)
			{
				CylinderSatTestRimEdge(h, r, zc, p0, d, tz, cone, sat);
				if (sat.separated)
					return;
			}
		}
	}
}

// Test the vertex axes (caps, radial, gradient), given a summary of the partner's vertices.
// 'radial' and 'gradient' return the vertex axes for the caller to project the partner onto.
odr bool CylinderSatVertexAxes(float h, float r, in_(CylinderSatVerts) acc, inout_(CylinderSat) sat, out_(bool) has_radial, out_(float3) radial, out_(bool) has_gradient, out_(float3) gradient)
{
	// The cap axes need only the height range
	CylinderSatTestCaps(h, acc, sat);
	has_radial = CylinderSatRadialAxis(r, acc, radial);
	has_gradient = CylinderSatGradientAxis(h, r, acc, gradient);
	return !sat.separated;
}

// Build the contact from the chosen axis
odr void CylinderSatEnd(in_(GpuShape) cyl, float4x4 cyl2w, in_(GpuShape) part, float4x4 part2w, in_(CylinderSat) sat, in_(StructuredBuffer<float4>) verts, out_(GpuContact) out_contact)
{
	// The manifold is built in world space from the support features along the axis
	float4 axis_w = mul(float4(sat.axis, 0), cyl2w);
	FindContactManifold(cyl, cyl2w, part, part2w, axis_w, sat.depth, verts, out_contact);
}

odr bool CylinderVsPolytope(
	in_(GpuShape) cyl, float4x4 cyl2w_,
	in_(GpuShape) poly, float4x4 poly2w_,
	in_(StructuredBuffer<float4>) verts,
	in_(StructuredBuffer<GpuPolytopeFace>) faces,
	in_(StructuredBuffer<GpuPolytopeEdge>) edges,
	out_(GpuContact) out_contact)
{
	// The topology SAT needs faces and edges
	ContactClear(out_contact);
	if (poly.face_count == 0 || poly.edge_count == 0)
		return false;

	float4x4 cyl2w, poly2w, p2c;
	CylinderSat sat;
	CylinderSatBegin(cyl, cyl2w_, poly, poly2w_, cyl2w, poly2w, p2c, sat);
	float h = cyl.data.x;
	float r = cyl.data.y;

	// Partner face axes. The face's first vertex gives the polytope's maximum along its normal.
	// Every face is tested, because POLY_FACE_IGNORE_AXIS also marks faces opposite an earlier face, and this test only covers the outward direction.
	for (int i = 0; i != poly.face_count; ++i)
	{
		GpuPolytopeFace face = faces[poly.face_offset + i];
		float3 n = mul(face.normal, p2c).xyz;
		float3 v = mul(ShapeVertex(poly, face.index0, verts), p2c).xyz;
		CylinderSatTestFace(h, r, n, dot(n, v), sat);
		if (sat.separated)
			return false;
	}

	// Vertex axes
	{
		// Summarise the vertices in cylinder space
		CylinderSatVerts acc;
		CylinderSatVertsBegin(acc);
		for (int i = 0; i != poly.vert_count; ++i)
			CylinderSatVertsAdd(h, r, mul(ShapeVertex(poly, i, verts), p2c).xyz, acc);


		bool has_radial, has_gradient;
		float3 radial, gradient;
		if (!CylinderSatVertexAxes(h, r, acc, sat, has_radial, radial, has_gradient, gradient))
			return false;

		// The radial and gradient axes need the polytope's full projection
		float lo, hi;
		if (has_radial)
		{
			PolytopeProject(poly, p2c, float4(radial, 0), verts, lo, hi);
			CylinderSatTestAxis(h, r, radial, lo, sat);
			if (sat.separated)
				return false;
		}
		if (has_gradient)
		{
			PolytopeProject(poly, p2c, float4(gradient, 0), verts, lo, hi);
			CylinderSatTestAxis(h, r, gradient, lo, sat);
			if (sat.separated)
				return false;
		}

		// Side and rim vs each edge. Every edge is tested, including flat edges between coplanar triangles, which the cone test limits to the face normal.
		for (int i = 0; i != poly.edge_count; ++i)
		{
			// The wings run from the edge to each adjacent triangle's third vertex
			GpuPolytopeEdge edge = edges[poly.edge_offset + i];
			GpuPolytopeFace face0 = faces[poly.face_offset + edge.face0];
			GpuPolytopeFace face1 = faces[poly.face_offset + edge.face1];
			float3 p0 = mul(ShapeVertex(poly, edge.v0, verts), p2c).xyz;
			float3 p1 = mul(ShapeVertex(poly, edge.v1, verts), p2c).xyz;
			float3 w0 = mul(ShapeVertex(poly, PolytopeFaceVertNotOnEdge(face0, edge.v0, edge.v1), verts), p2c).xyz;
			float3 w1 = mul(ShapeVertex(poly, PolytopeFaceVertNotOnEdge(face1, edge.v0, edge.v1), verts), p2c).xyz;

			CylinderSatEdgeCone cone;
			cone.wing0 = w0 - p0;
			cone.wing1 = w1 - p0;
			cone.outward = mul(face0.normal + face1.normal, p2c).xyz;
			CylinderSatTestEdge(h, r, p0, p1, cone, acc.sdf_min, sat);
			if (sat.separated)
				return false;
		}
	}

	CylinderSatEnd(cyl, cyl2w, poly, poly2w, sat, verts, out_contact);
	return true;
}
odr bool CylinderVsBox(
	in_(GpuShape) cyl, float4x4 cyl2w_,
	in_(GpuShape) box, float4x4 box2w_,
	in_(StructuredBuffer<float4>) verts,
	out_(GpuContact) out_contact)
{
	// Rows of 'b2c' are the box axes in cylinder space and row 3 is its centre
	ContactClear(out_contact);
	float4x4 cyl2w, box2w, b2c;
	CylinderSat sat;
	CylinderSatBegin(cyl, cyl2w_, box, box2w_, cyl2w, box2w, b2c, sat);
	float h = cyl.data.x;
	float r = cyl.data.y;
	float3 centre = b2c[3].xyz;
	float3 axis[3] = { b2c[0].xyz, b2c[1].xyz, b2c[2].xyz };
	float ext[3] = { box.data.x, box.data.y, box.data.z };

	// Box face axes, both signs per box axis
	for (int i = 0; i != 3; ++i)
	{
		float c = dot(axis[i], centre);
		CylinderSatTestFace(h, r, +axis[i], ext[i] + c, sat);
		if (sat.separated)
			return false;

		CylinderSatTestFace(h, r, -axis[i], ext[i] - c, sat);
		if (sat.separated)
			return false;
	}

	// Vertex axes
	{
		// Summarise the corners
		CylinderSatVerts acc;
		CylinderSatVertsBegin(acc);
		for (int i = 0; i != 8; ++i)
		{
			float3 v = centre +
				((i & 1) ? +ext[0] : -ext[0]) * axis[0] +
				((i & 2) ? +ext[1] : -ext[1]) * axis[1] +
				((i & 4) ? +ext[2] : -ext[2]) * axis[2];
			CylinderSatVertsAdd(h, r, v, acc);
		}

		bool has_radial, has_gradient;
		float3 radial, gradient;
		if (!CylinderSatVertexAxes(h, r, acc, sat, has_radial, radial, has_gradient, gradient))
			return false;

		// The radial and gradient axes need the box's full projection
		float lo, hi;
		if (has_radial)
		{
			BoxProject(box, b2c, float4(radial, 0), lo, hi);
			CylinderSatTestAxis(h, r, radial, lo, sat);
			if (sat.separated)
				return false;
		}
		if (has_gradient)
		{
			BoxProject(box, b2c, float4(gradient, 0), lo, hi);
			CylinderSatTestAxis(h, r, gradient, lo, sat);
			if (sat.separated)
				return false;
		}

		// Side and rim vs each of the 12 edges. An edge along axis 'i' lies between the faces with normals along 'j' and 'k'.
		for (int i = 0; i != 3; ++i)
		{
			int j = (i + 1) % 3;
			int k = (i + 2) % 3;
			for (int e = 0; e != 4; ++e)
			{
				float sj = (e & 1) ? +1.0f : -1.0f;
				float sk = (e & 2) ? +1.0f : -1.0f;
				// The wing into face 'j' runs along '-k', and the wing into face 'k' runs along '-j'
				CylinderSatEdgeCone cone;
				cone.wing0 = -sk * axis[k];
				cone.wing1 = -sj * axis[j];
				cone.outward = sj * axis[j] + sk * axis[k];
				float3 mid = centre + (sj * ext[j]) * axis[j] + (sk * ext[k]) * axis[k];
				CylinderSatTestEdge(h, r, mid - ext[i] * axis[i], mid + ext[i] * axis[i], cone, acc.sdf_min, sat);
				if (sat.separated)
					return false;
			}
		}
	}

	CylinderSatEnd(cyl, cyl2w, box, box2w, sat, verts, out_contact);
	return true;
}
odr bool CylinderVsTriangle(
	in_(GpuShape) cyl, float4x4 cyl2w_,
	in_(GpuShape) tri, float4x4 tri2w_,
	in_(StructuredBuffer<float4>) verts,
	out_(GpuContact) out_contact)
{
	// Work with the triangle's vertices in cylinder space
	ContactClear(out_contact);
	float4x4 cyl2w, tri2w, t2c;
	CylinderSat sat;
	CylinderSatBegin(cyl, cyl2w_, tri, tri2w_, cyl2w, tri2w, t2c, sat);
	float h = cyl.data.x;
	float r = cyl.data.y;
	float4 v0, v1, v2;
	GetTriangleVerts(tri, t2c, verts, v0, v1, v2);
	float3 vert[3] = { v0.xyz, v1.xyz, v2.xyz };

	// Reject zero area without classifying small nonzero triangles as degenerate.
	float3 normal = cross(vert[1] - vert[0], vert[2] - vert[0]);
	if (length_sq(normal) == 0)
		return false;

	normal = normalize(normal);

	// Both faces of the two-sided triangle
	float plane = dot(normal, vert[0]);
	CylinderSatTestFace(h, r, +normal, +plane, sat);
	if (sat.separated)
		return false;

	CylinderSatTestFace(h, r, -normal, -plane, sat);
	if (sat.separated)
		return false;

	// Vertex axes
	{
		// Summarise the corners
		CylinderSatVerts acc;
		CylinderSatVertsBegin(acc);
		for (int i = 0; i != 3; ++i)
			CylinderSatVertsAdd(h, r, vert[i], acc);

		bool has_radial, has_gradient;
		float3 radial, gradient;
		if (!CylinderSatVertexAxes(h, r, acc, sat, has_radial, radial, has_gradient, gradient))
			return false;

		// The radial and gradient axes need the triangle's full projection
		float lo, hi;
		if (has_radial)
		{
			TriangleProject(v0, v1, v2, float4(radial, 0), lo, hi);
			CylinderSatTestAxis(h, r, radial, lo, sat);
			if (sat.separated)
				return false;
		}
		if (has_gradient)
		{
			TriangleProject(v0, v1, v2, float4(gradient, 0), lo, hi);
			CylinderSatTestAxis(h, r, gradient, lo, sat);
			if (sat.separated)
				return false;
		}

		// Side and rim vs each edge. A two-sided triangle accepts every perpendicular axis on the outward side of the edge, so both wings point into
		// the triangle and there is no outward normal. The outward in-plane normal of edge 'a'-'b' is cross(b - a, normal) for the winding that gave 'normal'.
		for (int i = 0; i != 3; ++i)
		{
			float3 a = vert[i];
			float3 b = vert[(i + 1) % 3];
			CylinderSatEdgeCone cone;
			cone.wing0 = cross(normal, b - a);
			cone.wing1 = cone.wing0;
			cone.outward = float3(0, 0, 0);
			CylinderSatTestEdge(h, r, a, b, cone, acc.sdf_min, sat);
			if (sat.separated)
				return false;
		}
	}

	CylinderSatEnd(cyl, cyl2w, tri, tri2w, sat, verts, out_contact);
	return true;
}

// ---- Cylinder vs Cylinder ----
// Cheap exact tests settle most cylinder pairs. The remaining pairs use GJK + EPA. See include/pr/collision/col_cylinder_vs_cylinder.h for details.

// Outcome of 'CylinderPairClassify'
static const int CylinderPairUnknown = 0;   // No cheap test applies; use GJK + EPA
static const int CylinderPairSeparated = 1; // The cylinders are proven apart
static const int CylinderPairContact = 2;   // The exact penetration axis and depth are known

// Return the extent of a cylinder (unit axis 'u', half length 'h', radius 'r') along the unit direction 'n'. Symmetric in 'n'.
odr float CylinderPairSupport(float3 u, float h, float r, float3 n)
{
	// The cap contributes along the axis and the rim contributes perpendicular to it.
	// The rim term uses |u x n| rather than sqrt(1 - (u.n)^2) because the latter loses all precision when 'n' is nearly parallel to 'u'.
	return h * abs(dot(u, n)) + r * length(cross(u, n));
}

// Return the point of a cylinder (centre 'c', unit axis 'u', half length 'h', radius 'r') that is furthest along the unit direction 'n'.
// Where that point is not unique (a cap face or a side line facing 'n'), return the one nearest to 'hint'. Faces within 'tol' of facing 'n' count as facing it.
odr float3 CylinderPairSupportPoint(float3 c, float3 u, float h, float r, float3 n, float3 hint, float tol)
{
	// Position along the axis: the cap furthest along 'n', or the point level with 'hint' when a side line faces 'n'
	float a = dot(u, n);
	float s = h * abs(a) > tol ? (a < 0 ? -h : +h) : clamp(dot(hint - c, u), -h, h);

	// Position across the axis: the rim point furthest along 'n', or the cap point nearest 'hint' when a cap faces 'n'
	float3 n_perp = n - a * u;
	float n_perp_len = length(n_perp);
	if (r * n_perp_len > tol)
		return c + s * u + (r / n_perp_len) * n_perp;

	float3 q = hint - c;
	q -= dot(q, u) * u;
	float q_len = length(q);
	return c + s * u + (q_len > r ? r / q_len : 1.0f) * q;
}

// Return how far the point 'x' lies inside a cylinder: the radius of the largest ball about 'x' that the cylinder contains. Not positive outside.
odr float CylinderPairInterior(float3 c, float3 u, float h, float r, float3 x)
{
	// The ball is limited by the nearer cap plane or by the side
	float3 q = x - c;
	float axial = dot(q, u);
	return min(h - abs(axial), r - length(q - axial * u));
}

// Return the unit direction from the point 'x' to the nearest point of the infinite line through 'c' along the unit axis 'u'. Zero when 'x' is on the line.
odr float3 CylinderPairRadial(float3 c, float3 u, float3 x, float tol)
{
	// Remove the component along the axis
	float3 q = c - x;
	q -= dot(q, u) * u;
	float q_len = length(q);
	return q_len > tol ? q / q_len : float3(0, 0, 0);
}

// The number of steps 'CylinderPairSideAxis' takes. Matches 'SideAxisSteps' in col_cylinder_vs_cylinder.h.
static const int CylinderPairSideAxisSteps = 8;

// Return the contact normal for a rim or cap of cylinder 'pt' pressed into the side of cylinder 'ax': the direction perpendicular to the axis of 'ax'
// with the smallest overlap. 'seed' is the point of the axis of 'pt' nearest to the axis of 'ax'. Zero when the normal is undefined.
odr float3 CylinderPairSideAxis(float3 c_pt, float3 u_pt, float h_pt, float r_pt, float3 c_ax, float3 u_ax, float3 seed, float tol)
{
	// The directions perpendicular to the axis of 'ax' are n(t) = cos(t) n0 + sin(t) n1, where 'n0' points from the axis of 'ax' toward 'seed'.
	// See 'SideAxis' in col_cylinder_vs_cylinder.h for details.
	float3 n0 = -CylinderPairRadial(c_ax, u_ax, seed, tol);
	if (dot(n0, n0) == 0)
		return float3(0, 0, 0);

	float3 n1 = cross(u_ax, n0);
	float3 d = c_pt - c_ax;
	float a0 = dot(u_pt, n0);
	float a1 = dot(u_pt, n1);
	float d0 = dot(d, n0);
	float d1 = dot(d, n1);
	float3 x0 = cross(u_pt, n0);
	float3 x1 = cross(u_pt, n1);

	// Minimise the overlap by Newton steps on its derivative, falling back to bisection when a step leaves the bracket around the minimum
	float lo = -1.5707963f;
	float hi = +1.5707963f;
	float t = 0.0f;
	for (int i = 0; i != CylinderPairSideAxisSteps; ++i)
	{
		// The terms of the overlap at 't'. 'ap' and 'dp' are the derivatives of 'a' and d.n with respect to 't'.
		float cs = cos(t);
		float sn = sin(t);
		float a = cs * a0 + sn * a1;
		float ap = cs * a1 - sn * a0;
		float dn = cs * d0 + sn * d1;
		float dp = cs * d1 - sn * d0;
		float k = length(cs * x0 + sn * x1);

		// The first and second derivatives of the overlap. The rim terms are dropped where 'k' is too small to divide by.
		float f1 = h_pt * (a < 0 ? -1.0f : +1.0f) * ap - dp;
		float f2 = -h_pt * abs(a) + dn;
		if (k > 1e-6f)
		{
			f1 -= r_pt * a * ap / k;
			f2 += r_pt * ((a * a - ap * ap) / k - a * a * ap * ap / (k * k * k));
		}

		// Shrink the bracket, then take the Newton step if it stays inside (with slack for rounding), otherwise bisect
		if (f1 < 0)
			lo = t;
		else
			hi = t;

		float t_newton = f2 > 0 ? t - f1 / f2 : lo - 1.0f;
		t = t_newton >= lo - 1e-6f && t_newton <= hi + 1e-6f ? t_newton : 0.5f * (lo + hi);
	}
	return cos(t) * n0 + sin(t) * n1;
}

// Classify a cylinder pair from the centres 'ca'/'cb', unit axes 'ua'/'ub', half lengths 'ha'/'hb' and radii 'ra'/'rb' (world space).
// On 'CylinderPairContact', 'axis' is the unit penetration axis from A toward B and 'depth' is the exact penetration depth.
odr int CylinderPairClassify(float3 ca, float3 ua, float ha, float ra, float3 cb, float3 ub, float hb, float rb, out_(float3) axis, out_(float) depth)
{
	// Shared terms. 'tol' bounds the rounding error of the few products below (a generous multiple of float epsilon times the size of the problem).
	axis = float3(0, 0, 1);
	depth = 0;
	float3 d = cb - ca;
	float r_sum = ra + rb;
	float da = dot(d, ua);
	float3 cross_ab = cross(ua, ub);
	float k_sq = dot(cross_ab, cross_ab);
	float tol = 32.0f * 1.1920929e-7f * (length(d) + ha + hb + r_sum);

	// Exactly parallel axes. The Minkowski difference is a cylinder with the summed half lengths and radii,
	// so the depth is the smaller of the cap depth and the side depth.
	if (k_sq == 0)
	{
		// Separation along the axis or across it is exact
		float axial = ha + hb - abs(da);
		float3 d_perp = d - da * ua;
		float rho = length(d_perp);
		float radial = r_sum - rho;
		if (axial < -tol || radial < -tol)
			return CylinderPairSeparated;
		if (axial < 0 || radial < 0)
			return CylinderPairUnknown;

		// Use the shallower direction. Centres too close to fix its sign are left to GJK.
		if (axial <= radial)
		{
			if (abs(da) <= tol)
				return CylinderPairUnknown;

			axis = (da < 0 ? -1.0f : +1.0f) * ua;
			depth = axial;
			return CylinderPairContact;
		}
		if (rho <= tol)
			return CylinderPairUnknown;

		axis = d_perp / rho;
		depth = radial;
		return CylinderPairContact;
	}

	// The closest points of the two axis segments. They seed the candidate axes and choose between equally deep witness points.
	float2 t = ClosestPoint_SegmentToSegment(float4(ca, 0), float4(ua, 0), ha, float4(cb, 0), float4(ub, 0), hb);
	float3 pa = ca + t.x * ua;
	float3 pb = cb + t.y * ub;

	// Candidate penetration axes, one per kind of contact: side vs side (the common normal of the axes), a cap face vs anything (each cap normal),
	// a rim or cap pressed into a side (the direction perpendicular to one cylinder's axis with the smallest overlap), and the line between the closest points.
	// Zero vectors are skipped.
	float3 pab = pb - pa;
	float pab_len = length(pab);
	float3 candidates[6];
	candidates[0] = pab_len != 0 ? pab / pab_len : float3(0, 0, 0);
	candidates[1] = cross_ab / sqrt(k_sq);
	candidates[2] = ua;
	candidates[3] = ub;
	candidates[4] = CylinderPairSideAxis(ca, ua, ha, ra, cb, ub, pa, tol);
	candidates[5] = CylinderPairSideAxis(cb, ub, hb, rb, ca, ua, pb, tol);

	// Every candidate is a separating-axis test, and the overlap along the best one is an upper bound on the depth.
	// Each overlap is oriented so that it moves B away from A along the axis.
	float3 best_axis = float3(0, 0, 0);
	float best_overlap = 3.402823466e+38f;
	float best_dist = 0;
	for (int i = 0; i != 6; ++i)
	{
		// Skip degenerate candidates
		float3 n = candidates[i];
		if (dot(n, n) == 0)
			continue;

		float dn = dot(d, n);
		float overlap = CylinderPairSupport(ua, ha, ra, n) + CylinderPairSupport(ub, hb, rb, n) - abs(dn);
		if (overlap < -tol)
			return CylinderPairSeparated;
		if (overlap >= best_overlap)
			continue;

		best_axis = (dn < 0 ? -1.0f : +1.0f) * n;
		best_overlap = overlap;
		best_dist = abs(dn);
	}

	// Touching pairs, and axes whose direction from A to B is too close to call, are left to GJK
	if (best_overlap < 0 || best_dist <= tol)
		return CylinderPairUnknown;

	// The overlap is the exact depth when a point of one cylinder lies at least that far inside the other: no shorter translation can move
	// that point out, so no shorter translation can separate the cylinders. This holds even if 'best_axis' carries rounding error.
	float3 wa = CylinderPairSupportPoint(ca, ua, ha, ra, best_axis, pb, tol);
	float3 wb = CylinderPairSupportPoint(cb, ub, hb, rb, -best_axis, pa, tol);
	float room = max(CylinderPairInterior(cb, ub, hb, rb, wa), CylinderPairInterior(ca, ua, ha, ra, wb));
	if (room < best_overlap - tol)
		return CylinderPairUnknown;

	axis = best_axis;
	depth = best_overlap;
	return CylinderPairContact;
}

// Cylinder 'a' vs cylinder 'b'. Returns the contact with the axis from A toward B.
odr bool CylinderVsCylinder(
	in_(GpuShape) cyl_a, float4x4 a2w_,
	in_(GpuShape) cyl_b, float4x4 b2w_,
	in_(StructuredBuffer<float4>) verts,
	out_(GpuContact) out_contact,
	out_(int) out_gjk_iters, out_(int) out_epa_iters)
{
	// Shape frames include each shape's offset. The cylinder axis is the shape's Z axis.
	ContactClear(out_contact);
	out_gjk_iters = 0;
	out_epa_iters = 0;
	float4x4 a2w = mul(cyl_a.s2rb, a2w_);
	float4x4 b2w = mul(cyl_b.s2rb, b2w_);

	// Use the cheap result when there is one, otherwise GJK + EPA
	float3 axis;
	float depth;
	int result = CylinderPairClassify(a2w[3].xyz, a2w[2].xyz, cyl_a.data.x, cyl_a.data.y, b2w[3].xyz, b2w[2].xyz, cyl_b.data.x, cyl_b.data.y, axis, depth);
	switch (result)
	{
		case CylinderPairSeparated:
		{
			return false;
		}
		case CylinderPairContact:
		{
			// Exact touching must not append a zero-depth resolver contact.
			if (depth <= 0)
				return false;

			FindContactManifold(cyl_a, a2w, cyl_b, b2w, float4(axis, 0), depth, verts, out_contact);
			return true;
		}
		case CylinderPairUnknown:
		default:
		{
			return GjkCollide(cyl_a, a2w_, cyl_b, b2w_, verts, out_contact, out_gjk_iters, out_epa_iters);
		}
	}
}

// ---- Collision Dispatch ----
odr bool CollideShapes(
	in_(GpuShape) a, float4x4 a2w,
	in_(GpuShape) b, float4x4 b2w,
	in_(StructuredBuffer<float4>) verts,
	in_(StructuredBuffer<GpuPolytopeFace>) faces,
	in_(StructuredBuffer<GpuPolytopeEdge>) edges,
	out_(GpuContact) out_contact)
{
	// Canonicalise the pair so 'sb' has the higher shape type and can dispatch to the CPU-style HigherVsLower functions.
	GpuShape sa, sb;
	float4x4 wa, wb;
	bool swapped = a.type > b.type;
	if (swapped) { sa = b; sb = a; wa = b2w; wb = a2w; }
	else         { sa = a; sb = b; wa = a2w; wb = b2w; }

	int gjk_iters = 0;

	// sa.type <= sb.type is guaranteed
	bool hit = false;
	switch (sb.type)
	{
		case SHAPE_SPHERE:
		{
			switch (sa.type)
			{
				case SHAPE_SPHERE: hit = SphereVsSphere(sa, wa, sb, wb, out_contact); break;
			}
			break;
		}
		case SHAPE_BOX:
		{
			switch (sa.type)
			{
				case SHAPE_SPHERE: hit = BoxVsSphere(sb, wb, sa, wa, out_contact); break;
				case SHAPE_BOX:    hit = BoxVsBox(sa, wa, sb, wb, out_contact); break;
			}
			break;
		}
		case SHAPE_LINE:
		{
			switch (sa.type)
			{
				case SHAPE_SPHERE: hit = LineVsSphere(sb, wb, sa, wa, out_contact); break;
				case SHAPE_BOX:    hit = LineVsBox(sb, wb, sa, wa, out_contact); break;
				case SHAPE_LINE:   hit = LineVsLine(sa, wa, sb, wb, out_contact); break;
			}
			break;
		}
		case SHAPE_TRIANGLE:
		{
			switch (sa.type)
			{
				case SHAPE_SPHERE:   hit = ConvexVsSphere(sb, wb, sa, wa, verts, out_contact, gjk_iters); break;
				case SHAPE_BOX:      hit = TriangleVsBox(sb, wb, sa, wa, verts, out_contact); break;
				case SHAPE_LINE:     hit = TriangleVsLine(sb, wb, sa, wa, verts, out_contact); break;
				case SHAPE_TRIANGLE: hit = TriangleVsTriangle(sa, wa, sb, wb, verts, out_contact); break;
			}
			break;
		}
		case SHAPE_POLYTOPE:
		{
			switch (sa.type)
			{
				case SHAPE_SPHERE:   hit = ConvexVsSphere(sb, wb, sa, wa, verts, out_contact, gjk_iters); break;
				case SHAPE_BOX:      hit = PolytopeVsBox(sb, wb, sa, wa, verts, faces, edges, out_contact); break;
				case SHAPE_LINE:     hit = ConvexVsLine(sb, wb, sa, wa, verts, out_contact, gjk_iters); break;
				case SHAPE_TRIANGLE: hit = PolytopeVsTriangle(sb, wb, sa, wa, verts, faces, edges, out_contact); break;
				case SHAPE_POLYTOPE: hit = PolytopeVsPolytope(sa, wa, sb, wb, verts, faces, edges, out_contact); break;
			}
			break;
		}
		case SHAPE_CYLINDER:
		{
			// Flat-faced partners use the cylinder SAT. Sphere and line partners add their radius analytically to avoid EPA on their curved surfaces.
			// Cylinder vs cylinder uses cheap exact tests where they apply, otherwise GJK + EPA.
			int epa_iters = 0;
			switch (sa.type)
			{
				case SHAPE_SPHERE:   hit = ConvexVsSphere(sb, wb, sa, wa, verts, out_contact, gjk_iters); break;
				case SHAPE_BOX:      hit = CylinderVsBox(sb, wb, sa, wa, verts, out_contact); break;
				case SHAPE_LINE:     hit = ConvexVsLine(sb, wb, sa, wa, verts, out_contact, gjk_iters); break;
				case SHAPE_TRIANGLE: hit = CylinderVsTriangle(sb, wb, sa, wa, verts, out_contact); break;
				case SHAPE_POLYTOPE: hit = CylinderVsPolytope(sb, wb, sa, wa, verts, faces, edges, out_contact); break;
				case SHAPE_CYLINDER: hit = CylinderVsCylinder(sa, wa, sb, wb, verts, out_contact, gjk_iters, epa_iters); break;
			}
			break;
		}
	}

	// HigherVsLower functions return contact in canonical order. Flip back if the caller supplied lower-vs-higher.
	if (a.type < b.type && hit)
		ContactFlip(out_contact);

	return hit;
}

#ifdef __cplusplus
}
#endif
#endif
