//*********************************************
// Physics Engine
//  Copyright (C) Rylogic Ltd 2026
//*********************************************
// Deterministic CPU buoyancy sampler.
//
// This is the reference oracle for the GPU water pass (gpu_water.hlsl). Surface emission compiles the shared
// surface_sampling.hlsli implementation and uses the same per-sample weights, cull rules, and force terms, so the GPU
// kernels can be validated against it.
//
// Concept:
//  - Buoyancy is a SURFACE integral of water pressure. Each primitive's surface is covered by samples
//    (point, outward normal, area dA), and each wet sample feels the hydrostatic pressure at its depth
//    along its inward normal. A partly wet cell uses the mean depth of its wet part, so forces change
//    smoothly as cells cross the waterline. This needs no surface reconstruction (no CSG / seam / cap
//    clipping) and handles arbitrary overlapping, possibly non-convex composites.
//  - The vertical water column between each wet sample and the water surface has signed volume
//    -n.up * (depth * wet area). The columns sum to the submerged volume, so they carry the volume
//    terms: the wave's lateral pressure force, linear/angular volume damping, and the wet volume and
//    centre of buoyancy diagnostics.
//  - Quadratic form drag and tangential surface drag act on the same wet surface samples. The dry part of each cell feels
//    form drag from the still air. Zero-thickness triangles contribute only surface drag, not pressure or water-column terms.
//  - Overlap is deduplicated by sibling-cull: a surface sample lies on the union boundary iff its
//    exterior side is outside every OTHER primitive, so it is dropped if any other sibling contains the
//    slightly outward-offset point (or strictly contains the sample). This avoids counting
//    internal/embedded surfaces and correctly drops shared faces of abutting primitives. Coplanar
//    faces of overlapping primitives are kept only by the lowest-index primitive.
//  - Every sample carries its own area weight; reductions are weighted sums, never count x constant,
//    because different primitives have different sample densities.
//
// Water frame (no baked-in up direction):
//  The water surface is a height field along the frame's "up" axis, NOT necessarily world Z.
//  All wet/dry tests, the pressure force, and the drag velocity are expressed against a
//  WaterFrame {up, t0, t1, ref}; world-Z flat water is just the special case up=+Z,t0=+X,t1=+Y.
//  The water's gravity (SamplerConfig::m_gravity) acts along -up. The gravity that moves the body
//  plays no part in the water forces.
//
// The water surface is supplied as a template parameter so this header does not depend on the
// physics engine, and so other water frames can be plugged in for tests. A water field
// type must provide:
//    float Height(v2 uv) const;                         // signed height along 'up' at planar coords (u,v), relative to 'ref'
//    v2    Slope(v2 uv) const;                          // surface slope (dh/du, dh/dv) at planar coords (u,v)
//    v4    PressureGradient(v2 uv, float gravity) const;// dimensionless dynamic pressure gradient (-a_fluid/g) along (t0, t1, up)
//    v4    Velocity(v4 pos_ws) const;                   // world-space fluid velocity (w = 0)
#pragma once
#include <vector>
#include <cstdint>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <algorithm>
#include <bit>
#include "pr/collision/shape.h"
#include "pr/collision/shape_box.h"
#include "pr/collision/shape_sphere.h"
#include "pr/collision/shape_line.h"
#include "pr/collision/shape_triangle.h"
#include "pr/collision/shape_polytope.h"
#include "pr/collision/shape_cylinder.h"
#include "pr/collision/shape_array.h"
#include "pr/physics/surface/surface_sampling.h"
#include "pr/physics/buoyancy/buoyancy_primitives.h"

namespace pr::physics::buoyancy
{
	// Tunable fluid parameters used by the sampler. Mirrors the runtime WaterConfig fields
	// the sampler cares about, but kept independent so this header has no engine dependency.
	struct SamplerConfig
	{
		float m_fluid_density = 1000.0f;            // kg/m^3
		float m_gravity = 9.81f;                    // magnitude of the gravity acting on the water, along -up (m/s^2); must be positive
		float m_linear_drag_time_constant_s = 0.0f; // translational water-column drag e-fold time; <= 0 disables it
		float m_angular_drag_time_constant_s = 0.0f; // rotational water-column drag e-fold time; <= 0 disables it
		float m_quadratic_drag_coefficient = 0.0f;  // form-drag Cd; <= 0 disables quadratic drag
		float m_tangential_drag_coefficient = 0.0f; // surface-shear Ct; <= 0 disables tangential drag
		float m_air_density = 0.0f;                 // kg/m^3; form drag on the dry part of each cell; <= 0 disables air drag
		float m_added_mass_coefficient = 0.0f;      // Ca; the wave force becomes the Morison inertia force (1 + Ca)*rho*dV*a_fluid

		// How the hull's surface is covered with cells, in shape-local units (see BuildHullSurfacePlans).
		surface::SamplePolicy m_surface = surface::SamplePolicy::Fixed(DefaultSurfaceSpacing);
	};

	// Rigid-body kinematics needed to place samples in world space and evaluate point velocities.
	struct BodyState
	{
		m4x4 m_o2w = m4x4::Identity();   // collision-shape root -> world
		v4 m_centre_of_mass_os = v4::Zero(); // centre of mass relative to the collision-shape root
		v4 m_vel_lin_ws = v4::Zero();    // linear velocity of the centre of mass (w = 0)
		v4 m_omega_ws = v4::Zero();      // angular velocity (w = 0)
	};

	// Water frame. 'up' is the direction opposite to the water's gravity; (t0,t1) span the
	// plane perpendicular to 'up'; 'ref' is a point on the still-water surface. The height field is
	// parameterised over (t0,t1) and measured along 'up'.
	struct WaterFrame
	{
		v4 m_up = v4::ZAxis();
		v4 m_t0 = v4::XAxis();
		v4 m_t1 = v4::YAxis();
		v4 m_ref = v4::Origin();

		// Build a frame from a unit 'up' direction. The tangents are arbitrary but orthonormal.
		static WaterFrame FromUp(v4 up, v4 ref)
		{
			// Complete an orthonormal basis around 'up'.
			auto frame = WaterFrame{};
			frame.m_ref = ref.w1();
			frame.m_up = up.w0();
			frame.m_t0 = Normalise(Perpendicular(frame.m_up));
			frame.m_t1 = Cross(frame.m_up, frame.m_t0);
			return frame;
		}
	};

	// Aggregated buoyancy + drag result for a hull (one rigid body's collision shape).
	struct HullResult
	{
		bool m_valid = false;             // true when any submerged volume was sampled
		float m_volume_m3 = 0.0f;         // submerged union volume, summed from the water columns (diagnostic)
		v4 m_centre_buoyancy_ws = v4::Zero();
		v4 m_buoyancy_force_ws = v4::Zero();
		v4 m_buoyancy_torque_ws = v4::Zero();
		v4 m_drag_force_ws = v4::Zero();
		v4 m_drag_torque_ws = v4::Zero();
	};

	// Classification of a single sample emitted during SampleHull, recorded only when a debug
	// collector is supplied. Mirrors the exact cull/wet branches so a visualiser can render the
	// real sampler decisions rather than an independent re-derivation.
	enum class ESampleKind
	{
		SurfaceActive,   // surface sample on the wetted union boundary, contributes buoyancy and drag
		SurfaceDry,      // surface sample above the water surface
		SurfaceCulled,   // surface sample interior to another primitive (not on the union boundary)
	};

	// One recorded sample for debug visualisation: world-space position, world-space outward
	// normal, owning primitive index and classification.
	struct SampleDebugRecord
	{
		v4 m_pos_ws = v4::Origin();
		v4 m_normal_ws = v4::Zero();
		int m_prim_index = 0;
		ESampleKind m_kind = ESampleKind::SurfaceDry;
	};

	// Optional out-parameter collector for SampleHull. When passed, every sample's classification is
	// recorded and per-primitive accepted buoyancy partials are accumulated, so a visualiser can draw
	// the sample cloud and per-primitive force arrows. Data-only: no render/LDraw dependencies here.
	struct SampleDebug
	{
		std::vector<SampleDebugRecord> m_samples;   // every classified surface sample
		std::vector<v4> m_prim_buoy_force_ws;       // per-primitive accepted buoyancy force
		std::vector<v4> m_prim_wet_moment_ws;       // per-primitive sum(column_centroid_ws * dV) over wet samples
		std::vector<float> m_prim_wet_volume;       // per-primitive signed water-column volume

		// Clear the sample list and (re)size the per-primitive accumulators for a fresh hull pass.
		void Reset(size_t prim_count)
		{
			m_samples.clear();
			m_prim_buoy_force_ws.assign(prim_count, v4::Zero());
			m_prim_wet_moment_ws.assign(prim_count, v4::Zero());
			m_prim_wet_volume.assign(prim_count, 0.0f);
		}

		// World-space wet centroid of a primitive (moment / volume), or the origin when fully dry.
		v4 PrimWetCentre(size_t k) const
		{
			return (k < m_prim_wet_volume.size() && m_prim_wet_volume[k] > 0.0f)
				? (m_prim_wet_moment_ws[k] / m_prim_wet_volume[k]).w1()
				: v4::Origin();
		}
	};

	//
	// Inside tests (shape-local space). 'eps' is a small slack so boundary samples register.
	//

	// Return true if 'p_local' is inside (or within 'eps' of) the convex primitive.
	inline bool ContainsLocal(collision::Shape const& shape, v4 p_local, float eps)
	{
		using namespace collision;
		switch (shape.m_type)
		{
			case EShape::Box:
			{
				auto const& box = shape_cast<ShapeBox>(shape);
				return
					std::abs(p_local.x) <= box.m_radius.x + eps &&
					std::abs(p_local.y) <= box.m_radius.y + eps &&
					std::abs(p_local.z) <= box.m_radius.z + eps;
			}
			case EShape::Sphere:
			{
				auto const& sph = shape_cast<ShapeSphere>(shape);
				auto const r = sph.m_radius + eps;
				return LengthSq(p_local.w0()) <= r * r;
			}
			case EShape::Line:
			{
				// Inside a capsule means within 'radius' of the nearest point on its Z-axis segment.
				auto const& line = shape_cast<ShapeLine>(shape);
				auto const z = std::clamp(p_local.z, -line.m_hlength, line.m_hlength);
				auto const d = v4{ p_local.x, p_local.y, p_local.z - z, 0.0f };
				auto const r = line.m_radius + eps;
				return LengthSq(d) <= r * r;
			}
			case EShape::Cylinder:
			{
				// Inside a flat-ended cylinder means within the cap slab and within 'radius' of the Z axis.
				auto const& cyl = shape_cast<ShapeCylinder>(shape);
				auto const r = cyl.m_radius + eps;
				return std::abs(p_local.z) <= cyl.m_hlength + eps && Sqr(p_local.x) + Sqr(p_local.y) <= r * r;
			}
			case EShape::Polytope:
			{
				// Convex hull with outward face planes: inside iff on the negative side of every plane.
				auto const& poly = shape_cast<ShapePolytope>(shape);
				for (int f = 0; f != poly.m_face_count; ++f)
				{
					if (Distance(poly.face(f).m_plane, p_local.w1()) > eps)
						return false;
				}
				return poly.m_face_count != 0;
			}
			case EShape::Triangle:
			{
				// Zero-volume: never "contains" a point for sibling-cull purposes.
				return false;
			}
			default:
			{
				return false;
			}
		}
	}

	//
	// Helpers
	//

	// Collect the convex primitive children of a hull. A non-Array shape is treated as a single
	// primitive. The primitive index is the child order (the sibling-cull priority).
	inline std::vector<collision::Shape const*> CollectPrimitives(collision::Shape const& hull)
	{
		using namespace collision;
		auto prims = std::vector<Shape const*>{};
		if (hull.m_type == EShape::Array)
		{
			auto const& arr = shape_cast<ShapeArray>(hull);
			for (Shape const* s = arr.begin(), *e = arr.end(); s != e; s = next(s))
				prims.push_back(s);
		}
		else
		{
			prims.push_back(&hull);
		}
		return prims;
	}

	// Return the scale-relative slack used by the sibling inside tests of a hull, so boundary samples register without leaking.
	inline float HullInsideSlack(collision::Shape const& hull, float scale = 1.0f)
	{
		auto const bbox = collision::CalcBBox(hull);
		return std::max(1e-6f / scale, MaxElement(bbox.m_radius.w0()) * 1e-5f);
	}

	// Return a COM-root space box that holds every surface sample that 'prim' can hide in the sibling cull (see IsCulledBySibling).
	// 'eps' is the hull's inside-test slack. The per-sample test can skip 'prim' for any sample outside this box.
	inline BBox SiblingCullReach(collision::Shape const& prim, float eps)
	{
		using namespace collision;
		switch (prim.m_type)
		{
			case EShape::Box:
			case EShape::Sphere:
			case EShape::Line:
			case EShape::Cylinder:
			{
				// These shapes accept only points within their shape-space box grown by the test slack. The probe point is 'eps' from the
				// sample and its slack is at most '2 eps', so a box grown by '3 eps' holds every hidden sample. One more 'eps' covers rounding.
				auto bbox = CalcBBox(prim);
				bbox.m_radius += v4{4 * eps, 4 * eps, 4 * eps, 0};
				return prim.m_s2r * bbox;
			}
			case EShape::Polytope:
			{
				// Offset face planes reach beyond the grown box near sharp corners, so polytopes are always tested.
				return BBox::Infinity();
			}
			default:
			{
				// ContainsLocal never accepts a point for other shape types.
				return BBox::Reset();
			}
		}
	}

	// Return true if a sibling of primitive 'k' hides the COM-root surface point 'p_root' (outward normal 'n_root') from the union
	// boundary of the hull. 'r2s' maps COM-root space into each primitive's shape space. A surface sample is on the union boundary iff
	// its exterior side is outside every OTHER primitive, so it is hidden if any other sibling contains the slightly-outward point or
	// strictly contains the sample itself. The outward point is 'eps' outside a coplanar sibling face, so lower-index siblings use a
	// wider slack: coplanar faces are then kept by exactly one primitive (the lowest index) rather than by all or none.
	// 'reach' holds one COM-root box per primitive that contains every sample the primitive can hide (see SiblingCullReach).
	// Larger boxes, such as BBox::Infinity(), give the same result at a higher cost.
	inline bool IsCulledBySibling(std::vector<collision::Shape const*> const& prims, std::vector<m4x4> const& r2s, std::vector<BBox> const& reach, size_t k, v4 p_root, v4 n_root, float eps)
	{
		auto const probe_root = p_root + n_root * eps;
		for (size_t j = 0; j != prims.size(); ++j)
		{
			// Skip the primitive itself, and siblings too far away to hide the sample.
			if (j == k || !IsWithin(reach[j], p_root))
				continue;

			if (ContainsLocal(*prims[j], r2s[j] * probe_root, j < k ? 2.0f * eps : 0.5f * eps) ||
				ContainsLocal(*prims[j], r2s[j] * p_root, -eps))
				return true;
		}
		return false;
	}

	// The surface plan of one primitive of a hull, classified by the sibling cull. 'm_plan' holds the patches with at least one sample on
	// the hull's union boundary, and bit i of 'm_visible' (word i/32, bit i%32) is set when sample i of 'm_plan' is on that boundary.
	// 'm_hidden' holds the patches that siblings hide completely; they never contribute and are kept only for debug visualisation.
	struct HullPrimitivePlan
	{
		surface::Plan m_plan;
		surface::Plan m_hidden;
		std::vector<uint32_t> m_visible;

		// True when sample 'i' of 'm_plan' is on the hull's union boundary.
		bool IsVisible(uint32_t i) const
		{
			return (m_visible[i / 32] >> (i % 32)) & 1;
		}
	};

	namespace impl
	{
		// Partition box faces where another solid can hide pressure samples. Contact sampling still uses the original edge nodes.
		inline surface::Plan BoxPressurePlan(surface::Plan const& source, std::vector<collision::Shape const*> const& prims, size_t k, m4x4 const& root_to_box, float eps)
		{
			// Work in the box frame, so a rigid rotation of the whole compound cannot change the cuts.
			// The projected bounds are exact for aligned boxes. Curved and oblique surfaces still need the point test.
			auto plan = surface::Plan{};
			auto us = std::vector<float>{};
			auto vs = std::vector<float>{};
			for (auto face : source.m_patches)
			{
				// Box patches run from the negative to the positive extent along two successive local axes.
				auto const axis = face.m_normal.x != 0 ? 0 : face.m_normal.y != 0 ? 1 : 2;
				auto const u = (axis + 1) % 3;
				auto const v = (axis + 2) % 3;
				us.assign({0, face.m_u[u]});
				vs.assign({0, face.m_v[v]});
				auto touched = false;
				for (size_t j = 0; j != prims.size(); ++j)
				{
					// Zero-area contacts can hide edge nodes too, but they must not remove any face area.
					if (j == k)
						continue;

					// Express the sibling bounds relative to the low corner of the face.
					auto const box = (root_to_box * prims[j]->m_s2r) * collision::CalcBBox(*prims[j]);
					auto const lo = box.m_centre - face.m_origin - box.m_radius;
					auto const hi = box.m_centre - face.m_origin + box.m_radius;
					auto const slack = 4 * eps; // Match the outward probe and rounding allowance in SiblingCullReach.
					if (lo[axis] > slack || hi[axis] < -slack || hi[u] < -slack || lo[u] > face.m_u[u] + slack || hi[v] < -slack || lo[v] > face.m_v[v] + slack)
						continue;

					// Preserve the actual width of a narrow overlap rather than assigning it a whole grid column.
					touched = true;
					for (auto edge : {lo, hi})
					{
						// Endpoints already belong to the face.
						if (edge[u] > eps && edge[u] < face.m_u[u] - eps)
							us.push_back(edge[u]);

						if (edge[v] > eps && edge[v] < face.m_v[v] - eps)
							vs.push_back(edge[v]);
					}
				}
				if (!touched)
				{
					// Leave isolated faces at the requested resolution.
					surface::impl::Append(plan, face);
					continue;
				}

				// Adjacent parts often share a boundary. Merge cuts within the same tolerance used for visibility.
				auto order = [eps](std::vector<float>& cuts)
				{
					// Compare each cut to the last retained one to avoid accumulating small gaps.
					std::ranges::sort(cuts);
					size_t n = 1;
					for (size_t i = 1; i != cuts.size(); ++i)
					{
						// Keep both outer edges even on a face narrower than the tolerance.
						if (cuts[i] - cuts[n-1] > eps || i + 1 == cuts.size())
							cuts[n++] = cuts[i];
					}
					cuts.resize(n);
				};
				order(us);
				order(vs);

				// Use the existing centroid rows. Each rectangle retains at least the original grid density, and no sample sits on a cut.
				for (size_t a = 1; a != us.size(); ++a)
				{
					// Subdivide the strip along its first axis.
					auto const width = us[a] - us[a-1];
					auto const nu = surface::impl::Divisions(width, double(face.m_u[u]) / face.m_nu);
					auto const du = width / nu;
					for (size_t b = 1; b != vs.size(); ++b)
					{
						// Store a uniform run of cell centres rather than individual points.
						auto const height = vs[b] - vs[b-1];
						auto const nv = surface::impl::Divisions(height, double(face.m_v[v]) / face.m_nv);
						auto const dv = height / nv;
						if (nu > (surface::MaxSampleCount - plan.m_count) / nv || du * dv < std::numeric_limits<float>::min())
							throw std::runtime_error("Box pressure grid is not representable");

						// All cells in this rectangle carry the same area.
						auto row = face;
						row.m_kind = 7;
						row.m_nu = 1;
						row.m_nv = nv;
						row.m_v[v] = dv;
						row.m_measure = du * dv;
						row.m_origin[v] += vs[b-1] + 0.5f * dv;
						for (auto i = 0u; i != nu; ++i)
						{
							// Row ordinals are contiguous across the face.
							row.m_origin[u] = face.m_origin[u] + us[a-1] + (i + 0.5f) * du;
							plan.m_count += nv;
							row.m_sample_end = plan.m_count;
							plan.m_patches.push_back(row);
						}
					}
				}
			}
			return plan;
		}

		// Build the plans of 'prims' from one request and classify every sample with the sibling cull (see BuildHullSurfacePlans).
		inline std::vector<HullPrimitivePlan> ClassifyHullSurfacePlans(std::vector<collision::Shape const*> const& prims, std::vector<m4x4> const& r2s, std::vector<BBox> const& reach, float eps, surface::SampleRequest const& request)
		{
			auto plans = std::vector<HullPrimitivePlan>(prims.size());
			for (size_t k = 0; k != prims.size(); ++k)
			{
				// Classify every sample with the sibling cull. A single primitive has no siblings, so all of its samples are visible.
				auto full = surface::BuildPlan(*prims[k], request);
				if (prims.size() != 1 && prims[k]->m_type == collision::EShape::Box)
					full = BoxPressurePlan(full, prims, k, r2s[k], eps);

				// Assign visible ordinals only after the face boundaries are fixed.
				auto& out = plans[k];
				auto visible = std::vector<bool>{};
				auto begin = 0u;
				for (auto patch : full.m_patches)
				{
					// A node on a seam can be hidden by the neighbouring solid even when its share of the face is exposed.
					// For compound polytope faces, classify and load each strip cell at its area centroid instead. Contact plans retain their edge nodes.
					auto count = patch.m_sample_end - begin;
					begin = patch.m_sample_end;
					if (prims.size() != 1 && prims[k]->m_type == collision::EShape::Polytope && patch.m_kind == 1)
					{
						// Width varies as 1 - taper*u. Its first moment divided by its integral gives the centroid along the strip.
						// Equal fractions of the width give equal areas and evenly spaced centroids across it, including at a triangular tip.
						auto const t = patch.m_taper;
						auto const u = (3.0f - 2.0f*t) / (6.0f - 3.0f*t);
						count = patch.m_nv;
						patch.m_kind = 7;
						patch.m_v *= (1.0f - t*u) / count;
						patch.m_origin += patch.m_u * u + patch.m_v * 0.5f;
						patch.m_measure *= (1.0f - 0.5f*t) / count;
					}

					// Patches that siblings hide completely move to 'm_hidden' and give up their ordinals.
					auto const first = visible.size();
					auto classify = [&]()
					{
						// Replace this row's visibility bits when refining a partially covered face.
						visible.resize(first);
						auto hidden = 0u;
						for (uint32_t i = 0; i != count; ++i)
						{
							// Test the outward side in the common hull frame.
							auto const sample = surface::EmitSurfaceSample(patch, i);
							auto const p_root = prims[k]->m_s2r * sample.m_pos_local;
							auto const n_root = Normalise((prims[k]->m_s2r * sample.m_normal_local).w0(), v4::Zero());
							auto const culled = prims.size() != 1 && IsCulledBySibling(prims, r2s, reach, k, p_root, n_root, eps);
							visible.push_back(!culled);
							hidden += culled ? 1 : 0;
						}
						return hidden;
					};
					auto hidden = classify();
					if (patch.m_kind == 7 && hidden != 0 && hidden != count)
					{
						// A sibling cuts across this row. Halve the width error at the cut by using both half-cell centres.
						if (count > (surface::MaxSampleCount - out.m_plan.m_count - out.m_hidden.m_count) / 2)
							throw std::runtime_error("Refined pressure row exceeds the surface sample limit");

						// Each half carries half the original area.
						patch.m_origin -= patch.m_v * 0.25f;
						patch.m_v *= 0.5f;
						patch.m_measure *= 0.5f;
						count *= 2;
						hidden = classify();
					}
					if (count > surface::MaxSampleCount - out.m_plan.m_count - out.m_hidden.m_count)
						throw std::runtime_error("Pressure plan exceeds the surface sample limit");

					auto& dst = hidden == count ? out.m_hidden : out.m_plan;
					if (hidden == count)
						visible.resize(first);

					dst.m_patches.push_back(patch);
					dst.m_count += count;
					dst.m_patches.back().m_sample_end = dst.m_count;
				}

				// Pack the per-sample classification into the bit mask.
				out.m_visible.assign((visible.size() + 31) / 32, 0u);
				for (size_t i = 0; i != visible.size(); ++i)
					out.m_visible[i / 32] |= visible[i] ? 1u << (i % 32) : 0u;
			}
			return plans;
		}
	}

	// Build the surface plans of every primitive of a hull, classified by the sibling cull (see HullPrimitivePlan). Every primitive uses the request
	// 'policy.Request(surface::BodyExtent(hull), scale)', so all primitives share a request based on the physical hull size. When the hull has fewer
	// than MinSurfaceSamplesPerHull visible samples, every spacing of the request, including its limits, is reduced until it has enough; this
	// refinement may go below the policy's minimum spacing. Compound polytope faces and box faces touching siblings use cell centroids.
	// Samples are fixed in the hull's own frame, so the cull depends only on the shape.
	// Callers that cache shapes run it once rather than for every sample on every step. The GPU pass and the CPU oracle both use these plans.
	inline std::vector<HullPrimitivePlan> BuildHullSurfacePlans(collision::Shape const& hull, surface::SamplePolicy const& policy, float scale = 1.0f)
	{
		// Shape-space transforms, reach boxes, and the inside-test slack for the sibling cull.
		auto const prims = CollectPrimitives(hull);
		auto const eps = HullInsideSlack(hull, scale);
		auto r2s = std::vector<m4x4>(prims.size());
		auto reach = std::vector<BBox>(prims.size());
		for (size_t k = 0; k != prims.size(); ++k)
		{
			// Each primitive's frame and reach are fixed for every classification of this hull.
			r2s[k] = InvertOrthonormal(prims[k]->m_s2r);
			reach[k] = SiblingCullReach(*prims[k], eps);
		}

		// Most hulls already have enough samples at the requested spacing.
		auto request = policy.Request(surface::BodyExtent(hull), scale);
		auto plans = impl::ClassifyHullSurfacePlans(prims, r2s, reach, eps, request);
		auto const visible_count = [&]
		{
			// Count the set mask bits of every primitive.
			auto count = 0u;
			for (auto const& plan : plans)
			{
				for (auto word : plan.m_visible)
					count += static_cast<uint32_t>(std::popcount(word));
			}
			return count;
		};

		// The sample count grows about as 1/spacing^2, so scale every spacing by sqrt(count / minimum) and rebuild. Grid boundary nodes make
		// the count grow more slowly than that for coarse grids, so repeat until the minimum is met; this takes a few iterations at most.
		// The limits are scaled too, so the refinement is not stopped by the policy's minimum spacing.
		// A hull without visible area (zero-size primitives) has no pressure to resolve and cannot be refined.
		auto const has_area = std::ranges::any_of(plans, [](HullPrimitivePlan const& plan)
		{
			// Any visible patch with area can be refined.
			return std::ranges::any_of(plan.m_plan.m_patches, [](surface::SurfacePatch const& patch) { return patch.m_measure > 0.0f; });
		});
		for (auto count = visible_count(); has_area && count < MinSurfaceSamplesPerHull; count = visible_count())
		{
			// Refine the spacing in proportion to the shortfall.
			request = request.Scaled(static_cast<float>(std::sqrt(static_cast<double>(std::max(count, 1u)) / MinSurfaceSamplesPerHull)));
			plans = impl::ClassifyHullSurfacePlans(prims, r2s, reach, eps, request);
		}
		return plans;
	}

	//
	// Top-level sampler
	//

	// Sample buoyancy + drag for a hull. 'water' is any type satisfying the water-field concept
	// documented at the top of this file. Returns aggregated world-space force/torque + diagnostics.
	// When 'debug' is non-null, every sample's classification and the per-primitive accepted buoyancy
	// partials are recorded for visualisation; the physical result is unchanged whether debug is set or not.
	template <typename TWater>
	inline HullResult SampleHull(
		collision::Shape const& hull,
		BodyState const& body,
		WaterFrame const& frame,
		TWater const& water,
		SamplerConfig const& cfg,
		SampleDebug* debug = nullptr)
	{
		using namespace collision;

		// Validate the resolution and the water's gravity before doing any work.
		cfg.m_surface.Validate();
		if (!std::isfinite(cfg.m_gravity) || cfg.m_gravity <= 0.0f)
			throw std::invalid_argument("Water gravity must be finite and positive");

		auto result = HullResult{};

		auto const prims = CollectPrimitives(hull);
		if (debug)
			debug->Reset(prims.size());

		if (prims.empty())
			return result;

		auto const g_mag = cfg.m_gravity;

		// Pre-compute the per-primitive shape-local -> COM-root transforms and the cull-classified surface plans.
		auto s2r = std::vector<m4x4>(prims.size());
		for (size_t k = 0; k != prims.size(); ++k)
			s2r[k] = prims[k]->m_s2r;

		auto const surface_plans = BuildHullSurfacePlans(hull, cfg.m_surface);

		// Record the samples of fully hidden patches for visualisation; they never contribute.
		if (debug)
		{
			for (size_t k = 0; k != prims.size(); ++k)
			{
				// Emit each hidden sample in world space.
				auto const& hidden = surface_plans[k].m_hidden;
				for (uint32_t i = 0; i != hidden.m_count; ++i)
				{
					auto const sample = surface::EmitSurfaceSample(hidden, i);
					auto const p_root = s2r[k] * sample.m_pos_local;
					auto const n_root = Normalise((s2r[k] * sample.m_normal_local).w0(), v4::Zero());
					debug->m_samples.push_back({ (body.m_o2w * p_root).w1(), Normalise((body.m_o2w * n_root).w0(), v4::Zero()), static_cast<int>(k), ESampleKind::SurfaceCulled });
				}
			}
		}

		auto const up = frame.m_up;
		auto const t0 = frame.m_t0;
		auto const t1 = frame.m_t1;
		auto const ref = frame.m_ref;
		auto const com_ws = body.m_o2w * body.m_centre_of_mass_os.w1();
		auto const rho_g = cfg.m_fluid_density * g_mag;
		auto const ca = cfg.m_added_mass_coefficient;

		auto wet_volume = 0.0f;
		auto wet_moment = v4::Zero();
		auto buoy_force = v4::Zero();
		auto buoy_torque = v4::Zero();
		auto drag_force = v4::Zero();
		auto drag_torque = v4::Zero();
		auto const c_linear = cfg.m_linear_drag_time_constant_s > 0.0f ? cfg.m_fluid_density / cfg.m_linear_drag_time_constant_s : 0.0f;
		auto const c_angular = cfg.m_angular_drag_time_constant_s > 0.0f ? cfg.m_fluid_density / cfg.m_angular_drag_time_constant_s : 0.0f;
		auto const w_horizontal = body.m_omega_ws - Dot3(body.m_omega_ws, up) * up;

		// Integrate pressure, water-column terms, and drag over the wetted union boundary,
		// deduplicated by the any-other-sibling exterior-side rule.
		for (size_t k = 0; k != prims.size(); ++k)
		{
			// Only closed primitives displace water. A triangle is a drag surface, not a boundary enclosing a water column.
			auto displaces_water = true;
			switch (prims[k]->m_type)
			{
				case EShape::Box:
				case EShape::Sphere:
				case EShape::Line:
				case EShape::Cylinder:
				case EShape::Polytope:
				{
					// These primitives enclose the volume integrated by the surface pressure.
					break;
				}
				case EShape::Triangle:
				{
					// Keep its surface area for drag without creating a fictitious signed volume.
					displaces_water = false;
					break;
				}
				default:
				{
					// Primitive collection must not admit an unsupported shape.
					throw std::invalid_argument("Unsupported buoyancy primitive");
				}
			}
			auto const& plan = surface_plans[k].m_plan;
			for (uint32_t i = 0; i != plan.m_count; ++i)
			{
				auto const sample = surface::EmitSurfaceSample(plan, i);
				auto const p_root = s2r[k] * sample.m_pos_local;
				auto const n_root = Normalise((s2r[k] * sample.m_normal_local).w0(), v4::Zero());

				// Samples hidden by a sibling are not on the union boundary (see HullPrimitivePlan).
				if (!surface_plans[k].IsVisible(i))
				{
					if (debug)
						debug->m_samples.push_back({ (body.m_o2w * p_root).w1(), Normalise((body.m_o2w * n_root).w0(), v4::Zero()), static_cast<int>(k), ESampleKind::SurfaceCulled });
					continue;
				}

				auto const sample_ws = body.m_o2w * p_root;
				auto const normal_ws = Normalise((body.m_o2w * n_root).w0(), v4::Zero());

				// Each sample stands for a surface cell, so forces act on the cell's submerged area. This keeps the forces
				// continuous as the body moves or rotates, even when the wetted region is smaller than one cell.
				auto const uv = v2{Dot3(sample_ws - ref, t0), Dot3(sample_ws - ref, t1)};
				auto const signed_height = Dot3(sample_ws - ref, up);
				auto const n_up = Dot3(normal_ws, up);
				auto const cell_height = SurfaceCellHeight(sample.m_darea, n_up);
				auto const h = water.Height(uv);
				auto const wet_fraction = CellWetFraction(signed_height, h, cell_height);
				auto const wet_weight = sample.m_darea * wet_fraction;
				auto const r = sample_ws - com_ws;
				auto const v_point = body.m_vel_lin_ws + Cross(body.m_omega_ws, r);

				// Air form drag on the dry part of the cell, using the water's windward model relative to still air.
				auto const dry_weight = sample.m_darea - wet_weight;
				auto const v_n_air = Dot3(v_point, normal_ws);
				if (cfg.m_quadratic_drag_coefficient > 0.0f && cfg.m_air_density > 0.0f && dry_weight > 0.0f && v_n_air > 0.0f)
				{
					auto const dF_air = (-0.5f * cfg.m_air_density * cfg.m_quadratic_drag_coefficient * dry_weight * v_n_air * v_n_air) * normal_ws;
					drag_force += dF_air;
					drag_torque += Cross(r, dF_air);
				}

				if (wet_weight <= 0.0f)
				{
					if (debug)
						debug->m_samples.push_back({ sample_ws.w1(), normal_ws, static_cast<int>(k), ESampleKind::SurfaceDry });
					continue; // dry
				}

				// Hydrostatic pressure acts along the inward normal on the wet part of the cell. A partly wet cell spans depths
				// (depth +/- cell_height/2), so its wet part has mean depth (depth + cell_height/2)/2.
				auto const depth = h - signed_height;
				auto const wet_depth = wet_fraction < 1.0f ? 0.5f * (depth + 0.5f * cell_height) : depth;
				auto const depth_area = displaces_water ? wet_weight * wet_depth : 0.0f;

				// The vertical water column between the sample and the surface has signed volume -n.up * depth_area.
				// The columns sum to the wet volume, so they carry the volume terms.
				auto const dvol = -n_up * depth_area;
				auto const r_col = r + (0.5f * wet_depth) * up;
				auto const grad = water.PressureGradient(uv, g_mag);
				auto const grad_ws = grad.x * t0 + grad.y * t1 + grad.z * up;
				auto const grad_up = Dot3(grad_ws, up);

				// The vertical pressure force comes from the sampled normals, scaled by the wave's vertical acceleration.
				// The horizontal force comes from the columns: the Froude-Krylov force (1 + Ca) * grad on each column's volume.
				// The torque uses only the sampled pressure, which acts along the normals (see CSBuoyancySurfaceSamples in gpu_water.hlsl).
				auto const dF_pressure = -(rho_g * (1.0f - (1.0f + ca) * grad_up) * depth_area) * normal_ws;
				auto const grad_lat = grad_ws - grad_up * up;
				auto const dF_lateral = -(rho_g * dvol * (1.0f + ca)) * grad_lat;
				auto const dF_buoy = Dot3(dF_pressure, up) * up + dF_lateral;
				buoy_force += dF_buoy;
				buoy_torque += Cross(r, dF_pressure);
				wet_volume += dvol;
				wet_moment += (com_ws + r_col).w0() * dvol;

				// Volume damping of the column. Translation is resisted relative to the water; rotation uses the column's
				// exact second moment.
				auto const water_velocity = water.Velocity(sample_ws);
				if (c_linear > 0.0f || c_angular > 0.0f)
				{
					auto const d_lin = c_linear * dvol;
					auto const d_ang = c_angular * dvol;
					auto const f_lin = -d_lin * (body.m_vel_lin_ws - water_velocity);
					auto const f_ang = -d_ang * Cross(body.m_omega_ws, r_col);
					auto const t_ang = Cross(r_col, f_ang) - (d_ang * wet_depth * wet_depth / 12.0f) * w_horizontal;
					drag_force += f_lin + f_ang;
					drag_torque += Cross(r_col, f_lin) + t_ang;
				}

				// Quadratic form drag acts only on faces moving outward into the fluid.
				auto const v_rel = v_point - water_velocity;
				auto const v_n = Dot3(v_rel, normal_ws);
				auto dF = v4::Zero();
				if (cfg.m_quadratic_drag_coefficient > 0.0f && v_n > 0.0f)
					dF += (-0.5f * cfg.m_fluid_density * cfg.m_quadratic_drag_coefficient * wet_weight * v_n * v_n) * normal_ws;

				// Tangential drag opposes the complete in-plane relative velocity. The |v_t| * v_t
				// form is quadratic in speed while remaining continuous through zero.
				if (cfg.m_tangential_drag_coefficient > 0.0f)
				{
					auto const v_t = v_rel - v_n * normal_ws;
					auto const speed_t = Length(v_t);
					dF += (-0.5f * cfg.m_fluid_density * cfg.m_tangential_drag_coefficient * wet_weight * speed_t) * v_t;
				}

				drag_force += dF;
				drag_torque += Cross(r, dF);

				if (debug)
				{
					debug->m_samples.push_back({ sample_ws.w1(), normal_ws, static_cast<int>(k), ESampleKind::SurfaceActive });
					debug->m_prim_buoy_force_ws[k] += dF_buoy;
					debug->m_prim_wet_moment_ws[k] += (com_ws + r_col).w0() * dvol;
					debug->m_prim_wet_volume[k] += dvol;
				}
			}
		}

		result.m_valid = wet_volume > 0.0f;
		result.m_volume_m3 = wet_volume;
		result.m_centre_buoyancy_ws = result.m_valid ? (wet_moment / wet_volume).w1() : v4::Zero();
		result.m_buoyancy_force_ws = buoy_force.w0();
		result.m_buoyancy_torque_ws = buoy_torque.w0();
		result.m_drag_force_ws = drag_force.w0();
		result.m_drag_torque_ws = drag_torque.w0();
		return result;
	}
}
