//*********************************************
// Collision
//  Copyright (c) Rylogic Ltd 2026
//*********************************************
// Cylinder vs Cylinder collision detection.
//
// A few cheap exact tests settle most cylinder pairs. Poses they cannot settle fall back to GJK + EPA.
//   1. Exactly parallel axes: the Minkowski difference of the two cylinders is a cylinder with the summed half lengths and radii,
//      so the depth is the smaller of the cap depth and the side depth, and separation is exact.
//   2. Otherwise, the cylinders are projected onto a few candidate axes, one for each kind of contact: the line joining the closest
//      points of the axis segments, the common normal of the axes (side vs side), each cap normal (a cap face vs anything), and, for each
//      cylinder, the direction perpendicular to its axis with the smallest overlap (a rim or cap pressed into its side). Projecting onto any
//      direction is a valid separating-axis test, so a gap along any candidate proves separation.
//   3. The overlap along every axis is an upper bound on the depth. A point of one cylinder that lies inside the other is a lower bound:
//      no translation shorter than its distance to the other cylinder's surface can move it out. When a witness point (the deepest point
//      of either cylinder along the smallest-overlap candidate) lies at least that overlap inside the other cylinder, the bounds meet and
//      the overlap is the exact depth. The candidates have rounding errors, but the certificate only relies on the values computed for them.
// Rim vs rim contacts have no candidate axis and use GJK + EPA. The classifier reports touching cylinders with depth zero; collision dispatch requires
// positive penetration. Separation is only reported beyond a rounding tolerance, so any pose that is too close to call is left to GJK + EPA.
// The GPU implementation in physics/src/compute/collision.hlsli follows the same steps.
#pragma once
#include "pr/collision/forward.h"
#include "pr/collision/shape.h"
#include "pr/collision/shape_cylinder.h"
#include "pr/collision/support.h"
#include "pr/collision/col_gjk.h"

namespace pr::collision
{
	namespace cylinder_pair
	{
		// Outcome of 'Classify'
		enum class EResult
		{
			Unknown,   // No cheap test applies; use GJK + EPA
			Separated, // The cylinders are proven apart
			Contact,   // The exact penetration axis and depth are known
		};

		// A classified pair. 'axis' and 'depth' are only valid for 'EResult::Contact'; 'axis' points from A toward B.
		struct Result
		{
			EResult result;
			v4 axis;
			float depth;
		};

		// Return the extent of a cylinder (unit axis 'u', half length 'h', radius 'r') along the unit direction 'n'. Symmetric in 'n'.
		inline float Support(v4 u, float h, float r, v4 n)
		{
			// The cap contributes along the axis and the rim contributes perpendicular to it.
			// The rim term uses |u x n| rather than sqrt(1 - (u.n)^2) because the latter loses all precision when 'n' is nearly parallel to 'u'.
			return h * Abs(Dot3(u, n)) + r * Length(Cross(u, n).w0());
		}

		// Return the point of a cylinder (centre 'c', unit axis 'u', half length 'h', radius 'r') that is furthest along the unit direction 'n'.
		// Where that point is not unique (a cap face or a side line facing 'n'), return the one nearest to 'hint'. Faces within 'tol' of facing 'n' count as facing it.
		inline v4 SupportPoint(v4 c, v4 u, float h, float r, v4 n, v4 hint, float tol)
		{
			// Position along the axis: the cap furthest along 'n', or the point level with 'hint' when a side line faces 'n'
			auto a = Dot3(u, n);
			auto s = h * Abs(a) > tol ? Bool2SignF(a >= 0) * h : Clamp(Dot3(hint - c, u), -h, h);

			// Position across the axis: the rim point furthest along 'n', or the cap point nearest 'hint' when a cap faces 'n'
			auto n_perp = (n - a * u).w0();
			auto n_perp_len = Length(n_perp);
			if (r * n_perp_len > tol)
				return c + s * u + (r / n_perp_len) * n_perp;

			auto q = (hint - c).w0();
			q -= Dot3(q, u) * u;
			auto q_len = Length(q);
			return c + s * u + (q_len > r ? r / q_len : 1.0f) * q;
		}

		// Return how far the point 'x' lies inside a cylinder: the radius of the largest ball about 'x' that the cylinder contains. Not positive outside.
		inline float Interior(v4 c, v4 u, float h, float r, v4 x)
		{
			// The ball is limited by the nearer cap plane or by the side
			auto q = (x - c).w0();
			auto axial = Dot3(q, u);
			return std::min(h - Abs(axial), r - Length((q - axial * u).w0()));
		}

		// Return the unit direction from the point 'x' to the nearest point of the infinite line through 'c' along the unit axis 'u'. Zero when 'x' is on the line.
		inline v4 Radial(v4 c, v4 u, v4 x, float tol)
		{
			// Remove the component along the axis
			auto q = (c - x).w0();
			q -= Dot3(q, u) * u;
			auto q_len = Length(q);
			return q_len > tol ? q / q_len : v4::Zero();
		}

		// The number of steps 'SideAxis' takes. More steps rarely change the result.
		inline constexpr int SideAxisSteps = 8;

		// Return the contact normal for a rim or cap of cylinder 'pt' pressed into the side of cylinder 'ax': the direction perpendicular to the axis of 'ax'
		// with the smallest overlap. 'seed' is the point of the axis of 'pt' nearest to the axis of 'ax'. Zero when the normal is undefined.
		inline v4 SideAxis(v4 c_pt, v4 u_pt, float h_pt, float r_pt, v4 c_ax, v4 u_ax, v4 seed, float tol)
		{
			// The directions perpendicular to the axis of 'ax' are n(t) = cos(t) n0 + sin(t) n1, where 'n0' points from the axis of 'ax' toward 'seed'.
			// The dot products of 'u_pt' and 'd' with 'n0' and 'n1' give every term below as a function of 't' without building 'n'.
			// |u_pt x n| is built from cross products rather than from u_pt.n, which loses precision when a cap of 'pt' faces 'n'.
			auto n0 = -Radial(c_ax, u_ax, seed, tol);
			if (LengthSq(n0) == 0)
				return v4::Zero();

			auto n1 = Cross(u_ax, n0).w0();
			auto d = (c_pt - c_ax).w0();
			auto a0 = Dot3(u_pt, n0);
			auto a1 = Dot3(u_pt, n1);
			auto d0 = Dot3(d, n0);
			auto d1 = Dot3(d, n1);
			auto x0 = Cross(u_pt, n0).w0();
			auto x1 = Cross(u_pt, n1).w0();

			// Minimise the overlap f(t) = r_ax + h_pt |a| + r_pt k - d.n, where a = u_pt.n and k = |u_pt x n|, by Newton steps on f'(t) = 0.
			// f is convex near its minimum while 'pt' lies beyond the axis of 'ax'. Elsewhere, and at the kink where a cap of 'pt' faces 'n', Newton steps
			// can go astray, so a bracket [lo, hi] around the minimum is kept from the sign of f', and any step that leaves it is replaced by bisection.
			// The step count is fixed (the GPU twin avoids divergent loops). Any direction is a valid separating-axis test,
			// so an unconverged result can only cause a missed depth certificate, never a wrong result.
			auto lo = -constants<float>::tau_by_4;
			auto hi = +constants<float>::tau_by_4;
			auto t = 0.0f;
			for (int i = 0; i != SideAxisSteps; ++i)
			{
				// The terms of f at 't'. 'ap' and 'dp' are the derivatives of 'a' and d.n with respect to 't'.
				auto cs = Cos(t);
				auto sn = Sin(t);
				auto a = cs * a0 + sn * a1;
				auto ap = cs * a1 - sn * a0;
				auto dn = cs * d0 + sn * d1;
				auto dp = cs * d1 - sn * d0;
				auto k = Length(cs * x0 + sn * x1);

				// The first and second derivatives of f. The rim terms are dropped where 'k' is too small to divide by.
				auto f1 = h_pt * Bool2SignF(a >= 0) * ap - dp;
				auto f2 = -h_pt * Abs(a) + dn;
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

				auto t_newton = f2 > 0 ? t - f1 / f2 : lo - 1.0f;
				t = t_newton >= lo - 1e-6f && t_newton <= hi + 1e-6f ? t_newton : 0.5f * (lo + hi);
			}
			return Cos(t) * n0 + Sin(t) * n1;
		}

		// Classify a cylinder pair from the centres 'ca'/'cb', unit axes 'ua'/'ub', half lengths 'ha'/'hb' and radii 'ra'/'rb' (world space).
		inline Result Classify(v4 ca, v4 ua, float ha, float ra, v4 cb, v4 ub, float hb, float rb)
		{
			// Shared terms. 'tol' bounds the rounding error of the few products below (a generous multiple of float epsilon times the size of the problem).
			auto d = (cb - ca).w0();
			auto r_sum = ra + rb;
			auto da = Dot3(d, ua);
			auto cross_ab = Cross(ua, ub).w0();
			auto k_sq = LengthSq(cross_ab);
			auto tol = 32.0f * std::numeric_limits<float>::epsilon() * (Length(d) + ha + hb + r_sum);
			auto unknown = Result{ EResult::Unknown, v4::Zero(), 0.0f };
			auto separated = Result{ EResult::Separated, v4::Zero(), 0.0f };

			// Exactly parallel axes. The Minkowski difference is a cylinder with the summed half lengths and radii,
			// so the depth is the smaller of the cap depth and the side depth.
			if (k_sq == 0)
			{
				// Separation along the axis or across it is exact
				auto axial = ha + hb - Abs(da);
				auto d_perp = d - da * ua;
				auto rho = Length(d_perp);
				auto radial = r_sum - rho;
				if (axial < -tol || radial < -tol)
					return separated;
				if (axial < 0 || radial < 0)
					return unknown;

				// Use the shallower direction. Centres too close to fix its sign are left to GJK.
				if (axial <= radial)
				{
					if (Abs(da) <= tol)
						return unknown;

					return Result{ EResult::Contact, Bool2SignF(da >= 0) * ua, axial };
				}
				if (rho <= tol)
					return unknown;

				return Result{ EResult::Contact, d_perp / rho, radial };
			}

			// The closest points of the two axis segments. They seed the candidate axes and choose between equally deep witness points.
			v4 pa, pb;
			geometry::closest_point::LineToLine(ca - ha * ua, ca + ha * ua, cb - hb * ub, cb + hb * ub, pa, pb);

			// Candidate penetration axes, one per kind of contact: side vs side (the common normal of the axes), a cap face vs anything (each cap normal),
			// a rim or cap pressed into a side (the direction perpendicular to one cylinder's axis with the smallest overlap), and the line between the closest points.
			// Zero vectors are skipped.
			v4 const candidates[] =
			{
				Normalise((pb - pa).w0(), v4::Zero()),
				cross_ab / Sqrt(k_sq),
				ua,
				ub,
				SideAxis(ca, ua, ha, ra, cb, ub, pa, tol),
				SideAxis(cb, ub, hb, rb, ca, ua, pb, tol),
			};

			// Every candidate is a separating-axis test, and the overlap along the best one is an upper bound on the depth.
			// Each overlap is oriented so that it moves B away from A along the axis.
			auto best_axis = v4::Zero();
			auto best_overlap = std::numeric_limits<float>::max();
			auto best_dist = 0.0f;
			for (auto n : candidates)
			{
				// Skip degenerate candidates
				if (LengthSq(n) == 0)
					continue;

				auto dn = Dot3(d, n);
				auto overlap = Support(ua, ha, ra, n) + Support(ub, hb, rb, n) - Abs(dn);
				if (overlap < -tol)
					return separated;
				if (overlap >= best_overlap)
					continue;

				best_axis = Bool2SignF(dn >= 0) * n;
				best_overlap = overlap;
				best_dist = Abs(dn);
			}

			// Touching pairs, and axes whose direction from A to B is too close to call, are left to GJK
			if (best_overlap < 0 || best_dist <= tol)
				return unknown;

			// The overlap is the exact depth when a point of one cylinder lies at least that far inside the other: no shorter translation can move
			// that point out, so no shorter translation can separate the cylinders. This holds even if 'best_axis' carries rounding error.
			auto wa = SupportPoint(ca, ua, ha, ra, best_axis, pb, tol);
			auto wb = SupportPoint(cb, ub, hb, rb, -best_axis, pa, tol);
			auto room = std::max(Interior(cb, ub, hb, rb, wa), Interior(ca, ua, ha, ra, wb));
			if (room < best_overlap - tol)
				return unknown;

			return Result{ EResult::Contact, best_axis, best_overlap };
		}
	}

	// Cylinder 'lhs' vs cylinder 'rhs'. Returns the contact with the axis from 'lhs' toward 'rhs'.
	inline bool pr_vectorcall CylinderVsCylinder(Shape const& lhs, m4x4 const& l2w, Shape const& rhs, m4x4 const& r2w, Contact& contact)
	{
		// Shape frames include each shape's offset. The cylinder axis is the shape's Z axis.
		auto& cyl_a = shape_cast<ShapeCylinder>(lhs);
		auto& cyl_b = shape_cast<ShapeCylinder>(rhs);
		auto a2w = l2w * lhs.m_s2r;
		auto b2w = r2w * rhs.m_s2r;

		// Use the cheap result when there is one, otherwise GJK + EPA
		auto classified = cylinder_pair::Classify(a2w.pos, a2w.z, cyl_a.m_hlength, cyl_a.m_radius, b2w.pos, b2w.z, cyl_b.m_hlength, cyl_b.m_radius);
		switch (classified.result)
		{
			case cylinder_pair::EResult::Separated:
			{
				return false;
			}
			case cylinder_pair::EResult::Contact:
			{
				// Exact touching has no penetration to resolve.
				if (classified.depth <= 0)
					return false;

				auto [manifold, feature] = FindContactManifold(lhs, l2w, rhs, r2w, classified.axis, classified.depth);
				contact.m_axis = classified.axis;
				contact.m_depth = classified.depth;
				contact.m_manifold = manifold;
				contact.m_feature = feature;
				contact.m_mat_idA = lhs.m_material_id;
				contact.m_mat_idB = rhs.m_material_id;
				return true;
			}
			case cylinder_pair::EResult::Unknown:
			{
				return GjkCollide(lhs, l2w, rhs, r2w, contact);
			}
			default:
			{
				throw std::runtime_error("Unknown cylinder pair classification");
			}
		}
	}
}
