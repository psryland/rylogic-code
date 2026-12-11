//*********************************************
// Collision
//  Copyright (c) Rylogic Ltd 2026
//*********************************************
// Cylinder vs Box/Triangle/Polytope SAT collision detection.
//
// The test runs in the cylinder frame (centre at the origin, axis along +Z). A curved shape has infinitely many candidate axes,
// so the candidates come from the feature pairs that can define the depth or the separation:
//   - partner face normals
//   - the cylinder caps (+Z and -Z)
//   - the radial axis through the partner vertex nearest the cylinder axis
//   - the direction from the cylinder to the partner vertex nearest its surface (only when every vertex is outside)
//   - cylinder side vs partner edge (horizontal axes perpendicular to the edge)
//   - cylinder rim vs partner edge (common normal found by a short Newton search along the edge)
// Every candidate overlap is exact, so a missed candidate can only make the reported depth deeper, never shallower.
// The rim-edge search finds a local minimum of distance; in rare poses this gives a slightly non-optimal axis, not a wrong one.
// The GPU implementation in physics/src/compute/collision.hlsli follows the same steps.
#pragma once
#include "pr/collision/forward.h"
#include "pr/collision/shape.h"
#include "pr/collision/shape_box.h"
#include "pr/collision/shape_triangle.h"
#include "pr/collision/shape_polytope.h"
#include "pr/collision/shape_cylinder.h"
#include "pr/collision/penetration.h"
#include "pr/collision/support.h"

namespace pr::collision
{
	namespace cylinder_sat
	{
		// Return the extent of a cylinder (half length 'h', radius 'r', centred at the origin along Z) along the unit direction 'n'. Symmetric in 'n'.
		inline float Support(float h, float r, v4 n)
		{
			// The cap contributes along Z and the rim contributes perpendicular to it
			return h * Abs(n.z) + r * Sqrt(Sqr(n.x) + Sqr(n.y));
		}

		// Summary of the partner's vertices in cylinder space, gathered in one pass
		struct Verts
		{
			float m_z_min = +limits<float>::max();   // Lowest vertex height
			float m_z_max = -limits<float>::max();   // Highest vertex height
			float m_rho_min = +limits<float>::max(); // Smallest distance from the cylinder axis
			v4 m_rho_vert = v4::Origin();            // Vertex at 'm_rho_min'
			float m_sdf_min = +limits<float>::max(); // Smallest signed distance to the cylinder surface (negative inside)
			v4 m_sdf_vert = v4::Origin();            // Vertex at 'm_sdf_min'

			// Add the cylinder-space vertex 'v' to the summary
			void Add(float h, float r, v4 v)
			{
				// Track the height range for the cap axes
				m_z_min = Min(m_z_min, v.z);
				m_z_max = Max(m_z_max, v.z);

				// Track the vertex nearest the axis for the radial axis
				auto rho = Sqrt(Sqr(v.x) + Sqr(v.y));
				if (rho < m_rho_min)
				{
					m_rho_min = rho;
					m_rho_vert = v;
				}

				// Track the vertex nearest the cylinder surface. Outside, the signed distance is the true distance to the cylinder.
				auto dr = rho - r;
				auto dz = Abs(v.z) - h;
				auto sdf = Sqrt(Sqr(Max(dr, 0.0f)) + Sqr(Max(dz, 0.0f))) + Min(Max(dr, dz), 0.0f);
				if (sdf < m_sdf_min)
				{
					m_sdf_min = sdf;
					m_sdf_vert = v;
				}
			}
		};

		// The normal cone of a partner edge, in cylinder space. Triangle edges have a half-plane cone because the triangle is two-sided.
		struct EdgeCone
		{
			v4 m_normal0;      // Adjacent face normals (solid partners)
			v4 m_normal1;
			float m_cos_angle; // Dot product of the face normals
			float m_det;       // 1 - cos_angle^2; the cone is degenerate when the adjacent faces are parallel
			v4 m_side;         // Outward in-plane normal of the edge (triangles only)
			bool m_half_plane; // True to use 'm_side' instead of the face normals

			// The cone between two unit face normals
			static EdgeCone Wedge(v4 normal0, v4 normal1)
			{
				// Precompute the terms shared by every axis tested against this cone
				auto cos_angle = Clamp(Dot3(normal0, normal1), -1.0f, +1.0f);
				return EdgeCone{
					.m_normal0 = normal0,
					.m_normal1 = normal1,
					.m_cos_angle = cos_angle,
					.m_det = 1.0f - Sqr(cos_angle),
					.m_side = v4::Zero(),
					.m_half_plane = false,
				};
			}

			// The half-plane of directions on the outward side 'side' of a two-sided triangle edge
			static EdgeCone HalfPlane(v4 side)
			{
				// Only 'm_side' is used by a half-plane cone
				return EdgeCone{
					.m_normal0 = v4::Zero(),
					.m_normal1 = v4::Zero(),
					.m_cos_angle = 0.0f,
					.m_det = 0.0f,
					.m_side = side,
					.m_half_plane = true,
				};
			}

			// Test whether the unit axis 'axis' lies in the cone ('in_pos') and whether '-axis' does ('in_neg'). 'axis' must be perpendicular to the edge.
			// There is no outward slack: outside the cone the edge is not the partner's minimum, and the error grows with the partner's size.
			// Rejecting a boundary axis is safe because the face axes on the cone boundary are tested separately.
			void Contains(v4 axis, bool& in_pos, bool& in_neg) const
			{
				// A triangle edge accepts every perpendicular axis on its outward side, including the two face normals
				if (m_half_plane)
				{
					auto side = Dot3(axis, m_side);
					in_pos = side >= 0;
					in_neg = side <= 0;
					return;
				}

				// A degenerate cone accepts no axis
				if (m_det < 1e-10f)
				{
					in_pos = false;
					in_neg = false;
					return;
				}

				// Express the axis in terms of the two face normals. Negating the axis negates both weights.
				auto dot0 = Dot3(axis, m_normal0);
				auto dot1 = Dot3(axis, m_normal1);
				auto weight0 = (dot0 - m_cos_angle * dot1) / m_det;
				auto weight1 = (dot1 - m_cos_angle * dot0) / m_det;
				in_pos = weight0 >= 0 && weight1 >= 0;
				in_neg = weight0 <= 0 && weight1 <= 0;
			}
		};

		// The SAT state for one cylinder-partner pair. Axes are in cylinder space and point from the cylinder toward the partner.
		template <typename Penetration>
		struct Sat
		{
			m4x4 m_c2w;        // Cylinder to world, used to report axes
			float m_h;         // Cylinder half length
			float m_r;         // Cylinder radius
			int m_mat_idA;     // Cylinder material
			int m_mat_idB;     // Partner material
			Penetration& m_pen;
			float m_depth;     // Smallest overlap recorded so far
			bool m_separated;  // True once 'm_pen' asks to stop

			Sat(m4x4 const& c2w, ShapeCylinder const& cyl, Shape const& partner, Penetration& pen)
				: m_c2w(c2w)
				, m_h(cyl.m_hlength)
				, m_r(cyl.m_radius)
				, m_mat_idA(cyl.m_base.m_material_id)
				, m_mat_idB(partner.m_material_id)
				, m_pen(pen)
				, m_depth(+limits<float>::max())
				, m_separated(false)
			{}

			// Record 'overlap' along the unit axis 'n'
			void Keep(v4 n, float overlap)
			{
				// The penetration collector decides whether a separating axis ends the test
				m_depth = Min(m_depth, overlap);
				auto c2w = m_c2w;
				if (!m_pen(overlap, [=] { return c2w * n; }, m_mat_idA, m_mat_idB))
					m_separated = true;
			}

			// Test the unit axis 'n' given the partner's minimum projection onto it
			void TestAxis(v4 n, float partner_min)
			{
				// The cylinder's extent toward the partner is its support distance along 'n'
				Keep(n, Support(m_h, m_r, n) - partner_min);
			}

			// Test the partner face with outward unit normal 'n_face', where 'face_max' is the partner's maximum projection onto 'n_face'
			void TestFace(v4 n_face, float face_max)
			{
				// The partner is pushed along its inward normal, and its minimum along '-n_face' is '-face_max'
				Keep(-n_face, Support(m_h, m_r, n_face) + face_max);
			}

			// Test the cap axes, and return the radial and gradient axes for the caller to project the partner onto
			void VertexAxes(Verts const& acc, bool& has_radial, v4& radial, bool& has_gradient, v4& gradient)
			{
				// The +Z axis pushes the partner up past the top cap, the -Z axis pushes it down past the bottom cap
				has_radial = false;
				has_gradient = false;
				Keep(v4::ZAxis(), m_h - acc.m_z_min);
				if (m_separated)
					return;

				Keep(-v4::ZAxis(), m_h + acc.m_z_max);
				if (m_separated)
					return;

				// The radial axis through the vertex nearest the cylinder axis. This is the depth axis whenever the deepest contact is the side vs a vertex.
				// A vertex on the axis has no defined radial direction.
				if (acc.m_rho_min > 1e-6f * m_r)
				{
					radial = v4(acc.m_rho_vert.x / acc.m_rho_min, acc.m_rho_vert.y / acc.m_rho_min, 0, 0);
					has_radial = true;
				}

				// The axis from the cylinder to the vertex nearest its surface, when every vertex is outside the cylinder.
				// If the shapes are separated and that vertex is the closest partner feature, this axis separates them.
				// The nearest cylinder point is on the rim, the side, or a cap; the cap axes are already tested.
				if (acc.m_sdf_min > 0)
				{
					auto v = acc.m_sdf_vert;
					auto rho = Sqrt(Sqr(v.x) + Sqr(v.y));
					auto dr = rho - m_r;
					auto dz = Abs(v.z) - m_h;
					if (dr > 0)
					{
						auto rhat = v4(v.x / rho, v.y / rho, 0, 0);
						gradient = dz > 0 ? Normalise((v - v4(m_r * rhat.x, m_r * rhat.y, Sign(v.z) * m_h, 1)).w0()) : rhat;
						has_gradient = true;
					}
				}
			}

			// Test the unit axis 'n', perpendicular to the edge starting at 'p0', for both signs.
			// A sign is only tested when the edge supports the partner in that direction, so the edge's projection is the partner's exact minimum.
			void TestEdgeAxis(v4 n, v4 p0, EdgeCone const& cone)
			{
				// The partner minimum along 'n' is at the edge when '-n' is an outward normal of the edge, and vice versa
				bool in_pos, in_neg;
				cone.Contains(n, in_pos, in_neg);
				auto proj = Dot3(n, p0);
				auto support = Support(m_h, m_r, n);
				if (in_neg)
					Keep(n, support - proj);
				if (in_pos && !m_separated)
					Keep(-n, support + proj);
			}

			// Search along the edge 'p0 + t*d' for the point nearest the rim circle at height 'zc', starting from 't', then test the common normal there
			void TestRimEdge(float zc, v4 p0, v4 d, float t, EdgeCone const& cone)
			{
				// Newton iterations on g(t) = dot(p(t) - q(t), d), where q(t) is the rim point nearest p(t).
				// g'(t) = |d|^2 - (r/rho)|d_tan|^2, where d_tan is the part of d along the rim tangent. Where g' is small or negative
				// (the distance is not locally convex), the step falls back to the plain projection step g/|d|^2.
				auto dd = Dot3(d, d);
				for (int i = 0; i != 8; ++i)
				{
					// Stop at the axis, where every rim point is equally near
					auto p = p0 + t * d;
					auto rho = Sqrt(Sqr(p.x) + Sqr(p.y));
					if (rho <= 1e-6f * m_r)
						return;

					auto rx = p.x / rho;
					auto ry = p.y / rho;
					auto q = v4(m_r * rx, m_r * ry, zc, 1);
					auto d_rad = d.x * rx + d.y * ry;
					auto d_tan_sq = Sqr(d.x - d_rad * rx) + Sqr(d.y - d_rad * ry);
					auto denom = dd - (m_r / rho) * d_tan_sq;
					if (denom < 0.25f * dd)
						denom = dd;

					auto t_next = Clamp(t - Dot3(p - q, d) / denom, 0.0f, 1.0f);
					auto converged = Abs(t_next - t) < 1e-6f;
					t = t_next;
					if (converged)
						break;
				}

				// The common normal of the edge and the rim tangent at the nearest pair
				auto p = p0 + t * d;
				auto rho = Sqrt(Sqr(p.x) + Sqr(p.y));
				if (rho <= 1e-6f * m_r)
					return;

				auto rx = p.x / rho;
				auto ry = p.y / rho;
				auto tangent = v4(-ry, rx, 0, 0);
				auto n = Cross(d, tangent);
				if (LengthSq(n) <= 1e-12f * dd)
				{
					// The edge is parallel to the rim tangent: use the offset to the rim, made perpendicular to the edge
					auto q = v4(m_r * rx, m_r * ry, zc, 1);
					n = (q - p) - (Dot3(q - p, d) / dd) * d;
					if (LengthSq(n) <= 1e-12f * dd)
						return;
				}
				TestEdgeAxis(Normalise(n), p0, cone);
			}

			// Test the side and rim axes for the partner edge 'p0'-'p1' (cylinder space). 'sdf_min' is from the vertex summary.
			void TestEdge(v4 p0, v4 p1, EdgeCone const& cone, float sdf_min)
			{
				// Zero-length edges have no axes
				auto d = (p1 - p0).w0();
				auto dd = Dot3(d, d);
				if (dd < 1e-12f)
					return;

				// Side vs edge: the horizontal axis perpendicular to the edge. Vertical edges are covered by the radial vertex axis.
				auto bb = Sqr(d.x) + Sqr(d.y);
				if (bb > 1e-8f * dd)
				{
					auto n = v4(-d.y, d.x, 0, 0) / Sqrt(bb);
					TestEdgeAxis(n, p0, cone);
					if (m_separated)
						return;
				}

				// Rim vs edge, for each cap
				for (int c = 0; c != 2; ++c)
				{
					// Every rim-edge axis has an overlap of at least the rim-edge distance when overlapping, and the separation distance is at most 'sdf_min'
					// when every vertex is outside. Skip the rim when a lower bound on that distance cannot beat either.
					auto zc = c == 0 ? +m_h : -m_h;
					auto floor_dist = Max(m_depth, sdf_min);
					{
						// Lower bound from the cap plane: both endpoints on the same side
						auto z0 = p0.z - zc;
						auto z1 = p1.z - zc;
						auto slab = z0 * z1 > 0 ? Min(Abs(z0), Abs(z1)) : 0.0f;

						// Lower bound from the sphere through the rim, centred at the cap centre
						auto c0 = (p0 - v4(0, 0, zc, 1)).w0();
						auto c1 = (p1 - v4(0, 0, zc, 1)).w0();
						auto nearest = c0 + Clamp(-Dot3(c0, d) / dd, 0.0f, 1.0f) * d;
						auto dist_min = Length(nearest);
						auto dist_max = Sqrt(Max(Dot3(c0, c0), Dot3(c1, c1)));
						auto shell = m_r < dist_min ? dist_min - m_r : m_r > dist_max ? m_r - dist_max : 0.0f;
						if (Max(slab, shell) >= floor_dist)
							continue;
					}

					// Seed the search where the edge passes nearest the axis, where it crosses the cylinder's infinite surface, and where it crosses the cap plane.
					// The distance to the rim can have more than one local minimum, so each seed is searched separately.
					auto ab = p0.x * d.x + p0.y * d.y;
					if (bb > 1e-12f)
					{
						// Nearest approach to the axis
						TestRimEdge(zc, p0, d, Clamp(-ab / bb, 0.0f, 1.0f), cone);
						if (m_separated)
							return;

						// Crossings of the infinite cylinder: |a + t*b|^2 = r^2
						auto disc = ab * ab - bb * (Sqr(p0.x) + Sqr(p0.y) - m_r * m_r);
						if (disc >= 0)
						{
							auto root = Sqrt(disc);
							auto t0 = (-ab - root) / bb;
							auto t1 = (-ab + root) / bb;
							if (t0 >= 0 && t0 <= 1)
							{
								TestRimEdge(zc, p0, d, t0, cone);
								if (m_separated)
									return;
							}
							if (t1 >= 0 && t1 <= 1)
							{
								TestRimEdge(zc, p0, d, t1, cone);
								if (m_separated)
									return;
							}
						}
					}
					else
					{
						// A vertical edge is equally near the axis everywhere
						TestRimEdge(zc, p0, d, 0.5f, cone);
						if (m_separated)
							return;
					}

					// Crossing of the cap plane
					if (Abs(d.z) > 1e-12f)
					{
						auto tz = (zc - p0.z) / d.z;
						if (tz >= 0 && tz <= 1)
						{
							TestRimEdge(zc, p0, d, tz, cone);
							if (m_separated)
								return;
						}
					}
				}
			}
		};

		// Return the minimum projection of the cylinder-space points 'verts' onto 'axis'
		inline float ProjectMin(std::span<v4 const> verts, v4 axis)
		{
			// Partners are small, so a linear scan is enough
			auto min_dist = +limits<float>::max();
			for (auto const& v : verts)
				min_dist = Min(min_dist, Dot3(axis, v));

			return min_dist;
		}

		// Test the vertex axes for partner vertices 'verts' (cylinder space). Returns the vertex summary for the edge tests.
		template <typename Penetration>
		Verts TestVertexAxes(Sat<Penetration>& sat, std::span<v4 const> verts)
		{
			// Summarise the vertices in one pass
			Verts acc;
			for (auto const& v : verts)
				acc.Add(sat.m_h, sat.m_r, v);

			bool has_radial, has_gradient;
			v4 radial, gradient;
			sat.VertexAxes(acc, has_radial, radial, has_gradient, gradient);
			if (sat.m_separated)
				return acc;

			// The radial and gradient axes need the partner's full projection
			if (has_radial)
			{
				sat.TestAxis(radial, ProjectMin(verts, radial));
				if (sat.m_separated)
					return acc;
			}
			if (has_gradient)
			{
				sat.TestAxis(gradient, ProjectMin(verts, gradient));
			}
			return acc;
		}

		// Shared Contact wrapper for the cylinder SAT functions
		template <typename SatFunc>
		inline bool ContactFromSat(Shape const& lhs, m4x4 const& l2w, Shape const& rhs, m4x4 const& r2w, Contact& contact, SatFunc sat_func)
		{
			// Find the minimum penetration axis, then build the manifold from the support features along it
			ContactPenetration p;
			sat_func(p);
			if (!p.Contact())
				return false;

			auto depth = p.Depth();
			auto sep_axis = p.SeparatingAxis();
			auto [manifold, feature] = FindContactManifold(lhs, l2w, rhs, r2w, sep_axis, depth);

			contact.m_axis = sep_axis;
			contact.m_depth = depth;
			contact.m_manifold = manifold;
			contact.m_feature = feature;
			contact.m_mat_idA = p.m_mat_idA;
			contact.m_mat_idB = p.m_mat_idB;
			return true;
		}
	}

	// Cylinder ('lhs') vs convex polytope ('rhs') SAT
	template <typename Penetration>
	void pr_vectorcall CylinderVsPolytope(Shape const& lhs_, m4x4 const& l2w_, Shape const& rhs_, m4x4 const& r2w_, Penetration& pen)
	{
		// Work in cylinder space
		auto& cyl = shape_cast<ShapeCylinder>(lhs_);
		auto& poly = shape_cast<ShapePolytope>(rhs_);
		auto c2w = l2w_ * lhs_.m_s2r;
		auto p2c = InvertOrthonormal(c2w) * (r2w_ * rhs_.m_s2r);
		auto sat = cylinder_sat::Sat<Penetration>(c2w, cyl, rhs_, pen);
		assert("Polytope topology is required" && poly.m_face_count != 0 && poly.m_edge_count != 0);

		// Polytope vertices in cylinder space
		std::vector<v4> verts;
		verts.reserve(poly.m_vert_count);
		for (auto const& v : poly.verts())
			verts.push_back(p2c * v);

		// Partner face axes. The face's first vertex gives the polytope's maximum along its normal.
		// Every face is tested, because 'IgnoreFaceAxis' also marks faces opposite an earlier face, and this test only covers the outward direction.
		for (auto const& face : poly.faces())
		{
			auto n = Normalise(p2c * face.m_plane.direction());
			sat.TestFace(n, Dot3(n, verts[face.m_index[0]]));
			if (sat.m_separated)
				return;
		}

		// Vertex axes
		auto acc = cylinder_sat::TestVertexAxes(sat, verts);
		if (sat.m_separated)
			return;

		// Side and rim vs each edge
		for (auto const& edge : poly.edges())
		{
			// Only degenerate cones can be skipped; the generic edge flag also removes valid shallow wedges.
			auto normal0 = Normalise(p2c * poly.face(edge.m_face0).m_plane.direction());
			auto normal1 = Normalise(p2c * poly.face(edge.m_face1).m_plane.direction());
			auto cone = cylinder_sat::EdgeCone::Wedge(normal0, normal1);
			if (cone.m_det < 1e-10f)
				continue;

			// Avoid the rim search for parallel faces without dropping shallow-edge separating axes.
			sat.TestEdge(verts[edge.m_v0], verts[edge.m_v1], cone, acc.m_sdf_min);
			if (sat.m_separated)
				return;
		}
	}

	// Cylinder ('lhs') vs box ('rhs') SAT
	template <typename Penetration>
	void pr_vectorcall CylinderVsBox(Shape const& lhs_, m4x4 const& l2w_, Shape const& rhs_, m4x4 const& r2w_, Penetration& pen)
	{
		// Work in cylinder space. The columns of 'b2c' are the box axes and centre in cylinder space.
		auto& cyl = shape_cast<ShapeCylinder>(lhs_);
		auto& box = shape_cast<ShapeBox>(rhs_);
		auto c2w = l2w_ * lhs_.m_s2r;
		auto b2c = InvertOrthonormal(c2w) * (r2w_ * rhs_.m_s2r);
		auto sat = cylinder_sat::Sat<Penetration>(c2w, cyl, rhs_, pen);
		auto centre = b2c.pos;
		v4 const axis[3] = { b2c.x, b2c.y, b2c.z };
		float const ext[3] = { box.m_radius.x, box.m_radius.y, box.m_radius.z };

		// Box face axes, both signs per box axis
		for (int i = 0; i != 3; ++i)
		{
			auto c = Dot3(axis[i], centre);
			sat.TestFace(+axis[i], ext[i] + c);
			if (sat.m_separated)
				return;

			sat.TestFace(-axis[i], ext[i] - c);
			if (sat.m_separated)
				return;
		}

		// Vertex axes, from the corners
		v4 corners[8];
		for (int i = 0; i != 8; ++i)
		{
			corners[i] = centre +
				((i & 1) ? +ext[0] : -ext[0]) * axis[0] +
				((i & 2) ? +ext[1] : -ext[1]) * axis[1] +
				((i & 4) ? +ext[2] : -ext[2]) * axis[2];
		}
		auto acc = cylinder_sat::TestVertexAxes(sat, corners);
		if (sat.m_separated)
			return;

		// Side and rim vs each of the 12 edges. An edge along axis 'i' lies between the faces with normals along 'j' and 'k'.
		for (int i = 0; i != 3; ++i)
		{
			auto j = (i + 1) % 3;
			auto k = (i + 2) % 3;
			for (int e = 0; e != 4; ++e)
			{
				auto sj = (e & 1) ? +1.0f : -1.0f;
				auto sk = (e & 2) ? +1.0f : -1.0f;
				auto cone = cylinder_sat::EdgeCone::Wedge(sj * axis[j], sk * axis[k]);
				auto mid = centre + (sj * ext[j]) * axis[j] + (sk * ext[k]) * axis[k];
				sat.TestEdge(mid - ext[i] * axis[i], mid + ext[i] * axis[i], cone, acc.m_sdf_min);
				if (sat.m_separated)
					return;
			}
		}
	}

	// Cylinder ('lhs') vs two-sided triangle ('rhs') SAT
	template <typename Penetration>
	void pr_vectorcall CylinderVsTriangle(Shape const& lhs_, m4x4 const& l2w_, Shape const& rhs_, m4x4 const& r2w_, Penetration& pen)
	{
		// Work with the triangle's vertices in cylinder space
		auto& cyl = shape_cast<ShapeCylinder>(lhs_);
		auto& tri = shape_cast<ShapeTriangle>(rhs_);
		auto c2w = l2w_ * lhs_.m_s2r;
		auto t2c = InvertOrthonormal(c2w) * (r2w_ * rhs_.m_s2r);
		auto sat = cylinder_sat::Sat<Penetration>(c2w, cyl, rhs_, pen);
		v4 const vert[3] = { t2c * tri.m_v.x.w1(), t2c * tri.m_v.y.w1(), t2c * tri.m_v.z.w1() };

		// Reject zero area without classifying small nonzero triangles as degenerate.
		auto normal = Cross(vert[1] - vert[0], vert[2] - vert[0]);
		if (LengthSq(normal) == 0)
		{
			sat.Keep(v4::ZAxis(), -1.0f);
			return;
		}
		normal = Normalise(normal);

		// Both faces of the two-sided triangle
		auto plane = Dot3(normal, vert[0]);
		sat.TestFace(+normal, +plane);
		if (sat.m_separated)
			return;

		sat.TestFace(-normal, -plane);
		if (sat.m_separated)
			return;

		// Vertex axes
		auto acc = cylinder_sat::TestVertexAxes(sat, vert);
		if (sat.m_separated)
			return;

		// Side and rim vs each edge. The outward in-plane normal of edge 'a'-'b' is cross(b - a, normal) for the winding that gave 'normal'.
		for (int i = 0; i != 3; ++i)
		{
			auto a = vert[i];
			auto b = vert[(i + 1) % 3];
			auto cone = cylinder_sat::EdgeCone::HalfPlane(Normalise(Cross(b - a, normal), v4::Zero()));
			sat.TestEdge(a, b, cone, acc.m_sdf_min);
			if (sat.m_separated)
				return;
		}
	}

	// Returns true if cylinder 'lhs' and polytope 'rhs' are intersecting
	inline bool pr_vectorcall CylinderVsPolytope(Shape const& lhs, m4x4 const& l2w, Shape const& rhs, m4x4 const& r2w, Contact& contact)
	{
		// Shared SAT-to-contact conversion
		return cylinder_sat::ContactFromSat(lhs, l2w, rhs, r2w, contact, [&](ContactPenetration& p) { CylinderVsPolytope(lhs, l2w, rhs, r2w, p); });
	}

	// Returns true if cylinder 'lhs' and box 'rhs' are intersecting
	inline bool pr_vectorcall CylinderVsBox(Shape const& lhs, m4x4 const& l2w, Shape const& rhs, m4x4 const& r2w, Contact& contact)
	{
		// Shared SAT-to-contact conversion
		return cylinder_sat::ContactFromSat(lhs, l2w, rhs, r2w, contact, [&](ContactPenetration& p) { CylinderVsBox(lhs, l2w, rhs, r2w, p); });
	}

	// Returns true if cylinder 'lhs' and triangle 'rhs' are intersecting
	inline bool pr_vectorcall CylinderVsTriangle(Shape const& lhs, m4x4 const& l2w, Shape const& rhs, m4x4 const& r2w, Contact& contact)
	{
		// Shared SAT-to-contact conversion
		return cylinder_sat::ContactFromSat(lhs, l2w, rhs, r2w, contact, [&](ContactPenetration& p) { CylinderVsTriangle(lhs, l2w, rhs, r2w, p); });
	}
}
