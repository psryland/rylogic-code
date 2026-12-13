//************************************
// Physics Engine
//  Copyright (c) Rylogic Ltd 2026
//************************************
// Narrowphase tests for every cylinder shape pair.
// Each scenario is run through the CPU dispatcher (collision::Collide) and the GPU dispatcher compiled as C++ (physics::CollideShapes),
// and both results are checked against analytic expectations. The measured depth and axis errors are logged because they show
// which pairs are accurate enough with the generic GJK path.

#if PR_UNITTESTS
#include "pr/common/unittests.h"
#include "pr/collision/unittest_helpers.h"
#include "pr/physics/physics.h"
#include "pr/physics/buoyancy/buoyancy_sampler.h"
#include "src/compute/physics_types.h"
#include "src/compute/collision.hlsli"
#include "src/compute/gjk.hlsli"

namespace pr::physics::tests
{
	PRUnitTestClass(CylinderCollisionTests)
	{
		// The cylinder under test. It is upright (axis = Z) in shape space.
		static constexpr float CylLength = 1.0f;
		static constexpr float CylRadius = 0.5f;

		// Penetration used by the resting scenarios
		static constexpr float RestDepth = 0.02f;

		// Expected outcome of one scenario. 'min_points' and 'max_points' bound the manifold point count.
		struct Expect
		{
			v4 axis;
			float depth;
			int min_points;
			int max_points;
		};

		// A partner shape with its world transform and the height of its top surface.
		struct Partner
		{
			std::string_view name;
			collision::Shape const* shape;
			m4x4 o2w;
			float top;
			bool flat; // True if the partner's top is a flat face
		};

		// Results gathered for the accuracy report
		struct Errors
		{
			float max_depth_error = 0;
			float max_axis_error = 0;
		};

		// Collide 'a' and 'b' on the CPU and with the C++ build of the GPU code. Check both against 'expected', or for no contact when null.
		void Check(std::string_view label, collision::Shape const& a, m4x4 const& a2w, collision::Shape const& b, m4x4 const& b2w, Expect const* expected, Errors& errors, float depth_tol = 2e-3f, float axis_tol = 2e-3f)
		{
			// Pack the shapes for the GPU code
			hlsl::StructuredBuffer<float4> verts;
			hlsl::StructuredBuffer<GpuPolytopeFace> faces;
			hlsl::StructuredBuffer<GpuPolytopeEdge> edges;
			auto sa = PackShape(a, verts, &faces, &edges);
			auto sb = PackShape(b, verts, &faces, &edges);

			// Run both dispatchers
			collision::Contact cpu;
			collision::Collide(a, a2w, b, b2w, cpu);
			auto gpu_contact = GpuContact{};
			physics::CollideShapes(sa, a2w, sb, b2w, verts, faces, edges, gpu_contact);
			auto gpu = To<collision::Contact>(gpu_contact);

			// Check each result against the analytic expectation
			for (auto [which, c] : { std::pair{"CPU", &cpu}, std::pair{"GPU", &gpu} })
			{
				// Report the measured error so the accuracy of each pair can be compared
				if (expected != nullptr && c->contact())
				{
					auto depth_error = Abs(c->m_depth - expected->depth);
					auto axis_error = Length(c->m_axis - expected->axis);
					errors.max_depth_error = std::max(errors.max_depth_error, depth_error);
					errors.max_axis_error = std::max(errors.max_axis_error, axis_error);
					log_stream() << std::format("{} {}: depth={:.6f} (err {:.2e}) axis=({:.4f},{:.4f},{:.4f}) (err {:.2e}) points={}\n",
						label, which, c->m_depth, depth_error, c->m_axis.x, c->m_axis.y, c->m_axis.z, axis_error, c->Count());
				}
				else
				{
					log_stream() << std::format("{} {}: contact={}\n", label, which, c->contact());
				}

				// Separated cases must not report contact
				PR_EXPECT(c->contact() == (expected != nullptr));
				if (expected == nullptr || !c->contact())
					continue;

				// The axis and depth must match the analytic contact
				PR_EXPECT(Abs(c->m_depth - expected->depth) <= depth_tol);
				PR_EXPECT(Length(c->m_axis - expected->axis) <= axis_tol);
				PR_EXPECT(c->Count() >= expected->min_points && c->Count() <= expected->max_points);

				// Manifold points lie on the contact plane, half way between the two surfaces
				auto plane_d = Dot(c->Point() - v4::Origin(), c->m_axis);
				for (auto const& pt : c->Points())
					PR_EXPECT(Abs(Dot(pt - v4::Origin(), c->m_axis) - plane_d) <= 2 * depth_tol);
			}
		}

		// Run the standard scenarios for one partner: cap rest, side rest, rim rest, separated, deep, and the reversed pair order.
		void RunPartner(Partner const& p)
		{
			// The cylinder is shape B in the canonical ordering here, so the expected axis points up from the partner (+Z).
			auto cyl = collision::ShapeCylinder(CylLength, CylRadius);
			auto hlen = CylLength * 0.5f;
			auto errors = Errors{};
			auto up = v4::ZAxis();
			auto const& sp = *p.shape;

			// Cap resting on the partner. Flat partners touch the whole cap; curved or edge partners touch at a point or a line.
			{
				auto c2w = m4x4::Translation(0, 0, p.top + hlen - RestDepth);
				auto exp = Expect{ up, RestDepth, p.flat ? 3 : 1, 4 };
				Check(std::format("{} cap", p.name), sp, p.o2w, cyl, c2w, &exp, errors);
			}

			// Side resting on the partner, with the cylinder axis along Y. Flat partners touch along a line.
			{
				auto c2w = m4x4::Transform(m3x3::RotationDeg(90, 0, 0), v4(0, 0, p.top + CylRadius - RestDepth, 1));
				auto exp = Expect{ up, RestDepth, p.flat ? 2 : 1, 2 };
				Check(std::format("{} side", p.name), sp, p.o2w, cyl, c2w, &exp, errors);
			}

			// Rim resting on a flat partner after tilting the cylinder by 30 degrees about X
			if (p.flat)
			{
				auto tilt = 30.0f * constants<float>::tau_by_360;
				auto ext = hlen * Cos(tilt) + CylRadius * Sin(tilt);
				auto c2w = m4x4::Transform(m3x3::RotationDeg(30, 0, 0), v4(0, 0, p.top + ext - RestDepth, 1));
				auto exp = Expect{ up, RestDepth, 1, 1 };
				Check(std::format("{} rim", p.name), sp, p.o2w, cyl, c2w, &exp, errors);
			}

			// Separated by a small gap
			{
				auto c2w = m4x4::Translation(0, 0, p.top + hlen + 0.01f);
				Check(std::format("{} separated", p.name), sp, p.o2w, cyl, c2w, nullptr, errors);
			}

			// Deep penetration of a flat partner. The upward axis is still the minimum separation direction.
			if (p.flat)
			{
				auto deep = 0.3f;
				auto c2w = m4x4::Translation(0, 0, p.top + hlen - deep);
				auto exp = Expect{ up, deep, 1, 4 };
				Check(std::format("{} deep", p.name), sp, p.o2w, cyl, c2w, &exp, errors, 5e-3f, 5e-3f);
			}

			// Reversing the pair order must reverse the axis and keep the depth
			{
				auto c2w = m4x4::Translation(0, 0, p.top + hlen - RestDepth);
				auto exp = Expect{ -up, RestDepth, p.flat ? 3 : 1, 4 };
				Check(std::format("{} flipped", p.name), cyl, c2w, sp, p.o2w, &exp, errors);
			}

			log_stream() << std::format("{}: max depth error={:.2e}, max axis error={:.2e}\n\n", p.name, errors.max_depth_error, errors.max_axis_error);
		}

		PRUnitTestMethod(CylinderVsSphere, Quick)
		{
			// A sphere touches the cap and side at a single point
			auto sph = collision::ShapeSphere(0.5f);
			RunPartner({ "sphere", sph, m4x4::Identity(), 0.5f, false });
		}
		PRUnitTestMethod(CylinderVsBox, Quick)
		{
			// The box top is a large flat face at z = 0.5
			auto box = collision::ShapeBox(v4{ 4, 4, 1, 0 });
			RunPartner({ "box", box, m4x4::Identity(), 0.5f, true });
		}
		PRUnitTestMethod(CylinderVsLine, Quick)
		{
			// A capsule lying along X under the cylinder. Its top is a ridge, so a cap touches it along a line.
			auto line = collision::ShapeLine(2.0f, 0.1f);
			auto l2w = m4x4::Transform(m3x3::RotationDeg(0, 90, 0), v4::Origin());
			RunPartner({ "line", line, l2w, 0.1f, false });

			// The flat cap rests on the capsule ridge along a line
			auto cyl = collision::ShapeCylinder(CylLength, CylRadius);
			auto errors = Errors{};
			auto exp = Expect{ v4::ZAxis(), RestDepth, 2, 2 };
			Check("line cap ridge", line, l2w, cyl, m4x4::Translation(0, 0, 0.1f + CylLength * 0.5f - RestDepth), &exp, errors);
		}
		PRUnitTestMethod(CylinderVsTriangle, Quick)
		{
			// A large triangle in the XY plane, facing +Z
			auto tri = collision::ShapeTriangle(v4(-4, -4, 0, 1), v4(4, -4, 0, 1), v4(0, 4, 0, 1));
			RunPartner({ "triangle", tri, m4x4::Identity(), 0.0f, true });
		}
		PRUnitTestMethod(CylinderVsPolytope, Quick)
		{
			// A slab polytope with its top face at z = 0.5
			v4 const pts[] = {
				v4(-2, -2, -0.5f, 1), v4(+2, -2, -0.5f, 1), v4(-2, +2, -0.5f, 1), v4(+2, +2, -0.5f, 1),
				v4(-2, -2, +0.5f, 1), v4(+2, -2, +0.5f, 1), v4(-2, +2, +0.5f, 1), v4(+2, +2, +0.5f, 1),
			};
			auto poly = collision::BuildPolytopeFromPoints(pts);
			RunPartner({ "polytope", poly.as<collision::ShapePolytope>(), m4x4::Identity(), 0.5f, true });
		}

		// A polytope's flat faces are split into coplanar triangles, and the flat edges between them must not give false separating axes.
		// Each pose is a tilted cylinder sunk deep into the top of an octagonal prism, as seen when a felled tree drops onto a stump.
		PRUnitTestMethod(CoplanarPolytopeFacesDoNotSeparateCylinder, Quick)
		{
			// An octagonal prism, 2.1 in circumradius, from z = -1.5 to 0.7. Its triangulated caps contain flat interior edges.
			auto const bottom = -1.5f, top = 0.7f, circum = 2.1f;
			v4 stump_pts[16];
			for (int k = 0; k != 8; ++k)
			{
				// Two vertices per corner, at the bottom and the top
				auto a = k * constants<float>::tau / 8;
				stump_pts[2 * k + 0] = v4(circum * Cos(a), circum * Sin(a), bottom, 1);
				stump_pts[2 * k + 1] = v4(circum * Cos(a), circum * Sin(a), top, 1);
			}
			auto stump_data = collision::BuildPolytopeFromPoints(stump_pts);
			auto const& stump = stump_data.as<collision::ShapePolytope>();
			auto s2w = m4x4::TransformDeg(0, 0, 208.213f, v4(-67.171f, -15.119f, 0, 1));

			// The tree's butt cylinder, offset within the tree body
			auto const hlen = 2.403f, radius = 0.679f;
			auto butt = collision::ShapeCylinder(2 * hlen, radius, m4x4::TransformDeg(3.393f, -2.972f, 0, v4(-0.145f, -0.166f, 2.796f, 1)));

			// Tree body transforms over the fall (rows are the x, y, z axes and position)
			struct Frame { v4 x, y, z, p; };
			Frame const frames[] = {
				{v4(-0.46698f, 0.79153f,-0.39423f,0), v4(-0.59705f,-0.61109f,-0.51971f,0), v4(-0.65228f,-0.00732f, 0.75794f,0), v4(-65.29840f,-15.25396f, 0.49838f,1)},
				{v4(-0.59864f, 0.63517f,-0.48804f,0), v4(-0.47155f,-0.77196f,-0.42628f,0), v4(-0.64751f,-0.02506f, 0.76164f,0), v4(-65.49943f,-15.25826f, 0.30209f,1)},
				{v4(-0.68720f, 0.47520f,-0.54949f,0), v4(-0.34312f,-0.87901f,-0.33107f,0), v4(-0.64034f,-0.03897f, 0.76711f,0), v4(-65.67493f,-15.26835f, 0.02553f,1)},
				{v4(-0.72193f, 0.38818f,-0.57283f,0), v4(-0.27319f,-0.92047f,-0.27946f,0), v4(-0.63575f,-0.04526f, 0.77057f,0), v4(-65.76350f,-15.27581f,-0.15000f,1)},
				{v4(-0.73201f, 0.35832f,-0.57945f,0), v4(-0.24919f,-0.93240f,-0.26178f,0), v4(-0.63408f,-0.04724f, 0.77182f,0), v4(-65.79311f,-15.27867f,-0.21400f,1)},
			};
			for (auto const& f : frames)
			{
				// Run both dispatchers
				auto t2w = Orthonorm(m4x4(f.x, f.y, f.z, f.p));
				hlsl::StructuredBuffer<float4> verts;
				hlsl::StructuredBuffer<GpuPolytopeFace> faces;
				hlsl::StructuredBuffer<GpuPolytopeEdge> edges;
				auto sa = PackShape(butt.m_base, verts, &faces, &edges);
				auto sb = PackShape(stump.m_base, verts, &faces, &edges);
				collision::Contact cpu;
				collision::Collide(butt.m_base, t2w, stump.m_base, s2w, cpu);
				auto gpu_contact = GpuContact{};
				physics::CollideShapes(sa, t2w, sb, s2w, verts, faces, edges, gpu_contact);
				auto gpu = To<collision::Contact>(gpu_contact);

				// Sample the cylinder solid and find its deepest point inside the prism, measured from the nearest prism face.
				// Moving the cylinder by the contact depth must clear every point, so a correct depth is at least this deep.
				auto c2s = InvertOrthonormal(s2w) * t2w * butt.m_base.m_s2r;
				auto inradius = circum * Cos(constants<float>::tau / 16);
				auto deepest = 0.0f;
				for (int iz = 0; iz <= 40; ++iz)
				{
					for (int ir = 0; ir <= 6; ++ir)
					{
						for (int ia = 0; ia != 32; ++ia)
						{
							// Penetration is the distance to the nearest cap or side face
							auto ang = ia * constants<float>::tau / 32;
							auto p = c2s * v4(radius * ir / 6 * Cos(ang), radius * ir / 6 * Sin(ang), -hlen + 2 * hlen * iz / 40, 1);
							auto pen = std::min(p.z - bottom, top - p.z);
							for (int k = 0; k != 8; ++k)
							{
								auto a = (2 * k + 1) * constants<float>::tau / 16;
								pen = std::min(pen, inradius - (p.x * Cos(a) + p.y * Sin(a)));
							}
							deepest = std::max(deepest, pen);
						}
					}
				}

				// Both dispatchers must find the contact and report at least the sampled depth
				for (auto [which, c] : { std::pair{"CPU", &cpu}, std::pair{"GPU", &gpu} })
				{
					log_stream() << std::format("{}: contact={} depth={:.4f} sampled={:.4f} axis=({:.3f},{:.3f},{:.3f})\n", which, c->contact(), c->m_depth, deepest, c->m_axis.x, c->m_axis.y, c->m_axis.z);
					PR_EXPECT(deepest > 0.2f);
					PR_EXPECT(c->contact());
					PR_EXPECT(c->m_depth >= deepest - 1e-3f);
				}
			}
		}

		// Small, nondegenerate triangles must not become collision holes under an absolute area cutoff.
		PRUnitTestMethod(SmallTriangleRetainsCylinderContact, Quick)
		{
			// The triangle fits inside the cylinder's cap, with a known axial penetration.
			auto tri = collision::ShapeTriangle(v4(0, 0, 0, 1), v4(0.0005f, 0, 0, 1), v4(0, 0.0005f, 0, 1));
			auto cyl = collision::ShapeCylinder(CylLength, CylRadius);
			auto errors = Errors{};
			auto expected = Expect{v4::ZAxis(), RestDepth, 1, 4};
			Check("small triangle", tri, m4x4::Identity(), cyl, m4x4::Translation(0, 0, CylLength * 0.5f - RestDepth), &expected, errors);
		}

		// A shallow convex ridge still owns separating axes between its adjacent face normals.
		PRUnitTestMethod(ShallowPolytopeEdgeSeparatesCylinder, Quick)
		{
			// The roof normals differ by less than the generic duplicate-axis tolerance.
			v4 const pts[] = {
				v4(-2, -2, -1, 1), v4(+2, -2, -1, 1), v4(-2, +2, -1, 1), v4(+2, +2, -1, 1),
				v4(-2, -2, -0.012f, 1), v4(0, -2, 0, 1), v4(+2, -2, -0.012f, 1),
				v4(-2, +2, -0.012f, 1), v4(0, +2, 0, 1), v4(+2, +2, -0.012f, 1),
			};
			auto data = collision::BuildPolytopeFromPoints(pts);
			auto& poly = data.as<collision::ShapePolytope>();
			auto cyl = collision::ShapeCylinder(CylLength, CylRadius);
			auto errors = Errors{};

			// The tilted cylinder clears the ridge along Z while overlapping both roof-face projections.
			auto c2w = m4x4::Transform(m3x3::RotationDeg(45, 0, 0), v4(0, 0, Sqrt(0.5f) + 2e-6f, 1));
			Check("shallow ridge", cyl, c2w, poly, m4x4::Identity(), nullptr, errors);
		}
		PRUnitTestMethod(CylinderVsCylinder, Quick)
		{
			// A wide upright cylinder whose top cap is flat at z = 0.5
			auto base = collision::ShapeCylinder(1.0f, 2.0f);
			RunPartner({ "cylinder", base, m4x4::Identity(), 0.5f, true });

			// Two cylinders lying side by side with parallel axes touch along a line. The exact parallel-axes test gives the exact axis.
			auto cyl = collision::ShapeCylinder(CylLength, CylRadius);
			auto errors = Errors{};
			auto lie = m3x3::RotationDeg(90, 0, 0);
			auto exp = Expect{ v4::XAxis(), RestDepth, 2, 2 };
			Check("cylinder side-by-side", cyl, m4x4::Transform(lie, v4::Origin()), cyl, m4x4::Transform(lie, v4(2 * CylRadius - RestDepth, 0, 0, 1)), &exp, errors);

			// Crossed cylinders lying on their sides touch at a single point. The crossed-sides test gives the exact axis.
			auto cross = m3x3::RotationDeg(0, 90, 0);
			auto exp_cross = Expect{ v4::ZAxis(), RestDepth, 1, 1 };
			Check("cylinder crossed", cyl, m4x4::Transform(lie, v4::Origin()), cyl, m4x4::Transform(cross, v4(0, 0, 2 * CylRadius - RestDepth, 1)), &exp_cross, errors);
			log_stream() << std::format("cylinder pairs: max depth error={:.2e}, max axis error={:.2e}\n", errors.max_depth_error, errors.max_axis_error);
		}
		PRUnitTestMethod(CylinderVsCylinderClassify, Quick)
		{
			// Classify a pair with the CPU and the GPU (compiled as C++) code. Both must give the same result.
			using EResult = collision::cylinder_pair::EResult;
			auto classify = [](collision::ShapeCylinder const& a, m4x4 const& a2w, collision::ShapeCylinder const& b, m4x4 const& b2w)
			{
				// Compare the CPU result with the GPU result
				auto cpu = collision::cylinder_pair::Classify(a2w.pos, a2w.z, a.m_hlength, a.m_radius, b2w.pos, b2w.z, b.m_hlength, b.m_radius);
				float3 gpu_axis;
				float gpu_depth;
				auto gpu = physics::CylinderPairClassify(a2w.pos.xyz, a2w.z.xyz, a.m_hlength, a.m_radius, b2w.pos.xyz, b2w.z.xyz, b.m_hlength, b.m_radius, gpu_axis, gpu_depth);
				PR_EXPECT(gpu == int(cpu.result));
				if (cpu.result == EResult::Contact && gpu == int(cpu.result))
				{
					PR_EXPECT(FEql(cpu.depth, gpu_depth));
					PR_EXPECT(FEql(cpu.axis, v4(gpu_axis, 0)));
				}
				return cpu;
			};

			auto cyl = collision::ShapeCylinder(CylLength, CylRadius);
			auto errors = Errors{};
			auto lie = m3x3::RotationDeg(90, 0, 0);
			auto cross = m3x3::RotationDeg(0, 90, 0);

			// Exactly parallel axes. Stacked caps use the axial depth, offset side-by-side poses use the radial depth.
			{
				auto b2w = m4x4::Translation(0.3f, 0, 2 * (CylLength * 0.5f) - RestDepth);
				PR_EXPECT(classify(cyl, m4x4::Identity(), cyl, b2w).result == EResult::Contact);
				auto exp = Expect{ v4::ZAxis(), RestDepth, 3, 4 };
				Check("parallel cap", cyl, m4x4::Identity(), cyl, b2w, &exp, errors);
			}
			{
				auto b2w = m4x4::Translation(2 * CylRadius - 0.05f, 0, 0.9f);
				PR_EXPECT(classify(cyl, m4x4::Identity(), cyl, b2w).result == EResult::Contact);
				auto exp = Expect{ v4::XAxis(), 0.05f, 2, 2 };
				Check("parallel side", cyl, m4x4::Identity(), cyl, b2w, &exp, errors);
			}

			// Anti-parallel axes are parallel too. The axis must be exactly reversed, so build the rotation directly.
			{
				auto flip = m4x4{ v4::XAxis(), -v4::YAxis(), -v4::ZAxis(), v4(0, 0.2f, 1.0f - RestDepth, 1) };
				PR_EXPECT(classify(cyl, m4x4::Identity(), cyl, flip).result == EResult::Contact);
				auto exp = Expect{ v4::ZAxis(), RestDepth, 3, 4 };
				Check("anti-parallel cap", cyl, m4x4::Identity(), cyl, flip, &exp, errors);
			}

			// Parallel and exactly separated along the axis or across it
			PR_EXPECT(classify(cyl, m4x4::Identity(), cyl, m4x4::Translation(0, 0, 1.01f)).result == EResult::Separated);
			PR_EXPECT(classify(cyl, m4x4::Identity(), cyl, m4x4::Translation(0, 1.01f, 0)).result == EResult::Separated);
			Check("parallel separated", cyl, m4x4::Identity(), cyl, m4x4::Translation(0, 1.01f, 0), nullptr, errors);

			// Coincident centres have no direction for the axis, so GJK decides
			{
				PR_EXPECT(classify(cyl, m4x4::Identity(), cyl, m4x4::Identity()).result == EResult::Unknown);
				auto big = collision::ShapeCylinder(2.0f, 1.0f);
				PR_EXPECT(classify(big, m4x4::Identity(), cyl, m4x4::Identity()).result == EResult::Unknown);
				collision::Contact c;
				PR_EXPECT(collision::Collide(big, m4x4::Identity(), cyl, m4x4::Identity(), c));
			}

			// Crossed at mid-span: the side overlap is the exact depth, in either pair order
			{
				auto a2w = m4x4::Transform(lie, v4::Origin());
				auto b2w = m4x4::Transform(cross, v4(0.1f, 0.2f, 2 * CylRadius - RestDepth, 1));
				PR_EXPECT(classify(cyl, a2w, cyl, b2w).result == EResult::Contact);
				auto exp = Expect{ v4::ZAxis(), RestDepth, 1, 1 };
				Check("crossed mid-span", cyl, a2w, cyl, b2w, &exp, errors);
				auto exp_flip = Expect{ -v4::ZAxis(), RestDepth, 1, 1 };
				Check("crossed flipped", cyl, b2w, cyl, a2w, &exp_flip, errors);
			}

			// Touching crossed cylinders are classified as in contact with zero depth (contacts need a positive depth, so dispatchers ignore them)
			{
				auto a2w = m4x4::Transform(lie, v4::Origin());
				auto b2w = m4x4::Transform(cross, v4(0, 0, 2 * CylRadius, 1));
				auto r = classify(cyl, a2w, cyl, b2w);
				PR_EXPECT(r.result == EResult::Contact && r.depth == 0);
			}

			// Crossed near the cut end of A: a side point of B, level with the end of A, is still a full overlap inside A, so the side overlap is exact
			{
				auto a2w = m4x4::Transform(lie, v4::Origin());
				auto b2w = m4x4::Transform(cross, v4(0, 0.49f, 2 * CylRadius - RestDepth, 1));
				PR_EXPECT(classify(cyl, a2w, cyl, b2w).result == EResult::Contact);
				auto exp = Expect{ v4::ZAxis(), RestDepth, 1, 2 };
				Check("crossed near end", cyl, a2w, cyl, b2w, &exp, errors);
			}

			// The rim of a tilted cylinder resting on the flat cap of an upright one. The cap normal is the exact axis.
			{
				auto tilt = m3x3::RotationDeg(30, 0, 0);
				auto drop = (CylLength * 0.5f) * Cos(DegreesToRadians(30.0f)) + CylRadius * Sin(DegreesToRadians(30.0f));
				auto b2w = m4x4::Transform(tilt, v4(0.05f, 0, CylLength * 0.5f + drop - RestDepth, 1));
				PR_EXPECT(classify(cyl, m4x4::Identity(), cyl, b2w).result == EResult::Contact);
				auto exp = Expect{ v4::ZAxis(), RestDepth, 1, 2 };
				Check("rim on cap", cyl, m4x4::Identity(), cyl, b2w, &exp, errors);
			}

			// The flat end of an upright cylinder standing on the side of a lying one. The cap normal is the exact axis.
			{
				auto a2w = m4x4::Transform(lie, v4::Origin());
				auto b2w = m4x4::Translation(0.1f, 0.2f, CylRadius + CylLength * 0.5f - RestDepth);
				PR_EXPECT(classify(cyl, a2w, cyl, b2w).result == EResult::Contact);
				auto exp = Expect{ v4::ZAxis(), RestDepth, 1, 2 };
				Check("end on side", cyl, a2w, cyl, b2w, &exp, errors);
				auto exp_flip = Expect{ -v4::ZAxis(), RestDepth, 1, 2 };
				Check("end on side flipped", cyl, b2w, cyl, a2w, &exp_flip, errors);
			}

			// The rim of a tilted cylinder pressed into the side of a lying one, with the deepest rim point over the top line of the lying cylinder.
			// The radial of the lying cylinder through that rim point is the exact axis.
			{
				auto a2w = m4x4::Transform(lie, v4::Origin());
				auto tilt = m3x3::RotationDeg(0, 30, 0);
				auto rim = collision::cylinder_pair::SupportPoint(v4::Origin(), tilt.z.w0(), CylLength * 0.5f, CylRadius, -v4::ZAxis(), v4::Origin(), 0.0f);
				auto b2w = m4x4::Transform(tilt, v4(-rim.x, 0.1f, CylRadius - rim.z - RestDepth, 1));
				PR_EXPECT(classify(cyl, a2w, cyl, b2w).result == EResult::Contact);
				auto exp = Expect{ v4::ZAxis(), RestDepth, 1, 2 };
				Check("rim on side", cyl, a2w, cyl, b2w, &exp, errors);
			}

			// The rim of a wider, tilted and yawed cylinder pressed into the side of a thin lying one. The exact axis is perpendicular to the thin
			// cylinder's axis, through the rim point nearest to it. The rim point is placed so that 'n' and 'RestDepth' are exact.
			{
				auto thin = collision::ShapeCylinder(2.0f, 0.15f);
				auto a2w = m4x4::Transform(cross, v4::Origin());
				auto n = v4(0, Sin(DegreesToRadians(10.0f)), Cos(DegreesToRadians(10.0f)), 0);
				auto ub = Normalise(v4(0.4f, -0.5f, 0.77f, 0));
				auto bx = Normalise(Cross(v4::YAxis(), ub).w0());
				auto by = Cross(ub, bx).w0();
				auto rim = collision::cylinder_pair::SupportPoint(v4::Origin(), ub, CylLength * 0.5f, CylRadius, -n, v4::Origin(), 0.0f);
				auto b2w = m4x4{ bx, by, ub, v4(0.1f, 0, 0, 1) + (thin.m_radius - RestDepth) * n - rim.w0() };
				PR_EXPECT(classify(thin, a2w, cyl, b2w).result == EResult::Contact);
				auto exp = Expect{ n, RestDepth, 1, 2 };
				Check("wide rim on thin side", thin, a2w, cyl, b2w, &exp, errors);
			}

			// Nearly parallel axes lying side by side. The line between the closest points of the axes is the exact axis.
			{
				auto b2w = m4x4::Transform(m3x3::RotationDeg(0.01f, 0, 0), v4(2 * CylRadius - RestDepth, 0, 0, 1));
				PR_EXPECT(classify(cyl, m4x4::Identity(), cyl, b2w).result == EResult::Contact);
				auto exp = Expect{ v4::XAxis(), RestDepth, 2, 2 };
				Check("nearly parallel side", cyl, m4x4::Identity(), cyl, b2w, &exp, errors);
			}

			// The crossed result does not depend on the world frame
			{
				auto w = m4x4::Transform(Normalise(v4(1, 2, 3, 0)), 0.7f, v4(12, -40, 3, 1));
				auto a2w = w * m4x4::Transform(lie, v4::Origin());
				auto b2w = w * m4x4::Transform(cross, v4(0.1f, 0.2f, 2 * CylRadius - RestDepth, 1));
				PR_EXPECT(classify(cyl, a2w, cyl, b2w).result == EResult::Contact);
				auto exp = Expect{ w * v4::ZAxis(), RestDepth, 1, 1 };
				Check("crossed transformed", cyl, a2w, cyl, b2w, &exp, errors, 2e-3f, 2e-3f);
			}
			log_stream() << std::format("cylinder classify: max depth error={:.2e}, max axis error={:.2e}\n", errors.max_depth_error, errors.max_axis_error);
		}
		PRUnitTestMethod(CylinderVsCylinderRandomPoses, Quick)
		{
			// Random cylinder pairs near contact. Every certified depth must be the true minimum overlap: no sampled direction may
			// separate the cylinders by less. Every certified separation must also be a GJK miss.
			using EResult = collision::cylinder_pair::EResult;
			using namespace collision::cylinder_pair;
			auto rng = std::default_random_engine(3);
			auto unit = std::uniform_real_distribution<float>(-1.0f, 1.0f);
			auto size = std::uniform_real_distribution<float>(0.1f, 1.0f);

			// Directions spread evenly over the sphere for the brute-force minimum overlap
			auto dirs = std::vector<v4>{};
			for (int i = 0, n = 4000; i != n; ++i)
			{
				auto z = 1.0f - 2.0f * (i + 0.5f) / n;
				auto r = Sqrt(std::max(0.0f, 1.0f - z * z));
				auto phi = i * 2.399963f;
				dirs.push_back(v4(r * Cos(phi), r * Sin(phi), z, 0));
			}

			int counts[3] = {};
			auto worst = 0.0f;
			for (int i = 0; i != 2000; ++i)
			{
				// Mix exactly parallel, exactly crossed, and random orientations
				auto a = collision::ShapeCylinder(2 * size(rng), size(rng));
				auto b = collision::ShapeCylinder(2 * size(rng), size(rng));
				auto rot_a = m3x3::Rotation(Normalise(v3(unit(rng), unit(rng), unit(rng)) + v3(1e-3f, 0, 0)), unit(rng) * 3.0f);
				auto rot_b = rot_a;
				switch (i % 3)
				{
					case 0: { break; }
					case 1: { rot_b = rot_a * m3x3::RotationDeg(90, 0, 0); break; }
					case 2: { rot_b = m3x3::Rotation(Normalise(v3(unit(rng), unit(rng), unit(rng)) + v3(0, 1e-3f, 0)), unit(rng) * 3.0f); break; }
					default: { throw std::runtime_error("Unknown orientation mix"); }
				}
				auto reach = a.m_hlength + a.m_radius + b.m_hlength + b.m_radius;
				auto a2w = m4x4::Transform(rot_a, v4::Origin());
				auto b2w = m4x4::Transform(rot_b, (v4(unit(rng), unit(rng), unit(rng), 0) * 0.6f * reach).w1());
				auto ca = a2w.pos, ua = a2w.z, cb = b2w.pos, ub = b2w.z;
				auto d = (cb - ca).w0();
				auto overlap = [&](v4 n)
				{
					// Overlap of the projections onto 'n'
					return Support(ua, a.m_hlength, a.m_radius, n) + Support(ub, b.m_hlength, b.m_radius, n) - Abs(Dot3(d, n));
				};

				auto r = Classify(ca, ua, a.m_hlength, a.m_radius, cb, ub, b.m_hlength, b.m_radius);
				counts[int(r.result)]++;
				switch (r.result)
				{
					case EResult::Unknown:
					{
						break;
					}
					case EResult::Separated:
					{
						collision::Contact c;
						PR_EXPECT(!collision::GjkCollide(a, a2w, b, b2w, c));
						break;
					}
					case EResult::Contact:
					{
						// The axis points from A to B and achieves the depth; no direction overlaps less
						PR_EXPECT(Dot3(r.axis, d) >= 0);
						PR_EXPECT(Abs(overlap(r.axis) - r.depth) <= 1e-4f);
						auto min_overlap = std::numeric_limits<float>::max();
						for (auto n : dirs)
							min_overlap = std::min(min_overlap, overlap(n));

						worst = std::max(worst, r.depth - min_overlap);
						PR_EXPECT(r.depth <= min_overlap + 1e-4f);
						break;
					}
					default:
					{
						throw std::runtime_error("Unknown cylinder pair classification");
					}
				}
			}
			log_stream() << std::format("random cylinder pairs: unknown={} separated={} contact={} worst excess depth={:.2e}\n", counts[0], counts[1], counts[2], worst);
			PR_EXPECT(counts[1] > 0 && counts[2] > 0);
		}
		PRUnitTestMethod(RollingOnLargeBox, Quick)
		{
			// A cylinder lying on a ground-sized box must give the same line contact at every roll angle.
			// The box is much larger than the cylinder, so a small error in the contact axis gives a large error in the box's projection.
			auto cyl = collision::ShapeCylinder(1.2f, 0.3f);
			auto ground = collision::ShapeBox(v4{ 200, 200, 10, 0 });
			auto g2w = m4x4::Translation(-30, 40, -5);
			auto errors = Errors{};
			auto exp = Expect{ -v4::ZAxis(), 0.006f, 2, 2 };
			for (int i = 0; i != 360; ++i)
			{
				auto roll = m3x3::RotationDeg(float(i), 0, 0) * m3x3::RotationDeg(0, 90, 0);
				auto c2w = m4x4::Transform(roll, v4(-8.0f, -24.0f + i * 0.0667f, 0.3f - 0.006f, 1));
				Check(std::format("roll {}", i), cyl, c2w, ground, g2w, &exp, errors);
			}
			log_stream() << std::format("rolling: max depth error={:.2e}, max axis error={:.2e}\n", errors.max_depth_error, errors.max_axis_error);

			// Random lying poses on a ground-sized box, through both the CPU and the GPU collision code.
			// The box coordinates are tens of metres, so this checks that the depth stays accurate at the float precision of those coordinates.
			{
				auto g = collision::ShapeBox(v4{ 107, 107, 10, 0 });
				hlsl::StructuredBuffer<float4> verts;
				hlsl::StructuredBuffer<GpuPolytopeFace> faces;
				hlsl::StructuredBuffer<GpuPolytopeEdge> edges;
				auto sa = PackShape(cyl, verts, &faces, &edges);
				auto sb = PackShape(g, verts, &faces, &edges);
				auto rng = std::default_random_engine(1);
				auto roll = std::uniform_real_distribution<float>(0, 360);
				auto tilt = std::uniform_real_distribution<float>(-0.1f, 0.1f);
				auto pos = std::uniform_real_distribution<float>(-30, 30);
				auto dep = std::uniform_real_distribution<float>(0.002f, 0.008f);
				auto max_depth_error = 0.0f;
				auto min_axis_dot = 1.0f;
				auto max_point_dist = 0.0f;
				for (int i = 0; i != 20000; ++i)
				{
					// Pose the cylinder in world space. The deepest point is on the lower rim of the lower cap.
					auto rot = m3x3::RotationDeg(roll(rng), 0, 0) * m3x3::RotationDeg(0, 90 + tilt(rng), 0);
					auto d = dep(rng);
					auto o2w = m4x4::Transform(rot, v4(pos(rng), pos(rng), 0.3f - d, 1));
					auto az = Abs(o2w.z.z);
					auto expect_depth = d - 0.3f + 0.6f * az + 0.3f * Sqrt(1 - az * az);

					// Collide in the cylinder's frame, as the GPU detector does
					auto b2a = InvertOrthonormal(o2w) * m4x4::Translation(0, 0, -5);
					auto down = InvertOrthonormal(o2w) * -v4::ZAxis();
					auto gc = GpuContact{};
					physics::CollideShapes(sa, m4x4::Identity(), sb, b2a, verts, faces, edges, gc);
					auto cc = collision::Contact{};
					collision::Collide(cyl, m4x4::Identity(), g, b2a, cc);
					for (auto const& c : { To<collision::Contact>(gc), cc })
					{
						PR_EXPECT(c.contact());
						max_depth_error = std::max(max_depth_error, Abs(c.m_depth - expect_depth));
						min_axis_dot = std::min(min_axis_dot, Dot(c.m_axis, down));
						for (auto const& p : c.Points())
							max_point_dist = std::max(max_point_dist, Length(p.w0()));
					}
				}
				log_stream() << std::format("random poses: max depth error={:.2e}, min axis dot={:.7f}, max point distance={:.4f}\n", max_depth_error, min_axis_dot, max_point_dist);
				PR_EXPECT(max_depth_error < 2e-4f);
				PR_EXPECT(min_axis_dot > 0.9999f);
				PR_EXPECT(max_point_dist < 0.68f);
			}
		}

		// Overlap of a cylinder and a convex vertex set along the world axis 'n' (pointing from the cylinder toward the vertices).
		// The penetration depth of two convex shapes is the minimum of this over all axes; a negative value means 'n' separates them.
		static float SatOverlap(collision::ShapeCylinder const& cyl, m4x4 const& c2w, std::span<v4 const> verts, v4 n)
		{
			// Cylinder support along 'n', plus the vertex set's minimum along 'n'
			auto nl = InvertOrthonormal(c2w) * n;
			auto cyl_max = Dot3(c2w.pos, n) + cyl.m_hlength * Abs(nl.z) + cyl.m_radius * Sqrt(Sqr(nl.x) + Sqr(nl.y));
			auto vert_min = +limits<float>::max();
			for (auto const& v : verts)
				vert_min = std::min(vert_min, Dot3(v, n));

			return cyl_max - vert_min;
		}

		// Brute-force minimum of 'SatOverlap' over all axes: a dense sphere of directions, then a shrinking local search from the best one.
		// The result is an upper bound on the true depth (or a lower bound on the separation), accurate to the local search tolerance.
		static float ReferenceOverlap(collision::ShapeCylinder const& cyl, m4x4 const& c2w, std::span<v4 const> verts)
		{
			// Sample directions evenly over the sphere
			constexpr int N = 2000;
			auto best = +limits<float>::max();
			auto best_n = v4::ZAxis();
			for (int i = 0; i != N; ++i)
			{
				auto z = 1.0f - 2.0f * (i + 0.5f) / N;
				auto rho = Sqrt(1.0f - z * z);
				auto phi = i * 2.39996323f;
				auto n = v4(rho * Cos(phi), rho * Sin(phi), z, 0);
				auto o = SatOverlap(cyl, c2w, verts, n);
				if (o < best)
				{
					best = o;
					best_n = n;
				}
			}

			// Refine by stepping along two perpendicular directions, halving the step when no move improves
			for (auto step = 0.05f; step > 1e-5f;)
			{
				auto t0 = Perpendicular(best_n);
				auto t1 = Cross(best_n, t0);
				auto improved = false;
				for (auto const& dir : { t0, -t0, t1, -t1 })
				{
					auto n = Normalise(best_n + step * dir);
					auto o = SatOverlap(cyl, c2w, verts, n);
					if (o < best)
					{
						best = o;
						best_n = n;
						improved = true;
					}
				}
				if (!improved)
					step *= 0.5f;
			}
			return best;
		}

		// Collide a cylinder in random poses around a partner, through the CPU and GPU code, and compare with the brute-force reference.
		// 'verts' are the partner's world-space vertices.
		void RandomCylinderSat(std::string_view label, collision::Shape const& partner, m4x4 const& p2w, std::span<v4 const> verts, float size, int seed)
		{
			// Pack the shapes for the GPU code
			auto cyl = collision::ShapeCylinder(1.0f, 0.25f);
			hlsl::StructuredBuffer<float4> gverts;
			hlsl::StructuredBuffer<GpuPolytopeFace> gfaces;
			hlsl::StructuredBuffer<GpuPolytopeEdge> gedges;
			auto sa = PackShape(cyl, gverts, &gfaces, &gedges);
			auto sb = PackShape(partner, gverts, &gfaces, &gedges);

			// Random cylinder orientations, at distances from touching deeply to clearly separated
			auto rng = std::default_random_engine(seed);
			auto ang = std::uniform_real_distribution<float>(0, 360);
			auto dir = std::uniform_real_distribution<float>(-1, 1);
			auto dist = std::uniform_real_distribution<float>(0.3f * size, 1.6f * size);
			auto contacts = 0;
			auto separations = 0;
			auto max_excess = 0.0f;
			auto max_consistency = 0.0f;
			auto max_cpu_gpu = 0.0f;
			for (int i = 0; i != 400; ++i)
			{
				// Pose the cylinder
				auto rot = m3x3::RotationDeg(ang(rng), ang(rng), ang(rng));
				auto offset = Normalise(v4(dir(rng), dir(rng), dir(rng), 0), v4::ZAxis()) * dist(rng);
				auto c2w = m4x4::Transform(rot, (p2w.pos + offset).w1());
				auto reference = ReferenceOverlap(cyl, c2w, verts);

				// Skip near-touching poses, where the contact decision depends on rounding
				if (Abs(reference) < 1e-4f)
					continue;

				// Run both implementations
				auto gc = GpuContact{};
				physics::CollideShapes(sa, c2w, sb, p2w, gverts, gfaces, gedges, gc);
				auto gpu = To<collision::Contact>(gc);
				auto cpu = collision::Contact{};
				collision::Collide(cyl, c2w, partner, p2w, cpu);

				// A separated pose must have no contact. A touching pose must have contact, because every tested overlap is exact.
				auto ok = true;
				for (auto const* c : { &cpu, &gpu })
					ok &= c->contact() == (reference > 0);

				if (!ok)
					log_stream() << std::format("{} pose {}: reference={:.6f} cpu={} gpu={}\n", label, i, reference, cpu.contact(), gpu.contact());

				PR_EXPECT(ok);
				if (!ok || reference < 0)
				{
					++separations;
					continue;
				}

				// The reported depth is exact along the reported axis, and no deeper than the true minimum.
				++contacts;
				for (auto const* c : { &cpu, &gpu })
				{
					auto consistency = Abs(SatOverlap(cyl, c2w, verts, c->m_axis) - c->m_depth);
					auto excess = c->m_depth - reference;
					max_consistency = std::max(max_consistency, consistency);
					max_excess = std::max(max_excess, excess);
					if (consistency > 1e-4f || excess > 1e-3f)
						log_stream() << std::format("{} pose {}: depth={:.6f} reference={:.6f} consistency={:.2e}\n", label, i, c->m_depth, reference, consistency);

					PR_EXPECT(consistency <= 1e-4f);
					PR_EXPECT(excess <= 1e-3f);
				}

				// The CPU and GPU implementations agree
				auto cpu_gpu = Abs(cpu.m_depth - gpu.m_depth);
				max_cpu_gpu = std::max(max_cpu_gpu, cpu_gpu);
				PR_EXPECT(cpu_gpu <= 1e-4f);
			}
			log_stream() << std::format("{}: contacts={} separated={} max excess depth={:.2e} max axis consistency={:.2e} max cpu-gpu={:.2e}\n",
				label, contacts, separations, max_excess, max_consistency, max_cpu_gpu);
			PR_EXPECT(contacts > 50 && separations > 50);
		}

		PRUnitTestMethod(CylinderSatRandomPoses, Quick)
		{
			// A rock-like hull from 48 noisy points on an ellipsoid
			{
				auto rng = std::default_random_engine(7);
				auto dir = std::uniform_real_distribution<float>(-1, 1);
				auto noise = std::uniform_real_distribution<float>(0.85f, 1.0f);
				std::vector<v4> pts;
				for (; pts.size() != 48;)
				{
					auto d = v4(dir(rng), dir(rng), dir(rng), 0);
					if (LengthSq(d) < 1e-4f || LengthSq(d) > 1)
						continue;

					d = Normalise(d) * noise(rng);
					pts.push_back(v4(1.2f * d.x, 0.9f * d.y, 0.7f * d.z, 1));
				}
				auto poly_buf = collision::BuildPolytopeFromPoints(pts);
				auto& poly = poly_buf.as<collision::ShapePolytope>();
				auto p2w = m4x4::Transform(m3x3::RotationDeg(20, 35, 50), v4(3, -2, 1, 1));
				std::vector<v4> world;
				for (auto const& v : poly.verts())
					world.push_back(p2w * poly.m_base.m_s2r * v);

				RandomCylinderSat("rock", poly.m_base, p2w, world, 1.2f, 1);
			}

			// A box
			{
				auto box = collision::ShapeBox(v4{ 1.6f, 1.0f, 0.6f, 0 });
				auto b2w = m4x4::Transform(m3x3::RotationDeg(10, -40, 70), v4(-1, 2, 0.5f, 1));
				std::vector<v4> world;
				for (int i = 0; i != 8; ++i)
					world.push_back(b2w * v4((i & 1) ? 0.8f : -0.8f, (i & 2) ? 0.5f : -0.5f, (i & 4) ? 0.3f : -0.3f, 1));

				RandomCylinderSat("box", box, b2w, world, 0.9f, 2);
			}

			// A two-sided triangle
			{
				auto tri = collision::ShapeTriangle(v4(-1, -0.8f, 0.1f, 1), v4(1.2f, -0.6f, -0.1f, 1), v4(0.1f, 1.1f, 0, 1));
				auto t2w = m4x4::Transform(m3x3::RotationDeg(-25, 15, 5), v4(0.5f, 0.5f, -1, 1));
				std::vector<v4> world;
				for (auto const& v : { tri.m_v.x, tri.m_v.y, tri.m_v.z })
					world.push_back(t2w * tri.m_base.m_s2r * v.w1());

				RandomCylinderSat("triangle", tri, t2w, world, 1.0f, 3);
			}
		}
	};

	// Shape-level queries for the cylinder: bounds, support, closest point, mass, ray cast, and surface sampling.
	PRUnitTestClass(CylinderShapeTests)
	{
		// Build a closed prism with 'sides' sides that approximates a cylinder of the given size.
		static byte_data<16> Prism(float length, float radius, int sides)
		{
			// Place the rim points of both caps around the Z axis
			auto pts = std::vector<v4>{};
			for (int i = 0; i != sides; ++i)
			{
				auto ang = constants<float>::tau * i / sides;
				pts.push_back(v4(radius * std::cos(ang), radius * std::sin(ang), -0.5f * length, 1));
				pts.push_back(v4(radius * std::cos(ang), radius * std::sin(ang), +0.5f * length, 1));
			}
			return collision::BuildPolytopeFromPoints(pts);
		}

		PRUnitTestMethod(BoundsSupportAndClosestPoint, Quick)
		{
			auto cyl = collision::ShapeCylinder(2.0f, 0.5f);

			// The bounding box is tight on the radius and half-length
			PR_EXPECT(FEql(cyl.m_base.m_bbox.m_radius, v4(0.5f, 0.5f, 1.0f, 0)));

			// Support points lie on the rim of the cap facing the direction
			int id;
			PR_EXPECT(FEql(collision::SupportVertex(cyl, v4(1, 0, 1, 0), 0, id), v4(0.5f, 0, 1, 1)));
			PR_EXPECT(FEql(collision::SupportVertex(cyl, v4(0, -1, -1, 0), 0, id), v4(0, -0.5f, -1, 1)));
			PR_EXPECT(FEql(collision::SupportVertex(cyl, v4(0, 0, 1, 0), 0, id), v4(0, 0, 1, 1)));

			// Closest points clamp to the side, the cap, and the rim. Inside points are their own closest point.
			auto dist = 0.0f;
			auto closest = v4{};
			collision::ClosestPoint(cyl, v4(2, 0, 0, 1), dist, closest);
			PR_EXPECT(FEql(dist, 1.5f) && FEql(closest, v4(0.5f, 0, 0, 1)));
			collision::ClosestPoint(cyl, v4(0, 0, 3, 1), dist, closest);
			PR_EXPECT(FEql(dist, 2.0f) && FEql(closest, v4(0, 0, 1, 1)));
			collision::ClosestPoint(cyl, v4(0, 1.5f, 2, 1), dist, closest);
			PR_EXPECT(FEql(dist, std::sqrt(2.0f)) && FEql(closest, v4(0, 0.5f, 1, 1)));
			collision::ClosestPoint(cyl, v4(0.1f, 0.1f, 0.2f, 1), dist, closest);
			PR_EXPECT(dist == 0 && FEql(closest, v4(0.1f, 0.1f, 0.2f, 1)));
		}
		PRUnitTestMethod(MassProperties, Quick)
		{
			// A fine prism converges to the cylinder, so it is an independent check of the closed-form mass and inertia
			auto cyl = collision::ShapeCylinder(2.0f, 0.5f);
			auto prism_buf = Prism(2.0f, 0.5f, 120);
			auto const& prism = prism_buf.as<collision::ShapePolytope>();
			for (auto dist : { EMassDistribution::Solid, EMassDistribution::Shell })
			{
				auto mp_cyl = CalcMassProperties(cyl, 3.0f, dist);
				auto mp_poly = CalcMassProperties(prism, 3.0f, dist);
				log_stream() << std::format("dist={} mass cyl={} prism={}, Ixx cyl={} prism={}, Izz cyl={} prism={}\n",
					static_cast<int>(dist), mp_cyl.m_mass, mp_poly.m_mass,
					mp_cyl.m_os_unit_inertia.x.x, mp_poly.m_os_unit_inertia.x.x, mp_cyl.m_os_unit_inertia.z.z, mp_poly.m_os_unit_inertia.z.z);
				PR_EXPECT(FEqlRelative(mp_cyl.m_mass, mp_poly.m_mass, 2e-3f));
				PR_EXPECT(FEqlRelative(mp_cyl.m_os_unit_inertia, mp_poly.m_os_unit_inertia, 2e-3f));
				PR_EXPECT(FEqlAbsolute(mp_cyl.m_centre_of_mass, v4::Zero(), 1e-6f));
			}

			// Closed form of the solid cylinder
			auto pi = constants<float>::tau_by_2;
			auto solid = CalcMassProperties(cyl, 3.0f, EMassDistribution::Solid);
			PR_EXPECT(FEqlRelative(solid.m_mass, 3.0f * pi * 0.25f * 2.0f, 1e-5f));
			PR_EXPECT(FEqlRelative(solid.m_os_unit_inertia.x.x, (3 * 0.25f + 4.0f) / 12.0f, 1e-5f));
			PR_EXPECT(FEqlRelative(solid.m_os_unit_inertia.z.z, 0.5f * 0.25f, 1e-5f));
		}
		PRUnitTestMethod(RayCast, Quick)
		{
			auto cyl = collision::ShapeCylinder(1.0f, 0.5f);

			// Down the axis through both caps
			auto r = collision::RayCast(collision::Ray(v4(0, 0, 2, 1), v4(0, 0, -4, 0)), cyl);
			PR_EXPECT(r.m_shape != nullptr && FEql(r.m_t0, 0.375f) && FEql(r.m_t1, 0.625f) && FEql(r.m_normal, v4(0, 0, 1, 0)));

			// Through the side
			r = collision::RayCast(collision::Ray(v4(2, 0, 0, 1), v4(-4, 0, 0, 0)), cyl);
			PR_EXPECT(r.m_shape != nullptr && FEql(r.m_t0, 0.375f) && FEql(r.m_t1, 0.625f) && FEql(r.m_normal, v4(1, 0, 0, 0)));

			// Just above the cap misses, and a thick ray reaches it
			r = collision::RayCast(collision::Ray(v4(2, 0, 0.6f, 1), v4(-4, 0, 0, 0)), cyl);
			PR_EXPECT(r.m_shape == nullptr);
			r = collision::RayCast(collision::Ray(v4(2, 0, 0.6f, 1), v4(-4, 0, 0, 0), 0.2f), cyl);
			PR_EXPECT(r.m_shape != nullptr);

			// Passing beside the curved side misses
			r = collision::RayCast(collision::Ray(v4(2, 0.6f, 0, 1), v4(-4, 0, 0, 0)), cyl);
			PR_EXPECT(r.m_shape == nullptr);
		}
		PRUnitTestMethod(SurfacePlan, Quick)
		{
			// The surface samples cover the two caps and the side exactly, with outward normals on each patch
			auto cyl = collision::ShapeCylinder(2.0f, 0.5f);
			auto plan = surface::BuildPlan(cyl.m_base, surface::SampleRequest::Fixed(0.1f));
			auto area = 0.0;
			auto normal_sum = v4::Zero();
			for (uint32_t i = 0; i != plan.m_count; ++i)
			{
				// Each sample lies on the surface and its normal points away from the axis or out of the cap
				auto s = surface::EmitSurfaceSample(plan, i);
				auto on_cap = FEqlAbsolute(Abs(s.m_pos_local.z), 1.0f, 1e-5f) && Len(s.m_pos_local.x, s.m_pos_local.y) <= 0.5f + 1e-5f;
				auto on_side = FEqlAbsolute(Len(s.m_pos_local.x, s.m_pos_local.y), 0.5f, 1e-5f) && Abs(s.m_pos_local.z) <= 1.0f + 1e-5f;
				PR_EXPECT(on_cap || on_side);
				PR_EXPECT(Dot(s.m_normal_local, s.m_pos_local.w0()) > 0);
				area += s.m_darea;
				normal_sum += s.m_normal_local * s.m_darea;
			}
			auto pi = constants<double>::tau_by_2;
			auto expected = 2 * pi * 0.25 + 2 * pi * 0.5 * 2.0;
			log_stream() << std::format("surface samples={} area={} expected={}\n", plan.m_count, area, expected);
			PR_EXPECT(std::abs(area - expected) < 1e-4 * expected);
			PR_EXPECT(Length(normal_sum) < 1e-3f);
		}
	};
}
#endif
