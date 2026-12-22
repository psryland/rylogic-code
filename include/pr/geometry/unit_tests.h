//********************************
// Geometry
//  Copyright (c) Rylogic Ltd 2014
//********************************
#pragma once

#if PR_UNITTESTS
#include "pr/common/unittests.h"
#include "pr/math/math.h"
#include "pr/geometry/point.h"
#include "pr/geometry/distance.h"
#include "pr/geometry/closest_point.h"
#include "pr/geometry/vessel.h"
#include "pr/geometry/exclusion_volumes.h"
namespace pr::geometry
{
	// Independent clipping, geometric partition and material boundary checks.
	PRUnitTestClass(VesselTests)
	{
		// A simplex cut at half its height leaves a similar dry simplex of one eighth the volume.
		PRUnitTestMethod(SimplexAndRigidTransform, Quick)
		{
			// Compare a horizontal cut with the same cut rotated and translated.
			using P = Reservoir::Point;
			auto r = Reservoir{}, transformed = Reservoir{};
			r.Add({P{0,0,0},P{1,0,0},P{0,1,0},P{0,0,1}});
			transformed.Add({P{2,3,4},P{2,3,3},P{2,4,4},P{3,3,4}});
			auto cut = r.Below({0,0,1},0.5);
			auto moved = transformed.Below({1,0,0},2.5);
			PR_EXPECT(std::abs(cut.m_volume - 7.0/48) < 1e-14);
			PR_EXPECT(std::abs(cut.Centroid()->z - 11.0/56) < 1e-14);
			PR_EXPECT(std::abs(moved.m_volume - cut.m_volume) < 1e-14);
			PR_EXPECT(std::abs(moved.Centroid()->x - 2 - cut.Centroid()->z) < 1e-14);
			PR_EXPECT(std::abs(moved.Centroid()->z - 4 + cut.Centroid()->x) < 1e-14);
		}

		// The same tank partitioned at an extra rib must have the same tilted liquid and section.
		PRUnitTestMethod(TankAndSharedFaces, Quick)
		{
			// A 1 x 2 x 0.5 m cavity with the inside floor at Z=0.1.
			VesselRib plain[] = {{-1.1,0.6},{1.1,0.6}};
			VesselRib split[] = {{-1.1,0.6},{0,0.6},{1.1,0.6}};
			auto tank = Vessel(plain,0.6,0.1);
			auto other = Vessel(split,0.6,0.1);
			auto const& cavity = tank.Cavity();
			auto up = Reservoir::Point{0,0,1};
			auto surface = std::vector<Reservoir::Triangle>{};
			auto fill = cavity.Solve(up,0.2,1e-13,0,&surface);
			PR_EXPECT(fill.m_converged && std::abs(fill.m_height-0.2) < 1e-12);
			PR_EXPECT(std::abs(fill.Centroid()->z-0.15) < 1e-12 && !surface.empty());
			PR_EXPECT(std::abs(cavity.Full().m_volume-1) < 1e-13);
			PR_EXPECT(std::abs(tank.MaterialVolume()-0.584) < 1e-13);
			PR_EXPECT(!cavity.Solve(up,0,0,0,&surface).Centroid() && surface.empty());
			PR_EXPECT(std::abs(cavity.Solve(up,cavity.Full().m_volume,0,0,&surface).Centroid()->z-0.35) < 1e-13 && surface.empty());

			// The liquid is a triangular wedge spanning the whole length.
			auto normal = Reservoir::Point{1,0,2} / std::sqrt(5.0);
			auto wedge = cavity.Solve(normal,0.5,1e-13,0);
			auto divided = other.Cavity().Below(normal,wedge.m_height);
			PR_EXPECT(std::abs(wedge.Centroid()->x + 1.0/6) < 1e-12);
			PR_EXPECT(std::abs(wedge.Centroid()->z - 0.1 - 1.0/6) < 1e-12);
			PR_EXPECT(std::abs(divided.m_volume - wedge.m_volume) < 1e-13);
			PR_EXPECT(std::abs(divided.m_moment.x - wedge.m_moment.x) < 1e-13);

			// Exactly one side emits a coplanar shared face.
			other.Cavity().Below({0,1,0},0,&surface);
			auto area = 0.0;
			for (auto const& tri : surface)
			{
				// Every triangle faces the dry half.
				auto signed_area = 0.5 * Cross(tri[1]-tri[0],tri[2]-tri[0]).y;
				PR_EXPECT(signed_area > 0);
				area += signed_area;
			}
			PR_EXPECT(std::abs(area-0.5) < 1e-13);
		}

		// Concave sides retain perpendicular offsets and a closed, outward-wound material surface.
		PRUnitTestMethod(MitresAndMasks, Quick)
		{
			// A waist forces the side mitres out of the rib planes in the neighbouring spans.
			VesselRib ribs[] = {{0,1},{1,0.5},{3,1.5},{4,1.5}};
			auto vessel = Vessel(ribs,0.8,0.1);
			auto signed_volume = 0.0;
			for (auto const& face : vessel.Faces())
			{
				// Integrate the displayed skin independently of the collision prisms.
				signed_volume += Dot(face[0],Cross(face[1],face[2])+Cross(face[2],face[3])) / 6;
			}
			PR_EXPECT(std::abs(signed_volume-vessel.MaterialVolume()) < 1e-12);
			PR_EXPECT(std::abs(vessel.MaterialVolume()+vessel.Cavity().Full().m_volume-6.8) < 1e-12);
			PR_EXPECT(std::abs(vessel.Cavity().Full().m_moment.x) < 1e-13);

			// Exercise the actual convex exclusions across span joins, the inner floor and both end caps.
			auto volumes = std::vector<ExclusionVolume>{};
			for (auto const& mask : vessel.Masks())
				volumes.push_back({.m_shape = EExclusionShape::ConvexHull, .m_mask = 1, .m_hull_points = mask});

			// The centre line is shielded up to the rim but not below the bottom or past the ends.
			auto set = ExclusionSet(volumes);
			PR_EXPECT(set.Contains({0,0.1,0.1},1) && set.Contains({0,3.9,0.79},1));
			PR_EXPECT(!set.Contains({0,0,0.4},1) && !set.Contains({0,4,0.4},1) && !set.Contains({0,2,0},1));
			for (size_t i = 0; i != vessel.Masks().size(); ++i)
			{
				// Compare the signed distances from both mask and inner wall to the corresponding exterior plane.
				auto const& wall = vessel.Walls()[3*i+1];
				auto const& mask = vessel.Masks()[i];
				auto edge = wall[1]-wall[0];
				auto length = std::hypot(edge.x,edge.y);
				PR_EXPECT(std::abs(Cross(edge,mask[1]-wall[0]).z / length - 0.05) < 1e-13);
				PR_EXPECT(std::abs(Cross(edge,wall[3]-wall[0]).z / length - 0.1) < 1e-13);
				PR_EXPECT(mask[0].z > 0 && mask[0].z < wall[0].z && mask[4].z == wall[4].z);
				PR_EXPECT(set.Contains(wall[3],1) && set.Contains(wall[2],1));
				PR_EXPECT(!set.Contains(wall[0],1) && !set.Contains(wall[1],1));
			}
		}

		// Narrow ends, short spans and invalid queries must not be silently repaired.
		PRUnitTestMethod(InvalidInputs, Quick)
		{
			// Cover both transverse collapse and longitudinal reversal.
			VesselRib narrow[] = {{0,0.1},{1,0.1}};
			VesselRib short_span[] = {{0,1},{0.01,1},{1,1}};
			PR_THROWS(Vessel(narrow,1,0.1), std::invalid_argument);
			PR_THROWS(Vessel(short_span,1,0.1), std::invalid_argument);
			auto tank = Vessel(narrow,1,0.01);
			PR_THROWS(tank.Cavity().Below({0,0,0},1), std::invalid_argument);
			PR_THROWS(tank.Cavity().Solve({0,0,1},1,0,0), std::invalid_argument);
		}
	};

	PRUnitTestClass(PointTests)
	{
		PRUnitTestMethod(PointWithinConvexPolygon, Quick)
		{
			v4 poly[] =
			{
				v4(-2.0f, -1.0f, 0.0f, 1.0f),
				v4(+2.5f, -1.5f, 0.0f, 1.0f),
				v4(+2.0f, +0.5f, 0.0f, 1.0f),
				v4(-0.5f, +2.0f, 0.0f, 1.0f),
			};
			PR_EXPECT(PointWithinConvexPolygon(v4::Origin(), poly, _countof(poly)));
			PR_EXPECT(!PointWithinConvexPolygon(poly[0], poly, _countof(poly)));
			PR_EXPECT(!PointWithinConvexPolygon(v4(-1.0f, +2.0f, 0.0f, 1.0f), poly, _countof(poly)));
			PR_EXPECT(PointWithinConvexPolygon(v4(+1.0f, -0.5f, 0.0f, 1.0f), poly, _countof(poly)));
		}
	};
	PRUnitTestClass(DistanceTests)
	{
		PRUnitTestMethod(DistanceSq_PointToLine, Quick)
		{
			auto s = pr::v4(1.0f, 1.0f, 0.0f, 1.0f);
			auto e = pr::v4(3.0f, 2.0f, 0.0f, 1.0f);
			auto a = pr::v4(2.0f, 1.0f, 0.0f, 1.0f);
			PR_EXPECT(FEql(distance::PointToLineSq(s, s, e), 0.0f));
			PR_EXPECT(FEql(distance::PointToLineSq(e, s, e), 0.0f));
			PR_EXPECT(FEql(distance::PointToLineSq((s + e) * 0.5f, s, e), 0.0f));
			PR_EXPECT(FEql(distance::PointToLineSq(a, s, e), Sqr(sin(atan(0.5f)))));
		}
	};
	PRUnitTestClass(ClosestPointTests)
	{
		inline static constexpr bool CreateVisuals = false;

		PRUnitTestMethod(PointToPlane, Quick)
		{
		}
		PRUnitTestMethod(LineToBBox, Quick)
		{
			std::default_random_engine rng;
			for (int i = 0; i != 100; ++i)
			{
				auto bbox = BBox{ Random<v4>(rng, v4::Origin(), 3.0f).w1(), Random<v4>(rng, v4{0.f}, v4{3.f}).w0() };
				auto s = Random<v4>(rng, v4::Origin(), 10.0f).w1();
				auto e = Random<v4>(rng, v4::Origin(), 10.0f).w1();

				v4 pt0, pt1;
				auto sep = closest_point::LineToBBox(s, e, bbox, pt0, pt1);
				//auto dist = -sep.Depth();
				auto axis = sep.SeparatingAxis();

				#if PR_UNITTESTS_VISUALISE
				if constexpr (CreateVisuals)
				{
					pr::ldraw::Builder builder;
					builder.Box("bbox", 0x8000FF00).box(bbox.m_radius.x * 2, bbox.m_radius.y * 2, bbox.m_radius.z * 2).pos(bbox.m_centre);
					builder.Line("line", 0xFFFF0000).line(s, e);
					builder.Box("cp1", 0xFF0000FF).box(0.01f).pos(pt0);
					builder.Box("cp2", 0xFF0000FF).box(0.01f).pos(pt1);
					builder.Line("axis", 0xFF0000FF).line(pt0, pt1);
					builder.Save(temp_dir() / "test.ldr");
				}
				#endif
			}
		}
		PRUnitTestMethod(RayVsTriangle, Quick)
		{
			using namespace pr::ldraw;

			std::default_random_engine rng;
			for (int i = 0; i != 100; ++i)
			{
				auto s = Random<v4>(rng, v4::Origin(), 10.0f).w1();
				auto d = Random<v4>(rng, v4::Origin(), 10.0f).w1() - s;

				auto a = Random<v4>(rng, v4::Origin(), 10.0f).w1();
				auto b = Random<v4>(rng, v4::Origin(), 10.0f).w1();
				auto c = Random<v4>(rng, v4::Origin(), 10.0f).w1();

				auto para = closest_point::RayToTriangle(s, d, a, b, c);
				auto pt0 = s + para.w * d;
				auto pt1 = BaryPoint(a, b, c, para.xyz);

				#if PR_UNITTESTS_VISUALISE
				if constexpr (CreateVisuals)
				{
					Builder builder;
					builder.Line("ray", 0xFFFF0000).style("Direction").line(s, 5 * d);
					builder.Triangle("tri", 0xFF0000FF).tri(a, b, c);
					builder.Point("cp0", 0xFFFFFF00).size(20).pt(pt0);
					builder.Point("cp1", 0xFF00FFFF).size(20).pt(pt1);
					builder.Save(temp_dir() / "geometry.ldr");
				}
				#endif
			}
		}
	};
	PRUnitTestClass(Intersect2DTests)
	{
		PRUnitTestMethod(RayVsRay, Quick)
		{
			v2 pt;
			PR_EXPECT(intersect::RayVsRay(v2{ 0, 2 }, v2{ 2, 0 }, v2{ 0, 0.5f }, v2{ 2, 1.5f }, pt));
			PR_EXPECT(FEql(pt, v2(1, 1)));

			// Parallel
			PR_EXPECT(!intersect::RayVsRay(v2{ 0, 2 }, v2{ 2, 0 }, v2{ 1, 0 }, v2{ 0, 1 }, pt));

			// Colinear
			PR_EXPECT(!intersect::RayVsRay(v2{ 0, 2 }, v2{ 1, 1 }, v2{ 2, 0 }, v2{ 1, 1 }, pt));
		}
		PRUnitTestMethod(LineVsLine, Quick)
		{
			float ta, tb;

			PR_EXPECT(intersect::LineVsLine(v2{ 0, 2 }, v2{ 2, 0 }, v2{ 0, 0.5f }, v2{ 2, 1.5f }, ta, tb));
			PR_EXPECT(FEql(ta, 0.5f));
			PR_EXPECT(FEql(tb, 0.5f));

			// Non-parallel but not crossing
			PR_EXPECT(!intersect::LineVsLine(v2{ 0, 2 }, v2{ 2, 0 }, v2{ 0, 0.5f }, v2{ 0.9f, 0.95f }, ta, tb));

			// Non-parallel but not crossing, other side
			PR_EXPECT(!intersect::LineVsLine(v2{ 0, 2 }, v2{ 2, 0 }, v2{ 1.1f, 1.01f }, v2{ 2, 1.5f }, ta, tb));

			// Parallel
			PR_EXPECT(!intersect::LineVsLine(v2{ 0, 2 }, v2{ 2, 0 }, v2{ 1, 0 }, v2{ 0, 1 }, ta, tb));

			// Colinear - meeting at point
			PR_EXPECT(intersect::LineVsLine(v2{ 0, 2 }, v2{ 1, 1 }, v2{ 2, 0 }, v2{ 1, 1 }, ta, tb));
			PR_EXPECT(FEql(ta, 1.0f));
			PR_EXPECT(FEql(tb, 1.0f));

			// Colinear - overlapping
			PR_EXPECT(intersect::LineVsLine(v2{ 0, 2 }, v2{ 2, 0 }, v2{ 1, 1 }, v2{ 2, 0 }, ta, tb));
			PR_EXPECT(FEql(ta, 0.5f));
			PR_EXPECT(FEql(tb, 1.0f));

			// Colinear - overlapping b within a
			PR_EXPECT(intersect::LineVsLine(v2{ 0, 2 }, v2{ 2, 0 }, v2{ 0.5f, 1.5f }, v2{ 1.5f, 0.5f }, ta, tb));
			PR_EXPECT(FEql(ta, 0.25f));
			PR_EXPECT(FEql(tb, 1.0f));

			// Colinear - overlapping a within b
			PR_EXPECT(intersect::LineVsLine(v2{ 0, 2 }, v2{ 2, 0 }, v2{ -0.5f, 2.5f }, v2{ 2.5f,-0.5f }, ta, tb));
			PR_EXPECT(FEql(ta, 0.0f));
			PR_EXPECT(FEql(tb, 5.f / 6.f));
		}
		PRUnitTestMethod(LineVsBBox, Quick)
		{
		}
	};
	PRUnitTestClass(Intersect3DTests)
	{
		PRUnitTestMethod(LineToBBox, Quick)
		{
			float tmin = 0.0f, tmax = 1.0f;
			auto s = pr::v4(+1.0f, +0.2f, +0.5f, 1.0f);
			auto e = pr::v4(-1.0f, -0.2f, -0.4f, 1.0f);
			auto d = e - s;
			auto bbox = BBox(v4::Origin(), v4(0.25f, 0.15f, 0.2f, 0.0f));

			auto r = intersect::RayVsBBox(s, d, bbox, tmin, tmax);
			PR_EXPECT(r);
			PR_EXPECT(FEqlRelative(s + tmin * d, pr::v4(+0.25f, +0.05f, +0.163f, 1.0f), 0.001f));
			PR_EXPECT(FEqlRelative(s + tmax * d, pr::v4(-0.25f, -0.05f, -0.063f, 1.0f), 0.001f));

			s = pr::v4(+1.0f, +0.2f, -0.22f, 1.0f);
			r = intersect::RayVsBBox(s, d, bbox, tmin, tmax);
			PR_EXPECT(!r);
		}
		PRUnitTestMethod(RayVsSphere, Quick)
		{
			float tmin = 0.0f, tmax = 1.0f;
			auto s = pr::v4(+1.0f, +0.2f, +0.5f, 1.0f);
			auto e = pr::v4(-1.0f, -0.2f, -0.4f, 1.0f);
			auto d = e - s;
			auto rad = 0.3f;

			auto r = intersect::RayVsSphere(s, d, rad, tmin, tmax);
			PR_EXPECT(r);
			PR_EXPECT(FEqlRelative(s + tmin * d, pr::v4(+0.247f, +0.049f, +0.161f, 1.0f), 0.001f));
			PR_EXPECT(FEqlRelative(s + tmax * d, pr::v4(-0.284f, -0.057f, -0.078f, 1.0f), 0.001f));

			s = pr::v4(+1.0f, +0.2f, -0.22f, 1.0f);
			r = intersect::RayVsSphere(s, d, rad, tmin, tmax);
			PR_EXPECT(!r);
		}
		PRUnitTestMethod(BBoxVsPlane, Quick)
		{
			auto p = Plane(v4(0.1f, 0.4f, -0.3f, 1), v4::Normal(0.3f, -0.4f, 0.5f, 0));
			auto b = BBox(v4(0.0f, 0.2f, 0.0f, 1.0f), v4(0.25f, 0.15f, 0.2f, 0));
			auto r = intersect::BBoxVsPlane(b, p);
			PR_EXPECT(r);

			b.m_centre = v4(0.0f, 0.1f, 0.0f, 1.0f);
			r = intersect::BBoxVsPlane(b, p);
			PR_EXPECT(!r);

			b.m_centre = v4(0.0f, 0.4f, -0.7f, 1.0f);
			r = intersect::BBoxVsPlane(b, p);
			PR_EXPECT(r);

			b.m_centre = v4(0.0f, 0.4f, -0.72f, 1.0f);
			r = intersect::BBoxVsPlane(b, p);
			PR_EXPECT(!r);

			// Degenerate cases
			p = Plane(v4::Origin(), v4::XAxis());
			b.m_centre = v4(-0.250001f, 0, 0, 1);
			r = intersect::BBoxVsPlane(b, p);
			PR_EXPECT(!r);

			b.m_centre = v4(-0.2499f, 0, 0, 1);
			r = intersect::BBoxVsPlane(b, p);
			PR_EXPECT(r);

			b.m_centre = v4(+0.2499f, 0, 0, 1);
			r = intersect::BBoxVsPlane(b, p);
			PR_EXPECT(r);

			b.m_centre = v4(+0.250001f, 0, 0, 1);
			r = intersect::BBoxVsPlane(b, p);
			PR_EXPECT(!r);
		}
	};
}
#endif