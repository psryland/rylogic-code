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
#include "pr/geometry/vessel_loft.h"
#include "pr/geometry/exclusion_volumes.h"
namespace pr::geometry
{
	// Independent measurements of the lofted shell, virtual closure and water partition.
	PRUnitTestClass(VesselLoftTests)
	{
		// Compare against a reference box with a one cubic metre interior.
		PRUnitTestMethod(Box, Quick)
		{
			// Include the transom thickness at both ends.
			auto sections = std::vector<VesselLoft::Section>{
				{{0,-1.1,0},{0.6,-1.1,0},{0.6,-1.1,0.6}},
				{{0,+1.1,0},{0.6,+1.1,0},{0.6,+1.1,0.6}},
			};
			auto box = VesselLoft(sections,0.1);
			PR_EXPECT(box.Walls().size() == 5);
			PR_EXPECT(std::abs(box.Cavity().Full().m_volume-1) < 1e-12);
			PR_EXPECT(std::abs(box.MaterialVolume()-0.584) < 1e-12);
			PR_EXPECT(std::abs(box.Cavity().Below({0,0,1},0.35).m_volume-0.5) < 1e-12);
			auto volumes = std::vector<ExclusionVolume>{};
			for (auto const& mask : box.Masks())
				volumes.push_back({.m_shape = EExclusionShape::ConvexHull, .m_mask = 1, .m_hull_points = mask});

			// Exercise the consumer's actual convex mask queries at the floor, end and side.
			auto set = ExclusionSet(volumes);
			PR_EXPECT(set.Contains({0,0,0.1},1) && !set.Contains({0,0,0},1));
			PR_EXPECT(set.Contains({0,1,0.3},1) && !set.Contains({0,1.1,0.3},1));
			PR_EXPECT(set.Contains({0.5,0,0.3},1) && !set.Contains({0.6,0,0.3},1));
			PR_THROWS(VesselLoft(sections,0.6),std::invalid_argument);
			PR_THROWS(VesselLoft(sections,0.1,false).Cavity(),std::logic_error);

			// Far from the origin, half the stock rounds onto the outer floor in single precision while the full stock does not.
			for (auto& section : sections)
				for (auto& p : section)
					p.z += 1e6;

			PR_THROWS(VesselLoft(sections,0.04),std::invalid_argument);
			PR_THROWS(VesselLoft(sections,0.04,false),std::invalid_argument);
		}

		// The centre of the cargo bay must not have a longitudinal contact seam.
		PRUnitTestMethod(PuntContacts, Quick)
		{
			// Two tapered ends and a level middle span with a flat floor.
			auto sections = std::vector<VesselLoft::Section>{};
			for (auto [y,w] : {std::pair{-1.2,0.33},std::pair{-0.6,0.55},std::pair{0.6,0.55},std::pair{1.2,0.33}})
				sections.push_back({{0,y,0},{w,y,0},{w,y,0.36}});

			auto boat = VesselLoft(sections,0.04);
			auto floors = 0;
			for (auto const& wall : boat.Walls())
			{
				// A full-width floor has vertices on both sides of X=0 and none above the inside floor.
				auto left = std::ranges::min(wall,{},&VesselLoft::Point::x).x;
				auto right = std::ranges::max(wall,{},&VesselLoft::Point::x).x;
				auto top = std::ranges::max(wall,{},&VesselLoft::Point::z).z;
				if (left < 0 && right > 0 && top <= 0.04)
					++floors;
			}
			PR_EXPECT(floors == 3);
			PR_EXPECT(boat.Walls().size() == 11);
		}

		// Two vertical stems form a diamond in plan without closing the opening between them.
		PRUnitTestMethod(SharpEnds, Quick)
		{
			// The two triangular footprints together cover one square metre.
			auto sections = std::vector<VesselLoft::Section>{
				{{0,-1,0},{0,-1,0},{0,-1,0.4}},
				{{0,0,0},{0.5,0,0},{0.5,0,0.4}},
				{{0,1,0},{0,1,0},{0,1,0.4}},
			};
			auto boat = VesselLoft(sections,0.04);
			auto volume = 0.0;
			for (auto const& tri : boat.Faces())
			{
				// Reject degenerate skin and a doubled internal end face.
				auto normal = Cross(tri[1]-tri[0],tri[2]-tri[0]);
				PR_EXPECT(Dot(normal,normal) > 0);
				volume += Dot(tri[0],normal) / 6;
			}
			PR_EXPECT(std::abs(volume-boat.MaterialVolume()) < 1e-12);
			PR_EXPECT(std::abs(volume+boat.Cavity().Full().m_volume-0.4) < 1e-12);
			auto volumes = std::vector<ExclusionVolume>{};
			for (auto const& mask : boat.Masks())
				volumes.push_back({.m_shape = EExclusionShape::ConvexHull, .m_mask = 1, .m_hull_points = mask});

			// The interior stays wettable but the solid ends contain no water cells.
			auto set = ExclusionSet(volumes);
			PR_EXPECT(set.Contains({0,0,0.2},1));
			for (auto sign : {-1,+1})
				PR_EXPECT(!set.Contains({0,sign*0.99,0.2},1));

			// Sweep both ends through the solid-to-hollow transition, including widths authored in single precision.
			// The outer volume is the area of two trapezoids times height.
			for (int mm = 1; mm != 101; ++mm)
			{
				for (auto width : {mm / 1000.0, double(mm / 1000.0f)})
				{
					// No intermediate width may lose material or count a hidden transverse face.
					auto blunt = sections;
					for (auto i : {0,2})
						blunt[i][1].x = blunt[i][2].x = width;

					auto loft = VesselLoft(blunt,0.04);
					auto skin = 0.0;
					for (auto const& face : loft.Faces())
						skin += Dot(face[0],Cross(face[1],face[2])) / 6;

					PR_EXPECT(std::abs(skin-loft.MaterialVolume()) < 1e-12);
					PR_EXPECT(std::abs(skin+loft.Cavity().Full().m_volume-(1+2*width)*0.4) < 1e-12);
				}
			}

			// A rising stem still reaches the authored height, even next to a curved rib.
			sections[2][0].z = sections[2][1].z = 0.08;
			sections[2][2].z = 0.5;
			sections[1][1] = {0.4,0,0.14};
			PR_EXPECT(VesselLoft(sections,0.04).Cavity().Full().m_volume > 0);
			sections[1][1].x = sections[1][2].x = 0;
			PR_THROWS(VesselLoft(sections,0.04),std::invalid_argument);
		}

		// Cross-section landmarks can move from flat stock to a V and a faceted curve.
		PRUnitTestMethod(RisingBow, Quick)
		{
			// The keel, chine and rim move independently. Each half retains the same number of landmarks.
			auto sections = std::vector<VesselLoft::Section>{
				{{0,-1,0},{0.3,-1,0},{0.6,-1,0},{0.6,-1,0.6}},
				{{0,0,0},{0.3,0,0.05},{0.55,0,0.2},{0.6,0,0.65}},
				{{0,1,0.1},{0.25,1,0.225},{0.5,1,0.35},{0.5,1,0.8}},
			};
			auto boat = VesselLoft(sections,0.04);
			auto preview = VesselLoft(sections,0.04,false);
			// Compare all components exactly; the vector equality operator returns a per-axis mask.
			auto same = [](auto const& lhs, auto const& rhs)
			{
				// The order also determines the triangulation used by the renderer.
				for (size_t i = 0; i != lhs.size(); ++i)
				{
					// Geometry must not move on release.
					if (lhs[i].x != rhs[i].x || lhs[i].y != rhs[i].y || lhs[i].z != rhs[i].z)
						return false;
				}
				return true;
			};
			PR_EXPECT(std::ranges::equal(boat.Faces(),preview.Faces(),same));
			PR_EXPECT(std::ranges::equal(boat.Walls(),preview.Walls(),same));
			PR_EXPECT(preview.Masks().empty());
			PR_EXPECT(std::abs(boat.Cavity().Full().m_moment.x) < 1e-13);

			// The signed skin integral must match the sum of all positive stock tetrahedra.
			auto volume = 0.0;
			for (auto const& tri : boat.Faces())
				volume += Dot(tri[0], Cross(tri[1],tri[2])) / 6;

			PR_EXPECT(std::abs(volume-boat.MaterialVolume()) < 1e-12);

			// Probe both skins after rounding mask points for the single-precision consumer. Each wall emits
			// an outer pair followed by an inner pair; the final two pairs per span or end are exposed rim stock.
			auto masks = boat.Masks();
			auto volumes = std::vector<ExclusionVolume>{};
			for (auto& mask : masks)
			{
				// Round shared points identically across all cells.
				for (auto& p : mask)
					p = VesselLoft::Point{math::Vec3<float>(p)};

				volumes.push_back({.m_shape = EExclusionShape::ConvexHull, .m_mask = 1, .m_hull_points = mask});
			}
			auto set = ExclusionSet(volumes);
			auto index = size_t{};
			for (auto strips : {6,6,3,3})
			{
				// Sample away from the edges of the virtual mouth.
				for (int i = 0; i != strips; ++i, index += 4)
				{
					// Both sides must retain the same exclusion even across the rising bow.
					for (size_t side = 0; side != 2; ++side)
					{
						// Use the signed skin itself rather than deriving expected points from the mask.
						auto const& outer = boat.Faces()[index+side];
						auto const& inner = boat.Faces()[index+side+2];
						PR_EXPECT(!set.Contains((outer[0]+outer[1]+outer[2])/3.0,1));
						PR_EXPECT(set.Contains((inner[0]+inner[1]+inner[2])/3.0,1));
					}
				}
				index += 4;
			}
			PR_EXPECT(index == boat.Faces().size());
			sections[1][1].x = 0.7;
			PR_THROWS(VesselLoft(sections,0.04),std::invalid_argument);
		}

		// On a uniform V the perpendicular setback determines the height of the inside keel.
		PRUnitTestMethod(VBottom, Quick)
		{
			// A 45-degree slope raises the keel by sqrt(2) times the stock thickness.
			auto sections = std::vector<VesselLoft::Section>{{{0,0,0},{1,0,1}},{{0,2,0},{1,2,1}}};
			auto boat = VesselLoft(sections,0.1);
			auto depth = 1 - 0.1 * std::sqrt(2.0);
			PR_EXPECT(std::abs(boat.Cavity().Full().m_volume - 1.8*depth*depth) < 1e-12);
			PR_EXPECT(std::abs(boat.MaterialVolume()+boat.Cavity().Full().m_volume-2) < 1e-12);
			PR_EXPECT(boat.Cavity().Below({0,0,1},0.14).m_volume == 0);
		}

		// Previews must reject designs whose masks or cavity cells collapse after export, as a full compilation does.
		PRUnitTestMethod(CollapsedExports, Quick)
		{
			// Adjacent stations one float step apart put every half-thickness point of the short span in the inner plane.
			auto tank = std::vector<VesselLoft::Section>{};
			for (auto y : {1023.0, 1024.0+std::ldexp(1.0,-13), 1024.0+std::ldexp(1.0,-12), 1025.0})
				tank.push_back({{0,y,0},{0.6,y,0},{0.6,y,0.6}});

			// A thick V wall far from the origin leaves cavity cells with no single-precision volume.
			auto vee = std::vector<VesselLoft::Section>{};
			for (auto [y,w] : {std::pair{-100.0,2.0},std::pair{0.0,1.0},std::pair{100.0,2.0}})
				vee.push_back({{0,y,1e6},{w,y,1e6+1}});

			for (auto water : {true,false})
			{
				PR_THROWS(VesselLoft(tank,0.1,water),std::invalid_argument);
				PR_THROWS(VesselLoft(vee,0.55,water),std::invalid_argument);
			}
		}
	};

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