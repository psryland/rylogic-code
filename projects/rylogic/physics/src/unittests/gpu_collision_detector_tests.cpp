//*********************************************
// Physics Engine
//  Copyright (C) Rylogic Ltd 2016
//*********************************************
// Unit tests that compare GPU collision results against CPU collision results.
// Each test creates a pair of shapes, runs both the CPU path and the GPU path,
// and verifies the results match within tolerance.
// Notes:
//  - The GPU detection actually runs on the GPU so decrepencies could indicate a difference
//    in behaviour between the hlsl interop versions and true GPU versions.
//  - These tests are *not* the same as gpu_collision_tests.cpp because the actual GPU is used here.

#if PR_UNITTESTS
#include "pr/common/unittests.h"
#include "pr/collision/unittest_helpers.h"
#include "pr/physics/physics.h"
#include "src/compute/physics_types.h"
#include "src/compute/collide_gpu.h"
#include "src/compute/collision.hlsli"
#include "src/collision/shape_cache.h"
#include "src/unittests/shared_gpu.h"

namespace pr::physics::tests
{
	PRUnitTestClass(GpuCollisionDetectorTests)
	{
		// Tolerance thresholds for comparing CPU vs GPU results
		static constexpr float DepthRelTol = 0.001f;  // depth tolerance
		static constexpr float AxisAngleTol = 0.001f; // radians
		static constexpr float PointTol = 0.001f;     // world units

		Gpu& m_gpu;
		EngineConfig m_config;
		GpuCollisionDetector m_detector;
			TestClass_GpuCollisionDetectorTests()
				: m_gpu(SharedTestGpu())
				, m_config()
				, m_detector(m_gpu, m_config)
			{}

		static bool PointInManifold(collision::Contact const& manifold_contact, v4 point, float tol)
		{
			auto count = manifold_contact.Count();
			if (count == 0)
				return false;
			if (count == 1)
				return FEqlRelative(point, manifold_contact.m_manifold[0], tol);
			if (count == 2)
			{
				auto const& p0 = manifold_contact.m_manifold[0];
				auto const& p1 = manifold_contact.m_manifold[1];
				auto edge = p1 - p0;
				auto len_sq = LengthSq(edge);
				if (len_sq <= Sqr(tol))
					return FEqlRelative(point, p0, tol);

				auto t = Clamp(Dot3(point - p0, edge) / len_sq, 0.0f, 1.0f);
				return LengthSq(point - (p0 + t * edge)) <= Sqr(tol);
			}

			if (Abs(Dot3(point - manifold_contact.Point(), manifold_contact.m_axis)) > tol)
				return false;

			for (int i = 0; i != count; ++i)
			{
				auto const& p0 = manifold_contact.m_manifold[i];
				auto const& p1 = manifold_contact.m_manifold[(i + 1) % count];
				if (Dot3(Cross(p1 - p0, point - p0), manifold_contact.m_axis) < -tol)
					return false;
			}
			return true;
		}
		static bool CheckReducedGpuContact(collision::Contact const& gpu_contact, collision::Contact const& cpu_contact, float tol)
		{
			if (gpu_contact.m_feature != collision::EFeature::Vert)
				return false;
			if (cpu_contact.Count() < 2)
				return false;

			return PointInManifold(cpu_contact, gpu_contact.m_manifold[0], tol);
		}

		// Run both CPU Collide() and the GPU GpuCollisionDetector for a shape pair.
		void CompareGpuVsCpu(
			collision::Shape const& sa, m4x4 const& l2w,
			collision::Shape const& sb, m4x4 const& r2w,
			bool expect_collision,
			bool allow_reduced_gpu_contact = false)
		{
			// --- CPU path ---
			auto cpu_contact = collision::Contact{};
			auto cpu_hit = false;
			{
				// This runs the collision dispatch to collide using specilised functions when appropriate
				cpu_hit = collision::Collide(sa, l2w, sb, r2w, cpu_contact);
			}

			// --- GPU path ---
			auto gpu_contact = GpuResolveContact{};
			auto gpu_hit = false;
			{
				// Pack shapes into GPU buffers
				ShapeCache shape_cache;
				shape_cache.GetOrAdd(sa);
				shape_cache.GetOrAdd(sb);

				// Build collision pair.
				auto pair = GpuCollisionPair{};
				pair.body_idx_a = 0;
				pair.body_idx_b = 1;
				pair.shape_idx_a = 0;
				pair.shape_idx_b = 1;
				pair.b2a = InvertOrthonormal(l2w) * r2w;
				pair.scale_a = pair.scale_b = 1.0f;

				// Setup the GPU collision detector buffers
				auto pairs = std::vector<GpuCollisionPair>{ pair };
				auto out_contacts = std::vector<GpuResolveContact>{ 1 };
				auto gpu_contacts = m_detector.DetectCollisions(m_gpu.m_job, pairs, shape_cache, out_contacts);
				gpu_hit = gpu_contacts.size() > 0;
				if (gpu_hit) gpu_contact = gpu_contacts[0];
			}

			// --- Compare collision/no-collision agreement ---
			PR_EXPECT(cpu_hit == expect_collision);
			PR_EXPECT(gpu_hit == expect_collision);
			if (!expect_collision)
				return;

			// GPU contact is in objA's local space. Transform CPU contact to objA space for comparison.
			auto w2a = InvertOrthonormal(l2w);
			auto cpu_contact_local = cpu_contact;
			cpu_contact_local.m_axis = w2a * cpu_contact.m_axis;
			for (auto& point : std::span{cpu_contact_local.m_manifold}.subspan(0, cpu_contact_local.Count()))
				point = w2a * point;

			auto gpu_contact_local = collision::Contact{};
			gpu_contact_local.m_axis = gpu_contact.axis;
			gpu_contact_local.m_feature = static_cast<collision::EFeature>(gpu_contact.feature);
			gpu_contact_local.m_depth = gpu_contact.depth;
			for (int i = 0, iend = gpu_contact_local.Count(); i != iend; ++i)
				gpu_contact_local.m_manifold[i] = gpu_contact.manifold[i];

			// --- Compare contact details ---
			// Depth comparison (relative tolerance, with absolute floor for near-zero depths)
			PR_EXPECT(FEqlRelative(cpu_contact.m_depth, gpu_contact.depth, DepthRelTol));

			// Axis direction comparison. Contact normals must point from object A toward object B.
			auto cpu_axis = Normalise(cpu_contact_local.m_axis);
			auto gpu_axis = Normalise(gpu_contact.axis);
			PR_EXPECT(dot(cpu_axis, gpu_axis) > 0.0f);
			auto angle = Angle(cpu_axis, gpu_axis);
			PR_EXPECT(angle < AxisAngleTol);

			if (allow_reduced_gpu_contact && CheckReducedGpuContact(gpu_contact_local, cpu_contact_local, PointTol))
				return;

			PR_EXPECT(collision::tests::CheckContact(gpu_contact_local, cpu_contact_local, PointTol));
		}

		// 1. Overlapping spheres (same radius)
		PRUnitTestMethod(SphereVsSphere_Overlap, Extended)
		{
			auto sa = collision::ShapeSphere{1.0f};
			auto sb = collision::ShapeSphere{1.0f};
			auto l2w = m4x4::Identity();
			auto r2w = m4x4::Translation(1.0f, 0, 0); // overlap by 1.0 unit

			CompareGpuVsCpu(sa, l2w, sb, r2w, true);
		}

		// 2. Overlapping aligned boxes
		PRUnitTestMethod(BoxVsBox_Overlap, Extended)
		{
			auto sa = collision::ShapeBox{v4{2, 2, 2, 0}};  // half-extents = 1,1,1
			auto sb = collision::ShapeBox{v4{2, 2, 2, 0}};
			auto l2w = m4x4::Identity();
			auto r2w = m4x4::Translation(1.5f, 0, 0); // overlap by 0.5 unit

			CompareGpuVsCpu(sa, l2w, sb, r2w, true);
		}

		// 3. Box vs sphere overlap
		PRUnitTestMethod(BoxVsSphere_Overlap, Extended)
		{
			auto sa = collision::ShapeBox{v4{2, 2, 2, 0}};  // half-extents = 1,1,1
			auto sb = collision::ShapeSphere{0.8f};
			auto l2w = m4x4::Identity();
			auto r2w = m4x4::Translation(1.5f, 0, 0); // sphere centre 1.5 from box centre

			CompareGpuVsCpu(sa, l2w, sb, r2w, true);
		}

		// 4. Line vs box overlap
		PRUnitTestMethod(LineVsBox_Overlap, Extended)
		{
			auto sa = collision::ShapeLine{1.0f, 0.2f};
			auto sb = collision::ShapeBox{v4{1, 1, 1, 0}};
			auto l2w = m4x4::Translation(0.65f, 0, 0);
			auto r2w = m4x4::Identity();

			CompareGpuVsCpu(sa, l2w, sb, r2w, true);
		}

		// 5. Box vs line overlap
		PRUnitTestMethod(BoxVsLine_Overlap, Extended)
		{
			auto sa = collision::ShapeBox{v4{1, 1, 1, 0}};
			auto sb = collision::ShapeLine{1.0f, 0.2f};
			auto l2w = m4x4::Identity();
			auto r2w = m4x4::Translation(0.65f, 0, 0);

			CompareGpuVsCpu(sa, l2w, sb, r2w, true);
		}

		// 6. Triangle vs box overlap
		PRUnitTestMethod(TriangleVsBox, Extended)
		{
			auto sa = collision::ShapeTriangle{
				v4{-0.5f, -0.5f, 0, 1},
				v4{+0.5f, -0.5f, 0, 1},
				v4{0, +0.5f, 0, 1}};
			auto sb = collision::ShapeBox{v4{1, 1, 1, 0}};
			auto l2w = m4x4::Identity();
			auto r2w = m4x4::Identity();

			CompareGpuVsCpu(sa, l2w, sb, r2w, true);
		}

		// 7. Separated shapes (should both return no collision)
		PRUnitTestMethod(SphereVsSphere_Separated, Extended)
		{
			auto sa = collision::ShapeSphere{1.0f};
			auto sb = collision::ShapeSphere{1.0f};
			auto l2w = m4x4::Identity();
			auto r2w = m4x4::Translation(3.0f, 0, 0); // gap of 1.0 unit

			CompareGpuVsCpu(sa, l2w, sb, r2w, false);
		}

		// 8. Rotated box vs sphere
		PRUnitTestMethod(RotatedBoxVsSphere, Extended)
		{
			auto sa = collision::ShapeBox{v4{2, 4, 2, 0}};  // half-extents = 1,2,1
			auto sb = collision::ShapeSphere{0.5f};

			// Rotate the box 45 degrees about the Z axis
			auto l2w = m4x4::Transform(RotationRad<m3x3>(0, 0, constants<float>::tau_by_8), v4::Origin());
			auto r2w = m4x4::Translation(1.8f, 0, 0);

			CompareGpuVsCpu(sa, l2w, sb, r2w, true);
		}

		// 9. Polytope (tetrahedron) vs box
		PRUnitTestMethod(PolytopeVsBox, Extended)
		{
			// Build a tetrahedron from 4 points
			v4 tet_pts[] = {
				v4{0, 0, 0, 1},
				v4{2, 0, 0, 1},
				v4{1, 2, 0, 1},
				v4{1, 1, 2, 1},
			};
			auto poly_buf = collision::BuildPolytopeFromPoints(tet_pts);
			auto const& poly = poly_buf.as<collision::ShapePolytope>();

			auto sb = collision::ShapeBox{v4{2, 2, 2, 0}}; // half-extents = 1,1,1
			auto l2w = m4x4::Identity();
			auto r2w = m4x4::Translation(1.0f, 0.7f, 0.3f); // overlapping the tetrahedron (asymmetric to avoid axis ambiguity)

			CompareGpuVsCpu(poly, l2w, sb, r2w, true, true);
		}

		// 10. Polytope vs polytope face contact
		PRUnitTestMethod(PolytopeVsTriangle, Extended)
		{
			v4 tet_pts[] = {
				v4{-0.8f, -0.8f, -0.5f, 1},
				v4{+0.8f, -0.8f, -0.5f, 1},
				v4{+0.0f, +0.8f, -0.5f, 1},
				v4{+0.0f, +0.0f, +0.8f, 1},
			};
			auto poly_buf = collision::BuildPolytopeFromPoints(tet_pts);
			auto const& poly = poly_buf.as<collision::ShapePolytope>();

			auto triangle = collision::ShapeTriangle(
				v4{-0.5f, -0.5f, 0, 1},
				v4{+0.5f, -0.5f, 0, 1},
				v4{+0.0f, +0.5f, 0, 1});

			auto l2w = m4x4::Identity();
			auto r2w = m4x4::Translation(0, 0, -0.1f);

			CompareGpuVsCpu(poly, l2w, triangle, r2w, true);
		}

		// 11. Polytope vs polytope face contact
		PRUnitTestMethod(PolytopeVsPolytope, Extended)
		{
			v4 cube_pts[] = {
				v4{-1, -1, -1, 1}, v4{+1, -1, -1, 1},
				v4{-1, +1, -1, 1}, v4{+1, +1, -1, 1},
				v4{-1, -1, +1, 1}, v4{+1, -1, +1, 1},
				v4{-1, +1, +1, 1}, v4{+1, +1, +1, 1},
			};
			auto buf_a = collision::BuildPolytopeFromPoints(cube_pts);
			auto buf_b = collision::BuildPolytopeFromPoints(cube_pts);
			auto const& poly_a = buf_a.as<collision::ShapePolytope>();
			auto const& poly_b = buf_b.as<collision::ShapePolytope>();

			auto l2w = m4x4::Identity();
			auto r2w = m4x4::Translation(1.5f, 0, 0);

			CompareGpuVsCpu(poly_a, l2w, poly_b, r2w, true);
		}

		// The same convex hull on both sides must produce a manifold from its two different physical sizes and leaf offsets.
		PRUnitTestMethod(ScaledInstancesSharePolytopeVertices, Extended)
		{
			// A translated unit half-extent cube puts A's right face at x=4 and B's left face at its body's origin.
			v4 points[] = {
				v4{-1,-1,-1,1}, v4{1,-1,-1,1}, v4{-1,1,-1,1}, v4{1,1,-1,1},
				v4{-1,-1,1,1}, v4{1,-1,1,1}, v4{-1,1,1,1}, v4{1,1,1,1},
			};
			auto hull = collision::BuildPolytopeFromPoints(points, m4x4::Translation(1, 0, 0));
			auto cache = ShapeCache{};
			auto const id = cache.GetOrAdd(hull.as<collision::ShapePolytope>());

			// Both pairs reference precisely the same geometry. One overlaps by 0.125 m, and the other is clear by 0.125 m.
			auto pairs = std::array{
				GpuCollisionPair{.body_idx_a = 0, .body_idx_b = 1, .shape_idx_a = id, .shape_idx_b = id, .b2a = m4x4::Translation(3.875f, 0, 0), .scale_a = 2, .scale_b = 0.5f},
				GpuCollisionPair{.body_idx_a = 0, .body_idx_b = 2, .shape_idx_a = id, .shape_idx_b = id, .b2a = m4x4::Translation(4.125f, 0, 0), .scale_a = 2, .scale_b = 0.5f},
			};
			auto output = std::array<GpuResolveContact, 2>{};
			auto contacts = m_detector.DetectCollisions(m_gpu.m_job, pairs, cache, output);
			PR_EXPECT(contacts.size() == 1);
			for (auto const& contact : contacts)
			{
				// Face clipping must also use the small cube's physical vertices, not just the scaled SAT intervals.
				PR_EXPECT(contact.body_idx_b == 1 && contact.axis.x > 0.999f && contact.feature == FEATURE_QUAD);
				PR_EXPECT(FEqlAbsolute(contact.depth, 0.125f, 1e-4f));
				for (int i = 0; i != contact.feature; ++i)
				{
					// All four corners belong to the smaller face.
					PR_EXPECT(FEqlAbsolute(Abs(contact.manifold[i].y), 0.5f, 1e-4f));
					PR_EXPECT(FEqlAbsolute(Abs(contact.manifold[i].z), 0.5f, 1e-4f));
				}
			}
		}

		// 11. Tumbling tetrahedron deeply penetrating a large ground box.
		// Captured from the StressDropTests scenario to guard the deep polytope-vs-ground
		// case that exposed resolver issues after the GPU and CPU GJK paths already agreed.
		PRUnitTestMethod(PolytopeVsGround_DeepTumbling, Extended)
		{
			// Tetrahedron from StressDropTests
			v4 tet_pts[] = {
				v4{0, 0.3f, 0, 1}, v4{0.25f, -0.15f, 0, 1},
				v4{-0.125f, -0.15f, 0.22f, 1}, v4{-0.125f, -0.15f, -0.22f, 1},
			};
			auto poly_buf = collision::BuildPolytopeFromPoints(tet_pts);
			auto const& poly = poly_buf.as<collision::ShapePolytope>();

			// Ground box: 100x100x10, centred at z=-5 (top surface at z=0)
			auto ground = collision::ShapeBox{v4{100, 100, 10, 0}};
			auto ground_l2w = m4x4::Translation(0, 0, -5);

			// Polytope captured orientation/position from the failing log
			auto poly_o2w = m4x4{
				v4{-0.197323f,  0.977689f, -0.072023f, 0},
				v4{ 0.907228f,  0.154274f, -0.391326f, 0},
				v4{-0.371484f, -0.142558f, -0.917429f, 0},
				v4{-1.505407f,  1.204721f, -2.204973f, 1},
			};

			// Confirm CPU detects this collision (sanity check)
			auto cpu_contact = collision::Contact{};
			auto cpu_hit = collision::Collide(ground, ground_l2w, poly, poly_o2w, cpu_contact);
			PR_EXPECT(cpu_hit);
			PR_EXPECT(cpu_contact.m_depth > 2.0f); // expected deep penetration

			CompareGpuVsCpu(ground, ground_l2w, poly, poly_o2w, true);
		}

		// 12. Shallow polytope/ground contact captured from stress_test_1000.
		// The CPU path detects contact before the body gets deeply embedded; the GPU
		// path must not miss this or the eventual deep correction can launch the body.
		PRUnitTestMethod(PolytopeVsGround_ShallowFastTumble, Extended)
		{
			v4 poly_pts[] = {
				v4{-1.0296705f,  0.2203998f, -0.1274743f, 1},
				v4{ 0.2744289f, -0.4075151f, -0.0194631f, 1},
				v4{ 0.2335063f, -0.0944359f, -0.4734315f, 1},
				v4{-0.1430905f,  0.3362911f,  0.0826810f, 1},
				v4{ 0.0412595f, -0.4096290f, -0.3432735f, 1},
				v4{ 0.3788538f,  0.3895851f,  0.5945120f, 1},
				v4{-0.1899699f, -0.1738422f, -0.2568449f, 1},
				v4{ 0.5233417f,  0.1291325f, -0.6528223f, 1},
				v4{-0.2173630f, -0.1193020f,  0.2580981f, 1},
			};
			auto poly_buf = collision::BuildPolytopeFromPoints(poly_pts);
			auto const& poly = poly_buf.as<collision::ShapePolytope>();

			auto ground = collision::ShapeBox{v4{790.38454f, 790.38454f, 10.0f, 0}};
			auto ground_l2w = m4x4::Translation(0, 0, -5);
			auto poly_o2w = m4x4{
				v4{-0.48897f, -0.03973f, -0.87140f, 0},
				v4{ 0.39218f,  0.88229f, -0.26030f, 0},
				v4{ 0.77917f, -0.46902f, -0.41583f, 0},
				v4{18.36216f,-60.80049f,  0.39107f, 1},
			};

			auto cpu_contact = collision::Contact{};
			auto cpu_hit = collision::Collide(poly, poly_o2w, ground, ground_l2w, cpu_contact);
			PR_EXPECT(cpu_hit);
			PR_EXPECT(cpu_contact.m_depth > 0.2f);

			auto shape_cache = ShapeCache{};
			shape_cache.GetOrAdd(poly);
			shape_cache.GetOrAdd(ground);

			auto pair = GpuCollisionPair{};
			pair.body_idx_a = 0;
			pair.body_idx_b = 1;
			pair.shape_idx_a = 0;
			pair.shape_idx_b = 1;
			pair.b2a = InvertOrthonormal(poly_o2w) * ground_l2w;
			pair.scale_a = pair.scale_b = 1.0f;

			auto pairs = std::vector<GpuCollisionPair>{ pair };
			auto out_contacts = std::vector<GpuResolveContact>{ 1 };
			auto gpu_contacts = m_detector.DetectCollisions(m_gpu.m_job, pairs, shape_cache, out_contacts);
			PR_EXPECT(!gpu_contacts.empty());
		}

		// A cylinder lying on a ground-sized box must give a sane contact at every roll angle on the real GPU.
		// Captured from the physics-sandbox cylinder showcase, where a rolling cylinder received a contact with a negative depth and a far-away point.
		PRUnitTestMethod(CylinderRollingOnGround, Extended)
		{
			auto cyl = collision::ShapeCylinder(1.2f, 0.3f);
			auto ground = collision::ShapeBox{ v4{107, 107, 10, 0} };
			auto ground_l2w = m4x4::Translation(0, 0, -5);
			auto shape_cache = ShapeCache{};
			shape_cache.GetOrAdd(cyl);
			shape_cache.GetOrAdd(ground);

			// One pair per roll angle, with a small tilt of the cylinder axis like the sandbox poses
			auto const count = 3600;
			auto poses = std::vector<m4x4>{};
			auto pairs = std::vector<GpuCollisionPair>{};
			for (int i = 0; i != count; ++i)
			{
				auto tilt = (i % 3 - 1) * 0.07f;
				auto rot = m3x3::RotationDeg(i * 0.1f, 0, 0) * m3x3::RotationDeg(0, 90 + tilt, 0);
				auto o2w = m4x4::Transform(rot, v4(-8.0f, -24.0f + i * 0.01f, 0.3f - 0.006f, 1));
				poses.push_back(o2w);
				pairs.push_back(GpuCollisionPair{
					.body_idx_a = i,
					.body_idx_b = count,
					.shape_idx_a = 0,
					.shape_idx_b = 1,
					.b2a = InvertOrthonormal(o2w) * ground_l2w,
					.scale_a = 1, .scale_b = 1,
				});
			}

			// Every pose must produce one contact, pushing the cylinder up, at the expected depth, with points on the cylinder
			auto out_contacts = std::vector<GpuResolveContact>(count);
			auto gpu_contacts = m_detector.DetectCollisions(m_gpu.m_job, pairs, shape_cache, out_contacts);
			PR_EXPECT(std::ssize(gpu_contacts) == count);
			auto bad = 0;
			for (auto const& c : gpu_contacts)
			{
				auto const& o2w = poses[c.body_idx_a];
				auto axis_w = o2w * c.axis;
				auto ok = c.depth > 0.004f && c.depth < 0.009f && Dot3(axis_w, -v4::ZAxis()) > 0.999f && c.feature >= 1 && c.feature <= 2;
				for (int k = 0; ok && k != c.feature; ++k)
					ok = Length(v4{ c.manifold[k].x, c.manifold[k].y, c.manifold[k].z, 0 }) < 0.7f;

				if (!ok && bad++ < 10)
				{
					log_stream() << std::format("pose {}: depth={:.6f} axis_w=({:.4f},{:.4f},{:.4f}) points={} p0=({:.4f},{:.4f},{:.4f})\n",
						c.body_idx_a, c.depth, axis_w.x, axis_w.y, axis_w.z, c.feature, c.manifold[0].x, c.manifold[0].y, c.manifold[0].z);
				}
			}
			log_stream() << std::format("bad contacts: {} of {}\n", bad, count);
			PR_EXPECT(bad == 0);
		}

		// The cooperative polytope-vs-polytope kernel must agree with the serial shader SAT (compiled as C++) for random hull pairs.
		// The pair count exceeds the 65535 thread-group limit so some groups handle more than one pair.
		PRUnitTestMethod(PolytopeVsPolytope_RandomHullsMatchSerial, Extended)
		{
			// Build a few random hulls of about the size of game tools, one with a non-identity shape-to-root transform
			auto rng = std::default_random_engine(7);
			auto unit = std::uniform_real_distribution<float>(-1.0f, 1.0f);
			auto hull_bufs = std::vector<byte_data<16>>{};
			for (int h = 0; h != 4; ++h)
			{
				// Points in an ellipsoid, so the hull has many faces and edges
				auto radii = v4{0.2f + 0.1f * h, 0.5f - 0.05f * h, 0.3f, 0};
				auto pts = std::vector<v4>{};
				for (; pts.size() != 32;)
				{
					auto p = v4{unit(rng), unit(rng), unit(rng), 0};
					if (LengthSq(p) <= 1.0f)
						pts.push_back(v4{p.x * radii.x, p.y * radii.y, p.z * radii.z, 1});
				}
				auto s2r = h == 3 ? m4x4::Transform(Normalise(v4{1, 2, 3, 0}), 0.4f, v4{0.05f, -0.03f, 0.02f, 1}) : m4x4::Identity();
				hull_bufs.push_back(collision::BuildPolytopeFromPoints(pts, s2r));
			}

			// Pack the hulls the same way the engine does
			auto shape_cache = ShapeCache{};
			auto shape_ids = std::vector<int>{};
			for (auto const& buf : hull_bufs)
				shape_ids.push_back(shape_cache.GetOrAdd(buf.as<collision::ShapePolytope>()));

			// Random relative poses near contact, so the set has separated, touching, and penetrating pairs
			auto const unique_count = 512;
			auto const pair_count = 70000;
			auto dist = std::uniform_real_distribution<float>(0.2f, 1.1f);
			auto angle = std::uniform_real_distribution<float>(0.0f, constants<float>::tau);
			auto unique_pairs = std::vector<GpuCollisionPair>{};
			for (int i = 0; i != unique_count; ++i)
			{
				auto axis = Normalise(v4{unit(rng), unit(rng), unit(rng), 0} + v4{0.001f, 0, 0, 0});
				auto dir = Normalise(v4{unit(rng), unit(rng), unit(rng), 0} + v4{0, 0.001f, 0, 0});
				auto b2a = m4x4::Transform(axis, angle(rng), (dir * dist(rng)).w1());
				unique_pairs.push_back(GpuCollisionPair{
					.body_idx_a = i,
					.body_idx_b = pair_count + i,
					.shape_idx_a = shape_ids[i % 4],
					.shape_idx_b = shape_ids[(i / 4) % 4],
					.b2a = b2a,
					.scale_a = 1, .scale_b = 1,
				});
			}

			// Run the serial SAT on the packed data for each unique pose
			hlsl::StructuredBuffer<float4> verts;
			hlsl::StructuredBuffer<GpuPolytopeFace> faces;
			hlsl::StructuredBuffer<GpuPolytopeEdge> edges;
			verts.reset(shape_cache.m_verts.size());
			faces.reset(shape_cache.m_faces.size());
			edges.reset(shape_cache.m_edges.size());
			for (size_t i = 0; i != shape_cache.m_verts.size(); ++i)
				verts[i] = shape_cache.m_verts[i];
			for (size_t i = 0; i != shape_cache.m_faces.size(); ++i)
				faces[i] = shape_cache.m_faces[i];
			for (size_t i = 0; i != shape_cache.m_edges.size(); ++i)
				edges[i] = shape_cache.m_edges[i];

			// Collide each unique pose with the serial SAT
			auto serial = std::vector<GpuContact>(unique_count);
			auto serial_hit = std::vector<bool>(unique_count);
			for (int i = 0; i != unique_count; ++i)
			{
				auto const& p = unique_pairs[i];
				serial_hit[i] = physics::CollideShapes(shape_cache.m_shapes[p.shape_idx_a], m4x4::Identity(), shape_cache.m_shapes[p.shape_idx_b], p.b2a, verts, faces, edges, serial[i]);
			}

			// Run the GPU kernel on many copies of the unique poses
			auto pairs = std::vector<GpuCollisionPair>{};
			for (int i = 0; i != pair_count; ++i)
			{
				auto pair = unique_pairs[i % unique_count];
				pair.body_idx_a = i;
				pair.body_idx_b = pair_count + i;
				pairs.push_back(pair);
			}
			auto out_contacts = std::vector<GpuResolveContact>(pair_count);
			auto gpu_contacts = m_detector.DetectCollisions(m_gpu.m_job, pairs, shape_cache, out_contacts);

			// Every serial hit must appear once on the GPU with the same axis, depth, and manifold
			auto expected = 0;
			for (int i = 0; i != pair_count; ++i)
				expected += serial_hit[i % unique_count] ? 1 : 0;

			// Match each GPU contact to its pose
			auto seen = std::vector<bool>(pair_count);
			auto bad = 0;
			for (auto const& c : gpu_contacts)
			{
				// Compare against the serial contact for this pose
				auto u = c.body_idx_a % unique_count;
				auto const& s = serial[u];
				auto ok = serial_hit[u] && !seen[c.body_idx_a] && c.feature == s.feature &&
					FEqlRelative(c.depth, s.depth, DepthRelTol) &&
					Dot3(Normalise(c.axis), Normalise(s.axis)) > 1.0f - 1e-5f;
				for (int k = 0; ok && k != c.feature; ++k)
					ok = FEqlRelative(c.manifold[k], s.manifold[k], PointTol);

				seen[c.body_idx_a] = true;
				if (!ok && bad++ < 10)
				{
					log_stream() << std::format("pair {}: gpu depth={:.6f} feature={}, serial hit={} depth={:.6f} feature={}\n",
						c.body_idx_a, c.depth, c.feature, bool(serial_hit[u]), s.depth, s.feature);
				}
			}
			log_stream() << std::format("polytope pairs: {} contacts of {} expected, {} bad\n", std::ssize(gpu_contacts), expected, bad);
			PR_EXPECT(std::ssize(gpu_contacts) == expected);
			PR_EXPECT(bad == 0);
		}

		// Exact touching must not report penetration or append a zero-depth GPU resolver contact.
		PRUnitTestMethod(CylinderVsCylinder_ExactTouching, Extended)
		{
			// Cover parallel caps, parallel sides, and crossed sides with exactly representable transforms.
			auto sa = collision::ShapeCylinder(1.0f, 0.5f);
			auto sb = collision::ShapeCylinder(1.0f, 0.5f);
			auto const poses = std::array{
				m4x4::Translation(0, 0, 1),
				m4x4::Translation(1, 0, 0),
				m4x4{v4::XAxis(), v4::ZAxis(), -v4::YAxis(), v4(1, 0, 0, 1)},
			};
			for (auto const& b2w : poses)
			{
				// Keep the classifier's zero-depth result while requiring both collision wrappers to reject it.
				auto classified = collision::cylinder_pair::Classify(v4::Origin(), v4::ZAxis(), sa.m_hlength, sa.m_radius, b2w.pos, b2w.z, sb.m_hlength, sb.m_radius);
				PR_EXPECT(classified.result == collision::cylinder_pair::EResult::Contact && classified.depth == 0);
				CompareGpuVsCpu(sa, m4x4::Identity(), sb, b2w, false);
			}
		}

		// The GPU cylinder-vs-cylinder kernel must agree with the serial shader (compiled as C++) for random pairs that use every
		// classifier path: exactly parallel, exactly crossed, and random orientations (mostly the GJK fallback).
		PRUnitTestMethod(CylinderVsCylinder_RandomPosesMatchSerial, Extended)
		{
			// A few cylinders of about the size of tree logs, one with a non-identity shape-to-root transform
			auto cyls = std::vector<collision::ShapeCylinder>{};
			cyls.reserve(4);
			cyls.emplace_back(2.0f, 0.3f);
			cyls.emplace_back(0.8f, 0.5f);
			cyls.emplace_back(3.0f, 0.15f);
			cyls.emplace_back(1.2f, 0.25f, m4x4::Transform(Normalise(v4{1, 2, 3, 0}), 0.4f, v4{0.05f, -0.03f, 0.02f, 1}));

			// Pack the cylinders the same way the engine does
			auto shape_cache = ShapeCache{};
			auto shape_ids = std::vector<int>{};
			for (auto const& cyl : cyls)
				shape_ids.push_back(shape_cache.GetOrAdd(cyl));

			// Random relative poses near contact, mixing the orientations that reach each classifier path
			auto rng = std::default_random_engine(11);
			auto unit = std::uniform_real_distribution<float>(-1.0f, 1.0f);
			auto const unique_count = 1024;
			auto const pair_count = 20000;
			auto unique_pairs = std::vector<GpuCollisionPair>{};
			for (int i = 0; i != unique_count; ++i)
			{
				// The relative rotation is applied in A's frame, so identity is parallel and a quarter turn about X is crossed (before shape-to-root)
				auto rot = m3x3::Identity();
				switch (i % 3)
				{
					case 0: { break; }
					case 1: { rot = m3x3::RotationDeg(90, 0, 0); break; }
					case 2: { rot = m3x3::Rotation(Normalise(v3(unit(rng), unit(rng), unit(rng)) + v3(1e-3f, 0, 0)), unit(rng) * 3.0f); break; }
					default: { throw std::runtime_error("Unknown orientation mix"); }
				}
				auto const& ca = cyls[i % 4];
				auto const& cb = cyls[(i / 4) % 4];
				auto reach = ca.m_hlength + ca.m_radius + cb.m_hlength + cb.m_radius;
				auto b2a = m4x4::Transform(rot, (v4{unit(rng), unit(rng), unit(rng), 0} * 0.6f * reach).w1());
				unique_pairs.push_back(GpuCollisionPair{
					.body_idx_a = i,
					.body_idx_b = pair_count + i,
					.shape_idx_a = shape_ids[i % 4],
					.shape_idx_b = shape_ids[(i / 4) % 4],
					.b2a = b2a,
					.scale_a = 1, .scale_b = 1,
				});
			}

			// Collide each unique pose with the serial shader code. Cylinders use no hull data, so the buffers stay empty.
			hlsl::StructuredBuffer<float4> verts;
			hlsl::StructuredBuffer<GpuPolytopeFace> faces;
			hlsl::StructuredBuffer<GpuPolytopeEdge> edges;
			auto serial = std::vector<GpuContact>(unique_count);
			auto serial_hit = std::vector<bool>(unique_count);
			for (int i = 0; i != unique_count; ++i)
			{
				auto const& p = unique_pairs[i];
				serial_hit[i] = physics::CollideShapes(shape_cache.m_shapes[p.shape_idx_a], m4x4::Identity(), shape_cache.m_shapes[p.shape_idx_b], p.b2a, verts, faces, edges, serial[i]);
			}

			// Run the GPU kernel on many copies of the unique poses
			auto pairs = std::vector<GpuCollisionPair>{};
			for (int i = 0; i != pair_count; ++i)
			{
				auto pair = unique_pairs[i % unique_count];
				pair.body_idx_a = i;
				pair.body_idx_b = pair_count + i;
				pairs.push_back(pair);
			}
			auto out_contacts = std::vector<GpuResolveContact>(pair_count);
			auto gpu_contacts = m_detector.DetectCollisions(m_gpu.m_job, pairs, shape_cache, out_contacts);

			// Every serial hit must appear once on the GPU with the same axis, depth, and manifold
			auto expected = 0;
			for (int i = 0; i != pair_count; ++i)
				expected += serial_hit[i % unique_count] ? 1 : 0;

			// Classify each unique pose so the comparison can use tolerances suited to the path that produced the contact
			auto analytic = std::vector<bool>(unique_count);
			for (int i = 0; i != unique_count; ++i)
			{
				auto const& p = unique_pairs[i];
				auto const& sa = cyls[i % 4];
				auto const& sb = cyls[(i / 4) % 4];
				auto a2w = sa.m_base.m_s2r;
				auto b2w = p.b2a * sb.m_base.m_s2r;
				analytic[i] = collision::cylinder_pair::Classify(a2w.pos, a2w.z, sa.m_hlength, sa.m_radius, b2w.pos, b2w.z, sb.m_hlength, sb.m_radius).result == collision::cylinder_pair::EResult::Contact;
			}

			// Match each GPU contact to its pose
			auto seen = std::vector<bool>(pair_count);
			auto bad = 0;
			for (auto const& c : gpu_contacts)
			{
				// Compare against the serial contact for this pose. Every hit must have the same feature count.
				auto u = c.body_idx_a % unique_count;
				auto const& s = serial[u];
				auto axis_c = Normalise(c.axis);
				auto axis_s = Normalise(s.axis);
				auto ok = serial_hit[u] && !seen[c.body_idx_a] && c.feature == s.feature;
				if (ok && analytic[u])
				{
					// The analytic axis and depth are exact on both sides. The manifold uses the shared face clipping and reduction, where identically
					// oriented caps have colinear clip edges and a float tie can keep a different corner. Require only that every point is on the contact plane.
					ok = FEqlRelative(c.depth, s.depth, DepthRelTol) && Dot3(axis_c, axis_s) > 1.0f - 1e-5f;
					for (int k = 0; ok && k != c.feature; ++k)
						ok = FEqlAbsolute(Dot3(c.manifold[k], axis_s), Dot3(s.manifold[0], axis_s), PointTol);
				}
				else if (ok)
				{
					// GJK/EPA rounds differently on the GPU, so the axis and contact points can differ by a few millimetres
					ok = FEqlRelative(c.depth, s.depth, 1e-2f) && Dot3(axis_c, axis_s) > 1.0f - 1e-3f;
					for (int k = 0; ok && k != c.feature; ++k)
						ok = FEqlAbsolute(c.manifold[k], s.manifold[k], 1e-2f);
				}

				seen[c.body_idx_a] = true;
				if (!ok && bad++ < 30)
				{
					log_stream() << std::format("pair {} (mix {} analytic {}): gpu depth={:.6f} feature={}, serial depth={:.6f} feature={} axis_err={:.3e}\n",
						c.body_idx_a, u % 3, bool(analytic[u]), c.depth, c.feature, s.depth, s.feature, 1.0f - Dot3(axis_c, axis_s));
				}
			}
			log_stream() << std::format("cylinder pairs: {} contacts of {} expected, {} bad\n", std::ssize(gpu_contacts), expected, bad);
			PR_EXPECT(std::ssize(gpu_contacts) == expected);
			PR_EXPECT(bad == 0);
		}
	};
}
#endif
