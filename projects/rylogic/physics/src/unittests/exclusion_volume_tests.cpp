//*********************************************
// Physics Terrain
//  Copyright (C) Rylogic Ltd 2026
//*********************************************
// Exclusion volumes. See exclusion_volumes.h and exclusion_volumes.hlsli.
#if PR_UNITTESTS
#include <chrono>
#include <random>
#include "pr/common/unittests.h"
#include "pr/physics/materials/material.h"
#include "pr/physics/terrain/exclusion_volumes.h"
#include "pr/physics/terrain/landscape/landscape.h"

namespace pr::physics::terrain::tests
{
	namespace
	{
		// Return a quaternion for a rotation of 'angle' radians about the unit axis (x, y, z).
		math::Quat<double> AxisAngle(double x, double y, double z, double angle)
		{
			// Half-angle form of a rotation quaternion.
			auto const s = std::sin(angle * 0.5);
			return math::Quat<double>{x * s, y * s, z * s, std::cos(angle * 0.5)};
		}

		// Return the eight corners of a cube of half size 'h', centred on the origin.
		std::vector<v3d> CubePoints(double h)
		{
			// Every sign combination of the half size.
			auto points = std::vector<v3d>{};
			for (int i = 0; i != 8; ++i)
				points.push_back(v3d{(i & 1) ? h : -h, (i & 2) ? h : -h, (i & 4) ? h : -h});

			return points;
		}

		// Return true if the single-precision blob reader reports 'point' (world space) as inside, for a blob built about 'origin_xy'.
		bool BlobContains(std::span<std::byte const> blob, v2d origin_xy, v3d point, uint32_t mask)
		{
			// The blob stores X and Y relative to its origin and Z absolute.
			auto const local = hlsl::float3(static_cast<float>(point.x - origin_xy.x), static_cast<float>(point.y - origin_xy.y), static_cast<float>(point.z));
			return shared::ExclusionContains(shared::ExclusionBlobView{blob}, 0, local, mask);
		}
	};

	PRUnitTestClass(ExclusionVolumeTests)
	{
		PRUnitTestMethod(ShapesFollowTheirTransforms, Quick)
		{
			// A box rotated 45 degrees about Z, a capsule whose local Z axis is turned onto world -Y, a sphere, and a translated hull.
			auto const cube = CubePoints(1.0);
			auto const c = std::cos(constants<double>::tau / 8), s = std::sin(constants<double>::tau / 8);
			auto const volumes = std::array{
				ExclusionVolume{.m_shape = EExclusionShape::Box, .m_mask = EExclusionMask::Both, .m_position = {10, 5, 0}, .m_rotation = AxisAngle(0, 0, 1, constants<double>::tau / 8), .m_half_extents = {2, 1, 1}},
				ExclusionVolume{.m_shape = EExclusionShape::Capsule, .m_mask = EExclusionMask::Both, .m_position = {0, 20, 0}, .m_rotation = AxisAngle(1, 0, 0, constants<double>::tau / 4), .m_radius = 0.5, .m_half_length = 3},
				ExclusionVolume{.m_shape = EExclusionShape::Sphere, .m_mask = EExclusionMask::Both, .m_position = {-10, 0, 0}, .m_radius = 2},
				ExclusionVolume{.m_shape = EExclusionShape::ConvexHull, .m_mask = EExclusionMask::Both, .m_position = {0, -20, 0}, .m_rotation = AxisAngle(0, 0, 1, 0.3), .m_hull_points = cube},
				ExclusionVolume{.m_shape = EExclusionShape::Box, .m_mask = EExclusionMask::Both, .m_position = {30, 0, 0}, .m_half_extents = {1, 2, 3}},
			};
			auto const set = ExclusionSet(volumes);
			PR_EXPECT(set.Count() == 5 && !set.Empty());
			auto inside = [&](double x, double y, double z)
			{
				// Every volume here removes both surfaces.
				return set.Contains(v3d{x, y, z}, EExclusionMask::Both);
			};

			// The box's long axis follows the rotation.
			PR_EXPECT(inside(10 + 1.9 * c, 5 + 1.9 * s, 0));
			PR_EXPECT(!inside(10 + 1.9 * c, 5 - 1.9 * s, 0));
			PR_EXPECT(!inside(10, 5, 1.1));

			// The capsule axis lies along world Y, and its caps are rounded.
			PR_EXPECT(inside(0, 20 - 3.4, 0));
			PR_EXPECT(!inside(0, 20 + 3.6, 0));
			PR_EXPECT(inside(0, 20, 0.49));
			PR_EXPECT(!inside(0, 20, 3.0));
			PR_EXPECT(!inside(0.4, 20 + 3.4, 0));

			// Sphere.
			PR_EXPECT(inside(-10, 1.99, 0));
			PR_EXPECT(!inside(-10, 1.5, 1.5));

			// The hull is a rotated unit cube: its corner direction reaches further than its face direction.
			PR_EXPECT(inside(0, -20, 0.99));
			PR_EXPECT(!inside(0, -20, 1.01));
			PR_EXPECT(inside(0.99 * std::cos(0.3) - 0.99 * std::sin(0.3), -20 + 0.99 * std::sin(0.3) + 0.99 * std::cos(0.3), 0));
			PR_EXPECT(!inside(1.05 * std::cos(0.3), -20 + 1.05 * std::sin(0.3), 0));

			// Boundaries are inside.
			PR_EXPECT(inside(31, 2, 3));
			PR_EXPECT(!inside(31.000001, 2, 3));

			// Non-finite points are in no volume.
			PR_EXPECT(!inside(std::nan(""), 0, 0));

			// The bounds cover every volume.
			auto const bounds = set.Bounds();
			PR_EXPECT(bounds.m_min.x <= -12 && bounds.m_max.x >= 31 && bounds.m_min.y <= -21 && bounds.m_max.y >= 23.5);
		}

		PRUnitTestMethod(OverlapsFormUnionsAndMasksAreIndependent, Quick)
		{
			// Two overlapping terrain spheres, and a water box that overlaps one of them.
			auto const volumes = std::array{
				ExclusionVolume{.m_shape = EExclusionShape::Sphere, .m_mask = EExclusionMask::Terrain, .m_position = {0, 0, 0}, .m_radius = 2},
				ExclusionVolume{.m_shape = EExclusionShape::Sphere, .m_mask = EExclusionMask::Terrain, .m_position = {3, 0, 0}, .m_radius = 2},
				ExclusionVolume{.m_shape = EExclusionShape::Box, .m_mask = EExclusionMask::Water, .m_position = {6, 0, 0}, .m_half_extents = {2, 2, 2}},
			};
			auto const set = ExclusionSet(volumes);

			// The union covers both spheres and their overlap.
			PR_EXPECT(set.Contains(v3d{-1.5, 0, 0}, EExclusionMask::Terrain));
			PR_EXPECT(set.Contains(v3d{1.5, 0, 0}, EExclusionMask::Terrain));
			PR_EXPECT(set.Contains(v3d{4.5, 0, 0}, EExclusionMask::Terrain));

			// Each mask sees only its own volumes; 'Both' sees either.
			PR_EXPECT(!set.Contains(v3d{0, 0, 0}, EExclusionMask::Water));
			PR_EXPECT(!set.Contains(v3d{7.5, 0, 0}, EExclusionMask::Terrain));
			PR_EXPECT(set.Contains(v3d{7.5, 0, 0}, EExclusionMask::Water));
			PR_EXPECT(set.Contains(v3d{4.5, 0, 0}, EExclusionMask::Water));
			PR_EXPECT(set.Contains(v3d{0, 0, 0}, EExclusionMask::Both) && set.Contains(v3d{7.5, 0, 0}, EExclusionMask::Both));
		}

		PRUnitTestMethod(RejectsInvalidVolumes, Quick)
		{
			// Each invalid volume throws and leaves the set empty.
			auto const sphere = ExclusionVolume{.m_shape = EExclusionShape::Sphere, .m_mask = EExclusionMask::Terrain, .m_position = {0, 0, 0}, .m_radius = 1};
			auto const flat = std::array{v3d{0, 0, 0}, v3d{1, 0, 0}, v3d{0, 1, 0}, v3d{1, 1, 0}};
			auto const few = std::array{v3d{0, 0, 0}, v3d{1, 0, 0}, v3d{0, 1, 0}};
			auto invalid = std::vector<ExclusionVolume>{};
			auto add = [&](auto change)
			{
				// Start from a valid sphere and break one property.
				auto volume = sphere;
				change(volume);
				invalid.push_back(volume);
			};
			add([](ExclusionVolume& v) { v.m_radius = 0; });
			add([](ExclusionVolume& v) { v.m_radius = std::nan(""); });
			add([](ExclusionVolume& v) { v.m_position.x = std::numeric_limits<double>::infinity(); });
			add([](ExclusionVolume& v) { v.m_position.x = 2.0e7; });
			add([](ExclusionVolume& v) { v.m_rotation = math::Quat<double>{0, 0, 0, 0}; });
			add([](ExclusionVolume& v) { v.m_mask = static_cast<EExclusionMask>(4); });
			add([](ExclusionVolume& v) { v.m_mask = static_cast<EExclusionMask>(0); });
			add([](ExclusionVolume& v) { v.m_shape = static_cast<EExclusionShape>(9); });
			add([](ExclusionVolume& v) { v.m_shape = EExclusionShape::Box; v.m_half_extents = {1, 0, 1}; });
			add([](ExclusionVolume& v) { v.m_shape = EExclusionShape::Capsule; v.m_half_length = -1; });
			add([&](ExclusionVolume& v) { v.m_shape = EExclusionShape::ConvexHull; v.m_hull_points = flat; });
			add([&](ExclusionVolume& v) { v.m_shape = EExclusionShape::ConvexHull; v.m_hull_points = few; });
			for (auto const& volume : invalid)
			{
				// A set that held a valid volume is emptied by the failed assignment.
				auto set = ExclusionSet(std::span{&sphere, 1});
				PR_THROWS(set.Assign(std::span{&volume, 1}), std::invalid_argument);
				PR_EXPECT(set.Empty() && !set.Contains(v3d{0, 0, 0}, EExclusionMask::Both));
			}

			// A zero-length capsule is a sphere, which is valid.
			auto capsule = sphere;
			capsule.m_shape = EExclusionShape::Capsule;
			PR_EXPECT(ExclusionSet(std::span{&capsule, 1}).Contains(v3d{0, 0, 0.99}, EExclusionMask::Terrain));
		}

		PRUnitTestMethod(EmptySetGivesHeaderOnlyBlob, Quick)
		{
			// An empty set contains nothing and its blob is a zero header.
			auto const set = ExclusionSet{};
			PR_EXPECT(set.Empty() && !set.Contains(v3d{0, 0, 0}, EExclusionMask::Both));
			auto const blob = set.Local(v2d{123, 456});
			PR_EXPECT(blob.size() == shared::ExclusionHeaderSize);
			PR_EXPECT(std::all_of(blob.begin(), blob.end(), [](std::byte b) { return b == std::byte{0}; }));
			PR_EXPECT(!BlobContains(blob, v2d{123, 456}, v3d{123, 456, 0}, shared::ExclusionMaskBoth));
			PR_THROWS(set.Local(v2d{std::nan(""), 0}), std::invalid_argument);
		}

		PRUnitTestMethod(BlobMatchesCpuContains, Quick)
		{
			// A mix of rotated shapes and masks far from the world origin, read about origins near and away from them.
			auto rng = std::mt19937{12345};
			auto uniform = [&](double lo, double hi)
			{
				// Uniform real in [lo, hi).
				return std::uniform_real_distribution<double>(lo, hi)(rng);
			};
			auto const centre = v3d{150000, -230000, 40};
			auto const cube = CubePoints(1.5);
			auto volumes = std::vector<ExclusionVolume>{};
			for (int i = 0; i != 64; ++i)
			{
				// Cycle through the shapes and masks with random placement and orientation.
				auto const axis = v3d{uniform(-1, 1), uniform(-1, 1), uniform(-1, 1)};
				auto const len = std::sqrt(axis.x * axis.x + axis.y * axis.y + axis.z * axis.z) + 1e-9;
				volumes.push_back(ExclusionVolume{
					.m_shape = static_cast<EExclusionShape>(i % 4),
					.m_mask = static_cast<EExclusionMask>(1 + i % 3),
					.m_position = {centre.x + uniform(-30, 30), centre.y + uniform(-30, 30), centre.z + uniform(-8, 8)},
					.m_rotation = AxisAngle(axis.x / len, axis.y / len, axis.z / len, uniform(0, 6.28)),
					.m_radius = uniform(0.5, 4),
					.m_half_extents = {uniform(0.5, 4), uniform(0.5, 4), uniform(0.5, 4)},
					.m_half_length = uniform(0, 4),
					.m_hull_points = cube,
				});
			}
			auto const set = ExclusionSet(volumes);

			// Compare the CPU set with the blob reader at random points. Disagreement is allowed only within a millimetre of a boundary.
			for (auto const origin : {v2d{centre.x, centre.y}, v2d{centre.x + 900, centre.y - 700}, v2d{0, 0}})
			{
				// Single precision about the origin limits accuracy, so the world-origin blob is checked with a coarser band.
				auto const blob = set.Local(origin);
				auto const band = origin.x == 0 ? 0.05 : 0.001;
				auto inside_count = 0, mismatch_count = 0;
				for (int i = 0; i != 20000; ++i)
				{
					// Test each mask at the same point.
					auto const point = v3d{centre.x + uniform(-36, 36), centre.y + uniform(-36, 36), centre.z + uniform(-14, 14)};
					for (auto const mask : {EExclusionMask::Terrain, EExclusionMask::Water, EExclusionMask::Both})
					{
						// A disagreement must be explained by a nearby boundary.
						auto const cpu = set.Contains(point, mask);
						auto const gpu = BlobContains(blob, origin, point, static_cast<uint32_t>(mask));
						inside_count += cpu ? 1 : 0;
						if (cpu == gpu)
							continue;

						++mismatch_count;
						auto near_boundary = false;
						for (int axis = 0; axis != 3 && !near_boundary; ++axis)
						{
							// Nudge the point both ways along each axis.
							for (auto const sign : {-1.0, 1.0})
							{
								// A nudged point that changes the answer shows the point is on a boundary.
								auto nudged = point;
								(axis == 0 ? nudged.x : axis == 1 ? nudged.y : nudged.z) += sign * band;
								near_boundary |= set.Contains(nudged, mask) != cpu;
							}
						}
						PR_EXPECT(near_boundary);
					}
				}
				PR_EXPECT(inside_count > 1000);
				PR_EXPECT(mismatch_count < 20);
			}
		}

		PRUnitTestMethod(ReassignmentReplacesVolumes, Quick)
		{
			// Reusing a set's storage for a different set of volumes gives the same result as a fresh set.
			auto set = ExclusionSet{};
			auto blob = std::vector<std::byte>{};
			for (int frame = 0; frame != 10; ++frame)
			{
				// A moving sphere, as a dynamic set would be updated each frame.
				auto const volume = ExclusionVolume{.m_shape = EExclusionShape::Sphere, .m_mask = EExclusionMask::Water, .m_position = {frame * 5.0, 0, 0}, .m_radius = 1};
				set.Assign(std::span{&volume, 1});
				set.Local(v2d{0, 0}, blob);
				PR_EXPECT(set.Contains(v3d{frame * 5.0, 0, 0}, EExclusionMask::Water));
				PR_EXPECT(!set.Contains(v3d{frame * 5.0 - 5.0, 0, 0}, EExclusionMask::Water));
				PR_EXPECT(BlobContains(blob, v2d{0, 0}, v3d{frame * 5.0, 0, 0}, shared::ExclusionMaskWater));
				PR_EXPECT(!BlobContains(blob, v2d{0, 0}, v3d{frame * 5.0 - 5.0, 0, 0}, shared::ExclusionMaskWater));
			}
			set.Assign({});
			PR_EXPECT(set.Empty());
		}
	};

	PRUnitTestClass(TerrainExclusionTests)
	{
		// Return the default regression surface.
		static landscape::BaselineSurface MakeSurface()
		{
			// Matches the landscape regression tests' surface.
			return landscape::BaselineSurface(landscape::BaselineSurfaceConfig{.m_seed = 0x1234ABCDu, .m_material_id = Material::DefaultID});
		}

		PRUnitTestMethod(SurfaceHoleQueriesAndRayCast, Quick)
		{
			// A vertical capsule cuts a shaft through the surface at 'centre'. A water-only volume elsewhere is ignored by the terrain.
			auto const undecorated = MakeSurface();
			auto const centre = v2d{137.5, -281.25};
			auto const aside = v2d{180, -281.25};
			auto const height = undecorated.Sample(centre).m_height;
			auto const volumes = std::array{
				ExclusionVolume{.m_shape = EExclusionShape::Capsule, .m_mask = EExclusionMask::Terrain, .m_position = {centre.x, centre.y, height}, .m_radius = 3, .m_half_length = 20},
				ExclusionVolume{.m_shape = EExclusionShape::Sphere, .m_mask = EExclusionMask::Water, .m_position = {aside.x, aside.y, undecorated.Sample(aside).m_height}, .m_radius = 5},
			};
			auto const surface = undecorated.WithExclusions(volumes);
			PR_EXPECT(surface.Exclusions().Count() == 1);
			PR_EXPECT(undecorated.Exclusions().Empty() && !undecorated.SurfaceExcluded(centre));

			// The surface keeps its heights; the exclusion queries report the hole.
			PR_EXPECT(surface.Sample(centre).m_height == height);
			PR_EXPECT(surface.SurfaceExcluded(centre) && surface.SurfaceExcluded(centre + v2d{2.5, 0}));
			PR_EXPECT(!surface.SurfaceExcluded(centre + v2d{3.5, 0}) && !surface.SurfaceExcluded(aside));
			PR_EXPECT(surface.Excludes(v3d{centre.x, centre.y, height - 10}));
			PR_EXPECT(!surface.Excludes(v3d{aside.x, aside.y, undecorated.Sample(aside).m_height}));

			// A ray down the shaft passes through the removed surface and finds nothing, while a ray beside it hits the surface.
			auto const options = RayCastOptions{.m_max_distance = 200, .m_tolerance = 0.001};
			auto const shaft = RayCast(surface, v4d{centre.x, centre.y, height + 50, 1}, -v4d::ZAxis(), options);
			PR_EXPECT(!shaft.m_hit);
			PR_EXPECT(RayCast(undecorated, v4d{centre.x, centre.y, height + 50, 1}, -v4d::ZAxis(), options).m_hit);
			auto const beside = centre + v2d{6, 0};
			auto const beside_hit = RayCast(surface, v4d{beside.x, beside.y, height + 50, 1}, -v4d::ZAxis(), options);
			PR_EXPECT(beside_hit.m_hit && std::abs(beside_hit.m_position.z - surface.Sample(beside).m_height) <= 0.01);

			// An oblique ray aimed into the hole passes through it, but one that also crosses the surface outside the hole hits there.
			auto const into = RayCast(surface, v4d{centre.x - 1, centre.y, height + 20, 1}, v4d{0.05, 0, -1, 0}, options);
			PR_EXPECT(!into.m_hit || !surface.SurfaceExcluded(v2d{into.m_position.x, into.m_position.y}));
			auto const across = RayCast(surface, v4d{centre.x - 20, centre.y, height + 30, 1}, v4d{1, 0, -0.5, 0}, options);
			PR_EXPECT(across.m_hit && !surface.SurfaceExcluded(v2d{across.m_position.x, across.m_position.y}));

			// The blob agrees with the CPU surface query at the surface point.
			auto const blob = surface.LocalExclusions(v2d{100, -300});
			PR_EXPECT(BlobContains(blob, v2d{100, -300}, v3d{centre.x, centre.y, height}, shared::ExclusionMaskTerrain));
			PR_EXPECT(!BlobContains(blob, v2d{100, -300}, v3d{aside.x, aside.y, undecorated.Sample(aside).m_height}, shared::ExclusionMaskBoth));
		}

		PRUnitTestMethod(DecalsAndExclusionsAreIndependent, Quick)
		{
			// Adding decals keeps exclusions, and adding exclusions keeps decals.
			auto const undecorated = MakeSurface();
			auto const centre = v2d{137.5, -281.25};
			auto const decal = landscape::TerrainDecal{.m_centre = centre + v2d{30, 0}, .m_pad_radius = 4.0, .m_blend_radius = 9.0, .m_height = 1.0, .m_user = 7};
			auto const volume = ExclusionVolume{.m_shape = EExclusionShape::Sphere, .m_mask = EExclusionMask::Both, .m_position = {centre.x, centre.y, undecorated.Sample(centre).m_height}, .m_radius = 3};
			auto const a = undecorated.WithExclusions(std::span{&volume, 1}).WithDecals(std::span{&decal, 1});
			auto const b = undecorated.WithDecals(std::span{&decal, 1}).WithExclusions(std::span{&volume, 1});
			for (auto const* surface : {&a, &b})
			{
				// Both orders give a surface with the decal and the hole.
				PR_EXPECT(surface->Decals().size() == 1 && surface->Exclusions().Count() == 1);
				PR_EXPECT(surface->SurfaceExcluded(centre));
				PR_EXPECT(std::abs(surface->Sample(decal.m_centre).m_height - 1.0) <= 1e-9);
			}

			// Replacing exclusions with none removes the hole and keeps the decal.
			auto const cleared = a.WithExclusions({});
			PR_EXPECT(cleared.Exclusions().Empty() && cleared.Decals().size() == 1 && !cleared.SurfaceExcluded(centre));

			// An invalid volume is rejected.
			auto bad = volume;
			bad.m_radius = -1;
			PR_THROWS(undecorated.WithExclusions(std::span{&bad, 1}), std::invalid_argument);
		}
	};

	PRUnitTestClass(ExclusionVolumeTimingTests)
	{
		// Return 'count' spheres, boxes and capsules spread over a 200 m square.
		static std::vector<ExclusionVolume> SpreadVolumes(int count)
		{
			// A fixed seed keeps the measurement repeatable.
			auto rng = std::mt19937{777};
			auto uniform = std::uniform_real_distribution<double>(-100, 100);
			auto volumes = std::vector<ExclusionVolume>{};
			for (int i = 0; i != count; ++i)
			{
				// Mix the analytic shapes with a typical size of a few metres.
				volumes.push_back(ExclusionVolume{
					.m_shape = static_cast<EExclusionShape>(i % 3),
					.m_mask = EExclusionMask::Both,
					.m_position = {uniform(rng), uniform(rng), uniform(rng) * 0.1},
					.m_rotation = AxisAngle(0, 0, 1, 0.5 * i),
					.m_radius = 3,
					.m_half_extents = {3, 2, 4},
					.m_half_length = 2,
				});
			}
			return volumes;
		}

		// Return the mean time per call of 'fn' over 'count' calls, in nanoseconds.
		template <typename Fn>
		static double TimeNs(int count, Fn fn)
		{
			// The accumulated result is consumed so the calls cannot be removed.
			auto sink = 0;
			auto const start = std::chrono::steady_clock::now();
			for (int i = 0; i != count; ++i)
				sink += fn(i) ? 1 : 0;

			auto const elapsed = std::chrono::duration<double, std::nano>(std::chrono::steady_clock::now() - start).count();
			PR_EXPECT(sink >= 0);
			return elapsed / count;
		}

		PRUnitTestMethod(MeasureQueryCosts, Quick)
		{
			// Query points over a slightly larger square than the volumes, near the volumes' heights.
			auto rng = std::mt19937{99};
			auto uniform = std::uniform_real_distribution<double>(-110, 110);
			auto points = std::vector<v3d>{};
			for (int i = 0; i != 4096; ++i)
				points.push_back(v3d{uniform(rng), uniform(rng), uniform(rng) * 0.05});

			auto const base = landscape::BaselineSurface(landscape::BaselineSurfaceConfig{.m_seed = 0x1234ABCDu, .m_material_id = Material::DefaultID});
			auto const samples = 20000;
			for (auto const count : {0, 1, 16, 256})
			{
				// Build the set, its blob and a surface carrying the same volumes.
				auto const volumes = SpreadVolumes(count);
				auto const set = ExclusionSet(volumes);
				auto const blob = set.Local(v2d{0, 0});
				auto const surface = base.WithExclusions(volumes);
				auto const contains_ns = TimeNs(samples, [&](int i) { return set.Contains(points[i % points.size()], EExclusionMask::Both); });
				auto const blob_ns = TimeNs(samples, [&](int i) { return BlobContains(blob, v2d{0, 0}, points[i % points.size()], shared::ExclusionMaskBoth); });
				auto const sample_ns = TimeNs(samples, [&](int i) { auto const& p = points[i % points.size()]; return surface.Sample(v2d{p.x, p.y}).m_height > 0; });
				auto const surface_ns = TimeNs(samples, [&](int i) { auto const& p = points[i % points.size()]; return surface.SurfaceExcluded(v2d{p.x, p.y}); });
				auto const ray_ns = TimeNs(200, [&](int i) { auto const& p = points[i % points.size()]; return RayCast(surface, v4d{p.x, p.y, 500, 1}, v4d{0.3, 0.1, -1, 0}).m_hit; });
				log_stream() << std::format("Exclusion query costs, {} volumes: Contains={:.1f} ns, blob ExclusionContains={:.1f} ns, Sample={:.1f} ns, SurfaceExcluded={:.1f} ns, RayCast={:.0f} ns\n", count, contains_ns, blob_ns, sample_ns, surface_ns, ray_ns);
			}

			// Time a dynamic-style rebuild of 16 volumes into reused storage.
			auto set = ExclusionSet{};
			auto blob = std::vector<std::byte>{};
			auto const moving = SpreadVolumes(16);
			auto const rebuild_ns = TimeNs(2000, [&](int) { set.Assign(moving); set.Local(v2d{0, 0}, blob); return blob.empty(); });
			log_stream() << std::format("Exclusion rebuild of 16 volumes with blob: {:.0f} ns\n", rebuild_ns);
		}
	};
}
#endif
