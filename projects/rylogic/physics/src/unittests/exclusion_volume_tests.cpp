//*********************************************
// Physics Terrain
//  Copyright (C) Rylogic Ltd 2026
//*********************************************
// Physics use of exclusion volumes. See pr/geometry/exclusion_volumes.h and pr/physics/terrain/exclusion_masks.hlsli.
#if PR_UNITTESTS
#include <chrono>
#include <random>
#include "pr/common/unittests.h"
#include "pr/physics/materials/material.h"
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

		// Return true if the single-precision blob reader reports 'point' (world space) as inside, for a blob built about 'origin_xy'.
		bool BlobContains(std::span<std::byte const> blob, v2d origin_xy, v3d point, uint32_t mask)
		{
			// The blob stores X and Y relative to its origin and Z absolute.
			auto const local = hlsl::float3(static_cast<float>(point.x - origin_xy.x), static_cast<float>(point.y - origin_xy.y), static_cast<float>(point.z));
			return geometry::shared::ExclusionContains(geometry::shared::ExclusionBlobView{blob}, 0, local, mask);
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
				geometry::ExclusionVolume{.m_shape = geometry::EExclusionShape::Capsule, .m_mask = shared::ExclusionMaskTerrain, .m_position = {centre.x, centre.y, height}, .m_radius = 3, .m_half_length = 20},
				geometry::ExclusionVolume{.m_shape = geometry::EExclusionShape::Sphere, .m_mask = shared::ExclusionMaskWater, .m_position = {aside.x, aside.y, undecorated.Sample(aside).m_height}, .m_radius = 5},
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
			auto const volume = geometry::ExclusionVolume{.m_shape = geometry::EExclusionShape::Sphere, .m_mask = shared::ExclusionMaskBoth, .m_position = {centre.x, centre.y, undecorated.Sample(centre).m_height}, .m_radius = 3};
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

			// Physics gives no meaning to other selection bits or to an empty mask, so both are rejected.
			for (auto const mask : {0u, 4u, shared::ExclusionMaskTerrain | 0x100u})
			{
				// Mask validation does not depend on the other volume members.
				auto unknown = volume;
				unknown.m_mask = mask;
				PR_THROWS(undecorated.WithExclusions(std::span{&unknown, 1}), std::invalid_argument);
			}
		}
	};

	PRUnitTestClass(ExclusionVolumeTimingTests)
	{
		// Return 'count' spheres, boxes and capsules spread over a 200 m square.
		static std::vector<geometry::ExclusionVolume> SpreadVolumes(int count)
		{
			// A fixed seed keeps the measurement repeatable.
			auto rng = std::mt19937{777};
			auto uniform = std::uniform_real_distribution<double>(-100, 100);
			auto volumes = std::vector<geometry::ExclusionVolume>{};
			for (int i = 0; i != count; ++i)
			{
				// Mix the analytic shapes with a typical size of a few metres.
				volumes.push_back(geometry::ExclusionVolume{
					.m_shape = static_cast<geometry::EExclusionShape>(i % 3),
					.m_mask = shared::ExclusionMaskBoth,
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
				auto const set = geometry::ExclusionSet(volumes);
				auto const blob = set.Local(v2d{0, 0});
				auto const surface = base.WithExclusions(volumes);
				auto const contains_ns = TimeNs(samples, [&](int i) { return set.Contains(points[i % points.size()], shared::ExclusionMaskBoth); });
				auto const blob_ns = TimeNs(samples, [&](int i) { return BlobContains(blob, v2d{0, 0}, points[i % points.size()], shared::ExclusionMaskBoth); });
				auto const sample_ns = TimeNs(samples, [&](int i) { auto const& p = points[i % points.size()]; return surface.Sample(v2d{p.x, p.y}).m_height > 0; });
				auto const surface_ns = TimeNs(samples, [&](int i) { auto const& p = points[i % points.size()]; return surface.SurfaceExcluded(v2d{p.x, p.y}); });
				auto const ray_ns = TimeNs(200, [&](int i) { auto const& p = points[i % points.size()]; return RayCast(surface, v4d{p.x, p.y, 500, 1}, v4d{0.3, 0.1, -1, 0}).m_hit; });
				log_stream() << std::format("Exclusion query costs, {} volumes: Contains={:.1f} ns, blob ExclusionContains={:.1f} ns, Sample={:.1f} ns, SurfaceExcluded={:.1f} ns, RayCast={:.0f} ns\n", count, contains_ns, blob_ns, sample_ns, surface_ns, ray_ns);
			}

			// Time a dynamic-style rebuild of 16 volumes into reused storage.
			auto set = geometry::ExclusionSet{};
			auto blob = std::vector<std::byte>{};
			auto const moving = SpreadVolumes(16);
			auto const rebuild_ns = TimeNs(2000, [&](int) { set.Assign(moving); set.Local(v2d{0, 0}, blob); return blob.empty(); });
			log_stream() << std::format("Exclusion rebuild of 16 volumes with blob: {:.0f} ns\n", rebuild_ns);
		}
	};
}
#endif
