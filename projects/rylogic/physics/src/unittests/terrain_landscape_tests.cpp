//*********************************************
// Physics Terrain
//  Copyright (C) Rylogic Ltd 2026
//*********************************************
#if PR_UNITTESTS
#include <chrono>
#include <future>
#include <random>
#include <ranges>
#include <thread>
#include "pr/common/unittests.h"
#include "pr/algorithm/perlin_noise.h"
#include "pr/physics/materials/material.h"
#include "pr/physics/terrain/landscape/landscape.h"
#include "pr/physics/terrain/landscape/baseline_surface.hlsli"
#include "pr/physics/terrain/landscape/terrain_decals.hlsli"

namespace pr::physics::terrain::landscape::tests
{
	namespace
	{
		// Return one default baseline surface used by the terrain regression tests.
		BaselineSurface MakeSurface()
		{
			return BaselineSurface(BaselineSurfaceConfig{
				.m_seed = 0x1234ABCDu,
				.m_material_id = Material::DefaultID,
			});
		}

		// Return one centered finite-difference derivative for the baseline surface height.
		v2d FiniteDifferenceGradient(BaselineSurface const& surface, v2d position_xy, double step)
		{
			auto const dx = (surface.Sample(v2d{position_xy.x + step, position_xy.y}).m_height - surface.Sample(v2d{position_xy.x - step, position_xy.y}).m_height) / (2.0 * step);
			auto const dy = (surface.Sample(v2d{position_xy.x, position_xy.y + step}).m_height - surface.Sample(v2d{position_xy.x, position_xy.y - step}).m_height) / (2.0 * step);
			return v2d{dx, dy};
		}

		// Require two terrain samples to agree within mixed absolute and relative tolerances.
		void ExpectNear(SurfaceSample const& lhs, SurfaceSample const& rhs, double tolerance)
		{
			PR_EXPECT(std::abs(lhs.m_height - rhs.m_height) <= tolerance * std::max({1.0, std::abs(lhs.m_height), std::abs(rhs.m_height)}));
			PR_EXPECT(Length(lhs.m_gradient_xy - rhs.m_gradient_xy) <= tolerance * std::max({1.0, Length(lhs.m_gradient_xy), Length(rhs.m_gradient_xy)}));
			PR_EXPECT(lhs.m_material_id == rhs.m_material_id);
		}
	}

	PRUnitTestClass(TerrainLandscapeTests)
	{
		// Packed gradient selection must preserve every corner direction, including the four repeated entries.
		PRUnitTestMethod(OriginalNoiseGradientTable, Quick)
		{
			auto expected = std::array<pr::algorithm::shared::NoiseReal3, 16>{{
				{1, 1, 0}, {-1, 1, 0}, {1, -1, 0}, {-1, -1, 0},
				{1, 0, 1}, {-1, 0, 1}, {1, 0, -1}, {-1, 0, -1},
				{0, 1, 1}, {0, -1, 1}, {0, 1, -1}, {0, -1, -1},
				{1, 1, 0}, {0, -1, 1}, {-1, 1, 0}, {0, -1, -1},
			}};
			for (uint32_t index = 0; index != 256; ++index)
				PR_EXPECT(All(pr::algorithm::shared::NoiseGradient(index) == expected[index & 15]));
		}

		// Pin untouched pre-interop CPU samples so both shared paths cannot silently redefine the seeded landscape.
		PRUnitTestMethod(OriginalDoublePrecisionGoldenSamples, Quick)
		{
			// Captured with VS2026 v145 Debug before extracting the evaluator; columns are seed, XY, height, d/dx, d/dy.
			struct Golden
			{
				uint32_t m_seed;
				double m_x, m_y, m_height, m_dx, m_dy;
			};
			auto const golden = std::array{
				Golden{0, 0, 0, -40.444455061792326, -0.052994628330581536, -0.18048986208123949},
				Golden{0, -1732.125, 845.75, -13.561110606069061, -0.085916236914072658, 0.14793085877910553},
				Golden{0, 4000, 0, 131.41609925570515, -0.12613237852244147, 0.098962602780610198},
				Golden{0, -1000000, 1000000, 71.495591198924842, 0.54590277077801264, -0.14456107777661231},
				Golden{42, 0, 0, -34.275864262002301, -0.023753021077289126, 0.099738091632972689},
				Golden{42, -1732.125, 845.75, -16.363474506446043, 0.028061813621000804, -0.045633719683946639},
				Golden{42, 4000, 0, 35.149761034473947, -0.12633481819337139, -0.056576791906619323},
				Golden{42, -1000000, 1000000, -16.505697581530004, 0.0022780842564344931, -0.10585267032534719},
				Golden{12648430, 0, 0, 23.157891633246322, -0.19622573987896538, -0.47081938468783108},
				Golden{12648430, -1732.125, 845.75, -3.3973069162501517, 0.08725645829141894, 0.097865920489424552},
				Golden{12648430, 4000, 0, -46.682805970167308, 0.056043354947194438, -0.1628626783636466},
				Golden{12648430, -1000000, 1000000, 189.28827921356748, -0.28064343494875588, 0.52585219023282159},
				Golden{4294967295u, 0, 0, 34.300620693872247, -0.0010110151776767384, 0.48090187529939521},
				Golden{4294967295u, -1732.125, 845.75, 1.1495370704610046, 0.0644987469096579, -0.068850701577611584},
				Golden{4294967295u, 4000, 0, 312.04196672604985, -0.90697967362907794, -0.3459226102797977},
				Golden{4294967295u, -1000000, 1000000, 230.02876254207285, -0.090663634585462782, -0.30760454344553056},
			};
			// A threshold above the unit range disables basins exactly, so the goldens continue to pin the land families.
			double max_height_error = 0, max_gradient_error = 0;
			for (auto const& item : golden)
			{
				auto const surface = BaselineSurface(BaselineSurfaceConfig{.m_seed = item.m_seed, .m_basin_threshold = 2});
				auto const actual = surface.Sample(v2d{item.m_x, item.m_y});
				ExpectNear(actual, {.m_height = item.m_height, .m_gradient_xy = v2d{item.m_dx, item.m_dy}}, 1.0e-12);
				max_height_error = std::max(max_height_error, std::abs(actual.m_height - item.m_height));
				max_gradient_error = std::max({max_gradient_error, std::abs(actual.m_gradient_xy.x - item.m_dx), std::abs(actual.m_gradient_xy.y - item.m_dy)});
			}
			log_stream() << std::format("Terrain original CPU goldens: height_error={:.17g} gradient_error={:.17g}\n", max_height_error, max_gradient_error);
		}

		// Basins must lower lowland terrain by about the basin depth, suppress basins in mountains, and keep smooth, differentiable shorelines.
		PRUnitTestMethod(BasinsFormSmoothLowlandDepressions, Quick)
		{
			// Compare the default surface with the same seed and basins disabled across the 8 km domain.
			auto const surface = MakeSurface();
			auto dry_config = surface.Config();
			dry_config.m_basin_threshold = 2;
			auto const dry = BaselineSurface(dry_config);
			auto full_basin_count = 0, shore_count = 0;
			auto max_shore_gradient_error = 0.0;
			for (auto y = -4000.0; y <= 4000.0; y += 50.0)
			{
				for (auto x = -4000.0; x <= 4000.0; x += 50.0)
				{
					// Split samples by basin weight: full basins, shorelines, and dry land.
					auto weights = shared::double4{};
					auto const xy = v2d{x, y};
					auto const result = shared::BaselineEvaluate(surface.Recipe(), xy, weights);
					PR_EXPECT(result.m_status == 0);
					PR_EXPECT(std::abs(weights.x + weights.y + weights.z + weights.w - 1) < 1e-6);
					auto const wet = surface.Sample(xy);
					auto const land = dry.Sample(xy);
					if (weights.w == 0)
					{
						PR_EXPECT(wet.m_height == land.m_height);
						continue;
					}

					// Basins lie below the land they replace; full basins lie close to the plains floor minus the depth.
					PR_EXPECT(wet.m_height < land.m_height + 1e-9);
					if (weights.w > 0.999)
						++full_basin_count;
					else
					{
						// The analytic gradient must stay consistent through the shoreline blend.
						++shore_count;
						auto const fd = FiniteDifferenceGradient(surface, xy, 1.0e-3);
						max_shore_gradient_error = std::max(max_shore_gradient_error, Length(wet.m_gradient_xy - fd));
					}
				}
			}
			log_stream() << std::format("Terrain basins: full={} shore={} max_shore_gradient_error={:.3g}\n", full_basin_count, shore_count, max_shore_gradient_error);
			PR_EXPECT(full_basin_count > 0);
			PR_EXPECT(shore_count > 0);
			PR_EXPECT(max_shore_gradient_error < 2.0e-2);

			// A non-finite basin setting is rejected with the other configuration scalars.
			auto config = BaselineSurfaceConfig{};
			config.m_basin_depth_m = std::numeric_limits<double>::infinity();
			PR_THROWS(BaselineSurface{config}, std::invalid_argument);
		}

		PRUnitTestMethod(BoundedRayCastRefinesCrossingsAndReportsLimits, Quick)
		{
			// Planes provide exact reference intersections for vertical, oblique, horizontal and inside-origin rays.
			struct Plane
			{
				v2d m_gradient = v2d::Zero();
				SurfaceSample Sample(v2d xy) const
				{
					return SurfaceSample{.m_height = Dot(m_gradient, xy), .m_gradient_xy = m_gradient};
				}
			};
			auto const flat = Plane{};
			auto const origin = v4d{0, 0, 10, 1};
			auto const down = RayCast(flat, origin, v4d{0, 0, -2, 0}, {.m_max_distance = 20, .m_tolerance = 0.0001});
			PR_EXPECT(down.m_hit && std::abs(down.m_distance - 10) <= 0.0001);

			// Vertical rays need one sample. A planar crossing within one search step is bracketed by the tangent-plane prediction and closed
			// by one more sample.
			PR_EXPECT(down.m_samples == 1);
			auto const close_hit = RayCast(Plane{v2d{0.3, -0.2}}, v4d{0, 0, 1, 1}, v4d{0.05, 0, -1, 0}, {.m_max_distance = 2, .m_max_horizontal_step = 0.05, .m_tolerance = 0.002});
			PR_EXPECT(close_hit.m_hit && close_hit.m_samples == 3);
			PR_EXPECT(close_hit.m_position.z <= 0.3 * close_hit.m_position.x && close_hit.m_position.z >= 0.3 * close_hit.m_position.x - 0.002);
			auto const oblique = RayCast(flat, origin, v4d{1, 0, -0.1, 0});
			PR_EXPECT(oblique.m_hit && std::abs(oblique.m_distance - std::sqrt(10100.0)) <= 0.01);
			auto const steep = RayCast(Plane{v2d{0.3, -0.2}}, origin, v4d{0.05, 0, -1, 0}, {.m_max_distance = 20, .m_max_horizontal_step = 0.05, .m_tolerance = 0.002});
			PR_EXPECT(steep.m_hit && std::abs(steep.m_position.z - 0.3 * steep.m_position.x) <= 0.002);
			PR_EXPECT(steep.m_samples <= 30);
			auto const horizontal = RayCast(Plane{v2d{0.5, 0}}, origin, v4d::XAxis());
			PR_EXPECT(horizontal.m_hit && std::abs(horizontal.m_distance - 20) <= 0.01);
			PR_EXPECT(RayCast(flat, v4d::Origin(), v4d::ZAxis()).m_distance == 0);
			PR_EXPECT(RayCast(flat, v4d{0, 0, -1, 1}, v4d::ZAxis()).m_hit);
			PR_EXPECT(!RayCast(flat, origin, v4d::ZAxis(), {.m_max_distance = 20}).m_hit);
			PR_EXPECT(!RayCast(flat, origin, -v4d::ZAxis(), {.m_max_distance = 9}).m_hit);
			PR_EXPECT(RayCast(flat, origin, -v4d::ZAxis(), {.m_max_distance = 10}).m_hit);
			PR_THROWS(RayCast(flat, origin, v4d::Zero()), std::invalid_argument);
			PR_THROWS(RayCast(flat, origin, v4d::ZAxis(), {.m_max_horizontal_step = 0}), std::invalid_argument);
			PR_THROWS(RayCast(flat, origin, v4d::XAxis(), {.m_max_distance = 20, .m_max_samples = 2}), std::runtime_error);

			// A narrow ridge demonstrates why sampling resolution is not a conservative intersection guarantee.
			struct Ridge
			{
				SurfaceSample Sample(v2d xy) const
				{
					auto const height = 2 * std::exp(-400 * (xy.x - 0.5) * (xy.x - 0.5));
					return SurfaceSample{.m_height = height, .m_gradient_xy = v2d{-800 * (xy.x - 0.5) * height, 0}};
				}
			};
			auto const grazing_origin = v4d{0, 0, 1, 1};
			PR_EXPECT(!RayCast(Ridge{}, grazing_origin, v4d::XAxis(), {.m_max_distance = 1, .m_max_horizontal_step = 1}).m_hit);
			auto const ridge_hit = RayCast(Ridge{}, grazing_origin, v4d::XAxis(), {.m_max_distance = 1, .m_max_horizontal_step = 0.01, .m_tolerance = 0.0001});
			PR_EXPECT(ridge_hit.m_hit);
			PR_EXPECT(std::abs(ridge_hit.m_distance - (0.5 - std::sqrt(std::log(2.0) / 400))) <= 0.0001);

			// Check the real procedural evaluator without replacing it with a triangulated rendering proxy.
			auto const surface = MakeSurface();
			auto const height = surface.Sample(v2d{60, 80}).m_height;
			auto const hit = RayCast(surface, v4d{60, 80, height + 50, 1}, -v4d::ZAxis());
			PR_EXPECT(hit.m_hit && std::abs(hit.m_position.z - height) <= 0.01);
			PR_EXPECT(hit.m_samples <= 32768);
		}

		PRUnitTestMethod(RejectsInvalidConfigAndCoordinates, Quick)
		{
			auto config = BaselineSurfaceConfig{};
			config.m_supported_coordinate_abs_m = 0.0;
			PR_THROWS(BaselineSurface{config}, std::invalid_argument);

			config = BaselineSurfaceConfig{};
			config.m_material_id = Material::MaxMaterialId;
			PR_THROWS(BaselineSurface{config}, std::invalid_argument);

			config = BaselineSurfaceConfig{};
			config.m_plains.m_wavelength_m = -1.0;
			PR_THROWS(BaselineSurface{config}, std::invalid_argument);

			config = BaselineSurfaceConfig{};
			config.m_hills.m_octave_count = BaselineSurface::MaxOctaveCount + 1;
			PR_THROWS(BaselineSurface{config}, std::invalid_argument);

			auto const surface = MakeSurface();
			PR_THROWS(surface.Sample(v2d{std::numeric_limits<double>::quiet_NaN(), 0.0}), std::invalid_argument);
			PR_THROWS(surface.Sample(v2d{surface.Config().m_supported_coordinate_abs_m + 1.0, 0.0}), std::out_of_range);

			// Finite configuration scalars can still exceed the representable noise lattice during evaluation.
			config = BaselineSurfaceConfig{};
			config.m_domain_warp.m_wavelength_m = 1e-300;
			auto const unrepresentable = BaselineSurface(config);
			PR_THROWS(unrepresentable.Sample(v2d{1, 1}), std::runtime_error);
		}

		PRUnitTestMethod(DeterminismGradientsAndNormalsRemainStable, Quick)
		{
			auto const surface = MakeSurface();
			auto const positions = std::array<v2d, 6>
			{
				v2d{-4000.0, 0.0},
				v2d{-1732.125, 845.75},
				v2d{-17.0, -11.0},
				v2d{0.0, 0.0},
				v2d{1137.5, -2842.25},
				v2d{3999.5, 3999.25},
			};
			auto baseline = std::array<SurfaceSample, positions.size()>{};
			auto reordered = std::array<SurfaceSample, positions.size()>{};
			for (auto index = size_t{}; index != positions.size(); ++index)
				baseline[index] = surface.Sample(positions[index]);
			for (auto index = positions.size(); index-- != 0;)
				reordered[index] = surface.Sample(positions[index]);

			for (auto index = size_t{}; index != positions.size(); ++index)
			{
				ExpectNear(baseline[index], reordered[index], 1.0e-12);
				PR_EXPECT(IsFinite(baseline[index].m_height));
				PR_EXPECT(IsFinite(baseline[index].m_gradient_xy));
				PR_EXPECT(std::abs(Length(baseline[index].Normal()) - 1.0) < 1.0e-10);
			}
		}

		PRUnitTestMethod(BatchSamplingMatchesScalarAcrossBoundaryCases, Quick)
		{
			auto const surface = MakeSurface();
			auto const positions = std::vector<v2d>
			{
				v2d{-2048.0, -2048.0},
				v2d{-0.25, -0.25},
				v2d{-0.25, -0.25},
				v2d{0.25, -0.25},
				v2d{0.25, 0.25},
				v2d{-0.25, 0.25},
				v2d{3999.875, -3999.875},
			};
			auto batch = std::vector<SurfaceSample>(positions.size());
			surface.Sample(positions, batch);
			for (auto index = size_t{}; index != positions.size(); ++index)
				ExpectNear(batch[index], surface.Sample(positions[index]), 1.0e-12);

			auto empty_positions = std::span<v2d const>{};
			auto empty_samples = std::span<SurfaceSample>{};
			surface.Sample(empty_positions, empty_samples);

			auto wrong = std::vector<SurfaceSample>(positions.size() - 1);
			PR_THROWS(surface.Sample(positions, wrong), std::invalid_argument);
		}

		PRUnitTestMethod(PerlinAndLandscapeDerivativesMatchFiniteDifferences, Quick)
		{
			auto const noise = algorithm::PerlinNoiseGenerator(98765);
			auto const noise_sample = noise.NoiseWithDerivatives(0.73, -1.17, 2.41);
			auto const noise_step = 1.0e-5;
			auto const noise_dx = (noise.NoiseWithDerivatives(0.73 + noise_step, -1.17, 2.41).m_value - noise.NoiseWithDerivatives(0.73 - noise_step, -1.17, 2.41).m_value) / (2.0 * noise_step);
			auto const noise_dy = (noise.NoiseWithDerivatives(0.73, -1.17 + noise_step, 2.41).m_value - noise.NoiseWithDerivatives(0.73, -1.17 - noise_step, 2.41).m_value) / (2.0 * noise_step);
			PR_EXPECT(std::abs(noise_sample.m_dx - noise_dx) < 5.0e-5);
			PR_EXPECT(std::abs(noise_sample.m_dy - noise_dy) < 5.0e-5);

			auto const surface = MakeSurface();
			auto const position = v2d{137.25, -281.875};
			auto const sample = surface.Sample(position);
			auto const fd = FiniteDifferenceGradient(surface, position, 1.0e-3);
			PR_EXPECT(Length(sample.m_gradient_xy - fd) < 2.0e-2);
		}

		PRUnitTestMethod(PrecisionAndConcurrentReadsRemainValidAcrossEightKilometres, Quick)
		{
			auto const surface = MakeSurface();
			auto found_sensitive_case = false;
			for (auto const base : std::array<v2d, 4>{v2d{3999.99, -1275.4321}, v2d{-3999.98, 2111.25}, v2d{3210.123, -2710.456}, v2d{-2875.875, 3888.5}})
			{
				auto const lhs = surface.Sample(base);
				auto const rhs = surface.Sample(base + v2d{0.01, -0.01});
				if (std::abs(lhs.m_height - rhs.m_height) > 1.0e-8 || Length(lhs.m_gradient_xy - rhs.m_gradient_xy) > 1.0e-8)
				{
					found_sensitive_case = true;
					break;
				}
			}
			PR_EXPECT(found_sensitive_case);

			auto const worker_surface = std::async(std::launch::async, []{ return MakeSurface(); }).get();
			ExpectNear(surface.Sample(v2d{512.0, -768.0}), worker_surface.Sample(v2d{512.0, -768.0}), 1.0e-12);

			auto const positions = std::array<v2d, 4>{v2d{-133.0, 278.0}, v2d{0.0, 0.0}, v2d{1820.25, -442.5}, v2d{3900.0, 125.0}};
			auto const expected = std::array<SurfaceSample, 4>
			{
				surface.Sample(positions[0]),
				surface.Sample(positions[1]),
				surface.Sample(positions[2]),
				surface.Sample(positions[3]),
			};
			auto task = [&](int index)
			{
				return surface.Sample(positions[index]);
			};
			auto f0 = std::async(std::launch::async, task, 0);
			auto f1 = std::async(std::launch::async, task, 1);
			auto f2 = std::async(std::launch::async, task, 2);
			auto f3 = std::async(std::launch::async, task, 3);
			ExpectNear(f0.get(), expected[0], 1.0e-12);
			ExpectNear(f1.get(), expected[1], 1.0e-12);
			ExpectNear(f2.get(), expected[2], 1.0e-12);
			ExpectNear(f3.get(), expected[3], 1.0e-12);
		}
	};

	PRUnitTestClass(TerrainDecalTests)
	{
		// Combine every decal directly with the shared math, without the surface's cell grid, as an independent reference for Sample().
		static SurfaceSample BruteForceDecals(BaselineSurface const& undecorated, std::span<TerrainDecal const> decals, v2d position)
		{
			// Accumulate all decals, including those far away, which add nothing.
			auto result = undecorated.Sample(position);
			auto blend = shared::BaselineDecalBlendInit();
			for (auto const& decal : decals)
				blend = shared::BaselineDecalAccumulate(blend, position.x - decal.m_centre.x, position.y - decal.m_centre.y, decal.m_pad_radius, decal.m_blend_radius, decal.m_height);

			auto const field = shared::BaselineDecalResolve(blend, shared::BaselineField(result.m_height, result.m_gradient_xy.x, result.m_gradient_xy.y));
			result.m_height = field.x;
			result.m_gradient_xy = v2d{field.y, field.z};
			return result;
		}

		// A single pad is exactly flat at its height inside the pad, unchanged beyond the blend radius, and continuous across both edges.
		PRUnitTestMethod(SinglePadIsFlatAndBlendsContinuously, Quick)
		{
			auto const undecorated = MakeSurface();
			auto const centre = v2d{137.5, -281.25};
			auto const height = undecorated.Sample(centre).m_height + 0.75;
			auto const decal = TerrainDecal{.m_centre = centre, .m_pad_radius = 4.0, .m_blend_radius = 9.0, .m_height = height, .m_user = 7};
			auto const surface = undecorated.WithDecals(std::span{&decal, 1});
			PR_EXPECT(surface.Decals().size() == 1 && surface.Decals()[0].m_user == 7);

			// Inside the pad the height is the decal height with zero slope, and the material is the surface's.
			for (auto const offset : {v2d{0, 0}, v2d{3.9, 0}, v2d{-2.0, 2.5}, v2d{0, -3.99}})
			{
				auto const sample = surface.Sample(centre + offset);
				PR_EXPECT(std::abs(sample.m_height - height) < 1e-12);
				PR_EXPECT(Length(sample.m_gradient_xy) < 1e-12);
				PR_EXPECT(sample.m_material_id == undecorated.Sample(centre + offset).m_material_id);
			}

			// At and beyond the blend radius the surface is untouched.
			for (auto const offset : {v2d{9.0, 0}, v2d{0, -9.5}, v2d{20, 20}, v2d{-500, 0}})
				ExpectNear(surface.Sample(centre + offset), undecorated.Sample(centre + offset), 1e-12);

			// Heights are continuous across both edges, and gradients in the ring match finite differences.
			auto const step = 1e-6;
			for (auto const radius : {4.0, 9.0})
			{
				auto const inside = surface.Sample(centre + v2d{radius - step, 0}).m_height;
				auto const outside = surface.Sample(centre + v2d{radius + step, 0}).m_height;
				PR_EXPECT(std::abs(inside - outside) < 1e-4);
			}
			for (auto const offset : {v2d{4.5, 0.5}, v2d{-6.0, 2.0}, v2d{1.0, -8.0}, v2d{5.5, 5.5}})
			{
				auto const sample = surface.Sample(centre + offset);
				auto const fd = FiniteDifferenceGradient(surface, centre + offset, 1e-4);
				PR_EXPECT(Length(sample.m_gradient_xy - fd) < 1e-4);
			}
		}

		// Overlapping pads at one height stay flat where they overlap, and the cell grid gives the same result as combining every decal.
		PRUnitTestMethod(OverlappingDecalsMatchBruteForce, Quick)
		{
			auto const undecorated = MakeSurface();

			// Two overlapping pads with the same height form one flat area.
			auto const height = undecorated.Sample(v2d{0, 0}).m_height;
			auto const pair = std::array<TerrainDecal, 2>{
				TerrainDecal{.m_centre = v2d{-3, 0}, .m_pad_radius = 4, .m_blend_radius = 8, .m_height = height},
				TerrainDecal{.m_centre = v2d{3, 0}, .m_pad_radius = 4, .m_blend_radius = 8, .m_height = height},
			};
			auto const paired = undecorated.WithDecals(pair);
			for (auto const x : {-6.5, -1.0, 0.0, 2.5, 6.5})
			{
				auto const sample = paired.Sample(v2d{x, 0.5});
				PR_EXPECT(std::abs(sample.m_height - height) < 1e-12);
				PR_EXPECT(Length(sample.m_gradient_xy) < 1e-12);
			}

			// Many decals of mixed sizes spread over a wide area, including clusters, exercise the cell grid.
			auto decals = std::vector<TerrainDecal>{};
			auto state = uint32_t{0x2545F491};
			auto next = [&state]
			{
				state = 1664525u * state + 1013904223u;
				return (state + 0.5) / 4294967296.0;
			};
			for (int i = 0; i != 300; ++i)
			{
				// Half the decals cluster near the origin so cells hold several decals.
				auto const spread = i % 2 == 0 ? 60.0 : 3000.0;
				auto const centre = v2d{(next() * 2 - 1) * spread, (next() * 2 - 1) * spread};
				auto const pad = 1.0 + next() * 6.0;
				auto const blend = pad + 0.5 + next() * 10.0;
				decals.push_back({.m_centre = centre, .m_pad_radius = pad, .m_blend_radius = blend, .m_height = undecorated.Sample(centre).m_height + (next() - 0.5) * 2, .m_user = static_cast<uint32_t>(i)});
			}
			auto const surface = undecorated.WithDecals(decals);
			PR_EXPECT(surface.Decals().size() == decals.size());
			for (int i = 0; i != 2000; ++i)
			{
				// Sample mostly near decals, where the grid matters, plus random points anywhere.
				auto const& anchor = decals[i % decals.size()];
				auto const position = i % 3 == 0
					? v2d{(next() * 2 - 1) * 3100, (next() * 2 - 1) * 3100}
					: anchor.m_centre + v2d{(next() * 2 - 1) * anchor.m_blend_radius * 1.2, (next() * 2 - 1) * anchor.m_blend_radius * 1.2};
				ExpectNear(surface.Sample(position), BruteForceDecals(undecorated, decals, position), 1e-12);
			}
		}

		// An empty decal set restores the undecorated surface; invalid decals are rejected.
		PRUnitTestMethod(EmptySetAndValidation, Quick)
		{
			auto const undecorated = MakeSurface();
			auto const decal = TerrainDecal{.m_centre = v2d{10, 10}, .m_pad_radius = 2, .m_blend_radius = 5, .m_height = undecorated.Sample(v2d{10, 10}).m_height + 1};
			auto const cleared = undecorated.WithDecals(std::span{&decal, 1}).WithDecals({});
			PR_EXPECT(cleared.Decals().empty());
			ExpectNear(cleared.Sample(v2d{10, 10}), undecorated.Sample(v2d{10, 10}), 1e-12);

			// Pads must be smaller than their blend radius, non-negative, finite, and inside the supported range.
			auto const nan = std::numeric_limits<double>::quiet_NaN();
			auto invalid = [&](TerrainDecal d)
			{
				PR_THROWS(undecorated.WithDecals(std::span{&d, 1}), std::invalid_argument);
			};
			invalid({.m_centre = v2d{0, 0}, .m_pad_radius = 5, .m_blend_radius = 5, .m_height = 0});
			invalid({.m_centre = v2d{0, 0}, .m_pad_radius = -1, .m_blend_radius = 5, .m_height = 0});
			invalid({.m_centre = v2d{nan, 0}, .m_pad_radius = 1, .m_blend_radius = 5, .m_height = 0});
			invalid({.m_centre = v2d{0, 0}, .m_pad_radius = 1, .m_blend_radius = 5, .m_height = nan});
			invalid({.m_centre = v2d{1e9, 0}, .m_pad_radius = 1, .m_blend_radius = 5, .m_height = 0});
		}
	};

	namespace
	{
		// Return surfaces that cover the default terrain, other seeds, and steep, short-wavelength mountains.
		std::vector<BaselineSurface> BoundTestSurfaces()
		{
			auto steep = BaselineSurfaceConfig{.m_seed = 0x5EEDu, .m_material_id = Material::DefaultID};
			steep.m_mountains.m_amplitude = 600.0;
			steep.m_mountains.m_wavelength_m = 100.0;

			auto surfaces = std::vector<BaselineSurface>{};
			surfaces.push_back(MakeSurface());
			surfaces.push_back(BaselineSurface(BaselineSurfaceConfig{.m_material_id = Material::DefaultID}));
			surfaces.push_back(BaselineSurface(BaselineSurfaceConfig{.m_seed = 42u, .m_material_id = Material::DefaultID}));
			surfaces.push_back(BaselineSurface(steep));
			return surfaces;
		}

		// Return decals that overlap each other and sit well above and below the surface near the origin.
		std::vector<TerrainDecal> BoundTestDecals()
		{
			return std::vector<TerrainDecal>{
				{.m_centre = v2d{12.0, -7.0}, .m_pad_radius = 3.0, .m_blend_radius = 9.0, .m_height = 80.0, .m_user = 1},
				{.m_centre = v2d{18.0, -2.0}, .m_pad_radius = 0.0, .m_blend_radius = 6.0, .m_height = -60.0, .m_user = 2},
				{.m_centre = v2d{-140.0, 95.0}, .m_pad_radius = 10.0, .m_blend_radius = 11.0, .m_height = 30.0, .m_user = 3},
			};
		}

		// Samples that test one bound: a dense grid over the rectangle, including its edges and corners, plus random interior points.
		std::vector<v2d> BoundTestPoints(v2d min_xy, v2d max_xy, std::mt19937_64& rng)
		{
			auto points = std::vector<v2d>{};
			for (int j = 0; j != 9; ++j)
			{
				// One row of the grid.
				for (int i = 0; i != 9; ++i)
					points.push_back(v2d{min_xy.x + (max_xy.x - min_xy.x) * i / 8.0, min_xy.y + (max_xy.y - min_xy.y) * j / 8.0});
			}
			auto unit = std::uniform_real_distribution<double>(0.0, 1.0);
			for (int i = 0; i != 32; ++i)
				points.push_back(v2d{min_xy.x + (max_xy.x - min_xy.x) * unit(rng), min_xy.y + (max_xy.y - min_xy.y) * unit(rng)});

			return points;
		}

		// How closely bounds fit the sampled surface. Ratios are the sampled range over the bound range, so 1 is a perfect fit.
		struct Tightness
		{
			int m_count = 0;
			double m_height_ratio_sum = 0.0;
			double m_slope_ratio_sum = 0.0;
			double m_height_width_sum = 0.0;
			double m_slope_bound_sum = 0.0;

			// Check that every point lies inside 'bound', and record how tight the bound is.
			void Check(BaselineSurface const& surface, SurfaceBound const& bound, std::span<v2d const> points)
			{
				// Every sampled height and slope must lie inside the bound.
				PR_EXPECT(bound.Bounded());
				auto lo = std::numeric_limits<double>::infinity();
				auto hi = -std::numeric_limits<double>::infinity();
				auto slope = 0.0;
				for (auto const& point : points)
				{
					// Compare one sample with the bound.
					auto const sample = surface.Sample(point);
					auto const gradient = Length(sample.m_gradient_xy);
					PR_EXPECT(bound.m_height_min <= sample.m_height && sample.m_height <= bound.m_height_max);
					PR_EXPECT(gradient <= bound.m_slope_max);
					lo = std::min(lo, sample.m_height);
					hi = std::max(hi, sample.m_height);
					slope = std::max(slope, gradient);
				}

				// Record the fit.
				m_count += 1;
				m_height_ratio_sum += (hi - lo) / std::max(bound.m_height_max - bound.m_height_min, 1e-12);
				m_slope_ratio_sum += slope / std::max(bound.m_slope_max, 1e-12);
				m_height_width_sum += bound.m_height_max - bound.m_height_min;
				m_slope_bound_sum += bound.m_slope_max;
			}

			// Return a one-line report of the mean fit.
			std::string Report(std::string_view label) const
			{
				auto const n = std::max(m_count, 1);
				return std::format("{}: {} bounds, mean height width {:.3f} m (sampled/bound {:.3f}), mean slope bound {:.3f} (sampled/bound {:.3f})\n",
					label, m_count, m_height_width_sum / n, m_height_ratio_sum / n, m_slope_bound_sum / n, m_slope_ratio_sum / n);
			}
		};
	}

	PRUnitTestClass(TerrainSurfaceBoundsTests)
	{
		PRUnitTestMethod(BoundsContainSampledSurface, Quick)
		{
			// Random rectangles from 1 m to 64 m across, anywhere within 2 km of the origin, must contain every sampled height and slope.
			auto rng = std::mt19937_64(0xB0D5u);
			auto position = std::uniform_real_distribution<double>(-2000.0, 1936.0);
			auto size = std::uniform_real_distribution<double>(1.0, 64.0);
			auto index = 0;
			for (auto const& surface : BoundTestSurfaces())
			{
				// Bound and sample each rectangle on this surface.
				auto tightness = Tightness{};
				for (int i = 0; i != 40; ++i)
				{
					auto const min_xy = v2d{position(rng), position(rng)};
					auto const max_xy = min_xy + v2d{size(rng), size(rng)};
					auto const points = BoundTestPoints(min_xy, max_xy, rng);
					tightness.Check(surface, BoundSurface(surface, min_xy, max_xy), points);
				}
				log_stream() << tightness.Report(std::format("Surface {}", index++));
			}
		}

		PRUnitTestMethod(BoundsContainDecoratedSurface, Quick)
		{
			// Rectangles over, beside, and partly inside overlapping decals must contain the decorated surface.
			auto rng = std::mt19937_64(0xDECu);
			auto const decals = BoundTestDecals();
			auto const surface = MakeSurface().WithDecals(decals);
			auto const rectangles = std::array{
				std::pair{v2d{8.0, -10.0}, v2d{16.0, -4.0}},
				std::pair{v2d{0.0, -20.0}, v2d{32.0, 8.0}},
				std::pair{v2d{20.0, 0.0}, v2d{24.0, 4.0}},
				std::pair{v2d{-152.0, 84.0}, v2d{-128.0, 108.0}},
				std::pair{v2d{-152.0, 105.5}, v2d{-149.0, 107.0}},
			};
			auto tightness = Tightness{};
			for (auto const& [min_xy, max_xy] : rectangles)
				tightness.Check(surface, BoundSurface(surface, min_xy, max_xy), BoundTestPoints(min_xy, max_xy, rng));

			log_stream() << tightness.Report("Decorated");

			// A decal pulls the bound towards its height wherever it reaches.
			auto const over = BoundSurface(surface, v2d{11.0, -8.0}, v2d{13.0, -6.0});
			PR_EXPECT(over.m_height_max >= 80.0);
		}

		PRUnitTestMethod(GridQueriesContainSampledSurface, Quick)
		{
			// Grid queries for random rectangles, including single points on cell edges, must contain the decorated surface.
			auto rng = std::mt19937_64(0x6121u);
			auto const surface = MakeSurface().WithDecals(BoundTestDecals());
			auto const origin = v2d{-300.0, -200.0};
			auto const bounds = SurfaceBounds(surface, origin, 8.0, 37);
			PR_EXPECT(bounds.CellsPerSide() == 37);
			PR_EXPECT(bounds.Cells().size() == 37u * 37u);

			auto position = std::uniform_real_distribution<double>(0.0, 8.0 * 37);
			auto tightness = Tightness{};
			for (int i = 0; i != 60; ++i)
			{
				// A random rectangle wholly inside the grid.
				auto a = origin + v2d{position(rng), position(rng)};
				auto b = origin + v2d{position(rng), position(rng)};
				auto const min_xy = v2d{std::min(a.x, b.x), std::min(a.y, b.y)};
				auto const max_xy = v2d{std::max(a.x, b.x), std::max(a.y, b.y)};
				tightness.Check(surface, bounds.Query(min_xy, max_xy), BoundTestPoints(min_xy, max_xy, rng));
			}
			for (int i = 0; i != 37; ++i)
			{
				// Single points on cell edges and on the grid boundary.
				auto const point = origin + v2d{8.0 * i, 8.0 * (36 - i)};
				auto const points = std::array{point};
				tightness.Check(surface, bounds.Query(point, point), points);
			}
			log_stream() << tightness.Report("Grid queries");

			// Rectangles that leave the grid prove nothing.
			PR_EXPECT(!bounds.Query(origin - v2d{1.0, 0.0}, origin + v2d{4.0, 4.0}).Bounded());
			PR_EXPECT(!bounds.Query(origin + v2d{290.0, 290.0}, origin + v2d{300.0, 300.0}).Bounded());
		}

		PRUnitTestMethod(RedecorateMatchesFreshBuild, Quick)
		{
			// Redecorating reuses the undecorated cells and gives exactly the bounds of a fresh build.
			auto const undecorated = MakeSurface();
			auto const decorated = undecorated.WithDecals(BoundTestDecals());
			auto const plain = SurfaceBounds(undecorated, v2d{-256.0, -256.0}, 16.0, 32);
			auto const fresh = SurfaceBounds(decorated, v2d{-256.0, -256.0}, 16.0, 32);
			auto const reused = plain.Redecorate(decorated);
			auto const same = std::ranges::equal(fresh.Cells(), reused.Cells(), [](SurfaceBound const& a, SurfaceBound const& b)
			{
				return a.m_height_min == b.m_height_min && a.m_height_max == b.m_height_max && a.m_slope_max == b.m_slope_max;
			});
			PR_EXPECT(same);

			// Decals widen only the cells they reach.
			auto const changed = std::ranges::count_if(std::views::iota(size_t{0}, plain.Cells().size()), [&](size_t i)
			{
				return plain.Cells()[i].m_height_max != reused.Cells()[i].m_height_max || plain.Cells()[i].m_slope_max != reused.Cells()[i].m_slope_max;
			});
			PR_EXPECT(changed > 0 && changed < 32 * 32);

			// A surface with a different recipe cannot reuse the grid.
			auto const other = BaselineSurface(BaselineSurfaceConfig{.m_seed = 7u, .m_material_id = Material::DefaultID});
			PR_THROWS(plain.Redecorate(other), std::invalid_argument);
		}

		PRUnitTestMethod(RejectsInvalidArguments, Quick)
		{
			// Grids need a finite origin, a finite positive cell size and a supported cell count. Rectangles must be finite and ordered.
			auto const surface = MakeSurface();
			auto const nan = std::numeric_limits<double>::quiet_NaN();
			PR_THROWS(SurfaceBounds(surface, v2d{0, 0}, 0.0, 8), std::invalid_argument);
			PR_THROWS(SurfaceBounds(surface, v2d{nan, 0}, 1.0, 8), std::invalid_argument);
			PR_THROWS(SurfaceBounds(surface, v2d{0, 0}, 1.0, 0), std::invalid_argument);
			PR_THROWS(SurfaceBounds(surface, v2d{0, 0}, 1.0, SurfaceBounds::MaxCellsPerSide + 1), std::invalid_argument);
			PR_THROWS(BoundSurface(surface, v2d{1, 0}, v2d{0, 1}), std::invalid_argument);
			PR_THROWS(BoundSurface(surface, v2d{0, nan}, v2d{1, 1}), std::invalid_argument);

			auto const bounds = SurfaceBounds(surface, v2d{0, 0}, 1.0, 1);
			PR_THROWS(bounds.Query(v2d{0.5, 0.5}, v2d{0.25, 0.75}), std::invalid_argument);

			// Rectangles outside the supported range prove nothing.
			auto const limit = surface.Recipe().m_supported_coordinate_abs_m;
			PR_EXPECT(!BoundSurface(surface, v2d{limit - 1.0, 0.0}, v2d{limit + 1.0, 1.0}).Bounded());
		}

		PRUnitTestMethod(GridBuildCostAndFit, Extended)
		{
			// Report the build time and mean fit of a grid that covers an 8 km square, at two cell sizes.
			auto rng = std::mt19937_64(0xC057u);
			auto const surface = BaselineSurface(BaselineSurfaceConfig{.m_material_id = Material::DefaultID});
			for (auto const cells_per_side : {500, 1000})
			{
				// Build one grid and test its cells against samples.
				auto const cell_size = 8000.0 / cells_per_side;
				auto const start = std::chrono::steady_clock::now();
				auto const bounds = SurfaceBounds(surface, v2d{-4000.0, -4000.0}, cell_size, cells_per_side);
				auto const seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();

				auto cell = std::uniform_int_distribution<int>(0, cells_per_side - 1);
				auto tightness = Tightness{};
				for (int i = 0; i != 200; ++i)
				{
					// One random cell.
					auto const x = cell(rng);
					auto const y = cell(rng);
					auto const min_xy = v2d{-4000.0 + x * cell_size, -4000.0 + y * cell_size};
					auto const max_xy = v2d{-4000.0 + (x + 1) * cell_size, -4000.0 + (y + 1) * cell_size};
					tightness.Check(surface, bounds.Cells()[static_cast<size_t>(y) * cells_per_side + x], BoundTestPoints(min_xy, max_xy, rng));
				}
				log_stream() << std::format("Grid {}x{} of {} m cells built in {:.3f} s\n", cells_per_side, cells_per_side, cell_size, seconds);
				log_stream() << tightness.Report("  Cells");
			}
		}
	};
}
#endif
