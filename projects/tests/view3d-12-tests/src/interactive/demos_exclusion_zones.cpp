//*********************************************
// View3d-12 Tests
//  Copyright (C) Rylogic Ltd 2026
//*********************************************
// Demo of terrain and water exclusion zones: volumes that remove the ocean surface and the baseline terrain surface inside them.
#include <array>
#include <cmath>
#include <cstdint>
#include <format>
#include <iterator>
#include <stdexcept>
#include <string>
#include <vector>
#include "pr/math/math.h"
#include "pr/gui/wingui.h"
#include "pr/view3d-12/view3d-dll.h"
#include "pr/view3d-12/utility/conversion.h"
#include "pr/physics/terrain/water/water_field_types.hlsli"
#include "pr/geometry/exclusion_volumes.h"
#include "pr/physics/terrain/exclusion_masks.hlsli"
#include "pr/physics/terrain/landscape/baseline_surface.h"
#include "demo.h"
#include "controls_panel.h"

namespace view3d_test
{
	namespace
	{
		namespace api = pr::view3d;
		namespace geometry = pr::geometry;
		namespace terrain = pr::physics::terrain;
		using terrain::v2d;
		using terrain::v3d;

		// Exclusion zones on an ocean and on a patch of baseline terrain. A static sphere and a box "boat" sailing in a circle remove the water
		// inside them; the boat's set is rebuilt and uploaded every frame as the ocean's dynamic exclusions. A tilted capsule cuts a trench through
		// the terrain: the terrain mesh is built on the CPU from BaselineSurface::Sample, and triangles whose surface point is excluded are dropped.
		// Every zone is drawn as a wireframe.
		struct ExclusionZonesDemo :IDemo
		{
			// The terrain patch is this many metres across, sampled every metre.
			static constexpr int PatchSize = 80;

			// The terrain patch is drawn centred here, beside the boat's circle.
			static constexpr double PatchDisplayX = 0.0;
			static constexpr double PatchDisplayY = 75.0;

			// The boat sails a circle of this radius (m) about the world origin, at this angular speed (rad/s).
			static constexpr double BoatCircle = 30.0;
			static constexpr double BoatSpeed = 0.25;

			DemoContext m_ctx;
			demo::SceneObjects m_scene;
			api::Ocean m_ocean;
			api::Object m_ocean_object;
			api::Object m_boat;
			api::Object m_boat_zone;

			// The boat's dynamic set and blob are kept so rebuilding them every frame reuses their storage.
			geometry::ExclusionSet m_boat_set;
			std::vector<std::byte> m_boat_blob;
			double m_wave_time;
			double m_boat_angle;
			float m_time_scale;

			explicit ExclusionZonesDemo(DemoContext const& ctx)
				: m_ctx(ctx)
				, m_scene(ctx.m_window)
				, m_ocean()
				, m_ocean_object()
				, m_boat()
				, m_boat_zone()
				, m_boat_set()
				, m_boat_blob()
				, m_wave_time(100.0)
				, m_boat_angle(0.0)
				, m_time_scale(1.0f)
			{
				// Look over the boat's circle towards the terrain patch.
				View3D_CameraPositionSet(ctx.m_window, { -70, -60, 45, 1 }, { 0, 20, 0, 1 }, { 0, 0, 1, 0 });
				CreateOcean();
				CreateStaticWaterZone();
				CreateBoat();
				CreateTerrain();

				// Demo controls.
				auto& ui = ctx.m_controls;
				ui.AddLabel(L"Exclusion zones remove the surface inside them. The wireframe sphere is a static water exclusion (View3D_OceanExclusionsSet); "
					L"the boat's wireframe box is a dynamic water exclusion rebuilt every frame (View3D_OceanDynamicExclusionsSet). The terrain patch is a "
					L"BaselineSurface whose tilted capsule exclusion cuts a trench through it (BaselineSurface::WithExclusions, SurfaceExcluded).");
				ui.AddSlider(L"Time scale (0 = pause)", 0, 2, m_time_scale, [this](float v)
				{
					m_time_scale = v;
				}, 200);
			}
			~ExclusionZonesDemo()
			{
				// The scene deletes the objects afterwards.
				View3D_OceanDestroy(m_ocean);
			}

			// Create a deep ocean with a moderate wind sea of a few wave trains travelling roughly along +x.
			void CreateOcean()
			{
				// Gerstner trains spread about the wind direction, longest first.
				using namespace pr::physics::terrain::water::shared;
				struct Train { float angle, wavelength, phase; };
				constexpr Train trains[] = { {0.0f, 30.0f, 0.0f}, {0.4f, 17.0f, 1.3f}, {-0.45f, 11.0f, 2.9f}, {0.2f, 7.0f, 4.1f} };
				constexpr auto exponent = 2.0f;
				constexpr auto wind = 12.0f;
				auto elements = std::vector<WaterFieldElement>{};
				auto alignment = 0.0f;
				for (auto const& train : trains)
				{
					// The amplitude and sharpness are bounds; the table scales them with the wind.
					auto e = WaterFieldElement{};
					e.info = { WaterFieldElementGerstnerWave, 1, 0, 0 };
					e.position = { std::cos(train.angle), std::sin(train.angle), train.phase, 0.0f };
					e.wave = { 0.6f, train.wavelength, std::sqrt(9.81f * train.wavelength / 6.2831853f), 0.0f };
					e.timing = { 0.5f, 0.0f, 0.0f, 0.0f };
					elements.push_back(e);
					alignment += std::pow(std::cos(train.angle / 2.0f), 4.0f * exponent);
				}

				// The same wind blows over the whole sea.
				auto const table = std::array<float, 8>{ 0.0f, 0.0f, 0.0f, 0.0f, 1.0f, exponent, 0.6f, alignment };
				auto const winds = std::array<float, 8>{ wind, 0.0f, wind, 0.0f, wind, 0.0f, wind, 0.0f };
				auto const depths = std::array<float, 4>{ -200.0f, -200.0f, -200.0f, -200.0f };
				auto detail = std::vector<uint32_t>(api::OceanDetailMapSize * api::OceanDetailMapSize);
				if (!View3D_OceanDetailMapBake(detail.data(), static_cast<int>(detail.size())))
					throw std::runtime_error("Ocean detail map bake failed");

				auto options = api::OceanOptions
				{
					.m_wind_sea_grid = { .m_origin_x_m = -500, .m_origin_y_m = -500, .m_cell_m = 1000, .m_speed_step_mps = 2 * wind, .m_width = 2, .m_height = 2, .m_band_count = 1, .m_speed_count = 2, .m_level_count = 1 },
					.m_wind_sea = { .m_elements = elements.data(), .m_table = table.data(), .m_winds = winds.data(), .m_element_count = static_cast<int32_t>(elements.size()) },
					.m_bathymetry_heights = depths.data(),
					.m_bathymetry_origin_x_m = -500,
					.m_bathymetry_origin_y_m = -500,
					.m_bathymetry_cell_m = 1000,
					.m_bathymetry_width = 2,
					.m_bathymetry_height = 2,
					.m_vertices_per_side = 513,
					.m_radius_m = 450,
					.m_half_height_m = 20,
					.m_detail_map = detail.data(),
				};
				m_ocean = View3D_OceanCreate(options, "DemoExclusionOcean", &m_ocean_object);
				if (m_ocean == nullptr)
					throw std::runtime_error("Ocean creation failed");

				m_scene.Add(m_ocean_object);
			}

			// Remove the water inside a static sphere, and draw the sphere as a wireframe.
			void CreateStaticWaterZone()
			{
				// The ocean's blobs are relative to the world origin.
				auto const centre = v3d{ -35, -25, 0 };
				auto const radius = 10.0;
				auto const volumes = std::array{ geometry::ExclusionVolume{ .m_shape = geometry::EExclusionShape::Sphere, .m_mask = terrain::shared::ExclusionMaskWater, .m_position = centre, .m_radius = radius } };
				auto const blob = geometry::ExclusionSet{ volumes }.Local(v2d{ 0, 0 });
				if (!View3D_OceanExclusionsSet(m_ocean, m_ocean_object, blob.data(), static_cast<uint32_t>(blob.size())))
					throw std::runtime_error("Ocean exclusions set failed");

				m_scene.Add(std::format("*Sphere water_zone FF00FFFF {{ *Data {{{}}} *Wireframe *o2w {{*pos {{{} {} {}}}}} }}", radius, centre.x, centre.y, centre.z).c_str());
			}

			// Create the boat and its water exclusion box. Both are placed every frame by MoveBoat.
			void CreateBoat()
			{
				// The boat's hull sits in the hole that its zone cuts in the water.
				m_boat = m_scene.Add("*Box boat FF805030 { *Data {10 4 2} }");
				m_boat_zone = m_scene.Add("*Box boat_zone FFFFFF00 { *Data {12 5 6} *Wireframe }");
				MoveBoat();
			}

			// Place the boat on its circle, heading along the circle, and upload its exclusion as the ocean's dynamic set.
			void MoveBoat()
			{
				// The boat's zone is a box slightly larger than its hull, so no water shows inside the hull.
				auto const pos = v3d{ BoatCircle * std::cos(m_boat_angle), BoatCircle * std::sin(m_boat_angle), 0.0 };
				auto const heading = m_boat_angle + 1.5707963267948966;
				auto const rotation = pr::math::Quat<double>(v3d{ 0, 0, 1 }, heading);
				auto const volumes = std::array{ geometry::ExclusionVolume{ .m_shape = geometry::EExclusionShape::Box, .m_mask = terrain::shared::ExclusionMaskWater, .m_position = pos, .m_rotation = rotation, .m_half_extents = v3d{ 6, 2.5, 3 } } };
				m_boat_set.Assign(volumes);
				m_boat_set.Local(v2d{ 0, 0 }, m_boat_blob);
				if (!View3D_OceanDynamicExclusionsSet(m_ocean, m_ocean_object, m_boat_blob.data(), static_cast<uint32_t>(m_boat_blob.size())))
					throw std::runtime_error("Ocean dynamic exclusions set failed");

				// Draw the hull and the zone at the boat's pose.
				auto const o2w = pr::m4x4::Transform(pr::v4{ 0, 0, 1, 0 }, static_cast<float>(heading), pr::v4{ static_cast<float>(pos.x), static_cast<float>(pos.y), 0.5f, 1 });
				View3D_ObjectO2WSet(m_boat, pr::To<api::Mat4x4>(o2w), nullptr);
				View3D_ObjectO2WSet(m_boat_zone, pr::To<api::Mat4x4>(pr::m4x4::Transform(pr::v4{ 0, 0, 1, 0 }, static_cast<float>(heading), pr::v4{ static_cast<float>(pos.x), static_cast<float>(pos.y), 0, 1 })), nullptr);
			}

			// Build a patch of baseline terrain with a capsule exclusion, and draw it and the capsule. The patch is moved from its surface position
			// to the display position, and lowered so its mean height is just above sea level, so part of it is a beach under the ocean.
			void CreateTerrain()
			{
				// Sample the undecorated surface over the patch to find its height range, centred on the surface origin.
				auto const half = PatchSize / 2;
				auto surface = terrain::landscape::BaselineSurface{};
				auto heights = std::vector<double>{};
				heights.reserve(static_cast<size_t>((PatchSize + 1) * (PatchSize + 1)));
				auto mean = 0.0;
				for (int j = 0; j != PatchSize + 1; ++j)
				{
					// One row of samples.
					for (int i = 0; i != PatchSize + 1; ++i)
					{
						// Heights are in surface metres.
						auto const h = surface.Sample(v2d{ double(i - half), double(j - half) }).m_height;
						heights.push_back(h);
						mean += h;
					}
				}
				mean /= static_cast<double>(heights.size());

				// A tilted capsule through the middle of the patch, lying mostly along x, removes a trench of the surface.
				auto const centre_height = surface.Sample(v2d{ 0, 0 }).m_height;
				auto const capsule_rotation = pr::math::Quat<double>(v3d{ 0, 1, 0 }, 1.3);
				auto const capsule_radius = 5.0;
				auto const capsule_half_length = 14.0;
				auto const volumes = std::array{ geometry::ExclusionVolume{ .m_shape = geometry::EExclusionShape::Capsule, .m_mask = terrain::shared::ExclusionMaskTerrain, .m_position = v3d{ 0, 0, centre_height }, .m_rotation = capsule_rotation, .m_radius = capsule_radius, .m_half_length = capsule_half_length } };
				surface = surface.WithExclusions(volumes);

				// Generate the mesh, dropping each triangle whose centroid's surface point is excluded.
				auto const dx = PatchDisplayX;
				auto const dy = PatchDisplayY;
				auto const dz = 1.0 - mean;
				auto script = std::string{ "*Mesh terrain FF6E9A50 { *Verts {" };
				for (int j = 0; j != PatchSize + 1; ++j)
				{
					// Vertex positions in display space.
					for (int i = 0; i != PatchSize + 1; ++i)
						std::format_to(std::back_inserter(script), " {} {} {}", i - half + dx, j - half + dy, heights[static_cast<size_t>(j * (PatchSize + 1) + i)] + dz);
				}
				script += "} *Faces32 {";
				auto removed = 0;
				for (int j = 0; j != PatchSize; ++j)
				{
					// Two triangles per grid cell.
					for (int i = 0; i != PatchSize; ++i)
					{
						// Each triangle is kept unless the surface at its centroid is excluded.
						auto const v00 = j * (PatchSize + 1) + i;
						auto const v10 = v00 + 1;
						auto const v01 = v00 + PatchSize + 1;
						auto const v11 = v01 + 1;
						auto const x = double(i - half);
						auto const y = double(j - half);
						if (!surface.SurfaceExcluded(v2d{ x + 2.0 / 3.0, y + 1.0 / 3.0 }))
							std::format_to(std::back_inserter(script), " {} {} {}", v00, v10, v11);
						else
							++removed;

						if (!surface.SurfaceExcluded(v2d{ x + 1.0 / 3.0, y + 2.0 / 3.0 }))
							std::format_to(std::back_inserter(script), " {} {} {}", v00, v11, v01);
						else
							++removed;
					}
				}
				script += "} *GenerateNormals {40} }";
				if (removed == 0)
					throw std::runtime_error("The terrain exclusion removed no triangles");

				m_scene.Add(script.c_str());

				// Draw the capsule as a wireframe cylinder with a sphere at each end, at its display position.
				auto const capsule_o2w = pr::m4x4::Transform(pr::v4{ 0, 1, 0, 0 }, 1.3f, pr::v4{ float(dx), float(dy), float(centre_height + dz), 1 });
				auto const cylinder = m_scene.Add(std::format("*Cylinder terrain_zone FFFF00FF {{ *Data {{{} {}}} *Wireframe }}", 2 * capsule_half_length, capsule_radius).c_str());
				View3D_ObjectO2WSet(cylinder, pr::To<api::Mat4x4>(capsule_o2w), nullptr);
				for (auto end : { -1.0f, +1.0f })
				{
					// The end spheres sit at the ends of the capsule's local Z segment.
					auto const cap = m_scene.Add(std::format("*Sphere terrain_zone_end FFFF00FF {{ *Data {{{}}} *Wireframe }}", capsule_radius).c_str());
					View3D_ObjectO2WSet(cap, pr::To<api::Mat4x4>(capsule_o2w * pr::m4x4::Translation(0, 0, end * float(capsule_half_length))), nullptr);
				}
			}

			// Advance the waves and sail the boat.
			void Step(double dt) override
			{
				// Long frames are clamped so a stall does not jump the boat.
				auto const step = std::min(dt, 0.1) * m_time_scale;
				m_wave_time += step;
				m_boat_angle += step * BoatSpeed;
				auto const c2w = View3D_CameraToWorldGet(m_ctx.m_window);
				auto frame = api::OceanFrame
				{
					.m_camera_x_m = c2w.w.x, .m_camera_y_m = c2w.w.y, .m_camera_z_m = c2w.w.z, .m_wave_time_s = m_wave_time, .m_level_m = 0, .m_wave_radius_m = 300,
					.m_min_spacing_m = 0.1, .m_warp_power = 2, .m_breaking_ratio = 0.8, .m_shore_sharpness = 0,
					.m_rain_intensity = 0, .m_rain_ring_radius_m = 0, .m_rain_ring_wavelength_m = 0, .m_rain_ring_slope = 0, .m_sun_highlight_strength = 1, .m_sun_highlight_roughness = 1, .m_sun_highlight_min_roughness = 0.0005, .m_sun_highlight_disc_radius = 0.01, .m_colour_argb = 0xE0103848, .m_depth_effects = 1,
				};
				View3D_OceanUpdate(m_ocean, m_ocean_object, frame);
				MoveBoat();
			}
		};
	}

	// Demo factory
	std::unique_ptr<IDemo> CreateExclusionZonesDemo(DemoContext const& ctx)
	{
		return std::make_unique<ExclusionZonesDemo>(ctx);
	}
}
