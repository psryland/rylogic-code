//*********************************************
// Game Systems Rain Tests
//  Copyright (C) Rylogic Ltd 2026
//*********************************************
// Tests of the camera-centred rain through its View3D ABI: density follows the intensity, the field fills space everywhere, and invalid settings are rejected.
#include "../view3d-12/forward.h"
#include "../view3d-12/render_test_support.h"

namespace render_tests
{
	// Rain drawn around a perspective camera: none at zero intensity, more as the intensity rises, and the same density wherever and however fast the camera moves.
	void RainRenderTests()
	{
		// A perspective camera looking north (+Y) with Z up. Bright opaque drops make every drawn streak easy to count against the empty background.
		Fixture fixture(1);
		View3D_CameraOrthographicSet(fixture.m_window, FALSE);
		View3D_CameraFovSet(fixture.m_window, api::Vec2{ 1.5707963268f, 1.5707963268f });
		auto place_camera = [&](float x, float y, float z)
		{
			// Keep the same orientation, so only the position changes
			View3D_CameraToWorldSet(fixture.m_window, api::Mat4x4{ {1, 0, 0, 0}, {0, 0, 1, 0}, {0, -1, 0, 0}, {x, y, z, 1} });
		};
		place_camera(0, 0, 2);
		auto baseline = fixture.Image();

		auto settings = api::RainSettings{};
		settings.m_colour = api::Vec4{ 1, 1, 1, 1 };
		settings.m_opacity = 1.0f;
		settings.m_time = 100.0;
		auto rain = View3D_ObjectCreateRain("Rain", settings, nullptr);
		Require(rain != nullptr, "Rain creation failed");
		fixture.m_objects.push_back(rain);
		View3D_WindowAddObject(fixture.m_window, rain);
		fixture.CheckErrors();

		// Count the pixels clearly brighter than the same pixel of the empty scene.
		auto wet_pixels = [&]
		{
			// Compare the red channel, which the white drops raise
			auto image = fixture.Image();
			auto count = 0;
			for (size_t i = 0; i < image.size(); i += 4)
			{
				if (Linear(image[i]) > Linear(baseline[i]) + 0.05f)
					++count;
			}
			return count;
		};
		auto update = [&]
		{
			// Every update must be accepted
			Require(View3D_ObjectUpdateRain(rain, settings) == TRUE, "Rain update failed");
		};

		// Zero intensity draws nothing.
		update();
		Require(wet_pixels() == 0, "Rain at zero intensity drew drops");

		// Light rain draws some drops, and a downpour draws many more.
		settings.m_intensity = 0.2f;
		update();
		auto light = wet_pixels();
		settings.m_intensity = 1.0f;
		update();
		auto heavy = wet_pixels();
		Require(light > 0, "Light rain drew no drops");
		Require(heavy > 2 * light, std::format("A downpour drew {} pixels, light rain {}", heavy, light).c_str());

		// The rain fills all of space: far from the origin, the camera sees about the same density.
		place_camera(12345.6f, -9876.5f, 300.0f);
		auto distant = wet_pixels();
		Require(distant > heavy / 2 && distant < heavy * 2, std::format("Far from the origin the downpour drew {} pixels, at the origin {}", distant, heavy).c_str());

		// A fast camera sees streaks of the same rain rather than an empty volume.
		settings.m_camera_velocity = api::Vec4{ 0, 150, 0, 0 };
		update();
		auto fast = wet_pixels();
		Require(fast > heavy / 2, std::format("A fast camera saw {} pixels of a downpour that drew {}", fast, heavy).c_str());

		// Time moves the drops: the image changes, but the density does not.
		settings.m_camera_velocity = api::Vec4{};
		settings.m_time += 0.25;
		update();
		auto later = wet_pixels();
		Require(later > distant / 2 && later < distant * 2, std::format("The downpour drew {} pixels after falling, {} before", later, distant).c_str());

		// A clip plane above the camera hides every drop below it, and a zero plane hides none.
		settings.m_clip_plane = api::Vec4{ 0, 0, 1, -1000.0f };
		update();
		Require(wet_pixels() == 0, "Rain below the clip plane was drawn");
		settings.m_clip_plane = api::Vec4{};
		update();
		Require(wet_pixels() == later, "Clearing the clip plane did not restore the rain");
		fixture.CheckErrors();

		// Invalid settings and non-rain objects are rejected with an error, leaving the rain unchanged.
		auto quad = fixture.Quad(50, 0xFFFFFFFF);
		auto expect_rejected = [&](BOOL result, char const* message)
		{
			// Each rejected call must return FALSE and report why.
			Require(result == FALSE && !fixture.m_errors.empty(), message);
			fixture.m_errors.clear();
		};
		auto bad = settings;
		bad.m_intensity = 1.5f;
		expect_rejected(View3D_ObjectUpdateRain(rain, bad), "Rain with an intensity above 1 was accepted");
		bad = settings;
		bad.m_fall_velocity = api::Vec4{};
		expect_rejected(View3D_ObjectUpdateRain(rain, bad), "Rain without a fall velocity was accepted");
		bad = settings;
		bad.m_time = std::numeric_limits<double>::quiet_NaN();
		expect_rejected(View3D_ObjectUpdateRain(rain, bad), "Rain at a non-finite time was accepted");
		bad = settings;
		bad.m_clip_plane = api::Vec4{ 0, 0, 1, std::numeric_limits<float>::infinity() };
		expect_rejected(View3D_ObjectUpdateRain(rain, bad), "Rain with a non-finite clip plane was accepted");
		bad = settings;
		bad.m_sway = -0.1f;
		expect_rejected(View3D_ObjectUpdateRain(rain, bad), "Rain with a negative sway was accepted");
		bad = settings;
		bad.m_sway_period = 0.0f;
		expect_rejected(View3D_ObjectUpdateRain(rain, bad), "Rain with no sway period was accepted");		bad = settings;
		bad.m_streak_time = 0.0f;
		expect_rejected(View3D_ObjectCreateRain("BadRain", bad, nullptr) == nullptr ? FALSE : TRUE, "Rain with no streak time was created");
		expect_rejected(View3D_ObjectUpdateRain(quad, settings), "A rain update of a non-rain object was accepted");
		Require(wet_pixels() == later, "A rejected update changed the rain");
		fixture.CheckDebugLayer();
	}

	// Render one known drop with the production rain material, so shape, light conservation and tile seams can be measured without overlapping drops.
	void RainSnowRenderTests()
	{
		// A perspective camera and a wide, slowly falling flake expose the dot and short-streak paths.
		using namespace pr::rdr12;
		Fixture fixture(1);
		View3D_CameraOrthographicSet(fixture.m_window, FALSE);
		View3D_CameraFovSet(fixture.m_window, api::Vec2{ 1.5707963268f, 1.5707963268f });
		auto settings = api::RainSettings{};
		settings.m_colour = api::Vec4{ 1, 1, 1, 1 };
		settings.m_opacity = 0.25f;
		settings.m_intensity = 1.0f;
		settings.m_fall_velocity = api::Vec4{ 0, 0, -2, 0 };
		settings.m_drop_width = 0.5f;
		settings.m_streak_time = 0.5f;
		auto rain = View3D_ObjectCreateRain("SnowProbe", settings, nullptr);
		Require(rain != nullptr, "Snow probe creation failed");
		fixture.m_objects.push_back(rain);
		auto material = rain->m_model->m_nuggets->m_material;
		auto place_drop = [&](pr::v4 tile_pos)
		{
			// Replace geometry only after the prior frame has completed, retaining the rain owner's material and shader state.
			View3D_WindowRemoveObject(fixture.m_window, rain);
			auto buf = ModelGenerator::Buffers<Vert>{};
			buf.Reset(4, 0, 0, sizeof(uint16_t));
			static float const corners[4][2] = { {0, -1}, {0, +1}, {1, -1}, {1, +1} };
			for (int c = 0; c != 4; ++c)
			{
				// All corners share one fully visible drop in the smallest layer's first speed class.
				auto& vert = buf.m_vcont[c];
				vert.m_vert = tile_pos;
				vert.m_diff = pr::Colour(0, corners[c][0], corners[c][1], 0);
				vert.m_norm = pr::v4::Zero();
				vert.m_tex0 = pr::v2::Zero();
				vert.m_idx0 = pr::iv2::Zero();
			}
			for (auto index : std::array<uint16_t, 6>{0, 1, 2, 2, 1, 3})
			{
				// Match the production rain quad's two-triangle winding.
				buf.m_icont.push_back(index);
			}
			auto nugget = NuggetDesc(ETopo::TriList, EGeom::Vert | EGeom::Colr).flags(ENuggetFlag::ShadowCastExclude | ENuggetFlag::GeometryHasAlpha | ENuggetFlag::AlphaWeighted);
			nugget.m_material = material;
			buf.m_ncont.push_back(nugget);
			buf.m_bbox = pr::BBox(pr::v4::Origin(), pr::v4(4, 4, 4, 0));
			auto factory = ResourceFactory(*fixture.m_window->m_rdr);
			auto cache = ModelGenerator::Cache{buf};
			rain->m_model = ModelGenerator::Create<Vert>(factory, cache);
			factory.FlushToGpu(EGpuFlush::Block);
			View3D_WindowAddObject(fixture.m_window, rain);
		};
		auto image = [&]
		{
			// Exercise the public settings boundary and read the completed production shader output.
			Require(View3D_ObjectUpdateRain(rain, settings) == TRUE, "Snow probe update failed");
			return fixture.Image();
		};
		auto energy = [](std::vector<unsigned char> const& pixels)
		{
			// Integrated linear red measures the light of one white flake on the black fixture background.
			auto total = 0.0f;
			for (size_t i = 0; i != pixels.size(); i += 4)
			{
				// Include faint capsule edges rather than counting only pixels above a brightness threshold.
				total += Linear(pixels[i]);
			}
			return total;
		};

		// Motion directly toward or away from the camera changes clip W but must leave a zero-projected-length flake round.
		place_drop(pr::v4(0.5f, 0.5f, 0.25f, 1));
		for (auto speed : {-1.6f, -4.0f})
		{
			// Compare mirrored pixel centres around the projected drop centre with different head and tail depths.
			settings.m_camera_velocity = api::Vec4{ 0, 0, speed, 0 };
			auto pixels = image();
			Require(energy(pixels) > 1.0f, "A wide zero-length flake drew no light");
			for (int offset = 0; offset != 6; ++offset)
			{
				// Both axes must remain symmetric; perspective interpolation used to shift the capsule along its fallback direction.
				auto upper = Linear(pixels[4 * ((63 - offset) * ImageSize + 64)]);
				auto lower = Linear(pixels[4 * ((64 + offset) * ImageSize + 64)]);
				auto left = Linear(pixels[4 * (64 * ImageSize + 63 - offset)]);
				auto right = Linear(pixels[4 * (64 * ImageSize + 64 + offset)]);
				Require(std::abs(upper - lower) < 0.01f && std::abs(left - right) < 0.01f, std::format("Flake symmetry at speed {}, offset {}: upper {}, lower {}, left {}, right {}", speed, offset, upper, lower, left, right).c_str());
			}
		}

		// A wide, short streak should keep its integrated light when sideways camera motion stretches its body beyond one half width.
		settings.m_fall_velocity = api::Vec4{ 0.1f, 0, 0, 0 };
		settings.m_camera_velocity = api::Vec4{};
		auto still_energy = energy(image());
		settings.m_camera_velocity = api::Vec4{ -2, 0, 0, 0 };
		auto moving_energy = energy(image());
		Require(still_energy > 1.0f, "A stationary-camera snowflake drew no light");
		Require(moving_energy > 0.9f * still_energy && moving_energy < 1.15f * still_energy, std::format("Snow light changed from {} to {} with camera motion", still_energy, moving_energy).c_str());

		// Cross the unswayed tile seam at several sway phases. Wrapping after displacement keeps both nearby camera positions continuous.
		place_drop(pr::v4(0.5f, 0.5f, 0, 1));
		settings.m_fall_velocity = api::Vec4{ 0.01f, 0, 0, 0 };
		settings.m_camera_velocity = api::Vec4{};
		settings.m_sway = 1.0f;
		settings.m_sway_period = 100.0f;
		settings.m_opacity = 1.0f;
		auto visible_phases = 0;
		for (int phase = 0; phase != 4; ++phase)
		{
			// A small camera displacement crosses the raw tile seam without materially moving the displaced flake on screen.
			settings.m_time = phase * 25.0;
			auto camera = api::Mat4x4{ {1, 0, 0, 0}, {0, 1, 0, 0}, {0, 0, 1, 0}, {0, 0, -0.001f, 1} };
			View3D_CameraToWorldSet(fixture.m_window, camera);
			auto before = energy(image());
			camera.w.z = 0.001f;
			View3D_CameraToWorldSet(fixture.m_window, camera);
			auto after = energy(image());
			visible_phases += before > 0.1f || after > 0.1f;
			Require(std::abs(before - after) < 0.05f * std::max(1.0f, std::max(before, after)), std::format("A swaying flake popped across the tile seam: {} to {}", before, after).c_str());
		}
		Require(visible_phases > 0, "The sway seam test never drew a flake");
		fixture.CheckDebugLayer();
	}
}

namespace pr::unittests::game_systems
{
	PRUnitTest(GameSystems_RainRender, Extended | Serial)
	{
		render_tests::RainRenderTests();
	}
	PRUnitTest(GameSystems_RainSnowRender, Extended | Serial)
	{
		// Check the production rain material with isolated wide flakes, camera motion and nonzero sway.
		render_tests::RainSnowRenderTests();
	}
}
