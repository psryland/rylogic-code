//*********************************************
// Physics Engine Water Tests
//  Copyright (C) Rylogic Ltd 2026
//*********************************************
// Engine-owned water forces. See engine_water.h.
#if PR_UNITTESTS
#include "pr/common/unittests.h"
#include "pr/physics/physics.h"
#include "pr/physics/terrain/water/wave_spectrum.h"
#include "pr/physics/terrain/water/wind_sea.h"
#include "pr/physics/shape/shape_builder.h"
#include "src/buoyancy/gpu_water.h"
#include "src/unittests/shared_engine.h"

namespace pr::physics::tests
{
	PRUnitTestClass(EngineWaterTests)
	{
		static constexpr float Gravity = 9.8f;
		static constexpr float Density = 1000.0f;
		static constexpr float FrameTime = 1.0f / 60.0f;

		// A still, flat water surface with the default force model.
		static WaterConfig FlatWater(double level)
		{
			// Only the surface differs from the defaults.
			return WaterConfig{
				.m_field = terrain::water::WaterField{ level },
				.m_density = Density,
				.m_gravity = Gravity,
			};
		}

		// Water that applies only pressure forces and, optionally, added mass. Drag and wave damping are off so analytic results hold.
		static WaterConfig PressureOnly(terrain::water::WaterField field, float added_mass_coefficient)
		{
			// Non-positive time-constants and zero coefficients disable their terms.
			return WaterConfig{
				.m_field = std::move(field),
				.m_density = Density,
				.m_gravity = Gravity,
				.m_linear_drag_time_constant_s = 0.0f,
				.m_angular_drag_time_constant_s = 0.0f,
				.m_quadratic_drag_coefficient = 0.0f,
				.m_tangential_drag_coefficient = 0.0f,
				.m_added_mass_coefficient = added_mass_coefficient,
				.m_radiation_damping = 0.0f,
				.m_wave_resistance = 0.0f,
			};
		}

		// Make the water hull of a free-standing body.
		static GpuWater::Hull HullOf(RigidBody const& body)
		{
			// A free-standing awake body with a shape always has a hull.
			auto hull = GpuWater::Hull{};
			PR_EXPECT(GpuWater::MakeHull(body, 0, hull));
			return hull;
		}

		// Step 'bodies' for 'frames' frames of 1/60 s with 'substeps' internal substeps, starting at frame 'first_frame', with each body under 'gravity_ws'.
		static void Run(Engine& engine, std::span<RigidBody*> bodies, int frames, int substeps, int first_frame = 0, v4 gravity_ws = v4{ 0, 0, -Gravity, 0 })
		{
			// Gravity persists on the bodies, so each frame only submits the step.
			for (auto* body : bodies)
				body->GravityWS(gravity_ws);

			for (int i = first_frame; i != first_frame + frames; ++i)
			{
				engine.BeginStep(Engine::StepInput{
					.m_bodies = bodies,
					.m_elapsed_seconds = FrameTime,
					.m_substep_count = substeps,
					.m_time_s = i * double(FrameTime),
				});
				engine.CompleteStep();
			}
		}
		static void Run(Engine& engine, RigidBody& body, int frames, int substeps, int first_frame = 0, v4 gravity_ws = v4{ 0, 0, -Gravity, 0 })
		{
			// Forward a single body as a one-element span.
			auto* bodies = &body;
			Run(engine, std::span<RigidBody*>{ &bodies, 1 }, frames, substeps, first_frame, gravity_ws);
		}

		// Remove the water from the shared engine without leaving its wake request pending for the next test.
		static void ClearWater(Engine& engine)
		{
			// Removing water wakes the bodies of the next nonempty step. Consume that wake with a throwaway body so a later test's
			// deliberately sleeping bodies are not woken by this test's environment change.
			engine.Water(std::nullopt);
			auto sphere = collision::ShapeSphere(0.5f);
			auto body = RigidBody{};
			body.Shape(collision::shape_cast(&sphere), 1.0f);
			Run(engine, body, 1, 1);
		}

		// Prepare the shared engine for a test that needs bodies to stay awake.
		static Engine& AwakeEngine()
		{
			// Sleeping would freeze bodies whose motion the test measures.
			auto& engine = SharedEngine();
			ResetEngineForNextTest(engine);
			auto config = engine.Config();
			config.sleeping_enabled = false;
			engine.Config(config);
			return engine;
		}

		// Return the depth below the centre of a floating sphere's displaced spherical cap, found by bisection.
		static float SphereDraft(float radius, float mass, float density)
		{
			// The cap of depth d holds pi*d^2*(3r - d)/3 of water, which must weigh as much as the sphere.
			auto const displaced = mass / density;
			auto lo = 0.0f;
			auto hi = 2.0f * radius;
			for (int i = 0; i != 60; ++i)
			{
				auto const d = 0.5f * (lo + hi);
				auto const cap = (constants<float>::tau / 2.0f) * d * d * (3.0f * radius - d) / 3.0f;
				(cap < displaced ? lo : hi) = d;
			}
			return 0.5f * (lo + hi);
		}

		PRUnitTestMethod(ConfigValidation, Quick)
		{
			// Densities and coefficients must be non-negative and finite, time-constants finite, and the spacing valid.
			auto config = FlatWater(0.0);
			config.Validate();

			auto bad = config;
			bad.m_density = -1.0f;
			PR_THROWS(bad.Validate(), std::invalid_argument);

			// The water's gravity must be finite and positive.
			for (auto gravity : { 0.0f, -Gravity, float(NAN), float(INFINITY) })
			{
				// Each bad gravity value is rejected.
				bad = config;
				bad.m_gravity = gravity;
				PR_THROWS(bad.Validate(), std::invalid_argument);
			}
			bad = config;
			bad.m_linear_drag_time_constant_s = NAN;
			PR_THROWS(bad.Validate(), std::invalid_argument);

			bad = config;
			bad.m_quadratic_drag_coefficient = NAN;
			PR_THROWS(bad.Validate(), std::invalid_argument);

			bad = config;
			bad.m_radiation_damping = -1.0f;
			PR_THROWS(bad.Validate(), std::invalid_argument);

			bad = config;
			bad.m_surface.m_min_spacing = 0.0f;
			PR_THROWS(bad.Validate(), std::exception);

			// Invalid configurations are rejected without changing the engine.
			auto& engine = SharedEngine();
			ResetEngineForNextTest(engine);
			bad = config;
			bad.m_added_mass_coefficient = -0.1f;
			PR_THROWS(engine.Water(bad), std::invalid_argument);
			PR_EXPECT(engine.Water() == nullptr);

			engine.Water(config);
			PR_EXPECT(engine.Water() != nullptr);
			ClearWater(engine);
			PR_EXPECT(engine.Water() == nullptr);
		}

		PRUnitTestMethod(DryCullIsConservative, Quick)
		{
			// A resting body well above the water is culled, one reaching the surface within the frame is not.
			auto sphere = collision::ShapeSphere(0.5f);
			auto body = RigidBody{};
			body.Shape(collision::shape_cast(&sphere), 1.0f);
			body.GravityWS(v4{ 0, 0, -Gravity, 0 });
			auto const still = terrain::water::WaterField{ 0.0 };

			body.O2W(m4x4::Translation(0, 0, 10));
			PR_EXPECT(!GpuWater::MayBeWet(HullOf(body), still, FrameTime));
			body.O2W(m4x4::Translation(0, 0, 0.51f));
			PR_EXPECT(GpuWater::MayBeWet(HullOf(body), still, FrameTime));
			body.O2W(m4x4::Translation(0, 0, 0.4f));
			PR_EXPECT(GpuWater::MayBeWet(HullOf(body), still, FrameTime));

			// A fast fall can reach the water within the frame.
			body.O2W(m4x4::Translation(0, 0, 2.0f));
			body.VelocityWS(v4::Zero(), v4{ 0, 0, -120.0f, 0 });
			PR_EXPECT(GpuWater::MayBeWet(HullOf(body), still, FrameTime));
		}

		PRUnitTestMethod(DryLandCullsBelowWaveCrests, Quick)
		{
			// Terrain at +5 on the east half and -50 on the west half, with waves that reach 0.9 m over deep water.
			auto const heights = std::array{ -50.0f, 5.0f, 5.0f, -50.0f, 5.0f, 5.0f };
			auto const bathymetry = std::make_shared<terrain::water::Bathymetry const>(terrain::v2d{ -100.0, -100.0 }, 100.0, 3, 2, heights);
			auto const wave = terrain::water::GerstnerWave(v2{ 1.0f, 0.0f }, 0.9f, 40.0f, 7.9f, 0.0f);
			auto field = terrain::water::WaterField{ 0.0, std::span{ &wave, 1 } };
			field.TerrainHeights(bathymetry);

			// A resting body 1.2 m above the still level is below the deep-water crest bound, but not over dry land.
			auto sphere = collision::ShapeSphere(0.5f);
			auto body = RigidBody{};
			body.Shape(collision::shape_cast(&sphere), 1.0f);
			body.GravityWS(v4{ 0, 0, -Gravity, 0 });
			body.O2W(m4x4::Translation(-100, 0, 1.2f));
			PR_EXPECT(GpuWater::MayBeWet(HullOf(body), field, FrameTime));
			body.O2W(m4x4::Translation(50, 0, 1.2f));
			PR_EXPECT(!GpuWater::MayBeWet(HullOf(body), field, FrameTime));
		}

		PRUnitTestMethod(WavesWakeSleepersInSurfaceBand, Quick)
		{
			// Sleeping bodies inside the band the waves can reach wake; ones well above or below it keep sleeping.
			auto sphere = collision::ShapeSphere(0.5f);
			auto in_band = RigidBody{};
			in_band.Shape(collision::shape_cast(&sphere), 1.0f);
			in_band.O2W(m4x4::Translation(0, 0, 0.3f));
			auto above = RigidBody{};
			above.Shape(collision::shape_cast(&sphere), 1.0f);
			above.O2W(m4x4::Translation(10, 0, 50.0f));
			auto below = RigidBody{};
			below.Shape(collision::shape_cast(&sphere), 1.0f);
			below.O2W(m4x4::Translation(-10, 0, -50.0f));

			// Start from still water and consume its environment-change wake.
			auto& engine = SharedEngine();
			ResetEngineForNextTest(engine);
			engine.Water(FlatWater(0.0));
			auto bodies = std::array<RigidBody*, 3>{ &in_band, &above, &below };
			auto step = [&]
			{
				// One frame without gravity so sleeping state is the only thing that changes.
				engine.BeginStep(Engine::StepInput{
					.m_bodies = std::span<RigidBody*>{ bodies },
					.m_elapsed_seconds = FrameTime,
					.m_substep_count = 1,
					.m_time_s = 0.0,
				});
				engine.CompleteStep();
			};
			step();

			// Replacing only the waves is not an environment change, so the bodies outside the band keep sleeping while the one in it wakes.
			in_band.Sleep();
			above.Sleep();
			below.Sleep();
			auto waves = FlatWater(0.0);
			auto const wave = terrain::water::GerstnerWave(v2{ 1.0f, 0.0f }, 0.5f, 20.0f, 5.6f, 0.0f);
			waves.m_field.Elements(std::span{ &wave, 1 });
			engine.Water(waves);
			step();
			ClearWater(engine);

			PR_EXPECT(!in_band.Sleeping());
			PR_EXPECT(above.Sleeping());
			PR_EXPECT(below.Sleeping());
		}

		PRUnitTestMethod(LevelChangeWakesOnlySweptSleepers, Quick)
		{
			// Raising calm water from 0 to 1 m passes over a sleeper between those heights; sleepers that stay dry or stay submerged keep sleeping.
			auto sphere = collision::ShapeSphere(0.5f);
			auto swept = RigidBody{};
			swept.Shape(collision::shape_cast(&sphere), 1.0f);
			swept.O2W(m4x4::Translation(0, 0, 0.5f));
			auto dry = RigidBody{};
			dry.Shape(collision::shape_cast(&sphere), 1.0f);
			dry.O2W(m4x4::Translation(10, 0, 5.0f));
			auto submerged = RigidBody{};
			submerged.Shape(collision::shape_cast(&sphere), 1.0f);
			submerged.O2W(m4x4::Translation(-10, 0, -5.0f));

			// Start from still water and consume its environment-change wake.
			auto& engine = SharedEngine();
			ResetEngineForNextTest(engine);
			engine.Water(FlatWater(-0.75));
			auto bodies = std::array<RigidBody*, 3>{ &swept, &dry, &submerged };
			auto step = [&]
			{
				// One frame without gravity so sleeping state is the only thing that changes.
				engine.BeginStep(Engine::StepInput{
					.m_bodies = std::span<RigidBody*>{ bodies },
					.m_elapsed_seconds = FrameTime,
					.m_substep_count = 1,
					.m_time_s = 0.0,
				});
				engine.CompleteStep();
			};
			step();

			// Two level changes between steps both count, so the sleeper passed over by the first wakes although the second ends below it.
			swept.Sleep();
			dry.Sleep();
			submerged.Sleep();
			engine.Water(FlatWater(1.5));
			engine.Water(FlatWater(-0.5));
			step();

			// The level has not moved since the last step, so a calm surface wakes nothing.
			auto const woke = !swept.Sleeping();
			swept.Sleep();
			step();
			auto const stayed = swept.Sleeping();
			ClearWater(engine);

			PR_EXPECT(woke);
			PR_EXPECT(stayed);
			PR_EXPECT(dry.Sleeping());
			PR_EXPECT(submerged.Sleeping());
		}

		PRUnitTestMethod(SpinningPocketWakesSleepersAcrossFullTurn, Quick)
		{
			// A kinematic owner at the origin turns once per frame, so its pocket 10 m along x sweeps the whole circle and ends where it started.
			// A submerged sleeper on the far side, beyond half a turn, is inside the swept region although neither end pose reaches it.
			auto sphere = collision::ShapeSphere(0.5f);
			auto owner = RigidBody{};
			owner.Shape(collision::shape_cast(&sphere), 1.0f);
			owner.Motion(ERigidBodyMotion::Kinematic, v8motion{ 0, 0, constants<float>::tau / FrameTime, 0, 0, 0 });
			auto sleeper = RigidBody{};
			sleeper.Shape(collision::shape_cast(&sphere), 1.0f);
			sleeper.O2W(m4x4::Translation(-10, 0, -5));

			// Register the pocket and consume its registration wake.
			auto& engine = SharedEngine();
			ResetEngineForNextTest(engine);
			engine.Water(FlatWater(0.0));
			auto const pocket = geometry::ExclusionVolume{.m_shape = geometry::EExclusionShape::Sphere, .m_mask = terrain::shared::ExclusionMaskWater, .m_position = {10, 0, -5}, .m_radius = 0.5};
			engine.BodyWaterExclusions(owner, std::span{ &pocket, 1 });
			auto bodies = std::array<RigidBody*, 2>{ &owner, &sleeper };
			auto step = [&]
			{
				// One frame without gravity, in several substeps, so sleeping state is the only thing that changes.
				engine.BeginStep(Engine::StepInput{
					.m_bodies = std::span<RigidBody*>{ bodies },
					.m_elapsed_seconds = FrameTime,
					.m_substep_count = 4,
					.m_time_s = 0.0,
				});
				engine.CompleteStep();
			};
			step();

			// The next full turn passes over the sleeper.
			sleeper.Sleep();
			step();
			auto const woke = !sleeper.Sleeping();
			engine.BodyWaterExclusions(owner, {});
			ClearWater(engine);

			PR_EXPECT(woke);
		}

		PRUnitTestMethod(DryBodyMatchesNoWater, Quick)
		{
			// A body far above the water must follow exactly the same trajectory as without water.
			auto sphere = collision::ShapeSphere(0.5f);
			auto make = [&]
			{
				// Identical starting state for each run.
				auto body = RigidBody{};
				body.Shape(collision::shape_cast(&sphere), 1.0f);
				body.O2W(m4x4::Translation(0, 0, 100));
				body.VelocityWS(v4{ 0.5f, 0, 0, 0 }, v4{ 1, 0, 0, 0 });
				return body;
			};

			auto& engine = SharedEngine();
			ResetEngineForNextTest(engine);
			auto dry = make();
			Run(engine, dry, 10, 4);

			engine.Water(FlatWater(0.0));
			auto wet_world = make();
			Run(engine, wet_world, 10, 4);
			ClearWater(engine);

			PR_EXPECT(All(dry.O2W().pos == wet_world.O2W().pos));
			PR_EXPECT(All(dry.VelocityWS().lin == wet_world.VelocityWS().lin));
		}

		PRUnitTestMethod(IgnoreWaterBodyFeelsNoWater, Quick)
		{
			// A submerged body that ignores water follows exactly the same trajectory as without water, and waves never wake it.
			auto sphere = collision::ShapeSphere(0.5f);
			auto make = [&]
			{
				// Identical starting state for each run, part way through the surface.
				auto body = RigidBody{};
				body.Shape(collision::shape_cast(&sphere), 1.0f);
				body.O2W(m4x4::Translation(0, 0, 0.2f));
				body.VelocityWS(v4{ 0.5f, 0, 0, 0 }, v4{ 1, 0, 0, 0 });
				body.IgnoreWater(true);
				return body;
			};

			auto& engine = SharedEngine();
			ResetEngineForNextTest(engine);
			auto dry = make();
			Run(engine, dry, 10, 4);

			engine.Water(FlatWater(0.0));
			auto wet_world = make();
			Run(engine, wet_world, 10, 4);

			// A sleeper in the band the waves reach keeps sleeping.
			auto sleeper = make();
			sleeper.Sleep();
			auto waves = FlatWater(0.0);
			auto const wave = terrain::water::GerstnerWave(v2{ 1.0f, 0.0f }, 0.5f, 20.0f, 5.6f, 0.0f);
			waves.m_field.Elements(std::span{ &wave, 1 });
			engine.Water(waves);
			auto bodies = std::array<RigidBody*, 1>{ &sleeper };
			engine.BeginStep(Engine::StepInput{
				.m_bodies = std::span<RigidBody*>{ bodies },
				.m_elapsed_seconds = FrameTime,
				.m_substep_count = 1,
				.m_time_s = 0.0,
			});
			engine.CompleteStep();
			ClearWater(engine);

			PR_EXPECT(All(dry.O2W().pos == wet_world.O2W().pos));
			PR_EXPECT(All(dry.VelocityWS().lin == wet_world.VelocityWS().lin));
			PR_EXPECT(sleeper.Sleeping());
		}

		// Water-only changes preserve ignored sleepers; terrain and boundary changes still wake them.
		PRUnitTestMethod(IgnoreWaterBodySkipsWaterOnlyWakes, Quick)
		{
			// Keep both bodies outside the moving surface band so only explicit environment changes can wake them.
			auto sphere = collision::ShapeSphere(0.5f);
			auto ignored = RigidBody{};
			auto responsive = RigidBody{};
			ignored.Shape(collision::shape_cast(&sphere), 1.0f);
			responsive.Shape(collision::shape_cast(&sphere), 1.0f);
			ignored.O2W(m4x4::Translation(0, 0, 100));
			responsive.O2W(m4x4::Translation(10, 0, 100));
			ignored.IgnoreWater(true);
			auto bodies = std::array{&ignored, &responsive};
			auto& engine = SharedEngine();
			ResetEngineForNextTest(engine);
			engine.CylindricalBoundary(std::nullopt);
			Run(engine, bodies, 1, 1, 0, v4::Zero());

			// Observe the CPU wake decision before integration can alter either body's sleep state.
			auto check_wake = [&](bool ignored_wakes)
			{
				// Each change starts with identical sleeping bodies and no gravity.
				ignored.Sleep();
				responsive.Sleep();
				engine.BeginStep(Engine::StepInput{
					.m_bodies = bodies,
					.m_elapsed_seconds = FrameTime,
					.m_substep_count = 1,
				});
				auto const ignored_awake = !ignored.Sleeping();
				auto const responsive_awake = !responsive.Sleeping();
				engine.CompleteStep();
				PR_EXPECT(ignored_awake == ignored_wakes);
				PR_EXPECT(responsive_awake);
			};

			// Enabling, reconfiguring, and removing water only wake bodies that use it.
			auto water = FlatWater(0.0);
			engine.Water(water);
			check_wake(false);
			water.m_density *= 2.0f;
			engine.Water(water);
			check_wake(false);
			engine.Water(std::nullopt);
			check_wake(false);

			// Both bodies overlap the exclusion, so its wake region cannot hide a missing IgnoreWater check.
			auto const box = geometry::ExclusionVolume{.m_shape = geometry::EExclusionShape::Box, .m_mask = terrain::shared::ExclusionMaskWater, .m_position = {5, 0, 100}, .m_half_extents = {10, 2, 2}};
			engine.WaterExclusions(std::span{&box, 1});
			check_wake(false);
			engine.WaterExclusions({});
			check_wake(false);
			engine.DynamicWaterExclusions(std::span{&box, 1});
			check_wake(false);
			engine.DynamicWaterExclusions({});
			check_wake(false);

			// A genuine world-support change still wakes the ignored body, even when water changes in the same frame.
			engine.Water(water);
			engine.CylindricalBoundary(CylindricalBoundaryConfig{});
			check_wake(true);
			engine.CylindricalBoundary(std::nullopt);
			ClearWater(engine);
		}

		PRUnitTestMethod(ForgottenShapeLeavesOtherShapesExact, Quick)
		{
			// Forgetting one cached shape removes only its resident geometry. Shapes cached after it move down in the resident arrays, and
			// must still produce exactly the forces they produce when nothing is forgotten.
			auto box_a = collision::ShapeBox(v4{ 1, 1, 1, 0 });
			auto sphere_b = collision::ShapeSphere(0.5f);
			auto box_c = collision::ShapeBox(v4{ 2, 1, 0.5f, 0 });
			auto run = [&](bool forget)
			{
				// Submerged bodies far enough apart that they never touch. B is cached between A and C, then leaves the scene.
				auto a = RigidBody{};
				auto b = RigidBody{};
				auto c = RigidBody{};
				a.Shape(collision::shape_cast(&box_a), 2.0f * Density);
				b.Shape(collision::shape_cast(&sphere_b), Density);
				c.Shape(collision::shape_cast(&box_c), 0.5f * Density);
				a.O2W(m4x4::Translation(0, 0, -10));
				b.O2W(m4x4::Translation(10, 0, -10));
				c.O2W(m4x4::Translation(20, 0, -10));

				auto& engine = AwakeEngine();
				engine.Water(FlatWater(0.0));
				RigidBody* all_bodies[] = { &a, &b, &c };
				Run(engine, all_bodies, 1, 2);

				// Forgetting B moves C's geometry down. Without it, C keeps its original place.
				if (forget)
					engine.ForgetShape(sphere_b.m_base);

				RigidBody* kept_bodies[] = { &a, &c };
				Run(engine, kept_bodies, 40, 2, 1);
				ClearWater(engine);
				return std::array{ a.O2W().pos, a.VelocityWS().lin, c.O2W().pos, c.VelocityWS().lin };
			};

			// Every position and velocity must match exactly, and C must have risen so the comparison covers water forces.
			auto const ref = run(false);
			auto const moved = run(true);
			for (size_t i = 0; i != ref.size(); ++i)
				PR_EXPECT(All(moved[i] == ref[i]));

			PR_EXPECT(ref[2].z > -10.0f);
		}

		PRUnitTestMethod(BatchedShapeCachingMatchesOneAtATime, Quick)
		{
			// Caching every new shape of a frame in one batch places the same geometry at the same offsets as caching the shapes over separate frames
			// in the same order. The hulls cover distinct primitives, a compound, a shape shared by two hulls, and a dry hull whose shape is never cached.
			auto box_a = collision::ShapeBox(v4{ 1, 1, 1, 0 });
			auto sphere_b = collision::ShapeSphere(0.5f);
			auto box_c = collision::ShapeBox(v4{ 2, 1, 0.5f, 0 });
			auto dry_shape = collision::ShapeSphere(0.75f);
			auto builder = ShapeBuilder{};
			builder.AddShape(collision::ShapeBox(v4{ 0.4f, 0.4f, 0.4f, 0 }, m4x4::Translation(-0.5f, 0, 0)));
			builder.AddShape(collision::ShapeSphere(0.2f, m4x4::Translation(0.5f, 0, 0)));
			auto storage = byte_data<16>{};
			auto mass = MassProperties{};
			auto centre = v4{};
			auto compound = builder.BuildShape(storage, mass, centre);

			// Submerged bodies apart from the last, which is far above the water.
			collision::Shape const* shapes[] = { &box_a.m_base, &sphere_b.m_base, compound, &box_a.m_base, &box_c.m_base, &dry_shape.m_base };
			auto bodies = std::vector<RigidBody>(std::size(shapes));
			auto hulls = std::vector<GpuWater::Hull>{};
			for (size_t i = 0; i != bodies.size(); ++i)
			{
				// Space the bodies along X so each has its own place in the water.
				auto const z = shapes[i] == &dry_shape.m_base ? 100.0f : -10.0f;
				bodies[i].Shape(shapes[i], Density);
				bodies[i].O2W(m4x4::Translation(10.0f * i, 0, z));
				hulls.push_back(HullOf(bodies[i]));
			}

			// Cache the shapes in one frame, and again by adding one live hull per frame.
			auto& gpu = SharedTestGpu();
			auto batched = GpuWater(gpu, FlatWater(0.0), &SharedTestShaderCache());
			auto serial = GpuWater(gpu, FlatWater(0.0), &SharedTestShaderCache());
			batched.BeginFrame(gpu.m_job, hulls, FrameTime, 1, {}, {}, {});
			gpu.m_job.Run();
			for (size_t count = 1; count <= hulls.size(); ++count)
			{
				// Keep earlier hulls alive: a scale no longer used is retired.
				serial.BeginFrame(gpu.m_job, std::span(hulls).first(count), FrameTime, 1, {}, {}, {});
				gpu.m_job.Run();
			}

			// The resident arrays match byte for byte, and each cached shape has the same block within them.
			auto same = [](auto const& lhs, auto const& rhs)
			{
				// Compare sizes first so the byte comparison never reads past either array.
				return lhs.m_cpu.size() == rhs.m_cpu.size() && std::memcmp(lhs.m_cpu.data(), rhs.m_cpu.data(), lhs.m_cpu.size() * sizeof(lhs.m_cpu[0])) == 0;
			};
			PR_EXPECT(!batched.m_records.m_cpu.empty());
			PR_EXPECT(same(batched.m_records, serial.m_records));
			PR_EXPECT(same(batched.m_patches, serial.m_patches));
			PR_EXPECT(same(batched.m_visible, serial.m_visible));
			PR_EXPECT(batched.m_shapes.size() == 4 && serial.m_shapes.size() == 4 && !batched.m_shapes.contains({&dry_shape.m_base, 1.0f}));
			for (auto const& [shape, data] : batched.m_shapes)
			{
				// Compare the block placement and every value used to select hulls.
				auto const& other = serial.m_shapes.at(shape);
				PR_EXPECT(data.m_prim_base == other.m_prim_base && data.m_prim_count == other.m_prim_count);
				PR_EXPECT(data.m_total_surface_samples == other.m_total_surface_samples);
				PR_EXPECT(data.m_max_half_cell_height == other.m_max_half_cell_height && data.m_eps == other.m_eps);
			}
		}

		PRUnitTestMethod(SubmergedBoxBuoyancy, Quick)
		{
			// A fully submerged 1 m^3 box of 2000 kg feels a net force of 1000*g. Without added mass it sinks at g/2. Added mass Ca*rho*V
			// joins the box's inertia, so with Ca = 0.5 it sinks at 1000*g / 2500 = 0.4*g.
			auto box = collision::ShapeBox(v4{ 1, 1, 1, 0 });
			auto sink_speed = [&](float added_mass_coefficient)
			{
				// One second of sinking from rest, far below the surface.
				auto body = RigidBody{};
				body.Shape(collision::shape_cast(&box), 2.0f * Density);
				body.O2W(m4x4::Translation(0, 0, -20));

				auto& engine = AwakeEngine();
				engine.Water(PressureOnly(terrain::water::WaterField{ 0.0 }, added_mass_coefficient));
				Run(engine, body, 60, 4);
				ClearWater(engine);
				return body.VelocityWS().lin.z;
			};
			PR_EXPECT(FEqlRelative(sink_speed(0.0f), -0.5f * Gravity, 0.01f));
			PR_EXPECT(FEqlRelative(sink_speed(0.5f), -0.4f * Gravity, 0.01f));
		}

		PRUnitTestMethod(NeutralBoxStaysPut, Quick)
		{
			// A neutrally buoyant submerged box feels no net force.
			auto box = collision::ShapeBox(v4{ 1, 1, 1, 0 });
			auto body = RigidBody{};
			body.Shape(collision::shape_cast(&box), Density);
			body.O2W(m4x4::Translation(0, 0, -5));

			auto& engine = AwakeEngine();
			engine.Water(FlatWater(0.0));
			Run(engine, body, 60, 4);
			ClearWater(engine);

			PR_EXPECT(FEqlAbsolute(body.O2W().pos.z, -5.0f, 1e-3f));
			PR_EXPECT(FEqlAbsolute(body.VelocityWS().lin.z, 0.0f, 1e-3f));
		}

		PRUnitTestMethod(TiltedBodyGravityDoesNotMoveWaterSurface, Quick)
		{
			// A body whose own gravity is tilted 30 degrees from -Z, held just above the water and far from the origin, is dry.
			// The water surface is a height field along world Z, so the body's gravity must not change which points are under water.
			auto const tilt = 30.0f * constants<float>::tau / 360.0f;
			auto const gravity_ws = Gravity * v4{ 0, std::sin(tilt), -std::cos(tilt), 0 };
			auto sphere = collision::ShapeSphere(0.5f);
			auto make = [&]
			{
				// The sphere's lowest point is 0.1 m above the water, close enough that the host cull still sends it to the GPU.
				auto body = RigidBody{};
				body.Shape(collision::shape_cast(&sphere), 1.0f);
				body.O2W(m4x4::Translation(4, 299, -99.4f));
				return body;
			};

			// Run the same body without water and with water, recording the water force on the first frame.
			auto& engine = AwakeEngine();
			auto dry = make();
			Run(engine, dry, 1, 1, 0, gravity_ws);

			auto config = FlatWater(-100.0);
			config.m_enable_diagnostics = true;
			engine.Water(config);
			auto wet_world = make();
			PR_EXPECT(GpuWater::MayBeWet(HullOf(wet_world), config.m_field, FrameTime));
			Run(engine, wet_world, 1, 1, 0, gravity_ws);
			auto const* diag = engine.WaterDiagnosticsFor(wet_world);
			auto const volume = diag != nullptr ? diag->m_volume_m3 : 0.0f;
			auto const force = diag != nullptr ? diag->m_force_ws : v4::Zero();
			ClearWater(engine);

			// No water acts on the body, so it moves exactly as it does without water.
			PR_EXPECT(volume == 0.0f);
			PR_EXPECT(All(force == v4::Zero()));
			PR_EXPECT(All(dry.O2W().pos == wet_world.O2W().pos));
			PR_EXPECT(All(dry.VelocityWS().lin == wet_world.VelocityWS().lin));
		}

		PRUnitTestMethod(BuoyancyUsesWaterGravity, Quick)
		{
			// A fully submerged 1 m^3 box whose own gravity is tilted feels buoyancy of density * water gravity * volume along world +Z.
			// The water's gravity differs from the body's gravity, so the force shows which one the water uses.
			auto const water_gravity = 5.0f;
			auto const tilt = 30.0f * constants<float>::tau / 360.0f;
			auto const gravity_ws = Gravity * v4{ 0, std::sin(tilt), -std::cos(tilt), 0 };
			auto box = collision::ShapeBox(v4{ 1, 1, 1, 0 });
			auto body = RigidBody{};
			body.Shape(collision::shape_cast(&box), Density);
			body.O2W(m4x4::Translation(0, 0, -20));

			// One frame from rest, with only pressure forces so the result is the analytic buoyancy.
			auto& engine = AwakeEngine();
			auto config = PressureOnly(terrain::water::WaterField{ 0.0 }, 0.0f);
			config.m_gravity = water_gravity;
			config.m_enable_diagnostics = true;
			engine.Water(config);
			Run(engine, body, 1, 1, 0, gravity_ws);
			auto const* diag = engine.WaterDiagnosticsFor(body);
			PR_EXPECT(diag != nullptr);
			auto const force = diag != nullptr ? diag->m_force_ws : v4::Zero();
			auto const volume = diag != nullptr ? diag->m_volume_m3 : 0.0f;
			ClearWater(engine);

			PR_EXPECT(FEqlRelative(volume, 1.0f, 1e-3f));
			PR_EXPECT(FEqlRelative(force, v4{ 0, 0, Density * water_gravity, 0 }, 1e-3f));
		}

		// Replacing continuously varying hull sizes retires stale records but preserves shared lattices for the surviving sizes.
		PRUnitTestMethod(ScaledWaterPlansRetireAndShareLattices, Quick)
		{
			// Start with two boxes in the water; only their physical scales differ.
			auto box = collision::ShapeBox(v4{1, 0.5f, 0.75f, 0});
			auto pose = m4x4::Translation(0, 0, -8);
			auto inertia = Inertia::Sphere(1, Density);
			auto first = RigidBody(&box, pose, inertia, 1);
			auto second = RigidBody(&box, pose, inertia, 4);
			auto replacement = RigidBody(&box, pose, inertia, std::nextafter(4.0f, 5.0f));
			auto& gpu = SharedTestGpu();
			auto water = GpuWater(gpu, FlatWater(0.0), &SharedTestShaderCache());
			auto hulls = std::array{HullOf(first), HullOf(second)};
			water.BeginFrame(gpu.m_job, hulls, FrameTime, 1, {}, {}, {});
			gpu.m_job.Run();
			PR_EXPECT(water.m_records.m_cpu.size() == 2);

			// Replace the smaller hull with a scale so close to the larger one that all its division counts and masks are identical.
			hulls[0] = HullOf(replacement);
			water.BeginFrame(gpu.m_job, hulls, FrameTime, 1, {}, {}, {});
			gpu.m_job.Run();
			PR_EXPECT(water.m_shapes.size() == 2 && water.m_records.m_cpu.size() == 1 && water.m_patches.m_cpu.size() == 6);
			PR_EXPECT(water.m_active.size() == 2 && water.m_active[0].m_shape->m_prim_base == water.m_active[1].m_shape->m_prim_base);

			// The long-lived prototype no longer has a wet instance. No historical scales or sample ranges stay in use.
			water.BeginFrame(gpu.m_job, {}, FrameTime, 1, {}, {}, {});
			gpu.m_job.Run();
			PR_EXPECT(water.m_shapes.empty() && water.m_records.m_cpu.empty() && water.m_patches.m_cpu.empty() && water.m_visible.m_cpu.empty());
		}

		// A scaled primitive in waves uses the same physical cell positions, heights and area weights as a directly sized hull.
		PRUnitTestMethod(ScaledHullMatchesSizedHullInWaves, Quick)
		{
			// The larger hull exceeds one wave period and the GPU's per-hull workgroup cap; the smaller hull triggers the minimum-sample refinement.
			auto prototype = collision::ShapeBox(v4{1, 0.5f, 0.75f, 0});
			auto const scales = std::array{0.5f, 32.0f};
			auto sized = std::array{collision::ShapeBox(v4{0.5f, 0.25f, 0.375f, 0}), collision::ShapeBox(v4{32, 16, 24, 0})};
			auto const wave = terrain::water::GerstnerWave(v2{1, 0}, 0.2f, 2.75f, 1.7f, 0.35f);
			auto config = PressureOnly(terrain::water::WaterField{0.0, std::span{&wave, 1}}, 0.0f);
			config.m_enable_diagnostics = true;
			auto& engine = AwakeEngine();
			engine.Water(config);
			for (size_t i = 0; i != scales.size(); ++i)
			{
				// Both representations see the same wave phase and pose, in separate steps so there is no body-body interaction.
				auto const o2w = m4x4::Translation(0.4f, 0, 0.0f);
				auto reference = RigidBody(&sized[i], o2w, Inertia::Sphere(1, Density));
				auto instance = RigidBody(&prototype, o2w, Inertia::Sphere(1, Density), scales[i]);
				Run(engine, reference, 1, 1);
				auto const* diagnostic = engine.WaterDiagnosticsFor(reference);
				PR_EXPECT(diagnostic != nullptr);
				if (diagnostic == nullptr)
					continue;

				// Compare the integrated forces as well as the volume, so missing wave variation or incorrect area weights cannot hide.
				auto const expected = *diagnostic;
				Run(engine, instance, 1, 1);
				auto const* actual = engine.WaterDiagnosticsFor(instance);
				PR_EXPECT(actual != nullptr);
				if (actual == nullptr)
					continue;

				// Powers of two make converting the local lattice exact for both fixtures.
				PR_EXPECT(expected.m_volume_m3 > 0);
				PR_EXPECT(FEqlRelative(actual->m_volume_m3, expected.m_volume_m3, 1e-5f));
				PR_EXPECT(FEqlRelative(actual->m_force_ws, expected.m_force_ws, 1e-5f));
				PR_EXPECT(FEqlAbsolute(actual->m_centre_buoyancy_ws, expected.m_centre_buoyancy_ws, 1e-4f));
			}
			ClearWater(engine);
		}

		// Resizing a shared hull scales its displaced volume cubically and moves its centre of buoyancy with the primitive offset.
		PRUnitTestMethod(ScaledSharedHullDisplacement, Quick)
		{
			// Two completely submerged boxes use one translated unit cube, at different scales and with independent world poses.
			auto box = collision::ShapeBox(v4{1, 1, 1, 0}, m4x4::Translation(0, 0, 1));
			auto small_body = RigidBody(&box, m4x4::Translation(-5, 0, -10), Inertia::Sphere(1, Density), 0.5f);
			auto large = RigidBody(&box, m4x4::Translation(+5, 0, -10), Inertia::Sphere(1, Density), 2);
			auto bodies = std::array{&small_body, &large};
			auto& engine = AwakeEngine();
			auto config = PressureOnly(terrain::water::WaterField{0.0}, 0.0f);
			config.m_enable_diagnostics = true;
			engine.Water(config);
			Run(engine, bodies, 1, 1);

			// A closed box in flat water displaces its entire volume, centred on its physical geometric centre.
			for (auto body : bodies)
			{
				// Diagnostics measure the pose used for sampling, before integration.
				auto const* diag = engine.WaterDiagnosticsFor(*body);
				PR_EXPECT(diag != nullptr);
				if (diag == nullptr)
					continue;

				// Pressure integrates area times depth; the box's side length is its instance scale.
				auto const scale = body->ShapeScale();
				PR_EXPECT(FEqlRelative(diag->m_volume_m3, scale * scale * scale, 1e-3f));
				PR_EXPECT(FEqlAbsolute(diag->m_centre_buoyancy_ws.z, -10.0f + scale, 1e-3f));
			}
			ClearWater(engine);
		}

		// The shared overlap query must find selected volumes even when the box crosses or surrounds the grid.
		PRUnitTestMethod(ExclusionBoundsOverlap, Quick)
		{
			// Widely separated volumes give the query empty intervening grid cells and a mask to reject.
			auto const mask = terrain::shared::ExclusionMaskWater;
			auto const volumes = std::array{
				geometry::ExclusionVolume{.m_shape = geometry::EExclusionShape::Sphere, .m_mask = mask, .m_position = {100, 200, -10}, .m_radius = 1},
				geometry::ExclusionVolume{.m_shape = geometry::EExclusionShape::Sphere, .m_mask = mask, .m_position = {200, 300, -10}, .m_radius = 1},
				geometry::ExclusionVolume{.m_shape = geometry::EExclusionShape::Sphere, .m_mask = mask << 1, .m_position = {150, 250, -10}, .m_radius = 1},
			};
			auto const blob = geometry::ExclusionSet(volumes).Local(math::Vec2<double>{100, 200});
			auto const view = geometry::shared::ExclusionBlobView{blob};
			PR_EXPECT(geometry::shared::ExclusionMayOverlap(view, 0, v3{-0.5f, -0.5f, -10.5f}, v3{0.5f, 0.5f, -9.5f}, mask));
			PR_EXPECT(geometry::shared::ExclusionMayOverlap(view, 0, v3{-1000, -1000, -20}, v3{1000, 1000, 0}, mask));
			PR_EXPECT(geometry::shared::ExclusionMayOverlap(view, 0, v3{-10, -10, -10}, v3{0, 0, -10}, mask));
			PR_EXPECT(!geometry::shared::ExclusionMayOverlap(view, 0, v3{49, 49, -11}, v3{51, 51, -9}, mask));
			PR_EXPECT(!geometry::shared::ExclusionMayOverlap(view, 0, v3{-1, -1, 10}, v3{1, 1, 11}, mask));
			PR_EXPECT(!geometry::shared::ExclusionMayOverlap(view, 0, v3{-10, -10, -11}, v3{-9, -9, -9}, mask));
			PR_EXPECT(!geometry::shared::ExclusionMayOverlap(view, 0, v3{-1, -1, -11}, v3{1, 1, -9}, mask << 2));
		}

		// Removing only the upper surface of a submerged hull must retain the full pressure head on its remaining surface.
		PRUnitTestMethod(PartialExclusionRetainsPressureHead, Quick)
		{
			// A unit cube has only its bottom horizontal face in water, so its upward pressure is rho*g*(depth + 0.5).
			auto box = collision::ShapeBox(v4{1, 1, 1, 0});
			for (auto const dynamic : {false, true})
			{
				// Exercise both exclusion buffers at different depths and away from the world origin.
				for (auto const depth : {10.0f, 100.0f})
				{
					// Disable drag and added mass so diagnostics contain only the pressure resultant.
					auto body = RigidBody{};
					body.Shape(collision::shape_cast(&box), Density);
					body.O2W(m4x4::Translation(123, -234, -depth));
					auto& engine = AwakeEngine();
					auto config = PressureOnly(terrain::water::WaterField{0.0}, 0.0f);
					config.m_enable_diagnostics = true;
					engine.Water(config);
					auto const exclusion = geometry::ExclusionVolume{.m_shape = geometry::EExclusionShape::Box, .m_mask = terrain::shared::ExclusionMaskWater, .m_position = {123, -234, -depth + 1.0}, .m_half_extents = {2, 2, 1}};
					if (dynamic)
						engine.DynamicWaterExclusions(std::span{&exclusion, 1});
					else
						engine.WaterExclusions(std::span{&exclusion, 1});

					// A constant-head subtraction would reduce this force to rho*g instead of the pressure at the bottom face.
					Run(engine, body, 1, 1);
					auto const* diagnostic = engine.WaterDiagnosticsFor(body);
					PR_EXPECT(diagnostic != nullptr);
					if (diagnostic != nullptr)
					{
						// Side-face pressures cancel by symmetry; only the bottom pressure remains.
						PR_EXPECT(FEqlRelative(diagnostic->m_force_ws, v4{0, 0, Density * Gravity * (depth + 0.5f), 0}, 1e-3f));
					}
					engine.DynamicWaterExclusions({});
					engine.WaterExclusions({});
					ClearWater(engine);
				}
			}
		}

		PRUnitTestMethod(DeepBodyDampingIsDepthIndependent, Quick)
		{
			// A buoyant capsule (Petri's Actor) released spinning and tilted far below the surface rises steadily while its spin decays.
			// Its motion does not depend on the depth of water above it, because a fully submerged body's volume terms come from its own volume.
			auto capsule = collision::ShapeLine(0.55f, 0.125f);
			auto rise = [&](float depth)
			{
				// Three seconds of rising, with the drag settings used by Petri.
				auto body = RigidBody{};
				body.Shape(collision::shape_cast(&capsule), 25.0f);
				body.O2W(m4x4::Transform(v4::XAxis(), 0.5f, v4{ 0, 0, -depth, 1 }));
				body.VelocityWS(v4{ 3.0f, 0, 0, 0 }, v4{ 0, 2.0f, 0.5f, 0 });

				auto& engine = AwakeEngine();
				auto water = FlatWater(0.0);
				water.m_density = 1025.0f;
				water.m_linear_drag_time_constant_s = 0.5f;
				water.m_angular_drag_time_constant_s = 0.5f;
				water.m_quadratic_drag_coefficient = 0.5f;
				engine.Water(water);

				auto max_spin = 0.0f;
				auto max_speed = 0.0f;
				for (int i = 0; i != 180; ++i)
				{
					Run(engine, body, 1, 1, i);
					max_spin = std::max(max_spin, Length(body.VelocityWS().ang));
					max_speed = std::max(max_speed, Length(body.VelocityWS().lin));
				}
				ClearWater(engine);
				return std::tuple{ body.VelocityWS(), max_spin, max_speed };
			};
			auto [vel40, max_spin40, max_speed40] = rise(40.0f);
			auto [vel100, max_spin100, max_speed100] = rise(100.0f);

			// The spin only decays, the rise stays bounded, and the depth makes no difference.
			PR_EXPECT(max_spin40 <= 3.0f + 1e-3f);
			PR_EXPECT(Length(vel40.ang) < 0.3f);
			PR_EXPECT(max_speed40 < 2.5f);
			PR_EXPECT(FEqlAbsolute(max_spin40, max_spin100, 1e-2f));
			PR_EXPECT(FEqlAbsolute(max_speed40, max_speed100, 1e-2f));
			PR_EXPECT(FEqlAbsolute(vel40.ang, vel100.ang, 1e-2f));
			PR_EXPECT(FEqlAbsolute(vel40.lin, vel100.lin, 1e-2f));
		}

		PRUnitTestMethod(DeepCompositeAngularDampingRemovesSpin, Quick)
		{
			// A neutrally buoyant felled-tree shape (a long slanted trunk with two upright branches) deep under water, spinning slowly about its trunk.
			// Its wet volume is summed from long signed water columns that reach the top of its bounding box, and the angular volume damping built
			// from them must still only remove spin, however poorly those columns describe the thin trunk.
			auto builder = ShapeBuilder{};
			builder.AddShape(collision::ShapeLine(v4{ -5.0f, 0, -1.5f, 1 }, v4{ 5.0f, 0, 1.5f, 1 }, 0.3f));
			builder.AddShape(collision::ShapeLine(v4{ -1.0f, 0, -0.3f, 1 }, v4{ -1.5f, 0.5f, 3.0f, 1 }, 0.1f));
			builder.AddShape(collision::ShapeLine(v4{ 2.0f, 0, 0.6f, 1 }, v4{ 2.5f, -0.5f, 4.0f, 1 }, 0.1f));
			auto storage = byte_data<16>{};
			auto mass = MassProperties{};
			auto centre = v4{};
			auto compound = builder.BuildShape(storage, mass, centre);

			// Removing a constant pressure head must keep the poorly closed composite stable at different depths.
			for (auto const depth : { 15.0f, 100.0f })
			{
				auto body = RigidBody{};
				body.Shape(compound, Density, true);
				body.O2W(m4x4::Translation(0, 0, -depth));
				body.VelocityWS(Normalise(v4{ 10.0f, 0, 3.0f, 0 }) * 0.1f, v4::Zero());

				// Only the angular volume damping, at Petri's time constant, acts on the spin.
				auto& engine = AwakeEngine();
				auto water = PressureOnly(terrain::water::WaterField{ 0.0 }, 0.0f);
				water.m_angular_drag_time_constant_s = 0.5f;
				engine.Water(water);
				auto const distant = geometry::ExclusionVolume{.m_shape = geometry::EExclusionShape::Box, .m_mask = terrain::shared::ExclusionMaskWater, .m_position = {100, 100, -depth}, .m_half_extents = {1, 1, 1}};
				engine.WaterExclusions(std::span{&distant, 1});
				engine.DynamicWaterExclusions(std::span{&distant, 1});

				// Free rotation keeps rotational energy even while a non-principal spin precesses, so the water may only remove energy.
				auto rotational_energy = [&]
				{
					// The rotational kinetic energy is half the angular velocity dotted with the angular momentum.
					return 0.5f * Dot(body.VelocityWS().ang, body.MomentumWS().ang);
				};
				auto const initial_energy = rotational_energy();
				auto max_energy = 0.0f;
				for (int i = 0; i != 120; ++i)
				{
					Run(engine, body, 1, 1, i);
					max_energy = std::max(max_energy, rotational_energy());
				}
				engine.WaterExclusions({});
				engine.DynamicWaterExclusions({});
				ClearWater(engine);
				PR_EXPECT(max_energy <= initial_energy);
				PR_EXPECT(rotational_energy() < 0.3f * initial_energy);
			}
		}

		// Angular volume drag must damp small submerged bodies as well as larger bodies at the same density.
		PRUnitTestMethod(SmallSubmergedSphereAngularDamping, Quick)
		{
			// These radii put displaced volumes on both sides of 1e-5 m^3 without changing the configured damping time.
			for (auto const radius : { 0.005f, 0.01f, 0.02f })
			{
				// Neutral buoyancy keeps the sphere submerged while angular volume drag is the only source of torque.
				auto sphere = collision::ShapeSphere(radius);
				auto body = RigidBody{};
				body.Shape(collision::shape_cast(&sphere), Density, true);
				body.O2W(m4x4::Translation(0, 0, -0.1f));
				body.VelocityWS(v4::ZAxis(), v4::Zero());
				auto& engine = AwakeEngine();
				auto water = PressureOnly(terrain::water::WaterField{ 0.0 }, 0.0f);
				water.m_angular_drag_time_constant_s = 0.5f;
				engine.Water(water);
				Run(engine, body, 30, 1);
				ClearWater(engine);

				// Half a second of damping removes most of the initial spin regardless of the sphere's size.
				auto const spin = body.VelocityWS().ang.z;
				PR_EXPECT(spin > 0.0f && spin < 0.6f);
			}
		}

		PRUnitTestMethod(SphereFloatsAtAnalyticDraft, Quick)
		{
			// A sphere of half the water's density settles with its centre on the surface. Wave-radiation damping settles the bob without tuned drag.
			auto const radius = 0.5f;
			auto const volume = 2.0f / 3.0f * constants<float>::tau * radius * radius * radius;
			auto sphere = collision::ShapeSphere(radius);
			auto body = RigidBody{};
			body.Shape(collision::shape_cast(&sphere), 0.5f * Density * volume);
			body.O2W(m4x4::Translation(0, 0, 2.4f));

			auto& engine = AwakeEngine();
			engine.Water(FlatWater(2.0));
			Run(engine, body, 300, 4);
			ClearWater(engine);

			PR_EXPECT(FEqlAbsolute(body.O2W().pos.z, 2.0f, 0.01f));
			PR_EXPECT(FEqlAbsolute(body.VelocityWS().lin.z, 0.0f, 0.01f));
		}

		PRUnitTestMethod(WaterExclusionRemovesBuoyancy, Quick)
		{
			// Two light spheres in flat water: one floats, the other is inside a static water exclusion box and sinks like a dry body.
			auto const radius = 0.5f;
			auto const volume = 2.0f / 3.0f * constants<float>::tau * radius * radius * radius;
			auto sphere = collision::ShapeSphere(radius);
			auto floating = RigidBody{};
			floating.Shape(collision::shape_cast(&sphere), 0.5f * Density * volume);
			floating.O2W(m4x4::Translation(0, 0, 2.0f));
			auto excluded = RigidBody{};
			excluded.Shape(collision::shape_cast(&sphere), 0.5f * Density * volume);
			excluded.O2W(m4x4::Translation(10, 0, 2.0f));

			// The box spans the whole water column around the second sphere.
			auto& engine = AwakeEngine();
			engine.Water(FlatWater(2.0));
			auto const box = geometry::ExclusionVolume{.m_shape = geometry::EExclusionShape::Box, .m_mask = terrain::shared::ExclusionMaskWater, .m_position = {10, 0, 0}, .m_half_extents = {2, 2, 100}};
			engine.WaterExclusions(std::span{&box, 1});
			PR_EXPECT(engine.WaterExcludes(terrain::v3d{10, 0, 1}) && !engine.WaterExcludes(terrain::v3d{0, 0, 1}));
			PR_EXPECT(engine.WaterWet(terrain::v3d{0, 0, 1}, 0) && !engine.WaterWet(terrain::v3d{10, 0, 1}, 0) && !engine.WaterWet(terrain::v3d{0, 0, 3}, 0));
			auto bodies = std::array{&floating, &excluded};
			Run(engine, bodies, 60, 4);
			engine.WaterExclusions({});
			ClearWater(engine);

			// After one second the excluded sphere has fallen freely (about 4.9 m) while the other still floats.
			PR_EXPECT(FEqlAbsolute(floating.O2W().pos.z, 2.0f, 0.05f));
			PR_EXPECT(excluded.O2W().pos.z < 2.0f - 4.0f);
		}

		PRUnitTestMethod(DragNeverReversesMotion, Quick)
		{
			// Very strong drag stops relative motion without overshooting within one frame.
			auto box = collision::ShapeBox(v4{ 1, 1, 1, 0 });
			auto body = RigidBody{};
			body.Shape(collision::shape_cast(&box), Density);
			body.O2W(m4x4::Translation(0, 0, -5));
			body.VelocityWS(v4{ 0, 0, 5, 0 }, v4{ 20, 0, 0, 0 });

			auto& engine = AwakeEngine();
			auto config = FlatWater(0.0);
			config.m_linear_drag_time_constant_s = 1e-4f;
			config.m_angular_drag_time_constant_s = 1e-4f;
			config.m_quadratic_drag_coefficient = 1000.0f;
			config.m_tangential_drag_coefficient = 1000.0f;
			engine.Water(config);
			Run(engine, body, 1, 1);
			ClearWater(engine);

			auto const velocity = body.VelocityWS();
			PR_EXPECT(velocity.lin.x >= 0.0f && velocity.lin.x < 20.0f);
			PR_EXPECT(velocity.ang.z >= 0.0f && velocity.ang.z < 5.0f);
		}

		// A light hollow beach ball spinning at 20 rad/s about a horizontal axis is dropped 0.85 m onto calm sea water. The water must catch it
		// rather than throw it back up, and the wetted surface must take away most of its spin within a second or two. Water is not a collision
		// contact, so the ball's restitution plays no part in this.
		PRUnitTestMethod(SpinningBeachBallSettles, Quick)
		{
			auto const radius = 0.15f;
			auto const mass = 0.06f;
			auto const sea_density = 1025.0f;
			auto sphere = collision::ShapeSphere(radius);
			auto body = RigidBody{};
			body.Shape(collision::shape_cast(&sphere), mass, false, EMassDistribution::Shell);
			body.O2W(m4x4::Translation(0, 0, 1.0f));
			body.VelocityWS(v4{ 14.14f, 14.14f, 0, 0 }, v4::Zero());

			auto& engine = AwakeEngine();
			auto config = FlatWater(0.0);
			config.m_density = sea_density;
			engine.Water(config);

			// Record the lowest point after entry, the highest point after that, and the spin at one and five seconds.
			auto lowest = 1.0f;
			auto rebound = -1.0f;
			auto spin_1s = 0.0f;
			auto spin_5s = 0.0f;
			for (int i = 0; i != 300; ++i)
			{
				// Track the trough, then the highest point reached after it.
				Run(engine, body, 1, 1, i);
				auto const z = body.O2W().pos.z;
				if (z < lowest)
				{
					lowest = z;
					rebound = z;
				}
				rebound = std::max(rebound, z);

				if (i == 59)
					spin_1s = Length(body.VelocityWS().ang);
				if (i == 299)
					spin_5s = Length(body.VelocityWS().ang);
			}
			ClearWater(engine);

			// The ball floats at the analytic height with no rebound worth the name.
			auto const rest_z = radius - SphereDraft(radius, mass, sea_density);
			PR_EXPECT(lowest < rest_z);
			PR_EXPECT(rebound < rest_z + 0.03f);
			PR_EXPECT(FEqlAbsolute(body.O2W().pos.z, rest_z, 0.005f));
			PR_EXPECT(std::abs(body.VelocityWS().lin.z) < 0.02f);

			// The spin is mostly gone after a second and keeps falling. The residual spin is small enough that it can rise briefly while the ball
			// settles, so the decay is checked over several seconds.
			PR_EXPECT(spin_1s < 1.0f);
			PR_EXPECT(spin_5s < 0.8f * spin_1s);
		}

		// A fully submerged tilted box retains the torque from a radial packet's varying surface height.
		PRUnitTestMethod(SubmergedBoxRadialWaveTorque, Quick)
		{
			// Radial packets have no vertical dynamic pressure gradient, isolating the surface-height contribution to torque.
			auto const wave = terrain::water::RadialPacket(v2{ 0, 0 }, 0.5f, 12.0f, 10.0f, 2.0f, 2.0f, 10.0f, 0.2f, 100.0f);
			auto const field = terrain::water::WaterField{ 0.0, std::span{ &wave, 1 } };
			auto const size = v4{ 4, 2, 1, 0 };
			auto box = collision::ShapeBox(size);
			auto body = RigidBody{};
			body.Shape(collision::shape_cast(&box), Density, true);
			body.O2W(m4x4::Transform(v4::YAxis(), 0.4f, v4{ 4, 0, -5, 1 }));

			// Independently integrate the full pressure on paired face grids; constant pressure cancels without a reference-height choice.
			auto expected_torque = v4::Zero();
			auto const divisions = 32;
			for (int axis = 0; axis != 3; ++axis)
			{
				auto const a = (axis + 1) % 3;
				auto const b = (axis + 2) % 3;
				auto const area = size[a] * size[b] / (divisions * divisions);
				for (int side = -1; side != 3; side += 2)
				for (int i = 0; i != divisions; ++i)
				for (int j = 0; j != divisions; ++j)
				{
					auto point = v4::Origin();
					auto normal = v4::Zero();
					point[axis] = side * 0.5f * size[axis];
					point[a] = ((i + 0.5f) / divisions - 0.5f) * size[a];
					point[b] = ((j + 0.5f) / divisions - 0.5f) * size[b];
					normal[axis] = static_cast<float>(side);
					auto const sample_ws = body.O2W() * point;
					auto const normal_ws = body.O2W() * normal;
					auto const depth = static_cast<float>(field.Height(terrain::v2d{ sample_ws.x, sample_ws.y }, 0.0)) - sample_ws.z;
					expected_torque += Cross(sample_ws - body.CentreOfMassPositionWS(), -(Density * Gravity * depth * area) * normal_ws);
				}
			}

			// Diagnostics expose the sampled pressure torque before the implicit solve modifies the applied wrench.
			auto& engine = AwakeEngine();
			auto water = PressureOnly(field, 0.0f);
			water.m_enable_diagnostics = true;
			engine.Water(water);
			Run(engine, body, 1, 1, 0, v4::Zero());
			auto const* diag = engine.WaterDiagnosticsFor(body);
			PR_EXPECT(diag != nullptr);
			if (diag != nullptr)
			{
				PR_EXPECT(Length(expected_torque) > 10.0f);
				PR_EXPECT(Length(diag->m_torque_ws - expected_torque) < 0.05f * Length(expected_torque));
			}
			ClearWater(engine);
		}

		// Water pressure acts along the surface normal, so on a sphere it passes through the centre and cannot make the sphere spin, even when a
		// steep wave tilts the surface across it.
		PRUnitTestMethod(PressureDoesNotTorqueSphereInWaves, Quick)
		{
			auto const radius = 0.5f;
			auto const volume = 2.0f / 3.0f * constants<float>::tau * radius * radius * radius;
			auto sphere = collision::ShapeSphere(radius);
			auto body = RigidBody{};
			body.Shape(collision::shape_cast(&sphere), 0.5f * Density * volume);

			auto& engine = AwakeEngine();
			auto const wave = terrain::water::GerstnerWave(v2{ 1.0f, 0.0f }, 0.4f, 6.0f, 3.2f, 0.8f);
			auto config = PressureOnly(terrain::water::WaterField{ 0.0, std::span{ &wave, 1 } }, 0.0f);
			config.m_enable_diagnostics = true;
			engine.Water(config);

			// Sample the torque across a wave period, with the sphere half in the water at different points on the wave.
			auto const scale = Density * Gravity * volume * radius;
			for (int i = 0; i != 12; ++i)
			{
				// Reset the sphere each frame so it stays where the wave surface is steepest.
				body.O2W(m4x4::Translation(0, 0, 0));
				body.VelocityWS(v4::Zero(), v4::Zero());
				Run(engine, body, 1, 1, i * 10);

				auto const* diag = engine.WaterDiagnosticsFor(body);
				PR_EXPECT(diag != nullptr);
				if (diag == nullptr)
					break;

				PR_EXPECT(diag->m_volume_m3 > 0.0f);
				PR_EXPECT(Length(diag->m_torque_ws) < 1e-3f * scale);
			}
			ClearWater(engine);
			PR_EXPECT(Length(body.VelocityWS().ang) < 1e-3f);
		}

		// Return the velocity of a neutrally buoyant submerged box after one second in 'field', moved only by water pressure and inertia.
		static v4 WaveDrivenVelocity(terrain::water::WaterField const& field, v4 position)
		{
			// One second of motion from rest. Drag is off so the pressure field alone moves the box.
			auto box = collision::ShapeBox(v4{ 2, 2, 1, 0 });
			auto body = RigidBody{};
			body.Shape(collision::shape_cast(&box), 4.0f * Density);
			body.O2W(m4x4::Translation(position));

			auto& engine = AwakeEngine();
			engine.Water(PressureOnly(field, 0.5f));
			Run(engine, body, 60, 1);
			ClearWater(engine);
			return body.VelocityWS().lin;
		}

		// Return 'elements' as plain waves, with their wind-sea band cleared.
		static std::vector<terrain::water::WaterFieldElement> Plain(std::span<terrain::water::WaterFieldElement const> elements)
		{
			// A cleared band makes each element a stored wave rather than a wind-sea member.
			auto plain = std::vector<terrain::water::WaterFieldElement>(elements.begin(), elements.end());
			for (auto& element : plain)
				element.info.y = 0;

			return plain;
		}

		PRUnitTestMethod(WindSeaUsesLocalWaves, Quick)
		{
			using namespace terrain::water;

			// Build the sea for a steady 10 m/s east wind over the origin.
			auto const spectrum = WaveSpectrum{};
			auto const bands = spectrum.Layout().m_bands;
			constexpr int speed_count = 81;
			auto table = std::vector<WindSeaTableRow>(static_cast<size_t>(bands) * speed_count);
			spectrum.SeaTable(10000.0f, 0.5f, table);
			auto elements = std::vector<WaterFieldElement>(static_cast<size_t>(spectrum.ComponentCount()));
			elements.resize(static_cast<size_t>(spectrum.Elements(table, 0.0f, elements)));
			auto const grid = WindSeaGrid{.origin = {-100.0f, -100.0f}, .cell_size = 200.0f, .speed_step = 0.5f, .dims = {2, 2}, .band_count = bands, .speed_count = speed_count, .level_count = bands};
			auto const winds = std::vector<v2>(static_cast<size_t>(4 * bands), v2{10.0f, 0.0f});
			auto const sea = std::make_shared<WindSea const>(grid, table, winds);

			// Keep the element with the largest local amplitude, so its wave force is clear of sampling noise.
			auto buffer = std::array<WaterFieldElement, MaxElementCount>{};
			auto element = WaterFieldElement{};
			auto local = WaterFieldElement{};
			for (auto const& candidate : elements)
			{
				// Localise each element on its own so the local copy is known to belong to it.
				auto field = WaterField(0.0, std::span{ &candidate, 1 });
				field.WindSea(sea);
				auto const locals = field.LocalElements(terrain::v2d{ 0.0, 0.0 }, buffer);
				if (locals.empty() || locals[0].wave.x <= local.wave.x)
					continue;

				element = candidate;
				local = locals[0];
			}
			PR_EXPECT(local.wave.x > 0.05f && local.wave.x < 0.5f * element.wave.x);

			// The wind sea moves the body as the local wave does, and not as the stored bound would.
			auto sea_field = WaterField(0.0, std::span{ &element, 1 });
			sea_field.WindSea(sea);
			auto const position = v4{ 0, 0, -5, 1 };
			auto const sea_velocity = WaveDrivenVelocity(sea_field, position);
			auto const plain_velocity = WaveDrivenVelocity(WaterField(0.0, Plain(std::span{ &local, 1 })), position);
			auto const bound_velocity = WaveDrivenVelocity(WaterField(0.0, Plain(std::span{ &element, 1 })), position);
			auto const separation = Length(bound_velocity - plain_velocity);
			PR_EXPECT(separation > 1e-2f);
			PR_EXPECT(Length(sea_velocity - plain_velocity) < 0.01f * separation);
		}

		PRUnitTestMethod(ShallowWaterUsesDepthCorrectedWaves, Quick)
		{
			using namespace terrain::water;

			// A long swell over a uniform 3 m deep shelf, where shoaling and the shallow-water velocity profile change the wave a lot.
			auto const heights = std::array{ -3.0f, -3.0f, -3.0f, -3.0f };
			auto const bathymetry = std::make_shared<Bathymetry const>(terrain::v2d{ -100.0, -100.0 }, 200.0, 2, 2, heights);
			auto const wave = SineWave(v2{ 1.0f, 0.0f }, 0.5f, 40.0f, 1.25f);
			auto shallow = WaterField(0.0, std::span{ &wave, 1 });
			shallow.TerrainHeights(bathymetry);

			// The depth-corrected wave at the body's position.
			auto buffer = std::array<WaterFieldElement, MaxElementCount>{};
			auto const locals = shallow.LocalElements(terrain::v2d{ 0.0, 0.0 }, buffer);
			PR_EXPECT(locals.size() == 1);
			if (locals.size() != 1)
				return;

			// The shelf moves the body as the corrected wave does, and not as the deep-water wave would.
			auto const position = v4{ 0, 0, -1.2f, 1 };
			auto const shallow_velocity = WaveDrivenVelocity(shallow, position);
			auto const corrected_velocity = WaveDrivenVelocity(WaterField(0.0, std::span{ locals.data(), 1 }), position);
			auto const deep_velocity = WaveDrivenVelocity(WaterField(0.0, std::span{ &wave, 1 }), position);
			auto const separation = Length(deep_velocity - corrected_velocity);
			PR_EXPECT(separation > 1e-2f);
			PR_EXPECT(Length(shallow_velocity - corrected_velocity) < 0.01f * separation);
		}
	};
}
#endif
