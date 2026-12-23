//*********************************************
// Physics Engine
//  Copyright (C) Rylogic Ltd 2026
//*********************************************
#if PR_UNITTESTS
#include "src/unittests/forward.h"
#include "src/unittests/shared_gpu.h"
#include "pr/physics/integrator/engine.h"
#include "pr/physics/rigid_body/rigid_body.h"
#include "pr/physics/materials/material.h"
#include "pr/physics/surface/surface_sampling.h"
#include "pr/physics/shape/shape_builder.h"
#include "pr/physics/articulation/articulation.h"
#include "src/surface/gpu_world_contacts.h"
#include "src/collision/shape_cache.h"

namespace pr::physics::tests
{
	namespace
	{
		// Expose resting-island identity to fixtures without extending the production body API.
		struct SleepObservedBody : RigidBody
		{
			using RigidBody::RigidBody;

			// Return the persistent island assigned by the completed GPU frame.
			int SleepIsland() const
			{
				return m_sleep.m_island_id;
			}
		};

		// Return a canonical terrain source whose spatial bands are disabled and whose height is zero.
		terrain::landscape::BaselineSurface FlatTerrain()
		{
			auto config = terrain::landscape::BaselineSurfaceConfig{};
			config.m_regional_base.m_amplitude = config.m_region_selector.m_amplitude = config.m_region_uplift.m_amplitude = 0;
			config.m_domain_warp.m_amplitude_m = 0;
			config.m_plains.m_amplitude = config.m_hills.m_amplitude = config.m_mountains.m_amplitude = 0;
			config.m_uplift_height_m = config.m_mountain_base_height_m = 0;
			config.m_sea_level_bias_m = 0;

			// Cancel the fixed family datum so the reference plane is exactly at the origin.
			config.m_sea_level_bias_m = -terrain::landscape::BaselineSurface(config).Sample({0, 0}).m_height;
			return terrain::landscape::BaselineSurface(config);
		}

		// Return exact radial extent for the box, sphere and compound fixtures, independently of collision sampling.
		double RadialExtent(Shape const& shape, m4x4 const& root_to_world)
		{
			auto shape_to_world = root_to_world * shape.m_s2r;
			switch (shape.m_type)
			{
				case collision::EShape::Sphere:
				{
					auto const& sphere = shape_cast<collision::ShapeSphere>(shape);
					return std::hypot(double(shape_to_world.pos.x), double(shape_to_world.pos.y)) + sphere.m_radius;
				}
				case collision::EShape::Box:
				{
					auto const& box = shape_cast<collision::ShapeBox>(shape);
					auto extent = 0.0;
					for (int corner = 0; corner != 8; ++corner)
					{
						auto local = v4((corner & 1) ? box.m_radius.x : -box.m_radius.x, (corner & 2) ? box.m_radius.y : -box.m_radius.y, (corner & 4) ? box.m_radius.z : -box.m_radius.z, 1);
						auto point = shape_to_world * local;
						extent = std::max(extent, std::hypot(double(point.x), double(point.y)));
					}
					return extent;
				}
				case collision::EShape::Array:
				{
					auto const& array = shape_cast<collision::ShapeArray>(shape);
					auto extent = 0.0;
					for (auto child = array.begin(); child != array.end(); child = collision::next(child))
						extent = std::max(extent, RadialExtent(*child, root_to_world));

					return extent;
				}
				default: { throw std::runtime_error("Unsupported radial-extent reference fixture"); }
			}
		}
	} // namespace

	// Verify that ordinary rigid contacts use the completed motion to decide whether a sleeper wakes.
	PRUnitTestClass(RigidContactSleepTests)
	{
		// A near miss must not turn a sleeper's existing overlap into motion, but the same support must still carry a real impact.
		PRUnitTestMethod(NearMissDoesNotReactivateRestingOverlap, Extended)
		{
			// The probe overlaps the sleeper's bounding box in two dimensions but is more than two radii from its centre.
			auto shape = collision::ShapeSphere(1.0f);
			auto sleeper = RigidBody(&shape, m4x4::Identity(), Inertia::Sphere(1.0f, 1));
			auto support = RigidBody(&shape, m4x4::Translation(1.94f, 0, 0), Inertia::Infinite());
			auto probe = RigidBody(&shape, m4x4::Translation(-1.5f, 1.5f, 0), Inertia::Sphere(1.0f, 1));
			auto bodies = std::array{&sleeper, &support, &probe};
			auto& gpu = SharedTestGpu();
			auto engine = Engine(EngineConfig{.velocity_baumgarte = 0.2f, .selective_refresh_passes = 0}, &SharedTestShaderCache(), gpu, gpu.m_job.m_queue.get());
			engine.Material(Material{.m_friction_static = 0, .m_elasticity_norm = 0});
			sleeper.Sleep();
			engine.UpdateSleepIslands(bodies);

			// Observe the actual narrowphase pairs and transmitted impulse, not just the final sleep flag.
			int supports = 0, hits = 0;
			float support_impulse = 0;
			auto subscription = engine.Collisions += [&](Engine&, std::span<RbContact const> contacts)
			{
				// Bodies are submitted in fixed order; only the sleeper can touch the support or probe.
				for (auto const& c : contacts)
				{
					// Record both contacts separately so dropping the support row cannot pass the impact control.
					if (c.m_objB == &support)
					{
						// Preserve the reported depth even when the solver has no new penetration to correct.
						++supports;
						PR_EXPECT(c.m_depth > 0.05f);
						support_impulse += c.m_impulse.x;
					}
					else if (c.m_objB == &probe)
						++hits;
				}
			};
			engine.Step(1.0f / 60, bodies);
			PR_EXPECT(supports == 1 && hits == 0 && support_impulse == 0);
			PR_EXPECT(sleeper.Sleeping() && LengthSq(sleeper.O2W().pos - m4x4::Identity().pos) == 0.0f);

			// Strike the sleeper against the same support. Both contacts must participate during this substep.
			probe.O2W(m4x4::Translation(-1.99f, 0, 0));
			probe.VelocityWS(v4::Zero(), v4(3, 0, 0, 0));
			engine.Step(1.0f / 60, bodies);
			PR_EXPECT(supports == 2 && hits == 1 && support_impulse > 1);
			PR_EXPECT(!sleeper.Sleeping());
		}

		// A contact below the existing sleep threshold preserves rest; a faster impact transfers motion and wakes.
		PRUnitTestMethod(ResolvedMotionControlsWake, Extended)
		{
			for (auto fast : {false, true})
			{
				// Isolate the contact from terrain and gravity.
				auto shape = collision::ShapeSphere(0.3f);
				auto body = RigidBody(&shape, m4x4::Translation(0, 0, 0), Inertia::Sphere(0.3f, 1));
				auto impactor = RigidBody(&shape, m4x4::Translation(0.599f, 0, 0), Inertia::Sphere(0.3f, 1));
				auto bodies = std::array{&body, &impactor};
				auto& gpu = SharedTestGpu();
				auto engine = Engine({}, &SharedTestShaderCache(), gpu, gpu.m_job.m_queue.get());
				engine.Material(Material{.m_friction_static = 0, .m_elasticity_norm = 0});
				body.Sleep();
				engine.UpdateSleepIslands(bodies);
				impactor.VelocityWS(v4::Zero(), v4(fast ? -2.0f : -0.02f, 0, 0, 0));
				engine.Step(1.0f / 240, bodies);

				// Check both sides of the unchanged threshold with a real solver impulse.
				log_stream() << std::format("sleep_rigid_contact fast={} sleeping={} vx={:.6f}\n", static_cast<int>(fast), static_cast<int>(body.Sleeping()), body.VelocityWS().lin.x);
				PR_EXPECT(body.Sleeping() == !fast);
				if (fast)
					PR_EXPECT(body.VelocityWS().lin.x < -0.25f);

				// Reject invalid state independently of the expected wake decision.
				PR_EXPECT(IsFinite(body.O2W().pos));
			}
		}
	};

	// Verify stable per-frame ordering and variant retirement on the production upload path.
	PRUnitTestClass(WorldContactStagingTests)
	{
		// Shared variants survive a partial filter change but must retire when the last instance disappears.
		PRUnitTestMethod(PreservesIslandOrderAcrossFilterChanges, Extended)
		{
			// Interleave awake bodies, equal-island sleepers, and one sleeper without an island.
			auto& gpu = SharedTestGpu();
			auto shape = collision::ShapeSphere(0.5f);
			auto cache = ShapeCache{};
			auto body = RigidBody(&shape, m4x4::Translation(0, 0, 20), Inertia::Sphere(0.5f, 1));
			auto bodies = std::array<GpuRigidBody, 6>{};
			bodies.fill(PackDynamics(body, cache.GetOrAdd(shape)));
			auto const islands = std::array{2, -1, 1, 2, -1, -1};
			for (int i = 0; i != isize(bodies); ++i)
			{
				// Bodies one and four remain awake in their original order.
				if (i != 1 && i != 4)
					bodies[i].state_flags |= ERigidBodyStateFlags_Sleeping;

				// Negative island IDs sort after every assigned sleeper.
				bodies[i].sleep.island_id = islands[i];
			}

			// A single two-substep frame owns both the body order and the sampling ranges.
			auto pipeline = GpuWorldContactPipeline(gpu, &SharedTestShaderCache());
			auto world = GpuWorldContacts(gpu, pipeline, FlatTerrain(), surface::SamplePolicy{});
			auto upload = [&]
			{
				// Do not reuse any upload range until the job has completed.
				world.Upload(gpu.m_job, cache, bodies, 2, DefaultCollisionLayer, DefaultCollisionMask);
				gpu.m_job.Run();
			};
			upload();
			auto const expected = std::array{1u, 4u, 2u, 0u, 3u, 5u};
			PR_EXPECT(std::ranges::equal(world.m_body_order, expected));
			auto const generation = world.m_plan_generation;
			bodies[1].collision_mask = 0;
			upload();
			PR_EXPECT(world.m_instances.size() == 5 && world.m_plan_generation == generation);

			// Re-enable just one body after retiring the shared variant.
			for (auto& item : bodies)
				item.collision_mask = 0;

			// The reactivated body must receive a fresh, valid plan.
			upload();
			PR_EXPECT(world.m_instances.empty() && world.m_planned.empty());
			bodies[4].collision_mask = DefaultCollisionMask;
			upload();
			PR_EXPECT(world.m_instances.size() == 1 && world.m_planned.size() == 1);
		}
	};

	// Verify the infinite cylindrical world boundary through the production GPU solver and transactional readback.
	PRUnitTestClass(CylindricalBoundaryTests)
	{
		// Adding a fine wall plan must not change terrain sample density or rebuild unchanged plans on later frames.
		PRUnitTestMethod(IndependentSamplingDensity, Extended)
		{
			auto& gpu = SharedTestGpu();
			auto shape = collision::ShapeSphere(0.5f);
			auto cache = ShapeCache{};
			auto index = cache.GetOrAdd(shape);
			auto body = RigidBody(&shape, m4x4::Translation(0, 0, 20), Inertia::Sphere(0.5f, 1));
			auto bodies = std::array{PackDynamics(body, index)};
			auto pipeline = GpuWorldContactPipeline(gpu, &SharedTestShaderCache());
			auto world = GpuWorldContacts(gpu, pipeline, FlatTerrain(), surface::SamplePolicy{}, CylindricalBoundaryConfig{});
			world.Upload(gpu.m_job, cache, bodies, 1, DefaultCollisionLayer, DefaultCollisionMask);
			gpu.m_job.Run();
			auto terrain_count = world.m_ranges[world.m_instances[0].m_plan[0]].m_sample_count;
			auto wall_count = world.m_ranges[world.m_instances[0].m_plan[1]].m_sample_count;
			PR_EXPECT(terrain_count == surface::BuildPlan(shape, surface::SampleRequest::Fixed(0.16f)).m_count);
			PR_EXPECT(wall_count == surface::BuildPlan(shape, surface::SampleRequest::Fixed(0.05f)).m_count);
			PR_EXPECT(terrain_count < wall_count);
			auto plans = world.m_plans.get();
			auto patches = world.m_patch_buffer.get();
			auto patch_data = world.m_patches.data();
			auto generation = world.m_plan_generation;

			// Only the dynamic instance stream changes on a frame where a shape transform was refreshed in place.
			shape.m_base.m_s2r = m4x4::Translation(0, 0, 0.1f);
			cache.RefreshTransform(shape.m_base);
			body.O2W(m4x4::Translation(10, 0, 20));
			bodies[0] = PackDynamics(body, index);
			world.Upload(gpu.m_job, cache, bodies, 1, DefaultCollisionLayer, DefaultCollisionMask);
			gpu.m_job.Run();
			PR_EXPECT(world.m_plans.get() == plans && world.m_patch_buffer.get() == patches && world.m_patches.data() == patch_data);
			PR_EXPECT(world.m_plan_generation == generation);

			// Appending a shape plans only the new slot and preserves both ranges of the existing instance.
			auto patch_count = world.m_patches.size();
			auto wall_range = world.m_instances[0].m_plan[1];
			auto other_shape = collision::ShapeSphere(0.25f);
			auto other_index = cache.GetOrAdd(other_shape);
			auto other_body = RigidBody(&other_shape, m4x4::Translation(-10, 0, 20), Inertia::Sphere(0.25f, 1));
			auto two_bodies = std::array{PackDynamics(body, index), PackDynamics(other_body, other_index)};
			world.Upload(gpu.m_job, cache, two_bodies, 1, DefaultCollisionLayer, DefaultCollisionMask);
			gpu.m_job.Run();
			PR_EXPECT(world.m_plan_generation == generation && world.m_instances[0].m_plan[1] == wall_range);
			PR_EXPECT(world.m_ranges[world.m_instances[0].m_plan[0]].m_sample_count == terrain_count && world.m_ranges[wall_range].m_sample_count == wall_count);
			PR_EXPECT(world.m_ranges[world.m_instances[1].m_plan[0]].m_begin >= patch_count);
			PR_EXPECT(world.m_ranges[world.m_instances[1].m_plan[0]].m_sample_count == surface::BuildPlan(other_shape, surface::SampleRequest::Fixed(0.16f)).m_count);
			PR_EXPECT(world.m_ranges[world.m_instances[1].m_plan[1]].m_sample_count == surface::BuildPlan(other_shape, surface::SampleRequest::Fixed(0.05f)).m_count);

			// A terrain-only source replans against the same cache from scratch.
			auto terrain_only = GpuWorldContacts(gpu, pipeline, FlatTerrain(), surface::SamplePolicy{});
			terrain_only.Upload(gpu.m_job, cache, bodies, 1, DefaultCollisionLayer, DefaultCollisionMask);
			gpu.m_job.Run();
			PR_EXPECT(terrain_only.m_ranges[terrain_only.m_instances[0].m_plan[0]].m_sample_count == terrain_count);
			log_stream() << std::format("Cylinder density 1m sphere: terrain_spacing=0.16 samples={} wall_spacing=0.05 samples={}; cache reused\n", terrain_count, wall_count);
		}

		// A boundary-only world must not apply the terrain mode's batching or dispatch limits, because the terrain mode is never dispatched.
		PRUnitTestMethod(BoundaryOnlyIgnoresTerrainLimits, Extended)
		{
			// A 25 m cube at the wall's 0.05 m spacing has more sample chunks than one terrain dispatch can launch, but fits the cylinder mode.
			auto& gpu = SharedTestGpu();
			auto shape = collision::ShapeBox(v4{25, 25, 25, 0});
			auto cache = ShapeCache{};
			auto index = cache.GetOrAdd(shape);
			auto body = RigidBody(&shape, m4x4::Translation(0, 0, 20), Inertia::Sphere(12.5f, 1));
			auto bodies = std::array{PackDynamics(body, index)};
			auto pipeline = GpuWorldContactPipeline(gpu, &SharedTestShaderCache());
			auto world = GpuWorldContacts(gpu, pipeline, std::nullopt, surface::SamplePolicy{}, CylindricalBoundaryConfig{});
			world.Upload(gpu.m_job, cache, bodies, 1, DefaultCollisionLayer, DefaultCollisionMask);
			gpu.m_job.Run();
			auto const samples = world.m_ranges[world.m_instances[0].m_plan[1]].m_sample_count;
			log_stream() << std::format("Boundary-only 25m cube: wall samples={}\n", samples);
			PR_EXPECT(samples > 32767u * 64u && samples <= 65535u * 64u);
			PR_EXPECT(world.m_batches[0].empty());
			PR_EXPECT(world.m_batches[1].size() == 1);
		}

		// Contacts at several azimuths retain the exact radial normal and tangent-plane depth at large coordinates.
		PRUnitTestMethod(AzimuthNormalsDepthAndHeight, Extended)
		{
			auto& gpu = SharedTestGpu();
			auto engine = Engine(EngineConfig{.solver_iterations = 0, .push_out_iterations = 0, .selective_refresh_passes = 0}, &SharedTestShaderCache(), gpu, gpu.m_job.m_queue.get());
			auto config = CylindricalBoundaryConfig{.m_centre_x = 12, .m_centre_y = -7, .m_material_id = 7};
			engine.CylindricalBoundary(config);
			auto shape = collision::ShapeSphere(0.3f);
			shape.m_base.m_material_id = 3;
			auto body = RigidBody(&shape, m4x4::Identity(), Inertia::Sphere(0.3f, 1));
			auto bodies = std::array{&body};
			for (auto angle : {0.0, 0.7, 1.9, 3.5, 5.4})
			{
				// The height is deliberately far above any plausible visible rim.
				auto radial = v4(static_cast<float>(std::cos(angle)), static_cast<float>(std::sin(angle)), 0, 0);
				body.O2W(m4x4::Translation(v4(12, -7, 5000, 1) + radial * 3999.72f));
				body.VelocityWS(v4::Zero(), v4::Zero());
				auto count = 0;
				auto subscription = engine.Collisions += [&](Engine&, std::span<RbContact const> contacts)
				{
					for (auto const& contact : contacts)
					{
						auto a2w = InvertOrthonormal(contact.m_b2a);
						auto normal = -(a2w * contact.m_axis);
						auto sample = a2w * contact.Point() - normal * (0.5f * contact.m_depth);
						auto dx = double(sample.x) - config.m_centre_x;
						auto dy = double(sample.y) - config.m_centre_y;
						auto distance = std::hypot(dx, dy);
						auto expected = v4(static_cast<float>(-dx / distance), static_cast<float>(-dy / distance), 0, 0);
						PR_EXPECT(Length(normal - expected) < 1e-4f);
						PR_EXPECT(std::abs(contact.m_depth - (distance - config.m_radius)) < 0.002);
						PR_EXPECT(Dot(normal, radial) < -0.999f);
						PR_EXPECT(contact.m_mat_idA == 3 && contact.m_mat_idB == 7);
						++count;
					}
				};
				engine.Step(0.00001f, bodies);
				PR_EXPECT(count > 0);
				PR_EXPECT(engine.LastStepProfile().m_terrain_gpu_ms == 0);
			}
		}

		// Capsules, thin lines, triangles, polytopes and points use physical leaf samples rather than a sphere-only collision path.
		PRUnitTestMethod(PrimitiveLeafContacts, Extended)
		{
			auto capsule = collision::ShapeLine(0.6f, 0.12f);
			auto thin = collision::ShapeLine(0.6f);
			auto point = collision::ShapeSphere(0);
			auto triangle = collision::ShapeTriangle(v4(-0.3f, -0.2f, 0, 1), v4(0.3f, -0.2f, 0, 1), v4(0, 0.3f, 0, 1));
			auto vertices = std::array{v4(-0.3f, -0.2f, -0.2f, 1), v4(0.3f, -0.2f, -0.2f, 1), v4(0, 0.3f, -0.2f, 1), v4(0, 0, 0.3f, 1)};
			auto poly = collision::BuildPolytopeFromPoints(vertices, m4x4::Identity(), 0, Shape::EFlags::None, 0);
			auto shapes = std::array<Shape const*, 5>{&capsule.m_base, &thin.m_base, &point.m_base, &triangle.m_base, &poly.as<collision::ShapePolytope>().m_base};
			auto& gpu = SharedTestGpu();
			auto engine = Engine(EngineConfig{.solver_iterations = 0, .push_out_iterations = 0, .selective_refresh_passes = 0}, &SharedTestShaderCache(), gpu, gpu.m_job.m_queue.get());
			engine.CylindricalBoundary(CylindricalBoundaryConfig{});
			for (auto shape : shapes)
			{
				// Place a rotated surface slightly across the wall without relying on its loose world bounding box.
				auto transform = m4x4::Transform(v4(0.4f, 0.3f, 0.2f, 0), v4(0, 0, 80, 1));
				auto plan = surface::BuildPlan(*shape, surface::SampleRequest::Fixed(0.05f));
				auto furthest = -std::numeric_limits<float>::max();
				for (uint32_t ordinal = 0; ordinal != plan.m_count; ++ordinal)
					furthest = std::max(furthest, (transform * shape->m_s2r * surface::EmitSurfaceSample(plan, ordinal).m_pos_local).x);

				// The unchanged solver output preserves contact geometry for the independent normal/depth checks.
				transform.pos.x = 4000 - furthest + 0.01f;
				auto body = RigidBody(shape, transform, Inertia::Sphere(1, 1));
				auto bodies = std::array{&body};
				auto count = 0;
				auto subscription = engine.Collisions += [&](Engine&, std::span<RbContact const> contacts)
				{
					for (auto const& contact : contacts)
					{
						auto normal = -(InvertOrthonormal(contact.m_b2a) * contact.m_axis);
						PR_EXPECT(normal.x < -0.999f);
						PR_EXPECT(contact.m_depth > 0 && contact.m_depth < 0.03f);
						++count;
					}
				};
				engine.Step(0.00001f, bodies);
				PR_EXPECT(count > 0);
				engine.ResetCaches();
			}
		}

		// Sustained radial forcing cannot escape; tangent motion and vertical freefall remain physical solver responses.
		PRUnitTestMethod(RadialContainmentSlidingAndFreefall, Extended)
		{
			auto& gpu = SharedTestGpu();
			auto engine = Engine({}, &SharedTestShaderCache(), gpu, gpu.m_job.m_queue.get());
			engine.CylindricalBoundary(CylindricalBoundaryConfig{});
			engine.Material(Material{.m_friction_static = 0, .m_elasticity_norm = 0});
			auto shape = collision::ShapeSphere(0.3f);
			auto body = RigidBody(&shape, m4x4::Translation(3999.65f, 0, 100), Inertia::Sphere(0.3f, 1));
			body.VelocityWS(v4::Zero(), v4(1, 1, -100, 0));
			auto bodies = std::array{&body};
			auto peak = 0.0;
			for (int frame = 0; frame != 120; ++frame)
			{
				body.GravityWS(v4(5, 0, -9.81f, 0));
				engine.Step(Engine::StepInput{.m_bodies = bodies, .m_elapsed_seconds = 1.0f / 60, .m_substep_count = 4});
				auto depth = std::hypot(double(body.O2W().pos.x), double(body.O2W().pos.y)) + 0.3 - 4000;
				peak = std::max(peak, depth);
				PR_EXPECT(depth < 0.01);
			}
			log_stream() << std::format("Cylinder radius=4000 spacing=0.05 peak_sphere_penetration={:.9f} tangent={:.6f} z={:.6f}\n", peak, body.O2W().pos.y, body.O2W().pos.z);
			PR_EXPECT(body.O2W().pos.y > 1);
			PR_EXPECT(body.O2W().pos.z < -90);
		}

		// A one-metre body approaching at 20 m/s stays within the centimetre-scale overlap gate under 240 Hz collision sampling.
		PRUnitTestMethod(FastOneMetreActor, Extended)
		{
			auto& gpu = SharedTestGpu();
			auto engine = Engine({}, &SharedTestShaderCache(), gpu, gpu.m_job.m_queue.get());
			engine.CylindricalBoundary(CylindricalBoundaryConfig{});
			engine.Material(Material{.m_friction_static = 0, .m_elasticity_norm = 0});
			auto shape = collision::ShapeSphere(0.5f);
			auto body = RigidBody(&shape, m4x4::Translation(3999.45f, 0, 20), Inertia::Sphere(0.5f, 1));
			body.VelocityWS(v4::Zero(), v4(20, 0, 0, 0));
			auto bodies = std::array{&body};
			auto peak = 0.0;
			for (int frame = 0; frame != 120; ++frame)
			{
				body.GravityWS(v4(5, 0, 0, 0));
				engine.Step(Engine::StepInput{.m_bodies = bodies, .m_elapsed_seconds = 1.0f / 240});
				auto depth = std::hypot(double(body.O2W().pos.x), double(body.O2W().pos.y)) + 0.5 - 4000;
				peak = std::max(peak, depth);
				PR_EXPECT(depth < 0.01);
			}
			log_stream() << std::format("Cylinder 1m actor speed=20m/s dt=1/240 peak_postsubstep_penetration={:.9f}\n", peak);
		}

		// Non-spherical leaves share both terrain and wall support.
		PRUnitTestMethod(BoxAndTerrain, Extended)
		{
			auto& gpu = SharedTestGpu();
			auto engine = Engine({}, &SharedTestShaderCache(), gpu, gpu.m_job.m_queue.get());
			engine.CylindricalBoundary(CylindricalBoundaryConfig{});
			engine.Terrain(FlatTerrain());
			engine.Material(Material{.m_friction_static = 0, .m_elasticity_norm = 0});
			auto box = collision::ShapeBox(v4(1, 1, 1, 0));
			auto body = RigidBody(&box, m4x4::Translation(3999.48f, 0, 0.51f), Inertia::Box(v4(0.5f, 0.5f, 0.5f, 0), 1));
			auto bodies = std::array{&body};
			auto wall = false, ground = false;
			auto peak = 0.0;
			auto subscription = engine.Collisions += [&](Engine&, std::span<RbContact const> contacts)
			{
				for (auto const& contact : contacts)
				{
					auto normal = -(InvertOrthonormal(contact.m_b2a) * contact.m_axis);
					wall |= normal.x < -0.9f;
					ground |= normal.z > 0.9f;
				}
			};
			for (int frame = 0; frame != 90; ++frame)
			{
				body.GravityWS(v4(3, 0, -9.81f, 0));
				engine.Step(Engine::StepInput{.m_bodies = bodies, .m_elapsed_seconds = 1.0f / 60, .m_substep_count = 4});
				auto depth = RadialExtent(box, body.O2W()) - 4000;
				peak = std::max(peak, depth);
				PR_EXPECT(depth < 0.01);
				PR_EXPECT(body.O2W().pos.z > 0.46f);
			}
			PR_EXPECT(wall && ground);
			PR_EXPECT(engine.LastStepProfile().m_terrain_gpu_ms > 0);
			log_stream() << std::format("Cylinder 1m box simultaneous terrain+wall max_physical_surface_penetration={:.9f}\n", peak);
		}

		// Terrain exclusion volumes remove the ground under a body, while bodies elsewhere stay supported.
		PRUnitTestMethod(TerrainExclusionLetsBodiesFallThrough, Extended)
		{
			// Two boxes rest on flat terrain. A terrain exclusion sphere removes the ground under the second, so it gets no terrain contact.
			auto& gpu = SharedTestGpu();
			auto engine = Engine({}, &SharedTestShaderCache(), gpu, gpu.m_job.m_queue.get());
			engine.Terrain(FlatTerrain());
			auto const hole = geometry::ExclusionVolume{.m_shape = geometry::EExclusionShape::Sphere, .m_mask = terrain::shared::ExclusionMaskTerrain, .m_position = {10, 0, 0}, .m_radius = 4};
			engine.TerrainExclusions(std::span{&hole, 1});
			engine.Material(Material{.m_elasticity_norm = 0});
			auto box = collision::ShapeBox(v4(1, 1, 1, 0));
			auto supported = RigidBody(&box, m4x4::Translation(0, 0, 0.5f), Inertia::Box(v4(0.5f, 0.5f, 0.5f, 0), 1));
			auto falling = RigidBody(&box, m4x4::Translation(10, 0, 0.5f), Inertia::Box(v4(0.5f, 0.5f, 0.5f, 0), 1));
			auto bodies = std::array{&supported, &falling};
			for (int frame = 0; frame != 30; ++frame)
			{
				// Gravity is reapplied each frame as the other world-contact tests do.
				supported.GravityWS(v4(0, 0, -9.81f, 0));
				falling.GravityWS(v4(0, 0, -9.81f, 0));
				engine.Step(Engine::StepInput{.m_bodies = bodies, .m_elapsed_seconds = 1.0f / 60, .m_substep_count = 4});
			}

			// Half a second of free fall drops about 1.2 m; the supported box stays on the ground.
			PR_EXPECT(supported.O2W().pos.z > 0.45f);
			PR_EXPECT(falling.O2W().pos.z < -0.5f);
		}

		// Transformed compound leaves and articulation proxies reach the same world-contact solver endpoint.
		PRUnitTestMethod(CompoundAndArticulation, Extended)
		{
			auto builder = ShapeBuilder{};
			builder.AddShape(collision::ShapeBox(v4(0.4f, 0.4f, 0.4f, 0), m4x4::Translation(-0.5f, 0, 0)));
			builder.AddShape(collision::ShapeSphere(0.2f, m4x4::Translation(0.5f, 0, 0)));
			auto storage = byte_data<16>{};
			auto mass = MassProperties{};
			auto centre = v4{};
			auto shape = builder.BuildShape(storage, mass, centre);
			auto& gpu = SharedTestGpu();
			auto engine = Engine({}, &SharedTestShaderCache(), gpu, gpu.m_job.m_queue.get());
			engine.CylindricalBoundary(CylindricalBoundaryConfig{});
			engine.Material(Material{.m_friction_static = 0, .m_elasticity_norm = 0});
			auto body = RigidBody(shape, m4x4::Translation(3999.05f, 0, 20), Inertia::Sphere(1, 1));
			auto bodies = std::array{&body};
			auto contact_count = 0;
			auto peak = 0.0;
			auto subscription = engine.Collisions += [&](Engine&, std::span<RbContact const> contacts)
			{
				contact_count += isize(contacts);
			};
			for (int frame = 0; frame != 60; ++frame)
			{
				body.GravityWS(v4(5, 0, 0, 0));
				engine.Step(Engine::StepInput{.m_bodies = bodies, .m_elapsed_seconds = 1.0f / 60, .m_substep_count = 4});
				auto depth = RadialExtent(*shape, body.O2W()) - 4000;
				peak = std::max(peak, depth);
				PR_EXPECT(depth < 0.01);
			}
			PR_EXPECT(contact_count > 0);
			log_stream() << std::format("Cylinder compound max_physical_surface_penetration={:.9f}\n", peak);

			// A floating articulation link has the same radial restriction without becoming a caller-owned rigid body.
			auto sphere = collision::ShapeSphere(0.3f);
			auto articulation_builder = ArticulationBuilder{};
			auto root = articulation_builder.AddFloatingRoot(ArticulationLinkDesc{.m_inertia = Inertia::Sphere(0.3f, 1), .m_shape = &sphere.m_base}, m4x4::Translation(3999.65f, 0, 20));
			auto articulation = articulation_builder.Build();
			auto articulations = std::array{&articulation};
			for (int frame = 0; frame != 60; ++frame)
			{
				articulation.GravityWS(root, v4(5, 0, 0, 0));
				engine.Step(Engine::StepInput{.m_articulations = articulations, .m_elapsed_seconds = 1.0f / 60, .m_substep_count = 4});
				PR_EXPECT(articulation.LinkToWorld(root).pos.x < 3999.75f);
			}
		}

		// Unchanged support stays asleep; explicit motion and source removal wake it without retaining a static endpoint.
		PRUnitTestMethod(SleepWakeAndCapacity, Extended)
		{
			auto& gpu = SharedTestGpu();
			auto engine = Engine({}, &SharedTestShaderCache(), gpu, gpu.m_job.m_queue.get());
			engine.CylindricalBoundary(CylindricalBoundaryConfig{});
			auto shape = collision::ShapeSphere(0.3f);
			auto body = RigidBody(&shape, m4x4::Translation(3999.7f, 0, 50), Inertia::Sphere(0.3f, 1));
			auto bodies = std::array{&body};
			engine.Step(0.001f, bodies);
			body.Sleep();
			engine.UpdateSleepIslands(bodies);
			auto before = body.O2W();
			for (int frame = 0; frame != 30; ++frame)
			{
				engine.Step(1.0f / 240, bodies);
				PR_EXPECT(body.Sleeping());
				PR_EXPECT(All(body.O2W() == before));
			}

			// An ordinary tangential impact must disturb the island while the wall still supplies radial support.
			auto impactor = RigidBody(&shape, m4x4::Translation(3999.7f, -0.599f, 50), Inertia::Sphere(0.3f, 1));
			impactor.VelocityWS(v4::Zero(), v4(0, 2, 0, 0));
			auto impact_bodies = std::array{&body, &impactor};
			engine.Step(1.0f / 240, impact_bodies);
			PR_EXPECT(!body.Sleeping());
			PR_EXPECT(body.VelocityWS().lin.y > 0.25f);

			// Direct motion and removal are also meaningful wake requests.
			body.VelocityWS(v4::Zero(), v4(-1, 0, 0, 0));
			engine.Step(1.0f / 240, bodies);
			PR_EXPECT(!body.Sleeping());
			body.Sleep();
			engine.CylindricalBoundary(std::nullopt);
			engine.Step(1.0f / 240, bodies);
			PR_EXPECT(!body.Sleeping());

			// Contact overflow cannot partially publish the body's wall response.
			auto box = collision::ShapeBox(v4(0.6f, 0.6f, 0.6f, 0));
			auto crowded = RigidBody(&box, m4x4::Translation(3999.72f, 0, 50), Inertia::Sphere(1, 1));
			auto crowded_bodies = std::array{&crowded};
			auto limited = Engine(EngineConfig{.max_collision_pairs = 1}, &SharedTestShaderCache(), gpu, gpu.m_job.m_queue.get());
			limited.CylindricalBoundary(CylindricalBoundaryConfig{});
			before = crowded.O2W();
			PR_THROWS(limited.Step(0.00001f, crowded_bodies), std::runtime_error);
			PR_EXPECT(All(crowded.O2W() == before));
		}

		// Invalid source geometry and mutations during pending work fail at the source/lifetime boundary.
		PRUnitTestMethod(ValidationAndAtomicFailure, Extended)
		{
			auto& gpu = SharedTestGpu();
			auto engine = Engine({}, &SharedTestShaderCache(), gpu, gpu.m_job.m_queue.get());
			engine.CylindricalBoundary(CylindricalBoundaryConfig{});
			auto invalid = CylindricalBoundaryConfig{};
			invalid.m_radius = std::numeric_limits<double>::infinity();
			PR_THROWS(engine.CylindricalBoundary(invalid), std::runtime_error);
			invalid = {};
			invalid.m_min_spacing = 0;
			PR_THROWS(engine.CylindricalBoundary(invalid), std::runtime_error);
			auto shape = collision::ShapeSphere(0.3f);
			auto body = RigidBody(&shape, m4x4::Translation(3999.6f, 0, 1000), Inertia::Sphere(0.3f, 1));
			auto bodies = std::array{&body};
			engine.BeginStep(0.001f, bodies);
			PR_THROWS(engine.CylindricalBoundary(std::nullopt), std::runtime_error);
			engine.CompleteStep();

			// Removal must leave no retained wall endpoint or contacts.
			engine.CylindricalBoundary(std::nullopt);
			engine.Step(0.001f, bodies);
			PR_EXPECT(engine.LastCollisionStats().LastContactCount() == 0);
		}
	};

	// Contact geometry depends on the current pose, without speed, spin, timestep or overlap cutoffs.
	PRUnitTestClass(CylindricalBoundaryDiscreteTests)
	{
		// Fast translation and rolling far from the wall must keep their physical momentum.
		PRUnitTestMethod(DistantFastRolling, Extended)
		{
			auto& gpu = SharedTestGpu();
			auto engine = Engine({}, &SharedTestShaderCache(), gpu, gpu.m_job.m_queue.get());
			engine.CylindricalBoundary(CylindricalBoundaryConfig{});
			auto shape = collision::ShapeSphere(0.5f);
			auto body = RigidBody(&shape, m4x4::Translation(60, 80, 10000), Inertia::Sphere(0.5f, 1));
			body.VelocityWS(v4(0, 200, 0, 0), v4(100, 0, 0, 0));
			auto bodies = std::array{&body};
			for (int frame = 0; frame != 120; ++frame)
			{
				engine.Step(Engine::StepInput{.m_bodies = bodies, .m_elapsed_seconds = 1.0f / 60, .m_substep_count = 4});
				PR_EXPECT(FEql(body.VelocityWS().lin.x, 100.0f));
				PR_EXPECT(FEql(body.VelocityWS().ang.y, 200.0f));
			}
			PR_EXPECT(body.O2W().pos.x > 259);
		}

		// Discrete wall contacts must stop outward motion even when one step crosses metres beyond the boundary.
		PRUnitTestMethod(FastWallResponse, Extended)
		{
			for (auto dt : {1.0f / 240, 1.0f / 60, 0.1f})
			{
				auto& gpu = SharedTestGpu();
				auto engine = Engine({}, &SharedTestShaderCache(), gpu, gpu.m_job.m_queue.get());
				engine.CylindricalBoundary(CylindricalBoundaryConfig{});
				engine.Material(Material{.m_friction_static = 0, .m_elasticity_norm = 0});
				auto shape = collision::ShapeSphere(0.5f);
				auto body = RigidBody(&shape, m4x4::Translation(3998, 0, 10000), Inertia::Sphere(0.5f, 1));
				body.VelocityWS(v4::Zero(), v4(480, 0, 0, 0));
				auto bodies = std::array{&body};
				engine.Step(dt, bodies);
				PR_EXPECT(engine.LastCollisionStats().LastContactCount() > 0);
				PR_EXPECT(body.VelocityWS().lin.x < 1);

				// Resolve residual overlap through normal solver steps, not a caller-applied pose correction.
				for (int frame = 0; frame != 60; ++frame)
					engine.Step(dt, bodies);

				auto extent = RadialExtent(shape, body.O2W());
				PR_EXPECT(extent <= 4000.01);
				log_stream() << std::format("Discrete wall speed=480 dt={:g} final_extent={:g}\n", dt, extent);
			}
		}

		// Fast spin and deep placement remain geometric contacts rather than exceptional operating conditions.
		PRUnitTestMethod(DeepSpinningContactGeometry, Extended)
		{
			for (auto spin : {0.0f, 200.0f})
			{
				auto& gpu = SharedTestGpu();
				auto engine = Engine(EngineConfig{.solver_iterations = 0, .push_out_iterations = 0, .selective_refresh_passes = 0}, &SharedTestShaderCache(), gpu, gpu.m_job.m_queue.get());
				engine.CylindricalBoundary(CylindricalBoundaryConfig{});
				auto shape = collision::ShapeSphere(0.5f);
				auto body = RigidBody(&shape, m4x4::Translation(4005, 0, 10000), Inertia::Sphere(0.5f, 1));
				body.VelocityWS(v4(0, spin, 0, 0), v4::Zero());
				auto bodies = std::array{&body};
				auto peak_depth = 0.0f;
				auto subscription = engine.Collisions += [&](Engine&, std::span<RbContact const> contacts)
				{
					// Check generated geometry independently of any solver convergence policy.
					for (auto const& contact : contacts)
					{
						auto normal = -(InvertOrthonormal(contact.m_b2a) * contact.m_axis);
						PR_EXPECT(normal.x < -0.999f && std::abs(normal.z) < 0.0001f);
						peak_depth = std::max(peak_depth, contact.m_depth);
					}
				};
				engine.Step(0.1f, bodies);
				PR_EXPECT(peak_depth > 5.49f && peak_depth <= 5.501f);
				PR_EXPECT(IsFinite(body.O2W().pos) && IsFinite(body.VelocityWS().ang));
			}
		}

		// Radial distance must not overflow its float square-root seed for a representable distant contact.
		PRUnitTestMethod(LargeRadialContact, Extended)
		{
			auto& gpu = SharedTestGpu();
			auto engine = Engine(EngineConfig{.solver_iterations = 0, .push_out_iterations = 0, .selective_refresh_passes = 0}, &SharedTestShaderCache(), gpu, gpu.m_job.m_queue.get());
			engine.CylindricalBoundary(CylindricalBoundaryConfig{});
			auto shape = collision::ShapeSphere(0.5f);
			auto body = RigidBody(&shape, m4x4::Translation(1.0e20f, 0, 0), Inertia::Sphere(0.5f, 1));
			auto bodies = std::array{&body};
			auto observed = false;
			auto subscription = engine.Collisions += [&](Engine&, std::span<RbContact const> contacts)
			{
				for (auto const& contact : contacts)
				{
					PR_EXPECT(std::isfinite(contact.m_depth) && contact.m_depth > 9.9e19f);
					observed = true;
				}
			};
			engine.Step(0.01f, bodies);
			PR_EXPECT(observed);
		}

		// A full rotation with an interior endpoint has no discrete contact; intermediate crossings require CCD.
		PRUnitTestMethod(OffsetRotationUsesCurrentPose, Extended)
		{
			auto& gpu = SharedTestGpu();
			auto engine = Engine({}, &SharedTestShaderCache(), gpu, gpu.m_job.m_queue.get());
			engine.CylindricalBoundary(CylindricalBoundaryConfig{});
			auto shape = collision::ShapeSphere(0.5f, m4x4::Translation(-3, 0, 0));
			auto body = RigidBody(&shape, m4x4::Translation(3998, 0, 10000), Inertia::Sphere(0.5f, 1));
			body.VelocityWS(v4(0, 0, 240 * math::constants<float>::tau, 0), v4::Zero());
			auto bodies = std::array{&body};
			auto before = body.O2W();
			PR_EXPECT(RadialExtent(shape, before) < 4000);
			engine.Step(Engine::StepInput{.m_bodies = bodies, .m_elapsed_seconds = 1.0f / 240});
			PR_EXPECT(RadialExtent(shape, body.O2W()) < 4000);
			PR_EXPECT(engine.LastCollisionStats().LastContactCount() == 0);
		}
	};

	// Exercise real wall friction without restricting the spin it generates.
	PRUnitTestClass(CylindricalBoundaryFrictionTests)
	{
		// Wall friction may transfer fast vertical motion into rotation; finite solver output must continue to publish.
		PRUnitTestMethod(FrictionDrivenSurfaceMotion, Extended)
		{
			auto& gpu = SharedTestGpu();
			for (auto degrees : {0.0, 45.0, 90.0, 180.0, 270.0})
			{
				auto angle = degrees * math::constants<double>::tau / 360;
				auto radial = v4(static_cast<float>(std::cos(angle)), static_cast<float>(std::sin(angle)), 0, 0);
				auto tangent = v4(-radial.y, radial.x, 0, 0);
				auto shape = collision::ShapeSphere(0.5f);
				auto body = RigidBody(&shape, m4x4::Translation(v4(0, 0, 10000, 1) + 3998.5f * radial), Inertia::Sphere(0.5f, 1));
				body.VelocityWS(v4::Zero(), 20 * radial + 3 * tangent + v4(0, 0, -100, 0));
				auto engine = Engine({}, &SharedTestShaderCache(), gpu, gpu.m_job.m_queue.get());
				engine.Terrain(terrain::landscape::BaselineSurface(terrain::landscape::BaselineSurfaceConfig{.m_seed = 42}), surface::SamplePolicy::Fixed(0.16f));
				engine.CylindricalBoundary(CylindricalBoundaryConfig{});
				engine.Material(Material{.m_friction_static = 0.3f, .m_elasticity_norm = 0.05f, .m_elasticity_tang = 0, .m_elasticity_tors = 0, .m_density = 1});
				auto bodies = std::array{&body};
				auto peak = 0.0;
				auto peak_spin = 0.0f;
				for (int frame = 0; frame != 60; ++frame)
				{
					body.GravityWS(v4(0, 0, -9.81f, 0));
					engine.Step(Engine::StepInput{.m_bodies = bodies, .m_elapsed_seconds = 1.0f / 60, .m_substep_count = 4});
					PR_EXPECT(IsFinite(body.O2W().pos) && IsFinite(body.VelocityWS().lin) && IsFinite(body.VelocityWS().ang));
					peak = std::max(peak, RadialExtent(shape, body.O2W()) - 4000);
					peak_spin = std::max(peak_spin, Length(body.VelocityWS().ang));
					PR_EXPECT(peak < 0.01);
				}
				// The wall impact alone can spin the sphere by at most mu * m * (1 + e) * v_n * r / I, because friction is bounded by the normal impulse.
				// Expect friction to deliver most of that limit, which shows the wall converts the fast vertical slip into rotation.
				auto const impact_spin_limit = 0.3f * 1.0f * (1 + 0.05f) * 20 * 0.5f / (0.4f * 1.0f * 0.5f * 0.5f);
				log_stream() << std::format("Cylinder friction azimuth={:.0f} completed=60 peak_spin={:g} impact_spin_limit={:g} peak_overlap={:g} radial_speed={:g}\n", degrees, peak_spin, impact_spin_limit, peak, Dot(body.VelocityWS().lin, radial));
				PR_EXPECT(peak_spin > 0.9f * impact_spin_limit);
				PR_EXPECT(Dot(body.VelocityWS().lin, radial) < 1);
			}
		}
	};

	// Drift clamps may only limit how far integration moves a body toward a world surface. The impact itself must stay with the contact solver,
	// so bounce, tangential motion, friction and resting support must match the physical response, independently of the substep count.
	PRUnitTestClass(WorldDriftClampTests)
	{
		// Describes one approach toward a flat world surface with zero gravity.
		struct Approach
		{
			bool m_wall;       // True for the cylindrical wall, false for flat terrain
			int m_substeps;    // Internal substeps per 1/60 s frame
			float m_e;         // Normal elasticity
			float m_speed;     // Approach speed along the surface normal (m/s)
			float m_tangent;   // Speed along the surface (m/s)
		};

		// Measured outcome of an approach.
		struct Outcome
		{
			float m_rebound;   // Final speed away from the surface (m/s)
			float m_tangent;   // Final speed along the surface (m/s)
			float m_spin;      // Final angular speed (rad/s)
			double m_peak;     // Peak post-frame penetration (m)
		};

		// Fire a frictionless 0.5 m sphere at a surface from a 0.3 m gap and measure its free motion after the bounce.
		static Outcome Fire(Approach const& approach)
		{
			// Place the sphere so its normal axis points into the surface: +x for the wall at radius 4000, -z for terrain at height 0.
			auto& gpu = SharedTestGpu();
			auto engine = Engine({}, &SharedTestShaderCache(), gpu, gpu.m_job.m_queue.get());
			if (approach.m_wall)
				engine.CylindricalBoundary(CylindricalBoundaryConfig{});
			else
				engine.Terrain(FlatTerrain());

			engine.Material(Material{.m_friction_static = 0, .m_elasticity_norm = approach.m_e});
			auto const inward = approach.m_wall ? v4(1, 0, 0, 0) : v4(0, 0, -1, 0);
			auto const along = v4(0, 1, 0, 0);
			auto const start = approach.m_wall ? v4(4000 - 0.8f, 0, 20, 1) : v4(0, 0, 0.8f, 1);
			auto shape = collision::ShapeSphere(0.5f);
			auto body = RigidBody(&shape, m4x4::Translation(start), Inertia::Sphere(0.5f, 1));
			body.VelocityWS(v4::Zero(), approach.m_speed * inward + approach.m_tangent * along);
			auto bodies = std::array{&body};

			// Run long enough for the slowest case to hit and leave the surface, tracking the deepest post-frame overlap.
			auto outcome = Outcome{};
			for (int frame = 0; frame != 60; ++frame)
			{
				body.GravityWS(v4::Zero());
				engine.Step(Engine::StepInput{.m_bodies = bodies, .m_elapsed_seconds = 1.0f / 60, .m_substep_count = approach.m_substeps});
				auto const depth = approach.m_wall ? RadialExtent(shape, body.O2W()) - 4000 : 0.5 - double(body.O2W().pos.z);
				outcome.m_peak = std::max(outcome.m_peak, depth);
			}

			// Report the free motion after separation.
			auto const velocity = body.VelocityWS();
			outcome.m_rebound = -Dot(velocity.lin, inward);
			outcome.m_tangent = Dot(velocity.lin, along);
			outcome.m_spin = Length(velocity.ang);
			return outcome;
		}

		// Two substeps drift with clamps for most of each frame, while four substeps rarely need them, so matching outcomes show that clamping adds
		// no damping and suppresses no restitution. The wall rebound also matches the material elasticity, and penetration stays inside the centimetre gate.
		PRUnitTestMethod(RestitutionAndPenetration, Extended)
		{
			// Log every case before judging so one run reports the whole matrix.
			auto ok = true;
			for (auto wall : {false, true})
			{
				for (auto e : {0.5f, 1.0f})
				{
					for (auto speed : {5.0f, 20.0f})
					{
						// Compare the rebound ratios at two and four substeps with each other, and with the elasticity for the wall.
						auto const two = Fire(Approach{.m_wall = wall, .m_substeps = 2, .m_e = e, .m_speed = speed, .m_tangent = 0});
						auto const four = Fire(Approach{.m_wall = wall, .m_substeps = 4, .m_e = e, .m_speed = speed, .m_tangent = 0});
						auto const ratio2 = two.m_rebound / speed, ratio4 = four.m_rebound / speed;
						log_stream() << std::format("drift_clamp restitution wall={} e={:g} speed={:g} ratio2={:.5f} ratio4={:.5f} peak2={:.6f} peak4={:.6f}\n", int(wall), e, speed, ratio2, ratio4, two.m_peak, four.m_peak);
						ok &= (std::abs(ratio2 - ratio4) < 0.005f * ratio4);
						ok &= (!wall || std::abs(ratio2 - e) < 0.03f * e);
						ok &= (two.m_peak < 0.01 && four.m_peak < 0.01);
					}
				}
			}
			PR_EXPECT(ok);
		}

		// A frictionless glancing impact keeps its tangential speed, and its outcome does not depend on how much of each frame was clamped.
		PRUnitTestMethod(GrazingKeepsTangentialSpeed, Extended)
		{
			// Log every case before judging so one run reports the whole matrix.
			auto ok = true;
			for (auto wall : {false, true})
			{
				auto const two = Fire(Approach{.m_wall = wall, .m_substeps = 2, .m_e = 0.5f, .m_speed = 15, .m_tangent = 10});
				auto const four = Fire(Approach{.m_wall = wall, .m_substeps = 4, .m_e = 0.5f, .m_speed = 15, .m_tangent = 10});
				for (auto const& outcome : {two, four})
					log_stream() << std::format("drift_clamp grazing wall={} rebound={:.5f} tangent={:.5f} spin={:.5f} peak={:.6f}\n", int(wall), outcome.m_rebound, outcome.m_tangent, outcome.m_spin, outcome.m_peak);

				ok &= (std::abs(two.m_rebound - four.m_rebound) < 0.005f * four.m_rebound);
				ok &= (std::abs(two.m_spin - four.m_spin) < 0.005f * four.m_spin + 0.01f);
				ok &= (std::abs(two.m_tangent - 10) < 0.01f * 10 && std::abs(four.m_tangent - 10) < 0.01f * 10);
				ok &= (two.m_peak < 0.01 && four.m_peak < 0.01);
			}
			PR_EXPECT(ok);
		}

		// Boxes and spheres resting on terrain under gravity stay still at their support height, without jitter from clamps.
		PRUnitTestMethod(RestingContactsStayStill, Extended)
		{
			// Log every case before judging so one run reports the whole matrix.
			auto ok = true;
			for (auto substeps : {2, 4})
			{
				for (auto use_box : {false, true})
				{
					// Drop each body a short way so it lands, then settles.
					auto& gpu = SharedTestGpu();
					auto engine = Engine({}, &SharedTestShaderCache(), gpu, gpu.m_job.m_queue.get());
					engine.Terrain(FlatTerrain());
					engine.Material(Material{.m_friction_static = 0.5f, .m_elasticity_norm = 0});
					auto box = collision::ShapeBox(v4(1, 1, 1, 0));
					auto sphere = collision::ShapeSphere(0.5f);
					auto body = use_box
						? RigidBody(&box, m4x4::Translation(0, 0, 0.6f), Inertia::Box(v4(0.5f, 0.5f, 0.5f, 0), 1))
						: RigidBody(&sphere, m4x4::Translation(0, 0, 0.6f), Inertia::Sphere(0.5f, 1));
					auto bodies = std::array{&body};

					// After two seconds to settle, the body must hold still inside the centimetre penetration gate.
					auto peak_speed = 0.0f;
					auto low = 1e9f, high = -1e9f;
					for (int frame = 0; frame != 240; ++frame)
					{
						body.GravityWS(v4(0, 0, -9.81f, 0));
						engine.Step(Engine::StepInput{.m_bodies = bodies, .m_elapsed_seconds = 1.0f / 60, .m_substep_count = substeps});
						if (frame < 120)
							continue;

						peak_speed = std::max(peak_speed, Length(body.VelocityWS().lin));
						low = std::min(low, body.O2W().pos.z);
						high = std::max(high, body.O2W().pos.z);
					}
					log_stream() << std::format("drift_clamp resting substeps={} box={} z=[{:.6f},{:.6f}] peak_speed={:.6f}\n", substeps, int(use_box), low, high, peak_speed);
					ok &= (std::abs(low - 0.5f) < 0.01f && std::abs(high - 0.5f) < 0.01f);
					ok &= (high - low < 0.001f);
					ok &= (peak_speed < 0.05f);
				}
			}
			PR_EXPECT(ok);
		}

		// Friction stops a sliding box close to the Coulomb distance v^2 / (2 mu g) at two and four substeps, so clamping does not change friction.
		PRUnitTestMethod(FrictionSlideMatchesSubsteps, Extended)
		{
			// Log every case before judging so one run reports the whole matrix.
			auto ok = true;
			auto distances = std::array<float, 2>{};
			for (int i = 0; i != 2; ++i)
			{
				// Land the box at rest first, then launch it along the surface.
				auto const substeps = i == 0 ? 2 : 4;
				auto& gpu = SharedTestGpu();
				auto engine = Engine({}, &SharedTestShaderCache(), gpu, gpu.m_job.m_queue.get());
				engine.Terrain(FlatTerrain());
				engine.Material(Material{.m_friction_static = 0.3f, .m_elasticity_norm = 0});
				auto box = collision::ShapeBox(v4(1, 1, 1, 0));
				auto body = RigidBody(&box, m4x4::Translation(0, 0, 0.5f), Inertia::Box(v4(0.5f, 0.5f, 0.5f, 0), 1));
				auto bodies = std::array{&body};
				for (int frame = 0; frame != 30; ++frame)
				{
					body.GravityWS(v4(0, 0, -9.81f, 0));
					engine.Step(Engine::StepInput{.m_bodies = bodies, .m_elapsed_seconds = 1.0f / 60, .m_substep_count = substeps});
				}

				// Slide until friction stops the box.
				auto const x0 = body.O2W().pos.x;
				body.VelocityWS(v4::Zero(), v4(5, 0, 0, 0));
				for (int frame = 0; frame != 240; ++frame)
				{
					body.GravityWS(v4(0, 0, -9.81f, 0));
					engine.Step(Engine::StepInput{.m_bodies = bodies, .m_elapsed_seconds = 1.0f / 60, .m_substep_count = substeps});
				}
				distances[i] = body.O2W().pos.x - x0;
				log_stream() << std::format("drift_clamp friction substeps={} distance={:.5f} final_speed={:.6f} z={:.6f}\n", substeps, distances[i], Length(body.VelocityWS().lin), body.O2W().pos.z);
				ok &= (Length(body.VelocityWS().lin) < 0.05f);
			}
			// The material's friction is a bounded ratio r; the Coulomb cone slope is r / (1 - r).
			auto const mu = 0.3f / (1 - 0.3f);
			auto const coulomb = 5.0f * 5.0f / (2 * mu * 9.81f);
			ok &= (std::abs(distances[0] - coulomb) < 0.1f * coulomb && std::abs(distances[1] - coulomb) < 0.1f * coulomb);
			PR_EXPECT(ok);
		}
	};

	// Compare persistent resting support through ordinary collision and sampled terrain.
	PRUnitTestClass(TerrainSleepTests)
	{
		// A distant active body must not make unchanged static support wake an isolated sleeper.
		PRUnitTestMethod(IsolatedSleepingSupport, Extended)
		{
			auto retained = true;
			for (auto sampled : {false, true})
			{
				// Keep the engine active without disturbing the sleeping body's bounds.
				auto shape = collision::ShapeBox(v4(1, 1, 1, 0));
				auto ground_shape = collision::ShapeBox(v4(20, 20, 1, 0));
				auto body = RigidBody(&shape, m4x4::Translation(0, 0, 0.49f), Inertia::Box(v4(0.5f, 0.5f, 0.5f, 0), 1));
				auto distant = RigidBody(&shape, m4x4::Translation(100, 0, 10), Inertia::Sphere(1, 1));
				auto ground = RigidBody(&ground_shape, m4x4::Translation(0, 0, -0.5f), Inertia::Infinite());
				distant.NeverSleep(true);
				auto& gpu = SharedTestGpu();
				auto engine = Engine({}, &SharedTestShaderCache(), gpu, gpu.m_job.m_queue.get());
				if (sampled)
					engine.Terrain(FlatTerrain());

				// Consume the initial environment change, then initialise the caller-owned resting island.
				auto bodies = std::vector<RigidBody*>{&body, &distant};
				if (!sampled)
					bodies.push_back(&ground);

				// Initial source invalidation is not part of the resting-support check.
				engine.Step(0.00001f, bodies);
				body.O2W(m4x4::Translation(0, 0, 0.49f));
				body.Sleep();
				engine.UpdateSleepIslands(bodies);
				auto const before = body.O2W();
				auto sleeping_frames = 0;
				auto wakes = 0;
				auto was_sleeping = true;
				for (int frame = 0; frame != 120; ++frame)
				{
					body.GravityWS(v4(0, 0, -9.81f, 0));
					engine.Step(Engine::StepInput{.m_bodies = bodies, .m_elapsed_seconds = 1.0f / 60, .m_substep_count = 4});
					sleeping_frames += body.Sleeping();
					wakes += was_sleeping && !body.Sleeping();
					was_sleeping = body.Sleeping();
				}

				// Report the control and sampled outcomes before asserting so a failure retains both measurements.
				log_stream() << std::format("sleep_isolated sampled={} sleeping_frames={}/120 wakes={} displacement={:.8f}\n", static_cast<int>(sampled), sleeping_frames, wakes, Length(body.O2W().pos - before.pos));
				retained = retained && sleeping_frames == 120 && All(body.O2W() == before);
			}
			PR_EXPECT(retained);
		}

		// Matched small stacks report sustained sleep, transitions, velocity, and wall cost over one minute.
		PRUnitTestMethod(MatchedClumps, Extended)
		{
			auto sustained = true;
			for (auto sampled : {false, true})
			{
				// Use identical geometry, material, initial poses, and stepping for both support representations.
				auto shape = collision::ShapeBox(v4(0.4f, 0.4f, 0.4f, 0));
				auto ground_shape = collision::ShapeBox(v4(20, 20, 1, 0));
				auto ground = RigidBody(&ground_shape, m4x4::Translation(0, 0, -0.5f), Inertia::Infinite());
				auto distant = RigidBody(&shape, m4x4::Translation(100, 0, 10), Inertia::Sphere(1, 1));
				distant.NeverSleep(true);
				auto clump = std::vector<SleepObservedBody>{};
				clump.reserve(16);
				for (int i = 0; i != 16; ++i)
					clump.emplace_back(&shape, m4x4::Translation((i % 2) * 0.4f, ((i / 2) % 2) * 0.4f, 0.3f + (i / 4) * 0.4f), Inertia::Box(v4(0.2f, 0.2f, 0.2f, 0), 1));

				// A remote active body prevents the all-asleep early exit from masking repeated support work.
				auto bodies = std::vector<RigidBody*>{};
				for (auto& body : clump)
					bodies.push_back(&body);

				// Ground and remote active endpoints are excluded from clump statistics.
				bodies.push_back(&distant);
				if (!sampled)
					bodies.push_back(&ground);

				// Both support representations use the same solver settings and material.
				auto& gpu = SharedTestGpu();
				auto engine = Engine({}, &SharedTestShaderCache(), gpu, gpu.m_job.m_queue.get());
				engine.Material(Material{.m_friction_static = 0.3f, .m_elasticity_norm = 0.05f});
				if (sampled)
					engine.Terrain(FlatTerrain());

				// Measure every frame, retaining ten-second windows rather than isolated end snapshots.
				auto was_sleeping = std::array<bool, 16>{};
				auto previous_islands = std::array<int, 16>{};
				auto sleeps = 0, wakes = 0, island_changes = 0, sleeping_sum = 0, minimum_sleeping = 16;
				auto max_linear = 0.0f, max_angular = 0.0f;
				auto physics_ms = 0.0;
				for (int frame = 0; frame != 3600; ++frame)
				{
					for (auto& body : clump)
						body.GravityWS(v4(0, 0, -9.81f, 0));

					// Time stepping without including the subsequent state inspection.
					auto start = std::chrono::steady_clock::now();
					engine.Step(Engine::StepInput{.m_bodies = bodies, .m_elapsed_seconds = 1.0f / 60, .m_substep_count = 4});
					physics_ms += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
					auto sleeping = 0;
					for (int i = 0; i != 16; ++i)
					{
						auto const& body = clump[i];
						PR_EXPECT(IsFinite(body.O2W().pos) && body.O2W().pos.z > 0.15f);
						sleeping += body.Sleeping();
						sleeps += !was_sleeping[i] && body.Sleeping();
						wakes += was_sleeping[i] && !body.Sleeping();
						island_changes += previous_islands[i] != body.SleepIsland();
						was_sleeping[i] = body.Sleeping();
						previous_islands[i] = body.SleepIsland();
						max_linear = std::max(max_linear, Length(body.VelocityWS().lin));
						max_angular = std::max(max_angular, Length(body.VelocityWS().ang));
					}
					sleeping_sum += sleeping;
					minimum_sleeping = std::min(minimum_sleeping, sleeping);
					if ((frame + 1) % 600 != 0)
						continue;

					// Transition counts expose repeatedly waking stacks even when the last frame happens to be asleep.
					auto top_z_min = std::min({clump[12].O2W().pos.z, clump[13].O2W().pos.z, clump[14].O2W().pos.z, clump[15].O2W().pos.z});
					log_stream() << std::format("sleep_clump sampled={} seconds={} sleep_min={} sleep_mean={:.4f} sleep_final={} sleeps={} wakes={} island_changes={} lin_max={:.6f} ang_max={:.6f} top_z_min={:.6f} physics_mean_ms={:.4f}\n",
						static_cast<int>(sampled), (frame + 1) / 60, minimum_sleeping, sleeping_sum / 600.0, sleeping, sleeps, wakes, island_changes, max_linear, max_angular, top_z_min, physics_ms / 600);
					log_stream() << std::flush;
					if (frame == 3599)
						sustained = sustained && minimum_sleeping == 16 && wakes == 0;

					// Each report owns a disjoint interval, including transient maxima and wall time.
					sleeps = wakes = island_changes = sleeping_sum = 0;
					minimum_sleeping = 16;
					max_linear = max_angular = 0;
					physics_ms = 0;
				}

				// Sleeping after a collapsed stack is not a support regression pass.
				for (int i = 0; i != 16; ++i)
					PR_EXPECT(clump[i].O2W().pos.z >= 0.2f + (i / 4) * 0.4f - 0.08f);
			}
			PR_EXPECT(sustained);
		}

		// An impact must retain terrain support for the disturbed island and an explicit load must still wake it.
		PRUnitTestMethod(DisturbedSupportAndForceWake, Extended)
		{
			// Establish a sleeping box and keep the impactor out of its bounds until the island exists.
			auto shape = collision::ShapeBox(v4(1, 1, 1, 0));
			auto body = RigidBody(&shape, m4x4::Translation(0, 0, 0.49f), Inertia::Box(v4(0.5f, 0.5f, 0.5f, 0), 1));
			auto impactor = RigidBody(&shape, m4x4::Translation(5, 0, 0.5f), Inertia::Box(v4(0.5f, 0.5f, 0.5f, 0), 1));
			auto bodies = std::array{&body, &impactor};
			auto& gpu = SharedTestGpu();
			auto engine = Engine({}, &SharedTestShaderCache(), gpu, gpu.m_job.m_queue.get());
			engine.Terrain(FlatTerrain());
			engine.Step(0.00001f, bodies);
			body.O2W(m4x4::Translation(0, 0, 0.49f));
			body.Sleep();
			engine.UpdateSleepIslands(bodies);

			// Resolve the first impacting substep with the sleeper's ground contacts already present.
			auto support_contacts = 0;
			auto subscription = engine.Collisions += [&](Engine&, std::span<RbContact const> contacts)
			{
				for (auto const& contact : contacts)
					support_contacts += contact.m_objA == &body && (body.O2W() * contact.m_axis).z < -0.9f;
			};
			impactor.O2W(m4x4::Translation(0.99f, 0, 0.5f));
			impactor.VelocityWS(v4::Zero(), v4(-2, 0, 0, 0));
			engine.Step(1.0f / 240, bodies);
			log_stream() << std::format("sleep_impact support_contacts={} sleeping={} vx={:.6f} z={:.6f}\n", support_contacts, static_cast<int>(body.Sleeping()), body.VelocityWS().lin.x, body.O2W().pos.z);
			PR_EXPECT(support_contacts > 0 && !body.Sleeping() && body.VelocityWS().lin.x < -0.1f);
			PR_EXPECT(body.O2W().pos.z > 0.45f);

			// A caller-applied load bypasses sleep without weakening ordinary motion.
			body.Sleep();
			body.ApplyForceWS(v4(0, 0, 120, 0), v4::Zero());
			PR_EXPECT(!body.Sleeping());
			engine.Step(1.0f / 60, bodies);
			PR_EXPECT(body.VelocityWS().lin.z > 0.5f);
		}

		// Whole-tree sleep remains inert on terrain while a remote rigid body keeps the engine active.
		PRUnitTestMethod(SleepingArticulationSupport, Extended)
		{
			// Keep active rigid work separate from the sleeping tree.
			auto shape = collision::ShapeSphere(0.3f);
			auto builder = ArticulationBuilder{};
			auto root = builder.AddFloatingRoot(ArticulationLinkDesc{.m_inertia = Inertia::Sphere(0.3f, 1), .m_shape = &shape.m_base}, m4x4::Translation(0, 0, 0.29f));
			auto articulation = builder.Build();
			auto distant = RigidBody(&shape, m4x4::Translation(100, 0, 10), Inertia::Sphere(0.3f, 1));
			distant.NeverSleep(true);
			auto articulations = std::array{&articulation};
			auto bodies = std::array{&distant};
			auto& gpu = SharedTestGpu();
			auto engine = Engine({}, &SharedTestShaderCache(), gpu, gpu.m_job.m_queue.get());
			engine.Terrain(FlatTerrain());
			auto input = Engine::StepInput{.m_bodies = bodies, .m_articulations = articulations, .m_elapsed_seconds = 1.0f / 60, .m_substep_count = 4};
			engine.Step(input);
			articulation.Sleep();
			auto const before = articulation.LinkToWorld(root);

			// No terrain bias may change a sleeping tree's pose or restore link velocities.
			for (int frame = 0; frame != 120; ++frame)
			{
				engine.Step(input);
				PR_EXPECT(articulation.Sleeping());
				PR_EXPECT(All(articulation.LinkToWorld(root) == before));
			}
		}
	};

	// Verify shared surface coverage and terrain contacts through the engine's GPU path.
	PRUnitTestClass(TerrainCollisionTests)
	{
		// Terrain and wall sample counts must follow physical dimensions, including the curvature of an adaptively sampled primitive.
		PRUnitTestMethod(ScaledInstancesUsePhysicalSamplingDensity, Extended)
		{
			// Two sizes of one curved prototype share a single collision descriptor.
			auto shape = collision::ShapeSphere(0.5f);
			auto cache = ShapeCache{};
			auto const index = cache.GetOrAdd(shape);
			auto packed = std::vector<GpuRigidBody>{};
			for (auto scale : {0.5f, 8.0f})
			{
				// Neither pose nor inertia determines the requested density.
				auto body = RigidBody(&shape, m4x4::Identity(), Inertia::Sphere(1, 1), scale);
				packed.push_back(PackDynamics(body, index));
			}

			// Terrain uses a fixed physical spacing; the wall also accounts for the hull and counterpart curvature.
			auto& gpu = SharedTestGpu();
			auto pipeline = GpuWorldContactPipeline(gpu, &SharedTestShaderCache());
			auto boundary = CylindricalBoundaryConfig{.m_radius = 0.5f, .m_min_spacing = 0.05f, .m_max_spacing = 0.7f};
			auto world = GpuWorldContacts(gpu, pipeline, FlatTerrain(), surface::SamplePolicy{}, boundary);
			world.Upload(gpu.m_job, cache, packed, 1, DefaultCollisionLayer, DefaultCollisionMask);
			gpu.m_job.Run();
			PR_EXPECT(cache.m_shapes.size() == 1 && world.m_instances.size() == 2);
			for (auto const& leaf : world.m_instances)
			{
				// Build an independent, directly sized sphere: neither reference plan goes through an instance-scale conversion.
				auto sized = collision::ShapeSphere(0.5f * packed[leaf.m_body].shape_scale);
				auto const extent = surface::BodyExtent(sized);
				auto const fixed = surface::BuildPlan(sized, world.m_primary_policy.Request(extent));
				auto const adaptive = surface::BuildPlan(sized, boundary.Policy().Request(extent));
				PR_EXPECT(leaf.m_shape == s_cast<uint32_t>(index));
				PR_EXPECT(world.m_ranges[leaf.m_plan[0]].m_sample_count == fixed.m_count);
				PR_EXPECT(world.m_ranges[leaf.m_plan[1]].m_sample_count == adaptive.m_count);
			}

			// A nearly equal replacement scale rounds to the same grid in both modes. Keep both active and require one patch stream per lattice.
			auto replacement = RigidBody(&shape, m4x4::Identity(), Inertia::Sphere(1, 1), std::nextafter(8.0f, 9.0f));
			packed[0] = PackDynamics(replacement, index);
			world.Upload(gpu.m_job, cache, packed, 1, DefaultCollisionLayer, DefaultCollisionMask);
			gpu.m_job.Run();
			for (int mode = 0; mode != 2; ++mode)
			{
				// The old small variant must also have left the plan and block streams.
				auto const& lhs = world.m_ranges[world.m_instances[0].m_plan[mode]];
				auto const& rhs = world.m_ranges[world.m_instances[1].m_plan[mode]];
				PR_EXPECT(lhs.m_begin == rhs.m_begin && lhs.m_block_first == rhs.m_block_first);
			}
			PR_EXPECT(world.m_plan_cache.size() == 2 && world.m_patches.size() == 12);
		}

		// Retiring a few sampling variants must keep the other variants' resident streams instead of replanning every live variant.
		PRUnitTestMethod(RetiredVariantsDoNotReplanLiveVariants, Extended)
		{
			// Four sizes of one prototype give four sampling variants.
			auto shape = collision::ShapeSphere(0.5f);
			auto cache = ShapeCache{};
			auto const index = cache.GetOrAdd(shape);
			auto packed = std::vector<GpuRigidBody>{};
			for (auto scale : {1.0f, 2.0f, 4.0f, 8.0f})
			{
				// Each size is its own variant of the one packed shape.
				auto body = RigidBody(&shape, m4x4::Identity(), Inertia::Sphere(1, 1), scale);
				packed.push_back(PackDynamics(body, index));
			}
			auto& gpu = SharedTestGpu();
			auto pipeline = GpuWorldContactPipeline(gpu, &SharedTestShaderCache());
			auto world = GpuWorldContacts(gpu, pipeline, FlatTerrain(), surface::SamplePolicy{}, std::nullopt);
			world.Upload(gpu.m_job, cache, packed, 1, DefaultCollisionLayer, DefaultCollisionMask);
			gpu.m_job.Run();
			auto const generation = world.m_plan_generation;
			auto const patches = world.m_patches.size();
			auto const largest = world.m_ranges[world.m_instances[3].m_plan[0]];

			// One retirement among four variants leaves the streams and the survivors' ranges as they were.
			packed.erase(packed.begin());
			world.Upload(gpu.m_job, cache, packed, 1, DefaultCollisionLayer, DefaultCollisionMask);
			gpu.m_job.Run();
			auto const kept = world.m_ranges[world.m_instances[2].m_plan[0]];
			PR_EXPECT(world.m_plan_generation == generation && world.m_patches.size() == patches);
			PR_EXPECT(kept.m_begin == largest.m_begin && kept.m_sample_count == largest.m_sample_count);

			// Once the orphans are as many as the live variants, the streams are compacted to the live variants only.
			packed.erase(packed.begin());
			world.Upload(gpu.m_job, cache, packed, 1, DefaultCollisionLayer, DefaultCollisionMask);
			gpu.m_job.Run();
			PR_EXPECT(world.m_plan_generation == generation + 1 && world.m_patches.size() < patches && world.m_instances.size() == 2);
		}

		// A sampling variant and its cull boxes must follow the scaled primitive as well as its scaled offset.
		PRUnitTestMethod(ScaledLeafSamplesReachTerrain, Extended)
		{
			// The large box's bottom is 2 cm below the plane. At the same height the small box is completely clear.
			auto shape = collision::ShapeBox(v4{1, 1, 1, 0}, m4x4::Translation(0, 0, -0.5f));
			auto large = RigidBody(&shape, m4x4::Translation(0, 0, 1.98f), Inertia::Sphere(1, 1), 2);
			auto small_body = RigidBody(&shape, m4x4::Translation(5, 0, 1.98f), Inertia::Sphere(1, 1), 0.5f);
			auto bodies = std::array{&small_body, &large};
			auto& gpu = SharedTestGpu();
			auto engine = Engine(EngineConfig{.solver_iterations = 0, .push_out_iterations = 0, .selective_refresh_passes = 0}, &SharedTestShaderCache(), gpu, gpu.m_job.m_queue.get());
			engine.Terrain(FlatTerrain());

			// The exhaustive and block-culled paths must see the same physical sample heights.
			auto hits = 0;
			auto subscription = engine.Collisions += [&](Engine&, std::span<RbContact const> contacts)
			{
				// Only the large box can touch and every retained bottom sample has the same depth.
				for (auto const& contact : contacts)
				{
					// Observe narrow-phase geometry, not solver motion.
					PR_EXPECT(contact.m_objA == &large);
					PR_EXPECT(FEqlAbsolute(contact.m_depth, 0.02f, 1e-4f));
					++hits;
				}
			};
			for (bool cull : {false, true})
			{
				// Keep the plan and physical poses fixed while switching sample dispatches.
				auto config = engine.Config();
				config.terrain_block_culling = cull;
				engine.Config(config);
				hits = 0;
				engine.Step(0.00001f, bodies);
				PR_EXPECT(hits != 0);
			}
		}

		// Capsule samples cover the rounded surface with balanced area; thin lines retain both endpoints.
		PRUnitTestMethod(LineSurfaceCoverage, Extended)
		{
			auto line = collision::ShapeLine(2, 0.3f);
			auto plan = surface::BuildPlan(line);
			auto area = 0.0;
			auto normal_sum = v4::Zero();

			// Compare emitted positions with the swept segment and integrate their represented area and normals.
			for (uint32_t i = 0; i != plan.m_count; ++i)
			{
				auto const sample = surface::EmitSurfaceSample(plan, i);
				auto axis = v4(0, 0, std::clamp(sample.m_pos_local.z, -1.0f, 1.0f), 1);
				PR_EXPECT(FEqlAbsolute(Length(sample.m_pos_local - axis), 0.3f, 1e-5f));
				area += sample.m_darea;
				normal_sum += sample.m_normal_local * sample.m_darea;
			}

			// The capsule's cylinder and sphere contributions form a closed, balanced surface.
			PR_EXPECT(std::abs(area - math::constants<double>::tau * (0.3 * 2 + 2 * 0.3 * 0.3)) < 1e-4);
			PR_EXPECT(Length(normal_sum) < 1e-4f);

			// Thin geometry retains deterministic endpoint-inclusive coverage at the default spacing.
			auto thin = surface::BuildPlan(collision::ShapeLine(2));
			PR_EXPECT(thin.m_count == 14);
			PR_EXPECT(surface::EmitSurfaceSample(thin, 0).m_pos_local.z == -1);
			PR_EXPECT(surface::EmitSurfaceSample(thin, thin.m_count - 1).m_pos_local.z == 1);
		}

		// A capsule much thinner than the spacing still has a closed, rotationally balanced surface, so pressure on it is correct in any orientation.
		PRUnitTestMethod(CoarseCapsuleSurfaceIsBalanced, Extended)
		{
			auto line = collision::ShapeLine(0.25f, 0.02f);
			auto plan = surface::BuildPlan(line, surface::SampleRequest::Fixed(1.0f));
			auto normal_sum = v4::Zero();
			auto xx = 0.0f;
			auto yy = 0.0f;
			auto xy = 0.0f;

			// Integrate the normals and their side-on second moments.
			for (uint32_t i = 0; i != plan.m_count; ++i)
			{
				auto const sample = surface::EmitSurfaceSample(plan, i);
				auto const n = sample.m_normal_local;
				normal_sum += n * sample.m_darea;
				xx += n.x * n.x * sample.m_darea;
				yy += n.y * n.y * sample.m_darea;
				xy += n.x * n.y * sample.m_darea;
			}

			// Net normal area must vanish, and the moments must not prefer a sideways direction.
			PR_EXPECT(Length(normal_sum) < 1e-6f);
			PR_EXPECT(FEqlAbsolute(xx, yy, 1e-6f));
			PR_EXPECT(FEqlAbsolute(xy, 0.0f, 1e-6f));
		}

		// A falling box settles with its lower face at the independently known flat terrain height.
		PRUnitTestMethod(FlatBoxGpuRest, Extended)
		{
			auto shape = collision::ShapeBox(v4(1, 1, 1, 0));
			auto body = RigidBody(&shape, m4x4::Translation(0, 0, 1), Inertia::Box(v4(0.5f, 0.5f, 0.5f, 0), 1));
			auto& gpu = SharedTestGpu();
			auto engine = Engine({}, &SharedTestShaderCache(), gpu, gpu.m_job.m_queue.get());
			engine.Material(Material{.m_friction_static = 0.5f, .m_elasticity_norm = 0});
			engine.Terrain(FlatTerrain());
			auto bodies = std::array{&body};

			// Reapply gravity each frame and reject nonfinite or deeply penetrating trajectories.
			for (int i = 0; i != 240; ++i)
			{
				body.GravityWS(v4(0, 0, -9.81f, 0));
				engine.Step(1.0f / 120, bodies);
				PR_EXPECT(IsFinite(body.O2W().pos));
				PR_EXPECT(body.O2W().pos.z > 0.45f);
			}

			// Check resting height rather than only checking that the fall was arrested.
			log_stream() << std::format("Terrain flat box final z={:.8f}\n", body.O2W().pos.z);
			PR_EXPECT(std::abs(body.O2W().pos.z - 0.5f) < 0.02f);
		}

		// Every physical primitive and a transformed compound uses the same GPU stream and static endpoint.
		PRUnitTestMethod(AllShapeContactsAndTransforms, Extended)
		{
			auto box = collision::ShapeBox(v4(0.6f, 0.4f, 0.3f, 0));
			auto sphere = collision::ShapeSphere(0.3f);
			auto line = collision::ShapeLine(0.6f, 0.12f);
			auto thin = collision::ShapeLine(0.6f);
			auto point = collision::ShapeSphere(0);
			auto degenerate = collision::ShapeTriangle(v4(-0.3f, 0, 0, 1), v4(0.3f, 0, 0, 1), v4(0, 0, 0, 1));
			auto zero_line = collision::ShapeLine(0);
			auto triangle = collision::ShapeTriangle(v4(-0.3f, -0.2f, 0, 1), v4(0.3f, -0.2f, 0, 1), v4(0, 0.3f, 0, 1));
			auto vertices = std::array{v4(-0.3f, -0.2f, -0.2f, 1), v4(0.3f, -0.2f, -0.2f, 1), v4(0, 0.3f, -0.2f, 1), v4(0, 0, 0.3f, 1)};
			auto poly = collision::BuildPolytopeFromPoints(vertices, m4x4::Identity(), 0, Shape::EFlags::None, 0);

			// Use displaced leaves to expose missing or repeated child transforms.
			auto compound_builder = ShapeBuilder{};
			auto child = box;
			child.m_base.m_s2r = m4x4::Translation(-0.3f, 0.2f, 0.1f);
			compound_builder.AddShape(child);
			auto child_sphere = sphere;
			child_sphere.m_base.m_s2r = m4x4::Translation(0.4f, 0, 0);
			compound_builder.AddShape(child_sphere);
			auto compound_data = byte_data<16>{};
			auto mass = MassProperties{};
			auto centre = v4{};
			auto compound = compound_builder.BuildShape(compound_data, mass, centre);
			auto shapes = std::array<Shape const*, 10>{&box.m_base, &sphere.m_base, &line.m_base, &thin.m_base, &triangle.m_base, &poly.as<collision::ShapePolytope>().m_base, compound, &point.m_base, &degenerate.m_base, &zero_line.m_base};

			// Disable solver motion so contact geometry can be checked at the chosen pose.
			auto& gpu = SharedTestGpu();
			auto engine = Engine(EngineConfig{.solver_iterations = 0, .push_out_iterations = 0, .selective_refresh_passes = 0}, &SharedTestShaderCache(), gpu, gpu.m_job.m_queue.get());
			engine.Terrain(FlatTerrain());
			auto contact_count = 0;

			// Flat terrain must yield downward body-A normals and the intended shallow penetration.
			auto subscription = engine.Collisions += [&](Engine&, std::span<RbContact const> contacts)
			{
				for (auto const& contact : contacts)
				{
					++contact_count;
					auto const normal = contact.m_objA->O2W() * contact.m_axis;
					PR_EXPECT(normal.z < -0.999f);
					PR_EXPECT(contact.m_depth > 0 && contact.m_depth < 0.03f);
				}
			};

			// Place each rotated shape from its lowest shared surface sample, independent of its bounding box.
			for (auto shape : shapes)
			{
				auto transform = m4x4::Transform(v4(0.21f, 0.17f, 0.13f, 0), v4(2, 3, 0, 1));
				auto lower = std::numeric_limits<float>::max();

				// Measure leaf samples in world space using their stored shape-to-root transforms once.
				auto measure = [&](auto&& self, Shape const& primitive) -> void
				{
					switch (primitive.m_type)
					{
						case collision::EShape::Array:
						{
							auto const& array = shape_cast<collision::ShapeArray>(primitive);
							for (auto c = array.begin(); c != array.end(); c = collision::next(c))
								self(self, *c);
							break;
						}
						default:
						{
							auto const plan = surface::BuildPlan(primitive);
							for (uint32_t i = 0; i != plan.m_count; ++i)
								lower = std::min(lower, (transform * primitive.m_s2r * surface::EmitSurfaceSample(plan, i).m_pos_local).z);
							break;
						}
					}
				};

				// Advance a nearly stationary frame and require at least one terrain contact for every shape.
				measure(measure, *shape);
				transform.pos.z = -lower - 0.01f;
				auto body = RigidBody(shape, transform, Inertia::Sphere(0.3f, 1));
				auto bodies = std::array{&body};
				contact_count = 0;
				engine.Step(0.00001f, bodies);
				PR_EXPECT(contact_count != 0);
				log_stream() << std::format("Terrain primitive {} contacts={}\n", static_cast<int>(shape->m_type), contact_count);
				engine.ResetCaches();
			}
		}

		// Clearing an already absent source is cache maintenance, not an environmental change that wakes sleepers.
		PRUnitTestMethod(AbsentTerrainDoesNotWakeBodies, Extended)
		{
			auto shape = collision::ShapeSphere(0.3f);
			auto body = RigidBody(&shape, m4x4::Translation(0, 0, 3), Inertia::Sphere(0.3f, 1));
			auto& gpu = SharedTestGpu();
			auto engine = Engine({}, &SharedTestShaderCache(), gpu, gpu.m_job.m_queue.get());
			auto bodies = std::array{&body};

			// Clearing an absent source must preserve an already sleeping body's state.
			engine.Step(0.01f, bodies);
			body.Sleeping(true);
			engine.Terrain(std::nullopt);
			engine.Step(0.01f, bodies);
			PR_EXPECT(body.Sleeping());
			PR_EXPECT(body.O2W().pos.z == 3);

			// Irrelevant static geometry must not require a representable surface plan or lie in the terrain domain.
			auto huge = collision::ShapeBox(v4(1e6f, 1e6f, 1e6f, 0));
			auto ground = RigidBody(&huge, m4x4::Translation(1e7f, 0, 0), Inertia::Infinite());
			auto mixed = std::array{&body, &ground};
			engine.Terrain(FlatTerrain());
			engine.Step(0.01f, mixed);
			PR_EXPECT(engine.LastCollisionStats().LastContactCount() == 0);

			// The same shape must be validated once a mass change makes it participate.
			ground.SetMassProperties(Inertia::Sphere(1, 1));
			PR_THROWS(engine.Step(0.01f, mixed), std::runtime_error);
		}

		// With positional bias disabled, the physical impulse has a known angular response and energy loss.
		PRUnitTestMethod(ImpulseLeverArmAndCapacity, Extended)
		{
			auto point = collision::ShapeSphere(0, m4x4::Translation(0.2f, 0, 0));
			auto body = RigidBody(&point, m4x4::Identity(), Inertia::Sphere(1, 1));
			body.VelocityWS(v4::Zero(), v4(0, 0, -1, 0));
			auto& gpu = SharedTestGpu();
			auto engine = Engine(EngineConfig{.solver_iterations = 1, .push_out_iterations = 0, .velocity_baumgarte = 0, .selective_refresh_passes = 0}, &SharedTestShaderCache(), gpu, gpu.m_job.m_queue.get());
			engine.Material(Material{.m_friction_static = 0, .m_elasticity_norm = 0});
			engine.Terrain(FlatTerrain());
			auto bodies = std::array{&body};
			engine.Step(0.00001f, bodies);

			// Compare the off-centre impulse with the analytical effective mass and require non-increasing energy.
			auto const impulse = 1.0f / (1 + 0.2f * 0.2f / 0.4f);
			log_stream() << std::format("Terrain impulse vz={:.8f} wy={:.8f} expected_j={:.8f} energy={:.8f}\n", body.VelocityWS().lin.z, body.VelocityWS().ang.y, impulse, body.KineticEnergy());
			PR_EXPECT(std::abs(body.VelocityWS().lin.z - (-1 + impulse)) < 2e-4f);
			PR_EXPECT(std::abs(body.VelocityWS().ang.y + 0.2f * impulse / 0.4f) < 2e-4f);
			PR_EXPECT(body.KineticEnergy() <= 0.5f);
			PR_EXPECT(engine.LastStepProfile().m_terrain_gpu_ms > 0);

			// Overflow is an explicit rejected frame, not a partially published terrain manifold.
			auto box = collision::ShapeBox(v4(1, 1, 1, 0));
			auto crowded = RigidBody(&box, m4x4::Translation(0, 0, 0.4f), Inertia::Sphere(1, 1));
			auto before = crowded.O2W();
			auto limited = Engine(EngineConfig{.max_collision_pairs = 1}, &SharedTestShaderCache(), gpu, gpu.m_job.m_queue.get());
			limited.Terrain(FlatTerrain());
			auto limited_bodies = std::array{&crowded};
			PR_THROWS(limited.Step(0.00001f, limited_bodies), std::runtime_error);
			PR_EXPECT(FEqlAbsolute(crowded.O2W().pos, before.pos, 1e-7f));
		}

		// Leaves whose combined samples exceed the candidate budget are split into batches that reuse the candidate storage, and every batch
		// still resolves its own leaves.
		PRUnitTestMethod(CandidateBatchesResolveEveryLeaf, Extended)
		{
			// Identical large boxes far apart, so each needs the same terrain impulse and none touch each other.
			auto shape = collision::ShapeBox(v4(50, 50, 50, 0));
			auto boxes = std::vector<RigidBody>{};
			for (auto x : {-150.0f, -50.0f, 50.0f, 150.0f})
			{
				boxes.emplace_back(&shape, m4x4::Translation(x, 0, 24.995f), Inertia::Box(v4(25, 25, 25, 0), 1));
				boxes.back().VelocityWS(v4::Zero(), v4(0, 0, -1, 0));
			}

			// Confirm that this population forms several batches, with candidate offsets restarting in each one.
			auto& gpu = SharedTestGpu();
			auto cache = ShapeCache{};
			auto index = cache.GetOrAdd(shape);
			auto packed = std::vector<GpuRigidBody>{};
			for (auto const& box : boxes)
				packed.push_back(PackDynamics(box, index));

			auto pipeline = GpuWorldContactPipeline(gpu, &SharedTestShaderCache());
			auto world = GpuWorldContacts(gpu, pipeline, FlatTerrain(), surface::SamplePolicy{});
			world.Upload(gpu.m_job, cache, packed, 1, DefaultCollisionLayer, DefaultCollisionMask);
			gpu.m_job.Run();
			log_stream() << std::format("Candidate batches: samples_per_box={} batches={}\n", world.m_ranges[world.m_instances[0].m_plan[0]].m_sample_count, world.m_batches[0].size());
			PR_EXPECT(world.m_batches[0].size() > 1);
			for (auto const& batch : world.m_batches[0])
				PR_EXPECT(world.m_instances[batch.m_first].m_candidate_offset[0] == 0);

			// Step through the engine and require the same arresting impulse on every box, including those in later batches.
			auto engine = Engine(EngineConfig{.solver_iterations = 1, .push_out_iterations = 0, .velocity_baumgarte = 0, .selective_refresh_passes = 0}, &SharedTestShaderCache(), gpu, gpu.m_job.m_queue.get());
			engine.Material(Material{.m_friction_static = 0, .m_elasticity_norm = 0});
			engine.Terrain(FlatTerrain());
			auto bodies = std::vector<RigidBody*>{};
			for (auto& box : boxes)
				bodies.push_back(&box);

			engine.Step(0.00001f, bodies);
			for (auto const& box : boxes)
			{
				log_stream() << std::format("Candidate batches: box x={:.1f} vz={:.6f}\n", box.O2W().pos.x, box.VelocityWS().lin.z);
				PR_EXPECT(box.VelocityWS().lin.z > -0.1f);
				PR_EXPECT(std::abs(box.VelocityWS().lin.z - boxes[0].VelocityWS().lin.z) < 1e-4f);
			}
		}

		// Terrain and cylinder candidates are batched separately, so a mode with small plans is not split into the batches of a mode with large
		// ones, and every leaf's candidate slots start on a 64-sample block.
		PRUnitTestMethod(CandidateBatchesFollowEachModesPlans, Extended)
		{
			// Four separate boxes; the cylinder is sampled four times more coarsely than the terrain, so its plans are much smaller.
			auto shape = collision::ShapeBox(v4(2, 2, 2, 0));
			auto& gpu = SharedTestGpu();
			auto cache = ShapeCache{};
			auto index = cache.GetOrAdd(shape);
			auto packed = std::vector<GpuRigidBody>{};
			for (auto x : {-6.0f, -2.0f, 2.0f, 6.0f})
			{
				auto box = RigidBody(&shape, m4x4::Translation(x, 0, 0.995f), Inertia::Box(v4(1, 1, 1, 0), 1));
				packed.push_back(PackDynamics(box, index));
			}

			auto pipeline = GpuWorldContactPipeline(gpu, &SharedTestShaderCache());
			auto world = GpuWorldContacts(gpu, pipeline, FlatTerrain(), surface::SamplePolicy{}, CylindricalBoundaryConfig{.m_min_spacing = 4 * surface::DefaultSpacing, .m_max_spacing = 4 * surface::DefaultSpacing});
			world.Upload(gpu.m_job, cache, packed, 1, DefaultCollisionLayer, DefaultCollisionMask);
			gpu.m_job.Run();

			// Limit storage to one box's terrain slots. Each box then needs a terrain batch of its own, but all four cylinder plans fit in one.
			auto const terrain_slots = (world.m_ranges[world.m_instances[0].m_plan[0]].m_sample_count + 63) & ~63u;
			auto const boundary_slots = (world.m_ranges[world.m_instances[0].m_plan[1]].m_sample_count + 63) & ~63u;
			log_stream() << std::format("Per-mode batches: terrain_slots={} boundary_slots={}\n", terrain_slots, boundary_slots);
			PR_EXPECT(world.m_instances[0].m_plan[0] != world.m_instances[0].m_plan[1] && 4 * boundary_slots <= terrain_slots);
			world.m_candidate_budget = terrain_slots;
			world.Upload(gpu.m_job, cache, packed, 1, DefaultCollisionLayer, DefaultCollisionMask);
			gpu.m_job.Run();
			PR_EXPECT(world.m_batches[0].size() == 4);
			PR_EXPECT(world.m_batches[1].size() == 1);
			for (auto const& instance : world.m_instances)
				PR_EXPECT(instance.m_candidate_offset[0] % 64 == 0 && instance.m_candidate_offset[1] % 64 == 0);
		}

		// Opposite sides of a hollow retain independent normals, and penetrating depth is the local tangent-plane distance.
		PRUnitTestMethod(HollowNormalsAndDepth, Extended)
		{
			auto config = FlatTerrain().Config();
			config.m_regional_base = {0.8, 4, 1, 2, 0.5};
			auto source = terrain::landscape::BaselineSurface(config);
			auto centre = terrain::v2d{0, 0};
			auto best = std::numeric_limits<double>::max();

			// Locate a hollow with a coarse search, then refine its centre without relying on GPU contact results.
			for (int x = -16; x != 17; ++x)
				for (int y = -16; y != 17; ++y)
				{
					auto xy = terrain::v2d{x * 0.25, y * 0.25};
					auto h = source.Sample(xy).m_height;
					if (h < best)
					{
						centre = xy;
						best = h;
					}
				}
			for (auto step : {0.1, 0.025, 0.005, 0.001})
			{
				auto origin = centre;
				for (int x = -2; x != 3; ++x)
					for (int y = -2; y != 3; ++y)
					{
						auto xy = origin + terrain::v2d{x * step, y * step};
						auto h = source.Sample(xy).m_height;
						if (h < best)
						{
							centre = xy;
							best = h;
						}
					}
			}

			// Span both sides of the hollow with a shallowly penetrating box and disable solver motion.
			auto shape = collision::ShapeBox(v4(0.6f, 0.6f, 0.6f, 0));
			auto body = RigidBody(&shape, m4x4::Translation(static_cast<float>(centre.x), static_cast<float>(centre.y), static_cast<float>(best + 0.28)), Inertia::Sphere(0.3f, 1));
			auto& gpu = SharedTestGpu();
			auto engine = Engine(EngineConfig{.solver_iterations = 0, .push_out_iterations = 0, .selective_refresh_passes = 0}, &SharedTestShaderCache(), gpu, gpu.m_job.m_queue.get());
			engine.Terrain(source);
			auto min_x = 1.0f, max_x = -1.0f;
			auto count = 0;

			// Reconstruct each original sample from the contact midpoint and check the independent FP64 field.
			auto subscription = engine.Collisions += [&](Engine&, std::span<RbContact const> contacts)
			{
				for (auto const& contact : contacts)
				{
					auto a2w = InvertOrthonormal(contact.m_b2a);
					auto normal = -(a2w * contact.m_axis);
					auto sample = a2w * contact.Point() - normal * (0.5f * contact.m_depth);
					auto field = source.Sample({sample.x, sample.y});
					auto expected_normal = Normalise(v4(static_cast<float>(-field.m_gradient_xy.x), static_cast<float>(-field.m_gradient_xy.y), 1, 0));
					PR_EXPECT(Length(normal - expected_normal) < 1e-4f);
					PR_EXPECT(std::abs(contact.m_depth - (field.m_height - sample.z) * expected_normal.z) < 1e-4);
					min_x = std::min(min_x, normal.x);
					max_x = std::max(max_x, normal.x);
					++count;
				}
			};

			// Require simultaneous constraints from both horizontal slope directions.
			auto bodies = std::array{&body};
			engine.Step(0.00001f, bodies);
			log_stream() << std::format("Terrain hollow contacts={} normal_x=[{:.6f},{:.6f}]\n", count, min_x, max_x);
			PR_EXPECT(count >= 4 && min_x < -0.02f && max_x > 0.02f);
		}

		// Discrete substeps catch this bounded fast fall, while source changes respect pending frames and wake resting bodies.
		PRUnitTestMethod(SubstepsLifecycleAndFailures, Extended)
		{
			auto shape = collision::ShapeSphere(0.3f);
			auto body = RigidBody(&shape, m4x4::Translation(0, 0, 3), Inertia::Sphere(0.3f, 1));
			body.VelocityWS(v4::Zero(), v4(0, 0, -20, 0));
			auto& gpu = SharedTestGpu();
			auto engine = Engine({}, &SharedTestShaderCache(), gpu, gpu.m_job.m_queue.get());
			engine.Material(Material{.m_friction_static = 0.5f, .m_elasticity_norm = 0});
			engine.Terrain(FlatTerrain());
			auto bodies = std::array{&body};

			// Check a fast downward trajectory with eight discrete substeps per frame.
			for (int i = 0; i != 60; ++i)
			{
				body.GravityWS(v4(0, 0, -9.81f, 0));
				engine.Step(Engine::StepInput{.m_bodies = bodies, .m_elapsed_seconds = 1.0f / 60, .m_substep_count = 8});
				PR_EXPECT(body.O2W().pos.z > 0.27f);
			}
			PR_EXPECT(std::abs(body.O2W().pos.z - 0.3f) < 0.02f);

			// Source mutation is forbidden while a frame is pending, and invalid spacing is rejected.
			engine.BeginStep(0.001f, bodies);
			PR_THROWS(engine.Terrain(std::nullopt), std::runtime_error);
			engine.CompleteStep();
			PR_THROWS(engine.Terrain(FlatTerrain(), surface::SamplePolicy{.m_min_spacing = 0}), std::invalid_argument);

			// Removing resting support wakes the body on the next submitted frame.
			body.Sleeping(true);
			engine.Terrain(std::nullopt);
			auto z = body.O2W().pos.z;
			engine.Step(0.1f, bodies);
			PR_EXPECT(!body.Sleeping());

			// Gravity persists, so the woken body falls without the caller supplying it again.
			engine.Step(0.1f, bodies);
			PR_EXPECT(body.O2W().pos.z < z - 0.01f);

			// Above-terrain rejection must still validate the horizontal query domain.
			engine.Terrain(FlatTerrain());
			body.O2W(m4x4::Translation(0, 0, 500));
			engine.Step(0.00001f, bodies);
			PR_EXPECT(engine.LastCollisionStats().LastContactCount() == 0);
			body.O2W(m4x4::Translation(2.0e6f, 0, 500));
			auto rejected = false;
			try
			{
				engine.Step(0.00001f, bodies);
			}
			catch (std::runtime_error const& error)
			{
				auto message = std::string_view(error.what());
				PR_EXPECT(message.find("configured terrain query domain") != std::string_view::npos);
				PR_EXPECT(message.find("body=0") != std::string_view::npos);
				rejected = true;
			}
			PR_EXPECT(rejected);
		}

		// A moving articulation link reaches the same terrain pass and its existing coupled solver.
		PRUnitTestMethod(ArticulationTerrainContact, Extended)
		{
			auto shape = collision::ShapeSphere(0.3f);
			auto builder = ArticulationBuilder{};
			auto root = builder.AddFloatingRoot(ArticulationLinkDesc{.m_inertia = Inertia::Sphere(0.3f, 1), .m_shape = &shape.m_base}, m4x4::Translation(0, 0, 0.5f));
			auto articulation = builder.Build();
			auto articulations = std::array{&articulation};
			auto& gpu = SharedTestGpu();
			auto engine = Engine({}, &SharedTestShaderCache(), gpu, gpu.m_job.m_queue.get());
			engine.Material(Material{.m_friction_static = 0.5f, .m_elasticity_norm = 0});
			engine.Terrain(FlatTerrain());

			// Exercise terrain contact through the floating link's existing coupled solver.
			for (int i = 0; i != 120; ++i)
			{
				articulation.GravityWS(root, v4(0, 0, -9.81f, 0));
				engine.Step(Engine::StepInput{.m_articulations = articulations, .m_elapsed_seconds = 1.0f / 120});
				PR_EXPECT(articulation.LinkToWorld(root).pos.z > 0.27f);
			}

			// The spherical link settles one radius above the reference plane.
			log_stream() << std::format("Terrain articulation final z={:.8f}\n", articulation.LinkToWorld(root).pos.z);
			PR_EXPECT(std::abs(articulation.LinkToWorld(root).pos.z - 0.3f) < 0.02f);
		}
	};

	// Review regressions for primitive-plan reuse, page indices, and the exhaustive dispatch domain.
	PRUnitTestClass(WorldContactReviewTests)
	{
		// Fixed requests share a cached plan even when body extent and counterpart curvature differ.
		PRUnitTestMethod(FixedRequestsSharePlans, Extended)
		{
			// Use a single leaf with requests derived from differently sized bodies.
			auto& gpu = SharedTestGpu();
			auto pipeline = GpuWorldContactPipeline(gpu, &SharedTestShaderCache());
			auto world = GpuWorldContacts(gpu, pipeline, FlatTerrain(), surface::SamplePolicy{});
			auto shape = collision::ShapeSphere(0.5f);
			auto policy = surface::SamplePolicy{};
			auto const& small_plan = world.PlanFor(shape, policy.Request(1));
			policy.m_finest_detail = 0.1f;
			auto const& large_plan = world.PlanFor(shape, policy.Request(100));
			PR_EXPECT(&small_plan == &large_plan && world.m_plan_cache.size() == 1);
			PR_EXPECT(small_plan.m_plan.m_count == surface::BuildPlan(shape, surface::SampleRequest::Fixed(policy.m_min_spacing)).m_count);

			// A clamped adaptive request shares the fixed lattice; a larger tolerance that changes the lattice needs another plan.
			policy.m_max_spacing = 1.0f;
			auto const& adaptive_small = world.PlanFor(shape, policy.Request(1));
			auto const& adaptive_large = world.PlanFor(shape, policy.Request(100));
			PR_EXPECT(&adaptive_small == &small_plan && &adaptive_small != &adaptive_large && world.m_plan_cache.size() == 2);
		}

		// Plans built in parallel before planning give the same plan streams as planning each leaf in turn, and no plan that planning does not use.
		PRUnitTestMethod(PrebuiltPlansMatchSerialPlanning, Extended)
		{
			// Many differently sized leaves give the prebuild plenty of parallel work. A compound, a repeated shape, a body whose filter rejects
			// the world, and an infinite-mass body cover the cases where planning skips or shares work.
			auto spheres = std::vector<collision::ShapeSphere>{};
			auto boxes = std::vector<collision::ShapeBox>{};
			spheres.reserve(16);
			boxes.reserve(16);
			for (int i = 0; i != 16; ++i)
			{
				spheres.emplace_back(0.3f + 0.05f * i);
				boxes.emplace_back(v4(0.5f + 0.1f * i, 0.4f, 0.3f, 0));
			}
			auto builder = ShapeBuilder{};
			builder.AddShape(collision::ShapeBox(v4(0.8f, 0.8f, 0.8f, 0), m4x4::Translation(-0.5f, 0, 0)));
			builder.AddShape(collision::ShapeSphere(0.3f, m4x4::Translation(0.6f, 0, 0)));
			auto storage = byte_data<16>{};
			auto mass = MassProperties{};
			auto centre = v4{};
			auto compound = builder.BuildShape(storage, mass, centre);
			auto filtered = collision::ShapeSphere(2.5f);
			auto immovable = collision::ShapeSphere(3.5f);

			// Pack one body per shape, in a row clear of each other.
			auto cache = ShapeCache{};
			auto packed = std::vector<GpuRigidBody>{};
			auto sources = std::vector<Shape const*>{};
			auto add = [&](Shape const& shape) -> GpuRigidBody&
			{
				// Each body keeps its packed index, so the expected streams can follow the same body order.
				auto body = RigidBody(&shape, m4x4::Translation(4.0f * isize(packed), 0, 10), Inertia::Sphere(1, 1));
				packed.push_back(PackDynamics(body, cache.GetOrAdd(shape)));
				sources.push_back(&shape);
				return packed.back();
			};
			for (int i = 0; i != 16; ++i)
			{
				add(spheres[i]);
				add(boxes[i]);
			}
			add(*compound);
			add(spheres[3]);
			add(filtered).collision_mask = 0;
			add(immovable).os_com_and_invmass.w = 0;

			// Plan with a separate boundary density, so every leaf has two plans.
			auto& gpu = SharedTestGpu();
			auto pipeline = GpuWorldContactPipeline(gpu, &SharedTestShaderCache());
			auto const boundary = CylindricalBoundaryConfig{.m_min_spacing = 4 * surface::DefaultSpacing, .m_max_spacing = 4 * surface::DefaultSpacing};
			auto world = GpuWorldContacts(gpu, pipeline, FlatTerrain(), surface::SamplePolicy{}, boundary);
			world.Upload(gpu.m_job, cache, packed, 1, DefaultCollisionLayer, DefaultCollisionMask);
			gpu.m_job.Run();
			PR_EXPECT(world.m_instances[0].m_plan[0] != world.m_instances[0].m_plan[1]);

			// Build the expected streams one leaf at a time in planning order: each shape once, its primary plans then its boundary plans.
			auto reference = GpuWorldContacts(gpu, pipeline, FlatTerrain(), surface::SamplePolicy{}, boundary);
			auto expected_patches = std::vector<surface::SurfacePatch>{};
			auto expected_blocks = std::vector<GpuWorldContacts::BlockBound>{};
			auto planned = std::unordered_set<Shape const*>{};
			auto resident = std::unordered_set<GpuWorldContacts::CachedPlan const*>{};
			for (size_t i = 0; i != packed.size() - 2; ++i)
			{
				// Shapes used by more than one body are planned once.
				auto const& source = *sources[i];
				if (!planned.insert(&source).second)
					continue;

				auto leaves = std::vector<Shape const*>{};
				if (source.m_type == collision::EShape::Array)
				{
					auto const& array = shape_cast<collision::ShapeArray>(source);
					for (auto child = array.begin(); child != array.end(); child = collision::next(child))
						leaves.push_back(&*child);
				}
				else
				{
					leaves.push_back(&source);
				}
				auto const extent = surface::BodyExtent(source);
				for (auto const& request : {world.m_primary_policy.Request(extent), world.m_boundary->Policy().Request(extent)})
				{
					// Append the leaf plans for one request in leaf order.
					for (auto leaf : leaves)
					{
						auto const& cached = reference.PlanFor(*leaf, request);
						if (!resident.insert(&cached).second)
							continue;

						expected_patches.insert(expected_patches.end(), cached.m_plan.m_patches.begin(), cached.m_plan.m_patches.end());
						expected_blocks.insert(expected_blocks.end(), cached.m_blocks.begin(), cached.m_blocks.end());
					}
				}
			}

			// The streams match byte for byte, the cache holds exactly the plans that planning used, and every one was used by the current replan.
			PR_EXPECT(world.m_patches.size() == expected_patches.size());
			PR_EXPECT(world.m_block_bounds.size() == expected_blocks.size());
			PR_EXPECT(std::memcmp(world.m_patches.data(), expected_patches.data(), expected_patches.size() * sizeof(surface::SurfacePatch)) == 0);
			PR_EXPECT(std::memcmp(world.m_block_bounds.data(), expected_blocks.data(), expected_blocks.size() * sizeof(GpuWorldContacts::BlockBound)) == 0);
			PR_EXPECT(world.m_plan_cache.size() == reference.m_plan_cache.size());
			for (auto const& [key, cached] : world.m_plan_cache)
				PR_EXPECT(cached.m_generation == world.m_plan_generation);
		}

		// Exhaustive terrain sampling retains the full dispatch group limit when survivor dispatch is disabled.
		PRUnitTestMethod(ExhaustiveIgnoresSurvivorLimit, Extended)
		{
			// The 90 m cube exceeds the culled path's half-sized chunk budget but fits the exhaustive path, so with culling enabled it gets an exhaustive
			// batch of its own. The small box that follows still gets a culled batch.
			auto& gpu = SharedTestGpu();
			auto big = collision::ShapeBox(v4{90, 90, 90, 0});
			auto little = collision::ShapeBox(v4{2, 2, 2, 0});
			auto cache = ShapeCache{};
			auto big_index = cache.GetOrAdd(big);
			auto little_index = cache.GetOrAdd(little);
			auto big_body = RigidBody(&big, m4x4::Translation(0, 0, 100), Inertia::Sphere(45, 1));
			auto little_body = RigidBody(&little, m4x4::Translation(200, 0, 2), Inertia::Box(v4(1, 1, 1, 0), 1));
			auto bodies = std::array{PackDynamics(big_body, big_index), PackDynamics(little_body, little_index)};
			auto pipeline = GpuWorldContactPipeline(gpu, &SharedTestShaderCache());
			auto world = GpuWorldContacts(gpu, pipeline, FlatTerrain(), surface::SamplePolicy{});
			PR_EXPECT(world.m_cull_terrain);
			world.Upload(gpu.m_job, cache, bodies, 1, DefaultCollisionLayer, DefaultCollisionMask);
			gpu.m_job.Run();
			PR_EXPECT(world.m_batches[0].size() == 2);
			PR_EXPECT(!world.m_batches[0][0].m_culled);
			PR_EXPECT(world.m_batches[0][0].m_chunks > 32767 && world.m_batches[0][0].m_chunks <= 65535);
			PR_EXPECT(world.m_batches[0][1].m_culled);
		}

		// Finite out-of-domain bodies and very large configured domains cannot overflow CPU page coordinates.
		PRUnitTestMethod(PageCoordinatesClampBeforeConversion, Extended)
		{
			// Long wavelengths keep the terrain evaluator's lattice representable across this large accepted domain.
			auto config = FlatTerrain().Config();
			config.m_supported_coordinate_abs_m = 1e15;
			config.m_regional_base.m_wavelength_m = config.m_region_selector.m_wavelength_m = config.m_region_uplift.m_wavelength_m = 1e12;
			config.m_plains.m_wavelength_m = config.m_hills.m_wavelength_m = config.m_mountains.m_wavelength_m = 1e12;
			config.m_domain_warp.m_wavelength_m = config.m_basin_selector.m_wavelength_m = 1e12;
			config.m_regional_base.m_amplitude = 100;
			auto& gpu = SharedTestGpu();
			auto pipeline = GpuWorldContactPipeline(gpu, &SharedTestShaderCache());
			auto world = GpuWorldContacts(gpu, pipeline, terrain::landscape::BaselineSurface(config), surface::SamplePolicy{});
			auto shape = collision::ShapeSphere(0.5f);
			auto cache = ShapeCache{};
			auto index = cache.GetOrAdd(shape);
			for (auto position : {-1e20f, 1e20f})
			{
				// Both signs must produce one representable edge page, not an overflowing conversion or loop increment. A requested page is added
				// by the first Upload after its build finishes.
				auto body = RigidBody(&shape, m4x4::Translation(position, position, 20), Inertia::Sphere(0.5f, 1));
				auto bodies = std::array{PackDynamics(body, index)};
				for (int i = 0; i != 2; ++i)
				{
					// Wait for the first Upload's build so the second Upload adds its page.
					if (world.m_page_build.valid())
						world.m_page_build.wait();

					world.Upload(gpu.m_job, cache, bodies, 1, DefaultCollisionLayer, DefaultCollisionMask);
					gpu.m_job.Run();
				}
				auto const page = position < 0 ? uint32_t(INT_MIN) : uint32_t(INT_MAX - 1);
				auto const key = (uint64_t(page) << 32) | page;
				PR_EXPECT(world.m_pages.contains(key));

				// Compare actual cell bounds at the edge origin, not only its key: integer overflow can preserve the key but bound the wrong place.
				auto const page_size = GpuWorldContacts::PageCells * GpuWorldContacts::CellSize;
				auto const coordinate = position < 0 ? double(INT_MIN) : double(INT_MAX - 1);
				auto const expected = terrain::landscape::SurfaceBounds(*world.m_surface, {coordinate * page_size, coordinate * page_size}, GpuWorldContacts::CellSize, GpuWorldContacts::PageCells);
				auto cell_index = size_t{world.m_pages.at(key)} * GpuWorldContacts::PageCells * GpuWorldContacts::PageCells;
				for (auto const& cell : expected.Cells())
				{
					// The upload pool rounds finite slopes outward to float.
					auto const slope = std::isfinite(cell.m_slope_max) ? std::nextafter(static_cast<float>(cell.m_slope_max), std::numeric_limits<float>::infinity()) : std::numeric_limits<float>::infinity();
					PR_EXPECT(world.m_page_pool[cell_index++] == slope);
				}
			}
			PR_EXPECT(world.m_pages.size() == 2);
		}
	};

	// Terrain block culling only skips sample blocks that provably cannot reach the terrain. Culled units publish the same empty masks that
	// sampling would, so an engine with culling must produce bitwise the same frames as one that samples every block.
	PRUnitTestClass(TerrainBlockCullingTests)
	{
		// Mixed motion on hilly terrain, with a decal change, a shape change, sleeping and waking, matches exhaustive sampling exactly.
		PRUnitTestMethod(MatchesExhaustiveSampling, Extended)
		{
			// Find the steepest and flattest points of a coarse grid near the origin. One body rests on a real slope; a fast faller strikes flat
			// ground, where the cull's fixed height margins are smallest compared with its motion.
			using Position = terrain::landscape::BaselineSurface::Position;
			auto const terrain = terrain::landscape::BaselineSurface(terrain::landscape::BaselineSurfaceConfig{.m_seed = 42});
			auto steepest = Position::Zero();
			auto steepest_slope = 0.0;
			auto flattest = Position::Zero();
			auto flattest_slope = std::numeric_limits<double>::infinity();
			for (int j = -25; j != 26; ++j)
			{
				for (int i = -25; i != 26; ++i)
				{
					// Keep the larger and the smaller gradient magnitudes.
					auto const position = Position(i * 4.0, j * 4.0);
					auto const slope = Length(terrain.Sample(position).m_gradient_xy);
					if (slope > steepest_slope)
					{
						steepest = position;
						steepest_slope = slope;
					}
					if (slope < flattest_slope)
					{
						flattest = position;
						flattest_slope = slope;
					}
				}
			}
			auto height = [&](double x, double y)
			{
				return static_cast<float>(terrain.Sample(Position(x, y)).m_height);
			};

			// Shapes are shared by both engines. The compound has displaced leaves, so a missing child transform would change its blocks.
			// Box shapes take full dimensions; their inertias take half extents.
			auto log = collision::ShapeBox(v4(8, 0.6f, 0.6f, 0));
			auto cube = collision::ShapeBox(v4(1, 1, 1, 0));
			auto ball = collision::ShapeSphere(0.4f);
			auto slab = collision::ShapeBox(v4(4, 4, 1, 0));
			auto boulder = collision::ShapeSphere(1.5f);
			auto builder = ShapeBuilder{};
			builder.AddShape(collision::ShapeBox(v4(0.8f, 0.8f, 0.8f, 0), m4x4::Translation(-0.5f, 0, 0)));
			builder.AddShape(collision::ShapeSphere(0.3f, m4x4::Translation(0.6f, 0, 0)));
			auto storage = byte_data<16>{};
			auto mass = MassProperties{};
			auto centre = v4{};
			auto compound = builder.BuildShape(storage, mass, centre);

			// One run of the scene, with block culling on or off.
			struct Run
			{
				Engine m_engine;
				std::vector<RigidBody> m_bodies;
				std::vector<RigidBody*> m_pointers;
				int m_tested = 0;
				int m_culled = 0;
				int m_sleeping = 0;

				// Create the engine. Bodies are added by the caller.
				explicit Run(bool culled)
					: m_engine(EngineConfig{.terrain_block_culling = culled}, &SharedTestShaderCache(), SharedTestGpu(), SharedTestGpu().m_job.m_queue.get())
				{
				}
			};
			auto make_run = [&](bool culled)
			{
				// Each body exercises a different cull case. Only the slab hovers, so all of its cull units should be culled until it changes shape.
				auto run = std::make_unique<Run>(culled);
				run->m_engine.Terrain(terrain, surface::SamplePolicy::Fixed(0.16f));
				run->m_engine.Material(Material{.m_friction_static = 0.4f, .m_elasticity_norm = 0.1f});
				run->m_bodies.reserve(7);
				run->m_bodies.emplace_back(&log, m4x4::Transform(v4(0, 0.3f, 0.7f, 0), v4(0, 0, height(0, 0) + 1.2f, 1)), Inertia::Box(v4(4, 0.3f, 0.3f, 0), 1));
				run->m_bodies.emplace_back(&cube, m4x4::Translation(float(steepest.x), float(steepest.y), height(steepest.x, steepest.y) + 0.6f), Inertia::Box(v4(0.5f, 0.5f, 0.5f, 0), 1));
				run->m_bodies.emplace_back(&ball, m4x4::Translation(20, 0, height(20, 0) + 0.45f), Inertia::Sphere(0.4f, 1));
				run->m_bodies.emplace_back(&cube, m4x4::Transform(v4(0.2f, 0.1f, 0, 0), v4(-20, 0, height(-20, 0) + 0.2f, 1)), Inertia::Box(v4(0.5f, 0.5f, 0.5f, 0), 1));
				run->m_bodies.emplace_back(&slab, m4x4::Translation(0, 20, height(0, 20) + 30), Inertia::Box(v4(2, 2, 0.5f, 0), 1));
				run->m_bodies.emplace_back(compound, m4x4::Transform(v4(0.4f, 0, 0.9f, 0), v4(-20, 20, height(-20, 20) + 0.8f, 1)), Inertia::Sphere(1, 1));
				run->m_bodies.emplace_back(&cube, m4x4::Translation(float(flattest.x), float(flattest.y), height(flattest.x, flattest.y) + 6), Inertia::Box(v4(0.5f, 0.5f, 0.5f, 0), 1));
				run->m_bodies[2].VelocityWS(v4(1, -3, 2, 0), v4(25, 5, -2, 0));

				// The last cube strikes flat ground head-on. Its 0.25 m motion per substep exceeds the cull's fixed height margins, so its blocks
				// survive only through the motion term, and an unsafe cull delays its first contact and changes its trajectory.
				run->m_bodies[6].VelocityWS(v4::Zero(), v4(0, 0, -60, 0));
				for (auto& body : run->m_bodies)
					run->m_pointers.push_back(&body);

				return run;
			};
			auto culled = make_run(true);
			auto exhaustive = make_run(false);
			auto runs = std::array{culled.get(), exhaustive.get()};

			// Step both runs together and require identical poses, velocities, sleep states and contact counts after every frame.
			auto first_mismatch = -1;
			for (int frame = 0; frame != 360; ++frame)
			{
				for (auto run : runs)
				{
					// Mid-run changes must refresh the culling state as they refresh sampling.
					switch (frame)
					{
						case 60:
						{
							// Lower the ground under the log.
							auto const decal = terrain::landscape::TerrainDecal{.m_centre = Position(0, 0), .m_pad_radius = 2, .m_blend_radius = 5, .m_height = height(0, 0) - 0.3, .m_user = 0};
							run->m_engine.TerrainDecals(std::span{&decal, 1});
							break;
						}
						case 120:
						{
							// Replace the hovering slab with a large sphere that reaches the ground, so its cull units must start surviving.
							auto& slab_body = run->m_bodies[4];
							slab_body.Shape(&boulder.m_base, Inertia::Sphere(1.5f, 1));
							slab_body.O2W(m4x4::Translation(0, 20, height(0, 20) + 1.6f));
							break;
						}
						case 300:
						{
							// Wake every body with a sideways kick.
							for (auto& body : run->m_bodies)
								body.VelocityWS(v4(0, 0, 1, 0), v4(2, 1, 0, 0));

							break;
						}
					}

					// Gravity is reapplied each frame, except on the hovering slab.
					for (int i = 0; i != isize(run->m_bodies); ++i)
						run->m_bodies[i].GravityWS(i == 4 && frame < 120 ? v4::Zero() : v4(0, 0, -9.81f, 0));

					run->m_engine.Step(Engine::StepInput{.m_bodies = run->m_pointers, .m_elapsed_seconds = 1.0f / 60, .m_substep_count = 4});
					run->m_tested += run->m_engine.LastStepProfile().m_terrain_cull_units_tested;
					run->m_culled += run->m_engine.LastStepProfile().m_terrain_cull_units_culled;
					for (auto& body : run->m_bodies)
						run->m_sleeping += body.Sleeping();
				}

				// Compare the published state bit for bit.
				auto same = culled->m_engine.LastCollisionStats().LastContactCount() == exhaustive->m_engine.LastCollisionStats().LastContactCount();
				for (int i = 0; i != isize(culled->m_bodies); ++i)
				{
					// Pose, velocity and sleep state together cover everything the next frame depends on.
					auto const& a = culled->m_bodies[i];
					auto const& b = exhaustive->m_bodies[i];
					auto const a_o2w = a.O2W(), b_o2w = b.O2W();
					auto const a_vel = a.VelocityWS(), b_vel = b.VelocityWS();
					same &= std::memcmp(&a_o2w, &b_o2w, sizeof(a_o2w)) == 0;
					same &= std::memcmp(&a_vel, &b_vel, sizeof(a_vel)) == 0;
					same &= a.Sleeping() == b.Sleeping();
				}
				if (!same && first_mismatch == -1)
					first_mismatch = frame;
			}

			// Report the culling work and the first divergence before asserting, so a failure keeps the measurements.
			log_stream() << std::format("Terrain block culling: steepest_slope={:.3f} flattest_slope={:.3f} tested={} culled={} exhaustive_tested={} sleeping_body_frames={} first_mismatch={}\n",
				steepest_slope, flattest_slope, culled->m_tested, culled->m_culled, exhaustive->m_tested, culled->m_sleeping, first_mismatch);
			PR_EXPECT(first_mismatch == -1);
			PR_EXPECT(culled->m_culled > 0 && culled->m_culled < culled->m_tested);
			PR_EXPECT(exhaustive->m_tested == 0);
			PR_EXPECT(culled->m_sleeping > 0);
		}
	};
}
#endif
