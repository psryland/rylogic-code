//************************************
// Physics Engine
//  Copyright (c) Rylogic Ltd 2016
//************************************

#if PR_UNITTESTS
#include "pr/common/unittests.h"
#include "pr/physics/physics.h"
#include "src/collision/shape_cache.h"
#include "src/compute/integrate_gpu.h"
#include "src/unittests/shared_gpu.h"

namespace pr::physics::tests
{
	PRUnitTestClass(IntegratorTests)
	{
		PRUnitTestMethod(IntegratorTests, Extended)
		{
			auto mass = 5.0f;
			auto force = v8force{1,1,1, 1,1,-1};

			// Set up a rigid body at rest
			auto rb = RigidBody{};
			rb.SetMassProperties(Inertia::Sphere(1, mass));

			// Initial KE should be zero
			auto ke0 = rb.KineticEnergy();
			PR_EXPECT(FEql(ke0, 0.f));

			// Get it moving by applying forces/torques
			auto dke = KineticEnergyChange(force, rb.MomentumWS(), rb.InertiaInvWS(), 1.0f);
			rb.ApplyForceWS(force);
			Evolve(rb, 1.0f);

			// KE Gained
			ke0 += dke;
			auto ke1 = rb.KineticEnergy();
			PR_EXPECT(FEql(ke0, ke1));

			// More force
			dke = KineticEnergyChange(force, rb.MomentumWS(), rb.InertiaInvWS(), 1.0f);
			rb.ApplyForceWS(force);
			Evolve(rb, 1.0f);

			// KE Gained again
			ke0 += dke;
			auto ke2 = rb.KineticEnergy();
			PR_EXPECT(FEql(ke0, ke2));

			// No force
			dke = 0;
			Evolve(rb, 1.0f);

			// KE unchanged
			ke0 += dke;
			auto ke3 = rb.KineticEnergy();
			PR_EXPECT(FEql(ke0, ke3));

			// Apply a force to stop the motion
			force = -rb.MomentumWS();
			dke = KineticEnergyChange(force, rb.MomentumWS(), rb.InertiaInvWS(), 1.0f);
			rb.ApplyForceWS(force);
			Evolve(rb, 1.0f);

			// KE lost
			ke0 += dke;
			auto ke4 = rb.KineticEnergy();
			PR_EXPECT(FEql(ke0, ke4));

			// KE back to zero
			PR_EXPECT(FEql(ke0, 0.f));
		}

		// A torque-free slender body must keep its kinetic energy while it tumbles quickly, including when its principal axes are not the object axes.
		PRUnitTestMethod(SlenderTumbleConservesEnergy, Quick)
		{
			// A 15 m by 0.3 m trunk has a transverse to axial inertia ratio of about 1250:1. The rotation gives the object-space inertia
			// products, so the drift must find the principal axes itself. The faster spins make the step rotate the trunk several radians.
			auto principal = Inertia::Box(v4{0.15f, 0.15f, 7.5f, 0}, 500.0f);
			auto tilt = m3x3::Rotation(v4{0.3f, -0.5f, 0.2f, 0}.xyz);
			auto tilt_x = m3x3::Rotation(v4{1.3f, 0, 0, 0}.xyz);
			auto tilt_y = m3x3::Rotation(v4{0, 1.3f, 0, 0}.xyz);
			for (auto spin : { 1.0f, 10.0f, 30.0f })
			{
				// Include Jacobi orderings with the largest inverse inertia on each returned axis.
				for (auto inertia : { principal, Rotate(principal, tilt), Rotate(principal, tilt_x), Rotate(principal, tilt_y) })
				{
					// Tumble mostly end-over-end with a smaller spin about the long axis
					auto rb = RigidBody{};
					rb.SetMassProperties(inertia);
					rb.O2W(m4x4::Translation(0, 0, 50));
					rb.VelocityWS(v4{3.0f, -2.0f, 1.0f, 0} * spin, v4::Zero());
					auto ke0 = rb.KineticEnergy();
					auto h0 = rb.MomentumWS().ang;

					// The exact flow conserves both world angular momentum and kinetic energy
					for (int step = 0; step != 600; ++step)
					{
						Evolve(rb, 1.0f / 60.0f);
						PR_EXPECT(FEqlRelative(rb.KineticEnergy(), ke0, 0.01f));
					}
					PR_EXPECT(FEqlRelative(rb.MomentumWS().ang, h0, 1e-4f));
				}
			}
		}

		// Exercise the integration shader over the same tilted, high-spin trajectory as the CPU conservation regression.
		PRUnitTestMethod(SlenderTumbleConservesEnergyGpu, Extended)
		{
			// Pack all spin and principal-axis cases into one dispatch per step.
			auto shape = collision::ShapeBox(v4{0.3f, 0.3f, 15.0f, 0});
			auto cache = ShapeCache{};
			auto const shape_id = cache.GetOrAdd(shape);
			auto const principal = Inertia::Box(v4{0.15f, 0.15f, 7.5f, 0}, 500.0f);
			auto const tilt = m3x3::Rotation(v4{0.3f, -0.5f, 0.2f, 0}.xyz);
			auto const tilt_x = m3x3::Rotation(v4{1.3f, 0, 0, 0}.xyz);
			auto const tilt_y = m3x3::Rotation(v4{0, 1.3f, 0, 0}.xyz);
			auto bodies = std::vector<GpuRigidBody>{};
			auto reference = std::vector<RigidBody>{};
			for (auto spin : {1.0f, 10.0f, 30.0f})
			{
				// Include off-diagonal inertia and all largest-axis orderings at every spin.
				for (auto inertia : {principal, Rotate(principal, tilt), Rotate(principal, tilt_x), Rotate(principal, tilt_y)})
				{
					// Keep external forces absent so both conserved quantities have fixed initial values.
					auto rb = RigidBody(&shape, m4x4::Translation(0, 0, 50), inertia);
					rb.VelocityWS(v4{3.0f, -2.0f, 1.0f, 0} * spin, v4::Zero());
					bodies.push_back(PackDynamics(rb, shape_id));
					reference.push_back(rb);
				}
			}

			// Read back every shader step so transient energy errors cannot be hidden by the final pose.
			auto& gpu = SharedTestGpu();
			auto const config = EngineConfig{};
			auto integrator = GpuIntegrator(gpu, config);
			auto aabbs = std::vector<BBox>(bodies.size());
			for (int step = 0; step != 600; ++step)
			{
				// Dispatch CSIntegrate, then measure its returned dynamics without evolving them on the CPU.
				integrator.Integrate(gpu.m_job, bodies, cache.m_shapes, 1.0f / 60.0f, aabbs);
				for (size_t i = 0; i != bodies.size(); ++i)
				{
					// Energy uses the original mass properties with the shader's pose and momentum.
					auto rb = reference[i];
					UnpackDynamics(bodies[i], rb);
					PR_EXPECT(FEqlRelative(rb.KineticEnergy(), reference[i].KineticEnergy(), 0.01f));
					PR_EXPECT(FEqlRelative(rb.MomentumWS().ang, reference[i].MomentumWS().ang, 1e-4f));
				}
			}
		}
	};

	// Verify that evicting one shape lets a new shape reuse its address without disturbing other cached shapes.
	PRUnitTestClass(ShapeCacheTests)
	{
		PRUnitTestMethod(EvictedAddressIsRepackedAndCompacted, Extended)
		{
			// Cache two shapes, then replace the first one in place, as a destroyed shape whose address is reused would be.
			auto cache = ShapeCache{};
			auto first = collision::ShapeSphere(1.0f);
			auto second = collision::ShapeSphere(3.0f);
			cache.GetOrAdd(first.m_base);
			cache.GetOrAdd(second.m_base);
			cache.Evict(first.m_base);
			first = collision::ShapeSphere(2.0f);

			// The reused address is packed from the new shape's data, and the evicted data stays in the arrays.
			auto reused = cache.GetOrAdd(first.m_base);
			PR_EXPECT(FEql(cache.m_shapes[reused].data.x, 2.0f));
			PR_EXPECT(cache.m_shapes.size() == 3);

			// Flushing keeps the layout while the unreferenced data is smaller than the live data, so consumers keep their copies.
			auto const layout = cache.m_layout;
			cache.Flush();
			PR_EXPECT(cache.m_layout == layout);
			PR_EXPECT(cache.m_shapes.size() == 3);

			// Once the unreferenced data outweighs the live data, flushing compacts the arrays under a new layout, keeping the live shape.
			cache.Evict(second.m_base);
			cache.Flush();
			PR_EXPECT(cache.m_layout != layout);
			PR_EXPECT(cache.m_shapes.size() == 1);
			PR_EXPECT(FEql(cache.m_shapes[cache.GetOrAdd(first.m_base)].data.x, 2.0f));
		}
	};

	// Compare Evolve() (reference) and EvolveCPU() (GPU-equivalent) for different body types.
	// Any mismatch here means the GPU compute shader will also produce wrong results.
	PRUnitTestClass(EvolveCPUComparisonTests)
	{
		// Run one integration step through both paths and compare results.
		// Returns the max absolute error across position, rotation, and momentum.
		static float CompareOneStep(RigidBody const& rb_template, float dt)
		{
			ShapeCache shape_cache;

			// Path A: Evolve() — the known-good reference
			auto rb_a = rb_template;
			Evolve(rb_a, dt);

			// Path B: Pack → EvolveCPU → compare (don't unpack, just compare raw)
			auto rb_b = rb_template;
			auto sid = shape_cache.GetOrAdd(rb_b.Shape());
			auto dyn = PackDynamics(rb_b, sid);
			Evolve(dyn, dt);

			// Compare transform
			auto pos_err = Length(rb_a.O2W().pos - dyn.o2w.pos);
			auto rot_err_x = Length(rb_a.O2W().x - dyn.o2w.x);
			auto rot_err_y = Length(rb_a.O2W().y - dyn.o2w.y);
			auto rot_err_z = Length(rb_a.O2W().z - dyn.o2w.z);

			// Compare momentum
			auto mom_ang_err = Length(rb_a.MomentumWS().ang - dyn.momentum_ang);
			auto mom_lin_err = Length(rb_a.MomentumWS().lin - dyn.momentum_lin);

			return Max(pos_err, Max(rot_err_x, Max(rot_err_y, Max(rot_err_z, Max(mom_ang_err, mom_lin_err)))));
		}

		// Sphere at origin (CoM == 0, simplest case)
		PRUnitTestMethod(Sphere_NoForce, Extended)
		{
			auto rb = RigidBody{};
			rb.SetMassProperties(Inertia::Sphere(1.0f, 10.0f));
			rb.O2W(m4x4::Translation(0, 0, 5));
			rb.VelocityWS(v4{0.5f, 0.3f, 0, 0}, v4{1.0f, 0, -2.0f, 0});

			for (int step = 0; step != 100; ++step)
			{
				auto err = CompareOneStep(rb, 1.0f / 60.0f);
				PR_EXPECT(err < 1e-5f);
				Evolve(rb, 1.0f / 60.0f);
			}
		}

		// Box at origin (CoM == 0, asymmetric inertia)
		PRUnitTestMethod(Box_WithForce, Extended)
		{
			auto rb = RigidBody{};
			rb.SetMassProperties(Inertia::Box(v4{1, 2, 0.5f, 0}, 10.0f));
			rb.O2W(m4x4::Translation(0, 0, 5));
			rb.VelocityWS(v4{0.5f, -0.3f, 0.2f, 0}, v4{1.0f, 0, -2.0f, 0});

			for (int step = 0; step != 100; ++step)
			{
				// Apply gravity
				rb.ApplyForceWS(v8force{v4::Zero(), v4{0, 0, -9.81f * 10.0f, 0}});
				auto err = CompareOneStep(rb, 1.0f / 60.0f);
				PR_EXPECT(err < 1e-4f);
				Evolve(rb, 1.0f / 60.0f);
			}
		}

		// Box with angular velocity and torque (CoM == 0)
		PRUnitTestMethod(Box_AngularMotion, Extended)
		{
			auto rb = RigidBody{};
			rb.SetMassProperties(Inertia::Box(v4{1, 1, 1, 0}, 5.0f));
			rb.O2W(m4x4::Identity());
			rb.VelocityWS(v4{2.0f, 1.0f, -0.5f, 0}, v4::Zero());

			for (int step = 0; step != 200; ++step)
			{
				// Apply a torque
				rb.ApplyForceWS(v8force{v4{0.5f, -0.3f, 0.1f, 0}, v4::Zero()});
				auto err = CompareOneStep(rb, 1.0f / 60.0f);
				PR_EXPECT(err < 1e-4f);
				Evolve(rb, 1.0f / 60.0f);
			}
		}

		// Sphere with offset CoM (CoM != 0, tests the spatial coupling terms)
		// This is the critical test case — polytopes typically have non-zero CoM.
		PRUnitTestMethod(Sphere_OffsetCoM_NoForce, Extended)
		{
			// Create a sphere with CoM offset from the model origin.
			// This exercises the full 6x6 spatial inverse inertia multiply.
			auto com = v4{0.3f, -0.2f, 0.1f, 0};
			auto rb = RigidBody{};
			rb.SetMassProperties(Inertia::Sphere(1.0f, 10.0f, com), com);
			rb.O2W(m4x4::Translation(0, 0, 5));
			rb.VelocityWS(v4{0.5f, 0.3f, 0, 0}, v4{1.0f, 0, -2.0f, 0});

			for (int step = 0; step != 100; ++step)
			{
				auto err = CompareOneStep(rb, 1.0f / 60.0f);
				PR_EXPECT(err < 1e-4f);
				Evolve(rb, 1.0f / 60.0f);
			}
		}

		// Box with offset CoM under gravity (CoM != 0, forces + coupling)
		PRUnitTestMethod(Box_OffsetCoM_WithForce, Extended)
		{
			auto com = v4{0.5f, 0.0f, -0.3f, 0};
			auto rb = RigidBody{};
			rb.SetMassProperties(Inertia::Box(v4{1, 2, 0.5f, 0}, 10.0f, com), com);
			rb.O2W(m4x4::Translation(0, 0, 5));
			rb.VelocityWS(v4{0.5f, -0.3f, 0.2f, 0}, v4{1.0f, 0, -2.0f, 0});

			for (int step = 0; step != 100; ++step)
			{
				// Apply gravity
				rb.ApplyForceWS(v8force{v4::Zero(), v4{0, 0, -9.81f * 10.0f, 0}});
				auto err = CompareOneStep(rb, 1.0f / 60.0f);
				PR_EXPECT(err < 1e-4f);
				Evolve(rb, 1.0f / 60.0f);
			}
		}

		// Box with offset CoM and torque (CoM != 0, angular-linear coupling)
		PRUnitTestMethod(Box_OffsetCoM_Torque, Extended)
		{
			auto com = v4{-0.2f, 0.4f, 0.1f, 0};
			auto rb = RigidBody{};
			rb.SetMassProperties(Inertia::Box(v4{1, 1, 1, 0}, 5.0f, com), com);
			rb.O2W(m4x4::Identity());
			rb.VelocityWS(v4{2.0f, 1.0f, -0.5f, 0}, v4::Zero());

			for (int step = 0; step != 200; ++step)
			{
				// Apply a torque — with offset CoM, this should also affect linear velocity
				rb.ApplyForceWS(v8force{v4{0.5f, -0.3f, 0.1f, 0}, v4::Zero()});
				auto err = CompareOneStep(rb, 1.0f / 60.0f);
				PR_EXPECT(err < 1e-4f);
				Evolve(rb, 1.0f / 60.0f);
			}
		}
	};
}
#endif
