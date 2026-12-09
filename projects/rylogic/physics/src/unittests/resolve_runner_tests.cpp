//*********************************************
// Physics Engine
//  Copyright (C) Rylogic Ltd 2026
//*********************************************

#if PR_UNITTESTS
#include "pr/common/unittests.h"
#include "pr/physics/physics.h"
#include "src/compute/interop/resolve_runner.h"
#include "src/unittests/shared_gpu.h"
#include "src/compute/resolve_gpu.h"

namespace pr::physics::tests
{
	// Prove that only empty colours lose work, while every occupied colour retains the full live-contact grid.
	static void CheckColourDispatch(GpuResolver& resolver, ResolveInteropRunner const& oracle)
	{
		auto& job = resolver.m_gpu.m_job;
		auto dispatch = job.m_readback.Alloc<DispatchArguments>(MaxColours);
		auto mask = job.m_readback.Alloc<uint32_t>(1);
		job.m_barriers.Transition(resolver.m_r_colour_dispatch.get(), D3D12_RESOURCE_STATE_COPY_SOURCE).Commit();
		job.m_cmd_list.CopyBufferRegion(dispatch, resolver.m_r_colour_dispatch.get());
		resolver.CopyOccupiedColours(job, mask);
		job.Run();

		// Derive occupancy independently from assignments, rather than trusting the dispatch-generating shader.
		auto expected_mask = 0u;
		for (auto colour = 0; colour != MaxColours; ++colour)
		{
			auto const occupied = std::ranges::find(oracle.Colours(), static_cast<uint32_t>(colour)) != oracle.Colours().end();
			if (occupied)
				expected_mask |= 1u << colour;

			auto const groups = occupied ? (oracle.ContactOrder().size() + ResolveThreadCount - 1) / ResolveThreadCount : 0U;
			auto const& args = dispatch.ptr<DispatchArguments>()[colour];
			PR_EXPECT(args.ThreadGroupCountX == groups);
			PR_EXPECT(args.ThreadGroupCountY == 1 && args.ThreadGroupCountZ == 1);
			PR_EXPECT(args.ThreadGroupCountX == oracle.ColourDispatch()[colour].ThreadGroupCountX);
		}
		PR_EXPECT(*mask.ptr<uint32_t>() == expected_mask);
	}

	// Hardware regressions for colour-only root updates across successive phases and retained warm-start frames.
	PRUnitTestClass(ResolveRootStateTests)
	{
		// Compare independent axis contacts with the shader interop oracle, including nonzero cached support on the second frame.
		static void CheckColours(int contact_count, int island_count = 1, EColourSweep sweep = EColourSweep::PerColour, int colour_head = MaxColours)
		{
			// Independent hubs retain the same three-axis oracle while covering more than one indirect thread group.
			assert(contact_count >= 1 && contact_count <= 3);
			auto config = EngineConfig{};
			config.push_out_iterations = 3;
			config.solver_iterations = 4;
			config.contact_sort_propagation_scale = 0.0f;
			config.velocity_baumgarte = 0.0f;
			config.deep_penetration_baumgarte_min = 0.0f;
			config.deep_penetration_baumgarte_max = 0.0f;
			config.warm_start_scale = 1.0f;
			auto box = collision::ShapeBox{v4{1, 1, 1, 0}};
			auto hub = RigidBody{&box, m4x4::Identity(), Inertia::Box(box.m_radius, 1.0f)};
			auto wall = RigidBody{&box, m4x4::Identity(), Inertia::Infinite()};
			hub.VelocityWS(v4::Zero(), v4{1, 2, 3, 0});
			auto initial = std::vector<GpuRigidBody>{};
			auto contacts = std::vector<GpuResolveContact>{};
			auto axes = std::array{v4::XAxis(), v4::YAxis(), v4::ZAxis()};
			for (int island = 0; island != island_count; ++island)
			{
				// Give every island distinct body identities, including static endpoints used by the warm-start cache.
				auto const hub_index = isize(initial);
				initial.push_back(PackDynamics(hub, hub_index));
				for (int index = 0; index != contact_count; ++index)
				{
					// Each hub needs separate nonzero colour root updates in all solver phases.
					auto const wall_index = isize(initial);
					initial.push_back(PackDynamics(wall, wall_index));
					contacts.push_back(GpuResolveContact{
						.axis = axes[index],
						.contact_point = v4::Origin(),
						.manifold = {v4::Origin()},
						.b2a = m4x4::Identity(),
						.body_idx_a = hub_index,
						.body_idx_b = wall_index,
						.mat_id_a = 0,
						.mat_id_b = 0,
						.depth = 0.1f,
						.feature = 1,
					});
				}
			}
			auto materials = std::array{GpuMaterial{.friction_static = 0.0f, .elasticity_norm = 0.0f}};
			auto expected = initial;
			auto expected_contacts = contacts;
			auto oracle = ResolveInteropRunner{config};
			oracle.Run(ResolveRunnerBuffers{1.0f / 60.0f, expected, expected_contacts, materials});
			PR_EXPECT(!oracle.ColourOverflow());
			for (int index = 0; index != isize(contacts); ++index)
			{
				// Validate every island's active colours and require real physical support, not merely matching no-op output.
				PR_EXPECT(Dot3(expected_contacts[index].warmstart_impulse, axes[index % contact_count]) > 0.0f);
				PR_EXPECT(oracle.Colours()[index] < static_cast<uint32_t>(contact_count));
				for (int other = index - index % contact_count; other != index; ++other)
					PR_EXPECT(oracle.Colours()[index] != oracle.Colours()[other]);
			}

			// Keep the resolver cache but restore identical body/contact input so each colour must apply only its own support.
			auto& gpu = SharedTestGpu();
			auto resolver = GpuResolver{gpu, config, &SharedTestShaderCache()};
			resolver.m_colour_sweep = sweep;
			resolver.m_colour_head = colour_head;
			for (int frame = 0; frame != 2; ++frame)
			{
				// The second frame exercises retained warm-start caches with exactly the same input bodies.
				auto actual = initial;
				resolver.Resolve(gpu.m_job, 1.0f / 60.0f, contacts, actual, materials);
				CheckColourDispatch(resolver, oracle);
				for (int index = 0; index != isize(actual); ++index)
				{
					// Compare both transforms and physical momentum after every colour sweep.
					PR_EXPECT(FEqlAbsolute(actual[index].o2w.pos, expected[index].o2w.pos, 1.0e-5f));
					PR_EXPECT(FEqlAbsolute(actual[index].momentum_lin, expected[index].momentum_lin, 1.0e-5f));
					PR_EXPECT(FEqlAbsolute(actual[index].momentum_ang, expected[index].momentum_ang, 1.0e-5f));
				}
			}
		}

		// Empty colour batches must retain the full constants initialized for a single active contact.
		PRUnitTestMethod(SingleColourMatchesInterop, Extended)
		{
			CheckColours(1);
		}

		// Shared-body contacts require distinct colours and exercise nonzero colour offsets in every sweep.
		PRUnitTestMethod(MultipleColoursMatchInterop, Extended)
		{
			CheckColours(3);
		}
	};

	// Hardware coverage for empty grids after selective filtering and rigid/proxy partitioning.
	PRUnitTestClass(ResolveColourFilterTests)
	{
		// Support-only and proxy-only contact sets must leave no occupied colour or stale indirect work.
		PRUnitTestMethod(ExcludedContactsClearRetainedDispatch, Extended)
		{
			using namespace pr::compute;
			auto& gpu = SharedTestGpu();
			auto& job = gpu.m_job;
			auto config = EngineConfig{};
			config.contact_sort_propagation_scale = 0.0f;
			auto resolver = GpuResolver{gpu, config, &SharedTestShaderCache()};
			auto shape = collision::ShapeBox{v4{1, 1, 1, 0}};
			auto body = RigidBody{&shape, m4x4::Identity(), Inertia::Box(shape.m_radius, 1.0f)};
			auto bodies = std::array{PackDynamics(body, 0), PackDynamics(body, 1)};
			auto contacts = std::vector<GpuResolveContact>(3, GpuResolveContact{
				.axis = v4::XAxis(),
				.contact_point = v4::Origin(),
				.manifold = {v4::Origin()},
				.b2a = m4x4::Identity(),
				.body_idx_a = 0,
				.body_idx_b = 1,
				.depth = 0.1f,
				.feature = 1,
			});
			auto materials = std::array{GpuMaterial{}};
			auto counters = gpu.CreateResource(ResDesc::Buf<GpuCollisionCounters>(1, {}), job, "Test:ColourCounters");
			auto contact_buffer = gpu.CreateResource(ResDesc::Buf<GpuResolveContact>(3, {}).usage(EUsage::UnorderedAccess), job, "Test:ColourContacts");
			auto body_buffer = gpu.CreateResource(ResDesc::Buf<GpuRigidBody>(2, {}).usage(EUsage::UnorderedAccess), job, "Test:ColourBodies");
			auto dispatch = gpu.CreateResource(ResDesc::Buf<D3D12_DISPATCH_ARGUMENTS>(1, {}), job, "Test:ColourDispatch");
			auto upload = [&]<typename Container>(ID3D12Resource* resource, Container const& values)
			{
				using Value = typename Container::value_type;
				auto allocation = job.m_upload.Alloc<Value>(isize(values));
				memcpy(allocation.template ptr<Value>(), values.data(), values.size() * sizeof(Value));
				job.m_barriers.Transition(resource, D3D12_RESOURCE_STATE_COPY_DEST).Commit();
				job.m_cmd_list.CopyBufferRegion(resource, 0, allocation);
			};

			// Grow the allocation, then reduce the logical limit across proxy-only, active, support-filtered and empty reuse.
			auto counts = std::array{1, 3, 1, 1, 1, 0};
			auto expected_masks = std::array{1u, 7u, 0u, 1u, 0u, 0u};
			auto retained_capacity = 0;
			for (auto pass = 0; pass != isize(counts); ++pass)
			{
				upload(body_buffer.get(), bodies);
				upload(contact_buffer.get(), contacts);
				upload(counters.get(), std::array{GpuCollisionCounters{.contact_count = counts[pass]}});
				upload(dispatch.get(), std::array{D3D12_DISPATCH_ARGUMENTS{1, 1, 1}});
				resolver.Resolve(job, 1.0f / 60.0f, 2, pass == 2 ? 1 : 2, std::max(1, counts[pass]), dispatch, counters, contact_buffer, body_buffer, materials, 1.0f, -1, -1, 1.0f, pass == 4);
				if (pass == 1)
					retained_capacity = resolver.m_max_contacts;
				else if (pass > 1)
					PR_EXPECT(resolver.m_max_contacts == retained_capacity && retained_capacity > std::max(1, counts[pass]));

				auto batches = job.m_readback.Alloc<DispatchArguments>(MaxColours);
				auto mask = job.m_readback.Alloc<uint32_t>(1);
				resolver.CopyOccupiedColours(job, mask);
				job.m_barriers.Transition(resolver.m_r_colour_dispatch.get(), D3D12_RESOURCE_STATE_COPY_SOURCE).Commit();
				job.m_cmd_list.CopyBufferRegion(batches, resolver.m_r_colour_dispatch.get());
				job.Run();
				PR_EXPECT(*mask.ptr<uint32_t>() == expected_masks[pass]);
				for (auto colour = 0; colour != MaxColours; ++colour)
				{
					auto const active = (expected_masks[pass] & (1u << colour)) != 0;
					auto const& args = batches.ptr<DispatchArguments>()[colour];
					PR_EXPECT(args.ThreadGroupCountX == (active ? 1U : 0U));
				}
			}
		}
	};

	// Hardware coverage for lossless CPU recording across small and large parallel contact grids.
	PRUnitTestClass(ResolveBatchRecordingTests)
	{
		// Native group barriers must preserve new colours beyond a stale head, including strided groups and retained cached support.
		PRUnitTestMethod(ColourTailMatchesInterop, Extended)
		{
			// All three colours are occupied; heads zero through two deliberately underestimate the current graph.
			for (auto head : std::array{0, 1, 2, MaxColours})
				TestClass_ResolveRootStateTests::CheckColours(3, 100, EColourSweep::PerColour, head);

			// The fused path shares the same occupied-mask walk but uses a different group width.
			TestClass_ResolveRootStateTests::CheckColours(3, 100, EColourSweep::Fused);
		}

		// One and several occupied colours retain the established independent shader oracle.
		PRUnitTestMethod(SmallColourSweepsMatchInterop, Extended)
		{
			// Exercise empty colour batches as well as updates to nonzero colour constants.
			TestClass_ResolveRootStateTests::CheckColours(1);
			TestClass_ResolveRootStateTests::CheckColours(3);
		}

		// Thousands of bodies still use a complete multi-group dispatch without small-world assumptions.
		PRUnitTestMethod(ThousandsOfBodiesMatchInterop, Extended)
		{
			// Cover 4,096 bodies and 3,072 contacts through position, velocity, and retained warm-start phases.
			TestClass_ResolveRootStateTests::CheckColours(3, 1024);
		}

		// The single-group fused sweep must reproduce the per-colour oracle, including contacts strided over several passes of the group.
		PRUnitTestMethod(FusedColourSweepsMatchInterop, Extended)
		{
			// Cover one colour, several colours, and more contacts than the group has threads.
			TestClass_ResolveRootStateTests::CheckColours(1, 1, EColourSweep::Fused);
			TestClass_ResolveRootStateTests::CheckColours(3, 1, EColourSweep::Fused);
			TestClass_ResolveRootStateTests::CheckColours(3, 100, EColourSweep::Fused);
		}
	};

	// Hardware coverage for GPU-counted contact sorting with retained allocation and changing current-pass limits.
	PRUnitTestClass(ResolveLiveContactSortTests)
	{
		// Empty, sparse, partial-partition and dense inputs must sort only live keys and preserve the inactive suffix.
		PRUnitTestMethod(RetainedCapacitySortsOnlyLiveContacts, Extended)
		{
			// Isolate key generation and sorting from impulse solving, while using the production root bindings and indirect dispatch.
			using namespace pr::compute;
			auto& gpu = SharedTestGpu();
			auto& job = gpu.m_job;
			auto config = EngineConfig{};
			config.solver_iterations = 0;
			config.push_out_iterations = 0;
			config.warm_start_scale = 0;
			config.contact_sort_propagation_scale = 0;
			auto resolver = GpuResolver{gpu, config, &SharedTestShaderCache()};
			auto const capacity = 65536;
			auto shape = collision::ShapeBox{v4{1, 1, 1, 0}};
			auto body = RigidBody{&shape, m4x4::Identity(), Inertia::Box(shape.m_radius, 1.0f)};
			auto stationary = PackDynamics(body, 1);
			body.VelocityWS(v4::Zero(), v4{0, 0, 1, 0});
			auto bodies = std::array{PackDynamics(body, 0), stationary};
			auto contacts = std::vector<GpuResolveContact>(capacity, GpuResolveContact{
				.axis = v4::ZAxis(),
				.contact_point = v4::Origin(),
				.manifold = {v4::Origin()},
				.b2a = m4x4::Identity(),
				.body_idx_a = 0,
				.body_idx_b = 1,
				.feature = 1,
			});
			auto materials = std::array{GpuMaterial{}};
			for (auto index = 0; index != capacity; ++index)
			{
				// Repeated, exactly representable depths give distinct negative collision times and equal-key stability across partitions.
				contacts[index].depth = static_cast<float>((index * 17 + index / 5) % 7) / 1024.0f;
			}
			auto counters = gpu.CreateResource(ResDesc::Buf<GpuCollisionCounters>(1, {}), job, "Test:KeyCounters");
			auto contact_buffer = gpu.CreateResource(ResDesc::Buf<GpuResolveContact>(capacity, {}).usage(EUsage::UnorderedAccess), job, "Test:KeyContacts");
			auto body_buffer = gpu.CreateResource(ResDesc::Buf<GpuRigidBody>(2, {}).usage(EUsage::UnorderedAccess), job, "Test:KeyBodies");
			auto dispatch = gpu.CreateResource(ResDesc::Buf<D3D12_DISPATCH_ARGUMENTS>(1, {}), job, "Test:KeyDispatch");
			auto upload = [&]<typename Container>(ID3D12Resource* resource, Container const& values)
			{
				// Own each upload until this job's ordinary completion fence.
				using Value = typename Container::value_type;
				auto allocation = job.m_upload.Alloc<Value>(isize(values));
				memcpy(allocation.template ptr<Value>(), values.data(), values.size() * sizeof(Value));
				job.m_barriers.Transition(resource, D3D12_RESOURCE_STATE_COPY_DEST).Commit();
				job.m_cmd_list.CopyBufferRegion(resource, 0, allocation);
			};
			upload(contact_buffer.get(), contacts);
			auto const poison = std::vector<float>(capacity, -12345.0f);
			auto const poison_order = std::vector<uint32_t>(capacity, 0xdeadbeefU);
			ID3D12Resource const* sort_scratch = nullptr;
			ID3D12Resource const* payload_scratch = nullptr;
			for (auto count : {capacity, 0, 1, 63, 64, 65, 4097, 7679, 7680, 7681, capacity, 0, 17})
			{
				// Grow once, then retain the large allocation while the current pass becomes compact, including a clamped attempted-count case.
				upload(body_buffer.get(), bodies);
				upload(counters.get(), std::array{GpuCollisionCounters{.contact_count = count == 4097 ? count + 17 : count}});
				upload(dispatch.get(), std::array{D3D12_DISPATCH_ARGUMENTS{
					.ThreadGroupCountX = static_cast<UINT>(std::max(1, (count + ResolveThreadCount - 1) / ResolveThreadCount)),
					.ThreadGroupCountY = 1,
					.ThreadGroupCountZ = 1,
				}});
				if (resolver.m_r_contact_times != nullptr)
				{
					// Poison both streams: any capacity-wide work would either move this prefix poison or overwrite the untouched suffix.
					upload(resolver.m_r_contact_times.get(), poison);
					upload(resolver.m_r_contact_order.get(), poison_order);
				}

				// Read the actual indirect records as well as the streams so correct output cannot conceal capacity-wide dispatch.
				resolver.Resolve(job, 1.0f / 60.0f, 2, 2, std::max(1, count), dispatch, counters, contact_buffer, body_buffer, materials);
				auto keys = job.m_readback.Alloc<float>(capacity);
				auto order = job.m_readback.Alloc<uint32_t>(capacity);
				auto arguments = job.m_readback.Alloc<uint32_t>(ContactSorter::IndirectArgumentBytes / sizeof(uint32_t));
				auto batches = job.m_readback.Alloc<DispatchArguments>(MaxColours);
				job.m_barriers.Transition(resolver.m_r_contact_times.get(), D3D12_RESOURCE_STATE_COPY_SOURCE);
				job.m_barriers.Transition(resolver.m_r_contact_order.get(), D3D12_RESOURCE_STATE_COPY_SOURCE);
				job.m_barriers.Transition(resolver.m_contact_sorter.m_indirect_arguments.get(), D3D12_RESOURCE_STATE_COPY_SOURCE).Commit();
				job.m_cmd_list.CopyBufferRegion(keys, resolver.m_r_contact_times.get());
				job.m_cmd_list.CopyBufferRegion(order, resolver.m_r_contact_order.get());
				job.m_cmd_list.CopyBufferRegion(arguments, resolver.m_contact_sorter.m_indirect_arguments.get());
				job.m_barriers.Transition(resolver.m_r_colour_dispatch.get(), D3D12_RESOURCE_STATE_COPY_SOURCE).Commit();
				job.m_cmd_list.CopyBufferRegion(batches, resolver.m_r_colour_dispatch.get());
				job.Run();

				// A shared dynamic pair needs one colour per contact, then the established serial fallback. Empty frames must clear every retained argument.
				for (auto colour = 0; colour != MaxColours; ++colour)
				{
					auto const& args = batches.ptr<DispatchArguments>()[colour];
					auto const overflow = count > MaxColours;
					auto const occupied = !overflow && colour < count;
					PR_EXPECT(args.ThreadGroupCountX == (overflow ? (colour == 0 ? 1U : 0U) : (occupied ? 1U : 0U)));
					PR_EXPECT(args.ThreadGroupCountY == 1 && args.ThreadGroupCountZ == 1);
				}

				// With unit relative speed and penetration below one step of motion, earlier collision times correspond to greater depth.
				auto expected = std::vector<uint32_t>(count);
				std::iota(expected.begin(), expected.end(), 0U);
				std::stable_sort(expected.begin(), expected.end(), [&](auto lhs, auto rhs)
				{
					return contacts[lhs].depth > contacts[rhs].depth;
				});
				for (auto index = 0; index != capacity; ++index)
				{
					// Inactive storage must stay untouched even when its keys would sort before every live key.
					if (index < count)
					{
						PR_EXPECT(order.ptr<uint32_t>()[index] == expected[index]);
						PR_EXPECT(FEqlAbsolute(keys.ptr<float>()[index], -contacts[expected[index]].depth, 1.0e-7f));
					}
					else
					{
						PR_EXPECT(keys.ptr<float>()[index] == poison[index]);
						PR_EXPECT(order.ptr<uint32_t>()[index] == poison_order[index]);
					}
				}

				// The tile and merge records must use the clamped live count, including zero work after a full-capacity pass.
				// Merge records cover the passes the bound clamp could need; only the trailing passes the live count needs have groups.
				auto const pass_count = [](int n)
				{
					auto const tiles = static_cast<uint32_t>((n + ContactSorter::TileSize - 1) / ContactSorter::TileSize);
					return tiles > 1 ? std::bit_width(tiles - 1) : 0;
				};
				auto const stride = ContactSorter::IndirectArgumentStride / sizeof(uint32_t);
				auto const* records = arguments.ptr<uint32_t>();
				auto const tiles = static_cast<uint32_t>((count + ContactSorter::TileSize - 1) / ContactSorter::TileSize);
				auto const passes = pass_count(count);
				auto const max_passes = pass_count(std::max(1, count));
				PR_EXPECT(records[0] == static_cast<uint32_t>(count) && records[2] == static_cast<uint32_t>(passes & 1));
				PR_EXPECT(records[4] == tiles && records[5] == 1 && records[6] == 1);
				for (auto k = 0; k != max_passes; ++k)
				{
					auto const* record = records + (1 + k) * stride;
					auto const live = k + passes >= max_passes;
					PR_EXPECT(record[0] == static_cast<uint32_t>(count));
					PR_EXPECT(record[1] == (live ? ContactSorter::TileSize << (k + passes - max_passes) : 0U));
					PR_EXPECT(record[4] == (live ? static_cast<uint32_t>((count + ContactSorter::MergeThreads - 1) / ContactSorter::MergeThreads) : 0U));
				}

				// Shrinking and regrowing the current-pass clamp must not churn the retained scratch allocations.
				auto const& sorter = resolver.m_contact_sorter;
				if (sort_scratch == nullptr)
				{
					sort_scratch = sorter.m_sort[1].get();
					payload_scratch = sorter.m_payload[1].get();
				}
				PR_EXPECT(sorter.m_sort[1].get() == sort_scratch && sorter.m_payload[1].get() == payload_scratch);
				PR_EXPECT(sorter.m_size == std::max(1, count));
			}
		}

		// Stable sorting must preserve physical output for small scenes and thousands of bodies with retained warm-start impulses.
		PRUnitTestMethod(SolverOutputMatchesInterop, Extended)
		{
			TestClass_ResolveRootStateTests::CheckColours(1);
			TestClass_ResolveRootStateTests::CheckColours(3);
			TestClass_ResolveRootStateTests::CheckColours(3, 1024);
		}
	};

	PRUnitTestClass(ResolveInteropRunnerTests)
	{
		PRUnitTestMethod(ContactPriorityScoresNewtonCradleOrder, Extended)
		{
			auto settings = ContactPrioritySettings{};
			settings.m_depth_bias = 0.0f;

			auto bodies = std::vector<ContactPriorityBody>(11);
			for (int body_idx = 0; body_idx != isize(bodies); ++body_idx)
			{
				bodies[body_idx].m_position_ws = v4{static_cast<float>(body_idx), 0, 0, 1};
				bodies[body_idx].m_inv_mass = 1.0f;
			}
			bodies[0].m_velocity_ws = v4{10, 0, 0, 0};

			auto contacts = std::vector<ContactPriorityContact>{};
			for (int contact_idx = 0; contact_idx != 10; ++contact_idx)
			{
				contacts.push_back(ContactPriorityContact{
					.m_body_idx_a = contact_idx,
					.m_body_idx_b = contact_idx + 1,
					.m_axis_ws = v4{1, 0, 0, 0},
					.m_point_ws = v4{static_cast<float>(contact_idx) + 0.5f, 0, 0, 1},
				});
			}

			auto ideal_order = std::vector<int>(contacts.size());
			std::iota(ideal_order.begin(), ideal_order.end(), 0);
			auto reversed_order = ideal_order;
			std::reverse(reversed_order.begin(), reversed_order.end());

			auto const ideal = EvaluateContactPriority(settings, bodies, contacts, ideal_order);
			auto const reversed = EvaluateContactPriority(settings, bodies, contacts, reversed_order);
			auto const priority_order = ContactPriorityOrder(settings, bodies, contacts);

			PR_EXPECT(ideal.m_total_help_weight > 0.0f);
			PR_EXPECT(ideal.m_score > 0.99f);
			PR_EXPECT(reversed.m_score < 0.01f);
			PR_EXPECT(priority_order == ideal_order);
		}

		PRUnitTestMethod(ContactPriorityScoresSupportLoadOrder, Extended)
		{
			auto settings = ContactPrioritySettings{};
			settings.m_depth_bias = 0.0f;

			auto bodies = std::vector<ContactPriorityBody>(3);
			bodies[0].m_position_ws = v4{0, 0, -1, 1};
			bodies[1].m_position_ws = v4{0, 0, 0, 1};
			bodies[2].m_position_ws = v4{0, 0, 1, 1};
			bodies[0].m_inv_mass = 0.0f;
			bodies[1].m_inv_mass = 1.0f;
			bodies[2].m_inv_mass = 1.0f;
			bodies[2].m_velocity_ws = v4{0, 0, -10, 0};

			auto contacts = std::vector<ContactPriorityContact>{
				ContactPriorityContact{
					.m_body_idx_a = 1,
					.m_body_idx_b = 0,
					.m_axis_ws = v4{0, 0, -1, 0},
					.m_point_ws = v4{0, 0, -0.5f, 1},
				},
				ContactPriorityContact{
					.m_body_idx_a = 1,
					.m_body_idx_b = 2,
					.m_axis_ws = v4{0, 0, +1, 0},
					.m_point_ws = v4{0, 0, +0.5f, 1},
				},
			};

			auto load_first_order = std::vector<int>{1, 0};
			auto ground_first_order = std::vector<int>{0, 1};

			auto const load_first = EvaluateContactPriority(settings, bodies, contacts, load_first_order);
			auto const ground_first = EvaluateContactPriority(settings, bodies, contacts, ground_first_order);
			auto const priority_order = ContactPriorityOrder(settings, bodies, contacts);

			PR_EXPECT(load_first.m_total_help_weight > 0.0f);
			PR_EXPECT(load_first.m_score > 0.99f);
			PR_EXPECT(ground_first.m_score < 0.01f);
			PR_EXPECT(priority_order == load_first_order);
		}

		PRUnitTestMethod(ContactPrioritySortsInteropCradleContacts, Extended)
		{
			auto config = EngineConfig{};
			config.push_out_iterations = 0;
			config.solver_iterations = 0;
			config.contact_sort_shock_iterations = 16;

			auto box = collision::ShapeBox{v4{0.5f, 0.5f, 0.5f, 0}};
			auto rbodies = std::vector<RigidBody>{};
			for (int body_idx = 0; body_idx != 11; ++body_idx)
			{
				rbodies.push_back(RigidBody{&box, m4x4::Translation(static_cast<float>(body_idx), 0, 0), Inertia::Box(box.m_radius, 1.0f)});
				rbodies.back().VelocityWS(v4::Zero(), body_idx == 0 ? v4{10, 0, 0, 0} : v4::Zero());
			}

			auto bodies = std::vector<GpuRigidBody>{};
			for (int body_idx = 0; body_idx != isize(rbodies); ++body_idx)
				bodies.push_back(PackDynamics(rbodies[body_idx], 0));

			auto contacts = std::vector<GpuResolveContact>{};
			for (int contact_idx = 0; contact_idx != 10; ++contact_idx)
			{
				auto const& body_a = rbodies[contact_idx];
				auto const& body_b = rbodies[contact_idx + 1];
				auto const contact_point = v4{0.5f, 0, 0, 1};
				contacts.push_back(GpuResolveContact{
					.axis = v4{1, 0, 0, 0},
					.contact_point = contact_point,
					.manifold = {contact_point},
					.b2a = InvertOrthonormal(body_a.O2W()) * body_b.O2W(),
					.body_idx_a = contact_idx,
					.body_idx_b = contact_idx + 1,
					.mat_id_a = 0,
					.mat_id_b = 0,
					.depth = 0.0f,
					.feature = 1,
				});
			}
			auto materials = std::vector<GpuMaterial>{
				GpuMaterial{
					.friction_static = 0.0f,
					.elasticity_norm = 0.0f,
				},
			};

			auto runner = ResolveInteropRunner{config};
			auto buffers = ResolveRunnerBuffers{
				.m_dt = 1.0f / 60.0f,
				.m_bodies = bodies,
				.m_contacts = contacts,
				.m_materials = materials,
			};
			runner.Load(buffers);
			runner.ComputeCollisionTimes();
			runner.ComputeShockRanks();
			runner.SortContacts();

			for (int contact_idx = 0; contact_idx != isize(contacts); ++contact_idx)
				PR_EXPECT(runner.ContactOrder()[contact_idx] == static_cast<uint32_t>(contact_idx));

			auto const priority = runner.ContactPriority();
			PR_EXPECT(priority.m_score > 0.99f);
		}

		PRUnitTestMethod(ContactPriorityParallelPropagatesAlongChain, Extended)
		{
			auto config = EngineConfig{};
			config.push_out_iterations = 0;
			config.solver_iterations = 0;
			config.contact_sort_shock_iterations = 16;

			auto box = collision::ShapeBox{v4{0.5f, 0.5f, 0.5f, 0}};
			auto rbodies = std::vector<RigidBody>{};
			for (int body_idx = 0; body_idx != 4; ++body_idx)
			{
				rbodies.push_back(RigidBody{&box, m4x4::Translation(static_cast<float>(body_idx), 0, 0), Inertia::Box(box.m_radius, 1.0f)});
				rbodies.back().VelocityWS(v4::Zero(), body_idx == 0 ? v4{10, 0, 0, 0} : v4::Zero());
			}

			auto bodies = std::vector<GpuRigidBody>{};
			for (int body_idx = 0; body_idx != isize(rbodies); ++body_idx)
				bodies.push_back(PackDynamics(rbodies[body_idx], 0));

			auto contacts = std::vector<GpuResolveContact>{};
			for (int contact_idx = 0; contact_idx != 3; ++contact_idx)
			{
				auto const& body_a = rbodies[contact_idx];
				auto const& body_b = rbodies[contact_idx + 1];
				auto const contact_point = v4{0.5f, 0, 0, 1};
				contacts.push_back(GpuResolveContact{
					.axis = v4{1, 0, 0, 0},
					.contact_point = contact_point,
					.manifold = {contact_point},
					.b2a = InvertOrthonormal(body_a.O2W()) * body_b.O2W(),
					.body_idx_a = contact_idx,
					.body_idx_b = contact_idx + 1,
					.mat_id_a = 0,
					.mat_id_b = 0,
					.depth = 0.0f,
					.feature = 1,
				});
			}
			auto materials = std::vector<GpuMaterial>{
				GpuMaterial{
					.friction_static = 0.0f,
					.elasticity_norm = 0.0f,
				},
			};
			auto buffers = ResolveRunnerBuffers{
				.m_dt = 1.0f / 60.0f,
				.m_bodies = bodies,
				.m_contacts = contacts,
				.m_materials = materials,
			};

			auto runner = ResolveInteropRunner{config};
			runner.Load(buffers);
			runner.ComputeCollisionTimes();
			runner.ComputeShockRanks();

			PR_EXPECT(runner.ContactTimes()[1] < -1e-4f);
			PR_EXPECT(runner.ContactTimes()[2] < -1e-4f);
		}

		PRUnitTestMethod(ContactPrioritySortsInteropSupportContactsBottomToTop, Extended)
		{
			auto config = EngineConfig{};
			config.push_out_iterations = 0;
			config.solver_iterations = 0;
			config.contact_sort_shock_iterations = 16;

			auto box = collision::ShapeBox{v4{0.5f, 0.5f, 0.5f, 0}};
			auto ground = collision::ShapeBox{v4{5.0f, 5.0f, 0.5f, 0}};
			auto rbodies = std::vector<RigidBody>{};
			rbodies.push_back(RigidBody{&ground, m4x4::Translation(0, 0, -0.5f), Inertia::Infinite()});
			for (int body_idx = 0; body_idx != 4; ++body_idx)
			{
				rbodies.push_back(RigidBody{&box, m4x4::Translation(0, 0, 0.5f + static_cast<float>(body_idx)), Inertia::Box(box.m_radius, 1.0f)});
				rbodies.back().GravityWS(v4{0, 0, -9.81f, 0});
			}

			auto bodies = std::vector<GpuRigidBody>{};
			for (int body_idx = 0; body_idx != isize(rbodies); ++body_idx)
				bodies.push_back(PackDynamics(rbodies[body_idx], 0));

			auto contacts = std::vector<GpuResolveContact>{
				GpuResolveContact{
					.axis = v4{0, 0, +1, 0},
					.contact_point = v4{0, 0, +0.5f, 1},
					.b2a = InvertOrthonormal(rbodies[3].O2W()) * rbodies[4].O2W(),
					.body_idx_a = 3,
					.body_idx_b = 4,
					.mat_id_a = 0,
					.mat_id_b = 0,
					.feature = 1,
				},
				GpuResolveContact{
					.axis = v4{0, 0, +1, 0},
					.contact_point = v4{0, 0, +0.5f, 1},
					.b2a = InvertOrthonormal(rbodies[2].O2W()) * rbodies[3].O2W(),
					.body_idx_a = 2,
					.body_idx_b = 3,
					.mat_id_a = 0,
					.mat_id_b = 0,
					.feature = 1,
				},
				GpuResolveContact{
					.axis = v4{0, 0, +1, 0},
					.contact_point = v4{0, 0, +0.5f, 1},
					.b2a = InvertOrthonormal(rbodies[1].O2W()) * rbodies[2].O2W(),
					.body_idx_a = 1,
					.body_idx_b = 2,
					.mat_id_a = 0,
					.mat_id_b = 0,
					.feature = 1,
				},
				GpuResolveContact{
					.axis = v4{0, 0, -1, 0},
					.contact_point = v4{0, 0, -0.5f, 1},
					.b2a = InvertOrthonormal(rbodies[1].O2W()) * rbodies[0].O2W(),
					.body_idx_a = 1,
					.body_idx_b = 0,
					.mat_id_a = 0,
					.mat_id_b = 0,
					.feature = 1,
				},
			};
			auto materials = std::vector<GpuMaterial>{
				GpuMaterial{
					.friction_static = 0.0f,
					.elasticity_norm = 0.0f,
				},
			};

			auto runner = ResolveInteropRunner{config};
			auto buffers = ResolveRunnerBuffers{
				.m_dt = 1.0f / 60.0f,
				.m_bodies = bodies,
				.m_contacts = contacts,
				.m_materials = materials,
			};
			runner.Load(buffers);
			runner.ComputeCollisionTimes();
			runner.ComputeShockRanks();
			runner.SortContacts();

			auto const expected_order = std::array<uint32_t, 4>{3, 2, 1, 0};
			for (int order_idx = 0; order_idx != isize(expected_order); ++order_idx)
				PR_EXPECT(runner.ContactOrder()[order_idx] == expected_order[order_idx]);
		}

		PRUnitTestMethod(SplitPositionSolveSeparatesBodies, Extended)
		{
			auto config = EngineConfig{};
			config.solver_iterations = 0;

			auto box = collision::ShapeBox{v4{1, 1, 1, 0}};
			auto body_a = RigidBody{&box, m4x4::Identity(), Inertia::Box(box.m_radius, 1.0f)};
			auto body_b = RigidBody{&box, m4x4::Translation(0.9f, 0, 0), Inertia::Box(box.m_radius, 1.0f)};
			auto bodies = std::vector<GpuRigidBody>{
				PackDynamics(body_a, 0),
				PackDynamics(body_b, 0),
			};

			auto contacts = std::vector<GpuResolveContact>{
				GpuResolveContact{
					.axis = v4{1, 0, 0, 0},
					.contact_point = v4{0.45f, 0, 0, 1},
					.b2a = InvertOrthonormal(body_a.O2W()) * body_b.O2W(),
					.body_idx_a = 0,
					.body_idx_b = 1,
					.mat_id_a = 0,
					.mat_id_b = 0,
					.depth = 0.1f,
				},
			};
			auto materials = std::vector<GpuMaterial>{
				GpuMaterial{
					.friction_static = 0.0f,
					.elasticity_norm = 0.0f,
				},
			};

			auto runner = ResolveInteropRunner{config};
			runner.Run(ResolveRunnerBuffers{
				.m_dt = 1.0f / 60.0f,
				.m_bodies = bodies,
				.m_contacts = contacts,
				.m_materials = materials,
			});

			auto total_correction = config.position_baumgarte * (contacts[0].depth - config.position_slop);
			auto expected_shift = 0.5f * total_correction;
			PR_EXPECT(FEqlAbsolute(bodies[0].o2w.pos.x, -expected_shift, 1e-5f));
			PR_EXPECT(FEqlAbsolute(bodies[1].o2w.pos.x, 0.9f + expected_shift, 1e-5f));
			PR_EXPECT(runner.Colours()[0] == 0);
			PR_EXPECT(runner.ContactOrder()[0] == 0);
		}

		PRUnitTestMethod(ColourExhaustionUsesCoherentFallback, Extended)
		{
			// Disable unrelated corrections so the final contact's velocity impulse is the only observable solver change.
			auto config = EngineConfig{};
			config.push_out_iterations = 0;
			config.solver_iterations = 1;
			config.velocity_baumgarte = 0.0f;
			config.contact_sort_propagation_scale = 0.0f;
			config.warm_start_scale = 0.0f;

			// One dynamic hub and 33 static leaves require 33 edge colours because every contact shares the hub.
			auto box = collision::ShapeBox{v4{1, 1, 1, 0}};
			auto hub = RigidBody{&box, m4x4::Identity(), Inertia::Box(box.m_radius, 1.0f)};
			auto leaf = RigidBody{&box, m4x4::Identity(), Inertia::Infinite()};
			hub.VelocityWS(v4::Zero(), v4{4, 0, 0, 0});

			auto bodies = std::vector<GpuRigidBody>{};
			bodies.reserve(MaxColours + 2);
			bodies.push_back(PackDynamics(hub, 0));
			for (int leaf_idx = 0; leaf_idx != MaxColours + 1; ++leaf_idx)
				bodies.push_back(PackDynamics(leaf, leaf_idx + 1));

			// The first 32 contacts are separating but still consume colours. The final contact is closing, so its impulse proves the overflow fallback ran.
			auto contacts = std::vector<GpuResolveContact>{};
			contacts.reserve(MaxColours + 1);
			for (int contact_idx = 0; contact_idx != MaxColours + 1; ++contact_idx)
			{
				auto const axis = contact_idx != MaxColours ? v4{-1, 0, 0, 0} : v4{+1, 0, 0, 0};
				contacts.push_back(GpuResolveContact{
					.axis = axis,
					.contact_point = v4{0, 0, 0, 1},
					.manifold = {v4{0, 0, 0, 1}},
					.b2a = m4x4::Identity(),
					.body_idx_a = 0,
					.body_idx_b = contact_idx + 1,
					.mat_id_a = 0,
					.mat_id_b = 0,
					.feature = 1,
				});
			}
			auto materials = std::vector<GpuMaterial>{
				GpuMaterial{
					.friction_static = 0.0f,
					.elasticity_norm = 0.5f,
				},
			};
			auto buffers = ResolveRunnerBuffers{
				.m_dt = 1.0f / 60.0f,
				.m_bodies = bodies,
				.m_contacts = contacts,
				.m_materials = materials,
			};
			auto gpu_bodies = bodies;
			auto const gpu_initial = bodies;
			auto const gpu_contacts = contacts;

			// Assign colours in declaration order so the closing contact is the first edge that cannot acquire a free bit.
			auto runner = ResolveInteropRunner{config};
			runner.Load(buffers);
			runner.ComputeCollisionTimes();
			runner.AssignColours();

			// Overflow invalidates every partial colour so later parallel dispatches cannot repeat work already handled by the serial colour-zero sweep.
			for (auto const colour : runner.Colours())
				PR_EXPECT(colour == MaxColours);

			PR_EXPECT(runner.ColourOverflow());

			// Colour zero owns the serial overflow sweep. The closing sentinel contact must still reduce the hub's positive x momentum.
			auto const momentum_before = bodies[0].momentum_lin.x;
			runner.ResolveVelocity(0);
			runner.Store(buffers);
			PR_EXPECT(std::isfinite(bodies[0].momentum_lin.x));
			PR_EXPECT(bodies[0].momentum_lin.x < momentum_before);

			// Run the complete production D3D12 path to prove its sorted graph also selects the fallback and resolves the enabled closing contact.
			auto& gpu = SharedTestGpu();
			auto reference = v4{};
			for (auto head : std::array{MaxColours, 0, 2})
			{
				// Full-head, all-tail and mixed scheduling must execute the overflow sweep exactly once.
				auto gpu_resolver = GpuResolver{gpu, config, &SharedTestShaderCache()};
				gpu_resolver.m_colour_head = head;
				gpu_bodies = gpu_initial;
				gpu_resolver.Resolve(gpu.m_job, buffers.m_dt, gpu_contacts, gpu_bodies, materials);
				gpu.m_job.m_barriers.Transition(gpu_resolver.m_r_colours.get(), D3D12_RESOURCE_STATE_COPY_SOURCE);
				gpu.m_job.m_barriers.Commit();
				auto overflow_readback = gpu.m_job.m_readback.Alloc<uint32_t>(2);
				gpu.m_job.m_cmd_list.CopyBufferRegion(overflow_readback, gpu_resolver.m_r_colours.get(), gpu_resolver.m_max_contacts * sizeof(uint32_t));
				gpu.m_job.m_barriers.Transition(gpu_resolver.m_r_colours.get(), D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
				gpu.m_job.m_barriers.Commit();
				gpu.m_job.Run();
				PR_EXPECT(overflow_readback.ptr<uint32_t>()[0] != 0);
				PR_EXPECT(overflow_readback.ptr<uint32_t>()[1] == 0);
				PR_EXPECT(std::isfinite(gpu_bodies[0].momentum_lin.x));
				PR_EXPECT(gpu_bodies[0].momentum_lin.x < momentum_before);
				if (head == MaxColours)
					reference = gpu_bodies[0].momentum_lin;
				else
					PR_EXPECT(FEqlAbsolute(gpu_bodies[0].momentum_lin, reference, 1e-6f));

			}

			// Restitution makes a repeated sweep observably different; an idempotent zero-velocity fixture would not detect repetition.
			config.solver_iterations = 2;
			auto twice = GpuResolver{gpu, config, &SharedTestShaderCache()};
			gpu_bodies = gpu_initial;
			twice.Resolve(gpu.m_job, buffers.m_dt, gpu_contacts, gpu_bodies, materials);
			PR_EXPECT(!FEqlAbsolute(gpu_bodies[0].momentum_lin, reference, 1e-6f));
		}

		PRUnitTestMethod(RotatedBodyVelocityResolveUsesContactSpace, Extended)
		{
			auto config = EngineConfig{};
			config.push_out_iterations = 0;
			config.solver_iterations = 8;
			config.velocity_baumgarte = 0.0f;

			auto box = collision::ShapeBox{v4{1, 1, 1, 0}};
			auto ground = collision::ShapeBox{v4{10, 10, 0.5f, 0}};
			auto body_a = RigidBody{&box, m4x4::TransformDeg(10, 20, 30, v4{0, 0, 0.5f, 1}), Inertia::Box(box.m_radius, 1.0f)};
			auto body_b = RigidBody{&ground, m4x4::Translation(0, 0, -0.5f), Inertia::Infinite()};
			body_a.VelocityWS(v4::Zero(), v4{0, 0, -10.0f, 0});

			auto const w2a = InvertOrthonormal(body_a.O2W());
			auto const contact_point_ws = v4{0.15f, -0.1f, 0, 1};
			auto const axis_ws = v4{0, 0, -1, 0};
			auto const ke_before = body_a.KineticEnergy();
			auto bodies = std::vector<GpuRigidBody>{
				PackDynamics(body_a, 0),
				PackDynamics(body_b, 1),
			};
			auto contacts = std::vector<GpuResolveContact>{
				GpuResolveContact{
					.axis = w2a * axis_ws,
					.contact_point = w2a * contact_point_ws,
					.b2a = w2a * body_b.O2W(),
					.body_idx_a = 0,
					.body_idx_b = 1,
					.mat_id_a = 0,
					.mat_id_b = 0,
					.depth = 0.1f,
				},
			};
			auto materials = std::vector<GpuMaterial>{
				GpuMaterial{
					.friction_static = 0.0f,
					.elasticity_norm = 0.0f,
				},
			};

			auto runner = ResolveInteropRunner{config};
			runner.Run(ResolveRunnerBuffers{
				.m_dt = 1.0f / 60.0f,
				.m_bodies = bodies,
				.m_contacts = contacts,
				.m_materials = materials,
			});

			UnpackDynamics(bodies[0], body_a);
			auto const vel_after = body_a.VelocityWS();
			auto const vel_at_contact = vel_after.LinAt(contact_point_ws - body_a.CentreOfMassPositionWS());
			auto const closing_after = Dot3(-vel_at_contact, axis_ws);
			PR_EXPECT(vel_after.lin.z > -9.0f);
			PR_EXPECT(closing_after > -0.1f);
			PR_EXPECT(body_a.KineticEnergy() <= ke_before + 1e-4f);
		}

		PRUnitTestMethod(VelocityBiasSurvivesEnergyGuard, Extended)
		{
			auto config = EngineConfig{};
			config.push_out_iterations = 0;
			config.solver_iterations = 1;
			config.velocity_baumgarte = 0.2f;

			auto box = collision::ShapeBox{v4{1, 1, 1, 0}};
			auto ground = collision::ShapeBox{v4{10, 10, 0.5f, 0}};
			auto body_a = RigidBody{&box, m4x4::Translation(0, 0, 0.5f), Inertia::Box(box.m_radius, 1.0f)};
			auto body_b = RigidBody{&ground, m4x4::Translation(0, 0, -0.5f), Inertia::Infinite()};

			auto const contact_point_ws = v4{0.2f, -0.15f, 0, 1};
			auto const axis_ws = v4{0, 0, -1, 0};
			auto const w2a = InvertOrthonormal(body_a.O2W());
			auto bodies = std::vector<GpuRigidBody>{
				PackDynamics(body_a, 0),
				PackDynamics(body_b, 1),
			};
			auto contacts = std::vector<GpuResolveContact>{
				GpuResolveContact{
					.axis = w2a * axis_ws,
					.contact_point = w2a * contact_point_ws,
					.b2a = w2a * body_b.O2W(),
					.body_idx_a = 0,
					.body_idx_b = 1,
					.mat_id_a = 0,
					.mat_id_b = 0,
					.depth = 0.1f,
				},
			};
			auto materials = std::vector<GpuMaterial>{
				GpuMaterial{
					.friction_static = 0.0f,
					.elasticity_norm = 0.0f,
				},
			};

			auto runner = ResolveInteropRunner{config};
			runner.Run(ResolveRunnerBuffers{
				.m_dt = 1.0f / 60.0f,
				.m_bodies = bodies,
				.m_contacts = contacts,
				.m_materials = materials,
			});

			UnpackDynamics(bodies[0], body_a);
			auto const vel_after = body_a.VelocityWS();
			auto const vel_at_contact = vel_after.LinAt(contact_point_ws - body_a.CentreOfMassPositionWS());
			auto const sep_speed = Dot3(-vel_at_contact, axis_ws);
			PR_EXPECT(sep_speed > 0.5f);
		}

		// Preserve a legitimate energy-neutral restitution target while the passive-work guard rejects only numerical energy gain.
		PRUnitTestMethod(RestitutionSurvivesPassiveEnergyGuard, Quick)
		{
			auto config = EngineConfig{};
			config.push_out_iterations = 0;
			config.solver_iterations = 2;
			config.velocity_baumgarte = 0.0f;

			auto sphere = collision::ShapeSphere{0.5f};
			auto body_a = RigidBody{&sphere, m4x4::Translation(-0.5f, 0, 0), Inertia::Sphere(sphere.m_radius, 1.0f)};
			auto body_b = RigidBody{&sphere, m4x4::Translation(+0.5f, 0, 0), Inertia::Sphere(sphere.m_radius, 1.0f)};
			body_a.VelocityWS(v4::Zero(), +v4::XAxis());
			body_b.VelocityWS(v4::Zero(), -v4::XAxis());
			auto bodies = std::vector<GpuRigidBody>{
				PackDynamics(body_a, 0),
				PackDynamics(body_b, 1),
			};

			// The symmetric contact has a closed-form perfectly elastic result: equal masses exchange velocities without changing energy.
			auto const contact_point = v4{0.5f, 0, 0, 1};
			auto contacts = std::vector<GpuResolveContact>{
				GpuResolveContact{
					.axis = v4::XAxis(),
					.contact_point = contact_point,
					.manifold = {contact_point},
					.b2a = InvertOrthonormal(body_a.O2W()) * body_b.O2W(),
					.body_idx_a = 0,
					.body_idx_b = 1,
					.mat_id_a = 0,
					.mat_id_b = 0,
					.depth = 0.0f,
					.feature = 1,
				},
			};
			auto materials = std::vector<GpuMaterial>{
				GpuMaterial{
					.friction_static = 0.0f,
					.elasticity_norm = 1.0f,
				},
			};
			auto const energy_before = body_a.KineticEnergy() + body_b.KineticEnergy();

			auto runner = ResolveInteropRunner{config};
			runner.Run(ResolveRunnerBuffers{
				.m_dt = 1.0f / 60.0f,
				.m_bodies = bodies,
				.m_contacts = contacts,
				.m_materials = materials,
			});
			UnpackDynamics(bodies[0], body_a);
			UnpackDynamics(bodies[1], body_b);

			// A passive clamp that accidentally treats restitution as zero-target work would leave both normal velocities near zero.
			auto const energy_after = body_a.KineticEnergy() + body_b.KineticEnergy();
			PR_EXPECT(FEqlAbsolute(body_a.VelocityWS().lin.x, -1.0f, 2.0e-4f));
			PR_EXPECT(FEqlAbsolute(body_b.VelocityWS().lin.x, +1.0f, 2.0e-4f));
			PR_EXPECT(FEqlAbsolute(body_a.MomentumWS().lin.x + body_b.MomentumWS().lin.x, 0.0f, 2.0e-5f));
			PR_EXPECT(energy_after <= energy_before + 2.0e-4f);
			PR_EXPECT(energy_after >= energy_before - 2.0e-4f);
		}

		// Diagnostic: replicate the failing-frame state of BoxDropEnergyConservation around frame 100.
		// At that point the trace shows the rotated box at z=-0.32, vz=-8 m/s, with contact depth 0.55.
		// The bias should reverse vz to ~+5 m/s but it doesn't — body keeps falling.
		// This test runs ONE Resolve pass on that exact state and asserts vz separates.
		PRUnitTestMethod(BoxDropFailingFrameDiagnostic, Extended)
		{
			auto config = EngineConfig{};
			config.push_out_iterations = 0;     // isolate velocity solver
			config.solver_iterations = 1;       // ONE pass to see what happens
			config.velocity_baumgarte = 0.2f;
			config.penetration_slop = 0.005f;

			auto box = collision::ShapeBox{v4{0.5f, 0.65f, 0.9f, 0}};
			auto ground = collision::ShapeBox{v4{50.0f, 50.0f, 0.5f, 0}};

			// State as captured at frame ~100 of the failing trace
			auto box_o2w = m4x4::Transform(RotationRad<m3x3>(constants<float>::tau_by_8, 0, 0), v4{-3.67f, 0, -0.32f, 1});
			auto body_a = RigidBody{&box, box_o2w, Inertia::Box(box.m_radius, 10.0f)};
			body_a.VelocityWS(v4::Zero(), v4{0.8f, 0, -8.38f, 0});

			auto body_b = RigidBody{&ground, m4x4::Translation(0, 0, -0.5f), Inertia::Infinite()};

			// Contact roughly matches what BoxVsBox SAT would produce: ground top normal in world.
			// Contact point = lowest box corner projected onto ground top.
			auto const contact_point_ws = v4{-3.67f, 0, 0, 1};
			auto const axis_ws = v4{0, 0, -1, 0};  // A=box → B=ground points DOWN
			auto const w2a = InvertOrthonormal(body_a.O2W());

			auto bodies = std::vector<GpuRigidBody>{
				PackDynamics(body_a, 0),
				PackDynamics(body_b, 1),
			};
			auto contacts = std::vector<GpuResolveContact>{
				GpuResolveContact{
					.axis = w2a * axis_ws,
					.contact_point = w2a * contact_point_ws,
					.b2a = w2a * body_b.O2W(),
					.body_idx_a = 0,
					.body_idx_b = 1,
					.mat_id_a = 0,
					.mat_id_b = 0,
					.depth = 0.55f,
					.collision_time = 0,
					.feature = 1,
				},
			};
			contacts[0].manifold[0] = w2a * contact_point_ws;
			auto materials = std::vector<GpuMaterial>{
				GpuMaterial{
					.friction_static = 0.0f,
					.elasticity_norm = 0.3f,
				},
			};

			auto const ke_before = body_a.KineticEnergy();
			auto const vz_before = body_a.VelocityWS().lin.z;

			// Step the simulation iteration-by-iteration to see how velocity evolves
			auto runner = ResolveInteropRunner{config};
			auto buffers = ResolveRunnerBuffers{
				.m_dt = 1.0f / 60.0f,
				.m_bodies = bodies,
				.m_contacts = contacts,
				.m_materials = materials,
			};
			runner.Load(buffers);
			runner.ComputeCollisionTimes();
			runner.SortContacts();
			runner.AssignColours();

			// Dump file
			auto dump_path = std::filesystem::path("C:/Users/paulryland/.copilot/session-state/1277a797-7dbe-4e04-9ffb-e2e396f6db2a/files/boxdrop_diag_frame.log");
			auto f = std::ofstream(dump_path);
			f << std::format("Failing-frame diagnostic: rotated box at deep penetration\n");
			f << std::format("  vz_before = {:.3f}, KE_before = {:.3f}\n", vz_before, ke_before);

			auto contact_pt_a = contacts[0].contact_point;
			auto axis_a = contacts[0].axis;
			f << std::format("  contact_pt_in_A = ({:.3f}, {:.3f}, {:.3f})\n", contact_pt_a.x, contact_pt_a.y, contact_pt_a.z);
			f << std::format("  axis_in_A      = ({:.3f}, {:.3f}, {:.3f})\n", axis_a.x, axis_a.y, axis_a.z);

			for (int iter = 0; iter != 8; ++iter)
			{
				for (int colour = 0; colour != MaxColours; ++colour)
					runner.ResolveVelocity(colour);

				runner.Store(buffers);
				UnpackDynamics(bodies[0], body_a);
				auto v = body_a.VelocityWS();
				f << std::format("  iter {}: vz={:.3f} vx={:.3f} omega=({:.3f},{:.3f},{:.3f}) KE={:.3f}\n",
					iter, v.lin.z, v.lin.x, v.ang.x, v.ang.y, v.ang.z, body_a.KineticEnergy());
			}
			f.close();

			runner.Store(buffers);
			UnpackDynamics(bodies[0], body_a);
			auto const vel_after = body_a.VelocityWS();
			auto const vz_after = vel_after.lin.z;

			// After resolve, body should be moving UP (vz > 0) — bias should overcome gravity.
			PR_EXPECT(vz_after > 0.0f);
		}
	};
	// Cache identity and exclusive storage ownership, independent of GPU insertion order.
	PRUnitTestClass(ResolveWarmStartCacheTests)
	{
		// Make one normal-impulse cache entry at a body-A-space point.
		static GpuResolveContact Contact(int body_a, int body_b, v4 point, float impulse)
		{
			return GpuResolveContact{
				.axis = v4::ZAxis(),
				.contact_point = point,
				.body_idx_a = body_a,
				.body_idx_b = body_b,
				.warmstart_impulse = v4{0, 0, impulse, 0},
			};
		}

		// Duplicate selection must be independent of all possible thread arrival orders.
		PRUnitTestMethod(DuplicateIdentitiesLoadIndependentlyOfInsertionOrder, Quick)
		{
			auto const contacts = std::array{
				Contact(1, 2, v4::Origin(), 3),
				Contact(1, 2, v4::Origin(), 2),
				Contact(1, 2, v4{0.5f, 0, 0, 1}, 5),
				Contact(3, 4, v4::Origin(), 7),
			};
			auto const absent = Contact(1, 2, v4{0, 0.5f, 0, 1}, 0);
			auto runner = ResolveInteropRunner{EngineConfig{}};
			auto order = std::array{0, 1, 2, 3};
			do
			{
				auto permuted = std::vector<GpuResolveContact>{};
				for (auto index : order)
					permuted.push_back(contacts[index]);

				auto cache = runner.StoreWarmStart(permuted, 8);
				auto scale = EngineConfig{}.warm_start_scale;
				PR_EXPECT(FEql(runner.LoadWarmStart(cache, contacts[0]), v4{0, 0, 2 * scale, 0}));
				PR_EXPECT(FEql(runner.LoadWarmStart(cache, contacts[2]), v4{0, 0, 5 * scale, 0}));
				PR_EXPECT(FEql(runner.LoadWarmStart(cache, contacts[3]), v4{0, 0, 7 * scale, 0}));
				PR_EXPECT(FEql(runner.LoadWarmStart(cache, absent), v4::Zero()));
			}
			while (std::ranges::next_permutation(order).found);
		}

		// A hash collision must not alias a different quantized contact point.
		PRUnitTestMethod(EqualHashKeyWithDifferentPointDoesNotMatch, Quick)
		{
			auto const contact = Contact(1, 2, v4{0.25f, 0, 0, 1}, 3);
			auto runner = ResolveInteropRunner{EngineConfig{}};
			auto cache = runner.StoreWarmStart(std::span{&contact, 1}, 4);
			PR_EXPECT(!FEql(runner.LoadWarmStart(cache, contact), v4::Zero()));
			for (auto& entry : cache)
			{
				if (entry.key != 0)
					++entry.point_key.x;
			}
			PR_EXPECT(FEql(runner.LoadWarmStart(cache, contact), v4::Zero()));
		}

		// Collision chains longer than a wave must retain every independently owned entry.
		PRUnitTestMethod(LongDuplicateChainsNeverSaturate, Quick)
		{
			auto contacts = std::vector<GpuResolveContact>{};
			for (int index = 0; index != 48; ++index)
				contacts.push_back(Contact(1, 2, v4::Origin(), 10.0f + static_cast<float>((index * 7) % 48)));

			auto runner = ResolveInteropRunner{EngineConfig{}};
			auto forward = runner.StoreWarmStart(contacts, 128);
			std::ranges::reverse(contacts);
			auto reversed = runner.StoreWarmStart(contacts, 128);
			auto stored = std::ranges::count_if(forward, [](GpuWarmStartEntry const& entry)
			{
				return entry.key != 0;
			});
			PR_EXPECT(stored == 48);
			auto scale = EngineConfig{}.warm_start_scale;
			PR_EXPECT(FEql(runner.LoadWarmStart(forward, contacts[0]), v4{0, 0, 10 * scale, 0}));
			PR_EXPECT(FEql(runner.LoadWarmStart(forward, contacts[0]), runner.LoadWarmStart(reversed, contacts[0])));
		}

		// Concurrent native cache writers must claim separate entries even when all identities are equal.
		PRUnitTestMethod(NativeDuplicateWritersOwnDistinctSlots, Extended)
		{
			auto config = EngineConfig{};
			config.solver_iterations = 0;
			config.push_out_iterations = 0;
			config.contact_sort_propagation_scale = 0;
			config.warm_start_scale = 1;
			auto& gpu = SharedTestGpu();
			auto& job = gpu.m_job;
			auto resolver = GpuResolver{gpu, config, &SharedTestShaderCache()};
			auto shape = collision::ShapeBox{v4{1, 1, 1, 0}};
			auto body = RigidBody{&shape, m4x4::Identity(), Inertia::Box(shape.m_radius, 10)};
			auto wall = RigidBody{&shape, m4x4::Identity(), Inertia::Infinite()};
			body.VelocityWS(v4::Zero(), v4{0, 0, 100, 0});
			auto initial = std::array{PackDynamics(body, 0), PackDynamics(wall, 1)};
			auto contact = Contact(0, 1, v4::Origin(), 1);
			contact.feature = 1;
			contact.b2a = m4x4::Identity();
			contact.manifold[0] = v4::Origin();
			auto contacts = std::vector<GpuResolveContact>(48, contact);
			auto materials = std::array{GpuMaterial{.friction_static = 0, .elasticity_norm = 0}};
			auto actual = initial;
			resolver.Resolve(job, 1.0f / 60.0f, contacts, actual, materials);

			// Seed a known previous cache after allocation/reset. The next native pass loads and concurrently republishes all 48 supports.
			auto replay = ResolveInteropRunner{config};
			auto seed = replay.StoreWarmStart(contacts, resolver.m_warm_start_capacity);
			job.m_barriers.Transition(resolver.m_r_warm_start_prev.get(), D3D12_RESOURCE_STATE_COPY_DEST).Commit();
			UploadData<GpuWarmStartEntry>(job, resolver.m_r_warm_start_prev.get(), seed);
			actual = initial;
			resolver.Resolve(job, 1.0f / 60.0f, contacts, actual, materials);
			auto readback = job.m_readback.Alloc<GpuWarmStartEntry>(resolver.m_warm_start_capacity);
			job.m_barriers.Transition(resolver.m_r_warm_start_prev.get(), D3D12_RESOURCE_STATE_COPY_SOURCE).Commit();
			job.m_cmd_list.CopyBufferRegion(readback, resolver.m_r_warm_start_prev.get());
			job.Run();
			auto stored = 0;
			for (int index = 0; index != resolver.m_warm_start_capacity; ++index)
			{
				auto const& entry = readback.ptr<GpuWarmStartEntry>()[index];
				if (entry.key == 0)
					continue;

				++stored;
				PR_EXPECT(entry.body_idx_a == 0 && entry.body_idx_b == 1 && entry.child_key == 0);
				PR_EXPECT(entry.point_key.x == 0 && entry.point_key.y == 0 && entry.point_key.z == 0);
				PR_EXPECT(FEql(entry.impulse, v4::ZAxis()));
			}
			PR_EXPECT(stored == 48);
			PR_EXPECT(actual[0].momentum_lin.z < initial[0].momentum_lin.z);
		}
	};
}
#endif
