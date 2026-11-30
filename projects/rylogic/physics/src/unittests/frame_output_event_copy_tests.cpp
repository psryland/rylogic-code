//*********************************************
// Physics Engine
//  Copyright (C) Rylogic Ltd 2026
//*********************************************
#if PR_UNITTESTS
#include "pr/common/unittests.h"
#include "src/compute/articulation_midpoint_gpu.h"
#include "src/compute/constraint_solver_gpu.h"
#include "src/compute/coupled_constraint_velocity_gpu.h"
#include "src/compute/frame_output_gpu.h"
#include "src/compute/physics_types.h"
#include "src/unittests/shared_gpu.h"

namespace pr::physics::tests
{
	// Check that the GPU event copy writes exactly the retained events of the current frame into the readback.
	PRUnitTestClass(FrameOutputEventCopyTests)
	{
		// Write a header and events into the frame output as if the substeps had produced them.
		// 'feature_of' gives the feature for each event index, so each frame can use values that no other frame uses.
		template <typename FeatureOf>
		static void SeedEvents(Gpu& gpu, GpuFrameOutput& output, int count, int capacity, FeatureOf feature_of)
		{
			// Place known features in the GPU event queue without changing the production append path.
			auto header = gpu.m_job.m_upload.Alloc<GpuFrameOutputHeader>(1);
			*header.ptr<GpuFrameOutputHeader>() = GpuFrameOutputHeader{.event_count = count, .event_capacity = capacity};
			gpu.m_job.m_barriers.Transition(output.OutputResource(), D3D12_RESOURCE_STATE_COPY_DEST).Commit();
			gpu.m_job.m_cmd_list.CopyBufferRegion(output.OutputResource(), 0, header);
			if (count != 0)
			{
				// Events start immediately after the header in a frame without bodies.
				auto events = gpu.m_job.m_upload.Alloc<GpuCollisionEvent>(count);
				for (auto index = 0; index != count; ++index)
					events.ptr<GpuCollisionEvent>()[index].feature = feature_of(index);

				gpu.m_job.m_cmd_list.CopyBufferRegion(output.OutputResource(), sizeof(GpuFrameOutputHeader), events);
			}
			gpu.m_job.m_barriers.Transition(output.OutputResource(), D3D12_RESOURCE_STATE_UNORDERED_ACCESS).Commit();
		}

		// Exercise zero events and both sides of each copy-grid boundary, with a unique feature per frame so stale data from an earlier frame is detected.
		PRUnitTestMethod(EventCopyPreservesCountsAndOrder, Quick)
		{
			auto& gpu = SharedTestGpu();
			auto output = GpuFrameOutput{gpu};
			auto const capacity = 1500;
			for (auto count : {0, 1, 63, 64, 65, 127, 128, 129, 255, 256, 257, 511, 512, 513, 1023, 1024, 1025, 1499, 1500, 1, 0, 1500})
			{
				// Each frame encodes its own count in every feature value.
				auto feature_of = [count](int index) { return count * 10000 + index; };
				output.BeginFrame(gpu.m_job, 0, capacity, 1);
				SeedEvents(gpu, output, count, capacity, feature_of);
				auto readback = output.GatherAndReadback(gpu.m_job, 0, nullptr);
				gpu.m_job.Run();

				// Every retained event must hold this frame's value at its original position.
				PR_EXPECT(GpuFrameOutput::Header(readback).event_count == count);
				auto const copied = GpuFrameOutput::Events(readback);
				PR_EXPECT(copied.size() == capacity);
				for (auto index = 0; index != count; ++index)
				{
					if (copied[index].feature != feature_of(index))
						throw std::runtime_error(std::format("Event copy count {}, index {}: expected feature {}, got {}", count, index, feature_of(index), copied[index].feature));
				}
				PR_EXPECT(GpuFrameOutput::TransferredBytes(readback) == sizeof(GpuFrameOutputHeader) + count * sizeof(GpuCollisionEvent));
				PR_EXPECT(output.Stats().m_dispatch_count == 1);
				PR_EXPECT(output.Stats().m_readback_count == 1);
			}
		}

		// Keep fixed-position diagnostic records readable when the frame has no events.
		PRUnitTestMethod(ZeroEventsStillCopyFixedDiagnostics, Quick)
		{
			auto& gpu = SharedTestGpu();
			auto output = GpuFrameOutput{gpu};
			auto states = gpu.CreateResource(pr::compute::ResDesc::Buf<GpuConstraintBreakState>(1, {}).usage(pr::compute::EUsage::UnorderedAccess), gpu.m_job, "Physics:EventCopyTestBreakState");
			auto source = gpu.m_job.m_upload.Alloc<GpuConstraintBreakState>(1);
			*source.ptr<GpuConstraintBreakState>() = GpuConstraintBreakState{.generation = 1234};
			gpu.m_job.m_barriers.Transition(states.get(), D3D12_RESOURCE_STATE_COPY_DEST).Commit();
			gpu.m_job.m_cmd_list.CopyBufferRegion(states.get(), 0, source);
			auto breaks = GpuConstraintBreakOutput{.m_states = states.get(), .m_slot_count = 1};
			output.BeginFrame(gpu.m_job, 0, 1500, 1, GpuArticulationMidpointOutput{}, breaks, GpuCoupledConstraintFailureOutput{}, false);
			auto readback = output.GatherAndReadback(gpu.m_job, 0, nullptr, GpuArticulationMidpointOutput{}, breaks, GpuCoupledConstraintFailureOutput{});
			gpu.m_job.Run();

			PR_EXPECT(GpuFrameOutput::Header(readback).event_count == 0);
			PR_EXPECT(GpuFrameOutput::ConstraintBreaks(readback)[0].generation == 1234);
			PR_EXPECT(GpuFrameOutput::TransferredBytes(readback) == sizeof(GpuFrameOutputHeader) + sizeof(GpuConstraintBreakState));
		}

		// Frames without an event subscription need no copy shader, only the single whole-output copy.
		PRUnitTestMethod(NoEventCapacityUsesSingleCopy, Quick)
		{
			auto& gpu = SharedTestGpu();
			auto output = GpuFrameOutput{gpu};
			output.BeginFrame(gpu.m_job, 0, 0, 1);
			auto readback = output.GatherAndReadback(gpu.m_job, 0, nullptr);
			gpu.m_job.Run();

			PR_EXPECT(GpuFrameOutput::Header(readback).event_capacity == 0);
			PR_EXPECT(output.Stats().m_dispatch_count == 0);
			PR_EXPECT(output.Stats().m_readback_count == 1);
			PR_EXPECT(GpuFrameOutput::TransferredBytes(readback) == sizeof(GpuFrameOutputHeader));
		}

		// Copy large event counts at the default capacity, where the fixed copy grid must stride several times.
		PRUnitTestMethod(LargeEventCountsAreCopied, Quick)
		{
			// Sentinels at the first and last retained slots prove that the copy covers both ends.
			auto& gpu = SharedTestGpu();
			auto output = GpuFrameOutput{gpu};
			auto const capacity = 65536;
			for (auto count : {2047, 2048, 2049, 4095, 4096, 4097, 8191, 8192, 8193, 16383, 16384, 16385, 32767, 32768, 32769, 65535, 65536})
			{
				// Only the end events need unique values; the frame's count makes them differ from every other frame.
				output.BeginFrame(gpu.m_job, 0, capacity, 1);
				SeedEvents(gpu, output, count, capacity, [count](int index) { return index == 0 ? -count : index == count - 1 ? count : 0; });
				auto readback = output.GatherAndReadback(gpu.m_job, 0, nullptr);
				gpu.m_job.Run();

				auto const copied = GpuFrameOutput::Events(readback);
				PR_EXPECT(copied[0].feature == -count);
				PR_EXPECT(copied[count - 1].feature == count);
				PR_EXPECT(GpuFrameOutput::TransferredBytes(readback) == sizeof(GpuFrameOutputHeader) + count * sizeof(GpuCollisionEvent));
			}
		}

		// Keep the largest supported configured event queue complete.
		PRUnitTestMethod(FullConfiguredEventCapacityIsCopied, Extended)
		{
			auto& gpu = SharedTestGpu();
			auto output = GpuFrameOutput{gpu};
			auto const capacity = 65536;
			output.BeginFrame(gpu.m_job, 0, capacity, 1);
			SeedEvents(gpu, output, capacity, capacity, [](int index) { return index + 17; });
			auto readback = output.GatherAndReadback(gpu.m_job, 0, nullptr);
			gpu.m_job.Run();

			// Every slot must be copied in order.
			auto const copied = GpuFrameOutput::Events(readback);
			PR_EXPECT(GpuFrameOutput::Header(readback).event_count == capacity);
			for (auto index = 0; index != capacity; ++index)
			{
				if (copied[index].feature != index + 17)
					throw std::runtime_error(std::format("Full event copy index {}: expected feature {}, got {}", index, index + 17, copied[index].feature));
			}
			PR_EXPECT(GpuFrameOutput::TransferredBytes(readback) == sizeof(GpuFrameOutputHeader) + capacity * sizeof(GpuCollisionEvent));
		}
	};
}
#endif
