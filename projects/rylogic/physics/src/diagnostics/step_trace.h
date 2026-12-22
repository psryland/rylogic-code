//*********************************************
// Physics Engine
//  Copyright (C) Rylogic Ltd 2026
//*********************************************
#pragma once
#include "pr/physics/integrator/engine.h"

namespace pr::physics
{
	// Set PR_PHYSICS_TRACE to an output file before startup for a line per completed DLL step. Unlike the aggregate PR_GPU_STAMPS report,
	// this uses the step fence, so even the last step of a short capture has a complete set of device timestamps.
	struct StepTrace
	{
		// Host work since the previous completion. Constraint and command batches may arrive separately before BeginStep.
		struct Host
		{
			double m_convert_ms = 0;
			double m_update_ms = 0;
			double m_references_ms = 0;
			double m_validate_ms = 0;
			double m_apply_ms = 0;
			double m_gather_ms = 0;
			double m_time_s = 0;
			int64_t m_begin = 0;
			int64_t m_submitted = 0;
			int64_t m_complete = 0;
			int64_t m_unpacked = 0;
			uint64_t m_updates = 0;
			uint64_t m_commands = 0;
			size_t m_exclusions = 0;
			size_t m_exclusion_bytes = 0;
		};

		Host m_host;
		D3DPtr<ID3D12QueryHeap> m_heap;
		compute::GpuReadbackBuffer::Allocation m_readback;
		uint32_t m_capacity = 0;
		uint32_t m_count = 0;
		uint64_t m_frequency = 0;
		bool m_collisions = false;

		// Return the optional recorder for this engine, including a replacement engine after a checkpoint restore.
		static StepTrace* Get(Engine& engine);

		// Use one buffered stream for all engines in the DLL. The caller writes each complete line in a single call.
		static FILE* Output()
		{
			// Open only once, before the first batch is timed. An unavailable destination disables tracing.
			static auto file = std::unique_ptr<FILE, decltype(&fclose)>([]
			{
				// Use a wide path so the trace can share the host's output directory.
				wchar_t path[MAX_PATH] = {};
				auto length = GetEnvironmentVariableW(L"PR_PHYSICS_TRACE", path, _countof(path));
				FILE* stream = nullptr;
				if (length >= _countof(path) || (length && _wfopen_s(&stream, path, L"w") != 0))
					OutputDebugStringA("Cannot open PR_PHYSICS_TRACE output. Physics tracing disabled.\n");

				// Retain ownership until module shutdown.
				return stream;
			}(), &fclose);
			return file.get();
		}

		// Read a host timestamp in the same units as the queue's CPU calibration.
		static int64_t Now()
		{
			// QPC is common to all threads in the process.
			LARGE_INTEGER value;
			QueryPerformanceCounter(&value);
			return value.QuadPart;
		}

		// Return host ticks per second, independent of the device clock.
		static int64_t HostFrequency()
		{
			// The QPC rate is fixed at system startup.
			static auto const frequency = []
			{
				// Cache the rate independently of the GPU queue.
				LARGE_INTEGER value;
				QueryPerformanceFrequency(&value);
				return value.QuadPart;
			}();
			return frequency;
		}

		// Accumulate adjacent host intervals without timing the same boundary twice.
		static void Split(int64_t& start, double& total_ms)
		{
			// Advance the origin for the following stage.
			auto end = Now();
			total_ms += 1000.0 * static_cast<double>(end - start) / static_cast<double>(HostFrequency());
			start = end;
		}

		// Reserve one start and end per list, four optional collision boundaries per substep, and a final readback start.
		void Begin(GpuJob& job, int substeps)
		{
			// Reuse the timestamp heap after the previous step's fence. Skip unsupported or unrepresentable captures.
			m_count = 0;
			m_collisions = false;
			auto capacity = 6ULL * static_cast<uint64_t>(substeps) + 1;
			if (capacity > INT_MAX / sizeof(uint64_t))
				return;

			// Use the actual submitting queue. A different device or queue need not have the same timestamp frequency.
			if (capacity > m_capacity)
			{
				// Leave the previous heap intact if the driver cannot provide timestamps.
				auto desc = D3D12_QUERY_HEAP_DESC{.Type = D3D12_QUERY_HEAP_TYPE_TIMESTAMP, .Count = static_cast<UINT>(capacity)};
				auto heap = D3DPtr<ID3D12QueryHeap>{};
				if (FAILED(job.m_queue->GetTimestampFrequency(&m_frequency)) || !m_frequency ||
					FAILED(job.m_device->CreateQueryHeap(&desc, __uuidof(ID3D12QueryHeap), (void**)heap.address_of())))
					return;

				// Capacity is measured in timestamp slots, not bytes.
				m_heap = std::move(heap);
				m_capacity = desc.Count;
			}

			// Use the same mapped transfer pages and lifetime as the other physics readbacks.
			try
			{
				// A diagnostic allocation failure must not cancel the application's step.
				m_readback = job.m_readback.Alloc<uint64_t>(static_cast<int>(capacity));
			}
			catch (std::exception const& ex)
			{
				// Omit the device fields if the trace has no destination for its queries.
				OutputDebugStringA(ex.what());
				return;
			}
			Stamp(job);
		}

		// Record a boundary on the current list. Prefixes are submitted in order on the same queue.
		void Stamp(GpuJob& job)
		{
			// Only record queries when storage was obtained for this frame.
			if (m_readback.m_res)
				job.m_cmd_list.get()->EndQuery(m_heap.get(), D3D12_QUERY_TYPE_TIMESTAMP, m_count++);
		}

		// Resolve the complete sequence on the final list without another submission or wait.
		void Resolve(GpuJob& job)
		{
			// The terminal timestamp excludes the diagnostic copy itself.
			Stamp(job);
			if (m_count)
				job.m_cmd_list.get()->ResolveQueryData(m_heap.get(), D3D12_QUERY_TYPE_TIMESTAMP, 0, m_count, m_readback.m_res, m_readback.m_ofs);
		}

		// Append the completed step's device intervals and the queue-to-host clock mapping.
		void AppendDevice(std::string& line, Engine& engine);
	};
}
