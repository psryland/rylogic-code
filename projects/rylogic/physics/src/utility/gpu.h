//*********************************************
// Physics Engine
//  Copyright (C) Rylogic Ltd 2016
//*********************************************
#pragma once
#include "pr/physics/forward.h"
#include "pr/compute/gpu.h"
#include "pr/compute/gpu_job.h"
#include "pr/compute/compute_pso.h"
#include "pr/compute/compute_step.h"
#include "pr/compute/radix_sort/radix_sort.h"
#include "pr/compute/merge_sort/merge_sort.h"
#include "pr/compute/shaders/shader_compiler.h"
#include "pr/compute/utility/root_signature.h"
#include "pr/compute/utility/wrappers.h"
#include "pr/compute/utility/pix.h"
#include "pr/common/resource.h"

namespace pr::physics
{
	using ComGpu = ::pr::compute::Gpu<GpuQueueType>;
	using CmdList = ::pr::compute::CmdList<GpuQueueType>;
	using ComputeStep = ::pr::compute::ComputeStep;
	using GpuUploadBuffer = ::pr::compute::GpuUploadBuffer;
	using ReadbackAlloc = ::pr::compute::GpuReadbackBuffer::Allocation;
	// Broadphase endpoints and contact priorities are short sorts (about two keys per body or one per live contact), so the merge sort's
	// work and dispatch count, which grow with the active length, beat the radix sort's fixed 13 dispatches. Coupled-contact endpoints are
	// sorted over their full fixed capacity, where the radix sort's linear work suits better.
	using BoundsSorter = ::pr::compute::gpu_merge_sort::GpuMergeSort<float, uint32_t, true, GpuQueueType>;
	using ContactSorter = ::pr::compute::gpu_merge_sort::GpuMergeSort<float, uint32_t, true, GpuQueueType>;
	using ContactEndpointSorter = ::pr::compute::gpu_radix_sort::GpuRadixSort<uint32_t, uint32_t, true, GpuQueueType>;

	struct Gpu
	{
		ComGpu m_gpu; // A GPU wrapper for running compute shaders
		GpuJob m_job; // A GpuJob for running Engine::Step()
		
		// Borrow 'existing_device' and the optional 'existing_queue' owned by a longer-lived host, or create an independent device with the diagnostics in 'options' when 'existing_device' is null.
		Gpu(ID3D12Device4* existing_device, ID3D12CommandQueue* existing_queue, ::pr::compute::EGpuOptions options)
			: m_gpu(existing_device != nullptr ? ComGpu(existing_device, existing_queue) : ComGpu(options))
			, m_job(m_gpu, "Physics Engine Job", 0xFF00FFFF, 1)
		{}

		// Borrow 'existing_device', which must not be null.
		explicit Gpu(ID3D12Device4* existing_device)
			: Gpu(existing_device, nullptr, ::pr::compute::EGpuOptions::None)
		{}

		// Create an independent device with the diagnostics in 'options'.
		explicit Gpu(::pr::compute::EGpuOptions options)
			: Gpu(nullptr, nullptr, options)
		{}

		// Allow use as a device
		ID3D12Device4 const* operator -> () const
		{
			return m_gpu.operator ->();
		}
		ID3D12Device4* operator ->()
		{
			return m_gpu.operator ->();
		}
		operator ID3D12Device4 const* () const
		{
			return m_gpu;
		}
		operator ID3D12Device4* ()
		{
			return m_gpu;
		}

		// Allocate a DX resource. See 'compute::Gpu::CreateResource' for how initial data is staged.
		D3DPtr<ID3D12Resource> CreateResource(::pr::compute::ResDesc const& desc, GpuJob& job, std::string_view name)
		{
			return m_gpu.CreateResource(desc, job, name);
		}
	};
}
