//**********************************
// Compute
//  Copyright (c) Rylogic Ltd 2015
//**********************************
#include "pr/compute/gpu.h"
#include "pr/compute/gpu_job.h"
#include "pr/compute/utility/barrier_batch.h"
#include "pr/compute/utility/update_resource.h"
#include "pr/compute/utility/utility.h"
#include "pr/compute/utility/pix.h"

namespace pr::compute
{
	template <D3D12_COMMAND_LIST_TYPE ListType>
	Gpu<ListType>::Gpu(EGpuOptions options, D3D12_COMMAND_QUEUE_PRIORITY priority)
		: m_device()
		, m_cmd_queue()
	{
		// Enable the debug layer. Must be done before creating the device, because enabling it later removes existing devices.
		if (AllSet(options, EGpuOptions::DeviceDebug))
		{
			EnableDeviceRemovedDiagnostics();

			D3DPtr<ID3D12Debug> dbg;
			Check(D3D12GetDebugInterface(__uuidof(ID3D12Debug), (void**)dbg.address_of()));
			dbg->EnableDebugLayer();

			if (AllSet(options, EGpuOptions::DeviceGPUDebug))
			{
				D3DPtr<ID3D12Debug1> dbg1;
				Check(dbg->QueryInterface<ID3D12Debug1>(dbg1.address_of()));
				dbg1->SetEnableGPUBasedValidation(true);
			}
		}

		// Create the d3d device
		Check(D3D12CreateDevice(nullptr, D3D_FEATURE_LEVEL_11_0, __uuidof(ID3D12Device4), (void**)m_device.address_of()));

		// The info queue exists only when the debug layer is enabled
		if (AllSet(options, EGpuOptions::BreakOnErrors))
		{
			D3DPtr<ID3D12InfoQueue> info;
			Check(m_device->QueryInterface<ID3D12InfoQueue>(info.address_of()));
			Check(info->SetBreakOnSeverity(D3D12_MESSAGE_SEVERITY_CORRUPTION, TRUE));
			Check(info->SetBreakOnSeverity(D3D12_MESSAGE_SEVERITY_ERROR, TRUE));
			Check(info->SetBreakOnSeverity(D3D12_MESSAGE_SEVERITY_WARNING, TRUE));
		}

		InitQueue(priority);
	}

	template <D3D12_COMMAND_LIST_TYPE ListType>
	Gpu<ListType>::Gpu(ID3D12Device4* existing_device, ID3D12CommandQueue* existing_queue, D3D12_COMMAND_QUEUE_PRIORITY priority)
		: m_device(existing_device, true)
		, m_cmd_queue(existing_queue, true)
	{
		// The device's diagnostics belong to its owner
		assert(existing_device != nullptr && "Use the 'EGpuOptions' constructor to create a device");
		InitQueue(priority);
	}

	template <D3D12_COMMAND_LIST_TYPE ListType>
	void Gpu<ListType>::InitQueue(D3D12_COMMAND_QUEUE_PRIORITY priority)
	{
		// Create the command queue
		if (m_cmd_queue == nullptr)
		{
			D3D12_COMMAND_QUEUE_DESC queue_desc = {
				.Type = ListType,
				.Priority = priority,
				.Flags = D3D12_COMMAND_QUEUE_FLAG_NONE,
				.NodeMask = 0,
			};
			Check(m_device->CreateCommandQueue(&queue_desc, __uuidof(ID3D12CommandQueue), (void**)m_cmd_queue.address_of()));
		}

		// Require Shader Model 6.6 because the compute shaders are compiled for it
		D3D12_FEATURE_DATA_SHADER_MODEL shader_model = { .HighestShaderModel = D3D_SHADER_MODEL_6_6 };
		Check(m_device->CheckFeatureSupport(D3D12_FEATURE_SHADER_MODEL, &shader_model, sizeof(D3D12_FEATURE_DATA_SHADER_MODEL)));
		if (shader_model.HighestShaderModel < D3D_SHADER_MODEL_6_6)
			throw std::runtime_error("DirectX device does not support Shader Model 6.6");
	}

	// Allocate a DX resource
	template <D3D12_COMMAND_LIST_TYPE ListType>
	D3DPtr<ID3D12Resource> Gpu<ListType>::CreateResource(ResDesc const& desc, GpuJob<ListType>& job, std::string_view name)
	{
		D3DPtr<ID3D12Resource> res;
		auto has_init_data = !desc.Data.empty();

		if (desc.Width == 0)
			return res;

		// Buffer resources specify the Width as the size in bytes, even though for textures width is the pixel count.
		ResDesc rd = desc;
		if (desc.Dimension == D3D12_RESOURCE_DIMENSION_BUFFER)
			rd.Width *= desc.ElemStride;

		// Create a GPU visible resource that will hold the created buffer/texture/verts/indices/etc.
		// Create in the COMMON state to prevent a D3D12 warning "Buffers are effectively created in state D3D12_RESOURCE_STATE_COMMON"
		// COMMON state is implicitly promoted to the first state transition.
		assert(desc.Check());
		Check(m_device->CreateCommittedResource(
			&desc.HeapProps, desc.HeapFlags, &rd, D3D12_RESOURCE_STATE_COMMON,
			desc.ClearValue ? &*desc.ClearValue : nullptr,
			__uuidof(ID3D12Resource), (void**)res.address_of()));

		// Assume common state until the resource is initialised
		DefaultResState(res.get(), D3D12_RESOURCE_STATE_COMMON);
		DebugName(res, name);
		PR_GPU_MEMORY_TRACK(res.get(), name);

		// If initialisation data is provided, initialise using an UploadBuffer
		if (has_init_data)
		{
			// Copy the initialisation data for each array slice into the resource
			auto array_length = desc.Dimension == D3D12_RESOURCE_DIMENSION_TEXTURE3D ? 1 : s_cast<int>(desc.DepthOrArraySize);
			for (auto i = 0; i != array_length; ++i)
			{
				// Upload every supplied mip of this slice without generating replacements.
				auto images = desc.InitialMips(i);
				UpdateSubresourceScope map(job.m_cmd_list, job.m_upload, res.get(), i, 0, s_cast<int>(images.size()), desc.DataAlignment);
				map.Write(images, AllSet(desc.MiscFlags, ResDesc::EMiscFlags::PartialInitData));
				map.Commit(EFinalState::Override, desc.DefaultState);
			}
			
			// Generate mip maps for the texture (if needed)
			// 'm_mipmap_gen' should use the same cmd-list as the resource manager, so that mips are generated as
			// textures are created. Remember cmd-lists are executed serially.
			if (desc.MipLevels != 1 && !AllSet(desc.MiscFlags, ResDesc::EMiscFlags::MipData))
				throw std::runtime_error("Mip map generation not supported");
		}

		// Set the true default state for the resource now that it's initialised
		DefaultResState(res.get(), desc.DefaultState);

		// Transition the resource to the default state
		BarrierBatch barriers(job.m_cmd_list);
		barriers.Transition(res.get(), desc.DefaultState);
		barriers.Commit();
		return res;
	}

	template class Gpu<D3D12_COMMAND_LIST_TYPE_DIRECT>;
	template class Gpu<D3D12_COMMAND_LIST_TYPE_COMPUTE>;
}
