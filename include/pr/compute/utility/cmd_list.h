//*********************************************
// Compute
//  Copyright (c) Rylogic Ltd 2022
//*********************************************
#pragma once
#include "pr/compute/forward.h"
#include "pr/compute/resource/resource_state_store.h"
#include "pr/compute/resource/gpu_transfer_buffer.h"
#include "pr/compute/resource/gpu_address.h"
#include "pr/compute/utility/conversion.h"
#include "pr/compute/utility/cmd_alloc.h"
#include "pr/compute/utility/wrappers.h"
#include "pr/compute/utility/utility.h"
#include "pr/compute/utility/pix.h"

namespace pr::compute
{
	template <typename Idx> concept RootParamIdx = std::integral<Idx> || std::integral<std::underlying_type_t<Idx>>;

	// Forward declarations
	template <D3D12_COMMAND_LIST_TYPE ListType>
	struct CmdListPool;
	template <D3D12_COMMAND_LIST_TYPE ListType>
	struct BarrierBatch;

	// A command list instance
	template <D3D12_COMMAND_LIST_TYPE ListType>
	struct CmdList
	{
		// Notes:
		//  - One list per thread.
		//  - Each allocator can only be recording one command list at a time.
		//  - Only reset allocator when the GPU has finished with the list (see GpuSync).
		//  - Can reset a command list immediately after executing it, but it has to use a different allocator.
		//  - Need to wrap the command list because state (such as Resource States) needs to be buffered per command list.
		//  - Not storing a ref to a cmd_alloc_pool in here, because not all CmdLists are used where there is an allocator pool.
		//  - D3D12 command lists record raw resource pointers. Every resource that a recording method references is added
		//    to the list's use set (see 'Use'), and the list holds a reference to it. 'Close' moves these references to the
		//    allocator's pool, which releases them when the GPU has completed the commands (see 'CmdAllocPool::Retain').
		//    Owners can therefore release or replace a resource at any time after recording a command that uses it.

		// Dx12 uses 'ID3D12GraphicsCommandList' for all command list types.
		using ICommandList = ID3D12GraphicsCommandList;

	private:

		friend CmdListPool<ListType>;
		friend BarrierBatch<ListType>;
		using CmdAlloc = typename CmdAlloc<ListType>;
		using CmdListPool = typename CmdListPool<ListType>;
		using UsedList = std::vector<D3DPtr<ID3D12Resource>>;

	private:

		D3DPtr<ICommandList> m_list; // The interface for buffering GPU commands.
		CmdAlloc m_cmd_allocator;    // The current allocator in use by this cmd list.
		std::thread::id m_thread_id; // The thread id of the thread that called Reset.
		ResStateStore m_res_state;   // The resources used in this command list, and their states
		UsedList m_used;             // References to the resources used in this command list, until 'Close'
		CmdListPool* m_pool;         // The pool to return this list too. (can be null)
		UINT m_root_sig_idx;         // The index of the next root parameter to add

		CmdList(D3DPtr<ICommandList> list, CmdAlloc&& cmd_alloc, CmdListPool* pool)
			: m_list(list)
			, m_cmd_allocator(std::move(cmd_alloc))
			, m_thread_id(std::this_thread::get_id())
			, m_res_state()
			, m_used()
			, m_pool(pool)
			, m_root_sig_idx()
		{}

	public:

		CmdList(ID3D12Device4* device, CmdListPool* pool, char const* name, Colour32 pix_colour)
			: CmdList(nullptr, {}, pool)
		{
			// Create an instance of a cmd list with no allocator assigned yet
			Check(device->CreateCommandList1(0, ListType, D3D12_COMMAND_LIST_FLAG_NONE, __uuidof(ICommandList), (void**)m_list.address_of()));
			if (name) DebugName(m_list, name);
			DebugColour(m_list, pix_colour);
		}
		CmdList(ID3D12Device4* device, CmdAlloc&& cmd_alloc, CmdListPool* pool, char const* name, Colour32 pix_colour)
			: CmdList(nullptr, std::forward<CmdAlloc>(cmd_alloc), pool)
		{
			// Create an instance of an open cmd list based on 'cmd_alloc'
			Check(device->CreateCommandList(0, ListType, m_cmd_allocator, nullptr, __uuidof(ICommandList), (void**)m_list.address_of()));
			if (name) DebugName(m_list, name);
			DebugColour(m_list, pix_colour);

			// The command list is open, so start the pix event
			pix::BeginEvent(m_list.get(), DebugColour(m_list).argb, DebugName(m_list));
		}
		CmdList(CmdList&& rhs) noexcept
			: m_list(std::move(rhs.m_list))
			, m_cmd_allocator(std::move(rhs.m_cmd_allocator))
			, m_thread_id(rhs.m_thread_id)
			, m_res_state(std::move(rhs.m_res_state))
			, m_used(std::move(rhs.m_used))
			, m_pool(rhs.m_pool)
			, m_root_sig_idx(rhs.m_root_sig_idx)
		{
			rhs.m_pool = nullptr;
		}
		CmdList(CmdList const&) = delete;
		CmdList& operator =(CmdList&& rhs) noexcept
		{
			if (&rhs == this)
				return *this;

			// Return 'this' to the pool before replacing it with 'rhs'
			if (m_pool != nullptr && m_list != nullptr)
				m_pool->Return(std::move(*this));

			// Replace this with 'rhs'
			m_list = std::move(rhs.m_list);
			m_cmd_allocator = std::move(rhs.m_cmd_allocator);
			m_thread_id = std::move(rhs.m_thread_id);
			m_res_state = std::move(rhs.m_res_state);
			m_used = std::move(rhs.m_used);
			m_pool = std::move(rhs.m_pool);
			m_root_sig_idx = rhs.m_root_sig_idx;

			// Null out 'rhs'
			rhs.m_pool = nullptr;
			return *this;
		}
		CmdList& operator =(CmdList const&) = delete;
		~CmdList()
		{
			if (m_pool != nullptr && m_list != nullptr)
				m_pool->Return(std::move(*this));
		}

		// Set the ID of the thread using this command list
		void UseThisThread()
		{
			m_thread_id = std::this_thread::get_id();
		}

		// Access the device that created this command list
		ID3D12Device4 const* d3d() const
		{
			D3DPtr<ID3D12Device4> device;
			Check(m_list->GetDevice(__uuidof(ID3D12Device4), (void**)device.address_of()));
			return device.get();
		}
		ID3D12Device4* d3d()
		{
			return const_call(d3d());
		}

		// Access the list
		ICommandList const* get() const
		{
			ThrowOnCrossThreadUse();
			return m_list.get();
		}
		ICommandList* get()
		{
			return const_call(get());
		}
		operator ICommandList const* () const
		{
			return get();
		}
		operator ICommandList* ()
		{
			return get();
		}

		// Record that the commands in this list use 'res'. A reference to 'res' is held until the GPU has completed the commands.
		// Recording methods that take a resource call this automatically. Call it directly for resources that commands reference indirectly, such as through descriptor tables.
		void Use(ID3D12Resource const* res)
		{
			// Reference each resource once per recording. The use set is reset when the list is reset.
			if (m_res_state.Track(res))
				m_used.push_back(D3DPtr<ID3D12Resource>(const_cast<ID3D12Resource*>(res), true));
		}

		// The state of 'res' according to the commands recorded so far. Resources not used by this list are in their default state.
		ResStateData ResState(ID3D12Resource const* res) const
		{
			auto state = m_res_state.Find(res);
			return state != nullptr ? *state : ResStateData(DefaultResState(res));
		}

		// Assign the shader pipeline state to the command list
		void SetPipelineState(ID3D12PipelineState* pipeline_state)
		{
			ThrowOnCrossThreadUse();
			m_list->SetPipelineState(pipeline_state);
		}

		// Assign the descriptor heaps to the command list
		void SetDescriptorHeaps(std::span<ID3D12DescriptorHeap* const> heaps)
		{
			m_list->SetDescriptorHeaps(s_cast<UINT>(heaps.size()), heaps.data());
		}

		// Copy resource data from source to destination
		void CopyResource(ID3D12Resource* destination, ID3D12Resource* source)
		{
			ThrowOnCrossThreadUse();
			Use(destination);
			Use(source);
			m_list->CopyResource(destination, source);
		}

		// Copy a region within a resource
		void CopyBufferRegion(ID3D12Resource *pDstBuffer, UINT64 DstOffset, ID3D12Resource *pSrcBuffer, UINT64 SrcOffset, UINT64 NumBytes)
		{
			Use(pDstBuffer);
			Use(pSrcBuffer);
			m_list->CopyBufferRegion(pDstBuffer, DstOffset, pSrcBuffer, SrcOffset, NumBytes);
		}
		void CopyBufferRegion(GpuTransferAllocation& DstBuffer, ID3D12Resource *pSrcBuffer, UINT64 SrcOffset = 0)
		{
			CopyBufferRegion(DstBuffer.m_res, DstBuffer.m_ofs, pSrcBuffer, SrcOffset, DstBuffer.m_size);
		}
		void CopyBufferRegion(ID3D12Resource *DstBuffer, UINT64 DstOffset, GpuTransferAllocation const& pSrcBuffer)
		{
			CopyBufferRegion(DstBuffer, DstOffset, pSrcBuffer.m_res, pSrcBuffer.m_ofs, pSrcBuffer.m_size);
		}

		// Copy a region within a texture
		void CopyTextureRegion(D3D12_TEXTURE_COPY_LOCATION const* pDst, UINT DstX, UINT DstY, UINT DstZ, D3D12_TEXTURE_COPY_LOCATION const* pSrc, D3D12_BOX const* pSrcBox)
		{
			Use(pDst->pResource);
			Use(pSrc->pResource);
			m_list->CopyTextureRegion(pDst, DstX, DstY, DstZ, pSrc, pSrcBox);
		}

		// Add a resource barrier to the command list
		void ResourceBarrier(D3D12_RESOURCE_BARRIER const& barriers)
		{
			ResourceBarrier(std::span<D3D12_RESOURCE_BARRIER const>(&barriers, 1));
		}
		void ResourceBarrier(std::span<D3D12_RESOURCE_BARRIER const> barriers)
		{
			ThrowOnCrossThreadUse();

			// Barriers reference their resources until the GPU executes them. Null aliasing and UAV resources mean 'any resource'.
			for (auto const& barrier : barriers)
			{
				switch (barrier.Type)
				{
					case D3D12_RESOURCE_BARRIER_TYPE_TRANSITION:
					{
						Use(barrier.Transition.pResource);
						break;
					}
					case D3D12_RESOURCE_BARRIER_TYPE_ALIASING:
					{
						if (barrier.Aliasing.pResourceBefore != nullptr) Use(barrier.Aliasing.pResourceBefore);
						if (barrier.Aliasing.pResourceAfter != nullptr) Use(barrier.Aliasing.pResourceAfter);
						break;
					}
					case D3D12_RESOURCE_BARRIER_TYPE_UAV:
					{
						if (barrier.UAV.pResource != nullptr) Use(barrier.UAV.pResource);
						break;
					}
					default:
					{
						throw std::runtime_error("Unknown resource barrier type");
					}
				}
			}
			m_list->ResourceBarrier(s_cast<UINT>(barriers.size()), barriers.data());
		}

		// Mark the command list as closed and return the D3D12 Close result to the submission owner.
		// A direct list can reuse its already committed barrier batch to restore resource defaults.
		HRESULT Close(BarrierBatch<ListType>* committed_batch = nullptr)
		{
			// Restoration must be recorded by this list's owner before closing the native list.
			ThrowOnCrossThreadUse();
			if constexpr (ListType == D3D12_COMMAND_LIST_TYPE_DIRECT)
			{
				// Other queue types do not restore direct-list defaults.
				RestoreResourceStateDefaults(*this, committed_batch);
			}
			pix::EndEvent(m_list.get());
			auto result = m_list->Close();

			// The recording is complete, so the allocator's pool holds the used resources until the GPU has executed the commands
			if (!m_used.empty())
			{
				PR_ASSERT(PR_DBG_RDR, m_cmd_allocator.m_pool != nullptr, "Command list resources can only be retained by an allocator from a pool");
				m_cmd_allocator.m_pool->Retain(m_used);
			}
			return result;
		}

		// Set the sync point for when the GPU is finished with this command list
		void SyncPoint(uint64_t sync_point)
		{
			// This only affects the allocator, so the command list can be used again after 'Reset' is called.
			ThrowOnCrossThreadUse();
			m_cmd_allocator.m_sync_point = sync_point; // Can't use this allocator until the GPU has completed 'sync_point'
		}

		// Reset the command list
		void Reset(CmdAlloc&& cmd_alloc, ID3D12PipelineState* pipeline_state = nullptr)
		{
			ThrowOnCrossThreadUse();
			PR_ASSERT(PR_DBG_RDR, m_used.empty(), "Command lists must be closed before they are reset");
			m_cmd_allocator = std::move(cmd_alloc);
			Check(m_list->Reset(m_cmd_allocator, pipeline_state));
			m_res_state.Reset();

			pix::BeginEvent(m_list.get(), DebugColour(m_list).argb, DebugName(m_list));
		}
	
	public : // Graphics

		// Reset a render target to a single colour
		void ClearRenderTargetView(D3D12_CPU_DESCRIPTOR_HANDLE RenderTargetView, FLOAT const ColorRGBA[4], std::span<D3D12_RECT const> rects = {})
		{
			m_list->ClearRenderTargetView(RenderTargetView, ColorRGBA, s_cast<UINT>(rects.size()), rects.data());
		}

		// Reset a depth stencil to a single value
		void ClearDepthStencilView(D3D12_CPU_DESCRIPTOR_HANDLE DepthStencilView, D3D12_CLEAR_FLAGS ClearFlags, FLOAT Depth, int Stencil, std::span<D3D12_RECT const> rects = {})
		{
			m_list->ClearDepthStencilView(DepthStencilView, ClearFlags, Depth, s_cast<UINT8>(Stencil), s_cast<UINT>(rects.size()), rects.data());
		}

		// Reset an unordered access view to a single value
		void ClearUnorderedAccessViewUint(D3D12_GPU_DESCRIPTOR_HANDLE ViewGPUHandleInCurrentHeap, D3D12_CPU_DESCRIPTOR_HANDLE ViewCPUHandle, ID3D12Resource* pResource, UINT const (&clear_value)[4], std::span<D3D12_RECT const> rects = {})
		{
			Use(pResource);
			m_list->ClearUnorderedAccessViewUint(ViewGPUHandleInCurrentHeap, ViewCPUHandle, pResource, clear_value, s_cast<UINT>(rects.size()), rects.data());
		}

		// Reset an unordered access view to a single value
		void ClearUnorderedAccessViewFloat(D3D12_GPU_DESCRIPTOR_HANDLE ViewGPUHandleInCurrentHeap, D3D12_CPU_DESCRIPTOR_HANDLE ViewCPUHandle, ID3D12Resource* pResource, float const (&clear_value)[4], std::span<D3D12_RECT const> rects = {})
		{
			Use(pResource);
			m_list->ClearUnorderedAccessViewFloat(ViewGPUHandleInCurrentHeap, ViewCPUHandle, pResource, clear_value, s_cast<UINT>(rects.size()), rects.data());
		}

		// Bind the render target and depth buffer to the command list
		void OMSetRenderTargets(std::span<D3D12_CPU_DESCRIPTOR_HANDLE const> RenderTargetDescriptors, bool RTsSingleHandleToDescriptorRange, D3D12_CPU_DESCRIPTOR_HANDLE const* pDepthStencilDescriptor)
		{
			m_list->OMSetRenderTargets(s_cast<UINT>(RenderTargetDescriptors.size()), RenderTargetDescriptors.data(), RTsSingleHandleToDescriptorRange, pDepthStencilDescriptor);
		}

		// Set the Stream Output view
		void SOSetTargets(int start, std::span<D3D12_STREAM_OUTPUT_BUFFER_VIEW const> views)
		{
			m_list->SOSetTargets(s_cast<UINT>(start), s_cast<UINT>(views.size()), views.data());
		}

		// Set the viewports
		void RSSetViewports(std::span<Viewport const> viewports)
		{
			m_list->RSSetViewports(s_cast<UINT>(viewports.size()), viewports.data());
		}

		// Set the scissor rects
		void RSSetScissorRects(std::span<D3D12_RECT const> rects)
		{
			m_list->RSSetScissorRects(s_cast<UINT>(rects.size()), rects.data());
		}

		// Set the primitive topology
		void IASetPrimitiveTopology(ETopo PrimitiveTopology)
		{
			m_list->IASetPrimitiveTopology(To<D3D12_PRIMITIVE_TOPOLOGY>(PrimitiveTopology));
		}

		// Set the vertex buffers
		void IASetVertexBuffers(UINT StartSlot, std::span<D3D12_VERTEX_BUFFER_VIEW const> views)
		{
			m_list->IASetVertexBuffers(StartSlot, s_cast<UINT>(views.size()), views.data());
		}

		// Set the index buffer
		void IASetIndexBuffer(D3D12_INDEX_BUFFER_VIEW const* view)
		{
			m_list->IASetIndexBuffer(view);
		}

		// Dispatch a draw shader
		void DrawInstanced(size_t VertexCountPerInstance, size_t InstanceCount, size_t StartVertexLocation, size_t StartInstanceLocation)
		{
			m_list->DrawInstanced(
				s_cast<UINT>(VertexCountPerInstance), s_cast<UINT>(InstanceCount),
				s_cast<UINT>(StartVertexLocation), s_cast<UINT>(StartInstanceLocation));
		}

		// Dispatch a draw shader
		void DrawIndexedInstanced(size_t IndexCountPerInstance, size_t InstanceCount, size_t StartIndexLocation, ptrdiff_t BaseVertexLocation, size_t StartInstanceLocation)
		{
			m_list->DrawIndexedInstanced(
				s_cast<UINT>(IndexCountPerInstance), s_cast<UINT>(InstanceCount),
				s_cast<UINT>(StartIndexLocation), s_cast<INT>(BaseVertexLocation), s_cast<UINT>(StartInstanceLocation));
		}

		// Dispatch a compute shader
		void Dispatch(int ThreadGroupCountX, int ThreadGroupCountY, int ThreadGroupCountZ)
		{
			m_list->Dispatch(s_cast<UINT>(ThreadGroupCountX), s_cast<UINT>(ThreadGroupCountY), s_cast<UINT>(ThreadGroupCountZ));
		}
		void Dispatch(iv3 ThreadGroupCount)
		{
			m_list->Dispatch(s_cast<UINT>(ThreadGroupCount.x), s_cast<UINT>(ThreadGroupCount.y), s_cast<UINT>(ThreadGroupCount.z));
		}

		// Dispatch indirect (thread counts provided by a GPU buffer)
		void ExecuteIndirect(ID3D12CommandSignature* pCommandSignature, UINT MaxCommandCount, ID3D12Resource* pArgumentBuffer, UINT64 ArgumentBufferOffset = 0, ID3D12Resource* pCountBuffer = nullptr, UINT64 CountBufferOffset = 0)
		{
			Use(pArgumentBuffer);
			if (pCountBuffer != nullptr) Use(pCountBuffer);
			m_list->ExecuteIndirect(pCommandSignature, MaxCommandCount, pArgumentBuffer, ArgumentBufferOffset, pCountBuffer, CountBufferOffset);
		}

		// Resolve an MSAA texture to a non-MSAA texture
		void ResolveSubresource(ID3D12Resource* pDstResource, ID3D12Resource* pSrcResource, DXGI_FORMAT Format)
		{
			ResolveSubresource(pDstResource, 0, pSrcResource, 0, Format);
		}
		void ResolveSubresource(ID3D12Resource* pDstResource, int DstSubresource, ID3D12Resource* pSrcResource, int SrcSubresource, DXGI_FORMAT Format)
		{
			Use(pDstResource);
			Use(pSrcResource);
			m_list->ResolveSubresource(pDstResource, s_cast<UINT>(DstSubresource), pSrcResource, s_cast<UINT>(SrcSubresource), Format);
		}

	public: // Root Signatures

		// Set the signature for the command list
		void SetGraphicsRootSignature(ID3D12RootSignature* signature)
		{
			ThrowOnCrossThreadUse();
			m_list->SetGraphicsRootSignature(signature);
			m_root_sig_idx = 0;
		}
	
		// Assign the shader root signature to the command list
		void SetComputeRootSignature(ID3D12RootSignature* signature)
		{
			ThrowOnCrossThreadUse();
			m_list->SetComputeRootSignature(signature);
			m_root_sig_idx = 0;
		}

		// Set a compute shader's root parameter descriptor table
		template <RootParamIdx Idx> void SetGraphicsRootDescriptorTable(Idx RootParameterIndex, D3D12_GPU_DESCRIPTOR_HANDLE descriptor)
		{
			m_list->SetGraphicsRootDescriptorTable(s_cast<UINT>(RootParameterIndex), descriptor);
		}
		void AddGraphicsRootDescriptorTable(D3D12_GPU_DESCRIPTOR_HANDLE descriptor)
		{
			SetGraphicsRootDescriptorTable(m_root_sig_idx++, descriptor);
		}

		// Set a constant
		template <RootParamIdx Idx> void SetComputeRoot32BitConstant(Idx RootParameterIndex, F32U32 SrcData, UINT DestOffsetIn32BitValues = 0)
		{
			m_list->SetComputeRoot32BitConstant(s_cast<UINT>(RootParameterIndex), SrcData.u32, DestOffsetIn32BitValues);
		}
		void AddComputeRoot32BitConstant(F32U32 SrcData, UINT DestOffsetIn32BitValues = 0)
		{
			SetComputeRoot32BitConstant(m_root_sig_idx++, SrcData.u32, DestOffsetIn32BitValues);
		}

		// Set a contiguous set of constants
		template <RootParamIdx Idx> void SetComputeRoot32BitConstants(Idx RootParameterIndex, int Num32BitValuesToSet, void const* pSrcData, size_t DestOffsetIn32BitValues = 0)
		{
			m_list->SetComputeRoot32BitConstants(s_cast<UINT>(RootParameterIndex), s_cast<UINT>(Num32BitValuesToSet), pSrcData, s_cast<UINT>(DestOffsetIn32BitValues));
		}
		template <RootParamIdx Idx, typename CBufType> void SetComputeRoot32BitConstants(Idx RootParameterIndex, CBufType const& cb, size_t DestOffsetIn32BitValues = 0)
		{
			static_assert(sizeof(CBufType) % sizeof(uint32_t) == 0);
			auto count = s_cast<int>(sizeof(CBufType) / sizeof(uint32_t));
			SetComputeRoot32BitConstants(RootParameterIndex, count, &cb, s_cast<UINT>(DestOffsetIn32BitValues));
		}
		void AddComputeRoot32BitConstants(int Num32BitValuesToSet, void const* pSrcData, size_t DestOffsetIn32BitValues = 0)
		{
			SetComputeRoot32BitConstants(m_root_sig_idx++, s_cast<UINT>(Num32BitValuesToSet), pSrcData, s_cast<UINT>(DestOffsetIn32BitValues));
		}
		template <typename CBufType> void AddComputeRoot32BitConstants(CBufType const& cb, size_t DestOffsetIn32BitValues = 0)
		{
			static_assert(sizeof(CBufType) % sizeof(uint32_t) == 0);
			auto count = s_cast<int>(sizeof(CBufType) / sizeof(uint32_t));
			AddComputeRoot32BitConstants(count, &cb, s_cast<UINT>(DestOffsetIn32BitValues));
		}

		// Set a contiguous set of graphics root constants
		template <RootParamIdx Idx> void SetGraphicsRoot32BitConstants(Idx RootParameterIndex, int Num32BitValuesToSet, void const* pSrcData, size_t DestOffsetIn32BitValues = 0)
		{
			m_list->SetGraphicsRoot32BitConstants(s_cast<UINT>(RootParameterIndex), s_cast<UINT>(Num32BitValuesToSet), pSrcData, s_cast<UINT>(DestOffsetIn32BitValues));
		}
		template <RootParamIdx Idx, typename CBufType> void SetGraphicsRoot32BitConstants(Idx RootParameterIndex, CBufType const& cb, size_t DestOffsetIn32BitValues = 0)
		{
			static_assert(sizeof(CBufType) % sizeof(uint32_t) == 0);
			auto count = s_cast<int>(sizeof(CBufType) / sizeof(uint32_t));
			SetGraphicsRoot32BitConstants(RootParameterIndex, count, &cb, s_cast<UINT>(DestOffsetIn32BitValues));
		}

		// Bind a constant buffer to a graphics root parameter
		template <RootParamIdx Idx> void SetGraphicsRootConstantBufferView(Idx RootParameterIndex, GpuAddress address)
		{
			Use(address.m_res);
			m_list->SetGraphicsRootConstantBufferView(s_cast<UINT>(RootParameterIndex), address.VirtualAddress());
		}
		void AddGraphicsRootConstantBufferView(GpuAddress address)
		{
			SetGraphicsRootConstantBufferView(m_root_sig_idx++, address);
		}

		// Bind a shader resource buffer to a graphics root parameter
		template <RootParamIdx Idx> void SetGraphicsRootShaderResourceView(Idx RootParameterIndex, GpuAddress address)
		{
			Use(address.m_res);
			m_list->SetGraphicsRootShaderResourceView(s_cast<UINT>(RootParameterIndex), address.VirtualAddress());
		}

		// Bind a constant buffer to a compute root parameter
		template <RootParamIdx Idx> void SetComputeRootConstantBufferView(Idx RootParameterIndex, GpuAddress address)
		{
			Use(address.m_res);
			m_list->SetComputeRootConstantBufferView(s_cast<UINT>(RootParameterIndex), address.VirtualAddress());
		}
		void AddComputeRootConstantBufferView(GpuAddress address)
		{
			SetComputeRootConstantBufferView(m_root_sig_idx++, address);
		}

		// Bind an unordered access buffer to a compute root parameter
		template <RootParamIdx Idx> void SetComputeRootUnorderedAccessView(Idx RootParameterIndex, GpuAddress address)
		{
			Use(address.m_res);
			m_list->SetComputeRootUnorderedAccessView(s_cast<UINT>(RootParameterIndex), address.VirtualAddress());
		}
		void AddComputeRootUnorderedAccessView(GpuAddress address)
		{
			SetComputeRootUnorderedAccessView(m_root_sig_idx++, address);
		}

		// Bind a shader resource buffer to a compute root parameter
		template <RootParamIdx Idx> void SetComputeRootShaderResourceView(Idx RootParameterIndex, GpuAddress address)
		{
			Use(address.m_res);
			m_list->SetComputeRootShaderResourceView(s_cast<UINT>(RootParameterIndex), address.VirtualAddress());
		}
		void AddComputeRootShaderResourceView(GpuAddress address)
		{
			SetComputeRootShaderResourceView(m_root_sig_idx++, address);
		}

		// Set a compute shader's root parameter descriptor table
		template <RootParamIdx Idx> void SetComputeRootDescriptorTable(Idx RootParameterIndex, D3D12_GPU_DESCRIPTOR_HANDLE  descriptor)
		{
			m_list->SetComputeRootDescriptorTable(s_cast<UINT>(RootParameterIndex), descriptor);
		}
		void AddComputeRootDescriptorTable(D3D12_GPU_DESCRIPTOR_HANDLE  descriptor)
		{
			SetComputeRootDescriptorTable(m_root_sig_idx++, descriptor);
		}

	private:

		// Ensure calls are from the thread that owns this command list
		void ThrowOnCrossThreadUse() const
		{
			if (std::this_thread::get_id() != m_thread_id)
				throw std::runtime_error("Cross thread use of a command list");
		}

		// Restores the resource state of resources used in this command list to their default state
		friend void RestoreResourceStateDefaults(CmdList<D3D12_COMMAND_LIST_TYPE_DIRECT>& cmd_list, BarrierBatch<D3D12_COMMAND_LIST_TYPE_DIRECT>* committed_batch);

		// Return the debug name of this list
		friend char const* DebugName(CmdList<ListType> const& cmd_list)
		{
			return DebugName(cmd_list.get());
		}
	};

	// A pool of command lists
	template <D3D12_COMMAND_LIST_TYPE ListType>
	struct CmdListPool
	{
		// Notes:
		//  - The pool manages recycling command lists.
		//  - It basically just reduces allocations.

		using ICommandList = std::conditional_t<ListType == D3D12_COMMAND_LIST_TYPE_DIRECT, ID3D12GraphicsCommandList, ID3D12CommandList>;
		using cmd_list_t = CmdList<ListType>;
		using pool_t = pr::vector<cmd_list_t, 16, false>;

		GpuSync* m_gsync;
		pool_t m_pool;

		explicit CmdListPool(GpuSync& gsync)
			:m_gsync(&gsync)
			,m_pool()
		{}
		CmdListPool(CmdListPool&&) = default;
		CmdListPool(CmdListPool const&) = delete;
		CmdListPool& operator =(CmdListPool&&) = default;
		CmdListPool& operator =(CmdListPool const&) = delete;
		~CmdListPool()
		{
			m_gsync = nullptr; // Used to catch return to destructed pool
		}

		// Get a command list that returns to the pool when out of scope
		cmd_list_t Get()
		{
			// Create a new command list if there isn't one available
			if (m_pool.empty())
				m_pool.push_back(cmd_list_t(m_gsync->D3DDevice(), nullptr, L"CmdListPool:CmdList"));

			// Get a command list from the pool
			auto list = std::move(m_pool.back());
			m_pool.pop_back();
			list.m_pool = this;
			return list;
		}

		// Return the list to the pool
		void Return(cmd_list_t&& cmd_list)
		{
			PR_ASSERT(PR_DBG_RDR, m_gsync != nullptr, "This pool has already been destructed");
			PR_ASSERT(PR_DBG_RDR, cmd_list != nullptr, "Don't add null lists to the pool");
			PR_ASSERT(PR_DBG_RDR, cmd_list.m_pool == this, "Returned object didn't come from this pool");
			cmd_list.m_pool = nullptr;
			m_pool.push_back(std::move(cmd_list));
		}
	};

	// Flavours
	using GfxCmdList = CmdList<D3D12_COMMAND_LIST_TYPE_DIRECT>;
	using ComCmdList = CmdList<D3D12_COMMAND_LIST_TYPE_COMPUTE>;
	using GfxCmdListPool = CmdListPool<D3D12_COMMAND_LIST_TYPE_DIRECT>;
	using ComCmdListPool = CmdListPool<D3D12_COMMAND_LIST_TYPE_COMPUTE>;

}
