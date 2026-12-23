//*********************************************
// Compute
//  Copyright (c) Rylogic Ltd 2026
//*********************************************
// Usage:
//  Create a long-lived instance of the GpuMergeSort.
//  Bind the key and payload streams to sort, then record a sort with a CPU-known length or a GPU-written count.
//
// Choosing between this and GpuRadixSort:
//  - The merge sort does O(N log N) work, but a sort of up to 'TileSize' elements is a single dispatch, and each further doubling of the
//    active length adds one dispatch. Work scales with the active length, not the bound capacity.
//  - The radix sort does O(N) work in a fixed 13 dispatches. It suits large sorts, where its linear work wins over the merge sort's extra passes.
#pragma once
#include "pr/compute/forward.h"
#include "pr/compute/gpu.h"
#include "pr/compute/gpu_job.h"
#include "pr/compute/compute_pso.h"
#include "pr/compute/compute_step.h"
#include "pr/compute/shaders/shader_compiler.h"
#include "pr/compute/shaders/shader_precompile.h"
#include "pr/compute/utility/root_signature.h"
#include "pr/compute/utility/barrier_batch.h"
#include "pr/compute/utility/pix.h"
#include "pr/compute/radix_sort/radix_sort.h"

namespace pr::compute::gpu_merge_sort
{
	// Types that can be sorted on the GPU
	using gpu_radix_sort::GpuSortableKey;
	using gpu_radix_sort::GpuSortableValue;

	// Stable merge sort on the GPU. Equal keys keep the order they had in the input.
	template <GpuSortableKey Key, GpuSortableValue Value, bool Ascending = true, D3D12_COMMAND_LIST_TYPE QueueType = D3D12_COMMAND_LIST_TYPE_DIRECT>
	struct GpuMergeSort
	{
		// Notes:
		//  - This class records work into a caller's command list, so it can be part of other GPU tasks.
		//  - Keys sort in the same order as GpuRadixSort: ints and floats by value, with -0.0 before +0.0 and NaNs after +infinity
		//    (or before -infinity, for NaNs with the sign bit set).
		//  - Use 'Value = void' if no payload is required, i.e., you just want to sort key values.

		using Gpu = Gpu<QueueType>;
		using CmdList = CmdList<QueueType>;
		using Job = GpuJob<QueueType>;
		using IShaderCache = shader_cache::IShaderCache;

		static constexpr bool HasPayload = !std::is_same_v<Value, void>;
		static constexpr bool SortAscending = Ascending;

		// These must match the constants in 'merge_sort.hlsl'.
		static constexpr uint32_t TileSize = 4096;
		static constexpr uint32_t TileThreads = 1024;
		static constexpr uint32_t MergeThreads = 256;
		static constexpr uint32_t MaxDispatchDimension = 65535;

		// Each merge pass doubles the sorted run width, so the largest length (INT_MAX) needs this many passes after the tile sort.
		static constexpr int MaxPasses = std::bit_width((uint32_t(std::numeric_limits<int>::max()) + TileSize - 1) / TileSize - 1);

		// GPU-counted sorts use one record for the tile sort, then one record per possible merge pass.
		// Each record starts with the dispatch's four constants, at a CBV-aligned offset, followed by its dispatch arguments.
		static constexpr uint32_t IndirectArgumentStride = D3D12_CONSTANT_BUFFER_DATA_PLACEMENT_ALIGNMENT;
		static constexpr uint32_t IndirectDispatchOffset = 4 * sizeof(uint32_t);
		static constexpr uint32_t IndirectRecordCount = 1 + MaxPasses;
		static constexpr uint32_t IndirectArgumentBytes = IndirectRecordCount * IndirectArgumentStride;
		static_assert(IndirectDispatchOffset + sizeof(D3D12_DISPATCH_ARGUMENTS) <= IndirectArgumentStride);
		static_assert(sizeof(Key) == sizeof(uint32_t));

		struct EReg
		{
			inline static constexpr auto Constants = hlsl::ECBufReg::b0;
			inline static constexpr auto Sort0 = hlsl::EUAVReg::u0;
			inline static constexpr auto Sort1 = hlsl::EUAVReg::u1;
			inline static constexpr auto Payload0 = hlsl::EUAVReg::u2;
			inline static constexpr auto Payload1 = hlsl::EUAVReg::u3;
		};

		struct TuningParams
		{
			std::wstring shader_model = L"cs_6_6";
		};

		Gpu* m_gpu;

		ComputeStep m_tile_sort;
		ComputeStep m_merge;
		ComputeStep m_counted_tile_sort;
		ComputeStep m_counted_merge;
		ComputeStep m_indirect_setup;
		D3DPtr<ID3D12CommandSignature> m_indirect_dispatch;

		D3DPtr<ID3D12Resource> m_sort[2];    // [0] is the caller's key stream; [1] is retained scratch.
		D3DPtr<ID3D12Resource> m_payload[2]; // [0] is the caller's payload stream; [1] is retained scratch. Unused without a payload.
		D3DPtr<ID3D12Resource> m_indirect_arguments;

		TuningParams m_tuning;
		IShaderCache* m_shader_cache; // Optional; used for the GPU-counted kernels, which are compiled on first use.
		int64_t m_size;               // Bound capacity; GPU-counted sorts read their active length from the GPU.

		// 'shader_cache' is optional. When given, it must outlive the sorter because the GPU-counted kernels are compiled on first use.
		explicit GpuMergeSort(Gpu& gpu, TuningParams const& tuning = {}, IShaderCache* shader_cache = nullptr)
			: m_gpu(&gpu)
			, m_tile_sort()
			, m_merge()
			, m_counted_tile_sort()
			, m_counted_merge()
			, m_indirect_setup()
			, m_indirect_dispatch()
			, m_sort()
			, m_payload()
			, m_indirect_arguments()
			, m_tuning(tuning)
			, m_shader_cache(shader_cache)
			, m_size()
		{
			// CPU-known use does not create the GPU-counted pipeline variants.
			CreateKernels(false);
		}

		// Return every runtime-compiled shader that sorters of this type with 'tuning' can use, including the GPU-counted variants.
		static std::vector<ShaderRecipe> ShaderRecipes(TuningParams const& tuning = {})
		{
			// The GPU-counted kernels use the same bytecode as the CPU-counted ones, so only the indirect setup kernel is extra.
			auto type_name = std::format("MergeSort<{},{},{}>", SortTypeName<Key>(), SortTypeName<Value>(), Ascending ? "asc" : "desc");
			auto recipes = std::vector<ShaderRecipe>{};
			for (auto entry_point : { L"TileSort", L"MergePass" })
			{
				recipes.push_back(ShaderRecipe{
					.m_name = std::format("{}.{}", type_name, Narrow(std::wstring_view(entry_point))),
					.m_compile = [tuning, entry_point](IShaderCache* cache) { return CompileKernel(tuning, entry_point, cache); },
				});
			}
			recipes.push_back(ShaderRecipe{
				.m_name = std::format("{}.SetupIndirectSort", type_name),
				.m_compile = [tuning](IShaderCache* cache) { return CompileIndirectSetup(tuning, cache); },
			});
			return recipes;
		}

		// Bind externally owned streams; 'size' is the CPU-known length or the capacity for a GPU-counted sort.
		// Size must fit a nonnegative int; zero needs no resources. Bound resources must remain alive until recorded work has completed.
		// Scratch is retained at its high-water size, so binding a smaller range does not reallocate.
		void Bind(Job& job, int64_t size, D3DPtr<ID3D12Resource> sort0, D3DPtr<ID3D12Resource> payload0)
		{
			// Validate before allocating scratch, and avoid zero-width D3D12 resources.
			ValidateSize(size);
			if (size != 0)
			{
				ValidateStream(sort0.get(), size);
				if constexpr (HasPayload)
					ValidateStream(payload0.get(), size);
			}
			if (size != 0 && (m_sort[1] == nullptr || m_sort[1]->GetDesc().Width < s_cast<uint64_t>(size) * sizeof(Key)))
			{
				// Grow the scratch streams together so they always cover the same capacity.
				auto desc = ResDesc::Buf<uint32_t>(size, {}).def_state(D3D12_RESOURCE_STATE_UNORDERED_ACCESS).usage(EUsage::UnorderedAccess);
				m_sort[1] = m_gpu->CreateResource(desc, job, "MergeSort:sort1");
				if constexpr (HasPayload)
					m_payload[1] = m_gpu->CreateResource(desc, job, "MergeSort:payload1");
			}

			m_sort[0] = sort0;
			m_payload[0] = payload0;
			m_size = size;
		}

		// Bind streams under the same contract as Bind and prepare a GPU-counted sort without recording dispatches.
		void BindIndirect(Job& job, int64_t capacity, D3DPtr<ID3D12Resource> keys, D3DPtr<ID3D12Resource> payload)
		{
			// Revalidate only when the streams or their active range change.
			if (capacity != m_size || keys.get() != m_sort[0].get() || payload.get() != m_payload[0].get())
				Bind(job, capacity, keys, payload);

			// Keep empty ranges free of scratch and pipeline costs.
			if (capacity != 0)
				EnsureIndirectResources(job);
		}

		// Release every buffer while retaining compiled pipeline state for later reuse.
		void ReleaseBuffers()
		{
			m_sort[0] = nullptr;
			m_sort[1] = nullptr;
			m_payload[0] = nullptr;
			m_payload[1] = nullptr;
			m_indirect_arguments = nullptr;
			m_size = 0;
		}

		// Return the exact number of dispatch commands recorded by one CPU-known sort at the current bound size.
		int SortDispatchCount() const
		{
			return m_size != 0 ? 1 + PassCount(m_size) : 0;
		}

		// Count submitted dispatch records: setup, tile sort, and one merge record per pass the bound capacity could need (including zero-group records).
		// This is not the GPU-active dispatch count; no counter readback is performed.
		int IndirectSortDispatchCount() const
		{
			return m_size != 0 ? 2 + PassCount(m_size) : 0;
		}

		// Return retained bytes owned by the sorter without charging externally bound key and payload streams.
		size_t AllocatedBufferBytes() const
		{
			auto resource_bytes = [](D3DPtr<ID3D12Resource> const& resource)
			{
				return resource != nullptr ? static_cast<size_t>(resource->GetDesc().Width) : 0;
			};
			return resource_bytes(m_sort[1]) + resource_bytes(m_payload[1]) + resource_bytes(m_indirect_arguments);
		}

		// Sort the bound streams in place. They must already be in UAV state.
		void Sort(CmdList& cmd_list)
		{
			RecordSort(cmd_list, false, "Gpu Merge Sort");
		}

		// Use a caller-owned stable purpose label without changing the sorted range or recorded workload.
		void Sort(char const* purpose, CmdList& cmd_list)
		{
			RecordSort(cmd_list, false, purpose);
		}

		// Sort min(counter, capacity / count_multiplier) * count_multiplier keys, preserving equal-key payload order and the inactive suffix.
		// The counter is a uint32 at a four-byte-aligned offset in a shader-readable buffer; count_multiplier must be nonzero.
		// The counter's tracked resource state is restored. Streams must already be in UAV state, as for the CPU-known overload.
		// The first nonempty-capacity call creates the GPU-counted pipeline state and argument buffer unless prepared by BindIndirect.
		// Record reuse on one ordered GPU queue. Keep resources alive and fence before rebinding or releasing scratch used by unfinished work.
		void Sort(Job& job, ID3D12Resource* counter, uint64_t counter_offset = 0, uint32_t count_multiplier = 1, char const* purpose = "Gpu Merge Sort")
		{
			auto& cmd_list = job.m_cmd_list;

			// An empty capacity is a no-op, including when no counter or streams have been bound.
			if (m_size == 0)
				return;

			// Validate the raw counter view before recording any work.
			if (counter == nullptr || count_multiplier == 0)
				throw std::invalid_argument("GpuMergeSort::Sort: a counter and nonzero count multiplier are required");

			auto const desc = counter->GetDesc();
			switch (desc.Dimension)
			{
				case D3D12_RESOURCE_DIMENSION_BUFFER: { break; }
				default: { throw std::invalid_argument("GpuMergeSort::Sort: the counter must reference a buffer"); }
			}
			if ((desc.Flags & D3D12_RESOURCE_FLAG_DENY_SHADER_RESOURCE) != 0 ||
				counter_offset % sizeof(uint32_t) != 0 || counter_offset > desc.Width || desc.Width - counter_offset < sizeof(uint32_t))
				throw std::invalid_argument("GpuMergeSort::Sort: the counter must reference a shader-readable, aligned uint32 within a buffer");

			// CPU-known sorts never create GPU-counted pipeline state or allocate its argument buffer.
			EnsureIndirectResources(job);

			// A transition orders earlier counter writes; returning arguments to UAV orders this write after earlier indirect reads.
			BarrierBatch barriers(cmd_list);
			auto const counter_state = cmd_list.ResState(counter).Mip0State();
			auto const transition_counter = (counter_state & D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE) == 0;
			if (transition_counter)
				barriers.Transition(counter, D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);

			barriers.Transition(m_indirect_arguments.get(), D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
			barriers.Commit();

			// Write the tile record and one record per merge pass the bound capacity could need.
			// The raw root view must be aligned, so any four-byte-aligned counter field is reached through an offset within the view.
			auto const view_offset = counter_offset / D3D12_RAW_UAV_SRV_BYTE_ALIGNMENT * D3D12_RAW_UAV_SRV_BYTE_ALIGNMENT;
			std::array<uint32_t, 4> constants = { s_cast<uint32_t>(m_size), count_multiplier, s_cast<uint32_t>(PassCount(m_size)), s_cast<uint32_t>(counter_offset - view_offset) };
			cmd_list.SetPipelineState(m_indirect_setup.m_pso.get());
			cmd_list.SetComputeRootSignature(m_indirect_setup.m_sig.get());
			cmd_list.SetComputeRoot32BitConstants(0, isize(constants), constants.data(), 0);
			cmd_list.SetComputeRootShaderResourceView(1, { counter, s_cast<int64_t>(view_offset) });
			cmd_list.SetComputeRootUnorderedAccessView(2, m_indirect_arguments);
			cmd_list.Dispatch(1, 1, 1);

			// Publish complete records before ExecuteIndirect and leave counter ownership with the caller.
			barriers.Transition(m_indirect_arguments.get(), D3D12_RESOURCE_STATE_INDIRECT_ARGUMENT | D3D12_RESOURCE_STATE_VERTEX_AND_CONSTANT_BUFFER);
			if (transition_counter)
				barriers.Transition(counter, counter_state);

			barriers.Commit();
			RecordSort(cmd_list, true, purpose);
		}

	private:

		// Return a short display name for a sortable key or payload type.
		template <typename T> static constexpr char const* SortTypeName()
		{
			// Names are only used to label shader recipes.
			if      constexpr (std::is_same_v<T, int>)      return "int";
			else if constexpr (std::is_same_v<T, uint32_t>) return "uint";
			else if constexpr (std::is_same_v<T, float>)    return "float";
			else if constexpr (std::is_same_v<T, void>)     return "void";
			else static_assert(false, "Unsupported sort type");
		}

		// Compile one sort kernel. Both sort kernels of this type and tuning use the same compile options, so they share cache entries.
		static std::vector<uint8_t> CompileKernel(TuningParams const& tuning, std::wstring_view entry_point, IShaderCache* shader_cache)
		{
			// The resolver must outlive the compiler, which keeps a pointer to it for include lookup.
			shader_cache::ResourceSourceResolver resolver;
			auto compiler = ShaderCompiler{}
				.Cache(shader_cache)
				.Source("src/compute/merge_sort/merge_sort.hlsl", resolver)
				.HlslVersion(EHlslVersion::Hlsl2021)
				.ShaderModel(tuning.shader_model)
				.Optimise();

			if      constexpr (std::is_same_v<Key, int>)      compiler.Define(L"KEY_TYPE_ID", L"0");
			else if constexpr (std::is_same_v<Key, uint32_t>) compiler.Define(L"KEY_TYPE_ID", L"1");
			else if constexpr (std::is_same_v<Key, float>)    compiler.Define(L"KEY_TYPE_ID", L"2");
			else static_assert(false, "Unsupported key type");

			compiler.Define(L"SORT_ASCENDING", Ascending ? L"1" : L"0");
			compiler.Define(L"SORT_PAIRS", HasPayload ? L"1" : L"0");
			return compiler.EntryPoint(entry_point).Compile();
		}

		// Compile the kernel that converts a GPU-written element count into per-dispatch constants and dispatch arguments.
		static std::vector<uint8_t> CompileIndirectSetup(TuningParams const& tuning, IShaderCache* shader_cache)
		{
			// The setup kernel does not depend on the key or payload types.
			shader_cache::ResourceSourceResolver resolver;
			return ShaderCompiler{}
				.Cache(shader_cache)
				.Source("src/compute/merge_sort/merge_sort.hlsl", resolver)
				.HlslVersion(EHlslVersion::Hlsl2021)
				.ShaderModel(tuning.shader_model)
				.Optimise()
				.Define(L"MERGE_SORT_INDIRECT_SETUP", L"1")
				.EntryPoint(L"SetupIndirectSort")
				.Compile();
		}

		// Create the sort kernels with CPU root constants or GPU-written constant-buffer bindings; the shader bytecode is identical.
		void CreateKernels(bool gpu_counted)
		{
			// Only the representation of b0 differs; the stream registers are the same for both kernels.
			auto layout = RootSig(ERootSigFlags::ComputeOnly);
			if (gpu_counted)
				layout.CBuf(EReg::Constants);
			else
				layout.U32(EReg::Constants, 4);

			layout.UAV(EReg::Sort0).UAV(EReg::Sort1);
			if constexpr (HasPayload)
				layout.UAV(EReg::Payload0).UAV(EReg::Payload1);

			// Tile sort
			{
				auto bytecode = CompileKernel(m_tuning, L"TileSort", m_shader_cache);
				auto& step = gpu_counted ? m_counted_tile_sort : m_tile_sort;
				step.m_sig = RootSig(layout).Create(*m_gpu, "GpuMergeSort:TileSortSig");
				step.m_pso = ComputePSO(step.m_sig.get(), bytecode)
					.Cache(m_shader_cache)
					.Create(*m_gpu, "GpuMergeSort:TileSortPSO");
			}

			// Merge pass
			{
				auto bytecode = CompileKernel(m_tuning, L"MergePass", m_shader_cache);
				auto& step = gpu_counted ? m_counted_merge : m_merge;
				step.m_sig = RootSig(layout).Create(*m_gpu, "GpuMergeSort:MergeSig");
				step.m_pso = ComputePSO(step.m_sig.get(), bytecode)
					.Cache(m_shader_cache)
					.Create(*m_gpu, "GpuMergeSort:MergePSO");
			}
		}

		// Create GPU-counted state on first use, or restore its argument buffer after ReleaseBuffers.
		void EnsureIndirectResources(Job& job)
		{
			if (m_indirect_arguments != nullptr)
				return;

			// The GPU-counted kernels are created on first use and use the constructor's shader cache.
			if (m_indirect_setup.m_pso == nullptr)
			{
				// Create everything before publishing, so a failed creation can be retried safely.
				CreateKernels(true);
				auto bytecode = CompileIndirectSetup(m_tuning, m_shader_cache);
				auto setup = ComputeStep{};
				setup.m_sig = RootSig(ERootSigFlags::ComputeOnly)
					.U32(EReg::Constants, 4)
					.SRV(hlsl::ESRVReg::t0)
					.UAV(hlsl::EUAVReg::u0)
					.Create(*m_gpu, "GpuMergeSort:IndirectSetupSig");
				setup.m_pso = ComputePSO(setup.m_sig.get(), bytecode)
					.Cache(m_shader_cache)
					.Create(*m_gpu, "GpuMergeSort:IndirectSetupPSO");
				auto dispatch = CreateIndirectSignature();
				m_indirect_setup = std::move(setup);
				m_indirect_dispatch = std::move(dispatch);
			}

			// The argument table has a fixed size, so capacity changes never reallocate it.
			auto desc = ResDesc::Buf<uint32_t>(IndirectArgumentBytes / sizeof(uint32_t), {}).def_state(D3D12_RESOURCE_STATE_UNORDERED_ACCESS).usage(EUsage::UnorderedAccess);
			m_indirect_arguments = m_gpu->CreateResource(desc, job, "MergeSort:indirect_arguments");
		}

		// Require a size that fits a nonnegative int, which keeps every index and run width within 32 bits on the GPU.
		static void ValidateSize(int64_t size)
		{
			if (size < 0 || size > std::numeric_limits<int>::max())
				throw std::out_of_range("GpuMergeSort: size must fit a nonnegative int");
		}

		// Require an external stream to hold all bound 32-bit elements and permit UAV access.
		static void ValidateStream(ID3D12Resource* resource, int64_t size)
		{
			if (resource == nullptr)
				throw std::invalid_argument("GpuMergeSort::Bind: a nonempty stream requires a resource");

			auto const desc = resource->GetDesc();
			switch (desc.Dimension)
			{
				case D3D12_RESOURCE_DIMENSION_BUFFER: { break; }
				default: { throw std::invalid_argument("GpuMergeSort::Bind: stream must reference a buffer"); }
			}
			if ((desc.Flags & D3D12_RESOURCE_FLAG_ALLOW_UNORDERED_ACCESS) == 0 || desc.Width < s_cast<uint64_t>(size) * sizeof(Key))
				throw std::invalid_argument("GpuMergeSort::Bind: stream must be a UAV buffer large enough for the bound capacity");
		}

		// Return the number of merge passes needed after the tile sort to sort 'size' elements.
		static int PassCount(int64_t size)
		{
			auto const tiles = s_cast<uint32_t>((size + TileSize - 1) / TileSize);
			return tiles > 1 ? std::bit_width(tiles - 1) : 0;
		}

		// Return dispatch dimensions that cover 'groups' thread groups within the per-dimension limit.
		// Rows are filled first, so a two-dimensional grid can contain a few unused groups in its last row.
		static std::array<uint32_t, 3> DispatchGrid(uint32_t groups)
		{
			auto const x = std::min(groups, MaxDispatchDimension);
			return { x, (groups + x - 1) / x, 1 };
		}

		// Dispatch-only records do not patch root arguments and share one signature across both sort kernels.
		D3DPtr<ID3D12CommandSignature> CreateIndirectSignature()
		{
			// Constants are read through a separately bound GPU CBV, not interpreted by ExecuteIndirect.
			D3D12_INDIRECT_ARGUMENT_DESC arguments[] =
			{
				{ .Type = D3D12_INDIRECT_ARGUMENT_TYPE_DISPATCH },
			};
			auto const desc = D3D12_COMMAND_SIGNATURE_DESC
			{
				.ByteStride = sizeof(D3D12_DISPATCH_ARGUMENTS),
				.NumArgumentDescs = 1,
				.pArgumentDescs = arguments,
				.NodeMask = 0,
			};
			D3DPtr<ID3D12CommandSignature> signature;
			Check(m_gpu->device()->CreateCommandSignature(&desc, nullptr, __uuidof(ID3D12CommandSignature), reinterpret_cast<void**>(signature.address_of())));
			return signature;
		}

		// Bind the sort streams for one dispatch: 'src' is read through u0/u2 and 'dst' is written through u1/u3.
		void BindStreams(CmdList& cmd_list, int src, int dst)
		{
			cmd_list.SetComputeRootUnorderedAccessView(1, m_sort[src]);
			cmd_list.SetComputeRootUnorderedAccessView(2, m_sort[dst]);
			if constexpr (HasPayload)
			{
				cmd_list.SetComputeRootUnorderedAccessView(3, m_payload[src]);
				cmd_list.SetComputeRootUnorderedAccessView(4, m_payload[dst]);
			}
		}

		// Run one dispatch from CPU constants, or from a GPU-written record that holds both its constants and its dimensions.
		void Dispatch(CmdList& cmd_list, bool gpu_counted, uint32_t record, std::array<uint32_t, 4> const& constants, uint32_t groups)
		{
			if (gpu_counted)
			{
				// CBVs need 256-byte alignment; constants and dispatch arguments share one read-only resource state.
				auto const offset = record * IndirectArgumentStride;
				pix::DetailMarker(cmd_list.get(), "indirect_record=%u", record);
				cmd_list.SetComputeRootConstantBufferView(0, { m_indirect_arguments, offset });
				cmd_list.ExecuteIndirect(m_indirect_dispatch.get(), 1, m_indirect_arguments.get(), offset + IndirectDispatchOffset);
			}
			else
			{
				// 'GroupsX' (constants[3]) lets the shader flatten a two-dimensional grid.
				auto const grid = DispatchGrid(groups);
				auto c = constants;
				c[3] = grid[0];
				pix::DetailMarker(cmd_list.get(), "groups_x=%u groups_y=%u groups_z=1", grid[0], grid[1]);
				cmd_list.SetComputeRoot32BitConstants(0, isize(c), c.data(), 0);
				cmd_list.Dispatch(grid[0], grid[1], grid[2]);
			}
		}

		// Record the tile sort and the merge passes, shared by both count sources.
		void RecordSort(CmdList& cmd_list, bool gpu_counted, char const* purpose)
		{
			if (m_size == 0)
				return;

			// O(n log n) work for the active length 'n', in 1 + ceil(log2(n / TileSize)) dispatches, using O(capacity) retained scratch.
			// For a GPU-counted sort, 'passes' covers the bound capacity; the setup kernel gives unneeded leading passes zero groups.
			auto const size = s_cast<uint32_t>(m_size);
			auto const passes = PassCount(m_size);
			auto const tiles = (size + TileSize - 1) / TileSize;
			auto const merge_groups = (size + MergeThreads - 1) / MergeThreads;
			auto& tile_sort = gpu_counted ? m_counted_tile_sort : m_tile_sort;
			auto& merge = gpu_counted ? m_counted_merge : m_merge;
			pix::BeginEvent(cmd_list.get(), 0xFF90aa3f, "%s", purpose);
			pix::DetailMarker(cmd_list.get(), "gpu_counted=%u input_count_or_capacity=%u tile_size=%u tiles_or_capacity=%u passes_or_max=%d",
				gpu_counted ? 1U : 0U, size, TileSize, tiles, passes);

			// Each dispatch reads what the previous one wrote, so every stream needs a UAV barrier between dispatches.
			BarrierBatch barriers(cmd_list);
			auto sync = [&]
			{
				barriers.UAV(m_sort[0].get());
				barriers.UAV(m_sort[1].get());
				if constexpr (HasPayload)
				{
					barriers.UAV(m_payload[0].get());
					barriers.UAV(m_payload[1].get());
				}
				barriers.Commit();
			};

			// Sort each tile from the caller's streams into the buffers that make the last merge pass finish in the caller's streams.
			// Pass 'k' reads buffer (passes - k) % 2, so the tile sort writes buffer 'passes % 2' (which the GPU-counted setup chooses itself).
			{
				pix::DetailScope detail(cmd_list.get(), "MergeSort::TileSort");
				cmd_list.SetPipelineState(tile_sort.m_pso.get());
				cmd_list.SetComputeRootSignature(tile_sort.m_sig.get());
				BindStreams(cmd_list, 0, 1);
				Dispatch(cmd_list, gpu_counted, 0, { size, 0, s_cast<uint32_t>(passes & 1), 0 }, tiles);
				sync();
			}

			// Each merge pass doubles the sorted run width. GPU-counted records whose pass is not needed have zero groups.
			if (passes != 0)
			{
				cmd_list.SetPipelineState(merge.m_pso.get());
				cmd_list.SetComputeRootSignature(merge.m_sig.get());
			}
			for (auto k = 0; k != passes; ++k)
			{
				pix::DetailScope detail(cmd_list.get(), "MergeSort::MergePass");
				BindStreams(cmd_list, (passes - k) % 2, (passes - 1 - k) % 2);
				Dispatch(cmd_list, gpu_counted, 1 + k, { size, TileSize << k, 0, 0 }, merge_groups);
				sync();
			}

			pix::EndEvent(cmd_list.get());
		}
	};
}

#if PR_UNITTESTS
#include "pr/common/unittests.h"
namespace pr::compute::gpu_merge_sort::tests
{
	// Compare CPU-known and GPU-counted sorts with a stable CPU sort, and inspect the GPU-written dispatch records.
	PRUnitTestClass(GpuMergeSortTests)
	{
		// Keep one queue and job for each test; streams include guard elements beyond the bound capacity.
		template <typename Sorter>
		struct Fixture
		{
			ComGpu m_gpu;
			ComputeJob m_job;
			Sorter m_sorter;
			D3DPtr<ID3D12Resource> m_keys;
			D3DPtr<ID3D12Resource> m_values;
			D3DPtr<ID3D12Resource> m_counter;

			explicit Fixture(uint32_t capacity)
				: m_gpu(TestGpuOptions)
				, m_job(m_gpu, "Merge sort tests", 0xff90aa3f)
				, m_sorter(m_gpu)
			{
				auto stream_desc = ResDesc::Buf<uint32_t>(int64_t(capacity) + 32, {}).def_state(D3D12_RESOURCE_STATE_UNORDERED_ACCESS).usage(EUsage::UnorderedAccess);
				auto counter_desc = ResDesc::Buf<uint32_t>(8, {}).def_state(D3D12_RESOURCE_STATE_UNORDERED_ACCESS).usage(EUsage::UnorderedAccess);
				m_keys = m_gpu.CreateResource(stream_desc, m_job, "MergeSortTest:keys");
				m_values = m_gpu.CreateResource(stream_desc, m_job, "MergeSortTest:values");
				m_counter = m_gpu.CreateResource(counter_desc, m_job, "MergeSortTest:counter");
				m_sorter.Bind(m_job, capacity, m_keys, m_values);
			}

			// Upload a complete test stream and leave it ready for UAV work.
			void Upload(ID3D12Resource* resource, std::span<uint32_t const> values)
			{
				auto& cmd_list = m_job.m_cmd_list;
				BarrierBatch barriers(cmd_list);
				barriers.Transition(resource, D3D12_RESOURCE_STATE_COPY_DEST);
				barriers.Commit();
				auto allocation = m_job.m_upload.Alloc(ssize(values) * sizeof(uint32_t), alignof(uint32_t));
				memcpy(allocation.ptr<uint32_t>(), values.data(), values.size_bytes());
				cmd_list.CopyBufferRegion(resource, 0, allocation.m_res, allocation.m_ofs, allocation.m_size);
				barriers.Transition(resource, D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
				barriers.Commit();
			}

			// Snapshot a whole resource without changing the state expected by later recorded work.
			GpuReadbackBuffer::Allocation Readback(ID3D12Resource* resource)
			{
				auto& cmd_list = m_job.m_cmd_list;
				auto const state = cmd_list.ResState(resource).Mip0State();
				BarrierBatch barriers(cmd_list);
				barriers.Transition(resource, D3D12_RESOURCE_STATE_COPY_SOURCE);
				barriers.Commit();
				auto allocation = m_job.m_readback.Alloc(resource->GetDesc().Width, alignof(uint32_t));
				cmd_list.CopyBufferRegion(allocation.m_res, allocation.m_ofs, resource, 0, allocation.m_size);
				barriers.Transition(resource, state);
				barriers.Commit();
				return allocation;
			}
		};

		// Return the unsigned value whose order matches the GPU's key order for raw 32-bit key bits.
		template <typename Key> static uint32_t OrderKey(uint32_t bits)
		{
			// Mirrors the shader's transform, so the CPU reference sorts -0.0 before +0.0 and places NaNs by their bits.
			if constexpr (std::is_same_v<Key, int>)
				return bits ^ 0x80000000U;
			else if constexpr (std::is_same_v<Key, float>)
				return bits ^ (uint32_t(-int32_t(bits >> 31)) | 0x80000000U);
			else
				return bits;
		}

		// Return keys that mix duplicates, negatives, zeros of both signs and extreme values, plus a dense random spread.
		static std::vector<uint32_t> MakeFloatKeys(size_t count, uint32_t seed)
		{
			// A small palette makes long runs of equal keys that cross tile boundaries; random values cover everything else.
			float const palette[] = { -0.0f, 0.0f, 1.0f, -1.0f, 3.5f, -1e30f, 1e30f, std::numeric_limits<float>::infinity(), -std::numeric_limits<float>::infinity() };
			auto rng = std::mt19937(seed);
			auto keys = std::vector<uint32_t>(count);
			for (auto& key : keys)
			{
				auto const value = rng() % 3 == 0
					? palette[rng() % std::size(palette)]
					: std::uniform_real_distribution<float>(-1000.0f, 1000.0f)(rng);
				key = std::bit_cast<uint32_t>(value);
			}
			return keys;
		}

		// Stably sort (key, index) pairs of the first 'active' elements with the GPU's key order.
		template <typename Key, bool Ascending>
		static std::vector<std::pair<uint32_t, uint32_t>> Expected(std::span<uint32_t const> keys, size_t active)
		{
			auto expected = std::vector<std::pair<uint32_t, uint32_t>>(keys.size());
			for (auto i = 0U; i != keys.size(); ++i)
				expected[i] = { keys[i], i };

			std::stable_sort(expected.begin(), expected.begin() + active, [](auto const& lhs, auto const& rhs)
			{
				return Ascending ? OrderKey<Key>(lhs.first) < OrderKey<Key>(rhs.first) : OrderKey<Key>(lhs.first) > OrderKey<Key>(rhs.first);
			});
			return expected;
		}

		// CPU-known sorts at sizes around the tile and pass boundaries, for float keys in both directions.
		template <bool Ascending>
		static void CpuKnownFloat()
		{
			using Sorter = GpuMergeSort<float, uint32_t, Ascending, D3D12_COMMAND_LIST_TYPE_COMPUTE>;
			constexpr auto capacity = 100000U;
			auto fixture = Fixture<Sorter>(capacity);
			auto& sorter = fixture.m_sorter;
			for (auto size : { 1U, 7U, 4095U, 4096U, 4097U, 8193U, 20000U, capacity })
			{
				// Guard elements beyond the bound size must not move.
				auto keys = MakeFloatKeys(capacity + 32, size);
				auto values = std::vector<uint32_t>(keys.size());
				std::iota(values.begin(), values.end(), 0U);
				auto expected = Expected<float, Ascending>(keys, size);
				fixture.Upload(fixture.m_keys.get(), keys);
				fixture.Upload(fixture.m_values.get(), values);
				sorter.Bind(fixture.m_job, size, fixture.m_keys, fixture.m_values);
				sorter.Sort(fixture.m_job.m_cmd_list);
				auto sorted_keys = fixture.Readback(fixture.m_keys.get());
				auto sorted_values = fixture.Readback(fixture.m_values.get());
				fixture.m_job.Run();

				// Payload indices prove stability; keys and payloads are compared bit-for-bit.
				for (auto i = 0U; i != keys.size(); ++i)
				{
					PR_EXPECT(sorted_keys.ptr<uint32_t>()[i] == expected[i].first);
					PR_EXPECT(sorted_values.ptr<uint32_t>()[i] == expected[i].second);
				}
				PR_EXPECT(sorter.SortDispatchCount() == 1 + (size > 4096 ? std::bit_width((size + 4095) / 4096 - 1) : 0));
			}
		}
		PRUnitTestMethod(CpuKnownAscending, Extended)
		{
			CpuKnownFloat<true>();
		}
		PRUnitTestMethod(CpuKnownDescending, Extended)
		{
			CpuKnownFloat<false>();
		}

		// Keys-only sorts of signed integers need no payload streams.
		PRUnitTestMethod(KeysOnlyInt, Extended)
		{
			using Sorter = GpuMergeSort<int, void, true, D3D12_COMMAND_LIST_TYPE_COMPUTE>;
			constexpr auto size = 3U * 4096 + 5;
			auto fixture = Fixture<Sorter>(size);
			auto& sorter = fixture.m_sorter;
			PR_EXPECT(sorter.m_payload[1] == nullptr);

			// Include both extremes and many duplicates.
			auto rng = std::mt19937(7);
			auto keys = std::vector<uint32_t>(size);
			for (auto& key : keys)
				key = std::bit_cast<uint32_t>(int(rng() % 2001) - 1000);

			keys[0] = 0x80000000U;
			keys[1] = 0x7FFFFFFFU;
			auto expected = Expected<int, true>(keys, size);
			fixture.Upload(fixture.m_keys.get(), keys);
			sorter.Sort(fixture.m_job.m_cmd_list);
			auto sorted_keys = fixture.Readback(fixture.m_keys.get());
			fixture.m_job.Run();
			for (auto i = 0U; i != size; ++i)
				PR_EXPECT(sorted_keys.ptr<uint32_t>()[i] == expected[i].first);
		}

		// GPU-counted sorts over a range of counts and multipliers, with untouched suffixes and correct dispatch records.
		PRUnitTestMethod(GpuCounted, Extended)
		{
			using Sorter = GpuMergeSort<float, uint32_t, true, D3D12_COMMAND_LIST_TYPE_COMPUTE>;
			constexpr auto capacity = 3U * 4096 + 17;
			constexpr auto sentinel = 0xdeadbeefU;
			auto fixture = Fixture<Sorter>(capacity);
			auto& sorter = fixture.m_sorter;
			PR_EXPECT(sorter.m_indirect_setup.m_pso == nullptr && sorter.m_indirect_arguments == nullptr);
			PR_EXPECT(sorter.AllocatedBufferBytes() == capacity * 8ULL);

			struct CountCase
			{
				uint32_t raw_count;
				uint32_t multiplier;
			};
			CountCase const cases[] =
			{
				{ capacity, 1 }, { 0, 1 }, { 1, 1 }, { 255, 1 }, { 4096, 1 }, { 4097, 1 }, { 8192, 1 }, { 8193, 1 },
				{ 0, 2 }, { 1, 2 }, { 2048, 2 }, { 2049, 2 }, { 0xffffffffU, 2 }, { 0xffffffffU, 1 }, { 1, 0xffffffffU }, { 17, 1 },
			};
			for (auto const& test : cases)
			{
				auto keys = MakeFloatKeys(capacity + 32, test.raw_count);
				auto values = std::vector<uint32_t>(keys.size());
				std::iota(values.begin(), values.end(), 0U);
				auto const active = s_cast<size_t>(std::min(uint64_t(test.raw_count), uint64_t(capacity) / test.multiplier) * test.multiplier);
				auto expected = Expected<float, true>(keys, active);
				auto scratch = std::vector<uint32_t>(capacity, sentinel);
				fixture.Upload(fixture.m_keys.get(), keys);
				fixture.Upload(fixture.m_values.get(), values);
				fixture.Upload(sorter.m_sort[1].get(), scratch);
				fixture.Upload(sorter.m_payload[1].get(), scratch);

				// Record two counted sorts in one command list: the first, of an empty count, checks argument-buffer read/write ordering.
				auto const counter_index = test.raw_count % 2 != 0 ? 5U : 1U;
				auto const counter_offset = counter_index * sizeof(uint32_t);
				std::array<uint32_t, 8> counter = { 0xffffffffU, 0x11111111U, 0x22222222U, 0x33333333U, 0x44444444U, 0x55555555U, 0x66666666U, 0x77777777U };
				counter[counter_index] = 0;
				fixture.Upload(fixture.m_counter.get(), counter);
				sorter.Sort(fixture.m_job, fixture.m_counter.get(), counter_offset, test.multiplier);
				counter[counter_index] = test.raw_count;
				fixture.Upload(fixture.m_counter.get(), counter);
				sorter.Sort(fixture.m_job, fixture.m_counter.get(), counter_offset, test.multiplier);
				PR_EXPECT(fixture.m_job.m_cmd_list.ResState(fixture.m_counter.get()).Mip0State() == D3D12_RESOURCE_STATE_UNORDERED_ACCESS);

				auto sorted_keys = fixture.Readback(fixture.m_keys.get());
				auto sorted_values = fixture.Readback(fixture.m_values.get());
				auto scratch_keys = fixture.Readback(sorter.m_sort[1].get());
				auto scratch_values = fixture.Readback(sorter.m_payload[1].get());
				auto arguments = fixture.Readback(sorter.m_indirect_arguments.get());
				fixture.m_job.Run();

				// Compare every element, including the inactive suffix and the guards beyond capacity.
				for (auto i = size_t{}; i != expected.size(); ++i)
				{
					PR_EXPECT(sorted_keys.ptr<uint32_t>()[i] == expected[i].first);
					PR_EXPECT(sorted_values.ptr<uint32_t>()[i] == expected[i].second);
				}
				for (auto i = active; i != capacity; ++i)
				{
					PR_EXPECT(scratch_keys.ptr<uint32_t>()[i] == sentinel);
					PR_EXPECT(scratch_values.ptr<uint32_t>()[i] == sentinel);
				}

				// The tile record sizes the grid for the active length; merge records are active only for the trailing passes it needs.
				auto const* records = arguments.ptr<uint32_t>();
				auto const stride = Sorter::IndirectArgumentStride / sizeof(uint32_t);
				auto const tiles = s_cast<uint32_t>((active + 4095) / 4096);
				auto const passes = tiles > 1 ? std::bit_width(tiles - 1) : 0;
				auto const max_passes = 2; // passes for 'capacity'
				PR_EXPECT(records[0] == active && records[2] == uint32_t(passes & 1) && records[4] == tiles && records[5] == 1);
				for (auto k = 0; k != max_passes; ++k)
				{
					auto const* record = records + (1 + k) * stride;
					auto const live = k + passes >= max_passes;
					PR_EXPECT(record[0] == active);
					PR_EXPECT(record[1] == (live ? 4096U << (k + passes - max_passes) : 0U));
					PR_EXPECT(record[4] == (live ? s_cast<uint32_t>((active + 255) / 256) : 0U));
				}
				PR_EXPECT(sorter.IndirectSortDispatchCount() == 2 + max_passes);
			}

			// Reject invalid inputs before recording GPU work, then release and verify the empty-capacity contract.
			PR_THROWS(sorter.Sort(fixture.m_job, nullptr), std::invalid_argument);
			PR_THROWS(sorter.Sort(fixture.m_job, fixture.m_counter.get(), 1), std::invalid_argument);
			PR_THROWS(sorter.Sort(fixture.m_job, fixture.m_counter.get(), 32), std::invalid_argument);
			PR_THROWS(sorter.Sort(fixture.m_job, fixture.m_counter.get(), 4, 0), std::invalid_argument);
			PR_THROWS(sorter.Bind(fixture.m_job, -1, nullptr, nullptr), std::out_of_range);
			PR_THROWS(sorter.Bind(fixture.m_job, int64_t(std::numeric_limits<int>::max()) + 1, nullptr, nullptr), std::out_of_range);
			PR_THROWS(sorter.Bind(fixture.m_job, capacity, nullptr, fixture.m_values), std::invalid_argument);
			PR_THROWS(sorter.Bind(fixture.m_job, capacity + 33, fixture.m_keys, fixture.m_values), std::invalid_argument);
			sorter.ReleaseBuffers();
			PR_EXPECT(sorter.AllocatedBufferBytes() == 0);
			sorter.Bind(fixture.m_job, 0, nullptr, nullptr);
			sorter.Sort(fixture.m_job.m_cmd_list);
			sorter.Sort(fixture.m_job, nullptr);
			PR_EXPECT(sorter.SortDispatchCount() == 0 && sorter.IndirectSortDispatchCount() == 0);
			PR_EXPECT(sorter.AllocatedBufferBytes() == 0);
		}
	};
}
#endif
