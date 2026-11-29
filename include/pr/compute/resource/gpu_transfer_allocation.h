//*********************************************
// Compute
//  Copyright (c) Rylogic Ltd 2022
//*********************************************
#pragma once
#include "pr/compute/forward.h"
#include "pr/compute/resource/gpu_transfer_buffer_page.h"

namespace pr::compute
{
	// An allocation in a GpuTransferBuffer
	struct GpuTransferAllocation
	{
		// Notes:
		//  - The allocation is a linear block of memory, but for images can be interpreted as an array of mips.
		//  - Allocations are reference counted, so as long as a reference to the allocation exists then it will
		//    stay alive. However, recycling of the memory page will be blocked by long lived allocations.
		//  - Allocations are automatically reclaimed whenever 'AddSyncPoint' is called on the GpuSync object
		//    referenced by the owning GpuTransferBuffer.

		GpuTransferBufferPage* m_page; // The memory page this allocation is from
		ID3D12Resource* m_res; // The upload resource that contains this allocation.
		uint8_t* m_mem;        // The system memory address, mapped to m_res->GetGPUAddress().
		int64_t m_ofs;         // The offset from 'm_mem' (aka 'm_buf->GetGPUAddress()') to the start of the allocation.
		int64_t m_size;        // The size of the allocation (in bytes).

		GpuTransferAllocation()
			:GpuTransferAllocation(nullptr, nullptr, nullptr, 0, 0)
		{
		}
		GpuTransferAllocation(GpuTransferBufferPage* page, ID3D12Resource* res, uint8_t* mem, int64_t ofs, int64_t size)
			: m_page(page)
			, m_res(res)
			, m_mem(mem)
			, m_ofs(ofs)
			, m_size(size)
		{
			if (m_page)
				++m_page->m_ref_count;
		}
		GpuTransferAllocation(GpuTransferAllocation&& rhs) noexcept
			: GpuTransferAllocation()
		{
			std::swap(m_page, rhs.m_page);
			std::swap(m_res, rhs.m_res);
			std::swap(m_mem, rhs.m_mem);
			std::swap(m_ofs, rhs.m_ofs);
			std::swap(m_size, rhs.m_size);
		}
		GpuTransferAllocation(GpuTransferAllocation const&) = delete;
		GpuTransferAllocation& operator=(GpuTransferAllocation&& rhs) noexcept
		{
			std::swap(m_page, rhs.m_page);
			std::swap(m_res, rhs.m_res);
			std::swap(m_mem, rhs.m_mem);
			std::swap(m_ofs, rhs.m_ofs);
			std::swap(m_size, rhs.m_size);
			return *this;
		}
		GpuTransferAllocation& operator=(GpuTransferAllocation const& rhs) = delete;
		~GpuTransferAllocation()
		{
			if (m_page)
				--m_page->m_ref_count;
		}

		// Read 'count' elements from 'start'. An omitted count includes all remaining elements; starting at the end gives an empty span.
		template <typename T> std::span<T const> span(int64_t start = 0, int64_t count = std::numeric_limits<int64_t>::max()) const
		{
			// A const allocation exposes only read access to its mapped memory.
			return checked_span<T const>(start, count);
		}
		// Write access to the same range as the const overload.
		template <typename T> std::span<T> span(int64_t start = 0, int64_t count = std::numeric_limits<int64_t>::max())
		{
			// Keep the element type writable without changing the range rules.
			return checked_span<T>(start, count);
		}

		// Return the address at element 'offset', which may be one past the last element.
		template <typename T> T const* ptr(int64_t offset = 0) const
		{
			// Taking an address does not require an element at that address.
			return span<T>(offset, 0).data();
		}
		template <typename T> T* ptr(int64_t offset = 0)
		{
			return const_call(ptr<T>(offset));
		}
		template <typename T> T const* end() const
		{
			return type_ptr<T>(m_mem + m_ofs + m_size);
		}
		template <typename T> T* end()
		{
			return const_call(end<T>());
		}

	private:

		// Return a typed view contained in the allocation, or throw if the requested range does not fit.
		template <typename T> std::span<T> checked_span(int64_t start, int64_t count) const
		{
			// Work in elements, not bytes. A start at the end leaves zero elements available.
			constexpr auto elem_size = static_cast<int64_t>(sizeof(T));
			if (m_size % elem_size != 0)
				throw std::runtime_error("Buffer size is not a multiple of sizeof(T)");

			// Check the start before subtracting so 'remaining' is non-negative and representable.
			auto const size = m_size / elem_size;
			if (start < 0 || start > size)
				throw std::runtime_error("'start' is out of range");

			// Compare lengths rather than adding an unchecked count to the start.
			auto const remaining = size - start;
			if (count == std::numeric_limits<int64_t>::max())
				count = remaining;
			else if (count < 0 || count > remaining)
				throw std::runtime_error("'count' is out of range");

			// The range is valid before either its address or its unsigned length is formed.
			return { type_ptr<T>(m_mem + m_ofs) + start, static_cast<size_t>(count) };
		}
	};
}

#if PR_UNITTESTS
#include "pr/common/unittests.h"
namespace pr::compute::tests
{
	PRUnitTestClass(GpuTransferAllocationTests)
	{
		// Mutable and const suffixes end at the allocation boundary, not the end of the backing page.
		PRUnitTestMethod(SuffixAndEmptyEndpoint, Quick)
		{
			// Place a four-element allocation inside a larger mapped page.
			uint32_t page[6] = {};
			auto alloc = GpuTransferAllocation(nullptr, nullptr, type_ptr<uint8_t>(page), sizeof(uint32_t), 4 * sizeof(uint32_t));
			auto const& read = alloc;
			auto tail = alloc.span<uint32_t>(2);
			auto const_tail = read.span<uint32_t>(2);
			static_assert(std::is_same_v<decltype(const_tail), std::span<uint32_t const>>);
			PR_EXPECT(tail.data() == page + 3 && tail.size() == 2);
			PR_EXPECT(const_tail.data() == tail.data() && const_tail.size() == tail.size());

			// Exact-fit ranges and one-past addresses are valid; neither empty view grants access to another element.
			PR_EXPECT(read.span<uint32_t>(1, 3).size() == 3);
			PR_EXPECT(alloc.span<uint32_t>(4).empty());
			PR_EXPECT(read.span<uint32_t>(4, 0).data() == page + 5);
			PR_EXPECT(alloc.ptr<uint32_t>(4) == page + 5);
		}

		// Invalid lengths and element offsets are rejected before creating a pointer or a span.
		PRUnitTestMethod(RejectInvalidRanges, Quick)
		{
			// Exercise both access modes and counts that cannot safely be added to the start.
			uint32_t page[4] = {};
			auto alloc = GpuTransferAllocation(nullptr, nullptr, type_ptr<uint8_t>(page), 0, sizeof(page));
			auto const& read = alloc;
			PR_THROWS(alloc.span<uint32_t>(2, -1), std::runtime_error);
			PR_THROWS(read.span<uint32_t>(2, std::numeric_limits<int64_t>::max() - 1), std::runtime_error);
			PR_THROWS(alloc.span<uint32_t>(4, 1), std::runtime_error);
			PR_THROWS(read.ptr<uint32_t>(-1), std::runtime_error);
			PR_THROWS(alloc.ptr<uint32_t>(5), std::runtime_error);

			// A partial final element must not disappear through integer division.
			auto partial = GpuTransferAllocation(nullptr, nullptr, type_ptr<uint8_t>(page), 0, sizeof(page) - 1);
			PR_THROWS(partial.span<uint32_t>(), std::runtime_error);
		}
	};
}
#endif

