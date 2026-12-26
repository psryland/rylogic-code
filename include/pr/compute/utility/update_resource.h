//*********************************************
// Compute
//  Copyright (c) Rylogic Ltd 2022
//*********************************************
#pragma once
#include "pr/compute/forward.h"
#include "pr/compute/resource/gpu_transfer_buffer.h"
#include "pr/compute/utility/cmd_list.h"
#include "pr/compute/utility/conversion.h"
#include "pr/compute/utility/wrappers.h"
#include "pr/compute/utility/barrier_batch.h"

namespace pr::compute
{
	enum class EFinalState
	{
		Restore,  // Set the resource back to the state prior to the copy state
		DontSet,  // Leave the resource in the copy state
		Override, // Set the resource to the override state after copy
	};

	// A scope object for updating data in a resource
	template <D3D12_COMMAND_LIST_TYPE ListType>
	struct UpdateSubresourceScope
	{
		// Notes:
		//  - Updating model verts? Use Model::UpdateVertices() instead.
		//  - This class is a scope object for updating a sub resource (including mip maps).
		//    The usage is to create an instance of this class, call 'write' or directly fill
		//    the staging buffer via the 'ptr' methods, then call 'commit' to submit the update
		//    commands to the resource manager command list.
		//  - Treat this class like a transaction. It does nothing unless Commit() is called.
		//  - This class is used for both texture and buffer updates (which makes it a bit confusing).
		//  - Sub Resources are arranged in the following order:
		//      Resource:
		//        +- Plane Slice[0]
		//        |  +- Array Slice[0]
		//        |     +- Mip Slice[0]    (SubRexIdx: 0)
		//        |     +- Mip Slice[1]    (SubRexIdx: 1)
		//        |     +- Mip Slice[2]    (SubRexIdx: 2)
		//        |  +- Array Slice[1]
		//        |     +- Mip Slice[0]    (SubRexIdx: 3)
		//        |     +- Mip Slice[1]    (SubRexIdx: 4)
		//        |     +- Mip Slice[2]    (SubRexIdx: 5)
		//        |  +- Array Slice[2]
		//        |     +- Mip Slice[0]    (SubRexIdx: 6)
		//        |     +- Mip Slice[1]    (SubRexIdx: 7)
		//        |     +- Mip Slice[2]    (SubRexIdx: 8)
		//        +- Plane Slice[1]
		//        |  etc...
		//        |
		//    A Plane slice is for planar textures (like DXGI_FORMAT_NV12). Typical textures have only one plane.
		//    An Array slice is for texture arrays (like cube maps). Typical textures have only one array slice. 3D textures only have one array slice
		//  - It's too complicated to handle all possible resource types (arrays, mips, planes, etc), so this class only handles single images (1D, 2D, or 3D)
		//    Array textures should use an UpdateSubresourceScope for each array slice.

		using footprints_t = pr::vector<D3D12_PLACED_SUBRESOURCE_FOOTPRINT, 16>;
		using staging_buf_t = GpuUploadBuffer::Allocation;
		using CmdList = CmdList<ListType>;

		CmdList&        m_cmd_list;     // The command list to perform the update in
		ID3D12Resource* m_dest;         // The destination resource to be updated
		int             m_mip0, m_mipN; // The mip-map range to update. *Note* != the subresource index
		int             m_sub0;         // The subresource index of the 0th mip of the array slice
		int             m_alignment;    // The alignment requirements of the data in the upload buffer
		Box             m_range;        // The subrange to update within the resource (in elements not bytes (except for 1-D buffers), and always relative to mip 0)
		footprints_t    m_layout;       // Staging footprints, one for each requested mip
		staging_buf_t   m_staging;      // The allocation within the upload buffer

		// ** Remember to call Commit before the leaving the scope **

		// Constructor for updating 1D buffers
		UpdateSubresourceScope(CmdList& cmd_list, GpuUploadBuffer& upload, ID3D12Resource* dest, int alignment, int first = 0, int range = limits<int>::max())
			: UpdateSubresourceScope(cmd_list, upload, dest, 0, 0, 1, alignment, { first, 0, 0 }, { range, 1, 1 })
		{}

		// Constructor for updating 2D/3D textures
		UpdateSubresourceScope(CmdList& cmd_list, GpuUploadBuffer& upload, ID3D12Resource* dest, int array_slice, int mip0, int mipN, int alignment, iv3 first = iv3::Zero(), iv3 range = iv3::Max())
			: m_cmd_list(cmd_list)
			, m_dest(dest)
			, m_mip0(mip0)
			, m_mipN(mipN)
			, m_sub0()
			, m_alignment(alignment)
			, m_range(first, range)
			, m_layout()
			, m_staging()
		{
			// This is constructed with a command list and upload buffer so that updates can happen in parallel
			// during a RenderStep. This is way more efficient than constructing a ResourceFactory for updates.
			// When an update needs to happen outside of a RenderStep, then a resource factory can be used.
			auto device = m_cmd_list.d3d();

			// Check buffer types. Buffers don't have mip levels or array slices
			auto ddesc = dest->GetDesc();
			if (m_mip0 < 0 || m_mip0 >= ddesc.MipLevels || m_mipN < 0 || m_mip0 + m_mipN > ddesc.MipLevels)
				throw std::runtime_error("Mip range is out of bounds for this texture");
			if (ddesc.Dimension == D3D12_RESOURCE_DIMENSION_BUFFER && (m_mip0 != 0 || m_mipN != 1 || array_slice != 0))
				throw std::runtime_error("Destination resource is a buffer, but sub-resource range is given");
			if (ddesc.Dimension == D3D12_RESOURCE_DIMENSION_TEXTURE3D && (array_slice != 0))
				throw std::runtime_error("Arrays of 3D textures are not supported");
			if (ddesc.Dimension != D3D12_RESOURCE_DIMENSION_TEXTURE3D && (array_slice < 0 || array_slice >= ddesc.DepthOrArraySize))
				throw std::runtime_error("Array slice is out of bounds for this texture");

			// Clip the range to the destination resource dimensions
			m_range.Clip(iv3::Zero(), ddesc.Dimension == D3D12_RESOURCE_DIMENSION_TEXTURE3D
				? iv3(s_cast<int>(ddesc.Width), s_cast<int>(ddesc.Height), s_cast<int>(ddesc.DepthOrArraySize))
				: iv3(s_cast<int>(ddesc.Width), s_cast<int>(ddesc.Height), 1));

			// If the update volume is clipped away, then there's nothing to do. 'Write' and 'Commit' are no-ops without a staging layout.
			if (m_range.right <= m_range.left || m_range.bottom <= m_range.top || m_range.back <= m_range.front)
				return;

			// Calculate the sub resource range spanned by [m_mip0, m_mip0 + m_mipN)
			auto array_length = ddesc.Dimension == D3D12_RESOURCE_DIMENSION_TEXTURE3D ? 1 : ddesc.DepthOrArraySize;
			m_sub0 = SubResIndex(0, ddesc.MipLevels, array_slice, array_length); // Subresource index of the array slice

			// A single uncompressed 2D rectangle needs only its own footprint. Commit still targets the original array slice and mip.
			// Keep the device's full layouts for chains (a small box may span more levels than its size permits) and padded block edges.
			auto first_sub = m_sub0 + m_mip0;
			if (m_mipN == 1 && ddesc.Dimension == D3D12_RESOURCE_DIMENSION_TEXTURE2D && !IsCompressed(ddesc.Format))
			{
				// Ask the device for the row and slice padding of a standalone image, not the placement alignment of the destination.
				auto const size = m_range.size(m_mip0);
				ddesc.Alignment = 0;
				ddesc.Width = s_cast<UINT64>(size.x);
				ddesc.Height = s_cast<UINT>(size.y);
				ddesc.DepthOrArraySize = 1;
				ddesc.MipLevels = 1;
				first_sub = 0;
			}

			// The device includes the aligned offsets between mips in the total size.
			auto total_size = 0ULL;
			m_layout.resize(m_mipN);
			device->GetCopyableFootprints(&ddesc, first_sub, m_mipN, 0ULL, m_layout.data(), nullptr, nullptr, &total_size);

			// Get a staging buffer big enough for all of the updated mips
			m_staging = upload.Alloc(s_cast<int64_t>(total_size), m_alignment);

			// 'GetCopyableFootprints' returns values relative to the start of the staging resource, but,
			// 'staging' is an allocation *within* the staging resource, so we need to adjust the Offset values.
			for (auto i = 0; i != m_mipN; ++i)
				m_layout[i].Offset += m_staging.m_ofs;
		}
		UpdateSubresourceScope(UpdateSubresourceScope&& rhs) noexcept
			: m_cmd_list(rhs.m_cmd_list)
			, m_dest(std::move(rhs.m_dest))
			, m_mip0(rhs.m_mip0)
			, m_mipN(rhs.m_mipN)
			, m_sub0(rhs.m_sub0)
			, m_alignment(rhs.m_alignment)
			, m_range(std::move(rhs.m_range))
			, m_layout(std::move(rhs.m_layout))
			, m_staging(std::move(rhs.m_staging))
		{
			// Shouldn't need to worry about Commit() being called on a moved-from object.
		}
		UpdateSubresourceScope(UpdateSubresourceScope const&) = delete;
		UpdateSubresourceScope& operator =(UpdateSubresourceScope&& rhs) = delete;
		UpdateSubresourceScope& operator =(UpdateSubresourceScope const&) = delete;
		~UpdateSubresourceScope() = default;

		// Return a pointer to the staging buffer memory for the given mip level.
		// 'mip' is relative to 'm_mip0' that was passed to the constructor.
		// Note: there is no 'end' because RowPitch != Width which means 'end' isn't well defined.
		template <typename TElement> TElement const* ptr(int mip = 0) const
		{
			// Make sure the mip is within the range of mips being updated, and that the update has staging memory
			if (mip < 0 || mip >= m_mipN)
				throw std::runtime_error("Mip level out of range for this update");
			if (m_layout.empty())
				throw std::runtime_error("The update range is empty, so there is no staging memory");

			// The mip in the staging buffer
			auto const& layout = m_layout[mip];
			return type_ptr<TElement>(m_staging.m_mem + layout.Offset);
		}
		template <typename TElement> TElement* ptr(int mip = 0)
		{
			return const_call(ptr<TElement>(mip));
		}
		template <typename TElement> TElement const* ptr(iv3 pos, int mip = 0) const
		{
			// The z slice in the staging buffer
			auto slice = byte_ptr(ptr<TElement>(mip));

			// The dimensions of the range being updated. 'mip' is relative to 'm_mip0' but 'm_range' is relative to mip 0.
			auto const& dim = m_range.size(m_mip0 + mip);
			if (pos.x < 0 || pos.x >= dim.x ||
				pos.y < 0 || pos.y >= dim.y ||
				pos.z < 0 || pos.z >= dim.z)
				throw std::runtime_error("Position out of range for this update");

			// Return a pointer to the position on the mip
			auto const& layout = m_layout[mip];
			auto block = IsCompressed(layout.Footprint.Format) ? 4 : 1;
			if (pos.x % block || pos.y % block)
				throw std::runtime_error("A block format has no individually addressable texels");

			// A compressed element is a complete block. Footprint height is in texels, not stored rows.
			return type_ptr<TElement>(
				slice + size_t(layout.Footprint.RowPitch) * ((layout.Footprint.Height + block - 1) / block) * pos.z +
				layout.Footprint.RowPitch * (pos.y / block) + sizeof(TElement) * (pos.x / block));
		}
		template <typename TElement> TElement* ptr(iv3 pos, int mip = 0)
		{
			return const_call(ptr<TElement>(pos, mip));
		}

		// Copy data from the given images to the staging buffer. Each image is a mip.
		// 'partial_data' indicates the image data does not file the entire resource.
		void Write(std::span<Image const> images, bool partial_data = false)
		{
			// Note: 'images' is an image for each mip level. The images must be 1D, 2D, or 3D textures and *NOT* texture arrays.
			// This object only handles a single array slice. So, if the destination resource is a texture array, then the caller
			// must call this function once for each array slice.

			// There must be one image per mip level being updated
			if (s_cast<int>(images.size()) != m_mipN)
				throw std::runtime_error("Insufficient image data provided");

			// Nothing is staged when the update range was clipped away
			if (m_layout.empty())
				return;

			auto check_size = [partial_data](int res_size, int image_dim)
			{
				return partial_data ? res_size >= image_dim : res_size == image_dim;
			};

			// Copy data from 'images' into the staging buffer
			for (auto i = 0; i != m_mipN; ++i)
			{
				auto const& image = images[i];                  // The initialisation data for the subresource at mip level 'm_mip0 + i'.
				auto const& layout = m_layout[i];               // The dimensions of the subresource within 'm_dest' at 'sub0 + m_mip0 + i'.
				auto size = m_range.size(m_mip0 + i);           // The size of the range to be updated (in both 'm_dest' and 'm_staging') at 'm_mip0 + i'
				auto staging = m_staging.m_mem + layout.Offset; // The pointer to the start of the mip in staging buffer memory

				if (!check_size(size.z, image.m_dim.z))
					throw std::runtime_error("Image size mismatch (depth)");
				if (!check_size(size.y, image.m_dim.y))
					throw std::runtime_error("Image size mismatch (height)");
				if (!check_size(size.x, image.m_dim.x) && image.m_format != DXGI_FORMAT_R8_UNORM)
					throw std::runtime_error("Image size mismatch (width)");
				if (!check_size(size.x, image.m_pitch.x) && image.m_format == DXGI_FORMAT_R8_UNORM)
					throw std::runtime_error("Image size mismatch (pitch)");

				// Copy only the logical bytes of each row. The source stride may include padding that the staging row does not have.
				// Byte buffers use R8_UNORM with the row pitch as the byte count.
				auto row_bytes = image.m_format == DXGI_FORMAT_R8_UNORM ? image.m_pitch.x : Pitch(iv3(image.m_dim.x, 1, 1), image.m_format).x;
				assert(image.m_pitch.x >= row_bytes && "The image row pitch is smaller than its row data");
				if (row_bytes > s_cast<int>(layout.Footprint.RowPitch))
					throw std::runtime_error("Image size mismatch (row pitch)");

				// Copy from 'image' to the staging resource. Remember, 'image' and the staging buffer are logically
				// the same size and represent a box within 'm_dest'. So, no position offset is needed here, we only
				// need the position in the final UpdateResource call.
				auto block = IsCompressed(layout.Footprint.Format) ? 4 : 1;
				auto dst_rows = (layout.Footprint.Height + block - 1) / block;
				auto src_rows = (image.m_dim.y + block - 1) / block;
				for (auto z = 0; z != image.m_dim.z; ++z)
				{
					// The minimum row pitch for the staging memory seems to be 256 bytes. So don't assume
					// bytes_per_element = Footprint.RowPitch / dim.x. This is why we need to copy row by row.
					// 'layout.Offset' is the byte offset from the start of 'm_dest' to the current mip.
					auto src_slice = image.Slice(z);
					auto dst_slice = staging + size_t(layout.Footprint.RowPitch) * dst_rows * z;

					// Copy each row of the slice
					for (auto y = 0; y != src_rows; ++y)
					{
						memcpy(
							dst_slice + layout.Footprint.RowPitch * y,
							src_slice.m_data.bptr + image.m_pitch.x * y,
							row_bytes);
					}
				}
			}
		}
		void Write(Image const& image, bool partial_data = false)
		{
			Write({ &image, 1 }, partial_data);
		}

		// Submit the command to the command list.
		void Commit(EFinalState state = EFinalState::Restore, D3D12_RESOURCE_STATES override_state = {})
		{
			// Nothing is staged when the update range was clipped away
			if (m_layout.empty())
				return;

			BarrierBatch barriers(m_cmd_list);
			auto ddesc = m_dest->GetDesc();

			// Copy the current resource state
			ResStateData res_state = m_cmd_list.ResState(m_dest);

			// Add the command to copy from the staging resource to the destination resource
			if (ddesc.Dimension == D3D12_RESOURCE_DIMENSION_BUFFER)
			{
				barriers.Transition(m_dest, D3D12_RESOURCE_STATE_COPY_DEST);
				barriers.Commit();

				auto pos = m_range.pos(m_mip0);
				auto size = m_range.size(m_mip0);
				m_cmd_list.CopyBufferRegion(m_dest, s_cast<UINT64>(pos.x), m_staging.m_res, m_staging.m_ofs, s_cast<UINT64>(size.x) * 1);

				// Transition the resource to the final state (if provided)
				if (state != EFinalState::DontSet)
				{
					barriers.Transition(m_dest, state == EFinalState::Override ? override_state : res_state.Mip0State());
					barriers.Commit();
				}
			}
			else
			{
				for (auto i = 0; i != m_mipN; ++i)
				{
					auto const& layout = m_layout[i];
					auto box = m_range.mip(m_mip0 + i);
					auto sub = s_cast<uint32_t>(m_sub0 + m_mip0 + i);

					// 'Write' stages the update box at the origin of the mip's footprint, so copy from there to the box position in 'm_dest'
					auto src_box = Box(iv3::Zero(), m_range.size(m_mip0 + i));
					if (IsCompressed(layout.Footprint.Format))
					{
						// D3D copies whole blocks, including the padded edge of a small or non-multiple-of-four mip.
						// Only an edge of the destination mip may include padding.
						auto w = std::max(UINT(ddesc.Width >> (m_mip0 + i)), 1u);
						auto h = std::max(ddesc.Height >> (m_mip0 + i), 1u);
						if (box.left % 4 || box.top % 4 || (box.right % 4 && box.right != w) || (box.bottom % 4 && box.bottom != h))
							throw std::runtime_error("A compressed texture update must cover whole blocks");

						src_box.right = (src_box.right + 3) & ~3u;
						src_box.bottom = (src_box.bottom + 3) & ~3u;
					}

					barriers.Transition(m_dest, D3D12_RESOURCE_STATE_COPY_DEST, sub);
					barriers.Commit();

					D3D12_TEXTURE_COPY_LOCATION src =
					{
						.pResource = m_staging.m_res,
						.Type = D3D12_TEXTURE_COPY_TYPE_PLACED_FOOTPRINT,
						.PlacedFootprint = layout,
					};
					D3D12_TEXTURE_COPY_LOCATION dst =
					{
						.pResource = m_dest,
						.Type = D3D12_TEXTURE_COPY_TYPE_SUBRESOURCE_INDEX,
						.SubresourceIndex = sub,
					};
					m_cmd_list.CopyTextureRegion(&dst, s_cast<UINT>(box.left), s_cast<UINT>(box.top), s_cast<UINT>(box.front), &src, &src_box);

					// Transition the resource to the final state (if provided). States are tracked per subresource, not per mip.
					if (state != EFinalState::DontSet)
					{
						barriers.Transition(m_dest, state == EFinalState::Override ? override_state : res_state[s_cast<int>(sub)], sub);
						barriers.Commit();
					}
				}
			}
		}

		// Return the sub resource index for the given mip level, array slice, and plane slice
		constexpr static int SubResIndex(int mip, int mip_count, int array_slice, int array_length, int plane_slice = 0)
		{
			return mip + mip_count * (array_slice + array_length * plane_slice);
		}
	};

	using GfxUpdateSubresourceScope = UpdateSubresourceScope<D3D12_COMMAND_LIST_TYPE_DIRECT>;
	using ComUpdateSubresourceScope = UpdateSubresourceScope<D3D12_COMMAND_LIST_TYPE_COMPUTE>;
}

