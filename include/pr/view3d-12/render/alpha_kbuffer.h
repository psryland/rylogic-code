//*********************************************
// View 3d
//  Copyright (c) Rylogic Ltd 2022
//*********************************************
#pragma once
#include "pr/view3d-12/forward.h"
#include "pr/view3d-12/texture/texture_2D.h"

namespace pr::rdr12
{
	struct AlphaKBuffer
	{
		using GpuViewHeap = ::pr::compute::GpuDescriptorHeap<D3D12_DESCRIPTOR_HEAP_TYPE_CBV_SRV_UAV>;
		using GfxCmdList = ::pr::compute::GfxCmdList;
		using Viewport = ::pr::compute::Viewport;
		using ClearValue = ::pr::compute::ClearValue;

		// Render target formats of the weighted transparency buffers. The weighted pass PSO must use the same formats.
		inline static constexpr DXGI_FORMAT WeightedAccumFormat = DXGI_FORMAT_R16G16B16A16_FLOAT;
		inline static constexpr DXGI_FORMAT WeightedRevealFormat = DXGI_FORMAT_R16G16_FLOAT;
		inline static constexpr DXGI_FORMAT WeightedAddFormat = DXGI_FORMAT_R11G11B10_FLOAT;

		Texture2DPtr m_opaque_colour_1x; // 1x resolved opaque colour used as the base for alpha resolve
		Texture2DPtr m_opaque_depth_1x;  // 1x depth of the nearest opaque sample per pixel. The alpha passes depth test against it, so hidden fragments are rejected before shading
		Texture2DPtr m_alpha_colour;     // Per-pixel nearest four alpha colours, RGBA8 packed in uint lanes
		Texture2DPtr m_alpha_depth;      // Per-pixel nearest four D24 depths, with packed OIA bytes in high bits
		Texture2DPtr m_alpha_rt_attrs;   // Optional normals and reflectivities for the same four layers, used only by ray traced reflections
		Texture2DPtr m_weighted_behind;  // Weighted transparency accumulation (premultiplied rgb, alpha) of fragments behind the nearest K-buffer layer
		Texture2DPtr m_weighted_front;   // Weighted transparency accumulation (premultiplied rgb, alpha) of fragments in front of the nearest K-buffer layer
		Texture2DPtr m_weighted_reveal;  // Product of (1 - alpha) of the weighted fragments: r = behind group, g = front group
		Texture2DPtr m_weighted_add_behind; // Summed additive light of weighted fragments behind the nearest K-buffer layer
		Texture2DPtr m_weighted_add_front;  // Summed additive light of weighted fragments in front of the nearest K-buffer layer
		D3DPtr<ID3D12RootSignature> m_signature_alpha_resolve;
		D3DPtr<ID3D12PipelineState> m_pso_alpha_resolve;

		AlphaKBuffer();

		// Release all owned resources
		void Release();

		// Resize the buffers to 'size'. 'ds_clear' gives the format of the opaque depth buffers that 'ResolveOpaqueDepth' reads.
		void Resize(Renderer& rdr, iv2 size, ClearValue rt_clear, ClearValue ds_clear);

		// Select the transparent reflection payload before recording any commands for a view.
		void SetReflectionAttributes(Renderer& rdr, bool required);

		// Clear the buffers for the next frame
		void Clear(GfxCmdList& cmd_list, GpuViewHeap& heap_view);

		// Copy the opaque buffer 'source' into the 1x resolved buffer using resolve or direct copy
		void CopyOpaqueBuffer(GfxCmdList& cmd_list, ID3D12Resource* source, DXGI_FORMAT format, bool resolve);

		// Reduce the opaque depth buffer of 'bb' to the nearest sample per pixel in 'm_opaque_depth_1x', and leave it ready to bind as the alpha passes' depth buffer.
		// 'bb' must have the size given to 'Resize' and the depth format 'ds_format' (as given to 'Resize'). Its depth buffer is left in the resolve or copy source state.
		void ResolveOpaqueDepth(GfxCmdList& cmd_list, BackBuffer const& bb, DXGI_FORMAT ds_format);

		// Composite the collected alpha buffer and the weighted transparency over the resolved opaque colour.
		// 'dither_amount' is the dither noise amplitude, in 8-bit sRGB steps, applied to pixels with alpha coverage. Zero disables dithering.
		void ResolveAlpha(GfxCmdList& cmd_list, GpuViewHeap& heap_view, BackBuffer const& bb_post, Viewport const& viewport, D3D12_RECT const& scissor, float dither_amount);

		// True if this AlphaKBuffer is valid and ready for use
		explicit operator bool() const;
	};
}
