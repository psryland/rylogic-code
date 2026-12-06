//*********************************************
// View 3d
//  Copyright (c) Rylogic Ltd 2022
//*********************************************
#include "pr/view3d-12/render/alpha_kbuffer.h"
#include "pr/view3d-12/main/renderer.h"
#include "pr/view3d-12/render/back_buffer.h"
#include "pr/view3d-12/resource/resource_factory.h"
#include "pr/view3d-12/shaders/shader.h"
#include "pr/view3d-12/shaders/shader_forward.h"
#include "pr/view3d-12/texture/texture_desc.h"
#include "view3d-12/src/shaders/common.h"

namespace pr::rdr12
{
	using namespace ::pr::compute;

	struct EReg
	{
		inline static constexpr auto OpaqueColour = ESRVReg::t0;
		inline static constexpr auto AlphaColour = ESRVReg::t1;
		inline static constexpr auto AlphaDepth = ESRVReg::t2;
		inline static constexpr auto Constants = ECBufReg::b0;
	};
	enum class EResolveRootParam
	{
		Textures = 0,
		Constants = 1,
	};

	AlphaKBuffer::AlphaKBuffer()
		: m_opaque_colour_1x()
		, m_opaque_depth_1x()
		, m_alpha_colour()
		, m_alpha_depth()
		, m_alpha_rt_attrs()
		, m_weighted_behind()
		, m_weighted_front()
		, m_weighted_reveal()
		, m_weighted_add_behind()
		, m_weighted_add_front()
		, m_signature_alpha_resolve()
		, m_pso_alpha_resolve()
	{}

	// Release D3D resources
	void AlphaKBuffer::Release()
	{
		m_opaque_colour_1x = nullptr;
		m_opaque_depth_1x = nullptr;
		m_alpha_colour = nullptr;
		m_alpha_depth = nullptr;
		m_alpha_rt_attrs = nullptr;
		m_weighted_behind = nullptr;
		m_weighted_front = nullptr;
		m_weighted_reveal = nullptr;
		m_weighted_add_behind = nullptr;
		m_weighted_add_front = nullptr;
		m_signature_alpha_resolve = nullptr;
		m_pso_alpha_resolve = nullptr;
	}

	// Resize the buffers to 'size'. 'ds_clear' gives the format of the opaque depth buffers that 'ResolveOpaqueDepth' reads.
	void AlphaKBuffer::Resize(Renderer& rdr, iv2 size, ClearValue rt_clear, ClearValue ds_clear)
	{
		if (size.x == 0 || size.y == 0)
		{
			Release();
			return;
		}

		ResourceFactory factory(rdr);
		auto colour_desc = ResDesc::Tex2D(Image{ size.x, size.y, nullptr, rt_clear.Format }, 1U, EUsage::RenderTarget)
			.clear(rt_clear)
			.def_state(D3D12_RESOURCE_STATE_ALL_SHADER_RESOURCE);
		auto kbuffer_desc = ResDesc::Tex2D(Image{ size.x, size.y, nullptr, DXGI_FORMAT_R32G32B32A32_UINT }, 1U, EUsage::UnorderedAccess)
			.def_state(D3D12_RESOURCE_STATE_ALL_SHADER_RESOURCE);

		// Both SRV and RTV are cast to the sRGB sibling: the resolve PS reads gamma-decoded linear values, and the
		// ray-tracing diagnostic present pass writes through this RTV with a PSO that expects an sRGB render target.
		auto const srgb_format = ::pr::compute::ToSRGB(rt_clear.Format);
		m_opaque_colour_1x = factory.CreateTexture2D(TextureDesc(AutoId, colour_desc).name("KBuffer-OpaqueColour1x").srv_format(srgb_format).rtv_format(srgb_format));
		m_alpha_colour = factory.CreateTexture2D(TextureDesc(AutoId, kbuffer_desc).name("KBuffer-AlphaColour"));
		m_alpha_depth = factory.CreateTexture2D(TextureDesc(AutoId, kbuffer_desc).name("KBuffer-AlphaDepth"));
		m_alpha_rt_attrs = nullptr;

		// The alpha passes depth test against the nearest opaque sample of each pixel, without writing depth, so the GPU can reject hidden fragments before shading them.
		// It is single-sampled because the K-buffer is per pixel: testing per sample would insert one fragment more than once along shared triangle edges.
		auto depth_desc = ResDesc::Tex2D(Image{ size.x, size.y, nullptr, DepthResourceFormat(ds_clear.Format) }, 1U, EUsage::DepthStencil)
			.clear(ds_clear)
			.def_state(D3D12_RESOURCE_STATE_DEPTH_WRITE);
		m_opaque_depth_1x = factory.CreateTexture2D(TextureDesc(AutoId, depth_desc).dsv_format(ds_clear.Format).srv_format(DepthSrvFormat(ds_clear.Format)).name("KBuffer-OpaqueDepth1x"));

		// Weighted transparency accumulates in linear float targets. Half precision is enough for the sums, and the reveal targets clear to one (nothing hidden).
		auto accum_desc = ResDesc::Tex2D(Image{ size.x, size.y, nullptr, WeightedAccumFormat }, 1U, EUsage::RenderTarget)
			.clear(ClearValue(WeightedAccumFormat, ColourZero))
			.def_state(D3D12_RESOURCE_STATE_ALL_SHADER_RESOURCE);
		auto reveal_desc = ResDesc::Tex2D(Image{ size.x, size.y, nullptr, WeightedRevealFormat }, 1U, EUsage::RenderTarget)
			.clear(ClearValue(WeightedRevealFormat, Colour(1.0f, 1.0f, 0.0f, 0.0f)))
			.def_state(D3D12_RESOURCE_STATE_ALL_SHADER_RESOURCE);
		m_weighted_behind = factory.CreateTexture2D(TextureDesc(AutoId, accum_desc).name("KBuffer-WeightedBehind"));
		m_weighted_front = factory.CreateTexture2D(TextureDesc(AutoId, accum_desc).name("KBuffer-WeightedFront"));
		m_weighted_reveal = factory.CreateTexture2D(TextureDesc(AutoId, reveal_desc).name("KBuffer-WeightedReveal"));

		// Additive light is a positive linear sum, so an unsigned packed float target is enough.
		auto add_desc = ResDesc::Tex2D(Image{ size.x, size.y, nullptr, WeightedAddFormat }, 1U, EUsage::RenderTarget)
			.clear(ClearValue(WeightedAddFormat, ColourZero))
			.def_state(D3D12_RESOURCE_STATE_ALL_SHADER_RESOURCE);
		m_weighted_add_behind = factory.CreateTexture2D(TextureDesc(AutoId, add_desc).name("KBuffer-WeightedAddBehind"));
		m_weighted_add_front = factory.CreateTexture2D(TextureDesc(AutoId, add_desc).name("KBuffer-WeightedAddFront"));

		// Create the root signature for the alpha resolve pass
		m_signature_alpha_resolve = RootSig(ERootSigFlags::GraphicsOnly)
			.SRV(EReg::OpaqueColour, 8, D3D12_SHADER_VISIBILITY_PIXEL)
			.U32(EReg::Constants, 1, D3D12_SHADER_VISIBILITY_PIXEL)
			.Create(rdr.d3d(), "KBufferAlphaResolveSig");

		// Create the pipeline state object for the alpha resolve pass
		auto desc = D3D12_GRAPHICS_PIPELINE_STATE_DESC{
			.pRootSignature = m_signature_alpha_resolve.get(),
			.VS = shader_code::kbuffer_resolve_vs,
			.PS = shader_code::kbuffer_alpha_resolve_ps,
			.DS = shader_code::none,
			.HS = shader_code::none,
			.GS = shader_code::none,
			.StreamOutput = StreamOutputDesc{},
			.BlendState = BlendStateDesc{},
			.SampleMask = UINT_MAX,
			.RasterizerState = RasterStateDesc{},
			.DepthStencilState = DepthStateDesc{}.Enabled(false),
			.InputLayout = {},
			.IBStripCutValue = D3D12_INDEX_BUFFER_STRIP_CUT_VALUE_DISABLED,
			.PrimitiveTopologyType = D3D12_PRIMITIVE_TOPOLOGY_TYPE_TRIANGLE,
			.NumRenderTargets = 1U,
			// Match the sRGB RTV cast applied in Window::CreateSwapChain so the PSO writes through an sRGB RTV.
			.RTVFormats = { ::pr::compute::ToSRGB(rt_clear.Format) },
			.DSVFormat = DXGI_FORMAT_UNKNOWN,
			.SampleDesc = MultiSamp(1, 0),
			.NodeMask = 0U,
			.CachedPSO = {},
			.Flags = D3D12_PIPELINE_STATE_FLAG_NONE,
		};
		D3DPtr<ID3D12PipelineState> pso_alpha_resolve;
		Check(rdr.d3d()->CreateGraphicsPipelineState(&desc, __uuidof(ID3D12PipelineState), (void**)pso_alpha_resolve.address_of()));
		DebugName(pso_alpha_resolve, "KBufferAlphaResolvePSO");
		m_pso_alpha_resolve = std::move(pso_alpha_resolve);
	}

	// Select the transparent reflection payload before recording any commands for a view.
	void AlphaKBuffer::SetReflectionAttributes(Renderer& rdr, bool required)
	{
		// Release through the texture's normal deferred GPU lifetime when the previous view was the last consumer.
		if (!required)
		{
			m_alpha_rt_attrs = nullptr;
			return;
		}
		if (m_alpha_rt_attrs != nullptr || !*this)
			return;

		// No initial data or creation barrier is needed: the view's clear is the first GPU writer.
		auto const size = m_alpha_depth->m_dim;
		auto desc = ResDesc::Tex2D(Image{size.x, size.y, nullptr, DXGI_FORMAT_R32G32B32A32_UINT}, 1U, EUsage::UnorderedAccess).def_state(D3D12_RESOURCE_STATE_COMMON);
		ResourceFactory factory(rdr);
		m_alpha_rt_attrs = factory.CreateTexture2D(TextureDesc(AutoId, desc).name("KBuffer-AlphaRtAttrs"));
	}

	// Clear the buffers for the next frame
	void AlphaKBuffer::Clear(GfxCmdList& cmd_list, GpuViewHeap& heap_view)
	{
		if (!*this)
			return;

		BarrierBatch bb(cmd_list);
		bb.Transition(m_alpha_colour->m_res.get(), D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
		bb.Transition(m_alpha_depth->m_res.get(), D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
		if (m_alpha_rt_attrs != nullptr)
			bb.Transition(m_alpha_rt_attrs->m_res.get(), D3D12_RESOURCE_STATE_UNORDERED_ACCESS);

		bb.Transition(m_weighted_behind->m_res.get(), D3D12_RESOURCE_STATE_RENDER_TARGET);
		bb.Transition(m_weighted_front->m_res.get(), D3D12_RESOURCE_STATE_RENDER_TARGET);
		bb.Transition(m_weighted_reveal->m_res.get(), D3D12_RESOURCE_STATE_RENDER_TARGET);
		bb.Transition(m_weighted_add_behind->m_res.get(), D3D12_RESOURCE_STATE_RENDER_TARGET);
		bb.Transition(m_weighted_add_front->m_res.get(), D3D12_RESOURCE_STATE_RENDER_TARGET);
		bb.Commit();

		// The weighted targets are cleared every frame, so the resolve can detect untouched pixels from the reveal value alone.
		float const clear_accum[4] = { 0, 0, 0, 0 };
		float const clear_reveal[4] = { 1, 1, 0, 0 };
		cmd_list.ClearRenderTargetView(m_weighted_behind->m_rtv.m_cpu, clear_accum);
		cmd_list.ClearRenderTargetView(m_weighted_front->m_rtv.m_cpu, clear_accum);
		cmd_list.ClearRenderTargetView(m_weighted_reveal->m_rtv.m_cpu, clear_reveal);
		cmd_list.ClearRenderTargetView(m_weighted_add_behind->m_rtv.m_cpu, clear_accum);
		cmd_list.ClearRenderTargetView(m_weighted_add_front->m_rtv.m_cpu, clear_accum);

		auto alpha_colour_uav = heap_view.Add(m_alpha_colour->m_uav);
		auto alpha_depth_uav = heap_view.Add(m_alpha_depth->m_uav);
		UINT const clear_colour[4] = {};
		UINT const clear_depth[4] = {0x00FFFFFFu, 0x00FFFFFFu, 0x00FFFFFFu, 0x00FFFFFFu};
		cmd_list.ClearUnorderedAccessViewUint(alpha_colour_uav, m_alpha_colour->m_uav.m_cpu, m_alpha_colour->m_res.get(), clear_colour);
		cmd_list.ClearUnorderedAccessViewUint(alpha_depth_uav, m_alpha_depth->m_uav.m_cpu, m_alpha_depth->m_res.get(), clear_depth);
		if (m_alpha_rt_attrs != nullptr)
			cmd_list.ClearUnorderedAccessViewUint(heap_view.Add(m_alpha_rt_attrs->m_uav), m_alpha_rt_attrs->m_uav.m_cpu, m_alpha_rt_attrs->m_res.get(), clear_colour);
	}

	// Copy the opaque buffer 'source' into the 1x resolved buffer using resolve or direct copy
	void AlphaKBuffer::CopyOpaqueBuffer(GfxCmdList& cmd_list, ID3D12Resource* source, DXGI_FORMAT format, bool resolve)
	{
		if (m_opaque_colour_1x == nullptr)
			return;

		BarrierBatch bb(cmd_list);
		bb.Transition(m_opaque_colour_1x->m_res.get(), resolve ? D3D12_RESOURCE_STATE_RESOLVE_DEST : D3D12_RESOURCE_STATE_COPY_DEST);
		bb.Commit();

		if (resolve)
			cmd_list.ResolveSubresource(m_opaque_colour_1x->m_res.get(), source, format);
		else
			cmd_list.CopyResource(m_opaque_colour_1x->m_res.get(), source);

		bb.Transition(m_opaque_colour_1x->m_res.get(), D3D12_RESOURCE_STATE_ALL_SHADER_RESOURCE);
		bb.Commit();
	}

	// Reduce the opaque depth buffer of 'bb' to the nearest sample per pixel, ready to bind as the alpha passes' depth buffer
	void AlphaKBuffer::ResolveOpaqueDepth(GfxCmdList& cmd_list, BackBuffer const& bb, DXGI_FORMAT ds_format)
	{
		// Move both buffers into the transfer states
		auto const msaa = bb.m_multisamp.Count > 1;
		auto src = const_cast<ID3D12Resource*>(bb.m_depth_stencil.get());
		auto dst = m_opaque_depth_1x->m_res.get();
		BarrierBatch barriers(cmd_list);
		barriers.Transition(src, msaa ? D3D12_RESOURCE_STATE_RESOLVE_SOURCE : D3D12_RESOURCE_STATE_COPY_SOURCE);
		barriers.Transition(dst, msaa ? D3D12_RESOURCE_STATE_RESOLVE_DEST : D3D12_RESOURCE_STATE_COPY_DEST);
		barriers.Commit();

		// MAX keeps the nearest sample under reversed depth. The alpha shaders test against the same nearest sample, so the hardware test
		// rejects exactly the fragments that the shaders would discard.
		if (msaa)
		{
			D3DPtr<ID3D12GraphicsCommandList1> cmd_list1;
			Check(cmd_list.get()->QueryInterface(__uuidof(ID3D12GraphicsCommandList1), (void**)cmd_list1.address_of()));
			cmd_list1->ResolveSubresourceRegion(dst, 0, 0, 0, src, 0, nullptr, DepthSrvFormat(ds_format), D3D12_RESOLVE_MODE_MAX);
		}
		else
		{
			cmd_list.CopyResource(dst, src);
		}

		// The alpha passes bind the result as their depth buffer. Their pipelines never write depth, but the view is writable, so it needs the write state.
		barriers.Transition(dst, D3D12_RESOURCE_STATE_DEPTH_WRITE);
		barriers.Commit();
	}

	// Composite the collected alpha buffer over the resolved opaque colour
	void AlphaKBuffer::ResolveAlpha(GfxCmdList& cmd_list, GpuViewHeap& heap_view, BackBuffer const& bb_post, Viewport const& viewport, D3D12_RECT const& scissor, float dither_amount)
	{
		if (m_opaque_colour_1x == nullptr || !*this || bb_post.m_render_target == nullptr)
			return;

		BarrierBatch bb(cmd_list);
		bb.Transition(bb_post.m_render_target.get(), D3D12_RESOURCE_STATE_RENDER_TARGET);
		bb.Transition(m_opaque_colour_1x->m_res.get(), D3D12_RESOURCE_STATE_ALL_SHADER_RESOURCE);
		bb.Transition(m_alpha_colour->m_res.get(), D3D12_RESOURCE_STATE_ALL_SHADER_RESOURCE);
		bb.Transition(m_alpha_depth->m_res.get(), D3D12_RESOURCE_STATE_ALL_SHADER_RESOURCE);
		bb.Transition(m_weighted_behind->m_res.get(), D3D12_RESOURCE_STATE_ALL_SHADER_RESOURCE);
		bb.Transition(m_weighted_front->m_res.get(), D3D12_RESOURCE_STATE_ALL_SHADER_RESOURCE);
		bb.Transition(m_weighted_reveal->m_res.get(), D3D12_RESOURCE_STATE_ALL_SHADER_RESOURCE);
		bb.Transition(m_weighted_add_behind->m_res.get(), D3D12_RESOURCE_STATE_ALL_SHADER_RESOURCE);
		bb.Transition(m_weighted_add_front->m_res.get(), D3D12_RESOURCE_STATE_ALL_SHADER_RESOURCE);
		bb.Commit();

		// The table order matches the resolve shader's registers t0..t7
		Descriptor descriptors[] = { m_opaque_colour_1x->m_srv, m_alpha_colour->m_srv, m_alpha_depth->m_srv, m_weighted_behind->m_srv, m_weighted_front->m_srv, m_weighted_reveal->m_srv, m_weighted_add_behind->m_srv, m_weighted_add_front->m_srv };
		auto textures = heap_view.Add(descriptors);

		cmd_list.SetPipelineState(m_pso_alpha_resolve.get());
		cmd_list.SetGraphicsRootSignature(m_signature_alpha_resolve.get());
		cmd_list.SetGraphicsRootDescriptorTable(EResolveRootParam::Textures, textures);
		cmd_list.SetGraphicsRoot32BitConstants(EResolveRootParam::Constants, 1, &dither_amount);
		cmd_list.OMSetRenderTargets({ &bb_post.m_rtv, 1 }, FALSE, nullptr);
		cmd_list.RSSetViewports({ &viewport, 1U });
		cmd_list.RSSetScissorRects({ &scissor, 1U });
		cmd_list.IASetPrimitiveTopology(ETopo::TriList);
		cmd_list.DrawInstanced(3, 1, 0, 0);
	}

	// True if this AlphaKBuffer is valid and ready for use
	AlphaKBuffer::operator bool() const
	{
		// The raster path does not depend on reflection attributes.
		return m_opaque_depth_1x != nullptr && m_alpha_colour != nullptr && m_alpha_depth != nullptr && m_weighted_behind != nullptr && m_weighted_front != nullptr && m_weighted_reveal != nullptr && m_weighted_add_behind != nullptr && m_weighted_add_front != nullptr;
	}
}

