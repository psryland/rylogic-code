//*********************************************
// View 3d
//  Copyright (c) Rylogic Ltd 2022
//*********************************************
#include "view3d-12/src/render/render_forward.h"
#include "pr/view3d-12/main/renderer.h"
#include "pr/view3d-12/main/window.h"
#include "pr/view3d-12/render/back_buffer.h"
#include "pr/view3d-12/render/drawlist_element.h"
#include "pr/view3d-12/instance/instance.h"
#include "pr/view3d-12/scene/scene.h"
#include "pr/view3d-12/model/nugget.h"
#include "pr/view3d-12/model/model.h"
#include "pr/view3d-12/model/skinned_geometry.h"
#include "pr/view3d-12/model/skin.h"
#include "pr/view3d-12/model/pose.h"
#include "pr/view3d-12/lighting/shadow_view.h"
#include "pr/view3d-12/model/vertex_layout.h"
#include "pr/view3d-12/material/material_simple.h"
#include "pr/view3d-12/material/material_pbr.h"
#include "pr/view3d-12/ray_tracing/render_ray_tracing.h"
#include "pr/view3d-12/shaders/shader.h"
#include "pr/view3d-12/shaders/shader_forward.h"
#include "pr/view3d-12/texture/texture_base.h"
#include "pr/view3d-12/texture/texture_2d.h"
#include "pr/view3d-12/texture/texture_cube.h"
#include "pr/view3d-12/sampler/sampler.h"
#include "pr/view3d-12/resource/resource_factory.h"
#include "pr/view3d-12/scene/cloud_sky.h"
#include "pr/view3d-12/texture/texture_desc.h"
#include "pr/view3d-12/utility/pipe_state.h"
#include "view3d-12/src/shaders/common.h"

namespace pr::rdr12
{
	using namespace ::pr::compute;

	// Restore the additive accumulation blend of the weighted transparency pass on render target 0. Alpha variant nuggets set an ordinary
	// alpha blend on render target 0, which would otherwise replace the weighted pass blend when the pipeline is composed.
	static void ApplyWeightedBlend(PipeStateDesc& desc)
	{
		desc.Apply(PSO<EPipeState::BlendState0>({
			.BlendEnable = TRUE,
			.LogicOpEnable = FALSE,
			.SrcBlend = D3D12_BLEND_ONE,
			.DestBlend = D3D12_BLEND_ONE,
			.BlendOp = D3D12_BLEND_OP_ADD,
			.SrcBlendAlpha = D3D12_BLEND_ONE,
			.DestBlendAlpha = D3D12_BLEND_ONE,
			.BlendOpAlpha = D3D12_BLEND_OP_ADD,
			.LogicOp = D3D12_LOGIC_OP_NOOP,
			.RenderTargetWriteMask = D3D12_COLOR_WRITE_ENABLE_ALL,
		}));
	}

	// Apply the states that a sub-pass imposes on a composed pipeline, after the nugget, instance and material have chosen theirs.
	static void ApplySubPassState(PipeStateDesc& desc, RenderForward::ESubPass sub_pass)
	{
		// The alpha sub-passes test against the K-buffer's opaque depth without writing it, so no override may enable depth writes there
		switch (sub_pass)
		{
			case RenderForward::ESubPass::Opaque:
			{
				return;
			}
			case RenderForward::ESubPass::Alpha:
			{
				desc.Apply(PSO<EPipeState::DepthWriteMask>(D3D12_DEPTH_WRITE_MASK_ZERO));
				return;
			}
			case RenderForward::ESubPass::AlphaWeighted:
			{
				desc.Apply(PSO<EPipeState::DepthWriteMask>(D3D12_DEPTH_WRITE_MASK_ZERO));
				ApplyWeightedBlend(desc);
				return;
			}
			default:
			{
				throw std::runtime_error("Unknown forward sub-pass");
			}
		}
	}

	// True if the material's alpha can make the stock forward pixel shaders discard pixels. Materials without an alpha component are opaque.
	static bool MaterialMayDiscard(Material const& material)
	{
		// Masked alpha discards below its cutoff. Blended alpha is treated as discarding too, so that only plainly opaque materials skip discards.
		auto const* alpha = material.Component<materials::Alpha>();
		if (alpha == nullptr)
			return false;

		switch (alpha->m_mode)
		{
			case materials::EAlphaMode::Opaque:
			{
				return false;
			}
			case materials::EAlphaMode::Mask:
			case materials::EAlphaMode::Blend:
			{
				return true;
			}
			default:
			{
				throw std::runtime_error("Unknown PBR alpha mode");
			}
		}
	}

	// The procedural sky's low cloud accumulated over frames. The sky shader reads the previous frame's history and writes this frame's.
	struct RenderForward::SkyHistory
	{
		// The history textures, with one texel per 2x2 pixel quad of the render target. [0] is written this frame, [1] holds the previous frame.
		Texture2DPtr m_tex[2];
		iv2 m_size;

		// The previous frame's viewport, world to screen transform, and low cloud drift (see ICloudSky::LowCloudDrift), and whether the previous frame wrote the history.
		v4 m_prev_viewport;
		m4x4 m_prev_w2s;
		std::array<double, 2> m_prev_cloud_drift;
		bool m_valid;

		// The number of frames accumulated, which selects each frame's offset along the march steps.
		uint64_t m_frame;

		// The constants for this frame's shaders.
		shaders::fwd::SkyHistory m_constants;

		SkyHistory()
			: m_tex()
			, m_size()
			, m_prev_viewport()
			, m_prev_w2s(m4x4::Identity())
			, m_prev_cloud_drift()
			, m_valid()
			, m_frame()
			, m_constants()
		{}
	};

	// The reflection of the opaque scene, read directly from the mirror or projected from the main view (see reflection_plane.hlsl).
	// The source is the mirror view: the opaque scene and the sky drawn from the mirror image of the camera, with the near plane moved onto the
	// reflection plane. It holds the true reflection, including surfaces that near objects hide from the camera and objects beyond the edges of the
	// screen. When there is no mirror view, e.g. for an orthographic camera, the main view is projected pixel for pixel instead.
	struct RenderForward::ReflectionPlane
	{
		// Root parameters of the projection passes. Each view gets its own table, because consecutive heap entries can wrap around the ring.
		enum class EParam { Constants, Colour, Depth, Key, Raw, Final };

		// Matches 'CBufReflectionPlane' in reflection_plane.hlsl
		struct Constants
		{
			m4x4 source_inverse;
			m4x4 w2s;
			v4 plane;
			v4 viewport;
			v4 cam;
			v4 src0;
			v4 src1;
			v4 src2;
		};

		// The passes' shared root signature and their pipeline states
		D3DPtr<ID3D12RootSignature> m_sig;
		D3DPtr<ID3D12PipelineState> m_mirror;
		D3DPtr<ID3D12PipelineState> m_project;
		D3DPtr<ID3D12PipelineState> m_write;
		D3DPtr<ID3D12PipelineState> m_fill;

		// Root parameters of the mirror view's mask pass, and of the tile pass that finds which tiles of the main view show the plane
		enum class EMaskParam { Constants, Tiles };
		enum class EMaskTilesParam { Constants, Depth, Tiles };

		// The width and height, in main view pixels, of a mask tile. Must match 'ReflectionMaskTileSize' in reflection_mask.hlsl.
		static constexpr int MaskTileSize = 8;

		// The margin, as a fraction of the viewport height, around the pixels that show the plane within which the mirror view is still drawn.
		// Waves bend the reflected rays, so the reflection is also read a short distance from the pixel that shows it.
		static constexpr float MaskMarginFraction = 0.01f;

		// Matches 'CBufReflectionMask' in reflection_mask.hlsl
		struct MaskConstants
		{
			m4x4 s2w;
			v4 plane;
			v4 cam;
			v4 ndc_map;
			v4 load;
			v4 bounds;
		};

		// The mask pass's root signature and pipeline state. It writes only the mirror view's depth.
		D3DPtr<ID3D12RootSignature> m_mask_sig;
		D3DPtr<ID3D12PipelineState> m_mask;

		// The tile pass's root signature and pipeline state, and the tiles it writes for the mask to read. The tiles cover the back buffer.
		D3DPtr<ID3D12RootSignature> m_mask_tiles_sig;
		D3DPtr<ID3D12PipelineState> m_mask_tiles;
		Texture2DPtr m_mask_tile_tex;

		// Detects whether the mask leaves any mirror pixel open. 'm_open_test' draws a full-screen triangle that passes the depth test only at
		// open pixels, inside a binary occlusion query. The query result is resolved into 'm_open_predicate', which predicates the mirror's draws,
		// so the GPU skips them when no pixel shows the plane, without the CPU waiting for the result.
		D3DPtr<ID3D12PipelineState> m_open_test;
		D3DPtr<ID3D12QueryHeap> m_open_query;
		D3DPtr<ID3D12Resource> m_open_predicate;

		// The main-view projection's depth keys and raw colours, and the final reflection read by the shaders on either path.
		// All are the size of the back buffer.
		Texture2DPtr m_key;
		Texture2DPtr m_raw;
		Texture2DPtr m_final;
		iv2 m_size;

		// The mirror view's colour and depth, and the drawn size in pixels. They use the main target's formats and sampling, so the scene's
		// pipeline states draw into them.
		Texture2DPtr m_mirror_colour;
		Colour m_mirror_clear;
		Texture2DPtr m_mirror_depth;
		iv2 m_mirror_size;

		// This frame's mirror camera. 'm_mirror_w2s' maps world positions to the mirror target's clip space and 'm_mirror_eye' is the reflected eye.
		shaders::fwd::ViewOverride m_view;
		m4x4 m_mirror_w2s;
		v4 m_mirror_eye;

		// True when the mirror view is drawn this frame
		bool m_active;

		// The constants for this frame's shaders.
		shaders::fwd::ReflectionPlane m_constants;

		ReflectionPlane(ID3D12Device4* device, DXGI_FORMAT ds_format, MultiSamp ms)
			: m_sig()
			, m_mirror()
			, m_project()
			, m_write()
			, m_fill()
			, m_mask_sig()
			, m_mask()
			, m_mask_tiles_sig()
			, m_mask_tiles()
			, m_mask_tile_tex()
			, m_open_test()
			, m_open_query()
			, m_open_predicate()
			, m_key()
			, m_raw()
			, m_final()
			, m_size()
			, m_mirror_colour()
			, m_mirror_clear()
			, m_mirror_depth()
			, m_mirror_size()
			, m_view()
			, m_mirror_w2s(m4x4::Identity())
			, m_mirror_eye()
			, m_active()
			, m_constants()
		{
			// Both paths share the source and final texture bindings. Only main-view projection needs the intermediate textures.
			m_sig = RootSig(ERootSigFlags::ComputeOnly)
				.U32(ECBufReg::b0, sizeof(Constants) / sizeof(uint32_t))
				.SRV(ESRVReg::t0, 1, D3D12_SHADER_VISIBILITY_ALL, D3D12_DESCRIPTOR_RANGE_FLAG_DESCRIPTORS_VOLATILE)
				.SRV(ESRVReg::t1, 1, D3D12_SHADER_VISIBILITY_ALL, D3D12_DESCRIPTOR_RANGE_FLAG_DESCRIPTORS_VOLATILE)
				.UAV(EUAVReg::u0, 1, D3D12_SHADER_VISIBILITY_ALL, D3D12_DESCRIPTOR_RANGE_FLAG_DESCRIPTORS_VOLATILE)
				.UAV(EUAVReg::u1, 1, D3D12_SHADER_VISIBILITY_ALL, D3D12_DESCRIPTOR_RANGE_FLAG_DESCRIPTORS_VOLATILE)
				.UAV(EUAVReg::u2, 1, D3D12_SHADER_VISIBILITY_ALL, D3D12_DESCRIPTOR_RANGE_FLAG_DESCRIPTORS_VOLATILE)
				.Create(device, "ReflectionPlaneSig");
			m_mirror = ComputePSO(m_sig.get(), shader_code::reflection_plane_mirror_cs).Create(device, "ReflectionPlaneMirrorPSO");
			m_project = ComputePSO(m_sig.get(), shader_code::reflection_plane_project_cs).Create(device, "ReflectionPlaneProjectPSO");
			m_write = ComputePSO(m_sig.get(), shader_code::reflection_plane_write_cs).Create(device, "ReflectionPlaneWritePSO");
			m_fill = ComputePSO(m_sig.get(), shader_code::reflection_plane_fill_cs).Create(device, "ReflectionPlaneFillPSO");

			// The tile pass reads the main view's depth and writes the tiles
			m_mask_tiles_sig = RootSig(ERootSigFlags::ComputeOnly)
				.U32(ECBufReg::b0, sizeof(MaskConstants) / sizeof(uint32_t))
				.SRV(ESRVReg::t0, 1, D3D12_SHADER_VISIBILITY_ALL, D3D12_DESCRIPTOR_RANGE_FLAG_DESCRIPTORS_VOLATILE)
				.UAV(EUAVReg::u0, 1, D3D12_SHADER_VISIBILITY_ALL, D3D12_DESCRIPTOR_RANGE_FLAG_DESCRIPTORS_VOLATILE)
				.Create(device, "ReflectionMaskTilesSig");
			m_mask_tiles = ComputePSO(m_mask_tiles_sig.get(), shader_code::reflection_mask_tiles_cs).Create(device, "ReflectionMaskTilesPSO");

			// The mask pass reads the tiles and writes the mirror view's depth unconditionally. It matches the mirror depth target's format and
			// sampling, and has no colour target.
			m_mask_sig = RootSig(ERootSigFlags::GraphicsOnly)
				.U32(ECBufReg::b0, sizeof(MaskConstants) / sizeof(uint32_t), D3D12_SHADER_VISIBILITY_PIXEL)
				.SRV(ESRVReg::t1, 1, D3D12_SHADER_VISIBILITY_PIXEL, D3D12_DESCRIPTOR_RANGE_FLAG_DESCRIPTORS_VOLATILE)
				.Create(device, "ReflectionMaskSig");
			auto desc = D3D12_GRAPHICS_PIPELINE_STATE_DESC{
				.pRootSignature = m_mask_sig.get(),
				.VS = shader_code::reflection_mask_vs,
				.PS = shader_code::reflection_mask_ps,
				.DS = shader_code::none,
				.HS = shader_code::none,
				.GS = shader_code::none,
				.StreamOutput = StreamOutputDesc{},
				.BlendState = BlendStateDesc{},
				.SampleMask = UINT_MAX,
				.RasterizerState = RasterStateDesc{},
				.DepthStencilState = DepthStateDesc{}.Func(D3D12_COMPARISON_FUNC_ALWAYS),
				.InputLayout = {},
				.IBStripCutValue = D3D12_INDEX_BUFFER_STRIP_CUT_VALUE_DISABLED,
				.PrimitiveTopologyType = D3D12_PRIMITIVE_TOPOLOGY_TYPE_TRIANGLE,
				.NumRenderTargets = 0U,
				.RTVFormats = {},
				.DSVFormat = ds_format,
				.SampleDesc = ms,
				.NodeMask = 0U,
				.CachedPSO = {},
				.Flags = D3D12_PIPELINE_STATE_FLAG_NONE,
			};
			Check(device->CreateGraphicsPipelineState(&desc, __uuidof(ID3D12PipelineState), (void**)m_mask.address_of()));
			DebugName(m_mask, "ReflectionMaskPSO");

			// The open test draws the mask's triangle at the nearest depth without writing depth. The mask writes the nearest depth to closed
			// pixels and open pixels keep the cleared far depth, so with reversed depth only open pixels pass a 'greater' test.
			desc.PS = shader_code::none;
			desc.DepthStencilState = DepthStateDesc{}.Func(D3D12_COMPARISON_FUNC_GREATER);
			desc.DepthStencilState.DepthWriteMask = D3D12_DEPTH_WRITE_MASK_ZERO;
			Check(device->CreateGraphicsPipelineState(&desc, __uuidof(ID3D12PipelineState), (void**)m_open_test.address_of()));
			DebugName(m_open_test, "ReflectionOpenTestPSO");

			// One occlusion query, resolved into a buffer that stays in the predication state between frames
			auto const qdesc = D3D12_QUERY_HEAP_DESC{ .Type = D3D12_QUERY_HEAP_TYPE_OCCLUSION, .Count = 1, .NodeMask = 0 };
			Check(device->CreateQueryHeap(&qdesc, __uuidof(ID3D12QueryHeap), (void**)m_open_query.address_of()));
			DebugName(m_open_query, "ReflectionOpenQuery");
			auto const heap = D3D12_HEAP_PROPERTIES{ .Type = D3D12_HEAP_TYPE_DEFAULT };
			auto const bdesc = D3D12_RESOURCE_DESC{
				.Dimension = D3D12_RESOURCE_DIMENSION_BUFFER,
				.Width = sizeof(uint64_t),
				.Height = 1,
				.DepthOrArraySize = 1,
				.MipLevels = 1,
				.SampleDesc = { .Count = 1 },
				.Layout = D3D12_TEXTURE_LAYOUT_ROW_MAJOR,
			};
			Check(device->CreateCommittedResource(&heap, D3D12_HEAP_FLAG_NONE, &bdesc, D3D12_RESOURCE_STATE_PREDICATION, nullptr, __uuidof(ID3D12Resource), (void**)m_open_predicate.address_of()));
			DefaultResState(m_open_predicate.get(), D3D12_RESOURCE_STATE_PREDICATION);
			DebugName(m_open_predicate, "ReflectionOpenPredicate");
			PR_GPU_MEMORY_TRACK(m_open_predicate.get(), "ReflectionOpenPredicate");
		}
	};

	// The clouds' sun shadow, baked each frame over a square of the shadow plane centred below the camera (see cloud_shadow_bake.hlsl).
	// The scene's shaders read the bake instead of finding the shadow from the cloud field for each vertex or pixel.
	struct RenderForward::CloudShadowBake
	{
		// Root parameters of the bake. The textures are the sky's weather map and cloud noise (t19, t20).
		enum class EParam { Constants, Textures, Shadow };

		// Matches 'CBufCloudShadowBake' in cloud_shadow_bake.hlsl
		struct Constants
		{
			shaders::CloudConstants clouds;
			v4 cam;
		};
		static_assert(sizeof(Constants) % sizeof(uint32_t) == 0 && sizeof(Constants) / sizeof(uint32_t) <= 62, "The constants must fit in the root signature with the two tables");

		D3DPtr<ID3D12RootSignature> m_sig;
		D3DPtr<ID3D12PipelineState> m_pso;

		// The baked map, created on first use, and its view and area for the shaders
		Texture2DPtr m_tex;
		shaders::fwd::CloudShadowMap m_map;

		explicit CloudShadowBake(ID3D12Device4* device)
			: m_sig()
			, m_pso()
			, m_tex()
			, m_map()
		{
			// The cloud field samples its textures with a wrapping linear sampler at s8 (see cloud_field.hlsli)
			m_sig = RootSig(ERootSigFlags::ComputeOnly)
				.U32(ECBufReg::b0, sizeof(Constants) / sizeof(uint32_t))
				.SRV(ESRVReg::t19, 2, D3D12_SHADER_VISIBILITY_ALL, D3D12_DESCRIPTOR_RANGE_FLAG_DESCRIPTORS_VOLATILE)
				.UAV(EUAVReg::u0, 1, D3D12_SHADER_VISIBILITY_ALL, D3D12_DESCRIPTOR_RANGE_FLAG_DESCRIPTORS_VOLATILE)
				.Samp(SamDescStatic(ESamReg::s8).addr(D3D12_TEXTURE_ADDRESS_MODE_WRAP).shader_vis(D3D12_SHADER_VISIBILITY_ALL))
				.Create(device, "CloudShadowBakeSig");
			m_pso = ComputePSO(m_sig.get(), shader_code::cloud_shadow_bake_cs).Create(device, "CloudShadowBakePSO");
		}
	};

	RenderForward::RenderForward(Scene& scene)
		: RenderStep(Id, scene, scene.wnd().m_gsync)
		, m_shader(scene.rdr())
		, m_cmd_list(scene.d3d(), nullptr, "RenderForward", EColours::Blue)
		, m_alp_list(scene.d3d(), nullptr, "RenderForwardAlpha", EColours::Blue)
		, m_default_tex(rdr().store().StockTexture(EStockTexture::White))
		, m_default_sam(rdr().store().StockSampler(EStockSampler::LinearClamp))
		, m_sky_histories()
		, m_reflection_plane(std::make_unique<ReflectionPlane>(scene.d3d(), scene.wnd().m_ds_props.Format, scene.wnd().MultiSampling()))
		, m_cloud_shadow_bake(std::make_unique<CloudShadowBake>(scene.d3d()))
		, m_instance_culler(scene.rdr())
	{
		// Create the default PSO description
		m_default_pipe_state = D3D12_GRAPHICS_PIPELINE_STATE_DESC {
			.pRootSignature = m_shader.m_signature.get(),
			.VS = m_shader.m_code.VS,
			.PS = m_shader.m_code.PS,
			.DS = m_shader.m_code.DS,
			.HS = m_shader.m_code.HS,
			.GS = m_shader.m_code.GS,
			.StreamOutput = StreamOutputDesc{},
			.BlendState = BlendStateDesc{},
			.SampleMask = UINT_MAX,
			.RasterizerState = RasterStateDesc{},
			.DepthStencilState = DepthStateDesc{}.Func(D3D12_COMPARISON_FUNC_GREATER), // Reversed depth: nearer surfaces have greater depth
			.InputLayout = Vert::LayoutDesc(),
			.IBStripCutValue = D3D12_INDEX_BUFFER_STRIP_CUT_VALUE_DISABLED,
			.PrimitiveTopologyType = D3D12_PRIMITIVE_TOPOLOGY_TYPE_TRIANGLE,
			.NumRenderTargets = 1U,
			.RTVFormats = {
				// Match the sRGB RTV cast applied in Window::CreateRenderTarget/CreateSwapChain.
				::pr::compute::ToSRGB(scene.wnd().m_rt_props.Format),
				DXGI_FORMAT_UNKNOWN,
				DXGI_FORMAT_UNKNOWN,
				DXGI_FORMAT_UNKNOWN,
				DXGI_FORMAT_UNKNOWN,
				DXGI_FORMAT_UNKNOWN,
				DXGI_FORMAT_UNKNOWN,
				DXGI_FORMAT_UNKNOWN,
			},
			.DSVFormat = scene.wnd().m_ds_props.Format,
			.SampleDesc = scene.wnd().MultiSampling(),
			.NodeMask = 0U,
			.CachedPSO = {
				.pCachedBlob = nullptr,
				.CachedBlobSizeInBytes = 0U,
			},
			.Flags = D3D12_PIPELINE_STATE_FLAG_NONE,
		};

		// Duplicate the PSO for the opaque pass variant that also writes RT reflection attributes.
		auto psdesc = *static_cast<D3D12_GRAPHICS_PIPELINE_STATE_DESC const*>(m_default_pipe_state);
		psdesc.PS = shader_code::forward_reflection_attrs_ps;
		psdesc.NumRenderTargets = 2U;
		psdesc.RTVFormats[1] = RayTracingReflectionAttributeFormat;
		m_reflection_pipe_state = psdesc;

		// Duplicate the PSO for the alpha pass with some modifications. The alpha passes test against the K-buffer's single-sampled nearest opaque depth
		// without writing it, so the hardware rejects hidden fragments before shading (see AlphaKBuffer::ResolveOpaqueDepth).
		psdesc = *static_cast<D3D12_GRAPHICS_PIPELINE_STATE_DESC const*>(m_default_pipe_state);
		psdesc.PS = shader_code::forward_alpha_collect_ps;
		psdesc.DepthStencilState = DepthStateDesc{}.Func(D3D12_COMPARISON_FUNC_GREATER);
		psdesc.DepthStencilState.DepthWriteMask = D3D12_DEPTH_WRITE_MASK_ZERO;
		psdesc.NumRenderTargets = 0U;
		psdesc.RTVFormats[0] = DXGI_FORMAT_UNKNOWN;
		psdesc.SampleDesc = MultiSamp(1, 0);
		m_alpha_pipe_state = psdesc;

		// Weighted transparency accumulates into five 1x targets after the K-buffer collection. Accumulation and additive light add, and reveal multiplies by (1 - alpha).
		// The alpha variant nuggets set their own blend for render target 0, so 'ApplyWeightedBlend' restores the additive blend after composition.
		psdesc.PS = shader_code::forward_alpha_weighted_ps;
		psdesc.NumRenderTargets = 5U;
		psdesc.RTVFormats[0] = AlphaKBuffer::WeightedAccumFormat;
		psdesc.RTVFormats[1] = AlphaKBuffer::WeightedAccumFormat;
		psdesc.RTVFormats[2] = AlphaKBuffer::WeightedRevealFormat;
		psdesc.RTVFormats[3] = AlphaKBuffer::WeightedAddFormat;
		psdesc.RTVFormats[4] = AlphaKBuffer::WeightedAddFormat;
		psdesc.BlendState = BlendStateDesc{}
			.enable(0).blend(0, D3D12_BLEND_OP_ADD, D3D12_BLEND_ONE, D3D12_BLEND_ONE).blend_alpha(0, D3D12_BLEND_OP_ADD, D3D12_BLEND_ONE, D3D12_BLEND_ONE)
			.enable(1).blend(1, D3D12_BLEND_OP_ADD, D3D12_BLEND_ONE, D3D12_BLEND_ONE).blend_alpha(1, D3D12_BLEND_OP_ADD, D3D12_BLEND_ONE, D3D12_BLEND_ONE)
			.enable(2).blend(2, D3D12_BLEND_OP_ADD, D3D12_BLEND_ZERO, D3D12_BLEND_INV_SRC_COLOR).blend_alpha(2, D3D12_BLEND_OP_ADD, D3D12_BLEND_ZERO, D3D12_BLEND_INV_SRC_ALPHA)
			.enable(3).blend(3, D3D12_BLEND_OP_ADD, D3D12_BLEND_ONE, D3D12_BLEND_ONE).blend_alpha(3, D3D12_BLEND_OP_ADD, D3D12_BLEND_ONE, D3D12_BLEND_ONE)
			.enable(4).blend(4, D3D12_BLEND_OP_ADD, D3D12_BLEND_ONE, D3D12_BLEND_ONE).blend_alpha(4, D3D12_BLEND_OP_ADD, D3D12_BLEND_ONE, D3D12_BLEND_ONE);
		psdesc.BlendState.IndependentBlendEnable = TRUE;
		m_alpha_weighted_pipe_state = psdesc;

		// Post-alpha overlays render to the resolved target after alpha resolve, so they use a 1x no-depth forward PSO.
		psdesc = *static_cast<D3D12_GRAPHICS_PIPELINE_STATE_DESC const*>(m_default_pipe_state);
		psdesc.DepthStencilState = DepthStateDesc{}.Enabled(false);
		psdesc.DSVFormat = DXGI_FORMAT_UNKNOWN;
		psdesc.SampleDesc = MultiSamp(1, 0);
		m_post_alpha_pipe_state = psdesc;
	}
	RenderForward::~RenderForward()
	{
		m_default_tex = nullptr;
		m_default_sam = nullptr;
	}

	// Add model nuggets to the draw list for this render step.
	void RenderForward::AddNuggets(BaseInstance const& inst, NuggetPtr nuggets, drawlist_t& drawlist)
	{
		auto inst_has_alpha = HasAlpha(inst);
		auto material_override = FindMaterial(inst);
		auto const* sort_key_override = inst.find<SKOverride>(EInstComp::SortkeyOverride);

		// Add a draw list element for each nugget in the instance's model
		for (auto& nugget : Enumerate(nuggets))
		{
			auto const& root_material = material_override != nullptr ? *material_override.get() : nugget.mat();
			auto const* root_pass = root_material.Pass(m_step_id);
			if (root_pass == nullptr)
				continue;

			auto has_alpha = inst_has_alpha || root_pass->RequiresAlpha(inst, root_material, nugget);
			for (auto& nug : nugget.Dependents())
			{
				auto const& material = material_override != nullptr ? *material_override.get() : nug.mat();
				auto const* pass = material.Pass(m_step_id);
				if (pass == nullptr)
					continue;

				// Skip the default (opaque) nugget when the instance requires alpha, and skip alpha
				// variants when it doesn't. Other variants (e.g. ShowNormalsNugget) always render.
				if (has_alpha && nug.m_variant == DefaultNugget) continue;
				if (!has_alpha && nug.m_variant == AlphaNugget) continue;

				// Ignore if flagged as not visible
				if (AllSet(nug.m_nflags, ENuggetFlag::Hidden))
					continue;

				// Create the combined sort key for this nugget
				auto sk = nug.m_sort_key;
				if (sort_key_override != nullptr)
					sk = sort_key_override->Combine(sk);

				// Let the material add pass-specific sort key information.
				sk = pass->AddSortKey(m_step_id, inst, material, nug, sk);

				// Alpha variants flagged for weighted transparency draw in their own group, unless an override already moved them out of the alpha group.
				if (nug.m_variant == AlphaNugget && AllSet(nug.m_nflags, ENuggetFlag::AlphaWeighted) && sk.Group() == ESortGroup::Alpha)
					sk.Group(ESortGroup::AlphaWeighted);

				// Reject unsupported materials before a window starts recording a frame, because a frame abandoned during recording cannot be retired.
				// Only overlay pixel families can make the pixel shader selection fail, so other draws skip the composition.
				if (materials::OverlayPixelFamily(material, m_step_id) != nullptr)
				{
					auto desc = sk.Group() == ESortGroup::AlphaWeighted ? m_alpha_weighted_pipe_state : m_default_pipe_state;
					ComposePipeline(desc, nug, inst, material, *pass, EPopulationDraw::None, false);
				}

				// Add an element to the draw list
				drawlist.push_back(DrawListElement{ .m_sort_key = sk, .m_nugget = &nug, .m_instance = &inst });
				m_sort_needed = true;
			}
		}
	}

	// Compose the pipeline state for one forward draw.
	void RenderForward::ComposePipeline(PipeStateDesc& desc, Nugget const& nugget, BaseInstance const& instance, Material const& material, MaterialPass const& pass, EPopulationDraw population, bool mirrored) const
	{
		// The material selects its shaders after the geometry and caller-owned overrides, so it can validate and replace the final stock state.
		ApplyGeometryPipeline(desc, nugget);
		ApplyPipeStateOverrides(desc, nugget, instance);
		pass.SelectPipeline(MaterialPipelineContext{ .m_step_id = m_step_id, .m_material = material, .m_nugget = nugget }, desc);

		// A mirror reverses the winding of every triangle on screen, so the faces that are culled swap
		if (mirrored)
		{
			switch (desc.Get<EPipeState::CullMode>())
			{
				case D3D12_CULL_MODE_BACK: desc.Apply(PSO<EPipeState::CullMode>(D3D12_CULL_MODE_FRONT)); break;
				case D3D12_CULL_MODE_FRONT: desc.Apply(PSO<EPipeState::CullMode>(D3D12_CULL_MODE_BACK)); break;
				case D3D12_CULL_MODE_NONE: break;
				default: throw std::runtime_error("Unknown cull mode");
			}
		}

		// Only population draws replace shaders
		switch (population)
		{
			case EPopulationDraw::None:
			{
				return;
			}
			case EPopulationDraw::Dithered:
			{
				break;
			}
			case EPopulationDraw::Steady:
			{
				// Steady entries never dither, so opaque materials can use the stock PBR shaders' never-discarding twins. The GPU can then reject hidden
				// pixels before shading them. Masked materials still need their alpha test, so they keep the discarding shaders. The twins replace only
				// the opaque sub-pass shaders; other sub-passes have no twin.
				if (nugget.m_variant != AlphaNugget && !MaterialMayDiscard(material))
				{
					auto ps = desc.Get<EPipeState::PS>().pShaderBytecode;
					if (ps == shader_code::forward_pbr_ps.pShaderBytecode)
						desc.Apply(PSO<EPipeState::PS>(shader_code::forward_opaque_pbr_ps));
					else if (ps == shader_code::forward_texn_pbr_ps.pShaderBytecode)
						desc.Apply(PSO<EPipeState::PS>(shader_code::forward_opaque_texn_pbr_ps));
				}
				break;
			}
			default:
			{
				throw std::runtime_error("Unknown population draw kind");
			}
		}
		// Population draws place vertices with the population vertex shaders. Procedural vertex shader overlays (accepted by population admission)
		// place population vertices themselves, so they are kept. Stock vertex shaders are swapped for their population variants. Skinned LOD models
		// use the variants that pose each instance from the payload.
		auto vs = desc.Get<EPipeState::VS>().pShaderBytecode;
		auto const* overlay = PopulationVertexOverlay(material, m_step_id);
		auto skinned = static_cast<bool>(nugget.m_model->m_skin);
		if (overlay != nullptr && vs == overlay->m_code.VS.pShaderBytecode)
			return;

		// Only stock vertex shaders have population variants
		if (vs == shader_code::forward_vs.pShaderBytecode)
			desc.Apply(PSO<EPipeState::VS>(skinned ? shader_code::forward_skinned_population_vs : shader_code::forward_population_vs));
		else if (vs == shader_code::forward_texn_pbr_vs.pShaderBytecode)
			desc.Apply(PSO<EPipeState::VS>(skinned ? shader_code::forward_texn_skinned_population_vs : shader_code::forward_texn_population_vs));
		else
			throw std::logic_error("Population draw has a vertex shader without a population variant");
	}

	// Perform the render step
	void RenderForward::Execute(Frame& frame)
	{
		// Reset the command list with a new allocator for this frame
		m_cmd_list.Reset(frame.m_cmd_alloc_pool.Get());
		m_alp_list.Reset(frame.m_cmd_alloc_pool.Get());

		// Add the command lists we're using to the frame.
		frame.m_main.push_back(m_cmd_list);
		frame.m_main.push_back(m_alp_list);

		// Sort the draw list if needed
		dl_boundaries boundaries;
		SortIfNeeded(&boundaries);

		// Upload the constants for every element once, in drawlist order. Each draw selects its entry by drawlist position.
		{
			auto drawlist = m_drawlist.lock();
			m_elements = shaders::Forward::UploadElements(m_upload_buffer, scn(), CameraTransforms(scn().m_cam), std::span{ *drawlist });
		}

		// Classify the populations before any draws, so the classification can overlap earlier work on the GPU. The classification includes the
		// reflection's mirror view, so the mirror camera is set up first.
		PrepareMirror();
		CullPopulations();
		CullInstances(boundaries);

		// Bind the descriptor heaps
		auto des_heaps = { wnd().m_heap_view.get(), wnd().m_heap_samp.get() };
		m_cmd_list.SetDescriptorHeaps({ des_heaps.begin(), des_heaps.size() });
		m_alp_list.SetDescriptorHeaps({ des_heaps.begin(), des_heaps.size() });
		PrepareSkyHistory(frame);
		PrepareCloudShadow();

		// Set the viewport and scissor rect.
		auto const& vp = scn().m_viewport;
		m_cmd_list.RSSetViewports({ &vp, 1 });
		m_alp_list.RSSetViewports({ &vp, 1 });
		m_cmd_list.RSSetScissorRects(vp.m_clip);
		m_alp_list.RSSetScissorRects(vp.m_clip);

		auto& kbuf = wnd().m_alpha_kbuffer;

		// Render the opaque nuggets first
		{
			BindFrameResources(m_cmd_list);

			// Opaque reflections read the visible surface from an extra render target. Transparent reflections use the sorted K-buffer layers.
			auto* ray_tracing = scn().FindRStep<RenderRayTracing>();
			auto* reflection_attrs = ray_tracing != nullptr ? ray_tracing->PrepareReflectionAttributes(frame) : nullptr;
			auto const& pipe_state = reflection_attrs != nullptr ? m_reflection_pipe_state : m_default_pipe_state;

			// Get the back buffer view handle and set the back buffer as the render target.
			auto bind_render_targets = [&]
			{
				// The reflection sidecar is an extra render target beside the main colour target.
				if (reflection_attrs != nullptr)
				{
					D3D12_CPU_DESCRIPTOR_HANDLE rtvs[] = { frame.bb_main().m_rtv, reflection_attrs->RTV() };
					m_cmd_list.OMSetRenderTargets({ rtvs, _countof(rtvs) }, FALSE, &frame.bb_main().m_dsv);
				}
				else
				{
					m_cmd_list.OMSetRenderTargets({ &frame.bb_main().m_rtv, 1 }, FALSE, &frame.bb_main().m_dsv);
				}
			};
			if (reflection_attrs != nullptr)
			{
				BarrierBatch bb(m_cmd_list);
				bb.Transition(reflection_attrs->Attributes(), D3D12_RESOURCE_STATE_RENDER_TARGET);
				bb.Commit();

				reflection_attrs->Clear(m_cmd_list);
			}
			bind_render_targets();

			// Draw the opaques and the populations, which are opaque. Without a K-buffer, sorted alpha draws follow on this list after the populations.
			auto drawlist = m_drawlist.lock();
			auto alpha_start = boundaries[ESortGroup::Alpha];
			auto pix_opaque = pix::EventScope<ID3D12GraphicsCommandList>(m_cmd_list.get(), 0xFF7EB8E5, "View3D::Opaque");
			DrawOpaques(frame, pipe_state, std::span{ *drawlist }.subspan(0, s_cast<size_t>(alpha_start)), m_populations, 0.0f);
			if (!kbuf)
				DrawNuggets(frame, m_cmd_list, pipe_state, std::span{ *drawlist }.subspan(s_cast<size_t>(alpha_start)), alpha_start, ESubPass::Opaque);

			DrawMirror(frame, *drawlist, boundaries);
		}

		// Render the alpha nuggets
		if (kbuf)
		{
			// Separate transparent collection from opaque work recorded on the other command list.
			auto pix_alpha = pix::EventScope<ID3D12GraphicsCommandList>(m_alp_list.get(), 0xFFBA84E5, "View3D::Alpha");
			ProjectReflectionPlane(frame);
			BindFrameResources(m_alp_list);

			// Reduce the opaque depth to the 1x depth buffer that the alpha passes test against. The alpha shaders also sample the multi-sampled depth.
			kbuf.ResolveOpaqueDepth(m_alp_list, frame.bb_main(), wnd().m_ds_props.Format);
			m_alp_list.OMSetRenderTargets({}, FALSE, &kbuf.m_opaque_depth_1x->m_dsv.m_cpu);

			BarrierBatch bb(m_alp_list);
			bb.Transition(frame.bb_main().m_depth_stencil.get(), D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE);
			bb.Transition(kbuf.m_alpha_colour->m_res.get(), D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
			bb.Transition(kbuf.m_alpha_depth->m_res.get(), D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
			if (kbuf.m_alpha_rt_attrs != nullptr)
				bb.Transition(kbuf.m_alpha_rt_attrs->m_res.get(), D3D12_RESOURCE_STATE_UNORDERED_ACCESS);

			bb.Commit();

			BindAlphaResources(frame, m_alp_list);

			// Draw the alphas
			auto drawlist = m_drawlist.lock();
			auto alpha_start = boundaries[ESortGroup::Alpha];
			auto weighted_start = boundaries[ESortGroup::AlphaWeighted];
			auto alpha_end = boundaries[ESortGroup::PostAlpha];

			// Use the alpha collect shader and disable depth writes for the alpha pass
			{
				auto pix_collect = pix::EventScope<ID3D12GraphicsCommandList>(m_alp_list.get(), 0xFFBA84E5, "View3D::AlphaCollect");
				DrawNuggets(frame, m_alp_list, m_alpha_pipe_state, std::span{ *drawlist }.subspan(s_cast<size_t>(alpha_start), s_cast<size_t>(weighted_start - alpha_start)), alpha_start, ESubPass::Alpha);
			}

			// Accumulate the weighted transparency after the collection, because each fragment is split by depth against the nearest collected layer.
			// The weighted targets were cleared at the start of the frame, so they are left untouched when there is nothing to draw.
			if (weighted_start != alpha_end)
			{
				auto pix_weighted = pix::EventScope<ID3D12GraphicsCommandList>(m_alp_list.get(), 0xFFBA84E5, "View3D::AlphaWeighted");

				BarrierBatch bb_weighted(m_alp_list);
				bb_weighted.UAV(kbuf.m_alpha_depth->m_res.get());
				bb_weighted.Transition(kbuf.m_weighted_behind->m_res.get(), D3D12_RESOURCE_STATE_RENDER_TARGET);
				bb_weighted.Transition(kbuf.m_weighted_front->m_res.get(), D3D12_RESOURCE_STATE_RENDER_TARGET);
				bb_weighted.Transition(kbuf.m_weighted_reveal->m_res.get(), D3D12_RESOURCE_STATE_RENDER_TARGET);
				bb_weighted.Transition(kbuf.m_weighted_add_behind->m_res.get(), D3D12_RESOURCE_STATE_RENDER_TARGET);
				bb_weighted.Transition(kbuf.m_weighted_add_front->m_res.get(), D3D12_RESOURCE_STATE_RENDER_TARGET);
				bb_weighted.Commit();

				D3D12_CPU_DESCRIPTOR_HANDLE rtvs[] = { kbuf.m_weighted_behind->m_rtv.m_cpu, kbuf.m_weighted_front->m_rtv.m_cpu, kbuf.m_weighted_reveal->m_rtv.m_cpu, kbuf.m_weighted_add_behind->m_rtv.m_cpu, kbuf.m_weighted_add_front->m_rtv.m_cpu };
				m_alp_list.OMSetRenderTargets({ rtvs, _countof(rtvs) }, FALSE, &kbuf.m_opaque_depth_1x->m_dsv.m_cpu);
				DrawNuggets(frame, m_alp_list, m_alpha_weighted_pipe_state, std::span{ *drawlist }.subspan(s_cast<size_t>(weighted_start), s_cast<size_t>(alpha_end - weighted_start)), weighted_start, ESubPass::AlphaWeighted);
			}

			// Only the alpha surfaces read the reflection. Later passes rebind the frame without it.
			m_shader.m_reflection_plane = nullptr;

			BarrierBatch bb_end(m_alp_list);
			bb_end.Transition(frame.bb_main().m_depth_stencil.get(), D3D12_RESOURCE_STATE_DEPTH_WRITE);
			bb_end.Commit();
		}

		// Render post-alpha overlays after the K-buffer resolve. These are typically NoZTest labels/HUD-style
		// objects, so they must not be included in the alpha collection pass or they disappear behind the resolve.
		if (kbuf)
		{
			auto drawlist = m_drawlist.lock();
			auto post_alpha_start = boundaries[ESortGroup::PostAlpha];
			if (post_alpha_start != s_cast<int>(drawlist->size()) && frame.bb_post().m_render_target != nullptr)
			{
				// Distinguish screen-space overlays that run after the transparent resolve.
				auto pix_overlay = pix::EventScope<ID3D12GraphicsCommandList>(frame.m_composite.get(), 0xFFFFB86C, "View3D::PostAlphaOverlay");
				auto post_alpha_heaps = { wnd().m_heap_view.get(), wnd().m_heap_samp.get() };
				frame.m_composite.SetDescriptorHeaps({ post_alpha_heaps.begin(), post_alpha_heaps.size() });

				BarrierBatch bb(frame.m_composite);
				bb.Transition(frame.bb_post().m_render_target.get(), D3D12_RESOURCE_STATE_RENDER_TARGET);
				bb.Commit();

				BindFrameResources(frame.m_composite);
				frame.m_composite.RSSetViewports({ &vp, 1 });
				frame.m_composite.RSSetScissorRects(vp.m_clip);
				frame.m_composite.OMSetRenderTargets({ &frame.bb_post().m_rtv, 1 }, FALSE, nullptr);
				DrawNuggets(frame, frame.m_composite, m_post_alpha_pipe_state, std::span{ *drawlist }.subspan(s_cast<size_t>(post_alpha_start)), post_alpha_start, ESubPass::Opaque);
			}
		}

		// Close the command list now that we've finished rendering this scene
		m_cmd_list.Close();
		m_alp_list.Close();
	}

	// Add the pipeline states of the draw list and the scene's populations, for each sub-pass that can draw them
	void RenderForward::CollectPipelines(std::vector<PipeStateDesc>& descs) const
	{
		// Choose the sub-pass defaults in the same way as 'Execute'. The opaque pass uses the reflection sidecar when ray traced reflections are on.
		auto const& opaque_state = scn().RayTracedReflections() ? m_reflection_pipe_state : m_default_pipe_state;
		auto const kbuf = static_cast<bool>(wnd().m_alpha_kbuffer);

		// The reflection's mirror view redraws the opaques with the default state and reversed culling. Whether it is drawn depends on the camera,
		// so its states are collected whenever a reflection plane can be projected. See 'ReflectionPlaneNeeded'.
		auto const mirror = kbuf && !All(scn().m_reflection_plane == v4::Zero());

		// Add the states of one nugget drawn from 'base' in 'sub_pass', with the fill mode variants that 'DrawNugget' applies
		auto add = [&](PipeStateDesc const& base, Nugget const& nugget, BaseInstance const& instance, EPopulationDraw population, bool mirrored, ESubPass sub_pass = ESubPass::Opaque)
		{
			// Draws without a pass for this step are skipped, as in 'DrawNuggets'
			auto material_override = FindMaterial(instance);
			auto const& material = material_override != nullptr ? *material_override.get() : nugget.mat();
			auto const* pass = material.Pass(m_step_id);
			if (pass == nullptr)
				return;

			auto desc = base;
			ComposePipeline(desc, nugget, instance, material, *pass, population, mirrored);
			ApplySubPassState(desc, sub_pass);

			// The point fill mode is a diagnostic view, so its pipelines are created when first drawn
			auto const fill_mode = nugget.FillMode() != EFillMode::Default ? nugget.FillMode() : scn().FillMode();
			switch (fill_mode)
			{
				case EFillMode::Default:
				case EFillMode::Solid:
				{
					descs.push_back(desc);
					break;
				}
				case EFillMode::Wireframe:
				{
					desc.Apply(PSO<EPipeState::FillMode>(D3D12_FILL_MODE_WIREFRAME));
					descs.push_back(desc);
					break;
				}
				case EFillMode::SolidWire:
				{
					descs.push_back(desc);
					desc.Apply(PSO<EPipeState::FillMode>(D3D12_FILL_MODE_WIREFRAME));
					desc.Apply(PSO<EPipeState::BlendState0>({FALSE}));
					descs.push_back(desc);
					break;
				}
				case EFillMode::Points:
				{
					break;
				}
				default:
				{
					throw std::runtime_error("Unknown fill mode");
				}
			}
		};

		// Add the states of an opaque draw, including its mirror variant
		auto add_opaque = [&](Nugget const& nugget, BaseInstance const& instance, EPopulationDraw population)
		{
			// The mirror view draws every opaque group, including the skybox
			add(opaque_state, nugget, instance, population, false);
			if (mirror)
				add(m_default_pipe_state, nugget, instance, population, true);
		};

		// Draw list elements use the sub-pass of their sort group. Without a K-buffer, every group draws with the opaque state.
		{
			auto drawlist = m_drawlist.lock();
			for (auto const& dle : *drawlist)
			{
				auto const group = dle.m_sort_key.Group();
				if (!kbuf || group < ESortGroup::Alpha)
					add_opaque(*dle.m_nugget, *dle.m_instance, EPopulationDraw::None);
				else if (group < ESortGroup::AlphaWeighted)
					add(m_alpha_pipe_state, *dle.m_nugget, *dle.m_instance, EPopulationDraw::None, false, ESubPass::Alpha);
				else if (group < ESortGroup::PostAlpha)
				{
					// The mirror uses the ordinary colour output, not the weighted accumulation targets.
					add(m_alpha_weighted_pipe_state, *dle.m_nugget, *dle.m_instance, EPopulationDraw::None, false, ESubPass::AlphaWeighted);
					if (mirror && AnySet(dle.m_nugget->m_nflags, ENuggetFlag::MirrorWeighted))
						add(m_default_pipe_state, *dle.m_nugget, *dle.m_instance, EPopulationDraw::None, true);
				}
				else
					add(m_post_alpha_pipe_state, *dle.m_nugget, *dle.m_instance, EPopulationDraw::None, false);
			}
		}

		// Population draws are drawn with the opaques, through each list's proxy instance. Classification can draw any list, so all are added.
		for (auto const& pop : scn().Populations())
		{
			for (auto const& proxy : pop->m_proxies)
			{
				// Proxies parallel the lists, and a list's kind selects its pixel shaders
				auto const& list = pop->m_lists[s_cast<size_t>(&proxy - pop->m_proxies.data())];
				auto const kind = list.m_dithered ? EPopulationDraw::Dithered : EPopulationDraw::Steady;
				PopulationNuggets(proxy, m_step_id, [&](Nugget const& nug, Material const&)
				{
					add_opaque(nug, proxy.m_base, kind);
				});
			}
		}
	}

	// Prepare the sky's low cloud history of the frame's view.
	void RenderForward::PrepareSkyHistory(Frame const& frame)
	{
		// Each view keeps its own history, because a history is only valid for the camera that wrote it
		if (frame.m_view >= isize(m_sky_histories))
			m_sky_histories.resize(frame.m_view + 1);
		if (m_sky_histories[frame.m_view] == nullptr)
			m_sky_histories[frame.m_view] = std::make_unique<SkyHistory>();

		m_sky_history = m_sky_histories[frame.m_view].get();

		// Blend frames only when a procedural sky is drawn, in a scene whose camera moves smoothly between frames.
		// Otherwise the shader's history constants are zero, which turns the blending off.
		auto& history = *m_sky_history;
		auto const* sky = scn().CloudSky();
		auto const bb_size = wnd().RenderTargetSize();
		if (sky == nullptr || !scn().m_sky_history || bb_size.x == 0 || bb_size.y == 0)
		{
			m_shader.m_sky_history = nullptr;
			history.m_valid = false;
			return;
		}

		// Size the history to one texel per 2x2 pixel quad of the render target. A new size, or a moved viewport, starts a new history.
		auto const& vp = scn().m_viewport;
		auto const viewport = v4(vp.TopLeftX, vp.TopLeftY, vp.Width, vp.Height);
		auto const size = (bb_size + iv2(1, 1)) / 2;
		if (Any(size != history.m_size))
		{
			ResourceFactory factory(rdr());
			auto desc = ResDesc::Tex2D(Image{ size.x, size.y, nullptr, DXGI_FORMAT_R16G16B16A16_FLOAT }, 1U, EUsage::UnorderedAccess)
				.def_state(D3D12_RESOURCE_STATE_ALL_SHADER_RESOURCE);
			history.m_tex[0] = factory.CreateTexture2D(TextureDesc(AutoId, desc).name("SkyHistory0"));
			history.m_tex[1] = factory.CreateTexture2D(TextureDesc(AutoId, desc).name("SkyHistory1"));
			history.m_size = size;
			history.m_valid = false;
		}
		if (Any(viewport != history.m_prev_viewport))
			history.m_valid = false;

		// Read the previous frame's history and write this frame's into the other texture. The written texture is cleared to a negative alpha,
		// which marks pixels the sky does not draw this frame, such as pixels behind scene geometry.
		std::swap(history.m_tex[0], history.m_tex[1]);
		auto& tex_out = *history.m_tex[0].get();
		{
			BarrierBatch bb(m_cmd_list);
			bb.Transition(tex_out.m_res.get(), D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
			bb.Commit();

			float const cleared[4] = { 0.0f, 0.0f, 0.0f, -1.0f };
			m_cmd_list.ClearUnorderedAccessViewFloat(wnd().m_heap_view.Add(tex_out.m_uav), tex_out.m_uav.m_cpu, tex_out.m_res.get(), cleared);

			// The sky's writes must follow the clear.
			bb.UAV(tex_out.m_res.get());
			bb.Commit();
		}

		// Set the constants that map this frame's cloud to where it was in the previous frame, then remember this frame for the next.
		// Each frame moves the march samples along their steps by the golden ratio, which spreads the samples of consecutive frames evenly.
		auto const& cam = scn().m_cam;
		auto const w2s = cam.CameraToScreen() * InvertOrthonormal(cam.CameraToWorld());
		auto const cloud_drift = sky->LowCloudDrift();
		history.m_constants = shaders::fwd::SkyHistory{
			.prev_w2s = history.m_prev_w2s,
			.viewport = viewport,
			.cloud_shift = v2(s_cast<float>(cloud_drift[0] - history.m_prev_cloud_drift[0]), s_cast<float>(cloud_drift[1] - history.m_prev_cloud_drift[1])),
			.frame_jitter = s_cast<float>(std::fmod(s_cast<double>(history.m_frame) * 0.6180339887, 1.0)),
			.valid = history.m_valid ? 1.0f : 0.0f,
			.enabled = 1,
		};
		m_shader.m_sky_history = &history.m_constants;
		history.m_prev_viewport = viewport;
		history.m_prev_w2s = w2s;
		history.m_prev_cloud_drift = cloud_drift;
		history.m_valid = true;
		++history.m_frame;
	}

	// Bake the clouds' sun shadow for this frame
	void RenderForward::PrepareCloudShadow()
	{
		// Bake only when the sky's clouds shade the sun, which needs the sun above the horizon (see CloudSunShadow).
		// Otherwise the shaders get no map and fall back to their own handling.
		m_shader.m_cloud_shadow_map = nullptr;
		auto const* sky = scn().CloudSky();
		if (sky == nullptr)
			return;

		auto cb = CloudShadowBake::Constants{};
		Descriptor textures[3];
		if (!sky->CloudShadows(cb.clouds, textures) || cb.clouds.shadow_strength <= 0 || cb.clouds.sun_direction.z <= 0.01f)
			return;

		auto& bake = *m_cloud_shadow_bake;
		auto pix_scope = pix::EventScope<ID3D12GraphicsCommandList>(m_cmd_list.get(), 0xFF9FB8D0, "View3D::CloudShadowBake");

		// Create the map on first use. It is read by every shader stage between bakes.
		if (bake.m_tex == nullptr)
		{
			ResourceFactory factory(rdr());
			auto desc = ResDesc::Tex2D(Image{ PR_SKY_CLOUD_SHADOW_MAP_SIZE, PR_SKY_CLOUD_SHADOW_MAP_SIZE, nullptr, DXGI_FORMAT_R16_FLOAT }, 1U, EUsage::UnorderedAccess)
				.def_state(D3D12_RESOURCE_STATE_ALL_SHADER_RESOURCE);
			bake.m_tex = factory.CreateTexture2D(TextureDesc(AutoId, desc).name("CloudShadowBake"));
		}

		// Centre the area on the shadow plane position below the camera (see CloudSunShadowPlane), snapped to whole texels so the texel centres do not
		// move with the camera. Shifting texel centres would make the filtered shadow shimmer as the camera moves.
		auto const& w2sky = cb.clouds.world_to_sky;
		auto const cam_sky = w2sky * v4(scn().m_cam.CameraToWorld().pos.xyz, 0.0f);
		auto const sun = cb.clouds.sun_direction;
		auto const plane_x = cam_sky.x - (sun.x / sun.z) * cam_sky.z;
		auto const plane_y = cam_sky.y - (sun.y / sun.z) * cam_sky.z;
		auto const texel = PR_SKY_CLOUD_SHADOW_TEXEL;
		auto const half_size = 0.5f * PR_SKY_CLOUD_SHADOW_MAP_SIZE * texel;
		auto const inv_size = 1.0f / (PR_SKY_CLOUD_SHADOW_MAP_SIZE * texel);
		auto const area = v4(std::floor(plane_x / texel) * texel - half_size, std::floor(plane_y / texel) * texel - half_size, inv_size, inv_size);
		cb.clouds.shadow_area = area;
		cb.cam = v4(cam_sky.x, cam_sky.y, 0.0f, 0.0f);

		// Bind the constants, the sky's weather map and cloud noise, and the map
		using EParam = CloudShadowBake::EParam;
		Descriptor field_textures[] = { textures[1], textures[2] };
		BarrierBatch bb(m_cmd_list);
		bb.Transition(bake.m_tex->m_res.get(), D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
		bb.Commit();
		m_cmd_list.SetComputeRootSignature(bake.m_sig.get());
		m_cmd_list.SetComputeRoot32BitConstants(EParam::Constants, sizeof(cb) / sizeof(uint32_t), &cb, 0);
		m_cmd_list.SetComputeRootDescriptorTable(EParam::Textures, wnd().m_heap_view.Add(std::span<Descriptor const>{ field_textures }));
		m_cmd_list.SetComputeRootDescriptorTable(EParam::Shadow, wnd().m_heap_view.Add(bake.m_tex->m_uav));

		// One thread per texel in 8x8 groups. The scene's draws read the map afterwards.
		m_cmd_list.SetPipelineState(bake.m_pso.get());
		m_cmd_list.Dispatch((PR_SKY_CLOUD_SHADOW_MAP_SIZE + 7) / 8, (PR_SKY_CLOUD_SHADOW_MAP_SIZE + 7) / 8, 1);
		bb.Transition(bake.m_tex->m_res.get(), D3D12_RESOURCE_STATE_ALL_SHADER_RESOURCE);
		bb.Commit();

		bake.m_map = shaders::fwd::CloudShadowMap{ .m_srv = bake.m_tex->m_srv, .m_area = area };
		m_shader.m_cloud_shadow_map = &bake.m_map;
	}

	// The mirror camera's colour and the reflection sampled by surfaces on the plane.
	std::pair<ID3D12Resource*, ID3D12Resource*> RenderForward::MirrorTargets() const
	{
		// Exclude the main-camera fallback and any texture retained from an earlier frame.
		auto const& rp = *m_reflection_plane;
		if (!rp.m_active)
			return {};

		// Both targets belong to the same mirror view.
		return {rp.m_mirror_colour->m_res.get(), rp.m_final->m_res.get()};
	}

	// True when this frame needs the reflection of the scene's reflection plane
	bool RenderForward::ReflectionPlaneNeeded() const
	{
		// The reflection needs the K-buffer's separate alpha command list, and is seen only from above the plane
		auto const& vp = scn().m_viewport;
		auto const plane = scn().m_reflection_plane;
		auto const bb_size = wnd().RenderTargetSize();
		auto const cam_pos = scn().m_cam.CameraToWorld().pos;
		if (!wnd().m_alpha_kbuffer || All(plane == v4::Zero()) || bb_size.x == 0 || bb_size.y == 0 || vp.Width < 1 || vp.Height < 1)
			return false;

		return Dot(plane.xyz, cam_pos.xyz) - plane.w > 0.0f;
	}

	// Set up this frame's reflection mirror camera, and size its targets
	void RenderForward::PrepareMirror()
	{
		// The mirror view is drawn only when the reflection is projected. A mirror image needs a perspective camera, whose eye can be mirrored.
		auto& rp = *m_reflection_plane;
		rp.m_active = false;
		auto const& cam = scn().m_cam;
		if (!ReflectionPlaneNeeded() || cam.Orthographic())
			return;

		// Reflect world positions through the plane: x -> x - 2 (n.x - d) n. The reflection is its own inverse. Drawing the world through
		// 'w2c * R' shows the main camera what it would see in the mirror, so the mirror camera's camera to world transform is 'R * c2w'.
		auto const plane = scn().m_reflection_plane;
		auto const n = plane.w0();
		auto const d = plane.w;
		auto const R = m4x4{
			v4::XAxis() - 2.0f * n.x * n,
			v4::YAxis() - 2.0f * n.y * n,
			v4::ZAxis() - 2.0f * n.z * n,
			v4::Origin() + 2.0f * d * n,
		};
		auto const c2w = cam.CameraToWorld();
		auto const c2s = cam.CameraToScreen();
		auto const c2w_m = R * c2w;
		auto const w2c_m = InvertOrthonormal(c2w) * R;

		// Keep the camera's reversed depth. Using the mirror as the near plane makes depth differences along a ray shrink with the eye's
		// height above the mirror. Clip against the plane separately so overlapping surfaces stay ordered even at grazing angles.
		rp.m_view.clip_plane = v4{n.x, n.y, n.z, -d};

		// Draw the mirror view at a fraction of the viewport's resolution, so that each mirror pixel covers a fixed block of the viewport's pixels.
		// A fractional size is covered by rounding up, and the view is scaled to place the viewport's area on that whole number of pixels.
		auto const& vp = scn().m_viewport;
		auto const scale = scn().m_reflection_resolution_scale;
		auto const cw = std::max(s_cast<int>(std::ceil(vp.Width * scale.x)), 1);
		auto const ch = std::max(s_cast<int>(std::ceil(vp.Height * scale.y)), 1);
		auto const sx = vp.Width * scale.x / cw;
		auto const sy = vp.Height * scale.y / ch;

		// The resolve reads sample zero. In the standard 4x pattern it is 3/8 of a pixel above centre. When combining rows, centre that
		// sample between the original rows' sample positions. A mirror pixel spans 2/ch in clip space, with positive Y upwards.
		auto const ms = wnd().MultiSampling();
		auto const offset = ms.Count == 4 && scale.y < scale.x ? 0.75f * (1.0f - scale.y / scale.x) / ch : 0.0f;
		auto const remap = m4x4{ v4{ sx, 0, 0, 0 }, v4{ 0, sy, 0, 0 }, v4{ 0, 0, 1, 0 }, v4{ sx - 1.0f, 1.0f - sy + offset, 0, 1 } };

		// The mirror projects world positions directly, independently of the main camera's per-element transforms.
		auto const c2s_m = remap * c2s;
		rp.m_view.cam.c2w = c2w_m;
		rp.m_view.cam.c2s = c2s_m;
		rp.m_view.cam.w2c = w2c_m;
		rp.m_view.cam.w2s = c2s_m * w2c_m;
		rp.m_mirror_w2s = rp.m_view.cam.w2s;
		rp.m_mirror_eye = c2w_m.pos;
		rp.m_mirror_size = iv2(cw, ch);

		// Size the textures. They match the main target's formats and sampling, so the scene's pipeline states can draw into them.
		// The optimised clear colour is fixed at creation, but the window background can change without a resize.
		auto const background = wnd().BkgdColour();
		auto const resize = rp.m_mirror_colour == nullptr || rp.m_mirror_clear != background ||
			s_cast<int>(rp.m_mirror_colour->m_res->GetDesc().Width) != cw ||
			s_cast<int>(rp.m_mirror_colour->m_res->GetDesc().Height) != ch ||
			rp.m_mirror_colour->m_res->GetDesc().SampleDesc.Count != ms.Count;
		if (resize)
		{
			// Colour is written and read through sRGB views, like the main target
			ResourceFactory factory(rdr());
			auto const rt_format = wnd().m_rt_props.Format;
			auto const rtv_format = ToSRGB(rt_format);
			auto const ds_format = wnd().m_ds_props.Format;
			auto col_desc = ResDesc::Tex2D(Image{ cw, ch, nullptr, rt_format }, 1U, EUsage::RenderTarget)
				.multisamp(ms)
				.clear(rtv_format, background)
				.def_state(D3D12_RESOURCE_STATE_RENDER_TARGET);
			auto dep_desc = ResDesc::Tex2D(Image{ cw, ch, nullptr, DepthResourceFormat(ds_format) }, 1U, EUsage::DepthStencil)
				.multisamp(ms)
				.clear(wnd().m_ds_props)
				.def_state(D3D12_RESOURCE_STATE_DEPTH_WRITE);
			rp.m_mirror_colour = factory.CreateTexture2D(TextureDesc(AutoId, col_desc).rtv_format(rtv_format).srv_format(rtv_format).name("ReflectionMirrorColour"));
			rp.m_mirror_clear = background;
			rp.m_mirror_depth = factory.CreateTexture2D(TextureDesc(AutoId, dep_desc).dsv_format(ds_format).srv_format(DepthSrvFormat(ds_format)).name("ReflectionMirrorDepth"));
		}

		// Size the mask tiles to cover the back buffer, so any viewport within it is covered
		auto const bb_size = wnd().RenderTargetSize();
		auto const tw = (bb_size.x + ReflectionPlane::MaskTileSize - 1) / ReflectionPlane::MaskTileSize;
		auto const th = (bb_size.y + ReflectionPlane::MaskTileSize - 1) / ReflectionPlane::MaskTileSize;
		if (rp.m_mask_tile_tex == nullptr ||
			s_cast<int>(rp.m_mask_tile_tex->m_res->GetDesc().Width) != tw ||
			s_cast<int>(rp.m_mask_tile_tex->m_res->GetDesc().Height) != th)
		{
			ResourceFactory factory(rdr());
			auto tile_desc = ResDesc::Tex2D(Image{ tw, th, nullptr, DXGI_FORMAT_R8_UINT }, 1U, EUsage::UnorderedAccess).def_state(D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE);
			rp.m_mask_tile_tex = factory.CreateTexture2D(TextureDesc(AutoId, tile_desc).name("ReflectionMaskTiles"));
		}
		rp.m_active = true;
	}

	// Draw the opaque scene, sky and opted-in effects through the mirror camera.
	void RenderForward::DrawMirror(Frame& frame, std::span<DrawListElement const> draws, dl_boundaries const& boundaries)
	{
		// Clear the mirror view. The sky does not write depth, so where it shows the depth stays 0, which the projection passes treat as sky.
		auto& rp = *m_reflection_plane;
		if (!rp.m_active)
			return;

		auto pix_mirror = pix::EventScope<ID3D12GraphicsCommandList>(m_cmd_list.get(), 0xFF5EC8D5, "View3D::ReflectionMirror");
		auto const rtv = rp.m_mirror_colour->m_rtv.m_cpu;
		auto const dsv = rp.m_mirror_depth->m_dsv.m_cpu;
		auto const viewport = D3D12_VIEWPORT{ .TopLeftX = 0.0f, .TopLeftY = 0.0f, .Width = s_cast<float>(rp.m_mirror_size.x), .Height = s_cast<float>(rp.m_mirror_size.y), .MinDepth = 0.0f, .MaxDepth = 1.0f };
		auto const scissor = D3D12_RECT{ 0, 0, rp.m_mirror_size.x, rp.m_mirror_size.y };
		m_cmd_list.ClearRenderTargetView(rtv, frame.bb_main().rt_clear());
		m_cmd_list.ClearDepthStencilView(dsv, D3D12_CLEAR_FLAG_DEPTH, frame.bb_main().ds_depth(), 0);
		m_cmd_list.get()->RSSetViewports(1, &viewport);
		m_cmd_list.get()->RSSetScissorRects(1, &scissor);

		// Close the mirror view's pixels that no surface on the plane shows, so that the depth test rejects the scene's fragments there. Only the
		// pixels where water is seen need the reflection, but the scene is drawn from below the plane with nothing hiding it, so drawing all pixels
		// costs far more than the main view. The main view's opaques are complete, so its depth tells which pixels show the plane.
		{
			// The tile pass reads the main depth while the mask writes the mirror depth
			auto pix_mask = pix::EventScope<ID3D12GraphicsCommandList>(m_cmd_list.get(), 0xFF5EC8D5, "View3D::ReflectionMask");
			auto& bb_main = frame.bb_main();
			auto const& cam = scn().m_cam;
			auto const& vp = scn().m_viewport;
			auto* tiles = rp.m_mask_tile_tex->m_res.get();
			BarrierBatch bb(m_cmd_list);
			bb.Transition(bb_main.m_depth_stencil.get(), D3D12_RESOURCE_STATE_DEPTH_READ | D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
			bb.Transition(tiles, D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
			bb.Commit();

			// Mirror pixels map onto blocks of the viewport's pixels from its top-left corner, as the mirror source does in 'ProjectReflectionPlane'
			auto const lo = iv2(s_cast<int>(vp.TopLeftX), s_cast<int>(vp.TopLeftY));
			auto const hi = iv2(s_cast<int>(std::ceil(vp.TopLeftX + vp.Width)) - 1, s_cast<int>(std::ceil(vp.TopLeftY + vp.Height)) - 1);
			auto const scale = scn().m_reflection_resolution_scale;
			auto const cb = ReflectionPlane::MaskConstants{
				.s2w = cam.CameraToWorld() * Invert(cam.CameraToScreen()),
				.plane = scn().m_reflection_plane,
				.cam = v4(cam.CameraToWorld().pos.xyz, ReflectionPlane::MaskMarginFraction * vp.Height),
				.ndc_map = v4(2.0f / vp.Width, -1.0f, -2.0f / vp.Height, 1.0f),
				.load = v4(vp.TopLeftX, vp.TopLeftY, 1.0f / scale.x, 1.0f / scale.y),
				.bounds = v4(s_cast<float>(lo.x), s_cast<float>(lo.y), s_cast<float>(hi.x), s_cast<float>(hi.y)),
			};
			// Mark the tiles of the viewport that show the plane, testing each main view pixel once
			using EMaskTilesParam = ReflectionPlane::EMaskTilesParam;
			m_cmd_list.SetPipelineState(rp.m_mask_tiles.get());
			m_cmd_list.SetComputeRootSignature(rp.m_mask_tiles_sig.get());
			m_cmd_list.SetComputeRoot32BitConstants(EMaskTilesParam::Constants, cb);
			m_cmd_list.SetComputeRootDescriptorTable(EMaskTilesParam::Depth, wnd().m_heap_view.Add(bb_main.m_depth_srv));
			m_cmd_list.SetComputeRootDescriptorTable(EMaskTilesParam::Tiles, wnd().m_heap_view.Add(rp.m_mask_tile_tex->m_uav));
			m_cmd_list.Dispatch((hi.x - lo.x + ReflectionPlane::MaskTileSize) / ReflectionPlane::MaskTileSize, (hi.y - lo.y + ReflectionPlane::MaskTileSize) / ReflectionPlane::MaskTileSize, 1);
			bb.Transition(tiles, D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE);
			bb.Commit();

			// Close the mirror pixels with no tile showing the plane near them
			using EMaskParam = ReflectionPlane::EMaskParam;
			m_cmd_list.OMSetRenderTargets({}, FALSE, &dsv);
			m_cmd_list.SetPipelineState(rp.m_mask.get());
			m_cmd_list.SetGraphicsRootSignature(rp.m_mask_sig.get());
			m_cmd_list.SetGraphicsRoot32BitConstants(EMaskParam::Constants, cb);
			m_cmd_list.SetGraphicsRootDescriptorTable(EMaskParam::Tiles, wnd().m_heap_view.Add(rp.m_mask_tile_tex->m_srv));
			m_cmd_list.IASetPrimitiveTopology(ETopo::TriList);
			m_cmd_list.DrawInstanced(3, 1, 0, 0);

			// Count whether any mirror sample was left open. The test draw has no pixel shader, so it costs only a depth test per sample.
			m_cmd_list.SetPipelineState(rp.m_open_test.get());
			m_cmd_list.get()->BeginQuery(rp.m_open_query.get(), D3D12_QUERY_TYPE_BINARY_OCCLUSION, 0);
			m_cmd_list.DrawInstanced(3, 1, 0, 0);
			m_cmd_list.get()->EndQuery(rp.m_open_query.get(), D3D12_QUERY_TYPE_BINARY_OCCLUSION, 0);

			bb.Transition(bb_main.m_depth_stencil.get(), D3D12_RESOURCE_STATE_DEPTH_WRITE);
			bb.Transition(rp.m_open_predicate.get(), D3D12_RESOURCE_STATE_COPY_DEST);
			bb.Commit();
			m_cmd_list.get()->ResolveQueryData(rp.m_open_query.get(), D3D12_QUERY_TYPE_BINARY_OCCLUSION, 0, 1, rp.m_open_predicate.get(), 0);
			bb.Transition(rp.m_open_predicate.get(), D3D12_RESOURCE_STATE_PREDICATION);
			bb.Commit();
		}
		m_cmd_list.OMSetRenderTargets({ &rtv, 1 }, FALSE, &dsv);

		// Draw everything through the mirror camera. The sky's cloud history belongs to the main view's pixels, so the mirror's sky neither reads
		// nor writes it. Unreflected and small populations add little to a reflection, so they are left out. The draws are predicated on the open
		// test, so when no mirror pixel is open, e.g. when the plane is out of view or hidden, the GPU skips the whole scene instead of depth-rejecting it.
		auto sky_history = m_shader.m_sky_history;
		m_shader.m_sky_history = nullptr;
		m_shader.m_view = &rp.m_view;
		m_mirrored = true;
		BindFrameResources(m_cmd_list);
		m_cmd_list.get()->SetPredication(rp.m_open_predicate.get(), 0, D3D12_PREDICATION_OP_EQUAL_ZERO);
		DrawOpaques(frame, m_default_pipe_state, draws.first(s_cast<size_t>(boundaries[ESortGroup::Alpha])), m_mirror_populations, scn().m_reflection_min_population_radius);

		// Blend opted-in effects against the mirror depth before projection. Water itself must never sample its own reflection.
		for (auto i = boundaries[ESortGroup::AlphaWeighted]; i != boundaries[ESortGroup::PostAlpha]; ++i)
		{
			// Use the same single-target shader as a view without transparency buffers.
			if (AnySet(draws[i].m_nugget->m_nflags, ENuggetFlag::MirrorWeighted))
				DrawNuggets(frame, m_cmd_list, m_default_pipe_state, draws.subspan(i, 1), i, ESubPass::Opaque);
		}
		m_cmd_list.get()->SetPredication(nullptr, 0, D3D12_PREDICATION_OP_EQUAL_ZERO);

		// Restore the main view for any later draws
		auto const& vp = scn().m_viewport;
		m_shader.m_sky_history = sky_history;
		m_shader.m_view = nullptr;
		m_mirrored = false;
		BindFrameResources(m_cmd_list);
		m_cmd_list.RSSetViewports({ &vp, 1 });
		m_cmd_list.RSSetScissorRects(vp.m_clip);
	}

	// Project the opaque scene into the reflection of the scene's reflection plane.
	void RenderForward::ProjectReflectionPlane(Frame& frame)
	{
		// The reflection must be projected after the opaques are complete and before the alpha draws read it
		auto& rp = *m_reflection_plane;
		auto const& cam = scn().m_cam;
		auto const& vp = scn().m_viewport;
		auto const plane = scn().m_reflection_plane;
		auto const bb_size = wnd().RenderTargetSize();
		auto const cam_pos = cam.CameraToWorld().pos;
		m_shader.m_reflection_plane = nullptr;
		if (!ReflectionPlaneNeeded())
			return;

		// Size the textures to the back buffer
		if (Any(bb_size != rp.m_size))
		{
			ResourceFactory factory(rdr());
			auto key_desc = ResDesc::Tex2D(Image{ bb_size.x, bb_size.y, nullptr, DXGI_FORMAT_R32_UINT }, 1U, EUsage::UnorderedAccess).def_state(D3D12_RESOURCE_STATE_ALL_SHADER_RESOURCE);
			auto col_desc = ResDesc::Tex2D(Image{ bb_size.x, bb_size.y, nullptr, DXGI_FORMAT_R16G16B16A16_FLOAT }, 1U, EUsage::UnorderedAccess).def_state(D3D12_RESOURCE_STATE_ALL_SHADER_RESOURCE);
			rp.m_key = factory.CreateTexture2D(TextureDesc(AutoId, key_desc).name("ReflectionPlaneKey"));
			rp.m_raw = factory.CreateTexture2D(TextureDesc(AutoId, col_desc).name("ReflectionPlaneRaw"));
			rp.m_final = factory.CreateTexture2D(TextureDesc(AutoId, col_desc).name("ReflectionPlane"));
			rp.m_size = bb_size;
		}

		auto pix_scope = pix::EventScope<ID3D12GraphicsCommandList>(m_alp_list.get(), 0xFF5EC8D5, "View3D::ReflectionPlane");
		auto& bb_main = frame.bb_main();
		auto* colour = bb_main.m_render_target.get();
		auto* depth = bb_main.m_depth_stencil.get();

		// The source's colour and depth become inputs, and every target texel starts with no candidate. The main depth is left readable in either case.
		BarrierBatch bb(m_alp_list);
		bb.Transition(depth, D3D12_RESOURCE_STATE_ALL_SHADER_RESOURCE);
		if (rp.m_active)
		{
			bb.Transition(rp.m_mirror_colour->m_res.get(), D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
			bb.Transition(rp.m_mirror_depth->m_res.get(), D3D12_RESOURCE_STATE_ALL_SHADER_RESOURCE);
		}
		else
		{
			bb.Transition(colour, D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
		}
		bb.Transition(rp.m_key->m_res.get(), D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
		bb.Transition(rp.m_raw->m_res.get(), D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
		bb.Transition(rp.m_final->m_res.get(), D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
		bb.Commit();

		// The mirror view's open test tells whether any pixel shows the plane (see 'DrawMirror'). When none does, the GPU skips the passes and
		// clears the final reflection instead, which is what the passes produce when every mirror pixel is masked.
		if (rp.m_active)
			m_alp_list.get()->SetPredication(rp.m_open_predicate.get(), 0, D3D12_PREDICATION_OP_EQUAL_ZERO);

		// Describe the source. The mirror view holds the true reflection, so it is the only source when it was drawn. Without it, e.g. for an
		// orthographic camera, the main view is projected instead, which can reflect only what the camera itself sees. The main view is read pixel
		// for pixel; the mirror view's pixels map onto blocks of the viewport's pixels from its top-left corner.
		struct Source
		{
			v4 src0, src1, src2;
			m4x4 source_inverse;
			D3D12_GPU_DESCRIPTOR_HANDLE colour, depth;
		};
		auto src = Source{};
		if (rp.m_active)
		{
			// Invert the projection alone. Its viewport remap already accounts for the rounded mirror size.
			src = Source{
				.src0 = v4(2.0f / rp.m_mirror_size.x, 0.0f, -1.0f, s_cast<float>(rp.m_mirror_size.x)),
				.src1 = v4(0.0f, -2.0f / rp.m_mirror_size.y, 1.0f, s_cast<float>(rp.m_mirror_size.y)),
				.src2 = v4(0.0f, 0.0f, scn().m_reflection_resolution_scale.x, scn().m_reflection_resolution_scale.y),
				.source_inverse = Invert(rp.m_view.cam.c2s),
				.colour = wnd().m_heap_view.Add(rp.m_mirror_colour->m_srv),
				.depth = wnd().m_heap_view.Add(rp.m_mirror_depth->m_srv),
			};
		}
		else
		{
			// The main colour is read through an sRGB view, which converts it to linear colour. Creating a view does not modify the frame's back
			// buffer, so it is safe to drop the const.
			auto colour_srv = D3D12_SHADER_RESOURCE_VIEW_DESC{
				.Format = ToSRGB(wnd().m_rt_props.Format),
				.ViewDimension = D3D12_SRV_DIMENSION_TEXTURE2DMS,
				.Shader4ComponentMapping = D3D12_DEFAULT_SHADER_4_COMPONENT_MAPPING,
			};
			src = Source{
				.src0 = v4(2.0f / vp.Width, 0.0f, -1.0f, vp.Width),
				.src1 = v4(0.0f, -2.0f / vp.Height, 1.0f, vp.Height),
				.src2 = v4(vp.TopLeftX, vp.TopLeftY, 0.0f, 0.0f),
				.source_inverse = cam.CameraToWorld() * Invert(cam.CameraToScreen()),
				.colour = wnd().m_heap_view.Add(const_cast<ID3D12Resource*>(colour), colour_srv),
				.depth = wnd().m_heap_view.Add(bb_main.m_depth_srv),
			};
		}

		// Bind the passes' constants, source, and outputs
		auto const w2s = cam.CameraToScreen() * InvertOrthonormal(cam.CameraToWorld());
		auto const viewport = v4(vp.TopLeftX, vp.TopLeftY, vp.Width, vp.Height);
		auto cb = ReflectionPlane::Constants{
			.source_inverse = src.source_inverse,
			.w2s = w2s,
			.plane = rp.m_active ? Transpose(rp.m_view.cam.c2w) * plane.w0() : plane,
			.viewport = viewport,
			.cam = cam_pos,
			.src0 = src.src0,
			.src1 = src.src1,
			.src2 = src.src2,
		};
		using EParam = ReflectionPlane::EParam;
		m_alp_list.SetComputeRootSignature(rp.m_sig.get());
		m_alp_list.SetComputeRoot32BitConstants(EParam::Constants, sizeof(cb) / sizeof(uint32_t), &cb, 0);
		m_alp_list.SetComputeRootDescriptorTable(EParam::Colour, src.colour);
		m_alp_list.SetComputeRootDescriptorTable(EParam::Depth, src.depth);
		m_alp_list.SetComputeRootDescriptorTable(EParam::Key, wnd().m_heap_view.Add(rp.m_key->m_uav));
		m_alp_list.SetComputeRootDescriptorTable(EParam::Raw, wnd().m_heap_view.Add(rp.m_raw->m_uav));
		m_alp_list.SetComputeRootDescriptorTable(EParam::Final, wnd().m_heap_view.Add(rp.m_final->m_uav));

		// Only the main view needs to resolve collisions between projected pixels and fill the gaps they leave.
		if (!rp.m_active)
		{
			// Start with no candidate for any target pixel.
			UINT const cleared[4] = { 0, 0, 0, 0 };
			m_alp_list.ClearUnorderedAccessViewUint(wnd().m_heap_view.Add(rp.m_key->m_uav), rp.m_key->m_uav.m_cpu, rp.m_key->m_res.get(), cleared);
			bb.UAV(rp.m_key->m_res.get());
			bb.Commit();

			// Run each pass over the source, one thread per source pixel in 8x8 groups. Each pass reads what the previous one wrote.
			for (auto* pso : { rp.m_project.get(), rp.m_write.get() })
			{
				// Dispatch the pass, then make its writes visible to the next pass
				m_alp_list.SetPipelineState(pso);
				m_alp_list.Dispatch((s_cast<int>(src.src0.w) + 7) / 8, (s_cast<int>(src.src1.w) + 7) / 8, 1);
				bb.UAV(rp.m_key->m_res.get());
				bb.UAV(rp.m_raw->m_res.get());
				bb.Commit();
			}
		}

		// Every viewport pixel has a corresponding mirror sample. Only the projected main view needs a neighbourhood search.
		m_alp_list.SetPipelineState(rp.m_active ? rp.m_mirror.get() : rp.m_fill.get());
		m_alp_list.Dispatch((s_cast<int>(vp.Width) + 7) / 8, (s_cast<int>(vp.Height) + 7) / 8, 1);
		bb.UAV(rp.m_final->m_res.get());
		bb.Commit();

		// Clear the final reflection when the passes were skipped
		if (rp.m_active)
		{
			// Reverse the predicate so only the clear runs when nothing is open
			float const no_reflection[4] = { 0, 0, 0, 0 };
			m_alp_list.get()->SetPredication(rp.m_open_predicate.get(), 0, D3D12_PREDICATION_OP_NOT_EQUAL_ZERO);
			m_alp_list.ClearUnorderedAccessViewFloat(wnd().m_heap_view.Add(rp.m_final->m_uav), rp.m_final->m_uav.m_cpu, rp.m_final->m_res.get(), no_reflection);
			m_alp_list.get()->SetPredication(nullptr, 0, D3D12_PREDICATION_OP_EQUAL_ZERO);
			bb.UAV(rp.m_final->m_res.get());
			bb.Commit();
		}

		// The alpha draws read the final reflection, and the colour targets return to their normal states
		bb.Transition(rp.m_final->m_res.get(), D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE);
		bb.Transition(colour, D3D12_RESOURCE_STATE_RENDER_TARGET);
		if (rp.m_active)
		{
			bb.Transition(rp.m_mirror_colour->m_res.get(), D3D12_RESOURCE_STATE_RENDER_TARGET);
			bb.Transition(rp.m_mirror_depth->m_res.get(), D3D12_RESOURCE_STATE_DEPTH_WRITE);
		}
		bb.Commit();

		rp.m_constants = shaders::fwd::ReflectionPlane{
			.plane = plane,
			.viewport = viewport,
			.enabled = 1,
		};
		m_shader.m_reflection_plane = &rp.m_constants;
	}

	// Set up shader resources that are common to all nuggets in this render step.
	void RenderForward::BindFrameResources(GfxCmdList& cmd_list)
	{
		// Set the signature for the shader used for this nugget
		cmd_list.SetGraphicsRootSignature(m_shader.m_signature.get());

		// Set shader constants for the frame
		m_shader.SetupFrame(cmd_list.get(), m_upload_buffer, scn());
		shaders::Forward::SetupElements(cmd_list.get(), m_elements);

		// Add the shadow atlas. It is only read for lights with shadow views, so it is not needed when there are none.
		if (auto* smap_step = scn().FindRStep<RenderSmap>(); smap_step != nullptr && !smap_step->Views().empty())
		{
			auto gpu = wnd().m_heap_view.Add(smap_step->Atlas()->m_srv);
			cmd_list.SetGraphicsRootDescriptorTable(shaders::fwd::ERootParam::ShadowAtlas, gpu);
		}

		// Add the global environment map. Without a previous map or distances, the current map fills those slots so the tables are always valid.
		// The shader reads distances only when the map has them (see 'SetEnvMapConstants').
		if (auto* envmap = scn().m_global_envmap.get())
		{
			auto gpu = wnd().m_heap_view.Add(envmap->m_srv);
			cmd_list.SetGraphicsRootDescriptorTable(shaders::fwd::ERootParam::EnvMap, gpu);

			auto* envmap_prev = scn().m_global_envmap_prev.get();
			auto gpu_prev = envmap_prev != nullptr ? wnd().m_heap_view.Add(envmap_prev->m_srv) : gpu;
			cmd_list.SetGraphicsRootDescriptorTable(shaders::fwd::ERootParam::EnvMapPrev, gpu_prev);

			auto* envmap_distance = envmap->m_distance.get();
			auto gpu_distance = envmap_distance != nullptr ? wnd().m_heap_view.Add(envmap_distance->m_srv) : gpu;
			cmd_list.SetGraphicsRootDescriptorTable(shaders::fwd::ERootParam::EnvMapDistance, gpu_distance);
		}

		// Add the sky's low cloud history. It is only read and written while the history constants are set (see PrepareSkyHistory).
		if (m_shader.m_sky_history != nullptr)
		{
			auto& history = *m_sky_history;
			cmd_list.SetGraphicsRootDescriptorTable(shaders::fwd::ERootParam::SkyHistory, wnd().m_heap_view.Add(history.m_tex[1]->m_srv));
			cmd_list.SetGraphicsRootDescriptorTable(shaders::fwd::ERootParam::SkyHistoryOut, wnd().m_heap_view.Add(history.m_tex[0]->m_uav));
		}

		// Add the projected reflection of the scene's reflection plane. It is only read while the reflection constants are set (see ProjectReflectionPlane).
		if (m_shader.m_reflection_plane != nullptr)
			cmd_list.SetGraphicsRootDescriptorTable(shaders::fwd::ERootParam::ReflectionPlane, wnd().m_heap_view.Add(m_reflection_plane->m_final->m_srv));
	}

	// Set up shader resources used by the alpha collection pass.
	void RenderForward::BindAlphaResources(Frame& frame, GfxCmdList& cmd_list)
	{
		auto& kbuf = wnd().m_alpha_kbuffer;
		assert(kbuf);

		auto alpha_colour = wnd().m_heap_view.Add(kbuf.m_alpha_colour->m_uav);
		auto alpha_depth = wnd().m_heap_view.Add(kbuf.m_alpha_depth->m_uav);
		auto alpha_rt_attrs = kbuf.m_alpha_rt_attrs != nullptr
			? wnd().m_heap_view.Add(kbuf.m_alpha_rt_attrs->m_uav)
			: wnd().m_heap_view.Add(nullptr, D3D12_UNORDERED_ACCESS_VIEW_DESC{.Format = DXGI_FORMAT_R32G32B32A32_UINT, .ViewDimension = D3D12_UAV_DIMENSION_TEXTURE2D});
		auto opaque_depth = wnd().m_heap_view.Add(frame.bb_main().m_depth_srv);
		cmd_list.SetGraphicsRootDescriptorTable(shaders::fwd::ERootParam::OpaqueDepth, opaque_depth);
		cmd_list.SetGraphicsRootDescriptorTable(shaders::fwd::ERootParam::AlphaColour, alpha_colour);
		cmd_list.SetGraphicsRootDescriptorTable(shaders::fwd::ERootParam::AlphaDepth, alpha_depth);
		cmd_list.SetGraphicsRootDescriptorTable(shaders::fwd::ERootParam::AlphaRtAttrs, alpha_rt_attrs);
	}

	// Classify the scene's populations for the camera and the mirror camera, and build the population draws.
	void RenderForward::CullPopulations()
	{
		// Record the classifications on the opaque command list, which also records the draws that consume them. Each view has its own key,
		// so that the populations keep separate results for each.
		auto pix_cull = pix::EventScope<ID3D12GraphicsCommandList>(m_cmd_list.get(), 0xFF5AC8A0, "View3D::PopulationCull");
		auto const camera_view = PopulationCameraView(reinterpret_cast<uint64_t>(this), scn().m_cam, scn().m_viewport.Height);
		CullPopulations(m_populations, camera_view, false);

		// The mirror view measures draw distances from the mirrored eye, which is as far from each object as the eye's view of its reflection
		auto const& rp = *m_reflection_plane;
		if (rp.m_active)
		{
			// The mirror keeps the camera's projection type. Use its remapped matrix for culling, but not for projected size:
			// rounding the texture height up can shrink the Y scale even when columns retain full detail.
			auto const scale = scn().m_reflection_resolution_scale;
			auto view = camera_view;
			++view.m_key;
			view.m_w2s = rp.m_mirror_w2s;
			view.m_eye = rp.m_mirror_eye;
			view.m_range_origin = rp.m_mirror_eye;
			view.m_size_scale *= std::max(scale.x, scale.y);

			// The reflection may use coarser LODs than its projected sizes choose, because waves distort the detail
			view.m_min_lod = scn().m_reflection_min_population_lod;
			CullPopulations(m_mirror_populations, view, true);
		}
		else
			m_mirror_populations = PopulationSet{};
	}

	// Cull the instances of the drawlist's nuggets that have GPU-written draw arguments
	void RenderForward::CullInstances(dl_boundaries const& boundaries)
	{
		// Release the view buffers of elements that are no longer drawn, then record the culls on the opaque command list ahead of all draws.
		m_instance_culler.BeginFrame();
		auto drawlist = m_drawlist.lock();
		auto pix_cull = pix::EventScope<ID3D12GraphicsCommandList>(m_cmd_list.get(), 0xFF5AC8A0, "View3D::InstanceCull");

		// The camera draws every element. The mirror also needs a separate visible list for each draw it submits.
		auto const& rp = *m_reflection_plane;
		auto const cam_w2s = CameraTransforms(scn().m_cam).m_w2s;
		for (int i = 0, iend = isize(*drawlist); i != iend; ++i)
		{
			// Only nuggets with GPU-written draw arguments are culled on the GPU
			auto const& dle = (*drawlist)[i];
			if (dle.m_nugget->m_draw_args.m_buffer == nullptr)
				continue;

			// Match DrawMirror's opaque range and its opt-in weighted range, excluding sorted alpha and overlays.
			m_instance_culler.Cull(m_cmd_list, m_upload_buffer, *dle.m_instance, *dle.m_nugget, 0, cam_w2s);
			if (rp.m_active && (i < boundaries[ESortGroup::Alpha] ||
				(i >= boundaries[ESortGroup::AlphaWeighted] && i < boundaries[ESortGroup::PostAlpha] && AnySet(dle.m_nugget->m_nflags, ENuggetFlag::MirrorWeighted))))
				m_instance_culler.Cull(m_cmd_list, m_upload_buffer, *dle.m_instance, *dle.m_nugget, 1, rp.m_mirror_w2s);
		}
	}

	// Classify the scene's populations for 'view' into 'set', and build its draws. A reflection view leaves out unreflected populations.
	void RenderForward::CullPopulations(PopulationSet& set, PopulationViewDesc const& view, bool reflection)
	{
		// Population draws reference the classification results, so rebuild both each frame.
		set.m_lists.resize(0);
		set.m_dles.resize(0);
		set.m_draws.resize(0);
		set.m_elements = {};
		auto populations = scn().Populations();
		if (populations.empty())
			return;

		// Classify each population. The draws reference the lists, so reserve them first to keep their addresses stable.
		set.m_lists.reserve(populations.size());
		for (auto pop : populations)
		{
			// Unreflected populations are not classified for a reflection view, so they cost it nothing
			if (reflection && !pop->Reflected())
				continue;

			// Classify the population's instances for this view. Steady entries draw separately only where 'ComposePipeline' gives them
			// never-discarding pixel shaders; elsewhere the extra draw would use the same shaders and only add cost.
			auto split_steady = [](Nugget const& nug, Material const& material)
			{
				return nug.m_variant != AlphaNugget && !MaterialMayDiscard(material);
			};
			set.m_lists.push_back(rdr().PopulationCulling().Cull(m_cmd_list, m_upload_buffer, m_gsync, *pop.get(), view, m_step_id, split_steady));
		}

		// Each (LOD, nugget) draw takes its element constants from the LOD's proxy instance, and its sort group from its population
		std::vector<DrawListElement> dles;
		std::vector<PopulationDrawRef> draws;
		for (auto const& lists : set.m_lists)
		{
			for (auto const& draw : lists.m_draws)
			{
				auto sort_key = draw.m_nugget->m_sort_key;
				sort_key.Group(lists.m_population->m_sort_group);
				dles.push_back(DrawListElement{ .m_sort_key = sort_key, .m_nugget = draw.m_nugget, .m_instance = &draw.m_proxy->m_base });
				draws.push_back(PopulationDrawRef{ .m_lists = &lists, .m_draw = &draw });
			}
		}

		// Order the draws by sort key so that they can be merged with the drawlist by group. Within a group, draws that share a shader and texture
		// become adjacent, so they reuse bound descriptors and pipeline state. Draws with equal keys keep their population order.
		std::vector<int> order(dles.size());
		std::iota(order.begin(), order.end(), 0);
		std::ranges::stable_sort(order, {}, [&](int i) { return dles[i].m_sort_key.m_value; });
		set.m_dles.reserve(order.size());
		set.m_draws.reserve(order.size());
		for (auto i : order)
		{
			set.m_dles.push_back(dles[i]);
			set.m_draws.push_back(draws[i]);
		}

		// Upload the element constants of every population draw once. Each population draw selects its entry by position.
		// The constants are for the main camera. Views drawn through another camera correct them with their clip remap.
		if (!set.m_dles.empty())
			set.m_elements = shaders::Forward::UploadElements(m_upload_buffer, scn(), CameraTransforms(scn().m_cam), set.m_dles);
	}

	// Draw the opaque drawlist elements and the classified populations, merged in sort group order
	void RenderForward::DrawOpaques(Frame& frame, PipeStateDesc const& pipe_state, std::span<DrawListElement const> opaques, PopulationSet const& pops, float min_population_radius)
	{
		// Draw one sort group at a time: its drawlist elements, then its population draws. Both sequences are sorted by group.
		auto const pop_dles = std::span<DrawListElement const>{ pops.m_dles };
		for (size_t d = 0, p = 0; d != opaques.size() || p != pop_dles.size();)
		{
			// Find the lowest group that has draws remaining
			auto group = ESortGroup::Max;
			if (d != opaques.size())
				group = std::min(group, opaques[d].m_sort_key.Group());
			if (p != pop_dles.size())
				group = std::min(group, pop_dles[p].m_sort_key.Group());

			// Find the end of the group in both sequences
			auto d_end = d;
			auto p_end = p;
			for (; d_end != opaques.size() && opaques[d_end].m_sort_key.Group() == group; ++d_end) {}
			for (; p_end != pop_dles.size() && pop_dles[p_end].m_sort_key.Group() == group; ++p_end) {}

			// Draw the group's drawlist elements, then its populations
			if (d_end != d)
				DrawNuggets(frame, m_cmd_list, pipe_state, opaques.subspan(d, d_end - d), s_cast<int>(d), ESubPass::Opaque);
			if (p_end != p)
				DrawPopulations(frame, pipe_state, pops, s_cast<int>(p), s_cast<int>(p_end), min_population_radius);

			d = d_end;
			p = p_end;
		}
	}

	// Draw the population draws [beg, end) of 'pops' into the opaque targets.
	void RenderForward::DrawPopulations(Frame& frame, PipeStateDesc const& pipe_state, PopulationSet const& pops, int beg, int end, float min_population_radius)
	{
		// Population draws select element constants from their own table, so swap it in, then restore the drawlist's table for later draws.
		auto pix_population = pix::EventScope<ID3D12GraphicsCommandList>(m_cmd_list.get(), 0xFF5AC8A0, "View3D::Populations");
		auto drawlist_elements = m_elements;
		m_elements = pops.m_elements;
		BindFrameResources(m_cmd_list);

		// Draw the accepted draws in runs, because the position of each run selects its element constants
		auto const dles = std::span<DrawListElement const>{ pops.m_dles };
		auto const draws = std::span<PopulationDrawRef const>{ pops.m_draws };
		auto accepted = [&](int i)
		{
			// Leave out populations that are smaller than the minimum radius
			auto const& ref = draws[i];
			return ref.m_lists->m_population->m_prototypes[ref.m_draw->m_prototype]->m_bound.w >= min_population_radius;
		};
		for (auto r = beg; r != end;)
		{
			// Skip rejected draws, then find the end of the run
			for (; r != end && !accepted(r); ++r) {}
			auto r_end = r;
			for (; r_end != end && accepted(r_end); ++r_end) {}
			if (r_end != r)
			{
				// Name the run in the command list, so a device-removed report can say which population draws the GPU was working on.
				auto const count = s_cast<size_t>(r_end - r);
				pix::Marker(m_cmd_list.get(), "View3D::Population %s (%d draws)", dles[r].m_nugget->m_model->m_name.c_str(), s_cast<int>(count));
				DrawNuggets(frame, m_cmd_list, pipe_state, dles.subspan(r, count), r, ESubPass::Opaque, draws.subspan(r, count));
			}
			r = r_end;
		}

		// Restore the drawlist's element constants
		m_elements = drawlist_elements;
		BindFrameResources(m_cmd_list);
	}

	// Add the nuggets in the draw list to 'cmd_list' for rendering.
	void RenderForward::DrawNuggets(Frame& frame, GfxCmdList& cmd_list, PipeStateDesc const& default_pipe_state, std::span<DrawListElement const> drawlist, int first_index, ESubPass sub_pass, std::span<PopulationDrawRef const> populations)
	{
		assert(populations.empty() || populations.size() == drawlist.size());

		// Keep camera inversion and default projection composition outside the per-nugget loop.
		auto const camera = CameraTransforms(scn().m_cam);
		auto const volume = ShadowViewVolume(m_mirrored ? m_reflection_plane->m_mirror_w2s : camera.m_w2s);
		auto bound = BoundDescriptors{};
		auto pipe_state_bound = false;
		auto bound_pipe_state = PipeStateDesc{};
		auto frame_resources_bound = true;

		// Material passes can temporarily switch root signatures. Restore the render-step frame bindings before drawing the next nugget.
		auto bind_frame_resources = [&]
		{
			BindFrameResources(cmd_list);
			if (sub_pass == ESubPass::Alpha || sub_pass == ESubPass::AlphaWeighted)
				BindAlphaResources(frame, cmd_list);

			bound.Reset();
			pipe_state_bound = false;
			frame_resources_bound = true;
		};

		// Draw each element in the draw list
		for (auto& dle : drawlist)
		{
			// The alpha passes must never collect background or overlay fragments.
			if ((sub_pass == ESubPass::Alpha || sub_pass == ESubPass::AlphaWeighted) && dle.m_sort_key.Group() < ESortGroup::Alpha)
				continue;

			// Something not rendering?
			//  - Check the tint for the nugget isn't 0x00000000.
			// Tips:
			//  - To uniquely identify an instance in a shader for debugging, set the Instance Id (cb1.m_flags.w)
			//    Then in the shader, use: if (m_flags.w == 1234) ...
			auto const& nugget = *dle.m_nugget;
			auto const& instance = *dle.m_instance;
			auto desc = default_pipe_state;

			// Resolve the final vertex pipeline before deciding whether the bounds describe this draw.
			auto material_override = FindMaterial(instance);
			auto const& material = material_override != nullptr ? *material_override.get() : nugget.mat();
			auto const* pass = material.Pass(m_step_id);
			if (pass == nullptr)
				continue;

			// Population variants place their own vertices and use their own visibility lists.
			auto const* population = populations.empty() ? nullptr : &populations[s_cast<size_t>(&dle - drawlist.data())];
			auto const population_draw = population == nullptr ? EPopulationDraw::None : population->m_draw->m_dithered ? EPopulationDraw::Dithered : EPopulationDraw::Steady;
			ComposePipeline(desc, nugget, instance, material, *pass, population_draw, m_mirrored);
			ApplySubPassState(desc, sub_pass);

			// Only skinned models look up a pose. Vertex updates, including GPU regeneration, can leave the original mesh box stale.
			auto const& model = *nugget.m_model;
			auto pose = model.m_skin ? FindPose(instance) : PosePtr{};
			auto const static_mesh = !model.m_skin && model.m_revision == 0 && model.m_vertex_source == EVertexSource::Buffer && model.m_vstride.size() == sizeof(Vert);
			if (pose || static_mesh)
			{
				// Only stock placement with ordinary depth clipping can use this view's frustum. Keep custom projections and geometry.
				// The stock vertex shader only reads the expected positions through the stock input layout.
				// Points fill mode adds a sprite geometry shader later in DrawNugget, which can make a point just outside the frustum visible.
				auto const vs = desc.Get<EPipeState::VS>().pShaderBytecode;
				auto const fill_mode = nugget.FillMode() != EFillMode::Default ? nugget.FillMode() : scn().FillMode();
				m4x4 c2s;
				if (population == nullptr && !nugget.m_draw_args.m_buffer &&
					(vs == shader_code::forward_vs.pShaderBytecode || vs == shader_code::forward_texn_pbr_vs.pShaderBytecode) &&
					desc.Get<EPipeState::InputLayout>().pInputElementDescs == &Vert::Layout()[0] && fill_mode != EFillMode::Points &&
					!desc.Get<EPipeState::GS>().pShaderBytecode && !desc.Get<EPipeState::DS>().pShaderBytecode &&
					desc.Get<EPipeState::DepthClipEnable>() && !FindC2S(instance, c2s))
				{
					// Posed bounds already include the mesh-to-root transform. Static bounds are still in vertex buffer space.
					auto const& o2w = GetO2W(instance);
					if (pose)
					{
						// Use the current displayed transform, including any root motion. Missing bounds never suppress a draw.
						auto bbox = rdr().SkinnedGeometry().EvaluateBounds(*nugget.m_model, pose);
						if (bbox && !volume.Sees(*bbox, m4x4::Identity(), o2w))
							continue;
					}
					else if (!volume.Sees(model.m_bbox, model.m_m2root, o2w))
						continue;
				}
			}

			// Only surviving posed draws need the post-skinned vertex buffer.
			auto const* vb_view = &model.m_vb_view;
			if (pose)
			{
				// Name the skinned model in the command list, so a device-removed report can say which skinned draw the GPU was working on.
				pix::Marker(cmd_list.get(), "View3D::Skinned %s", nugget.m_model->m_name.c_str());

				// The mirror's draws are predicated on its open test, which would also skip the pose upload and skinning dispatch while the cache
				// records them as done. Record them unpredicated so the cached vertices are valid for later passes, then restore the mirror predicate.
				if (m_mirrored)
					cmd_list.get()->SetPredication(nullptr, 0, D3D12_PREDICATION_OP_EQUAL_ZERO);

				vb_view = &rdr().SkinnedGeometry().VBufView(cmd_list, m_upload_buffer, *nugget.m_model, pose);
				if (m_mirrored)
					cmd_list.get()->SetPredication(m_reflection_plane->m_open_predicate.get(), 0, D3D12_PREDICATION_OP_EQUAL_ZERO);


				// Compute skinning can bind a compute PSO while updating the vertex buffer. The cached graphics PSO state is no longer reliable.
				pipe_state_bound = false;
			}

			// Set the input geometry
			cmd_list.IASetPrimitiveTopology(nugget.m_topo);
			cmd_list.IASetVertexBuffers(0U, { vb_view, 1 });
			cmd_list.IASetIndexBuffer(&nugget.m_model->m_ib_view);

			// Let the material bind per-draw resources and constants.
			if (!frame_resources_bound)
				bind_frame_resources();

			// Select this element's entry in the uploaded element constants table.
			shaders::Forward::SetupElement(cmd_list.get(), first_index + s_cast<int>(&dle - drawlist.data()));

			auto ctx = MaterialPassContext{
				.m_step_id = m_step_id,
				.m_wnd = wnd(),
				.m_scene = scn(),
				.m_camera = camera,
				.m_dle = dle,
				.m_material = material,
				.m_cmd_list = cmd_list,
				.m_upload = m_upload_buffer,
				.m_shader = &m_shader,
				.m_default_tex = m_default_tex.get(),
				.m_default_sam = m_default_sam.get(),
				.m_bound = &bound,
			};
			pass->Bind(ctx);

			// Even a bounds-rejected draw can have changed the material's root bindings.
			if (ctx.m_root_signature_changed)
				frame_resources_bound = false;

			// Population draws read the instance records and visible lists.
			if (population != nullptr)
			{
				// The payload and skin slots need valid addresses even when unused, so they alias the instance records.
				auto const& lists = *population->m_lists;
				auto const& pop = *lists.m_population;
				auto skinned = static_cast<bool>(nugget.m_model->m_skin);
				auto draw = PopulationDraw{ .list = s_cast<uint32_t>(population->m_draw->m_list), .list_base = lists.m_list_base, .offsets = lists.m_offsets, .pad = 0 };
				cmd_list.SetGraphicsRootShaderResourceView(shaders::fwd::ERootParam::PopulationInstances, GpuAddress(pop.m_instances));
				cmd_list.SetGraphicsRootShaderResourceView(shaders::fwd::ERootParam::PopulationView, GpuAddress(lists.m_scratch));
				cmd_list.SetGraphicsRootShaderResourceView(shaders::fwd::ERootParam::PopulationPayload, pop.m_payload != nullptr ? GpuAddress(pop.m_payload) : GpuAddress(pop.m_instances));
				cmd_list.SetGraphicsRootShaderResourceView(shaders::fwd::ERootParam::PopulationSkin, skinned ? GpuAddress(nugget.m_model->m_skin.m_res) : GpuAddress(pop.m_instances));
				cmd_list.SetGraphicsRoot32BitConstants(shaders::fwd::ERootParam::PopulationDraw, draw);
			}

			// Nuggets with GPU-written draw arguments draw the view's culled instances. The vertex shader reads their indices from the visible list.
			// The view buffer was left in the draw state on the opaque list, but other command lists start from its common default state.
			auto* instance_view = static_cast<ID3D12Resource*>(nullptr);
			if (nugget.m_draw_args.m_buffer != nullptr)
			{
				instance_view = m_instance_culler.Find(instance, nugget, m_mirrored ? 1 : 0);
				assert(instance_view != nullptr && "CullInstances did not cull this element for this view");

				BarrierBatch barriers(cmd_list);
				barriers.Transition(instance_view, InstanceCuller::DrawState);
				barriers.Commit();
				cmd_list.SetGraphicsRootShaderResourceView(shaders::fwd::ERootParam::PopulationView, GpuAddress(instance_view, InstanceCuller::ListOffset));
			}

			// The opaque sub-pass also records mirror and post-alpha draws. Only the main opaque range can opt into coarse shading.
			D3DPtr<ID3D12GraphicsCommandList5> vrs;
			if (AnySet(nugget.m_nflags, ENuggetFlag::Shade2x2) && !m_mirrored && sub_pass == ESubPass::Opaque &&
				dle.m_sort_key.Group() < ESortGroup::Alpha && nugget.m_variant == DefaultNugget && desc.Get<EPipeState::SampleDesc>().Count <= 4 &&
				rdr().Features().Options6.VariableShadingRateTier >= D3D12_VARIABLE_SHADING_RATE_TIER_1)
			{
				// Tier 1 supports a uniform per-draw rate. Four pixels at 4x MSAA reach the limit of 16 samples per invocation.
				Check(cmd_list.get()->QueryInterface(__uuidof(ID3D12GraphicsCommandList5), (void**)vrs.address_of()));
				vrs->RSSetShadingRate(D3D12_SHADING_RATE_2X2, nullptr);
			}

			// Draw the nugget. The rate belongs to the command list, not the pipeline state, so restore it before any subsequent draw.
			DrawNugget(cmd_list, nugget, desc, pipe_state_bound, bound_pipe_state, population, instance_view);
			if (vrs != nullptr)
				vrs->RSSetShadingRate(D3D12_SHADING_RATE_1X1, nullptr);
		}

		// Mirror batches share the command list. The next batch assumes stock bindings even if this one ended with an overlay.
		if (m_mirrored && !frame_resources_bound)
			bind_frame_resources();
	}

	// Draw a single nugget
	void RenderForward::DrawNugget(GfxCmdList& cmd_list, Nugget const& nugget, PipeStateDesc& desc, bool& pipe_state_bound, PipeStateDesc& bound_pipe_state, PopulationDrawRef const* population, ID3D12Resource* instance_view)
	{
		auto set_pipe_state = [&]
		{
			// Consecutive draws often share a state. Comparing descriptions is cheaper than a cache lookup.
			if (pipe_state_bound && desc == bound_pipe_state)
				return;

			cmd_list.SetPipelineState(rdr().PipeStates().Get(desc));
			pipe_state_bound = true;
			bound_pipe_state = desc;
		};

		// Ordinary draws draw one instance. Population draws take their instance counts from the classification's argument records,
		// and nuggets with GPU-written draw arguments take theirs from the culled argument record at the start of the view buffer.
		auto& counts = wnd().m_draw_counts;
		auto draw_indexed = [&]
		{
			// Keep indexed draws at base-vertex zero because optional model vertex streams use SV_VertexID to read buffers parallel to the primary vertex buffer.
			counts.m_forward += 1;
			counts.m_forward_indirect += population != nullptr || instance_view != nullptr ? 1 : 0;
			if (population != nullptr)
				cmd_list.ExecuteIndirect(rdr().DrawSignature(true), 1, population->m_lists->m_scratch, s_cast<UINT64>(population->m_draw->m_args_indexed), population->m_lists->m_scratch, s_cast<UINT64>(population->m_draw->m_args_indexed + PopulationCuller::ArgCountOffset));
			else if (instance_view != nullptr)
				cmd_list.ExecuteIndirect(rdr().DrawSignature(true), 1, instance_view, 0);
			else
				cmd_list.DrawIndexedInstanced(s_cast<size_t>(nugget.m_irange.size()), 1U, s_cast<size_t>(nugget.m_irange.m_beg), 0, 0U);
		};
		auto draw_vertices = [&]
		{
			// Draw the nugget's vertex range without indices.
			counts.m_forward += 1;
			counts.m_forward_indirect += population != nullptr || instance_view != nullptr ? 1 : 0;
			if (population != nullptr)
				cmd_list.ExecuteIndirect(rdr().DrawSignature(false), 1, population->m_lists->m_scratch, s_cast<UINT64>(population->m_draw->m_args_vertex), population->m_lists->m_scratch, s_cast<UINT64>(population->m_draw->m_args_vertex + PopulationCuller::ArgCountOffset));
			else if (instance_view != nullptr)
				cmd_list.ExecuteIndirect(rdr().DrawSignature(false), 1, instance_view, 0);
			else
				cmd_list.DrawInstanced(s_cast<size_t>(nugget.m_vrange.size()), 1U, s_cast<size_t>(nugget.m_vrange.m_beg), 0U);
		};

		// Resolve the effective fill mode: per-nugget override wins, else scene-level
		auto fill_mode = nugget.FillMode() != EFillMode::Default
			? nugget.FillMode()
			: scn().FillMode();

		// Render with solid or wire fill mode
		if (fill_mode == EFillMode::Default ||
			fill_mode == EFillMode::Solid ||
			fill_mode == EFillMode::Wireframe ||
			fill_mode == EFillMode::SolidWire)
		{
			// Apply the D3D12 fill mode to the PSO when wireframe is requested
			if (fill_mode == EFillMode::Wireframe)
				desc.Apply(PSO<EPipeState::FillMode>(D3D12_FILL_MODE_WIREFRAME));

			set_pipe_state();
			if (nugget.m_irange.empty())
				draw_vertices();
			else
				draw_indexed();

		}

		// Render wire frame over solid for 'SolidWire' mode
		if (fill_mode == EFillMode::SolidWire && (
			nugget.m_topo == ETopo::TriList ||
			nugget.m_topo == ETopo::TriListAdj ||
			nugget.m_topo == ETopo::TriStrip ||
			nugget.m_topo == ETopo::TriStripAdj) &&
			!nugget.m_irange.empty())
		{
			// Change the pipe state to wireframe
			auto prev_fill_mode = desc.Get<EPipeState::FillMode>();
			desc.Apply(PSO<EPipeState::FillMode>(D3D12_FILL_MODE_WIREFRAME));
			desc.Apply(PSO<EPipeState::BlendState0>({FALSE}));
			set_pipe_state();
			draw_indexed();

			// Restore it
			desc.Apply(PSO<EPipeState::FillMode>(prev_fill_mode));
		}

		// Render points for 'Points' mode
		if (fill_mode == EFillMode::Points)
		{
			// Change the pipe state and IA topology to point list.
			// Both must agree: PSO topology type and IA primitive topology.
			desc.Apply(PSO<EPipeState::TopologyType>(To<D3D12_PRIMITIVE_TOPOLOGY_TYPE>(ETopo::PointList)));
			desc.Apply(PSO<EPipeState::GS>(wnd().m_diag.m_gs_fillmode_points->m_code.GS));
			cmd_list.IASetPrimitiveTopology(ETopo::PointList);
			set_pipe_state();
			draw_vertices();
		}
	}
}
