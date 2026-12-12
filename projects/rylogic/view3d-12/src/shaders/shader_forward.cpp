//*********************************************
// View 3d
//  Copyright (c) Rylogic Ltd 2022
//*********************************************
#include "pr/view3d-12/shaders/shader_forward.h"
#include "pr/view3d-12/shaders/shader_procedural.h"
#include "pr/view3d-12/scene/scene.h"
#include "pr/view3d-12/scene/cloud_sky.h"
#include "pr/view3d-12/render/drawlist_element.h"
#include "pr/view3d-12/model/nugget.h"
#include "pr/view3d-12/instance/instance.h"
#include "pr/view3d-12/population/population.h"
#include "pr/view3d-12/resource/resource_store.h"
#include "view3d-12/src/shaders/common.h"

namespace pr::rdr12::shaders
{
	using namespace ::pr::compute;
	using namespace fwd;

	struct EReg
	{
		inline static constexpr auto CBufFrame = ECBufReg::b0;
		inline static constexpr auto ElementIndex = ECBufReg::b1;
		inline static constexpr auto CBufFade = ECBufReg::b2;
		inline static constexpr auto CBufScreenSpace = ECBufReg::b3;
		inline static constexpr auto CBufPbrSurface = ECBufReg::b4;
		inline static constexpr auto CBufDiag = ECBufReg::b5;
		inline static constexpr auto CBufProcedural = ECBufReg::b6;
		inline static constexpr auto CBufDetailNormals = ECBufReg::b7;

		inline static constexpr auto DiffTexture = ESRVReg::t0;
		inline static constexpr auto EnvMap = ESRVReg::t1;
		inline static constexpr auto ShadowAtlas = ESRVReg::t2;
		inline static constexpr auto ProjTex = ESRVReg::t3;
		inline static constexpr auto PbrMetallicTexture = ESRVReg::t4;
		inline static constexpr auto PbrRoughnessTexture = ESRVReg::t5;
		inline static constexpr auto OpaqueDepth = ESRVReg::t6;
		inline static constexpr auto PbrEmissiveTexture = ESRVReg::t7;
		inline static constexpr auto TexStreams = ESRVReg::t8; // and t9, t10, t11
		inline static constexpr auto PbrNormalTexture = ESRVReg::t12;
		inline static constexpr auto EnvMapPrev = ESRVReg::t13;
		inline static constexpr auto SkyTexture = ESRVReg::t18; // and t19, t20, t21 (see cloud_field.hlsli)
		inline static constexpr auto EnvMapDistance = ESRVReg::t29;
		inline static constexpr auto SkyHistory = ESRVReg::t22;
		inline static constexpr auto ProceduralBuffer0 = ESRVReg::t14;
		inline static constexpr auto ProceduralBuffer1 = ESRVReg::t23;
		inline static constexpr auto Lights = ESRVReg::t15;
		inline static constexpr auto ShadowViews = ESRVReg::t16;
		inline static constexpr auto Elements = ESRVReg::t17;
		inline static constexpr auto AlphaColour = EUAVReg::u0;
		inline static constexpr auto AlphaDepth = EUAVReg::u1;
		inline static constexpr auto AlphaRtAttrs = EUAVReg::u2;
		inline static constexpr auto SkyHistoryOut = EUAVReg::u3;
		inline static constexpr auto PopulationInstances = ESRVReg::t24;
		inline static constexpr auto PopulationView = ESRVReg::t25;
		inline static constexpr auto PopulationPayload = ESRVReg::t26;
		inline static constexpr auto PopulationSkin = ESRVReg::t27;
		inline static constexpr auto PopulationDraw = ECBufReg::b8;
		inline static constexpr auto ReflectionPlane = ESRVReg::t28;
		inline static constexpr auto PbrTintMaskTexture = ESRVReg::t30;
		inline static constexpr auto ProceduralTextures = ESRVReg::t31; // through t62, one per texture slot
	};
	struct ESamp
	{
		inline static constexpr auto Diff = ESamReg::s0;
		inline static constexpr auto EnvMap = SamDescStatic(ESamReg::s1);
		inline static constexpr auto ShadowAtlas = SamDescStatic(ESamReg::s2).addr(D3D12_TEXTURE_ADDRESS_MODE_CLAMP).filter(D3D12_FILTER_COMPARISON_MIN_MAG_LINEAR_MIP_POINT).compare(D3D12_COMPARISON_FUNC_LESS_EQUAL);
		inline static constexpr auto ProjTex = SamDescStatic(ESamReg::s3);
		inline static constexpr auto SkyNoise = SamDescStatic(ESamReg::s8).addr(D3D12_TEXTURE_ADDRESS_MODE_WRAP).shader_vis(D3D12_SHADER_VISIBILITY_ALL); // Procedural vertex shaders can read cloud shadows
		inline static constexpr auto PbrMetallic = ESamReg::s4;
		inline static constexpr auto PbrRoughness = ESamReg::s5;
		inline static constexpr auto PbrEmissive = ESamReg::s6;
		inline static constexpr auto PbrNormal = ESamReg::s7;
		inline static constexpr auto PbrTintMask = ESamReg::s9;
		inline static constexpr auto ProceduralTextures = SamDescStatic(ESamReg::s10).addr(D3D12_TEXTURE_ADDRESS_MODE_WRAP).filter(D3D12_FILTER_ANISOTROPIC).anisotropy(8).shader_vis(D3D12_SHADER_VISIBILITY_PIXEL);
	};

	Forward::Forward(Renderer& rdr)
		:Shader(rdr)
		,m_sky_history()
		,m_reflection_plane()
		,m_cloud_shadow_map()
		,m_view()
		,m_null_texcoord_stream()
	{
		m_code = ShaderCode
		{
			.VS = shader_code::forward_vs,
			.PS = shader_code::forward_ps,
			.DS = shader_code::none,
			.HS = shader_code::none,
			.GS = shader_code::none,
			.CS = shader_code::none,
		};
		
		// Create the root signature. The element index is a root constant because it changes for every draw.
		// The signature is at the 64 DWORD limit, so related views share tables (e.g. the texture-coordinate lanes and the reflection plane).
		m_signature = RootSig(ERootSigFlags::GraphicsOnly)
			.CBuf(EReg::CBufFrame)
			.U32(EReg::ElementIndex, sizeof(CBufElement) / sizeof(uint32_t))
			.CBuf(EReg::CBufFade)
			.CBuf(EReg::CBufScreenSpace)
			.CBuf(EReg::CBufPbrSurface)
			.CBuf(EReg::CBufDiag)
			.CBuf(EReg::CBufProcedural, D3D12_SHADER_VISIBILITY_ALL)
			.CBuf(EReg::CBufDetailNormals, D3D12_SHADER_VISIBILITY_PIXEL)
			.SRV(EReg::DiffTexture, 1)
			.SRV(EReg::EnvMap, 1)
			.SRV(EReg::ShadowAtlas, 1, D3D12_SHADER_VISIBILITY_PIXEL)
			.SRV(EReg::ProjTex, shaders::MaxProjectedTextures)
			.SRV(EReg::PbrMetallicTexture, 1)
			.SRV(EReg::PbrRoughnessTexture, 1)
			.SRV(EReg::OpaqueDepth, 1, D3D12_SHADER_VISIBILITY_PIXEL)
			.SRV(EReg::PbrEmissiveTexture, 1)
			.SRV(EReg::TexStreams, 4, D3D12_SHADER_VISIBILITY_VERTEX)
			.SRV(EReg::PbrNormalTexture, 1)
			.Samp(ESamp::Diff, shaders::MaxSamplers)
			.Samp(ESamp::PbrMetallic, 1)
			.Samp(ESamp::PbrRoughness, 1)
			.Samp(ESamp::PbrEmissive, 1)
			.Samp(ESamp::PbrNormal, 1)
			.Samp(ESamp::EnvMap)
			.Samp(ESamp::ShadowAtlas)
			.Samp(ESamp::ProjTex)
			.Samp(ESamp::SkyNoise)
			.UAV(EReg::AlphaColour, 1)
			.UAV(EReg::AlphaDepth, 1)
			.UAV(EReg::AlphaRtAttrs, 1)
			.SRV(EReg::SkyTexture, 4)
			.SRV(EReg::Lights, D3D12_SHADER_VISIBILITY_PIXEL)
			.SRV(EReg::ShadowViews, D3D12_SHADER_VISIBILITY_PIXEL)
			.SRV(EReg::ProceduralBuffer0, D3D12_SHADER_VISIBILITY_ALL)
			.SRV(EReg::ProceduralBuffer1, D3D12_SHADER_VISIBILITY_ALL)
			.SRV(EReg::Elements)
			.SRV(EReg::EnvMapPrev, 1)
			.SRV(EReg::EnvMapDistance, 1, D3D12_SHADER_VISIBILITY_PIXEL)
			.SRV(EReg::SkyHistory, 1, D3D12_SHADER_VISIBILITY_PIXEL)
			.UAV(EReg::SkyHistoryOut, 1)
			.SRV(EReg::PopulationInstances, D3D12_SHADER_VISIBILITY_ALL)
			.SRV(EReg::PopulationView, D3D12_SHADER_VISIBILITY_ALL)
			.SRV(EReg::PopulationPayload, D3D12_SHADER_VISIBILITY_ALL)
			.U32<PopulationDraw>(EReg::PopulationDraw)
			.SRV(EReg::PopulationSkin, D3D12_SHADER_VISIBILITY_VERTEX)
			.SRV(EReg::ReflectionPlane, 1, D3D12_SHADER_VISIBILITY_PIXEL)
			.SRV(EReg::PbrTintMaskTexture, 1, D3D12_SHADER_VISIBILITY_PIXEL)
			.Samp(ESamp::PbrTintMask, 1, D3D12_SHADER_VISIBILITY_PIXEL)
			.SRV(EReg::ProceduralTextures, ProceduralShader::TextureSlotCount, D3D12_SHADER_VISIBILITY_PIXEL)
			.Samp(ESamp::ProceduralTextures)
			.Create(rdr.d3d(), "ForwardSig");

		// Create the null view bound to unused texture-coordinate lanes. The stride matches the 'float2' elements the shader declares.
		ResourceStore::Access store(rdr);
		auto null_stream_desc = D3D12_SHADER_RESOURCE_VIEW_DESC{
			.Format = DXGI_FORMAT_UNKNOWN,
			.ViewDimension = D3D12_SRV_DIMENSION_BUFFER,
			.Shader4ComponentMapping = D3D12_DEFAULT_SHADER_4_COMPONENT_MAPPING,
			.Buffer = { .FirstElement = 0, .NumElements = 1, .StructureByteStride = sizeof(v2), .Flags = D3D12_BUFFER_SRV_FLAG_NONE },
		};
		m_null_texcoord_stream = store.Descriptors().Create(nullptr, null_stream_desc);
	}

	// Return the null view to the descriptor store.
	Forward::~Forward()
	{
		ResourceStore::Access store(rdr());
		store.Descriptors().Release(m_null_texcoord_stream);
	}

	// Config the shader
	void Forward::SetupFrame(ID3D12GraphicsCommandList* cmd_list, GpuUploadBuffer& upload, Scene const& scene)
	{
		// Set the frame constants
		CBufFrame cb0 = {};
		cb0.clip_remap = m4x4::Identity();
		SetViewConstants(cb0.cam, scene.m_cam);
		SetLightingConstants(cb0, scene);
		SetEnvMapConstants(cb0.env_map, scene.m_global_envmap.get(), scene.m_global_envmap_prev.get(), scene.m_global_envmap_blend, scene.m_global_envmap_parallax_bounds);
		cb0.output = v4(scene.wnd().m_dither_amount, scene.wnd().m_alpha_kbuffer.m_alpha_rt_attrs != nullptr ? 1.f : 0.f, 0, 0);
		cb0.wetness = v4(scene.m_wetness_up.xyz, scene.m_wetness);
		cb0.wetness_ceiling = v4(scene.m_wetness_ceiling.x, scene.m_wetness_ceiling.y, 0, 0);
		if (m_sky_history != nullptr)
			cb0.sky_history = *m_sky_history;
		if (m_reflection_plane != nullptr)
			cb0.reflection_plane = *m_reflection_plane;

		// Replace the camera. Shaders that project with the camera transforms follow it automatically,
		// and shaders that use the per-element object to screen transform apply 'clip_remap' themselves.
		if (m_view != nullptr)
		{
			cb0.cam = m_view->cam;
			cb0.clip_remap = m_view->clip_remap;
		}

		// Clouds shade the sun when a visible procedural sky has them. Otherwise the zero shadow strength turns cloud shadows off,
		// and the sky's descriptor table is left unbound because the shader does not read it.
		Descriptor sky_textures[3];
		if (auto const* sky = scene.CloudSky(); sky != nullptr && sky->CloudShadows(cb0.clouds, sky_textures))
		{
			// The table ends with the baked shadow map. Without a bake, the weather map fills its slot; the shader does not read it then.
			auto const* bake = m_cloud_shadow_map;
			cb0.clouds.shadow_map = bake != nullptr ? 1.0f : 0.0f;
			cb0.clouds.shadow_area = bake != nullptr ? bake->m_area : v4::Zero();
			Descriptor table_textures[] = { sky_textures[0], sky_textures[1], sky_textures[2], bake != nullptr ? bake->m_srv : sky_textures[1] };
			auto table = scene.wnd().m_heap_view.Add(table_textures);
			cmd_list->SetGraphicsRootDescriptorTable((UINT)ERootParam::SkyTexture, table);
		}
		else
		{
			cb0.clouds.shadow_strength = 0;
		}

		auto gpu_address = upload.Add(cb0, D3D12_CONSTANT_BUFFER_DATA_PLACEMENT_ALIGNMENT, true).VirtualAddress();
		cmd_list->SetGraphicsRootConstantBufferView((UINT)ERootParam::CBufFrame, gpu_address);

		// Bind the frame's lights as a root structured buffer
		auto lights_address = UploadLights(upload, scene).VirtualAddress();
		cmd_list->SetGraphicsRootShaderResourceView((UINT)ERootParam::Lights, lights_address);

		// Bind the frame's shadow views as a root structured buffer. The shadow atlas is bound by the render step.
		auto smap_step = scene.FindRStep<RenderSmap>();
		auto shadow_views_address = smap_step != nullptr
			? UploadShadowViews(upload, smap_step->Views().m_views, smap_step->Settings())
			: UploadShadowViews(upload, {}, ShadowSettings{});
		cmd_list->SetGraphicsRootShaderResourceView((UINT)ERootParam::ShadowViews, shadow_views_address);
	}
	// Upload the per-element constants table for a drawlist
	D3D12_GPU_VIRTUAL_ADDRESS Forward::UploadElements(GpuUploadBuffer& upload, Scene const& scene, CameraTransforms const& camera, std::span<DrawListElement const> drawlist)
	{
		// Allocate at least one entry so the table always has a valid address, even for an empty drawlist
		auto count = std::max<int>(isize(drawlist), 1);
		auto alex = upload.Alloc(count * sizeof(ElementConstants), alignof(ElementConstants));
		auto* elements = alex.ptr<ElementConstants>();
		auto const env_mapped = scene.m_global_envmap != nullptr;

		// Fill one entry per element, using the same material selection as the material passes
		for (auto const& dle : drawlist)
		{
			auto& inst = *dle.m_instance;
			auto& nug = *dle.m_nugget;
			auto material_override = FindMaterial(inst);
			auto const& material = material_override != nullptr ? *material_override.get() : nug.mat();

			// Build the entry in cached memory, then copy it in one write. The upload heap is write-combined, so the setters'
			// read-modify-write accesses would be uncached reads if made directly on the table.
			ElementConstants cb = {};
			SetFlags(cb, inst, material, nug, env_mapped);
			SetTxfm(cb, inst, nug.m_model, camera);
			SetTint(cb, inst, material);
			SetTex2Surf(cb, inst, material);
			SetReflectivity(cb, inst, material);
			SetDither(cb, inst);
			SetSoftDepth(cb, inst);
			SetAdditiveFraction(cb, inst);

			// Write the complete entry to the table
			*elements++ = cb;
		}

		// Return the GPU address of the table
		return alex.m_res->GetGPUVirtualAddress() + alex.m_ofs;
	}

	// Bind a table of element constants
	void Forward::SetupElements(ID3D12GraphicsCommandList* cmd_list, D3D12_GPU_VIRTUAL_ADDRESS elements)
	{
		cmd_list->SetGraphicsRootShaderResourceView((UINT)ERootParam::Elements, elements);
	}

	// Select the element table entry for the next draw
	void Forward::SetupElement(ID3D12GraphicsCommandList* cmd_list, int index)
	{
		cmd_list->SetGraphicsRoot32BitConstant((UINT)ERootParam::ElementIndex, s_cast<UINT>(index), 0);
	}
}
