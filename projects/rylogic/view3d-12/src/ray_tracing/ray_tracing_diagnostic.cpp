//*********************************************
// View 3d
//  Copyright (c) Rylogic Ltd 2022
//*********************************************
#include "pr/view3d-12/ray_tracing/ray_tracing_diagnostic.h"
#include "pr/view3d-12/main/frame.h"
#include "pr/view3d-12/main/renderer.h"
#include "pr/view3d-12/main/window.h"
#include "pr/view3d-12/ray_tracing/ray_tracing_reflections.h"
#include "pr/view3d-12/ray_tracing/ray_tracing_scene.h"
#include "pr/view3d-12/render/alpha_kbuffer.h"
#include "pr/view3d-12/ray_tracing/ray_tracing_resource.h"
#include "pr/view3d-12/scene/scene.h"
#include "pr/view3d-12/shaders/shader.h"
#include "pr/view3d-12/texture/texture_2d.h"
#include "view3d-12/src/shaders/common.h"

namespace pr::rdr12
{
	using namespace ::pr::compute;

	namespace
	{
		constexpr auto OutputFormat = DXGI_FORMAT_R8G8B8A8_UNORM;
		constexpr wchar_t RayGenShader[] = L"RayGen";
		constexpr wchar_t MissShader[] = L"Miss";
		constexpr wchar_t ClosestHitShader[] = L"ClosestHit";
		constexpr wchar_t HitGroup[] = L"HitGroup";
		constexpr auto MaxRayPayloadSizeInBytes = 13 * sizeof(uint32_t);

		enum class ETraceRootParam
		{
			CBufFrame,
			Scene,
			InputColour,
			Depth,
			ReflectionAttrs,
			AlphaRtAttrs,
			Materials,
			ShadingVertices,
			ShadingIndices16,
			ShadingIndices32,
			ShadingGeometry,
			MaterialTextures,
			Output,
			AlphaColour,
			AlphaDepth,
			Lights,
			ShadingTexCoords,
			MaterialSamplers,
		};
		enum class EPresentRootParam
		{
			Output,
		};

		// Copy a DXR shader identifier into a shader-table record.
		void CopyShaderIdentifier(ID3D12StateObjectProperties* props, wchar_t const* export_name, std::span<uint8_t> record)
		{
			auto const* identifier = props->GetShaderIdentifier(export_name);
			if (identifier == nullptr)
				throw std::runtime_error("DXR shader export was not found");

			memcpy(record.data(), identifier, D3D12_SHADER_IDENTIFIER_SIZE_IN_BYTES);
		}

		struct DxilLibraryState
		{
			std::array<D3D12_EXPORT_DESC, 3> m_exports;
			D3D12_DXIL_LIBRARY_DESC m_library;

			DxilLibraryState()
				: m_exports{
					D3D12_EXPORT_DESC{ .Name = RayGenShader, .ExportToRename = nullptr, .Flags = D3D12_EXPORT_FLAG_NONE },
					D3D12_EXPORT_DESC{ .Name = MissShader, .ExportToRename = nullptr, .Flags = D3D12_EXPORT_FLAG_NONE },
					D3D12_EXPORT_DESC{ .Name = ClosestHitShader, .ExportToRename = nullptr, .Flags = D3D12_EXPORT_FLAG_NONE },
				}
				, m_library{
					.DXILLibrary = shader_code::ray_trace_lib,
					.NumExports = s_cast<UINT>(m_exports.size()),
					.pExports = m_exports.data(),
				}
			{}
		};
	}

	struct RayTracingDiagnostic::Data
	{
		D3DPtr<ID3D12RootSignature> m_trace_signature;
		D3DPtr<ID3D12RootSignature> m_present_signature;
		D3DPtr<ID3D12StateObject> m_trace_state;
		D3DPtr<ID3D12StateObjectProperties> m_trace_props;
		D3DPtr<ID3D12PipelineState> m_present_pso;
		D3DPtr<ID3D12Resource> m_shader_table;
		D3DPtr<ID3D12Resource> m_output;
		D3D12_DISPATCH_RAYS_DESC m_dispatch_desc;
		DXGI_FORMAT m_present_format;
		iv2 m_output_size;

		Data()
			: m_trace_signature()
			, m_present_signature()
			, m_trace_state()
			, m_trace_props()
			, m_present_pso()
			, m_shader_table()
			, m_output()
			, m_dispatch_desc()
			, m_present_format(DXGI_FORMAT_UNKNOWN)
			, m_output_size(iv2::Zero())
		{}
	};

	// Create empty diagnostic ray tracing state.
	RayTracingDiagnostic::RayTracingDiagnostic()
		: m_data()
	{}

	// Move diagnostic ray tracing state without copying GPU resource ownership.
	RayTracingDiagnostic::RayTracingDiagnostic(RayTracingDiagnostic&& rhs) noexcept = default;

	// Move diagnostic ray tracing state without copying GPU resource ownership.
	RayTracingDiagnostic& RayTracingDiagnostic::operator =(RayTracingDiagnostic&& rhs) noexcept = default;

	// Destroy the diagnostic ray tracing state.
	RayTracingDiagnostic::~RayTracingDiagnostic() = default;

	// Release GPU resources after deferring GPU lifetime management through the renderer.
	void RayTracingDiagnostic::DeferRelease(Renderer& rdr)
	{
		if (m_data == nullptr)
			return;

		m_data->m_trace_props = nullptr;
		rdr.DeferRelease(m_data->m_trace_state);
		rdr.DeferRelease(m_data->m_present_pso);
		rdr.DeferRelease(m_data->m_output);
		rdr.DeferRelease(m_data->m_shader_table);
		rdr.DeferRelease(m_data->m_trace_signature);
		rdr.DeferRelease(m_data->m_present_signature);
		m_data = nullptr;
	}

	// Create the global DXR root signature.
	static void EnsureTraceSignature(Renderer& rdr, RayTracingDiagnostic::Data& data)
	{
		if (data.m_trace_signature != nullptr)
			return;

		data.m_trace_signature = RootSig(ERootSigFlags::None)
			.CBuf(hlsl::ECBufReg::b0)
			.SRV(hlsl::ESRVReg::t0)
			.SRV(hlsl::ESRVReg::t1, 1)
			.SRV(hlsl::ESRVReg::t2, 1)
			.SRV(hlsl::ESRVReg::t3, 1)
			.SRV(hlsl::ESRVReg::t4, 1)
			.SRV(hlsl::ESRVReg::t5, 1)
			.SRV(hlsl::ESRVReg::t6, 1)
			.SRV(hlsl::ESRVReg::t7, 1)
			.SRV(hlsl::ESRVReg::t8, 1)
			.SRV(hlsl::ESRVReg::t9, 1)
			.SRV(static_cast<hlsl::ESRVReg>(11), shaders::rt::RayTracingMaterialTextureLimit, D3D12_SHADER_VISIBILITY_ALL, D3D12_DESCRIPTOR_RANGE_FLAG_DESCRIPTORS_VOLATILE)
			.UAV(hlsl::EUAVReg::u0, 1)
			.UAV(hlsl::EUAVReg::u1, 1)
			.UAV(hlsl::EUAVReg::u2, 1)
			.SRV(static_cast<hlsl::ESRVReg>(10))
			.SRV(static_cast<hlsl::ESRVReg>(shaders::rt::RayTracingMaterialTextureLimit + 11), 1)
			.Samp(hlsl::ESamReg::s0, shaders::rt::RayTracingMaterialSamplerLimit, D3D12_SHADER_VISIBILITY_ALL, D3D12_DESCRIPTOR_RANGE_FLAG_DESCRIPTORS_VOLATILE)
			.Create(rdr.D3DDevice(), "RT-DiagnosticTraceSig");
	}

	// Create the fullscreen-present root signature.
	static void EnsurePresentSignature(Renderer& rdr, RayTracingDiagnostic::Data& data)
	{
		if (data.m_present_signature != nullptr)
			return;

		data.m_present_signature = RootSig(ERootSigFlags::GraphicsOnly)
			.SRV(hlsl::ESRVReg::t0, 1, D3D12_SHADER_VISIBILITY_PIXEL)
			.Create(rdr.D3DDevice(), "RT-DiagnosticPresentSig");
	}

	// Create the minimal DXR state object.
	static void EnsureTraceState(Renderer& rdr, RayTracingDiagnostic::Data& data)
	{
		if (data.m_trace_state != nullptr)
			return;

		D3DPtr<ID3D12Device5> device;
		Check(rdr.D3DDevice()->QueryInterface(__uuidof(ID3D12Device5), (void**)device.address_of()));

		auto library_state = DxilLibraryState{};
		auto hit_group = D3D12_HIT_GROUP_DESC{
			.HitGroupExport = HitGroup,
			.Type = D3D12_HIT_GROUP_TYPE_TRIANGLES,
			.AnyHitShaderImport = nullptr,
			.ClosestHitShaderImport = ClosestHitShader,
			.IntersectionShaderImport = nullptr,
		};
		auto shader_config = D3D12_RAYTRACING_SHADER_CONFIG{
			.MaxPayloadSizeInBytes = MaxRayPayloadSizeInBytes,
			.MaxAttributeSizeInBytes = 2 * sizeof(float),
		};
		auto global_signature = D3D12_GLOBAL_ROOT_SIGNATURE{
			.pGlobalRootSignature = data.m_trace_signature.get(),
		};
		auto pipeline_config = D3D12_RAYTRACING_PIPELINE_CONFIG{
			.MaxTraceRecursionDepth = 1,
		};
		auto subobjects = std::array{
			D3D12_STATE_SUBOBJECT{ .Type = D3D12_STATE_SUBOBJECT_TYPE_DXIL_LIBRARY, .pDesc = &library_state.m_library },
			D3D12_STATE_SUBOBJECT{ .Type = D3D12_STATE_SUBOBJECT_TYPE_HIT_GROUP, .pDesc = &hit_group },
			D3D12_STATE_SUBOBJECT{ .Type = D3D12_STATE_SUBOBJECT_TYPE_RAYTRACING_SHADER_CONFIG, .pDesc = &shader_config },
			D3D12_STATE_SUBOBJECT{ .Type = D3D12_STATE_SUBOBJECT_TYPE_GLOBAL_ROOT_SIGNATURE, .pDesc = &global_signature },
			D3D12_STATE_SUBOBJECT{ .Type = D3D12_STATE_SUBOBJECT_TYPE_RAYTRACING_PIPELINE_CONFIG, .pDesc = &pipeline_config },
		};
		auto state_desc = D3D12_STATE_OBJECT_DESC{
			.Type = D3D12_STATE_OBJECT_TYPE_RAYTRACING_PIPELINE,
			.NumSubobjects = s_cast<UINT>(subobjects.size()),
			.pSubobjects = subobjects.data(),
		};

		Check(device->CreateStateObject(&state_desc, __uuidof(ID3D12StateObject), (void**)data.m_trace_state.address_of()));
		DebugName(data.m_trace_state, "RT-DiagnosticState");
		Check(data.m_trace_state->QueryInterface(__uuidof(ID3D12StateObjectProperties), (void**)data.m_trace_props.address_of()));
	}

	// Create the fullscreen-present PSO for the current back-buffer format.
	static void EnsurePresentPso(Renderer& rdr, RayTracingDiagnostic::Data& data, DXGI_FORMAT present_format)
	{
		if (data.m_present_pso != nullptr && data.m_present_format == present_format)
			return;

		data.m_present_format = present_format;
		auto desc = D3D12_GRAPHICS_PIPELINE_STATE_DESC{
			.pRootSignature = data.m_present_signature.get(),
			.VS = shader_code::ray_trace_present_vs,
			.PS = shader_code::ray_trace_present_ps,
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
			.RTVFormats = { present_format },
			.DSVFormat = DXGI_FORMAT_UNKNOWN,
			.SampleDesc = MultiSamp(1, 0),
			.NodeMask = 0U,
			.CachedPSO = {},
			.Flags = D3D12_PIPELINE_STATE_FLAG_NONE,
		};

		data.m_present_pso = nullptr;
		Check(rdr.D3DDevice()->CreateGraphicsPipelineState(&desc, __uuidof(ID3D12PipelineState), (void**)data.m_present_pso.address_of()));
		DebugName(data.m_present_pso, "RT-DiagnosticPresentPSO");
	}

	// Create the shader table for the diagnostic state object.
	static void EnsureShaderTable(Renderer& rdr, GfxCmdList& cmd_list, GpuUploadBuffer& upload, RayTracingDiagnostic::Data& data)
	{
		if (data.m_shader_table != nullptr)
			return;

		constexpr auto record_stride = PadTo<size_t>(D3D12_SHADER_IDENTIFIER_SIZE_IN_BYTES, D3D12_RAYTRACING_SHADER_TABLE_BYTE_ALIGNMENT);
		auto records = std::array<uint8_t, 3 * record_stride>{};

		CopyShaderIdentifier(data.m_trace_props.get(), RayGenShader, std::span<uint8_t>{ records.data() + 0 * record_stride, record_stride });
		CopyShaderIdentifier(data.m_trace_props.get(), MissShader, std::span<uint8_t>{ records.data() + 1 * record_stride, record_stride });
		CopyShaderIdentifier(data.m_trace_props.get(), HitGroup, std::span<uint8_t>{ records.data() + 2 * record_stride, record_stride });

		auto desc = ResDesc::Buf<uint8_t>(isize(records), std::span<uint8_t const>{ records.data(), records.size() })
			.def_state(D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
		data.m_shader_table = CreateRayTracingResource(rdr, cmd_list, upload, desc, "RT-DiagnosticShaderTable");

		auto base_address = data.m_shader_table->GetGPUVirtualAddress();
		data.m_dispatch_desc.RayGenerationShaderRecord = {
			.StartAddress = base_address + 0 * record_stride,
			.SizeInBytes = record_stride,
		};
		data.m_dispatch_desc.MissShaderTable = {
			.StartAddress = base_address + 1 * record_stride,
			.SizeInBytes = record_stride,
			.StrideInBytes = record_stride,
		};
		data.m_dispatch_desc.HitGroupTable = {
			.StartAddress = base_address + 2 * record_stride,
			.SizeInBytes = record_stride,
			.StrideInBytes = record_stride,
		};
	}

	// Create or resize the intermediate UAV output texture.
	static void EnsureOutput(Renderer& rdr, GfxCmdList& cmd_list, GpuUploadBuffer& upload, RayTracingDiagnostic::Data& data, iv2 output_size)
	{
		if (data.m_output != nullptr && All(data.m_output_size == output_size))
			return;

		rdr.DeferRelease(data.m_output);
		data.m_output_size = output_size;

		auto desc = ResDesc::Tex2D(Image{ output_size.x, output_size.y, nullptr, OutputFormat }, 1U, EUsage::UnorderedAccess)
			.def_state(D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE);
		data.m_output = CreateRayTracingResource(rdr, cmd_list, upload, desc, "RT-DiagnosticOutput");
	}

	// Create or resize GPU resources needed for the diagnostic pass.
	bool RayTracingDiagnostic::Prepare(Renderer& rdr, GfxCmdList& cmd_list, GpuUploadBuffer& upload, iv2 output_size, DXGI_FORMAT present_format)
	{
		if (output_size.x <= 0 || output_size.y <= 0 || present_format == DXGI_FORMAT_UNKNOWN)
			return false;

		if (m_data == nullptr)
			m_data = std::make_unique<Data>();

		auto& data = *m_data;
		EnsureTraceSignature(rdr, data);
		EnsurePresentSignature(rdr, data);
		EnsureTraceState(rdr, data);
		EnsurePresentPso(rdr, data, present_format);
		EnsureShaderTable(rdr, cmd_list, upload, data);
		EnsureOutput(rdr, cmd_list, upload, data, output_size);
		return true;
	}

	// Record the ray dispatch and presentation commands for the selected screen-space pass.
	void RayTracingDiagnostic::Record(GfxCmdList& cmd_list, Frame& frame, Scene const& scene, RayTracingScene const& ray_tracing_scene, ERayTracingScreenPass pass, RayTracingReflectionBuffer const* reflections)
	{
		if (m_data == nullptr || m_data->m_output == nullptr || !ray_tracing_scene.Built())
			return;

		auto& data = *m_data;
		D3DPtr<ID3D12GraphicsCommandList4> dxr_cmd_list;
		Check(cmd_list.get()->QueryInterface(__uuidof(ID3D12GraphicsCommandList4), (void**)dxr_cmd_list.address_of()));

		auto const output_size = data.m_output_size;
		auto const output = data.m_output.get();
		auto& kbuffer = scene.wnd().m_alpha_kbuffer;
		auto const use_reflections = pass == ERayTracingScreenPass::Reflections || pass == ERayTracingScreenPass::ReflectionsAndCaustics;
		auto const use_kbuffer_base = pass == ERayTracingScreenPass::Reflections || pass == ERayTracingScreenPass::Caustics || pass == ERayTracingScreenPass::ReflectionsAndCaustics;

		// K-buffer-integrated RT modes read and write the resolved opaque base. The caller must schedule these in the
		// post-resolve/pre-alpha stage so the normal K-buffer alpha resolve still owns final transparent compositing.
		auto const input = use_kbuffer_base
			? (kbuffer.m_opaque_colour_1x != nullptr ? const_cast<ID3D12Resource*>(kbuffer.m_opaque_colour_1x->m_res.get()) : nullptr)
			: const_cast<ID3D12Resource*>(frame.bb_post().m_render_target.get());
		auto const target = input;
		auto const target_rtv = use_kbuffer_base
			? (kbuffer.m_opaque_colour_1x != nullptr ? kbuffer.m_opaque_colour_1x->m_rtv.m_cpu : D3D12_CPU_DESCRIPTOR_HANDLE{})
			: frame.bb_post().m_rtv;
		auto const depth = const_cast<ID3D12Resource*>(frame.bb_main().m_depth_stencil.get());
		auto const reflection_attrs = reflections != nullptr ? reflections->Attributes() : nullptr;
		auto const alpha_colour = kbuffer.m_alpha_colour != nullptr ? const_cast<ID3D12Resource*>(kbuffer.m_alpha_colour->m_res.get()) : nullptr;
		auto const alpha_depth = kbuffer.m_alpha_depth != nullptr ? const_cast<ID3D12Resource*>(kbuffer.m_alpha_depth->m_res.get()) : nullptr;
		auto const alpha_rt_attrs = kbuffer.m_alpha_rt_attrs != nullptr ? const_cast<ID3D12Resource*>(kbuffer.m_alpha_rt_attrs->m_res.get()) : nullptr;
		auto const materials = ray_tracing_scene.MaterialBuffer();
		auto const shading_vertices = ray_tracing_scene.ShadingVertexBuffer();
		auto const shading_indices16 = ray_tracing_scene.ShadingIndex16Buffer();
		auto const shading_indices32 = ray_tracing_scene.ShadingIndex32Buffer();
		auto const shading_geometry = ray_tracing_scene.ShadingGeometryBuffer();
		auto const shading_texcoords = ray_tracing_scene.ShadingTexCoordBuffer();
		auto const material_textures = ray_tracing_scene.MaterialTextures();
		auto const material_samplers = ray_tracing_scene.MaterialSamplers();
		auto const tlas = ray_tracing_scene.AccelerationStructure();
		if (input == nullptr || target == nullptr)
			return;
		if ((pass == ERayTracingScreenPass::HardShadows || pass == ERayTracingScreenPass::Caustics) && depth == nullptr)
			return;
		if (use_reflections && (depth == nullptr || reflections == nullptr || !*reflections))
			return;

		auto const use_alpha_reflections = use_reflections && alpha_colour != nullptr && alpha_depth != nullptr;
		if (use_alpha_reflections && alpha_rt_attrs == nullptr)
			throw std::logic_error("The view was not prepared for this scene's transparent reflections");

		// Dispatch rays into an intermediate UAV. The fullscreen present pass that follows keeps the UAV format independent of the swap-chain format.
		{
			BarrierBatch barriers(cmd_list);
			barriers.Transition(input, D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
			if (depth != nullptr)
				barriers.Transition(depth, D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
			if (reflection_attrs != nullptr)
				barriers.Transition(reflection_attrs, D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
			if (alpha_rt_attrs != nullptr)
				barriers.Transition(alpha_rt_attrs, D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
			if (use_alpha_reflections)
			{
				barriers.Transition(alpha_colour, D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
				barriers.Transition(alpha_depth, D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
			}
			if (materials != nullptr)
				barriers.Transition(materials, D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
			if (shading_vertices != nullptr)
				barriers.Transition(shading_vertices, D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
			if (shading_indices16 != nullptr)
				barriers.Transition(shading_indices16, D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
			if (shading_indices32 != nullptr)
				barriers.Transition(shading_indices32, D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
			if (shading_geometry != nullptr)
				barriers.Transition(shading_geometry, D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
			if (shading_texcoords != nullptr)
				barriers.Transition(shading_texcoords, D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
			for (auto const& texture : material_textures)
			{
				if (texture != nullptr)
					barriers.Transition(texture->m_res.get(), D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
			}
			barriers.Transition(output, D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
			barriers.Commit();

			// Sample the raster target through its sRGB view so the DXR shader receives linear colour values.
			auto input_desc = input->GetDesc();
			auto input_srv_desc = D3D12_SHADER_RESOURCE_VIEW_DESC{
				.Format = ::pr::compute::ToSRGB(input_desc.Format),
				.ViewDimension = D3D12_SRV_DIMENSION_TEXTURE2D,
				.Shader4ComponentMapping = D3D12_DEFAULT_SHADER_4_COMPONENT_MAPPING,
				.Texture2D = {
					.MostDetailedMip = 0U,
					.MipLevels = 1U,
					.PlaneSlice = 0U,
					.ResourceMinLODClamp = 0.0f,
				},
			};
			auto input_srv = scene.wnd().m_heap_view.Add(input, input_srv_desc);
			auto depth_srv = frame.bb_main().m_depth_srv
				? scene.wnd().m_heap_view.Add(frame.bb_main().m_depth_srv)
				: scene.wnd().m_heap_view.Add(nullptr, D3D12_SHADER_RESOURCE_VIEW_DESC{
					.Format = DXGI_FORMAT_R32_FLOAT,
					.ViewDimension = D3D12_SRV_DIMENSION_TEXTURE2DMS,
					.Shader4ComponentMapping = D3D12_DEFAULT_SHADER_4_COMPONENT_MAPPING,
				});
			auto reflection_attrs_srv = reflections != nullptr && *reflections
				? scene.wnd().m_heap_view.Add(reflections->SRV())
				: scene.wnd().m_heap_view.Add(nullptr, D3D12_SHADER_RESOURCE_VIEW_DESC{
					.Format = RayTracingReflectionAttributeFormat,
					.ViewDimension = D3D12_SRV_DIMENSION_TEXTURE2DMS,
					.Shader4ComponentMapping = D3D12_DEFAULT_SHADER_4_COMPONENT_MAPPING,
				});
			auto alpha_rt_attrs_srv = kbuffer.m_alpha_rt_attrs != nullptr
				? scene.wnd().m_heap_view.Add(kbuffer.m_alpha_rt_attrs->m_srv)
				: scene.wnd().m_heap_view.Add(nullptr, D3D12_SHADER_RESOURCE_VIEW_DESC{
					.Format = DXGI_FORMAT_R32G32B32A32_UINT,
					.ViewDimension = D3D12_SRV_DIMENSION_TEXTURE2D,
					.Shader4ComponentMapping = D3D12_DEFAULT_SHADER_4_COMPONENT_MAPPING,
					.Texture2D = {
						.MostDetailedMip = 0U,
						.MipLevels = 1U,
						.PlaneSlice = 0U,
						.ResourceMinLODClamp = 0.0f,
					},
				});
			auto materials_srv = scene.wnd().m_heap_view.Add(materials, D3D12_SHADER_RESOURCE_VIEW_DESC{
				.Format = DXGI_FORMAT_UNKNOWN,
				.ViewDimension = D3D12_SRV_DIMENSION_BUFFER,
				.Shader4ComponentMapping = D3D12_DEFAULT_SHADER_4_COMPONENT_MAPPING,
				.Buffer = {
					.FirstElement = 0,
					.NumElements = s_cast<UINT>(std::max(ray_tracing_scene.MaterialCount(), 1)),
					.StructureByteStride = sizeof(shaders::rt::RayTracingMaterial),
					.Flags = D3D12_BUFFER_SRV_FLAG_NONE,
				},
			});
			auto shading_vertices_srv = scene.wnd().m_heap_view.Add(shading_vertices, D3D12_SHADER_RESOURCE_VIEW_DESC{
				.Format = DXGI_FORMAT_UNKNOWN,
				.ViewDimension = D3D12_SRV_DIMENSION_BUFFER,
				.Shader4ComponentMapping = D3D12_DEFAULT_SHADER_4_COMPONENT_MAPPING,
				.Buffer = {
					.FirstElement = 0,
					.NumElements = s_cast<UINT>(std::max(ray_tracing_scene.ShadingVertexCount(), 1)),
					.StructureByteStride = sizeof(shaders::rt::RayTracingVertex),
					.Flags = D3D12_BUFFER_SRV_FLAG_NONE,
				},
			});
			auto shading_indices16_srv = scene.wnd().m_heap_view.Add(shading_indices16, D3D12_SHADER_RESOURCE_VIEW_DESC{
				.Format = DXGI_FORMAT_R16_UINT,
				.ViewDimension = D3D12_SRV_DIMENSION_BUFFER,
				.Shader4ComponentMapping = D3D12_DEFAULT_SHADER_4_COMPONENT_MAPPING,
				.Buffer = {
					.FirstElement = 0,
					.NumElements = s_cast<UINT>(std::max(ray_tracing_scene.ShadingIndex16Count(), 1)),
					.StructureByteStride = 0,
					.Flags = D3D12_BUFFER_SRV_FLAG_NONE,
				},
			});
			auto shading_indices32_srv = scene.wnd().m_heap_view.Add(shading_indices32, D3D12_SHADER_RESOURCE_VIEW_DESC{
				.Format = DXGI_FORMAT_R32_UINT,
				.ViewDimension = D3D12_SRV_DIMENSION_BUFFER,
				.Shader4ComponentMapping = D3D12_DEFAULT_SHADER_4_COMPONENT_MAPPING,
				.Buffer = {
					.FirstElement = 0,
					.NumElements = s_cast<UINT>(std::max(ray_tracing_scene.ShadingIndex32Count(), 1)),
					.StructureByteStride = 0,
					.Flags = D3D12_BUFFER_SRV_FLAG_NONE,
				},
			});
			auto shading_geometry_srv = scene.wnd().m_heap_view.Add(shading_geometry, D3D12_SHADER_RESOURCE_VIEW_DESC{
				.Format = DXGI_FORMAT_UNKNOWN,
				.ViewDimension = D3D12_SRV_DIMENSION_BUFFER,
				.Shader4ComponentMapping = D3D12_DEFAULT_SHADER_4_COMPONENT_MAPPING,
				.Buffer = {
					.FirstElement = 0,
					.NumElements = s_cast<UINT>(std::max(ray_tracing_scene.ShadingGeometryCount(), 1)),
					.StructureByteStride = sizeof(shaders::rt::RayTracingGeometry),
					.Flags = D3D12_BUFFER_SRV_FLAG_NONE,
				},
			});
			auto shading_texcoords_srv = scene.wnd().m_heap_view.Add(shading_texcoords, D3D12_SHADER_RESOURCE_VIEW_DESC{
				.Format = DXGI_FORMAT_UNKNOWN,
				.ViewDimension = D3D12_SRV_DIMENSION_BUFFER,
				.Shader4ComponentMapping = D3D12_DEFAULT_SHADER_4_COMPONENT_MAPPING,
				.Buffer = {
					.FirstElement = 0,
					.NumElements = s_cast<UINT>(std::max(ray_tracing_scene.ShadingTexCoordCount(), 1)),
					.StructureByteStride = sizeof(v2),
					.Flags = D3D12_BUFFER_SRV_FLAG_NONE,
				},
			});
			vector<Descriptor, 16> material_texture_descriptors;
			for (auto const& texture : material_textures)
			{
				if (texture != nullptr)
					material_texture_descriptors.push_back(texture->m_srv);
			}
			if (material_texture_descriptors.empty())
				material_texture_descriptors.push_back(scene.wnd().rdr().store().StockTexture(EStockTexture::White)->m_srv);

			auto material_textures_srv = scene.wnd().m_heap_view.Add(material_texture_descriptors);

			// Material records index the slot samplers in table order, so every entry keeps its position. Slots without a sampler use the stock linear/wrap sampler.
			auto const default_sampler = scene.wnd().rdr().store().StockSampler(EStockSampler::LinearWrap);
			vector<Descriptor, 16> material_sampler_descriptors;
			for (auto const& sampler : material_samplers)
				material_sampler_descriptors.push_back(sampler != nullptr ? sampler->m_samp : default_sampler->m_samp);

			if (material_sampler_descriptors.empty())
				material_sampler_descriptors.push_back(default_sampler->m_samp);

			auto material_samplers_table = scene.wnd().m_heap_samp.Add(material_sampler_descriptors);
			auto uav_desc = D3D12_UNORDERED_ACCESS_VIEW_DESC{
				.Format = OutputFormat,
				.ViewDimension = D3D12_UAV_DIMENSION_TEXTURE2D,
				.Texture2D = {
					.MipSlice = 0U,
					.PlaneSlice = 0U,
				},
			};
			auto output_uav = scene.wnd().m_heap_view.Add(output, uav_desc);
			auto alpha_colour_uav = kbuffer.m_alpha_colour != nullptr
				? scene.wnd().m_heap_view.Add(kbuffer.m_alpha_colour->m_uav)
				: scene.wnd().m_heap_view.Add(nullptr, D3D12_UNORDERED_ACCESS_VIEW_DESC{
					.Format = DXGI_FORMAT_R32G32B32A32_UINT,
					.ViewDimension = D3D12_UAV_DIMENSION_TEXTURE2D,
					.Texture2D = {
						.MipSlice = 0U,
						.PlaneSlice = 0U,
					},
				});
			auto alpha_depth_uav = kbuffer.m_alpha_depth != nullptr
				? scene.wnd().m_heap_view.Add(kbuffer.m_alpha_depth->m_uav)
				: scene.wnd().m_heap_view.Add(nullptr, D3D12_UNORDERED_ACCESS_VIEW_DESC{
					.Format = DXGI_FORMAT_R32G32B32A32_UINT,
					.ViewDimension = D3D12_UAV_DIMENSION_TEXTURE2D,
					.Texture2D = {
						.MipSlice = 0U,
						.PlaneSlice = 0U,
					},
				});

			auto cb = shaders::rt::CBufFrame{};
			SetViewConstants(cb.cam, scene.m_cam);
			cb.s2w = Invert(cb.cam.w2s);
			SetLightingConstants(cb, scene);

			// Hard shadows and caustics trace toward a single directional light. Use the first directional light, if any.
			auto lights = scene.ResolvedLights();
			auto key_light = std::find_if(lights.begin(), lights.end(), [](Light const& light) { return light.m_type == ELight::Directional; });
			cb.light_info.y = key_light != lights.end() ? s_cast<int>(key_light - lights.begin()) : -1;

			cb.camera = v4(
				s_cast<float>(scene.m_cam.Aspect()),
				s_cast<float>(scene.m_cam.FovY()),
				s_cast<float>(scene.m_cam.FocusDist()),
				scene.m_cam.Orthographic() ? 1.0f : 0.0f);
			cb.clip = v4(
				s_cast<float>(scene.m_cam.Near(false)),
				s_cast<float>(scene.m_cam.Far(false)),
				scene.m_cam.LensShift().x,
				scene.m_cam.LensShift().y);
			cb.shadow = v4(0.55f, 0.01f, 0.0f, 0.0f);
			cb.reflection = v4(1.0f, 0.01f, s_cast<float>(scene.RayTracingProperties().m_max_reflection_bounces), 0.01f);
			cb.caustic = v4(2.0f, 0.01f, 3.5f, 0.35f);
			cb.options = iv4(
				pass == ERayTracingScreenPass::Diagnostic ? shaders::rt::RayTracingMode_Diagnostic :
				pass == ERayTracingScreenPass::HardShadows ? shaders::rt::RayTracingMode_HardShadows :
				pass == ERayTracingScreenPass::Reflections ? shaders::rt::RayTracingMode_Reflections :
				pass == ERayTracingScreenPass::Caustics ? shaders::rt::RayTracingMode_Caustics :
				pass == ERayTracingScreenPass::ReflectionsAndCaustics ? shaders::rt::RayTracingMode_ReflectionsAndCaustics :
				throw std::runtime_error("Unknown ray tracing screen pass"),
				ray_tracing_scene.MaterialCount(),
				ray_tracing_scene.ShadingGeometryCount(),
				use_alpha_reflections ? shaders::rt::RayTracingOption_AlphaReflections : 0);

			cmd_list.SetComputeRootSignature(data.m_trace_signature.get());
			cmd_list.SetComputeRootConstantBufferView(ETraceRootParam::CBufFrame, frame.m_upload.Add(cb, D3D12_CONSTANT_BUFFER_DATA_PLACEMENT_ALIGNMENT, false));
			cmd_list.SetComputeRootShaderResourceView(ETraceRootParam::Scene, tlas);
			cmd_list.SetComputeRootDescriptorTable(ETraceRootParam::InputColour, input_srv);
			cmd_list.SetComputeRootDescriptorTable(ETraceRootParam::Depth, depth_srv);
			cmd_list.SetComputeRootDescriptorTable(ETraceRootParam::ReflectionAttrs, reflection_attrs_srv);
			cmd_list.SetComputeRootDescriptorTable(ETraceRootParam::AlphaRtAttrs, alpha_rt_attrs_srv);
			cmd_list.SetComputeRootDescriptorTable(ETraceRootParam::Materials, materials_srv);
			cmd_list.SetComputeRootDescriptorTable(ETraceRootParam::ShadingVertices, shading_vertices_srv);
			cmd_list.SetComputeRootDescriptorTable(ETraceRootParam::ShadingIndices16, shading_indices16_srv);
			cmd_list.SetComputeRootDescriptorTable(ETraceRootParam::ShadingIndices32, shading_indices32_srv);
			cmd_list.SetComputeRootDescriptorTable(ETraceRootParam::ShadingGeometry, shading_geometry_srv);
			cmd_list.SetComputeRootDescriptorTable(ETraceRootParam::MaterialTextures, material_textures_srv);
			cmd_list.SetComputeRootDescriptorTable(ETraceRootParam::Output, output_uav);
			cmd_list.SetComputeRootDescriptorTable(ETraceRootParam::AlphaColour, alpha_colour_uav);
			cmd_list.SetComputeRootDescriptorTable(ETraceRootParam::AlphaDepth, alpha_depth_uav);
			cmd_list.SetComputeRootShaderResourceView(ETraceRootParam::Lights, UploadLights(frame.m_upload, scene));
			cmd_list.SetComputeRootDescriptorTable(ETraceRootParam::ShadingTexCoords, shading_texcoords_srv);
			cmd_list.SetComputeRootDescriptorTable(ETraceRootParam::MaterialSamplers, material_samplers_table);
			dxr_cmd_list->SetPipelineState1(data.m_trace_state.get());

			auto dispatch_desc = data.m_dispatch_desc;
			dispatch_desc.Width = s_cast<UINT>(output_size.x);
			dispatch_desc.Height = s_cast<UINT>(output_size.y);
			dispatch_desc.Depth = 1U;
			dxr_cmd_list->DispatchRays(&dispatch_desc);
		}

		// Composite the ray traced result into the selected resolved target using a fullscreen draw.
		{
			BarrierBatch barriers(cmd_list);
			barriers.UAV(output);
			if (use_alpha_reflections)
			{
				barriers.UAV(alpha_colour);
				barriers.Transition(alpha_colour, D3D12_RESOURCE_STATE_ALL_SHADER_RESOURCE);
				barriers.Transition(alpha_depth, D3D12_RESOURCE_STATE_ALL_SHADER_RESOURCE);
			}
			for (auto const& texture : material_textures)
			{
				if (texture != nullptr)
					barriers.Transition(texture->m_res.get(), D3D12_RESOURCE_STATE_ALL_SHADER_RESOURCE);
			}
			barriers.Transition(output, D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE);
			barriers.Transition(target, D3D12_RESOURCE_STATE_RENDER_TARGET);
			if (depth != nullptr)
				barriers.Transition(depth, D3D12_RESOURCE_STATE_DEPTH_WRITE);
			barriers.Commit();

			auto srv_desc = D3D12_SHADER_RESOURCE_VIEW_DESC{
				.Format = OutputFormat,
				.ViewDimension = D3D12_SRV_DIMENSION_TEXTURE2D,
				.Shader4ComponentMapping = D3D12_DEFAULT_SHADER_4_COMPONENT_MAPPING,
				.Texture2D = {
					.MostDetailedMip = 0U,
					.MipLevels = 1U,
					.PlaneSlice = 0U,
					.ResourceMinLODClamp = 0.0f,
				},
			};
			auto output_srv = scene.wnd().m_heap_view.Add(output, srv_desc);
			auto viewport = Viewport(output_size);

			cmd_list.SetGraphicsRootSignature(data.m_present_signature.get());
			cmd_list.SetGraphicsRootDescriptorTable(EPresentRootParam::Output, output_srv);
			cmd_list.SetPipelineState(data.m_present_pso.get());
			cmd_list.RSSetViewports({ &viewport, 1 });
			cmd_list.RSSetScissorRects(viewport.m_clip);
			cmd_list.OMSetRenderTargets({ &target_rtv, 1 }, false, nullptr);
			cmd_list.IASetPrimitiveTopology(ETopo::TriList);
			cmd_list.DrawInstanced(3, 1, 0, 0);

			if (use_kbuffer_base)
			{
				BarrierBatch bb(cmd_list);
				bb.Transition(target, D3D12_RESOURCE_STATE_ALL_SHADER_RESOURCE);
				bb.Commit();
			}
		}
	}
}
