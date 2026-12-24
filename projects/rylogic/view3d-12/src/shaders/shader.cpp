//*********************************************
// View 3d
//  Copyright (c) Rylogic Ltd 2022
//*********************************************
#include "pr/view3d-12/shaders/shader.h"
#include "pr/view3d-12/shaders/shader_forward.h"
#include "pr/view3d-12/shaders/shader_procedural.h"
#include "pr/view3d-12/shaders/shader_ray_cast.h"
#include "pr/view3d-12/shaders/shader_smap.h"
#include "pr/view3d-12/resource/resource_factory.h"
#include "pr/view3d-12/resource/resource_store.h"
#include "pr/view3d-12/texture/texture_2d.h"
#include "pr/view3d-12/scene/scene.h"
#include "pr/view3d-12/main/window.h"
#include "view3d-12/src/shaders/common.h"

namespace pr::rdr12
{
	Shader::Shader(Renderer& rdr)
		: RefCounted<Shader>()
		, m_rdr(&rdr)
		, m_code()
		, m_pixel_family()
		, m_signature()
		, m_owned_code()
	{
	}

	// True if this shader replaces the stock forward pixel shaders.
	bool Shader::HasPixelFamily() const
	{
		return m_pixel_family.m_replaces != nullptr;
	}

	// Renderer access
	Renderer const& Shader::rdr() const
	{
		return *m_rdr;
	}
	Renderer& Shader::rdr()
	{
		return *m_rdr;
	}

	// Sort id for the shader
	SortKeyId Shader::SortId() const
	{
		// Hash all of the ByteCode pointers together for the sort id.
		return SortKeyId(hash::HashBytes32(&m_code, &m_code + 1) % SortKey::MaxShaderId);
	}

	// Release the pipelines that refer to memory this shader owns, before that memory can be reused
	Shader::~Shader()
	{
		// Shaders without owned memory are skipped, because no pipeline can refer to memory they own
		if (m_owned_code.empty() && m_signature == nullptr)
			return;

		std::vector<void const*> bytecode;
		bytecode.reserve(m_owned_code.size());
		for (auto const& code : m_owned_code)
			bytecode.push_back(code.data());

		rdr().PipeStates().Forget(m_signature.get(), bytecode);
	}

	// Keep 'code' for the lifetime of this shader and return a reference to it
	ShaderCode::ByteCode Shader::OwnByteCode(std::vector<BYTE> code)
	{
		// Moving the vector into the list keeps its data address, so earlier references stay valid when the list grows
		auto& owned = m_owned_code.emplace_back(std::move(code));
		return ShaderCode::ByteCode(std::span<BYTE const>(owned));
	}

	// Ref counting clean up function
	void Shader::RefCountZero(RefCounted<Shader>* doomed)
	{
		auto shdr = static_cast<Shader*>(doomed);
		shdr->rdr().DeferRelease(shdr->m_signature);
		shdr->Delete();
	}
	void Shader::Delete()
	{
		::pr::compute::Delete<Shader>(this);
	}

	// Create a procedural shader by copying all caller-owned data.
	ProceduralShader::ProceduralShader(Renderer& rdr, ERenderStep rdr_step, std::span<BYTE const> vs_bytecode, std::span<std::span<BYTE const> const> pixel_family, ForwardPixelFamily const& replaces, std::span<std::byte const> constants, D3DPtr<ID3D12Resource> buffer, std::string_view name)
		:Shader(rdr)
		,m_rdr_step(rdr_step)
		,m_constants()
		,m_buffers{buffer}
		,m_textures()
		,m_null_texture()
		,m_constants_gpu()
		,m_constants_reuse_id()
		,m_writer()
		,m_dispatch_cs()
		,m_dispatch_sig()
		,m_dispatch_pso()
		,m_name(name)
	{
		// A pixel family needs every required slot. The weighted transparency slot is optional, so a family may omit it or leave it empty.
		// Only the forward step has pixel shaders to replace.
		auto const required_slots = static_cast<size_t>(EForwardPixelSlot::AlphaWeighted);
		if (!pixel_family.empty() && pixel_family.size() != required_slots && pixel_family.size() != ForwardPixelFamily::SlotCount)
			throw std::invalid_argument("A procedural pixel family must contain one pixel shader per forward pixel slot, with the weighted slot optional");
		for (size_t i = 0; i != std::min(pixel_family.size(), required_slots); ++i)
		{
			// Required slots cannot be empty.
			if (pixel_family[i].empty())
				throw std::invalid_argument("A procedural pixel family is missing a required pixel shader");
		}
		if (!pixel_family.empty() && rdr_step != ERenderStep::RenderForward)
			throw std::invalid_argument("Procedural pixel shaders are only supported for the forward render step");
		if (vs_bytecode.empty() && pixel_family.empty())
			throw std::invalid_argument("A procedural shader must replace the vertex shader, the forward pixel shaders, or both");
		if (&replaces != &shader_code::forward_family && &replaces != &shader_code::forward_pbr_family && &replaces != &shader_code::forward_detail_family)
			throw std::invalid_argument("A procedural pixel family must replace a stock forward pixel family");

		// Own copies of the bytecode referenced by the pipeline state. An empty vertex stage leaves the stock vertex shader in place.
		std::copy(constants.begin(), constants.end(), m_constants.begin());
		if (!vs_bytecode.empty())
			m_code.VS = OwnByteCode({ vs_bytecode.begin(), vs_bytecode.end() });
		if (!pixel_family.empty())
			m_pixel_family.m_replaces = &replaces;

		for (size_t i = 0; i != pixel_family.size(); ++i)
		{
			// The family is selected per sub-pass when the pipeline is built, so it is not stored in 'm_code.PS'. Empty optional slots stay empty.
			if (pixel_family[i].empty())
				continue;

			m_pixel_family.m_code[i] = OwnByteCode({ pixel_family[i].begin(), pixel_family[i].end() });
		}

		// Pixel shaders may declare the whole texture table, so empty slots need a valid view that reads zero.
		if (!pixel_family.empty())
		{
			ResourceStore::Access store(rdr);
			auto null_desc = D3D12_SHADER_RESOURCE_VIEW_DESC{
				.Format = DXGI_FORMAT_R8G8B8A8_UNORM,
				.ViewDimension = D3D12_SRV_DIMENSION_TEXTURE2D,
				.Shader4ComponentMapping = D3D12_DEFAULT_SHADER_4_COMPONENT_MAPPING,
				.Texture2D = { .MostDetailedMip = 0, .MipLevels = 1, .PlaneSlice = 0, .ResourceMinLODClamp = 0 },
			};
			m_null_texture = store.Descriptors().Create(nullptr, null_desc);
		}
	}

	// Release the writer here, where the factory type is complete. Its destructor waits for any queued write to finish.
	ProceduralShader::~ProceduralShader()
	{
		// Return the null texture view to the store. Bound tables hold copies of it, so in-flight frames are not affected.
		if (m_null_texture)
		{
			ResourceStore::Access store(rdr());
			store.Descriptors().Release(m_null_texture);
		}
	}

	// True if this shader replaces the stock vertex shader.
	bool ProceduralShader::HasVertexShader() const
	{
		return static_cast<bool>(m_code.VS);
	}

	// True if this shader's forward pixel family replaces the stock PBR pixel shaders.
	bool ProceduralShader::HasPbrPixelFamily() const
	{
		return m_pixel_family.m_replaces == &shader_code::forward_pbr_family;
	}

	// Replace the copied constants used by later draws.
	void ProceduralShader::Constants(std::span<std::byte const> constants)
	{
		// The fixed-size block is the procedural binding contract, so partial updates are not supported.
		if (constants.size() != ConstantsSize)
			throw std::invalid_argument("Procedural shader constants must be exactly 1024 bytes");

		// Later draws must upload the new values rather than bind the cached copy
		std::copy(constants.begin(), constants.end(), m_constants.begin());
		m_constants_reuse_id = 0;
	}

	// Replace the buffer bound at 'slot' by later draws.
	void ProceduralShader::Buffer(int slot, D3DPtr<ID3D12Resource> buffer)
	{
		// Callers may rebind the same buffer every frame, which needs no change.
		if (slot < 0 || slot >= BufferSlotCount)
			throw std::invalid_argument("Procedural buffer slot is out of range");
		if (m_buffers[slot] == buffer)
			return;

		// Frames already recorded may still read the old buffer, so its release waits for them.
		rdr().DeferRelease(m_buffers[slot]);
		m_buffers[slot] = buffer;

		// Record the resting state so that graphics-queue updates transition from, and back to, the state that draws expect.
		if (buffer != nullptr)
			::pr::compute::DefaultResState(buffer.get(), D3D12_RESOURCE_STATE_ALL_SHADER_RESOURCE);
	}

	// Return the buffer bound at 'slot'.
	D3DPtr<ID3D12Resource> const& ProceduralShader::Buffer(int slot) const
	{
		// Slots outside the fixed range do not exist.
		if (slot < 0 || slot >= BufferSlotCount)
			throw std::invalid_argument("Procedural buffer slot is out of range");

		return m_buffers[slot];
	}

	// Replace the texture bound at 'slot' by later draws.
	void ProceduralShader::Texture(int slot, Texture2DPtr texture)
	{
		// Only pixel shaders read the texture table, and slots outside the fixed range do not exist.
		if (slot < 0 || slot >= TextureSlotCount)
			throw std::invalid_argument("Procedural texture slot is out of range");
		if (!HasPixelFamily())
			throw std::invalid_argument("Only procedural shaders with a forward pixel family have texture slots");

		// Bound tables hold copies of the texture's view, and the texture defers the release of its resource, so in-flight frames stay valid.
		m_textures[slot] = texture;
	}

	// Return the texture bound at 'slot'.
	Texture2DPtr const& ProceduralShader::Texture(int slot) const
	{
		// Slots outside the fixed range do not exist.
		if (slot < 0 || slot >= TextureSlotCount)
			throw std::invalid_argument("Procedural texture slot is out of range");

		return m_textures[slot];
	}

	// Overwrite part of the slot 0 buffer for later frames.
	void ProceduralShader::BufferWrite(size_t offset, std::span<std::byte const> data)
	{
		// Shaders read the buffer in 4-byte words, and a write must stay inside it.
		auto* buffer = m_buffers[0].get();
		if (buffer == nullptr)
			throw std::invalid_argument("Procedural shader has no buffer to write");
		auto const buffer_size = s_cast<size_t>(buffer->GetDesc().Width);
		if (offset % 4 != 0 || data.size() % 4 != 0 || data.empty() || offset > buffer_size || data.size() > buffer_size - offset)
			throw std::invalid_argument("Procedural shader buffer writes must be non-empty 4-byte aligned ranges within the buffer");

		// Queue on the graphics queue, so the copy is ordered after the frames that read the old values and before the frames that read the new ones.
		if (m_writer == nullptr)
			m_writer = std::make_unique<ResourceFactory>(rdr(), EResourceFactoryLifetime::Retained);

		::pr::compute::UpdateSubresourceScope map(m_writer->CmdList(), m_writer->UploadBuffer(), buffer, 4, s_cast<int>(offset), s_cast<int>(data.size()));
		std::memcpy(map.ptr<std::byte>(), data.data(), data.size());
		map.Commit(::pr::compute::EFinalState::Restore);
		m_writer->FlushToGpu(EGpuFlush::Async);
	}

	// Run caller compute over the slot 0 buffer for later frames.
	void ProceduralShader::BufferDispatch(std::span<BYTE const> cs_bytecode, std::span<std::byte const> constants, iv3 groups)
	{
		// Validate the dispatch contract before recording GPU work.
		auto* buffer = m_buffers[0].get();
		if (buffer == nullptr)
			throw std::invalid_argument("Procedural shader has no buffer to dispatch over");
		if (!AllSet(buffer->GetDesc().Flags, D3D12_RESOURCE_FLAG_ALLOW_UNORDERED_ACCESS))
			throw std::invalid_argument("Procedural buffer dispatch requires a buffer that allows unordered access");
		if (cs_bytecode.empty())
			throw std::invalid_argument("Procedural buffer dispatch requires compute bytecode");
		if (constants.empty() || constants.size() > D3D12_REQ_CONSTANT_BUFFER_ELEMENT_COUNT * 16ULL)
			throw std::invalid_argument("Procedural buffer dispatch constants must contain 1 to 65536 bytes");
		for (int i = 0; i != 3; ++i)
		{
			// Each dimension must be a positive count within the D3D12 limit.
			if (groups[i] <= 0 || groups[i] > D3D12_CS_DISPATCH_MAX_THREAD_GROUPS_PER_DIMENSION)
				throw std::invalid_argument("Procedural buffer dispatch thread-group counts are invalid");
		}

		// Rebuild the pipeline only when the bytecode changes. Queued dispatches may still reference the old pipeline, so its release is deferred.
		if (!std::ranges::equal(cs_bytecode, m_dispatch_cs))
		{
			rdr().DeferRelease(m_dispatch_pso);
			rdr().DeferRelease(m_dispatch_sig);
			m_dispatch_cs.assign(cs_bytecode.begin(), cs_bytecode.end());
			m_dispatch_sig = ::pr::compute::RootSig(::pr::compute::ERootSigFlags::ComputeOnly)
				.CBuf(hlsl::ECBufReg::b0)
				.UAV(hlsl::EUAVReg::u0)
				.Create(rdr().d3d(), "Procedural buffer dispatch root signature");
			m_dispatch_pso = ::pr::compute::ComputePSO(m_dispatch_sig.get(), std::span<BYTE const>(m_dispatch_cs)).Create(rdr().d3d(), "Procedural buffer dispatch pipeline");
		}

		// Queue on the graphics queue, so the dispatch is ordered after the frames that read the old values and before the frames that read the new ones.
		if (m_writer == nullptr)
			m_writer = std::make_unique<ResourceFactory>(rdr(), EResourceFactoryLifetime::Retained);

		auto cbuf = m_writer->UploadBuffer().Alloc(s_cast<int>(constants.size()), D3D12_CONSTANT_BUFFER_DATA_PLACEMENT_ALIGNMENT);
		std::memcpy(cbuf.m_mem + cbuf.m_ofs, constants.data(), constants.size());

		// Expose the buffer for writing, dispatch, then return it to the state that draws read it in. The transition back also orders the writes before later reads.
		auto& cmd_list = m_writer->CmdList();
		{
			// The profiling region must close before the flush closes the command list.
			auto pix_dispatch = ::pr::compute::pix::EventScope<ID3D12GraphicsCommandList>(cmd_list.get(), 0xFF5AC8A0, "View3D::ProceduralDispatch %s", m_name.c_str());
			::pr::compute::BarrierBatch barriers(cmd_list);
			barriers.Transition(buffer, D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
			barriers.Commit();
			cmd_list.SetPipelineState(m_dispatch_pso.get());
			cmd_list.SetComputeRootSignature(m_dispatch_sig.get());
			cmd_list.SetComputeRootConstantBufferView(0, cbuf);
			cmd_list.SetComputeRootUnorderedAccessView(1, buffer);
			cmd_list.Dispatch(groups);
			barriers.Transition(buffer, D3D12_RESOURCE_STATE_ALL_SHADER_RESOURCE);
			barriers.Commit();
		}
		m_writer->FlushToGpu(EGpuFlush::Async);
	}

	// Bind the copied constants and optional buffers through the render-step-specific reserved root slots.
	void ProceduralShader::SetupElement(ID3D12GraphicsCommandList* cmd_list, GpuUploadBuffer& upload, Scene const& scene, CameraTransforms const&, DrawListElement const*)
	{
		// Upload the current constants once per upload buffer reuse window. Draws in the same window bind the same copy, which avoids copying and
		// hashing 1 KB for every draw.
		if (m_constants_reuse_id != upload.ReuseId())
		{
			m_constants_gpu = upload.Add(m_constants, D3D12_CONSTANT_BUFFER_DATA_PLACEMENT_ALIGNMENT, false).VirtualAddress();
			m_constants_reuse_id = upload.ReuseId();
		}
		auto gpu_address = m_constants_gpu;
		auto Bind = [&](UINT cbuf_slot, std::array<UINT, BufferSlotCount> const& buffer_slots)
		{
			// Empty buffer slots stay unbound, because shaders must not declare a slot without a buffer.
			cmd_list->SetGraphicsRootConstantBufferView(cbuf_slot, gpu_address);
			for (int i = 0; i != BufferSlotCount; ++i)
			{
				// Bind each populated slot to its reserved root parameter.
				if (m_buffers[i] != nullptr)
					cmd_list->SetGraphicsRootShaderResourceView(buffer_slots[i], m_buffers[i]->GetGPUVirtualAddress());
			}
		};
		switch (m_rdr_step)
		{
			case ERenderStep::RenderForward:
			{
				using shaders::fwd::ERootParam;
				Bind(static_cast<UINT>(ERootParam::CBufProcedural), { static_cast<UINT>(ERootParam::ProceduralBuffer0), static_cast<UINT>(ERootParam::ProceduralBuffer1) });

				// Pixel families may read any texture slot, so the whole table is bound with null views in the empty slots
				if (HasPixelFamily())
				{
					auto srvs = std::array<Descriptor, TextureSlotCount>{};
					for (int i = 0; i != TextureSlotCount; ++i)
					{
						// Each slot uses its texture's view, or the null view when empty
						srvs[i] = m_textures[i] != nullptr ? m_textures[i]->m_srv : m_null_texture;
					}
					cmd_list->SetGraphicsRootDescriptorTable(static_cast<UINT>(ERootParam::ProceduralTextures), scene.wnd().m_heap_view.Add(srvs));
				}
				return;
			}
			case ERenderStep::RayCast:
			{
				using shaders::ray_cast::ERootParam;
				Bind(static_cast<UINT>(ERootParam::CBufProcedural), { static_cast<UINT>(ERootParam::ProceduralBuffer0), static_cast<UINT>(ERootParam::ProceduralBuffer1) });
				return;
			}
			case ERenderStep::ShadowMap:
			{
				using shaders::smap::ERootParam;
				Bind(static_cast<UINT>(ERootParam::CBufProcedural), { static_cast<UINT>(ERootParam::ProceduralBuffer0), static_cast<UINT>(ERootParam::ProceduralBuffer1) });
				return;
			}
			default:
			{
				throw std::runtime_error("Unsupported procedural shader render step");
			}
		}
	}

	// Destroy the concrete shader rather than the base subobject.
	void ProceduralShader::Delete()
	{
		// Release copied bytecode and constants with the shader handle. The GPU may still be reading the buffers, or running a queued dispatch, from in-flight work.
		for (auto const& buffer : m_buffers)
			rdr().DeferRelease(buffer);

		rdr().DeferRelease(m_dispatch_pso);
		rdr().DeferRelease(m_dispatch_sig);
		::pr::compute::Delete<ProceduralShader>(this);
	}

	// Compiled shader byte code
	namespace shader_code
	{
		// Not a shader
		ByteCode const none;

		// Forward rendering shaders
		namespace compiled
		{
			#include PR_RDR_SHADER_COMPILED_DIR(forward_vs.h)
			#include PR_RDR_SHADER_COMPILED_DIR(forward_ps.h)
			#include PR_RDR_SHADER_COMPILED_DIR(forward_pbr_ps.h)
			#include PR_RDR_SHADER_COMPILED_DIR(forward_reflection_attrs_ps.h)
			#include PR_RDR_SHADER_COMPILED_DIR(forward_reflection_attrs_pbr_ps.h)
			#include PR_RDR_SHADER_COMPILED_DIR(forward_alpha_collect_ps.h)
			#include PR_RDR_SHADER_COMPILED_DIR(forward_alpha_collect_pbr_ps.h)
			#include PR_RDR_SHADER_COMPILED_DIR(forward_texn_pbr_vs.h)
			#include PR_RDR_SHADER_COMPILED_DIR(forward_population_vs.h)
			#include PR_RDR_SHADER_COMPILED_DIR(forward_texn_population_vs.h)
			#include PR_RDR_SHADER_COMPILED_DIR(forward_skinned_population_vs.h)
			#include PR_RDR_SHADER_COMPILED_DIR(forward_texn_skinned_population_vs.h)
			#include PR_RDR_SHADER_COMPILED_DIR(forward_texn_pbr_ps.h)
			#include PR_RDR_SHADER_COMPILED_DIR(forward_opaque_pbr_ps.h)
			#include PR_RDR_SHADER_COMPILED_DIR(forward_opaque_texn_pbr_ps.h)
			#include PR_RDR_SHADER_COMPILED_DIR(forward_reflection_attrs_texn_pbr_ps.h)
			#include PR_RDR_SHADER_COMPILED_DIR(forward_alpha_collect_texn_pbr_ps.h)
			#include PR_RDR_SHADER_COMPILED_DIR(forward_radial_fade_ps.h)
	        #include PR_RDR_SHADER_COMPILED_DIR(forward_detail_ps.h)
	        #include PR_RDR_SHADER_COMPILED_DIR(forward_reflection_attrs_detail_ps.h)
	        #include PR_RDR_SHADER_COMPILED_DIR(forward_alpha_collect_detail_ps.h)
			#include PR_RDR_SHADER_COMPILED_DIR(forward_alpha_weighted_ps.h)
			#include PR_RDR_SHADER_COMPILED_DIR(forward_alpha_weighted_pbr_ps.h)
			#include PR_RDR_SHADER_COMPILED_DIR(forward_alpha_weighted_texn_pbr_ps.h)
			#include PR_RDR_SHADER_COMPILED_DIR(forward_alpha_weighted_detail_ps.h)
			#include PR_RDR_SHADER_COMPILED_DIR(kbuffer_resolve_vs.h)
			#include PR_RDR_SHADER_COMPILED_DIR(kbuffer_alpha_resolve_ps.h)
		}
		ByteCode const forward_vs(compiled::forward_vs);
		ByteCode const forward_ps(compiled::forward_ps);
		ByteCode const forward_pbr_ps(compiled::forward_pbr_ps);
		ByteCode const forward_reflection_attrs_ps(compiled::forward_reflection_attrs_ps);
		ByteCode const forward_reflection_attrs_pbr_ps(compiled::forward_reflection_attrs_pbr_ps);
		ByteCode const forward_alpha_collect_ps(compiled::forward_alpha_collect_ps);
		ByteCode const forward_alpha_collect_pbr_ps(compiled::forward_alpha_collect_pbr_ps);
		ByteCode const forward_texn_pbr_vs(compiled::forward_texn_pbr_vs);
		ByteCode const forward_population_vs(compiled::forward_population_vs);
		ByteCode const forward_texn_population_vs(compiled::forward_texn_population_vs);
		ByteCode const forward_skinned_population_vs(compiled::forward_skinned_population_vs);
		ByteCode const forward_texn_skinned_population_vs(compiled::forward_texn_skinned_population_vs);
		ByteCode const forward_texn_pbr_ps(compiled::forward_texn_pbr_ps);
		ByteCode const forward_opaque_pbr_ps(compiled::forward_opaque_pbr_ps);
		ByteCode const forward_opaque_texn_pbr_ps(compiled::forward_opaque_texn_pbr_ps);
		ByteCode const forward_reflection_attrs_texn_pbr_ps(compiled::forward_reflection_attrs_texn_pbr_ps);
		ByteCode const forward_alpha_collect_texn_pbr_ps(compiled::forward_alpha_collect_texn_pbr_ps);
		ByteCode const forward_radial_fade_ps(compiled::forward_radial_fade_ps);
	    ByteCode const forward_detail_ps(compiled::forward_detail_ps);
	    ByteCode const forward_reflection_attrs_detail_ps(compiled::forward_reflection_attrs_detail_ps);
	    ByteCode const forward_alpha_collect_detail_ps(compiled::forward_alpha_collect_detail_ps);
		ByteCode const forward_alpha_weighted_ps(compiled::forward_alpha_weighted_ps);
		ByteCode const forward_alpha_weighted_pbr_ps(compiled::forward_alpha_weighted_pbr_ps);
		ByteCode const forward_alpha_weighted_texn_pbr_ps(compiled::forward_alpha_weighted_texn_pbr_ps);
		ByteCode const forward_alpha_weighted_detail_ps(compiled::forward_alpha_weighted_detail_ps);
		ByteCode const kbuffer_resolve_vs(compiled::kbuffer_resolve_vs);
		ByteCode const kbuffer_alpha_resolve_ps(compiled::kbuffer_alpha_resolve_ps);

		// Stock families, defined after their members in this translation unit so the members are initialised first. The detail family replaces simple-material shading.
		ForwardPixelFamily const forward_family = {{ forward_ps, forward_reflection_attrs_ps, forward_alpha_collect_ps, forward_alpha_weighted_ps }, nullptr};
		ForwardPixelFamily const forward_pbr_family = {{ forward_pbr_ps, forward_reflection_attrs_pbr_ps, forward_alpha_collect_pbr_ps, forward_alpha_weighted_pbr_ps }, nullptr};
		ForwardPixelFamily const forward_texn_pbr_family = {{ forward_texn_pbr_ps, forward_reflection_attrs_texn_pbr_ps, forward_alpha_collect_texn_pbr_ps, forward_alpha_weighted_texn_pbr_ps }, nullptr};
		ForwardPixelFamily const forward_detail_family = {{ forward_detail_ps, forward_reflection_attrs_detail_ps, forward_alpha_collect_detail_ps, forward_alpha_weighted_detail_ps }, &forward_family};

		// Post-processing
		namespace compiled
		{
			#include PR_RDR_SHADER_COMPILED_DIR(post_effect_vs.h)
			#include PR_RDR_SHADER_COMPILED_DIR(underwater_ps.h)
			#include PR_RDR_SHADER_COMPILED_DIR(ao_prefilter_cs.h)
			#include PR_RDR_SHADER_COMPILED_DIR(ao_main_cs.h)
			#include PR_RDR_SHADER_COMPILED_DIR(ao_blur_cs.h)
			#include PR_RDR_SHADER_COMPILED_DIR(ao_apply_ps.h)
			#include PR_RDR_SHADER_COMPILED_DIR(ao_debug_ps.h)
		}
		ByteCode const post_effect_vs(compiled::post_effect_vs);
		ByteCode const underwater_ps(compiled::underwater_ps);
		ByteCode const ao_prefilter_cs(compiled::ao_prefilter_cs);
		ByteCode const ao_main_cs(compiled::ao_main_cs);
		ByteCode const ao_blur_cs(compiled::ao_blur_cs);
		ByteCode const ao_apply_ps(compiled::ao_apply_ps);
		ByteCode const ao_debug_ps(compiled::ao_debug_ps);

		// Shadows
		namespace compiled
		{
			#include PR_RDR_SHADER_COMPILED_DIR(shadow_map_vs.h)
			#include PR_RDR_SHADER_COMPILED_DIR(shadow_map_population_vs.h)
			#include PR_RDR_SHADER_COMPILED_DIR(shadow_map_skinned_population_vs.h)
			#include PR_RDR_SHADER_COMPILED_DIR(shadow_map_ps.h)
		}
		ByteCode const shadow_map_vs(compiled::shadow_map_vs);
		ByteCode const shadow_map_population_vs(compiled::shadow_map_population_vs);
		ByteCode const shadow_map_skinned_population_vs(compiled::shadow_map_skinned_population_vs);
		ByteCode const shadow_map_ps(compiled::shadow_map_ps);

		// Screen Space
		namespace compiled
		{
			#include PR_RDR_SHADER_COMPILED_DIR(point_sprites_gs.h)
			#include PR_RDR_SHADER_COMPILED_DIR(thick_line_list_gs.h)
			#include PR_RDR_SHADER_COMPILED_DIR(thick_line_strip_gs.h)
			#include PR_RDR_SHADER_COMPILED_DIR(arrow_head_gs.h)
			#include PR_RDR_SHADER_COMPILED_DIR(show_normals_gs.h)
		}
		ByteCode const point_sprites_gs(compiled::point_sprites_gs);
		ByteCode const thick_line_list_gs(compiled::thick_line_list_gs);
		ByteCode const thick_line_strip_gs(compiled::thick_line_strip_gs);
		ByteCode const arrow_head_gs(compiled::arrow_head_gs);
		ByteCode const show_normals_gs(compiled::show_normals_gs);

		// Ray cast
		namespace compiled
		{
			#include PR_RDR_SHADER_COMPILED_DIR(ray_cast_vs.h)
			#include PR_RDR_SHADER_COMPILED_DIR(ray_cast_vert_gs.h)
			#include PR_RDR_SHADER_COMPILED_DIR(ray_cast_edge_gs.h)
			#include PR_RDR_SHADER_COMPILED_DIR(ray_cast_face_gs.h)
		}
		ByteCode const ray_cast_vs(compiled::ray_cast_vs);
		ByteCode const ray_cast_vert_gs(compiled::ray_cast_vert_gs);
		ByteCode const ray_cast_edge_gs(compiled::ray_cast_edge_gs);
		ByteCode const ray_cast_face_gs(compiled::ray_cast_face_gs);

		// Ray tracing
		namespace compiled
		{
			#include PR_RDR_SHADER_COMPILED_DIR(ray_trace_lib.h)
			#include PR_RDR_SHADER_COMPILED_DIR(ray_trace_present_vs.h)
			#include PR_RDR_SHADER_COMPILED_DIR(ray_trace_present_ps.h)
		}
		ByteCode const ray_trace_lib(compiled::ray_trace_lib);
		ByteCode const ray_trace_present_vs(compiled::ray_trace_present_vs);
		ByteCode const ray_trace_present_ps(compiled::ray_trace_present_ps);

		// MipMap generation
		namespace compiled
		{
			#include PR_RDR_SHADER_COMPILED_DIR(mipmap_generator_cs.h)
			#include PR_RDR_SHADER_COMPILED_DIR(skinning_cs.h)
			#include PR_RDR_SHADER_COMPILED_DIR(env_map_distance_cs.h)
			#include PR_RDR_SHADER_COMPILED_DIR(cloud_shadow_bake_cs.h)
			#include PR_RDR_SHADER_COMPILED_DIR(reflection_plane_mirror_cs.h)
			#include PR_RDR_SHADER_COMPILED_DIR(reflection_plane_project_cs.h)
			#include PR_RDR_SHADER_COMPILED_DIR(reflection_plane_write_cs.h)
			#include PR_RDR_SHADER_COMPILED_DIR(reflection_plane_fill_cs.h)
			#include PR_RDR_SHADER_COMPILED_DIR(reflection_mask_vs.h)
			#include PR_RDR_SHADER_COMPILED_DIR(reflection_mask_ps.h)
			#include PR_RDR_SHADER_COMPILED_DIR(reflection_mask_tiles_cs.h)
		}
		ByteCode const mipmap_generator_cs(compiled::mipmap_generator_cs);
		ByteCode const env_map_distance_cs(compiled::env_map_distance_cs);
		ByteCode const cloud_shadow_bake_cs(compiled::cloud_shadow_bake_cs);
		ByteCode const reflection_plane_mirror_cs(compiled::reflection_plane_mirror_cs);
		ByteCode const reflection_plane_project_cs(compiled::reflection_plane_project_cs);
		ByteCode const reflection_plane_write_cs(compiled::reflection_plane_write_cs);
		ByteCode const reflection_plane_fill_cs(compiled::reflection_plane_fill_cs);
		ByteCode const reflection_mask_vs(compiled::reflection_mask_vs);
		ByteCode const reflection_mask_ps(compiled::reflection_mask_ps);
		ByteCode const reflection_mask_tiles_cs(compiled::reflection_mask_tiles_cs);
		ByteCode const skinning_cs(compiled::skinning_cs);

		// Population visibility, LOD classification, and draw argument generation
		namespace compiled
		{
			#include PR_RDR_SHADER_COMPILED_DIR(population_clear_cs.h)
			#include PR_RDR_SHADER_COMPILED_DIR(population_count_cs.h)
			#include PR_RDR_SHADER_COMPILED_DIR(population_prefix_cs.h)
			#include PR_RDR_SHADER_COMPILED_DIR(population_scatter_cs.h)
		}
		ByteCode const population_clear_cs(compiled::population_clear_cs);
		ByteCode const population_count_cs(compiled::population_count_cs);
		ByteCode const population_prefix_cs(compiled::population_prefix_cs);
		ByteCode const population_scatter_cs(compiled::population_scatter_cs);

		// Per-view instance culling of nuggets drawn with GPU-written draw arguments
		namespace compiled
		{
			#include PR_RDR_SHADER_COMPILED_DIR(instance_reset_cs.h)
			#include PR_RDR_SHADER_COMPILED_DIR(instance_cull_cs.h)
		}
		ByteCode const instance_reset_cs(compiled::instance_reset_cs);
		ByteCode const instance_cull_cs(compiled::instance_cull_cs);
	}
}
