//*********************************************
// View 3d
//  Copyright (c) Rylogic Ltd 2022
//*********************************************
#include "pr/view3d-12/view3d-dll.h"
#include "pr/view3d-12/ldraw/ldraw_object.h"
#include "pr/view3d-12/ldraw/ldraw_gizmo.h"
#include "pr/view3d-12/ldraw/ldraw_parsing.h"
#include "pr/view3d-12/ldraw/ldraw_reader_text.h"
#include "pr/view3d-12/ldraw/ldraw_commands.h"
#include "pr/view3d-12/material/components/detail_normals.h"
#include "pr/view3d-12/material/components/shader_overlays.h"
#include "pr/view3d-12/model/model_generator.h"
#include "pr/view3d-12/model/vertex_layout.h"
#include "pr/view3d-12/resource/resource_factory.h"
#include "pr/view3d-12/texture/texture_desc.h"
#include "pr/game-systems/sky/procedural_sky.h"
#include "pr/game-systems/sky/rain.h"
#include "pr/game-systems/sky/weather_map.h"
#include "pr/view3d-12/shaders/shader_procedural.h"
#include "pr/view3d-12/utility/conversion.h"
#include "view3d-12/src/ldraw/sources/source_base.h"
#include "view3d-12/src/ldraw/sources/source_file.h"
#include "view3d-12/src/ldraw/sources/source_binary.h"
#include "view3d-12/src/ldraw/sources/source_string.h"
#include "view3d-12/src/dll/context.h"
#include "view3d-12/src/dll/diagnostics_policy.h"
#include "view3d-12/src/dll/v3d_window.h"

namespace pr::rdr12
{
	namespace
	{
		// Return the cached pipeline for a vertex generator shader, creating it on first use.
		// Creating a pipeline can take the driver many milliseconds, so regenerating every frame must not create one each time.
		VertexGeneratorPipeline& GetVertexGeneratorPipeline(VertexGenerators& generators, ID3D12Device* device, std::span<uint8_t const> bytecode, bool has_input)
		{
			// Key on the exact bytecode so that different shaders never share a pipeline.
			auto key = std::string(reinterpret_cast<char const*>(bytecode.data()), bytecode.size());
			key.push_back(has_input ? '\1' : '\0');
			if (auto iter = generators.m_pipelines.find(key); iter != generators.m_pipelines.end())
				return iter->second;

			// Bind the fixed b0/u0 contract, plus t0 for input.
			auto root_signature_desc = compute::RootSig(compute::ERootSigFlags::ComputeOnly)
				.CBuf(hlsl::ECBufReg::b0)
				.UAV(hlsl::EUAVReg::u0);
			if (has_input)
				root_signature_desc.SRV(hlsl::ESRVReg::t0);
			auto root_signature = root_signature_desc.Create(device, "Vertex generator root signature");
			auto pipeline = compute::ComputePSO(root_signature.get(), bytecode).Create(device, "Vertex generator pipeline");
			return generators.m_pipelines.emplace(std::move(key), VertexGeneratorPipeline{ .m_root_signature = std::move(root_signature), .m_pipeline = std::move(pipeline) }).first->second;
		}

		// Record a caller-compiled vertex generator over every record of a UAV-capable canonical vertex buffer. The caller submits the work.
		// The b0 constants are copied for the dispatch, and the u0 RWStructuredBuffer<View3DVertex> retains its previous contents, so shaders may update records in place.
		// When 'input' is nonempty it is copied for the dispatch and bound as a root SRV at t0; otherwise the root signature has no t0.
		// The buffer rests in the vertex-buffer state afterwards.
		void DispatchVertexGenerator(ResourceFactory& factory, VertexGenerators& generators, ID3D12Resource* vertex_buffer, int64_t vertex_count, std::span<uint8_t const> bytecode, std::span<std::byte const> constants, std::span<std::byte const> input, int thread_group_size_x)
		{
			// Validate the dispatch contract before recording GPU work.
			if (bytecode.empty())
				throw std::invalid_argument("Vertex generator compute bytecode is required");
			if (constants.empty() || constants.size() > D3D12_REQ_CONSTANT_BUFFER_ELEMENT_COUNT * 16ULL)
				throw std::invalid_argument("Vertex generator constants must contain 1 to 65536 bytes");
			if (input.size() % 4 != 0)
				throw std::invalid_argument("Vertex generator input must be a multiple of 4 bytes");
			if (thread_group_size_x <= 0 || thread_group_size_x > D3D12_CS_THREAD_GROUP_MAX_THREADS_PER_GROUP)
				throw std::invalid_argument("Vertex generator thread-group size is invalid");
			if (vertex_count <= 0)
				throw std::invalid_argument("Vertex generator requires a nonempty vertex buffer");
			auto const group_count = 1 + (vertex_count - 1) / thread_group_size_x;
			if (group_count > D3D12_CS_DISPATCH_MAX_THREAD_GROUPS_PER_DIMENSION)
				throw std::invalid_argument("Vertex generator dispatch exceeds the D3D12 X dimension");
			if (!AllSet(vertex_buffer->GetDesc().Flags, D3D12_RESOURCE_FLAG_ALLOW_UNORDERED_ACCESS))
				throw std::invalid_argument("Vertex generator requires a GPU-generated vertex buffer");

			// Use the cached pipeline. The constants and input live in the factory's upload memory, which is recycled only after the GPU passes this work,
			// so an asynchronous submission needs no other lifetime handling.
			auto& pipeline = GetVertexGeneratorPipeline(generators, factory.d3d(), bytecode, !input.empty());
			auto cbuf = factory.UploadBuffer().Alloc(s_cast<int>(constants.size()), D3D12_CONSTANT_BUFFER_DATA_PLACEMENT_ALIGNMENT);
			std::memcpy(cbuf.m_mem + cbuf.m_ofs, constants.data(), constants.size());
			auto const input_alloc = !input.empty() ? std::optional(factory.UploadBuffer().Alloc(s_cast<int64_t>(input.size()), 16)) : std::nullopt;
			if (input_alloc)
				std::memcpy(input_alloc->m_mem + input_alloc->m_ofs, input.data(), input.size());

			// Expose the buffer for writing. Earlier frames that draw from it were submitted to the same queue, so they complete first.
			auto& command_list = factory.CmdList();
			compute::BarrierBatch barriers(command_list);
			barriers.Transition(vertex_buffer, D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
			barriers.Commit();

			command_list.SetPipelineState(pipeline.m_pipeline.get());
			command_list.SetComputeRootSignature(pipeline.m_root_signature.get());
			command_list.SetComputeRootConstantBufferView(0, cbuf);
			command_list.SetComputeRootUnorderedAccessView(1, vertex_buffer);
			if (input_alloc)
				command_list.SetComputeRootShaderResourceView(2, *input_alloc);
			command_list.Dispatch(s_cast<UINT>(group_count), 1, 1);

			// Make all generated records visible to the input assembler and retain that as the resting state.
			barriers.Transition(vertex_buffer, D3D12_RESOURCE_STATE_VERTEX_AND_CONSTANT_BUFFER);
			barriers.Commit();
			compute::DefaultResState(vertex_buffer, D3D12_RESOURCE_STATE_VERTEX_AND_CONSTANT_BUFFER);
		}

		// Temporarily detach an object from exactly the windows that currently contain it.
		vector<V3dWindow*, 4> DetachObjectFromWindows(Context::WindowCont const& windows, ldraw::LdrObject* object)
		{
			vector<V3dWindow*, 4> memberships = {};
			for (auto* window : windows)
			{
				if (window->Has(object, false))
					memberships.push_back(window);
			}

			for (auto* window : memberships)
				window->Remove(object);

			return memberships;
		}

		// Restore captured memberships only for windows that still belong to the context.
		void RestoreObjectToWindows(Context::WindowCont const& windows, std::span<V3dWindow*> memberships, ldraw::LdrObject* object)
		{
			for (auto* window : memberships)
			{
				if (std::find(windows.begin(), windows.end(), window) != windows.end())
					window->Add(object);
			}
		}

		// Create renderer settings with ray tracing capability available to per-window settings.
		RdrSettings MakeRdrSettings(HINSTANCE instance)
		{
			// Validate diagnostics before any adapter or factory exists; Debug assertions remain independent of this policy.
			auto device_debug = ReadDiagnosticsEnvironment("VIEW3D_DEVICE_DEBUG");
			auto device_removed_diagnostics = ReadDiagnosticsEnvironment("VIEW3D_DEVICE_REMOVED_DIAGNOSTICS");

			// The D3D12 diagnostics belong to the process, so only configure them when the environment asks for them. Otherwise the
			// host process may have configured them already. A request that conflicts with the host's configuration throws.
			auto const requested =
				(device_debug ? compute::ED3D12Diagnostics::BreakOnErrors : compute::ED3D12Diagnostics::None) |
				(device_removed_diagnostics ? compute::ED3D12Diagnostics::DeviceRemovedData : compute::ED3D12Diagnostics::None);
			if (requested != compute::ED3D12Diagnostics::None)
				compute::ConfigureD3D12Diagnostics(requested);

			// Allow falling back to the software (WARP) adapter if the app opts in via the
			// VIEW3D_ALLOW_SOFTWARE_ADAPTER environment variable. This lets view3d render (slowly)
			// on machines without a hardware DX12 adapter, e.g. inside a VM. Off by default.
			auto allow_software_adapter = [] {
				wchar_t buf[8] = {};
				auto len = GetEnvironmentVariableW(L"VIEW3D_ALLOW_SOFTWARE_ADAPTER", buf, _countof(buf));
				return len != 0 && buf[0] != L'0';
			}();

			return RdrSettings(instance)
				.AllowSoftwareAdapter(allow_software_adapter)
				.DefaultAdapter()
				.RayTracingSupport();
		}
	}

	Context::Context(HINSTANCE instance)
		: m_rdr(MakeRdrSettings(instance))
		, m_windows()
		, m_sources(m_rdr, *this)
		, m_inits()
		, m_vertex_generators()
		, m_update_factory()
		, m_mutex()
		, m_main_thread_id(std::this_thread::get_id())
		, ReportError()
		, ParsingProgress()
		, StoreChange()
	{}
	Context::~Context()
	{
		for (auto& wnd : m_windows)
			delete wnd;

		// Update work is submitted without waiting, so the pipelines and upload memory it uses must outlive it.
		if (auto& factory = m_update_factory; factory != nullptr)
			factory->Wait(factory->FlushToGpu(EGpuFlush::DontFlush));
	}

	// The retained factory for in-place model updates
	ResourceFactory& Context::UpdateFactory()
	{
		// The factory is retained so that its upload memory and command allocators stay alive until the GPU has used them.
		if (m_update_factory == nullptr)
			m_update_factory = std::make_unique<ResourceFactory>(m_rdr, EResourceFactoryLifetime::Retained);

		return *m_update_factory;
	}

	// Report an error handled at the DLL API layer
	void Context::ReportAPIError(std::string_view func_name, view3d::Window wnd, std::exception const* ex)
	{
		// Create the error message
		auto msg = std::format("{} failed.\n{}", func_name, ex ? ex->what() : "Unknown exception occurred.");
		if (msg.back() != '\n')
			msg.push_back('\n');

		// Preserve actionable GPU evidence at the ABI boundary, where native exception types would otherwise be lost.
		auto device = rdr().D3DDevice();
		auto reason = device->GetDeviceRemovedReason();
		if (FAILED(reason) && dynamic_cast<compute::DeviceRemovedException const*>(ex) == nullptr)
			msg.append(compute::DeviceRemovedReport(device, reason));

		// If a window handle is provided, report via the window's event.
		// Otherwise, fall back to the global error handler
		if (wnd != nullptr)
			wnd->ReportError(msg.c_str(), "", 0, 0);
		else
			ReportError(msg.c_str(), "", 0, 0);
	}

	// Create/Destroy windows
	V3dWindow* Context::WindowCreate(HWND hwnd, view3d::WindowOptions const& opts)
	{
		try
		{
			V3dWindow* win;
			m_windows.push_back(win = new V3dWindow(rdr(), hwnd, opts));
			return win;
		}
		catch (std::exception const& e)
		{
			if (opts.m_error_cb) opts.m_error_cb(std::format("Failed to create View3D Window.\n{}", e.what()).c_str(), "", 0, 0);
			return nullptr;
		}
		catch (...)
		{
			if (opts.m_error_cb) opts.m_error_cb("Failed to create View3D Window.\nUnknown reason", "", 0, 0);
			return nullptr;
		}
	}
	void Context::WindowDestroy(V3dWindow* window)
	{
		erase_first(m_windows, [=](auto& wnd) { return wnd == window; });
		delete window;
	}

	// Create an include handler that can load from directories or embedded resources.
	PathResolver IncludeHandler(view3d::Includes const* includes)
	{
		PathResolver inc;
		if (includes != nullptr)
		{
			if (includes->m_include_paths != nullptr)
				inc.SearchPathList(includes->m_include_paths);

			if (includes->m_module_count != 0)
				inc.ResourceModules(std::initializer_list<HMODULE>(includes->m_modules, includes->m_modules + includes->m_module_count));
		}
		return std::move(inc);
	}

	// Load/Add ldr objects from a script file. Returns the Guid of the context that the objects were added to.
	Guid Context::LoadScriptFile(std::filesystem::path ldr_script, EEncoding enc, Guid const* context_id, PathResolver const& includes, ldraw::AddCompleteCB add_complete) // worker thread context
	{
		return m_sources.AddFile(ldr_script, enc, context_id, includes, add_complete);
	}

	// Load/Add ldr objects from a script string. Returns the Guid of the context that the objects were added to.
	template <typename Char>
	Guid Context::LoadScriptString(std::basic_string_view<Char> ldr_script, EEncoding enc, Guid const* context_id, PathResolver const& includes, ldraw::AddCompleteCB add_complete) // worker thread context
	{
		return m_sources.AddString(ldr_script, enc, context_id, includes, add_complete);
	}
	template Guid Context::LoadScriptString<wchar_t>(std::wstring_view ldr_script, EEncoding enc, Guid const* context_id, PathResolver const& includes, ldraw::AddCompleteCB add_complete);
	template Guid Context::LoadScriptString<char>(std::string_view ldr_script, EEncoding enc, Guid const* context_id, PathResolver const& includes, ldraw::AddCompleteCB add_complete);

	// Load/Add ldraw objects from binary data. Returns the Guid of the context that the objects were added to.
	Guid Context::LoadScriptBinary(std::span<std::byte const> data, Guid const* context_id, ldraw::AddCompleteCB add_complete)
	{
		return m_sources.AddBinary(data, context_id, add_complete);
	}

	// Cancel an in-progress load operation
	void Context::CancelLoad(Guid const& context_id)
	{
		m_sources.CancelLoad(context_id);
	}

	// Enable/Disable streaming script sources.
	ldraw::EStreamingState Context::StreamingState() const
	{
		return m_sources.StreamingState();
	}
	void Context::Streaming(bool enabled, uint16_t port)
	{
		if (enabled)
			m_sources.AllowConnections(port);
		else
			m_sources.StopConnections();
	}

	// Note:
	//  Any LdrObject* we return must not get deleted by a Reload() of its source
	//  otherwise callers will hold a pointer to a deleted object. That's why these
	//  sources are not added to 'm_sources'. The Reload() feature only works for
	//  objects that are managed by Guid. However, external code can watch for the
	//  Reload notification and manually reload objects, replacing the LdrObject*
	//  pointers they hold.

	// Create an object through the shared index-width-independent path.
	template <typename TIndex>
	static ldraw::LdrObject* ObjectCreateImpl(Context& context, char const* name, Colour32 colour, std::span<view3d::Vertex const> verts, std::span<TIndex const> indices, std::span<view3d::Nugget const> nuggets, view3d::ObjectCreateOptions const* options, Guid const& context_id)
	{
		// Establish the vertex-ID domain before accepting any geometry.
		using namespace pr::script;
		auto const vertex_source = options != nullptr
			? static_cast<EVertexSource>(options->m_vertex_source)
			: EVertexSource::Buffer;
		auto const logical_vcount = vertex_source == EVertexSource::ProceduralVertexId
			? options->m_vcount_logical
			: isize(verts);

		switch (vertex_source)
		{
			case EVertexSource::Buffer:
			{
				// Ordinary indices must address actual vertex-buffer elements.
				if (verts.empty())
					throw std::invalid_argument("Object vertex buffer is empty");
				break;
			}
			case EVertexSource::ProceduralVertexId:
			{
				// Procedural models retain one physical element solely to satisfy the model-buffer contract.
				if (verts.size() != 1)
					throw std::invalid_argument("Procedural vertex-ID objects require exactly one placeholder vertex");
				if (indices.empty())
					throw std::invalid_argument("Procedural vertex-ID objects require indexed geometry");
				if (logical_vcount <= 0)
					throw std::invalid_argument("Procedural vertex-ID objects require a positive logical vertex count");
				if (options == nullptr)
					throw std::invalid_argument("Procedural vertex-ID objects require creation options");

				auto const& bbox = options->m_bbox;
				auto const finite =
					std::isfinite(bbox.centre.x) && std::isfinite(bbox.centre.y) && std::isfinite(bbox.centre.z) && std::isfinite(bbox.centre.w) &&
					std::isfinite(bbox.radius.x) && std::isfinite(bbox.radius.y) && std::isfinite(bbox.radius.z) && std::isfinite(bbox.radius.w);
				if (!finite || bbox.radius.x < 0 || bbox.radius.y < 0 || bbox.radius.z < 0)
					throw std::invalid_argument("Procedural vertex-ID objects require a finite model-space bounding box with nonnegative extents");
				break;
			}
			default:
			{
				throw std::invalid_argument("Unknown object vertex source");
			}
		}

		// Reject invalid IDs at the owning input boundary rather than relying on undefined IA fetches. Both ordinary and procedural models have an
		// explicit valid ID domain. Objects can have millions of indices, so the largest is found with a plain pointer loop and checked once.
		auto largest = TIndex{};
		for (auto ptr = indices.data(), end = ptr + indices.size(); ptr != end; ++ptr)
		{
			// Keep the largest index seen so far.
			if (*ptr > largest)
				largest = *ptr;
		}
		if (!indices.empty() && s_cast<int64_t>(largest) >= logical_vcount)
			throw std::out_of_range("Object index exceeds the declared vertex-ID domain");

		// Translate public nugget descriptions into renderer materials and ranges.
		auto physical_geom = EGeom::None;
		pr::vector<NuggetDesc> ngt;

		// Generate the nuggets first so we can tell what geometry data is needed
		for (auto const& nugget : nuggets)
		{
			// Nugget ranges always address the physical object buffers, including procedural placeholder geometry.
			auto const vrange = nugget.m_v0 != nugget.m_v1 ? Range(nugget.m_v0, nugget.m_v1) : Range(0, verts.size());
			auto const irange = nugget.m_i0 != nugget.m_i1 ? Range(nugget.m_i0, nugget.m_i1) : Range(0, indices.size());
			if (vrange.begin() < 0 || vrange.begin() > vrange.end() || vrange.end() > isize(verts))
				throw std::out_of_range("Nugget vertex range exceeds the physical vertex buffer");
			if (irange.begin() < 0 || irange.begin() > irange.end() || irange.end() > isize(indices))
				throw std::out_of_range("Nugget index range exceeds the physical index buffer");

			// Translate the public geometry flags into the renderer's physical geometry contract.
			auto const surface_geom = static_cast<EGeom>(nugget.m_geom);
			switch (vertex_source)
			{
				case EVertexSource::Buffer:
				{
					// Buffered surfaces obtain their declared attributes from the supplied vertices.
					physical_geom |= surface_geom;
					break;
				}
				case EVertexSource::ProceduralVertexId:
				{
					// Generated capabilities belong to the shader output, not the unused placeholder fields.
					auto const supported = EGeom::Vert | EGeom::Colr | EGeom::Norm | EGeom::Tex0;
					if (!AllSet(surface_geom, EGeom::Vert) || AnySet(surface_geom, ~supported))
						throw std::invalid_argument("Procedural vertex-ID geometry requires Vert and only supported generated attributes");

					physical_geom = EGeom::Vert;
					break;
				}
				default:
				{
					throw std::invalid_argument("Unknown object vertex source");
				}
			}

			// Translate the public material and shader bindings.
			RefPtr<MaterialSimple> material(::pr::compute::New<MaterialSimple>(), true);
			material->base_texture(Texture2DPtr(nugget.m_tex_diffuse, true), SamplerPtr(nugget.m_sam_diffuse, true));
			material->base_colour(To<Colour>(nugget.m_tint));
			material->rel_reflec(nugget.m_rel_reflec);
			for (auto const& shdr : nugget.shader_span())
			{
				// A procedural shader is valid only for its declared render step. A procedural vertex shader also needs logical vertex IDs to decode.
				if (shdr.m_shader == nullptr)
					throw std::invalid_argument("Nugget shader handle is null");
				if (auto* procedural = dynamic_cast<ProceduralShader*>(shdr.m_shader); procedural != nullptr)
				{
					if (procedural->HasVertexShader() && vertex_source != EVertexSource::ProceduralVertexId)
						throw std::invalid_argument("Procedural vertex shaders require a procedural vertex-ID model");
					if (procedural->m_rdr_step != static_cast<ERenderStep>(shdr.m_rdr_step))
						throw std::invalid_argument("Procedural shader render-step contract does not match its nugget binding");
				}
				material->use_shader_overlay(static_cast<ERenderStep>(shdr.m_rdr_step), ShaderPtr(shdr.m_shader, true));
			}

			// Create the renderer nugget
			NuggetDesc nug = NuggetDesc(static_cast<ETopo>(nugget.m_topo), surface_geom)
				.vrange(vrange)
				.irange(irange)
				.flags(static_cast<ENuggetFlag>(nugget.m_nflags))
				.mat(material);

			if (nugget.m_cull_mode != view3d::ECullMode::Default)
				nug.pso<EPipeState::CullMode>(static_cast<D3D12_CULL_MODE>(nugget.m_cull_mode));
			if (nugget.m_fill_mode != view3d::EFillMode::Default)
				nug.pso<EPipeState::FillMode>(static_cast<D3D12_FILL_MODE>(nugget.m_fill_mode));
			if (vertex_source == EVertexSource::ProceduralVertexId)
				nug.pso<EPipeState::InputLayout>(D3D12_INPUT_LAYOUT_DESC{});

			ngt.push_back(nug);
		}

		// Vertex buffer
		pr::vector<v4> pos;
		{
			pos.resize(verts.size());
			for (int i = 0, iend = isize(verts); i != iend; ++i)
				pos[i] = vertex_source == EVertexSource::ProceduralVertexId ? v4::Origin() : To<v4>(verts[i].pos);
		}

		// Colour buffer
		pr::vector<Colour32> col;
		if (AllSet(physical_geom, EGeom::Colr))
		{
			col.resize(verts.size());
			for (int i = 0, iend = isize(verts); i != iend; ++i)
				col[i] = verts[i].col;
		}

		// Normals
		pr::vector<v4> nrm;
		if (AllSet(physical_geom, EGeom::Norm))
		{
			nrm.resize(verts.size());
			for (int i = 0, iend = isize(verts); i != iend; ++i)
				nrm[i] = To<v4>(verts[i].norm);
		}

		// Texture coords
		pr::vector<v2> tex;
		if (AllSet(physical_geom, EGeom::Tex0))
		{
			tex.resize(verts.size());
			for (int i = 0, iend = isize(verts); i != iend; ++i)
				tex[i] = To<v2>(verts[i].tex);
		}

		// Indices
		auto& ind = indices;

		// Create the model
		MeshCreationData cdata = MeshCreationData().verts(pos).indices(ind).nuggets(ngt).colours(col).normals(nrm).tex(tex);
		auto obj = Create(context.m_rdr, ldraw::ELdrObject::Custom, cdata, context_id);
		obj->m_model->m_vertex_source = vertex_source;
		obj->m_model->m_vcount_logical = logical_vcount;
		if (vertex_source == EVertexSource::ProceduralVertexId)
			obj->m_model->m_bbox = To<BBox>(options->m_bbox);

		// Add to the sources
		obj->m_name = name;
		obj->m_base_colour = colour;
		context.m_sources.Add(obj);

		// Return the created object
		return obj.get();
	}

	// Create an object from 16-bit indexed geometry.
	ldraw::LdrObject* Context::ObjectCreate(char const* name, Colour32 colour, std::span<view3d::Vertex const> verts, std::span<uint16_t const> indices, std::span<view3d::Nugget const> nuggets, Guid const& context_id)
	{
		// Preserve the existing buffered-vertex contract.
		return ObjectCreateImpl(*this, name, colour, verts, indices, nuggets, nullptr, context_id);
	}

	// Create an object from 32-bit indexed geometry.
	ldraw::LdrObject* Context::ObjectCreate(char const* name, Colour32 colour, int vertex_count, std::span<view3d::Vertex const> verts, std::span<uint32_t const> indices, std::span<view3d::Nugget const> nuggets, view3d::ObjectCreateOptions const& options, Guid const& context_id)
	{
		// Route ordinary and procedural sources through the established CPU-payload creation path.
		if (options.m_vertex_source != view3d::EVertexSource::GpuGeneratedBuffer)
			return ObjectCreateImpl(*this, name, colour, verts, indices, nuggets, &options, context_id);

		// Validate the complete generated-buffer contract before allocating renderer resources.
		if (vertex_count <= 0 || indices.empty() || nuggets.empty())
			throw std::invalid_argument("GPU-generated objects require nonempty vertex, index, and nugget ranges");
		if (name == nullptr || name[0] == '\0')
			throw std::invalid_argument("GPU-generated object name is required");
		if (options.m_compute_bytecode == nullptr || options.m_compute_bytecode_size == 0)
			throw std::invalid_argument("GPU-generated object compute bytecode is required");
		if (options.m_constants == nullptr || options.m_constants_size == 0)
			throw std::invalid_argument("GPU-generated object constants are required");
		auto const& bbox = options.m_bbox;
		auto const finite =
			std::isfinite(bbox.centre.x) && std::isfinite(bbox.centre.y) && std::isfinite(bbox.centre.z) && std::isfinite(bbox.centre.w) &&
			std::isfinite(bbox.radius.x) && std::isfinite(bbox.radius.y) && std::isfinite(bbox.radius.z) && std::isfinite(bbox.radius.w);
		if (!finite || bbox.radius.x < 0 || bbox.radius.y < 0 || bbox.radius.z < 0)
			throw std::invalid_argument("GPU-generated objects require a finite model-space bounding box with nonnegative extents");
		for (auto index : indices)
		{
			// Reject invalid IDs before they can become undefined input-assembler fetches.
			if (index >= s_cast<uint32_t>(vertex_count))
				throw std::out_of_range("GPU-generated object index exceeds the vertex-buffer range");
		}

		// Translate public nuggets into ordinary buffered renderer materials.
		auto translated_nuggets = pr::vector<NuggetDesc>{};
		translated_nuggets.reserve(nuggets.size());
		for (auto const& nugget : nuggets)
		{
			// Generated vertices use the complete canonical layout, while each nugget declares the fields its material consumes.
			auto const vrange = nugget.m_v0 != nugget.m_v1 ? Range(nugget.m_v0, nugget.m_v1) : Range(0, vertex_count);
			auto const irange = nugget.m_i0 != nugget.m_i1 ? Range(nugget.m_i0, nugget.m_i1) : Range(0, indices.size());
			if (vrange.begin() < 0 || vrange.begin() > vrange.end() || vrange.end() > vertex_count)
				throw std::out_of_range("GPU-generated nugget vertex range exceeds the vertex buffer");
			if (irange.begin() < 0 || irange.begin() > irange.end() || irange.end() > isize(indices))
				throw std::out_of_range("GPU-generated nugget index range exceeds the index buffer");

			auto material = RefPtr<MaterialSimple>(::pr::compute::New<MaterialSimple>(), true);
			material->base_texture(Texture2DPtr(nugget.m_tex_diffuse, true), SamplerPtr(nugget.m_sam_diffuse, true));
			material->base_colour(To<Colour>(nugget.m_tint));
			material->rel_reflec(nugget.m_rel_reflec);
			for (auto const& shader : nugget.shader_span())
			{
				// Procedural vertex shaders decode logical IDs, so they are incompatible with the newly buffered vertex source. Pixel-only shaders keep the stock vertex shader.
				if (shader.m_shader == nullptr)
					throw std::invalid_argument("GPU-generated nugget shader handle is null");
				if (auto* procedural = dynamic_cast<ProceduralShader*>(shader.m_shader); procedural != nullptr)
				{
					if (procedural->HasVertexShader())
						throw std::invalid_argument("GPU-generated buffered objects cannot use procedural vertex shaders");
					if (procedural->m_rdr_step != static_cast<ERenderStep>(shader.m_rdr_step))
						throw std::invalid_argument("Procedural shader render-step contract does not match its nugget binding");
				}
				material->use_shader_overlay(static_cast<ERenderStep>(shader.m_rdr_step), ShaderPtr(shader.m_shader, true));
			}

			auto desc = NuggetDesc(static_cast<ETopo>(nugget.m_topo), static_cast<EGeom>(nugget.m_geom))
				.vrange(vrange)
				.irange(irange)
				.flags(static_cast<ENuggetFlag>(nugget.m_nflags))
				.mat(material);
			if (nugget.m_cull_mode != view3d::ECullMode::Default)
				desc.pso<EPipeState::CullMode>(static_cast<D3D12_CULL_MODE>(nugget.m_cull_mode));
			if (nugget.m_fill_mode != view3d::EFillMode::Default)
				desc.pso<EPipeState::FillMode>(static_cast<D3D12_FILL_MODE>(nugget.m_fill_mode));
			translated_nuggets.push_back(std::move(desc));
		}

		// Allocate the final UAV-capable vertex buffer and the ordinary uploaded index buffer on the renderer device.
		ResourceFactory factory(m_rdr);
		auto vertex_resource_desc = ResDesc::VBuf<Vert>(vertex_count, {})
			.usage(compute::EUsage::UnorderedAccess)
			.def_state(D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
		auto vertex_buffer = factory.CreateResource(vertex_resource_desc, std::string(name) + "-generated-vbuf");
		auto model_desc = ModelDesc()
			.vbuf(ResDesc::VBuf<Vert>(vertex_count, {}))
			.ibuf(indices)
			.bbox(To<BBox>(options.m_bbox))
			.name(name);
		auto model = factory.CreateModel(model_desc, vertex_buffer, nullptr);
		for (auto const& nugget : translated_nuggets)
		{
			// Attach stock buffered render nuggets before publishing the model.
			model->CreateNugget(factory, nugget);
		}

		// Fill every canonical vertex exactly once, and wait so the model is complete before it is published.
		auto const bytecode = std::span(static_cast<uint8_t const*>(options.m_compute_bytecode), options.m_compute_bytecode_size);
		auto const constants = std::span(static_cast<std::byte const*>(options.m_constants), options.m_constants_size);
		auto const input = std::span(static_cast<std::byte const*>(options.m_input), options.m_input_size);
		DispatchVertexGenerator(factory, m_vertex_generators, vertex_buffer.get(), vertex_count, bytecode, constants, input, options.m_thread_group_size_x);
		factory.Wait(factory.FlushToGpu(EGpuFlush::Async));

		// Publish an ordinary object only after the generated buffer is complete.
		auto object = ldraw::LdrObjectPtr(new ldraw::LdrObject(ldraw::ELdrObject::Custom, nullptr, context_id), true);
		object->m_model = std::move(model);
		object->m_name = name;
		object->m_base_colour = colour;
		m_sources.Add(object);
		return object.get();
	}

	// Re-run a vertex generator over the existing generated vertex buffer of 'object'.
	void Context::ObjectGpuGenerate(ldraw::LdrObject* object, std::span<uint8_t const> bytecode, std::span<std::byte const> constants, std::span<std::byte const> input, int thread_group_size_x)
	{
		// Only the object's own model is updated; children keep their own geometry.
		auto& model = object->m_model;
		if (model == nullptr)
			throw std::invalid_argument("Object has no model to regenerate");

		// Record into the retained factory and submit without waiting. Graphics queue order makes earlier frames finish reading the
		// buffer before the dispatch writes it, and later frames draw the new vertices. The factory recycles the constants and input memory once the GPU passes it.
		auto& factory = UpdateFactory();
		DispatchVertexGenerator(factory, m_vertex_generators, model->m_vb.get(), model->m_vcount, bytecode, constants, input, thread_group_size_x);
		factory.FlushToGpu(EGpuFlush::Async);

		// Caches keyed on the model revision (e.g. shadow maps) and structures built from the previous vertex contents are now stale.
		++model->m_revision;
		model->m_ray_tracing.Invalidate(model->rdr());
		model->rdr().SkinnedGeometry().Invalidate(*model.get());
	}

	// Apply 'apply' to every procedural shader in 'object's effective material: its override when present, otherwise its own model nuggets. Throws if there are none.
	static void ForEachProceduralShader(ldraw::LdrObject* object, std::function<void(ProceduralShader&)> const& apply)
	{
		// Only the object's own model and override are updated; children keep their own shaders.
		auto& model = object->m_model;
		if (model == nullptr)
			throw std::invalid_argument("Object has no model with procedural shaders");

		auto updated = 0;
		auto apply_overlays = [&](Material const& mat)
		{
			// Overlay shaders are shared by reference, so each shader receives the same value exactly as the caller supplied it.
			auto const* overlays = mat.Component<materials::ShaderOverlays>();
			if (overlays == nullptr)
				return;

			for (auto const& overlay : overlays->m_overlays)
			{
				// Ignore ordinary overlays that are not procedural.
				auto* procedural = dynamic_cast<ProceduralShader*>(overlay.m_overlay.get());
				if (procedural == nullptr)
					continue;

				apply(*procedural);
				++updated;
			}
		};
		if (object->m_material != nullptr)
		{
			// The renderer replaces all nugget materials with the instance override.
			apply_overlays(*object->m_material.get());
		}
		else
		{
			// Without an override, only the model's own materials supply shaders.
			for (auto* nugget = model->m_nuggets.get(); nugget != nullptr; nugget = nugget->m_next.get())
				apply_overlays(nugget->mat());
		}

		if (updated == 0)
			throw std::invalid_argument("Object has no procedural shaders");
	}

	// Replace the constants of every procedural vertex shader used by the nuggets of 'object'.
	void Context::ObjectProceduralConstants(ldraw::LdrObject* object, std::span<std::byte const> constants)
	{
		// Each shader validates the exact constants size.
		ForEachProceduralShader(object, [&](ProceduralShader& shader)
		{
			// Draws recorded after this use the new block.
			shader.Constants(constants);
		});
	}

	// Replace the buffer at 'slot' of every procedural shader used by the nuggets of 'object'.
	void Context::ObjectProceduralBuffer(ldraw::LdrObject* object, int slot, D3DPtr<ID3D12Resource> buffer)
	{
		// Each shader holds its own reference to the buffer.
		ForEachProceduralShader(object, [&](ProceduralShader& shader)
		{
			// Draws recorded after this bind the new buffer.
			shader.Buffer(slot, buffer);
		});
	}

	// Replace the texture at 'slot' of every procedural shader with a forward pixel family used by the nuggets of 'object'.
	void Context::ObjectProceduralTexture(ldraw::LdrObject* object, int slot, Texture2DPtr texture)
	{
		// Only pixel families have texture slots. Other procedural shaders on the object, such as its shadow shader, are left unchanged.
		auto updated = 0;
		ForEachProceduralShader(object, [&](ProceduralShader& shader)
		{
			// Draws recorded after this bind the new texture.
			if (!shader.HasPixelFamily())
				return;

			shader.Texture(slot, texture);
			++updated;
		});
		if (updated == 0)
			throw std::invalid_argument("Object has no procedural shaders with a forward pixel family");
	}

	// Return the buffer at 'slot' of the first procedural shader used by the nuggets of 'object'.
	D3DPtr<ID3D12Resource> Context::ObjectProceduralBuffer(ldraw::LdrObject* object, int slot) const
	{
		// Shaders on one object normally share their buffers, so the first shader is representative.
		auto result = D3DPtr<ID3D12Resource>{};
		auto found = false;
		ForEachProceduralShader(object, [&](ProceduralShader& shader)
		{
			// Later shaders are ignored once the first has been seen.
			if (found)
				return;

			result = shader.Buffer(slot);
			found = true;
		});
		return result;
	}

	// Overwrite part of each distinct slot 0 buffer used by the procedural shaders of 'object'.
	void Context::ObjectProceduralBufferWrite(ldraw::LdrObject* object, size_t offset, std::span<std::byte const> data)
	{
		// Shaders may share one buffer, which needs only one copy.
		auto written = pr::vector<ID3D12Resource*, 4>{};
		ForEachProceduralShader(object, [&](ProceduralShader& shader)
		{
			// Each buffer is written once, by the first shader that binds it.
			auto* buffer = shader.m_buffers[0].get();
			if (std::find(written.begin(), written.end(), buffer) != written.end())
				return;

			shader.BufferWrite(offset, data);
			written.push_back(buffer);
		});
	}

	// Run caller compute once over each distinct slot 0 buffer used by the procedural shaders of 'object'.
	void Context::ObjectProceduralBufferDispatch(ldraw::LdrObject* object, std::span<BYTE const> cs_bytecode, std::span<std::byte const> constants, iv3 groups)
	{
		// Shaders may share one buffer, and a second dispatch would apply the update twice.
		auto dispatched = pr::vector<ID3D12Resource*, 4>{};
		ForEachProceduralShader(object, [&](ProceduralShader& shader)
		{
			// Each buffer is updated once, by the first shader that binds it.
			auto* buffer = shader.m_buffers[0].get();
			if (std::find(dispatched.begin(), dispatched.end(), buffer) != dispatched.end())
				return;

			shader.BufferDispatch(cs_bytecode, constants, groups);
			dispatched.push_back(buffer);
		});
	}

	// Replace the detail-normal layers of every nugget of 'object' that has detail normals.
	void Context::ObjectDetailNormalLayers(ldraw::LdrObject* object, std::span<materials::DetailNormalLayer const> layers, float base_slope_variance)
	{
		// Only the object's own model is updated; children keep their own layers.
		auto& model = object->m_model;
		if (model == nullptr)
			throw std::invalid_argument("Object has no model with detail normals");

		auto updated = 0;
		for (auto* nugget = model->m_nuggets.get(); nugget != nullptr; nugget = nugget->m_next.get())
		{
			// Layers are shared by every copy of the material, including alpha variants, so the material itself is not replaced.
			auto const* detail = nugget->mat().Component<materials::DetailNormals>();
			if (detail == nullptr)
				continue;

			detail->m_layers->Set(layers, base_slope_variance);
			++updated;
		}
		if (updated == 0)
			throw std::invalid_argument("Object has no detail normals");
	}

	// Use 'map' for every nugget of 'object' that has detail normals. Null removes the map.
	void Context::ObjectDetailStrengthMap(ldraw::LdrObject* object, materials::DetailStrengthMapPtr map)
	{
		// Only the object's own model is updated; children keep their own maps.
		auto& model = object->m_model;
		if (model == nullptr)
			throw std::invalid_argument("Object has no model with detail normals");

		auto updated = 0;
		for (auto* nugget = model->m_nuggets.get(); nugget != nullptr; nugget = nugget->m_next.get())
		{
			// The map is held by the shared layers, so every copy of the material uses it.
			auto const* detail = nugget->mat().Component<materials::DetailNormals>();
			if (detail == nullptr)
				continue;

			detail->m_layers->m_strength = map;
			++updated;
		}
		if (updated == 0)
			throw std::invalid_argument("Object has no detail normals");
	}

	// Load/Add ldr objects and return the first object from the script
	template <typename Char>
	ldraw::LdrObject* Context::ObjectCreateLdr(std::basic_string_view<Char> ldr_script, bool file, EEncoding enc, Guid const* context_id, view3d::Includes const* includes)
	{
		// Get the context id for this script
		auto id = context_id ? *context_id : GenerateGUID();

		// Create an include handler
		auto include_handler = IncludeHandler(includes);

		// Load the ldr script
		ldraw::ParseResult output;
		if (file)
		{
			ldraw::SourceFile src{ &id, ldr_script, enc, include_handler };
			output = src.Load(rdr());
		}
		else
		{
			ldraw::SourceString<Char> src{ &id, ldr_script, enc, include_handler };
			output = src.Load(rdr());
		}
		if (output.m_objects.empty())
			return nullptr;

		// Return the first object.
		auto& obj = output.m_objects.front();
		m_sources.Add(obj);
		return obj.get();
	}
	template ldraw::LdrObject* Context::ObjectCreateLdr<wchar_t>(std::wstring_view ldr_script, bool file, EEncoding enc, Guid const* context_id, view3d::Includes const* includes);
	template ldraw::LdrObject* Context::ObjectCreateLdr<char>(std::string_view ldr_script, bool file, EEncoding enc, Guid const* context_id, view3d::Includes const* includes);

	// Load/Add ldr objects and return the first object from the binary script
	ldraw::LdrObject* Context::ObjectCreateLdr(std::span<std::byte const> binary, Guid const* context_id)
	{
		// Get the context id for this script
		auto id = context_id ? *context_id : GenerateGUID();

		// Load the ldr script
		ldraw::ParseResult output;
		ldraw::SourceBinary src{ &id, binary };
		output = src.Load(rdr());
		if (output.m_objects.empty())
			return nullptr;

		// Return the first object.
		auto& obj = output.m_objects.front();
		m_sources.Add(obj);
		return obj.get();
	}

	// Adapt a C texture-resolver callback into the import options the model generator expects.
	// Returns options with no resolver when the callback is empty, so formats holding plain file paths keep working.
	static ModelGenerator::CreateOptions P3DImportOptions(view3d::ResolveTextureCB tex_resolver)
	{
		ModelGenerator::CreateOptions opts = {};
		if (!tex_resolver)
			return opts;

		opts.m_texture_resolver = [tex_resolver](std::string_view texture_id) -> std::span<uint8_t const>
		{
			// The callback takes a null-terminated string, and the id comes from a length-delimited field.
			auto id = std::string(texture_id);
			size_t size = 0;
			auto const* data = tex_resolver(id.c_str(), &size);
			return data != nullptr ? std::span<uint8_t const>(data, size) : std::span<uint8_t const>{};
		};
		return opts;
	}

	// Create an LdrObject from the p3d model
	ldraw::LdrObject* Context::ObjectCreateP3D(char const* name, Colour32 colour, std::filesystem::path const& p3d_filepath, view3d::ResolveTextureCB tex_resolver, Guid const* context_id)
	{
		// Get the context id
		auto id = context_id ? *context_id : GenerateGUID();

		// Create an ldr object
		auto opts = P3DImportOptions(tex_resolver);
		auto obj = ldraw::CreateP3D(m_rdr, ldraw::ELdrObject::Model, p3d_filepath, &opts, id);
		obj->m_name = name;
		obj->m_base_colour = colour;
		m_sources.Add(obj);
		return obj.get();
	}
	ldraw::LdrObject* Context::ObjectCreateP3D(char const* name, Colour32 colour, std::span<std::byte const> p3d_data, view3d::ResolveTextureCB tex_resolver, Guid const* context_id)
	{
		// Get the context id
		auto id = context_id ? *context_id : pr::GenerateGUID();

		// Create an ldr object
		auto opts = P3DImportOptions(tex_resolver);
		auto obj = rdr12::ldraw::CreateP3D(m_rdr, ldraw::ELdrObject::Model, p3d_data, &opts, id);
		obj->m_name = name;
		obj->m_base_colour = colour;
		m_sources.Add(obj);
		return obj.get();
	}

	// Prepare one model without creating GPU resources.
	void Context::PrepareP3D(PreparedP3D& set, int index, std::span<std::byte const> data, view3d::ResolveTextureCB resolver)
	{
		// Workers can query existing resources and device capabilities without modifying the scene.
		set.Prepare(s_cast<size_t>(index), data, m_rdr, P3DImportOptions(resolver).m_texture_resolver);
	}

	// Upload a prepared model and register its hierarchy synchronously.
	ldraw::LdrObject* Context::ObjectCreatePreparedP3D(PreparedP3D& set, int index, char const* name, Colour32 colour, Guid const& context_id)
	{
		// Release the geometry as soon as the renderer has its own copy.
		auto scene = std::move(set.m_scenes.at(s_cast<size_t>(index)));
		auto opts = ModelGenerator::CreateOptions{};
		opts.m_prepared = &set;
		auto obj = ldraw::CreateP3D(m_rdr, ldraw::ELdrObject::Model, scene, &opts, context_id);
		obj->m_name = name;
		obj->m_base_colour = colour;
		m_sources.Add(obj);
		return obj.get();
	}

	// Wrap a configured sky as a scene object. The sky follows the camera, so it is excluded from bounds, hit tests, and shadow casting.
	static ldraw::LdrObjectPtr CreateSkyObject(std::unique_ptr<game_systems::ProceduralSky> sky, char const* name, Guid const* context_id)
	{
		// The object owns the sky so the shader state lives as long as the model it draws. The interface lets the scene find the sky's cloud shadows.
		auto id = context_id ? *context_id : GenerateGUID();
		auto obj = ldraw::LdrObjectPtr(new ldraw::LdrObject(ldraw::ELdrObject::Custom, nullptr, id), true);
		obj->m_model = sky->m_inst.m_model;
		obj->m_name = name;
		obj->m_sko.Group(ESortGroup::Skybox);
		obj->Flags(ldraw::ELdrFlags::SceneBoundsExclude | ldraw::ELdrFlags::HitTestExclude | ldraw::ELdrFlags::ShadowCastExclude, true);
		obj->m_user_data.get<ICloudSky const*>() = sky.get();

		// The fork lightning strikes are separate instances, added with the background.
		obj->OnAddToScene += [sky = sky.get()](ldraw::LdrObject&, Scene& scene)
		{
			sky->AddStrikesToScene(scene);
		};
		obj->m_user_data.get<std::unique_ptr<game_systems::ProceduralSky>>() = std::move(sky);
		return obj;
	}

	// Create a cube-map background using the sky renderer with the atmosphere fully blended out.
	ldraw::LdrObject* Context::ObjectCreateSkybox(char const* name, TextureCubePtr cube_map, Guid const* context_id)
	{
		// The sky renderer draws at far depth around the camera, so the background is never clipped by the far plane.
		if (!cube_map)
			throw std::invalid_argument("Skybox requires a cube map");

		auto sky = std::make_unique<game_systems::ProceduralSky>(m_rdr);
		sky->Blend(std::move(cube_map), 0.0f, m4x4::Identity(), m4x4::Identity());
		auto obj = CreateSkyObject(std::move(sky), name, context_id);
		m_sources.Add(obj);
		return obj.get();
	}

	// Create an atmospheric sky without temporary textures or application-owned shader state.
	ldraw::LdrObject* Context::ObjectCreateProceduralSky(char const* name, game_systems::ProceduralSkySettings const& settings, Guid const* context_id)
	{
		// Keep ownership local until parameter validation and resource creation have succeeded.
		auto sky = std::make_unique<game_systems::ProceduralSky>(m_rdr);
		sky->Update(settings);
		auto obj = CreateSkyObject(std::move(sky), name, context_id);
		m_sources.Add(obj);
		return obj.get();
	}

	// Update only sun constants; a normal object cannot be reinterpreted as a procedural sky.
	void Context::ObjectUpdateProceduralSky(ldraw::LdrObject* object, game_systems::ProceduralSkySettings const& settings)
	{
		if (!object->m_user_data.has<std::unique_ptr<game_systems::ProceduralSky>>())
			throw std::invalid_argument("The object is not a procedural sky");

		object->m_user_data.get<std::unique_ptr<game_systems::ProceduralSky>>()->Update(settings);
	}

	// Replace the sky's weather map; a normal object cannot be reinterpreted as a procedural sky.
	void Context::ObjectProceduralSkyWeatherSet(ldraw::LdrObject* object, game_systems::WeatherMapPtr weather)
	{
		if (!object->m_user_data.has<std::unique_ptr<game_systems::ProceduralSky>>())
			throw std::invalid_argument("The object is not a procedural sky");

		object->m_user_data.get<std::unique_ptr<game_systems::ProceduralSky>>()->Weather(std::move(weather));
	}

	// Start a fork lightning strike; a normal object cannot be reinterpreted as a procedural sky.
	void Context::ObjectProceduralSkyStrike(ldraw::LdrObject* object, v4 const& ground, uint32_t seed)
	{
		// The strike can replace an older strike whose model a window drew in its last frame. Windows keep their draw lists until their next render,
		// so the windows that draw the sky clear them first, as for removed objects. Captures clear their own draw lists after each face.
		if (!object->m_user_data.has<std::unique_ptr<game_systems::ProceduralSky>>())
			throw std::invalid_argument("The object is not a procedural sky");

		for (auto* wnd : m_windows)
		{
			// Only windows that draw the sky can refer to its strikes
			if (wnd->Has(object, true))
				wnd->m_scene.ClearDrawlists();
		}
		object->m_user_data.get<std::unique_ptr<game_systems::ProceduralSky>>()->Strike(ground, seed);
	}

	// Read the strikes' dazzle; a normal object cannot be reinterpreted as a procedural sky.
	float Context::ObjectProceduralSkyDazzle(ldraw::LdrObject const* object, double lightning_time, Camera const& camera, float away_scale) const
	{
		if (!object->m_user_data.has<std::unique_ptr<game_systems::ProceduralSky>>())
			throw std::invalid_argument("The object is not a procedural sky");

		return object->m_user_data.get<std::unique_ptr<game_systems::ProceduralSky>>()->Dazzle(lightning_time, camera, away_scale);
	}

	// Read the strikes' ground lights; a normal object cannot be reinterpreted as a procedural sky.
	std::vector<game_systems::LightningGroundLight> Context::ObjectProceduralSkyGroundLights(ldraw::LdrObject const* object, double lightning_time) const
	{
		if (!object->m_user_data.has<std::unique_ptr<game_systems::ProceduralSky>>())
			throw std::invalid_argument("The object is not a procedural sky");

		return object->m_user_data.get<std::unique_ptr<game_systems::ProceduralSky>>()->GroundLights(lightning_time);
	}

	// Read whether any strike is drawn; a normal object cannot be reinterpreted as a procedural sky.
	bool Context::ObjectProceduralSkyLightningVisible(ldraw::LdrObject const* object, double lightning_time) const
	{
		if (!object->m_user_data.has<std::unique_ptr<game_systems::ProceduralSky>>())
			throw std::invalid_argument("The object is not a procedural sky");

		return object->m_user_data.get<std::unique_ptr<game_systems::ProceduralSky>>()->LightningVisible(lightning_time);
	}

	// Change only the shared sky's blend parameters, retaining the source independently of caller ownership.
	void Context::ObjectBlendProceduralSky(ldraw::LdrObject* object, TextureCubePtr background, float weight, m4x4 const& world_to_sky, m4x4 const& world_to_background)
	{
		if (!object->m_user_data.has<std::unique_ptr<game_systems::ProceduralSky>>())
			throw std::invalid_argument("The object is not a procedural sky");

		object->m_user_data.get<std::unique_ptr<game_systems::ProceduralSky>>()->Blend(std::move(background), weight, world_to_sky, world_to_background);
	}

	// Create rain as a scene object. The rain surrounds whichever camera draws it, so it is excluded from bounds, hit tests, shadows and env map captures.
	ldraw::LdrObject* Context::ObjectCreateRain(char const* name, game_systems::RainSettings const& settings, Guid const* context_id)
	{
		// Keep ownership local until parameter validation and resource creation have succeeded.
		auto rain = std::make_unique<game_systems::Rain>(m_rdr);
		rain->Update(settings);

		// The object owns the rain so the shader state lives as long as the model it draws.
		auto id = context_id ? *context_id : GenerateGUID();
		auto obj = ldraw::LdrObjectPtr(new ldraw::LdrObject(ldraw::ELdrObject::Custom, nullptr, id), true);
		obj->m_model = rain->m_inst.m_model;
		obj->m_name = name;
		obj->Flags(ldraw::ELdrFlags::SceneBoundsExclude | ldraw::ELdrFlags::HitTestExclude | ldraw::ELdrFlags::ShadowCastExclude | ldraw::ELdrFlags::EnvMapCaptureExclude, true);
		obj->m_user_data.get<std::unique_ptr<game_systems::Rain>>() = std::move(rain);
		m_sources.Add(obj);
		return obj.get();
	}

	// Update the rain; a normal object cannot be reinterpreted as rain.
	void Context::ObjectUpdateRain(ldraw::LdrObject* object, game_systems::RainSettings const& settings)
	{
		if (!object->m_user_data.has<std::unique_ptr<game_systems::Rain>>())
			throw std::invalid_argument("The object is not rain");

		object->m_user_data.get<std::unique_ptr<game_systems::Rain>>()->Update(settings);
	}

	// The inputs to 'EditModel'. 'factory' records the geometry uploads; its owner decides when they are submitted.
	struct EditModelArgs
	{
		view3d::EditObjectCB& edit_cb;
		ResourceFactory& factory;
	};

	// Modify an ldr object using a callback to populate the model data.
	static void __stdcall EditModel(void* ctx, Model* model, Renderer&)
	{
		using namespace pr::rdr12;
		auto& args = *static_cast<EditModelArgs*>(ctx);
		auto& edit_cb = args.edit_cb;
		auto& factory = args.factory;

		// Thread local storage for editing dynamic models
		thread_local static pr::vector<view3d::Vertex>         cache_vbuf;
		thread_local static pr::vector<uint16_t>               cache_ibuf;
		thread_local static pr::vector<view3d::Nugget>         cache_nbuf;

		if (!model)
			throw std::runtime_error("model is null");

		auto& vbuf = cache_vbuf;
		auto& ibuf = cache_ibuf;
		auto& nbuf = cache_nbuf;

		// Create buffers to be filled by the user callback
		// Note: We can't fill the buffers with the existing model data because that requires
		// reading from video memory (slow, or not possible for some model types).
		vbuf.resize(s_cast<size_t>(model->m_vcount));
		ibuf.resize(s_cast<size_t>(model->m_icount));
		nbuf.resize(0);

#if 0
		// If the model already has nuggets, initialise 'nbuf' with them
		if (!model->m_nuggets.empty())
		{
			auto ValueOrDefault = [](auto* v, decltype(*v) d) -> decltype(*v) { return v ? *v : d; };

			for (auto& nug : model->m_nuggets)
			{
				auto& base_colour = material_component_or_default<materials::BaseColour>(nug.Material());
				auto& reflectivity = material_component_or_default<materials::Reflectivity>(nug.Material());
				nbuf.push_back(view3d::Nugget{
					.m_topo = static_cast<view3d::ETopo>(nug.m_topo),
					.m_geom = static_cast<view3d::EGeom>(nug.m_geom),
					.m_tex_diffuse = base_colour.m_tex_diffuse.get(),
					.m_sam_diffuse = base_colour.m_sam_diffuse.get(),
					.m_shaders = {},
					.m_v0 = s_cast<int>(nug.m_vrange.begin()),
					.m_v1 = s_cast<int>(nug.m_vrange.end()),
					.m_i0 = s_cast<int>(nug.m_irange.begin()),
					.m_i1 = s_cast<int>(nug.m_irange.end()),
					.m_nflags = static_cast<view3d::ENuggetFlag>(nug.m_nflags),
					.m_cull_mode = static_cast<view3d::ECullMode>(ValueOrDefault(nug.m_pso.Find<EPipeState::CullMode>(), D3D12_CULL_MODE(0))),
					.m_fill_mode = static_cast<view3d::EFillMode>(ValueOrDefault(nug.m_pso.Find<EPipeState::FillMode>(), D3D12_FILL_MODE(0))),
					.m_tint = To<view3d::Colour>(base_colour.m_tint),
					.m_rel_reflec = reflectivity.m_rel_reflec,

				});
			}
		}
#endif

		// Get the user to generate/update the model
		auto add_nugget = view3d::AddNuggetCB{ &nbuf, [](void* ctx, view3d::Nugget const& n) { static_cast<pr::vector<view3d::Nugget>*>(ctx)->push_back(n); } };
		auto [new_vcount, new_icount] = edit_cb(isize(vbuf), isize(ibuf), vbuf.data(), ibuf.data(), add_nugget);

		// Sanity check results
		if (new_vcount > isize(vbuf)) throw std::runtime_error("Dynamic model buffer overrun (v-buf)");
		if (new_icount > isize(ibuf)) throw std::runtime_error("Dynamic model buffer overrun (i-buf)");

		{// Update the model geometry
			// An empty edit has no upload footprint to map; it only clears the bounds and nuggets.
			model->m_bbox.reset();
			if (new_vcount != 0)
			{
				auto update_v = model->UpdateVertices(factory.CmdList(), factory.UploadBuffer(), { 0, new_vcount });
				auto vin = vbuf.data();
				auto vout = update_v.ptr<Vert>();
				for (int i = 0; i != new_vcount; ++i, ++vin)
				{
					SetPCNT(*vout++, To<v4>(vin->pos), Colour(vin->col), To<v4>(vin->norm), To<v2>(vin->tex));
					Grow(model->m_bbox, To<v4>(vin->pos));
				}
				update_v.Commit();
			}
			if (new_icount != 0)
			{
				auto update_i = model->UpdateIndices(factory.CmdList(), factory.UploadBuffer(), { 0, new_icount });
				auto iin = ibuf.data();
				auto iout = update_i.ptr<uint16_t>();
				for (int i = 0; i != new_icount; ++i, ++iin)
				{
					*iout++ = *iin;
				}
				update_i.Commit();
			}
		}

		// Update the model nuggets
		model->DeleteNuggets();
		for (auto& nug : nbuf)
		{
			auto tint = nug.m_tint != 0 ? To<Colour>(nug.m_tint) : Colour32White;

			auto n = NuggetDesc{};
			n.m_topo = static_cast<ETopo>(nug.m_topo);
			n.m_geom = static_cast<EGeom>(nug.m_geom);
			n.m_nflags = static_cast<ENuggetFlag>(nug.m_nflags);
			n.mat([&](MaterialSimple& m) { m
				.base_texture(Texture2DPtr(nug.m_tex_diffuse, true), SamplerPtr(nug.m_sam_diffuse, true))
				.base_colour(tint)
				.rel_reflec(nug.m_rel_reflec);
				for (auto& shdr : nug.shader_span())
					m.use_shader_overlay(static_cast<ERenderStep>(shdr.m_rdr_step), ShaderPtr(shdr.m_shader, true));
			});

			if (nug.m_cull_mode != view3d::ECullMode::Default)
				n.m_pso.Set<EPipeState::CullMode>(static_cast<D3D12_CULL_MODE>(nug.m_cull_mode));
			if (nug.m_fill_mode != view3d::EFillMode::Default)
				n.m_pso.Set<EPipeState::FillMode>(static_cast<D3D12_FILL_MODE>(nug.m_fill_mode));

			n.m_vrange = nug.m_v0 < nug.m_v1 ? Range{ nug.m_v0, nug.m_v1 } : Range{ 0, new_vcount };
			n.m_irange = nug.m_i0 < nug.m_i1 ? Range{ nug.m_i0, nug.m_i1 } : Range{ 0, new_icount };
			model->CreateNugget(factory, n);
		}

		// Release memory after large allocations
		if (vbuf.capacity() > 0x100000) vbuf.clear();
		if (ibuf.capacity() > 0x100000) ibuf.clear();
		if (nbuf.capacity() > 0x100000) nbuf.clear();
	}
	ldraw::LdrObject* Context::ObjectCreateByCallback(char const* name, Colour32 colour, int vcount, int icount, int ncount, view3d::EditObjectCB edit_cb, Guid const& context_id)
	{
		// The initial geometry is submitted after the model's own creation work, when this factory goes out of scope.
		ResourceFactory factory(m_rdr);
		auto args = EditModelArgs{ edit_cb, factory };
		auto obj = ldraw::CreateEditCB(m_rdr, ldraw::ELdrObject::Custom, vcount, icount, ncount, { &args, EditModel }, context_id);
		obj->m_name = name;
		obj->m_base_colour = colour;
		m_sources.Add(obj);
		return obj.get();
	}
	void Context::ObjectEdit(ldraw::LdrObject* object, view3d::EditObjectCB edit_cb)
	{
		// The object stays in its windows and the edit is submitted without waiting for the GPU. Graphics queue order makes frames
		// already submitted finish reading the old geometry before the uploads overwrite it. Replaced nuggets release their GPU
		// resources through deferred release, and draw lists are rebuilt on every render, so no window holds the old nuggets.
		auto& factory = UpdateFactory();
		auto args = EditModelArgs{ edit_cb, factory };
		Edit(m_rdr, object, { &args, EditModel });
		factory.FlushToGpu(EGpuFlush::Async);
	}

	// Update the model in an existing object
	template <typename Char>
	void Context::UpdateObject(ldraw::LdrObject* object, std::basic_string_view<Char> ldr_script, ldraw::EUpdateObject flags)
	{
		// Model mutation requires temporary scene removal, but public object identity includes its
		// existing window memberships and they must survive both success and failure.
		auto memberships = DetachObjectFromWindows(m_windows, object);
		auto restore = Scope<void>{[&] { RestoreObjectToWindows(m_windows, memberships, object); }};

		// Update the object model
		// Borrow UTF-8 input and convert wide source text once.
		auto utf8 = std::string{};
		auto source = std::string_view{};
		if constexpr (std::is_same_v<Char, char>)
		{
			source = ldr_script;
		}
		else
		{
			auto bytes = std::string_view(reinterpret_cast<char const*>(ldr_script.data()), ldr_script.size() * sizeof(Char));
			utf8 = ldraw::ToUtf8Source(bytes, EEncoding::utf16_le);
			source = utf8;
		}

		rdr12::ldraw::TextReader reader(source);
		ldraw::Update(m_rdr, object, reader, flags);
	}
	template void Context::UpdateObject<wchar_t>(ldraw::LdrObject* object, std::wstring_view, ldraw::EUpdateObject flags);
	template void Context::UpdateObject<char>(ldraw::LdrObject* object, std::string_view, ldraw::EUpdateObject flags);

	// Delete a single object
	void Context::DeleteObject(ldraw::LdrObject* object)
	{
		// Remove the object from any windows it's in
		for (auto& wnd : m_windows)
			wnd->Remove(object);

		// Delete the object from the object container
		m_sources.Remove(object);
	}

	// Delete all objects
	void Context::DeleteAllObjects()
	{
		// Remove the objects from any windows they're in
		for (auto& wnd : m_windows)
			wnd->RemoveAllObjects();

		// Clear the object container. The unique pointers should delete the objects
		m_sources.ClearAll();
	}

	// Delete all objects with matching ids
	void Context::DeleteAllObjectsById(view3d::GuidPredCB pred)
	{
		// Remove objects from any windows they might be assigned to
		for (auto& wnd : m_windows)
			wnd->Remove(pred, false);

		// Remove sources that match the given set of context ids to delete
		m_sources.Remove(pred);
	}

	// Delete all objects not displayed in any windows
	void Context::DeleteUnused(view3d::GuidPredCB pred)
	{
		// Build a set of context ids that pass 'pred' and are not used in any windows
		GuidSet unused;
		for (auto& src : m_sources.Sources())
		{
			if (!pred(src.first)) continue;
			unused.insert(src.first);
		}
		for (auto& wnd : m_windows)
		{
			for (auto& id : wnd->m_guids)
				unused.erase(id);
		}

		// Remove unused sources
		if (!unused.empty())
		{
			m_sources.Remove([&unused](Guid const& id) { return unused.contains(id); });
		}
	}

	// Enumerate all sources in the store
	void Context::EnumSources(view3d::EnumGuidsCB enum_guids_cb)
	{
		for (auto& pair : m_sources.Sources())
		{
			auto& src = pair.second;
			if (!enum_guids_cb(src->m_context_id))
				return;
		}
	}

	// Return details about a source
	view3d::SourceInfo Context::SourceInfo(Guid const& context_id)
	{
		auto* src = FindSource(context_id);
		if (src == nullptr)
			return {};

		auto text_format = false;
		auto filepath = (wchar_t const*)nullptr;
		if (auto const* file_src = dynamic_cast<ldraw::SourceFile const*>(src))
		{
			filepath = file_src->m_filepath.c_str();
			text_format = file_src->m_text_format;
		}

		return view3d::SourceInfo{
			.m_name = src->m_name.c_str(),
			.m_filepath = filepath,
			.m_context_id = context_id,
			.m_object_count = isize(src->m_output.m_objects),
			.m_text_format = text_format ? 1 : 0,
		};
	}

	// Get/Set the name of a source
	string32 const& Context::SourceName(Guid const& context_id)
	{
		if (auto* src = FindSource(context_id))
			return src->m_name;

		static string32 const null_name = {};
		return null_name;
	}
	void Context::SourceName(Guid const& context_id, std::string_view name)
	{
		if (auto* src = FindSource(context_id))
			src->m_name = name;
	}

	// Create a gizmo object and add it to the gizmo collection
	ldraw::LdrGizmo* Context::GizmoCreate(ldraw::EGizmoMode mode, m4x4 const& o2w)
	{
		return m_sources.CreateGizmo(mode, o2w);
	}

	// Destroy a gizmo
	void Context::GizmoDelete(ldraw::LdrGizmo* gizmo)
	{
		// Remove the gizmo from any windows it's in
		for (auto& wnd : m_windows)
			wnd->Remove(gizmo);

		// Delete the gizmo from the sources
		m_sources.RemoveGizmo(gizmo);
	}

	// Reload sources
	void Context::ReloadScriptSources()
	{
		m_sources.Reload();
	}

	// Reload objects from a source
	void Context::ReloadScriptSources(std::span<Guid const> context_ids)
	{
		m_sources.Reload(context_ids);
	}

	// Poll for changed script source files, and reload any that have changed
	void Context::CheckForChangedSources()
	{
		m_sources.RefreshChangedFiles();
	}

	// Find the source associated with a context id
	ldraw::SourceBase const* Context::FindSource(Guid const& context_id) const
	{
		auto const& srcs = m_sources.Sources();
		auto iter = srcs.find(context_id);
		return iter != std::end(srcs) ? iter->second.get() : nullptr;
	}
	ldraw::SourceBase* Context::FindSource(Guid const& context_id)
	{
		auto& srcs = m_sources.Sources();
		auto iter = srcs.find(context_id);
		return iter != std::end(srcs) ? iter->second.get() : nullptr;
	}

	// Parse error event.
	void Context::OnError(ldraw::ParseErrorEventArgs const& args)
	{
		auto filepath = args.m_loc.m_filepath.generic_string();
		ReportError(args.m_msg.c_str(), filepath.c_str(), args.m_loc.m_line, args.m_loc.m_offset);
	}

	// An event raised during parsing. This is called in the context of the threads that call 'AddFile'. Do not sign up while AddFile calls are running.
	void Context::OnParsingProgress(ldraw::ParsingProgressEventArgs& args)
	{
		auto context_id = args.m_context_id;
		auto filepath = args.m_loc.m_filepath.generic_string();
		auto file_offset = s_cast<int64_t>(args.m_loc.m_offset);
		auto file_size = s_cast<int64_t>(args.m_loc.m_filesize);
		BOOL complete = args.m_complete;
		BOOL cancel = false;
		ParsingProgress(context_id, filepath.c_str(), file_offset, file_size, complete, cancel);
		args.m_cancel = cancel != 0;
	}

	// Store change event. Called before and after a change to the collection of objects in the store.
	void Context::OnStoreChange(ldraw::StoreChangeEventArgs const& args)
	{
		// This method handles a number of use cases:
		//  - A new file is loaded => initiator = NewSource, change_flags = ContentIdAdded|ObjectsAdded
		//  - A file is removed => initiator = SourceRemoved, change_flags = ContentIdRemoved|ObjectsRemoved
		//  - A source is refreshed (via "F5") => initiator = Reload, change_flags = ObjectsAdded|ObjectsRemoved
		//  - A streaming source receives data => initiator = AppendData, change_flags = ObjectsAdded
		// Note: these events (before and after) occur after the parsing is complete, so there is typically not long between them.

		if (args.m_before)
		{
			// Remove items if:
			// - the source was removed completely,
			// - this is a reload,
			// - this is a clear command processed during an update from a stream source
			if (args.m_initiator == ldraw::EStoreChangeInitiator::SourceRemoved ||
				args.m_initiator == ldraw::EStoreChangeInitiator::Reload ||
				(args.m_initiator == ldraw::EStoreChangeInitiator::StreamData && AllSet(args.m_change_flags, ldraw::EStoreChangeFlags::ObjectsRemoved)))
			{
				auto keep_context_ids =
					args.m_initiator == ldraw::EStoreChangeInitiator::Reload ||
					args.m_initiator == ldraw::EStoreChangeInitiator::StreamData;

				// Remove objects from any windows they might be in
				for (auto& wnd : m_windows)
					wnd->Remove({ &args.m_context_ids, ldraw::MatchContextIdInSpan }, keep_context_ids);
			}
		}
		else // after
		{
			// Automatically add objects if:
			// - this is a reload, and the source is now updated
			// - this is an update from a stream and new objects were added
			if (args.m_initiator == ldraw::EStoreChangeInitiator::Reload ||
				(args.m_initiator == ldraw::EStoreChangeInitiator::StreamData && AllSet(args.m_change_flags, ldraw::EStoreChangeFlags::ObjectsAdded)))
			{
				struct ReAddCtx { std::span<Guid const> ctx_ids; GuidSet const& wnd_ids; };
				auto ReAdd = [](void* ctx, Guid const& id)
				{
					auto& x = *static_cast<ReAddCtx*>(ctx);
					return x.wnd_ids.contains(id) && std::ranges::find(x.ctx_ids, id) != end(x.ctx_ids);
				};

				for (auto& wnd : m_windows)
				{
					// After reload, each window re-adds objects from the previous contexts
					auto ctx = ReAddCtx{ args.m_context_ids, wnd->m_guids };
					wnd->Add(m_sources.Sources(), { &ctx, ReAdd });
				}
			}
		}

		// Notify of updated sources
		auto initiator = static_cast<view3d::EStoreChangeInitiator>(args.m_initiator);
		auto change_flags = static_cast<view3d::EStoreChangeFlags>(args.m_change_flags);
		StoreChange(initiator, change_flags, args.m_context_ids.data(), isize(args.m_context_ids), args.m_before);
	}

	// Process any received commands in the source
	void Context::OnRenderRequest(Guid const& context_id)
	{
		// Invalidate any window that contains 'source'
		for (auto& window : m_windows)
		{
			if (window->m_guids.count(context_id) != 0)
				window->Invalidate();
		}
	}
}
