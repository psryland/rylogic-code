//*********************************************
// View 3d
//  Copyright (c) Rylogic Ltd 2022
//*********************************************
#pragma once
#include "pr/view3d-12/forward.h"
#include "pr/view3d-12/view3d-dll.h"
#include "pr/game-systems/forward.h"
#include "pr/view3d-12/main/renderer.h"
#include "pr/view3d-12/resource/resource_factory.h"
#include "pr/view3d-12/ldraw/ldraw_parsing.h"
#include "view3d-12/src/ldraw/sources/ldraw_sources.h"
#include "view3d-12/src/dll/dll_forward.h"

namespace pr::rdr12
{
	// The compiled pipeline for one vertex generator shader.
	struct VertexGeneratorPipeline
	{
		D3DPtr<ID3D12RootSignature> m_root_signature;
		D3DPtr<ID3D12PipelineState> m_pipeline;
	};

	// Cached vertex generator pipelines.
	struct VertexGenerators
	{
		// Pipelines keyed on the shader bytecode plus a trailing byte that is 1 when the root signature has the t0 input.
		std::unordered_map<std::string, VertexGeneratorPipeline> m_pipelines;
	};

	struct Context : ldraw::ISourceEvents
	{
		using InitMap = std::unordered_map<view3d::DllHandle, Sub>;
		using WindowCont = std::vector<V3dWindow*>;
		using ScriptSources = rdr12::ldraw::ScriptSources;

		inline static Guid const GuidDemoSceneObjects = { 0xFE51C164, 0x9E57, 0x456F, 0x9D, 0x8D, 0x39, 0xE3, 0xFA, 0xAF, 0xD3, 0xE7 };

		Renderer             m_rdr;      // The renderer
		WindowCont           m_windows;  // The created windows
		ScriptSources        m_sources;  // A container of Ldr objects and a file watcher
		InitMap              m_inits;    // The unique id of each Initialise call, mapped to that caller's 'ReportError' subscription
		VertexGenerators     m_vertex_generators; // Cached vertex generator pipelines. Destroyed before 'm_rdr'.
		std::unique_ptr<ResourceFactory> m_update_factory; // Records in-place model updates that are submitted without waiting for the GPU. Destroyed before 'm_rdr'.
		std::recursive_mutex m_mutex;
		std::thread::id      m_main_thread_id; // The thread that created the context. Initialise and Shutdown calls must be made on this thread.

		explicit Context(HINSTANCE instance);
		Context(Context&&) = delete;
		Context(Context const&) = delete;
		Context& operator=(Context&) = delete;
		Context& operator=(Context const&) = delete;
		~Context();
		
		// Access functions
		Context* This() { return this; }
		Renderer& rdr() { return m_rdr; }

		// The retained factory for in-place model updates. Work recorded into it must be submitted with 'FlushToGpu(EGpuFlush::Async)'.
		ResourceFactory& UpdateFactory();
		// Report an error handled at the DLL API layer
		void ReportAPIError(std::string_view func_name, view3d::Window wnd, std::exception const* ex);

		// Create/Destroy windows
		V3dWindow* WindowCreate(HWND hwnd, view3d::WindowOptions const& opts);
		void WindowDestroy(V3dWindow* window);

		// Global error callback. Can be called in a worker thread context
		MultiCast<view3d::ReportErrorCB, true> ReportError;

		// Event raised when script sources are parsed during adding/updating
		MultiCast<view3d::ParsingProgressCB, true> ParsingProgress;

		// Event raised when the script sources are updated/reloaded
		MultiCast<view3d::StoreChangeCB, true> StoreChange;

		// Load/Add ldraw objects from a script file. Returns the Guid of the context that the objects were added to.
		Guid LoadScriptFile(std::filesystem::path ldr_script, EEncoding enc, Guid const* context_id, PathResolver const& includes, ldraw::AddCompleteCB add_complete);

		// Load/Add ldraw objects from a script string or file. Returns the Guid of the context that the objects were added to.
		template <typename Char>
		Guid LoadScriptString(std::basic_string_view<Char> ldr_script, EEncoding enc, Guid const* context_id, PathResolver const& includes, ldraw::AddCompleteCB add_complete);

		// Load/Add ldraw objects from binary data. Returns the Guid of the context that the objects were added to.
		Guid LoadScriptBinary(std::span<std::byte const> data, Guid const* context_id, ldraw::AddCompleteCB add_complete);

		// Cancel an in-progress load operation. Thread-safe.
		void CancelLoad(Guid const& context_id);

		// Enable/Disable streaming script sources.
		ldraw::EStreamingState StreamingState() const;
		void Streaming(bool enabled, uint16_t port);

		// Create an object from geometry
		ldraw::LdrObject* ObjectCreate(char const* name, Colour32 colour, std::span<view3d::Vertex const> verts, std::span<uint16_t const> indices, std::span<view3d::Nugget const> nuggets, Guid const& context_id);
		ldraw::LdrObject* ObjectCreate(char const* name, Colour32 colour, int vertex_count, std::span<view3d::Vertex const> verts, std::span<uint32_t const> indices, std::span<view3d::Nugget const> nuggets, view3d::ObjectCreateOptions const& options, Guid const& context_id);

		// Re-run a compute vertex generator in place over the generated vertex buffer of 'object'. A nonempty 'input' is bound at t0.
		// The work is submitted without waiting. Later rendering on the graphics queue sees the new vertices.
		void ObjectGpuGenerate(ldraw::LdrObject* object, std::span<uint8_t const> bytecode, std::span<std::byte const> constants, std::span<std::byte const> input, int thread_group_size_x);

		// Replace the constants of every procedural vertex shader on the nuggets of 'object'.
		void ObjectProceduralConstants(ldraw::LdrObject* object, std::span<std::byte const> constants);

		// Replace the buffer at 'slot' of every procedural shader on the nuggets of 'object', or unbind it with null.
		void ObjectProceduralBuffer(ldraw::LdrObject* object, int slot, D3DPtr<ID3D12Resource> buffer);

		// Return the buffer at 'slot' of the first procedural shader on the nuggets of 'object', or null if there is none.
		D3DPtr<ID3D12Resource> ObjectProceduralBuffer(ldraw::LdrObject* object, int slot) const;

		// Replace the texture at 'slot' of every procedural shader with a forward pixel family on the nuggets of 'object', or unbind it with null.
		void ObjectProceduralTexture(ldraw::LdrObject* object, int slot, Texture2DPtr texture);

		// Overwrite 'data' at byte 'offset' of each distinct slot 0 buffer bound to the procedural shaders on the nuggets of 'object'.
		void ObjectProceduralBufferWrite(ldraw::LdrObject* object, size_t offset, std::span<std::byte const> data);

		// Run caller compute once over each distinct slot 0 buffer bound to the procedural shaders on the nuggets of 'object'. See ProceduralShader::BufferDispatch.
		void ObjectProceduralBufferDispatch(ldraw::LdrObject* object, std::span<BYTE const> cs_bytecode, std::span<std::byte const> constants, iv3 groups);

		// Replace the detail-normal layers of every nugget of 'object' that has detail normals.
		void ObjectDetailNormalLayers(ldraw::LdrObject* object, std::span<materials::DetailNormalLayer const> layers, float base_slope_variance);
		void ObjectDetailStrengthMap(ldraw::LdrObject* object, materials::DetailStrengthMapPtr map);

		// Load/Add ldr objects and return the first object from the script
		template <typename Char>
		ldraw::LdrObject* ObjectCreateLdr(std::basic_string_view<Char> ldr_script, bool file, EEncoding enc, Guid const* context_id, view3d::Includes const* includes);

		// Load/Add ldr objects and return the first object from the binary script
		ldraw::LdrObject* ObjectCreateLdr(std::span<std::byte const> binary, Guid const* context_id);

		// Create an LdrObject from the p3d model
		ldraw::LdrObject* ObjectCreateP3D(char const* name, Colour32 colour, std::filesystem::path const& p3d_filepath, view3d::ResolveTextureCB tex_resolver, Guid const* context_id);
		ldraw::LdrObject* ObjectCreateP3D(char const* name, Colour32 colour, std::span<std::byte const> p3d_data, view3d::ResolveTextureCB tex_resolver, Guid const* context_id);
		// Prepare one slot without creating scene or GPU resources, then consume it on the render owner.
		void PrepareP3D(PreparedP3D& set, int index, std::span<std::byte const> data, view3d::ResolveTextureCB resolver);
		ldraw::LdrObject* ObjectCreatePreparedP3D(PreparedP3D& set, int index, char const* name, Colour32 colour, Guid const& context_id);

		// Create a camera-centred background that shows a cube map at the far plane, using the cube map's own orientation.
		ldraw::LdrObject* ObjectCreateSkybox(char const* name, TextureCubePtr cube_map, Guid const* context_id);

		// Create or update a Z-up GPU atmosphere; its native owner is tied to the ordinary object lifetime.
		ldraw::LdrObject* ObjectCreateProceduralSky(char const* name, game_systems::ProceduralSkySettings const& settings, Guid const* context_id);
		void ObjectUpdateProceduralSky(ldraw::LdrObject* object, game_systems::ProceduralSkySettings const& settings);

		// Attach or detach the weather map that varies cloud cover across a procedural sky.
		void ObjectProceduralSkyWeatherSet(ldraw::LdrObject* object, game_systems::WeatherMapPtr weather);

		// Start a fork lightning strike in a procedural sky, and read how strongly its strikes dazzle 'camera' and light the ground at a lightning time.
		void ObjectProceduralSkyStrike(ldraw::LdrObject* object, v4 const& ground, uint32_t seed);
		float ObjectProceduralSkyDazzle(ldraw::LdrObject const* object, double lightning_time, Camera const& camera, float away_scale) const;
		std::vector<game_systems::LightningGroundLight> ObjectProceduralSkyGroundLights(ldraw::LdrObject const* object, double lightning_time) const;
		bool ObjectProceduralSkyLightningVisible(ldraw::LdrObject const* object, double lightning_time) const;

		// Change the retained background and direction frames without replacing the scene object.
		void ObjectBlendProceduralSky(ldraw::LdrObject* object, TextureCubePtr background, float weight, m4x4 const& world_to_sky, m4x4 const& world_to_background);

		// Create or update camera-centred rain; its native owner is tied to the ordinary object lifetime.
		ldraw::LdrObject* ObjectCreateRain(char const* name, game_systems::RainSettings const& settings, Guid const* context_id);
		void ObjectUpdateRain(ldraw::LdrObject* object, game_systems::RainSettings const& settings);

		// Modify an ldr object using a callback to populate the model data.
		ldraw::LdrObject* ObjectCreateByCallback(char const* name, Colour32 colour, int vcount, int icount, int ncount, view3d::EditObjectCB edit_cb, Guid const& context_id);
		void ObjectEdit(ldraw::LdrObject* object, view3d::EditObjectCB edit_cb);

		// Update the model in an existing object
		template <typename Char>
		void UpdateObject(ldraw::LdrObject* object, std::basic_string_view<Char> ldr_script, ldraw::EUpdateObject flags);

		// Delete a single object
		void DeleteObject(ldraw::LdrObject* object);

		// Delete all objects
		void DeleteAllObjects();

		// Delete all objects with matching ids
		void DeleteAllObjectsById(view3d::GuidPredCB pred);
		
		// Delete all objects not displayed in any windows
		void DeleteUnused(view3d::GuidPredCB pred);

		// Enumerate all sources in the store
		void EnumSources(view3d::EnumGuidsCB enum_guids_cb);

		// Return details about a source
		view3d::SourceInfo SourceInfo(Guid const& context_id);

		// Get/Set the name of a source
		string32 const& SourceName(Guid const& context_id);
		void SourceName(Guid const& context_id, std::string_view name);

		// Create a gizmo object and add it to the gizmo collection
		ldraw::LdrGizmo* GizmoCreate(ldraw::EGizmoMode mode, m4x4 const& o2w);

		// Destroy a gizmo
		void GizmoDelete(ldraw::LdrGizmo* gizmo);
		
		// Reload file sources
		void ReloadScriptSources();
		void ReloadScriptSources(std::span<Guid const> context_ids);

		// Poll for changed script source files, and reload any that have changed
		void CheckForChangedSources();

	protected:

		// Find the source associated with a context id
		ldraw::SourceBase const* FindSource(Guid const& context_id) const;
		ldraw::SourceBase* FindSource(Guid const& context_id);

		// Parse error event.
		void OnError(ldraw::ParseErrorEventArgs const&) override;

		// An event raised during parsing. This is called in the context of the threads that call 'AddFile'. Do not sign up while AddFile calls are running.
		void OnParsingProgress(ldraw::ParsingProgressEventArgs&) override;

		// Store change event. Called before and after a change to the collection of objects in the store.
		void OnStoreChange(ldraw::StoreChangeEventArgs const&) override;

		// Process any received commands in the source
		void OnRenderRequest(Guid const& context_id) override;
	};
}