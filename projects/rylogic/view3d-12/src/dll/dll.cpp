//*********************************************
// View 3d
//  Copyright (c) Rylogic Ltd 2022
//*********************************************
// The view3d dll is loaded once per application, although an application may have
// multiple windows and may call Initialise/Shutdown a number of times.
// Ldr objects can be created independently to windows. This means we need one global
// context within the dll, one renderer, and one list of objects.
//
// Error/Log handling:
//  Each window represents a separate context from the callers point of view, this
//  means we need an error handler per window. Also, within a window, callers may
//  want to temporarily push a different error handler. Each window maintains a
//  stack of error handlers.
#include "pr/view3d-12/view3d-dll.h"
#include "pr/view3d-12/ldraw/ldraw_ui_script_editor.h"
#include "pr/view3d-12/model/model.h"
#include "pr/view3d-12/model/model_generator.h"
#include "pr/view3d-12/model/pose.h"
#include "pr/view3d-12/material/components/detail_normals.h"
#include "pr/view3d-12/material/components/normal_map.h"
#include "pr/view3d-12/material/components/procedural_surface.h"
#include "pr/view3d-12/resource/stock_resources.h"
#include "pr/view3d-12/resource/resource_factory.h"
#include "pr/view3d-12/texture/texture_desc.h"
#include "pr/view3d-12/texture/texture_2d.h"
#include "pr/view3d-12/texture/texture_loader.h"
#include "pr/view3d-12/texture/texture_cube.h"
#include "pr/game-systems/sky/celestial_clock.h"
#include "pr/game-systems/sky/procedural_sky.h"
#include "pr/game-systems/sky/rain.h"
#include "pr/game-systems/sky/weather_map.h"
#include "pr/game-systems/ocean/ocean_surface.h"
#include "pr/game-systems/atmosphere/atmosphere.h"
#include "pr/game-systems/particles/particle_system.h"
#include "pr/game-systems/particles/particle_presets.h"
#include "game-systems/src/atmosphere/atmosphere_record.h"
#include "pr/view3d-12/population/population.h"
#include "pr/view3d-12/sampler/sampler_desc.h"
#include "pr/view3d-12/sampler/sampler.h"
#include "pr/view3d-12/shaders/shader_procedural.h"
#include "pr/view3d-12/utility/dx9_context.h"
#include "pr/view3d-12/utility/conversion.h"
#include "pr/view3d-12/ldraw/ldraw_object.h"
#include "pr/view3d-12/ldraw/ldraw_gizmo.h"
#include "pr/view3d-12/ldraw/ldraw_reader_text.h"
#include "pr/view3d-12/ldraw/ldraw_reader_binary.h"
#include "view3d-12/src/ldraw/sources/ldraw_sources.h"
#include "view3d-12/src/ldraw/sources/source_base.h"
#include "view3d-12/src/ldraw/sources/source_stream.h"
#include "view3d-12/src/dll/dll_forward.h"
#include "view3d-12/src/dll/context.h"
#include "view3d-12/src/dll/v3d_window.h"

// Shared CPU/HLSL headers define HLSL keyword macros (such as 'semantic') that clash with View3D names, so they come after every other header.
#include "pr/geometry/exclusion_volumes.h"

using namespace pr;
using namespace pr::rdr12;
using namespace pr::view3d;
using pr::compute::EUsage;
using pr::compute::Image;
using pr::compute::ResDesc;
using pr::compute::DIPtoPhysical;
using pr::compute::SamDesc;

// DLL entry point
HINSTANCE g_hInstance;
BOOL APIENTRY DllMain(HINSTANCE hInstance, DWORD ul_reason_for_call, LPVOID)
{
	switch (ul_reason_for_call)
	{
	case DLL_PROCESS_ATTACH: g_hInstance = hInstance; pr::ApplyAssertReportingFromEnvironment(); break;
	case DLL_PROCESS_DETACH: g_hInstance = nullptr; break;
	case DLL_THREAD_ATTACH:  break;
	case DLL_THREAD_DETACH:  break;
	}
	return TRUE;
}

// Global DLL context
static Context* g_ctx = nullptr;
static Context& Dll()
{
	if (g_ctx) return *g_ctx;
	throw std::runtime_error("View3d not initialised");
}

// Types
using LockGuard = std::lock_guard<std::recursive_mutex>;

// Helper macros for exception trapping in API functions
#define DllLockGuard LockGuard lock(Dll().m_mutex)
#define CatchAndReport(func_name, wnd, ret)\
	catch (std::exception const& ex) { Dll().ReportAPIError(std::source_location::current().function_name(), view3d::Window(wnd), &ex); }\
	catch (...)                      { Dll().ReportAPIError(std::source_location::current().function_name(), view3d::Window(wnd), nullptr); }\
	return ret

// Dll Context ****************************

// Initialise calls are reference counted and must be matched with Shutdown calls.
// The first Initialise call binds the dll context to the calling thread. Later Initialise calls, and all Shutdown calls, must be made on that thread
// until the last Shutdown call destroys the context. 'global_error_cb' receives initialisation errors and, until the matching Shutdown call, errors
// associated with the dll.
VIEW3D_API DllHandle  __stdcall View3D_Initialise(view3d::ReportErrorCB global_error_cb)
{
	try
	{
		// Create the dll context on the first call. Otherwise, reject callers on other threads because the renderer is bound to its creating thread.
		if (g_ctx == nullptr)
			g_ctx = new Context(g_hInstance);
		else if (std::this_thread::get_id() != g_ctx->m_main_thread_id)
			throw std::runtime_error("View3D is already initialised on a different thread. All clients must use the thread that first initialised View3D");

		// Generate a unique handle per Initialise call, used to match up with Shutdown calls.
		// Lock the context, because API calls from other threads read 'm_inits' under the context mutex.
		static DllHandle handles = nullptr;
		DllLockGuard;
		auto handle = ++handles;
		g_ctx->m_inits[handle] = g_ctx->ReportError += global_error_cb;
		return handle;
	}
	catch (std::exception const& e)
	{
		global_error_cb(std::format("Failed to initialise View3D.\nReason: {}\n", e.what()).c_str(), "", 0, 0);
		return nullptr;
	}
	catch (...)
	{
		global_error_cb("Failed to initialise View3D.\nReason: An unknown exception occurred\n", "", 0, 0);
		return nullptr;
	}
}
VIEW3D_API void __stdcall View3D_Shutdown(DllHandle context)
{
	// Ignore calls after the context is destroyed, and reject calls from other threads (see View3D_Initialise)
	if (!g_ctx)
		return;
	if (std::this_thread::get_id() != g_ctx->m_main_thread_id)
	{
		g_ctx->ReportError("View3D_Shutdown failed.\nShutdown must be called on the thread that first initialised View3D\n", "", 0, 0);
		return;
	}

	// Release this caller's handle and its error callback, because the caller may destroy the callback's context after Shutdown returns
	{
		DllLockGuard;
		auto it = g_ctx->m_inits.find(context);
		if (it == g_ctx->m_inits.end())
			return;

		g_ctx->ReportError -= it->second;
		g_ctx->m_inits.erase(it);
		if (!g_ctx->m_inits.empty())
			return;
	}

	// Destroy the context once the last client has shut down
	delete g_ctx;
	g_ctx = nullptr;
}

// Acquire an independent COM reference so the device can safely outlive the View3D renderer.
VIEW3D_API void* __stdcall View3D_DeviceLeaseAcquire(DllHandle context)
{
	try
	{
		DllLockGuard;
		if (!Dll().m_inits.contains(context))
			throw std::runtime_error("Invalid View3D context");

		auto device = Dll().rdr().D3DDevice();
		device->AddRef();
		return device;
	}
	CatchAndReport(View3D_DeviceLeaseAcquire, , nullptr);
}

// Hand out an owned reference to the fence that the graphics queue signals at sync points.
VIEW3D_API void* __stdcall View3D_GfxQueueFenceAcquire(DllHandle context)
{
	try
	{
		DllLockGuard;
		if (!Dll().m_inits.contains(context))
			throw std::runtime_error("Invalid View3D context");

		auto* fence = Dll().rdr().GfxQueueFence();
		fence->AddRef();
		return fence;
	}
	CatchAndReport(View3D_GfxQueueFenceAcquire, , nullptr);
}

// Signal the graphics queue fence after all work submitted so far, and return the value it will reach.
VIEW3D_API uint64_t __stdcall View3D_GfxQueueSyncPointAdd(DllHandle context)
{
	try
	{
		DllLockGuard;
		if (!Dll().m_inits.contains(context))
			throw std::runtime_error("Invalid View3D context");

		return Dll().rdr().AddDeferredSyncPoint();
	}
	CatchAndReport(View3D_GfxQueueSyncPointAdd, , 0);
}

// Query the removal reason while pinning the process-global context against concurrent shutdown.
VIEW3D_API HRESULT __stdcall View3D_DeviceRemovedReasonGet(DllHandle context)
{
	try
	{
		DllLockGuard;
		if (!Dll().m_inits.contains(context))
			return E_HANDLE;

		return Dll().rdr().D3DDevice()->GetDeviceRemovedReason();
	}
	catch (...)
	{
		return E_HANDLE;
	}
}

// Capture DRED evidence on demand so a preflight removal check remains as actionable as an API failure.
VIEW3D_API view3d::StrView __stdcall View3D_DeviceRemovedReportGet(DllHandle context)
{
	static thread_local std::string report;
	try
	{
		DllLockGuard;
		if (!Dll().m_inits.contains(context))
			return {};

		auto device = Dll().rdr().D3DDevice();
		auto reason = device->GetDeviceRemovedReason();
		if (!FAILED(reason))
			return {};

		report = compute::DeviceRemovedReport(device, reason);
		return {report.data(), report.size()};
	}
	catch (...)
	{
		report.clear();
		return {};
	}
}

// Replace the global error handler
VIEW3D_API void __stdcall View3D_GlobalErrorCBSet(view3d::ReportErrorCB error_cb, BOOL add)
{
	try
	{
		DllLockGuard;
		if (add)
			Dll().ReportError += error_cb;
		else
			Dll().ReportError -= error_cb;
	}
	CatchAndReport(View3D_GlobalErrorCBSet, , );
}

// Set the callback for progress events when script sources are loaded or updated
VIEW3D_API void __stdcall View3D_ParsingProgressCBSet(view3d::ParsingProgressCB progress_cb, BOOL add)
{
	try
	{
		DllLockGuard;
		if (add)
			Dll().ParsingProgress += progress_cb;
		else
			Dll().ParsingProgress -= progress_cb;
	}
	CatchAndReport(View3D_ParsingProgressCBSet,,);
}

// Set the callback that is called when the sources are reloaded
VIEW3D_API void __stdcall View3D_StoreChangeCBSet(view3d::StoreChangeCB store_change_cb, BOOL add)
{
	try
	{
		DllLockGuard;
		if (add)
			Dll().StoreChange += store_change_cb;
		else
			Dll().StoreChange -= store_change_cb;
	}
	CatchAndReport(View3D_StoreChangeCBSet,,);
}

// Return the context id for objects created from 'filepath' (if filepath is an existing source)
VIEW3D_API GUID __stdcall View3D_ContextIdFromFilepath(char const* filepath)
{
	try
	{
		DllLockGuard;
		return rdr12::ldraw::ContextIdFromFilepath(filepath ? filepath : "");
	}
	CatchAndReport(View3D_ContextIdFromFilepath,,GuidZero);
}

// Data Sources ***************************

// Create an include handler that can load from directories or embedded resources
static PathResolver GetIncludes(view3d::Includes const* includes)
{
	if (includes == nullptr)
		return {};

	PathResolver inc;
	if (includes->m_include_paths)
		inc.SearchPathList(includes->m_include_paths);

	if (includes->m_module_count != 0)
		inc.ResourceModules(std::initializer_list<HMODULE>(includes->m_modules, includes->m_modules + includes->m_module_count));

	return inc;
}

// Add an ldr script source. This will create all objects with context id 'context_id' (if given, otherwise an id will be created). Concurrent calls are thread safe.
VIEW3D_API GUID __stdcall View3D_LoadScriptFromString(char const* ldr_script, GUID const* context_id, view3d::Includes const* includes, view3d::AddCompleteCB on_add_cb)
{
	try
	{
		// Concurrent entry is allowed
		rdr12::ldraw::AddCompleteCB on_add = on_add_cb
			? rdr12::ldraw::AddCompleteCB(on_add_cb)
			: static_cast<rdr12::ldraw::AddCompleteCB>(nullptr);

		return Dll().LoadScriptString(std::string_view(ldr_script ? ldr_script : ""), EEncoding::utf8, context_id, GetIncludes(includes), on_add);
	}
	CatchAndReport(View3D_LoadScriptFromString, (view3d::Window)nullptr, GuidZero);
}
VIEW3D_API GUID __stdcall View3D_LoadScriptFromFile(char const* ldr_file, GUID const* context_id, view3d::Includes const* includes, view3d::AddCompleteCB on_add_cb)
{
	try
	{
		// Concurrent entry is allowed
		auto on_add = on_add_cb
			? rdr12::ldraw::AddCompleteCB(on_add_cb)
			: static_cast<rdr12::ldraw::AddCompleteCB>(nullptr);

		return Dll().LoadScriptFile(std::filesystem::path(ldr_file ? ldr_file : ""), EEncoding::auto_detect, context_id, GetIncludes(includes), on_add);
	}
	CatchAndReport(View3D_LoadScriptFromFile, (view3d::Window)nullptr, GuidZero);
}

// Cancel an in-progress load operation
VIEW3D_API void __stdcall View3D_CancelLoad(GUID const* context_id)
{
	try
	{
		// Concurrent entry is allowed
		Dll().CancelLoad(*context_id);
	}
	CatchAndReport(View3D_CancelLoad, , );
}

// Enumerate all sources in the store
VIEW3D_API void __stdcall View3D_EnumSources(view3d::EnumGuidsCB enum_guids_cb)
{
	try
	{
		DllLockGuard;
		Dll().EnumSources(enum_guids_cb);
	}
	CatchAndReport(View3D_EnumSources,, );
}

// Reload objects from the source associated with 'context_id'
VIEW3D_API void __stdcall View3D_SourceReload(GUID const& context_id)
{
	try
	{
		DllLockGuard;
		return Dll().ReloadScriptSources({ &context_id, 1 });
	}
	CatchAndReport(View3D_SourceReload, , );
}

// Delete all objects and remove the source associated with 'context_id'
VIEW3D_API void __stdcall View3D_SourceDelete(GUID const& context_id)
{
	try
	{
		DllLockGuard;
		return Dll().DeleteAllObjectsById(GuidPredCB{ (void*)&context_id, [](void* ctx, Guid const& id) { return *static_cast<Guid const*>(ctx) == id; } });
	}
	CatchAndReport(View3D_SourceDelete, , );
}

// Get information about a source
VIEW3D_API view3d::SourceInfo __stdcall View3D_SourceInfo(GUID const& context_id)
{
	try
	{
		DllLockGuard;
		return Dll().SourceInfo(context_id);
	}
	CatchAndReport(View3D_SourceInfo, , {});
}

// Get/Set the name of a source
VIEW3D_API view3d::StrView __stdcall View3D_SourceNameGet(GUID const& context_id)
{
	try
	{
		DllLockGuard;
		auto const& name = Dll().SourceName(context_id);
		return { name.data(), name.size() };
	}
	CatchAndReport(View3D_SourceNameGet, , {});
}
VIEW3D_API void __stdcall View3D_SourceNameSet(GUID const& context_id, char const* name)
{
	try
	{
		DllLockGuard;
		Dll().SourceName(context_id, name ? name : "");
	}
	CatchAndReport(View3D_SourceNameSet,,);
}

// Reload script sources. This will delete all objects associated with the script sources then reload the files creating new objects with the same context ids.
VIEW3D_API void __stdcall View3D_ReloadScriptSources()
{
	try
	{
		DllLockGuard;
		return Dll().ReloadScriptSources();
	}
	CatchAndReport(View3D_ReloadScriptSources,,);
}

// Delete all objects and object sources
VIEW3D_API void __stdcall View3D_DeleteAllObjects()
{
	try
	{
		DllLockGuard;
		Dll().DeleteAllObjects();
	}
	CatchAndReport(View3D_DeleteAllObjects, ,);
}

// Delete all objects matching (or not matching) a context id
VIEW3D_API void __stdcall View3D_DeleteById(view3d::GuidPredCB pred)
{
	try
	{
		DllLockGuard;
		Dll().DeleteAllObjectsById(pred);
	}
	CatchAndReport(View3D_DeleteById, ,);
}

// Delete all objects not displayed in any windows
VIEW3D_API void __stdcall View3D_DeleteUnused(view3d::GuidPredCB pred)
{
	try
	{
		DllLockGuard;
		Dll().DeleteUnused(pred);
	}
	CatchAndReport(View3D_DeleteUnused, ,);
}

// Poll for changed script sources and reload any that have changed
VIEW3D_API void __stdcall View3D_CheckForChangedSources()
{
	try
	{
		DllLockGuard;
		return Dll().CheckForChangedSources();
	}
	CatchAndReport(View3D_CheckForChangedSources,,);
}

// Enable/Disable streaming script sources.
VIEW3D_API EStreamingState __stdcall View3D_StreamingState()
{
	try
	{
		DllLockGuard;
		switch (Dll().StreamingState())
		{
			case rdr12::ldraw::EStreamingState::Disconnected: return view3d::EStreamingState::Disconnected;
			case rdr12::ldraw::EStreamingState::Listening: return view3d::EStreamingState::Listening;
			case rdr12::ldraw::EStreamingState::Connected: return view3d::EStreamingState::Connected;
			default: throw std::runtime_error("Unknown streaming state");
		}
	}
	CatchAndReport(View3D_StreamingState,,view3d::EStreamingState::Disconnected);
}
VIEW3D_API void __stdcall View3D_StreamingEnable(BOOL enable, int port)
{
	try
	{
		DllLockGuard;

		if ((port & 0xFFFF) != port)
			throw std::runtime_error("Invalid port for ldraw streaming");

		return Dll().Streaming(enable != 0, s_cast<uint16_t>(port));
	}
	CatchAndReport(View3D_StreamingEnable,,);
}

// Windows ********************************

// Create/Destroy a window
VIEW3D_API view3d::Window __stdcall View3D_WindowCreate(HWND hwnd, view3d::WindowOptions const& opts)
{
	try
	{
		DllLockGuard;
		return Dll().WindowCreate(hwnd, opts);
	}
	CatchAndReport(View3D_WindowCreate,, nullptr);
}
VIEW3D_API void __stdcall View3D_WindowDestroy(view3d::Window window)
{
	try
	{
		if (window == nullptr)
			return;

		DllLockGuard;
		Dll().WindowDestroy(window);
	}
	CatchAndReport(View3D_WindowDestroy,window,);
}

// Add/Remove a window error callback. Note: The callback function can be called in a worker thread context.
VIEW3D_API void __stdcall View3D_WindowErrorCBSet(view3d::Window window, view3d::ReportErrorCB error_cb, BOOL add)
{
	try
	{
		Validate(window);

		if (add)
			window->ReportError += error_cb;
		else
			window->ReportError -= error_cb;
	}
	CatchAndReport(View3D_WindowErrorCBSet, window, );
}

// Get/Set the window settings (as ldr script string)
VIEW3D_API view3d::StrView __stdcall View3D_WindowSettingsGet(view3d::Window window)
{
	try
	{
		Validate(window);
		auto settings = window->Settings();
		return { settings.data(), settings.size() };
	}
	CatchAndReport(View3D_WindowSettingsGet, window, {});
}
VIEW3D_API void __stdcall View3D_WindowSettingsSet(view3d::Window window, char const* settings)
{
	try
	{
		Validate(window);
		window->Settings(settings ? settings : "");
	}
	CatchAndReport(View3D_WindowSettingsSet, window,);
}

// Query ray tracing capability and the current per-window enable state.
VIEW3D_API view3d::RayTracingInfo __stdcall View3D_WindowRayTracingInfoGet(view3d::Window window)
{
	try
	{
		Validate(window);
		return window->RayTracingInfo();
	}
	CatchAndReport(View3D_WindowRayTracingInfoGet, window, {});
}

// Get the current per-window ray tracing enabled state.
VIEW3D_API BOOL __stdcall View3D_WindowRayTracingEnabledGet(view3d::Window window)
{
	try
	{
		Validate(window);
		return window->RayTracingEnabled();
	}
	CatchAndReport(View3D_WindowRayTracingEnabledGet, window, FALSE);
}

// Set the current per-window ray tracing enabled state.
VIEW3D_API void __stdcall View3D_WindowRayTracingEnabledSet(view3d::Window window, BOOL enable)
{
	try
	{
		Validate(window);

		DllLockGuard;
		window->RayTracingEnabled(enable != 0);
	}
	CatchAndReport(View3D_WindowRayTracingEnabledSet, window,);
}

// Get the ray tracing render settings for this window.
VIEW3D_API view3d::RayTracingProps __stdcall View3D_RayTracingPropertiesGet(view3d::Window window)
{
	try
	{
		Validate(window);

		DllLockGuard;
		auto props = window->RayTracingProperties();
		return view3d::RayTracingProps{
			.m_features = static_cast<view3d::ERayTracingFeature>(props.m_features),
			.m_max_reflection_bounces = props.m_max_reflection_bounces,
		};
	}
	CatchAndReport(View3D_RayTracingPropertiesGet, window, {});
}

// Set the ray tracing render settings for this window.
VIEW3D_API void __stdcall View3D_RayTracingPropertiesSet(view3d::Window window, view3d::RayTracingProps const& props)
{
	try
	{
		Validate(window);

		DllLockGuard;
		auto ray_tracing_props = rdr12::RayTracingProps{};
		ray_tracing_props.m_features = static_cast<rdr12::ERayTracingFeature>(props.m_features);
		ray_tracing_props.m_max_reflection_bounces = props.m_max_reflection_bounces;
		window->RayTracingProperties(ray_tracing_props);
	}
	CatchAndReport(View3D_RayTracingPropertiesSet, window,);
}

// Get the side-by-side stereo settings for this window.
VIEW3D_API view3d::StereoProps __stdcall View3D_StereoGet(view3d::Window window)
{
	try
	{
		Validate(window);

		DllLockGuard;
		return window->Stereo();
	}
	CatchAndReport(View3D_StereoGet, window, {});
}

// Set the side-by-side stereo settings for this window.
VIEW3D_API void __stdcall View3D_StereoSet(view3d::Window window, view3d::StereoProps const& props)
{
	try
	{
		Validate(window);

		DllLockGuard;
		window->Stereo(props);
	}
	CatchAndReport(View3D_StereoSet, window,);
}

// Show or hide the stereo cursor and set its position in 'window' screen space.
VIEW3D_API void __stdcall View3D_StereoCursorSet(view3d::Window window, BOOL visible, view3d::Vec2 ss_point)
{
	try
	{
		Validate(window);

		DllLockGuard;
		window->StereoCursor(visible != 0, To<v2>(ss_point));
	}
	CatchAndReport(View3D_StereoCursorSet, window,);
}

// Return the scene-owned underwater post effect settings through the stable DLL layout.
VIEW3D_API view3d::UnderwaterProps __stdcall View3D_PostEffectUnderwaterGet(view3d::Window window)
{
	try
	{
		Validate(window);
		DllLockGuard;
		auto props = window->PostEffectUnderwater();
		auto result = view3d::UnderwaterProps{
			.m_enabled = props.m_enabled,
			.m_tint = props.m_tint.argb,
			.m_fog_colour = props.m_fog_colour.argb,
			.m_visibility = props.m_visibility,
			.m_distortion_amplitude = props.m_distortion_amplitude,
			.m_distortion_frequency = props.m_distortion_frequency,
			.m_distortion_speed = props.m_distortion_speed,
			.m_surface = To<view3d::Vec4>(props.m_surface),
			.m_fade_depth = props.m_fade_depth,
		};
		static_assert(sizeof(result.m_waterline_offsets) == sizeof(props.m_waterline_offsets));
		std::memcpy(result.m_waterline_offsets, props.m_waterline_offsets.data(), sizeof(result.m_waterline_offsets));
		return result;
	}
	CatchAndReport(View3D_PostEffectUnderwaterGet, window, {});
}

// Set complete validated underwater settings, reporting failure without partially applying them.
VIEW3D_API BOOL __stdcall View3D_PostEffectUnderwaterSet(view3d::Window window, view3d::UnderwaterProps const& props)
{
	try
	{
		Validate(window);
		DllLockGuard;
		auto settings = rdr12::UnderwaterProps{
			.m_enabled = props.m_enabled != FALSE,
			.m_tint = Colour32{props.m_tint},
			.m_fog_colour = Colour32{props.m_fog_colour},
			.m_visibility = props.m_visibility,
			.m_distortion_amplitude = props.m_distortion_amplitude,
			.m_distortion_frequency = props.m_distortion_frequency,
			.m_distortion_speed = props.m_distortion_speed,
			.m_surface = To<v4>(props.m_surface),
			.m_fade_depth = props.m_fade_depth,
		};
		std::memcpy(settings.m_waterline_offsets.data(), props.m_waterline_offsets, sizeof(props.m_waterline_offsets));
		window->PostEffectUnderwater(settings);
		return TRUE;
	}
	CatchAndReport(View3D_PostEffectUnderwaterSet, window, FALSE);
}

// Return the scene-owned ambient occlusion settings through the stable DLL layout.
VIEW3D_API view3d::AmbientOcclusionProps __stdcall View3D_AmbientOcclusionGet(view3d::Window window)
{
	try
	{
		Validate(window);
		DllLockGuard;
		auto props = window->AmbientOcclusion();
		return view3d::AmbientOcclusionProps{
			.m_enabled = props.m_enabled,
			.m_radius = props.m_radius,
			.m_intensity = props.m_intensity,
			.m_falloff = props.m_falloff,
			.m_max_screen_radius = props.m_max_screen_radius,
			.m_quality = static_cast<view3d::EAOQuality>(props.m_quality),
			.m_resolution = static_cast<view3d::EAOResolution>(props.m_resolution),
			.m_debug_view = props.m_debug_view,
		};
	}
	CatchAndReport(View3D_AmbientOcclusionGet, window, {});
}

// Set complete validated ambient occlusion settings, reporting failure without partially applying them.
VIEW3D_API BOOL __stdcall View3D_AmbientOcclusionSet(view3d::Window window, view3d::AmbientOcclusionProps const& props)
{
	try
	{
		Validate(window);
		DllLockGuard;
		window->AmbientOcclusion(rdr12::AmbientOcclusionProps{
			.m_enabled = props.m_enabled != FALSE,
			.m_radius = props.m_radius,
			.m_intensity = props.m_intensity,
			.m_falloff = props.m_falloff,
			.m_max_screen_radius = props.m_max_screen_radius,
			.m_quality = static_cast<rdr12::EAOQuality>(props.m_quality),
			.m_resolution = static_cast<rdr12::EAOResolution>(props.m_resolution),
			.m_debug_view = props.m_debug_view != FALSE,
		});
		return TRUE;
	}
	CatchAndReport(View3D_AmbientOcclusionSet, window, FALSE);
}

// Get/Set the dimensions of the render target
// In set, if 'width' and 'height' are zero, the RT is resized to the associated window automatically.
VIEW3D_API SIZE __stdcall View3D_WindowBackBufferSizeGet(view3d::Window window)
{
	try
	{
		Validate(window);

		DllLockGuard;
		auto area = window->BackBufferSize();
		return To<SIZE>(area);
	}
	CatchAndReport(View3D_WindowBackBufferSizeGet, window, {});
}
VIEW3D_API void __stdcall View3D_WindowBackBufferSizeSet(view3d::Window window, SIZE size, BOOL force_recreate)
{
	try
	{
		Validate(window);

		DllLockGuard;
		window->BackBufferSize(To<iv2>(size), force_recreate != 0);
	}
	CatchAndReport(View3D_WindowBackBufferSizeSet, window,);
}

// Get/Set whether the swap chain owns an output in DXGI exclusive fullscreen mode
VIEW3D_API BOOL __stdcall View3D_WindowFullScreenGet(view3d::Window window)
{
	try
	{
		Validate(window);

		DllLockGuard;
		return window->FullScreen() ? TRUE : FALSE;
	}
	CatchAndReport(View3D_WindowFullScreenGet, window, FALSE);
}
VIEW3D_API void __stdcall View3D_WindowFullScreenSet(view3d::Window window, BOOL fullscreen)
{
	try
	{
		Validate(window);

		DllLockGuard;
		window->FullScreen(fullscreen != FALSE);
	}
	CatchAndReport(View3D_WindowFullScreenSet, window,);
}

// Get/Set the window viewport (and clipping area)
VIEW3D_API view3d::Viewport __stdcall View3D_WindowViewportGet(view3d::Window window)
{
	try
	{
		Validate(window);

		DllLockGuard;
		return window->Viewport();
	}
	CatchAndReport(View3D_WindowViewportGet, window, view3d::Viewport{});
}
VIEW3D_API void __stdcall View3D_WindowViewportSet(view3d::Window window, view3d::Viewport const& vp)
{
	try
	{
		Validate(window);

		DllLockGuard;
		window->Viewport(vp);
	}
	CatchAndReport(View3D_WindowViewportSet, window,);
}

// Set a notification handler for when a window setting changes
VIEW3D_API void __stdcall View3D_WindowSettingsChangedCB(view3d::Window window, view3d::SettingsChangedCB settings_changed_cb, BOOL add)
{
	try
	{
		Validate(window);

		if (add)
			window->OnSettingsChanged += settings_changed_cb;
		else
			window->OnSettingsChanged -= settings_changed_cb;
	}
	CatchAndReport(View3D_WindowSettingsChangedCB, window,);
}

// Add/Remove a callback that is called when the collection of objects associated with 'window' changes
VIEW3D_API void __stdcall View3D_WindowSceneChangedCB(view3d::Window window, view3d::SceneChangedCB scene_changed_cb, BOOL add)
{
	try
	{
		Validate(window);

		if (add)
			window->OnSceneChanged += scene_changed_cb;
		else
			window->OnSceneChanged -= scene_changed_cb;
	}
	CatchAndReport(View3D_WindowSceneChangedCB, window, );
}

// Add/Remove a callback that is called just prior to rendering the window
VIEW3D_API void __stdcall View3D_WindowRenderingCB(view3d::Window window, view3d::RenderingCB rendering_cb, BOOL add)
{
	try
	{
		Validate(window);

		if (add)
			window->OnRendering += rendering_cb;
		else
			window->OnRendering -= rendering_cb;
	}
	CatchAndReport(View3D_WindowRenderingCB, window,);
}

// Add/Remove an object to/from a window
VIEW3D_API void __stdcall View3D_WindowAddObject(view3d::Window window, view3d::Object object)
{
	try
	{
		Validate(window);
		Validate(object);
		
		DllLockGuard;
		window->Add(object);
	}
	CatchAndReport(View3D_WindowAddObject, window,);
}
VIEW3D_API void __stdcall View3D_WindowRemoveObject(view3d::Window window, view3d::Object object)
{
	try
	{
		Validate(window);
		Validate(object);

		DllLockGuard;
		window->Remove(object);
	}
	CatchAndReport(View3D_WindowRemoveObject, window,);
}

// Exchange an attached root for a detached root in one window.
VIEW3D_API void __stdcall View3D_WindowReplaceObject(view3d::Window window, view3d::Object current, view3d::Object replacement)
{
	// Keep membership changes under the same lock as other window operations.
	try
	{
		// Reject invalid handles at the DLL boundary.
		Validate(window);
		Validate(current);
		Validate(replacement);
		DllLockGuard;
		window->Replace(current, replacement);
	}
	CatchAndReport(View3D_WindowReplaceObject, window,);
}

// Add/Remove an gizmo to/from a window
VIEW3D_API void __stdcall View3D_WindowAddGizmo(view3d::Window window, view3d::Gizmo gizmo)
{
	try
	{
		Validate(window);
		Validate(gizmo);
		
		DllLockGuard;
		window->Add(gizmo);
	}
	CatchAndReport(View3D_WindowAddGizmo, window,);
}
VIEW3D_API void __stdcall View3D_WindowRemoveGizmo(view3d::Window window, view3d::Gizmo gizmo)
{
	try
	{
		Validate(window);
		Validate(gizmo);

		DllLockGuard;
		window->Remove(gizmo);
	}
	CatchAndReport(View3D_WindowRemoveGizmo, window,);
}

// Add/Remove objects by context id. This function can be used to add all objects either in, or not in 'context_ids'
VIEW3D_API void __stdcall View3D_WindowAddObjectsById(view3d::Window window, view3d::GuidPredCB pred)
{
	try
	{
		Validate(window);

		DllLockGuard;
		window->Add(Dll().m_sources.Sources(), pred);
	}
	CatchAndReport(View3D_WindowAddObjectsById, window,);
}
VIEW3D_API void __stdcall View3D_WindowRemoveObjectsById(view3d::Window window, view3d::GuidPredCB pred)
{
	try
	{
		Validate(window);

		DllLockGuard;
		window->Remove(pred, false);
	}
	CatchAndReport(View3D_WindowRemoveObjectsById, window,);
}

// Remove all objects 'window'
VIEW3D_API void __stdcall View3D_WindowRemoveAllObjects(view3d::Window window)
{
	try
	{
		Validate(window);

		DllLockGuard;
		window->RemoveAllObjects();
	}
	CatchAndReport(View3D_WindowRemoveAllObjects, window,);
}

// Add/Remove a population to/from a window
VIEW3D_API void __stdcall View3D_WindowAddPopulation(view3d::Window window, view3d::Population population)
{
	try
	{
		Validate(window);
		Validate(population);

		DllLockGuard;
		window->m_scene.AddPopulation(rdr12::PopulationPtr(population, true));
		window->Invalidate();
	}
	CatchAndReport(View3D_WindowAddPopulation, window,);
}
VIEW3D_API void __stdcall View3D_WindowRemovePopulation(view3d::Window window, view3d::Population population)
{
	try
	{
		Validate(window);
		Validate(population);

		DllLockGuard;
		window->m_scene.RemovePopulation(*population);
		window->Invalidate();
	}
	CatchAndReport(View3D_WindowRemovePopulation, window,);
}

// Enumerate the GUIDs associated with 'window'
VIEW3D_API void __stdcall View3D_WindowEnumGuids(view3d::Window window, view3d::EnumGuidsCB enum_guids_cb)
{
	try
	{
		Validate(window);

		DllLockGuard;
		window->EnumGuids(enum_guids_cb);
	}
	CatchAndReport(View3D_WindowEnumGuids, window, );
}

// Enumerate the objects associated with 'window'
VIEW3D_API void __stdcall View3D_WindowEnumObjects(view3d::Window window, view3d::EnumObjectsCB enum_objects_cb)
{
	try
	{
		Validate(window);

		DllLockGuard;
		window->EnumObjects(enum_objects_cb);
	}
	CatchAndReport(View3D_WindowEnumObjects, window, );
}
VIEW3D_API void __stdcall View3D_WindowEnumObjectsById(view3d::Window window, view3d::EnumObjectsCB enum_objects_cb, view3d::GuidPredCB pred)
{
	try
	{
		Validate(window);

		DllLockGuard;
		window->EnumObjects(enum_objects_cb, pred);
	}
	CatchAndReport(View3D_WindowEnumObjectsById, window, );
}

// Return true if 'object' is among 'window's objects
VIEW3D_API BOOL __stdcall View3D_WindowHasObject(view3d::Window window, view3d::Object object, BOOL search_children)
{
	try
	{
		Validate(window);;
		Validate(object);

		DllLockGuard;
		return window->Has(object, search_children != 0);
	}
	CatchAndReport(View3D_WindowHasObject, window, false);
}

// Return the number of objects assigned to 'window'
VIEW3D_API int __stdcall View3D_WindowObjectCount(view3d::Window window)
{
	try
	{
		Validate(window);

		DllLockGuard;
		return window->ObjectCount();
	}
	CatchAndReport(View3D_WindowObjectCount, window, 0);
}

// Return the bounds of a scene
VIEW3D_API view3d::BBox __stdcall View3D_WindowSceneBounds(view3d::Window window, view3d::ESceneBounds bounds, int except_count, GUID const* except)
{
	try
	{
		Validate(window);

		DllLockGuard;
		return To<view3d::BBox>(window->SceneBounds(bounds, except_count, except));
	}
	CatchAndReport(View3D_WindowSceneBounds, window, To<view3d::BBox>(pr::BBox::Unit()));
}

// Render the window
VIEW3D_API void __stdcall View3D_WindowRender(view3d::Window window)
{
	try
	{
		Validate(window);

		DllLockGuard;
		window->Render();
	}
	CatchAndReport(View3D_WindowRender, window,);
}

// Render the window and execute the frame on the GPU without showing it
VIEW3D_API void __stdcall View3D_WindowRenderHidden(view3d::Window window)
{
	try
	{
		Validate(window);

		DllLockGuard;
		window->Render(false);
	}
	CatchAndReport(View3D_WindowRenderHidden, window,);
}

// Start creating the pipeline states that drawing the window's objects would use, on worker threads
VIEW3D_API int __stdcall View3D_WindowPrewarmPipelines(view3d::Window window)
{
	try
	{
		Validate(window);

		DllLockGuard;
		return window->PrewarmPipelines();
	}
	CatchAndReport(View3D_WindowPrewarmPipelines, window, -1);
}

// Get the counters of the pipeline state cache of the window's renderer
VIEW3D_API BOOL __stdcall View3D_WindowPipelineStats(view3d::Window window, view3d::PipelineStats& stats)
{
	try
	{
		Validate(window);

		// The cache locks itself, so the DLL lock is not needed. This lets callers poll while another thread holds the DLL lock.
		auto s = window->rdr().PipeStates().GetStats();
		stats = view3d::PipelineStats{
			.m_created = s.m_created,
			.m_created_ms = s.m_created_ms,
			.m_created_max_ms = s.m_created_max_ms,
			.m_prewarmed = s.m_prewarmed,
			.m_prewarmed_ms = s.m_prewarmed_ms,
			.m_failed = s.m_failed,
			.m_pending = s.m_pending,
			.m_count = s.m_count,
		};
		static_assert(sizeof(view3d::PipelineStats) == 8 * 8, "Must match 'View3d.PipelineStats' in Rylogic.Gfx");
		return TRUE;
	}
	CatchAndReport(View3D_WindowPipelineStats, window, FALSE);
}

// Get the counts of the draws recorded by the window's latest frame
VIEW3D_API BOOL __stdcall View3D_WindowDrawStats(view3d::Window window, view3d::DrawStats& stats)
{
	try
	{
		// The counts are written while a frame is recorded, so read them under the DLL lock.
		Validate(window);

		DllLockGuard;
		auto const& counts = window->m_wnd.m_draw_counts;
		stats = view3d::DrawStats{
			.m_forward = counts.m_forward,
			.m_forward_indirect = counts.m_forward_indirect,
		};
		return TRUE;
	}
	CatchAndReport(View3D_WindowDrawStats, window, FALSE);
}

// Wait for any previous frames to complete rendering within the GPU
VIEW3D_API void __stdcall View3D_WindowGSyncWait(view3d::Window window)
{
	try
	{
		Validate(window);

		DllLockGuard;
		window->GSyncWait();
	}
	CatchAndReport(View3D_WindowPresent, window,);
}

// Replace the swap chain buffers with 'targets'
VIEW3D_API void __stdcall View3D_WindowCustomSwapChain(view3d::Window window, int count, view3d::Texture* targets)
{
	try
	{
		Validate(window);

		DllLockGuard;
		window->CustomSwapChain(std::span<Texture2D*>(targets, s_cast<size_t>(count)));
	}
	CatchAndReport(View3D_WindowCustomSwapChain, window, );
}

// Get the MSAA back buffer (render target + depth stencil)
VIEW3D_API view3d::BackBuffer __stdcall View3D_WindowRenderTargetGet(view3d::Window window)
{
	try
	{
		Validate(window);

		DllLockGuard;
		auto& bb = window->RenderTarget();
		auto sz = SIZE{};
		if (bb.m_render_target)
		{
			auto desc = bb.m_render_target->GetDesc();
			sz.cx = s_cast<int>(desc.Width);
			sz.cy = s_cast<int>(desc.Height);
		}
		return view3d::BackBuffer{
			.m_render_target = bb.m_render_target.get(),
			.m_depth_stencil = bb.m_depth_stencil.get(),
			.m_dim = sz,
		};
	}
	CatchAndReport(View3D_WindowRenderTargetGet, window, {});
}

// Borrow the complete colour output of the last submitted frame rather than the pre-composite MSAA scene target.
VIEW3D_API view3d::BackBuffer __stdcall View3D_WindowFrameOutputGet(view3d::Window window)
{
	try
	{
		Validate(window);
		DllLockGuard;
		auto& bb = window->FrameOutput();
		auto desc = bb.m_render_target->GetDesc();
		return view3d::BackBuffer{
			.m_render_target = bb.m_render_target.get(),
			.m_depth_stencil = nullptr,
			.m_dim = SIZE{ s_cast<LONG>(desc.Width), s_cast<LONG>(desc.Height) },
		};
	}
	CatchAndReport(View3D_WindowFrameOutputGet, window, {});
}

// Call InvalidateRect on the HWND associated with 'window'
VIEW3D_API void __stdcall View3D_WindowInvalidate(view3d::Window window, BOOL erase)
{
	try
	{
		Validate(window);
		window->Invalidate(erase != 0);
	}
	CatchAndReport(View3D_Invalidate, window, );
}

// Call InvalidateRect on the HWND associated with 'window'
VIEW3D_API void __stdcall View3D_WindowInvalidateRect(view3d::Window window, RECT const& rect, BOOL erase)
{
	try
	{
		Validate(window);
		window->InvalidateRect(&rect, erase != 0);
	}
	CatchAndReport(View3D_InvalidateRect, window,);
}

// Register a callback for when the window is invalidated. This can be used to render in response to invalidation, rather than rendering on a polling cycle.
VIEW3D_API void __stdcall View3D_WindowInvalidatedCB(view3d::Window window, view3d::InvalidatedCB invalidated_cb, BOOL add)
{
	try
	{
		Validate(window);

		if (add)
			window->OnInvalidated += invalidated_cb;
		else
			window->OnInvalidated -= invalidated_cb;
	}
	CatchAndReport(View3D_WindowInvalidatedCB, window,);
}

// Clear the 'invalidated' state of the window.
VIEW3D_API void __stdcall View3D_WindowValidate(view3d::Window window)
{
	try
	{
		Validate(window);

		DllLockGuard;
		window->Validate();
	}
	CatchAndReport(View3D_Validate, window, );
}

// Get/Set the window background colour
VIEW3D_API unsigned int __stdcall View3D_WindowBackgroundColourGet(view3d::Window window)
{
	try
	{
		Validate(window);

		DllLockGuard;

		// BackgroundColour() is linear-space (engine convention). Colour::argb() applies the sRGB-encode so the
		// returned ARGB matches what the caller originally supplied via View3D_WindowBackgroundColourSet.
		return window->BackgroundColour().argb().argb;
	}
	CatchAndReport(View3D_WindowBackgroundColourGet, window, 0U);
}
VIEW3D_API void __stdcall View3D_WindowBackgroundColourSet(view3d::Window window, unsigned int argb)
{
	try
	{
		Validate(window);

		DllLockGuard;

		// The caller's ARGB is sRGB-encoded (matches colour pickers and HTML/CSS hex codes). pr::Colour(Colour32)
		// applies the sRGB-decode so the stored value is linear-space (engine convention). The back-buffer RTV is
		// *_UNORM_SRGB cast so the GPU re-encodes on the clear write, producing the original sRGB byte on screen.
		window->BackgroundColour(pr::Colour(Colour32(argb)));
	}
	CatchAndReport(View3D_WindowBackgroundColourSet, window,);
}

// Get/Set the fill mode for the window
VIEW3D_API view3d::EFillMode __stdcall View3D_WindowFillModeGet(view3d::Window window)
{
	try
	{
		Validate(window);

		DllLockGuard;
		return static_cast<view3d::EFillMode>(window->FillMode());
	}
	CatchAndReport(View3D_WindowFillModeGet, window, {});
}
VIEW3D_API void __stdcall View3D_WindowFillModeSet(view3d::Window window, view3d::EFillMode mode)
{
	try
	{
		Validate(window);

		DllLockGuard;
		window->FillMode(static_cast<rdr12::EFillMode>(mode));
	}
	CatchAndReport(View3D_WindowFillModeSet, window,);
}

// Get/Set the cull mode for a faces in window
VIEW3D_API view3d::ECullMode __stdcall View3D_WindowCullModeGet(view3d::Window window)
{
	try
	{
		Validate(window);

		DllLockGuard;
		return static_cast<view3d::ECullMode>(window->CullMode());
	}
	CatchAndReport(View3D_CullModeGet, window, {});
}
VIEW3D_API void __stdcall View3D_WindowCullModeSet(view3d::Window window, view3d::ECullMode mode)
{
	try
	{
		Validate(window);

		DllLockGuard;
		window->CullMode(static_cast<rdr12::ECullMode>(mode));
	}
	CatchAndReport(View3D_CullModeSet, window,);
}

// Get/Set the multi-sampling mode for a window
VIEW3D_API int  __stdcall View3D_MultiSamplingGet(view3d::Window window)
{
	try
	{
		Validate(window);

		DllLockGuard;
		return window->MultiSampling();
	}
	CatchAndReport(View3D_MultiSamplingGet, window, {});
}
VIEW3D_API void __stdcall View3D_MultiSamplingSet(view3d::Window window, int multisampling)
{
	try
	{
		Validate(window);

		DllLockGuard;
		window->MultiSampling(multisampling);
	}
	CatchAndReport(View3D_MultiSamplingSet, window, );
}

// Get/Set the output dither noise amplitude for a window, in 8-bit sRGB steps. Zero disables dithering.
VIEW3D_API float __stdcall View3D_DitherAmountGet(view3d::Window window)
{
	try
	{
		Validate(window);

		DllLockGuard;
		return window->DitherAmount();
	}
	CatchAndReport(View3D_DitherAmountGet, window, {});
}
VIEW3D_API void __stdcall View3D_DitherAmountSet(view3d::Window window, float amount)
{
	try
	{
		Validate(window);

		DllLockGuard;
		window->DitherAmount(amount);
	}
	CatchAndReport(View3D_DitherAmountSet, window, );
}

// Control animation
VIEW3D_API void __stdcall View3D_WindowAnimControl(view3d::Window window, view3d::EAnimCommand command, double time_s)
{
	try
	{
		Validate(window);

		DllLockGuard;
		window->AnimControl(command, seconds_t(time_s));
	}
	CatchAndReport(View3D_WindowAnimControl, window, );
}

// Set the callback for animation events
VIEW3D_API void __stdcall View3D_WindowAnimEventCBSet(view3d::Window window, view3d::AnimationCB anim_cb, BOOL add)
{
	try
	{
		Validate(window);

		DllLockGuard;
		if (add)
			window->OnAnimationEvent += anim_cb;
		else
			window->OnAnimationEvent -= anim_cb;
	}
	CatchAndReport(View3D_AnimationEventCBSet, , );
}

// Get/Set the animation time
VIEW3D_API BOOL __stdcall View3D_WindowAnimating(view3d::Window window)
{
	try
	{
		Validate(window);

		DllLockGuard;
		return window->Animating();
	}
	CatchAndReport(View3D_WindowAnimating, window, FALSE);
}
VIEW3D_API double __stdcall View3D_WindowAnimTimeGet(view3d::Window window)
{
	try
	{
		Validate(window);

		DllLockGuard;
		return window->AnimTime().count();
	}
	CatchAndReport(View3D_WindowAnimTimeGet, window, 0.0f);
}
VIEW3D_API void __stdcall View3D_WindowAnimTimeSet(view3d::Window window, double time_s)
{
	try
	{
		Validate(window);

		DllLockGuard;
		window->AnimTime(seconds_t(time_s));
	}
	CatchAndReport(View3D_WindowAnimTimeSet, window, );
}

// Return the longest time needed to play the animated content (flipbooks, root animations, skinned poses) in 'window' once. Zero if nothing is animated.
VIEW3D_API double __stdcall View3D_WindowAnimationDuration(view3d::Window window)
{
	try
	{
		Validate(window);

		DllLockGuard;
		return window->AnimationDuration().count();
	}
	CatchAndReport(View3D_WindowAnimationDuration, window, 0.0);
}

// Return the DPI of the monitor that 'window' is displayed on
VIEW3D_API view3d::Vec2 __stdcall View3D_WindowDpiScale(view3d::Window window)
{
	try
	{
		Validate(window);

		DllLockGuard;
		return To<view3d::Vec2>(DIPtoPhysical(v2::One(), window->Dpi()));
	}
	CatchAndReport(View3d_WindowDPI, window, {});
}

// Return the event that is signalled when the next render of the window will not block on its back buffer
VIEW3D_API HANDLE __stdcall View3D_WindowFrameReadyEvent(view3d::Window window)
{
	try
	{
		Validate(window);

		DllLockGuard;
		return window->FrameReadyEvent();
	}
	CatchAndReport(View3D_WindowFrameReadyEvent, window, nullptr);
}

// Return the host time the latest render of the window spent blocked waiting for its back buffer
VIEW3D_API double __stdcall View3D_WindowFrameWaitSeconds(view3d::Window window)
{
	try
	{
		Validate(window);

		DllLockGuard;
		return window->FrameWaitSeconds();
	}
	CatchAndReport(View3D_WindowFrameWaitSeconds, window, 0.0);
}

// Set the global environment map for the window
VIEW3D_API void __stdcall View3D_WindowEnvMapSet(view3d::Window window, view3d::CubeMap env_map)
{
	try
	{
		Validate(window);

		DllLockGuard;
		window->EnvMap(env_map);
	}
	CatchAndReport(View3D_WindowEnvMapSet, window, );
}

// Render the window's objects into 'env_map', centred at 'position'
VIEW3D_API void __stdcall View3D_WindowEnvMapCapture(view3d::Window window, view3d::CubeMap env_map, view3d::Vec4 position)
{
	try
	{
		Validate(window);
		if (env_map == nullptr)
			throw std::runtime_error("Environment map is null");

		DllLockGuard;
		window->EnvMapCapture(*env_map, To<v4>(position));
	}
	CatchAndReport(View3D_WindowEnvMapCapture, window, );
}

// Size the window's time-sliced environment map probe, or release it with 'face_size' == 0, and set whether it is enabled
VIEW3D_API void __stdcall View3D_WindowEnvMapProbeSet(view3d::Window window, int face_size, BOOL enabled)
{
	try
	{
		Validate(window);

		DllLockGuard;
		window->EnvMapProbe(face_size, enabled != 0);
	}
	CatchAndReport(View3D_WindowEnvMapProbeSet, window, );
}

// Render the next face of the window's environment map probe
VIEW3D_API void __stdcall View3D_WindowEnvMapProbeUpdate(view3d::Window window, view3d::Vec4 position)
{
	try
	{
		Validate(window);

		DllLockGuard;
		window->EnvMapProbeUpdate(To<v4>(position));
	}
	CatchAndReport(View3D_WindowEnvMapProbeUpdate, window, );
}

// Get/Set the world-space bounds of the captured geometry that reflections correct for parallax
VIEW3D_API view3d::BBox __stdcall View3D_WindowEnvMapParallaxBoundsGet(view3d::Window window)
{
	try
	{
		Validate(window);

		DllLockGuard;
		return To<view3d::BBox>(window->EnvMapParallaxBounds());
	}
	CatchAndReport(View3D_WindowEnvMapParallaxBoundsGet, window, To<view3d::BBox>(pr::BBox::Reset()));
}
VIEW3D_API void __stdcall View3D_WindowEnvMapParallaxBoundsSet(view3d::Window window, view3d::BBox bounds)
{
	try
	{
		Validate(window);

		DllLockGuard;
		window->EnvMapParallaxBounds(To<pr::BBox>(bounds));
	}
	CatchAndReport(View3D_WindowEnvMapParallaxBoundsSet, window, );
}

// Get/Set how wet the window's PBR surfaces are
VIEW3D_API float __stdcall View3D_WindowWetnessGet(view3d::Window window)
{
	try
	{
		Validate(window);

		DllLockGuard;
		return window->Wetness();
	}
	CatchAndReport(View3D_WindowWetnessGet, window, 0.0f);
}
VIEW3D_API void __stdcall View3D_WindowWetnessSet(view3d::Window window, float wetness)
{
	try
	{
		Validate(window);

		DllLockGuard;
		window->Wetness(wetness);
	}
	CatchAndReport(View3D_WindowWetnessSet, window, );
}

// Get/Set the world-space direction that surfaces face to be fully wet
VIEW3D_API view3d::Vec4 __stdcall View3D_WindowWetnessUpGet(view3d::Window window)
{
	try
	{
		Validate(window);

		DllLockGuard;
		return To<view3d::Vec4>(window->WetnessUp());
	}
	CatchAndReport(View3D_WindowWetnessUpGet, window, To<view3d::Vec4>(pr::v4::ZAxis()));
}
VIEW3D_API void __stdcall View3D_WindowWetnessUpSet(view3d::Window window, view3d::Vec4 up)
{
	try
	{
		Validate(window);

		DllLockGuard;
		window->WetnessUp(To<pr::v4>(up));
	}
	CatchAndReport(View3D_WindowWetnessUpSet, window, );
}

// Get/Set the height limit of the window's wetness
VIEW3D_API view3d::Vec2 __stdcall View3D_WindowWetnessCeilingGet(view3d::Window window)
{
	try
	{
		Validate(window);

		DllLockGuard;
		return To<view3d::Vec2>(window->WetnessCeiling());
	}
	CatchAndReport(View3D_WindowWetnessCeilingGet, window, view3d::Vec2{});
}
VIEW3D_API void __stdcall View3D_WindowWetnessCeilingSet(view3d::Window window, view3d::Vec2 ceiling)
{
	try
	{
		Validate(window);

		DllLockGuard;
		window->WetnessCeiling(To<pr::v2>(ceiling));
	}
	CatchAndReport(View3D_WindowWetnessCeilingSet, window, );
}

// Get/Set the world-space plane whose surfaces reflect the rendered scene
VIEW3D_API view3d::Vec4 __stdcall View3D_WindowReflectionPlaneGet(view3d::Window window)
{
	try
	{
		Validate(window);

		DllLockGuard;
		return To<view3d::Vec4>(window->ReflectionPlane());
	}
	CatchAndReport(View3D_WindowReflectionPlaneGet, window, To<view3d::Vec4>(pr::v4::Zero()));
}
VIEW3D_API void __stdcall View3D_WindowReflectionPlaneSet(view3d::Window window, view3d::Vec4 plane)
{
	try
	{
		Validate(window);

		DllLockGuard;
		window->ReflectionPlane(To<pr::v4>(plane));
	}
	CatchAndReport(View3D_WindowReflectionPlaneSet, window, );
}

// Get/Set the bounding radius below which populations are left out of the reflection's mirror view
VIEW3D_API float __stdcall View3D_WindowReflectionMinPopulationRadiusGet(view3d::Window window)
{
	try
	{
		Validate(window);

		DllLockGuard;
		return window->ReflectionMinPopulationRadius();
	}
	CatchAndReport(View3D_WindowReflectionMinPopulationRadiusGet, window, 0.0f);
}
VIEW3D_API void __stdcall View3D_WindowReflectionMinPopulationRadiusSet(view3d::Window window, float radius)
{
	try
	{
		Validate(window);

		DllLockGuard;
		window->ReflectionMinPopulationRadius(radius);
	}
	CatchAndReport(View3D_WindowReflectionMinPopulationRadiusSet, window, );
}

// Get the viewport fractions drawn by the mirror.
VIEW3D_API view3d::Vec2 __stdcall View3D_WindowReflectionResolutionScalesGet(view3d::Window window)
{
	try
	{
		Validate(window);

		DllLockGuard;
		return To<view3d::Vec2>(window->ReflectionResolutionScale());
	}
	CatchAndReport(View3D_WindowReflectionResolutionScalesGet, window, view3d::Vec2{});
}

// Set the viewport fractions drawn by the mirror.
VIEW3D_API void __stdcall View3D_WindowReflectionResolutionScalesSet(view3d::Window window, view3d::Vec2 scale)
{
	try
	{
		Validate(window);

		DllLockGuard;
		window->ReflectionResolutionScale(To<pr::v2>(scale));
	}
	CatchAndReport(View3D_WindowReflectionResolutionScalesSet, window, );
}

// Get/Set the finest population LOD drawn into the reflection's mirror view
VIEW3D_API int __stdcall View3D_WindowReflectionMinPopulationLodGet(view3d::Window window)
{
	try
	{
		Validate(window);

		DllLockGuard;
		return window->ReflectionMinPopulationLod();
	}
	CatchAndReport(View3D_WindowReflectionMinPopulationLodGet, window, 0);
}
VIEW3D_API void __stdcall View3D_WindowReflectionMinPopulationLodSet(view3d::Window window, int lod)
{
	try
	{
		Validate(window);

		DllLockGuard;
		window->ReflectionMinPopulationLod(lod);
	}
	CatchAndReport(View3D_WindowReflectionMinPopulationLodSet, window, );
}

// Enable/Disable the depth buffer
VIEW3D_API BOOL __stdcall View3D_DepthBufferEnabledGet(view3d::Window window)
{
	try
	{
		Validate(window);

		DllLockGuard;
		return window->DepthBufferEnabled();
	}
	CatchAndReport(View3D_DepthBufferEnabledGet, window, TRUE);
}
VIEW3D_API void __stdcall View3D_DepthBufferEnabledSet(view3d::Window window, BOOL enabled)
{
	try
	{
		Validate(window);

		DllLockGuard;
		return window->DepthBufferEnabled(enabled != 0);
	}
	CatchAndReport(View3D_DepthBufferEnabledSet, window,);
}

// Cast a ray into the scene, returning information about what it hit.
// 'rays' - is an input buffer of rays to cast for hit testing
// 'hits' - are the nearest intercepts with the given rays
// 'ray_count' - is the length of the 'rays' array
// 'snap_distance' - the world space distance to snap to
// 'flags' - what can be hit.
// 'objects' - An array of objects to hit test
// 'object_count' - The length of the 'objects' array.
VIEW3D_API void __stdcall View3D_WindowHitTestObjects(view3d::Window window, view3d::HitTestRay const* rays, view3d::HitTestResult* hits, int ray_count, view3d::Object const* objects, int object_count)
{
	try
	{
		Validate(window);

		DllLockGuard;
		window->HitTest({ rays, s_cast<size_t>(ray_count) }, { hits, s_cast<size_t>(ray_count) }, objects, object_count);
	}
	CatchAndReport(View3D_WindowHitTestObjects, window, );
}

// Cast a ray into the scene, returning information about what it hit
// 'rays' - is an input buffer of rays to cast for hit testing
// 'hits' - are the nearest intercepts with the given rays
// 'ray_count' - is the length of the 'rays' array
// 'snap_distance' - the world space distance to snap to
// 'flags' - what can be hit.
// 'context_ids' - context ids for objects to include/exclude from hit testing
// 'include_count' - the number of context ids that should be included
// 'exclude_count' - the number of context ids that should be excluded
// 'include_count+exclude_count' = the length of the 'context_ids' array. If 0, then all context ids are included for hit testing
VIEW3D_API void __stdcall View3D_WindowHitTestByCtx(view3d::Window window, view3d::HitTestRay const* rays, view3d::HitTestResult* hits, int ray_count, view3d::GuidPredCB pred)
{
	try
	{
		Validate(window);

		DllLockGuard;
		auto ray_span = std::span<view3d::HitTestRay const>{ rays, s_cast<size_t>(ray_count) };
		auto hit_results = std::span<view3d::HitTestResult>{ hits, s_cast<size_t>(ray_count) };
		window->HitTest(ray_span, hit_results, pred, 0);
	}
	CatchAndReport(View3D_WindowHitTestByCtx, window, );
}

// Trigger execution of the async hit test rays. Submits GPU work and returns immediately.
VIEW3D_API void __stdcall View3D_HitTestAsync(view3d::Window window)
{
	try
	{
		Validate(window);

		DllLockGuard;
		window->HitTestAsync();
	}
	CatchAndReport(View3D_HitTestAsync, window, );
}

// Add/Remove a callback for receiving async hit test results
VIEW3D_API void __stdcall View3D_HitTestAsyncCBSet(view3d::Window window, view3d::HitTestAsyncCB cb, BOOL add)
{
	try
	{
		Validate(window);
		if (!cb) throw std::runtime_error("Callback function is null");

		DllLockGuard;
		if (add)
			window->OnHitTestAsyncResults += cb;
		else
			window->OnHitTestAsyncResults -= cb;
	}
	CatchAndReport(View3D_HitTestAsyncCBSet, ,);
}

// Add/Update/Remove an async hit test ray.
VIEW3D_API view3d::HitTestRayId __stdcall View3D_HitTestRayUpdate(view3d::Window window, view3d::HitTestRayId id, view3d::HitTestRay const* ray)
{
	try
	{
		Validate(window);

		DllLockGuard;
		return window->HitTestRayUpdate(id, ray);
	}
	CatchAndReport(View3D_HitTestRayUpdate, window, {});
}

// Camera *********************************

// Position the camera and focus distance
VIEW3D_API void __stdcall View3D_CameraPositionSet(view3d::Window window, view3d::Vec4 position, view3d::Vec4 lookat, view3d::Vec4 up)
{
	try
	{
		Validate(window);

		DllLockGuard;
		window->m_scene.m_cam.LookAt(To<v4>(position), To<v4>(lookat), To<v4>(up), true);
	}
	CatchAndReport(View3D_CameraPositionSet, window,);
}

// Get/Set the current camera to world transform
VIEW3D_API view3d::Mat4x4 __stdcall View3D_CameraToWorldGet(view3d::Window window)
{
	try
	{
		Validate(window);

		DllLockGuard;
		return To<view3d::Mat4x4>(window->m_scene.m_cam.CameraToWorld());
	}
	CatchAndReport(View3D_CameraToWorldGet, window, view3d::Mat4x4{});
}
VIEW3D_API void __stdcall View3D_CameraToWorldSet(view3d::Window window, view3d::Mat4x4 const& c2w)
{
	try
	{
		Validate(window);

		DllLockGuard;
		window->m_scene.m_cam.CameraToWorld(To<m4x4>(c2w));
	}
	CatchAndReport(View3D_CameraToWorldSet, window,);
}

// Move the camera to a position that can see the whole scene. Set 'dist' to 0 to preserve the FoV, or a distance to set the FoV
VIEW3D_API void __stdcall View3D_ResetView(view3d::Window window, view3d::Vec4 forward, view3d::Vec4 up, float dist, BOOL preserve_aspect, BOOL commit)
{
	try
	{
		Validate(window);

		DllLockGuard;
		window->ResetView(To<v4>(forward), To<v4>(up), dist, preserve_aspect != 0, commit != 0);
	}
	CatchAndReport(View3D_ResetView, window,);
}

// Reset the camera to view a bbox. Set 'dist' to 0 to preserve the FoV, or a distance to set the FoV
VIEW3D_API void __stdcall View3D_ResetViewBBox(view3d::Window window, view3d::BBox bbox, view3d::Vec4 forward, view3d::Vec4 up, float dist, BOOL preserve_aspect, BOOL commit)
{
	try
	{
		Validate(window);

		DllLockGuard;
		window->ResetView(To<pr::BBox>(bbox), To<v4>(forward), To<v4>(up), dist, preserve_aspect != 0, commit != 0);
	}
	CatchAndReport(View3D_ResetViewBBox, window,);
}

// Enable/Disable orthographic projection
VIEW3D_API BOOL __stdcall View3D_CameraOrthographicGet(view3d::Window window)
{
	try
	{
		Validate(window);

		DllLockGuard;
		return window->Orthographic();
	}
	CatchAndReport(View3D_CameraOrthographicGet, window, FALSE);
}
VIEW3D_API void __stdcall View3D_CameraOrthographicSet(view3d::Window window, BOOL on)
{
	try
	{
		Validate(window);

		DllLockGuard;
		window->Orthographic(on != 0);
	}
	CatchAndReport(View3D_CameraOrthographicSet, window,);
}

// Get/Set the distance to the camera focus point
VIEW3D_API float __stdcall View3D_CameraFocusDistanceGet(view3d::Window window)
{
	try
	{
		Validate(window);

		DllLockGuard;
		return window->FocusDistance();
	}
	CatchAndReport(View3D_CameraFocusDistanceGet, window, 0.0f);
}
VIEW3D_API void __stdcall View3D_CameraFocusDistanceSet(view3d::Window window, float dist)
{
	try
	{
		Validate(window);

		DllLockGuard;
		window->FocusDistance(dist);
	}
	CatchAndReport(View3D_CameraFocusDistanceSet, window,);
}

// Get/Set the camera focus point position
VIEW3D_API view3d::Vec4 __stdcall View3D_CameraFocusPointGet(view3d::Window window)
{
	try
	{
		Validate(window);

		DllLockGuard;
		return To<view3d::Vec4>(window->FocusPoint());
	}
	CatchAndReport(View3D_CameraFocusPointGet, window, {});
}
VIEW3D_API void __stdcall View3D_CameraFocusPointSet(view3d::Window window, view3d::Vec4 position)
{
	try
	{
		Validate(window);

		DllLockGuard;
		window->FocusPoint(To<v4>(position));
	}
	CatchAndReport(View3D_CameraFocusPointSet, window,);
}

// Get/Set bounds on the camera focus point position
VIEW3D_API view3d::BBox __stdcall View3D_CameraFocusBoundsGet(view3d::Window window)
{
	try
	{
		Validate(window);

		DllLockGuard;
		return To<view3d::BBox>(window->FocusBounds());
	}
	CatchAndReport(View3D_CameraFocusBoundsGet, window, To<view3d::BBox>(pr::BBox::Infinity()));
}
VIEW3D_API void __stdcall View3D_CameraFocusBoundsSet(view3d::Window window, view3d::BBox bounds)
{
	try
	{
		Validate(window);

		DllLockGuard;
		window->FocusBounds(To<pr::BBox>(bounds));
	}
	CatchAndReport(View3D_CameraFocusBoundsSet, window,);
}

// Get/Set the aspect ratio for the camera field of view
VIEW3D_API float __stdcall View3D_CameraAspectGet(view3d::Window window)
{
	try
	{
		Validate(window);

		DllLockGuard;
		return window->Aspect();
	}
	CatchAndReport(View3D_CameraAspectGet, window, {});
}
VIEW3D_API void __stdcall View3D_CameraAspectSet(view3d::Window window, float aspect)
{
	try
	{
		Validate(window);

		DllLockGuard;
		window->Aspect(aspect);
	}
	CatchAndReport(View3D_CameraAspectSet, window,);
}

// Get/Set both the X and Y fields of view (i.e. set the aspect ratio)
VIEW3D_API view3d::Vec2 __stdcall View3D_CameraFovGet(view3d::Window window)
{
	try
	{
		Validate(window);

		DllLockGuard;
		return To<view3d::Vec2>(window->Fov());
	}
	CatchAndReport(View3D_CameraFovSet, window, {});
}
VIEW3D_API void __stdcall View3D_CameraFovSet(view3d::Window window, view3d::Vec2 fov)
{
	try
	{
		Validate(window);

		DllLockGuard;
		window->Fov(To<v2>(fov));
	}
	CatchAndReport(View3D_CameraFovSet, window,);
}

// Adjust the FocusDist, FovX, and FovY so that the average FOV equals 'fov'
VIEW3D_API void __stdcall View3D_CameraBalanceFov(view3d::Window window, float fov)
{
	try
	{
		Validate(window);

		DllLockGuard;
		window->BalanceFov(fov);
	}
	CatchAndReport(View3D_CameraBalanceFov, window,);
}

// Get/Set (using fov and focus distance) the size of the perpendicular area visible to the camera at 'dist' (in world space). Use 'focus_dist != 0' to set a specific focus distance
VIEW3D_API view3d::Vec2 __stdcall View3D_CameraViewRectAtDistanceGet(view3d::Window window, float dist)
{
	try
	{
		Validate(window);

		DllLockGuard;
		return To<view3d::Vec2>(window->ViewRectAtDistance(dist));
	}
	CatchAndReport(View3D_ViewArea, window, {});
}
VIEW3D_API void __stdcall View3D_CameraViewRectAtDistanceSet(view3d::Window window, view3d::Vec2 rect, float focus_dist)
{
	try
	{
		Validate(window);

		DllLockGuard;
		window->ViewRectAtDistance(To<v2>(rect), focus_dist);
	}
	CatchAndReport(View3D_CameraViewRectSet, window,);
}

// Get/Set the near and far clip planes for the camera
VIEW3D_API view3d::Vec2 __stdcall View3D_CameraClipPlanesGet(view3d::Window window, EClipPlanes flags)
{
	try
	{
		Validate(window);

		DllLockGuard;
		return To<view3d::Vec2>(window->ClipPlanes(flags));
	}
	CatchAndReport(View3D_CameraClipPlanesGet, window, {});
}
VIEW3D_API void __stdcall View3D_CameraClipPlanesSet(view3d::Window window, float near_, float far_, EClipPlanes flags)
{
	try
	{
		Validate(window);

		DllLockGuard;
		window->ClipPlanes(near_, far_, flags);
	}
	CatchAndReport(View3D_CameraClipPlanesSet, window,);
}

// Get/Set the scene camera lock mask
VIEW3D_API view3d::ECameraLockMask __stdcall View3D_CameraLockMaskGet(view3d::Window window)
{
	try
	{
		Validate(window);

		DllLockGuard;
		return s_cast<view3d::ECameraLockMask>(window->LockMask());
	}
	CatchAndReport(View3D_CameraLockMaskGet, window, {});
}
VIEW3D_API void __stdcall View3D_CameraLockMaskSet(view3d::Window window, view3d::ECameraLockMask mask)
{
	try
	{
		Validate(window);

		DllLockGuard;
		window->LockMask(s_cast<camera::ELockMask>(mask));
	}
	CatchAndReport(View3D_CameraLockMaskSet, window,);
}

// Get/Set the camera align axis
VIEW3D_API view3d::Vec4 __stdcall View3D_CameraAlignAxisGet(view3d::Window window)
{
	try
	{
		Validate(window);

		DllLockGuard;
		return To<view3d::Vec4>(window->AlignAxis());
	}
	CatchAndReport(View3D_CameraAlignAxisGet, window, {});
}
VIEW3D_API void __stdcall View3D_CameraAlignAxisSet(view3d::Window window, view3d::Vec4 axis)
{
	try
	{
		Validate(window);

		DllLockGuard;
		window->AlignAxis(To<v4>(axis));
	}
	CatchAndReport(View3D_CameraAlignAxisSet, window,);
}

// Reset to the default zoom
VIEW3D_API void __stdcall View3D_CameraResetZoom(view3d::Window window)
{
	try
	{
		Validate(window);

		DllLockGuard;
		window->ResetZoom();
	}
	CatchAndReport(View3D_CameraResetZoom, window,);
}

// Get/Set the FOV zoom
VIEW3D_API float __stdcall View3D_CameraZoomGet(view3d::Window window)
{
	try
	{
		Validate(window);

		DllLockGuard;
		return window->Zoom();
	}
	CatchAndReport(View3D_CameraZoomGet, window, {});
}
VIEW3D_API void __stdcall View3D_CameraZoomSet(view3d::Window window, float zoom)
{
	try
	{
		Validate(window);

		DllLockGuard;
		window->Zoom(zoom);
	}
	CatchAndReport(View3D_CameraZoomSet, window,);
}

// Commit the current O2W position as the reference position
VIEW3D_API void __stdcall View3D_CameraCommit(view3d::Window window)
{
	try
	{
		Validate(window);

		DllLockGuard;
		window->m_scene.m_cam.Commit();
	}
	CatchAndReport(View3D_CameraCommit, window,);
}

// Enable / disable the native flight-camera controller.
VIEW3D_API void __stdcall View3D_CameraFlightControl(view3d::Window window, BOOL enable)
{
	try
	{
		Validate(window);

		DllLockGuard;
		window->FlightCameraEnable(enable != 0);
	}
	CatchAndReport(View3D_CameraFlightControl, window,);
}
VIEW3D_API BOOL __stdcall View3D_CameraFlightControlIsEnabled(view3d::Window window)
{
	try
	{
		Validate(window);

		DllLockGuard;
		return window->FlightCameraIsEnabled() ? TRUE : FALSE;
	}
	CatchAndReport(View3D_CameraFlightControlIsEnabled, window, FALSE);
}

// Navigation *****************************

// Direct movement of the camera
VIEW3D_API BOOL __stdcall View3D_Navigate(view3d::Window window, float dx, float dy, float dz)
{
	try
	{
		Validate(window);

		DllLockGuard;
		return window->m_scene.m_cam.Translate(dx, dy, dz);
	}
	CatchAndReport(View3D_Navigate, window, FALSE);
}

// General mouse navigation
// 'ss_pos' is the mouse pointer position in 'window's screen space (i.e. relative to viewport's ScreenW/H)
// 'nav_op' is the navigation type
// 'nav_start_or_end' should be TRUE on mouse down/up events, FALSE for mouse move events
// void OnMouseDown(UINT nFlags, CPoint point) { View3D_MouseNavigate(win, point, nav_op, TRUE); }
// void OnMouseMove(UINT nFlags, CPoint point) { View3D_MouseNavigate(win, point, nav_op, FALSE); } if 'nav_op' is None, this will have no effect
// void OnMouseUp  (UINT nFlags, CPoint point) { View3D_MouseNavigate(win, point, 0, TRUE); }
// BOOL OnMouseWheel(UINT nFlags, short zDelta, CPoint) { if (nFlags == 0) View3D_MouseNavigateZ(win, 0, 0, zDelta / 120.0f); return TRUE; }
VIEW3D_API BOOL __stdcall View3D_MouseNavigate(view3d::Window window, view3d::Vec2 ss_pos, view3d::ENavOp nav_op, BOOL nav_start_or_end)
{
	try
	{
		Validate(window);

		DllLockGuard;
		return window->MouseNavigate(To<v2>(ss_pos), static_cast<camera::ENavOp>(nav_op), nav_start_or_end != 0);
	}
	CatchAndReport(View3D_MouseNavigate, window, FALSE);
}
VIEW3D_API BOOL __stdcall View3D_MouseNavigateZ(view3d::Window window, view3d::Vec2 ss_pos, float delta, BOOL along_ray)
{
	try
	{
		Validate(window);

		DllLockGuard;
		return window->MouseNavigateZ(To<v2>(ss_pos), delta, along_ray != 0);
	}
	CatchAndReport(View3D_MouseNavigate, window, FALSE);
}

// Convert an MK_ macro to a default navigation operation
VIEW3D_API view3d::ENavOp __stdcall View3D_MouseBtnToNavOp(int mk)
{
	return static_cast<view3d::ENavOp>(camera::MouseBtnToNavOp(mk));
}
	
// Convert a length in pixels into a length in normalised screen space
VIEW3D_API view3d::Vec2 __stdcall View3D_PixelsToNSS(view3d::Window window, view3d::Vec2 pixels)
{
	try
	{
		Validate(window);

		DllLockGuard;
		return To<view3d::Vec2>(window->m_scene.m_viewport.PixelsToNSS(To<v2>(pixels)));
	}
	CatchAndReport(View3d_PixelsToNSS, window, {});
}

// Convert a point between 'window' screen space and normalised screen space.
// With a multi-view layout, normalised screen space is local to the view under the screen point, and NSS points map into the first view.
VIEW3D_API view3d::Vec2 __stdcall View3D_SSPointToNSSPoint(view3d::Window window, view3d::Vec2 screen)
{
	try
	{
		Validate(window);

		DllLockGuard;
		return To<view3d::Vec2>(window->SSPointToViewPoint(To<v2>(screen)).m_nss);
	}
	CatchAndReport(View3D_SSPointToNSSPoint, window, view3d::Vec2{});
}
VIEW3D_API view3d::Vec2 __stdcall View3D_NSSPointToSSPoint(view3d::Window window, view3d::Vec2 nss_point)
{
	try
	{
		Validate(window);

		DllLockGuard;
		return To<view3d::Vec2>(window->m_scene.m_viewport.NSSPointToSSPoint(To<v2>(nss_point)));
	}
	CatchAndReport(View3D_NSSPointToSSPoint, window, view3d::Vec2{});
}

// Convert a point between world space and normalised screen space.
// The x,y components of 'screen' should be in normalised screen space, i.e. (-1,-1)->(1,1)
// The z component should be the world space distance from the camera
VIEW3D_API view3d::Vec4 __stdcall View3D_NSSPointToWSPoint(view3d::Window window, view3d::Vec4 screen)
{
	try
	{
		Validate(window);

		DllLockGuard;
		return To<view3d::Vec4>(window->m_scene.m_cam.NSSPointToWSPoint(To<v4>(screen)));
	}
	CatchAndReport(View3D_NSSPointToWSPoint, window, view3d::Vec4());
}
VIEW3D_API view3d::Vec4 __stdcall View3D_WSPointToNSSPoint(view3d::Window window, view3d::Vec4 world)
{
	try
	{
		Validate(window);

		DllLockGuard;
		return To<view3d::Vec4>(window->m_scene.m_cam.WSPointToNSSPoint(To<v4>(world)));
	}
	CatchAndReport(View3D_WSPointToNSSPoint, window, view3d::Vec4{});
}

// Return a point and direction in world space corresponding to a normalised screen space point.
// The x,y components of 'screen' should be in normalised screen space, i.e. (-1,-1)->(1,1)
// The z component should be the world space distance from the camera
VIEW3D_API void __stdcall View3D_NSSPointToWSRay(view3d::Window window, view3d::Vec4 screen, view3d::Vec4& ws_point, view3d::Vec4& ws_direction)
{
	try
	{
		Validate(window);

		DllLockGuard;
		auto [pt, dir] = window->m_scene.m_cam.NSSPointToWSRay(To<v4>(screen));
		ws_point = To<view3d::Vec4>(pt);
		ws_direction = To<view3d::Vec4>(dir);
	}
	CatchAndReport(View3D_NSSPointToWSRay, window,);
}

// Return a point and direction in world space corresponding to a 'window' screen space point.
// 'screen' should be in pixels
VIEW3D_API void __stdcall View3D_SSPointToWSRay(view3d::Window window, view3d::Vec2 screen, view3d::Vec4& ws_point, view3d::Vec4& ws_direction)
{
	try
	{
		Validate(window);

		DllLockGuard;

		// Cast the ray from the eye of the view under the screen point
		auto [view, nss_pt] = window->SSPointToViewPoint(To<v2>(screen));
		auto z = static_cast<float>(window->m_scene.m_cam.FocusDist());
		auto [pt, dir] = window->ViewCamera(view).NSSPointToWSRay(v4{ nss_pt, z, 1 });
		ws_point = To<view3d::Vec4>(pt);
		ws_direction = To<view3d::Vec4>(dir);
	}
	CatchAndReport(View3D_SSPointToWSRay, window,);
}

// Lights *********************************

// Convert between the DLL and renderer light types
static view3d::Light ToDllLight(rdr12::Light const& light)
{
	return view3d::Light {
		.m_position       = To<view3d::Vec4>(light.m_position),
		.m_direction      = To<view3d::Vec4>(light.m_direction),
		.m_type           = s_cast<view3d::ELight>(light.m_type),
		.m_diffuse        = light.m_diffuse.argb,
		.m_specular       = light.m_specular.argb,
		.m_specular_power = light.m_specular_power,
		.m_specular_scale = light.m_specular_scale,
		.m_intensity      = light.m_intensity,
		.m_range          = light.m_range,
		.m_falloff        = light.m_falloff,
		.m_inner_angle    = light.m_inner_angle,
		.m_outer_angle    = light.m_outer_angle,
		.m_cast_shadow    = light.m_cast_shadow,
		.m_shadow_cascades   = light.m_shadow_cascades,
		.m_shadow_resolution = light.m_shadow_resolution,
		.m_shadow_distance   = light.m_shadow_distance,
		.m_shadow_fade_start = light.m_shadow_fade_start,
		.m_cam_relative   = light.m_cam_relative,
		.m_on             = light.m_on,
	};
}
static rdr12::Light ToRdrLight(view3d::Light const& light)
{
	// Validate caller-supplied light positions and shadow layout at the DLL boundary
	if (light.m_position.w != 1.0f)
		throw std::invalid_argument("Light position must have w = 1");
	if (light.m_shadow_cascades < 0 || light.m_shadow_cascades > rdr12::MaxShadowCascades || light.m_shadow_resolution < 0 || !(light.m_shadow_distance >= 0) || !(light.m_shadow_fade_start >= 0))
		throw std::invalid_argument(std::format("Light shadow cascades must be in [0, {}], and the shadow resolution, distance, and fade start must not be negative", rdr12::MaxShadowCascades));

	rdr12::Light result;
	result.m_position       = To<v4>(light.m_position);
	result.m_direction      = To<v4>(light.m_direction);
	result.m_type           = Enum<rdr12::ELight>::From(light.m_type);
	result.m_diffuse        = light.m_diffuse;
	result.m_specular       = light.m_specular;
	result.m_specular_power = light.m_specular_power;
	result.m_specular_scale = light.m_specular_scale;
	result.m_intensity      = light.m_intensity;
	result.m_range          = light.m_range;
	result.m_falloff        = light.m_falloff;
	result.m_inner_angle    = light.m_inner_angle;
	result.m_outer_angle    = light.m_outer_angle;
	result.m_cast_shadow    = light.m_cast_shadow;
	result.m_shadow_cascades   = light.m_shadow_cascades;
	result.m_shadow_resolution = light.m_shadow_resolution;
	result.m_shadow_distance   = light.m_shadow_distance;
	result.m_shadow_fade_start = light.m_shadow_fade_start;
	result.m_cam_relative   = light.m_cam_relative != 0;
	result.m_on             = light.m_on != 0;
	return result;
}

// Throw if 'index' is not a valid scene light index for 'window'
static void ValidateLightIndex(view3d::Window window, int index)
{
	if (index < 0 || index >= window->LightCount())
		throw std::out_of_range(std::format("Light index {} is out of range [0,{})", index, window->LightCount()));
}

// The number of scene lights
VIEW3D_API int __stdcall View3D_LightCount(view3d::Window window)
{
	try
	{
		Validate(window);

		DllLockGuard;
		return window->LightCount();
	}
	CatchAndReport(View3D_LightCount, window, 0);
}

// Get/Set the properties of a scene light
VIEW3D_API view3d::Light __stdcall View3D_LightGet(view3d::Window window, int index)
{
	try
	{
		Validate(window);

		DllLockGuard;
		ValidateLightIndex(window, index);
		return ToDllLight(window->SceneLight(index));
	}
	CatchAndReport(View3D_LightGet, window, {});
}
VIEW3D_API void __stdcall View3D_LightSet(view3d::Window window, int index, view3d::Light const& light)
{
	try
	{
		Validate(window);

		DllLockGuard;
		ValidateLightIndex(window, index);
		window->SceneLight(index, ToRdrLight(light));
	}
	CatchAndReport(View3D_LightSet, window,);
}

// Add a scene light and return its index
VIEW3D_API int __stdcall View3D_LightAdd(view3d::Window window, view3d::Light const& light)
{
	try
	{
		Validate(window);

		DllLockGuard;
		return window->AddLight(ToRdrLight(light));
	}
	CatchAndReport(View3D_LightAdd, window, -1);
}

// Remove a scene light
VIEW3D_API void __stdcall View3D_LightRemove(view3d::Window window, int index)
{
	try
	{
		Validate(window);

		DllLockGuard;
		ValidateLightIndex(window, index);
		window->RemoveLight(index);
	}
	CatchAndReport(View3D_LightRemove, window,);
}

// Get/Set the scene-wide ambient light colour
VIEW3D_API view3d::Colour __stdcall View3D_AmbientGet(view3d::Window window)
{
	try
	{
		Validate(window);

		DllLockGuard;
		return window->Ambient().argb;
	}
	CatchAndReport(View3D_AmbientGet, window, 0);
}
VIEW3D_API void __stdcall View3D_AmbientSet(view3d::Window window, view3d::Colour ambient)
{
	try
	{
		Validate(window);

		DllLockGuard;
		window->Ambient(Colour32(ambient));
	}
	CatchAndReport(View3D_AmbientSet, window,);
}

// Convert shadow settings between the public API and the renderer
static view3d::ShadowSettings ToApi(rdr12::ShadowSettings const& s)
{
	return view3d::ShadowSettings{
		.m_atlas_size = s.m_atlas_size,
		.m_directional_resolution = s.m_directional_resolution,
		.m_far_cascade_resolution = s.m_far_cascade_resolution,
		.m_spot_resolution = s.m_spot_resolution,
		.m_point_resolution = s.m_point_resolution,
		.m_max_shadow_lights = s.m_max_shadow_lights,
		.m_cascade_count = s.m_cascade_count,
		.m_shadow_distance = s.m_shadow_distance,
		.m_cascade_split_blend = s.m_cascade_split_blend,
		.m_first_cascade_distance = s.m_first_cascade_distance,
		.m_filter_size = s.m_filter_size,
		.m_depth_bias = s.m_depth_bias,
		.m_slope_bias = s.m_slope_bias,
		.m_normal_bias = s.m_normal_bias,
		.m_cache_views = s.m_cache_views,
		.m_far_cascade_refresh_interval = s.m_far_cascade_refresh_interval,
		.m_full_rate_cascade_count = s.m_full_rate_cascade_count,
		.m_min_caster_radius_ratio = s.m_min_caster_radius_ratio,
		.m_use_lispsm = s.m_use_lispsm,
	};
}
static rdr12::ShadowSettings ToRdr(view3d::ShadowSettings const& settings)
{
	auto s = rdr12::ShadowSettings{};
	s.m_atlas_size = settings.m_atlas_size;
	s.m_directional_resolution = settings.m_directional_resolution;
	s.m_far_cascade_resolution = settings.m_far_cascade_resolution;
	s.m_spot_resolution = settings.m_spot_resolution;
	s.m_point_resolution = settings.m_point_resolution;
	s.m_max_shadow_lights = settings.m_max_shadow_lights;
	s.m_cascade_count = settings.m_cascade_count;
	s.m_shadow_distance = settings.m_shadow_distance;
	s.m_cascade_split_blend = settings.m_cascade_split_blend;
	s.m_first_cascade_distance = settings.m_first_cascade_distance;
	s.m_filter_size = settings.m_filter_size;
	s.m_depth_bias = settings.m_depth_bias;
	s.m_slope_bias = settings.m_slope_bias;
	s.m_normal_bias = settings.m_normal_bias;
	s.m_cache_views = settings.m_cache_views != 0;
	s.m_far_cascade_refresh_interval = settings.m_far_cascade_refresh_interval;
	if (settings.m_full_rate_cascade_count < 1)
		throw std::invalid_argument("The full rate shadow cascade count must be at least one");

	s.m_full_rate_cascade_count = settings.m_full_rate_cascade_count;
	if (!(settings.m_min_caster_radius_ratio >= 0) || !std::isfinite(settings.m_min_caster_radius_ratio))
		throw std::invalid_argument("Minimum shadow caster radius ratio must be finite and non-negative");

	s.m_min_caster_radius_ratio = settings.m_min_caster_radius_ratio;
	s.m_use_lispsm = settings.m_use_lispsm != 0;
	return s;
}

// Get/Set the scene-wide shadow settings
VIEW3D_API view3d::ShadowSettings __stdcall View3D_ShadowSettingsGet(view3d::Window window)
{
	try
	{
		Validate(window);

		DllLockGuard;
		return ToApi(window->Shadows());
	}
	CatchAndReport(View3D_ShadowSettingsGet, window, view3d::ShadowSettings{});
}
VIEW3D_API void __stdcall View3D_ShadowSettingsSet(view3d::Window window, view3d::ShadowSettings const& settings)
{
	try
	{
		Validate(window);

		DllLockGuard;
		window->Shadows(ToRdr(settings));
	}
	CatchAndReport(View3D_ShadowSettingsSet, window,);
}

// Get/Set the shadow settings used when rendering environment map faces
VIEW3D_API view3d::ShadowSettings __stdcall View3D_EnvMapCaptureShadowsGet(view3d::Window window)
{
	try
	{
		Validate(window);

		DllLockGuard;
		return ToApi(window->EnvMapCaptureShadows());
	}
	CatchAndReport(View3D_EnvMapCaptureShadowsGet, window, view3d::ShadowSettings{});
}
VIEW3D_API void __stdcall View3D_EnvMapCaptureShadowsSet(view3d::Window window, view3d::ShadowSettings const& settings)
{
	try
	{
		Validate(window);

		DllLockGuard;
		window->EnvMapCaptureShadows(ToRdr(settings));
	}
	CatchAndReport(View3D_EnvMapCaptureShadowsSet, window,);
}

// Get/Set whether environment map faces render only the sky
VIEW3D_API BOOL __stdcall View3D_EnvMapCaptureSkyOnlyGet(view3d::Window window)
{
	try
	{
		Validate(window);

		DllLockGuard;
		return window->EnvMapCaptureSkyOnly();
	}
	CatchAndReport(View3D_EnvMapCaptureSkyOnlyGet, window, FALSE);
}
VIEW3D_API void __stdcall View3D_EnvMapCaptureSkyOnlySet(view3d::Window window, BOOL sky_only)
{
	try
	{
		Validate(window);

		DllLockGuard;
		window->EnvMapCaptureSkyOnly(sky_only != 0);
	}
	CatchAndReport(View3D_EnvMapCaptureSkyOnlySet, window,);
}

// Objects ********************************

// Create an object from provided buffers
VIEW3D_API view3d::Object __stdcall View3D_ObjectCreate(char const* name, view3d::Colour colour, int vcount, int icount, int ncount, view3d::Vertex const* verts, UINT16 const* indices, view3d::Nugget const* nuggets, GUID const& context_id)
{
	try
	{
		// Reject malformed public ranges before constructing spans over caller memory.
		DllLockGuard;
		if (vcount < 0 || icount < 0 || ncount < 0)
			throw std::invalid_argument("Object buffer counts cannot be negative");
		if ((vcount != 0 && verts == nullptr) || (icount != 0 && indices == nullptr) || (ncount != 0 && nuggets == nullptr))
			throw std::invalid_argument("Object buffer pointer is null for a nonempty range");

		return Dll().ObjectCreate(name, colour, { verts, s_cast<size_t>(vcount) }, { indices, s_cast<size_t>(icount) }, { nuggets, s_cast<size_t>(ncount) }, context_id);
	}
	CatchAndReport(View3D_ObjectCreate, , nullptr);
}

// Create an object from 32-bit indexed buffered or procedural vertex-ID geometry.
VIEW3D_API view3d::Object __stdcall View3D_ObjectCreateU32(char const* name, view3d::Colour colour, int vcount, int icount, int ncount, view3d::Vertex const* verts, UINT32 const* indices, view3d::Nugget const* nuggets, view3d::ObjectCreateOptions const& options, GUID const& context_id)
{
	try
	{
		// Validate the versioned public descriptor before reading its fields.
		DllLockGuard;
		if (options.m_struct_size != sizeof(options))
			throw std::invalid_argument("ObjectCreateOptions structure size does not match this View3D version");
		if (options.m_version != view3d::ObjectCreateOptions::CurrentVersion)
			throw std::invalid_argument("Unsupported ObjectCreateOptions version");
		if (vcount < 0 || icount < 0 || ncount < 0)
			throw std::invalid_argument("Object buffer counts cannot be negative");
		switch (options.m_vertex_source)
		{
			case view3d::EVertexSource::Buffer:
			case view3d::EVertexSource::ProceduralVertexId:
			{
				// Supplied and procedural-placeholder sources require their declared public vertex array.
				if (vcount != 0 && verts == nullptr)
					throw std::invalid_argument("Object vertex buffer pointer is null for a nonempty range");
				if (options.m_input != nullptr || options.m_input_size != 0)
					throw std::invalid_argument("Only GPU-generated objects accept generator input");
				break;
			}
			case view3d::EVertexSource::GpuGeneratedBuffer:
			{
				// Generated-buffer creation uses vcount as the output count and accepts no CPU vertex payload.
				if (vcount == 0 || icount == 0 || ncount == 0)
					throw std::invalid_argument("GPU-generated objects require nonempty vertex, index, and nugget ranges");
				if (verts != nullptr)
					throw std::invalid_argument("GPU-generated objects do not accept a CPU vertex buffer");
				if ((options.m_input == nullptr) != (options.m_input_size == 0) || options.m_input_size % 4 != 0)
					throw std::invalid_argument("GPU-generated object input must be null with zero size, or a nonempty multiple of 4 bytes");
				break;
			}
			default:
			{
				throw std::invalid_argument("Unknown object vertex source");
			}
		}
		if ((icount != 0 && indices == nullptr) || (ncount != 0 && nuggets == nullptr))
			throw std::invalid_argument("Object buffer pointer is null for a nonempty range");

		auto const vertices = options.m_vertex_source == view3d::EVertexSource::GpuGeneratedBuffer
			? std::span<view3d::Vertex const>{}
			: std::span<view3d::Vertex const>{verts, s_cast<size_t>(vcount)};
		return Dll().ObjectCreate(name, colour, vcount, vertices, { indices, s_cast<size_t>(icount) }, { nuggets, s_cast<size_t>(ncount) }, options, context_id);
	}
	CatchAndReport(View3D_ObjectCreateU32, , nullptr);
}

// Re-run a compute vertex generator in place over the generated vertex buffer of an existing object.
VIEW3D_API void __stdcall View3D_ObjectGpuGenerate(view3d::Object object, void const* compute_bytecode, size_t compute_bytecode_size, void const* constants, size_t constants_size, void const* input, size_t input_size, int thread_group_size_x)
{
	try
	{
		// Buffer pointers are checked here; the generator contract is validated by the context.
		Validate(object);
		DllLockGuard;
		if (compute_bytecode == nullptr || constants == nullptr)
			throw std::invalid_argument("Vertex generator bytecode and constants are required");
		if ((input == nullptr) != (input_size == 0))
			throw std::invalid_argument("Vertex generator input must be null with zero size, or non-null with a nonzero size");

		auto const bytecode = std::span(static_cast<uint8_t const*>(compute_bytecode), compute_bytecode_size);
		auto const cbuf = std::span(static_cast<std::byte const*>(constants), constants_size);
		auto const input_bytes = std::span(static_cast<std::byte const*>(input), input_size);
		Dll().ObjectGpuGenerate(object, bytecode, cbuf, input_bytes, thread_group_size_x);
	}
	CatchAndReport(View3D_ObjectGpuGenerate, , );
}

// Replace the constants of every procedural vertex shader used by an object's nuggets.
VIEW3D_API void __stdcall View3D_ObjectProceduralConstantsSet(view3d::Object object, void const* constants, size_t constants_size)
{
	try
	{
		// The shader validates the exact procedural constants size.
		Validate(object);
		DllLockGuard;
		if (constants == nullptr)
			throw std::invalid_argument("Procedural constants are required");

		Dll().ObjectProceduralConstants(object, std::span(static_cast<std::byte const*>(constants), constants_size));
	}
	CatchAndReport(View3D_ObjectProceduralConstantsSet, , );
}

// Replace the buffer at 'slot' of every procedural shader used by an object's nuggets.
static_assert(view3d::ProceduralBinding::BufferSlotCount == ProceduralShader::BufferSlotCount);
VIEW3D_API void __stdcall View3D_ObjectProceduralBufferSet(view3d::Object object, int slot, void* buffer)
{
	try
	{
		// The shaders take their own references, so the caller keeps ownership of its reference. The shaders validate the slot.
		Validate(object);
		DllLockGuard;
		Dll().ObjectProceduralBuffer(object, slot, D3DPtr<ID3D12Resource>(static_cast<ID3D12Resource*>(buffer), true));
	}
	CatchAndReport(View3D_ObjectProceduralBufferSet, , );
}

// Return the buffer at 'slot' of the first procedural shader used by an object's nuggets.
VIEW3D_API void* __stdcall View3D_ObjectProceduralBufferGet(view3d::Object object, int slot)
{
	try
	{
		// The returned pointer is borrowed; the shaders keep the reference that keeps it alive.
		Validate(object);
		DllLockGuard;
		return Dll().ObjectProceduralBuffer(object, slot).get();
	}
	CatchAndReport(View3D_ObjectProceduralBufferGet, , nullptr);
}

// Replace the texture at 'slot' of every procedural shader with a forward pixel family used by an object's nuggets.
static_assert(view3d::ProceduralBinding::TextureSlotCount == ProceduralShader::TextureSlotCount);
VIEW3D_API void __stdcall View3D_ObjectProceduralTextureSet(view3d::Object object, int slot, view3d::Texture tex)
{
	try
	{
		// The shaders take their own references, so the caller keeps ownership of its texture. The shaders validate the slot.
		Validate(object);
		DllLockGuard;
		Dll().ObjectProceduralTexture(object, slot, Texture2DPtr(tex, true));
	}
	CatchAndReport(View3D_ObjectProceduralTextureSet, , );
}

// Overwrite part of the buffer of every procedural shader used by an object's nuggets.
VIEW3D_API void __stdcall View3D_ObjectProceduralBufferWrite(view3d::Object object, size_t offset, void const* data, size_t data_size)
{
	try
	{
		// The shaders validate the range against their buffers.
		Validate(object);
		DllLockGuard;
		if (data == nullptr)
			throw std::invalid_argument("Procedural buffer data is required");

		Dll().ObjectProceduralBufferWrite(object, offset, std::span(static_cast<std::byte const*>(data), data_size));
	}
	CatchAndReport(View3D_ObjectProceduralBufferWrite, , );
}

// Run caller compute over the buffer of every procedural shader used by an object's nuggets.
VIEW3D_API void __stdcall View3D_ObjectProceduralBufferDispatch(view3d::Object object, void const* cs_bytecode, size_t cs_bytecode_size, void const* constants, size_t constants_size, int groups_x, int groups_y, int groups_z)
{
	try
	{
		// The shaders validate the bytecode, constants, and group counts against their buffers.
		Validate(object);
		DllLockGuard;
		if (cs_bytecode == nullptr || constants == nullptr)
			throw std::invalid_argument("Procedural buffer dispatch bytecode and constants are required");

		auto bytecode = std::span(static_cast<BYTE const*>(cs_bytecode), cs_bytecode_size);
		auto data = std::span(static_cast<std::byte const*>(constants), constants_size);
		Dll().ObjectProceduralBufferDispatch(object, bytecode, data, iv3(groups_x, groups_y, groups_z));
	}
	CatchAndReport(View3D_ObjectProceduralBufferDispatch, , );
}

// Create a buffer on the renderer's device for binding with View3D_ObjectProceduralBufferSet.
VIEW3D_API void* __stdcall View3D_ProceduralBufferCreate(size_t size, void const* init_data, size_t init_size, BOOL unordered_access, char const* name)
{
	try
	{
		// The buffer is addressed in 4-byte words by ByteAddressBuffer loads, like the buffers of View3D_ShaderCreate.
		DllLockGuard;
		if (size == 0 || size % 4 != 0 || size > view3d::ProceduralBinding::MaxBufferSize)
			throw std::invalid_argument("Procedural buffer size must be a non-zero multiple of 4 bytes within the supported maximum");
		if ((init_data == nullptr) != (init_size == 0) || init_size % 4 != 0 || init_size > size)
			throw std::invalid_argument("Procedural buffer initial data must be a multiple of 4 bytes within the buffer, and present exactly when its size is non-zero");

		// Upload the initial bytes into a default-heap resource that rests in the state that procedural shaders expect.
		ResourceFactory factory(Dll().m_rdr);
		auto data = std::span<std::byte const>(static_cast<std::byte const*>(init_data), init_size);
		auto rdesc = ResDesc::Buf(s_cast<int64_t>(size / 4), 4, data, 4).def_state(D3D12_RESOURCE_STATE_ALL_SHADER_RESOURCE);
		if (unordered_access)
			rdesc.usage(EUsage::UnorderedAccess);

		auto buffer = factory.CreateResource(rdesc, name != nullptr ? name : "ProceduralBuffer");

		// The caller receives its own reference.
		buffer->AddRef();
		return buffer.get();
	}
	CatchAndReport(View3D_ProceduralBufferCreate, , nullptr);
}

// Create objects given in an ldraw string or file.
// If multiple objects are created, the handle returned is to the first object only.
// 'ldr_script' - an ldr string, or filepath to a file containing ldr script
// 'file' - TRUE if 'ldr_script' is a filepath, FALSE if 'ldr_script' is a string containing ldr script
// 'context_id' - the context id to create the LdrObjects with
// 'includes' - information used to resolve include directives in 'ldr_script'
VIEW3D_API view3d::Object __stdcall View3D_ObjectCreateLdrA(char const* ldr_script, BOOL file, GUID const* context_id, view3d::Includes const* includes)
{
	try
	{
		DllLockGuard;
		auto is_file = file != 0;
		auto enc = is_file ? EEncoding::auto_detect : EEncoding::utf8;
		return Dll().ObjectCreateLdr<char>(ldr_script, is_file, enc, context_id, includes);
	}
	CatchAndReport(View3D_ObjectCreateLdrA, , nullptr);
}
VIEW3D_API view3d::Object __stdcall View3D_ObjectCreateLdrW(wchar_t const* ldr_script, BOOL file, GUID const* context_id, view3d::Includes const* includes)
{
	try
	{
		DllLockGuard;
		auto is_file = file != 0;
		auto enc = is_file ? EEncoding::auto_detect : EEncoding::already_decoded;
		return Dll().ObjectCreateLdr<wchar_t>(ldr_script, is_file, enc, context_id, includes);
	}
	CatchAndReport(View3D_ObjectCreateLdrW, , nullptr);
}

// Create an graphics object from binary ldr script
VIEW3D_API view3d::Object __stdcall View3D_ObjectCreateLdrB(void const* binary, size_t size, GUID const* context_id)
{
	try
	{
		DllLockGuard;
		return Dll().ObjectCreateLdr(byte_span(binary, size), context_id);
	}
	CatchAndReport(View3D_ObjectCreateLdrB, , nullptr);
}

// Load a p3d model file as a view3d object
VIEW3D_API view3d::Object __stdcall View3D_ObjectCreateP3DFile(char const* name, view3d::Colour colour, char const* p3d_filepath, view3d::ResolveTextureCB tex_resolver, GUID const* context_id)
{
	try
	{
		DllLockGuard;
		return Dll().ObjectCreateP3D(name, colour, p3d_filepath, tex_resolver, context_id);
	}
	CatchAndReport(View3D_ObjectCreateP3D, , {});
}

// Load a p3d model in memory as a view3d object
VIEW3D_API view3d::Object __stdcall View3D_ObjectCreateP3DStream(char const* name, view3d::Colour colour, size_t size, void const* p3d_data, view3d::ResolveTextureCB tex_resolver, GUID const* context_id)
{
	try
	{
		DllLockGuard;
		return Dll().ObjectCreateP3D(name, colour, { byte_ptr(p3d_data), size }, tex_resolver, context_id);
	}
	CatchAndReport(View3D_ObjectCreateP3D, , {});
}

// Allocate one scene slot per input without creating GPU resources.
VIEW3D_API PreparedP3D* __stdcall View3D_P3DCreateSet(int count)
{
	// The slots stay at fixed addresses until all workers have joined.
	try
	{
		// Reject invalid sizes before converting to an unsigned count.
		if (count < 0)
			throw std::invalid_argument("Negative P3D model count");

		auto set = std::make_unique<PreparedP3D>();
		set->m_scenes.resize(size_t(count));
		return set.release();
	}
	CatchAndReport(View3D_P3DCreateSet, , nullptr);
}

// Decode a model without serialising workers behind the scene lock.
VIEW3D_API char const* __stdcall View3D_P3DPrepare(PreparedP3D* set, int index, size_t size, void const* data, view3d::ResolveTextureCB resolver)
{
	// The caller keeps View3D, the set and the source bytes alive for the call.
	try
	{
		// Each worker has exclusive use of its slot.
		Dll().PrepareP3D(*set, index, {byte_ptr(data), size}, resolver);
		return nullptr;
	}
	catch (std::exception const& ex)
	{
		// The global error callback can dispatch synchronously to the owner, which is waiting for these workers.
		static thread_local char error[1024];
		strncpy_s(error, ex.what(), _TRUNCATE);
		return error;
	}
	catch (...)
	{
		// No exception may cross the DLL boundary.
		return "Unknown P3D preparation error";
	}
}

// Consume one slot after preparation completes.
VIEW3D_API view3d::Object __stdcall View3D_ObjectCreatePreparedP3D(PreparedP3D* set, int index, char const* name, view3d::Colour colour, GUID const& context_id)
{
	// Registration and uploads follow the ordinary object creation contract.
	try
	{
		// Only the render owner may publish the object.
		DllLockGuard;
		return Dll().ObjectCreatePreparedP3D(*set, index, name, colour, context_id);
	}
	CatchAndReport(View3D_ObjectCreatePreparedP3D, , {});
}

// Release decoded images and any unconsumed models.
VIEW3D_API void __stdcall View3D_P3DDeleteSet(PreparedP3D* set)
{
	// Drop references to any previously uploaded images along with the CPU data.
	delete set;
}

// Create a far-plane background from a retained cube map.
VIEW3D_API view3d::Object __stdcall View3D_ObjectCreateSkybox(char const* name, view3d::CubeMap cube_map, GUID const* context_id)
{
	try
	{
		DllLockGuard;
		return Dll().ObjectCreateSkybox(name, TextureCubePtr(cube_map, true), context_id);
	}
	CatchAndReport(View3D_ObjectCreateSkybox, , {});
}

// Convert the DLL sky settings to the renderer's settings.
static game_systems::ProceduralSkySettings ToSkySettings(view3d::ProceduralSkySettings const& s)
{
	// Copy field by field because the DLL vector types differ from the renderer's
	auto settings = game_systems::ProceduralSkySettings{
		.m_sun_direction = To<v4>(s.m_sun_direction),
		.m_sun_colour = To<v4>(s.m_sun_colour),
		.m_sun_intensity = s.m_sun_intensity,
		.m_cloud_cover = s.m_cloud_cover,
		.m_wind_speed = s.m_wind_speed,
		.m_wind_direction = s.m_wind_direction,
		.m_time = s.m_time,
		.m_hidden_cloud_layers = s.m_hidden_cloud_layers,
		.m_cloud_shadow_strength = s.m_cloud_shadow_strength,
		.m_moon_intensity = s.m_moon_intensity,
		.m_moon_direction = To<v4>(s.m_moon_direction),
		.m_moon_light_direction = To<v4>(s.m_moon_light_direction),
		.m_sky_to_stars = To<m4x4>(s.m_sky_to_stars),
		.m_exposure = s.m_exposure,
		.m_lightning_time = s.m_lightning_time,
		.m_sunset_glow = s.m_sunset_glow,
	};
	static_assert(sizeof(view3d::ProceduralSkySettings) == 248, "Must match the managed View3d.ProceduralSkySettings layout");
	static_assert(std::extent_v<decltype(view3d::ProceduralSkySettings::m_lightning)> == game_systems::ProceduralSkySettings::LightningMax);
	for (int i = 0; i != game_systems::ProceduralSkySettings::LightningMax; ++i)
		settings.m_lightning[i] = To<v4>(s.m_lightning[i]);

	return settings;
}

// Create a shared GPU atmosphere with ordinary View3D object ownership.
VIEW3D_API view3d::Object __stdcall View3D_ObjectCreateProceduralSky(char const* name, view3d::ProceduralSkySettings const& settings, GUID const* context_id)
{
	try
	{
		DllLockGuard;
		return Dll().ObjectCreateProceduralSky(name, ToSkySettings(settings), context_id);
	}
	CatchAndReport(View3D_ObjectCreateProceduralSky, , {});
}

// Report update failure explicitly so managed callers cannot mistake rejected parameters for success.
VIEW3D_API BOOL __stdcall View3D_ObjectUpdateProceduralSky(view3d::Object object, view3d::ProceduralSkySettings const& settings)
{
	try
	{
		Validate(object);
		DllLockGuard;
		Dll().ObjectUpdateProceduralSky(object, ToSkySettings(settings));
		return TRUE;
	}
	CatchAndReport(View3D_ObjectUpdateProceduralSky, , FALSE);
}

// Attach or detach a weather map. The sky takes its own reference.
VIEW3D_API BOOL __stdcall View3D_ObjectProceduralSkyWeatherSet(view3d::Object object, view3d::WeatherMap weather)
{
	try
	{
		Validate(object);
		DllLockGuard;
		Dll().ObjectProceduralSkyWeatherSet(object, game_systems::WeatherMapPtr(weather, true));
		return TRUE;
	}
	CatchAndReport(View3D_ObjectProceduralSkyWeatherSet, , FALSE);
}

// Start a fork lightning strike. Invalid input is reported and starts nothing.
VIEW3D_API BOOL __stdcall View3D_ObjectProceduralSkyStrike(view3d::Object object, view3d::Vec4 ground, uint32_t seed)
{
	try
	{
		Validate(object);
		DllLockGuard;
		Dll().ObjectProceduralSkyStrike(object, To<v4>(ground), seed);
		return TRUE;
	}
	CatchAndReport(View3D_ObjectProceduralSkyStrike, , FALSE);
}

// Read the strikes' dazzle of a window's camera at a lightning time.
VIEW3D_API BOOL __stdcall View3D_ObjectProceduralSkyDazzle(view3d::Object object, view3d::Window window, double lightning_time, float away_scale, float* dazzle)
{
	try
	{
		Validate(object);
		Validate(window);
		if (dazzle == nullptr)
			throw std::invalid_argument("'dazzle' must not be null");

		DllLockGuard;
		*dazzle = Dll().ObjectProceduralSkyDazzle(object, lightning_time, window->m_scene.m_cam, away_scale);
		return TRUE;
	}
	CatchAndReport(View3D_ObjectProceduralSkyDazzle, window, FALSE);
}

// Read the strikes' ground lights at a lightning time, up to the caller's capacity.
VIEW3D_API int __stdcall View3D_ObjectProceduralSkyGroundLights(view3d::Object object, double lightning_time, view3d::Vec4* lights, int capacity)
{
	try
	{
		Validate(object);
		if (capacity < 0 || (lights == nullptr && capacity != 0))
			throw std::invalid_argument("'lights' must hold 'capacity' entries");

		// Pack each light as its scene-frame position with the brightness in w.
		DllLockGuard;
		auto ground_lights = Dll().ObjectProceduralSkyGroundLights(object, lightning_time);
		auto count = std::min(s_cast<int>(ground_lights.size()), capacity);
		for (int i = 0; i != count; ++i)
		{
			auto const& light = ground_lights[i];
			lights[i] = To<view3d::Vec4>(v4(light.m_position.xyz, light.m_brightness));
		}
		return count;
	}
	CatchAndReport(View3D_ObjectProceduralSkyGroundLights, , -1);
}

// Create a weather map. The caller owns the returned reference.
VIEW3D_API view3d::WeatherMap __stdcall View3D_WeatherMapCreate(int width, int height, view3d::Vec2 area_min, view3d::Vec2 area_max)
{
	try
	{
		DllLockGuard;
		auto weather = game_systems::WeatherMapPtr(new game_systems::WeatherMap(Dll().m_rdr, width, height, To<v2>(area_min), To<v2>(area_max)), true);
		return weather.release();
	}
	CatchAndReport(View3D_WeatherMapCreate, , nullptr);
}
VIEW3D_API void __stdcall View3D_WeatherMapRelease(view3d::WeatherMap weather)
{
	try
	{
		// Release is idempotent
		if (!weather) return;
		DllLockGuard;
		weather->Release();
	}
	CatchAndReport(View3D_WeatherMapRelease, , );
}
VIEW3D_API void __stdcall View3D_WeatherMapAreaSet(view3d::WeatherMap weather, view3d::Vec2 area_min, view3d::Vec2 area_max)
{
	try
	{
		Validate(weather);
		DllLockGuard;
		weather->Area(To<v2>(area_min), To<v2>(area_max));
	}
	CatchAndReport(View3D_WeatherMapAreaSet, , );
}
VIEW3D_API void __stdcall View3D_WeatherMapFill(view3d::WeatherMap weather, float cover)
{
	try
	{
		Validate(weather);
		DllLockGuard;
		weather->Fill(cover);
	}
	CatchAndReport(View3D_WeatherMapFill, , );
}
VIEW3D_API void __stdcall View3D_WeatherMapAddStormCell(view3d::WeatherMap weather, view3d::Vec2 centre, float radius, float cover)
{
	try
	{
		Validate(weather);
		DllLockGuard;
		weather->AddStormCell(To<v2>(centre), radius, cover);
	}
	CatchAndReport(View3D_WeatherMapAddStormCell, , );
}
VIEW3D_API void __stdcall View3D_WeatherMapAddFront(view3d::WeatherMap weather, view3d::Vec2 point, view3d::Vec2 travel_direction, float width, float cover)
{
	try
	{
		Validate(weather);
		DllLockGuard;
		weather->AddFront(To<v2>(point), To<v2>(travel_direction), width, cover);
	}
	CatchAndReport(View3D_WeatherMapAddFront, , );
}
VIEW3D_API void __stdcall View3D_WeatherMapAddNoise(view3d::WeatherMap weather, float scale, float amplitude, uint32_t seed)
{
	try
	{
		Validate(weather);
		DllLockGuard;
		weather->AddNoise(scale, amplitude, seed);
	}
	CatchAndReport(View3D_WeatherMapAddNoise, , );
}
VIEW3D_API float __stdcall View3D_WeatherMapCoverAt(view3d::WeatherMap weather, view3d::Vec2 position, float default_cover)
{
	try
	{
		Validate(weather);
		DllLockGuard;
		return weather->CoverAt(To<v2>(position), default_cover);
	}
	CatchAndReport(View3D_WeatherMapCoverAt, , default_cover);
}
VIEW3D_API void __stdcall View3D_WeatherMapUpload(view3d::WeatherMap weather)
{
	try
	{
		Validate(weather);
		DllLockGuard;
		weather->Upload();
	}
	CatchAndReport(View3D_WeatherMapUpload, , );
}

// Ocean ******************************

// Return 'ocean', which must not be null.
static game_systems::ocean::OceanSurface& RequireOcean(view3d::Ocean ocean)
{
	if (ocean == nullptr)
		throw std::invalid_argument("Ocean handle is null");

	return *ocean;
}

// Create an ocean and its object. The caller owns both.
VIEW3D_API view3d::Ocean __stdcall View3D_OceanCreate(view3d::OceanOptions const& options, char const* name, view3d::Object* out_object)
{
	try
	{
		// The ocean creates its object through this API, so the object exists only when the ocean does.
		if (out_object == nullptr)
			throw std::invalid_argument("Ocean object output is required");

		*out_object = nullptr;
		DllLockGuard;
		auto object = view3d::Object{};
		auto ocean = game_systems::ocean::OceanSurface::Create(options, name, object);
		*out_object = object;
		return ocean.release();
	}
	CatchAndReport(View3D_OceanCreate, , nullptr);
}
VIEW3D_API void __stdcall View3D_OceanDestroy(view3d::Ocean ocean)
{
	try
	{
		// Destroying a null ocean does nothing.
		if (ocean == nullptr) return;
		DllLockGuard;
		delete ocean;
	}
	CatchAndReport(View3D_OceanDestroy, , );
}
VIEW3D_API BOOL __stdcall View3D_OceanLatticePrepare(int vertices_per_side)
{
	try
	{
		// The lattice cache has its own lock and needs no renderer.
		game_systems::ocean::OceanSurface::PrepareLattice(vertices_per_side);
		return TRUE;
	}
	CatchAndReport(View3D_OceanLatticePrepare, , FALSE);
}
VIEW3D_API BOOL __stdcall View3D_OceanDetailMapBake(uint32_t* out_pixels, int pixel_count)
{
	try
	{
		// The bake uses only the CPU and needs no renderer.
		if (out_pixels == nullptr || pixel_count != view3d::OceanDetailMapSize * view3d::OceanDetailMapSize)
			throw std::invalid_argument("Ocean detail map output must hold OceanDetailMapSize^2 pixels");

		auto const pixels = game_systems::ocean::OceanSurface::BakeDetailMap();
		std::memcpy(out_pixels, pixels.data(), pixels.size() * sizeof(uint32_t));
		return TRUE;
	}
	CatchAndReport(View3D_OceanDetailMapBake, , FALSE);
}
VIEW3D_API BOOL __stdcall View3D_OceanUpdate(view3d::Ocean ocean, view3d::Object object, view3d::OceanFrame const& frame)
{
	try
	{
		DllLockGuard;
		RequireOcean(ocean).Update(object, frame);
		return TRUE;
	}
	CatchAndReport(View3D_OceanUpdate, , FALSE);
}
VIEW3D_API BOOL __stdcall View3D_OceanSetWindSea(view3d::Ocean ocean, view3d::Object object, view3d::OceanWindSea const& wind_sea)
{
	try
	{
		DllLockGuard;
		RequireOcean(ocean).SetWindSea(object, wind_sea);
		return TRUE;
	}
	CatchAndReport(View3D_OceanSetWindSea, , FALSE);
}
VIEW3D_API BOOL __stdcall View3D_OceanSetEffects(view3d::Ocean ocean, BOOL ripples, BOOL foam)
{
	try
	{
		DllLockGuard;
		RequireOcean(ocean).SetEffects(ripples != 0, foam != 0);
		return TRUE;
	}
	CatchAndReport(View3D_OceanSetEffects, , FALSE);
}
VIEW3D_API BOOL __stdcall View3D_OceanShowRippleStrength(view3d::Ocean ocean, BOOL show)
{
	try
	{
		DllLockGuard;
		RequireOcean(ocean).ShowRippleStrength(show != 0);
		return TRUE;
	}
	CatchAndReport(View3D_OceanShowRippleStrength, , FALSE);
}
VIEW3D_API BOOL __stdcall View3D_OceanSetFoam(view3d::Ocean ocean, view3d::OceanFoam const& foam)
{
	try
	{
		DllLockGuard;
		RequireOcean(ocean).SetFoam(foam);
		return TRUE;
	}
	CatchAndReport(View3D_OceanSetFoam, , FALSE);
}
VIEW3D_API BOOL __stdcall View3D_OceanShoreSourceSet(view3d::Ocean ocean, view3d::Object object, void* buffer, uint32_t const* params)
{
	try
	{
		// Params are required with a buffer; without one they are ignored and zeroed.
		static uint32_t const no_params[12] = {};
		if (buffer != nullptr && params == nullptr)
			throw std::invalid_argument("Ocean shore source params are required with a buffer");

		DllLockGuard;
		RequireOcean(ocean).SetShoreSource(object, static_cast<ID3D12Resource*>(buffer), std::span<uint32_t const, 12>(params != nullptr ? params : no_params, 12));
		return TRUE;
	}
	CatchAndReport(View3D_OceanShoreSourceSet, , FALSE);
}
VIEW3D_API BOOL __stdcall View3D_OceanExclusionsSet(view3d::Ocean ocean, view3d::Object object, void const* blob, uint32_t size)
{
	try
	{
		// A size needs bytes to read.
		if (blob == nullptr && size != 0)
			throw std::invalid_argument("Ocean exclusion blob is null");

		DllLockGuard;
		RequireOcean(ocean).SetExclusions(object, std::span<std::byte const>(static_cast<std::byte const*>(blob), size));
		return TRUE;
	}
	CatchAndReport(View3D_OceanExclusionsSet, , FALSE);
}
VIEW3D_API BOOL __stdcall View3D_OceanDynamicExclusionsSet(view3d::Ocean ocean, view3d::Object object, void const* blob, uint32_t size)
{
	try
	{
		// A size needs bytes to read.
		if (blob == nullptr && size != 0)
			throw std::invalid_argument("Ocean exclusion blob is null");

		DllLockGuard;
		RequireOcean(ocean).SetDynamicExclusions(object, std::span<std::byte const>(static_cast<std::byte const*>(blob), size));
		return TRUE;
	}
	CatchAndReport(View3D_OceanDynamicExclusionsSet, , FALSE);
}
VIEW3D_API BOOL __stdcall View3D_ExclusionBlob(view3d::ExclusionVolumeDesc const* volumes, uint32_t count, double const* origin_xy, void* buffer, uint32_t capacity, uint32_t& out_required)
{
	try
	{
		// The size is zero unless a blob is built.
		out_required = 0;
		if (count != 0 && volumes == nullptr)
			throw std::invalid_argument("Exclusion volumes are required when the count is not zero");
		if (origin_xy == nullptr)
			throw std::invalid_argument("Exclusion blob origin is required");
		if (buffer == nullptr && capacity != 0)
			throw std::invalid_argument("Exclusion blob buffer is null");

		// Copy the hull points into storage sized up front, so the spans that refer to it stay valid.
		auto point_count = size_t{};
		for (auto const& d : std::span(volumes, count))
		{
			// Only hulls read their points.
			if (d.m_shape != view3d::EExclusionShape::ConvexHull)
				continue;
			if (d.m_hull_point_count != 0 && d.m_hull_points == nullptr)
				throw std::invalid_argument("Exclusion hull points are required when the hull point count is not zero");

			point_count += d.m_hull_point_count;
		}
		auto points = std::vector<math::Vec3<double>>{};
		auto descs = std::vector<geometry::ExclusionVolume>{};
		points.reserve(point_count);
		descs.reserve(count);
		for (auto const& d : std::span(volumes, count))
		{
			// The shape value is passed through unchanged so the geometry library reports unknown shapes.
			auto hull = std::span<math::Vec3<double> const>{};
			if (d.m_shape == view3d::EExclusionShape::ConvexHull)
			{
				// Hull points are (x, y, z) triples in volume-local space.
				auto const first = points.size();
				for (auto j = uint32_t{}; j != d.m_hull_point_count; ++j)
					points.push_back(math::Vec3<double>{d.m_hull_points[3 * j + 0], d.m_hull_points[3 * j + 1], d.m_hull_points[3 * j + 2]});

				hull = std::span<math::Vec3<double> const>{points.data() + first, d.m_hull_point_count};
			}
			descs.push_back(geometry::ExclusionVolume{
				.m_shape = static_cast<geometry::EExclusionShape>(d.m_shape),
				.m_mask = d.m_mask,
				.m_position = {d.m_position[0], d.m_position[1], d.m_position[2]},
				.m_rotation = math::Quat<double>{d.m_rotation[0], d.m_rotation[1], d.m_rotation[2], d.m_rotation[3]},
				.m_radius = d.m_radius,
				.m_half_extents = {d.m_half_extents[0], d.m_half_extents[1], d.m_half_extents[2]},
				.m_half_length = d.m_half_length,
				.m_hull_points = hull,
			});
		}

		// Keep the geometry workspace and packed output between calls, including the caller's size query and subsequent copy.
		thread_local geometry::ExclusionSet set;
		thread_local std::vector<std::byte> blob;
		set.Assign(descs);
		set.Local(math::Vec2<double>{origin_xy[0], origin_xy[1]}, blob);

		// Copy the blob out only when the caller's buffer is large enough.
		if (blob.size() > std::numeric_limits<uint32_t>::max())
			throw std::invalid_argument("Exclusion blob is too large");

		out_required = static_cast<uint32_t>(blob.size());
		if (capacity < out_required)
			return FALSE;

		std::memcpy(buffer, blob.data(), blob.size());
		return TRUE;
	}
	CatchAndReport(View3D_ExclusionBlob, , FALSE);
}VIEW3D_API BOOL __stdcall View3D_OceanHeight(view3d::Ocean ocean, double x_m, double y_m, double& out_height_m)
{
	try
	{
		DllLockGuard;
		out_height_m = RequireOcean(ocean).Height(x_m, y_m);
		return TRUE;
	}
	CatchAndReport(View3D_OceanHeight, , FALSE);
}

// Particles ******************************
static game_systems::particles::ParticleSystem& RequireParticles(view3d::ParticleSystem system)
{
	if (system == nullptr)
		throw std::invalid_argument("Particle system handle is null");

	return *system;
}

// View caller parameter bytes as a span, requiring data whenever a size is given.
static std::span<std::byte const> ParticleParams(void const* params, size_t params_size)
{
	if (params == nullptr && params_size != 0)
		throw std::invalid_argument("Particle emitter parameters are required");

	return std::span<std::byte const>(static_cast<std::byte const*>(params), params_size);
}

// View a plane array as a span, requiring the data when the count is positive.
static std::span<view3d::ParticlePlane const> ParticlePlanes(view3d::ParticlePlane const* planes, int count)
{
	if (count < 0 || (planes == nullptr && count != 0))
		throw std::invalid_argument("Particle collision planes must be a non-negative count of planes");

	return std::span<view3d::ParticlePlane const>(planes, static_cast<size_t>(count));
}
VIEW3D_API view3d::ParticleSystem __stdcall View3D_ParticleSystemCreate(char const* name)
{
	try
	{
		DllLockGuard;
		return game_systems::particles::ParticleSystem::Create(Dll().m_rdr, name).release();
	}
	CatchAndReport(View3D_ParticleSystemCreate, , nullptr);
}
VIEW3D_API void __stdcall View3D_ParticleSystemDestroy(view3d::ParticleSystem system)
{
	try
	{
		// Destroying a null system does nothing.
		if (system == nullptr) return;
		DllLockGuard;
		delete system;
	}
	CatchAndReport(View3D_ParticleSystemDestroy, , );
}
VIEW3D_API BOOL __stdcall View3D_ParticleSpriteShaders(BOOL lit, view3d::ParticleSimShaders* out_sim, view3d::ParticleDrawShaders* out_draw)
{
	try
	{
		// The shaders are static data and need no renderer.
		if (out_sim == nullptr || out_draw == nullptr)
			throw std::invalid_argument("Particle sprite shaders outputs are required");

		*out_sim = game_systems::particles::ParticleSystem::SpriteSimShaders();
		*out_draw = game_systems::particles::ParticleSystem::SpriteDrawShaders(lit != FALSE);
		return TRUE;
	}
	CatchAndReport(View3D_ParticleSpriteShaders, , FALSE);
}
VIEW3D_API BOOL __stdcall View3D_ParticleMeshShaders(view3d::ParticleDrawShaders* out_draw)
{
	try
	{
		// The shaders are static data and need no renderer.
		if (out_draw == nullptr)
			throw std::invalid_argument("Particle mesh shaders output is required");

		*out_draw = game_systems::particles::ParticleSystem::MeshDrawShaders();
		return TRUE;
	}
	CatchAndReport(View3D_ParticleMeshShaders, , FALSE);
}
VIEW3D_API BOOL __stdcall View3D_ParticleBatchCreate(view3d::ParticleSystem system, view3d::ParticleBatchOptions const& options, char const* name, int* out_batch, view3d::Object* out_object)
{
	try
	{
		// The object exists only when the batch does.
		if (out_batch == nullptr || out_object == nullptr)
			throw std::invalid_argument("Particle batch outputs are required");

		*out_object = nullptr;
		DllLockGuard;
		auto object = view3d::Object{};
		*out_batch = RequireParticles(system).BatchCreate(options, name, object);
		*out_object = object;
		return TRUE;
	}
	CatchAndReport(View3D_ParticleBatchCreate, , FALSE);
}
VIEW3D_API BOOL __stdcall View3D_ParticleTypeCreate(view3d::ParticleSystem system, view3d::ParticleTypeOptions const& options, char const* name, int* out_type)
{
	try
	{
		// Types are drawn by their batch's object.
		if (out_type == nullptr)
			throw std::invalid_argument("Particle type output is required");

		DllLockGuard;
		*out_type = RequireParticles(system).TypeCreate(options, name);
		return TRUE;
	}
	CatchAndReport(View3D_ParticleTypeCreate, , FALSE);
}
VIEW3D_API BOOL __stdcall View3D_ParticleEmitterCreate(view3d::ParticleSystem system, int type, view3d::ParticleEmitter const& emitter, void const* params, size_t params_size, uint64_t* out_emitter)
{
	try
	{
		if (out_emitter == nullptr)
			throw std::invalid_argument("Particle emitter output is required");

		DllLockGuard;
		*out_emitter = RequireParticles(system).EmitterCreate(type, emitter, ParticleParams(params, params_size));
		return TRUE;
	}
	CatchAndReport(View3D_ParticleEmitterCreate, , FALSE);
}
VIEW3D_API BOOL __stdcall View3D_ParticleEmitterUpdate(view3d::ParticleSystem system, uint64_t emitter, view3d::ParticleEmitter const& settings, void const* params, size_t params_size)
{
	try
	{
		DllLockGuard;
		RequireParticles(system).EmitterUpdate(emitter, settings, ParticleParams(params, params_size));
		return TRUE;
	}
	CatchAndReport(View3D_ParticleEmitterUpdate, , FALSE);
}
VIEW3D_API BOOL __stdcall View3D_ParticleEmitterBurst(view3d::ParticleSystem system, uint64_t emitter, uint32_t count)
{
	try
	{
		DllLockGuard;
		RequireParticles(system).EmitterBurst(emitter, count);
		return TRUE;
	}
	CatchAndReport(View3D_ParticleEmitterBurst, , FALSE);
}
VIEW3D_API BOOL __stdcall View3D_ParticleEmitterDelete(view3d::ParticleSystem system, uint64_t emitter)
{
	try
	{
		DllLockGuard;
		RequireParticles(system).EmitterDelete(emitter);
		return TRUE;
	}
	CatchAndReport(View3D_ParticleEmitterDelete, , FALSE);
}
VIEW3D_API BOOL __stdcall View3D_ParticleSystemStep(view3d::ParticleSystem system, double dt)
{
	try
	{
		DllLockGuard;
		RequireParticles(system).Step(dt);
		return TRUE;
	}
	CatchAndReport(View3D_ParticleSystemStep, , FALSE);
}
VIEW3D_API BOOL __stdcall View3D_ParticleSystemReset(view3d::ParticleSystem system)
{
	try
	{
		DllLockGuard;
		RequireParticles(system).Reset();
		return TRUE;
	}
	CatchAndReport(View3D_ParticleSystemReset, , FALSE);
}
VIEW3D_API BOOL __stdcall View3D_ParticleStats(view3d::ParticleSystem system, int type, view3d::ParticleStats* out_stats)
{
	try
	{
		if (out_stats == nullptr)
			throw std::invalid_argument("Particle stats output is required");

		DllLockGuard;
		*out_stats = RequireParticles(system).Stats(type);
		return TRUE;
	}
	CatchAndReport(View3D_ParticleStats, , FALSE);
}
VIEW3D_API BOOL __stdcall View3D_ParticleSteppedSpriteShaders(BOOL lit, view3d::ParticleSimShaders* out_sim, view3d::ParticleDrawShaders* out_draw)
{
	try
	{
		// The shaders are static data and need no renderer. Stepped sprites draw with the sprite batch.
		if (out_sim == nullptr || out_draw == nullptr)
			throw std::invalid_argument("Particle stepped sprite shaders outputs are required");

		*out_sim = game_systems::particles::ParticleSystem::SteppedSpriteSimShaders();
		*out_draw = game_systems::particles::ParticleSystem::SpriteDrawShaders(lit != FALSE);
		return TRUE;
	}
	CatchAndReport(View3D_ParticleSteppedSpriteShaders, , FALSE);
}
VIEW3D_API BOOL __stdcall View3D_ParticleAtlasSpriteShaders(BOOL lit, view3d::ParticleSimShaders* out_sim, view3d::ParticleDrawShaders* out_draw)
{
	try
	{
		// The shaders are static data and need no renderer.
		if (out_sim == nullptr || out_draw == nullptr)
			throw std::invalid_argument("Particle atlas sprite shaders outputs are required");

		*out_sim = game_systems::particles::ParticleSystem::AtlasSpriteSimShaders();
		*out_draw = game_systems::particles::ParticleSystem::AtlasSpriteDrawShaders(lit != FALSE);
		return TRUE;
	}
	CatchAndReport(View3D_ParticleAtlasSpriteShaders, , FALSE);
}
VIEW3D_API BOOL __stdcall View3D_ParticlePresetGet(view3d::EParticlePreset preset, view3d::ParticlePreset* out_preset)
{
	try
	{
		// Presets are static data and need no renderer.
		if (out_preset == nullptr)
			throw std::invalid_argument("Particle preset output is required");

		*out_preset = game_systems::particles::ParticlePresetGet(preset);
		return TRUE;
	}
	CatchAndReport(View3D_ParticlePresetGet, , FALSE);
}
VIEW3D_API BOOL __stdcall View3D_ParticleEnvironmentSet(view3d::ParticleSystem system, view3d::ParticleEnvironment const& environment)
{
	try
	{
		DllLockGuard;
		RequireParticles(system).EnvironmentSet(environment);
		return TRUE;
	}
	CatchAndReport(View3D_ParticleEnvironmentSet, , FALSE);
}
VIEW3D_API BOOL __stdcall View3D_ParticleWindGridSet(view3d::ParticleSystem system, view3d::Vec2 origin, float cell_size, int cells_x, int cells_y, view3d::Vec2 const* wind)
{
	try
	{
		// The grid has one velocity per column. A grid without columns needs no data.
		auto const count = cells_x > 0 && cells_y > 0 ? static_cast<size_t>(cells_x) * cells_y : size_t{ 0 };
		if (count != 0 && wind == nullptr)
			throw std::invalid_argument("Particle wind grid data is required");

		DllLockGuard;
		auto data = std::span<v2 const>(reinterpret_cast<v2 const*>(wind), count);
		RequireParticles(system).WindGridSet(To<v2>(origin), cell_size, cells_x, cells_y, data);
		return TRUE;
	}
	CatchAndReport(View3D_ParticleWindGridSet, , FALSE);
}
VIEW3D_API BOOL __stdcall View3D_ParticleCollisionSetCreate(view3d::ParticleSystem system, view3d::ParticlePlane const* planes, int count, int* out_set)
{
	try
	{
		if (out_set == nullptr)
			throw std::invalid_argument("Particle collision set output is required");

		DllLockGuard;
		*out_set = RequireParticles(system).CollisionSetCreate(ParticlePlanes(planes, count));
		return TRUE;
	}
	CatchAndReport(View3D_ParticleCollisionSetCreate, , FALSE);
}
VIEW3D_API BOOL __stdcall View3D_ParticleCollisionSetUpdate(view3d::ParticleSystem system, int set, view3d::ParticlePlane const* planes, int count)
{
	try
	{
		DllLockGuard;
		RequireParticles(system).CollisionSetUpdate(set, ParticlePlanes(planes, count));
		return TRUE;
	}
	CatchAndReport(View3D_ParticleCollisionSetUpdate, , FALSE);
}
VIEW3D_API BOOL __stdcall View3D_ParticleCollisionSetDelete(view3d::ParticleSystem system, int set)
{
	try
	{
		DllLockGuard;
		RequireParticles(system).CollisionSetDelete(set);
		return TRUE;
	}
	CatchAndReport(View3D_ParticleCollisionSetDelete, , FALSE);
}
VIEW3D_API BOOL __stdcall View3D_ParticleWaterSet(view3d::ParticleSystem system, view3d::Ocean ocean, view3d::Object object)
{
	try
	{
		// A null ocean removes the binding, so it is passed through rather than required.
		DllLockGuard;
		RequireParticles(system).WaterSet(ocean, object);
		return TRUE;
	}
	CatchAndReport(View3D_ParticleWaterSet, , FALSE);
}

// Atmospheres ******************************
namespace pr::view3d::atmosphere_abi
{
	using namespace pr::game_systems::atmosphere;

	// The calling thread's most recent atmosphere failure. 'g_error_storage_failed' is set when the text could not be stored.
	thread_local std::string g_last_error;
	thread_local bool g_error_storage_failed = false;

	// Record the calling thread's most recent atmosphere failure.
	void SetLastError(char const* message) noexcept
	{
		// Memory pressure must not replace the original failure with process termination.
		try
		{
			g_last_error = message;
			g_error_storage_failed = false;
		}
		catch (...)
		{
			// Report the original text directly and expose an explicit storage-failure message through View3D_AtmosphereLastError.
			g_error_storage_failed = true;
			OutputDebugStringA(message);
			fputs(message, stderr);
			fputs("\n", stderr);
		}
	}

	// Invoke an atmosphere ABI implementation so that no C++ exception crosses the C boundary.
	template <typename Func>
	EStatus ApiCall(Func&& func) noexcept
	{
		try
		{
			SetLastError("");
			func();
			return EStatus::Success;
		}
		catch (AtmosphereException const& ex)
		{
			SetLastError(ex.what());
			return ex.m_status;
		}
		catch (pr::compute::DeviceRemovedException const& ex)
		{
			SetLastError(ex.what());
			return EStatus::DeviceRemoved;
		}
		catch (std::exception const& ex)
		{
			SetLastError(ex.what());
			return EStatus::InternalError;
		}
		catch (...)
		{
			SetLastError("Unknown native atmosphere failure");
			return EStatus::InternalError;
		}
	}

	// Return the atmosphere for 'handle', which must not be null.
	AtmosphereRecord& RequireAtmosphere(view3d::Atmosphere handle)
	{
		if (handle == nullptr)
			throw AtmosphereException(EStatus::InvalidArgument, "Atmosphere handle is null");

		return *handle;
	}

	// Throw InvalidArgument when the required pointer 'ptr' is null.
	template <typename T>
	T& RequirePtr(T* ptr, char const* message)
	{
		if (ptr == nullptr)
			throw AtmosphereException(EStatus::InvalidArgument, message);

		return *ptr;
	}

	// Convert the ABI atmosphere description to the solver configuration. The caller has checked the floor array; the solver validates the values.
	AtmosphereConfig ToAtmosphereConfig(view3d::AtmosphereDesc const& desc)
	{
		// Read the per-side values by ABI side index.
		auto const boundary = [&](view3d::EAtmosphereSide side)
		{
			return static_cast<pr::game_systems::atmosphere::EAtmosphereBoundary>(desc.m_boundaries[static_cast<int>(side)]);
		};
		auto const drag = [&](view3d::EAtmosphereSide side)
		{
			return desc.m_wall_drag[static_cast<int>(side)];
		};

		// Null arrays select the solver's flat floor and all-active mask.
		auto const column_count = static_cast<size_t>(desc.m_cell_count[0]) * static_cast<size_t>(desc.m_cell_count[1]);
		auto floor_heights = std::vector<float>{};
		if (desc.m_floor_heights != nullptr)
			floor_heights.assign(desc.m_floor_heights, desc.m_floor_heights + column_count);
		auto active_columns = std::vector<uint8_t>{};
		if (desc.m_active_columns != nullptr)
			active_columns.assign(desc.m_active_columns, desc.m_active_columns + column_count);

		using ESide = view3d::EAtmosphereSide;
		return AtmosphereConfig{
			.m_grid = AtmosphereGrid{
				.m_cell_count = pr::iv3{ desc.m_cell_count[0], desc.m_cell_count[1], desc.m_cell_count[2] },
				.m_origin = pr::v4{ desc.m_origin.x, desc.m_origin.y, desc.m_origin.z, 1.0f },
				.m_dx = desc.m_dx,
				.m_lid_z = desc.m_lid_z,
				.m_first_layer_thickness = desc.m_first_layer_thickness,
				.m_floor_heights = std::move(floor_heights),
				.m_active_columns = std::move(active_columns),
			},
			.m_boundaries = AtmosphereBoundaries{
				.m_x_min = boundary(ESide::XMin),
				.m_x_max = boundary(ESide::XMax),
				.m_y_min = boundary(ESide::YMin),
				.m_y_max = boundary(ESide::YMax),
				.m_z_min = boundary(ESide::ZMin),
				.m_z_max = boundary(ESide::ZMax),
			},
			.m_wall_drag = AtmosphereWallDrag{
				.m_x_min = drag(ESide::XMin),
				.m_x_max = drag(ESide::XMax),
				.m_y_min = drag(ESide::YMin),
				.m_y_max = drag(ESide::YMax),
				.m_z_min = drag(ESide::ZMin),
				.m_z_max = drag(ESide::ZMax),
			},
			.m_reference = AtmosphereReferenceProfile{
				.m_temperature_at_origin = desc.m_reference_temperature,
				.m_lapse_rate = desc.m_lapse_rate,
				.m_adiabatic_lapse_rate = desc.m_adiabatic_lapse_rate,
				.m_min_temperature = desc.m_min_temperature,
			},
			.m_gravity = desc.m_gravity,
			.m_floor_exchange_rate = desc.m_floor_exchange_rate,
			.m_lid_temperature = desc.m_lid_temperature,
			.m_lid_relaxation_rate = desc.m_lid_relaxation_rate,
			.m_pressure_vcycles = desc.m_pressure_vcycles,
			.m_pressure_pre_smooth = desc.m_pressure_pre_smooth,
			.m_pressure_post_smooth = desc.m_pressure_post_smooth,
			.m_pressure_coarse_smooth = desc.m_pressure_coarse_smooth,
			.m_open_edge_band = desc.m_open_edge_band,
			.m_vorticity_confinement = desc.m_vorticity_confinement,
			.m_vertical_viscosity = desc.m_vertical_viscosity,
		};
	}

	// Convert the tracer fields of the ABI atmosphere description; the tracer set validates the values.
	AtmosphereTracerConfig ToAtmosphereTracerConfig(view3d::AtmosphereDesc const& desc)
	{
		return AtmosphereTracerConfig{
			.m_particle_count = desc.m_tracer_count,
			.m_seed = desc.m_tracer_seed,
			.m_max_age = desc.m_tracer_max_age,
			.m_ground_density = desc.m_tracer_ground_density,
			.m_break_density = desc.m_tracer_break_density,
			.m_upper_density = desc.m_tracer_upper_density,
			.m_break_height = desc.m_tracer_break_height,
		};
	}

	// The compiled kernel cache in 'dir', or null when 'dir' is null. Atmospheres use the cache only while they are created.
	std::unique_ptr<pr::compute::shader_cache::ShaderCacheFS> MakeShaderCache(wchar_t const* dir)
	{
		if (dir == nullptr)
			return nullptr;
		if (*dir == L'\0')
			throw AtmosphereException(EStatus::InvalidArgument, "Shader cache directory is empty");

		return std::make_unique<pr::compute::shader_cache::ShaderCacheFS>(std::filesystem::path(dir), "game-systems");
	}
}
VIEW3D_API view3d::EAtmosphereStatus __stdcall View3D_AtmosphereLastError(char* buffer, uint32_t capacity, uint32_t* required)
{
	using namespace pr::view3d::atmosphere_abi;
	using EStatus = pr::view3d::EAtmosphereStatus;
	try
	{
		// Report the stored text, or an explicit note when it could not be stored.
		if (required == nullptr)
			return EStatus::InvalidArgument;

		auto const message = g_error_storage_failed
			? std::string_view("Native error text could not be retained; the original error was written to the debugger and stderr")
			: std::string_view(g_last_error);
		auto const size = static_cast<uint32_t>(message.size() + 1);
		*required = size;
		if (buffer == nullptr || capacity == 0)
			return capacity == 0 ? EStatus::BufferTooSmall : EStatus::InvalidArgument;

		// Copy as much as fits, always terminated.
		auto const count = std::min(capacity, size) - 1;
		memcpy(buffer, message.data(), count);
		buffer[count] = '\0';
		return capacity < size ? EStatus::BufferTooSmall : EStatus::Success;
	}
	catch (...)
	{
		return EStatus::InternalError;
	}
}
VIEW3D_API view3d::EAtmosphereStatus __stdcall View3D_AtmosphereCreate(void* d3d12_device, view3d::AtmosphereDesc const* desc, wchar_t const* shader_cache_dir, view3d::Atmosphere* atmosphere)
{
	using namespace pr::view3d::atmosphere_abi;
	using EStatus = pr::view3d::EAtmosphereStatus;

	// A failed creation never publishes a handle.
	if (atmosphere != nullptr)
		*atmosphere = nullptr;

	return ApiCall([&]
	{
		// Check the arguments that the solver cannot. The column counts size the floor array, so they are checked before it is read.
		RequirePtr(atmosphere, "Atmosphere output pointer is null");
		auto& device = RequirePtr(static_cast<ID3D12Device*>(d3d12_device), "Atmosphere D3D12 device is null");
		auto const& d = RequirePtr(desc, "Atmosphere description is null");
		if ((d.m_floor_heights != nullptr || d.m_active_columns != nullptr) && (d.m_cell_count[0] <= 0 || d.m_cell_count[1] <= 0 || static_cast<int64_t>(d.m_cell_count[0]) * d.m_cell_count[1] > std::numeric_limits<int32_t>::max()))
			throw AtmosphereException(EStatus::InvalidArgument, "Invalid atmosphere column count");
		for (auto boundary : d.m_boundaries)
		{
			switch (boundary)
			{
				case view3d::EAtmosphereBoundary::Solid:
				case view3d::EAtmosphereBoundary::Open:
				{
					break;
				}
				default:
				{
					throw AtmosphereException(EStatus::InvalidArgument, "Invalid atmosphere boundary");
				}
			}
		}

		// The solver needs the ID3D12Device4 interface of the caller's device.
		auto device4 = D3DPtr<ID3D12Device4>{};
		if (FAILED(device.QueryInterface(__uuidof(ID3D12Device4), reinterpret_cast<void**>(device4.address_of()))))
			throw AtmosphereException(EStatus::InvalidArgument, "Atmosphere device does not support ID3D12Device4");

		// Construction records but never submits, so unwinding a failed construction cannot release in-flight resources.
		auto cache = MakeShaderCache(shader_cache_dir);
		auto object = std::unique_ptr<AtmosphereRecord>{};
		try
		{
			object = std::make_unique<AtmosphereRecord>(device4.get(), ToAtmosphereConfig(d), ToAtmosphereTracerConfig(d), cache.get(), d.m_publish_wind_buffer != 0);
		}
		catch (std::invalid_argument const& ex)
		{
			throw AtmosphereException(EStatus::InvalidArgument, ex.what());
		}

		// Initialisation submits GPU work, so a failure must wait for that work before the record is released.
		try
		{
			object->Initialise();
		}
		catch (...)
		{
			if (object->TryClose(INFINITE) != S_OK)
				(void)object.release();

			throw;
		}
		*atmosphere = object.release();
	});
}
VIEW3D_API view3d::EAtmosphereStatus __stdcall View3D_AtmosphereDestroy(view3d::Atmosphere atmosphere, uint32_t timeout_ms)
{
	using namespace pr::view3d::atmosphere_abi;
	using EStatus = pr::view3d::EAtmosphereStatus;
	return ApiCall([&]
	{
		// A failed close leaves the handle valid so the caller can retry.
		auto& object = RequireAtmosphere(atmosphere);
		auto const hr = object.TryClose(timeout_ms);
		if (hr == S_FALSE)
			throw AtmosphereException(EStatus::Timeout, "GPU cleanup timed out; ownership is retained for retry");
		if (hr != S_OK)
			throw AtmosphereException(EStatus::InternalError, "GPU cleanup failed; ownership is retained for retry");

		delete &object;
	});
}
VIEW3D_API view3d::EAtmosphereStatus __stdcall View3D_AtmosphereBeginStep(view3d::Atmosphere atmosphere, view3d::AtmosphereStepDesc const* step)
{
	using namespace pr::view3d::atmosphere_abi;
	using EStatus = pr::view3d::EAtmosphereStatus;
	return ApiCall([&]
	{
		// The record rejects invalid steps before recording anything.
		RequireAtmosphere(atmosphere).BeginStep(RequirePtr(step, "Atmosphere step description is null"));
	});
}
VIEW3D_API view3d::EAtmosphereStatus __stdcall View3D_AtmospherePollStep(view3d::Atmosphere atmosphere, int32_t* idle)
{
	using namespace pr::view3d::atmosphere_abi;
	using EStatus = pr::view3d::EAtmosphereStatus;
	return ApiCall([&]
	{
		// Finishing a step that the GPU has already executed does not wait.
		auto& object = RequireAtmosphere(atmosphere);
		auto& out = RequirePtr(idle, "Atmosphere idle output pointer is null");
		out = object.PollStep() ? 1 : 0;
	});
}
// Borrow the completed wind field without polling the step in flight.
VIEW3D_API view3d::EAtmosphereStatus __stdcall View3D_AtmosphereWindBuffer(view3d::Atmosphere atmosphere, void** buffer)
{
	// Keep validation and solver failures inside the atmosphere ABI.
	using namespace pr::view3d::atmosphere_abi;
	return ApiCall([&]
	{
		// The record owns the resource; borrowing does not add a COM reference.
		auto& out = RequirePtr(buffer, "Atmosphere wind buffer output pointer is null");
		out = RequireAtmosphere(atmosphere).WindBuffer();
	});
}
// Save the idle field to caller-owned storage.
VIEW3D_API view3d::EAtmosphereStatus __stdcall View3D_AtmosphereExportField(view3d::Atmosphere atmosphere, float* field, int32_t count)
{
	// Translate solver failures to atmosphere status codes.
	using namespace pr::view3d::atmosphere_abi;
	return ApiCall([&]
	{
		// The record checks ownership and validates the buffer before readback.
		RequireAtmosphere(atmosphere).ExportField(field, count);
	});
}
// Restore the idle field from caller-owned storage.
VIEW3D_API view3d::EAtmosphereStatus __stdcall View3D_AtmosphereImportField(view3d::Atmosphere atmosphere, float const* field, int32_t count)
{
	// Translate solver failures to atmosphere status codes.
	using namespace pr::view3d::atmosphere_abi;
	return ApiCall([&]
	{
		// The record waits for the restored field and optional wind snapshot.
		RequireAtmosphere(atmosphere).ImportField(field, count);
	});
}
VIEW3D_API view3d::EAtmosphereStatus __stdcall View3D_AtmosphereProbesCopy(view3d::Atmosphere atmosphere, view3d::AtmosphereProbeSample* samples, uint32_t capacity, uint32_t* required)
{
	using namespace pr::view3d::atmosphere_abi;
	using EStatus = pr::view3d::EAtmosphereStatus;
	return ApiCall([&]
	{
		// The published samples are CPU memory owned by the record, so copying them never touches the GPU or the step in flight.
		auto& object = RequireAtmosphere(atmosphere);
		object.CopyProbes(samples, capacity, RequirePtr(required, "Probe required-count pointer is null"));
	});
}
VIEW3D_API view3d::EAtmosphereStatus __stdcall View3D_AtmosphereSurfaceWindCopy(view3d::Atmosphere atmosphere, view3d::Vec2* wind, uint32_t capacity, uint32_t* required)
{
	using namespace pr::view3d::atmosphere_abi;
	using EStatus = pr::view3d::EAtmosphereStatus;
	return ApiCall([&]
	{
		// The published wind is CPU memory owned by the record, so copying it never touches the GPU or the step in flight.
		auto& object = RequireAtmosphere(atmosphere);
		object.CopySurfaceWind(wind, capacity, RequirePtr(required, "Surface wind required-count pointer is null"));
	});
}
VIEW3D_API view3d::EAtmosphereStatus __stdcall View3D_AtmosphereCompleteStep(view3d::Atmosphere atmosphere)
{
	using namespace pr::view3d::atmosphere_abi;
	using EStatus = pr::view3d::EAtmosphereStatus;
	return ApiCall([&]
	{
		// Wait for the step in flight and publish its outputs.
		RequireAtmosphere(atmosphere).CompleteStep();
	});
}
VIEW3D_API view3d::EAtmosphereStatus __stdcall View3D_AtmosphereFloorsSet(view3d::Atmosphere atmosphere, float const* floor_heights, int32_t count)
{
	using namespace pr::view3d::atmosphere_abi;
	using EStatus = pr::view3d::EAtmosphereStatus;
	return ApiCall([&]
	{
		// Remapping runs GPU work on the atmosphere's queue to completion.
		RequireAtmosphere(atmosphere).SetFloors(floor_heights, count);
	});
}
VIEW3D_API view3d::EAtmosphereStatus __stdcall View3D_AtmosphereFloorTemperaturesSet(view3d::Atmosphere atmosphere, float const* floor_temperatures, int32_t count)
{
	using namespace pr::view3d::atmosphere_abi;
	using EStatus = pr::view3d::EAtmosphereStatus;
	return ApiCall([&]
	{
		// The solver keeps a CPU copy that the next step uploads, so this is allowed while a step is in flight.
		RequireAtmosphere(atmosphere).SetFloorTemperatures(floor_temperatures, count);
	});
}
VIEW3D_API view3d::EAtmosphereStatus __stdcall View3D_AtmosphereOutsideAirSet(view3d::Atmosphere atmosphere, view3d::AtmosphereOutsideAir const* outside_air, int32_t count)
{
	using namespace pr::view3d::atmosphere_abi;
	using EStatus = pr::view3d::EAtmosphereStatus;
	return ApiCall([&]
	{
		// The solver keeps a CPU copy that the next step uploads, so this is allowed while a step is in flight.
		RequireAtmosphere(atmosphere).SetOutsideAir(outside_air, count);
	});
}
VIEW3D_API view3d::EAtmosphereStatus __stdcall View3D_AtmosphereTracersCopy(view3d::Atmosphere atmosphere, view3d::AtmosphereTracerParticle* particles, uint32_t capacity, uint32_t* required)
{
	using namespace pr::view3d::atmosphere_abi;
	using EStatus = pr::view3d::EAtmosphereStatus;
	return ApiCall([&]
	{
		// The read back runs on the atmosphere's queue.
		auto& object = RequireAtmosphere(atmosphere);
		object.CopyTracers(particles, capacity, RequirePtr(required, "Tracer required-count pointer is null"));
	});
}
VIEW3D_API view3d::EAtmosphereStatus __stdcall View3D_AtmosphereTracersAcquire(view3d::Atmosphere atmosphere, view3d::AtmosphereTracerSlot* slot)
{
	using namespace pr::view3d::atmosphere_abi;
	using EStatus = pr::view3d::EAtmosphereStatus;
	return ApiCall([&]
	{
		// Hold the published slot and hand its buffer to the caller.
		auto& object = RequireAtmosphere(atmosphere);
		object.AcquireTracers(RequirePtr(slot, "Tracer slot pointer is null"));
	});
}
VIEW3D_API view3d::EAtmosphereStatus __stdcall View3D_AtmosphereTracersRelease(view3d::Atmosphere atmosphere, int32_t slot, void* fence, uint64_t value)
{
	using namespace pr::view3d::atmosphere_abi;
	using EStatus = pr::view3d::EAtmosphereStatus;
	return ApiCall([&]
	{
		// Release one hold taken by View3D_AtmosphereTracersAcquire.
		RequireAtmosphere(atmosphere).ReleaseTracers(slot, static_cast<ID3D12Fence*>(fence), value);
	});
}
VIEW3D_API view3d::EAtmosphereStatus __stdcall View3D_AtmosphereCellStatesCopy(view3d::Atmosphere atmosphere, view3d::AtmosphereCellState* cells, uint32_t capacity, uint32_t* required, view3d::AtmosphereStats* stats)
{
	using namespace pr::view3d::atmosphere_abi;
	using EStatus = pr::view3d::EAtmosphereStatus;
	return ApiCall([&]
	{
		// The read back runs on the atmosphere's queue. 'stats' is optional.
		auto& object = RequireAtmosphere(atmosphere);
		object.CopyCellStates(cells, capacity, RequirePtr(required, "Cell required-count pointer is null"), stats);
	});
}
VIEW3D_API view3d::EAtmosphereStatus __stdcall View3D_AtmosphereShaderPrecompile(wchar_t const* shader_cache_dir, int thread_count, int(__stdcall* progress)(void* ctx, int completed, int total), void* ctx)
{
	using namespace pr::view3d::atmosphere_abi;
	using EStatus = pr::view3d::EAtmosphereStatus;
	return ApiCall([&]
	{
		// Precompiling needs somewhere to store the results.
		if (shader_cache_dir == nullptr)
			throw AtmosphereException(EStatus::InvalidArgument, "Shader precompile requires a shader cache directory");
		if (thread_count < 1)
			throw AtmosphereException(EStatus::InvalidArgument, "Shader precompile thread count must be at least one");

		// Forward progress to the caller; a zero return cancels the remaining kernels.
		auto cache = MakeShaderCache(shader_cache_dir);
		auto recipes = ShaderRecipes();
		pr::compute::PrecompileShaders(recipes, *cache, thread_count, [&](int completed, int total)
		{
			return progress == nullptr || progress(ctx, completed, total) != 0;
		});
	});
}

// Create a population prototype. The caller owns the returned reference.
VIEW3D_API view3d::PopulationPrototype __stdcall View3D_PopulationPrototypeCreate(view3d::PopulationLod const* lods, int lod_count, float draw_distance, view3d::PopulationFade fade_in, view3d::PopulationFade fade_out)
{
	try
	{
		// Each LOD takes its own reference to the object's model and material override, so the prototype does not depend on the object's lifetime.
		if (lod_count < 0 || (lods == nullptr && lod_count != 0))
			throw std::invalid_argument("Population LOD array is invalid");

		DllLockGuard;
		auto rdr_lods = pr::vector<rdr12::PopulationLod>{};
		for (auto const& lod : std::span{ lods, s_cast<size_t>(lod_count) })
		{
			Validate(lod.m_object);
			if (lod.m_object->m_model == nullptr)
				throw std::invalid_argument("Population LOD object has no model");

			rdr_lods.push_back(rdr12::PopulationLod{ .m_model = lod.m_object->m_model, .m_material = lod.m_object->m_material, .m_min_size = lod.m_min_size, .m_transition = lod.m_transition });
		}
		auto rdr_fade_in = rdr12::PopulationFade{ .m_start = fade_in.m_start, .m_width = fade_in.m_width };
		auto rdr_fade_out = rdr12::PopulationFade{ .m_start = fade_out.m_start, .m_width = fade_out.m_width };
		auto prototype = rdr12::PopulationPrototypePtr(new rdr12::PopulationPrototype(rdr_lods, draw_distance, rdr_fade_in, rdr_fade_out), true);
		return prototype.release();
	}
	CatchAndReport(View3D_PopulationPrototypeCreate, , nullptr);
}
VIEW3D_API void __stdcall View3D_PopulationPrototypeRelease(view3d::PopulationPrototype prototype)
{
	try
	{
		// Release is idempotent
		if (!prototype) return;
		DllLockGuard;
		prototype->Release();
	}
	CatchAndReport(View3D_PopulationPrototypeRelease, , );
}

// Create a population. The caller owns the returned reference.
VIEW3D_API view3d::Population __stdcall View3D_PopulationCreate(view3d::PopulationPrototype const* prototypes, int prototype_count, int instance_capacity, int block_capacity, int payload_size, view3d::ESortGroup sort_group)
{
	try
	{
		// Take a reference to each prototype for the population
		if (prototypes == nullptr || prototype_count <= 0)
			throw std::invalid_argument("A population requires at least one prototype");

		auto protos = std::vector<rdr12::PopulationPrototypePtr>{};
		for (int i = 0; i != prototype_count; ++i)
		{
			Validate(prototypes[i]);
			protos.push_back(rdr12::PopulationPrototypePtr(prototypes[i], true));
		}

		DllLockGuard;
		auto population = rdr12::PopulationPtr(new rdr12::Population(Dll().m_rdr, protos, instance_capacity, block_capacity, payload_size, static_cast<rdr12::ESortGroup>(sort_group)), true);
		return population.release();
	}
	CatchAndReport(View3D_PopulationCreate, , nullptr);
}
VIEW3D_API void __stdcall View3D_PopulationRelease(view3d::Population population)
{
	try
	{
		// Release is idempotent
		if (!population) return;
		DllLockGuard;
		population->Release();
	}
	CatchAndReport(View3D_PopulationRelease, , );
}

// Define or remove a block of instance slots
VIEW3D_API void __stdcall View3D_PopulationBlockSet(view3d::Population population, int index, view3d::BBox bbox, int first, int capacity, int live_count)
{
	try
	{
		Validate(population);
		DllLockGuard;
		population->SetBlock(index, To<pr::BBox>(bbox), first, capacity, live_count);
	}
	CatchAndReport(View3D_PopulationBlockSet, , );
}
// Set or clear the world-space extent of a vertical deformation.
VIEW3D_API void __stdcall View3D_PopulationHeightEnvelopeSet(view3d::Population population, view3d::BBox const* envelope)
{
	// Follow the same ownership rules as block updates.
	try
	{
		// A null pointer restores the planted bounds.
		Validate(population);
		DllLockGuard;
		population->SetHeightEnvelope(envelope ? To<pr::BBox>(*envelope) : pr::BBox::Reset());
	}
	CatchAndReport(View3D_PopulationHeightEnvelopeSet, , );
}
// Define consecutive blocks together, submitting a single range of live counts to the GPU.
VIEW3D_API void __stdcall View3D_PopulationBlocksSet(view3d::Population population, int first_block, view3d::PopulationBlockDesc const* blocks, int count)
{
	// The caller's array is borrowed only while the DLL owns the lock.
	try
	{
		// Native bounds have SIMD alignment; the public records are packed at float alignment.
		Validate(population);
		DllLockGuard;
		if (count < 0 || count > population->BlockCapacity() || (count != 0 && blocks == nullptr))
			throw std::invalid_argument("Invalid population block array");

		// Convert the complete batch before changing any block.
		auto defs = std::vector<rdr12::PopulationBlockDesc>();
		defs.reserve(s_cast<size_t>(count));
		for (auto const& b : std::span{ blocks, s_cast<size_t>(count) })
			defs.push_back({ To<pr::BBox>(b.m_bbox), b.m_first, b.m_capacity, b.m_live_count });

		population->SetBlocks(first_block, defs);
	}
	CatchAndReport(View3D_PopulationBlocksSet, , );
}
VIEW3D_API void __stdcall View3D_PopulationBlockRemove(view3d::Population population, int index)
{
	try
	{
		Validate(population);
		DllLockGuard;
		population->RemoveBlock(index);
	}
	CatchAndReport(View3D_PopulationBlockRemove, , );
}
VIEW3D_API void __stdcall View3D_PopulationCoverageSet(view3d::Population population, float coverage)
{
	try
	{
		Validate(population);
		DllLockGuard;
		population->SetCoverage(coverage);
	}
	CatchAndReport(View3D_PopulationCoverageSet, , );
}
VIEW3D_API void __stdcall View3D_PopulationReflectedSet(view3d::Population population, BOOL reflected)
{
	try
	{
		Validate(population);
		DllLockGuard;
		population->SetReflected(reflected != 0);
	}
	CatchAndReport(View3D_PopulationReflectedSet, , );
}
VIEW3D_API uint32_t __stdcall View3D_PopulationDitherWord(view3d::Vec4 origin, float coverage, BOOL complement)
{
	try
	{
		// A pure function of its arguments, so no renderer lock is needed
		return PopulationDitherWord(To<v4>(origin), coverage, complement != 0);
	}
	CatchAndReport(View3D_PopulationDitherWord, , 0U);
}

// Copy instance records into a range of slots
VIEW3D_API void __stdcall View3D_PopulationInstancesUpdate(view3d::Population population, int first, view3d::PopulationInstance const* instances, int count)
{
	// The public record has the layout of the native record, so the caller's array is copied without conversion.
	static_assert(sizeof(view3d::PopulationInstance) == sizeof(rdr12::PopulationInstance));
	static_assert(offsetof(view3d::PopulationInstance, m_tint) == offsetof(rdr12::PopulationInstance, tint));
	static_assert(offsetof(view3d::PopulationInstance, m_flags) == offsetof(rdr12::PopulationInstance, flags));
	static_assert(offsetof(view3d::PopulationInstance, m_payload) == offsetof(rdr12::PopulationInstance, payload));
	static_assert(offsetof(view3d::PopulationInstance, m_prototype) == offsetof(rdr12::PopulationInstance, prototype));
	try
	{
		Validate(population);
		if (count < 0 || (instances == nullptr && count != 0))
			throw std::invalid_argument("Population instance array is invalid");

		DllLockGuard;
		population->UpdateInstances(first, std::span{ reinterpret_cast<rdr12::PopulationInstance const*>(instances), s_cast<size_t>(count) });
	}
	CatchAndReport(View3D_PopulationInstancesUpdate, , );
}

// Copy bytes into the payload buffer
VIEW3D_API void __stdcall View3D_PopulationPayloadUpdate(view3d::Population population, int64_t ofs, void const* data, int64_t size)
{
	try
	{
		Validate(population);
		if (size < 0 || (data == nullptr && size != 0))
			throw std::invalid_argument("Population payload data is invalid");

		DllLockGuard;
		population->UpdatePayload(ofs, std::span{ static_cast<uint8_t const*>(data), s_cast<size_t>(size) });
	}
	CatchAndReport(View3D_PopulationPayloadUpdate, , );
}

// Queue a GPU producer dispatch for a population
VIEW3D_API void __stdcall View3D_PopulationProduce(view3d::Population population, void const* cs_bytecode, size_t cs_bytecode_size, void const* constants, size_t constants_size, int groups_x, int groups_y, int groups_z)
{
	try
	{
		// The population validates the bytecode, constants, and group counts.
		Validate(population);
		if (cs_bytecode == nullptr || constants == nullptr)
			throw std::invalid_argument("Population producer bytecode and constants are required");

		DllLockGuard;
		auto bytecode = std::span(static_cast<uint8_t const*>(cs_bytecode), cs_bytecode_size);
		auto data = std::span(static_cast<std::byte const*>(constants), constants_size);
		population->Produce(bytecode, data, iv3(groups_x, groups_y, groups_z));
	}
	CatchAndReport(View3D_PopulationProduce, , );
}

// Read the population's diagnostics.
VIEW3D_API BOOL __stdcall View3D_PopulationStats(view3d::Population population, view3d::PopulationStats& stats)
{
	try
	{
		Validate(population);
		DllLockGuard;
		auto s = population->Stats();
		auto const& c = s.m_classified;
		stats = view3d::PopulationStats{
			.m_instance_capacity = s.m_instance_capacity,
			.m_block_capacity = s.m_block_capacity,
			.m_active_blocks = s.m_active_blocks,
			.m_admitted_instances = s.m_admitted_instances,
			.m_resident_bytes = s.m_resident_bytes,
			.m_scratch_bytes = s.m_scratch_bytes,
			.m_scratch_high_water = s.m_scratch_high_water,
			.m_upload_bytes = s.m_upload_bytes,
			.m_producer_dispatches = s.m_producer_dispatches,
			.m_views = s.m_views,
			.m_blocks_rejected = c.m_blocks_rejected,
			.m_blocks_overflow = c.m_blocks_overflow,
			.m_instances_tested = c.m_instances_tested,
			.m_entries_emitted = c.m_entries_emitted,
			.m_entries_per_lod = {},
			.m_indirect_draws = c.m_indirect_draws,
			.m_live_count_violations = c.m_live_count_violations,
		};
		static_assert(std::size(view3d::PopulationStats{}.m_entries_per_lod) == PopulationMaxLods);
		static_assert(sizeof(view3d::PopulationStats) == 24 * 8, "Must match 'View3d.PopulationStats' in Rylogic.Gfx");
		for (int lod = 0; lod != PopulationMaxLods; ++lod)
			stats.m_entries_per_lod[lod] = c.m_entries_per_lod[lod];

		return TRUE;
	}
	CatchAndReport(View3D_PopulationStats, , FALSE);
}

// Blend a retained source cubemap and independent direction frames into an existing atmosphere.
VIEW3D_API BOOL __stdcall View3D_ObjectBlendProceduralSky(view3d::Object object, view3d::CubeMap background, float weight, view3d::Mat4x4 const& world_to_sky, view3d::Mat4x4 const& world_to_background)
{
	try
	{
		Validate(object);
		DllLockGuard;
		Dll().ObjectBlendProceduralSky(object, TextureCubePtr(background, true), weight, To<m4x4>(world_to_sky), To<m4x4>(world_to_background));
		return TRUE;
	}
	CatchAndReport(View3D_ObjectBlendProceduralSky, , FALSE);
}

// Convert the DLL rain settings to the renderer's settings.
static game_systems::RainSettings ToRainSettings(view3d::RainSettings const& s)
{
	// Copy field by field because the DLL vector types differ from the renderer's
	static_assert(sizeof(view3d::RainSettings) == 112, "Must match the managed View3d.RainSettings layout");
	return game_systems::RainSettings{
		.m_intensity = s.m_intensity,
		.m_wind = To<v4>(s.m_wind),
		.m_fall_velocity = To<v4>(s.m_fall_velocity),
		.m_camera_velocity = To<v4>(s.m_camera_velocity),
		.m_colour = To<v4>(s.m_colour),
		.m_clip_plane = To<v4>(s.m_clip_plane),
		.m_opacity = s.m_opacity,
		.m_streak_time = s.m_streak_time,
		.m_drop_width = s.m_drop_width,
		.m_sway = s.m_sway,
		.m_sway_period = s.m_sway_period,
		.m_time = s.m_time,
	};
}

// Create camera-centred rain with ordinary View3D object ownership.
VIEW3D_API view3d::Object __stdcall View3D_ObjectCreateRain(char const* name, view3d::RainSettings const& settings, GUID const* context_id)
{
	try
	{
		DllLockGuard;
		return Dll().ObjectCreateRain(name, ToRainSettings(settings), context_id);
	}
	CatchAndReport(View3D_ObjectCreateRain, , {});
}

// Report update failure explicitly so managed callers cannot mistake rejected parameters for success.
VIEW3D_API BOOL __stdcall View3D_ObjectUpdateRain(view3d::Object object, view3d::RainSettings const& settings)
{
	try
	{
		Validate(object);
		DllLockGuard;
		Dll().ObjectUpdateRain(object, ToRainSettings(settings));
		return TRUE;
	}
	CatchAndReport(View3D_ObjectUpdateRain, , FALSE);
}

// Evaluate the Sun–Earth–Moon model. It is pure maths, so it needs no context or lock.
VIEW3D_API void __stdcall View3D_CelestialEvaluate(float latitude, double day, double moon_age, view3d::CelestialState& state)
{
	// Copy field by field because the DLL vector types differ from the renderer's.
	static_assert(sizeof(view3d::CelestialState) == 116, "Must match the managed View3d.CelestialState layout");
	auto clock = game_systems::CelestialClock{ .m_latitude = latitude, .m_day = day, .m_moon_age = moon_age };
	auto sky = clock.Evaluate();
	state = view3d::CelestialState{
		.m_sun_direction = To<view3d::Vec4>(sky.m_sun_direction),
		.m_moon_direction = To<view3d::Vec4>(sky.m_moon_direction),
		.m_moon_light_direction = To<view3d::Vec4>(sky.m_moon_light_direction),
		.m_sky_to_stars = To<view3d::Mat4x4>(sky.m_sky_to_stars),
		.m_lit_fraction = sky.m_lit_fraction,
	};
}

// Create an ldr object using a callback to populate the model data.
VIEW3D_API view3d::Object __stdcall View3D_ObjectCreateWithCallback(char const* name, view3d::Colour colour, int vcount, int icount, int ncount, view3d::EditObjectCB edit_cb, GUID const& context_id)
{
	try
	{
		DllLockGuard;
		return Dll().ObjectCreateByCallback(name, To<Colour32>(colour), vcount, icount, ncount, edit_cb, context_id);
	}
	CatchAndReport(View3D_ObjectCreateWithCallback, , nullptr);
}
VIEW3D_API void __stdcall View3D_ObjectEdit(view3d::Object object, view3d::EditObjectCB edit_cb)
{
	try
	{
		Validate(object);

		DllLockGuard;
		Dll().ObjectEdit(object, edit_cb);
	}
	CatchAndReport(View3D_ObjectEdit, , );
}

// Replace the model and all child objects of 'obj' with the results of 'ldr_script'
VIEW3D_API void __stdcall View3D_ObjectUpdate(view3d::Object object, wchar_t const* ldr_script, view3d::EUpdateObject flags)
{
	try
	{
		Validate(object);

		DllLockGuard;
		Dll().UpdateObject(object, std::wstring_view{ ldr_script }, static_cast<rdr12::ldraw::EUpdateObject>(flags));
	}
	CatchAndReport(View3D_ObjectUpdate, ,);
}

// Delete an object, freeing its resources
VIEW3D_API void __stdcall View3D_ObjectDelete(view3d::Object object)
{
	try
	{
		// Delete is idempotent
		if (!object) return;
		
		DllLockGuard;
		Dll().DeleteObject(object);
	}
	CatchAndReport(View3D_ObjectDelete, ,);
}

// Create an instance of 'obj'
VIEW3D_API view3d::Object __stdcall View3D_ObjectCreateInstance(view3d::Object existing)
{
	try
	{
		Validate(existing);

		DllLockGuard;
		auto obj = CreateInstance(existing);
		if (obj) Dll().m_sources.Add(obj);
		return obj.get();
	}
	CatchAndReport(View3D_ObjectCreateInstance, , {});
}

// Return the context id that this object belongs to
VIEW3D_API GUID __stdcall View3D_ObjectContextIdGet(view3d::Object object)
{
	try
	{
		Validate(object);

		DllLockGuard;
		return object->m_context_id;
	}
	CatchAndReport(View3D_ObjectContextIdGet, , {});
}

// Return the root object of 'object' (possibly itself)
VIEW3D_API view3d::Object __stdcall View3D_ObjectGetRoot(view3d::Object object)
{
	try
	{
		Validate(object);

		DllLockGuard;
		auto p = object;
		for (; p->m_parent != nullptr; p = p->m_parent) {}
		return p;
	}
	CatchAndReport(View3D_ObjectGetRoot, , nullptr);
}

// Return the immediate parent of 'object'
VIEW3D_API view3d::Object __stdcall View3D_ObjectGetParent(view3d::Object object)
{
	try
	{
		Validate(object);

		DllLockGuard;
		return object->m_parent;
	}
	CatchAndReport(View3D_ObjectGetParent, , nullptr);
}

// Return true if 'object' is a decendant of 'parent'
VIEW3D_API BOOL __stdcall View3D_ObjectIsDescendant(pr::view3d::Object object, pr::view3d::Object parent)
{
	try
	{
		Validate(object);

		DllLockGuard;
		for (auto const* p = object; p != nullptr; p = p->m_parent)
		{
			if (p != parent) continue;
			return true;
		}
		return false;
	}
	CatchAndReport(View3D_ObjectIsDescendant, , false);
}

// Return a child object of 'object'
VIEW3D_API view3d::Object __stdcall View3D_ObjectGetChildByName(view3d::Object object, char const* name)
{
	try
	{
		Validate(object);

		DllLockGuard;
		return object->Child(name);
	}
	CatchAndReport(View3D_ObjectGetChildByName, , nullptr);
}
VIEW3D_API view3d::Object __stdcall View3D_ObjectGetChildByIndex(view3d::Object object, int index)
{
	try
	{
		Validate(object);

		DllLockGuard;
		return object->Child(index);
	}
	CatchAndReport(View3D_ObjectGetChildByIndex, , nullptr);
}

// Return the number of child objects of 'object'
VIEW3D_API int __stdcall View3D_ObjectChildCount(view3d::Object object)
{
	try
	{
		Validate(object);

		DllLockGuard;
		return int(object->m_child.size());
	}
	CatchAndReport(View3D_ObjectChildCount, object, 0);
}

// Enumerate the child objects of 'object'. (Not recursive)
VIEW3D_API void __stdcall View3D_ObjectEnumChildren(view3d::Object object, view3d::EnumObjectsCB enum_objects_cb)
{
	try
	{
		Validate(object);

		DllLockGuard;
		for (auto& child : object->m_child)
		{
			if (enum_objects_cb(child.get())) continue;
			break;
		}
	}
	CatchAndReport(View3D_ObjectEnumChildren, object, );
}

// Get/Set the name of 'object'
VIEW3D_API StrView __stdcall View3D_ObjectNameGet(view3d::Object object)
{
	try
	{
		Validate(object);

		DllLockGuard;
		return { object->m_name.data(), object->m_name.size() };
	}
	CatchAndReport(View3D_ObjectNameGet, , {});
}
VIEW3D_API void __stdcall View3D_ObjectNameSet(view3d::Object object, char const* name)
{
	try
	{
		Validate(object);

		DllLockGuard;
		object->m_name.assign(std::string_view{ name });
	}
	CatchAndReport(View3D_ObjectNameGet, ,);
}

// Get the type of 'object'
VIEW3D_API StrView __stdcall View3D_ObjectTypeGet(view3d::Object object)
{
	try
	{
		Validate(object);

		DllLockGuard;
		std::string_view ty(Enum<rdr12::ldraw::ELdrObject>::ToStringA(object->m_type));
		return { ty.data(), ty.size() };
	}
	CatchAndReport(View3D_ObjectTypeGet, , {});
}

// Get/Set the current or base colour of an object (the first object to match 'name') (See LdrObject::Apply)
VIEW3D_API view3d::Colour __stdcall View3D_ObjectColourGet(view3d::Object object, BOOL base_colour, char const* name)
{
	try
	{
		Validate(object);

		DllLockGuard;
		return To<view3d::Colour>(object->Colour(base_colour != 0, name));
	}
	CatchAndReport(View3D_ObjectColourGet, ,view3d::Colour(0xFFFFFFFF));
}
VIEW3D_API void __stdcall View3D_ObjectColourSet(view3d::Object object, BOOL base_colour, view3d::Colour colour, char const* name, view3d::EColourOp op, float op_value)
{
	try
	{
		Validate(object);

		DllLockGuard;
		object->Colour(base_colour != 0, Colour32(colour), name, static_cast<rdr12::ldraw::EColourOp>(op), op_value);
	}
	CatchAndReport(View3D_ObjectColourSet, ,);
}

// Return the selected packed target and blend weight.
VIEW3D_API view3d::Colour __stdcall View3D_ObjectColourBlendGet(view3d::Object object, char const* name)
{
	// Use the normal DLL error reporting and serialization boundary.
	try
	{
		// Read only instance state, never shared model data.
		Validate(object);
		DllLockGuard;
		return To<view3d::Colour>(object->ColourBlend(name));
	}
	CatchAndReport(View3D_ObjectColourBlendGet, , view3d::Colour(0));
}

// Set an instance-owned, linear RGB surface override. See View3D_ObjectColourBlendSet's public contract.
VIEW3D_API void __stdcall View3D_ObjectColourBlendSet(view3d::Object object, view3d::Colour blend, char const* name)
{
	// Use the normal DLL error reporting and serialization boundary.
	try
	{
		// Validate before applying the change to the requested hierarchy.
		Validate(object);
		DllLockGuard;
		object->ColourBlend(Colour32(blend), name);
	}
	CatchAndReport(View3D_ObjectColourBlendSet, ,);
}

// Return the screen-door dither word of the first matching object.
VIEW3D_API uint32_t __stdcall View3D_ObjectDitherGet(view3d::Object object, char const* name)
{
	// Use the normal DLL error reporting and serialization boundary.
	try
	{
		// Read only instance state, never shared model data.
		Validate(object);
		DllLockGuard;
		return object->Dither(name);
	}
	CatchAndReport(View3D_ObjectDitherGet, , 0U);
}

// Set the instance-owned screen-door dither word. See View3D_ObjectDitherSet's public contract.
VIEW3D_API void __stdcall View3D_ObjectDitherSet(view3d::Object object, uint32_t dither, char const* name)
{
	// Use the normal DLL error reporting and serialization boundary.
	try
	{
		// Validate before applying the change to the requested hierarchy.
		Validate(object);
		DllLockGuard;
		object->Dither(dither, name);
	}
	CatchAndReport(View3D_ObjectDitherSet, ,);
}

// Return the emissive scale of the first selected object.
VIEW3D_API float __stdcall View3D_ObjectEmissiveScaleGet(view3d::Object object, char const* name)
{
	// Use the normal DLL error reporting and serialization boundary.
	try
	{
		// Read only instance state, never shared model data.
		Validate(object);
		DllLockGuard;
		return object->EmissiveScale(name);
	}
	CatchAndReport(View3D_ObjectEmissiveScaleGet, , 1.0f);
}

// Set the instance-owned multiplier of material emissive colour. See View3D_ObjectEmissiveScaleSet's public contract.
VIEW3D_API void __stdcall View3D_ObjectEmissiveScaleSet(view3d::Object object, float scale, char const* name)
{
	// Use the normal DLL error reporting and serialization boundary.
	try
	{
		// Validate before applying the change to the requested hierarchy.
		Validate(object);
		DllLockGuard;
		object->EmissiveScale(scale, name);
	}
	CatchAndReport(View3D_ObjectEmissiveScaleSet, ,);
}

// Return the soft depth of the first selected object.
VIEW3D_API float __stdcall View3D_ObjectSoftDepthGet(view3d::Object object, char const* name)
{
	// Use the normal DLL error reporting and serialization boundary.
	try
	{
		// Read only instance state, never shared model data.
		Validate(object);
		DllLockGuard;
		return object->SoftDepth(name);
	}
	CatchAndReport(View3D_ObjectSoftDepthGet, , 0.0f);
}

// Set the soft depth of transparent intersections. See View3D_ObjectSoftDepthSet's public contract.
VIEW3D_API void __stdcall View3D_ObjectSoftDepthSet(view3d::Object object, float depth, char const* name)
{
	// Use the normal DLL error reporting and serialization boundary.
	try
	{
		// Validate before applying the change to the requested hierarchy.
		Validate(object);
		DllLockGuard;
		object->SoftDepth(depth, name);
	}
	CatchAndReport(View3D_ObjectSoftDepthSet, ,);
}

// Return the additive fraction of the first selected object.
VIEW3D_API float __stdcall View3D_ObjectAdditiveFractionGet(view3d::Object object, char const* name)
{
	// Use the normal DLL error reporting and serialization boundary.
	try
	{
		// Read only instance state, never shared model data.
		Validate(object);
		DllLockGuard;
		return object->AdditiveFraction(name);
	}
	CatchAndReport(View3D_ObjectAdditiveFractionGet, , 0.0f);
}

// Set the additive fraction of weighted transparent light. See View3D_ObjectAdditiveFractionSet's public contract.
VIEW3D_API void __stdcall View3D_ObjectAdditiveFractionSet(view3d::Object object, float fraction, char const* name)
{
	// Use the normal DLL error reporting and serialization boundary.
	try
	{
		// Validate before applying the change to the requested hierarchy.
		Validate(object);
		DllLockGuard;
		object->AdditiveFraction(fraction, name);
	}
	CatchAndReport(View3D_ObjectAdditiveFractionSet, ,);
}

// Set the model drawn into shadow maps in place of the object's model. See View3D_ObjectShadowModelSet's public contract.
VIEW3D_API void __stdcall View3D_ObjectShadowModelSet(view3d::Object object, view3d::Object source, char const* name)
{
	// Use the normal DLL error reporting and serialization boundary.
	try
	{
		// The source object's own model is the shadow model, in the same way that population LODs use their objects' models.
		Validate(object);
		DllLockGuard;
		object->ShadowModel(source != nullptr ? source->m_model : nullptr, name);
	}
	CatchAndReport(View3D_ObjectShadowModelSet, ,);
}

// Reset the object colour back to its default
VIEW3D_API void __stdcall View3D_ObjectResetColour(view3d::Object object, char const* name)
{
	try
	{
		Validate(object);

		DllLockGuard;
		object->ResetColour(name);
	}
	CatchAndReport(View3D_ObjectResetColour, ,);
}

// Get/Set the object to world transform for this object or the first child object that matches 'name'.
// Note, setting the o2w for a child object positions the object in world space rather than parent space
// (internally the appropriate O2P transform is calculated to put the object at the given O2W location)
VIEW3D_API view3d::Mat4x4 __stdcall View3D_ObjectO2WGet(view3d::Object object, char const* name)
{
	try
	{
		Validate(object);

		DllLockGuard;
		return To<view3d::Mat4x4>(object->O2W(name));
	}
	CatchAndReport(View3D_ObjectO2WGet, , To<view3d::Mat4x4>(m4x4::Identity()));
}
// Validate and apply one world transform while the caller owns the DLL lock.
static void SetObjectO2W(view3d::Object object, view3d::Mat4x4 const& o2w, char const* name)
{
	// Convert the public float layout before using the aligned native maths type.
	Validate(object);
	auto transform = To<m4x4>(o2w);
	if (!IsAffine(transform))
		throw std::runtime_error("invalid object to world transform");

	// A child transform is placed relative to its parent by the object itself.
	object->O2W(transform, name);
}
VIEW3D_API void __stdcall View3D_ObjectO2WSet(view3d::Object object, view3d::Mat4x4 const& o2w, char const* name)
{
	try
	{
		// Serialize the change with rendering and other object setters.
		DllLockGuard;
		SetObjectO2W(object, o2w, name);
	}
	CatchAndReport(View3D_ObjectO2WSet, ,);
}

// Get/Set the object to parent transform for an object.
// This is the object to world transform for objects without parents.
// Note: In "*Box b { 1 1 1 *o2w{*pos{1 2 3}} }" setting this transform overwrites the "*o2w{*pos{1 2 3}}".
VIEW3D_API view3d::Mat4x4 __stdcall View3D_ObjectO2PGet(view3d::Object object, char const* name)
{
	try
	{
		Validate(object);

		DllLockGuard;
		return To<view3d::Mat4x4>(object->O2P(name));
	}
	CatchAndReport(View3D_ObjectGetO2P, , To<view3d::Mat4x4>(m4x4::Identity()));
}
VIEW3D_API void __stdcall View3D_ObjectO2PSet(view3d::Object object, view3d::Mat4x4 const& o2p, char const* name)
{
	try
	{
		Validate(object);
		if (!FEql(o2p.w.w, 1.0f))
			throw std::runtime_error("invalid object to parent transform");

		DllLockGuard;
		object->O2P(To<m4x4>(o2p), name);
	}
	CatchAndReport(View3D_ObjectSetO2P, ,);
}

// Get/Set the animation time to apply to 'object'
VIEW3D_API double __stdcall View3D_ObjectAnimTimeGet(view3d::Object object, char const* name)
{
	try
	{
		Validate(object);

		DllLockGuard;
		return object->AnimTime(name);
	}
	CatchAndReport(View3D_ObjectAnimTimeGet, , 0.0);
}
VIEW3D_API void __stdcall View3D_ObjectAnimTimeSet(view3d::Object object, double time_s, char const* name)
{
	try
	{
		Validate(object);

		DllLockGuard;
		object->AnimTime(time_s, name);
	}
	CatchAndReport(View3D_ObjectAnimTimeSet, ,);
}

// Apply independent root-object setters under one lock, with the same per-setter diagnostics as the individual calls.
VIEW3D_API void __stdcall View3D_ObjectsPresent(view3d::ObjectPresentation const* updates, int count)
{
	// The caller owns the array and object handles for this synchronous call.
	try
	{
		// Reject an invalid batch before applying any changes.
		if (count < 0 || (count != 0 && updates == nullptr))
			throw std::invalid_argument("Invalid object presentation array");

		// A bad transform must not drop its object's time change or the remaining objects' updates.
		DllLockGuard;
		auto apply = [](char const* setter, auto&& fn)
		{
			// Report errors through the same callback as the individual setter.
			try { fn(); }
			catch (std::exception const& ex) { Dll().ReportAPIError(setter, nullptr, &ex); }
			catch (...) { Dll().ReportAPIError(setter, nullptr, nullptr); }
		};
		for (auto const& update : std::span{ updates, s_cast<size_t>(count) })
		{
			// Omitted fields keep their old values, even on an object that is out of the scene.
			if (update.m_place)
				apply("View3D_ObjectO2WSet", [&] { SetObjectO2W(update.m_object, update.m_o2w, nullptr); });

			if (update.m_animate)
			{
				// Animated roots use the same time propagation as the ordinary setter.
				apply("View3D_ObjectAnimTimeSet", [&]
				{
					// Validate the handle before touching the object hierarchy.
					Validate(update.m_object);
					update.m_object->AnimTime(update.m_time_s, nullptr);
				});
			}
		}
	}
	CatchAndReport(View3D_ObjectsPresent, ,);
}

// Drive the skinned model of 'object' (or children matching 'name') from caller-published bone poses
VIEW3D_API void __stdcall View3D_ObjectPoseSnapshotsCreate(view3d::Object object, char const* name)
{
	try
	{
		// The skeleton comes from the first skinned model in the matching objects
		Validate(object);
		DllLockGuard;
		SkeletonPtr skeleton;
		object->Apply([&](rdr12::ldraw::LdrObject* ob)
		{
			// Stop at the first object with a skinned model
			if (!ob->m_model || !ob->m_model->m_skin)
				return true;

			skeleton = ob->m_model->m_skin.m_skeleton;
			return false;
		}, name);
		if (skeleton == nullptr)
			throw std::runtime_error("Object has no skinned model");

		// One pose, shared by every matching object, so that all skinned parts of the hierarchy move together
		ResourceFactory factory(Dll().m_rdr);
		auto animator = AnimatorPtr{ ::pr::compute::New<Animator_PoseSnapshots>(skeleton), true };
		auto pose = PosePtr{ ::pr::compute::New<Pose>(factory, skeleton, animator, EAnimStyle::Continuous, EAnimFlags::None, TimeRange{ 0, 0 }, 1.0, 0.0), true };
		object->Apply([&](rdr12::ldraw::LdrObject* ob)
		{
			// Window animation steps only advance objects flagged as animated
			ob->m_pose = pose;
			ob->Flags(rdr12::ldraw::ELdrFlags::Animated, true);
			return true;
		}, name);
	}
	CatchAndReport(View3D_ObjectPoseSnapshotsCreate, ,);
}

// Publish a new bone pose for 'object'. 'bones' are bone-to-parent transforms in skeleton bone order, and 'time_s' must increase with each call.
VIEW3D_API void __stdcall View3D_ObjectPoseSnapshotPublish(view3d::Object object, view3d::Mat4x4 const* bones, int bone_count, double time_s, char const* name)
{
	try
	{
		// Find the snapshot animator created by 'View3D_ObjectPoseSnapshotsCreate'
		Validate(object);
		DllLockGuard;
		auto obj = object->Child(name);
		auto animator = obj && obj->m_pose ? dynamic_cast<Animator_PoseSnapshots*>(obj->m_pose->m_animator.get()) : nullptr;
		if (animator == nullptr)
			throw std::runtime_error("Object does not have a pose snapshot animator");

		// Validate the snapshot at the DLL boundary, since 'Publish' only asserts
		if (bone_count != animator->m_bone_count)
			throw std::runtime_error(std::format("Expected {} bones, got {}", animator->m_bone_count, bone_count));
		if (!(time_s > animator->m_time[1]))
			throw std::runtime_error("Pose snapshot times must increase");

		// The view3d and maths matrix types share the same layout
		static_assert(sizeof(view3d::Mat4x4) == sizeof(m4x4));
		animator->Publish({ reinterpret_cast<m4x4 const*>(bones), s_cast<size_t>(bone_count) }, time_s);
		obj->m_pose->InvalidateGpuData();
	}
	CatchAndReport(View3D_ObjectPoseSnapshotPublish, ,);
}

// Convert bone-to-parent transforms of the skeleton of 'object' (or children matching 'name') to object-space skinning matrices.
VIEW3D_API void __stdcall View3D_ObjectSkinningPalettes(view3d::Object object, view3d::Mat4x4 const* bones, int matrix_count, int frame_count, view3d::Mat4x4* palette_out, char const* name)
{
	try
	{
		// The skeleton comes from the first skinned model in the matching objects, as for 'View3D_ObjectPoseSnapshotsCreate'
		Validate(object);
		DllLockGuard;
		SkeletonPtr skeleton;
		object->Apply([&](rdr12::ldraw::LdrObject* ob)
		{
			// Stop at the first object with a skinned model
			if (!ob->m_model || !ob->m_model->m_skin)
				return true;

			skeleton = ob->m_model->m_skin.m_skeleton;
			return false;
		}, name);
		if (skeleton == nullptr)
			throw std::runtime_error("Object has no skinned model");

		// Validate the caller's buffers at the DLL boundary
		if (bones == nullptr || palette_out == nullptr)
			throw std::runtime_error("Bone and palette buffers are required");
		auto const bone_count = skeleton->BoneCount();
		if (frame_count <= 0 || int64_t(frame_count) * bone_count != matrix_count)
			throw std::runtime_error(std::format("Expected {} bones per frame, got {} matrices for {} frames", bone_count, matrix_count, frame_count));

		// Convert in the output buffer. The view3d and maths matrix types share the same layout
		static_assert(sizeof(view3d::Mat4x4) == sizeof(m4x4));
		auto palettes = std::span{ palette_out, s_cast<size_t>(matrix_count) };
		std::memmove(palettes.data(), bones, palettes.size_bytes());
		for (int frame = 0; frame != frame_count; ++frame)
		{
			// Parent transforms belong only to this frame, including when input and output share storage.
			skeleton->SkinningMatrices(palettes.subspan(s_cast<size_t>(frame) * bone_count, bone_count));
		}
	}
	CatchAndReport(View3D_ObjectSkinningPalettes, ,);
}

// Return the model space bounding box for 'object'
VIEW3D_API view3d::BBox __stdcall View3D_ObjectBBoxMS(view3d::Object object, view3d::EBBoxFlags bbox_flags)
{
	try
	{
		Validate(object);

		DllLockGuard;
		return To<view3d::BBox>(object->BBoxMS(static_cast<rdr12::ldraw::EBBoxFlags>(bbox_flags)));
	}
	CatchAndReport(View3D_ObjectBBoxMS, , {});
}

// Get/Set the object visibility. See LdrObject::Apply for docs on the format of 'name'
VIEW3D_API BOOL __stdcall View3D_ObjectVisibilityGet(view3d::Object object, char const* name)
{
	try
	{
		Validate(object);

		DllLockGuard;
		return const_cast<rdr12::ldraw::LdrObject const*>(object)->Visible(name);
	}
	CatchAndReport(View3D_ObjectGetVisibility, ,FALSE);
}
VIEW3D_API void __stdcall View3D_ObjectVisibilitySet(view3d::Object object, BOOL visible, char const* name)
{
	try
	{
		Validate(object);

		DllLockGuard;
		object->Visible(visible != 0, name);
	}
	CatchAndReport(View3D_ObjectSetVisibility, ,);
}

// Get/Set wireframe mode for an object (the first object to match 'name'). (See LdrObject::Apply)
VIEW3D_API BOOL __stdcall View3D_ObjectWireframeGet(view3d::Object object, char const* name)
{
	try
	{
		Validate(object);

		DllLockGuard;
		return const_cast<rdr12::ldraw::LdrObject const*>(object)->Wireframe(name);
	}
	CatchAndReport(View3D_ObjectWireframeGet, , FALSE);
}
VIEW3D_API void __stdcall View3D_ObjectWireframeSet(view3d::Object object, BOOL wire_frame, char const* name)
{
	try
	{
		Validate(object);

		DllLockGuard;
		object->Wireframe(wire_frame != 0, name);
	}
	CatchAndReport(View3D_ObjectWireframeSet, , );
}

// Get/Set the object flags. See LdrObject::Apply for docs on the format of 'name'
VIEW3D_API view3d::ELdrFlags __stdcall View3D_ObjectFlagsGet(view3d::Object object, char const* name)
{
	try
	{
		Validate(object);

		DllLockGuard;
		return static_cast<view3d::ELdrFlags>(object->Flags(name));
	}
	CatchAndReport(View3D_ObjectFlagsGet, ,view3d::ELdrFlags::None);
}
VIEW3D_API void __stdcall View3D_ObjectFlagsSet(view3d::Object object, view3d::ELdrFlags flags, BOOL state, char const* name)
{
	try
	{
		Validate(object);

		DllLockGuard;
		object->Flags(static_cast<rdr12::ldraw::ELdrFlags>(flags), state != 0, name);
	}
	CatchAndReport(View3D_ObjectFlagsSet, ,);
}

// Get/Set the reflectivity of an object (the first object to match 'name') (See LdrObject::Apply)
VIEW3D_API float __stdcall View3D_ObjectReflectivityGet(view3d::Object object, char const* name)
{
	try
	{
		Validate(object);

		DllLockGuard;
		return object->Reflectivity(name);
	}
	CatchAndReport(View3D_ObjectReflectivityGet, ,0);
}
VIEW3D_API void __stdcall View3D_ObjectReflectivitySet(view3d::Object object, float reflectivity, char const* name)
{
	try
	{
		Validate(object);

		DllLockGuard;
		object->Reflectivity(reflectivity, name);
	}
	CatchAndReport(View3D_ObjectReflectivitySet, ,);
}

// Get/Set the sort group for the object or its children. (See LdrObject::Apply)
VIEW3D_API view3d::ESortGroup __stdcall View3D_ObjectSortGroupGet(view3d::Object object, char const* name)
{
	try
	{
		Validate(object);

		DllLockGuard;
		return static_cast<view3d::ESortGroup>(object->SortGroup(name));
	}
	CatchAndReport(View3D_ObjectSortGroupGet, ,view3d::ESortGroup::Default);
}
VIEW3D_API void __stdcall View3D_ObjectSortGroupSet(view3d::Object object, view3d::ESortGroup group, char const* name)
{
	try
	{
		Validate(object);

		DllLockGuard;
		object->SortGroup(static_cast<rdr12::ESortGroup>(group), name);
	}
	CatchAndReport(View3D_ObjectSortGroupSet, ,);
}

// Get/Set 'show normals' mode for an object (the first object to match 'name') (See LdrObject::Apply)
VIEW3D_API BOOL __stdcall View3D_ObjectNormalsGet(view3d::Object object, char const* name)
{
	try
	{
		Validate(object);

		DllLockGuard;
		return const_cast<rdr12::ldraw::LdrObject const*>(object)->Normals(name);
	}
	CatchAndReport(View3D_ObjectNormalsGet, , FALSE);
}
VIEW3D_API void __stdcall View3D_ObjectNormalsSet(view3d::Object object, BOOL show, char const* name)
{
	try
	{
		Validate(object);

		// Normals length is a scene-wide property set in View3D_WindowNormalsLength
		DllLockGuard;
		object->Normals(show, name);
	}
	CatchAndReport(View3D_ObjectNormalsSet, , );
}

// Set the texture/sampler for all nuggets of 'object' or its children. (See LdrObject::Apply)
VIEW3D_API void __stdcall View3D_ObjectSetTexture(view3d::Object object, view3d::Texture tex, char const* name)
{
	try
	{
		Validate(object);

		DllLockGuard;
		object->SetTexture(tex, name);
	}
	CatchAndReport(View3D_ObjectSetTexture, ,);
}
VIEW3D_API void __stdcall View3D_ObjectSetSampler(view3d::Object object, view3d::Sampler sam, char const* name)
{
	try
	{
		Validate(object);

		DllLockGuard;
		object->SetSampler(sam, name);
	}
	CatchAndReport(View3D_ObjectSetSampler, ,);
}

// Get/Set the nugget flags on an object or its children (See LdrObject::Apply)
VIEW3D_API view3d::ENuggetFlag __stdcall View3D_ObjectNuggetFlagsGet(view3d::Object object, char const* name, int index)
{
	try
	{
		Validate(object);

		DllLockGuard;
		return static_cast<view3d::ENuggetFlag>(object->NuggetFlags(name, index));
	}
	CatchAndReport(View3D_ObjectNuggetFlagsGet, ,view3d::ENuggetFlag::None);
}
VIEW3D_API void __stdcall View3D_ObjectNuggetFlagsSet(view3d::Object object, view3d::ENuggetFlag flags, BOOL state, char const* name, int index)
{
	try
	{
		Validate(object);

		DllLockGuard;
		object->NuggetFlags(static_cast<rdr12::ENuggetFlag>(flags), state != 0, name, index);
	}
	CatchAndReport(View3D_ObjectNuggetFlagsSet, ,);
}

// Get/Set the tint colour for a nugget within the model of an object or its children. (See LdrObject::Apply)
VIEW3D_API view3d::Colour __stdcall View3D_ObjectNuggetTintGet(view3d::Object object, char const* name, int index)
{
	try
	{
		Validate(object);

		DllLockGuard;
		return static_cast<view3d::Colour>(object->NuggetTint(name, index));
	}
	CatchAndReport(View3D_ObjectNuggetTintGet, , {});
}
VIEW3D_API void __stdcall View3D_ObjectNuggetTintSet(view3d::Object object, view3d::Colour colour, char const* name, int index)
{
	try
	{
		Validate(object);

		DllLockGuard;
		object->NuggetTint(static_cast<Colour32>(colour), name, index);
	}
	CatchAndReport(View3D_ObjectNuggetTintSet, ,);
}

namespace
{
	// Convert public procedural parameters into the renderer material component.
	materials::ProceduralSurface ToProceduralSurface(view3d::ProceduralSurface const& surface)
	{
		// Preserve all caller-owned values while translating only ABI representation.
		auto result = materials::ProceduralSurface{
			.m_coordinate_space = static_cast<materials::EProceduralCoordinateSpace>(surface.m_coordinate_space),
			.m_seed = surface.m_seed,
			.m_feature_scale = surface.m_feature_scale,
			.m_coordinate_origin = To<v4>(surface.m_coordinate_origin),
			.m_palette = {
				pr::Colour(Colour32(surface.m_colour0)),
				pr::Colour(Colour32(surface.m_colour1)),
				pr::Colour(Colour32(surface.m_colour2)),
				pr::Colour(Colour32(surface.m_colour3)),
			},
			.m_axis_scale = To<v4>(surface.m_axis_scale),
			.m_normal_strength = surface.m_normal_strength,
			.m_roughness_min = surface.m_roughness_min,
			.m_roughness_max = surface.m_roughness_max,
			.m_detail = surface.m_detail,
			.m_warp = surface.m_warp,
			.m_near_feature_scale = surface.m_near_feature_scale,
			.m_near_normal_strength = surface.m_near_normal_strength,
			.m_near_fade_start = surface.m_near_fade_start,
			.m_near_fade_end = surface.m_near_fade_end,
		};
		result.Validate();
		return result;
	}

	// Convert renderer procedural parameters back into the stable public ABI.
	view3d::ProceduralSurface FromProceduralSurface(materials::ProceduralSurface const& surface)
	{
		// Return packed sRGB palette entries while retaining linear scalar parameters.
		return view3d::ProceduralSurface{
			.m_coordinate_space = static_cast<view3d::EProceduralCoordinateSpace>(surface.m_coordinate_space),
			.m_seed = surface.m_seed,
			.m_feature_scale = surface.m_feature_scale,
			.m_coordinate_origin = To<view3d::Vec4>(surface.m_coordinate_origin),
			.m_axis_scale = To<view3d::Vec4>(surface.m_axis_scale),
			.m_colour0 = static_cast<view3d::Colour>(Colour32(surface.m_palette[0])),
			.m_colour1 = static_cast<view3d::Colour>(Colour32(surface.m_palette[1])),
			.m_colour2 = static_cast<view3d::Colour>(Colour32(surface.m_palette[2])),
			.m_colour3 = static_cast<view3d::Colour>(Colour32(surface.m_palette[3])),
			.m_normal_strength = surface.m_normal_strength,
			.m_roughness_min = surface.m_roughness_min,
			.m_roughness_max = surface.m_roughness_max,
			.m_detail = surface.m_detail,
			.m_warp = surface.m_warp,
			.m_near_feature_scale = surface.m_near_feature_scale,
			.m_near_normal_strength = surface.m_near_normal_strength,
			.m_near_fade_start = surface.m_near_fade_start,
			.m_near_fade_end = surface.m_near_fade_end,
		};
	}

	// Return a representative visual preset expressed through the shared generic parameter block.
	view3d::ProceduralSurface ProceduralSurfacePreset(view3d::EProceduralSurfacePreset preset)
	{
		// Start from a complete world-space contract before applying preset-specific visual values.
		auto result = view3d::ProceduralSurface{
			.m_coordinate_space = view3d::EProceduralCoordinateSpace::World,
			.m_seed = 0,
			.m_feature_scale = 1.0f,
			.m_coordinate_origin = {0, 0, 0, 1},
			.m_axis_scale = {1, 1, 1, 0},
			.m_near_feature_scale = 0.5f,
			.m_near_normal_strength = 0.0f,
			.m_near_fade_start = 3.0f,
			.m_near_fade_end = 10.0f,
		};
		switch (preset)
		{
			case view3d::EProceduralSurfacePreset::Soil:
			{
				result.m_colour0 = 0xFF21140B;
				result.m_colour1 = 0xFF4A2C17;
				result.m_colour2 = 0xFF76502C;
				result.m_colour3 = 0xFFA17A4C;
				result.m_normal_strength = 0.35f;
				result.m_roughness_min = 0.72f;
				result.m_roughness_max = 0.98f;
				result.m_detail = 0.62f;
				result.m_warp = 0.35f;
				return result;
			}
			case view3d::EProceduralSurfacePreset::Grass:
			{
				result.m_colour0 = 0xFF102B0D;
				result.m_colour1 = 0xFF285A1C;
				result.m_colour2 = 0xFF4E8429;
				result.m_colour3 = 0xFF91AD52;
				result.m_axis_scale = {1, 1, 0.55f, 0};
				result.m_normal_strength = 0.42f;
				result.m_roughness_min = 0.62f;
				result.m_roughness_max = 0.94f;
				result.m_detail = 0.72f;
				result.m_warp = 0.22f;
				return result;
			}
			case view3d::EProceduralSurfacePreset::Sand:
			{
				result.m_colour0 = 0xFF8B6B3F;
				result.m_colour1 = 0xFFC09A5C;
				result.m_colour2 = 0xFFE0C184;
				result.m_colour3 = 0xFFF1DCA8;
				result.m_axis_scale = {1, 1, 0.3f, 0};
				result.m_normal_strength = 0.18f;
				result.m_roughness_min = 0.78f;
				result.m_roughness_max = 0.98f;
				result.m_detail = 0.82f;
				result.m_warp = 0.08f;
				return result;
			}
			case view3d::EProceduralSurfacePreset::Rock:
			{
				result.m_colour0 = 0xFF222528;
				result.m_colour1 = 0xFF464B4D;
				result.m_colour2 = 0xFF747774;
				result.m_colour3 = 0xFFAAA99F;
				result.m_normal_strength = 0.7f;
				result.m_roughness_min = 0.48f;
				result.m_roughness_max = 0.9f;
				result.m_detail = 0.7f;
				result.m_warp = 0.55f;
				return result;
			}
			case view3d::EProceduralSurfacePreset::Snow:
			{
				result.m_colour0 = 0xFF9BAEC0;
				result.m_colour1 = 0xFFC7D5DF;
				result.m_colour2 = 0xFFE7EFF4;
				result.m_colour3 = 0xFFFFFFFF;
				result.m_axis_scale = {1, 1, 0.45f, 0};
				result.m_normal_strength = 0.16f;
				result.m_roughness_min = 0.58f;
				result.m_roughness_max = 0.92f;
				result.m_detail = 0.42f;
				result.m_warp = 0.12f;
				return result;
			}
			default:
			{
				throw std::invalid_argument("Unknown procedural surface preset");
			}
		}
	}
}

// Return one representative preset as ordinary caller-editable procedural surface parameters.
VIEW3D_API view3d::ProceduralSurface __stdcall View3D_ProceduralSurfacePreset(view3d::EProceduralSurfacePreset preset)
{
	// Use the DLL exception boundary so invalid enum values follow repository-standard diagnostics.
	try
	{
		return ProceduralSurfacePreset(preset);
	}
	CatchAndReport(View3D_ProceduralSurfacePreset, , {});
}

// Return the procedural surface assigned to a model nugget.
VIEW3D_API BOOL __stdcall View3D_ObjectNuggetProceduralSurfaceGet(view3d::Object object, view3d::ProceduralSurface& surface, char const* name, int index)
{
	// Serialize access to model-owned material state.
	try
	{
		Validate(object);
		DllLockGuard;
		auto value = object->NuggetProceduralSurface(name, index);
		if (!value)
			return FALSE;

		surface = FromProceduralSurface(*value);
		return TRUE;
	}
	CatchAndReport(View3D_ObjectNuggetProceduralSurfaceGet, , FALSE);
}

// Assign a procedural surface to a model nugget.
VIEW3D_API void __stdcall View3D_ObjectNuggetProceduralSurfaceSet(view3d::Object object, view3d::ProceduralSurface const& surface, char const* name, int index)
{
	// Validate all public values before replacing the immutable renderer material.
	try
	{
		Validate(object);
		auto value = ToProceduralSurface(surface);
		DllLockGuard;
		object->NuggetProceduralSurface(&value, name, index);
	}
	CatchAndReport(View3D_ObjectNuggetProceduralSurfaceSet, ,);
}

// Clear a procedural surface from a model nugget.
VIEW3D_API void __stdcall View3D_ObjectNuggetProceduralSurfaceClear(view3d::Object object, char const* name, int index)
{
	// Replace the immutable renderer material while retaining its ordinary PBR channels.
	try
	{
		Validate(object);
		DllLockGuard;
		object->NuggetProceduralSurface(nullptr, name, index);
	}
	CatchAndReport(View3D_ObjectNuggetProceduralSurfaceClear, ,);
}

// Set or remove the normal map of a model nugget.
VIEW3D_API void __stdcall View3D_ObjectNuggetNormalMapSet(view3d::Object object, view3d::Texture tex, view3d::Sampler sam, view3d::ENormalMapSpace space, float scale, char const* name, int index)
{
	// Validate the public values before replacing the immutable renderer material.
	try
	{
		Validate(object);
		if ((tex == nullptr) != (sam == nullptr))
			throw std::invalid_argument("A normal map requires both a texture and a sampler, or neither");
		if (!std::isfinite(scale))
			throw std::invalid_argument("Normal map scale must be finite");

		auto map_space = materials::ENormalMapSpace::Tangent;
		switch (space)
		{
			case view3d::ENormalMapSpace::Tangent:
			{
				map_space = materials::ENormalMapSpace::Tangent;
				break;
			}
			case view3d::ENormalMapSpace::Model:
			{
				map_space = materials::ENormalMapSpace::Model;
				break;
			}
			default:
			{
				throw std::invalid_argument("Unknown normal map space");
			}
		}

		DllLockGuard;
		object->NuggetNormalMap(tex, sam, map_space, scale, name, index);
	}
	CatchAndReport(View3D_ObjectNuggetNormalMapSet, ,);
}

// Set or remove the normal map of an object's instance material override.
VIEW3D_API void __stdcall View3D_ObjectMaterialOverrideNormalMapSet(view3d::Object object, view3d::Texture tex, view3d::Sampler sam, view3d::ENormalMapSpace space, float scale, char const* name, int index)
{
	// Validate the public values before replacing the instance material.
	try
	{
		Validate(object);
		if ((tex == nullptr) != (sam == nullptr))
			throw std::invalid_argument("A normal map requires both a texture and a sampler, or neither");
		if (!std::isfinite(scale))
			throw std::invalid_argument("Normal map scale must be finite");

		auto map_space = materials::ENormalMapSpace::Tangent;
		switch (space)
		{
			case view3d::ENormalMapSpace::Tangent:
			{
				map_space = materials::ENormalMapSpace::Tangent;
				break;
			}
			case view3d::ENormalMapSpace::Model:
			{
				map_space = materials::ENormalMapSpace::Model;
				break;
			}
			default:
			{
				throw std::invalid_argument("Unknown normal map space");
			}
		}

		DllLockGuard;
		object->MaterialOverrideNormalMap(tex, sam, map_space, scale, name, index);
	}
	CatchAndReport(View3D_ObjectMaterialOverrideNormalMapSet, ,);
}

// Set or remove the shader overlay for one render step of an object's instance material override.
VIEW3D_API void __stdcall View3D_ObjectMaterialOverrideShaderSet(view3d::Object object, view3d::ERenderStep step, view3d::Shader shader, char const* name, int index)
{
	// Validate the public values before replacing the instance material.
	try
	{
		Validate(object);
		switch (step)
		{
			case view3d::ERenderStep::ForwardRender:
			case view3d::ERenderStep::RayCast:
			case view3d::ERenderStep::ShadowMap:
			{
				break;
			}
			default:
			{
				throw std::invalid_argument("Material override shaders support only Forward, RayCast, and ShadowMap render steps");
			}
		}

		DllLockGuard;
		object->MaterialOverrideShader(static_cast<rdr12::ERenderStep>(step), shader, name, index);
	}
	CatchAndReport(View3D_ObjectMaterialOverrideShaderSet, ,);
}

// Set or remove the tint mask of a model nugget.
VIEW3D_API void __stdcall View3D_ObjectNuggetTintMaskSet(view3d::Object object, view3d::Texture tex, view3d::Sampler sam, char const* name, int index)
{
	// Validate the public values before replacing the immutable renderer material.
	try
	{
		Validate(object);
		if ((tex == nullptr) != (sam == nullptr))
			throw std::invalid_argument("A tint mask requires both a texture and a sampler, or neither");

		DllLockGuard;
		object->NuggetTintMask(tex, sam, name, index);
	}
	CatchAndReport(View3D_ObjectNuggetTintMaskSet, ,);
}

// Set or remove the detail-normal slope map of a simple-material model nugget.
VIEW3D_API void __stdcall View3D_ObjectNuggetDetailNormalsSet(view3d::Object object, view3d::Texture tex, view3d::Sampler sam, char const* name, int index)
{
	// A map needs both resources; null for both removes detail normals.
	try
	{
		Validate(object);
		if ((tex == nullptr) != (sam == nullptr))
			throw std::invalid_argument("Detail normals require both a texture and a sampler, or neither");

		DllLockGuard;
		object->NuggetDetailNormals(tex, sam, name, index);
	}
	CatchAndReport(View3D_ObjectNuggetDetailNormalsSet, ,);
}

// Set or remove the GPU-written draw arguments of an object's nugget.
VIEW3D_API void __stdcall View3D_ObjectNuggetDrawArgsSet(view3d::Object object, void* buffer, int64_t offset, void* bounds, int capacity, int index)
{
	// The record and the instance bounds must lie within their buffers; their contents are the caller's.
	try
	{
		Validate(object);
		auto* res = static_cast<ID3D12Resource*>(buffer);
		auto* bnd = static_cast<ID3D12Resource*>(bounds);
		if (res != nullptr && (offset < 0 || offset % 4 != 0 || s_cast<uint64_t>(offset) + sizeof(D3D12_DRAW_INDEXED_ARGUMENTS) > res->GetDesc().Width))
			throw std::invalid_argument("Draw arguments must be a 4-byte aligned record within the buffer");
		if (res != nullptr && (bnd == nullptr || capacity < 1 || capacity > NuggetDrawArgs::MaxCapacity || s_cast<uint64_t>(capacity) * sizeof(v4) > bnd->GetDesc().Width))
			throw std::invalid_argument("Draw arguments need a capacity in [1, 65535*64] and a bounds buffer of at least one float4 per instance");

		DllLockGuard;
		object->NuggetDrawArgs(res, offset, res != nullptr ? bnd : nullptr, res != nullptr ? capacity : 0, nullptr, index);
	}
	CatchAndReport(View3D_ObjectNuggetDrawArgsSet, ,);
}

// Replace the detail-normal layers of an object's own nuggets.
VIEW3D_API void __stdcall View3D_ObjectDetailNormalLayersSet(view3d::Object object, view3d::DetailNormalLayer const* layers, int count, float base_slope_variance)
{
	// Convert the public layout before taking the lock; the material validates the values.
	try
	{
		Validate(object);
		if (count < 0 || count > materials::DetailNormalLayers::MaxLayers || (count != 0 && layers == nullptr))
			throw std::invalid_argument("Detail-normal layer count must be in [0, 4]");

		auto values = std::array<materials::DetailNormalLayer, materials::DetailNormalLayers::MaxLayers>{};
		for (int i = 0; i != count; ++i)
		{
			// Copy one public layer into the renderer layout.
			values[i] = materials::DetailNormalLayer{
				.m_row_u = To<v4>(layers[i].m_row_u),
				.m_row_v = To<v4>(layers[i].m_row_v),
				.m_height_scale = layers[i].m_height_scale,
				.m_weight_noise = layers[i].m_weight_noise,
				.m_noise_frequency = layers[i].m_noise_frequency,
				.m_warp = layers[i].m_warp,
			};
		}

		DllLockGuard;
		Dll().ObjectDetailNormalLayers(object, std::span(values.data(), static_cast<size_t>(count)), base_slope_variance);
	}
	CatchAndReport(View3D_ObjectDetailNormalLayersSet, ,);
}

// Create a detail strength map. Release using View3D_DetailStrengthMapRelease.
VIEW3D_API view3d::DetailStrengthMap __stdcall View3D_DetailStrengthMapCreate(int width, int height)
{
	// The handle owns one reference, which View3D_DetailStrengthMapRelease drops.
	try
	{
		DllLockGuard;
		auto map = materials::DetailStrengthMapPtr(new materials::DetailStrengthMap(Dll().m_rdr, width, height), true);
		return map.release();
	}
	CatchAndReport(View3D_DetailStrengthMapCreate, , nullptr);
}

// Release a detail strength map handle. Objects using the map keep their own references.
VIEW3D_API void __stdcall View3D_DetailStrengthMapRelease(view3d::DetailStrengthMap map)
{
	// Release is idempotent
	try
	{
		if (!map) return;
		DllLockGuard;
		map->Release();
	}
	CatchAndReport(View3D_DetailStrengthMapRelease, , );
}

// Set the world-space projection of a detail strength map.
VIEW3D_API void __stdcall View3D_DetailStrengthMapProjectionSet(view3d::DetailStrengthMap map, view3d::Vec4 row_u, view3d::Vec4 row_v)
{
	// The map validates the rows.
	try
	{
		if (map == nullptr)
			throw std::invalid_argument("Detail strength map is null");

		DllLockGuard;
		map->Projection(To<v4>(row_u), To<v4>(row_v));
	}
	CatchAndReport(View3D_DetailStrengthMapProjectionSet, , );
}

// Copy texels to a detail strength map.
VIEW3D_API void __stdcall View3D_DetailStrengthMapUpload(view3d::DetailStrengthMap map, view3d::Vec4 const* texels, int count)
{
	// The public Vec4 layout matches v4, so the texels are passed through without a copy; the map validates the count and values.
	try
	{
		static_assert(sizeof(view3d::Vec4) == sizeof(v4));
		if (map == nullptr)
			throw std::invalid_argument("Detail strength map is null");
		if (count < 0 || (count != 0 && texels == nullptr))
			throw std::invalid_argument("Detail strength map texels are invalid");

		DllLockGuard;
		map->Upload(std::span(reinterpret_cast<v4 const*>(texels), static_cast<size_t>(count)));
	}
	CatchAndReport(View3D_DetailStrengthMapUpload, , );
}

// Show the height strength of a detail strength map as colour.
VIEW3D_API void __stdcall View3D_DetailStrengthMapVisualiseSet(view3d::DetailStrengthMap map, BOOL visualise)
{
	// Draws recorded after this use the new mode.
	try
	{
		if (map == nullptr)
			throw std::invalid_argument("Detail strength map is null");

		DllLockGuard;
		map->m_visualise = visualise != FALSE;
	}
	CatchAndReport(View3D_DetailStrengthMapVisualiseSet, , );
}

// Use a detail strength map for an object's own detail normals.
VIEW3D_API void __stdcall View3D_ObjectDetailStrengthMapSet(view3d::Object object, view3d::DetailStrengthMap map)
{
	// The layers hold their own reference to the map.
	try
	{
		Validate(object);
		DllLockGuard;
		Dll().ObjectDetailStrengthMap(object, materials::DetailStrengthMapPtr(map, true));
	}
	CatchAndReport(View3D_ObjectDetailStrengthMapSet, , );
}

// Materials ******************************

// Begin a resource batch on the calling thread
VIEW3D_API void __stdcall View3D_ResourceBatchBegin()
{
	try
	{
		DllLockGuard;
		Dll().m_rdr.BeginResourceBatch();
	}
	CatchAndReport(View3D_ResourceBatchBegin, ,);
}

// End the resource batch opened by 'View3D_ResourceBatchBegin'
VIEW3D_API void __stdcall View3D_ResourceBatchEnd()
{
	try
	{
		DllLockGuard;
		Dll().m_rdr.EndResourceBatch();
	}
	CatchAndReport(View3D_ResourceBatchEnd, ,);
}

// Create a texture from data in memory.
// Set 'data' to 0 to leave the texture uninitialised, if not 0 then data must point to width x height pixel data
// of the size appropriate for the given format. 'e.g. uint32_t px_data[width * height] for D3DFMT_A8R8G8B8'
// Note: careful with stride, 'data' is expected to have the appropriate stride for compute::BytesPerPixel(format) * width
// If 'options.m_mip_data' is set, 'data' holds every mip level, packed from level 0. See view3d-dll.h.
VIEW3D_API view3d::Texture __stdcall View3D_TextureCreate(int width, int height, void const* data, size_t data_size, view3d::TextureOptions const& options)
{
	try
	{
		Image src(width, height, data, options.m_format);
		auto const mip_data = options.m_mip_data != 0 && src.m_data != nullptr;
		if (src.m_data != nullptr && !mip_data && src.m_pitch.y != s_cast<int>(data_size))
			throw std::runtime_error("Incorrect data size provided");

		ResDesc rdesc = ResDesc::Tex2D(src, s_cast<uint16_t>(options.m_mips), s_cast<EUsage>(options.m_usage))
			.multisamp(To<pr::compute::MultiSamp>(options.m_multisamp))
			.def_state(options.m_resource_state);

		// Split caller-supplied mip levels into one image per level. The level count must be explicit in the resource description,
		// because the factory writes one image per level instead of generating them.
		if (mip_data)
		{
			// Zero mips means the full chain down to 1x1
			auto mips = options.m_mips;
			if (mips == 0)
			{
				// One level per halving of the larger side
				for (auto side = std::max(width, height); side != 0; side >>= 1)
					++mips;
			}

			// Each level follows the previous one in 'data'
			rdesc.Data.clear();
			auto offset = size_t{};
			for (auto i = 0; i != mips; ++i)
			{
				// Each level halves the previous one, down to one pixel
				Image level(std::max(1, width >> i), std::max(1, height >> i), static_cast<uint8_t const*>(data) + offset, options.m_format);
				offset += s_cast<size_t>(level.m_pitch.y);
				if (offset > data_size)
					throw std::runtime_error("Incorrect data size provided");

				rdesc.Data.push_back(level);
			}
			if (offset != data_size)
				throw std::runtime_error("Incorrect data size provided");

			rdesc.mips(mips);
			rdesc.MiscFlags |= ResDesc::EMiscFlags::MipData;
		}

		// D3D12 accepts an optimised clear value only for render-target and depth-stencil textures.
		if ((options.m_usage & (D3D12_RESOURCE_FLAG_ALLOW_RENDER_TARGET | D3D12_RESOURCE_FLAG_ALLOW_DEPTH_STENCIL)) != 0)
			rdesc.clear(options.m_clear_value);

		TextureDesc tdesc = TextureDesc(rdr12::AutoId, rdesc)
			.has_alpha(options.m_has_alpha != 0)
			.name(options.m_dbg_name ? options.m_dbg_name : "");

		DllLockGuard;
		ResourceFactory factory(Dll().m_rdr);
		auto tex = factory.CreateTexture2D(tdesc);
		tex->m_t2s = To<m4x4>(options.m_t2s);
		tex->m_t2s =
			IsAffine(tex->m_t2s) ? tex->m_t2s :
			All(tex->m_t2s == m4x4::Zero()) ? m4x4::Identity() :
			throw std::runtime_error("Invalid texture to surface transform");

		// Rely on the caller for correct reference counting
		return tex.release();
	}
	CatchAndReport(View3D_TextureCreate, , nullptr);
}

// Create a 2D texture from an authored DDS in memory without substituting a caller format or generating mip levels.
VIEW3D_API view3d::Texture __stdcall View3D_TextureCreateFromMemory(void const* dds, size_t size, view3d::TextureOptions const& options)
{
	// Report decoder or allocation failures through the normal DLL error callback.
	try
	{
		// Linear leaves both explicit sRGB and linear DDS formats intact.
		if (!dds) throw std::invalid_argument("No DDS image data provided");
		auto [images, desc] = LoadDDS({static_cast<uint8_t const*>(dds), size}, AuthoredMipLevels, false, 0, rdr12::EColourSpace::Linear);
		if (desc.Dimension != D3D12_RESOURCE_DIMENSION_TEXTURE2D || desc.DepthOrArraySize != 1)
			throw std::invalid_argument("Expected a single 2D DDS texture");

		// Apply only the caller-owned resource properties; the DDS owns the complete subresource layout.
		desc.Data = images;
		desc.Flags = options.m_usage;
		desc.def_state(options.m_resource_state);
		if ((options.m_usage & (D3D12_RESOURCE_FLAG_ALLOW_RENDER_TARGET | D3D12_RESOURCE_FLAG_ALLOW_DEPTH_STENCIL)) != 0)
			desc.clear(options.m_clear_value);

		// Keep the allocation's debug identity as well as the sampling transform.
		auto transform = To<m4x4>(options.m_t2s);
		if (All(transform == m4x4::Zero())) transform = m4x4::Identity();
		if (!IsAffine(transform)) throw std::invalid_argument("Invalid texture to surface transform");
		DllLockGuard;
		ResourceFactory factory(Dll().m_rdr);
		auto tex = factory.CreateTexture2D(TextureDesc(rdr12::AutoId, desc).has_alpha(options.m_has_alpha != 0).name(options.m_dbg_name ? options.m_dbg_name : ""));
		tex->m_t2s = transform;
		return tex.release();
	}
	CatchAndReport(View3D_TextureCreateFromMemory, , nullptr);
}

// Return one of the stock textures. The renderer owns stock textures for its lifetime, so the handle is borrowed and must not be released.
VIEW3D_API view3d::Texture __stdcall View3D_TextureCreateStock(view3d::EStockTexture stock_texture)
{
	try
	{
		// Reject ids that have no stock texture before indexing the store's table.
		auto id = rdr12::EStockTexture_::From(stock_texture);
		if (id == rdr12::EStockTexture::Invalid)
			throw std::invalid_argument("Invalid stock texture");

		DllLockGuard;
		return Dll().m_rdr.store().StockTexture(id).get();
	}
	CatchAndReport(View3D_TextureCreateStock, , nullptr);
}

// Load a texture from file, embedded resource, or stock assets. Specify width == 0, height == 0 to use the dimensions of the file
VIEW3D_API view3d::Texture __stdcall View3D_TextureCreateFromUri(char const* resource, int width, int height, view3d::TextureOptions const& options)
{
	try
	{
		ResDesc rdesc = ResDesc::Tex2D(Image{width, height, nullptr, options.m_format})
			.multisamp(To<pr::compute::MultiSamp>(options.m_multisamp))
			.def_state(options.m_resource_state)
			.clear(options.m_clear_value);
		TextureDesc tdesc = TextureDesc(AutoId, rdesc)
			.has_alpha(options.m_has_alpha != 0)
			.name(options.m_dbg_name ? options.m_dbg_name : "");

		DllLockGuard;
		ResourceFactory factory(Dll().m_rdr);
		auto tex = factory.CreateTexture2D(std::filesystem::path(resource ? resource : ""), tdesc);
		tex->m_t2s = To<m4x4>(options.m_t2s);
		tex->m_t2s =
			IsAffine(tex->m_t2s) ? tex->m_t2s :
			All(tex->m_t2s == m4x4::Zero()) ? m4x4::Identity() :
			throw std::runtime_error("Invalid texture to surface transform");

		// Rely on the caller for correct reference counting
		return tex.release();
	}
	CatchAndReport(View3D_TextureCreateFromUri, , nullptr);
}

// Load a cube map from file, embedded resource, or stock assets. Specify width == 0, height == 0 to use the dimensions of the file
VIEW3D_API view3d::CubeMap __stdcall View3D_CubeMapCreateFromUri(char const* resource, view3d::CubeMapOptions const& options)
{
	try
	{
		DllLockGuard;
		ResourceFactory factory(Dll().m_rdr);
		auto tdesc = TextureDesc(rdr12::AutoId, ResDesc::TexCube({}));
		auto tex = factory.CreateTextureCube(std::filesystem::path(resource ? resource : ""), tdesc);

		// Set the cube map to world transform
		if (m4x4 cube2w; Any((cube2w = To<m4x4>(options.m_cube2w)) != m4x4::Zero()))
		{
			if (!IsAffine(cube2w)) throw std::runtime_error("Invalid cube map orientation transform");
			tex->m_cube2w = cube2w;
		}

		// Rely on the caller for correct reference counting
		return tex.release();
	}
	CatchAndReport(View3D_CubeMapCreateFromUri, , nullptr);
}

// Create an uninitialised RGBA8 sRGB cube map with a full mip chain
VIEW3D_API view3d::CubeMap __stdcall View3D_CubeMapCreate(int face_size)
{
	try
	{
		if (face_size <= 0)
			throw std::runtime_error("Cube map face size must be positive");

		DllLockGuard;
		ResourceFactory factory(Dll().m_rdr);
		auto tdesc = TextureDesc(rdr12::AutoId, ResDesc::TexCube(Image{face_size, face_size, nullptr, DXGI_FORMAT_R8G8B8A8_UNORM_SRGB}, 0)).name("CubeMap");
		auto tex = factory.CreateTextureCube(tdesc);
		factory.FlushToGpu(EGpuFlush::Block);

		// Rely on the caller for correct reference counting
		return tex.release();
	}
	CatchAndReport(View3D_CubeMapCreate, , nullptr);
}

// Create a texture sampler
VIEW3D_API view3d::Sampler __stdcall View3D_SamplerCreate(view3d::SamplerOptions const& options)
{
	try
	{
		auto desc = SamDesc(options.m_addrU, options.m_addrV, options.m_addrW, options.m_filter);
		rdr12::SamplerDesc sdesc = rdr12::SamplerDesc(AutoId, desc)
			.name(options.m_dbg_name ? options.m_dbg_name : "");

		DllLockGuard;
		ResourceFactory factory(Dll().m_rdr);
		auto sam = factory.CreateSampler(sdesc);

		// Rely on the caller for correct reference counting
		return sam.release();
	}
	CatchAndReport(View3D_TextureCreate, , nullptr);
}

// Return one of the stock samplers. The renderer owns stock samplers for its lifetime, so the handle is borrowed and must not be released.
VIEW3D_API view3d::Sampler __stdcall View3D_SamplerCreateStock(view3d::EStockSampler stock_sampler)
{
	try
	{
		// Reject ids that have no stock sampler before indexing the store's table.
		auto id = rdr12::EStockSampler_::From(stock_sampler);
		if (id == rdr12::EStockSampler::Invalid)
			throw std::invalid_argument("Invalid stock sampler");

		DllLockGuard;
		return Dll().m_rdr.store().StockSampler(id).get();
	}
	CatchAndReport(View3D_SamplerCreateStock, , nullptr);
}

// Create a shader for a supported hardware stage and binding recipe.
VIEW3D_API view3d::Shader __stdcall View3D_ShaderCreate(view3d::ShaderOptions const& options)
{
	// Report invalid descriptors through the public error callback without publishing a shader handle.
	try
	{
		// Reject descriptor layout mismatches before reading the bytecode and constant-buffer fields.
		DllLockGuard;
		if (options.m_struct_size != sizeof(options))
			throw std::invalid_argument("ShaderOptions structure size does not match this View3D version");

		if (options.m_version != view3d::ShaderOptions::CurrentVersion)
			throw std::invalid_argument("Unsupported ShaderOptions version");

		// Reject unimplemented stages before inspecting fields belonging to the procedural recipe.
		switch (options.m_stage)
		{
			case view3d::EShaderStage::Vertex:
			case view3d::EShaderStage::Pixel:
			{
				// Vertex and Pixel creation implement only the stock-pass procedural binding.
				break;
			}
			case view3d::EShaderStage::Geometry:
			case view3d::EShaderStage::Hull:
			case view3d::EShaderStage::Domain:
			case view3d::EShaderStage::Compute:
			{
				// Named stages remain explicit API choices without implying an implemented binding.
				throw std::runtime_error("Shader stage is not supported");
			}
			default:
			{
				// Unknown values are invalid rather than an unimplemented named stage.
				throw std::invalid_argument("Invalid shader stage");
			}
		}

		// Only these raster passes reserve a constant-buffer slot and retain compatible stock non-vertex stages.
		auto const& binding = options.m_procedural;
		switch (binding.m_rdr_step)
		{
			case view3d::ERenderStep::ForwardRender:
			case view3d::ERenderStep::RayCast:
			case view3d::ERenderStep::ShadowMap:
			{
				// The selected pass supplies the root signature and the remaining shader stages.
				break;
			}
			default:
			{
				// No other render step implements this procedural contract.
				throw std::invalid_argument("Procedural shaders support only Forward, RayCast, and ShadowMap render steps");
			}
		}

		// Bound the bytecode copy and reject input that is not a DXIL container.
		auto validate_bytecode = [](void const* bytecode, size_t size, char const* what)
		{
			// Each stage uses the same size bound and container check.
			if (bytecode == nullptr || size < sizeof(uint32_t) || size > view3d::ShaderOptions::MaxByteCodeSize)
				throw std::invalid_argument(std::format("Procedural {} shader bytecode is missing or outside the supported size range", what));

			if (memcmp(bytecode, "DXBC", 4) != 0)
				throw std::invalid_argument(std::format("Procedural {} shader bytecode is not a DXIL container", what));
		};
		// A vertex shader supplies its bytecode directly. A pixel-only shader has none and keeps the stock vertex shader.
		auto const is_pixel_stage = options.m_stage == view3d::EShaderStage::Pixel;
		if (is_pixel_stage && (options.m_bytecode != nullptr || options.m_bytecode_size != 0))
			throw std::invalid_argument("Procedural pixel shaders supply their bytecode in the forward pixel family, not as vertex bytecode");
		if (!is_pixel_stage)
			validate_bytecode(options.m_bytecode, options.m_bytecode_size, "vertex");

		// The required forward pixel entry points are all or nothing, and only the forward pass has pixel shaders to replace.
		// The last entry point (weighted transparency) is optional, but needs the required ones.
		auto const is_supplied = [](auto const& ps) { return ps.m_bytecode != nullptr || ps.m_size != 0; };
		auto const required_count = view3d::ProceduralBinding::ForwardPixelCount - 1;
		auto pixel_count = std::ranges::count_if(std::span(binding.m_forward_pixel).first(required_count), is_supplied);
		auto has_weighted = is_supplied(binding.m_forward_pixel[required_count]);
		if (pixel_count != 0 && pixel_count != required_count)
			throw std::invalid_argument("Procedural forward pixel shaders must be all supplied or all omitted, except the optional weighted transparency entry point");
		if (has_weighted && pixel_count == 0)
			throw std::invalid_argument("The procedural weighted transparency pixel shader requires the other forward pixel shaders");
		if (pixel_count != 0 && binding.m_rdr_step != view3d::ERenderStep::ForwardRender)
			throw std::invalid_argument("Procedural pixel shaders are only supported for the ForwardRender render step");
		if (is_pixel_stage && pixel_count == 0)
			throw std::invalid_argument("Procedural pixel shaders require a forward pixel family");

		// The family replaces the entry points of the stock forward family for its material model.
		auto const* replaces = static_cast<ForwardPixelFamily const*>(nullptr);
		switch (binding.m_forward_pixel_model)
		{
			case view3d::EForwardPixelModel::Simple:
			{
				replaces = &shader_code::forward_family;
				break;
			}
			case view3d::EForwardPixelModel::Pbr:
			{
				replaces = &shader_code::forward_pbr_family;
				break;
			}
			case view3d::EForwardPixelModel::SimpleDetail:
			{
				replaces = &shader_code::forward_detail_family;
				break;
			}
			default:
			{
				throw std::invalid_argument("Procedural forward pixel model is not supported");
			}
		}

		std::array<std::span<BYTE const>, view3d::ProceduralBinding::ForwardPixelCount> pixel_family = {};
		for (size_t i = 0; pixel_count != 0 && i != pixel_family.size(); ++i)
		{
			// Validate each supplied entry point before any storage is allocated. An omitted weighted entry point stays empty.
			auto const& ps = binding.m_forward_pixel[i];
			if (i == required_count && !has_weighted)
				continue;

			validate_bytecode(ps.m_bytecode, ps.m_size, "pixel");
			pixel_family[i] = std::span<BYTE const>(static_cast<BYTE const*>(ps.m_bytecode), ps.m_size);
		}

		// Every supported pass uses the same fixed-size immutable caller data contract.
		if (binding.m_constants == nullptr || binding.m_constants_size != view3d::ProceduralBinding::ConstantsSize)
			throw std::invalid_argument("Procedural shader constants must contain exactly 1024 bytes");

		// The optional raw buffer is addressed in 4-byte words by ByteAddressBuffer loads.
		if (binding.m_buffer == nullptr && binding.m_buffer_size != 0)
			throw std::invalid_argument("Procedural shader buffer size must be zero when no buffer is supplied");
		if (binding.m_buffer != nullptr && (binding.m_buffer_size == 0 || binding.m_buffer_size % 4 != 0 || binding.m_buffer_size > view3d::ProceduralBinding::MaxBufferSize))
			throw std::invalid_argument("Procedural shader buffer size must be a non-zero multiple of 4 bytes within the supported maximum");

		// Copy the caller buffers into shader-owned storage before returning the owning handle.
		ResourceFactory factory(Dll().m_rdr);
		auto name = options.m_dbg_name != nullptr ? std::string_view(options.m_dbg_name) : std::string_view{};
		D3DPtr<ID3D12Resource> buffer;
		if (binding.m_buffer != nullptr)
		{
			// Upload once into an immutable default-heap resource that every draw reads through a root SRV.
			auto words = s_cast<int64_t>(binding.m_buffer_size / 4);
			auto data = std::span<std::byte const>(static_cast<std::byte const*>(binding.m_buffer), binding.m_buffer_size);
			auto rdesc = ResDesc::Buf(words, 4, data, 4).def_state(D3D12_RESOURCE_STATE_ALL_SHADER_RESOURCE);
			buffer = factory.CreateResource(rdesc, string32(name).append("-buffer"));
		}
		auto shdr = rdr12::Shader::Create<ProceduralShader>(
			factory.rdr(),
			static_cast<rdr12::ERenderStep>(binding.m_rdr_step),
			std::span<BYTE const>(static_cast<BYTE const*>(options.m_bytecode), options.m_bytecode_size),
			pixel_count != 0 ? std::span<std::span<BYTE const> const>(pixel_family) : std::span<std::span<BYTE const> const>(),
			*replaces,
			std::span<std::byte const>(static_cast<std::byte const*>(binding.m_constants), binding.m_constants_size),
			buffer,
			name);
		return shdr.release();
	}
	CatchAndReport(View3D_ShaderCreate, , nullptr);
}

// Create one of the stock shaders
VIEW3D_API view3d::Shader __stdcall View3D_ShaderCreateStock(view3d::EStockShader stock_shader, char const* config)
{
	try
	{
		DllLockGuard;
		ResourceFactory factory(Dll().m_rdr);
		auto shdr = factory.CreateShader(static_cast<rdr12::EStockShader>(stock_shader), config);

		// Rely on the caller for correct reference counting
		return shdr.release();
	}
	CatchAndReport(View3D_ShaderCreate, , nullptr);
}

// Read the properties of an existing texture
VIEW3D_API view3d::ImageInfo __stdcall View3D_TextureGetInfo(view3d::Texture tex)
{
	try
	{
		Validate(tex);

		auto desc = tex->TexDesc();
		return view3d::ImageInfo{
			.m_width = desc.Width,
			.m_height = desc.Height,
			.m_depth = desc.DepthOrArraySize,
			.m_mips = desc.MipLevels,
			.m_format = desc.Format,
			.m_image_file_format = 0,
		};
	}
	CatchAndReport(View3D_TextureGetInfo, , {});
}

// Read the properties of an image file
VIEW3D_API view3d::EResult __stdcall View3D_TextureGetInfoFromFile(char const* tex_filepath, ImageInfo& info)
{
	try
	{
		(void)tex_filepath,info;
		//D3DXIMAGE_INFO tex_info;
		//if (Failed(Dll().m_rdr.m_mat_mgr.TextureInfo(tex_filepath, tex_info)))
		//	return EView3DResult::Failed;

		//info.m_width             = tex_info.Width;
		//info.m_height            = tex_info.Height;
		//info.m_depth             = tex_info.Depth;
		//info.m_mips              = tex_info.MipLevels;
		//info.m_format            = tex_info.Format;
		//info.m_image_file_format = tex_info.ImageFileFormat;
		throw std::runtime_error("not implemented");
		//return EView3DResult::Success;
	}
	CatchAndReport(View3D_TextureGetInfoFromFile, , view3d::EResult::Failed);
}

// Release a reference to a texture
VIEW3D_API void __stdcall View3D_TextureRelease(view3d::Texture tex)
{
	try
	{
		// Release is idempotent
		if (!tex) return;
		tex->Release();
	}
	CatchAndReport(View3D_TextureRelease, ,);
}
VIEW3D_API void __stdcall View3D_CubeMapRelease(view3d::CubeMap tex)
{
	try
	{
		// Release is idempotent
		if (!tex) return;
		tex->Release();
	}
	CatchAndReport(View3D_CubeMapRelease, ,);
}
VIEW3D_API void __stdcall View3D_SamplerRelease(view3d::Sampler sam)
{
	try
	{
		// Release is idempotent
		if (!sam) return;
		sam->Release();
	}
	CatchAndReport(View3D_SamplerRelease, ,);
}
VIEW3D_API void __stdcall View3D_ShaderRelease(pr::view3d::Shader shdr)
{
	try
	{
		// Release is idempotent
		if (!shdr) return;
		shdr->Release();
	}
	CatchAndReport(View3D_ShaderRelease, ,);
}

// Resize this texture to 'size'
VIEW3D_API void __stdcall View3D_TextureResize(view3d::Texture tex, uint64_t width, uint32_t height, uint16_t depth_or_array_len)
{
	try
	{
		Validate(tex);

		DllLockGuard;
		tex->Resize(width, height, depth_or_array_len);
	}
	CatchAndReport(View3D_TextureResize, ,);
}

// Replace a rectangle of mip 0 in a 2D texture and regenerate its lower mips
VIEW3D_API void __stdcall View3D_TextureUpdateRegion(view3d::Texture tex, int x, int y, int width, int height, void const* data, size_t data_size)
{
	// Single writes have the same visibility and error reporting as a batch.
	auto const region = view3d::TextureRegion{x, y, width, height, data, data_size};
	View3D_TextureUpdateRegions(tex, &region, 1);
}

// Replace rectangles in caller order before generating the mip chain from the final image.
VIEW3D_API BOOL __stdcall View3D_TextureUpdateRegions(view3d::Texture tex, view3d::TextureRegion const* regions, size_t count)
{
	try
	{
		// Reject invalid input before recording any copies: the factory submits recorded commands on destruction.
		Validate(tex);
		if (regions == nullptr || count == 0)
			throw std::runtime_error("Texture updates require at least one region");

		DllLockGuard;
		auto tdesc = tex->TexDesc();
		if (tdesc.Dimension != D3D12_RESOURCE_DIMENSION_TEXTURE2D || tdesc.DepthOrArraySize != 1 || tdesc.SampleDesc.Count != 1)
			throw std::runtime_error("Region updates require a single-sample, non-array 2D texture");

		// Validate the packed byte counts independently of the GPU's padded row pitch.
		auto const patches = std::span{regions, count};
		auto const compressed = pr::compute::IsCompressed(tdesc.Format);
		if (compressed && tdesc.MipLevels != 1)
			throw std::runtime_error("Region updates cannot regenerate the mips of a compressed texture");

		for (auto const& [x, y, width, height, data, data_size] : patches)
		{
			// Do not clip: a clipped rectangle would also change the source stride.
			if (x < 0 || y < 0 || width <= 0 || height <= 0 || s_cast<uint64_t>(x) + width > tdesc.Width || s_cast<uint64_t>(y) + height > tdesc.Height)
				throw std::runtime_error("Texture update region must be non-empty and inside the texture");

			// Compressed copies move whole 4x4 blocks; only a texture edge may end part way through a block.
			if (compressed && (x % 4 || y % 4 || ((x + width) % 4 && s_cast<uint64_t>(x) + width != tdesc.Width) || ((y + height) % 4 && s_cast<uint32_t>(y + height) != tdesc.Height)))
				throw std::runtime_error("A compressed texture update must cover whole blocks");

			// The image describes the complete rectangle, including any edge blocks.
			if (data == nullptr || s_cast<size_t>(Image(width, height, data, tdesc.Format).m_pitch.y) != data_size)
				throw std::runtime_error("Texture update data size does not match the region");
		}

		// A single factory submits the copies and the final mip generation together.
		ResourceFactory factory(Dll().m_rdr);
		for (auto const& patch : patches)
		{
			// Keep each source alive in the factory's upload buffer until the GPU has read it.
			pr::compute::GfxUpdateSubresourceScope update(factory.CmdList(), factory.UploadBuffer(), tex->m_res.get(), 0, 0, 1, D3D12_TEXTURE_DATA_PLACEMENT_ALIGNMENT, iv3(patch.m_x, patch.m_y, 0), iv3(patch.m_width, patch.m_height, 1));
			update.Write(Image(patch.m_width, patch.m_height, patch.m_data, tdesc.Format));
			update.Commit(pr::compute::EFinalState::Restore);
		}
		if (tdesc.MipLevels != 1)
			factory.GenerateMips(tex->m_res.get());

		return TRUE;
	}
	CatchAndReport(View3D_TextureUpdateRegions, , FALSE);
}

// Return the ref count of 'tex'
VIEW3D_API ULONG __stdcall View3D_TextureRefCount(view3d::Texture tex)
{
	try
	{
		Validate(tex);
		return tex->m_ref_count;
	}
	CatchAndReport(View3D_TextureRefCount, , 0);
}

// Get/Set the private data associated with 'guid' for 'tex'
VIEW3D_API void __stdcall View3d_TexturePrivateDataGet(view3d::Texture tex, GUID const& guid, UINT& size, void* data)
{
	try
	{
		Validate(tex);

		// 'size' should be the size of the data pointed to by 'data'
		Check(tex->m_res->GetPrivateData(guid, &size, data));
	}
	CatchAndReport(View3d_TexturePrivateDataGet, ,);
}
VIEW3D_API void __stdcall View3d_TexturePrivateDataSet(view3d::Texture tex, GUID const& guid, UINT size, void const* data)
{
	try
	{
		Validate(tex);
		Check(tex->m_res->SetPrivateData(guid, size, data));
	}
	CatchAndReport(View3d_TexturePrivateDataSet, ,);
}
VIEW3D_API void __stdcall View3d_TexturePrivateDataIFSet(view3d::Texture tex, GUID const& guid, IUnknown* pointer)
{
	try
	{
		Validate(tex);
		Check(tex->m_res->SetPrivateDataInterface(guid, pointer));
	}
	CatchAndReport(View3d_TexturePrivateDataIFSet, ,);
}

// Resolve a MSAA texture into a non-MSAA texture
VIEW3D_API void __stdcall View3D_TextureResolveAA(view3d::Texture dst, view3d::Texture src)
{
	try
	{
		Validate(dst);
		Validate(src);
		
		auto src_tdesc = src->TexDesc();
		auto dst_tdesc = dst->TexDesc();
		if (src_tdesc.Format != dst_tdesc.Format)
			throw std::runtime_error("Source and destination textures must has the same format");

		throw std::runtime_error("Not implemented");
#if 0 //todo
		Renderer::Lock lock(Dll().m_rdr);
		lock.ImmediateDC()->ResolveSubresource(dst->m_res.get(), 0U, src->m_res.get(), 0U, src_tdesc.Format);
#endif
	}
	CatchAndReport(View3D_TextureResolveAA, , );
}

// Gizmos *********************************

// Create the 3D manipulation gizmo
VIEW3D_API view3d::Gizmo __stdcall View3D_GizmoCreate(view3d::EGizmoMode mode, view3d::Mat4x4 const& o2w)
{
	try
	{
		DllLockGuard;
		return Dll().GizmoCreate(static_cast<rdr12::ldraw::EGizmoMode>(mode), To<m4x4>(o2w));
	}
	CatchAndReport(View3D_GizmoCreate, , nullptr);
}

// Delete a 3D manipulation gizmo
VIEW3D_API void __stdcall View3D_GizmoDelete(view3d::Gizmo gizmo)
{
	try
	{
		if (!gizmo) return;
		
		DllLockGuard;
		Dll().GizmoDelete(gizmo);
	}
	CatchAndReport(View3D_GizmoDelete, ,);
}

// Attach/Detach callbacks that are called when the gizmo moves
VIEW3D_API void __stdcall View3D_GizmoMovedCBSet(view3d::Gizmo gizmo, view3d::GizmoMovedCB moved_cb, BOOL add)
{
	try
	{
		Validate(gizmo);
		if (!moved_cb) throw std::runtime_error("Callback function is null");

		auto gizmo_moved = [](void* ctx, rdr12::ldraw::LdrGizmo* gizmo, rdr12::ldraw::EGizmoState state)
		{
			auto& cb = *static_cast<view3d::GizmoMovedCB*>(ctx);
			cb(gizmo, static_cast<view3d::EGizmoState>(state));
		};

		DllLockGuard;
		if (add)
			gizmo->Manipulated += { &moved_cb, gizmo_moved };
		else
			gizmo->Manipulated -= { &moved_cb, gizmo_moved };
	}
	CatchAndReport(View3D_GizmoMovedCBSet, ,);
}

// Attach/Detach an object to the gizmo that will be moved as the gizmo moves
VIEW3D_API void __stdcall View3D_GizmoAttach(view3d::Gizmo gizmo, view3d::Object object)
{
	try
	{
		Validate(gizmo);
		Validate(object);

		DllLockGuard;
		gizmo->Attach(object->m_o2p);
	}
	CatchAndReport(View3D_GizmoAttach, ,);
}
VIEW3D_API void __stdcall View3D_GizmoDetach(view3d::Gizmo gizmo, view3d::Object object)
{
	try
	{
		Validate(gizmo);
		Validate(object);

		DllLockGuard;
		gizmo->Detach(object->m_o2p);
	}
	CatchAndReport(View3D_GizmoDetach, ,);
}

// Get/Set the scale factor for the gizmo
VIEW3D_API float __stdcall View3D_GizmoScaleGet(view3d::Gizmo gizmo)
{
	try
	{
		Validate(gizmo);

		DllLockGuard;
		return gizmo->m_scale;
	}
	CatchAndReport(View3D_GizmoScaleGet, , 0.0f);
}
VIEW3D_API void __stdcall View3D_GizmoScaleSet(view3d::Gizmo gizmo, float scale)
{
	try
	{
		Validate(gizmo);

		DllLockGuard;
		gizmo->m_scale = scale;
	}
	CatchAndReport(View3D_GizmoScaleSet, , );
}

// Get/Set the current mode of the gizmo
VIEW3D_API view3d::EGizmoMode __stdcall View3D_GizmoModeGet(view3d::Gizmo gizmo)
{
	try
	{
		Validate(gizmo);
		return static_cast<view3d::EGizmoMode>(gizmo->Mode());
	}
	CatchAndReport(View3D_GizmoModeGet, ,static_cast<view3d::EGizmoMode>(-1));
}
VIEW3D_API void __stdcall View3D_GizmoModeSet(view3d::Gizmo gizmo, view3d::EGizmoMode mode)
{
	try
	{
		Validate(gizmo);
		gizmo->Mode(static_cast<rdr12::ldraw::EGizmoMode>(mode));
	}
	CatchAndReport(View3D_GizmoModeSet, ,);
}

// Get/Set the object to world transform for the gizmo
VIEW3D_API view3d::Mat4x4 __stdcall View3D_GizmoO2WGet(view3d::Gizmo gizmo)
{
	try
	{
		Validate(gizmo);
		return To<view3d::Mat4x4>(gizmo->O2W());
	}
	CatchAndReport(View3D_GizmoO2WGet, , view3d::Mat4x4{});
}
VIEW3D_API void __stdcall View3D_GizmoO2WSet(view3d::Gizmo gizmo, view3d::Mat4x4 const& o2w)
{
	try
	{
		Validate(gizmo);
		gizmo->O2W(To<m4x4>(o2w));
	}
	CatchAndReport(View3D_GizmoO2WSet, ,);
}

// Get the offset transform that represents the difference between the gizmo's transform at the start of manipulation and now.
VIEW3D_API view3d::Mat4x4 __stdcall View3D_GizmoOffsetGet(view3d::Gizmo gizmo)
{
	try
	{
		Validate(gizmo);
		return To<view3d::Mat4x4>(gizmo->Offset());
	}
	CatchAndReport(View3D_GizmoGetOffset, , view3d::Mat4x4{});
}

// Get/Set whether the gizmo is active to mouse interaction
VIEW3D_API BOOL __stdcall View3D_GizmoEnabledGet(view3d::Gizmo gizmo)
{
	try
	{
		Validate(gizmo);
		return gizmo->Enabled();
	}
	CatchAndReport(View3D_GizmoEnabled, ,FALSE);
}
VIEW3D_API void __stdcall View3D_GizmoEnabledSet(view3d::Gizmo gizmo, BOOL enabled)
{
	try
	{
		Validate(gizmo);
		gizmo->Enabled(enabled != 0);
	}
	CatchAndReport(View3D_GizmoEnabledSet, ,);
}

// Returns true while manipulation is in progress
VIEW3D_API BOOL __stdcall View3D_GizmoManipulating(view3d::Gizmo gizmo)
{
	try
	{
		Validate(gizmo);
		return gizmo->Manipulating();
	}
	CatchAndReport(View3D_GizmoManipulating, ,FALSE);
}

// Diagnostics ****************************

// Get/Set whether object bounding boxes are visible
VIEW3D_API BOOL __stdcall View3D_DiagBBoxesVisibleGet(view3d::Window window)
{
	try
	{
		Validate(window);

		DllLockGuard;
		return window->BBoxesVisible();
	}
	CatchAndReport(View3D_DiagBBoxesVisibleGet, window, FALSE);
}
VIEW3D_API void __stdcall View3D_DiagBBoxesVisibleSet(view3d::Window window, BOOL visible)
{
	try
	{
		Validate(window);

		DllLockGuard;
		window->BBoxesVisible(visible != 0);
	}
	CatchAndReport(View3D_DiagBBoxesVisibleSet, window, );
}

// Get/Set the length of the vertex normals
VIEW3D_API float __stdcall View3D_DiagNormalsLengthGet(view3d::Window window)
{
	try
	{
		Validate(window);

		DllLockGuard;
		return window->NormalsLength();
	}
	CatchAndReport(View3D_DiagNormalsLengthGet, window, FALSE);
}
VIEW3D_API void __stdcall View3D_DiagNormalsLengthSet(view3d::Window window, float length)
{
	try
	{
		Validate(window);

		DllLockGuard;
		window->NormalsLength(length);
	}
	CatchAndReport(View3D_DiagNormalsLengthSet, window, );
}

// Get/Set the colour of the vertex normals
VIEW3D_API view3d::Colour __stdcall View3D_DiagNormalsColourGet(view3d::Window window)
{
	try
	{
		Validate(window);

		DllLockGuard;
		return To<view3d::Colour>(window->NormalsColour());
	}
	CatchAndReport(View3D_DiagNormalsColourGet, window, {});
}
VIEW3D_API void __stdcall View3D_DiagNormalsColourSet(view3d::Window window, view3d::Colour colour)
{
	try
	{
		Validate(window);

		DllLockGuard;
		window->NormalsColour(colour);
	}
	CatchAndReport(View3D_DiagNormalsColourSet, window, );
}

// Get/Set the size of the 'Points' fill mode points
VIEW3D_API view3d::Vec2 __stdcall View3D_DiagFillModePointsSizeGet(view3d::Window window)
{
	try
	{
		Validate(window);

		DllLockGuard;
		return To<view3d::Vec2>(window->FillModePointsSize());
	}
	CatchAndReport(View3D_DiagFillModePointsSizeGet, window, {});
}
VIEW3D_API void __stdcall View3D_DiagFillModePointsSizeSet(view3d::Window window, view3d::Vec2 size)
{
	try
	{
		Validate(window);

		DllLockGuard;
		window->FillModePointsSize(To<v2>(size));
	}
	CatchAndReport(View3D_DiagFillModePointsSizeSet, window, );
}

// Miscellaneous **************************

// Create a render target texture on a D3D9 device. Intended for WPF D3DImage
VIEW3D_API view3d::Texture __stdcall View3D_CreateDx9RenderTarget(HWND hwnd, UINT width, UINT height, view3d::TextureOptions const& options, HANDLE* shared_handle)
{
	try
	{
		if (hwnd == nullptr)
			throw std::runtime_error("DirectX 9 requires a window handle");
		
		// Convert the DXGI format to a Dx9 one
		auto fmt = Dx9Context::ConvertFormat(options.m_format);
		if (fmt == D3DFORMAT::D3DFMT_UNKNOWN)
			throw std::runtime_error(FmtS("No compatible DirectX 9 texture format for DXGI format %d", options.m_format));
		
		// Initialise 'handle' from the optional 'shared_handle'
		// If '*shared_handle != nullptr', then CreateTexture will create a Dx9 texture that uses the shared resource.
		// If 'shared_handle == nullptr', then the caller doesn't care about the shared handle, but we still need it so
		// that the created texture will be shared and we can create a Dx11 texture from it.
		HANDLE handle = shared_handle ? *shared_handle : nullptr;

		// Create the shared Dx9 texture
		Dx9Context dx9(hwnd);
		auto tex = dx9.CreateTexture(width, height, 1, D3DUSAGE_RENDERTARGET, fmt, D3DPOOL_DEFAULT, &handle);
		
		// Access the main surface of the render target texture
		D3DPtr<IDirect3DSurface9> surf0;
		tex->GetSurfaceLevel(0, surf0.address_of());

		// Save the shared handle if the caller wants it.
		if (shared_handle != nullptr)
			*shared_handle = handle;

		// Create a texture description. The Dx9 render target is intended to back the WPF swap chain, so cast its RTV
		// (and SRV, if anything ever samples it) to the sRGB sibling of the resource format. This lets the GPU perform
		// the linear -> sRGB encode on writes while the shared resource stays in the non-SRGB UNORM format that Dx9
		// and DXGI flip-model swap chains require.
		ResDesc rdesc = ResDesc::Tex2D(Image{int(width), int(height)}, s_cast<uint16_t>(options.m_mips), s_cast<EUsage>(options.m_usage))
			.multisamp(To<pr::compute::MultiSamp>(options.m_multisamp))
			.clear(options.m_clear_value);
		auto srgb_format = ::pr::compute::ToSRGB(rdesc.Format);
		TextureDesc tdesc = TextureDesc(rdr12::AutoId, rdesc)
			.has_alpha(options.m_has_alpha != 0)
			.name(options.m_dbg_name ? options.m_dbg_name : "")
			.srv_format(srgb_format)
			.rtv_format(srgb_format);

		DllLockGuard;

		ResourceFactory factory(Dll().m_rdr);
		
		// Create a Dx11 texture using the shared resource
		auto t = factory.OpenSharedTexture2D(handle, tdesc);

		// Save the surface 0 pointer in the private data of the texture. (Adds a reference)
		t->m_res->SetPrivateDataInterface(rdr12::Texture2D::Surface0Pointer, surf0.get());

		// Clear the private data before the D3D12 resource is deferred for release, so the D3D9 surface
		// reference does not extend the lifetime of the interop object graph during renderer shutdown.
		auto res = t->m_res.get();
		t->OnDestruction += [=](TextureBase&, EmptyArgs const&)
		{
			(void)res->SetPrivateDataInterface(rdr12::Texture2D::Surface0Pointer, nullptr);
		};

		return t.release();
	}
	CatchAndReport(View3D_CreateDx9RenderTarget, , nullptr);
}

// Create a Texture instance from a shared d3d resource (created on a different d3d device)
VIEW3D_API view3d::Texture __stdcall View3D_CreateTextureFromSharedResource(IUnknown* shared_resource, view3d::TextureOptions const& options)
{
	try
	{
		if (!shared_resource) throw std::runtime_error("resource pointer is null");

		// Create a texture description
		ResDesc rdesc = ResDesc::Tex2D({}, s_cast<uint16_t>(options.m_mips), s_cast<EUsage>(options.m_usage))
			.multisamp(To<pr::compute::MultiSamp>(options.m_multisamp))
			.clear(options.m_clear_value);
		TextureDesc tdesc = TextureDesc(rdr12::AutoId, rdesc)
			.has_alpha(options.m_has_alpha != 0)
			.name(options.m_dbg_name ? options.m_dbg_name : "");

		DllLockGuard;
		
		ResourceFactory factory(Dll().m_rdr);
		auto t = factory.OpenSharedTexture2D(shared_resource, tdesc);
		return t.release();
	}
	CatchAndReport(View3D_TextureFromExisting, , nullptr);
}

// Return the supported MSAA quality for the given multi-sampling count
VIEW3D_API int __stdcall View3D_MSAAQuality(int count, DXGI_FORMAT format)
{
	try
	{
		pr::compute::MultiSamp ms(count);
		ms.ScaleQualityLevel(Dll().m_rdr.d3d(), format);
		return ms.Quality;
	}
	CatchAndReport(View3D_MSAAQuality, , 0);
}

// Get/Set the visibility of one or more stock objects (focus point, origin, selection box, etc)
VIEW3D_API BOOL __stdcall View3D_StockObjectVisibleGet(view3d::Window window, view3d::EStockObject stock_objects)
{
	try
	{
		Validate(window);

		DllLockGuard;
		return window->StockObjectVisible(stock_objects);
	}
	CatchAndReport(View3D_StockObjectVisibleGet, window, false);
}
VIEW3D_API void __stdcall View3D_StockObjectVisibleSet(view3d::Window window, view3d::EStockObject stock_objects, BOOL show)
{
	try
	{
		Validate(window);

		DllLockGuard;
		window->StockObjectVisible(stock_objects, show != 0);
	}
	CatchAndReport(View3D_StockObjectVisibleSet, window,);
}

// Get/Set the size of the focus point
VIEW3D_API float __stdcall View3D_FocusPointSizeGet(view3d::Window window)
{
	try
	{
		Validate(window);

		DllLockGuard;
		return window->FocusPointSize();
	}
	CatchAndReport(View3D_FocusPointSizeGet, window, 0.0f);
}
VIEW3D_API void __stdcall View3D_FocusPointSizeSet(view3d::Window window, float size)
{
	try
	{
		Validate(window);

		DllLockGuard;
		window->FocusPointSize(size);
	}
	CatchAndReport(View3D_FocusPointSizeSet, window,);
}

// Get/Set the size of the origin point
VIEW3D_API float __stdcall View3D_OriginPointSizeGet(view3d::Window window)
{
	try
	{
		Validate(window);

		DllLockGuard;
		return window->OriginPointSize();
	}
	CatchAndReport(View3D_OriginSizeGet, window, {});
}
VIEW3D_API void __stdcall View3D_OriginPointSizeSet(view3d::Window window, float size)
{
	try
	{
		Validate(window);

		DllLockGuard;
		window->OriginPointSize(size);
	}
	CatchAndReport(View3D_OriginSizeSet, window,);
}

// Get/Set the position and size of the selection box
VIEW3D_API void __stdcall View3D_SelectionBoxGet(view3d::Window window, view3d::BBox& bbox, view3d::Mat4x4& o2w)
{
	try
	{
		Validate(window);

		DllLockGuard;
		auto [b, o] = window->SelectionBox();
		bbox = To<view3d::BBox>(b);
		o2w = To<view3d::Mat4x4>(m4x4(o, v4::Origin()));
	}
	CatchAndReport(View3D_SelectionBoxGet, window, );
}
VIEW3D_API void __stdcall View3D_SelectionBoxSet(view3d::Window window, view3d::BBox const& bbox, view3d::Mat4x4 const& o2w)
{
	try
	{
		Validate(window);

		DllLockGuard;
		window->SelectionBox(To<pr::BBox>(bbox), To<m4x4>(o2w).rot);
	}
	CatchAndReport(View3D_SelectionBoxSet, window, );
}

// Set the selection box to encompass all selected objects
VIEW3D_API void __stdcall View3D_SelectionBoxFitToSelected(view3d::Window window)
{
	try
	{
		Validate(window);

		DllLockGuard;
		window->SelectionBoxFitToSelected();
	}
	CatchAndReport(View3D_SelectionBoxFitToSelected, window, );
}

// Create/Delete the demo scene in the given window
VIEW3D_API GUID __stdcall View3D_DemoSceneCreateText(view3d::Window window)
{
	try
	{
		Validate(window);

		// Get the string of all ldr objects
		auto scene = rdr12::ldraw::CreateDemoSceneText();

		DllLockGuard;

		// Add the demo objects to the sources
		Dll().LoadScriptString(std::string_view(scene), EEncoding::utf8, &Context::GuidDemoSceneObjects, PathResolver{}, [=](Guid const& context_id, bool before)
		{
			if (before)
				window->Remove({ (void*)&context_id, rdr12::ldraw::MatchContextId });
			else
				window->Add(Dll().m_sources.Sources(), GuidPredCB{ &context_id, rdr12::ldraw::MatchContextId });
		});
		return Context::GuidDemoSceneObjects;
	}
	CatchAndReport(View3D_DemoSceneCreateText, window, Context::GuidDemoSceneObjects);
}
VIEW3D_API GUID __stdcall View3D_DemoSceneCreateBinary(view3d::Window window)
{
	try
	{
		Validate(window);

		// Get the string of all ldr objects
		auto scene = rdr12::ldraw::CreateDemoSceneBinary();
		#if PR_DBG && 1
		{
			std::ofstream file("E:/Dump/ldraw/demo_scene_binary.bdr", std::ios::binary);
			file.write(char_ptr(scene.data()), scene.size());
		}
		#endif

		DllLockGuard;

		Dll().LoadScriptBinary(scene, &Context::GuidDemoSceneObjects, [=](Guid const& id, bool before)
		{
			if (before)
				window->Remove({ &id, rdr12::ldraw::MatchContextId });
			else
				window->Add(Dll().m_sources.Sources(), { &id, rdr12::ldraw::MatchContextId });
		});
		return Context::GuidDemoSceneObjects;
	}
	CatchAndReport(View3D_DemoSceneCreateBinary, window, Context::GuidDemoSceneObjects);
}
VIEW3D_API void __stdcall View3D_DemoSceneDelete()
{
	try
	{
		DllLockGuard;
		Dll().DeleteAllObjectsById({ &Context::GuidDemoSceneObjects, rdr12::ldraw::MatchContextId });
	}
	CatchAndReport(View3D_DemoSceneDelete,,);
}

// Show a window containing the demo script
VIEW3D_API void __stdcall View3D_DemoScriptShow(view3d::Window window)
{
	try
	{
		Validate(window);

		DllLockGuard;
		
		auto example = rdr12::ldraw::CreateDemoSceneText();
		window->EditorUI().Show();
		window->EditorUI().Text(example.c_str());
	}
	CatchAndReport(View3D_DemoScriptShow, window,);
}

// Return the example Ldr script as a BSTR
VIEW3D_API BSTR __stdcall View3D_ExampleScriptBStr()
{
	try
	{
		DllLockGuard;
		auto example = Widen(rdr12::ldraw::CreateDemoSceneText());
		return ::SysAllocStringLen(example.c_str(), UINT(example.size()));
	}
	CatchAndReport(View3D_ExampleScriptBStr,,BSTR());
}

// Return the auto complete templates as a BSTR
VIEW3D_API BSTR __stdcall View3D_AutoCompleteTemplatesBStr()
{
	try
	{
		auto templates = Widen(rdr12::ldraw::AutoCompleteTemplates());
		return ::SysAllocStringLen(templates.c_str(), UINT(templates.size()));
	}
	CatchAndReport(View3D_AutoCompleteTemplatesBStr,,BSTR());
}

// Return the hierarchy "address" for a position in an ldr script file.
// The format of the returned address is: "keyword.keyword.keyword...". e.g. Group.Box.O2W.Pos
VIEW3D_API BSTR __stdcall View3D_ObjectAddressAt(wchar_t const* ldr_script, int64_t position)
{
	try
	{
		// 'script' should start from a root level position.
		// 'position' should be relative to 'script'
		//
		// The format of the returned address is: "keyword.keyword.keyword..."
		// e.g. example
		//   *Group { *Width {1} *Smooth *Box
		//   {
		//       *other {}
		//       /* *something { */
		//       // *something {
		//       "my { string"
		//       *o2w { *pos { <-- Address should be: Group.Box.o2w.pos

		auto utf8_script = Narrow(std::wstring_view(ldr_script, static_cast<size_t>(position)));
		rdr12::ldraw::TextReader reader(utf8_script);

		std::wstring path;
		try
		{
			for (rdr12::ldraw::EKeyword kw; !reader.IsSourceEnd(); )
			{
				// Find the next keyword in the current scope
				if (reader.NextKeyword(kw))
				{
					// Add to the path while within this section
					path.append(path.empty() ? L"" : L".").append(rdr12::ldraw::EKeyword_::ToStringW(kw));
					reader.PushSection();
				}
				if (reader.IsSectionEnd())
				{
					// If we've reached the end of the scope, pop that last keyword
					// from the path since 'position' is not within this scope.
					for (; !path.empty() && path.back() != '.'; path.pop_back()) {}
					if (!path.empty()) path.pop_back();
					reader.PopSection();
				}
			}
		}
		catch (std::exception const&)
		{
			// If the script contains errors, we can't be sure that 'path' is correct.
			// Return an empty path, rather than hoping that the path is right.
			path.resize(0);
		}
		return ::SysAllocStringLen(path.c_str(), UINT(path.size()));
	}
	CatchAndReport(View3D_ObjectAddressAt, , BSTR());
}

// Parse a transform description using the Ldr script syntax
VIEW3D_API view3d::Mat4x4 __stdcall View3D_ParseLdrTransform(char const* ldr_script, BOOL* is_affine)
{
	try
	{
		mem_istream<char> src(std::string_view(ldr_script ? ldr_script : ""));
		rdr12::ldraw::TextReader reader(src, {});
		
		auto affine = true;
		auto o2w = m4x4::Identity();
		reader.Transform(o2w, affine);
		if (is_affine) *is_affine = affine;
		return To<view3d::Mat4x4>(o2w);
	}
	CatchAndReport(View3D_ParseLdrTransform, , To<view3d::Mat4x4>(m4x4::Identity()));
}

// Handle standard keyboard shortcuts. 'key_code' should be a standard VK_ key code with modifiers included in the hi word. See 'EKeyCodes'
VIEW3D_API BOOL __stdcall View3D_TranslateKey(view3d::Window window, int key_code, view3d::Vec2 ss_point)
{
	try
	{
		Validate(window);

		DllLockGuard;
		return window->TranslateKey(static_cast<EKeyCodes>(key_code), To<v2>(ss_point)) ? TRUE : FALSE;
	}
	CatchAndReport(View3D_TranslateKey, window, FALSE);
}

// Return the reference count of a COM interface
VIEW3D_API ULONG __stdcall View3D_RefCount(IUnknown* pointer)
{
	try
	{
		if (pointer == nullptr) throw std::runtime_error("pointer is null");
		return pr::compute::RefCount(pointer);
	}
	CatchAndReport(View3D_RefCount, , 0);
}

// Tools **********************************

// Show/Hide the object manager tool
VIEW3D_API BOOL __stdcall View3D_ObjectManagerVisibleGet(view3d::Window window)
{
	try
	{
		Validate(window);

		DllLockGuard;
		return window->ObjectManagerVisible();
	}
	CatchAndReport(View3D_ObjectManagerVisibleGet, window, false);
}
VIEW3D_API void __stdcall View3D_ObjectManagerVisibleSet(view3d::Window window, BOOL show)
{
	try
	{
		Validate(window);

		DllLockGuard;
		window->ObjectManagerVisible(show != 0);
	}
	CatchAndReport(View3D_ObjectManagerVisibleSet, window,);
}

// Show/Hide the script editor tool
VIEW3D_API BOOL __stdcall View3D_ScriptEditorVisibleGet(view3d::Window window)
{
	try
	{
		Validate(window);

		DllLockGuard;
		return window->ScriptEditorVisible();
	}
	CatchAndReport(View3D_ScriptEditorVisibleGet, window, false);
}
VIEW3D_API void __stdcall View3D_ScriptEditorVisibleSet(view3d::Window window, BOOL show)
{
	try
	{
		Validate(window);

		DllLockGuard;
		window->ScriptEditorVisible(show != 0);
	}
	CatchAndReport(View3D_ScriptEditorVisibleSet, window,);
}

// Show/Hide the measurement tool
VIEW3D_API BOOL __stdcall View3D_MeasureToolVisibleGet(view3d::Window window)
{
	try
	{
		Validate(window);

		DllLockGuard;
		return window->MeasureToolVisible();
	}
	CatchAndReport(View3D_MeasureToolVisibleGet, window, false);
}
VIEW3D_API void __stdcall View3D_MeasureToolVisibleSet(view3d::Window window, BOOL show)
{
	try
	{
		Validate(window);

		DllLockGuard;
		window->MeasureToolVisible(show != 0);
	}
	CatchAndReport(View3D_ShowMeasureTool, window,);
}

// Show/Hide the angle measurement tool
VIEW3D_API BOOL __stdcall View3D_AngleToolVisibleGet(view3d::Window window)
{
	try
	{
		Validate(window);

		DllLockGuard;
		return window->AngleToolVisible();
	}
	CatchAndReport(View3D_AngleToolVisibleGet, window, false);
}
VIEW3D_API void __stdcall View3D_AngleToolVisibleSet(view3d::Window window, BOOL show)
{
	try
	{
		Validate(window);

		DllLockGuard;
		window->AngleToolVisible(show != 0);
	}
	CatchAndReport(View3D_AngleToolVisibleSet, window,);
}

// Show/Hide the lighting controls UI
VIEW3D_API void __stdcall View3D_LightingControlsUI(view3d::Window window, BOOL show)
{
	try
	{
		Validate(window);

		DllLockGuard;
		window->LightingUI().Visible(show);
	}
	CatchAndReport(View3D_LightShowDialog, window,);
}

// Mark managed or other caller-owned CPU work on its originating thread.
VIEW3D_API void __stdcall View3D_PixBeginCpuEvent(unsigned int colour, char const* name)
{
	// Treat the supplied label as data, not a PIX format string.
	compute::pix::BeginEvent(colour, name);
}

// Close the CPU region begun by the same thread.
VIEW3D_API void __stdcall View3D_PixEndCpuEvent()
{
	// Only the calling thread owns this region.
	compute::pix::EndEvent();
}

// Mark work recorded on a caller-owned D3D12 command list.
VIEW3D_API void __stdcall View3D_PixBeginGpuEvent(ID3D12GraphicsCommandList* command_list, unsigned int colour, char const* name)
{
	// The PIX helper accepts a fixed format so arbitrary labels remain literal.
	compute::pix::BeginEvent(command_list, colour, "%s", name);
}

// Close the GPU region before its command list is submitted.
VIEW3D_API void __stdcall View3D_PixEndGpuEvent(ID3D12GraphicsCommandList* command_list)
{
	// Keep the paired GPU markers on the same command list.
	compute::pix::EndEvent(command_list);
}

// UI *******************************************

// Return the private View3DUI host bridge version.
extern "C" VIEW3D_API std::uint32_t __stdcall View3D_UIHostApiVersion()
{
	return view3d::ui::HostApiVersion;
}

// Return the exact native size of a private bridge structure.
extern "C" VIEW3D_API view3d::ui::EHostStatus __stdcall View3D_UIHostStructSize(view3d::ui::EHostStructId struct_id, std::uint32_t* size)
{
	using UIStatus = view3d::ui::EHostStatus;

	if (size == nullptr)
		return UIStatus::InvalidArgument;

	switch (struct_id)
	{
		case view3d::ui::EHostStructId::Provider:
		{
			*size = sizeof(view3d::ui::Provider);
			return UIStatus::Success;
		}
		case view3d::ui::EHostStructId::Pass:
		{
			*size = sizeof(view3d::ui::Pass);
			return UIStatus::Success;
		}
		default:
		{
			return UIStatus::InvalidArgument;
		}
	}
}

// Attach one optional View3DUI provider to a View3D window.
extern "C" VIEW3D_API view3d::ui::EHostStatus __stdcall View3D_UIHostAttach(void* window, view3d::ui::Provider const* provider)
{
	using UIStatus = view3d::ui::EHostStatus;

	if (window == nullptr || provider == nullptr)
		return UIStatus::InvalidArgument;

	try
	{
		DllLockGuard;
		return static_cast<V3dWindow*>(window)->UIProviderAttach(*provider);
	}
	catch (...)
	{
		return UIStatus::ProviderFailed;
	}
}

// Detach the matching optional View3DUI provider from a View3D window.
extern "C" VIEW3D_API view3d::ui::EHostStatus __stdcall View3D_UIHostDetach(void* window, void* provider_context)
{
	using UIStatus = view3d::ui::EHostStatus;

	if (window == nullptr || provider_context == nullptr)
		return UIStatus::InvalidArgument;

	try
	{
		DllLockGuard;
		return static_cast<V3dWindow*>(window)->UIProviderDetach(provider_context);
	}
	catch (...)
	{
		return UIStatus::ProviderFailed;
	}
}

// Return the non-owned D3D12 resource behind a View3D texture handle, for View3DUI image resources.
extern "C" VIEW3D_API ID3D12Resource* __stdcall View3D_UIHostTextureResource(void* texture)
{
	// A null handle has no resource; any other handle must be a live texture owned by the caller.
	if (texture == nullptr)
		return nullptr;

	return static_cast<Texture2D*>(texture)->m_res.get();
}
