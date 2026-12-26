//*********************************************
// View 3d
//  Copyright (c) Rylogic Ltd 2022
//*********************************************
#pragma once
#include "pr/view3d-12/forward.h"
#include "pr/view3d-12/main/window.h"
#include "pr/view3d-12/instance/instance.h"
#include "pr/view3d-12/scene/scene.h"
#include "pr/view3d-12/utility/ray_cast.h"
#include "pr/view3d-12/lighting/light_ui.h"
#include "pr/view3d-12/view3d-ui-bridge.h"
#include "view3d-12/src/dll/dll_forward.h"
#include "view3d-12/src/ldraw/sources/ldraw_sources.h"

namespace pr::rdr12::ldraw
{
	struct ScriptEditorUI;
	struct MeasureUI;
	struct AngleUI;
	class ObjectManagerUI;
}

namespace pr::rdr12
{
	struct V3dWindow
	{
		// Notes:
		//  - Combines a renderer Window with a collection of LdrObjects

		struct Instance
		{
			#define PR_RDR_INST(x)\
			x(m4x4     ,m_i2w   ,EInstComp::I2WTransform)\
			x(ModelPtr ,m_model ,EInstComp::ModelPtr)\
			x(Colour32 ,m_tint  ,EInstComp::TintColour32)
			PR_RDR12_INSTANCE_MEMBERS(Instance, PR_RDR_INST); // An instance type for other models used in LDraw
			#undef PR_RDR_INST
		};
		struct PointInstance
		{
			#define PR_RDR_INST(x)\
			x(m4x4     ,m_c2s   ,EInstComp::C2STransform)\
			x(m4x4     ,m_i2w   ,EInstComp::I2WTransform)\
			x(ModelPtr ,m_model ,EInstComp::ModelPtr)\
			x(Colour32 ,m_tint  ,EInstComp::TintColour32)\
			x(float    ,m_size  ,EInstComp::Float1)
			PR_RDR12_INSTANCE_MEMBERS(PointInstance, PR_RDR_INST) // An instance type for the focus point and origin point models
			#undef PR_RDR_INST
		};
		struct AnimData
		{
			std::jthread m_thread;
			std::atomic_int m_issue;
			std::atomic<seconds_t> m_clock;
			AnimData() :m_thread() ,m_issue() ,m_clock() {}
			explicit operator bool() const { return m_thread.joinable(); }
		};

		using LightingUIPtr = std::unique_ptr<LightingUI>;
		using LdrObjectManagerUIPtr = std::unique_ptr<ldraw::ObjectManagerUI>;
		using ScriptEditorUIPtr = std::unique_ptr<ldraw::ScriptEditorUI>;
		using LdrMeasureUIPtr = std::unique_ptr<ldraw::MeasureUI>;
		using LdrAngleUIPtr = std::unique_ptr<ldraw::AngleUI>;
		using HitTestRays = vector<rdr12::HitTestRay, 1>;
		using HitTestResults = vector<view3d::HitTestResult, 1>;

		// Renderer window/scene
		Renderer* m_rdr; // The main renderer
		HWND m_hwnd;     // The associated Win32 window handle
		Window m_wnd;    // The renderer window
		Scene m_scene;   // Use one scene for the window

		// Objects
		ObjectSet m_objects; // References to objects to draw (note: objects are owned by the context, not the window)
		compute::KeepAlive m_retired_objects; // Detached hierarchies still referenced by this window's GPU work
		ldraw::ObjectCont m_recording_retirements; // References detached by a render callback before the final view was submitted
		bool m_recording_view = false;        // A submission for the current view may still be outstanding
		GizmoSet m_gizmos;   // References to gizmos to draw (note: objects are owned by the context, not the window)
		GuidSet m_guids;     // The context ids added to this window

		// Stock objects
		PointInstance m_focus_point;     // Focus point graphics
		PointInstance m_origin_point;    // Origin point graphics
		Instance      m_bbox_model;      // Bounding box graphics
		Instance      m_selection_box;   // Selection box graphics
		Instance      m_stereo_cursor;   // Cursor graphics drawn in every view (see StereoCursor)
		EStockObject  m_visible_objects; // Visible stock objects

		// Stereo
		view3d::StereoProps m_stereo;   // Stereo rendering settings
		bool m_stereo_cursor_visible;   // True if the stereo cursor is drawn
		v2   m_stereo_cursor_ss;        // The stereo cursor position in output screen space
		int  m_nav_view;                // The view that the current mouse navigation started in, so drags across a view boundary stay in one view

		// Misc
		mutable std::string  m_settings;       // Window settings
		AnimData             m_anim_data;      // Animation time in seconds
		HitTestRays          m_ht_rays;        // The set of async hit test rays
		HitTestResults       m_ht_results;     // The results of async hit tests
		mutable pr::BBox     m_bbox_scene;     // Bounding box for all objects in the scene (Lazy updated)
		std::thread::id      m_main_thread_id; // The thread that created this window
		std::vector<view3d::ui::Provider> m_ui_providers; // Attached UI providers in attach order. Later providers draw on top of earlier ones.
		AutoSub              m_eh_hittests;    // Event handler for async hit test results
		bool                 m_invalidated;    // True after Invalidate has been called but before Render has been called
		bool                 m_ht_invalidated; // True if async hit tests need to be performed
		
		// UI Tools
		LightingUIPtr m_ui_lighting;               // A UI for controlling the lighting of the scene
		LdrObjectManagerUIPtr m_ui_object_manager; // A UI for managing objects within the window
		ScriptEditorUIPtr m_ui_script_editor;      // A UI for editing ldr scripts
		LdrMeasureUIPtr m_ui_measure_tool;         // A UI for measuring distances between points within the 3d environment
		LdrAngleUIPtr m_ui_angle_tool;             // A UI for measuring angles between points within the 3d environment

		// Flight camera controller (lazy-created on first FlightCameraEnable(true)).
		// Forward-declared below; full type lives in v3d_flight_camera.h.
		std::unique_ptr<struct FlightCameraController> m_flight_cam;

		// Off-screen resources reused by 'EnvMapCapture' (lazy-created on first capture)
		std::unique_ptr<struct EnvMapCaptureResources> m_envmap_capture;

		// Time-sliced environment map probe (see 'EnvMapProbe'). Null until sized. The resources are kept while an explicit environment map is shown.
		std::unique_ptr<struct EnvMapProbeResources> m_envmap_probe;
		bool m_envmap_probe_enabled = false;

		// Shadow settings for rendering environment map faces (see 'EnvMapCaptureShadows')
		ShadowSettings m_envmap_capture_shadows;

		// True if environment map faces render only the sky (see 'EnvMapCaptureSkyOnly')
		bool m_envmap_capture_sky_only = false;

		V3dWindow(Renderer& rdr, HWND hwnd, view3d::WindowOptions const& opts);
		V3dWindow(V3dWindow&&) = default;
		V3dWindow(V3dWindow const&) = delete;
		V3dWindow& operator=(V3dWindow&&) = default;
		V3dWindow& operator=(V3dWindow const&) = delete;
		~V3dWindow();

		// Renderer access
		Renderer& rdr() const;

		// Error event. Can be called in a worker thread context
		MultiCast<view3d::ReportErrorCB, true> ReportError;

		// Settings changed event
		MultiCast<view3d::SettingsChangedCB, true> OnSettingsChanged;

		// Window invalidated
		MultiCast<view3d::InvalidatedCB, true> OnInvalidated;

		// Rendering event
		MultiCast<view3d::RenderingCB, true> OnRendering;

		// Scene changed event
		MultiCast<view3d::SceneChangedCB, true> OnSceneChanged;

		// Animation event
		MultiCast<view3d::AnimationCB, true> OnAnimationEvent;

		// Async hit test results
		MultiCast<view3d::HitTestAsyncCB, true> OnHitTestAsyncResults;

		// Get/Set the settings
		std::string_view Settings() const;
		void Settings(std::string_view settings);

		// Get/Set the per-window ray tracing state
		view3d::RayTracingInfo RayTracingInfo() const;
		bool RayTracingEnabled() const;
		void RayTracingEnabled(bool enable);
		RayTracingProps RayTracingProperties() const;
		void RayTracingProperties(RayTracingProps props);

		// Underwater post effect settings, owned by this window's scene.
		UnderwaterProps PostEffectUnderwater() const;
		void PostEffectUnderwater(UnderwaterProps const& props);

		// Ambient occlusion settings, owned by this window's scene.
		AmbientOcclusionProps AmbientOcclusion() const;
		void AmbientOcclusion(AmbientOcclusionProps const& props);

		// The DPI of the monitor that this window is displayed on
		v2 Dpi() const;

		// An event that is signalled when the next render will not block on its back buffer. See Window::FrameReadyEvent
		HANDLE FrameReadyEvent() const;

		// The host time the latest render spent blocked waiting for its back buffer. See Window::FrameWaitSeconds
		double FrameWaitSeconds() const;

		// Get/Set the back buffer size
		iv2 BackBufferSize() const;
		void BackBufferSize(iv2 sz, bool force_recreate);

		// Get/Set whether the swap chain owns an output in DXGI exclusive fullscreen mode
		bool FullScreen() const;
		void FullScreen(bool fullscreen);

		// Get/Set the window viewport. This is the viewport of the whole output, which spans every view. Each view uses an equal part of it.
		view3d::Viewport Viewport() const;
		void Viewport(view3d::Viewport const& vp);

		// The ratio of the output width to the width of one view. This is 1 for mono output, and about 2 for side-by-side output.
		float OutputToViewScale() const;

		// Get/Set the stereo rendering settings. Navigation always acts on the logical camera ('m_scene.m_cam'); each eye derives its camera from it.
		view3d::StereoProps Stereo() const;
		void Stereo(view3d::StereoProps const& props);

		// The eye separation and convergence distance in use, in scene units, with the zero 'automatic' values resolved
		v2 StereoSeparationAndConvergence() const;

		// The camera that renders view 'view'. This is the logical camera for mono output, or the eye camera for side-by-side output.
		SceneCamera ViewCamera(int view) const;

		// Find the view that contains 'ss_point' (in output screen space) and convert the point into that view's normalised screen space
		struct ViewPoint
		{
			int m_view; // The index of the view that contains the point
			v2 m_nss;   // The point in the view's normalised screen space
		};
		ViewPoint SSPointToViewPoint(v2 ss_point) const;
		ViewPoint SSPointToViewPoint(v2 ss_point, int view) const;

		// Show/Hide a cursor drawn in every view, for outputs where the system cursor is only seen by one eye. 'ss_point' is in output screen space.
		void StereoCursor(bool visible, v2 ss_point);

		// Enumerate the object collection GUIDs associated with this window
		void EnumGuids(view3d::EnumGuidsCB enum_guids_cb);

		// Enumerate the objects associated with this window
		void EnumObjects(view3d::EnumObjectsCB enum_objects_cb);
		void EnumObjects(view3d::EnumObjectsCB enum_objects_cb, view3d::GuidPredCB pred);

		// Return true if 'object' is part of this scene
		bool Has(ldraw::LdrObject const* object, bool search_children) const;
		bool Has(ldraw::LdrGizmo const* gizmo) const;

		// Return the number of objects or object groups in this scene
		int ObjectCount() const;
		int GizmoCount() const;
		int GuidCount() const;

		// Return the bounding box of objects in this scene
		BBox SceneBounds(view3d::ESceneBounds bounds, int except_count, GUID const* except) const;

		// Add/Remove an object to/from this window
		void Add(ldraw::LdrObject* object);
		void Remove(ldraw::LdrObject* object);

		// Exchange an attached root for a detached root without growing the scene.
		void Replace(ldraw::LdrObject* current, ldraw::LdrObject* replacement);

		// Add/Remove a gizmo to/from this window
		void Add(ldraw::LdrGizmo* gizmo);
		void Remove(ldraw::LdrGizmo* gizmo);

		// Add/Remove all objects to this window with the given context ids (or not with)
		void Add(ldraw::SourceCont const& sources, view3d::GuidPredCB pred);
		void Remove(view3d::GuidPredCB pred, bool keep_context_ids = false);

		// Remove all objects from this scene
		void RemoveAllObjects();

		// Render this window into whatever render target is currently set. A frame that is not 'display'ed is executed on the GPU but not shown,
		// which pays the first-use costs of its content (pipeline states, driver work) ahead of the frames that show it.
		void Render(bool display = true);

		// Start creating the pipeline states that drawing the window's objects would use, including hidden objects that may be shown later.
		// The states are created on worker threads, so this returns quickly. Returns the number of states requested, excluding those already cached.
		// Poll the renderer's pipeline cache statistics to find when the requests are complete. Call on the main thread.
		int PrewarmPipelines();
		// Attach or detach a UI provider. Providers record each pass in attach order.
		view3d::ui::EHostStatus UIProviderAttach(view3d::ui::Provider const& provider);
		view3d::ui::EHostStatus UIProviderDetach(void* provider_context);

		// Wait for any previous frames to complete rendering within the GPU
		void GSyncWait() const;

		// Replace the swap chain buffers
		void CustomSwapChain(std::span<BackBuffer> back_buffers);
		void CustomSwapChain(std::span<Texture2D*> back_buffers);

		// Get/Set the render target for this window
		rdr12::BackBuffer const& RenderTarget() const;
		rdr12::BackBuffer& RenderTarget();

		// Borrow the last submitted final colour target; see rdr12::Window::FrameOutput for lifetime and synchronization.
		rdr12::BackBuffer& FrameOutput();

		// Call InvalidateRect on the HWND associated with this window
		void InvalidateRect(RECT const* rect, bool erase = false);
		void Invalidate(bool erase = false);

		// Clear the invalidated state for the window
		void Validate();

	private:

		// Record one provider stage for every attached provider into a View3D-owned command list.
		void RecordUIProvider(view3d::ui::EPass pass_id, Frame& frame);

		// The scene camera expressed in the bridge's right-handed convention, so a provider can
		// reconstruct the exact projection without calling back into any View3D API.
		view3d::ui::Camera UIProviderCamera() const;

	public:
		
		// Reset the scene camera, using it's current forward and up directions, to view all objects in the scene
		void ResetView();

		// Reset the scene camera to view all objects in the scene
		void ResetView(v4 forward, v4 up, float dist = 0.0f, bool preserve_aspect = true, bool commit = true);

		// Reset the camera to view a bbox
		void ResetView(BBox const& bbox, v4 forward, v4 up, float dist = 0.0f, bool preserve_aspect = true, bool commit = true);

		// General mouse navigation
		// 'ss_pos' is the mouse pointer position in 'window's screen space
		// 'nav_op' is the navigation type
		// 'nav_start_or_end' should be TRUE on mouse down/up events, FALSE for mouse move events
		// void OnMouseDown(UINT nFlags, CPoint point) { View3D_MouseNavigate(win, point, nav_op, TRUE); }
		// void OnMouseMove(UINT nFlags, CPoint point) { View3D_MouseNavigate(win, point, nav_op, FALSE); } if 'nav_op' is None, this will have no effect
		// void OnMouseUp  (UINT nFlags, CPoint point) { View3D_MouseNavigate(win, point, 0, TRUE); }
		// BOOL OnMouseWheel(UINT nFlags, short zDelta, CPoint) { if (nFlags == 0) View3D_MouseNavigateZ(win, 0, 0, zDelta / 120.0f); return TRUE; }
		bool MouseNavigate(v2 ss_point, camera::ENavOp nav_op, bool nav_start_or_end);
		bool MouseNavigateZ(v2 ss_point, float delta, bool along_ray);

		// Enable / disable the native flight-camera controller for this window.
		// While enabled, the controller registers Raw Input on a hidden message-only
		// window and drives the scene camera via a poll callback. Cursor visibility
		// and clipping are the host's responsibility (not done in native code).
		void FlightCameraEnable(bool on);
		bool FlightCameraIsEnabled() const;

		// Get/Set the window background colour
		Colour BackgroundColour() const;
		void BackgroundColour(Colour colour);
			
		// Get/Set the window fill mode
		EFillMode FillMode() const;
		void FillMode(EFillMode fill_mode);

		// Get/Set the window cull mode
		ECullMode CullMode() const;
		void CullMode(ECullMode cull_mode);

		// Enable/Disable orthographic projection
		bool Orthographic() const;
		void Orthographic(bool on);

		// Get/Set the distance to the camera focus point
		float FocusDistance() const;
		void FocusDistance(float dist);

		// Get/Set the camera focus point position
		v4 FocusPoint() const;
		void FocusPoint(v4 position);

		// Get/Set the camera focus point bounds
		BBox FocusBounds() const;
		void FocusBounds(BBox bounds);

		// Get/Set the aspect ratio for the camera field of view
		float Aspect() const;
		void Aspect(float aspect);

		// Get/Set the camera field of view. null means don't change
		v2 Fov() const;
		void Fov(v2 fov);

		// Adjust the FocusDist, FovX, and FovY so that the average FOV equals 'fov'
		void BalanceFov(float fov);

		// Get/Set (using fov and focus distance) the size of the perpendicular area visible to the camera at 'dist' (in world space). Use 'focus_dist != 0' to set a specific focus distance
		v2 ViewRectAtDistance(float dist) const;
		void ViewRectAtDistance(v2 rect, float focus_dist = 0);

		// Get/Set the near and far clip planes for the camera
		v2 ClipPlanes(view3d::EClipPlanes flags) const;
		void ClipPlanes(float near_, float far_, view3d::EClipPlanes flags);

		// Get/Set the scene camera lock mask
		camera::ELockMask LockMask() const;
		void LockMask(camera::ELockMask mask);

		// Get/Set the camera align axis
		v4 AlignAxis() const;
		void AlignAxis(v4 axis);

		// Reset to the default zoom
		void ResetZoom();

		// Get/Set the FOV zoom
		float Zoom() const;
		void Zoom(float zoom);

		// The number of scene lights. Light 0 is conventionally the main light.
		int LightCount() const;

		// Get/Set the scene light at 'index'. 'index' must be in [0, LightCount()).
		Light SceneLight(int index) const;
		void SceneLight(int index, Light const& light);

		// Add a scene light and return its index. Remove the scene light at 'index'.
		int AddLight(Light const& light);
		void RemoveLight(int index);

		// Get/Set the scene-wide ambient light colour
		Colour32 Ambient() const;
		void Ambient(Colour32 ambient);

		// Get/Set the scene-wide shadow settings
		ShadowSettings const& Shadows() const;
		void Shadows(ShadowSettings const& settings);

		// Get/Set the shadow settings used when rendering environment map faces ('EnvMapCapture' and the probe). They are separate from the window's
		// shadow settings because a capture renders six wide views, where shadow detail matters less than in the main view. Shadow cascades are fitted
		// to each face's view, so every face renders its own shadow maps.
		ShadowSettings const& EnvMapCaptureShadows() const;
		void EnvMapCaptureShadows(ShadowSettings const& settings);

		// Get/Set whether environment map faces ('EnvMapCapture' and the probe) render only objects in the 'Skybox' sort group. A sky-only map has no
		// scene geometry, so it never shows stale or low-resolution copies of nearby objects, and its faces are cheap to render.
		bool EnvMapCaptureSkyOnly() const;
		void EnvMapCaptureSkyOnly(bool sky_only);

		// Get/Set the global environment map for this window. Setting an environment map disables the environment map probe but keeps its resources.
		TextureCube const* EnvMap() const;
		void EnvMap(TextureCube* env_map);

		// Render this window's objects, lights, and shadows into 'env_map', centred at 'position'. 'env_map' must be a square RGBA8 sRGB cube
		// with a full mip chain (see View3D_CubeMapCreate). The capture overwrites the cube's contents and orientation transform. Off-screen
		// capture resources are kept between calls while the face size and background colour are unchanged.
		void EnvMapCapture(TextureCube& env_map, v4 const& position);

		// Size the time-sliced environment map probe with 'face_size' pixel faces, or release it with 0, and set whether it is 'enabled'.
		// Sizing creates the probe's cubes and capture resources, so a probe sized while disabled can be enabled later without that cost.
		// While enabled, the probe owns the window's global environment map. Each 'EnvMapProbeUpdate' renders one cube face, and every six
		// updates complete a new cube that then fades in over the previous one during the next six updates. Enabling restarts the capture,
		// and no environment map is bound until the first cube is complete. Disabling clears the probe's map; a disabled probe leaves the map unchanged.
		void EnvMapProbe(int face_size, bool enabled);

		// Render the next face of the probe's environment map. 'position' is used for all six faces of a cube; it is sampled when the
		// first face of each cube is rendered. Call once per frame, before rendering, while the probe is enabled.
		void EnvMapProbeUpdate(v4 const& position);

		// Get/Set the world-space bounds of the captured geometry that reflections correct for parallax. Looking up a cube map by direction alone
		// treats the environment as infinitely distant, which shifts nearby objects in reflections. Within these bounds, reflections march along
		// the reflected ray to find the captured surface it meets; anything beyond them, such as the sky, stays infinitely distant. Tighter bounds
		// give shorter, cheaper, and more accurate marches. An invalid box (the default) uses direction-only lookups. Bounds must be finite.
		// Changing the bounds affects cubes captured afterwards, because a cube stores its distances relative to the bounds' size.
		BBox EnvMapParallaxBounds() const;
		void EnvMapParallaxBounds(BBox const& bounds);

		// Get/Set how wet the scene's PBR surfaces are, in [0,1]. Water darkens porous (non-metallic) surfaces, smooths them, and makes them reflect the
		// environment map, even when the instance itself has no reflectivity. Surfaces facing 'WetnessUp' are fully wet, vertical surfaces less so,
		// and surfaces facing away from it stay dry. Zero (the default) leaves surfaces unchanged.
		float Wetness() const;
		void Wetness(float wetness);

		// Get/Set the world-space unit direction that surfaces face to be fully wet. The default is +Z.
		v4 WetnessUp() const;
		void WetnessUp(v4 const& up);

		// Get/Set the height limit of the wetness: x = the height along 'WetnessUp' at and below which surfaces are fully wet, y = the distance above it
		// over which wetness fades to dry. The default has no limit.
		v2 WetnessCeiling() const;
		void WetnessCeiling(v2 ceiling);

		// Get/Set the world-space plane whose surfaces reflect the rendered scene, as (unit normal, distance along the normal). Shaders that opt in
		// reflect the opaque scene visible on screen and fall back to the environment map where it has no data. Zero (the default) disables it.
		v4 ReflectionPlane() const;
		void ReflectionPlane(v4 const& plane);

		// Get/Set the bounding radius below which populations are left out of the reflection's mirror view. The mirror view is drawn at low
		// resolution, where small objects add cost but little detail. Zero (the default) draws them all.
		float ReflectionMinPopulationRadius() const;
		void ReflectionMinPopulationRadius(float radius);

		// Mirror width and height as fractions of the viewport, each in (0,1]. The default (1,1) draws one mirror pixel per viewport pixel.
		v2 ReflectionResolutionScale() const;
		void ReflectionResolutionScale(v2 scale);

		// Get/Set the finest population LOD drawn into the reflection's mirror view. Each prototype uses this LOD or a coarser one, clamped to its
		// last LOD. 0 (the default) lets the projected size choose any LOD.
		int ReflectionMinPopulationLod() const;
		void ReflectionMinPopulationLod(int lod);

		// The scale of the distances stored in newly captured environment map cubes, derived from the parallax bounds. 0 means no distances.
		float EnvMapDistanceScale() const;

		// Enable/Disable the depth buffer
		bool DepthBufferEnabled() const;
		void DepthBufferEnabled(bool enabled);

		// Set the position and size of the selection box. If 'bbox' is 'BBoxReset' the selection box is not shown
		void SetSelectionBox(BBox const& bbox, m3x3 const& ori = m3x3::Identity());

		// Position the selection box to include the selected objects
		void SelectionBoxFitToSelected();
	
		// Get/Set the window background colour
		int MultiSampling() const;
		void MultiSampling(int multisampling);

		// Get/Set the output dither noise amplitude, in 8-bit sRGB steps. Zero disables dithering.
		float DitherAmount() const;
		void DitherAmount(float amount);

		// Control animation
		void AnimControl(view3d::EAnimCommand command, seconds_t time = seconds_t::zero());
	
		// True if animation is currently active
		bool Animating() const;
	
		// Get/Set the value of the animation clock
		seconds_t AnimTime() const;
		void AnimTime(seconds_t clock);

		// Return the longest time needed to play the animated content (flipbooks, root animations, skinned poses) in this window once. Zero if nothing is animated.
		seconds_t AnimationDuration() const;

		// Called when the animation time has changed
		void AnimationStep(view3d::EAnimCommand command, seconds_t anim_time);

		// Cast rays into the scene, returning hit info for the nearest intercept for each ray
		void HitTest(std::span<view3d::HitTestRay const> rays, std::span<view3d::HitTestResult> hits, RayCastInstancesCB instances);
		void HitTest(std::span<view3d::HitTestRay const> rays, std::span<view3d::HitTestResult> hits, ldraw::LdrObject const* const* objects, int object_count);
		void HitTest(std::span<view3d::HitTestRay const> rays, std::span<view3d::HitTestResult> hits, view3d::GuidPredCB pred, int);

		// Trigger execution of the async hit test. Submits GPU work and returns immediately.
		// Uses rays added with the 'HitTestRayUpdate' function. Results are returned through the 'OnAsyncHitTestResults' event when the GPU work is complete.
		void HitTestAsync();

		// Add/Update/Remove an async hit test ray.
		// Returns 'HitTestRayId::None' if no more rays can be added.
		// Returns 'id' if the ray was updated/removed successfully, otherwise returns HitTestRayId::None.
		// Use 'ray == nullptr' to remove a ray.
		view3d::HitTestRayId HitTestRayUpdate(view3d::HitTestRayId id, view3d::HitTestRay const* ray);

		// Move the focus point to the hit target
		void CentreOnHitTarget(view3d::HitTestRay const& ray);

		// Get/Set the visibility of one or more stock objects (focus point, origin, selection box, etc)
		bool StockObjectVisible(view3d::EStockObject stock_objects) const;
		void StockObjectVisible(view3d::EStockObject stock_objects, bool vis);

		// Get/Set the size of the focus point
		float FocusPointSize() const;
		void FocusPointSize(float size);

		// Get/Set the size of the origin point
		float OriginPointSize() const;
		void OriginPointSize(float size);

		// Get/Set the position and size of the selection box. If 'bbox' is 'BBox::Reset()' the selection box is not shown
		std::tuple<BBox, m3x3> SelectionBox() const;
		void SelectionBox(BBox const& bbox, m3x3 const& ori);

		// Show/Hide the bounding boxes
		bool BBoxesVisible() const;
		void BBoxesVisible(bool vis);

		// Get/Set the length of the displayed vertex normals
		float NormalsLength() const;
		void NormalsLength(float length);
		
		// Get/Set the colour of the displayed vertex normals
		Colour32 NormalsColour() const;
		void NormalsColour(Colour32 colour);

		// Get/Set the colour of the displayed vertex normals
		v2 FillModePointsSize() const;
		void FillModePointsSize(v2 size);

		// Access the built-in script editor
		ldraw::ScriptEditorUI& EditorUI();

		// Access the built-in lighting controls UI
		LightingUI& LightingUI();

		// Show/Hide the object manager tool
		bool ObjectManagerVisible() const;
		void ObjectManagerVisible(bool show);

		// Show/Hide the script editor tool
		bool ScriptEditorVisible() const;
		void ScriptEditorVisible(bool show);

		// Show/Hide the measurement tool
		bool MeasureToolVisible() const;
		void MeasureToolVisible(bool show);

		// Show/Hide the angle measurement tool
		bool AngleToolVisible() const;
		void AngleToolVisible(bool show);

		// Implements standard key bindings. 'ss_point' is the screen space mouse position (pixels). Returns true if handled.
		bool TranslateKey(EKeyCodes key, v2 ss_point);

	private:

		// Called when objects are added/removed from this window
		void ObjectContainerChanged(view3d::ESceneChanged change_type, std::span<GUID const> context_ids, ldraw::LdrObject* object);

		// Hold a detached hierarchy until the last view that could use it is complete.
		void RetireObject(ldraw::LdrObject* object);

		// Create stock models such as the focus point, origin, etc
		void CreateStockObjects();

		// Adjust the camera aspect ratio after the view render target size changes from 'old_size'
		void RescaleCameraAspect(iv2 old_size);

		// Add the window's objects, stock objects, and tools to the scene, as seen by the scene's current camera.
		// 'logical_cam' is the navigation camera that the scene's current (view) camera derives from.
		void AddToScene(SceneCamera const& logical_cam);

		// Release state acquired in the constructor body
		void Teardown();
	};

	// Validate a window pointer
	void Validate(V3dWindow const* window);
}
