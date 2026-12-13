//*********************************************
// View 3d
//  Copyright (c) Rylogic Ltd 2022
//*********************************************
#pragma once
#include "pr/view3d-12/forward.h"
#include "pr/view3d-12/scene/scene_camera.h"
#include "pr/view3d-12/postprocessing/post_processing.h"
#include "pr/view3d-12/instance/instance.h"
#include "pr/view3d-12/lighting/light.h"
#include "pr/view3d-12/lighting/shadow_view.h"
#include "pr/view3d-12/ray_tracing/ray_tracing_props.h"
#include "pr/view3d-12/texture/texture_cube.h"
#include "pr/view3d-12/utility/ray_cast.h"
#include "pr/view3d-12/utility/eventargs.h"

namespace pr::rdr12
{
	struct alignas(16) Scene
	{
		// Notes:
		//  - A scene is a view into the 3D world, containing a camera and collection of instances.
		//  - A scene contains an ordered collection of render steps. Each render step has it's own drawlist.
		//  - Multiple scenes can contribute to the content of a window.
		//    e.g.
		//      A window could have separate scenes for; world geometry, player graphics, HUD, rear view mirror, etc
		//      Typically, most applications only have one scene.
		//	
		// Rendering multi-pass models:
		//    To render a model that needs to be done in multiple passes, add additional nuggets to
		//    the model that overlap with existing nuggets but have different render states/shaders
		//    e.g. To render back faces first, then front faces: Add a nugget for the whole model
		//    with front face culling, then another nugget for the whole model with back face culling.

		// Fixed container of render steps. Doesn't really need to be fixed,
		// but non-fixed means we need the Allocator to construct it.
		// Conceptually, 'InstCont' should be an unordered_set, but using an array is way
		// faster due to the lack of allocations. This means RemoveInstance is O(n) however.
		using RenderStepCont = pr::vector<std::unique_ptr<RenderStep>, 16, true>;
		using InstCont = pr::vector<BaseInstance const*, 1024, false>;
		using RenderRayCastPtr = std::unique_ptr<RenderRayCast>;
		using Viewport = ::pr::compute::Viewport;
		using GpuSync = ::pr::compute::GpuSync;
		
		Window*          m_wnd;              // The controlling window
		SceneCamera      m_cam;              // Represents the camera properties used to project onto the screen
		Viewport         m_viewport;         // Represents the rectangular area on the back buffer that this scene covers (modify this variable if you want. Use the methods tho. Remember clip regions)
		float            m_screen_space_shift; // Horizontal offset, in normalised screen space, for content drawn in screen space. Gives screen overlays a depth in stereo views. Zero for mono views
		InstCont         m_instances;        // Instances added to this scene for rendering.
		std::list<GpuSync> m_gsync_render_steps; // Stable, distinct timelines for configured self-submitting steps; outlive m_render_steps
		RenderStepCont   m_render_steps;     // The stages of rendering the scene
		GpuSync          m_gsync_immed;      // Immediate picking must finish without another window frame; outlives its complete step
		RenderRayCastPtr m_raycast_immed;    // A ray cast render step for performing immediate hit tests
		GpuSync          m_gsync_async;      // Async picking has its own exclusive recording reservations; outlives its complete step
		RenderRayCastPtr m_raycast_async;    // A ray cast render step for performing async hit tests
		LightList        m_lights;           // Scene lights, persistent across frames. Light 0 is conventionally the main light. Only the first 'MaxLights' on lights are used.
		Colour32         m_ambient;          // Scene-wide ambient light colour
		TextureCubePtr   m_global_envmap;    // A global environment map
		TextureCubePtr   m_global_envmap_prev;  // An optional environment map that 'm_global_envmap' fades in over. It is sampled with 'm_global_envmap's orientation
		float            m_global_envmap_blend; // The weight of 'm_global_envmap' over 'm_global_envmap_prev', in [0,1]. Ignored when 'm_global_envmap_prev' is null
		BBox             m_global_envmap_parallax_bounds; // Reflections correct parallax for captured geometry inside these world-space bounds. Anything beyond them, or everything when invalid, is infinitely distant
		float            m_wetness;          // How wet the scene's PBR surfaces are, in [0,1]. Zero leaves them unchanged
		v4               m_wetness_up;       // The world-space unit direction that wet surfaces face to be fully wet. Surfaces facing away from it stay dry
		v2               m_wetness_ceiling;  // x = the height along 'm_wetness_up' at and below which surfaces are fully wet, y = the distance above it over which they become dry
		v4               m_reflection_plane; // The world-space plane (unit normal xyz, distance w along the normal) whose surfaces reflect the rendered scene. Zero for none
		float            m_reflection_min_population_radius; // Populations whose prototype bounding radius is smaller than this are not drawn into the reflection's mirror view. Zero draws them all
		float            m_reflection_resolution_scale; // The reflection's mirror view resolution as a fraction of the viewport's, in (0,1]
		int              m_reflection_min_population_lod; // Populations draw into the reflection's mirror view at no finer LOD than this (clamped to each prototype's last LOD). Zero allows all
		EFillMode         m_global_fill_mode; // A scene-wide fill mode override. EFillMode::Default means "use the model's default"
		PipeStates       m_pso;              // Scene-wide pipe state overrides
		RayTracingProps  m_ray_tracing_props; // Ray tracing render settings for this scene.
		EInstFlag        m_inst_exclude;     // Instances with any of these flags are not added to this scene
		bool             m_sky_history;      // True if the procedural sky may blend its low cloud over frames. Turn off for scenes whose camera jumps between frames, such as cube map captures
		AutoSub          m_eh_resize;        // RT resize event handler subscription

		Scene(Window& wnd, std::initializer_list<ERenderStep> rsteps = {ERenderStep::RenderForward}, SceneCamera const& cam = SceneCamera{});
		~Scene();

		// Renderer access
		ID3D12Device4* d3d() const;
		Renderer& rdr() const;
		Window& wnd() const;

		// Clear/Populate the drawlists for each render step.
		// Draw lists can be used in two ways, one is to clear the draw sets with each frame
		// and rebuild them from scratch (useful for scenes that change frequently).
		// The other is to NOT clear the draw sets and add/remove instances between frames.
		void ClearDrawlists();

		// Add the pipeline states that each render step would use to draw the current draw lists to 'descs'. Duplicates are allowed.
		void CollectPipelines(std::vector<PipeStateDesc>& descs) const;
		// Add an instance. The instance must be resident for the entire time that it is
		// in the scene, i.e. until 'RemoveInstance' or 'ClearDrawlist' is called.
		// This method will add the instance to all render steps for which the model has appropriate nuggets.
		// Ray-tracing source eligibility is checked before admission; scenes rebuilt per frame repeat this check.
		// Assemble instances before opening frame command lists if admission errors must leave recording untouched.
		// Instances can be added to render steps directly if finer control is needed
		template <InstanceType Inst>
		void AddInstance(Inst const& inst)
		{
			AddInstance(inst.m_base);
		}

		// Remove an instance from the draw list
		template <InstanceType Inst>
		void RemoveInstance(Inst const& inst)
		{
			RemoveInstance(inst.m_base);
		}

		// Add a population to the scene. Populations are retained, so 'ClearDrawlists' does not remove them. Adding a population that is already in the scene has no effect.
		void AddPopulation(PopulationPtr pop);

		// Remove a population from the scene.
		void RemovePopulation(Population const& pop);

		// The populations in the scene.
		std::span<PopulationPtr const> Populations() const;

		// Raised just before the drawlist is sorted. Handlers should add/remove
		// instances from the scene, or add/remove render steps as required.
		// Runs during frame recording: exceptions here do not provide a recoverable pre-frame rejection boundary.
		EventHandler<Scene&, UpdateSceneArgs const&> OnUpdateScene;

		// Set the render steps to use for rendering the scene. Incompatible ray-tracing sources leave the current steps unchanged.
		void SetRenderSteps(std::span<ERenderStep const> rsteps);

		// Access the render step by type
		template <RenderStepType TRenderStep>
		TRenderStep const* FindRStep() const
		{
			return static_cast<TRenderStep const*>(FindRStep(TRenderStep::Id));
		}
		template <RenderStepType TRenderStep>
		TRenderStep* FindRStep()
		{
			return static_cast<TRenderStep*>(FindRStep(TRenderStep::Id));
		}

		// Get/Set the scene-wide shadow settings. The shadow map render step is added automatically while any resolved light casts shadows.
		ShadowSettings const& Shadows() const;
		void Shadows(ShadowSettings const& settings);

		// Add a world space light that shades the current frame only, such as a light attached to a scene object.
		// Frame lights are removed by 'ClearDrawlists' and are ordered after 'm_lights' when the light limit is applied.
		void AddFrameLight(Light const& light);

		// Set the sky whose clouds shade the scene's sun light in the current frame, or null for none.
		// The sky must remain valid until 'ClearDrawlists', which removes it. Skies set it when they add themselves to the scene.
		void CloudSky(ICloudSky const* sky);

		// The sky whose clouds shade the current frame, or null.
		ICloudSky const* CloudSky() const;

		// The world space lights that shade the current frame. Valid from the start of 'Render' until the next 'Render'.
		std::span<Light const> ResolvedLights() const;

		// The number of lights that were on but did not shade the last frame because the light limit was reached
		int DroppedLightCount() const;

		// Enable/disable ray tracing for this scene. Enabling validates resident sources before changing the pipeline.
		void RayTracing(bool enable);

		// True when the configured render steps use ray traced reflections on this device.
		bool RayTracedReflections() const;

		// Get/Set the ray tracing render settings for this scene.
		RayTracingProps RayTracingProperties() const;
		void RayTracingProperties(RayTracingProps props);

		// Access the screen-space effects applied to this scene's output. See post_processing.h.
		PostProcessing const& PostEffects() const;
		PostProcessing& PostEffects();

		// Get/Set the scene-wide fill mode default.
		EFillMode FillMode() const;
		void FillMode(EFillMode fill_mode);

		// Get/Set the scene-wide cull mode default.
		ECullMode CullMode() const;
		void CullMode(ECullMode cull_mode);

		// Perform an immediate hit test on the instances provided by coroutine 'instances'.
		// Successive calls to 'instances' should return instances to be hit tested. Return nullptr when complete.
		// Snap distance depends on the snap mode. If 'snap_mode' is 'Perspective', then 'snap_distance' is actually the ratio proportional to depth.
		std::future<void> HitTest(std::span<HitTestRay const> rays, RayCastInstancesCB instances, RayCastResultsOut out);

		// Perform an asynchronous hit test. Submits GPU work and returns immediately.
		// Results are reported via 'out' when the GPU completes (may be on a background thread).
		void HitTestAsync(std::span<HitTestRay const> rays);

		// Raised when async hit test results are ready.
		EventHandler<Scene&, std::span<HitTestResult const>> OnHitTestAsyncResults;

		// Render the scene, recording the command lists in 'frame'
		void Render(Frame& frame);
	
	private:

		friend struct Window;

		// Scene-wide shadow settings. See 'Shadows'.
		ShadowSettings m_shadow_settings;

		// Per-frame lighting state. See 'AddFrameLight' and 'ResolvedLights'.
		LightList m_frame_lights;
		LightList m_resolved_lights;
		int m_dropped_lights;

		// The sky whose clouds shade the current frame. See 'CloudSky'.
		ICloudSky const* m_cloud_sky;

		// Retained populations drawn by this scene.
		std::vector<PopulationPtr> m_populations;

		// Post-processing effects applied after the scene is composited.
		PostProcessing m_post_effects;

		// Return a render step from this scene (if present)
		RenderStep const* FindRStep(ERenderStep id) const;
		RenderStep* FindRStep(ERenderStep id);

		// Add/Remove an instance from this scene
		void AddInstance(BaseInstance const& inst);
		void RemoveInstance(BaseInstance const& inst);

		// Resize the viewport on back buffer resize
		void HandleBackBufferSizeChanged(Window& wnd, BackBufferSizeChangedEventArgs const& evt);

		// Callback for hit test results
		void HitTestAsyncResults(std::span<HitTestResult const> results);
	};
}
