//*********************************************
// View 3d
//  Copyright (c) Rylogic Ltd 2022
//*********************************************
#pragma once
#include "pr/view3d-12/forward.h"
#include "pr/view3d-12/render/render_step.h"
#include "pr/view3d-12/shaders/shader_smap.h"
#include "pr/view3d-12/lighting/shadow_view.h"
#include "pr/view3d-12/population/population.h"

namespace pr::rdr12
{
	// Renders the depth of shadow casters into a shared shadow atlas for all shadow-casting lights.
	struct RenderSmap :RenderStep
	{
		// Notes:
		//  - The scene's shadow settings choose which lights have shadows. Each light has one or more shadow views (six for
		//    point lights), and each view is a square region of a single depth texture, the shadow atlas.
		//  - Views are chosen in 'Prepare' so that the forward pass can refer to them in the same frame.
		//  - Views are rendered in batches of up to 'ShadowViewBatchSize'. Each batch binds one viewport per view, and each
		//    element is drawn once with one instance per view that can see it. The vertex shader chooses the viewport.
		//  - Directional lights use cascades: views of increasing size that cover increasing depth ranges of the camera view.
		//    Directional views are orthographic with depth clamping, so casters in front of a view's near plane still cast shadows.
		//    Batches never mix clamped and unclamped views because depth clamping is part of the pipeline state.
		//  - With 'ShadowSettings::m_cache_views', a view is only re-rendered when a hash of its content changes. The hash covers
		//    the view transform, its atlas region, and every element the view can see. Elements drawn with a custom vertex shader
		//    (e.g. procedural geometry) can change without the hash changing, so views that see them are rendered every frame.
		//    'ShadowSettings::m_far_cascade_refresh_interval' defers view and content changes in directional cascades after the first
		//    'ShadowSettings::m_full_rate_cascade_count' until their turn,
		//    because their texels are too coarse to show a few frames of delay. A deferred cascade is shaded with the view its atlas content was
		//    rendered with. A deferred cascade whose region has no content for it, for example after the atlas layout changes, is rendered at once.
		//    Changes to texture content (alpha clipped casters) are not detected.
		//  - Populations cast shadows. Each view that sees an active block classifies the population on the GPU, then draws the visible
		//    instances with indirect draws into that single view. Each (population, view) pair keeps its own classification buffer.
		//    A population is part of a view's content hash through its content revision, its prototype's LOD models, and, when the
		//    prototype has a draw distance, the scene camera position, because the draw distance is measured from the scene camera.

		using GfxCmdList = ::pr::compute::GfxCmdList;

		// Per draw list element data used to choose the views that need rendering
		struct ElementInfo
		{
			v4 m_lower;      // World space lower corner of the element bounds. Valid when 'm_cull' is true
			v4 m_upper;      // World space upper corner of the element bounds. Valid when 'm_cull' is true
			uint64_t m_hash; // Hash of everything that can change the depth the element writes into a view
			bool m_cull;     // True if the bounds are known, so views that cannot see the element can skip it
			bool m_too_small; // Below the camera-relative caster size; excluded from every shadow view
		};

		// A population that can cast shadows this frame
		struct PopulationCaster
		{
			PopulationPtr m_pop;       // Keeps the population alive until the frame's draws are recorded
			std::vector<BBox> m_blocks; // World space bounds of the active blocks
			uint64_t m_hash;           // Hash of everything that can change the depth the population writes into a view
			uint32_t m_views;          // Bit mask of the views that can see an active block
			bool m_volatile;           // True if a LOD uses a custom shadow vertex shader, whose output can change without the hash changing
		};

	private:

		shaders::ShadowMap m_shader;      // The shader for this render step
		GfxCmdList m_cmd_list;            // The command list for this render step
		Texture2DPtr m_default_tex;       // Texture to use if a model has no diffuse texture
		SamplerPtr m_default_sam;         // Sampler to use if a model has no sampler
		Texture2DPtr m_atlas;             // The shadow atlas depth texture
		ShadowSettings m_settings;        // The shadow settings used to create the atlas and pipeline state
		ShadowViewSet m_views;            // The shadow views for the current frame
		ShadowViewCache m_cache;          // The content of the atlas regions rendered in earlier frames
		pr::vector<uint32_t> m_element_views; // Per draw list element, a bit mask of the views that can see it
		uint32_t m_dirty;                 // Bit mask of the views to render this frame
		int m_max_dirty;                  // The most views that can render in one frame with the current views and far cascade refresh interval, and at least this frame's dirty views
		std::unordered_set<Nugget const*> m_volatile; // Nuggets drawn with a custom vertex shader. Views that see them are rendered every frame
		pr::vector<PopulationCaster> m_casters; // The scene's populations for the current frame. Valid from 'Prepare' until the next frame.

	public:

		explicit RenderSmap(Scene& scene);

		// Compile-time derived type
		inline static constexpr ERenderStep Id = ERenderStep::ShadowMap;

		// The shadow views for the current frame, as the forward pass samples them. Valid from 'Prepare' until the next frame.
		// Deferred views are those that match their current atlas content, rather than the views chosen for this frame.
		ShadowViewSet const& Views() const;

		// The shadow atlas depth texture
		Texture2D const* Atlas() const;

		// The shadow settings used for the current frame
		ShadowSettings const& Settings() const;

	private:

		// Choose the shadow views for the frame
		void Prepare(Frame& frame) override;

		// Perform the render step
		void Execute(Frame& frame) override;

		// Add the pipeline states of the draw list and the scene's populations, for both depth clip modes
		void CollectPipelines(std::vector<PipeStateDesc>& descs) const override;

		// Add model nuggets to the draw list for this render step
		void AddNuggets(BaseInstance const& inst, NuggetPtr nuggets, drawlist_t& drawlist) override;

		// Compose the pipeline state for drawing 'nugget' with 'pass' of 'material' into views whose depth is clamped when 'clamp_depth' is true.
		// 'population' selects the population vertex shaders. Shadow draws ignore caller-owned pipeline overrides. Issues no commands.
		void ComposePipeline(PipeStateDesc& desc, Nugget const& nugget, Material const& material, MaterialPass const& pass, bool clamp_depth, bool population) const;

		// Create the atlas texture and the pipeline state description for the current shadow settings
		void CreateAtlas(ShadowSettings const& settings);

		// Find the views that each element can see, and the views whose content has changed since they were last rendered
		void FindDirtyViews(std::span<ElementInfo const> elements);

		// The population view key of a population's 'classification'th classification in a frame. See 'Execute'.
		uint64_t PopulationViewKey(uint64_t classification) const;
	};
}
