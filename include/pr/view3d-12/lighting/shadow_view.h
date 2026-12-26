//*********************************************
// View 3d
//  Copyright (c) Rylogic Ltd 2022
//*********************************************
#pragma once
#include "pr/view3d-12/forward.h"
#include "pr/view3d-12/lighting/light.h"

namespace pr::rdr12
{
	// The maximum number of shadow views in a frame. Must match 'MaxShadowViews' in lighting_cbuf.hlsli.
	inline static constexpr int MaxShadowViews = 32;

	// The number of shadow views that can be rendered in one draw call. Limited by the number of viewports a pipeline can use.
	inline static constexpr int ShadowViewBatchSize = 16;

	// The maximum number of cascades for a directional light. Must match 'MaxShadowCascades' in lighting_cbuf.hlsli.
	inline static constexpr int MaxShadowCascades = 4;

	// Scene-wide shadow rendering settings. Directional cascade visibility blends automatically across the outer 10% of each
	// filter-safe map region, including when cascade resolutions differ. The split distribution controls spacing, not border blending.
	// LiSPSM redistributes texels within each existing tile instead of snapping the tile to a fixed world-space texel grid.
	struct ShadowSettings
	{
		int   m_atlas_size;                   // Width and height of the square shadow atlas (in pixels)
		int   m_directional_resolution;       // Requested size of each directional light cascade view (in pixels)
		int   m_far_cascade_resolution;       // Requested size of each directional light cascade after the first (in pixels). Zero means the same as 'm_directional_resolution'
		int   m_spot_resolution;              // Largest size of a spot light shadow view (in pixels). Smaller sizes are used for lights that cover less of the screen
		int   m_point_resolution;             // Largest size of each of the six point light shadow views (in pixels). Smaller sizes are used for lights that cover less of the screen
		int   m_max_shadow_lights;            // The maximum number of lights that cast shadows. Zero disables shadows
		int   m_cascade_count;                // The number of cascades for directional lights, in [1, MaxShadowCascades]
		float m_shadow_distance;              // Distance from the camera beyond which directional lights cast no shadows. Shadows fade out over the last 10% of this distance. Zero means fit to the shadow casters
		float m_cascade_split_blend;          // Cascade split distribution in [0,1]. 0 = even spacing, 1 = logarithmic spacing (more detail near the camera)
		float m_first_cascade_distance;       // Distance from the camera to the far end of the first cascade. The other cascades share the rest of the range. Zero means the first cascade is spaced like the others
		int   m_filter_size;                  // Width of the shadow edge filter (in shadow texels). Either 5 or 7
		int   m_depth_bias;                   // Constant depth bias applied when rendering shadow depth (in units of the smallest depth step)
		float m_slope_bias;                   // Depth bias scaled by the depth slope of each triangle
		float m_normal_bias;                  // Distance to move receiver positions along their normal before the shadow test (in shadow texels)
		bool  m_cache_views;                  // Re-render shadow views only when their content changes. False re-renders every view every frame
		int   m_far_cascade_refresh_interval; // Frames between refreshes of each directional cascade after the full rate cascades. View and content changes wait for the cascade's turn, and the cascades take turns on different frames. Until then the cascade shows its last rendered view, or no shadow if it has none. Zero or one means every frame
		int   m_full_rate_cascade_count;      // The number of directional cascades, counting from the nearest, that refresh every frame. At least one. Cascades after these refresh every 'm_far_cascade_refresh_interval' frames
		float m_min_caster_radius_ratio;      // Minimum caster bounding radius divided by distance from the scene camera. Zero keeps all sizes.
		bool  m_use_lispsm;                   // Warp directional cascades and, with conservative rasterization support, point light cube faces for perspective cameras.

		ShadowSettings()
			:m_atlas_size(4096)
			,m_directional_resolution(1024)
			,m_far_cascade_resolution(0)
			,m_spot_resolution(1024)
			,m_point_resolution(1024)
			,m_max_shadow_lights(4)
			,m_cascade_count(3)
			,m_shadow_distance(0.0f)
			,m_cascade_split_blend(0.9f)
			,m_first_cascade_distance(0.0f)
			,m_filter_size(5)
			,m_depth_bias(0)
			,m_slope_bias(2.0f)
			,m_normal_bias(1.0f)
			,m_cache_views(true)
			,m_far_cascade_refresh_interval(0)
			,m_full_rate_cascade_count(1)
			,m_min_caster_radius_ratio(0)
			,m_use_lispsm(true)
		{}

		friend bool operator == (ShadowSettings const&, ShadowSettings const&) = default;
	};

	// The camera properties that shadow view selection depends on
	struct ShadowCamera
	{
		m4x4  m_c2w;             // Camera to world transform. The camera looks down its -Z axis
		float m_near;            // Distance to the near clip plane
		float m_far;             // Distance to the far clip plane
		v2    m_view_size;       // Perspective: width and height of the view at unit distance. Orthographic: width and height of the view
		float m_viewport_height; // Height of the rendered image (in pixels). Zero means unknown, which gives views their largest size
		bool  m_orthographic;    // True for an orthographic projection

		// Width and height of the view at 'dist' from the camera
		v2 ViewSizeAt(float dist) const
		{
			return m_orthographic ? m_view_size : m_view_size * dist;
		}
	};

	// One depth render of the scene from a shadow-casting light, stored in a region of the shadow atlas
	struct ShadowView
	{
		m4x4  m_w2s;         // World space to clip space transform (D3D clip space, depth in [0,1])
		v4    m_ws_origin;   // World position near the camera. Shaders project positions relative to it to keep precision far from the world origin
		IRect m_atlas_rect;  // The region of the atlas that holds this view (in pixels)
		float m_normal_bias; // Receiver normal offset in texels at the receiver for directional views, or world units per world unit from the light for spot and point views
		v2    m_fade_depth;  // Distances from the camera (start, end) over which the shadow fades to fully lit. An end of zero means no fade
		int   m_light_index; // Index of the light (in the resolved light list) that this view belongs to
		int   m_face;        // Cube face index for point lights (+X,-X,+Y,-Y,+Z,-Z), cascade index for directional lights, otherwise 0
		bool  m_clamp_depth; // True if casters in front of the near plane are rendered at depth 0 instead of being clipped (directional views)
		bool  m_conservative_raster; // True if solid caster triangles must cover all texels they overlap (warped point light faces)
		bool  m_warped_directional; // True if clip W varies across parallel light rays
	};

	// The shadow views for a frame
	struct ShadowViewSet
	{
		pr::vector<ShadowView, MaxShadowViews, true> m_views; // All shadow views. Views of the same light are contiguous
		pr::vector<iv2, 8> m_light_views;                     // Per resolved light: (first view index, view count). (-1, 0) for lights without shadows

		// True if there are no shadow views
		bool empty() const
		{
			return m_views.empty();
		}

		// Reset to no views for 'light_count' lights
		void reset(int light_count);
	};

	// Choose the shadow views for 'lights' and pack them into the atlas. 'caster_bounds' is the world space bounds of all shadow casters.
	// Lights are considered in order. At most 'settings.m_max_shadow_lights' lights and 'MaxShadowViews' views are used.
	// Directional cascades cover the camera depth range containing casters. Standard cascades snap to whole texels; LiSPSM instead
	// allocates more texels near the camera and leaves filter-safe overlap between adjacent cascades.
	// Point and spot light views are sized by how much of the screen the light covers.
	// Point views use the standard projection unless the draw pass supports conservative rasterization.
	void BuildShadowViews(std::span<Light const> lights, BBox const& caster_bounds, ShadowCamera const& camera, ShadowSettings const& settings, ShadowViewSet& out, bool conservative_raster_supported = false);

	// Return the distances from the camera to the cascade boundaries for at most 'count' cascades over [zn, zf], and return the number of cascades used.
	// 'out' receives one more value than the returned count. 'blend' mixes even spacing (0) with logarithmic spacing (1). When 'first' is greater
	// than 'zn', the first cascade ends at 'first' (or at 'zf', as the only cascade) and the remaining cascades are spaced over the rest of the range.
	int ShadowCascadeSplits(float zn, float zf, int count, float blend, float first, std::span<float> out);

	// Assign square atlas regions for views with the requested sizes. Sizes are rounded down to powers of two and clamped to the atlas size.
	// When the views do not fit, the largest views are halved until they do. The result is deterministic for the same inputs.
	void PackShadowAtlas(std::span<int const> requested_sizes, int atlas_size, std::span<IRect> out);

	// Return the point light cube face index (+X,-X,+Y,-Y,+Z,-Z) that contains the direction 'light_to_point'
	int ShadowCubeFace(v4 light_to_point);

	// The world space clip volume of a shadow view, used to find the boxes that the view may see
	struct ShadowViewVolume
	{
		v4  m_planes[6];    // World space planes facing into the volume. The near plane is last so it can be excluded
		v4  m_scales[6];    // Per plane, the sum of the absolute clip space rows it was built from. Bounds the rounding in each plane distance
		int m_plane_count;  // The number of planes in use. 5 when the near plane is excluded

		// Build the volume from the clip space defined by 'w2s'.
		// 'near_plane' is false for views that clamp depth, where boxes in front of the near plane still cast shadows.
		explicit ShadowViewVolume(m4x4 const& w2s, bool near_plane = true);

		// True if the world space box 'bbox' may be visible in the volume
		bool Sees(BBox const& bbox) const;

		// True if a mesh may be visible after placement in its model hierarchy and then in the world.
		// Allows for float rounding in the vertex shader's placement, so a visible mesh is never rejected at large translations.
		bool Sees(BBox const& mesh, m4x4 const& m2root, m4x4 const& o2w) const;

		// True if the world space box with corners 'lower' and 'upper' may be visible in the volume.
		// 'error' is a per-axis bound on the absolute error of the positions the clip coordinates are computed from (w for the constant term).
		// A plane only rejects the box when it is further outside than that error can move a clip coordinate.
		bool Sees(v4 lower, v4 upper, v4 error = v4::Zero()) const;
	};

	// Tracks the content of each shadow atlas region so that unchanged views are not rendered again
	struct ShadowViewCache
	{
		// The view rendered into a region of the atlas, a hash of its transform, and a hash of the content rendered into it
		struct Entry
		{
			ShadowView m_view;
			uint64_t   m_view_hash;
			uint64_t   m_content_hash;
		};
		pr::vector<Entry, MaxShadowViews, true> m_entries; // The atlas content at the end of the last rendered frame

		// Return a bit mask of the views whose atlas region does not already hold the same view and content, then record the content the atlas
		// holds after the dirty views are rendered. Every region is dirty when 'enabled' is false.
		// A view in 'deferred' is not dirty while its region holds content for the same light and face. The region keeps that content, and the
		// view in 'views' is replaced by the view the content was rendered with, so shading samples the atlas consistently. The view becomes dirty on
		// the first update in which it is not deferred. A deferred view whose region holds no content for its light and face is dirty.
		uint32_t Update(std::span<ShadowView> views, std::span<uint64_t const> view_hashes, std::span<uint64_t const> content_hashes, uint32_t deferred, bool enabled);

		// Forget all atlas content, so every view is rendered next frame
		void Invalidate();
	};
}

#if PR_UNITTESTS
#include "pr/common/unittests.h"
namespace pr::rdr12::tests
{
	// A 90 degree perspective camera at 'pos' looking toward the origin, rendering an image 1000 pixels high
	inline ShadowCamera TestCamera(v4 pos, float near_)
	{
		return ShadowCamera{
			.m_c2w = m4x4::LookAt(pos, v4::Origin(), Perpendicular(pos - v4::Origin(), v4::YAxis())),
			.m_near = near_,
			.m_far = 10000.0f,
			.m_view_size = v2(2, 2),
			.m_viewport_height = 1000.0f,
			.m_orthographic = false,
		};
	}

	// Check mesh placement and conservative fallback independently of the camera used for each pass.
	PRUnitTest(ForwardBoundsTests, Quick)
	{
		// A translated child of a scaled instance reaches the view even though its parent origin is outside.
		auto main = ShadowViewVolume(m4x4::Identity());
		auto root = m4x4::Identity();
		auto world = m4x4::Identity();
		world.x.x = -2;
		world.pos = v4{6, 0, 0.5f, 1};
		PR_EXPECT(!main.Sees(BBox::Unit(), root, world));
		root.pos.x = 2;
		PR_EXPECT(main.Sees(BBox::Unit(), root, world));

		// A second camera can still see the same mesh beyond the main view's edge.
		auto mirror = m4x4::Identity();
		mirror.y.y = -1;
		mirror.pos.y = 4;
		world.pos.y = 4;
		PR_EXPECT(!main.Sees(BBox::Unit(), root, world));
		PR_EXPECT(ShadowViewVolume(mirror).Sees(BBox::Unit(), root, world));

		// Neither missing bounds nor a perspective placement can prove the mesh is outside.
		PR_EXPECT(main.Sees(BBox::Reset(), root, world));
		PR_EXPECT(main.Sees(BBox::Infinity(), root, world));
		root.x.w = 1;
		PR_EXPECT(main.Sees(BBox::Unit(), root, world));
		root.x.w = 0;
		world.y.w = 1;
		PR_EXPECT(main.Sees(BBox::Unit(), root, world));

		// Rounding of a large world translation cannot reject a mesh that the shader displays after the camera translation cancels it.
		auto far_w2s = m4x4::Identity();
		far_w2s.pos.x = -100000000.0f;
		auto far_o2w = m4x4::Identity();
		far_o2w.pos.x = +100000000.0f;
		auto const far_mesh = BBox{ v4{4.25f, 0, 0.5f, 1}, v4{3.5f, 0.25f, 0.25f, 0} };
		PR_EXPECT(ShadowViewVolume(far_w2s).Sees(far_mesh, m4x4::Identity(), far_o2w));
		auto const distant_mesh = BBox{ v4{1000.0f, 0, 0.5f, 1}, v4{3.5f, 0.25f, 0.25f, 0} };
		PR_EXPECT(!ShadowViewVolume(far_w2s).Sees(distant_mesh, m4x4::Identity(), far_o2w));

		// Rounding in the mesh-to-object stage cannot reject a mesh whose hierarchy translation the world transform cancels.
		auto deep_m2root = m4x4::Identity();
		deep_m2root.pos.z = +100000000.0f;
		auto deep_o2w = m4x4::Identity();
		deep_o2w.pos.z = -100000000.0f;
		auto const deep_mesh = BBox{ v4{0, 0, 2.0f, 1}, v4{0.25f, 0.25f, 0.25f, 0} };
		PR_EXPECT(ShadowViewVolume(m4x4::Identity()).Sees(deep_mesh, deep_m2root, deep_o2w));

		// Unbounded boxes produce NaN plane distances and must be retained.
		PR_EXPECT(ShadowViewVolume(m4x4::Identity()).Sees(BBox::Infinity()));

		// The perspective far plane cancels large clip rows, so a box just beyond it can round onto it (clip z == w) and must be retained.
		// Boxes well beyond the far plane are still rejected, including through a rotated camera.
		auto const proj = m4x4::ProjectionPerspectiveFOV(math::constants<float>::tau_by_4, 1.0f, 0.1f, 1000.0f, true);
		auto const sliver = BBox{ v4{0, 0, -1000.05f, 1}, v4{50.0f, 50.0f, 0, 0} };
		PR_EXPECT(ShadowViewVolume(proj).Sees(sliver, m4x4::Identity(), m4x4::Identity()));
		PR_EXPECT(!ShadowViewVolume(proj).Sees(BBox{ v4{0, 0, -1100.0f, 1}, v4{50.0f, 50.0f, 0, 0} }, m4x4::Identity(), m4x4::Identity()));
		auto const c2w = m4x4::LookAt(v4{3, -2, 5, 1}, v4{3, -2, 5, 1} + v4{1, 1, -1, 0}, v4::YAxis());
		auto const rotated = ShadowViewVolume(proj * InvertOrthonormal(c2w));
		PR_EXPECT(rotated.Sees(BBox{ c2w * v4{0, 0, -1000.05f, 1}, v4{0.01f, 0.01f, 0.01f, 0} }, m4x4::Identity(), m4x4::Identity()));
		PR_EXPECT(!rotated.Sees(BBox{ c2w * v4{0, 0, -1100.0f, 1}, v4{0.01f, 0.01f, 0.01f, 0} }, m4x4::Identity(), m4x4::Identity()));

		// Large mesh coordinates or hierarchy translations that cancel in the placement put the box at z = -2000, beyond the far plane, but the
		// shader rounds the large intermediate values so clip z == w. The box must be retained in both cases.
		auto const cancel_o2w = m4x4::Translation(0, 0, -100002000.0f);
		PR_EXPECT(ShadowViewVolume(proj).Sees(BBox{ v4{0, 0, 100000000.0f, 1}, v4{50.0f, 50.0f, 0, 0} }, m4x4::Identity(), cancel_o2w));
		PR_EXPECT(ShadowViewVolume(proj).Sees(BBox{ v4::Origin(), v4{50.0f, 50.0f, 0, 0} }, m4x4::Translation(0, 0, 100000000.0f), cancel_o2w));
	}

	PRUnitTest(ShadowViewTests, Quick)
	{
		// Packed views keep their power-of-two sizes, stay in the atlas, and do not overlap.
		{
			int sizes[] = { 1024, 2048, 1024, 1000, 512 };
			IRect rects[_countof(sizes)];
			PackShadowAtlas(sizes, 4096, rects);

			int expected[] = { 1024, 2048, 1024, 512, 512 };
			for (int i = 0; i != _countof(sizes); ++i)
			{
				PR_EXPECT(rects[i].SizeX() == expected[i]);
				PR_EXPECT(rects[i].SizeY() == expected[i]);
				PR_EXPECT(rects[i].m_min.x >= 0 && rects[i].m_max.x <= 4096);
				PR_EXPECT(rects[i].m_min.y >= 0 && rects[i].m_max.y <= 4096);
				for (int j = 0; j != i; ++j)
				{
					auto overlap =
						rects[i].m_min.x < rects[j].m_max.x && rects[j].m_min.x < rects[i].m_max.x &&
						rects[i].m_min.y < rects[j].m_max.y && rects[j].m_min.y < rects[i].m_max.y;
					PR_EXPECT(!overlap);
				}
			}
		}

		// Views that do not fit are halved, largest first.
		{
			int sizes[] = { 4096, 4096, 1024 };
			IRect rects[_countof(sizes)];
			PackShadowAtlas(sizes, 4096, rects);
			PR_EXPECT(rects[0].SizeX() == 2048);
			PR_EXPECT(rects[1].SizeX() == 2048);
			PR_EXPECT(rects[2].SizeX() == 1024);
		}

		// Cube face selection uses the dominant axis.
		{
			PR_EXPECT(ShadowCubeFace(v4(+2, 1, 1, 0)) == 0);
			PR_EXPECT(ShadowCubeFace(v4(-2, 1, 1, 0)) == 1);
			PR_EXPECT(ShadowCubeFace(v4(1, +2, 1, 0)) == 2);
			PR_EXPECT(ShadowCubeFace(v4(1, -2, 1, 0)) == 3);
			PR_EXPECT(ShadowCubeFace(v4(1, 1, +2, 0)) == 4);
			PR_EXPECT(ShadowCubeFace(v4(1, 1, -2, 0)) == 5);
		}

		// Frustum culling rejects boxes outside the view volume.
		{
			auto l2w = m4x4::LookAt(v4(0, 0, 10, 1), v4::Origin(), v4::YAxis());
			auto w2s = m4x4::ProjectionPerspective(1.0f, 1.0f, 1.0f, 20.0f, true) * InvertOrthonormal(l2w);
			PR_EXPECT(ShadowViewVolume(w2s).Sees(BBox(v4::Origin(), v4(1, 1, 1, 0))));
			PR_EXPECT(!ShadowViewVolume(w2s).Sees(BBox(v4(0, 0, 20, 1), v4(1, 1, 1, 0))));
			PR_EXPECT(!ShadowViewVolume(w2s).Sees(BBox(v4(50, 0, 0, 1), v4(1, 1, 1, 0))));
			PR_EXPECT(!ShadowViewVolume(w2s).Sees(BBox(v4(0, 0, -30, 1), v4(1, 1, 1, 0))));
		}

		// View selection: point lights use six views, non-casters get none, and the light limit applies.
		{
			Light dir_light;
			dir_light.m_cast_shadow = 1.0f;
			Light point_light;
			point_light.m_type = ELight::Point;
			point_light.m_position = v4(0, 5, 0, 1);
			point_light.m_cast_shadow = 0.5f;
			Light no_shadow;
			Light spot_light;
			spot_light.m_type = ELight::Spot;
			spot_light.m_position = v4(0, 5, 0, 1);
			spot_light.m_direction = v4(0, -1, 0, 0);
			spot_light.m_cast_shadow = 1.0f;

			Light lights[] = { dir_light, point_light, no_shadow, spot_light };
			auto bounds = BBox(v4::Origin(), v4(2, 2, 2, 0));

			// A camera that sees the whole caster sphere, so the directional light needs only one view
			auto camera = TestCamera(v4(0, 0, 20, 1), 1.0f);

			ShadowSettings settings;
			ShadowViewSet set;
			BuildShadowViews(lights, bounds, camera, settings, set);
			PR_EXPECT(set.m_views.size() == 8);
			PR_EXPECT(set.m_light_views.size() == 4);
			PR_EXPECT(All(set.m_light_views[0] == iv2(0, 1)));
			PR_EXPECT(All(set.m_light_views[1] == iv2(1, 6)));
			PR_EXPECT(All(set.m_light_views[2] == iv2(-1, 0)));
			PR_EXPECT(All(set.m_light_views[3] == iv2(7, 1)));
			PR_EXPECT(set.m_views[0].m_clamp_depth);
			PR_EXPECT(!set.m_views[1].m_clamp_depth);
			for (int i = 0; i != 6; ++i)
				PR_EXPECT(set.m_views[1 + i].m_face == i);

			// The caster bounds centre is in front of each view that should see it
			PR_EXPECT(ShadowViewVolume(set.m_views[0].m_w2s, false).Sees(bounds));
			PR_EXPECT(ShadowViewVolume(set.m_views[7].m_w2s).Sees(bounds));
			PR_EXPECT(ShadowViewVolume(set.m_views[1 + ShadowCubeFace(v4(0, -1, 0, 0))].m_w2s).Sees(BBox(v4::Origin(), v4(0.1f, 0.1f, 0.1f, 0))));

			settings.m_max_shadow_lights = 1;
			BuildShadowViews(lights, bounds, camera, settings, set);
			PR_EXPECT(set.m_views.size() == 1);
			PR_EXPECT(All(set.m_light_views[1] == iv2(-1, 0)));

			settings.m_max_shadow_lights = 0;
			BuildShadowViews(lights, bounds, camera, settings, set);
			PR_EXPECT(set.empty());
		}

		// A point light that is out of range of the casters has no views.
		{
			Light point_light;
			point_light.m_type = ELight::Point;
			point_light.m_position = v4(0, 50, 0, 1);
			point_light.m_range = 10.0f;
			point_light.m_cast_shadow = 1.0f;

			ShadowViewSet set;
			BuildShadowViews({ &point_light, 1 }, BBox(v4::Origin(), v4(1, 1, 1, 0)), TestCamera(v4(0, 0, 20, 1), 1.0f), ShadowSettings{}, set);
			PR_EXPECT(set.empty());
			PR_EXPECT(All(set.m_light_views[0] == iv2(-1, 0)));
		}

		// Cascade splits cover the range in increasing order, and blend between even and logarithmic spacing
		{
			float splits[4];
			PR_EXPECT(ShadowCascadeSplits(1.0f, 1000.0f, 3, 0.0f, 0.0f, splits) == 3);
			PR_EXPECT(FEql(splits[0], 1.0f) && FEql(splits[1], 334.0f) && FEql(splits[2], 667.0f) && FEql(splits[3], 1000.0f));
			ShadowCascadeSplits(1.0f, 1000.0f, 3, 1.0f, 0.0f, splits);
			PR_EXPECT(FEql(splits[1], 10.0f) && FEql(splits[2], 100.0f) && FEql(splits[3], 1000.0f));
			ShadowCascadeSplits(1.0f, 1000.0f, 3, 0.5f, 0.0f, splits);
			PR_EXPECT(FEql(splits[1], 172.0f) && FEql(splits[2], 383.5f));
		}

		// A fixed first cascade ends at the given distance and the others share the rest of the range. It covers everything when it reaches the far end.
		{
			float splits[4];
			PR_EXPECT(ShadowCascadeSplits(0.1f, 1000.0f, 3, 1.0f, 10.0f, splits) == 3);
			PR_EXPECT(FEql(splits[0], 0.1f) && FEql(splits[1], 10.0f) && FEql(splits[2], 100.0f) && FEql(splits[3], 1000.0f));
			PR_EXPECT(ShadowCascadeSplits(0.1f, 5.0f, 3, 1.0f, 10.0f, splits) == 1);
			PR_EXPECT(FEql(splits[0], 0.1f) && FEql(splits[1], 5.0f));
			PR_EXPECT(ShadowCascadeSplits(20.0f, 1000.0f, 2, 1.0f, 10.0f, splits) == 2);
			PR_EXPECT(FEql(splits[0], 20.0f) && FEql(splits[2], 1000.0f));
		}

		// Directional lights get cascades when the casters extend beyond what the first cascade covers.
		// Cascades are nested in size, and the camera near the origin is inside the first cascade.
		{
			Light sun;
			sun.m_direction = Normalise(v4(1, -2, -1, 0));
			sun.m_cast_shadow = 1.0f;
			auto bounds = BBox(v4::Origin(), v4(500, 500, 5, 0));
			auto camera = TestCamera(v4(0, -10, 5, 1), 0.1f);

			ShadowSettings settings;
			settings.m_use_lispsm = false;
			ShadowViewSet set;
			BuildShadowViews({ &sun, 1 }, bounds, camera, settings, set);
			PR_EXPECT(All(set.m_light_views[0] == iv2(0, 3)));
			for (int i = 0; i != 3; ++i)
			{
				PR_EXPECT(set.m_views[i].m_face == i);
				PR_EXPECT(set.m_views[i].m_clamp_depth);
			}

			// Cascade world sizes increase. The x scale of an orthographic w2s is 2 / width.
			PR_EXPECT(set.m_views[0].m_w2s.x.x * set.m_views[0].m_w2s.x.x + set.m_views[0].m_w2s.y.x * set.m_views[0].m_w2s.y.x + set.m_views[0].m_w2s.z.x * set.m_views[0].m_w2s.z.x >
			          set.m_views[1].m_w2s.x.x * set.m_views[1].m_w2s.x.x + set.m_views[1].m_w2s.y.x * set.m_views[1].m_w2s.y.x + set.m_views[1].m_w2s.z.x * set.m_views[1].m_w2s.z.x);

			// A point just in front of the camera projects inside the first cascade
			auto p = set.m_views[0].m_w2s * (camera.m_c2w.pos - 1.0f * camera.m_c2w.z);
			PR_EXPECT(Abs(p.x) < 1 && Abs(p.y) < 1 && p.z > 0 && p.z < 1);

			// A single cascade setting gives one view
			settings.m_cascade_count = 1;
			BuildShadowViews({ &sun, 1 }, bounds, camera, settings, set);
			PR_EXPECT(All(set.m_light_views[0] == iv2(0, 1)));

			// A shadow distance shorter than the camera's distance to all casters gives no views
			settings.m_cascade_count = 3;
			settings.m_shadow_distance = 1.0f;
			BuildShadowViews({ &sun, 1 }, BBox(v4(0, 100, 0, 1), v4(1, 1, 1, 0)), camera, settings, set);
			PR_EXPECT(set.empty());

			// Cascades after the first use the far cascade resolution
			settings = ShadowSettings{};
			settings.m_use_lispsm = false;
			settings.m_directional_resolution = 2048;
			settings.m_far_cascade_resolution = 512;
			BuildShadowViews({ &sun, 1 }, bounds, camera, settings, set);
			PR_EXPECT(All(set.m_light_views[0] == iv2(0, 3)));
			PR_EXPECT(set.m_views[0].m_atlas_rect.SizeX() == 2048);
			PR_EXPECT(set.m_views[1].m_atlas_rect.SizeX() == 512 && set.m_views[2].m_atlas_rect.SizeX() == 512);

			// A light's own shadow layout replaces the scene's cascade count, resolution, distance, and fade
			auto sky = sun;
			sky.m_direction = v4(0, 0, -1, 0);
			sky.m_shadow_cascades = 1;
			sky.m_shadow_resolution = 256;
			sky.m_shadow_distance = 40.0f;
			sky.m_shadow_fade_start = 15.0f;
			Light lights[] = { sun, sky };
			BuildShadowViews(lights, bounds, camera, settings, set);
			PR_EXPECT(All(set.m_light_views[0] == iv2(0, 3)));
			PR_EXPECT(All(set.m_light_views[1] == iv2(3, 1)));
			PR_EXPECT(set.m_views[3].m_atlas_rect.SizeX() == 256);
			PR_EXPECT(FEql(set.m_views[3].m_fade_depth, v2(15.0f, 40.0f)));

			// Without a fade start, the shadows fade over the last 10% of the light's shadow distance
			lights[1].m_shadow_fade_start = 0.0f;
			BuildShadowViews(lights, bounds, camera, settings, set);
			PR_EXPECT(FEql(set.m_views[3].m_fade_depth, v2(36.0f, 40.0f)));
		}

		// Cascade projections are stable under sub-texel camera moves. Snapping keeps the shadow texel grid fixed in world space,
		// so a world point maps to the same fractional texel position after the camera moves by less than a texel.
		{
			Light sun;
			sun.m_direction = Normalise(v4(1, -2, -1, 0));
			sun.m_cast_shadow = 1.0f;
			auto bounds = BBox(v4::Origin(), v4(500, 500, 5, 0));
			ShadowSettings settings;
			settings.m_use_lispsm = false;

			// Texel position of a world point in view 'v'
			auto texel_of = [](ShadowView const& v, v4 ws)
			{
				auto ss = v.m_w2s * ws;
				return v2((0.5f + 0.5f * ss.x) * v.m_atlas_rect.SizeX(), (0.5f - 0.5f * ss.y) * v.m_atlas_rect.SizeY());
			};

			ShadowViewSet set0, set1;
			auto cam0 = TestCamera(v4(0, -10, 5, 1), 0.1f);
			auto cam1 = cam0;
			cam1.m_c2w.pos += v4(0.0013f, 0.0007f, 0, 0);
			BuildShadowViews({ &sun, 1 }, bounds, cam0, settings, set0);
			BuildShadowViews({ &sun, 1 }, bounds, cam1, settings, set1);
			PR_EXPECT(set0.m_views.size() == set1.m_views.size());
			for (int i = 0; i != isize(set0.m_views); ++i)
			{
				// Texel positions differ by whole texels only
				auto ws = v4(0.37f, 0.21f, 0.5f, 1);
				auto d = texel_of(set1.m_views[i], ws) - texel_of(set0.m_views[i], ws);
				PR_EXPECT(FEqlAbsolute(d.x, std::round(d.x), 0.01f));
				PR_EXPECT(FEqlAbsolute(d.y, std::round(d.y), 0.01f));
			}
		}

		// Point and spot view sizes shrink with the light's screen coverage, in powers of two up to the setting
		{
			Light spot;
			spot.m_type = ELight::Spot;
			spot.m_direction = v4(0, 0, -1, 0);
			spot.m_range = 5.0f;
			spot.m_cast_shadow = 1.0f;
			auto bounds = BBox(v4::Origin(), v4(1, 1, 1, 0));
			ShadowSettings settings;
			ShadowViewSet set;

			// Near the camera, the light covers the screen and gets the largest size
			spot.m_position = v4(0, 0, 3, 1);
			BuildShadowViews({ &spot, 1 }, bounds, TestCamera(v4(0, 0, 5, 1), 0.1f), settings, set);
			PR_EXPECT(set.m_views[0].m_atlas_rect.SizeX() == 1024);

			// Far from the camera, the light covers a few pixels and gets a small power-of-two size
			BuildShadowViews({ &spot, 1 }, bounds, TestCamera(v4(0, 0, 2000, 1), 0.1f), settings, set);
			auto size = set.m_views[0].m_atlas_rect.SizeX();
			PR_EXPECT(size < 1024 && std::has_single_bit(static_cast<uint32_t>(size)));
		}

		// The view cache reports regions as dirty only when their content changes
		{
			// Two views of one light with distinct faces. 'transform' tags each view's transform, and is also used as its view hash.
			ShadowViewCache cache;
			IRect rects[] = { IRect(0, 0, 512, 512), IRect(512, 0, 1024, 512) };
			uint64_t transform[] = { 10, 20 };
			uint64_t hashes[] = { 1, 2 };
			ShadowView out[2];
			auto Update = [&](IRect const (&regions)[2], uint32_t deferred, bool enabled)
			{
				// Build this frame's views, then let the cache replace the deferred ones
				for (int i = 0; i != 2; ++i)
				{
					auto tag = static_cast<float>(transform[i]);
					out[i] = ShadowView{ .m_w2s = m4x4(v4(1, 0, 0, 0), v4(0, 1, 0, 0), v4(0, 0, 1, 0), v4(tag, 0, 0, 1)), .m_atlas_rect = regions[i], .m_light_index = 0, .m_face = i };
				}
				return cache.Update(out, transform, hashes, deferred, enabled);
			};
			auto TransformOf = [&](int i)
			{
				return static_cast<uint64_t>(out[i].m_w2s.w.x);
			};
			PR_EXPECT(Update(rects, 0, true) == 0b11);
			PR_EXPECT(Update(rects, 0, true) == 0b00);

			// Changed content in one region
			hashes[1] = 3;
			PR_EXPECT(Update(rects, 0, true) == 0b10);

			// Deferred content changes stay pending until the view is rendered
			hashes[1] = 4;
			PR_EXPECT(Update(rects, 0b10, true) == 0b00);
			PR_EXPECT(Update(rects, 0b10, true) == 0b00);
			PR_EXPECT(Update(rects, 0, true) == 0b10);
			PR_EXPECT(Update(rects, 0, true) == 0b00);

			// A deferred view whose transform changes keeps the view its region was rendered with, until it is rendered
			transform[1] = 21;
			PR_EXPECT(Update(rects, 0b10, true) == 0b00);
			PR_EXPECT(TransformOf(1) == 20);
			PR_EXPECT(Update(rects, 0, true) == 0b10);
			PR_EXPECT(TransformOf(1) == 21);
			PR_EXPECT(Update(rects, 0, true) == 0b00);

			// Deferred views without content for their light and face in their region are rendered with their own transform, so they never lose their shadows
			IRect swapped[] = { rects[1], rects[0] };
			PR_EXPECT(Update(swapped, 0b11, true) == 0b11);
			PR_EXPECT(TransformOf(0) == 10 && TransformOf(1) == 21);
			PR_EXPECT(Update(swapped, 0b11, true) == 0b00);
			PR_EXPECT(Update(swapped, 0, true) == 0b00);

			// Disabled caching and invalidation make every region dirty, even when deferred
			PR_EXPECT(Update(swapped, 0b11, false) == 0b11);
			cache.Invalidate();
			PR_EXPECT(Update(swapped, 0, true) == 0b11);
			PR_EXPECT(Update(swapped, 0, true) == 0b00);
		}
	}
}
#endif
