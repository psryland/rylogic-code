//*********************************************
// View 3d
//  Copyright (c) Rylogic Ltd 2022
//*********************************************
#include "pr/view3d-12/lighting/shadow_view.h"

namespace pr::rdr12
{
	// Reset to no views for 'light_count' lights
	void ShadowViewSet::reset(int light_count)
	{
		// Every light starts without shadows
		m_views.resize(0);
		m_light_views.resize(0);
		m_light_views.resize(light_count, iv2(-1, 0));
	}

	// The smallest shadow view size used for point and spot lights that cover little of the screen (in pixels)
	static constexpr int MinShadowViewSize = 64;

	// The fraction of the shadow distance, at its far end, over which directional shadows fade out
	static constexpr float ShadowFadeFraction = 0.1f;

	// A shadow view before its atlas region is known
	struct ShadowViewRequest
	{
		m4x4  m_w2s;        // Final world to clip transform, or the light orientation for a texel-snapped orthographic view
		v4    m_centre;     // Orthographic views: centre of the sphere that the view covers
		float m_radius;     // Orthographic views: radius of the sphere that the view covers
		float m_depth_min;  // Orthographic views: signed distance along the light direction from 'm_centre' to the near plane (<= -m_radius)
		float m_depth_max;  // Orthographic views: signed distance along the light direction from 'm_centre' to the far plane (>= m_radius)
		float m_bias_scale; // Spot and point views: world width of the view per world unit from the light
		v2    m_fade_depth; // Distances from the camera (start, end) over which the shadow fades to fully lit. An end of zero means no fade
		int   m_size;        // Requested width and height (in pixels)
		bool  m_snap_to_texels; // Fit and snap an orthographic projection after the atlas region size is known
	};

	// Return the height (in pixels) that a sphere at 'centre' with 'radius' covers on screen. Returns the largest float if unknown or if the camera is inside the sphere.
	static float ScreenFootprint(ShadowCamera const& camera, v4 centre, float radius)
	{
		// Perspective views shrink with distance from the camera. Orthographic views do not.
		auto dist = Length(centre - camera.m_c2w.pos);
		if (camera.m_viewport_height <= 0 || (!camera.m_orthographic && dist <= radius))
			return std::numeric_limits<float>::max();

		return camera.m_viewport_height * 2 * radius / camera.ViewSizeAt(dist).y;
	}

	// Fit a LiSPSM projection to the camera slice, retaining the request's full caster depth range.
	static void WarpDirectionalView(ShadowViewRequest& req, ShadowCamera const& camera, v4 x, float sin_gamma, float zn, float zf)
	{
		// Put the warp along the camera's forward direction projected across the light rays. The light still looks down local -Z.
		auto z = req.m_w2s.z;
		auto y = Cross(z, x);
		auto l2w = m4x4{x, y, z, req.m_centre};
		auto w2l = InvertOrthonormal(l2w);

		// Bound the eight receiver corners across the light rays. A caster anywhere along a covered ray has the same X, Y and W.
		auto corners = std::array<v4, 8>{};
		auto bounds = BBox::Reset();
		auto corner = 0;
		for (auto dist : {zn, zf})
		{
			// Each end of the slice is a camera-aligned rectangle.
			auto half = 0.5f * camera.ViewSizeAt(dist);
			auto centre = w2l * (camera.m_c2w.pos - dist * camera.m_c2w.z);
			auto dx = half.x * (w2l * camera.m_c2w.x);
			auto dy = half.y * (w2l * camera.m_c2w.y);
			corners[corner++] = centre - dx - dy;
			corners[corner++] = centre + dx - dy;
			corners[corner++] = centre - dx + dy;
			corners[corner++] = centre + dx + dy;
		}
		for (auto pt : corners)
			Grow(bounds, pt);

		// Start Y at the near edge of the light-space rectangle, so W is at least one throughout it.
		// The LiSPSM near distance (Wimmer et al., EGSR 2004) grows toward infinity as the light and view axes align.
		auto height = bounds.SizeY();
		auto near_y = bounds.Lower().y;
		auto inv_near = sin_gamma / (zn + std::sqrt(zn * zf));
		auto far_w = 1 + height * inv_near;
		l2w.pos += near_y * y;

		// Fit X after the divide: the extrema of X/W on a convex slice with positive W occur at its corners.
		auto xmin = std::numeric_limits<float>::max();
		auto xmax = -xmin;
		for (auto pt : corners)
		{
			// Distant corners may need less atlas width than corners closer to the camera.
			auto warped_x = pt.x / (1 + (pt.y - near_y) * inv_near);
			xmin = std::min(xmin, warped_x);
			xmax = std::max(xmax, warped_x);
		}

		// Divide by W = 1 + Y / near, then fit X and Y to [-1,1]. Light depth is -Z / W; its range can only shrink
		// since the original depth interval contains zero. Subtract the near depth after the divide to get D3D depth [0,1].
		auto width = xmax - xmin;
		auto x_offset = -(xmax + xmin) / width;
		auto inv_depth_range = 1.0f / (req.m_depth_max - req.m_depth_min);
		auto depth_offset = -req.m_depth_min * inv_depth_range;
		auto warp = m4x4{
			v4(2 / width, 0, 0, 0),
			v4(x_offset * inv_near, 2 * far_w / height - inv_near, depth_offset * inv_near, inv_near),
			v4(0, 0, -inv_depth_range, 0),
			v4(x_offset, -1, depth_offset, 1),
		};
		req.m_w2s = warp * InvertOrthonormal(l2w);
		req.m_snap_to_texels = false;
	}

	// Add the cascade views for a directional light. Views are left empty when no casters are within the shadow distance.
	// 'centre' and 'radius' describe the bounding sphere of the casters.
	static void DirectionalViews(Light const& light, v4 centre, float radius, ShadowCamera const& camera, ShadowSettings const& settings, pr::vector<ShadowViewRequest, 6>& views)
	{
		// The light orientation is fixed by its direction only, so that snapping to texels in light space is stable while the camera moves
		auto dir = Normalise(light.m_direction);
		auto rot = m4x4::LookAt(v4::Origin(), v4::Origin() + dir, Perpendicular(dir, v4::YAxis()));

		// Shadows are only needed over the range of view depths that contain casters, limited by the shadow distance
		auto cam_pos = camera.m_c2w.pos;
		auto cam_fwd = -camera.m_c2w.z;
		auto depth = Dot(centre - cam_pos, cam_fwd);
		auto zn = std::max(camera.m_near, depth - radius);
		auto zf = std::min(camera.m_far, depth + radius);

		// A shadow distance that cuts off the casters ends the shadows with a fade, so that the edge of the last cascade is not visible.
		// The light's own shadow layout, where given, replaces the scene settings.
		auto shadow_distance = light.m_shadow_distance > 0 ? light.m_shadow_distance : settings.m_shadow_distance;
		auto fade = v2::Zero();
		if (shadow_distance > 0 && shadow_distance < zf)
		{
			zf = shadow_distance;
			auto fade_start = light.m_shadow_fade_start > 0 ? std::min(light.m_shadow_fade_start, zf) : zf * (1.0f - ShadowFadeFraction);
			fade = v2(fade_start, zf);
		}
		if (zf <= zn)
			return;

		// A perspective camera needs variation only across the light rays. Along parallel axes there is no such direction.
		auto warp_x = Cross(cam_fwd, rot.z);
		auto sin_gamma = Length(warp_x);
		auto warp_enabled = settings.m_use_lispsm && !camera.m_orthographic && sin_gamma > std::numeric_limits<float>::epsilon();

		// Split the depth range into cascades. Each cascade covers the bounding sphere of its slice of the camera view.
		auto count = std::clamp(light.m_shadow_cascades > 0 ? light.m_shadow_cascades : settings.m_cascade_count, 1, MaxShadowCascades);
		float splits[MaxShadowCascades + 1];
		count = ShadowCascadeSplits(zn, zf, count, std::clamp(settings.m_cascade_split_blend, 0.0f, 1.0f), settings.m_first_cascade_distance, { &splits[0], s_cast<size_t>(count + 1) });

		// The first cascade has the scene's directional resolution and the others may use a lower one. A light with its own resolution uses it for every cascade.
		auto cascade_size = [&](int cascade)
		{
			if (light.m_shadow_resolution > 0)
				return light.m_shadow_resolution;

			return cascade != 0 && settings.m_far_cascade_resolution > 0 ? settings.m_far_cascade_resolution : settings.m_directional_resolution;
		};

		// Add a view of the sphere ('view_centre', 'view_radius'). Receivers and casters outside a view's depth range are clamped to its near
		// or far plane, where they can no longer be ordered. The depth range therefore covers all casters as well as the view's sphere,
		// so a clamped receiver is always in front of, or behind, every caster on its light ray.
		auto add_view = [&](v4 view_centre, float view_radius, int cascade, float s0, float s1)
		{
			// Start with the standard view so only the projection changes when the warp is active.
			auto d = Dot(centre - view_centre, dir);
			auto req = ShadowViewRequest{
				.m_w2s = rot,
				.m_centre = view_centre,
				.m_radius = view_radius,
				.m_depth_min = std::min(-view_radius, d - radius),
				.m_depth_max = std::max(view_radius, d + radius),
				.m_fade_depth = fade,
				.m_size = cascade_size(cascade),
				.m_snap_to_texels = true,
			};
			if (warp_enabled)
				WarpDirectionalView(req, camera, warp_x / sin_gamma, sin_gamma, s0, s1);

			views.push_back(req);
		};
		for (int c = 0; c != count; ++c)
		{
			// The slice is a truncated pyramid with half-diagonals 'h0' and 'h1' at its ends. Place the sphere centre on the view axis
			// where it is equally far from the near and far corners, or at the far end if the far corners are always further.
			// The radius depends only on the slice depths and field of view, so it does not change as the camera rotates.
			// Warped neighbours share half of each adjacent slice so their filter-safe interiors overlap before the finer view ends.
			auto s0 = warp_enabled && c != 0 ? 0.5f * (splits[c - 1] + splits[c]) : splits[c];
			auto s1 = warp_enabled && c + 1 != count ? 0.5f * (splits[c + 1] + splits[c + 2]) : splits[c + 1];
			auto h0 = Length(camera.ViewSizeAt(s0) * 0.5f);
			auto h1 = Length(camera.ViewSizeAt(s1) * 0.5f);
			auto t = std::clamp((s1 * s1 - s0 * s0 + h1 * h1 - h0 * h0) / (2 * (s1 - s0)), s0, s1);
			auto r = std::sqrt(std::max(Sqr(t - s0) + Sqr(h0), Sqr(s1 - t) + Sqr(h1)));

			// Round the radius up to a quarter power of two. The texel size then only changes when the split distances change by a large amount.
			r = std::exp2(std::ceil(std::log2(r) * 4) / 4);

			// A cascade that would cover all of the casters is replaced by one fitted to the casters. Further cascades are not needed.
			if (r >= radius)
			{
				add_view(centre, radius, c, s0, zf);
				break;
			}
			add_view(cam_pos + t * cam_fwd, r, c, s0, s1);
		}
	}

	// Return the transform for an orthographic view of the sphere described by 'req', rendered into a region 'size' pixels wide
	static m4x4 OrthographicViewTransform(ShadowViewRequest const& req, int size)
	{
		// Move the sphere centre, in light space, to a whole multiple of the texel size. The view's texel grid is then fixed in world space,
		// so shadow edges do not shimmer when the camera moves. The half-width is a whole number of texels because 'size' is even.
		auto const& rot = req.m_w2s;
		auto texel = 2 * req.m_radius / size;
		auto ls_centre = InvertOrthonormal(rot) * req.m_centre;
		ls_centre.x = std::floor(ls_centre.x / texel + 0.5f) * texel;
		ls_centre.y = std::floor(ls_centre.y / texel + 0.5f) * texel;

		// Look along the light direction from the near plane. The rotation's z axis points back toward the light.
		auto l2w = rot;
		l2w.pos = rot * ls_centre - req.m_depth_min * rot.z;
		auto proj = m4x4::ProjectionOrthographic(2 * req.m_radius, 2 * req.m_radius, 0.0f, req.m_depth_max - req.m_depth_min, true);
		return proj * InvertOrthonormal(l2w);
	}

	// Redistribute texels within a point light's existing cube face without changing which world rays it covers.
	// Return no transform when the camera direction or tile size does not allow a warp.
	static std::optional<m4x4> WarpPointView(ShadowViewRequest const& req, ShadowCamera const& camera, v4 light_position, int size, int filter_size)
	{
		// The camera's direction as seen from the light identifies the side of this face that needs more texels.
		// Limit the W variation to [0.5,1.5] across the face, and let it vanish as the camera reaches the light.
		auto to_camera = req.m_w2s * (camera.m_c2w.pos - light_position);
		auto angular_xy = 0.5f * req.m_bias_scale * to_camera.xy;
		auto skew = -0.5f * angular_xy / (std::abs(angular_xy.x) + std::abs(angular_xy.y) + std::abs(to_camera.w) + camera.m_near);

		// Allow the same filter margin as the atlas sampler, even if the packer shrank this face.
		auto inset = 1.0f - (filter_size + 2.0f) / size;
		if (inset <= 0 || All(skew == v2::Zero()))
			return std::nullopt;

		// Fit the whole face after perspective division. Side and corner rays still land inside the filter-safe region.
		auto lo = v2(std::numeric_limits<float>::max());
		auto hi = -lo;
		for (auto y : {-1.0f, 1.0f})
		{
			// With W positive across the square, the warped bounds are attained at the corners.
			for (auto x : {-1.0f, 1.0f})
			{
				// The divide is constant along each ray from the light.
				auto xy = v2(x, y);
				auto warped = xy / (1 + Dot(xy, skew));
				lo = Min(lo, warped);
				hi = Max(hi, warped);
			}
		}

		// Preserve the near plane and depth order by scaling the old depth numerator by the minimum W multiplier.
		// This can extend the far plane off-axis, but never drops casters at the original far distance.
		auto scale = (2 * inset) / (hi - lo);
		auto offset = -0.5f * (hi + lo) * scale;
		auto min_w = 1 - std::abs(skew.x) - std::abs(skew.y);
		auto warp = m4x4{
			v4(scale.x + offset.x * skew.x, offset.y * skew.x, 0, skew.x),
			v4(offset.x * skew.y, scale.y + offset.y * skew.y, 0, skew.y),
			v4(0, 0, min_w, 0),
			v4(offset.x, offset.y, 0, 1),
		};
		return warp * req.m_w2s;
	}

	// Choose the shadow views for 'lights' and pack them into the atlas
	void BuildShadowViews(std::span<Light const> lights, BBox const& caster_bounds, ShadowCamera const& camera, ShadowSettings const& settings, ShadowViewSet& out, bool conservative_raster_supported)
	{
		// Start with no atlas allocations; there is nothing to fit without eligible casters or lights.
		pr::vector<ShadowViewRequest, MaxShadowViews, true> requests;
		out.reset(isize(lights));
		if (settings.m_max_shadow_lights <= 0 || !caster_bounds.valid())
			return;

		// Views are fitted to the bounding sphere of the casters. Keep the radius non-zero so projections stay valid.
		auto centre = caster_bounds.Centre();
		auto radius = std::max(Length(caster_bounds.Radius()), 0.001f);

		// Choose views for the shadow-casting lights in order until a limit is reached
		auto light_count = 0;
		for (int i = 0; i != isize(lights) && light_count != settings.m_max_shadow_lights; ++i)
		{
			auto const& light = lights[i];
			if (!light.CastsShadow())
				continue;

			// Point and spot lights that cannot reach any caster do not need shadows
			auto dist = light.m_type == ELight::Directional ? 0.0f : Length(centre - light.m_position);
			if (light.m_type != ELight::Directional && dist - radius >= light.m_range)
				continue;

			// Create the views for this light
			pr::vector<ShadowViewRequest, 6> views;
			switch (light.m_type)
			{
				case ELight::Directional:
				{
					// Cascades along the camera view
					DirectionalViews(light, centre, radius, camera, settings, views);
					break;
				}
				case ELight::Spot:
				{
					// A perspective view covering the spot cone, sized by the light's screen coverage.
					// The cone is widened slightly so filtering near the edge stays inside the view.
					auto dir = Normalise(light.m_direction);
					auto zf = std::min(light.m_range, dist + radius);
					auto zn = zf * 0.01f;
					auto size = std::clamp(s_cast<int>(std::min(ScreenFootprint(camera, light.m_position, zf), 1e6f)), MinShadowViewSize, settings.m_spot_resolution);
					auto tan_half = std::tan(std::min(light.m_outer_angle, math::DegreesToRadians(170.0f)) * 0.5f) * (1.0f + 8.0f / size);
					auto l2w = m4x4::LookAt(light.m_position, light.m_position + dir, Perpendicular(dir, v4::YAxis()));
					auto proj = m4x4::ProjectionPerspective(2 * zn * tan_half, 2 * zn * tan_half, zn, zf, true);
					views.push_back({ .m_w2s = proj * InvertOrthonormal(l2w), .m_bias_scale = 2 * tan_half, .m_size = size });
					break;
				}
				case ELight::Point:
				{
					// Six 90 degree perspective views, one per cube face, sized by the light's screen coverage.
					// Faces are widened slightly so filtering at face edges stays inside the view.
					static v4 const face_dir[] = { v4::XAxis(), -v4::XAxis(), v4::YAxis(), -v4::YAxis(), v4::ZAxis(), -v4::ZAxis() };
					static v4 const face_up[] = { v4::YAxis(), v4::YAxis(), v4::ZAxis(), v4::ZAxis(), v4::YAxis(), v4::YAxis() };
					auto zf = std::min(light.m_range, dist + radius);
					auto zn = zf * 0.01f;
					auto size = std::clamp(s_cast<int>(std::min(ScreenFootprint(camera, light.m_position, zf), 1e6f)), MinShadowViewSize, settings.m_point_resolution);
					auto tan_half = 1.0f + 8.0f / size;
					auto proj = m4x4::ProjectionPerspective(2 * zn * tan_half, 2 * zn * tan_half, zn, zf, true);
					for (int f = 0; f != 6; ++f)
					{
						// Each face looks along its axis from the light position
						auto l2w = m4x4::LookAt(light.m_position, light.m_position + face_dir[f], face_up[f]);
						views.push_back({ .m_w2s = proj * InvertOrthonormal(l2w), .m_bias_scale = 2 * tan_half, .m_size = size });
					}
					break;
				}
				default:
				{
					throw std::runtime_error("Unsupported light type");
				}
			}

			// Lights without views, or whose views do not fit in the frame's view limit, have no shadows
			if (views.empty() || isize(requests) + isize(views) > MaxShadowViews)
				continue;

			out.m_light_views[i] = iv2(isize(requests), isize(views));
			requests.insert(requests.end(), views.begin(), views.end());
			++light_count;
		}

		// Assign atlas regions for the views. Regions may be smaller than requested when the atlas is full.
		int sizes[MaxShadowViews];
		IRect rects[MaxShadowViews];
		for (int i = 0; i != isize(requests); ++i)
			sizes[i] = requests[i].m_size;

		PackShadowAtlas({ &sizes[0], requests.size() }, settings.m_atlas_size, { &rects[0], requests.size() });

		// Finish each projection using its actual atlas region size, which also determines the normal bias.
		for (int i = 0; i != isize(lights); ++i)
		{
			auto first = out.m_light_views[i].x;
			auto count = out.m_light_views[i].y;
			for (int v = first; v != first + count; ++v)
			{
				// Only warp a point face if its rasterizer can cover triangles that fall between texel centres.
				auto const& req = requests[v];
				auto size = rects[v].SizeX();
				auto warped_directional = lights[i].m_type == ELight::Directional && !req.m_snap_to_texels;
				auto w2s = req.m_snap_to_texels ? OrthographicViewTransform(req, size) : req.m_w2s;
				auto warped = std::optional<m4x4>{};
				if (conservative_raster_supported && settings.m_use_lispsm && !camera.m_orthographic && lights[i].m_type == ELight::Point)
					warped = WarpPointView(req, camera, lights[i].m_position, size, settings.m_filter_size);

				// Leave room for filtering using the packed tile size. The fitted receiver slices supply the depth overlap.
				auto scale = 1.0f;
				auto filter_safe = 1.0f - (settings.m_filter_size + 2.0f) / size;
				if (warped_directional && count > 1 && filter_safe > 0)
				{
					// Pad across the warp for corner coverage, but keep its depth-axis endpoints at the filter-safe border.
					// Shrinking that numerator further can move its far-depth asymptote inside the border and prevent a finite handoff.
					scale = 0.8f * filter_safe;
					for (auto& col : w2s.arr)
					{
						// Scale the homogeneous X and Y numerators, including their offsets.
						col.x *= scale;
						col.y *= filter_safe;
					}
				}

				// Directional views measure their texel size in the shader, because a warped view's texels vary across it.
				// Spot and point views give the offset per world unit from the light, which their texels grow with.
				auto normal_bias = [&]
				{
					switch (lights[i].m_type)
					{
						case ELight::Directional:
						{
							return settings.m_normal_bias;
						}
						case ELight::Point:
						case ELight::Spot:
						{
							return req.m_bias_scale * settings.m_normal_bias / size;
						}
						default:
						{
							throw std::runtime_error("Unknown light type");
						}
					}
				};

				// Preserve cube face selection and depth clipping, regardless of the raster coverage rule.
				out.m_views.push_back(ShadowView{
					.m_w2s = warped.value_or(w2s),
					.m_ws_origin = camera.m_c2w.pos,
					.m_atlas_rect = rects[v],
					.m_normal_bias = normal_bias(),
					.m_fade_depth = req.m_fade_depth,
					.m_light_index = i,
					.m_face = v - first,
					.m_clamp_depth = lights[i].m_type == ELight::Directional,
					.m_conservative_raster = warped.has_value(),
					.m_warped_directional = warped_directional,
				});
			}
		}
	}

	// Return the distances from the camera to the cascade boundaries for at most 'count' cascades over [zn, zf]
	int ShadowCascadeSplits(float zn, float zf, int count, float blend, float first, std::span<float> out)
	{
		// A fixed first cascade ends at 'first'. One cascade covers the whole range when 'first' reaches 'zf'. Otherwise the remaining
		// cascades are spread over the rest of the range.
		pr_assert(zn > 0 && zf > zn && count >= 1 && first >= 0 && isize(out) >= count + 1);
		if (first > zn && count > 1)
		{
			out[0] = zn;
			if (first >= zf)
			{
				out[1] = zf;
				return 1;
			}
			return 1 + ShadowCascadeSplits(first, zf, count - 1, blend, 0.0f, out.subspan(1));
		}

		// Even spacing gives the same depth range to each cascade. Logarithmic spacing gives each cascade the same ratio of far to near
		// distance, which keeps shadow texels a similar size on screen but can make the first cascade very short.
		out[0] = zn;
		for (int i = 1; i != count; ++i)
		{
			auto f = s_cast<float>(i) / count;
			auto even = zn + (zf - zn) * f;
			auto logarithmic = zn * std::pow(zf / zn, f);
			out[i] = Lerp(even, logarithmic, blend);
		}
		out[count] = zf;
		return count;
	}

	// Assign square atlas regions for views with the requested sizes
	void PackShadowAtlas(std::span<int const> requested_sizes, int atlas_size, std::span<IRect> out)
	{
		// Views are square with power-of-two sizes. Placing them in order of decreasing size at consecutive positions along a Z-order
		// curve (a curve that visits the quadrants of each square in turn) packs them without gaps, because each view then starts at a
		// position aligned to its own size.
		pr_assert(std::has_single_bit(static_cast<uint32_t>(atlas_size)) && "Atlas size must be a power of two");
		pr_assert(out.size() >= requested_sizes.size());
		auto count = isize(requested_sizes);

		// Round the requests to powers of two that fit in the atlas
		int sizes[MaxShadowViews];
		pr_assert(count <= MaxShadowViews);
		for (int i = 0; i != count; ++i)
			sizes[i] = static_cast<int>(std::bit_floor(static_cast<uint32_t>(std::clamp(requested_sizes[i], 1, atlas_size))));

		// Halve the largest views until the total area fits. Halving all views of the largest size keeps equal requests equal.
		for (;;)
		{
			auto area = int64_t(0);
			auto largest = 0;
			for (int i = 0; i != count; ++i)
			{
				area += int64_t(sizes[i]) * sizes[i];
				largest = std::max(largest, sizes[i]);
			}
			if (area <= int64_t(atlas_size) * atlas_size || largest == 1)
				break;

			for (int i = 0; i != count; ++i)
				sizes[i] = sizes[i] == largest ? largest / 2 : sizes[i];
		}

		// Order the views by decreasing size. Ties keep request order so the result is deterministic.
		int order[MaxShadowViews];
		std::iota(&order[0], &order[0] + count, 0);
		std::stable_sort(&order[0], &order[0] + count, [&](int l, int r) { return sizes[l] > sizes[r]; });

		// Place each view at the next position along the Z-order curve
		auto offset = uint32_t(0);
		for (int i = 0; i != count; ++i)
		{
			// Split the curve position into x (even bits) and y (odd bits)
			auto idx = order[i];
			auto x = 0, y = 0;
			for (int b = 0; b != 16; ++b)
			{
				x |= static_cast<int>((offset >> (2 * b + 0)) & 1) << b;
				y |= static_cast<int>((offset >> (2 * b + 1)) & 1) << b;
			}
			out[idx] = IRect(x, y, x + sizes[idx], y + sizes[idx]);
			offset += static_cast<uint32_t>(sizes[idx]) * static_cast<uint32_t>(sizes[idx]);
		}
	}

	// Return the point light cube face index (+X,-X,+Y,-Y,+Z,-Z) that contains the direction 'light_to_point'
	int ShadowCubeFace(v4 light_to_point)
	{
		// The face is the dominant axis and its sign. Must match 'ShadowCubeFace' in shadow_cast.hlsli.
		auto a = Abs(light_to_point);
		if (a.x >= a.y && a.x >= a.z) return light_to_point.x >= 0 ? 0 : 1;
		if (a.y >= a.z) return light_to_point.y >= 0 ? 2 : 3;
		return light_to_point.z >= 0 ? 4 : 5;
	}

	// Build the volume from the clip space defined by 'w2s'
	ShadowViewVolume::ShadowViewVolume(m4x4 const& w2s, bool near_plane)
		: m_planes()
		, m_scales()
		, m_plane_count(near_plane ? 6 : 5)
	{
		// The clip volume planes come from the rows of 'w2s': -w <= x <= w, -w <= y <= w, 0 <= z <= w. The near plane (0 <= z) is last so it can be skipped.
		auto rows = Transpose(w2s);
		m_planes[0] = rows.w + rows.x;
		m_planes[1] = rows.w - rows.x;
		m_planes[2] = rows.w + rows.y;
		m_planes[3] = rows.w - rows.y;
		m_planes[4] = rows.w - rows.z;
		m_planes[5] = rows.z;

		// The GPU compares clip coordinates that it computes separately, so large rows can cancel in a plane (e.g. the perspective far plane)
		// while each clip coordinate still carries the rounding error of its own magnitude. Keep the row magnitudes to bound that error.
		auto const w = Abs(rows.w), x = Abs(rows.x), y = Abs(rows.y), z = Abs(rows.z);
		m_scales[0] = w + x;
		m_scales[1] = w + x;
		m_scales[2] = w + y;
		m_scales[3] = w + y;
		m_scales[4] = w + z;
		m_scales[5] = z;
	}

	// True if the world space box 'bbox' may be visible in the volume
	bool ShadowViewVolume::Sees(BBox const& bbox) const
	{
		// Test using the box corners
		return Sees(bbox.Lower(), bbox.Upper());
	}

	// Test a mesh in its displayed placement, retaining it when its world bounds are unknown.
	bool ShadowViewVolume::Sees(BBox const& mesh, m4x4 const& m2root, m4x4 const& o2w) const
	{
		// An infinite radius is valid for a box but cannot be transformed through zero scale components.
		if (!mesh.valid() || !IsFinite(mesh.Radius()) || !IsAffine(m2root) || !IsAffine(o2w))
			return true;

		// Compose before enclosing the mesh so opposing rotations do not inflate the box twice.
		auto const m2w = o2w * m2root;
		auto world = m2w * mesh;
		if (!world.valid() || !IsFinite(world.Radius()))
			return true;

		// A vertex shader places vertices with float arithmetic in stages: mesh to object, then object to world or directly to screen. Large terms
		// that cancel between stages, or between the world and the camera, are rounded at each stage, so the displayed position can differ from
		// this box by a few units in the last place of the largest intermediate value. Bound those values per axis using absolute transforms, pad
		// the box by that amount, and let the plane test allow the same relative error, so rounding can only keep a draw, never reject a visible one.
		auto const rounding = 16 * std::numeric_limits<float>::epsilon();
		auto const in_object = Abs(m2root.pos).w0() + (m2root * BBox{ v4::Origin(), Abs(mesh.m_centre).w0() + mesh.m_radius }).m_radius;
		auto const in_world = Abs(o2w.pos).w0() + (o2w * BBox{ v4::Origin(), in_object }).m_radius;
		auto const pad = rounding * in_world;
		return Sees(world.Lower() - pad, world.Upper() + pad, rounding);
	}

	// True if the world space box with corners 'lower' and 'upper' may be visible in the volume
	bool ShadowViewVolume::Sees(v4 lower, v4 upper, float rounding) const
	{
		// The box is outside if its corner furthest along a plane normal is behind that plane.
		// Scalar arithmetic keeps this test cheap in unoptimised builds, where it runs for every element and view.
		for (int i = 0; i != m_plane_count; ++i)
		{
			// Test the box corner that is furthest in the direction of the plane normal
			auto const& p = m_planes[i];
			auto const x = p.x * (p.x >= 0 ? upper.x : lower.x);
			auto const y = p.y * (p.y >= 0 ? upper.y : lower.y);
			auto const z = p.z * (p.z >= 0 ? upper.z : lower.z);
			// Keep the box unless the distance is strictly negative. NaN distances (zero coefficients times infinite bounds) are retained.
			auto d = p.w + x + y + z;
			if (!(d < 0))
				continue;

			// Only reject when the distance is larger than the rounding error of the clip coordinates it compares, for any point in the box.
			if (rounding == 0)
				return false;

			auto const& s = m_scales[i];
			auto const slack = s.w
				+ s.x * std::max(std::abs(lower.x), std::abs(upper.x))
				+ s.y * std::max(std::abs(lower.y), std::abs(upper.y))
				+ s.z * std::max(std::abs(lower.z), std::abs(upper.z));
			if (d < -rounding * slack)
				return false;
		}
		return true;
	}

	// Return a bit mask of the views whose atlas region does not already hold the same content, then record the new content
	uint32_t ShadowViewCache::Update(std::span<ShadowView> views, std::span<uint64_t const> view_hashes, std::span<uint64_t const> content_hashes, uint32_t deferred, bool enabled)
	{
		// A view is clean if the same region held the same view and content at the end of the last frame. Regions of one frame never overlap,
		// so a matching entry means nothing has drawn over that region since.
		pr_assert(views.size() == view_hashes.size() && views.size() == content_hashes.size() && isize(views) <= MaxShadowViews);
		pr::vector<Entry, MaxShadowViews, true> entries;
		auto dirty = uint32_t(0);
		for (int i = 0; i != isize(views); ++i)
		{
			// Find the record of this view's region from the last frame
			auto& view = views[i];
			auto const SameRegion = [&](Entry const& e)
			{
				return All(e.m_view.m_atlas_rect.m_min == view.m_atlas_rect.m_min) && All(e.m_view.m_atlas_rect.m_max == view.m_atlas_rect.m_max);
			};

			// A deferred view keeps whatever its region holds for the same light and face, even if rendered with an older transform. The view is replaced
			// by the one that matches that content. Without such content, for example after the atlas layout changes, the view is rendered now like any
			// other view. Leaving it empty would remove its shadows for a frame, which shows as a flash of light.
			if (enabled && (deferred & (1U << i)) != 0)
			{
				auto iter = std::find_if(m_entries.begin(), m_entries.end(), [&](Entry const& e)
				{
					return SameRegion(e) && e.m_view.m_light_index == view.m_light_index && e.m_view.m_face == view.m_face;
				});
				if (iter != m_entries.end())
				{
					view = iter->m_view;
					entries.push_back(*iter);
					continue;
				}
			}

			// Other views are rendered unless their region holds the same view and content
			auto iter = std::find_if(m_entries.begin(), m_entries.end(), [&](Entry const& e)
			{
				return SameRegion(e) && e.m_view_hash == view_hashes[i] && e.m_content_hash == content_hashes[i];
			});
			if (!enabled || iter == m_entries.end())
				dirty |= 1U << i;

			entries.push_back(Entry{ .m_view = view, .m_view_hash = view_hashes[i], .m_content_hash = content_hashes[i] });
		}

		// Record the content of the atlas after this frame's views are rendered
		m_entries = entries;
		return dirty;
	}

	// Forget all atlas content, so every view is rendered next frame
	void ShadowViewCache::Invalidate()
	{
		m_entries.resize(0);
	}
}
