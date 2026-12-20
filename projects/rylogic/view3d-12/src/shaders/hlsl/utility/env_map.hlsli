//***********************************************
// View 3d
//  Copyright (c) Rylogic Ltd 2010
//***********************************************
#ifndef PR_VIEW3D_SHADER_ENV_MAP_HLSLI
#define PR_VIEW3D_SHADER_ENV_MAP_HLSLI
#include "view3d-12/src/shaders/hlsl/types.hlsli"

// Parallax correction finds where a reflected ray meets the captured scene by marching along the ray and comparing each point's distance from the
// capture centre with the distance the map stores in that direction. A cube map lookup by direction alone treats the environment as infinitely
// distant, so nearby objects appear shifted in reflections. Only geometry inside the parallax bounds is marched; anything the ray reaches beyond
// them, such as the sky, is treated as infinitely distant. See 'EnvMapDirections'.

// The most coarse march samples one pixel takes. The pixels of a 2x2 quad test different positions, so the quad tests four times as many.
static const int EnvMapMarchMaxLaneSteps = 8;

// The most coarse march samples one pixel takes in this shader, at most 'EnvMapMarchMaxLaneSteps'. Pixel-shader variants whose reflections are
// blurred or broken up may lower it before shading to save time, at the cost of missing thin surfaces in the reflection.
static int g_env_map_max_lane_steps = EnvMapMarchMaxLaneSteps;

// The most halving steps used to refine a hit
static const int EnvMapMarchMaxRefineSteps = 6;

// The most halving steps used to refine a hit in this shader, at most 'EnvMapMarchMaxRefineSteps'. Pixel-shader variants with blurred or broken
// up reflections may lower it before shading to save time, at the cost of less exact positions of reflected edges.
static int g_env_map_max_refine_steps = EnvMapMarchMaxRefineSteps;

// The most extra samples used to search near the closest approach of a ray whose coarse samples all missed. Each one shrinks the searched
// interval by about 0.618.
static const int EnvMapMarchMaxNearMissSteps = 5;

// True to search near the closest approach of rays whose coarse samples all missed. Pixel-shader variants with blurred or broken up reflections may
// clear it before shading to save time, at the cost of missing thin surfaces that fall between coarse samples.
static bool g_env_map_near_miss_search = true;

// Stored distances at or above this are treated as infinitely distant. Nothing rendered (the far plane) stores exactly 1, but filtering between
// far-plane texels and distant geometry gives values just below it.
static const float EnvMapMaxDistance = 1.0f - 4.0f / 65535.0f;

// The marched part of a reflected ray, parameterised by the angle at which the current map's capture centre sees each point on it.
// Equal steps in this angle move equal distances across the map, so near and far parts of the ray are sampled at the same density on the map.
// The angle is measured from the ray's closest point to the centre, so a ray point at parameter 't' is seen at 'atan((t - t_closest) / height)'.
struct EnvMapRay
{
	float3 pos;       // World-space ray start
	float3 dir;       // Normalised world-space ray direction
	float3 centre;    // World-space capture centre of the current map
	float  t_closest; // Ray parameter of the point closest to 'centre'
	float  height;    // Distance from 'centre' to the ray's closest point, kept above zero
	float  angle0;    // Angle of the start of the marched part
	float  span;      // Angle swept by the marched part. 0 when the ray misses the parallax bounds
	float  scale;     // Scale 'S' of the distances stored in the map's distance cube
	float  lod;       // Mip level that distances are read from
};

// Return the world-space point at fraction 's' of the marched part of 'ray'
float3 EnvMapRayPoint(EnvMapRay ray, float s)
{
	float t = ray.t_closest + ray.height * tan(ray.angle0 + s * ray.span);
	return ray.pos + t * ray.dir;
}

// Return how far the point at fraction 's' of 'ray' is in front of the captured surface seen in the same direction. Positive means the ray has
// not reached the surface yet. Distances are compared in their stored form, 'd / (d + S)', which keeps their order without decoding them.
// 'on_surface' is false when the centre sees nothing in that direction (the sky or the far plane).
float EnvMapRayGap(EnvMapRay ray, float s, out bool on_surface)
{
	// Distances near 1 are the sky or the far plane, which no ray point can be behind
	float3 v = EnvMapRayPoint(ray, s) - ray.centre;
	float d = length(v);
	float a = g_envmap_distance.SampleLevel(g_envmap_sampler, mul(float4(v, 0.0f), g_frame.env_map.w2env).xyz, ray.lod);
	on_surface = a < EnvMapMaxDistance;
	a = on_surface ? a : 1.0f;
	return a - d / (d + ray.scale);
}
float EnvMapRayGap(EnvMapRay ray, float s)
{
	bool on_surface;
	return EnvMapRayGap(ray, s, on_surface);
}

// Return the part [t0, t1] of the ray from 'pos' in normalised direction 'dir' that is inside the box from 'lo' to 'hi'. The part starts no
// earlier than the ray start, and is empty (t0 > t1) when the ray misses the box.
float2 EnvMapClipRay(float3 pos, float3 dir, float3 lo, float3 hi)
{
	// Intersect the ray with each pair of box faces. A tiny replacement for a zero direction component keeps the face distances ordered.
	float3 safe_dir = select(abs(dir) > 1e-12f, dir, 1e-12f);
	float3 ta = (lo - pos) / safe_dir;
	float3 tb = (hi - pos) / safe_dir;
	float3 t_min = min(ta, tb);
	float3 t_max = max(ta, tb);
	return float2(max(max(t_min.x, t_min.y), max(t_min.z, 0.0f)), min(min(t_max.x, t_max.y), t_max.z));
}

// Return the world-space directions from the current and previous maps' capture centres to the environment seen along the ray from 'ws_pos' in
// direction 'ws_dir', and convert them to env-map space for sampling. 'ss_pos' is the pixel position, which places the pixel within its 2x2 quad.
// 'importance' is the weight the reflection will have in the final colour, in [0,1]; weaker reflections take fewer march samples.
// 'lod' is the mip level the reflection will be sampled at; coarser mips need fewer samples to resolve.
// Every pixel of a quad must call this with the same frame constants, because the pixels share their march results.
void EnvMapDirections(float3 ws_pos, float3 ws_dir, float2 ss_pos, float importance, float lod, out float3 dir, out float3 dir_prev)
{
	// Without stored distances or parallax bounds, the environment is infinitely distant, so the ray direction alone selects it.
	// The branch is uniform across the frame.
	float3 n = normalize(ws_dir);
	float3 ws_hit_dir = n;
	float3 ws_hit_dir_prev = n;
	if (g_frame.env_map.centre.w > 0.0f && g_frame.env_map.bounds_min.w > 0.0f)
	{
		// Describe the part of the ray inside the parallax bounds by the angles at which the capture centre sees its ends
		float2 t = EnvMapClipRay(ws_pos, n, g_frame.env_map.bounds_min.xyz, g_frame.env_map.bounds_max.xyz);
		EnvMapRay ray;
		ray.pos = ws_pos;
		ray.dir = n;
		ray.centre = g_frame.env_map.centre.xyz;
		ray.t_closest = -dot(ws_pos - ray.centre, n);
		ray.height = max(length(ws_pos - ray.centre + ray.t_closest * n), 1e-4f);
		ray.angle0 = atan2(t.x - ray.t_closest, ray.height);
		ray.span = t.x < t.y ? atan2(t.y - ray.t_closest, ray.height) - ray.angle0 : 0.0f;
		ray.scale = g_frame.env_map.centre.w;
		ray.lod = lod;

		// Choose the number of coarse samples. Sampling finer than one texel of the sampled mip gains nothing, and weak reflections get a smaller
		// budget. A face texel spans about 2/size radians. The quad uses the largest count of its pixels, so all four sample on the same grid.
		uint face_w, face_h, mips;
		g_envmap_texture.GetDimensions(0, face_w, face_h, mips);
		float texel = 2.0f / face_w * exp2(lod);
		int max_lane_steps = clamp(g_env_map_max_lane_steps, 1, EnvMapMarchMaxLaneSteps);
		int budget = max(1, (int)ceil(max_lane_steps * saturate(importance)));
		int lane_steps = clamp((int)ceil(ray.span / (4.0f * texel)), 1, budget);
		lane_steps = max(max(lane_steps, QuadReadAcrossX(lane_steps)), max(QuadReadAcrossY(lane_steps), QuadReadAcrossDiagonal(lane_steps)));
		lane_steps = clamp(lane_steps, 1, max_lane_steps);

		// March the coarse samples. The quad's pixels interleave their samples, so pixel 'k' tests fractions (4j + k + 1)/N of its own ray, where
		// N is the quad's total sample count. The march stops at the first sample behind the captured surface. Fraction 0 is the reflecting
		// surface itself, which is treated as in front.
		int quad_lane = (int(ss_pos.x) & 1) + 2 * (int(ss_pos.y) & 1);
		float step = 1.0f / (4 * lane_steps);
		float s_own = 2.0f;
		float s_near = 2.0f;
		float gap_near = 1e30f;
		if (ray.span > 0.0f)
		{
			for (int j = 0; j != lane_steps; ++j)
			{
				// Stop at the first sample behind the surface
				float s = (4 * j + quad_lane + 1) * step;
				bool on_surface;
				float gap = EnvMapRayGap(ray, s, on_surface);
				if (gap <= 0.0f)
				{
					s_own = s;
					break;
				}

				// Remember the sample that came closest to a surface, in case the ray passes behind it between samples
				if (on_surface && gap < gap_near)
				{
					s_near = s;
					gap_near = gap;
				}
			}
		}

		// Neighbouring rays are nearly parallel, so the quad's earliest hit fraction is a good guess for each pixel's hit, at four times the
		// resolution of the pixel's own samples. Neighbour values are only hints, so values from inactive or discarded pixels are ignored.
		float s_quad = s_own;
		float s_x = QuadReadAcrossX(s_own);
		float s_y = QuadReadAcrossY(s_own);
		float s_d = QuadReadAcrossDiagonal(s_own);
		s_quad = s_x > 0.0f && s_x < s_quad ? s_x : s_quad;
		s_quad = s_y > 0.0f && s_y < s_quad ? s_y : s_quad;
		s_quad = s_d > 0.0f && s_d < s_quad ? s_d : s_quad;

		// Check the guess on this pixel's own ray to find an interval [lo, hi] whose start is in front of the surface and whose end is behind it.
		// Every pixel sample before 's_own' was in front, which bounds the interval when the guess is wrong.
		float lo = 0.0f;
		float hi = 2.0f;
		if (s_quad <= 1.0f)
		{
			if (s_quad == s_own || EnvMapRayGap(ray, s_quad) <= 0.0f)
			{
				// The guess is behind the surface. Use the interval since the previous quad sample if that sample is in front. Otherwise the surface
				// is earlier still, after this pixel's last sample in front of it.
				float s_prev = s_quad - step;
				if (s_prev <= 0.0f || EnvMapRayGap(ray, s_prev) > 0.0f)
				{
					lo = max(s_prev, 0.0f);
					hi = s_quad;
				}
				else
				{
					int j = (int)floor((s_prev / step - quad_lane - 1) / 4.0f);
					lo = j >= 0 ? (4 * j + quad_lane + 1) * step : 0.0f;
					hi = s_prev;
				}
			}
			else if (s_own <= 1.0f)
			{
				// The guess is in front of the surface, so this pixel's own hit is later
				lo = max(s_quad, s_own - 4.0f * step);
				hi = s_own;
			}
		}

		// A ray can pass behind a thin part of a surface, such as just below the top edge of a wall, entirely between its samples. If no sample
		// found a hit but one came close to a surface, search around it for a point behind that surface. Each step keeps the part of the interval
		// that holds the smaller gap (a golden-section search), and stops at the first point behind the surface. Rays that only saw the sky skip this.
		if (g_env_map_near_miss_search && hi > 1.0f && s_near <= 1.0f)
		{
			// Search between the neighbouring samples of this pixel, which were both in front of the surface
			const float golden = 0.618034f;
			float a = max(s_near - 4.0f * step, 0.0f);
			float b = min(s_near + 4.0f * step, 1.0f);
			float x1 = b - golden * (b - a);
			float x2 = a + golden * (b - a);
			float f1 = EnvMapRayGap(ray, x1);
			float f2 = EnvMapRayGap(ray, x2);
			float s_hit = 2.0f;
			for (int i = 0; i != EnvMapMarchMaxNearMissSteps + 1; ++i)
			{
				// Stop at the first point found behind the surface
				if (f1 <= 0.0f || f2 <= 0.0f)
				{
					s_hit = f1 <= 0.0f ? x1 : x2;
					break;
				}

				// Narrow the interval towards the smaller gap, reusing the inner point that stays inside it
				if (i == EnvMapMarchMaxNearMissSteps)
					break;

				if (f1 < f2)
				{
					b = x2;
					x2 = x1;
					f2 = f1;
					x1 = b - golden * (b - a);
					f1 = EnvMapRayGap(ray, x1);
				}
				else
				{
					a = x1;
					x1 = x2;
					f1 = f2;
					x2 = a + golden * (b - a);
					f2 = EnvMapRayGap(ray, x2);
				}
			}

			// Bracket the crossing with a point known to be in front: 's_near' if it comes before the hit, else this pixel's previous sample.
			if (s_hit <= 1.0f)
			{
				lo = s_near < s_hit ? s_near : max(s_near - 4.0f * step, 0.0f);
				hi = s_hit;
			}
		}

		// Halve the interval until it spans about one texel of the sampled mip, then use its middle as the hit. A ray that reaches no surface
		// inside the bounds sees the infinitely distant environment, so it keeps its own direction.
		if (hi <= 1.0f)
		{
			int max_refine_steps = clamp(g_env_map_max_refine_steps, 0, EnvMapMarchMaxRefineSteps);
			int refine_steps = clamp((int)ceil(log2(max((hi - lo) * ray.span / texel, 1.0f))), 0, max_refine_steps);
			for (int i = 0; i != refine_steps; ++i)
			{
				// Keep the half that still crosses the surface
				float mid = 0.5f * (lo + hi);
				if (EnvMapRayGap(ray, mid) > 0.0f)
					lo = mid;
				else
					hi = mid;
			}

			// The previous map, which is only sampled while it fades out, sees the same hit from its own capture centre
			float3 hit = EnvMapRayPoint(ray, 0.5f * (lo + hi));
			ws_hit_dir = hit - ray.centre;
			ws_hit_dir_prev = hit - g_frame.env_map.centre_prev.xyz;
		}
	}
	dir = mul(float4(normalize(ws_hit_dir), 0.0f), g_frame.env_map.w2env).xyz;
	dir_prev = mul(float4(normalize(ws_hit_dir_prev), 0.0f), g_frame.env_map.w2env).xyz;
}

// Sample the environment map in env-map space directions 'dir' (current map) and 'dir_prev' (previous map). While a new map fades in, the
// result blends from the previous map. The blend weight is the same for every pixel in the frame, so the branch does not diverge.
// 'dir_dx' and 'dir_dy' are the screen-space changes in the direction that set the filtering; the same values are used for both maps.
float4 SampleEnvMap(float3 dir, float3 dir_prev, float3 dir_dx, float3 dir_dy)
{
	float4 col = g_envmap_texture.SampleGrad(g_envmap_sampler, dir, dir_dx, dir_dy);

	float blend = g_frame.env_map.blend.x;
	if (blend < 1.0f)
	{
		// Blend from the previous map
		float4 prev = g_envmap_prev_texture.SampleGrad(g_envmap_sampler, dir_prev, dir_dx, dir_dy);
		col = lerp(prev, col, blend);
	}
	return col;
}

// Sample mip level 'lod' of the environment maps, blending from the previous map like 'SampleEnvMap'
float4 SampleEnvMapLevel(float3 dir, float3 dir_prev, float lod)
{
	float4 col = g_envmap_texture.SampleLevel(g_envmap_sampler, dir, lod);

	float blend = g_frame.env_map.blend.x;
	if (blend < 1.0f)
	{
		// Blend from the previous map
		float4 prev = g_envmap_prev_texture.SampleLevel(g_envmap_sampler, dir_prev, lod);
		col = lerp(prev, col, blend);
	}
	return col;
}

// True when the surface being shaded lies in the reflection plane (see 'g_frame.reflection_plane'), so its reflections can be read from the
// reflection projected from the rendered scene. Pixel-shader variants for such surfaces set it before shading.
static bool g_reflection_plane_surface = false;

// The share, in [0, 1], of the projected reflection that a surface in the reflection plane shows, before the fade for roughness. Zero leaves only the
// environment map's direction-only reflection, so such a pixel needs neither the projected reflection nor the march, and an owner whose surfaces
// are all at zero may stop rendering the projected reflection without changing their look. Pixel-shader variants set it before shading.
static float g_reflection_plane_weight = 1.0f;

// Stored reflection distances at or above this are mirrored sky (see 'ReflectionSkyDistance' in reflection_plane.hlsl).
static const float ReflectionPlaneSkyDistance = 60000.0f;

// The width of the band at the edge of the screen, in pixels, over which reflections fade out as their source approaches the edge.
// The band only hides the hard cut where the source leaves the screen, so it is kept narrow to let reflections reach the screen edge.
static const float ReflectionPlaneEdgeFadePixels = 4.0f;

// Return the pixel position of world-space point 'ws' (w = 1) or direction (w = 0), and true if it is in front of the camera and inside the viewport.
bool ReflectionPlaneToPixel(float4 ws, out float2 pix)
{
	// Directions project to their vanishing point
	float4 vp = g_frame.reflection_plane.viewport;
	float4 clip = mul(ws, g_frame.cam.w2s);
	pix = float2(0, 0);
	if (clip.w <= 0.0f)
		return false;

	float2 ndc = clip.xy / clip.w;
	pix = vp.xy + float2(ndc.x * 0.5f + 0.5f, 0.5f - ndc.y * 0.5f) * vp.zw;
	return all(abs(ndc) < 1.0f);
}

// Return the reflection seen from the plane surface point 'ws_pos' at pixel 'ss_pos', along the reflected ray 'ws_dir', from the reflection
// projected from the rendered scene. 'rgb' is the linear colour and 'a' is how much of it to use, in [0,1]; the rest comes from the environment map.
// 'sky' is true when the reflection shows the sky rather than an object in the scene.
// The projected reflection holds what a flat mirror shows. Waves tilt the reflected ray away from the flat mirror's ray, so the point the tilted ray
// reaches is estimated by going the same distance along it as the flat mirror's ray goes, and the reflection is read where that point's mirror
// image is on screen.
float4 ReflectionPlaneSample(float3 ws_pos, float3 ws_cam, float3 ws_dir, float2 ss_pos, out bool sky)
{
	// Pixels with no projected reflection have no distance estimate
	float4 vp = g_frame.reflection_plane.viewport;
	float4 flat = g_reflection_plane_tex.Load(int3(ss_pos, 0));
	sky = flat.a >= ReflectionPlaneSkyDistance;
	if (flat.a <= 0.0f)
		return float4(0, 0, 0, 0);

	// Find the source of the reflection: the point (or sky direction) that the tilted ray reaches. The flat texel's distance is measured from
	// the camera, so the part beyond the surface is what remains after the distance from the camera to the surface.
	float3 n = g_frame.reflection_plane.plane.xyz;
	float3 dir = normalize(ws_dir);
	float4 source;
	if (sky)
	{
		// The sky is infinitely distant, so only the direction matters
		source = float4(dir, 0.0f);
	}
	else
	{
		// The source must be above the plane to be reflected in it
		float dist = max(flat.a - length(ws_pos - ws_cam), 0.0f);
		source = float4(ws_pos + dir * dist, 1.0f);
	}

	// The reflection texel that shows the source is where the source's mirror image is on screen. The stored distance is a half float, so a
	// source that touches the plane, such as the shore at the waterline, can land slightly below it. Such a source is moved onto the plane, where it
	// is its own mirror image, rather than losing the reflection: subtracting 'h' projects it onto the plane, and only a height above the plane is
	// mirrored. Sky directions below the plane's horizon have no reflection.
	float h = dot(n, source.xyz) - g_frame.reflection_plane.plane.w * source.w;
	if (source.w == 0.0f && h <= 0.0f)
		return float4(0, 0, 0, 0);

	float4 image = float4(source.xyz - (h + max(h, 0.0f)) * n, source.w);
	float2 image_pix;
	if (!ReflectionPlaneToPixel(image, image_pix))
		return float4(0, 0, 0, 0);

	float4 texel = g_reflection_plane_tex.Load(int3(image_pix, 0));
	sky = texel.a >= ReflectionPlaneSkyDistance;
	if (texel.a <= 0.0f)
		return float4(0, 0, 0, 0);

	// Fade out the reflection as the source's mirror image nears the edge of the screen, because beyond it the reflection is not projected.
	// Sky texels come from the mirrored sky, which fills the whole reflection, so the environment map continues it without a visible edge.
	float weight = 1.0f;
	if (source.w != 0.0f)
	{
		// Measure the mirror image's distance to the nearest edge of the viewport in pixels
		float2 edge2 = min(image_pix - vp.xy, vp.xy + vp.zw - image_pix);
		weight *= saturate(min(edge2.x, edge2.y) / ReflectionPlaneEdgeFadePixels);
	}
	return float4(texel.rgb, weight);
}

// The reflected environment seen on a surface, and how much of the surface it covers.
struct EnvReflection
{
	// The reflected light (linear rgb) and the environment's alpha.
	float4 colour;

	// The Fresnel weight in [0, 1]: the share of the surface's look that is the reflection. The rest is the surface's own colour.
	float weight;
};

// Return the reflected environment on a surface. 'env_reflectivity' is the reflectivity when viewed straight on; the reflection strengthens
// towards a full mirror at grazing angles, so a value of 1 is a perfect mirror from every direction. The reflection is light arriving from the
// environment, so callers must not light it again.
// 'slope_variance' is the mean square slope of surface detail too fine for 'ws_norm' to show. Zero gives a sharp mirror reflection; larger
// values blur the reflection and weaken it at grazing angles, the way a rough surface does.
// 'ss_pos' is the pixel position (see 'EnvMapDirections').
EnvReflection EnvironmentMap(float4 ws_pos, float4 ws_norm, float4 ws_cam, float2 ss_pos, float slope_variance)
{
	// A rough surface acts like many tiny mirrors tilted about the normal, so it reflects a cone of directions. A coarser mip averages
	// that cone. Roughness is the fourth root of the mean square slope, which is the scale the PBR path uses to choose its mip level.
	uint env_w, env_h, env_mips;
	g_envmap_texture.GetDimensions(0, env_w, env_h, env_mips);
	float roughness = sqrt(sqrt(max(slope_variance, 0.0f)));
	float lod = roughness * (env_mips - 1);

	// Weight the reflection with the Schlick approximation to the Fresnel term, so reflection rises from the straight-on value as the view
	// becomes parallel to the surface. On a rough surface, some facets still face the viewer at grazing angles, so the limit falls from 1
	// to 1 - roughness. 'abs' treats both sides of the surface the same.
	float4 to_surface = ws_pos - ws_cam;
	float reflectivity = saturate(g_nugget.env_reflectivity);
	float cos_theta = saturate(abs(dot(normalize(to_surface.xyz), normalize(ws_norm.xyz))));
	float grazing = max(1.0f - roughness, reflectivity);
	float fresnel = reflectivity + (grazing - reflectivity) * pow(1.0f - cos_theta, 5.0f);

	// Sample the environment at the parallax-corrected hit. The filtering follows the plain mirror direction, which changes smoothly across the
	// surface; the hit directions jump between near and far surfaces at their edges, which would otherwise select a needlessly blurred mip.
	// Scaling the changes by 2^lod moves the selected mip 'lod' levels coarser. The Fresnel weight sets how much effort the parallax correction gets.
	// The derivatives are taken before any branch, so every pixel of the quad still runs.
	float3 ws_mirror = reflect(to_surface, ws_norm).xyz;
	float3 mirror = mul(float4(normalize(ws_mirror), 0.0f), g_frame.env_map.w2env).xyz;
	float lod_scale = exp2(lod);
	float3 mirror_dx = ddx(mirror) * lod_scale;
	float3 mirror_dy = ddy(mirror) * lod_scale;

	// Surfaces in the reflection plane read nearby reflections from the projected reflection, which already shows nearby objects in place. The
	// environment map fills only what that misses, mostly the distant scene and the sky, so a direction-only lookup is enough and the march is
	// skipped. A surface in the plane that shows none of the projected reflection also takes the direction-only lookup, whether or not the
	// projected reflection is rendered, so stopping its rendering does not change the surface.
	bool projected = g_reflection_plane_surface && g_frame.reflection_plane.enabled != 0;
	bool direction_only = projected || (g_reflection_plane_surface && g_reflection_plane_weight <= 0.0f);
	float3 dir = mirror, dir_prev = mirror;
	if (!direction_only)
		EnvMapDirections(ws_pos.xyz, ws_mirror, ss_pos, fresnel, lod, dir, dir_prev);

	float4 col = SampleEnvMap(dir, dir_prev, mirror_dx, mirror_dy);

	// The projected reflection holds only sharp mirror images. Reflected sky fades to the environment map as the surface becomes rough, because
	// the coarser mip shows the blurred sky that a rough surface reflects. Reflected objects keep their full weight at any roughness: they hide the
	// sky behind them, and the environment map has only sky, so fading them would show sky, such as a sunset glow, where the objects should be.
	if (projected && g_reflection_plane_weight > 0.0f)
	{
		bool sky;
		float4 ppr = ReflectionPlaneSample(ws_pos.xyz, ws_cam.xyz, ws_mirror, ss_pos, sky);
		float sharpness = sky ? saturate(1.0f - 2.0f * roughness) : 1.0f;
		col.rgb = lerp(col.rgb, ppr.rgb, ppr.a * saturate(g_reflection_plane_weight) * sharpness);
	}

	// Return the reflection with its Fresnel weight, so the caller can light only the surface's own colour.
	EnvReflection result;
	result.colour = col;
	result.weight = fresnel;
	return result;
}

#endif