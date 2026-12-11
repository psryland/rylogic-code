//***********************************************
// View 3d
//  Copyright (c) Rylogic Ltd 2014
//***********************************************
// Shadow atlas sampling for lights with shadow views
#ifndef PR_VIEW3D_SHADER_SHADOW_CAST_HLSL
#define PR_VIEW3D_SHADER_SHADOW_CAST_HLSL

#include "pr/hlsl/core.hlsli"
#include "view3d-12/src/shaders/hlsl/types.hlsli"
#include "view3d-12/src/shaders/hlsl/lighting/lighting_cbuf.hlsli"

// Return the point light cube face index (+X,-X,+Y,-Y,+Z,-Z) that contains the direction 'light_to_point'.
// Must match 'rdr12::ShadowCubeFace' in shadow_view.h.
int ShadowCubeFace(float3 light_to_point)
{
	// The face is the dominant axis and its sign
	float3 a = abs(light_to_point);
	if (a.x >= a.y && a.x >= a.z) return light_to_point.x >= 0 ? 0 : 1;
	if (a.y >= a.z) return light_to_point.y >= 0 ? 2 : 3;
	return light_to_point.z >= 0 ? 4 : 5;
}

// The widest shadow filter, in shadow texels, used in this shader. Lights use their own filter size up to this width. Pixel-shader variants whose
// surfaces hide soft shadow edges may lower it to 1 before shading, which reads one hardware-filtered comparison over 2x2 texels.
static int g_shadow_filter_max = 7;

// Return the fraction of a 'filter_size' x 'filter_size' texel area around 'atlas_uv' that is closer to the light than depth 'z'.
// Bilinear comparison samples each cover 2x2 texels, so the area is covered with 9 samples (5x5) or 16 samples (7x7). A 'filter_size' of 1 or less
// takes a single sample, which covers the 2x2 texels nearest 'atlas_uv'.
// The sample positions and weights give a smooth filter whose centre follows 'atlas_uv' continuously (Castano, "Shadow Mapping Summary", 2013).
float FilteredShadow(Texture2D<float> atlas, SamplerComparisonState cmp_sampler, float2 atlas_uv, float z, float2 atlas_dim, int filter_size)
{
	// One bilinear comparison sample needs none of the filter's weights.
	if (filter_size <= 1)
		return atlas.SampleCmpLevelZero(cmp_sampler, atlas_uv, z);

	// Find the texel centre nearest to 'atlas_uv' and the sub-texel offset (s,t) from it, in [0,1)
	float2 uv = atlas_uv * atlas_dim;
	float2 base = floor(uv + 0.5f);
	float s = uv.x + 0.5f - base.x;
	float t = uv.y + 0.5f - base.y;
	float2 texel = 1.0f / atlas_dim;
	base = (base - 0.5f) * texel;

	float sum = 0.0f;
	if (filter_size == 7)
	{
		// Four weighted samples per axis for a 7 texel wide filter
		float4 uw = float4(5 * s - 6, 11 * s - 28, -(11 * s + 17), -(5 * s + 1));
		float4 vw = float4(5 * t - 6, 11 * t - 28, -(11 * t + 17), -(5 * t + 1));
		float4 u = float4((4 * s - 5) / uw.x - 3, (4 * s - 16) / uw.y - 1, -(7 * s + 5) / uw.z + 1, -s / uw.w + 3);
		float4 v = float4((4 * t - 5) / vw.x - 3, (4 * t - 16) / vw.y - 1, -(7 * t + 5) / vw.z + 1, -t / vw.w + 3);
		[unroll] for (int j = 0; j != 4; ++j)
		{
			[unroll] for (int i = 0; i != 4; ++i)
			{
				sum += uw[i] * vw[j] * atlas.SampleCmpLevelZero(cmp_sampler, base + float2(u[i], v[j]) * texel, z);
			}
		}
		return sum / 2704.0f;
	}
	else
	{
		// Three weighted samples per axis for a 5 texel wide filter
		float3 uw = float3(4 - 3 * s, 7, 1 + 3 * s);
		float3 vw = float3(4 - 3 * t, 7, 1 + 3 * t);
		float3 u = float3((3 - 2 * s) / uw.x - 2, (3 + s) / uw.y, s / uw.z + 2);
		float3 v = float3((3 - 2 * t) / vw.x - 2, (3 + t) / vw.y, t / vw.z + 2);
		[unroll] for (int j = 0; j != 3; ++j)
		{
			[unroll] for (int i = 0; i != 3; ++i)
			{
				sum += uw[i] * vw[j] * atlas.SampleCmpLevelZero(cmp_sampler, base + float2(u[i], v[j]) * texel, z);
			}
		}
		return sum / 144.0f;
	}
}

// Returns a value in [0,1] where 0 means 'ws_pos' is fully in the shadow of 'light', and 1 means not in shadow.
// 'light' must have shadow views. 'ws_norm' is the surface normal at 'ws_pos' (it does not need to be normalised).
// 'view_depth' is the distance of 'ws_pos' in front of the camera, used to fade out shadows that end at a set distance.
float ShadowVisibility(Texture2D<float> atlas, SamplerComparisonState cmp_sampler, StructuredBuffer<ShadowView> views, Light light, float4 ws_pos, float4 ws_norm, float view_depth)
{
	// The filter reads up to half its width plus one texel from the sample position. Samples are kept this far inside the view's region.
	float2 atlas_dim;
	atlas.GetDimensions(atlas_dim.x, atlas_dim.y);
	float2 texel = 1.0f / atlas_dim;

	// Orient the normal toward the light. Receivers are moved along it by about a shadow texel so that surfaces do not shadow themselves.
	float4 light_to_pos = ws_pos - light.ws_position;
	float4 light_dir = DirectionalLight(light) ? light.ws_direction : light_to_pos;
	float3 norm = normalize(ws_norm.xyz + float3(0, 0, TINY));
	norm = dot(norm, light_dir.xyz) > 0 ? -norm : norm;

	// Point lights have one view per cube face. Directional cascades are ordered from finest to coarsest, with filtered
	// visibility blended across the outer tenth of each view's usable area rather than switching abruptly at its border.
	int first = light.info.y;
	int count = DirectionalLight(light) ? light.info.z : 1;
	if (PointLight(light))
		first += ShadowCubeFace(light_to_pos.xyz);

	// Views that end at a set distance fade to fully lit over a range of camera depths, so the edge of the views is not visible.
	// The fade range is the same for all views of a light.
	float2 fade_depth = views[first].bias.zw;
	float fade = fade_depth.y > 0 ? saturate((view_depth - fade_depth.x) / (fade_depth.y - fade_depth.x)) : 0.0f;
	if (fade >= 1.0f)
		return 1.0f;

	// Fine views consume their share of the visibility first. Uncovered weight passes to the next valid, coarser view.
	float visibility = 0.0f;
	float covered = 0.0f;
	float remaining = 1.0f;
	float last_visibility = 1.0f;
	for (int i = 0; i != count; ++i)
	{
		// Each view keeps its own projection, normal offset, atlas rectangle, and filter footprint.
		ShadowView view = views[first + i];
		float margin = view.bias.y * 0.5f + 1.0f;

		// Project the receiver. A receiver behind a warped view's projection plane is not covered by it.
		float4 ss_pos = mul(ws_pos - view.ws_origin, view.rw2s);
		if (ss_pos.w <= 0.0f)
			continue;

		// Move the receiver along its normal by 'bias.x' texels. The projection is linear before the divide, so the offset is added in clip space.
		float offset;
		if (DirectionalLight(light))
		{
			// A LiSPSM view's texels change size, and differently in each map direction, across the view. Measure the world size of one
			// texel at the receiver. Each map coordinate changes per world unit at the rate (coordinate row - map coordinate * W row) / W,
			// and one texel is 2 / tile size of the coordinate's [-1,1] range. A standard view gives the same, constant, size everywhere.
			float2 tile = view.atlas_rect.xy * atlas_dim;
			float2 ndc = ss_pos.xy / ss_pos.w;
			float3 rate_x = (view.rw2s._11_21_31 - ndc.x * view.rw2s._14_24_34) / ss_pos.w;
			float3 rate_y = (view.rw2s._12_22_32 - ndc.y * view.rw2s._14_24_34) / ss_pos.w;
			float2 texel_size = 2.0f / (tile * float2(length(rate_x), length(rate_y)));
			offset = view.bias.x * max(texel_size.x, texel_size.y);
		}
		else
		{
			// Local light texels grow with distance from the light.
			offset = view.bias.x * length(light_to_pos.xyz);
		}
		ss_pos += offset * mul(float4(norm, 0.0f), view.rw2s);
		if (ss_pos.w <= 0.0f)
			continue;

		ss_pos.xyz /= ss_pos.w;
		float2 uv = float2(0.5f + 0.5f * ss_pos.x, 0.5f - 0.5f * ss_pos.y);

		// Directional views clamp caster depths into [0,1] when rendering, so they cover every depth along the light. A receiver beyond
		// the far plane is behind every caster in the view, and one in front of the near plane is in front of them all. Compare at the clamped depth.
		if (DirectionalLight(light))
			ss_pos.z = saturate(ss_pos.z);

		// The blend ends at the filter-safe border. A receiver inside the view but outside this inset can still use its clamped sample
		// if no coarser view covers it, rather than losing a valid shadow.
		float2 inset = margin * texel / view.atlas_rect.xy;
		bool inside = all(uv >= 0.0f) && all(uv <= 1.0f) && ss_pos.z >= 0.0f && ss_pos.z <= 1.0f;

		// Missing coarse coverage must not discard a valid finer shadow or fade it to light.
		if (!inside)
			continue;

		// Map to the view's region of the atlas. Keep the filter footprint inside the region so neighbouring views are never sampled.
		// The filter width is the light's, limited by 'g_shadow_filter_max'. Testing the limit first lets a constant limit of 1 remove the
		// wider filters from the compiled shader.
		float2 atlas_uv = uv * view.atlas_rect.xy + view.atlas_rect.zw;
		atlas_uv = clamp(atlas_uv, view.atlas_rect.zw + margin * texel, view.atlas_rect.zw + view.atlas_rect.xy - margin * texel);
		int filter_size = g_shadow_filter_max > 1 ? min((int)view.bias.y, g_shadow_filter_max) : 1;
		last_visibility = FilteredShadow(atlas, cmp_sampler, atlas_uv, ss_pos.z, atlas_dim, filter_size);

		// The fine weight reaches zero at the filter-safe border, so crossing to a coarser view remains continuous even at different resolutions.
		// Coarse views also enter smoothly at their own borders. Normalising the covered weight preserves shadows when only one view covers
		// the receiver, without assuming the cascade projections are nested. Single-view lights need no transition.
		float2 edge = min(uv - inset, 1.0f - inset - uv) / (1.0f - 2.0f * inset);
		float weight = count > 1 ? smoothstep(0.0f, 0.1f, min(edge.x, edge.y)) : 1.0f;
		float contribution = remaining * weight;
		visibility += contribution * last_visibility;
		covered += contribution;
		remaining *= 1.0f - weight;
		if (remaining == 0.0f)
			break;
	}

	// Renormalise partial coverage rather than inventing an unshadowed contribution. Clamped border samples remain a fallback when
	// no filter-safe interior covers the receiver; no coverage at all leaves the initial fully lit value.
	return lerp(covered > 0.0f ? visibility / covered : last_visibility, 1.0f, fade);
}

#endif
