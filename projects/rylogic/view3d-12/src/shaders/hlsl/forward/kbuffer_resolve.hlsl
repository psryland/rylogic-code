//*********************************************
// View 3d
//  Copyright (c) Rylogic Ltd 2026
//*********************************************
#include "view3d-12/src/shaders/hlsl/forward/kbuffer.hlsli"

Texture2D<float4>  g_opaque_colour :register(t0);
Texture2D<uint4>   g_alpha_colour :register(t1);
Texture2D<uint4>   g_alpha_depth :register(t2);
Texture2D<float4>  g_weighted_behind :register(t3);
Texture2D<float4>  g_weighted_front :register(t4);
Texture2D<float2>  g_weighted_reveal :register(t5);
Texture2D<float3>  g_weighted_add_behind :register(t6);
Texture2D<float3>  g_weighted_add_front :register(t7);

// Root constants for the resolve pass.
cbuffer CBufAlphaResolve :register(b0)
{
	float g_dither_amount; // See DitherSrgb8
};

struct PSIn_KBufferResolve
{
	float4 ss_vert :SV_Position;
	float2 tex0 :TEXCOORD0;
};

PSIn_KBufferResolve VSFullScreenTriangle(uint vid :SV_VertexID)
{
	PSIn_KBufferResolve Out = (PSIn_KBufferResolve)0;
	Out.tex0 = float2((vid << 1) & 2, vid & 2);
	Out.ss_vert = float4(Out.tex0 * float2(2, -2) + float2(-1, 1), 0, 1);
	return Out;
}

// Composite one group of weighted transparency over 'base'. 'accum' is the sum of the weighted premultiplied colours and alphas,
// and 'reveal' is the fraction of 'base' that remains visible through the group.
float3 CompositeWeighted(float3 base, float4 accum, float reveal)
{
	// The group's colour is the weighted average of its fragment colours, covering (1 - reveal) of the pixel.
	float3 average = accum.rgb / max(accum.a, 1e-5f);
	return base * reveal + average * (1.0f - reveal);
}

float4 PSAlphaResolve(PSIn_KBufferResolve In) :SV_Target
{
	int2 pix = int2(In.ss_vert.xy);
	float4 base = g_opaque_colour.Load(int3(pix, 0));
	uint4 alpha_colour = g_alpha_colour.Load(int3(pix, 0));
	uint4 alpha_depth = g_alpha_depth.Load(int3(pix, 0));

	// A reveal of one means no weighted fragment covered the group, so its accumulation is not read.
	float2 reveal = g_weighted_reveal.Load(int3(pix, 0));

	// Merge the OIA alpha pixels over the opaque colour.
	float4 oia = UnpackOia(alpha_depth);
	base.rgb = base.rgb * (1.0f - oia.a) + oia.rgb * oia.a;

	// Merge the weighted fragments that are behind the nearest collected layer. They are treated as behind all of the collected layers.
	if (reveal.r != 1.0f)
		base.rgb = CompositeWeighted(base.rgb, g_weighted_behind.Load(int3(pix, 0)), reveal.r);

	// Add the light of the additive part of the behind group. It is not hidden by its own group, but is hidden by the layers in front of it.
	float3 add_behind = g_weighted_add_behind.Load(int3(pix, 0));
	base.rgb += add_behind;

	// Merge each alpha layer from back to front.
	if (DepthOf(alpha_depth.w) != KBufferDepthFar)
	{
		float4 src = UnpackSrgbRGBA8(alpha_colour.w);
		base.rgb = base.rgb * (1.0f - src.a) + src.rgb * src.a;
	}
	if (DepthOf(alpha_depth.z) != KBufferDepthFar)
	{
		float4 src = UnpackSrgbRGBA8(alpha_colour.z);
		base.rgb = base.rgb * (1.0f - src.a) + src.rgb * src.a;
	}
	if (DepthOf(alpha_depth.y) != KBufferDepthFar)
	{
		float4 src = UnpackSrgbRGBA8(alpha_colour.y);
		base.rgb = base.rgb * (1.0f - src.a) + src.rgb * src.a;
	}
	if (DepthOf(alpha_depth.x) != KBufferDepthFar)
	{
		float4 src = UnpackSrgbRGBA8(alpha_colour.x);
		base.rgb = base.rgb * (1.0f - src.a) + src.rgb * src.a;
	}

	// Merge the weighted fragments that are in front of every collected layer.
	if (reveal.g != 1.0f)
		base.rgb = CompositeWeighted(base.rgb, g_weighted_front.Load(int3(pix, 0)), reveal.g);

	// Add the light of the additive part of the front group.
	float3 add_front = g_weighted_add_front.Load(int3(pix, 0));
	base.rgb += add_front;

	// Dither only composited pixels. Opaque-only pixels were dithered when drawn, and their stored values are already exact 8-bit steps.
	if (oia.a != 0.0f || DepthOf(alpha_depth.x) != KBufferDepthFar || any(reveal != 1.0f) || any(add_behind + add_front != 0.0f))
		base.rgb = DitherSrgb8(base.rgb, uint2(pix), g_dither_amount, 2);

	return base;
}

