// PBR forward pixel family fixture: stock PBR shading with its colour channels rotated, scaled by a pixel-stage read of the procedural constants.
#include "pr/view3d-12/shaders/forward_pixel_pbr.hlsli"
#include "procedural_vertex_common.hlsli"

ConstantBuffer<ProceduralConstants> g_procedural : register(VIEW3D_PROCEDURAL_FORWARD_CONSTANTS_REGISTER);

// Rotate the stock colour so the output proves both the stock PBR shading and the caller's pixel stage ran.
PbrShadeResult RotateShadePbr(inout PSIn In, bool is_front_face)
{
	// 'positions[0].w' is 1 in every fixture; an unbound constant buffer would turn the output black.
	PbrShadeResult result = ForwardShadePbr(In, is_front_face);
	result.diff.rgb = result.diff.gbr * g_procedural.positions[0].w;
	return result;
}

// Generate the three PBR forward pixel entry points.
VIEW3D_FORWARD_PBR_PIXEL_ENTRY_POINTS(RotatePbr, RotateShadePbr)

// Scale the stock PBR roughness by 25, so a material with roughness 0.04 should shade the same as a material with roughness 1.
PbrShadeResult RoughShadePbr(inout PSIn In, bool is_front_face)
{
	// Reflection tests supply a tilted normal and an opposing lighting-only slope.
	if (g_procedural.normal.x != 0)
	{
		// The reflected ray must follow the supplied normal, not the vertex normal or the fragment slope.
		PbrFragmentDetail detail = PbrFragmentDetailFromRoughness(1.0f);
		detail.height_gradient = float3(0.5f, 0, 0);
		return ForwardShadePbr(In, is_front_face, detail, g_procedural.normal.xyz);
	}

	// The scaled roughness is clamped to 1 by the stock shading.
	return ForwardShadePbr(In, is_front_face, 25.0f);
}

// Generate the three roughness-scaling PBR forward pixel entry points.
VIEW3D_FORWARD_PBR_PIXEL_ENTRY_POINTS(RoughPbr, RoughShadePbr)
