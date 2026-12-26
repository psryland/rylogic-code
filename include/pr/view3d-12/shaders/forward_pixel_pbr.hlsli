//*********************************************
// View 3d
//  Copyright (c) Rylogic Ltd 2026
//*********************************************
// PBR forward pixel families: caller-written forward pixel shaders that reuse the stock PBR material shading and outputs.
//
// This is the PBR equivalent of 'forward_pixel.hlsli'; see that header for what a forward pixel family is. Write the shading function once and
// expand VIEW3D_FORWARD_PBR_PIXEL_ENTRY_POINTS to generate the family:
//
//   #include "pr/view3d-12/shaders/forward_pixel_pbr.hlsli"
//   PbrShadeResult MyShade(inout PSIn In, bool is_front_face)
//   {
//       PbrShadeResult result = ForwardShadePbr(In, is_front_face);
//       ... // Modify result.diff, preserving result.material_normal for reflections.
//       return result;
//   }
//   VIEW3D_FORWARD_PBR_PIXEL_ENTRY_POINTS(My, MyShade)
//
// An overload of ForwardShadePbr also takes a per-fragment roughness scale, for surfaces whose roughness varies within one material, and another
// takes a PbrFragmentDetail, which also fades the procedural surface and adds a per-fragment slope.
//
// Define VIEW3D_FORWARD_PIXEL_OPAQUE before including this header for an opaque-only family that lets the GPU reject hidden fragments before
// shading (see 'forward_pixel.hlsli').
//
// This generates PSMy, PSMyReflectionAttrs, PSMyAlphaCollect and PSMyAlphaWeighted (optional, see 'forward_pixel.hlsli').
// Compile each with '-T ps_6_6 -HV 2021' and the Rylogic native include directory on the include path, then pass the bytecode to
// ShaderOptions::m_procedural.m_forward_pixel in that order with 'm_forward_pixel_model' set to EForwardPixelModel::Pbr.
// Modify 'In' before shading so the returned material normal and reflection texture coordinates describe the same surface.
//
// A PBR family is used only by PBR materials that read all textures through TEXCOORD_0. Drawing it with a simple material, or with a PBR material
// that uses extra texture-coordinate streams, fails at render time.
//
// Resources are as described in 'forward_pixel.hlsli'. The PBR material constants ('g_pbr') and textures are also declared by this header.
//
// The stock shaders and their structures are internal to View3D and may change with any package version.
#ifndef PR_VIEW3D_FORWARD_PIXEL_PBR_HLSLI
#define PR_VIEW3D_FORWARD_PIXEL_PBR_HLSLI
#include "pr/view3d-12/shaders/procedural_vertex.hlsli"
#include "view3d-12/src/shaders/hlsl/forward/forward.hlsl"

// Shade a PBR fragment with the stock PBR forward shading. The colour is linear and not yet dithered.
PbrShadeResult ForwardShadePbr(PSIn In, bool is_front_face)
{
	// All PBR texture slots read TEXCOORD_0 in this family.
	return PSForwardPbrImpl(In, is_front_face);
}

// Shade a PBR fragment with the stock PBR forward shading, with the material roughness multiplied by 'roughness_scale'.
// The scale applies after textures and the procedural surface have resolved the roughness, and the result is clamped to the usual [0.04, 1] range.
// Use it for roughness that varies across one material, such as surface types blended by vertex data. The colour is linear and not yet dithered.
PbrShadeResult ForwardShadePbr(PSIn In, bool is_front_face, float roughness_scale)
{
	// All PBR texture slots read TEXCOORD_0 in this family.
	return PSForwardPbrImpl(In, is_front_face, PbrFragmentDetailFromRoughness(roughness_scale));
}

// Shade a PBR fragment with the stock PBR forward shading, adjusted per fragment by 'detail' (see PbrFragmentDetail).
// The roughness scale applies as in the overload above. The procedural strength fades the procedural surface's albedo, roughness and slope towards
// the plain material, and the height gradient adds the fragment's own world-space slope to the normal, after any normal map. Use it for surfaces
// with local detail that the material does not have, such as a different ground type on part of a terrain. The colour is linear and not yet dithered.
// Reflection attributes from ForwardPbrReflectionAttrs do not include the detail.
PbrShadeResult ForwardShadePbr(PSIn In, bool is_front_face, PbrFragmentDetail detail)
{
	// All PBR texture slots read TEXCOORD_0 in this family.
	return PSForwardPbrImpl(In, is_front_face, detail);
}

// Shade with a resolved, face-oriented world normal in place of the normal map. Material relief still applies.
PbrShadeResult ForwardShadePbr(PSIn In, bool is_front_face, PbrFragmentDetail detail, float3 normal)
{
	// The constant flag removes the normal texture lookup even when the supplied normal is zero.
	return PSForwardPbrImpl(In, is_front_face, detail, true, normal);
}

// Return the RT reflection attributes for a shaded PBR fragment.
float4 ForwardPbrReflectionAttrs(PSIn In, PbrShadeResult result)
{
	// Only the metallic slot needs texture coordinates here.
	return PbrReflectionAttributes(In, result.diff, PbrSlotUV(In, g_pbr.metallic_texcoord, g_pbr.metallic_uv_transform), result.material_normal);
}

// Return the alpha K-buffer RT attributes for a shaded PBR fragment after visibility has scaled its alpha.
uint ForwardPbrAlphaRtAttrs(PbrShadeResult result)
{
	// Alpha reflections use the same material normal as opaque reflections.
	return AlphaRtAttributesFromNormal(result.diff, result.material_normal, g_nugget.env_reflectivity);
}

// Generate the four PBR forward pixel entry points around 'PbrShadeResult Shade(inout PSIn In, bool is_front_face)'.
#define VIEW3D_FORWARD_PBR_PIXEL_ENTRY_POINTS(Prefix, Shade)\
	PSOut PS##Prefix(PSIn In, bool is_front_face : SV_IsFrontFace)\
	{\
		PSOut Out = (PSOut)0;\
		Out.diff = DitherOutput(Shade(In, is_front_face).diff, In.ss_vert);\
		return Out;\
	}\
	PSReflectionOut PS##Prefix##ReflectionAttrs(PSIn In, bool is_front_face : SV_IsFrontFace)\
	{\
		PSReflectionOut Out = (PSReflectionOut)0;\
		PbrShadeResult result = Shade(In, is_front_face);\
		Out.reflection_attrs = ForwardPbrReflectionAttrs(In, result);\
		Out.diff = DitherOutput(result.diff, In.ss_vert);\
		return Out;\
	}\
	[earlydepthstencil]\
	void PS##Prefix##AlphaCollect(PSIn In, bool is_front_face : SV_IsFrontFace)\
	{\
		float visibility = AlphaOpaqueVisibility(In.ss_vert, In.ws_vert);\
		PbrShadeResult result = Shade(In, is_front_face);\
		result.diff.a *= visibility;\
		CollectAlphaLayer(In, result.diff, ForwardPbrAlphaRtAttrs(result));\
	}\
	[earlydepthstencil]\
	PSWeightedOut PS##Prefix##AlphaWeighted(PSIn In, bool is_front_face : SV_IsFrontFace)\
	{\
		float visibility = AlphaOpaqueVisibility(In.ss_vert, In.ws_vert);\
		float4 diff = Shade(In, is_front_face).diff;\
		diff.a *= visibility;\
		return WeightedAlphaOut(In, diff);\
	}

#endif
