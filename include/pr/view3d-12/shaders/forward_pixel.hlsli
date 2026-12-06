//*********************************************
// View 3d
//  Copyright (c) Rylogic Ltd 2026
//*********************************************
// Forward pixel families: caller-written forward pixel shaders that reuse the stock simple-material shading and outputs.
//
// A forward pass draws the same material through several pixel-shader entry points, one per output contract: opaque, opaque with reflection
// attributes, transparent K-buffer collection, and weighted transparency. A family is the entry points that share one shading function. Write the
// shading function once and expand VIEW3D_FORWARD_PIXEL_ENTRY_POINTS to generate the family:
//
//   #include "pr/view3d-12/shaders/forward_pixel.hlsli"
//   float4 MyShade(inout PSIn In, bool is_front_face)
//   {
//       float4 diff = ForwardShade(In, is_front_face).diff;   // The stock simple-material shading, in linear colour before dithering.
//       ...                                                   // Modify the colour, or modify 'In' before calling ForwardShade.
//       return diff;
//   }
//   VIEW3D_FORWARD_PIXEL_ENTRY_POINTS(My, MyShade)
//
// This generates PSMy, PSMyReflectionAttrs, PSMyAlphaCollect and PSMyAlphaWeighted.
// Compile each with '-T ps_6_6 -HV 2021' and the Rylogic native include directory on the include path, then pass the bytecode to
// ShaderOptions::m_procedural.m_forward_pixel in that order with 'm_forward_pixel_model' set to EForwardPixelModel::Simple.
// PSMyAlphaWeighted is optional. Without it, the shader cannot draw nuggets flagged ENuggetFlag::AlphaWeighted.
// Changes made to 'In' by the shading function are used for the reflection attributes. For PBR materials, see 'forward_pixel_pbr.hlsli'.
// For simple materials with detail normals, see 'forward_pixel_detail.hlsli'.
// ForwardShade discards the pixels excluded by population LOD dithering. A shading function that does not call ForwardShade must call
// 'View3DPopulationClipDither(In.dither, In.ss_vert.xy)' itself to be usable with populations. See 'pr/view3d-12/shaders/population.hlsli'.
//
// A pixel shader that can discard pixels makes the GPU run it before testing depth, so hidden fragments are shaded too. Define
// VIEW3D_FORWARD_PIXEL_OPAQUE before including this header to compile an opaque-only family: the stock shading then never discards, so hidden
// fragments are rejected before shading. An opaque-only family must only draw opaque materials that are not used by populations; it draws
// alpha-masked materials as opaque and ignores population dithering. The shading function must not discard either. This also applies to
// 'forward_pixel_pbr.hlsli'.
//
// Resources:
//  - The stock forward resources are declared by this header (for example 'g_frame', 'g_nugget', 'g_lights').
//  - The procedural constants (VIEW3D_PROCEDURAL_FORWARD_CONSTANTS_REGISTER) and optional buffers (VIEW3D_PROCEDURAL_BUFFER<i>_REGISTER)
//    are visible to the pixel shader as well as the vertex shader. Declare them in the caller's shader as for the vertex shader.
//  - The optional procedural textures (VIEW3D_PROCEDURAL_TEXTURE_REGISTER) and their sampler (VIEW3D_PROCEDURAL_SAMPLER_REGISTER) are visible to
//    the pixel shader only. See 'procedural_vertex.hlsli'.
//  - b7, t12, t30 and s9 are reserved by the stock shaders and must not be declared.
//
// The stock shaders and their structures are internal to View3D and may change with any package version.
#ifndef PR_VIEW3D_FORWARD_PIXEL_HLSLI
#define PR_VIEW3D_FORWARD_PIXEL_HLSLI
#include "pr/view3d-12/shaders/procedural_vertex.hlsli"
#include "view3d-12/src/shaders/hlsl/forward/forward.hlsl"

// Generate the four forward pixel entry points 'PS<Prefix>...' around 'Shade', a function 'float4 Shade(inout PSIn In, bool is_front_face)'
// that returns the linear fragment colour before output dithering.
#define VIEW3D_FORWARD_PIXEL_ENTRY_POINTS(Prefix, Shade)\
	PSOut PS##Prefix(PSIn In, bool is_front_face : SV_IsFrontFace)\
	{\
		PSOut Out = (PSOut)0;\
		Out.diff = DitherOutput(Shade(In, is_front_face), In.ss_vert);\
		return Out;\
	}\
	PSReflectionOut PS##Prefix##ReflectionAttrs(PSIn In, bool is_front_face : SV_IsFrontFace)\
	{\
		PSReflectionOut Out = (PSReflectionOut)0;\
		Out.diff = Shade(In, is_front_face);\
		Out.reflection_attrs = ReflectionAttributes(In, Out.diff, is_front_face);\
		Out.diff = DitherOutput(Out.diff, In.ss_vert);\
		return Out;\
	}\
	[earlydepthstencil]\
	void PS##Prefix##AlphaCollect(PSIn In, bool is_front_face : SV_IsFrontFace)\
	{\
		float visibility = AlphaOpaqueVisibility(In.ss_vert, In.ws_vert);\
		float4 diff = Shade(In, is_front_face);\
		diff.a *= visibility;\
		CollectAlphaLayer(In, diff, AlphaRtAttributes(In, diff, is_front_face));\
	}\
	[earlydepthstencil]\
	PSWeightedOut PS##Prefix##AlphaWeighted(PSIn In, bool is_front_face : SV_IsFrontFace)\
	{\
		float visibility = AlphaOpaqueVisibility(In.ss_vert, In.ws_vert);\
		float4 diff = Shade(In, is_front_face);\
		diff.a *= visibility;\
		return WeightedAlphaOut(In, diff);\
	}

#endif
