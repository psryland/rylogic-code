//*********************************************
// View 3d
//  Copyright (c) Rylogic Ltd 2026
//*********************************************
#ifndef PR_VIEW3D_PROCEDURAL_VERTEX_HLSLI
#define PR_VIEW3D_PROCEDURAL_VERTEX_HLSLI
#include "pr/hlsl/core.hlsli"
#include "pr/hlsl/camera.hlsli"
#include "view3d-12/src/shaders/hlsl/forward/forward_frame_cbuf.hlsli"
#include "view3d-12/src/shaders/hlsl/lighting/light_attenuation.hlsli"

// Contract version implemented by the public ShaderOptions descriptor.
#define VIEW3D_PROCEDURAL_VERTEX_VERSION 8

// Renderer-owned and caller-owned constants occupy these fixed stage-local registers.
#define VIEW3D_FORWARD_FRAME_REGISTER b0
#define VIEW3D_FORWARD_ELEMENT_INDEX_REGISTER b1
#define VIEW3D_FORWARD_ELEMENTS_REGISTER t17
#define VIEW3D_FORWARD_LIGHTS_REGISTER t15
#define VIEW3D_PROCEDURAL_FORWARD_CONSTANTS_REGISTER b6
#define VIEW3D_RAYCAST_NUGGET_REGISTER b1
#define VIEW3D_PROCEDURAL_RAYCAST_CONSTANTS_REGISTER b2
#define VIEW3D_SHADOW_DRAW_VIEWS_REGISTER b0
#define VIEW3D_SHADOW_VIEWS_REGISTER t1
#define VIEW3D_SHADOW_ELEMENT_INDEX_REGISTER b1
#define VIEW3D_SHADOW_ELEMENTS_REGISTER t2
#define VIEW3D_PROCEDURAL_SHADOW_CONSTANTS_REGISTER b2

// Optional caller-owned GPU buffers are ByteAddressBuffers, visible to all stages, at these registers in every supported render step.
// Declare a slot only when a buffer is bound there; the root slot is unbound otherwise. The caller may replace the buffers between frames.
// They are bound as root descriptors, so they have no bounds checking and GetDimensions is undefined: pass sizes/offsets through the constants.
// Slot 0 is the object's own buffer; slot 1 typically shares a buffer owned by another object.
#define VIEW3D_PROCEDURAL_BUFFER0_REGISTER t14
#define VIEW3D_PROCEDURAL_BUFFER1_REGISTER t23

// Optional caller-owned textures for forward pixel families only: a 'Texture2D<float4>' array of VIEW3D_PROCEDURAL_TEXTURE_COUNT at this register,
// sampled with the stock anisotropic wrapping sampler. Empty slots are bound to null views, which read zero, so the whole array may always be declared.
// e.g. 'Texture2D<float4> g_textures[VIEW3D_PROCEDURAL_TEXTURE_COUNT] : register(VIEW3D_PROCEDURAL_TEXTURE_REGISTER);'
//      'SamplerState g_texture_sampler : register(VIEW3D_PROCEDURAL_SAMPLER_REGISTER);'
#define VIEW3D_PROCEDURAL_TEXTURE_REGISTER t31
#define VIEW3D_PROCEDURAL_TEXTURE_COUNT 32
#define VIEW3D_PROCEDURAL_SAMPLER_REGISTER s10

// The per-draw index into the step's element constants table. Bind as 'ConstantBuffer<View3DElementIndex>' at the step's element index register.
// The table is a 'StructuredBuffer' of the step's element type at the step's elements register, with one entry per drawn element.
// A wrapper typically reads its entry once, e.g. 'static const View3DForwardElement g_nugget = g_elements[g_element.index];'.
struct View3DElementIndex
{
	uint index;
};

// Stock per-element constants consumed by a procedural Forward vertex wrapper. Bind the table as 'StructuredBuffer<View3DForwardElement>'.
struct View3DForwardElement
{
	int4 flags;
	row_major float4x4 m2o;
	row_major float4x4 o2w;
	row_major float4x4 o2s;
	row_major float4x4 n2w;
	row_major float4x4 tex2surf0;
	float4 tint;
	float4 colour_blend;
	float env_reflectivity;
	uint dither;
	float emissive_scale;
	float soft_depth;
	float additive_fraction;
	uint3 pad0;
};

// Stock per-element constants consumed by a procedural ShadowMap vertex wrapper. Bind the table as 'StructuredBuffer<View3DShadowElement>'.
struct View3DShadowElement
{
	int4 flags;
	row_major float4x4 m2o;
	row_major float4x4 o2w;
	row_major float4x4 tex2surf0;
	float4 tint;
	uint dither;
	uint3 pad0;
};

// The stock Forward frame constants: the camera ('cam.c2w', 'cam.w2s', ...), lighting, and the sky's cloud field. It is the renderer's own frame
// constant buffer, so vertex shaders can read anything the stock pixel shaders read. See 'pr/view3d-12/shaders/procedural_clouds.hlsli'.
typedef CBufFrame View3DForwardFrame;

// Stock Forward pixel-shader input emitted by a procedural vertex wrapper.
// 'idx0' is not read by the stock pixel shaders. Procedural draws with their own pixel shaders can use it to pass two values to them.
struct View3DForwardVertexOut
{
	float4 ss_vert : SV_POSITION;
	float4 ws_vert : POSITION1;
	float4 ws_norm : NORMAL0;
	float4 diff : COLOR0;
	float2 tex0 : TEXCOORD0;
	float2 idx0 : INDICES0;
	uint dither : DITHER0; // Screen-door dither word, from the element or the population entry. See 'pr/view3d-12/shaders/population.hlsli'.
};

// Stock per-nugget constants consumed by a procedural RayCast vertex wrapper.
struct View3DRayCastNugget
{
	int4 flags;
	row_major float4x4 m2o;
	row_major float4x4 o2w;
	row_major float4x4 n2w;
	uint2 inst_ptr;
};

// Stock face-geometry-shader input emitted by a procedural RayCast vertex wrapper.
struct View3DRayCastVertexOut
{
	float4 ws_vert : WSVertex;
};

// Stock per-draw root constants consumed by a procedural ShadowMap vertex wrapper.
// Instance 'i' of a draw renders into shadow view 'views[i/4][i%4]', using viewport 'views[i/4][i%4] - info.x'.
struct View3DShadowDrawViews
{
	uint4 views[4];
	uint4 info;
};

// Stock shadow view data consumed by a procedural ShadowMap vertex wrapper. Bind as 'StructuredBuffer<View3DShadowView>'.
// Project a world position 'ws' with 'mul(ws - ws_origin, rw2s)'.
struct View3DShadowView
{
	row_major float4x4 rw2s;
	float4 ws_origin;
	float4 atlas_rect;
	float4 bias;
};

// Stock ShadowMap pixel-shader input emitted by a procedural vertex wrapper.
struct View3DShadowVertexOut
{
	float4 ss_vert : SV_POSITION;
	float4 diff : COLOR0;
	float2 tex0 : TEXCOORD0;
	uint dither : DITHER0; // Screen-door dither word, from the element or the population entry. See 'pr/view3d-12/shaders/population.hlsli'.
	uint viewport : SV_ViewportArrayIndex;
};

// Transform a generated model-space position through the stock object placement.
float4 View3DProceduralWorldPosition(float4 ms_vert, row_major float4x4 m2o, row_major float4x4 o2w)
{
	// Preserve the renderer's model-to-object and object-to-world transform order.
	return mul(mul(ms_vert, m2o), o2w);
}

// Produce the stock Forward output from caller-generated model-space surface data.
// Declare the generated capabilities in the nugget: Norm enables lighting of ms_norm (w=0), Colr describes diff, and Tex0 describes UV0.
// Those capabilities do not request physical vertex attributes; the caller owns the validity of each declared shader output.
View3DForwardVertexOut View3DProceduralForwardVertex(
	float4 ms_vert,
	float4 ms_norm,
	float4 diff,
	float2 tex0,
	float2 idx0,
	View3DForwardFrame frame,
	View3DForwardElement nugget)
{
	// Match the stock Forward vertex-to-pixel semantic and transform contract.
	View3DForwardVertexOut output = (View3DForwardVertexOut)0;
	output.ws_vert = View3DProceduralWorldPosition(ms_vert, nugget.m2o, nugget.o2w);
	output.ss_vert = mul(output.ws_vert, frame.cam.w2s);
	output.ws_norm = mul(ms_norm, nugget.n2w);
	output.diff = diff * nugget.tint;
	output.tex0 = tex0;
	output.idx0 = idx0;
	output.dither = nugget.dither;
	return output;
}

// Return the scene light that reaches 'ws_pos', as a factor for an unlit colour's rgb. Forward vertex shaders may use it to light
// geometry without normals, such as particles, so that it darkens at night and brightens near lights. Bind the frame's lights as
// 'StructuredBuffer<Light>' at VIEW3D_FORWARD_LIGHTS_REGISTER. The result is the ambient light plus the diffuse light of each light,
// as for a surface that faces the light. It has no shadows, so lights shine through casters. Saturate the lit colour.
float3 View3DProceduralVertexLight(StructuredBuffer<Light> lights, View3DForwardFrame frame, float4 ws_pos)
{
	// Ambient light, plus each light scaled by its intensity and reach. The 1/pi matches the stock Lambert diffuse.
	float3 light = frame.ambient.rgb;
	for (int i = 0; i != frame.light_info.x; ++i)
	{
		// Lights that cannot reach the point add nothing.
		Light l = lights[i];
		float attenuation = LightAttenuation(l, ws_pos);
		if (attenuation <= 0.0f)
			continue;

		light += l.colour.rgb * (l.colour.a * attenuation / (0.5f * tau));
	}
	return light;
}

// Produce the stock RayCast geometry-shader input from a generated model-space position.
View3DRayCastVertexOut View3DProceduralRayCastVertex(float4 ms_vert, View3DRayCastNugget nugget)
{
	// Match the stock RayCast model-to-world transform contract.
	View3DRayCastVertexOut output = (View3DRayCastVertexOut)0;
	output.ws_vert = View3DProceduralWorldPosition(ms_vert, nugget.m2o, nugget.o2w);
	return output;
}

// Produce the stock ShadowMap pixel input from caller-generated model-space surface data.
// 'instance_id' is the SV_InstanceID of the vertex. Each instance of a shadow draw renders into a different shadow view.
View3DShadowVertexOut View3DProceduralShadowVertex(
	float4 ms_vert,
	float4 diff,
	float2 tex0,
	uint instance_id,
	View3DShadowDrawViews draw,
	StructuredBuffer<View3DShadowView> views,
	View3DShadowElement nugget)
{
	// Match the stock shadow view selection, tint, and texture-coordinate contract.
	View3DShadowVertexOut output = (View3DShadowVertexOut)0;
	uint view = draw.views[instance_id / 4][instance_id % 4];
	output.ss_vert = mul(View3DProceduralWorldPosition(ms_vert, nugget.m2o, nugget.o2w) - views[view].ws_origin, views[view].rw2s);
	output.diff = diff * nugget.tint;
	output.tex0 = mul(float4(tex0, 0, 1), nugget.tex2surf0).xy;
	output.dither = nugget.dither;
	output.viewport = view - draw.info.x;
	return output;
}

// Return the canonical invalid floating-point sentinel for a violated caller contract.
float View3DProceduralInvalidFloat()
{
	// Preserve one stable quiet-NaN bit pattern across all stage wrappers.
	return asfloat(0x7FC00000);
}

// Return an unmistakable invalid position for a failed procedural evaluation.
float4 View3DProceduralInvalidPosition()
{
	// Invalid generated geometry must not collapse onto a plausible fallback surface.
	float value = View3DProceduralInvalidFloat();
	return float4(value, value, value, value);
}

// Return the canonical diagnostic colour for a failed procedural evaluation.
float4 View3DProceduralInvalidColour()
{
	// Forward diagnostics use an opaque colour that cannot resemble ordinary terrain output.
	return float4(1, 0, 1, 1);
}

#endif
