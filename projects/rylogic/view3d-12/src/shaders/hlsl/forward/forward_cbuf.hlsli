//*********************************************
// View 3d
//  Copyright (c) Rylogic Ltd 2022
//*********************************************
// Constant buffer definitions for forward shaders.
// This file is included from C++ source as well
#ifndef PR_VIEW3D_SHADER_FORWARD_CBUF_HLSL
#define PR_VIEW3D_SHADER_FORWARD_CBUF_HLSL
#include "view3d-12/src/shaders/hlsl/types.hlsli"
#include "view3d-12/src/shaders/hlsl/forward/forward_frame_cbuf.hlsli"

// The index of the current draw's entry in the element constants table. Provided as a root constant.
struct CBufElement// :reg(b1)
{
	uint index;
};

// Constants per drawlist element. The render step uploads one entry per drawlist element as a structured buffer (t17).
struct ElementConstants
{
	// Sync with:
	//   View3DForwardElement in pr/view3d-12/shaders/procedural_vertex.hlsli

	// x = Model flags - See types.hlsli
	// y = Texture flags
	// z = Alpha flags
	// w = Instance Id
	int4 flags;

	// Object transform
	row_major float4x4 m2o; // model to object space
	row_major float4x4 o2w; // object to world
	row_major float4x4 o2s; // object to screen
	row_major float4x4 n2w; // model-space normal to world, including m2o; normalize after interpolation

	// Texture2D
	row_major float4x4 tex2surf0; // texture to surface transform

	// Tinting
	float4 tint; // object tint colour
	float4 colour_blend; // linear override RGB; w = surface blend amount

	// EnvMap
	float env_reflectivity; // Environment map reflectivity when viewed straight on (rises to 1 at grazing angles)

	// Screen-door dither word of the object (see 'pr/view3d-12/shaders/population.hlsli'). Zero draws every pixel.
	uint dither;
	// Emission
	float emissive_scale; // Per-instance multiplier of the material emissive colour

	// Soft intersections
	float soft_depth; // View depth over which transparent fragments fade out in front of the opaque scene, and weighted fragments also in front
	                  // of the nearest sorted transparent layer. Zero means hard intersections

	// Additive light
	float additive_fraction; // Fraction of a weighted fragment's light that adds to the scene rather than blending over it. Zero is a normal blend
	uint3 pad0;
};

// Constants used for radial fading.
struct CBufFade// :reg(b2)
{
	// The centre of the fade region. Set to (0,0,0,0) to use the camera position
	float4 fade_centre;
	
	// x = Fade starting radius
	// y = Fade ending radius
	float2 fade_radius;

	// 0 = Spherical fade
	// 1 = Cylindrical fade
	int fade_type;
	int pad0;
};

// Constants used for screen space geometry shaders.
struct CBufScreenSpace// :reg(b3)
{
	float2 screen_dim; // x = screen width, y = screen height, 
	float2 size;       // x = width in pixels, y = height in pixels
	int depth;         // True if depth scaling should be used
	int pad0;
	int pad1;
	int pad2;
};

// Constants for physically based materials.
struct CBufPbrSurface// :reg(b4)
{
	float4 base_colour;                // Linear base-colour factor
	float4 emissive;                   // Linear emissive factor
	TexXForm base_colour_uv_transform; // Transform applied to the base-colour texture coordinates
	TexXForm metallic_uv_transform;    // Transform applied to the metallic texture coordinates
	TexXForm roughness_uv_transform;   // Transform applied to the roughness texture coordinates
	TexXForm emissive_uv_transform;    // Transform applied to the emissive texture coordinates
	TexXForm normal_uv_transform;      // Transform applied to the normal-map texture coordinates
	float metallic;                    // Metallic factor
	float roughness;                   // Roughness factor
	float normal_scale;                // Normal-map X/Y scale
	float alpha_cutoff;                // Alpha cutoff threshold used when alpha_mode = 1 (mask)
	int alpha_mode;                    // 0 = opaque, 1 = mask, 2 = blend
	int texture_flags;                 // Bit flags describing per-slot texture interpretation
	int metallic_channel;              // Channel index used by the metallic scalar texture
	int roughness_channel;             // Channel index used by the roughness scalar texture
	int base_colour_texcoord;          // Shader texture-coordinate lane used by the base-colour texture
	int metallic_texcoord;             // Shader texture-coordinate lane used by the metallic texture
	int roughness_texcoord;            // Shader texture-coordinate lane used by the roughness texture
	int emissive_texcoord;             // Shader texture-coordinate lane used by the emissive texture
	int normal_texcoord;               // Shader texture-coordinate lane used by the normal-map texture
	int texcoord_count;                // Number of optional texture-coordinate lanes bound for this draw
	int tint_mask_texcoord;            // Shader texture-coordinate lane used by the tint-mask texture
	int pad1;

	// GPU procedural surface data. Coordinate rows transform object-space positions into cell-local noise coordinates.
	float4 procedural_colour0;
	float4 procedural_colour1;
	float4 procedural_colour2;
	float4 procedural_colour3;
	float4 procedural_coord_x;
	float4 procedural_coord_y;
	float4 procedural_coord_z;
	int4 procedural_cell_seed;         // xyz = wrapped base cell, w = deterministic seed
	float4 procedural_params0;         // x = enabled, y = normal strength, z/w = roughness min/max
	float4 procedural_params1;         // x = detail, y = warp

	// Near detail layer. Its rows and cell use the same split coordinate form as the base layer, but at the near feature scale.
	float4 procedural_near_x;
	float4 procedural_near_y;
	float4 procedural_near_z;
	int4 procedural_near_cell;         // xyz = wrapped near cell, w unused
	float4 procedural_params2;         // x = near normal strength, y/z = near fade start/end distance, w = near cells per base cell

	// Tint mask. Placed last so the offsets of the fields above stay the same.
	TexXForm tint_mask_uv_transform;   // Transform applied to the tint-mask texture coordinates
};

// Constants used for diagnostic shaders.
struct CBufDiag// :reg(b5)
{
	float4 colour;
	float length;
	int pad0;
	int pad1;
	int pad2;
};

// Constants for the detail-normal pixel shader variants. See materials::DetailNormals.
#define DetailNormalsMaxLayers 4
struct CBufDetailNormals// :reg(b7)
{
	float4 row_u[DetailNormalsMaxLayers]; // u = dot(ws.xyz, row_u.xyz) + row_u.w
	float4 row_v[DetailNormalsMaxLayers]; // v = dot(ws.xyz, row_v.xyz) + row_v.w
	float4 height_scale;                  // World height per unit of map height, per layer
	float4 weight_noise;                  // Amount in [0,1] by which world noise varies each layer's weight
	float4 noise_frequency;               // Noise cells per texture unit, per layer
	float4 warp;                          // Largest shift of each layer's texture coordinates by world noise, in texture units
	float4 surface;                       // x = base slope variance added to every fragment
	float4 strength_row_u;                // Strength-map u = dot(ws.xyz, strength_row_u.xyz) + strength_row_u.w
	float4 strength_row_v;                // Strength-map v = dot(ws.xyz, strength_row_v.xyz) + strength_row_v.w
	int4 info;                            // x = layer count, y = 1 when a strength map is bound, z = 1 to show the height strength as colour
};

#endif
