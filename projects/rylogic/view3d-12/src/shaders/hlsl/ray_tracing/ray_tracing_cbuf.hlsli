//*********************************************
// View 3d
//  Copyright (c) Rylogic Ltd 2022
//*********************************************
// Constant buffer definitions for ray tracing shaders.
// This file is included from C++ source as well
#ifndef PR_VIEW3D_SHADER_RAY_TRACING_CBUF_HLSLI
#define PR_VIEW3D_SHADER_RAY_TRACING_CBUF_HLSLI
#include "view3d-12/src/shaders/hlsl/types.hlsli"
#include "view3d-12/src/shaders/hlsl/lighting/lighting_cbuf.hlsli"

static const int RayTracingMode_Diagnostic = 0;
static const int RayTracingMode_HardShadows = 1;
static const int RayTracingMode_Reflections = 2;
static const int RayTracingMode_Caustics = 3;
static const int RayTracingMode_ReflectionsAndCaustics = 4;

static const int RayTracingOption_AlphaReflections = 0x01;

static const int RayTracingInstanceMask_Default = 0x01;
static const int RayTracingInstanceMask_Caustic = 0x02;
static const int RayTracingInstanceMask_All = 0xFF;

static const int RayTracingGeometryFlag_HasGeometry = 0x01;
static const int RayTracingGeometryFlag_HasNormals = 0x02;
static const int RayTracingGeometryFlag_Index16 = 0x04;
static const int RayTracingGeometryFlag_Index32 = 0x08;
static const int RayTracingGeometryFlag_HasColours = 0x10;

static const int RayTracingMaterialFlag_Reflective = 0x01;
static const int RayTracingMaterialFlag_Transmissive = 0x02;
static const int RayTracingMaterialFlag_AlphaBlend = 0x04;
static const int RayTracingMaterialFlag_BaseTexture = 0x08;
static const int RayTracingMaterialFlag_BaseTextureSrgb = 0x10;
static const int RayTracingMaterialFlag_EmissiveTexture = 0x20;
static const int RayTracingMaterialFlag_EmissiveTextureSrgb = 0x40;
static const int RayTracingMaterialFlag_ColourBlendMask = 0x80;

static const int RayTracingMaterialTextureLimit = 4096;

// Distinct texture-slot samplers referenced by RT materials. Each index must fit the 8-bit lanes of 'RayTracingMaterial.flags.z'.
static const int RayTracingMaterialSamplerLimit = 64;

// Source texture-coordinate channels must fit the 32-bit 'RayTracingGeometry.flags.w' channel mask.
static const int RayTracingTexCoordChannelLimit = 32;

// Material data for one TLAS instance geometry.
struct RayTracingMaterial
{
	float4 diffuse;
	float4 colour_blend; // Per-instance linear RGB override and blend amount
	float4 emissive;

	// x = reflectivity, y = transmission, z = index of refraction, w = approximate thickness
	float4 optics;

	// x = RayTracingMaterialFlag_*,
	// y = source texture-coordinate channel per texture (bits 0-7 base colour, 8-15 emissive, 16-23 colour-blend mask),
	// z = RT sampler-table index per texture, packed the same way as 'y', w = reserved
	uint4 flags;

	// x = base-colour texture index, y = emissive texture index, z = linear colour-blend mask texture index, w = reserved
	int4 textures;

	// Effective UV transforms for the base-colour, emissive, and colour-blend mask textures.
	// Channel 0 transforms include the texture-to-surface transform that raster shading applies to TEXCOORD_0.
	TexXForm base_uv;
	TexXForm emissive_uv;
	TexXForm mask_uv;
};

// Vertex data copied into a packed RT shading buffer.
struct RayTracingVertex
{
	float4 position;
	float4 colour;
	float4 normal;
	float2 tex0;
	int2 idx0;
};

// Geometry metadata for one TLAS instance geometry, indexed using InstanceID() + GeometryIndex().
struct RayTracingGeometry
{
	// x = vertex offset, y = vertex base, z = index offset, w = index count
	uint4 ranges;

	// x = RayTracingGeometryFlag_*, y = vertex count,
	// z = offset of this geometry's packed texture coordinates in 'g_texcoords',
	// w = bit mask of the source texture-coordinate channels (>= 1) packed for this geometry. Channels are packed in ascending
	//     order, each as 'vertex count' consecutive float2 values.
	uint4 flags;

	// Transform interpolated model-space normals into world space.
	row_major float4x4 normal_to_world;
};

// Constants per ray tracing dispatch.
struct CBufFrame// :reg(b0)
{
	// Camera transform
	Camera cam;

	// Screen to world projection
	row_major float4x4 s2w;

	// Scene lighting. The lights themselves are in the 'g_lights' structured buffer.
	float4 ambient;    // .rgb = scene-wide ambient light colour
	int4 light_info;   // x = light count, y = index of the key directional light used for hard shadows and caustics (-1 = none)

	// x = aspect, y = vertical FOV, z = focus distance, w = orthographic flag
	float4 camera;

	// x = near clip, y = far clip, zw = lens shift of the projection centre in normalised screen space
	float4 clip;

	// x = shadow strength, y = minimum shadow-ray bias
	float4 shadow;

	// x = reflection strength, y = minimum reflection-ray bias, z = maximum reflection bounces, w = minimum reflection throughput
	float4 reflection;

	// x = caustic strength, y = minimum caustic-ray bias, z = projected caustic pattern scale, w = glass thickness approximation
	float4 caustic;

	// x = RayTracingMode_*, y = material count, z = geometry count, w = RayTracingOption_*
	int4 options;
};

#endif
