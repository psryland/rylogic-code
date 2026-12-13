//*********************************************
// View 3d
//  Copyright (c) Rylogic Ltd 2022
//*********************************************
// Per-frame constant buffer definition for forward shaders. Separate from forward_cbuf.hlsli so that procedural shaders
// for other stages can use the frame constants without the forward per-element definitions.
// This file is included from C++ source as well
#ifndef PR_VIEW3D_SHADER_FORWARD_FRAME_CBUF_HLSL
#define PR_VIEW3D_SHADER_FORWARD_FRAME_CBUF_HLSL
#include "view3d-12/src/shaders/hlsl/types.hlsli"
#include "view3d-12/src/shaders/hlsl/lighting/lighting_cbuf.hlsli"
#include "view3d-12/src/shaders/hlsl/sky/cloud_cbuf.hlsli"

// The low cloud accumulated over frames by the cloud sky's shader (see ICloudSky). The sky shader reads the previous frame's history and writes this frame's.
struct SkyHistory
{
	// The previous frame's world to screen transform, used to find where a cloud point was on screen in that frame.
	row_major float4x4 prev_w2s;

	// The viewport of both frames, in pixels: (x, y, width, height).
	float4 viewport;

	// How far the low cloud moved with the wind since the previous frame, in world units in the atmosphere frame, the offset along each march step
	// for this frame in [0,1), and 1 when the history holds the previous frame, otherwise 0.
	float2 cloud_shift;
	float frame_jitter;
	float valid;

	// 1 when the low cloud is accumulated over frames, otherwise 0.
	int enabled;
	int pad0, pad1, pad2;
};

// The plane whose reflection is projected from the rendered scene. See reflection_plane.hlsl.
struct ReflectionPlane
{
	// xyz = the plane's unit normal, w = its distance from the origin along the normal.
	float4 plane;

	// The viewport the reflection was projected into, in pixels: (x, y, width, height).
	float4 viewport;

	// 1 when the projected reflection is available, otherwise 0.
	int enabled;
	int pad0, pad1, pad2;
};

// Constants per frame.
struct CBufFrame// :reg(b0)
{
	// Camera transform
	Camera cam;
	
	// Scene lighting. The lights themselves are in the 'g_lights' structured buffer.
	float4 ambient;    // .rgb = scene-wide ambient light colour
	int4 light_info;   // x = light count

	// Output settings
	float4 output;     // x = dither amount before 8-bit output (0 disables dithering); y = collect transparent RT reflection attributes

	// Scene-wide surface wetness. xyz = the world-space unit up direction, w = how wet surfaces are, in [0,1]. 0 leaves PBR surfaces unchanged.
	float4 wetness;

	// The height limit of the wetness. x = the height along the wetness up direction at and below which surfaces are fully wet, y = the distance
	// above it over which wetness fades to dry (> 0). zw are unused.
	float4 wetness_ceiling;

	// EnvMap
	EnvMap env_map;

	// Projected textures
	ProjTexture proj_tex;

	// The procedural sky's cloud field, for cloud shadows on the scene. 'clouds.shadow_strength' is 0 when there are no cloud shadows.
	CloudConstants clouds;

	// The procedural sky's low cloud history. 'sky_history.enabled' is 0 when frames are not accumulated.
	SkyHistory sky_history;

	// The projected planar reflection. 'reflection_plane.enabled' is 0 when there is none.
	ReflectionPlane reflection_plane;

	// Maps the clip positions of the per-element object to screen transforms, which are made for the scene camera, into the clip space of 'cam'.
	// It is the identity unless another camera replaces the scene camera, such as the mirror camera of the planar reflection.
	row_major float4x4 clip_remap;
};

#endif
