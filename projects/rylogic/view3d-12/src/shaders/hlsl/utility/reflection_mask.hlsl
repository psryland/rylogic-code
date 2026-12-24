//*********************************************
// View 3d
//  Copyright (c) Rylogic Ltd 2026
//*********************************************
// Masks the pixels of the reflection's mirror view that no surface on the reflection plane can show (see reflection_plane.hlsl).
// The mirror view's pixel at (x, y) holds the reflection seen at the main view's pixel (x, y) / scale relative to the viewport, where 'scale' is
// the mirror view's resolution as a fraction of the viewport's, because a point on the plane is its own mirror image. A main view pixel can show the plane only when the plane is in front of the visible surface. The camera is above
// the plane, so that is the case exactly when the visible surface is below the plane, or when the pixel shows the sky below the plane's horizon.
//
// The mask draws one full-screen triangle into the mirror view's depth after the depth is cleared and before the scene is drawn. It writes the
// nearest depth to every pixel that no nearby main view pixel shows the plane at, so the depth test rejects the scene's fragments there. Pixels
// near the plane's outline stay open too, because waves bend the reflected rays and read reflection texels a short distance away.
//
// Testing the main depth for every tap of every mirror pixel is costly at high resolutions, so 'CSReflectionMaskTiles' first tests each main view
// pixel once and marks the square tiles of 'ReflectionMaskTileSize' pixels that hold any pixel showing the plane. The mask then reads the tile under
// each tap instead of the depth. A tile is marked when any of its pixels shows the plane, so the mask opens a superset of the pixels that testing
// each pixel would open. The extra open pixels lie within one tile of the exact outline.
#include "view3d-12/src/shaders/hlsl/types.hlsli"

struct CBufReflectionMask
{
	row_major float4x4 s2w; // The main view's normalised device coordinates to world space
	float4 plane;           // xyz = unit normal, w = distance of the plane from the origin along the normal
	float4 cam;             // xyz = world-space camera position of the main view, w = margin in main view pixels
	float4 ndc_map;         // Viewport-relative main view pixel position p maps to normalised device position (p.x * x + y, p.y * z + w)
	float4 load;            // xy = offset from a viewport-relative main view pixel to the main depth pixel, zw = main view pixels per mirror pixel on each axis
	float4 bounds;          // xy = the lowest main depth pixel of the viewport, zw = the highest
};

// The width and height, in main view pixels, of a tile. Must match 'ReflectionPlane::MaskTileSize'.
static const int ReflectionMaskTileSize = 8;

// Resources
ConstantBuffer<CBufReflectionMask> g_cb : register(b0);
Texture2DMS<float> g_depth : register(t0);  // The main view's opaque depth. Depth is reversed, with 0 at the far plane. Read by the tile pass only
Texture2D<uint> g_tiles : register(t1);     // Non-zero for each tile that holds a main view pixel showing the plane. Read by the mask only
RWTexture2D<uint> g_tiles_out : register(u0); // The tiles, written by the tile pass

// Set by any thread of a tile pass group whose pixel shows the plane
groupshared uint gs_tile_shows_plane;

// Directions to the tested neighbours of a pixel, in units of the margin
static const float2 ReflectionMaskTaps[9] =
{
	float2(0, 0),
	float2(1, 0), float2(-1, 0), float2(0, 1), float2(0, -1),
	float2(0.7071f, 0.7071f), float2(-0.7071f, 0.7071f), float2(0.7071f, -0.7071f), float2(-0.7071f, -0.7071f),
};

// The main depth pixel under the viewport-relative position 'p', clamped to the viewport
int2 ReflectionMaskPixel(float2 p)
{
	// Main depth pixels are offset from viewport-relative positions by the viewport's top-left corner
	return clamp((int2)floor(p + g_cb.load.xy), (int2)g_cb.bounds.xy, (int2)g_cb.bounds.zw);
}

// True when the main view pixel 'pix' of the main depth shows the reflection plane
bool ShowsReflectionPlane(int2 pix)
{
	// Find the main view pixel's normalised device position
	float2 q = (float2)pix - g_cb.load.xy + 0.5f;
	float2 ndc = float2(q.x * g_cb.ndc_map.x + g_cb.ndc_map.y, q.y * g_cb.ndc_map.z + g_cb.ndc_map.w);
	float depth = g_depth.Load(pix, 0);
	float3 n = g_cb.plane.xyz;

	// A visible surface below the plane is seen through it
	if (depth > 0.0f)
	{
		float4 ws = mul(float4(ndc, depth, 1.0f), g_cb.s2w);
		return dot(n, ws.xyz / ws.w) - g_cb.plane.w < 0.0f;
	}

	// The sky is seen through the plane when the view ray points below the horizon. The far point of the ray, in homogeneous form, gives the
	// ray's direction from the camera even when it is at infinity.
	float4 far_pt = mul(float4(ndc, 0.0f, 1.0f), g_cb.s2w);
	float3 dir = (far_pt.xyz - g_cb.cam.xyz * far_pt.w) * (far_pt.w < 0.0f ? -1.0f : 1.0f);
	return dot(dir, n) < 0.0f;
}

// Cover the whole viewport at the near plane. Depth is reversed, so the nearest depth is 1.
float4 VSReflectionMask(uint vid : SV_VertexID) : SV_Position
{
	// Generate the triangle from the vertex index
	float2 t = float2((vid << 1) & 2, vid & 2);
	return float4(t * float2(2, -2) + float2(-1, 1), 1, 1);
}

// Mark each tile of the viewport that holds a main view pixel showing the plane, one thread per pixel and one group per tile
numthreads(CSReflectionMaskTiles, ReflectionMaskTileSize, ReflectionMaskTileSize, 1)
void CSReflectionMaskTiles(uint3 DTid : SV_DispatchThreadID, uint3 Gid : SV_GroupID, uint GI : SV_GroupIndex)
{
	// Start the tile unmarked
	if (GI == 0)
		gs_tile_shows_plane = 0;

	GroupMemoryBarrierWithGroupSync();

	// Test this thread's pixel. Threads beyond the viewport, in the partial tiles at its edges, have no pixel.
	int2 pix = (int2)DTid.xy + (int2)g_cb.bounds.xy;
	if (all(pix <= (int2)g_cb.bounds.zw) && ShowsReflectionPlane(pix))
		gs_tile_shows_plane = 1;

	GroupMemoryBarrierWithGroupSync();

	// One thread writes the tile's result
	if (GI == 0)
		g_tiles_out[Gid.xy] = gs_tile_shows_plane;
}

// Leave open the pixels that show the plane or are near one that does. All others keep the triangle's depth.
void PSReflectionMask(float4 ss : SV_Position)
{
	// Test the tiles under the main view pixel under this mirror pixel and its neighbours at the margin's distance
	float2 p = ss.xy * g_cb.load.zw;
	[unroll] for (int i = 0; i != 9; ++i)
	{
		// Discarding leaves the cleared depth, so the scene draws there
		int2 tile = (ReflectionMaskPixel(p + ReflectionMaskTaps[i] * g_cb.cam.w) - (int2)g_cb.bounds.xy) / ReflectionMaskTileSize;
		if (g_tiles.Load(int3(tile, 0)) != 0)
			discard;
	}
}
