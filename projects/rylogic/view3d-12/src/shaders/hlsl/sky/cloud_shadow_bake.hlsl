//*********************************************
// View 3d
//  Copyright (c) Rylogic Ltd 2026
//*********************************************
// Bakes the clouds' sun shadow over an area of the shadow plane (see CloudSunShadowPlane), so that the scene's shaders read one texel
// instead of finding the shadow from the cloud field for each vertex or pixel.
#include "view3d-12/src/shaders/hlsl/types.hlsli"
#include "view3d-12/src/shaders/hlsl/sky/cloud_field.hlsli"

struct CBufCloudShadowBake
{
	CloudConstants clouds; // The frame's cloud field. 'shadow_area' is the area to bake
	float4 cam;            // xy = camera position in the atmosphere frame
};

// Resources. The cloud field reads the weather map at t19 and the cloud noise at t20.
ConstantBuffer<CBufCloudShadowBake> g_cb : register(b0);
RWTexture2D<float> g_shadow : register(u0);

// Compute shader entry point
numthreads(CSCloudShadowBake, 8, 8, 1)
void CSCloudShadowBake(uint3 DTid : SV_DispatchThreadID)
{
	// Threads beyond the map edge have no texel
	if (DTid.x >= PR_SKY_CLOUD_SHADOW_MAP_SIZE || DTid.y >= PR_SKY_CLOUD_SHADOW_MAP_SIZE)
		return;

	// Each texel holds the shadow at its centre, so filtered reads between texel centres match the direct result at the centres.
	CloudConstants clouds = g_cb.clouds;
	float2 uv = (DTid.xy + 0.5) / PR_SKY_CLOUD_SHADOW_MAP_SIZE;
	float2 plane_xy = clouds.shadow_area.xy + uv / clouds.shadow_area.zw;
	g_shadow[DTid.xy] = CloudSunShadowAt(clouds, plane_xy, CloudLowerScale(clouds, g_cb.cam.xy));
}
