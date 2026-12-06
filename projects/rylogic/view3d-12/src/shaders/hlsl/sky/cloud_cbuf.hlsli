//************************************
// View 3d
//  Copyright (c) Rylogic Ltd 2026
//************************************
// Cloud field constants shared by the procedural sky and the scene lighting, so cloud shadows match the visible clouds.
// This file is included from both HLSL and C++ source. C++ includers provide the enclosing namespace (see common.h).
#ifndef PR_VIEW3D_CLOUD_CBUF_HLSLI
#define PR_VIEW3D_CLOUD_CBUF_HLSLI
#include "pr/hlsl/interop.hlsli"

// Cloud layer parameters shared by the CPU and the shader: (altitude, noise tile size along the wind, noise tile size across the wind, wind speed multiplier).
// Altitudes and tile sizes are in world units (assumed metres). One tile of the cloud noise texture spans about eight cloud masses.
// Longer tiles along the wind stretch the clouds into streaks that follow it: strongly for cirrus, moderately for mid-level cloud, slightly for cumulus.
// Lower layers move faster to give parallax.
#define PR_SKY_CLOUD_LAYER0 1500.0f, 22000.0f, 18000.0f, 1.00f
#define PR_SKY_CLOUD_LAYER1 4000.0f, 14000.0f, 6000.0f, 0.60f
#define PR_SKY_CLOUD_LAYER2 9000.0f, 72000.0f, 14400.0f, 0.35f

// Storm cloud hangs lower: as the cover above the camera rises from PR_SKY_CLOUD_LOWER_START to 1, the low and mid layers drop to
// PR_SKY_CLOUD_LOWER_SCALE times their altitude. Cirrus keeps its altitude.
#define PR_SKY_CLOUD_LOWER_START 0.9f
#define PR_SKY_CLOUD_LOWER_SCALE (1.0f / 3.0f)

// Cirrus forms in strong winds aloft. It is absent below PR_SKY_CIRRUS_WIND_MIN and reaches its full cover at PR_SKY_CIRRUS_WIND_FULL (m/s).
#define PR_SKY_CIRRUS_WIND_MIN 15.0f
#define PR_SKY_CIRRUS_WIND_FULL 25.0f

// Mid-level cloud starts as faint, sparse patches at any cover, and reaches its full opacity at this cover.
#define PR_SKY_MID_CLOUD_FULL_COVER 0.7f

// The maximum number of lightning flashes the sky shows at once.
#define PR_SKY_LIGHTNING_MAX 4

// The width and height, in texels, of the tileable cloud noise texture.
#define PR_SKY_CLOUD_NOISE_SIZE 512

// Layer offsets are in noise tiles. The shader samples the noise at whole-number multiples and quarter fractions of the offset, so all samples
// repeat after PR_SKY_CLOUD_PERIOD tiles, and the CPU wraps the offsets at this period without visible jumps.
#define PR_SKY_CLOUD_PERIOD 4

// Cloud shapes change as a second noise sample drifts across the first. The drift repeats every PR_SKY_CLOUD_EVOLVE_PERIOD units, so the CPU
// wraps the evolution phase at this period. PR_SKY_CLOUD_EVOLVE_RATE is the change rate (units per second) in still air; wind adds to it.
#define PR_SKY_CLOUD_EVOLVE_PERIOD 2
#define PR_SKY_CLOUD_EVOLVE_RATE 0.0003f

// The CPU wraps the time it passes to the shader at this period (seconds). Time-based effects must repeat exactly over this period.
#define PR_SKY_TIME_PERIOD 60.0f

// Planet radius in world units (assumed metres). Cloud layers are spherical shells, so they curve down to meet the horizon.
#define PR_SKY_PLANET_RADIUS 6371000.0f

// The fraction of a weather map's area, at each edge, over which its cover fades to the default cover. Shared with WeatherMap::CoverAt.
#define PR_SKY_WEATHER_EDGE_FADE 0.1f

// The baked sun shadow map (see CloudSunShadow): its width and height in texels, and the size of one texel in world units (assumed metres).
// The shadow reads the cloud noise at a coarse mip level whose texels span about 100 m or more, so 32 m texels keep all of its detail.
#define PR_SKY_CLOUD_SHADOW_MAP_SIZE 512
#define PR_SKY_CLOUD_SHADOW_TEXEL 32.0f

// The state of the cloud field for one frame. Positions and directions are in the atmosphere frame (Z up) unless stated otherwise.
struct CloudConstants
{
	// Sun direction in the atmosphere frame (normalised, points toward the sun).
	float4 sun_direction;

	// The default cloud cover in [0,1], nonzero when a weather map is bound, the weight of wind frame 1 in [0,1] (see 'frame_axes'),
	// and the strength of cloud shadows on the scene in [0,1] (0 = no cloud shadows).
	float cover;
	float has_weather;
	float frame_blend;
	float shadow_strength;

	// The clouds are drawn in two wind frames, each with its x axis along a wind direction, so stretched clouds streak along that direction.
	// Frame 1 follows the wind. Frame 0 is the frame it replaced, which fades out while frame 1 fades in. Frame 0 is unused when 'frame_blend' is 1.
	// xy = frame 0's x axis, zw = frame 1's x axis, as unit vectors in the atmosphere frame.
	float4 frame_axes;

	// Cloud layer offsets in noise tiles of each wind frame, in (-PR_SKY_CLOUD_PERIOD, PR_SKY_CLOUD_PERIOD). xy = frame 0, zw = frame 1.
	float4 offsets[3];

	// A bit mask where bit i hides cloud layer i, the wind speed (world units per second, assumed m/s),
	// and nonzero when a baked sun shadow map covers 'shadow_area' (see CloudSunShadow).
	uint hidden_layers;
	float wind_speed;
	float shadow_map;
	float pad0;

	// Cloud evolution phase per layer (xyz) in [0, PR_SKY_CLOUD_EVOLVE_PERIOD).
	float4 evolve;

	// Weather map area in the atmosphere frame: xy = area minimum, zw = 1 / area size.
	float4 weather_area;

	// The area of the baked sun shadow map, in the shadow plane of the atmosphere frame (see CloudSunShadowPlane): xy = area minimum, zw = 1 / area size.
	// Only used when 'shadow_map' is nonzero.
	float4 shadow_area;

	// Direction transform from the scene frame into the atmosphere frame. It is a rotation, so it also maps positions about the scene origin.
	row_major float4x4 world_to_sky;
};

#endif
