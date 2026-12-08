//*********************************************
// Physics Terrain
//  Copyright (C) Rylogic Ltd 2026
//*********************************************
#ifndef PR_PHYSICS_TERRAIN_EXCLUSION_MASKS_HLSLI
#define PR_PHYSICS_TERRAIN_EXCLUSION_MASKS_HLSLI
#include "pr/hlsl/interop.hlsli"
#ifdef __cplusplus
namespace pr::physics::terrain::shared
{
	using namespace pr::hlsl;
#endif

// The physics meaning of exclusion volume selection bits (see pr/geometry/exclusion_volumes.hlsli). A volume with the terrain bit removes the terrain
// surface, and one with the water bit removes the water surface. Physics accepts only these bits.
static const uint ExclusionMaskTerrain = 1;
static const uint ExclusionMaskWater = 2;
static const uint ExclusionMaskBoth = ExclusionMaskTerrain | ExclusionMaskWater;

// Return true if 'mask' selects at least one physics surface and no other bits.
odr bool ExclusionMaskValid(uint mask)
{
	// Zero selects nothing, and unknown bits have no physics meaning.
	return mask != 0 && (mask & ~ExclusionMaskBoth) == 0;
}

#ifdef __cplusplus
}
#endif
#endif
