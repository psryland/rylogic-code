//*********************************************
// Physics Engine
//  Copyright (C) Rylogic Ltd 2026
//*********************************************
#ifndef PR_PHYSICS_SHAPE_CONTACT_FEATURE_HLSLI
#define PR_PHYSICS_SHAPE_CONTACT_FEATURE_HLSLI
#include "physics/src/compute/physics_types.hlsli"

#ifdef __cplusplus
namespace pr::physics {
#endif

// Sine of the angular tolerance used by the CPU cylinder support features in pr/collision/shape_cylinder.h.
static const float GpuCylinderFeatureTol = 1e-3f;

// Return whether a support direction selects the cylinder's side line rather than a cap or rim point.
odr bool CylinderSideFeature(float axial, float direction_length)
{
	// Both ends of the side line support a direction perpendicular to the cylinder axis.
	return abs(axial) <= GpuCylinderFeatureTol * direction_length;
}

// Rolling support in the owning body's frame: xyz is the allowed unit rolling axis, or zero for unrestricted rolling; w is the lever arm in metres.
odr float4 ContactRollingSupport(in_(GpuShape) shape, float3 normal_rb)
{
	// A cylinder can roll around its curved rim even when its axis is not exactly tangent to the ground, but tipping across that rim stays unbraked.
	switch (shape.type)
	{
		case SHAPE_SPHERE: return float4(0, 0, 0, shape.data.x);
		case SHAPE_LINE: return float4(0, 0, 0, shape.data.y); // Capsule side and hemispherical ends have the same radius.
		case SHAPE_CYLINDER:
		{
			// Cross products keep the projected axis tangent and exactly zero for parallel cap normals, even when unit lengths round down.
			// Its radial support vanishes on a cap and reaches the cylinder radius on its side.
			float3 direction = cross(normal_rb, cross(shape.s2rb[2].xyz, normal_rb));
			float radial = length(direction);
			return radial > 0.0f ? float4(direction / radial, shape.data.y * radial) : float4(0, 0, 0, 0);
		}
		default: return float4(0, 0, 0, 0); // Flat faces, edges and vertices tip through ordinary normal contacts.
	}
}

#ifdef __cplusplus
}
#endif
#endif
