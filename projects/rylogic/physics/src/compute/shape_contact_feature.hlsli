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

// Rolling lever arm in metres for a leaf's support feature. The unit contact normal is in the owning rigid body's space.
odr float ContactRollingRadius(in_(GpuShape) shape, float3 normal_rb)
{
	// Curved leaves supply their own radius, independent of how far the leaf sits from its body's centre of mass.
	switch (shape.type)
	{
		case SHAPE_SPHERE: return shape.data.x;
		case SHAPE_LINE: return shape.data.y; // Capsule side and hemispherical ends have the same radius.
		case SHAPE_CYLINDER: return CylinderSideFeature(dot(shape.s2rb[2].xyz, normal_rb), 1.0f) ? shape.data.y : 0.0f;
		default: return 0.0f; // Flat faces, edges and vertices tip through ordinary normal contacts.
	}
}

#ifdef __cplusplus
}
#endif
#endif
