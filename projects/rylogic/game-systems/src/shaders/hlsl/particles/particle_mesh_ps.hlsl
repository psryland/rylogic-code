//************************************
// Game Systems
//  Copyright (c) Rylogic Ltd 2026
//************************************
// Forward pixel shaders of the stock mesh particle type (see particle_mesh.hlsli). Mesh particles are small rough pieces such as chips, grit and
// leaves, so they are shaded with the stock simple-material shading but without specular highlights. Flat faces would otherwise flash white
// whenever they turn towards a light.
#include "pr/view3d-12/shaders/forward_pixel.hlsli"

// Shade one pixel of a mesh particle as a matte surface.
float4 MeshShade(inout PSIn In, bool is_front_face)
{
	// Diffuse and ambient lighting only.
	g_specular_scale = 0.0f;
	return ForwardShade(In, is_front_face).diff;
}
VIEW3D_FORWARD_PIXEL_ENTRY_POINTS(Mesh, MeshShade)
