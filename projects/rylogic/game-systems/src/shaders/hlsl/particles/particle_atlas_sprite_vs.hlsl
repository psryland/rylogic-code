//************************************
// Game Systems
//  Copyright (c) Rylogic Ltd 2026
//************************************
// Vertex shader of the stock atlas sprite particle type. Each instance draws one ParticleAtlasSpriteRecord as a camera-facing quad that shows one cell
// of the batch's texture atlas (see particle_atlas_sprite.hlsli). The quad's anchor point is at the record's position, and the quad turns on screen so
// that the bottom of its cell is towards the base of the sprite's up direction. Record positions are in the object's space and sizes are in world units.
// The texture coordinates are the position within the cell, and 'idx0.x' is the record's index, so the atlas sprite pixel shader can read the record
// to find the cell, distortion and erosion (see particle_atlas_sprite_ps.hlsl). A record with zero alpha draws no pixels.
#include "pr/view3d-12/shaders/procedural_vertex.hlsli"
#include "pr/view3d-12/shaders/indirect_instances.hlsli"
#include "pr/game-systems/particles/particle_atlas_sprite.hlsli"

ConstantBuffer<View3DForwardFrame> g_frame : register(VIEW3D_FORWARD_FRAME_REGISTER);
ConstantBuffer<View3DElementIndex> g_element : register(VIEW3D_FORWARD_ELEMENT_INDEX_REGISTER);
StructuredBuffer<View3DForwardElement> g_elements : register(VIEW3D_FORWARD_ELEMENTS_REGISTER);
StructuredBuffer<Light> g_lights : register(VIEW3D_FORWARD_LIGHTS_REGISTER);
static const View3DForwardElement g_nugget = g_elements[g_element.index];

// The particle system's records buffer, one ParticleAtlasSpriteRecord per instance.
ByteAddressBuffer g_records : register(VIEW3D_PROCEDURAL_BUFFER0_REGISTER);

// The records that the view may see, as indices into 'g_records'.
ByteAddressBuffer g_instances : register(VIEW3D_INDIRECT_INSTANCES_REGISTER);

// Generate one vertex of the sprite drawn by 'instance_id'. 'vertex_id' is the logical vertex, 0-3.
View3DForwardVertexOut Generate(uint vertex_id, uint instance_id)
{
	// Read the record.
	uint index = View3DIndirectInstance(g_instances, instance_id);
	uint offset = index * 32;
	float4 pos_size = asfloat(g_records.Load4(offset + 0));
	float4 colour = ParticleUnpackColour(g_records.Load(offset + 16));
	uint axis_grid = g_records.Load(offset + 28);

	// The corners go anticlockwise from the bottom left, in the quad's own frame with y towards the top of the cell. The bottom edge is at y = 0, and
	// the quad moves down by its anchor height so the anchor point is at the record's position. The texture coordinates are within the cell, with v
	// down from the top of the cell.
	float anchor = float(axis_grid >> 28) * 0.125f;
	float2 local = float2(vertex_id == 1 || vertex_id == 2 ? 1.0f : -1.0f, vertex_id >= 2 ? 1.0f : 0.0f);
	float2 cell_uv = float2(0.5f + 0.5f * local.x, 1.0f - local.y);
	float2 shape = float2(0.5f * local.x, local.y - anchor) * pos_size.w;

	// The quad's up on screen is the up direction projected onto the view plane. When the up direction points along the view direction it has no
	// direction on screen, so the quad is upright on screen instead.
	float3 axis_ws = mul(mul(float4(ParticleUnpackAxis(axis_grid & 0xFFFF), 0.0f), g_nugget.m2o), g_nugget.o2w).xyz;
	float2 up_cs = float2(dot(axis_ws, g_frame.cam.c2w[0].xyz), dot(axis_ws, g_frame.cam.c2w[1].xyz));
	float up_len = length(up_cs);
	up_cs = up_len > 1e-3f ? up_cs / up_len : float2(0.0f, 1.0f);
	float2 right_cs = float2(up_cs.y, -up_cs.x);
	float2 offset_cs = shape.x * right_cs + shape.y * up_cs;

	// Offset from the anchor point in world space so the quad faces the camera.
	View3DForwardVertexOut output = View3DProceduralForwardVertex(float4(pos_size.xyz, 1.0f), float4(0.0f, 0.0f, 0.0f, 0.0f), colour, cell_uv, float2(float(index), 0.0f), g_frame, g_nugget);
	output.ws_vert.xyz += offset_cs.x * g_frame.cam.c2w[0].xyz + offset_cs.y * g_frame.cam.c2w[1].xyz;
	output.ws_norm = float4(g_frame.cam.c2w[2].xyz, 0.0f);
	output.ss_vert = mul(output.ws_vert, g_frame.cam.w2s);
	output.clip_distance = dot(output.ws_vert, g_frame.clip_plane);

	// A fully transparent sprite adds nothing to the image, so its corners all collapse to one point and the quad covers no pixels. Sprites whose
	// curve hides them for part of their lives then cost no fill while hidden.
	if (colour.a == 0.0f)
		output.ss_vert = float4(0.0f, 0.0f, 0.0f, 1.0f);

	return output;
}

// Entry point for self-lit sprites, whose colour is drawn as it is.
View3DForwardVertexOut Main(uint vertex_id : SV_VertexID, uint instance_id : SV_InstanceID)
{
	// The generated vertex is final.
	return Generate(vertex_id, instance_id);
}

// Entry point for lit sprites, whose colour is scaled by the scene light at each vertex, so they darken at night and brighten near lights.
View3DForwardVertexOut MainLit(uint vertex_id : SV_VertexID, uint instance_id : SV_InstanceID)
{
	// Light the generated vertex's colour without changing its transparency.
	View3DForwardVertexOut output = Generate(vertex_id, instance_id);
	output.diff.rgb = saturate(output.diff.rgb * View3DProceduralVertexLight(g_lights, g_frame, output.ws_vert));
	return output;
}
