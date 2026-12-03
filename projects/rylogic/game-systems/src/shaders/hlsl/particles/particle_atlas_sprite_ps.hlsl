//************************************
// Game Systems
//  Copyright (c) Rylogic Ltd 2026
//************************************
// Forward pixel shaders of the stock atlas sprite particle type (see particle_atlas_sprite.hlsli). The vertex shader passes the position within the
// sprite's cell in 'tex0' and the record's index in 'idx0.x'. This shader reads the record, moves the sampling position by the distortion, shades the
// pixel with the stock simple-material shading, then removes the eroded part of the sprite.
#include "pr/view3d-12/shaders/forward_pixel.hlsli"
#include "pr/game-systems/particles/particle_atlas_sprite.hlsli"

// The particle system's records buffer, one ParticleAtlasSpriteRecord per instance.
ByteAddressBuffer g_records : register(VIEW3D_PROCEDURAL_BUFFER0_REGISTER);

// The fraction of a cell trimmed from each edge, so that filtering does not pick up the neighbouring cells.
static const float CellInset = 0.004f;

// The size of the distortion and erosion noise, in cycles across a cell.
static const float NoiseFrequency = 3.0f;

// Smooth value noise in [0, 1]: random values at whole-number grid points, blended with a smooth curve between them.
float AtlasNoise(float2 p)
{
	// Blend the four corner values of the grid square that contains 'p'.
	float2 i = floor(p);
	float2 f = p - i;
	float2 w = f * f * (3.0f - 2.0f * f);
	int2 c = int2(i);
	float v00 = float(ParticleHash(uint(c.x) * 0x8da6b343u ^ uint(c.y) * 0xd8163841u) >> 8) * (1.0f / 16777216.0f);
	float v10 = float(ParticleHash(uint(c.x + 1) * 0x8da6b343u ^ uint(c.y) * 0xd8163841u) >> 8) * (1.0f / 16777216.0f);
	float v01 = float(ParticleHash(uint(c.x) * 0x8da6b343u ^ uint(c.y + 1) * 0xd8163841u) >> 8) * (1.0f / 16777216.0f);
	float v11 = float(ParticleHash(uint(c.x + 1) * 0x8da6b343u ^ uint(c.y + 1) * 0xd8163841u) >> 8) * (1.0f / 16777216.0f);
	return lerp(lerp(v00, v10, w.x), lerp(v01, v11, w.x), w.y);
}

// Two layers of value noise, the second twice as fine and half as strong, so the pattern is not regular. In [0, 1].
float AtlasNoise2(float2 p)
{
	// The second layer is offset so its grid points do not line up with the first.
	return (2.0f * AtlasNoise(p) + AtlasNoise(2.0f * p + float2(17.3f, 5.1f))) * (1.0f / 3.0f);
}

// Shade one pixel of an atlas sprite.
float4 AtlasSpriteShade(inout PSIn In, bool is_front_face)
{
	// Read the record's cell, distortion and erosion, and its age and scroll.
	uint offset = uint(round(In.idx0.x)) * 32;
	uint cell = g_records.Load(offset + 20);
	uint age_scroll = g_records.Load(offset + 24);
	uint axis_grid = g_records.Load(offset + 28);
	float2 grid = float2(((axis_grid >> 16) & 0x3F) + 1, ((axis_grid >> 22) & 0x3F) + 1);
	float distortion = float((cell >> 16) & 0xFF) * (0.5f / 255.0f);
	float erosion = float(cell >> 24) * (1.0f / 255.0f);
	float age_frac = f16tof32(age_scroll & 0xFFFF);
	float scroll = f16tof32(age_scroll >> 16);

	// The noise pattern moves up the cell as it scrolls, so the tip wavers like rising heat. The shift grows from zero at the bottom of the cell to
	// the full distortion at the top, so the base of the sprite stays where it is drawn. The vertical shift is half the sideways shift.
	float2 cell_uv = In.tex0;
	float2 noise_pos = float2(cell_uv.x, cell_uv.y + scroll) * NoiseFrequency;
	float height = pow(saturate(1.0f - cell_uv.y), 1.5f);
	float2 shift = float2(2.0f * AtlasNoise2(noise_pos) - 1.0f, 0.5f * (2.0f * AtlasNoise2(noise_pos + float2(31.7f, 47.9f)) - 1.0f));
	float2 sample_uv = saturate(cell_uv + distortion * height * shift);

	// Sample within the cell, away from its edges, and shade with the stock simple-material shading.
	sample_uv = sample_uv * (1.0f - 2.0f * CellInset) + CellInset;
	In.tex0 = (float2(cell & 0xFF, (cell >> 8) & 0xFF) + sample_uv) / grid;
	float4 diff = ForwardShade(In, is_front_face).diff;

	// The erosion threshold rises with the square of the age, so the sprite is whole for most of its life and burns away near its end. Comparing
	// the threshold to the texture alpha mixed with noise breaks the edge up unevenly. The soft edge avoids hard pixel steps.
	float threshold = erosion * age_frac * age_frac;
	float key = g_base_texture.Sample(g_base_sampler, In.tex0).a * lerp(1.0f, AtlasNoise(noise_pos * 1.7f + float2(3.1f, 9.4f)), 0.5f);
	diff.a *= smoothstep(threshold - 0.15f, threshold, key);
	return diff;
}
VIEW3D_FORWARD_PIXEL_ENTRY_POINTS(AtlasSprite, AtlasSpriteShade)
