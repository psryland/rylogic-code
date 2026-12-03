//************************************
// Game Systems
//  Copyright (c) Rylogic Ltd 2026
//************************************
// The stock atlas sprite particle type: camera-facing sprites that show one cell of a texture atlas, which wavers and burns away over their life.
// Atlas sprites suit flames and other effects made of hand-drawn shapes.
//
// Atlas sprites move like stepped sprites (see particle_stepped_sprite.hlsli). Their emitter and state are the stepped sprite's, followed by the
// speed of their distortion, so each emitter sets how fast its sprites waver. Otherwise only how they are drawn differs:
//  - The atlas is a grid of equal cells. Each sprite shows one random cell from the type's range of cells for its whole life, so its shape never
//    jumps.
//  - A sprite's position is a point on the vertical centre line of its quad, at the type's anchor height. An anchor of zero puts the position at
//    the middle of the bottom edge, so a flame stands on the point where it burns; an anchor of one half puts it at the centre, so a puff of
//    smoke grows evenly around it. The quad's up direction is against gravity, turned on screen so that the anchor stays at the sprite's position.
//  - The quad keeps its shape. The image inside it moves instead, so the shape changes smoothly without the quad looking like a stiff card:
//     - Distortion: the pixel shader shifts where it samples the cell by a smooth noise pattern that scrolls upwards over the sprite's life. The
//       shift is zero at the bottom of the cell and largest at the top, so the base stays still while the tip wavers. The type sets the size of
//       the shift and the emitter sets how fast the pattern scrolls.
//     - Erosion: pixels whose texture alpha is below a threshold are removed, with a soft edge. The threshold rises from zero at birth to the type's
//       erosion at death, and is broken up by noise, so the sprite thins from its faint edges inwards rather than fading evenly.
//    Both are functions of the sprite's age, lifetime and seed alone, so they are the same at any tick rate.
//  - Size and colour follow the sprite curve, flicker and the emitter's birth-to-death blend, as for sprites (see ParticleSpriteMakeRecord). The
//    size is the width and height of the quad. Each sprite also scales its size by its own random factor in [1 - size_spread, 1].
//
// Batches of atlas sprites need a texture, and must use the atlas sprite pixel shaders (see View3D_ParticleAtlasSpriteShaders).
#ifndef PR_GAME_SYSTEMS_PARTICLE_ATLAS_SPRITE_HLSLI
#define PR_GAME_SYSTEMS_PARTICLE_ATLAS_SPRITE_HLSLI
#include "pr/game-systems/particles/particles.hlsli"
#include "pr/game-systems/particles/particle_sprite.hlsli"
#include "pr/game-systems/particles/particle_stepped_sprite.hlsli"

#ifdef __cplusplus
namespace pr::game_systems::particles
{
	using namespace pr::hlsl;
#endif

// How an atlas sprite type uses its atlas. Cells are numbered across each row of the atlas, starting at the top left.
struct ParticleAtlas
{
	uint columns;         // Number of cells across the atlas. [1, 64].
	uint rows;            // Number of cells down the atlas. [1, 64].
	uint first;           // The first of the cells that sprites show.
	uint count;           // Number of cells that sprites show. Positive.
	float distortion;     // Largest shift of the sampling position at the top of the cell, as a fraction of the cell's width. [0, 0.5]. Zero for none.
	float erosion;        // The alpha threshold at death. Texture alpha below it is removed. [0, 1]. Zero for none.
	float size_spread;    // Largest fraction removed from a sprite's size at random, so sprites vary in size. [0, 1). Zero for none.
	float anchor;         // Height of the sprite's position up its quad, as a fraction of the quad's height. [0, 1]. Rounded to eighths.
};

// The parameters of an atlas sprite emitter.
struct ParticleAtlasSpriteEmitter
{
	ParticleSteppedSpriteEmitter motion; // How sprites are born and move.
	float distortion_rate;               // Speed that the distortion pattern of the emitter's sprites scrolls up the cell, in cell heights per second.
	float pad0;                          // Unused. Rounds the size up to the 16 byte alignment of 'motion'.
	float pad1;
	float pad2;
};

// The state of one atlas sprite.
struct ParticleAtlasSpriteState
{
	ParticleSteppedSpriteState motion; // Position, age and appearance, as for stepped sprites.
	float distortion_rate;             // The emitter's distortion rate when the sprite was born.
	float pad0;                        // Unused. Rounds the size up to the 16 byte alignment of 'motion', so C++ and HLSL sizes agree.
	float pad1;
	float pad2;
};

// The constants of an atlas sprite type.
struct ParticleAtlasSpriteConstants
{
	ParticleSpriteConstants sprite;  // The size and colour curve and flicker. The streak is not used.
	ParticleAtlas atlas;             // The cells.
};

// What the atlas sprite vertex shader draws for one particle.
struct ParticleAtlasSpriteRecord
{
	float4 pos_size;  // xyz = The anchor point on the quad's vertical centre line. w = Width and height of the quad.
	uint colour;      // 0xAARRGGBB.
	uint cell;        // The column (bits 0-7) and row (bits 8-15) of the cell, then the distortion (bits 16-23, 0.5 * unorm8) and erosion (bits 24-31, unorm8).
	uint age_scroll;  // Half floats: the sprite's age as a fraction of its lifetime (low 16 bits), and the distortion pattern's scroll in cell heights (high 16 bits).
	uint axis_grid;   // Bits 0-15: the up direction, see ParticlePackAxis. Bits 16-21 and 22-27: the atlas's columns and rows, minus one. Bits 28-31: the anchor in eighths.
};

// The atlas sprite index list draws one quad from logical vertices 0-3.
static const uint ParticleAtlasSpriteVertexCount = 4;
static const uint ParticleAtlasSpriteIndexCount = 6;

#ifndef __cplusplus

// Make the record that the atlas sprite vertex shader draws for an atlas sprite.
ParticleAtlasSpriteRecord ParticleAtlasSpriteMakeRecord(ParticleAtlasSpriteState atlas_state, ParticleAtlasSpriteConstants c)
{
	ParticleSteppedSpriteState state = atlas_state.motion;

	// Size and colour are the sprite's, from the curve, flicker and birth-to-death blend. Each sprite keeps its own size factor for life, so it
	// varies from its neighbours without growing or shrinking.
	ParticleSpriteRecord sprite = ParticleSpriteMakeRecord(state.position, state.velocity, state.age, state.lifetime, state.seed, state.colour0, state.colour1, state.size0, state.size1, c.sprite);
	sprite.pos_size.w *= 1.0f - c.atlas.size_spread * ParticleRandom(state.seed, 18);

	// The sprite keeps one random cell of the range for its life. Stream positions from 16 are unused by the stepped sprite's motion and colour.
	ParticleAtlas atlas = c.atlas;
	uint index = atlas.first + min(uint(ParticleRandom(state.seed, 16) * float(atlas.count)), atlas.count - 1);
	uint distortion = uint(round(saturate(atlas.distortion * 2.0f) * 255.0f));
	uint erosion = uint(round(saturate(atlas.erosion) * 255.0f));
	uint cell = (index % atlas.columns) | ((index / atlas.columns) << 8) | (distortion << 16) | (erosion << 24);

	// The distortion pattern starts at a random place so neighbouring sprites do not waver in step. The start is kept small so the half float
	// scroll stays precise.
	float age_frac = saturate(state.age / state.lifetime);
	float scroll = 8.0f * ParticleRandom(state.seed, 17) + atlas_state.distortion_rate * state.age;

	// The up direction is against gravity. Without gravity, up is the object's z axis.
	float3 gravity = g_environment.gravity;
	float3 axis = dot(gravity, gravity) > 0.0f ? -normalize(gravity) : float3(0, 0, 1);

	ParticleAtlasSpriteRecord record;
	record.pos_size = sprite.pos_size;
	record.colour = sprite.colour;
	record.cell = cell;
	record.age_scroll = f32tof16(age_frac) | (f32tof16(scroll) << 16);
	record.axis_grid = ParticlePackAxis(axis) | ((atlas.columns - 1) << 16) | ((atlas.rows - 1) << 22) | (uint(round(saturate(atlas.anchor) * 8.0f)) << 28);
	return record;
}

// Return a sphere that contains the quad that the atlas sprite vertex shader draws for 'record', at any rotation.
float4 ParticleAtlasSpriteRecordBounds(ParticleAtlasSpriteRecord record)
{
	// The farthest corners are at most half the width to the side and the full height up or down, whatever the anchor.
	return float4(record.pos_size.xyz, record.pos_size.w * 1.11803399f);
}

#endif

#ifdef __cplusplus
	static_assert(sizeof(ParticleAtlas) == 32);
	static_assert(sizeof(ParticleAtlasSpriteConstants) == 112);
	static_assert(sizeof(ParticleAtlasSpriteRecord) == 32);
	static_assert(sizeof(ParticleAtlasSpriteEmitter) == 128);
	static_assert(sizeof(ParticleAtlasSpriteState) == 112);
}
#endif
#endif
