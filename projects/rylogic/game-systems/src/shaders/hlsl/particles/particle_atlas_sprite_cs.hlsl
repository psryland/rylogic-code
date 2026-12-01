//************************************
// Game Systems
//  Copyright (c) Rylogic Ltd 2026
//************************************
// Emit and update kernels of the stock atlas sprite particle type. See particle_atlas_sprite.hlsli.
#include "pr/game-systems/particles/particle_atlas_sprite.hlsli"

#define ParticleState ParticleAtlasSpriteState
#define ParticleRecord ParticleAtlasSpriteRecord
#define EmitterParams ParticleAtlasSpriteEmitter
#define TypeConstants ParticleAtlasSpriteConstants

// Create an atlas sprite from its emitter's parameters. Atlas sprites move as stepped sprites (see ParticleSteppedSpriteInit).
ParticleAtlasSpriteState ParticleInit(ParticleAtlasSpriteEmitter params, ParticleSpawn spawn, ParticleAtlasSpriteConstants c)
{
	// The motion is shared with the stepped sprite type. The sprite keeps its emitter's distortion rate for life.
	ParticleAtlasSpriteState state;
	state.motion = ParticleSteppedSpriteInit(params.motion, spawn);
	state.distortion_rate = params.distortion_rate;
	state.pad0 = 0;
	state.pad1 = 0;
	state.pad2 = 0;
	return state;
}

// Age and move an atlas sprite. See ParticleSteppedSpriteUpdate.
bool ParticleUpdate(inout ParticleAtlasSpriteState state, float dt, ParticleAtlasSpriteConstants c)
{
	// The motion is shared with the stepped sprite type.
	return ParticleSteppedSpriteUpdate(state.motion, dt);
}

// Evaluate an atlas sprite's size, colour, cell, deformation and up direction at its age.
ParticleAtlasSpriteRecord ParticleProject(ParticleAtlasSpriteState state, ParticleAtlasSpriteConstants c)
{
	// The record is a function of the state and the type's constants.
	return ParticleAtlasSpriteMakeRecord(state, c);
}

// Bound an atlas sprite by the sphere around its deformed quad. See ParticleAtlasSpriteRecordBounds.
float4 ParticleBounds(ParticleAtlasSpriteState state, ParticleAtlasSpriteConstants c)
{
	// The record holds the position and size that the vertex shader draws.
	return ParticleAtlasSpriteRecordBounds(ParticleProject(state, c));
}

#include "pr/game-systems/particles/particle_kernels.hlsli"
