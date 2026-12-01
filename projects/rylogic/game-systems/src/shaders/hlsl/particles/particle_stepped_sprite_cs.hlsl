//************************************
// Game Systems
//  Copyright (c) Rylogic Ltd 2026
//************************************
// Emit and update kernels of the stock stepped sprite particle type. See particle_stepped_sprite.hlsli.
#include "pr/game-systems/particles/particle_stepped_sprite.hlsli"

#define ParticleState ParticleSteppedSpriteState
#define ParticleRecord ParticleSpriteRecord
#define EmitterParams ParticleSteppedSpriteEmitter
#define TypeConstants ParticleSpriteConstants

// Create a stepped sprite from its emitter's parameters. See ParticleSteppedSpriteInit.
ParticleSteppedSpriteState ParticleInit(ParticleSteppedSpriteEmitter params, ParticleSpawn spawn, ParticleSpriteConstants c)
{
	// The motion is shared with other types that use the stepped sprite state.
	return ParticleSteppedSpriteInit(params, spawn);
}

// Age and move a stepped sprite. See ParticleSteppedSpriteUpdate.
bool ParticleUpdate(inout ParticleSteppedSpriteState state, float dt, ParticleSpriteConstants c)
{
	// The motion is shared with other types that use the stepped sprite state.
	return ParticleSteppedSpriteUpdate(state, dt);
}

// Evaluate a stepped sprite's size and colour at its age.
ParticleSpriteRecord ParticleProject(ParticleSteppedSpriteState state, ParticleSpriteConstants c)
{
	// The position and velocity are the integrated state. A rolling sprite spins with its roll: about the roll axis at the curl rate and about the
	// vertical at the swirl rate, combined into one spin about their sum.
	ParticleSpriteRecord record = ParticleSpriteMakeRecord(state.position, state.velocity, state.age, state.lifetime, state.seed, state.colour0, state.colour1, state.size0, state.size1, c);
	float3 roll = ParticleSteppedSpriteRoll(state);
	float3 spin = state.curl * normalize(roll) - ParticleSteppedSpriteSwirl(state) * normalize(g_environment.gravity);
	if (dot(roll, roll) != 0.0f && dot(spin, spin) != 0.0f)
		ParticleSpriteSetSpin(record, normalize(spin), length(spin) * state.age);

	return record;
}

// Bound a stepped sprite by the sphere around its disc and streak. See ParticleSpriteRecordBounds.
float4 ParticleBounds(ParticleSteppedSpriteState state, ParticleSpriteConstants c)
{
	// The record holds the position, size and streak that the vertex shader draws.
	return ParticleSpriteRecordBounds(ParticleProject(state, c));
}

#include "pr/game-systems/particles/particle_kernels.hlsli"
