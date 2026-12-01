//************************************
// Game Systems
//  Copyright (c) Rylogic Ltd 2026
//************************************
// The stock stepped sprite particle type: camera-facing soft discs that fall under a scale of the environment's gravity, are carried by its wind, and bounce
// off its collision planes, or die when they touch one. They change size and colour over their life like sprites, and draw with the sprite batch and vertex shader.
// Stepped sprites suit sparks that bounce, wind-blown dust, rain and spray.
//
// "Up" is opposite to the environment's gravity. An emitter can push its births outward, level with the ground, away from its position, and can
// roll that outward motion: it slows at the drag rate, curls upward and swirls around the vertical, so a burst spirals out and up like a ring of
// smoke, and each sprite spins with its roll. The wind carries a rolling particle without bending its roll. Both need a non-zero gravity.
//
// Each tick integrates the motion over the tick and then collides it with the emitter's collision set, so motion depends only on simulated time.
// See particle_environment.hlsli for the integration and collision contract. Positions are in the space of the type's View3D object, which must be
// the space that the environment is described in.
#ifndef PR_GAME_SYSTEMS_PARTICLE_STEPPED_SPRITE_HLSLI
#define PR_GAME_SYSTEMS_PARTICLE_STEPPED_SPRITE_HLSLI
#include "pr/game-systems/particles/particles.hlsli"
#include "pr/game-systems/particles/particle_sprite.hlsli"
#include "pr/game-systems/particles/particle_environment.hlsli"

#ifdef __cplusplus
namespace pr::game_systems::particles
{
	using namespace pr::hlsl;
#endif

// The parameters of one stepped sprite emitter. Colours are 0xAARRGGBB. The type's constants are ParticleSpriteConstants.
struct ParticleSteppedSpriteEmitter
{
	float4 position;    // xyz = Where particles are born. w = Radius of the ball around 'xyz' that births are spread over.
	float4 velocity;    // xyz = Mean birth velocity (m/s). w = Radius of the ball around 'xyz' that birth velocities are spread over.
	float4 accel;       // xyz = Acceleration (m/s²) added to the scaled gravity. w = Drag rate towards the wind velocity (1/s). Non-negative.
	float2 lifetime;    // Range of particle lifetimes (s). Each particle picks a lifetime uniformly in [x, y]. Positive.
	float2 size;        // Diameter (m) at birth (x) and at death (y).
	uint colour0;       // Colour at birth.
	uint colour1;       // Colour at death.
	float radius;       // Collision radius (m): the distance that particle centres are kept from collision planes.
	int collision_set;  // The collision set that particles bounce off, or -1 for none.
	float gravity;      // Scale of the environment's gravity. 1 falls normally, 0 ignores gravity, and negative values rise.
	uint die_on_contact; // Non-zero to remove particles on their first touch of a collision plane, such as rain and snow landing.
	float outward;      // Speed (m/s) away from 'position', level with the ground, along each birth's offset from it. See 'curl' for how it is applied.
	float curl;         // Rate (rad/s) that the outward motion rolls upward. The roll slows at the drag rate and the wind carries it without bending it. A curl no faster than the drag never turns back down.
	float swirl;        // Rate (rad/s) that the outward motion turns about the vertical, right handed about up. With neither curl nor swirl, the outward speed is added to the birth velocity instead of rolling.
	float variety;      // In [0, 1]. Each particle scales its drag, outward speed, curl and swirl by its own random factors in [1 - variety, 1 + variety], so a burst spreads and disperses.
	float2 pad;         // Unused. Rounds the size up to the 16 byte alignment that the C++ vector types give it.
};

// The state of one stepped sprite particle.
struct ParticleSteppedSpriteState
{
	float3 position;    // Current position.
	float age;          // Simulated seconds since birth.
	float3 velocity;    // Current velocity.
	float lifetime;     // Age at which the particle dies.
	float3 accel;       // Acceleration added to the scaled gravity.
	float drag;         // Drag rate towards the wind velocity (1/s).
	float radius;       // Collision radius.
	int collision_set;  // Collision set, or -1 for none.
	uint seed;          // Per-particle random seed, for effects that vary per particle.
	uint colour0;       // Colour at birth.
	uint colour1;       // Colour at death.
	float size0;        // Diameter at birth.
	float size1;        // Diameter at death.
	float gravity;      // Scale of the environment's gravity.
	uint die_on_contact; // Non-zero to die on touching a collision plane.
	float curl;         // Rate (rad/s) that the roll turns upward.
	uint roll_xy;       // The level roll axis scaled by the outward roll speed (m/s), as half floats, x in the low bits. Zero for a sprite that does not roll.
	uint roll_z;        // The scaled axis's z in the low bits, and the rate (rad/s) that the roll swirls about the vertical in the high bits, as half floats.
};

#ifndef __cplusplus

// Return the level axis that a stepped sprite rolls about, scaled by its outward roll speed (m/s). Zero for a sprite that does not roll.
float3 ParticleSteppedSpriteRoll(ParticleSteppedSpriteState state)
{
	// The axis and speed are packed together as half floats.
	return float3(f16tof32(state.roll_xy & 0xFFFF), f16tof32(state.roll_xy >> 16), f16tof32(state.roll_z & 0xFFFF));
}

// Return the rate (rad/s) that a rolling stepped sprite's roll swirls about the vertical.
float ParticleSteppedSpriteSwirl(ParticleSteppedSpriteState state)
{
	// The swirl shares a word with the roll axis's z.
	return f16tof32(state.roll_z >> 16);
}

// Return the integrals from 0 to 't' of e^(-k τ) cos(f τ) (x) and e^(-k τ) sin(f τ) (y), for a non-negative decay rate 'k' and any frequency 'f'.
float2 ParticleDecayingWave(float k, float f, float t)
{
	// With d = k² + f² and e = e^(-k t), the integrals are (k (1 - e cos) + f e sin) / d and (f (1 - e cos) - k e sin) / d. Without decay or
	// turning, the wave is a constant one.
	float d = k * k + f * f;
	if (d == 0.0f)
		return float2(t, 0.0f);

	float e = exp(-k * t);
	float s, c;
	sincos(f * t, s, c);
	return float2(k * (1.0f - e * c) + f * e * s, f * (1.0f - e * c) - k * e * s) / d;
}

// Return how far a rolling stepped sprite has rolled by 'age'. The roll starts outward and level, slows at the drag rate, turns upward about the
// roll axis at the curl rate, and turns about the vertical at the swirl rate. A curl no faster than the drag fades the roll out before it can turn
// back down.
float3 ParticleSteppedSpriteRollOffset(ParticleSteppedSpriteState state, float age)
{
	// The roll velocity is speed * e^(-k t) * (level(t) * cos(w t) + up * sin(w t)) for drag k and curl w, where the level direction
	// level(t) = out * cos(W t) + side * sin(W t) turns at the swirl rate W. Products of the cosines and sines become sums of single waves at the
	// frequencies w ± W, so each part of the offset is a sum of decaying wave integrals.
	float3 roll = ParticleSteppedSpriteRoll(state);
	float speed = length(roll);
	if (speed == 0.0f)
		return float3(0, 0, 0);

	float3 axis = roll / speed;
	float3 up = -normalize(g_environment.gravity);
	float3 out_dir = cross(up, axis);
	float3 side = cross(up, out_dir);
	float k = state.drag;
	float w = state.curl;
	float W = ParticleSteppedSpriteSwirl(state);
	float rise = ParticleDecayingWave(k, w, age).y;
	float outward = 0.5f * (ParticleDecayingWave(k, w - W, age).x + ParticleDecayingWave(k, w + W, age).x);
	float sideways = 0.5f * (ParticleDecayingWave(k, W + w, age).y + ParticleDecayingWave(k, W - w, age).y);
	return speed * (out_dir * outward + side * sideways + up * rise);
}

// Move a stepped sprite through the 'dt' seconds of its environment that end at its current age, bouncing off its collision planes. Returns the
// number of planes touched.
uint ParticleSteppedSpriteMove(inout ParticleSteppedSpriteState state, float dt)
{
	// Integrate the free flight with the wind at the start of the tick, then resolve contacts along the tick's motion. The roll is a fixed motion
	// over the particle's age that is added on top of the drift, so the wind carries a rolling puff without bending its roll.
	float3 start = state.position;
	float3 end = state.position;
	float3 velocity = state.velocity;
	float3 wind = ParticleSampleWind(start);
	ParticleIntegrate(end, velocity, state.gravity * g_environment.gravity + state.accel, state.drag, wind, dt);
	end += ParticleSteppedSpriteRollOffset(state, state.age) - ParticleSteppedSpriteRollOffset(state, state.age - dt);
	uint touched = ParticleCollidePlanes(state.collision_set, state.radius, start, end, velocity);
	state.position = end;
	state.velocity = velocity;
	return touched;
}

// Create a stepped sprite from its emitter's parameters, and move it through the part of the tick after its birth. Uses the random streams 0-10 of
// the particle's seed.
ParticleSteppedSpriteState ParticleSteppedSpriteInit(ParticleSteppedSpriteEmitter params, ParticleSpawn spawn)
{
	// Spread the birth position and velocity over their balls, and pick the lifetime within its range. These match the sprite type's choices.
	float3 dp = ParticleRandomInBall(float3(ParticleRandom(spawn.seed, 0), ParticleRandom(spawn.seed, 1), ParticleRandom(spawn.seed, 2)));
	float3 dv = ParticleRandomInBall(float3(ParticleRandom(spawn.seed, 3), ParticleRandom(spawn.seed, 4), ParticleRandom(spawn.seed, 5)));
	float lifetime = lerp(params.lifetime.x, params.lifetime.y, ParticleRandom(spawn.seed, 6));

	// Each particle varies its drag and roll by its own factors, so the particles of a burst move apart rather than together.
	float4 vary = 1.0f + params.variety * (2.0f * float4(ParticleRandom(spawn.seed, 7), ParticleRandom(spawn.seed, 8), ParticleRandom(spawn.seed, 9), ParticleRandom(spawn.seed, 10)) - 1.0f);

	ParticleSteppedSpriteState state;
	state.position = params.position.xyz + dp * params.position.w;
	state.age = spawn.age;
	state.velocity = params.velocity.xyz + dv * params.velocity.w;
	state.lifetime = lifetime;
	state.accel = params.accel.xyz;
	state.drag = params.accel.w * vary.x;
	state.radius = params.radius;
	state.collision_set = params.collision_set;
	state.seed = spawn.seed;
	state.colour0 = params.colour0;
	state.colour1 = params.colour1;
	state.size0 = params.size.x;
	state.size1 = params.size.y;
	state.gravity = params.gravity;
	state.die_on_contact = params.die_on_contact;
	state.curl = 0.0f;
	state.roll_xy = 0;
	state.roll_z = 0;

	// Outward motion is level with the ground, along the birth's level offset from the emitter, so a burst spreads out as a ring. The offset in the
	// unit ball is used, so the direction is defined even when births are not spread. A curling or swirling sprite rolls outward instead of carrying
	// the outward speed in its velocity, so the wind carries its roll without bending it (see ParticleSteppedSpriteRollOffset). Its roll axis is level
	// and across the outward direction, so that a positive curl turns the roll upward. A birth straight above or below the emitter has no level direction.
	float3 gravity = g_environment.gravity;
	if (params.outward != 0.0f && dot(gravity, gravity) > 0.0f)
	{
		float3 up = -normalize(gravity);
		float3 level = dp - dot(dp, up) * up;
		float len = length(level);
		if (len > 1e-4f)
		{
			float3 out_dir = level / len;
			if (params.curl != 0.0f || params.swirl != 0.0f)
			{
				float3 roll = cross(out_dir, up) * (params.outward * vary.y);
				state.curl = params.curl * vary.z;
				state.roll_xy = f32tof16(roll.x) | (f32tof16(roll.y) << 16);
				state.roll_z = f32tof16(roll.z) | (f32tof16(params.swirl * vary.w) << 16);
			}
			else
			{
				state.velocity += out_dir * (params.outward * vary.y);
			}
		}
	}

	// A particle born part way through the tick has already lived for 'spawn.age'. New particles are always kept for one tick, so one that dies on
	// contact and touched a plane already ends its life now, and the next update removes it.
	uint touched = ParticleSteppedSpriteMove(state, spawn.age);
	if (touched != 0 && state.die_on_contact != 0)
		state.lifetime = max(state.age, 1e-6f);

	return state;
}

// Age and move a stepped sprite. Returns false when it has died.
bool ParticleSteppedSpriteUpdate(inout ParticleSteppedSpriteState state, float dt)
{
	// Particles at the end of their life are removed without moving.
	state.age += dt;
	if (state.age >= state.lifetime)
		return false;

	// Particles that die on contact are removed at the end of the tick that touches a plane.
	uint touched = ParticleSteppedSpriteMove(state, dt);
	return touched == 0 || state.die_on_contact == 0;
}

#endif

#ifdef __cplusplus
	static_assert(sizeof(ParticleSteppedSpriteEmitter) == 112);
	static_assert(sizeof(ParticleSteppedSpriteState) == 96);
}
#endif
#endif
