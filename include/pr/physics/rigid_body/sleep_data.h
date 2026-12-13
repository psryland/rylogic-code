//*********************************************
// Physics Engine
//  Copyright (C) Rylogic Ltd 2016
//*********************************************
#pragma once
#include "pr/physics/forward.h"

namespace pr::physics
{
	struct SleepData
	{
		float m_timer_s = 0.0f;
		int m_island_id = -1;
		uint32_t m_generation = 0;

		// GPU sleep-pass flags (see GpuBodySleepFlags_* in physics_types.hlsli). Transient within one step; cleared when the sleep pass wakes the body.
		uint32_t m_flags = 0;

		// The sleeping island this body left when its motion type changed, or -1. The engine wakes the rest of that island in the next step.
		int m_left_island_id = -1;
	};
}
