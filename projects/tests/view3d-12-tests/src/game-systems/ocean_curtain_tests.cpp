//*********************************************
// Game Systems Ocean Curtain Tests
//  Copyright (C) Rylogic Ltd 2026
//*********************************************
#if PR_UNITTESTS
#include "pr/common/unittests.h"
#include "pr/game-systems/ocean/ocean_surface.hlsli"

namespace pr::game_systems::tests
{
	using namespace pr::game_systems::ocean;

	PRUnitTestClass(OceanCurtainTests)
	{
		// A 4 km domain with a 905-vertex lattice reaching 8 km, at a low camera height.
		static constexpr float DomainRadius = 4000.0f;
		static constexpr float OuterRadius = 8000.0f;
		static constexpr float HalfCells = 452.0f;
		static constexpr float WarpPower = 3.0f;
		static float CentralExtent()
		{
			// The finest lattice spacing is 0.1 m.
			return OceanCentralExtent(0.1f, HalfCells, OuterRadius);
		}

		// Return the arc length of the segment edge at 'fraction' of a half wall, for a camera 'camera_radius' from the domain centre.
		static float Arc(float fraction, float camera_radius)
		{
			// Every test uses the same lattice.
			return OceanCurtainArc(fraction, camera_radius, DomainRadius, CentralExtent(), OuterRadius, WarpPower, HalfCells);
		}

		PRUnitTestMethod(SegmentsSpanTheHalfWallInOrder, Quick)
		{
			// The segments must start at the nearest wall point, end opposite it and never fold back, wherever the camera is.
			for (auto camera_radius : { 0.0f, 1000.0f, 3990.0f, 4000.0f })
			{
				// Walk the fraction from start to end in small steps.
				PR_EXPECT(Arc(0.0f, camera_radius) == 0.0f);
				PR_EXPECT(math::FEqlRelative(Arc(1.0f, camera_radius), 3.14159265f * DomainRadius, 1.0e-4f));
				auto previous = 0.0f;
				for (int i = 1; i != 1025; ++i)
				{
					// Each step must move along the wall.
					auto arc = Arc(i / 1024.0f, camera_radius);
					PR_EXPECT(arc >= previous);
					previous = arc;
				}
			}
		}
		PRUnitTestMethod(SegmentsFollowTheLatticeSpacingNearTheCamera, Quick)
		{
			// With the camera 10 m from the wall, segments 50 m along the wall are about as far apart as the lattice rings there, and segments
			// on the far side of the domain are much further apart.
			auto const segments = static_cast<float>(OceanCurtainSegments / 2);
			auto const camera_radius = DomainRadius - 10.0f;
			auto i = 0;
			for (; Arc((i + 1) / segments, camera_radius) < 50.0f; ++i) {}
			auto near_step = Arc((i + 1) / segments, camera_radius) - Arc(i / segments, camera_radius);
			auto lattice = OceanSpacingAtDistance(50.0f, CentralExtent(), OuterRadius, WarpPower, HalfCells);
			PR_EXPECT(near_step > 0.25f * lattice && near_step < 4.0f * lattice);

			auto far_step = Arc(1.0f, camera_radius) - Arc(1.0f - 1.0f / segments, camera_radius);
			PR_EXPECT(far_step > 20.0f * near_step);
		}
		PRUnitTestMethod(SegmentsAreEvenForACentredCamera, Quick)
		{
			// Every wall point is equally far from a camera at the domain centre, so the segments are equally spaced.
			auto const step = 3.14159265f * DomainRadius / 1024.0f;
			for (int i = 0; i != 1024; ++i)
				PR_EXPECT(math::FEqlRelative(Arc((i + 1) / 1024.0f, 0.0f) - Arc(i / 1024.0f, 0.0f), step, 1.0e-3f));
		}
	};
}
#endif
