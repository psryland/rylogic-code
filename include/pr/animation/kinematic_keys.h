//*****************************************************************************
// Kinematic key frames
//  Copyright (c) Rylogic Ltd 2026
//*****************************************************************************
#pragma once
#include "pr/animation/forward.h"

namespace pr::animation
{
	// Kinematic keys: a reduced set of key frames that record, for each track, a bone transform and its first and second time derivatives.
	// A quintic Hermite curve (see 'Hermite5Transform') between two consecutive keys reproduces the sampled motion between them.
	// Per-track arrays are indexed by [key * track_count + track]. Angular and linear derivatives are per second.
	// Scale is not represented; the keys describe position and rotation only.
	struct KinematicKeys
	{
		int m_track_count = 0;
		std::vector<int> m_frames;    // The source frame index of each key
		std::vector<float> m_times;   // The time of each key (seconds), relative to the first source frame
		std::vector<quat> m_rotation; // Bone rotations
		std::vector<v3> m_ang_vel;    // Angular velocities (radians/s)
		std::vector<v3> m_ang_acc;    // Angular accelerations (radians/s²)
		std::vector<v3> m_position;   // Bone positions
		std::vector<v3> m_lin_vel;    // Linear velocities (units/s)
		std::vector<v3> m_lin_acc;    // Linear accelerations (units/s²)

		// The number of keys
		int key_count() const noexcept
		{
			return static_cast<int>(m_times.size());
		}
	};

	// The largest error allowed between the interpolated keys and the source frames
	struct KeyTolerance
	{
		float m_angle = DegreesToRadians(0.5f); // Rotation error (radians)
		float m_distance = 0.0005f;             // Position error (model units)
	};

	// Build kinematic keys from uniformly sampled bone transforms.
	// 'samples' are frame-major, [frame * track_count + track], spaced by 1/frame_rate seconds, and contain at least one frame.
	// The first and last frames are always keys. A frame between them is dropped while the curve through the remaining keys stays within 'tol' at every source frame.
	inline KinematicKeys BuildKinematicKeys(std::span<xform const> samples, int track_count, double frame_rate, KeyTolerance tol)
	{
		pr_assert(track_count > 0 && ssize(samples) >= track_count && ssize(samples) % track_count == 0 && "Samples must be whole frames");
		pr_assert(frame_rate > 0 && "Frame rate must be positive");
		auto frame_count = static_cast<int>(ssize(samples) / track_count);
		auto dt = static_cast<float>(1.0 / frame_rate);

		// Make each track's rotations take the shortest arc from the previous frame, as the finite differences require
		std::vector<xform> frames(samples.begin(), samples.end());
		for (int t = 0; t != track_count; ++t)
		{
			for (int f = 1; f != frame_count; ++f)
			{
				auto const& prev = frames[(f - 1) * track_count + t].rot;
				auto& curr = frames[f * track_count + t].rot;
				if (Dot(prev.xyzw, curr.xyzw) < 0)
					curr = -curr;
			}
		}

		// Estimate the derivatives at every frame from the 5 surrounding frames. Frames beyond the ends repeat the end frames.
		struct Dynamics { quat rot; v4 avl, aac, pos, vel, acc; };
		std::vector<Dynamics> dynamics(frames.size());
		for (int f = 0; f != frame_count; ++f)
		{
			for (int t = 0; t != track_count; ++t)
			{
				// Gather the neighbourhood around frame 'f'
				std::array<xform, 5> hood;
				for (int i = 0; i != 5; ++i)
					hood[i] = frames[std::clamp(f + i - 2, 0, frame_count - 1) * track_count + t];

				// Central differences give the value and derivatives at the middle frame
				auto [rot, avl, aac] = CalculateRotationalDynamics<float>(hood, dt);
				auto [pos, vel, acc] = CalculateTranslationalDynamics<float>(hood, dt);
				dynamics[f * track_count + t] = Dynamics{ rot, avl, aac, pos, vel, acc };
			}
		}

		// Test whether the curves from frame 'a' to frame 'b' reproduce every source frame between them on every track
		auto fits = [&](int a, int b)
		{
			// Each track has its own curve over the interval
			for (int t = 0; t != track_count; ++t)
			{
				auto const& d0 = dynamics[a * track_count + t];
				auto const& d1 = dynamics[b * track_count + t];
				auto curve = Hermite5Transform<float>(d0.pos, d0.vel, d0.acc, d0.rot, d0.avl, d0.aac, d1.pos, d1.vel, d1.acc, d1.rot, d1.avl, d1.aac, (b - a) * dt);
				for (int f = a + 1; f != b; ++f)
				{
					// Compare the interpolated transform with the source frame
					auto x = curve.Eval((f - a) * dt);
					auto const& src = frames[f * track_count + t];
					// Measure the angle of the relative rotation with atan2, because acos of a float near 1 cannot resolve small angles
					auto rel = x.rot * ~src.rot;
					if (2.0f * std::atan2(Length(rel.xyz), Abs(rel.w)) > tol.m_angle)
						return false;
					if (Length(x.pos - src.pos) > tol.m_distance)
						return false;
				}
			}
			return true;
		};

		// Grow each interval for as long as it fits, then start the next interval from its last fitting frame.
		// Each new interval first tries to reach the final frame in one step, so clips that fit with few keys need linear rather than quadratic work.
		std::vector<int> kept = { 0 };
		for (int a = 0, b = 1; b < frame_count; )
		{
			if (b == a + 1 && b + 1 < frame_count && fits(a, frame_count - 1))
			{
				b = frame_count - 1;
				continue;
			}
			if (b + 1 < frame_count && fits(a, b + 1))
			{
				++b;
				continue;
			}
			kept.push_back(b);
			a = b;
			b = a + 1;
		}

		// Copy the kept frames into the output
		KinematicKeys keys = { .m_track_count = track_count };
		for (auto f : kept)
		{
			keys.m_frames.push_back(f);
			keys.m_times.push_back(static_cast<float>(f / frame_rate));
			for (int t = 0; t != track_count; ++t)
			{
				auto const& d = dynamics[f * track_count + t];
				keys.m_rotation.push_back(d.rot);
				keys.m_ang_vel.push_back(d.avl.xyz);
				keys.m_ang_acc.push_back(d.aac.xyz);
				keys.m_position.push_back(d.pos.xyz);
				keys.m_lin_vel.push_back(d.vel.xyz);
				keys.m_lin_acc.push_back(d.acc.xyz);
			}
		}
		return keys;
	}
}

#if PR_UNITTESTS
#include "pr/common/unittests.h"
namespace pr::animation::tests
{
	PRUnitTestClass(KinematicKeysTests)
	{
		PRUnitTestMethod(StationaryReducesToEnds, Quick)
		{
			// A motionless track needs only its first and last frames
			std::vector<xform> samples(30, xform{ v4(1, 2, 3, 1), quat(v4::ZAxis(), 0.3f) });
			auto keys = BuildKinematicKeys(samples, 1, 30.0, {});
			PR_EXPECT(keys.key_count() == 2);
			PR_EXPECT(keys.m_frames[0] == 0 && keys.m_frames[1] == 29);
			PR_EXPECT(FEqlAbsolute(keys.m_times[1], 29.0f / 30.0f, 1e-6f));
		}
		PRUnitTestMethod(LastKeyTimeMatchesClipDuration, Quick)
		{
			// The final key of a 600 second clip must not lie past the clip duration, otherwise playback clamps before reaching it
			std::vector<xform> samples(18001, xform{ v4(1, 2, 3, 1), quat(v4::ZAxis(), 0.3f) });
			auto keys = BuildKinematicKeys(samples, 1, 30.0, {});
			PR_EXPECT(keys.m_frames.back() == 18000);
			PR_EXPECT(keys.m_times.back() == 600.0f);
		}
		PRUnitTestMethod(LongStationaryClipReducesInLinearWork, Quick)
		{
			// Ten minutes at 30fps would take billions of curve evaluations if each segment grew one frame at a time
			std::vector<xform> samples(18000 * 10, xform{ v4(1, 2, 3, 1), quat(v4::ZAxis(), 0.3f) });
			auto keys = BuildKinematicKeys(samples, 10, 30.0, {});
			PR_EXPECT(keys.key_count() == 2);
			PR_EXPECT(keys.m_frames[1] == 17999);
		}
		PRUnitTestMethod(SingleFrame, Quick)
		{
			// One frame is one key
			std::vector<xform> samples(2, xform::Identity());
			auto keys = BuildKinematicKeys(samples, 2, 24.0, {});
			PR_EXPECT(keys.key_count() == 1);
			PR_EXPECT(ssize(keys.m_rotation) == 2);
		}
		PRUnitTestMethod(SmallAngleToleranceIsResolved, Quick)
		{
			// A 0.02 degree blip must keep its middle key under a 0.01 degree tolerance, although its half-angle cosine rounds to 1 in float
			std::vector<xform> samples = {
				xform{ v4::Origin(), quat::Identity() },
				xform{ v4::Origin(), quat(v4::ZAxis(), DegreesToRadians(0.02f)) },
				xform{ v4::Origin(), quat::Identity() },
			};
			auto keys = BuildKinematicKeys(samples, 1, 30.0, { .m_angle = DegreesToRadians(0.01f), .m_distance = 0.0005f });
			PR_EXPECT(keys.key_count() == 3);
		}
		PRUnitTestMethod(ReducedKeysStayWithinTolerance, Quick)
		{
			// Two tracks with different smooth motions, one of which crosses the quaternion sign boundary
			constexpr int frame_count = 61;
			constexpr double frame_rate = 30.0;
			std::vector<xform> samples;
			for (int f = 0; f != frame_count; ++f)
			{
				auto t = static_cast<float>(f / frame_rate);
				samples.push_back(xform{ v4(std::sin(t), 0.5f * t * t, 0, 1), quat(v4::ZAxis(), 1.5f * t) });
				auto q = quat(Normalise(v4(1, 1, 0, 0)), 4.0f * t);
				samples.push_back(xform{ v4::Origin(), f % 2 ? -q : q });
			}

			KeyTolerance tol = { .m_angle = DegreesToRadians(0.5f), .m_distance = 0.0005f };
			auto keys = BuildKinematicKeys(samples, 2, frame_rate, tol);
			PR_EXPECT(keys.key_count() > 2 && keys.key_count() < frame_count);
			PR_EXPECT(keys.m_frames.front() == 0 && keys.m_frames.back() == frame_count - 1);

			// Every source frame lies on the curve between its surrounding keys
			for (int k = 0; k + 1 != keys.key_count(); ++k)
			{
				for (int t = 0; t != 2; ++t)
				{
					auto i0 = k * 2 + t;
					auto i1 = (k + 1) * 2 + t;
					auto curve = Hermite5Transform<float>(
						keys.m_position[i0].w1(), keys.m_lin_vel[i0].w0(), keys.m_lin_acc[i0].w0(), keys.m_rotation[i0], keys.m_ang_vel[i0].w0(), keys.m_ang_acc[i0].w0(),
						keys.m_position[i1].w1(), keys.m_lin_vel[i1].w0(), keys.m_lin_acc[i1].w0(), keys.m_rotation[i1], keys.m_ang_vel[i1].w0(), keys.m_ang_acc[i1].w0(),
						keys.m_times[k + 1] - keys.m_times[k]);
					for (int f = keys.m_frames[k]; f != keys.m_frames[k + 1] + 1; ++f)
					{
						auto x = curve.Eval(static_cast<float>(f / frame_rate) - keys.m_times[k]);
						auto const& src = samples[f * 2 + t];
						auto rel = x.rot * ~src.rot;
						auto angle = 2.0f * std::atan2(Length(rel.xyz), Abs(rel.w));
						PR_EXPECT(angle <= tol.m_angle + 1e-4f);
						PR_EXPECT(Length(x.pos - src.pos) <= tol.m_distance + 1e-5f);
					}
				}
			}
		}
	};
}
#endif
