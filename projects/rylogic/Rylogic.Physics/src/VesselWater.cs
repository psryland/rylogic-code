using System;
using System.Collections.Generic;
using Rylogic.Maths;

namespace Rylogic.Physics;

/// <summary>Water retained by one open vessel. The caller owns the vessel and supplies a closed circuit of lip points without repeating the first.</summary>
public sealed class VesselWater
{
	private readonly Vessel m_vessel;
	private readonly v4[] m_rim;
	private readonly double[] m_lengths;
	private readonly Vector2d[] m_xy;
	private readonly double[] m_heights;
	private readonly double[] m_levels;
	private readonly int[] m_samples;

	/// <summary>Stored cubic metres, independent of the numerical tolerance used to recover a plane.</summary>
	public double Volume { get; private set; }

	/// <summary>Subdivide the local rim in metres to sample the shortest exterior waves of interest.</summary>
	public VesselWater(Vessel vessel, ReadOnlySpan<v4> rim, double spacing, double volume = 0)
	{
		// Each segment owns its start point and includes the next point only when integrating.
		if (rim.Length < 3 || !(spacing > 0 && spacing <= double.MaxValue) || !(volume >= 0 && volume <= vessel.Capacity))
			throw new ArgumentException("Expected a rim, positive sample spacing and a volume within capacity.");

		// Keep all buffers for the lifetime of this compartment.
		m_vessel = vessel;
		Volume = volume;
		var points = new List<v4>();
		var lengths = new List<double>();
		for (var i = 0; i != rim.Length; ++i)
		{
			// A pointed end may have coincident port and starboard landmarks.
			var edge = rim[(i + 1) % rim.Length] - rim[i];
			var length = Math.Sqrt(edge.x * edge.x + edge.y * edge.y + edge.z * edge.z);
			var count = checked((int)Math.Ceiling(length / spacing));
			for (var j = 0; j != count; ++j)
			{
				// Segment lengths do not change with pose.
				points.Add(rim[i] + ((float)j / count) * edge);
				lengths.Add(length / count);
			}
		}
		if (points.Count < 3)
			throw new ArgumentException("The rim must enclose an opening.", nameof(rim));

		// Exterior heights and projected lip levels share the same local vertical datum.
		m_rim = points.ToArray();
		m_lengths = lengths.ToArray();
		m_xy = new Vector2d[points.Count];
		m_heights = new double[points.Count];
		m_levels = new double[points.Count];
		m_samples = new int[points.Count];
	}

	/// <summary>Return the required local triangle vertex count for the retained amount at the supplied pose, without advancing time.</summary>
	public int Section(m4x4 pose, double volume_tolerance, double height_tolerance, Span<v4> destination)
	{
		// Drawing can follow a newer completed pose than the force at the start of the interval.
		if (Volume == 0 || Volume == m_vessel.Capacity)
			return 0;

		// Use the same plane convention as the physics query.
		var up = LocalUp(pose);
		var fill = Solve(up, Volume, volume_tolerance, height_tolerance);
		return m_vessel.Section(up, fill.Height, destination);
	}

	// Unit normal of a horizontal plane in vessel space.
	private static Vector3d LocalUp(m4x4 pose)
	{
		// Transform world up into local space. The float rotation alone is not unit length to double precision.
		var x = (double)pose.x.z;
		var y = (double)pose.y.z;
		var z = (double)pose.z.z;
		var norm = Math.Sqrt(x*x + y*y + z*z);
		return new Vector3d(x/norm, y/norm, z/norm);
	}

	/// <summary>Advance signed exchange once at the start of a physics interval. Return the new fill in vessel space, or default when dry.
	/// Supply a nonnegative duration, discharge coefficient and absolute tolerances, positive gravity, and an upper bound on unmasked
	/// world water height for this interval (positive infinity if unknown).</summary>
	public VesselFill Advance(Engine engine, m4x4 pose, double time, double seconds, double gravity, double coefficient, double volume_tolerance, double height_tolerance, double crest)
	{
		// Project the full circuit once for both directions of flow.
		var up = LocalUp(pose);
		var lowest = double.PositiveInfinity;
		for (var i = 0; i != m_rim.Length; ++i)
		{
			// Query the unmasked field, including when the hull itself excludes water at a sample.
			var p = m_rim[i];
			m_levels[i] = up.x*p.x + up.y*p.y + up.z*p.z;
			lowest = Math.Min(lowest, m_levels[i]);
		}
		// No exterior wave can reach a lip above the field's highest possible crest. Interior spills remain possible.
		var outside = 0.0;
		if (pose.pos.z + lowest <= crest)
		{
			// A dry neighbour still sets the zero crossing of a partially submerged segment.
			var count = 0;
			for (var i = 0; i != m_rim.Length; ++i)
			{
				// Skip points only when both incident segments lie entirely above the wave bound.
				var prev = i == 0 ? m_rim.Length - 1 : i - 1;
				var next_index = i + 1 == m_rim.Length ? 0 : i + 1;
				if (Math.Min(m_levels[i], Math.Min(m_levels[prev], m_levels[next_index])) + pose.pos.z > crest)
				{
					// No exterior head is needed on either side.
					m_samples[i] = -1;
					continue;
				}

				// Keep the original circuit order in the compact query.
				var world = pose * m_rim[i];
				m_samples[i] = count;
				m_xy[count++] = new Vector2d(world.x, world.y);
			}
			engine.WaterHeights(time, m_xy.AsSpan(0, count), m_heights.AsSpan(0, count));
			for (var i = 0; i != m_heights.Length; ++i)
			{
				// Integrate positive head only, splitting a segment where the water crosses the lip.
				var j = (i+1) % m_heights.Length;
				if (m_samples[i] >= 0 && m_samples[j] >= 0)
					outside += m_lengths[i] * Head(m_heights[m_samples[i]] - pose.pos.z - m_levels[i], m_heights[m_samples[j]] - pose.pos.z - m_levels[j]);
			}
		}
		if (Volume == 0 && outside == 0)
			return default;

		// The interior discharge increases monotonically with volume. Never step past equal discharge.
		var fill = Solve(up, Volume, volume_tolerance, height_tolerance);
		var rate = outside - Inside(fill);
		var next = Math.Max(0, Math.Min(m_vessel.Capacity, Volume + seconds * coefficient * Math.Sqrt(2*gravity) * rate));
		if (next == Volume)
			return fill;

		// Shorten only an interval which would reverse the flow or drain below the retained level. Keep the last safe volume.
		var candidate = Solve(up, next, volume_tolerance, height_tolerance);
		if (Crosses(candidate))
		{
			// Bisect in volume, not height, so the error bound is in cubic metres.
			var limit = next;
			next = Volume;
			candidate = fill;
			while (Math.Abs(limit - next) > volume_tolerance)
			{
				// Stop at adjacent representable amounts even with a zero tolerance.
				var mid = next + (limit-next)*0.5;
				if (mid == next || mid == limit)
					break;

				// A non-crossing trial becomes the new safe end of the bracket.
				var trial = Solve(up, mid, volume_tolerance, height_tolerance);
				if (Crosses(trial))
					limit = mid;
				else
				{
					// Keep the corresponding centroid for the applied load.
					next = mid;
					candidate = trial;
				}
			}
		}
		Volume = next;
		return candidate;

		// A trial is unsafe when its flow opposes the starting flow. Without exterior head, discharge is zero at every volume below the lowest lip,
		// so a draining trial with zero discharge has passed the retained level and is unsafe too.
		bool Crosses(VesselFill trial)
		{
			// Compare the trial's net flow with the direction at the start of the interval.
			var flow = outside - Inside(trial);
			return flow * rate < 0 || (flow == 0 && rate < 0);
		}

		// Empty compartments have no discharge, even when tipped.
		double Inside(VesselFill liquid)
		{
			// Skip the rim scan for water held below the lowest lip.
			if (liquid.Volume == 0 || liquid.Height <= lowest)
				return 0;

			// Integrate along the same segments as the outside water.
			var sum = 0.0;
			for (var i = 0; i != m_levels.Length; ++i)
				sum += m_lengths[i] * Head(liquid.Height - m_levels[i], liquid.Height - m_levels[(i+1) % m_levels.Length]);

			return sum;
		}

	}

	// Require a usable centroid even for a drop smaller than the ordinary volume tolerance.
	private VesselFill Solve(Vector3d up, double amount, double volume_tolerance, double height_tolerance)
	{
		// Do not feed the residual back into stored volume.
		if (amount == 0)
			return default;

		// Thin fills must not round to the empty endpoint.
		var result = m_vessel.Solve(up, amount, Math.Min(amount * 0.01, volume_tolerance), height_tolerance);
		if (!result.Converged || result.Volume == 0)
			throw new InvalidOperationException("Could not resolve the retained water level.");

		return result;
	}

	// Mean of positive head to the power 3/2 over a segment with linearly varying head.
	private static double Head(double a, double b)
	{
		// Integrate from the zero crossing when one end is dry.
		var hi = Math.Max(a, b);
		if (hi <= 0)
			return 0;

		// Factor the difference of fifth powers to avoid cancellation for nearly equal heads.
		var lo = Math.Min(a, b);
		var u = Math.Sqrt(hi);
		if (lo <= 0)
			return 0.4 * hi * u * (hi / (hi-lo));

		// The limit at equal heads is exactly head times its square root.
		var v = Math.Sqrt(lo);
		return 0.4 * (hi*hi + u*v*(hi+lo) + hi*lo + lo*lo) / (u+v);
	}
}
