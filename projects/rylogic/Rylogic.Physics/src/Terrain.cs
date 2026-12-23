using System;
using System.Collections.Generic;
using System.Runtime.InteropServices;
using Rylogic.Maths;

namespace Rylogic.Physics;

/// <summary>One explicit terrain frequency band; roundness and weight gain apply to mountains.</summary>
[StructLayout(LayoutKind.Sequential)]
public readonly struct TerrainBand
{
	public readonly double m_amplitude, m_wavelength, m_lacunarity, m_persistence, m_roundness, m_weight_gain;
	public readonly int m_octaves;
	private readonly int m_reserved;

	/// <summary>Specify a frequency band in metres without relying on native configuration defaults.</summary>
	public TerrainBand(double amplitude, double wavelength, int octaves, double lacunarity, double persistence, double roundness = 0.2, double weight_gain = 1)
	{
		m_amplitude = amplitude;
		m_wavelength = wavelength;
		m_octaves = octaves;
		m_lacunarity = lacunarity;
		m_persistence = persistence;
		m_roundness = roundness;
		m_weight_gain = weight_gain;
		m_reserved = 0;
	}
}

/// <summary>Complete immutable baseline terrain settings copied into an engine; 'm_surface' is how each body is sampled against the terrain.</summary>
[StructLayout(LayoutKind.Sequential)]
public readonly struct TerrainConfiguration
{
	private readonly NativeHeader m_header;
	public readonly uint m_seed;
	public readonly int m_material_id;
	public readonly double m_supported_coordinate, m_sea_level_bias, m_uplift_height, m_mountain_base, m_basin_depth, m_basin_threshold;
	public readonly TerrainBand m_regional_base, m_region_selector, m_region_uplift, m_domain_warp, m_plains, m_hills, m_mountains, m_basin_selector;
	public readonly SurfaceSampling m_surface;

	/// <summary>Specify every baseline field so replacing a package cannot silently change a saved landscape.</summary>
	public TerrainConfiguration(uint seed, int material_id, double supported_coordinate, double sea_level_bias, double uplift_height, double mountain_base, double basin_depth, double basin_threshold,
		TerrainBand regional_base, TerrainBand region_selector, TerrainBand region_uplift, TerrainBand domain_warp, TerrainBand plains, TerrainBand hills, TerrainBand mountains, TerrainBand basin_selector, SurfaceSampling surface = default)
	{
		m_header = NativeHeader.Create<TerrainConfiguration>();
		m_seed = seed;
		m_material_id = material_id;
		m_supported_coordinate = supported_coordinate;
		m_sea_level_bias = sea_level_bias;
		m_uplift_height = uplift_height;
		m_mountain_base = mountain_base;
		m_basin_depth = basin_depth;
		m_basin_threshold = basin_threshold;
		m_regional_base = regional_base;
		m_region_selector = region_selector;
		m_region_uplift = region_uplift;
		m_domain_warp = domain_warp;
		m_plains = plains;
		m_hills = hills;
		m_mountains = mountains;
		m_basin_selector = basin_selector;
		m_surface = surface;
	}
}


/// <summary>
/// The physics meaning of the selection bits of an ExclusionVolume (see Rylogic.Maths.ExclusionVolume.Mask), as bit flags. Values match
/// EExclusionMask in physics-dll.h. Terrain inside a terrain volume is empty space: bodies pass through it and rest on any solid left around it.
/// Water inside a water volume is absent: buoyancy treats those parts of a body as dry. Physics rejects masks that are zero or have other bits.
/// </summary>
[Flags]
public enum EExclusionMask : uint
{
	Terrain = 1,
	Water = 2,
	Both = Terrain | Water,
}

/// <summary>Conversion of exclusion volumes to native physics records.</summary>
internal sealed class ExclusionVolumeInterop
{
	// Keep the largest registration on the engine's owner thread. Only the current slices are valid during a call.

	private Vector3d[] m_points = [];
	private Native.ExclusionVolumeDesc[] m_descs = [];

	/// <summary>Convert 'volumes' to native records and pass them to 'call' with their count. Hull points stay pinned only for the call.</summary>
	internal unsafe void WithNative<T>(IReadOnlyList<ExclusionVolume> volumes, T owner, Func<T, IntPtr, uint, EStatus> call)
	{
		// Gather every hull point into one array so a single pin covers all records.
		var point_count = 0;
		for (var i = 0; i != volumes.Count; ++i)
			point_count = checked(point_count + volumes[i].HullPoints.Count);

		// A smaller replacement must not submit stale descriptors from the previous set.
		if (m_points.Length < point_count)
			m_points = new Vector3d[point_count];

		if (m_descs.Length < volumes.Count)
			m_descs = new Native.ExclusionVolumeDesc[volumes.Count];

		// Rebuild pointers under the current pin, including after the arrays have moved.
		var points = m_points.AsSpan(0, point_count);
		var descs = m_descs.AsSpan(0, volumes.Count);
		fixed (Vector3d* points_ptr = points)
		fixed (Native.ExclusionVolumeDesc* descs_ptr = descs)
		{
			// Fill each record, pointing hull records at their slice of the pinned point array.
			var next = 0;
			for (var i = 0; i != volumes.Count; ++i)
			{
				// The mask is passed through unchanged so the native side reports bits that physics does not define.
				var v = volumes[i];
				var first = next;
				for (var j = 0; j != v.HullPoints.Count; ++j)
					points[next++] = v.HullPoints[j];

				// Supply only this hull's points to the native copy.
				descs[i] = new Native.ExclusionVolumeDesc
				{
					m_header = NativeHeader.Create<Native.ExclusionVolumeDesc>(),
					m_shape = v.Shape,
					m_mask = v.Mask,
					m_position = v.Position,
					m_rotation_x = v.Rotation.x,
					m_rotation_y = v.Rotation.y,
					m_rotation_z = v.Rotation.z,
					m_rotation_w = v.Rotation.w,
					m_radius = v.Radius,
					m_half_extents = v.HalfExtents,
					m_half_length = v.HalfLength,
					m_hull_points = v.HullPoints.Count != 0 ? (IntPtr)(points_ptr + first) : IntPtr.Zero,
					m_hull_point_count = (uint)v.HullPoints.Count,
				};
			}
			Native.Check(call(owner, (IntPtr)descs_ptr, (uint)descs.Length));
		}
	}
}

/// <summary>
/// A circular flattened pad blended into the terrain, matching TerrainDecalDesc in physics-dll.h.
/// Inside 'm_pad_radius' the surface height is 'm_height'; it blends smoothly back to the terrain by 'm_blend_radius'.
/// Callers keep 'm_height' within the terrain's height range; 'm_user' is an opaque caller tag.
/// </summary>
[StructLayout(LayoutKind.Sequential)]
public readonly struct TerrainDecal
{
	public readonly Vector2d m_centre;
	public readonly double m_pad_radius, m_blend_radius, m_height;
	public readonly uint m_user;
	private readonly uint m_reserved;

	/// <summary>Specify a decal in world metres. Requires 0 &lt;= pad_radius &lt; blend_radius.</summary>
	public TerrainDecal(Vector2d centre, double pad_radius, double blend_radius, double height, uint user = 0)
	{
		m_centre = centre;
		m_pad_radius = pad_radius;
		m_blend_radius = blend_radius;
		m_height = height;
		m_user = user;
		m_reserved = 0;
	}
}