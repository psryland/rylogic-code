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

/// <summary>Complete immutable baseline terrain settings copied into an engine; zero spacing selects its shared sampling default.</summary>
[StructLayout(LayoutKind.Sequential)]
public readonly struct TerrainConfiguration
{
	private readonly NativeHeader m_header;
	public readonly uint m_seed;
	public readonly int m_material_id;
	public readonly double m_supported_coordinate, m_sea_level_bias, m_uplift_height, m_mountain_base, m_basin_depth, m_basin_threshold;
	public readonly TerrainBand m_regional_base, m_region_selector, m_region_uplift, m_domain_warp, m_plains, m_hills, m_mountains, m_basin_selector;
	public readonly float m_surface_spacing;
	private readonly uint m_reserved;

	/// <summary>Specify every baseline field so replacing a package cannot silently change a saved landscape.</summary>
	public TerrainConfiguration(uint seed, int material_id, double supported_coordinate, double sea_level_bias, double uplift_height, double mountain_base, double basin_depth, double basin_threshold,
		TerrainBand regional_base, TerrainBand region_selector, TerrainBand region_uplift, TerrainBand domain_warp, TerrainBand plains, TerrainBand hills, TerrainBand mountains, TerrainBand basin_selector, float surface_spacing = 0)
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
		m_surface_spacing = surface_spacing;
		m_reserved = 0;
	}
}


/// <summary>The analytic shape of an exclusion volume, matching EExclusionShape in physics-dll.h.</summary>
public enum EExclusionShape : uint
{
	Sphere = 0,
	Box = 1,
	Capsule = 2,
	ConvexHull = 3,
}

/// <summary>The surfaces an exclusion volume removes, as bit flags, matching EExclusionMask in physics-dll.h.</summary>
[Flags]
public enum EExclusionMask : uint
{
	Terrain = 1,
	Water = 2,
	Both = Terrain | Water,
}

/// <summary>
/// A world-space volume, in metres, that removes terrain, water, or both inside it. Points on the boundary are inside.
/// Terrain inside a terrain-excluding volume is empty space: bodies pass through it and rest on any solid left around it.
/// Water inside a water-excluding volume is absent: buoyancy treats those parts of a body as dry.
/// Create volumes with the static factory methods. Capsule axes are the volume's local Z; hull points are in volume-local space.
/// </summary>
public sealed class ExclusionVolume
{
	private ExclusionVolume(EExclusionShape shape, EExclusionMask mask, Vector3d position, Quat rotation, double radius, Vector3d half_extents, double half_length, Vector3d[]? hull_points)
	{
		Shape = shape;
		Mask = mask;
		Position = position;
		Rotation = rotation;
		Radius = radius;
		HalfExtents = half_extents;
		HalfLength = half_length;
		HullPoints = hull_points ?? Array.Empty<Vector3d>();
	}

	/// <summary>Create a sphere of 'radius' centred on 'position'.</summary>
	public static ExclusionVolume Sphere(EExclusionMask mask, Vector3d position, double radius)
	{
		return new ExclusionVolume(EExclusionShape.Sphere, mask, position, Quat.Identity, radius, default, 0, null);
	}

	/// <summary>Create a box with 'half_extents' along its local axes, centred on 'position' with orientation 'rotation'.</summary>
	public static ExclusionVolume Box(EExclusionMask mask, Vector3d position, Quat rotation, Vector3d half_extents)
	{
		return new ExclusionVolume(EExclusionShape.Box, mask, position, rotation, 0, half_extents, 0, null);
	}

	/// <summary>Create a capsule of 'radius' whose axis segment runs from -half_length to +half_length along its local Z.</summary>
	public static ExclusionVolume Capsule(EExclusionMask mask, Vector3d position, Quat rotation, double radius, double half_length)
	{
		return new ExclusionVolume(EExclusionShape.Capsule, mask, position, rotation, radius, default, half_length, null);
	}

	/// <summary>Create the convex hull of 'points' (volume-local space). The points are copied.</summary>
	public static ExclusionVolume ConvexHull(EExclusionMask mask, Vector3d position, Quat rotation, ReadOnlySpan<Vector3d> points)
	{
		return new ExclusionVolume(EExclusionShape.ConvexHull, mask, position, rotation, 0, default, 0, points.ToArray());
	}

	/// <summary>The analytic shape.</summary>
	public EExclusionShape Shape { get; }

	/// <summary>The surfaces this volume removes.</summary>
	public EExclusionMask Mask { get; }

	/// <summary>World-space position of the volume origin.</summary>
	public Vector3d Position { get; }

	/// <summary>Orientation of the volume. Need not be unit length but must not be zero.</summary>
	public Quat Rotation { get; }

	/// <summary>Sphere or capsule radius.</summary>
	public double Radius { get; }

	/// <summary>Box half extents along the local axes.</summary>
	public Vector3d HalfExtents { get; }

	/// <summary>Capsule half length along the local Z axis.</summary>
	public double HalfLength { get; }

	/// <summary>Convex hull points in volume-local space.</summary>
	public IReadOnlyList<Vector3d> HullPoints { get; }

	/// <summary>Convert 'volumes' to native records and pass them to 'call' with their count. Hull points stay pinned only for the call.</summary>
	internal static unsafe void WithNative(IReadOnlyList<ExclusionVolume> volumes, Func<IntPtr, uint, EStatus> call)
	{
		// Gather every hull point into one array so a single pin covers all records.
		var point_count = 0;
		foreach (var volume in volumes)
			point_count += volume.HullPoints.Count;

		var points = new Vector3d[point_count];
		var descs = new Native.ExclusionVolumeDesc[volumes.Count];
		fixed (Vector3d* points_ptr = points)
		fixed (Native.ExclusionVolumeDesc* descs_ptr = descs)
		{
			// Fill each record, pointing hull records at their slice of the pinned point array.
			var next = 0;
			for (var i = 0; i != volumes.Count; ++i)
			{
				var v = volumes[i];
				var first = next;
				foreach (var p in v.HullPoints)
					points[next++] = p;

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
			Native.Check(call((IntPtr)descs_ptr, (uint)descs.Length));
		}
	}

	/// <summary>
	/// Build the single-precision exclusion blob of 'volumes', of every mask, with X and Y relative to ('origin_x', 'origin_y') and Z absolute
	/// (see exclusion_volumes.hlsli). Renderers read it with ExclusionContains and choose the mask they test; for example the View3D ocean takes a
	/// blob with its origin at the world origin. An empty list gives a header-only blob.
	/// </summary>
	public static unsafe byte[] BuildBlob(IReadOnlyList<ExclusionVolume> volumes, double origin_x, double origin_y)
	{
		// Query the size, then fill a buffer of exactly that size. The native side builds the blob in reused per-thread storage.
		var blob = Array.Empty<byte>();
		var origin = new[] { origin_x, origin_y };
		WithNative(volumes, (ptr, count) =>
		{
			// A size query reports BufferTooSmall with the required size.
			fixed (double* origin_ptr = origin)
			{
				var status = Native.Physics_ExclusionBlob(ptr, count, origin_ptr, IntPtr.Zero, 0, out var required);
				if (status != EStatus.BufferTooSmall)
					return status;

				blob = new byte[required];
				fixed (byte* blob_ptr = blob)
					return Native.Physics_ExclusionBlob(ptr, count, origin_ptr, (IntPtr)blob_ptr, required, out required);
			}
		});
		return blob;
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