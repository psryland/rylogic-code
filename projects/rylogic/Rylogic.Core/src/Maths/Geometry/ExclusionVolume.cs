//***************************************************
// Exclusion volumes
//  Copyright (c) Rylogic Ltd 2026
//***************************************************
using System;
using System.Collections.Generic;

namespace Rylogic.Maths;

/// <summary>The analytic shape of an exclusion volume. Values match EExclusionShape in pr/geometry/exclusion_volumes.h.</summary>
public enum EExclusionShape : uint
{
	Sphere = 0,
	Box = 1,
	Capsule = 2,
	ConvexHull = 3,
}

/// <summary>
/// A world-space volume, in metres, with a set of selection bits. Points on the boundary are inside.
/// The geometry gives the bits no meaning: each consumer, such as a physics engine or a renderer, decides what the bits it tests select.
/// The mask must be non-zero; consumers may reject bits they do not define.
/// Create volumes with the static factory methods. Capsule axes are the volume's local Z; hull points are in volume-local space.
/// The native library validates the volumes when they are used (see pr::geometry::ExclusionSet).
/// </summary>
public sealed class ExclusionVolume
{
	private ExclusionVolume(EExclusionShape shape, uint mask, Vector3d position, Quat rotation, double radius, Vector3d half_extents, double half_length, Vector3d[] hull_points)
	{
		Shape = shape;
		Mask = mask;
		Position = position;
		Rotation = rotation;
		Radius = radius;
		HalfExtents = half_extents;
		HalfLength = half_length;
		HullPoints = hull_points;
	}

	/// <summary>Create a sphere of 'radius' centred on 'position'.</summary>
	public static ExclusionVolume Sphere(uint mask, Vector3d position, double radius)
	{
		return new ExclusionVolume(EExclusionShape.Sphere, mask, position, Quat.Identity, radius, default, 0, Array.Empty<Vector3d>());
	}

	/// <summary>Create a box with 'half_extents' along its local axes, centred on 'position' with orientation 'rotation'.</summary>
	public static ExclusionVolume Box(uint mask, Vector3d position, Quat rotation, Vector3d half_extents)
	{
		return new ExclusionVolume(EExclusionShape.Box, mask, position, rotation, 0, half_extents, 0, Array.Empty<Vector3d>());
	}

	/// <summary>Create a capsule of 'radius' whose axis segment runs from -half_length to +half_length along its local Z.</summary>
	public static ExclusionVolume Capsule(uint mask, Vector3d position, Quat rotation, double radius, double half_length)
	{
		return new ExclusionVolume(EExclusionShape.Capsule, mask, position, rotation, radius, default, half_length, Array.Empty<Vector3d>());
	}

	/// <summary>Create the convex hull of 'points' (volume-local space). The points are copied.</summary>
	public static ExclusionVolume ConvexHull(uint mask, Vector3d position, Quat rotation, ReadOnlySpan<Vector3d> points)
	{
		return new ExclusionVolume(EExclusionShape.ConvexHull, mask, position, rotation, 0, default, 0, points.ToArray());
	}

	/// <summary>The analytic shape.</summary>
	public EExclusionShape Shape { get; }

	/// <summary>The selection bits of this volume. Their meaning belongs to the consumer.</summary>
	public uint Mask { get; }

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

	/// <summary>Convex hull points in volume-local space. Empty for other shapes.</summary>
	public IReadOnlyList<Vector3d> HullPoints { get; }
}
