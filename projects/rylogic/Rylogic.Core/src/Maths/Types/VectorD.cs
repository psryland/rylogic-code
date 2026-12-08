//***************************************************
// Double-precision vectors
//  Copyright (c) Rylogic Ltd 2026
//***************************************************
using System.Runtime.InteropServices;

namespace Rylogic.Maths;

/// <summary>Two-component double-precision vector, for world coordinates that need more precision than float. Layout matches two native doubles.</summary>
[StructLayout(LayoutKind.Sequential)]
public readonly struct Vector2d
{
	public readonly double x;
	public readonly double y;

	/// <summary>Specify both components.</summary>
	public Vector2d(double x, double y)
	{
		this.x = x;
		this.y = y;
	}
}

/// <summary>Three-component double-precision vector, for world coordinates that need more precision than float. Layout matches three native doubles.</summary>
[StructLayout(LayoutKind.Sequential)]
public readonly struct Vector3d
{
	public readonly double x;
	public readonly double y;
	public readonly double z;

	/// <summary>Specify all three components.</summary>
	public Vector3d(double x, double y, double z)
	{
		this.x = x;
		this.y = y;
		this.z = z;
	}
}
