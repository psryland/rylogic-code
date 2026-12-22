using System;
using System.Runtime.InteropServices;
using Microsoft.Win32.SafeHandles;
using Rylogic.Maths;

namespace Rylogic.Physics;

/// <summary>Outside half-width along X at a Y station, both in metres.</summary>
[StructLayout(LayoutKind.Sequential)]
public readonly record struct VesselRib(double Position, double HalfWidth);

/// <summary>Local plane height, cubic metres below it and first moment in metres to the fourth power.</summary>
[StructLayout(LayoutKind.Sequential)]
public readonly struct VesselFill
{
	private readonly double m_height, m_volume;
	private readonly Vector3d m_moment;
	private readonly double m_residual;
	private readonly int m_converged;

	public double Height => m_height;
	public double Volume => m_volume;
	public Vector3d FirstMoment => m_moment;
	public Vector3d? Centroid => m_volume > 0 ? new Vector3d(m_moment.x / m_volume, m_moment.y / m_volume, m_moment.z / m_volume) : null;
	public double Residual => m_residual;
	public bool Converged => m_converged != 0;
}

/// <summary>An open symmetric vessel, independent of any engine. Geometry arrays are caller-owned snapshots and never affect fill queries.</summary>
public sealed unsafe class Vessel : IDisposable
{
	private readonly VesselHandle m_handle;

	/// <summary>Compile increasing stations with vertical sides, a floor at Z=0 and a rim at height. All dimensions are metres.</summary>
	public Vessel(VesselRib[] ribs, double height, double thickness)
	{
		// Check the ABI before acquiring an owner whose release requires the matching DLL.
		if (ribs == null)
			throw new ArgumentNullException(nameof(ribs));

		// No context token or graphics device is required.
		Native.EnsureLoaded();
		if (Native.Physics_ApiVersion() != Native.ApiVersion)
			throw new PhysicsException(EStatus.IncompatibleVersion, "The managed and native Physics API versions do not match.");

		// Station data is borrowed only during compilation.
		Native.VesselInfo info;
		fixed (VesselRib* ptr = ribs)
			Check(Native.Physics_VesselCreate(ptr, ribs.Length, height, thickness, out m_handle, out info));

		// Copy static geometry once. Dispose the native owner if managed allocation or export fails.
		try
		{
			// Keep integrated quantities at double precision.
			MaterialVolume = info.m_material_volume;
			Capacity = info.m_capacity;
			var points = new v4[checked(8 * info.m_walls + 4 * info.m_faces + 8 * info.m_masks)];
			fixed (v4* ptr = points)
				Check(Native.Physics_VesselCopy(m_handle, ptr, points.Length, out _));

			// The ABI groups complete primitives, not individual face indices.
			var offset = 0;
			Walls = Take(info.m_walls, 8);
			Faces = Take(info.m_faces, 4);
			Masks = Take(info.m_masks, 8);

			// Unpack one primitive group in native vertex order.
			v4[][] Take(int count, int stride)
			{
				// Each snapshot is independent of the native storage.
				var group = new v4[count][];
				for (int i = 0; i != count; ++i)
				{
					// Advance only by complete primitives.
					group[i] = points.AsSpan(offset, stride).ToArray();
					offset += stride;
				}
				return group;
			}
		}
		catch
		{
			// No owner escapes a failed constructor.
			m_handle.Dispose();
			throw;
		}
	}

	/// <summary>Solid material in cubic metres, excluding the cavity.</summary>
	public double MaterialVolume { get; }

	/// <summary>Cubic metres up to the virtual closure across the rim.</summary>
	public double Capacity { get; }

	/// <summary>Disjoint convex prisms: CCW bottom viewed from above, then matching top.</summary>
	public v4[][] Walls { get; }

	/// <summary>Only exposed quads, wound out of the material.</summary>
	public v4[][] Faces { get; }

	/// <summary>Water exclusion prisms ending halfway into the walls and floor.</summary>
	public v4[][] Masks { get; }

	/// <summary>Measure the cavity where dot(unit normal, local point) is at most height.</summary>
	public VesselFill Below(Vector3d normal, double height)
	{
		// SafeHandle pins the immutable partition throughout each query.
		Check(Native.Physics_VesselBelow(m_handle, normal.x, normal.y, normal.z, height, out var result));
		return result;
	}

	/// <summary>Invert cubic metres along a local unit normal. Tolerances are absolute cubic metres and metres respectively.</summary>
	public VesselFill Solve(Vector3d normal, double volume, double volume_tolerance, double height_tolerance)
	{
		// Keep the signed achieved-minus-requested volume error even when height tolerance ends the search.
		Check(Native.Physics_VesselSolve(m_handle, normal.x, normal.y, normal.z, volume, volume_tolerance, height_tolerance, out var result));
		return result;
	}

	/// <summary>Return the required vertex count and write complete triangles facing the unit normal only if the destination fits.</summary>
	public int Section(Vector3d normal, double height, Span<v4> destination)
	{
		// An empty span queries the size without retaining any native buffers.
		fixed (v4* ptr = destination)
		{
			// A short destination is a sizing request rather than a partial export.
			var status = Native.Physics_VesselSection(m_handle, normal.x, normal.y, normal.z, height, ptr, destination.Length, out var required);
			if (status != EStatus.BufferTooSmall)
				Check(status);

			// Count vertices rather than triangles to match the span length.
			return required;
		}
	}

	/// <summary>Release the native partition; copied geometry remains available.</summary>
	public void Dispose()
	{
		// In-flight readers retain their own safe-handle reference.
		m_handle.Dispose();
	}

	// Preserve the native section diagnostic as an argument error.
	private static void Check(EStatus status)
	{
		// Leave allocation, runtime and ABI errors distinguishable.
		try
		{
			// Retrieve the calling thread's error before any other native call.
			Native.Check(status);
		}
		catch (PhysicsException ex) when (ex.Status == EStatus.InvalidArgument)
		{
			// Invalid designs and queries are caller errors.
			throw new ArgumentException(ex.Message, ex);
		}
	}
}

/// <summary>Owns an immutable native vessel while permitting concurrent queries.</summary>
internal sealed class VesselHandle : SafeHandleZeroOrMinusOneIsInvalid
{
	// The marshaller supplies the handle on successful construction.
	public VesselHandle() : base(true)
	{}

	// Release without requiring a live physics context.
	protected override bool ReleaseHandle()
	{
		// Native destruction cannot fail.
		Native.Physics_VesselDestroy(handle);
		return true;
	}
}

/// <summary>Pure geometry functions in the native Physics DLL.</summary>
internal static unsafe partial class Native
{
	// Integrals and primitive counts returned at construction.
	[StructLayout(LayoutKind.Sequential)]
	internal struct VesselInfo
	{
		internal double m_material_volume, m_capacity;
		internal int m_walls, m_faces, m_masks;
	}

	[DllImport(Dll)] internal static extern EStatus Physics_VesselCreate(VesselRib* ribs, int count, double height, double thickness, out VesselHandle vessel, out VesselInfo info);
	[DllImport(Dll)] internal static extern void Physics_VesselDestroy(IntPtr vessel);
	[DllImport(Dll)] internal static extern EStatus Physics_VesselCopy(VesselHandle vessel, v4* points, int capacity, out int required);
	[DllImport(Dll)] internal static extern EStatus Physics_VesselBelow(VesselHandle vessel, double nx, double ny, double nz, double height, out VesselFill result);
	[DllImport(Dll)] internal static extern EStatus Physics_VesselSolve(VesselHandle vessel, double nx, double ny, double nz, double volume, double volume_tol, double height_tol, out VesselFill result);
	[DllImport(Dll)] internal static extern EStatus Physics_VesselSection(VesselHandle vessel, double nx, double ny, double nz, double height, v4* points, int capacity, out int required);
}
