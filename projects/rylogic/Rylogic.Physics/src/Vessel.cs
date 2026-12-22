using System;
using System.Runtime.InteropServices;
using Microsoft.Win32.SafeHandles;
using Rylogic.Maths;

namespace Rylogic.Physics;

/// <summary>One outer landmark in local metres, with X measured from the centre plane and Z upwards.</summary>
[StructLayout(LayoutKind.Sequential)]
public readonly record struct VesselPoint(double X, double Y, double Z);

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

	/// <summary>Supply stride landmarks per increasing Y station, from keel to rim with nondecreasing X and Z, in metres.
	/// Tapered ends fill with solid stock below two thicknesses of half-width, down to a vertical edge at zero.
	/// Leave room in the adjoining span for the joint and end wall.</summary>
	public Vessel(VesselPoint[] landmarks, int stride, double thickness) : this(landmarks, stride, thickness, true)
	{}

	/// <summary>Validate the same shape and return its material geometry without building water exclusions or a reservoir.</summary>
	public static (v4[][] Walls, v4[][] Faces, int MaxChildren) Preview(VesselPoint[] landmarks, int stride, double thickness)
	{
		// Only complete vessels can escape as queryable objects.
		using var shape = new Vessel(landmarks, stride, thickness, false);
		return (shape.Walls, shape.Faces, shape.MaxChildren);
	}

	/// <summary>Compile the requested geometry groups into independent snapshots.</summary>
	private Vessel(VesselPoint[] landmarks, int stride, double thickness, bool include_water)
	{
		// Check the ABI before acquiring an owner whose release requires the matching DLL.
		if (landmarks == null)
			throw new ArgumentNullException(nameof(landmarks));

		// No context token or graphics device is required.
		Native.EnsureLoaded();
		if (Native.Physics_ApiVersion() != Native.ApiVersion)
			throw new PhysicsException(EStatus.IncompatibleVersion, "The managed and native Physics API versions do not match.");

		// Station data is borrowed only during compilation.
		Native.VesselInfo info;
		fixed (VesselPoint* ptr = landmarks)
			Check(Native.Physics_VesselCreate(ptr, landmarks.Length, stride, thickness, include_water ? 1 : 0, out m_handle, out info));

		// Copy static geometry once. Dispose the native owner if managed allocation or export fails.
		try
		{
			// Keep integrated quantities at double precision.
			MaterialVolume = info.m_material_volume;
			Capacity = info.m_capacity;
			MaxChildren = info.m_max_children;
			var points = new v4[info.m_vertices];
			var sizes = new int[checked(info.m_walls + info.m_faces + info.m_masks)];
			fixed (v4* ptr = points)
			fixed (int* lengths = sizes)
				Check(Native.Physics_VesselCopy(m_handle, ptr, points.Length, lengths, sizes.Length, out _));

			// The ABI groups complete primitives, not individual face indices.
			var offset = 0;
			var primitive = 0;
			Walls = Take(info.m_walls);
			Faces = Take(info.m_faces);
			Masks = Take(info.m_masks);

			// Unpack one primitive group in native vertex order.
			v4[][] Take(int count)
			{
				// Each snapshot is independent of the native storage.
				var group = new v4[count][];
				for (int i = 0; i != count; ++i)
				{
					// Advance only by complete primitives.
					var length = sizes[primitive++];
					group[i] = points.AsSpan(offset, length).ToArray();
					offset += length;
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

	/// <summary>Maximum convex leaves per assembled compound, including any attached stock.</summary>
	public int MaxChildren { get; }

	/// <summary>Disjoint convex material regions as unordered point clouds.</summary>
	public v4[][] Walls { get; }

	/// <summary>Only exposed triangles, wound out of the material.</summary>
	public v4[][] Faces { get; }

	/// <summary>Convex water exclusions covering the cavity and the inner half of the material.</summary>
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
		internal int m_walls, m_faces, m_masks, m_vertices, m_max_children;
	}

	[DllImport(Dll)] internal static extern EStatus Physics_VesselCreate(VesselPoint* points, int count, int stride, double thickness, int include_water, out VesselHandle vessel, out VesselInfo info);
	[DllImport(Dll)] internal static extern void Physics_VesselDestroy(IntPtr vessel);
	[DllImport(Dll)] internal static extern EStatus Physics_VesselCopy(VesselHandle vessel, v4* points, int capacity, int* sizes, int size_count, out int required);
	[DllImport(Dll)] internal static extern EStatus Physics_VesselBelow(VesselHandle vessel, double nx, double ny, double nz, double height, out VesselFill result);
	[DllImport(Dll)] internal static extern EStatus Physics_VesselSolve(VesselHandle vessel, double nx, double ny, double nz, double volume, double volume_tol, double height_tol, out VesselFill result);
	[DllImport(Dll)] internal static extern EStatus Physics_VesselSection(VesselHandle vessel, double nx, double ny, double nz, double height, v4* points, int capacity, out int required);
}
