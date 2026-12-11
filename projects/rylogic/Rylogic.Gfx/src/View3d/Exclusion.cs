using System;
using System.Collections.Generic;
using System.Runtime.InteropServices;
using Rylogic.Maths;
#if PR_UNITTESTS
using Rylogic.UnitTests;
#endif

namespace Rylogic.Gfx;

public sealed partial class View3d
{
	/// <summary>Native exclusion volume record; see ExclusionVolumeDesc in view3d-dll.h. Hull points are borrowed for the duration of the call.</summary>
	[StructLayout(LayoutKind.Sequential)]
	internal struct ExclusionVolumeDesc
	{
		public EExclusionShape m_shape;
		public uint m_mask;
		public Vector3d m_position;
		public double m_rotation_x;
		public double m_rotation_y;
		public double m_rotation_z;
		public double m_rotation_w;
		public double m_radius;
		public Vector3d m_half_extents;
		public double m_half_length;
		public IntPtr m_hull_points;
		public uint m_hull_point_count;
		public uint m_reserved;
	}

	/// <summary>
	/// Pack 'volumes' into one exclusion blob about (origin_x, origin_y), for shaders that read it with ExclusionContains (see
	/// pr/geometry/exclusion_volumes.hlsli). X and Y are stored relative to the origin and Z is absolute. Every mask is kept; the reader chooses
	/// the bits it tests. No volumes give the 48-byte header-only blob. Throws ArgumentException, with the native error message, if any volume is invalid.
	/// </summary>
	public unsafe byte[] ExclusionBlob(IReadOnlyList<ExclusionVolume> volumes, double origin_x, double origin_y)
	{
		// Gather every hull point into one array so a single pin covers all records.
		var point_count = 0;
		foreach (var volume in volumes)
			point_count += volume.HullPoints.Count;

		var points = new Vector3d[point_count];
		var descs = new ExclusionVolumeDesc[volumes.Count];
		var origin = stackalloc double[2] { origin_x, origin_y };
		fixed (Vector3d* points_ptr = points)
		fixed (ExclusionVolumeDesc* descs_ptr = descs)
		{
			// Fill each record, pointing hull records at their slice of the pinned point array.
			var next = 0;
			for (var i = 0; i != volumes.Count; ++i)
			{
				// Shapes and masks are passed through unchanged so the native side reports invalid values.
				var v = volumes[i];
				var first = next;
				foreach (var p in v.HullPoints)
					points[next++] = p;

				descs[i] = new ExclusionVolumeDesc
				{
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

			// Query the size first; a too-small buffer fails without an error report, so a zero size means the volumes were rejected.
			LastError = null;
			View3D_ExclusionBlob(descs_ptr, (uint)descs.Length, origin, null, 0, out var required);
			if (required == 0)
				throw new ArgumentException(LastError?.Message ?? "The exclusion volumes were rejected.", nameof(volumes));

			// Build the blob into a buffer of the reported size.
			var blob = new byte[required];
			fixed (byte* blob_ptr = blob)
			{
				if (!View3D_ExclusionBlob(descs_ptr, (uint)descs.Length, origin, blob_ptr, required, out required))
					throw new ArgumentException(LastError?.Message ?? "The exclusion volumes were rejected.", nameof(volumes));
			}
			return blob;
		}
	}

	[DllImport(Dll)]
	[return: MarshalAs(UnmanagedType.Bool)]
	private static unsafe extern bool View3D_ExclusionBlob(ExclusionVolumeDesc* volumes, uint count, double* origin_xy, byte* buffer, uint capacity, out uint out_required);
}

#if PR_UNITTESTS
/// <summary>Validate the managed exclusion blob builder against the native View3D DLL.</summary>
[TestFixture]
[TestFlags(EUnitTestFlags.Serial)] // View3d is a thread-affine process singleton shared with other native fixtures.
public class ExclusionBlobTests
{
	/// <summary>The volume record matches the native layout.</summary>
	[Test]
	public void Layout()
	{
		Assert.Equal(120, Marshal.SizeOf<View3d.ExclusionVolumeDesc>());
		Assert.Equal(104, Marshal.OffsetOf<View3d.ExclusionVolumeDesc>(nameof(View3d.ExclusionVolumeDesc.m_hull_points)).ToInt32());
	}

	/// <summary>Blobs hold every volume whatever its bits, an empty list gives the header only, and invalid volumes throw.</summary>
	[Test]
	public void Build()
	{
		// Building needs an initialised View3D, which is skipped when the native DLL is unavailable.
		var view3d = View3dValidator.Instance;
		if (view3d == null)
			return;

		// The header starts with the volume count, so it records every volume including one with a bit no consumer here defines.
		var cube = new[] { new Vector3d(-1, -1, -1), new Vector3d(1, -1, -1), new Vector3d(-1, 1, -1), new Vector3d(1, 1, -1), new Vector3d(-1, -1, 1), new Vector3d(1, -1, 1), new Vector3d(-1, 1, 1), new Vector3d(1, 1, 1) };
		var volumes = new[]
		{
			ExclusionVolume.Box(2, new Vector3d(0, 0, 0), Quat.Identity, new Vector3d(2, 2, 100)),
			ExclusionVolume.ConvexHull(3, new Vector3d(20, 0, 0), Quat.Identity, cube),
			ExclusionVolume.Capsule(0x100, new Vector3d(40, 0, 0), Quat.Identity, 0.5, 2),
		};
		var blob = view3d.ExclusionBlob(volumes, 10, 20);
		Assert.Equal(3u, BitConverter.ToUInt32(blob, 0));
		Assert.Equal(48, view3d.ExclusionBlob(Array.Empty<ExclusionVolume>(), 0, 0).Length);

		// Invalid geometry and zero masks are rejected.
		Assert.Throws<ArgumentException>(() => view3d.ExclusionBlob(new[] { ExclusionVolume.Sphere(2, new Vector3d(0, 0, 0), -1) }, 0, 0));
		Assert.Throws<ArgumentException>(() => view3d.ExclusionBlob(new[] { ExclusionVolume.Sphere(0, new Vector3d(0, 0, 0), 1) }, 0, 0));
	}
}
#endif
