using System.Runtime.InteropServices;
using Rylogic.Maths;

namespace Rylogic.Physics;

/// <summary>Immutable inward-facing cylinder, unlimited in height. Discrete contacts use current geometry without speed or timestep restrictions.</summary>
[StructLayout(LayoutKind.Sequential)]
public readonly struct CylindricalBoundaryConfiguration
{
	private readonly NativeHeader m_header;
	public readonly Vector2d m_centre;
	public readonly double m_radius;
	public readonly int m_material_id;
	public readonly SurfaceSampling m_surface;

	/// <summary>Specify cylinder geometry in metres and how each body is sampled against the wall. The wall's own radius is its finest detail, so 'surface.m_finest_detail' must be zero.</summary>
	public CylindricalBoundaryConfiguration(Vector2d centre, double radius, int material_id = 0, SurfaceSampling surface = default)
	{
		m_header = NativeHeader.Create<CylindricalBoundaryConfiguration>();
		m_centre = centre;
		m_radius = radius;
		m_material_id = material_id;
		m_surface = surface;
	}
}
