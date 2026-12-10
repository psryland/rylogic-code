using System.Runtime.InteropServices;

namespace Rylogic.Physics;

/// <summary>
/// How a body's surface is covered with sample cells against one counterpart surface (terrain, wall or water), matching SurfaceSamplingDesc in
/// physics-dll.h. All values are metres. Each body gets a spacing from the size of its whole shape: larger bodies accept larger gaps, and the
/// spacing is clamped into [min_spacing, max_spacing]. 'finest_detail' is the smallest radius of curvature of the counterpart surface.
/// Zero selects the default for each field: no curvature limit for 'finest_detail', the owner's default spacing for 'min_spacing', and
/// 'min_spacing' for 'max_spacing'. So the default value gives the owner's fixed default spacing.
/// </summary>
[StructLayout(LayoutKind.Sequential)]
public readonly struct SurfaceSampling
{
	public readonly float m_finest_detail;
	public readonly float m_min_spacing;
	public readonly float m_max_spacing;
	private readonly uint m_reserved;

	/// <summary>Specify the counterpart's finest detail and the spacing limits; zero selects each field's default.</summary>
	public SurfaceSampling(float finest_detail, float min_spacing, float max_spacing)
	{
		// Native validation rejects negative or misordered limits.
		m_finest_detail = finest_detail;
		m_min_spacing = min_spacing;
		m_max_spacing = max_spacing;
		m_reserved = 0;
	}

	/// <summary>Use 'spacing' everywhere on every body.</summary>
	public static SurfaceSampling Fixed(float spacing)
	{
		// Equal limits make the body size and finest detail irrelevant.
		return new SurfaceSampling(0, spacing, spacing);
	}
}
