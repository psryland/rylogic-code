using System.Runtime.InteropServices;

namespace Rylogic.Physics;

/// <summary>Four-component integer vector, matching Vector4i in physics-dll.h.</summary>
[StructLayout(LayoutKind.Sequential)]
public struct Vector4i
{
	public int x;
	public int y;
	public int z;
	public int w;

	/// <summary>Specify all four components.</summary>
	public Vector4i(int x, int y, int z, int w)
	{
		this.x = x;
		this.y = y;
		this.z = z;
		this.w = w;
	}
}
