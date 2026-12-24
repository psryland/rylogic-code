using System;
using System.Runtime.InteropServices;
using Microsoft.Win32.SafeHandles;
using Rylogic.Maths;

namespace Rylogic.Physics;

/// <summary>
/// Water that applies buoyancy, drag, added mass, and wave damping to every dynamic shaped body and articulation link. The surface is a height field
/// over world XY (+Z up) with its own gravity along -Z: the still-water level plus optional wave elements (see <see cref="Engine.SetWater"/>). Forces are integrated over surface
/// cells that cover each body's shape and applied implicitly, so light bodies settle onto the water instead of bouncing. Water is not a collision
/// contact, so material restitution has no effect on it. Bodies that cannot reach the surface during a step cost no water work.
/// The force parameters match the native WaterConfig; see pr/physics/integrator/engine_water.h for their full meaning.
/// </summary>
public readonly struct WaterConfiguration
{
	/// <summary>Default ratio of the largest (crest to trough) wave height to the water depth.</summary>
	public const float DefaultBreakingRatio = 0.78f;

	/// <summary>Default crest sharpness of waves at the breaking height. Zero leaves crests unchanged.</summary>
	public const float DefaultShoreSharpness = 0.0f;

	public readonly double m_level;
	public readonly float m_density;
	public readonly float m_gravity;
	public readonly float m_linear_drag_time_constant;
	public readonly float m_angular_drag_time_constant;
	public readonly float m_quadratic_drag_coefficient;
	public readonly float m_tangential_drag_coefficient;
	public readonly float m_added_mass_coefficient;
	public readonly float m_radiation_damping;
	public readonly float m_wave_resistance;
	public readonly SurfaceSampling m_surface;
	public readonly float m_air_density;
	public readonly float m_breaking_ratio;
	public readonly float m_shore_sharpness;
	public readonly float m_repeat_period;

	/// <summary>
	/// Specify the still-water level (m) and the water's density (kg/m³) and force model.
	/// 'linear_drag_time_constant' and 'angular_drag_time_constant' (s) are the e-folding times of the viscous volume drag for a fully submerged
	/// body with the water's density; zero or less disables them. 'quadratic_drag_coefficient' is the normal form-drag coefficient and
	/// 'tangential_drag_coefficient' the skin-friction coefficient. 'added_mass_coefficient' is the fraction of displaced water that moves with a body.
	/// 'radiation_damping' and 'wave_resistance' scale the wave-making damping (1 is the physical estimate, 0 disables it). 'surface' is how each body's surface is sampled, with
	/// 'finest_detail' the smallest radius of curvature of the water surface; finer sampling is more accurate and costs more. The default is a fixed 0.25 m. 'air_density' (kg/m³) is the air acting on the dry part of bodies
	/// touching the water and, with <see cref="Engine.SetWindField"/>, on fully dry bodies. 'breaking_ratio' limits the total wave amplitude to half this fraction of the depth where terrain heights are known
	/// (see <see cref="Engine.SetWaterBathymetry"/>). 'shore_sharpness', in [0, 0.9], is the crest sharpness that waves reach at the breaking height.
	/// 'repeat_period' (s) is the period after which every wave element repeats, so the engine can wrap long clocks without losing precision; zero
	/// means the elements are not periodic. 'gravity' (m/s², positive) is the gravity of the water itself, acting along world -Z. It sets the
	/// water pressure and wave speeds; the gravity of each body does not change the water forces.
	/// </summary>
	public WaterConfiguration(double level, float density = 1000.0f, float linear_drag_time_constant = 5.0f, float angular_drag_time_constant = 0.75f, float quadratic_drag_coefficient = 1.05f, float tangential_drag_coefficient = 0.01f, float added_mass_coefficient = 0.5f, float radiation_damping = 1.0f, float wave_resistance = 1.0f, SurfaceSampling surface = default, float air_density = 1.2f, float breaking_ratio = DefaultBreakingRatio, float shore_sharpness = DefaultShoreSharpness, float repeat_period = 0.0f, float gravity = 9.81f)
	{
		m_level = level;
		m_density = density;
		m_gravity = gravity;
		m_linear_drag_time_constant = linear_drag_time_constant;
		m_angular_drag_time_constant = angular_drag_time_constant;
		m_quadratic_drag_coefficient = quadratic_drag_coefficient;
		m_tangential_drag_coefficient = tangential_drag_coefficient;
		m_added_mass_coefficient = added_mass_coefficient;
		m_radiation_damping = radiation_damping;
		m_wave_resistance = wave_resistance;
		m_surface = surface;
		m_air_density = air_density;
		m_breaking_ratio = breaking_ratio;
		m_shore_sharpness = shore_sharpness;
		m_repeat_period = repeat_period;
	}
}

/// <summary>
/// One water-surface element, with the native 64-byte layout shared by CPU sampling, GPU buoyancy, and renderers.
/// See pr/physics/terrain/water/water_field_types.hlsli for the meaning of each field for each element type.
/// </summary>
[StructLayout(LayoutKind.Sequential)]
public struct WaterFieldElement
{
	/// <summary>Stride of one element in bytes.</summary>
	public const int SizeInBytes = 64;

	/// <summary>Element types stored in 'm_info.x'.</summary>
	public const int TypeNone = 0;
	public const int TypeSineWave = 1;
	public const int TypeGerstnerWave = 2;
	public const int TypeRadialPacket = 3;

	public Vector4i m_info;
	public v4 m_position;
	public v4 m_wave;
	public v4 m_timing;
}

/// <summary>The fixed component layout of a <see cref="WaveSpectrum"/>; see WaveSpectrumDesc in physics-dll.h.</summary>
[StructLayout(LayoutKind.Sequential)]
public readonly struct WaveSpectrumLayout
{
	/// <summary>Gravity in m/s², positive. It sets each component's speed.</summary>
	public readonly float Gravity;

	/// <summary>Every component repeats exactly after this many seconds, positive.</summary>
	public readonly float RepeatPeriod;

	/// <summary>The shortest wavelength of the covered range, in metres (positive).</summary>
	public readonly float MinWavelength;

	/// <summary>The longest wavelength of the covered range, in metres (greater than <see cref="MinWavelength"/>).</summary>
	public readonly float MaxWavelength;

	/// <summary>The wavelength range is split into this many equal log-wavelength bands.</summary>
	public readonly int Bands;

	/// <summary>The number of components in each band, spread evenly around the full circle.</summary>
	public readonly int Directions;

	/// <summary>Describe a spectrum of 'bands' * 'directions' components (at most 96) between 'min_wavelength' and 'max_wavelength'.</summary>
	public WaveSpectrumLayout(float gravity, float repeat_period, float min_wavelength, float max_wavelength, int bands, int directions)
	{
		Gravity = gravity;
		RepeatPeriod = repeat_period;
		MinWavelength = min_wavelength;
		MaxWavelength = max_wavelength;
		Bands = bands;
		Directions = directions;
	}

	/// <summary>The number of components.</summary>
	public int ComponentCount
	{
		get
		{
			return Bands * Directions;
		}
	}
}

/// <summary>
/// The layout of a wind sea (see <see cref="WindSea"/> and pr/physics/terrain/water/wind_sea.hlsli). Node (i, j) is at
/// Origin + (i, j) * CellSize and node n = j * Width + i holds LevelCount downwind wind vectors (m/s) at winds[n * LevelCount + l].
/// The levels are spread evenly from the first band to the last, and each band uses the wind interpolated between its two nearest levels.
/// The table holds BandCount * SpeedCount rows from <see cref="WaveSpectrum.SeaTable"/>, where row r describes a wind of r * SpeedStep m/s.
/// Width, Height and SpeedCount are at least two, and LevelCount is in [1, BandCount].
/// </summary>
public readonly struct WindSeaGrid
{
	public readonly v2 Origin;
	public readonly float CellSize;
	public readonly float SpeedStep;
	public readonly int Width;
	public readonly int Height;
	public readonly int BandCount;
	public readonly int SpeedCount;
	public readonly int LevelCount;

	/// <summary>Describe a wind-sea grid.</summary>
	public WindSeaGrid(v2 origin, float cell_size, float speed_step, int width, int height, int band_count, int speed_count, int level_count)
	{
		Origin = origin;
		CellSize = cell_size;
		SpeedStep = speed_step;
		Width = width;
		Height = height;
		BandCount = band_count;
		SpeedCount = speed_count;
		LevelCount = level_count;
	}
}

/// <summary>
/// An immutable, validated wind sea that any number of engines can share (see <see cref="Engine.SetWaterWindSea"/>). Building one copies and
/// validates every wind, so it is costly for large grids; build it ahead of time, on any thread, and apply it while the engine is idle.
/// </summary>
public sealed unsafe class WindSea :IDisposable
{
	private readonly WindSeaHandle m_handle;

	/// <summary>Build a wind sea. See <see cref="WindSeaGrid"/> for the layout of 'table' and 'winds'; both are copied.</summary>
	public WindSea(in WindSeaGrid grid, ReadOnlySpan<v4> table, ReadOnlySpan<v2> winds)
	{
		// Check the array sizes here because the native call trusts them.
		if ((long)grid.BandCount * grid.SpeedCount != table.Length)
			throw new ArgumentException("Wind sea table must contain band_count * speed_count rows");
		if ((long)grid.Width * grid.Height * grid.LevelCount != winds.Length)
			throw new ArgumentException("Wind sea winds must contain width * height * level_count values");

		// Borrow the caller's arrays for the duration of the call.
		Native.EnsureLoaded();
		fixed (v4* table_ptr = table)
		fixed (v2* winds_ptr = winds)
		{
			var desc = new Native.WindSeaDesc
			{
				m_header = NativeHeader.Create<Native.WindSeaDesc>(),
				m_origin = grid.Origin,
				m_cell_size = grid.CellSize,
				m_speed_step = grid.SpeedStep,
				m_width = grid.Width,
				m_height = grid.Height,
				m_band_count = grid.BandCount,
				m_speed_count = grid.SpeedCount,
				m_level_count = grid.LevelCount,
				m_table = table_ptr,
				m_winds = winds_ptr,
			};
			Native.Check(Native.Physics_WindSeaCreate(&desc, out var handle));
			m_handle = new WindSeaHandle(handle);
		}
	}

	/// <summary>Release this reference to the native wind sea. Engines using it keep their own share.</summary>
	public void Dispose()
	{
		m_handle.Dispose();
	}

	/// <summary>The native handle, valid until disposal.</summary>
	internal IntPtr Handle
	{
		get
		{
			if (m_handle.IsClosed)
				throw new ObjectDisposedException(nameof(WindSea));

			return m_handle.DangerousGetHandle();
		}
	}

	/// <summary>Releases one native wind sea.</summary>
	private sealed class WindSeaHandle :SafeHandleZeroOrMinusOneIsInvalid
	{
		/// <summary>Adopt a successful Physics_WindSeaCreate handle.</summary>
		internal WindSeaHandle(IntPtr handle)
			: base(true)
		{
			SetHandle(handle);
		}

		/// <inheritdoc/>
		protected override bool ReleaseHandle()
		{
			// Destroying the handle only drops its share; engines keep the wind sea alive while they use it.
			Native.Physics_WindSeaDestroy(handle);
			return true;
		}
	}
}

/// <summary>
/// A fixed set of wind-driven wave components spread around the full circle, whose local amplitudes follow the local wind (see
/// <see cref="WindSeaGrid"/>). The components depend only on the layout, so changes in wind speed or direction only change amplitudes and the
/// surface never jumps. Every component repeats after the layout's repeat period.
/// </summary>
public static unsafe class WaveSpectrum
{
	/// <summary>
	/// Write the wind-sea table of 'layout' for a wind blowing over 'fetch' metres of open water. 'rows' holds Bands * speed_count rows, where
	/// row r of band b is at [b * speed_count + r] and describes a steady wind of r * 'speed_step' m/s. Each row is (amplitude of an element
	/// travelling downwind (m), alignment exponent, crest sharpness, sum of alignment weights).
	/// </summary>
	public static void SeaTable(in WaveSpectrumLayout layout, float fetch, float speed_step, Span<v4> rows)
	{
		Native.EnsureLoaded();
		fixed (WaveSpectrumLayout* desc = &layout)
		fixed (v4* out_rows = rows)
			Native.Check(Native.Physics_WaveSpectrumSeaTable(desc, fetch, speed_step, out_rows, rows.Length));
	}

	/// <summary>Move 'values' towards 'targets' over 'dt' seconds with an exponential time constant of 'time_constant' seconds.</summary>
	public static void Relax(Span<float> values, ReadOnlySpan<float> targets, float dt, float time_constant)
	{
		if (values.Length != targets.Length)
			throw new ArgumentException("Relax values and targets must have the same length");

		Native.EnsureLoaded();
		fixed (float* vals = values)
		fixed (float* tgts = targets)
			Native.Check(Native.Physics_WaveSpectrumRelax(vals, tgts, values.Length, dt, time_constant));
	}

	/// <summary>
	/// Write a wind-sea Gerstner element, in component order, for each component of 'layout' with a wavelength of at least 'min_wavelength'
	/// whose band can have waves in 'table' (from <see cref="SeaTable"/>). Each element holds its band's largest table amplitude and crest
	/// sharpness; a wind sea supplies the local values. Steepness is zero. Returns the number of elements written.
	/// </summary>
	public static int Elements(in WaveSpectrumLayout layout, ReadOnlySpan<v4> table, float min_wavelength, Span<WaterFieldElement> elements)
	{
		Native.EnsureLoaded();
		var count = 0;
		fixed (WaveSpectrumLayout* desc = &layout)
		fixed (v4* rows = table)
		fixed (WaterFieldElement* out_elements = elements)
			Native.Check(Native.Physics_WaveSpectrumElements(desc, rows, table.Length, min_wavelength, out_elements, elements.Length, &count));

		return count;
	}
}