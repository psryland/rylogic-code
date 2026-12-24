using System;
using System.Collections.Generic;
using System.Runtime.InteropServices;
using Rylogic.D3D12;
using Rylogic.Maths;

namespace Rylogic.Physics;

/// <summary>Owns one native rigid-body world, its D3D12 compute resources, shapes, and bodies.</summary>
public sealed class Engine :IDisposable
{
	private readonly Physics m_runtime;
	private readonly int m_owner_thread_id;
	private readonly HashSet<Shape> m_shapes;
	private readonly HashSet<RigidBody> m_bodies;
	private readonly HashSet<Articulation> m_articulations;
	private readonly HashSet<PersistentConstraint> m_constraints;
	internal readonly ExclusionVolumeInterop m_exclusions = new();
	private EngineSafeHandle? m_handle;

	/// <summary>Adopt a newly-created native engine.</summary>
	internal Engine(Physics runtime, ulong handle, int owner_thread_id)
	{
		m_runtime = runtime;
		m_owner_thread_id = owner_thread_id;
		m_shapes = new HashSet<Shape>();
		m_bodies = new HashSet<RigidBody>();
		m_articulations = new HashSet<Articulation>();
		m_constraints = new HashSet<PersistentConstraint>();
		m_handle = new EngineSafeHandle(handle, runtime);
	}

	/// <summary>True after this engine has released its native world.</summary>
	public bool IsDisposed
	{
		get
		{
			return m_handle == null || m_handle.IsInvalid || m_handle.IsClosed;
		}
	}

	/// <summary>Acquire an independent COM lease to the D3D12 device used by this engine.</summary>
	public DeviceLease AcquireDeviceLease()
	{
		Native.Check(Native.Physics_EngineDeviceLeaseAcquire(Handle, out var device));
		return new DeviceLease(device);
	}

	/// <summary>Read the active engine configuration.</summary>
	public unsafe EngineOptions GetOptions()
	{
		var config = new Native.EngineConfig
		{
			m_header = NativeHeader.Create<Native.EngineConfig>(),
		};
		Native.Check(Native.Physics_EngineConfigGet(Handle, &config));
		return config.ToPublic();
	}

	/// <summary>Replace the active engine configuration outside a pending step.</summary>
	public unsafe void SetOptions(EngineOptions options)
	{
		EnsureOwner();
		if (options == null)
			throw new ArgumentNullException(nameof(options));

		var config = Native.EngineConfig.From(options);
		Native.Check(Native.Physics_EngineConfigSet(Handle, &config));
	}

	/// <summary>Replace or disable terrain between completed frames. Persist its recipe and body states explicitly; native checkpoints reject terrain.</summary>
	public unsafe void SetTerrain(TerrainConfiguration? configuration)
	{
		EnsureOwner();
		var value = configuration.GetValueOrDefault();
		Native.Check(Native.Physics_EngineTerrainSet(Handle, configuration.HasValue ? &value : null));
	}

	/// <summary>Replace every decal on the engine's terrain between completed frames. Requires terrain; an empty span removes all decals and wakes bodies.</summary>
	public unsafe void SetTerrainDecals(ReadOnlySpan<TerrainDecal> decals)
	{
		// The native call copies the decals, so the pinned span need not outlive it.
		EnsureOwner();
		fixed (TerrainDecal* ptr = decals)
			Native.Check(Native.Physics_EngineTerrainDecalsSet(Handle, ptr, (uint)decals.Length));
	}

	/// <summary>
	/// Replace the exclusion volumes on the engine's terrain between completed frames, keeping its decals. Requires terrain. Every mask must be a non-zero
	/// combination of EExclusionMask bits, and only volumes with the Terrain bit are used; an empty list removes all exclusions. SetTerrain replaces the terrain without decals or exclusions.
	/// </summary>
	public void SetTerrainExclusions(IReadOnlyList<ExclusionVolume> volumes)
	{
		EnsureOwner();
		m_exclusions.WithNative(volumes, this, static (engine, ptr, count) => Native.Physics_EngineTerrainExclusionsSet(engine.Handle, ptr, count));
	}

	/// <summary>
	/// Replace the static water exclusion volumes between completed frames. Masks are as for SetTerrainExclusions, and only volumes with the Water bit are used. Water inside a volume
	/// is absent, so buoyancy treats those parts of a body as dry. The volumes persist across SetWater calls; an empty list removes them.
	/// </summary>
	public void SetWaterExclusions(IReadOnlyList<ExclusionVolume> volumes)
	{
		EnsureOwner();
		m_exclusions.WithNative(volumes, this, static (engine, ptr, count) => Native.Physics_EngineWaterExclusionsSet(engine.Handle, ptr, count));
	}

	/// <summary>Replace the dynamic water exclusion volumes, for volumes that move every frame such as boat hulls. Semantics are as for SetWaterExclusions.</summary>
	public void SetDynamicWaterExclusions(IReadOnlyList<ExclusionVolume> volumes)
	{
		EnsureOwner();
		m_exclusions.WithNative(volumes, this, static (engine, ptr, count) => Native.Physics_EngineDynamicWaterExclusionsSet(engine.Handle, ptr, count));
	}

	/// <summary>Write true to the same index of 'excluded' for each world-space point inside a world or body-local water exclusion. Does not need water.</summary>
	public unsafe void WaterExcluded(ReadOnlySpan<Vector3d> points, Span<bool> excluded)
	{
		EnsureOwner();
		if (excluded.Length != points.Length)
			throw new ArgumentException("One result is required for each point");

		// bool and byte share a one-byte layout, so the native flags are written straight into the caller's span.
		fixed (Vector3d* points_ptr = points)
		fixed (bool* excluded_ptr = excluded)
		{
			Native.Check(Native.Physics_EngineWaterExcluded(Handle, points_ptr, (byte*)excluded_ptr, points.Length));
		}
	}

	/// <summary>
	/// Write true to the same index of 'wet' for each world-space point below the water surface at simulation time 'time_s' and outside every
	/// water exclusion volume. The engine must have water.
	/// </summary>
	public unsafe void WaterWet(double time_s, ReadOnlySpan<Vector3d> points, Span<bool> wet)
	{
		EnsureOwner();
		if (wet.Length != points.Length)
			throw new ArgumentException("One result is required for each point");

		// bool and byte share a one-byte layout, so the native flags are written straight into the caller's span.
		fixed (Vector3d* points_ptr = points)
		fixed (bool* wet_ptr = wet)
		{
			Native.Check(Native.Physics_EngineWaterWet(Handle, time_s, points_ptr, (byte*)wet_ptr, points.Length));
		}
	}

	/// <summary>Replace or disable the cylindrical wall independently of terrain. Checkpoints reject configured world surfaces.</summary>
	public unsafe void SetCylindricalBoundary(CylindricalBoundaryConfiguration? configuration)
	{
		EnsureOwner();
		var value = configuration.GetValueOrDefault();
		Native.Check(Native.Physics_EngineCylindricalBoundarySet(Handle, configuration.HasValue ? &value : null));
	}

	/// <summary>
	/// Replace or disable the water environment between completed frames. The surface is the configured still-water level plus 'elements'
	/// (at most 64), which the engine copies. Replacing only the elements or the level does not wake resting bodies unless the moving surface
	/// can reach them, so callers may update waves and level every step. Water does not change checkpoint content.
	/// </summary>
	public unsafe void SetWater(WaterConfiguration? configuration, ReadOnlySpan<WaterFieldElement> elements = default)
	{
		EnsureOwner();
		if (!configuration.HasValue)
		{
			Native.Check(Native.Physics_EngineWaterSet(Handle, null));
			return;
		}

		// Borrow the caller's elements for the duration of the call.
		var c = configuration.Value;
		fixed (WaterFieldElement* element_ptr = elements)
		{
			var desc = new Native.WaterDesc
			{
				m_header = NativeHeader.Create<Native.WaterDesc>(),
				m_level = c.m_level,
				m_density = c.m_density,
				m_gravity = c.m_gravity,
				m_linear_drag_time_constant = c.m_linear_drag_time_constant,
				m_angular_drag_time_constant = c.m_angular_drag_time_constant,
				m_quadratic_drag_coefficient = c.m_quadratic_drag_coefficient,
				m_tangential_drag_coefficient = c.m_tangential_drag_coefficient,
				m_added_mass_coefficient = c.m_added_mass_coefficient,
				m_radiation_damping = c.m_radiation_damping,
				m_wave_resistance = c.m_wave_resistance,
				m_surface = c.m_surface,
				m_air_density = c.m_air_density,
				m_breaking_ratio = c.m_breaking_ratio,
				m_shore_sharpness = c.m_shore_sharpness,
				m_repeat_period = c.m_repeat_period,
				m_elements = element_ptr,
				m_element_count = elements.Length,
			};
			Native.Check(Native.Physics_EngineWaterSet(Handle, &desc));
		}
	}

	/// <summary>
	/// Supply terrain heights on a regular grid so waves are corrected for water depth: they grow in shallow water, are limited to the breaking
	/// height, and vanish over dry land. Node (i, j) is at origin + (i, j) * cell_size, with height heights[j * width + i].
	/// Positions outside the grid use the nearest edge height. The engine copies the heights and applies them to current and later water.
	/// </summary>
	public unsafe void SetWaterBathymetry(Vector2d origin, double cell_size, int width, int height, ReadOnlySpan<float> heights)
	{
		EnsureOwner();
		if ((long)width * height != heights.Length)
			throw new ArgumentException("Bathymetry heights must contain width * height values");

		// Borrow the caller's heights for the duration of the call.
		fixed (float* height_ptr = heights)
		{
			var desc = new Native.WaterBathymetryDesc
			{
				m_header = NativeHeader.Create<Native.WaterBathymetryDesc>(),
				m_origin = origin,
				m_cell_size = cell_size,
				m_width = width,
				m_height = height,
				m_heights = height_ptr,
			};
			Native.Check(Native.Physics_EngineWaterBathymetrySet(Handle, &desc));
		}
	}

	/// <summary>Remove the terrain heights so waves are treated as deep water everywhere.</summary>
	public unsafe void ClearWaterBathymetry()
	{
		EnsureOwner();
		Native.Check(Native.Physics_EngineWaterBathymetrySet(Handle, null));
	}

	/// <summary>
	/// Apply 'wind_sea' to set the local amplitude and crest sharpness of the wind-sea water elements (see <see cref="WaveSpectrum.Elements"/>).
	/// The engine shares the wind sea and applies it to current and later water, so the caller may dispose it afterwards.
	/// </summary>
	public void SetWaterWindSea(WindSea wind_sea)
	{
		EnsureOwner();
		Native.Check(Native.Physics_EngineWaterWindSeaSet(Handle, wind_sea.Handle));
		GC.KeepAlive(wind_sea);
	}

	/// <summary>Remove the wind sea so wind-sea elements keep their table-maximum amplitude everywhere.</summary>
	public void ClearWaterWindSea()
	{
		EnsureOwner();
		Native.Check(Native.Physics_EngineWaterWindSeaSet(Handle, IntPtr.Zero));
	}

	/// <summary>
	/// Between completed frames, bind a shader-readable ID3D12Resource* on this engine's device. The engine retains it until replacement, clearing
	/// with IntPtr.Zero, or engine destruction. The X-fastest nx*ny*nz float4 grid stores world velocity (m/s) in XYZ and cell centre height (m) in W.
	/// The origin is the first XY column centre and cell_size is horizontal spacing (m). Configured water applies air drag even to fully dry bodies;
	/// without configured water there is no air pass.
	/// </summary>
	public void SetWindField(IntPtr resource, int nx, int ny, int nz, float origin_x, float origin_y, float cell_size)
	{
		// The native engine checks the step state and resource before replacing its binding.
		EnsureOwner();
		Native.Check(Native.Physics_EngineWindFieldSet(Handle, resource, nx, ny, nz, origin_x, origin_y, cell_size));
		GC.KeepAlive(this);
	}

	/// <summary>
	/// Write the water-surface height at each world-space XY position in 'xy' to the same index of 'heights', at simulation time 'time_s'.
	/// This is the surface that moves bodies: the same elements, wind sea, and depth correction. The engine must have water.
	/// </summary>
	public unsafe void WaterHeights(double time_s, ReadOnlySpan<Vector2d> xy, Span<double> heights)
	{
		EnsureOwner();
		if (heights.Length != xy.Length)
			throw new ArgumentException("One height is required for each position");

		// Borrow the caller's arrays for the duration of the call.
		fixed (Vector2d* xy_ptr = xy)
		fixed (double* heights_ptr = heights)
		{
			Native.Check(Native.Physics_EngineWaterHeights(Handle, time_s, xy_ptr, heights_ptr, xy.Length));
		}
	}

	/// <summary>Create a sphere collision shape.</summary>
	public unsafe Shape CreateSphere(float radius, ShapeOptions? options = null)
	{
		EnsureOwner();
		var desc = new Native.SphereShape
		{
			m_common = Native.ShapeCommon.From<Native.SphereShape>(options),
			m_radius = radius,
		};
		Native.Check(Native.Physics_ShapeCreateSphere(Handle, &desc, out var handle));
		return AddShape(handle);
	}

	/// <summary>Create a box collision shape from full dimensions.</summary>
	public unsafe Shape CreateBox(v4 dimensions, ShapeOptions? options = null)
	{
		EnsureOwner();
		var desc = new Native.BoxShape
		{
			m_common = Native.ShapeCommon.From<Native.BoxShape>(options),
			m_dimensions = dimensions.w0,
		};
		Native.Check(Native.Physics_ShapeCreateBox(Handle, &desc, out var handle));
		return AddShape(handle);
	}

	/// <summary>Create a Z-aligned line-segment collision shape with optional radius.</summary>
	public unsafe Shape CreateLine(float length, float radius = 0.0f, ShapeOptions? options = null)
	{
		EnsureOwner();
		var desc = new Native.LineShape
		{
			m_common = Native.ShapeCommon.From<Native.LineShape>(options),
			m_length = length,
			m_radius = radius,
		};
		Native.Check(Native.Physics_ShapeCreateLine(Handle, &desc, out var handle));
		return AddShape(handle);
	}

	/// <summary>Create a triangle collision shape.</summary>
	public unsafe Shape CreateTriangle(v4 a, v4 b, v4 c, ShapeOptions? options = null)
	{
		EnsureOwner();
		var desc = new Native.TriangleShape
		{
			m_common = Native.ShapeCommon.From<Native.TriangleShape>(options),
			m_a = a.w1,
			m_b = b.w1,
			m_c = c.w1,
		};
		Native.Check(Native.Physics_ShapeCreateTriangle(Handle, &desc, out var handle));
		return AddShape(handle);
	}

	/// <summary>Create a Z-aligned solid cylinder with flat end caps. 'length' is the full distance between the caps.</summary>
	public unsafe Shape CreateCylinder(float length, float radius, ShapeOptions? options = null)
	{
		EnsureOwner();
		var desc = new Native.CylinderShape
		{
			m_common = Native.ShapeCommon.From<Native.CylinderShape>(options),
			m_length = length,
			m_radius = radius,
		};
		Native.Check(Native.Physics_ShapeCreateCylinder(Handle, &desc, out var handle));
		return AddShape(handle);
	}

	/// <summary>Create a convex polytope from a caller-owned point span.</summary>
	public unsafe Shape CreatePolytope(ReadOnlySpan<v4> points, ShapeOptions? options = null)
	{
		EnsureOwner();
		var common = Native.ShapeCommon.From<Native.ShapeCommon>(options);
		fixed (v4* point_ptr = points)
		{
			Native.Check(Native.Physics_ShapeCreatePolytope(Handle, &common, point_ptr, (uint)points.Length, out var handle));
			return AddShape(handle);
		}
	}

	/// <summary>Create a compound collision shape from engine-owned child shapes.</summary>
	public unsafe Shape CreateCompound(ReadOnlySpan<Shape> children, ShapeOptions? options = null)
	{
		EnsureOwner();
		var handles = new ShapeHandle[children.Length];
		for (var i = 0; i != children.Length; ++i)
		{
			if (!ReferenceEquals(children[i].Engine, this))
				throw new ArgumentException("All compound children must belong to this engine.", nameof(children));

			handles[i] = children[i].Handle;
		}

		var common = Native.ShapeCommon.From<Native.ShapeCommon>(options);
		fixed (ShapeHandle* child_ptr = handles)
		{
			Native.Check(Native.Physics_ShapeCreateCompound(Handle, &common, child_ptr, (uint)handles.Length, out var handle));
			return AddShape(handle);
		}
	}

	/// <summary>Create a rigid body from an engine-owned shape and initial state.</summary>
	public unsafe RigidBody CreateBody(Shape shape, BodyOptions? options = null)
	{
		EnsureOwner();
		if (!ReferenceEquals(shape.Engine, this))
			throw new ArgumentException("The body shape must belong to this engine.", nameof(shape));

		options ??= new BodyOptions();
		var desc = new Native.BodyDesc
		{
			m_header = NativeHeader.Create<Native.BodyDesc>(),
			m_shape = shape.Handle,
			m_object_to_world = options.ObjectToWorld,
			m_inertia = options.Inertia,
			m_momentum = options.Momentum,
			m_gravity = options.Gravity,
			m_user_tag = options.UserTag,
			m_motion_type = options.MotionType,
			m_mass_mode = options.MassMode,
			m_mass_distribution = options.MassDistribution,
			m_mass_or_density = options.MassOrDensity,
			m_flags = options.Flags,
			m_collision_layer = options.CollisionLayer,
			m_collision_mask = options.CollisionMask,
			m_shape_scale = options.ShapeScale,
		};
		Native.Check(Native.Physics_BodyCreate(Handle, &desc, out var handle));
		var body = new RigidBody(this, shape, new BodyHandle(handle));
		m_bodies.Add(body);
		return body;
	}

	/// <summary>Create a reduced-coordinate articulation from topologically ordered links and one joint per non-root link.</summary>
	public unsafe Articulation CreateArticulation(ArticulationOptions options, IReadOnlyList<ArticulationLinkOptions> links, IReadOnlyList<ArticulationJointOptions> joints)
	{
		EnsureOwner();
		if (options == null)
			throw new ArgumentNullException(nameof(options));
		if (links == null)
			throw new ArgumentNullException(nameof(links));
		if (joints == null)
			throw new ArgumentNullException(nameof(joints));
		if (links.Count == 0)
			throw new ArgumentException("An articulation requires at least one root link.", nameof(links));
		if (joints.Count != links.Count - 1)
			throw new ArgumentException("An articulation requires exactly one joint for each non-root link.", nameof(joints));

		var native_links = new Native.ArticulationLink[links.Count];
		var native_joints = new Native.ArticulationJoint[joints.Count];
		var shapes = new Shape[links.Count];

		// Reject malformed topology and cross-engine shapes before native storage acquires any references.
		for (var i = 0; i != links.Count; ++i)
		{
			var link = links[i] ?? throw new ArgumentException("Articulation link declarations cannot contain null entries.", nameof(links));
			if (!ReferenceEquals(link.Shape.Engine, this))
				throw new ArgumentException("Every articulation link shape must belong to this engine.", nameof(links));
			if (i == 0 && link.ParentIndex != -1)
				throw new ArgumentException("The first articulation link must be the root and have parent index -1.", nameof(links));
			if (i != 0 && (link.ParentIndex < 0 || link.ParentIndex >= i))
				throw new ArgumentException("Every non-root articulation link must reference an earlier parent link.", nameof(links));

			shapes[i] = link.Shape;
			native_links[i] = Native.ArticulationLink.From(link);
		}
		for (var i = 0; i != joints.Count; ++i)
			native_joints[i] = Native.ArticulationJoint.From(joints[i] ?? throw new ArgumentException("Articulation joint declarations cannot contain null entries.", nameof(joints)));

		var desc = Native.ArticulationDesc.From(options, links.Count);
		fixed (Native.ArticulationLink* link_ptr = native_links)
		fixed (Native.ArticulationJoint* joint_ptr = native_joints)
		{
			Native.Check(Native.Physics_ArticulationCreate(Handle, &desc, link_ptr, joint_ptr, out var handle));
			var articulation = new Articulation(this, new ArticulationHandle(handle), shapes);
			m_articulations.Add(articulation);
			return articulation;
		}
	}

	/// <summary>Create an engine-owned persistent D6 constraint between validated world, body, or articulation-link endpoints.</summary>
	public unsafe PersistentConstraint CreateConstraint(D6ConstraintOptions options)
	{
		EnsureOwner();
		if (options == null)
			throw new ArgumentNullException(nameof(options));

		ValidateConstraintEndpoints(options);
		var desc = Native.D6Constraint.From(options);
		Native.Check(Native.Physics_ConstraintCreateD6(Handle, &desc, out var handle));
		var constraint = new PersistentConstraint(this, new PersistentConstraintHandle(handle));
		m_constraints.Add(constraint);
		return constraint;
	}

	/// <summary>
	/// Apply every update in 'batch' with one native call, then clear the batch. All entries are checked before any constraint changes,
	/// so a failure changes nothing. The batch is cleared whether or not the update succeeds.
	/// </summary>
	public void UpdateConstraints(ConstraintUpdateBatch batch)
	{
		// Only the owner thread may change persistent constraints
		EnsureOwner();
		if (batch == null)
			throw new ArgumentNullException(nameof(batch));
		if (!ReferenceEquals(batch.Engine, this))
			throw new ArgumentException("The batch belongs to a different engine.", nameof(batch));

		// Clear even on failure so the caller's next fill starts empty
		try
		{
			batch.Apply();
		}
		finally
		{
			batch.Clear();
		}
	}

	/// <summary>Open an object wrapper for a body identity recovered from a checkpoint snapshot.</summary>
	public unsafe RigidBody OpenBody(BodyHandle handle)
	{
		EnsureOwner();
		foreach (var existing in m_bodies)
		{
			if (existing.Handle == handle)
				return existing;
		}

		var state = new Native.BodyState
		{
			m_header = NativeHeader.Create<Native.BodyState>(),
		};
		Native.Check(Native.Physics_BodyStateGet(Handle, handle.Value, &state));

		Shape? shape = null;
		foreach (var existing in m_shapes)
		{
			if (existing.Handle != state.m_shape)
				continue;

			shape = existing;
			break;
		}
		shape ??= AddShape(state.m_shape.Value);

		var body = new RigidBody(this, shape, handle);
		m_bodies.Add(body);
		return body;
	}

	/// <summary>
	/// Stop ('ignore' true) or resume contacts between two different bodies of this engine. The pair is unordered, and ignoring an ignored pair
	/// does nothing. Destroying either body removes the pair. Ignore pairs are saved in checkpoints.
	/// </summary>
	public void SetCollisionIgnored(RigidBody a, RigidBody b, bool ignore)
	{
		// Native validation owns the handle checks; only cross-engine wrappers are rejected here.
		EnsureOwner();
		if (!ReferenceEquals(a.Engine, this) || !ReferenceEquals(b.Engine, this))
			throw new ArgumentException("Both bodies must belong to this engine.");

		Native.Check(Native.Physics_BodyCollisionIgnoreSet(Handle, a.Handle.Value, b.Handle.Value, ignore ? 1 : 0));
	}

	/// <summary>Read all ignore pairs. Each pair is ordered so that 'A' has the smaller handle value, and the list is sorted.</summary>
	public unsafe (BodyHandle A, BodyHandle B)[] GetCollisionIgnoredPairs()
	{
		// Size the buffer first; an empty buffer reports BufferTooSmall when pairs exist.
		var status = Native.Physics_BodyCollisionIgnoreCopy(Handle, null, 0, out var required);
		if (status != EStatus.Success && status != EStatus.BufferTooSmall)
			Native.Check(status);

		// Copy and convert to the public tuple form.
		var pairs = new Native.BodyPair[required];
		fixed (Native.BodyPair* pair_ptr = pairs)
			Native.Check(Native.Physics_BodyCollisionIgnoreCopy(Handle, pair_ptr, (uint)pairs.Length, out required));

		return Array.ConvertAll(pairs, p => (p.m_body_a, p.m_body_b));
	}

	/// <summary>Get one material from the native material table.</summary>
	public unsafe Material GetMaterial(int material_id)
	{
		var material = new Native.MaterialValue();
		Native.Check(Native.Physics_MaterialGet(Handle, material_id, &material));
		return material.ToPublic();
	}

	/// <summary>Set one material on the owner thread.</summary>
	public unsafe void SetMaterial(Material material)
	{
		EnsureOwner();
		var value = Native.MaterialValue.From(material);
		Native.Check(Native.Physics_MaterialSet(Handle, &value));
	}

	/// <summary>Apply a validated command span without stepping.</summary>
	public unsafe void ApplyCommands(ReadOnlySpan<BodyCommand> commands)
	{
		EnsureOwner();
		fixed (BodyCommand* command_ptr = commands)
			Native.Check(Native.Physics_CommandsApply(Handle, command_ptr, (uint)commands.Length));
	}

	/// <summary>Submit one internally-substepped simulation interval with explicit timing and commands.</summary>
	public unsafe void BeginStep(float elapsed_seconds, double absolute_time_seconds = 0.0, ReadOnlySpan<BodyCommand> commands = default, int substep_count = 1)
	{
		EnsureOwner();
		if (substep_count <= 0)
			throw new ArgumentOutOfRangeException(nameof(substep_count));

		fixed (BodyCommand* command_ptr = commands)
			Native.Check(Native.Physics_BeginStepEx(Handle, elapsed_seconds, absolute_time_seconds, checked((uint)substep_count), command_ptr, (uint)commands.Length));
	}

	/// <summary>Wait for and unpack the pending simulation step.</summary>
	public void CompleteStep()
	{
		EnsureOwner();
		Native.Check(Native.Physics_CompleteStep(Handle));
	}

	/// <summary>Submit and complete one internally-substepped simulation interval with explicit timing and commands.</summary>
	public unsafe void Step(float elapsed_seconds, double absolute_time_seconds = 0.0, ReadOnlySpan<BodyCommand> commands = default, int substep_count = 1)
	{
		EnsureOwner();
		if (substep_count <= 0)
			throw new ArgumentOutOfRangeException(nameof(substep_count));

		fixed (BodyCommand* command_ptr = commands)
			Native.Check(Native.Physics_StepEx(Handle, elapsed_seconds, absolute_time_seconds, checked((uint)substep_count), command_ptr, (uint)commands.Length));
	}

	/// <summary>Return the number of body snapshots required for a complete copy.</summary>
	public unsafe int SnapshotCount()
	{
		var status = Native.Physics_SnapshotCopy(Handle, null, 0, out var required);
		if (status != EStatus.Success && status != EStatus.BufferTooSmall)
			Native.Check(status);

		return checked((int)required);
	}

	/// <summary>Copy all completed body snapshots without partial writes.</summary>
	public unsafe int CopySnapshots(Span<BodySnapshot> snapshots)
	{
		fixed (BodySnapshot* snapshot_ptr = snapshots)
		{
			Native.Check(Native.Physics_SnapshotCopy(Handle, snapshot_ptr, (uint)snapshots.Length, out var required));
			return checked((int)required);
		}
	}

	/// <summary>Copy selected enabled bodies in snapshot order and report the total enabled count. On BufferTooSmall the destination is unspecified.</summary>
	public unsafe int CopySnapshots(EMotionMask motion_mask, Span<BodySnapshot> snapshots, out int enabled_count)
	{
		// Pin only for the synchronous copy of the completed state.
		fixed (BodySnapshot* snapshot_ptr = snapshots)
		{
			// Both counts describe the same idle engine state.
			Native.Check(Native.Physics_SnapshotCopyFiltered(Handle, motion_mask, snapshot_ptr, (uint)snapshots.Length, out var required, out var enabled));
			enabled_count = checked((int)enabled);
			return checked((int)required);
		}
	}

	/// <summary>
	/// Outline the collision shapes of the enabled bodies whose motion type is in 'motion_mask' as world-space segments, for debug views only.
	/// Terrain and articulations are not included. Returns the full segment count. When it is larger than 'lines', the contents of 'lines' are
	/// unspecified; grow the buffer to at least the returned count and call again.
	/// </summary>
	public unsafe int CopyDebugLines(EMotionMask motion_mask, Span<DebugLine> lines)
	{
		fixed (DebugLine* line_ptr = lines)
		{
			var status = Native.Physics_DebugLinesCopy(Handle, motion_mask, line_ptr, (uint)lines.Length, out var required);
			if (status != EStatus.Success && status != EStatus.BufferTooSmall)
				Native.Check(status);

			return checked((int)required);
		}
	}

	/// <summary>Return the number of events buffered by the most recently completed step.</summary>
	public unsafe int EventCount()
	{
		var status = Native.Physics_EventsCopy(Handle, null, 0, out var required);
		if (status != EStatus.Success && status != EStatus.BufferTooSmall)
			Native.Check(status);

		return checked((int)required);
	}

	/// <summary>Copy all buffered events without partial writes.</summary>
	public unsafe int CopyEvents(Span<PhysicsEvent> events)
	{
		fixed (PhysicsEvent* event_ptr = events)
		{
			Native.Check(Native.Physics_EventsCopy(Handle, event_ptr, (uint)events.Length, out var required));
			return checked((int)required);
		}
	}

	/// <summary>Read generic completion, capacity, timing, and device diagnostics.</summary>
	public unsafe Diagnostics GetDiagnostics()
	{
		var diagnostics = new Diagnostics();
		Native.Check(Native.Physics_DiagnosticsGet(Handle, &diagnostics));
		return diagnostics;
	}

	/// <summary>Hash the completed body and articulation state, for checking deterministic replay. The cost grows with the number of bodies.</summary>
	public ulong StateChecksum()
	{
		Native.Check(Native.Physics_StateChecksumGet(Handle, out var checksum));
		return checksum;
	}

	/// <summary>Return the exact byte count required for an opaque restart checkpoint.</summary>
	public int CheckpointSize()
	{
		Native.Check(Native.Physics_CheckpointSize(Handle, out var required));
		return checked((int)required);
	}

	/// <summary>Write a versioned checkpoint into a caller-owned buffer.</summary>
	public unsafe int WriteCheckpoint(Span<byte> destination)
	{
		EnsureOwner();
		fixed (byte* destination_ptr = destination)
		{
			Native.Check(Native.Physics_CheckpointWrite(Handle, destination_ptr, (ulong)destination.Length, out var written));
			return checked((int)written);
		}
	}

	/// <summary>Restore a checkpoint into an empty engine while preserving checkpoint object identities.</summary>
	public unsafe void ReadCheckpoint(ReadOnlySpan<byte> checkpoint)
	{
		EnsureOwner();
		if (m_shapes.Count != 0 || m_bodies.Count != 0 || m_articulations.Count != 0 || m_constraints.Count != 0)
			throw new InvalidOperationException("Checkpoint restore requires an engine with no managed object wrappers.");

		fixed (byte* checkpoint_ptr = checkpoint)
			Native.Check(Native.Physics_CheckpointRead(Handle, checkpoint_ptr, (ulong)checkpoint.Length));
	}

	/// <summary>Close with an infinite GPU wait. A failure retains this engine for a subsequent TryDispose or Dispose call.</summary>
	public void Dispose()
	{
		// IDisposable opts into blocking; callers needing a bounded wait use TryDispose.
		if (!TryDispose(-1))
			throw new TimeoutException("An infinite physics-engine close unexpectedly timed out.");
	}

	/// <summary>
	/// Permanently stop this engine and dispose within timeout_ms milliseconds (-1 means infinite).
	/// Returns false on timeout. A timeout or exception retains all wrappers and native ownership for retry; normal engine operations are then unavailable.
	/// </summary>
	public bool TryDispose(int timeout_ms)
	{
		// Prepare all fallible managed bookkeeping before native destruction can succeed.
		var native_timeout = Native.WaitTimeout(timeout_ms);
		if (m_handle == null)
			return true;

		EnsureOwner();
		var bodies = new RigidBody[m_bodies.Count];
		m_bodies.CopyTo(bodies);
		var articulations = new Articulation[m_articulations.Count];
		m_articulations.CopyTo(articulations);
		var constraints = new PersistentConstraint[m_constraints.Count];
		m_constraints.CopyTo(constraints);
		var shapes = new Shape[m_shapes.Count];
		m_shapes.CopyTo(shapes);

		// Native failure leaves every identity valid for another close attempt.
		if (!Native.CloseCompleted(Native.Physics_EngineDestroy(Handle, native_timeout)))
			return false;

		// Native destruction owns dependency ordering, including checkpoint-only objects.
		foreach (var constraint in constraints)
			constraint.ReleaseFromEngine();
		foreach (var articulation in articulations)
			articulation.ReleaseFromEngine();
		foreach (var body in bodies)
			body.ReleaseFromEngine();
		foreach (var shape in shapes)
			shape.ReleaseFromEngine();

		m_handle.MarkDestroyed();
		m_handle.Dispose();
		m_handle = null;
		m_runtime.Remove(this);
		GC.SuppressFinalize(this);
		return true;
	}

	/// <summary>The current stable native engine identity.</summary>
	internal ulong Handle
	{
		get
		{
			var handle = m_handle ?? throw new ObjectDisposedException(nameof(Engine));
			return handle.Value;
		}
	}

	/// <summary>Throw if a mutable or lifetime operation runs on a non-owner OS thread.</summary>
	internal void EnsureOwner()
	{
		if (Environment.CurrentManagedThreadId != m_owner_thread_id)
			throw new InvalidOperationException("Physics mutations and lifetime operations must run on the engine's creating OS thread.");
		if (IsDisposed)
			throw new ObjectDisposedException(nameof(Engine));
	}

	/// <summary>Remove a disposed shape from managed ownership tracking.</summary>
	internal void Remove(Shape shape)
	{
		m_shapes.Remove(shape);
	}

	/// <summary>Remove a disposed body from managed ownership tracking.</summary>
	internal void Remove(RigidBody body)
	{
		m_bodies.Remove(body);
	}

	/// <summary>Remove a disposed articulation from managed ownership tracking.</summary>
	internal void Remove(Articulation articulation)
	{
		m_articulations.Remove(articulation);
	}

	/// <summary>Remove a disposed persistent constraint from managed ownership tracking.</summary>
	internal void Remove(PersistentConstraint constraint)
	{
		m_constraints.Remove(constraint);
	}

	/// <summary>Resolve a stable body identity returned by native constraint state.</summary>
	internal RigidBody ResolveBody(BodyHandle handle)
	{
		foreach (var body in m_bodies)
		{
			if (body.Handle == handle)
				return body;
		}
		throw new InvalidOperationException("Native constraint state references a body without a managed owner.");
	}

	/// <summary>Resolve a stable articulation identity returned by native constraint state.</summary>
	internal Articulation ResolveArticulation(ArticulationHandle handle)
	{
		foreach (var articulation in m_articulations)
		{
			if (articulation.Handle == handle)
				return articulation;
		}
		throw new InvalidOperationException("Native constraint state references an articulation without a managed owner.");
	}

	/// <summary>Reject cross-engine constraint endpoints before native persistent storage changes.</summary>
	internal void ValidateConstraintEndpoints(D6ConstraintOptions options)
	{
		if (options.FrameA.OwnerEngine != null && !ReferenceEquals(options.FrameA.OwnerEngine, this))
			throw new ArgumentException("The first constraint endpoint belongs to a different engine.", nameof(options));
		if (options.FrameB.OwnerEngine != null && !ReferenceEquals(options.FrameB.OwnerEngine, this))
			throw new ArgumentException("The second constraint endpoint belongs to a different engine.", nameof(options));
	}

	/// <summary>Register a native shape handle as an owned object wrapper.</summary>
	private Shape AddShape(ulong handle)
	{
		var shape = new Shape(this, new ShapeHandle(handle));
		m_shapes.Add(shape);
		return shape;
	}

	/// <summary>Provides finalizer-safe cleanup without weakening public owner-thread disposal.</summary>
	private sealed class EngineSafeHandle :SafeHandle
	{
		private readonly Physics m_runtime;

		/// <summary>Adopt a native generation-aware engine handle.</summary>
		internal EngineSafeHandle(ulong handle, Physics runtime)
			: base(IntPtr.Zero, true)
		{
			if (IntPtr.Size != sizeof(ulong))
				throw new PlatformNotSupportedException("Rylogic.Physics requires a 64-bit process.");

			m_runtime = runtime;
			SetHandle(unchecked((IntPtr)(long)handle));
		}

		/// <inheritdoc/>
		public override bool IsInvalid
		{
			get
			{
				return handle == IntPtr.Zero;
			}
		}

		/// <summary>The typed unsigned engine identity.</summary>
		internal ulong Value
		{
			get
			{
				return unchecked((ulong)handle.ToInt64());
			}
		}

		/// <summary>Prevent finalizer cleanup after explicit owner-thread destruction succeeds.</summary>
		internal void MarkDestroyed()
		{
			SetHandleAsInvalid();
		}

		/// <inheritdoc/>
		protected override bool ReleaseHandle()
		{
			// A nonblocking finalizer transfers unfinished ownership to the native context rather than freeing unsafe resources.
			Native.Physics_EngineAbandon(Value);
			GC.KeepAlive(m_runtime);
			return true;
		}
	}
}
