using System;
using System.Runtime.InteropServices;
using Rylogic.Maths;

namespace Rylogic.Physics;

/// <summary>Identifies the lifetime and integration behaviour of a rigid body.</summary>
public enum EMotionType
{
	Static = 0,
	Dynamic = 1,
	Kinematic = 2,
}

/// <summary>A set of motion types, for selecting bodies by how they move. The bit for each motion type is '1 &lt;&lt; EMotionType'.</summary>
[Flags]
public enum EMotionMask :uint
{
	None = 0,
	Static = 1U << 0,
	Dynamic = 1U << 1,
	Kinematic = 1U << 2,
	All = Static | Dynamic | Kinematic,
}

/// <summary>Selects how a dynamic body's mass properties are established. Mass scales the shape's uniform-density mass properties to
/// BodyOptions.MassOrDensity. Density uses MassOrDensity as the density of every leaf shape. MaterialDensity uses the density of each leaf
/// shape's material, so the leaves of a compound can have different densities, and ignores MassOrDensity.</summary>
public enum EMassMode
{
	ExplicitInertia = 0,
	Mass = 1,
	Density = 2,
	MaterialDensity = 3,
}

/// <summary>Selects how mass derived from a body's shape is spread. Shell places the mass in a thin surface skin, so a density, including a
/// MaterialDensity material density, is in kg/m². Shell requires shapes that enclose a volume (sphere, box, capsule, polytope, or compounds of them).</summary>
public enum EMassDistribution
{
	Solid = 0,
	Shell = 1,
}

/// <summary>Identifies a bulk body mutation applied on the engine owner thread.</summary>
public enum EBodyCommand
{
	SetTransform = 0,
	SetVelocity = 1,
	SetMomentum = 2,
	SetForce = 3,
	ApplyForce = 4,
	ApplyImpulse = 5,
	SetGravity = 6,
	SetKinematicTarget = 7,
	SetEnabled = 8,
	Wake = 9,
	Sleep = 10,
	SetMotionType = 11,
}

/// <summary>Identifies a buffered event produced by a completed step.</summary>
public enum EPhysicsEvent
{
	Contact = 0,
	Wake = 1,
	Sleep = 2,
	ConstraintBreak = 3,
	CoupledConstraintFailure = 4,
	WorldContact = 5,
}

/// <summary>Identifies the first bounded numerical or capacity failure retained for a completed frame.</summary>
public enum EStepFailure
{
	None = 0,
	CollisionPairCapacity = 1,
	CollisionContactCapacity = 2,
	ArticulationIntegration = 3,
	CoupledConstraintNonConvergence = 4,
	ConstraintNumerics = 5,
}

/// <summary>Identifies the coupled transaction phase that exhausted its bounded recovery attempts.</summary>
public enum ECoupledConstraintFailurePhase
{
	Unknown = -1,
	Velocity = 0,
	Position = 1,
}

/// <summary>Classifies independent reasons why a coupled island transaction could not be committed.</summary>
[Flags]
public enum ECoupledConstraintFailure :uint
{
	None = 0,
	Preconditioner = 1U << 0,
	NonFinite = 1U << 1,
	Topology = 1U << 2,
	Articulation = 1U << 3,
	Merit = 1U << 4,
	Projection = 1U << 5,
}

/// <summary>Flags represented in body state, commands, and snapshots.</summary>
[Flags]
public enum EBodyFlags :uint
{
	None = 0,
	Enabled = 1U << 0,
	Sleeping = 1U << 1,
	NeverSleep = 1U << 2,

	/// <summary>The body takes no buoyancy or drag from the water, and the water never wakes it.</summary>
	IgnoreWater = 1U << 3,
}

/// <summary>An immutable generation-aware shape identity with no native pointer semantics.</summary>
[StructLayout(LayoutKind.Sequential)]
public readonly struct ShapeHandle :IEquatable<ShapeHandle>
{
	private readonly ulong m_value;

	/// <summary>Initialise a typed handle from its stable binary identity.</summary>
	internal ShapeHandle(ulong value)
	{
		m_value = value;
	}

	/// <summary>True when this handle identifies no shape.</summary>
	public bool IsNull
	{
		get
		{
			return m_value == 0;
		}
	}

	/// <summary>The fixed-width value passed to the native ABI.</summary>
	internal ulong Value
	{
		get
		{
			return m_value;
		}
	}

	/// <inheritdoc/>
	public bool Equals(ShapeHandle other)
	{
		return m_value == other.m_value;
	}

	/// <inheritdoc/>
	public override bool Equals(object? obj)
	{
		return obj is ShapeHandle other && Equals(other);
	}

	/// <inheritdoc/>
	public override int GetHashCode()
	{
		return m_value.GetHashCode();
	}

	/// <summary>Compare two typed identities.</summary>
	public static bool operator ==(ShapeHandle lhs, ShapeHandle rhs)
	{
		return lhs.Equals(rhs);
	}

	/// <summary>Compare two typed identities.</summary>
	public static bool operator !=(ShapeHandle lhs, ShapeHandle rhs)
	{
		return !lhs.Equals(rhs);
	}
}

/// <summary>An immutable generation-aware body identity with no native pointer semantics.</summary>
[StructLayout(LayoutKind.Sequential)]
public readonly struct BodyHandle :IEquatable<BodyHandle>
{
	private readonly ulong m_value;

	/// <summary>Initialise a typed handle from its stable binary identity.</summary>
	internal BodyHandle(ulong value)
	{
		m_value = value;
	}

	/// <summary>True when this handle identifies no body.</summary>
	public bool IsNull
	{
		get
		{
			return m_value == 0;
		}
	}

	/// <summary>The fixed-width value passed to the native ABI.</summary>
	internal ulong Value
	{
		get
		{
			return m_value;
		}
	}

	/// <inheritdoc/>
	public bool Equals(BodyHandle other)
	{
		return m_value == other.m_value;
	}

	/// <inheritdoc/>
	public override bool Equals(object? obj)
	{
		return obj is BodyHandle other && Equals(other);
	}

	/// <inheritdoc/>
	public override int GetHashCode()
	{
		return m_value.GetHashCode();
	}

	/// <summary>Compare two typed identities.</summary>
	public static bool operator ==(BodyHandle lhs, BodyHandle rhs)
	{
		return lhs.Equals(rhs);
	}

	/// <summary>Compare two typed identities.</summary>
	public static bool operator !=(BodyHandle lhs, BodyHandle rhs)
	{
		return !lhs.Equals(rhs);
	}
}

/// <summary>An angular and linear spatial vector represented in one coordinate frame.</summary>
[StructLayout(LayoutKind.Sequential)]
public readonly struct SpatialVector
{
	public readonly v4 m_angular;
	public readonly v4 m_linear;

	/// <summary>Create a spatial vector from angular and linear components.</summary>
	public SpatialVector(v4 angular, v4 linear)
	{
		m_angular = angular;
		m_linear = linear;
	}

	/// <summary>The zero spatial vector.</summary>
	public static SpatialVector Zero
	{
		get
		{
			return new SpatialVector(v4.Zero, v4.Zero);
		}
	}
}

/// <summary>Compact rigid-body inertia expressed at a centre of mass.</summary>
[StructLayout(LayoutKind.Sequential)]
public readonly struct BodyInertia
{
	public readonly v4 m_diagonal;
	public readonly v4 m_products;
	public readonly v4 m_centre_of_mass_and_mass;

	/// <summary>Create explicit unit-inertia terms, centre of mass, and mass.</summary>
	public BodyInertia(v4 diagonal, v4 products, v4 centre_of_mass, float mass)
	{
		m_diagonal = diagonal;
		m_products = products;
		m_centre_of_mass_and_mass = new v4(centre_of_mass.xyz, mass);
	}
}

/// <summary>Common transform, material, and collision flags for a shape.</summary>
public sealed class ShapeOptions
{
	/// <summary>Transform from this shape directly to the model root.</summary>
	public m4x4 ShapeToRoot { get; set; } = m4x4.Identity;

	/// <summary>Stable native material identifier.</summary>
	public int MaterialId { get; set; }

	/// <summary>Native collision flags reserved for engine-defined shape behaviour.</summary>
	public uint Flags { get; set; }
}

/// <summary>Configuration used when creating or updating an engine.</summary>
public sealed class EngineOptions
{
	public int MaxCollisionPairs { get; set; } = 65536;
	public bool SleepingEnabled { get; set; } = true;

	/// <summary>Sleep speed limit (m/s) for the centre of mass, and for points on the bounding box when only rotation is considered.</summary>
	public float SleepVelocityThresholdLinear { get; set; } = 0.25f;

	/// <summary>Angular speed (rad/s) below which rotation never keeps a body awake. Faster rotation still allows sleep if no bounding box point moves faster than 'SleepVelocityThresholdLinear'.</summary>
	public float SleepVelocityThresholdAngular { get; set; } = 1.50f;
	public float SleepDelaySeconds { get; set; } = 1.0f;
	public int SolverIterations { get; set; } = 8;
	public int PushOutIterations { get; set; } = 4;
	public float BroadphaseAabbMargin { get; set; } = 0.0001f;
	public float ContactSortPropagationScale { get; set; } = 1e-3f;
	public int ContactSortShockIterations { get; set; } = 4;
	public float ContactSortShockAlignment { get; set; } = 1e-5f;
	public float ContactSortShockMinStrength { get; set; } = 1e-5f;
	public float ContactSortShockDecay { get; set; } = 0.98f;
	public float PenetrationSlop { get; set; } = 0.005f;
	public float VelocityBaumgarte { get; set; } = 0.0f;
	public float PositionSlop { get; set; } = 0.005f;
	public float PositionBaumgarte { get; set; } = 0.2f;
	public float ContactSlopScale { get; set; } = 0.01f;
	public float SupportContactSlopScale { get; set; } = 0.005f;
	public float WarmStartScale { get; set; } = 0.90f;
	public float DeepPenetrationThreshold { get; set; } = 0.3f;
	public float DeepPenetrationRange { get; set; } = 0.4f;
	public float DeepPenetrationBaumgarteMin { get; set; } = 0.2f;
	public float DeepPenetrationBaumgarteMax { get; set; } = 0.8f;
	public int SelectiveRefreshPasses { get; set; } = 1;
	public int SelectiveRefreshMaxPairs { get; set; } = 512;
	public int SelectiveRefreshBodyLimit { get; set; } = 256;
	public int SelectiveRefreshContactLimit { get; set; } = 512;
	public int SelectiveRefreshSolverIterations { get; set; } = 12;
	public int SelectiveRefreshPositionIterations { get; set; } = 1;
	public float SelectiveRefreshBiasScale { get; set; } = 1.0f;
	public float SelectiveRefreshRestitutionScale { get; set; }
	public int SelectiveRefreshAdaptiveBodyLimit { get; set; } = 256;
	public int SelectiveRefreshAdaptiveSolverIterations { get; set; } = 48;
	public bool SelectiveRefreshSupportOnly { get; set; } = true;
	public bool SelectiveRefreshResolveSupportOnly { get; set; }
	public float SelectiveRefreshDepthSlop { get; set; } = 0.015f;
	public float SelectiveRefreshSupportDepthSlop { get; set; } = 0.002f;
	public float SelectiveRefreshClosingSpeedSlop { get; set; } = 0.02f;
	public float SelectiveRefreshSupportAlignment { get; set; } = 0.65f;
	public float SelectiveRefreshAabbMargin { get; set; } = 0.03f;
	public int MaxCollisionEvents { get; set; } = 65536;
	public int MaxInternalSubsteps { get; set; } = 64;
	public float ConstraintRelaxation { get; set; } = 1.0f;
	public float ConstraintCoupledRelaxation { get; set; } = 0.9f;
	public int ConstraintCoupledBacktrackLimit { get; set; } = 4;
	public float ConstraintPositionRelaxation { get; set; } = 1.0f;
	public float ConstraintPositionBeta { get; set; } = 0.2f;
	public float ConstraintMaxPositionSpeed { get; set; } = 2.0f;
	public float ConstraintRegularization { get; set; } = 1.0e-6f;
	public float ConstraintWarmStartFactor { get; set; } = 0.85f;

	/// <summary>Collision filter of the world surfaces (terrain and cylindrical boundary). See BodyOptions.CollisionLayer.</summary>
	public uint WorldCollisionLayer { get; set; } = 1U;
	public uint WorldCollisionMask { get; set; } = 0xFFFFFFFFU;

	/// <summary>
	/// Enable the D3D12 debug layer on a device the engine creates. It has no effect when the engine borrows a device, whose diagnostics belong to its owner.
	/// The debug layer is process-wide and adds a large CPU cost to every GPU call.
	/// </summary>
	public bool DeviceDebug { get; set; } = false;
}

/// <summary>Material properties consumed by native contact resolution.</summary>
[StructLayout(LayoutKind.Sequential)]
public readonly struct Material
{
	public readonly int m_id;
	public readonly float m_static_friction;
	public readonly float m_normal_elasticity;
	public readonly float m_tangential_elasticity;
	public readonly float m_torsional_elasticity;
	public readonly float m_density;

	/// <summary>
	/// Dimensionless rolling resistance (>= 0). Limits the angular impulse that opposes relative rolling to 'coefficient * normal_impulse * r',
	/// where 'r' is the larger curved support radius of the dynamic leaves. Spheres, capsules and cylinder sides contribute their radius; flat or sharp features contribute zero.
	/// </summary>
	public readonly float m_rolling_resistance;

	/// <summary>Dimensionless spin resistance (>= 0). Its lever arm is the larger dynamic-body distance from contact to centre of mass along the normal, independent of rolling curvature.</summary>
	public readonly float m_spin_resistance;

	/// <summary>Create a material with stable identity and physical properties.</summary>
	public Material(int id, float static_friction, float normal_elasticity, float tangential_elasticity, float torsional_elasticity, float density, float rolling_resistance = 0.0f, float spin_resistance = 0.0f)
	{
		m_id = id;
		m_static_friction = static_friction;
		m_normal_elasticity = normal_elasticity;
		m_tangential_elasticity = tangential_elasticity;
		m_torsional_elasticity = torsional_elasticity;
		m_density = density;
		m_rolling_resistance = rolling_resistance;
		m_spin_resistance = spin_resistance;
	}
}

/// <summary>Configuration and initial state for a new rigid body.</summary>
public sealed class BodyOptions
{
	/// <summary>Positive, finite uniform scale about the shape origin, fixed at creation. Explicit inertia is supplied at scale one;
	/// density is preserved for solid and shell bodies. Mass mode instead specifies the final mass. ObjectToWorld remains a rigid pose.</summary>
	public float ShapeScale { get; set; } = 1;
	public m4x4 ObjectToWorld { get; set; } = m4x4.Identity;
	public BodyInertia Inertia { get; set; }
	public SpatialVector Momentum { get; set; } = SpatialVector.Zero;
	public v4 Gravity { get; set; } = new v4(0, 0, -9.81f, 0);
	public ulong UserTag { get; set; }
	public EMotionType MotionType { get; set; } = EMotionType.Dynamic;
	public EMassMode MassMode { get; set; } = EMassMode.Density;
	public EMassDistribution MassDistribution { get; set; } = EMassDistribution.Solid;
	public float MassOrDensity { get; set; } = 1000.0f;
	public EBodyFlags Flags { get; set; } = EBodyFlags.Enabled;

	/// <summary>
	/// Collision filter. Two bodies collide only when each is in a layer that the other's mask accepts: (a.layer &amp; b.mask) != 0 and
	/// (b.layer &amp; a.mask) != 0. World surfaces use EngineOptions.WorldCollisionLayer/Mask in the same way. A zero layer or mask collides with nothing.
	/// </summary>
	public uint CollisionLayer { get; set; } = 1U;
	public uint CollisionMask { get; set; } = 0xFFFFFFFFU;
}

/// <summary>A fixed-layout bulk body mutation.</summary>
[StructLayout(LayoutKind.Sequential)]
public readonly struct BodyCommand
{
	private readonly NativeHeader m_header;
	public readonly BodyHandle m_body;
	public readonly EBodyCommand m_type;
	public readonly uint m_flags;
	public readonly m4x4 m_transform;
	public readonly SpatialVector m_value;
	public readonly v4 m_at;

	/// <summary>Create a command containing all possible fixed-layout payload fields.</summary>
	public BodyCommand(BodyHandle body, EBodyCommand type, m4x4 transform, SpatialVector value, v4 at, uint flags = 0)
	{
		m_header = NativeHeader.Create<BodyCommand>();
		m_body = body;
		m_type = type;
		m_flags = flags;
		m_transform = transform;
		m_value = value;
		m_at = at;
	}

	/// <summary>Create a world-transform replacement command.</summary>
	public static BodyCommand SetTransform(BodyHandle body, m4x4 object_to_world)
	{
		return new BodyCommand(body, EBodyCommand.SetTransform, object_to_world, SpatialVector.Zero, v4.Zero);
	}

	/// <summary>
	/// Move a kinematic body to 'object_to_world' by the end of the next step. The engine derives the twist that reaches the target, so the body
	/// pushes and carries dynamic bodies on the way. The target applies to one step only; afterwards the body keeps moving at that twist.
	/// </summary>
	public static BodyCommand SetKinematicTarget(BodyHandle body, m4x4 object_to_world)
	{
		return new BodyCommand(body, EBodyCommand.SetKinematicTarget, object_to_world, SpatialVector.Zero, v4.Zero);
	}

	/// <summary>
	/// Change a body's motion type. 'velocity' is the world-space release velocity for Dynamic or the twist for Kinematic, and must be zero for Static.
	/// Switching to Dynamic needs finite stored mass. The body wakes, and any pending kinematic target is dropped.
	/// </summary>
	public static BodyCommand SetMotionType(BodyHandle body, EMotionType motion_type, SpatialVector velocity)
	{
		return new BodyCommand(body, EBodyCommand.SetMotionType, m4x4.Identity, velocity, v4.Zero, (uint)motion_type);
	}

	/// <summary>Create a world-space angular and linear velocity replacement command.</summary>
	public static BodyCommand SetVelocity(BodyHandle body, SpatialVector velocity)
	{
		return new BodyCommand(body, EBodyCommand.SetVelocity, m4x4.Identity, velocity, v4.Zero);
	}

	/// <summary>Create a world-space angular and linear momentum replacement command.</summary>
	public static BodyCommand SetMomentum(BodyHandle body, SpatialVector momentum)
	{
		return new BodyCommand(body, EBodyCommand.SetMomentum, m4x4.Identity, momentum, v4.Zero);
	}

	/// <summary>Create a world-space torque and force replacement command.</summary>
	public static BodyCommand SetForce(BodyHandle body, SpatialVector force)
	{
		return new BodyCommand(body, EBodyCommand.SetForce, m4x4.Identity, force, v4.Zero);
	}

	/// <summary>Create a world-space torque and force accumulation command at a world-oriented offset from the model origin.</summary>
	public static BodyCommand ApplyForce(BodyHandle body, SpatialVector force, v4 at)
	{
		if (at.w != 0.0f)
			throw new ArgumentException("The force application point must be an offset from the model origin.", nameof(at));

		return new BodyCommand(body, EBodyCommand.ApplyForce, m4x4.Identity, force, at);
	}

	/// <summary>Create a world-space angular and linear impulse command.</summary>
	public static BodyCommand ApplyImpulse(BodyHandle body, SpatialVector impulse)
	{
		return new BodyCommand(body, EBodyCommand.ApplyImpulse, m4x4.Identity, impulse, v4.Zero);
	}

	/// <summary>Set the body's gravitational acceleration, which also defines its local down. The value persists and every step applies it.</summary>
	public static BodyCommand SetGravity(BodyHandle body, v4 gravity)
	{
		return new BodyCommand(body, EBodyCommand.SetGravity, m4x4.Identity, new SpatialVector(v4.Zero, gravity), v4.Zero);
	}

	/// <summary>Create a body participation toggle command.</summary>
	public static BodyCommand SetEnabled(BodyHandle body, bool enabled)
	{
		return new BodyCommand(body, EBodyCommand.SetEnabled, m4x4.Identity, SpatialVector.Zero, v4.Zero, enabled ? 1U : 0U);
	}

	/// <summary>Create an explicit wake command.</summary>
	public static BodyCommand Wake(BodyHandle body)
	{
		return new BodyCommand(body, EBodyCommand.Wake, m4x4.Identity, SpatialVector.Zero, v4.Zero);
	}

	/// <summary>Create an explicit sleep command.</summary>
	public static BodyCommand Sleep(BodyHandle body)
	{
		return new BodyCommand(body, EBodyCommand.Sleep, m4x4.Identity, SpatialVector.Zero, v4.Zero);
	}
}

/// <summary>Caller-owned immutable state copied from one completed simulation step.</summary>
[StructLayout(LayoutKind.Sequential)]
public struct BodySnapshot
{
	private NativeHeader m_header;
	public BodyHandle m_body;
	public ShapeHandle m_shape;
	public m4x4 m_object_to_world;
	public SpatialVector m_momentum;
	public SpatialVector m_velocity;
	public ulong m_user_tag;
	public EMotionType m_motion_type;
	public EBodyFlags m_flags;
	public uint m_collision_layer;
	public uint m_collision_mask;
}

/// <summary>One world-space segment of a body's collision shape outline, for debug drawing. See Engine.CopyDebugLines.</summary>
[StructLayout(LayoutKind.Sequential)]
public struct DebugLine
{
	public v4 m_a;
	public v4 m_b;
	public BodyHandle m_body;
	public EMotionType m_motion_type;
	public EBodyFlags m_flags;
}

/// <summary>
/// The complete mutable state of one rigid body outside a pending step. 'm_inertia' is always the body's own mass properties, which static and
/// kinematic bodies keep for a later switch to Dynamic. Dynamic bodies take 'm_momentum'; kinematic bodies take 'm_velocity' as their twist.
/// </summary>
public readonly struct RigidBodyState
{
	public readonly m4x4 m_object_to_world;
	public readonly BodyInertia m_inertia;
	public readonly SpatialVector m_momentum;
	public readonly SpatialVector m_velocity;
	public readonly SpatialVector m_force;
	public readonly v4 m_gravity;
	public readonly ulong m_user_tag;
	public readonly EMotionType m_motion_type;
	public readonly EBodyFlags m_flags;
	public readonly uint m_collision_layer;
	public readonly uint m_collision_mask;

	/// <summary>Create an immutable body-state value. See BodyOptions.CollisionLayer for the collision filter.</summary>
	public RigidBodyState(
		m4x4 object_to_world,
		BodyInertia inertia,
		SpatialVector momentum,
		SpatialVector velocity,
		SpatialVector force,
		v4 gravity,
		ulong user_tag,
		EMotionType motion_type,
		EBodyFlags flags,
		uint collision_layer,
		uint collision_mask)
	{
		m_object_to_world = object_to_world;
		m_inertia = inertia;
		m_momentum = momentum;
		m_velocity = velocity;
		m_force = force;
		m_gravity = gravity;
		m_user_tag = user_tag;
		m_motion_type = motion_type;
		m_flags = flags;
		m_collision_layer = collision_layer;
		m_collision_mask = collision_mask;
	}
}

/// <summary>
/// A buffered event copied after CompleteStep. WorldContact has one invalid body handle for the engine-owned terrain/boundary endpoint;
/// Contact has two caller-owned handles. Contact normals point from A towards B in world space.
/// </summary>
[StructLayout(LayoutKind.Sequential)]
public struct PhysicsEvent
{
	private NativeHeader m_header;
	public EPhysicsEvent m_type;
	public uint m_point_count;
	public BodyHandle m_body_a;
	public BodyHandle m_body_b;
	public v4 m_normal;
	public v4 m_point0;
	public v4 m_point1;
	public v4 m_point2;
	public v4 m_point3;
	public float m_depth;
	public int m_material_a;
	public int m_material_b;
	public uint m_child_a;
	public uint m_child_b;
	public PersistentConstraintHandle m_constraint;
	public float m_break_force;
	public float m_break_torque;
	public int m_substep_index;
	private uint m_reserved;
	public ECoupledConstraintFailure m_failure_flags;
	public ECoupledConstraintFailurePhase m_failure_phase;
	public int m_failure_island_index;
	public int m_failure_iteration_count;
	public float m_failure_relaxation;
	public float m_failure_merit_change;

	// Contact impulses and velocity, in world space. Zero for events that are not contacts.
	//  m_normal_impulse: the total impulse along 'm_normal' that the solver applied to B during the substep (A receives the negation). Never negative.
	//  m_tangent_impulse: the friction impulse applied to B during the substep, perpendicular to 'm_normal'.
	//  m_relative_velocity: the velocity of B relative to A at the centre of the contact points, after the substep's solve.
	public float m_normal_impulse;
	public v4 m_tangent_impulse;
	public v4 m_relative_velocity;
}

/// <summary>Timing and capacity measurements for the most recently completed step.</summary>
[StructLayout(LayoutKind.Sequential)]
public struct StepProfile
{
	public double m_new_frame_ms;
	public double m_pack_ms;
	public double m_upload_ms;
	public double m_external_forces_ms;
	public double m_integrate_ms;
	public double m_sleep_wake_ms;
	public double m_broadphase_ms;
	public double m_collide_ms;
	public double m_resolve_ms;
	public double m_selective_ms;
	public double m_sleep_update_ms;
	public double m_readback_ms;
	public double m_gpu_run_ms;
	public double m_gpu_prepare_ms;
	public double m_gpu_execute_ms;
	public double m_gpu_wait_ms;
	public double m_gpu_reset_ms;
	public double m_unpack_ms;
}

/// <summary>Work and storage accounting shared by every optional GPU feature lane.</summary>
[StructLayout(LayoutKind.Sequential)]
public struct FeatureResourceDiagnostics
{
	public int m_dispatch_count;
	private uint m_reserved;
	public ulong m_logical_bytes;
	public ulong m_allocated_bytes;
}

/// <summary>Stable-slot, active-work, and optional buffer costs for persistent constraints.</summary>
[StructLayout(LayoutKind.Sequential)]
public struct ConstraintFeatureDiagnostics
{
	public int m_declared_count;
	public int m_active_count;
	public int m_breakable_count;
	public int m_slot_capacity;
	public int m_body_capacity;
	public int m_break_capacity;
	public FeatureResourceDiagnostics m_resources;
}

/// <summary>Packed topology dimensions and optional GPU resource costs for articulations.</summary>
[StructLayout(LayoutKind.Sequential)]
public struct ArticulationFeatureDiagnostics
{
	public int m_articulation_count;
	public int m_link_count;
	public int m_dof_count;
	public int m_position_count;
	public int m_velocity_count;
	public int m_articulation_capacity;
	public int m_link_capacity;
	public int m_dof_capacity;
	public int m_position_capacity;
	public int m_velocity_capacity;
	public FeatureResourceDiagnostics m_resources;
}

/// <summary>Topology bounds and resource costs for articulation-coupled constraints and contacts.</summary>
[StructLayout(LayoutKind.Sequential)]
public struct CoupledFeatureDiagnostics
{
	public int m_constraint_count;
	public int m_constraint_slot_capacity;
	public int m_target_capacity;
	public int m_island_capacity;
	public int m_island_block_capacity;
	public int m_contact_capacity;
	public int m_contact_target_capacity;
	public int m_contact_participant_capacity;
	public int m_contact_tree_capacity;
	private uint m_reserved;
	public FeatureResourceDiagnostics m_resources;
}

/// <summary>Packed frame-output dimensions and one readback allocation. Readback bytes report completed GPU copies, excluding predicated-off event ranges.</summary>
[StructLayout(LayoutKind.Sequential)]
public struct FrameOutputFeatureDiagnostics
{
	public int m_body_count;
	public int m_event_capacity;
	public int m_articulation_count;
	public int m_constraint_break_count;
	public int m_coupled_failure_count;
	public int m_dispatch_count;
	public int m_readback_count;
	private uint m_reserved;
	public ulong m_logical_bytes;
	public ulong m_allocated_bytes;
	public ulong m_readback_bytes;
}

/// <summary>The first bounded failure retained from the most recently completed or rejected frame.</summary>
[StructLayout(LayoutKind.Sequential)]
public struct StepFailureDiagnostics
{
	public EStepFailure m_reason;
	public int m_substep_index;
	public int m_item_index;
	public int m_status;
	public int m_iteration_count;
	private uint m_reserved;
	public ulong m_identity;
	public float m_residual;
	private uint m_reserved1;
}

/// <summary>Generic engine state, capacity, and device diagnostics.</summary>
[StructLayout(LayoutKind.Sequential)]
public struct Diagnostics
{
	private NativeHeader m_header;
	public StepProfile m_profile;
	public ulong m_submitted_step;
	public ulong m_completed_step;
	public int m_body_count;
	public int m_shape_count;
	public int m_pair_count;
	public int m_contact_count;
	public int m_max_pairs;
	public int m_max_contacts;
	public int m_collision_event_count;
	public int m_collision_event_capacity;
	public int m_collision_event_overflow_substep;
	private int m_step_pending;
	public int m_device_removed_reason;
	public int m_articulation_count;
	public int m_constraint_count;
	public ConstraintFeatureDiagnostics m_constraints;
	public ArticulationFeatureDiagnostics m_articulations;
	public CoupledFeatureDiagnostics m_coupled;
	public FrameOutputFeatureDiagnostics m_frame_output;
	public StepFailureDiagnostics m_failure;

	/// <summary>True while a split step has submitted work that has not been completed.</summary>
	public bool StepPending
	{
		get
		{
			return m_step_pending != 0;
		}
	}
}

/// <summary>Base exception for failures reported by the native physics ABI.</summary>
public sealed class PhysicsException :Exception
{
	/// <summary>Create an exception for one native status and message.</summary>
	internal PhysicsException(EStatus status, string message)
		: base(message)
	{
		Status = status;
	}

	/// <summary>The stable native status code.</summary>
	public EStatus Status { get; }
}

[StructLayout(LayoutKind.Sequential)]
internal readonly struct NativeHeader
{
	internal readonly uint m_size;
	internal readonly uint m_version;

	internal NativeHeader(uint size)
	{
		m_size = size;
		m_version = Native.StructVersion;
	}

	internal static NativeHeader Create<T>()
	{
		return new NativeHeader(NativeSize<T>.Value);
	}
}

/// <summary>Caches one managed ABI record size so hot command construction performs no reflection.</summary>
internal static class NativeSize<T>
{
	internal static readonly uint Value = (uint)Marshal.SizeOf(typeof(T));
}

/// <summary>Stable result codes returned by the native Physics ABI.</summary>
public enum EStatus
{
	Success = 0,
	InvalidArgument = 1,
	InvalidStruct = 2,
	InvalidHandle = 3,
	StaleHandle = 4,
	WrongThread = 5,
	StepPending = 6,
	NoStepPending = 7,
	BufferTooSmall = 8,
	IncompatibleVersion = 9,
	DeviceRemoved = 10,
	InternalError = 11,
	Timeout = 12,
}
