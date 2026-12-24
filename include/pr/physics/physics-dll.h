//*********************************************
// Physics Engine
//  Copyright (C) Rylogic Ltd 2016
//*********************************************
// Dependency-minimal, versioned C ABI for the native physics engine.
#pragma once

#ifdef PHYSICS_EXPORTS
#define PHYSICS_API __declspec(dllexport)
#else
#define PHYSICS_API __declspec(dllimport)
#endif

#include <cstdint>
#include <type_traits>
#include <utility>
#include <windows.h>

namespace pr::physics
{
	using DllHandle = unsigned char const*;

	template <typename FuncType>
	struct Callback
	{
		using FuncCB = FuncType;
		using CtxPtr = union { void const* cp; void* p; };

		CtxPtr m_ctx = {};
		FuncCB m_cb = {};

		template <typename... Args>
		auto operator()(Args&&... args) const
		{
			return m_cb(m_ctx.p, std::forward<Args>(args)...);
		}
		explicit operator bool() const
		{
			return m_cb != nullptr;
		}
		friend bool operator == (Callback lhs, Callback rhs)
		{
			return lhs.m_cb == rhs.m_cb && lhs.m_ctx.cp == rhs.m_ctx.cp;
		}
	};
	using ReportErrorCB = Callback<void(__stdcall*)(void* ctx, char const* msg, char const* filepath, int line, int64_t pos)>;
}

namespace pr::physics
{
	inline constexpr std::uint32_t PHYSICS_API_VERSION = 0x00100000U;
	inline constexpr std::uint32_t PHYSICS_STRUCT_VERSION = 6U;
	inline constexpr std::uint32_t PHYSICS_CHECKPOINT_VERSION = 6U;

	// Reported in place of a compound child index when the shape involved has no child identity.
	inline constexpr std::uint32_t PHYSICS_NO_CHILD = 0xFFFFFFFFU;

	// Maximum convex leaves addressable by one compound shape.
	inline constexpr std::uint32_t PHYSICS_MAX_COMPOUND_CHILDREN = 1024U;

	using EngineHandle = std::uint64_t;
	using ShapeHandle = std::uint64_t;
	using BodyHandle = std::uint64_t;
	using ArticulationHandle = std::uint64_t;
	using PersistentConstraintHandle = std::uint64_t;

	// An immutable landscape owned by the caller. Handles are not validated: passing a destroyed or foreign handle is undefined behaviour.
	struct Landscape;
	using LandscapeHandle = Landscape*;

	// Immutable geometry independent of DLL initialisation. Destroy only after all readers have finished.
	struct VesselGeometry;
	using VesselHandle = VesselGeometry const*;

	// Outer landmark in local metres, ordered from keel to rim within each station.
	struct VesselPoint
	{
		double x, y, z;
	};

	// Primitive counts, total vertex count and the engine's per-compound leaf limit.
	struct VesselInfo
	{
		double material_volume, capacity;
		std::int32_t walls, faces, masks, vertices, max_children;
	};

	// Local plane and integrals. Divide first moment by positive volume to obtain the centroid.
	struct VesselFill
	{
		double height, volume, moment_x, moment_y, moment_z, residual;
		std::int32_t converged;
	};

	// An immutable, validated wind sea owned by the caller, ready to apply to any number of engines. Handles are not validated: passing a
	// destroyed or foreign handle is undefined behaviour.
	struct PreparedWindSea;
	using WindSeaHandle = PreparedWindSea*;
}
namespace pr::physics::terrain::landscape::shared
{
	// The shader-ready landscape recipes, defined in 'pr/physics/terrain/landscape/baseline_types.hlsli'.
	struct BaselineRecipe;
	struct BaselineLocalRecipe;
}
namespace pr::physics
{

	enum class EStatus : std::int32_t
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
	};

	enum class EStructId : std::int32_t
	{
		EngineConfig = 1,
		ShapeCommon = 2,
		SphereShape = 3,
		BoxShape = 4,
		LineShape = 5,
		TriangleShape = 6,
		BodyDesc = 7,
		BodyState = 8,
		BodyCommand = 9,
		BodySnapshot = 10,
		Event = 11,
		Diagnostics = 12,
		Material = 13,
		ArticulationDesc = 14,
		ArticulationLink = 15,
		ArticulationJoint = 16,
		ArticulationState = 17,
		ArticulationLinkState = 18,
		D6Constraint = 19,
		Terrain = 20,
		CylindricalBoundary = 21,
		Water = 22,
		WaterBathymetry = 23,
		WindSea = 27,
		CylinderShape = 28,
		TerrainDecal = 29,
		ExclusionVolume = 30,
	};

	struct StructHeader
	{
		std::uint32_t size;
		std::uint32_t version;
	};

	#pragma region Vector types

	// Two-component float vector.
	struct Vector2
	{
		float x;
		float y;
	};

	// Two-component double-precision vector, for world coordinates that need more precision than float.
	struct Vector2d
	{
		double x;
		double y;
	};

	struct Vector4
	{
		float x;
		float y;
		float z;
		float w;
	};

	// Four-component integer vector.
	struct Vector4i
	{
		std::int32_t x;
		std::int32_t y;
		std::int32_t z;
		std::int32_t w;
	};

	struct Matrix4
	{
		Vector4 x;
		Vector4 y;
		Vector4 z;
		Vector4 w;
	};

	struct SpatialVector
	{
		Vector4 angular;
		Vector4 linear;
	};

	#pragma endregion

	#pragma region Engine

	struct Config
	{
		StructHeader header;
		std::int32_t max_collision_pairs;
		std::int32_t sleeping_enabled;
		float sleep_velocity_threshold_linear;
		float sleep_velocity_threshold_angular;
		float sleep_delay_seconds;
		std::int32_t solver_iterations;
		std::int32_t push_out_iterations;
		float broadphase_aabb_margin;
		float contact_sort_propagation_scale;
		std::int32_t contact_sort_shock_iterations;
		float contact_sort_shock_alignment;
		float contact_sort_shock_min_strength;
		float contact_sort_shock_decay;
		float penetration_slop;
		float velocity_baumgarte;
		float position_slop;
		float position_baumgarte;
		float contact_slop_scale;
		float support_contact_slop_scale;
		float warm_start_scale;
		float deep_penetration_threshold;
		float deep_penetration_range;
		float deep_penetration_baumgarte_min;
		float deep_penetration_baumgarte_max;
		std::int32_t selective_refresh_passes;
		std::int32_t selective_refresh_max_pairs;
		std::int32_t selective_refresh_body_limit;
		std::int32_t selective_refresh_contact_limit;
		std::int32_t selective_refresh_solver_iterations;
		std::int32_t selective_refresh_position_iterations;
		float selective_refresh_bias_scale;
		float selective_refresh_restitution_scale;
		std::int32_t selective_refresh_adaptive_body_limit;
		std::int32_t selective_refresh_adaptive_solver_iterations;
		std::int32_t selective_refresh_support_only;
		std::int32_t selective_refresh_resolve_support_only;
		float selective_refresh_depth_slop;
		float selective_refresh_support_depth_slop;
		float selective_refresh_closing_speed_slop;
		float selective_refresh_support_alignment;
		float selective_refresh_aabb_margin;
		std::int32_t max_collision_events;
		std::int32_t max_internal_substeps;
		float constraint_relaxation;
		float constraint_coupled_relaxation;
		std::int32_t constraint_coupled_backtrack_limit;
		float constraint_position_relaxation;
		float constraint_position_beta;
		float constraint_max_position_speed;
		float constraint_regularization;
		float constraint_warm_start_factor;

		// Collision filter of the world surfaces (terrain and cylindrical boundary). See BodyDesc::collision_layer.
		std::uint32_t world_collision_layer;
		std::uint32_t world_collision_mask;
	};

	#pragma endregion

	#pragma region Materials

	struct MaterialProperties
	{
		StructHeader header;
		std::int32_t id;
		float static_friction;
		float normal_elasticity;
		float tangential_elasticity;
		float torsional_elasticity;
		float density;

		// Dimensionless rolling and spin resistance coefficients, both finite and >= 0. The resisting angular impulse is limited to
		// 'coefficient * normal_impulse * r'. Rolling uses the curved support radius, spin uses the normal distance to the centre of mass;
		// each uses the larger dynamic-body contribution. See Material for supported features. 0 disables that resistance.
		float rolling_resistance;
		float spin_resistance;
	};

	#pragma endregion

	#pragma region Shapes

	struct ShapeCommon
	{
		StructHeader header;
		Matrix4 shape_to_root;
		std::int32_t material_id;
		std::uint32_t flags;
	};

	struct SphereShape
	{
		ShapeCommon common;
		float radius;
	};

	struct BoxShape
	{
		ShapeCommon common;
		Vector4 dimensions;
	};

	struct LineShape
	{
		ShapeCommon common;
		float length;
		float radius;
	};

	struct TriangleShape
	{
		ShapeCommon common;
		Vector4 a;
		Vector4 b;
		Vector4 c;
	};

	// A solid flat-ended cylinder centred on the shape origin with its axis along shape-space Z.
	// 'length' is the full distance between the caps (>= 0) and 'radius' is the radius of the side and caps (> 0).
	struct CylinderShape
	{
		ShapeCommon common;
		float length;
		float radius;
	};

	#pragma endregion

	#pragma region Rigid bodies

	enum class EMotionType : std::int32_t
	{
		Static = 0,
		Dynamic = 1,
		Kinematic = 2,
	};

	// A set of motion types, for selecting bodies by how they move. The bit for each motion type is '1 << EMotionType'.
	enum class EMotionMask : std::uint32_t
	{
		None = 0,
		Static = 1U << 0,
		Dynamic = 1U << 1,
		Kinematic = 1U << 2,
		All = Static | Dynamic | Kinematic,
	};

	// How a dynamic body's mass properties are established. 'Mass' scales the shape's uniform-density mass properties to 'mass_or_density'.
	// 'Density' uses 'mass_or_density' as the density of every leaf shape. 'MaterialDensity' uses the density of each leaf shape's material,
	// so the leaves of a compound can have different densities; 'mass_or_density' is ignored. Densities follow 'EBodyMassDistribution'.
	enum class EMassMode : std::int32_t
	{
		ExplicitInertia = 0,
		Mass = 1,
		Density = 2,
		MaterialDensity = 3,
	};

	// How mass is spread within the shape, including how a scaled prototype's explicit mass changes. 'Shell' places the mass in a thin skin on the shape surface,
	// so a Density 'mass_or_density', or a MaterialDensity material density, is in kg/m². Shell requires shapes that enclose a volume (sphere, box, capsule, polytope, or compounds of them).
	enum class EBodyMassDistribution : std::int32_t
	{
		Solid = 0,
		Shell = 1,
	};

	enum class EBodyFlags : std::uint32_t
	{
		None = 0,
		Enabled = 1U << 0,
		Sleeping = 1U << 1,
		NeverSleep = 1U << 2,

		// The body takes no buoyancy or drag from the water, and the water never wakes it.
		IgnoreWater = 1U << 3,
	};

	enum class ECommand : std::int32_t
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

		// Change the body's motion type to 'flags' (an EMotionType). 'value' is the release velocity for Dynamic or the twist for Kinematic, and must
		// be zero for Static. Switching to Dynamic needs finite stored mass. The body wakes, and any pending kinematic target is dropped.
		SetMotionType = 11,
	};

	// Mass properties in the body's model space. 'diagonal' (xx, yy, zz) and 'products' (xy, xz, yz) are the unit inertia (inertia / mass) about the
	// centre of mass. 'centre_of_mass_and_mass.xyz' is the offset from the model origin to the centre of mass, and '.w' is the mass.
	struct InertiaProperties
	{
		Vector4 diagonal;
		Vector4 products;
		Vector4 centre_of_mass_and_mass;
	};

	// Body creation parameters. Dynamic and Kinematic bodies derive or take mass properties according to 'mass_mode'. Static bodies do the same when
	// the mass settings are valid, keeping the mass for a later switch to Dynamic; otherwise they store infinite mass. Kinematic bodies are created at
	// rest, so 'momentum' must be zero for them.
	struct BodyDesc
	{
		StructHeader header;
		ShapeHandle shape;
		Matrix4 object_to_world;
		InertiaProperties inertia;
		SpatialVector momentum;
		Vector4 gravity;
		std::uint64_t user_tag;
		EMotionType motion_type;
		EMassMode mass_mode;
		EBodyMassDistribution mass_distribution;
		float mass_or_density;
		EBodyFlags flags;

		// Collision filter. Two bodies collide only when each is in a layer that the other's mask accepts: (a.layer & b.mask) && (b.layer & a.mask).
		// World surfaces use Config::world_collision_layer/mask in the same way. Callers must set both fields; a zero layer or mask collides with nothing.
		// Bodies normally use layer 1 and mask 0xFFFFFFFF.
		std::uint32_t collision_layer;
		std::uint32_t collision_mask;
		// Positive, finite uniform scale about the shared shape's root. Explicit inertia describes the prototype at scale one;
		// density is preserved, while EMassMode::Mass supplies the final mass. Object-to-world remains rigid.
		float shape_scale = 1;
	};

	// Full body state. 'inertia' is always the body's own mass properties, which kinematic bodies keep for a later switch to Dynamic.
	// Dynamic bodies take 'momentum' and report 'velocity'. Kinematic bodies take 'velocity' as their twist and report zero 'momentum'.
	// A Dynamic state needs a finite, positive mass.
	struct BodyState
	{
		StructHeader header;
		BodyHandle body;
		ShapeHandle shape;
		Matrix4 object_to_world;
		InertiaProperties inertia;
		SpatialVector momentum;
		SpatialVector velocity;
		SpatialVector force;
		Vector4 gravity;
		std::uint64_t user_tag;
		EMotionType motion_type;
		EBodyFlags flags;
		std::uint32_t collision_layer; // See BodyDesc::collision_layer
		std::uint32_t collision_mask;
	};

	struct BodyCommand
	{
		StructHeader header;
		BodyHandle body;
		ECommand type;
		std::uint32_t flags;
		Matrix4 transform;
		SpatialVector value;
		Vector4 at;
	};

	struct BodySnapshot
	{
		StructHeader header;
		BodyHandle body;
		ShapeHandle shape;
		Matrix4 object_to_world;
		SpatialVector momentum;
		SpatialVector velocity;
		std::uint64_t user_tag;
		EMotionType motion_type;
		EBodyFlags flags;
		std::uint32_t collision_layer; // See BodyDesc::collision_layer
		std::uint32_t collision_mask;
	};

	// An unordered pair of bodies.
	struct BodyPair
	{
		BodyHandle body_a;
		BodyHandle body_b;
	};

	// One world-space segment of a body's collision shape outline, for debug drawing. 'motion_type' and 'flags' match the owning body's snapshot.
	struct DebugLine
	{
		Vector4 a;
		Vector4 b;
		BodyHandle body;
		EMotionType motion_type;
		EBodyFlags flags;
	};

	#pragma endregion

	#pragma region Articulations

	// Selects whether an articulation root is fixed to world or contributes a floating six-velocity base.
	enum class EArticulationRoot : std::int32_t
	{
		Fixed = 0,
		Floating = 1,
	};

	// Selects the scalar screw motion represented by one articulation joint coordinate.
	enum class EArticulationAxis : std::int32_t
	{
		Revolute = 0,
		Prismatic = 1,
	};

	// Bit flags controlling articulation participation and whole-tree sleeping.
	enum class EArticulationFlags : std::uint32_t
	{
		None = 0,
		Enabled = 1U << 0,
		Sleeping = 1U << 1,
		NeverSleep = 1U << 2,
	};

	// Bit flags controlling immutable per-link collision policy.
	enum class EArticulationLinkFlags : std::uint32_t
	{
		None = 0,
		CollideParent = 1U << 0,
		CollideSelf = 1U << 1,
	};

	// Immutable articulation topology metadata supplied with ordered link and joint arrays.
	struct ArticulationDesc
	{
		StructHeader header;
		Matrix4 root_to_world;
		SpatialVector root_velocity;
		std::uint64_t user_tag;
		std::uint32_t link_count;
		EArticulationRoot root_type;
		EArticulationFlags flags;
		std::uint32_t reserved;
	};

	// Immutable mass, shape, parent, and collision policy for one topologically ordered articulation link.
	struct ArticulationLinkProperties
	{
		StructHeader header;
		ShapeHandle shape;
		InertiaProperties inertia;
		Matrix4 shape_to_link;
		std::int32_t parent_index;
		EArticulationLinkFlags flags;
	};

	// Immutable reduced-coordinate joint joining ordered link i+1 to its earlier parent link.
	struct ArticulationJointProperties
	{
		StructHeader header;
		Matrix4 joint_to_parent;
		Matrix4 joint_to_child;
		Vector4 axes[6];
		float initial_positions[6];
		float initial_velocities[6];
		EArticulationAxis axis_types[6];
		std::uint32_t dof_count;
		std::uint32_t reserved;
	};

	// Whole-tree mutable state plus the dimensions of the flattened non-root joint arrays.
	struct ArticulationState
	{
		StructHeader header;
		ArticulationHandle articulation;
		Matrix4 root_to_world;
		SpatialVector root_velocity;
		SpatialVector root_force;
		std::uint64_t user_tag;
		std::uint32_t link_count;
		std::uint32_t joint_dof_count;
		EArticulationFlags flags;
		std::uint32_t reserved;
	};

	// Current state and persistent external fields for one topologically indexed articulation link.
	struct ArticulationLinkState
	{
		StructHeader header;
		ArticulationHandle articulation;
		std::uint32_t link_index;
		std::int32_t parent_index;
		ShapeHandle shape;
		Matrix4 link_to_world;
		SpatialVector velocity;
		SpatialVector acceleration;
		SpatialVector external_force;
		Vector4 gravity;
	};

	#pragma endregion

	#pragma region Persistent constraints

	// Selects the dynamics owner addressed by a persistent constraint endpoint.
	enum class EConstraintEndpoint : std::int32_t
	{
		World = 0,
		RigidBody = 1,
		ArticulationLink = 2,
	};

	// Selects how one translational or rotational D6 coordinate contributes to the projected solve.
	enum class EConstraintMode : std::int32_t
	{
		Free = 0,
		Locked = 1,
		Limited = 2,
		Driven = 3,
	};

	// Bit flags controlling persistent-constraint participation and connected-body collision policy.
	enum class EConstraintFlags : std::uint32_t
	{
		None = 0,
		Enabled = 1U << 0,
		CollideConnected = 1U << 1,
	};

	// One endpoint-local constraint frame; object_handle is a body or articulation handle according to type.
	struct ConstraintFrameProperties
	{
		EConstraintEndpoint type;
		std::uint32_t link_index;
		std::uint64_t object_handle;
		Matrix4 constraint_to_body;
	};

	// Scalar D6 coordinate configuration using force units for linear rows and torque units for angular rows.
	struct ConstraintAxisProperties
	{
		EConstraintMode mode;
		float lower_limit;
		float upper_limit;
		float target_position;
		float target_velocity;
		float stiffness;
		float damping;
		float max_force;
	};

	// General persistent six-degree-of-freedom constraint between two stable engine-owned endpoints.
	struct D6ConstraintProperties
	{
		StructHeader header;
		ConstraintFrameProperties frame_a;
		ConstraintFrameProperties frame_b;
		ConstraintAxisProperties linear[3];
		ConstraintAxisProperties angular[3];
		float break_force;
		float break_torque;
		EConstraintFlags flags;
		std::uint32_t reserved;
	};

	#pragma endregion

	#pragma region Terrain and boundaries

	// One explicit terrain frequency band; roundness and weight gain apply to the mountain band.
	struct TerrainBand
	{
		double amplitude, wavelength, lacunarity, persistence, roundness, weight_gain;
		std::int32_t octaves, reserved;
	};

	// One circular terrain height override, in metres. The surface is 'height' within 'pad_radius' of 'centre' and blends back to the
	// undecorated surface by 'blend_radius'. 'user' is carried unchanged into local decal blobs. See terrain_decals.hlsli.
	struct TerrainDecalDesc
	{
		Vector2d centre;
		double pad_radius;
		double blend_radius;
		double height;
		std::uint32_t user;
		std::uint32_t reserved;
	};
	static_assert(sizeof(TerrainDecalDesc) == 48);

	// The analytic shape of an exclusion volume. Values match 'pr/geometry/exclusion_volumes.hlsli'.
	enum class EExclusionShape : std::uint32_t
	{
		Sphere = 0,
		Box = 1,
		Capsule = 2,
		ConvexHull = 3,
	};

	// The surfaces that an exclusion volume removes, as bit flags. Values match 'pr/physics/terrain/exclusion_masks.hlsli'. Other bits are invalid.
	enum class EExclusionMask : std::uint32_t
	{
		Terrain = 1,
		Water = 2,
		Both = 3,
	};

	// One world-space exclusion volume, in metres. Every element of an array needs its own header, with 'size' equal to sizeof(ExclusionVolumeDesc).
	// The volume is placed at 'position' with orientation 'rotation', a quaternion (x, y, z, w) that need not be unit length but must not be zero.
	// Only the members for 'shape' are read:
	//  Sphere:     'radius'.
	//  Box:        'half_extents' along the volume's local axes.
	//  Capsule:    'radius', and 'half_length' along the volume's local Z (the axis segment runs from -half_length to +half_length).
	//  ConvexHull: 'hull_point_count' (x, y, z) triples at 'hull_points', in volume-local space. They are read only during the call that takes the desc.
	// Points on a volume's boundary are inside it. See pr::geometry::ExclusionSet for validation limits.
	struct ExclusionVolumeDesc
	{
		StructHeader header;
		EExclusionShape shape;
		EExclusionMask mask;
		double position[3];
		double rotation[4];
		double radius;
		double half_extents[3];
		double half_length;
		double const* hull_points;
		std::uint32_t hull_point_count;
		std::uint32_t reserved;
	};
	static_assert(sizeof(ExclusionVolumeDesc) == 128);

	// How a body's surface is covered with sample cells; see pr::physics::surface::SamplePolicy. All values are metres. Zero selects the default
	// for each field: no curvature limit for 'finest_detail', the owner's default spacing for 'min_spacing', and 'min_spacing' for 'max_spacing'.
	// So a zeroed value gives the owner's fixed default spacing, and a single 'min_spacing' gives that fixed spacing.
	struct SurfaceSamplingDesc
	{
		float finest_detail;
		float min_spacing;
		float max_spacing;
		std::uint32_t reserved;
	};
	static_assert(sizeof(SurfaceSamplingDesc) == 16);

	// Complete immutable baseline terrain settings. 'surface' is how each body is sampled against the terrain.
	struct TerrainDesc
	{
		StructHeader header;
		std::uint32_t seed;
		std::int32_t material_id;
		double supported_coordinate, sea_level_bias, uplift_height, mountain_base, basin_depth, basin_threshold;
		TerrainBand regional_base, region_selector, region_uplift, domain_warp, plains, hills, mountains, basin_selector;
		SurfaceSamplingDesc surface;
	};

	// One landscape sample: height in metres, dimensionless XY height derivatives, and the surface material.
	struct SurfaceSampleDesc
	{
		double height;
		Vector2d gradient;
		std::int32_t material_id;
		std::uint32_t reserved;
	};
	static_assert(sizeof(SurfaceSampleDesc) == 32);

	// Infinite-height inward cylinder and how each body is sampled against its wall; all distances are metres. The wall's 'finest_detail' is
	// always its radius, so 'surface.finest_detail' must be zero.
	struct CylindricalBoundaryDesc
	{
		StructHeader header;
		Vector2d centre;
		double radius;
		std::int32_t material_id;
		SurfaceSamplingDesc surface;
	};
	static_assert(sizeof(CylindricalBoundaryDesc) == 56);

	#pragma endregion

	#pragma region Water

	// One water-surface element with the same layout as 'terrain::water::shared::WaterFieldElement'; see water_field_types.hlsli for the fields.
	struct WaterElement
	{
		Vector4i info;
		Vector4 position;
		Vector4 wave;
		Vector4 timing;
	};
	static_assert(sizeof(WaterElement) == 64);

	// A water surface with buoyancy, drag, added mass, and wave damping for every dynamic shaped body and articulation link.
	// The force parameters match 'pr::physics::WaterConfig'; see engine_water.h for their meaning and defaults. Densities are kg/m³, time constants
	// are seconds, and 'surface' is how each body's surface is sampled, with 'surface.finest_detail' the smallest radius of curvature of the water
	// surface. 'air_density' is the air that acts on the dry part of bodies touching the water.
	// 'gravity' (m/s², positive) is the gravity of the water itself, acting along world -Z; the gravity of each body does not change the water forces.
	// The surface is the still-water 'level' plus 'element_count' elements from 'elements'; the engine copies them.
	// Wave amplitudes are corrected for depth only after terrain heights are supplied with Physics_EngineWaterBathymetrySet.
	// 'breaking_ratio' limits the total wave amplitude to half this fraction of the depth. 'shore_sharpness' is the crest sharpness waves reach at the
	// breaking height, in [0, 0.9]; zero leaves crests unchanged. 'repeat_period' (s) is the period
	// of the wave motion; the engine samples waves at time modulo this period, so element frequencies should repeat within it.
	// Zero means no wrap.
	struct WaterDesc
	{
		StructHeader header;
		double level;
		float density;
		float gravity;
		float linear_drag_time_constant;
		float angular_drag_time_constant;
		float quadratic_drag_coefficient;
		float tangential_drag_coefficient;
		float added_mass_coefficient;
		float radiation_damping;
		float wave_resistance;
		SurfaceSamplingDesc surface;
		float air_density;
		float breaking_ratio;
		float shore_sharpness;
		float repeat_period;
		std::int32_t element_count;
		WaterElement const* elements;
	};
	static_assert(sizeof(WaterDesc) == 96);

	// Terrain heights sampled on a regular world-space grid, used to correct waves for water depth.
	// Node (i, j) is at origin + (i, j) * cell_size and its height is heights[j * width + i]. The engine copies the heights.
	struct WaterBathymetryDesc
	{
		StructHeader header;
		Vector2d origin;
		double cell_size;
		std::int32_t width, height;
		float const* heights;
	};
	static_assert(sizeof(WaterBathymetryDesc) == 48);

	// The fixed component layout of a wind-driven wave spectrum. Gravity (m/s²) and the repeat period (s) are positive. The wavelength range
	// [min_wavelength, max_wavelength] (m, 0 < min < max) is split into 'bands' equal log-wavelength bands of 'directions' components each,
	// spread evenly around the full circle. The component count, bands * directions, is at most 96.
	struct WaveSpectrumDesc
	{
		float gravity, repeat_period;
		float min_wavelength, max_wavelength;
		std::int32_t bands, directions;
	};
	static_assert(sizeof(WaveSpectrumDesc) == 24);

	// A wind sea: winds on a regular world-space grid that set the local amplitude and crest sharpness of the wind-sea elements
	// (see Physics_WaveSpectrumElements). Node (i, j) is at origin + (i, j) * cell_size, and node n = j * width + i holds 'level_count' winds
	// at winds[n * level_count + l], in m/s, pointing downwind. The levels are spread evenly from the first band to the last, and each band
	// uses the wind interpolated between its two nearest levels (see wind_sea.hlsli). 'table' holds band_count * speed_count rows from
	// Physics_WaveSpectrumSeaTable, where row r describes a wind of r * speed_step m/s. Width, height and speed_count are at least two, and
	// level_count is in [1, band_count]. Physics_WindSeaCreate copies the arrays.
	struct WindSeaDesc
	{
		StructHeader header;
		Vector2 origin;
		float cell_size;
		float speed_step;
		std::int32_t width, height;
		std::int32_t band_count, speed_count;
		std::int32_t level_count, pad;
		Vector4 const* table;
		Vector2 const* winds;
	};
	static_assert(sizeof(WindSeaDesc) == 64);

	#pragma endregion

	#pragma region Events

	enum class EEvent : std::int32_t
	{
		Contact = 0,
		Wake = 1,
		Sleep = 2,
		ConstraintBreak = 3,
		CoupledConstraintFailure = 4,
		WorldContact = 5,
	};

	// Completed contact geometry and lifecycle diagnostics. WorldContact has exactly one zero body handle for the
	// engine-owned terrain/boundary endpoint; Contact has two caller-owned handles. Normals point from A towards B.
	struct Event
	{
		StructHeader header;
		EEvent type;
		std::uint32_t point_count;
		BodyHandle body_a;
		BodyHandle body_b;
		Vector4 normal;
		Vector4 points[4];
		float depth;
		std::int32_t material_a;
		std::int32_t material_b;

		// Identify which child of a compound shape produced the contact, in the declaration order the compound
		// was built with, so a caller can attribute a contact to a specific part rather than only to a material.
		// A body whose shape is a primitive root has no child identity and reports PHYSICS_NO_CHILD, as do
		// events that are not contacts.
		std::uint32_t child_a;
		std::uint32_t child_b;
		PersistentConstraintHandle constraint;
		float break_force;
		float break_torque;
		std::int32_t substep_index;
		std::uint32_t reserved;
		std::uint32_t failure_flags;
		std::int32_t failure_phase;
		std::int32_t failure_island_index;
		std::int32_t failure_iteration_count;
		float failure_relaxation;
		float failure_merit_change;

		// Contact impulses and velocity, in world space. Zero for events that are not contacts.
		//  normal_impulse: the total impulse along 'normal' that the solver applied to B during the substep (A receives the negation). It is never negative.
		//    A box resting on the ground reports about m * g * substep_dt.
		//  tangent_impulse: the friction impulse applied to B during the substep, perpendicular to 'normal'.
		//  relative_velocity: the velocity of B relative to A at the centre of the contact points, after the substep's solve.
		float normal_impulse;
		Vector4 tangent_impulse;
		Vector4 relative_velocity;
	};

	#pragma endregion

	#pragma region Diagnostics

	struct StepProfile
	{
		double new_frame_ms;
		double pack_ms;
		double upload_ms;
		double external_forces_ms;
		double integrate_ms;
		double sleep_wake_ms;
		double broadphase_ms;
		double collide_ms;
		double resolve_ms;
		double selective_ms;
		double sleep_update_ms;
		double readback_ms;
		double gpu_run_ms;
		double gpu_prepare_ms;
		double gpu_execute_ms;
		double gpu_wait_ms;
		double gpu_reset_ms;
		double unpack_ms;
	};

	// Common work and storage accounting for one optional GPU feature lane.
	struct FeatureResourceDiagnostics
	{
		std::int32_t dispatch_count;
		std::uint32_t reserved;
		std::uint64_t logical_bytes;
		std::uint64_t allocated_bytes;
	};

	// Stable-slot, scratch, and break-latch costs for persistent constraints.
	struct ConstraintFeatureDiagnostics
	{
		std::int32_t declared_count;
		std::int32_t active_count;
		std::int32_t breakable_count;
		std::int32_t slot_capacity;
		std::int32_t body_capacity;
		std::int32_t break_capacity;
		FeatureResourceDiagnostics resources;
	};

	// Packed topology and optional GPU resource costs for reduced-coordinate articulations.
	struct ArticulationFeatureDiagnostics
	{
		std::int32_t articulation_count;
		std::int32_t link_count;
		std::int32_t dof_count;
		std::int32_t position_count;
		std::int32_t velocity_count;
		std::int32_t articulation_capacity;
		std::int32_t link_capacity;
		std::int32_t dof_capacity;
		std::int32_t position_capacity;
		std::int32_t velocity_capacity;
		FeatureResourceDiagnostics resources;
	};

	// Topology bounds and costs for articulation-coupled persistent constraints and contacts.
	struct CoupledFeatureDiagnostics
	{
		std::int32_t constraint_count;
		std::int32_t constraint_slot_capacity;
		std::int32_t target_capacity;
		std::int32_t island_capacity;
		std::int32_t island_block_capacity;
		std::int32_t contact_capacity;
		std::int32_t contact_target_capacity;
		std::int32_t contact_participant_capacity;
		std::int32_t contact_tree_capacity;
		std::uint32_t reserved;
		FeatureResourceDiagnostics resources;
	};

	// Packed frame output, submission-boundary counts, and sole-readback accounting.
	struct FrameOutputFeatureDiagnostics
	{
		std::int32_t body_count;
		std::int32_t event_capacity;
		std::int32_t articulation_count;
		std::int32_t constraint_break_count;
		std::int32_t coupled_failure_count;
		std::int32_t dispatch_count;
		std::int32_t readback_count;
		std::uint32_t reserved1;
		std::uint64_t logical_bytes;
		std::uint64_t allocated_bytes;
		std::uint64_t readback_bytes;
	};

	// First bounded failure from the most recently completed or rejected frame.
	struct StepFailureDiagnostics
	{
		std::int32_t reason;
		std::int32_t substep_index;
		std::int32_t item_index;
		std::int32_t status;
		std::int32_t iteration_count;
		std::uint32_t reserved;
		std::uint64_t identity;
		float residual;
		std::uint32_t reserved1;
	};

	struct Diagnostics
	{
		StructHeader header;
		StepProfile profile;
		std::uint64_t submitted_step;
		std::uint64_t completed_step;
		std::int32_t body_count;
		std::int32_t shape_count;
		std::int32_t pair_count;
		std::int32_t contact_count;
		std::int32_t max_pairs;
		std::int32_t max_contacts;
		std::int32_t collision_event_count;
		std::int32_t collision_event_capacity;
		std::int32_t collision_event_overflow_substep;
		std::int32_t step_pending;
		std::int32_t device_removed_reason;
		std::int32_t articulation_count;
		std::int32_t constraint_count;
		ConstraintFeatureDiagnostics constraints;
		ArticulationFeatureDiagnostics articulations;
		CoupledFeatureDiagnostics coupled;
		FrameOutputFeatureDiagnostics frame_output;
		StepFailureDiagnostics failure;
	};

	#pragma endregion

	static_assert(std::is_standard_layout_v<Config>);
	static_assert(std::is_standard_layout_v<BodyState>);
	static_assert(sizeof(Vector2) == 8);
	static_assert(sizeof(Vector2d) == 16);
	static_assert(sizeof(Vector4) == 16);
	static_assert(sizeof(Vector4i) == 16);
	static_assert(sizeof(Matrix4) == 64);
	static_assert(sizeof(SpatialVector) == 32);
	static_assert(sizeof(InertiaProperties) == 48);
} // namespace pr::physics

extern "C"
{
	// DLL context lifecycle. Calls are reference counted and must be paired.
	PHYSICS_API pr::physics::DllHandle __stdcall Physics_Initialise(pr::physics::ReportErrorCB global_error_cb);
	// Failed shutdown retains the token. The last context cannot close while engines still own resources.
	PHYSICS_API pr::physics::EStatus __stdcall Physics_Shutdown(pr::physics::DllHandle context);

	// Finalizer-only transfer of ownership to the process context. Outstanding resources remain available for explicit collection.
	PHYSICS_API void __stdcall Physics_ContextAbandon(pr::physics::DllHandle context);

	// Retry abandoned engines within one millisecond budget (UINT32_MAX means infinite).
	// 'remaining' counts retained owners plus busy engines that could not be inspected. Busy engines are not waited on, even with an infinite
	// GPU budget, and report Timeout. Retry collection once those operations finish; no live caller-owned object is collected.
	PHYSICS_API pr::physics::EStatus __stdcall Physics_CollectAbandoned(pr::physics::DllHandle context, std::uint32_t timeout_ms, std::uint32_t* remaining);

	// Cache runtime-compiled GPU kernels in 'directory' for engines created afterwards; null disables caching.
	// Each engine keeps the cache that was current when it was created. The cache is shared by every context token.
	PHYSICS_API pr::physics::EStatus __stdcall Physics_ShaderCacheDirectorySet(pr::physics::DllHandle context, wchar_t const* directory);

	// Compile every runtime GPU kernel into the current shader cache using 'thread_count' worker threads, so later engine creation does not invoke the
	// shader compiler. Blocks until done. 'progress' is optional; it is called on the calling thread with the number of completed and total kernels,
	// and returning zero cancels the remaining work (the call still returns Success). Requires a shader cache directory to have been set.
	PHYSICS_API pr::physics::EStatus __stdcall Physics_ShaderPrecompile(pr::physics::DllHandle context, int thread_count, int(__stdcall* progress)(void* ctx, int completed, int total), void* ctx);

	// Write a crash dump of all committed process memory into 'directory' when an exception escapes an engine's step completion; null disables dumps.
	// The dump is taken before the failure is unwound, so it shows the code that raised it. At most 'max_dumps' (at least one) are written after each call.
	// Dumps can be several gigabytes and take minutes to write, so this is intended for debugging. The setting is shared by every context token.
	// The dump is written from a snapshot of the process, so only the failing thread waits for it; other threads pause only while the snapshot is taken.
	// No dump is written when the engine's D3D12 device has been removed: the fault happened on the GPU, so process memory does not hold its cause.
	// 'writing_event' is an optional Win32 manual-reset event (null for none), which must be null when dumps are disabled. The engine keeps its own duplicate
	// of the handle. It sets the event while a dump is being written and resets it when the dump is finished, so another thread can tell the user why the
	// failing thread has stopped responding.
	PHYSICS_API pr::physics::EStatus __stdcall Physics_FailureDumpDirectorySet(pr::physics::DllHandle context, wchar_t const* directory, std::uint32_t max_dumps, void* writing_event);

	// ABI discovery and error reporting.
	PHYSICS_API std::uint32_t __stdcall Physics_ApiVersion();

	// Compile an open symmetric vessel. No engine, context or retained caller buffers.
	// Set include_water to zero for walls and faces only; fill and section queries require water geometry.
	PHYSICS_API pr::physics::EStatus __stdcall Physics_VesselCreate(pr::physics::VesselPoint const* points, int count, int stride, double thickness, int include_water, pr::physics::VesselHandle* vessel, pr::physics::VesselInfo* info);
	PHYSICS_API void __stdcall Physics_VesselDestroy(pr::physics::VesselHandle vessel);

	// Copy convex walls, exposed triangles and convex masks. Supply one size per primitive. Short buffers are untouched.
	PHYSICS_API pr::physics::EStatus __stdcall Physics_VesselCopy(pr::physics::VesselHandle vessel, pr::physics::Vector4* points, int capacity, int* sizes, int size_count, int* required);

	// Unit local normal. Measure below height or solve for volume with absolute volume and height tolerances.
	PHYSICS_API pr::physics::EStatus __stdcall Physics_VesselBelow(pr::physics::VesselHandle vessel, double nx, double ny, double nz, double height, pr::physics::VesselFill* result);
	PHYSICS_API pr::physics::EStatus __stdcall Physics_VesselSolve(pr::physics::VesselHandle vessel, double nx, double ny, double nz, double volume, double volume_tol, double height_tol, pr::physics::VesselFill* result);

	// Optional triangle soup wound towards the normal. Capacity and required count are in vertices; short buffers are untouched.
	PHYSICS_API pr::physics::EStatus __stdcall Physics_VesselSection(pr::physics::VesselHandle vessel, double nx, double ny, double nz, double height, pr::physics::Vector4* points, int capacity, int* required);
	PHYSICS_API pr::physics::EStatus __stdcall Physics_StructSize(pr::physics::EStructId struct_id, std::uint32_t* size);
	PHYSICS_API pr::physics::EStatus __stdcall Physics_LastError(char* buffer, std::uint32_t capacity, std::uint32_t* required);

	// Engine lifecycle and device ownership.
	PHYSICS_API pr::physics::EStatus __stdcall Physics_EngineCreate(pr::physics::DllHandle context, pr::physics::Config const* config, void* external_d3d12_device, pr::physics::EngineHandle* engine);
	// Destruction is terminal but retryable. Only Success invalidates handles; timeout/failure retains all ownership.
	PHYSICS_API pr::physics::EStatus __stdcall Physics_EngineDestroy(pr::physics::EngineHandle engine, std::uint32_t timeout_ms);
	PHYSICS_API void __stdcall Physics_EngineAbandon(pr::physics::EngineHandle engine);
	PHYSICS_API pr::physics::EStatus __stdcall Physics_EngineDeviceLeaseAcquire(pr::physics::EngineHandle engine, void** d3d12_device);
	PHYSICS_API pr::physics::EStatus __stdcall Physics_EngineConfigGet(pr::physics::EngineHandle engine, pr::physics::Config* config);
	PHYSICS_API pr::physics::EStatus __stdcall Physics_EngineConfigSet(pr::physics::EngineHandle engine, pr::physics::Config const* config);

	// Replace terrain on the owner thread between frames, or disable it with null. Native checkpoints reject terrain-equipped engines.
	PHYSICS_API pr::physics::EStatus __stdcall Physics_EngineTerrainSet(pr::physics::EngineHandle engine, pr::physics::TerrainDesc const* terrain);

	// Replace the decals on the engine's terrain between completed frames, keeping its recipe and spacing. 'count' may be zero to remove every decal.
	// Fails with InvalidArgument for an invalid decal (see Physics_LandscapeWithDecals) including when the engine has no terrain.
	// Sleeping bodies wake on the next step.
	PHYSICS_API pr::physics::EStatus __stdcall Physics_EngineTerrainDecalsSet(pr::physics::EngineHandle engine, pr::physics::TerrainDecalDesc const* decals, std::uint32_t count);

	// Replace the exclusion volumes on the engine's terrain between completed frames, keeping its recipe, decals and spacing (see
	// Physics_LandscapeWithExclusions). 'count' may be zero to remove every volume. Fails with InvalidArgument for an invalid volume or when the
	// engine has no terrain. Physics_EngineTerrainSet replaces the terrain without decals or exclusions. Sleeping bodies wake on the next step.
	PHYSICS_API pr::physics::EStatus __stdcall Physics_EngineTerrainExclusionsSet(pr::physics::EngineHandle engine, pr::physics::ExclusionVolumeDesc const* volumes, std::uint32_t count);

	// Replace or disable the independent infinite-height cylindrical boundary between completed frames; null removes it.
	PHYSICS_API pr::physics::EStatus __stdcall Physics_EngineCylindricalBoundarySet(pr::physics::EngineHandle engine, pr::physics::CylindricalBoundaryDesc const* boundary);

	// Replace or disable the water environment between completed frames; null removes it. Water does not change native checkpoint content.
	PHYSICS_API pr::physics::EStatus __stdcall Physics_EngineWaterSet(pr::physics::EngineHandle engine, pr::physics::WaterDesc const* water);

	// Replace the terrain heights used to correct water waves for depth; null means deep water everywhere. Applies to the current water and to
	// later Physics_EngineWaterSet calls. Only valid between completed frames.
	PHYSICS_API pr::physics::EStatus __stdcall Physics_EngineWaterBathymetrySet(pr::physics::EngineHandle engine, pr::physics::WaterBathymetryDesc const* bathymetry);

	// Replace the wind sea that sets the local amplitude of wind-sea water elements; null leaves those elements at their table-maximum amplitude.
	// Applies to the current water and to later Physics_EngineWaterSet calls. The engine shares the wind sea, so the caller may destroy its handle
	// afterwards. Only valid between completed frames. The wind sea is already validated, so this call is cheap.
	PHYSICS_API pr::physics::EStatus __stdcall Physics_EngineWaterWindSeaSet(pr::physics::EngineHandle engine, pr::physics::WindSeaHandle wind_sea);

	// Between completed frames, retain a same-device ID3D12Resource* until replaced, cleared (null), or the engine is destroyed.
	// The shader-readable buffer holds nx*ny*nz X-fastest float4 cells: XYZ world velocity (m/s), W centre height (m).
	// Origin is the first XY column centre; cell_size is horizontal spacing (m). Configured water applies air drag even when fully dry; no water means no air pass.
	PHYSICS_API pr::physics::EStatus __stdcall Physics_EngineWindFieldSet(pr::physics::EngineHandle engine, void* resource, std::int32_t nx, std::int32_t ny, std::int32_t nz, float origin_x, float origin_y, float cell_size);

	// Write the water-surface height at each of the 'count' world-space XY positions in 'xy' to 'heights', at simulation time 'time_s'.
	// This is the surface that buoyancy uses: the same elements, wind sea, and depth correction. Fails when the engine has no water.
	PHYSICS_API pr::physics::EStatus __stdcall Physics_EngineWaterHeights(pr::physics::EngineHandle engine, double time_s, pr::physics::Vector2d const* xy, double* heights, std::int32_t count);

	// Replace the static water exclusion volumes between completed frames. Only volumes whose mask includes Water are kept. Water inside a volume
	// is absent: buoyancy sees those parts of a body as dry. The volumes are independent of Physics_EngineWaterSet, so they persist when the water
	// is replaced or removed. 'count' may be zero. Fails with InvalidArgument for an invalid volume and then keeps the current volumes.
	// Sleeping bodies wake on the next step.
	PHYSICS_API pr::physics::EStatus __stdcall Physics_EngineWaterExclusionsSet(pr::physics::EngineHandle engine, pr::physics::ExclusionVolumeDesc const* volumes, std::uint32_t count);

	// Replace the dynamic water exclusion volumes between completed frames, for volumes that move, such as the hulls of boats. This set is separate
	// from the static set, so updating it every frame does not rebuild the static data, and it reuses its storage. Semantics are as for
	// Physics_EngineWaterExclusionsSet; only sleeping bodies that overlap the old or the new volumes wake.
	PHYSICS_API pr::physics::EStatus __stdcall Physics_EngineDynamicWaterExclusionsSet(pr::physics::EngineHandle engine, pr::physics::ExclusionVolumeDesc const* volumes, std::uint32_t count);

	// Replace the enabled body's transient water exclusions in object-space metres. Empty removes them. Reapply after checkpoint restore.
	PHYSICS_API pr::physics::EStatus __stdcall Physics_BodyWaterExclusionsSet(pr::physics::EngineHandle engine, pr::physics::BodyHandle body, pr::physics::ExclusionVolumeDesc const* volumes, std::uint32_t count);

	// For each of the 'count' world-space points in 'points_xyz' ((x, y, z) triples), write 1 to 'excluded' if the point is inside a world or
	// body-local water exclusion volume, and 0 otherwise. Does not need water.
	PHYSICS_API pr::physics::EStatus __stdcall Physics_EngineWaterExcluded(pr::physics::EngineHandle engine, double const* points_xyz, std::uint8_t* excluded, std::int32_t count);

	// For each of the 'count' world-space points in 'points_xyz' ((x, y, z) triples), write 1 to 'wet' if the point is below the water surface
	// at simulation time 'time_s' (as Physics_EngineWaterHeights) and not inside a water exclusion volume, and 0 otherwise.
	// Fails when the engine has no water.
	PHYSICS_API pr::physics::EStatus __stdcall Physics_EngineWaterWet(pr::physics::EngineHandle engine, double time_s, double const* points_xyz, std::uint8_t* wet, std::int32_t count);

	// Write the wind-sea table of 'spectrum' for a wind blowing over 'fetch' metres of open water. 'rows' holds bands * speed_count rows, where
	// row r of band b is at [b * speed_count + r] and describes a steady wind of r * 'speed_step' m/s. Each row is (amplitude of an element
	// travelling downwind (m), alignment exponent, crest sharpness, sum of alignment weights); see wind_sea.hlsli.
	PHYSICS_API pr::physics::EStatus __stdcall Physics_WaveSpectrumSeaTable(pr::physics::WaveSpectrumDesc const* spectrum, float fetch, float speed_step, pr::physics::Vector4* rows, std::int32_t row_count);

	// Move each value towards its target over 'dt' seconds with exponential time constant 'time_constant' seconds.
	PHYSICS_API pr::physics::EStatus __stdcall Physics_WaveSpectrumRelax(float* values, float const* targets, std::int32_t count, float dt, float time_constant);

	// Write a wind-sea Gerstner element for each component with a wavelength of at least 'min_wavelength' whose band can have waves in 'rows'
	// (the table from Physics_WaveSpectrumSeaTable), in component order. Each element holds the band's largest table amplitude and crest
	// sharpness; a wind sea (see Physics_EngineWaterWindSeaSet) supplies the local values. Steepness is zero. Fails when more than 'capacity'
	// elements are needed.
	PHYSICS_API pr::physics::EStatus __stdcall Physics_WaveSpectrumElements(pr::physics::WaveSpectrumDesc const* spectrum, pr::physics::Vector4 const* rows, std::int32_t row_count, float min_wavelength, pr::physics::WaterElement* elements, std::int32_t capacity, std::int32_t* element_count);

	// Create an immutable wind sea from 'desc' without an engine or GPU device, for use with Physics_EngineWaterWindSeaSet. Building and validating
	// a large wind sea is costly, so it can be done ahead of time and on any thread. Destroy it with Physics_WindSeaDestroy.
	PHYSICS_API pr::physics::EStatus __stdcall Physics_WindSeaCreate(pr::physics::WindSeaDesc const* desc, pr::physics::WindSeaHandle* wind_sea);
	PHYSICS_API void __stdcall Physics_WindSeaDestroy(pr::physics::WindSeaHandle wind_sea);

	// Create an immutable landscape from 'desc' without an engine or GPU device. 'desc->surface' is not used.
	// The landscape is safe to sample from many threads at once. Destroy it with Physics_LandscapeDestroy.
	PHYSICS_API pr::physics::EStatus __stdcall Physics_LandscapeCreate(pr::physics::TerrainDesc const* desc, pr::physics::LandscapeHandle* landscape);
	PHYSICS_API void __stdcall Physics_LandscapeDestroy(pr::physics::LandscapeHandle landscape);

	// Copy the landscape's recipe, for evaluating the surface with 'baseline_surface.hlsli' on the CPU or in a shader.
	PHYSICS_API pr::physics::EStatus __stdcall Physics_LandscapeRecipe(pr::physics::LandscapeHandle landscape, pr::physics::terrain::landscape::shared::BaselineRecipe* recipe);

	// Prepare a single-precision recipe for 'baseline_surface_local.hlsli', which samples positions relative to 'origin_xy' (an x, y pair in metres).
	// The shader may sample any local position with |x| and |y| at most 'radius_m'. Fails with InvalidArgument if the origin is not finite, the
	// radius is not positive, or that square is not within the landscape's supported coordinate range.
	PHYSICS_API pr::physics::EStatus __stdcall Physics_LandscapeLocalRecipe(pr::physics::LandscapeHandle landscape, double const* origin_xy, double radius_m, pr::physics::terrain::landscape::shared::BaselineLocalRecipe* recipe);

	// Create a new immutable landscape that is 'source' with its decals replaced by 'decals' ('count' may be zero). Samples of the new landscape
	// include the decals. Each decal must be finite with 0 <= pad_radius < blend_radius and lie within the supported coordinate range; otherwise this
	// fails with InvalidArgument. Decal heights should lie within the undecorated surface's height range. Destroy the result with Physics_LandscapeDestroy.
	PHYSICS_API pr::physics::EStatus __stdcall Physics_LandscapeWithDecals(pr::physics::LandscapeHandle source, pr::physics::TerrainDecalDesc const* decals, std::uint32_t count, pr::physics::LandscapeHandle* landscape);

	// Prepare the single-precision decal blob for BaselineApplyDecalsLocal ('baseline_surface_local.hlsli'), with positions relative to 'origin_xy'.
	// '*required' receives the blob size in bytes, a multiple of four. The blob is written only when 'capacity' is at least that size; otherwise this
	// fails with BufferTooSmall and 'buffer' is unchanged, so callers can query the size with a null buffer and zero capacity.
	PHYSICS_API pr::physics::EStatus __stdcall Physics_LandscapeLocalDecals(pr::physics::LandscapeHandle landscape, double const* origin_xy, void* buffer, std::uint32_t capacity, std::uint32_t* required);

	// Create a new immutable landscape that is 'source' with its terrain exclusion volumes replaced by the volumes in 'volumes' whose mask includes
	// Terrain ('count' may be zero). A terrain-excluding volume removes the solid inside it: a surface point inside a volume is not part of the
	// surface, so it gives no contact and ray casts pass through it, and solid below the surface inside a volume is empty, which makes holes and
	// tunnels. Decals are kept. Fails with InvalidArgument for an invalid volume. Destroy the result with Physics_LandscapeDestroy.
	PHYSICS_API pr::physics::EStatus __stdcall Physics_LandscapeWithExclusions(pr::physics::LandscapeHandle source, pr::physics::ExclusionVolumeDesc const* volumes, std::uint32_t count, pr::physics::LandscapeHandle* landscape);

	// Prepare the single-precision exclusion blob for ExclusionContains ('pr/geometry/exclusion_volumes.hlsli'), with X and Y relative to 'origin_xy' and Z
	// absolute. Size queries work as for Physics_LandscapeLocalDecals. A landscape without exclusions gives a header-only blob.
	PHYSICS_API pr::physics::EStatus __stdcall Physics_LandscapeLocalExclusions(pr::physics::LandscapeHandle landscape, double const* origin_xy, void* buffer, std::uint32_t capacity, std::uint32_t* required);

	// For each of the 'count' points in 'points_xyz' ((x, y, z) triples, metres), write 1 to 'excluded' if the point is inside a terrain exclusion
	// volume, and 0 otherwise. Non-finite points are not excluded.
	PHYSICS_API pr::physics::EStatus __stdcall Physics_LandscapeExcludes(pr::physics::LandscapeHandle landscape, double const* points_xyz, std::uint8_t* excluded, std::uint32_t count);

	// For each of the 'count' XY positions in 'positions_xy' ((x, y) pairs, metres), write 1 to 'excluded' if the surface point at that position
	// is inside a terrain exclusion volume, so the surface is absent there, and 0 otherwise. Fails with InvalidArgument as for Physics_LandscapeSample.
	PHYSICS_API pr::physics::EStatus __stdcall Physics_LandscapeSurfaceExcluded(pr::physics::LandscapeHandle landscape, double const* positions_xy, std::uint8_t* excluded, std::uint32_t count);

	// Sample 'count' XY positions in metres, given as consecutive (x, y) pairs in 'positions_xy'. Fails with InvalidArgument if any position is
	// not finite, is outside the landscape's supported coordinate range, or exceeds supported arithmetic; the contents of 'samples' are then undefined.
	PHYSICS_API pr::physics::EStatus __stdcall Physics_LandscapeSample(pr::physics::LandscapeHandle landscape, double const* positions_xy, pr::physics::SurfaceSampleDesc* samples, std::uint32_t count);

	// Material properties.
	PHYSICS_API pr::physics::EStatus __stdcall Physics_MaterialGet(pr::physics::EngineHandle engine, std::int32_t material_id, pr::physics::MaterialProperties* material);
	PHYSICS_API pr::physics::EStatus __stdcall Physics_MaterialSet(pr::physics::EngineHandle engine, pr::physics::MaterialProperties const* material);

	// Shape creation and lifetime. Shapes belong to one engine and use generation-aware handles.
	PHYSICS_API pr::physics::EStatus __stdcall Physics_ShapeCreateSphere(pr::physics::EngineHandle engine, pr::physics::SphereShape const* desc, pr::physics::ShapeHandle* shape);
	PHYSICS_API pr::physics::EStatus __stdcall Physics_ShapeCreateBox(pr::physics::EngineHandle engine, pr::physics::BoxShape const* desc, pr::physics::ShapeHandle* shape);
	PHYSICS_API pr::physics::EStatus __stdcall Physics_ShapeCreateLine(pr::physics::EngineHandle engine, pr::physics::LineShape const* desc, pr::physics::ShapeHandle* shape);
	PHYSICS_API pr::physics::EStatus __stdcall Physics_ShapeCreateTriangle(pr::physics::EngineHandle engine, pr::physics::TriangleShape const* desc, pr::physics::ShapeHandle* shape);
	PHYSICS_API pr::physics::EStatus __stdcall Physics_ShapeCreateCylinder(pr::physics::EngineHandle engine, pr::physics::CylinderShape const* desc, pr::physics::ShapeHandle* shape);
	PHYSICS_API pr::physics::EStatus __stdcall Physics_ShapeCreatePolytope(pr::physics::EngineHandle engine, pr::physics::ShapeCommon const* common, pr::physics::Vector4 const* points, std::uint32_t point_count, pr::physics::ShapeHandle* shape);
	PHYSICS_API pr::physics::EStatus __stdcall Physics_ShapeCreateCompound(pr::physics::EngineHandle engine, pr::physics::ShapeCommon const* common, pr::physics::ShapeHandle const* children, std::uint32_t child_count, pr::physics::ShapeHandle* shape);
	PHYSICS_API pr::physics::EStatus __stdcall Physics_ShapeDestroy(pr::physics::EngineHandle engine, pr::physics::ShapeHandle shape);

	// Move a leaf (non-compound) shape within its owning body by replacing its shape-to-root transform in place.
	// Every body that uses the shape sees the new placement from the next step. Compound shapes are rejected, and
	// compounds built from this shape keep their own copy. Body mass properties are not derived from shapes, so they
	// do not change; use Physics_BodySetInertiaAndWake if they should follow the shape. Sleeping bodies stay asleep
	// until woken, so wake them if the move should take effect immediately.
	PHYSICS_API pr::physics::EStatus __stdcall Physics_ShapeSetTransform(pr::physics::EngineHandle engine, pr::physics::ShapeHandle shape, pr::physics::Matrix4 const* shape_to_root);
	// Compute prototype mass, centre and unit inertia about the centre, using each leaf's current material density.
	PHYSICS_API pr::physics::EStatus __stdcall Physics_ShapeMaterialInertia(pr::physics::EngineHandle engine, pr::physics::ShapeHandle shape, pr::physics::EBodyMassDistribution distribution, pr::physics::InertiaProperties* inertia);

	// Rigid-body creation, lifetime, and state.
	PHYSICS_API pr::physics::EStatus __stdcall Physics_BodyCreate(pr::physics::EngineHandle engine, pr::physics::BodyDesc const* desc, pr::physics::BodyHandle* body);
	PHYSICS_API pr::physics::EStatus __stdcall Physics_BodyDestroy(pr::physics::EngineHandle engine, pr::physics::BodyHandle body);
	PHYSICS_API pr::physics::EStatus __stdcall Physics_BodyStateGet(pr::physics::EngineHandle engine, pr::physics::BodyHandle body, pr::physics::BodyState* state);
	PHYSICS_API pr::physics::EStatus __stdcall Physics_BodyStateSet(pr::physics::EngineHandle engine, pr::physics::BodyHandle body, pr::physics::BodyState const* state);
	// Replace only the body-frame mass properties and wake the body. Dynamic momentum, kinematic velocity and applied forces are preserved.
	PHYSICS_API pr::physics::EStatus __stdcall Physics_BodySetInertiaAndWake(pr::physics::EngineHandle engine, pr::physics::BodyHandle body, pr::physics::InertiaProperties const* inertia);
	PHYSICS_API pr::physics::EStatus __stdcall Physics_CommandsApply(pr::physics::EngineHandle engine, pr::physics::BodyCommand const* commands, std::uint32_t command_count);

	// Body pairs that never make contacts with each other. Pairs are unordered, so (A, B) and (B, A) are the same pair. Setting a pair that is already
	// in the requested state does nothing. A pair is removed automatically when either body is destroyed. Pairs that name a disabled body stay stored
	// but have no effect while that body is disabled.
	PHYSICS_API pr::physics::EStatus __stdcall Physics_BodyCollisionIgnoreSet(pr::physics::EngineHandle engine, pr::physics::BodyHandle body_a, pr::physics::BodyHandle body_b, std::int32_t ignore);

	// Copy all ignore pairs into 'pairs'. '*required' is always set to the pair count. Fails with BufferTooSmall when 'capacity' is less than that.
	// Each returned pair has 'body_a < body_b', and pairs are sorted, so the output order is deterministic.
	PHYSICS_API pr::physics::EStatus __stdcall Physics_BodyCollisionIgnoreCopy(pr::physics::EngineHandle engine, pr::physics::BodyPair* pairs, std::uint32_t capacity, std::uint32_t* required);

	// Reduced-coordinate articulation creation, lifetime, state, and external fields.
	PHYSICS_API pr::physics::EStatus __stdcall Physics_ArticulationCreate(pr::physics::EngineHandle engine, pr::physics::ArticulationDesc const* desc, pr::physics::ArticulationLinkProperties const* links, pr::physics::ArticulationJointProperties const* joints, pr::physics::ArticulationHandle* articulation);
	PHYSICS_API pr::physics::EStatus __stdcall Physics_ArticulationDestroy(pr::physics::EngineHandle engine, pr::physics::ArticulationHandle articulation);
	PHYSICS_API pr::physics::EStatus __stdcall Physics_ArticulationStateGet(pr::physics::EngineHandle engine, pr::physics::ArticulationHandle articulation, pr::physics::ArticulationState* state, float* positions, float* velocities, float* accelerations, float* forces, std::uint32_t scalar_capacity, std::uint32_t* scalar_required);
	PHYSICS_API pr::physics::EStatus __stdcall Physics_ArticulationStateSet(pr::physics::EngineHandle engine, pr::physics::ArticulationHandle articulation, pr::physics::ArticulationState const* state, float const* positions, float const* velocities, float const* forces, std::uint32_t scalar_count);
	PHYSICS_API pr::physics::EStatus __stdcall Physics_ArticulationLinksCopy(pr::physics::EngineHandle engine, pr::physics::ArticulationHandle articulation, pr::physics::ArticulationLinkState* links, std::uint32_t capacity, std::uint32_t* required);
	PHYSICS_API pr::physics::EStatus __stdcall Physics_ArticulationLinkForceSet(pr::physics::EngineHandle engine, pr::physics::ArticulationHandle articulation, std::uint32_t link_index, pr::physics::SpatialVector const* force);
	PHYSICS_API pr::physics::EStatus __stdcall Physics_ArticulationLinkForceApply(pr::physics::EngineHandle engine, pr::physics::ArticulationHandle articulation, std::uint32_t link_index, pr::physics::SpatialVector const* force);
	PHYSICS_API pr::physics::EStatus __stdcall Physics_ArticulationLinkGravitySet(pr::physics::EngineHandle engine, pr::physics::ArticulationHandle articulation, std::uint32_t link_index, pr::physics::Vector4 const* gravity);

	// Engine-owned persistent D6 constraints with explicit overload repair.
	PHYSICS_API pr::physics::EStatus __stdcall Physics_ConstraintCreateD6(pr::physics::EngineHandle engine, pr::physics::D6ConstraintProperties const* desc, pr::physics::PersistentConstraintHandle* constraint);
	PHYSICS_API pr::physics::EStatus __stdcall Physics_ConstraintGetD6(pr::physics::EngineHandle engine, pr::physics::PersistentConstraintHandle constraint, pr::physics::D6ConstraintProperties* desc, std::int32_t* broken);
	PHYSICS_API pr::physics::EStatus __stdcall Physics_ConstraintUpdateD6(pr::physics::EngineHandle engine, pr::physics::PersistentConstraintHandle constraint, pr::physics::D6ConstraintProperties const* desc);

	// Replace 'descs[i]' for 'constraints[i]', for 'count' entries. All entries are checked before any constraint changes, so a failure changes nothing.
	// A constraint that appears more than once takes its last descriptor.
	PHYSICS_API pr::physics::EStatus __stdcall Physics_ConstraintUpdateD6Batch(pr::physics::EngineHandle engine, pr::physics::PersistentConstraintHandle const* constraints, pr::physics::D6ConstraintProperties const* descs, std::uint32_t count);
	PHYSICS_API pr::physics::EStatus __stdcall Physics_ConstraintSetEnabled(pr::physics::EngineHandle engine, pr::physics::PersistentConstraintHandle constraint, std::int32_t enabled);
	PHYSICS_API pr::physics::EStatus __stdcall Physics_ConstraintRepair(pr::physics::EngineHandle engine, pr::physics::PersistentConstraintHandle constraint);
	PHYSICS_API pr::physics::EStatus __stdcall Physics_ConstraintDestroy(pr::physics::EngineHandle engine, pr::physics::PersistentConstraintHandle constraint);

	// Split and synchronous stepping. Commands are applied before submission.
	PHYSICS_API pr::physics::EStatus __stdcall Physics_BeginStep(pr::physics::EngineHandle engine, float elapsed_seconds, double absolute_time_seconds, pr::physics::BodyCommand const* commands, std::uint32_t command_count);
	PHYSICS_API pr::physics::EStatus __stdcall Physics_BeginStepEx(pr::physics::EngineHandle engine, float elapsed_seconds, double absolute_time_seconds, std::uint32_t substep_count, pr::physics::BodyCommand const* commands, std::uint32_t command_count);
	PHYSICS_API pr::physics::EStatus __stdcall Physics_CompleteStep(pr::physics::EngineHandle engine);
	PHYSICS_API pr::physics::EStatus __stdcall Physics_Step(pr::physics::EngineHandle engine, float elapsed_seconds, double absolute_time_seconds, pr::physics::BodyCommand const* commands, std::uint32_t command_count);
	PHYSICS_API pr::physics::EStatus __stdcall Physics_StepEx(pr::physics::EngineHandle engine, float elapsed_seconds, double absolute_time_seconds, std::uint32_t substep_count, pr::physics::BodyCommand const* commands, std::uint32_t command_count);

	// Completed immutable state, buffered events, and diagnostics.
	PHYSICS_API pr::physics::EStatus __stdcall Physics_SnapshotCopy(pr::physics::EngineHandle engine, pr::physics::BodySnapshot* snapshots, std::uint32_t capacity, std::uint32_t* required);
	// Copy enabled bodies selected by motion type in snapshot order. Return both the selected and total enabled counts.
	// On BufferTooSmall the counts are valid but the destination contents are unspecified.
	PHYSICS_API pr::physics::EStatus __stdcall Physics_SnapshotCopyFiltered(pr::physics::EngineHandle engine, pr::physics::EMotionMask motion_mask, pr::physics::BodySnapshot* snapshots, std::uint32_t capacity, std::uint32_t* required, std::uint32_t* enabled);
	// Outline the collision shapes of the enabled bodies whose motion type is in 'motion_mask' as world-space line segments. Intended for debug views only.
	// Terrain and articulations are not included. '*required' is always set to the full segment count. When it exceeds 'capacity' the call returns
	// BufferTooSmall and the contents of 'lines' are unspecified; a caller that keeps its buffer between calls usually needs only one call.
	PHYSICS_API pr::physics::EStatus __stdcall Physics_DebugLinesCopy(pr::physics::EngineHandle engine, pr::physics::EMotionMask motion_mask, pr::physics::DebugLine* lines, std::uint32_t capacity, std::uint32_t* required);
	PHYSICS_API pr::physics::EStatus __stdcall Physics_EventsCopy(pr::physics::EngineHandle engine, pr::physics::Event* events, std::uint32_t capacity, std::uint32_t* required);
	PHYSICS_API pr::physics::EStatus __stdcall Physics_DiagnosticsGet(pr::physics::EngineHandle engine, pr::physics::Diagnostics* diagnostics);

	// Hash of the completed body and articulation state, for checking deterministic replay. The cost grows with the number of bodies.
	PHYSICS_API pr::physics::EStatus __stdcall Physics_StateChecksumGet(pr::physics::EngineHandle engine, std::uint64_t* checksum);

	// Opaque versioned restart checkpoints.
	// Size and write drain a pending step on the owner thread first, so a checkpoint always describes a
	// completed simulation state. Read requires an idle and empty engine.
	PHYSICS_API pr::physics::EStatus __stdcall Physics_CheckpointSize(pr::physics::EngineHandle engine, std::uint64_t* required);
	PHYSICS_API pr::physics::EStatus __stdcall Physics_CheckpointWrite(pr::physics::EngineHandle engine, void* buffer, std::uint64_t capacity, std::uint64_t* written);
	PHYSICS_API pr::physics::EStatus __stdcall Physics_CheckpointRead(pr::physics::EngineHandle engine, void const* buffer, std::uint64_t size);
}
