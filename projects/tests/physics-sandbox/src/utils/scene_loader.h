#pragma once
#include "src/forward.h"
#include "pr/physics/terrain/landscape/landscape.h"

namespace physics_sandbox::scene_loader
{
	// Loads a physics scene from a JSON file.
	//
	// JSON schema:
	// {
	//     "scene": {
	//         "description": "Optional description of the scene",
	//         "gravity": [0, 0, -9.81],       // Optional, defaults to [0,0,0]
	//         "seed": 1547575334,             // Optional seed used for generated content
	//         "material": {                    // Optional global material properties
	//             "elasticity": 1.0,           // Normal restitution coefficient [0,1]
	//             "friction": 0.0,             // Static friction coefficient
	//             "rolling_resistance": 0.0,   // Optional dimensionless rolling resistance (round bodies rest on slopes with tan(angle) below this)
	//             "spin_resistance": 0.0       // Optional dimensionless resistance to spin about the contact normal
	//         },
	//         "physics": {                      // Optional physics settings
	//             "substeps": 4,                // Run this many physics steps per scene step
	//             "solver_iterations": 8,       // Override EngineConfig contact solver iterations
	//             "position_iterations": 4,     // Override EngineConfig split-position solver iterations
	//             "contact_slop_scale": 0.01,   // Slop fraction of minimum body thickness, capped by EngineConfig slop
	//             "support_contact_slop_scale": 0.005, // Slop fraction for load-bearing support contacts
	//             "warm_start_scale": 0.90,     // Previous-frame impulse fraction used to seed the solver
	//             "max_collision_pairs": 131072,// Override EngineConfig collision pair/contact capacity
	//             "sleep_velocity_threshold_lin": 0.25, // Bodies slower than this (m/s) for 'sleep_delay_s' may sleep
	//             "sleep_velocity_threshold_ang": 1.5,  // Bodies spinning slower than this (rad/s), or whose bounding box points move slower than the linear threshold due to rotation, may sleep
	//             "sleep_delay_s": 1.0,         // Time a body must stay below both thresholds before it sleeps
	//             "selective_refresh_passes": 1, // Extra narrowphase/resolve passes over problematic contacts
	//             "selective_refresh_body_limit": 256, // Disable selective refresh above this body count; 0 = unlimited
	//             "selective_refresh_contact_limit": 512, // Disable selective refresh after dense previous-frame contact graphs; 0 = unlimited
	//             "selective_refresh_adaptive_solver_iterations": 48 // Small-scene residual solve stiffness
	//         },
	//         "water": {                       // Optional water surface used by buoyancy and the visual mesh
	//             "level": 0.0,                // Flat-water base height
	//             "size": [20, 20],            // Optional visual mesh size; omitted/zero means auto-size to scene
	//             "grid": [32, 32],            // Optional visual mesh cell count
	//             "colour": "0x602080FF",      // Optional ARGB water mesh colour
	//             "forces": {                  // Optional water force parameters for Engine::Water; omitted values use the physics::WaterConfig defaults
	//                 "density": 1025.0, "gravity": 9.81, "linear_drag_time_constant": 5.0, "angular_drag_time_constant": 0.75,
	//                 "quadratic_drag_coefficient": 1.05, "tangential_drag_coefficient": 0.01, "added_mass_coefficient": 0.5,
	//                 "radiation_damping": 1.0, "wave_resistance": 1.0, "air_density": 1.2,
	//                 "surface_finest_detail": 4.0, "surface_min_spacing": 0.25, "surface_max_spacing": 0.25 // see surface::SamplePolicy
	//             },
	//             "waves": [
	//                 { "direction": [1, 0], "wavelength": 8.0, "amplitude": 0.25, "phase_speed": 1.5 } // "period" is accepted as a wavelength alias
	//             ]
	//         },
	//         "atmosphere": {                  // Optional GPU atmosphere solver and tracer visualisation
	//             "grid": {
	//                 "cell_count": [64,64,8], "dx": 20.0, "origin": [-640,-640,0],
	//                 "lid_z": 400.0, "first_layer_thickness": 8.0 // bottom layer thickness; layers above it thicken to reach the lid
	//             },
	//             "floor": "flat",             // "flat" (at origin z) or "terrain": sample the scene 'terrain' block per column, raised to the 'water' level if present
	//             "boundaries": { "x_min":"solid", "x_max":"solid", "y_min":"solid", "y_max":"solid", "z_min":"solid", "z_max":"solid" },
	//             "wall_drag": { "z_min": 0.005 }, // Quadratic drag coefficient per solid side (x_min..z_max); omitted sides are frictionless
	//             "reference": { "temperature_at_origin": 288.0, "lapse_rate": -0.0065, "adiabatic_lapse_rate": -0.00976, "min_temperature": 220.0 },
	//             "step_rate": 15.0,           // Climate steps per simulated second (Hz). Each step advances the solver by 1/step_rate seconds
	//             "open_edge_band": 8,         // Width in cells of the sponge that nudges open-side air toward the outside wind
	//             "vorticity_confinement": 0.0,// Strength (1/s) of the force that restores swirls smoothed away by advection; 0 disables it
	//             "outside_air": [             // Air outside open faces. The first region containing a column centre wins; elsewhere the air is calm
	//                 { "min":[-1e9,-1e9], "max":[1e9,0], "wind":[5,0], "wind_noise":0.0, "temperature_offset":0.0 } // wind_noise: max fixed random wind offset per column, m/s
	//             ],
	//             "heat_sources": [
	//                 { "centre":[0,0,25], "radius":90.0, "heating_rate":20.0, "target_temperature":305.0, "relaxation_rate":0.1 }
	//             ],
	//             "cylinders": [               // Vertical solid cylinders from floor to lid. Columns whose centre is inside become solid walls
	//                 { "centre":[-80,-10], "radius":15.0 }
	//             ],
	//             "tracers": { "count":4096, "seed":42, "max_age":30.0, "ground_density":1.0, "break_density":1.0, "upper_density":1.0, "break_height":0.5 }, // relative tracer densities: linear from the floor to 'break_height' (column fraction), then 'upper_density' to the lid
	//             "visual": {
	//                 "colour_by":"temperature",  // "temperature" or "speed"
	//                 "temperature_range":[280,305], "speed_range":[0,15], "show_grid":true, "show_particles":true, "show_heat_sources":true,
	//                 "show_obstacles":true, "particle_size":4.0, "grid_line_limit":48
	//             }
	//         },
	//         "ground_plane": {               // Optional ground plane
	//             "height": 0.0,              // Z height of the ground surface
	//             "texture": "#checker3"      // Stock texture name (optional)
	//         },
	//         "camera": {                     // Optional camera override
	//             "position": [0, -10, 5],
	//             "lookat": [0, 0, 0]
	//         },
	//         "shapes": {
	//             "shape0": { "name": "unit-box", "type": "box", "dimensions": [1, 1, 1] },
	//             "shape1": { "name": "ball", "type": "sphere", "radius": 1.0 }
	//         },
	//         "bodies": [
	//             {
	//                 "name": "box1",
	//                 "shape": "unit-box",                 // Shape name or inline shape object
	//                 "mass": 10.0, "position": [x, y, z],
	//                 "rotation": [rx, ry, rz],             // Optional, Euler angles in degrees (X, Y, Z order)
	//                 "velocity": [vx, vy, vz],             // Optional
	//                 "angular_velocity": [wx, wy, wz],     // Optional
	//                 "kinematic": true,                    // Optional: move at 'velocity'/'angular_velocity' regardless of contacts
	//                 "collision_layer": 1,                 // Optional: layer bits the body is in (default 1)
	//                 "collision_mask": 4294967295,         // Optional: layer bits the body collides with (default all)
	//                 "sleeping": true                      // Optional
	//             },
	//             { "name": "s1", "shape": { "type": "sphere", "radius": 1.0 }, ... },
	//             { "name": "l1", "shape": { "type": "line", "length": 2.0, "thickness": 0.1 }, ... },
	//             { "name": "t1", "shape": { "type": "triangle", "vertices": [[0,0,0],[1,0,0],[0,1,0]] }, ... },
	//             { "name": "p1", "shape": { "type": "polytope", "vertices": [[x,y,z], ...] }, ... },
	//             { "name": "y1", "shape": { "type": "cylinder", "length": 1.0, "radius": 0.5 }, ... }, // Flat-ended, axis along body Z
	//             { "name": "c1", "shape": { "type": "compound", "children": [   // Children are primitive shapes (not compounds)
	//                 { "type": "box", "dimensions": [2, 1, 1], "position": [0, 0, 0], "rotation": [0, 0, 0] }, // Optional child position/rotation in body space
	//                 { "type": "sphere", "radius": 0.8, "position": [1, 0, 0] } ] }, ... }
	//         ],
	//         "collision_ignore_pairs": [["box1", "s1"]], // Optional: pairs of rigid bodies, by name, that never make contacts with each other
	//         "body_generators": [
	//             {
	//                 "name": "heavy_box_#",                 // '#' is replaced by the generated body index
	//                 "selector": "random",                  // Optional: "random" or "linear", defaults to "random"
	//                 "instance_count": 20,                  // Optional, defaults to 1
	//                 "shape_palette_count": 8,              // Optional, defaults to min(instance_count, 16)
	//                 "unique_shapes": false,                // Optional: generate one distinct shape descriptor per body
	//                 "colour": ["0xFF00AA00", "0xFF00FF00"],
	//                 "shape": "unit-box",                  // Shape name or inline generator shape
	//                 // Random convex shape: {"type":"random_convex","point_count":[12,24],"radius":[0.7,1.0],"aspect":[[0.7,0.7,0.7],[1.3,1.3,1.3]]}
	//                 "scale": [0.5, 2.0],                  // Optional uniform shape scale palette
	//                 "density": 500.0,                     // Mutually exclusive with mass
	//                 "position": [[-5, 0, 0], [+5, 0, 0]],
	//                 "velocity": [[0, 0, 0], [3, 3, 3]]
	//             }
	//         ]
	//     }
	// }

	// Parsed description of a single rigid body from JSON
	struct BodyDesc
	{
		// Shape: box, sphere, line, triangle, polytope, cylinder, or a compound of those primitives
		enum class EShape { Box, Sphere, Line, Triangle, Polytope, Cylinder, Compound };

		std::string name = "body";
		std::optional<Colour32> colour = {};

		EShape shape_type = EShape::Box;

		v4 box_dimensions = One<v4>();                                // Full dimensions (only valid when shape_type == Box)
		float sphere_radius = 1.0f;                                   // Radius (only valid when shape_type == Sphere)
		float line_length = 1.0f;                                     // Full length (only valid when shape_type == Line)
		float line_thickness = 0.0f;                                  // Capsule radius about the line axis, 0 = infinitely thin (only valid when shape_type == Line)
		v4 tri_verts[3] = { v4(1,0,0,1), v4(0,1,0,1), v4(-1,0,0,1) }; // Triangle vertices as offsets from origin (only valid when shape_type == Triangle)
		std::vector<v4> polytope_verts = {};                          // Convex hull vertices (only valid when shape_type == Polytope)
		float cylinder_length = 1.0f;                                 // Full length between the flat caps (only valid when shape_type == Cylinder)
		float cylinder_radius = 0.5f;                                 // Radius of the side and caps (only valid when shape_type == Cylinder)
		std::vector<BodyDesc> compound_children = {};                 // Primitive children placed by their 'position' and 'rotation' in body space (only valid when shape_type == Compound)
		physics::EMassDistribution mass_distribution = physics::EMassDistribution::Solid; // Shell when the shape is 'hollow'; 'density' is then areal (kg/m²)

		float mass = 0;          // 0 = static (immovable) body with infinite mass
		std::optional<float> density = {}; // Derives mass from the final collision shape
		v4 position = Origin<v4>();
		v4 rotation = Zero<v4>(); // Euler angles in degrees (X, Y, Z order = pitch, yaw, roll)
		std::optional<v4> z_axis = {}; // Optional world direction for the body's local Z axis
		v4 velocity = Zero<v4>();
		v4 angular_velocity = Zero<v4>();
		bool kinematic = false; // Moves at 'velocity' and 'angular_velocity' (at the centre of mass) with infinite mass
		bool sleeping = false;
		bool never_sleep = false;
		uint32_t collision_layer = 1U;          // See RigidBody::CollisionFilter
		uint32_t collision_mask = 0xFFFFFFFFU;  // See RigidBody::CollisionFilter
	};

	// Identifies the dynamics object referenced by one persistent-constraint endpoint.
	struct BodyReferenceDesc
	{
		enum class EType
		{
			World,
			RigidBody,
			ArticulationLink,
		};

		EType m_type = EType::World;
		std::string m_body_name;
		std::string m_articulation_name;
		std::string m_link_name;
	};

	// Describes a constraint frame in endpoint-local or initial world coordinates.
	struct ConstraintFrameDesc
	{
		enum class ESpace
		{
			Local,
			World,
		};

		BodyReferenceDesc m_body;
		ESpace m_space = ESpace::Local;
		m4x4 m_frame_to_space = m4x4::Identity();
	};

	// Describes one child link and its reduced-coordinate joint to a previously declared parent.
	struct ArticulationChildDesc
	{
		BodyDesc m_body;
		bool m_has_shape = true;
		std::optional<physics::Inertia> m_inertia;
		std::string m_parent_name;
		physics::ArticulationJointDesc m_joint;
		m4x4 m_shape_to_link = m4x4::Identity();
		bool m_collide_parent = false;
		bool m_collide_self = true;
	};

	// Describes a fixed- or floating-root reduced-coordinate articulation.
	struct ArticulationDesc
	{
		std::string m_name;
		physics::EArticulationRootType m_root_type = physics::EArticulationRootType::Fixed;
		m4x4 m_root_to_world = m4x4::Identity();
		v8motion m_root_velocity = {};
		ArticulationChildDesc m_root;
		std::vector<ArticulationChildDesc> m_links;
		bool m_sleeping = false;
		bool m_never_sleep = false;
	};

	// Sinusoidal internal torque per child mass, with a fixed phase offset for each driven joint axis.
	struct RagdollActuationDesc
	{
		float m_torque_per_kg = 0.0f;
		float m_period_s = 1.0f;
		float m_phase = 0.0f;
	};

	// A conventional rigid-body connection, not a reduced-coordinate articulation joint.
	struct RigidRagdollLinkDesc
	{
		enum class EJointType { Hinge, Spherical };

		BodyDesc m_body;
		std::string m_parent_name;
		EJointType m_joint_type = EJointType::Hinge;
		m4x4 m_joint_to_parent = m4x4::Identity();
		m4x4 m_joint_to_child = m4x4::Identity();
		quat m_initial_rotation = quat::Identity();
		v4 m_initial_angular_velocity = v4::Zero();
		std::array<Range<float>, 3> m_limits = {
			physics::ConstraintAxisDesc{}.m_limits,
			physics::ConstraintAxisDesc{}.m_limits,
			physics::ConstraintAxisDesc{}.m_limits,
		};
		float m_damping = 0.0f;
		bool m_collide_parent = false;
	};

	// A floating collection of shaped rigid bodies joined by hard D6 anchors/limits and angular-only actuators.
	// Spherical connections use independent rotation-vector bounds, not a reduced-coordinate swing/twist ellipse.
	struct RigidRagdollDesc
	{
		std::string m_name;
		m4x4 m_root_to_world = m4x4::Identity();
		v8motion m_root_velocity = {};
		BodyDesc m_root;
		std::vector<RigidRagdollLinkDesc> m_links;
		bool m_sleeping = false;
		bool m_never_sleep = false;
		RagdollActuationDesc m_actuation;
	};

	// Describes one persistent rigid, articulation-link, or mixed constraint.
	struct ConstraintDesc
	{
		enum class EType
		{
			BallSocket,
			Hinge,
			Slider,
			Weld,
			D6,
		};

		std::string m_name;
		EType m_type = EType::D6;
		ConstraintFrameDesc m_frame_a;
		ConstraintFrameDesc m_frame_b;
		physics::ConstraintAxisDesc m_axis;
		std::array<physics::ConstraintAxisDesc, 3> m_linear = {};
		std::array<physics::ConstraintAxisDesc, 3> m_angular = {};
		float m_break_force = std::numeric_limits<float>::infinity();
		float m_break_torque = std::numeric_limits<float>::infinity();
		bool m_collide_connected = false;
		bool m_enabled = true;
	};

	// Runtime catalogue metadata stored with a JSON scene.
	struct SceneMetadata
	{
		std::string m_command;
		std::string m_name;
		std::string m_group;
		std::string m_description;
		int m_order = 0;
	};

	// Parsed description of a ground plane
	struct GroundPlaneDesc
	{
		v2 size = {};                            // the horizontal extent of the ground surface
		float height = 0.0;                      // Vertical height of the ground surface
		std::optional<Colour32> colour = {};     //
		std::optional<std::string> texture = {}; // Stock texture name (e.g. "#checker3")
	};

	// Parsed description of camera settings
	struct CameraDesc
	{
		v4 position = v4(0, 0, 1, 1);
		v4 lookat = Origin<v4>();
	};

	// Available diagnostic colour modes for the sandbox terrain mesh.
	enum class ETerrainDisplayMode
	{
		Neutral,
		Elevation,
		Slope,
	};

	// Parsed description of the sandbox terrain preview.
	struct TerrainDesc
	{
		pr::physics::terrain::landscape::BaselineSurfaceConfig surface = {};
		pr::physics::terrain::v2d centre_xy = pr::physics::terrain::v2d::Zero();
		double radius_m = 4000.0;
		int intervals = 512;
		physics::surface::SamplePolicy sample_policy = {}; // Terrain collision, and the surface overlay in scenes without water; the preview grid and buoyancy have separate settings.
		ETerrainDisplayMode display = ETerrainDisplayMode::Neutral;
	};

	// Parsed description of a water field and its sandbox visual mesh.
	struct WaterDesc
	{
		// The water force parameters passed to physics::Engine::Water. Its field is the water surface.
		physics::WaterConfig forces;

		v2 size = v2::Zero();
		iv2 grid = iv2(32, 32);
		Colour32 colour = Colour32(0x602080FFU);
	};

	// The tracer property that sets particle colour in the atmosphere demonstration.
	enum class EAtmosphereColourBy
	{
		Temperature,
		Speed,
	};

	// Parsed display options for the atmosphere demonstration.
	struct AtmosphereVisualDesc
	{
		EAtmosphereColourBy m_colour_by = EAtmosphereColourBy::Temperature; // tracer property mapped to the colour ramp
		float m_min_temperature = 280.0f;  // temperature drawn fully blue, K
		float m_max_temperature = 305.0f;  // temperature drawn fully red, K
		float m_min_speed = 0.0f;          // speed drawn at the low end of the speed ramp, m/s
		float m_max_speed = 15.0f;         // speed drawn at the high end of the speed ramp, m/s
		float m_particle_size = 10.0f;     // tracer point-sprite size passed to view3d (screen-space sprites currently draw at half this many pixels)
		int m_grid_line_limit = 48;        // maximum lattice lines per axis on the floor and lid
		bool m_show_grid = true;           // draw the domain box and floor/lid lattices
		bool m_show_particles = true;      // draw tracer particles
		bool m_show_heat_sources = true;   // draw heat-source wire spheres
		bool m_show_obstacles = true;      // draw solid cylinders
	};

	// A vertical solid cylinder from the atmosphere floor to the lid.
	struct AtmosphereCylinderDesc
	{
		v2 m_centre = v2::Zero(); // world XY of the axis
		float m_radius = 1.0f;    // m
	};

	// Parsed GPU atmosphere solver and visualisation block.
	struct AtmosphereDesc
	{
		game_systems::atmosphere::AtmosphereConfig m_config;                        // grid, boundaries, and reference temperature profile
		std::vector<game_systems::atmosphere::AtmosphereHeatSource> m_heat_sources; // static heat sources
		std::vector<game_systems::atmosphere::AtmosphereOutsideAir> m_outside_air;  // static outside air for every column, in AtmosphereGrid::BuildOutsideAir order
		std::vector<AtmosphereCylinderDesc> m_cylinders;                       // solid obstacles, already applied to the grid floor heights
		bool m_terrain_floor = false;                                          // true when the grid floor follows the scene terrain (and water surface)
		game_systems::atmosphere::AtmosphereTracerConfig m_tracers;                 // flow-visualisation particles
		float m_step_rate = 15.0f;                                             // climate steps per simulated second, Hz
		AtmosphereVisualDesc m_visual;                                     // display options
	};

	// Parsed scene description
	struct SceneDesc
	{
		std::filesystem::path filepath;
		std::string description;
		std::optional<SceneMetadata> metadata;

		// Gravity acceleration vector (direction and magnitude)
		v4 gravity = Zero<v4>();

		// Material properties (applied to material slot 0)
		float elasticity = 1.0f;
		float friction = 0.0f;
		float rolling_resistance = 0.0f;
		float spin_resistance = 0.0f;

		// Seed for generated scene content
		unsigned int seed = 0x5C3E2026u;

		// Physics settings
		int physics_substeps = 1;
		int physics_solver_iterations = physics::EngineConfig{}.solver_iterations;
		int physics_fused_colour_sweep_limit = physics::EngineConfig{}.fused_colour_sweep_limit;
		int physics_position_iterations = physics::EngineConfig{}.push_out_iterations;
		float physics_broadphase_aabb_margin = physics::EngineConfig{}.broadphase_aabb_margin;
		float physics_contact_sort_propagation_scale = physics::EngineConfig{}.contact_sort_propagation_scale;
		int physics_contact_sort_shock_iterations = physics::EngineConfig{}.contact_sort_shock_iterations;
		float physics_contact_slop_scale = physics::EngineConfig{}.contact_slop_scale;
		float physics_support_contact_slop_scale = physics::EngineConfig{}.support_contact_slop_scale;
		float physics_warm_start_scale = physics::EngineConfig{}.warm_start_scale;
		int physics_max_collision_pairs = physics::EngineConfig{}.max_collision_pairs;
		float physics_sleep_velocity_threshold_lin = physics::EngineConfig{}.sleep_velocity_threshold_lin;
		float physics_sleep_velocity_threshold_ang = physics::EngineConfig{}.sleep_velocity_threshold_ang;
		float physics_sleep_delay_s = physics::EngineConfig{}.sleep_delay_s;
		int physics_selective_refresh_passes = physics::EngineConfig{}.selective_refresh_passes;
		int physics_selective_refresh_max_pairs = physics::EngineConfig{}.selective_refresh_max_pairs;
		int physics_selective_refresh_body_limit = physics::EngineConfig{}.selective_refresh_body_limit;
		int physics_selective_refresh_contact_limit = physics::EngineConfig{}.selective_refresh_contact_limit;
		int physics_selective_refresh_solver_iterations = physics::EngineConfig{}.selective_refresh_solver_iterations;
		int physics_selective_refresh_position_iterations = physics::EngineConfig{}.selective_refresh_position_iterations;
		float physics_selective_refresh_bias_scale = physics::EngineConfig{}.selective_refresh_bias_scale;
		float physics_selective_refresh_restitution_scale = physics::EngineConfig{}.selective_refresh_restitution_scale;
		int physics_selective_refresh_adaptive_body_limit = physics::EngineConfig{}.selective_refresh_adaptive_body_limit;
		int physics_selective_refresh_adaptive_solver_iterations = physics::EngineConfig{}.selective_refresh_adaptive_solver_iterations;
		bool physics_selective_refresh_support_only = physics::EngineConfig{}.selective_refresh_support_only;
		bool physics_selective_refresh_resolve_support_only = physics::EngineConfig{}.selective_refresh_resolve_support_only;
		float physics_selective_refresh_depth_slop = physics::EngineConfig{}.selective_refresh_depth_slop;
		float physics_selective_refresh_support_depth_slop = physics::EngineConfig{}.selective_refresh_support_depth_slop;
		float physics_selective_refresh_closing_speed_slop = physics::EngineConfig{}.selective_refresh_closing_speed_slop;
		float physics_selective_refresh_support_alignment = physics::EngineConfig{}.selective_refresh_support_alignment;
		float physics_selective_refresh_aabb_margin = physics::EngineConfig{}.selective_refresh_aabb_margin;

		// Camera settings
		std::optional<CameraDesc> camera;

		// Ground plane
		std::optional<GroundPlaneDesc> ground;

		// Terrain preview
		std::optional<TerrainDesc> terrain;

		// Water surface
		std::optional<WaterDesc> water;

		// Atmosphere solver and tracer visualisation
		std::optional<AtmosphereDesc> atmosphere;

		// Bodies in the scene
		std::vector<BodyDesc> bodies;

		// Pairs of rigid bodies, by name, that never make contacts with each other.
		std::vector<std::pair<std::string, std::string>> collision_ignore_pairs;
		// Reduced-coordinate trees and persistent constraints in the scene
		std::vector<ArticulationDesc> articulations;
		std::vector<ConstraintDesc> constraints;

		// Explicit conventional-model authoring; never changes the meaning of 'articulations'.
		std::vector<RigidRagdollDesc> rigid_ragdolls;
	};

	// Read a 3-element JSON array as a position vector (w=1) or direction vector (w=0).
	v4 ReadVec3(pr::json::Value const& arr, float w);

	// Parse a single body definition from a JSON object
	BodyDesc ReadBody(pr::json::Value const& body_json);

	// Parse a scene description from a JSON file
	SceneDesc LoadFromFile(std::filesystem::path const& filepath);

	// Read only the inexpensive menu metadata from a JSON scene file.
	std::optional<SceneMetadata> LoadMetadataFromFile(std::filesystem::path const& filepath);
}
