"""Describe Blender physics objects as runtime physics shapes, and load the physics material table that they name.

This module owns the authoring conventions for Rylogic physics in Blender:
	- A collision proxy is a mesh named 'COL_*' with Rigid Body settings, whose collision shape (sphere, box, capsule, cylinder or convex hull) gives
	  the runtime shape, and whose 'physics_material' custom property names a material in the physics material table.
	- A ragdoll capsule is a mesh named 'RAG_*', described like a collision proxy. The procedural animation add-on generates these.
	- An exclusion volume is a mesh named 'EXC_*' with Rigid Body settings for its shape and an 'exclude' custom property of 'terrain', 'water' or
	  'both'. It removes those surfaces inside it and is never a collider, so it has no material. Cylinders are not exclusion shapes.
	- Primitive shapes are centred on the object's origin. A capsule or cylinder lies along its local Z axis. Hull points bake the world linear
	  transform into the exported rotation frame, including scale and parent-induced shear. Primitive sizes cannot represent shear, so a sheared
	  primitive is rejected and must become a convex hull. Objects must have no modifiers.
	- Mass comes from each shape's volume and its material's density, not from Blender's Rigid Body mass. A 'shell_thickness_mm' custom property on
	  the collection that holds a body's shapes makes the body a shell: its mass lies in a skin of that thickness over the shapes.

The physics material table is a JSON file named 'physics-materials.json':
	{"schema_version": 1, "materials": {"<name>": {"density_kg_per_cubic_metre": 1000, "friction": 0.5, "restitution": 0.2}, ...}}
A project puts it in a folder above its '.blend' files, and tools find it with 'FindMaterialsFile'.

The module does not import Blender, so it can be used by exporters, by the panel, and by tests with stand-in objects.
"""

import json
import math
import struct
from pathlib import Path
from typing import Any

# The name prefixes that give a mesh object a physics role
COLLISION_PREFIX = "COL_"
RAGDOLL_PREFIX = "RAG_"
EXCLUSION_PREFIX = "EXC_"

# The Blender Rigid Body collision shapes that map onto runtime shapes
PHYSICS_SHAPE_KINDS = {
	"SPHERE": "sphere",
	"BOX": "box",
	"CAPSULE": "capsule",
	"CYLINDER": "cylinder",
	"CONVEX_HULL": "convex_hull",
}

# The values of an exclusion volume's 'exclude' property
EXCLUSION_TARGETS = ("terrain", "water", "both")

# The most points an exclusion convex hull may have (see 'pr::geometry::ExclusionSet::MaxHullPoints')
EXCLUSION_MAX_HULL_POINTS = 1024

# BuildPolytopeFromPoints accepts at most 255 input points for its uint8_t vertex indices
COLLIDER_MAX_HULL_POINTS = 255

# The distinct supporting-plane limit of 'pr::geometry::ExclusionSet::MaxHullPlanes'
EXCLUSION_MAX_HULL_PLANES = 64

# The file name of the physics material table
MATERIALS_FILE_NAME = "physics-materials.json"

# The custom property that names a physics material
MATERIAL_PROPERTY = "physics_material"

# The custom property that names an exclusion volume's targets
EXCLUDE_PROPERTY = "exclude"

# The custom property of a physics collection that makes its body a shell of the given thickness, in millimetres
SHELL_THICKNESS_PROPERTY = "shell_thickness_mm"


def FindMaterialsFile(start: Path) -> Path | None:
	"""The nearest 'physics-materials.json' in 'start' or one of its parent folders, or None when there is none."""
	# The nearest table wins, so a project can override a shared table for one part of its tree
	for folder in (start, *start.parents):
		path = folder / MATERIALS_FILE_NAME
		if path.is_file():
			return path
	return None


def LoadPhysicsMaterials(materials_path: Path) -> dict[str, dict[str, float]]:
	"""Load the physics material table, keyed by material name. Raises ValueError for an unsupported schema or an invalid material."""
	# Each material must be complete and physically meaningful so that every described shape receives usable properties
	table = json.loads(materials_path.read_text(encoding="utf-8"))
	if table.get("schema_version") != 1:
		raise ValueError(f"Unsupported physics material schema: {table.get('schema_version')!r}")
	materials: dict[str, dict[str, float]] = {}
	for name, entry in table["materials"].items():
		density = float(entry["density_kg_per_cubic_metre"])
		friction = float(entry["friction"])
		restitution = float(entry["restitution"])
		if not (math.isfinite(density) and density > 0.0):
			raise ValueError(f"Physics material '{name}' must have a positive density.")
		if not (math.isfinite(friction) and friction >= 0.0):
			raise ValueError(f"Physics material '{name}' must have a non-negative friction.")
		if not (math.isfinite(restitution) and 0.0 <= restitution <= 1.0):
			raise ValueError(f"Physics material '{name}' must have a restitution in [0, 1].")
		materials[name] = {
			"density_kg_per_cubic_metre": density,
			"friction": friction,
			"restitution": restitution,
		}
	return materials


def RoundedVector(values: Any) -> list[float]:
	"""Round vector components to 6 decimal places, so that float noise from Blender does not change the described values."""
	# Adding 0.0 turns a rounded negative zero into positive zero, so both signs produce the same document
	return [round(float(value), 6) + 0.0 for value in values]


def DescribePhysicsShape(obj: Any, materials: dict[str, dict[str, float]], prefix: str = COLLISION_PREFIX) -> dict[str, Any]:
	"""Describe a collision proxy (or, with 'prefix', a ragdoll capsule) as a runtime shape, its placement in world space and its physics material.

	Raises ValueError when the object breaks the authoring conventions.
	"""
	# Only meshes with Blender Rigid Body settings can describe a shape, and modifiers would make the dimensions disagree with the stored mesh
	if obj.type != "MESH" or not obj.name.startswith(prefix):
		raise ValueError(f"Physics object '{obj.name}' must be a mesh named '{prefix}*'.")
	if obj.rigid_body is None:
		raise ValueError(f"Physics object '{obj.name}' has no Rigid Body settings.")
	if len(obj.modifiers) != 0:
		raise ValueError(f"Physics object '{obj.name}' has modifiers; apply them before export.")

	# The named material supplies the density, friction and restitution; Blender's Rigid Body mass and surface settings are not used
	material_name = obj.get(MATERIAL_PROPERTY)
	if not isinstance(material_name, str) or not material_name:
		raise ValueError(f"Physics object '{obj.name}' must have a string '{MATERIAL_PROPERTY}' property.")
	material = materials.get(material_name)
	if material is None:
		raise ValueError(f"Physics object '{obj.name}' names unknown physics material '{material_name}'.")

	# Collider hulls must meet the native builder's input limit and span a volume, independently of exclusion-only limits
	shape = DescribeShapeGeometry(obj)
	if shape["kind"] == "convex_hull":
		if len(shape["points"]) > COLLIDER_MAX_HULL_POINTS:
			raise ValueError(f"Physics object '{obj.name}' has {len(shape['points'])} hull points; at most {COLLIDER_MAX_HULL_POINTS} are allowed.")
		# The native builder receives float32 coordinates, so check the seed with the same rounded values
		_HullSeed([struct.unpack("3f", struct.pack("3f", *point)) for point in shape["points"]], f"Physics object '{obj.name}' hull points do not span a volume.")
	shape["material"] = {
		"name": material_name,
		"density_kg_per_cubic_metre": round(material["density_kg_per_cubic_metre"], 6),
		"friction": round(material["friction"], 6),
		"restitution": round(material["restitution"], 6),
	}
	return shape


def DescribeExclusionVolume(obj: Any, max_hull_points: int = EXCLUSION_MAX_HULL_POINTS) -> dict[str, Any]:
	"""Describe an exclusion volume: a shape, its placement in world space, and the surfaces it removes ('terrain', 'water' or 'both').

	A hull must span a volume, have at most 'max_hull_points' points and meet the runtime's distinct-plane limit.
	Raises ValueError when the object breaks the authoring conventions.
	"""
	# Only meshes with Blender Rigid Body settings can describe a shape, and modifiers would make the dimensions disagree with the stored mesh
	if obj.type != "MESH" or not obj.name.startswith(EXCLUSION_PREFIX):
		raise ValueError(f"Exclusion object '{obj.name}' must be a mesh named '{EXCLUSION_PREFIX}*'.")
	if obj.rigid_body is None:
		raise ValueError(f"Exclusion object '{obj.name}' has no Rigid Body settings; they choose its shape.")
	if len(obj.modifiers) != 0:
		raise ValueError(f"Exclusion object '{obj.name}' has modifiers; apply them before export.")

	# A material would suggest the volume collides, which it never does
	if MATERIAL_PROPERTY in obj.keys():
		raise ValueError(f"Exclusion object '{obj.name}' has a '{MATERIAL_PROPERTY}' property; exclusion volumes are not colliders.")
	target = obj.get(EXCLUDE_PROPERTY)
	if target not in EXCLUSION_TARGETS:
		raise ValueError(f"Exclusion object '{obj.name}' must have an '{EXCLUDE_PROPERTY}' property of {', '.join(repr(value) for value in EXCLUSION_TARGETS)}.")

	# There is no cylinder exclusion shape, so a cylinder volume must be authored as a convex hull instead
	volume = DescribeShapeGeometry(obj)
	if volume["kind"] == "cylinder":
		raise ValueError(f"Exclusion object '{obj.name}' is a cylinder; exclusion volumes may be a sphere, box, capsule or convex hull.")
	if volume["kind"] == "convex_hull":
		if len(volume["points"]) > max_hull_points:
			raise ValueError(f"Exclusion object '{obj.name}' has {len(volume['points'])} hull points; at most {max_hull_points} are allowed.")
		ValidateExclusionHull(volume["points"], obj.name)
	volume["exclude"] = target
	return volume


# These small vector operations keep export validation independent of Blender and external geometry packages
def _Subtract(a, b):
	"""The displacement from b to a for three-dimensional coordinates."""
	return tuple(a[axis] - b[axis] for axis in range(3))


def _Dot(a, b):
	"""The scalar product of two three-dimensional vectors."""
	return sum(a[axis] * b[axis] for axis in range(3))


def _Cross(a, b):
	"""The normal perpendicular to two three-dimensional vectors."""
	return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def _HullSeed(vertices, no_volume):
	"""Find four volume-spanning vertex indices and the native hull tolerance, or raise ValueError with 'no_volume'."""
	# Match ConvexHull's tolerance in the coordinates its caller supplies; only exclusion hulls are centred before construction
	epsilon = 10.0 * 2.0**-23 * sum(max(abs(point[axis]) for point in vertices) for axis in range(3))
	a = min(range(len(vertices)), key=lambda index: vertices[index][2])
	b = max(range(len(vertices)), key=lambda index: vertices[index][2])
	if vertices[b][2] - vertices[a][2] <= epsilon:
		raise ValueError(no_volume)
	axis = _Subtract(vertices[b], vertices[a])
	c = max(range(len(vertices)), key=lambda index: _Dot(_Cross(axis, _Subtract(vertices[index], vertices[a])), _Cross(axis, _Subtract(vertices[index], vertices[a]))))
	normal = _Cross(axis, _Subtract(vertices[c], vertices[a]))
	if _Dot(normal, normal) <= epsilon**2 * _Dot(axis, axis):
		raise ValueError(no_volume)
	d = max(range(len(vertices)), key=lambda index: abs(_Dot(normal, _Subtract(vertices[index], vertices[a]))))
	if abs(_Dot(normal, _Subtract(vertices[d], vertices[a]))) <= epsilon * math.sqrt(_Dot(normal, normal)):
		raise ValueError(no_volume)
	return (a, b, c, d), epsilon


def ValidateExclusionHull(points: list[list[float]], name: str) -> None:
	"""Check that at least four distinct rounded hull points span a volume with at most 64 distinct face planes."""
	# Match the runtime's coordinate domain and centre its points before constructing the hull
	if any(not math.isfinite(value) or abs(value) > 1e7 for point in points for value in point):
		raise ValueError(f"Exclusion object '{name}' hull points must be finite and within the runtime coordinate range.")
	centre = tuple(sum(point[axis] for point in points) / len(points) for axis in range(3))
	vertices = [_Subtract(point, centre) for point in points]
	no_volume = f"Exclusion object '{name}' hull points do not span a volume."
	seed, epsilon = _HullSeed(vertices, no_volume)
	a, b, c, d = seed
	interior = tuple(sum(vertices[index][axis] for index in seed) / 4.0 for axis in range(3))

	# A fixed interior point gives every face an outward unit normal throughout incremental hull growth
	def Face(a, b, c):
		"""A triangular face and its outward supporting plane in centred coordinates."""
		normal = _Cross(_Subtract(vertices[b], vertices[a]), _Subtract(vertices[c], vertices[a]))
		length = math.sqrt(_Dot(normal, normal))
		normal = tuple(value / length for value in normal)
		if _Dot(normal, _Subtract(interior, vertices[a])) > 0.0:
			b, c = c, b
			normal = tuple(-value for value in normal)
		return (a, b, c, normal, _Dot(normal, vertices[a]))

	faces = [Face(a, b, c), Face(a, b, d), Face(a, c, d), Face(b, c, d)]
	for index, vertex in enumerate(vertices):
		# Interior points change no faces; an exterior point replaces visible faces with a fan over their boundary
		if index in seed:
			continue
		visible = [face for face in faces if _Dot(face[3], vertex) - face[4] > epsilon]
		if not visible:
			continue
		edges = set()
		for i, j, k, _, _ in visible:
			for edge in ((i, j), (j, k), (k, i)):
				reverse = (edge[1], edge[0])
				if reverse in edges:
					edges.remove(reverse)
				else:
					edges.add(edge)
		visible_set = set(visible)
		faces = [face for face in faces if face not in visible_set]
		faces.extend(Face(i, j, index) for i, j in sorted(edges))

	# Like AddHullPlanes, compute planes from the original points, push each out to include every point, and merge coplanar triangles
	tolerance = 1e-9 * max(1.0, max(abs(value) for point in points for value in point))
	planes = []
	for a, b, c, _, _ in faces:
		normal = _Cross(_Subtract(points[b], points[a]), _Subtract(points[c], points[a]))
		length = math.sqrt(_Dot(normal, normal))
		normal = tuple(value / length for value in normal)
		if _Dot(normal, _Subtract(points[a], centre)) < 0.0:
			normal = tuple(-value for value in normal)
		distance = max(_Dot(normal, point) for point in points)
		if any(_Dot(previous, normal) > 1.0 - 1e-9 and abs(offset - distance) <= tolerance for previous, offset in planes):
			continue
		planes.append((normal, distance))
		if len(planes) > EXCLUSION_MAX_HULL_PLANES:
			raise ValueError(f"Exclusion object '{name}' hull has more than {EXCLUSION_MAX_HULL_PLANES} face planes.")
	if len(planes) < 4:
		raise ValueError(no_volume)


def DescribeShellThickness(collection: Any) -> float | None:
	"""The shell thickness, in metres, that a physics collection's 'shell_thickness_mm' property gives its body, or None for a solid body.

	A shell body places its mass in a skin of this thickness over its shapes, so its mass and inertia come from surface area rather than volume.
	Raises ValueError when the property is not a positive number.
	"""
	# A missing property means a solid body; a zero or negative thickness is an authoring error rather than a request for a solid body
	if SHELL_THICKNESS_PROPERTY not in collection.keys():
		return None
	thickness_mm = collection[SHELL_THICKNESS_PROPERTY]
	if isinstance(thickness_mm, bool) or not isinstance(thickness_mm, (int, float)) or not (math.isfinite(thickness_mm) and thickness_mm > 0.0):
		raise ValueError(f"Physics collection '{collection.name}' must have a positive numeric '{SHELL_THICKNESS_PROPERTY}'.")
	return round(float(thickness_mm) / 1000.0, 9)


def DescribeShapeGeometry(obj: Any) -> dict[str, Any]:
	"""Describe the runtime shape of a mesh from its Rigid Body collision shape, with its placement in world space and its size parameters.

	Raises ValueError for an unsupported shape, an off-centre or sheared primitive, invalid rounded sizes, a capsule shorter than its diameter or a hull with fewer than four points.
	"""
	# Only the Rigid Body shapes with a matching runtime shape can be described
	collision_shape = obj.rigid_body.collision_shape
	kind = PHYSICS_SHAPE_KINDS.get(collision_shape)
	if kind is None:
		raise ValueError(f"Physics object '{obj.name}' uses unsupported collision shape '{collision_shape}'.")

	# Primitive shapes are centred on the object origin, so the mesh bounds must be centred there too
	dimensions = obj.dimensions
	if kind != "convex_hull":
		centre = [sum(corner[axis] for corner in obj.bound_box) / 8.0 for axis in range(3)]
		if any(not math.isclose(value, 0.0, abs_tol=1e-5) for value in centre):
			raise ValueError(f"Physics object '{obj.name}' is not centred on its origin.")

	# Placement retains translation and rotation; dimensions or hull points carry the remaining linear transform
	location, rotation, _ = obj.matrix_world.decompose()
	to_shape = rotation.to_matrix().transposed() @ obj.matrix_world.to_3x3()

	# Primitive sizes only stretch a shape along its own axes, so they cannot represent shear, such as a rotated child of a non-uniformly scaled parent.
	# The relative tolerance accepts float error in Blender's transforms but rejects any shear large enough to change the shape.
	if kind != "convex_hull":
		scale = max(abs(to_shape[axis][axis]) for axis in range(3))
		if any(abs(to_shape[row][column]) > 1e-5 * scale for row in range(3) for column in range(3) if row != column):
			raise ValueError(f"Physics object '{obj.name}' has a sheared world transform that a {kind} cannot represent; use a convex hull, or remove the non-uniform parent scale.")

	shape: dict[str, Any] = {
		"name": obj.name,
		"kind": kind,
		"position": RoundedVector(location),
		"rotation": RoundedVector((rotation.w, rotation.x, rotation.y, rotation.z)),
	}

	# Each runtime shape takes its own size parameters
	match kind:
		case "sphere":
			shape["radius"] = round(max(dimensions) / 2.0, 6)
		case "box":
			shape["dimensions"] = RoundedVector(dimensions)
		case "capsule":
			# A capsule's length is the distance between the centres of its end caps
			radius = max(dimensions[0], dimensions[1]) / 2.0
			length = dimensions[2] - 2.0 * radius
			if length < 0.0:
				raise ValueError(f"Physics object '{obj.name}' is a capsule that is shorter than its diameter.")
			shape["radius"] = round(radius, 6)
			shape["length"] = round(length, 6)
		case "cylinder":
			# A cylinder has flat caps; its length is the full distance between them
			shape["radius"] = round(max(dimensions[0], dimensions[1]) / 2.0, 6)
			shape["length"] = round(dimensions[2], 6)
		case "convex_hull":
			# Bake scale and shear into the exported rotation frame so placement reconstructs the full world-space mesh.
			# Duplicate points are removed and the order is fixed, so the description does not depend on the mesh's vertex order
			points = {
				tuple(RoundedVector(to_shape @ vertex.co))
				for vertex in obj.data.vertices
			}
			if len(points) < 4:
				raise ValueError(f"Physics object '{obj.name}' has fewer than four distinct hull points.")
			shape["points"] = [list(point) for point in sorted(points)]
		case _:
			raise ValueError(f"Unhandled physics shape kind '{kind}'.")

	# Validate the exported sizes at the authoring boundary, after rounding can turn small positive dimensions into zero
	match kind:
		case "box":
			sizes = shape["dimensions"]
		case "sphere" | "capsule":
			sizes = [shape["radius"]]
		case "cylinder":
			sizes = [shape["radius"], shape["length"]]
		case "convex_hull":
			return shape
		case _:
			raise ValueError(f"Unhandled physics shape kind '{kind}'.")
	if any(not math.isfinite(value) or value <= 0.0 for value in sizes):
		raise ValueError(f"Physics object '{obj.name}' must have finite positive rounded size parameters.")
	if kind == "capsule" and (not math.isfinite(shape["length"]) or shape["length"] < 0.0):
		raise ValueError(f"Physics object '{obj.name}' must have a finite non-negative rounded capsule length.")
	return shape
