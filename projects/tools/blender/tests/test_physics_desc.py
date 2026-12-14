"""Tests for 'physics_desc.py', which describes collision proxies and exclusion volumes for export. Run with 'python -m pytest'."""

import importlib.util
import json
import math
from pathlib import Path
from types import SimpleNamespace

import pytest

# The add-on's folder name is not a valid package name, and its package imports Blender, so the module is loaded from its file
_PATH = Path(__file__).resolve().parents[1] / "rylogic-physics" / "physics_desc.py"
_SPEC = importlib.util.spec_from_file_location("physics_desc", _PATH)
physics_desc = importlib.util.module_from_spec(_SPEC)
_SPEC.loader.exec_module(physics_desc)

_MATERIALS = {"wood": {"density_kg_per_cubic_metre": 600.0, "friction": 0.5, "restitution": 0.2}}


class _IdentityMatrix:
	"""An identity transform for Blender-independent geometry tests."""

	def __matmul__(self, value):
		"""Leave a vector or another identity matrix unchanged."""
		return value

	def __getitem__(self, row):
		"""A row of the identity matrix."""
		# Primitive shear validation reads the residual linear transform by element
		return [1.0 if column == row else 0.0 for column in range(3)]

	def transposed(self):
		"""The transpose of the identity is unchanged."""
		return self


class _Object(dict):
	"""A stand-in for a Blender mesh object: custom properties are dictionary items, and the transform has no rotation or scale."""

	def __init__(self, name, shape, dimensions, location=(0.0, 0.0, 0.0), vertices=(), properties=None):
		# Centre the bounds on the origin, as a primitive shape requires
		super().__init__(properties or {})
		half = [value / 2.0 for value in dimensions]
		self.name = name
		self.type = "MESH"
		self.modifiers = []
		self.rigid_body = SimpleNamespace(collision_shape=shape)
		self.dimensions = list(dimensions)
		self.bound_box = [(sx * half[0], sy * half[1], sz * half[2]) for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]
		self.data = SimpleNamespace(vertices=[SimpleNamespace(co=vertex) for vertex in vertices])
		matrix = _IdentityMatrix()
		rotation = SimpleNamespace(w=1.0, x=0.0, y=0.0, z=0.0, to_matrix=lambda: matrix)
		self.matrix_world = SimpleNamespace(decompose=lambda: (location, rotation, (1.0, 1.0, 1.0)), to_3x3=lambda: matrix)


def _Tetrahedron():
	"""The vertices of a hull with four distinct points."""
	return [(0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)]


def test_find_materials_file_takes_the_nearest_table(tmp_path):
	# A table in a nearer folder overrides one further up the tree
	nested = tmp_path / "models" / "chair"
	nested.mkdir(parents=True)
	(tmp_path / physics_desc.MATERIALS_FILE_NAME).write_text("{}")
	assert physics_desc.FindMaterialsFile(nested) == tmp_path / physics_desc.MATERIALS_FILE_NAME
	(nested.parent / physics_desc.MATERIALS_FILE_NAME).write_text("{}")
	assert physics_desc.FindMaterialsFile(nested) == nested.parent / physics_desc.MATERIALS_FILE_NAME


def test_load_physics_materials_rejects_invalid_materials(tmp_path):
	# A valid table loads, and a restitution above one is refused
	path = tmp_path / physics_desc.MATERIALS_FILE_NAME
	path.write_text(json.dumps({"schema_version": 1, "materials": _MATERIALS}))
	assert physics_desc.LoadPhysicsMaterials(path) == _MATERIALS
	path.write_text(json.dumps({"schema_version": 1, "materials": {"rubber": {"density_kg_per_cubic_metre": 900, "friction": 1, "restitution": 1.5}}}))
	with pytest.raises(ValueError, match="restitution"):
		physics_desc.LoadPhysicsMaterials(path)


def test_describe_physics_shape_measures_a_capsule_between_cap_centres():
	# A 0.2 m wide, 1 m tall capsule has a 0.1 m radius and 0.8 m between its cap centres
	obj = _Object("COL_Body", "CAPSULE", (0.2, 0.2, 1.0), location=(1.0, 2.0, 3.0), properties={"physics_material": "wood"})
	shape = physics_desc.DescribePhysicsShape(obj, _MATERIALS)
	assert (shape["kind"], shape["radius"], shape["length"], shape["position"]) == ("capsule", 0.1, 0.8, [1.0, 2.0, 3.0])
	assert shape["material"]["name"] == "wood"


def test_describe_physics_shape_rejects_an_unknown_material():
	# Every collider must name a material in the table
	obj = _Object("COL_Body", "BOX", (1.0, 1.0, 1.0), properties={"physics_material": "steel"})
	with pytest.raises(ValueError, match="unknown physics material"):
		physics_desc.DescribePhysicsShape(obj, _MATERIALS)


def test_describe_exclusion_volume_limits_hull_points():
	# A hull with more points than the caller allows is refused
	obj = _Object("EXC_Hole", "CONVEX_HULL", (1.0, 1.0, 1.0), vertices=_Tetrahedron(), properties={"exclude": "both"})
	assert physics_desc.DescribeExclusionVolume(obj)["exclude"] == "both"
	with pytest.raises(ValueError, match="hull points"):
		physics_desc.DescribeExclusionVolume(obj, max_hull_points=3)


@pytest.mark.parametrize("point_count", [255, 256])
def test_collider_hull_point_limit_is_separate_from_exclusions(point_count):
	"""Collider hulls must meet the native input limit without restricting exclusion hulls to that smaller limit."""
	# Interior points still count towards the native builder's input limit
	vertices = _Tetrahedron() + [(index / 1000.0, 0.1, 0.1) for index in range(point_count - 4)]
	obj = _Object("COL_Body", "CONVEX_HULL", (1, 1, 1), vertices=vertices, properties={"physics_material": "wood"})
	if point_count == 255:
		assert len(physics_desc.DescribePhysicsShape(obj, _MATERIALS)["points"]) == point_count
	else:
		with pytest.raises(ValueError, match="at most 255"):
			physics_desc.DescribePhysicsShape(obj, _MATERIALS)

	# Exclusion volumes retain their own larger input domain
	obj.name = "EXC_Hole"
	del obj["physics_material"]
	obj["exclude"] = "both"
	assert len(physics_desc.DescribeExclusionVolume(obj)["points"]) == point_count


@pytest.mark.parametrize("vertices", [
	[(0, 0, 0), (1, 0, 0), (0, 1, 0), (1, 1, 0)],
	[(0, 0, 0), (1, 0, 1), (0, 1, 1), (1, 1, 2)],
	[(0, 0, 0), (1, 1, 1), (2, 2, 2), (3, 3, 3)],
	[(0, 0, 0), (1, 0, 0), (0, 1, 0), (1, 1, 0.0000001)],
])
def test_describe_exclusion_hull_rejects_points_without_rounded_volume(vertices):
	# Four distinct points need not span a volume, and export rounding can flatten an otherwise nonzero tetrahedron
	obj = _Object("EXC_Hole", "CONVEX_HULL", (1, 1, 1), vertices=vertices, properties={"exclude": "both"})
	with pytest.raises(ValueError, match="span a volume"):
		physics_desc.DescribeExclusionVolume(obj)


@pytest.mark.parametrize("vertices", [
	[(0, 0, 0), (1, 0, 0), (0, 1, 0), (1, 1, 0)],
	[(0, 0, 0), (1, 1, 1), (2, 2, 2), (3, 3, 3)],
	[(0, 0, 0), (1, 0, 0), (0, 1, 0), (1, 1, 0.0000001)],
	[(0, 0, 0), (1, 0, 0), (0, 1, 0), (1, 1, 0.000001)],
	[(1000, 0, 0), (1001, 0, 0), (1000, 1, 0), (1001, 1, 0.001)],
	[(0, 0, 971.000061), (1, 0, 971.000061), (0, 1, 971.000061), (0, 0, 971.001221)],
])
def test_collider_hull_rejects_degenerate_volume_at_native_tolerance(vertices):
	"""Collider validation must reject flat hulls using the native builder's uncentred coordinate tolerance."""
	# Rounding and the native float tolerance can flatten an otherwise nonzero tetrahedron
	obj = _Object("COL_Body", "CONVEX_HULL", (1, 1, 1), vertices=vertices, properties={"physics_material": "wood"})
	with pytest.raises(ValueError, match="span a volume"):
		physics_desc.DescribePhysicsShape(obj, _MATERIALS)


@pytest.mark.parametrize("vertices", [_Tetrahedron(), _Tetrahedron() + [(0.1, 0.1, 0.1)], [(0, 0, 0), (1, 0, 1), (0.5, 0.0001, 0.5), (0.5, 0, 0.5001)]])
def test_collider_hull_accepts_volume(vertices):
	"""A volume-spanning seed must remain valid in the presence of interior points."""
	# The collider check needs only a volume seed, not exclusion face-plane validation
	obj = _Object("COL_Body", "CONVEX_HULL", (1, 1, 1), vertices=vertices, properties={"physics_material": "wood"})
	assert physics_desc.DescribePhysicsShape(obj, _MATERIALS)["kind"] == "convex_hull"

	# Exclusion construction shares the seed but keeps its own centred geometry and face-plane check
	obj.name = "EXC_Hole"
	del obj["physics_material"]
	obj["exclude"] = "both"
	assert physics_desc.DescribeExclusionVolume(obj)["kind"] == "convex_hull"


@pytest.mark.parametrize(("vertices", "plane_count"), [
	(_Tetrahedron(), 4),
	([(x, y, z) for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)] + [(0, 0, 0), (1, 0, 0), (-1, 0, 0)], 6),
])
def test_describe_exclusion_hull_accepts_volume_and_merges_face_triangles(vertices, plane_count, monkeypatch):
	# Interior points and coplanar face points must not turn a six-plane cube into many distinct planes
	monkeypatch.setattr(physics_desc, "EXCLUSION_MAX_HULL_PLANES", plane_count)
	obj = _Object("EXC_Hole", "CONVEX_HULL", (2, 2, 2), vertices=vertices, properties={"exclude": "both"})
	assert physics_desc.DescribeExclusionVolume(obj)["kind"] == "convex_hull"


def _Icosphere():
	"""A once-subdivided icosahedron: 42 unit-sphere vertices with 80 distinct triangular face planes."""
	# Add each icosahedron edge midpoint once, normalising it onto the sphere
	phi = (1.0 + 5.0**0.5) / 2.0
	points = [(0.0, a, b * phi) for a in (-1, 1) for b in (-1, 1)]
	points += [(a, b * phi, 0.0) for a in (-1, 1) for b in (-1, 1)]
	points += [(b * phi, 0.0, a) for a in (-1, 1) for b in (-1, 1)]
	vertices = [tuple(value / (1.0 + phi**2)**0.5 for value in point) for point in points]
	for a in range(12):
		for b in range(a + 1, 12):
			if sum((points[a][axis] - points[b][axis])**2 for axis in range(3)) < 4.000001:
				midpoint = tuple(vertices[a][axis] + vertices[b][axis] for axis in range(3))
				length = sum(value**2 for value in midpoint)**0.5
				vertices.append(tuple(value / length for value in midpoint))
	return vertices


def test_describe_exclusion_hull_rejects_too_many_distinct_face_planes():
	# This valid three-dimensional hull is below the point limit but exceeds the runtime's 64-plane limit
	vertices = _Icosphere()
	assert len(vertices) == 42
	obj = _Object("EXC_Hole", "CONVEX_HULL", (2, 2, 2), vertices=vertices, properties={"exclude": "both"})
	with pytest.raises(ValueError, match="more than 64 face planes"):
		physics_desc.DescribeExclusionVolume(obj)


def test_collider_hull_does_not_apply_exclusion_plane_limit():
	"""A collider may have more distinct face planes than an exclusion hull."""
	# This valid 80-plane hull stays within the collider's native input-point limit
	obj = _Object("COL_Body", "CONVEX_HULL", (2, 2, 2), vertices=_Icosphere(), properties={"physics_material": "wood"})
	assert len(physics_desc.DescribePhysicsShape(obj, _MATERIALS)["points"]) == 42

	# The shared seed must not bypass the exclusion-only face-plane limit
	obj.name = "EXC_Hole"
	del obj["physics_material"]
	obj["exclude"] = "both"
	with pytest.raises(ValueError, match="more than 64 face planes"):
		physics_desc.DescribeExclusionVolume(obj)


@pytest.mark.parametrize("ring_points", [32, 33])
def test_describe_exclusion_hull_enforces_exact_plane_limit(ring_points):
	# A bipyramid has two distinct triangular planes per ring vertex, placing these cases exactly on either side of the limit
	vertices = [(math.cos(2.0 * math.pi * index / ring_points), math.sin(2.0 * math.pi * index / ring_points), 0.0) for index in range(ring_points)]
	vertices += [(0.0, 0.0, -1.0), (0.0, 0.0, 1.0)]
	obj = _Object("EXC_Hole", "CONVEX_HULL", (2, 2, 2), vertices=vertices, properties={"exclude": "both"})
	if ring_points == 32:
		assert physics_desc.DescribeExclusionVolume(obj)["kind"] == "convex_hull"
	else:
		with pytest.raises(ValueError, match="more than 64 face planes"):
			physics_desc.DescribeExclusionVolume(obj)


def test_describe_exclusion_volume_rejects_a_cylinder():
	# There is no runtime cylinder exclusion shape
	obj = _Object("EXC_Hole", "CYLINDER", (1.0, 1.0, 1.0), properties={"exclude": "terrain"})
	with pytest.raises(ValueError, match="cylinder"):
		physics_desc.DescribeExclusionVolume(obj)


@pytest.mark.parametrize(("shape", "dimensions"), [
	("BOX", (2.0, 2.0, 0.0)),
	("BOX", (1.0, 1.0, 0.0000001)),
	("SPHERE", (0.0000001, 0.0000001, 0.0000001)),
	("CAPSULE", (0.0000001, 0.0000001, 1.0)),
	("CYLINDER", (1.0, 1.0, 0.0000001)),
	("SPHERE", (float("inf"), 1.0, 1.0)),
	("CAPSULE", (1.0, 1.0, float("nan"))),
])
def test_describe_shape_rejects_invalid_rounded_primitive_sizes(shape, dimensions):
	# Export validation must reject the final parameters, including zero introduced by rounding
	obj = _Object("COL_Body", shape, dimensions, properties={"physics_material": "wood"})
	obj.bound_box = [(0.0, 0.0, 0.0)] * 8
	with pytest.raises(ValueError, match="finite"):
		physics_desc.DescribePhysicsShape(obj, _MATERIALS)


def test_describe_exclusion_accepts_zero_capsule_length_but_rejects_flat_box():
	# Coincident cap centres form a valid sphere, whereas a box needs three positive extents
	capsule = _Object("EXC_Hole", "CAPSULE", (2.0, 2.0, 2.0), properties={"exclude": "both"})
	assert physics_desc.DescribeExclusionVolume(capsule)["length"] == 0.0
	box = _Object("EXC_Hole", "BOX", (2.0, 2.0, 0.0), properties={"exclude": "both"})
	with pytest.raises(ValueError, match="positive"):
		physics_desc.DescribeExclusionVolume(box)


def test_describe_shell_thickness_converts_millimetres_and_rejects_zero():
	# No property means a solid body, and a zero thickness is an error rather than a solid body
	assert physics_desc.DescribeShellThickness(_Object("Physics", "BOX", (1, 1, 1))) is None
	assert physics_desc.DescribeShellThickness(_Object("Physics", "BOX", (1, 1, 1), properties={"shell_thickness_mm": 2.5})) == 0.0025
	with pytest.raises(ValueError, match="positive"):
		physics_desc.DescribeShellThickness(_Object("Physics", "BOX", (1, 1, 1), properties={"shell_thickness_mm": 0}))
