"""Tests for 'physics_desc.py', which describes collision proxies and exclusion volumes for export. Run with 'python -m pytest'."""

import importlib.util
import json
from pathlib import Path
from types import SimpleNamespace

import pytest

# The add-on's folder name is not a valid package name, and its package imports Blender, so the module is loaded from its file
_PATH = Path(__file__).resolve().parents[1] / "rylogic-physics" / "physics_desc.py"
_SPEC = importlib.util.spec_from_file_location("physics_desc", _PATH)
physics_desc = importlib.util.module_from_spec(_SPEC)
_SPEC.loader.exec_module(physics_desc)

_MATERIALS = {"wood": {"density_kg_per_cubic_metre": 600.0, "friction": 0.5, "restitution": 0.2}}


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
		self.matrix_world = SimpleNamespace(decompose=lambda: (location, SimpleNamespace(w=1.0, x=0.0, y=0.0, z=0.0), (1.0, 1.0, 1.0)))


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
