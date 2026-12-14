"""Blender integration regressions. Run with 'blender --background --factory-startup --python-exit-code 1 --python <this file>'."""

import importlib.util
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

if __name__ == "__main__":
	import bpy
else:
	import pytest
	bpy = pytest.importorskip("bpy")
from mathutils import Quaternion, Vector
import bmesh

# Load the add-on as a package so that Blender operators use its actual description module
_PATH = Path(__file__).resolve().parents[1] / "rylogic-physics" / "__init__.py"
_SPEC = importlib.util.spec_from_file_location("rylogic_physics", _PATH)
physics = importlib.util.module_from_spec(_SPEC)
sys.modules[_SPEC.name] = physics
_SPEC.loader.exec_module(physics)


class PhysicsOperatorTests(unittest.TestCase):
	"""Exercise origin changes and role removal on real Blender objects."""

	@classmethod
	def setUpClass(cls):
		"""Register the add-on for both pytest and the direct Blender runner."""
		# unittest owns this lifecycle in either runner
		physics.register()

	@classmethod
	def tearDownClass(cls):
		"""Remove the add-on after the integration tests."""
		# Release registered Blender types only after all tests finish
		physics.unregister()

	def test_hull_export_preserves_sheared_world_geometry(self):
		"""Exported hull points and placement must reconstruct geometry under a rotated, non-uniformly scaled parent."""
		# A rotated child under anisotropic parent scale has shear that decomposed scale cannot represent
		bpy.ops.mesh.primitive_cube_add()
		obj = bpy.context.object
		obj.name = "COL_ShearedHull"
		bpy.ops.rigidbody.object_add(type="PASSIVE")
		obj.rigid_body.collision_shape = "CONVEX_HULL"
		obj["physics_material"] = "wood"
		parent = bpy.data.objects.new("HullParent", None)
		bpy.context.collection.objects.link(parent)
		parent.location = (3.0, -2.0, 1.0)
		parent.rotation_euler = (0.3, 0.2, 0.5)
		parent.scale = (2.0, 0.75, 1.5)
		obj.parent = parent
		obj.location = (1.0, 2.0, -1.0)
		obj.rotation_euler = (0.4, 0.6, 0.2)
		bpy.context.view_layer.update()

		# Match sets because export sorts and deduplicates hull vertices
		materials = {"wood": {"density_kg_per_cubic_metre": 600.0, "friction": 0.5, "restitution": 0.2}}
		shape = physics.physics_desc.DescribePhysicsShape(obj, materials)
		rotation = Quaternion(shape["rotation"])
		position = Vector(shape["position"])
		actual = [position + rotation @ Vector(point) for point in shape["points"]]
		for vertex in obj.data.vertices:
			expected = obj.matrix_world @ vertex.co
			self.assertLess(min((expected - point).length for point in actual), 1e-5)

	def test_check_physics_reports_current_success_and_failure(self):
		"""Explicit checks must report the current shape or validation error rather than retain a stale verdict."""
		# Run the operator against actual Blender geometry and its current role properties
		bpy.ops.mesh.primitive_cube_add()
		obj = bpy.context.object
		obj.name = "EXC_CheckedHull"
		bpy.ops.rigidbody.object_add(type="PASSIVE")
		obj.rigid_body.collision_shape = "CONVEX_HULL"
		obj["exclude"] = "both"
		operator = SimpleNamespace(report=Mock())
		self.assertTrue(physics.RYLOGIC_OT_check_physics.poll(bpy.context))
		self.assertEqual(physics.RYLOGIC_OT_check_physics.execute(operator, bpy.context), {"FINISHED"})
		operator.report.assert_called_once_with({"INFO"}, "Convex hull, 8 points")
		self.assertEqual(bpy.ops.rylogic.check_physics(), {"FINISHED"})

		# Flattening the mesh after a successful check must report an export error on the next check
		for vertex in obj.data.vertices:
			vertex.co.z = 0.0
		operator.report.reset_mock()
		self.assertEqual(physics.RYLOGIC_OT_check_physics.execute(operator, bpy.context), {"CANCELLED"})
		self.assertEqual(operator.report.call_args.args[0], {"ERROR"})
		self.assertIn("span a volume", operator.report.call_args.args[1])

	def test_physics_panel_redraw_does_not_validate_geometry(self):
		"""Redrawing a physics object must expose the explicit check without rebuilding its hull."""
		# Even an already-invalid exclusion must not repeat expensive validation during redraw
		bpy.ops.mesh.primitive_cube_add()
		obj = bpy.context.object
		obj.name = "EXC_Redraw"
		layout = Mock()
		with patch.object(physics, "Describe", side_effect=ValueError("Invalid hull")) as describe:
			physics.RYLOGIC_PT_physics.DrawObject(None, layout, obj)
		describe.assert_not_called()
		layout.box.return_value.operator.assert_called_once_with("rylogic.check_physics", icon="CHECKMARK")

	def test_check_physics_reads_live_edit_mesh(self):
		"""Checking in Edit Mode must validate the edited geometry without requiring a mode switch."""
		# Keep the stored mesh valid while flattening only the live edit mesh
		bpy.ops.mesh.primitive_cube_add()
		obj = bpy.context.object
		obj.name = "EXC_EditHull"
		bpy.ops.rigidbody.object_add(type="PASSIVE")
		obj.rigid_body.collision_shape = "CONVEX_HULL"
		obj["exclude"] = "both"
		operator = SimpleNamespace(report=Mock())
		bpy.ops.object.mode_set(mode="EDIT")
		try:
			# The explicit check must copy the current BMesh before reading obj.data
			for vertex in bmesh.from_edit_mesh(obj.data).verts:
				vertex.co.z = 0.0
			self.assertTrue(physics.RYLOGIC_OT_check_physics.poll(bpy.context))
			self.assertEqual(physics.RYLOGIC_OT_check_physics.execute(operator, bpy.context), {"CANCELLED"})
			self.assertEqual(operator.report.call_args.args[0], {"ERROR"})
			self.assertIn("span a volume", operator.report.call_args.args[1])
			self.assertEqual(obj.mode, "EDIT")
		finally:
			# Leave subsequent Blender operations in their expected mode even on failure
			bpy.ops.object.mode_set(mode="OBJECT")

	def test_mutating_operators_require_object_mode(self):
		"""Edit Mode must disable operators that change mesh data or transforms, while the live-edit check stays available."""
		# A primitive collider with Rigid Body settings would be recentred by the mutating operators
		bpy.ops.object.select_all(action="DESELECT")
		bpy.ops.mesh.primitive_cube_add()
		obj = bpy.context.object
		obj.name = "COL_EditModeBox"
		bpy.ops.rigidbody.object_add(type="PASSIVE")
		obj.rigid_body.collision_shape = "BOX"
		obj["physics_material"] = "wood"
		materials = {"wood": {"density_kg_per_cubic_metre": 600.0, "friction": 0.5, "restitution": 0.2}}
		with patch.object(physics, "Materials", return_value=materials):
			self.assertTrue(physics.RYLOGIC_OT_make_collider.poll(bpy.context))
			bpy.ops.object.mode_set(mode="EDIT")
			try:
				# Only the read-only check may run against the live edit mesh
				self.assertFalse(physics.RYLOGIC_OT_make_collider.poll(bpy.context))
				self.assertFalse(physics.RYLOGIC_OT_make_exclusion.poll(bpy.context))
				self.assertFalse(physics.RYLOGIC_OT_clear_physics.poll(bpy.context))
				self.assertTrue(physics.RYLOGIC_OT_check_physics.poll(bpy.context))
				self.assertEqual(bpy.ops.rylogic.check_physics(), {"FINISHED"})
			finally:
				# Leave subsequent Blender operations in their expected mode even on failure
				bpy.ops.object.mode_set(mode="OBJECT")

	def test_sheared_primitives_are_rejected_and_orthogonal_placement_is_accepted(self):
		"""A primitive under a sheared world transform must be refused, while rotation with non-uniform scale is still described."""
		# A rotated child of an anisotropically scaled parent has shear that primitive sizes cannot represent
		materials = {"wood": {"density_kg_per_cubic_metre": 600.0, "friction": 0.5, "restitution": 0.2}}
		parent = bpy.data.objects.new("ShearParent", None)
		bpy.context.collection.objects.link(parent)
		parent.scale = (2.0, 0.75, 1.5)
		bpy.ops.mesh.primitive_cube_add()
		collider = bpy.context.object
		collider.name = "COL_ShearedBox"
		bpy.ops.rigidbody.object_add(type="PASSIVE")
		collider.rigid_body.collision_shape = "BOX"
		collider["physics_material"] = "wood"
		bpy.ops.mesh.primitive_cube_add()
		exclusion = bpy.context.object
		exclusion.name = "EXC_ShearedBox"
		bpy.ops.rigidbody.object_add(type="PASSIVE")
		exclusion.rigid_body.collision_shape = "BOX"
		exclusion["exclude"] = "both"
		for obj in (collider, exclusion):
			obj.parent = parent
			obj.rotation_euler = (0.4, 0.6, 0.2)
		bpy.context.view_layer.update()
		with self.assertRaisesRegex(ValueError, "sheared.*convex hull"):
			physics.physics_desc.DescribePhysicsShape(collider, materials)
		with self.assertRaisesRegex(ValueError, "sheared.*convex hull"):
			physics.physics_desc.DescribeExclusionVolume(exclusion)

		# Rotating the scaled parent instead keeps the world axes orthogonal, so the box keeps its scaled sizes
		for obj in (collider, exclusion):
			obj.rotation_euler = (0.0, 0.0, 0.0)
		parent.rotation_euler = (0.4, 0.6, 0.2)
		bpy.context.view_layer.update()
		shape = physics.physics_desc.DescribePhysicsShape(collider, materials)
		for actual, expected in zip(shape["dimensions"], (4.0, 1.5, 3.0)):
			self.assertAlmostEqual(actual, expected, places=5)
		self.assertEqual(physics.physics_desc.DescribeExclusionVolume(exclusion)["kind"], "box")

	def test_material_items_retain_strings_across_redraws_and_reloads(self):
		"""Every previously returned enum table must stay alive while Blender can reference its strings."""
		# Changing a material tooltip must not release the tuples used by either dropdown
		materials = {"wood": {"density_kg_per_cubic_metre": 600.0, "friction": 0.5, "restitution": 0.2}}
		with patch.object(physics, "Materials", return_value=materials):
			original = physics.MaterialItems(None, None)
			self.assertIs(physics.MaterialItems(None, None), original)
			materials["wood"]["friction"] = 0.75
			reloaded = physics.MaterialItems(None, None)
			self.assertIsNot(reloaded, original)
			self.assertTrue(any(items is original for items in physics._material_items_cache.values()))
			self.assertIn("friction 0.5", original[0][2])
			self.assertIn("friction 0.75", reloaded[0][2])

	def test_new_material_survives_reordering_and_rejects_removed_selection(self):
		"""Reloading the material table must neither change a selected name nor apply a removed material."""
		# Store through Blender's actual enum setter, then insert an earlier name
		materials = {name: {"density_kg_per_cubic_metre": 600.0, "friction": 0.5, "restitution": 0.2} for name in ("steel", "wood")}
		settings = bpy.context.window_manager.rylogic_physics
		with patch.object(physics, "Materials", return_value=materials):
			settings.material = "wood"
			materials["rubber"] = dict(materials["wood"])
			self.assertEqual(settings.material, "wood")

			# A removed selection must leave the mesh's role and rigid body unchanged
			del materials["wood"]
			bpy.ops.object.select_all(action="DESELECT")
			bpy.ops.mesh.primitive_cube_add()
			obj = bpy.context.object
			name = obj.name
			with self.assertRaisesRegex(RuntimeError, "Choose a physics material"):
				bpy.ops.rylogic.make_collider()
			self.assertEqual(obj.name, name)
			self.assertIsNone(obj.rigid_body)
			self.assertNotIn("physics_material", obj.keys())
		del settings["physics_material"]

	def test_centring_preserves_parent_geometry_and_descendant_world_transforms(self):
		"""Recentring an off-origin mesh must not move its children or their descendants."""
		# Use a rotated, scaled parent so that preserving a local translation alone cannot pass
		bpy.ops.mesh.primitive_cube_add()
		parent = bpy.context.object
		for vertex in parent.data.vertices:
			vertex.co += Vector((3.0, 2.0, 1.0))
		parent.location = (4.0, 5.0, 6.0)
		parent.rotation_euler = (0.2, 0.4, 0.6)
		parent.scale = (1.5, 1.5, 1.5)
		child = bpy.data.objects.new("Child", None)
		bpy.context.collection.objects.link(child)
		child.parent = parent
		child.location = (2.0, 3.0, 4.0)
		grandchild = bpy.data.objects.new("Grandchild", None)
		bpy.context.collection.objects.link(grandchild)
		grandchild.parent = child
		grandchild.location = (1.0, 2.0, 3.0)
		bpy.context.view_layer.update()
		vertices = [parent.matrix_world @ vertex.co for vertex in parent.data.vertices]
		transforms = [obj.matrix_world.copy() for obj in (child, grandchild)]

		# Compare evaluated transforms after recentering, not just the matrices assigned by the helper
		self.assertTrue(physics.CentreOriginOnBounds(parent))
		bpy.context.view_layer.update()
		for expected, vertex in zip(vertices, parent.data.vertices):
			self.assertLess((expected - parent.matrix_world @ vertex.co).length, 1e-5)
		for expected, obj in zip(transforms, (child, grandchild)):
			for row in range(4):
				for column in range(4):
					self.assertAlmostEqual(expected[row][column], obj.matrix_world[row][column], places=5)

	def test_clear_physics_removes_ragdoll_role(self):
		"""Clearing a ragdoll capsule must make it an ordinary object."""
		# Exercise the registered operator, including Blender's Rigid Body removal
		bpy.ops.object.select_all(action="DESELECT")
		bpy.ops.mesh.primitive_cube_add()
		obj = bpy.context.object
		obj.name = "RAG_ReviewCapsule"
		bpy.ops.rigidbody.object_add(type="PASSIVE")
		obj.rigid_body.collision_shape = "CAPSULE"
		obj["physics_material"] = "wood"
		self.assertEqual(bpy.ops.rylogic.clear_physics(), {"FINISHED"})
		self.assertEqual(obj.name, "ReviewCapsule")
		self.assertIsNone(obj.rigid_body)
		self.assertNotIn("physics_material", obj.keys())
		self.assertIsNone(physics.PhysicsRole(obj))


if __name__ == "__main__":
	# Propagate failures to Blender's --python-exit-code; unittest owns registration in both runners
	names = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
	suite = unittest.defaultTestLoader.loadTestsFromNames(names, module=sys.modules[__name__]) if names else unittest.defaultTestLoader.loadTestsFromTestCase(PhysicsOperatorTests)
	result = unittest.TextTestRunner(verbosity=2).run(suite)
	if not result.wasSuccessful():
		raise RuntimeError("Physics operator regressions failed")
