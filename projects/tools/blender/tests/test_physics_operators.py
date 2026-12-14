"""Blender integration regressions. Run with 'blender --background --factory-startup --python-exit-code 1 --python <this file>'."""

import importlib.util
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

if __name__ == "__main__":
	import bpy
else:
	import pytest
	bpy = pytest.importorskip("bpy")
from mathutils import Vector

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
	result = unittest.TextTestRunner(verbosity=2).run(unittest.defaultTestLoader.loadTestsFromTestCase(PhysicsOperatorTests))
	if not result.wasSuccessful():
		raise RuntimeError("Physics operator regressions failed")
