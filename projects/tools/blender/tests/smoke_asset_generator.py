"""Offline Blender smoke test: --background --factory-startup --python smoke_asset_generator.py -- <result file>."""

import importlib
import json
from pathlib import Path
import sys
import tempfile
import traceback
from unittest.mock import patch

import bpy


def Main(folder):
	"""Round-trip an edited selection, simulating an embedded texture return without calling Tripo."""
	# Include a mirrored part and an unselected default camera and light.
	sys.path.insert(0, str(Path(__file__).parents[1]))
	addon = importlib.import_module("rylogic-asset-generator")
	addon.register()
	context = bpy.context
	first = context.active_object
	first.data.vertices[0].co.x += 0.125
	bpy.ops.mesh.primitive_cube_add(location=(4, 0, 0))
	second = context.active_object
	second.scale.x = -1
	first.select_set(True)
	context.view_layer.update()
	source = context.scene
	addon.asset.Snapshot(context, folder)
	assert context.scene == source and len(context.selected_objects) == 2
	first.location.x = 100
	bpy.ops.object.select_all(action="DESELECT")
	meshes = addon.asset.Import(folder / "approved.glb")
	assert len(meshes) == 2 and sum(len(obj.data.polygons) for obj in meshes) == 24

	# Create a real embedded image and UVs split at triangle boundaries.
	image = bpy.data.images.new("Test", width=4, height=4)
	image.generated_color = (0.25, 0.5, 0.75, 1)
	image.pack()
	mat = bpy.data.materials.new("Test")
	mat.use_nodes = True
	tree = mat.node_tree
	node = tree.nodes.new("ShaderNodeTexImage")
	node.image = image
	tree.links.new(node.outputs["Color"], tree.nodes.get("Principled BSDF").inputs["Base Color"])
	for obj in meshes:
		obj.data.materials.append(mat)
		uv = obj.data.uv_layers.new().data
		for index, loop in enumerate(uv):
			loop.uv = ((index % 3) / 4, index / 64)
	bpy.ops.export_scene.gltf(filepath=str(folder / "model.glb"), use_selection=True, export_format="GLB")
	(folder / "job.json").write_text(json.dumps({"stage": "texture"}))
	(folder / "normalize.json").write_text(json.dumps({"scale": 1.0, "translation": [0.0, 0.0, 0.0]}))
	before = set(bpy.data.objects)
	addon.Finish(context, folder)
	assert context.scene == source and before == set(bpy.data.objects) and first.location.x == 100

	# Moved geometry must not create a second final file.
	meshes[0].location.z += 1
	bpy.ops.export_scene.gltf(filepath=str(folder / "model.glb"), use_selection=True, export_format="GLB")
	(folder / "asset.blend").rename(folder / "verified.blend")
	try:
		addon.Finish(context, folder)
	except ValueError as error:
		assert "vertex" in str(error), error
	else:
		raise AssertionError("Accepted moved geometry")
	assert not (folder / "asset.blend").exists()
	assert context.scene == source and before == set(bpy.data.objects)

	# Exercise the standalone interpreter without submitting any job or using a real key.
	(folder / "task.txt").write_text("offline")
	with patch.dict("os.environ", {"TRIPO_API_KEY": "offline"}), patch.object(addon, "__file__", str(folder / "__init__.py")):
		(folder / "tripo.py").write_text("print('offline worker')")
		with patch.object(addon, "bpy") as host:
			host.app.online_access = True
			addon.Start(context, folder, "resume")
		assert addon._running[0].wait(timeout=20) == 0, (folder / "progress.log").read_text()
	addon.unregister()

	# Prove this is a standalone file rather than a library of unlinked datablocks.
	bpy.ops.wm.open_mainfile(filepath=str(folder / "verified.blend"))
	assert len(bpy.context.scene.objects) == 2
	for obj in bpy.context.scene.objects:
		assert len(obj.data.polygons) == 12 and len(obj.data.uv_layers) == 1
		assert all(v.co.x < 6 for v in obj.data.vertices)
		assert any(abs(loop.uv.y - 35 / 64) < 1e-6 for loop in obj.data.uv_layers[0].data)
		assert all(node.image.packed_file for node in obj.data.materials[0].node_tree.nodes if node.type == "TEX_IMAGE")


if __name__ == "__main__":
	# Store launchers may detach from stdout.
	result = Path(sys.argv[-1])
	try:
		with tempfile.TemporaryDirectory() as path:
			Main(Path(path))
		result.write_text("PASS")
	except Exception:
		result.write_text(traceback.format_exc())
		raise
