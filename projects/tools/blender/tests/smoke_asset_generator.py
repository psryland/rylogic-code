"""Offline Blender smoke test: --background --factory-startup --python smoke_asset_generator.py -- <result file>."""

import importlib
import json
from pathlib import Path
from types import SimpleNamespace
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
	submitted = addon.asset.Snapshot(context, folder, True)
	addon._submitted[source.session_uid, folder] = submitted
	assert context.scene == source and len(context.selected_objects) == 2
	first.location.x = 100
	bpy.ops.object.select_all(action="DESELECT")
	draft, meshes = addon.asset.Import(context, folder / "approved.glb", "Fixture")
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
		uv = obj.data.uv_layers.active.data
		for index, loop in enumerate(uv):
			loop.uv = ((index % 3) / 4, index / 64)
	bpy.ops.export_scene.gltf(filepath=str(folder / "model.glb"), use_active_scene=True, use_selection=True, export_format="GLB")
	# Direct generation has no approval snapshot. Pack the imported collection without hiding or exporting unrelated meshes.
	combined = folder / "combined"
	combined.mkdir()
	(combined / "model.glb").write_bytes((folder / "model.glb").read_bytes())
	(combined / "job.json").write_text(json.dumps({"stage": "combined"}))
	assert "Verified asset.blend" in addon.Finish(context, combined)
	assert not first.hide_get() and not second.hide_get()
	assert set(context.selected_objects) == set(source.collection.children["Studio Model"].objects)

	# The edited-mesh workflow still requires an exact transfer.
	(folder / "job.json").write_text(json.dumps({"stage": "texture"}))
	before = set(source.objects)
	# Importing under the active draft collection would make both versions disappear together.
	context.view_layer.active_layer_collection = context.view_layer.layer_collection.children[draft.name]
	first.name = "Renamed while waiting"
	scenes = set(bpy.data.scenes)
	assert "Verified asset.blend" in addon.Finish(context, folder)
	comparison = source.collection.children["Studio Textured"]
	assert len(comparison.objects) == 2 and not before.intersection(comparison.objects)
	assert context.scene == source and set(bpy.data.scenes) == scenes and first.location.x == 100
	assert first.hide_get() and second.hide_get() and all(not obj.hide_get() for obj in meshes)
	assert set(context.selected_objects) == set(comparison.objects)
	assert all(obj.visible_get() for obj in comparison.objects)

	# Moved geometry must not create a second final file.
	bpy.ops.object.select_all(action="DESELECT")
	for obj in meshes:
		obj.select_set(True)
	meshes[0].location.z += 1
	bpy.ops.export_scene.gltf(filepath=str(folder / "model.glb"), use_active_scene=True, use_selection=True, export_format="GLB")
	(folder / "asset.blend").rename(folder / "verified.blend")
	scenes = set(bpy.data.scenes)
	assert "moved vertex" in addon.Finish(context, folder)
	changed = source.collection.children["Studio Textured.001"]
	assert len(changed.objects) == 2
	assert not (folder / "asset.blend").exists()
	assert context.scene == source and set(bpy.data.scenes) == scenes and before.issubset(source.objects)
	assert all(not obj.hide_get() for obj in meshes)

	# A long-running task must show elapsed time and a readable phase, not a provider ID.
	(folder / "progress.log").write_text("Texturing meshes: submit (private-task-id)\n")
	process = SimpleNamespace(poll=lambda: None)
	cancel_path = folder / "cancel"
	addon._running = process, folder / "progress.log", source, None, 100
	assert not bpy.ops.rylogic.asset_cancel.poll()
	addon._running = process, folder / "progress.log", source, cancel_path, 100
	with patch.object(addon.time, "monotonic", return_value=182):
		assert addon.Poll() == 1
		assert addon._status == "Texturing meshes  1:22"
	# A completed download may race Cancel. Keep the result for Resume, but never auto-import it.
	with patch.object(addon, "Finish") as finish:
		assert bpy.ops.rylogic.asset_cancel() == {"FINISHED"}
		assert cancel_path.exists() and not bpy.ops.rylogic.asset_cancel.poll()
		assert addon.Poll() and not bpy.ops.rylogic.asset_job.poll()
		process.poll = lambda: 0
		assert addon.Poll() is None and bpy.ops.rylogic.asset_job.poll()
		assert not cancel_path.exists() and "Cancelled locally" in addon._status
		finish.assert_not_called()

	# Exercise the standalone interpreter without submitting any job or using a real key.
	with patch.dict("os.environ", {}, clear=False), patch.object(addon, "__file__", str(folder / "__init__.py")):
		# A Studio job never needs the developer platform key.
		addon.os.environ.pop("TRIPO_API_KEY", None)
		(folder / "tripo.py").write_text("import sys\nfrom pathlib import Path\nassert Path(sys.argv[3]).parent == Path(sys.argv[1])\n")
		with patch.object(addon, "bpy") as host:
			host.app.online_access = True
			addon.Start(context, folder, "studio_resume")
		assert addon._running[0].wait(timeout=20) == 0, (folder / "progress.log").read_text()
	addon.unregister()

	# Prove this is a standalone file rather than a library of unlinked datablocks.
	bpy.ops.wm.open_mainfile(filepath=str(combined / "asset.blend"))
	assert len(bpy.context.scene.objects) == 2
	for obj in bpy.context.scene.objects:
		assert obj.data.uv_layers.active and any(node.image.packed_file for node in obj.data.materials[0].node_tree.nodes if node.type == "TEX_IMAGE")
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
