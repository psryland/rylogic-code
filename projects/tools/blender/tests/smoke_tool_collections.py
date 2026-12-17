"""Background Blender check: --python smoke_tool_collections.py -- --tool <blend> --result <json>. Source assets are read only."""

import argparse
import importlib
import json
import os
from pathlib import Path
import sys
import tempfile
import traceback

import bpy


def Main(tool_path):
	"""Verify library-backed collection searches, selection, linking and file-revision refresh."""
	# Use the source add-on, without relying on the user's currently enabled version.
	sys.path.insert(0, str(Path(__file__).parent.parent))
	addon = importlib.import_module("rylogic-procedural-animation")
	bpy.ops.preferences.addon_enable(module=addon.__name__)
	preview = importlib.import_module(addon.__name__ + ".strike_preview")
	props = importlib.import_module(addon.__name__ + ".props")
	armature = bpy.data.armatures.new("ToolSelectionRig")
	rig_obj = bpy.data.objects.new("ToolSelectionRig", armature)
	bpy.context.scene.collection.objects.link(rig_obj)
	settings = armature.rylogic_rig.strike
	settings.tool_file = tool_path

	# Browsing metadata must not link all the tool file's models or create library datablocks.
	before = (set(bpy.data.collections.keys()), set(bpy.data.libraries.keys()))
	names = preview.ToolCollections(settings.tool_file)
	assert "Pickaxe1H_0.Source" in names and "Pickaxe1H.Physics" in names, names
	assert props._SearchToolCollections(settings, bpy.context, "") == names
	assert before == (set(bpy.data.collections.keys()), set(bpy.data.libraries.keys())), "Search linked unselected library data"
	assert preview.ToolCollections(settings.tool_file) is names, "Unchanged library metadata was not cached"

	# Chosen names retain the existing link contract and load the real tool's authored markers.
	settings.tool_collection = "Pickaxe1H_0.Source"
	settings.handle_collection = "Pickaxe1H.Physics"
	activity = armature.rylogic_rig.activities.add()
	activity.name, activity.type = "selection-test", "strike"
	activity.params_strike.hands = "right"
	preview.LinkTool(bpy.context, rig_obj)
	assert settings.tool_instance.instance_collection.name == settings.tool_collection
	assert settings.tool_frames.name == settings.handle_collection
	preview.ToolFrames(rig_obj, activity.params_strike.hands)

	# Library edits and file switches must update the choices without turning a saved name into a numeric list index.
	with tempfile.TemporaryDirectory(prefix="tool_collection_smoke_") as folder:
		# Only disposable libraries are written, never the supplied source asset.
		path = str(Path(folder) / "choices.blend")
		first = bpy.data.collections.new("Z.Model")
		bpy.data.libraries.write(path, {first})
		settings.tool_file = path
		settings.tool_collection = first.name
		assert preview.ToolCollections(path) == (first.name,)
		second = bpy.data.collections.new("A.Handle")
		bpy.data.libraries.write(path, {first, second})
		assert preview.ToolCollections(path) == (second.name, first.name), "A saved library revision left stale choices"
		assert props._SearchToolCollections(settings, bpy.context, "Handle") == (second.name, first.name)
		assert settings.tool_collection == first.name, "Adding a collection changed the selected model"
		settings.tool_file = tool_path
		assert preview.ToolCollections(settings.tool_file) == names, "Switching files retained the previous library's choices"

		# Empty and missing libraries supply no selectable values and expose explicit panel diagnostics.
		empty_path = str(Path(folder) / "no-collections.blend")
		bpy.data.libraries.write(empty_path, {bpy.data.meshes.new("NoCollections")})
		for invalid, diagnostic in (("", "Choose a tool"), (str(Path(folder) / "missing.blend"), "Cannot read tool library"), (empty_path, "contains no collections")):
			# The search callback is quiet only because DrawStrike displays ToolCollections' same diagnostic.
			settings.tool_file = invalid
			assert props._SearchToolCollections(settings, bpy.context, "") == ()
			try:
				# The owning library-reader boundary never disguises failure as a successful empty library.
				preview.ToolCollections(invalid)
				raise AssertionError(f"Accepted invalid library '{invalid}'")
			except ValueError as error:
				# Preserve enough context for an author to correct the input.
				assert diagnostic in str(error), str(error)
	return {"success": True, "collections": len(names), "model": "Pickaxe1H_0.Source", "handle": "Pickaxe1H.Physics"}


if __name__ == "__main__":
	# The Store launcher may hide stdout; publish an atomic result for the caller.
	parser = argparse.ArgumentParser()
	parser.add_argument("--tool", required=True)
	parser.add_argument("--result", required=True)
	args = parser.parse_args(sys.argv[sys.argv.index("--") + 1:])
	try:
		# Run only the new collection-selection behavior, not the unrelated native preview cases.
		result = Main(args.tool)
	except Exception:
		# Keep failures visible even when Blender has no console.
		result = {"success": False, "error": traceback.format_exc()}
	result["pid"] = os.getpid()
	output = Path(args.result)
	temporary = output.with_suffix(".tmp")
	temporary.write_text(json.dumps(result, indent=2), encoding="utf-8")
	temporary.replace(output)
