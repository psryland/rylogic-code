"""Offline Blender check for reference inputs and the isolated Studio worker. Pass -- <result file>."""

import importlib
import json
import os
import subprocess
import sys
import tempfile
import traceback
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import bpy


def Main(folder):
	"""Use real Blender image storage without reading the artist's clipboard or signing in."""
	# The file selector and drop handler share the operator's filepath contract.
	sys.path.insert(0, str(Path(__file__).parents[1]))
	addon = importlib.import_module("rylogic-asset-generator")
	addon.register()
	context = bpy.context
	settings = context.scene.rylogic_asset
	image = bpy.data.images.new("Clipboard fixture", width=3, height=4)
	with patch.object(addon.bpy.utils, "user_resource", return_value=str(folder)):
		path = addon.SavePaste(image)
	assert path.read_bytes().startswith(b"\x89PNG")
	assert tuple(bpy.data.images.load(str(path)).size) == (3, 4)
	assert bpy.ops.rylogic.asset_reference(filepath=str(path)) == {"FINISHED"}
	assert settings.reference == str(path)
	assert addon.RYLOGIC_FH_asset_reference.bl_import_operator == "rylogic.asset_reference"

	# Supply a synthetic clipboard through the real editor switching path.
	area = next(area for area in context.screen.areas if area.type == "VIEW_3D")
	# Headless Blender does not process sidebar visibility transitions. Supply both states explicitly.
	space = SimpleNamespace(show_region_ui=False)
	drop = SimpleNamespace(area=SimpleNamespace(type="VIEW_3D", spaces=SimpleNamespace(active=space)))
	assert not addon.RYLOGIC_FH_asset_reference.poll_drop(drop)
	space.show_region_ui = True
	assert addon.RYLOGIC_FH_asset_reference.poll_drop(drop)
	drop.area.type = "IMAGE_EDITOR"
	assert not addon.RYLOGIC_FH_asset_reference.poll_drop(drop)

	with context.temp_override(area=area), patch.object(addon.bpy.utils, "user_resource", return_value=str(folder)), patch.object(addon, "bpy", wraps=bpy) as host:
		host.utils = bpy.utils
		host.path = bpy.path
		host.data = bpy.data
		host.ops.image.clipboard_paste.poll.return_value = True

		def Paste():
			"""Populate the Image Editor just as the native operator does."""
			# Blender creates a fresh image for each paste.
			assert area.type == "IMAGE_EDITOR"
			assert context.space_data == area.spaces.active and context.region.type == "WINDOW"
			area.spaces.active.image = bpy.data.images.new("Clipboard", width=9, height=5)
			return {"FINISHED"}

		host.ops.image.clipboard_paste.side_effect = Paste
		assert bpy.ops.rylogic.asset_reference(paste=True) == {"FINISHED"}
		assert area.type == "VIEW_3D" and settings.reference != str(path)
		assert tuple(bpy.data.images.load(settings.reference).size) == (9, 5)
		previous = settings.reference
		assert bpy.ops.rylogic.asset_reference(paste=True, slot="back") == {"FINISHED"}
		assert settings.back != previous and Path(settings.back).is_file()
		host.ops.image.clipboard_paste.poll.return_value = False
		try:
			# An empty clipboard must restore the original view and leave the selected path alone.
			addon.Paste(context)
			raise AssertionError("Expected an empty clipboard error")
		except ValueError as error:
			assert "clipboard" in str(error)
		assert area.type == "VIEW_3D" and settings.reference == previous

	# Submit through Blender without launching a network worker. Even a stale guide must not block a draft.
	with patch.object(addon.studio.credentials, "Connected", return_value=True), patch.object(addon, "Start") as start:
		settings.output = str(folder)
		settings.left = str(folder / "missing.png")
		assert bpy.ops.rylogic.asset_job(stage="geometry", confirmed=True) == {"FINISHED"}
		draft = Path(settings.job)
		assert json.loads((draft / "job.json").read_text())["references"] == {"front": "front.png"}
		assert not (draft / "back.png").exists()

		# Only populated slots should survive in the snapshot, independently of subsequent scene edits.
		settings.left = ""
		settings.right = str(path)
		assert bpy.ops.rylogic.asset_job(stage="texture", confirmed=True) == {"FINISHED"}
		texture = Path(settings.job)
		assert start.call_count == 2 and start.call_args.args[1] == texture
		assert json.loads((texture / "job.json").read_text())["references"] == {"front": "front.png", "back": "back.png", "right": "right.png"}
		for side, source in (("front", previous), ("back", settings.back), ("right", settings.right)):
			assert (texture / (side + ".png")).read_bytes() == Path(source).read_bytes()

		# Reuse the same slots for shape, then turn off texture guidance without clearing them.
		settings.geometry_views = True
		settings.left = str(path)
		assert bpy.ops.rylogic.asset_job(stage="geometry", confirmed=True) == {"FINISHED"}
		draft = Path(settings.job)
		assert json.loads((draft / "job.json").read_text())["references"] == {side: side + ".png" for side in ("front", "back", "left", "right")}
		assert not (draft / "approved.glb").exists()
		settings.texture_views = False
		settings.back = str(folder / "missing.png")
		assert bpy.ops.rylogic.asset_job(stage="texture", confirmed=True) == {"FINISHED"}
		assert json.loads((Path(settings.job) / "job.json").read_text())["references"] == {"front": "front.png"}
		assert (draft / "back.png").is_file()
		settings.job = ""

	# A separate isolated Blender worker must see the same encrypted grant and respect the writer's lock.
	with patch.dict(os.environ, LOCALAPPDATA=str(folder)):
		store = addon.studio.credentials
		worker = """import sys, msvcrt
sys.path.insert(0, sys.argv[1])
import studio_credentials as store
with store.Target().with_suffix('.lock').open('a+b') as lock:
	try:
		msvcrt.locking(lock.fileno(), msvcrt.LK_NBLCK, 1)
	except OSError as error:
		assert error.errno == 13
	else:
		raise AssertionError('Concurrent grant update permitted')
assert store.Read() == ('fixture', 'dummy')
"""
		with store.Locked():
			store.Save("fixture", "dummy")
			assert store.Connected()
			subprocess.run([str(Path(sys.prefix) / "bin" / "python.exe"), "-I", "-c", worker, str(Path(addon.__file__).parent)], check=True)
		with store.Locked():
			store.Clear()
			assert not store.Connected()

	# The Studio command must not require a developer key or start a paid worker.
	with patch.object(addon, "bpy") as host, patch.object(addon, "__file__", str(folder / "__init__.py")), patch.dict("os.environ", TRIPO_API_KEY="offline"):
		host.app.online_access = True
		host.utils.user_resource.return_value = str(folder)
		addon._status = "Previous job"
		(folder / "studio.py").write_text("import os, sys\nassert 'TRIPO_API_KEY' not in os.environ\nprint(sys.argv[2])\n")
		for stage in ("connect", "studio_assets", "disconnect"):
			# Each button must pass its own consent choice to the isolated catalogue worker.
			assert bpy.ops.rylogic.asset_job(stage=stage) == {"FINISHED"}
			assert addon._running[0].wait(timeout=20) == 0, addon._running[1].read_text()
			addon.Poll()
			assert addon._studio_status == stage and addon._status == "Previous job" and not settings.job
		# Disabling Blender network access still permits local deletion, not an online revocation.
		host.app.online_access = False
		assert bpy.ops.rylogic.asset_job(stage="disconnect") == {"FINISHED"}
		assert addon._running[0].wait(timeout=20) == 0
		addon.Poll()
		assert addon._studio_status == "disconnect_local"
	addon.unregister()


if __name__ == "__main__":
	# Store launchers do not reliably forward stdout.
	result = Path(sys.argv[-1])
	try:
		with tempfile.TemporaryDirectory() as directory:
			Main(Path(directory))
		result.write_text("PASS")
	except Exception:
		result.write_text(traceback.format_exc())
		raise
