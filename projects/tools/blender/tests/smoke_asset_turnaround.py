"""Run in a disposable foreground Blender --factory-startup process with -- <result file>. Exits after the GPU check."""

import importlib
import json
from pathlib import Path
import sys
import tempfile
import traceback
from unittest.mock import patch

import bpy
import numpy as np


def Main(folder):
	"""Exercise the real render, editor switch, PNG crops and approved draft snapshot."""
	# Factory startup provides a cube, a light and a camera.
	sys.path.insert(0, str(Path(__file__).parents[1]))
	addon = importlib.import_module("rylogic-asset-generator")
	addon.register()
	context = bpy.context
	area = next(area for area in context.screen.areas if area.type == "VIEW_3D")
	scene = context.scene
	settings = scene.rylogic_asset
	settings.output = str(folder)
	sides = ("front", "left", "right", "back")
	cube = context.active_object
	cube.scale.x = 2
	cube.location = (4, 8, 3)
	# A distant hidden model would shrink the subject to less than one pixel if included in the bounds.
	hidden = cube.copy()
	scene.collection.objects.link(hidden)
	hidden.location.x = 1000
	hidden.select_set(False)
	hidden.hide_set(True)
	context.view_layer.update()
	camera = scene.camera
	objects = set(bpy.data.objects)
	assert bpy.ops.image.clipboard_copy.get_rna_type()
	window = next(region for region in area.regions if region.type == "WINDOW")
	with context.temp_override(area=area, region=window), patch.object(addon, "bpy", wraps=bpy) as host, patch.object(addon, "Start") as start:
		host.data, host.app, host.path = bpy.data, bpy.app, bpy.path
		host.context, host.utils = bpy.context, bpy.utils
		shading = area.spaces.active.shading
		shading.type = "SOLID"
		shading.light = "FLAT"
		shading.color_type = "SINGLE"
		shading.single_color = (1, 0, 0)

		def Copy():
			"""Check the actual image offered to the native copy command."""
			# A translated wide cube must fill more columns from the front and back than from the sides.
			assert area.type == "IMAGE_EDITOR" and context.region.type == "WINDOW"
			sheet = area.spaces.active.image
			assert tuple(sheet.size) == (256, 64)
			pixels = np.array(sheet.pixels[:]).reshape(64, 256, 4)
			channel = host.ops.image.clipboard_copy.call_count - 1
			widths = [np.count_nonzero(panel[32, :, channel] - panel[32, :, 2] > 0.25) for panel in np.split(pixels, 4, axis=1)]
			assert min(widths[0], widths[3]) > 50 and all(24 < width < 36 for width in widths[1:3]), widths
			return {"FINISHED"}

		host.ops.image.clipboard_copy.poll.side_effect = bpy.ops.image.clipboard_copy.poll
		host.ops.image.clipboard_copy.side_effect = Copy
		render = addon.turnaround.Render
		settings.reference_layout = "ROW"
		with patch.object(addon.turnaround, "Render", side_effect=lambda ctx, layout: render(ctx, layout, 64)):
			# The operator normally runs from the sidebar rather than the viewport window.
			with context.temp_override(region=next(region for region in area.regions if region.type == "UI")):
				assert bpy.ops.rylogic.asset_turnaround() == {"FINISHED"}
			assert hidden.hide_get()

			# Lower the front edge so the tall back appears on the right of the left-facing profile and vice versa.
			front_edge = [v for v in cube.data.vertices if v.co.y < 0 and v.co.z > 0]
			for v in front_edge:
				v.co.z = 0
			cube.data.update()
			context.view_layer.update()
			for layout in ("ROW", "GRID"):
				with render(context, layout, 64) as sheet:
					# Sample above the slope's midpoint on either side of each profile.
					views = dict(addon.turnaround.Views(sheet, layout))
					for side, tall, short in (("left", 40, 24), ("right", 24, 40)):
						panel = views[side]
						assert panel[40, tall, 0] > panel[40, short, 0] + 0.25, (layout, side)
			for v in front_edge:
				v.co.z = 1
			cube.data.update()
			context.view_layer.update()

			# Local View excludes the same model even when it is visible in other viewports.
			hidden.hide_set(False)
			shading.single_color = (0, 1, 0)
			assert bpy.ops.view3d.localview(frame_selected=False) == {"FINISHED"}
			assert hidden.visible_get(viewport=area.spaces.active) is False
			assert bpy.ops.rylogic.asset_turnaround() == {"FINISHED"}
			assert area.spaces.active.local_view
			# In wireframe the middle of the cube must no longer have a filled green face.
			shading.type = "WIREFRAME"
			with render(context, "GRID", 64) as sheet:
				pixels = np.array(sheet.pixels[:]).reshape(128, 128, 4)
				assert np.allclose(pixels[32::64, 32::64], pixels[0, 0], atol=0.02)
				assert np.max(np.abs(pixels - pixels[0, 0])) > 0.05
			assert shading.type == "WIREFRAME" and area.spaces.active.overlay.show_overlays

			# Identical flat faces should receive the same light even when the editor uses a world-fixed studio.
			shading.type = "SOLID"
			shading.light = "STUDIO"
			shading.single_color = (0.5, 0.5, 0.5)
			shading.use_world_space_lighting = True
			shading.show_shadows = True
			shading.use_studiolight_view_rotation = True
			shading.use_scene_world = True
			shading.use_scene_lights = True
			shading.use_scene_world_render = True
			shading.use_scene_lights_render = True
			for mode in ("SOLID", "MATERIAL", "RENDERED"):
				shading.type = mode
				with render(context, "ROW", 64) as sheet:
					pixels = np.array(sheet.pixels[:]).reshape(64, 256, 4)
					colours = np.array([panel[26:38, 26:38, :3].mean(axis=(0, 1)) for panel in np.split(pixels, 4, axis=1)])
					assert np.max(np.ptp(colours, axis=0)) < 0.025, (mode, colours)
					assert np.min(colours.mean(axis=1)) > pixels[0, 0, :3].mean() + 0.05, (mode, colours, pixels[0, 0])
				assert shading.type == mode and shading.use_world_space_lighting and shading.show_shadows and shading.use_studiolight_view_rotation
				assert shading.use_scene_lights and shading.use_scene_world
				assert shading.use_scene_lights_render and shading.use_scene_world_render
			bpy.ops.view3d.localview(frame_selected=False)
		assert host.ops.image.clipboard_copy.call_count == 2
		assert scene.camera == camera and context.scene == scene and set(bpy.data.objects) == objects
		assert area.type == "VIEW_3D" and context.active_object == cube and cube.select_get()

		def Paste():
			"""Stand in for the OS clipboard only."""
			# The fixture is stored bottom-up like Blender images.
			image = bpy.data.images.new("Clipboard", pixels.shape[1], pixels.shape[0], alpha=True)
			image.pixels.foreach_set(pixels.ravel())
			area.spaces.active.image = image
			return {"FINISHED"}

		# Distinct colours and odd dimensions expose swapped rows and dropped pixels.
		host.ops.image.clipboard_paste.poll.return_value = True
		host.ops.image.clipboard_paste.side_effect = Paste
		for layout, rows, columns in (("ROW", 1, 4), ("GRID", 2, 2)):
			settings.reference_layout = layout
			pixels = np.ones((5, 9, 4), dtype=np.float32)
			pixels[:, :, :3] = np.arange(45).reshape(5, 9, 1) / 50
			start.reset_mock()
			assert bpy.ops.rylogic.asset_reference(paste=True) == {"FINISHED"}
			assert area.type == "VIEW_3D" and Path(settings.reference).is_file()
			start.assert_not_called()
			addon.RefreshPreviews()
			_, icons, error = addon._previews[scene.session_uid]
			assert not error and tuple(icons) == sides, error
			drawn = []

			def Draw(menu, context):
				"""Exercise both thumbnail layouts with real Blender UI controls."""
				# A popup supplies a live UILayout without changing sidebar preferences.
				for count in (2, 4):
					addon.DrawPreviews(menu.layout, context.scene, count)
					drawn.append(count)

			context.window_manager.popup_menu(Draw, title="Reference previews")
			assert drawn == [2, 4]

			# Joint generation snapshots the visible controls without re-uploading the current selection.
			stage = settings.workflow if layout == "ROW" else "texture"
			with patch.object(addon.studio.credentials, "Connected", return_value=True):
				assert bpy.ops.rylogic.asset_job(stage=stage, confirmed=True) == {"FINISHED"}
			start.assert_called_once()
			job = Path(settings.job)
			manifest = json.loads((job / "job.json").read_text())
			if layout == "ROW":
				assert manifest["stage"] == "combined" and manifest["faces"] == 50000
				assert manifest["model"] == "v3.5-20261108" and manifest["geometry_quality"] == "detailed"
				assert manifest["quality"] == "detailed" and manifest["delight"] is True
				assert not (job / "approved.glb").exists()
			else:
				assert "faces" not in manifest
			views = manifest["references"]
			assert tuple(views) == sides
			for index, name in enumerate(views.values()):
				row, col = divmod(index, columns)
				expected = np.flipud(pixels)[row * 5 // rows:(row + 1) * 5 // rows, col * 9 // columns:(col + 1) * 9 // columns]
				image = bpy.data.images.load(str(job / name))
				actual = np.array(image.pixels[:]).reshape(image.size[1], image.size[0], 4)
				np.testing.assert_allclose(np.flipud(actual), expected, atol=1 / 255)
				# Compare each labelled preview's lower-left and upper-right content to the actual upload, ignoring transparent padding.
				icon = icons[sides[index]]
				assert icon.icon_id and max(icon.image_size) <= 128
				thumb = np.array(icon.image_pixels_float[:]).reshape(icon.image_size[1], icon.image_size[0], 4)
				content = thumb[thumb[:, :, 3] > 0]
				np.testing.assert_allclose(content[[0, -1]], actual[[0, -1], [0, -1]], atol=1 / 255)
				bpy.data.images.remove(image)
		host.ops.rylogic.asset_job.assert_not_called()

		# Invalid input must not replace the sheet or open a dialog.
		previous = settings.reference
		pixels = np.ones((1, 1, 4), dtype=np.float32)
		try:
			bpy.ops.rylogic.asset_reference(paste=True)
			raise AssertionError("Accepted an undersized sheet")
		except RuntimeError as error:
			assert "too small" in str(error)
		assert area.type == "VIEW_3D" and settings.reference == previous
		host.ops.rylogic.asset_job.assert_not_called()

		# A layout change reuses the file, not the old crops. A missing source must remove the last image.
		settings.reference_layout = "SINGLE"
		addon.RefreshPreviews()
		assert tuple(addon._previews[scene.session_uid][1]) == ("front",)
		Path(previous).unlink()
		addon.RefreshPreviews()
		_, icons, error = addon._previews[scene.session_uid]
		assert not icons and error
		settings.reference = ""
		addon.RefreshPreviews()
		assert scene.session_uid not in addon._previews
	addon.unregister()


def Run():
	"""Wait for a GPU context and return results through a file for Store launchers."""
	# This check owns only its disposable Blender process.
	result = Path(sys.argv[-1])
	try:
		with tempfile.TemporaryDirectory() as directory:
			Main(Path(directory))
		result.write_text("PASS")
	except Exception:
		result.write_text(traceback.format_exc())
		raise
	finally:
		bpy.ops.wm.quit_blender()


if __name__ == "__main__":
	# Offscreen viewport drawing needs a window and a live GPU context.
	assert not bpy.app.background and "--factory-startup" in sys.argv
	bpy.app.timers.register(Run, first_interval=1)
