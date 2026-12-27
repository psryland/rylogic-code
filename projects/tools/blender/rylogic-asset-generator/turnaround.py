"""Orthographic scene references and their matching clipboard layouts."""

from contextlib import contextmanager
import bpy
import gpu
from mathutils import Matrix, Vector
import numpy as np


# Name profiles by where the subject's front (-Y) points on screen, not by Blender's camera side.
DIRECTIONS = {"front": (0, -1, 0), "left": (1, 0, 0), "right": (-1, 0, 0), "back": (0, 1, 0)}
LAYOUTS = {"ROW": (4, 1), "GRID": (2, 2)}


def CheckSize(width, height, layout):
	"""Require at least one pixel per view."""
	# Reject empty panels before replacing a reference.
	columns, rows = LAYOUTS[layout]
	if width < columns or height < rows:
		raise ValueError("Image is too small for four views")


def Panels(pixels, layout):
	"""Yield disjoint RGBA regions in reading order, including any odd edge pixels."""
	# Blender stores the bottom scanline first, but the first panel is at the top left.
	height, width = pixels.shape[:2]
	columns, rows = LAYOUTS[layout]
	for index, side in enumerate(DIRECTIONS):
		row, column = divmod(index, columns)
		top = height - row * height // rows
		bottom = height - (row + 1) * height // rows
		yield side, pixels[bottom:top, column * width // columns:(column + 1) * width // columns]


@contextmanager
def Image(pixels):
	"""Provide a temporary sRGB image for saving or copying."""
	# The Blender pixel API requires a contiguous float array even for byte images.
	height, width = pixels.shape[:2]
	image = bpy.data.images.new("Turnaround", width, height, alpha=True)
	try:
		image.pixels.foreach_set(pixels.ravel())
		image.update()
		yield image
	finally:
		bpy.data.images.remove(image)


def Views(image, layout):
	"""Return the same named pixel regions for previews and uploads."""
	# Read the source once. A single reference does not need any cropping.
	width, height = image.size
	if layout != "SINGLE":
		CheckSize(width, height, layout)
	pixels = np.empty((height, width, 4), dtype=np.float32)
	image.pixels.foreach_get(pixels.ravel())
	if layout == "SINGLE":
		yield "front", pixels
	else:
		yield from Panels(pixels, layout)


def Thumbnails(source, layout, icons):
	"""Fill Blender preview icons from a local reference, keeping the original aspect ratios."""
	# A private image reads the current disk contents without changing any open image in the artist's file.
	image = bpy.data.images.load(str(source), check_existing=False)
	try:
		for side, panel in Views(image, layout):
			# Fit the complete crop inside a square icon, padding the shorter axis with transparent pixels.
			height, width = panel.shape[:2]
			size = 128
			scale = size / max(width, height)
			w, h = max(1, round(width * scale)), max(1, round(height * scale))
			x, y = (size - w) // 2, (size - h) // 2
			pixels = np.zeros((size, size, 4), dtype=np.float32)
			cols = ((np.arange(w) + 0.5) * width / w).astype(int)
			rows = ((np.arange(h) + 0.5) * height / h).astype(int)
			pixels[y:y+h, x:x+w] = panel[rows[:, None], cols]
			icon = icons.new(side)
			icon.image_size = (size, size)
			icon.image_pixels_float = pixels.ravel()
	finally:
		bpy.data.images.remove(image)


def Split(image, layout, folder):
	"""Write the sheet's four panels directly into the new job folder."""
	# Only job snapshots need full-resolution PNGs.
	paths = {}
	for side, panel in Views(image, layout):
		with Image(panel) as view:
			paths[side] = side + ".png"
			view.file_format = "PNG"
			view.save(filepath=str(folder / paths[side]))
	return paths


@contextmanager
def StudioLighting(shading):
	"""Keep the viewport's studio light camera-relative for the duration of a turnaround."""
	# Scene lights and world environments stay fixed as the camera orbits. Use the selected studio instead.
	fields = ()
	if shading.type == "SOLID" and shading.light == "STUDIO":
		fields = ("use_world_space_lighting", "show_shadows")
	elif shading.type == "MATERIAL":
		fields = ("use_scene_lights", "use_scene_world", "use_studiolight_view_rotation")
	elif shading.type == "RENDERED":
		fields = ("use_scene_lights_render", "use_scene_world_render", "use_studiolight_view_rotation")

	# Both lighting orientation flags are labelled World Space Lighting in Blender, despite their different Python names.
	enabled = [field for field in fields if getattr(shading, field)]
	try:
		for field in enabled:
			setattr(shading, field, False)
		yield
	finally:
		for field in enabled:
			setattr(shading, field, True)


@contextmanager
def Render(context, layout, size=1024):
	"""Frame the visible evaluated surfaces at one scale without changing the artist's scene."""
	# Use the invoking viewport for both framing and drawing. A sidebar's region is not a render target.
	graph = context.evaluated_depsgraph_get()
	viewport = context.space_data
	region = next(region for region in context.area.regions if region.type == "WINDOW")
	points = []
	for instance in graph.object_instances:
		obj = instance.object
		if not instance.show_self or obj.type not in {"MESH", "CURVE", "SURFACE", "FONT", "META"}:
			continue

		# The graph includes objects outside Local View. Test the instancer, not the source object, which may live outside the view layer.
		owner = instance.parent if instance.is_instance else obj
		if not owner.original.visible_get(view_layer=context.view_layer, viewport=viewport):
			continue
		if obj.type == "MESH" and not obj.data.vertices:
			continue
		points.extend(instance.matrix_world @ Vector(corner) for corner in obj.bound_box)
	if not points:
		raise ValueError("No visible surfaces to copy")

	# Fit a square at a common scale. The subject is two spans down the view's -Z axis, with clip planes at one and three spans.
	low = Vector([min(axis) for axis in zip(*points)])
	high = Vector([max(axis) for axis in zip(*points)])
	centre = (low + high) * 0.5
	scale = max(high - low) * 1.1
	if scale <= 0:
		raise ValueError("Visible surfaces have zero extent")
	projection = Matrix.Diagonal((2 / scale, 2 / scale, -1 / scale, 1))
	projection[2][3] = -2

	# Draw through Blender's viewport engine so shading and visibility come from this space, without moving the artist's view.
	columns, rows = LAYOUTS[layout]
	pixels = np.empty((rows * size, columns * size, 4), dtype=np.float32)
	overlays = viewport.overlay.show_overlays
	target = gpu.types.GPUOffScreen(size, size)
	try:
		# Omit editing aids such as selection outlines, object origins and the grid from the reference.
		viewport.overlay.show_overlays = False
		with StudioLighting(viewport.shading):
			for side, panel in Panels(pixels, layout):
				# Local -Z looks at the subject; local Y stays upright in world Z.
				direction = Vector(DIRECTIONS[side])
				camera = (-direction).to_track_quat("-Z", "Y").to_matrix().to_4x4()
				camera.translation = centre + direction * (2 * scale)
				target.draw_view3d(context.scene, context.view_layer, viewport, region, camera.inverted(), projection, do_color_management=True)
				with target.bind():
					buffer = gpu.state.active_framebuffer_get().read_color(0, 0, size, size, 4, 0, "FLOAT")
					panel[:] = np.frombuffer(buffer, dtype=np.float32).reshape(panel.shape)
	finally:
		viewport.overlay.show_overlays = overlays
		target.free()

	# Keep only the assembled image alive during the clipboard operation.
	with Image(pixels) as sheet:
		yield sheet
