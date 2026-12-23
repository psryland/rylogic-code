"""Static mesh approval and verified texture transfer for Rylogic Asset Generator."""

import json
import struct

import bpy
from mathutils import Vector
from mathutils.kdtree import KDTree


def Import(path):
	"""Import a self-contained GLB and return only the newly created mesh objects."""
	# Downloaded models must not refer to local files on the artist's machine.
	with path.open("rb") as stream:
		magic, version, size, length, kind = struct.unpack("<4sIII4s", stream.read(20))
		if magic != b"glTF" or version != 2 or size != path.stat().st_size or kind != b"JSON" or length > size - 20:
			raise ValueError("Expected a glTF 2 binary model")
		data = json.loads(stream.read(length))
		if any("uri" in item for key in ("buffers", "images") for item in data.get(key, [])):
			raise ValueError("Model must embed all buffers and images in the GLB")

	# Selection can include imported transform nodes, so identify objects by ownership instead.
	before = set(bpy.data.objects)
	if "FINISHED" not in bpy.ops.import_scene.gltf(filepath=str(path), import_pack_images=True):
		raise ValueError("Blender could not import the downloaded model")
	bpy.context.view_layer.update()
	meshes = [obj for obj in bpy.data.objects if obj not in before and obj.type == "MESH"]
	if not meshes:
		raise ValueError("The downloaded model contains no meshes")

	return meshes


def Snapshot(context, folder):
	"""Freeze the selected evaluated surfaces in world coordinates without copying source dependencies."""
	# Read the artist's scene before switching to the isolated export scene.
	objects = [obj for obj in context.selected_objects if obj.type == "MESH"]
	if not objects:
		raise ValueError("Select at least one mesh in Object Mode")
	graph = context.evaluated_depsgraph_get()
	source = context.window.scene
	scene = bpy.data.scenes.new("Approved")
	temporary = [scene]
	seen = set()
	try:
		# Freeze the same triangulation for both the upload and the local asset, including mirrored transforms.
		for obj in objects:
			evaluated = obj.evaluated_get(graph)
			mesh = evaluated.data
			if not mesh.loop_triangles:
				raise ValueError(f"{obj.name} has no surface")
			matrix = evaluated.matrix_world
			indices = [tuple(face.vertices) for face in mesh.loop_triangles]
			if matrix.is_negative:
				indices = [face[::-1] for face in indices]
			copy = bpy.data.meshes.new(obj.name)
			temporary.append(copy)
			copy.from_pydata([matrix @ v.co for v in mesh.vertices], [], indices)

			# Transfer identifies triangles by their stored corner positions across all parts, so reject triangles it can never match
			# one to one (repeated corner positions or the same oriented triangle twice) before anything is uploaded.
			points = [tuple(v.co) for v in copy.vertices]
			for face in copy.polygons:
				corners = [points[i] for i in face.vertices]
				start = corners.index(min(corners))
				key = tuple(corners[start:] + corners[:start])
				if len(set(corners)) != 3 or key in seen:
					raise ValueError(f"{obj.name} has degenerate or duplicate triangles, which texturing cannot map back")
				seen.add(key)
			copy.polygons.foreach_set("use_smooth", [mesh.polygons[t.polygon_index].use_smooth for t in mesh.loop_triangles])
			part = bpy.data.objects.new(obj.name + ".Approved", copy)
			temporary.append(part)
			scene.collection.objects.link(part)

		# The local scene is authoritative; the GLB is only the transport for texturing.
		context.window.scene = scene
		bpy.data.libraries.write(str(folder / "approved.blend"), {scene})
		result = bpy.ops.export_scene.gltf(filepath=str(folder / "approved.glb"), use_active_scene=True, use_selection=False,
			export_format="GLB", export_materials="NONE", export_animations=False)
		if "FINISHED" not in result:
			raise ValueError("Could not export the approved surfaces")
	finally:
		context.window.scene = source
		bpy.data.batch_remove(temporary)


def Transfer(approved, returned, normalize):
	"""Match oriented triangles in world space, transferring only per-corner UVs and material assignments.
	'normalize' is the provider's uniform scale and translation, in glTF Y-up space, applied to the returned model."""
	# UV seams may split vertices and the provider may reorder parts. Index unique approved positions, not vertex IDs.
	points = {tuple(v.co) for obj in approved for v in obj.data.vertices}
	tree = KDTree(len(points))
	for index, point in enumerate(points):
		tree.insert(point, index)
	tree.balance()
	extent = max(max(axis) - min(axis) for axis in zip(*points))
	tolerance = extent * 1e-6

	def Key(coords):
		"""Rotate the lowest point ID to the front without reversing the winding."""
		# Allow float roundoff, never use a nearby face as a substitute for a changed one.
		corners = [tree.find(co) for co in coords]
		ids = tuple(hit[1] for hit in corners)
		if len(set(ids)) != 3 or any(hit[2] > tolerance for hit in corners):
			raise ValueError("Degenerate triangle or moved vertex in texture result")
		start = ids.index(min(ids))
		return ids[start:] + ids[:start], start

	# Reject ambiguous surfaces rather than guessing which side or object owns a texture.
	# Undo the provider's normalization; the glTF importer maps Y-up (x, y, z) to Blender (x, -z, y).
	scale = normalize["scale"]
	tx, ty, tz = normalize["translation"]
	offset = Vector((tx, -tz, ty))
	faces = {}
	for obj in returned:
		mesh = obj.data
		if len(mesh.uv_layers) != 1:
			raise ValueError("Expected one UV map per textured mesh")
		uv = mesh.uv_layers[0].data
		for tri in mesh.loop_triangles:
			key, start = Key((obj.matrix_world @ mesh.vertices[i].co - offset) / scale for i in tri.vertices)
			if key in faces:
				raise ValueError("Duplicate triangle in texture result")
			if tri.material_index >= len(mesh.materials) or not mesh.materials[tri.material_index]:
				raise ValueError("Missing texture material")
			values = [tuple(uv[i].uv) for i in tri.loops]
			faces[key] = (mesh.materials[tri.material_index], values[start:] + values[:start])

	# Apply data to the private snapshot only. No returned vertex or object enters the final file.
	for obj in approved:
		mesh = obj.data
		uv = mesh.uv_layers.new(name="UVMap").data
		slots = {}
		for face in mesh.polygons:
			key, start = Key(mesh.vertices[i].co for i in face.vertices)
			if key not in faces:
				raise ValueError("Texture result changed the approved triangles or winding")
			material, values = faces.pop(key)
			if material not in slots:
				slots[material] = len(slots)
				mesh.materials.append(material)
			face.material_index = slots[material]
			for i, loop in enumerate(face.loop_indices):
				uv[loop].uv = values[(i - start) % 3]
		mesh.update()
	if faces:
		raise ValueError("Texture result contains additional triangles")


def Package(context, folder):
	"""Write an isolated packed scene from the approval snapshot and downloaded textures."""
	# Keep the source scene, selection, and unrelated datablocks out of the output.
	source = context.window.scene
	collections = (bpy.data.scenes, bpy.data.collections, bpy.data.objects, bpy.data.meshes, bpy.data.materials, bpy.data.images,
		bpy.data.textures, bpy.data.cameras, bpy.data.lights, bpy.data.armatures, bpy.data.actions, bpy.data.node_groups)
	before = {item for group in collections for item in group}
	try:
		with bpy.data.libraries.load(str(folder / "approved.blend")) as (available, target):
			target.scenes = available.scenes
		scene, = target.scenes
		context.window.scene = bpy.data.scenes.new("Texture import")
		returned = Import(folder / "model.glb")
		Transfer(list(scene.objects), returned, json.loads((folder / "normalize.json").read_text()))

		# The GLB importer packs embedded images. Never publish missing maps or external dependencies.
		for obj in scene.objects:
			for material in obj.data.materials:
				images = [node.image for node in material.node_tree.nodes if node.type == "TEX_IMAGE"] if material.node_tree else []
				if not images or any(not image or not image.packed_file for image in images):
					raise ValueError("Expected a material with packed texture maps")
		bpy.data.libraries.write(str(folder / "asset.blend"), {scene}, compress=True)
	finally:
		context.window.scene = source
		bpy.data.batch_remove([item for group in collections for item in group if item not in before])
