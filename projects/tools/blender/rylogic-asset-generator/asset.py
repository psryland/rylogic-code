"""Static mesh approval and verified texture transfer for Rylogic Asset Generator."""

import json
import struct

import bpy
from mathutils.kdtree import KDTree


def Import(context, path, name):
	"""Import a self-contained Studio GLB into its own top-level collection."""
	# Downloaded models must not refer to local files on the artist's machine.
	with path.open("rb") as stream:
		magic, version, size, length, kind = struct.unpack("<4sIII4s", stream.read(20))
		if magic != b"glTF" or version != 2 or size != path.stat().st_size or kind != b"JSON" or length > size - 20:
			raise ValueError("Expected a glTF 2 binary model")
		data = json.loads(stream.read(length))
		if len(data.get("scenes", [])) != 1:
			raise ValueError("Expected one Studio scene per GLB")
		if any("uri" in item for key in ("buffers", "images") for item in data.get(key, [])):
			raise ValueError("Model must embed all buffers and images in the GLB")

	# Import beside the draft, never under a collection the artist may hide or delete.
	layer = context.view_layer
	active = layer.active_layer_collection
	collection = bpy.data.collections.new(name)
	context.scene.collection.children.link(collection)
	complete = False
	try:
		# Blender puts single-scene GLBs directly in the active collection.
		layer.active_layer_collection = layer.layer_collection.children[collection.name]
		options = {"import_pack_images": True}

		# Blender 4.4 added the option to skip glTF extras. Older importers reject the keyword.
		if "import_scene_extras" in bpy.ops.import_scene.gltf.get_rna_type().properties:
			options["import_scene_extras"] = False
		if "FINISHED" not in bpy.ops.import_scene.gltf(filepath=str(path), **options):
			raise ValueError("Blender could not import the downloaded model")
		layer.update()

		# Selection can include imported transform nodes, so identify meshes by ownership instead.
		meshes = [obj for obj in collection.all_objects if obj.type == "MESH"]
		if not meshes:
			raise ValueError("The downloaded model contains no meshes")
		complete = True
		return collection, meshes
	finally:
		layer.active_layer_collection = active
		if not complete:
			bpy.data.collections.remove(collection)


def Snapshot(context, folder, keep_uv):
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
			if keep_uv:
				# UVs belong to corners. Reverse them with the winding on mirrored parts.
				if not mesh.uv_layers.active:
					raise ValueError(f"{obj.name} needs an active UV map to keep original UVs")
				source_uv = mesh.uv_layers.active.data
				target_uv = copy.uv_layers.new().data
				for face, tri in zip(copy.polygons, mesh.loop_triangles, strict=True):
					loops = tuple(tri.loops)
					for target, original in zip(face.loop_indices, loops[::-1] if matrix.is_negative else loops, strict=True):
						target_uv[target].uv = source_uv[original].uv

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
	return {obj.session_uid for obj in objects}


def Transfer(approved, returned):
	"""Match oriented triangles in world space, transferring only per-corner UVs and material assignments."""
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
	# Studio import skips normalization, so a changed scale or translation is a mismatch.
	faces = {}
	for obj in returned:
		mesh = obj.data
		if len(mesh.uv_layers) != 1:
			raise ValueError("Expected one UV map per textured mesh")
		uv = mesh.uv_layers[0].data
		for tri in mesh.loop_triangles:
			key, start = Key(obj.matrix_world @ mesh.vertices[i].co for i in tri.vertices)
			if key in faces:
				raise ValueError("Duplicate triangle in texture result")
			if tri.material_index >= len(mesh.materials) or not mesh.materials[tri.material_index]:
				raise ValueError("Missing texture material")
			values = [tuple(uv[i].uv) for i in tri.loops]
			faces[key] = (mesh.materials[tri.material_index], values[start:] + values[:start])

	# Apply data to the private snapshot only. No returned vertex or object enters the final file.
	for obj in approved:
		mesh = obj.data
		uv = (mesh.uv_layers.active or mesh.uv_layers.new(name="UVMap")).data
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


def Package(folder, returned, units, *, generated=None):
	"""Pack a directly generated collection or transfer textures to the approved mesh snapshot, saved with the source scene's 'units'."""
	# Keep the editing scene, selection, and unrelated datablocks out of the output.
	collections = (bpy.data.scenes, bpy.data.collections, bpy.data.objects, bpy.data.meshes, bpy.data.materials, bpy.data.images,
		bpy.data.textures, bpy.data.cameras, bpy.data.lights, bpy.data.armatures, bpy.data.actions, bpy.data.node_groups)
	before = {item for group in collections for item in group}
	try:
		if generated is not None:
			# Preserve the downloaded hierarchy, UVs and materials without copying or matching triangles.
			scene = bpy.data.scenes.new("Generated")
			scene.collection.children.link(generated)
		else:
			# A separately textured result must still match the artist's approved surfaces.
			with bpy.data.libraries.load(str(folder / "approved.blend")) as (available, target):
				target.scenes = available.scenes
			scene, = target.scenes
			Transfer(list(scene.objects), returned)

		# Both paths hold coordinates in the source scene's Blender units, so keep its unit system and scale to preserve physical size.
		for name in ("system", "system_rotation", "length_unit", "mass_unit", "time_unit", "temperature_unit", "scale_length", "use_separate"):
			setattr(scene.unit_settings, name, getattr(units, name))

		# The GLB importer packs embedded images. Never publish missing maps or external dependencies.
		for obj in scene.objects:
			if obj.type != "MESH":
				continue
			if not obj.data.materials:
				raise ValueError("Expected textured meshes")
			for material in obj.data.materials:
				images = [node.image for node in material.node_tree.nodes if node.type == "TEX_IMAGE"] if material and material.node_tree else []
				if not images or any(not image or not image.packed_file for image in images):
					raise ValueError("Expected a material with packed texture maps")
		bpy.data.libraries.write(str(folder / "asset.blend"), {scene}, compress=True)
	finally:
		bpy.data.batch_remove([item for group in collections for item in group if item not in before])
