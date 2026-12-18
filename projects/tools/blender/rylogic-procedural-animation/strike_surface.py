"""Editor-only contacts use evaluated mesh corner normals, including flat faces, sharp edges and custom normals.

Surface checks retain each triangle's side of a sharp boundary. A free point projected exactly onto that boundary uses the nearest triangle.
"""

import bpy
from mathutils import Matrix, Vector
from mathutils.bvhtree import BVHTree
from mathutils.geometry import barycentric_transform

from . import authoring

COLLECTION_TAG = "rylogic_strike_surface"


def Settings(armature_obj):
	"""Return the active strike activity's contact-surface settings."""
	# Surface ownership follows the activity, so different blows never share a test domain implicitly.
	rig = armature_obj.data.rylogic_rig
	if not 0 <= rig.active_activity < len(rig.activities) or rig.activities[rig.active_activity].type != "strike":
		raise ValueError("Select a strike activity")
	return rig.activities[rig.active_activity].surface


def Create(context, armature_obj):
	"""Create a contact empty for the assigned surfaces, creating a default curved patch only when no collection is assigned."""
	# An existing surface is an authored input, not a disposable preview object.
	settings = Settings(armature_obj)
	if settings.target is not None:
		raise ValueError("This activity already has a contact target")
	if settings.collection is not None:
		# User-supplied meshes retain their transforms, parenting, display settings and ownership.
		vertices, _, _ = Geometry(armature_obj)
		point = vertices[0]
		collection = settings.collection
		display_size = 0.05
	else:
		# The default is ordinary editable geometry, not a patch translated by hidden depth settings.
		collection, point, reach = _CreatePatch(armature_obj)
		settings.collection = collection
		display_size = 0.15 * reach
	target = bpy.data.objects.new(f"{collection.name} Contact", None)
	collection.objects.link(target)
	target.parent = armature_obj
	target.empty_display_type = "SINGLE_ARROW"
	target.empty_display_size = display_size
	target.rotation_mode = "QUATERNION"
	target.lock_rotation = target.lock_scale = (True, True, True)
	target.location = armature_obj.matrix_world.inverted() @ point
	settings.target = target
	from . import strike_markers
	strike_markers.SyncActivityControls(armature_obj)
	Sync(armature_obj)
	return target


def _CreatePatch(armature_obj):
	"""Create an editable default target patch and return its collection, initial world contact and scale."""
	# Dimensions come from the rig rather than an assumed character size.
	from . import rig_desc, strike_tool
	frames = strike_tool.Frames(armature_obj, strike_tool.ActiveStrike(armature_obj))
	scale = rig_desc.ModelSpace(armature_obj).scale
	reach = frames.reach
	height = (armature_obj.matrix_world.inverted() @ frames.shoulder).z * scale
	profile = [(0, height + 0.25 * reach), (0, height - 0.15 * reach), (0.05 * reach, height - 0.55 * reach), (0.25 * reach, height - 0.9 * reach), (0.65 * reach, height - reach)]
	vertices = [(x / scale, y / scale, z / scale) for y, z in profile for x in (-0.4 * reach, 0.4 * reach)]
	faces = [(2 * i, 2 * i + 1, 2 * i + 3, 2 * i + 2) for i in range(len(profile) - 1)]
	rig = armature_obj.data.rylogic_rig
	name = rig.activities[rig.active_activity].name
	collection = bpy.data.collections.new(f"{name} Contact Surface")
	collection[COLLECTION_TAG] = True
	authoring.LinkCollection(armature_obj, collection)
	mesh = bpy.data.meshes.new(f"{name} Contact Surface")
	mesh.from_pydata(vertices, [], faces)
	mesh.update()
	for polygon in mesh.polygons:
		# Interpolated geometric normals describe the smooth bend between the upright and lower regions.
		polygon.use_smooth = True
	obj = bpy.data.objects.new(mesh.name, mesh)
	collection.objects.link(obj)
	obj.parent = armature_obj
	obj.display_type = "WIRE"
	obj.hide_render = True
	obj.location.y = -reach / scale
	bpy.context.view_layer.update()
	return collection, obj.matrix_world @ Vector(vertices[2]), reach


def Migrate(armature_obj, activity):
	"""Adopt the saved patch at its current position without copying geometry or changing sample points."""
	# Retired RNA pointers remain in saved ID properties; an unset saved pointer can be an empty property group.
	settings = activity.surface
	obj = settings.get("mesh")
	if obj:
		# Reuse the generated collection when possible, preserving the original mesh and all authored transforms.
		collection = next((item for item in obj.users_collection if item.get(COLLECTION_TAG)), None)
		if collection is None:
			collection = bpy.data.collections.new(f"{activity.name} Target Surfaces")
			collection[COLLECTION_TAG] = True
			authoring.LinkCollection(armature_obj, collection)
			collection.objects.link(obj)
		settings.collection = collection
		obj.lock_location = obj.lock_rotation = obj.lock_scale = (False, False, False)
		if settings.target is not None:
			# The contact belongs to the rig, not to one particular member of the target collection.
			world = settings.target.matrix_world.copy()
			settings.target.parent = armature_obj
			settings.target.matrix_parent_inverse = Matrix.Identity(4)
			settings.target.matrix_world = world
	for name in ("mesh", "near_distance", "far_distance", "distance"):
		if name in settings:
			del settings[name]


def Remove(activity):
	"""Delete the generated contact and empty helper collections, retaining the user's target meshes."""
	# Collections are geometry inputs; deleting an activity must not delete their authored contents.
	collections = set()
	obj = activity.surface.target
	if obj is not None:
		collections.update(obj.users_collection)
		bpy.data.objects.remove(obj, do_unlink=True)
	for collection in collections:
		if collection.get(COLLECTION_TAG) and not collection.objects and not collection.children:
			bpy.data.collections.remove(collection)


def Meshes(settings):
	"""Return mesh members of the assigned target collection, including nested collections."""
	# Non-mesh collection members, including the contact arrow, do not supply target geometry.
	return [obj for obj in settings.collection.all_objects if obj.type == "MESH"] if settings.collection is not None else []


def Geometry(armature_obj, visible_only=False):
	"""Return world vertices, triangles and three split corner normals per evaluated triangle."""
	# Each mesh contributes its own evaluated transform and modifiers; no common parent or depth range is required.
	vertices, triangles, normals = [], [], []
	for obj in Meshes(Settings(armature_obj)):
		if visible_only and not obj.visible_get():
			continue
		if obj.mode == "EDIT":
			obj.update_from_editmode()
		evaluated = obj.evaluated_get(bpy.context.evaluated_depsgraph_get())
		mesh = evaluated.to_mesh()
		try:
			# The inverse transpose keeps normals perpendicular under nonuniform surface scaling.
			mesh.calc_loop_triangles()
			start = len(vertices)
			normal_matrix = evaluated.matrix_world.to_3x3().inverted().transposed()
			vertices.extend(evaluated.matrix_world @ vertex.co for vertex in mesh.vertices)
			normals.extend(tuple((normal_matrix @ mesh.corner_normals[loop].vector).normalized() for loop in triangle.loops) for triangle in mesh.loop_triangles)
			triangles.extend(tuple(start + index for index in triangle.vertices) for triangle in mesh.loop_triangles)
		finally:
			# Evaluated meshes are temporary even when invalid geometry stops preview.
			evaluated.to_mesh_clear()
	if not triangles or any((vertices[b] - vertices[a]).cross(vertices[c] - vertices[a]).length_squared < 1e-16 for a, b, c in triangles):
		raise ValueError("The target collection needs meshes with non-degenerate faces")
	return vertices, triangles, normals


def Tree(geometry):
	"""Return a search tree over 'geometry' that can be reused for any number of 'Contact' queries on the same geometry."""
	# The tree covers the triangles only; normals are interpolated by 'Contact'.
	vertices, triangles, _ = geometry
	return BVHTree.FromPolygons(vertices, triangles, all_triangles=True)


def Contact(geometry, desired, tree=None, hint=None):
	"""Project a world point onto the patch and return its interpolated outward unit normal. 'tree' is from 'Tree(geometry)', built when None.
	Where the projected point is shared by several triangles, such as on a sharp edge, 'hint' selects the side whose normal is closest to it."""
	# Projection constrains the contact to the actual mesh, including its finite boundary.
	tree = Tree(geometry) if tree is None else tree
	point, face_normal, index, _ = tree.find_nearest(desired)
	if point is None:
		raise ValueError("The contact surface has no projectable face")
	if hint is None:
		return _TriangleContact(geometry, point, index, face_normal)

	# Triangles touching the projected point are equally near; the hint keeps the chosen side of a sharp edge or corner.
	candidates = [_TriangleContact(geometry, point, other, other_normal) for _, other_normal, other, _ in tree.find_nearest_range(point, 1e-6)]
	return max(candidates or [_TriangleContact(geometry, point, index, face_normal)], key=lambda contact: contact[1].dot(hint))


def _TriangleContact(geometry, point, index, face_normal):
	"""Return a contact on a known triangle, preserving its side of a sharp boundary."""
	# Face-corner normals retain flat shading, sharp edges and authored custom normals.
	vertices, triangles, normals = geometry
	a, b, c = triangles[index]
	normal = barycentric_transform(point, vertices[a], vertices[b], vertices[c], *normals[index])
	if normal.length_squared < 1e-12:
		raise ValueError("The contact surface has cancelling normals; check face winding")
	normal.normalize()
	if normal.dot(face_normal) < 0:
		normal.negate()
	return point, normal


def RayContact(armature_obj, origin, direction):
	"""Return the first world-space patch intersection, or None without changing the contact."""
	# Ray-test only the evaluated target patch, so unrelated scene meshes cannot become contact targets.
	geometry = Geometry(armature_obj, visible_only=True)
	tree = Tree(geometry)
	point, _, _, _ = tree.ray_cast(origin, direction)
	# Validate the normal and use the same projected position that synchronization will save.
	return Contact(geometry, point, tree)[0] if point is not None else None


def Sync(armature_obj, desired=None, normal=None):
	"""Constrain the contact to the collection's geometry, optionally at a desired world point; return point/normal or None without targets.
	At a point shared by several triangles, the side nearest 'normal' is chosen, or the side the contact already faces when 'normal' is None."""
	# Synchronization changes only the contact arrow, never any of the user's target meshes.
	settings = Settings(armature_obj)
	if settings.collection is None and settings.target is None:
		return None
	if settings.collection is None or settings.target is None or settings.target.parent != armature_obj:
		raise ValueError("Assign target surfaces and create a contact parented to the rig")
	if settings.target.matrix_parent_inverse != Matrix.Identity(4):
		raise ValueError("The contact target needs an identity parent inverse")
	bpy.context.view_layer.update()
	hint = settings.target.matrix_world.to_3x3().col[2] if normal is None else normal
	point, normal = Contact(Geometry(armature_obj), settings.target.matrix_world.translation if desired is None else desired, hint=hint)
	local = armature_obj.matrix_world.inverted() @ point
	if (settings.target.location - local).length_squared > 1e-14:
		settings.target.location = local
	rotation = (armature_obj.matrix_world.to_3x3().inverted() @ normal).to_track_quat("Z", "Y")
	if settings.target.rotation_quaternion.rotation_difference(rotation).angle > 1e-6:
		settings.target.rotation_quaternion = rotation
	return point, normal


def Samples(armature_obj):
	"""Return distinct corner and triangle-centre contacts, including both sides of sharp edges."""
	# Finite sampling exposes failures; it does not certify every continuous point on the patch.
	Sync(armature_obj)
	geometry = Geometry(armature_obj)
	vertices, triangles, _ = geometry
	seen = set()
	for index, triangle in enumerate(triangles):
		# Keep the owning triangle: a nearest-face query at a shared vertex can choose the wrong normal.
		a, b, c = (vertices[i] for i in triangle)
		face_normal = (b - a).cross(c - a).normalized()
		for desired in (a, b, c, (a + b + c) / 3):
			# Shared smooth corners need one test, but sharp corners retain each distinct direction.
			point, normal = _TriangleContact(geometry, desired, index, face_normal)
			key = tuple(point), tuple(normal)
			if key not in seen:
				seen.add(key)
				yield point, normal


# Marks objects hidden by activity filtering. The mark is saved with the object, so the author's own hide state is never changed.
FILTER_HIDDEN_KEY = "rylogic_activity_hidden"


def Visibility(armature_obj):
	"""Hide the contact patches and targets of inactive activities, and show those of the active activity that this filtering hid."""
	# Per-object hiding does not hide unrelated user geometry or require selection changes.
	rig = armature_obj.data.rylogic_rig
	visible = {}
	for index, activity in enumerate(rig.activities):
		for obj in [*Meshes(activity.surface), activity.surface.target]:
			if obj is not None:
				visible[obj] = visible.get(obj, False) or index == rig.active_activity
	for obj, show in visible.items():
		if obj.name not in bpy.context.view_layer.objects:
			continue

		# Only undo hiding done here; objects the author hid or showed directly keep that state.
		if show:
			if obj.get(FILTER_HIDDEN_KEY):
				del obj[FILTER_HIDDEN_KEY]
				obj.hide_set(False)
		elif not obj.get(FILTER_HIDDEN_KEY) and not obj.hide_get():
			obj[FILTER_HIDDEN_KEY] = True
			obj.hide_set(True)
