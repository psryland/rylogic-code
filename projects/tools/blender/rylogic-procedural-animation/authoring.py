"""Saved scene organisation for animation helpers, kept outside the character's export collection."""

import bpy


def Collection(armature_obj):
	"""Return the rig's saved Animation Authoring root, linked into every scene that contains the rig."""
	# Pointer ownership survives renaming and distinguishes helpers belonging to different rigs.
	rig = armature_obj.data.rylogic_rig
	if rig.authoring_collection is None:
		rig.authoring_collection = bpy.data.collections.new("Animation Authoring")
	root = rig.authoring_collection
	for scene in armature_obj.users_scene:
		# Scenes without the rig must not gain its helpers.
		if root.name not in scene.collection.children:
			scene.collection.children.link(root)
	return root


def LinkCollection(armature_obj, collection):
	"""Move a helper collection under the authoring root, preserving its contents and their transforms."""
	# Other parent links would leave helpers visible through a second branch of the scene hierarchy.
	root = Collection(armature_obj)
	if collection.name not in root.children:
		root.children.link(collection)
	for parent in (bpy.context.scene.collection, *bpy.data.collections):
		if parent != root and collection.name in parent.children:
			parent.children.unlink(collection)


def LinkObject(armature_obj, obj):
	"""Move a local helper object into the authoring root without changing its transform or parent."""
	# A second collection link would leave the helper visible when the authoring root is hidden.
	root = Collection(armature_obj)
	if obj.name not in root.objects:
		root.objects.link(obj)
	for collection in tuple(obj.users_collection):
		if collection != root:
			collection.objects.unlink(obj)


def Visible(armature_obj):
	"""Report whether this view layer shows the rig's authoring root, including its Outliner eye state."""
	# Rigs without saved helpers retain their normal diagnostic overlays.
	root = armature_obj.data.rylogic_rig.authoring_collection
	if root is None:
		return True
	layer = bpy.context.view_layer.layer_collection.children.get(root.name)
	return layer is not None and layer.is_visible
