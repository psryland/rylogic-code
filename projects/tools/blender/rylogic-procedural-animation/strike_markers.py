"""Saved strike controls. Body empties edit the grip; Strike empties edit the head. Both project to tool-head keys."""

import bpy
from bpy.app.handlers import persistent
from mathutils import Matrix, Quaternion, Vector

from . import authoring, strike_path


POSE_FIELDS = ("x", "y", "z", "rx", "ry", "rz")
CONTROL_TAG = "_rylogic_strike_key"
COLLECTION_TAG = "_rylogic_strike_keys"
SAMPLE_COLLECTION_TAG = "_rylogic_strike_sample"
# The Armature datablock's ID property naming the tool instance that the strike editor disabled, so only that change is undone
_SUPPRESSED_TOOL = "_rylogic_suppressed_tool"
_LAST_SELECTION = None


def _ControlPose(item):
	"""Read the control's rigid authored-left pose, without its intentional reflected scale."""
	# Parent inverse matrices and the X scale place right-hand controls without changing the authored pose.
	control = item.control
	if control is None:
		raise ValueError("Strike pose has no empty; Undo its deletion or remove the key from the list")
	if control.type != "EMPTY" or not control.get(CONTROL_TAG) or control.parent is None or control.parent.data != item.id_data:
		raise ValueError("A strike key must reference its own empty parented to the rig")
	if control.scale.x not in (-1.0, 1.0) or tuple(control.scale)[1:] != (1.0, 1.0):
		raise ValueError("Strike key empties must keep their locked unit scale")
	return control.matrix_basis @ Matrix.Diagonal((*control.scale, 1.0))


def _ControlHead(item):
	"""Return the saved control-to-head offset in authored-left coordinates."""
	# The binding is source metadata, so export and Undo do not depend on a live tool or native worker.
	values = item.control_to_head
	return Matrix(tuple(tuple(values[index:index + 4]) for index in range(0, 16, 4)))


def ReadKey(item, pose):
	"""Project the saved control pose to the original authored-left tool-head key."""
	# Body controls move the grip; the saved rigid binding derives the head synchronously without a second pose store.
	matrix = _ControlPose(pose) @ _ControlHead(pose)
	position, rotation, _ = matrix.decompose()
	return strike_path.Key(time=item.time, frame=item.frame, pos=tuple(position), rot=strike_path.ToRotationVector(tuple(rotation)), interpolation=item.interpolation, across=(pose.ax, pose.ay, pose.az))


def BindControls(armature_obj, params):
	"""Place Body editing origins at the configured grip while preserving the existing tool-head keys."""
	# Tool metadata determines the editing origin only; changing tools must not rewrite the authored head path.
	global _LAST_SELECTION
	from . import strike_preview, strike_tool
	settings = armature_obj.data.rylogic_rig.strike
	head = Matrix.Identity(4)
	if not strike_tool.BareHands(params) and (settings.tool_instance is not None or settings.tool_frames is not None):
		# A partially linked tool reports its metadata error rather than silently becoming a bare hand.
		grip, tool_head = strike_preview.ToolFrames(armature_obj, params.hands)
		head = grip.inverted() @ tool_head

	# Saved channels are authored-left inputs; reflect the selected right-hand tool offset into that same coordinate convention.
	mirror = Matrix.Diagonal((-1.0 if params.hands == "right" else 1.0, 1.0, 1.0, 1.0))
	head = mirror @ head @ mirror
	from . import strike_blend
	rebound = False
	for item, pose in zip(params.keys, strike_blend.Selected(params).poses, strict=True):
		match item.frame:
			case "body":
				offset = head
			case "strike":
				offset = Matrix.Identity(4)
			case _:
				raise ValueError(f"Unknown key frame '{item.frame}'")
		previous = _ControlHead(pose)
		if previous == offset:
			continue

		# Keep control * old_offset equal to new_control * new_offset, so rebinding does not move the head key.
		matrix = _ControlPose(pose) @ previous @ offset.inverted()
		pose.control.location = matrix.translation
		pose.control.rotation_quaternion = matrix.to_quaternion()
		pose.control_to_head = tuple(value for row in offset for value in row)
		rebound = True

	# Rebinding can change a selected key's projected head by rounding; that is not a user edit, so it must not move the editing phase.
	if rebound:
		_LAST_SELECTION = _SelectionState(armature_obj)


def ActivityCollection(armature_obj, activity):
	"""Return this activity's saved authoring collection under the rig's Blend Spaces root."""
	# Saved pointers distinguish ownership from Blender's automatically suffixed collection names.
	settings = armature_obj.data.rylogic_rig.strike
	if settings.key_collection is None:
		settings.key_collection = bpy.data.collections.new("Blend Spaces")
	if not _NameMatches(settings.key_collection.name, "Blend Spaces"):
		settings.key_collection.name = "Blend Spaces"
	authoring.LinkCollection(armature_obj, settings.key_collection)
	if activity.key_collection is None:
		activity.key_collection = bpy.data.collections.new(activity.name)
		activity.key_collection[COLLECTION_TAG] = True
	if activity.key_collection.name not in settings.key_collection.children:
		settings.key_collection.children.link(activity.key_collection)
	return activity.key_collection


def _OrganiseTargets(armature_obj, activity):
	"""Group the activity's target surfaces and generated contact with its sample collections."""
	# Surface inputs may be shared or externally grouped; remove only their obsolete top-level helper links.
	from . import strike_surface
	parent = ActivityCollection(armature_obj, activity)
	collection = activity.surface.collection
	if collection is not None:
		if collection.name not in parent.children:
			parent.children.link(collection)
		for previous in (authoring.Collection(armature_obj), armature_obj.data.rylogic_rig.strike.key_collection, bpy.context.scene.collection):
			if collection.name in previous.children and (previous != bpy.context.scene.collection or collection.get(strike_surface.COLLECTION_TAG)):
				previous.children.unlink(collection)

	# The generated arrow belongs to one blend, even when its geometry is shared with another blend.
	target = activity.surface.target
	if target is not None:
		if target.name not in parent.objects:
			parent.objects.link(target)
		for previous in tuple(target.users_collection):
			if previous != parent:
				previous.objects.unlink(target)


def SampleCollection(armature_obj, activity, sample):
	"""Return this sample's saved key collection under its owning activity."""
	# Saved pointers distinguish samples even when their names are duplicated or edited.
	parent = ActivityCollection(armature_obj, activity)
	if sample.key_collection is None:
		sample.key_collection = bpy.data.collections.new(sample.name)
		sample.key_collection[SAMPLE_COLLECTION_TAG] = True
	if sample.key_collection.name not in parent.children:
		parent.children.link(sample.key_collection)
	return sample.key_collection


def _LinkControl(collection, control, key_root):
	"""Move a key between generated collections without changing its transform or unrelated memberships."""
	# Collection membership does not alter parenting, transforms, selection or ordinary Hide state.
	if control.name not in collection.objects:
		collection.objects.link(control)
	for previous in tuple(control.users_collection):
		if previous != collection and (previous == key_root or previous.get(COLLECTION_TAG) or previous.get(SAMPLE_COLLECTION_TAG)):
			previous.objects.unlink(control)


def WriteKey(armature_obj, activity, sample, item, pose, key):
	"""Create or update one saved key control without replacing neighbouring objects or keys."""
	# Controls remain outside the model's export collection, grouped by the sample that owns their inputs.
	collection = SampleCollection(armature_obj, activity, sample)
	if pose.control is None:
		control = bpy.data.objects.new("Strike Key", None)
		collection.objects.link(control)
		control[CONTROL_TAG] = True
		control.parent = armature_obj
		control.rotation_mode = "QUATERNION"
		control.empty_display_type = "PLAIN_AXES"
		control.empty_display_size = 0.035
		control.show_in_front = True
		control.hide_render = True
		control.lock_scale = (True, True, True)
		pose.control = control
	control = pose.control
	_LinkControl(collection, control, armature_obj.data.rylogic_rig.strike.key_collection)
	item.time, item.frame, item.interpolation = key.time, key.frame, key.interpolation
	pose.ax, pose.ay, pose.az = key.across
	pose.control_version = 1
	matrix = Matrix.LocRotScale(Vector(key.pos), Quaternion(strike_path.FromRotationVector(key.rot)), None) @ _ControlHead(pose).inverted()
	control.location = matrix.translation
	control.rotation_quaternion = matrix.to_quaternion()


def RemoveKey(item):
	"""Remove only the generated empty owned by a deleted key."""
	# A missing empty is removable too, so accidental object deletion can be repaired through the key list.
	control = item.control
	if control is not None:
		if not control.get(CONTROL_TAG):
			raise ValueError("Refusing to delete an object that is not a generated Strike Key")
		bpy.data.objects.remove(control, do_unlink=True)


def RemoveSample(sample):
	"""Delete a sample's generated keys and its empty collection, preserving unrelated contents."""
	# Explicit deletion owns cleanup; user-added objects or child collections must remain intact.
	for pose in sample.poses:
		RemoveKey(pose)
	collection = sample.key_collection
	if collection is not None and collection.get(SAMPLE_COLLECTION_TAG) and not collection.objects and not collection.children:
		bpy.data.collections.remove(collection)


def RemoveActivity(activity):
	"""Delete an activity's generated controls and its empty collection, preserving any unrelated collection contents."""
	# Explicit activity deletion owns cleanup; hiding or unloading the add-on never removes saved authoring objects.
	for sample in activity.params_strike.samples:
		RemoveSample(sample)
	collection = activity.key_collection
	if collection is not None and collection.get(COLLECTION_TAG) and not collection.objects and not collection.children:
		bpy.data.collections.remove(collection)


def SyncFrames(armature_obj, params, frames):
	"""Place controls in their phase-specific body/strike frames without changing the authored tool-head keys."""
	# Changing an editing origin preserves the head input; ordinary frame placement never writes source poses.
	BindControls(armature_obj, params)

	# A reflected parent frame and reflected object scale mirror the complete pose while keeping a proper world rotation.
	right = params.hands == "right"
	mirror = Matrix.Diagonal((-1.0 if right else 1.0, 1.0, 1.0, 1.0))
	parent_inverse = armature_obj.matrix_world.inverted()
	from . import strike_blend
	for item, pose, (body, strike) in zip(params.keys, strike_blend.Selected(params).poses, frames, strict=True):
		control = pose.control
		if control is None:
			raise ValueError("A strike key empty is missing; Undo its deletion or remove the key")
		match item.frame:
			case "body":
				frame = body
			case "strike":
				frame = strike
			case _:
				raise ValueError(f"Unknown key frame '{item.frame}'")
		placement = parent_inverse @ frame @ mirror
		if control.matrix_parent_inverse != placement:
			control.matrix_parent_inverse = placement
		scale = Vector((-1.0 if right else 1.0, 1.0, 1.0))
		if control.scale != scale:
			control.scale = scale


def SyncActivityControls(armature_obj):
	"""Keep authoring groups, generated names and active-control visibility aligned with their owning activities."""
	# Reserve viewport disabling for activity filtering, leaving ordinary H/Alt-H state and its undo history intact.
	from . import strike_tool
	rig = armature_obj.data.rylogic_rig
	tool = rig.strike.tool_instance
	active = strike_tool.ActiveStrike(armature_obj)

	# Keep the linked instance for other strikes without displaying it beside bare fists. Only a disabling made here is undone, so the artist's own
	# disabling survives, and a replaced or released instance gets its visibility back. The marker lives on the Armature datablock beside 'tool_instance',
	# so any object sharing that datablock can restore it.
	suppress = tool is not None and tool.instance_type == "COLLECTION" and (active is None or strike_tool.BareHands(active))
	suppressed = armature_obj.data.get(_SUPPRESSED_TOOL)
	if suppressed is not None and (suppressed != tool or not suppress):
		suppressed.hide_viewport = False
		suppressed = None
		del armature_obj.data[_SUPPRESSED_TOOL]
	if suppress and suppressed is None and not tool.hide_viewport:
		tool.hide_viewport = True
		armature_obj.data[_SUPPRESSED_TOOL] = tool

	# Only the edited sample exposes selectable controls.
	for index, activity in enumerate(rig.activities):
		if activity.key_collection is not None or activity.surface.collection is not None or activity.surface.target is not None:
			_OrganiseTargets(armature_obj, activity)
		if activity.key_collection is not None and not _NameMatches(activity.key_collection.name, activity.name):
			activity.key_collection.name = activity.name
		params = activity.params_strike
		key_digits = len(str(len(params.keys)))
		for sample_index, sample in enumerate(params.samples):
			if sample.key_collection is not None and not _NameMatches(sample.key_collection.name, sample.name):
				sample.key_collection.name = sample.name
			for key_index, (item, pose) in enumerate(zip(params.keys, sample.poses, strict=True)):
				if pose.control is not None:
					# Outliner sorts names alphabetically; phase order must precede Hand/Head labels and rounded display times.
					name = f"{key_index + 1:0{key_digits}d} {activity.name} {sample.name} {'Hand' if item.frame == 'body' else 'Head'} Key {item.time:.1%}"
					if not _NameMatches(pose.control.name, name):
						pose.control.name = name
					disabled = index != rig.active_activity or activity.type != "strike" or sample_index != params.active_samples or params.blend_mode != "EDIT"
					if disabled and bpy.context.active_object == pose.control:
						pose.control.select_set(False)
						bpy.context.view_layer.objects.active = armature_obj
					if pose.control.hide_viewport != disabled:
						pose.control.hide_viewport = disabled


def _NameMatches(actual, desired):
	"""Recognise a generated name, including Blender's global-datablock collision suffix."""
	# Another rig or closely spaced phases may need the same label; do not keep renaming its suffixed object on every timer tick.
	suffix = actual.removeprefix(desired + ".")
	return actual == desired or (actual.startswith(desired + ".") and len(suffix) >= 3 and suffix.isdecimal())


def FindKey(armature_obj, obj):
	"""Return the active strike key that owns an object, or None for other selections."""
	# Controls of inactive activities do not silently change the activity being previewed.
	from . import strike_tool
	params = strike_tool.ActiveStrike(armature_obj)
	from . import strike_blend
	return next((index for index, pose in enumerate(strike_blend.Selected(params).poses) if pose.control == obj), None) if params is not None and params.samples else None


def _SelectionState(armature_obj):
	"""Return the selected key's identity and projected input, or None when no active key is selected."""
	# Track input channels, not world placement: target/frame updates are display changes rather than user key edits.
	from . import strike_blend, strike_tool
	obj = bpy.context.active_object
	index = FindKey(armature_obj, obj) if obj is not None else None
	if index is None:
		return None
	params = strike_tool.ActiveStrike(armature_obj)
	return index, obj.as_pointer(), ReadKey(params.keys[index], strike_blend.Selected(params).poses[index])


def FollowSelection(armature_obj):
	"""Select the editing phase when a key is selected or transformed, without pinning ordinary timeline playback."""
	# A changed selection or key input moves the editing phase to that key.
	global _LAST_SELECTION
	from . import strike_tool
	state = _SelectionState(armature_obj)
	if state != _LAST_SELECTION and state is not None:
		index = state[0]
		params = strike_tool.ActiveStrike(armature_obj)
		settings = armature_obj.data.rylogic_rig.strike
		params.active_keys = index
		settings.time = params.keys[index].time
	_LAST_SELECTION = state


def ResetSelection():
	"""Discard identities invalidated by undo, load or add-on reload."""
	global _LAST_SELECTION
	_LAST_SELECTION = None


def MigrateActivity(armature_obj, activity):
	"""Copy legacy shared transforms into independent sample controls once, without saving the document."""
	# Preserve the original empties for the selected sample, including their ordinary Blender selection and Hide state.
	from . import strike_blend
	strike_blend.Ensure(activity)
	params = activity.params_strike
	if params.blend_version >= 2:
		return
	legacy = []
	for item in params.keys:
		# Retired object properties remain readable on the registered key-layout record during this one-time migration.
		control = item.get("control")
		offset = tuple(item.get("control_to_head", tuple(float(r == c) for r in range(4) for c in range(4))))
		if item.get("control_version", 0) >= 1:
			if control is None or control.type != "EMPTY" or not control.get(CONTROL_TAG) or control.parent != armature_obj:
				raise ValueError("A legacy strike key empty is missing or belongs to another rig; Undo its deletion before migrating")
			matrix = control.matrix_basis @ Matrix.Diagonal((*control.scale, 1.0)) @ Matrix(tuple(tuple(offset[i:i + 4]) for i in range(0, 16, 4)))
			position, rotation, _ = matrix.decompose()
			key = strike_path.Key(time=item.time, frame=item.frame, pos=tuple(position), rot=strike_path.ToRotationVector(tuple(rotation)), interpolation=item.interpolation)
		else:
			key = strike_path.Key(time=item.time, frame=item.frame, pos=tuple(item.get(name, 0.0) for name in POSE_FIELDS[:3]), rot=tuple(item.get(name, 0.0) for name in POSE_FIELDS[3:]), interpolation=item.interpolation)
		legacy.append((key, control, offset))
	for sample_index, sample in enumerate(params.samples):
		# Every sample starts with the complete existing path, not blank transforms or references to another sample's objects.
		if sample.poses:
			raise ValueError("Incomplete strike-pose migration; existing sample controls were preserved")
		for item, (key, control, offset) in zip(params.keys, legacy, strict=True):
			pose = sample.poses.add()
			if sample_index == params.active_samples and control is not None:
				pose.control, pose.control_to_head = control, offset
			WriteKey(armature_obj, activity, sample, item, pose, key)
	for item in params.keys:
		# Remove the superseded representation only after every sample owns a complete copy.
		for name in (*POSE_FIELDS, "control", "control_version", "control_to_head"):
			if name in item:
				del item[name]
	params.blend_version = 2


@persistent
def Migrate(*_):
	"""Prepare saved controls and organise existing animation helpers without replacing authored objects."""
	# Migration is an explicit preparation step, never a side effect of pose reads or dependency-graph evaluation.
	from . import strike_blend, strike_surface, strike_tool
	seen = set()
	for obj in bpy.data.objects:
		if obj.type != "ARMATURE" or obj.library is not None or obj.data.library is not None or obj.data.name in seen:
			continue
		seen.add(obj.data.name)
		for activity in obj.data.rylogic_rig.activities:
			# Preserve tuned flat body controls before the new schema is read by preview or export.
			if activity.type == "strike":
				strike_surface.Migrate(obj, activity)
				strike_blend.Ensure(activity)
			params = activity.params_strike
			if activity.type == "strike":
				MigrateActivity(obj, activity)

			# Organise already-converted controls too, preserving their identities, transforms and ordinary Hide state.
			if params.keys:
				for sample in params.samples:
					collection = SampleCollection(obj, activity, sample)
					for pose in sample.poses:
						control = pose.control
						if control is None:
							continue
						if not control.get(CONTROL_TAG) or control.parent != obj:
							raise ValueError("A strike key must reference its own generated empty")
						_LinkControl(collection, control, obj.data.rylogic_rig.strike.key_collection)
		# Adopt existing preview objects and even empty key roots when an older document is loaded.
		settings = obj.data.rylogic_rig.strike
		if settings.key_collection is not None:
			authoring.LinkCollection(obj, settings.key_collection)
		if settings.tool_instance is not None:
			authoring.LinkObject(obj, settings.tool_instance)
		SyncActivityControls(obj)


def Register():
	"""Migrate loaded data and install source-format lifecycle hooks without deleting saved controls on unload."""
	# Blender restricts data access during add-on enable; migrate at the next safe event-loop turn.
	bpy.app.timers.register(Migrate)
	for handlers in (bpy.app.handlers.load_post, bpy.app.handlers.undo_post, bpy.app.handlers.redo_post):
		handlers.append(Migrate)


def Unregister():
	"""Remove lifecycle hooks, leaving the saved key collection intact."""
	if bpy.app.timers.is_registered(Migrate):
		bpy.app.timers.unregister(Migrate)
	for handlers in (bpy.app.handlers.load_post, bpy.app.handlers.undo_post, bpy.app.handlers.redo_post):
		handlers.remove(Migrate)
	ResetSelection()
