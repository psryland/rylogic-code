"""Author independent trajectory/body samples within one activity; interpolation belongs exclusively to the native runtime."""

import bpy
from mathutils import Vector


def Fields():
	"""Return the generated scalar fields of one native strike sample."""
	# Import lazily because property generation loads before the authoring modules.
	from . import props
	return [item for field in props.ACTIVITY_FIELDS["strike"] if field.name == "samples" for item in field.fields if item.kind != "list"]


def _MigrateFootOffsets(record):
	"""Replace saved symmetric staggering once without changing either foot's intended contact."""
	# Raw ID properties retain retired RNA fields after the add-on reloads.
	if "stagger" not in record:
		return
	record["striking_foot_offset"] = -record["stagger"]
	record["opposite_foot_offset"] = record["stagger"]
	del record["stagger"]


def Ensure(activity):
	"""Migrate saved body controls once, preserving their current stance/contact and leaving the document unsaved."""
	# Old RNA values remain in the ID-property dictionary after their declarations are retired.
	params = activity.params_strike
	if params.body_motion_version < 1:
		# The old wind-up field measured backward lean; preserve its pose while adopting a common forward-positive convention.
		records = params.samples if params.blend_version >= 1 else [params]
		for record in records:
			record["windup_lean"] = -record.get("windup_lean", 0.15)
			if "max_stoop" in record:
				del record["max_stoop"]
		params.body_motion_version = 1
	if params.blend_version < 1:
		# Convert the retired flat stance before moving the complete body controls into their first sample.
		_MigrateFootOffsets(params)
		params["follow_lean"] = params.get("lean", 0.25)
		params["windup_spacing"] = params["follow_spacing"] = params.get("spacing", 0.3)
		params["windup_twist"] = params["follow_twist"] = params.get("twist", 0.4)
		params["follow_side_bend"] = params.get("side_bend", 0.0)
		params["follow_crouch"] = params.get("crouch", 0.08)
		sample = params.samples[0] if params.samples else params.samples.add()
		for field in Fields():
			if field.name not in ("x", "y", "z"):
				setattr(sample, field.name, params.get(field.name, getattr(sample, field.name)))
		sample.name = "Initial pose"
		surface = activity.surface
		if surface.collection is not None and surface.target is not None:
			# Migration reads the saved target transform without moving the patch or changing selection.
			point = surface.target.matrix_world.translation
			sample.x, sample.y, sample.z = point
			sample.has_surface = True
		for field in Fields():
			if field.name not in ("x", "y", "z") and field.name in params:
				del params[field.name]
		params.blend_version = 1

	# Already-independent samples keep their own tuned foot positions and all existing key objects.
	for sample in params.samples:
		_MigrateFootOffsets(sample)
		# Seed each missing phase from this sample's contact value without overwriting later edits, including zero.
		if "windup_spacing" not in sample:
			sample.windup_spacing = sample.spacing
		if "follow_spacing" not in sample:
			sample.follow_spacing = sample.spacing
		if "windup_twist" not in sample:
			sample.windup_twist = sample.twist
		if "follow_twist" not in sample:
			sample.follow_twist = sample.twist
		if "follow_lean" not in sample:
			sample.follow_lean = sample.lean
		if "follow_side_bend" not in sample:
			sample.follow_side_bend = sample.side_bend
		if "follow_crouch" not in sample:
			sample.follow_crouch = sample.crouch
		for name in ("surface_distance", "surface_point"):
			if name in sample:
				del sample[name]


def Selected(params):
	"""Return the explicitly selected sample, failing visibly if authoring state is invalid."""
	# Invalid selection must not silently edit or preview another sample.
	if not 0 <= params.active_samples < len(params.samples):
		raise ValueError("Select a blend-space sample")
	return params.samples[params.active_samples]


def Pick(armature_obj, origin, direction, new_sample=False):
	"""Pick a synchronized surface: add a sample, move the edited sample, or only move the blend-test target. A miss changes nothing."""
	# Query before changing data so misses, duplicate points and cancellation cannot leave half-created samples.
	from . import strike_surface
	rig = armature_obj.data.rylogic_rig
	activity = rig.activities[rig.active_activity]
	params = activity.params_strike
	point = strike_surface.RayContact(armature_obj, origin, direction)
	if point is None:
		return False
	match params.blend_mode:
		case "EDIT":
			store_sample = True
		case "PREVIEW":
			store_sample = new_sample
		case _:
			raise ValueError(f"Unknown blend-space mode '{params.blend_mode}'")
	existing = Selected(params) if params.samples else None
	if store_sample:
		# Testing may visit an authored point, but two saved samples cannot own the same contact.
		if existing is None and not new_sample:
			raise ValueError("Add a blend-space sample first")
		for index, sample in enumerate(params.samples):
			if Vector((sample.x, sample.y, sample.z)) == point and (new_sample or sample != existing):
				raise ValueError(f"Sample {index + 1} already occupies this contact; select it instead")

	# The surfaces own projection and normals; only a successful pick commits the selected sample's position.
	surface = activity.surface
	point, _ = strike_surface.Sync(armature_obj, point)
	if not store_sample:
		return True

	# Copy controls before appending, because adding a collection item can invalidate an older item wrapper.
	values = {field.name: getattr(existing, field.name) for field in Fields()} if existing is not None else {}
	from . import strike_markers, strike_tool
	keys = strike_tool.ReadKeys(params) if new_sample and params.keys else []
	sample = params.samples.add() if new_sample else existing
	if new_sample:
		# New extrema begin with the selected tuning rather than resetting the authored motion.
		for name, value in values.items():
			setattr(sample, name, value)
		sample.name = f"Sample {len(params.samples)}"
		for item, key in zip(params.keys, keys, strict=True):
			strike_markers.WriteKey(armature_obj, activity, sample, item, sample.poses.add(), key)
	sample.x, sample.y, sample.z = point
	sample.has_surface = True
	params.blend_version = 2
	# The pick already owns the current contact; changing the highlight must not restore another bookmark.
	params["active_samples"] = next(index for index, item in enumerate(params.samples) if item == sample)
	if params.blend_mode != "EDIT":
		params.blend_mode = "EDIT"
	Edit(armature_obj)
	return True


def Edit(armature_obj):
	"""Restore a selected sample's saved contact bookmark and edit its body controls."""
	# Surface bookmarks are editor-only; the activity exports only the model-space point and native body controls.
	from . import strike_markers, strike_surface
	rig = armature_obj.data.rylogic_rig
	activity = rig.activities[rig.active_activity]
	Ensure(activity)
	params = activity.params_strike
	active = bpy.context.active_object
	key_index = next((index for old_sample in params.samples for index, pose in enumerate(old_sample.poses) if active is not None and pose.control == active), None)
	sample = Selected(params)
	surface = activity.surface
	if sample.has_surface:
		if surface.collection is None or surface.target is None:
			raise ValueError("This sample's contact surface is missing")
		point = Vector((sample.x, sample.y, sample.z))
		projected, _ = strike_surface.Contact(strike_surface.Geometry(armature_obj), point)
		# Allow projection roundoff, but never silently load a different target when a saved surface is missing.
		if (projected - point).length > 1e-5:
			raise ValueError("This sample is not on the target surfaces; add a matching surface or pick a new target point")
		strike_surface.Sync(armature_obj, point)
	if params.blend_mode != "EDIT":
		params.blend_mode = "EDIT"
	strike_markers.SyncActivityControls(armature_obj)
	if key_index is not None:
		# Keep editing the corresponding key rather than leaving an inactive sample's hidden empty selected.
		active.select_set(False)
		control = sample.poses[key_index].control
		control.hide_set(False)
		control.select_set(True)
		bpy.context.view_layer.objects.active = control
	from . import strike_preview, strike_tool
	if strike_preview.SESSION is None:
		strike_tool.PlaceKeys(armature_obj, params)


def Remove(params):
	"""Remove one selected sample without permitting an empty blend space."""
	# A constant one-sample pose remains a complete runtime activity.
	Selected(params)
	if len(params.samples) == 1:
		raise ValueError("Keep at least one blend-space sample")
	from . import strike_markers
	controls = [pose.control for pose in Selected(params).poses if pose.control is not None]
	if bpy.context.active_object in controls:
		bpy.context.view_layer.objects.active = bpy.context.active_object.parent
	strike_markers.RemoveSample(Selected(params))
	params.samples.remove(params.active_samples)
	params.active_samples = min(params.active_samples, len(params.samples) - 1)
