"""Build a '.gait' description from an armature's movement cycles, and write it to a file.

The '.gait' schema is owned by 'pr/animation/gait.h' in the Rylogic code library. A gait holds guidance for the runtime's procedural locomotion, not
animation to play back: per family, its posture (the up direction and steepest usable ground), its top speed, whether it walks or swims and its body wave; and per cycle, the speed, stride, mean pose (its stance), each walking limb's footfall timing and swing, and the first two harmonics of the body's
repeating motion. All values are in model space (see 'rig_desc.ModelSpace').

A movement cycle is a looping action that moves the armature's root bone by one stride. Its frame range covers exactly one cycle, so the pose at
the last frame is the pose at the first frame moved by the stride. Feet that stay still on the ground while the body moves are 'planted'.
Most cycles move forward, but a family may travel in any horizontal direction, as long as all of its cycles agree. A family with a mirror name is
also written a second time as its left-right mirror image, so that a crab that runs to its right can also run to its left.

Activities are procedural motions that the game starts and stops by name, such as a fist fight. Each one has a type from the runtime's registry
(see 'activity_types.py'), the family whose stance it holds, and its type's parameters.
"""

import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import bpy
from mathutils import Matrix, Quaternion, Vector

from . import activity_types, strike_path, strike_tool
from .limits import MirrorPartners
from .props import ACTIVITY_FIELDS
from .rig_desc import BonesParentFirst, ModelSpace

SCHEMA_VERSION = 22

# The number of harmonics in each bone motion
HARMONICS = 2

# A foot is planted while it moves slower than this fraction of the body's speed...
PLANTED_SPEED_FRACTION = 0.1

# ...and is near the lowest height at which it is still: within this fraction of its vertical travel. Measuring from the still heights, rather than
# the lowest of all heights, keeps a foot planted when its swing dips lower than where it stands.
PLANTED_HEIGHT_FRACTION = 0.25

# Motion smaller than these amplitudes is dropped: radians for rotations, and a fraction of the stride for positions
MIN_ROTATION_AMPLITUDE = math.radians(0.5)
MIN_POSITION_FRACTION = 0.01

# Stance rotations closer to the rest rotation than this, in radians, are left out
MIN_STANCE_ANGLE = math.radians(0.1)

# A cycle loops if every bone's pose at the last frame matches its pose at the first frame, after removing the travel, within these tolerances:
# radians for rotations, and a fraction of the stride for positions
LOOP_ROTATION_TOLERANCE = math.radians(1.0)
LOOP_POSITION_FRACTION = 0.01

# The largest angle, in radians, between the travel directions of two cycles of the same family
TRAVEL_ANGLE_TOLERANCE = math.radians(15.0)


@dataclass
class _Limb:
	"""A leg or arm chain that can walk, with the contact that it stands on."""

	role: str          # "leg" or "arm", which selects the cycle's swing out
	side: str          # The chain's side, e.g. "LEFT"; the template generator uses it
	bones: list[str]   # The chain's bones, base to end
	contact: Any       # The contact on the end bone (a 'RYLOGIC_PG_RigContact')


@dataclass
class _Samples:
	"""The model-space pose of every bone at each frame of a cycle. 'model[i]' is the pose at frame 'start + i', for i in [0, frames]."""

	frames: int                            # The number of frames in one cycle
	fps: float
	model: list[dict[str, Matrix]]


def WalkingLimbs(armature: bpy.types.Armature) -> list[_Limb]:
	"""Return the rig's leg and arm chains that have a contact to stand on: a sole on a leg's end bone, or a palm on an arm's end bone."""
	limbs: list[_Limb] = []
	for chain in armature.rylogic_rig.chains:
		# Only limbs with a contact on their end bone can be planted
		if chain.role not in ("LEG", "ARM") or not chain.bones:
			continue

		kind = "SOLE" if chain.role == "LEG" else "PALM"
		end = chain.bones[-1].name
		contact = next((c for c in armature.rylogic_rig.contacts if c.bone == end and c.kind == kind), None)
		if contact is not None:
			limbs.append(_Limb(role=chain.role.lower(), side=chain.side.lower(), bones=[ref.name for ref in chain.bones], contact=contact))

	return limbs


def BuildGaitDesc(armature_obj: bpy.types.Object, context: bpy.types.Context) -> dict[str, Any]:
	"""Return the '.gait' description of an armature's movement cycles as a JSON-compatible dictionary. Cycles with 'use_export' off are left out.

	Plays each cycle's action on the armature to measure it, then restores the armature's action and the scene's frame. Raises ValueError if a cycle
	cannot be measured. The description is not validated; see 'ValidateGaitDesc'.
	"""
	# Group the exported cycles by family. Unexported cycles are not measured, so they may be unfinished.
	space = ModelSpace(armature_obj)
	limbs = WalkingLimbs(armature_obj.data)
	rig = armature_obj.data.rylogic_rig
	families: dict[str, list[tuple[str, dict[str, float], dict[str, float], _Samples]]] = {}
	for cycle in rig.cycles:
		if not cycle.use_export:
			continue

		if cycle.action is None:
			raise ValueError(f"Cycle '{cycle.name}' has no action")
		if cycle.family not in rig.families:
			raise ValueError(f"Cycle '{cycle.name}' belongs to family '{cycle.family}', which is not in the Families list")

		params = {"hip_height": cycle.hip_height, "spine_sway": cycle.spine_sway, "weight_shift": cycle.weight_shift, "arm_swing": cycle.arm_swing}
		swing_out = {"leg": cycle.leg_swing_out, "arm": cycle.arm_swing_out}
		families.setdefault(cycle.family, []).append((cycle.name, params, swing_out, _SampleAction(armature_obj, context, space, cycle.action)))

	# Measure each cycle, then order each family's cycles by speed. Each cycle's stance is its mean pose. Swimming limbs never stand, even when a
	# stroke holds a hand still in the water, so water families have no walking limbs.
	# Families are written in the order of the Families list, each followed by its mirror image if it has one, and those without exported cycles are left out.
	out: list[dict[str, Any]] = []
	root = _RootBone(armature_obj.data)
	for family in rig.families:
		cycles = families.get(family.name)
		if not cycles:
			continue

		walkers = limbs if family.medium != "WATER" else []
		variants = [(family.name, [samples for _, _, _, samples in cycles])]
		if family.mirror_name:
			variants.append((family.mirror_name, [_MirrorSamples(armature_obj.data, space, samples) for _, _, _, samples in cycles]))

		for family_name, sampled in variants:
			# Measure every cycle, and take the family's travel direction from them
			measured = [_MeasureCycle(armature_obj.data, space, root, walkers, name, params, swing_out, samples) for (name, params, swing_out, _), samples in zip(cycles, sampled)]
			out.append({
				"name": family_name, "travel": _FamilyTravel(family_name, measured),
				"up": family.up.lower(), "max_slope": family.max_slope, "max_speed": family.max_speed, "medium": family.medium.lower(),
				"wave": {"amplitude": family.wave_amplitude, "wavelength": family.wave_wavelength, "growth": family.wave_growth},
				"cycles": sorted((cycle for cycle, _ in measured), key=lambda c: c["speed"]),
			})

	# Explicit export preparation upgrades saved shared controls before reading the native per-sample representation.
	from . import strike_markers
	for activity in rig.activities:
		if activity.type == "strike":
			strike_markers.MigrateActivity(armature_obj, activity)

	# Each activity writes only the parameters of its type, read through the editors generated from the type description
	activities = [{
		"name": activity.name, "type": activity.type, "posture": activity.posture,
		"params": ActivityParams(activity),
	} for activity in rig.activities]

	return {"schema_version": SCHEMA_VERSION, "families": out, "activities": activities, "fist": _Fist(armature_obj, context, space)}


def _Fist(armature_obj: bpy.types.Object, context: bpy.types.Context, space: ModelSpace) -> list[dict[str, Any]]:
	"""Read frame 1 of the optional Fist action in each hand digit's parent space."""
	# Only digit chains directly attached to arm ends belong to this pose. Feet and wrists stay under solver control.
	action = bpy.data.actions.get("Fist")
	if action is None:
		return []

	chains = armature_obj.data.rylogic_rig.chains
	bones = armature_obj.data.bones
	wrists = {chain.bones[-1].name for chain in chains if chain.role == "ARM" and chain.bones}
	digits = []
	for chain in chains:
		if chain.role != "DIGIT" or not chain.bones:
			continue

		# Chains refer to bones by name, so a renamed or deleted bone leaves a stale reference that the artist must fix.
		missing = next((ref.name for ref in chain.bones if ref.name not in bones), None)
		if missing is not None:
			raise ValueError(f"A digit chain refers to bone '{missing}', which is not in armature '{armature_obj.data.name}'")

		parent = bones[chain.bones[0].name].parent
		if parent and parent.name in wrists:
			digits.extend(ref.name for ref in chain.bones)

	if not digits:
		return []

	# Evaluate through Blender so the bone's rotation mode and local location settings are honoured.
	samples, slot = _SampleFrames(armature_obj, context, space, action, range(1, 2))

	# An action keyed for another rig's bones, or bound to another slot, keys none of these digits. Keep procedural curl for this rig.
	# Only enabled location curves, or curves for the bone's active rotation mode, pose a digit; custom properties and other rotation modes do not.
	# A keyed rest pose is still an authored fist, for example on a rig whose hands rest closed.
	def RotationPath(mode: str) -> str:
		"""Return the pose bone property that 'mode' evaluates."""
		match mode:
			case "QUATERNION":
				return "rotation_quaternion"
			case "AXIS_ANGLE":
				return "rotation_axis_angle"
			case _:
				return "rotation_euler"

	# Collect the exact channel paths that move each digit.
	posing = set()
	for name in digits:
		prefix = f'pose.bones["{bpy.utils.escape_identifier(name)}"].'
		posing.update((prefix + "location", prefix + RotationPath(armature_obj.pose.bones[name].rotation_mode)))

	# Without an enabled posing curve, the action does not author a fist for this rig.
	if not any(not fcurve.mute and fcurve.data_path in posing for fcurve in _SlotFCurves(action, slot)):
		return []

	model = samples[0]
	result = []
	for name in digits:
		bone = bones[name]
		local = model[bone.parent.name].inverted() @ model[name]
		rotation = local.to_quaternion()
		result.append({"bone": name, "position": _List(local.to_translation()), "rotation": [rotation.x, rotation.y, rotation.z, rotation.w]})

	return result


def _SlotFCurves(action: bpy.types.Action, slot: Any):
	"""Yield the F-curves that 'action' evaluates through 'slot', or its legacy F-curves when it has no layers."""
	# Blender 4.4 and later store one channel bag per slot in each strip. An unbound slot evaluates nothing.
	layers = getattr(action, "layers", None)
	if layers:
		if slot is None:
			return

		for layer in layers:
			for strip in layer.strips:
				channelbag = strip.channelbag(slot)
				if channelbag is not None:
					yield from channelbag.fcurves
	elif hasattr(action, "fcurves"):
		yield from action.fcurves


def ActivityParams(activity: Any) -> dict[str, Any]:
	"""Project Blender authoring data into the runtime activity parameters, including object-backed strike poses."""
	# Runtime schemas remain independent of Blender controls and their parent-frame placement.
	fields = ACTIVITY_FIELDS[activity.type]
	group = getattr(activity, f"params_{activity.type}")
	if activity.type != "strike":
		return activity_types.ReadParams(fields, group)
	from . import strike_blend
	strike_blend.Ensure(activity)
	params = activity_types.ReadParams([field for field in fields if field.name not in ("keys", "samples")], group)
	params["keys"] = [{"time": key.time, "frame": key.frame, "interpolation": key.interpolation} for key in group.keys]
	params["samples"] = []
	for sample in group.samples:
		# Object transforms are authoritative; export every sample directly rather than temporarily selecting it.
		value = activity_types.ReadParams(strike_blend.Fields(), sample)
		value["poses"] = [dict(zip(("x", "y", "z", "rx", "ry", "rz", "ax", "ay", "az"), (*key.pos, *key.rot, *key.across))) for key in strike_tool.ReadKeys(group, sample)]
		params["samples"].append(value)
	return params


def ValidateGaitDesc(desc: dict[str, Any]) -> list[str]:
	"""Check a '.gait' description for the rules that the runtime relies on. Returns a description of each problem, or an empty list if it is valid.

	The runtime checks the gait against the rig as well (see 'Validate' in 'pr/animation/gait.h').
	"""
	errors: list[str] = []
	if not desc["families"]:
		errors.append("There are no exported movement cycles")

	# Activities are started by name and hold the stance of a family, so names must be unique and postures must name families
	names = [family["name"] for family in desc["families"]]
	activity_names = [activity["name"] for activity in desc["activities"]]
	for activity in desc["activities"]:
		ctx = f"Activity '{activity['name']}'"
		if not activity["name"] or activity_names.count(activity["name"]) != 1:
			errors.append(f"{ctx} needs a unique, non-empty name")
		if activity["posture"] not in names:
			errors.append(f"{ctx} needs a posture that names an exported family, not '{activity['posture']}'")
		errors.extend(activity_types.ValidateParams(ACTIVITY_FIELDS[activity["type"]], activity["params"], ctx))

		# A strike's keys must be in time order, with a contact key, which the parameter ranges do not check
		if activity["type"] == "strike":
			params = activity["params"]
			sample_keys = []
			for index, sample in enumerate(params["samples"]):
				if len(sample["poses"]) != len(params["keys"]):
					errors.append(f"{ctx} sample {index + 1} needs one pose per shared key")
					continue
				keys = [strike_path.Key(time=k["time"], frame=k["frame"], pos=(p["x"], p["y"], p["z"]), rot=(p["rx"], p["ry"], p["rz"]), interpolation=k["interpolation"], across=(p["ax"], p["ay"], p["az"])) for k, p in zip(params["keys"], sample["poses"], strict=True)]
				errors.extend(f"{ctx} sample {index + 1} {error}" for error in strike_path.ValidateKeys(keys, params["contact"]))
				if not strike_path.SeparationAxisErrors(keys):
					sample_keys.append(keys)

			# Every blend of the samples must turn the two-hand separation axis by less than a half turn between keys in the same frame. The turn has
			# no direction to check until every sample is well formed with unit axes.
			if params["hands"] == "both" and sample_keys and len(sample_keys) == len(params["samples"]):
				errors.extend(f"{ctx} {error}" for error in strike_path.SeparationTurnErrors(sample_keys))

	for family in desc["families"]:
		# Families are chosen by name, so names must be unique and not empty
		ctx = f"Family '{family['name']}'"
		if not family["name"] or names.count(family["name"]) != 1:
			errors.append(f"{ctx} needs a unique, non-empty name")

		# Blender stores angles as 32-bit floats, so a max slope of pi reads back slightly larger than 'math.pi'
		if not 0 < family["max_slope"] <= math.pi + 1e-6:
			errors.append(f"{ctx} needs a max slope in (0,pi]")
		if not family["max_speed"] > 0:
			errors.append(f"{ctx} needs a max speed greater than zero")
		wave = family["wave"]
		if not (wave["amplitude"] >= 0 and wave["wavelength"] > 0 and wave["growth"] >= 0):
			errors.append(f"{ctx} needs a wave with an amplitude >= 0, a wavelength > 0, and a growth >= 0")
		travel = family["travel"]
		if abs(travel[2]) > 1e-4 or abs(math.hypot(*travel) - 1) > 1e-3:
			errors.append(f"{ctx} needs a horizontal unit travel direction")

		# Ground families walk, so every cycle plants feet. Water families swim, so no cycle does.
		swims = family["medium"] == "water"
		cycles = family["cycles"]
		limbs = [f["contact"] for f in cycles[0]["footfalls"]] if cycles else []
		for i, cycle in enumerate(cycles):
			# Cycles blend by speed, so each must be faster than the one before, and all must walk on the same limbs
			cctx = f"{ctx} cycle '{cycle['name']}'"
			if i != 0 and not cycle["speed"] > cycles[i - 1]["speed"]:
				errors.append(f"{cctx} has the same speed as cycle '{cycles[i - 1]['name']}'")
			if not cycle["stride"] > 0:
				errors.append(f"{cctx} does not move the root bone")
			if not 0 < cycle["hip_height"] <= 1:
				errors.append(f"{cctx} needs a hip height in (0,1]")
			if not 0 <= cycle["spine_sway"] < math.pi / 2:
				errors.append(f"{cctx} needs a spine sway in [0,pi/2)")
			if not 0 <= cycle["weight_shift"] <= 1:
				errors.append(f"{cctx} needs a weight shift in [0,1]")
			if not 0 <= cycle["arm_swing"] < math.pi / 2:
				errors.append(f"{cctx} needs an arm swing in [0,pi/2)")
			if swims and cycle["footfalls"]:
				errors.append(f"{cctx} plants feet, but its family swims")
			if not swims and not cycle["footfalls"]:
				errors.append(f"{cctx} has no planted feet")
			if [f["contact"] for f in cycle["footfalls"]] != limbs:
				errors.append(f"{cctx} plants different limbs to cycle '{cycles[0]['name']}'")
			for f in cycle["footfalls"]:
				if not f["swing_out"] >= 0:
					errors.append(f"{cctx} needs a swing out of at least 0 for contact '{f['contact']}'")

	return errors


def WriteGaitDesc(desc: dict[str, Any], path: Path) -> None:
	"""Write a '.gait' description to 'path' as deterministic JSON."""
	path = Path(path)
	path.parent.mkdir(parents=True, exist_ok=True)
	path.write_text(json.dumps(desc, indent=1), encoding="utf-8")


def _RootBone(armature: bpy.types.Armature) -> str:
	"""The bone that carries the body's travel: the first root bone. Raises ValueError if the armature has no bones."""
	bones = BonesParentFirst(armature)
	if not bones:
		raise ValueError(f"Armature '{armature.name}' has no bones")

	return bones[0].name


def _SampleAction(armature_obj: bpy.types.Object, context: bpy.types.Context, space: ModelSpace, action: bpy.types.Action) -> _Samples:
	"""Play 'action' on the armature and record the model-space pose of every bone at each frame of its range, including the last."""
	# The frame range covers one cycle: the last frame repeats the first, moved by one stride
	start, end = (int(round(f)) for f in action.frame_range)
	if end - start < 4:
		raise ValueError(f"Action '{action.name}' needs at least 4 frames in its frame range")

	scene = context.scene
	model, _ = _SampleFrames(armature_obj, context, space, action, range(start, end + 1))
	return _Samples(frames=end - start, fps=scene.render.fps / scene.render.fps_base, model=model)


_POSE_CHANNELS = ("location", "rotation_quaternion", "rotation_euler", "rotation_axis_angle", "scale")


def _PoseChannels(bone: bpy.types.PoseBone) -> tuple:
	"""Copy a pose bone's raw transform channels. Unlike 'matrix_basis', these keep values such as full turns in an Euler rotation."""
	return tuple(tuple(getattr(bone, name)) for name in _POSE_CHANNELS)


def _SetPoseChannels(bone: bpy.types.PoseBone, channels: tuple) -> None:
	"""Restore the raw transform channels copied by '_PoseChannels'."""
	for name, value in zip(_POSE_CHANNELS, channels):
		setattr(bone, name, value)


def _SampleFrames(armature_obj: bpy.types.Object, context: bpy.types.Context, space: ModelSpace, action: bpy.types.Action, frames: range) -> tuple[list[dict[str, Matrix]], Any]:
	"""Evaluate an action in isolation without changing the artist's current pose. Returns the model-space bone poses at each frame, and the action slot
	that Blender bound while sampling (None when the action has no slot for the armature, or uses legacy storage)."""
	# Blender retains unkeyed channels when switching actions. A selected fist must not leak into walking cycles or tool grips.
	scene = context.scene
	animation_data = armature_obj.animation_data or armature_obj.animation_data_create()
	saved_action, saved_frame = animation_data.action, scene.frame_current
	saved_slot = getattr(animation_data, "action_slot", None)
	saved_nla = animation_data.use_nla
	saved_autokey = scene.tool_settings.use_keyframe_insert_auto
	saved_pose = [(bone, _PoseChannels(bone)) for bone in armature_obj.pose.bones]
	saved_subframe = scene.frame_subframe
	try:
		# Evaluate each frame, then read the posed bones. NLA strips would otherwise blend into the action or fill its unkeyed channels.
		# Frame changes run Auto Key handlers, such as Live Pin's, which must not write keys into the sampled action.
		scene.tool_settings.use_keyframe_insert_auto = False
		animation_data.use_nla = False
		animation_data.action = None
		for bone, _ in saved_pose:
			bone.matrix_basis = Matrix.Identity(4)
		animation_data.action = action
		slot = getattr(animation_data, "action_slot", None)
		model: list[dict[str, Matrix]] = []
		for frame in frames:
			scene.frame_set(frame)
			model.append({pose_bone.name: space.BonePose(pose_bone) for pose_bone in armature_obj.pose.bones})
		return model, slot
	finally:
		# Leave the authoring state as it was. Assigning an action can auto-select a slot, so an unbound slot is restored explicitly.
		animation_data.action = None
		for bone, channels in saved_pose:
			_SetPoseChannels(bone, channels)
		animation_data.action = saved_action
		if hasattr(animation_data, "action_slot"):
			animation_data.action_slot = saved_slot
		animation_data.use_nla = saved_nla
		scene.frame_set(saved_frame, subframe=saved_subframe)
		scene.tool_settings.use_keyframe_insert_auto = saved_autokey


def _MeasureCycle(armature: bpy.types.Armature, space: ModelSpace, root: str, limbs: list[_Limb], name: str, params: dict[str, float], swing_out: dict[str, float], samples: _Samples) -> tuple[dict[str, Any], Vector]:
	"""Measure one sampled cycle. 'params' holds the cycle's authored parameters, such as its hip height and spine sway, by '.gait' name (see the cycle properties).
	'swing_out' holds the cycle's authored swing out by '.gait' limb role. Returns its '.gait' cycle, whose stance is its mean pose, and the root's model-space
	travel over one cycle.

	Raises ValueError if the root bone does not move, or if the cycle does not loop (see '_CheckLoops').
	"""
	# The body moves steadily by one stride per cycle. Body-relative values remove that travel.
	n = samples.frames
	travel = samples.model[n][root].to_translation() - samples.model[0][root].to_translation()
	stride = travel.length
	if stride < 1e-6:
		raise ValueError(f"Cycle '{name}' does not move the root bone '{root}'")

	_CheckLoops(name, samples, travel)

	speed = stride * samples.fps / n
	phases = [i / n for i in range(n)]

	# Find each limb's footfall. Limbs that are never planted, or never lifted, do not walk in this cycle.
	# The walking contacts' mean body-relative position is where the feet stand on average, which is the model origin by convention.
	footfalls: list[dict[str, Any]] = []
	walking: set[str] = set()
	feet_centre = Vector()
	for limb in limbs:
		points = _ContactPoints(limb, samples, space.scale)
		footfall = _Footfall(limb, points, samples, stride, swing_out[limb.role])
		if footfall is not None:
			footfalls.append(footfall)
			walking.update(limb.bones)
			feet_centre += sum((points[i] - travel * phases[i] for i in range(n)), Vector()) / n

	if footfalls:
		feet_centre /= len(footfalls)

	# The local rotation of every bone at each frame, relative to its parent; root bones are relative to model space
	locals_: dict[str, list[Quaternion]] = {}
	for bone in BonesParentFirst(armature):
		rotations = []
		for i in range(n):
			model = samples.model[i]
			parent = model[bone.parent.name].to_quaternion() if bone.parent else Quaternion()
			rotations.append((parent.inverted() @ model[bone.name].to_quaternion()).normalized())

		locals_[bone.name] = rotations

	# The stance is the mean local rotation, and the root's mean body-relative position. Rotations near the rest pose are left out.
	stance: list[dict[str, Any]] = []
	motion: list[dict[str, Any]] = []
	for bone in BonesParentFirst(armature):
		mean = _MeanRotation(locals_[bone.name])
		entry: dict[str, Any] = {"bone": bone.name, "rotation": [mean.x, mean.y, mean.z, mean.w]}
		if bone.parent is None:
			positions = [samples.model[i][bone.name].to_translation() - travel * phases[i] for i in range(n)]
			mean_position = sum(positions, Vector()) / n

			# Place the root relative to where the feet stand, so the stance's feet are around the model origin wherever the cycle starts
			entry["position"] = _List(mean_position - Vector((feet_centre.x, feet_centre.y, 0.0)))

			# The root's repeating offset from its mean position, such as a bob or sway
			harmonics = _Harmonics([p - mean_position for p in positions])
			if _Amplitude(harmonics) >= MIN_POSITION_FRACTION * stride:
				motion.append({"bone": bone.name, "channel": "position", "harmonics": harmonics})

		if bone.parent is None or mean.rotation_difference(_RestLocal(space, bone)).angle > MIN_STANCE_ANGLE:
			stance.append(entry)

		# The repeating rotation of bones outside the walking limbs, as rotation vectors in the bone's frame relative to the stance
		if bone.name in walking:
			continue

		offsets = []
		for rotation in locals_[bone.name]:
			delta = mean.inverted() @ rotation
			offsets.append(_RotationVector(delta))

		harmonics = _Harmonics(offsets)
		if _Amplitude(harmonics) >= MIN_ROTATION_AMPLITUDE:
			motion.append({"bone": bone.name, "channel": "rotation", "harmonics": harmonics})

	cycle = {"name": name, "speed": speed, "stride": stride, **params, "stance": stance, "footfalls": footfalls, "motion": motion}
	return cycle, travel


def _FamilyTravel(family: str, measured: list[tuple[dict[str, Any], Vector]]) -> list[float]:
	"""Return a family's horizontal unit travel direction: the mean direction of its cycles' travel.

	Raises ValueError if a cycle travels mostly vertically, or in a different direction to the family's other cycles.
	"""
	# Average the cycles' horizontal travel directions
	directions: list[tuple[str, Vector]] = []
	for cycle, travel in measured:
		horizontal = Vector((travel.x, travel.y, 0.0))
		if horizontal.length < 0.5 * travel.length:
			raise ValueError(f"Family '{family}' cycle '{cycle['name']}' travels mostly vertically")

		directions.append((cycle["name"], horizontal.normalized()))

	mean = sum((d for _, d in directions), Vector()).normalized()

	# Cycles blend by speed, so they must all travel the same way
	for name, direction in directions:
		if direction.angle(mean) > TRAVEL_ANGLE_TOLERANCE:
			raise ValueError(f"Family '{family}' cycle '{name}' travels in a different direction to the family's other cycles")

	return _List(mean)


def _MirrorSamples(armature: bpy.types.Armature, space: ModelSpace, samples: _Samples) -> _Samples:
	"""Return the left-right mirror image of a sampled cycle. Each bone takes the reflected pose of its mirror partner.

	The reflection is across the armature's X = 0 plane. Raises ValueError if a bone has no mirror partner and is not on the centre line.
	"""
	# Find each bone's mirror partner; centre bones are their own partners
	partners, unmatched = MirrorPartners(armature)
	if unmatched:
		raise ValueError(f"Armature '{armature.name}' cannot be mirrored: bones {', '.join(sorted(unmatched))} have no mirror partner")

	# The armature-space reflection, expressed in the rigid model space. Reflecting the bone frame as well keeps each transform rigid and right-handed,
	# as in 'MirrorPartners'.
	to_model = Matrix.LocRotScale(space.location, space.rotation, None)
	flip = Matrix.Diagonal((-1.0, 1.0, 1.0, 1.0))
	reflect = to_model @ flip @ to_model.inverted()

	# Each mirrored bone takes its partner's reflected pose
	model = [{bone: reflect @ pose[partners.get(bone, bone)] @ flip for bone in pose} for pose in samples.model]
	return _Samples(frames=samples.frames, fps=samples.fps, model=model)


def _CheckLoops(name: str, samples: _Samples, travel: Vector) -> None:
	"""Raise ValueError, naming the worst bones, if the pose at the last frame is not the pose at the first frame moved by 'travel'."""
	# Compare each bone's model-space rotation and travel-corrected position between the first and last frames
	first, last = samples.model[0], samples.model[samples.frames]
	position_tolerance = LOOP_POSITION_FRACTION * travel.length
	mismatches: list[tuple[float, str]] = []
	for bone, start in first.items():
		angle = start.to_quaternion().rotation_difference(last[bone].to_quaternion()).angle
		distance = (last[bone].to_translation() - travel - start.to_translation()).length
		if angle > LOOP_ROTATION_TOLERANCE or distance > position_tolerance:
			score = max(angle / LOOP_ROTATION_TOLERANCE, distance / position_tolerance)
			mismatches.append((score, f"'{bone}' ({math.degrees(angle):.1f}°, {distance:.3g} apart)"))

	if not mismatches:
		return

	# Report the worst few, because one wrong parent key moves every bone below it
	mismatches.sort(reverse=True)
	worst = ", ".join(text for _, text in mismatches[:3])
	more = f" and {len(mismatches) - 3} more" if len(mismatches) > 3 else ""
	raise ValueError(f"Cycle '{name}' does not loop: the last frame does not match the first frame moved by one stride. Worst bones: {worst}{more}")


def _ContactPoints(limb: _Limb, samples: _Samples, scale: float) -> list[Vector]:
	"""The model-space position of a limb's contact at each sampled frame, including the last."""
	# Bone transforms are rigid, so the bone-space offset carries the armature's uniform scale
	end = limb.bones[-1]
	offset = Vector(limb.contact.offset) * scale
	return [samples.model[i][end] @ offset for i in range(samples.frames + 1)]


def _Footfall(limb: _Limb, points: list[Vector], samples: _Samples, stride: float, swing_out: float) -> dict[str, Any] | None:
	"""Find when a limb's contact is planted from its sampled positions, in a cycle whose body moves by 'stride'.
	Returns its footfall, including the height that it lifts and the cycle's authored 'swing_out' for the limb, or None if the limb does not walk."""
	# A contact is planted from frame i to i+1 while it stays still and near the ground, so the planted frames count the time spent planted.
	# The ground is the lowest still height, which excludes a foot paused high in its swing and a swing that dips below the ground.
	n = samples.frames
	body_speed = stride * samples.fps / n
	heights = [p.z for p in points[:n]]
	low, high = min(heights), max(heights)
	still = [(points[i + 1] - points[i]).length * samples.fps < PLANTED_SPEED_FRACTION * body_speed for i in range(n)]
	if not any(still):
		return None

	ground = min(heights[i] for i in range(n) if still[i]) + max(PLANTED_HEIGHT_FRACTION * (high - low), 1e-5)
	planted = [still[i] and heights[i] <= ground for i in range(n)]

	# The limb walks if it is planted for part of the cycle. Touchdown is the start of the longest planted run.
	count = sum(planted)
	if count == 0 or count == n:
		return None

	best_start, best_length = 0, 0
	for i in range(n):
		if planted[i] and not planted[i - 1]:
			length = 0
			while length != n and planted[(i + length) % n]:
				length += 1
			if length > best_length:
				best_start, best_length = i, length

	return {"contact": limb.contact.name, "touchdown": best_start / n, "duty": count / n, "swing_height": high - low, "swing_out": swing_out}


def _RestLocal(space: ModelSpace, bone: bpy.types.Bone) -> Quaternion:
	"""The bone's rest rotation relative to its parent, as in the '.rig'; root bones are relative to model space."""
	rest = space.BoneRest(bone).to_quaternion()
	return rest if bone.parent is None else (space.BoneRest(bone.parent).to_quaternion().inverted() @ rest).normalized()


def _MeanRotation(rotations: list[Quaternion]) -> Quaternion:
	"""The normalised mean of rotations that are close together, with each aligned to the first's sign so that opposite signs do not cancel."""
	first = rotations[0]
	total = Vector((0.0, 0.0, 0.0, 0.0))
	for q in rotations:
		v = Vector((q.w, q.x, q.y, q.z))
		total += v if first.dot(q) >= 0 else -v

	return Quaternion(total).normalized()


def _RotationVector(q: Quaternion) -> Vector:
	"""The rotation vector (axis * angle) of 'q', taking the shorter way around."""
	if q.w < 0:
		q = -q

	axis, angle = q.to_axis_angle()
	return axis * angle


def _Harmonics(values: list[Vector]) -> list[dict[str, list[float]]]:
	"""The first harmonics of 'values', which are evenly spaced samples of one cycle, as '.gait' harmonics: {cos, sin} for k = 1 .. HARMONICS."""
	# Project onto each cosine and sine. With even samples over one cycle, these are the least-squares fit.
	n = len(values)
	out = []
	for k in range(1, HARMONICS + 1):
		c, s = Vector(), Vector()
		for i, value in enumerate(values):
			angle = 2 * math.pi * k * i / n
			c += value * math.cos(angle)
			s += value * math.sin(angle)

		out.append({"cos": _List(c * (2 / n)), "sin": _List(s * (2 / n))})

	return out


def _Amplitude(harmonics: list[dict[str, list[float]]]) -> float:
	"""The largest amplitude of any harmonic of a motion."""
	return max(math.sqrt(sum(c * c + s * s for c, s in zip(h["cos"], h["sin"]))) for h in harmonics)


def _List(vector: Vector) -> list[float]:
	"""Return a vector as a list of floats."""
	return [float(value) for value in vector]
