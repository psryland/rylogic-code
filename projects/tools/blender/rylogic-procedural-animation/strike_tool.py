"""Authoring of a 'strike' activity's keyed tool-head path in Blender.

Body-key empties edit the hand grip; Strike-key empties edit the tool head. Both project to tool-head keys on the same runtime path.
New keys are inserted on the existing path at the preview time.
Keys are measured in the "body" frame on the striking shoulder or in the "strike" frame on the target's surface (see
'strike_path.py'). An optional per-activity surface constrains the contact and supplies its outward normal. Moving the contact or translating the
patch shows how the shared keyed path adapts. Native Preview displays the solved character and tool at the selected time or during looping playback.

The rig's model space is Blender's world space without the armature's scale (see 'rig_desc.ModelSpace'), so these frames are measured in world space.
"""

import math
from copy import deepcopy
from dataclasses import dataclass
from typing import Any

import bpy
from mathutils import Matrix, Quaternion, Vector

from . import rig_desc, strike_markers, strike_path, strike_surface

# The number of path samples drawn per cycle
PATH_SAMPLES = 96

# The last float32 phase before one; native preview uses a half-open cycle.
LAST_PHASE = 1.0 - 2.0 ** -24


@dataclass
class StrikeFrames:
	"""The frames that a strike's keys are measured in, for the rig's guide pose."""

	hands: str
	body: strike_path.Pose
	strike: strike_path.Pose
	shoulder: Vector
	reach: float
	target_point: Vector | None
	target_normal: Vector | None


def ActiveStrike(armature_obj: bpy.types.Object) -> Any | None:
	"""Return the parameters of the armature's active activity if it is a strike, otherwise None."""
	rig = armature_obj.data.rylogic_rig
	if not 0 <= rig.active_activity < len(rig.activities):
		return None

	activity = rig.activities[rig.active_activity]
	return activity.params_strike if activity.type == "strike" else None


def BareHands(params: Any) -> bool:
	"""Return whether this activity ignores the rig's linked tool."""
	# Two fists share a path and cannot carry a single striking tool.
	return params.hands == "both" or params.bare_hands


def ReadKeys(params: Any, sample=None) -> list[strike_path.Key]:
	"""Combine the shared key layout with one sample's authoritative object transforms."""
	# No source channels are swapped when selecting another sample.
	from . import strike_blend
	if not params.keys:
		return []
	sample = strike_blend.Selected(params) if sample is None else sample
	return [strike_markers.ReadKey(item, pose) for item, pose in zip(params.keys, sample.poses, strict=True)]


def WriteKeys(armature_obj: bpy.types.Object, params: Any, keys: list[strike_path.Key]) -> None:
	"""Replace the saved keys, retaining existing controls and deleting only controls of removed rows."""
	# List initialisation owns changes to the key set; normal object transforms never rebuild it.
	activity = next(activity for activity in armature_obj.data.rylogic_rig.activities if activity.params_strike == params)
	from . import strike_blend
	strike_blend.Ensure(activity)
	while len(params.keys) > len(keys):
		for sample in params.samples:
			strike_markers.RemoveKey(sample.poses[-1])
			sample.poses.remove(len(sample.poses) - 1)
		params.keys.remove(len(params.keys) - 1)
	for index, key in enumerate(keys):
		item = params.keys[index] if index < len(params.keys) else params.keys.add()
		for sample_index, sample in enumerate(params.samples):
			pose = sample.poses[index] if index < len(sample.poses) else sample.poses.add()
			if pose.control is None or sample_index == params.active_samples:
				strike_markers.WriteKey(armature_obj, activity, sample, item, pose, key)
		item.time, item.frame, item.interpolation = key.time, key.frame, key.interpolation
	params.blend_version = 2
	PlaceKeys(armature_obj, params)
	strike_markers.SyncActivityControls(armature_obj)


def PlaceKeys(armature_obj: bpy.types.Object, params: Any) -> None:
	"""Place saved controls in the available guide frames, reporting incomplete rig setup without discarding authored inputs."""
	if params.keys:
		# Incomplete rigs can store authored inputs, but cannot yet place them in a shoulder/target frame.
		from . import strike_preview
		try:
			frames = Frames(armature_obj, params)
			body = Matrix.LocRotScale(Vector(frames.body[0]), Quaternion(frames.body[1]), None)
			strike = Matrix.LocRotScale(Vector(frames.strike[0]), Quaternion(frames.strike[1]), None)
			strike_markers.SyncFrames(armature_obj, params, [(body, strike)] * len(params.keys))
		except ValueError as error:
			strike_preview.STATUS = f"Cannot place strike keys: {error}"


def Frames(armature_obj: bpy.types.Object, params: Any) -> StrikeFrames:
	"""Return the frames of the armature's strike with 'params', from its rest pose and its strike settings. Raises ValueError if the rig lacks the arms."""
	# The striking arms are the arm chains on the striking sides
	armature = armature_obj.data
	rig = armature.rylogic_rig
	match params.hands:
		case "left":
			sides = ["LEFT"]
		case "right":
			sides = ["RIGHT"]
		case "both":
			sides = ["LEFT", "RIGHT"]
		case _:
			raise ValueError(f"Unknown strike hands '{params.hands}'")

	# Each arm's shoulder is its chain's first joint, and its reach runs joint to joint to its palm contact, as 'Locomotion::ChainLength' measures it
	space = rig_desc.ModelSpace(armature_obj)
	shoulders: list[Vector] = []
	reaches: list[float] = []
	for side in sides:
		chain = next((c for c in rig.chains if c.role == "ARM" and c.side == side), None)
		bones = [armature.bones.get(ref.name) for ref in chain.bones] if chain is not None else []
		if not bones or any(bone is None for bone in bones):
			raise ValueError(f"The rig has no {side.lower()} arm chain")

		contact = next((c for c in rig.contacts if c.kind == "PALM" and c.bone == bones[-1].name), None)
		if contact is None:
			raise ValueError(f"The {side.lower()} arm has no palm contact on '{bones[-1].name}'")

		joints = [space.BoneRest(bone).to_translation() for bone in bones]
		joints.append(space.BoneRest(bones[-1]) @ (Vector(contact.offset) * space.scale))
		shoulders.append(joints[0])
		reaches.append(sum((joints[i + 1] - joints[i]).length for i in range(len(joints) - 1)))

	# The body frame is on the shoulders' centre. The strike frame faces it from the target, or from where the blow lands without one. Only a lone
	# hand holds the tool, so a two-hand blow lands at the wrists, as in 'Strikes::PlanBlow'.
	shoulder = sum(shoulders, Vector()) / len(shoulders)
	reach = sum(reaches) / len(reaches)
	contact = strike_surface.Sync(armature_obj)
	point, normal = contact if contact is not None else (None, None)
	frames = StrikeFrames(
		hands=params.hands,
		body=strike_path.BodyFrame(tuple(shoulder)),
		strike=strike_path.StrikeFrame(tuple(point) if point is not None else None, tuple(normal) if normal is not None else None, tuple(shoulder), reach, 0.0),
		shoulder=shoulder,
		reach=reach,
		target_point=point,
		target_normal=normal,
	)
	# Native playback includes torso motion; editable keys use the exact frames for the current time and target.
	from . import strike_preview
	preview = strike_preview.SESSION
	if preview is not None and preview.armature == armature_obj and preview.sample:
		# The rest-pose construction above supplies reach and overlay metadata only.
		for name in ("body", "strike"):
			# Native quaternions use XYZW; strike_path poses use Blender's WXYZ order.
			matrix = strike_preview.Frame(preview.sample[name])
			setattr(frames, name, (tuple(matrix.translation), tuple(matrix.to_quaternion())))
	return frames


def KeyPoses(frames: StrikeFrames, keys: list[strike_path.Key]) -> list[strike_path.Pose]:
	"""Return the world-space tool-head pose of each key."""
	return [strike_path.KeyPose(key, frames.hands, frames.body, frames.strike) for key in keys]


def PathPose(frames: StrikeFrames, keys: list[strike_path.Key], time: float) -> strike_path.Pose:
	"""Return the world-space tool-head pose at 'time' through the cycle."""
	return strike_path.SamplePath(keys, KeyPoses(frames, keys), time)


def AddKey(context: bpy.types.Context, armature_obj: bpy.types.Object) -> int:
	"""Insert a body-frame key on the current path at the preview time, or select the existing same-time key. Return its index."""
	# Selecting an existing phase never overwrites its authored pose or changes its coordinate frame.
	params, strike = _RequireStrike(armature_obj)
	strike_markers.BindControls(armature_obj, params)
	index = next((i for i, item in enumerate(params.keys) if item.time == strike.time), None)
	from . import strike_preview
	if index is None:
		# Validate before creating rows or objects; a failed native update cannot be replaced by an approximate success.
		keys = ReadKeys(params)
		errors = strike_path.KeyOrderErrors(keys)
		if errors:
			raise ValueError(f"Cannot add a strike key: {errors[0]}")
		native = strike_preview.SESSION is not None and strike_preview.SESSION.armature == armature_obj
		if native:
			strike_preview.Update()
			if strike_preview.SESSION is None:
				raise ValueError(strike_preview.STATUS)
		frames = Frames(armature_obj, params)
		if native:
			# Sample each authored trajectory in isolation, using its own contact and torso motion rather than the displayed blend.
			request, _ = strike_preview.SESSION.Request(blended=True)
			request = deepcopy(request)
			activity_params = next(item["params"] for item in request["gait"]["activities"] if item["name"] == request["activity"])
			samples = activity_params["samples"]
			request.update(times=[strike.time], goal_times=[])
		new_keys = []
		for sample_index, sample in enumerate(params.samples):
			# The saved model-space point supplies each sample's own normal without moving the editor target.
			body, strike_frame = frames.body, frames.strike
			normal = None
			if sample.has_surface:
				point = Vector((sample.x, sample.y, sample.z))
				_, normal = strike_surface.Contact(strike_surface.Geometry(armature_obj), point)
			if native:
				# Every solve must succeed before the shared layout or any sample's objects are changed.
				activity_params["samples"] = [samples[sample_index]]
				if normal is not None:
					request["target"] = {"position": [sample.x, sample.y, sample.z], "normal": list(normal)}
				result = strike_preview.SESSION.client.Request(request)["samples"][0]
				# Capture the shared pose and separation axis before separation and mirroring, regardless of arm chain order.
				matrix = strike_preview.Frame(result["path"])
				pose = (tuple(matrix.translation), tuple(matrix.to_quaternion()))
				across = tuple(result["across"]) if frames.hands == "both" else None
				body_matrix, strike_matrix = strike_preview.Frame(result["body"]), strike_preview.Frame(result["strike"])
				body, strike_frame = (tuple(body_matrix.translation), tuple(body_matrix.to_quaternion())), (tuple(strike_matrix.translation), tuple(strike_matrix.to_quaternion()))
			else:
				# Without a worker, insert on each sample's own rest-frame guide instead of copying another sample's path.
				if normal is not None:
					strike_frame = strike_path.StrikeFrame((sample.x, sample.y, sample.z), tuple(normal), tuple(frames.shoulder), frames.reach, 0.0)
				sample_keys = ReadKeys(params, sample)
				poses = [strike_path.KeyPose(item, frames.hands, body, strike_frame) for item in sample_keys]
				pose = strike_path.SamplePath(sample_keys, poses, strike.time)
				across = strike_path.SampleAcross(sample_keys, body, strike_frame, strike.time) if frames.hands == "both" else None
			new_keys.append(strike_path.KeyFromPose(strike.time, "body", pose, frames.hands, body, strike_frame, across))

		# Each sample's axis is re-expressed in its own Body frame, so axes that agreed in their Strike frames can disagree here. Check them as
		# 'Strikes' construction does, before any row or object is created.
		if frames.hands == "both":
			for a in range(len(new_keys)):
				for b in range(a + 1, len(new_keys)):
					if sum(p * q for p, q in zip(new_keys[a].across, new_keys[b].across)) <= 0:
						raise ValueError(f"Cannot add a strike key: the separation axes of samples {a + 1} and {b + 1} would be 90 degrees or more apart in the Body frame")

			# The new key splits a segment, so no blend of the samples may turn its separation axis to nearly opposite into or out of it
			index = sum(item.time < strike.time for item in params.keys)
			sample_keys = []
			for sample, new_key in zip(params.samples, new_keys, strict=True):
				keys = ReadKeys(params, sample)
				keys.insert(index, new_key)
				sample_keys.append(keys)
			errors = strike_path.SeparationTurnErrors(sample_keys)
			if errors:
				raise ValueError(f"Cannot add a strike key: {errors[0]}")
		key = new_keys[params.active_samples]

		# Create only the new source object and sort its row; neighbouring keys keep their objects and input channels.
		activity = armature_obj.data.rylogic_rig.activities[armature_obj.data.rylogic_rig.active_activity]
		index = sum(item.time < key.time for item in params.keys)
		item = params.keys.add()
		from . import strike_blend
		for sample, sample_key in zip(params.samples, new_keys, strict=True):
			pose = sample.poses.add()
			strike_markers.WriteKey(armature_obj, activity, sample, item, pose, sample_key)
			sample.poses.move(len(sample.poses) - 1, index)
		params.keys.move(len(params.keys) - 1, index)
		strike_markers.SyncActivityControls(armature_obj)
		if native:
			strike_preview.Update()
			if strike_preview.SESSION is None:
				raise ValueError(strike_preview.STATUS)
		else:
			PlaceKeys(armature_obj, params)

	# Make the resulting empty ready for G/R editing, including when Add was invoked from the key list.
	from . import strike_blend
	pose = strike_blend.Selected(params).poses[index]
	strike_markers.ReadKey(params.keys[index], pose)
	params.active_keys = index
	for obj in context.selected_objects:
		obj.select_set(False)
	control = pose.control
	control.hide_set(False)
	context.view_layer.objects.active = control
	control.select_set(True)
	return index


def DrawLines(armature_obj: bpy.types.Object, add: Any) -> None:
	"""Add the overlay lines of the armature's active strike by calling add(colour_name, width_name, points). Draws nothing if it cannot be evaluated."""
	# Only a strike with a valid rig and keys that form a path has one. Keys being edited may be out of order for a while.
	params = ActiveStrike(armature_obj)
	if params is None:
		return

	try:
		keys = ReadKeys(params)
		frames = Frames(armature_obj, params)
	except ValueError:
		return
	if strike_path.KeyOrderErrors(keys):
		return

	def DrawPath(colour, path):
		"""Close one trajectory without joining separate hands."""
		# Each line segment needs both endpoints.
		add(colour, "NORMAL", [p for i in range(PATH_SAMPLES) for p in (path[i], path[(i + 1) % PATH_SAMPLES])])

	# Use production torso-adjusted goals during native playback; otherwise this is a rest-pose guide only.
	from . import strike_preview
	preview = strike_preview.SESSION
	if preview is not None and preview.armature == armature_obj and preview.sample:
		# Join consecutive phases of each hand separately, never across the gap between fists.
		for hand in preview.sample["hands"]:
			add("RESIDUAL", "ACTIVE", [Vector(hand["head"]["position"]), Vector(hand["goal"]["position"])])
		for path in zip(*preview.path, strict=True):
			DrawPath("PATH", path)
		if len(preview.actual_path) == PATH_SAMPLES:
			# Only a complete trajectory for these authored inputs can be compared with the requested curve.
			for path in zip(*preview.actual_path, strict=True):
				DrawPath("ACTUAL_PATH", path)
	else:
		# This lightweight guide remains usable without the native tool installed.
		poses = KeyPoses(frames, keys)
		path = [Vector(strike_path.SamplePath(keys, poses, i / PATH_SAMPLES)[0]) for i in range(PATH_SAMPLES)]
		DrawPath("PATH", path)

	# Small selectable empties supply key axes; only reference frames need additional overlay marks.
	add("FRAME", "NORMAL", _Cross(frames.shoulder, 0.03))
	strike_origin = Vector(frames.strike[0])
	add("FRAME", "NORMAL", _Cross(strike_origin, 0.03))
	if frames.target_point is not None:
		add("FRAME", "NORMAL", [frames.target_point, frames.target_point + frames.target_normal * 0.15])


def OnTimeChanged(strike: Any, context: bpy.types.Context) -> None:
	"""Update native playback when the preview time changes."""
	# Direct key controls are inputs, so scrubbing never moves them or rewrites their authored poses.
	from . import strike_preview
	if strike_preview.BUSY:
		# Pose restoration and cycle measurement must not trigger recursive native calls.
		return
	if strike_preview.SESSION is not None and strike_preview.SESSION.armature.data.rylogic_rig.strike == strike:
		# Native failures are displayed by the strike panel and restore the authoring pose.
		strike_preview.Update()


def _RequireStrike(armature_obj: bpy.types.Object) -> tuple[Any, Any]:
	"""Return the active strike's parameters and the rig's strike settings. Raises ValueError if the active activity is not a strike."""
	params = ActiveStrike(armature_obj)
	if params is None:
		raise ValueError("The active activity is not a strike")

	return params, armature_obj.data.rylogic_rig.strike


def _Cross(centre: Vector, size: float) -> list[Vector]:
	"""Return the lines of a small cross on the world axes."""
	return [centre + Vector(d) * s for d in ((size, 0, 0), (0, size, 0), (0, 0, size)) for s in (-1, 1)]
