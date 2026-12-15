"""Authoring of a 'strike' activity's keyed tool-head path in Blender.

The author poses an object, the tool head, where the head of the tool (e.g. a pickaxe) should be at a moment of the strike, then captures that pose as a
key of the active strike activity. Keys are measured in the "body" frame on the striking shoulder or in the "strike" frame on the target's surface (see
'strike_path.py'). An optional target object stands in for what is struck: the strike frame follows it, so moving the target shows how the keyed path
adapts to near and far targets. The overlay draws the path that the runtime will follow, and the head can be moved along it by time or by the timeline.

The rig's model space is Blender's world space without the armature's scale (see 'rig_desc.ModelSpace'), so these frames are measured in world space.
"""

import math
from dataclasses import dataclass
from typing import Any

import bpy
from bpy.app.handlers import persistent
from mathutils import Matrix, Quaternion, Vector

from . import rig_desc, strike_path

# Keys closer in time than this are the same key, so capturing at a key's time replaces it
KEY_TIME_TOLERANCE = 0.005

# The number of path samples drawn per cycle
PATH_SAMPLES = 96


@dataclass
class StrikeFrames:
	"""The frames that a strike's keys are measured in, for the rig's guide pose."""

	hands: str
	body: strike_path.Pose
	strike: strike_path.Pose
	shoulder: Vector
	reach: float
	target_point: Vector | None
	target_radius: float


def ActiveStrike(armature_obj: bpy.types.Object) -> Any | None:
	"""Return the parameters of the armature's active activity if it is a strike, otherwise None."""
	rig = armature_obj.data.rylogic_rig
	if not 0 <= rig.active_activity < len(rig.activities):
		return None

	activity = rig.activities[rig.active_activity]
	return activity.params_strike if activity.type == "strike" else None


def ReadKeys(params: Any) -> list[strike_path.Key]:
	"""Return the keys of a strike's parameters."""
	return [strike_path.Key(time=k.time, frame=k.frame, pos=(k.x, k.y, k.z), rot=(k.rx, k.ry, k.rz)) for k in params.keys]


def WriteKeys(params: Any, keys: list[strike_path.Key]) -> None:
	"""Replace the keys of a strike's parameters with 'keys'."""
	# Rebuild the list, as Blender collections cannot be reordered in place
	params.keys.clear()
	for key in keys:
		item = params.keys.add()
		item.time, item.frame = key.time, key.frame
		item.x, item.y, item.z = key.pos
		item.rx, item.ry, item.rz = key.rot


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
	strike = armature.rylogic_rig.strike
	shoulder = sum(shoulders, Vector()) / len(shoulders)
	reach = sum(reaches) / len(reaches)
	point = strike.target.matrix_world.to_translation() if strike.target is not None else None
	radius = strike.target_radius if point is not None else 0.0
	tool_length = strike.tool_length if len(sides) == 1 else 0.0
	return StrikeFrames(
		hands=params.hands,
		body=strike_path.BodyFrame(tuple(shoulder)),
		strike=strike_path.StrikeFrame(tuple(point) if point is not None else None, radius, tuple(shoulder), reach, tool_length),
		shoulder=shoulder,
		reach=reach,
		target_point=point,
		target_radius=radius,
	)


def KeyPoses(frames: StrikeFrames, keys: list[strike_path.Key]) -> list[strike_path.Pose]:
	"""Return the world-space tool-head pose of each key."""
	return [strike_path.KeyPose(key, frames.hands, frames.body, frames.strike) for key in keys]


def PathPose(frames: StrikeFrames, keys: list[strike_path.Key], time: float) -> strike_path.Pose:
	"""Return the world-space tool-head pose at 'time' through the cycle."""
	return strike_path.SamplePath(keys, KeyPoses(frames, keys), time)


def ObjectPose(obj: bpy.types.Object) -> strike_path.Pose:
	"""Return the world-space pose of 'obj', without its scale."""
	location, rotation, _ = obj.matrix_world.decompose()
	return (tuple(location), tuple(rotation.normalized()))


def SetObjectPose(obj: bpy.types.Object, pose: strike_path.Pose) -> None:
	"""Move 'obj' to the world-space 'pose', keeping its scale."""
	_, _, scale = obj.matrix_world.decompose()
	obj.matrix_world = Matrix.LocRotScale(Vector(pose[0]), Quaternion(pose[1]), scale)


def CaptureKey(armature_obj: bpy.types.Object) -> int:
	"""Add a key, or replace the key at the same time, from the tool head's pose at the strike time. Returns the key's index.

	Raises ValueError if there is no active strike, no tool head or the rig lacks the striking arms.
	"""
	# Measure the head's pose in the chosen frame
	params, strike = _RequireStrike(armature_obj)
	if strike.head is None:
		raise ValueError("Set the strike's Tool Head object first")

	frames = Frames(armature_obj, params)
	key = strike_path.CaptureKey(strike.time, strike.frame, ObjectPose(strike.head), frames.hands, frames.body, frames.strike)

	# Replace the nearest key in time, so that capturing again refines a key, and keep the keys in time order
	keys = strike_path.InsertKey(ReadKeys(params), key, KEY_TIME_TOLERANCE)
	WriteKeys(params, keys)
	index = next(i for i, k in enumerate(keys) if k is key)
	params.active_keys = index
	return index


def GoToKey(armature_obj: bpy.types.Object) -> None:
	"""Set the strike time and frame to the active key's, and put the tool head at its pose. Raises ValueError if there is no key to go to."""
	# Setting the time also moves the head when it follows the path, so place the head exactly afterwards
	params, strike = _RequireStrike(armature_obj)
	if not 0 <= params.active_keys < len(params.keys):
		raise ValueError("The strike has no active key")

	item = params.keys[params.active_keys]
	strike.time, strike.frame = item.time, item.frame
	if strike.head is not None:
		frames = Frames(armature_obj, params)
		SetObjectPose(strike.head, KeyPoses(frames, ReadKeys(params))[params.active_keys])


def SnapHead(armature_obj: bpy.types.Object) -> None:
	"""Put the tool head on the path at the strike time. Raises ValueError if there is no active strike or tool head."""
	params, strike = _RequireStrike(armature_obj)
	if strike.head is None:
		raise ValueError("Set the strike's Tool Head object first")

	keys = ReadKeys(params)
	errors = strike_path.KeyOrderErrors(keys)
	if errors:
		raise ValueError(f"The strike's keys cannot form a path: {errors[0]}")

	SetObjectPose(strike.head, PathPose(Frames(armature_obj, params), keys, strike.time))


def AddHead(context: bpy.types.Context, armature_obj: bpy.types.Object) -> bpy.types.Object:
	"""Create a tool-head empty on the path at the strike time, and make it the strike's tool head."""
	# Arrows show the head's axes: -Y is the striking face and +Z runs along the handle
	head = bpy.data.objects.new("StrikeHead", None)
	head.empty_display_type = "ARROWS"
	head.empty_display_size = 0.1
	context.collection.objects.link(head)
	armature_obj.data.rylogic_rig.strike.head = head
	params = ActiveStrike(armature_obj)
	if params is not None and not strike_path.KeyOrderErrors(ReadKeys(params)):
		SnapHead(armature_obj)

	return head


def AddTarget(context: bpy.types.Context, armature_obj: bpy.types.Object) -> bpy.types.Object:
	"""Create a target empty where a target-less blow lands, and make it the strike's target."""
	# Start at the default landing point so that adding the target does not move the path
	strike = armature_obj.data.rylogic_rig.strike
	params = ActiveStrike(armature_obj)
	target = bpy.data.objects.new("StrikeTarget", None)
	target.empty_display_type = "SPHERE"
	target.empty_display_size = 0.05
	context.collection.objects.link(target)
	if params is not None:
		target.location = Vector(Frames(armature_obj, params).strike[0])

	strike.target = target
	strike.target_radius = 0.0
	return target


def DrawLines(armature_obj: bpy.types.Object, add: Any) -> None:
	"""Add the overlay lines of the armature's active strike by calling add(colour_name, width_name, points). Draws nothing if it cannot be evaluated."""
	# Only a strike with a valid rig and keys that form a path has one. Keys being edited may be out of order for a while.
	params = ActiveStrike(armature_obj)
	if params is None:
		return

	keys = ReadKeys(params)
	if strike_path.KeyOrderErrors(keys):
		return
	try:
		frames = Frames(armature_obj, params)
	except ValueError:
		return

	# The path as a closed loop
	poses = KeyPoses(frames, keys)
	path = [Vector(strike_path.SamplePath(keys, poses, i / PATH_SAMPLES)[0]) for i in range(PATH_SAMPLES)]
	add("PATH", "NORMAL", [p for i in range(PATH_SAMPLES) for p in (path[i], path[(i + 1) % PATH_SAMPLES])])

	# Each key's head axes: the face direction (-Y) and the handle (+Z). The contact key and the active key stand out.
	size = 0.08
	for index, (key, pose) in enumerate(zip(keys, poses)):
		origin = Vector(pose[0])
		rotation = Quaternion(pose[1])
		face = origin + rotation @ Vector((0, -size, 0))
		handle = origin + rotation @ Vector((0, 0, size * 2))
		width = "ACTIVE" if index == params.active_keys else "NORMAL"
		add("KEY_STRIKE" if key.frame == "strike" else "KEY_BODY", width, [origin, face, origin, handle])

	# The shoulder that body keys are measured from, and the target's surface where strike keys are measured
	add("FRAME", "NORMAL", _Cross(frames.shoulder, 0.03))
	strike_origin = Vector(frames.strike[0])
	add("FRAME", "NORMAL", _Cross(strike_origin, 0.03))
	if frames.target_point is not None and frames.target_radius > 0.0:
		add("FRAME", "NORMAL", _Circle(frames.target_point, frames.target_radius))


@persistent
def _OnFrameChange(scene, depsgraph) -> None:
	"""Move each strike's time with the timeline when it follows it, which moves its tool head along the path."""
	# The scene's frame range is one strike cycle
	span = scene.frame_end - scene.frame_start + 1
	if span <= 0:
		return

	time = ((scene.frame_current - scene.frame_start) % span) / span
	for obj in scene.objects:
		if obj.type == "ARMATURE" and obj.data.rylogic_rig.strike.use_timeline and ActiveStrike(obj) is not None:
			obj.data.rylogic_rig.strike.time = min(time, 0.999)


def OnTimeChanged(strike: Any, context: bpy.types.Context) -> None:
	"""Move the tool head along the path as the strike time changes, when it follows the path."""
	# Find the armature that owns these settings; a failure to evaluate leaves the head where it is
	if not strike.follow_path or strike.head is None:
		return

	armature_obj = next((obj for obj in bpy.data.objects if obj.type == "ARMATURE" and obj.data.rylogic_rig.strike == strike), None)
	if armature_obj is None or ActiveStrike(armature_obj) is None:
		return
	try:
		SnapHead(armature_obj)
	except ValueError:
		pass


def _RequireStrike(armature_obj: bpy.types.Object) -> tuple[Any, Any]:
	"""Return the active strike's parameters and the rig's strike settings. Raises ValueError if the active activity is not a strike."""
	params = ActiveStrike(armature_obj)
	if params is None:
		raise ValueError("The active activity is not a strike")

	return params, armature_obj.data.rylogic_rig.strike


def _Cross(centre: Vector, size: float) -> list[Vector]:
	"""Return the lines of a small cross on the world axes."""
	return [centre + Vector(d) * s for d in ((size, 0, 0), (0, size, 0), (0, 0, size)) for s in (-1, 1)]


def _Circle(centre: Vector, radius: float) -> list[Vector]:
	"""Return the lines of a horizontal circle."""
	rim = [centre + Vector((math.cos(a), math.sin(a), 0.0)) * radius for a in (2 * math.pi * i / 32 for i in range(32))]
	return [p for i in range(32) for p in (rim[i], rim[(i + 1) % 32])]


def Register() -> None:
	"""Install the timeline handler."""
	bpy.app.handlers.frame_change_post.append(_OnFrameChange)


def Unregister() -> None:
	"""Remove the timeline handler."""
	bpy.app.handlers.frame_change_post.remove(_OnFrameChange)
