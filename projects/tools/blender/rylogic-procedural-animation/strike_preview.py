"""Native strike playback, linked tool visualization, and contact-surface testing."""

import json
from functools import lru_cache
from pathlib import Path
import re
import time

import bpy
from bpy.app.handlers import persistent
from mathutils import Matrix, Quaternion, Vector

from . import authoring, gait_desc, limits, native_preview, rig_desc, strike_markers, strike_surface, strike_tool


# The preview owns temporary pose overrides, never an action or a baked animation.
SESSION = None
STATUS = ""
BUSY = False
# Only plain identity/configuration survive history changes; Blender replaces the rig's RNA wrappers.
_RESUME_AFTER_CHANGE = None
# Undo snapshots can contain a temporary preview pose; keep enough original state with that snapshot to recover it after undo.
RESTORE_KEY = "_rylogic_strike_preview_restore"


@lru_cache(maxsize=1)
def _LibraryCollections(revision: tuple[str, int, int]) -> tuple[str, ...]:
	"""Read collection names for one file revision without linking any datablocks."""
	# String-property searches run on redraw; retain the current library's names until its path, timestamp or size changes.
	path, _, _ = revision
	with bpy.data.libraries.load(path, link=True) as (source, _):
		# Leaving the destination empty reads metadata only, keeping unselected tool geometry out of the scene.
		return tuple(sorted(source.collections))


def ToolCollections(file_path: str) -> tuple[str, ...]:
	"""Return selectable collection names from the tool library, or an actionable library error."""
	# Resolve relative paths against the current .blend, just as Link Tool does.
	if not file_path:
		# An unconfigured picker has no implied source library.
		raise ValueError("Choose a tool .blend file")
	path = Path(bpy.path.abspath(file_path))
	if path.suffix.lower() != ".blend":
		# The picker is for Blender collections, not a generic mesh importer.
		raise ValueError("Choose a tool .blend file")
	try:
		# File revision keys keep the search results current after an external library save.
		stat = path.stat()
		names = _LibraryCollections((str(path), stat.st_mtime_ns, stat.st_size))
	except (OSError, RuntimeError) as error:
		# The panel displays this diagnostic instead of silently showing an empty dropdown.
		raise ValueError(f"Cannot read tool library '{path.name}': {error}") from error
	if not names:
		# An empty library cannot supply either required collection.
		raise ValueError(f"Tool library '{path.name}' contains no collections")
	return names


def Armature(context):
	"""Find the authoring rig while its armature, key empty, target or tool instance is selected."""
	# Keep strike controls available while an author moves the target in the viewport.
	obj = context.active_object
	if obj is not None and obj.type == "ARMATURE":
		# The ordinary rig-selection workflow needs no preview session.
		return obj
	if obj is not None and obj.get(strike_markers.CONTROL_TAG) and obj.parent is not None and obj.parent.type == "ARMATURE":
		return obj.parent
	for rig in context.scene.objects:
		# Only explicitly assigned authoring objects identify an owner.
		if rig.type == "ARMATURE":
			# Collection pointers live on the armature data, not on the guide object.
			settings = rig.data.rylogic_rig.strike
			if obj is not None and (obj == settings.tool_instance or any(obj == activity.surface.target or obj in strike_surface.Meshes(activity.surface) for activity in rig.data.rylogic_rig.activities)):
				# Selecting an unrelated object never silently retargets authoring controls.
				return rig
	return None


def Frame(value):
	"""Convert a native position and XYZW quaternion into a Blender rigid matrix."""
	# Blender stores quaternion components in WXYZ order.
	x, y, z, w = value["rotation"]
	return Matrix.LocRotScale(Vector(value["position"]), Quaternion((w, x, y, z)), None)


def DescribeFrame(matrix):
	"""Return a rigid frame in the native rig's JSON convention."""
	# Uniform scale belongs to the source geometry, not to the tool-head transform.
	position, rotation, scale = matrix.decompose()
	if any(abs(value - 1) > 1e-4 for value in scale):
		# Scaling a marker changes the meaning of its grip and cannot be ignored.
		raise ValueError("Tool grip and head frames must have scale 1")
	return {"position": list(position), "rotation": [rotation.x, rotation.y, rotation.z, rotation.w]}


def ToolFrames(armature_obj, hands):
	"""Return the linked tool's main grip and striking head in the visual collection's local space."""
	# Frame markers may live in a separate physics collection, as they do in a cooked tool asset.
	settings = armature_obj.data.rylogic_rig.strike
	if hands == "both":
		# The runtime's two-hand strike uses fists, not a single held tool.
		raise ValueError("Linked tools require a one-handed strike")
	if settings.tool_instance is None or settings.tool_instance.instance_collection is None or settings.tool_frames is None:
		# A partly configured tool is not equivalent to a bare-handed preview.
		raise ValueError("Link a model collection and a handle-frame collection first")
	names = {}
	for obj in settings.tool_frames.all_objects:
		# Blender gives duplicated markers numeric suffixes; the cooker uses the same naming rule.
		if obj.type == "EMPTY":
			# Only the two required frames are relevant to this hand.
			name = re.sub(r"\.\d{3}$", "", obj.name)
			if name in (f"grip.main.{'R' if hands == 'right' else 'L'}", "head"):
				# Ambiguous markers must be corrected in the source rather than guessed.
				if name in names:
					# Two possible hitting points would make the preview disagree with export.
					raise ValueError(f"More than one tool marker named '{name}'")
				names[name] = obj
	grip_name = f"grip.main.{'R' if hands == 'right' else 'L'}"
	if grip_name not in names or "head" not in names:
		# The visual and physics collections must describe the same authored tool origin.
		raise ValueError(f"Handle collection needs '{grip_name}' and 'head' empties")
	offset = Matrix.Translation(-settings.tool_instance.instance_collection.instance_offset)
	grip, head = offset @ names[grip_name].matrix_world, offset @ names["head"].matrix_world
	DescribeFrame(grip)
	DescribeFrame(head)
	return grip, head


def LinkTool(context, armature_obj):
	"""Link the chosen visual and handle collections and create a local visual instance."""
	# Linked source collections remain read-only; only their instance is moved by the preview.
	settings = armature_obj.data.rylogic_rig.strike
	path = Path(bpy.path.abspath(settings.tool_file))
	if not path.is_file():
		# Blender library failures should be actionable before creating a preview object.
		raise ValueError("Choose the tool's .blend file")
	with bpy.data.libraries.load(str(path), link=True) as (source, destination):
		# Require exact collection names, avoiding an accidentally linked whole source scene.
		required = list(dict.fromkeys((settings.tool_collection, settings.handle_collection)))
		if any(not name or name not in source.collections for name in required):
			# Both names are authoring choices, not conventions imposed on a reusable add-on.
			raise ValueError("Choose existing model and handle-frame collection names from the tool file")
		destination.collections = required.copy()
	linked = dict(zip(required, destination.collections))
	if settings.tool_instance is None:
		# The helper lives outside the rig's export collection.
		instance = bpy.data.objects.new("StrikeTool", None)
		settings.tool_instance = instance
	authoring.LinkObject(armature_obj, settings.tool_instance)
	settings.tool_instance.instance_type = "COLLECTION"
	settings.tool_instance.instance_collection = linked[settings.tool_collection]
	settings.tool_frames = linked[settings.handle_collection]
	ToolFrames(armature_obj, strike_tool.ActiveStrike(armature_obj).hands)


def Restore(armature_obj):
	"""Restore an original authoring state, including one resurrected by Blender's undo history."""
	# Resolve datablocks by name after undo/load, when Python references from the previous scene are no longer valid.
	if RESTORE_KEY not in armature_obj:
		# Normal authored objects have no transient preview state.
		return
	state = json.loads(armature_obj[RESTORE_KEY])
	SetConnections(armature_obj, state["connected"])
	for name, matrix in state["pose"].items():
		# The marker belongs to this exact undo snapshot of the armature.
		armature_obj.pose.bones[name].matrix_basis = Matrix(matrix)
	for bone, name, muted in state["constraints"]:
		# Constraint names are unique within their owning bone. Evaluators deleted during preview have nothing to restore.
		constraint = armature_obj.pose.bones[bone].constraints.get(name)
		if constraint is not None:
			constraint.mute = muted
	animation = armature_obj.animation_data
	if animation:
		# Restore the action's original slot as well as all authored evaluator mute values.
		animation.action = bpy.data.actions[state["action"]] if state["action"] else None
		if animation.action and hasattr(animation, "action_slot"):
			# Slot identifiers survive undo and do not depend on RNA object identity. Blender before 4.4 has no action slots.
			animation.action_slot = next(slot for slot in animation.action.slots if slot.identifier == state["slot"]) if state["slot"] else None
		for name, muted in state["nla"]:
			# Do not enable a track that the author had already muted.
			track = animation.nla_tracks.get(name)
			if track is not None:
				track.mute = muted
		for path, index, muted in state["drivers"]:
			# Driver identity includes the component within a vector property.
			driver = next((driver for driver in animation.drivers if driver.data_path == path and driver.array_index == index), None)
			if driver is not None:
				driver.mute = muted
	for name, matrix in state["objects"]:
		# Helpers can be absent after a user deletes them; their absence does not prevent restoring the skeleton.
		obj = bpy.data.objects.get(name)
		if obj is not None:
			# Only objects explicitly owned by this preview are moved.
			obj.matrix_world = Matrix(matrix)
	del armature_obj[RESTORE_KEY]
	armature_obj.update_tag()


def SetConnections(armature_obj, values):
	"""Temporarily change Blender's edit-only joint-pinning flags without moving rest bones or changing the user's selection."""
	# Blender ignores pose translations on connected bones, whereas the native solver supplies every joint's model-space position.
	if all(armature_obj.data.bones[name].use_connect == connected for name, connected in values):
		# Most cleanup calls have nothing left to change.
		return
	context = bpy.context
	active = context.view_layer.objects.active
	selected = armature_obj.select_get()
	mode = armature_obj.mode
	try:
		# Edit-bone flags are read-only through bpy.types.Bone.
		context.view_layer.objects.active = armature_obj
		armature_obj.select_set(True)
		if mode != "OBJECT":
			# Only this rig changes mode, not a previously selected helper.
			bpy.ops.object.mode_set(mode="OBJECT")
		bpy.ops.object.mode_set(mode="EDIT")
		for name, connected in values:
			# Rest transforms remain unchanged; restoring a connection returns an originally connected joint to the same parent tail.
			armature_obj.data.edit_bones[name].use_connect = connected
		bpy.ops.object.mode_set(mode="OBJECT")
	finally:
		# Restore the mode and selection even when Blender rejects an edit operation.
		if armature_obj.mode != mode:
			# The author may have started playback from Pose Mode.
			bpy.ops.object.mode_set(mode=mode)
		armature_obj.select_set(selected)
		context.view_layer.objects.active = active


class LoopLimitCheck:
	"""Incremental unconstrained loop sampling and local refinement, retaining rest-space rotations for non-shrinking limit expansion."""

	def __init__(self, armature_obj, request, phases, step, signature):
		"""Snapshot native inputs and the sampled domain without changing the displayed pose."""
		# Keep the original rest hierarchy, but remove constraints only from the private worker request.
		self.armature = armature_obj
		self.bones = {bone["name"]: bone for bone in request["rig"]["bones"]}
		self.rest = {name: Frame({"position": (0, 0, 0), "rotation": bone["rotation"]}).to_quaternion() for name, bone in self.bones.items()}
		self.samples = {name: [] for name, bone in self.bones.items() if "limit" in bone}
		self.request = json.loads(json.dumps(request))
		for bone in self.request["rig"]["bones"]:
			bone.pop("limit", None)
		self.request["goal_times"] = []
		self.request["diagnostics_only"] = False
		self.signature = signature
		self.pending = sorted(set(phases))
		self.phases = set()
		self.step = step
		self.refinements = 0
		self.current = False
		self.worst = None

	def Step(self, client):
		"""Solve at most eight phases and refine the worst sampled peak over four progressively smaller intervals."""
		# Full skeletons are required: hand residuals cannot reveal ankle, finger or other joint violations.
		phases = self.pending[:8]
		del self.pending[:8]
		response = client.Request({**self.request, "times": phases})
		for phase, sample in zip(phases, response["samples"], strict=True):
			rotations = {bone["name"]: Frame(bone).to_quaternion() for bone in sample["bones"]}
			if rotations.keys() != self.bones.keys():
				raise ValueError("Loop limit checking requires a complete native skeleton sample")
			for name, values in self.samples.items():
				# Remove the posed parent and local rest orientation, matching limits.PoseRotation without posing Blender.
				parent = self.bones[name]["parent"]
				local = rotations[parent].conjugated() @ rotations[name] if parent is not None else rotations[name]
				rotation = (self.rest[name].conjugated() @ local).normalized()
				values.append(rotation)
				excess = limits.LimitExcess(self.armature.data.bones[name].rylogic_rig, rotation)
				if self.worst is None or excess > self.worst[0]:
					self.worst = (excess, phase, name)
			self.phases.add(phase)

		# The coarse pass covers the entire cycle; refinement improves its worst candidate without claiming a continuous maximum.
		if not self.pending and self.worst is not None and self.worst[0] > limits.LIMIT_TOLERANCE and self.refinements != 4:
			phase = self.worst[1]
			candidates = {min((phase + self.step * i / 4) % 1, strike_tool.LAST_PHASE) for i in range(-4, 5)}
			self.pending = sorted(candidates - self.phases)
			self.step /= 4
			self.refinements += 1
		self.current = not self.pending


class Preview:
	"""A native preview and the original authoring state it temporarily replaces."""

	def __init__(self, armature_obj):
		"""Capture the original authoring state without changing the document."""
		# The preview owns only the active strike.
		if strike_tool.ActiveStrike(armature_obj) is None:
			raise ValueError("Select a strike activity first")

		# Retain the exact pre-preview transforms, action slot, constraints, NLA and drivers for restoration.
		self.armature = armature_obj
		self.client = None
		self.sample = None
		self.blend = {}
		self.path = []
		self.actual_path = []
		self.path_changed_at = time.monotonic()
		self.signature = None
		self.last_time = None
		self.ignore_limits = False
		self.limit_check = None
		self.playing = False
		self.touring = False
		self.clock = time.monotonic()
		self.tour_index = 0
		self.check_results = []
		self.check_signature = None
		self.check_current = False
		self.check_pending = []
		self.check_request = None
		self.pose = {bone.name: bone.matrix_basis.copy() for bone in armature_obj.pose.bones}
		self.animation = armature_obj.animation_data
		self.action = self.animation.action if self.animation else None
		self.slot = getattr(self.animation, "action_slot", None) if self.animation else None
		self.muted = [(constraint, constraint.mute) for bone in armature_obj.pose.bones for constraint in bone.constraints]
		if self.animation:
			# NLA and drivers can otherwise overwrite native matrices after a timeline change.
			self.muted += [(track, track.mute) for track in self.animation.nla_tracks]
			self.muted += [(driver, driver.mute) for driver in self.animation.drivers]
		self.tool = None
		self.activity = armature_obj.data.rylogic_rig.activities[armature_obj.data.rylogic_rig.active_activity].name

	def Begin(self, context, executable):
		"""Measure the authored gait, then take temporary ownership of the rig's pose."""
		# An undo entry made during preview carries this original state rather than permanently losing its action.
		armature_obj = self.armature
		animation = self.animation
		state = {
			"pose": {name: [list(row) for row in matrix] for name, matrix in self.pose.items()},
			"action": self.action.name if self.action else None,
			"slot": self.slot.identifier if self.slot else None,
			"constraints": [(bone.name, constraint.name, constraint.mute) for bone in armature_obj.pose.bones for constraint in bone.constraints],
			"connected": [(bone.name, bone.use_connect) for bone in armature_obj.data.bones],
			"nla": [(track.name, track.mute) for track in animation.nla_tracks] if animation else [],
			"drivers": [(driver.data_path, driver.array_index, driver.mute) for driver in animation.drivers] if animation else [],
			"objects": [],
		}
		armature_obj[RESTORE_KEY] = json.dumps(state)
		self.BindTool(armature_obj.data.rylogic_rig.strike.tool_instance)
		self.rig = rig_desc.BuildRigDesc(armature_obj)
		self.gait = gait_desc.BuildGaitDesc(armature_obj, context)
		self.client = native_preview.Client([str(executable), "-PreviewActivity"], timeout_s=10)
		if self.animation:
			# Detaching the action is temporary and never removes it from bpy.data.
			self.animation.action = None
		for item, _ in self.muted:
			# Native playback is the sole pose authority during preview.
			item.mute = True
		SetConnections(armature_obj, [(bone.name, False) for bone in armature_obj.data.bones])

	def BindTool(self, tool):
		"""Adopt a visual tool at the current phase, retaining its original transform for preview restoration."""
		# A tool first linked during preview needs the same Stop/Undo restoration as one present at startup.
		state = json.loads(self.armature[RESTORE_KEY])
		if tool is not None and all(name != tool.name for name, _ in state["objects"]):
			state["objects"].append((tool.name, [list(row) for row in tool.matrix_world]))
			self.armature[RESTORE_KEY] = json.dumps(state)

		# Reposition even an identical replacement, and exclude library-loading time from the playback clock.
		self.tool = tool
		self.signature = None
		self.clock = time.monotonic()

	def Request(self, blended=False, ignore_limits=None):
		"""Build the current native input from authoritative keys, surface geometry and tool metadata."""
		# The cached gait measures authored cycles only; changing a cycle or rig requires Refresh Preview.
		armature_obj = self.armature
		rig = armature_obj.data.rylogic_rig
		settings = rig.strike
		strike_markers.SyncActivityControls(armature_obj)
		activity = rig.activities[rig.active_activity]
		if activity.name != self.activity or activity.type != "strike":
			# Changing activity is explicit because it may change the rig's controlled chains.
			raise ValueError("Stop or refresh the preview after changing the active activity")
		strike_markers.BindControls(armature_obj, activity.params_strike)
		params = gait_desc.ActivityParams(activity)
		if not blended and activity.params_strike.blend_mode == "EDIT":
			# A one-sample native field lets the author tune this pose without interpolation from other samples.
			from . import strike_blend
			strike_blend.Selected(activity.params_strike)
			params["samples"] = [params["samples"][activity.params_strike.active_samples]]
		gait = {**self.gait, "activities": [{**item, "params": params} if item["name"] == self.activity else item for item in self.gait["activities"]]}
		# Limits can be widened while previewing; topology and measured gait still require Refresh Preview.
		ignore_limits = self.ignore_limits if ignore_limits is None else ignore_limits
		bones = []
		for cached in self.rig["bones"]:
			desc = {key: value for key, value in cached.items() if key != "limit"}
			limit = None if ignore_limits else rig_desc.JointLimitDesc(armature_obj.data.bones[cached["name"]].rylogic_rig)
			if limit is not None:
				desc["limit"] = limit
			bones.append(desc)
		request = {"rig": {**self.rig, "bones": bones}, "gait": gait, "activity": self.activity}
		contact = strike_surface.Sync(armature_obj)
		if contact is not None:
			# The surface defines both position and orientation; no target radius is inferred.
			point, normal = contact
			request["target"] = {"position": list(point), "normal": list(normal)}
		grip = None
		if not strike_tool.BareHands(activity.params_strike) and settings.tool_instance:
			# The actual tool length and orientation come from its authored grip/head markers.
			grip, head = ToolFrames(armature_obj, activity.params_strike.hands)
			request["tool"] = {**DescribeFrame(grip.inverted() @ head), "wrap": settings.tool_wrap}
		return request, grip

	def Update(self):
		"""Re-evaluate live inputs and apply the native bone poses without changing the saved animation."""
		# A stable signature avoids feeding our own pose writes back into native evaluation.
		armature_obj = self.armature
		rig = armature_obj.data.rylogic_rig
		settings = rig.strike
		activity = rig.activities[rig.active_activity]
		strike_surface.Visibility(armature_obj)

		# Tool Instance can change in Advanced Setup during preview. Rebind first so the pose moves the current tool and Stop can restore it.
		if settings.tool_instance != self.tool:
			self.BindTool(settings.tool_instance)
		request, grip = self.Request()
		signature = json.dumps(request, separators=(",", ":"), sort_keys=True)
		changed = signature != self.signature
		if self.check_results:
			# Geometry away from the displayed contact can invalidate a domain check without changing the displayed pose.
			self.check_current = self.check_current and self.check_signature == self.SurfaceSignature()
		if not changed and settings.time == self.last_time:
			# Pose writes cause dependency updates too; do not feed those back into native evaluation.
			return
		# Solve the displayed pose only; the path and key frames need the cheaper native goal evaluation.
		request["times"] = [settings.time]
		request["goal_times"] = []
		if changed:
			# The overlay uses native goals including torso motion, rather than the rest-pose approximation.
			self.actual_path = []
			self.path_changed_at = time.monotonic()
			request["goal_times"] = [i / strike_tool.PATH_SAMPLES for i in range(strike_tool.PATH_SAMPLES)] + [key.time for key in activity.params_strike.keys]
		response = self.client.Request(request)
		if not isinstance(response.get("goals"), list):
			# An older preview executable returns solved samples only and cannot serve this editor's lightweight path requests.
			raise ValueError("The selected p3d does not support goal-only preview sampling; rebuild p3d and refresh Native Preview")
		if not isinstance(response.get("blend"), dict):
			# The body-control display and pose must use one matching native blend-space contract.
			raise ValueError("The selected p3d does not support strike blend spaces; select the updated p3d and refresh Native Preview")
		self.sample = response["samples"][0]
		self.blend = response["blend"]
		if changed:
			# Retain only the overlay frames; bone matrices are needed for the current time alone.
			goals = response["goals"]
			self.path = [tuple(Vector(head["position"]) for head in goal["heads"]) for goal in goals[:strike_tool.PATH_SAMPLES]]
			strike_markers.SyncFrames(armature_obj, activity.params_strike, [(Frame(goal["body"]), Frame(goal["strike"])) for goal in goals[strike_tool.PATH_SAMPLES:]])
		self.signature, self.last_time = signature, settings.time
		world_inverse = armature_obj.matrix_world.inverted()
		scale = Vector((rig_desc.ModelSpace(armature_obj).scale,) * 3)
		matrices = {}
		for item in self.sample["bones"]:
			# Restore the object's uniform scale when converting rigid model frames back to armature-space bone matrices.
			matrix = Frame(item)
			matrices[item["name"]] = world_inverse @ Matrix.LocRotScale(matrix.translation, matrix.to_quaternion(), scale)
		for name, matrix in matrices.items():
			# Convert against the new parent pose explicitly; RNA's matrix setter can otherwise use the previous evaluated parent.
			bone = armature_obj.pose.bones[name]
			parent = {"parent_matrix": matrices[bone.parent.name], "parent_matrix_local": bone.parent.bone.matrix_local} if bone.parent else {}
			bone.matrix_basis = bone.bone.convert_local_to_pose(matrix, bone.bone.matrix_local, invert=True, **parent)
		if grip is not None:
			# The model follows the solved hand, not the desired head path, exposing unreachable poses honestly.
			self.tool.matrix_world = Frame(self.sample["hands"][0]["hold"]) @ grip.inverted()
		armature_obj.update_tag()
		bpy.context.view_layer.update()

	def RefreshActualPath(self):
		"""Sample the achieved tool-head trajectory incrementally after authoring input has settled."""
		# Live transforms keep the cheap displayed-pose solve; a partial or obsolete trajectory is never drawn as current.
		if len(self.actual_path) == strike_tool.PATH_SAMPLES or self.check_pending or (self.limit_check is not None and self.limit_check.pending) or time.monotonic() - self.path_changed_at < 0.15:
			return
		if any(window.modal_operators for window in bpy.context.window_manager.windows):
			return
		request = json.loads(self.signature)
		start = len(self.actual_path)
		request["times"] = [i / strike_tool.PATH_SAMPLES for i in range(start, min(start + 8, strike_tool.PATH_SAMPLES))]
		request["goal_times"] = []
		request["diagnostics_only"] = True
		response = self.client.Request(request)
		self.actual_path.extend(tuple(Vector(hand["head"]["position"]) for hand in sample["hands"]) for sample in response["samples"])
		for window in bpy.context.window_manager.windows:
			for area in window.screen.areas:
				if area.type in ("VIEW_3D", "PROPERTIES"):
					area.tag_redraw()

	def Advance(self, now=None):
		"""Advance looping playback; a target-tour sample stays fixed for a complete swing."""
		# A long native evaluation must not create artificial extra timer ticks or change the activity duration.
		now = time.monotonic() if now is None else now
		elapsed, self.clock = now - self.clock, now
		if not self.playing:
			return
		rig = self.armature.data.rylogic_rig
		phase = rig.strike.time + elapsed / strike_tool.ActiveStrike(self.armature).duration
		if phase >= 1 and self.touring:
			# Re-read geometry between cycles so editing the surface does not leave a stale tour.
			samples = list(strike_surface.Samples(self.armature))
			self.tour_index = (self.tour_index + int(phase)) % len(samples)
			point, normal = samples[self.tour_index]
			strike_surface.Sync(self.armature, point, normal)
			bpy.context.view_layer.update()
		rig.strike.time = min(phase % 1, strike_tool.LAST_PHASE)

	def LoopLimitSignature(self):
		"""Identify the current target, authored motion, constraints and loop sampling resolution, independent of preview time or bypass."""
		# Constraints must remain part of the revision even while the displayed preview ignores them.
		request, _ = self.Request(ignore_limits=False)
		return json.dumps([request, self.armature.data.rylogic_rig.rom_loop_samples], sort_keys=True)

	def BeginLoopLimitCheck(self):
		"""Begin an unconstrained whole-loop check at the current target without changing it or the authored limits."""
		# Include authored transitions and both ends of the half-open cycle alongside the regular grid.
		global STATUS
		request, _ = self.Request(ignore_limits=False)
		if not any("limit" in bone for bone in request["rig"]["bones"]):
			raise ValueError("This rig has no enabled joint limits to check")
		params = strike_tool.ActiveStrike(self.armature)
		count = self.armature.data.rylogic_rig.rom_loop_samples
		phases = {i / count for i in range(count)} | {strike_tool.LAST_PHASE, params.windup, params.contact, params.follow} | {key.time for key in params.keys}
		self.limit_check = LoopLimitCheck(self.armature, request, [phase for phase in phases if 0 <= phase < 1], 1 / count, self.LoopLimitSignature())
		self.playing = self.touring = False
		self.check_pending = []
		STATUS = ""

	def LoopLimitStep(self):
		"""Advance a loop check without mixing revisions, then show its worst sampled pose."""
		# A changed target, pose controls or limits requires a new scan, not expansion from old samples.
		global STATUS
		check = self.limit_check
		if check is None:
			return
		if check.signature != self.LoopLimitSignature():
			if check.pending:
				STATUS = "Loop limit check cancelled: authored inputs changed"
			check.pending = []
			check.current = False
			return
		if not check.pending:
			return
		check.Step(self.client)
		if check.current and check.worst is not None and check.worst[0] > limits.LIMIT_TOLERANCE:
			# Display the unconstrained violation rather than a clamped pose that conceals the measured excess.
			from . import props
			self.ignore_limits = True
			self.armature.data.rylogic_rig.strike.time = check.worst[1]
			props.SelectBones(self.armature, [check.worst[2]])

	def ExpandLoopLimits(self):
		"""Expand enabled joints using every checked phase, rejecting incomplete or stale results."""
		# Expansion uses all sampled rotations, not only the joint or frame with the largest excess.
		check = self.limit_check
		if check is None or check.pending or not check.current or check.signature != self.LoopLimitSignature():
			raise ValueError("Run Find Worst in Loop again before expanding limits")
		count = limits.ExpandToSamples(self.armature, check.samples, self.armature.data.rylogic_rig.rom_padding)
		check.current = False
		return count

	def BeginCheck(self):
		"""Start an incremental whole-cycle surface check without moving the editor's target."""
		# Include authored phases explicitly so a regular grid cannot miss contact or a narrow key transition.
		self.limit_check = None
		surface = strike_surface.Settings(self.armature)
		params = strike_tool.ActiveStrike(self.armature)
		params.blend_mode = "PREVIEW"
		request, _ = self.Request(blended=True)
		request["times"] = sorted({i / surface.check_phases for i in range(surface.check_phases)} | {key.time for key in params.keys} | {params.contact})
		request["goal_times"] = []
		request["diagnostics_only"] = True
		self.playing = self.touring = False
		self.check_results = []
		self.check_current = False
		self.check_request = request
		self.check_pending = list(strike_surface.Samples(self.armature))
		self.check_signature = self.SurfaceSignature()

	def CheckStep(self):
		"""Solve one test contact per timer tick, leaving the Blender event loop available between samples."""
		# Never present mixed-revision results as a completed check if the author edits during sampling.
		global STATUS
		if not self.check_pending:
			return
		if self.check_signature != self.SurfaceSignature():
			self.check_pending = []
			self.check_current = False
			STATUS = "Surface check cancelled: authored inputs changed"
			return
		point, normal = self.check_pending.pop(0)
		request = self.check_request
		request["target"] = {"position": list(point), "normal": list(normal)}
		response = self.client.Request(request)
		worst, phase = max((max(hand["error"] for hand in sample["hands"]), phase) for phase, sample in zip(request["times"], response["samples"], strict=True))
		self.check_results.append({"point": tuple(point), "normal": tuple(normal), "error": worst, "phase": phase})
		self.check_current = not self.check_pending

	def SurfaceSignature(self):
		"""Identify the authored inputs covered by the most recent sampled check."""
		# Target scrubbing does not invalidate a domain check, but geometry, tool, parameters and sampling settings do.
		surface = strike_surface.Settings(self.armature)
		request, _ = self.Request(blended=True)
		request.pop("target", None)
		vertices, triangles, normals = strike_surface.Geometry(self.armature)
		return json.dumps([request, [list(vertex) for vertex in vertices], triangles, [[list(normal) for normal in corners] for corners in normals], surface.check_phases, surface.check_tolerance], sort_keys=True)

	def ResumeState(self):
		"""Return plain identity and playback options that remain valid after saving or replacing Blender history."""
		return (self.armature.session_uid, self.client.process.args[0], self.playing, self.touring, self.tour_index, self.ignore_limits, self.signature, self.actual_path)

	def Close(self):
		"""Remove temporary pose overrides and restore all original authoring state."""
		# Stop the private worker even if restoring Blender objects subsequently reports an error.
		if self.client:
			# Closing a worker is idempotent after a communication failure.
			self.client.Close()
		Restore(self.armature)
		bpy.context.view_layer.update()


def Start(context, armature_obj, executable):
	"""Start or refresh native playback, reporting errors without leaving a partial preview active."""
	# Gait measurement changes the timeline; suppress authoring callbacks during that measurement.
	global SESSION, STATUS, BUSY
	Stop()
	if not Path(executable).is_file():
		# Use the existing native-validator preference rather than introducing a second tool configuration.
		raise ValueError("Set the p3d tool path in the add-on preferences")
	BUSY = True
	preview = None
	try:
		# Publish the session only after both native sampling and pose application succeed.
		strike_markers.Migrate()
		preview = Preview(armature_obj)
		preview.Begin(context, executable)
		preview.Update()
		SESSION = preview
		STATUS = ""
	finally:
		# Restore partial setup on any failure, including a rejected Blender operation.
		try:
			# Failed construction before Begin has not disabled pose evaluators.
			if preview is not None and SESSION is not preview:
				# This is cleanup, not an error fallback; the original exception remains visible.
				preview.Close()
		finally:
			# Subsequent time/target changes may now request a new sample.
			BUSY = False


def Stop():
	"""End the active preview before saving, undoing, loading, exporting or authoring a new rig."""
	# Remove the global reference first so restoration cannot trigger another preview.
	global SESSION, BUSY, _RESUME_AFTER_CHANGE
	_RESUME_AFTER_CHANGE = None
	preview, SESSION = SESSION, None
	if preview:
		# Restore only the state owned by this session.
		was_busy, BUSY = BUSY, True
		try:
			# The original action and constraints remain authoritative outside the preview.
			preview.Close()
		finally:
			# Nested cleanup must preserve the caller's callback guard.
			BUSY = was_busy


def Update():
	"""Update the active preview, leaving a visible diagnostic if native evaluation fails."""
	# A native failure must not leave an old solved pose presented as the edited result.
	global BUSY, STATUS
	if BUSY or SESSION is None:
		# Timeline sampling and our own pose writes are not authoring edits.
		return
	BUSY = True
	try:
		# The update is deterministic for the current time, keys and target.
		strike_markers.FollowSelection(SESSION.armature)
		SESSION.Advance()
		SESSION.CheckStep()
		SESSION.LoopLimitStep()
		SESSION.Update()
		SESSION.RefreshActualPath()
	except (ValueError, RuntimeError, OSError, ReferenceError) as error:
		# Expose the failure in the strike panel and restore the authoring state.
		STATUS = str(error)
		Stop()
	finally:
		# The next corrected preview can be started normally.
		BUSY = False


def Tick():
	"""Watch target and parameter edits without doing native work inside dependency-graph evaluation."""
	# Timers continue during Blender's modal G/R tools; reads use object input channels, never delayed RNA copies.
	global BUSY, STATUS
	started = time.monotonic()
	if not BUSY and _RESUME_AFTER_CHANGE is not None:
		# History replacement and failed saves restore authored state only; restart once Blender returns to its event loop.
		ResumeAfterChange()
	if SESSION is not None:
		Update()
	elif not BUSY:
		armature_obj = Armature(bpy.context)
		if armature_obj is not None:
			BUSY = True
			try:
				strike_surface.Visibility(armature_obj)
				strike_markers.SyncActivityControls(armature_obj)
				strike_markers.FollowSelection(armature_obj)
				params = strike_tool.ActiveStrike(armature_obj)
				if params is not None and params.keys:
					frames = strike_tool.Frames(armature_obj, params)
					body = Matrix.LocRotScale(Vector(frames.body[0]), Quaternion(frames.body[1]), None)
					strike = Matrix.LocRotScale(Vector(frames.strike[0]), Quaternion(frames.strike[1]), None)
					strike_markers.SyncFrames(armature_obj, params, [(body, strike)] * len(params.keys))
			except (ValueError, ReferenceError) as error:
				STATUS = str(error)
			finally:
				BUSY = False
	# Playback targets 60 updates per second including solve time, rather than adding a full frame delay after each solve.
	interval = 1 / 60 if SESSION is not None and SESSION.playing else 1 / 30
	return max(0.001, interval - (time.monotonic() - started))


def ResumeAfterChange():
	"""Resume an enabled preview on its restored rig and current strike, or report why that is no longer possible."""
	# Consume the request once; an invalid restored document needs author correction, not an automatic retry loop.
	global _RESUME_AFTER_CHANGE, STATUS
	rig_id, executable, playing, touring, tour_index, ignore_limits, signature, actual_path = _RESUME_AFTER_CHANGE
	_RESUME_AFTER_CHANGE = None
	try:
		# Session UIDs survive Blender undo reallocation and renaming without keeping stale RNA references alive.
		armature_obj = next((obj for obj in bpy.data.objects if obj.session_uid == rig_id), None)
		if armature_obj is None:
			# Deleting the preview's rig cannot implicitly start previewing a different character.
			raise ValueError("The preview rig no longer exists")
		Start(bpy.context, armature_obj, executable)
		SESSION.playing, SESSION.touring = playing, touring
		SESSION.tour_index = tour_index
		SESSION.ignore_limits = ignore_limits
		SESSION.Update()
		if SESSION.signature == signature:
			# A save leaves the inputs unchanged; retain the achieved trajectory instead of hiding it while resampling.
			SESSION.actual_path = actual_path
	except (ValueError, RuntimeError, OSError, ReferenceError) as error:
		# A resumed limit-bypass update can fail after Start succeeds; restore that session too.
		Stop()
		STATUS = f"Cannot resume Native Preview: {error}"


@persistent
def BeforeUndo(*_):
	"""Suspend an enabled preview for Undo/Redo, preserving intent without retaining Blender object references."""
	# Repeated history operations can arrive before the next timer tick; retain the pending intent through all of them.
	global _RESUME_AFTER_CHANGE
	resume = SESSION.ResumeState() if SESSION is not None else _RESUME_AFTER_CHANGE
	BeforeChange()
	_RESUME_AFTER_CHANGE = resume


@persistent
def BeforeSave(*_):
	"""Save authored state without changing the active preview's display or playback intent."""
	# Save is not history replacement: retain the selection watcher so resumption does not jump to the selected key's time.
	global _RESUME_AFTER_CHANGE
	resume = SESSION.ResumeState() if SESSION is not None else None
	Stop()
	_RESUME_AFTER_CHANGE = resume


@persistent
def AfterSave(*_):
	"""Resume an active preview after Blender has written the authored document."""
	# Restore the native path before the next redraw; the timer also handles a failed save that has no post callback.
	if _RESUME_AFTER_CHANGE is not None:
		ResumeAfterChange()


@persistent
def BeforeChange(*_):
	"""Restore authoring state before loading or replacing document history."""
	# Preview matrices and detached actions must never become the saved source of truth.
	Stop()
	strike_markers.ResetSelection()


@persistent
def AfterChange(*_):
	"""Recover original authoring state if undo or file recovery resurrected a temporary preview snapshot."""
	# The native process has already stopped; a restored marker is sufficient to repair its Blender-side overrides.
	for obj in bpy.data.objects:
		# Ordinary rigs and authoring edits are unaffected.
		if obj.type == "ARMATURE" and RESTORE_KEY in obj:
			# Never leave an action detached after traversing undo history.
			Restore(obj)


def Register():
	"""Install preview lifecycle cleanup and the main-thread edit watcher."""
	# A stopped watcher is cheap and leaves no worker process alive.
	bpy.app.timers.register(Tick, persistent=True)
	bpy.app.handlers.save_pre.append(BeforeSave)
	bpy.app.handlers.save_post.append(AfterSave)
	bpy.app.handlers.load_pre.append(BeforeChange)
	for handlers in (bpy.app.handlers.undo_pre, bpy.app.handlers.redo_pre):
		# History changes restore authored state before replacing objects, then the timer resumes against fresh data.
		handlers.append(BeforeUndo)
	for handlers in (bpy.app.handlers.load_post, bpy.app.handlers.undo_post, bpy.app.handlers.redo_post):
		# Undo/load can replace all RNA identities after the pre-handler has run.
		handlers.append(AfterChange)


def Unregister():
	"""Restore the rig and remove the preview's lifecycle hooks."""
	# Add-on reload must not leave a native process or pose override behind.
	Stop()
	if bpy.app.timers.is_registered(Tick):
		# Background Blender and interactive Blender use the same cleanup.
		bpy.app.timers.unregister(Tick)
	bpy.app.handlers.save_pre.remove(BeforeSave)
	bpy.app.handlers.save_post.remove(AfterSave)
	bpy.app.handlers.load_pre.remove(BeforeChange)
	for handlers in (bpy.app.handlers.undo_pre, bpy.app.handlers.redo_pre):
		# No history callback may restart a preview after add-on unload.
		handlers.remove(BeforeUndo)
	for handlers in (bpy.app.handlers.load_post, bpy.app.handlers.undo_post, bpy.app.handlers.redo_post):
		# Remove the matching recovery hooks on reload.
		handlers.remove(AfterChange)
