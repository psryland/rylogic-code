"""Operators for authoring, checking and exporting a rig description."""

import math
import subprocess
import tempfile
from pathlib import Path
from typing import Any

import bpy
from bpy.props import BoolProperty, EnumProperty, FloatProperty, StringProperty
from bpy.types import Operator
from bpy_extras import view3d_utils
from bpy_extras.io_utils import ExportHelper
from mathutils import Vector
from mathutils.interpolate import poly_3d_calc

from . import activity_types, gait_desc, gait_template, limits, props, ragdoll, rig_desc, strike_path, strike_tool, validate

# The result of the most recent validation, shown in the Rig panel
LAST_REPORT: list[str] = []


def ActiveArmature(context: bpy.types.Context) -> bpy.types.Object | None:
	"""Return the active object if it is an armature."""
	obj = context.active_object
	return obj if obj is not None and obj.type == "ARMATURE" else None


def WriteRig(armature_obj: bpy.types.Object, path: Path) -> None:
	"""Stop any preview, then build, check and write the authored '.rig'. Raises ValueError listing every problem if the description is invalid."""
	# Attachments must be measured from the authored pose, not from temporary native playback.
	from . import strike_preview
	strike_preview.Stop()
	desc = rig_desc.BuildRigDesc(armature_obj)
	errors = validate.ValidateRigDesc(desc)
	if errors:
		raise ValueError(f"Rig '{armature_obj.name}' is invalid:\n  " + "\n  ".join(errors))

	rig_desc.WriteRigDesc(desc, path)


def WriteGait(armature_obj: bpy.types.Object, path: Path, context: bpy.types.Context | None = None) -> None:
	"""Stop any preview, then measure, check and write the authored '.gait'. Raises ValueError listing every problem if it is invalid."""
	# Cycle measurement needs the original action, drivers, constraints and connected-bone flags.
	from . import strike_markers, strike_preview
	strike_preview.Stop()
	strike_markers.Migrate()
	desc = gait_desc.BuildGaitDesc(armature_obj, context or bpy.context)
	errors = gait_desc.ValidateGaitDesc(desc)
	if errors:
		raise ValueError(f"Gait of '{armature_obj.name}' is invalid:\n  " + "\n  ".join(errors))

	gait_desc.WriteGaitDesc(desc, path)


def _SetReport(lines: list[str]) -> None:
	"""Replace the report shown in the Rig panel."""
	LAST_REPORT.clear()
	LAST_REPORT.extend(lines)


class _ArmatureOperator(Operator):
	"""Base class for operators that act on the active armature."""

	@classmethod
	def poll(cls, context):
		return ActiveArmature(context) is not None


class RYLOGIC_OT_rig_validate(_ArmatureOperator):
	"""Check the rig description for the rules that the runtime relies on"""

	bl_idname = "rylogic_rig.validate"
	bl_label = "Validate"

	def execute(self, context):
		# Report each problem, or that the rig is valid
		try:
			from . import strike_preview
			strike_preview.Stop()
			errors = validate.ValidateRigDesc(rig_desc.BuildRigDesc(ActiveArmature(context)))
		except ValueError as error:
			errors = [str(error)]

		_SetReport(errors or ["Valid"])
		for error in errors:
			self.report({"WARNING"}, error)

		self.report({"ERROR"} if errors else {"INFO"}, f"{len(errors)} problems" if errors else "The rig is valid")
		return {"FINISHED"}


class RYLOGIC_OT_rig_validate_native(_ArmatureOperator):
	"""Export the armature's skinned meshes and rig to a temporary folder and check them with the p3d tool's canonical '-Rig' command"""

	bl_idname = "rylogic_rig.validate_native"
	bl_label = "Validate (native)"

	def execute(self, context):
		# Native validation must export the original rig rather than a transient preview pose.
		from . import strike_preview
		strike_preview.Stop()

		# The p3d tool is configured in the add-on preferences
		p3d_path = Path(context.preferences.addons[__package__].preferences.p3d_path)
		if not p3d_path.is_file():
			self.report({"ERROR"}, "Set the p3d tool path in the add-on preferences")
			return {"CANCELLED"}

		armature_obj = ActiveArmature(context)
		with tempfile.TemporaryDirectory(prefix="rylogic_rig_") as folder:
			# Export the armature and the meshes it deforms as a skinned model
			folder = Path(folder)
			try:
				_ExportSkinnedGlb(context, armature_obj, folder / "model.glb")
				rig_desc.WriteRigDesc(rig_desc.BuildRigDesc(armature_obj), folder / "in.rig")
			except (ValueError, RuntimeError) as error:
				self.report({"ERROR"}, str(error))
				return {"CANCELLED"}

			# Cook the rig against the model's skeleton
			result = subprocess.run(
				[str(p3d_path), "-fi", str(folder / "model.glb"), "-Rig", str(folder / "in.rig"), str(folder / "out.rig"), "-fo", str(folder / "model.p3d")],
				capture_output=True, text=True,
			)

		# Report the tool's output
		output = [line for line in (result.stdout + result.stderr).splitlines() if line.strip()]
		_SetReport(["Valid (native)"] if result.returncode == 0 else output or [f"p3d failed with exit code {result.returncode}"])
		for line in output if result.returncode != 0 else []:
			self.report({"WARNING"}, line)

		self.report({"INFO"} if result.returncode == 0 else {"ERROR"}, "The rig is valid (native)" if result.returncode == 0 else "Native validation failed")
		return {"FINISHED"}


class RYLOGIC_OT_rig_export(_ArmatureOperator, ExportHelper):
	"""Write the rig description to a '.rig' file"""

	bl_idname = "rylogic_rig.export"
	bl_label = "Export .rig"

	filename_ext = ".rig"
	filter_glob: StringProperty(default="*.rig", options={"HIDDEN"})

	def execute(self, context):
		# Refuse to write an invalid rig
		try:
			WriteRig(ActiveArmature(context), Path(self.filepath))
		except ValueError as error:
			self.report({"ERROR"}, str(error))
			return {"CANCELLED"}

		self.report({"INFO"}, f"Wrote {self.filepath}")
		return {"FINISHED"}


class RYLOGIC_OT_rig_capture_pose(_ArmatureOperator):
	"""Key the rotation of every bone into the range-of-motion action, as a new pose after the existing ones. Creates the action if there is none"""

	bl_idname = "rylogic_rig.capture_pose"
	bl_label = "Capture Pose"
	bl_options = {"REGISTER", "UNDO"}

	def execute(self, context):
		# Keys are inserted into the armature's active action, so make the range-of-motion action active
		armature_obj = ActiveArmature(context)
		rig = armature_obj.data.rylogic_rig
		if rig.rom_action is None:
			rig.rom_action = bpy.data.actions.new(f"{armature_obj.name}.RangeOfMotion")

		animation_data = armature_obj.animation_data or armature_obj.animation_data_create()
		if animation_data.action != rig.rom_action:
			animation_data.action = rig.rom_action

		# Key every bone, so that no bone's sample is interpolated from other poses
		frames, _ = limits.RangeOfMotionFrames(rig.rom_action)
		frame = int(frames[-1]) + 1 if frames else 1
		for pose_bone in armature_obj.pose.bones:
			pose_bone.keyframe_insert(gait_template.RotationPath(pose_bone), frame=frame, group=pose_bone.name)

		context.scene.frame_set(frame)
		self.report({"INFO"}, f"Captured pose {len(frames) + 1} at frame {frame} in '{rig.rom_action.name}'")
		return {"FINISHED"}


class RYLOGIC_OT_rig_derive_limits(_ArmatureOperator):
	"""Set the limit of each bone that moves in the range-of-motion action to contain every keyframed pose, plus the padding. Other bones are unchanged"""

	bl_idname = "rylogic_rig.derive_limits"
	bl_label = "Derive Limits"
	bl_options = {"REGISTER", "UNDO"}

	def execute(self, context):
		# The poses come from the armature's range-of-motion action
		armature_obj = ActiveArmature(context)
		rig = armature_obj.data.rylogic_rig
		if rig.rom_action is None:
			self.report({"ERROR"}, "Choose a range-of-motion action first")
			return {"CANCELLED"}

		changed, poses, unmatched = limits.DeriveLimits(armature_obj, rig.rom_action, rig.rom_padding, rig.rom_mirror)
		_ReportUnmatched(self, unmatched)
		self.report({"INFO"}, f"Derived limits for {changed} bones from {poses} poses")
		return {"FINISHED"}


class _NativePreviewOperator(_ArmatureOperator):
	"""An operator requiring the active armature's running native preview."""

	@classmethod
	def poll(cls, context):
		"""Allow native controls only for the preview's owning armature."""
		from . import strike_preview
		session = strike_preview.SESSION
		return session is not None and session.armature == ActiveArmature(context)


class RYLOGIC_OT_rig_toggle_preview_limits(_NativePreviewOperator):
	"""Temporarily ignore native preview limits without changing authored ranges or hiding limit diagnostics"""

	bl_idname = "rylogic_rig.toggle_preview_limits"
	bl_label = "Ignore Joint Limits"

	def execute(self, context):
		# The bypass belongs to this preview session, never to saved rig data.
		from . import strike_preview
		strike_preview.SESSION.ignore_limits = not strike_preview.SESSION.ignore_limits
		strike_preview.Update()
		return {"FINISHED"}


class RYLOGIC_OT_rig_check_loop_limits(_NativePreviewOperator):
	"""Scan unconstrained native poses over the whole loop at the current target, then show the worst sampled violation"""

	bl_idname = "rylogic_rig.check_loop_limits"
	bl_label = "Find Worst in Loop"

	def execute(self, context):
		# A second click cancels incremental work without changing authored data.
		from . import strike_preview
		session = strike_preview.SESSION
		if session.limit_check is not None and session.limit_check.pending:
			session.limit_check = None
			return {"FINISHED"}
		try:
			session.BeginLoopLimitCheck()
		except ValueError as error:
			self.report({"ERROR"}, str(error))
			return {"CANCELLED"}
		return {"FINISHED"}


class RYLOGIC_OT_rig_expand_loop_limits(_NativePreviewOperator):
	"""Expand enabled joint limits using every pose of the completed loop check, without shrinking existing ranges"""

	bl_idname = "rylogic_rig.expand_loop_limits"
	bl_label = "Expand Limits for Loop"
	bl_options = {"REGISTER", "UNDO"}

	def execute(self, context):
		# Stale or incomplete samples must never modify the rig's authored limits.
		from . import strike_preview
		try:
			count = strike_preview.SESSION.ExpandLoopLimits()
		except ValueError as error:
			self.report({"ERROR"}, str(error))
			return {"CANCELLED"}
		self.report({"INFO"}, f"Expanded limits for {count} bones using all checked loop poses")
		return {"FINISHED"}


class RYLOGIC_OT_rig_expand_pose_limits(_ArmatureOperator):
	"""Expand all enabled limits exceeded by the displayed pose, without shrinking ranges or changing unlimited joints"""

	bl_idname = "rylogic_rig.expand_pose_limits"
	bl_label = "Expand Limits to Current Pose"
	bl_options = {"REGISTER", "UNDO"}

	def execute(self, context):
		# Read the evaluated pose, including native preview, without capturing an action or changing playback.
		armature_obj = ActiveArmature(context)
		context.view_layer.update()
		count = limits.ExpandToPose(armature_obj, armature_obj.data.rylogic_rig.rom_padding)

		# Authored limit edits do not invalidate viewport overlays until each view is explicitly redrawn.
		for window in context.window_manager.windows:
			for area in window.screen.areas:
				if area.type == "VIEW_3D":
					area.tag_redraw()
		self.report({"INFO"}, f"Expanded limits for {count} bones")
		return {"FINISHED"}


class RYLOGIC_OT_rig_copy_ik_limits(_ArmatureOperator):
	"""Set Blender's IK limits of every bone from its joint limit, so that dragging with Auto IK or IK constraints stays roughly within range. Blender limits each axis separately, so this is an approximation"""

	bl_idname = "rylogic_rig.copy_ik_limits"
	bl_label = "Copy to IK Limits"
	bl_options = {"REGISTER", "UNDO"}

	def execute(self, context):
		# Overwrites any IK limits set by hand
		count = limits.CopyToIkLimits(ActiveArmature(context))
		self.report({"INFO"}, f"Set the IK limits of {count} bones")
		return {"FINISHED"}


class RYLOGIC_OT_rig_check_limits(_ArmatureOperator):
	"""Play the active movement cycle's action and list each bone that leaves its joint limit, with the frames where it does"""

	bl_idname = "rylogic_rig.check_limits"
	bl_label = "Check Limits"

	@classmethod
	def poll(cls, context):
		# Needs an active cycle with an action
		armature_obj = ActiveArmature(context)
		if armature_obj is None:
			return False

		rig = armature_obj.data.rylogic_rig
		return 0 <= rig.active_cycle < len(rig.cycles) and rig.cycles[rig.active_cycle].action is not None

	def execute(self, context):
		# Report each bone outside its limit, worst first, in the Rig panel and the Info editor
		armature_obj = ActiveArmature(context)
		rig = armature_obj.data.rylogic_rig
		action = rig.cycles[rig.active_cycle].action
		violations = limits.CheckAction(armature_obj, context.scene, action)
		lines = [
			f"{v.bone}: {math.degrees(v.worst_excess):.1f}° over at frame {v.worst_frame} (frames {limits.FrameRanges(v.frames)})"
			for v in violations
		]
		_SetReport(lines or [f"Valid: '{action.name}' stays within the joint limits"])
		for line in lines:
			self.report({"WARNING"}, line)

		self.report({"WARNING"} if lines else {"INFO"}, f"{len(lines)} bones leave their limits in '{action.name}'" if lines else f"'{action.name}' stays within the joint limits")
		return {"FINISHED"}


class RYLOGIC_OT_rig_symmetrize_limits(_ArmatureOperator):
	"""Copy the joint limit of each selected bone, mirrored, to its left/right partner"""

	bl_idname = "rylogic_rig.symmetrize_limits"
	bl_label = "Symmetrize Limits"
	bl_options = {"REGISTER", "UNDO"}

	def execute(self, context):
		# A pair with both bones selected has no clear source, so it is skipped
		armature_obj = ActiveArmature(context)
		bones = armature_obj.data.bones
		selected = set(props.SelectedBoneNames(armature_obj))
		partners, unmatched = limits.MirrorPartners(armature_obj.data)
		copied, ambiguous = 0, []
		for name in sorted(selected):
			if name not in partners:
				continue
			if partners[name] in selected:
				ambiguous.append(name)
				continue

			limits.MirrorJoint(bones[name].rylogic_rig, bones[partners[name]].rylogic_rig)
			copied += 1

		# Explain anything that was not copied
		_ReportUnmatched(self, [name for name in unmatched if name in selected])
		if ambiguous:
			self.report({"WARNING"}, f"Skipped {len(ambiguous)} bones whose mirror partner is also selected: {', '.join(ambiguous)}")

		self.report({"INFO"}, f"Mirrored the limits of {copied} bones")
		return {"FINISHED"}


class RYLOGIC_OT_rig_contact_pick(_ArmatureOperator):
	"""Move the active contact over the armature's mesh with the mouse, facing out of the surface, and click to keep it. It goes on the bone that most
	deforms that spot"""

	bl_idname = "rylogic_rig.contact_pick"
	bl_label = "Pick on Surface"
	bl_options = {"REGISTER", "UNDO"}

	@classmethod
	def poll(cls, context):
		armature_obj = ActiveArmature(context)
		return armature_obj is not None and 0 <= armature_obj.data.rylogic_rig.active_contact < len(armature_obj.data.rylogic_rig.contacts)

	def invoke(self, context, event):
		# Wait for a click anywhere in the window, because the button lives in the Properties editor rather than the 3D view.
		# Remember the contact's placement so that cancelling restores it after the live preview has moved it.
		armature_obj = ActiveArmature(context)
		rig = armature_obj.data.rylogic_rig
		contact = rig.contacts[rig.active_contact]
		self.armature_name = armature_obj.name
		self.original = (contact.bone, tuple(contact.offset), tuple(contact.normal))
		context.window.cursor_modal_set("EYEDROPPER")
		context.workspace.status_text_set("Move over the mesh to place the contact, click to keep it.  Esc / Right-click: cancel")
		context.window_manager.modal_handler_add(self)
		return {"RUNNING_MODAL"}

	def modal(self, context, event):
		# Cancelling puts the contact back where it was
		armature_obj = bpy.data.objects.get(self.armature_name)
		if armature_obj is None:
			self._End(context)
			return {"CANCELLED"}

		rig = armature_obj.data.rylogic_rig
		contact = rig.contacts[rig.active_contact]
		if event.type in {"ESC", "RIGHTMOUSE"} and event.value == "PRESS":
			contact.bone, contact.offset, contact.normal = self.original
			self._End(context)
			return {"CANCELLED"}

		# The contact follows the mouse over the mesh, and a click keeps it. Other events pass through so that view navigation still works.
		click = event.type == "LEFTMOUSE" and event.value == "PRESS"
		if event.type != "MOUSEMOVE" and not click:
			return {"PASS_THROUGH"}

		placement = self._Placement(context, event, armature_obj, contact)
		if placement is not None:
			contact.bone, contact.offset, contact.normal = placement
			_RedrawViews(context)

		# A click away from a 3D view, or off the mesh, leaves the pick running so the user can try again
		if not click:
			return {"PASS_THROUGH"}
		if placement is None:
			self.report({"WARNING"}, f"Click on a mesh deformed by '{armature_obj.name}'")
			return {"RUNNING_MODAL"}

		self.report({"INFO"}, f"Placed '{contact.name}' on '{contact.bone}'")
		self._End(context)
		return {"FINISHED"}

	def _Placement(self, context, event, armature_obj, contact) -> tuple[str, Vector, Vector] | None:
		"""Return the contact's bone, offset and normal at the mesh point under the mouse, or None if the mouse is not over the armature's mesh."""
		# Find the deformed mesh under the mouse
		ray = _MouseRay(context, event)
		if ray is None:
			return None

		depsgraph = context.evaluated_depsgraph_get()
		hit, location, _, face, mesh_obj, _ = context.scene.ray_cast(depsgraph, *ray)
		if not hit or not _Deforms(mesh_obj, armature_obj):
			return None

		# Place the contact on the bone that most deforms the hit face
		try:
			return ContactFromSurface(armature_obj, mesh_obj.evaluated_get(depsgraph), location, face)
		except ValueError:
			return None

	def _End(self, context) -> None:
		"""Restore the cursor and status bar, and redraw so that the panel shows the new values."""
		context.window.cursor_modal_restore()
		context.workspace.status_text_set(None)
		_RedrawViews(context)


def _RedrawViews(context: bpy.types.Context) -> None:
	"""Redraw every area of the window, so that the overlay and panels show changed rig values."""
	for area in context.window.screen.areas:
		area.tag_redraw()


def ContactFromSurface(armature_obj: bpy.types.Object, mesh_eval: bpy.types.Object, location: Vector, face: int) -> tuple[str, Vector, Vector]:
	"""Return the bone, bone-space offset and bone-space normal of a contact at a world-space surface point of an evaluated (posed) mesh.

	The normal is the shaded normal at the point (see ShadedNormal), so it follows the smooth surface that is rendered rather than the faceted mesh.

	The bone is the deforming bone with the most weight over the vertices of the hit face. ValueError is raised if no bone of the armature weights that face.
	"""
	# Total each bone's weight over the hit face's vertices
	bones = armature_obj.data.bones
	mesh = mesh_eval.data
	totals: dict[str, float] = {}
	for vertex in mesh.polygons[face].vertices:
		for element in mesh.vertices[vertex].groups:
			name = mesh_eval.vertex_groups[element.group].name
			if name in bones and bones[name].use_deform:
				totals[name] = totals.get(name, 0.0) + element.weight

	if not totals:
		raise ValueError("No bone deforms the picked face")

	# Express the point and direction in the bone's current frame, which has the same axes as its rest frame
	name = max(totals, key=totals.get)
	frame = armature_obj.matrix_world @ armature_obj.pose.bones[name].matrix
	offset = frame.inverted_safe() @ location
	direction = (frame.to_3x3().inverted_safe() @ ShadedNormal(mesh_eval, location, face)).normalized()
	return name, offset, direction


def ShadedNormal(mesh_eval: bpy.types.Object, location: Vector, face: int) -> Vector:
	"""Return the world-space normal used for shading at a world-space point on a face of an evaluated mesh.

	For a smooth-shaded face this blends the face's corner normals by the point's position within the face. For a flat-shaded face it is the face normal.
	"""
	# Weight each corner of the face by the point's position within it, in object space
	mesh = mesh_eval.data
	polygon = mesh.polygons[face]
	point = mesh_eval.matrix_world.inverted_safe() @ location
	weights = poly_3d_calc([mesh.vertices[vertex].co for vertex in polygon.vertices], point)
	normal = sum((weight * mesh.corner_normals[corner].vector for weight, corner in zip(weights, polygon.loop_indices)), Vector())

	# Normals transform by the inverse transpose so that they stay perpendicular to the surface under non-uniform scale
	return (mesh_eval.matrix_world.to_3x3().inverted_safe().transposed() @ normal).normalized()


def _MouseRay(context: bpy.types.Context, event: bpy.types.Event) -> tuple[Vector, Vector] | None:
	"""Return the world-space origin and direction of the view ray under the mouse, or None if the mouse is not over a 3D view."""
	# Window coordinates select the 3D view region under the mouse, then region coordinates give the ray
	for area in context.window.screen.areas:
		if area.type != "VIEW_3D":
			continue
		for region in area.regions:
			x, y = event.mouse_x - region.x, event.mouse_y - region.y
			if region.type == "WINDOW" and 0 <= x < region.width and 0 <= y < region.height:
				view = area.spaces.active.region_3d
				return view3d_utils.region_2d_to_origin_3d(region, view, (x, y)), view3d_utils.region_2d_to_vector_3d(region, view, (x, y))

	return None


def _Deforms(obj: bpy.types.Object | None, armature_obj: bpy.types.Object) -> bool:
	"""Return true if 'obj' is a mesh with an armature modifier that uses 'armature_obj'."""
	return obj is not None and obj.type == "MESH" and any(modifier.type == "ARMATURE" and modifier.object == armature_obj for modifier in obj.modifiers)


def _ReportUnmatched(operator: Operator, unmatched: list[str]) -> None:
	"""Warn about side-named bones that have no mirror partner, or whose partner's rest transform is not their mirror image."""
	if unmatched:
		operator.report({"WARNING"}, f"Not mirrored, as no bone is their exact mirror image: {', '.join(unmatched)}")


# The rig's editable lists
_COLLECTIONS = [
	("CHAINS", "Chains", ""), ("CONTACTS", "Contacts", ""), ("FAMILIES", "Families", ""), ("CYCLES", "Movement Cycles", ""), ("ACTIVITIES", "Activities", ""),
	("ACTIVITY_LIST", "Activity List", "The list parameter, named by 'param', of the active activity"),
]


def _ActivityParamList(rig: Any, param: str) -> tuple[Any, str] | None:
	"""Return the active activity's parameter group and the name of its list parameter 'param', or None if there is no active activity."""
	if not 0 <= rig.active_activity < len(rig.activities):
		return None

	activity = rig.activities[rig.active_activity]
	return getattr(activity, f"params_{activity.type}"), param


def _AddListItems(group: Any, fields: list[activity_types.EditorField], armature_obj: bpy.types.Object) -> None:
	"""Give each empty list parameter of 'group' its default items, or else its fewest allowed items, so that a new activity is valid without editing."""
	# Strike layout and sample transforms are initialized together through the object-control owner.
	if group.bl_rna.identifier == "RYLOGIC_PG_ActivityParams_strike":
		layout = next(field for field in fields if field.name == "keys")
		poses = next(item for field in fields if field.name == "samples" for item in field.fields if item.name == "poses")
		if not group.keys:
			strike_tool.WriteKeys(armature_obj, group, [strike_path.Key(time=k["time"], frame=k["frame"], pos=tuple(p[name] for name in ("x", "y", "z")), rot=tuple(p[name] for name in ("rx", "ry", "rz")), interpolation=k["interpolation"], across=tuple(p[name] for name in ("ax", "ay", "az"))) for k, p in zip(layout.default_items, poses.default_items, strict=True)])
		return
	for f in fields:
		if f.kind == "list":
			# The type's default items, then blank items up to the fewest allowed
			items = getattr(group, f.name)
			if len(items) == 0:
				for values in f.default_items:
					item = items.add()
					for name, value in values.items():
						setattr(item, name, value)
			while len(items) < f.min_items:
				items.add()


class RYLOGIC_OT_gait_validate(_ArmatureOperator):
	"""Measure the exported movement cycles and check the gait for the rules that the runtime relies on"""

	bl_idname = "rylogic_rig.gait_validate"
	bl_label = "Validate Gait"

	def execute(self, context):
		# Measuring plays each cycle, which can fail as well as the checks
		try:
			desc = gait_desc.BuildGaitDesc(ActiveArmature(context), context)
			errors = gait_desc.ValidateGaitDesc(desc)
		except ValueError as error:
			desc, errors = None, [str(error)]

		# Summarise each measured cycle, so that its footfalls can be checked against the intended pattern
		lines = list(errors)
		if not errors:
			lines.append("Valid gait")
			for family in desc["families"]:
				for cycle in family["cycles"]:
					steps = ", ".join(f"{f['contact']} @{f['touchdown']:.2f}/{f['duty']:.2f}" for f in cycle["footfalls"])
					lines.append(f"{family['name']}.{cycle['name']}: speed {cycle['speed']:.3g}, stride {cycle['stride']:.3g}; {steps}")

		_SetReport(lines)
		for error in errors:
			self.report({"WARNING"}, error)

		self.report({"ERROR"} if errors else {"INFO"}, f"{len(errors)} problems" if errors else "The gait is valid")
		return {"FINISHED"}


class RYLOGIC_OT_gait_export(_ArmatureOperator, ExportHelper):
	"""Write the exported movement cycles to a '.gait' file"""

	bl_idname = "rylogic_rig.gait_export"
	bl_label = "Export .gait"

	filename_ext = ".gait"
	filter_glob: StringProperty(default="*.gait", options={"HIDDEN"})

	def execute(self, context):
		# Refuse to write an invalid gait
		try:
			WriteGait(ActiveArmature(context), Path(self.filepath), context)
		except ValueError as error:
			self.report({"ERROR"}, str(error))
			return {"CANCELLED"}

		self.report({"INFO"}, f"Wrote {self.filepath}")
		return {"FINISHED"}


class RYLOGIC_OT_gait_template(_ArmatureOperator):
	"""Add a movement cycle keyed with a standard footfall pattern, as a starting point to refine by hand"""

	bl_idname = "rylogic_rig.gait_template"
	bl_label = "Add Template Cycle"
	bl_options = {"REGISTER", "UNDO"}

	template: EnumProperty(name="Template", items=gait_template.TEMPLATE_ITEMS)

	def execute(self, context):
		# The template needs the walking limbs' chains and contacts
		try:
			action = gait_template.GenerateTemplate(ActiveArmature(context), context, self.template)
		except ValueError as error:
			self.report({"ERROR"}, str(error))
			return {"CANCELLED"}

		self.report({"INFO"}, f"Added movement cycle '{action.name}'")
		return {"FINISHED"}


class RYLOGIC_OT_rig_item_add(_ArmatureOperator):
	"""Add a chain, contact, family, movement cycle, activity or activity list item"""

	bl_idname = "rylogic_rig.item_add"
	bl_label = "Add"
	bl_options = {"REGISTER", "UNDO"}

	collection: EnumProperty(items=_COLLECTIONS)
	param: StringProperty(options={"HIDDEN"}, description="Activity lists only. The name of the list parameter")

	def execute(self, context):
		# Append a new item and make it active
		rig = ActiveArmature(context).data.rylogic_rig
		match self.collection:
			case "CHAINS":
				rig.chains.add()
				rig.active_chain = len(rig.chains) - 1
			case "CONTACTS":
				contact = rig.contacts.add()
				contact.name = f"contact.{len(rig.contacts)}"
				rig.active_contact = len(rig.contacts) - 1
			case "FAMILIES":
				family = rig.families.add()
				family.name = f"family.{len(rig.families)}"
				rig.active_family = len(rig.families) - 1
			case "ACTIVITIES":
				# Start from the active family's posture, with every type's lists at their fewest items
				activity = rig.activities.add()
				activity.name = f"activity.{len(rig.activities)}"
				activity.posture = rig.families[rig.active_family].name if 0 <= rig.active_family < len(rig.families) else ""
				for name, fields in props.ACTIVITY_FIELDS.items():
					_AddListItems(getattr(activity, f"params_{name}"), fields, ActiveArmature(context))
				rig.active_activity = len(rig.activities) - 1
			case "ACTIVITY_LIST":
				found = _ActivityParamList(rig, self.param)
				if found is not None:
					group, param = found
					if rig.activities[rig.active_activity].type == "strike" and param == "keys":
						# Direct keys start on the current path, not as overlapping zero-time blank rows.
						try:
							strike_tool.AddKey(context, ActiveArmature(context))
						except (ValueError, RuntimeError) as error:
							self.report({"ERROR"}, str(error))
							return {"CANCELLED"}
						return {"FINISHED"}
					else:
						getattr(group, param).add()
					setattr(group, f"active_{param}", len(getattr(group, param)) - 1)
			case "CYCLES":
				cycle = rig.cycles.add()
				cycle.name = f"cycle.{len(rig.cycles)}"
				rig.active_cycle = len(rig.cycles) - 1
			case _:
				raise ValueError(f"Unknown collection '{self.collection}'")

		return {"FINISHED"}


class RYLOGIC_OT_rig_item_remove(_ArmatureOperator):
	"""Remove the active chain, contact, family, movement cycle, activity or activity list item"""

	bl_idname = "rylogic_rig.item_remove"
	bl_label = "Remove"
	bl_options = {"REGISTER", "UNDO"}

	collection: EnumProperty(items=_COLLECTIONS)
	param: StringProperty(options={"HIDDEN"}, description="Activity lists only. The name of the list parameter")

	def execute(self, context):
		# Remove the active item and keep the selection in range
		rig = ActiveArmature(context).data.rylogic_rig
		match self.collection:
			case "CHAINS":
				if 0 <= rig.active_chain < len(rig.chains):
					rig.chains.remove(rig.active_chain)
					rig.active_chain = max(0, min(rig.active_chain, len(rig.chains) - 1))
			case "CONTACTS":
				if 0 <= rig.active_contact < len(rig.contacts):
					rig.contacts.remove(rig.active_contact)
					rig.active_contact = max(0, min(rig.active_contact, len(rig.contacts) - 1))
			case "FAMILIES":
				if 0 <= rig.active_family < len(rig.families):
					rig.families.remove(rig.active_family)
					rig.active_family = max(0, min(rig.active_family, len(rig.families) - 1))
			case "ACTIVITIES":
				if 0 <= rig.active_activity < len(rig.activities):
					from . import strike_markers, strike_preview, strike_surface
					strike_preview.Stop()
					strike_surface.Remove(rig.activities[rig.active_activity])
					strike_markers.RemoveActivity(rig.activities[rig.active_activity])
					rig.activities.remove(rig.active_activity)
					rig.active_activity = max(0, min(rig.active_activity, len(rig.activities) - 1))
			case "ACTIVITY_LIST":
				found = _ActivityParamList(rig, self.param)
				if found is not None:
					group, param = found
					items, active = getattr(group, param), getattr(group, f"active_{param}")
					if 0 <= active < len(items):
						if rig.activities[rig.active_activity].type == "strike" and param == "keys":
							from . import strike_markers
							for sample in group.samples:
								strike_markers.RemoveKey(sample.poses[active])
								sample.poses.remove(active)
						items.remove(active)
						setattr(group, f"active_{param}", max(0, min(active, len(items) - 1)))
			case "CYCLES":
				if 0 <= rig.active_cycle < len(rig.cycles):
					rig.cycles.remove(rig.active_cycle)
					rig.active_cycle = max(0, min(rig.active_cycle, len(rig.cycles) - 1))
			case _:
				raise ValueError(f"Unknown collection '{self.collection}'")

		return {"FINISHED"}


class RYLOGIC_OT_rig_chain_assign(_ArmatureOperator):
	"""Set the active chain's bones to the selected bones, ordered from base to end"""

	bl_idname = "rylogic_rig.chain_assign"
	bl_label = "Assign Selected Bones"
	bl_options = {"REGISTER", "UNDO"}

	def execute(self, context):
		# Order the selection by depth so that the chain runs from base to end; Validate reports a selection that is not a parent-child run
		armature = ActiveArmature(context).data
		rig = armature.rylogic_rig
		if not 0 <= rig.active_chain < len(rig.chains):
			self.report({"ERROR"}, "No active chain")
			return {"CANCELLED"}

		armature_obj = ActiveArmature(context)
		bones = armature.edit_bones if armature_obj.mode == "EDIT" else armature.bones
		selected = [bones[name] for name in props.SelectedBoneNames(armature_obj)]
		selected.sort(key=lambda bone: len(bone.parent_recursive))
		chain = rig.chains[rig.active_chain]
		chain.bones.clear()
		for bone in selected:
			chain.bones.add().name = bone.name

		return {"FINISHED"}


class RYLOGIC_OT_ragdoll_generate(_ArmatureOperator):
	"""Create or replace a ragdoll capsule for each selected bone, sized to the skin it deforms"""

	bl_idname = "rylogic_rig.ragdoll_generate"
	bl_label = "Generate Ragdoll Capsules"
	bl_options = {"REGISTER", "UNDO"}

	collection: StringProperty(name="Collection", description="The physics collection that holds the capsules; it must be in the scene")
	material: StringProperty(name="Material", description="The physics material that the capsules are made of")
	percentile: FloatProperty(name="Skin Fit", description="The fraction of the covered skin that each capsule's radius encloses", default=0.6, min=0.05, max=1.0, subtype="FACTOR")

	def invoke(self, context, event):
		# Default to the collection and material of an existing capsule or collision proxy of this armature
		armature_obj = ActiveArmature(context)
		for obj in bpy.data.objects:
			if obj.type == "MESH" and (obj.parent == armature_obj and obj.name.startswith(ragdoll.RAGDOLL_PREFIX) or obj.name.startswith("COL_")) and obj.users_collection:
				self.collection = self.collection or obj.users_collection[0].name
				self.material = self.material or str(obj.get("physics_material", ""))

		return context.window_manager.invoke_props_dialog(self)

	def draw(self, context):
		# The collection is picked from the document's collections
		layout = self.layout
		layout.prop_search(self, "collection", bpy.data, "collections")
		layout.prop(self, "material")
		layout.prop(self, "percentile")

	def execute(self, context):
		# Make capsules for the selected bones, in the given collection
		armature_obj = ActiveArmature(context)
		bone_names = [bone.name for bone in armature_obj.data.bones if bone.select]
		collection = bpy.data.collections.get(self.collection)
		if not bone_names or collection is None or not self.material:
			self.report({"ERROR"}, "Select bones, and set the collection and material")
			return {"CANCELLED"}

		try:
			created = ragdoll.GenerateRagdoll(armature_obj, bone_names, collection, self.material, self.percentile)
		except ValueError as error:
			self.report({"ERROR"}, str(error))
			return {"CANCELLED"}

		self.report({"INFO"}, f"Generated {len(created)} ragdoll capsules")
		return {"FINISHED"}


def _ExportSkinnedGlb(context: bpy.types.Context, armature_obj: bpy.types.Object, path: Path) -> None:
	"""Export 'armature_obj' and the meshes it deforms as a Z-up skinned GLB, restoring the selection afterwards."""
	# The export uses the selection, so remember it
	meshes = [obj for obj in context.scene.objects if obj.type == "MESH" and any(mod.type == "ARMATURE" and mod.object == armature_obj for mod in obj.modifiers)]
	if not meshes:
		raise ValueError(f"No mesh is deformed by armature '{armature_obj.name}'")

	view_layer = context.view_layer
	saved_selection = [obj for obj in view_layer.objects if obj.select_get()]
	saved_active = view_layer.objects.active
	try:
		# Match the skinned-model export used by asset pipelines: Blender's Z-up axes, with skins
		for obj in saved_selection:
			obj.select_set(False)
		for obj in [armature_obj, *meshes]:
			obj.select_set(True)

		view_layer.objects.active = armature_obj
		result = bpy.ops.export_scene.gltf(
			filepath=str(path), check_existing=False, export_format="GLB", use_selection=True,
			export_yup=False, export_skins=True, export_animations=False, export_materials="NONE", will_save_settings=False,
		)
		if result != {"FINISHED"}:
			raise RuntimeError(f"Blender glTF export did not finish: {result}")
	finally:
		# Restore the authoring selection even when the export fails
		for obj in view_layer.objects:
			obj.select_set(obj in saved_selection)

		view_layer.objects.active = saved_active


class _StrikeOperator(_ArmatureOperator):
	"""Base class for operators that author the tool-head path of the active armature's active 'strike' activity."""

	bl_options = {"REGISTER", "UNDO"}

	@classmethod
	def poll(cls, context):
		# Strike controls remain usable while moving a key, target or tool.
		from . import strike_preview
		armature_obj = strike_preview.Armature(context)
		return armature_obj is not None and strike_tool.ActiveStrike(armature_obj) is not None

	def execute(self, context):
		# Keep authoring errors visible rather than leaving a partially updated panel.
		try:
			from . import strike_preview
			message = self.Run(context, strike_preview.Armature(context))
		except (ValueError, RuntimeError, OSError) as error:
			self.report({"ERROR"}, str(error))
			return {"CANCELLED"}

		if message:
			self.report({"INFO"}, message)

		_RedrawViews(context)
		return {"FINISHED"}

	def Run(self, context: bpy.types.Context, armature_obj: bpy.types.Object) -> str:
		"""Do the operator's work and return a message for the status bar. Raises ValueError on failure."""
		raise NotImplementedError


class RYLOGIC_OT_strike_add_key(_StrikeOperator):
	"""Add a directly editable key on the path at the current time, or select the key already there"""

	bl_idname = "rylogic_rig.strike_add_key"
	bl_label = "Add Key at Current Time"

	def Run(self, context, armature_obj):
		# Both sidebar and key-list insertion use the same path sampling and selection rules.
		index = strike_tool.AddKey(context, armature_obj)
		return f"Selected strike key {index + 1}"


class RYLOGIC_OT_strike_remove_sample(_StrikeOperator):
	"""Remove the selected sample while keeping at least one sample in the blend space"""

	bl_idname = "rylogic_rig.strike_remove_sample"
	bl_label = "Remove Sample"

	def Run(self, context, armature_obj):
		# Selection restores the surviving neighbour through the same list callback as an ordinary click.
		from . import strike_blend
		strike_blend.Remove(strike_tool.ActiveStrike(armature_obj))
		return ""


class RYLOGIC_OT_strike_add_surface(_StrikeOperator):
	"""Create this activity's curved contact patch and selectable contact arrow"""

	bl_idname = "rylogic_rig.strike_add_surface"
	bl_label = "Create Contact Surface"

	def Run(self, context, armature_obj):
		# Creation leaves all authored swing keys untouched.
		from . import strike_surface
		strike_surface.Create(context, armature_obj)
		return "Contact created; edit or add meshes in Target Surfaces"


class RYLOGIC_OT_strike_pick_contact(Operator):
	"""Pick the edited sample's saved target, or move only the test target in Test Blend"""

	bl_idname = "rylogic_rig.strike_pick_contact"
	bl_label = "Pick Target Point"
	bl_options = {"REGISTER", "UNDO"}
	new_sample: BoolProperty(default=False, options={"HIDDEN", "SKIP_SAVE"})

	@classmethod
	def description(cls, context, properties):
		# The list's plus button starts the same picker with creation intent, not a second capture operation.
		return "Pick a new sample point, copying the selected sample's tuning; Esc cancels" if properties.new_sample else "Pick the selected sample's saved target; in Test Blend, move only the test target"

	@classmethod
	def poll(cls, context):
		# Picking needs a visible complete surface and Object/Pose Mode so one undo owns the contact edit.
		from . import strike_preview, strike_surface
		armature_obj = strike_preview.Armature(context)
		if armature_obj is None or strike_tool.ActiveStrike(armature_obj) is None or context.mode not in {"OBJECT", "POSE"}:
			return False
		surface = strike_surface.Settings(armature_obj)
		return surface.target is not None and any(obj.visible_get() for obj in strike_surface.Meshes(surface))

	def invoke(self, context, event):
		# Keep the owner fixed while clicks move from the sidebar or Properties editor into a 3D view.
		from . import strike_preview, strike_surface
		armature_obj = strike_preview.Armature(context)
		try:
			# Validate contact geometry before aiming; no sample is saved here.
			strike_surface.Sync(armature_obj)
		except (ValueError, RuntimeError) as error:
			self.report({"ERROR"}, str(error))
			return {"CANCELLED"}
		self.m_armature_name = armature_obj.name
		self.m_activity_index = armature_obj.data.rylogic_rig.active_activity
		params = strike_tool.ActiveStrike(armature_obj)
		self.m_sample_pointer = params.samples[params.active_samples].as_pointer() if 0 <= params.active_samples < len(params.samples) else 0
		self.m_blend_mode = params.blend_mode
		if strike_preview.SESSION is not None and strike_preview.SESSION.armature == armature_obj:
			# A tour must not move the patch while the user is choosing the contact.
			strike_preview.SESSION.touring = False
		context.window.cursor_modal_set("EYEDROPPER")
		context.workspace.status_text_set("Pick new sample point. Esc / Right-click: cancel" if self.new_sample else "Pick target point. Esc / Right-click: cancel")
		context.window_manager.modal_handler_add(self)
		return {"RUNNING_MODAL"}

	def modal(self, context, event):
		# Until a valid click commits, neither the contact nor the current selection is edited.
		if event.type in {"ESC", "RIGHTMOUSE"} and event.value == "PRESS":
			self._End(context)
			return {"CANCELLED"}
		if event.type != "LEFTMOUSE" or event.value != "PRESS":
			return {"PASS_THROUGH"}

		# Reject a changed authoring context instead of placing a point on another activity.
		from . import strike_blend, strike_preview
		armature_obj = bpy.data.objects.get(self.m_armature_name)
		if armature_obj is None or armature_obj.data.rylogic_rig.active_activity != self.m_activity_index:
			self.report({"ERROR"}, "The strike activity changed; start Pick Target Point again")
			self._End(context)
			return {"CANCELLED"}
		params = strike_tool.ActiveStrike(armature_obj)
		sample_pointer = params.samples[params.active_samples].as_pointer() if params is not None and 0 <= params.active_samples < len(params.samples) else 0
		if params is None or sample_pointer != self.m_sample_pointer or params.blend_mode != self.m_blend_mode:
			self.report({"ERROR"}, "The selected sample or mode changed; start picking again")
			self._End(context)
			return {"CANCELLED"}
		ray = _MouseRay(context, event)
		try:
			# A miss consumes the selection click and keeps the picker active for another attempt.
			if ray is None or not strike_blend.Pick(armature_obj, *ray, new_sample=self.new_sample):
				self.report({"WARNING"}, "Click on the test target surface")
				return {"RUNNING_MODAL"}
		except (ValueError, RuntimeError) as error:
			self.report({"ERROR"}, str(error))
			self._End(context)
			return {"CANCELLED"}

		# A chosen point replaces the tour's target, while an ordinary looping swing may continue.
		preview = strike_preview.SESSION
		if preview is not None and preview.armature == armature_obj:
			preview.touring = False
		self._End(context)
		return {"FINISHED"}

	def _End(self, context):
		"""Restore the normal pointer and remove the temporary picking prompt."""
		# Modal feedback belongs only to the one-shot placement operation.
		context.window.cursor_modal_restore()
		context.workspace.status_text_set(None)
		_RedrawViews(context)


class RYLOGIC_OT_strike_play(_StrikeOperator):
	"""Loop the native swing at its authored duration while allowing live parameter edits"""

	bl_idname = "rylogic_rig.strike_play"
	bl_label = "Loop Swing"
	bl_options = {"REGISTER"}

	def Run(self, context, armature_obj):
		# Playback state belongs to the temporary native session, never the saved source.
		from . import strike_preview
		preview = strike_preview.SESSION
		if preview is None:
			raise ValueError("Start Native Preview first")
		preview.playing = not preview.playing
		preview.clock = strike_preview.time.monotonic()
		if not preview.playing:
			preview.touring = False
		return ""


class RYLOGIC_OT_strike_tour(_StrikeOperator):
	"""Play one complete swing at each sampled surface contact before changing the target"""

	bl_idname = "rylogic_rig.strike_tour"
	bl_label = "Tour Surface"
	bl_options = {"REGISTER"}

	def Run(self, context, armature_obj):
		# A tour changes only editor contact inputs; all positions reuse the same authored swing.
		from . import strike_preview, strike_surface
		preview = strike_preview.SESSION
		if preview is None:
			raise ValueError("Start Native Preview first")
		preview.touring = not preview.touring
		preview.playing = preview.touring
		preview.clock = strike_preview.time.monotonic()
		if preview.touring:
			strike_tool.ActiveStrike(armature_obj).blend_mode = "PREVIEW"
			preview.tour_index = 0
			point, normal = next(strike_surface.Samples(armature_obj))
			strike_surface.Sync(armature_obj, point, normal)
			armature_obj.data.rylogic_rig.strike.time = 0
		return ""


class RYLOGIC_OT_strike_check_surface(_StrikeOperator):
	"""Check sampled contacts over complete swings, with cancellable incremental native solves"""

	bl_idname = "rylogic_rig.strike_check_surface"
	bl_label = "Check Sampled Surface"
	bl_options = {"REGISTER"}

	def Run(self, context, armature_obj):
		# A cancelled run never counts as a current completed domain check.
		from . import strike_preview
		preview = strike_preview.SESSION
		if preview is None:
			raise ValueError("Start Native Preview first")
		if preview.check_pending:
			preview.check_pending = []
			preview.check_current = False
		else:
			preview.BeginCheck()
		return ""


class RYLOGIC_OT_strike_show_worst(_StrikeOperator):
	"""Place the editor at the worst contact and phase of the current sampled check"""

	bl_idname = "rylogic_rig.strike_show_worst"
	bl_label = "Show Worst Sample"

	def Run(self, context, armature_obj):
		# Stale diagnostics cannot move the contact to a point from an older surface.
		from . import strike_preview, strike_surface
		preview = strike_preview.SESSION
		if preview is None or not preview.check_current or not preview.check_results or preview.check_signature != preview.SurfaceSignature():
			raise ValueError("Run a current surface check first")
		worst = max(preview.check_results, key=lambda result: result["error"])
		preview.playing = preview.touring = False
		strike_surface.Sync(armature_obj, Vector(worst["point"]), Vector(worst["normal"]))
		armature_obj.data.rylogic_rig.strike.time = worst["phase"]
		return ""


class RYLOGIC_OT_strike_link_tool(_StrikeOperator):
	"""Link a real tool model and its authored handle markers from a Blender library"""

	bl_idname = "rylogic_rig.strike_link_tool"
	bl_label = "Link Tool"

	def Run(self, context, armature_obj):
		# Keep the current phase and playback state while rebinding the preview's visual tool.
		from . import strike_preview
		session = strike_preview.SESSION
		try:
			strike_preview.LinkTool(context, armature_obj)
			if session is not None and session.armature == armature_obj:
				session.BindTool(armature_obj.data.rylogic_rig.strike.tool_instance)
				session.Update()
		except (ValueError, RuntimeError, OSError):
			# A failed replacement cannot leave the old solved pose presented as the newly linked tool.
			if session is not None and session.armature == armature_obj:
				strike_preview.Stop()
			raise
		return "Linked tool; its grip and striking head come from the source markers"


class RYLOGIC_OT_strike_preview(_StrikeOperator):
	"""Start, refresh or stop the native stationary strike preview without baking an action"""

	bl_idname = "rylogic_rig.strike_preview"
	bl_label = "Native Preview"
	bl_options = {"REGISTER"}

	stop: BoolProperty(default=False)

	def Run(self, context, armature_obj):
		# Native preview shares the executable selected for native rig validation.
		from . import strike_preview
		if self.stop:
			# Restore the original pose, action assignment and evaluator states.
			strike_preview.Stop()
			return ""
		preferences = context.preferences.addons[__package__].preferences
		strike_preview.Start(context, armature_obj, bpy.path.abspath(preferences.p3d_path))
		return ""


class RYLOGIC_AP_preferences(bpy.types.AddonPreferences):
	"""Add-on settings."""

	bl_idname = __package__

	p3d_path: StringProperty(name="p3d Tool", subtype="FILE_PATH", description="The p3d tool (p3d.exe), used by native validation and strike preview")

	def draw(self, context):
		self.layout.prop(self, "p3d_path")


CLASSES = (
	RYLOGIC_OT_rig_validate,
	RYLOGIC_OT_rig_validate_native,
	RYLOGIC_OT_rig_export,
	RYLOGIC_OT_rig_capture_pose,
	RYLOGIC_OT_rig_derive_limits,
	RYLOGIC_OT_rig_toggle_preview_limits,
	RYLOGIC_OT_rig_check_loop_limits,
	RYLOGIC_OT_rig_expand_loop_limits,
	RYLOGIC_OT_rig_expand_pose_limits,
	RYLOGIC_OT_rig_symmetrize_limits,
	RYLOGIC_OT_rig_check_limits,
	RYLOGIC_OT_rig_copy_ik_limits,
	RYLOGIC_OT_rig_contact_pick,
	RYLOGIC_OT_gait_validate,
	RYLOGIC_OT_gait_export,
	RYLOGIC_OT_gait_template,
	RYLOGIC_OT_rig_item_add,
	RYLOGIC_OT_rig_item_remove,
	RYLOGIC_OT_rig_chain_assign,
	RYLOGIC_OT_ragdoll_generate,
	RYLOGIC_OT_strike_add_key,
	RYLOGIC_OT_strike_add_surface,
	RYLOGIC_OT_strike_pick_contact,
	RYLOGIC_OT_strike_remove_sample,
	RYLOGIC_OT_strike_play,
	RYLOGIC_OT_strike_tour,
	RYLOGIC_OT_strike_check_surface,
	RYLOGIC_OT_strike_show_worst,
	RYLOGIC_OT_strike_link_tool,
	RYLOGIC_OT_strike_preview,
	RYLOGIC_AP_preferences,
)


def Register() -> None:
	"""Register the operators and preferences."""
	for cls in CLASSES:
		bpy.utils.register_class(cls)


def Unregister() -> None:
	"""Unregister the operators and preferences."""
	for cls in reversed(CLASSES):
		bpy.utils.unregister_class(cls)
