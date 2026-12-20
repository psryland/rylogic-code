"""Properties-editor panels for the rig description."""

import math
from typing import Any

import bpy
from bpy.types import Panel, UIList

from . import activity_types, limits, operators, pin, props, ragdoll, strike_preview, strike_tool


class RYLOGIC_UL_rig_chains(UIList):
	"""Lists an armature's chains."""

	def draw_item(self, context, layout, data, item, icon, active_data, active_property, index):
		# Summarise each chain by role, side and extent
		first = item.bones[0].name if item.bones else "-"
		last = item.bones[-1].name if item.bones else "-"
		layout.label(text=f"{item.role.title()} {item.side.title()}: {first} .. {last} ({len(item.bones)})", icon="LINKED")


class RYLOGIC_UL_rig_contacts(UIList):
	"""Lists an armature's contacts."""

	def draw_item(self, context, layout, data, item, icon, active_data, active_property, index):
		# Show the editable name with its kind and bone
		row = layout.row()
		row.prop(item, "name", text="", emboss=False, icon="SNAP_FACE")
		row.label(text=f"{item.kind.title()} on {item.bone}")


class RYLOGIC_UL_rig_families(UIList):
	"""Lists an armature's gait families."""

	def draw_item(self, context, layout, data, item, icon, active_data, active_property, index):
		# Show the editable name with its posture
		row = layout.row()
		row.prop(item, "name", text="", emboss=False, icon="ARMATURE_DATA")
		slope = "any slope" if item.max_slope >= math.pi else f"up to {math.degrees(item.max_slope):.0f}°"
		row.label(text=f"{item.medium.title()}, {item.up.title()} up, {slope}, {item.max_speed:.2f} m/s")


class RYLOGIC_UL_rig_activities(UIList):
	"""Lists an armature's activities."""

	def draw_item(self, context, layout, data, item, icon, active_data, active_property, index):
		# Show the editable name with its type and posture
		row = layout.row()
		row.prop(item, "name", text="", emboss=False, icon="ACTION")
		row.label(text=f"{item.type.title()} in {item.posture or '(no posture)'}")


class RYLOGIC_UL_activity_list_items(UIList):
	"""Lists the items of an activity's list parameter, with an editor for each of the item's fields. The fields come from the type description."""

	def draw_item(self, context, layout, data, item, icon, active_data, active_property, index):
		# Show each item's fields in their description order, numbered in list order
		row = layout.row(align=True)
		row.label(text=f"{index + 1}.")
		if item.bl_rna.identifier == "RYLOGIC_PG_ActivityParams_strike_keys":
			# Pose editing uses ordinary object transforms, not duplicated numeric key fields.
			row.prop(item, "time", text="")
			row.prop(item, "frame", text="")
			row.prop(item, "interpolation", text="")
			from . import strike_blend
			sample = strike_blend.Selected(data)
			control = sample.poses[index].control if index < len(sample.poses) else None
			row.label(text=control.name if control else "Missing empty", icon="EMPTY_AXIS" if control else "ERROR")
			return
		for key in item.bl_rna.properties.keys():
			if key not in ("rna_type", "name"):
				row.prop(item, key, text="")


class RYLOGIC_UL_rig_cycles(UIList):
	"""Lists an armature's movement cycles."""

	def draw_item(self, context, layout, data, item, icon, active_data, active_property, index):
		# Show the export toggle and the editable name with its family and action. Unexported cycles are greyed out.
		row = layout.row()
		row.active = item.use_export
		row.prop(item, "use_export", text="")
		row.prop(item, "name", text="", emboss=False, icon="ANIM")
		row.label(text=f"{item.family}: {item.action.name if item.action else '(no action)'}")


class RYLOGIC_PT_rig(Panel):
	"""The armature's procedural-animation rig. Its sections are sub-panels, so each one can be collapsed and reordered."""

	bl_label = "Rylogic Rig"
	bl_space_type = "PROPERTIES"
	bl_region_type = "WINDOW"
	bl_context = "data"

	@classmethod
	def poll(cls, context):
		return operators.ActiveArmature(context) is not None

	def draw(self, context):
		# Tools that act on the whole rig
		layout = self.layout
		row = layout.row(align=True)
		row.operator("rylogic_rig.validate", icon="CHECKMARK")
		row.operator("rylogic_rig.validate_native", icon="CHECKMARK")
		layout.operator("rylogic_rig.export", icon="EXPORT")

		# The most recent validation result
		if operators.LAST_REPORT:
			box = layout.box()
			for line in operators.LAST_REPORT[:12]:
				box.label(text=line, icon="CHECKMARK" if line.startswith("Valid") else "ERROR")
			if len(operators.LAST_REPORT) > 12:
				box.label(text=f"... and {len(operators.LAST_REPORT) - 12} more (see the Info editor)")


class _RigSubPanel:
	"""Shared settings for the sections of the Rylogic Rig panel. Each section sets 'bl_parent_id' to the panel that contains it."""

	bl_space_type = "PROPERTIES"
	bl_region_type = "WINDOW"
	bl_context = "data"
	bl_parent_id = "RYLOGIC_PT_rig"

	@classmethod
	def poll(cls, context):
		return operators.ActiveArmature(context) is not None


class RYLOGIC_PT_rig_overlay(_RigSubPanel, Panel):
	"""Which parts of the rig the viewport overlay draws."""

	bl_label = "Overlay"

	def draw_header(self, context):
		# The whole overlay is switched on and off from the section's header
		self.layout.prop(context.active_object.data.rylogic_rig, "show_overlay", text="")

	def draw(self, context):
		# Visibility of each type of overlay, greyed out while the whole overlay is hidden
		rig = context.active_object.data.rylogic_rig
		row = self.layout.row(align=True)
		row.active = rig.show_overlay
		row.prop(rig, "show_limits", toggle=True)
		row.prop(rig, "show_limit_violations", toggle=True)
		row = self.layout.row(align=True)
		row.active = rig.show_overlay
		row.prop(rig, "show_poles", toggle=True)
		row.prop(rig, "show_facing", toggle=True)
		row.prop(rig, "show_contacts", toggle=True)
		row.prop(rig.strike, "show_path", toggle=True)


class RYLOGIC_PT_rig_skeleton(_RigSubPanel, Panel):
	"""The skeleton's structure: chains, the body axis and joint ranges of motion."""

	bl_label = "Skeleton"

	def draw(self, context):
		# The section's content is in its sub-panels
		pass


class RYLOGIC_PT_rig_chains(_RigSubPanel, Panel):
	"""The bone chains, with the active chain's details."""

	bl_label = "Chains"
	bl_parent_id = "RYLOGIC_PT_rig_skeleton"

	def draw(self, context):
		# The list of chains
		layout = self.layout
		rig = context.active_object.data.rylogic_rig
		row = layout.row()
		row.template_list("RYLOGIC_UL_rig_chains", "", rig, "chains", rig, "active_chain", rows=4)
		column = row.column(align=True)
		column.operator("rylogic_rig.item_add", icon="ADD", text="").collection = "CHAINS"
		column.operator("rylogic_rig.item_remove", icon="REMOVE", text="").collection = "CHAINS"
		if not 0 <= rig.active_chain < len(rig.chains):
			return

		# The active chain, with the direction that suits its role
		chain = rig.chains[rig.active_chain]
		box = layout.box()
		box.prop(chain, "role")
		box.prop(chain, "side")
		match chain.role:
			case "LEG" | "ARM":
				box.prop(chain, "pole")
			case "NECK":
				box.prop(chain, "forward")
			case _:
				pass
		box.label(text="Bones: " + ", ".join(ref.name for ref in chain.bones))
		box.operator("rylogic_rig.chain_assign", icon="BONE_DATA")


class RYLOGIC_PT_rig_body_axis(_RigSubPanel, Panel):
	"""The body axis that the collision capsule follows."""

	bl_label = "Body Axis"
	bl_parent_id = "RYLOGIC_PT_rig_skeleton"

	def draw(self, context):
		# The bones that the axis runs between
		armature = context.active_object.data
		rig = armature.rylogic_rig
		column = self.layout.column()
		column.prop_search(rig, "body_axis_from", armature, "bones", text="From")
		column.prop_search(rig, "body_axis_to", armature, "bones", text="To")


class RYLOGIC_PT_rig_range_of_motion(_RigSubPanel, Panel):
	"""Capture extreme poses into an action, then derive the joint limits from them."""

	bl_label = "Range of Motion"
	bl_parent_id = "RYLOGIC_PT_rig_skeleton"
	bl_options = {"DEFAULT_CLOSED"}

	def draw(self, context):
		# The action that holds the poses, and the tools that use it
		layout = self.layout
		rig = context.active_object.data.rylogic_rig
		layout.prop(rig, "rom_action")
		row = layout.row(align=True)
		row.prop(rig, "rom_padding")
		row.prop(rig, "rom_mirror", toggle=True, icon="MOD_MIRROR")
		row = layout.row(align=True)
		row.operator("rylogic_rig.capture_pose", icon="KEYFRAME")
		row.operator("rylogic_rig.derive_limits", icon="CON_ROTLIMIT")
		row.operator("rylogic_rig.symmetrize_limits", icon="MOD_MIRROR")
		layout.operator("rylogic_rig.copy_ik_limits", icon="CON_KINEMATIC")
		session = strike_preview.SESSION
		bypassed = session is not None and session.armature == context.active_object and session.ignore_limits
		layout.operator("rylogic_rig.toggle_preview_limits", depress=bypassed, icon="CON_ROTLIMIT")
		layout.operator("rylogic_rig.expand_pose_limits", icon="CON_ROTLIMIT")
		layout.label(text="Current target / full loop")
		layout.prop(rig, "rom_loop_samples")
		check = session.limit_check if session is not None and session.armature == context.active_object else None
		layout.operator("rylogic_rig.check_loop_limits", text="Cancel Loop Check" if check is not None and check.pending else "Find Worst in Loop", icon="VIEWZOOM")
		# Reserve the result's full height so background progress cannot move the expansion button.
		messages = ["No loop check yet.", "", ""]
		if check is not None:
			if check.pending:
				messages[0] = f"Checking loop: {len(check.phases)} poses sampled"
			elif not check.current:
				messages[0] = "Inputs changed; run loop check again."
			elif check.worst is not None and check.worst[0] > limits.LIMIT_TOLERANCE:
				excess, phase, name = check.worst
				messages = [f"Worst sampled: {name}", f"{math.degrees(excess):.2f} deg at phase {phase:.6f}", f"{len(check.phases)} poses checked"]
			else:
				messages[0] = f"No violations in {len(check.phases)} sampled poses"
		for message in messages:
			layout.label(text=message)
		row = layout.row()
		row.enabled = check is not None and check.current and check.worst is not None and check.worst[0] > limits.LIMIT_TOLERANCE
		row.operator("rylogic_rig.expand_loop_limits", icon="CON_ROTLIMIT")


class RYLOGIC_PT_rig_ragdoll(_RigSubPanel, Panel):
	"""Generate the capsules of the ragdoll that replaces the character when it goes limp."""

	bl_label = "Ragdoll"
	bl_parent_id = "RYLOGIC_PT_rig_skeleton"
	bl_options = {"DEFAULT_CLOSED"}

	def draw(self, context):
		# One capsule per selected bone; the capsules themselves are edited as ordinary objects
		layout = self.layout
		count = sum(1 for obj in bpy.data.objects if obj.parent == context.active_object and obj.name.startswith(ragdoll.RAGDOLL_PREFIX))
		layout.label(text=f"{count} capsules. Select the link bones, then:")
		layout.operator("rylogic_rig.ragdoll_generate", icon="MESH_CAPSULE")


class RYLOGIC_PT_rig_contacts(_RigSubPanel, Panel):
	"""The contact points, with the active contact's details."""

	bl_label = "Contacts"

	def draw(self, context):
		# The list of contacts
		layout = self.layout
		armature = context.active_object.data
		rig = armature.rylogic_rig
		row = layout.row()
		row.template_list("RYLOGIC_UL_rig_contacts", "", rig, "contacts", rig, "active_contact", rows=4)
		column = row.column(align=True)
		column.operator("rylogic_rig.item_add", icon="ADD", text="").collection = "CONTACTS"
		column.operator("rylogic_rig.item_remove", icon="REMOVE", text="").collection = "CONTACTS"
		if not 0 <= rig.active_contact < len(rig.contacts):
			return

		# The active contact. Placing it on the mesh sets its bone, offset and normal, which can then be fine-tuned by hand.
		contact = rig.contacts[rig.active_contact]
		box = layout.box()
		box.operator("rylogic_rig.contact_pick", icon="EYEDROPPER")
		box.prop(contact, "kind")
		box.prop_search(contact, "bone", armature, "bones")
		row = box.row()
		row.column().prop(contact, "offset")
		row.column().prop(contact, "normal")


class RYLOGIC_PT_rig_locomotion(_RigSubPanel, Panel):
	"""The postures and example movement cycles that guide the runtime's procedural locomotion."""

	bl_label = "Locomotion"

	def draw(self, context):
		# The section's content is in its sub-panels
		pass


class RYLOGIC_PT_rig_families(_RigSubPanel, Panel):
	"""The postures that cycles belong to, in the runtime's order of preference."""

	bl_label = "Families"
	bl_parent_id = "RYLOGIC_PT_rig_locomotion"

	def draw(self, context):
		# The list of families
		layout = self.layout
		rig = context.active_object.data.rylogic_rig
		row = layout.row()
		row.template_list("RYLOGIC_UL_rig_families", "", rig, "families", rig, "active_family", rows=2)
		column = row.column(align=True)
		column.operator("rylogic_rig.item_add", icon="ADD", text="").collection = "FAMILIES"
		column.operator("rylogic_rig.item_remove", icon="REMOVE", text="").collection = "FAMILIES"
		if not 0 <= rig.active_family < len(rig.families):
			return

		# The active family
		family = rig.families[rig.active_family]
		box = layout.box()
		box.prop(family, "up")
		box.prop(family, "max_slope")
		box.prop(family, "max_speed")
		box.prop(family, "medium")
		column = box.column(align=True)
		column.prop(family, "wave_amplitude")
		column.prop(family, "wave_wavelength")
		column.prop(family, "wave_growth")
		box.prop(family, "mirror_name")


class RYLOGIC_PT_rig_cycles(_RigSubPanel, Panel):
	"""Example actions that guide the runtime's procedural locomotion, exported as a '.gait', and the tools for authoring them."""

	bl_label = "Movement Cycles"
	bl_parent_id = "RYLOGIC_PT_rig_locomotion"

	def draw(self, context):
		# The list of cycles
		layout = self.layout
		armature = context.active_object.data
		rig = armature.rylogic_rig
		row = layout.row()
		row.template_list("RYLOGIC_UL_rig_cycles", "", rig, "cycles", rig, "active_cycle", rows=3)
		column = row.column(align=True)
		column.operator("rylogic_rig.item_add", icon="ADD", text="").collection = "CYCLES"
		column.operator("rylogic_rig.item_remove", icon="REMOVE", text="").collection = "CYCLES"
		column.operator_menu_enum("rylogic_rig.gait_template", "template", icon="PRESET_NEW", text="")

		# The active cycle
		if 0 <= rig.active_cycle < len(rig.cycles):
			cycle = rig.cycles[rig.active_cycle]
			box = layout.box()
			box.prop_search(cycle, "family", rig, "families")
			box.prop(cycle, "action")
			box.prop(cycle, "hip_height")
			box.prop(cycle, "spine_sway")
			box.prop(cycle, "weight_shift")
			box.prop(cycle, "arm_swing")
			box.prop(cycle, "leg_swing_out")
			box.prop(cycle, "arm_swing_out")

		# Hold planted feet still while the body moves over them
		layout.prop(rig, "pin_live", icon="PINNED", toggle=True)
		pinned = pin.PinnedBones(context.active_object) if rig.pin_live else []
		if pinned:
			layout.label(text=f"Pinned: {', '.join(pinned)}")

		row = layout.row(align=True)
		row.operator("rylogic_rig.check_limits", icon="CON_ROTLIMIT")
		row.operator("rylogic_rig.gait_validate", icon="CHECKMARK")
		row.operator("rylogic_rig.gait_export", icon="EXPORT")


class RYLOGIC_PT_rig_activities(_RigSubPanel, Panel):
	"""Procedural motions that the game starts and stops by name, such as a fist fight. Exported in the '.gait' with the movement cycles."""

	bl_label = "Activities"
	bl_parent_id = "RYLOGIC_PT_rig_locomotion"

	def draw(self, context):
		# The list of activities
		layout = self.layout
		rig = context.active_object.data.rylogic_rig
		row = layout.row()
		row.template_list("RYLOGIC_UL_rig_activities", "", rig, "activities", rig, "active_activity", rows=2)
		column = row.column(align=True)
		column.operator("rylogic_rig.item_add", icon="ADD", text="").collection = "ACTIVITIES"
		column.operator("rylogic_rig.item_remove", icon="REMOVE", text="").collection = "ACTIVITIES"
		if not 0 <= rig.active_activity < len(rig.activities):
			return

		# The active activity, with the parameter editor of its type
		activity = rig.activities[rig.active_activity]
		box = layout.box()
		box.prop(activity, "type")
		box.prop_search(activity, "posture", rig, "families")
		if activity.type != "strike":
			_DrawParams(box, getattr(activity, f"params_{activity.type}"), props.ACTIVITY_FIELDS[activity.type])


def _DrawStrikeParams(layout, params, armature_obj=None, preview=None):
	"""Keep key editing next to hand selection and all motion parameters together below it."""
	# Key layout is shared, but the listed objects and body sliders belong to the selected sample.
	fields = {field.name: field for field in props.ACTIVITY_FIELDS["strike"]}
	_DrawParams(layout, params, [fields["hands"]])
	if params.hands == "both":
		layout.label(text="Move the midpoint. Rotate left; right mirrors.")
	else:
		layout.prop(params, "bare_hands")
	_DrawParams(layout, params, [fields["keys"]])
	layout.operator("rylogic_rig.strike_add_key", text="Add Key at Current Time", icon="ADD")
	layout.label(text="Timing")
	_DrawParams(layout.column(align=True), params, [fields[name] for name in ("duration", "windup", "contact", "follow")])
	layout.label(text="Target Blend Space")
	row = layout.row()
	row.template_list("UI_UL_list", "strike_samples", params, "samples", params, "active_samples", rows=3)
	column = row.column(align=True)
	column.operator("rylogic_rig.strike_pick_contact", text="", icon="ADD").new_sample = True
	column.operator("rylogic_rig.strike_remove_sample", text="", icon="REMOVE")
	layout.prop(params, "blend_mode", expand=True)
	if armature_obj is not None:
		# Picking alone changes saved sample placement.
		surface = armature_obj.data.rylogic_rig.activities[armature_obj.data.rylogic_rig.active_activity].surface
		if surface.collection is not None:
			layout.operator("rylogic_rig.strike_pick_contact", text="Pick Target Point", icon="EYEDROPPER").new_sample = False
	from . import strike_blend
	if not 0 <= params.active_samples < len(params.samples):
		layout.label(text="Select a sample to edit its body motion.", icon="INFO")
		return
	sample = strike_blend.Selected(params)
	layout.label(text=f"Body Motion - {sample.name}")

	# Keep the selected sample's sliders visible but locked while the viewport tests the full blend.
	column = layout.column(align=True)
	column.enabled = params.blend_mode == "EDIT"
	grid = column.grid_flow(row_major=True, columns=4, even_columns=True, align=True)
	for heading in ("", "Wind-up", "Contact", "Follow-through"):
		grid.label(text=heading)
	# With no striking side, the solver uses neither lateral bend nor twist.
	rows = [("Fwd/Back", "lean")]
	if params.hands != "both":
		rows.extend([("Sideways", "side_bend"), ("Torso Twist", "twist")])
	rows.append(("Crouch", "crouch"))
	if params.hands == "both":
		rows.append(("Spacing", "spacing"))
	for label, name in rows:
		# Contact uses the unprefixed property shared with the native strike description.
		grid.label(text=label)
		for prefix in ("windup_", "", "follow_"):
			grid.prop(sample, prefix + name, text="", slider=True)

	# Spacing measures both halves of the gap, not each fist's offset.
	column.separator()
	if params.hands == "both":
		column.label(text="Spacing: 1 = one arm length between fists.")
	else:
		# One-hand strikes can step and counterbalance throughout the swing.
		column.prop(sample, "striking_foot_offset")
		column.prop(sample, "opposite_foot_offset")
		column.prop(sample, "counter_swing")
	layout.label(text="Sliders update this sample immediately." if params.blend_mode == "EDIT" else "Test Blend: sample sliders locked; move the target.")

	# Coverage and workflow guidance share a permanent row in both modes.
	status = "Pick Target Point saves this sample's position."
	if params.blend_mode != "EDIT":
		blend = preview.blend if preview is not None else None
		status = "Start Native Preview, then Loop Swing." if blend is None else "Native Preview shows the interpolated motion here."
		surface_point = surface.target.matrix_world.translation if armature_obj is not None and surface.target is not None else None
		if blend is not None and surface_point is not None:
			from mathutils import Vector
			distance = (surface_point - Vector(blend["position"])).length
			if distance > 1e-5:
				status = f"Outside coverage by {distance * 1000:.1f} mm: boundary controls"
	layout.label(text=status, icon="INFO")


def _DrawParams(layout: bpy.types.UILayout, group: Any, fields: list[activity_types.EditorField]) -> None:
	"""Draw an editor for each of an activity type's parameters, in the order its description lists them."""
	# A list parameter is a list of items with add and remove buttons; other parameters are single properties
	for f in fields:
		if f.kind != "list":
			layout.prop(group, f.name)
			continue

		layout.label(text=f.options["name"])
		row = layout.row()
		row.template_list("RYLOGIC_UL_activity_list_items", f.name, group, f.name, group, f"active_{f.name}", rows=3)
		column = row.column(align=True)
		add = column.operator("rylogic_rig.item_add", icon="ADD", text="")
		add.collection, add.param = "ACTIVITY_LIST", f.name
		remove = column.operator("rylogic_rig.item_remove", icon="REMOVE", text="")
		remove.collection, remove.param = "ACTIVITY_LIST", f.name


class RYLOGIC_PT_rig_strike(_RigSubPanel, Panel):
	"""Authoring of the active strike activity's tool-head path. See 'strike_tool.py'."""

	bl_label = "Strike Path"
	bl_parent_id = "RYLOGIC_PT_rig_activities"

	@classmethod
	def poll(cls, context):
		armature_obj = operators.ActiveArmature(context)
		return armature_obj is not None and strike_tool.ActiveStrike(armature_obj) is not None

	def draw(self, context):
		# Both panels expose the same workflow; the viewport panel survives selecting a helper.
		DrawStrike(self.layout, context.active_object)


def _DrawToolSetup(layout, strike):
	"""Offer a linked tool for a single striking hand."""
	# Keep one-time tool setup separate from the controls used while posing the swing.
	header, body = layout.panel("rylogic_strike_tool_setup", default_closed=strike.tool_instance is not None and strike.tool_frames is not None)
	header.label(text="Tool Setup")
	if body is not None:
		# Read collection names only when setup is expanded; do not fill the working area with inactive selectors.
		body.prop(strike, "tool_file")
		try:
			# The same cached library metadata supplies both search popups and validates their current choices.
			collections = strike_preview.ToolCollections(strike.tool_file)
		except ValueError as error:
			# A missing, unreadable or empty library must not look like a successful empty search.
			collections = ()
			body.label(text=str(error), icon="ERROR" if strike.tool_file else "INFO")
		if collections:
			# Both collection choices are explicit; no naming convention guesses a model/handle pairing.
			body.prop(strike, "tool_collection", text="Model")
			body.prop(strike, "handle_collection", text="Handle")
			ready = strike.tool_collection in collections and strike.handle_collection in collections
			if not ready:
				# Explain why Link Tool is unavailable instead of leaving an unexplained disabled control.
				body.label(text="Choose Model and Handle collections.", icon="INFO")
			row = body.row()
			row.enabled = ready
			row.operator("rylogic_rig.strike_link_tool", icon="LINK_BLEND")
		if strike.tool_instance is not None:
			# The linked object itself is an implementation detail editable under Advanced Setup.
			body.label(text=f"Linked: {strike.tool_instance.name}", icon="CHECKMARK")


def DrawStrike(layout, armature_obj):
	"""Draw strike authoring controls for a resolved rig, independent of the selected object type."""
	# Bare hands need neither a tool library nor handle markers.
	strike = armature_obj.data.rylogic_rig.strike
	preview = strike_preview.SESSION if strike_preview.SESSION is not None and strike_preview.SESSION.armature == armature_obj else None
	params = strike_tool.ActiveStrike(armature_obj)
	bare = params is not None and strike_tool.BareHands(params)
	if not bare:
		_DrawToolSetup(layout, strike)

	# Both editors keep playback, keys and motion parameters inside the same working section.
	header, body = layout.panel("rylogic_strike_edit_swing", default_closed=False)
	header.label(text="Edit Swing")
	if body is not None:
		# Override Blender's remembered Stop value for both start and refresh.
		row = body.row(align=True)
		row.operator("rylogic_rig.strike_preview", text="Refresh Preview" if preview else "Start Native Preview", icon="PLAY").stop = False
		if preview:
			# Stopping restores the exact authored pose and evaluator settings.
			row.operator("rylogic_rig.strike_preview", text="Stop", icon="PAUSE").stop = True
			label = "Worst fist" if params is not None and params.hands == "both" else "Fist" if bare or strike.tool_instance is None else "Head"
			residual = f"{label} residual: waiting for pose"
			if preview.sample:
				# The numerical residual complements the red goal-to-actual line in the viewport.
				error = max(hand["error"] for hand in preview.sample["hands"])
				residual = f"{label} residual: {error * 1000:.1f} mm"
			body.label(text=residual)
			body.operator("rylogic_rig.strike_play", text="Pause Swing" if preview.playing else "Loop Swing", icon="PAUSE" if preview.playing else "PLAY")
			body.label(text="Grey: requested path. Orange: actual path.")

		# Progress and errors share a permanent row; completing a refresh must not move Time or the keys.
		status = f"Actual path: {len(preview.actual_path)}/{strike_tool.PATH_SAMPLES}; refreshes after editing." if preview else "Native preview stopped."
		if strike_preview.STATUS:
			# A failed update is visible even though the rig has already been safely restored.
			status = strike_preview.STATUS
		body.label(text=status, icon="ERROR" if strike_preview.STATUS else "NONE")
		body.prop(strike, "time", slider=True)
		if params is not None:
			_DrawStrikeParams(body, params, armature_obj, preview)

	# A surface supplies contact positions and normals; target examples are replaced by systematic domain testing.
	header, body = layout.panel("rylogic_strike_test_targets", default_closed=True)
	header.label(text="Test Targets")
	if body is not None:
		# The collection supplies actual surfaces; sample positions alone define the native blend-space volume.
		from . import strike_surface
		surface = strike_surface.Settings(armature_obj) if params is not None else None
		if surface is not None:
			body.prop(surface, "collection")
		if surface is None or surface.target is None:
			body.label(text="Using the default landing point.", icon="INFO")
			if surface is not None:
				body.operator("rylogic_rig.strike_add_surface", text="Create Contact Target", icon="MESH_GRID")
		else:
			# The arrow displays the geometry-derived normal, rather than a separately authored orientation.
			if preview is not None:
				body.operator("rylogic_rig.strike_tour", text="Stop Target Tour" if preview.touring else "Tour Surface", icon="PLAY")
				body.prop(surface, "check_tolerance")
				body.prop(surface, "check_phases")
				body.operator("rylogic_rig.strike_check_surface", text="Cancel Check" if preview.check_pending else "Check Sampled Surface", icon="CHECKMARK")
				# Keep both result rows and the navigation button present throughout the sampled check.
				messages = ["No surface check yet.", ""]
				show_worst = False
				if preview.check_pending:
					messages[0] = f"Checking: {len(preview.check_results)} done, {len(preview.check_pending)} remaining"
				elif preview.check_results:
					worst = max(preview.check_results, key=lambda result: result["error"])
					if preview.check_current:
						failed = sum(result["error"] > surface.check_tolerance for result in preview.check_results)
						messages = [f"{failed}/{len(preview.check_results)} sampled contacts exceed allowed error", f"Worst: {worst['error'] * 1000:.1f} mm at phase {worst['phase']:.3f}"]
						show_worst = True
					else:
						messages[0] = "Check out of date; run again."
				for message in messages:
					body.label(text=message)
				row = body.row()
				row.enabled = show_worst
				row.operator("rylogic_rig.strike_show_worst", text="Show Worst Sample")
				body.label(text="Samples are not a continuous reach guarantee.", icon="INFO")

	# Rarely changed integration details do not interrupt the posing workflow.
	header, body = layout.panel("rylogic_strike_advanced_setup", default_closed=True)
	header.label(text="Advanced Setup")
	if body is not None:
		# Native preview shares its executable preference with rig validation.
		body.prop(bpy.context.preferences.addons[__package__].preferences, "p3d_path")
		if not bare:
			body.prop(strike, "tool_wrap")
			body.prop(strike, "tool_instance")


class RYLOGIC_PT_strike_viewport(Panel):
	"""Strike authoring stays visible while moving a key, target or linked tool."""

	bl_label = "Strike Path"
	bl_space_type = "VIEW_3D"
	bl_region_type = "UI"
	bl_category = "Rylogic Rig"

	@classmethod
	def poll(cls, context):
		# Unrelated selections do not implicitly edit whichever rig was last active.
		armature_obj = strike_preview.Armature(context)
		return armature_obj is not None and strike_tool.ActiveStrike(armature_obj) is not None

	def draw(self, context):
		# Resolve the same owner used by the strike operators.
		DrawStrike(self.layout, strike_preview.Armature(context))


class RYLOGIC_PT_rig_bone(Panel):
	"""The active bone's joint limit."""

	bl_label = "Rylogic Rig Joint"
	bl_space_type = "PROPERTIES"
	bl_region_type = "WINDOW"
	bl_context = "bone"

	@classmethod
	def poll(cls, context):
		return context.bone is not None

	def draw(self, context):
		# Show each range as a min/max pair, only when the limit is used
		layout = self.layout
		joint = context.bone.rylogic_rig
		layout.prop(joint, "use_limit")
		column = layout.column(align=True)
		column.active = joint.use_limit
		for label, low, high in (("Swing X", "swing_x_min", "swing_x_max"), ("Swing Z", "swing_z_min", "swing_z_max"), ("Twist", "twist_min", "twist_max")):
			row = column.row(align=True)
			row.label(text=label)
			row.prop(joint, low, text="Min")
			row.prop(joint, high, text="Max")


CLASSES = (
	RYLOGIC_UL_rig_chains,
	RYLOGIC_UL_rig_contacts,
	RYLOGIC_UL_rig_families,
	RYLOGIC_UL_rig_activities,
	RYLOGIC_UL_activity_list_items,
	RYLOGIC_UL_rig_cycles,
	RYLOGIC_PT_rig,
	RYLOGIC_PT_rig_overlay,
	RYLOGIC_PT_rig_skeleton,
	RYLOGIC_PT_rig_chains,
	RYLOGIC_PT_rig_body_axis,
	RYLOGIC_PT_rig_range_of_motion,
	RYLOGIC_PT_rig_ragdoll,
	RYLOGIC_PT_rig_contacts,
	RYLOGIC_PT_rig_locomotion,
	RYLOGIC_PT_rig_families,
	RYLOGIC_PT_rig_cycles,
	RYLOGIC_PT_rig_activities,
	RYLOGIC_PT_rig_strike,
	RYLOGIC_PT_strike_viewport,
	RYLOGIC_PT_rig_bone,
)


def Register() -> None:
	"""Register the panels and lists."""
	for cls in CLASSES:
		bpy.utils.register_class(cls)


def Unregister() -> None:
	"""Unregister the panels and lists."""
	for cls in reversed(CLASSES):
		bpy.utils.unregister_class(cls)
