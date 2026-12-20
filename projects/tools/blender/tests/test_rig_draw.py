"""Rig overlay and strike-panel regressions, runnable inside Blender or with pytest when bpy is available."""

import importlib.util
import json
import math
import os
from pathlib import Path
import sys
import tempfile
from types import MethodType, SimpleNamespace
import unittest
from unittest.mock import Mock, patch

if __name__ == "__main__":
	import bpy
else:
	import pytest
	bpy = pytest.importorskip("bpy")
import bmesh
from mathutils import Quaternion, Vector


_path = Path(__file__).resolve().parents[1] / "rylogic-procedural-animation" / "__init__.py"
_spec = importlib.util.spec_from_file_location("rylogic_procedural_animation", _path)
addon = importlib.util.module_from_spec(_spec)
sys.modules[_spec.name] = addon
_spec.loader.exec_module(addon)


class RigDrawTests(unittest.TestCase):
	"""Exercise rig overlays and strike-panel controls on actual Blender data."""

	@classmethod
	def setUpClass(cls):
		"""Register the rig properties used by the overlay."""
		# Use the production property definitions rather than duplicating their shape in a mock.
		addon.register()
		cls.preferences = bpy.context.preferences.addons.new()
		cls.preferences.module = addon.__name__

	@classmethod
	def tearDownClass(cls):
		"""Release the registered rig properties after the checks."""
		# The test owns this add-on registration.
		bpy.context.preferences.addons.remove(cls.preferences)
		addon.unregister()

	def setUp(self):
		"""Create one out-of-range joint and one joint at rest."""
		# No source assets or existing user documents are needed for joint visibility.
		self.armature = bpy.data.armatures.new("OverlayTest")
		self.obj = bpy.data.objects.new("OverlayTest", self.armature)
		bpy.context.scene.collection.objects.link(self.obj)
		bpy.context.view_layer.objects.active = self.obj
		self.obj.select_set(True)
		bpy.ops.object.mode_set(mode="EDIT")
		for index, name in enumerate(("Violated", "Allowed")):
			# Separate root bones keep the expected joint rotations independent.
			bone = self.armature.edit_bones.new(name)
			bone.head = (index, 0, 0)
			bone.tail = (index, 1, 0)
		bpy.ops.object.mode_set(mode="OBJECT")
		for bone in self.armature.bones:
			# Both joints have visible swing and twist ranges; only one pose exceeds them.
			joint = bone.rylogic_rig
			joint.use_limit = True
			joint.swing_x_min = joint.swing_z_min = joint.twist_min = -0.2
			joint.swing_x_max = joint.swing_z_max = joint.twist_max = 0.2
		self.obj.pose.bones["Violated"].rotation_mode = "QUATERNION"
		self.obj.pose.bones["Violated"].rotation_quaternion = Quaternion((0, 1, 0), 1.0)
		bpy.context.view_layer.update()

	def tearDown(self):
		"""Remove only the rig created by this test."""
		# Leave no test datablocks or pose mode behind for the next check.
		if self.obj.mode != "OBJECT":
			# Blender requires Object Mode before removing an active armature.
			bpy.ops.object.mode_set(mode="OBJECT")
		bpy.data.objects.remove(self.obj, do_unlink=True)
		bpy.data.armatures.remove(self.armature)

	def test_preview_timer_includes_solve_time_in_playback_budget(self):
		"""Playback leaves only the remaining frame budget, while idle authoring keeps its slower polling rate."""
		# A slow solve must not add another full frame delay or produce a busy-spin timer.
		preview = addon.strike_preview
		for playing, cost, expected in ((True, 0.006, 1 / 60 - 0.006), (True, 0.05, 0.001), (False, 0.006, 1 / 30 - 0.006)):
			session = SimpleNamespace(playing=playing)
			with patch.object(preview, "SESSION", session), patch.object(preview, "_RESUME_AFTER_CHANGE", None), patch.object(preview, "Update"), patch.object(preview.time, "monotonic", side_effect=(0, cost)):
				self.assertAlmostEqual(preview.Tick(), expected)

	def test_expand_pose_limits_preserves_ranges_and_unlimited_joints(self):
		"""Expansion includes evaluated rotations without shrinking, touching in-range joints or capturing an action."""
		# The fixture has one violated twist and one allowed rest pose.
		limits = addon.limits
		fields = ("swing_x_min", "swing_x_max", "swing_z_min", "swing_z_max", "twist_min", "twist_max")
		original = {bone.name: tuple(getattr(bone.rylogic_rig, name) for name in fields) for bone in self.armature.bones}
		pose = {bone.name: bone.matrix.copy() for bone in self.obj.pose.bones}
		self.assertEqual(bpy.ops.rylogic_rig.expand_pose_limits(), {"FINISHED"})
		joint = self.armature.bones["Violated"].rylogic_rig
		self.assertLessEqual(limits.LimitExcess(joint, limits.PoseRotation(self.obj.pose.bones["Violated"])), 1e-6)
		self.assertAlmostEqual(joint.twist_max, 1.0 + self.armature.rylogic_rig.rom_padding, places=6)
		for index, name in enumerate(fields):
			# Expansion must preserve even the ranges unrelated to the violated component.
			actual = getattr(joint, name)
			if name.endswith("_min"):
				self.assertLessEqual(actual, original["Violated"][index])
			else:
				self.assertGreaterEqual(actual, original["Violated"][index])
		self.assertEqual(tuple(getattr(self.armature.bones["Allowed"].rylogic_rig, name) for name in fields), original["Allowed"])
		self.assertIsNone(self.obj.animation_data)
		self.assertTrue(all(bone.matrix == pose[bone.name] for bone in self.obj.pose.bones))
		self.assertEqual(limits.ExpandToPose(self.obj, 0.1), 0)

		# An unlimited bone must remain unlimited even when its stored ranges exclude the pose.
		joint.use_limit = False
		joint.twist_max = 0.2
		self.assertEqual(limits.ExpandToPose(self.obj, 0.1), 0)
		self.assertFalse(joint.use_limit)
		self.assertAlmostEqual(joint.twist_max, 0.2)

	def test_expand_pose_limits_redraws_all_viewports_after_expansion(self):
		"""Expansion clears the violation overlay in every viewport without requiring a scene edit."""
		# Use real joint diagnostics while recording redraw requests across separate Blender windows.
		draw = addon.draw
		self.armature.rylogic_rig.strike.show_path = False
		lines = {}
		draw._AddArmature(self.obj, lines)
		self.assertIn((draw.COLOUR_VIOLATION, draw.WIDTH), lines)

		# A redraw must observe the expanded ranges, not the pose's old violation.
		def Redraw():
			"""Check the overlay generated when a viewport receives its redraw request."""
			# No dependency-graph or scene movement is needed to read the new limits.
			lines = {}
			draw._AddArmature(self.obj, lines)
			self.assertNotIn((draw.COLOUR_VIOLATION, draw.WIDTH), lines)

		# Only 3D views need the overlay notification, including views outside the invoking window.
		views = [SimpleNamespace(type="VIEW_3D", tag_redraw=Mock(side_effect=Redraw)) for _ in range(2)]
		properties = SimpleNamespace(type="PROPERTIES", tag_redraw=Mock())
		windows = [SimpleNamespace(screen=SimpleNamespace(areas=[views[0], properties])), SimpleNamespace(screen=SimpleNamespace(areas=[views[1]]))]
		context = SimpleNamespace(active_object=self.obj, view_layer=bpy.context.view_layer, window_manager=SimpleNamespace(windows=windows))
		operator = SimpleNamespace(report=Mock())
		self.assertEqual(addon.operators.RYLOGIC_OT_rig_expand_pose_limits.execute(operator, context), {"FINISHED"})
		for view in views:
			view.tag_redraw.assert_called_once()
		properties.tag_redraw.assert_not_called()

	def test_expand_pose_limits_contains_diagonal_and_locked_axis_swings(self):
		"""Coupled swing expansion preserves the old ellipse and contains padded poses even near a half-turn."""
		# Isolate one enabled joint; exercise zero radii, asymmetric quadrants and the pi-angle boundary.
		self.armature.bones["Violated"].rylogic_rig.use_limit = False
		bone = self.obj.pose.bones["Allowed"]
		bone.rotation_mode = "QUATERNION"
		joint = bone.bone.rylogic_rig
		for swing_x, swing_z, twist, ranges in ((0.6, 0.4, 0.0, (0, 0, 0, 0)), (0.4, -0.5, -0.7, (-0.7, 0.1, -0.2, 0.2)), (3.0, 0.8, 0.0, (-0.7, 0.1, -0.2, 0.2)), (1.0, 2.5, 0.0, (-0.7, math.pi, -0.2, 0.2))):
			with self.subTest(swing=(swing_x, swing_z), twist=twist):
				joint.swing_x_min, joint.swing_x_max, joint.swing_z_min, joint.swing_z_max = ranges
				joint.twist_min, joint.twist_max = -0.2, 0.2
				before = addon.rig_desc.JointLimitDesc(joint)
				bone.rotation_quaternion = addon.limits.SwingRotation(swing_x, swing_z) @ Quaternion((0, 1, 0), twist)
				bpy.context.view_layer.update()
				self.assertEqual(addon.limits.ExpandToPose(self.obj, 0.1), 1)
				self.assertLess(addon.limits.LimitExcess(joint, addon.limits.PoseRotation(bone)), 2e-6)
				angle = math.hypot(swing_x, swing_z)
				scale = min(math.pi, angle + 0.1) / angle
				self.assertLessEqual(addon.limits.SwingExcess(joint, swing_x * scale, swing_z * scale), 1.0 + 2e-6)
				for name, values in addon.rig_desc.JointLimitDesc(joint).items():
					self.assertLessEqual(values[0], before[name][0])
					self.assertGreaterEqual(values[1], before[name][1])
				self.assertEqual(addon.limits.ExpandToPose(self.obj, 0.1), 0)

	def test_preview_limit_toggle_only_changes_active_session(self):
		"""The toggle changes preview state and requests a new solve without altering exported limits."""
		# A native solve is covered by the real-Mind smoke test; isolate the UI command here.
		session = SimpleNamespace(armature=self.obj, ignore_limits=False)
		expected = addon.rig_desc.BuildRigDesc(self.obj)
		with patch.object(addon.strike_preview, "SESSION", session), patch.object(addon.strike_preview, "Update") as update:
			self.assertEqual(bpy.ops.rylogic_rig.toggle_preview_limits(), {"FINISHED"})
			self.assertTrue(session.ignore_limits)
			self.assertEqual(addon.rig_desc.BuildRigDesc(self.obj), expected)
			self.assertEqual(bpy.ops.rylogic_rig.toggle_preview_limits(), {"FINISHED"})
			self.assertFalse(session.ignore_limits)
			self.assertEqual(update.call_count, 2)

	def test_expand_loop_samples_includes_both_extrema_with_full_padding(self):
		"""All excluded extrema get padding, including a later one already covered by an earlier padded sample."""
		# Current-pose expansion alone cannot cover the opposite extreme or another joint's maximum at a different phase.
		before = {bone.name: addon.rig_desc.JointLimitDesc(bone.rylogic_rig) for bone in self.armature.bones}
		rotations = {"Violated": [Quaternion((0, 1, 0), angle) for angle in (0.8, 0.85, -0.9)], "Allowed": [Quaternion((1, 0, 0), 0.6)]}
		self.assertEqual(addon.limits.ExpandToSamples(self.obj, rotations, 0.1), 2)
		joint = self.armature.bones["Violated"].rylogic_rig
		self.assertAlmostEqual(joint.twist_max, 0.95, places=6)
		self.assertAlmostEqual(joint.twist_min, -1.0, places=6)
		for name, values in rotations.items():
			self.assertTrue(all(addon.limits.LimitExcess(self.armature.bones[name].rylogic_rig, rotation) <= 1e-6 for rotation in values))
			for axis, bounds in addon.rig_desc.JointLimitDesc(self.armature.bones[name].rylogic_rig).items():
				self.assertLessEqual(bounds[0], before[name][axis][0])
				self.assertGreaterEqual(bounds[1], before[name][axis][1])
		self.assertEqual(addon.limits.ExpandToSamples(self.obj, rotations, 0.1), 0)
		disabled = self.armature.bones["Allowed"].rylogic_rig
		disabled.use_limit = False
		high = disabled.swing_x_max
		self.assertEqual(addon.limits.ExpandToSamples(self.obj, {"Allowed": [Quaternion((1, 0, 0), 1.0)]}, 0.1), 0)
		self.assertEqual(disabled.swing_x_max, high)
		self.assertFalse(disabled.use_limit)

	def test_loop_limit_scan_refines_peak_in_child_rest_space(self):
		"""Peak finding removes parent motion, bone roll and model rotation without applying sampled poses to Blender."""
		# Nonidentity rest and posed parent frames expose checks that accidentally compare model-space rotations to joint ranges.
		bpy.ops.object.mode_set(mode="EDIT")
		self.armature.edit_bones["Violated"].roll = -0.3
		self.armature.edit_bones["Allowed"].parent = self.armature.edit_bones["Violated"]
		self.armature.edit_bones["Allowed"].roll = 0.4
		bpy.ops.object.mode_set(mode="OBJECT")
		self.obj.rotation_euler = (0.3, -0.4, 0.1)
		self.armature.bones["Violated"].rylogic_rig.use_limit = False
		bpy.context.view_layer.update()
		rig = addon.rig_desc.BuildRigDesc(self.obj)
		pose = {bone.name: bone.matrix.copy() for bone in self.obj.pose.bones}
		request = {"rig": rig}
		check = addon.strike_preview.LoopLimitCheck(self.obj, request, [i / 16 for i in range(16)] + [addon.strike_tool.LAST_PHASE], 1 / 16, "test revision")
		peak = 0.371234

		def Sample(request):
			"""Return analytical model-space rotations with a twist maximum between coarse sample phases."""
			result = []
			for phase in request["times"]:
				world = {}
				bones = []
				for bone in request["rig"]["bones"]:
					angle = 0.6 + 0.4 * math.cos(2 * math.pi * (phase - peak))
					delta = Quaternion((0, 1, 0), angle) if bone["name"] == "Allowed" else Quaternion((1, 0, 0), 0.7 * math.sin(2 * math.pi * phase))
					x, y, z, w = bone["rotation"]
					rotation = Quaternion((w, x, y, z)) @ delta
					if bone["parent"] is not None:
						rotation = world[bone["parent"]] @ rotation
					world[bone["name"]] = rotation
					bones.append({"name": bone["name"], "position": (0, 0, 0), "rotation": (rotation.x, rotation.y, rotation.z, rotation.w)})
				result.append({"bones": bones})
			return {"samples": result}

		client = SimpleNamespace(Request=Mock(side_effect=Sample))
		while check.pending:
			check.Step(client)
		self.assertTrue(check.current)
		self.assertEqual(check.refinements, 4)
		self.assertEqual(check.worst[2], "Allowed")
		self.assertAlmostEqual(check.worst[0], 0.8, places=5)
		self.assertAlmostEqual(check.worst[1], peak, delta=0.0005)
		self.assertTrue(all(len(call.args[0]["times"]) <= 8 for call in client.Request.call_args_list))
		self.assertTrue(all("limit" not in bone for call in client.Request.call_args_list for bone in call.args[0]["rig"]["bones"]))
		self.assertTrue(any("limit" in bone for bone in request["rig"]["bones"]))
		self.assertTrue(all(bone.matrix == pose[bone.name] for bone in self.obj.pose.bones))

	def test_limit_visibility_keeps_strike_path_independent(self):
		"""Both switches can hide joints without hiding the path; either switch can show violations."""
		# Supply a path segment independently of strike authoring, so only overlay routing is under test.
		draw = addon.draw
		rig = self.armature.rylogic_rig
		rig.strike.show_path = True
		with patch.object(draw.strike_tool, "DrawLines", side_effect=lambda obj, add: add("PATH", "NORMAL", [Vector((0, 0, 0)), Vector((1, 0, 0))])):
			# Every combination must retain the path while drawing only the requested joint categories.
			for show_limits, show_violations in ((False, False), (False, True), (True, False), (True, True)):
				# Red ranges remain part of Limits even if the separate warning override is off.
				with self.subTest(limits=show_limits, violations=show_violations):
					# Compare generated geometry, not merely the stored property values.
					rig.show_limits = show_limits
					rig.show_limit_violations = show_violations
					lines = {}
					draw._AddArmature(self.obj, lines)
					self.assertIn((draw.STRIKE_COLOURS["PATH"], draw.WIDTH), lines)
					self.assertEqual((draw.COLOUR_VIOLATION, draw.WIDTH) in lines, show_limits or show_violations)
					self.assertEqual((draw.COLOUR_SWING, draw.WIDTH) in lines, show_limits)
					self.assertEqual((draw.COLOUR_TWIST, draw.WIDTH) in lines, show_limits)

	def test_violation_override_respects_its_toggle_with_bone_selection(self):
		"""Only the explicit violation override exposes an unselected out-of-range joint."""
		# Selecting the valid joint should not make hidden warnings leak back into the overlay.
		draw = addon.draw
		rig = self.armature.rylogic_rig
		rig.strike.show_path = False
		rig.show_limits = True
		bpy.ops.object.mode_set(mode="POSE")
		for bone in self.armature.bones:
			# Keep the invalid joint outside the ordinary selected-bone limits display.
			self.obj.pose.bones[bone.name].select = bone.name == "Allowed"
		for show_violations in (False, True):
			# The existing all-joints warning behaviour remains available through its new switch.
			with self.subTest(violations=show_violations):
				# Red geometry must follow the override even while ordinary Limits is on.
				rig.show_limit_violations = show_violations
				lines = {}
				draw._AddArmature(self.obj, lines)
				self.assertEqual((draw.COLOUR_VIOLATION, draw.WIDTH) in lines, show_violations)
				self.assertIn((draw.COLOUR_SWING, draw.WIDTH), lines)

	def _StrikeLayout(self):
		"""Record each collapsible section's controls without requiring a foreground viewport."""
		# Blender owns section expansion state; return open sections here to exercise all drawing branches.
		sections = {}

		def Panel(identifier, default_closed=False):
			"""Record a panel's default expansion state and provide a layout for its contents."""
			# Rows and columns share a recorder so controls can be checked within their owning section.
			header, body = Mock(), Mock()
			body.row.return_value = body
			body.column.return_value = body
			body.panel.side_effect = Panel
			sections[identifier] = (body, default_closed)
			return header, body

		layout = Mock()
		layout.panel.side_effect = Panel
		return layout, sections

	def test_strike_panel_explains_missing_surface_without_legacy_examples(self):
		"""Direct editing needs no guide setup, and the surface replaces centre/radius examples."""
		# Drawing an unconfigured rig must not expose the retired guide workflow.
		activity = self.armature.rylogic_rig.activities.add()
		activity.type = "strike"
		layout, sections = self._StrikeLayout()
		with patch.object(addon.strike_preview, "SESSION", None), patch.object(addon.strike_preview, "STATUS", ""), patch.object(addon.strike_preview, "ToolCollections", side_effect=ValueError("Choose a tool library")):
			# Draw the same shared layout used in Properties and the viewport sidebar.
			addon.ui.DrawStrike(layout, self.obj)
		self.assertEqual(list(sections), ["rylogic_strike_tool_setup", "rylogic_strike_edit_swing", "rylogic_strike_test_targets", "rylogic_strike_advanced_setup"])
		layout.prop.assert_not_called()
		layout.template_list.assert_not_called()
		edit, closed = sections["rylogic_strike_edit_swing"]
		self.assertFalse(closed)
		self.assertIn("rylogic_rig.strike_add_key", [call.args[0] for call in edit.operator.call_args_list])
		self.assertNotIn("use_timeline", [call.args[1] for call in edit.prop.call_args_list])
		self.assertFalse({"Stationary preview on level ground", "Select a Strike Keys empty; G to move, R to rotate."} & {call.kwargs.get("text") for call in edit.label.call_args_list})
		key_list = next(index for index, call in enumerate(edit.method_calls) if call[0] == "template_list")
		add_key = next(index for index, call in enumerate(edit.method_calls) if call[0] == "operator" and call.args[0] == "rylogic_rig.strike_add_key")
		timing = next(index for index, call in enumerate(edit.method_calls) if call[0] == "label" and call.kwargs.get("text") == "Timing")
		self.assertLess(key_list, add_key)
		self.assertLess(add_key, timing)
		self.assertFalse({"rylogic_rig.strike_add_head", "rylogic_rig.strike_capture_key", "rylogic_rig.strike_go_to_key", "rylogic_rig.strike_snap_head"} & {call.args[0] for body, _ in sections.values() for call in body.operator.call_args_list})
		self.assertFalse({"head", "follow_path", "frame", "tool_length"} & {call.args[1] for body, _ in sections.values() for call in body.prop.call_args_list})
		targets, _ = sections["rylogic_strike_test_targets"]
		self.assertIn("rylogic_rig.strike_add_surface", [call.args[0] for call in targets.operator.call_args_list])
		self.assertNotIn("target_radius", [call.args[1] for call in targets.prop.call_args_list])
		self.assertNotIn("show_path", [call.args[1] for body, _ in sections.values() for call in body.prop.call_args_list])

	def test_strike_panel_exposes_surface_tour_and_sampled_check(self):
		"""The configured workflow separates tool setup, direct editing and explicit contact-domain testing."""
		# Populate real RNA properties without starting a solver or linking a source asset.
		strike = self.armature.rylogic_rig.strike
		strike.tool_instance = self.obj
		strike.tool_frames = bpy.data.collections.new("OverlayTestFrames")
		self.addCleanup(bpy.data.collections.remove, strike.tool_frames)
		activity = self.armature.rylogic_rig.activities.add()
		activity.type = "strike"
		activity.surface.collection = bpy.data.collections.new("PanelTargetSurfaces")
		self.addCleanup(bpy.data.collections.remove, activity.surface.collection)
		activity.surface.target = self.obj
		strike.tool_collection = "Model"
		strike.handle_collection = "Handle"
		layout, sections = self._StrikeLayout()
		with patch.object(addon.strike_preview, "SESSION", SimpleNamespace(armature=self.obj, sample=None, playing=False, touring=False, check_pending=[], check_results=[], actual_path=[])), patch.object(addon.strike_preview, "STATUS", ""), patch.object(addon.strike_preview, "ToolCollections", return_value=("Model", "Handle")):
			# The active preview uses its authored tool metadata.
			addon.ui.DrawStrike(layout, self.obj)
		setup, closed = sections["rylogic_strike_tool_setup"]
		self.assertTrue(closed)
		self.assertEqual([call.args[1] for call in setup.prop.call_args_list], ["tool_file", "tool_collection", "handle_collection"])
		edit, _ = sections["rylogic_strike_edit_swing"]
		self.assertIn("rylogic_rig.strike_add_key", [call.args[0] for call in edit.operator.call_args_list])
		self.assertNotIn("rylogic_rig.strike_add_head", [call.args[0] for call in edit.operator.call_args_list])
		targets, _ = sections["rylogic_strike_test_targets"]
		self.assertEqual([call.args[1] for call in targets.prop.call_args_list], ["collection", "check_tolerance", "check_phases"])
		self.assertTrue({"rylogic_rig.strike_tour", "rylogic_rig.strike_check_surface"} <= {call.args[0] for call in targets.operator.call_args_list})
		self.assertNotIn("rylogic_rig.strike_select_surface", [call.args[0] for call in targets.operator.call_args_list])
		self.assertFalse({"rylogic_rig.strike_select_contact", "rylogic_rig.strike_pick_contact"} & {call.args[0] for call in targets.operator.call_args_list})
		self.assertNotIn("rylogic_rig.strike_blend_sample", [call.args[0] for body, _ in sections.values() for call in body.operator.call_args_list])
		advanced, closed = sections["rylogic_strike_advanced_setup"]
		self.assertTrue(closed)
		self.assertEqual([call.args[1] for call in advanced.prop.call_args_list], ["p3d_path", "tool_wrap", "tool_instance"])

	def test_strike_progress_keeps_controls_in_fixed_rows(self):
		"""Sampling, completion and stale results must not move strike controls."""
		# Exercise real panel drawing across the asynchronous preview and surface-check states.
		activity = self.armature.rylogic_rig.activities.add()
		activity.type = "strike"
		activity.surface.collection = bpy.data.collections.new("ProgressTargetSurfaces")
		self.addCleanup(bpy.data.collections.remove, activity.surface.collection)
		activity.surface.target = self.obj
		preview = SimpleNamespace(armature=self.obj, sample=None, playing=False, touring=False, check_pending=[], check_results=[], check_current=False, actual_path=[], blend=None)
		shapes = []
		for count, pending, results, current, status in (
			(0, [], [], False, ""),
			(80, [0], [], False, ""),
			(addon.strike_tool.PATH_SAMPLES, [], [{"error": 0.01, "phase": 0.5}], True, ""),
			(0, [], [{"error": 0.01, "phase": 0.5}], False, ""),
			(0, [], [], False, "Preview update failed"),
		):
			# Record control order and row count while allowing status text to change.
			preview.actual_path = [None] * count
			preview.sample = {"hands": [{"error": 0.001}]} if count else None
			preview.check_pending, preview.check_results, preview.check_current = pending, results, current
			layout, sections = self._StrikeLayout()
			with patch.object(addon.strike_preview, "SESSION", preview), patch.object(addon.strike_preview, "STATUS", status), patch.object(addon.strike_preview, "ToolCollections", return_value=()):
				# No native process or source asset is needed to verify the panel's geometry.
				addon.ui.DrawStrike(layout, self.obj)
			shapes.append({
				name: [(call[0], call.args[0] if call[0] == "operator" else call.args[1] if call[0] == "prop" else None) for call in sections[name][0].method_calls]
				for name in ("rylogic_strike_edit_swing", "rylogic_strike_test_targets")
			})
		for shape in shapes[1:]:
			# Equal control sequences include every status label's reserved row.
			self.assertEqual(shape, shapes[0])

	def test_native_blend_status_keeps_result_rows_fixed(self):
		"""Native results and coverage warnings must not change the blend preview's height."""
		# Create one authored sample with a contact that can lie inside or outside coverage.
		activity = self.armature.rylogic_rig.activities.add()
		activity.type = "strike"
		activity.surface.collection = bpy.data.collections.new("LoopTargetSurfaces")
		self.addCleanup(bpy.data.collections.remove, activity.surface.collection)
		activity.surface.target = self.obj
		addon.strike_blend.Ensure(activity)
		params = activity.params_strike
		params.blend_mode = "PREVIEW"
		sample = addon.strike_blend.Selected(params)
		values = {field.name: getattr(sample, field.name) for field in addon.strike_blend.Fields()}
		shapes = []
		for position in (None, (0, 0, 0), (10, 0, 0)):
			# Waiting, covered and uncovered targets all retain the same labels and controls.
			preview = SimpleNamespace(blend=None if position is None else dict(values, position=position))
			layout = Mock()
			layout.row.return_value = layout.column.return_value = layout
			addon.ui._DrawStrikeParams(layout, params, self.obj, preview)
			shapes.append([(call[0], call.args[0] if call[0] == "operator" else None) for call in layout.method_calls])
		for shape in shapes[1:]:
			# The coverage warning replaces text in its existing row.
			self.assertEqual(shape, shapes[0])
		self.assertIn("blend_mode", [call.args[1] for call in layout.prop.call_args_list])
		self.assertFalse({"Edit Selected Sample", "Preview Blend", "Capture New Sample", "Update Sample Point"} & {call.kwargs.get("text") for call in layout.operator.call_args_list})
		self.assertFalse(layout.enabled)

	def test_sample_buttons_use_explicit_new_or_existing_pick_intent(self):
		"""Remembered operator properties cannot turn ordinary target picking into sample creation."""
		# Record each button's own properties rather than sharing a mock operator result between buttons.
		self._ContactTarget()
		activity = self.armature.rylogic_rig.activities[0]
		addon.strike_blend.Ensure(activity)
		layout = Mock()
		layout.row.return_value = layout.column.return_value = layout
		buttons = []
		def Button(identifier, **kwargs):
			"""Retain the RNA properties assigned to each drawn button."""
			# Each real Blender button owns independent operator properties.
			button = SimpleNamespace()
			buttons.append((identifier, button))
			return button
		layout.operator.side_effect = Button
		addon.ui._DrawStrikeParams(layout, activity.params_strike, self.obj, None)
		self.assertEqual([button.new_sample for identifier, button in buttons if identifier == "rylogic_rig.strike_pick_contact"], [True, False])
		self.assertIn("rylogic_rig.strike_remove_sample", [identifier for identifier, _ in buttons])
		self.assertNotIn("rylogic_rig.strike_blend_sample", [identifier for identifier, _ in buttons])

	def test_loop_limit_progress_keeps_expansion_button_in_fixed_row(self):
		"""The loop-result area keeps its height before, during and after a scan."""
		# Cover the three-line worst result and every shorter status that previously moved the button.
		shapes = []
		for check in (
			None,
			SimpleNamespace(pending=True, current=True, phases=[0.0], worst=None),
			SimpleNamespace(pending=False, current=False, phases=[], worst=None),
			SimpleNamespace(pending=False, current=True, phases=[0.0], worst=(0.5, 0.4, "Violated")),
			SimpleNamespace(pending=False, current=True, phases=[0.0], worst=(0.0, 0.0, "Allowed")),
		):
			# Blender's layout recorder exposes the result labels and subsequent operator position.
			layout = Mock()
			layout.row.return_value = layout
			session = SimpleNamespace(armature=self.obj, ignore_limits=False, limit_check=check)
			with patch.object(addon.strike_preview, "SESSION", session):
				# Draw the production panel without opening or changing a user viewport.
				addon.ui.RYLOGIC_PT_rig_range_of_motion.draw(SimpleNamespace(layout=layout), SimpleNamespace(active_object=self.obj))
			shapes.append([(call[0], call.args[0] if call[0] == "operator" else None) for call in layout.method_calls])
		for shape in shapes[1:]:
			# Progress and completion cannot insert or remove rows above Expand Limits for Loop.
			self.assertEqual(shape, shapes[0])

	def test_target_collection_picks_nearest_visible_mesh_without_moving_geometry(self):
		"""Nested surfaces supply real depths and evaluated geometry; contact changes never translate their meshes."""
		# Two ordinary planes replace the movable patch's retired depth range.
		near, target = self._ContactTarget()
		surface = self.armature.rylogic_rig.activities[0].surface
		near.location.y = -0.4
		nested = bpy.data.collections.new("FarTarget")
		self.addCleanup(bpy.data.collections.remove, nested)
		surface.collection.children.link(nested)
		far = near.copy()
		self.addCleanup(bpy.data.objects.remove, far, do_unlink=True)
		nested.objects.link(far)
		far.location.y = -0.8
		bpy.context.view_layer.update()
		transforms = near.matrix_world.copy(), far.matrix_world.copy()
		hit = addon.strike_surface.RayContact(self.obj, Vector((0.2, -2, 0.4)), Vector((0, 1, 0)))
		self.assertAlmostEqual(hit.y, -0.8)
		point, normal = addon.strike_surface.Sync(self.obj, hit)
		self.assertLess((point - hit).length, 1e-6)
		self.assertAlmostEqual(normal.length, 1)
		self.assertEqual((near.matrix_world, far.matrix_world), transforms)
		far.hide_set(True)
		hit = addon.strike_surface.RayContact(self.obj, Vector((0.2, -2, 0.4)), Vector((0, 1, 0)))
		self.assertAlmostEqual(hit.y, -0.4)
		self.assertEqual({round(point.y, 3) for point, _ in addon.strike_surface.Samples(self.obj)}, {-0.4, -0.8})
		self.assertFalse({"mesh", "distance", "near_distance", "far_distance"} & set(surface.bl_rna.properties.keys()))

	def test_surface_cylinder_contacts_respect_flat_and_sharp_normals(self):
		"""Capped cylinders keep cap normals separate from side normals, including after nonuniform transforms."""
		# A shared-vertex cylinder exposes the averaged-normal error at both rims.
		surface, _ = self._ContactTarget()
		mesh = surface.data
		mesh.clear_geometry()
		bm = bmesh.new()
		try:
			bmesh.ops.create_cone(bm, cap_ends=True, cap_tris=False, segments=8, radius1=1, radius2=1, depth=2)
			bm.to_mesh(mesh)
		finally:
			bm.free()
		surface.scale = (1.7, 0.6, 1.2)
		surface.rotation_euler = (0.2, -0.3, 0.4)
		for smooth in (False, True):
			# Smooth side walls still have sharp rims; flat walls must follow each polygon exactly.
			for polygon in mesh.polygons:
				polygon.use_smooth = smooth
			for edge in mesh.edges:
				edge.use_edge_sharp = abs(mesh.vertices[edge.vertices[0]].co.z - mesh.vertices[edge.vertices[1]].co.z) < 1e-6
			mesh.update()
			bpy.context.view_layer.update()
			geometry = addon.strike_surface.Geometry(self.obj)
			normal_matrix = surface.matrix_world.to_3x3().inverted().transposed()
			for polygon in mesh.polygons:
				# Face centres have an unambiguous owner and a known cylinder normal.
				point = surface.matrix_world @ polygon.center
				_, normal = addon.strike_surface.Contact(geometry, point)
				expected = (normal_matrix @ polygon.normal).normalized()
				with self.subTest(smooth=smooth, polygon=polygon.index):
					if smooth and abs(polygon.normal.z) < 1e-5:
						self.assertLess(abs((normal_matrix.inverted() @ normal).normalized().z), 1e-5)
					else:
						self.assertLess((normal - expected).length, 1e-5)
			inverse_normal = normal_matrix.inverted()
			samples = list(addon.strike_surface.Samples(self.obj))
			for vertex in mesh.vertices:
				# Every rim position must test both its horizontal side and vertical cap directions.
				point = surface.matrix_world @ vertex.co
				normals = [(inverse_normal @ normal).normalized() for sample, normal in samples if (sample - point).length < 1e-6]
				with self.subTest(smooth=smooth, vertex=vertex.index):
					self.assertTrue(any(abs(normal.z) < 1e-5 for normal in normals))
					self.assertTrue(any(abs(normal.z) > 1 - 1e-5 for normal in normals))

	def test_surface_contacts_interpolate_authored_corner_normals(self):
		"""Custom split normals are interpolated within their triangle rather than replaced by vertex averages."""
		# A planar triangle with tilted corner normals distinguishes authored normals from geometry normals.
		surface, _ = self._ContactTarget()
		mesh = surface.data
		mesh.clear_geometry()
		mesh.from_pydata([(0, 0, 0), (1, 0, 0), (0, 0, 1)], [], [(0, 1, 2)])
		mesh.polygons[0].use_smooth = True
		normals = [Vector(value).normalized() for value in ((0.3, -1, 0), (0, -1, 0.4), (-0.2, -1, 0))]
		mesh.normals_split_custom_set(normals)
		bpy.context.view_layer.update()
		_, normal = addon.strike_surface.Contact(addon.strike_surface.Geometry(self.obj), Vector((1 / 3, 0, 1 / 3)))
		self.assertLess((normal - sum(normals, Vector()).normalized()).length, 1e-4)

	def test_surface_sync_keeps_selected_side_of_sharp_edges(self):
		"""Sharp-edge samples share positions, so synchronization must keep each sample's own normal and the contact's current side."""
		# A flat-shaded cube gives every corner three distinct face normals at one position.
		surface, target = self._ContactTarget()
		mesh = surface.data
		mesh.clear_geometry()
		bm = bmesh.new()
		try:
			bmesh.ops.create_cube(bm, size=1)
			bm.to_mesh(mesh)
		finally:
			bm.free()
		for polygon in mesh.polygons:
			polygon.use_smooth = False
		mesh.update()
		bpy.context.view_layer.update()
		samples = list(addon.strike_surface.Samples(self.obj))
		corner = surface.matrix_world @ mesh.vertices[0].co
		sides = [normal for point, normal in samples if (point - corner).length < 1e-6]
		self.assertEqual(len(sides), 3)
		for side in sides:
			# The tour and Show Worst Sample pass the sample normal; later preview requests re-sync without one.
			with self.subTest(side=tuple(side)):
				_, normal = addon.strike_surface.Sync(self.obj, corner, side)
				self.assertLess((normal - side).length, 1e-5)
				bpy.context.view_layer.update()
				_, normal = addon.strike_surface.Sync(self.obj)
				self.assertLess((normal - side).length, 1e-5)
				self.assertLess((target.matrix_world.to_3x3().col[2].normalized() - side).length, 1e-5)

	def test_legacy_surface_migration_keeps_only_current_patch_and_saved_sample_points(self):
		"""Migration keeps the original patch/contact and never invents geometry or clamps a sample to a new depth."""
		# Reproduce the old saved RNA pointer and mesh-parented contact.
		patch, target = self._ContactTarget()
		activity = self.armature.rylogic_rig.activities[0]
		unused = self.armature.rylogic_rig.activities.add()
		unused.type = "strike"
		unused.surface["mesh"] = {}
		addon.strike_markers.ActivityCollection(self.obj, activity)
		surface = activity.surface
		addon.strike_blend.Ensure(activity)
		sample = activity.params_strike.samples[0]
		sample.y = -0.8
		before_point = sample.x, sample.y, sample.z
		collection = surface.collection
		surface.collection = None
		surface["mesh"] = patch
		surface["near_distance"], surface["far_distance"], surface["distance"] = 0.3, 0.9, 0.6
		target.parent = patch
		bpy.context.view_layer.update()
		before = patch.matrix_world.copy(), target.matrix_world.copy(), len(bpy.data.objects), len(bpy.data.collections)
		addon.strike_markers.Migrate()
		bpy.context.view_layer.update()
		self.assertEqual(surface.collection, collection)
		self.assertEqual(patch.matrix_world, before[0])
		self.assertLess(max(abs(a - b) for row_a, row_b in zip(target.matrix_world, before[1]) for a, b in zip(row_a, row_b)), 1e-6)
		self.assertEqual((len(bpy.data.objects), len(bpy.data.collections)), before[2:])
		self.assertEqual(target.parent, self.obj)
		self.assertEqual((sample.x, sample.y, sample.z), before_point)
		self.assertFalse({"mesh", "distance", "near_distance", "far_distance"} & set(surface.keys()))
		with self.assertRaisesRegex(ValueError, "add a matching surface"):
			addon.strike_blend.Edit(self.obj)
		self.assertEqual((sample.x, sample.y, sample.z), before_point)

	def test_strike_time_ignores_scene_timeline(self):
		"""Scene playback cannot silently override the strike editor's chosen phase, including in an older saved document."""
		# A formerly saved toggle must not leave an invisible timeline-control mode behind.
		activity = self.armature.rylogic_rig.activities.add()
		activity.type = "strike"
		settings = self.armature.rylogic_rig.strike
		settings["use_timeline"] = True
		settings.time = 0.4
		scene = bpy.context.scene
		frame = scene.frame_current
		try:
			# Native preview time belongs to its own scrubbing and looping controls.
			scene.frame_set(frame + 1)
			self.assertAlmostEqual(settings.time, 0.4)
		finally:
			# Do not leave this check's timeline change in the following fixture.
			scene.frame_set(frame)

	def _ContactPatch(self):
		"""Create an owned wireframe contact patch without requiring a production character."""
		# Direct datablock cleanup remains valid after tearDown removes the test rig's property groups.
		activity = self.armature.rylogic_rig.activities.add()
		activity.type = "strike"
		activity.name = "Test Strike"
		mesh = bpy.data.meshes.new("SurfaceDisplayTest")
		self.addCleanup(bpy.data.meshes.remove, mesh)
		mesh.from_pydata([(-1, 0, 0), (1, 0, 0), (1, 0, 1), (-1, 0, 1)], [], [(0, 1, 2, 3)])
		patch = bpy.data.objects.new("SurfaceDisplayTest", mesh)
		self.addCleanup(bpy.data.objects.remove, patch, do_unlink=True)
		collection = bpy.data.collections.new("SurfaceDisplayTest")
		self.addCleanup(bpy.data.collections.remove, collection)
		collection[addon.strike_surface.COLLECTION_TAG] = True
		addon.authoring.LinkCollection(self.obj, collection)
		collection.objects.link(patch)
		patch.display_type = "WIRE"
		patch.hide_render = True
		patch.parent = self.obj
		activity.surface.collection = collection
		return activity, patch

	def _ContactTarget(self):
		"""Create a complete target patch for picking without a production character or foreground viewport."""
		# The constrained arrow uses the same parenting and rotation mode as a generated contact.
		activity, surface = self._ContactPatch()
		target = bpy.data.objects.new("PickedContact", None)
		self.addCleanup(bpy.data.objects.remove, target, do_unlink=True)
		bpy.context.scene.collection.objects.link(target)
		target.parent = self.obj
		target.rotation_mode = "QUATERNION"
		target.location = (0.2, 0, 0.4)
		activity.surface.target = target
		addon.strike_surface.Sync(self.obj)
		return surface, target

	def _PickSample(self, new_sample=False):
		"""Pick the current synchronized contact through the real evaluated patch."""
		# Tests choose a target geometrically without requiring a foreground viewport.
		point, normal = addon.strike_surface.Sync(self.obj)
		return addon.strike_blend.Pick(self.obj, point + normal * 2, -normal, new_sample=new_sample)

	def _ExtraTarget(self, depth):
		"""Add an ordinary surface at another world depth to the active target collection."""
		# Independent geometry replaces synthetic Near/Far translations in these authoring fixtures.
		settings = self.armature.rylogic_rig.activities[0].surface
		obj = addon.strike_surface.Meshes(settings)[0].copy()
		self.addCleanup(bpy.data.objects.remove, obj, do_unlink=True)
		settings.collection.objects.link(obj)
		obj.location.y = depth
		bpy.context.view_layer.update()
		return obj

	def test_surface_contact_pick_uses_evaluated_geometry_and_keeps_misses_unchanged(self):
		"""Ray picking respects the finite modified patch, its transform and its geometric outward normal."""
		# A displaced, scaled and rotated patch distinguishes evaluated world geometry from the original mesh.
		surface, target = self._ContactTarget()
		surface.scale = (2, 1.5, 0.5)
		surface.rotation_euler.z = 0.3
		modifier = surface.modifiers.new("DisplacedPatch", "DISPLACE")
		modifier.strength, modifier.mid_level = 0.2, 0
		bpy.context.view_layer.update()
		addon.strike_surface.Sync(self.obj)
		addon.strike_blend.Ensure(self.armature.rylogic_rig.activities[0])
		point = surface.matrix_world @ Vector((0.2, -0.2, 0.5))
		normal = (surface.matrix_world.to_3x3().inverted().transposed() @ Vector((0, -1, 0))).normalized()
		selection = tuple(bpy.context.selected_objects), bpy.context.active_object
		self.assertTrue(addon.strike_blend.Pick(self.obj, point + normal * 2, -normal))
		actual, outward = addon.strike_surface.Sync(self.obj)
		self.assertLess((actual - point).length, 1e-5)
		self.assertLess((outward - normal).length, 1e-5)
		arrow = (self.obj.matrix_world.to_3x3() @ (target.rotation_quaternion @ Vector((0, 0, 1)))).normalized()
		self.assertLess((arrow - normal).length, 1e-5)
		pose = target.location.copy(), target.rotation_quaternion.copy()
		self.assertFalse(addon.strike_blend.Pick(self.obj, point + Vector((100, 0, 0)) + normal * 2, -normal))
		self.assertEqual((target.location, target.rotation_quaternion), pose)
		self.assertEqual((tuple(bpy.context.selected_objects), bpy.context.active_object), selection)
		target.location.y += 0.3
		unconstrained = target.location.copy()
		self.assertFalse(addon.strike_blend.Pick(self.obj, point + Vector((100, 0, 0)) + normal * 2, -normal))
		self.assertEqual(target.location, unconstrained)

	def test_surface_contact_picker_cancels_misses_and_commits_one_click(self):
		"""The modal picker preserves selection, consumes misses, permits navigation and cleans up on every exit."""
		# Exercise the real picker and mesh ray test with a mock cursor/status bar rather than controlling Paul's desktop.
		surface, target = self._ContactTarget()
		addon.strike_blend.Ensure(self.armature.rylogic_rig.activities[0])
		context = SimpleNamespace(active_object=self.obj, mode="OBJECT", scene=bpy.context.scene, window=Mock(), workspace=Mock(), window_manager=Mock())
		operator_type = addon.operators.RYLOGIC_OT_strike_pick_contact
		operator = SimpleNamespace(report=Mock(), new_sample=False)
		operator._End = MethodType(operator_type._End, operator)
		original = target.location.copy()
		selection = tuple(bpy.context.selected_objects), bpy.context.active_object
		with patch.object(addon.operators, "_RedrawViews"):
			for cancel in ("ESC", "RIGHTMOUSE"):
				self.assertEqual(operator_type.invoke(operator, context, None), {"RUNNING_MODAL"})
				self.assertEqual(operator_type.modal(operator, context, SimpleNamespace(type=cancel, value="PRESS")), {"CANCELLED"})
				self.assertEqual(target.location, original)
			self.assertEqual(context.window.cursor_modal_restore.call_count, 2)
			operator_type.invoke(operator, context, None)
			self.assertEqual(operator_type.modal(operator, context, SimpleNamespace(type="MIDDLEMOUSE", value="PRESS")), {"PASS_THROUGH"})
			click = SimpleNamespace(type="LEFTMOUSE", value="PRESS")
			with patch.object(addon.operators, "_MouseRay", return_value=(Vector((100, -2, 0.5)), Vector((0, 1, 0)))):
				self.assertEqual(operator_type.modal(operator, context, click), {"RUNNING_MODAL"})
			self.assertEqual(target.location, original)
			preview = SimpleNamespace(armature=self.obj, touring=True, playing=True)
			with patch.object(addon.strike_preview, "SESSION", preview), patch.object(addon.operators, "_MouseRay", return_value=(Vector((0.5, -2, 0.5)), Vector((0, 1, 0)))):
				self.assertEqual(operator_type.modal(operator, context, click), {"FINISHED"})
			self.assertFalse(preview.touring)
			self.assertTrue(preview.playing)
			self.assertLess((target.location - Vector((0.5, 0, 0.5))).length, 1e-5)
			self.assertEqual(context.window.cursor_modal_restore.call_count, 3)
			context.workspace.status_text_set.assert_called_with(None)
			self.assertEqual((tuple(bpy.context.selected_objects), bpy.context.active_object), selection)
			operator_type.invoke(operator, context, None)
			with patch.object(addon.operators, "_MouseRay", return_value=(Vector(), Vector((0, 1, 0)))), patch.object(addon.strike_blend, "Pick", side_effect=ValueError("Invalid contact patch")):
				self.assertEqual(operator_type.modal(operator, context, click), {"CANCELLED"})
			operator.report.assert_called_with({"ERROR"}, "Invalid contact patch")
			self.assertEqual(context.window.cursor_modal_restore.call_count, 4)

	def test_new_sample_picker_cancels_without_creation_and_commits_selected_tuning(self):
		"""Plus adds nothing until a valid hit, then creates one selected sample with copied tuning."""
		# Start without migration so even a brand-new activity remains untouched when picking is cancelled.
		self._ContactTarget()
		activity = self.armature.rylogic_rig.activities[0]
		params = activity.params_strike
		context = SimpleNamespace(active_object=self.obj, mode="OBJECT", scene=bpy.context.scene, window=Mock(), workspace=Mock(), window_manager=Mock())
		operator_type = addon.operators.RYLOGIC_OT_strike_pick_contact
		operator = SimpleNamespace(report=Mock(), new_sample=True)
		operator._End = MethodType(operator_type._End, operator)
		click = SimpleNamespace(type="LEFTMOUSE", value="PRESS")
		with patch.object(addon.operators, "_RedrawViews"):
			for cancel in ("ESC", "RIGHTMOUSE"):
				self.assertEqual(operator_type.invoke(operator, context, None), {"RUNNING_MODAL"})
				self.assertEqual(operator_type.modal(operator, context, SimpleNamespace(type=cancel, value="PRESS")), {"CANCELLED"})
				self.assertEqual(len(params.samples), 0)
				self.assertEqual(params.blend_version, 0)
			operator_type.invoke(operator, context, None)
			with patch.object(addon.operators, "_MouseRay", return_value=(Vector((0.2, -2, 0.4)), Vector((0, 1, 0)))):
				self.assertEqual(operator_type.modal(operator, context, click), {"FINISHED"})
			self.assertEqual(len(params.samples), 1)
			self.assertEqual(params.blend_version, 2)
			params.samples[0].lean = 0.53
			expected = addon.gait_desc.ActivityParams(activity)
			operator_type.invoke(operator, context, None)
			self.assertEqual(operator_type.modal(operator, context, SimpleNamespace(type="ESC", value="PRESS")), {"CANCELLED"})
			self.assertEqual(addon.gait_desc.ActivityParams(activity), expected)
			operator_type.invoke(operator, context, None)
			with patch.object(addon.operators, "_MouseRay", return_value=(Vector((100, -2, 0.5)), Vector((0, 1, 0)))):
				self.assertEqual(operator_type.modal(operator, context, click), {"RUNNING_MODAL"})
			self.assertEqual(addon.gait_desc.ActivityParams(activity), expected)
			with patch.object(addon.operators, "_MouseRay", return_value=(Vector((0.6, -2, 0.7)), Vector((0, 1, 0)))):
				self.assertEqual(operator_type.modal(operator, context, click), {"FINISHED"})
			self.assertEqual(len(params.samples), 2)
			self.assertEqual(params.active_samples, 1)
			self.assertAlmostEqual(params.samples[1].lean, 0.53)
			self.assertLess((Vector((params.samples[1].x, params.samples[1].y, params.samples[1].z)) - Vector((0.6, 0, 0.7))).length, 1e-5)
			self.assertEqual(addon.gait_desc.ActivityParams(activity)["samples"][0], expected["samples"][0])

			# A different selected sample must not receive the click intended for the original one.
			operator_type.invoke(operator, context, None)
			params.active_samples = 0
			expected = addon.gait_desc.ActivityParams(activity)
			self.assertEqual(operator_type.modal(operator, context, click), {"CANCELLED"})
			self.assertEqual(addon.gait_desc.ActivityParams(activity), expected)
			operator.report.assert_called_with({"ERROR"}, "The selected sample or mode changed; start picking again")

	def test_picking_saves_only_edited_sample_and_blend_testing_never_saves_points(self):
		"""Only explicit editing picks commit position/depth; free target movement and blend probes are temporary."""
		# Two independently tuned samples expose accidental copying or edits to the wrong sample.
		self._ContactTarget()
		activity = self.armature.rylogic_rig.activities[0]
		params, surface = activity.params_strike, activity.surface
		addon.strike_blend.Ensure(activity)
		params.samples[0].lean = 0.2
		surface.target.location.x = 0.6
		self.assertTrue(self._PickSample(new_sample=True))
		params.samples[1].lean = 0.7
		original = addon.gait_desc.ActivityParams(activity)
		bookmark = tuple((params.samples[1].x, params.samples[1].y, params.samples[1].z))
		surface.target.location = (-0.4, 0, 0.8)
		addon.strike_surface.Sync(self.obj)
		self.assertEqual(addon.gait_desc.ActivityParams(activity), original)
		self.assertEqual((params.samples[1].x, params.samples[1].y, params.samples[1].z), bookmark)
		self.assertTrue(self._PickSample())
		edited = addon.gait_desc.ActivityParams(activity)
		self.assertEqual(edited["samples"][0], original["samples"][0])
		self.assertAlmostEqual(params.samples[1].lean, 0.7)
		self.assertLess((Vector((params.samples[1].x, params.samples[1].y, params.samples[1].z)) - Vector((-0.4, 0, 0.8))).length, 1e-5)

		# Duplicate editing fails before moving the target, but Test Blend may freely visit that same point.
		first_point = Vector((params.samples[0].x, params.samples[0].y, params.samples[0].z))
		pose = surface.target.location.copy(), surface.target.rotation_quaternion.copy()
		with patch.object(addon.strike_surface, "Contact", side_effect=ValueError("Invalid contact normal")):
			with self.assertRaisesRegex(ValueError, "Invalid contact normal"):
				addon.strike_blend.Pick(self.obj, Vector((0.7, -2, 0.6)), Vector((0, 1, 0)))
			self.assertEqual((surface.target.location, surface.target.rotation_quaternion), pose)
			self.assertEqual(addon.gait_desc.ActivityParams(activity), edited)
		with patch.object(addon.strike_surface, "RayContact", return_value=first_point):
			with self.assertRaisesRegex(ValueError, "already occupies"):
				addon.strike_blend.Pick(self.obj, Vector(), Vector((0, 1, 0)))
			self.assertEqual((surface.target.location, surface.target.rotation_quaternion), pose)
			self.assertEqual(addon.gait_desc.ActivityParams(activity), edited)
		params.blend_mode = "PREVIEW"
		addon.strike_surface.Sync(self.obj)
		self.assertTrue(addon.strike_blend.Pick(self.obj, first_point + Vector((0, -2, 0)), Vector((0, 1, 0))))
		self.assertEqual(addon.gait_desc.ActivityParams(activity), edited)
		self.assertEqual(params.blend_mode, "PREVIEW")

		# Plus is an authoring action in either mode and copies the selected sample, not the interpolated result.
		surface.target.location = (0.8, 0, 0.6)
		self.assertTrue(self._PickSample(new_sample=True))
		self.assertEqual(params.blend_mode, "EDIT")
		self.assertEqual(params.active_samples, 2)
		self.assertAlmostEqual(params.samples[2].lean, 0.7)
		self.assertEqual(addon.gait_desc.ActivityParams(activity)["samples"][:2], edited["samples"])

	def test_contact_patch_fill_uses_evaluated_geometry_and_restores_gpu_state(self):
		"""A translucent depth-tested fill follows modifiers without depending on skeleton overlay switches."""
		# Reproduce an already-saved wireframe patch and evaluate its translated, repeated geometry.
		activity, surface = self._ContactPatch()
		surface.location = (3, 4, 5)
		modifier = surface.modifiers.new("RepeatedPatch", "ARRAY")
		modifier.count = 2
		modifier.use_relative_offset = False
		modifier.use_constant_offset = True
		modifier.constant_offset_displace = (2, 0, 0)
		self.armature.rylogic_rig.show_overlay = False
		bpy.context.view_layer.update()
		points = []
		addon.draw._AddSurface(self.obj, points)
		self.assertEqual(len(points), 12)
		self.assertEqual({tuple(point) for point in points}, {(2, 4, 5), (4, 4, 5), (2, 4, 6), (4, 4, 6), (6, 4, 5), (6, 4, 6)})
		self.assertTrue(surface.hide_render)

		# GPU calls are recorded because a background Blender process has no viewport framebuffer.
		for name in ("blend_get", "depth_test_get", "depth_mask_get", "line_width_get"):
			self.assertTrue(callable(getattr(addon.draw.gpu.state, name)))
		with patch.object(addon.draw, "gpu") as gpu, patch.object(addon.draw, "batch_for_shader") as batch:
			gpu.state.blend_get.return_value = "NONE"
			gpu.state.depth_test_get.return_value = "GREATER"
			gpu.state.depth_mask_get.return_value = True
			gpu.state.line_width_get.return_value = 3.0
			def CheckFill(*_):
				"""Check the GPU state at the actual triangle submission."""
				# The patch blends with existing pixels and never occludes later overlays by writing depth.
				self.assertEqual(gpu.state.blend_set.call_args.args, ("ALPHA",))
				self.assertEqual(gpu.state.depth_test_set.call_args.args, ("LESS_EQUAL",))
				self.assertEqual(gpu.state.depth_mask_set.call_args.args, (False,))
			batch.return_value.draw.side_effect = CheckFill
			addon.draw._Draw()
			gpu.shader.from_builtin.return_value.bind.assert_called_once_with()
			self.assertEqual(batch.call_count, 1)
			self.assertEqual(batch.call_args.args[1], "TRIS")
			self.assertEqual(batch.call_args.args[2]["pos"], points)
			colour = gpu.shader.from_builtin.return_value.uniform_float.call_args.args[1]
			self.assertGreater(colour[3], 0)
			self.assertLess(colour[3], 1)
			self.assertEqual(gpu.state.blend_set.call_args.args, ("NONE",))
			self.assertEqual(gpu.state.depth_test_set.call_args.args, ("GREATER",))
			self.assertEqual(gpu.state.depth_mask_set.call_args.args, (True,))
			self.assertEqual(gpu.state.line_width_set.call_args.args, (3.0,))
			batch.return_value.draw.side_effect = RuntimeError("Submission failed")
			with self.assertRaisesRegex(RuntimeError, "Submission failed"):
				addon.draw._Draw()
			self.assertEqual(gpu.state.blend_set.call_args.args, ("NONE",))
			self.assertEqual(gpu.state.depth_test_set.call_args.args, ("GREATER",))
			self.assertEqual(gpu.state.depth_mask_set.call_args.args, (True,))
			self.assertEqual(gpu.state.line_width_set.call_args.args, (3.0,))

		# Hidden helpers cannot leave a filled silhouette behind.
		surface.hide_set(True)
		points = []
		addon.draw._AddSurface(self.obj, points)
		self.assertFalse(points)

		# Live Edit Mode vertices affect the fill; temporarily deleting all faces remains a valid drawing operation.
		surface.hide_set(False)
		self.obj.select_set(False)
		surface.select_set(True)
		bpy.context.view_layer.objects.active = surface
		bpy.ops.object.mode_set(mode="EDIT")
		try:
			edit = bmesh.from_edit_mesh(surface.data)
			edit.verts.ensure_lookup_table()
			edit.verts[0].co.z = -1
			bmesh.update_edit_mesh(surface.data)
			points = []
			addon.draw._AddSurface(self.obj, points)
			self.assertTrue(any(point.z == 4 for point in points))
			bmesh.ops.delete(edit, geom=list(edit.faces), context="FACES_ONLY")
			bmesh.update_edit_mesh(surface.data, destructive=True)
			points = []
			addon.draw._AddSurface(self.obj, points)
			self.assertFalse(points)
		finally:
			bpy.ops.object.mode_set(mode="OBJECT")

	def test_animation_helpers_share_one_hideable_collection(self):
		"""Existing keys, contact surfaces and a tool instance adopt one root without moving the character or source."""
		# Reproduce the old Outliner arrangement, including a key collection identified by pointer rather than name.
		rig = self.armature.rylogic_rig
		activity, surface = self._ContactPatch()
		original_group = activity.surface.collection
		rig.authoring_collection.children.unlink(original_group)
		source_parent = bpy.data.collections.new("Character Source")
		self.addCleanup(bpy.data.collections.remove, source_parent)
		bpy.context.scene.collection.children.link(source_parent)
		key_root = bpy.data.collections.new("Renamed Strike Keys")
		self.addCleanup(bpy.data.collections.remove, key_root)
		surface_group = bpy.data.collections.new("Contact Surface")
		self.addCleanup(bpy.data.collections.remove, surface_group)
		surface_group[addon.strike_surface.COLLECTION_TAG] = True
		for collection in (key_root, surface_group):
			bpy.context.scene.collection.children.link(collection)
		source_parent.children.link(key_root)
		surface_group.objects.link(surface)
		original_group.objects.unlink(surface)
		activity.surface.collection = surface_group
		rig.strike.key_collection = key_root
		key = activity.params_strike.keys.add()
		control = bpy.data.objects.new("Existing Hand Key", None)
		key["control_version"], key["control"] = 1, control
		self.addCleanup(bpy.data.objects.remove, control, do_unlink=True)
		control[addon.strike_markers.CONTROL_TAG] = True
		control.parent = self.obj
		control.location = (0.1, 0.2, 0.3)
		key_root.objects.link(control)
		tool_source = bpy.data.collections.new("Linked Tool Source")
		self.addCleanup(bpy.data.collections.remove, tool_source)
		source_parent.children.link(tool_source)
		tool = bpy.data.objects.new("StrikeTool", None)
		self.addCleanup(bpy.data.objects.remove, tool, do_unlink=True)
		bpy.context.scene.collection.objects.link(tool)
		tool.instance_type = "COLLECTION"
		tool.instance_collection = tool_source
		tool.location = (1, 2, 3)
		rig.strike.tool_instance = tool
		bpy.context.view_layer.update()
		transforms = [obj.matrix_world.copy() for obj in (control, tool, surface)]
		# Migration adopts existing IDs and repeated preparation does not create duplicate roots or controls.
		addon.strike_markers.Migrate()
		root = rig.authoring_collection
		activity_collection = activity.key_collection
		self.addCleanup(bpy.data.collections.remove, activity_collection)
		self.addCleanup(bpy.data.collections.remove, root)
		counts = len(bpy.data.objects), len(bpy.data.collections)
		addon.strike_markers.Migrate()
		self.assertEqual((len(bpy.data.objects), len(bpy.data.collections)), counts)
		self.assertTrue(addon.strike_markers._NameMatches(key_root.name, "Blend Spaces"))
		self.assertEqual(set(root.children), {key_root})
		self.assertEqual(set(source_parent.children), {tool_source})
		self.assertEqual(set(root.objects), {tool})
		sample_collection = activity.params_strike.samples[0].key_collection
		self.addCleanup(bpy.data.collections.remove, sample_collection)
		self.assertEqual(set(activity_collection.objects), set())
		self.assertEqual(set(activity_collection.children), {sample_collection, surface_group})
		self.assertEqual(set(sample_collection.objects), {control})
		self.assertNotIn(key_root.name, bpy.context.scene.collection.children)
		self.assertNotIn(surface_group.name, bpy.context.scene.collection.children)
		self.assertNotIn(tool.name, bpy.context.scene.collection.objects)
		self.assertIn(self.obj.name, bpy.context.scene.collection.objects)
		self.assertEqual(tool.instance_collection, tool_source)
		self.assertEqual([obj.matrix_world for obj in (control, tool, surface)], transforms)

		# The single Outliner eye controls object helpers and procedural overlays, but never the character.
		bpy.context.view_layer.update()
		self.assertTrue(addon.authoring.Visible(self.obj))
		root_layer = bpy.context.view_layer.layer_collection.children[root.name]
		root_layer.hide_viewport = True
		bpy.context.view_layer.update()
		self.assertTrue(self.obj.visible_get())
		self.assertFalse(addon.authoring.Visible(self.obj))
		self.assertFalse(any(obj.visible_get() for obj in (control, tool, surface)))
		with patch.object(addon.draw, "batch_for_shader") as batch:
			addon.draw._Draw()
			batch.assert_not_called()
		addon.strike_surface.Visibility(self.obj)
		addon.strike_markers.SyncActivityControls(self.obj)
		self.assertTrue(root_layer.hide_viewport)
		root_layer.hide_viewport = False
		bpy.context.view_layer.update()
		self.assertTrue(all(obj.visible_get() for obj in (control, tool, surface)))

		# Excluding the collection removes helpers from the view layer; live synchronisation must leave that choice intact.
		root_layer.exclude = True
		bpy.context.view_layer.update()
		addon.strike_surface.Visibility(self.obj)
		addon.strike_markers.SyncActivityControls(self.obj)
		self.assertFalse(addon.authoring.Visible(self.obj))
		root_layer.exclude = False
		bpy.context.view_layer.update()
		self.assertTrue(all(obj.visible_get() for obj in (control, tool, surface)))

	def test_new_contact_helpers_use_authoring_root(self):
		"""New surfaces and contacts join the same blend-space group before any keys exist."""
		# Supply a shoulder and reach without requiring a production rig's full arm chains.
		rig = self.armature.rylogic_rig
		activity = rig.activities.add()
		activity.type = "strike"
		activity.name = "New Strike"
		with patch.object(addon.strike_tool, "Frames", return_value=SimpleNamespace(shoulder=Vector((0, 0, 1.5)), reach=1.0)):
			target = addon.strike_surface.Create(bpy.context, self.obj)
		mesh = addon.strike_surface.Meshes(activity.surface)[0]
		self.addCleanup(bpy.data.meshes.remove, mesh.data)
		self.addCleanup(bpy.data.objects.remove, mesh, do_unlink=True)
		self.addCleanup(bpy.data.collections.remove, activity.surface.collection)
		root = rig.authoring_collection
		self.addCleanup(bpy.data.collections.remove, root)
		self.addCleanup(bpy.data.collections.remove, rig.strike.key_collection)
		self.addCleanup(bpy.data.collections.remove, activity.key_collection)
		try:
			self.assertEqual(len(root.children), 1)
			self.assertEqual(set(root.children), {rig.strike.key_collection})
			self.assertEqual(set(rig.strike.key_collection.children), {activity.key_collection})
			group = activity.surface.collection
			mesh = addon.strike_surface.Meshes(activity.surface)[0]
			self.assertEqual(set(group.objects), {mesh})
			self.assertEqual(set(activity.key_collection.children), {group})
			self.assertEqual(set(activity.key_collection.objects), {target})
			self.assertNotIn(group.name, bpy.context.scene.collection.children)
			self.assertEqual(mesh.parent, self.obj)
			self.assertEqual(target.parent, self.obj)
			self.assertTrue(mesh.hide_render)
		finally:
			addon.strike_surface.Remove(activity)
		self.assertIn(mesh.name, bpy.data.objects)

	def test_blend_groups_share_surface_inputs_but_keep_their_own_contacts(self):
		"""Grouping shared geometry preserves other owners and external memberships without duplicating objects."""
		# Two blends use the same authored mesh, while each generated arrow belongs to its own blend.
		mesh, first_target = self._ContactTarget()
		rig = self.armature.rylogic_rig
		first = rig.activities[0]
		shared = first.surface.collection
		external = bpy.data.collections.new("User target grouping")
		self.addCleanup(bpy.data.collections.remove, external)
		bpy.context.scene.collection.children.link(external)
		external.children.link(shared)
		second = rig.activities.add()
		second.type, second.name = "strike", "Other blend"
		second.surface.collection = shared
		rig.active_activity = 1
		second_target = addon.strike_surface.Create(bpy.context, self.obj)
		self.addCleanup(bpy.data.objects.remove, second_target, do_unlink=True)
		bpy.context.view_layer.update()
		transforms = [obj.matrix_world.copy() for obj in (mesh, first_target, second_target)]
		counts = len(bpy.data.objects), len(bpy.data.collections)
		addon.strike_markers.Migrate()
		addon.strike_markers.Migrate()
		bpy.context.view_layer.update()
		self.assertEqual((len(bpy.data.objects), len(bpy.data.collections)), counts)
		self.assertEqual([obj.matrix_world for obj in (mesh, first_target, second_target)], transforms)
		self.assertEqual(set(first.key_collection.objects), {first_target})
		self.assertEqual(set(second.key_collection.objects), {second_target})
		self.assertIn(shared.name, first.key_collection.children)
		self.assertIn(shared.name, second.key_collection.children)
		self.assertIn(shared.name, external.children)
		self.assertNotIn(shared.name, rig.authoring_collection.children)
		self.assertEqual(addon.strike_surface.Meshes(first.surface), [mesh])

	def test_strike_side_bend_accepts_both_directions_through_export_validation(self):
		"""Signed torso bending survives Blender property assignment, runtime-parameter export and range validation."""
		# Exercise the generated angle property and the same export/validation path used by authored activities.
		activity = self.armature.rylogic_rig.activities.add()
		activity.type = "strike"
		params = activity.params_strike
		addon.strike_blend.Ensure(activity)
		sample = params.samples[0]
		fields = [field for field in addon.strike_blend.Fields() if field.name in ("side_bend", "windup_side_bend", "windup_lean", "follow_lean", "follow_side_bend")]
		for hand in ("left", "right"):
			# Hand mirroring must not clamp away either authored bend direction.
			params.hands = hand
			for angle in (-0.8, -0.4, 0, 0.4, 0.8):
				# Include both editor boundaries and unchanged positive/zero inputs.
				sample.side_bend = angle
				sample.windup_side_bend = -angle
				sample.windup_lean = angle
				sample.follow_lean = -angle
				sample.follow_side_bend = angle
				exported = addon.gait_desc.ActivityParams(activity)
				self.assertAlmostEqual(sample.side_bend, angle)
				self.assertAlmostEqual(exported["samples"][0]["side_bend"], angle)
				self.assertAlmostEqual(exported["samples"][0]["windup_side_bend"], -angle)
				self.assertAlmostEqual(exported["samples"][0]["windup_lean"], angle)
				self.assertAlmostEqual(exported["samples"][0]["follow_lean"], -angle)
				self.assertAlmostEqual(exported["samples"][0]["follow_side_bend"], angle)
				self.assertEqual(addon.activity_types.ValidateParams(fields, exported["samples"][0], activity.name), [])

	def test_strike_parameters_put_keys_before_sliders_and_hide_unused_hands(self):
		"""Keys follow Hands; angular controls have units and one-handed strikes do not show hand spacing."""
		# Record the actual shared parameter editor, not a second hand-maintained UI order.
		activity = self.armature.rylogic_rig.activities.add()
		activity.type = "strike"
		params = activity.params_strike
		addon.strike_blend.Ensure(activity)
		params.hands = "right"
		layout = Mock()
		layout.row.return_value = layout.column.return_value = layout
		addon.ui._DrawStrikeParams(layout, params)
		calls = [call.args[1] for call in layout.prop.call_args_list]
		self.assertEqual(calls[:3], ["hands", "bare_hands", "duration"])
		self.assertNotIn("spacing", calls)
		self.assertIn("counter_swing", calls)
		self.assertIn("striking_foot_offset", calls)
		self.assertIn("opposite_foot_offset", calls)
		self.assertNotIn("stagger", calls)
		order = [call[0] for call in layout.method_calls]
		self.assertLess(order.index("template_list"), order.index("column"))
		self.assertEqual(params.samples[0].bl_rna.properties["lean"].subtype, "ANGLE")
		self.assertEqual(calls[-3:], ["striking_foot_offset", "opposite_foot_offset", "counter_swing"])

		# Each row has one caption followed by the three independent phase sliders.
		grid = layout.grid_flow.return_value
		self.assertEqual(layout.grid_flow.call_args.kwargs["columns"], 4)
		self.assertEqual([call.kwargs["text"] for call in grid.label.call_args_list], ["", "Wind-up", "Contact", "Follow-through", "Fwd/Back", "Sideways", "Torso Twist", "Crouch"])
		self.assertEqual([call.args[1] for call in grid.prop.call_args_list], [
			"windup_lean", "lean", "follow_lean", "windup_side_bend", "side_bend", "follow_side_bend",
			"windup_twist", "twist", "follow_twist", "windup_crouch", "crouch", "follow_crouch",
		])
		self.assertTrue(all(call.kwargs["slider"] for call in grid.prop.call_args_list))
		params.hands = "both"
		layout.reset_mock()
		addon.ui._DrawStrikeParams(layout, params)
		calls = [call.args[1] for call in layout.prop.call_args_list]
		two_hand_grid = [call.args[1] for call in layout.grid_flow.return_value.prop.call_args_list]
		self.assertEqual(two_hand_grid[-3:], ["windup_spacing", "spacing", "follow_spacing"])
		self.assertFalse({"twist", "side_bend"} & set(two_hand_grid))
		self.assertNotIn("counter_swing", calls)
		self.assertFalse({"bare_hands", "striking_foot_offset", "opposite_foot_offset"} & set(calls))

		# Two fists need no tool library, even when the rig also has one-hand strikes.
		layout, sections = self._StrikeLayout()
		with patch.object(addon.strike_preview, "ToolCollections", side_effect=AssertionError("Unexpected tool lookup")):
			addon.ui.DrawStrike(layout, self.obj)
		self.assertNotIn("rylogic_strike_tool_setup", sections)

	def test_strike_blend_migrates_flat_controls_once(self):
		"""Existing tuned controls move into one sample without modifying keys or retaining a parallel editable representation."""
		# Emulate retired RNA fields exactly as a saved Blender document retains them.
		activity = self.armature.rylogic_rig.activities.add()
		activity.type = "strike"
		params = activity.params_strike
		params["lean"], params["side_bend"], params["stagger"] = 0.53, -0.32, 0.23
		params["twist"] = -0.33
		params["windup_lean"], params["max_stoop"] = 0.42, 0.6
		addon.strike_blend.Ensure(activity)
		self.assertEqual(len(params.samples), 1)
		self.assertAlmostEqual(params.samples[0].lean, 0.53)
		self.assertAlmostEqual(params.samples[0].windup_twist, -0.33)
		self.assertAlmostEqual(params.samples[0].follow_twist, -0.33)
		self.assertAlmostEqual(params.samples[0].side_bend, -0.32)
		self.assertAlmostEqual(params.samples[0].follow_lean, 0.53)
		self.assertAlmostEqual(params.samples[0].follow_side_bend, -0.32)
		self.assertAlmostEqual(params.samples[0].follow_crouch, params.samples[0].crouch)
		self.assertAlmostEqual(params.samples[0].windup_lean, -0.42)
		self.assertNotIn("max_stoop", params)
		self.assertAlmostEqual(params.samples[0].striking_foot_offset, -0.23)
		self.assertAlmostEqual(params.samples[0].opposite_foot_offset, 0.23)
		self.assertNotIn("stagger", params)
		self.assertNotIn("lean", params)
		params.samples[0].lean = 0.61
		addon.strike_blend.Ensure(activity)
		self.assertAlmostEqual(params.samples[0].lean, 0.61)
		exported = addon.gait_desc.ActivityParams(activity)
		self.assertNotIn("lean", exported)
		self.assertEqual(len(exported["samples"]), 1)
		self.assertEqual(set(exported["samples"][0]), {field.name for field in addon.strike_blend.Fields()} | {"poses"})
		self.assertNotIn("blend_mode", exported)

	def test_windup_motion_migration_preserves_independent_samples_once(self):
		"""Retained sample values and old implicit defaults keep their poses without repeated sign changes."""
		# Emulate two already-independent saved samples, one with an explicitly tuned backward lean.
		activity = self.armature.rylogic_rig.activities.add()
		activity.type = "strike"
		params = activity.params_strike
		params.blend_version = 2
		params.samples.add()["windup_lean"] = 0.37
		params.samples[0]["max_stoop"] = 0.9
		params.samples[0].spacing = 0.75
		params.samples.add()
		addon.strike_blend.Ensure(activity)
		self.assertEqual(params.samples[0].windup_spacing, 0.75)
		self.assertEqual(params.samples[0].follow_spacing, 0.75)
		self.assertEqual(params.samples[1].windup_spacing, params.samples[1].spacing)
		self.assertAlmostEqual(params.samples[0].windup_lean, -0.37)
		self.assertAlmostEqual(params.samples[1].windup_lean, -0.15)
		self.assertNotIn("max_stoop", params.samples[0])

		# Repeated preview/export preparation must retain edits made using the new forward-positive convention.
		params.samples[0].windup_lean = 0.62
		params.samples[0].windup_spacing = 0
		params.samples[0].follow_spacing = 3.25
		params.samples[0].windup_side_bend = -0.41
		addon.strike_blend.Ensure(activity)
		exported = addon.gait_desc.ActivityParams(activity)
		self.assertAlmostEqual(exported["samples"][0]["windup_lean"], 0.62)
		self.assertEqual(exported["samples"][0]["windup_spacing"], 0)
		self.assertEqual(exported["samples"][0]["follow_spacing"], 3.25)
		self.assertAlmostEqual(exported["samples"][0]["windup_side_bend"], -0.41)
		self.assertAlmostEqual(exported["samples"][1]["windup_side_bend"], 0)
		self.assertNotIn("max_stoop", exported["samples"][0])

	def test_followthrough_migration_preserves_each_sample_once(self):
		"""Existing samples retain their contact pose until their independent follow-through controls are edited."""
		# Saved samples may use either explicit contact values or RNA defaults.
		activity = self.armature.rylogic_rig.activities.add()
		activity.type = "strike"
		params = activity.params_strike
		params.blend_version = 2
		params.body_motion_version = 1
		first = params.samples.add()
		first.lean, first.side_bend, first.crouch = -0.46, 0.31, 0.24
		first.twist = -0.47
		params.samples.add()
		first = params.samples[0]
		addon.strike_blend.Ensure(activity)
		for sample in params.samples:
			self.assertAlmostEqual(sample.windup_twist, sample.twist)
			self.assertAlmostEqual(sample.follow_twist, sample.twist)
		self.assertAlmostEqual(first.follow_lean, -0.46)
		self.assertAlmostEqual(first.follow_side_bend, 0.31)
		self.assertAlmostEqual(first.follow_crouch, 0.24)
		self.assertAlmostEqual(params.samples[1].follow_lean, params.samples[1].lean)
		self.assertAlmostEqual(params.samples[1].follow_side_bend, params.samples[1].side_bend)
		self.assertAlmostEqual(params.samples[1].follow_crouch, params.samples[1].crouch)

		# Repeated preparation and export must preserve zero and negative authored overrides rather than recopying contact.
		first.follow_lean, first.follow_side_bend = 0, -0.62
		first.windup_twist, first.twist, first.follow_twist = 0, 0.25, -0.6
		first.follow_crouch, first.crouch = 0, 0.6
		first.lean, first.side_bend = 0.7, 0.2
		addon.strike_blend.Ensure(activity)
		exported = addon.gait_desc.ActivityParams(activity)["samples"]
		self.assertAlmostEqual(exported[0]["follow_lean"], 0)
		self.assertAlmostEqual(exported[0]["windup_twist"], 0)
		self.assertAlmostEqual(exported[0]["twist"], 0.25)
		self.assertAlmostEqual(exported[0]["follow_twist"], -0.6)
		self.assertAlmostEqual(exported[0]["follow_side_bend"], -0.62)
		self.assertAlmostEqual(exported[0]["follow_crouch"], 0)
		self.assertAlmostEqual(exported[1]["follow_lean"], 0.25)
		self.assertAlmostEqual(exported[1]["follow_crouch"], 0.08)

	def test_corner_key_survives_export_rewrites_and_sample_selection(self):
		"""Key interpolation belongs to the shared layout and survives edits without changing another key or saved transforms."""
		# Use real key objects and per-sample pose records rather than a standalone enum field.
		self._ContactTarget()
		activity = self.armature.rylogic_rig.activities[0]
		params = activity.params_strike
		keys = [addon.strike_path.Key(0, "body", (0, 0, 0.25), (0, 0, 0)), addon.strike_path.Key(params.contact, "strike", (0, 0, 0), (0, 0, 0), "corner")]
		addon.strike_tool.WriteKeys(self.obj, params, keys)
		self.assertEqual(addon.strike_tool.ReadKeys(params), keys)
		exported = addon.gait_desc.ActivityParams(activity)
		self.assertEqual([key["interpolation"] for key in exported["keys"]], ["smooth", "corner"])
		self.assertEqual(addon.activity_types.ValidateParams(addon.props.ACTIVITY_FIELDS["strike"], exported, "strike"), [])
		addon.strike_tool.WriteKeys(self.obj, params, addon.strike_tool.ReadKeys(params))
		self.assertEqual(params.keys[1].interpolation, "corner")
		params.keys[1].interpolation = "smooth"
		self.assertEqual(addon.strike_tool.ReadKeys(params)[1].interpolation, "smooth")
		self.assertEqual(addon.gait_desc.ActivityParams(activity)["keys"][1]["interpolation"], "smooth")

	def test_strike_blend_captures_independent_samples_and_restores_bookmark(self):
		"""Near/far captures own their body controls while keys/timing and source file remain shared."""
		# Use a complete patch fixture so capture/select exercise the actual target projection.
		self._ContactTarget()
		activity = self.armature.rylogic_rig.activities[0]
		surface = activity.surface
		params = activity.params_strike
		addon.strike_blend.Ensure(activity)
		initial = params.samples[0]
		initial.lean = 0.52
		initial_duration = params.duration
		initial_bookmark = initial.x, initial.y, initial.z
		self._ExtraTarget(-0.8)
		surface.target.location.y = -0.8
		surface.target.location.x += 0.25
		bpy.context.view_layer.update()
		self.assertTrue(self._PickSample(new_sample=True))
		self.assertEqual(len(params.samples), 2)
		second = params.samples[1]
		self.assertAlmostEqual(second.lean, 0.52)
		second.lean = 0.17
		self.assertAlmostEqual(initial.lean, 0.52)
		self.assertAlmostEqual(params.duration, initial_duration)
		self.assertEqual(params.active_samples, 1)
		with self.assertRaisesRegex(ValueError, "already occupies"):
			self._PickSample(new_sample=True)
		params.active_samples = 0
		self.assertLess((surface.target.location - Vector(initial_bookmark)).length, 1e-6)
		expected = addon.gait_desc.ActivityParams(activity)
		for index in (1, 0, 1, 0):
			# List selection alone restores both near/far bookmarks without copying or resetting any tuning.
			params.active_samples = index
			sample = params.samples[index]
			self.assertLess((surface.target.location - Vector((sample.x, sample.y, sample.z))).length, 1e-6)
			self.assertEqual(params.blend_mode, "EDIT")
			self.assertEqual(addon.gait_desc.ActivityParams(activity), expected)
		params.blend_mode = "PREVIEW"
		surface.target.location.x += 0.1
		addon.strike_surface.Sync(self.obj)
		self.assertAlmostEqual(initial.lean, 0.52)
		self.assertEqual((initial.x, initial.y, initial.z), initial_bookmark)
		self.assertEqual(bpy.ops.rylogic_rig.strike_remove_sample(), {"FINISHED"})
		self.assertEqual(len(params.samples), 1)
		with self.assertRaisesRegex(ValueError, "at least one"):
			addon.strike_blend.Remove(params)

	def test_strike_sample_selection_exits_blend_test_and_mode_restores_contact(self):
		"""Selection enters sample editing, while blend testing never overwrites the saved samples."""
		# Two real contact bookmarks distinguish a selected sample from a freely moved test target.
		self._ContactTarget()
		activity = self.armature.rylogic_rig.activities[0]
		surface, params = activity.surface, activity.params_strike
		addon.strike_blend.Ensure(activity)
		self._ExtraTarget(-0.8)
		surface.target.location.y = -0.8
		surface.target.location.x += 0.3
		self.assertTrue(self._PickSample(new_sample=True))
		params.samples[0].lean, params.samples[1].lean = 0.2, 0.7
		expected = addon.gait_desc.ActivityParams(activity)
		params.blend_mode = "PREVIEW"
		surface.target.location.z += 0.1
		params.active_samples = 0
		self.assertEqual(params.blend_mode, "EDIT")
		self.assertLess((surface.target.location - Vector((params.samples[0].x, params.samples[0].y, params.samples[0].z))).length, 1e-6)

		# Target selection remains a valid owning context, and returning to Edit restores all three saved coordinates.
		bpy.context.view_layer.objects.active = surface.target
		params.blend_mode = "PREVIEW"
		surface.target.location.y = -0.8
		surface.target.location.x += 0.1
		params.blend_mode = "EDIT"
		self.assertLess((surface.target.location - Vector((params.samples[0].x, params.samples[0].y, params.samples[0].z))).length, 1e-6)
		self.assertEqual(addon.gait_desc.ActivityParams(activity), expected)
		bpy.context.view_layer.objects.active = self.obj

	def test_strike_blend_survives_save_reload_in_one_activity(self):
		"""All samples and editor bookmarks persist together, without creating another action or activity."""
		# Save a disposable test document only; no authored production file participates in this check.
		activity = self.armature.rylogic_rig.activities.add()
		activity.type = "strike"
		activity.name = "Whole chop"
		addon.strike_blend.Ensure(activity)
		params = activity.params_strike
		params.samples[0].name = "High near"
		params.samples[0].lean = 0.21
		params.samples[0].windup_lean = 0.3
		params.samples[0].windup_side_bend = -0.2
		keys = [addon.strike_path.Key(time=0, frame="body", pos=(0.1, 0.2, 0.3), rot=(0, 0, 0)), addon.strike_path.Key(time=params.contact, frame="strike", pos=(0, 0, 0), rot=(1, 0, 0))]
		addon.strike_tool.WriteKeys(self.obj, params, keys)
		second = params.samples.add()
		second.name = "Low far"
		second.x, second.y, second.z = 0.1, -0.8, 0.2
		second.lean = 0.62
		second.windup_lean = -0.4
		second.windup_side_bend = 0.1
		second.has_surface = True
		for item, key in zip(params.keys, keys, strict=True):
			addon.strike_markers.WriteKey(self.obj, activity, second, item, second.poses.add(), key)
		second.poses[0].control.location.z += 0.4
		# Seed the saved highlight without invoking a UI selection on this export-only fixture.
		params["active_samples"] = 1
		params.blend_mode = "PREVIEW"
		expected = addon.gait_desc.ActivityParams(activity)
		object_name, armature_name = self.obj.name, self.armature.name
		with tempfile.TemporaryDirectory(prefix="strike_blend_") as folder:
			# Reload runs the ordinary migration handler and must not flatten or overwrite the saved blend.
			path = str(Path(folder) / "whole.blend")
			bpy.ops.wm.save_as_mainfile(filepath=path)
			bpy.ops.wm.open_mainfile(filepath=path)
			self.obj, self.armature = bpy.data.objects[object_name], bpy.data.armatures[armature_name]
			rig = self.armature.rylogic_rig
			self.assertEqual(len(rig.activities), 1)
			self.assertEqual(addon.gait_desc.ActivityParams(rig.activities[0]), expected)
			restored = rig.activities[0].params_strike
			self.assertEqual(restored.samples[1].name, "Low far")
			self.assertAlmostEqual(restored.samples[1].y, -0.8)
			self.assertEqual(restored.active_samples, 1)
			self.assertEqual(restored.blend_mode, "PREVIEW")
			self.assertNotEqual(addon.strike_tool.ReadKeys(restored, restored.samples[0]), addon.strike_tool.ReadKeys(restored, restored.samples[1]))
			self.assertNotEqual(restored.samples[0].poses[0].control, restored.samples[1].poses[0].control)
			self.assertEqual(set(rig.activities[0].key_collection.children), {sample.key_collection for sample in restored.samples})
			for sample in restored.samples:
				self.assertEqual(set(sample.key_collection.objects), {pose.control for pose in sample.poses})

	def test_sample_poses_copy_switch_edit_and_delete_independently(self):
		"""Sample selection changes the editable objects, not a mutable current-pose copy."""
		# Distinct controls expose both shared object pointers and outgoing-selection capture bugs.
		self._ContactTarget()
		activity = self.armature.rylogic_rig.activities[0]
		params = activity.params_strike
		keys = [addon.strike_path.Key(time=0, frame="body", pos=(0.1, 0.2, 0.3), rot=(0, 0, 0)), addon.strike_path.Key(time=params.contact, frame="strike", pos=(0, 0, 0), rot=(1, 0, 0))]
		addon.strike_tool.WriteKeys(self.obj, params, keys)
		params.samples[0].lean = 0.53
		original = addon.strike_tool.ReadKeys(params)
		control = params.samples[0].poses[0].control
		control.select_set(True)
		bpy.context.view_layer.objects.active = control
		activity.surface.target.location.x += 0.3
		self.assertTrue(self._PickSample(new_sample=True))
		self.assertEqual(addon.strike_tool.ReadKeys(params), original)
		other = params.samples[1].poses[0].control
		self.assertNotEqual(other, control)
		other.location.z += 0.4
		params.samples[1].lean = 0.2
		changed = addon.strike_tool.ReadKeys(params)
		params.active_samples = 0
		self.assertEqual(addon.strike_tool.ReadKeys(params), original)
		self.assertAlmostEqual(params.samples[0].lean, 0.53)
		self.assertFalse(control.hide_viewport)
		self.assertTrue(other.hide_viewport)
		bpy.context.view_layer.objects.active = control
		params.active_samples = 1
		self.assertEqual(bpy.context.active_object, other)
		self.assertEqual(addon.strike_tool.ReadKeys(params), changed)
		params.blend_mode = "PREVIEW"
		self.assertTrue(control.hide_viewport and other.hide_viewport)
		self.assertEqual(bpy.context.active_object, self.obj)
		params.blend_mode = "EDIT"
		self.assertEqual(addon.strike_tool.ReadKeys(params), changed)
		exported = addon.gait_desc.ActivityParams(activity)
		self.assertEqual(set(exported["keys"][0]), {"time", "frame"})
		self.assertNotEqual(exported["samples"][0]["poses"], exported["samples"][1]["poses"])
		self.assertFalse(hasattr(params.keys[0], "control"))
		name = other.name
		collection_name = params.samples[1].key_collection.name
		addon.strike_blend.Remove(params)
		self.assertNotIn(name, bpy.data.objects)
		self.assertNotIn(collection_name, bpy.data.collections)
		self.assertEqual(addon.strike_tool.ReadKeys(params), original)

	def test_sample_stagger_migration_preserves_each_stance_and_authored_controls(self):
		"""Retired per-sample staggering converts once without replacing keys or overwriting later edits."""
		# Distinct samples must retain their own tuning, names, selection and object-backed key transforms.
		self._ContactTarget()
		activity = self.armature.rylogic_rig.activities[0]
		params = activity.params_strike
		keys = [addon.strike_path.Key(time=0, frame="body", pos=(0.1, 0.2, 0.3), rot=(0, 0, 0)), addon.strike_path.Key(time=params.contact, frame="strike", pos=(0, 0, 0), rot=(1, 0, 0))]
		addon.strike_tool.WriteKeys(self.obj, params, keys)
		activity.surface.target.location.x += 0.1
		bpy.context.view_layer.update()
		self._PickSample(True)
		before = [[(pose.control.as_pointer(), tuple(pose.control.location), tuple(pose.control.rotation_quaternion)) for pose in sample.poses] for sample in params.samples]
		selected = params.active_samples
		for sample, stagger in zip(params.samples, (0.23, 0.37), strict=True):
			# Model a document saved with the previous generated RNA fields.
			sample["stagger"] = stagger
		addon.strike_markers.Migrate()
		for sample, stagger in zip(params.samples, (0.23, 0.37), strict=True):
			# One-time migration preserves the symmetric stance, but leaves no second editable representation.
			self.assertAlmostEqual(sample.striking_foot_offset, -stagger)
			self.assertAlmostEqual(sample.opposite_foot_offset, stagger)
			self.assertNotIn("stagger", sample)
		self.assertEqual(params.active_samples, selected)
		self.assertEqual([[(pose.control.as_pointer(), tuple(pose.control.location), tuple(pose.control.rotation_quaternion)) for pose in sample.poses] for sample in params.samples], before)
		params.samples[0].striking_foot_offset = -0.12
		params.samples[0].opposite_foot_offset = 0
		addon.strike_markers.Migrate()
		self.assertAlmostEqual(params.samples[0].striking_foot_offset, -0.12)
		self.assertEqual(params.samples[0].opposite_foot_offset, 0)
		self.assertAlmostEqual(params.samples[1].striking_foot_offset, -0.37)

	def test_signed_foot_offsets_export_independently(self):
		"""Each RNA slider retains forward/backward values without changing its companion foot control."""
		# Use the actual generated fields and ordinary native-parameter export.
		self._ContactTarget()
		activity = self.armature.rylogic_rig.activities[0]
		params = activity.params_strike
		keys = [addon.strike_path.Key(time=0, frame="body", pos=(0.1, 0.2, 0.3), rot=(0, 0, 0)), addon.strike_path.Key(time=params.contact, frame="strike", pos=(0, 0, 0), rot=(1, 0, 0))]
		addon.strike_tool.WriteKeys(self.obj, params, keys)
		sample = params.samples[0]
		sample.striking_foot_offset = sample.opposite_foot_offset = 0
		for name, other in (("striking_foot_offset", "opposite_foot_offset"), ("opposite_foot_offset", "striking_foot_offset")):
			# Endpoints and zero must survive Blender RNA and validation without moving the other foot's intended position.
			for offset in (-0.4, -0.17, 0, 0.4):
				setattr(sample, name, offset)
				exported = addon.gait_desc.ActivityParams(activity)
				self.assertAlmostEqual(getattr(sample, name), offset)
				self.assertAlmostEqual(exported["samples"][0][name], offset)
				self.assertEqual(exported["samples"][0][other], 0)
				self.assertNotIn("stagger", exported["samples"][0])
				self.assertEqual(addon.activity_types.ValidateParams(addon.props.ACTIVITY_FIELDS["strike"], exported, "strike"), [])
			setattr(sample, name, 0)

	def test_torso_twist_accepts_negative_sample_values(self):
		"""Blender retains and exports both torso-turn directions for either striking hand."""
		# Exercise the generated angle field and native-schema validation through ordinary sample export.
		self._ContactTarget()
		activity = self.armature.rylogic_rig.activities[0]
		params = activity.params_strike
		keys = [addon.strike_path.Key(time=0, frame="body", pos=(0.1, 0.2, 0.3), rot=(0, 0, 0)), addon.strike_path.Key(time=params.contact, frame="strike", pos=(0, 0, 0), rot=(1, 0, 0))]
		addon.strike_tool.WriteKeys(self.obj, params, keys)
		for hand in ("left", "right"):
			# Handedness mirrors the turn without restricting the authored sign.
			params.hands = hand
			for twist in (-1.0, -0.4, 0.0, 0.4, 1.0):
				# Preserve both endpoints and the unchanged positive/zero cases.
				params.samples[0].twist = twist
				exported = addon.gait_desc.ActivityParams(activity)
				self.assertAlmostEqual(params.samples[0].twist, twist)
				self.assertAlmostEqual(exported["samples"][0]["twist"], twist)
				self.assertEqual(addon.activity_types.ValidateParams(addon.props.ACTIVITY_FIELDS["strike"], exported, "strike"), [])

	def test_contact_forward_lean_accepts_negative_sample_values(self):
		"""Blender retains and exports backward contact lean instead of clamping it to zero."""
		# Exercise the generated RNA field and ordinary sample export, not just the description's numeric range.
		self._ContactTarget()
		activity = self.armature.rylogic_rig.activities[0]
		params = activity.params_strike
		keys = [addon.strike_path.Key(time=0, frame="body", pos=(0.1, 0.2, 0.3), rot=(0, 0, 0)), addon.strike_path.Key(time=params.contact, frame="strike", pos=(0, 0, 0), rot=(1, 0, 0))]
		addon.strike_tool.WriteKeys(self.obj, params, keys)
		for lean in (-1.0, -0.3, 0.0, 1.0):
			# The full signed range must survive the UI property and runtime-parameter validation unchanged.
			params.samples[0].lean = lean
			exported = addon.gait_desc.ActivityParams(activity)
			self.assertAlmostEqual(params.samples[0].lean, lean)
			self.assertAlmostEqual(exported["samples"][0]["lean"], lean)
			self.assertEqual(addon.activity_types.ValidateParams(addon.props.ACTIVITY_FIELDS["strike"], exported, "strike"), [])

	def test_sample_collections_adopt_flat_keys_without_changing_authored_objects(self):
		"""Existing sample keys adopt separate named collections without changing transforms, visibility or other memberships."""
		# Reproduce the flat activity collection used by documents saved before per-sample grouping.
		self._ContactTarget()
		activity = self.armature.rylogic_rig.activities[0]
		params = activity.params_strike
		keys = [addon.strike_path.Key(time=0, frame="body", pos=(0.1, 0.2, 0.3), rot=(0, 0, 0)), addon.strike_path.Key(time=params.contact, frame="strike", pos=(0, 0, 0), rot=(1, 0, 0))]
		addon.strike_tool.WriteKeys(self.obj, params, keys)
		activity.surface.target.location.x += 0.3
		self.assertTrue(self._PickSample(new_sample=True))
		params.samples[0].name, params.samples[1].name = "TopLeft - Near", "TopLeft - Far"
		addon.strike_markers.SyncActivityControls(self.obj)
		parent = activity.key_collection
		controls = [pose.control for sample in params.samples for pose in sample.poses]
		for sample in params.samples:
			for pose in sample.poses:
				parent.objects.link(pose.control)
			bpy.data.collections.remove(sample.key_collection)
		unrelated = bpy.data.collections.new("User key grouping")
		self.addCleanup(bpy.data.collections.remove, unrelated)
		bpy.context.scene.collection.children.link(unrelated)
		unrelated.objects.link(controls[0])
		controls[-1].hide_set(True)
		bpy.context.view_layer.update()
		transforms = [control.matrix_world.copy() for control in controls]
		names = [control.name for control in controls]
		poses = [addon.strike_tool.ReadKeys(params, sample) for sample in params.samples]

		# Migration is idempotent and only changes generated collection membership.
		addon.strike_markers.Migrate()
		collections = [sample.key_collection for sample in params.samples]
		counts = len(bpy.data.objects), len(bpy.data.collections)
		addon.strike_markers.Migrate()
		bpy.context.view_layer.update()
		self.assertEqual((len(bpy.data.objects), len(bpy.data.collections)), counts)
		self.assertEqual(set(parent.children), {*collections, activity.surface.collection})
		self.assertEqual(set(parent.objects), {activity.surface.target})
		self.assertEqual([collection.name for collection in collections], ["TopLeft - Near", "TopLeft - Far"])
		for sample in params.samples:
			self.assertEqual(set(sample.key_collection.objects), {pose.control for pose in sample.poses})
		self.assertEqual([control.matrix_world for control in controls], transforms)
		self.assertEqual([control.name for control in controls], names)
		self.assertEqual([addon.strike_tool.ReadKeys(params, sample) for sample in params.samples], poses)
		self.assertTrue(controls[-1].hide_get())
		self.assertIn(controls[0].name, unrelated.objects)

		# The ordinary editor timer follows renames without requiring preview playback or another selection.
		params.samples[1].name = "BottomRight - Far"
		addon.strike_preview.Tick()
		self.assertEqual(params.samples[1].key_collection, collections[1])
		self.assertEqual(collections[1].name, "BottomRight - Far")
		for index, (item, pose) in enumerate(zip(params.keys, params.samples[1].poses, strict=True)):
			self.assertEqual(pose.control.name, f"{index + 1} {activity.name} BottomRight - Far {'Hand' if item.frame == 'body' else 'Head'} Key {item.time:.1%}")
		self.assertEqual([pose.control.name for pose in params.samples[0].poses], names[:len(params.keys)])

		# Explicit activity deletion removes empty generated groups, never unrelated user collections.
		collection_names = [collection.name for collection in collections]
		parent_name = parent.name
		addon.strike_markers.RemoveActivity(activity)
		self.assertIn(parent_name, bpy.data.collections)
		self.assertEqual(set(parent.children), {activity.surface.collection})
		for name in collection_names:
			self.assertNotIn(name, bpy.data.collections)
		self.assertIn(unrelated.name, bpy.data.collections)

	def test_sample_key_names_sort_by_time_across_frames_and_close_phases(self):
		"""Alphabetical Outliner sorting follows the shared chronology, including double-digit counts and equal displayed percentages."""
		# Hand/Head labels and rounded phases must not override the shared key order.
		self._ContactTarget()
		activity = self.armature.rylogic_rig.activities[0]
		params = activity.params_strike
		times = (0, 0.1, 0.2, 0.3, 0.38, 0.4973, params.contact, params.contact + 0.000001, 0.7, 0.8, 0.9, 0.95)
		keys = [addon.strike_path.Key(time=time, frame="strike" if time == params.contact else "body", pos=(0, 0, 0), rot=(0, 0, 0)) for time in times]
		addon.strike_tool.WriteKeys(self.obj, params, keys)
		sample = params.samples[0]
		controls = [pose.control for pose in sample.poses]
		names = [control.name for control in controls]
		self.assertEqual(sorted(names), names)
		self.assertEqual(sorted(sample.key_collection.objects, key=lambda control: control.name), controls)
		self.assertIn("Head Key", names[6])
		self.assertIn("Hand Key", names[7])
		self.assertTrue(names[6].endswith("60.0%") and names[7].endswith("60.0%"))
		self.assertTrue(names[0].startswith("01 ") and names[-1].startswith("12 "))

	def test_shared_key_pose_migration_preserves_selected_objects_and_tuning(self):
		"""Legacy shared empties are retained for the selected sample and copied for the other samples once."""
		# Retired RNA fields remain raw ID properties after scripts are reloaded.
		activity = self.armature.rylogic_rig.activities.add()
		activity.type = "strike"
		params = activity.params_strike
		addon.strike_blend.Ensure(activity)
		params.samples[0].lean = 0.21
		params.samples.add().lean = 0.62
		params["active_samples"] = 1
		item = params.keys.add()
		item.time, item.frame = 0.3, "body"
		control = bpy.data.objects.new("Legacy shared key", None)
		bpy.context.scene.collection.objects.link(control)
		control.parent = self.obj
		control[addon.strike_markers.CONTROL_TAG] = True
		control.rotation_mode = "QUATERNION"
		control.location = (0.2, -0.3, 0.4)
		item["control"], item["control_version"] = control, 1
		addon.strike_markers.MigrateActivity(self.obj, activity)
		self.assertEqual(params.samples[1].poses[0].control, control)
		self.assertNotEqual(params.samples[0].poses[0].control, control)
		self.assertEqual(addon.strike_tool.ReadKeys(params, params.samples[0]), addon.strike_tool.ReadKeys(params, params.samples[1]))
		self.assertAlmostEqual(params.samples[0].lean, 0.21)
		self.assertAlmostEqual(params.samples[1].lean, 0.62)
		self.assertNotIn("control", item)
		count = len(bpy.data.objects)
		addon.strike_markers.MigrateActivity(self.obj, activity)
		self.assertEqual(len(bpy.data.objects), count)


if __name__ == "__main__":
	# Blender's own arguments must not be interpreted as unittest selectors.
	arguments = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
	result_path = None
	if "--result" in arguments:
		# Store-app launchers may discard stdout; retain the selected checks' outcome explicitly.
		index = arguments.index("--result")
		result_path = Path(arguments[index + 1])
		del arguments[index:index + 2]
	program = unittest.main(argv=[__file__, *arguments], exit=False)
	if result_path is not None:
		# Publish only after unittest has completed setup, assertions and cleanup.
		result_path.write_text(json.dumps({"success": program.result.wasSuccessful(), "tests": program.result.testsRun, "failures": [(str(test), text) for test, text in [*program.result.failures, *program.result.errors]], "pid": os.getpid()}), encoding="utf-8")
	if not program.result.wasSuccessful():
		raise RuntimeError("Selected rig draw checks failed")
