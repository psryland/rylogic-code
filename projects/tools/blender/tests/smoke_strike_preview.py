"""Run with background Blender: --python smoke_strike_preview.py -- --rig <blend> --tool <blend> --p3d <exe> --result <json>.

The original files are read only. The test exercises the real authored rig, linked pickaxe, native solver and editor lifecycle, without saving either asset.
Append --restart-only to check the panel's start, refresh and stop buttons with remembered operator properties.
Append --direct-keys-only to check live marker edits, native frame conversion and undo/redo.
Append --undo-only to check preview resumption and history without rerunning other authoring checks.
Append --insert-only to check direct key creation and selection without a guide.
Append --hand-controls-only to check grip editing with unchanged exported head-key semantics.
Append --actual-path-only to check achieved-path sampling and refresh after authoring edits.
Append --elbow-only to check constrained arm continuity across the contact surface.
Append --feet-only to check independent one-foot stance changes and history-independent planted foot poses.
Append --twist-only to check signed torso turns across all three phases and recovery for both striking hands.
Append --body-motion-only to check independent signed phase leans without automatic target-driven stooping.
Append --save-only to check that saving retains edited keys, sample tuning and the displayed native preview.
Append --limits-only to check temporary native limit bypass, evaluated-pose expansion and live range updates.
Append --loop-limits-only to check worst-phase navigation, stale scans and expansion using all unconstrained loop poses.
Append --playback-only to check reused stationary poses against fresh workers across scrubbing and live input changes.
Append --undo-granularity-only to check separate completed key transforms and body-motion edits while paused or looping.
Append --corners-only to compare Smooth/Corner native head goals with the Blender path across the production rig's full loop.
Append --tool-switch-only to change linked tools at the current phase without stopping paused or looping native preview.
Append --bare-hands-only to check Tear and switching a one-hand strike between fist and tool.
"""

import argparse
import importlib
import json
import os
from pathlib import Path
import sys
import tempfile
import time
import traceback
from types import SimpleNamespace
from unittest.mock import MagicMock, patch

import bpy
from mathutils import Matrix, Quaternion, Vector


def CheckPreviewRestart(addon, preview, rig_obj, executable):
	"""Exercise the panel's actual operator properties through repeated start, refresh and stop invocations."""
	# Record button properties from the real panel without requiring a foreground Blender window.
	ui = importlib.import_module(addon.__name__ + ".ui")
	bpy.context.preferences.addons[addon.__name__].preferences.p3d_path = executable
	last_properties = bpy.context.window_manager.operator_properties_last("rylogic_rig.strike_preview")
	last_properties.stop = True
	for label in ("Start Native Preview", "Refresh Preview", "Stop", "Start Native Preview", "Stop", "Start Native Preview", "Stop"):
		# Blender supplies remembered properties for anything the panel leaves unspecified.
		buttons = {}
		layout = MagicMock()
		layout.row.return_value = layout
		layout.column.return_value = layout
		layout.box.return_value = layout
		layout.panel.return_value = (layout, layout)

		def Record(identifier, **kwargs):
			"""Retain each preview button's explicitly assigned operator properties."""
			# Other panel operators need writable properties but are not invoked by this check.
			properties = SimpleNamespace()
			if identifier == "rylogic_rig.strike_preview":
				# Labels distinguish start, refresh and stop without duplicating their property assignments.
				properties.stop = last_properties.stop
				buttons[kwargs["text"]] = properties
			return properties

		layout.operator.side_effect = Record
		ui.DrawStrike(layout, rig_obj)
		assert bpy.ops.rylogic_rig.strike_preview("INVOKE_DEFAULT", **vars(buttons[label])) == {"FINISHED"}
		last_properties.stop = buttons[label].stop
		assert (preview.SESSION is not None) == (label != "Stop"), f"{label} reused the previous button's operation"
		if preview.SESSION is not None:
			# A live session must have a solved pose and a running native worker, not merely a non-null wrapper.
			assert preview.SESSION.sample and preview.SESSION.client.process.poll() is None


def CheckToolSwitch(addon, preview, rig_obj, executable):
	"""Switch tools through the real operator while preserving phase, playback, authored keys and preview restoration."""
	# Start bare-handed so the first link must also adopt a visual instance created after preview began.
	settings = rig_obj.data.rylogic_rig.strike
	settings.tool_instance = None
	settings.tool_frames = None
	params = addon.strike_tool.ActiveStrike(rig_obj)
	settings.time = 0.375
	preview.Start(bpy.context, rig_obj, executable)
	session = preview.SESSION
	client = session.client
	keys_before = [addon.strike_tool.ReadKeys(params, sample) for sample in params.samples]
	original_source = settings.tool_file, settings.tool_collection, settings.handle_collection
	with tempfile.TemporaryDirectory() as directory:
		# A second library supplies deliberately different grip/head dimensions without editing either production asset.
		model = bpy.data.collections.new("ToolSwitchModel")
		frames = bpy.data.collections.new("ToolSwitchFrames")
		for name, point in (("grip.main.L", (0.1, 0, 0.1)), ("grip.main.R", (-0.1, 0, 0.1)), ("head", (0, 0.05, 0.8))):
			marker = bpy.data.objects.new(name, None)
			marker.location = point
			frames.objects.link(marker)
		bpy.context.scene.collection.children.link(frames)
		bpy.context.view_layer.update()
		library = Path(directory) / "switch-tool.blend"
		bpy.data.libraries.write(str(library), {model, frames})
		alternate_source = str(library), model.name, frames.name
		for playing, source in ((False, original_source), (False, alternate_source), (True, original_source), (True, alternate_source)):
			# Linking must solve the unchanged phase immediately, not advance playback by the library-loading delay.
			session.playing = playing
			old_clock = session.clock = time.monotonic() - 60
			phase = settings.time
			before, _ = session.Request()
			settings.tool_file, settings.tool_collection, settings.handle_collection = source
			assert bpy.ops.rylogic_rig.strike_link_tool() == {"FINISHED"}
			assert preview.SESSION is session and session.client is client, "Link Tool stopped or restarted Native Preview"
			assert client.process.poll() is None
			assert session.playing == playing and settings.time == phase and session.last_time == phase
			assert session.clock >= old_clock + 60, "Tool loading time remained in the playback clock"
			request, grip = session.Request()
			assert request["tool"] != before.get("tool"), "The native tool dimensions did not change"
			if source == alternate_source:
				assert abs(request["tool"]["position"][2] - 0.7) < 1e-5
			expected = preview.Frame(session.sample["hands"][0]["hold"]) @ grip.inverted()
			assert max(abs(settings.tool_instance.matrix_world[row][column] - expected[row][column]) for row in range(4) for column in range(4)) < 1e-5
			for sample, old_keys in zip(params.samples, keys_before, strict=True):
				# Grip rebinding may move editing origins, but cannot rewrite any sample's authored head poses.
				for key, old in zip(addon.strike_tool.ReadKeys(params, sample), old_keys, strict=True):
					assert (key.time, key.frame, key.interpolation) == (old.time, old.frame, old.interpolation)
					assert max(abs(a - b) for a, b in zip((*key.pos, *key.rot), (*old.pos, *old.rot), strict=True)) < 1e-5

		# A selected Body key rebinds with the tool, which is not a user edit, so the next timer tick must keep the scrubbed phase.
		from_key = next(index for index, item in enumerate(params.keys) if item.frame == "body")
		control = addon.strike_blend.Selected(params).poses[from_key].control
		bpy.context.view_layer.objects.active = control
		session.playing = False
		preview.Update()
		scrubbed = (params.keys[from_key].time + 0.5) % 1.0
		for source in (original_source, alternate_source):
			# Each switch changes the grip offset, so every Body control is rebound.
			settings.time = scrubbed
			settings.tool_file, settings.tool_collection, settings.handle_collection = source
			assert bpy.ops.rylogic_rig.strike_link_tool() == {"FINISHED"}
			preview.Update()
			assert settings.time == scrubbed, "Tool rebinding was treated as an edit of the selected key"
		bpy.context.view_layer.objects.active = rig_obj
		# Stop must restore instances first linked during preview as well as the original skeleton and action state.
		originals = json.loads(rig_obj[preview.RESTORE_KEY])["objects"]
		assert originals
		preview.Stop()
		for name, matrix in originals:
			assert max(abs(bpy.data.objects[name].matrix_world[row][column] - matrix[row][column]) for row in range(4) for column in range(4)) < 1e-5

		# Invalid replacement metadata must report failure and clean up rather than display an obsolete solved pose.
		preview.Start(bpy.context, rig_obj, executable)
		settings.handle_collection = "MissingToolFrames"
		try:
			addon.operators.RYLOGIC_OT_strike_link_tool.Run(None, bpy.context, rig_obj)
		except ValueError as error:
			assert "Choose existing model and handle-frame collection names" in str(error)
		else:
			raise AssertionError("Invalid replacement tool was accepted")
		assert preview.SESSION is None and preview.RESTORE_KEY not in rig_obj
	return {"success": True, "tool_switches": 4, "same_worker": True, "phase_and_playback_preserved": True, "head_keys_preserved": True, "late_link_restored": True, "invalid_tool_reports_and_stops": True}


def CheckPlayback(preview, rig_obj, executable):
	"""Compare retained native preparation with fresh workers across independent phases and authoring revisions."""
	# A fresh process is the reference for each configuration, so the reused worker cannot conceal stale native state.
	preview.Start(bpy.context, rig_obj, executable)
	assert preview.SESSION is not None, preview.STATUS
	client = preview.SESSION.client
	request = json.loads(preview.SESSION.signature)
	request.update(times=[], goal_times=[0, 0.6])
	phases = [0.6, 0.1, 0.95, 0, 0.6]
	comparisons = 0
	for revision in range(6):
		# Change every prepared input independently, including rig limits and the selected activity's sample controls.
		match revision:
			case 1:
				request["target"]["position"][0] += 0.08
			case 2:
				request["tool"]["position"][2] += 0.03
			case 3:
				params = next(item["params"] for item in request["gait"]["activities"] if item["name"] == request["activity"])
				params["samples"][0]["follow_lean"] -= 0.1
			case 4:
				for bone in request["rig"]["bones"]:
					bone.pop("limit", None)
			case 5:
				request["activity"] = next(item["name"] for item in request["gait"]["activities"] if item["type"] == "strike" and item["name"] != request["activity"])
		reference = preview.native_preview.Client([executable, "-PreviewActivity"], timeout_s=10)
		try:
			# Goal-only evaluation must not prevent later preparation, nor acquire history from earlier full solves.
			request["times"] = []
			assert client.Request(request) == reference.Request(request)
			request["times"] = phases
			expected = reference.Request(request)
			for phase, sample in zip(phases, expected["samples"], strict=True):
				request["times"] = [phase]
				actual = client.Request(request)
				assert actual["samples"] == [sample], (revision, phase)
				assert actual["goals"] == expected["goals"] and actual["blend"] == expected["blend"]
				comparisons += 1
			request["times"] = list(reversed(phases))
			assert client.Request(request)["samples"] == list(reversed(expected["samples"]))
			request["times"] = []
			assert client.Request(request)["goals"] == expected["goals"]
			bad_phase = json.loads(json.dumps(request))
			bad_phase["target"]["position"][2] += 0.01
			bad_phase["times"] = [1]
			try:
				client.Request(bad_phase)
				raise AssertionError("Invalid phase was accepted after a configuration change")
			except ValueError as error:
				assert "[0,1)" in str(error), str(error)
			assert client.Request(request)["goals"] == expected["goals"]
			bad = {**request, "activity": "missing-preview-activity"}
			try:
				client.Request(bad)
				raise AssertionError("Invalid activity reused the previous prepared state")
			except ValueError as error:
				assert "Unknown preview activity" in str(error), str(error)
			assert client.Request(request)["goals"] == expected["goals"]
		finally:
			# Every reference process belongs to this one disposable check.
			reference.Close()
	return {"success": True, "independent_pose_comparisons": comparisons, "live_configurations": 6, "reverse_scrubbing": True, "invalid_configuration_recovery": True}


def CheckGoalSampling(preview, settings):
	"""Compare goal-only sampling with full production solves across the cycle and changed targets."""
	# Use the full solve as the reference; lightweight samples must preserve both torso frames and head goals.
	request = json.loads(preview.SESSION.signature)
	times = [index / 96 for index in range(96)]
	request.update(times=times, goal_times=[])
	full = preview.SESSION.client.Request(request)
	request.update(times=[], goal_times=times)
	goals = preview.SESSION.client.Request(request)
	assert not goals["samples"] and not full["goals"]
	assert len(goals["goals"]) == len(full["samples"]) == len(times)
	for expected, actual in zip(full["samples"], goals["goals"], strict=True):
		assert set(actual) == {"heads", "body", "strike"}, "Overlay sampling transferred solved skeleton data"
		assert len(actual["heads"]) == len(expected["hands"])
		for expected_frame, actual_frame in [*zip((hand["goal"] for hand in expected["hands"]), actual["heads"]), (expected["body"], actual["body"]), (expected["strike"], actual["strike"])]:
			expected_matrix, actual_matrix = preview.Frame(expected_frame), preview.Frame(actual_frame)
			assert (expected_matrix.translation - actual_matrix.translation).length < 3e-5
			assert expected_matrix.to_quaternion().rotation_difference(actual_matrix.to_quaternion()).angle < 1e-3
	full_bytes = len(json.dumps(full, separators=(",", ":")))
	goal_bytes = len(json.dumps(goals, separators=(",", ":")))
	assert goal_bytes < full_bytes

	# The lightweight path has the same time domain and leaves its worker usable after a rejected request.
	for value in (-0.01, 1.0):
		request["goal_times"] = [value]
		try:
			preview.SESSION.client.Request(request)
			raise AssertionError("Goal-only sampling accepted an invalid phase")
		except ValueError as error:
			assert "[0,1)" in str(error), str(error)
	request["goal_times"] = [settings.time]
	assert preview.SESSION.client.Request(request)["goals"]
	return {"full_response_bytes": full_bytes, "goal_response_bytes": goal_bytes}


def CheckUndoGranularity(preview, strike_tool, rig_obj, executable):
	"""Undo and redo each completed key transform or body-control edit without manual per-edit checkpoints."""
	# Snapshot authored inputs only; native preview poses and playback time are temporary display state.
	rig_name = rig_obj.name
	rig = rig_obj.data.rylogic_rig
	activity_index = rig.active_activity
	sample_index = strike_tool.ActiveStrike(rig_obj).active_samples

	def Snapshot():
		"""Read current authored values after Blender may have replaced every RNA wrapper."""
		# Only stable datablock identity and collection indices survive real undo.
		current = bpy.data.objects[rig_name]
		params = current.data.rylogic_rig.activities[activity_index].params_strike
		return (strike_tool.ReadKeys(params), params.samples[sample_index].lean)

	for playing in (False, True):
		# Ordinary Blender operators own each completed edit; the fixture initializes history only once per case.
		current = bpy.data.objects[rig_name]
		params = current.data.rylogic_rig.activities[activity_index].params_strike
		control = params.samples[sample_index].poses[0].control
		for obj in bpy.context.selected_objects:
			obj.select_set(False)
		control.select_set(True)
		bpy.context.view_layer.objects.active = control
		preview.Start(bpy.context, current, executable)
		preview.SESSION.playing = playing
		bpy.ops.ed.undo_push(message="Before independent strike edits")
		states = [Snapshot()]
		for offset in (0.01, 0.02):
			# Consecutive edits to the same key must not merge into one undo context.
			assert bpy.ops.transform.translate("EXEC_DEFAULT", True, value=(0, 0, offset), orient_type="GLOBAL") == {"FINISHED"}
			preview.Tick()
			states.append(Snapshot())
		assert bpy.ops.transform.rotate("EXEC_DEFAULT", True, value=0.1, orient_axis="Z", orient_type="LOCAL") == {"FINISHED"}
		preview.Tick()
		states.append(Snapshot())
		path = f"scene.objects[{rig_name!r}].data.rylogic_rig.activities[{activity_index}].params_strike.samples[{sample_index}].lean"
		for value in (-0.2, 0.4):
			# This built-in undoable RNA assignment models one completed property-button edit, not intermediate drag updates.
			assert bpy.ops.wm.context_set_float("EXEC_DEFAULT", True, data_path=path, value=value) == {"FINISHED"}
			preview.Tick()
			states.append(Snapshot())
		assert all(before != after for before, after in zip(states, states[1:]))
		for operation, expected_states in ((bpy.ops.ed.undo, list(reversed(states[:-1]))), (bpy.ops.ed.redo, states[1:])):
			# Resume the real native preview between history operations, as the event-loop timer does interactively.
			for index, expected in enumerate(expected_states):
				assert operation() == {"FINISHED"}
				assert Snapshot() == expected, (playing, operation.idname(), index, Snapshot(), expected)
				preview.Tick()
				assert preview.SESSION is not None, preview.STATUS
				assert preview.SESSION.playing == playing
				assert Snapshot() == expected
		preview.Stop()
	return {"success": True, "edits_per_mode": 5, "modes": ["paused", "looping"], "undo_redo_transitions": 20}


def CheckUndoPreview(preview, strike_tool, rig_obj, executable):
	"""Exercise automatic transform history, preview resumption and explicit stop intent against the real native worker."""
	# Record only stable identifiers across history replacement; the fixture must not hide stale-RNA errors either.
	preview.Stop()
	rig_name = rig_obj.name
	rig_id = rig_obj.session_uid
	original_activity = rig_obj.data.rylogic_rig.active_activity
	bpy.context.preferences.edit.use_global_undo = True
	for rotate in (False, True):
		# A reflected right-hand parent makes rotation history a distinct case from an ordinary location edit.
		rig_obj = bpy.data.objects[rig_name]
		params = strike_tool.ActiveStrike(rig_obj)
		params.hands = "right"
		index = next(i for i, key in enumerate(params.keys) if key.frame == "body")
		for obj in bpy.context.selected_objects:
			obj.select_set(False)
		control = params.samples[params.active_samples].poses[index].control
		bpy.context.view_layer.objects.active = control
		control.select_set(True)
		preview.Start(bpy.context, rig_obj, executable)
		preview.Tick()
		preview.SESSION.ignore_limits = rotate
		preview.Update()
		before = strike_tool.ReadKeys(params)
		bpy.ops.ed.undo_push(message="Before automatic key transform")
		if rotate:
			assert bpy.ops.transform.rotate("EXEC_DEFAULT", True, value=0.1, orient_axis="Z", orient_type="GLOBAL", center_override=tuple(control.matrix_world.translation)) == {"FINISHED"}
		else:
			assert bpy.ops.transform.translate("EXEC_DEFAULT", True, value=(0, 0, 0.02), orient_type="GLOBAL") == {"FINISHED"}
		after = strike_tool.ReadKeys(params)
		assert after[index] != before[index]
		preview.Tick()

		# Resume between every operation: restarting must not add undo entries or discard Blender's redo stack.
		for operation, expected in ((bpy.ops.ed.undo, before), (bpy.ops.ed.redo, after), (bpy.ops.ed.undo, before), (bpy.ops.ed.redo, after)):
			worker = preview.SESSION.client
			assert operation() == {"FINISHED"}
			rig_obj = bpy.data.objects[rig_name]
			assert rig_obj.session_uid == rig_id
			assert strike_tool.ReadKeys(strike_tool.ActiveStrike(rig_obj)) == expected
			assert preview.SESSION is None and worker.process.poll() is not None
			assert preview.RESTORE_KEY not in rig_obj
			preview.Tick()
			assert preview.SESSION is not None, preview.STATUS
			assert preview.SESSION.ignore_limits == rotate
			assert preview.SESSION.armature == rig_obj and preview.SESSION.client.process.poll() is None
			assert strike_tool.ReadKeys(strike_tool.ActiveStrike(rig_obj)) == expected
			for bone in preview.SESSION.sample["bones"]:
				actual = rig_obj.matrix_world @ rig_obj.pose.bones[bone["name"]].matrix
				assert (actual.translation - preview.Frame(bone).translation).length < 2e-5, ("Resumed displayed bone", bone["name"])
			_, head = preview.ToolFrames(rig_obj, strike_tool.ActiveStrike(rig_obj).hands)
			assert ((rig_obj.data.rylogic_rig.strike.tool_instance.matrix_world @ head).translation - Vector(preview.SESSION.sample["hands"][0]["head"]["position"])).length < 2e-5

	# Rapid undo/redo can precede a timer tick; only the final restored state should be previewed.
	bpy.ops.ed.undo()
	bpy.ops.ed.redo()
	rig_obj = bpy.data.objects[rig_name]
	preview.Tick()
	assert preview.SESSION is not None, preview.STATUS
	assert strike_tool.ReadKeys(strike_tool.ActiveStrike(rig_obj)) == after

	# Stopping while a resume is queued cancels it, and traversing old preview snapshots must not re-enable a stopped session.
	bpy.ops.ed.undo()
	preview.Stop()
	preview.Tick()
	assert preview.SESSION is None
	bpy.ops.ed.redo()
	preview.Tick()
	assert preview.SESSION is None
	rig_obj = bpy.data.objects[rig_name]
	assert preview.RESTORE_KEY not in rig_obj

	# History can change the active activity as well as a pose; follow the restored valid strike on the same rig.
	rig = rig_obj.data.rylogic_rig
	other_activity = next(i for i, activity in enumerate(rig.activities) if i != original_activity and activity.type == "strike" and activity.params_strike.hands in ("left", "right"))
	rig.active_activity = other_activity
	bpy.ops.ed.undo_push(message="Other active strike")
	rig.active_activity = original_activity
	bpy.ops.ed.undo_push(message="Original active strike")
	preview.Start(bpy.context, rig_obj, executable)
	bpy.ops.ed.undo()
	preview.Tick()
	rig_obj = bpy.data.objects[rig_name]
	assert preview.SESSION is not None, preview.STATUS
	assert preview.SESSION.activity == rig_obj.data.rylogic_rig.activities[other_activity].name
	bpy.ops.ed.redo()
	preview.Tick()
	rig_obj = bpy.data.objects[rig_name]
	assert preview.SESSION is not None, preview.STATUS
	assert preview.SESSION.activity == rig_obj.data.rylogic_rig.activities[original_activity].name

	# Rig names are undoable too; resumption must resolve the same datablock by its stable UID rather than by its previous name.
	preview.Stop()
	bpy.ops.ed.undo_push(message="Original rig name")
	rig_obj.name = rig_name + ".undo-check"
	bpy.ops.ed.undo_push(message="Renamed rig")
	preview.Start(bpy.context, rig_obj, executable)
	bpy.ops.ed.undo()
	preview.Tick()
	assert preview.SESSION is not None, preview.STATUS
	assert preview.SESSION.armature.session_uid == rig_id and preview.SESSION.armature.name == rig_name
	bpy.ops.ed.redo()
	preview.Tick()
	assert preview.SESSION is not None, preview.STATUS
	assert preview.SESSION.armature.session_uid == rig_id and preview.SESSION.armature.name == rig_name + ".undo-check"
	bpy.ops.ed.undo()
	preview.Tick()
	rig_obj = bpy.data.objects[rig_name]
	assert preview.SESSION is not None, preview.STATUS

	# A failed restart reports the restored document's problem once, with no stale pose or worker left active.
	preview.Stop()
	rig = rig_obj.data.rylogic_rig
	inactive = next(i for i, activity in enumerate(rig.activities) if activity.type != "strike")
	rig.active_activity = inactive
	bpy.ops.ed.undo_push(message="Non-strike activity")
	rig.active_activity = original_activity
	bpy.ops.ed.undo_push(message="Strike activity")
	preview.Start(bpy.context, rig_obj, executable)
	bpy.ops.ed.undo()
	preview.Tick()
	rig_obj = bpy.data.objects[rig_name]
	assert preview.SESSION is None and "Cannot resume Native Preview" in preview.STATUS
	assert preview.RESTORE_KEY not in rig_obj
	status = preview.STATUS
	preview.Tick()
	assert preview.STATUS == status and preview.SESSION is None
	bpy.ops.ed.redo()
	rig_obj = bpy.data.objects[rig_name]
	preview.Tick()
	assert preview.SESSION is None, "A failed restart was retried without an explicit Start"
	preview.Start(bpy.context, rig_obj, executable)

	# Save/load cancel queued resumption and persist authored state only, even before the next timer turn.
	bpy.ops.ed.undo()
	assert preview.SESSION is None
	with tempfile.TemporaryDirectory(prefix="strike_undo_smoke_") as folder:
		path = str(Path(folder) / "stopped-preview.blend")
		bpy.ops.wm.save_as_mainfile(filepath=path)
		preview.Tick()
		assert preview.SESSION is None and not preview.STATUS
		bpy.ops.wm.open_mainfile(filepath=path)
		preview.Tick()
		rig_obj = bpy.data.objects[rig_name]
		assert preview.SESSION is None and preview.RESTORE_KEY not in rig_obj
	rig_obj.data.rylogic_rig.active_activity = original_activity
	preview.Start(bpy.context, rig_obj, executable)
	return rig_obj


def CheckSavePreview(addon, preview, strike_tool, rig_obj, executable):
	"""Preserve edited sample inputs and native display through real saves and a disposable file reload."""
	# Save only disposable copies; the authored Mind and tool documents remain read-only.
	preview.Start(bpy.context, rig_obj, executable)
	authored = json.loads(rig_obj[preview.RESTORE_KEY])
	rig_name = rig_obj.name
	params = strike_tool.ActiveStrike(rig_obj)
	settings = rig_obj.data.rylogic_rig.strike
	saves = 0
	with tempfile.TemporaryDirectory(prefix="strike_save_smoke_") as folder:
		for hand in ("right", "left"):
			# Body and Strike editing origins exercise both grip offsets and mirrored world placements.
			params.hands = hand
			preview.Update()
			for frame in ("body", "strike"):
				# Use Blender's actual transform operator before saving, just as an author does.
				index = next(i for i, key in enumerate(params.keys) if key.frame == frame)
				for obj in bpy.context.selected_objects:
					obj.select_set(False)
				control = params.samples[params.active_samples].poses[index].control
				control.select_set(True)
				bpy.context.view_layer.objects.active = control
				assert bpy.ops.transform.translate("EXEC_DEFAULT", value=(0.012, -0.017, 0.023), orient_type="GLOBAL") == {"FINISHED"}
				preview.Tick()
				settings.time = 0.5 * (params.windup + params.contact)
				preview.SESSION.ignore_limits = frame == "strike"
				preview.Update()
				preview.SESSION.path_changed_at = time.monotonic() - 1
				while len(preview.SESSION.actual_path) != strike_tool.PATH_SAMPLES:
					preview.SESSION.RefreshActualPath()
				activity = rig_obj.data.rylogic_rig.activities[rig_obj.data.rylogic_rig.active_activity]
				expected = addon.gait_desc.ActivityParams(activity)
				path = [tuple(point) for point in preview.SESSION.path]
				actual_path = [tuple(point) for point in preview.SESSION.actual_path]
				sample = preview.SESSION.sample
				phase = settings.time
				world = [pose.control.matrix_world.copy() for pose in params.samples[params.active_samples].poses]
				file_path = str(Path(folder) / f"{hand}-{frame}.blend")
				bpy.ops.wm.save_as_mainfile(filepath=file_path)
				assert addon.gait_desc.ActivityParams(activity) == expected, "Saving changed authored sample inputs"
				assert preview.SESSION is not None and preview.SESSION.ignore_limits == (frame == "strike"), "Saving lost the preview's limit-bypass setting"
				preview.Tick()
				assert preview.SESSION is not None, "Saving stopped Native Preview and replaced the path with its rest-pose approximation"
				assert settings.time == phase, "Saving jumped to the selected key instead of retaining the preview time"
				assert preview.SESSION.sample == sample, "Saving changed the native pose"
				assert [tuple(point) for point in preview.SESSION.path] == path, "Saving changed the native goal path"
				assert [tuple(point) for point in preview.SESSION.actual_path] == actual_path, "Saving discarded the achieved trajectory"
				for pose, before in zip(params.samples[params.active_samples].poses, world, strict=True):
					assert max(abs(pose.control.matrix_world[row][column] - before[row][column]) for row in range(4) for column in range(4)) < 1e-5, "Saving moved an editable key"
				saves += 1

		# Saving must preserve playback intent too, without advancing the phase while writing the file.
		preview.SESSION.playing = preview.SESSION.touring = True
		preview.SESSION.tour_index = 2
		bpy.ops.wm.save_as_mainfile(filepath=file_path)
		assert preview.SESSION is not None and preview.SESSION.playing and preview.SESSION.touring
		assert preview.SESSION.tour_index == 2 and settings.time == phase
		preview.SESSION.playing = preview.SESSION.touring = False

		# A real write failure must not strand the rig in its suspended authored pose.
		blocked_path = Path(folder) / "blocked.blend"
		blocked_path.mkdir()
		try:
			bpy.ops.wm.save_as_mainfile(filepath=str(blocked_path))
		except RuntimeError:
			preview.Tick()
		else:
			raise AssertionError("The invalid save destination unexpectedly succeeded")
		assert preview.SESSION is not None and preview.SESSION.sample == sample, preview.STATUS

		# Loading a saved file restores authored data, never a transient preview snapshot or implicit worker.
		bpy.ops.wm.open_mainfile(filepath=file_path)
		rig_obj = bpy.data.objects[rig_name]
		bpy.context.view_layer.objects.active = rig_obj
		assert preview.SESSION is None and preview.RESTORE_KEY not in rig_obj
		assert (rig_obj.animation_data.action.name if rig_obj.animation_data and rig_obj.animation_data.action else None) == authored["action"]
		assert all(rig_obj.data.bones[name].use_connect == connected for name, connected in authored["connected"])
		for name, matrix in authored["pose"].items():
			assert max(abs(rig_obj.pose.bones[name].matrix_basis[row][column] - matrix[row][column]) for row in range(4) for column in range(4)) < 1e-6, "The file saved a native preview bone pose"
		activity = rig_obj.data.rylogic_rig.activities[rig_obj.data.rylogic_rig.active_activity]
		assert addon.gait_desc.ActivityParams(activity) == expected, "The saved file lost sample tuning or key edits"
		bpy.ops.wm.save_as_mainfile(filepath=file_path)
		preview.Tick()
		assert preview.SESSION is None, "Saving an inactive preview started it implicitly"
		preview.Start(bpy.context, rig_obj, executable)
		assert [tuple(point) for point in preview.SESSION.path] == path, "Reloading changed the saved native goal path"
	return {"success": True, "saves": saves + 1, "sample_inputs_preserved": True, "preview_pose_and_path_preserved": True, "playback_intent_preserved": True, "failed_save_recovers": True, "reload_preserves_edits": True, "authored_pose_saved": True}, rig_obj


def CheckDirectKeys(addon, preview, strike_tool, rig_obj, executable):
	"""Exercise real empty transforms, native preview, automatic transform undo and disposable file persistence."""
	# All checks use isolated source copies in this Blender process, never the interactive document.
	markers = addon.strike_markers
	preview.Start(bpy.context, rig_obj, executable)
	settings = rig_obj.data.rylogic_rig.strike
	params = strike_tool.ActiveStrike(rig_obj)
	# Save/reopen can discard unused linked tool variants; generated local controls must retain their identities and ownership.
	object_names = {obj.name for obj in bpy.data.objects if obj.library is None}
	collection_name = settings.key_collection.name
	assert collection_name.startswith("Blend Spaces")
	collections = [activity.key_collection for activity in rig_obj.data.rylogic_rig.activities if activity.params_strike.keys]
	assert len({collection.as_pointer() for collection in collections}) == len(collections)
	assert not settings.key_collection.objects, "Different activities' keys remain mixed in the root"
	assert not hasattr(bpy.types, "RYLOGIC_GGT_strike_keys"), "Superseded gizmos are still registered"
	assert all(name not in params.keys[0].bl_rna.properties for name in markers.POSE_FIELDS), "Two pose stores remain"
	assert all(item.control.type == "EMPTY" and item.control.empty_display_type == "PLAIN_AXES" and item.control.empty_display_size <= 0.04 for item in params.samples[params.active_samples].poses)
	for activity in rig_obj.data.rylogic_rig.activities:
		if activity.params_strike.keys:
			assert activity.key_collection.name in settings.key_collection.children
			for sample in activity.params_strike.samples:
				assert sample.key_collection.name in activity.key_collection.children
				assert all(item.control.name in sample.key_collection.objects and activity.name in item.control.name for item in sample.poses)
	assert all(item.control.hide_viewport for activity in rig_obj.data.rylogic_rig.activities if activity != rig_obj.data.rylogic_rig.activities[rig_obj.data.rylogic_rig.active_activity] for sample in activity.params_strike.samples for item in sample.poses)

	# Move an existing control back to the old flat layout; migration must regroup that exact object without changing its inputs.
	activity = rig_obj.data.rylogic_rig.activities[rig_obj.data.rylogic_rig.active_activity]
	control = params.samples[params.active_samples].poses[0].control
	identity, authored = control.as_pointer(), strike_tool.ReadKeys(params)
	settings.key_collection.objects.link(control)
	params.samples[params.active_samples].key_collection.objects.unlink(control)
	params.samples[params.active_samples].poses[0].control.hide_set(True)
	markers.Migrate()
	assert control.as_pointer() == identity and strike_tool.ReadKeys(params) == authored
	assert control.name not in settings.key_collection.objects and control.name in params.samples[params.active_samples].key_collection.objects
	assert params.samples[params.active_samples].poses[0].control.hide_get(), "Activity filtering replaced the user's ordinary Hide state"
	params.samples[params.active_samples].poses[0].control.hide_set(False)

	checked = []
	sampling = []
	requests = MagicMock(wraps=preview.SESSION.client.Request)
	preview.SESSION.client.Request = requests
	for hands in ("right", "left"):
		# Parent placement and mirroring must not alter any authored pose components.
		unplaced = strike_tool.ReadKeys(params)
		params.hands = hands
		preview.Update()
		assert all((Vector(actual.pos) - Vector(expected.pos)).length < 2e-6 and Quaternion(addon.strike_path.FromRotationVector(actual.rot)).rotation_difference(Quaternion(addon.strike_path.FromRotationVector(expected.rot))).angle < 1e-3 for actual, expected in zip(strike_tool.ReadKeys(params), unplaced, strict=True))

		# Both mirroring directions must retain the full solver's goals, including at a lower, farther target.
		sampling.append(CheckGoalSampling(preview, settings))
		surface = addon.strike_surface.Settings(rig_obj)
		target = surface.target.matrix_world.copy()
		surface.target.location += Vector((0.08, -0.07, -0.06))
		bpy.context.view_layer.update()
		preview.Tick()
		sampling.append(CheckGoalSampling(preview, settings))
		surface.target.matrix_world = target
		bpy.context.view_layer.update()
		preview.Tick()
		for frame in ("body", "strike"):
			# Selecting an actual object resolves its owner and moves playback to that key's phase.
			index = next(i for i, key in enumerate(params.keys) if key.frame == frame)
			for obj in bpy.context.selected_objects:
				obj.select_set(False)
			control = params.samples[params.active_samples].poses[index].control
			bpy.context.view_layer.objects.active = control
			control.select_set(True)
			assert preview.Armature(bpy.context) == rig_obj
			preview.Tick()
			assert params.active_keys == index and settings.time == params.keys[index].time
			before = strike_tool.ReadKeys(params)
			key_pointer = params.keys[index].as_pointer()
			bpy.context.view_layer.update()
			expected = preview.Frame(preview.SESSION.sample["hands"][0]["goal"])
			grip, head = preview.ToolFrames(rig_obj, params.hands)
			head_offset = grip.inverted() @ head if frame == "body" else Matrix.Identity(4)
			expected = expected @ head_offset.inverted()
			assert (control.matrix_world.translation - expected.translation).length < 3e-5
			assert control.matrix_world.to_quaternion().rotation_difference(expected.to_quaternion()).angle < 1e-3

			# Intermediate input-channel writes model a drag before any operator completion or undo push.
			location = control.location.copy()
			rotation = control.rotation_quaternion.copy()
			for step in (1, 2, 3):
				requests.reset_mock()
				path_before = [tuple(point) for point in preview.SESSION.path]
				bones_before = preview.SESSION.sample["bones"]
				tool_before = settings.tool_instance.matrix_world.copy()
				control.location = location + Vector((0.006, -0.004, 0.005)) * step
				bpy.context.view_layer.update()
				preview.Tick()
				assert preview.SESSION is not None, preview.STATUS
				assert requests.call_count == 1, "A marker edit made multiple native round trips"
				request = requests.call_args.args[0]
				assert request["times"] == [settings.time], "A marker edit solved unused skeletons"
				assert len(request["goal_times"]) == strike_tool.PATH_SAMPLES + len(params.keys)
				goal = preview.Frame(preview.SESSION.sample["hands"][0]["goal"])
				assert (goal.translation - (control.matrix_world @ head_offset).translation).length < 3e-5, (hands, frame, "live position")
				assert [tuple(point) for point in preview.SESSION.path] != path_before, "White path waited for transform completion"
				assert preview.SESSION.sample["bones"] != bones_before, "IK waited for transform completion"
				assert settings.tool_instance.matrix_world != tool_before, "Tool waited for transform completion"
				for bone in preview.SESSION.sample["bones"]:
					actual = rig_obj.matrix_world @ rig_obj.pose.bones[bone["name"]].matrix
					assert (actual.translation - preview.Frame(bone).translation).length < 2e-5, ("Live displayed bone", bone["name"])
				_, head = preview.ToolFrames(rig_obj, params.hands)
				assert ((settings.tool_instance.matrix_world @ head).translation - Vector(preview.SESSION.sample["hands"][0]["head"]["position"])).length < 2e-5
				after = strike_tool.ReadKeys(params)
				assert all(key == before[i] for i, key in enumerate(after) if i != index)
				assert params.keys[index].as_pointer() == key_pointer
				assert after[index].time == before[index].time and after[index].frame == frame
			control.location = location
			preview.Tick()
			assert strike_tool.ReadKeys(params) == before, "Restoring cancelled input changed a key"

			# Blender's actual global-axis rotate operator must match the runtime, including reflected right-hand parents.
			for axis in ("X", "Y", "Z"):
				bpy.ops.transform.rotate("EXEC_DEFAULT", value=0.12, orient_axis=axis, orient_type="GLOBAL", center_override=tuple(control.matrix_world.translation))
				bpy.context.view_layer.update()
				preview.Tick()
				assert preview.SESSION is not None, preview.STATUS
				goal = preview.Frame(preview.SESSION.sample["hands"][0]["goal"])
				assert (control.matrix_world @ head_offset).to_quaternion().rotation_difference(goal.to_quaternion()).angle < 1e-3, (hands, frame, axis)
				assert strike_tool.ReadKeys(params)[index] != before[index]
				control.rotation_quaternion = rotation
				control.location = location
				preview.Tick()
				assert strike_tool.ReadKeys(params) == before, "Restoring cancelled rotation changed a key"
			checked.append(hands + ":" + frame)

	# The focused history check restarts between operations so it also catches resume work that destroys Blender's redo stack.
	rig_name = rig_obj.name
	rig_obj = CheckUndoPreview(preview, strike_tool, rig_obj, executable)
	assert {obj.name for obj in bpy.data.objects if obj.library is None} == object_names

	# Target adaptation changes frame placement, never local inputs.
	settings = rig_obj.data.rylogic_rig.strike
	bpy.context.view_layer.objects.active = rig_obj
	params = strike_tool.ActiveStrike(rig_obj)
	before = strike_tool.ReadKeys(params)
	preview.Start(bpy.context, rig_obj, executable)
	addon.strike_surface.Settings(rig_obj).target.location += Vector((0.03, -0.01, 0.02))
	bpy.context.view_layer.update()
	preview.Tick()
	assert preview.SESSION is not None, preview.STATUS
	assert strike_tool.ReadKeys(params) == before
	activity = rig_obj.data.rylogic_rig.activities[rig_obj.data.rylogic_rig.active_activity]
	exported = addon.gait_desc.ActivityParams(activity)["samples"][params.active_samples]["poses"]
	assert [tuple(item[name] for name in ("x", "y", "z")) for item in exported] == [key.pos for key in before]
	request = {**json.loads(preview.SESSION.signature), "times": [item.time for item in params.keys], "goal_times": []}
	for item, pose, expected in zip(params.keys, params.samples[params.active_samples].poses, preview.SESSION.client.Request(request)["samples"], strict=True):
		grip, head = preview.ToolFrames(rig_obj, params.hands)
		offset = grip.inverted() @ head if item.frame == "body" else Matrix.Identity(4)
		assert ((pose.control.matrix_world @ offset).translation - preview.Frame(expected["hands"][0]["goal"]).translation).length < 3e-5

	# Save/load uses a disposable file and must neither duplicate nor discard its controls.
	with tempfile.TemporaryDirectory(prefix="strike_empty_smoke_") as folder:
		path = str(Path(folder) / "empties.blend")
		worker = preview.SESSION.client
		bpy.ops.wm.save_as_mainfile(filepath=path)
		assert preview.SESSION is not None and worker.process.poll() is not None
		bpy.ops.wm.open_mainfile(filepath=path)
		rig_obj = bpy.data.objects[rig_name]
		bpy.context.view_layer.objects.active = rig_obj
		settings = rig_obj.data.rylogic_rig.strike
		params = strike_tool.ActiveStrike(rig_obj)
		assert settings.key_collection.name == collection_name
		assert not settings.key_collection.objects and len(settings.key_collection.children) == len(collections)
		assert strike_tool.ReadKeys(params) == before and {obj.name for obj in bpy.data.objects if obj.library is None} == object_names
		markers.Migrate()
		assert strike_tool.ReadKeys(params) == before and {obj.name for obj in bpy.data.objects if obj.library is None} == object_names
		preview.Start(bpy.context, rig_obj, executable)
		assert preview.SESSION is not None and {obj.name for obj in bpy.data.objects if obj.library is None} == object_names
		preview.Stop()

		# Owned add/remove paths create exactly one control per new key and leave no orphan objects.
		rig = rig_obj.data.rylogic_rig
		old_activity = rig.active_activity
		collection_names = set(bpy.data.collections.keys())
		bpy.ops.rylogic_rig.item_add(collection="ACTIVITIES")
		added = rig.activities[rig.active_activity]
		added.name = "separate-activity-controls"
		added.type = "strike"
		markers.SyncActivityControls(rig_obj)
		assert added.key_collection.name == added.name
		assert len(added.params_strike.keys) > 0
		rig.strike.time = 0.321
		bpy.ops.rylogic_rig.item_add(collection="ACTIVITY_LIST", param="keys")
		bpy.context.view_layer.objects.active = rig_obj
		bpy.ops.rylogic_rig.item_remove(collection="ACTIVITY_LIST", param="keys")
		removed_index = 0
		bpy.data.objects.remove(added.params_strike.samples[added.params_strike.active_samples].poses[removed_index].control, do_unlink=True)
		markers.Migrate()
		try:
			addon.gait_desc.ActivityParams(added)
			raise AssertionError("A deleted control silently exported a zero pose")
		except ValueError as error:
			assert "no empty" in str(error)
		added.params_strike.active_keys = removed_index
		bpy.ops.rylogic_rig.item_remove(collection="ACTIVITY_LIST", param="keys")
		bpy.ops.rylogic_rig.item_remove(collection="ACTIVITIES")
		rig.active_activity = old_activity
		assert {obj.name for obj in bpy.data.objects if obj.library is None} == object_names, "Key/activity removal orphaned controls"
		assert set(bpy.data.collections.keys()) == collection_names, "Activity removal orphaned its generated collection"

		# A headless exporter may register the add-on after loading, before its deferred migration timer runs.
		original_activity = rig.activities[rig.active_activity]
		expected_keys = strike_tool.ReadKeys(original_activity.params_strike)
		legacy = rig.activities.add()
		legacy.name, legacy.type, legacy.posture = "legacy-key-migration-check", "strike", original_activity.posture
		for field in addon.props.ACTIVITY_FIELDS["strike"]:
			if field.kind != "list":
				setattr(legacy.params_strike, field.name, getattr(original_activity.params_strike, field.name))
		for key in expected_keys:
			item = legacy.params_strike.keys.add()
			item.time, item.frame = key.time, key.frame
			for name, value in zip(markers.POSE_FIELDS, (*key.pos, *key.rot)):
				item[name] = value
		export_path = Path(folder) / "control-migration.gait"
		addon.WriteGait(rig_obj, export_path, bpy.context)
		payload = json.loads(export_path.read_text(encoding="utf-8"))
		exported_legacy = next(activity["params"]["keys"] for activity in payload["activities"] if activity["name"] == legacy.name)
		assert all(pose.control is not None for sample in legacy.params_strike.samples for pose in sample.poses)
		assert all(all(name not in item for name in markers.POSE_FIELDS) for item in legacy.params_strike.keys)
		for expected, actual, exported_key in zip(expected_keys, strike_tool.ReadKeys(legacy.params_strike), exported_legacy):
			assert expected.time == actual.time and expected.frame == actual.frame
			assert (Vector(expected.pos) - Vector(actual.pos)).length < 1e-6
			assert Quaternion(addon.strike_path.FromRotationVector(expected.rot)).rotation_difference(Quaternion(addon.strike_path.FromRotationVector(actual.rot))).angle < 1e-3
			assert set(exported_key) == {"time", "frame"}
		rig.active_activity = len(rig.activities) - 1
		bpy.ops.rylogic_rig.item_remove(collection="ACTIVITIES")
		rig.active_activity = old_activity
		assert {obj.name for obj in bpy.data.objects if obj.library is None} == object_names

		# Direct-only editing still provides an active worker for the stale-protocol failure check.
		params = strike_tool.ActiveStrike(rig_obj)
		settings = rig.strike
		index = next(i for i, key in enumerate(params.keys) if key.frame == "strike")
		settings.time = params.keys[index].time
		preview.Start(bpy.context, rig_obj, executable)

	# A stale p3d that knows only the previous full-sample protocol must stop safely with an actionable diagnostic.
	client = preview.SESSION.client
	client.Request = MagicMock(return_value={"success": True, "samples": [preview.SESSION.sample]})
	settings.time = (settings.time + 0.01) % 1
	assert preview.SESSION is None and client.process.poll() is not None
	assert "rebuild p3d" in preview.STATUS
	assert preview.RESTORE_KEY not in rig_obj
	return {"success": True, "live_key_frames": checked, "goal_sampling": sampling, "full_poses_per_edit": 1, "activity_collections": len(collections), "rotation_axes": 3, "native_transform_undo_redo": ["translate", "reflected_rotate"], "saved_collection": True, "no_orphan_controls": True, "legacy_export_migration": True, "old_worker_diagnostic": True}, rig_obj


def CheckHandControls(addon, preview, strike_tool, rig_obj, executable):
	"""Verify grip-origin edits, unchanged head-path evaluation and persisted bindings for both hands."""
	# All comparisons use the existing native head-key schema, not a second hand-path implementation.
	markers = addon.strike_markers
	rig_name = rig_obj.name
	for hands in ("right", "left"):
		# Rebinding the editing origin must preserve all original head poses and the entire native curve.
		preview.Stop()
		bpy.context.view_layer.objects.active = rig_obj
		params = strike_tool.ActiveStrike(rig_obj)
		params.hands = hands
		before = strike_tool.ReadKeys(params)
		preview.Start(bpy.context, rig_obj, executable)
		after = strike_tool.ReadKeys(params)
		for expected, actual in zip(before, after, strict=True):
			assert (Vector(expected.pos) - Vector(actual.pos)).length < 2e-6
			assert Quaternion(addon.strike_path.FromRotationVector(expected.rot)).rotation_difference(Quaternion(addon.strike_path.FromRotationVector(actual.rot))).angle < 1e-3
		request = json.loads(preview.SESSION.signature)
		request.update(times=[], goal_times=[index / 96 for index in range(96)])
		actual = preview.SESSION.client.Request(request)["goals"]
		activity = next(item for item in request["gait"]["activities"] if item["name"] == request["activity"])
		samples = activity["params"]["samples"]
		samples[0 if len(samples) == 1 else params.active_samples]["poses"] = [dict(zip((*markers.POSE_FIELDS, "ax", "ay", "az"), (*key.pos, *key.rot, *key.across))) for key in before]
		expected = preview.SESSION.client.Request(request)["goals"]
		for original, rebound in zip(expected, actual, strict=True):
			assert (preview.Frame(original["heads"][0]).translation - preview.Frame(rebound["heads"][0]).translation).length < 3e-5
			assert preview.Frame(original["heads"][0]).to_quaternion().rotation_difference(preview.Frame(rebound["heads"][0]).to_quaternion()).angle < 1e-3

		# The visible Body origin is the requested grip, including hand mirroring and the tool's full rigid offset.
		index = next(i for i, item in enumerate(params.keys) if item.frame == "body")
		control = params.samples[params.active_samples].poses[index].control
		for obj in bpy.context.selected_objects:
			obj.select_set(False)
		bpy.context.view_layer.objects.active = control
		control.select_set(True)
		preview.Tick()
		grip, head = preview.ToolFrames(rig_obj, hands)
		offset = grip.inverted() @ head
		goal = preview.Frame(preview.SESSION.sample["hands"][0]["goal"])
		assert (control.matrix_world.translation - (goal @ offset.inverted()).translation).length < 3e-5
		assert (control.matrix_world.translation - goal.translation).length > 0.05
		control_before = control.matrix_world.copy()
		keys_before = strike_tool.ReadKeys(params)
		bpy.context.preferences.edit.use_global_undo = True
		bpy.ops.ed.undo_push(message="Before grip-origin rotation")
		assert bpy.ops.transform.rotate("EXEC_DEFAULT", True, value=0.15, orient_axis="Z", orient_type="GLOBAL", center_override=tuple(control_before.translation)) == {"FINISHED"}
		preview.Tick()
		assert preview.SESSION is not None, preview.STATUS
		assert (control.matrix_world.translation - control_before.translation).length < 3e-5, "Rotation orbited the tool head instead of the grip"
		assert (preview.Frame(preview.SESSION.sample["hands"][0]["goal"]).translation - (control.matrix_world @ offset).translation).length < 3e-5
		keys_after = strike_tool.ReadKeys(params)
		assert (Vector(keys_after[index].pos) - Vector(keys_before[index].pos)).length > 0.001, "Grip rotation did not move the head key"
		assert all(key == keys_before[i] for i, key in enumerate(keys_after) if i != index)

		# Bindings are part of the ordinary object edit snapshot, and native restart must preserve redo.
		for operation, expected_keys in ((bpy.ops.ed.undo, keys_before), (bpy.ops.ed.redo, keys_after)):
			assert operation() == {"FINISHED"}
			rig_obj = bpy.data.objects[rig_name]
			assert strike_tool.ReadKeys(strike_tool.ActiveStrike(rig_obj)) == expected_keys
			preview.Tick()
			assert preview.SESSION is not None, preview.STATUS

	# Editing-frame changes retain local head values, while Strike controls remain directly at the hitting point.
	preview.Stop()
	params = strike_tool.ActiveStrike(rig_obj)
	index = next(i for i, item in enumerate(params.keys) if item.frame == "body")
	item = params.keys[index]
	before = markers.ReadKey(item, params.samples[params.active_samples].poses[index])
	item.frame = "strike"
	markers.BindControls(rig_obj, params)
	after = markers.ReadKey(item, params.samples[params.active_samples].poses[index])
	assert (Vector(before.pos) - Vector(after.pos)).length < 2e-6
	assert Quaternion(addon.strike_path.FromRotationVector(before.rot)).rotation_difference(Quaternion(addon.strike_path.FromRotationVector(after.rot))).angle < 1e-3
	assert tuple(params.samples[params.active_samples].poses[index].control_to_head) == tuple(float(row == column) for row in range(4) for column in range(4))
	item.frame = "body"
	markers.BindControls(rig_obj, params)

	# Removing and restoring the linked tool changes the editing origin, not the saved head trajectory.
	settings = rig_obj.data.rylogic_rig.strike
	instance, frames = settings.tool_instance, settings.tool_frames
	before = strike_tool.ReadKeys(params)
	settings.tool_instance = settings.tool_frames = None
	markers.BindControls(rig_obj, params)
	settings.tool_instance, settings.tool_frames = instance, frames
	markers.BindControls(rig_obj, params)
	for expected, actual in zip(before, strike_tool.ReadKeys(params), strict=True):
		assert (Vector(expected.pos) - Vector(actual.pos)).length < 3e-6
		assert Quaternion(addon.strike_path.FromRotationVector(expected.rot)).rotation_difference(Quaternion(addon.strike_path.FromRotationVector(actual.rot))).angle < 1e-3

	# A fresh process state can export saved head keys without accessing tool markers or a native worker.
	before = strike_tool.ReadKeys(params)
	with tempfile.TemporaryDirectory(prefix="strike_grip_controls_") as folder:
		path = str(Path(folder) / "grip-controls.blend")
		bpy.ops.wm.save_as_mainfile(filepath=path)
		bpy.ops.wm.open_mainfile(filepath=path)
		rig_obj = bpy.data.objects[rig_name]
		params = strike_tool.ActiveStrike(rig_obj)
		assert strike_tool.ReadKeys(params) == before
		activity = rig_obj.data.rylogic_rig.activities[rig_obj.data.rylogic_rig.active_activity]
		exported = addon.gait_desc.ActivityParams(activity)["samples"][params.active_samples]["poses"]
		assert all(set(key) == {*markers.POSE_FIELDS, "ax", "ay", "az"} for key in exported)
		assert [tuple(key[name] for name in markers.POSE_FIELDS[:3]) for key in exported] == [key.pos for key in before]
	return {"success": True, "grip_controls": ["right", "left"], "native_head_curve_unchanged": 96, "rotation_about_grip": True, "automatic_rotation_undo_redo": True, "strike_head_control": True, "tool_rebinding_preserves_head": True, "saved_bindings": True, "head_key_export_unchanged": True}, rig_obj


def CheckInsertKeys(addon, preview, strike_tool, rig_obj, executable):
	"""Check both add buttons, production path placement, source identity and native history without a guide."""
	# Retired editor state and operators must not remain registered, and old user objects must remain untouched.
	settings = rig_obj.data.rylogic_rig.strike
	assert not {"head", "tool_length", "frame", "follow_path"} & set(settings.bl_rna.properties.keys())
	assert all(not hasattr(bpy.types, name) for name in ("RYLOGIC_OT_strike_add_head", "RYLOGIC_OT_strike_capture_key", "RYLOGIC_OT_strike_go_to_key", "RYLOGIC_OT_strike_snap_head"))
	legacy = bpy.data.objects.new("StrikeHead.LegacyProof", None)
	bpy.context.scene.collection.objects.link(legacy)
	legacy_name = legacy.name
	rig_name = rig_obj.name
	bpy.context.preferences.edit.use_global_undo = True
	for hands, time in (("right", 0.321), ("left", 0.322)):
		# Compare the new key against the native requested pose, including reflected right-hand authoring.
		preview.Stop()
		rig_obj = bpy.data.objects[rig_name]
		bpy.context.view_layer.objects.active = rig_obj
		params = strike_tool.ActiveStrike(rig_obj)
		params.hands = hands
		settings = rig_obj.data.rylogic_rig.strike
		preview.Start(bpy.context, rig_obj, executable)
		settings.time = time
		expected = preview.Frame(preview.SESSION.sample["hands"][0]["goal"])
		before = strike_tool.ReadKeys(params)
		identities = [item.control.as_pointer() for item in params.samples[params.active_samples].poses]
		objects = {obj.as_pointer() for obj in bpy.data.objects}
		bpy.ops.ed.undo_push(message="Before direct insertion")
		if hands == "right":
			# The generic key-list plus must not replace the inserted index with the final row.
			assert bpy.ops.rylogic_rig.item_add("EXEC_DEFAULT", True, collection="ACTIVITY_LIST", param="keys") == {"FINISHED"}
		else:
			# The viewport action must share the same creation semantics.
			assert bpy.ops.rylogic_rig.strike_add_key("EXEC_DEFAULT", True) == {"FINISHED"}
		index = params.active_keys
		assert params.keys[index].time == settings.time and index != len(params.keys) - 1
		assert len(params.keys) == len(before) + 1 and len({obj.as_pointer() for obj in bpy.data.objects} - objects) == len(params.samples)
		for sample in params.samples:
			# Newly inserted controls must also sort chronologically in Blender's alphabetical Outliner.
			ordered = [pose.control for pose in sample.poses]
			assert sorted(sample.key_collection.objects, key=lambda control: control.name) == ordered
		assert [item.control.as_pointer() for i, item in enumerate(params.samples[params.active_samples].poses) if i != index] == identities
		assert [key for i, key in enumerate(strike_tool.ReadKeys(params)) if i != index] == before
		preview.Tick()
		assert preview.SESSION is not None, preview.STATUS
		control = params.samples[params.active_samples].poses[index].control
		assert bpy.context.active_object == control and control.select_get()
		grip, head = preview.ToolFrames(rig_obj, params.hands)
		expected_control = expected @ (grip.inverted() @ head).inverted()
		assert (control.matrix_world.translation - expected_control.translation).length < 3e-5
		assert control.matrix_world.to_quaternion().rotation_difference(expected_control.to_quaternion()).angle < 1e-3
		assert (preview.Frame(preview.SESSION.sample["hands"][0]["goal"]).translation - expected.translation).length < 3e-5
		inserted = strike_tool.ReadKeys(params)

		# Inserting is an ordinary undoable edit; a resumed preview must retain the redo entry.
		assert bpy.ops.ed.undo() == {"FINISHED"}
		rig_obj = bpy.data.objects[rig_name]
		assert strike_tool.ReadKeys(strike_tool.ActiveStrike(rig_obj)) == before
		preview.Tick()
		assert preview.SESSION is not None, preview.STATUS
		assert bpy.ops.ed.redo() == {"FINISHED"}
		rig_obj = bpy.data.objects[rig_name]
		params = strike_tool.ActiveStrike(rig_obj)
		assert strike_tool.ReadKeys(params) == inserted
		preview.Tick()
		assert preview.SESSION is not None, preview.STATUS
		control = params.samples[params.active_samples].poses[index].control
		assert bpy.ops.transform.translate("EXEC_DEFAULT", True, value=(0, 0, 0.015), orient_type="GLOBAL") == {"FINISHED"}
		preview.Tick()
		edited = strike_tool.ReadKeys(params)
		assert edited[index] != inserted[index]

		# Repeated Add selects the authored key without recapturing, overwriting or making another object.
		identity = control.as_pointer()
		names = set(bpy.data.objects.keys())
		assert bpy.ops.rylogic_rig.strike_add_key("EXEC_DEFAULT", True) == {"FINISHED"}
		assert params.active_keys == index and params.samples[params.active_samples].poses[index].control.as_pointer() == identity
		assert strike_tool.ReadKeys(params) == edited and set(bpy.data.objects.keys()) == names
		assert legacy_name in bpy.data.objects

	# Without a worker, insertion samples the existing rest-frame path rather than inventing a blank pose.
	preview.Stop()
	bpy.context.view_layer.objects.active = rig_obj
	settings = rig_obj.data.rylogic_rig.strike
	settings.time = 0.323
	params = strike_tool.ActiveStrike(rig_obj)
	expected = strike_tool.PathPose(strike_tool.Frames(rig_obj, params), strike_tool.ReadKeys(params), settings.time)
	index = strike_tool.AddKey(bpy.context, rig_obj)
	bpy.context.view_layer.update()
	grip, head = preview.ToolFrames(rig_obj, params.hands)
	assert ((params.samples[params.active_samples].poses[index].control.matrix_world @ grip.inverted() @ head).translation - Vector(expected[0])).length < 3e-5

	# Selecting an existing Strike-frame contact keeps its coordinate frame and authored pose.
	index = next(i for i, item in enumerate(params.keys) if item.frame == "strike")
	settings.time = params.keys[index].time
	before = strike_tool.ReadKeys(params)
	assert strike_tool.AddKey(bpy.context, rig_obj) == index
	assert strike_tool.ReadKeys(params) == before

	# Closely spaced phases remain distinct; the retired capture tolerance must not overwrite a neighbouring key.
	settings.time = 0.324
	count = len(params.keys)
	strike_tool.AddKey(bpy.context, rig_obj)
	assert len(params.keys) == count + 1 and params.keys[params.active_keys].time == settings.time

	# Invalid source paths report an error before creating a row or object.
	original_time = params.keys[1].time
	params.keys[1].time = params.keys[0].time
	settings.time = 0.325
	names, count = set(bpy.data.objects.keys()), len(params.keys)
	try:
		strike_tool.AddKey(bpy.context, rig_obj)
		raise AssertionError("Invalid source path accepted a new key")
	except ValueError as error:
		assert "Cannot add a strike key" in str(error), str(error)
	finally:
		params.keys[1].time = original_time
	assert len(params.keys) == count and set(bpy.data.objects.keys()) == names

	# Incomplete tool metadata must fail before insertion, not leave a cancelled operator's new row behind.
	frames = settings.tool_frames
	settings.tool_frames = None
	try:
		strike_tool.AddKey(bpy.context, rig_obj)
		raise AssertionError("A partially configured tool accepted a new grip control")
	except ValueError as error:
		assert "Link a model" in str(error), str(error)
	finally:
		settings.tool_frames = frames
	assert len(params.keys) == count and set(bpy.data.objects.keys()) == names
	return {"success": True, "native_insertion": ["right", "left"], "same_time_selects": True, "neighbour_objects_preserved": True, "outliner_chronological": True, "automatic_insert_undo_redo": True, "direct_transform": True, "rest_path_insertion": True, "contact_frame_preserved": True, "legacy_objects_preserved": True, "close_phases_distinct": True, "invalid_path_no_mutation": True, "invalid_tool_no_mutation": True}, rig_obj


def CheckSurface(addon, preview, strike_tool, rig_obj, executable):
	"""Exercise curved contacts, native normals, looping, domain diagnostics and saved object history."""
	# The real source rig and tool stay read-only; only this background document is changed.
	surfaces = addon.strike_surface
	rig_name = rig_obj.name
	rig = rig_obj.data.rylogic_rig
	surface = surfaces.Settings(rig_obj)
	params = strike_tool.ActiveStrike(rig_obj)
	keys = strike_tool.ReadKeys(params)
	bpy.context.view_layer.update()
	geometry = surfaces.Geometry(rig_obj)
	vertices, triangles, normals = geometry
	assert normals[0][0].y > 0.99 and normals[-1][-1].z > 0.8, [[list(normal) for normal in corners] for corners in normals]
	mesh = surfaces.Meshes(surface)[0]
	far = mesh.copy()
	surface.collection.objects.link(far)
	far.location.y -= 0.2
	bpy.context.view_layer.update()
	transforms = {obj: obj.matrix_world.copy() for obj in surfaces.Meshes(surface)}
	assert len(surfaces.Geometry(rig_obj)[0]) == len(vertices) + len(far.data.vertices)
	assert not {"distance", "near_distance", "far_distance"} & set(surface.bl_rna.properties.keys())

	# Dragging away from the finite patch projects onto it and supplies a unit geometric normal.
	surface.target.location = (100, 100, -100)
	bpy.context.view_layer.update()
	point, normal = surfaces.Sync(rig_obj)
	assert all(obj.matrix_world == transform for obj, transform in transforms.items())
	assert (surfaces.Contact(surfaces.Geometry(rig_obj), point)[0] - point).length < 1e-6
	assert abs(normal.length - 1) < 1e-6
	preview.Start(bpy.context, rig_obj, executable)
	session = preview.SESSION
	keys = strike_tool.ReadKeys(params)
	for normal in ((0, 1, 0), (0, 0, 1), (0, 0, -1), (0, 0.6, 0.8), (0.00005, 0, 0.99999999875)):
		# The production frame follows even vertical normals; its origin is the exact contact, without a second offset.
		request = json.loads(session.signature)
		request.update(target={"position": list(point), "normal": list(normal)}, times=[params.contact], goal_times=[params.contact])
		response = session.client.Request(request)
		frame = preview.Frame(response["samples"][0]["strike"])
		assert (frame.translation - point).length < 2e-6
		assert (frame.to_3x3() @ Vector((0, 1, 0)) - Vector(normal)).length < 2e-5
		assert all(all(abs(value) < 1e6 for value in bone["position"]) for bone in response["samples"][0]["bones"])
	for invalid in ((0, 0, 0), (0, 2, 0)):
		# Invalid contact directions are errors at the native JSON boundary, not a guessed upright frame.
		request["target"]["normal"] = list(invalid)
		try:
			session.client.Request(request)
			raise AssertionError("Native preview accepted a non-unit surface normal")
		except ValueError as error:
			assert "unit normal" in str(error), str(error)

	# Sliders affect the displayed native pose during playback, not merely their stored RNA values.
	rig.strike.time = params.contact
	preview.Update()
	before = json.dumps(session.sample["bones"])
	motion = addon.strike_blend.Selected(params)
	lean = motion.lean
	motion.lean = 0 if lean > 0.1 else 0.3
	preview.Update()
	assert before != json.dumps(session.sample["bones"])
	motion.lean = lean
	assert bpy.ops.rylogic_rig.strike_play() == {"FINISHED"}
	preview.BUSY = True
	try:
		session.Advance(session.clock + params.duration * 0.25)
	finally:
		preview.BUSY = False
	assert abs(rig.strike.time - ((params.contact + 0.25) % 1)) < 1e-5
	session.clock = preview.time.monotonic()
	session.playing = False

	# A tour holds its contact within a swing, then advances only after the cycle boundary.
	assert bpy.ops.rylogic_rig.strike_tour() == {"FINISHED"}
	preview.BUSY = True
	try:
		first = surface.target.location.copy()
		session.Advance(session.clock + params.duration * 0.5)
		assert session.tour_index == 0 and (surface.target.location - first).length < 1e-6
		session.Advance(session.clock + params.duration * 0.6)
		assert session.tour_index == 1
	finally:
		preview.BUSY = False
	session.playing = session.touring = False
	session.clock = preview.time.monotonic()

	# The check includes exact authored phases, emits only diagnostics, and leaves the target and keys alone.
	surface.check_phases = 8
	surface.check_tolerance = 0
	bpy.context.view_layer.update()
	saved_target = surface.target.location.copy()
	session.BeginCheck()
	assert params.contact in session.check_request["times"]
	assert all(key.time in session.check_request["times"] for key in params.keys)
	count = len(session.check_pending)
	while session.check_pending:
		session.CheckStep()
	assert session.check_current and len(session.check_results) == count
	assert any(result["error"] > 0 for result in session.check_results)
	assert (surface.target.location - saved_target).length < 1e-6
	assert strike_tool.ReadKeys(params) == keys
	assert all(not sample["bones"] for sample in session.client.Request(session.check_request)["samples"])
	assert bpy.ops.rylogic_rig.strike_show_worst() == {"FINISHED"}
	worst = max(session.check_results, key=lambda result: result["error"])
	assert abs(rig.strike.time - worst["phase"]) < 1e-6
	assert (surfaces.Sync(rig_obj)[0] - Vector(worst["point"])).length < 2e-6
	mesh.data.vertices[0].co.x += 0.01
	mesh.data.update()
	bpy.context.view_layer.update()
	session.Update()
	assert not session.check_current
	session.BeginCheck()
	session.CheckStep()
	assert bpy.ops.rylogic_rig.strike_check_surface() == {"FINISHED"}
	session.Update()
	assert session.check_results and not session.check_pending and not session.check_current
	session.BeginCheck()
	motion.lean += 0.01
	session.CheckStep()
	assert not session.check_pending and not session.check_current and "cancelled" in preview.STATUS
	motion.lean = lean
	preview.STATUS = ""
	preview.Stop()

	# Activity-specific collections remain independent; deleting an activity keeps its authored input meshes.
	index = rig.active_activity
	other = rig.activities.add()
	other.name, other.type = "Surface isolation", "strike"
	other.posture = rig.activities[index].posture
	strike_tool.WriteKeys(rig_obj, other.params_strike, keys)
	rig.active_activity = len(rig.activities) - 1
	surfaces.Create(bpy.context, rig_obj)
	surfaces.Visibility(rig_obj)
	assert mesh.hide_get() and not surfaces.Meshes(other.surface)[0].hide_get()
	surfaces.Sync(rig_obj)
	rig.active_activity = index
	surfaces.Visibility(rig_obj)
	assert not mesh.hide_get() and surfaces.Meshes(other.surface)[0].hide_get()
	assert strike_tool.ReadKeys(params) == keys
	other_mesh, other_target = surfaces.Meshes(other.surface)[0].name, other.surface.target.name
	rig.active_activity = len(rig.activities) - 1
	assert bpy.ops.rylogic_rig.item_remove(collection="ACTIVITIES") == {"FINISHED"}
	assert other_mesh in bpy.data.objects and other_target not in bpy.data.objects
	rig.active_activity = index

	# Real Blender transform history resumes native preview and restores the contact input, not a detached snapshot.
	bpy.context.preferences.edit.use_global_undo = True
	bpy.context.view_layer.objects.active = surface.target
	for selected in bpy.context.selected_objects:
		selected.select_set(False)
	surface.target.select_set(True)
	preview.Start(bpy.context, rig_obj, executable)
	preview.SESSION.playing = True
	preview.Tick()
	before = surface.target.location.copy()
	bpy.ops.ed.undo_push(message="Before contact edit")
	assert bpy.ops.transform.translate("EXEC_DEFAULT", True, value=(0.02, 0, 0.02), orient_type="GLOBAL") == {"FINISHED"}
	preview.Tick()
	assert bpy.ops.ed.undo() == {"FINISHED"}
	rig_obj = bpy.data.objects[rig_name]
	preview.Tick()
	surface = surfaces.Settings(rig_obj)
	assert preview.SESSION is not None, preview.STATUS
	assert preview.SESSION.playing
	assert (surface.target.location - before).length < 2e-6
	assert bpy.ops.ed.redo() == {"FINISHED"}
	rig_obj = bpy.data.objects[rig_name]
	preview.Tick()
	assert preview.SESSION is not None, preview.STATUS
	assert preview.SESSION.playing
	preview.Stop()
	with tempfile.TemporaryDirectory(prefix="strike_surface_") as folder:
		# Only a disposable copy is saved; geometry, per-activity ownership and contact bindings must survive reload.
		path = str(Path(folder) / "surface.blend")
		bpy.ops.wm.save_as_mainfile(filepath=path)
		bpy.ops.wm.open_mainfile(filepath=path)
		rig_obj = bpy.data.objects[rig_name]
		surface = surfaces.Settings(rig_obj)
		assert surfaces.Meshes(surface) and surface.target.parent == rig_obj
		assert surfaces.Sync(rig_obj) is not None
	return {"success": True, "surface_contacts": count, "native_normals": ["horizontal", "up", "down", "sloped"], "live_sliders": True, "loop_and_tour": True, "incremental_check": True, "stale_check": True, "undo_redo_and_save": True}, rig_obj


def CheckCorners(addon, preview, rig_obj, executable):
	"""Compare native and Blender positional interpolation for mixed frames, both hands and the loop seam."""
	# Real source transforms and the native phase-specific frames must describe exactly the same requested trajectory.
	preview.Start(bpy.context, rig_obj, executable)
	session = preview.SESSION
	request, _ = session.Request()
	params = next(activity["params"] for activity in request["gait"]["activities"] if activity["name"] == request["activity"])
	params["samples"] = [params["samples"][0]]
	times = sorted({index / 96 for index in range(96)} | {key["time"] for key in params["keys"]})
	request.update(times=[], goal_times=times)
	comparisons = 0
	for hand in ("left", "right"):
		# Mirroring and Body/Strike key frames stay independent of the shared interpolation mode.
		params["hands"] = hand
		for mode in ("smooth", "contact_corner", "corner"):
			# Test one isolated sharp hit as well as fully straight segments and the unchanged smooth path.
			for item in params["keys"]:
				item["interpolation"] = "corner" if mode == "corner" or mode == "contact_corner" and abs(item["time"] - params["contact"]) < 1e-4 else "smooth"
			keys = [addon.strike_path.Key(item["time"], item["frame"], tuple(pose[name] for name in ("x", "y", "z")), tuple(pose[name] for name in ("rx", "ry", "rz")), item["interpolation"]) for item, pose in zip(params["keys"], params["samples"][0]["poses"], strict=True)]
			goals = session.client.Request(request)["goals"]
			for phase, result in zip(times, goals, strict=True):
				# Use production torso frames rather than a rest-shoulder approximation of moving Body keys.
				body, strike = preview.Frame(result["body"]), preview.Frame(result["strike"])
				poses = [addon.strike_path.KeyPose(key, hand, (tuple(body.translation), tuple(body.to_quaternion())), (tuple(strike.translation), tuple(strike.to_quaternion()))) for key in keys]
				expected = addon.strike_path.SamplePath(keys, poses, phase)
				actual = preview.Frame(result["heads"][0]).translation
				assert (actual - Vector(expected[0])).length < 3e-5, (hand, mode, phase, tuple(actual), expected[0])
				comparisons += 1
	return {"success": True, "native_blender_goal_comparisons": comparisons, "modes": ["smooth", "contact_corner", "corner"]}


def CheckBodyMotion(preview, rig_obj, executable):
	"""Check independent phase leans and unreachable-target behavior through the real native Mind solve."""
	# Neutralize other controls so each authored lean can be measured in isolation.
	preview.Start(bpy.context, rig_obj, executable)
	session = preview.SESSION
	request, _ = session.Request()
	params = next(activity["params"] for activity in request["gait"]["activities"] if activity["name"] == request["activity"])
	params["samples"] = [params["samples"][0]]
	motion = params["samples"][0]
	controls = ("lean", "windup_lean", "follow_lean", "side_bend", "windup_side_bend", "follow_side_bend")
	motion.update(dict.fromkeys((*controls, "windup_twist", "twist", "follow_twist", "crouch", "windup_crouch", "follow_crouch"), 0))
	assert "max_stoop" not in motion
	request["times"], request["goal_times"] = [params["windup"], 0.5 * (params["windup"] + params["contact"]), params["contact"], 0.5 * (params["contact"] + params["follow"]), params["follow"], 0.5 * (params["follow"] + 1)], []
	original_point = Vector(request["target"]["position"])
	cases = 0
	for hand, sign in (("right", -1), ("left", 1)):
		# Both hands use forward-positive pitch and striking-side-positive sideways lean.
		params["hands"] = hand
		neutral = [preview.Frame(sample["body"]).to_quaternion() for sample in session.client.Request(request)["samples"]]
		for field in controls:
			# Contact transfers its lean to follow-through before recovery; wind-up keeps its quadratic approach.
			weights = (1, 0.75, 0, 0, 0, 0) if field.startswith("windup") else (0, 0, 0, 0.5, 1, 0.5) if field.startswith("follow") else (0, 0.25, 1, 0.5, 0, 0)
			for angle in (-0.6, 0.6):
				# A deliberately unreachable target must not change the authored torso pose.
				motion[field] = angle
				for point in (original_point, original_point + Vector((0, -4, -2))):
					request["target"]["position"] = list(point)
					samples = session.client.Request(request)["samples"]
					for sample, baseline, weight in zip(samples, neutral, weights, strict=True):
						# Compare the complete body orientation, including the blend between phase poses.
						axis = (0, 1, 0) if "side_bend" in field else (1, 0, 0)
						expected = Quaternion(axis, angle * weight * (sign if "side_bend" in field else 1)) @ baseline
						actual = preview.Frame(sample["body"]).to_quaternion()
						assert actual.rotation_difference(expected).angle < 0.001, (hand, field, angle, list(point), weight)
						assert sample["bones"], "Native solve produced no skeleton"
					cases += 1
				motion[field] = 0
		request["target"]["position"] = list(original_point)
	return {"success": True, "independent_signed_phase_leans": True, "no_automatic_stoop": True, "native_cases": cases}


def CheckTorsoTwist(preview, rig_obj, executable):
	"""Check signed torso turns through the real rig and native worker for either striking hand."""
	# Isolate yaw from the other authored torso controls without saving the source document.
	preview.Start(bpy.context, rig_obj, executable)
	session = preview.SESSION
	request, _ = session.Request()
	params = next(activity["params"] for activity in request["gait"]["activities"] if activity["name"] == request["activity"])
	params["samples"] = [params["samples"][0]]
	motion = params["samples"][0]
	motion.update(lean=0, windup_lean=0, follow_lean=0, side_bend=0, windup_side_bend=0, follow_side_bend=0)
	windup, contact, follow = params["windup"], params["contact"], params["follow"]
	request["times"], request["goal_times"] = [windup, (windup + contact) / 2, contact, (contact + follow) / 2, follow, (follow + 1) / 2], []
	results = {}
	for hand, sign in (("right", -1), ("left", 1)):
		# Measure rotation relative to each hand's neutral frame, not the rig's authored rest orientation.
		params["hands"] = hand
		motion.update(windup_twist=0, twist=0, follow_twist=0)
		neutral = [preview.Frame(sample["body"]).to_quaternion() for sample in session.client.Request(request)["samples"]]
		results[hand] = {}
		for twist in (-1.0, -0.4, 0.4, 1.0):
			# Distinct endpoints expose any coupling to contact during the approach, follow-through or recovery.
			motion.update(windup_twist=-twist, twist=twist, follow_twist=0.5 * twist)
			samples = session.client.Request(request)["samples"]
			yaws = [(preview.Frame(sample["body"]).to_quaternion() @ baseline.conjugated()).to_euler("XYZ").z for sample, baseline in zip(samples, neutral, strict=True)]
			expected = [-sign * twist * weight for weight in (-1, -0.5, 1, 0.75, 0.5, 0.25)]
			assert all(sample["bones"] for sample in samples), "Native solve produced no skeleton"
			assert all(abs(actual - target) < 1e-5 for actual, target in zip(yaws, expected, strict=True)), (hand, twist, yaws, expected)
			results[hand][str(twist)] = yaws
	return {"success": True, "signed_torso_twist": results}


def CheckFeet(addon, preview, strike_tool, rig_obj, executable):
	"""Check that production locomotion settles the real rig into the strike's planted stance."""
	# Resolve actual sole contacts and native-scale rest lengths, not guessed bone names or character dimensions.
	preview.Start(bpy.context, rig_obj, executable)
	session = preview.SESSION
	request, _ = session.Request()
	rest = {}
	for bone in request["rig"]["bones"]:
		# Exported transforms are parent-local and ordered parents first.
		frame = preview.Frame(bone)
		rest[bone["name"]] = rest[bone["parent"]] @ frame if bone["parent"] else frame
	legs = [chain for chain in request["rig"]["chains"] if chain["role"] == "leg"]
	contacts = {chain["side"]: next(contact for contact in request["rig"]["contacts"] if contact["bone"] == chain["bones"][-1] and contact["kind"] == "sole") for chain in legs}
	reaches = []
	for chain in legs:
		# The contact may extend beyond the end-bone origin.
		contact = contacts[chain["side"]]
		points = [rest[name].translation for name in chain["bones"]]
		points.append(rest[contact["bone"]] @ Vector(contact["offset"]))
		reaches.append(sum((b - a).length for a, b in zip(points, points[1:])))
	reach = sum(reaches) / len(reaches)
	params = next(activity["params"] for activity in request["gait"]["activities"] if activity["name"] == request["activity"])
	params["samples"] = [params["samples"][0]]
	motion = params["samples"][0]
	motion["striking_foot_offset"] = motion["opposite_foot_offset"] = 0
	request["times"], request["goal_times"] = [0.1, 0.6, 0.9], []

	# Compare single-foot forward and backward steps against the same neutral stance for both striking hands.
	results = {}
	for hand in ("right", "left"):
		params["hands"] = hand
		motion["striking_foot_offset"] = motion["opposite_foot_offset"] = 0
		base = session.client.Request(request)["samples"]
		results[hand] = {}
		for moving_side in contacts:
			# Assign a role relative to the striking hand, not a fixed physical foot.
			field = "striking_foot_offset" if moving_side == hand else "opposite_foot_offset"
			for offset in (-0.2, 0.2):
				# A zero companion control must keep that foot at its normal stance position.
				motion["striking_foot_offset"] = motion["opposite_foot_offset"] = 0
				motion[field] = offset
				samples = session.client.Request(request)["samples"]
				feet = []
				for neutral, shifted in zip(base, samples, strict=True):
					# Resolve actual sole points so changing a foot's rotation cannot hide a position error.
					before = {bone["name"]: preview.Frame(bone) for bone in neutral["bones"]}
					after = {bone["name"]: preview.Frame(bone) for bone in shifted["bones"]}
					positions = {}
					for side, contact in contacts.items():
						# Positive forward is native model -Y; the unselected foot must not follow the step.
						point = after[contact["bone"]] @ Vector(contact["offset"])
						delta = point - before[contact["bone"]] @ Vector(contact["offset"])
						expected = -offset * reach if side == moving_side else 0
						assert abs(delta.y - expected) < 0.015, ("Foot offset", hand, moving_side, offset, side, delta.y, expected)
						assert abs(point.z) < 0.002, ("Sole left the level floor", hand, side, point.z)
						positions[side] = point
					feet.append(positions)
				for positions in feet[1:]:
					# IK roundoff is allowed, but a planted sole must not slide with the upper-body swing.
					for side in contacts:
						assert (positions[side] - feet[0][side]).length < 0.015, ("Planted foot moved", hand, side)
				request["times"].reverse()
				reversed_samples = session.client.Request(request)["samples"]
				assert list(reversed(reversed_samples)) == samples, "Reverse sampling changed solved feet or pose"
				request["times"].reverse()
				results[hand][f"{field}={offset}"] = {side: list(point) for side, point in feet[0].items()}
	return {"success": True, "step_metres": 0.2 * reach, "feet": results, "independent_foot_offsets": True, "planted_across_swing": True, "reverse_sampling": True}


def CheckElbowContinuity(addon, preview, strike_tool, rig_obj, executable):
	"""Detect discontinuous constrained-elbow branch changes on the saved strike and contact patch."""
	# Test both height extrema of each actual target surface rather than one favourable contact.
	surface = addon.strike_surface.Settings(rig_obj)
	results = []
	for mesh in addon.strike_surface.Meshes(surface):
		for vertex in (0, len(mesh.data.vertices) - 1):
			# Source assets remain read-only; these edits belong to this disposable Blender process.
			addon.strike_surface.Sync(rig_obj, mesh.matrix_world @ mesh.data.vertices[vertex].co)
			bpy.context.view_layer.update()
			preview.Start(bpy.context, rig_obj, executable)
			session = preview.SESSION
			names = next(chain["bones"] for chain in session.rig["chains"] if chain["role"] == "arm" and chain["side"] == strike_tool.ActiveStrike(rig_obj).hands)
			upper_length = next(bone["length"] for bone in session.rig["bones"] if bone["name"] == names[0])
			request = json.loads(session.signature)
			request.update(times=[i / 256 for i in range(256)], goal_times=[])
			samples = session.client.Request(request)["samples"]
			elbows = [Vector(next(bone["position"] for bone in sample["bones"] if bone["name"] == names[1])) for sample in samples]
			worst = max(range(256), key=lambda i: (elbows[i] - elbows[i - 1]).length)

			# Fast continuous motion shrinks with the interval; a branch flip remains large at fine resolution.
			request["times"] = [((worst - 1 + i / 128) / 256) % 1 for i in range(129)]
			refined = session.client.Request(request)["samples"]
			elbows = [Vector(next(bone["position"] for bone in sample["bones"] if bone["name"] == names[1])) for sample in refined]
			largest = max((after - before).length for before, after in zip(elbows, elbows[1:]))
			assert largest < 0.05 * upper_length, (mesh.name, vertex, largest, upper_length)
			request["times"] = [request["times"][i] for i in (128, 64, 0)]
			assert session.client.Request(request)["samples"] == [refined[i] for i in (128, 64, 0)], "Arm pose depends on sampling history"
			results.append({"surface": mesh.name, "vertex": vertex, "fine_step_elbow_motion": largest})
			preview.Stop()
	return {"success": True, "contact_cases": results, "reverse_sampling_deterministic": True}


def CheckActualPath(addon, preview, strike_tool, rig_obj, executable):
	"""Compare cached achieved paths with independent production solves and exercise edit-completion scheduling."""
	# Bind the saved controls before taking the stable authored-input baseline.
	preview.Start(bpy.context, rig_obj, executable)
	params = strike_tool.ActiveStrike(rig_obj)

	# Force a missed key so achieved-versus-requested checks do not depend on the artist's saved pose.
	params.samples[params.active_samples].poses[0].control.location.z += 10.0
	preview.Update()
	session = preview.SESSION
	settings = rig_obj.data.rylogic_rig.strike
	client = session.client
	with patch.object(client, "Request", wraps=client.Request) as request:
		# Quiet-time debounce suppresses dense sampling during frequent property changes.
		session.actual_path = []
		session.path_changed_at = preview.time.monotonic()
		session.RefreshActualPath()
		assert request.call_count == 0
		session.path_changed_at -= 1
		window = SimpleNamespace(modal_operators=[object()])
		with patch.object(preview, "bpy", SimpleNamespace(context=SimpleNamespace(window_manager=SimpleNamespace(windows=[window])))):
			# Even an unmoved held G/R operation must not start full-trajectory work.
			session.RefreshActualPath()
			assert request.call_count == 0
		session.RefreshActualPath()
		assert 0 < len(session.actual_path) <= 8
		lines = {}
		strike_tool.DrawLines(rig_obj, lambda colour, width, points: lines.update({colour: points}))
		assert "ACTUAL_PATH" not in lines, "A partial path was shown as complete"
		for _ in range(strike_tool.PATH_SAMPLES // 8):
			# The ordinary timer path must finish sampling even when the displayed pose has not changed.
			preview.Update()
		assert len(session.actual_path) == strike_tool.PATH_SAMPLES
		assert all(len(call.args[0]["times"]) <= 8 for call in request.call_args_list), "Refresh blocked on a whole trajectory"

	# Cached positions must be the achieved head, not the requested spline or an approximation.
	independent = json.loads(session.signature)
	independent.update(times=[i / strike_tool.PATH_SAMPLES for i in range(strike_tool.PATH_SAMPLES)], goal_times=[], diagnostics_only=True)
	samples = client.Request(independent)["samples"]
	assert max((point - Vector(sample["hands"][0]["head"]["position"])).length for (point,), sample in zip(session.actual_path, samples)) < 1e-6
	assert any((point - Vector(sample["hands"][0]["goal"]["position"])).length > 0.001 for (point,), sample in zip(session.actual_path, samples))
	lines = {}
	strike_tool.DrawLines(rig_obj, lambda colour, width, points: lines.update({colour: points}))
	assert len(lines["ACTUAL_PATH"]) == 2 * strike_tool.PATH_SAMPLES and "PATH" in lines
	cached = session.actual_path
	settings.time = 0.321
	preview.Update()
	assert session.actual_path is cached, "Time scrubbing invalidated an authored-input cache"

	# Inspect invalidation before the timer can start another batch on a slow solve.
	params.samples[params.active_samples].poses[0].control.location.x += 0.01
	session.Update()
	assert not session.actual_path
	session.path_changed_at -= 1
	session.RefreshActualPath()
	assert session.actual_path
	addon.strike_blend.Selected(params).lean += 0.01
	session.Update()
	assert not session.actual_path
	session.path_changed_at -= 1
	session.RefreshActualPath()
	surface = addon.strike_surface.Settings(rig_obj)
	surface.target.location.x += 0.01
	bpy.context.view_layer.update()
	session.Update()
	assert not session.actual_path
	return {"success": True, "actual_path_samples": len(samples), "modal_deferral": True, "incremental_refresh": True, "partial_path_hidden": True, "scrub_cache_reused": True, "key_parameter_target_invalidation": True}


def CheckLoopLimits(addon, preview, rig_obj, executable):
	"""Find a real whole-loop violation, reject stale samples and include every sampled phase without changing the target."""
	# Tight limits make the fixture independent of the artist's saved range choices.
	rig = rig_obj.data.rylogic_rig
	rig.rom_loop_samples = 24
	for bone in rig_obj.data.bones:
		joint = bone.rylogic_rig
		if joint.use_limit:
			joint.swing_x_min = joint.swing_x_max = joint.swing_z_min = joint.swing_z_max = joint.twist_min = joint.twist_max = 0.0
	preview.Start(bpy.context, rig_obj, executable)
	session = preview.SESSION
	target = session.Request()[0].get("target")
	session.playing = session.touring = True
	assert bpy.ops.rylogic_rig.check_loop_limits() == {"FINISHED"}
	assert not session.playing and not session.touring
	session.LoopLimitStep()
	assert session.limit_check.pending
	params = addon.strike_tool.ActiveStrike(rig_obj)
	duration = params.duration
	params.duration = 1.5 if duration != 1.5 else 1.6
	session.LoopLimitStep()
	assert not session.limit_check.current and not session.limit_check.pending
	try:
		session.ExpandLoopLimits()
	except ValueError:
		pass
	else:
		raise AssertionError("A stale loop check was allowed to expand authored limits")
	params.duration = duration

	# Moving the current contact's surface must invalidate the scan even when no animation parameter changes.
	session.BeginLoopLimitCheck()
	session.LoopLimitStep()
	surface = addon.strike_surface.Settings(rig_obj)
	mesh = addon.strike_surface.Meshes(surface)[0]
	original_x = mesh.location.x
	mesh.location.x += 0.01
	bpy.context.view_layer.update()
	session.LoopLimitStep()
	assert not session.limit_check.current and not session.limit_check.pending
	mesh.location.x = original_x
	bpy.context.view_layer.update()

	# Completion must navigate to an actual unconstrained violation, measured in the same rest frame as the overlay.
	session.BeginLoopLimitCheck()
	check = session.limit_check
	while check.pending:
		session.LoopLimitStep()
	preview.Update()
	assert check.current and check.worst is not None
	excess, phase, name = check.worst
	assert excess > addon.limits.LIMIT_TOLERANCE
	assert session.ignore_limits
	assert abs(rig.strike.time - phase) < 1e-6
	assert rig_obj.data.bones.active.name == name
	actual = addon.limits.LimitExcess(rig_obj.data.bones[name].rylogic_rig, addon.limits.PoseRotation(rig_obj.pose.bones[name]))
	assert abs(actual - excess) < 2e-5, (name, phase, actual, excess)
	assert addon.strike_tool.LAST_PHASE in check.phases
	assert all(i / rig.rom_loop_samples in check.phases for i in range(rig.rom_loop_samples))
	assert session.Request()[0].get("target") == target

	# Time scrubbing is not an authored edit; expansion must include all phases, not only the displayed one.
	rig.strike.time = 0.2
	session.LoopLimitStep()
	assert check.current
	assert bpy.ops.rylogic_rig.expand_loop_limits() == {"FINISHED"}
	for name, rotations in check.samples.items():
		assert all(addon.limits.LimitExcess(rig_obj.data.bones[name].rylogic_rig, rotation) <= addon.limits.LIMIT_TOLERANCE for rotation in rotations), name
	assert not check.current
	return {"success": True, "poses": len(check.phases), "worst_phase": phase, "worst_excess_radians": excess, "worst_bone": check.worst[2], "stale_motion_and_target_rejected": True, "whole_loop_expansion": True, "target_unchanged": True, "scrubbing_keeps_results": True}


def CheckPreviewLimits(addon, preview, rig_obj, executable):
	"""Bypass native constraints, include the evaluated pose, and resume enforcement without restarting or altering export."""
	# Tight fixture limits guarantee violations independently of changes to the artist's saved pose.
	rig = rig_obj.data.rylogic_rig
	for bone in rig_obj.data.bones:
		joint = bone.rylogic_rig
		if joint.use_limit:
			joint.swing_x_min = joint.swing_x_max = joint.swing_z_min = joint.swing_z_max = joint.twist_min = joint.twist_max = 0.0
	preview.Start(bpy.context, rig_obj, executable)
	session = preview.SESSION
	session.ignore_limits = True
	preview.Update()
	client = session.client
	request, _ = session.Request()
	exported = addon.rig_desc.BuildRigDesc(rig_obj)
	assert any("limit" in bone for bone in exported["bones"])
	assert not any("limit" in bone for bone in request["rig"]["bones"])
	assert any("limit" in bone for bone in session.rig["bones"]), "Bypass mutated cached authored data"
	violations = sum(addon.limits.LimitExcess(bone.bone.rylogic_rig, addon.limits.PoseRotation(bone)) > addon.limits.LIMIT_TOLERANCE for bone in rig_obj.pose.bones)
	assert violations > 0, "Fixture must exercise an actually excluded native pose"
	assert addon.limits.ExpandToPose(rig_obj, rig.rom_padding) == violations
	assert all(addon.limits.LimitExcess(bone.bone.rylogic_rig, addon.limits.PoseRotation(bone)) <= addon.limits.LIMIT_TOLERANCE for bone in rig_obj.pose.bones)

	# Re-enabling constraints must use newly expanded ranges, not the snapshot from preview startup.
	session.ignore_limits = False
	preview.Update()
	assert session.client is client
	request, _ = session.Request()
	actual = {bone["name"]: bone.get("limit") for bone in request["rig"]["bones"]}
	expected = {bone["name"]: bone.get("limit") for bone in addon.rig_desc.BuildRigDesc(rig_obj)["bones"]}
	assert actual == expected
	assert actual != {bone["name"]: bone.get("limit") for bone in session.rig["bones"]}

	# Stopping/restarting must reset a temporary bypass rather than leaving later authoring unconstrained.
	session.ignore_limits = True
	preview.Stop()
	preview.Start(bpy.context, rig_obj, executable)
	assert not preview.SESSION.ignore_limits
	return {"success": True, "expanded_joints": violations, "preview_only_bypass": True, "export_preserves_limits": True, "live_expansion_without_restart": True, "restart_resets_bypass": True}


def CheckBlend(addon, preview, strike_tool, rig_obj, executable):
	"""Exercise full-volume blending, native coverage diagnostics and isolated sample editing on the real Mind."""
	# All fixture changes are confined to this disposable process, never written to the source assets.
	preview.Start(bpy.context, rig_obj, executable)
	session = preview.SESSION
	request, _ = session.Request(blended=True)
	params = next(activity["params"] for activity in request["gait"]["activities"] if activity["name"] == request["activity"])
	template = params["samples"][0]
	surface = addon.strike_surface.Settings(rig_obj)
	sites = []
	mesh = addon.strike_surface.Meshes(surface)[0]
	far = mesh.copy()
	surface.collection.objects.link(far)
	far.location.y -= 0.2
	bpy.context.view_layer.update()
	for mesh in addon.strike_surface.Meshes(surface):
		# Four actual mesh corners establish lateral, height and depth coverage.
		vertices = mesh.data.vertices
		for index in (0, 1, len(vertices) - 2, len(vertices) - 1):
			point = mesh.matrix_world @ vertices[index].co
			if tuple(point) not in sites:
				sites.append(tuple(point))
	assert len(sites) >= 4
	low, high = min(point[2] for point in sites), max(point[2] for point in sites)
	assert high > low
	params["samples"] = [json.loads(json.dumps({**template, **dict(zip(("x", "y", "z"), point)), "lean": -0.4 + (point[2] - low) / (high - low)})) for point in sites]
	for sample in params["samples"]:
		# Independent transforms vary linearly with height, allowing an exact interior interpolation check.
		sample["poses"][0]["x"] += 0.1 * (sample["z"] - low) / (high - low)
	request["times"], request["goal_times"] = [params["keys"][0]["time"], params["contact"], 0.9], []
	for sample, point in zip(params["samples"], sites):
		# Signed lean must reproduce exactly at all extrema and reach the real native pose solver without clamping.
		request["target"] = {"position": list(point), "normal": [0, 1, 0]}
		response = session.client.Request(request)
		assert abs(response["blend"]["lean"] - sample["lean"]) < 2e-6
		result = response["samples"][0]
		layout, pose = params["keys"][0], sample["poses"][0]
		key = addon.strike_path.Key(time=layout["time"], frame=layout["frame"], pos=tuple(pose[axis] for axis in ("x", "y", "z")), rot=tuple(pose[axis] for axis in ("rx", "ry", "rz")))
		body, strike = preview.Frame(result["body"]), preview.Frame(result["strike"])
		expected = addon.strike_path.KeyPose(key, params["hands"], (tuple(body.translation), tuple(body.to_quaternion())), (tuple(strike.translation), tuple(strike.to_quaternion())))
		assert (Vector(result["hands"][0]["goal"]["position"]) - Vector(expected[0])).length < 2e-5
	centre = sum((Vector(point) for point in sites), Vector()) / len(sites)
	request["target"]["position"] = list(centre)
	response = session.client.Request(request)
	assert abs(response["blend"]["lean"] - sum(sample["lean"] for sample in params["samples"]) / len(sites)) < 2e-6
	assert (Vector(response["blend"]["position"]) - centre).length < 2e-6
	request["times"].reverse()
	assert list(reversed(session.client.Request(request)["samples"])) == response["samples"]

	# A target outside coverage retains its real contact, while the body controls use a point on the authored boundary.
	outside = centre + Vector((0, 0, high - low + 0.5))
	request["target"]["position"] = list(outside)
	response = session.client.Request(request)
	assert (Vector(response["blend"]["position"]) - outside).length > 0.1
	assert all((Vector(sample["strike"]["position"]) - outside).length < 2e-6 for sample in response["samples"])
	assert -0.4 - 2e-6 <= response["blend"]["lean"] <= 0.6 + 2e-6

	# Editing one sample and inspecting the complete native field must not overwrite one another's stored controls.
	author = strike_tool.ActiveStrike(rig_obj)
	first = author.samples[0]
	# Own the disposable fixture's full 3D bookmark; it does not depend on retired depth settings.
	first.has_surface = True
	first.x, first.y, first.z = surface.target.matrix_world.translation
	author.active_samples = 0
	addon.strike_surface.Sync(rig_obj)
	geometry = addon.strike_surface.Geometry(rig_obj)
	vertices, triangles, _ = geometry
	point = sum((vertices[index] for index in triangles[-1]), Vector()) / 3
	_, normal = addon.strike_surface.Contact(geometry, point)
	assert addon.strike_blend.Pick(rig_obj, point + normal * 2, -normal, new_sample=True)
	second_index = author.active_samples
	first = author.samples[0]
	second = author.samples[second_index]
	second.lean = 0.7
	second.poses[0].control.location.z += 0.03
	second_keys = strike_tool.ReadKeys(author, second)
	first_keys = strike_tool.ReadKeys(author, first)
	assert first_keys != second_keys
	first.lean = 0.2
	author.active_samples = 0
	bpy.context.view_layer.update()
	assert author.blend_mode == "EDIT"
	assert (surface.target.matrix_world.translation - Vector((first.x, first.y, first.z))).length < 2e-6, preview.STATUS
	isolated, _ = session.Request()
	isolated["times"], isolated["goal_times"] = [], []
	isolated["target"]["position"] = [second.x, second.y, second.z]
	assert len(next(item["params"] for item in isolated["gait"]["activities"] if item["name"] == request["activity"])["samples"]) == 1
	assert abs(session.client.Request(isolated)["blend"]["lean"] - 0.2) < 2e-6
	author.blend_mode = "PREVIEW"
	blended, _ = session.Request()
	blended["times"], blended["goal_times"] = [], []
	blended["target"]["position"] = [second.x, second.y, second.z]
	assert abs(session.client.Request(blended)["blend"]["lean"] - 0.7) < 2e-6
	assert abs(first.lean - 0.2) < 2e-6

	# Selecting a saved sample exits blend testing and restores the real contact without an extra operator.
	author.active_samples = second_index
	bpy.context.view_layer.update()
	assert author.blend_mode == "EDIT"
	assert (surface.target.matrix_world.translation - Vector((second.x, second.y, second.z))).length < 2e-6
	session.Update()
	assert abs(session.blend["lean"] - 0.7) < 2e-6
	author.active_samples = 0
	session.Update()
	assert abs(session.blend["lean"] - 0.2) < 2e-6
	assert abs(second.lean - 0.7) < 2e-6

	# Inserting a shared phase must sample each trajectory independently, preserving both original paths at that phase.
	rig_obj.data.rylogic_rig.strike.time = 0.333
	expected = {}
	for index in (0, second_index):
		author.active_samples = index
		session.Update()
		expected[index] = preview.Frame(session.sample["hands"][0]["goal"])
	author.active_samples = 0
	inserted = strike_tool.AddKey(bpy.context, rig_obj)
	for index in (0, second_index):
		author.active_samples = index
		session.Update()
		actual = preview.Frame(session.sample["hands"][0]["goal"])
		assert (actual.translation - expected[index].translation).length < 3e-5
		assert actual.to_quaternion().rotation_difference(expected[index].to_quaternion()).angle < 1e-3
		assert len(author.samples[index].poses) == len(author.keys)
	author.active_keys = inserted
	controls = [sample.poses[inserted].control.name for sample in author.samples]
	bpy.context.view_layer.objects.active = rig_obj
	assert bpy.ops.rylogic_rig.item_remove(collection="ACTIVITY_LIST", param="keys") == {"FINISHED"}
	assert all(name not in bpy.data.objects for name in controls)
	for sample, expected_keys in ((first, first_keys), (second, second_keys)):
		# Rebinding grip/head editing origins can round a position by one float ULP; compare the authored geometry, not bit patterns.
		actual_keys = strike_tool.ReadKeys(author, sample)
		assert len(actual_keys) == len(expected_keys)
		for actual, expected in zip(actual_keys, expected_keys, strict=True):
			assert (actual.time, actual.frame) == (expected.time, expected.frame)
			assert (Vector(actual.pos) - Vector(expected.pos)).length < 1e-6
			assert (Vector(actual.rot) - Vector(expected.rot)).length < 1e-6
	return {"success": True, "extrema": len(sites), "independent_pose_endpoints": True, "interior_linear_precision": True, "outside_keeps_actual_contact": True, "sample_edit_isolation": True, "automatic_sample_restore": True, "reverse_sampling": True, "per_sample_native_insertion": True, "shared_key_removal": True}


def CheckBareHands(preview, strike_tool, rig_obj, executable):
	"""Exercise the real two-fist activity with a different strike's tool still linked."""
	# Capture the artist's keyed channels, then start with open hands to rule out stale pose data.
	animation = rig_obj.animation_data or rig_obj.animation_data_create()
	animation.action = bpy.data.actions["Fist"]
	bpy.context.scene.frame_set(1)
	fist = {bone.name: bone.matrix_basis.copy() for bone in rig_obj.pose.bones if bone.name.startswith(("thumb.", "f_index.", "f_middle.", "f_ring."))}
	assert len(fist) == 24 and any(frame.translation.length > 0.001 for frame in fist.values())
	animation.action = None
	for name in fist:
		rig_obj.pose.bones[name].matrix_basis = Matrix.Identity(4)

	# A bare-handed activity must not depend on any grip metadata.
	rig = rig_obj.data.rylogic_rig
	chop = rig.active_activity
	tool = rig.strike.tool_instance
	frames = rig.strike.tool_frames
	rig.strike.tool_frames = None
	try:
		# Use separate fist goals so taking either hand as the shared key fails.
		rig.active_activity = next(i for i, item in enumerate(rig.activities) if item.name == "tear")
		params = strike_tool.ActiveStrike(rig_obj)
		params.blend_mode = "EDIT"
		sample = params.samples[params.active_samples]
		sample.windup_spacing, sample.spacing, sample.follow_spacing = 1.5, 0.4, 2.25
		rig.strike.time = 0.321
		preview.Start(bpy.context, rig_obj, executable)
		session = preview.SESSION
		assert "tool" not in session.Request()[0] and tool.hide_viewport
		# The solved wrist may miss a goal, but every digit must still match its parent-local key.
		for name, frame in fist.items():
			actual = rig_obj.pose.bones[name].matrix_basis
			assert (actual.translation - frame.translation).length < 1e-5, name
			assert abs(actual.to_quaternion().dot(frame.to_quaternion())) > 0.99999, name
		left, right = [Vector(hand["goal"]["position"]) for hand in session.sample["hands"]]
		assert (left - right).length > 0.01

		# Measure goals rather than solved wrists: the widest poses intentionally exceed the rig's reach.
		request, _ = session.Request()
		request.update(times=[0, params.windup, params.contact, params.follow, 0.99999], goal_times=[], diagnostics_only=True)
		poses = session.client.Request(request)["samples"]
		gaps = []
		for pose in poses:
			# Palm and thumb directions reflect across the midplane; opposite local finger axes preserve the hands' handedness.
			a, b = [preview.Frame(hand["goal"]) for hand in pose["hands"]]
			gap = a.translation - b.translation
			gaps.append(gap.length)
			normal = gap.normalized()
			for axis, sign in enumerate((1, -1, 1)):
				direction = a.to_3x3().col[axis]
				reflected = direction - 2 * direction.dot(normal) * normal
				assert (reflected - sign * b.to_3x3().col[axis]).length < 1e-4
		reach = gaps[2] / sample.spacing
		for gap, factor in zip(gaps, (1.5, 1.5, 0.4, 2.25, 1.5), strict=True):
			assert abs(gap - factor * reach) < 1e-5, gaps

		# Both complete trajectories and both residuals must be visible.
		session.path_changed_at -= 1
		for _ in range((strike_tool.PATH_SAMPLES + 7) // 8):
			session.RefreshActualPath()
		lines = {}
		strike_tool.DrawLines(rig_obj, lambda colour, width, points: lines.setdefault(colour, []).append(points))
		for colour in ("PATH", "ACTUAL_PATH", "RESIDUAL"):
			assert len(lines[colour]) == 2 and lines[colour][0] != lines[colour][1]

		# Spacing is applied once, even after inserting a shared key.
		count = len(params.keys)
		strike_tool.AddKey(bpy.context, rig_obj)
		assert len(params.keys) == count + 1
		for hand, expected in zip(session.sample["hands"], (left, right), strict=True):
			assert (Vector(hand["goal"]["position"]) - expected).length < 3e-5
	finally:
		# Restore the tool-bearing activity before checking its independent mode.
		preview.Stop()
		rig.active_activity = chop
		rig.strike.tool_frames = frames
		bpy.context.view_layer.objects.active = rig_obj

	# The same linked instance must work again without relinking or restarting playback.
	params = strike_tool.ActiveStrike(rig_obj)
	preview.Start(bpy.context, rig_obj, executable)
	for bare in (False, True, False):
		params.bare_hands = bare
		preview.SESSION.Update()
		assert ("tool" not in preview.SESSION.Request()[0]) == bare
		assert tool.hide_viewport == bare and rig.strike.tool_instance == tool
		# The wrapped tool must not inherit the bare fist's knuckle shift.
		name = "f_index.01.R"
		offset = rig_obj.pose.bones[name].matrix_basis.translation
		assert (offset - (fist[name].translation if bare else Vector())).length < 1e-5, (bare, offset)
	return {"success": True, "tear_paths": 2, "shared_key": True, "linked_tool_reused": True, "mirrored_goals": True, "gaps_metres": gaps}


def Main(args):
	"""Prove native preview behavior with the supplied Mind and pickaxe source assets."""
	# Test an explicit package when supplied; otherwise use this checkout rather than a potentially stale installed copy.
	sys.path.insert(0, args.addon_root or str(Path(__file__).parent.parent))
	addon = importlib.import_module("rylogic-procedural-animation")
	assert Path(addon.__file__).resolve().parent.parent == Path(args.addon_root or Path(__file__).parent.parent).resolve(), addon.__file__
	bpy.ops.preferences.addon_enable(module=addon.__name__)
	bpy.ops.wm.open_mainfile(filepath=args.rig)
	preview = importlib.import_module(addon.__name__ + ".strike_preview")
	strike_tool = importlib.import_module(addon.__name__ + ".strike_tool")
	rigs = [obj for obj in bpy.context.scene.objects if obj.type == "ARMATURE" and obj.data.rylogic_rig.chains]
	assert len(rigs) == 1, [obj.name for obj in rigs]
	rig_obj = rigs[0]
	rig_name = rig_obj.name
	rig = rig_obj.data.rylogic_rig
	rig.active_activity = next(index for index, item in enumerate(rig.activities) if item.name == "chop-1h-overhead")
	bpy.context.view_layer.objects.active = rig_obj
	settings = rig.strike
	settings.tool_file = args.tool
	settings.tool_collection = "Pickaxe1H_0.Source"
	settings.handle_collection = "Pickaxe1H.Physics"
	preview.LinkTool(bpy.context, rig_obj)
	if addon.strike_surface.Settings(rig_obj).target is None:
		# Contact geometry owns the position and normal; no centre/radius target remains.
		addon.strike_surface.Create(bpy.context, rig_obj)
	bpy.context.view_layer.update()
	before = {bone.name: bone.matrix_basis.copy() for bone in rig_obj.pose.bones}
	rest = {bone.name: bone.matrix_local.copy() for bone in rig_obj.data.bones}
	connected = {bone.name: bone.use_connect for bone in rig_obj.data.bones}
	muted = {(bone.name, constraint.name): constraint.mute for bone in rig_obj.pose.bones for constraint in bone.constraints}
	action = rig_obj.animation_data.action if rig_obj.animation_data else None
	slot = rig_obj.animation_data.action_slot if rig_obj.animation_data else None
	target = addon.strike_surface.Settings(rig_obj).target.matrix_world.copy()
	try:
		if args.bare_hands_only:
			return CheckBareHands(preview, strike_tool, rig_obj, args.p3d)
		if args.tool_switch_only:
			return CheckToolSwitch(addon, preview, rig_obj, args.p3d)
		if args.undo_granularity_only:
			return CheckUndoGranularity(preview, strike_tool, rig_obj, args.p3d)
		if args.corners_only:
			return CheckCorners(addon, preview, rig_obj, args.p3d)
		if args.playback_only:
			return CheckPlayback(preview, rig_obj, args.p3d)
		if args.loop_limits_only:
			return CheckLoopLimits(addon, preview, rig_obj, args.p3d)
		if args.limits_only:
			return CheckPreviewLimits(addon, preview, rig_obj, args.p3d)
		if args.actual_path_only:
			return CheckActualPath(addon, preview, strike_tool, rig_obj, args.p3d)
		if args.elbow_only:
			return CheckElbowContinuity(addon, preview, strike_tool, rig_obj, args.p3d)
		if args.feet_only:
			return CheckFeet(addon, preview, strike_tool, rig_obj, args.p3d)
		if args.twist_only:
			return CheckTorsoTwist(preview, rig_obj, args.p3d)
		if args.body_motion_only:
			return CheckBodyMotion(preview, rig_obj, args.p3d)
		if args.blend_only:
			return CheckBlend(addon, preview, strike_tool, rig_obj, args.p3d)
		if args.surface_only:
			return CheckSurface(addon, preview, strike_tool, rig_obj, args.p3d)[0]
		# A focused selector proves button lifecycle without rerunning the unrelated pose and file-lifecycle checks.
		if args.restart_only:
			CheckPreviewRestart(addon, preview, rig_obj, args.p3d)
			return {"success": True, "preview_restart": True}
		if args.undo_only:
			# The focused history selector does not repeat unchanged live-drag, sampling or export checks.
			rig_obj = CheckUndoPreview(preview, strike_tool, rig_obj, args.p3d)
			return {"success": True, "automatic_history": ["translate", "reflected_rotate"], "preview_resumes": True, "redo_survives_resume": True, "follows_restored_activity": True, "rig_rename_identity": True, "stop_cancels_resume": True, "save_load_cancels_resume": True, "invalid_activity_diagnostic": True}
		if args.direct_keys_only:
			# Undo replaces RNA identities; cleanup must use the current rig rather than the old wrapper.
			result, rig_obj = CheckDirectKeys(addon, preview, strike_tool, rig_obj, args.p3d)
			settings = rig_obj.data.rylogic_rig.strike
			return result
		if args.save_only:
			result, rig_obj = CheckSavePreview(addon, preview, strike_tool, rig_obj, args.p3d)
			settings = rig_obj.data.rylogic_rig.strike
			return result
		if args.insert_only:
			# Creation is checked independently of the unchanged full live-drag and lifecycle checks.
			result, rig_obj = CheckInsertKeys(addon, preview, strike_tool, rig_obj, args.p3d)
			return result
		if args.hand_controls_only:
			# The control-origin change does not require a different native runtime or interpolation algorithm.
			result, rig_obj = CheckHandControls(addon, preview, strike_tool, rig_obj, args.p3d)
			return result

		# The preview must animate the actual rig and move the linked tool with the solved hand.
		preview.Start(bpy.context, rig_obj, args.p3d)
		settings.time = 0.38
		first = preview.SESSION.sample
		settings.time = 0.6
		contact = preview.SESSION.sample
		assert first["bones"] != contact["bones"], "Native bone poses did not move"
		grip, head = preview.ToolFrames(rig_obj, strike_tool.ActiveStrike(rig_obj).hands)
		actual_head = settings.tool_instance.matrix_world @ head
		assert (actual_head.translation - Vector(contact["hands"][0]["head"]["position"])).length < 1e-5, "Tool did not follow solved hand"
		assert any(item.is_instance and item.object.type == "MESH" and item.object.original in list(settings.tool_instance.instance_collection.all_objects) for item in bpy.context.evaluated_depsgraph_get().object_instances), "Linked tool has no displayed mesh instances"
		for item in contact["bones"]:
			# A merely populated response is insufficient: Blender must display those exact model-space transforms.
			matrix = rig_obj.matrix_world @ rig_obj.pose.bones[item["name"]].matrix
			expected = preview.Frame(item)
			assert (matrix.translation - expected.translation).length < 2e-5, (item["name"], list(matrix.translation), list(expected.translation))
			assert matrix.to_quaternion().rotation_difference(expected.to_quaternion()).angle < 1e-3, item["name"]

		# Reverse scrubbing must not retain solver history.
		settings.time = 0.1
		settings.time = 0.6
		assert preview.SESSION.sample == contact, "Scrubbing backwards changed the result"
		old_goal = Vector(contact["hands"][0]["goal"]["position"])
		surface = addon.strike_surface.Settings(rig_obj)
		surface.target.matrix_world.translation += Vector((0.2, 0, 0.1))
		preview.Update()
		moved = preview.SESSION.sample
		assert (Vector(moved["hands"][0]["goal"]["position"]) - old_goal).length > 0.02, "Moving the target did not change contact"

		# The constrained contact retains its rig owner and never changes the shared keys.
		keys = strike_tool.ReadKeys(strike_tool.ActiveStrike(rig_obj))
		bpy.context.view_layer.objects.active = surface.target
		assert preview.Armature(bpy.context) == rig_obj
		point, normal = addon.strike_surface.Sync(rig_obj)
		assert normal.length > 0.999
		assert keys == strike_tool.ReadKeys(strike_tool.ActiveStrike(rig_obj))

		# Direct insertion while native torso motion is active uses the runtime's actual coordinate frames.
		settings.time = 0.38
		preview.Update()
		native_body = preview.Frame(preview.SESSION.sample["body"])
		frames = strike_tool.Frames(rig_obj, strike_tool.ActiveStrike(rig_obj))
		assert (Vector(frames.body[0]) - native_body.translation).length < 1e-6
		head_pose = preview.Frame(preview.SESSION.sample["hands"][0]["goal"])
		captured = strike_tool.AddKey(bpy.context, rig_obj)
		preview.Update()
		settings.time = strike_tool.ActiveStrike(rig_obj).keys[captured].time
		preview.Update()
		captured_goal = preview.Frame(preview.SESSION.sample["hands"][0]["goal"])
		assert (captured_goal.translation - head_pose.translation).length < 2e-5, "Native body-frame insertion did not round-trip"

		# A request-boundary error must not terminate the worker or manufacture a successful empty sample.
		client = preview.SESSION.client
		request = {"rig": preview.SESSION.rig, "gait": preview.SESSION.gait, "activity": preview.SESSION.activity, "times": [1], "goal_times": []}
		try:
			# The half-open cycle domain is explicit.
			client.Request(request)
			raise AssertionError("Native preview accepted time 1")
		except ValueError as error:
			# The error must describe the invalid request.
			assert "[0,1)" in str(error), str(error)
		request["times"] = [0.6]
		assert client.Request(request)["samples"]

		# Saving or undoing stops the preview and restores the authored rig without writing either source asset.
		restore_marker = rig_obj[preview.RESTORE_KEY]
		preview.BeforeChange()
		assert preview.SESSION is None and client.process.poll() is not None
		assert rig_obj.animation_data.action == action
		assert rig_obj.animation_data.action_slot == slot
		for bone in rig_obj.pose.bones:
			# Bone overrides are never baked into the original action.
			assert all(abs(bone.matrix_basis[i][j] - before[bone.name][i][j]) < 1e-5 for i in range(4) for j in range(4)), bone.name
			assert all(abs(bone.bone.matrix_local[i][j] - rest[bone.name][i][j]) < 1e-6 for i in range(4) for j in range(4)), ("Rest bone changed", bone.name)
			assert bone.bone.use_connect == connected[bone.name]
			assert all(constraint.mute == muted[bone.name, constraint.name] for constraint in bone.constraints)
		rig_obj[preview.RESTORE_KEY] = restore_marker
		rig_obj.animation_data.action = None
		preview.AfterChange()
		assert preview.RESTORE_KEY not in rig_obj and rig_obj.animation_data.action == action, "Undo recovery lost the original action"
		rig_name, action_name = rig_obj.name, action.name if action else None
		result = {"success": True, "rig": rig_name, "bones": len(contact["bones"]), "linked_tool": settings.tool_instance.name, "target_delta": (Vector(moved["hands"][0]["goal"]["position"]) - old_goal).length, "contact_error_m": contact["hands"][0]["error"], "body_insert_error_m": (captured_goal.translation - head_pose.translation).length}

		# Exercise Blender's real save/load handlers, using only a disposable copy of the input document.
		with tempfile.TemporaryDirectory(prefix="strike_preview_smoke_") as folder:
			# Source .blend files are never overwritten.
			preview.Start(bpy.context, rig_obj, args.p3d)
			worker = preview.SESSION.client
			path = str(Path(folder) / "preview.blend")
			bpy.ops.wm.save_as_mainfile(filepath=path)
			assert preview.SESSION is not None and worker.process.poll() is not None, "Saving did not resume the native preview"
			bpy.ops.wm.open_mainfile(filepath=path)
			rig_obj = bpy.data.objects[rig_name]
			settings = rig_obj.data.rylogic_rig.strike
			assert preview.RESTORE_KEY not in rig_obj, "Saved a temporary preview snapshot"
			assert (rig_obj.animation_data.action.name if rig_obj.animation_data.action else None) == action_name
			assert all(bone.use_connect == connected[bone.name] for bone in rig_obj.data.bones)
			bpy.context.view_layer.objects.active = rig_obj

			# Blender undo snapshots can capture a preview while its original action is detached.
			bpy.context.preferences.edit.use_global_undo = True
			bpy.ops.ed.undo_push(message="Authored strike")
			preview.Start(bpy.context, rig_obj, args.p3d)
			bpy.ops.ed.undo_push(message="Preview strike")
			worker = preview.SESSION.client
			bpy.ops.ed.undo()
			assert preview.SESSION is None and worker.process.poll() is not None, "Undo did not stop the native preview"
			rig_obj = bpy.data.objects[rig_name]
			assert preview.RESTORE_KEY not in rig_obj, "Undo resurrected temporary preview state"
			assert (rig_obj.animation_data.action.name if rig_obj.animation_data.action else None) == action_name
			bpy.ops.ed.redo()
			rig_obj = bpy.data.objects[rig_name]
			settings = rig_obj.data.rylogic_rig.strike
			assert preview.RESTORE_KEY not in rig_obj, "Redo resurrected temporary preview state"
			assert (rig_obj.animation_data.action.name if rig_obj.animation_data.action else None) == action_name
			assert all(bone.use_connect == connected[bone.name] for bone in rig_obj.data.bones)

			# A failed native update restores the authored rig and remains visible as an error.
			bpy.context.view_layer.objects.active = rig_obj
			preview.Start(bpy.context, rig_obj, args.p3d)
			params = strike_tool.ActiveStrike(rig_obj)
			contact_time = params.contact
			params.contact = params.windup
			preview.Update()
			assert preview.SESSION is None and preview.STATUS, "Invalid keys left a stale preview active"
			params.contact = contact_time
			assert rig_obj.animation_data.action.name == action_name
			params.hands = "both"
			try:
				# Changing hands must not pass a linked tool to the two-fist solver.
				preview.Start(bpy.context, rig_obj, args.p3d)
				assert len(preview.SESSION.sample["hands"]) == 2 and "tool" not in preview.SESSION.Request()[0]
			finally:
				# Restore this example's right-handed overhead activity.
				preview.Stop()
				params.hands = "right"
			assert preview.SESSION is None and preview.RESTORE_KEY not in rig_obj

			# Object scale is separate from rigid native bone frames and must be applied exactly once.
			original_scale = rig_obj.scale.copy()
			rig_obj.scale *= 1.25
			bpy.context.view_layer.update()
			try:
				# Use the same authored asset, not a synthetic skeleton with identity transforms.
				preview.Start(bpy.context, rig_obj, args.p3d)
				for item in preview.SESSION.sample["bones"]:
					# Native model-space positions and rotations must match the displayed scaled rig.
					matrix = rig_obj.matrix_world @ rig_obj.pose.bones[item["name"]].matrix
					expected = preview.Frame(item)
					assert (matrix.translation - expected.translation).length < 2e-5, ("Scaled bone", item["name"])
					assert matrix.to_quaternion().rotation_difference(expected.to_quaternion()).angle < 1e-3, ("Scaled rotation", item["name"])
			finally:
				# Do not leave the test's scale change or a worker active on failure.
				preview.Stop()
				rig_obj.scale = original_scale
		return result
	finally:
		# Failed assertions must not strand a worker process or leave a temporary pose active.
		preview.Stop()
		current_rig = bpy.data.objects.get(rig_name)
		if current_rig is not None and addon.strike_surface.Settings(current_rig).target is not None:
			# Undo/load can replace every RNA wrapper retained by the fixture.
			addon.strike_surface.Settings(current_rig).target.matrix_world = target


if __name__ == "__main__":
	# The launcher may drop stdout, so write one explicit result file for the caller.
	parser = argparse.ArgumentParser()
	for name in ("rig", "tool", "p3d", "result"):
		# Paths are required; this smoke test never guesses which user document to open.
		parser.add_argument("--" + name, required=True)
	parser.add_argument("--addon-root", help="Directory containing the rylogic-procedural-animation add-on to validate")
	parser.add_argument("--restart-only", action="store_true")
	parser.add_argument("--direct-keys-only", action="store_true")
	parser.add_argument("--save-only", action="store_true")
	parser.add_argument("--undo-only", action="store_true")
	parser.add_argument("--insert-only", action="store_true")
	parser.add_argument("--hand-controls-only", action="store_true")
	parser.add_argument("--surface-only", action="store_true")
	parser.add_argument("--actual-path-only", action="store_true")
	parser.add_argument("--elbow-only", action="store_true")
	parser.add_argument("--feet-only", action="store_true")
	parser.add_argument("--twist-only", action="store_true")
	parser.add_argument("--body-motion-only", action="store_true")
	parser.add_argument("--blend-only", action="store_true")
	parser.add_argument("--limits-only", action="store_true")
	parser.add_argument("--loop-limits-only", action="store_true")
	parser.add_argument("--playback-only", action="store_true")
	parser.add_argument("--undo-granularity-only", action="store_true")
	parser.add_argument("--corners-only", action="store_true")
	parser.add_argument("--tool-switch-only", action="store_true")
	parser.add_argument("--bare-hands-only", action="store_true")
	arguments = parser.parse_args(sys.argv[sys.argv.index("--") + 1:])
	try:
		# Atomically publish success only after every assertion and cleanup has completed.
		result = Main(arguments)
	except Exception:
		# A background Blender exception must remain visible even without a console.
		result = {"success": False, "error": traceback.format_exc()}
	output = Path(arguments.result)
	result["pid"] = os.getpid()
	temporary = output.with_suffix(".tmp")
	temporary.write_text(json.dumps(result, indent=2), encoding="utf-8")
	temporary.replace(output)
