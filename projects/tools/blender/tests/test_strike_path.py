"""Tests for 'strike_path.py', the keyed tool-head path of a strike activity. Run with 'python -m pytest'."""

import importlib.util
import math
from pathlib import Path

import pytest

# The add-on's folder name is not a valid package name, and its package imports Blender, so the module is loaded from its file
_PATH = Path(__file__).resolve().parents[1] / "rylogic-procedural-animation" / "strike_path.py"
_SPEC = importlib.util.spec_from_file_location("strike_path", _PATH)
strike_path = importlib.util.module_from_spec(_SPEC)
_SPEC.loader.exec_module(strike_path)

# A shoulder and a target ahead of it and lower down, used by most tests
_SHOULDER = (0.2, 0.0, 1.4)
_BODY = strike_path.BodyFrame(_SHOULDER)
_STRIKE = strike_path.StrikeFrame((0.2, -0.8, 0.3), 0.1, _SHOULDER, 0.6, 0.5)


def _Close(a, b, tolerance=1e-6) -> bool:
	"""Report whether two sequences of numbers are equal to within 'tolerance'."""
	return all(abs(p - q) <= tolerance for p, q in zip(a, b))


def _SameRotation(a, b) -> bool:
	"""Report whether two unit quaternions are the same rotation, either sign."""
	return _Close(a, b) or _Close(a, tuple(-c for c in b))


@pytest.mark.parametrize("hands", ["left", "right", "both"])
@pytest.mark.parametrize("frame", ["body", "strike"])
def test_capture_inverts_key_pose(hands, frame):
	"""Capturing the pose that a key gives returns the key, in either frame and for either hand."""
	key = strike_path.Key(time=0.4, frame=frame, pos=(0.1, -0.3, 0.2), rot=(0.5, -0.2, 0.3))
	pose = strike_path.KeyPose(key, hands, _BODY, _STRIKE)
	captured = strike_path.CaptureKey(key.time, frame, pose, hands, _BODY, _STRIKE)
	assert captured.frame == frame and captured.time == key.time
	assert _Close(captured.pos, key.pos) and _Close(captured.rot, key.rot)


def test_right_hand_mirrors_left():
	"""A right-hand strike puts the head at the mirror image, across the body frame's YZ plane, of where a left-hand strike puts it."""
	key = strike_path.Key(time=0.0, frame="body", pos=(0.1, -0.3, 0.2), rot=(0.5, -0.2, 0.3))
	left = strike_path.KeyPose(key, "left", _BODY, _STRIKE)
	right = strike_path.KeyPose(key, "right", _BODY, _STRIKE)
	assert _Close(right[0], (2 * _SHOULDER[0] - left[0][0], left[0][1], left[0][2]))
	assert strike_path.Mirror(*strike_path.Mirror(key.pos, key.rot)) == (key.pos, key.rot)


def test_strike_frame_faces_the_shoulder():
	"""The strike frame's origin is on the side of the target nearest the shoulder, at the target's height, with +Y towards the shoulder and +Z up."""
	origin, rotation = _STRIKE
	assert _Close(origin, (0.2, -0.7, 0.3))
	assert _Close(strike_path.Rotate(rotation, (0, 1, 0)), (0, 1, 0))
	assert _Close(strike_path.Rotate(rotation, (0, 0, 1)), (0, 0, 1))


def test_strike_frame_without_a_target():
	"""Without a target the head lands ahead of and below the shoulder, beyond the wrist by the tool's length."""
	reach, tool = 0.6, 0.5
	origin, _ = strike_path.StrikeFrame(None, 0.0, _SHOULDER, reach, tool)
	ahead = math.hypot(strike_path.DEFAULT_AHEAD, strike_path.DEFAULT_DROP)
	assert math.dist(origin, _SHOULDER) == pytest.approx(ahead * reach + tool)
	assert origin[0] == pytest.approx(_SHOULDER[0]) and origin[1] < _SHOULDER[1] and origin[2] < _SHOULDER[2]


def test_strike_frame_below_the_shoulder_uses_the_runtime_cutoff():
	"""A target less than 1e-4 m sideways from below the shoulder falls back to +Y, as 'Strikes::PlanBlow' does."""
	origin, rotation = strike_path.StrikeFrame((_SHOULDER[0] + 1e-5, _SHOULDER[1], 0.3), 0.1, _SHOULDER, 0.6, 0.5)
	assert _Close(origin, (_SHOULDER[0] + 1e-5, _SHOULDER[1] + 0.1, 0.3))
	assert _Close(strike_path.Rotate(rotation, (0, 1, 0)), (0, 1, 0))


def test_path_passes_through_the_keys():
	"""The sampled path has each key's pose at its time, including across the loop from the last key to the first."""
	keys = [
		strike_path.Key(0.1, "body", (0.0, -0.2, 0.0), (0.5, 0.0, 0.0)),
		strike_path.Key(0.45, "body", (0.0, 0.25, 0.2), (-1.7, 0.0, 0.0)),
		strike_path.Key(0.6, "strike", (0.0, 0.0, 0.0), (1.9, 0.0, 0.0)),
		strike_path.Key(0.8, "body", (0.0, -0.3, -0.3), (2.6, 0.0, 0.0)),
	]
	poses = [strike_path.KeyPose(k, "left", _BODY, _STRIKE) for k in keys]
	for key, pose in zip(keys, poses):
		sample = strike_path.SamplePath(keys, poses, key.time)
		assert _Close(sample[0], pose[0]) and _SameRotation(sample[1], pose[1])

	# Before the first key the head is on the segment that wraps from the last key, so the path is continuous at the loop
	before, after = strike_path.SamplePath(keys, poses, 0.0), strike_path.SamplePath(keys, poses, 0.999)
	assert math.dist(before[0], after[0]) < 0.01


def _Keys(*times_frames):
	"""Return keys at the given (time, frame) pairs, at the origin with no rotation."""
	return [strike_path.Key(time=t, frame=f, pos=(0.0, 0.0, 0.0), rot=(0.0, 0.0, 0.0)) for t, f in times_frames]


def test_validate_keys_accepts_ordered_keys_with_a_contact_key():
	"""Increasing times with a strike-frame key at the contact time are valid."""
	keys = _Keys((0.0, "body"), (0.45, "body"), (0.6, "strike"), (0.8, "body"))
	assert strike_path.ValidateKeys(keys, 0.6) == []


def test_validate_keys_rejects_out_of_order_keys():
	"""Keys out of time order, which would give the path a segment with no duration, are reported for the preview and the export."""
	keys = _Keys((0.0, "body"), (0.45, "body"), (0.8, "body"), (0.6, "strike"), (0.8, "body"))
	assert strike_path.KeyOrderErrors(keys)
	assert strike_path.ValidateKeys(keys, 0.6)


def test_validate_keys_needs_a_strike_key_at_contact():
	"""A missing contact key, or one in the body frame or away from the contact time, is reported."""
	assert strike_path.ValidateKeys(_Keys((0.0, "body"), (0.6, "body")), 0.6)
	assert strike_path.ValidateKeys(_Keys((0.0, "body"), (0.61, "strike")), 0.6)
	assert strike_path.KeyOrderErrors(_Keys((0.0, "body"), (0.61, "strike"))) == []


def test_insert_key_replaces_the_nearest_key_at_its_time():
	"""Capturing near a key replaces only the nearest one, and keeps its time, so the contact key stays at the contact time."""
	keys = _Keys((0.0, "body"), (0.598, "body"), (0.6, "strike"), (0.8, "body"))
	captured = strike_path.Key(time=0.6015, frame="strike", pos=(1.0, 0.0, 0.0), rot=(0.0, 0.0, 0.0))
	result = strike_path.InsertKey(keys, captured, 0.005)
	assert [k.time for k in result] == [0.0, 0.598, 0.6, 0.8]
	assert result[2] is captured and result[1].frame == "body"
	assert strike_path.ValidateKeys(result, 0.6) == []


def test_insert_key_adds_a_key_away_from_others():
	"""A capture away from every key adds a key in time order."""
	result = strike_path.InsertKey(_Keys((0.0, "body"), (0.6, "strike")), strike_path.Key(time=0.3, frame="body", pos=(0.0, 0.0, 0.0), rot=(0.0, 0.0, 0.0)), 0.005)
	assert [k.time for k in result] == [0.0, 0.3, 0.6]
