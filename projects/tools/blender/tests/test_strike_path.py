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
_STRIKE = strike_path.StrikeFrame((0.2, -0.7, 0.3), (0, 1, 0), _SHOULDER, 0.6, 0.5)


def _Close(a, b, tolerance=1e-6) -> bool:
	"""Report whether two sequences of numbers are equal to within 'tolerance'."""
	return all(abs(p - q) <= tolerance for p, q in zip(a, b))


def _SameRotation(a, b) -> bool:
	"""Report whether two unit quaternions are the same rotation, either sign."""
	return _Close(a, b) or _Close(a, tuple(-c for c in b))


@pytest.mark.parametrize("hands", ["left", "right", "both"])
@pytest.mark.parametrize("frame", ["body", "strike"])
def test_key_from_pose_inverts_key_pose(hands, frame):
	"""Converting a world pose to a local key preserves either frame and either hand."""
	key = strike_path.Key(time=0.4, frame=frame, pos=(0.1, -0.3, 0.2), rot=(0.5, -0.2, 0.3))
	pose = strike_path.KeyPose(key, hands, _BODY, _STRIKE)
	captured = strike_path.KeyFromPose(key.time, frame, pose, hands, _BODY, _STRIKE)
	assert captured.frame == frame and captured.time == key.time
	assert _Close(captured.pos, key.pos) and _Close(captured.rot, key.rot)


def test_right_hand_mirrors_left():
	"""A right-hand strike puts the head at the mirror image, across the body frame's YZ plane, of where a left-hand strike puts it."""
	key = strike_path.Key(time=0.0, frame="body", pos=(0.1, -0.3, 0.2), rot=(0.5, -0.2, 0.3))
	left = strike_path.KeyPose(key, "left", _BODY, _STRIKE)
	right = strike_path.KeyPose(key, "right", _BODY, _STRIKE)
	assert _Close(right[0], (2 * _SHOULDER[0] - left[0][0], left[0][1], left[0][2]))
	assert strike_path.Mirror(*strike_path.Mirror(key.pos, key.rot)) == (key.pos, key.rot)


def test_strike_frame_uses_explicit_surface_contact():
	"""Animation uses the supplied contact unchanged, with +Y along the supplied outward normal."""
	origin, rotation = _STRIKE
	assert _Close(origin, (0.2, -0.7, 0.3))
	assert _Close(strike_path.Rotate(rotation, (0, 1, 0)), (0, 1, 0))
	assert _Close(strike_path.Rotate(rotation, (0, 0, 1)), (0, 0, 1))


def test_strike_frame_without_a_target():
	"""Without a target the head lands ahead of and below the shoulder, beyond the wrist by the tool's length."""
	reach, tool = 0.6, 0.5
	origin, _ = strike_path.StrikeFrame(None, None, _SHOULDER, reach, tool)
	ahead = math.hypot(strike_path.DEFAULT_AHEAD, strike_path.DEFAULT_DROP)
	assert math.dist(origin, _SHOULDER) == pytest.approx(ahead * reach + tool)
	assert origin[0] == pytest.approx(_SHOULDER[0]) and origin[1] < _SHOULDER[1] and origin[2] < _SHOULDER[2]


@pytest.mark.parametrize("normal", [(0, 0, 1), (0, 0, -1), (0, 0.6, 0.8), (-1, 0, 0), (0.00005, 0, math.sqrt(1 - 0.00005 ** 2))])
def test_strike_frame_supports_vertical_and_sloped_normals(normal):
	"""The same contact can face upward, downward or sideways without a degenerate frame."""
	# All three axes remain perpendicular unit directions, including at the upright-frame pole.
	point = (0.2, -0.4, 0.3)
	origin, rotation = strike_path.StrikeFrame(point, normal, _SHOULDER, 0.6, 0.5)
	assert _Close(origin, point)
	assert _Close(strike_path.Rotate(rotation, (0, 1, 0)), normal)
	assert sum(component * component for component in rotation) == pytest.approx(1)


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


def test_corner_changes_direction_at_impact_without_overshooting():
	"""A contact corner has separate, nonzero approach and rebound velocities instead of continuing below the hit."""
	# Unequal key heights make the shared smooth tangent continue down through the impact.
	keys = [
		strike_path.Key(0.0, "body", (0, 0, 1), (0, 0, 0)),
		strike_path.Key(0.6, "strike", (0, 0, 0), (0, 0, 0)),
		strike_path.Key(0.8, "body", (0, 0, 0.1), (0, 0, 0)),
	]
	poses = [(key.pos, strike_path.IDENTITY) for key in keys]
	epsilon = 1e-5
	assert strike_path.SamplePath(keys, poses, 0.6 + epsilon)[0][2] < 0
	keys[1].interpolation = "corner"
	before = strike_path.SamplePath(keys, poses, 0.6 - epsilon)[0][2]
	after = strike_path.SamplePath(keys, poses, 0.6 + epsilon)[0][2]
	assert before > 0 and after > 0
	assert -before / epsilon == pytest.approx(-1 / 0.6, abs=0.001)
	assert after / epsilon == pytest.approx(0.1 / 0.2, abs=0.001)
	assert strike_path.SamplePath(keys, poses, 0.6)[0] == (0, 0, 0)


@pytest.mark.parametrize("phase", [0.0, 0.1, 0.3, 0.6, 0.7, 0.8, 0.9, 0.99999])
def test_corner_segments_follow_chords_including_loop_wrap(phase):
	"""Two corner endpoints give a straight segment even with unequal durations and a wrapped first key."""
	# The first key is after zero so both sides of the wrap must select the same unrolled segment.
	keys = [
		strike_path.Key(0.1, "body", (0, 0, 1), (0, 0, 0), "corner"),
		strike_path.Key(0.6, "strike", (0, 0, 0), (0, 0, 0), "corner"),
		strike_path.Key(0.8, "body", (1, 0, 0.1), (0, 0, 0), "corner"),
	]
	poses = [(key.pos, strike_path.IDENTITY) for key in keys]
	index = next((index - 1 for index, key in enumerate(keys) if phase < key.time), len(keys) - 1) % len(keys)
	end = (index + 1) % len(keys)
	duration = (keys[end].time - keys[index].time) % 1
	weight = ((phase - keys[index].time) % 1) / duration
	expected = tuple(a + weight * (b - a) for a, b in zip(keys[index].pos, keys[end].pos))
	assert _Close(strike_path.SamplePath(keys, poses, phase)[0], expected)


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


@pytest.mark.parametrize("across, valid", [((0.0, 0.0, 0.0), False), ((0.99, 0.0, 0.0), False), ((math.nan, 0.0, 0.0), False), ((0.9995, 0.0, 0.0), True)])
def test_validate_keys_needs_unit_separation_axes(across, valid):
	"""Separation axes are checked against the native loader's unit-length tolerance, so a zero axis is reported rather than divided by."""
	keys = _Keys((0.0, "body"), (0.6, "strike"))
	keys[1].across = across
	assert (strike_path.ValidateKeys(keys, 0.6) == []) == valid


def _Unit(v):
	"""Return 'v' scaled to unit length."""
	length = sum(c * c for c in v) ** 0.5
	return tuple(c / length for c in v)


def test_separation_turn_errors_reject_nearly_opposite_same_frame_keys():
	"""Consecutive separation axes in the same frame that are nearly opposite are reported; keys in different frames are not checked."""
	keys = _Keys((0.0, "strike"), (0.6, "strike"), (0.8, "strike"))
	assert strike_path.SeparationTurnErrors([keys]) == []
	keys[1].across = (-1.0, 0.0, 0.0)
	assert strike_path.SeparationTurnErrors([keys])
	keys[0].across, keys[1].across = (0.9995, 0.0, 0.0), (-0.9995, 0.0, 0.0)
	assert strike_path.SeparationTurnErrors([keys])
	keys[1].frame = "body"
	assert strike_path.SeparationTurnErrors([keys]) == []


def test_separation_turn_errors_reject_a_blend_that_ends_opposite():
	"""Samples that each turn from +X to 5 degrees either side of -X pass alone, but their even blend ends at exactly -X, so they are reported together."""
	off = math.radians(5)
	a = _Keys((0.0, "strike"), (0.6, "strike"), (0.8, "strike"))
	b = _Keys((0.0, "strike"), (0.6, "strike"), (0.8, "strike"))
	a[1].across = (-math.cos(off), math.sin(off), 0.0)
	b[1].across = (-math.cos(off), -math.sin(off), 0.0)
	assert strike_path.SeparationTurnErrors([a]) == []
	assert strike_path.SeparationTurnErrors([b]) == []
	assert strike_path.SeparationTurnErrors([a, b])


def test_sample_across_is_continuous_across_the_blend():
	"""Axes either side of -X after a shared +Z key give a halfway axis that changes smoothly through an even blend of the two samples."""
	a, b = _Unit((-1.0, 0.02, 0.1)), _Unit((-1.0, 0.02, -0.1))
	def AcrossAt(weight):
		keys = _Keys((0.0, "strike"), (0.6, "strike"), (0.8, "strike"))
		keys[0].across = (0.0, 0.0, 1.0)
		keys[1].across = _Unit(tuple(weight * p + (1 - weight) * q for p, q in zip(a, b)))
		return strike_path.SampleAcross(keys, _BODY, _STRIKE, 0.3)
	assert _Close(AcrossAt(0.49), AcrossAt(0.51), 0.05)