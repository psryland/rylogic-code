"""The keyed tool-head path of a 'strike' activity, evaluated as the runtime does (see 'pr/animation/activity_strike.h').

A strike's keys give the tool head's pose at moments of the cycle, each in the "body" frame (on the striking shoulder) or the "strike" frame (on the
target's surface). Keys are authored for a left-hand strike: a right-hand strike mirrors them across the body. This module converts keys to and from
model space and samples the smooth path through them, so the add-on can draw the path and capture keys from a posed tool head.

The preview uses the rig's guide pose: the body frame has the model's axes and stays on the rest-pose shoulder. In the game the body frame also turns
and leans with the torso during the blow, so the path there differs a little from the preview.

Poses are (position, rotation) pairs: a 3-tuple and a unit quaternion (w, x, y, z). This module does not use Blender, so it can be tested outside it.
"""

import math
from dataclasses import dataclass

Vec = tuple[float, float, float]
Quat = tuple[float, float, float, float]
Pose = tuple[Vec, Quat]

IDENTITY: Quat = (1.0, 0.0, 0.0, 0.0)

# Where the blow lands without a strike target, ahead of and below the shoulder, in units of the arm's reach. Matches 'Strikes::DefaultAhead/Drop'.
DEFAULT_AHEAD = 0.75
DEFAULT_DROP = 0.3

# The largest difference between the contact key's time and the strike's contact time. Matches 'Strikes::ContactKeyTolerance'.
CONTACT_KEY_TOLERANCE = 1e-4


@dataclass
class Key:
	"""One key of the path, as stored in the '.gait': its time in [0,1), its frame ("body" or "strike"), its position and its rotation vector."""

	time: float
	frame: str
	pos: Vec
	rot: Vec


def Mirror(pos: Vec, rot: Vec) -> tuple[Vec, Vec]:
	"""Return a key's position and rotation vector reflected across the body's YZ plane. Mirroring twice gives the original."""
	# A reflection negates X of a position, and the Y and Z parts of a rotation axis
	return (-pos[0], pos[1], pos[2]), (rot[0], -rot[1], -rot[2])


def KeyPose(key: Key, hands: str, body: Pose, strike: Pose) -> Pose:
	"""Return the model-space tool-head pose of 'key' for a strike with 'hands' ("left", "right" or "both"), given the body and strike frames.

	For a two-hand strike this is the keyed pose between the fists.
	"""
	# Keys are authored for the left hand
	pos, rot = (key.pos, key.rot) if hands != "right" else Mirror(key.pos, key.rot)
	return Compose(_Frame(key.frame, body, strike), (pos, FromRotationVector(rot)))


def CaptureKey(time: float, frame: str, pose: Pose, hands: str, body: Pose, strike: Pose) -> Key:
	"""Return the key at 'time', measured in 'frame', that puts the tool head at the model-space 'pose'. This inverts 'KeyPose'."""
	# Measure the pose in the frame, then mirror a right-hand pose back to the authored left hand
	local = Compose(Invert(_Frame(frame, body, strike)), pose)
	pos, rot = local[0], ToRotationVector(local[1])
	if hands == "right":
		pos, rot = Mirror(pos, rot)

	return Key(time=time, frame=frame, pos=pos, rot=rot)


def BodyFrame(shoulder: Vec) -> Pose:
	"""Return the body frame of the guide pose: on the striking shoulder (the centre of both for a two-hand strike), with the model's axes."""
	return (shoulder, IDENTITY)


def StrikeFrame(point: Vec | None, radius: float, shoulder: Vec, reach: float, tool_length: float) -> Pose:
	"""Return the strike frame for a target at 'point' with 'radius', struck from 'shoulder'. See 'Strikes::PlanBlow'.

	The origin is on the target's surface, on the side facing the shoulder and at the height of the target's centre. +Y points horizontally from the
	target towards the shoulder, +Z is up. Without a target the wrist lands ahead of and below the shoulder, and a held tool's head reaches beyond it
	by 'tool_length' along the same line.
	"""
	# Without a target, land ahead of the shoulder; the frame still faces it
	if point is None:
		ahead = math.hypot(DEFAULT_AHEAD, DEFAULT_DROP)
		scale = (ahead * reach + tool_length) / ahead
		point, radius = _Add(shoulder, (0.0, -DEFAULT_AHEAD * scale, -DEFAULT_DROP * scale)), 0.0

	# The horizontal direction from the target to the shoulder, which is forward (-Y) when they are level
	toward = (shoulder[0] - point[0], shoulder[1] - point[1], 0.0)
	# Use the same squared-length cutoff as the runtime, so both pick the fallback direction for the same targets
	length_sq = toward[0] * toward[0] + toward[1] * toward[1]
	if length_sq > 1e-8:
		length = math.sqrt(length_sq)
		toward = (toward[0] / length, toward[1] / length, 0.0)
	else:
		toward = (0.0, 1.0, 0.0)

	across = _Cross(toward, (0.0, 0.0, 1.0))
	origin = _Add(point, _Scale(toward, radius))
	return (origin, FromMatrix(across, toward, (0.0, 0.0, 1.0)))


def SamplePath(keys: list[Key], poses: list[Pose], u: float) -> Pose:
	"""Return the tool head's pose at 'u' in [0,1) through the cycle, given each key's model-space pose. Matches 'Strikes::SamplePath'.

	The head moves through the keys on a smooth looping curve, with each key's speed set by its neighbours, and turns between them at an even rate.
	"""
	# Unroll the loop so that key 'j' of any cycle has a time and position
	n = len(keys)
	def TimeOf(j: int) -> float:
		return keys[j % n].time + (-1.0 if j < 0 else 1.0 if j >= n else 0.0)
	def PosOf(j: int) -> Vec:
		return poses[j % n][0]
	def Tangent(j: int) -> Vec:
		return _Scale(_Sub(PosOf(j + 1), PosOf(j - 1)), 1.0 / (TimeOf(j + 1) - TimeOf(j - 1)))

	# Find the segment that 'u' is in. Before the first key, 'u' is in the last segment, which wraps into the next cycle.
	i = n - 1
	if u < keys[0].time:
		u += 1.0
	else:
		while i != 0 and u < keys[i].time:
			i -= 1

	# Blend the segment's ends and tangents with cubic Hermite weights
	h = TimeOf(i + 1) - TimeOf(i)
	s = min(max((u - TimeOf(i)) / h, 0.0), 1.0)
	s2, s3 = s * s, s * s * s
	weights = (2 * s3 - 3 * s2 + 1, (s3 - 2 * s2 + s) * h, -2 * s3 + 3 * s2, (s3 - s2) * h)
	terms = (PosOf(i), Tangent(i), PosOf(i + 1), Tangent(i + 1))
	pos = tuple(sum(w * t[c] for w, t in zip(weights, terms)) for c in range(3))

	# Turn evenly between the segment's ends
	return (pos, Slerp(poses[i % n][1], poses[(i + 1) % n][1], s))


def SortKeys(keys: list[Key]) -> list[Key]:
	"""Return the keys in time order, as the runtime requires."""
	return sorted(keys, key=lambda k: k.time)


def InsertKey(keys: list[Key], key: Key, tolerance: float) -> list[Key]:
	"""Return 'keys' in time order with 'key' added. 'key' replaces the key nearest in time within 'tolerance', and takes that key's time.

	'key' keeps the time of the key it replaces so that a key, such as the one at the contact time, does not move when it is captured again.
	"""
	# Find the nearest key within the tolerance; only that key is replaced
	match = min((k for k in keys if abs(k.time - key.time) < tolerance), key=lambda k: abs(k.time - key.time), default=None)
	if match is not None:
		key.time = match.time
		keys = [k for k in keys if k is not match]

	return SortKeys([*keys, key])


def KeyOrderErrors(keys: list[Key]) -> list[str]:
	"""Check the rules that 'SamplePath' needs: at least two keys, with times in [0,1) that increase. Returns a description of each problem."""
	# Equal or decreasing times make a segment with no duration
	errors: list[str] = []
	if len(keys) < 2:
		errors.append("needs at least two keys")
	for k, key in enumerate(keys):
		if not 0 <= key.time < 1:
			errors.append(f"key {k + 1} needs a time in [0, 1)")
		if k != 0 and not key.time > keys[k - 1].time:
			errors.append(f"key {k + 1} needs a time later than the key before it")

	return errors


def ValidateKeys(keys: list[Key], contact: float) -> list[str]:
	"""Check the keys against the rules of 'Strikes::Validate', for a strike whose blow lands at 'contact'. Returns a description of each problem."""
	# The order rules, and a key in the strike frame at the contact time
	errors = KeyOrderErrors(keys)
	if not any(key.frame == "strike" and abs(key.time - contact) < CONTACT_KEY_TOLERANCE for key in keys):
		errors.append(f"needs a key in the strike frame at the contact time ({contact:g})")

	return errors


def Compose(a: Pose, b: Pose) -> Pose:
	"""Return the pose 'b' measured in the frame 'a', i.e. a * b."""
	return (_Add(a[0], Rotate(a[1], b[0])), _Mul(a[1], b[1]))


def Invert(a: Pose) -> Pose:
	"""Return the inverse of the pose 'a'."""
	conj = _Conjugate(a[1])
	return (Rotate(conj, _Scale(a[0], -1.0)), conj)


def Rotate(q: Quat, v: Vec) -> Vec:
	"""Return 'v' rotated by the unit quaternion 'q'."""
	# v' = q v q*
	r = _Mul(_Mul(q, (0.0, *v)), _Conjugate(q))
	return (r[1], r[2], r[3])


def FromRotationVector(rot: Vec) -> Quat:
	"""Return the rotation given by an axis scaled by its angle in radians. A tiny rotation is no rotation, as in the runtime."""
	angle = math.sqrt(sum(c * c for c in rot))
	if angle <= 1e-6:
		return IDENTITY

	s = math.sin(0.5 * angle) / angle
	return (math.cos(0.5 * angle), rot[0] * s, rot[1] * s, rot[2] * s)


def ToRotationVector(q: Quat) -> Vec:
	"""Return the rotation of 'q' as an axis scaled by its angle, with the angle in [0, pi]."""
	# 'q' and '-q' are the same rotation; the one with w >= 0 has the smaller angle
	w, x, y, z = q if q[0] >= 0 else tuple(-c for c in q)
	sin_half = math.sqrt(x * x + y * y + z * z)
	if sin_half <= 1e-9:
		return (0.0, 0.0, 0.0)

	angle = 2.0 * math.atan2(sin_half, w)
	return (x * angle / sin_half, y * angle / sin_half, z * angle / sin_half)


def FromMatrix(x: Vec, y: Vec, z: Vec) -> Quat:
	"""Return the rotation whose matrix has the orthonormal columns 'x', 'y' and 'z'."""
	# The standard conversion, choosing the largest of the four components to divide by
	m00, m11, m22 = x[0], y[1], z[2]
	trace = m00 + m11 + m22
	if trace > 0:
		s = 2.0 * math.sqrt(trace + 1.0)
		q = (0.25 * s, (y[2] - z[1]) / s, (z[0] - x[2]) / s, (x[1] - y[0]) / s)
	elif m00 > m11 and m00 > m22:
		s = 2.0 * math.sqrt(1.0 + m00 - m11 - m22)
		q = ((y[2] - z[1]) / s, 0.25 * s, (y[0] + x[1]) / s, (z[0] + x[2]) / s)
	elif m11 > m22:
		s = 2.0 * math.sqrt(1.0 + m11 - m00 - m22)
		q = ((z[0] - x[2]) / s, (y[0] + x[1]) / s, 0.25 * s, (z[1] + y[2]) / s)
	else:
		s = 2.0 * math.sqrt(1.0 + m22 - m00 - m11)
		q = ((x[1] - y[0]) / s, (z[0] + x[2]) / s, (z[1] + y[2]) / s, 0.25 * s)

	return _Normalise(q)


def Slerp(a: Quat, b: Quat, t: float) -> Quat:
	"""Return the rotation 't' of the way from 'a' to 'b', turning the shorter way at an even rate."""
	# Flip 'b' onto the same hemisphere as 'a' for the shorter path; blend linearly when they are nearly equal
	dot = sum(p * q for p, q in zip(a, b))
	if dot < 0:
		b, dot = tuple(-c for c in b), -dot
	if dot > 0.9995:
		return _Normalise(tuple(p + (q - p) * t for p, q in zip(a, b)))

	theta = math.acos(dot)
	wa, wb = math.sin((1 - t) * theta) / math.sin(theta), math.sin(t * theta) / math.sin(theta)
	return _Normalise(tuple(wa * p + wb * q for p, q in zip(a, b)))


def _Frame(frame: str, body: Pose, strike: Pose) -> Pose:
	"""Return the frame named by a key."""
	match frame:
		case "body":
			return body
		case "strike":
			return strike
		case _:
			raise ValueError(f"Unknown strike frame '{frame}'")


def _Mul(a: Quat, b: Quat) -> Quat:
	"""Return the quaternion product a * b."""
	aw, ax, ay, az = a
	bw, bx, by, bz = b
	return (aw * bw - ax * bx - ay * by - az * bz, aw * bx + ax * bw + ay * bz - az * by, aw * by - ax * bz + ay * bw + az * bx, aw * bz + ax * by - ay * bx + az * bw)


def _Conjugate(q: Quat) -> Quat:
	"""Return the inverse of the unit quaternion 'q'."""
	return (q[0], -q[1], -q[2], -q[3])


def _Normalise(q: tuple[float, ...]) -> Quat:
	"""Return 'q' scaled to unit length."""
	length = math.sqrt(sum(c * c for c in q))
	return tuple(c / length for c in q)


def _Add(a: Vec, b: Vec) -> Vec:
	"""Return a + b."""
	return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def _Sub(a: Vec, b: Vec) -> Vec:
	"""Return a - b."""
	return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def _Scale(a: Vec, s: float) -> Vec:
	"""Return a * s."""
	return (a[0] * s, a[1] * s, a[2] * s)


def _Cross(a: Vec, b: Vec) -> Vec:
	"""Return the cross product a x b."""
	return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])
