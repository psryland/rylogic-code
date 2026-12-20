"""The keyed tool-head path of a 'strike' activity, evaluated as the runtime does (see 'pr/animation/activity_strike.h').

A strike's keys give the tool head's pose at moments of the cycle, each in the "body" frame (on the striking shoulder) or the "strike" frame (on the
target's surface). Keys are authored for a left-hand strike: a right-hand strike mirrors them across the body. This module converts keys to and from
model space and samples the smooth path through them, so the add-on can draw the path and place new editable keys on it.

Without Native Preview, the body frame stays on the rest-pose shoulder. Native Preview supplies the production torso-adjusted frames and goals.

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

# How far two-hand separation turns between keys in the same frame must stay from a half turn and from samples turning opposite ways. Matches
# 'Strikes::TurnSenseMargin'.
TURN_SENSE_MARGIN = 0.01


@dataclass
class Key:
	"""One path key: time in [0,1), coordinate frame, position, rotation vector, Smooth/Corner positional interpolation, and the unit direction in
	the frame from the midpoint towards the left fist of a two-hand strike."""

	time: float
	frame: str
	pos: Vec
	rot: Vec
	interpolation: str = "smooth"
	across: Vec = (1.0, 0.0, 0.0)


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


def KeyFromPose(time: float, frame: str, pose: Pose, hands: str, body: Pose, strike: Pose, across: Vec | None = None) -> Key:
	"""Return the key at 'time', measured in 'frame', that puts the tool head at the model-space 'pose'. This inverts 'KeyPose'.

	'across' is the model-space separation axis of a two-hand strike at 'time'; when omitted, the key uses its frame's X axis.
	"""
	# Measure the pose in the frame, then mirror a right-hand pose back to the authored left hand
	reference = _Frame(frame, body, strike)
	local = Compose(Invert(reference), pose)
	pos, rot = local[0], ToRotationVector(local[1])
	if hands == "right":
		pos, rot = Mirror(pos, rot)

	# Measure the separation axis in the key's frame so it keeps its model-space direction at this phase.
	key = Key(time=time, frame=frame, pos=pos, rot=rot)
	if across is not None:
		key.across = _Unit(Rotate(_Conjugate(reference[1]), across))
	return key


def BodyFrame(shoulder: Vec) -> Pose:
	"""Return the body frame of the guide pose: on the striking shoulder (the centre of both for a two-hand strike), with the model's axes."""
	return (shoulder, IDENTITY)


def StrikeFrame(point: Vec | None, normal: Vec | None, shoulder: Vec, reach: float, tool_length: float) -> Pose:
	"""Return the contact frame: origin at the surface point, +Y along its outward unit normal, and +Z as upright as possible."""
	# Without a target, land ahead of the shoulder; the frame still faces it
	if point is None:
		ahead = math.hypot(DEFAULT_AHEAD, DEFAULT_DROP)
		scale = (ahead * reach + tool_length) / ahead
		point = _Add(shoulder, (0.0, -DEFAULT_AHEAD * scale, -DEFAULT_DROP * scale))
		normal = (0.0, 1.0, 0.0)

	# Keep the normal exact even near a horizontal surface, where the upright tangent has no stable direction.
	across = _Cross(normal, (0.0, 0.0, 1.0))
	length_sq = sum(component * component for component in across)
	if length_sq > 1e-8:
		# Match the native tangent construction, including the horizontal-surface pole convention.
		across = _Scale(across, 1 / math.sqrt(length_sq))
	else:
		across = _Sub((1.0, 0.0, 0.0), _Scale(normal, normal[0]))
		across = _Scale(across, 1 / math.sqrt(sum(component * component for component in across)))
	return (point, FromMatrix(across, normal, _Cross(across, normal)))


def SamplePath(keys: list[Key], poses: list[Pose], u: float) -> Pose:
	"""Return the tool head's pose at 'u' in [0,1) through the cycle, given each key's model-space pose. Matches 'Strikes::SamplePath'.

	Smooth keys share a neighbour-derived tangent; corners use each adjacent segment's own direction. Rotation turns at an even rate.
	"""
	# Unroll the loop so that key 'j' of any cycle has a time and position
	n = len(keys)
	def TimeOf(j: int) -> float:
		return keys[j % n].time + (-1.0 if j < 0 else 1.0 if j >= n else 0.0)
	def PosOf(j: int) -> Vec:
		return poses[j % n][0]
	def Tangent(j: int, neighbour: int) -> Vec:
		"""Return this segment's endpoint velocity without smoothing across a corner."""
		# Separate one-sided chord velocities allow an impact to change direction without slowing to zero.
		match keys[j % n].interpolation:
			case "smooth":
				return _Scale(_Sub(PosOf(j + 1), PosOf(j - 1)), 1.0 / (TimeOf(j + 1) - TimeOf(j - 1)))
			case "corner":
				return _Scale(_Sub(PosOf(neighbour), PosOf(j)), 1.0 / (TimeOf(neighbour) - TimeOf(j)))
			case _:
				raise ValueError(f"Unknown strike key interpolation '{keys[j % n].interpolation}'")

	# Find the segment that 'u' is in
	i, s = _Segment(keys, u)

	# Blend the segment's ends and tangents with cubic Hermite weights
	h = TimeOf(i + 1) - TimeOf(i)
	s2, s3 = s * s, s * s * s
	weights = (2 * s3 - 3 * s2 + 1, (s3 - 2 * s2 + s) * h, -2 * s3 + 3 * s2, (s3 - s2) * h)
	terms = (PosOf(i), Tangent(i, i + 1), PosOf(i + 1), Tangent(i + 1, i))
	pos = tuple(sum(w * t[c] for w, t in zip(weights, terms)) for c in range(3))

	# Turn evenly between the segment's ends
	return (pos, Slerp(poses[i % n][1], poses[(i + 1) % n][1], s))


def SampleAcross(keys: list[Key], body: Pose, strike: Pose, u: float) -> Vec:
	"""Return the model-space separation axis of a two-hand strike at 'u' in [0,1) through the cycle. Matches 'Strikes::SamplePath'."""
	# Each key's axis is its frame's rotation followed by the shortest turn from the frame's X axis to the key's axis; these turn evenly.
	n = len(keys)
	i, s = _Segment(keys, u)
	def Separation(j: int) -> Quat:
		key = keys[j % n]
		return _Mul(_Frame(key.frame, body, strike)[1], _TurnFromX(key.across))
	return Rotate(Slerp(Separation(i), Separation(i + 1), s), (1.0, 0.0, 0.0))


def _Segment(keys: list[Key], u: float) -> tuple[int, float]:
	"""Return the index of the key starting the segment containing 'u', and the fraction through that segment."""
	# Before the first key, 'u' is in the last segment, which wraps into the next cycle.
	n = len(keys)
	i = n - 1
	if u < keys[0].time:
		u += 1.0
	else:
		while i != 0 and u < keys[i].time:
			i -= 1

	# The next key is in the following cycle when this segment wraps
	start = keys[i].time
	end = keys[(i + 1) % n].time + (1.0 if i + 1 >= n else 0.0)
	return i, min(max((u - start) / (end - start), 0.0), 1.0)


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


def TurnSenseErrors(sample_keys: list[list[Key]]) -> list[str]:
	"""Check that every sample of a two-hand strike turns its separation axis the same way between keys in the same frame, as 'Strikes' construction does.
	'sample_keys' holds each sample's keys, all with the same times and frames. Returns a description of each problem."""
	# A single sample is never blended, so its turn cannot change direction. Keys in different frames turn by the runtime rotation between the frames.
	errors = []
	if len(sample_keys) < 2:
		return errors

	n = len(sample_keys[0])
	for i in range(n):
		# Express each sample's turn relative to its start key, choosing the shortest of its two quaternion forms
		j = (i + 1) % n
		if sample_keys[0][i].frame != sample_keys[0][j].frame:
			continue

		turns = []
		for s, keys in enumerate(sample_keys):
			# A real part near zero is a turn of nearly half a circle, whose direction a small change can reverse
			turn = _Mul(_Conjugate(_TurnFromX(keys[i].across)), _TurnFromX(keys[j].across))
			if abs(turn[0]) <= TURN_SENSE_MARGIN:
				errors.append(f"sample {s + 1} turns its separation axis by nearly half a circle between keys {i + 1} and {j + 1}")
			turns.append(turn if turn[0] >= 0 else tuple(-c for c in turn))

		# Samples turn the same way when their shortest turns lie in the same half of the rotation space
		for a in range(len(turns)):
			for b in range(a + 1, len(turns)):
				if sum(p * q for p, q in zip(turns[a], turns[b])) <= TURN_SENSE_MARGIN:
					errors.append(f"samples {a + 1} and {b + 1} turn their separation axes opposite ways between keys {i + 1} and {j + 1}")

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


def _TurnFromX(b: Vec) -> Quat:
	"""Return the shortest rotation turning the X axis to the unit vector 'b'. Exactly -X turns half way about Z. Matches 'Strikes::TurnFromX'."""
	# The turn is about Cross(X, b), with real part 1 + x. Near -X the equal value (y^2 + z^2) / (1 - x) keeps its precision.
	sin_sq = b[1] * b[1] + b[2] * b[2]
	if sin_sq == 0 and b[0] < 0:
		return (0.0, 0.0, 0.0, 1.0)

	w = 1.0 + b[0] if b[0] >= 0 else sin_sq / (1.0 - b[0])
	return _Normalise((w, 0.0, -b[2], b[1]))


def _Unit(v: Vec) -> Vec:
	"""Return 'v' scaled to unit length."""
	return _Scale(v, 1.0 / math.sqrt(sum(c * c for c in v)))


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
