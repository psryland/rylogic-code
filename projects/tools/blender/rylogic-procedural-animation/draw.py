"""Viewport overlay that draws joint limits, limb poles, neck facing directions, contacts and the active strike's tool-head path.

Limits are drawn about each bone's rest direction under its parent's current pose, which is how the solver applies them, so the overlay stays correct
while the armature is posed. The swing limit is the outline that the bone's tip may reach, with spokes to its extremes on the bone's X and Z axes. The
twist limit is an arc about the bone, measured from the bone's rest +X axis.
"""

import math

import bpy
import gpu
from gpu_extras.batch import batch_for_shader
from mathutils import Matrix, Vector

from . import authoring, strike_tool
from .limits import LIMIT_TOLERANCE, LimitExcess, PoseRotation, SwingRotation

COLOUR_SWING = (1.0, 0.45, 0.1, 1.0)
COLOUR_TWIST = (1.0, 0.85, 0.1, 1.0)
COLOUR_POLE = (0.9, 0.2, 0.9, 1.0)
COLOUR_FORWARD = (0.1, 0.85, 0.95, 1.0)
COLOUR_CONTACT = (0.2, 0.95, 0.3, 1.0)
COLOUR_VIOLATION = (1.0, 0.1, 0.1, 1.0)
COLOUR_SURFACE = (0.2, 0.6, 1.0, 0.25)
STRIKE_COLOURS = {
	"PATH": (0.4, 0.4, 0.4, 1.0),
	"ACTUAL_PATH": (1.0, 0.65, 0.1, 1.0),
	"FRAME": (0.6, 0.6, 1.0, 1.0),
	"RESIDUAL": (1.0, 0.1, 0.1, 1.0),
}
WIDTH = 2.0
WIDTH_ACTIVE = 5.0
SEGMENTS = 24

_handle = None


def _Draw() -> None:
	"""Draw visible contact patches independently of the optional rig diagnostics."""
	# Surface visibility follows the actual helper object, not the skeleton's diagnostic switches.
	lines: dict[tuple, list[Vector]] = {}
	surfaces: list[Vector] = []
	for obj in bpy.context.visible_objects:
		if obj.type == "ARMATURE" and authoring.Visible(obj):
			_AddSurface(obj, surfaces)
			if obj.mode != "EDIT" and obj.data.rylogic_rig.show_overlay:
				_AddArmature(obj, lines)
	if not lines and not surfaces:
		return

	# Alpha blending fills the patch in Solid and material shading without changing the scene's shading or materials.
	shader = gpu.shader.from_builtin("UNIFORM_COLOR")
	shader.bind()
	blend, depth, mask, width = gpu.state.blend_get(), gpu.state.depth_test_get(), gpu.state.depth_mask_get(), gpu.state.line_width_get()
	try:
		gpu.state.blend_set("ALPHA")
		gpu.state.depth_test_set("LESS_EQUAL")
		gpu.state.depth_mask_set(False)
		if surfaces:
			batch = batch_for_shader(shader, "TRIS", {"pos": surfaces})
			shader.uniform_float("color", COLOUR_SURFACE)
			batch.draw(shader)

		# Keep diagnostic lines legible while the filled patch remains occluded by nearer scene geometry.
		gpu.state.depth_test_set("NONE")
		for (colour, line_width), points in lines.items():
			gpu.state.line_width_set(line_width)
			batch = batch_for_shader(shader, "LINES", {"pos": points})
			shader.uniform_float("color", colour)
			batch.draw(shader)
	finally:
		gpu.state.blend_set(blend)
		gpu.state.depth_test_set(depth)
		gpu.state.depth_mask_set(mask)
		gpu.state.line_width_set(width)


def _AddSurface(armature_obj, points):
	"""Append world-space triangles of the active visible contact patch, including mesh edits and modifiers."""
	# Inactive, hidden or excluded helper objects must not leak through the author's collection visibility.
	rig = armature_obj.data.rylogic_rig
	if not 0 <= rig.active_activity < len(rig.activities):
		return
	activity = rig.activities[rig.active_activity]
	if activity.type != "strike":
		return

	# Rendering needs no contact validation: incomplete faces during an edit simply contribute no filled triangles.
	from . import strike_surface
	for surface in strike_surface.Meshes(activity.surface):
		if not surface.visible_get(viewport=bpy.context.space_data):
			continue
		if surface.mode == "EDIT":
			surface.update_from_editmode()
		evaluated = surface.evaluated_get(bpy.context.evaluated_depsgraph_get())
		mesh = evaluated.to_mesh()
		try:
			mesh.calc_loop_triangles()
			vertices = [evaluated.matrix_world @ vertex.co for vertex in mesh.vertices]
			points.extend(vertices[index] for triangle in mesh.loop_triangles for index in triangle.vertices)
		finally:
			evaluated.to_mesh_clear()


def _AddArmature(obj: bpy.types.Object, lines: dict[tuple, list[Vector]]) -> None:
	"""Add the overlay lines for one armature object, in world space."""
	# In Pose Mode with bones selected, show only the overlays that belong to the selected bones, so that one joint can be inspected without clutter
	world = obj.matrix_world
	pose = obj.pose
	rig = obj.data.rylogic_rig
	selected = {pose_bone.name for pose_bone in pose.bones if pose_bone.select} if obj.mode == "POSE" else set()
	def Shown(names) -> bool:
		return not selected or any(name in selected for name in names)

	# Joint limits, about each bone's rest direction under its parent's current frame.
	# Limit Violations can show out-of-range joints in red independently of the ordinary limits and bone selection.
	for pose_bone in pose.bones:
		bone = pose_bone.bone
		joint = bone.rylogic_rig
		if not joint.use_limit:
			continue

		violated = LimitExcess(joint, PoseRotation(pose_bone)) > LIMIT_TOLERANCE
		if not (rig.show_limits and Shown([pose_bone.name])) and not (violated and rig.show_limit_violations):
			continue

		parent_frame = world @ pose_bone.parent.matrix if pose_bone.parent else world
		parent_rest = bone.parent.matrix_local if bone.parent else Matrix.Identity(4)
		frame = (parent_frame @ parent_rest.inverted() @ bone.matrix_local).normalized()
		apex = (world @ pose_bone.matrix).to_translation()
		length = bone.length * world.to_scale().y
		if violated:
			lines.setdefault((COLOUR_VIOLATION, WIDTH), []).extend([apex, (world @ pose_bone.matrix @ Vector((0, bone.length, 0)))])
		if not (_IsFull(joint.swing_x_min, joint.swing_x_max) and _IsFull(joint.swing_z_min, joint.swing_z_max)):
			_AddSwing(lines.setdefault((COLOUR_VIOLATION if violated else COLOUR_SWING, WIDTH), []), apex, frame.to_3x3(), joint, length)
		if not _IsFull(joint.twist_min, joint.twist_max):
			_AddTwist(lines.setdefault((COLOUR_VIOLATION if violated else COLOUR_TWIST, WIDTH), []), apex, frame.to_3x3(), joint.twist_min, joint.twist_max, length)

	# Limb poles from the middle joint, and the neck's facing direction from its last bone
	rotation = world.to_quaternion()
	for chain in rig.chains:
		bones = [pose.bones.get(ref.name) for ref in chain.bones]
		if not bones or any(bone is None for bone in bones) or not Shown(ref.name for ref in chain.bones):
			continue

		match chain.role:
			case "LEG" | "ARM" if rig.show_poles and len(bones) == 3:
				start = (world @ bones[1].matrix).to_translation()
				size = sum(bone.bone.length for bone in bones) * 0.3 * world.to_scale().y
				lines.setdefault((COLOUR_POLE, WIDTH), []).extend([start, start + (rotation @ Vector(chain.pole)).normalized() * size])
			case "NECK" if rig.show_facing:
				start = (world @ bones[-1].matrix).to_translation()
				size = sum(bone.bone.length for bone in bones) * world.to_scale().y
				lines.setdefault((COLOUR_FORWARD, WIDTH), []).extend([start, start + (rotation @ Vector(chain.forward)).normalized() * size])
			case _:
				pass

	# Contacts as a small cross with a normal line.
	# The contact that is active in the panel is drawn with thicker lines, so that the one being edited can be found.
	for index, contact in enumerate(rig.contacts if rig.show_contacts else []):
		pose_bone = pose.bones.get(contact.bone)
		if pose_bone is None or not Shown([contact.bone]):
			continue

		frame = world @ pose_bone.matrix
		point = frame @ Vector(contact.offset)
		normal = (frame.to_3x3() @ Vector(contact.normal)).normalized()
		size = pose_bone.bone.length * 0.25 * world.to_scale().y
		side = normal.orthogonal().normalized() * size * 0.3
		other = normal.cross(side)
		lines.setdefault((COLOUR_CONTACT, WIDTH_ACTIVE if index == rig.active_contact else WIDTH), []).extend([point, point + normal * size, point - side, point + side, point - other, point + other])
	# The active strike activity's tool-head path
	if rig.strike.show_path and authoring.Visible(obj):
		def AddStrike(colour: str, width: str, points: list[Vector]) -> None:
			# Map the strike tool's named colours and widths to the overlay's
			lines.setdefault((STRIKE_COLOURS[colour], WIDTH_ACTIVE if width == "ACTIVE" else WIDTH), []).extend(points)
		strike_tool.DrawLines(obj, AddStrike)


def _IsFull(low: float, high: float) -> bool:
	"""Report whether a range allows every angle, so that it needs no drawing."""
	return low <= -math.pi + 1e-4 and high >= math.pi - 1e-4


def _AddSwing(points: list[Vector], apex: Vector, frame: Matrix, joint, length: float) -> None:
	"""Add the outline that the bone's tip may reach under its swing limit, with spokes from the joint to the extremes of each swing axis.

	'frame' is the bone's rest orientation under its parent's current pose.
	"""
	# Walk around the swing ellipse. Each quadrant has its own radii, matching 'SwingLimit::Clamp' in 'pr/algorithm/fabrik.h'.
	def Tip(t: float) -> Vector:
		"""Return the bone tip swung to angle 't' around the boundary of the swing ellipse."""
		c, s = math.cos(t), math.sin(t)
		swing_x = c * (joint.swing_x_max if c >= 0 else -joint.swing_x_min)
		swing_z = s * (joint.swing_z_max if s >= 0 else -joint.swing_z_min)
		return apex + frame @ (SwingRotation(swing_x, swing_z) @ Vector((0, length, 0)))

	segments = 2 * SEGMENTS
	rim = [Tip(2 * math.pi * i / segments) for i in range(segments)]
	for i in range(segments):
		points.extend([rim[i], rim[(i + 1) % segments]])

	for i in range(0, segments, segments // 4):
		points.extend([apex, rim[i]])


def _AddTwist(points: list[Vector], apex: Vector, frame: Matrix, low: float, high: float, length: float) -> None:
	"""Add the twist range as an arc about the bone's rest direction, part way along the bone, with spokes to its ends.

	'frame' is the bone's rest orientation under its parent's current pose. Angles are measured from the bone's rest +X axis about its +Y axis.
	"""
	# Rotate the bone's +X axis about its +Y axis across the allowed range
	centre = apex + frame @ Vector((0, length * 0.3, 0))
	radius = length * 0.15
	arc = [centre + frame @ (Matrix.Rotation(low + (high - low) * i / SEGMENTS, 3, "Y") @ Vector((radius, 0, 0))) for i in range(SEGMENTS + 1)]
	for i in range(SEGMENTS):
		points.extend([arc[i], arc[i + 1]])

	points.extend([centre, arc[0], centre, arc[-1]])


def Register() -> None:
	"""Install the viewport draw handler."""
	global _handle
	_handle = bpy.types.SpaceView3D.draw_handler_add(_Draw, (), "WINDOW", "POST_VIEW")


def Unregister() -> None:
	"""Remove the viewport draw handler."""
	global _handle
	if _handle is not None:
		bpy.types.SpaceView3D.draw_handler_remove(_handle, "WINDOW")
		_handle = None
