"""Rylogic Procedural Animation: author the rig description used by the 'pr::animation' procedural animation system.

A rig description names the solvable chains of an armature (spine, neck, legs, arms, tail, digits), each bone's joint limit, and the contact points that
are placed on surfaces. It is written as a '.rig' JSON file next to the skinned model, and cooked by the p3d tool's '-Rig' command, which is the canonical
validation. The schema is owned by 'pr/animation/rig_json.h' in the Rylogic code library.

The Rylogic Rig panel, in the armature's Data properties, holds the validate and export tools. Its sections are collapsible sub-panels: Overlay,
Skeleton (Chains, Body Axis, Range of Motion), Contacts, and Locomotion (Families, Movement Cycles, Activities). Drag a section's header to reorder it.

Joint limits bound each bone's rotation from its rest pose as a swing of the bone's direction and a twist about it (see 'limits.py'). The swing range is
set separately about the bone's rest +X and +Z axes, so roll the bone to align those axes with the joint. A zero-width range on one swing axis makes a
hinge about the other. Limits can be set by hand in the Bone properties, or derived from poses:
	1. In the Rylogic Rig panel, pose the armature at the limit of its range of motion and press 'Capture Pose'. This keys every bone's rotation into
	   the range-of-motion action, creating it if needed. Repeat for each limit, e.g. legs fully forward, back, out and twisted. Posing one rotation
	   axis at a time for all limbs (R X X, R Z Z, R Y Y rotate about a bone's local axes) is easier than posing whole extreme poses. The order of the
	   keyframes does not matter.
	2. Press 'Derive Limits'. Each bone that moves in the captured poses gets the smallest limit that contains them all, widened by 'Padding'.
	   Bones that never move keep their limits. With 'Mirror Samples' on, the poses of either side also count, mirrored, for the other side, so a
	   single capture can pose the left leg forward and the right leg back. Turn it off for asymmetric rigs.
	3. Review the limits in the viewport overlay and adjust them in the Bone properties. 'Symmetrize Limits' copies the selected bones' limits,
	   mirrored, to their left/right partners.
	4. Press 'Copy to IK Limits' to set Blender's own IK limits from the joint limits. Then dragging a foot or tail tip with Auto IK (Pose Options in
	   the Tool sidebar; Page Up/Down sets the chain length while dragging) keeps roughly within range. Blender limits each axis separately, so this is
	   an approximation; press it again after changing limits.
Mirroring needs left and right bones whose names differ only by side and whose rest transforms are mirror images, as Blender's Symmetrize makes them.

Contacts are points on a bone, with an outward surface normal, that are placed on surfaces, e.g. the soles of the feet. Point the normal out of the
part of the body that touches the surface. Add a contact in the Contacts section, then press 'Pick on Surface' and move the mouse over the skinned
mesh. The contact follows the mouse, on the bone that most deforms the face under it and with the face's normal, and a click keeps it. This works on
a posed mesh. Esc or right-click puts the contact back. The offset and normal can then be fine-tuned by hand.

Attachments are named frames on bones where objects are attached, e.g. 'back' for a tool carried on the back or 'hand.R' for a tool held in the right
hand. Each is an empty parented to a bone of the armature (Parent > Bone): the empty's name is the attachment's name, and its location and rotation,
relative to the bone, give the attached object's origin and orientation. Its scale is ignored. Use the Arrows display to see its axes. The runtime
finds attachments by name, so use the names that the game expects.

The first attachment, by name, on the end bone of an arm is the hand's hold frame, where it grasps things and holds tools. Put its origin on the palm's
surface, with +X pointing out of the palm and +Z along the line of a gripped handle, from the little finger towards the thumb. A held tool's grip frame
(see the tool's physics collection) is placed on this frame. An arm without this frame cannot grasp, and a rig whose activities strike needs it on each
striking hand.

Selecting a chain in the panel selects its bones. Selecting a bone makes a chain and a contact that use it active, unless the active ones already do.

The body axis is the line from the head of its 'From' bone (e.g. the hips) to the head of its 'To' bone (e.g. the neck). The runtime's collision
capsule lies along this line as the body bends and rears up. Both bones are required.

The viewport overlay draws swing limits (orange), twist limits (yellow), limb poles (magenta), the neck's facing direction (sky blue) and contacts
(green). The contact that is active in the Contacts list is drawn with thicker lines. Limb poles and facing directions are fixed rest-pose model-space directions. The Overlay section's header switches the
overlay on and off, and its toggles hide each type. In Pose Mode
with bones selected, only the overlays of the selected bones are drawn. A bone whose current pose is outside its joint limit is drawn in red, with its
limit, whatever the selection and the 'Limits' toggle, so that animating past a limit is noticed while posing or playing an action. 'Check Limits'
plays the active movement cycle's action and lists each bone that leaves its limit, by how much, and on which frames. Both check the evaluated pose,
so constraints and IK count.

Movement cycles are example actions that guide the runtime's procedural locomotion. They are not played back: the runtime measures stride, speed,
footfall order and timing, and the body's sway from them, then places the feet itself. Each cycle belongs to a family (e.g. 'bipedal', 'quadruped',
'climb'): a posture listed under 'Families' with the direction the body stands up along (the ground's normal, or against gravity) and the steepest
ground it can be used on. Game logic requests a family; the runtime falls back to the first family in list order that suits the ground. Within a
family, the runtime blends the cycles by speed. Adding a template cycle adds its family if it is missing. To author a cycle:
	1. Under 'Movement Cycles', add a cycle from a template (the preset button), or add an empty cycle and assign an action. A template keys a
	   standard footfall pattern from the rig's leg chains and sole/palm contacts, as a starting point.
	2. Refine the action by hand. Its frame range is one loop: the pose at the last frame is the pose at the first frame, moved forward by one
	   stride. The root bone travels forward at a steady speed, and each foot is planted, still on the ground, for part of the loop. Export
	   rejects a cycle whose last frame does not match its first frame within 1° and 1% of the stride, and names the worst bones.
	   To plant feet, key the root's travel first, then turn on 'Live Pin' and Auto Key, and select the planted foot and hand bones. Each selected
	   chain bone holds still while the frame changes, the bones of its chain above it bend with IK to reach it, and each frame change keys the
	   result. Step through the frames one at a time, changing the selection as feet lift and land. 'Copy to IK Limits' first keeps the bending
	   within the joint limits.
	3. 'Validate Gait' measures every exported cycle and lists the footfalls it found. 'Export .gait' writes them to a '.gait' JSON file next to
	   the '.rig'. The schema is owned by 'pr/animation/gait.h'. Untick a cycle's checkbox in the list to keep it in the .blend but leave it out of
	   validation and export, e.g. while it is unfinished.
The walking limbs are the LEG chains ending on a SOLE contact and the ARM chains ending on a PALM contact.

Activities are procedural motions, such as a fist fight, that the game starts and stops by name. They are exported in the '.gait' with the movement
cycles. Under Locomotion > Activities, add an activity, choose its type, and set its posture: the family whose stance the body holds while it plays.
The editor below shows the parameters of the chosen type, e.g. the sequence of punches for a 'punches' activity. The types and their parameters are
owned by the runtime (see 'pr/animation/activities.h'); 'activity_types.json' is a copy of their description, from which the editors are built.

A 'strike' activity (chopping, mining, hammering, and later weapon blows) moves the head of the held tool along a path of keys, and the arms reach for
the tool with IK. Each key is a tool-head pose at a time through the cycle, measured in the 'body' frame on the striking shoulder or the 'strike' frame
on the target's surface, facing the shoulder. Keys near the blow use the strike frame so that the blow follows the target wherever it is. The Strike
Path section, under Activities when the active activity is a strike, authors the keys (see 'strike_tool.py'):
	1. Press 'Add Tool Head' to create an Arrows empty for the head of the tool: -Y is the striking face and +Z runs along the handle. Parent a tool
	   mesh to it to see the tool. Optionally press 'Add Target' for an empty at the centre of what is struck, and set its radius.
	2. Set the time and the frame, pose the head, and press 'Capture Key'. Capturing at a key's time replaces it. The keys are kept in time order,
	   and 'Go to Key' puts the head back at the selected key's pose.
	3. The overlay draws the path that the runtime follows. Move the target near and far to check the blow, and scrub the time, or turn on 'Use
	   Timeline' and play the scene's frame range as one cycle, to watch the head follow the path.
Keys are authored for the left hand; a right-handed strike mirrors them, so the head is captured for the strike's own hands.

A ragdoll replaces the animated character with linked rigid capsules when it goes limp, e.g. when it dies. Under Skeleton > Ragdoll, select the
'link' bones (e.g. hips, chest, head and the limb bones) and press 'Generate Ragdoll Capsules'. Each link bone gets a capsule object, 'RAG_<bone>',
parented to the bone in the chosen physics collection. A capsule also covers the bones that continue its bone end-to-end up to the next link, and its
radius fits the skin that they deform (see 'ragdoll.py'). Edit the capsules as ordinary objects afterwards if needed. Each link joins its nearest
linked ancestor, within the combined joint limits of the bones between them.

Scripted use, e.g. from an asset exporter:
	addon = importlib.import_module("rylogic-procedural-animation")
	addon.register()  # the rig properties are read through registered property groups
	addon.WriteRig(armature_obj, rig_path)
	addon.WriteGait(armature_obj, gait_path)
	addon.GenerateRagdoll(armature_obj, ["hips", "head"], physics_collection, "flesh")
"""

bl_info = {
	"name": "Rylogic Procedural Animation",
	"author": "Paul Ryland",
	"version": (2, 4, 0),
	"blender": (4, 2, 0),
	"description": "Author and export rig and gait descriptions for the Rylogic procedural animation system",
	"location": "Properties > Armature > Rylogic Rig (including Movement Cycles), and Properties > Bone > Rylogic Rig Joint",
	"category": "Animation",
}

import bpy

# Blender's 'Reload Scripts' re-runs this module but keeps its submodules cached, so reload them too for edits to take effect without a restart.
# Dependencies come before the modules that import names from them.
if "operators" in locals():
	import importlib
	for _name in ("activity_types", "limits", "rig_desc", "strike_path", "strike_tool", "props", "gait_desc", "gait_template", "validate", "pin", "ragdoll", "operators", "ui", "draw"):
		# A module added since the last load has not been imported yet, and is imported below
		if _name in locals():
			importlib.reload(locals()[_name])

from . import draw, operators, pin, props, strike_tool, ui
from .gait_desc import BuildGaitDesc, ValidateGaitDesc, WriteGaitDesc
from .operators import WriteGait, WriteRig
from .ragdoll import GenerateRagdoll
from .rig_desc import BuildRigDesc, WriteRigDesc
from .validate import ValidateRigDesc

__all__ = ["BuildGaitDesc", "BuildRigDesc", "GenerateRagdoll", "ValidateGaitDesc", "ValidateRigDesc", "WriteGait", "WriteGaitDesc", "WriteRig", "WriteRigDesc", "register", "unregister"]


def register() -> None:
	"""Register the add-on's properties, operators, panels and viewport overlay."""
	# The overlay needs a viewport, so it is skipped when Blender runs without a user interface
	props.Register()
	pin.Register()
	strike_tool.Register()
	operators.Register()
	ui.Register()
	if not bpy.app.background:
		draw.Register()


def unregister() -> None:
	"""Unregister everything that 'register' added."""
	draw.Unregister()
	ui.Unregister()
	operators.Unregister()
	strike_tool.Unregister()
	pin.Unregister()
	props.Unregister()
