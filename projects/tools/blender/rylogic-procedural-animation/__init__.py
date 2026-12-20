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

For a pose found in Native Preview, turn on 'Ignore Joint Limits' under Range of Motion to see the unconstrained result. This temporary switch affects
only native preview requests, not saved/exported ranges or the red diagnostics. 'Expand Limits to Current Pose' widens all enabled limits exceeded by
the displayed evaluated pose, plus Padding, and refreshes violation overlays in every 3D view. It never shrinks a range, changes an unlimited joint
or mirrors a change to the other side. Turn off 'Ignore Joint Limits' to check the pose with the expanded ranges. Preview picks up limit edits without
restarting. The switch is not saved in the .blend.

'Find Worst in Loop' scans unconstrained native poses at the current target in small batches, pauses on the worst sampled violation and selects its
bone. Loop Samples controls the uniform sampling grid; authored keys and phase boundaries are also checked, and the worst peak is refined locally.
This is a sampled check, not a proof over continuous time. 'Expand Limits for Loop' uses every sampled pose, not just the worst frame, so different
joints and opposite extremes can occur at different phases. It uses Padding and never shrinks existing ranges. Changing the target, motion or limits
invalidates the check; scan again before expanding. These controls check the current target and selected sample/blend mode, not the whole target surface.
Preview progress, coverage and analysis results keep fixed-height status areas so background updates do not move the controls.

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
limit. 'Limit Violations' keeps these warnings visible regardless of selection and the 'Limits' toggle. Turn both off to hide joint-limit
diagnostics while keeping Strike Path visible. 'Check Limits'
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
on the target's surface, with +Y along its outward normal and +Z as upright as possible. Keys near the blow use the strike frame so that the blow follows the target wherever it is. The Strike
Path section, under Activities when the active activity is a strike, authors the keys (see 'strike_tool.py'):
	1. In Tool Setup, choose the held tool's .blend library, then select its visible model and grip/head collections from the searchable dropdowns. 'Link Tool'
	   links the visual collection and reads 'grip.main.L', 'grip.main.R' and 'head' markers, including optional Blender numeric suffixes. The two
	   collections share the source model's coordinates. Linking another tool during Native Preview keeps the current time and playing/paused state,
	   re-solving with the new tool's dimensions without rewriting the authored head keys. Tool Setup can stay collapsed after linking.
	2. In Advanced Setup, select a current p3d executable and set Grip Radius to the handle radius used for finger wrap.
	3. In Edit Swing, press 'Start Native Preview'. Use Loop Swing while adjusting parameters, or scrub Time. Hands, Keys and all swing parameters
	   stay together in Edit Swing; Add Key at Current Time is beside Keys. The real native locomotion, torso, arm IK, wrist and finger solvers pose the rig. The linked tool follows the solved hand;
	   the faint grey path shows requested head poses and the orange path shows the achieved tool-head trajectory after IK.
	   A red line and Head Residual show any gap caused by reach or joint limits.
	4. Select a small empty under Animation Authoring > Blend Spaces > the activity > the sample's named subcollection. Use normal G/R or Blender's transform tools to move/rotate it.
	   Body keys place the editing origin and axes at the hand's grip; Strike keys keep them at the tool's striking point.
	   Rotating a Body key rotates the tool about the grip. Keys are still exported as tool-head poses and use the same head-path interpolation.
	   The native tool, IK and grey requested path update during the transform; no Capture is needed. Esc/right-click cancels normally.
	   After editing settles and the transform ends, the orange achieved path refreshes automatically in small native IK batches.
	   Old or partial achieved paths stay hidden; the panel shows refresh progress. Scrubbing time reuses the same trajectory.
	   Undo/Redo restores the object edit and resumes an enabled Native Preview and looping/tour intent on the restored active strike.
	   To create a key, choose its time and press Add Key at Current Time, or + in the key list.
	   The new Body-frame key starts on the existing head path; its empty is placed at the corresponding grip and selected for G/R editing.
	   An existing same-time key is selected, never overwritten.
	   Key names begin with their chronological number, keeping the Outliner in phase order across Hand and Head keys.
	   Native insertion uses the runtime's torso-adjusted frames. Each key retains its own editable Body/Strike frame.
	5. In Test Targets, assign a Target Surfaces collection and create its contact, or create a default curved patch when no collection is assigned.
	   Edit and position its ordinary meshes with Blender, adding surfaces at whichever depths you need; nested collections and modifiers are supported.
	   Pick Target Point under Target Blend Space selects the nearest visible evaluated target face. Geometry supplies its outward smooth normal;
	   change face winding to reverse the outward side. Picking never moves the surfaces. The arrow remains parented to the rig.
	   A translucent blue viewport fill shows the target meshes. Inactive activity helpers are hidden; shared surfaces stay visible for the active owner.
	   Migration retains the current patch only, without copying geometry or changing sample points. Add any missing depth surfaces manually.
	6. Tour Surface plays a whole swing at each actual vertex and triangle centre. Check Sampled Surface pauses playback and samples
	   the real IK over that domain and a phase grid, including every authored key phase and exact contact. Set an acceptable Allowed Head Error in
	   metres; Show Worst Sample inspects the worst head-position residual. Edits invalidate results, or cancel a running check. Finite sampling does not
	   guarantee reachability between samples, collision clearance or a valid gameplay stance.
Body Motion has columns for Wind-up, Contact and Follow-through. Both hands use forward/backward lean, crouch and spacing; a single hand uses lean, sideways bend, torso twist and crouch.
Angles display angle units. Positive forward/backward lean bends forward, negative bends backward.
Only authored controls drive the torso; unreachable targets do not add extra stooping. Spacing is only for both hands; counter-swing is for one hand.
Positive sideways lean bends towards the striking side and lowers that shoulder; negative bends away and raises it.
Positive torso twist brings the striking shoulder forward, negative takes it back. A saved single twist seeds all three phases once.
The strike requests a down-and-out elbow that turns with the chest. Arm limits clamp that requested bend rather than selecting another bend to
reach the goal, so constrained poses can miss the requested path. Refine the keys against the orange achieved path and Head Residual.
Target Blend Space holds independent trajectory and body-control samples at model-space contacts inside this activity. Existing shared keys copy into
every sample once, preserving body tuning and keeping the original key objects for the selected sample, without saving the document.
Use +, then click an extremum on any target surface to add a sample with copied transforms and body tuning.
Esc or right-click cancels without adding anything. Selecting a sample restores its contact and exposes its own editable objects and body controls.
Pick Target Point saves a new 3D position for the selected sample; ordinary target movement never overwrites it.
Test Blend evaluates native interpolation in the viewport while locking the selected sample's sliders and hiding its editable keys.
Start Native Preview and Loop Swing, then move the target to test coverage. Returning to Edit Sample restores the selected bookmark.
Key count, times, Body/Strike frame choices, hands and timing remain shared; all samples save in the same .blend and export inside
one activity in the same schema-20 .gait. Adding a key samples each sample's own path; removing one removes every corresponding transform.
Each key's Smooth/Corner selector controls its positional tangent for every sample. Smooth shares one direction through the key; Corner follows the
incoming and outgoing segments separately, allowing a sharp impact or rebound without forcing the tool to slow to zero. Two corner endpoints give a
straight segment. Existing keys remain Smooth until edited. Other smooth endpoints can still curve a mixed segment; this is not collision avoidance.
Foot Offset - Striking and Foot Offset - Opposite set each foot's planted position independently for one-hand strikes: positive forward, negative
backward, zero unchanged. Existing Stance Stagger tuning converts without changing the stance. Preview shows the prepared stance; gameplay
uses normal footfalls to reach it, rather than taking another step on every blow.
Native interpolation blends corresponding positions and body controls linearly and rotations as normalized hemisphere-aligned quaternions.
It reproduces samples and clamps lookup to the closest convex-domain boundary without
moving the actual contact. Outside coverage is shown in the panel. Tour and Check use the full blend; check interior contacts as well as extrema.
Target surfaces are editor-only `.blend` data, not exported bounds or target-specific animations. Only the sample points define the blend volume.
Animation Authoring contains the shared preview tool and Blend Spaces outside the character's export collection.
Each activity under Blend Spaces groups its sample collections, target surfaces and contact arrow. Existing groups move without replacing objects or changing tuning.
Hide or exclude that root to hide all helpers and procedural overlays together without hiding the character. Existing helpers adopt it on load or script reload.
Use Target Blend Space > Pick Target Point, then click once on the target patch to place the contact without changing selection. Misses retry;
Esc or right-click cancels. The evaluated patch, including modifiers, supplies the hit position and outward normal. Picking stops a target tour,
not ordinary swing playback. Picking has one home under Target Blend Space; there is no separate Select Contact action.
The viewport sidebar, N > Rylogic Rig > Strike Path, keeps the same ordered sections available while a key, target or linked tool is selected.
Advanced Setup also holds the linked-instance reference. Tool length and orientation come from the linked tool's source markers.
The Strike Path visibility toggle lives in Overlay, not in the authoring panel.
For one hand, select Bare Hands in Edit Swing to ignore the linked tool for this activity. Both hands always strike with fists. Each key controls
their midpoint and the left fist's rotation. The fists lie along the key's separation axis (Ax, Ay, Az in the key frame, the frame's X axis by default),
and the right fist mirrors the left across the midpoint plane normal to that axis. Add Key stores the sampled axis, so an inserted key keeps both fists in place.
Spacing is the full goal gap in mean arm lengths;
the slider runs from 0 to 3 and larger values can be typed. Native Preview draws both requested and solved paths and reports the larger error.
For a custom fist, key both hands' finger and thumb locations and rotations at frame 1 of an Action named Fist. Enable Fake User so the
Action survives unlinking. Refresh Preview after editing it. Bare strikes use that pose; without it they curl procedurally. Tool grips
still wrap around the handle. Wrist motion comes from the strike, not the Action.
Native Preview prepares the planted stance with production locomotion footfalls before evaluating a fully weighted
activity on a level Z=0 floor. The two foot offsets set the prepared stance independently; repeated blows keep those feet planted, as in the game.
It does not simulate world physics or choose a stance against an actual obstacle. Refresh Preview after changing the rig or movement-cycle actions. Without native preview, the path overlay uses
rest-pose shoulders and does not predict torso motion or IK. Save, export, undo/redo, load, Stop and add-on unload restore the original pose, action
slot, constraints, NLA, drivers and connected-bone flags. Native joint translations temporarily bypass Blender's connected-bone pinning; rest
transforms and animation keys are not edited. A native error stops playback, restores the rig and is shown in the panel.
Saving resumes an active Native Preview after writing the authored state, keeping its pose, path and selected time rather than switching to the rest-pose approximation.
Keys are authored for the left hand; a right-handed strike mirrors them, so direct key insertion converts the displayed pose back to authored-left inputs.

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
	"version": (2, 8, 11),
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
	for _name in ("activity_types", "limits", "rig_desc", "strike_path", "authoring", "strike_blend", "strike_markers", "strike_surface", "strike_tool", "props", "gait_desc", "gait_template", "validate", "pin", "ragdoll", "native_preview", "strike_preview", "operators", "ui", "draw"):
		# A module added since the last load has not been imported yet, and is imported below
		if _name in locals():
			importlib.reload(locals()[_name])

from . import authoring, draw, native_preview, operators, pin, props, strike_blend, strike_markers, strike_preview, strike_surface, strike_tool, ui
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
	strike_preview.Register()
	operators.Register()
	strike_markers.Register()
	ui.Register()
	if not bpy.app.background:
		draw.Register()


def unregister() -> None:
	"""Unregister everything that 'register' added."""
	strike_preview.Unregister()
	strike_markers.Unregister()
	draw.Unregister()
	ui.Unregister()
	operators.Unregister()
	pin.Unregister()
	props.Unregister()
