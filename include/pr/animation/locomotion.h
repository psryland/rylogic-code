//*****************************************************************************
// Procedural animation - locomotion controller
//  Copyright (c) Rylogic Ltd 2026
//*****************************************************************************
// Poses a character's body to follow its motion through the world, guided by a gait description (see gait.h):
//  - The caller requests a movement family, such as "bipedal" or "quadruped". The character moves in the requested family while the ground
//    beneath its feet is no steeper than the family's slope limit, and otherwise in the first family of the gait that the ground allows. A
//    change of family blends smoothly from the old family's stance and walking limbs to the new family's.
//  - Each step builds a guide pose: the stance plus the repeating body motion of the family's cycles, both blended between the two cycles either side
//    of the body's speed, with the motion scaled down towards a standstill. The guide sets the shape of the body, the necks, the tails, any digits, and the
//    hanging limbs. It never moves the feet.
//  - Walking limbs step in the footfall order of the family's cycles. Planted feet stay fixed in the world, swinging feet arc up and out from
//    the body to a predicted landing point on the ground, and a standing character steps until its feet are back beneath it. Stride and cadence
//    follow the body's actual speed, so the movement is never a playback of the authored cycles.
//  - A raised foot turns with its limb, keeping the stance's angle at the ankle or wrist, and turns back to the ground's orientation as it comes
//    down to land.
//  - A planted foot or hand lies flat on the ground. Its sole is the plane through its contact and the contacts at the tips of its digits in
//    the rest pose. The digits of a planted foot lie along that plane with their tips on it.
//  - The pelvis and chest follow the height of the ground under the hind and fore feet, so the body pitches on slopes. The cycles' hip height
//    sets how high the legs carry the body above the ground, blended by speed.
//  - The pelvis and chest turn about the up axis in time with the legs and arms by the cycles' spine sway, so the spine bends from side to
//    side as the limbs step. While the body turns, the chest leads into the turn and the pelvis trails it.
//  - Neck chains turn to look at a world point, fading in and out.
//  - The body breathes at a rate and depth set by the caller. Each breath turns the chest bone about its head so that its tip moves out from the
//    front of the body, so the rib cage swells, and rolls the shoulders back. The necks keep aiming where the guide aims, so the head moves only a little.
//    Callers can move things held against the chest with the chest's motion, see 'Locomotion::chest_motion'.
//  - Each tail trails behind its base along the ground like a rope, as one smooth curve: the first bone continues the line of the spine with a
//    small bend down, and each later bone bends a little at a time, steeply down while it can and then flatter, until the tail's skin rests
//    on the ground. The first bone heads across the ground with the swaying hips, and the dragged rope behind it sets which way each later bone
//    heads, so the sway travels down the tail as an 'S' wave. The first bone's joint limits are measured from the guide's tail shape.
//  - A body that stays unsupported falls with its walking limbs spread out from the body, and they swing down to the ground when it lands.
//  - A swimming family (medium "water") has no walking limbs, so every limb hangs from the body in the guide pose, and the body is never
//    airborne. The body and tails ignore the ground beneath them, and the family's body wave bends the spine and tails from side to side.
//    Its cycles play at the caller's stroke speed rather than the body's measured speed, because strokes push the body rather than follow it.
//    While the body enters or leaves the water, the body's height and the tails blend between following the ground and floating.
//    A swimmer that the caller asks to right itself turns its limbs towards its lowest side as it leans, so the low limbs reach out and the high limbs fold in.
//  - The caller can move an arm's hand to a grasp: a world frame where the hand's hold frame goes (see 'LimbState::hold'), so the grasp sets the
//    hand's whole orientation and the arm's usual swing does not turn it. The hand fades to and from the grasp. A grasp beyond the arms' reach
//    makes the body stoop: the hips sink and move back and the spine pitches forward, by the least amount that brings every grasping arm within
//    reach. A grasping arm's elbow flares out from the body and stays outside the torso, which is the capsule around the spine that just reaches
//    the arms' roots in the rest pose. A grasp with a wrap radius closes the hand's digits around a bar of that radius that lies against the palm
//    at the hold frame's origin, along the frame's +Z.
//  - The caller starts and stops activities (see activity.h), such as a sequence of punches, by name. The controller runs them for their types:
//     - An activity plays at the caller's simulation time ('BodyState::time') minus the time at which the caller started it, so callers can
//       vary bodies by their start times and know when timeline marks happen without asking the controller.
//     - An activity controls its own chains only. It fades in from, and out to, the gait's goals for those chains over times that the caller
//       chooses. Starting an activity stops any running activity that shares a chain, with the same fade.
//     - While a Planted activity plays, the body holds its posture family's stance, shifted as the activity needs, and does not travel.
//       A Free activity leaves the gait alone. The Travel and Mounted root modes are not yet supported.
//     - The controller holds no code for any particular type, so new types need no changes here.
//
// The body's motion comes from outside (for example, a physics simulation); the controller does not move the character's origin.
// Model space has +Z up. The body's up is the model's +Z axis in world space, so the body may stand on any surface: a slope, a wall, or a ceiling.
// The ground is found by short rays cast along the body's down direction, each about as long as the limb or tail that it serves. The rays are
// gathered so that each step queries the ground at most three times: once for the feet beneath the body, once for the landings of swinging feet,
// and once for the tail joints.
#pragma once
#include "pr/animation/forward.h"
#include "pr/animation/rig.h"
#include "pr/animation/pose.h"
#include "pr/animation/targets.h"
#include "pr/animation/target_path.h"
#include "pr/animation/solve.h"
#include "pr/animation/gait.h"

namespace pr::animation
{
	// A world-space ray that looks for the ground
	struct GroundRay
	{
		v4 origin = v4::Origin();     // The start of the ray (w = 1)
		v4 direction = -v4::ZAxis();  // Unit direction (w = 0)
		float length = 0.0f;          // The distance searched from the origin (> 0)
	};

	// Where a ground ray first meets a surface, in world space
	struct GroundHit
	{
		v4 point = v4::Origin();    // The surface point
		v4 normal = v4::ZAxis();    // The surface's unit normal, on the side that the ray came from
		bool hit = false;           // False if the ray met no surface within its length; 'point' and 'normal' are then unspecified
	};

	// The surfaces that a character can stand on
	struct IGround
	{
		virtual ~IGround() = default;

		// Write into 'hits[i]' the first surface that 'rays[i]' meets within its length. A ray that starts inside a solid meets it at its origin.
		// The spans have equal lengths. Callers gather their queries so that one call answers many rays.
		virtual void Probe(std::span<GroundRay const> rays, std::span<GroundHit> hits) const = 0;
	};

	// The world-space motion of a character's model origin
	struct BodyState
	{
		xform model_to_world = xform::Identity();
		v4 velocity = {};           // Linear velocity (w = 0)
		v4 angular_velocity = {};   // Axis * radians per second (w = 0)
		bool supported = true;      // False while the body is not resting on the ground, for example when falling. Brief losses are ignored, see 'Locomotion::AirborneDelay'.
		v4 gravity = {};            // The world-space acceleration due to gravity (w = 0), or zero if there is none. Families with a slope limit need it.
		float stroke_speed = 0.0f;  // The speed that a water family's strokes would drive the body at, in m/s (>= 0). Water families play their cycles at this speed rather than the measured velocity, and never slower than their slowest cycle, see 'Locomotion::Advance'.
		float calm_tilt = 0.0f;     // The tilt (radians) up to which a swimming body makes no effort to right itself, see 'Locomotion::RightingReach'. Needs 'gravity'.
		float rough_tilt = 0.0f;    // The tilt (radians, > 'calm_tilt' to enable righting) at which a swimming body's limbs reach fully towards its lowest side. Zero disables righting.
		double time = 0.0;          // The caller's simulation time in seconds. Activities play at this time minus their start times, see 'Locomotion::StartActivity'.
	};

	// A breathing motion. Each breath eases in and out, peaking halfway through the breath. Zero depths give no motion.
	struct Breath
	{
		float rate = 0.0f;       // Breaths per second (>= 0)
		float chest = 0.0f;      // How far the tip of the chest bone moves out from the front of the body at the peak of a breath, in metres (>= 0)
		float shoulders = 0.0f;  // How far the shoulders roll back at the peak of a breath, in radians (>= 0)
	};

	// Where a hand holds something, in world space
	struct Grasp
	{
		xform frame = xform::Identity();  // Where the hand's hold frame goes (see 'LimbState::hold'). Its origin is the point on the palm that touches the held thing.
		float wrap = 0.0f;                // The radius (metres, >= 0) of a bar that the digits close around, such as a handle, or 0 to leave the digits open
	};

	// What a walking limb's foot is doing
	enum class EFootState
	{
		// Planted on the ground, fixed in world space
		Stance,

		// Moving through the air from its lift-off frame to its landing frame
		Swing,

		// Held beneath the body because the body is not supported
		Air,
	};

	// The state of one limb that walks in at least one family. Frames are world-space transforms of the limb's end bone.
	struct LimbState
	{
		int chain = -1;                       // The limb's chain index in the rig
		int contact = -1;                     // The contact that the limb stands on
		Footfall footfall;                    // The limb's timing at the current speed
		EFootState state = EFootState::Stance;
		float swing = 0.0f;                   // Swing progress in [0,1]
		float swing_window = 1.0f;            // The fraction of the step cycle that the current swing lasts
		xform foot = xform::Identity();       // The end bone's goal this step
		xform lift = xform::Identity();       // Swing: where the foot left the ground
		xform land = xform::Identity();       // Swing: where the foot will touch down
		v4 ground = v4::Origin();             // The point on the ground beneath the foot's contact, ignoring the swing's arc
		v4 stance_contact = v4::Origin();     // The limb's contact point in the family's stance, in model space, on the ground plane (z = 0)
		quat stance_rot = Identity<quat>();   // The end bone's model-space orientation in the family's stance
		quat stance_bend = Identity<quat>();  // The end bone's orientation relative to the limb's middle bone in the family's stance
		float free = 0.0f;                    // In [0,1]. How much a raised foot turns with its limb, from the orientation of 'foot' (0) to 'stance_bend' (1).
		float support = 1.0f;                  // In [0,1]. How much the limb stands on 'foot'. Otherwise it hangs from the body as in the guide pose.
		float reach = 0.0f;                   // The limb's length from its root joint to its contact. Ground rays for the foot reach this far either side of it.
		v4 sole_up = v4::YAxis();             // The unit normal of the sole or palm in the end bone's space, pointing away from the ground. See 'Locomotion::FindSole'.
		std::optional<xform> hold;            // The hand's hold frame in the end bone's space (see 'ActivityLimb::hold'), or none. See 'Locomotion::FindSole'.
		float skin = 0.0f;                    // The depth (metres, >= 0) of the skin under the digits' bones on the palm side, see 'Locomotion::FindSole'
		std::vector<int> digits;              // The digit chains attached to the limb's end bone
		std::vector<std::pair<int, xform>> fist; // Closed-hand local frames indexed by rig bone, resolved once at construction
		int thumb = -1;                       // The digit chain in 'digits' that opposes the others, or -1. See 'Locomotion::FindSole'.
	};

	// Animates a rig from its body's motion. See the top of this file.
	struct Locomotion
	{
		// Construct for 'rig', which must outlive the controller, with a gait that is valid for it. Throws 'std::invalid_argument' otherwise.
		// The character starts in the gait's first family.
		Locomotion(Rig const& rig, GaitDesc gait)
			: m_rig(rig)
			, m_gait(std::move(gait))
			, m_families()
			, m_pose(rig)
			, m_guide(rig)
			, m_guide_targets(rig.chains.size())
			, m_targets(rig.chains.size())
			, m_limbs()
			, m_neutral()
			, m_landings()
			, m_tails()
			, m_probe_rays()
			, m_probe_hits()
			, m_rot_offset(rig.bones.size())
			, m_pos_offset(rig.bones.size())
			, m_tail_ground()
			, m_finish_refresh()
			, m_legs()
			, m_leg_reach(0.0f)
			, m_spine(-1)
			, m_terrain()
			, m_family(0)
			, m_prev_family(0)
			, m_requested(0)
			, m_request_blend_s(1.0f)
			, m_request_pending(false)
			, m_family_weight(1.0f)
			, m_activities()
			, m_running()
			, m_activity_limbs()
			, m_activity_out(rig.chains.size())
			, m_activity_curl(rig.chains.size())
			, m_activity_wrap(rig.chains.size())
			, m_activity_fist(m_gait.fist.empty() ? 0 : rig.chains.size())
			, m_fist_weight(m_activity_fist.size())
			, m_curl(rig.chains.size())
			, m_wrap(rig.chains.size())
			, m_wrap_weight(rig.chains.size())
			, m_activity_chest(v4::Zero())
			, m_gait_speed(0.0f)
			, m_turn_rate(0.0f)
			, m_look()
			, m_look_weight(0.0f)
			, m_breath()
			, m_breath_phase(0.0f)
			, m_chest_stance(xform::Identity())
			, m_chest_motion(xform::Identity())
			, m_reaches()
			, m_stoop(0.0f)
			, m_torso_radius(0.0f)
			, m_shoulders()
			, m_wave_bones()
			, m_phase(0.0f)
			, m_unsupported_s(0.0f)
			, m_fall(0.0f)
			, m_lean()
			, m_up(v4::ZAxis())
			, m_ground_up(v4::ZAxis())
			, m_started(false)
		{
			// Reject gaits that do not fit the rig at the construction boundary so that stepping can rely on them
			auto errors = Validate(m_gait, rig);
			if (!errors.empty())
			{
				std::string msg = "Invalid gait description:";
				for (auto const& e : errors)
					msg.append("\n  ").append(e);

				throw std::invalid_argument(msg);
			}

			// Collect every limb that walks in any family. A limb takes its timing from the first family that it walks in until it steps.
			for (auto const& family : m_gait.families)
			{
				for (auto const& foot : family.cycles[0].footfalls)
				{
					auto chain = LimbChain(rig, foot.contact);
					if (std::none_of(m_limbs.begin(), m_limbs.end(), [=](LimbState const& l) { return l.chain == chain; }))
					{
						auto contact = LimbContact(rig, rig.chains[chain]);
						m_limbs.push_back(LimbState{ .chain = chain, .contact = contact, .footfall = foot, .reach = ChainLength(chain, rig.rest_model[rig.contacts[contact].bone] * rig.contacts[contact].offset) });
						FindSole(m_limbs.back());
					}
				}
			}
			m_neutral.resize(m_limbs.size());

			// Every arm among the limbs can reach for a grasp
			for (int i = 0, iend = static_cast<int>(m_limbs.size()); i != iend; ++i)
			{
				if (rig.chains[m_limbs[i].chain].role == EChainRole::Arm)
					m_reaches.push_back(Reach{ .limb = i, .grasp = Grasp{}, .weight = Fade(), .held = false });
			}

			// Finishing the pose moves the limbs' end bones and digits, and the tails, after the chains are solved. Cache those bones and every
			// descendant of them, so that one pass over just these bones makes the pose's model transforms current again. Parents come before children.
			{
				std::vector<bool> moved(rig.bones.size());
				for (auto const& limb : m_limbs)
					moved[rig.chains[limb.chain].bones.back()] = true;
				for (int c = 0, end = static_cast<int>(rig.chains.size()); c != end; ++c)
				{
					// Tail order also defines the order of the joint rays in the ground query.
					auto const& chain = rig.chains[c];
					if (chain.role != EChainRole::Tail)
						continue;

					// Each tail has one more joint than bones, including the tip.
					moved[chain.bones.front()] = true;
					auto& tail = m_tails.emplace_back();
					tail.chain = c;
					tail.guide.resize(chain.bones.size() + 1);
					tail.rope.reserve(tail.guide.size());
					tail.bones.reserve(chain.bones.size());
					for (auto b : chain.bones)
					{
						// Resolve the first skin contact once. Its depth is its distance from the bone's line because the skin faces the ground.
						auto& bone = tail.bones.emplace_back();
						for (auto const& contact : rig.contacts)
						{
							// Without a skin point the planner keeps the tip above ground instead.
							if (contact.kind != EContactKind::Tail || contact.bone != b)
								continue;

							// The contact offset is fixed in the bone's frame.
							bone.skin = contact.offset.y;
							bone.depth = Sqrt(Sqr(contact.offset.x) + Sqr(contact.offset.z));
							break;
						}
					}
				}
				for (int b = 0, bend = static_cast<int>(rig.bones.size()); b != bend; ++b)
				{
					moved[b] = moved[b] || (rig.bones[b].parent >= 0 && moved[rig.bones[b].parent]);
					if (moved[b])
						m_finish_refresh.push_back(b);
				}
			}
			// The legs carry the hips at the cycles' hip height. Rigs that walk on no legs measure the hip height on all of their walking limbs.
			for (int i = 0, iend = static_cast<int>(m_limbs.size()); i != iend; ++i)
			{
				if (rig.chains[m_limbs[i].chain].role == EChainRole::Leg)
					m_legs.push_back(i);
			}
			if (m_legs.empty())
			{
				for (int i = 0, iend = static_cast<int>(m_limbs.size()); i != iend; ++i)
					m_legs.push_back(i);
			}
			for (auto i : m_legs)
				m_leg_reach += m_limbs[i].reach / static_cast<float>(m_legs.size());

			// Resolve each family's names to bone and limb indices
			for (auto const& family : m_gait.families)
				m_families.push_back(ResolveFamily(family));

			// The first spine chain carries the pelvis and chest
			for (int c = 0, cend = static_cast<int>(rig.chains.size()); c != cend && m_spine < 0; ++c)
			{
				if (rig.chains[c].role == EChainRole::Spine)
					m_spine = c;
			}

			// Resolve each activity's posture and chains, and describe the limbs to the activities
			for (auto const& activity : m_gait.activities)
				m_activities.push_back(ActivityData{ .posture = FamilyIndex(m_gait, activity.posture), .chains = activity.activity->Chains(rig) });
			for (auto const& limb : m_limbs)
				m_activity_limbs.push_back(ActivityLimb{ .chain = limb.chain, .reach = limb.reach, .sole_up = limb.sole_up, .hold = limb.hold });

			// Grasping elbows stay outside the torso: the capsule around the spine whose radius reaches the nearest arm root in the rest pose
			if (m_spine >= 0 && !m_reaches.empty())
			{
				auto [a, b] = SpineSegment(rig.rest_model);
				m_torso_radius = std::numeric_limits<float>::max();
				for (auto const& reach : m_reaches)
					m_torso_radius = std::min(m_torso_radius, DistanceToSegment(rig.rest_model[rig.chains[m_limbs[reach.limb].chain].bones.front()].pos, a, b));
			}

			// Breathing rolls each shoulder back, where a shoulder is the bone that carries an arm and belongs to no chain. Back is away from the
			// front of the body, which faces along the spine turned a quarter turn forward about model +X. The roll turns the arm's root joint
			// back about the shoulder's head.
			if (m_spine >= 0)
			{
				auto const& spine = rig.chains[m_spine].bones;
				auto back = -Normalise(Cross(v4::XAxis(), rig.rest_model[spine.back()].pos - rig.rest_model[spine.front()].pos));
				for (auto const& chain : rig.chains)
				{
					auto shoulder = chain.role == EChainRole::Arm ? rig.bones[chain.bones.front()].parent : -1;
					if (shoulder < 0 || std::any_of(rig.chains.begin(), rig.chains.end(), [=](Chain const& c) { return std::find(c.bones.begin(), c.bones.end(), shoulder) != c.bones.end(); }))
						continue;

					auto reach = rig.rest_model[chain.bones.front()].pos - rig.rest_model[shoulder].pos;
					auto axis = Normalise(Cross(reach, back));
					m_shoulders.push_back(Shoulder{ .bone = shoulder, .axis = Rotate(~rig.rest_model[shoulder].rot, axis) });
				}
			}

			// The body wave bends the joints along the spine, from the chest end to the pelvis, and on down each tail. A bone's rotation bends the
			// body at its head. The spine's base bone is left out, because turning it would turn the whole body rather than bend it.
			auto spine_length = 0.0f;
			auto tail_length = 0.0f;
			if (m_spine >= 0)
			{
				// Spine bones run from the pelvis to the chest, so a bone's head is the sum of its own and later bone lengths from the chest end.
				// Turning a spine bone turns the head end of the body relative to the tail end, which bends the body the opposite way to a tail bone.
				auto const& spine = rig.chains[m_spine].bones;
				for (auto b : spine)
					spine_length += rig.bones[b].length;

				auto s = spine_length;
				for (size_t k = 0; k != spine.size(); ++k)
				{
					if (k != 0)
						m_wave_bones.push_back(WaveBone{ .bone = spine[k], .s = s, .length = rig.bones[spine[k]].length, .sign = -1.0f });

					s -= rig.bones[spine[k]].length;
				}
			}
			for (auto const& tail : m_tails)
			{
				// Tail bones run from the base to the tip
				auto s = spine_length;
				for (auto b : rig.chains[tail.chain].bones)
				{
					m_wave_bones.push_back(WaveBone{ .bone = b, .s = s, .length = rig.bones[b].length, .sign = 1.0f });
					s += rig.bones[b].length;
				}
				tail_length = std::max(tail_length, s - spine_length);
			}
			if (auto body_length = spine_length + tail_length; body_length > 0)
			{
				// Distances and lengths are measured in body lengths
				for (auto& bone : m_wave_bones)
				{
					bone.s /= body_length;
					bone.length /= body_length;
				}
			}

			// Stand in the first family's stance
			UseStance(m_family);
			for (int i = 0, iend = static_cast<int>(m_limbs.size()); i != iend; ++i)
				m_limbs[i].support = m_families[m_family].limb_footfall[i] >= 0 ? 1.0f : 0.0f;
		}

		// The gait that guides the movement
		GaitDesc const& gait() const
		{
			return m_gait;
		}

		// The current pose, the chain targets that produced it, and the limbs that walk in any family
		Pose const& pose() const
		{
			return m_pose;
		}
		std::span<Target const> targets() const
		{
			return m_targets;
		}
		std::span<LimbState const> limbs() const
		{
			return m_limbs;
		}

		// The step cycle position in [0,1)
		float phase() const
		{
			return m_phase;
		}

		// The index of the movement family in 'gait().families' that the character is moving in, or blending to. This is the requested family
		// unless the ground is too steep for it.
		int family() const
		{
			return m_family;
		}

		// The model-space frame of each bone, in rig bone order, when the character holds the family at 'index' in 'gait().families'. This is the
		// stance of the family's slowest cycle, with the hip joints at that cycle's hip height above the model origin.
		std::span<xform const> posture(int index) const
		{
			pr_assert(index >= 0 && index < static_cast<int>(m_families.size()) && "Family index out of range");
			return m_families[index].stance_model;
		}

		// Request the movement family at 'index' in 'gait().families'. Each step blends to it over 'blend_s' seconds (> 0) once the ground allows
		// it, and the same blend time is used when the ground forces a change to another family. A change during a blend starts from the family
		// that was being blended to.
		void RequestFamily(int index, float blend_s)
		{
			pr_assert(index >= 0 && index < static_cast<int>(m_families.size()) && "Family index out of range");
			pr_assert(blend_s > 0 && "Family blend time must be positive");
			m_requested = index;
			m_request_blend_s = blend_s;
			m_request_pending = true;
		}

		// What a caller needs to know about an activity in 'gait().activities' without running it
		struct ActivityInfo
		{
			std::span<int const> chains;      // The chain indices that the activity controls, in increasing order
			int posture;                      // The index in 'gait().families' of the family whose stance the activity plays from
			ERootMode root_mode;              // What happens to the root while the activity plays
			ActivityTimeline const* timeline; // The activity's length, looping and marks. Valid until the activity's parameters change (see 'SetActivityParams').
		};

		// The index of the activity called 'name' in 'gait().activities', or -1 if there is none
		int FindActivity(std::string_view name) const
		{
			return ActivityIndex(m_gait, name);
		}

		// Describe the activity at 'activity' in 'gait().activities'
		ActivityInfo activity_info(int activity) const
		{
			pr_assert(activity >= 0 && activity < static_cast<int>(m_activities.size()) && "Activity index out of range");
			auto const& desc = *m_gait.activities[activity].activity;
			return ActivityInfo{
				.chains = m_activities[activity].chains,
				.posture = m_activities[activity].posture,
				.root_mode = desc.RootMode(),
				.timeline = &desc.Timeline(),
			};
		}

		// Replace the parameters of the activity at 'activity' in 'gait().activities' with 'params', read as the activity's own type (see
		// 'IActivity::WriteParams'). The new parameters must fit the rig and control the same chains. Plays of the activity continue at their current
		// time with the new parameters. Throws 'std::runtime_error' if 'params' does not follow the type's schema, and 'std::invalid_argument' if the
		// activity does not fit the rig, would control other chains, or would change its root mode. The activity is unchanged when it throws.
		void SetActivityParams(int activity, json::Object const& params)
		{
			// Read the new activity as the same type as the old one
			pr_assert(activity >= 0 && activity < static_cast<int>(m_activities.size()) && "Activity index out of range");
			auto& entry = m_gait.activities[activity];
			auto context = std::format("activity '{}'", entry.name);
			auto desc = ReadActivity(entry.activity->Type(), params, context);

			// The new parameters must fit the rig, and the chains are fixed because running plays and the caller rely on them
			std::vector<std::string> errors;
			desc->Validate(m_rig, WalkingChains(m_gait, m_rig), context, errors);
			if (!errors.empty())
			{
				std::string msg = "Invalid activity parameters:";
				for (auto const& e : errors)
					msg.append("\n  ").append(e);

				throw std::invalid_argument(msg);
			}
			if (desc->Chains(m_rig) != m_activities[activity].chains || desc->RootMode() != entry.activity->RootMode())
				throw std::invalid_argument(std::format("{}: the new parameters would control different chains or the root differently", context));

			entry.activity = std::move(desc);
		}

		// Start the activity at 'activity' in 'gait().activities' at the caller's time 'start_time' (see 'BodyState::time'), fading it in over
		// 'fade_s' seconds (>= 0, 0 for no fade). The activity plays at 'BodyState::time - start_time', so callers can start it in the past to join
		// it part way through, or vary its start time between bodies so that they do not move in step. Any running activity that shares a chain with
		// it stops at 'start_time' with the same fade. A Planted activity requests its posture family, blending to it over 'fade_s' seconds (or a
		// short time for no fade). Throws 'std::invalid_argument' for root modes that the controller does not yet support (Travel and Mounted).
		void StartActivity(int activity, double start_time, float fade_s)
		{
			// Reject root modes that have no runner support
			pr_assert(activity >= 0 && activity < static_cast<int>(m_activities.size()) && "Activity index out of range");
			pr_assert(fade_s >= 0 && "Fade time must not be negative");
			auto mode = m_gait.activities[activity].activity->RootMode();
			switch (mode)
			{
				case ERootMode::Planted:
				case ERootMode::Free:
				{
					break;
				}
				case ERootMode::Travel:
				case ERootMode::Mounted:
				{
					throw std::invalid_argument(std::format("Activity '{}': root mode '{}' is not supported yet", m_gait.activities[activity].name, RootModeNames[static_cast<int>(mode)]));
				}
				default:
				{
					throw std::invalid_argument("Unknown root mode");
				}
			}

			// Stop the running activities that share a chain, including an earlier run of this activity
			auto const& chains = m_activities[activity].chains;
			for (auto& run : m_running)
			{
				auto const& other = m_activities[run.activity].chains;
				if (run.stop || std::none_of(other.begin(), other.end(), [&](int c) { return std::binary_search(chains.begin(), chains.end(), c); }))
					continue;

				run.stop = start_time;
				run.fade_out = fade_s;
			}

			// A planted activity stands in its posture family's stance
			m_running.push_back(Running{ .activity = activity, .start = start_time, .fade_in = fade_s, .stop = std::nullopt, .fade_out = 0.0f, .targets = {} });
			if (mode == ERootMode::Planted)
				RequestFamily(m_activities[activity].posture, std::max(fade_s, MinActivityBlend));

			UseStance(m_family);
		}

		// Stop the running activity at 'activity' in 'gait().activities' at the caller's time 'stop_time', fading it out over 'fade_s' seconds
		// (>= 0, 0 for no fade). Does nothing if the activity is not running or is already stopping. The posture family stays requested; callers
		// request the family that the body should move in next.
		void StopActivity(int activity, double stop_time, float fade_s)
		{
			// Only a run that has not been stopped is affected
			pr_assert(fade_s >= 0 && "Fade time must not be negative");
			for (auto& run : m_running)
			{
				if (run.activity != activity || run.stop)
					continue;

				run.stop = stop_time;
				run.fade_out = fade_s;
			}
			UseStance(m_family);
		}

		// Set what the running activity at 'activity' in 'gait().activities' acts on. Targets that move should be set again every step. Does nothing
		// if the activity is not running. Each type documents which targets it reads.
		void SetActivityTargets(int activity, ActivityTargets const& targets)
		{
			// Every run of the activity, including one that is fading out, acts on the latest targets
			pr_assert((!targets.strike || (IsFinite(targets.strike->point) && IsFinite(targets.strike->normal) && FEqlAbsolute(Length(targets.strike->normal), 1.0f, 1e-4f) && targets.strike->normal.w == 0)) && "Strike needs a finite contact and outward unit normal");
			for (auto& run : m_running)
			{
				if (run.activity == activity)
					run.targets = targets;
			}
		}

		// True while the activity at 'activity' in 'gait().activities' is running and has not been stopped
		bool activity_running(int activity) const
		{
			return std::any_of(m_running.begin(), m_running.end(), [=](Running const& r) { return r.activity == activity && !r.stop; });
		}

		// Forget the body's motion history so that the next step starts afresh, as the first step does: every foot plants beneath the body, tails take
		// the guide's shape, and the smoothed speed, turning, ground height and fall start from rest. Use this when the body has moved without being
		// stepped, for example after it was not animated for a while. The family, look, breath and grasps are kept.
		void Restart()
		{
			// The first step after this plants the feet and rebuilds the world-space state from the body
			m_started = false;
			for (auto& tail : m_tails)
				tail.rope.clear();

			m_terrain = TargetPath();
			m_gait_speed = 0.0f;
			m_turn_rate = 0.0f;
			m_unsupported_s = 0.0f;
			m_fall = 0.0f;
		}

		// True once the latest requested family has been chosen by a step and any blend to it has finished. The chosen family is 'family()', which
		// differs from the request on ground too steep for it.
		bool family_settled() const
		{
			return !m_request_pending && m_family_weight.Finished();
		}

		// Turn the neck chains to face 'world_point', or back to rest if it is empty, over 'fade_s' seconds (> 0). A head that already faces a point
		// moves its gaze smoothly to the new point over the same time.
		void SetLook(std::optional<v4> world_point, float fade_s)
		{
			// Fading out keeps the last point so that the head turns back along the same path. A head at rest starts facing the new point at once,
			// because its weight hides the jump.
			if (world_point && m_look_weight.Value() == 0 && m_look_weight.Finished())
				m_look = TargetPath(xform(*world_point, Identity<quat>()));
			else if (world_point)
				m_look.Retarget(xform(*world_point, Identity<quat>()), fade_s);

			m_look_weight.Start(world_point ? 1.0f : 0.0f, fade_s);
		}

		// Breathe with 'breath' from the next step. The breath continues from where it is, so changes of rate do not jump, but changes of depth
		// show at once; callers that change depth suddenly should ease it.
		void SetBreath(Breath const& breath)
		{
			pr_assert(breath.rate >= 0 && breath.chest >= 0 && breath.shoulders >= 0 && "Breath values must not be negative");
			m_breath = breath;
		}

		// Move the hand of the arm on 'side' to 'grasp', given in world space, or back to the arm's usual pose if it is empty, over 'fade_s' seconds (> 0).
		// The rig must have a walking arm on 'side' whose hand has a hold frame. A grasp on something that moves should be set again every step; only a
		// change between holding and letting go starts a new fade. A grasp beyond the arm's reach makes the body stoop (see the file header).
		void SetReach(ESide side, std::optional<Grasp> const& grasp, float fade_s)
		{
			// Find the arm. A hand that lets go keeps its last grasp so that it fades back from where it was.
			pr_assert(fade_s > 0 && "Fade time must be positive");
			auto it = std::find_if(m_reaches.begin(), m_reaches.end(), [&](Reach const& r) { return m_rig.chains[m_limbs[r.limb].chain].side == side; });
			pr_assert(it != m_reaches.end() && "The rig has no walking arm on this side");
			pr_assert(m_limbs[it->limb].hold && "The arm's hand has no hold frame");
			if (grasp)
				it->grasp = *grasp;

			if (it->held != grasp.has_value())
				it->weight.Start(grasp ? 1.0f : 0.0f, fade_s);

			it->held = grasp.has_value();
		}

		// How far the body is stooping for its grasps, in [0,1]
		float stoop() const
		{
			return m_stoop;
		}

		// The model-space transform that moves the chest from its stance to where this step put it: the body's sway, weight shift, lean into turns,
		// pitch over the ground, the cycles' motion, and the breath, but not the stoop for grasps. Applying it to a model-space point held against the
		// still chest moves the point with the chest. It is the identity for a rig without a spine and for a body standing still on level ground without breathing.
		xform const& chest_motion() const
		{
			return m_chest_motion;
		}

		// Advance by 'dt' seconds (>= 0) and pose the rig for 'body' on 'ground'
		void Step(float dt, BodyState const& body, IGround const& ground)
		{
			// Find where each foot would stand beneath the body now. Planting, settling and lifting all compare the feet with these frames.
			m_up = Rotate(body.model_to_world.rot, v4::ZAxis());
			UseStance(m_family, Invert(body.model_to_world));
			FindNeutralFeet(body.model_to_world, ground);

			// Move in the requested family if the ground beneath the feet allows it, otherwise in the first family that it allows. Activities that
			// have faded out end.
			ChooseFamily(body.gravity);
			EndFadedActivities(body.time);

			// The first step plants every foot beneath the body
			if (!m_started)
			{
				for (int i = 0, iend = static_cast<int>(m_limbs.size()); i != iend; ++i)
				{
					m_limbs[i].foot = m_neutral[i];
					m_limbs[i].state = EFootState::Stance;
				}
				m_started = true;
			}

			// Contact with the ground can drop out for a moment, for example as the body bumps over uneven ground, while the feet are still on it.
			// Only a support loss that lasts longer than 'AirborneDelay' lifts the feet off the ground, so brief losses do not interrupt the stepping.
			// A swimming body is held up by the water, so it is never airborne.
			auto const& family = m_gait.families[m_family];
			m_unsupported_s = body.supported ? 0.0f : m_unsupported_s + dt;
			auto airborne = family.medium != EFamilyMedium::Water && m_unsupported_s > AirborneDelay;
			m_fall = Clamp(m_fall + (airborne ? dt : -dt) / FallResponse, 0.0f, 1.0f);

			// Find how a righting body leans: world down seen from the body, flattened onto the body's horizontal plane, points at its lowest side, which
			// may be to the side, forward, or back. The limbs reach towards that side by a fraction that grows from 0 at the calm tilt to 1 at the rough
			// tilt. The tilt is measured 'RightingLead' seconds ahead at the body's current rate of turning, so the limbs ease off before the body swings
			// back through upright rather than after, which damps the rocking instead of feeding it.
			m_lean = v4{};
			if (body.rough_tilt > body.calm_tilt && LengthSq(body.gravity) > 0)
			{
				auto down = Rotate(~PredictBody(body, RightingLead).rot, Normalise(body.gravity));
				auto across = v4(down.x, down.y, 0, 0);
				auto tilt = std::atan2(Length(across), -down.z);
				if (LengthSq(across) > Sqr(tiny<float>))
					m_lean = Normalise(across) * Clamp((tilt - body.calm_tilt) / (body.rough_tilt - body.calm_tilt), 0.0f, 1.0f);
			}

			// Measure the speed along the surface that the feet must keep up with, including turning on the spot. The family's slowest cycle sets
			// what counts as moving. A swimmer's strokes cause its motion through the water rather than follow it, and waves move the body without
			// any stroking, so a water family uses the caller's stroke speed instead of the measured velocity. A swimmer must keep stroking to hold
			// its place in the water, so it never strokes slower than its slowest cycle.
			auto const& slowest = family.cycles.front();
			auto tangential = body.velocity - m_up * Dot(body.velocity, m_up);
			auto travel_sq = family.medium == EFamilyMedium::Water ? Sqr(std::max(body.stroke_speed, slowest.speed)) : LengthSq(tangential);
			auto turn = Dot(body.angular_velocity, m_up) * TurnRadius();
			auto speed = Sqrt(travel_sq + Sqr(turn));
			auto moving = !airborne && speed >= StandSpeedFraction * slowest.speed;

			// The cycle blend and the body motion follow a smoothed speed, so that footfall timing and body motion change gradually
			m_gait_speed += ((moving ? speed : 0.0f) - m_gait_speed) * std::min(dt / BodyResponse, 1.0f);
			m_turn_rate += (Dot(body.angular_velocity, m_up) - m_turn_rate) * std::min(dt / BodyResponse, 1.0f);

			// Blend the limbs' support and timing towards the chosen family
			m_family_weight.Step(dt);
			UpdateLimbs();

			// Advance the cycle. A standing body that is out of place steps at the slowest cycle's cadence.
			auto cadence = airborne ? 0.0f : moving ? speed / Stride(family, speed) : NeedsSettling() ? slowest.speed / slowest.stride : 0.0f;
			auto dphase = cadence * dt;
			m_phase = Frac(m_phase + dphase);

			// Advance each limb's stance and swing, collecting the landings that swinging feet still need to aim at
			m_landings.clear();
			m_probe_rays.clear();
			for (int i = 0, iend = static_cast<int>(m_limbs.size()); i != iend; ++i)
				AdvanceLimb(i, body, airborne, moving, cadence, dphase);

			// Aim the swinging feet at the ground beneath their predicted landings
			auto hits = ProbeGround(ground);
			for (int k = 0, kend = static_cast<int>(m_landings.size()); k != kend; ++k)
			{
				auto& limb = m_limbs[m_landings[k].limb];
				limb.land = FootOnGround(limb, m_probe_rays[k], hits[k], m_landings[k].body_rot);
			}

			// Move each foot along its swing, then find the ground beneath it. Feet swing outward, away from the body's midline, which is the
			// model's X = 0 plane.
			for (auto& limb : m_limbs)
			{
				auto side = limb.stance_contact.x > 0 ? 1.0f : limb.stance_contact.x < 0 ? -1.0f : 0.0f;
				MoveSwingingFoot(limb, limb.footfall.swing_height * m_up, Rotate(body.model_to_world.rot, v4(side * limb.footfall.swing_out, 0, 0, 0)));
				limb.ground = GroundUnder(limb);
			}

			// Build the guide pose. Its motion grows with speed up to the slowest cycle's speed, so a standing character holds the stance.
			m_breath_phase = Frac(m_breath_phase + m_breath.rate * dt);
			BuildGuide(std::min(m_gait_speed / slowest.speed, 1.0f));
			PoseTargets(m_rig, m_guide.model, m_guide_targets);
			std::copy(m_guide_targets.begin(), m_guide_targets.end(), m_targets.begin());

			// Pose the body, then the chains that hang from it. A limb's goal moves from its hanging frame to its foot as it takes weight.
			auto world_to_model = Invert(body.model_to_world);
			for (auto& reach : m_reaches)
				reach.weight.Step(dt);

			StepSpine(dt, world_to_model);
			for (auto const& limb : m_limbs)
			{
				auto foot = world_to_model * limb.foot;
				m_targets[limb.chain].frame = limb.support == 1.0f ? foot : BlendFrame(HangingFrame(limb), foot, limb.support);
			}
			RunActivities(body.time, world_to_model);

			// Grasping hands move from their usual goals, including any activity's, to their grasps
			for (auto const& reach : m_reaches)
			{
				auto weight = reach.weight.Value();
				if (weight == 0)
					continue;

				auto const& limb = m_limbs[reach.limb];
				auto& frame = m_targets[limb.chain].frame;
				frame = BlendFrame(frame, GraspFrame(limb, reach.grasp, world_to_model), weight);
			}
			StepNecks(dt, world_to_model);

			// Bones that no chain solver poses, such as digits and tails, take their shape from the guide. The guide's model transforms are
			// already current for its local transforms, so the pose starts from both.
			std::copy(m_guide.local.begin(), m_guide.local.end(), m_pose.local.begin());
			std::copy(m_guide.model.begin(), m_guide.model.end(), m_pose.model.begin());
			SolvePose(m_rig, m_targets, m_pose);
			ClearElbows();
			TurnRaisedFeet();
			PlantDigits();
			CurlDigits();
			CurlActivityDigits();
			StepTails(body.model_to_world, world_to_model, ground);

			// Bring the bones moved since the solve, and their descendants, up to date
			m_pose.UpdateModel(m_rig, m_finish_refresh);
		}

	private:

		// The fraction of the slowest cycle's speed below which the body is standing
		static constexpr float StandSpeedFraction = 0.1f;

		// How long, in seconds, the body must be continuously unsupported before its feet leave the ground
		static constexpr float AirborneDelay = 0.1f;

		// The fraction of the slowest cycle's stride that a planted foot may be from its neutral position before a standing body steps
		static constexpr float SettleFraction = 0.15f;

		// The angle (radians) that a planted foot may be turned from its neutral orientation before a standing body steps
		static constexpr float SettleTwist = 0.2f;

		// How far a planted foot may drift from its neutral position, as a fraction of the current stride, or turn from its neutral orientation
		// (radians), before it steps out of turn, and the largest fraction of the supporting limbs that may be swinging when it does
		static constexpr float StrainFraction = 0.75f;
		static constexpr float StrainTwist = 0.5f;
		static constexpr float MaxEarlySwingFraction = 0.5f;

		// The seconds that the body takes to follow changes of ground height and speed
		static constexpr float BodyResponse = 0.2f;

		// The seconds that the limbs take to spread out once airborne, or to fold back in on landing
		static constexpr float FallResponse = 0.3f;

		// The furthest that a swimmer's limb ends reach towards its lowest side, as a fraction of each limb's length, and the seconds ahead at which its
		// lean is measured, see 'RightingOffset'
		static constexpr float RightingReach = 0.5f;
		static constexpr float RightingLead = 0.3f;

		// How a full stoop moves the body: the pelvis sinks and moves back (+Y) by these fractions of the legs' reach, and the spine turns forward about
		// the pelvis by 'StoopPitch' radians, the pelvis itself turning by 'StoopPelvisShare' of that so that the hips bend. See 'Stooped'.
		static constexpr float StoopDrop = 0.45f;
		static constexpr float StoopBack = 0.2f;
		static constexpr float StoopPitch = 1.0f;
		static constexpr float StoopPelvisShare = 0.5f;

		// The fraction of an arm's reach within which a body stoops to bring its grasp, the seconds that the stoop takes to follow what the grasps need,
		// and the number of even steps, then halvings, used to find the least stoop that brings a grasp within reach
		static constexpr float StoopReach = 0.95f;
		static constexpr float StoopResponse = 0.3f;
		static constexpr int StoopSamples = 8;
		static constexpr int StoopBisections = 8;

		// How far a grasping elbow flares out from the body, as the length of the outward push added to the arm's unit pole at full grasp, and the step
		// (radians) and number of steps either way around the arm's reach that are searched for an elbow outside the torso, see 'ClearElbows'
		static constexpr float ElbowFlare = 0.5f;
		static constexpr float ElbowStep = 0.08f;
		static constexpr int ElbowSteps = 39;

		// The largest angle (radians) by which a grasping digit bone curls towards the palm, see 'CurlDigits'
		static constexpr float MaxCurl = 1.4f;

		// The seconds of turning by which the chest leads into a turn and the pelvis trails it, and the largest angle (radians) of each
		static constexpr float SpineLeadTime = 0.25f;
		static constexpr float MaxSpineLead = 0.5f;

		// The fraction of the swing height above which a raised foot turns fully with its limb. Below it, the foot turns towards the ground's orientation.
		static constexpr float FreeFootHeight = 0.5f;

		// The largest angle (radians) by which each tail joint bends away from the bone before it, so that a trailing tail curves smoothly to the ground
		static constexpr float TailBend = 0.35f;

		// The number of steps over the first tail bone's swing range that are checked for its droop limits
		static constexpr int TailSwingSamples = 32;

		// The number of halvings used to find each tail bone's steepest droop that stays clear of the ground
		static constexpr int TailBisections = 16;

		// The angle (radians) by which the ground must be less steep than a family's slope limit before the character changes to that family,
		// so that ground close to the limit does not switch families back and forth
		static constexpr float SlopeMargin = 0.05f;

		// The shortest time (seconds) over which a Planted activity blends to its posture family, so that an activity started without a fade
		// does not make the stance jump
		static constexpr float MinActivityBlend = 0.1f;

		// An activity with its names resolved
		struct ActivityData
		{
			int posture;              // The index of the activity's posture family in 'm_gait.families'
			std::vector<int> chains;  // The chains that the activity controls, in increasing order
		};

		// One run of an activity, from its start until it has faded out
		struct Running
		{
			int activity;               // Index into 'm_gait.activities'
			double start;               // The caller's time at which the activity started
			float fade_in;              // The seconds over which the activity fades in (>= 0)
			std::optional<double> stop; // The caller's time at which the activity stops, or empty while it plays on
			float fade_out;             // The seconds over which the activity fades out after 'stop' (>= 0)
			ActivityTargets targets;    // What the activity acts on
		};

		// A bone motion with its bone index resolved
		struct BoneTrack
		{
			int bone;
			EMotionChannel channel;
			std::array<Harmonic, GaitHarmonics> harmonics;
		};

		// A family with its names resolved
		struct FamilyData
		{
			std::vector<std::vector<xform>> stance_local; // Per cycle, per bone, the stance transform relative to the parent bone
			std::vector<xform> stance_model;             // Per bone, the slowest cycle's stance transform in model space, see 'posture'
			std::vector<std::vector<BoneTrack>> tracks;  // Per cycle, the bone motions
			std::vector<int> limb_footfall;              // Per limb in 'm_limbs', its footfall index in the family's cycles, or -1 if it does not walk
		};

		// The two cycles of a family either side of a speed, and the blend from the first (0) to the second (1)
		struct CycleBlend
		{
			int lo;
			int hi;
			float t;
		};

		// A swinging foot whose landing is found by the next ground query
		struct Landing
		{
			int limb;      // Index into 'm_limbs'
			quat body_rot; // The body's predicted orientation at the landing
		};

		// An arm that can reach for a grasp
		struct Reach
		{
			int limb;      // Index into 'm_limbs'
			Grasp grasp;   // The latest grasp, in world space
			Fade weight;   // How strongly the hand holds 'grasp'
			bool held;     // True while the caller asks the hand to hold 'grasp'
		};

		// A bone that breathing rolls back
		struct Shoulder
		{
			int bone;
			v4 axis;       // The unit axis, in the bone's own frame, about which a positive angle rolls the shoulder back
		};

		// A bone that the body wave bends
		struct WaveBone
		{
			int bone;
			float s;       // The distance of the bone's head from the head end of the spine, in body lengths
			float length;  // The bone's length, in body lengths
			float sign;    // +1 if turning the bone bends the body the way that a tail bone does, -1 for the opposite way
		};

		// One bone of a tail being planned over the ground
		struct TailBone
		{
			v4 across;     // The bone's unit heading across the ground (world space)
			std::optional<float> skin; // Distance along the bone to its authored skin point, or none to use the current tip
			float length;  // The bone's length
			float along;   // The distance along the bone from its head to the skin point that must stay above the ground
			float depth = 0; // The distance of that skin point below the line of the bone
			float ground;  // The droop of the bone when the skin beneath both of its joints rests on the ground. The tail flattens no further than this.
		};

		// One trailing tail. Only the rope carries world-space positions from one step to the next.
		struct Tail
		{
			int chain;
			std::vector<v4> rope;  // Empty until first posed or after a restart
			std::vector<v4> guide; // This step's world-space joints before dragging, from base to tip
			std::vector<TailBone> bones;
			float length;          // Sum of the current guide link lengths
		};

		Rig const& m_rig;
		GaitDesc m_gait;
		std::vector<FamilyData> m_families;        // Parallel to 'm_gait.families'
		Pose m_pose;
		Pose m_guide;                              // This step's guide pose
		std::vector<Target> m_guide_targets;       // The chain targets that reproduce the guide pose
		std::vector<Target> m_targets;
		std::vector<LimbState> m_limbs;
		std::vector<xform> m_neutral;              // Per limb, the foot frame beneath the body this step
		std::vector<Landing> m_landings;           // The landings that this step's second ground query answers
		std::vector<Tail> m_tails;                 // In rig order, excluding non-tail chains
		std::vector<GroundRay> m_probe_rays;       // The rays of the next ground query
		std::vector<GroundHit> m_probe_hits;       // The answers to the latest ground query
		std::vector<v4> m_rot_offset;              // Per bone, this step's rotation-vector motion (scratch)
		std::vector<v4> m_pos_offset;              // Per bone, this step's position motion (scratch)
		std::vector<float> m_tail_ground;                // The ground height beneath each joint of the tail being planned (scratch)
		std::vector<int> m_finish_refresh;    // The bones, in bone order, whose model transforms can be stale after the pose is finished
		std::vector<int> m_legs;    // Indices into 'm_limbs' of the limbs that carry the hips at the cycles' hip height
		float m_leg_reach;          // The mean reach of 'm_legs', which scales the cycles' hip height
		int m_spine;                // The spine chain index, or -1 if the rig has none
		TargetPath m_terrain;       // The smoothed ground height under the hind feet (pos.x) and fore feet (pos.y), in model space
		int m_family;               // The family being moved in, or blended to
		int m_prev_family;          // The family being blended from
		int m_requested;            // The family that the caller wants to move in
		float m_request_blend_s;    // The seconds over which a change of family blends
		bool m_request_pending;     // True from 'RequestFamily' until the next step has chosen a family
		Fade m_family_weight;       // From the previous family (0) to the current family (1)
		std::vector<ActivityData> m_activities; // Parallel to 'm_gait.activities'
		std::vector<Running> m_running;         // The activities that are playing or fading out, in the order that they started
		std::vector<ActivityLimb> m_activity_limbs; // Parallel to 'm_limbs', what the activities know about each limb
		std::vector<Target> m_activity_out;     // Per chain, an activity's goals (scratch)
		std::vector<float> m_activity_curl;     // Per chain, an activity's digit curl (scratch)
		std::vector<float> m_activity_wrap;     // Per chain, an activity's wrap radius (scratch)
		std::vector<float> m_activity_fist;     // Empty for rigs without an authored fist
		std::vector<float> m_fist_weight;       // Blended closed-hand weight per chain
		std::vector<float> m_curl;              // Per chain, the blended digit curl of the running activities this step, see 'CurlActivityDigits'
		std::vector<float> m_wrap;              // Per chain, the radius of the bar that the running activities' hands close around this step, see 'CurlActivityDigits'
		std::vector<float> m_wrap_weight;       // Per chain, how strongly the running activities close the hand around 'm_wrap' this step, in [0, 1]
		v4 m_activity_chest;                    // The model-space move (w = 0) of the chest by the running activities this step, which the necks follow
		float m_gait_speed;         // The smoothed speed that selects cycles and scales body motion
		float m_turn_rate;          // The smoothed rate of turning about the body's up direction, in radians per second
		TargetPath m_look;          // The world-space look point (pos), which moves smoothly to each new point
		Fade m_look_weight;         // How strongly the necks face 'm_look'
		Breath m_breath;            // The caller's breathing motion
		float m_breath_phase;       // The breath cycle position in [0,1)
		xform m_chest_stance;       // The chest bone's model-space frame in this step's stance, before any motion
		xform m_chest_motion;       // The model-space move of the chest from 'm_chest_stance' to this step's chest target, see 'chest_motion'
		std::vector<Reach> m_reaches; // The walking arms, which can reach for grasps
		float m_stoop;              // In [0,1]. How far the body stoops for its grasps, see 'Stooped'.
		float m_torso_radius;       // The radius of the capsule around the spine that grasping elbows stay outside, or 0 if there is none, see 'ClearElbows'
		std::vector<Shoulder> m_shoulders; // The bones that breathing rolls back
		std::vector<WaveBone> m_wave_bones; // The bones that the body wave bends
		float m_phase;               // The step cycle position in [0,1)
		float m_unsupported_s;      // How long the body has been continuously unsupported, in seconds
		float m_fall;               // In [0,1]. How far the limbs are spread out for falling.
		v4 m_lean;                  // The model-space direction (z = 0) of a righting swimmer's lowest side, with length in [0,1] for how far its limbs reach that way, see 'RightingOffset'
		v4 m_up;                    // The body's up direction (model +Z) in world space this step
		v4 m_ground_up;             // The mean unit normal of the ground last found beneath the feet, in world space
		bool m_started;               // False until the feet have been planted

		// Return the fractional part of 'x'
		static float Frac(float x)
		{
			return x - std::floor(x);
		}

		// Blend from frame 'a' (frac = 0) to frame 'b' (frac = 1)
		static xform BlendFrame(xform const& a, xform const& b, float frac)
		{
			// Positions blend linearly, rotations by the shortest arc
			return xform(Lerp(a.pos, b.pos, frac), Slerp(a.rot, b.rot, frac));
		}

		// Resolve the bone and limb names of 'family'
		FamilyData ResolveFamily(GaitFamily const& family) const
		{
			FamilyData data;
			for (auto const& cycle : family.cycles)
			{
				// The stance starts from the rest pose. Listed bones replace their rotation, and root bones may also replace their position.
				auto& stance = data.stance_local.emplace_back();
				for (auto const& bone : m_rig.bones)
					stance.push_back(bone.rest);

				for (auto const& bone : cycle.stance)
				{
					auto& local = stance[m_rig.BoneIndex(bone.bone)];
					local.rot = bone.rotation;
					if (bone.position)
						local.pos = *bone.position;
				}

				// Raise or lower the root bones so that every stance carries the hip joints at the slowest cycle's hip height. The authored height
				// of the hips is ignored because the body's height should follow the legs, not the pose that the cycles happened to be made in.
				// 'HipLift' adds the change in hip height between the cycles.
				if (!m_legs.empty())
				{
					auto model = ModelFrames(stance);
					auto hip_z = 0.0f;
					for (auto i : m_legs)
						hip_z += model[m_rig.chains[m_limbs[i].chain].bones.front()].pos.z / static_cast<float>(m_legs.size());

					auto lift = family.cycles.front().hip_height * m_leg_reach - hip_z;
					for (int b = 0, bend = static_cast<int>(m_rig.bones.size()); b != bend; ++b)
					{
						if (m_rig.bones[b].parent < 0)
							stance[b].pos.z += lift;
					}
				}

				// Each cycle's bone motions
				auto& tracks = data.tracks.emplace_back();
				for (auto const& motion : cycle.motion)
					tracks.push_back(BoneTrack{ .bone = m_rig.BoneIndex(motion.bone), .channel = motion.channel, .harmonics = motion.harmonics });
			}

			// The slowest cycle's stance places the limbs' neutral contacts, because a standing body holds it
			data.stance_model = ModelFrames(data.stance_local.front());

			// Map the controller's limbs to the family's footfalls
			auto const& footfalls = family.cycles[0].footfalls;
			for (auto const& limb : m_limbs)
			{
				auto it = std::find_if(footfalls.begin(), footfalls.end(), [&](Footfall const& f) { return LimbChain(m_rig, f.contact) == limb.chain; });
				data.limb_footfall.push_back(it != footfalls.end() ? static_cast<int>(it - footfalls.begin()) : -1);
			}
			return data;
		}

		// The model-space frame of each bone, given each bone's frame relative to its parent
		std::vector<xform> ModelFrames(std::span<xform const> local) const
		{
			// Parents come before their children
			std::vector<xform> model;
			model.reserve(local.size());
			for (int b = 0, bend = static_cast<int>(m_rig.bones.size()); b != bend; ++b)
			{
				auto parent = m_rig.bones[b].parent;
				model.push_back(parent < 0 ? local[b] : model[parent] * local[b]);
			}
			return model;
		}

		// Set each limb's stance contact and orientation from the stance of family 'f'. Planted activities that play from family 'f' and are not
		// stopping shift the contacts of their legs (see 'IActivity::StanceShift'). Without a body transform, use the activity's default pose.
		// Step refreshes intended contacts from the actual target before footfall advancement; planted feet still move only through normal stepping.
		void UseStance(int f, std::optional<xform> world_to_model = {})
		{
			// Contacts stand on the ground, so only their position across the ground plane is kept
			auto const& model = m_families[f].stance_model;
			for (int i = 0, iend = static_cast<int>(m_limbs.size()); i != iend; ++i)
			{
				auto& limb = m_limbs[i];
				auto const& contact = m_rig.contacts[limb.contact];
				limb.stance_contact = model[contact.bone] * contact.offset;
				limb.stance_contact.z = 0.0f;
				limb.stance_rot = model[m_rig.chains[limb.chain].bones.back()].rot;
				limb.stance_bend = ~model[m_rig.chains[limb.chain].bones[1]].rot * limb.stance_rot;
				m_activity_limbs[i].stance_rot = limb.stance_rot;

				// Only legs take a shifted stance
				if (m_rig.chains[limb.chain].role != EChainRole::Leg)
					continue;

				for (auto const& run : m_running)
				{
					auto const& activity = *m_gait.activities[run.activity].activity;
					if (!run.stop && activity.RootMode() == ERootMode::Planted && m_activities[run.activity].posture == f)
						limb.stance_contact += activity.StanceShift(m_rig, limb.chain, m_leg_reach, world_to_model && run.targets.strike ? std::optional(*world_to_model * run.targets.strike->point) : std::nullopt);
				}
			}
		}

		// Find the cycles of 'family' either side of 'speed'
		static CycleBlend Bracket(GaitFamily const& family, float speed)
		{
			// Speeds outside the family's range use its slowest or fastest cycle
			auto const& cycles = family.cycles;
			auto hi = 0;
			for (auto hend = static_cast<int>(cycles.size()) - 1; hi != hend && cycles[hi].speed < speed; ++hi) {}
			auto lo = std::max(hi - 1, 0);
			if (lo == hi)
				return CycleBlend{ .lo = lo, .hi = hi, .t = 0.0f };

			return CycleBlend{ .lo = lo, .hi = hi, .t = Clamp((speed - cycles[lo].speed) / (cycles[hi].speed - cycles[lo].speed), 0.0f, 1.0f) };
		}

		// The distance the body moves per cycle at 'speed'
		static float Stride(GaitFamily const& family, float speed)
		{
			// Below the slowest cycle, shorter strides keep the cadence from slowing in proportion to the speed. Above the fastest cycle, the stride
			// stays at its longest authored length and the cadence rises, so that feet are never asked to reach further than in an example.
			auto const& cycles = family.cycles;
			if (speed <= cycles.front().speed)
				return cycles.front().stride * Sqrt(speed / cycles.front().speed);
			if (speed >= cycles.back().speed)
				return cycles.back().stride;

			auto b = Bracket(family, speed);
			return Lerp(cycles[b.lo].stride, cycles[b.hi].stride, b.t);
		}

		// The model-space height by which family 'f' raises its hips above its stance at the current speed
		float HipLift(int f) const
		{
			// The stance already carries the hips at the slowest cycle's hip height
			auto const& family = m_gait.families[f];
			auto b = Bracket(family, m_gait_speed);
			auto hip_height = Lerp(family.cycles[b.lo].hip_height, family.cycles[b.hi].hip_height, b.t);
			return (hip_height - family.cycles.front().hip_height) * m_leg_reach;
		}

		// The value of a cycle parameter of family 'f' at the current speed
		float CycleValue(int f, float GaitCycle::* value) const
		{
			// Blend between the cycles either side of the smoothed speed
			auto const& family = m_gait.families[f];
			auto b = Bracket(family, m_gait_speed);
			return Lerp(family.cycles[b.lo].*value, family.cycles[b.hi].*value, b.t);
		}

		// The size of a cycle's walking motion, such as its spine sway, blended between the previous and current families. It grows with speed up to
		// the slowest cycle's speed, like the guide's motion, so that a standing body holds still.
		float WalkAmplitude(float GaitCycle::* value) const
		{
			// Blend the families, then scale by how fast the body walks
			auto w = m_family_weight.Value();
			auto slowest = m_gait.families[m_family].cycles.front().speed;
			return Lerp(CycleValue(m_prev_family, value), CycleValue(m_family, value), w) * std::min(m_gait_speed / slowest, 1.0f);
		}

		// Blend each limb's support between the previous and current families, and take its timing and swing from the family that it walks in
		void UpdateLimbs()
		{
			// A limb that walks in the current family uses its timing there; otherwise it keeps the previous family's timing while it fades out
			auto w = m_family_weight.Value();
			auto const& prev = m_families[m_prev_family];
			auto const& curr = m_families[m_family];
			for (int i = 0, iend = static_cast<int>(m_limbs.size()); i != iend; ++i)
			{
				auto& limb = m_limbs[i];
				auto in_prev = prev.limb_footfall[i] >= 0 ? 1.0f : 0.0f;
				auto in_curr = curr.limb_footfall[i] >= 0 ? 1.0f : 0.0f;
				limb.support = in_prev + (in_curr - in_prev) * w;

				auto f = curr.limb_footfall[i] >= 0 ? m_family : prev.limb_footfall[i] >= 0 ? m_prev_family : -1;
				if (f < 0)
					continue;

				// Blend the timing and swing between the cycles either side of the speed. Touchdowns blend the short way around the cycle.
				auto const& family = m_gait.families[f];
				auto index = m_families[f].limb_footfall[i];
				auto b = Bracket(family, m_gait_speed);
				auto const& lo = family.cycles[b.lo].footfalls[index];
				auto const& hi = family.cycles[b.hi].footfalls[index];
				auto shift = Frac(hi.touchdown - lo.touchdown + 0.5f) - 0.5f;
				limb.footfall.touchdown = Frac(lo.touchdown + shift * b.t);
				limb.footfall.duty = Lerp(lo.duty, hi.duty, b.t);
				limb.footfall.swing_height = Lerp(lo.swing_height, hi.swing_height, b.t);
				limb.footfall.swing_out = Lerp(lo.swing_out, hi.swing_out, b.t);
			}
		}

		// A function that returns the local stance frame of a bone in family 'f', blended between the cycles either side of the current speed
		auto StanceBlend(int f) const
		{
			// The bracketing cycles are the same cycle outside the family's speed range
			auto b = Bracket(m_gait.families[f], m_gait_speed);
			auto const& lo = m_families[f].stance_local[b.lo];
			auto const& hi = m_families[f].stance_local[b.hi];
			return [&lo, &hi, t = b.t](int bone)
			{
				return t == 0 ? lo[bone] : BlendFrame(lo[bone], hi[bone], t);
			};
		}

		// Set 'm_guide' to the blended stance plus the cycles' body motion, scaled by 'amplitude'
		void BuildGuide(float amplitude)
		{
			// Blend each family's stance between its cycles either side of the speed, then blend the previous and current families
			auto w = m_family_weight.Value();
			auto prev = StanceBlend(m_prev_family);
			auto curr = StanceBlend(m_family);
			for (int b = 0, bend = static_cast<int>(m_rig.bones.size()); b != bend; ++b)
				m_guide.local[b] = w == 1.0f ? curr(b) : BlendFrame(prev(b), curr(b), w);

			// Sum the motion of both families, each blended between its cycles either side of the speed
			std::fill(m_rot_offset.begin(), m_rot_offset.end(), v4::Zero());
			std::fill(m_pos_offset.begin(), m_pos_offset.end(), v4::Zero());
			AddMotion(m_prev_family, (1.0f - w) * amplitude);
			AddMotion(m_family, w * amplitude);
			for (auto const& shoulder : m_shoulders)
				m_rot_offset[shoulder.bone] += shoulder.axis * (m_breath.shoulders * Inhale());

			// Root bones carry the hips at the hip height of the cycles either side of the speed
			auto lift = v4(0, 0, Lerp(HipLift(m_prev_family), HipLift(m_family), w), 0);
			for (int b = 0, bend = static_cast<int>(m_rig.bones.size()); b != bend; ++b)
			{
				if (m_rig.bones[b].parent < 0)
					m_pos_offset[b] += lift;
			}

			// Record the chest's frame in the stance at this hip height, before any motion, so 'chest_motion' can measure the chest's movement from it.
			// Parents come before their children, so the frame builds from the chest bone up to its root.
			if (m_spine >= 0)
			{
				auto b = m_rig.chains[m_spine].bones.back();
				m_chest_stance = m_guide.local[b];
				for (; m_rig.bones[b].parent >= 0; b = m_rig.bones[b].parent)
					m_chest_stance = m_guide.local[m_rig.bones[b].parent] * m_chest_stance;

				m_chest_stance.pos += lift;
			}

			// Rotations apply in the bone's own frame after the stance rotation. Positions are model-space offsets of root bones.
			for (int b = 0, bend = static_cast<int>(m_rig.bones.size()); b != bend; ++b)
			{
				auto& local = m_guide.local[b];
				local.rot = Normalise(local.rot * RotationFromVector(m_rot_offset[b]));
				local.pos += m_pos_offset[b];
			}
			m_guide.UpdateModel(m_rig);
		}

		// Add the motion of family 'f' at the current phase, scaled by 'weight', to the motion offsets
		void AddMotion(int f, float weight)
		{
			// A family with no weight adds nothing
			if (weight == 0)
				return;

			auto b = Bracket(m_gait.families[f], m_gait_speed);
			auto const& tracks = m_families[f].tracks;
			for (auto [cycle, frac] : { std::pair{ b.lo, 1.0f - b.t }, std::pair{ b.hi, b.t } })
			{
				// The bracketing cycles are the same cycle outside the family's speed range
				if (frac == 0)
					continue;

				for (auto const& track : tracks[cycle])
				{
					auto value = Evaluate(track.harmonics, m_phase) * (weight * frac);
					switch (track.channel)
					{
						case EMotionChannel::Rotation:
						{
							m_rot_offset[track.bone] += value;
							break;
						}
						case EMotionChannel::Position:
						{
							m_pos_offset[track.bone] += value;
							break;
						}
						default:
						{
							throw std::invalid_argument("Unknown motion channel");
						}
					}
				}
			}
			AddWave(f, weight);
		}

		// Add the body wave of family 'f' at the current phase, scaled by 'weight', to the rotation offsets. See the top of gait.h.
		void AddWave(int f, float weight)
		{
			// Each bone bends about the body's up axis (model +Z) in the family's stance, expressed in the bone's own frame
			auto const& wave = m_gait.families[f].wave;
			if (weight == 0 || wave.amplitude == 0)
				return;

			auto const& model = m_families[f].stance_model;
			for (auto const& bone : m_wave_bones)
			{
				auto amplitude = wave.amplitude * Lerp(1.0f, wave.growth, bone.s) * bone.length;
				auto angle = bone.sign * amplitude * std::sin(math::constants<float>::tau * (m_phase - bone.s / wave.wavelength));
				m_rot_offset[bone.bone] += Rotate(~model[bone.bone].rot, v4::ZAxis()) * (angle * weight);
			}
		}

		// How much the body swims, blended between the previous family (0 or 1) and the current family (0 or 1)
		float WaterWeight() const
		{
			auto water = [&](int f) { return m_gait.families[f].medium == EFamilyMedium::Water ? 1.0f : 0.0f; };
			return Lerp(water(m_prev_family), water(m_family), m_family_weight.Value());
		}

		// The end bone frame of a hanging limb: its frame in the guide pose, carried by the body. Legs hang from the pelvis and arms from the chest.
		// Hanging arms also swing with the walk (see 'ArmSwing').
		xform HangingFrame(LimbState const& limb) const
		{
			// Swing the guide frame about the limb's root joint
			auto const& bones = m_rig.chains[limb.chain].bones;
			auto guide_end = m_guide.model[bones.back()];
			if (m_rig.chains[limb.chain].role == EChainRole::Arm)
			{
				auto root = m_guide.model[bones.front()].pos;
				auto swing = quat(v4::XAxis(), ArmSwing(limb));
				guide_end = xform(root + Rotate(swing, guide_end.pos - root), Normalise(swing * guide_end.rot));
			}

			// A swimmer that leans moves each limb end towards its lowest side. The limbs on the low side reach out, where the water lifts them
			// furthest from the body, and the limbs on the high side fold in, so the limbs' buoyancy turns the body back upright. The chain solver
			// keeps an end that moves out of reach at full stretch.
			guide_end.pos += RightingOffset(limb);

			// Without a spine the body does not move relative to the guide
			if (m_spine < 0)
				return guide_end;

			auto leg = m_rig.chains[limb.chain].role == EChainRole::Leg;
			auto const& actual = leg ? m_targets[m_spine].base : m_targets[m_spine].frame;
			auto const& guide = leg ? m_guide_targets[m_spine].base : m_guide_targets[m_spine].frame;
			return actual * Invert(guide) * guide_end;
		}

		// The end bone frame (model space) that puts the hold frame of 'limb' on the grasp's frame. The grasp sets the whole orientation, so the hand
		// does not follow its usual goal's swing.
		xform GraspFrame(LimbState const& limb, Grasp const& grasp, xform const& world_to_model) const
		{
			// The hold frame is fixed on the end bone, so the bone sits at the grasp frame less the hold frame
			return world_to_model * grasp.frame * Invert(*limb.hold);
		}

		// The pelvis and chest frames of the spine after stooping by 's' in [0,1], from its 'pelvis' and 'chest' frames when upright. The pelvis sinks and
		// moves back, and the spine turns forward about it, so planted legs bend at the knees and the shoulders move down and forward.
		std::pair<xform, xform> Stooped(float s, xform const& pelvis, xform const& chest) const
		{
			// Turning about model +X by a positive angle moves an upright spine forward (-Y)
			auto shift = v4(0, StoopBack * s, -StoopDrop * s, 0) * m_leg_reach;
			auto pitch = quat(v4::XAxis(), StoopPitch * s);
			auto hips = quat(v4::XAxis(), StoopPelvisShare * StoopPitch * s);
			auto base = xform(pelvis.pos + shift, Normalise(hips * pelvis.rot));
			auto frame = xform(base.pos + Rotate(pitch, chest.pos - pelvis.pos), Normalise(pitch * chest.rot));
			return { base, frame };
		}

		// The stoop, in [0,1], that the grasping hands need from the spine's upright targets this step. Each hand needs the least stoop that brings its
		// grasp within 'StoopReach' of its arm's reach from the arm's root, or the stoop that brings it closest if none does, scaled by how strongly
		// the hand holds its grasp. The body stoops as far as the hand that needs most.
		float StoopNeeded(xform const& world_to_model) const
		{
			// The arm roots move with the chest, like hanging arms (see 'HangingFrame')
			if (m_spine < 0)
				return 0.0f;

			auto const& pelvis = m_targets[m_spine].base;
			auto const& chest = m_targets[m_spine].frame;
			auto chest_from_guide = Invert(m_guide_targets[m_spine].frame);
			auto need = 0.0f;
			for (auto const& reach : m_reaches)
			{
				// Measure how far beyond reach the grasp is at a stoop of 's'
				auto weight = reach.weight.Value();
				if (weight == 0)
					continue;

				auto const& limb = m_limbs[reach.limb];
				auto root = chest_from_guide * m_guide.model[m_rig.chains[limb.chain].bones.front()].pos;
				auto point = world_to_model * reach.grasp.frame.pos;
				auto excess = [&](float s)
				{
					// Carry the root with the stooped chest
					auto stooped = Stooped(s, pelvis, chest).second;
					return Length(stooped * root - point) - StoopReach * limb.reach;
				};
				if (excess(0.0f) <= 0)
					continue;

				// Step through the stoops evenly for the first within reach, keeping the closest in case none is
				auto lo = 0.0f, hi = 1.0f, best = 0.0f, best_excess = excess(0.0f);
				auto found = false;
				for (int k = 1; k <= StoopSamples && !found; ++k)
				{
					auto s = static_cast<float>(k) / StoopSamples;
					auto e = excess(s);
					found = e <= 0;
					if (found)
						hi = s;
					else
						lo = s;

					if (e < best_excess)
					{
						best = s;
						best_excess = e;
					}
				}

				// Narrow the step that comes within reach down to its least stoop
				if (found)
				{
					for (int k = 0; k != StoopBisections; ++k)
					{
						auto mid = 0.5f * (lo + hi);
						if (excess(mid) <= 0)
							hi = mid;
						else
							lo = mid;
					}
					best = hi;
				}
				need = std::max(need, weight * best);
			}
			return need;
		}

		// The model-space offset of a hanging limb's end towards the body's lowest side: up to 'RightingReach' of the limb's length as the body tilts
		// from its calm tilt to its rough tilt (see 'BodyState'), scaled by how much it swims. Zero when the body does not right itself.
		v4 RightingOffset(LimbState const& limb) const
		{
			// Scale the reach by the limb's own length so that every limb reaches in proportion to its size
			auto length = 0.0f;
			for (auto bone : m_rig.chains[limb.chain].bones)
				length += m_rig.bones[bone].length;

			return m_lean * (RightingReach * length * WaterWeight());
		}

		// The angle (radians, about model +X) by which a hanging arm swings: the cycles' arm swing times cos(2 pi (phase - touchdown)) of the
		// walking leg on the same side. A positive angle moves the hand backwards (+Y), so the arm is furthest back as that leg's foot lands
		// and swings forward as the leg swings back. Arms with no walking leg on their side do not swing.
		float ArmSwing(LimbState const& arm) const
		{
			// Follow the most supporting leg on the arm's side
			auto side = arm.stance_contact.x < 0;
			LimbState const* leg = nullptr;
			for (auto const& limb : m_limbs)
			{
				if (m_rig.chains[limb.chain].role != EChainRole::Leg || (limb.stance_contact.x < 0) != side || limb.support == 0)
					continue;
				if (leg == nullptr || limb.support > leg->support)
					leg = &limb;
			}
			if (leg == nullptr)
				return 0.0f;

			// The swing grows with speed, like the guide's motion
			return WalkAmplitude(&GaitCycle::arm_swing) * leg->support * std::cos(math::constants<float>::tau * (m_phase - leg->footfall.touchdown));
		}

		// The distance from the model origin at which turning on the spot moves the feet: the mean horizontal distance of the stance
		// contacts, weighted by how much each limb supports the body
		float TurnRadius() const
		{
			// Hanging limbs do not need to keep up with turning
			auto radius = 0.0f;
			auto support = 0.0f;
			for (auto const& limb : m_limbs)
			{
				radius += limb.support * Sqrt(Sqr(limb.stance_contact.x) + Sqr(limb.stance_contact.y));
				support += limb.support;
			}
			return support > 0 ? radius / support : 0.0f;
		}

		// The world-space contact point of a foot frame
		v4 ContactOf(LimbState const& limb, xform const& foot) const
		{
			return foot * m_rig.contacts[limb.contact].offset;
		}

		// Query the ground along every ray in 'm_probe_rays' in one call. The answers stay valid until the next query.
		std::span<GroundHit const> ProbeGround(IGround const& ground)
		{
			// An empty query does not reach the ground at all
			m_probe_hits.resize(m_probe_rays.size());
			if (!m_probe_rays.empty())
				ground.Probe(m_probe_rays, m_probe_hits);

			return m_probe_hits;
		}

		// The ray that looks for the ground beneath 'point' for a body whose up direction is 'up'. It starts 'reach' above the point and
		// searches as far below it, so that ground that rises or falls by up to 'reach' is found.
		static GroundRay RayBeneath(v4 point, v4 up, float reach)
		{
			return GroundRay{ .origin = point + up * reach, .direction = -up, .length = 2.0f * reach };
		}

		// The end bone frame that puts the limb's contact on the ground at 'hit', with the sole flat on the ground and turned like the stance's
		// orientation relative to the body. A ray that found no ground leaves the foot reaching to the end of the ray.
		xform FootOnGround(LimbState const& limb, GroundRay const& ray, GroundHit const& hit, quat const& body_rot) const
		{
			// Turn the stance orientation by the shortest arc that lays the sole on the ground, which keeps the stance's heading
			auto const& contact = m_rig.contacts[limb.contact];
			auto point = hit.hit ? hit.point : ray.origin + ray.direction * ray.length;
			auto normal = hit.hit ? hit.normal : -ray.direction;
			auto stance = body_rot * limb.stance_rot;
			auto rot = Normalise(quat(Rotate(stance, limb.sole_up), normal) * stance);
			return xform(point - Rotate(rot, contact.offset.w0()), rot);
		}

		// Set the limb's digit chains, sole normal and hold frame from the rig's rest pose
		void FindSole(LimbState& limb) const
		{
			// Gather the contacts in the end bone's space. Digit chains hang directly from the end bone.
			auto end = m_rig.chains[limb.chain].bones.back();
			auto to_end = Invert(m_rig.rest_model[end]);
			std::vector<v4> points = { m_rig.contacts[limb.contact].offset };
			for (int c = 0, cend = static_cast<int>(m_rig.chains.size()); c != cend; ++c)
			{
				auto const& chain = m_rig.chains[c];
				if (chain.role != EChainRole::Digit || m_rig.bones[chain.bones.front()].parent != end)
					continue;

				limb.digits.push_back(c);
				if (!m_gait.fist.empty() && m_rig.chains[limb.chain].role == EChainRole::Arm)
				{
					// Gait validation ensures each finger and thumb bone has exactly one frame.
					for (auto b : chain.bones)
						limb.fist.emplace_back(b, std::ranges::find(m_gait.fist, m_rig.bones[b].name, &FistBone::bone)->local);
				}

				if (auto tip = DigitContact(c); tip >= 0)
					points.push_back(to_end * m_rig.rest_model[chain.bones.back()] * m_rig.contacts[tip].offset);
			}
			limb.sole_up = SoleNormal(limb, points);

			// A hand holds things at the first attachment on its end bone. A limb without one cannot hold.
			if (auto attachment = std::ranges::find(m_rig.attachments, end, &Attachment::bone); attachment != m_rig.attachments.end())
				limb.hold = attachment->offset;

			if (!limb.hold)
				return;

			// The thumb is the digit that points most along the hold frame's +Z (the held bar), provided it points more along the bar than along the
			// fingers (the frame's Y). Fingers lie across the bar, so they never qualify.
			auto along = Rotate(limb.hold->rot, v4::ZAxis());
			auto across = Rotate(limb.hold->rot, v4::YAxis());
			auto best = 0.0f;
			for (auto c : limb.digits)
			{
				auto dir = Rotate((to_end * m_rig.rest_model[m_rig.chains[c].bones.front()]).rot, v4::YAxis());
				if (auto d = Dot(dir, along); d > best && d > std::abs(Dot(dir, across)))
				{
					best = d;
					limb.thumb = c;
				}
			}

			// The skin depth is how far the hold frame's origin, which is on the palm's skin, lies on the palm side of the base of the finger nearest it
			auto grip = limb.hold->pos;
			auto palm = Rotate(limb.hold->rot, v4::XAxis());
			auto nearest = std::numeric_limits<float>::max();
			for (auto c : limb.digits)
			{
				if (c == limb.thumb)
					continue;

				auto base = to_end * m_rig.rest_model[m_rig.chains[c].bones.front()].pos;
				if (auto d = LengthSq(base - grip); d < nearest)
				{
					nearest = d;
					limb.skin = std::max(Dot(grip - base, palm), 0.0f);
				}
			}
		}

		// The unit normal of the sole of 'limb' in the end bone's space, pointing away from the ground. The sole is the plane through 'points', which
		// are the limb's contact and the contacts at the tips of its digits. Fewer than three points, or points in a line, use the contact's normal instead.
		v4 SoleNormal(LimbState const& limb, std::span<v4 const> points) const
		{
			// Fit a plane by least squares. Its normal is the direction in which the points spread least: the cross product of the two
			// directions in which they spread most, taken from whichever pair of axes gives the best conditioned answer.
			auto centre = v4::Zero();
			for (auto p : points)
				centre += p.w0();

			centre /= static_cast<float>(points.size());
			auto xx = 0.0f, xy = 0.0f, xz = 0.0f, yy = 0.0f, yz = 0.0f, zz = 0.0f;
			for (auto p : points)
			{
				// Accumulate the spread about the centre
				auto r = p.w0() - centre;
				xx += r.x * r.x; xy += r.x * r.y; xz += r.x * r.z;
				yy += r.y * r.y; yz += r.y * r.z; zz += r.z * r.z;
			}
			auto det_x = yy * zz - yz * yz;
			auto det_y = xx * zz - xz * xz;
			auto det_z = xx * yy - xy * xy;
			auto det_max = std::max({ det_x, det_y, det_z });
			if (points.size() < 3 || det_max <= 1e-6f * Sqr(xx + yy + zz))
			{
				// The contact's normal points out of the skin, towards the ground
				return -m_rig.contacts[limb.contact].normal;
			}
			auto normal =
				det_max == det_x ? v4(det_x, xz * yz - xy * zz, xy * yz - xz * yy, 0) :
				det_max == det_y ? v4(xz * yz - xy * zz, det_y, xy * xz - yz * xx, 0) :
				v4(xy * yz - xz * yy, xy * xz - yz * xx, det_z, 0);

			// The end bone is above its sole, so the normal points from the plane towards the bone's origin
			normal = Normalise(normal);
			return Dot(normal, centre) > 0 ? -normal : normal;
		}

		// The contact on the last bone of digit chain 'c', or -1 if it has none
		int DigitContact(int c) const
		{
			// The first contact found on the bone is used
			auto tip = m_rig.chains[c].bones.back();
			for (int k = 0, kend = static_cast<int>(m_rig.contacts.size()); k != kend; ++k)
			{
				if (m_rig.contacts[k].bone == tip)
					return k;
			}
			return -1;
		}

		// Find the foot frame beneath each stance contact for a body at 'model_to_world', and the mean normal of the ground found there
		void FindNeutralFeet(xform const& model_to_world, IGround const& ground)
		{
			// One query covers every limb
			m_probe_rays.clear();
			for (auto const& limb : m_limbs)
				m_probe_rays.push_back(RayBeneath(model_to_world * limb.stance_contact, m_up, limb.reach));

			auto hits = ProbeGround(ground);
			auto normal = v4::Zero();
			for (int i = 0, iend = static_cast<int>(m_limbs.size()); i != iend; ++i)
			{
				// Rays that find no ground say nothing about its slope
				m_neutral[i] = FootOnGround(m_limbs[i], m_probe_rays[i], hits[i], model_to_world.rot);
				if (hits[i].hit)
					normal += hits[i].normal;
			}

			// When no foot finds ground, the last measured slope is the best evidence of it. The body's up is not: an upright body would make any slope look level.
			if (LengthSq(normal) != 0)
				m_ground_up = Normalise(normal);
		}

		// True if family 'f' can be used on the ground beneath the feet. A family that is not the current one needs ground that is less steep
		// by 'SlopeMargin'. Families with a slope limit cannot be used without gravity.
		bool AllowsGround(int f, v4 gravity) const
		{
			// A family without a slope limit can be used anywhere
			auto const& family = m_gait.families[f];
			if (family.max_slope >= math::constants<float>::tau_by_2)
				return true;
			if (LengthSq(gravity) == 0)
				return false;

			auto limit = family.max_slope - (f == m_family ? 0.0f : SlopeMargin);
			return Dot(m_ground_up, -Normalise(gravity)) >= std::cos(limit);
		}

		// Change to the requested family if the ground allows it, otherwise to the first family in the gait that it allows. If the ground allows
		// no family, the current one is kept.
		void ChooseFamily(v4 gravity)
		{
			// Prefer the request, then the gait's order
			m_request_pending = false;
			auto f = m_requested;
			for (int i = 0, iend = static_cast<int>(m_families.size()); i != iend && !AllowsGround(f, gravity); ++i)
			{
				// Try each family in order until the ground allows one
				f = i;
			}
			if (f == m_family || !AllowsGround(f, gravity))
				return;

			// Feet find their new neutral positions from the new stance, and step to them as the limbs' support changes
			m_prev_family = m_family;
			m_family = f;
			m_family_weight = Fade(0.0f);
			m_family_weight.Start(1.0f, m_request_blend_s);
			UseStance(m_family);
		}

		// The distance along the surface from limb 'i's neutral contact to its foot's contact
		float FootDrift(int i) const
		{
			// Only the distance along the surface matters; the neutral frame is already on the ground
			auto const& limb = m_limbs[i];
			auto offset = ContactOf(limb, limb.foot) - ContactOf(limb, m_neutral[i]);
			offset -= m_up * Dot(offset, m_up);
			return Length(offset);
		}

		// The angle (radians, in [0, pi]) by which limb 'i's foot is turned about the body's up axis away from its neutral orientation
		float FootTwist(int i) const
		{
			// Take the part of the foot's rotation, relative to its neutral frame, that turns about up
			auto rel = m_limbs[i].foot.rot * ~m_neutral[i].rot;
			auto s = rel.x * m_up.x + rel.y * m_up.y + rel.z * m_up.z;
			return std::abs(2.0f * std::atan2(rel.w < 0 ? -s : s, std::abs(rel.w)));
		}

		// True if limb 'i' is planted further than the settle distance from its neutral position, or turned further than the settle angle
		bool IsDisplaced(int i) const
		{
			// The settle distance scales with the slowest cycle so that small and large bodies settle alike
			auto settle = SettleFraction * m_gait.families[m_family].cycles.front().stride;
			return FootDrift(i) > settle || FootTwist(i) > SettleTwist;
		}

		// True if planted limb 'i' has drifted or turned so far from its neutral frame that it must step now rather than wait for its swing.
		// This happens when the body turns or speeds up faster than the stepping can follow.
		bool IsStrained(int i) const
		{
			// The drift limit scales with the current stride, because a planted foot normally drifts by up to half a stride before it lifts
			auto const& family = m_gait.families[m_family];
			auto stride = Stride(family, std::max(m_gait_speed, family.cycles.front().speed));
			return FootDrift(i) > StrainFraction * stride || FootTwist(i) > StrainTwist;
		}

		// True if limb 'i' can lift without leaving too little support: no more than 'MaxEarlySwingFraction' of the supporting limbs may swing at once
		bool CanLiftEarly(int i) const
		{
			// Count the limbs carrying weight, and those of them already in the air
			auto supporting = 0;
			auto swinging = 0;
			for (int k = 0, kend = static_cast<int>(m_limbs.size()); k != kend; ++k)
			{
				if (m_limbs[k].support == 0)
					continue;

				supporting += 1;
				swinging += m_limbs[k].state != EFootState::Stance ? 1 : 0;
			}
			return m_limbs[i].support != 0 && swinging + 1 <= static_cast<int>(MaxEarlySwingFraction * supporting);
		}

		// True if a standing body must keep stepping: a supporting foot is swinging or is away from its neutral position
		bool NeedsSettling() const
		{
			for (int i = 0, iend = static_cast<int>(m_limbs.size()); i != iend; ++i)
			{
				if (m_limbs[i].support != 0 && (m_limbs[i].state != EFootState::Stance || IsDisplaced(i)))
					return true;
			}
			return false;
		}

		// The body's model-to-world transform after 't' seconds, assuming constant velocity
		static xform PredictBody(BodyState const& body, float t)
		{
			// Rotate about the angular velocity's axis, if there is any rotation
			auto rot = body.model_to_world.rot;
			auto angle = Length(body.angular_velocity) * t;
			if (angle > tiny<float>)
				rot = Normalise(quat(Normalise(body.angular_velocity), angle) * rot);

			return xform(body.model_to_world.pos + body.velocity * t, rot);
		}

		// Advance limb 'i' through its stance and swing. A swinging foot that still needs a landing adds its query to 'm_probe_rays'.
		void AdvanceLimb(int i, BodyState const& body, bool airborne, bool moving, float cadence, float dphase)
		{
			// An airborne body spreads its feet out from its sides, arms forwards and legs backwards, which steadies a falling body. On regaining
			// support, the feet swing down to the ground.
			auto& limb = m_limbs[i];
			auto duty = limb.footfall.duty;
			if (airborne)
			{
				limb.state = EFootState::Air;
				limb.foot = body.model_to_world * BlendFrame(m_families[m_family].stance_model[m_rig.chains[limb.chain].bones.back()], FallFrame(limb), m_fall);
				return;
			}
			if (limb.state == EFootState::Air)
				StartSwing(limb, 1.0f - duty);

			// A limb that carries no weight does not step. Its foot follows the ground beneath its stance contact, ready to take weight.
			if (limb.support == 0)
			{
				limb.state = EFootState::Stance;
				limb.foot = m_neutral[i];
				return;
			}

			// A planted foot lifts once the cycle reaches its swing, if the body is moving or the foot is out of place. A swing that would be
			// too short to look like a step waits for the next cycle.
			auto local = Frac(m_phase - limb.footfall.touchdown);
			constexpr float min_swing_window = 0.05f;
			if (limb.state == EFootState::Stance && local >= duty && 1.0f - local > min_swing_window && (moving || IsDisplaced(i)))
				StartSwing(limb, 1.0f - local);

			// A planted foot that the body has dragged or turned too far steps now, out of turn, so that the limb does not twist under the body.
			// The early swing lasts as long as a normal swing, and only while enough other feet stay planted.
			if (limb.state == EFootState::Stance && local < duty && IsStrained(i) && CanLiftEarly(i))
				StartSwing(limb, 1.0f - duty);

			if (limb.state != EFootState::Swing)
				return;

			// Aim the landing at the neutral position at the middle of the next stance, so that the foot passes beneath the body. The landing
			// is fixed late in the swing so that the foot settles onto a steady point.
			limb.swing = std::min(limb.swing + dphase / limb.swing_window, 1.0f);
			constexpr float land_freeze = 0.7f;
			if (limb.swing < land_freeze)
			{
				auto to_landing = cadence > 0 ? (1.0f - limb.swing) * limb.swing_window / cadence : 0.0f;
				auto half_stance = moving && cadence > 0 ? 0.5f * duty / cadence : 0.0f;
				auto predicted = PredictBody(body, to_landing + half_stance);
				m_landings.push_back(Landing{ .limb = i, .body_rot = predicted.rot });
				m_probe_rays.push_back(RayBeneath(predicted * limb.stance_contact, Rotate(predicted.rot, v4::ZAxis()), limb.reach));
			}
		}

		// The model-space end bone frame of a limb spread out for falling: reaching out from its root joint, sideways and slightly upwards,
		// arms angled forwards and legs backwards, in the stance's orientation
		xform FallFrame(LimbState const& limb) const
		{
			// Model space faces -Y. The side comes from the limb's root joint, so left and right limbs spread apart.
			auto const& model = m_families[m_family].stance_model;
			auto const& chain = m_rig.chains[limb.chain];
			auto root = model[chain.bones.front()].pos;
			auto side = root.x < 0 ? -1.0f : 1.0f;
			auto fore = m_rig.chains[limb.chain].role == EChainRole::Leg ? 1.0f : -1.0f;
			auto direction = Normalise(v4(side, 0.6f * fore, 0.2f, 0));

			// Keep a little bend in the limb, and place the end bone so that its contact is at the reach point
			auto rot = model[chain.bones.back()].rot;
			auto contact = root + direction * (0.9f * limb.reach);
			return xform(contact - Rotate(rot, m_rig.contacts[limb.contact].offset.w0()), rot);
		}

		// The length of chain 'c' in the rest pose: the sum of its bone lengths, ending at 'tip' (model space)
		float ChainLength(int c, v4 tip) const
		{
			// Each bone's length is the distance to the next joint
			auto const& bones = m_rig.chains[c].bones;
			auto length = 0.0f;
			for (int k = 0, kend = static_cast<int>(bones.size()); k != kend; ++k)
			{
				auto next = k + 1 != kend ? m_rig.rest_model[bones[k + 1]].pos : tip;
				length += Length(next - m_rig.rest_model[bones[k]].pos);
			}
			return length;
		}

		// The fraction of the way from lift-off to landing that a swinging foot has moved at swing progress 's'. It starts and ends at rest.
		static float SwingEase(float s)
		{
			return s * s * (3.0f - 2.0f * s);
		}

		// Move a swinging foot from lift-off towards its landing, raised by up to 'lift' and moved out by up to 'out', touching down at the end
		// of the swing. Sets how freely the foot turns with its limb from how high it is raised.
		static void MoveSwingingFoot(LimbState& limb, v4 lift, v4 out)
		{
			// Only swinging feet move
			limb.free = 0.0f;
			if (limb.state != EFootState::Swing)
				return;

			if (limb.swing >= 1.0f)
			{
				limb.foot = limb.land;
				limb.state = EFootState::Stance;
				return;
			}

			// Move smoothly from lift-off to landing, raised by an arc that is flat at both ends, and bowed outwards by a broader arc so that the
			// foot moves out as it lifts and back in as it lands
			auto s = limb.swing;
			auto ease = SwingEase(s);
			auto arc = 64.0f * Cube(s * (1.0f - s));
			auto bow = 16.0f * Sqr(s * (1.0f - s));
			limb.foot = xform(limb.lift.pos + (limb.land.pos - limb.lift.pos) * ease + lift * arc + out * bow, Slerp(limb.lift.rot, limb.land.rot, ease));

			// The foot only needs to match the ground near it
			auto h = Clamp(arc / FreeFootHeight, 0.0f, 1.0f);
			limb.free = h * h * (3.0f - 2.0f * h);
		}

		// Lift a foot from where it is, for a swing lasting 'window' of the step cycle
		static void StartSwing(LimbState& limb, float window)
		{
			limb.state = EFootState::Swing;
			limb.swing = 0.0f;
			limb.swing_window = window;
			limb.lift = limb.foot;
			limb.land = limb.foot;
		}

		// Turn the end bone of each raised foot from its goal orientation towards the stance's bend at the ankle or wrist, by how freely the foot
		// turns with its limb. The end bone keeps its position, so the limb's pose does not change.
		void TurnRaisedFeet()
		{
			// The end bone's descendants, such as digits, are updated once the pose is finished (see 'm_finish_refresh')
			for (auto const& limb : m_limbs)
			{
				if (limb.free == 0)
					continue;

				auto const& bones = m_rig.chains[limb.chain].bones;
				auto const& end = m_pose.model[bones.back()];
				auto bent = m_pose.model[bones[1]].rot * limb.stance_bend;
				m_pose.SetModel(m_rig, bones.back(), xform(end.pos, Normalise(Slerp(end.rot, bent, limb.free * limb.support))));
			}
		}

		// Lay the digits of each planted foot or hand on its sole's plane, by how firmly the foot is planted. Each digit bone turns to lie
		// parallel to the plane, then the whole digit hinges at its base so that its tip contact touches the plane. Raised feet keep the guide's digits.
		void PlantDigits()
		{
			// Digit bones are posed from their parents' current frames. Their descendants are updated once the pose is finished (see 'm_finish_refresh').
			for (auto const& limb : m_limbs)
			{
				// A foot is planted by how much it carries the limb and how close it is to the ground
				auto planted = limb.support * (1.0f - limb.free);
				if (planted == 0 || limb.digits.empty())
					continue;

				auto const& end = m_pose.model[m_rig.chains[limb.chain].bones.back()];
				auto up = Rotate(end.rot, limb.sole_up);
				auto sole = end * m_rig.contacts[limb.contact].offset;
				for (auto c : limb.digits)
				{
					// Turn each bone by the shortest arc that removes the part of its direction across the plane
					auto const& bones = m_rig.chains[c].bones;
					for (auto b : bones)
					{
						auto frame = m_pose.model[m_rig.bones[b].parent] * m_pose.local[b];
						auto dir = Rotate(frame.rot, v4::YAxis());
						auto flat = dir - up * Dot(dir, up);
						auto turn = LengthSq(flat) > tiny<float> ? Slerp(Identity<quat>(), quat(dir, Normalise(flat)), planted) : Identity<quat>();
						m_pose.SetModel(m_rig, b, xform(frame.pos, Normalise(turn * frame.rot)));
					}

					// Hinge the digit at its base so that its tip contact is on the plane, keeping the tip's direction across the plane.
					// A base too high above the plane for the tip to reach it is left as it is.
					auto contact = DigitContact(c);
					if (contact < 0)
						continue;

					auto const& base = m_pose.model[bones.front()];
					auto to_tip = m_pose.model[bones.back()] * m_rig.contacts[contact].offset - base.pos;
					auto height = Dot(base.pos - sole, up);
					auto across = to_tip - up * Dot(to_tip, up);
					auto reach_sq = LengthSq(to_tip) - Sqr(height);
					if (reach_sq <= 0 || LengthSq(across) <= tiny<float>)
						continue;

					auto target = Normalise(across) * Sqrt(reach_sq) - up * height;
					auto hinge = Slerp(Identity<quat>(), quat(to_tip, target), planted);
					m_pose.SetModel(m_rig, bones.front(), xform(base.pos, Normalise(hinge * base.rot)));
				}
			}
		}

		// The model-space line through the spine, from the head of its first bone to the tip of its last bone, for the bone transforms 'model'.
		// The rig must have a spine.
		std::pair<v4, v4> SpineSegment(std::vector<xform> const& model) const
		{
			// The spine chain's bones run from the pelvis to the chest
			auto const& bones = m_rig.chains[m_spine].bones;
			return { model[bones.front()].pos, model[bones.back()] * v4(0, m_rig.bones[bones.back()].length, 0, 1) };
		}

		// The distance from point 'p' to the line segment from 'a' to 'b'
		static float DistanceToSegment(v4 p, v4 a, v4 b)
		{
			// Project onto the line and clamp to the segment's ends
			auto ab = b - a;
			auto len_sq = LengthSq(ab);
			auto t = len_sq > tiny<float> ? Clamp(Dot(p - a, ab) / len_sq, 0.0f, 1.0f) : 0.0f;
			return Length(p - (a + ab * t));
		}

		// Turn the elbow of each grasping arm about the line from its shoulder to its wrist, so that the elbow flares out from the body and stays
		// outside the torso (see 'm_torso_radius'). The hand keeps its frame, so only the upper and lower arm move. By how strongly each hand holds
		// its grasp.
		void ClearElbows()
		{
			// A rig without a spine has no torso to keep the elbows out of
			if (m_spine < 0 || m_torso_radius <= 0)
				return;

			auto [a, b] = SpineSegment(m_pose.model);
			for (auto const& reach : m_reaches)
			{
				// The elbow can be anywhere on the circle around the shoulder-to-wrist line that keeps both bones' lengths. A straight arm has no choice.
				auto weight = reach.weight.Value();
				if (weight == 0)
					continue;

				auto const& chain = m_rig.chains[m_limbs[reach.limb].chain];
				auto root = m_pose.model[chain.bones[0]].pos;
				auto mid = m_pose.model[chain.bones[1]].pos;
				auto end = m_pose.model[chain.bones[2]];
				auto dir = Normalise(end.pos - root, v4::Zero());
				auto centre = root + dir * Dot(mid - root, dir);
				auto radius = Length(mid - centre);
				if (radius < 1e-4f || LengthSq(dir) == 0)
					continue;

				// The preferred elbow is the solved one pushed outward, away from the body's midline (the model's X = 0 plane) on the arm's side
				auto bend = (mid - centre) / radius;
				auto side = root.x > 0 ? 1.0f : root.x < 0 ? -1.0f : 0.0f;
				auto flared = bend + v4(side * ElbowFlare * weight, 0, 0, 0);
				flared = Normalise(flared - dir * Dot(flared, dir), bend);

				// Search around the circle, alternating either way from the preferred elbow, for the nearest elbow outside the torso. Keep the elbow
				// with the most clearance in case none is outside.
				auto best = flared;
				auto best_clearance = -std::numeric_limits<float>::max();
				for (int k = 0; k <= 2 * ElbowSteps; ++k)
				{
					auto angle = ElbowStep * static_cast<float>((k + 1) / 2) * (k % 2 == 0 ? 1.0f : -1.0f);
					auto candidate = Rotate(quat(dir, angle), flared);
					auto clearance = DistanceToSegment(centre + candidate * radius, a, b) - m_torso_radius;
					if (clearance >= 0)
					{
						best = candidate;
						break;
					}
					if (clearance > best_clearance)
					{
						best = candidate;
						best_clearance = clearance;
					}
				}

				// Re-solve the arm with the chosen elbow, faded in with the grasp. The hand's frame is unchanged, so its digits need no update here.
				auto pole = Normalise(Lerp(bend, best, weight), best);
				SolveLimb(m_rig, chain, m_pose, end, pole);
			}
		}

		// Curl the digits of each hand whose grasp has a wrap radius around a bar of that radius, by how strongly the hand holds its grasp (see 'WrapHand'),
		// so the fingers and the thumb close on the bar from either side.
		void CurlDigits()
		{
			// Digit bones are posed from their parents' current frames. Their descendants are updated once the pose is finished (see 'm_finish_refresh').
			for (auto const& reach : m_reaches)
			{
				auto weight = reach.weight.Value();
				auto const& limb = m_limbs[reach.limb];
				if (weight == 0 || reach.grasp.wrap <= 0 || limb.digits.empty())
					continue;

				WrapHand(limb, reach.grasp.wrap, weight);
			}
		}

		// Close the digits of 'limb', which has a hold frame, around a bar of radius 'wrap' (metres, > 0) by the fraction 'weight' in [0, 1]. The bar
		// lies against the palm at the posed hold frame's origin, along the frame's +Z. Each digit bone in turn, from the base, curls (see 'CurlHand')
		// until its tip is the limb's skin depth from the bar's surface, or as near to that as it can get.
		void WrapHand(LimbState const& limb, float wrap, float weight)
		{
			// The bar follows the posed hand, so the digits close on it even when the arm cannot quite reach where the hand should be
			auto const& end = m_pose.model[m_rig.chains[limb.chain].bones.back()];
			auto hold = end * *limb.hold;
			auto palm = Rotate(hold.rot, v4::XAxis());
			auto along = Rotate(hold.rot, v4::ZAxis());
			auto centre = hold.pos + palm * wrap;
			auto touch = wrap + limb.skin;
			CurlHand(limb, palm, weight, [&](int b, xform const& frame, v4 axis)
			{
				// Turn the bone by the least angle that brings its tip onto the bar's skin surface, or the angle that brings it nearest
				auto tip = Rotate(frame.rot, v4(0, m_rig.bones[b].length, 0, 0));
				auto gap = [&](float angle)
				{
					// The tip's distance from the bar's axis line, less the touching distance
					auto p = frame.pos + Rotate(quat(axis, angle), tip) - centre;
					return Length(p - along * Dot(p, along)) - touch;
				};
				return CurlToTouch(gap) * weight;
			});
		}

		// Curl the digits of 'limb' towards 'palm', the model-space unit normal out of its palm. Each finger turns towards the palm about the axis across
		// it, so it curls in one plane; a finger that already points into the palm stays as it is. The thumb (see 'LimbState::thumb') first swings out
		// of the palm by the fraction 'oppose' of the angle between it and the palm normal, then curls about the fingers' mean axis in the opposite
		// sense, so it closes towards the fingers from the other side. 'angle(bone, frame, axis)' is the angle by which a digit bone, whose model frame
		// before turning is 'frame', turns about the unit 'axis'. Bones turn in order from the base, each from its parent's current frame.
		template <typename Angle>
		void CurlHand(LimbState const& limb, v4 palm, float oppose, Angle angle)
		{
			// Turn each bone of a digit about 'axis', from the base
			auto curl = [&](int chain, v4 axis)
			{
				for (auto b : m_rig.chains[chain].bones)
				{
					// Each bone turns from its parent's current frame
					auto frame = m_pose.model[m_rig.bones[b].parent] * m_pose.local[b];
					m_pose.SetModel(m_rig, b, xform(frame.pos, Normalise(quat(axis, angle(b, frame, axis)) * frame.rot)));
				}
			};

			// The axis across a digit's base bone, perpendicular to the palm normal, or none if the digit points along the normal
			auto across = [&](int chain) -> std::optional<v4>
			{
				// Bones point along their local +Y
				auto first = m_rig.chains[chain].bones.front();
				auto frame = m_pose.model[m_rig.bones[first].parent] * m_pose.local[first];
				auto axis = Cross(Rotate(frame.rot, v4::YAxis()), palm);
				if (LengthSq(axis) < 1e-6f)
					return std::nullopt;

				return Normalise(axis);
			};

			// Curl the fingers, collecting their axes for the thumb
			auto fingers = v4::Zero();
			for (auto c : limb.digits)
			{
				// The thumb follows the fingers
				if (c == limb.thumb)
					continue;
				if (auto axis = across(c))
				{
					fingers += *axis;
					curl(c, *axis);
				}
			}
			if (limb.thumb < 0 || LengthSq(fingers) < 1e-6f)
				return;

			// Swing the thumb's base out of the palm, so the thumb stands across the held bar on the heel side of the hand rather than lying along it
			auto first = m_rig.chains[limb.thumb].bones.front();
			auto frame = m_pose.model[m_rig.bones[first].parent] * m_pose.local[first];
			auto dir = Rotate(frame.rot, v4::YAxis());
			if (auto axis = Cross(dir, palm); LengthSq(axis) >= 1e-6f)
			{
				auto opposition = std::atan2(Length(axis), Dot(dir, palm)) * oppose;
				m_pose.SetModel(m_rig, first, xform(frame.pos, Normalise(quat(Normalise(axis), opposition) * frame.rot)));
			}

			// Curl the thumb against the fingers' sense, so it wraps over the bar towards them
			curl(limb.thumb, -Normalise(fingers));
		}

		// The least angle in [0, 'MaxCurl'] at which 'gap' (the distance beyond touching, as a function of the curl angle) is not positive, or the angle
		// at which it is smallest if it is positive throughout. A digit already touching does not curl.
		template <typename Gap>
		static float CurlToTouch(Gap gap)
		{
			// Step through the range for the first touching angle, keeping the nearest in case none touches
			constexpr int Samples = 16;
			constexpr int Bisections = 10;
			if (gap(0.0f) <= 0)
				return 0.0f;

			auto best = 0.0f;
			auto best_gap = gap(0.0f);
			for (int k = 1; k <= Samples; ++k)
			{
				auto a = MaxCurl * k / Samples;
				auto g = gap(a);
				if (g <= 0)
				{
					// Narrow the step that crosses the surface down to the touching angle
					auto lo = MaxCurl * (k - 1) / Samples;
					auto hi = a;
					for (int i = 0; i != Bisections; ++i)
					{
						auto mid = 0.5f * (lo + hi);
						(gap(mid) <= 0 ? hi : lo) = mid;
					}
					return hi;
				}
				if (g < best_gap)
				{
					best = a;
					best_gap = g;
				}
			}
			return best;
		}

		// The point on the ground beneath a limb's contact, ignoring the swing's arc
		v4 GroundUnder(LimbState const& limb) const
		{
			switch (limb.state)
			{
				case EFootState::Stance:
				case EFootState::Air:
				{
					return ContactOf(limb, limb.foot);
				}
				case EFootState::Swing:
				{
					auto ease = SwingEase(limb.swing);
					return ContactOf(limb, limb.lift) + (ContactOf(limb, limb.land) - ContactOf(limb, limb.lift)) * ease;
				}
				default:
				{
					throw std::invalid_argument("Unknown foot state");
				}
			}
		}

		// Raise or lower the guide's pelvis and chest by the height of the ground under the hind and fore feet, pitching the body between them,
		// shift them sideways over the walking limbs, and turn them about the up axis with the walking limbs and into turns
		void StepSpine(float dt, xform const& world_to_model)
		{
			// Hind feet are legs and fore feet are arms. With only one group, the body moves without pitching.
			if (m_spine < 0)
				return;

			float height[2] = {};
			int count[2] = {};
			auto arm_support = 0.0f;
			for (auto const& limb : m_limbs)
			{
				if (limb.state == EFootState::Air)
					continue;

				auto i = m_rig.chains[limb.chain].role == EChainRole::Leg ? 0 : 1;
				height[i] += (world_to_model * limb.ground).z;
				count[i] += 1;
				arm_support += i == 1 ? limb.support : 0.0f;
			}

			// Hanging arms do not set the height of the chest, so the fore height moves from the hind height to the arms' height as they
			// take weight
			auto hind = count[0] != 0 ? height[0] / count[0] : count[1] != 0 ? height[1] / count[1] : 0.0f;
			auto fore = count[1] != 0 ? hind + (height[1] / count[1] - hind) * (count[0] != 0 ? arm_support / count[1] : 1.0f) : hind;

			// A swimming body floats, so the ground beneath it does not move it
			auto dry = 1.0f - WaterWeight();
			hind *= dry;
			fore *= dry;

			// Follow the ground heights smoothly so that steps on uneven ground do not jolt the body. The guide's own motion is not smoothed.
			m_terrain.Retarget(xform(v4(hind, fore, 0, 1), Identity<quat>()), BodyResponse);
			m_terrain.Step(dt);
			hind = m_terrain.Frame().pos.x;
			fore = m_terrain.Frame().pos.y;

			// Each end moves by its own height, and both turn by the pitch of the line between them
			auto const& pelvis0 = m_guide_targets[m_spine].base;
			auto const& chest0 = m_guide_targets[m_spine].frame;
			auto span = chest0.pos - pelvis0.pos;
			auto pitch = quat(Normalise(span), Normalise(span + v4::ZAxis() * (fore - hind)));

			// Each end also turns about the up axis by its girdle's sway, and the chest leads into a turn while the pelvis trails. The ends
			// turn about their own positions, so the spine bends between them without moving its ends.
			auto [pelvis_yaw, chest_yaw] = GirdleSway();
			auto [pelvis_shift, chest_shift] = WeightShift();
			auto lead = Clamp(m_turn_rate * SpineLeadTime, -MaxSpineLead, MaxSpineLead);
			auto pelvis_turn = quat(v4::ZAxis(), pelvis_yaw - lead);
			auto chest_turn = quat(v4::ZAxis(), chest_yaw + lead);
			m_targets[m_spine].base = xform(pelvis0.pos + v4(pelvis_shift, 0, hind, 0), Normalise(pelvis_turn * pitch * pelvis0.rot));
			m_targets[m_spine].frame = xform(chest0.pos + v4(chest_shift, 0, fore, 0), Normalise(chest_turn * pitch * chest0.rot));

			// Breathing turns the chest bone about its head so that its tip moves out from the front of the body, which faces along the spine
			// turned a quarter turn forward about model +X. The chest's head stays in place, so the rib cage swells rather than the belly.
			auto breath = m_breath.chest * Inhale();
			if (breath != 0)
			{
				auto& chest = m_targets[m_spine].frame;
				auto front = Normalise(Cross(v4::XAxis(), span));
				auto tip = Rotate(chest.rot, v4::YAxis()) * m_rig.bones[m_rig.chains[m_spine].bones.back()].length;
				auto swell = quat(Normalise(tip), Normalise(tip + front * breath));
				chest.rot = Normalise(swell * chest.rot);
			}

			// Record how far the chest has moved from its stance, so callers can move held things with it. The stoop is left out because callers
			// place the grasps that cause it: a grasp that moved with the stoop would keep needing it.
			m_chest_motion = m_targets[m_spine].frame * Invert(m_chest_stance);

			// Stoop as far as the grasping hands need. The stoop follows the need smoothly, so a hand may
			// briefly stretch for a grasp before the body brings it within reach.
			auto need = StoopNeeded(world_to_model);
			m_stoop += (need - m_stoop) * std::min(dt / StoopResponse, 1.0f);
			if (m_stoop > 0)
				std::tie(m_targets[m_spine].base, m_targets[m_spine].frame) = Stooped(m_stoop, m_targets[m_spine].base, m_targets[m_spine].frame);
		}

		// How far through its in-and-out motion the current breath is: 0 at the start and end of the breath, and 1 halfway
		float Inhale() const
		{
			return 0.5f * (1.0f - std::cos(math::constants<float>::tau * m_breath_phase));
		}

		// How strongly 'run' shows at the caller's time 'time', in [0,1]. Each fade rises or falls linearly over its time, and a zero fade time is a step.
		static float ActivityWeight(Running const& run, double time)
		{
			// Fade in from the start
			auto ramp = [](double t, float fade_s)
			{
				// The fraction of the fade completed 't' seconds after it began
				return fade_s > 0 ? static_cast<float>(std::clamp(t / fade_s, 0.0, 1.0)) : t >= 0 ? 1.0f : 0.0f;
			};
			auto weight = ramp(time - run.start, run.fade_in);

			// Fade out from the stop
			if (run.stop)
				weight *= 1.0f - ramp(time - *run.stop, run.fade_out);

			return weight;
		}

		// The time into 'activity' at the caller's time 'time' for a run that started at 'start'. Looping activities wrap, and others hold at their end.
		static float ActivityTime(IActivity const& activity, double start, double time)
		{
			// Measure in double precision so that late times keep their accuracy, then wrap or clamp to the timeline
			auto const& timeline = activity.Timeline();
			auto t = std::max(time - start, 0.0);
			t = timeline.loop ? std::fmod(t, static_cast<double>(timeline.length)) : std::min(t, static_cast<double>(timeline.length));
			return static_cast<float>(t);
		}

		// Forget the activities that have faded out by the caller's time 'time'
		void EndFadedActivities(double time)
		{
			// A stopped run has faded out once its fade time has passed
			std::erase_if(m_running, [=](Running const& run)
			{
				// Runs that have not been stopped play on
				return run.stop && time - *run.stop >= run.fade_out;
			});
		}

		// Blend the goals of each running activity at the caller's time 'time' over the gait's goals, in the order that the activities started.
		// Each activity changes only its own chains, by its weight. The chest's move and the digits' curl and wrap are recorded for 'StepNecks' and
		// 'CurlActivityDigits'.
		void RunActivities(double time, xform const& world_to_model)
		{
			// Start from no activity motion
			m_activity_chest = v4::Zero();
			std::fill(m_curl.begin(), m_curl.end(), 0.0f);
			std::fill(m_wrap.begin(), m_wrap.end(), 0.0f);
			std::fill(m_wrap_weight.begin(), m_wrap_weight.end(), 0.0f);
			std::ranges::fill(m_fist_weight, 0.0f);
			for (auto const& run : m_running)
			{
				// An activity that does not show yet, or any more, changes nothing
				auto weight = ActivityWeight(run, time);
				if (weight == 0)
					continue;

				// Evaluate the activity from the current goals
				auto const& activity = *m_gait.activities[run.activity].activity;
				std::copy(m_targets.begin(), m_targets.end(), m_activity_out.begin());
				std::fill(m_activity_curl.begin(), m_activity_curl.end(), 0.0f);
				std::fill(m_activity_wrap.begin(), m_activity_wrap.end(), 0.0f);
				std::ranges::fill(m_activity_fist, 0.0f);
				auto input = ActivityInput{
					.rig = m_rig,
					.limbs = m_activity_limbs,
					.guide = m_guide_targets,
					.guide_model = m_guide.model,
					.spine = m_spine,
					.world_to_model = world_to_model,
					.targets = run.targets,
				};
				activity.Evaluate(ActivityTime(activity, run.start, time), input, ActivityOutput{ .targets = m_activity_out, .curl = m_activity_curl, .wrap = m_activity_wrap, .fist = m_activity_fist });

				// Blend the activity's own chains in by its weight
				for (auto c : m_activities[run.activity].chains)
				{
					// The necks follow the chest's move, see 'StepNecks'
					if (c == m_spine)
						m_activity_chest += (m_activity_out[c].frame.pos - m_targets[c].frame.pos) * weight;

					m_targets[c] = Blend(m_targets[c], m_activity_out[c], weight);
					m_curl[c] += (m_activity_curl[c] - m_curl[c]) * weight;
					if (!m_fist_weight.empty())
						m_fist_weight[c] += (m_activity_fist[c] - m_fist_weight[c]) * weight;

					// A radius does not blend, so the latest activity that wraps sets the bar, and the wrap's strength blends like the curl
					auto wraps = m_activity_wrap[c] > 0;
					if (wraps)
						m_wrap[c] = m_activity_wrap[c];

					m_wrap_weight[c] += ((wraps ? 1.0f : 0.0f) - m_wrap_weight[c]) * weight;
				}
			}
		}

		// Curl the digits of each arm by the activities' curl or wrap for that arm (see 'RunActivities'). A hand with a wrap, and a hold frame, closes
		// around a bar of that radius (see 'WrapHand'), and the wrap takes precedence over the curl. Otherwise each finger bone turns towards the palm by
		// the curl angle. The thumb opposes by the curl's fraction of 'MaxCurl', then curls by the curl angle in all, shared equally between its bones,
		// so a fist's thumb closes across the fingers (see 'CurlHand'). Hands that hold a grasp are left to their grasps.
		void CurlActivityDigits()
		{
			// Digit bones are posed from their parents' current frames. Their descendants are updated once the pose is finished (see 'm_finish_refresh').
			for (int i = 0, iend = static_cast<int>(m_limbs.size()); i != iend; ++i)
			{
				// Only free hands that an activity curls or wraps change
				auto const& limb = m_limbs[i];
				auto curl = m_curl[limb.chain];
				auto wrap_weight = limb.hold ? m_wrap_weight[limb.chain] : 0.0f;
				auto fist = limb.fist.empty() ? 0.0f : m_fist_weight[limb.chain];
				if ((curl == 0 && wrap_weight == 0 && fist == 0) || m_rig.chains[limb.chain].role != EChainRole::Arm || limb.digits.empty())
					continue;
				if (std::ranges::any_of(m_reaches, [&](auto const& reach) { return reach.limb == i && reach.weight.Value() != 0; }))
					continue;

				// Blend the digit frames, not the wrist. The final refresh carries the fingers with the solved hand.
				if (fist != 0)
				{
					// A fading strike returns to the current guide rather than a fixed open hand.
					for (auto const& [bone, local] : limb.fist)
						m_pose.local[bone] = BlendFrame(m_pose.local[bone], local, fist);
				}

				// A hand holding a tool closes onto its handle rather than through it
				if (wrap_weight != 0)
				{
					WrapHand(limb, m_wrap[limb.chain], wrap_weight);
					continue;
				}
				if (curl == 0)
					continue;

				// Procedural curl remains available for activities that specify an angle.
				auto const& end = m_pose.model[m_rig.chains[limb.chain].bones.back()];
				auto palm = Rotate(end.rot, -limb.sole_up);
				auto const* thumb = limb.thumb >= 0 ? &m_rig.chains[limb.thumb].bones : nullptr;
				auto thumb_curl = thumb != nullptr ? curl / static_cast<float>(thumb->size()) : 0.0f;
				CurlHand(limb, palm, curl / MaxCurl, [&](int b, xform const&, v4)
				{
					// Thumb bones share the curl between them
					return thumb != nullptr && std::ranges::find(*thumb, b) != thumb->end() ? thumb_curl : curl;
				});
			}
		}

		// The sideways offsets (model X) of the pelvis and the chest that move the body's weight over the walking limbs. Each limb pulls its girdle
		// towards its side by the cycles' weight shift times its distance from the midline times cos(2 pi (phase - touchdown - duty/2)), most
		// strongly at the middle of its stance, so that two limbs half a cycle apart carry the girdle from over one foot to over the other.
		// Each girdle takes the mean over its limbs, weighted by how much each limb walks. A girdle whose limbs hang moves with the other girdle,
		// so that a body standing on its hind legs shifts as a whole.
		std::pair<float, float> WeightShift() const
		{
			// The shift grows with speed, like the guide's motion
			auto amplitude = WalkAmplitude(&GaitCycle::weight_shift);
			if (amplitude == 0)
				return {};

			float shift[2] = {};
			float support[2] = {};
			int count[2] = {};
			for (auto const& limb : m_limbs)
			{
				auto i = m_rig.chains[limb.chain].role == EChainRole::Leg ? 0 : 1;
				auto mid_stance = limb.footfall.touchdown + 0.5f * limb.footfall.duty;
				shift[i] += limb.support * limb.stance_contact.x * std::cos(math::constants<float>::tau * (m_phase - mid_stance));
				support[i] += limb.support;
				count[i] += 1;
			}

			// The fore girdle moves from the hind girdle's shift to its own as its limbs take weight, like its height (see 'StepSpine')
			auto hind = count[0] != 0 ? amplitude * shift[0] / count[0] : 0.0f;
			auto fore = count[1] != 0 ? hind + (amplitude * shift[1] / count[1] - hind) * (count[0] != 0 ? support[1] / count[1] : 1.0f) : hind;
			if (count[0] == 0)
				hind = fore;

			return { hind, fore };
		}

		// The yaw angles (radians, about model +Z) of the pelvis and the chest that swing each walking limb's root joint forward as its foot lands
		// and back as it lifts. Each limb turns its girdle by the cycles' spine sway times cos(2 pi (phase - touchdown)), in the direction that
		// moves its side forward (-Y) at touchdown. Each girdle takes the mean over its limbs, weighted by how much each limb walks, so that
		// a pair of limbs half a cycle apart turn it together and limbs that hang do not turn it.
		std::pair<float, float> GirdleSway() const
		{
			// The sway grows with speed, like the guide's motion
			auto amplitude = WalkAmplitude(&GaitCycle::spine_sway);

			// Turning a girdle by a small angle 'a' about +Z moves a point at lateral offset 'x' by 'a * x' along Y, so a root joint on the +X
			// side moves forward for a negative angle
			float yaw[2] = {};
			int count[2] = {};
			for (auto const& limb : m_limbs)
			{
				auto i = m_rig.chains[limb.chain].role == EChainRole::Leg ? 0 : 1;
				auto side = limb.stance_contact.x > 0 ? 1.0f : limb.stance_contact.x < 0 ? -1.0f : 0.0f;
				yaw[i] -= side * limb.support * std::cos(math::constants<float>::tau * (m_phase - limb.footfall.touchdown));
				count[i] += 1;
			}
			return {
				count[0] != 0 ? amplitude * yaw[0] / count[0] : 0.0f,
				count[1] != 0 ? amplitude * yaw[1] / count[1] : 0.0f,
			};
		}

		// Turn each neck from its guide aim towards the look point by the look weight. The aim moves with a torso that an activity drives, so the
		// head goes with the body and keeps facing forward.
		void StepNecks(float dt, xform const& world_to_model)
		{
			m_look_weight.Step(dt);
			m_look.Step(dt);
			auto weight = m_look_weight.Value();
			auto look = world_to_model * m_look.Frame().pos;
			auto drive = m_activity_chest;
			for (int c = 0, cend = static_cast<int>(m_rig.chains.size()); c != cend; ++c)
			{
				// Rotate the guide aim point about the neck's base onto the look direction, so that a zero weight gives the guide aim exactly
				auto const& chain = m_rig.chains[c];
				if (chain.role != EChainRole::Neck)
					continue;

				auto base = m_guide.model[chain.bones.front()].pos;
				auto aim = m_guide_targets[c].frame.pos - base;
				auto turn = Slerp(Identity<quat>(), quat(Normalise(aim), Normalise(look - base, Normalise(aim))), weight);
				m_targets[c].frame.pos = base + Rotate(turn, aim) + drive;
			}
		}

		// Trail each tail behind the body like a rope lying on the ground, as one smooth curve that continues the spine, bends down, and flattens onto the ground.
		//  - The tail's base keeps its position from the guide, and the first bone keeps its heading across the ground from the swaying hips. Each
		//    later joint is pulled from where it was last step towards the joint in front of it until it is one bone length away, so the hips' sway
		//    travels down the tail as an 'S' wave. This dragged rope sets only the heading of each bone across the ground.
		//  - The first bone droops as steeply as its joint limits allow about the guide's first bone, but bends down from the line of the spine
		//    (from the chest back through the pelvis) by no more than 'TailBend'. Each later bone bends up or down from the bone before it by at
		//    most 'TailBend', but no flatter than it would rest on the ground with its tapering skin, so the tail never curls up off the ground. It droops no more than the first
		//    bone's joint limits allow. Each bone takes the steepest droop that keeps the tail clear of the ground, assuming the bones after it flatten
		//    as fast as they can.
		//  - A bone is clear of the ground when its Tail contact, a point on the skin beneath the bone, is above the ground. A bone without a Tail
		//    contact keeps its tip above the ground instead. The ground is measured along the body's up direction beneath each joint of the rope.
		void StepTails(xform const& model_to_world, xform const& world_to_model, IGround const& ground)
		{
			// A swimming tail keeps the guide's shape, which carries the body wave, and does not trail on the ground. Its rope restarts from the
			// guide's shape when the body leaves the water.
			auto water = WaterWeight();
			if (water == 1.0f)
			{
				// No previous drag applies on leaving the water.
				for (auto& tail : m_tails)
					tail.rope.clear();

				return;
			}

			// Drag each tail's joints after the joint in front of them, and gather them so that one ground query covers every tail
			m_probe_rays.clear();
			for (auto& tail : m_tails)
			{
				// Drag and ground planning use the same joints. Measure them once, before turning any tail bones.
				auto c = tail.chain;
				auto const& chain = m_rig.chains[c];
				auto count = static_cast<int>(chain.bones.size());
				auto& rope = tail.rope;
				auto& joints = tail.guide;
				tail.length = 0.0f;
				joints[0] = TailJointPos(c, 0, model_to_world);
				for (int k = 1; k <= count; ++k)
				{
					// Keep the length in world space, including the last bone's tip.
					joints[k] = TailJointPos(c, k, model_to_world);
					auto& bone = tail.bones[k - 1];
					bone.length = Length(joints[k] - joints[k - 1]);
					bone.along = bone.skin.value_or(bone.length);
					tail.length += bone.length;
				}

				// A tail that has not been posed yet, or that the body has moved away from at once, starts from the guide's shape
				if (rope.empty() || LengthSq(rope[0] - joints[0]) > Sqr(tail.length))
					rope = joints;

				// The base follows the body, and the first bone takes the guide's heading across the ground, turned with the hips as they sway. It keeps
				// its reach and height from last step, which the plan below set. Updating in order means each later joint follows the new position of
				// the one in front, so each swing of the first bone travels down the tail as a wave.
				auto first = rope[1] - rope[0];
				auto parent = m_rig.bones[chain.bones[0]].parent;
				auto sway = parent >= 0 ? m_pose.model[parent].rot * ~m_guide.model[parent].rot : Identity<quat>();
				auto link = model_to_world * Rotate(sway, GuideLink(c));
				rope[0] = joints[0];
				auto heading = Normalise(Across(link), [&]
				{
					// A vertical guide keeps the previous heading if it had one.
					return NormaliseOrPerpendicular(Across(first), m_up);
				});
				rope[1] = rope[0] + heading * Length(Across(first)) + m_up * Dot(first, m_up);
				for (int k = 2; k <= count; ++k)
				{
					// Preserve the guide length even when the dragged joints coincide.
					auto direction = Normalise(rope[k] - rope[k - 1], [&]
					{
						// The guide gives coincident points a direction.
						return Normalise(joints[k] - joints[k - 1]);
					});
					rope[k] = rope[k - 1] + direction * tail.bones[k - 1].length;
				}

				// Keep each rope's probes together, base first.
				for (auto point : rope)
					m_probe_rays.push_back(RayBeneath(point, m_up, tail.length));
			}

			// Plan each tail's curve over the ground, then turn each bone onto the plan. The joints of one tail are adjacent in the query.
			auto hits = ProbeGround(ground);
			for (auto& tail : m_tails)
			{
				// Record the ground height beneath each joint. Where no ground is in reach, the ground is far enough below that the tail hangs freely.
				auto c = tail.chain;
				auto const& chain = m_rig.chains[c];
				auto count = static_cast<int>(chain.bones.size());
				auto& rope = tail.rope;
				auto base_height = Height(rope[0]);
				m_tail_ground.resize(count + 1);
				for (int k = 0; k <= count; ++k)
					m_tail_ground[k] = hits[k].hit ? Height(hits[k].point) : base_height - 2 * tail.length;

				// The next tail starts immediately after this tip.
				hits = hits.subspan(rope.size());

				// Measure each bone's heading across the ground from the dragged rope, or the guide where the rope is vertical.
				auto& bones = tail.bones;
				for (int i = 0; i != count; ++i)
				{
					// A vertical rope link has no horizontal direction.
					bones[i].across = Normalise(Across(rope[i + 1] - rope[i]), [&]
					{
						// The guide has not been dragged onto the ground.
						return NormaliseOrPerpendicular(Across(tail.guide[i + 1] - tail.guide[i]), m_up);
					});
				}

				// Find the droop of each bone when the tail rests on the ground. A tapering tail is thinner at each joint than the one before, so its line
				// slopes down even on flat ground. The skin depth at a joint is interpolated between the skin points on either side of it. The tip is a point.
				auto joint_depth = [&](int j)
				{
					// The base and tip have skin on one side only
					if (j == 0)
						return bones[0].depth;
					if (j == count)
						return 0.0f;

					auto const& a = bones[j - 1];
					auto const& b = bones[j];
					auto gap = (a.length - a.along) + b.along;
					return gap > 0 ? a.depth + (b.depth - a.depth) * (a.length - a.along) / gap : a.depth;
				};
				for (int i = 0; i != count; ++i)
				{
					// The drop between the lowest heights of the bone's joints sets its resting droop
					auto& bone = bones[i];
					auto drop = (m_tail_ground[i] + joint_depth(i)) - (m_tail_ground[i + 1] + joint_depth(i + 1));
					bone.ground = std::asin(std::clamp(drop / bone.length, -1.0f, 1.0f));
				}

				// The first bone's droop (radians below the ground plane) is limited by its swing about the guide's first bone.
				// Sample the swing range because the droop is not monotonic over a wide range, and a free joint may hang straight down.
				// The swing axis is the bone's +X axis, made exactly perpendicular to the link in case the link is not along the bone's +Y axis.
				auto const& first = m_guide.model[chain.bones[0]];
				auto link = GuideLink(c);
				auto bone_x = Rotate(first.rot, v4::XAxis());
				auto link_dir = Normalise(link);
				auto const& limit = m_rig.bones[chain.bones[0]].limit.swing;
				auto rest_dir = Normalise(model_to_world * link_dir);
				auto swing_axis = Normalise(model_to_world * Normalise(bone_x - link_dir * Dot(bone_x, link_dir), Perpendicular(link_dir)));
				auto droop_lo = std::numeric_limits<float>::max();
				auto droop_hi = std::numeric_limits<float>::lowest();
				for (int s = 0; s <= TailSwingSamples; ++s)
				{
					auto angle = limit.min_x + (limit.max_x - limit.min_x) * s / TailSwingSamples;
					auto droop = Droop(Rotate(quat(swing_axis, angle), rest_dir));
					droop_lo = std::min(droop_lo, droop);
					droop_hi = std::max(droop_hi, droop);
				}

				// The first bone also bends down from the line of the spine, continued back past the pelvis, by no more than the bend limit, so that
				// the spine and tail form one smooth curve. Later bones may droop as far as the first bone's joint limits allow.
				auto droop_max = std::min(droop_hi, math::constants<float>::tau_by_4);
				if (m_spine >= 0)
				{
					auto spine = model_to_world * (m_targets[m_spine].base.pos - m_targets[m_spine].frame.pos);
					droop_hi = std::max(droop_lo, std::min(droop_hi, Droop(Normalise(spine)) + TailBend));
				}

				// The flattest droop of bone 'i' after a bone drooping by 'prev'. It bends up by at most the bend limit, but no flatter than it would rest
				// on the ground, so that the tail never curls up off the ground. A bone after one that is already flatter than that keeps its line.
				auto flattest = [&](int i, float prev)
				{
					return std::max(prev - TailBend, std::min(bones[i].ground, prev));
				};

				// True if bone 'i', with its head at 'height' and drooping by 'droop', and the bones after it flattening as fast as they can, stay clear of the ground
				auto clear = [&](int i, float droop, float height)
				{
					// Walk down the rest of the tail, checking each bone's skin point against the ground interpolated between its joints
					for (;; droop = flattest(i, droop))
					{
						auto const& bone = bones[i];
						auto sin = std::sin(droop);
						auto skin = height - bone.along * sin - bone.depth * std::cos(droop);
						auto t = bone.along / bone.length;
						if (skin < m_tail_ground[i] + (m_tail_ground[i + 1] - m_tail_ground[i]) * t)
							return false;

						height -= bone.length * sin;
						if (++i == count)
							return true;
					}
				};

				// Choose each bone's droop in turn: the steepest that stays clear, or the flattest allowed where none does. Clearance only improves as a
				// bone flattens, so a bisection finds the steepest clear droop.
				auto droop = 0.0f;
				auto height = base_height;
				for (int i = 0; i != count; ++i)
				{
					// Bones after the first bend up or down from the bone before by at most the bend limit
					auto lo = i == 0 ? droop_lo : flattest(i, droop);
					auto hi = i == 0 ? std::min(droop_hi, math::constants<float>::tau_by_4) : std::max(droop, std::min(droop + TailBend, droop_max));
					if (clear(i, hi, height))
					{
						droop = hi;
					}
					else if (!clear(i, lo, height))
					{
						droop = lo;
					}
					else
					{
						for (int n = 0; n != TailBisections; ++n)
						{
							auto mid = 0.5f * (lo + hi);
							(clear(i, mid, height) ? lo : hi) = mid;
						}
						droop = lo;
					}

					// Place the bone's end along its heading at the chosen droop
					auto const& bone = bones[i];
					auto direction = bone.across * std::cos(droop) - m_up * std::sin(droop);
					rope[i + 1] = rope[i] + direction * bone.length;
					height -= bone.length * std::sin(droop);

					// Turn the bone by the shortest arc from its guide direction onto the planned direction. Its head follows its parent's new pose,
					// which keeps the bone on the rope because the rope's bone lengths come from the same pose.
					auto b = chain.bones[i];
					auto parent = m_rig.bones[b].parent;
					auto frame = parent < 0 ? m_pose.local[b] : m_pose.model[parent] * m_pose.local[b];
					auto turn = quat(Rotate(frame.rot, v4::YAxis()), Normalise(world_to_model * direction));
					m_pose.SetModel(m_rig, b, xform(frame.pos, Normalise(turn * frame.rot)));
				}
			}

			// While the body enters or leaves the water, each tail bone turns from the plan towards its guide shape by how much the body swims
			if (water != 0)
			{
				// Non-tail bones already have their final rotations.
				for (auto const& tail : m_tails)
				{
					// Blend every link of the same rope together.
					for (auto b : m_rig.chains[tail.chain].bones)
						m_pose.local[b].rot = Slerp(m_pose.local[b].rot, m_guide.local[b].rot, water);
				}
			}
		}

		// The model-space vector of the first bone of tail chain 'c' in the guide pose, from its head to the next joint
		v4 GuideLink(int c) const
		{
			// The next joint is the head of the second bone, or the first bone's tip when there is only one
			auto const& bones = m_rig.chains[c].bones;
			auto const& first = m_guide.model[bones[0]];
			return (bones.size() != 1 ? m_guide.model[bones[1]].pos : first * v4(0, m_rig.bones[bones[0]].length, 0, 1)) - first.pos;
		}

		// The world-space position of joint 'k' of tail chain 'c' in the current pose. Joint 0 is the head of the chain's first bone, and joint 'k'
		// (k >= 1) is the end of chain bone 'k - 1': the head of the next chain bone, or the tip of the last bone.
		v4 TailJointPos(int c, int k, xform const& model_to_world) const
		{
			auto const& bones = m_rig.chains[c].bones;
			auto count = static_cast<int>(bones.size());
			return model_to_world * (k != count ? m_pose.model[bones[k]].pos : m_pose.Tip(m_rig, bones.back()));
		}

		// The height of the world-space point 'point' along the body's up direction
		float Height(v4 point) const
		{
			// Measure from the world origin so that heights of different points can be compared
			return Dot(point - v4::Origin(), m_up);
		}

		// The part of the world-space vector 'vec' across the ground, perpendicular to the body's up direction
		v4 Across(v4 vec) const
		{
			// Remove the part along the up direction
			return vec - m_up * Dot(vec, m_up);
		}

		// The angle (radians) by which the unit world-space direction 'dir' points below the ground plane. Negative for directions that point up.
		float Droop(v4 dir) const
		{
			// Clamp against rounding outside the domain of asin
			return std::asin(Clamp(-Dot(dir, m_up), -1.0f, 1.0f));
		}
	};
}

#if PR_UNITTESTS
#include "pr/common/unittests.h"
namespace pr::animation::tests
{
	// A solid ground plane through the origin with unit normal 'm_normal'. Counts the queries it answers.
	struct TestGround : IGround
	{
		v4 m_normal;
		mutable int m_queries;

		// A plane with height 'slope' * y
		explicit TestGround(float slope = 0.0f)
			: TestGround(Normalise(v4(0, -slope, 1, 0)))
		{
		}
		explicit TestGround(v4 normal)
			: m_normal(normal)
			, m_queries(0)
		{
		}

		void Probe(std::span<GroundRay const> rays, std::span<GroundHit> hits) const override
		{
			// Intersect each ray with the plane. A ray that starts inside the ground hits at its origin.
			for (size_t i = 0; i != rays.size(); ++i)
			{
				// Measure heights above the plane along its normal
				auto const& ray = rays[i];
				auto h0 = Dot(ray.origin.w0(), m_normal);
				auto rate = Dot(ray.direction, m_normal);
				auto t = h0 <= 0 ? 0.0f : rate < 0 ? -h0 / rate : ray.length + 1;
				hits[i] = t <= ray.length
					? GroundHit{ .point = ray.origin + ray.direction * t, .normal = m_normal, .hit = true }
					: GroundHit{ .point = ray.origin + ray.direction * ray.length, .normal = -ray.direction, .hit = false };
			}
			++m_queries;
		}
	};

	// A grasp whose hold frame is at 'point' with its palm facing 'palm' and its fingers along 'fingers' (unit, perpendicular), matching the test rig's hand
	inline Grasp TestGrasp(v4 point, v4 palm, v4 fingers, float wrap = 0.0f)
	{
		return Grasp{ .frame = xform(point, quat(m3x3(palm, fingers, Cross(palm, fingers)))), .wrap = wrap };
	}

	// Target-dependent transforms share topology, but never share mutable sample poses.
	PRUnitTestClass(StrikeSamplePosesTests)
	{
		PRUnitTestMethod(InterpolateTransformsAndRotationWrap, Quick)
		{
			// Different positions and near-opposite rotation vectors must interpolate through the same physical half-turn.
			auto swing = StrikeSwing{};
			swing.samples.push_back(swing.samples.front());
			swing.samples[0].position = v4(0, 0, 0, 1);
			swing.samples[1].position = v4(0, 0, 2, 1);
			swing.samples[0].poses[0] = StrikePose{.pos = v4(0, 1, 2, 1), .rot = v4(0, 0, 3.0f, 0)};
			swing.samples[1].poses[0] = StrikePose{.pos = v4(2, 3, 4, 1), .rot = v4(0, 0, -3.0f, 0)};
			for (size_t i = 1; i != swing.keys.size(); ++i)
			{
				// Matching rotations at every key keep each sample's temporal arcs unambiguous.
				swing.samples[0].poses[i].rot = swing.samples[0].poses[0].rot;
				swing.samples[1].poses[i].rot = swing.samples[1].poses[0].rot;
			}
			auto strike = Strikes(swing);
			PR_EXPECT(FEqlAbsolute(strike.Poses(v4(0, 0, 0, 1))[0].pos, swing.samples[0].poses[0].pos, 1e-6f));
			PR_EXPECT(FEqlAbsolute(strike.Poses(v4(0, 0, 2, 1))[0].pos, swing.samples[1].poses[0].pos, 1e-6f));
			auto middle = strike.Poses(v4(0, 0, 1, 1))[0];
			PR_EXPECT(FEqlAbsolute(middle.pos, v4(1, 2, 3, 1), 1e-6f));
			PR_EXPECT(std::abs(std::abs(middle.rot.z) - constants<float>::tau_by_2) < 1e-5f);
			PR_EXPECT(FEqlAbsolute(strike.Poses(v4(0, 0, 5, 1))[0].pos, swing.samples[1].poses[0].pos, 1e-6f));
			PR_EXPECT(FEqlAbsolute(strike.Poses(std::nullopt)[0].pos, swing.samples[0].poses[0].pos, 1e-6f));
		}
		PRUnitTestMethod(SerializationAndPoseCountValidation, Quick)
		{
			// A round trip retains independent samples; incomplete or non-finite transforms fail before evaluation.
			auto swing = StrikeSwing{};
			swing.samples.push_back(swing.samples.front());
			swing.samples[0].motion.lean = -0.4f;
			swing.samples[1].position.z = 1;
			swing.samples[1].poses[1].pos.x += 0.4f;
			swing.samples[1].motion.lean = 0.7f;
			auto strike = Strikes(swing);
			auto params = strike.WriteParams();
			auto restored = Strikes::Read(params, "strike");
			PR_EXPECT(json::Write(json::Value(restored->WriteParams())) == json::Write(json::Value(std::move(params))));
			PR_EXPECT(FEqlAbsolute(strike.Motion(v4(0, 0, 0.5f, 1)).lean, 0.15f, 1e-6f));
			swing.samples[1].poses.pop_back();
			PR_THROWS((void)Strikes(swing), std::invalid_argument);
			swing.samples[1].poses = DefaultStrikePoses();
			swing.samples[1].poses[0].rot.x = std::numeric_limits<float>::quiet_NaN();
			PR_THROWS((void)Strikes(swing), std::invalid_argument);
		}
		PRUnitTestMethod(ContradictorySampleRotationsAreRejected, Quick)
		{
			// These three shortest-rotation pairs require conflicting quaternion signs, so no continuous field can honour all of them.
			auto swing = StrikeSwing{};
			swing.samples.push_back(swing.samples.front());
			swing.samples.push_back(swing.samples.front());
			swing.samples[0].position = v4(0, 0, 0, 1);
			swing.samples[1].position = v4(1, 0, 0, 1);
			swing.samples[2].position = v4(0, 1, 0, 1);
			swing.samples[0].poses[0].rot = v4::Zero();
			swing.samples[1].poses[0].rot = v4(0, 0, constants<float>::tau / 3, 0);
			swing.samples[2].poses[0].rot = -swing.samples[1].poses[0].rot;
			PR_THROWS((void)Strikes(swing), std::invalid_argument);
		}
		PRUnitTestMethod(RotationSignsRemainFixedAcrossWeightTies, Quick)
		{
			// Equivalent half-turns must keep the same sign even when the identity sample becomes the largest contributor.
			auto swing = StrikeSwing{};
			swing.samples.push_back(swing.samples.front());
			swing.samples.push_back(swing.samples.front());
			swing.samples[0].position = v4(0, 0, 0, 1);
			swing.samples[1].position = v4(1, 0, 0, 1);
			swing.samples[2].position = v4(0, 1, 0, 1);
			for (size_t i = 0; i != swing.keys.size(); ++i)
			{
				// Matching rotations at every key keep each sample's temporal arcs unambiguous.
				swing.samples[0].poses[i].rot = v4::Zero();
				swing.samples[1].poses[i].rot = v4(0, 0, constants<float>::tau_by_2, 0);
				swing.samples[2].poses[i].rot = -swing.samples[1].poses[i].rot;
			}
			auto strike = Strikes(swing);
			auto before = strike.Poses(v4(0.4f - 1e-5f, 0.2f, 0, 1))[0].rot;
			auto after = strike.Poses(v4(0.4f + 1e-5f, 0.2f, 0, 1))[0].rot;
			PR_EXPECT(Length(before - after) < 1e-3f);
			PR_EXPECT(std::abs(std::abs(strike.Poses(v4(0.5f, 0.5f, 0, 1))[0].rot.z) - constants<float>::tau_by_2) < 1e-5f);
		}
		PRUnitTestMethod(ReversibleSegmentArcsAreRejected, Quick)
		{
			// Blending +3 and -3 radian key rotations passes through the half-turn tie with an identity next key, so the segment's arc could flip.
			auto swing = StrikeSwing{};
			swing.samples.push_back(swing.samples.front());
			swing.samples[1].position = v4(0, 0, 2, 1);
			for (auto& sample : swing.samples)
			{
				// Only the first key differs between the samples.
				for (auto& pose : sample.poses)
					pose.rot = v4::Zero();
			}
			swing.samples[0].poses[0].rot = v4(0, 0, 3.0f, 0);
			swing.samples[1].poses[0].rot = v4(0, 0, -3.0f, 0);
			auto message = std::string{};
			try
			{
				// The diagnostic names the segment and the sample pair to correct.
				(void)Strikes(swing);
			}
			catch (std::invalid_argument const& ex)
			{
				message = ex.what();
			}
			PR_EXPECT(message.find("keys 1 and 2") != std::string::npos);
			PR_EXPECT(message.find("samples 1 and 2") != std::string::npos);

			// The loop wrap from the last key back to the first is a segment too.
			swing.samples[0].poses[0].rot = v4::Zero();
			swing.samples[1].poses[0].rot = v4::Zero();
			swing.samples[0].poses.back().rot = v4(0, 0, 3.0f, 0);
			swing.samples[1].poses.back().rot = v4(0, 0, -3.0f, 0);
			PR_THROWS((void)Strikes(swing), std::invalid_argument);
		}
		PRUnitTestMethod(IntermediatePhaseContinuity, Quick)
		{
			// A valid blend space changes each segment's mid-phase orientation continuously as the blend weights cross between samples.
			auto swing = StrikeSwing{};
			swing.samples.push_back(swing.samples.front());
			swing.samples[1].position = v4(0, 0, 2, 1);
			swing.samples[0].poses[0].rot = v4(0.52f, 0, 1.0f, 0);
			swing.samples[1].poses[0].rot = v4(0.52f, 0, -1.0f, 0);
			auto strike = Strikes(swing);
			auto mid_phase = [&](float z, size_t key)
			{
				// Turn evenly halfway between two consecutive keys measured in identity frames.
				auto poses = strike.Poses(v4(0, 0, z, 1));
				auto next = (key + 1) % poses.size();
				auto a = strike.KeyPose(swing.keys[key], poses[key], xform::Identity(), xform::Identity()).rot;
				auto b = strike.KeyPose(swing.keys[next], poses[next], xform::Identity(), xform::Identity()).rot;
				return Normalise(Slerp(a, b, 0.5f));
			};
			for (size_t key = 0; key != swing.keys.size(); ++key)
			{
				// Equal rotations have a dot product of one, in either quaternion sign.
				auto before = mid_phase(1 - 1e-4f, key);
				auto after = mid_phase(1 + 1e-4f, key);
				PR_EXPECT(std::abs(Dot(before.xyzw, after.xyzw)) > 1 - 1e-5f);
			}
		}
		PRUnitTestMethod(SignedTorsoTwist, Quick)
		{
			// Both hands accept signed sample twists through construction, serialization and native interpolation.
			auto swing = StrikeSwing{};
			swing.samples.push_back(swing.samples.front());
			swing.samples[1].position.z = 2;
			for (auto hands : {EStrikeHands::Left, EStrikeHands::Right})
			{
				// Include both limits and the existing zero/positive controls.
				swing.hands = hands;
				for (auto twist : {-1.0f, -0.4f, 0.0f, 0.4f, 1.0f})
				{
					// Opposite sample values must survive the runtime boundary and blend through zero.
					swing.samples[0].motion.twist = twist;
					swing.samples[1].motion.twist = -twist;
					swing.samples[0].motion.windup_twist = -twist;
					swing.samples[1].motion.windup_twist = 0;
					swing.samples[0].motion.follow_twist = 0;
					swing.samples[1].motion.follow_twist = twist;
					auto strike = Strikes(swing);
					auto params = strike.WriteParams();
					auto restored = Strikes::Read(params, "strike");
					PR_EXPECT(json::Write(json::Value(restored->WriteParams())) == json::Write(json::Value(std::move(params))));
					PR_EXPECT(FEqlAbsolute(strike.Motion(v4(0, 0, 0, 1)).twist, twist, 1e-6f));
					PR_EXPECT(FEqlAbsolute(strike.Motion(v4(0, 0, 2, 1)).twist, -twist, 1e-6f));
					auto middle = strike.Motion(v4(0, 0, 1, 1));
					PR_EXPECT(FEqlAbsolute(middle.windup_twist, -0.5f * twist, 1e-6f));
					PR_EXPECT(FEqlAbsolute(middle.twist, 0.0f, 1e-6f));
					PR_EXPECT(FEqlAbsolute(middle.follow_twist, 0.5f * twist, 1e-6f));
				}
			}
		}
		PRUnitTestMethod(IndependentFootOffsets, Quick)
		{
			// Each signed control moves only its own foot, scales with leg reach and mirrors with the striking hand.
			auto rig = TestRig();
			auto leg = static_cast<int>(std::ranges::find(rig.chains, EChainRole::Leg, &Chain::role) - rig.chains.begin());
			auto swing = StrikeSwing{};
			for (auto [hands, striking_side, opposite_side] : { std::tuple{EStrikeHands::Left, ESide::Left, ESide::Right}, std::tuple{EStrikeHands::Right, ESide::Right, ESide::Left} })
			{
				// Include a single backward step with the other foot unchanged, and independent forward/backward combinations.
				swing.hands = hands;
				for (auto offsets : { v2(0, 0), v2(-0.3f, 0), v2(0, -0.25f), v2(0.2f, -0.1f), v2(-0.15f, 0.35f) })
				{
					// Runtime serialization preserves both signed controls without a retired symmetric parameter.
					swing.samples[0].motion.striking_foot_offset = offsets.x;
					swing.samples[0].motion.opposite_foot_offset = offsets.y;
					auto strike = Strikes(swing);
					auto params = strike.WriteParams();
					auto restored = Strikes::Read(params, "strike");
					PR_EXPECT(json::Write(json::Value(restored->WriteParams())) == json::Write(json::Value(std::move(params))));
					rig.chains[leg].side = striking_side;
					PR_EXPECT(FEqlAbsolute(restored->StanceShift(rig, leg, 1.7f, {}), v4(0, -offsets.x * 1.7f, 0, 0), 1e-6f));
					rig.chains[leg].side = opposite_side;
					PR_EXPECT(FEqlAbsolute(restored->StanceShift(rig, leg, 1.7f, {}), v4(0, -offsets.y * 1.7f, 0, 0), 1e-6f));
					rig.chains[leg].side = ESide::Centre;
					PR_EXPECT(FEqlAbsolute(restored->StanceShift(rig, leg, 1.7f, {}), v4::Zero(), 1e-6f));
				}
			}

			// A two-hand strike still uses the normal square stance.
			swing.hands = EStrikeHands::Both;
			auto both = Strikes(swing);
			for (auto side : {ESide::Left, ESide::Right})
			{
				// Neither foot is assigned a one-hand role.
				rig.chains[leg].side = side;
				PR_EXPECT(FEqlAbsolute(both.StanceShift(rig, leg, 1.7f, {}), v4::Zero(), 1e-6f));
			}
		}
		PRUnitTestMethod(EditorDescriptionMatchesNative, Quick)
		{
			// The shipped nested editor defaults must match the runtime's complete generated registry.
			auto file = std::ifstream(repo_path(L"projects/tools/blender/rylogic-procedural-animation/activity_types.json"));
			PR_EXPECT(file.good());
			auto text = std::string(std::istreambuf_iterator<char>(file), {});
			PR_EXPECT(json::Write(json::Read(std::string_view(text))) == ActivityTypesJson());
		}
		PRUnitTestMethod(FollowthroughControlsBlendPerSample, Quick)
		{
			// Opposed sample controls must survive serialization and blend independently at the target.
			auto swing = StrikeSwing{};
			swing.samples.push_back(swing.samples.front());
			swing.samples[1].position.z = 2;
			swing.samples[0].motion.follow_lean = -0.6f;
			swing.samples[1].motion.follow_lean = 0.2f;
			swing.samples[0].motion.follow_side_bend = 0.4f;
			swing.samples[1].motion.follow_side_bend = -0.2f;
			swing.samples[0].motion.follow_crouch = 0.6f;
			swing.samples[1].motion.follow_crouch = 0.2f;
			auto strike = Strikes(swing);
			auto params = strike.WriteParams();
			auto restored = Strikes::Read(params, "strike");
			PR_EXPECT(json::Write(json::Value(restored->WriteParams())) == json::Write(json::Value(std::move(params))));
			auto middle = strike.Motion(v4(0, 0, 1, 1));
			PR_EXPECT(std::abs(middle.follow_lean + 0.2f) < 1e-6f);
			PR_EXPECT(std::abs(middle.follow_side_bend - 0.1f) < 1e-6f);
			PR_EXPECT(std::abs(middle.follow_crouch - 0.4f) < 1e-6f);
			PR_EXPECT(strike.Motion(std::nullopt).follow_lean == -0.6f);
		}
	};

	PRUnitTestClass(LocomotionTests)
	{
		PRUnitTestMethod(StandingAtRest, Quick)
		{
			// A still body on flat ground holds the stance, which for the test gait is the rest pose, and does not step. The tail, which cannot
			// reach the ground, curves down from its base instead.
			auto rig = TestRig();
			auto loco = Locomotion(rig, TestGait());
			auto ground = TestGround();
			for (int i = 0; i != 60; ++i)
				loco.Step(1.0f / 60, BodyState{}, ground);

			PR_EXPECT(loco.phase() == 0.0f);
			auto const& tail = rig.chains[4].bones;
			for (int b = 0, bend = static_cast<int>(rig.bones.size()); b != bend; ++b)
			{
				if (std::find(tail.begin() + 1, tail.end(), b) != tail.end())
					continue;

				PR_EXPECT(FEqlAbsolute(loco.pose().model[b].pos, rig.rest_model[b].pos, 1e-3f));
			}
		}
		PRUnitTestMethod(WalkingPlantsFeet, Quick)
		{
			// Walking forward (-Y) at the walk cycle's speed, planted feet stay fixed and on the ground, every foot steps, and the cycle advances
			// by distance over the walk cycle's stride
			auto rig = TestRig();
			auto gait = TestGait();
			auto const& walk = gait.families[0].cycles[0];
			auto loco = Locomotion(rig, gait);
			auto ground = TestGround();
			auto dt = 1.0f / 60;
			auto body = BodyState{ .velocity = v4(0, -walk.speed, 0, 0) };
			loco.Step(0, body, ground);
			auto previous = std::vector<LimbState>(loco.limbs().begin(), loco.limbs().end());
			std::vector<int> touchdowns(previous.size());
			for (int i = 0; i != 120; ++i)
			{
				body.model_to_world.pos += body.velocity * dt;
				loco.Step(dt, body, ground);
				for (size_t l = 0; l != previous.size(); ++l)
				{
					auto const& limb = loco.limbs()[l];
					if (limb.state == EFootState::Stance && previous[l].state == EFootState::Stance)
						PR_EXPECT(FEqlAbsolute(limb.foot, previous[l].foot, 1e-6f));
					if (limb.state == EFootState::Stance && previous[l].state == EFootState::Swing)
						touchdowns[l] += 1;
					if (limb.state == EFootState::Stance)
						PR_EXPECT(FEqlAbsolute(limb.ground.z, 0.0f, 1e-5f));

					previous[l] = limb;
				}
			}
			for (auto n : touchdowns)
				PR_EXPECT(n >= 2);

			// Each step queries the ground at most three times however many points it needs
			PR_EXPECT(ground.m_queries <= 3 * 121);

			auto cycles = walk.speed * 120 * dt / walk.stride;
			PR_EXPECT(FEqlAbsolute(loco.phase(), cycles - std::floor(cycles), 1e-3f));
		}
		PRUnitTestMethod(RestartPlantsFeetBeneathBody, Quick)
		{
			// A body that moved far without being stepped plants every foot beneath itself on the first step after a restart
			auto rig = TestRig();
			auto gait = TestGait();
			auto const& walk = gait.families[0].cycles[0];
			auto loco = Locomotion(rig, gait);
			auto ground = TestGround();
			auto dt = 1.0f / 60;
			auto body = BodyState{ .velocity = v4(0, -walk.speed, 0, 0) };
			for (int i = 0; i != 50; ++i)
			{
				body.model_to_world.pos += body.velocity * dt;
				loco.Step(dt, body, ground);
			}

			// Jump the body away, then restart and step once
			body.model_to_world.pos += v4(20, 0, 0, 0);
			body.velocity = v4::Zero();
			loco.Restart();
			loco.Step(dt, body, ground);
			for (auto const& limb : loco.limbs())
			{
				auto neutral = body.model_to_world * limb.stance_contact;
				PR_EXPECT(limb.state == EFootState::Stance);
				PR_EXPECT(Length((limb.ground - neutral).w0()) <= 0.15f * walk.stride + 1e-4f);
			}
		}
		PRUnitTestMethod(StoppingSettles, Quick)
		{
			// After walking then stopping, the feet step back beneath the body and the cycle stops
			auto rig = TestRig();
			auto gait = TestGait();
			auto const& walk = gait.families[0].cycles[0];
			auto loco = Locomotion(rig, gait);
			auto ground = TestGround();
			auto dt = 1.0f / 60;
			auto body = BodyState{ .velocity = v4(0, -walk.speed, 0, 0) };
			for (int i = 0; i != 50; ++i)
			{
				body.model_to_world.pos += body.velocity * dt;
				loco.Step(dt, body, ground);
			}
			body.velocity = v4::Zero();
			for (int i = 0; i != 300; ++i)
				loco.Step(dt, body, ground);

			auto phase = loco.phase();
			loco.Step(dt, body, ground);
			PR_EXPECT(loco.phase() == phase);
			for (auto const& limb : loco.limbs())
			{
				auto neutral = body.model_to_world * limb.stance_contact;
				PR_EXPECT(limb.state == EFootState::Stance);
				PR_EXPECT(Length((limb.ground - neutral).w0()) <= 0.15f * walk.stride + 1e-4f);
			}
		}
		PRUnitTestMethod(BriefSupportLossKeepsFeetPlanted, Quick)
		{
			// A walking body that loses support for single steps keeps its planted feet fixed, but a sustained loss lifts every foot into the air
			auto rig = TestRig();
			auto gait = TestGait();
			auto const& walk = gait.families[0].cycles[0];
			auto loco = Locomotion(rig, gait);
			auto ground = TestGround();
			auto dt = 1.0f / 60;
			auto body = BodyState{ .velocity = v4(0, -walk.speed, 0, 0) };
			loco.Step(0, body, ground);
			auto previous = std::vector<LimbState>();
			for (int i = 0; i != 120; ++i)
			{
				// Drop support on every fourth step
				previous.assign(loco.limbs().begin(), loco.limbs().end());
				body.model_to_world.pos += body.velocity * dt;
				body.supported = i % 4 != 3;
				loco.Step(dt, body, ground);
				for (size_t l = 0; l != previous.size(); ++l)
				{
					auto const& limb = loco.limbs()[l];
					PR_EXPECT(limb.state != EFootState::Air);
					if (limb.state == EFootState::Stance && previous[l].state == EFootState::Stance)
						PR_EXPECT(FEqlAbsolute(limb.foot, previous[l].foot, 1e-6f));
				}
			}

			// A loss that lasts longer than the delay is a fall
			body.supported = false;
			for (int i = 0; i != 10; ++i)
				loco.Step(dt, body, ground);

			for (auto const& limb : loco.limbs())
				PR_EXPECT(limb.state == EFootState::Air);
		}
		PRUnitTestMethod(SlopePitchesBody, Quick)
		{
			// Walking across ground that falls away ahead (-Y is downhill when the slope is positive), then standing, the supporting feet
			// rest on the ground and the chest drops
			auto rig = TestRig();
			auto gait = TestGait();
			auto loco = Locomotion(rig, gait);
			auto ground = TestGround(0.2f);
			auto dt = 1.0f / 60;
			auto body = BodyState{ .velocity = v4(gait.families[0].cycles[0].speed, 0, 0, 0) };
			for (int i = 0; i != 60; ++i)
			{
				body.model_to_world.pos += body.velocity * dt;
				loco.Step(dt, body, ground);
			}
			body.velocity = v4::Zero();
			for (int i = 0; i != 180; ++i)
				loco.Step(dt, body, ground);

			for (auto const& limb : loco.limbs())
			{
				auto contact = body.model_to_world * (loco.pose().model[rig.contacts[limb.contact].bone] * rig.contacts[limb.contact].offset);
				PR_EXPECT(FEqlAbsolute(contact.z, 0.2f * contact.y, 1e-3f));
			}
			auto chest = rig.BoneIndex("chest");
			PR_EXPECT(loco.pose().model[chest].pos.z < rig.rest_model[chest].pos.z - 0.05f);
		}
		PRUnitTestMethod(SolesAndDigitsLieOnSlope, Quick)
		{
			// A foot with three toes, the middle one curled up in the rest pose, stands on a slope. The sole faces along the ground's normal
			// and every toe tip touches the ground.
			auto desc = TestRigDesc();
			auto foot = 8;
			auto foot_model = xform::Identity();
			for (auto b = foot; b != -1; b = desc.bones[b].parent)
				foot_model = desc.bones[b].rest * foot_model;

			auto add_toe = [&](char const* name, v4 head, v4 tip)
			{
				// Each toe is one bone hanging from the foot, with a contact at its tip
				auto dir = tip - head;
				auto model = xform(head, quat(v4::YAxis(), Normalise(dir)));
				desc.bones.push_back(Bone{ .name = name, .parent = foot, .rest = Invert(foot_model) * model, .length = Length(dir) });
				auto bone = static_cast<int>(desc.bones.size()) - 1;
				desc.chains.push_back(Chain{ .role = EChainRole::Digit, .side = ESide::Left, .bones = { bone } });
				desc.contacts.push_back(Contact{ .name = std::string(name) + ".tip", .bone = bone, .offset = v4(0, Length(dir), 0, 1), .normal = Invert(model) * v4(0, 0, -1, 0), .kind = EContactKind::Sole });
			};
			add_toe("toe.0.L", v4(0.15f, -0.2f, 0, 1), v4(0.1f, -0.3f, 0, 1));
			add_toe("toe.1.L", v4(0.2f, -0.2f, 0, 1), v4(0.2f, -0.3f, 0.05f, 1));
			add_toe("toe.2.L", v4(0.25f, -0.2f, 0, 1), v4(0.3f, -0.3f, 0, 1));
			auto rig = Rig(desc);

			// Stand still on the slope until the feet settle
			auto gait = TestGait();
			auto loco = Locomotion(rig, gait);
			auto ground = TestGround(0.2f);
			auto normal = Normalise(v4(0, -0.2f, 1, 0));
			auto dt = 1.0f / 60;
			auto body = BodyState{};
			for (int i = 0; i != 180; ++i)
				loco.Step(dt, body, ground);

			auto const& leg = loco.limbs()[0];
			PR_EXPECT(leg.digits.size() == 3);
			PR_EXPECT(FEqlAbsolute(Rotate(loco.pose().model[foot].rot, leg.sole_up), normal, 1e-3f));
			for (auto const& contact : rig.contacts)
			{
				if (contact.name.ends_with(".tip"))
				{
					auto tip = loco.pose().model[contact.bone] * contact.offset;
					PR_EXPECT(FEqlAbsolute(Dot(tip.w0(), normal), 0.0f, 1e-3f));
				}
			}
		}
		PRUnitTestMethod(ModelTransformsAreCurrent, Quick)
		{
			// While walking on a slope, every bone's model transform after each step matches its local transform under its parent's model transform,
			// including a digit under the foot and the tail
			auto desc = TestRigDesc();
			auto foot = 8;
			auto foot_model = xform::Identity();
			for (auto b = foot; b != -1; b = desc.bones[b].parent)
				foot_model = desc.bones[b].rest * foot_model;

			auto toe_model = xform(v4(0.2f, -0.2f, 0, 1), quat(v4::YAxis(), v4(0, -1, 0, 0)));
			desc.bones.push_back(Bone{ .name = "toe.L", .parent = foot, .rest = Invert(foot_model) * toe_model, .length = 0.1f });
			desc.chains.push_back(Chain{ .role = EChainRole::Digit, .side = ESide::Left, .bones = { static_cast<int>(desc.bones.size()) - 1 } });
			auto rig = Rig(desc);

			auto gait = TestGait();
			auto const& walk = gait.families[0].cycles[0];
			auto loco = Locomotion(rig, gait);
			auto ground = TestGround(0.2f);
			auto dt = 1.0f / 60;
			auto body = BodyState{ .velocity = v4(0, -walk.speed, 0, 0) };
			for (int i = 0; i != 120; ++i)
			{
				// Compare each bone with a recompute from its parent
				body.model_to_world.pos += body.velocity * dt;
				loco.Step(dt, body, ground);
				auto const& pose = loco.pose();
				for (int b = 0, bend = static_cast<int>(rig.bones.size()); b != bend; ++b)
				{
					auto parent = rig.bones[b].parent;
					auto expected = parent < 0 ? pose.local[b] : pose.model[parent] * pose.local[b];
					PR_EXPECT(FEqlAbsolute(pose.model[b].pos, expected.pos, 1e-4f) && FEqlOrientation(pose.model[b].rot, expected.rot, 1e-3f));
				}
			}
		}
		PRUnitTestMethod(HipHeightFollowsLegs, Quick)
		{
			// The legs carry the hip joint at the cycles' hip height, as a fraction of the leg's reach: the slowest cycle's height when standing,
			// and the fastest cycle's height at its speed. The feet stay on the ground.
			auto rig = TestRig();
			auto gait = TestGait();
			auto& quad = gait.families[0];
			quad.cycles[0].hip_height = 0.5f;
			quad.cycles[1].hip_height = 0.7f;
			auto loco = Locomotion(rig, gait);
			auto ground = TestGround();
			auto thigh = rig.BoneIndex("thigh.L");
			auto reach = loco.limbs()[0].reach;
			auto dt = 1.0f / 60;
			auto body = BodyState{};
			for (int i = 0; i != 60; ++i)
				loco.Step(dt, body, ground);

			PR_EXPECT(FEqlAbsolute(loco.pose().model[thigh].pos.z, 0.5f * reach, 1e-3f));

			body.velocity = v4(0, -quad.cycles[1].speed, 0, 0);
			for (int i = 0; i != 120; ++i)
			{
				body.model_to_world.pos += body.velocity * dt;
				loco.Step(dt, body, ground);
			}
			PR_EXPECT(FEqlAbsolute(loco.pose().model[thigh].pos.z, 0.7f * reach, 1e-2f));
			for (auto const& limb : loco.limbs())
			{
				if (limb.state == EFootState::Stance)
					PR_EXPECT(FEqlAbsolute(limb.ground.z, 0.0f, 1e-5f));
			}
		}
		PRUnitTestMethod(WallWalkingPlantsFeetOnWall, Quick)
		{
			// A body on a vertical wall (the ground is x < 0), with its up along +X, walks along the wall and then stands. The feet rest on the wall.
			auto rig = TestRig();
			auto gait = TestGait();
			auto loco = Locomotion(rig, gait);
			auto ground = TestGround(v4::XAxis());
			auto dt = 1.0f / 60;
			auto body = BodyState{ .model_to_world = xform(v4::Origin(), quat(v4::ZAxis(), v4::XAxis())), .velocity = v4(0, -gait.families[0].cycles[0].speed, 0, 0) };
			for (int i = 0; i != 60; ++i)
			{
				body.model_to_world.pos += body.velocity * dt;
				loco.Step(dt, body, ground);
				for (auto const& limb : loco.limbs())
				{
					if (limb.state == EFootState::Stance)
						PR_EXPECT(FEqlAbsolute(limb.ground.x, 0.0f, 1e-4f));
				}
			}
			body.velocity = v4::Zero();
			for (int i = 0; i != 180; ++i)
				loco.Step(dt, body, ground);

			for (auto const& limb : loco.limbs())
			{
				auto contact = body.model_to_world * (loco.pose().model[rig.contacts[limb.contact].bone] * rig.contacts[limb.contact].offset);
				PR_EXPECT(limb.state == EFootState::Stance);
				PR_EXPECT(FEqlAbsolute(contact.x, 0.0f, 1e-3f));
			}
		}
		PRUnitTestMethod(FallingSpreadsLimbs, Quick)
		{
			// A body that stays unsupported spreads its feet out to its sides, and folds them back to the ground after landing
			auto rig = TestRig();
			auto gait = TestGait();
			auto loco = Locomotion(rig, gait);
			auto ground = TestGround();
			auto dt = 1.0f / 60;
			auto body = BodyState{ .supported = false };
			for (int i = 0; i != 60; ++i)
				loco.Step(dt, body, ground);

			for (auto const& limb : loco.limbs())
			{
				auto contact = loco.pose().model[rig.contacts[limb.contact].bone] * rig.contacts[limb.contact].offset;
				PR_EXPECT(limb.state == EFootState::Air);
				PR_EXPECT(Abs(contact.x) > Abs(limb.stance_contact.x) + 0.1f * limb.reach);
				PR_EXPECT(contact.z > limb.stance_contact.z + 0.1f * limb.reach);
			}

			body.supported = true;
			for (int i = 0; i != 180; ++i)
				loco.Step(dt, body, ground);

			for (auto const& limb : loco.limbs())
			{
				PR_EXPECT(limb.state == EFootState::Stance);
				PR_EXPECT(FEqlAbsolute(limb.ground.z, 0.0f, 1e-4f));
			}
		}
		PRUnitTestMethod(BodyMotionFollowsSpeed, Quick)
		{
			// The walk cycle sways the chest sideways and bobs the hips, but only while moving
			auto rig = TestRig();
			auto gait = TestGait();
			auto loco = Locomotion(rig, gait);
			auto ground = TestGround();
			auto chest = rig.BoneIndex("chest");
			auto hips = rig.BoneIndex("hips");
			auto dt = 1.0f / 60;
			auto body = BodyState{ .velocity = v4(0, -gait.families[0].cycles[0].speed, 0, 0) };
			for (int i = 0; i != 60; ++i)
			{
				body.model_to_world.pos += body.velocity * dt;
				loco.Step(dt, body, ground);
			}

			// Over the next cycles the chest swings to both sides and the hips rise and fall
			auto sway = v2(0, 0);
			auto bob = v2(1e10f, -1e10f);
			for (int i = 0; i != 120; ++i)
			{
				body.model_to_world.pos += body.velocity * dt;
				loco.Step(dt, body, ground);
				auto x = loco.pose().model[chest].pos.x;
				auto z = loco.pose().model[hips].pos.z;
				sway = v2(std::min(sway.x, x), std::max(sway.y, x));
				bob = v2(std::min(bob.x, z), std::max(bob.y, z));
			}
			PR_EXPECT(sway.x < -0.02f && sway.y > 0.02f);
			PR_EXPECT(bob.y - bob.x > 0.02f);

			// Standing still, the motion dies away to the stance
			body.velocity = v4::Zero();
			for (int i = 0; i != 300; ++i)
				loco.Step(dt, body, ground);

			PR_EXPECT(FEqlAbsolute(loco.pose().model[chest].pos.x, 0.0f, 1e-3f));
		}
		PRUnitTestMethod(SpineSwaysWithLimbs, Quick)
		{
			// Walking straight, the pelvis turns with the leg and the chest with the arm, half a cycle apart, so they turn in opposite directions.
			// Each girdle moves its limb's side forward when the foot lands. Standing still, the sway dies away.
			auto rig = TestRig();
			auto gait = TestGait();
			auto& walk = gait.families[0].cycles[0];
			walk.motion.clear();
			auto loco = Locomotion(rig, gait);
			auto ground = TestGround();
			auto dt = 1.0f / 60;
			auto body = BodyState{ .velocity = v4(0, -walk.speed, 0, 0) };

			// The pelvis and chest bones point forward (-Y), so a turn by 'a' about +Z points them along (sin a, -cos a)
			auto yaw = [](xform const& frame)
			{
				auto dir = Rotate(frame.rot, v4::YAxis());
				return std::atan2(dir.x, -dir.y);
			};
			for (int i = 0; i != 120; ++i)
			{
				body.model_to_world.pos += body.velocity * dt;
				loco.Step(dt, body, ground);
			}

			// The leg is on the +X side and lands at phase 0; the arm lands half a cycle later
			for (int i = 0; i != 60; ++i)
			{
				body.model_to_world.pos += body.velocity * dt;
				loco.Step(dt, body, ground);
				auto expected = walk.spine_sway * std::cos(math::constants<float>::tau * loco.phase());
				PR_EXPECT(FEqlAbsolute(yaw(loco.targets()[0].base), -expected, 5e-3f));
				PR_EXPECT(FEqlAbsolute(yaw(loco.targets()[0].frame), +expected, 5e-3f));
			}

			// Standing still, the sway dies away
			body.velocity = v4::Zero();
			for (int i = 0; i != 300; ++i)
				loco.Step(dt, body, ground);

			PR_EXPECT(FEqlAbsolute(yaw(loco.targets()[0].base), 0.0f, 1e-3f));
			PR_EXPECT(FEqlAbsolute(yaw(loco.targets()[0].frame), 0.0f, 1e-3f));
		}
		PRUnitTestMethod(BipedShiftsWeightAndSwingsArms, Quick)
		{
			// Walking on the hind legs, the pelvis and chest move sideways over the planted leg, most strongly at the middle of its stance, and
			// the hanging arm swings about its shoulder against the leg on its side. Standing still, both die away.
			auto rig = TestRig();
			auto gait = TestGait();
			auto biped = FamilyIndex(gait, "bipedal");
			auto const& walk = gait.families[biped].cycles[0];
			auto const& leg = walk.footfalls[0];
			auto loco = Locomotion(rig, gait);
			auto ground = TestGround();
			auto dt = 1.0f / 60;
			auto body = BodyState{ .velocity = v4(0, -walk.speed, 0, 0), .gravity = v4(0, 0, -9.8f, 0) };
			loco.RequestFamily(biped, 0.5f);
			for (int i = 0; i != 120; ++i)
			{
				body.model_to_world.pos += body.velocity * dt;
				loco.Step(dt, body, ground);
			}
			PR_EXPECT(loco.family_settled() && loco.family() == biped);

			// The arm hangs straight down from its shoulder at (0.2,-0.9,1) to the hand at (0.2,-0.9,0), so turning it by 'a' about +X moves
			// the hand to y = -0.9 + sin(a)
			auto const& arm = loco.limbs()[1];
			auto contact_x = loco.limbs()[0].stance_contact.x;
			for (int i = 0; i != 60; ++i)
			{
				body.model_to_world.pos += body.velocity * dt;
				loco.Step(dt, body, ground);
				auto tau = math::constants<float>::tau;
				auto shift = walk.weight_shift * contact_x * std::cos(tau * (loco.phase() - leg.touchdown - 0.5f * leg.duty));
				auto swing = walk.arm_swing * std::cos(tau * (loco.phase() - leg.touchdown));
				PR_EXPECT(FEqlAbsolute(loco.targets()[0].base.pos.x, shift, 5e-3f));
				PR_EXPECT(FEqlAbsolute(loco.targets()[0].frame.pos.x, shift, 5e-3f));
				PR_EXPECT(FEqlAbsolute(loco.targets()[arm.chain].frame.pos.y, -0.9f + std::sin(swing), 5e-3f));
			}

			// Standing still, the body returns over the midline and the arm hangs straight
			body.velocity = v4::Zero();
			for (int i = 0; i != 300; ++i)
				loco.Step(dt, body, ground);

			PR_EXPECT(FEqlAbsolute(loco.targets()[0].base.pos.x, 0.0f, 1e-3f));
			PR_EXPECT(FEqlAbsolute(loco.targets()[arm.chain].frame.pos.y, -0.9f, 1e-3f));
		}
		PRUnitTestMethod(SpineLeadsTurns, Quick)
		{
			// Turning on the spot to the left (+Z), the chest turns into the turn and the pelvis away from it. They straighten once the turn stops.
			auto rig = TestRig();
			auto gait = TestGait();
			for (auto& cycle : gait.families[0].cycles)
			{
				cycle.motion.clear();
				cycle.spine_sway = 0.0f;
			}
			auto loco = Locomotion(rig, gait);
			auto ground = TestGround();
			auto dt = 1.0f / 60;
			auto body = BodyState{ .angular_velocity = v4(0, 0, 1.0f, 0) };
			auto yaw = [](xform const& frame)
			{
				auto dir = Rotate(frame.rot, v4::YAxis());
				return std::atan2(dir.x, -dir.y);
			};
			for (int i = 0; i != 120; ++i)
			{
				body.model_to_world.rot = Normalise(quat(v4::ZAxis(), body.angular_velocity.z * dt) * body.model_to_world.rot);
				loco.Step(dt, body, ground);
			}
			PR_EXPECT(yaw(loco.targets()[0].frame) > 0.2f);
			PR_EXPECT(yaw(loco.targets()[0].base) < -0.2f);

			body.angular_velocity = v4::Zero();
			for (int i = 0; i != 300; ++i)
				loco.Step(dt, body, ground);

			PR_EXPECT(FEqlAbsolute(yaw(loco.targets()[0].base), 0.0f, 1e-3f));
			PR_EXPECT(FEqlAbsolute(yaw(loco.targets()[0].frame), 0.0f, 1e-3f));
		}
		PRUnitTestMethod(SuddenTurnsStepTwistedFeet, Quick)
		{
			// A body that turns suddenly while both feet are planted lifts one twisted foot out of turn at once, keeping the other planted for support.
			// Once the body stands still, the feet settle square beneath it, including after a turn too small to strain them.
			auto rig = TestRig();
			auto gait = TestGait();
			auto const& walk = gait.families[0].cycles[0];
			auto loco = Locomotion(rig, gait);
			auto ground = TestGround();
			auto dt = 1.0f / 60;
			auto body = BodyState{ .velocity = v4(0, -walk.speed, 0, 0) };
			loco.Step(0, body, ground);
			auto rest = std::vector<quat>{};
			for (auto const& limb : loco.limbs())
				rest.push_back(limb.foot.rot);

			auto twist = [&](int l)
			{
				// The foot's yaw, about world up, away from its rest orientation carried round with the body
				auto rel = loco.limbs()[l].foot.rot * ~(body.model_to_world.rot * rest[l]);
				return std::abs(2.0f * std::atan2(rel.w < 0 ? -rel.z : rel.z, std::abs(rel.w)));
			};
			auto planted = [&]
			{
				// True while every foot is on the ground
				return std::all_of(loco.limbs().begin(), loco.limbs().end(), [](LimbState const& limb) { return limb.state == EFootState::Stance; });
			};

			// Walk until both feet are planted, then turn the body sharply in one step
			for (int i = 0; i != 60 || !planted(); ++i)
			{
				body.model_to_world.pos += body.velocity * dt;
				loco.Step(dt, body, ground);
			}
			body.model_to_world.rot = Normalise(quat(v4::ZAxis(), 0.8f) * body.model_to_world.rot);
			loco.Step(dt, body, ground);

			auto swinging = 0;
			for (auto const& limb : loco.limbs())
				swinging += limb.state == EFootState::Swing ? 1 : 0;

			PR_EXPECT(swinging == 1);

			// Stand still until the feet settle
			body.velocity = v4::Zero();
			for (int i = 0; i != 600; ++i)
				loco.Step(dt, body, ground);

			for (int l = 0, lend = static_cast<int>(loco.limbs().size()); l != lend; ++l)
			{
				PR_EXPECT(loco.limbs()[l].state == EFootState::Stance);
				PR_EXPECT(twist(l) <= 0.2f + 1e-3f);
			}

			// A standing body that turns a little on the spot steps its turned feet square again
			body.model_to_world.rot = Normalise(quat(v4::ZAxis(), 0.3f) * body.model_to_world.rot);
			for (int i = 0; i != 600; ++i)
				loco.Step(dt, body, ground);

			for (int l = 0, lend = static_cast<int>(loco.limbs().size()); l != lend; ++l)
			{
				PR_EXPECT(loco.limbs()[l].state == EFootState::Stance);
				PR_EXPECT(twist(l) <= 0.2f + 1e-3f);
			}
		}
		PRUnitTestMethod(FamilyChangesWalkingLimbs, Quick)
		{
			// Changing from the quadruped to the bipedal family fades the arm's support out, after which it hangs in the guide pose and only
			// the leg steps
			auto rig = TestRig();
			auto gait = TestGait();
			auto loco = Locomotion(rig, gait);
			auto ground = TestGround();
			auto dt = 1.0f / 60;
			auto body = BodyState{ .velocity = v4(0, -gait.families[0].cycles[0].speed, 0, 0), .gravity = v4(0, 0, -9.8f, 0) };
			loco.Step(0, body, ground);
			PR_EXPECT(loco.limbs().size() == 2 && loco.limbs()[1].support == 1.0f);

			loco.RequestFamily(FamilyIndex(gait, "bipedal"), 0.5f);
			PR_EXPECT(loco.family() == 0);
			PR_EXPECT(!loco.family_settled());
			for (int i = 0; i != 15; ++i)
			{
				body.model_to_world.pos += body.velocity * dt;
				loco.Step(dt, body, ground);
			}
			PR_EXPECT(loco.family() == 1);
			PR_EXPECT(!loco.family_settled());
			auto const& arm = loco.limbs()[1];
			PR_EXPECT(arm.support > 0.0f && arm.support < 1.0f);

			for (int i = 0; i != 60; ++i)
			{
				body.model_to_world.pos += body.velocity * dt;
				loco.Step(dt, body, ground);
			}
			PR_EXPECT(loco.family_settled());
			PR_EXPECT(arm.support == 0.0f && arm.state == EFootState::Stance);
			PR_EXPECT(loco.limbs()[0].support == 1.0f);

			// Standing still, the hanging hand returns to its place in the bipedal stance, which is the rest pose
			body.velocity = v4::Zero();
			for (int i = 0; i != 300; ++i)
				loco.Step(dt, body, ground);

			auto hand = rig.BoneIndex("hand.L");
			PR_EXPECT(FEqlAbsolute(loco.pose().model[hand].pos, rig.rest_model[hand].pos, 1e-3f));
		}
		PRUnitTestMethod(FamilySlopeLimit, Quick)
		{
			// The bipedal family is refused without gravity and on ground steeper than its slope limit, where the character falls back to the
			// quadruped family. It is used again once the ground is level enough, while the request stands.
			auto rig = TestRig();
			auto gait = TestGait();
			auto loco = Locomotion(rig, gait);
			auto biped = FamilyIndex(gait, "bipedal");
			auto limit = gait.families[biped].max_slope;
			auto dt = 1.0f / 60;
			auto level = TestGround();
			auto steep = TestGround(std::tan(limit + 0.1f));
			auto body = BodyState{};
			loco.RequestFamily(biped, 0.5f);
			loco.Step(dt, body, level);
			PR_EXPECT(loco.family() == 0);

			body.gravity = v4(0, 0, -9.8f, 0);
			loco.Step(dt, body, level);
			PR_EXPECT(loco.family() == biped);

			loco.Step(dt, body, steep);
			PR_EXPECT(loco.family() == 0);

			// A request that the ground refuses still settles, in the family that the ground allows
			for (int i = 0; i != 60; ++i)
				loco.Step(dt, body, steep);

			PR_EXPECT(loco.family_settled() && loco.family() == 0);
			// Ground just inside the limit does not bring the bipedal family back, because changing family needs a margin
			auto inside = TestGround(std::tan(limit - 0.01f));
			loco.Step(dt, body, inside);
			PR_EXPECT(loco.family() == 0);

			loco.Step(dt, body, level);
			PR_EXPECT(loco.family() == biped);
		}
		PRUnitTestMethod(LookFadesInAndOut, Quick)
		{
			// The head turns to face a look point, then back to rest
			auto rig = TestRig();
			auto loco = Locomotion(rig, TestGait());
			auto ground = TestGround();
			auto head = rig.BoneIndex("head");
			auto const& neck = rig.chains[1];
			auto facing = [&]
			{
				// The direction the head faces, from its rotation away from rest
				return Rotate(loco.pose().model[head].rot * ~rig.rest_model[head].rot, neck.forward);
			};

			auto look = v4(3, -1.1f, 1.2f, 1);
			loco.SetLook(look, 0.25f);
			for (int i = 0; i != 60; ++i)
				loco.Step(1.0f / 60, BodyState{}, ground);

			PR_EXPECT(Dot(facing(), Normalise(look - loco.pose().model[head].pos)) > 0.95f);

			// A new look point moves the gaze there smoothly rather than at once
			auto before = facing();
			auto moved = v4(3, 1.1f, 1.2f, 1);
			loco.SetLook(moved, 0.25f);
			loco.Step(1.0f / 60, BodyState{}, ground);
			PR_EXPECT(Dot(facing(), before) > 0.99f);
			for (int i = 0; i != 60; ++i)
				loco.Step(1.0f / 60, BodyState{}, ground);

			PR_EXPECT(Dot(facing(), Normalise(moved - loco.pose().model[head].pos)) > 0.95f);

			loco.SetLook(std::nullopt, 0.25f);
			for (int i = 0; i != 60; ++i)
				loco.Step(1.0f / 60, BodyState{}, ground);

			PR_EXPECT(Dot(facing(), neck.forward) > 0.999f);
		}
		PRUnitTestMethod(HandsReachForGrasps, Quick)
		{
			// Standing on its hind legs, a hand moves its palm onto a grasp facing the grasp's direction. A grasp beyond the arm's reach makes the body
			// stoop just enough, with the foot kept planted, and letting go returns the body and the hand to where they were.
			auto rig = TestRig();
			auto gait = TestGait();
			auto biped = FamilyIndex(gait, "bipedal");
			auto loco = Locomotion(rig, gait);
			auto ground = TestGround();
			auto dt = 1.0f / 60;
			auto body = BodyState{ .gravity = v4(0, 0, -9.8f, 0) };
			loco.RequestFamily(biped, 0.25f);
			for (int i = 0; i != 120; ++i)
				loco.Step(dt, body, ground);

			PR_EXPECT(loco.family_settled() && loco.family() == biped);
			auto rest = loco.pose().model;

			// The hand holds at its hold frame, whose palm faces away from the limb's sole normal. The body is at the origin, so model space is world space.
			auto const& arm = loco.limbs()[1];
			auto hand = rig.chains[arm.chain].bones.back();
			auto foot = rig.chains[loco.limbs()[0].chain].bones.back();
			PR_EXPECT(arm.hold.has_value());
			auto palm_point = [&] { return (loco.pose().model[hand] * *arm.hold).pos; };
			auto palm_facing = [&] { return Rotate(loco.pose().model[hand].rot, -arm.sole_up); };
			auto finger_pointing = [&] { return Rotate(loco.pose().model[hand].rot, v4::YAxis()); };

			// A grasp within reach needs no stoop, and the hand turns so its fingers point along the grasp's finger direction
			auto within = TestGrasp(v4(0.2f, -1.3f, 0.5f, 1), v4(-1, 0, 0, 0), v4(0, -1, 0, 0));
			loco.SetReach(ESide::Left, within, 0.25f);
			for (int i = 0; i != 60; ++i)
				loco.Step(dt, body, ground);

			PR_EXPECT(FEqlAbsolute(palm_point(), within.frame.pos, 1e-2f));
			PR_EXPECT(Dot(palm_facing(), v4(-1, 0, 0, 0)) > 0.99f);
			PR_EXPECT(Dot(finger_pointing(), v4(0, -1, 0, 0)) > 0.9f);
			PR_EXPECT(loco.stoop() == 0.0f);

			// A grasp near the ground beyond the arm's reach lowers the body, with the foot where it was
			auto low = TestGrasp(v4(0.2f, -1.3f, 0.02f, 1), v4(-1, 0, 0, 0), v4(0, -1, 0, 0));
			loco.SetReach(ESide::Left, low, 0.25f);
			for (int i = 0; i != 120; ++i)
				loco.Step(dt, body, ground);

			PR_EXPECT(loco.stoop() > 0.01f && loco.stoop() < 0.5f);
			PR_EXPECT(loco.targets()[0].base.pos.z < rest[rig.chains[0].bones.front()].pos.z - 0.01f);
			PR_EXPECT(FEqlAbsolute(palm_point(), low.frame.pos, 1e-2f));
			PR_EXPECT(FEqlAbsolute(loco.pose().model[foot].pos, rest[foot].pos, 1e-3f));

			// Letting go returns to the pose before the reach
			loco.SetReach(ESide::Left, std::nullopt, 0.25f);
			for (int i = 0; i != 180; ++i)
				loco.Step(dt, body, ground);

			PR_EXPECT(loco.stoop() < 1e-3f);
			for (int b = 0, bend = static_cast<int>(rig.bones.size()); b != bend; ++b)
				PR_EXPECT(FEqlAbsolute(loco.pose().model[b].pos, rest[b].pos, 2e-3f));
		}
		PRUnitTestMethod(GraspingElbowsStayOutsideTorso, Quick)
		{
			// A hand that grasps a point close in front of the body keeps its palm on the grasp, while its elbow stays outside the capsule around
			// the spine that reaches the arm's root in the rest pose. The test rig's arm root is 0.2 from its spine.
			auto rig = TestRig();
			auto gait = TestGait();
			auto loco = Locomotion(rig, gait);
			auto ground = TestGround();
			auto dt = 1.0f / 60;
			auto body = BodyState{ .gravity = v4(0, 0, -9.8f, 0) };
			loco.RequestFamily(FamilyIndex(gait, "bipedal"), 0.25f);
			for (int i = 0; i != 120; ++i)
				loco.Step(dt, body, ground);

			// Grasp just beside the chest, nearer the midline than the arm's root
			auto const& arm = loco.limbs()[1];
			auto const& bones = rig.chains[arm.chain].bones;
			auto spine_a = loco.pose().model[1].pos;
			auto spine_b = loco.pose().Tip(rig, 3);
			auto grasp = TestGrasp(Lerp(spine_a, spine_b, 0.6f) + v4(0.1f, -0.25f, 0, 0), v4(-1, 0, 0, 0), v4(0, -1, 0, 0));
			loco.SetReach(ESide::Left, grasp, 0.25f);
			for (int i = 0; i != 60; ++i)
				loco.Step(dt, body, ground);

			// Measure the elbow against the posed spine
			spine_a = loco.pose().model[1].pos;
			spine_b = loco.pose().Tip(rig, 3);
			auto elbow = loco.pose().model[bones[1]].pos;
			auto ab = spine_b - spine_a;
			auto t = Clamp(Dot(elbow - spine_a, ab) / LengthSq(ab), 0.0f, 1.0f);
			PR_EXPECT(Length(elbow - (spine_a + ab * t)) >= 0.2f - 1e-3f);
			PR_EXPECT(FEqlAbsolute((loco.pose().model[bones[2]] * *arm.hold).pos, grasp.frame.pos, 1e-2f));
		}
		PRUnitTestMethod(GraspWrapCurlsDigits, Quick)
		{
			// A hand with two-bone fingers grasps the same point with and without a wrap radius. With one, every finger tip turns in towards the palm.
			auto desc = TestRigDesc();
			auto hand = 11;
			auto hand_model = xform::Identity();
			for (auto b = hand; b != -1; b = desc.bones[b].parent)
				hand_model = desc.bones[b].rest * hand_model;

			auto add_finger = [&](char const* name, float x)
			{
				// Each finger is two bones continuing from the hand's tip
				auto model0 = xform(v4(x, -1.0f, 0, 1), quat(v4::YAxis(), v4(0, -1, 0, 0)));
				auto model1 = xform(v4(x, -1.05f, 0, 1), model0.rot);
				desc.bones.push_back(Bone{ .name = std::string(name) + ".0", .parent = hand, .rest = Invert(hand_model) * model0, .length = 0.05f });
				auto b0 = static_cast<int>(desc.bones.size()) - 1;
				desc.bones.push_back(Bone{ .name = std::string(name) + ".1", .parent = b0, .rest = Invert(model0) * model1, .length = 0.05f });
				desc.chains.push_back(Chain{ .role = EChainRole::Digit, .side = ESide::Left, .bones = { b0, b0 + 1 } });
				return b0 + 1;
			};
			int const tips[] = { add_finger("finger.a.L", 0.18f), add_finger("finger.b.L", 0.22f) };
			auto rig = Rig(desc);

			// Hold the grasp until it settles, then measure how far each tip is towards the palm from the grip point, and how far it is outside the bar's skin
			struct Tip { float towards_palm; float outside_bar; };
			auto measure = [&](float wrap)
			{
				auto gait = TestGait();
				auto loco = Locomotion(rig, gait);
				auto ground = TestGround();
				auto dt = 1.0f / 60;
				auto body = BodyState{ .gravity = v4(0, 0, -9.8f, 0) };
				loco.RequestFamily(FamilyIndex(gait, "bipedal"), 0.25f);
				loco.SetReach(ESide::Left, TestGrasp(v4(0.2f, -1.3f, 0.5f, 1), v4(-1, 0, 0, 0), v4(0, -1, 0, 0), wrap), 0.25f);
				for (int i = 0; i != 120; ++i)
					loco.Step(dt, body, ground);

				auto const& arm = loco.limbs()[1];
				auto hold = loco.pose().model[hand] * *arm.hold;
				auto palm = Rotate(hold.rot, v4::XAxis());
				auto along = Rotate(hold.rot, v4::ZAxis());
				auto centre = hold.pos + palm * wrap;
				std::vector<Tip> d;
				for (auto tip : tips)
				{
					auto p = loco.pose().Tip(rig, tip);
					auto r = p - centre;
					d.push_back(Tip{
						.towards_palm = Dot(p - hold.pos, palm),
						.outside_bar = Length(r - along * Dot(r, along)) - wrap - arm.skin,
					});
				}
				return d;
			};

			// With a wrap radius the tips curl in until they touch the bar, or as near to it as they reach, without passing into it
			auto open = measure(0.0f);
			auto closed = measure(0.03f);
			for (int i = 0; i != 2; ++i)
			{
				PR_EXPECT(closed[i].towards_palm > open[i].towards_palm + 0.03f);
				PR_EXPECT(closed[i].outside_bar > -2e-3f && closed[i].outside_bar < 0.01f);
			}
		}
		PRUnitTestMethod(GraspWrapOpposesThumb, Quick)
		{
			// A hand with two fingers and a thumb grasps a bar. The thumb starts on the heel side of the palm, pointing mostly along the bar, so it is
			// found as the thumb. Gripping, it swings out of the palm and wraps over the bar towards the fingers until it touches the bar's skin.
			auto desc = TestRigDesc();
			auto hand = 11;
			auto hand_model = xform::Identity();
			for (auto b = hand; b != -1; b = desc.bones[b].parent)
				hand_model = desc.bones[b].rest * hand_model;

			auto add_digit = [&](char const* name, v4 base, v4 dir)
			{
				// Each digit is two bones continuing in a straight line
				auto model0 = xform(base, quat(v4::YAxis(), dir));
				auto model1 = xform(base + dir * 0.04f, model0.rot);
				desc.bones.push_back(Bone{ .name = std::string(name) + ".0", .parent = hand, .rest = Invert(hand_model) * model0, .length = 0.04f });
				auto b0 = static_cast<int>(desc.bones.size()) - 1;
				desc.bones.push_back(Bone{ .name = std::string(name) + ".1", .parent = b0, .rest = Invert(model0) * model1, .length = 0.04f });
				desc.chains.push_back(Chain{ .role = EChainRole::Digit, .side = ESide::Left, .bones = { b0, b0 + 1 } });
				return b0 + 1;
			};

			// In the rest pose the hold frame is at (0.2, -0.95, 0) with its palm normal along -Z, fingers along -Y, and the bar along -X
			add_digit("finger.a.L", v4(0.18f, -1.0f, 0, 1), v4(0, -1, 0, 0));
			add_digit("finger.b.L", v4(0.22f, -1.0f, 0, 1), v4(0, -1, 0, 0));
			auto thumb_base = v4(0.19f, -0.9f, 0, 1);
			auto thumb_tip = add_digit("thumb.L", thumb_base, Normalise(v4(-0.95f, -0.3f, 0, 0)));
			auto rig = Rig(desc);

			// Hold the grasp until it settles
			auto wrap = 0.03f;
			auto gait = TestGait();
			auto loco = Locomotion(rig, gait);
			auto ground = TestGround();
			auto dt = 1.0f / 60;
			auto body = BodyState{ .gravity = v4(0, 0, -9.8f, 0) };
			loco.RequestFamily(FamilyIndex(gait, "bipedal"), 0.25f);
			loco.SetReach(ESide::Left, TestGrasp(v4(0.2f, -1.3f, 0.5f, 1), v4(-1, 0, 0, 0), v4(0, -1, 0, 0), wrap), 0.25f);
			for (int i = 0; i != 120; ++i)
				loco.Step(dt, body, ground);

			// The thumb tip has moved from the heel side of the bar to its far side, towards the fingers, and rests on the bar's skin
			auto const& arm = loco.limbs()[1];
			PR_EXPECT(arm.thumb == static_cast<int>(rig.chains.size()) - 1);
			auto hold = loco.pose().model[hand] * *arm.hold;
			auto palm = Rotate(hold.rot, v4::XAxis());
			auto fingers = Rotate(hold.rot, v4::YAxis());
			auto along = Rotate(hold.rot, v4::ZAxis());
			auto centre = hold.pos + palm * wrap;
			auto tip = loco.pose().Tip(rig, thumb_tip);
			auto base = loco.pose().model[hand] * (Invert(hand_model) * thumb_base);
			auto r = tip - centre;
			PR_EXPECT(Dot(tip - base, fingers) > 0.03f);
			PR_EXPECT(Dot(tip - hold.pos, palm) > wrap);
			auto outside_bar = Length(r - along * Dot(r, along)) - wrap - arm.skin;
			PR_EXPECT(outside_bar > -2e-3f && outside_bar < 0.01f);
		}
		PRUnitTestMethod(BreathingSwellsTheChest, Quick)
		{
			// At the peak of a breath the chest bone has turned about its head so that its tip has moved out from the front of the body, which for
			// the test rig's level spine is down, and it is back where it started at the end of the breath
			auto rig = TestRig();
			auto still = Locomotion(rig, TestGait());
			auto breathing = Locomotion(rig, TestGait());
			auto ground = TestGround();
			auto dt = 1.0f / 60;
			auto tip = [&](Locomotion const& loco)
			{
				// The model-space tip of the chest bone (test rig bone 3)
				auto const& chest = loco.targets()[0].frame;
				return chest.pos + Rotate(chest.rot, v4::YAxis()) * rig.bones[3].length;
			};
			breathing.SetBreath(Breath{ .rate = 1.0f, .chest = 0.02f, .shoulders = 0.1f });
			for (int i = 0; i != 30; ++i)
			{
				still.Step(dt, BodyState{}, ground);
				breathing.Step(dt, BodyState{}, ground);
			}
			PR_EXPECT(FEqlAbsolute(breathing.targets()[0].frame.pos, still.targets()[0].frame.pos, 1e-4f));
			PR_EXPECT(FEqlAbsolute(tip(breathing) - tip(still), v4(0, 0, -0.02f, 0), 1e-3f));

			// The reported chest motion moves a point on the still chest to where the breathing chest has it
			PR_EXPECT(FEqlAbsolute(breathing.chest_motion() * tip(still), tip(breathing), 1e-4f));
			PR_EXPECT(FEqlAbsolute(still.chest_motion().pos, v4::Origin(), 1e-6f));

			for (int i = 0; i != 30; ++i)
			{
				still.Step(dt, BodyState{}, ground);
				breathing.Step(dt, BodyState{}, ground);
			}
			PR_EXPECT(FEqlAbsolute(tip(breathing), tip(still), 1e-4f));
		}
		PRUnitTestMethod(SwingingFeetMoveOutAndTurnFreely, Quick)
		{
			// Mid-swing, feet are further from the body's centre line than where they lift off and land, and turn freely with their limb.
			// Feet on the ground are not free to turn.
			auto rig = TestRig();
			auto gait = TestGait();
			auto const& walk = gait.families[0].cycles[0];
			auto loco = Locomotion(rig, gait);
			auto ground = TestGround();
			auto dt = 1.0f / 60;
			auto body = BodyState{ .velocity = v4(0, -walk.speed, 0, 0) };
			auto mid_swings = 0;
			for (int i = 0; i != 120; ++i)
			{
				body.model_to_world.pos += body.velocity * dt;
				loco.Step(dt, body, ground);
				for (auto const& limb : loco.limbs())
				{
					if (limb.state != EFootState::Swing)
					{
						PR_EXPECT(limb.free == 0.0f);
						continue;
					}
					if (limb.swing < 0.4f || limb.swing > 0.6f)
						continue;

					PR_EXPECT(std::abs(limb.foot.pos.x) > std::max(std::abs(limb.lift.pos.x), std::abs(limb.land.pos.x)) + 0.5f * limb.footfall.swing_out);
					PR_EXPECT(limb.free > 0.9f);
					++mid_swings;
				}
			}
			PR_EXPECT(mid_swings != 0);
		}
		PRUnitTestMethod(TailTrailsBehind, Quick)
		{
			// The test rig's tail is too short to reach flat ground from the hips, so it curves down towards it. With a raised ridge beneath the tail,
			// between the feet, the tail curves down onto the ridge behind the body when walking forward, and a high ridge makes it lie along the ridge.
			// In every case, the tail bends by no more than the bend limit at each joint, droops no more than the first bone's joint limits, never
			// flattens and then droops again in a hump, and the tail's skin contacts stay above the ground.
			struct RidgeGround : IGround
			{
				// Flat ground at height 0, with a ridge of height 'm_height' along the Y axis that is narrower than the stance
				float m_height;

				explicit RidgeGround(float height)
					: m_height(height)
				{
				}
				void Probe(std::span<GroundRay const> rays, std::span<GroundHit> hits) const override
				{
					// Only vertical rays are needed by the tail, so measure each ray's drop to the ground beneath its origin
					for (size_t i = 0; i != rays.size(); ++i)
					{
						auto const& ray = rays[i];
						auto height = std::abs(ray.origin.x) < 0.15f ? m_height : 0.0f;
						auto t = Clamp((ray.origin.z - height) / -ray.direction.z, 0.0f, ray.length + 1);
						hits[i] = t <= ray.length
							? GroundHit{ .point = ray.origin + ray.direction * t, .normal = v4::ZAxis(), .hit = true }
							: GroundHit{ .point = ray.origin + ray.direction * ray.length, .normal = -ray.direction, .hit = false };
					}
				}
			};

			auto rig = TestRig();
			auto gait = TestGait();
			auto const& walk = gait.families[0].cycles[0];
			auto const& tail = rig.chains[4];
			auto dt = 1.0f / 60;

			// The first tail bone can droop by up to 0.6 radians, and each tail bone has a skin contact beneath its middle. The tail tapers, so the
			// skin is shallower beneath each bone than the one before.
			auto depth = [](int k) { return 0.06f - 0.02f * k; };
			auto max_droop = 0.6f;
			for (int k = 0; k != static_cast<int>(tail.bones.size()); ++k)
			{
				auto b = tail.bones[k];
				rig.bones[b].limit.swing = { .min_x = -max_droop, .max_x = max_droop, .min_z = -max_droop, .max_z = max_droop };
				rig.contacts.push_back(Contact{ .name = rig.bones[b].name + ".skin", .bone = b, .offset = v4(0, 0.15f, -depth(k), 1), .normal = v4(0, 0, -1, 0), .kind = EContactKind::Tail });
			}

			for (auto ridge : { 0.0f, 0.7f, 0.85f })
			{
				auto loco = Locomotion(rig, gait);
				auto ground = RidgeGround(ridge);
				auto body = BodyState{ .velocity = v4(0, -walk.speed, 0, 0) };
				for (int i = 0; i != 120; ++i)
				{
					body.model_to_world.pos += body.velocity * dt;
					loco.Step(dt, body, ground);
				}

				// Check that the tail bends within the bend limit, runs behind the body, and keeps its skin above the ground
				auto count = static_cast<int>(tail.bones.size());
				auto joint = [&](int k) { return k != count ? loco.pose().model[tail.bones[k]].pos : loco.pose().Tip(rig, tail.bones.back()); };
				auto droop = [&](int k) { auto d = Normalise(joint(k + 1) - joint(k)); return std::asin(-d.z); };
				auto clearance = std::numeric_limits<float>::max();
				for (int k = 0; k != count; ++k)
				{
					PR_EXPECT(droop(k) < max_droop + 0.02f);
					PR_EXPECT(k == 0 || droop(k) < droop(k - 1) + 0.35f + 0.02f);
					PR_EXPECT(k == 0 || droop(k) > droop(k - 1) - 0.35f - 0.02f);
					PR_EXPECT(joint(k + 1).y > joint(k).y);
					PR_EXPECT(k == 0 || k == count - 1 || droop(k) > std::min(droop(k - 1), droop(k + 1)) - 0.02f);
					clearance = std::min(clearance, (loco.pose().model[tail.bones[k]] * v4(0, 0.15f, -depth(k), 1)).z - ridge);
				}
				PR_EXPECT(clearance > -0.01f);
				if (ridge == 0)
					PR_EXPECT(joint(count).z < joint(0).z - 0.3f);
				else
					PR_EXPECT(clearance < 0.01f);

				// The first bone bends down from the line of the spine, from the chest back through the pelvis, by no more than the bend limit
				auto spine = Normalise(loco.targets()[0].base.pos - loco.targets()[0].frame.pos);
				PR_EXPECT(droop(0) < std::asin(-spine.z) + 0.35f + 0.02f);
			}
		}
		// Each tail must use its own ground results, including after a restart.
		PRUnitTestMethod(IndependentTailProbes, Quick)
		{
			// A second, shorter tail stands over a raised shelf. Compare its tip with the same tail posed alone.
			auto desc = TestRigDesc();
			auto extra = desc.bones[12];
			extra.name = "short";
			extra.rest.pos.x -= 0.5f;
			extra.length = 0.5f;
			extra.limit.swing = { .min_x = -0.8f, .max_x = 0.8f, .min_z = -0.8f, .max_z = 0.8f };
			desc.bones.push_back(extra);
			desc.chains.push_back(Chain{ .role = EChainRole::Tail, .bones = { 15 } });
			auto both = Rig(desc);
			desc.chains.erase(desc.chains.begin() + 4);
			auto single = Rig(desc);
			auto pair = Locomotion(both, TestGait());
			auto alone = Locomotion(single, TestGait());

			// Offset the ground only under the short tail so reusing the first tail's hits would let it droop too far.
			struct Shelf : TestGround
			{
				// Put the shelf just below the short tail's base.
				void Probe(std::span<GroundRay const> rays, std::span<GroundHit> hits) const override
				{
					// Leave the walking limbs and the long tail on the flat plane.
					TestGround::Probe(rays, hits);
					for (size_t i = 0; i != rays.size(); ++i)
					{
						// Only the short tail reaches the shelf.
						if (rays[i].origin.x > 0.4f)
							hits[i] = GroundHit{ .point = v4(rays[i].origin.x, rays[i].origin.y, 0.9f, 1), .normal = v4::ZAxis(), .hit = true };
					}
				}
			} ground;
			for (int i = 0; i != 4; ++i)
			{
				// Restart with a different world origin to expose stale joint positions.
				if (i == 2)
				{
					// Both controllers lose their motion history together.
					pair.Restart();
					alone.Restart();
				}
				auto body = BodyState{};
				body.model_to_world.pos.y = i < 2 ? 0.0f : 5.0f;
				pair.Step(1.0f / 60, body, ground);
				alone.Step(1.0f / 60, body, ground);
				PR_EXPECT(FEqlAbsolute(pair.pose().Tip(both, 15), alone.pose().Tip(single, 15), 1e-5f));
				PR_EXPECT(pair.pose().Tip(both, 15).z > 0.89f);
			}
		}
		PRUnitTestMethod(TailWavesWithHips, Quick)
		{
			// Walking straight, the first tail bone turns with the swaying hips, and the sway travels down the tail, so the tip swings too and at
			// times bends the other way from the base
			auto rig = TestRig();
			auto gait = TestGait();
			auto const& walk = gait.families[0].cycles[0];
			auto const& tail = rig.chains[4];
			auto loco = Locomotion(rig, gait);
			auto ground = TestGround();
			auto dt = 1.0f / 60;
			auto body = BodyState{ .velocity = v4(0, -walk.speed, 0, 0) };

			// The tail points backwards (+Y), so a turn by 'a' about +Z points a bone across the ground along (-sin a, cos a)
			auto count = static_cast<int>(tail.bones.size());
			auto joint = [&](int k) { return k != count ? loco.pose().model[tail.bones[k]].pos : loco.pose().Tip(rig, tail.bones.back()); };
			auto heading = [&](int k) { auto d = joint(k + 1) - joint(k); return std::atan2(-d.x, d.y); };
			auto pelvis_yaw = [&] { auto d = Rotate(loco.targets()[0].base.rot, v4::YAxis()); return std::atan2(d.x, -d.y); };
			for (int i = 0; i != 120; ++i)
			{
				body.model_to_world.pos += body.velocity * dt;
				loco.Step(dt, body, ground);
			}

			// Over two cycles, compare the first bone with the hips, and record the swing of the last bone
			auto tip_lo = std::numeric_limits<float>::max();
			auto tip_hi = std::numeric_limits<float>::lowest();
			auto opposed = false;
			auto base_hi = 0.0f;
			for (int i = 0; i != 120; ++i)
			{
				body.model_to_world.pos += body.velocity * dt;
				loco.Step(dt, body, ground);
				auto tip = heading(count - 1);
				base_hi = std::max(base_hi, std::abs(heading(0)));
				tip_lo = std::min(tip_lo, tip);
				tip_hi = std::max(tip_hi, tip);
				opposed |= heading(0) * tip < -1e-4f;
				PR_EXPECT(FEqlAbsolute(heading(0), pelvis_yaw(), 0.02f));
			}
			PR_EXPECT(base_hi > 0.5f * walk.spine_sway);
			PR_EXPECT(tip_lo < -0.02f && tip_hi > 0.02f);
			PR_EXPECT(opposed);
		}
		PRUnitTestMethod(SwimmingWavesTheBody, Quick)
		{
			// A swimming body, held up by the water, never spreads its limbs as if falling. No limb walks, so every limb hangs. The body wave
			// swings the tail tip from side to side, further than the tail base, and the tail floats rather than curving down to the ground.
			// The strokes follow the stroke speed rather than the measured velocity, so a body held still in the water still waves. A swimmer that
			// is not stroking anywhere keeps stroking at its slowest cycle, so it waves too.
			auto rig = TestRig();
			auto gait = TestGait();
			auto swim = FamilyIndex(gait, "swim");
			auto const& glide = gait.families[swim].cycles.back();
			auto const& tail = rig.chains[4];
			auto ground = TestGround();
			auto dt = 1.0f / 60;
			for (auto stroke_speed : { glide.speed, 0.0f })
			{
				// Settle into the swim family
				auto loco = Locomotion(rig, gait);
				auto body = BodyState{ .supported = false, .stroke_speed = stroke_speed };
				loco.RequestFamily(swim, 0.5f);
				for (int i = 0; i != 120; ++i)
					loco.Step(dt, body, ground);

				PR_EXPECT(loco.family() == swim && loco.family_settled());

				// Over two cycles, record the sideways swing of the tail's base and tip
				auto tip_lo = std::numeric_limits<float>::max();
				auto tip_hi = std::numeric_limits<float>::lowest();
				auto base_hi = 0.0f;
				for (int i = 0; i != 120; ++i)
				{
					loco.Step(dt, body, ground);
					for (auto const& limb : loco.limbs())
						PR_EXPECT(limb.support == 0.0f && limb.state == EFootState::Stance);

					auto tip = loco.pose().Tip(rig, tail.bones.back());
					tip_lo = std::min(tip_lo, tip.x);
					tip_hi = std::max(tip_hi, tip.x);
					base_hi = std::max(base_hi, std::abs(loco.pose().model[tail.bones.front()].pos.x));
					PR_EXPECT(tip.z > rig.rest_model[tail.bones.front()].pos.z - 0.5f * rig.bones[tail.bones.front()].length);
				}
				PR_EXPECT(tip_lo < -0.02f && tip_hi > 0.02f);
				PR_EXPECT(tip_hi - tip_lo > 2 * base_hi);
			}
		}
		PRUnitTestMethod(SwimmerRightsItself, Quick)
		{
			// A swimmer rolled onto its +X side and nose down reaches every limb towards its lowest side when it rights itself: each limb end moves
			// towards +X and forwards (-Y) compared with the same body that does not right itself. A body swinging back through upright reaches the other way.
			auto rig = TestRig();
			auto gait = TestGait();
			auto swim = FamilyIndex(gait, "swim");
			auto ground = TestGround();
			auto dt = 1.0f / 60;
			auto rot = quat(v4::YAxis(), 0.6f) * quat(v4::XAxis(), 0.3f);
			auto still = Locomotion(rig, gait);
			auto righting = Locomotion(rig, gait);
			auto body = BodyState{ .model_to_world = xform(v4::Origin(), rot), .supported = false, .gravity = v4(0, 0, -9.8f, 0) };
			still.RequestFamily(swim, 0.5f);
			righting.RequestFamily(swim, 0.5f);
			for (int i = 0; i != 120; ++i)
			{
				still.Step(dt, body, ground);
				righting.Step(dt, BodyState{ .model_to_world = body.model_to_world, .supported = false, .gravity = body.gravity, .calm_tilt = 0.0f, .rough_tilt = 0.1f }, ground);
			}

			// Compare the limb ends of the two bodies
			PR_EXPECT(!righting.limbs().empty());
			for (auto const& limb : righting.limbs())
			{
				auto end = rig.chains[limb.chain].bones.back();
				auto delta = righting.pose().model[end].pos - still.pose().model[end].pos;
				PR_EXPECT(delta.x > 0.01f);
				PR_EXPECT(delta.y < -0.005f);
			}

			// The same lean while the body swings back upright fast enough to pass through it within the lead time turns the limbs the other way
			auto swinging = Locomotion(rig, gait);
			swinging.RequestFamily(swim, 0.5f);
			for (int i = 0; i != 120; ++i)
				swinging.Step(dt, BodyState{ .model_to_world = body.model_to_world, .angular_velocity = v4(0, -4.0f, 0, 0), .supported = false, .gravity = body.gravity, .calm_tilt = 0.0f, .rough_tilt = 0.1f }, ground);

			for (auto const& limb : swinging.limbs())
			{
				auto end = rig.chains[limb.chain].bones.back();
				PR_EXPECT(swinging.pose().model[end].pos.x - still.pose().model[end].pos.x < -0.01f);
			}
		}
		PRUnitTestMethod(PunchesLoop, Quick)
		{
			// A body throwing punches drives its fist forward from the guard and back, with its chest moving into each punch, and repeats the sequence
			auto rig = TestRig();
			auto gait = TestActivityGait();
			auto fight = ActivityIndex(gait, "fist-fight");
			auto loco = Locomotion(rig, gait);
			auto ground = TestGround();
			auto dt = 1.0f / 60;
			auto body = BodyState{ .gravity = v4(0, 0, -9.8f, 0) };
			auto hand = rig.BoneIndex("hand.L");
			auto chest = rig.BoneIndex("chest");
			auto hips = rig.BoneIndex("hips");
			auto foot = rig.BoneIndex("foot.L");
			loco.StartActivity(fight, body.time, 0.5f);
			for (int i = 0; i != 144; ++i, body.time += dt)
				loco.Step(dt, body, ground);

			// One pass of the sequence, which is 2.4 seconds long
			auto start = loco.pose().model[hand].pos;
			auto foot_start = loco.pose().model[foot].pos;
			auto y_lo = std::numeric_limits<float>::max();
			auto y_hi = std::numeric_limits<float>::lowest();
			auto chest_lo = std::numeric_limits<float>::max();
			auto chest_hi = std::numeric_limits<float>::lowest();
			auto hips_lo = std::numeric_limits<float>::max();
			auto hips_hi = std::numeric_limits<float>::lowest();
			auto foot_lo = std::numeric_limits<float>::max();
			for (int i = 0; i != 144; ++i, body.time += dt)
			{
				loco.Step(dt, body, ground);
				y_lo = std::min(y_lo, loco.pose().model[hand].pos.y);
				y_hi = std::max(y_hi, loco.pose().model[hand].pos.y);
				chest_lo = std::min(chest_lo, loco.pose().model[chest].pos.y);
				chest_hi = std::max(chest_hi, loco.pose().model[chest].pos.y);
				hips_lo = std::min(hips_lo, loco.pose().model[hips].pos.z);
				hips_hi = std::max(hips_hi, loco.pose().model[hips].pos.z);
				foot_lo = std::min(foot_lo, loco.pose().model[foot].pos.y);
			}

			// The body jab steps the foot forward and drops the hips, and the foot returns to its stance
			auto const& leg = loco.limbs()[0];
			auto const& arm = loco.limbs()[1];
			PR_EXPECT(rig.chains[leg.chain].role == EChainRole::Leg);
			PR_EXPECT(rig.chains[arm.chain].role == EChainRole::Arm);
			PR_EXPECT(y_hi - y_lo > 0.2f * arm.reach);
			PR_EXPECT(chest_hi - chest_lo > 0.02f);
			PR_EXPECT(hips_hi - hips_lo > 0.1f);
			PR_EXPECT(foot_start.y - foot_lo > 0.15f * leg.reach);
			PR_EXPECT(FEqlAbsolute(loco.pose().model[foot].pos, foot_start, 0.02f));
			PR_EXPECT(FEqlAbsolute(loco.pose().model[hand].pos, start, 0.02f));
		}
		PRUnitTestMethod(ActivityJoinedMidwayMatches, Quick)
		{
			// A body created part way through an activity, and started at the activity's original start time, moves as a body that played the
			// activity from the start, because the activity is a function of its time
			auto rig = TestRig();
			auto gait = TestActivityGait();
			auto ground = TestGround();
			auto dt = 1.0f / 60;
			auto hand = rig.BoneIndex("hand.L");
			auto chest = rig.BoneIndex("chest");
			for (int activity = 0, aend = static_cast<int>(gait.activities.size()); activity != aend; ++activity)
			{
				// The early body plays from the start
				auto body = BodyState{ .gravity = v4(0, 0, -9.8f, 0) };
				auto a = Locomotion(rig, gait);
				a.StartActivity(activity, body.time, 0.5f);
				for (int i = 0; i != 120; ++i, body.time += dt)
					a.Step(dt, body, ground);

				// The late body joins with no fade, and both play on until the late body has settled into the posture
				auto b = Locomotion(rig, gait);
				b.StartActivity(activity, 0.0, 0.0f);
				for (int i = 0; i != 180; ++i, body.time += dt)
				{
					// Both bodies see the same time
					a.Step(dt, body, ground);
					b.Step(dt, body, ground);
				}

				// Over one pass of the timeline, the hands and chests match
				auto worst = 0.0f;
				auto frames = static_cast<int>(std::ceil(gait.activities[activity].activity->Timeline().length / dt));
				for (int i = 0; i != frames; ++i, body.time += dt)
				{
					// Compare the bodies at each frame
					a.Step(dt, body, ground);
					b.Step(dt, body, ground);
					worst = std::max(worst, Length(a.pose().model[hand].pos - b.pose().model[hand].pos));
					worst = std::max(worst, Length(a.pose().model[chest].pos - b.pose().model[chest].pos));
				}
				PR_EXPECT(worst < 1e-3f);
			}
		}
		PRUnitTestMethod(StoppedActivityFadesOut, Quick)
		{
			// Stopping an activity fades it out and forgets it, leaving the body as it would be had it only stood in the activity's posture
			auto rig = TestRig();
			auto gait = TestActivityGait();
			auto fight = ActivityIndex(gait, "fist-fight");
			auto biped = FamilyIndex(gait, "bipedal");
			auto ground = TestGround();
			auto dt = 1.0f / 60;
			auto body = BodyState{ .gravity = v4(0, 0, -9.8f, 0) };
			auto hand = rig.BoneIndex("hand.L");
			auto fighter = Locomotion(rig, gait);
			auto stander = Locomotion(rig, gait);
			fighter.StartActivity(fight, body.time, 0.5f);
			stander.RequestFamily(biped, 0.5f);
			for (int i = 0; i != 120; ++i, body.time += dt)
			{
				// Both bodies take on the posture
				fighter.Step(dt, body, ground);
				stander.Step(dt, body, ground);
			}
			PR_EXPECT(fighter.family() == biped && fighter.activity_running(fight));

			// Stop part way through a punch
			fighter.StopActivity(fight, body.time, 0.25f);
			for (int i = 0; i != 30; ++i, body.time += dt)
			{
				// Both bodies play on
				fighter.Step(dt, body, ground);
				stander.Step(dt, body, ground);
			}
			PR_EXPECT(!fighter.activity_running(fight));

			// Once the feet have stepped back to the stance, the hand is where the standing body's hand is
			for (int i = 0; i != 120; ++i, body.time += dt)
			{
				// Both bodies settle
				fighter.Step(dt, body, ground);
				stander.Step(dt, body, ground);
			}
			PR_EXPECT(fighter.family() == biped);
			PR_EXPECT(FEqlAbsolute(fighter.pose().model[hand].pos, stander.pose().model[hand].pos, 0.02f));
		}
		PRUnitTestMethod(ActivitiesAreAFunctionOfTime, Quick)
		{
			// Evaluating an activity at a time gives the same goals whatever was evaluated before. The goals change only the activity's chains, and
			// the timeline ends where it starts so that the loop wraps without a jump.
			auto rig = TestRig();
			auto gait = TestActivityGait();
			auto loco = Locomotion(rig, gait);
			auto limbs = std::vector<ActivityLimb>{};
			for (auto const& limb : loco.limbs())
				limbs.push_back(ActivityLimb{ .chain = limb.chain, .reach = limb.reach, .stance_rot = limb.stance_rot, .sole_up = limb.sole_up, .hold = limb.hold });

			auto spine = static_cast<int>(std::ranges::find(rig.chains, EChainRole::Spine, &Chain::role) - rig.chains.begin());
			auto guide = PoseTargets(rig, rig.rest_model);
			auto targets = ActivityTargets{};
			auto input = ActivityInput{
				.rig = rig,
				.limbs = limbs,
				.guide = guide,
				.guide_model = rig.rest_model,
				.spine = spine,
				.world_to_model = xform::Identity(),
				.targets = targets,
			};
			auto same = [](Target const& l, Target const& r)
			{
				// Bitwise equal, because the evaluation must not depend on anything but its inputs
				return std::memcmp(&l, &r, sizeof(Target)) == 0;
			};
			for (auto const& entry : gait.activities)
			{
				// Times are fractions of the timeline
				auto const& activity = *entry.activity;
				auto length = activity.Timeline().length;
				auto evaluate = [&](float time)
				{
					// The goals and curls at 'time', starting from the guide's goals
					auto out = guide;
					auto curl = std::vector<float>(rig.chains.size());
					auto wrap = std::vector<float>(rig.chains.size());
					activity.Evaluate(time, input, ActivityOutput{ .targets = out, .curl = curl, .wrap = wrap });
					return std::pair{ out, curl };
				};

				// The same time gives the same goals
				auto [first, first_curl] = evaluate(0.54f * length);
				(void)evaluate(0.08f * length);
				auto [again, again_curl] = evaluate(0.54f * length);
				for (int c = 0, cend = static_cast<int>(rig.chains.size()); c != cend; ++c)
					PR_EXPECT(same(first[c], again[c]) && first_curl[c] == again_curl[c]);

				// Only the declared chains change, and some of them do
				auto declared = activity.Chains(rig);
				auto changed = 0;
				for (int c = 0, cend = static_cast<int>(rig.chains.size()); c != cend; ++c)
				{
					// Undeclared chains keep the gait's goal and curl nothing
					if (std::ranges::find(declared, c) != declared.end())
					{
						// Count the declared chains that moved
						changed += same(first[c], guide[c]) ? 0 : 1;
						continue;
					}
					PR_EXPECT(same(first[c], guide[c]) && first_curl[c] == 0);
				}
				PR_EXPECT(changed != 0);
				PR_EXPECT(first_curl[loco.limbs()[1].chain] > 0);

				// The end of the timeline meets its start
				auto [start, start_curl] = evaluate(0.0f);
				auto [end, end_curl] = evaluate(length - 1e-4f);
				for (auto c : declared)
					PR_EXPECT(FEqlAbsolute(start[c].frame.pos, end[c].frame.pos, 1e-3f));
			}
		}
		PRUnitTestMethod(PunchesMarkContacts, Quick)
		{
			// The punches' timeline is readable without running the animator. It loops over the sum of the punch durations, with a "contact" mark
			// for each punch when its fist reaches full extent.
			auto rig = TestRig();
			auto gait = TestActivityGait();
			auto fight = ActivityIndex(gait, "fist-fight");
			auto loco = Locomotion(rig, gait);
			auto info = loco.activity_info(fight);
			PR_EXPECT(info.root_mode == ERootMode::Planted && info.posture == FamilyIndex(gait, "bipedal"));
			PR_EXPECT(std::ranges::find(info.chains, loco.limbs()[1].chain) != info.chains.end());

			auto const& timeline = *info.timeline;
			PR_EXPECT(timeline.loop && FEqlAbsolute(timeline.length, 2.4f, 1e-6f));
			PR_EXPECT(timeline.marks.size() == 4);
			auto starts = std::array<float, 4>{ 0.0f, 0.5f, 1.1f, 1.8f };
			auto durations = std::array<float, 4>{ 0.5f, 0.6f, 0.7f, 0.6f };
			for (int i = 0; i != 4; ++i)
			{
				// Each contact is the punch's start plus its time to full extent
				PR_EXPECT(timeline.marks[i].name == "contact");
				PR_EXPECT(FEqlAbsolute(timeline.marks[i].time, starts[i] + Punches::PunchOut * durations[i], 1e-5f));
			}

			// A body that started the activity has its fist furthest forward near the first contact
			auto ground = TestGround();
			auto dt = 1.0f / 60;
			auto body = BodyState{ .gravity = v4(0, 0, -9.8f, 0), .time = -1.0 };
			auto hand = rig.BoneIndex("hand.L");
			loco.StartActivity(fight, 0.0, 0.0f);
			for (; body.time < 0.0; body.time += dt)
				loco.Step(dt, body, ground);

			auto best = std::pair{ std::numeric_limits<float>::max(), 0.0 };
			for (; body.time < 0.5; body.time += dt)
			{
				// Track the most forward (-Y) fist position over the first punch
				loco.Step(dt, body, ground);
				best = std::min(best, std::pair{ loco.pose().model[hand].pos.y, body.time });
			}
			PR_EXPECT(std::abs(best.second - timeline.marks[0].time) < 0.05);
		}
		PRUnitTestMethod(ActivityTypesMatchAddon, Quick)
		{
			// The Blender add-on builds its activity editors from a copy of the registry's parameter descriptions, which must stay current
			auto path = repo_path(L"projects/tools/blender/rylogic-procedural-animation/activity_types.json");
			auto file = std::ifstream(path);
			PR_EXPECT(file.good());
			auto text = std::string(std::istreambuf_iterator<char>(file), {});
			PR_EXPECT(json::Write(json::Read(std::string_view(text))) == ActivityTypesJson());
		}
		PRUnitTestMethod(StrikeBlendGeometry, Quick)
		{
			// Include line/plane/volume sets, shared-face insertions and interior sites, not just one initial tetrahedron.
			auto sets = std::vector<std::vector<v4>>{
				{v4(0, 0, 0, 1)},
				{v4(0, 0, 0, 1), v4(1, 0, 0, 1), v4(0.5f, 0, 0, 1), v4(0.50001f, 0, 0, 1)},
				{v4(0, 0, 0, 1), v4(1, 0, 0, 1), v4(1, 1, 0, 1), v4(0, 1, 0, 1), v4(0.5f, 0.5f, 0, 1), v4(0.5f, 0, 0, 1)},
			};
			auto volume = sets.back();
			for (auto point : sets.back())
			{
				// A second parallel surface establishes near/far volume, including coplanar faces.
				point.z = 1;
				volume.push_back(point);
			}
			volume.push_back(v4(0.5f, 0.5f, 0.5f, 1));
			sets.push_back(volume);
			for (int dimension = 0; dimension != 4; ++dimension)
			{
				// Reversing insertion order exercises a different seed and shared-face subdivision.
				auto points = sets[dimension];
				for (int order = 0; order != 2; ++order)
				{
					// Every authored vertex must reproduce its own value, even if it is inside the hull.
					auto space = BlendSpace(points);
					for (int i = 0, count = static_cast<int>(points.size()); i != count; ++i)
					{
						// Interpolation cardinality is stronger than checking only the reconstructed position.
						auto weights = space.Evaluate(points[i]);
						auto own = 0.0f;
						for (int k = 0; k != 4; ++k)
						{
							// A sample may appear in an unused coordinate with zero weight.
							if (weights.indices[k] == i)
								own += weights.values[k];
						}
						PR_EXPECT(FEqlAbsolute(own, 1.0f, 1e-5f));
					}
					for (int x = -2; x != 7; ++x)
					{
						// A box has an independently known nearest-boundary point, including edges and corners.
						for (int y = -2; y != 7; ++y)
						{
							// Queries away from a line or plane must project onto that affine span.
							auto query = v4(0.25f * x, 0.25f * y, 0.4f, 1);
							auto expected = v4(dimension >= 1 ? Clamp(query.x, 0.0f, 1.0f) : 0, dimension >= 2 ? Clamp(query.y, 0.0f, 1.0f) : 0, dimension == 3 ? query.z : 0, 1);
							auto weights = space.Evaluate(query);
							auto linear = 0.0f;
							for (int k = 0; k != 4; ++k)
							{
								// Convexity prevents parameter extrapolation and linear precision checks the barycentric solve.
								PR_EXPECT(weights.values[k] >= -1e-6f);
								auto point = points[weights.indices[k]];
								linear += weights.values[k] * (2 * point.x + 3 * point.y - 4 * point.z);
							}
							PR_EXPECT(FEqlAbsolute(weights.point, expected, 1e-5f));
							PR_EXPECT(FEqlAbsolute(linear, 2 * expected.x + 3 * expected.y - 4 * expected.z, 1e-5f));
						}
					}
					std::reverse(points.begin(), points.end());
				}
			}
			PR_THROWS(BlendSpace(std::vector<v4>{}), std::invalid_argument);
			PR_THROWS(BlendSpace(std::vector<v4>{v4::Origin(), v4::Origin()}), std::invalid_argument);

			// Geometry must not overflow or disappear merely because valid float positions use different units.
			for (auto scale : {1e-20f, 1e20f})
			{
				// Scale the entire volumetric fixture, including face and interior samples.
				auto points = volume;
				for (auto& point : points)
				{
					// Preserve the homogeneous point component while changing spatial units.
					point *= scale;
					point.w = 1;
				}
				auto space = BlendSpace(points);
				auto result = space.Evaluate(v4(1.3f * scale, -0.25f * scale, 0.4f * scale, 1));
				PR_EXPECT(Length((result.point - v4(scale, 0, 0.4f * scale, 1)) / scale) < 1e-5f);
			}
		}
		PRUnitTestMethod(StrikeBlendControlsAndStance, Quick)
		{
			// One self-contained activity retains shared keys/timing and interpolates its complete body-control vector.
			auto swing = StrikeSwing{};
			swing.samples = {
				StrikeSample{.position = v4(0, 0, 0, 1), .motion = StrikeMotion{.lean = 0.2f, .striking_foot_offset = 0, .opposite_foot_offset = 0}},
				StrikeSample{.position = v4(0, 0, 1, 1), .motion = StrikeMotion{.lean = 0.6f, .striking_foot_offset = -0.4f, .opposite_foot_offset = 0.2f}},
			};
			auto strike = Strikes(swing);
			PR_EXPECT(FEqlAbsolute(strike.Motion(v4(0, 0, 0.5f, 1)).lean, 0.4f, 1e-6f));
			PR_EXPECT(FEqlAbsolute(strike.Motion(v4(0, 0, 2, 1)).lean, 0.6f, 1e-6f));
			auto object = strike.WriteParams();
			PR_EXPECT(object.find("lean") == nullptr);
			auto restored = Strikes::Read(object, "blend");
			PR_EXPECT(json::Write(json::Value(restored->WriteParams())) == json::Write(json::Value(std::move(object))));

			// Independent foot offsets use the same target blend as the torso, without changing the stepping solver's ownership.
			auto rig = TestRig();
			auto leg = static_cast<int>(std::ranges::find(rig.chains, EChainRole::Leg, &Chain::role) - rig.chains.begin());
			rig.chains[leg].side = ESide::Right;
			auto low = strike.StanceShift(rig, leg, 1, v4(0, 0, 0, 1));
			auto mid = strike.StanceShift(rig, leg, 1, v4(0, 0, 0.5f, 1));
			auto high = strike.StanceShift(rig, leg, 1, v4(0, 0, 1, 1));
			PR_EXPECT(FEqlAbsolute(Length(low), 0.0f, 1e-6f));
			PR_EXPECT(FEqlAbsolute(mid, high * 0.5f, 1e-6f));
			PR_EXPECT(FEqlAbsolute(Length(high), 0.4f, 1e-6f));
			rig.chains[leg].side = ESide::Left;
			PR_EXPECT(FEqlAbsolute(strike.StanceShift(rig, leg, 1, v4(0, 0, 0.5f, 1)), v4(0, -0.1f, 0, 0), 1e-6f));
		}
		PRUnitTestMethod(PunchesReachStrikeTarget, Quick)
		{
			// Punches aimed at a near body stop short of their usual extent, and punches aimed at a far body reach further on average, up to a straight arm
			auto rig = TestRig();
			auto gait = TestActivityGait();
			auto fight = ActivityIndex(gait, "fist-fight");
			auto ground = TestGround();
			auto dt = 1.0f / 60;
			auto body = BodyState{ .gravity = v4(0, 0, -9.8f, 0) };
			auto hand = rig.BoneIndex("hand.L");
			auto reach = Locomotion(rig, gait).limbs()[1].reach;
			auto extent = [&](std::optional<v4> target)
			{
				// The most forward (-Y) position, and the mean position, of the left hand over one pass of the sequence
				auto loco = Locomotion(rig, gait);
				auto clock = body;
				loco.StartActivity(fight, clock.time, 0.5f);
				if (target)
					loco.SetActivityTargets(fight, ActivityTargets{ .strike = Strike{ .point = *target + v4::YAxis() * (0.1f * reach), .normal = v4::YAxis() } });

				auto lo = std::numeric_limits<float>::max();
				auto sum = 0.0f;
				for (int i = 0; i != 288; ++i, clock.time += dt)
				{
					loco.Step(dt, clock, ground);
					lo = std::min(lo, loco.pose().model[hand].pos.y);
					sum += loco.pose().model[hand].pos.y;
				}
				return std::pair{ lo, sum / 288 };
			};
			auto usual = extent(std::nullopt);
			auto close = extent(v4(0, -0.7f * reach, 1, 1));
			auto distant = extent(v4(0, -5.0f * reach, 1, 1));
			PR_EXPECT(close.first > usual.first + 0.1f * reach);
			PR_EXPECT(distant.first < usual.first + 0.01f * reach);
			PR_EXPECT(distant.second < usual.second - 0.01f * reach);
		}
		PRUnitTestMethod(GraspsOverrulePunches, Quick)
		{
			// A hand holding a grasp stays on it while the body throws punches, because the grasp outranks the hand's usual goals
			auto rig = TestRig();
			auto gait = TestActivityGait();
			auto fight = ActivityIndex(gait, "fist-fight");
			auto loco = Locomotion(rig, gait);
			auto ground = TestGround();
			auto dt = 1.0f / 60;
			auto body = BodyState{ .gravity = v4(0, 0, -9.8f, 0) };
			auto const& arm = loco.limbs()[1];
			auto hand = rig.chains[arm.chain].bones.back();
			auto within = TestGrasp(v4(0.2f, -1.3f, 0.5f, 1), v4(-1, 0, 0, 0), v4(0, -1, 0, 0));
			loco.StartActivity(fight, body.time, 0.5f);
			loco.SetReach(ESide::Left, within, 0.25f);
			for (int i = 0; i != 144; ++i, body.time += dt)
				loco.Step(dt, body, ground);

			// Over one pass of the punch sequence, the palm stays on the grasp
			auto worst = 0.0f;
			for (int i = 0; i != 144; ++i, body.time += dt)
			{
				loco.Step(dt, body, ground);
				worst = std::max(worst, Length((loco.pose().model[hand] * *arm.hold).pos - within.frame.pos));
			}
			PR_EXPECT(loco.activity_running(fight));
			PR_EXPECT(worst < 1e-2f);
		}
		PRUnitTestMethod(StrikeMarksContact, Quick)
		{
			// A strike's timeline loops over one blow, with one "contact" mark at its contact fraction
			auto rig = TestRig();
			auto gait = TestActivityGait();
			auto chop = ActivityIndex(gait, "chop");
			auto loco = Locomotion(rig, gait);
			auto info = loco.activity_info(chop);
			PR_EXPECT(info.root_mode == ERootMode::Planted && info.posture == FamilyIndex(gait, "bipedal"));
			PR_EXPECT(std::ranges::find(info.chains, loco.limbs()[1].chain) != info.chains.end());

			auto const& timeline = *info.timeline;
			auto const& swing = dynamic_cast<Strikes const&>(*gait.activities[chop].activity).swing();
			PR_EXPECT(timeline.loop && timeline.length == swing.duration);
			PR_EXPECT(timeline.marks.size() == 1 && timeline.marks[0].name == "contact");
			PR_EXPECT(FEqlAbsolute(timeline.marks[0].time, swing.contact * swing.duration, 1e-6f));
		}
		PRUnitTestMethod(StrikeAuthoredBodyPhases, Quick)
		{
			// Wind-up, contact and follow-through have independent leans and crouch; target reach must never add a hidden torso drive.
			auto rig = TestRig();
			auto loco = Locomotion(rig, TestActivityGait());
			auto limbs = std::vector<ActivityLimb>{};
			for (auto const& limb : loco.limbs())
				limbs.push_back(ActivityLimb{ .chain = limb.chain, .reach = limb.reach, .stance_rot = limb.stance_rot, .sole_up = limb.sole_up, .hold = limb.hold });

			// Evaluate torso goals before IK so arm limits cannot hide an incorrect authored drive.
			auto spine = static_cast<int>(std::ranges::find(rig.chains, EChainRole::Spine, &Chain::role) - rig.chains.begin());
			auto guide = PoseTargets(rig, rig.rest_model);
			auto targets = ActivityTargets{};
			auto input = ActivityInput{ .rig = rig, .limbs = limbs, .guide = guide, .guide_model = rig.rest_model, .spine = spine, .world_to_model = xform::Identity(), .targets = targets };
			for (auto hands : {EStrikeHands::Left, EStrikeHands::Right})
			{
				// Mirroring changes sideways lean, but forward/backward uses the same sign for both hands and phases.
				auto side = hands == EStrikeHands::Left ? 1.0f : -1.0f;
				for (auto angle : {-0.6f, 0.6f})
				{
					// Opposed phase controls make accidental sharing or sign inversion observable.
					auto swing = StrikeSwing{ .hands = hands, .duration = 1.0f };
					auto& motion = swing.samples.front().motion;
					motion.lean = -angle;
					motion.windup_lean = angle;
					motion.follow_lean = angle;
					motion.windup_twist = motion.twist = motion.follow_twist = 0;
					motion.side_bend = -angle;
					motion.windup_side_bend = angle;
					motion.follow_side_bend = -0.5f * angle;
					motion.windup_crouch = 0.1f;
					motion.crouch = 0.4f;
					motion.follow_crouch = angle < 0 ? 0.0f : 0.7f;
					auto strike = Strikes(swing);
					auto params = strike.WriteParams();
					auto restored = Strikes::Read(params, "strike");
					PR_EXPECT(json::Write(json::Value(restored->WriteParams())) == json::Write(json::Value(std::move(params))));
					for (auto point : {v4(0, -0.5f, 1, 1), v4(0, -4, -2, 1)})
					{
						// Both reachable and unreachable contacts must leave the requested body pose unchanged.
						targets.strike = Strike{ .point = point, .normal = v4::YAxis() };
						for (auto phase : {v4(swing.windup, angle, angle, 0.1f), v4(0.5f * (swing.windup + swing.contact), 0.5f * angle, 0.5f * angle, 0.175f), v4(swing.contact, -angle, -angle, 0.4f), v4(0.5f * (swing.contact + swing.follow), 0, -0.75f * angle, 0.5f * (0.4f + motion.follow_crouch)), v4(swing.follow, angle, -0.5f * angle, motion.follow_crouch), v4(0.5f * (swing.follow + 1), 0.5f * angle, -0.25f * angle, 0.5f * motion.follow_crouch), v4(1, 0, 0, 0)})
						{
							// Approach uses the strike's quadratic blend; follow-through and recovery ease between independent lean endpoints.
							auto out = guide;
							auto curl = std::vector<float>(rig.chains.size());
							auto wrap = std::vector<float>(rig.chains.size());
							restored->Evaluate(phase.x, input, ActivityOutput{ .targets = out, .curl = curl, .wrap = wrap });
							auto expected_rot = quat(v4::YAxis(), side * phase.z) * quat(v4::XAxis(), phase.y);
							PR_EXPECT(FEqlAbsolute(Rotate(out[spine].frame.rot, v4::ZAxis()), Rotate(expected_rot * guide[spine].frame.rot, v4::ZAxis()), 1e-5f));
							auto pelvis = guide[spine].base.pos;
							auto drop = v4::ZAxis() * (phase.w * Length(guide[spine].frame.pos - pelvis));
							auto expected_pos = pelvis + Rotate(expected_rot, guide[spine].frame.pos - pelvis) - drop;
							PR_EXPECT(FEqlAbsolute(out[spine].frame.pos, expected_pos, 1e-5f));
							PR_EXPECT(FEqlAbsolute(out[spine].base.pos, pelvis - drop, 1e-5f));
						}
					}
				}
			}
		}
		PRUnitTestMethod(StrikeCornerChangesDirectionAtContact, Quick)
		{
			// Compare actual native head goals before and after impact, without IK hiding the requested path.
			auto rig = TestRig();
			auto loco = Locomotion(rig, TestActivityGait());
			auto limbs = std::vector<ActivityLimb>{};
			for (auto const& limb : loco.limbs())
				limbs.push_back(ActivityLimb{ .chain = limb.chain, .reach = limb.reach, .stance_rot = limb.stance_rot, .sole_up = limb.sole_up, .hold = limb.hold });

			// Fixed strike-frame keys isolate the curve from torso motion and use deliberately unequal segment durations.
			auto guide = PoseTargets(rig, rig.rest_model);
			auto targets = ActivityTargets{};
			targets.strike = Strike{ .point = v4(0, -0.5f, 1, 1), .normal = v4::YAxis() };
			auto input = ActivityInput{ .rig = rig, .limbs = limbs, .guide = guide, .guide_model = rig.rest_model, .spine = -1, .world_to_model = xform::Identity(), .targets = targets };
			auto swing = StrikeSwing{ .hands = EStrikeHands::Left, .duration = 1.0f };
			swing.keys = {{ .time = 0, .frame = EStrikeFrame::Strike }, { .time = 0.6f, .frame = EStrikeFrame::Strike }, { .time = 0.8f, .frame = EStrikeFrame::Strike }};
			swing.samples.front().poses = {{ .pos = v4(0, 0, 1, 1), .rot = v4::Zero() }, { .pos = v4::Origin(), .rot = v4::Zero() }, { .pos = v4(0, 0, 0.1f, 1), .rot = v4::Zero() }};
			auto arm = ArmChain(rig, ESide::Left);
			auto const& limb = *std::ranges::find(limbs, arm, &ActivityLimb::chain);
			auto sample = [&](Strikes const& strike, float phase)
			{
				// Convert the requested held frame back to the authored tool-head frame at the contact.
				auto out = guide;
				auto curl = std::vector<float>(rig.chains.size());
				auto wrap = std::vector<float>(rig.chains.size());
				auto frames = strike.EvaluateFrames(phase, input, ActivityOutput{ .targets = out, .curl = curl, .wrap = wrap });
				return (Invert(frames.strike) * out[arm].frame * *limb.hold).pos;
			};
			constexpr auto epsilon = 1e-4f;
			PR_EXPECT(sample(Strikes(swing), swing.contact + epsilon).z < 0);

			// Round-trip the key mode through the required native schema before checking the sharp rebound.
			swing.keys[1].interpolation = EStrikeInterpolation::Corner;
			auto restored = Strikes::Read(Strikes(swing).WriteParams(), "strike");
			auto const& corner = dynamic_cast<Strikes const&>(*restored);
			PR_EXPECT(corner.swing().keys[1].interpolation == EStrikeInterpolation::Corner);
			auto before = sample(corner, swing.contact - epsilon);
			auto hit = sample(corner, swing.contact);
			auto after = sample(corner, swing.contact + epsilon);
			PR_EXPECT(FEqlAbsolute(hit, v4::Origin(), 1e-5f));
			PR_EXPECT(before.z > 0 && after.z > 0);
			PR_EXPECT(std::abs(before.z / epsilon - 1 / 0.6f) < 0.005f);
			PR_EXPECT(std::abs(after.z / epsilon - 0.1f / 0.2f) < 0.005f);
		}
		PRUnitTestMethod(StrikeKeySeparationAxis, Quick)
		{
			// A two-hand key's authored separation axis survives serialization and sets the fists' axis at that key; default keys keep the frame's X axis.
			auto rig = TestRig();
			auto loco = Locomotion(rig, TestActivityGait());
			auto limbs = std::vector<ActivityLimb>{};
			for (auto const& limb : loco.limbs())
				limbs.push_back(ActivityLimb{ .chain = limb.chain, .reach = limb.reach, .stance_rot = limb.stance_rot, .sole_up = limb.sole_up, .hold = limb.hold });

			auto guide = PoseTargets(rig, rig.rest_model);
			auto targets = ActivityTargets{};
			targets.strike = Strike{ .point = v4(0, -0.5f, 1, 1), .normal = v4::YAxis() };
			auto input = ActivityInput{ .rig = rig, .limbs = limbs, .guide = guide, .guide_model = rig.rest_model, .spine = -1, .world_to_model = xform::Identity(), .targets = targets };
			auto swing = StrikeSwing{ .hands = EStrikeHands::Both, .duration = 1.0f };
			swing.keys = {{ .time = 0, .frame = EStrikeFrame::Strike }, { .time = 0.6f, .frame = EStrikeFrame::Strike }, { .time = 0.8f, .frame = EStrikeFrame::Strike }};
			auto tilted = Normalise(v4(1, 0, 1, 0));
			swing.samples.front().poses = {{ .pos = v4(0, 0, 1, 1), .rot = v4::Zero() }, { .pos = v4::Origin(), .rot = v4::Zero(), .across = tilted }, { .pos = v4(0, 0, 0.1f, 1), .rot = v4::Zero() }};

			// Round-trip the axis, then compare the evaluated model-space axis at each key.
			auto restored = Strikes::Read(Strikes(swing).WriteParams(), "strike");
			auto const& strike = dynamic_cast<Strikes const&>(*restored);
			PR_EXPECT(FEqlAbsolute(strike.swing().samples.front().poses[1].across, tilted, 1e-6f));
			auto frames_at = [&](float phase)
			{
				// Evaluate into scratch outputs
				auto out = guide;
				auto curl = std::vector<float>(rig.chains.size());
				auto wrap = std::vector<float>(rig.chains.size());
				return strike.EvaluateFrames(phase, input, ActivityOutput{ .targets = out, .curl = curl, .wrap = wrap });
			};
			auto key = frames_at(0.6f);
			PR_EXPECT(FEqlAbsolute(key.across, Rotate(key.strike.rot, tilted), 1e-5f));
			auto start = frames_at(0.0f);
			PR_EXPECT(FEqlAbsolute(start.across, Rotate(start.strike.rot, v4::XAxis()), 1e-5f));

			// Consecutive axes in the same frame that are nearly opposite have no clear shorter turn between them, so they cannot be loaded.
			{
				auto near_opposite = swing;
				auto off = DegreesToRadians(0.18f);
				near_opposite.samples.front().poses[1].across = v4(-std::cos(off), 0, std::sin(off), 0);
				PR_THROWS(Strikes{ near_opposite }, std::invalid_argument);

				// Accepted axes slightly short of unit length are normalised before the check, so exactly opposite directions are still rejected
				near_opposite.samples.front().poses[0].across = v4(0.9995f, 0, 0, 0);
				near_opposite.samples.front().poses[1].across = v4(-0.9995f, 0, 0, 0);
				PR_THROWS(Strikes{ near_opposite }, std::invalid_argument);

				// Samples that each turn from +X to 5 degrees either side of -X load alone, but their even blend ends at exactly -X, so together they cannot be loaded
				auto off5 = DegreesToRadians(5.0f);
				near_opposite.samples.front().poses[0].across = v4::XAxis();
				near_opposite.samples.front().poses[1].across = v4(-std::cos(off5), std::sin(off5), 0, 0);
				PR_EXPECT(Strikes{ near_opposite }.swing().samples.size() == 1);
				near_opposite.samples.push_back(near_opposite.samples.front());
				near_opposite.samples[1].position.z = 2;
				near_opposite.samples[1].poses[1].across = v4(-std::cos(off5), -std::sin(off5), 0, 0);
				PR_THROWS(Strikes{ near_opposite }, std::invalid_argument);
			}

			// Opposing axes at one key cannot be blended between samples.
			swing.samples.push_back(swing.samples.front());
			swing.samples[1].position.z = 2;
			swing.samples[1].poses[1].across = -tilted;
			PR_THROWS(Strikes{ swing }, std::invalid_argument);

			// Samples whose axes lie either side of -X after a shared +Z key give a separation axis that changes smoothly as the target moves
			// across the even blend, rather than switching which way it turns.
			{
				// The last key also uses +Z, so the turn back from near -X is a quarter turn rather than an ambiguous half turn.
				swing.samples[0].poses[0].across = v4::ZAxis();
				swing.samples[1].poses[0].across = v4::ZAxis();
				swing.samples[0].poses[2].across = v4::ZAxis();
				swing.samples[1].poses[2].across = v4::ZAxis();
				swing.samples[0].poses[1].across = Normalise(v4(-1, 0.02f, 0.1f, 0));
				swing.samples[1].poses[1].across = Normalise(v4(-1, 0.02f, -0.1f, 0));
				auto blended = Strikes{ swing };
				auto across_at = [&](float z)
				{
					// Evaluate halfway through the first segment with the target at height 'z' between the samples
					auto moved_targets = ActivityTargets{};
					moved_targets.strike = Strike{ .point = v4(0, -0.5f, z, 1), .normal = v4::YAxis() };
					auto moved = ActivityInput{ .rig = rig, .limbs = limbs, .guide = guide, .guide_model = rig.rest_model, .spine = -1, .world_to_model = xform::Identity(), .targets = moved_targets };
					auto out = guide;
					auto curl = std::vector<float>(rig.chains.size());
					auto wrap = std::vector<float>(rig.chains.size());
					return blended.EvaluateFrames(0.3f, moved, ActivityOutput{ .targets = out, .curl = curl, .wrap = wrap }).across;
				};
				PR_EXPECT(Length(across_at(1.01f) - across_at(0.99f)) < 0.05f);
			}
		}
		PRUnitTestMethod(StrikeFreeHandCounterSwings, Quick)
		{
			// The free hand of a one-hand strike stays with the chest, swinging forward at the top of the wind-up and back at contact. The test rig's
			// only arm is on the left, so a right-hand strike leaves it free.
			auto rig = TestRig();
			auto loco = Locomotion(rig, TestActivityGait());
			auto limbs = std::vector<ActivityLimb>{};
			for (auto const& limb : loco.limbs())
				limbs.push_back(ActivityLimb{ .chain = limb.chain, .reach = limb.reach, .stance_rot = limb.stance_rot, .sole_up = limb.sole_up, .hold = limb.hold });

			auto spine = static_cast<int>(std::ranges::find(rig.chains, EChainRole::Spine, &Chain::role) - rig.chains.begin());
			auto arm = loco.limbs()[1].chain;
			auto guide = PoseTargets(rig, rig.rest_model);
			auto targets = ActivityTargets{};
			auto input = ActivityInput{ .rig = rig, .limbs = limbs, .guide = guide, .guide_model = rig.rest_model, .spine = spine, .world_to_model = xform::Identity(), .targets = targets };
			auto strike = Strikes(StrikeSwing{ .hands = EStrikeHands::Right, .duration = 1.0f, .samples = {StrikeSample{.motion = StrikeMotion{.counter_swing = 0.2f}}} });
			auto chains = strike.Chains(rig);
			PR_EXPECT(std::ranges::find(chains, arm) != chains.end());

			// The free hand's offset from its guide position, measured in the chest's frame and expressed in the guide chest's frame
			auto offset = [&](float time)
			{
				// Undo the chest's move so only the counter-swing remains
				auto out = guide;
				auto curl = std::vector<float>(rig.chains.size());
				auto wrap = std::vector<float>(rig.chains.size());
				strike.Evaluate(time, input, ActivityOutput{ .targets = out, .curl = curl, .wrap = wrap });
				PR_EXPECT(curl[arm] == 0 && wrap[arm] == 0);
				auto local = guide[spine].frame * Invert(out[spine].frame) * out[arm].frame.pos;
				return local - guide[arm].frame.pos;
			};
			auto swing = strike.swing();
			auto travel = 0.2f * (rig.bones[9].length + rig.bones[10].length);
			auto ready = offset(0);
			auto windup = offset(swing.windup * swing.duration);
			auto contact = offset(swing.contact * swing.duration);
			PR_EXPECT(Length(ready) < 1e-4f);
			PR_EXPECT(FEqlAbsolute(windup, v4(0, -travel, 0, 0), 1e-4f));
			PR_EXPECT(FEqlAbsolute(contact, v4(0, +travel, 0, 0), 1e-4f));
		}
		PRUnitTestMethod(SetActivityParamsReplacesTuning, Quick)
		{
			// New parameters change the activity's timeline, but parameters that would change the controlled chains are refused unchanged
			auto rig = TestRig();
			auto gait = TestActivityGait();
			auto chop = ActivityIndex(gait, "chop");
			auto loco = Locomotion(rig, gait);
			auto params = loco.gait().activities[chop].activity->WriteParams();
			auto duration = params["duration"].to<float>() * 2;
			params["duration"] = duration;
			loco.SetActivityParams(chop, params);
			PR_EXPECT(loco.activity_info(chop).timeline->length == duration);

			params["hands"] = std::string("both");
			PR_THROWS(loco.SetActivityParams(chop, params), std::invalid_argument);
			PR_EXPECT(loco.activity_info(chop).timeline->length == duration);
		}
		PRUnitTestMethod(StrikesHitTargetAtContact, Quick)
		{
			// At the "contact" mark the tool point is at the explicit surface contact. This holds
			// for a bare fist and a held tool, and for near and low targets within the authored pose's reach.
			auto rig = TestRig();
			auto gait = TestActivityGait();
			auto chop = ActivityIndex(gait, "chop");
			auto ground = TestGround();
			auto dt = 1.0f / 60;
			auto probe = Locomotion(rig, gait);
			auto const& arm = probe.limbs()[1];
			auto limb = ActivityLimb{ .chain = arm.chain, .reach = arm.reach, .stance_rot = arm.stance_rot, .sole_up = arm.sole_up, .hold = arm.hold };
			auto hand = rig.chains[arm.chain].bones.back();
			auto shoulder = rig.rest_model[rig.chains[arm.chain].bones.front()].pos;
			auto contact = static_cast<double>(gait.activities[chop].activity->Timeline().marks[0].time);
			auto blow = [&](std::optional<Strike> strike, std::optional<Tool> tool)
			{
				// The model-space tool point and wrist at the third contact, once the activity has faded in and the feet have settled
				auto loco = Locomotion(rig, gait);
				auto body = BodyState{ .gravity = v4(0, 0, -9.8f, 0) };
				loco.StartActivity(chop, 0.0, 0.25f);
				loco.SetActivityTargets(chop, ActivityTargets{ .strike = strike, .tool = tool });
				auto when = 2.0 + contact;
				for (; body.time < when - 0.5 * dt; body.time += dt)
					loco.Step(dt, body, ground);

				body.time = when;
				loco.Step(dt, body, ground);
				auto const& frame = loco.pose().model[hand];
				return std::pair{ (frame * ToolHead(limb, tool)).pos, frame.pos };
			};
			auto on_surface = [&](Strike const& strike, v4 const& tip)
			{
				// Surface selection is complete before animation; the tip must reach that point without another radius offset.
				return Length(tip - strike.point) < 0.02f;
			};

			auto axe = Tool{ .head = xform(v4(0, -0.05f, 0.4f, 1), quat::Identity()) };
			auto close = Strike{ .point = shoulder + v4(0, -0.55f * arm.reach + 0.1f, -0.45f * arm.reach, 0), .normal = v4::YAxis() };
			auto distant_normal = Normalise(v4(-0.1f, 0.85f * arm.reach, 0, 0));
			auto distant = Strike{ .point = shoulder + v4(0.1f, -0.85f * arm.reach, -0.6f * arm.reach, 0) + distant_normal * 0.05f, .normal = distant_normal };
			for (auto const& strike : { close, distant })
			{
				// The axe's head lands where the fist does, so the hand holding the axe stays further back
				auto [fist, fist_wrist] = blow(strike, std::nullopt);
				auto [head, axe_wrist] = blow(strike, axe);
				PR_EXPECT(on_surface(strike, fist));
				PR_EXPECT(on_surface(strike, head));
				PR_EXPECT(Length(axe_wrist - fist_wrist) > 0.2f);
			}

			// Without a target the blow lands ahead of the shoulder and below it
			auto [ahead, ahead_wrist] = blow(std::nullopt, std::nullopt);
			PR_EXPECT(ahead.y < shoulder.y - 0.5f * arm.reach && ahead.z < shoulder.z);

			// Without a target a held tool reaches beyond the fist's landing point, so the hand holding it stays out in front of the body
			auto [axe_ahead, axe_ahead_wrist] = blow(std::nullopt, axe);
			PR_EXPECT(axe_ahead_wrist.y < shoulder.y - 0.5f * arm.reach);
			PR_EXPECT(axe_ahead.y < axe_ahead_wrist.y);
		}
		PRUnitTestMethod(StrikeToolWrapsHandle, Quick)
		{
			// A hand with two-bone fingers strikes holding a tool. Its finger tips close onto the tool's handle and rest on its skin, rather than
			// curling by the fixed angle of a bare fist.
			auto desc = TestRigDesc();
			auto hand = 11;
			auto hand_model = xform::Identity();
			for (auto b = hand; b != -1; b = desc.bones[b].parent)
			hand_model = desc.bones[b].rest * hand_model;

			auto add_finger = [&](char const* name, float x)
			{
			// Each finger is two bones continuing from the hand's tip
			auto model0 = xform(v4(x, -1.0f, 0, 1), quat(v4::YAxis(), v4(0, -1, 0, 0)));
			auto model1 = xform(v4(x, -1.05f, 0, 1), model0.rot);
			desc.bones.push_back(Bone{ .name = std::string(name) + ".0", .parent = hand, .rest = Invert(hand_model) * model0, .length = 0.05f });
			auto b0 = static_cast<int>(desc.bones.size()) - 1;
			desc.bones.push_back(Bone{ .name = std::string(name) + ".1", .parent = b0, .rest = Invert(model0) * model1, .length = 0.05f });
			desc.chains.push_back(Chain{ .role = EChainRole::Digit, .side = ESide::Left, .bones = { b0, b0 + 1 } });
			return b0 + 1;
			};
			int const tips[] = { add_finger("finger.a.L", 0.18f), add_finger("finger.b.L", 0.22f) };
			auto rig = Rig(desc);
			auto gait = TestActivityGait();
			auto chop = ActivityIndex(gait, "chop");
			auto contact = static_cast<double>(gait.activities[chop].activity->Timeline().marks[0].time);
			auto wrap = 0.03f;

			// Strike until the third contact, then measure how far each finger tip is outside the skin of a handle of radius 'wrap' held in the palm
			auto measure = [&](std::optional<Tool> tool)
			{
			auto loco = Locomotion(rig, gait);
			auto ground = TestGround();
			auto dt = 1.0f / 60;
			auto body = BodyState{ .gravity = v4(0, 0, -9.8f, 0) };
			loco.StartActivity(chop, 0.0, 0.25f);
			loco.SetActivityTargets(chop, ActivityTargets{ .tool = tool });
			auto when = 2.0 + contact;
			for (; body.time < when - 0.5 * dt; body.time += dt)
				loco.Step(dt, body, ground);

			body.time = when;
			loco.Step(dt, body, ground);
			auto const& arm = loco.limbs()[1];
			auto hold = loco.pose().model[hand] * *arm.hold;
			auto palm = Rotate(hold.rot, v4::XAxis());
			auto along = Rotate(hold.rot, v4::ZAxis());
			auto centre = hold.pos + palm * wrap;
			std::vector<float> outside;
			for (auto tip : tips)
			{
				auto r = loco.pose().Tip(rig, tip) - centre;
				outside.push_back(Length(r - along * Dot(r, along)) - wrap - arm.skin);
			}
			return outside;
			};

			// The tool's handle stops the fingers on its skin, which the fist's fixed curl does not find. A tool without a handle radius makes the fist.
			auto fist = measure(std::nullopt);
			auto held = measure(Tool{ .head = xform(v4(0, -0.05f, 0.4f, 1), quat::Identity()), .wrap = wrap });
			auto bare = measure(Tool{ .head = xform(v4(0, -0.05f, 0.4f, 1), quat::Identity()) });
			for (int i = 0; i != 2; ++i)
			{
			PR_EXPECT(held[i] > -2e-3f && held[i] < 0.01f);
			PR_EXPECT(std::abs(fist[i] - held[i]) > 0.01f);
			PR_EXPECT(std::abs(fist[i] - bare[i]) < 0.01f);
			}
		}
		PRUnitTestMethod(StrikeToolFollowsKeys, Quick)
		{
			// The tool head follows the keyed path: at the top of the wind-up key it is above and behind the shoulder, and a right-hand strike mirrors
			// the keys across the body
			auto rig = TestRig();
			auto gait = TestActivityGait();
			auto chop = ActivityIndex(gait, "chop");
			auto ground = TestGround();
			auto dt = 1.0f / 60;
			auto probe = Locomotion(rig, gait);
			auto const& arm = probe.limbs()[1];
			auto limb = ActivityLimb{ .chain = arm.chain, .reach = arm.reach, .stance_rot = arm.stance_rot, .sole_up = arm.sole_up, .hold = arm.hold };
			auto hand = rig.chains[arm.chain].bones.back();
			auto shoulder = rig.rest_model[rig.chains[arm.chain].bones.front()].pos;
			auto axe = Tool{ .head = xform(v4(0, -0.05f, 0.4f, 1), quat::Identity()) };
			auto target = Strike{ .point = shoulder + v4(0, -0.55f * arm.reach + 0.1f, -0.45f * arm.reach, 0), .normal = v4::YAxis() };
			auto const& swing = dynamic_cast<Strikes const&>(*gait.activities[chop].activity).swing();

			// The model-space tool head at the wind-up key of the third blow, once the activity has faded in and the feet have settled
			auto top = swing.keys[1];
			auto top_pose = swing.samples.front().poses[1];
			PR_EXPECT(top.frame == EStrikeFrame::Body && top_pose.pos.y > 0 && top_pose.pos.z > 0);
			auto loco = Locomotion(rig, gait);
			auto body = BodyState{ .gravity = v4(0, 0, -9.8f, 0) };
			loco.StartActivity(chop, 0.0, 0.25f);
			loco.SetActivityTargets(chop, ActivityTargets{ .strike = target, .tool = axe });
			auto when = 2.0 + top.time * swing.duration;
			for (; body.time < when - 0.5 * dt; body.time += dt)
				loco.Step(dt, body, ground);

			body.time = when;
			loco.Step(dt, body, ground);
			auto head = (loco.pose().model[hand] * ToolHead(limb, axe)).pos;
			PR_EXPECT(head.y > shoulder.y + 0.5f * top_pose.pos.y);
			PR_EXPECT(head.z > shoulder.z + 0.5f * top_pose.pos.z);

			// Mirroring negates the key's X offset and its rotation about the Y and Z axes
			auto right = swing;
			right.hands = EStrikeHands::Right;
			auto key = StrikeKey{ .time = 0, .frame = EStrikeFrame::Body };
			auto pose = StrikePose{ .pos = v4(0.1f, -0.2f, 0.3f, 1), .rot = v4(0.4f, 0.5f, 0.6f, 0) };
			auto left_pose = Strikes(swing).KeyPose(key, pose, xform::Identity(), xform::Identity());
			auto right_pose = Strikes(right).KeyPose(key, pose, xform::Identity(), xform::Identity());
			PR_EXPECT(FEqlAbsolute(right_pose.pos, v4(-0.1f, -0.2f, 0.3f, 1), 1e-6f));
			auto mirror_x = [](v4 v)
			{
				// Reflect across the body's YZ plane
				v.x = -v.x;
				return v;
			};
			for (auto axis : { v4::XAxis(), v4::YAxis(), v4::ZAxis() })
				PR_EXPECT(FEqlAbsolute(Rotate(right_pose.rot, mirror_x(axis)), mirror_x(Rotate(left_pose.rot, axis)), 1e-5f));
		}
	};
}
#endif
