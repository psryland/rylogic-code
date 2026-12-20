//*****************************************************************************
// Procedural animation - gait description
//  Copyright (c) Rylogic Ltd 2026
//*****************************************************************************
// A gait description guides how a character moves. It is extracted from example movement cycles (for example, walk cycles authored in
// Blender), but it holds only guidance: the stance, the footfall pattern, the stride, and the size and timing of the body's motion. The
// locomotion controller (see locomotion.h) generates the actual movement procedurally from this guidance and from the body's motion.
//
// The movement is grouped into families, such as "bipedal" and "quadruped". The caller requests a family, and the controller uses it while the
// ground is no steeper than the family's slope limit. Within a family, the cycles are ordered by speed, and the controller blends between the two
// cycles either side of the current speed.
//
// Lengths are in model units, speeds in model units per second, and angles in radians. A cycle's phase is in [0,1), and phase 0 is the start of
// the example cycle. Footfalls and body motion share this phase.
//
// A '.gait' file is a JSON gait description:
//
//  {
//    "schema_version": 22,
//    "fist": [],                           // Parent-local hand digit frames (bone, position, rotation), or empty for procedural curl.
//    "families": [{
//      "name": "quadruped",
//      "travel": [x, y, z],                // the model-space direction that the body moves in this family's cycles (unit, z = 0). Forward is [0, -1, 0].
//      "up": "surface" | "gravity",        // the direction that the body stands up along: the ground's normal, or against gravity
//      "max_slope": 3.14159,               // in (0,pi]. The steepest ground, in radians from level, on which the family can be used.
//      "max_speed": 1.5,                   // > 0. The fastest that the character should move in this family. It may exceed the fastest cycle's speed.
//      "medium": "ground" | "water",       // what the body moves through: it stands on the ground, or swims at the water's surface
//      "wave": {                           // a side-to-side wave that travels along the spine and tails from the head end to the tail tip
//        "amplitude": 0.0,                 // >= 0. The peak bend at the head end, in radians per body length. Zero for no wave.
//        "wavelength": 1.0,                // > 0. The length of one wave, in body lengths.
//        "growth": 1.0                     // >= 0. The ratio of the amplitude at the tail tip to the amplitude at the head end.
//      },
//      "cycles": [{
//        "name": "walk",
//        "speed": 0.5,                     // the body's speed in the example cycle
//        "stride": 0.3,                    // the distance the body moves in one cycle of the example
//        "hip_height": 0.5,                // in (0,1]. The height of the hip joints above the ground, as a fraction of the legs' reach.
//        "spine_sway": 0.3,                // in [0,pi/2). The angle, in radians, by which the hips and shoulders swing with the walking limbs.
//        "weight_shift": 0.0,              // in [0,1]. How far the body moves sideways over each planted foot, as a fraction of the foot's distance from the midline.
//        "arm_swing": 0.0,                 // in [0,pi/2). The angle, in radians, by which each hanging arm swings against the leg on its side.
//        "stance": [{                      // The cycle's mean pose. Bones that are not listed keep their rest rotation.
//          "bone": "hips",
//          "rotation": [x, y, z, w],       // rotation relative to the parent bone, as a unit quaternion
//          "position": [x, y, z]           // root bones only, and optional: the model-space position
//        }],
//        "footfalls": [{                   // the walking limbs. Every cycle of a family has the same limbs in the same order.
//          "contact": "sole.L",            // the limb is the leg or arm chain that stands on this rig contact (a sole for legs, a palm for arms)
//          "touchdown": 0.0,               // in [0,1). The phase at which the foot touches the ground.
//          "duty": 0.75,                   // in (0,1). The fraction of the cycle that the foot is on the ground.
//          "swing_height": 0.04,           // the height that the foot is lifted in the middle of its swing
//          "swing_out": 0.02               // the distance that the foot swings outward, away from the body's midline, in the middle of its swing
//        }],
//        "motion": [{                      // the repeating motion of bones outside the walking limbs
//          "bone": "spine",
//          "channel": "rotation" | "position",
//          "harmonics": [                  // the first and second harmonics of the offset from the stance
//            { "cos": [x, y, z], "sin": [x, y, z] },
//            { "cos": [x, y, z], "sin": [x, y, z] }
//          ]
//        }]
//      }]
//    }]
//  }
//
// A "rotation" motion is a rotation vector (axis * angle) in the bone's own frame, applied after the bone's stance rotation. A "position" motion
// is a model-space offset of a root bone's stance position. Either is the sum over harmonics k = 1, 2 of cos(2 pi k phase) * cos_k + sin(2 pi k phase) * sin_k.
//
// A cycle's stance is its mean pose. The stance blends between the cycles either side of the body's speed, like the motion, and a body slower than
// the slowest cycle holds that cycle's stance. So a family's pose can change with speed: a swimmer might spread its limbs while it floats and
// tuck them in to swim fast.
//
// The hip height sets how high the body is carried, independently of the authored poses: a crouching quadruped might use 0.5, and an upright
// biped 0.9. The legs are the walking limbs with the "leg" role (all walking limbs if there are none). A leg's reach is its rest length from its
// root joint to its contact, and its hip joint is the root joint of its chain.
//
// The spine sway turns the hips and the shoulders about the body's up axis in time with the walking limbs, so that each limb's root joint
// moves forward as its foot lands and back as it lifts. The hips swing with the legs and the shoulders with the arms. When diagonal limbs move
// together, the hips and shoulders swing in opposite directions and the spine bends from side to side, as in a lizard's walk. An upright
// biped might use a small sway, so that its hips turn a little with each step.
//
// The weight shift moves the body sideways over the feet that carry it. Each walking limb pulls its end of the body towards its side by the
// weight shift times its distance from the midline, most strongly at the middle of its stance. With two legs half a cycle apart, the hips move
// from over one foot to over the other, as a walking biped shifts its weight. A crawler might use none.
//
// The arm swing turns each hanging arm about its shoulder, forward and back, opposite to the walking leg on the same side: the arm is furthest
// back as that leg's foot lands. It does nothing to arms that walk.
//
// A water family swims rather than stands. Its cycles have no footfalls, so every limb hangs from the body in its stance and the cycles'
// motion, for example tucked along the body with paddling strokes. The body does not need the ground to support it, and the body and its
// tails ignore the ground beneath them.
//
// The wave bends each bone of the spine and tail chains about the body's up axis, so the body swims like an eel. The body length 'L' is the
// total length of the spine and tail chains, and 's' is a bone's distance along them from the head end of the spine. A bone of length 'l'
// bends by amplitude * Lerp(1, growth, s/L) * (l/L) * sin(2 pi (phase - s / (wavelength * L))), so the wave travels from the head to the tail
// tip once per cycle. The wave grows with speed in the same way as the cycles' motion.
//
// A family's travel direction is the way that the body moves relative to its model frame. Most families move forward, but a crab, for
// example, can run sideways. The controller follows the body's actual motion whatever its direction; the caller uses the travel direction to
// choose a family and to turn the body so that the family's travel direction points where it wants to go.
//
// A family's up direction says how the body stands. A crawling family stands up along the ground's normal, so it can climb walls. An upright
// family stands against gravity, so it needs ground that is close to level; its slope limit is the steepest ground on which it can balance.
//
// The top level also lists the character's activities (see activity.h), after the families. Each activity is a procedural motion that the
// caller starts and stops by name, such as a sequence of punches:
//
//  "activities": [{
//    "name": "fist-fight",                 // unique among the activities
//    "type": "punches",                    // an activity type in the registry (see activities.h)
//    "posture": "bipedal",                 // the family whose stance the body holds while the activity plays
//    "params": {                           // the type's parameters (see the type's header, for example activity_punches.h)
//      "punches": [{ "hand": "left", "kind": "jab", "duration": 0.5 }]
//    }
//  }]
#pragma once
#include "pr/animation/forward.h"
#include "pr/animation/rig.h"
#include "pr/animation/rig_json.h"
#include "pr/animation/activity.h"
#include "pr/animation/activities.h"

namespace pr::animation
{
	// The '.gait' schema version that this code reads and writes
	inline constexpr int GaitSchemaVersion = 22;

	// The number of harmonics in each bone motion
	inline constexpr int GaitHarmonics = 2;

	// When a walking limb's foot is on the ground during a cycle
	struct Footfall
	{
		std::string contact;        // The name of the rig contact that the limb stands on. The limb is the leg or arm chain that ends with it.
		float touchdown = 0.0f;     // In [0,1). The phase at which the foot touches the ground.
		float duty = 0.75f;         // In (0,1). The fraction of the cycle that the foot is on the ground.
		float swing_height = 0.05f; // The height that the foot is lifted in the middle of its swing. Must not be negative.
		float swing_out = 0.0f;     // The distance that the foot swings outward, away from the body's midline, in the middle of its swing. Must not be negative.
	};

	// What a bone motion moves
	enum class EMotionChannel
	{
		// A rotation vector in the bone's own frame, applied after its stance rotation
		Rotation,

		// A model-space offset from a root bone's stance position
		Position,
	};

	// One harmonic of a bone motion. Directions have w = 0.
	struct Harmonic
	{
		v4 cos = {};
		v4 sin = {};
	};

	// The repeating motion of one bone over a cycle, as an offset from the stance
	struct BoneMotion
	{
		std::string bone;
		EMotionChannel channel = EMotionChannel::Rotation;
		std::array<Harmonic, GaitHarmonics> harmonics = {};
	};

	// One bone of a cycle's stance
	struct StanceBone
	{
		std::string bone;
		quat rotation = Identity<quat>();  // Relative to the parent bone
		std::optional<v4> position;        // Root bones only: the model-space position (w = 1)
	};

	// One example movement cycle
	struct GaitCycle
	{
		std::string name;
		float speed = 1.0f;                // The body's speed in the example. Must be positive.
		float stride = 0.5f;               // The distance the body moves per cycle in the example. Must be positive.
		float hip_height = 0.5f;           // In (0,1]. The height of the hip joints above the ground, as a fraction of the legs' reach.
		float spine_sway = 0.0f;           // In [0,pi/2). The angle, in radians, by which the hips and shoulders swing with the walking limbs.
		float weight_shift = 0.0f;         // In [0,1]. How far the body moves sideways over each planted foot, as a fraction of the foot's distance from the midline.
		float arm_swing = 0.0f;            // In [0,pi/2). The angle, in radians, by which each hanging arm swings against the leg on its side.
		std::vector<StanceBone> stance;    // The mean pose
		std::vector<Footfall> footfalls;   // The walking limbs
		std::vector<BoneMotion> motion;    // The repeating motion of bones outside the walking limbs
	};

	// The direction that a family's body stands up along
	enum class EFamilyUp
	{
		// The ground's normal
		Surface,

		// The direction opposite to gravity
		Gravity,
	};

	// What a family's body moves through
	enum class EFamilyMedium
	{
		// Standing on the ground
		Ground,

		// Swimming at the water's surface
		Water,
	};

	// A side-to-side wave that travels along the spine and tails. See the top of this file.
	struct BodyWave
	{
		float amplitude = 0.0f;  // >= 0. The peak bend at the head end, in radians per body length.
		float wavelength = 1.0f; // > 0. The length of one wave, in body lengths.
		float growth = 1.0f;     // >= 0. The ratio of the amplitude at the tail tip to the amplitude at the head end.
	};

	// A group of movement cycles that share a posture and a set of walking limbs
	struct GaitFamily
	{
		std::string name;
		v4 travel = -v4::YAxis();          // The model-space direction that the body moves in this family's cycles (unit, z = 0, w = 0)
		EFamilyUp up = EFamilyUp::Surface;
		float max_slope = math::constants<float>::tau_by_2; // In (0,pi]. The steepest ground, in radians from level, on which the family can be used.
		float max_speed = 0.0f;            // > 0. The fastest that the character should move in this family. It may exceed the fastest cycle's speed.
		EFamilyMedium medium = EFamilyMedium::Ground;
		BodyWave wave;
		std::vector<GaitCycle> cycles;     // Ordered by increasing speed
	};

	// A procedural motion that the caller starts and stops by name. See activity.h.
	struct GaitActivity
	{
		std::string name;                           // Unique among the gait's activities
		std::string posture;                        // The name of the family whose stance the body holds while the activity plays
		std::shared_ptr<IActivity const> activity;  // The activity's type and parameters. Never null.
	};

	// A digit's absolute parent-local frame in the closed hand, including any shift of the knuckle.
	struct FistBone
	{
		std::string bone;
		xform local;
	};

	// How a character moves. See the top of this file.
	struct GaitDesc
	{
		std::vector<GaitFamily> families;
		std::vector<GaitActivity> activities;
		std::vector<FistBone> fist;
	};

	// The names of 'EMotionChannel' values in the file, in enum order
	inline constexpr std::array<std::string_view, 2> MotionChannelNames = { "rotation", "position" };
	inline constexpr std::array<std::string_view, 2> FamilyUpNames = { "surface", "gravity" };
	inline constexpr std::array<std::string_view, 2> FamilyMediumNames = { "ground", "water" };

	// Evaluate a bone motion at 'phase'
	inline v4 Evaluate(std::array<Harmonic, GaitHarmonics> const& harmonics, float phase)
	{
		// Harmonic k repeats k times per cycle
		auto value = v4::Zero();
		for (int k = 0; k != GaitHarmonics; ++k)
		{
			auto angle = math::constants<float>::tau * static_cast<float>(k + 1) * phase;
			value += harmonics[k].cos * std::cos(angle) + harmonics[k].sin * std::sin(angle);
		}
		return value;
	}

	// The rotation given by a rotation vector (axis * angle, w = 0)
	inline quat RotationFromVector(v4 const& rotation_vector)
	{
		// A zero vector has no axis
		auto angle = Length(rotation_vector);
		return angle > tiny<float> ? quat(rotation_vector / angle, angle) : Identity<quat>();
	}

	// Return the index of the contact that a limb chain stands on (a sole for legs, a palm for arms), or -1 if it has none
	inline int LimbContact(Rig const& rig, Chain const& chain)
	{
		// The contact is on the chain's end bone
		auto kind = chain.role == EChainRole::Leg ? EContactKind::Sole : EContactKind::Palm;
		for (int i = 0, iend = static_cast<int>(rig.contacts.size()); i != iend; ++i)
		{
			if (rig.contacts[i].bone == chain.bones.back() && rig.contacts[i].kind == kind)
				return i;
		}
		return -1;
	}

	// Return the index of the Leg or Arm chain of 'rig' that stands on the contact called 'contact' (see 'LimbContact'), or -1 if there is none
	inline int LimbChain(Rig const& rig, std::string_view contact)
	{
		// Find the contact, then the limb chain whose stance contact it is
		for (int c = 0, cend = static_cast<int>(rig.chains.size()); c != cend; ++c)
		{
			auto const& chain = rig.chains[c];
			if (chain.role != EChainRole::Leg && chain.role != EChainRole::Arm)
				continue;

			auto index = LimbContact(rig, chain);
			if (index >= 0 && rig.contacts[index].name == contact)
				return c;
		}
		return -1;
	}

	// Return the increasing indices of the limb chains of 'rig' that appear in a footfall of any cycle of any family in 'gait'
	inline std::vector<int> WalkingChains(GaitDesc const& gait, Rig const& rig)
	{
		// Unknown contacts are reported by 'Validate', so skip them here
		std::vector<int> chains;
		for (auto const& family : gait.families)
		{
			for (auto const& cycle : family.cycles)
			{
				for (auto const& foot : cycle.footfalls)
				{
					auto chain = LimbChain(rig, foot.contact);
					if (chain >= 0)
						chains.push_back(chain);
				}
			}
		}

		// Sort for binary searches
		std::ranges::sort(chains);
		chains.erase(std::ranges::unique(chains).begin(), chains.end());
		return chains;
	}

	// Return the index of the family called 'name', or -1 if there is none
	inline int FamilyIndex(GaitDesc const& gait, std::string_view name)
	{
		// Gaits have few families
		for (int i = 0, iend = static_cast<int>(gait.families.size()); i != iend; ++i)
		{
			if (gait.families[i].name == name)
				return i;
		}
		return -1;
	}

	// Return the index of the activity called 'name', or -1 if there is none
	inline int ActivityIndex(GaitDesc const& gait, std::string_view name)
	{
		// Gaits have few activities
		for (int i = 0, iend = static_cast<int>(gait.activities.size()); i != iend; ++i)
		{
			if (gait.activities[i].name == name)
				return i;
		}
		return -1;
	}

	// Check 'gait' against 'rig'. Returns a description of each problem, or an empty list if the gait is valid.
	inline std::vector<std::string> Validate(GaitDesc const& gait, Rig const& rig)
	{
		std::vector<std::string> errors;

		// A gait needs at least one family, and families are chosen by name
		if (gait.families.empty())
			errors.push_back("The gait has no families");

		for (size_t f = 0; f != gait.families.size(); ++f)
		{
			// Family names must be unique and each family needs a cycle
			auto const& family = gait.families[f];
			auto ctx = std::format("Family '{}'", family.name);
			if (FamilyIndex(gait, family.name) != static_cast<int>(f))
				errors.push_back(std::format("{} repeats an earlier family's name", ctx));
			if (family.cycles.empty())
				errors.push_back(std::format("{} has no cycles", ctx));
			if (!(std::abs(family.travel.z) <= 1e-4f && std::abs(Length(family.travel) - 1) <= 1e-3f && family.travel.w == 0))
				errors.push_back(std::format("{} needs a unit, horizontal travel direction", ctx));
			if (!(family.max_slope > 0 && family.max_slope <= math::constants<float>::tau_by_2))
				errors.push_back(std::format("{} has a max slope outside (0,pi]", ctx));
			if (!(family.max_speed > 0))
				errors.push_back(std::format("{} needs a max speed greater than zero", ctx));
			if (!(family.wave.amplitude >= 0) || !(family.wave.wavelength > 0) || !(family.wave.growth >= 0))
				errors.push_back(std::format("{} needs a wave with an amplitude >= 0, a wavelength > 0, and a growth >= 0", ctx));
			if (family.medium == EFamilyMedium::Water && std::any_of(family.cycles.begin(), family.cycles.end(), [](GaitCycle const& c) { return !c.footfalls.empty(); }))
				errors.push_back(std::format("{} swims, so its cycles must have no footfalls", ctx));

			for (size_t c = 0; c != family.cycles.size(); ++c)
			{
				// Cycles are ordered by speed so that the controller can find the two either side of a speed
				auto const& cycle = family.cycles[c];
				auto cctx = std::format("{} cycle '{}'", ctx, cycle.name);
				if (!(cycle.speed > 0) || (c != 0 && !(cycle.speed > family.cycles[c - 1].speed)))
					errors.push_back(std::format("{} must have a positive speed, faster than the cycle before it", cctx));
				if (!(cycle.stride > 0))
					errors.push_back(std::format("{} must have a positive stride", cctx));
				if (!(cycle.hip_height > 0 && cycle.hip_height <= 1))
					errors.push_back(std::format("{} must have a hip height in (0,1]", cctx));
				if (!(cycle.spine_sway >= 0 && cycle.spine_sway < math::constants<float>::tau_by_4))
					errors.push_back(std::format("{} must have a spine sway in [0,pi/2)", cctx));
				if (!(cycle.weight_shift >= 0 && cycle.weight_shift <= 1))
					errors.push_back(std::format("{} must have a weight shift in [0,1]", cctx));
				if (!(cycle.arm_swing >= 0 && cycle.arm_swing < math::constants<float>::tau_by_4))
					errors.push_back(std::format("{} must have an arm swing in [0,pi/2)", cctx));

				for (size_t s = 0; s != cycle.stance.size(); ++s)
				{
					// Stance bones must exist, appear once, and give positions only for root bones
					auto const& bone = cycle.stance[s];
					auto index = rig.BoneIndex(bone.bone);
					if (index < 0)
						errors.push_back(std::format("{} stance names unknown bone '{}'", cctx, bone.bone));
					else if (bone.position && rig.bones[index].parent >= 0)
						errors.push_back(std::format("{} stance gives a position for '{}', which is not a root bone", cctx, bone.bone));

					for (size_t t = 0; t != s; ++t)
					{
						if (cycle.stance[t].bone == bone.bone)
							errors.push_back(std::format("{} stance repeats bone '{}'", cctx, bone.bone));
					}
				}

				// The walking limbs must match the family's first cycle, so that cycles blend limb by limb
				auto const& first = family.cycles[0].footfalls;
				if (cycle.footfalls.size() != first.size())
					errors.push_back(std::format("{} has different walking limbs to the family's first cycle", cctx));

				for (size_t i = 0; i != cycle.footfalls.size(); ++i)
				{
					// Each footfall names the contact of a distinct leg or arm chain
					auto const& foot = cycle.footfalls[i];
					auto fctx = std::format("{} footfall {}", cctx, i);
					if (LimbChain(rig, foot.contact) < 0)
						errors.push_back(std::format("{} names '{}', which is not the sole of a leg or the palm of an arm in the rig", fctx, foot.contact));
					if (!(foot.touchdown >= 0 && foot.touchdown < 1) || !(foot.duty > 0 && foot.duty < 1))
						errors.push_back(std::format("{} must have a touchdown in [0,1) and a duty in (0,1)", fctx));
					if (!(foot.swing_height >= 0) || !(foot.swing_out >= 0))
						errors.push_back(std::format("{} must have a swing height and swing out that are not negative", fctx));
					if (i < first.size() && first[i].contact != foot.contact)
						errors.push_back(std::format("{} is not the same limb as in the family's first cycle", fctx));

					for (size_t j = 0; j != i; ++j)
					{
						if (cycle.footfalls[j].contact == foot.contact)
							errors.push_back(std::format("{} repeats footfall {}", fctx, j));
					}
				}

				for (auto const& motion : cycle.motion)
				{
					// Motion bones must exist, and only root bones have a position motion
					auto index = rig.BoneIndex(motion.bone);
					if (index < 0)
						errors.push_back(std::format("{} motion names unknown bone '{}'", cctx, motion.bone));
					else if (motion.channel == EMotionChannel::Position && rig.bones[index].parent >= 0)
						errors.push_back(std::format("{} has a position motion for '{}', which is not a root bone", cctx, motion.bone));
				}
			}
		}

		// A supplied fist covers exactly the digit chains rooted at wrists. Never let a pose take over the wrist itself.
		if (!gait.fist.empty())
		{
			// Match by name so the file need not follow the rig's bone order.
			auto remaining = gait.fist.size();
			for (auto const& digit : rig.chains)
			{
				// Feet can have digit chains too.
				if (digit.role != EChainRole::Digit)
					continue;

				auto parent = rig.bones[digit.bones.front()].parent;
				if (!std::ranges::any_of(rig.chains, [parent](Chain const& chain) { return chain.role == EChainRole::Arm && chain.bones.back() == parent; }))
					continue;

				for (auto b : digit.bones)
				{
					// Duplicate entries or unrelated bones are left over after matching.
					if (std::ranges::find(gait.fist, rig.bones[b].name, &FistBone::bone) == gait.fist.end())
						errors.push_back(std::format("Fist is missing hand digit '{}'", rig.bones[b].name));
					else
						--remaining;
				}
			}
			if (remaining)
				errors.push_back("Fist contains duplicate or non-hand digit bones");

			for (auto const& digit : gait.fist)
			{
				// The pose blend needs finite positions and unit rotations. A non-finite rotation also fails the length test.
				if (!IsFinite(digit.local.pos) || !FEqlAbsolute(Length(digit.local.rot), 1.0f, 1e-4f))
					errors.push_back(std::format("Fist digit '{}' needs a finite position and a unit rotation", digit.bone));
			}
		}

		auto walking = WalkingChains(gait, rig);
		for (size_t a = 0; a != gait.activities.size(); ++a)
		{
			// Activity names must be unique, the posture must be a family, and the type checks its own parameters against the rig
			auto const& activity = gait.activities[a];
			auto ctx = std::format("Activity '{}'", activity.name);
			if (ActivityIndex(gait, activity.name) != static_cast<int>(a))
				errors.push_back(std::format("{} repeats an earlier activity's name", ctx));
			if (FamilyIndex(gait, activity.posture) < 0)
				errors.push_back(std::format("{} needs a posture that names a family, not '{}'", ctx, activity.posture));

			activity.activity->Validate(rig, walking, ctx, errors);
		}
		return errors;
	}

	// Read a gait description from a parsed '.gait' document. Throws 'std::runtime_error' if the document does not follow the schema.
	// The result is not checked against a rig; call 'Validate'.
	inline GaitDesc ReadGaitDesc(json::Value const& doc)
	{
		using namespace rig_json;
		GaitDesc gait;

		// Check the schema version before reading anything else
		auto const& root = ReadObject(doc, "gait");
		auto version = static_cast<int>(ReadFloat(Member(root, "schema_version", "gait"), "gait.schema_version"));
		if (version != GaitSchemaVersion)
			throw std::runtime_error(std::format("gait.schema_version: unsupported version {} (expected {})", version, GaitSchemaVersion));

		// The fist is shared by all bare-handed strikes.
		auto const& fist = ReadArray(Member(root, "fist", "gait"), "gait.fist");
		for (size_t i = 0; i != fist.size(); ++i)
		{
			// Positions are in metres relative to the parent, not offsets from the rest pose.
			auto ctx = std::format("gait.fist[{}]", i);
			auto const& obj = ReadObject(fist[i], ctx);
			gait.fist.push_back(FistBone{
				.bone = ReadString(Member(obj, "bone", ctx), ctx + ".bone"),
				.local = xform(ReadVec(Member(obj, "position", ctx), 1, ctx + ".position"), ReadQuat(Member(obj, "rotation", ctx), ctx + ".rotation")),
			});
		}

		auto const& families = ReadArray(Member(root, "families", "gait"), "gait.families");
		for (size_t f = 0; f != families.size(); ++f)
		{
			// Read the family's posture and stance
			auto fctx = std::format("gait.families[{}]", f);
			auto const& fobj = ReadObject(families[f], fctx);
			auto& family = gait.families.emplace_back(GaitFamily{
				.name = ReadString(Member(fobj, "name", fctx), fctx + ".name"),
				.travel = ReadVec(Member(fobj, "travel", fctx), 0, fctx + ".travel"),
				.up =  ParseEnum<EFamilyUp>(ReadString(Member(fobj, "up", fctx), fctx + ".up"), FamilyUpNames, fctx + ".up"),
				.max_slope = ReadFloat(Member(fobj, "max_slope", fctx), fctx + ".max_slope"),
				.max_speed = ReadFloat(Member(fobj, "max_speed", fctx), fctx + ".max_speed"),
				.medium = ParseEnum<EFamilyMedium>(ReadString(Member(fobj, "medium", fctx), fctx + ".medium"), FamilyMediumNames, fctx + ".medium"),
			});
			auto wctx = fctx + ".wave";
			auto const& wave = ReadObject(Member(fobj, "wave", fctx), wctx);
			family.wave = BodyWave{
				.amplitude = ReadFloat(Member(wave, "amplitude", wctx), wctx + ".amplitude"),
				.wavelength = ReadFloat(Member(wave, "wavelength", wctx), wctx + ".wavelength"),
				.growth = ReadFloat(Member(wave, "growth", wctx), wctx + ".growth"),
			};
			auto const& cycles = ReadArray(Member(fobj, "cycles", fctx), fctx + ".cycles");
			for (size_t c = 0; c != cycles.size(); ++c)
			{
				// Read the cycle's measurements
				auto cctx = std::format("{}.cycles[{}]", fctx, c);
				auto const& cobj = ReadObject(cycles[c], cctx);
				auto& cycle = family.cycles.emplace_back(GaitCycle{
					.name = ReadString(Member(cobj, "name", cctx), cctx + ".name"),
					.speed = ReadFloat(Member(cobj, "speed", cctx), cctx + ".speed"),
					.stride = ReadFloat(Member(cobj, "stride", cctx), cctx + ".stride"),
					.hip_height = ReadFloat(Member(cobj, "hip_height", cctx), cctx + ".hip_height"),
					.spine_sway = ReadFloat(Member(cobj, "spine_sway", cctx), cctx + ".spine_sway"),
					.weight_shift = ReadFloat(Member(cobj, "weight_shift", cctx), cctx + ".weight_shift"),
					.arm_swing = ReadFloat(Member(cobj, "arm_swing", cctx), cctx + ".arm_swing"),
				});

				// Read the stance. The position is optional.
				auto const& stance = ReadArray(Member(cobj, "stance", cctx), cctx + ".stance");
				for (size_t s = 0; s != stance.size(); ++s)
				{
					auto sctx = std::format("{}.stance[{}]", cctx, s);
					auto const& sobj = ReadObject(stance[s], sctx);
					auto& bone = cycle.stance.emplace_back(StanceBone{
						.bone = ReadString(Member(sobj, "bone", sctx), sctx + ".bone"),
						.rotation = ReadQuat(Member(sobj, "rotation", sctx), sctx + ".rotation"),
					});
					if (auto position = sobj.find("position"))
						bone.position = ReadVec(*position, 1, sctx + ".position");
				}

				// Read the footfalls
				auto const& footfalls = ReadArray(Member(cobj, "footfalls", cctx), cctx + ".footfalls");
				for (size_t i = 0; i != footfalls.size(); ++i)
				{
					auto ictx = std::format("{}.footfalls[{}]", cctx, i);
					auto const& obj = ReadObject(footfalls[i], ictx);
					cycle.footfalls.push_back(Footfall{
						.contact = ReadString(Member(obj, "contact", ictx), ictx + ".contact"),
						.touchdown = ReadFloat(Member(obj, "touchdown", ictx), ictx + ".touchdown"),
						.duty = ReadFloat(Member(obj, "duty", ictx), ictx + ".duty"),
						.swing_height = ReadFloat(Member(obj, "swing_height", ictx), ictx + ".swing_height"),
						.swing_out = ReadFloat(Member(obj, "swing_out", ictx), ictx + ".swing_out"),
					});
				}

				// Read the bone motions, which have exactly one entry per harmonic
				auto const& motions = ReadArray(Member(cobj, "motion", cctx), cctx + ".motion");
				for (size_t m = 0; m != motions.size(); ++m)
				{
					auto mctx = std::format("{}.motion[{}]", cctx, m);
					auto const& obj = ReadObject(motions[m], mctx);
					auto& motion = cycle.motion.emplace_back(BoneMotion{
						.bone = ReadString(Member(obj, "bone", mctx), mctx + ".bone"),
						.channel = ParseEnum<EMotionChannel>(ReadString(Member(obj, "channel", mctx), mctx + ".channel"), MotionChannelNames, mctx + ".channel"),
					});
					auto const& harmonics = ReadArray(Member(obj, "harmonics", mctx), mctx + ".harmonics");
					if (harmonics.size() != GaitHarmonics)
						throw std::runtime_error(std::format("{}.harmonics: expected {} harmonics", mctx, GaitHarmonics));

					for (int k = 0; k != GaitHarmonics; ++k)
					{
						auto hctx = std::format("{}.harmonics[{}]", mctx, k);
						auto const& hobj = ReadObject(harmonics[k], hctx);
						motion.harmonics[k].cos = ReadVec(Member(hobj, "cos", hctx), 0, hctx + ".cos");
						motion.harmonics[k].sin = ReadVec(Member(hobj, "sin", hctx), 0, hctx + ".sin");
					}
				}
			}
		}

		// Read the activities. Each type reads its own parameters.
		auto const& activities = ReadArray(Member(root, "activities", "gait"), "gait.activities");
		for (size_t a = 0; a != activities.size(); ++a)
		{
			auto actx = std::format("gait.activities[{}]", a);
			auto const& aobj = ReadObject(activities[a], actx);
			auto const& type = ReadString(Member(aobj, "type", actx), actx + ".type");
			gait.activities.push_back(GaitActivity{
				.name = ReadString(Member(aobj, "name", actx), actx + ".name"),
				.posture = ReadString(Member(aobj, "posture", actx), actx + ".posture"),
				.activity = ReadActivity(type, ReadObject(Member(aobj, "params", actx), actx + ".params"), actx + ".params"),
			});
		}
		return gait;
	}

	// Write a gait description as a '.gait' document
	inline json::Document WriteGaitDesc(GaitDesc const& gait)
	{
		using namespace rig_json;
		json::Document doc;
		auto& root = doc.root();
		root["schema_version"] = GaitSchemaVersion;

		// Preserve both the rotation and the authored knuckle position.
		json::Array fist;
		for (auto const& bone : gait.fist)
			fist.push_back(json::Object{ { "bone", bone.bone }, { "position", WriteVec(bone.local.pos) }, { "rotation", WriteQuat(bone.local.rot) } });

		root["fist"] = std::move(fist);

		json::Array families;
		for (auto const& family : gait.families)
		{
			// Write the cycles in speed order
			json::Array cycles;
			for (auto const& cycle : family.cycles)
			{
				// Write the stance. Only root bones may have a position.
				json::Array stance;
				for (auto const& bone : cycle.stance)
				{
					json::Object obj{ { "bone", bone.bone }, { "rotation", WriteQuat(bone.rotation) } };
					if (bone.position)
						obj["position"] = WriteVec(*bone.position);

					stance.push_back(std::move(obj));
				}

				// Write the footfalls and the bone motions
				json::Array footfalls;
				for (auto const& foot : cycle.footfalls)
				{
					footfalls.push_back(json::Object{
						{ "contact", foot.contact },
						{ "touchdown", foot.touchdown },
						{ "duty", foot.duty },
						{ "swing_height", foot.swing_height },
						{ "swing_out", foot.swing_out },
					});
				}
				json::Array motions;
				for (auto const& motion : cycle.motion)
				{
					json::Array harmonics;
					for (auto const& h : motion.harmonics)
						harmonics.push_back(json::Object{ { "cos", WriteVec(h.cos) }, { "sin", WriteVec(h.sin) } });

					motions.push_back(json::Object{
						{ "bone", motion.bone },
						{ "channel", EnumName(motion.channel, MotionChannelNames) },
						{ "harmonics", std::move(harmonics) },
					});
				}
				cycles.push_back(json::Object{
					{ "name", cycle.name },
					{ "speed", cycle.speed },
					{ "stride", cycle.stride },
					{ "hip_height", cycle.hip_height },
					{ "spine_sway", cycle.spine_sway },
					{ "weight_shift", cycle.weight_shift },
					{ "arm_swing", cycle.arm_swing },
					{ "stance", std::move(stance) },
					{ "footfalls", std::move(footfalls) },
					{ "motion", std::move(motions) },
				});
			}
			families.push_back(json::Object{
				{ "name", family.name },
				{ "travel", WriteVec(family.travel) },
				{ "up",  EnumName(family.up, FamilyUpNames) },
				{ "max_slope", family.max_slope },
				{ "max_speed", family.max_speed },
				{ "medium", EnumName(family.medium, FamilyMediumNames) },
				{ "wave", json::Object{ { "amplitude", family.wave.amplitude }, { "wavelength", family.wave.wavelength }, { "growth", family.wave.growth } } },
				{ "cycles", std::move(cycles) },
			});
		}
		root["families"] = std::move(families);

		// Each activity writes its type's parameters
		json::Array activities;
		for (auto const& activity : gait.activities)
		{
			activities.push_back(json::Object{
				{ "name", activity.name },
				{ "type", activity.activity->Type() },
				{ "posture", activity.posture },
				{ "params", activity.activity->WriteParams() },
			});
		}
		root["activities"] = std::move(activities);
		return doc;
	}

	// Read and write '.gait' files
	inline GaitDesc LoadGaitDesc(std::filesystem::path const& filepath)
	{
		// Schema errors name the file so that cook errors are actionable
		try
		{
			return ReadGaitDesc(json::Read(filepath));
		}
		catch (std::exception const& ex)
		{
			throw std::runtime_error(std::format("{}: {}", filepath.string(), ex.what()));
		}
	}
	inline void SaveGaitDesc(std::filesystem::path const& filepath, GaitDesc const& gait)
	{
		// Indented output keeps cooked gaits readable and diffable
		json::Write(filepath, WriteGaitDesc(gait));
	}
}

#if PR_UNITTESTS
#include "pr/common/unittests.h"
namespace pr::animation::tests
{
	// A gait for the test rig (see 'TestRigDesc'), whose stances are its rest pose:
	//  - "quadruped": the leg and arm step half a cycle apart, in a walk and a faster trot. The walk sways the spine and bobs the root, and both cycles swing the hips and shoulders.
	//  - "bipedal": only the leg steps, shifting the body's weight over it, and the arm hangs and swings. It stands against gravity on ground up to 0.4 radians from level.
	//  - "swim": no limb walks. The body wave bends the spine and tail, growing towards the tail tip, and the arm paddles in the slower cycle.
	inline GaitDesc TestGait()
	{
		// Every cycle stands in the rest pose, so the stances are empty. The rest pose carries the leg's hip joint at z = 1, and the leg reaches
		// from (0.2,0,1) through (0.2,-0.1,0.5) and (0.2,0,0) to its sole at (0.2,-0.1,0).
		auto rest_hip_height = 1.0f / (2.0f * Sqrt(0.26f) + 0.1f);
		auto walk = GaitCycle{
			.name = "walk",
			.speed = 0.8f,
			.stride = 0.5f,
			.hip_height = rest_hip_height,
			.spine_sway = 0.2f,
			.footfalls = {
				Footfall{ .contact = "sole.L", .touchdown = 0.0f, .duty = 0.75f, .swing_height = 0.1f, .swing_out = 0.04f },
				Footfall{ .contact = "palm.L", .touchdown = 0.5f, .duty = 0.75f, .swing_height = 0.08f, .swing_out = 0.02f },
			},
			.motion = {
				BoneMotion{ .bone = "spine", .channel = EMotionChannel::Rotation, .harmonics = { Harmonic{ .sin = v4(0, 0, 0.1f, 0) }, Harmonic{} } },
				BoneMotion{ .bone = "root", .channel = EMotionChannel::Position, .harmonics = { Harmonic{}, Harmonic{ .cos = v4(0, 0, 0.02f, 0) } } },
			},
		};
		auto trot = GaitCycle{
			.name = "trot",
			.speed = 1.6f,
			.stride = 0.8f,
			.hip_height = rest_hip_height,
			.spine_sway = 0.3f,
			.footfalls = {
				Footfall{ .contact = "sole.L", .touchdown = 0.0f, .duty = 0.5f, .swing_height = 0.15f, .swing_out = 0.05f },
				Footfall{ .contact = "palm.L", .touchdown = 0.5f, .duty = 0.5f, .swing_height = 0.12f, .swing_out = 0.03f },
			},
		};
		auto biped = GaitCycle{
			.name = "walk",
			.speed = 0.8f,
			.stride = 0.5f,
			.hip_height = rest_hip_height,
			.weight_shift = 0.5f,
			.arm_swing = 0.3f,
			.footfalls = { Footfall{ .contact = "sole.L", .touchdown = 0.0f, .duty = 0.6f, .swing_height = 0.1f } },
		};
		auto paddle = GaitCycle{
			.name = "paddle",
			.speed = 0.4f,
			.stride = 0.4f,
			.hip_height = rest_hip_height,
			.motion = {
				BoneMotion{ .bone = "arm.L", .channel = EMotionChannel::Rotation, .harmonics = { Harmonic{ .sin = v4(0.3f, 0, 0, 0) }, Harmonic{} } },
			},
		};
		auto glide = GaitCycle{
			.name = "glide",
			.speed = 1.2f,
			.stride = 0.8f,
			.hip_height = rest_hip_height,
		};
		return GaitDesc{
			.families = {
				GaitFamily{ .name = "quadruped", .max_speed = trot.speed, .cycles = { walk, trot } },
				GaitFamily{ .name = "bipedal", .travel = v4::XAxis(), .up = EFamilyUp::Gravity, .max_slope = 0.4f, .max_speed = 1.5f, .cycles = { biped } },
				GaitFamily{ .name = "swim", .max_speed = 2.0f, .medium = EFamilyMedium::Water, .wave = { .amplitude = 1.5f, .wavelength = 1.0f, .growth = 2.0f }, .cycles = { paddle, glide } },
			},
		};
	}

	// 'TestGait' with a "fist-fight" activity that throws punches with the rig's only arm, and a "chop" activity that strikes with it, both holding
	// the "bipedal" posture
	inline GaitDesc TestActivityGait()
	{
		auto gait = TestGait();
		gait.activities.push_back(GaitActivity{
			.name = "fist-fight",
			.posture = "bipedal",
			.activity = std::make_shared<Punches const>(std::vector<Punch>{
				Punch{ .hand = ESide::Left, .kind = EPunchKind::Jab, .duration = 0.5f },
				Punch{ .hand = ESide::Left, .kind = EPunchKind::Hook, .duration = 0.6f },
				Punch{ .hand = ESide::Left, .kind = EPunchKind::Uppercut, .duration = 0.7f },
				Punch{ .hand = ESide::Left, .kind = EPunchKind::BodyJab, .duration = 0.6f },
			}),
		});
		gait.activities.push_back(GaitActivity{
			.name = "chop",
			.posture = "bipedal",
			.activity = std::make_shared<Strikes const>(StrikeSwing{ .hands = EStrikeHands::Left, .duration = 1.0f }),
		});
		return gait;
	}

	PRUnitTestClass(AnimationGaitTests)
	{
		PRUnitTestMethod(Activities, Quick)
		{
			// Activities round trip by name, posture, type and parameters
			auto rig = TestRig();
			auto gait = TestActivityGait();
			PR_EXPECT(Validate(gait, rig).empty());

			auto text = json::Write(WriteGaitDesc(gait));
			PR_EXPECT(text.find("\"punches\"") != std::string::npos);
			auto read = ReadGaitDesc(json::Read(std::string_view(text)));
			PR_EXPECT(Validate(read, rig).empty());
			PR_EXPECT(read.families.size() == 3 && read.activities.size() == 2);
			PR_EXPECT(read.activities[0].name == "fist-fight" && read.activities[0].posture == "bipedal" && read.activities[0].activity->Type() == "punches");
			auto const* punches = dynamic_cast<Punches const*>(read.activities[0].activity.get());
			PR_EXPECT(punches != nullptr);
			auto list = punches->punches();
			PR_EXPECT(list.size() == 4 && list[1].hand == ESide::Left && list[1].kind == EPunchKind::Hook && list[2].duration == 0.7f && list[3].kind == EPunchKind::BodyJab);
			auto const* strikes = dynamic_cast<Strikes const*>(read.activities[1].activity.get());
			PR_EXPECT(read.activities[1].name == "chop" && strikes != nullptr);
			PR_EXPECT(strikes->swing().hands == EStrikeHands::Left && strikes->swing().duration == 1.0f && strikes->swing().keys.size() == StrikeSwing{}.keys.size() && strikes->swing().keys[3].frame == EStrikeFrame::Strike);

			// A strike's phases must be in order
			auto shuffled = gait;
			shuffled.activities[1].activity = std::make_shared<Strikes const>(StrikeSwing{ .hands = EStrikeHands::Left, .windup = 0.65f });
			PR_EXPECT(Validate(shuffled, rig).size() == 1);

			// A striking arm must walk, or activities would leave it unposed
			std::vector<std::string> errors;
			strikes->Validate(rig, WalkingChains(gait, rig), "chop", errors);
			PR_EXPECT(errors.empty());
			strikes->Validate(rig, {}, "chop", errors);
			PR_EXPECT(errors.size() == 1 && errors[0].find("footfall") != std::string::npos);

			// A right hand has no arm in the test rig, the posture must be a family, and names must be unique
			auto bad = gait;
			bad.activities[0].activity = std::make_shared<Punches const>(std::vector<Punch>{ Punch{ .hand = ESide::Right } });
			bad.activities[0].posture = "flying";
			bad.activities.push_back(gait.activities[0]);
			PR_EXPECT(Validate(bad, rig).size() == 3);

			// Unknown types are schema errors
			auto unknown = text;
			unknown.replace(unknown.find("\"punches\""), 9, "\"dancing\"");
			PR_THROWS(ReadGaitDesc(json::Read(std::string_view(unknown))), std::runtime_error);
		}
		PRUnitTestMethod(RoundTrip, Quick)
		{
			// Writing then reading a gait reproduces it, including stance positions and harmonics
			auto rig = TestRig();
			auto gait = TestGait();
			gait.families[0].cycles[1].stance.push_back(StanceBone{ .bone = "root", .rotation = quat(v4::ZAxis(), 0.1f), .position = v4(0, 0, 0.1f, 1) });
			gait.families[0].cycles[1].stance.push_back(StanceBone{ .bone = "spine", .rotation = quat(v4::XAxis(), 0.2f) });
			PR_EXPECT(Validate(gait, rig).empty());

			auto text = json::Write(WriteGaitDesc(gait));
			auto read = ReadGaitDesc(json::Read(std::string_view(text)));
			PR_EXPECT(Validate(read, rig).empty());
			PR_EXPECT(read.families.size() == 3);
			PR_EXPECT(read.families[0].name == "quadruped" && read.families[1].name == "bipedal");
			PR_EXPECT(FEqlAbsolute(read.families[0].travel, -v4::YAxis(), 1e-6f) && FEqlAbsolute(read.families[1].travel, v4::XAxis(), 1e-6f));
			PR_EXPECT(read.families[0].up == EFamilyUp::Surface && read.families[0].max_slope == gait.families[0].max_slope);
			PR_EXPECT(read.families[1].up == EFamilyUp::Gravity && read.families[1].max_slope == 0.4f && read.families[1].max_speed == 1.5f);
			PR_EXPECT(read.families[0].medium == EFamilyMedium::Ground && read.families[0].wave.amplitude == 0.0f);
			PR_EXPECT(read.families[2].medium == EFamilyMedium::Water && read.families[2].wave.amplitude == 1.5f && read.families[2].wave.wavelength == 1.0f && read.families[2].wave.growth == 2.0f);
			PR_EXPECT(read.families[2].cycles.size() == 2 && read.families[2].cycles[0].footfalls.empty());

			PR_EXPECT(read.families[0].cycles[0].stance.empty());
			auto const& stance = read.families[0].cycles[1].stance;
			PR_EXPECT(stance.size() == 2 && stance[0].position && !stance[1].position);
			PR_EXPECT(FEqlAbsolute(*stance[0].position, v4(0, 0, 0.1f, 1), 1e-6f));
			PR_EXPECT(FEqlOrientation(stance[1].rotation, quat(v4::XAxis(), 0.2f), 1e-6f));

			auto const& l = read.families[0].cycles[0];
			auto const& r = gait.families[0].cycles[0];
			PR_EXPECT(l.name == r.name && l.speed == r.speed && l.stride == r.stride && l.hip_height == r.hip_height && l.spine_sway == r.spine_sway);
			auto const& lb = read.families[1].cycles[0];
			auto const& rb = gait.families[1].cycles[0];
			PR_EXPECT(lb.weight_shift == rb.weight_shift && lb.arm_swing == rb.arm_swing);
			PR_EXPECT(l.footfalls.size() == 2 && l.footfalls[1].contact == "palm.L" && l.footfalls[1].touchdown == 0.5f && l.footfalls[1].duty == 0.75f && l.footfalls[1].swing_height == 0.08f && l.footfalls[1].swing_out == 0.02f);
			PR_EXPECT(l.motion.size() == 2 && l.motion[1].channel == EMotionChannel::Position);
			PR_EXPECT(FEqlAbsolute(l.motion[0].harmonics[0].sin, r.motion[0].harmonics[0].sin, 1e-6f));
			PR_EXPECT(FEqlAbsolute(l.motion[1].harmonics[1].cos, r.motion[1].harmonics[1].cos, 1e-6f));
		}
		PRUnitTestMethod(EvaluateHarmonics, Quick)
		{
			// The first harmonic repeats once per cycle and the second twice
			auto harmonics = std::array<Harmonic, GaitHarmonics>{ Harmonic{ .sin = v4(1, 0, 0, 0) }, Harmonic{ .cos = v4(0, 1, 0, 0) } };
			PR_EXPECT(FEqlAbsolute(Evaluate(harmonics, 0.0f), v4(0, 1, 0, 0), 1e-6f));
			PR_EXPECT(FEqlAbsolute(Evaluate(harmonics, 0.25f), v4(1, -1, 0, 0), 1e-5f));
			PR_EXPECT(FEqlAbsolute(Evaluate(harmonics, 0.5f), v4(0, 1, 0, 0), 1e-5f));
		}
		PRUnitTestMethod(Errors, Quick)
		{
			// Schema errors name the field
			auto rig = TestRig();
			auto text = json::Write(WriteGaitDesc(TestGait()));
			auto bad = text;
			bad.replace(bad.find("\"surface\""), 9, "\"wing\"");
			try
			{
				(void)ReadGaitDesc(json::Read(std::string_view(bad)));
				PR_EXPECT(false && "Expected a schema error");
			}
			catch (std::runtime_error const& ex)
			{
				PR_EXPECT(std::string_view(ex.what()).find("gait.families[0].up") != std::string_view::npos);
			}

			// Gaits that do not fit the rig are reported: unordered speeds, a limb missing from one cycle, a position on a non-root bone, a zero slope limit,
			// a zero speed limit, a zero wavelength, a swimming family with footfalls, a footfall on an unknown contact, and a vertical travel direction
			auto gait = TestGait();
			auto& quad = gait.families[0];
			quad.cycles[1].speed = quad.cycles[0].speed;
			quad.cycles[1].footfalls.pop_back();
			quad.cycles[0].motion[0].channel = EMotionChannel::Position;
			gait.families[1].max_slope = 0.0f;
			gait.families[1].max_speed = 0.0f;
			gait.families[1].wave.wavelength = 0.0f;
			for (auto& cycle : gait.families[2].cycles)
				cycle.footfalls = quad.cycles[0].footfalls;

			gait.families[1].cycles[0].footfalls[0].contact = "sole.R";
			gait.families[2].travel = v4::ZAxis();

			PR_EXPECT(Validate(gait, rig).size() == 9);

			// A fist digit with a zero rotation or a non-finite position is reported as well as being a non-hand digit of the test rig
			auto fist = TestGait();
			fist.fist.push_back(FistBone{ .bone = "spine", .local = xform(v4::Origin(), quat::Identity()) });
			PR_EXPECT(Validate(fist, rig).size() == 1);
			fist.fist[0].local.rot = quat(0, 0, 0, 0);
			PR_EXPECT(Validate(fist, rig).size() == 2);
			fist.fist[0].local = xform(v4(std::numeric_limits<float>::quiet_NaN(), 0, 0, 1), quat::Identity());
			PR_EXPECT(Validate(fist, rig).size() == 2);
		}
	};
}
#endif
