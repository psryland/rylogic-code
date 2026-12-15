//*****************************************************************************
// Procedural animation - the strike activity
//  Copyright (c) Rylogic Ltd 2026
//*****************************************************************************
// A "strike" activity loops one swinging blow, such as an overhead chop with an axe or a two-fisted hammer blow. The path of the tool head (the
// axe head, or the fist without a tool) is keyed: each key gives the head's position and orientation at one moment of the cycle, and the head
// moves smoothly through the keys. The arm reaches for the head's pose with IK, so the wrist and elbow bend as the path needs. Each key is
// measured in one of two frames, so the same keys suit targets at different places:
//  - "body": relative to the striking shoulder, turning and leaning with the torso. Use it for poses that do not depend on the target, such
//    as the ready position and the top of the wind-up.
//  - "strike": relative to the contact point on the target's surface. Use it for the contact pose, and for poses just before or after contact
//    that must line up with the target.
// The cycle has four phases for the torso:
//  - Wind-up: the torso turns and leans back, and the hips sink.
//  - Strike: the torso leans and turns into the blow, and the hips sink further. The tool head reaches the target at the "contact" mark,
//    where a key in the strike frame must be.
//  - Follow-through: the body stays leaned into the blow.
//  - Recovery: the torso returns to its ready position, where the next cycle starts.
// The feet stay planted, with the foot opposite the striking hand a little forward. To reach a low target, the torso leans (stoops) further
// forward at contact until the wrist is within the arm's reach. The striking hands clench. The free hand of a one-hand strike moves with the
// chest and balances the blow: it swings forward during the wind-up and back into the strike.
//
// Key frames. Both frames have Z up. In the body frame, -Y is the body's forward direction. In the strike frame, +Y points from the target
// towards the body, horizontally. In both, +X points out to the striking hand's side when keys are authored for the left hand: keys for a
// right-hand strike are the mirror image of the keys (X negated), so one set of keys suits either hand. Two-hand strikes are not mirrored.
//  - The body frame's origin is the striking shoulder (the centre of both shoulders for a two-hand strike) and it turns with the chest. In the
//    guide pose it has the model's axes, so its keys are model-space offsets from the shoulder.
//  - The strike frame's origin is the point where the tool head meets the target's surface. It does not move during the blow.
// The tool head's frame has its handle direction (from the hand to the head) along +Z and its striking face along -Y. A key's rotation turns
// the head's frame from the key frame's axes. For example, a rotation of pi/2 about X lays the handle forward along -Y with the face down.
// The fists of a two-hand strike are either side of the keyed position, along the key frame's X axis, and share its orientation.
//
// Parameters ('.gait' file, see activities.h). Positions are in metres and angles are in radians. Every parameter is required.
//  "params": {
//    "hands": "left" | "right" | "both",  // the striking arm(s). The rig must have an arm chain on each striking side.
//    "duration": 1.2,       // > 0. The seconds for one cycle.
//    "windup": 0.45,        // the fraction of the cycle at which the torso's wind-up ends and its strike starts
//    "contact": 0.6,        // the fraction of the cycle at which the tool head reaches the target. windup < contact.
//    "follow": 0.75,        // the fraction of the cycle at which the follow-through ends and the recovery starts. contact < follow < 1.
//    "keys": [              // >= 2 keys in increasing time order. One must be in the strike frame at the 'contact' time.
//      {
//        "time": 0.0,       // in [0,1). The fraction of the cycle at which the tool head has this pose.
//        "frame": "body" | "strike",  // the frame that the pose is measured in (see above)
//        "x": 0.05, "y": -0.25, "z": 0.02,  // the head's position in the frame
//        "rx": 0.5, "ry": 0.0, "rz": 0.0    // the head's orientation in the frame: a rotation axis scaled by its angle
//      }, ...
//    ],
//    "spacing": 0.3,        // the distance between the fists of a two-hand strike, as a fraction of the arm's reach
//    "lean": 0.25,          // the torso's forward lean at contact
//    "windup_lean": 0.15,   // the torso's backward lean at the top of the wind-up
//    "twist": 0.4,          // the torso's turn at contact, which brings the striking shoulder forward. The wind-up turns half as far back. One-hand strikes only.
//    "side_bend": 0.0,      // the torso's sideways bend at contact, which lowers the striking shoulder. One-hand strikes only.
//    "windup_crouch": 0.0,  // the hips' drop at the top of the wind-up, as a fraction of the spine's length
//    "crouch": 0.08,        // the hips' drop at contact, as a fraction of the spine's length
//    "max_stoop": 0.6,      // >= 0. The most extra forward lean at contact for reaching a low or distant target.
//    "stagger": 0.1,        // the distance that the foot opposite a one-hand strike stands forward, and the other foot back, as a fraction of the legs' reach
//    "counter_swing": 0.12  // >= 0. The distance that the free hand of a one-hand strike swings back at contact, and forward at the top of the
//                           // wind-up, as a fraction of its arm's reach to the wrist
//  }
//
// Timeline: the length is 'duration' and the activity loops. Each cycle has one "contact" mark, 'contact' of the way through it.
//
// Targets:
//  - 'strike': the tool head meets the target's surface at contact, on the side facing the body and at the height of the target's centre.
//    Without a strike, the blow lands straight ahead of the shoulders, a little below them.
//  - 'tool': the tool that a one-hand strike holds. Its head is the tool head. Without a tool, or for a two-hand strike, the tool head is the
//    origin of the hand's hold frame.
#pragma once
#include "pr/animation/forward.h"
#include "pr/animation/rig.h"
#include "pr/animation/rig_json.h"
#include "pr/animation/targets.h"
#include "pr/animation/activity.h"
#include "pr/animation/activity_kit.h"

namespace pr::animation
{
	// The arms that make a strike
	enum class EStrikeHands
	{
		Left,
		Right,
		Both,
	};

	// The names of 'EStrikeHands' values in the file, in enum order
	inline constexpr std::array<std::string_view, 3> StrikeHandsNames = { "left", "right", "both" };

	// The frame that a strike key's pose is measured in. See the top of activity_strike.h.
	enum class EStrikeFrame
	{
		Body,
		Strike,
	};

	// The names of 'EStrikeFrame' values in the file, in enum order
	inline constexpr std::array<std::string_view, 2> StrikeFrameNames = { "body", "strike" };

	// One pose of the tool head on its path, authored for a left-hand strike. See the top of activity_strike.h.
	struct StrikeKey
	{
		float time;          // The fraction of the cycle, in [0,1)
		EStrikeFrame frame;  // The frame that 'pos' and 'rot' are measured in
		v4 pos;              // The head's position in the frame (metres, w = 1)
		v4 rot;              // The head's orientation in the frame: a rotation axis scaled by its angle in radians (w = 0)
	};

	// The default keys: an overhead chop sized for a small biped, with the wind-up ending at 0.45, contact at 0.6, and the follow-through ending at 0.75
	inline std::vector<StrikeKey> DefaultStrikeKeys()
	{
		// Ready, the top of the wind-up with the tool laid back over the shoulder, mid-swing, contact, and the follow-through
		return {
			StrikeKey{ .time = 0.00f, .frame = EStrikeFrame::Body, .pos = v4(0.05f, -0.25f, 0.02f, 1), .rot = v4(0.52f, 0, 0, 0) },
			StrikeKey{ .time = 0.45f, .frame = EStrikeFrame::Body, .pos = v4(0.05f, 0.25f, 0.22f, 1), .rot = v4(-1.75f, 0, 0, 0) },
			StrikeKey{ .time = 0.53f, .frame = EStrikeFrame::Body, .pos = v4(0.05f, -0.17f, 0.44f, 1), .rot = v4(0.35f, 0, 0, 0) },
			StrikeKey{ .time = 0.60f, .frame = EStrikeFrame::Strike, .pos = v4(0, 0, 0, 1), .rot = v4(1.92f, 0, 0, 0) },
			StrikeKey{ .time = 0.75f, .frame = EStrikeFrame::Body, .pos = v4(0.05f, -0.30f, -0.30f, 1), .rot = v4(2.62f, 0, 0, 0) },
		};
	}

	// The shape and timing of a strike activity's blow. See the top of activity_strike.h for each parameter's meaning.
	struct StrikeSwing
	{
		EStrikeHands hands = EStrikeHands::Right;
		float duration = 1.2f;
		float windup = 0.45f;
		float contact = 0.6f;
		float follow = 0.75f;
		std::vector<StrikeKey> keys = DefaultStrikeKeys();
		float spacing = 0.3f;
		float lean = 0.25f;
		float windup_lean = 0.15f;
		float twist = 0.4f;
		float side_bend = 0.0f;
		float windup_crouch = 0.0f;
		float crouch = 0.08f;
		float max_stoop = 0.6f;
		float stagger = 0.1f;
		float counter_swing = 0.12f;
	};

	// A looping swinging blow. See the top of this file.
	struct Strikes : IActivity
	{
		// The fraction of the chest's turn that the pelvis also turns
		static constexpr float PelvisShare = 0.4f;

		// The furthest that the wrist goes from the shoulder at contact, as a fraction of the arm's length to the wrist. Slightly less than a straight
		// arm, so the elbow keeps a small bend.
		static constexpr float MaxExtension = 0.98f;

		// The number of halvings in the search for the stoop that brings a target within reach
		static constexpr int StoopSearchSteps = 12;

		// Where the wrist lands without a strike target: this far forward of and below the shoulders, in units of the arm's reach. A held tool reaches
		// further along the same line by its length.
		static constexpr float DefaultAhead = 0.75f;
		static constexpr float DefaultDrop = 0.3f;

		// The angle (radians) by which each bone of a bare striking hand's digits curls towards the palm to make a fist. A hand holding a tool closes
		// around the tool's handle instead (see 'Tool::wrap').
		static constexpr float GripCurl = 1.2f;

		// The largest difference between the contact key's time and 'contact'
		static constexpr float ContactKeyTolerance = 1e-4f;

		// Construct from the blow's shape. 'Validate' checks it against a rig.
		explicit Strikes(StrikeSwing swing)
			: m_swing(std::move(swing))
			, m_timeline()
		{
			// One contact per cycle
			m_timeline.length = m_swing.duration;
			m_timeline.loop = true;
			m_timeline.marks.push_back(ActivityMark{ .name = "contact", .time = m_swing.contact * m_swing.duration });
		}

		// The blow's shape and timing
		StrikeSwing const& swing() const
		{
			return m_swing;
		}

		// Read the parameters of a strike activity (see the top of this file). Throws 'std::runtime_error' if they do not follow the schema.
		static std::shared_ptr<IActivity const> Read(json::Object const& params, std::string const& context)
		{
			// Every parameter is a named member of 'params'
			using namespace rig_json;
			auto real = [&](std::string_view name)
			{
				// Read one number
				auto ctx = std::format("{}.{}", context, name);
				return ReadFloat(Member(params, name, context), ctx);
			};

			// Each key names its frame and gives a position and rotation
			std::vector<StrikeKey> keys;
			auto const& list = ReadArray(Member(params, "keys", context), context + ".keys");
			for (size_t k = 0; k != list.size(); ++k)
			{
				auto kctx = std::format("{}.keys[{}]", context, k);
				auto const& kobj = ReadObject(list[k], kctx);
				auto field = [&](std::string_view name)
				{
					// Read one number of the key
					return ReadFloat(Member(kobj, name, kctx), std::format("{}.{}", kctx, name));
				};
				keys.push_back(StrikeKey{
					.time = field("time"),
					.frame = ParseEnum<EStrikeFrame>(ReadString(Member(kobj, "frame", kctx), kctx + ".frame"), StrikeFrameNames, kctx + ".frame"),
					.pos = v4(field("x"), field("y"), field("z"), 1),
					.rot = v4(field("rx"), field("ry"), field("rz"), 0),
				});
			}

			auto swing = StrikeSwing{
				.hands = ParseEnum<EStrikeHands>(ReadString(Member(params, "hands", context), context + ".hands"), StrikeHandsNames, context + ".hands"),
				.duration = real("duration"),
				.windup = real("windup"),
				.contact = real("contact"),
				.follow = real("follow"),
				.keys = std::move(keys),
				.spacing = real("spacing"),
				.lean = real("lean"),
				.windup_lean = real("windup_lean"),
				.twist = real("twist"),
				.side_bend = real("side_bend"),
				.windup_crouch = real("windup_crouch"),
				.crouch = real("crouch"),
				.max_stoop = real("max_stoop"),
				.stagger = real("stagger"),
				.counter_swing = real("counter_swing"),
			};
			return std::make_shared<Strikes const>(std::move(swing));
		}

		// The keys as they appear in the parameters: a list of objects (see the top of this file)
		static json::Array WriteKeys(std::vector<StrikeKey> const& keys)
		{
			// One object per key
			json::Array list;
			for (auto const& key : keys)
			{
				list.push_back(json::Object{
					{ "time", key.time },
					{ "frame", rig_json::EnumName(key.frame, StrikeFrameNames) },
					{ "x", key.pos.x }, { "y", key.pos.y }, { "z", key.pos.z },
					{ "rx", key.rot.x }, { "ry", key.rot.y }, { "rz", key.rot.z },
				});
			}
			return list;
		}

		// Describe the parameters for editors: their names, kinds, ranges and defaults (see activities.h)
		static json::Object Describe()
		{
			// The hands, the timing, the keys, then one number per torso parameter
			auto defaults = StrikeSwing{};
			json::Array hands;
			for (auto name : StrikeHandsNames)
				hands.push_back(name);

			json::Array params;
			params.push_back(json::Object{ { "name", "hands" }, { "kind", "enum" }, { "items", std::move(hands) }, { "default", rig_json::EnumName(defaults.hands, StrikeHandsNames) } });
			auto real = [&](std::string_view name, float lo, float hi, float value)
			{
				// One number with its editing range
				params.push_back(json::Object{ { "name", name }, { "kind", "float" }, { "min", lo }, { "max", hi }, { "default", value } });
			};
			real("duration", 0.2f, 5.0f, defaults.duration);
			real("windup", 0.05f, 0.9f, defaults.windup);
			real("contact", 0.1f, 0.95f, defaults.contact);
			real("follow", 0.15f, 0.99f, defaults.follow);

			// The keys are a list of poses
			json::Array frames;
			for (auto name : StrikeFrameNames)
				frames.push_back(name);

			json::Array fields;
			fields.push_back(json::Object{ { "name", "time" }, { "kind", "float" }, { "min", 0.0f }, { "max", 0.999f }, { "default", 0.0f } });
			fields.push_back(json::Object{ { "name", "frame" }, { "kind", "enum" }, { "items", std::move(frames) }, { "default", "body" } });
			for (auto name : { "x", "y", "z" })
				fields.push_back(json::Object{ { "name", name }, { "kind", "float" }, { "min", -2.0f }, { "max", 2.0f }, { "default", 0.0f } });
			for (auto name : { "rx", "ry", "rz" })
				fields.push_back(json::Object{ { "name", name }, { "kind", "float" }, { "min", -6.3f }, { "max", 6.3f }, { "default", 0.0f } });

			params.push_back(json::Object{ { "name", "keys" }, { "kind", "list" }, { "min_items", 2 }, { "fields", std::move(fields) }, { "default", WriteKeys(defaults.keys) } });

			real("spacing", 0.0f, 1.0f, defaults.spacing);
			real("lean", 0.0f, 1.0f, defaults.lean);
			real("windup_lean", 0.0f, 0.6f, defaults.windup_lean);
			real("twist", 0.0f, 1.0f, defaults.twist);
			real("side_bend", 0.0f, 0.8f, defaults.side_bend);
			real("windup_crouch", 0.0f, 0.8f, defaults.windup_crouch);
			real("crouch", 0.0f, 0.8f, defaults.crouch);
			real("max_stoop", 0.0f, 1.2f, defaults.max_stoop);
			real("stagger", 0.0f, 0.4f, defaults.stagger);
			real("counter_swing", 0.0f, 0.5f, defaults.counter_swing);
			return json::Object{ { "root_mode", rig_json::EnumName(ERootMode::Planted, RootModeNames) }, { "params", std::move(params) } };
		}

		// The type's name in the registry
		std::string_view Type() const override
		{
			return "strike";
		}

		// The feet stay where they are
		ERootMode RootMode() const override
		{
			return ERootMode::Planted;
		}

		// One cycle, looping, with one "contact" mark
		ActivityTimeline const& Timeline() const override
		{
			return m_timeline;
		}

		// The striking arms, the free arm of a one-hand strike if the rig has one, and the first spine chain
		std::vector<int> Chains(Rig const& rig) const override
		{
			// The spine carries the body drive
			std::vector<int> chains;
			for (auto side : HandSides())
			{
				// A missing arm is reported by 'Validate'
				if (auto arm = ArmChain(rig, side); arm >= 0)
					chains.push_back(arm);
			}
			if (auto free = FreeArm(rig); free >= 0)
				chains.push_back(free);
			if (auto spine = std::ranges::find(rig.chains, EChainRole::Spine, &Chain::role); spine != rig.chains.end())
				chains.push_back(static_cast<int>(spine - rig.chains.begin()));

			std::ranges::sort(chains);
			return chains;
		}

		// The foot opposite the striking hand stands forward (-Y) and the other foot back. A two-hand strike keeps the stance square.
		v4 StanceShift(Rig const& rig, int chain, float leg_reach) const override
		{
			// The product of the side signs is -1 for the opposite foot
			return v4(0, SideSign(rig.chains[chain].side) * HandSign() * m_swing.stagger * leg_reach, 0, 0);
		}

		// The phases and keys must be in order and the striking arms must exist
		void Validate(Rig const& rig, std::string_view context, std::vector<std::string>& errors) const override
		{
			// Check the timing and the torso
			auto const& s = m_swing;
			if (!(s.duration > 0))
				errors.push_back(std::format("{} needs a duration greater than zero", context));
			if (!(0 < s.windup && s.windup < s.contact && s.contact < s.follow && s.follow < 1))
				errors.push_back(std::format("{} needs 0 < windup < contact < follow < 1", context));
			if (!(s.max_stoop >= 0))
				errors.push_back(std::format("{} needs a max_stoop of zero or more", context));
			if (!(s.counter_swing >= 0))
				errors.push_back(std::format("{} needs a counter_swing of zero or more", context));

			// The keys must be in time order within one cycle, with the contact pose measured from the target
			if (s.keys.size() < 2)
				errors.push_back(std::format("{} needs at least two keys", context));
			for (size_t k = 0; k != s.keys.size(); ++k)
			{
				auto t = s.keys[k].time;
				if (!(t >= 0 && t < 1))
					errors.push_back(std::format("{} key {} needs a time in [0, 1)", context, k));
				if (k != 0 && !(t > s.keys[k - 1].time))
					errors.push_back(std::format("{} key {} needs a time later than the key before it", context, k));
			}
			auto contact_key = std::ranges::find_if(s.keys, [&](StrikeKey const& key) { return key.frame == EStrikeFrame::Strike && std::abs(key.time - s.contact) < ContactKeyTolerance; });
			if (contact_key == s.keys.end())
				errors.push_back(std::format("{} needs a key in the strike frame at the contact time ({})", context, s.contact));

			// Each striking side needs an arm, whose hand has a hold frame: an attachment on the arm's end bone
			for (auto side : HandSides())
			{
				auto arm = ArmChain(rig, side);
				if (arm < 0)
					errors.push_back(std::format("{} strikes with the {} hand, so it needs an arm chain on that side", context, rig_json::EnumName(side, rig_json::SideNames)));
				else if (std::ranges::find(rig.attachments, rig.chains[arm].bones.back(), &Attachment::bone) == rig.attachments.end())
					errors.push_back(std::format("{} strikes with the {} hand, so the hand needs an attachment on its end bone to hold tools by", context, rig_json::EnumName(side, rig_json::SideNames)));
			}
		}

		// The blow's shape and timing
		json::Object WriteParams() const override
		{
			// One member per parameter
			auto const& s = m_swing;
			return json::Object{
				{ "hands", rig_json::EnumName(s.hands, StrikeHandsNames) },
				{ "duration", s.duration },
				{ "windup", s.windup },
				{ "contact", s.contact },
				{ "follow", s.follow },
				{ "keys", WriteKeys(s.keys) },
				{ "spacing", s.spacing },
				{ "lean", s.lean },
				{ "windup_lean", s.windup_lean },
				{ "twist", s.twist },
				{ "side_bend", s.side_bend },
				{ "windup_crouch", s.windup_crouch },
				{ "crouch", s.crouch },
				{ "max_stoop", s.max_stoop },
				{ "stagger", s.stagger },
				{ "counter_swing", s.counter_swing },
			};
		}

		// Pose the body 'time' seconds into the cycle. The blow is planned at contact first: where the strike frame is, and how far the torso stoops
		// for the arms to reach the contact pose. The torso blends between its wind-up and contact drives, and each striking hand reaches for the
		// tool head's pose on the keyed path.
		void Evaluate(float time, ActivityInput const& input, ActivityOutput const& output) const override
		{
			// Find the phase, and plan the blow
			auto u = Clamp(time / m_swing.duration, 0.0f, 1.0f);
			auto phase = PhaseAt(u);
			auto plan = PlanBlow(input);

			// Blend the torso's drives. At contact the contact drive applies alone, so the shoulders are where the plan put them.
			auto chest_goal = input.spine >= 0 ? output.targets[input.spine].frame : xform::Identity();
			if (input.spine >= 0)
			{
				auto const& guide = input.guide[input.spine];
				auto drive = TorsoDrive{
					.yaw = phase.windup_weight * plan.windup.yaw + phase.contact_weight * plan.contact.yaw,
					.lean = phase.windup_weight * plan.windup.lean + phase.contact_weight * plan.contact.lean,
					.tilt = phase.windup_weight * plan.windup.tilt + phase.contact_weight * plan.contact.tilt,
					.hips = plan.windup.hips * phase.windup_weight + plan.contact.hips * phase.contact_weight,
				};
				DriveChest(drive, guide.base.pos, guide.frame.pos);
				ApplyTorsoDrive(output.targets[input.spine], drive, PelvisShare);
			}

			// The body frame sits on the striking shoulders and turns with the chest
			auto chest = input.spine >= 0 ? output.targets[input.spine].frame : xform::Identity();
			auto carry = input.spine >= 0 ? chest * Invert(input.guide[input.spine].frame) : xform::Identity();
			auto body = BodyFrame(input, plan, chest, carry.rot);

			// Each striking hand reaches for its tool head's pose on the path
			for (auto const& hand : plan.hands)
			{
				// The wrist is placed so that the held tool's head (or the fist) has the path's pose
				auto head = SamplePath(hand, body, plan.strike, plan.reach, u);
				auto& target = output.targets[hand.limb->chain];
				target.frame = head * Invert(ToolHead(*hand.limb, hand.tool));
				target.frame.rot = Normalise(target.frame.rot);

				// The elbow points down and out to the hand's side, turning with the chest
				target.pole = Normalise(Rotate(carry.rot, v4(hand.side * 0.5f, 0, -1, 0)));

				// A hand holding a tool with a handle radius closes onto its handle. A bare hand, or a tool without a radius, makes a fist.
				if (hand.tool && hand.tool->wrap > 0)
					output.wrap[hand.limb->chain] = hand.tool->wrap;
				else
					output.curl[hand.limb->chain] = GripCurl;
			}

			// The free hand of a one-hand strike keeps its place relative to the chest, so it turns and leans with the torso. It then balances the
			// blow: forward at the top of the wind-up and back at contact, following the torso's blend between its two drives.
			if (auto free = FreeArm(input.rig); free >= 0)
			{
				auto free_carry = chest * Invert(chest_goal);
				auto& target = output.targets[free];
				auto back = Rotate(free_carry.rot, v4::YAxis());
				auto travel = (phase.contact_weight - phase.windup_weight) * m_swing.counter_swing * WristReach(input.rig, free);
				target.frame = free_carry * target.frame;
				target.frame.pos += back * travel;
				target.pole = Rotate(free_carry.rot, target.pole);
			}
		}

		// The model-space pose of the tool head of the hand on 'side' for 'key', given the body and strike frames, and the arm's reach (which sets
		// the spacing of two fists). Keys of a right-hand strike are mirrored.
		xform KeyPose(StrikeKey const& key, ESide side, xform const& body, xform const& strike, float reach) const
		{
			// Mirror the key for a right-hand strike: negate X, and the rotation's components about the other axes
			auto pos = key.pos;
			auto rot = key.rot;
			if (m_swing.hands == EStrikeHands::Right)
			{
				pos.x = -pos.x;
				rot.y = -rot.y;
				rot.z = -rot.z;
			}

			// Spread two fists across the frame
			if (m_swing.hands == EStrikeHands::Both)
				pos.x += SideSign(side) * 0.5f * m_swing.spacing * reach;

			// Measure the pose in its frame
			auto local = xform(pos, RotationVector(rot));
			switch (key.frame)
			{
				case EStrikeFrame::Body: { return body * local; }
				case EStrikeFrame::Strike: { return strike * local; }
				default: throw std::runtime_error("Unknown strike frame");
			}
		}

	private:

		// The torso's blend at one moment of the cycle
		struct Phase
		{
			float windup_weight;   // How much of the wind-up drive the torso has
			float contact_weight;  // How much of the contact drive the torso has
		};

		// One striking hand. Positions are in model space.
		struct HandPlan
		{
			ActivityLimb const* limb;   // The striking arm
			ESide side_id;              // The arm's side
			float side;                 // The arm's side sign (see 'SideSign')
			std::optional<Tool> tool;   // The tool that the hand holds, if any
			v4 shoulder;                // The arm's root joint at contact
			v4 wrist;                   // The end bone's origin at contact
		};

		// The blow at contact: the torso's drives, the strike frame, and each striking hand
		struct BlowPlan
		{
			TorsoDrive windup;
			TorsoDrive contact;
			xform strike;                // The strike frame (see the top of this file)
			float reach;                 // The striking arms' mean reach
			std::vector<HandPlan> hands;
		};

		StrikeSwing m_swing;
		ActivityTimeline m_timeline;

		// The sides of the striking arms
		std::vector<ESide> HandSides() const
		{
			switch (m_swing.hands)
			{
				case EStrikeHands::Left: { return { ESide::Left }; }
				case EStrikeHands::Right: { return { ESide::Right }; }
				case EStrikeHands::Both: { return { ESide::Left, ESide::Right }; }
				default: throw std::runtime_error("Unknown strike hands");
			}
		}

		// The arm chain on the side opposite a one-hand strike's arm, or -1 for a two-hand strike or a rig without that arm
		int FreeArm(Rig const& rig) const
		{
			// Only a one-hand strike leaves a hand free
			switch (m_swing.hands)
			{
				case EStrikeHands::Left: { return ArmChain(rig, ESide::Right); }
				case EStrikeHands::Right: { return ArmChain(rig, ESide::Left); }
				case EStrikeHands::Both: { return -1; }
				default: throw std::runtime_error("Unknown strike hands");
			}
		}

		// The side sign of a one-hand strike's arm, or 0 for a two-hand strike, which twists and tilts neither way
		float HandSign() const
		{
			switch (m_swing.hands)
			{
				case EStrikeHands::Left: { return SideSign(ESide::Left); }
				case EStrikeHands::Right: { return SideSign(ESide::Right); }
				case EStrikeHands::Both: { return 0.0f; }
				default: throw std::runtime_error("Unknown strike hands");
			}
		}

		// The rotation given by an axis scaled by its angle
		static quat RotationVector(v4 const& rot)
		{
			// A tiny rotation is no rotation
			auto angle = Length(rot.w0());
			return angle > 1e-6f ? quat(rot.w0() / angle, angle) : quat::Identity();
		}

		// The torso's blend at 'u' in [0,1] through the cycle. Each phase starts where the previous one ends, and the recovery ends where the wind-up
		// starts, so the loop has no jumps. The contact drive applies alone from contact to the end of the follow-through.
		Phase PhaseAt(float u) const
		{
			auto const& s = m_swing;
			if (u < s.windup)
			{
				// Ease into the wind-up, leaning back
				return Phase{ .windup_weight = Ease(0, s.windup, u), .contact_weight = 0 };
			}
			if (u < s.contact)
			{
				// Turn from leaning back to leaning into the blow, speeding up towards contact
				auto x = (u - s.windup) / (s.contact - s.windup);
				auto x2 = x * x;
				return Phase{ .windup_weight = 1 - x2, .contact_weight = x2 };
			}
			if (u < s.follow)
			{
				// Stay in the blow through the follow-through
				return Phase{ .windup_weight = 0, .contact_weight = 1 };
			}

			// Ease back to the ready position
			return Phase{ .windup_weight = 0, .contact_weight = 1 - Ease(s.follow, 1, u) };
		}

		// The body frame: on the striking shoulders of a body whose chest is at 'chest', turned by 'carry' from the guide pose
		static xform BodyFrame(ActivityInput const& input, BlowPlan const& plan, xform const& chest, quat const& carry)
		{
			// The centre of the striking shoulders
			auto origin = v4::Zero();
			for (auto const& hand : plan.hands)
				origin += LimbRoot(input, hand.limb->chain, chest).w0();

			origin = plan.hands.empty() ? v4::Origin() : (origin / static_cast<float>(plan.hands.size())).w1();
			return xform(origin, carry);
		}

		// The tool head's pose for 'hand' at 'u' in [0,1] through the cycle. The keys are converted to model space, then the head moves through
		// them on a smooth looping curve, with each key's speed set by its neighbours, and turns between them at an even rate.
		xform SamplePath(HandPlan const& hand, xform const& body, xform const& strike, float reach, float u) const
		{
			// The key poses in model space
			auto const& keys = m_swing.keys;
			auto n = static_cast<int>(keys.size());
			std::vector<xform> poses;
			poses.reserve(n);
			for (auto const& key : keys)
				poses.push_back(KeyPose(key, hand.side_id, body, strike, reach));

			// Unroll the loop so that key 'j' of any cycle has a time and pose. Cycles before and after this one are a whole cycle earlier or later.
			auto index = [n](int j)
			{
				// Wrap the key index into the cycle
				return ((j % n) + n) % n;
			};
			auto time_of = [&](int j)
			{
				// The key's time plus the cycles it is offset by
				auto cycles = j < 0 ? -1.0f : j >= n ? 1.0f : 0.0f;
				return keys[index(j)].time + cycles;
			};
			auto pos_of = [&](int j)
			{
				// The key's position, which is the same in every cycle
				return poses[index(j)].pos;
			};
			auto tangent = [&](int j)
			{
				// The rate of change through key 'j', from its neighbours
				return (pos_of(j + 1) - pos_of(j - 1)) / (time_of(j + 1) - time_of(j - 1));
			};

			// Find the segment that 'u' is in. Before the first key, 'u' is in the last segment, which wraps into the next cycle.
			auto i = n - 1;
			if (u < keys[0].time)
			{
				u += 1.0f;
			}
			else
			{
				for (; i != 0 && u < keys[i].time; --i) {}
			}

			// Blend the segment's ends and tangents with cubic Hermite weights
			auto h = time_of(i + 1) - time_of(i);
			auto s = Clamp((u - time_of(i)) / h, 0.0f, 1.0f);
			auto s2 = s * s;
			auto s3 = s2 * s;
			auto pos =
				(2 * s3 - 3 * s2 + 1) * pos_of(i) +
				(s3 - 2 * s2 + s) * h * tangent(i) +
				(-2 * s3 + 3 * s2) * pos_of(i + 1) +
				(s3 - s2) * h * tangent(i + 1);

			// Turn evenly between the segment's ends
			auto rot = Slerp(poses[index(i)].rot, poses[index(i + 1)].rot, s);
			return xform(pos.w1(), Normalise(rot));
		}

		// The torso drives at the top of the wind-up and at contact, with 'stoop' extra forward lean at contact
		BlowPlan Drives(ActivityInput const& input, float stoop) const
		{
			// The hips drop in proportion to the spine's length. The sideways bend is towards the striking side (-X for the right hand).
			auto plan = BlowPlan{
				.windup = TorsoDrive{ .yaw = 0.5f * HandSign() * m_swing.twist, .lean = -m_swing.windup_lean },
				.contact = TorsoDrive{ .yaw = -HandSign() * m_swing.twist, .lean = m_swing.lean + stoop, .tilt = HandSign() * m_swing.side_bend },
				.strike = xform::Identity(),
				.reach = 0.0f,
				.hands = {},
			};
			if (input.spine >= 0)
			{
				// The chest swings about the hips
				auto const& guide = input.guide[input.spine];
				auto spine = Length(guide.frame.pos - guide.base.pos);
				plan.windup.hips = v4(0, 0, -m_swing.windup_crouch * spine, 0);
				plan.contact.hips = v4(0, 0, -m_swing.crouch * spine, 0);
				DriveChest(plan.windup, guide.base.pos, guide.frame.pos);
				DriveChest(plan.contact, guide.base.pos, guide.frame.pos);
			}
			return plan;
		}

		// The chest frame that the contact drive of 'plan' gives, or identity without a spine
		static xform ContactChest(ActivityInput const& input, BlowPlan const& plan)
		{
			// Apply the drive to a copy of the guide's spine goal, as 'Evaluate' does
			if (input.spine < 0)
				return xform::Identity();

			auto spine = input.guide[input.spine];
			ApplyTorsoDrive(spine, plan.contact, PelvisShare);
			return spine.frame;
		}

		// Plan the blow at contact (see 'BlowPlan')
		BlowPlan PlanBlow(ActivityInput const& input) const
		{
			// Find the striking arms among the limbs. Arms that do not walk in any family are not limbs, and do not strike.
			struct Arm
			{
				ActivityLimb const* limb;
				ESide side;
			};
			std::vector<Arm> arms;
			for (auto side : HandSides())
			{
				auto chain = ArmChain(input.rig, side);
				auto limb = std::ranges::find(input.limbs, chain, &ActivityLimb::chain);
				if (limb != input.limbs.end())
					arms.push_back(Arm{ .limb = &*limb, .side = side });
			}
			if (arms.empty())
				return Drives(input, 0);

			// Choose the contact point from the shoulders before any stoop. The tool head lands on the target's surface, on the side facing the
			// shoulders, at the height of the target's centre.
			auto chest = ContactChest(input, Drives(input, 0));
			auto centre = v4::Zero();
			auto reach = 0.0f;
			for (auto const& arm : arms)
			{
				centre += LimbRoot(input, arm.limb->chain, chest).w0();
				reach += arm.limb->reach;
			}
			centre = (centre / static_cast<float>(arms.size())).w1();
			reach /= static_cast<float>(arms.size());

			// Without a target the wrist lands at the default place, so a held tool's head reaches beyond it by the tool's length along the same line.
			// Only a lone hand holds the tool.
			auto tool = arms.size() == 1 ? input.targets.tool : std::nullopt;
			auto ahead = v4(0, -DefaultAhead, -DefaultDrop, 0);
			auto tool_length = tool ? Length(tool->head.pos.w0()) : 0.0f;
			auto point = centre + Normalise(ahead) * (Length(ahead) * reach + tool_length);
			auto radius = 0.0f;
			if (input.targets.strike)
			{
				// Measure the target in model space
				point = input.world_to_model * input.targets.strike->point;
				radius = input.targets.strike->radius;
			}

			// The strike frame faces the body from the target's surface, upright
			auto toward = v4(centre.x - point.x, centre.y - point.y, 0, 0);
			toward = LengthSq(toward) > 1e-8f ? Normalise(toward) : v4::YAxis();
			auto across = Cross(toward, v4::ZAxis());
			auto strike = xform((point + toward * radius).w1(), quat(m3x3(across, toward, v4::ZAxis())));

			// The contact key places each wrist relative to the strike frame, which does not move with the body
			auto const& contact_key = *std::ranges::find_if(m_swing.keys, [&](StrikeKey const& key) { return key.frame == EStrikeFrame::Strike && std::abs(key.time - m_swing.contact) < ContactKeyTolerance; });
			auto plan_hands = [&](float stoop)
			{
				// The shoulders move with the stooping chest
				auto plan = Drives(input, stoop);
				auto stooped = ContactChest(input, plan);
				plan.strike = strike;
				plan.reach = reach;
				for (auto const& arm : arms)
				{
					auto head = KeyPose(contact_key, arm.side, xform::Identity(), strike, reach);
					auto wrist = (head * Invert(ToolHead(*arm.limb, tool))).pos;
					plan.hands.push_back(HandPlan{
						.limb = arm.limb,
						.side_id = arm.side,
						.side = SideSign(arm.side),
						.tool = tool,
						.shoulder = LimbRoot(input, arm.limb->chain, stooped),
						.wrist = wrist,
					});
				}
				return plan;
			};
			auto reachable = [&](BlowPlan const& plan)
			{
				// Every wrist is within its arm's reach
				for (auto const& hand : plan.hands)
				{
					if (Length(hand.wrist - hand.shoulder) > MaxExtension * WristReach(input.rig, hand.limb->chain))
						return false;
				}
				return true;
			};

			// Stoop no more than needed. Leaning further forward brings the shoulders closer to a target that is low or ahead.
			auto plan = plan_hands(0);
			if (reachable(plan) || m_swing.max_stoop <= 0)
				return plan;

			auto most = plan_hands(m_swing.max_stoop);
			if (!reachable(most))
				return most;

			auto lo = 0.0f;
			auto hi = m_swing.max_stoop;
			for (int i = 0; i != StoopSearchSteps; ++i)
			{
				// Keep 'hi' reachable
				auto mid = 0.5f * (lo + hi);
				if (reachable(plan_hands(mid)))
					hi = mid;
				else
					lo = mid;
			}
			return plan_hands(hi);
		}

		// The length of the arm 'chain' from its root joint to its wrist: every bone except the end bone
		static float WristReach(Rig const& rig, int chain)
		{
			// The bones run from the root to the end bone
			auto length = 0.0f;
			auto const& bones = rig.chains[chain].bones;
			for (size_t i = 0; i + 1 != bones.size(); ++i)
				length += rig.bones[bones[i]].length;

			return length;
		}
	};
}
