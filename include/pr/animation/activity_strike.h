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
//  - Follow-through: the body moves from its contact pose to independently authored leans, twist and crouch.
//  - Recovery: the torso returns to its ready position, where the next cycle starts.
// The feet stay planted, with the foot opposite the striking hand a little forward. Authored lean and crouch alone set the torso pose;
// unreachable targets do not add extra body motion. The striking hands clench. The free hand of a one-hand strike moves with the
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
// The fists of a two-hand strike are either side of the keyed position, along the key's separation axis ('ax','ay','az', measured in the key
// frame, the key frame's X axis by default), and share its orientation. Between keys the separation axis turns with the key frames.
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
//        "frame": "body" | "strike", // the shared frame that corresponding sample poses are measured in
//        "interpolation": "smooth" | "corner" // smooth shares a tangent across the key; corner uses each adjacent segment's own direction
//      }, ...
//    ],
//    "samples": [{         // >= 1 distinct model-space contact points. Key layout and timing are shared across the whole blend space.
//    "x": 0, "y": -0.5, "z": 1.2,
//    "poses": [{ "x": 0.05, "y": -0.25, "z": 0.02, "rx": 0.5, "ry": 0, "rz": 0, "ax": 1, "ay": 0, "az": 0 }, ...], // one local head transform per shared key.
//                           // 'ax','ay','az' is the optional unit separation axis of a two-hand strike, (1,0,0) when omitted. Each sample's
//                           // axes at one key must be within 90 degrees of each other.
//    "spacing": 0.3,        // contact gap between fists in units of mean arm reach
//    "windup_spacing": 0.3, // ready and wind-up gap
//    "follow_spacing": 0.3, // gap at the end of follow-through
//    "lean": 0.25,          // signed torso lean at contact: positive forward, negative backward
//    "windup_lean": -0.15,  // signed torso lean at the top of the wind-up: positive forward, negative backward
//    "follow_lean": 0.25,   // signed torso lean at the end of follow-through, before recovery to ready
//    "twist": 0.4,          // signed torso turn at contact: positive brings the striking shoulder forward, negative takes it back. One-hand strikes only.
//    "windup_twist": 0.4,   // independent turn at wind-up, with the same sign convention as contact
//    "follow_twist": 0.4,   // independent turn at the end of follow-through, with the same sign convention as contact
//    "side_bend": 0.0,      // the torso's sideways bend at contact: positive lowers the striking shoulder, negative raises it. One-hand strikes only.
//    "windup_side_bend": 0.0, // independent sideways bend at wind-up, with the same sign convention as contact
//    "follow_side_bend": 0.0, // independent sideways bend at the end of follow-through, with the same sign convention as contact
//    "windup_crouch": 0.0,  // the hips' drop at the top of the wind-up, as a fraction of the spine's length
//    "crouch": 0.08,        // the hips' drop at contact, as a fraction of the spine's length
//    "follow_crouch": 0.08, // the hips' drop at the end of follow-through, as a fraction of the spine's length
//    "striking_foot_offset": -0.1, // signed forward offset of the striking-side foot in a one-hand strike, as a fraction of the legs' mean reach
//    "opposite_foot_offset": 0.1,  // independent signed forward offset of the opposite foot; zero keeps its normal stance position
//    "counter_swing": 0.12  // >= 0. The distance that the free hand of a one-hand strike swings back at contact, and forward at the top of the
//                           // wind-up, as a fraction of its arm's reach to the wrist
//    }, ...]
//  }
//
// Body controls and corresponding key positions interpolate linearly within a cached convex triangulation. Key rotations use hemisphere-aligned,
// normalized quaternion weights with signs fixed per key. Sample rotations must admit consistent shortest-rotation directions between every pair, and
// every temporal key segment, including the loop wrap, must keep one shortest-arc direction for every blend of the samples; contradictory sets are
// authoring errors. A line or plane is a valid partial domain. Outside that domain, transforms and controls come from the nearest
// boundary point; the actual strike point and normal remain unchanged. Without a strike target the first sample supplies the trajectory and body
// controls. Moving a target changes the intended stance; normal footfalls move the feet.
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
#include "pr/animation/blend_space.h"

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

	// Whether a key shares one path tangent or allows a sharp change between its incoming and outgoing segments.
	enum class EStrikeInterpolation
	{
		Smooth,
		Corner,
	};

	// The names of interpolation values in file order.
	inline constexpr std::array<std::string_view, 2> StrikeInterpolationNames = { "smooth", "corner" };

	// Shared phase and coordinate frame for corresponding tool-head poses in every sample.
	struct StrikeKey
	{
		float time;          // The fraction of the cycle, in [0,1)
		EStrikeFrame frame;  // The frame that 'pos' and 'rot' are measured in
		EStrikeInterpolation interpolation = EStrikeInterpolation::Smooth;
	};

	// One sample's tool-head transform, authored for a left-hand strike in its shared key's frame.
	struct StrikePose
	{
		v4 pos;              // The head's position in the frame (metres, w = 1)
		v4 rot;              // The head's orientation in the frame: a rotation axis scaled by its angle in radians (w = 0)
		v4 across = v4::XAxis(); // Two-hand strikes: the unit direction in the frame from the midpoint towards the left fist (w = 0)
	};

	// The default keys: an overhead chop sized for a small biped, with the wind-up ending at 0.45, contact at 0.6, and the follow-through ending at 0.75
	inline std::vector<StrikeKey> DefaultStrikeKeys()
	{
		// Ready, the top of the wind-up with the tool laid back over the shoulder, mid-swing, contact, and the follow-through
		return {
			StrikeKey{ .time = 0.00f, .frame = EStrikeFrame::Body },
			StrikeKey{ .time = 0.45f, .frame = EStrikeFrame::Body },
			StrikeKey{ .time = 0.53f, .frame = EStrikeFrame::Body },
			StrikeKey{ .time = 0.60f, .frame = EStrikeFrame::Strike },
			StrikeKey{ .time = 0.75f, .frame = EStrikeFrame::Body },
		};
	}

	// Default transforms corresponding to DefaultStrikeKeys, sized for a small biped.
	inline std::vector<StrikePose> DefaultStrikePoses()
	{
		// Ready, wind-up, mid-swing, contact and follow-through share their phase layout across samples.
		return {
			StrikePose{ .pos = v4(0.05f, -0.25f, 0.02f, 1), .rot = v4(0.52f, 0, 0, 0) },
			StrikePose{ .pos = v4(0.05f, 0.25f, 0.22f, 1), .rot = v4(-1.75f, 0, 0, 0) },
			StrikePose{ .pos = v4(0.05f, -0.17f, 0.44f, 1), .rot = v4(0.35f, 0, 0, 0) },
			StrikePose{ .pos = v4(0, 0, 0, 1), .rot = v4(1.92f, 0, 0, 0) },
			StrikePose{ .pos = v4(0.05f, -0.30f, -0.30f, 1), .rot = v4(2.62f, 0, 0, 0) },
		};
	}

	// Target-dependent body controls. Key layout and phase timing belong to the whole activity.
	struct StrikeMotion
	{
		float spacing = 0.3f;
		float windup_spacing = 0.3f;
		float follow_spacing = 0.3f;
		float lean = 0.25f;
		float windup_lean = -0.15f;
		float follow_lean = 0.25f;
		float twist = 0.4f;
		float windup_twist = 0.4f;
		float follow_twist = 0.4f;
		float side_bend = 0.0f;
		float windup_side_bend = 0.0f;
		float follow_side_bend = 0.0f;
		float windup_crouch = 0.0f;
		float crouch = 0.08f;
		float follow_crouch = 0.08f;
		float striking_foot_offset = -0.1f;
		float opposite_foot_offset = 0.1f;
		float counter_swing = 0.12f;
	};

	// One canonical description drives native serialization, interpolation and the generated Blender editors.
	struct StrikeMotionField
	{
		char const* name;
		float minimum;
		float maximum;
		float StrikeMotion::* member;
	};
	inline constexpr std::array StrikeMotionFields{
		StrikeMotionField{"spacing", 0, 100, &StrikeMotion::spacing},
		StrikeMotionField{"windup_spacing", 0, 100, &StrikeMotion::windup_spacing},
		StrikeMotionField{"follow_spacing", 0, 100, &StrikeMotion::follow_spacing},
		StrikeMotionField{"lean", -1, 1, &StrikeMotion::lean},
		StrikeMotionField{"windup_lean", -1, 1, &StrikeMotion::windup_lean},
		StrikeMotionField{"follow_lean", -1, 1, &StrikeMotion::follow_lean},
		StrikeMotionField{"twist", -1, 1, &StrikeMotion::twist},
		StrikeMotionField{"windup_twist", -1, 1, &StrikeMotion::windup_twist},
		StrikeMotionField{"follow_twist", -1, 1, &StrikeMotion::follow_twist},
		StrikeMotionField{"side_bend", -0.8f, 0.8f, &StrikeMotion::side_bend},
		StrikeMotionField{"windup_side_bend", -0.8f, 0.8f, &StrikeMotion::windup_side_bend},
		StrikeMotionField{"follow_side_bend", -0.8f, 0.8f, &StrikeMotion::follow_side_bend},
		StrikeMotionField{"windup_crouch", 0, 0.8f, &StrikeMotion::windup_crouch},
		StrikeMotionField{"crouch", 0, 0.8f, &StrikeMotion::crouch},
		StrikeMotionField{"follow_crouch", 0, 0.8f, &StrikeMotion::follow_crouch},
		StrikeMotionField{"striking_foot_offset", -0.4f, 0.4f, &StrikeMotion::striking_foot_offset},
		StrikeMotionField{"opposite_foot_offset", -0.4f, 0.4f, &StrikeMotion::opposite_foot_offset},
		StrikeMotionField{"counter_swing", 0, 0.5f, &StrikeMotion::counter_swing},
	};

	// One complete trajectory and body-control sample at a model-space contact position.
	struct StrikeSample
	{
		v4 position = v4::Origin();
		StrikeMotion motion = {};
		std::vector<StrikePose> poses = DefaultStrikePoses();
	};

	// One strike definition: shared key layout/timing and a convex trajectory/body-control blend space.
	struct StrikeSwing
	{
		EStrikeHands hands = EStrikeHands::Right;
		float duration = 1.2f;
		float windup = 0.45f;
		float contact = 0.6f;
		float follow = 0.75f;
		std::vector<StrikeKey> keys = DefaultStrikeKeys();
		std::vector<StrikeSample> samples = { StrikeSample{} };
	};

	// A looping swinging blow. See the top of this file.
	struct Strikes : IActivity
	{
		// The fraction of the chest's turn that the pelvis also turns
		static constexpr float PelvisShare = 0.4f;

		// Where the wrist lands without a strike target: this far forward of and below the shoulders, in units of the arm's reach. A held tool reaches
		// further along the same line by its length.
		static constexpr float DefaultAhead = 0.75f;
		static constexpr float DefaultDrop = 0.3f;

		// The angle (radians) by which each bone of a bare striking hand's digits curls towards the palm to make a fist. A hand holding a tool closes
		// around the tool's handle instead (see 'Tool::wrap').
		static constexpr float GripCurl = 1.2f;

		// The largest difference between the contact key's time and 'contact'
		static constexpr float ContactKeyTolerance = 1e-4f;

		// The largest difference between 1 and the length of a key's two-hand separation axis
		static constexpr float SeparationAxisTolerance = 1e-3f;

		// How far inside one hemisphere all samples' two-hand separation axes at the ends of a same-frame segment must lie. Each axis's dot product
		// with the normalised sum of those axes must be greater than this margin. For a single sample the sum is the bisector of the turn, so a
		// margin of 0.01 allows turns of up to about 178.9 degrees.
		static constexpr float SeparationTurnMargin = 0.01f;

		// Construct from the blow's shape; contradictory sample rotations throw std::invalid_argument. 'Validate' checks it against a rig.
		explicit Strikes(StrikeSwing swing)
			: m_swing(std::move(swing))
			, m_blend_space(SamplePositions(m_swing))
			, m_sample_rotations(SampleRotations(m_swing))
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

		// Blend body controls at a model-space contact; outside targets use the nearest boundary, never a displaced actual contact.
		StrikeMotion Motion(std::optional<v4> contact) const
		{
			// Without an explicit target, the first authored sample supplies the default body pose.
			if (!contact)
				return m_swing.samples.front().motion;
			auto weights = m_blend_space.Evaluate(*contact);
			auto motion = StrikeMotion{};
			for (auto const& field : StrikeMotionFields)
			{
				// Convex weights preserve the authored control ranges and interpolate before IK.
				motion.*field.member = 0;
				for (int k = 0; k != 4; ++k)
					motion.*field.member += weights.values[k] * (m_swing.samples[weights.indices[k]].motion.*field.member);
			}
			return motion;
		}

		// Blend corresponding local transforms before frame placement and IK; rotations use a common quaternion hemisphere.
		std::vector<StrikePose> Poses(std::optional<v4> contact) const
		{
			// A missing target uses the same first-sample default as the body controls.
			if (!contact)
				return m_swing.samples.front().poses;

			// Use the nearest convex-domain boundary without changing the actual strike point.
			auto weights = m_blend_space.Evaluate(*contact);
			auto poses = std::vector<StrikePose>{};
			poses.reserve(m_swing.keys.size());
			for (size_t i = 0; i != m_swing.keys.size(); ++i)
			{
				// Fixed signs prevent orientation jumps when sample weights exchange their order.
				auto position = v4::Zero();
				auto rotation = v4::Zero();
				auto across = v4::Zero();
				for (int k = 0; k != 4; ++k)
				{
					// The same convex weights drive position, orientation and separation axis at every corresponding key.
					auto const& pose = m_swing.samples[weights.indices[k]].poses[i];
					position += weights.values[k] * pose.pos;
					rotation += weights.values[k] * m_sample_rotations[i][weights.indices[k]];
					across += weights.values[k] * pose.across;
				}

				// The samples' axes at one key are within 90 degrees of each other, so their convex blend is never zero.
				auto axis_angle = AxisAngle(Normalise(quat(rotation)));
				poses.push_back(StrikePose{ .pos = position.w1(), .rot = axis_angle.axis * axis_angle.angle, .across = Normalise(across.w0()) });
			}
			return poses;
		}

		// The body-control lookup position, for authoring coverage diagnostics only.
		v4 BlendPoint(v4 contact) const
		{
			// A projected lookup must never replace the actual strike target.
			return m_blend_space.Evaluate(contact).point;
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

			// Corresponding sample poses share one ordered phase/frame layout.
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
					.interpolation = ParseEnum<EStrikeInterpolation>(ReadString(Member(kobj, "interpolation", kctx), kctx + ".interpolation"), StrikeInterpolationNames, kctx + ".interpolation"),
				});
			}

			// All body controls are samples within this activity, not independently loaded animations.
			auto samples = std::vector<StrikeSample>{};
			auto const& sample_list = ReadArray(Member(params, "samples", context), context + ".samples");
			for (auto const& value : sample_list)
			{
				// The same field table owns reading and editor ranges.
				auto const& object = ReadObject(value, context + ".samples");
				auto sample = StrikeSample{
					.position = v4(ReadFloat(Member(object, "x", context), context), ReadFloat(Member(object, "y", context), context), ReadFloat(Member(object, "z", context), context), 1),
					.poses = {},
				};
				for (auto const& pose_value : ReadArray(Member(object, "poses", context), context + ".samples.poses"))
				{
					// Every sample owns exactly one transform per shared key.
					auto const& pose = ReadObject(pose_value, context + ".samples.poses");
					auto field = [&](char const* name)
					{
						// Pose coordinates use the same metre/radian convention as authored controls.
						return ReadFloat(Member(pose, name, context), context);
					};
					auto optional = [&](char const* name, float value)
					{
						// The separation axis is optional; a missing component takes the key frame's X axis component.
						auto member = pose.find(name);
						return member != nullptr ? ReadFloat(*member, context) : value;
					};
					sample.poses.push_back(StrikePose{ .pos = v4(field("x"), field("y"), field("z"), 1), .rot = v4(field("rx"), field("ry"), field("rz"), 0), .across = v4(optional("ax", 1), optional("ay", 0), optional("az", 0), 0) });
				}
				for (auto const& field : StrikeMotionFields)
				{
					// Invalid source parameters fail at the native file boundary.
					auto number = ReadFloat(Member(object, field.name, context), context);
					if (!IsFinite(number) || number < field.minimum || number > field.maximum)
						throw std::invalid_argument(std::format("{}: sample '{}' is outside its editor range", context, field.name));
					sample.motion.*field.member = number;
				}
				samples.push_back(sample);
			}
			auto swing = StrikeSwing{
				.hands = ParseEnum<EStrikeHands>(ReadString(Member(params, "hands", context), context + ".hands"), StrikeHandsNames, context + ".hands"),
				.duration = real("duration"),
				.windup = real("windup"),
				.contact = real("contact"),
				.follow = real("follow"),
				.keys = std::move(keys),
				.samples = std::move(samples),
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
					{ "interpolation", rig_json::EnumName(key.interpolation, StrikeInterpolationNames) },
				});
			}
			return list;
		}

		// Serialize one sample's corresponding local transforms without duplicating phase/frame metadata.
		static json::Array WritePoses(std::vector<StrikePose> const& poses)
		{
			// Rotation vectors preserve the source-file convention; interpolation converts them to unit quaternions.
			auto list = json::Array{};
			for (auto const& pose : poses)
			{
				// Keep every transform in shared-key order.
				list.push_back(json::Object{
					{"x", pose.pos.x}, {"y", pose.pos.y}, {"z", pose.pos.z},
					{"rx", pose.rot.x}, {"ry", pose.rot.y}, {"rz", pose.rot.z},
					{"ax", pose.across.x}, {"ay", pose.across.y}, {"az", pose.across.z},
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

			// The key layout is shared; each sample owns its corresponding transforms.
			json::Array frames;
			for (auto name : StrikeFrameNames)
				frames.push_back(name);
			json::Array interpolation;
			for (auto name : StrikeInterpolationNames)
				interpolation.push_back(name);

			// Key times are half-open in [0,1), so the largest valid time is the float just below 1.
			json::Array fields;
			fields.push_back(json::Object{ { "name", "time" }, { "kind", "float" }, { "min", 0.0f }, { "max", std::nextafter(1.0f, 0.0f) }, { "default", 0.0f } });
			fields.push_back(json::Object{ { "name", "frame" }, { "kind", "enum" }, { "items", std::move(frames) }, { "default", "body" } });
			fields.push_back(json::Object{ { "name", "interpolation" }, { "kind", "enum" }, { "items", std::move(interpolation) }, { "default", "smooth" } });

			params.push_back(json::Object{ { "name", "keys" }, { "kind", "list" }, { "min_items", 2 }, { "fields", std::move(fields) }, { "default", WriteKeys(defaults.keys) } });

			// Sample positions have no application-specific distance cap; callers define the supported contact domain.
			auto sample_fields = json::Array{};
			for (auto axis : { "x", "y", "z" })
				sample_fields.push_back(json::Object{ {"name", axis}, {"kind", "float"}, {"min", -std::numeric_limits<float>::max()}, {"max", std::numeric_limits<float>::max()}, {"default", 0.0f} });
			for (auto const& field : StrikeMotionFields)
				sample_fields.push_back(json::Object{ {"name", field.name}, {"kind", "float"}, {"min", field.minimum}, {"max", field.maximum}, {"default", StrikeMotion{}.*field.member} });
			auto pose_fields = json::Array{};
			for (auto name : {"x", "y", "z", "rx", "ry", "rz"})
			{
				// Key transforms are edited as objects, with no guessed application-specific coordinate limits.
				pose_fields.push_back(json::Object{ {"name", name}, {"kind", "float"}, {"min", -std::numeric_limits<float>::max()}, {"max", std::numeric_limits<float>::max()}, {"default", 0.0f} });
			}
			for (auto [name, value] : {std::pair{"ax", 1.0f}, std::pair{"ay", 0.0f}, std::pair{"az", 0.0f}})
			{
				// The separation axis is a unit direction, defaulting to the key frame's X axis.
				pose_fields.push_back(json::Object{ {"name", name}, {"kind", "float"}, {"min", -1.0f}, {"max", 1.0f}, {"default", value} });
			}
			sample_fields.push_back(json::Object{ {"name", "poses"}, {"kind", "list"}, {"min_items", 2}, {"fields", std::move(pose_fields)}, {"default", WritePoses(defaults.samples.front().poses)} });
			auto sample_default = json::Object{ {"x", 0.0f}, {"y", 0.0f}, {"z", 0.0f} };
			for (auto const& field : StrikeMotionFields)
				sample_default[field.name] = StrikeMotion{}.*field.member;
			sample_default["poses"] = WritePoses(defaults.samples.front().poses);
			params.push_back(json::Object{ {"name", "samples"}, {"kind", "list"}, {"min_items", 1}, {"fields", std::move(sample_fields)}, {"default", json::Array{std::move(sample_default)}} });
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

		// Each foot of a one-hand strike has its own forward offset. A two-hand strike keeps the stance square.
		v4 StanceShift(Rig const& rig, int chain, float leg_reach, std::optional<v4> contact) const override
		{
			// A centred leg or a two-hand strike has no striking/opposite side.
			auto side = SideSign(rig.chains[chain].side) * HandSign();
			if (side == 0)
				return v4::Zero();

			// Forward is model -Y; independent values leave the other foot's intended contact unchanged.
			auto motion = Motion(contact);
			auto offset = side > 0 ? motion.striking_foot_offset : motion.opposite_foot_offset;
			return v4(0, -offset * leg_reach, 0, 0);
		}

		// The phases and keys must be in order and the striking arms must exist and walk
		void Validate(Rig const& rig, std::span<int const> walking, std::string_view context, std::vector<std::string>& errors) const override
		{
			// Check the timing and the torso
			auto const& s = m_swing;
			if (!(s.duration > 0))
				errors.push_back(std::format("{} needs a duration greater than zero", context));
			if (!(0 < s.windup && s.windup < s.contact && s.contact < s.follow && s.follow < 1))
				errors.push_back(std::format("{} needs 0 < windup < contact < follow < 1", context));
			for (auto const& sample : s.samples)
			{
				// Typed callers follow the same body-control contract as file input.
				for (auto const& field : StrikeMotionFields)
				{
					// Invalid numeric values cannot participate in interpolation.
					auto value = sample.motion.*field.member;
					if (!IsFinite(value) || value < field.minimum || value > field.maximum)
						errors.push_back(std::format("{} sample '{}' is outside its editor range", context, field.name));
				}
			}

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

			// Each striking side needs an arm, whose hand has a hold frame: an attachment on the arm's end bone. Only walking limbs are posed by
			// activities, so an arm missing from every footfall would leave its side of the strike unanimated.
			for (auto side : HandSides())
			{
				auto arm = ArmChain(rig, side);
				if (arm < 0)
					errors.push_back(std::format("{} strikes with the {} hand, so it needs an arm chain on that side", context, rig_json::EnumName(side, rig_json::SideNames)));
				else if (std::ranges::find(rig.attachments, rig.chains[arm].bones.back(), &Attachment::bone) == rig.attachments.end())
					errors.push_back(std::format("{} strikes with the {} hand, so the hand needs an attachment on its end bone to hold tools by", context, rig_json::EnumName(side, rig_json::SideNames)));
				else if (!std::ranges::binary_search(walking, arm))
					errors.push_back(std::format("{} strikes with the {} hand, so its arm's palm must appear in a gait footfall", context, rig_json::EnumName(side, rig_json::SideNames)));
			}
		}

		// The blow's shape and timing
		json::Object WriteParams() const override
		{
			// One member per parameter
			auto const& s = m_swing;
			auto samples = json::Array{};
			for (auto const& sample : s.samples)
			{
				// Each model-space point stores one complete body-control vector.
				auto object = json::Object{ {"x", sample.position.x}, {"y", sample.position.y}, {"z", sample.position.z} };
				for (auto const& field : StrikeMotionFields)
					object[field.name] = sample.motion.*field.member;
				object["poses"] = WritePoses(sample.poses);
				samples.push_back(std::move(object));
			}
			return json::Object{
				{ "hands", rig_json::EnumName(s.hands, StrikeHandsNames) },
				{ "duration", s.duration },
				{ "windup", s.windup },
				{ "contact", s.contact },
				{ "follow", s.follow },
				{ "keys", WriteKeys(s.keys) },
				{ "samples", std::move(samples) },
			};
		}

		// Pose the body 'time' seconds into the cycle. The blow is planned at contact first: the strike frame and authored torso pose
		// for the arms to reach the contact pose. The torso blends its wind-up, contact and follow-through controls, and each striking hand reaches for the
		// tool head's pose on the keyed path.
		void Evaluate(float time, ActivityInput const& input, ActivityOutput const& output) const override
		{
			// Runtime playback and authoring share the same target calculation.
			EvaluateFrames(time, input, output);
		}

		// The model-space frames used to interpret this strike's authored keys.
		struct KeyFrames
		{
			xform body;
			xform strike;
			xform path; // Before fist separation, with the authored left rotation for two hands.
			v4 across;  // Two-hand strikes: the model-space unit direction from the path towards the left fist. Zero otherwise.
		};

		// Evaluate the strike and return its key frames, so an authoring tool can capture poses in the same spaces as playback.
		KeyFrames EvaluateFrames(float time, ActivityInput const& input, ActivityOutput const& output) const
		{
			// Find the phase, and plan the blow
			auto u = Clamp(time / m_swing.duration, 0.0f, 1.0f);
			auto phase = PhaseAt(u);
			auto plan = PlanBlow(input);

			// Blend the torso's drives. At contact the contact drive applies alone, so the shoulders are where the plan put them.
			auto chest_goal = input.spine >= 0 ? output.targets[input.spine].frame : xform::Identity();
			if (input.spine >= 0)
			{
				// Follow-through can deepen or release the contact crouch, measured along model Z in spine-length units.
				auto const& guide = input.guide[input.spine];
				auto follow_drop = phase.follow_weight * (plan.motion.follow_crouch - plan.motion.crouch) * Length(guide.frame.pos - guide.base.pos);
				auto drive = TorsoDrive{
					.yaw = phase.windup_weight * plan.windup.yaw + phase.contact_weight * plan.contact.yaw - phase.follow_weight * HandSign() * (plan.motion.follow_twist - plan.motion.twist),
					.lean = phase.windup_weight * plan.windup.lean + phase.contact_weight * plan.contact.lean + phase.follow_weight * (plan.motion.follow_lean - plan.contact.lean),
					.tilt = phase.windup_weight * plan.windup.tilt + phase.contact_weight * plan.contact.tilt + phase.follow_weight * HandSign() * (plan.motion.follow_side_bend - plan.motion.side_bend),
					.hips = plan.windup.hips * phase.windup_weight + plan.contact.hips * phase.contact_weight - v4::ZAxis() * follow_drop,
				};
				DriveChest(drive, guide.base.pos, guide.frame.pos);
				ApplyTorsoDrive(output.targets[input.spine], drive, PelvisShare);
			}

			// The body frame sits on the striking shoulders and turns with the chest
			auto chest = input.spine >= 0 ? output.targets[input.spine].frame : xform::Identity();
			auto carry = input.spine >= 0 ? chest * Invert(input.guide[input.spine].frame) : xform::Identity();
			auto body = BodyFrame(input, plan, chest, carry.rot);

			// A posture with no participating striking limb has torso drives but no hand trajectory.
			auto [path, across] = plan.hands.empty() ? std::pair{xform::Identity(), v4::Zero()} : SamplePath(body, plan.strike, plan.poses, u);

			// Keep the wind-up gap at rest, so the fists do not converge during recovery.
			auto const& motion = plan.motion;
			auto spacing = (1 - phase.contact_weight) * motion.windup_spacing + (phase.contact_weight - phase.follow_weight) * motion.spacing + phase.follow_weight * motion.follow_spacing;
			for (auto const& hand : plan.hands)
			{
				// Separate the goals after interpolation so changing key frames cannot shrink the gap.
				auto head = path;
				if (m_swing.hands == EStrikeHands::Both)
				{
					// The left hold frame has +Y along the fingers, the right has -Y. Reflect the palm (+X) and thumb (+Z)
					// across the midpoint plane and reverse local Y to keep a proper rotation. The two reflections equal two half turns.
					head.pos += across * (hand.side * 0.5f * spacing * plan.reach);
					if (hand.side < 0)
						head.rot = quat(across.x, across.y, across.z, 0) * path.rot * quat(0, 1, 0, 0);
				}

				// The wrist is placed so that the held tool's head (or the fist) has the path's pose
				auto& target = output.targets[hand.limb->chain];
				target.frame = head * Invert(ToolHead(*hand.limb, hand.tool));
				target.frame.rot = Normalise(target.frame.rot);

				// The elbow points down and out to the hand's side, turning with the chest
				target.pole = Normalise(Rotate(carry.rot, v4(hand.side * 0.5f, 0, -1, 0)));

				// Only bare hands use the authored pose. Tool grips depend on the handle radius.
				if (hand.tool && hand.tool->wrap > 0)
					output.wrap[hand.limb->chain] = hand.tool->wrap;
				else if (!hand.tool && !output.fist.empty())
					output.fist[hand.limb->chain] = 1.0f;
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
				auto travel = (phase.contact_weight - phase.windup_weight) * plan.motion.counter_swing * WristReach(input.rig, free);
				target.frame = free_carry * target.frame;
				target.frame.pos += back * travel;
				target.pole = Rotate(free_carry.rot, target.pole);
			}
			return KeyFrames{ .body = body, .strike = plan.strike, .path = path, .across = across };
		}

		// The model-space tool head or shared fist midpoint. Right-only strikes mirror the authored key.
		xform KeyPose(StrikeKey const& key, StrikePose const& pose, xform const& body, xform const& strike) const
		{
			// Mirror the key for a right-hand strike: negate X, and the rotation's components about the other axes
			auto pos = pose.pos;
			auto rot = pose.rot;
			if (m_swing.hands == EStrikeHands::Right)
			{
				pos.x = -pos.x;
				rot.y = -rot.y;
				rot.z = -rot.z;
			}

			// Measure the pose in its frame
			return ReferenceFrame(key, body, strike) * xform(pos, RotationVector(rot));
		}

	private:

		// The source frame defines both the key's axes and the direction separating two fists.
		static xform const& ReferenceFrame(StrikeKey const& key, xform const& body, xform const& strike)
		{
			// Frame selection belongs to the shared key layout.
			switch (key.frame)
			{
				case EStrikeFrame::Body: { return body; }
				case EStrikeFrame::Strike: { return strike; }
				default: throw std::runtime_error("Unknown strike frame");
			}
		}

		// The torso's blend at one moment of the cycle
		struct Phase
		{
			float windup_weight;   // How much of the wind-up drive the torso has
			float contact_weight;  // How much of the contact drive the torso has
			float follow_weight = 0; // How much the body controls have moved from contact towards their follow-through values
		};

		// One striking hand. Positions are in model space.
		struct HandPlan
		{
			ActivityLimb const* limb;   // The striking arm
			float side;                 // The arm's side sign (see 'SideSign')
			std::optional<Tool> tool;   // The tool that the hand holds, if any
		};

		// The blow at contact: the torso's drives, the strike frame, and each striking hand
		struct BlowPlan
		{
			StrikeMotion motion;
			std::vector<StrikePose> poses;
			TorsoDrive windup;
			TorsoDrive contact;
			xform strike;                // The strike frame (see the top of this file)
			float reach;                 // The striking arms' mean reach
			std::vector<HandPlan> hands;
		};

		StrikeSwing m_swing;
		BlendSpace m_blend_space;
		std::vector<std::vector<v4>> m_sample_rotations;
		ActivityTimeline m_timeline;

		// Extract the interpolation sites once, when an activity is constructed. Accepted separation axes are normalised in place, so the checks below
		// and the samplers see exact unit directions.
		static std::vector<v4> SamplePositions(StrikeSwing& swing)
		{
			// Geometry validation belongs to BlendSpace's construction boundary.
			auto positions = std::vector<v4>{};
			for (auto& sample : swing.samples)
			{
				// Reject malformed trajectories at the construction boundary, before evaluation indexes corresponding keys.
				if (sample.poses.size() != swing.keys.size())
					throw std::invalid_argument("Each strike sample needs one pose per shared key");
				for (auto& pose : sample.poses)
				{
					// Non-finite source transforms cannot define a valid path or rotation. The separation axis must be a direction.
					if (!IsFinite(pose.pos) || !IsFinite(pose.rot))
						throw std::invalid_argument("Strike sample poses must be finite");
					if (!IsFinite(pose.across) || pose.across.w != 0 || !FEqlAbsolute(Length(pose.across), 1.0f, SeparationAxisTolerance))
						throw std::invalid_argument("Strike sample separation axes must be unit directions");

					pose.across = Normalise(pose.across);
				}
				positions.push_back(sample.position);
			}

			// Any convex blend of one key's separation axes must have a direction, so the axes cannot be 90 degrees or more apart.
			for (size_t i = 0; i != swing.keys.size(); ++i)
			{
				// Compare each pair of samples at this key
				for (size_t a = 0; a != swing.samples.size(); ++a)
				{
					// Pairs are symmetric, so only later samples are compared
					for (size_t b = a + 1; b < swing.samples.size(); ++b)
					{
						// A non-positive dot product lets the weighted sum cancel
						if (Dot(swing.samples[a].poses[i].across, swing.samples[b].poses[i].across) <= 0)
							throw std::invalid_argument("Strike sample separation axes at one key must be within 90 degrees of each other");
					}
				}
			}

			// The separation axis turns along the shorter great circle from the blended axis at one key to the blended axis at the next. Opposite axes
			// have no shorter way, and a small change near them reverses the turn. The blended start and end axes are positive combinations of the
			// samples' axes at the segment's ends, so they can only be opposite when those axes do not all lie in one open hemisphere. The normalised
			// sum of the axes is used as the hemisphere's centre; this is conservative but exact for a single sample, where it bisects the turn.
			// Keys in different frames turn by the runtime rotation between the frames, which is not known here, so only same-frame segments are checked.
			if (swing.hands == EStrikeHands::Both)
			{
				// Check each segment, including the one that wraps from the last key to the first
				auto n = swing.keys.size();
				for (size_t i = 0; i != n; ++i)
				{
					// Sum every sample's axes at the segment's ends
					auto j = (i + 1) % n;
					if (swing.keys[i].frame != swing.keys[j].frame)
						continue;

					auto centre = v4::Zero();
					for (auto const& sample : swing.samples)
						centre += sample.poses[i].across + sample.poses[j].across;

					// Every axis must lie well inside the hemisphere around the sum. A sum near zero means the axes cancel, so no hemisphere is found.
					auto length = Length(centre);
					for (size_t s = 0; s != swing.samples.size(); ++s)
					{
						// Compare both of this sample's axes against the scaled margin, which avoids dividing by a tiny length
						auto const& poses = swing.samples[s].poses;
						if (Dot(centre, poses[i].across) <= SeparationTurnMargin * length || Dot(centre, poses[j].across) <= SeparationTurnMargin * length)
							throw std::invalid_argument(std::format("Strike sample {} turns its separation axis to nearly opposite between keys {} and {}, so the blended turn has no clear direction", s + 1, i + 1, j + 1));
					}
				}
			}
			return positions;
		}

		// Prepare fixed quaternion signs per key without changing the authored rotation vectors; reject contradictory shortest-rotation pairs.
		static std::vector<std::vector<v4>> SampleRotations(StrikeSwing const& swing)
		{
			// A nearly orthogonal pair has no numerically reliable shortest-rotation direction. Allow float roundoff around that half-turn tie.
			auto const roundoff = 8 * std::numeric_limits<float>::epsilon();
			auto rotations = std::vector<std::vector<v4>>(swing.keys.size(), std::vector<v4>(swing.samples.size()));
			for (size_t key = 0; key != swing.keys.size(); ++key)
			{
				// Keep the source representation intact for export and resolve sign constraints independently for each shared key.
				auto& row = rotations[key];
				for (size_t sample = 0; sample != swing.samples.size(); ++sample)
					row[sample] = RotationVector(swing.samples[sample].poses[key].rot).xyzw;

				// Propagate pairwise sign constraints through each connected component; half-turn ties do not connect components.
				auto signs = std::vector<int>(row.size(), 0);
				for (size_t seed = 0; seed != row.size(); ++seed)
				{
					if (signs[seed] != 0)
						continue;

					signs[seed] = 1;
					auto pending = std::vector<size_t>{seed};
					for (size_t head = 0; head != pending.size(); ++head)
					{
						auto current = pending[head];
						for (size_t next = 0; next != row.size(); ++next)
						{
							auto dot = Dot(row[current], row[next]);
							if (std::abs(dot) <= roundoff)
								continue;

							auto sign = dot < 0 ? -signs[current] : signs[current];
							if (signs[next] != 0 && signs[next] != sign)
								throw std::invalid_argument("Strike key " + std::to_string(key + 1) + " has contradictory sample rotations at samples " + std::to_string(current + 1) + " and " + std::to_string(next + 1));
							if (signs[next] != 0)
								continue;

							signs[next] = sign;
							pending.push_back(next);
						}
					}
				}

				// Convex interpolation now uses one consistent representative of each rotation, regardless of the query's weights.
				for (size_t sample = 0; sample != row.size(); ++sample)
					row[sample] *= static_cast<float>(signs[sample]);
			}

			// The sign-fixed keys must also keep one shortest-arc direction along every temporal segment.
			ValidateSegmentArcs(rotations);
			return rotations;
		}

		// Reject fields whose shortest-arc direction between consecutive keys, including the loop wrap, could change as the blend weights change.
		static void ValidateSegmentArcs(std::vector<std::vector<v4>> const& rotations)
		{
			// One sample is a constant field, so a target cannot change its arc choice.
			auto const roundoff = 8.0 * std::numeric_limits<float>::epsilon();
			auto keys = rotations.size();
			auto samples = keys != 0 ? rotations.front().size() : 0;
			if (samples < 2)
				return;

			// Slerp changes its arc where the dot product of the blended end keys passes through zero. Both ends use the same convex weights 'w' of at
			// most four samples, so that dot is f(w) = sum(w_k * w_l * M_kl) with M_kl = (dot(a_k, b_l) + dot(a_l, b_k)) / 2. Normalising the blends
			// only scales it. The extreme values of f over a simplex of samples occur at stationary points inside one of its faces (or at its vertices),
			// so the arc cannot flip if every such value has sample 1's sign. The check uses authored key-local rotations; mirroring a right-hand strike
			// keeps dot products unchanged. Every group of up to four samples is checked, which covers every blend-space cell.
			auto matrix = std::vector<double>(samples * samples);
			for (size_t key = 0; key != keys; ++key)
			{
				// Build the bilinear form of the segment from 'key' to the next key, wrapping from the last key to the first.
				auto next = (key + 1) % keys;
				auto const& a = rotations[key];
				auto const& b = rotations[next];
				for (size_t k = 0; k != samples; ++k)
				{
					for (size_t l = 0; l != samples; ++l)
						matrix[k * samples + l] = 0.5 * (static_cast<double>(Dot(a[k], b[l])) + static_cast<double>(Dot(a[l], b[k])));
				}
				auto reference = matrix[0] > 0 ? 1.0 : -1.0;

				// Check the stationary value inside the face spanned by 'group'.
				auto check = [&](std::initializer_list<size_t> group)
				{
					// Solve [M 1; 1' 0][w; mu] = [0; 1] by elimination with partial pivoting. A singular face has its extremes on its boundary.
					auto n = static_cast<int>(group.size());
					auto index = group.begin();
					double system[5][6] = {};
					for (int r = 0; r != n; ++r)
					{
						for (int c = 0; c != n; ++c)
							system[r][c] = matrix[index[r] * samples + index[c]];

						system[r][n] = 1;
						system[n][r] = 1;
					}
					system[n][n + 1] = 1;
					for (int col = 0; col != n + 1; ++col)
					{
						// Eliminate this column below the largest pivot.
						auto pivot = col;
						for (int r = col + 1; r != n + 1; ++r)
						{
							if (std::abs(system[r][col]) > std::abs(system[pivot][col]))
								pivot = r;
						}
						if (std::abs(system[pivot][col]) <= 1e-12)
							return;

						std::swap(system[col], system[pivot]);
						for (int r = 0; r != n + 1; ++r)
						{
							if (r == col)
								continue;

							auto scale = system[r][col] / system[col][col];
							for (int c = col; c != n + 2; ++c)
								system[r][c] -= scale * system[col][c];
						}
					}

					// Only a point inside the face is a candidate; boundary points belong to smaller groups.
					double weights[4] = {};
					for (int r = 0; r != n; ++r)
					{
						weights[r] = system[r][n + 1] / system[r][r];
						if (weights[r] <= 0)
							return;
					}
					auto value = 0.0;
					for (int r = 0; r != n; ++r)
					{
						for (int c = 0; c != n; ++c)
							value += weights[r] * weights[c] * matrix[index[r] * samples + index[c]];
					}
					if (reference * value > roundoff)
						return;

					// Report the samples whose blend reaches the half-turn tie. A single sample disagrees with sample 1.
					auto names = std::vector<size_t>(group);
					if (n == 1 && names[0] != 0)
						names.insert(names.begin(), 0);

					auto text = std::to_string(names[0] + 1);
					for (size_t i = 1; i != names.size(); ++i)
						text += (i + 1 == names.size() ? " and " : ", ") + std::to_string(names[i] + 1);

					throw std::invalid_argument(std::format("Strike keys {} and {} can change their shortest rotation direction where sample{} {} blend. Align the authored orientations or add an intermediate key", key + 1, next + 1, names.size() == 1 ? "" : "s", text));
				};

				// Visit every face of every simplex of up to four samples.
				for (size_t i = 0; i != samples; ++i)
				{
					check({ i });
					for (size_t j = i + 1; j != samples; ++j)
					{
						check({ i, j });
						for (size_t k = j + 1; k != samples; ++k)
						{
							check({ i, j, k });
							for (size_t l = k + 1; l != samples; ++l)
								check({ i, j, k, l });
						}
					}
				}
			}
		}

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
		// starts, so the loop has no jumps. The follow weight applies the difference from contact to follow-through.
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
				// Ease all four body controls from contact to follow-through.
				return Phase{ .windup_weight = 0, .contact_weight = 1, .follow_weight = Ease(s.contact, s.follow, u) };
			}

			// Ease back to the ready position
			auto recovery = 1 - Ease(s.follow, 1, u);
			return Phase{ .windup_weight = 0, .contact_weight = recovery, .follow_weight = recovery };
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

		// The shared pose and separation axis at 'u' in [0,1] through the cycle. The keys are converted to model space, then the head moves through
		// them on a looping curve. Smooth keys share a neighbour-derived tangent; corners use separate segment directions. Rotation turns at an even rate.
		std::pair<xform, v4> SamplePath(xform const& body, xform const& strike, std::span<StrikePose const> source, float u) const
		{
			// The key poses in model space
			auto const& keys = m_swing.keys;
			auto n = static_cast<int>(keys.size());
			std::vector<xform> poses;
			poses.reserve(n);
			for (int i = 0; i != n; ++i)
				poses.push_back(KeyPose(keys[i], source[i], body, strike));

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
			auto tangent = [&](int j, int neighbour)
			{
				// A corner follows this segment's chord without borrowing a direction from the other side of the impact.
				switch (keys[index(j)].interpolation)
				{
					case EStrikeInterpolation::Smooth:
					{
						return (pos_of(j + 1) - pos_of(j - 1)) / (time_of(j + 1) - time_of(j - 1));
					}
					case EStrikeInterpolation::Corner:
					{
						return (pos_of(neighbour) - pos_of(j)) / (time_of(neighbour) - time_of(j));
					}
					default:
					{
						throw std::invalid_argument("Unknown strike key interpolation");
					}
				}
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
				(s3 - 2 * s2 + s) * h * tangent(i, i + 1) +
				(-2 * s3 + 3 * s2) * pos_of(i + 1) +
				(s3 - s2) * h * tangent(i + 1, i);

			// Turn evenly between the segment's ends
			auto rot = Slerp(poses[index(i)].rot, poses[index(i + 1)].rot, s);
			auto across = v4::Zero();
			if (m_swing.hands == EStrikeHands::Both)
			{
				// Turn the separation axis between the keys' model-space axes, independently of wrist rotation. Turning the directions themselves,
				// rather than rotations that produce them, makes the axis depend continuously on the keys' axes.
				auto separation = [&](int j)
				{
					// The key's authored axis, turned into model space by its frame
					auto const& frame = ReferenceFrame(keys[index(j)], body, strike);
					return Rotate(frame.rot, source[index(j)].across);
				};
				across = TurnTowards(separation(i), separation(i + 1), s);
			}
			return {xform(pos.w1(), Normalise(rot)), across};
		}

		// The unit direction 's' of the way along the shorter great circle from the unit direction 'a' to the unit direction 'b', turning at an even rate.
		// Exactly opposite directions have no shorter way, so they turn about a fixed perpendicular of 'a'. Blender's 'strike_path._TurnTowards' matches.
		static v4 TurnTowards(v4 a, v4 b, float s)
		{
			// Split 'b' into its parts along 'a' and perpendicular to it; these give the angle of the turn and the direction 'a' leaves in
			auto cos_angle = Dot(a, b);
			auto side = b - cos_angle * a;
			auto sin_angle = Length(side);
			auto leave = sin_angle != 0 ? side / sin_angle : Normalise(Perpendicular(a));
			auto angle = s * std::atan2(sin_angle, cos_angle);
			return std::cos(angle) * a + std::sin(angle) * leave;
		}

		// The authored torso drives at the top of the wind-up and at contact.
		BlowPlan Drives(ActivityInput const& input, StrikeMotion const& motion) const
		{
			// The hips drop in proportion to the spine's length. Positive sideways bend is towards the striking side (-X for the right hand).
			auto plan = BlowPlan{
				.motion = motion,
				.poses = {},
				.windup = TorsoDrive{ .yaw = -HandSign() * motion.windup_twist, .lean = motion.windup_lean, .tilt = HandSign() * motion.windup_side_bend },
				.contact = TorsoDrive{ .yaw = -HandSign() * motion.twist, .lean = motion.lean, .tilt = HandSign() * motion.side_bend },
				.strike = xform::Identity(),
				.reach = 0.0f,
				.hands = {},
			};
			if (input.spine >= 0)
			{
				// The chest swings about the hips
				auto const& guide = input.guide[input.spine];
				auto spine = Length(guide.frame.pos - guide.base.pos);
				plan.windup.hips = v4(0, 0, -motion.windup_crouch * spine, 0);
				plan.contact.hips = v4(0, 0, -motion.crouch * spine, 0);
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
			// Only the parameter lookup clamps to coverage; the requested strike retains its actual position and normal.
			auto motion = Motion(input.targets.strike ? std::optional(input.world_to_model * input.targets.strike->point) : std::nullopt);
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
				return Drives(input, motion);

			// The authored contact shoulders determine the default contact and the reach used by the authored path.
			auto plan = Drives(input, motion);
			auto chest = ContactChest(input, plan);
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
			auto toward = v4(centre.x - point.x, centre.y - point.y, 0, 0);
			auto normal = LengthSq(toward) > 1e-8f ? Normalise(toward) : v4::YAxis();
			if (input.targets.strike)
			{
				// A supplied contact is already on the surface; translation never changes its normal.
				point = input.world_to_model * input.targets.strike->point;
				normal = input.world_to_model * input.targets.strike->normal;
			}

			// +Y is the outward normal. Keep +Z as upright as the surface allows; a horizontal surface uses model +X as its tangent.
			auto across = Cross(normal, v4::ZAxis());
			across = Normalise(LengthSq(across) > 1e-8f ? across : v4::XAxis() - normal * normal.x);
			auto strike = xform(point.w1(), quat(m3x3(across, normal, Cross(across, normal))));

			// Keys retain the target's strike frame; arm reach never overrides the authored body controls.
			plan.poses = Poses(input.targets.strike ? std::optional(input.world_to_model * input.targets.strike->point) : std::nullopt);
			plan.strike = strike;
			plan.reach = reach;
			for (auto const& arm : arms)
			{
				plan.hands.push_back(HandPlan{
					.limb = arm.limb,
					.side = SideSign(arm.side),
					.tool = tool,
				});
			}
			return plan;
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
