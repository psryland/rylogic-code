//**********************************************
// P3D activity authoring preview
// Copyright (c) Rylogic Ltd 2026
//**********************************************
#include "src/forward.h"
#include "src/commands/activity_preview.h"

namespace
{
	namespace anim = pr::animation;
	using namespace anim::rig_json;

	// A level authoring floor at model-space Z = 0.
	struct PreviewGround : anim::IGround
	{
		// Intersect the controller's ground rays with the preview floor.
		void Probe(std::span<anim::GroundRay const> rays, std::span<anim::GroundHit> hits) const override
		{
			// Preserve the controller's ray lengths rather than planting unreachable feet on the floor.
			for (size_t i = 0; i != rays.size(); ++i)
			{
				auto const& ray = rays[i];
				auto distance = ray.direction.z != 0 ? -ray.origin.z / ray.direction.z : -1.0f;
				hits[i] = anim::GroundHit{ .point = ray.origin + ray.direction * distance, .normal = v4::ZAxis(), .hit = distance >= 0 && distance <= ray.length };
			}
		}
	};

	// Write a rigid model-space frame using the rig description's quaternion convention.
	json::Object WriteFrame(xform const& frame)
	{
		// Bone names and rigid frames avoid depending on a renderer's matrix layout or skinning convention.
		return json::Object{ { "position", WriteVec(frame.pos) }, { "rotation", WriteQuat(frame.rot) } };
	}

	// Read one finite scalar at the external preview boundary.
	float Scalar(json::Object const& object, std::string_view name)
	{
		// JSON accepts numeric spellings that may exceed the runtime float domain.
		auto value = ReadFloat(Member(object, name, "preview"), name);
		if (!std::isfinite(value))
			throw std::invalid_argument(std::format("Preview '{}' must be finite", name));

		return value;
	}

	// A striking chain and the authored offsets needed for goal and solved-hand output.
	struct PreviewHand
	{
		int chain;
		xform hold;
		xform head_offset;
	};

	// Own one validated rig and stationary controller until its authoring inputs change.
	struct PreviewState
	{
		anim::Rig m_rig;
		anim::Locomotion m_initial;
		int m_index;
		anim::ActivityTargets m_targets;
		bool m_prepared = false;

		// Validate the authored configuration and start its stationary activity.
		explicit PreviewState(json::Object const& request)
			:m_rig(anim::ReadRigDesc(Member(request, "rig", "preview")))
			,m_initial(m_rig, anim::ReadGaitDesc(Member(request, "gait", "preview")))
		{
			// Resolve against the validated gait; the controller borrows the rig owned by this same state.
			auto name = ReadString(Member(request, "activity", "preview"), "activity");
			auto& initial = m_initial;
			auto index = m_index = initial.FindActivity(name);
			if (index < 0)
				throw std::invalid_argument(std::format("Unknown preview activity '{}'", name));

			auto const* strike = dynamic_cast<anim::Strikes const*>(initial.gait().activities[index].activity.get());
			if (strike == nullptr)
				throw std::invalid_argument("The preview activity must be a strike");

			// The editor supplies the tool head relative to the authored grip, just as a runtime caller does.
			auto& targets = m_targets;
			if (auto value = request.find("target"))
			{
				// Surface contacts use the same explicit point and outward normal as gameplay.
				auto const& object = ReadObject(*value, "target");
				auto point = ReadVec(Member(object, "position", "target"), 1, "target.position");
				auto normal = ReadVec(Member(object, "normal", "target"), 0, "target.normal");
				if (!IsFinite(point) || !IsFinite(normal) || !FEqlAbsolute(Length(normal), 1.0f, 1e-4f))
					throw std::invalid_argument("Preview target needs a finite position and an outward unit normal");

				targets.strike = anim::Strike{ .point = point, .normal = normal };
			}
			if (auto value = request.find("tool"))
			{
				// Grip offsets and rotations must be rigid because the solver does not scale a tool.
				auto const& object = ReadObject(*value, "tool");
				auto position = ReadVec(Member(object, "position", "tool"), 1, "tool.position");
				auto rotation = ReadQuat(Member(object, "rotation", "tool"), "tool.rotation");
				auto wrap = Scalar(object, "wrap");
				if (wrap < 0 || !IsFinite(position) || !IsFinite(rotation.xyzw) || !FEqlAbsolute(Length(rotation.xyzw), 1.0f, 1e-4f))
					throw std::invalid_argument("Preview tool needs a rigid head frame and a wrap radius >= 0");

				targets.tool = anim::Tool{ .head = xform(position, rotation), .wrap = wrap };
			}

			// Start in the requested posture, without a family-transition transient. The preview is a stationary, fully weighted activity.
			auto ground = PreviewGround{};
			auto body = anim::BodyState{ .gravity = v4(0, 0, -9.81f, 0) };
			initial.RequestFamily(initial.activity_info(index).posture, 1.0f);
			initial.Step(1.0f, body, ground);
			initial.StartActivity(index, 0.0, 0.0f);
			initial.SetActivityTargets(index, targets);
		}
	};

	// Evaluate independent phases of a stationary strike using the production locomotion and IK solvers.
	json::Object Preview(json::Object const& request, PreviewState& state)
	{
		// Only the sample phases vary between playback frames; each solve copies the same prepared stationary state.
		auto& rig = state.m_rig;
		auto& initial = state.m_initial;
		auto index = state.m_index;
		auto const& targets = state.m_targets;
		auto const* strike = static_cast<anim::Strikes const*>(initial.gait().activities[index].activity.get());
		auto ground = PreviewGround{};
		auto body = anim::BodyState{ .gravity = v4(0, 0, -9.81f, 0) };

		// Let production footfalls step into the activity's stance before phase scrubbing freezes locomotion. Two slowest cycles allow each foot
		// to wait for its lift window and finish landing. Hold the activity at phase zero while preparing the stance; this is not swing playback.
		auto const& times = ReadArray(Member(request, "times", "preview"), "times");
		if (!times.empty() && !state.m_prepared)
		{
			// Preparation uses small positive simulation steps, not one large delta that can skip a foot's lift window.
			auto const& cycle = initial.gait().families[initial.activity_info(index).posture].cycles.front();
			for (auto remaining = 2.0 * cycle.stride / cycle.speed; remaining > 0;)
			{
				// The last step ends exactly at the preparation boundary without depending on floating-point accumulation.
				auto dt = std::min(remaining, 1.0 / 60.0);
				initial.Step(static_cast<float>(dt), body, ground);
				remaining -= dt;
			}
			state.m_prepared = true;
		}

		// The stationary guide is the activity posture. Reuse its native strike frames when capturing authoring keys.
		auto posture = initial.posture(initial.activity_info(index).posture);
		auto guide = anim::PoseTargets(rig, posture);
		auto limbs = std::vector<anim::ActivityLimb>{};
		for (auto const& limb : initial.limbs())
		{
			// The hold frame is the same attachment that positions the runtime's held tool.
			limbs.push_back(anim::ActivityLimb{ .chain = limb.chain, .reach = limb.reach, .stance_rot = limb.stance_rot, .sole_up = limb.sole_up, .hold = limb.hold });
		}
		auto spine = std::ranges::find(rig.chains, anim::EChainRole::Spine, &anim::Chain::role);
		auto activity_input = anim::ActivityInput{
			.rig = rig, .limbs = limbs, .guide = guide, .guide_model = posture,
			.spine = spine == rig.chains.end() ? -1 : static_cast<int>(spine - rig.chains.begin()), .world_to_model = xform::Identity(), .targets = targets,
		};

		// Resolve the striking chains once; goals and solved hands must use the same attachments and tool offsets.
		auto sides = std::vector<anim::ESide>{};
		switch (strike->swing().hands)
		{
			case anim::EStrikeHands::Left: { sides = { anim::ESide::Left }; break; }
			case anim::EStrikeHands::Right: { sides = { anim::ESide::Right }; break; }
			case anim::EStrikeHands::Both: { sides = { anim::ESide::Left, anim::ESide::Right }; break; }
			default: { throw std::invalid_argument("Unknown strike hands"); }
		}
		auto hands = std::vector<PreviewHand>{};
		for (auto side : sides)
		{
			// Use the solver's arm selection, so extra arms on a side are not drawn or counted; the balancing arm is not part of the authored path.
			auto arm = anim::ArmChain(rig, side);
			auto limb = std::ranges::find(initial.limbs(), arm, &anim::LimbState::chain);
			if (limb == initial.limbs().end() || !limb->hold)
				continue;

			hands.push_back(PreviewHand{ .chain = arm, .hold = *limb->hold, .head_offset = *limb->hold * (targets.tool && strike->swing().hands != anim::EStrikeHands::Both ? targets.tool->head : xform::Identity()) });
		}
		if (hands.empty())
			throw std::invalid_argument("The striking arm needs a hold attachment and must take part in a gait footfall");


		// Both sampling paths accept phases in the same half-open authoring cycle.
		auto time_at = [&](json::Value const& value)
		{
			// Convert the validated phase to activity seconds without changing the runtime's float-time convention.
			auto phase = ReadFloat(value, "time");
			if (!std::isfinite(phase) || phase < 0 || phase >= 1)
				throw std::invalid_argument("Preview times must be finite and in [0,1)");

			return phase * initial.activity_info(index).timeline->length;
		};

		// Reuse phase-local target storage; overlays need production goals and reference frames, not a solved skeleton.
		auto output_targets = guide;
		auto curl = std::vector<float>(rig.chains.size());
		auto wrap = std::vector<float>(rig.chains.size());
		auto evaluate = [&](float time)
		{
			// Every phase starts from the same posture so sample order cannot affect the torso or hands.
			output_targets = guide;
			std::ranges::fill(curl, 0.0f);
			std::ranges::fill(wrap, 0.0f);
			return strike->EvaluateFrames(time, activity_input, anim::ActivityOutput{ .targets = output_targets, .curl = curl, .wrap = wrap });
		};
		auto goals = json::Array{};
		for (auto const& value : ReadArray(Member(request, "goal_times", "preview"), "goal_times"))
		{
			// Draw the exact runtime head goals without running locomotion, limb IK, finger wrap or bone serialization at every path point.
			auto frames = evaluate(time_at(value));
			auto heads = json::Array{};
			for (auto const& hand : hands)
				heads.push_back(WriteFrame(output_targets[hand.chain].frame * hand.head_offset));

			goals.push_back(json::Object{ { "heads", std::move(heads) }, { "body", WriteFrame(frames.body) }, { "strike", WriteFrame(frames.strike) } });
		}

		// Only the displayed phases need full-body IK and solved hand diagnostics.
		auto diagnostics_only = request.find("diagnostics_only") && request.find("diagnostics_only")->to<bool>();
		auto samples = json::Array{};
		for (auto const& value : times)
		{
			// Copy the stationary initial state so reverse scrubbing remains independent of solver history.
			auto loco = initial;
			body.time = time_at(value);
			loco.Step(0.0f, body, ground);
			auto frames = evaluate(static_cast<float>(body.time));
			auto bones = json::Array{};
			for (size_t b = 0; !diagnostics_only && b != rig.bones.size(); ++b)
			{
				// Model-space poses can be applied directly to a Blender rig after removing its object transform.
				auto bone = WriteFrame(loco.pose().model[b]);
				bone["name"] = rig.bones[b].name;
				bones.push_back(std::move(bone));
			}
			auto solved_hands = json::Array{};
			for (auto const& item : hands)
			{
				// The tool still follows the achieved hand, preserving honest residuals for unreachable goals.
				auto const& chain = rig.chains[item.chain];
				auto const& hand = loco.pose().model[chain.bones.back()];
				auto actual = hand * item.head_offset;
				auto goal = loco.targets()[item.chain].frame * item.head_offset;
				solved_hands.push_back(json::Object{
					{ "hold", WriteFrame(hand * item.hold) }, { "head", WriteFrame(actual) }, { "goal", WriteFrame(goal) },
					{ "error", Length(actual.pos - goal.pos) },
				});
			}
			samples.push_back(json::Object{ { "bones", std::move(bones) }, { "hands", std::move(solved_hands) }, { "body", WriteFrame(frames.body) }, { "strike", WriteFrame(frames.strike) }, { "path", WriteFrame(frames.path) }, { "across", WriteVec(frames.across) } });
		}
		// Coverage and resolved controls come from the same evaluator as the pose; Blender never approximates the blend.
		auto blend = json::Object{};
		if (targets.strike)
		{
			// Only the parameter lookup projects to coverage, not the actual contact frame.
			auto motion = strike->Motion(targets.strike->point);
			blend["position"] = WriteVec(strike->BlendPoint(targets.strike->point));
			for (auto const& field : anim::StrikeMotionFields)
				blend[field.name] = motion.*field.member;
		}
		return json::Object{ { "success", true }, { "samples", std::move(samples) }, { "goals", std::move(goals) }, { "blend", std::move(blend) } };
	}
}

int RunActivityPreview(std::istream& input, std::ostream& output)
{
	// Retain only the current configuration; the client replaces it on authoring edits and sends only phases during playback.
	auto state = std::unique_ptr<PreviewState>{};
	for (std::string line; std::getline(input, line);)
	{
		try
		{
			// One complete response per line makes the pipe independent of file and process-start races.
			auto request = json::Read(std::string_view(line));
			auto const& object = pr::animation::rig_json::ReadObject(request, "preview");
			if (auto configuration = object.find("configuration"))
			{
				// A replacement is complete, not a patch: removing a tool or target must not retain its previous value.
				state = std::make_unique<PreviewState>(ReadObject(*configuration, "configuration"));
			}
			if (!state)
				throw std::invalid_argument("Configure native preview before sampling");

			output << json::Write(Preview(object, *state), json::Options{ .Indent = false }) << std::endl;
		}
		catch (std::exception const& error)
		{
			// Native validation messages remain visible to the author; a failed sample is never a rest-pose fallback.
			output << json::Write(json::Object{ { "success", false }, { "error", error.what() } }, json::Options{ .Indent = false }) << std::endl;
		}
	}
	return 0;
}
