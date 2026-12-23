//*********************************************
// Physics Engine
//  Copyright (C) Rylogic Ltd 2026
//*********************************************
#include "pr/physics/rigid_body/rigid_body.h"
#include "pr/physics/articulation/articulation.h"
#include "src/constraint/constraint_compiler.h"

namespace pr::physics
{
	namespace
	{
		// Return an endpoint's constraint frame in world space.
		m4x4 ConstraintToWorld(BodyFrame const& frame, CompiledConstraintEndpoint const& endpoint, BodyRemap const& remap)
		{
			// CPU Jacobian compilation needs a matrix; persistent storage and GPU packing do not.
			auto const constraint_to_body = m4x4::Transform(frame.m_rotation, frame.m_position);
			switch (endpoint.m_type)
			{
				case EConstraintBodyType::World:
				{
					return constraint_to_body;
				}
				case EConstraintBodyType::Rigid:
				{
					return remap.Body(endpoint.m_rigid_index).O2W() * constraint_to_body;
				}
				case EConstraintBodyType::ArticulationLink:
				{
					return remap.ArticulationBody(endpoint.m_articulation_index).LinkToWorld(endpoint.m_link) * constraint_to_body;
				}
				default:
				{
					throw std::invalid_argument("Unknown constraint endpoint type");
				}
			}
		}

		// Return the endpoint Jacobian for linear speed along one world-space axis at an anchor point.
		v8force LinearJacobian(v4 axis_ws, v4 anchor_offset_ws, float sign)
		{
			return v8force{
				sign * Cross(anchor_offset_ws, axis_ws),
				sign * axis_ws,
			};
		}

		// Return the endpoint Jacobian for angular speed about one world-space axis.
		v8force AngularJacobian(v4 axis_ws, float sign)
		{
			return v8force{
				sign * axis_ws,
				v4::Zero(),
			};
		}

		// Return the world direction 'd' for which Dot3(d, w_b - w_a) is the exact rate of change of Dot3(rotation_vector, axis), where 'rotation_vector'
		// is the world rotation from frame A to frame B (at most pi radians) and 'axis' is a unit axis of frame A. Frame A's axes are only a good approximation
		// for small rotations; for large rotations, turning about one axis also changes the other rotation-vector components. Matches the GPU compiler.
		v4 RotationVectorRateAxis(v4 rotation_vector, v4 axis)
		{
			// The inverse Jacobian of the rotation vector is I - 1/2[r]x + c[r]x^2; its transpose maps the coordinate's axis onto angular velocity.
			auto const angle = Length(rotation_vector);
			auto const c = angle < 1e-3f
				? 1.0f / 12.0f + angle * angle / 720.0f
				: 1.0f / (angle * angle) - 1.0f / (2.0f * angle * std::tan(0.5f * angle));
			auto const r_cross_axis = Cross(rotation_vector, axis);
			return axis + 0.5f * r_cross_axis + c * Cross(rotation_vector, r_cross_axis);
		}

		// Return the endpoint anchor offset from the centre of mass used by the body's spatial velocity.
		v4 AnchorOffset(m4x4 const& constraint_to_world, CompiledConstraintEndpoint const& endpoint, BodyRemap const& remap)
		{
			switch (endpoint.m_type)
			{
				case EConstraintBodyType::World:
				{
					return v4::Zero();
				}
				case EConstraintBodyType::Rigid:
				{
					return (constraint_to_world.pos - remap.Body(endpoint.m_rigid_index).CentreOfMassPositionWS()).w0();
				}
				case EConstraintBodyType::ArticulationLink:
				{
					return (constraint_to_world.pos - remap.ArticulationBody(endpoint.m_articulation_index).LinkToWorld(endpoint.m_link).pos).w0();
				}
				default:
				{
					throw std::invalid_argument("Unknown constraint endpoint type");
				}
			}
		}

		// Express one world-space row wrench in the velocity coordinates owned by its endpoint.
		v8force EndpointJacobian(EConstraintRowKind kind, CompiledConstraintEndpoint const& endpoint, BodyRemap const& remap, v4 axis_ws, v4 anchor_offset_ws, float sign)
		{
			if (endpoint.IsWorld())
				return {};

			auto jacobian_ws = kind == EConstraintRowKind::Linear
				? LinearJacobian(axis_ws, anchor_offset_ws, sign)
				: AngularJacobian(axis_ws, sign);
			if (endpoint.IsRigid())
				return jacobian_ws;

			// Articulation link velocities are link-frame twists at the link origin, so their dual row wrench uses the same link frame and origin.
			auto const world_to_link = InvertOrthonormal(remap.ArticulationBody(endpoint.m_articulation_index).LinkToWorld(endpoint.m_link).rot);
			return v8force{
				world_to_link * jacobian_ws.ang,
				world_to_link * jacobian_ws.lin,
			};
		}

		// Append one non-free axis while preserving the canonical X, Y, Z order.
		void AppendRow(
			CompiledConstraintSet& compiled,
			EConstraintRowKind kind,
			uint8_t axis_index,
			ConstraintAxisDesc const& axis_desc,
			v4 axis_ws,
			v4 anchor_offset_a,
			v4 anchor_offset_b,
			v4 linear_error_ws,
			v4 angular_error_ws,
			CompiledConstraintEndpoint const& endpoint_a,
			CompiledConstraintEndpoint const& endpoint_b,
			BodyRemap const& remap)
		{
			if (axis_desc.m_mode == EConstraintAxisMode::Free)
				return;

			auto jacobian_a = v8force::Zero();
			auto jacobian_b = v8force::Zero();
			auto position = 0.0f;
			switch (kind)
			{
				case EConstraintRowKind::Linear:
				{
					// Frame A rotates the measured axis as well as its anchor, so its lever includes the complete anchor separation.
					jacobian_a = EndpointJacobian(kind, endpoint_a, remap, axis_ws, anchor_offset_a + linear_error_ws, -1.0f);
					jacobian_b = EndpointJacobian(kind, endpoint_b, remap, axis_ws, anchor_offset_b, +1.0f);
					position = Dot3(linear_error_ws, axis_ws);
					break;
				}
				case EConstraintRowKind::Angular:
				{
					// Angular coordinates change along the rotation vector's rate axis, which differs from frame A's axis for large rotations.
					auto const jacobian_axis = RotationVectorRateAxis(angular_error_ws, axis_ws);
					jacobian_a = EndpointJacobian(kind, endpoint_a, remap, jacobian_axis, anchor_offset_a, -1.0f);
					jacobian_b = EndpointJacobian(kind, endpoint_b, remap, jacobian_axis, anchor_offset_b, +1.0f);
					position = Dot3(angular_error_ws, axis_ws);
					break;
				}
				default:
				{
					throw std::invalid_argument("Unknown compiled constraint row kind");
				}
			}

			compiled.m_rows.push_back(CompiledConstraintRow{
				.m_block_index = s_cast<uint32_t>(compiled.m_blocks.size()),
				.m_kind = kind,
				.m_axis = axis_index,
				.m_mode = axis_desc.m_mode,
				.m_jacobian_a = jacobian_a,
				.m_jacobian_b = jacobian_b,
				.m_position = position,
				.m_limits = axis_desc.m_limits,
				.m_target_position = axis_desc.m_target_position,
				.m_target_velocity = axis_desc.m_target_velocity,
				.m_stiffness = axis_desc.m_stiffness,
				.m_damping = axis_desc.m_damping,
				.m_max_force = axis_desc.m_max_force,
			});
		}
	}

	// Build a remap and reject null pointers, invalid identities, or duplicates before submission.
	BodyRemap::BodyRemap(std::span<RigidBody* const> bodies, std::span<Articulation* const> articulations)
	{
		// Use the same identity validation as a subsequent frame.
		Build(bodies, articulations);
	}

	// Replace the previous frame's packed order and borrowed owners.
	void BodyRemap::Build(std::span<RigidBody* const> bodies, std::span<Articulation* const> articulations)
	{
		// Discard partial domains too, in case a preceding build failed validation.
		m_bodies.clear();
		m_articulations.clear();
		m_articulation_link_offsets.clear();

		// Reserve ordered values and the hash index together, so inserting the submitted bodies does not grow either allocation.
		m_bodies.reserve(bodies.size());
		auto duplicate_rigid = false;
		for (auto* body : bodies)
		{
			// Reject missing owners before inspecting their identities.
			if (body == nullptr)
				throw std::invalid_argument("Body remap cannot contain a null rigid-body pointer");

			// Zero is not a valid key in the rigid identity domain.
			if (!body->Id())
				throw std::invalid_argument("Body remap cannot contain an invalid rigid-body identity");

			// Defer duplicate failure until all input pointers and identities have been validated, preserving their error precedence.
			duplicate_rigid |= !m_bodies.try_emplace(body->Id().m_value, body).second;
		}
		if (duplicate_rigid)
			throw std::invalid_argument("Body remap contains duplicate rigid-body identities");

		// Articulation links follow the ordinary rigid prefix in packed topological order.
		m_articulations.reserve(articulations.size());
		m_articulation_link_offsets.reserve(articulations.size());
		auto link_offset = isize(m_bodies);
		auto duplicate_articulation = false;
		for (auto* articulation : articulations)
		{
			// Reject missing owners before inspecting their identities.
			if (articulation == nullptr)
				throw std::invalid_argument("Body remap cannot contain a null articulation pointer");

			// Articulation identities occupy a separate domain from rigid identities.
			if (!articulation->Id())
				throw std::invalid_argument("Body remap cannot contain an invalid articulation identity");

			// Keep validating the complete domain before reporting duplicates, as for rigid bodies.
			duplicate_articulation |= !m_articulations.try_emplace(articulation->Id().m_value, articulation).second;

			// Link counts vary between trees, so their packed offsets remain explicit.
			m_articulation_link_offsets.push_back(link_offset);
			link_offset += articulation->LinkCount();
		}
		if (duplicate_articulation)
			throw std::invalid_argument("Body remap contains duplicate articulation identities");
	}

	// Resolve a stable endpoint to its current object owner and packed proxy index.
	CompiledConstraintEndpoint BodyRemap::ResolveEndpoint(BodyRef body) const
	{
		// Resolve only within the endpoint's identity domain; world has no owner.
		switch (body.m_type)
		{
			case EConstraintBodyType::World:
			{
				// World references cannot carry an identity from either object domain.
				if (body.m_body_id || body.m_articulation_id || body.m_link)
					throw std::invalid_argument("World constraint endpoint cannot carry an object identity");

				return {};
			}
			case EConstraintBodyType::Rigid:
			{
				// The ordered map position is the submitted rigid body's packed index.
				auto const iter = m_bodies.find(body.m_body_id.m_value);
				if (iter == m_bodies.end())
					throw std::invalid_argument("Constraint endpoint rigid body is missing from the current step");

				auto const rigid_index = s_cast<int>(iter - m_bodies.begin());
				return CompiledConstraintEndpoint{
					.m_type = EConstraintBodyType::Rigid,
					.m_rigid_index = rigid_index,
					.m_packed_body_index = rigid_index,
				};
			}
			case EConstraintBodyType::ArticulationLink:
			{
				// Find the owning tree without changing the existing link owner/index/generation validation.
				auto const iter = m_articulations.find(body.m_articulation_id.m_value);
				if (iter == m_articulations.end())
					throw std::invalid_argument("Constraint endpoint articulation is missing from the current step");

				auto const articulation_index = s_cast<int>(iter - m_articulations.begin());
				auto const& articulation = *iter->second;
				(void)articulation.LinkDescription(body.m_link);
				auto const link_index = s_cast<int>(body.m_link.m_index);

				return CompiledConstraintEndpoint{
					.m_type = EConstraintBodyType::ArticulationLink,
					.m_articulation_index = articulation_index,
					.m_link_index = link_index,
					.m_packed_body_index = m_articulation_link_offsets[articulation_index] + link_index,
					.m_link = body.m_link,
				};
			}
			default:
			{
				// Unknown endpoint kinds must not silently resolve to world.
				throw std::invalid_argument("Unknown constraint endpoint type");
			}
		}
	}

	// Resolve a stable endpoint to its current packed index, using -1 for fixed world space.
	int BodyRemap::Resolve(BodyRef body) const
	{
		return ResolveEndpoint(body).m_packed_body_index;
	}

	// Return a remapped rigid body by current packed index.
	RigidBody const& BodyRemap::Body(int index) const
	{
		if (index < 0 || index >= isize(m_bodies))
			throw std::out_of_range("Remapped rigid-body index is out of range");

		return *m_bodies.data()[index].second;
	}

	// Return a mutable remapped rigid body by current packed index.
	RigidBody& BodyRemap::MutableBody(int index) const
	{
		if (index < 0 || index >= isize(m_bodies))
			throw std::out_of_range("Remapped rigid-body index is out of range");

		return *m_bodies.data()[index].second;
	}

	// Return a remapped articulation by current packed forest index.
	Articulation const& BodyRemap::ArticulationBody(int index) const
	{
		if (index < 0 || index >= isize(m_articulations))
			throw std::out_of_range("Remapped articulation index is out of range");

		return *m_articulations.data()[index].second;
	}

	// Return a mutable remapped articulation by current packed forest index.
	Articulation& BodyRemap::MutableArticulation(int index) const
	{
		if (index < 0 || index >= isize(m_articulations))
			throw std::out_of_range("Remapped articulation index is out of range");

		return *m_articulations.data()[index].second;
	}

	// Return one articulation's first index in the packed forest-wide link stream.
	int BodyRemap::ArticulationLinkOffset(int index) const
	{
		if (index < 0 || index >= isize(m_articulation_link_offsets))
			throw std::out_of_range("Remapped articulation index is out of range");

		return m_articulation_link_offsets[index] - BodyCount();
	}

	// Return the number of remapped rigid bodies.
	int BodyRemap::BodyCount() const
	{
		return isize(m_bodies);
	}

	// Return the number of remapped articulations.
	int BodyRemap::ArticulationCount() const
	{
		return isize(m_articulations);
	}

	// Resolve endpoints and compile enabled D6 descriptors in stable slot and axis order.
	CompiledConstraintSet CompileConstraints(ConstraintSet const& constraints, BodyRemap const& remap)
	{
		auto compiled = CompiledConstraintSet{
			.m_source = &constraints,
			.m_topology_revision = constraints.TopologyRevision(),
			.m_parameter_revision = constraints.ParameterRevision(),
		};
		compiled.m_blocks.reserve(constraints.m_count);
		compiled.m_rows.reserve(6 * constraints.m_count);

		// Slot iteration, followed by linear and angular XYZ iteration, defines reproducible row identity.
		auto const slots = constraints.RangeSlots();
		for (uint32_t slot_index = 0; slot_index != slots.size(); ++slot_index)
		{
			auto const& slot = slots[slot_index];
			if (!slot.m_occupied || !slot.m_desc.m_enabled)
				continue;

			auto const& desc = slot.m_desc;
			auto const endpoint_a = remap.ResolveEndpoint(desc.m_frame_a.m_body);
			auto const endpoint_b = remap.ResolveEndpoint(desc.m_frame_b.m_body);
			auto const constraint_to_world_a = ConstraintToWorld(desc.m_frame_a, endpoint_a, remap);
			auto const constraint_to_world_b = ConstraintToWorld(desc.m_frame_b, endpoint_b, remap);
			auto const axis_ws = std::array{
				constraint_to_world_a.x.w0(),
				constraint_to_world_a.y.w0(),
				constraint_to_world_a.z.w0(),
			};
			auto const linear_error_ws = (constraint_to_world_b.pos - constraint_to_world_a.pos).w0();
			auto const relative_rotation = constraint_to_world_b.rot * Transpose(constraint_to_world_a.rot);
			auto const [angular_error_axis, angular_error_angle] = AxisAngle(relative_rotation);
			auto const angular_error_ws = angular_error_angle * angular_error_axis.w0();
			auto const anchor_offset_a = AnchorOffset(constraint_to_world_a, endpoint_a, remap);
			auto const anchor_offset_b = AnchorOffset(constraint_to_world_b, endpoint_b, remap);

			auto const row_begin = s_cast<uint32_t>(compiled.m_rows.size());
			for (uint8_t axis_index = 0; axis_index != 3; ++axis_index)
				AppendRow(compiled, EConstraintRowKind::Linear, axis_index, desc.m_linear[axis_index], axis_ws[axis_index], anchor_offset_a, anchor_offset_b, linear_error_ws, angular_error_ws, endpoint_a, endpoint_b, remap);
			for (uint8_t axis_index = 0; axis_index != 3; ++axis_index)
				AppendRow(compiled, EConstraintRowKind::Angular, axis_index, desc.m_angular[axis_index], axis_ws[axis_index], anchor_offset_a, anchor_offset_b, linear_error_ws, angular_error_ws, endpoint_a, endpoint_b, remap);

			// An enabled all-free descriptor has no active solver work and therefore emits no block.
			if (compiled.m_rows.size() == row_begin)
				continue;

			compiled.m_blocks.push_back(CompiledConstraintBlock{
				.m_source = ConstraintHandle{
					.m_index = slot_index,
					.m_generation = slot.m_generation,
				},
				.m_endpoint_a = endpoint_a,
				.m_endpoint_b = endpoint_b,
				.m_row_begin = row_begin,
				.m_row_count = s_cast<uint32_t>(compiled.m_rows.size()) - row_begin,
				.m_break_force = desc.m_break_force,
				.m_break_torque = desc.m_break_torque,
				.m_collide_connected = desc.m_collide_connected,
			});
		}
		return compiled;
	}
}
