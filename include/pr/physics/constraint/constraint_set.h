//*********************************************
// Physics Engine
//  Copyright (C) Rylogic Ltd 2026
//*********************************************
#pragma once
#include "pr/physics/constraint/constraint_desc.h"

namespace pr::physics
{
	// One edge-triggered overload notification for a persistent constraint.
	struct ConstraintBreakEvent
	{
		ConstraintHandle m_constraint = {};
		float m_force = 0.0f;
		float m_torque = 0.0f;
		int m_substep_index = -1;
	};

	// A half-open range of persistent descriptor slots requiring a GPU upload.
	struct ConstraintDirtyRange
	{
		uint32_t m_begin = 0;
		uint32_t m_end = 0;
	};

	// Owns persistent constraint descriptors while referring to caller-owned bodies only through stable identities.
	class ConstraintSet
	{
	private:

		// Storage for one reusable generational handle slot.
		struct Slot
		{
			D6ConstraintDesc m_desc = {};
			uint32_t m_generation = 1;
			bool m_occupied = false;
			bool m_dirty = false;
			mutable bool m_broken = false;
		};

		// Slots are never released, so a reused slot keeps advancing its generation and stale handles stay invalid. 'm_free_slots' is a min-heap,
		// so additions fill the lowest hole and live constraints stay packed at the front. 'm_slot_range' is one past the highest occupied slot.
		std::vector<Slot> m_slots;
		std::vector<uint32_t> m_free_slots;
		uint32_t m_slot_range;
		size_t m_count;
		uint64_t m_topology_revision;
		mutable uint64_t m_parameter_revision;

		// Return the slots below 'SlotRange()'. Every occupied slot is in this span.
		std::span<Slot const> RangeSlots() const;

		// Return a live slot or reject an invalid or stale handle.
		Slot& Require(ConstraintHandle handle);

		// Return a live slot or reject an invalid or stale handle.
		Slot const& Require(ConstraintHandle handle) const;

		// Validate a descriptor, reusing endpoint-frame validation only when it exactly matches a previously validated value.
		static void Validate(D6ConstraintDesc const& desc, D6ConstraintDesc const* previous = nullptr);

		friend CompiledConstraintSet CompileConstraints(ConstraintSet const& constraints, BodyRemap const& remap);
		friend GpuConstraintUpload PackGpuConstraints(ConstraintSet const& constraints, BodyRemap const& remap, std::span<GpuCollisionExclusion const> additional_collision_exclusions);
		friend bool HasCoupledConstraintWork(ConstraintSet const& constraints);
		friend void WakeCoupledConstraintArticulations(ConstraintSet const& constraints, std::span<Articulation*> articulations);
		friend struct Engine;

	public:

		// Construct an empty constraint collection without allocating descriptor storage.
		ConstraintSet();

		// Add a general D6 constraint and return its generational handle.
		ConstraintHandle Add(D6ConstraintDesc const& desc);

		// Add a ball-and-socket constraint.
		ConstraintHandle Add(BallSocketConstraintDesc const& desc);

		// Add a hinge constraint.
		ConstraintHandle Add(HingeConstraintDesc const& desc);

		// Add a slider constraint.
		ConstraintHandle Add(SliderConstraintDesc const& desc);

		// Add a weld constraint.
		ConstraintHandle Add(WeldConstraintDesc const& desc);

		// Replace a persistent descriptor while preserving its handle.
		void Update(ConstraintHandle handle, D6ConstraintDesc const& desc);

		// Replace 'descs[i]' for 'handles[i]' while preserving every handle. Every handle and descriptor is checked before any is replaced, so a failure
		// changes nothing. A handle that appears more than once takes its last descriptor.
		void Update(std::span<ConstraintHandle const> handles, std::span<D6ConstraintDesc const> descs);

		// Replace the six existing m_target_velocity values in canonical linear XYZ, angular XYZ order. All values must be finite.
		// An invalid handle or value changes nothing. A valid call dirties the slot and advances the parameter revision even for unchanged values;
		// all other descriptor fields, topology, and broken state remain unchanged.
		void SetTargetVelocities(ConstraintHandle handle, std::array<float, 6> const& target_velocities);

		// Enable or disable a persistent descriptor without changing topology.
		void SetEnabled(ConstraintHandle handle, bool enabled);

		// Explicitly repair a broken constraint while preserving its descriptor and stable handle.
		void Repair(ConstraintHandle handle);

		// Remove a persistent descriptor and invalidate every handle to its generation.
		void Remove(ConstraintHandle handle);

		// Return a persistent descriptor or reject an invalid or stale handle.
		D6ConstraintDesc const& Get(ConstraintHandle handle) const;

		// True when a handle names a currently occupied slot with the same generation.
		bool Contains(ConstraintHandle handle) const;

		// True when overload detection has disabled the live constraint until an explicit repair or disable/enable transition.
		bool IsBroken(ConstraintHandle handle) const;

		// Return the number of live constraints.
		size_t Count() const;

		// Return one past the highest occupied slot index (zero when empty). Every live handle's index is below it, it may include removed holes,
		// and it shrinks when the highest constraints are removed. Packed per-slot streams cover exactly this many slots.
		size_t SlotRange() const;

		// Return merged half-open ranges containing every dirty slot below 'SlotRange()', including removed tombstones.
		std::vector<ConstraintDirtyRange> DirtyRanges() const;

		// Mark every descriptor slot clean after its current state has been uploaded.
		void ClearDirty();

		// Return the revision changed by endpoint additions, removals, or replacements.
		uint64_t TopologyRevision() const;

		// Return the revision changed by any descriptor parameter update.
		uint64_t ParameterRevision() const;

	private:

		// Latch one validated GPU overload result and return whether it generated a new edge event.
		bool MarkBroken(uint32_t slot_index, uint32_t generation) const;
	};
}
