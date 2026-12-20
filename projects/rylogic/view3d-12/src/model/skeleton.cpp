//*********************************************
// View 3d
//  Copyright (c) Rylogic Ltd 2022
//*********************************************
#include "pr/view3d-12/model/skeleton.h"

namespace pr::rdr12
{
	Skeleton::Skeleton(uint32_t id, std::span<uint32_t const> bone_ids, std::span<string32 const> names, std::span<m4x4 const> o2bp, std::span<uint8_t const> hierarchy)
		: m_id(id)
		, m_bone_ids(bone_ids)
		, m_names(names)
		, m_o2bp(o2bp)
		, m_hierarchy(hierarchy)
		, m_rest_b2p(m_o2bp.size())
	{
		// Bind matrices are affine. Remove the rounding error that a general matrix inverse leaves in the w column (e.g. w.w = 0.99999994),
		// so that the exact affine inverse below, and the parent transforms built from 'm_o2bp', see a true affine matrix.
		for (auto& bone_o2bp : m_o2bp)
		{
			bone_o2bp.x.w = 0;
			bone_o2bp.y.w = 0;
			bone_o2bp.z.w = 0;
			bone_o2bp.w.w = 1;
		}

		// Derive the rest pose bone-to-parent transforms from the inverse bind pose: b2p = o2bp(parent) * bp2o.
		WalkHierarchy<m4x4>([this](int idx, m4x4 const* parent_o2bp) -> m4x4
		{
			// Return this bone's inverse bind pose for its children.
			// Bind matrices can have non-orthogonal axes (e.g. rotated non-uniform scale); InvertAffine handles these and keeps an exact affine w row.
			auto b2o = InvertAffine(m_o2bp[idx]);
			m_rest_b2p[idx] = parent_o2bp ? *parent_o2bp * b2o : b2o;
			return m_o2bp[idx];
		});
	}

	// The ID of the root bone
	uint32_t Skeleton::Id() const
	{
		return m_id;
	}

	// The number of bones in this skeleton
	int Skeleton::BoneCount() const
	{
		return isize(m_bone_ids);
	}

	// Check if this skeleton is structurally compatible with another (same bone count and names)
	bool Skeleton::IsCompatible(Skeleton const& other) const
	{
		if (BoneCount() != other.BoneCount())
			return false;

		for (int i = 0, iend = BoneCount(); i != iend; ++i)
		{
			if (m_names[i] != other.m_names[i])
				return false;
		}
		return true;
	}

	// Ref-counting clean up function
	void Skeleton::RefCountZero(RefCounted<Skeleton>* doomed)
	{
		auto skel = static_cast<Skeleton*>(doomed);
		::pr::compute::Delete(skel);
	}
}
