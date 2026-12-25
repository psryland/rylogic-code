//*********************************************
// View 3d
//  Copyright (c) Rylogic Ltd 2022
//*********************************************
#include "pr/view3d-12/model/skin.h"
#include "pr/view3d-12/resource/resource_factory.h"
#include "pr/view3d-12/resource/resource_store.h"

namespace pr::rdr12
{
	using ResDesc = ::pr::compute::ResDesc;

	Skin::Skin()
		: m_res()
		, m_srv()
		, m_skeleton()
		, m_influence_count()
		, m_max_bone_index()
		, m_min_skin_index()
		, m_max_skin_index(-1)
		, m_bound_bone_indices()
		, m_bound_spheres()
	{
	}
	Skin::Skin(ResourceFactory& factory, 	std::span<Skinfluence const> verts, SkeletonPtr skeleton, int min_skin_index, int max_skin_index, std::span<int const> bound_bone_indices, std::span<v4 const> bound_spheres)
		: m_res()
		, m_srv()
			, m_skeleton(skeleton)
		, m_influence_count(isize(verts))
		, m_max_bone_index()
		, m_min_skin_index(min_skin_index)
		, m_max_skin_index(max_skin_index)
		, m_bound_bone_indices(bound_bone_indices.begin(), bound_bone_indices.end())
		, m_bound_spheres(bound_spheres.begin(), bound_spheres.end())
	{
		assert(skeleton != nullptr && "A skin requires the skeleton its influences index into");
		assert(bound_bone_indices.size() == bound_spheres.size() && "Skinned bound bone indices and spheres should be parallel arrays");

		for (auto const& influence : verts)
		{
			// SkinVertex uses the packed weights directly. Quantisation and dropped influences can change their sum.
			auto total = 0;
			for (auto weight : influence.m_weights)
				total += weight;

			// Include unit weight so the unscaled bone bounds are always covered.
			m_weight_totals.x = std::min(m_weight_totals.x, total / 65535.0f);
			m_weight_totals.y = std::max(m_weight_totals.y, total / 65535.0f);
			for (auto bone_index : influence.m_bones)
				m_max_bone_index = std::max(m_max_bone_index, static_cast<int>(static_cast<uint16_t>(bone_index)));
		}

		ResourceStore::Access store(factory.rdr());

		// Create the buffer for the vertex bone weights
		ResDesc rdesc = ResDesc::Buf<Skinfluence>(isize(verts), verts).def_state(D3D12_RESOURCE_STATE_ALL_SHADER_RESOURCE);
		m_res = factory.CreateResource(rdesc, "skin");

		// Create the skin SRV
		D3D12_SHADER_RESOURCE_VIEW_DESC srv_desc = {
			.Format = DXGI_FORMAT::DXGI_FORMAT_UNKNOWN,
			.ViewDimension = D3D12_SRV_DIMENSION::D3D12_SRV_DIMENSION_BUFFER,
			.Shader4ComponentMapping = D3D12_DEFAULT_SHADER_4_COMPONENT_MAPPING,
			.Buffer = {
				.FirstElement = 0,
				.NumElements = s_cast<UINT>(isize(verts)),
				.StructureByteStride = sizeof(Skinfluence),
				.Flags = D3D12_BUFFER_SRV_FLAGS::D3D12_BUFFER_SRV_FLAG_NONE,
			},
		};
		m_srv = store.Descriptors().Create(m_res.get(), srv_desc);
	}

	// Calculate the current-pose object/root-space bbox from the skin's bone-bound spheres and object-space pose matrices.
	std::optional<BBox> Skin::PosedBounds(std::span<m4x4 const> pose_matrices) const
	{
		// A partial set of transformed spheres cannot prove that a draw is outside the view.
		assert(m_bound_bone_indices.size() == m_bound_spheres.size() && "Skinned bbox bone index/sphere arrays should be parallel");
		auto bbox = BBox::Reset();
		for (int i = 0, iend = isize(m_bound_spheres); i != iend; ++i)
		{
			// Match each rest sphere with its current bone placement.
			auto bone_index = m_bound_bone_indices[i];
			if (bone_index < 0 || bone_index >= isize(pose_matrices))
			{
				// Keep the draw if the supplied skeleton does not cover this skin.
				assert(false && "Skinned bbox bone index exceeds the pose buffer");
				return std::nullopt;
			}

			// Each output coordinate varies by the sphere radius times its matrix row length, including under shear.
			auto const& pose = pose_matrices[bone_index];
			auto sphere = m_bound_spheres[i];
			auto centre = pose * sphere.w1();
			auto rows = Transpose(pose);
			auto radius = sphere.w * std::max({Length(rows.x.xyz), Length(rows.y.xyz), Length(rows.z.xyz)}) * 1.05f;
			auto radius3 = v4{radius, radius, radius, 0};
			bbox.Grow(centre + radius3);
			bbox.Grow(centre - radius3);
		}
		if (!bbox.valid())
			return std::nullopt;

		// Each weighted vertex is a point in the box scaled about the object origin by its non-negative weight sum.
		// Both endpoint scales cover all intermediate sums, including vertices with zero total weight.
		auto lower = bbox.Lower();
		auto upper = bbox.Upper();
		for (auto scale : {m_weight_totals.x, m_weight_totals.y})
		{
			// Only xyz is weighted; the shader always writes w = 1.
			if (scale == 1)
				continue;

			// Use the original corners for both scales.
			bbox.Grow((lower * scale).w1());
			bbox.Grow((upper * scale).w1());
		}
		return bbox;
	}
}
