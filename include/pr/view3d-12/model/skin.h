//*********************************************
// View 3d
//  Copyright (c) Rylogic Ltd 2022
//*********************************************
#pragma once
#include "pr/view3d-12/forward.h"
#include "pr/view3d-12/model/skeleton.h"

namespace pr::rdr12
{
	// Influence data for a single vertex in a mesh
	struct Skinfluence
	{
		int16_t m_bones[8];
		uint16_t m_weights[8]; // normalised weight [0,1] = [0,65535]
	};

	// Data required to skin a mesh
	struct Skin
	{
		using Descriptor = ::pr::compute::Descriptor;

		// See description in "animation.h"
		D3DPtr<ID3D12Resource> m_res;     // Buffer of 'Skinfluence[]'
		Descriptor m_srv;                 // SRV of the skin influence buffer
		SkeletonPtr m_skeleton;           // The skeleton (in rest pose) that this skin is matched with
		int m_influence_count;            // The number of influence records in 'm_res'
		int m_max_bone_index;             // The maximum bone index referenced by the packed influence data
		int m_min_skin_index;             // The minimum influence index referenced by the model vertices. Can be -1 for dead vertices.
		int m_max_skin_index;             // The maximum influence index referenced by the model vertices
		vector<int> m_bound_bone_indices; // The active bones with skinned-bound spheres
		vector<v4> m_bound_spheres;       // Bone-bound spheres in rest object space. xyz = centre, w = radius. Cleared when the model's vertices are updated.
		v2 m_weight_totals = {1, 1};      // Range of packed vertex weight sums, including one

		Skin();
		Skin(ResourceFactory& factory, std::span<Skinfluence const> verts, SkeletonPtr skeleton, int min_skin_index, int max_skin_index, std::span<int const> bound_bone_indices = {}, std::span<v4 const> bound_spheres = {});

		// Return conservative object-space bounds for this pose, or no bounds if the skin has no bone spheres.
		std::optional<BBox> PosedBounds(std::span<m4x4 const> pose_matrices) const;

		// True if 'has skin'
		explicit operator bool() const
		{
			return m_res != nullptr;
		}
	};
}

#if PR_UNITTESTS
#include "pr/common/unittests.h"
#include "pr/view3d-12/lighting/shadow_view.h"
namespace pr::rdr12::tests
{
	// Check the extrema of a sheared bone and vertices whose packed weights do not sum to one.
	PRUnitTest(SkinBoundsTests, Quick)
	{
		// A translated sphere exposes errors that scaling just its radius cannot cover.
		auto skin = Skin{};
		auto pose = m4x4::Identity();
		pose.y.x = pose.z.x = 1;
		pose.pos = v4{10, 0, 0, 1};
		auto matrices = std::span{&pose, 1};
		PR_EXPECT(!skin.PosedBounds(matrices));
		skin.m_bound_bone_indices.push_back(0);
		skin.m_bound_spheres.push_back(v4{0, 0, 0, 1});
		skin.m_weight_totals = v2{0.5f, 1.5f};

		// The first row projects the sphere to a half-width of sqrt(3), larger than any column length.
		auto bbox = skin.PosedBounds(matrices);
		PR_EXPECT(bbox && IsWithin(*bbox, v4{(10 - std::sqrt(3.0f)) * 0.5f, 0, 0, 1}));
		PR_EXPECT(bbox && IsWithin(*bbox, v4{(10 + std::sqrt(3.0f)) * 1.5f, 0, 0, 1}));

		// A reflected view can see an object outside the main view. A separate light can see a caster outside both.
		skin.m_weight_totals = v2{1, 1};
		auto mirror = m4x4::Identity();
		mirror.y.y = -1;
		mirror.pos.y = 4;
		auto light = m4x4::Identity();
		light.pos.y = -8;
		auto main_view = ShadowViewVolume(m4x4::Identity());
		auto mirror_view = ShadowViewVolume(mirror);
		auto light_view = ShadowViewVolume(light);
		pose = m4x4::Identity();
		pose.pos = v4{0, 4, 0.5f, 1};
		bbox = skin.PosedBounds(matrices);
		PR_EXPECT(bbox && !main_view.Sees(*bbox) && mirror_view.Sees(*bbox));
		pose.pos.y = 8;
		bbox = skin.PosedBounds(matrices);
		PR_EXPECT(bbox && !main_view.Sees(*bbox) && !mirror_view.Sees(*bbox) && light_view.Sees(*bbox));

		// Move the bone back across the main view edge while the root remains fixed.
		pose.pos.y = 1.9f;
		bbox = skin.PosedBounds(matrices);
		PR_EXPECT(bbox && main_view.Sees(*bbox));
	}
}
#endif
