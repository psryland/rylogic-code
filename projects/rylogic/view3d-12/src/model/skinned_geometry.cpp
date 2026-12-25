//*********************************************
// View 3d
//  Copyright (c) Rylogic Ltd 2022
//*********************************************
#include "pr/view3d-12/model/skinned_geometry.h"
#include "pr/view3d-12/main/renderer.h"
#include "pr/view3d-12/model/model.h"
#include "pr/view3d-12/model/pose.h"
#include "pr/view3d-12/model/skin.h"
#include "pr/view3d-12/model/skeleton.h"
#include "pr/view3d-12/resource/resource_store.h"
#include "pr/view3d-12/shaders/shader.h"

namespace pr::rdr12
{
	using namespace ::pr::compute;

	namespace
	{
		// The state in which raster and compute passes read skinned vertices. A skinned vertex buffer is in this state except during its skinning dispatch.
		auto const SkinnedReadState = D3D12_RESOURCE_STATE_VERTEX_AND_CONSTANT_BUFFER | D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE;
	}

	// Hash a model/pose cache key.
	size_t SkinnedGeometryCache::KeyHash::operator () (Key const& key) const
	{
		auto hash = std::hash<Model const*>{}(key.m_model);
		hash = hash * 16777619u ^ std::hash<Pose const*>{}(key.m_pose);
		return hash;
	}

	// Create the shared skinned-geometry compute cache.
	SkinnedGeometryCache::SkinnedGeometryCache(Renderer& rdr)
		: m_rdr(rdr)
		, m_model_deleted(rdr.store().ModelDeleted += std::bind(&SkinnedGeometryCache::OnModelDeleted, this, _1, _2))
		, m_cache()
		, m_frame()
		, m_signature()
		, m_pso()
		, m_mutex()
	{
		auto device = rdr.d3d();

		m_signature = RootSig(ERootSigFlags::ComputeOnly)
			.U32<CBufSkinning>(hlsl::ECBufReg::b0)
			.SRV(hlsl::ESRVReg::t0)
			.SRV(hlsl::ESRVReg::t1)
			.SRV(hlsl::ESRVReg::t2)
			.UAV(hlsl::EUAVReg::u0)
			.Create(device, "SkinnedGeometrySig");

		m_pso = ComputePSO(m_signature.get(), shader_code::skinning_cs)
			.Create(device, "SkinnedGeometryPSO");
	}

	// Destroy the shared skinned-geometry cache.
	SkinnedGeometryCache::~SkinnedGeometryCache()
	{
		for (auto& [key, entry] : m_cache)
			ReleaseEntry(entry);

		m_cache.clear();
	}

	// Return the skinned vertex buffer resource and view for 'model' at 'pose'.
	SkinnedGeometryCache::VBuffer SkinnedGeometryCache::VBuf(GfxCmdList& cmd_list, GpuUploadBuffer& upload_buffer, Model& model, PosePtr const& pose)
	{
		// Not a skinned model, use the regular vertex buffer.
		if (!model.m_skin || pose == nullptr)
		{
			return VBuffer{
				.m_resource = model.m_vb.get(),
				.m_view = &model.m_vb_view,
				.m_pose_revision = 0,
			};
		}

		// Sanity checks
		{
			assert(model.m_vstride.size() == sizeof(Vert) && "Skinned geometry compute path requires the standard View3D vertex layout");
			assert(model.m_skin.m_min_skin_index >= -1 && "Skinned geometry skin index is below the dead-vertex sentinel");
			assert(model.m_skin.m_max_skin_index < model.m_skin.m_influence_count && "Skinned geometry skin index exceeds the skin influence buffer");
			assert(model.m_skin.m_skeleton->Id() == pose->m_skeleton->Id() && "Skinned geometry pose skeleton mismatch");
			assert(model.m_skin.m_max_bone_index < pose->BoneCount() && "Skinned geometry pose bone index mismatch");
		}

		std::lock_guard lock(m_mutex);
		BarrierBatch barriers(cmd_list);

		// Visibility checks can populate the bounds before the first draw needs a buffer.
		auto& entry = EntryFor(model, pose);
		entry.m_last_drawn = m_frame;
		if (!entry.m_vb)
		{
			// Allocate on first use by any rendering pass.
			InitialiseBuffer(entry, model);

			// The new buffer is created in COMMON. Make the read state its default, so command lists that only draw the model need no barriers.
			barriers.Transition(entry.m_vb.get(), SkinnedReadState);
			barriers.Commit();
			DefaultResState(entry.m_vb.get(), SkinnedReadState);
		}

		// Upload the evaluated pose only when a pass actually needs its vertices.
		pose->Update(cmd_list, upload_buffer);

		// If the pose revision has changed since the last time we computed skinned vertices for this entry, we need to dispatch the compute shader again.
		// Otherwise the buffer is already in its default read state.
		if (entry.m_pose_revision != pose->Revision())
		{
			auto cb = CBufSkinning{
				.m_vertex_count = s_cast<uint32_t>(model.m_vcount),
				.m_skin_count = s_cast<uint32_t>(model.m_skin.m_influence_count),
				.m_pad = {},
				.m_model_to_object = model.m_m2root,
				.m_object_to_model = Invert(model.m_m2root),
			};

			// The source buffers are normally used outside compute, but this pass reads them as SRVs.
			barriers.Transition(entry.m_vb.get(), D3D12_RESOURCE_STATE_UNORDERED_ACCESS);
			barriers.Transition(model.m_vb.get(), D3D12_RESOURCE_STATE_VERTEX_AND_CONSTANT_BUFFER | D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
			barriers.Transition(model.m_skin.m_res.get(), D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
			barriers.Transition(pose->m_res.get(), D3D12_RESOURCE_STATE_NON_PIXEL_SHADER_RESOURCE);
			barriers.Commit();

			cmd_list.SetPipelineState(m_pso.get());
			cmd_list.SetComputeRootSignature(m_signature.get());
			cmd_list.SetComputeRoot32BitConstants(ERootParam::Constants, cb);
			cmd_list.SetComputeRootShaderResourceView(ERootParam::RestVertices, model.m_vb);
			cmd_list.SetComputeRootShaderResourceView(ERootParam::Skin, model.m_skin.m_res);
			cmd_list.SetComputeRootShaderResourceView(ERootParam::Pose, pose->m_res);
			cmd_list.SetComputeRootUnorderedAccessView(ERootParam::OutputVertices, entry.m_vb);
			cmd_list.Dispatch(DispatchCount(s_cast<int>(model.m_vcount), 128), 1, 1);

			barriers.UAV(entry.m_vb.get());
			barriers.Transition(entry.m_vb.get(), SkinnedReadState);
			barriers.Commit();

			entry.m_pose_revision = pose->Revision();
		}

		return VBuffer{
			.m_resource = entry.m_vb.get(),
			.m_view = &entry.m_vb_view,
			.m_pose_revision = entry.m_pose_revision,
		};
	}

	// Return the effective vertex buffer for raster, ray-cast, and later ray-tracing consumers.
	D3D12_VERTEX_BUFFER_VIEW const& SkinnedGeometryCache::VBufView(GfxCmdList& cmd_list, GpuUploadBuffer& upload_buffer, Model& model, PosePtr const& pose)
	{
		return *VBuf(cmd_list, upload_buffer, model, pose).m_view;
	}

	// Return the current-pose object/root-space bounding box for 'model' at 'pose'.
	std::optional<BBox> SkinnedGeometryCache::SkinnedModelBBox(Model const& model, Pose const& pose) const
	{
		{
			std::lock_guard lock(m_mutex);

			auto iter = m_cache.find(Key{ &model, &pose });
			if (iter != end(m_cache) && iter->second.m_bbox_revision == pose.Revision() && pose.m_time0 == pose.m_time1)
				return iter->second.m_bbox;
		}

		// BBox drawing happens before rendering updates the skinned-geometry cache, so evaluate stale poses synchronously.
		vector<m4x4> pose_matrices(pose.BoneCount());
		pose.EvaluatePose(pose_matrices);
		return model.m_skin.PosedBounds(pose_matrices);
	}

	// Remove cached geometry for 'model'.
	void SkinnedGeometryCache::Invalidate(Model const& model)
	{
		std::lock_guard lock(m_mutex);
		for (auto iter = begin(m_cache); iter != end(m_cache); )
		{
			if (iter->first.m_model != &model)
			{
				++iter;
				continue;
			}

			ReleaseEntry(iter->second);
			iter = m_cache.erase(iter);
		}
	}

	// Retire unused vertex buffers even when visibility checks still need the pose.
	void SkinnedGeometryCache::NewFrame()
	{
		// Released buffers are deferred until the GPU has finished with them, so a pair drawn in a frame still in flight stays valid.
		std::lock_guard lock(m_mutex);
		++m_frame;
		for (auto iter = begin(m_cache); iter != end(m_cache); )
		{
			// A bounds-only request must not keep a previously visible mesh resident.
			auto& entry = iter->second;
			if (m_frame - entry.m_last_used <= EvictAfterFrames)
			{
				// Retain the subscription so a rejected mesh needs no new entry next frame.
				if (entry.m_vb && m_frame - entry.m_last_drawn > EvictAfterFrames)
					ReleaseBuffer(entry);

				++iter;
				continue;
			}

			// No pass needs this pair any more.
			ReleaseEntry(entry);
			iter = m_cache.erase(iter);
		}
	}

	// Evaluate the current pose for rendering without uploading or skinning vertices.
	std::optional<BBox> SkinnedGeometryCache::EvaluateBounds(Model& model, PosePtr const& pose)
	{
		// Pose updates synchronously refresh all subscribed model bounds.
		std::lock_guard lock(m_mutex);
		return EntryFor(model, pose).m_bbox;
	}

	// Get the evaluated model/pose pair for this frame.
	SkinnedGeometryCache::Entry& SkinnedGeometryCache::EntryFor(Model& model, PosePtr const& pose)
	{
		// A model can change its vertex count while retaining its identity.
		auto [iter, added] = m_cache.try_emplace(Key{ &model, pose.get() });
		auto& entry = iter->second;
		entry.m_last_used = m_frame;
		if (added || entry.m_vcount != model.m_vcount)
		{
			// Discard stale geometry before subscribing to the new bounds.
			if (!added)
				ReleaseEntry(entry);

			// The entry can outlive a draw, but never its model or retained pose.
			entry.m_pose = pose;
			entry.m_pose_revision = ~0ULL;
			entry.m_bbox_revision = ~0ULL;
			entry.m_vcount = model.m_vcount;
			entry.m_pose_updated = AutoSub(pose->PoseUpdated += [this, &entry, &model](Pose&, PoseUpdatedArgs const& args)
			{
				// All meshes sharing the pose see the same evaluated revision.
				UpdateBBox(entry, model, args);
			});
		}

		// A previous pass may already have evaluated this pose before the entry subscribed.
		pose->Evaluate();
		if (entry.m_bbox_revision != pose->Revision())
			UpdateBBox(entry, model, PoseUpdatedArgs{ pose->m_matrices, pose->Revision() });

		return entry;
	}

	// Initialise the compute output buffer for a skinned model/pose pair.
	void SkinnedGeometryCache::InitialiseBuffer(Entry& entry, Model& model)
	{
		// The compute pass writes one vertex per rest vertex.
		auto desc = ResDesc::VBuf<Vert>(model.m_vcount, {}).usage(EUsage::UnorderedAccess).def_state(D3D12_RESOURCE_STATE_COMMON);
		
		// VBuffer needs to be in bytes, not count of 'Vert'
		auto d3d_desc = desc;
		d3d_desc.Width *= desc.ElemStride;

		// ResDesc stores buffer width as an element count; D3D12 expects the byte count when creating buffers directly.
		D3DPtr<ID3D12Resource> vb;
		Check(m_rdr.d3d()->CreateCommittedResource(&desc.HeapProps, desc.HeapFlags, &d3d_desc, D3D12_RESOURCE_STATE_COMMON, nullptr, __uuidof(ID3D12Resource), (void**)vb.address_of()));
		DefaultResState(vb.get(), D3D12_RESOURCE_STATE_COMMON);
		DebugName(vb, "SkinnedGeometry:VB");
		PR_GPU_MEMORY_TRACK(vb.get(), "SkinnedGeometry:VB");

		// Create a vertex buffer view for binding to the pipeline.
		auto vb_view = D3D12_VERTEX_BUFFER_VIEW{
			.BufferLocation = vb->GetGPUVirtualAddress(),
			.SizeInBytes = s_cast<UINT>(model.m_vcount * sizeof(Vert)),
			.StrideInBytes = sizeof(Vert),
		};

		entry.m_vb = std::move(vb);
		entry.m_vb_view = vb_view;
	}

	// Update the cached current-pose object/root-space bounding box for a skinned model/pose pair.
	void SkinnedGeometryCache::UpdateBBox(Entry& entry, Model const& model, PoseUpdatedArgs const& args)
	{
		entry.m_bbox = model.m_skin.PosedBounds(args.m_pose);
		entry.m_bbox_revision = args.m_revision;
	}

	// Retire the output buffer without disturbing the CPU pose.
	void SkinnedGeometryCache::ReleaseBuffer(Entry& entry)
	{
		// A frozen pose can re-enter with the same revision. Its replacement buffer still needs a skinning dispatch.
		m_rdr.DeferRelease(entry.m_vb);
		entry.m_vb = nullptr;
		entry.m_vb_view = {};
		entry.m_pose_revision = ~0ULL;
	}

	// Defer-release resources owned by a cache entry.
	void SkinnedGeometryCache::ReleaseEntry(Entry& entry)
	{
		// Stop pose notifications before dropping the retained pose.
		entry.m_pose_updated.reset();
		if (entry.m_vb)
			ReleaseBuffer(entry);

		// Discard the old bounds when the geometry changes.
		entry.m_pose = nullptr;
		entry.m_bbox.reset();
		entry.m_bbox_revision = ~0ULL;
		entry.m_vcount = 0;
	}

	// Remove entries that refer to a model that is being destroyed.
	void SkinnedGeometryCache::OnModelDeleted(Model& model, EmptyArgs const&)
	{
		Invalidate(model);
	}
}
