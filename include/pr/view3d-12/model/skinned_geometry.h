//*********************************************
// View 3d
//  Copyright (c) Rylogic Ltd 2022
//*********************************************
#pragma once
#include "pr/view3d-12/forward.h"
#include "pr/view3d-12/model/vertex_layout.h"

namespace pr::rdr12
{
	struct PoseUpdatedArgs;

	// Shared GPU-computed current-pose vertex buffers for skinned models.
	// A visibility check can keep a model/pose pair's bounds current without needing its vertex buffer. Each drawn pair gets a buffer as large as the
	// model's own. After 'EvictAfterFrames' undrawn frames across all windows, release that buffer and skin again on the next draw, even for a frozen pose.
	struct SkinnedGeometryCache
	{
		// The number of frames, over every window, that a pair may go undrawn before its vertex buffer is released
		static constexpr int64_t EvictAfterFrames = 120;

	private:

		using GfxCmdList = ::pr::compute::GfxCmdList;
		using GpuUploadBuffer = ::pr::compute::GpuUploadBuffer;

		struct Key
		{
			Model const* m_model;
			Pose const* m_pose;

			friend bool operator == (Key const&, Key const&) = default;
		};
		struct KeyHash
		{
			size_t operator () (Key const& key) const;
		};
		struct Entry
		{
			D3DPtr<ID3D12Resource> m_vb;
			D3D12_VERTEX_BUFFER_VIEW m_vb_view;
			PosePtr m_pose;
			AutoSub m_pose_updated;
			std::optional<BBox> m_bbox;
			uint64_t m_pose_revision;
			uint64_t m_bbox_revision;
			int64_t m_vcount;
			int64_t m_last_used; // Last bounds or vertex request.
			int64_t m_last_drawn; // Last vertex request, independent of visibility checks.
		};
		struct CBufSkinning
		{
			uint32_t m_vertex_count;
			uint32_t m_skin_count;
			uint32_t m_pad[2];
			m4x4 m_model_to_object;
			m4x4 m_object_to_model;
		};
		struct ERootParam
		{
			enum
			{
				Constants,
				RestVertices,
				Skin,
				Pose,
				OutputVertices,
			};
		};

		Renderer& m_rdr;
		AutoSub m_model_deleted;
		std::unordered_map<Key, Entry, KeyHash> m_cache;
		int64_t m_frame;
		D3DPtr<ID3D12RootSignature> m_signature;
		D3DPtr<ID3D12PipelineState> m_pso;
		mutable std::mutex m_mutex;

	public:

		struct VBuffer
		{
			ID3D12Resource* m_resource;
			D3D12_VERTEX_BUFFER_VIEW const* m_view;
			uint64_t m_pose_revision;
		};

		SkinnedGeometryCache(Renderer& rdr);
		SkinnedGeometryCache(SkinnedGeometryCache&&) = delete;
		SkinnedGeometryCache(SkinnedGeometryCache const&) = delete;
		SkinnedGeometryCache& operator = (SkinnedGeometryCache&&) = delete;
		SkinnedGeometryCache& operator = (SkinnedGeometryCache const&) = delete;
		~SkinnedGeometryCache();

		// Return the skinned vertex buffer resource and view for 'model' at 'pose'.
		VBuffer VBuf(GfxCmdList& cmd_list, GpuUploadBuffer& upload_buffer, Model& model, PosePtr const& pose);

		// Return the vertex buffer that represents 'model' at 'pose', dispatching compute work only when the cached pose is stale.
		D3D12_VERTEX_BUFFER_VIEW const& VBufView(GfxCmdList& cmd_list, GpuUploadBuffer& upload_buffer, Model& model, PosePtr const& pose);

		// Return the current-pose object/root-space bounding box for 'model' at 'pose'.
		std::optional<BBox> SkinnedModelBBox(Model const& model, Pose const& pose) const;

		// Evaluate the current pose for rendering and return its object-space bounds without requesting GPU vertices.
		std::optional<BBox> EvaluateBounds(Model& model, PosePtr const& pose);

		// Remove cached geometry for 'model' because its rest-pose geometry or skinning data has changed.
		void Invalidate(Model const& model);

		// Retire unused buffers and bounds independently after 'EvictAfterFrames'. Call once at the start of each window's frame.
		void NewFrame();

	private:

		// Return the current model/pose entry while the caller holds the cache lock.
		Entry& EntryFor(Model& model, PosePtr const& pose);

		// Allocate the compute output only when a draw needs vertices.
		void InitialiseBuffer(Entry& entry, Model& model);

		// Update the cached current-pose object/root-space bounding box for 'entry'.
		void UpdateBBox(Entry& entry, Model const& model, PoseUpdatedArgs const& args);

		// Retire the GPU output without discarding the current bounds.
		void ReleaseBuffer(Entry& entry);

		// Release the bounds subscription, pose and any remaining GPU output.
		void ReleaseEntry(Entry& entry);

		// Remove cached geometry for a model deletion notification.
		void OnModelDeleted(Model& model, EmptyArgs const&);
	};
}
