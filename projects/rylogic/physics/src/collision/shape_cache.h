//*********************************************
// Physics Engine
//  Copyright (C) Rylogic Ltd 2016
//*********************************************
#pragma once
#include "pr/physics/forward.h"
#include "src/compute/physics_types.h"

namespace pr::physics
{
	struct ShapeCache
	{
		// Note:
		//  - Cached collision shape data that persists across frames.
		//  - Shapes are only re-packed when first seen, after being evicted, or when Flush compacts the arrays.
		//  - Evicted and stale entries leave their packed data in place, unreferenced, so other slots never move until compaction.
		//  - When no shapes change between frames, the GPU upload can be skipped entirely.
		//  - Within one 'm_layout', packed data only grows at the end of each array, and existing slots only change through RefreshTransform,
		//    which records them in the dirty range. A consumer that remembers the layout and the array sizes it last copied therefore needs
		//    only the appended tails and the dirty range. A different 'm_layout' means every existing index or offset may have moved.

		static constexpr int StaleFrameLimit = 10; // Evict shapes unused for this many frames

		struct Entry
		{
			int gpu_index;      // Index into m_shapes / m_verts arrays
			int vert_offset;    // For polytopes/triangles: offset into m_verts
			int vert_count;     // For polytopes/triangles: number of vertices
			int face_offset;    // For polytopes: offset into m_faces
			int face_count;     // For polytopes: number of faces
			int edge_offset;    // For polytopes: offset into m_edges
			int edge_count;     // For polytopes: number of edges
			int child_count;    // For compounds: number of flattened convex leaves that follow the root entry
			int last_used;      // Frame counter when last referenced
		};

		std::vector<GpuShape> m_shapes;                    // Packed GPU shapes
		std::vector<v4> m_verts;                           // Shared vertex buffer (polytope/triangle verts)
		std::vector<GpuPolytopeFace> m_faces;              // Shared polytope face buffer
		std::vector<GpuPolytopeEdge> m_edges;              // Shared polytope edge buffer
		std::unordered_map<Shape const*, Entry> m_entries; // Shape pointer → cache entry
		int m_frame;                                       // Current frame counter
		uint64_t m_layout;                                 // Identity of the current packed layout, unique across all caches. Appending keeps it; repacking replaces it.
		int m_dirty_begin;                                 // First 'm_shapes' slot changed in place since the last ClearDirty
		int m_dirty_end;                                   // One past the last 'm_shapes' slot changed in place since the last ClearDirty

		ShapeCache()
			: m_shapes()
			, m_verts()
			, m_faces()
			, m_edges()
			, m_entries()
			, m_frame(0)
			, m_layout(NewLayout())
			, m_dirty_begin(0)
			, m_dirty_end(0)
		{}

		// Begin a new frame. Must be called before any GetOrAdd() calls.
		void BeginFrame()
		{
			++m_frame;

			// Periodically flush stale shapes (every 10 frames)
			if (m_frame % StaleFrameLimit == 0)
				Flush();
		}

		// Drop all cached shapes and entries. Call after any caller-owned Shape that has
		// been passed to GetOrAdd() may have been destroyed — entry keys are raw Shape
		// pointers and the cache cannot detect dangling pointers itself. The next
		// GetOrAdd() will rebuild from scratch under a new layout, so consumers
		// re-copy everything.
		void Reset()
		{
			m_shapes.clear();
			m_verts.clear();
			m_faces.clear();
			m_edges.clear();
			m_entries.clear();
			m_frame = 0;
			m_layout = NewLayout();
			ClearDirty();
		}

		// Forget the in-place changes recorded by RefreshTransform, after the consumer has copied them.
		void ClearDirty()
		{
			m_dirty_begin = 0;
			m_dirty_end = 0;
		}

		// Forget 'shape' before its caller destroys it, so a later shape at the same address is packed from its own data.
		void Evict(Shape const& shape)
		{
			// The packed data of other entries keeps its indices. The evicted data stays in the arrays, unreferenced, until a Flush compacts them.
			m_entries.erase(&shape);
		}

		// Get the GPU shape index for a collision shape, adding it to the cache if new.
		// Returns the index into m_shapes.
		int GetOrAdd(Shape const& shape)
		{
			auto it = m_entries.find(&shape);
			if (it != m_entries.end())
			{
				it->second.last_used = m_frame;
				return it->second.gpu_index;
			}

			// New shape — pack it into the GPU buffers. Compound shapes also append their flattened
			// convex leaves, which are immutable for the lifetime of the cache entry, so per-child data
			// is built once rather than per step.
			auto vert_offset = static_cast<int>(m_verts.size());
			auto face_offset = static_cast<int>(m_faces.size());
			auto edge_offset = static_cast<int>(m_edges.size());
			auto idx = PackShapeTree(shape, m_shapes, m_verts, &m_faces, &m_edges);
			auto vert_count = static_cast<int>(m_verts.size()) - vert_offset;
			auto face_count = static_cast<int>(m_faces.size()) - face_offset;
			auto edge_count = static_cast<int>(m_edges.size()) - edge_offset;

			m_entries[&shape] = Entry{
				.gpu_index = idx,
				.vert_offset = vert_offset,
				.vert_count = vert_count,
				.face_offset = face_offset,
				.face_count = face_count,
				.edge_offset = edge_offset,
				.edge_count = edge_count,
				.child_count = m_shapes[idx].child_count,
				.last_used = m_frame,
			};
			return idx;
		}

		// Update the packed transform and bounds of a cached leaf shape after its 'm_s2r' changed in place.
		// Shapes not in the cache need nothing, because they are packed from current data when first seen.
		void RefreshTransform(Shape const& shape)
		{
			// Only the transform-derived fields change, so the entry keeps its slot and its vertex, face, and edge ranges.
			assert(shape.m_type != collision::EShape::Array && "Compound shapes keep absolute child transforms; refresh is for leaf shapes");
			auto it = m_entries.find(&shape);
			if (it == m_entries.end())
				return;

			auto const index = it->second.gpu_index;
			auto& gpu = m_shapes[index];
			gpu.s2rb = shape.m_s2r;
			gpu.rb_bbox = shape.m_s2r * shape.m_bbox;

			// Record the slot so consumers copy only the changed range.
			m_dirty_begin = m_dirty_begin != m_dirty_end ? std::min(m_dirty_begin, index) : index;
			m_dirty_end = std::max(m_dirty_end, index + 1);
		}

		// Evict shapes that haven't been used for StaleFrameLimit frames, and compact the packed arrays once their unreferenced data outweighs the live data.
		// This is called periodically (not every frame). Compacting starts a new layout, which makes every consumer copy and replan everything,
		// so it is deferred until it reclaims at least as much as it rebuilds.
		void Flush()
		{
			// Evicting a stale entry leaves its packed data in place, unreferenced, so the layout and other entries' slots stay valid.
			std::erase_if(m_entries, [this](auto const& kv)
			{
				// Entries unused for longer than the limit are stale.
				return m_frame - kv.second.last_used > StaleFrameLimit;
			});

			// Compare the bytes still referenced by entries with the bytes of the whole packed arrays.
			auto live_bytes = size_t{};
			for (auto const& [ptr, entry] : m_entries)
			{
				// A compound root is followed by its flattened leaves.
				live_bytes += (1 + entry.child_count) * sizeof(GpuShape);
				live_bytes += entry.vert_count * sizeof(v4);
				live_bytes += entry.face_count * sizeof(GpuPolytopeFace);
				live_bytes += entry.edge_count * sizeof(GpuPolytopeEdge);
			}
			auto const total_bytes =
				m_shapes.size() * sizeof(GpuShape) +
				m_verts.size() * sizeof(v4) +
				m_faces.size() * sizeof(GpuPolytopeFace) +
				m_edges.size() * sizeof(GpuPolytopeEdge);
			if (total_bytes - live_bytes <= live_bytes)
				return;

			// Rebuild the arrays from the surviving entries
			auto old_entries = std::move(m_entries);
			m_entries.clear();
			m_shapes.clear();
			m_verts.clear();
			m_faces.clear();
			m_edges.clear();

			for (auto& [ptr, entry] : old_entries)
			{
				// Re-pack this shape at its new index
				auto new_vert_offset = static_cast<int>(m_verts.size());
				auto new_face_offset = static_cast<int>(m_faces.size());
				auto new_edge_offset = static_cast<int>(m_edges.size());
				auto new_idx = PackShapeTree(*ptr, m_shapes, m_verts, &m_faces, &m_edges);
				auto new_vert_count = static_cast<int>(m_verts.size()) - new_vert_offset;
				auto new_face_count = static_cast<int>(m_faces.size()) - new_face_offset;
				auto new_edge_count = static_cast<int>(m_edges.size()) - new_edge_offset;

				m_entries[ptr] = Entry{
					.gpu_index = new_idx,
					.vert_offset = new_vert_offset,
					.vert_count = new_vert_count,
					.face_offset = new_face_offset,
					.face_count = new_face_count,
					.edge_offset = new_edge_offset,
					.edge_count = new_edge_count,
					.child_count = m_shapes[new_idx].child_count,
					.last_used = entry.last_used,
				};
			}
			m_layout = NewLayout();
			ClearDirty();
		}

	private:

		// Draw a layout identity that no other layout of any cache shares, so a consumer can never confuse two layouts.
		static uint64_t NewLayout()
		{
			static std::atomic<uint64_t> s_next = 0;
			return ++s_next;
		}
	};
}
