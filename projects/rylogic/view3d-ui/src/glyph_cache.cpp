//*********************************************
// View3DUI
//  Copyright (C) Rylogic Ltd 2026
//*********************************************
#include "glyph_cache.h"

namespace pr::view3d::ui
{
	bool GlyphAtlasPage::TryPlace(std::uint32_t width_px, std::uint32_t height_px, std::uint32_t& out_x, std::uint32_t& out_y)
	{
		if (width_px > m_dim_px || height_px > m_dim_px)
			return false; // a single glyph larger than a whole page can never be packed

		// Try to continue the current shelf first; only start a new shelf below it when the
		// glyph does not fit in the remaining width, which keeps horizontal packing tight.
		if (m_cursor_x + width_px <= m_dim_px && m_cursor_y + height_px <= m_dim_px)
		{
			out_x = m_cursor_x;
			out_y = m_cursor_y;
			m_cursor_x += width_px;
			m_shelf_h = std::max(m_shelf_h, height_px);
			return true;
		}

		auto next_shelf_y = m_cursor_y + m_shelf_h;
		if (next_shelf_y + height_px > m_dim_px || width_px > m_dim_px)
			return false; // this page has no room left for a glyph of this height, regardless of x

		out_x = 0;
		out_y = next_shelf_y;
		m_cursor_x = width_px;
		m_cursor_y = next_shelf_y;
		m_shelf_h = height_px;
		return true;
	}

	GlyphCache::GlyphCache(std::uint32_t page_dim_px, std::uint32_t max_pages, std::uint64_t max_bytes)
		: m_page_dim_px(page_dim_px)
		, m_bytes_per_page(page_dim_px * page_dim_px)
	{
		// The effective page limit is the tighter of the caller's explicit page count and however
		// many pages fit within the byte budget, so a caller only needs to reason about one of the
		// two Config fields at a time without either one silently overriding the other.
		auto pages_by_bytes = m_bytes_per_page != 0 ? static_cast<std::uint32_t>(max_bytes / m_bytes_per_page) : 0u;
		m_max_pages = std::min(max_pages, pages_by_bytes);
	}

	EStatus GlyphCache::Acquire(GlyphKey const& key, std::uint64_t sync_point, std::uint64_t completed_sync_point, std::uint32_t width_px, std::uint32_t height_px, std::int32_t origin_x_px, std::int32_t origin_y_px, GlyphSlot& out_slot, bool& out_page_cleared)
	{
		// A resident glyph only needs its page marked as used. A page used by the current frame must never pass the completion test below.
		assert(completed_sync_point < sync_point && "The current frame's GPU work cannot already be complete");
		out_page_cleared = false;
		if (auto const* slot = Use(key, sync_point))
		{
			out_slot = *slot;
			return EStatus::Success;
		}

		// A glyph larger than a whole page can never be packed, so reject it before it costs a new or recycled page.
		if (width_px > m_page_dim_px || height_px > m_page_dim_px)
			return EStatus::ResourceLimit;

		// Try every existing page in order before adding a new one, so earlier pages fill up
		// completely rather than fragmenting placements arbitrarily across pages.
		for (auto page_index = std::size_t{}; page_index != m_pages.size(); ++page_index)
		{
			auto& page = m_pages[page_index];
			auto const was_empty = page.Empty();
			std::uint32_t x = 0, y = 0;
			if (!page.TryPlace(width_px, height_px, x, y))
				continue;

			m_page_sync_point[page_index] = sync_point;
			out_page_cleared = was_empty;
			out_slot = AddSlot(key, static_cast<std::uint32_t>(page_index), x, y, width_px, height_px, origin_x_px, origin_y_px);
			return EStatus::Success;
		}

		// Choose an empty page: a new one while the budget allows, otherwise the least recently used page that no unfinished GPU work can still read.
		auto page_index = m_pages.size();
		if (m_pages.size() < m_max_pages)
		{
			m_pages.emplace_back(m_page_dim_px);
			m_page_sync_point.push_back(sync_point);
		}
		else
		{
			// Find the page whose last use is oldest, then recycle it only once the GPU has finished every frame that used it.
			auto oldest = std::min_element(m_page_sync_point.begin(), m_page_sync_point.end());
			if (oldest == m_page_sync_point.end() || *oldest > completed_sync_point)
				return EStatus::ResourceLimit;

			page_index = static_cast<std::size_t>(oldest - m_page_sync_point.begin());
			std::erase_if(m_slots, [page_index](auto const& entry) { return entry.second.page == page_index; });
			m_pages[page_index] = GlyphAtlasPage(m_page_dim_px);
		}

		// An empty page always has room, because the glyph is no larger than a page.
		std::uint32_t x = 0, y = 0;
		auto const placed = m_pages[page_index].TryPlace(width_px, height_px, x, y);
		assert(placed && "An empty page must fit any glyph no larger than the page");
		(void)placed;

		m_page_sync_point[page_index] = sync_point;
		out_page_cleared = true;
		out_slot = AddSlot(key, static_cast<std::uint32_t>(page_index), x, y, width_px, height_px, origin_x_px, origin_y_px);
		return EStatus::Success;
	}

	GlyphSlot const& GlyphCache::AddSlot(GlyphKey const& key, std::uint32_t page_index, std::uint32_t x, std::uint32_t y, std::uint32_t width_px, std::uint32_t height_px, std::int32_t origin_x_px, std::int32_t origin_y_px)
	{
		// UVs are normalised by the page size so the shader samples the slot's rectangle on its array slice.
		auto const dim = static_cast<float>(m_page_dim_px);
		auto slot = GlyphSlot{
			.page = page_index,
			.pixel_x = x,
			.pixel_y = y,
			.pixel_w = width_px,
			.pixel_h = height_px,
			.origin_x_px = origin_x_px,
			.origin_y_px = origin_y_px,
			.uv0_x = static_cast<float>(x) / dim,
			.uv0_y = static_cast<float>(y) / dim,
			.uv1_x = static_cast<float>(x + width_px) / dim,
			.uv1_y = static_cast<float>(y + height_px) / dim,
		};
		return m_slots.emplace(key, slot).first->second;
	}

	GlyphSlot const* GlyphCache::Use(GlyphKey const& key, std::uint64_t sync_point)
	{
		// Stamp the glyph's page so it is not recycled until the GPU has finished this frame.
		auto it = m_slots.find(key);
		if (it == m_slots.end())
			return nullptr;

		m_page_sync_point[it->second.page] = sync_point;
		return &it->second;
	}

	void GlyphCache::Reset()
	{
		m_pages.clear();
		m_page_sync_point.clear();
		m_slots.clear();
	}

	GlyphSlot const* GlyphCache::Find(GlyphKey const& key) const
	{
		auto it = m_slots.find(key);
		return it != m_slots.end() ? &it->second : nullptr;
	}
}