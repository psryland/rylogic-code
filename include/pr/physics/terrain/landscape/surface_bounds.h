//*********************************************
// Physics Terrain
//  Copyright (C) Rylogic Ltd 2026
//*********************************************
#pragma once
#include "pr/physics/terrain/forward.h"
#include "pr/physics/terrain/landscape/baseline_surface.h"

namespace pr::physics::terrain::landscape
{
	// Proven limits of a baseline surface over a closed XY rectangle. Every surface point (x, y, h) in the rectangle has
	// m_height_min <= h <= m_height_max and a gradient length |grad h| <= m_slope_max. The limits hold for the double-precision CPU evaluator
	// (BaselineSurface::Sample); single-precision shader evaluators need their own extra margins. Exclusion volumes are ignored: they only remove solid
	// below the surface, so the surface remains an upper limit of the solid.
	struct SurfaceBound
	{
		double m_height_min;
		double m_height_max;
		double m_slope_max;

		// Return a bound that proves nothing: any height and any slope.
		static SurfaceBound Unbounded() noexcept;

		// Return true if every limit is finite.
		bool Bounded() const noexcept;
	};

	// Bound the undecorated surface described by 'recipe' over the closed rectangle [min_xy, max_xy].
	// The bound comes from interval arithmetic over the same terrain composition as BaselineEvaluate, so it holds for every point, not only for samples.
	// Returns Unbounded() if the rectangle leaves the recipe's supported range or the arithmetic cannot prove a bound.
	// Throws invalid_argument if a corner is not finite or min_xy > max_xy on either axis.
	SurfaceBound BoundBaseline(shared::BaselineRecipe const& recipe, v2d min_xy, v2d max_xy);

	// Bound 'surface', including its decals, over the closed rectangle [min_xy, max_xy]. Fails and throws as BoundBaseline.
	SurfaceBound BoundSurface(BaselineSurface const& surface, v2d min_xy, v2d max_xy);

	// A grid of proven surface bounds over a square region, with a pyramid of merged levels for fast rectangle queries.
	// The undecorated part depends only on the surface recipe and is the costly part to build. Redecorate() reuses it when only the decals change.
	class SurfaceBounds
	{
	public:

		// The largest supported grid, in cells per side.
		inline static int constexpr MaxCellsPerSide = 4096;

		// Bound 'surface' on a grid of 'cells_per_side' square cells of 'cell_size' metres, whose lowest corner is 'origin_xy'.
		// Cells outside the surface's supported range are Unbounded(). Throws invalid_argument for a non-finite origin, a cell size that is not finite
		// and positive, or 'cells_per_side' outside [1, MaxCellsPerSide].
		SurfaceBounds(BaselineSurface const& surface, v2d origin_xy, double cell_size, int cells_per_side);

		// Return bounds for 'surface' on the same grid, reusing this grid's undecorated bounds. 'surface' must have the same recipe as the surface this
		// grid was built from, and may have different decals. Throws invalid_argument if the recipe differs.
		SurfaceBounds Redecorate(BaselineSurface const& surface) const;

		// Return the lowest corner of the covered region.
		v2d Origin() const noexcept;

		// Return the edge length of a cell in metres.
		double CellSize() const noexcept;

		// Return the number of cells along each side.
		int CellsPerSide() const noexcept;

		// Return the decorated cell bounds in row-major order, with rows along +Y. Cell (x, y) covers origin + [x, x + 1] * size by origin + [y, y + 1] * size.
		std::span<SurfaceBound const> Cells() const noexcept;

		// Return a bound over the closed rectangle [min_xy, max_xy]. The result is the union of at most four pyramid entries that cover the rectangle,
		// so it can be wider than BoundSurface over the same rectangle. Returns Unbounded() unless the rectangle lies wholly inside the region.
		// Throws invalid_argument if a corner is not finite or min_xy > max_xy on either axis.
		SurfaceBound Query(v2d min_xy, v2d max_xy) const;

	private:

		shared::BaselineRecipe m_recipe;
		v2d m_origin_xy;
		double m_cell_size;
		int m_cells_per_side;

		// Undecorated cell bounds, shared by every grid made from this one with Redecorate().
		std::shared_ptr<std::vector<SurfaceBound> const> m_undecorated;

		// m_levels[0] holds the decorated cells. Each higher level merges 2x2 entries of the level below, rounding its size up, until one entry remains.
		std::vector<std::vector<SurfaceBound>> m_levels;

		// Construct a grid that shares 'undecorated', then decorate it with 'decals'.
		SurfaceBounds(SurfaceBounds const& source, std::span<TerrainDecal const> decals);

		// Build m_levels from m_undecorated and 'decals'.
		void Decorate(std::span<TerrainDecal const> decals);
	};
}
