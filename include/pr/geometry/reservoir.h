// Plane sections of a communicating reservoir, in local metres.
#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <numeric>
#include <optional>
#include <stdexcept>
#include <vector>
#include "pr/math/math.h"

namespace pr::geometry
{
	// A disjoint-interior tetrahedral partition. The caller owns connectivity and non-overlap.
	class Reservoir
	{
	public:
		using Point = math::Vec3<double>;
		using Triangle = std::array<Point, 3>;
		using Tetrahedron = std::array<Point, 4>;

		// Additive integrals in cubic metres and metres to the fourth power.
		struct Measure
		{
			double m_volume = 0;
			Point m_moment = {};

			// Combine disjoint regions before dividing by volume.
			void Add(Measure const& part)
			{
				// Empty regions contribute zero without needing a centroid.
				m_volume += part.m_volume;
				m_moment += part.m_moment;
			}
		};

		// Plane height along a unit normal, achieved integrals and signed volume error.
		struct Fill : Measure
		{
			double m_height = 0;
			double m_residual = 0;
			bool m_converged = true;

			// An empty reservoir has no centre of mass.
			std::optional<Point> Centroid() const
			{
				// Divide only once for the whole partition.
				if (m_volume == 0)
					return {};

				// Each moment is relative to the local origin.
				return m_moment / m_volume;
			}
		};

		// Add one finite cell in either winding.
		void Add(Tetrahedron const& points)
		{
			// Cache whole-cell contributions for repeated plane queries.
			auto full = Integrate(points);
			if (!(full.m_volume > 0) || !std::isfinite(m_full.m_volume + full.m_volume) || !std::isfinite(Dot(full.m_moment, full.m_moment)))
				throw std::invalid_argument("Invalid or degenerate reservoir tetrahedron");

			// Do not change capacity if storage allocation fails.
			m_cells.push_back({points, full});
			m_full.Add(full);
		}

		// Integrated capacity and moment up to the virtual closure.
		Measure const& Full() const
		{
			// No projection is required for the closed volume.
			return m_full;
		}

		// Measure the region dot(normal, point) <= height. Optional triangles face the unit normal.
		Fill Below(Point normal, double height, std::vector<Triangle>* surface = nullptr) const
		{
			// A plane may also lie completely outside the partition.
			if (!std::isfinite(height))
				throw std::invalid_argument("Plane height must be finite");

			// Reuse the same clipping and boundary rules as inversion.
			return Projection(*this, normal).At(height, surface);
		}

		// Solve to absolute cubic-metre or metre tolerance, returning the actual residual even at floating-point exhaustion.
		Fill Solve(Point normal, double volume, double volume_tol, double height_tol, std::vector<Triangle>* surface = nullptr) const
		{
			// Never silently clamp an invalid stored volume.
			if (!(volume >= 0 && volume <= m_full.m_volume && volume_tol >= 0 && height_tol >= 0) || !std::isfinite(volume_tol) || !std::isfinite(height_tol))
				throw std::invalid_argument("Volume must be within capacity and tolerances finite and nonnegative");

			// The closure gives deterministic empty and full levels even when a whole face is horizontal.
			auto projection = Projection(*this, normal);
			auto lo = projection.m_lo;
			auto hi = projection.m_hi;
			if (volume == 0 || volume == m_full.m_volume)
				return projection.At(volume == 0 ? lo : hi, surface);

			// Bisect until the requested accuracy or adjacent representable heights. Equality favours the lower bracket on ties.
			for (;;)
			{
				// Emit the surface only once, at the reported level.
				auto mid = std::midpoint(lo, hi);
				auto residual = projection.At(mid, nullptr).m_volume - volume;
				auto converged = std::abs(residual) <= volume_tol || hi - lo <= height_tol;
				if (converged || mid == lo || mid == hi)
				{
					// Report numerical exhaustion separately from success.
					auto result = projection.At(mid, surface);
					result.m_residual = residual;
					result.m_converged = converged;
					return result;
				}
				if (residual < 0)
					lo = mid;
				else
					hi = mid;
			}
		}

	private:
		// Cached geometry is independent of pose and fill.
		struct Cell
		{
			Tetrahedron m_points;
			Measure m_full;
		};
		std::vector<Cell> m_cells;
		Measure m_full;

		// Integrate one tetrahedron, including collapsed pieces from cuts through vertices.
		static Measure Integrate(Tetrahedron const& points)
		{
			// Edge differences avoid forming a large determinant relative to the world origin.
			auto const& [a,b,c,d] = points;
			auto volume = std::abs(Dot(b-a, Cross(c-a, d-a))) / 6;
			return {volume, (a+b+c+d) * (volume / 4)};
		}

		// Per-query scratch; concurrent readers never mutate the partition.
		struct Projection
		{
			Reservoir const& m_region;
			Point m_normal;
			double m_lo = std::numeric_limits<double>::infinity();
			double m_hi = -std::numeric_limits<double>::infinity();
			std::vector<std::array<double, 4>> m_levels;

			// Project each vertex just once during inversion.
			Projection(Reservoir const& region, Point normal)
				:m_region(region)
				,m_normal(normal)
			{
				// Require a unit direction so the height tolerance is a distance.
				if (region.m_cells.empty() || !(std::abs(Dot(normal, normal) - 1) <= 32 * std::numeric_limits<double>::epsilon()))
					throw std::invalid_argument("A nonempty partition and unit plane normal are required");

				// Cache the bracket as well as the four distances per cell.
				m_levels.reserve(region.m_cells.size());
				for (auto const& cell : region.m_cells)
				{
					// The extrema of a linear function occur at vertices.
					auto& levels = m_levels.emplace_back();
					for (int i = 0; i != 4; ++i)
					{
						// Shared vertices use identical projections.
						auto level = levels[i] = Dot(normal, cell.m_points[i]);
						m_lo = std::min(m_lo, level);
						m_hi = std::max(m_hi, level);
					}
				}
			}

			// Integrate a single cut through all cells.
			Fill At(double height, std::vector<Triangle>* surface) const
			{
				// No free surface exists at either extreme.
				if (surface)
					surface->clear();

				// Return the exact cached capacity for a full tank.
				auto result = Fill{.m_height = height};
				if (height >= m_hi)
					static_cast<Measure&>(result) = m_region.m_full;
				else if (height > m_lo)
				{
					// Each shared plane face belongs to the cell strictly below it.
					for (size_t i = 0; i != m_levels.size(); ++i)
						Clip(m_region.m_cells[i], m_levels[i], height, result, surface);
				}
				return result;
			}

			// Partition a clipped cell into one tetrahedron or a triangular prism of three tetrahedra.
			void Clip(Cell const& cell, std::array<double, 4> const& levels, double height, Measure& sum, std::vector<Triangle>* surface) const
			{
				// Partition indices with strictly submerged vertices first.
				int idx[4], wet = 0, dry = 4;
				for (int i = 0; i != 4; ++i)
					idx[levels[i] < height ? wet++ : --dry] = i;

				// Whole cells need no intersections.
				if (wet == 0)
					return;
				if (wet == 4)
					return sum.Add(cell.m_full);

				// Always interpolate from wet to dry so adjacent cells share exact edge crossings.
				auto const& p = cell.m_points;
				auto cut = [&](int i, int j)
				{
					// Preserve points exactly on the plane.
					auto a = idx[i], b = idx[j];
					return levels[b] == height ? p[b] : p[a] + (p[b]-p[a]) * ((height-levels[a]) / (levels[b]-levels[a]));
				};
				auto emit = [&](Point a, Point b, Point c)
				{
					// Skip zero-area triangles where multiple crossings coincide.
					if (!surface)
						return;

					// Winding does not depend on the input tetrahedron order.
					auto sign = Dot(m_normal, Cross(b-a, c-a));
					if (sign != 0)
						surface->push_back(sign > 0 ? Triangle{a,b,c} : Triangle{a,c,b});
				};
				auto prism = [&](Point a, Point b, Point c, Point d, Point e, Point f)
				{
					// Corresponding triangles abc and def need not be parallel. All three contributions are positive.
					sum.Add(Integrate({a,b,c,f}));
					sum.Add(Integrate({a,b,e,f}));
					sum.Add(Integrate({a,d,e,f}));
				};
				auto a = p[idx[0]], b = p[idx[1]], c = p[idx[2]];
				if (wet == 1)
				{
					// One submerged apex and a triangular cut.
					auto u = cut(0,1), v = cut(0,2), w = cut(0,3);
					sum.Add(Integrate({a,u,v,w}));
					emit(u,v,w);
				}
				else if (wet == 2)
				{
					// The two submerged vertices each have two crossings; their connecting strip is the cut.
					auto u = cut(0,2), v = cut(0,3), w = cut(1,2), x = cut(1,3);
					prism(a,u,v,b,w,x);
					emit(u,v,x);
					emit(u,x,w);
				}
				else
				{
					// Integrate the remainder directly rather than subtracting nearly equal moments.
					auto u = cut(0,3), v = cut(1,3), w = cut(2,3);
					prism(a,b,c,u,v,w);
					emit(u,v,w);
				}
			}
		};
	};
}
