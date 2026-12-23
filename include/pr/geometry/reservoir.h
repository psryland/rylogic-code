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
				auto residual = projection.Cut<false>(mid).m_volume - volume;
				auto converged = std::abs(residual) <= volume_tol || hi - lo <= height_tol;
				if (converged || mid == lo || mid == hi)
				{
					// Report numerical exhaustion separately from success.
					auto result = surface ? projection.At(mid, surface) : projection.Cut<true>(mid);
					result.m_residual = result.m_volume - volume;
					result.m_converged = std::abs(result.m_residual) <= volume_tol || hi - lo <= height_tol;
					if (result.m_converged || mid == lo || mid == hi)
						return result;

					// At round-off scale the final integral decides which bracket to keep.
					residual = result.m_residual;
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
			// Sorted heights and their original vertex indices for a single projected cell.
			struct Slice
			{
				double z[4];
				int idx[4];
				double volume;
			};

			// Queries are synchronous and never call out. Reuse the largest partition seen on this thread across independent readers.
			inline static thread_local std::vector<Slice> m_levels;

			// Project each vertex just once during inversion.
			Projection(Reservoir const& region, Point normal)
				:m_region(region)
				,m_normal(normal)
			{
				// Require a unit direction so the height tolerance is a distance.
				if (region.m_cells.empty() || !(std::abs(Dot(normal, normal) - 1) <= 32 * std::numeric_limits<double>::epsilon()))
					throw std::invalid_argument("A nonempty partition and unit plane normal are required");

				// Cache the bracket as well as the four distances per cell.
				m_levels.resize(region.m_cells.size());
				auto slice = m_levels.data();
				auto cells = region.m_cells.data();
				for (size_t n = 0, count = region.m_cells.size(); n != count; ++n, ++slice)
				{
					// Insertion sort four projections once, keeping the matching points for the final moment.
					auto points = cells[n].m_points.data();
					slice->volume = cells[n].m_full.m_volume;
					for (int i = 0; i != 4; ++i)
					{
						// Shared vertices use identical projections.
						auto const level = normal.x * points[i].x + normal.y * points[i].y + normal.z * points[i].z;
						auto j = i;
						while (j && slice->z[j-1] > level)
						{
							// Shift only higher vertices so ties retain their input order.
							slice->z[j] = slice->z[j-1];
							slice->idx[j] = slice->idx[j-1];
							--j;
						}
						slice->z[j] = level;
						slice->idx[j] = i;
					}
					if (slice->z[0] < m_lo)
						m_lo = slice->z[0];

					if (slice->z[3] > m_hi)
						m_hi = slice->z[3];
				}
			}

			// Integrate in vertex coordinates without constructing cut points. Only the final level needs the moment.
			template <bool Moment> Fill Cut(double h) const
			{
				// A cut edge contributes the fraction from its submerged endpoint to the plane. Only strictly crossing edges are divided.
				auto result = Fill{.m_height = h};
				auto cells = m_region.m_cells.data();
				auto s = m_levels.data();
				for (auto end = s + m_levels.size(); s != end; ++s, ++cells)
				{
					// Whole cells use the original integral.
					auto z = s->z;
					if (h <= z[0])
						continue;

					// Weights sum to four times the wet fraction: each tetrahedron contributes its four vertices times its fraction.
					double w0, w1, w2, w3, fraction;
					if (h >= z[3])
					{
						// No cut is needed above the highest vertex.
						if constexpr (Moment)
							result.Add(cells->m_full);
						else
							result.m_volume += s->volume;

						continue;
					}
					else if (h <= z[1])
					{
						// A single submerged apex scales the three edges independently.
						auto t = h - z[0];
						auto a = t/(z[1]-z[0]), b = t/(z[2]-z[0]), c = t/(z[3]-z[0]);
						fraction = a*b*c;
						if constexpr (Moment)
						{
							// The three edge cuts share the submerged apex.
							w0 = fraction*(4-a-b-c);
							w1 = fraction*a;
							w2 = fraction*b;
							w3 = fraction*c;
						}
					}
					else if (h >= z[2])
					{
						// Only the top corner is dry.
						auto a = (h-z[0])/(z[3]-z[0]), b = (h-z[1])/(z[3]-z[1]), c = (h-z[2])/(z[3]-z[2]);
						auto second = b*(1-c), third = a*(1-b)*(1-c);
						fraction = c + second + third;
						if constexpr (Moment)
						{
							// Split the wet prism directly to avoid subtracting nearly equal moments for shallow fills.
							w0 = fraction + third*(1-a);
							w1 = c + second + (second+third)*(1-b);
							w2 = c + fraction*(1-c);
							w3 = fraction*c + (second+third)*b + third*a;
						}
					}
					else
					{
						// Two wet corners form a prism. These are the three tetrahedral fractions in Clip's prism split.
						auto a = (h-z[0])/(z[2]-z[0]), b = (h-z[0])/(z[3]-z[0]);
						auto c = (h-z[1])/(z[2]-z[1]), d = (h-z[1])/(z[3]-z[1]);
						auto first = a*b*(1-d), second = a*(1-c)*d, third = c*d;
						fraction = first + second + third;
						if constexpr (Moment)
						{
							// Each crossing contributes to both ends of its edge in proportion to the interpolation distance.
							w0 = fraction + (first+second)*(1-a) + first*(1-b);
							w1 = third + (second+third)*(1-c) + fraction*(1-d);
							w2 = (first+second)*a + (second+third)*c;
							w3 = first*b + fraction*d;
						}
					}
					result.m_volume += s->volume * fraction;
					if constexpr (Moment)
					{
						// Transform the first moment back to local metres only once per cut cell.
						auto p = cells->m_points.data();
						auto const& a = p[s->idx[0]];
						auto const& b = p[s->idx[1]];
						auto const& c = p[s->idx[2]];
						auto const& d = p[s->idx[3]];
						auto scale = s->volume / 4;
						result.m_moment.x += scale*(w0*a.x + w1*b.x + w2*c.x + w3*d.x);
						result.m_moment.y += scale*(w0*a.y + w1*b.y + w2*c.y + w3*d.y);
						result.m_moment.z += scale*(w0*a.z + w1*b.z + w2*c.z + w3*d.z);
					}
				}
				return result;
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
					auto cells = m_region.m_cells.data();
					auto slices = m_levels.data();
					for (size_t i = 0, count = m_levels.size(); i != count; ++i)
					{
						// Keep surface winding and the shared-face convention independent of the order used in the search.
						auto const& s = slices[i];
						if (height <= s.z[0])
							continue;

						if (height > s.z[3])
						{
							// Whole cells retain their original moments.
							result.Add(cells[i].m_full);
							continue;
						}
						double levels[4];
						for (int j = 0; j != 4; ++j)
							levels[s.idx[j]] = s.z[j];

						Clip(cells[i], levels, height, result, surface);
					}
				}
				return result;
			}

			// Partition a clipped cell into one tetrahedron or a triangular prism of three tetrahedra.
			void Clip(Cell const& cell, double const* levels, double height, Measure& sum, std::vector<Triangle>* surface) const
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
				auto p = cell.m_points.data();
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
