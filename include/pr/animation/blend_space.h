#pragma once
#include "pr/animation/forward.h"

namespace pr::animation
{
	// Piecewise-linear interpolation over a convex set of distinct finite model-space samples. Outside queries use the nearest boundary.
	// A point, line or planar set is valid: queries project onto its affine span. Geometry predicates use double precision for float input positions.
	class BlendSpace
	{
	public:
		// At most four samples contribute to one interpolated point.
		struct Weights
		{
			std::array<int, 4> indices = {};
			v4 values = v4(1, 0, 0, 0);
			v4 point = v4::Origin();
		};

		// Triangulate the convex sample domain, retaining interior samples as interpolation vertices.
		explicit BlendSpace(std::vector<v4> const& points)
		{
			// Reject ambiguous or non-finite authoring input at the construction boundary.
			if (points.empty())
				throw std::invalid_argument("A blend space needs at least one sample");
			for (auto point : points)
				m_points.push_back(static_cast<Point>(point));
			for (size_t i = 0; i != m_points.size(); ++i)
			{
				// Duplicate positions cannot select two different authored values.
				if (!IsFinite(m_points[i]) || m_points[i].w != 1)
					throw std::invalid_argument("Blend-space positions must be finite points");
				for (size_t j = 0; j != i; ++j)
				{
					// Exact duplicate coordinates are invalid regardless of parameter values.
					if (All(m_points[i] == m_points[j]))
						throw std::invalid_argument("Blend-space sample positions must be distinct");
				}
			}

			// Select an initial simplex of the set's affine dimension, using the widest available directions.
			auto seed = Cell{};
			for (int dimension = 1; dimension != 4; ++dimension)
			{
				// A measure relative to the set's extent distinguishes rounding noise from another usable direction.
				auto best = 0.0;
				auto index = -1;
				for (int i = 0, count = static_cast<int>(m_points.size()); i != count; ++i)
				{
					// Existing seed vertices have zero measure.
					seed[dimension] = i;
					auto measure = Measure(seed, dimension);
					if (measure > best)
					{
						// Retain the most independent next vertex.
						best = measure;
						index = i;
					}
				}
				if (dimension == 1)
					m_extent = best;
				if (best <= std::pow(m_extent, dimension) * Sqr(Roundoff))
					break;
				seed[dimension] = index;
				m_dimension = dimension;
			}
			m_cells.push_back(seed);

			// Split containing cells, or extend the hull through visible boundary faces, for every remaining vertex.
			for (int index = 0, count = static_cast<int>(m_points.size()); index != count; ++index)
			{
				// Seed vertices are already represented.
				if (std::find(seed.begin(), seed.begin() + m_dimension + 1, index) != seed.begin() + m_dimension + 1)
					continue;
				auto next = std::vector<Cell>{};
				auto contained = false;
				for (auto const& cell : m_cells)
				{
					// A point on a shared face splits all incident cells, avoiding overlapping or disconnected interpolation regions.
					auto coordinates = Coordinates(cell, m_points[index], m_dimension);
					if (!Contains(coordinates))
					{
						// Untouched cells retain their original interpolation.
						next.push_back(cell);
						continue;
					}
					contained = true;
					for (int k = 0; k != m_dimension + 1; ++k)
					{
						// Only a zero coordinate makes a child degenerate. A global volume threshold would discard closely spaced, valid samples.
						if (std::abs(coordinates[k]) <= Roundoff)
							continue;
						auto split = cell;
						split[k] = index;
						next.push_back(split);
					}
				}
				if (!contained)
				{
					// Each visible hull face contributes one non-overlapping simplex to the expanded convex domain.
					for (auto const& face : Boundary())
					{
						// The omitted vertex's negative coordinate identifies the outward side of this face.
						if (Coordinates(face.cell, m_points[index], m_dimension)[face.omitted] >= -Roundoff)
							continue;
						auto expanded = face.cell;
						expanded[face.omitted] = index;
						next.push_back(expanded);
					}
				}
				m_cells = std::move(next);
			}
			m_boundary = Boundary();
		}

		// Return continuous convex interpolation weights without moving the caller's actual contact.
		Weights Evaluate(v4 query) const
		{
			// A single authored pose defines a constant field.
			auto point = static_cast<Point>(query);
			if (m_dimension == 0)
				return Weights{ .point = static_cast<v4>(m_points.front()) };
			for (auto const& cell : m_cells)
			{
				// Interior queries use their containing simplex, including projections onto a line or plane.
				auto weights = Coordinates(cell, point, m_dimension);
				if (!Contains(weights))
					continue;
				for (int k = 0; k != 4; ++k)
					weights[k] = std::max(weights[k], 0.0);
				weights /= weights.x + weights.y + weights.z + weights.w;
				return Result(cell, weights);
			}

			// Outside the convex domain, interpolate on the nearest boundary face rather than extrapolating body controls.
			auto best = std::numeric_limits<double>::max();
			auto result = Weights{};
			for (auto const& face : m_boundary)
			{
				// Test the face interior and its edges. Double precision avoids overflow/underflow throughout the finite float position domain.
				auto indices = Cell{};
				auto n = 0;
				for (int k = 0; k != m_dimension + 1; ++k)
				{
					// Keep only this boundary face's vertices.
					if (k != face.omitted)
						indices[n++] = face.cell[k];
				}
				auto consider = [&](Point weights)
				{
					// Keep the nearest convex candidate; shared-edge ties interpolate the same vertices.
					auto projected = Point::Zero();
					for (int k = 0; k != n; ++k)
						projected += m_points[indices[k]] * weights[k];
					auto distance = LengthSq(point - projected);
					if (distance < best)
					{
						// The actual query remains unchanged; only the parameter lookup uses this point.
						best = distance;
						result = Result(indices, weights);
					}
				};
				consider(Point(1, 0, 0, 0));
				if (n == 3)
				{
					// A triangle's affine coordinates give its perpendicular projection; use it only when inside the face.
					auto weights = Coordinates(indices, point, 2);
					if (Contains(weights))
					{
						// Clamp rounding noise so boundary controls remain convex.
						for (int k = 0; k != 4; ++k)
							weights[k] = std::max(weights[k], 0.0);
						consider(weights / (weights.x + weights.y + weights.z));
					}
				}
				for (int k = 0, count = n == 3 ? 3 : n - 1; k != count; ++k)
				{
					// Clamped edge projections include endpoints, covering every closest point outside a face interior.
					auto next = (k + 1) % n;
					auto edge = m_points[indices[next]] - m_points[indices[k]];
					auto t = Clamp(Dot(point - m_points[indices[k]], edge) / LengthSq(edge), 0.0, 1.0);
					auto weights = Point::Zero();
					weights[k] = 1 - t;
					weights[next] = t;
					consider(weights);
				}
			}
			return result;
		}

	private:
		using Cell = std::array<int, 4>;
		using Point = math::Vec4<double>;
		// A boundary face and the simplex vertex on its inward side.
		struct Face
		{
			Cell cell;
			int omitted;
		};
		static constexpr double Roundoff = 32 * std::numeric_limits<double>::epsilon();
		std::vector<Point> m_points;
		std::vector<Cell> m_cells;
		std::vector<Face> m_boundary;
		int m_dimension = 0;
		double m_extent = 0;

		// Return squared length, area or volume for numerical degeneracy checks.
		double Measure(Cell const& cell, int dimension) const
		{
			// Each additional direction must add an independent dimension.
			auto a = m_points[cell[1]] - m_points[cell[0]];
			if (dimension == 1)
				return LengthSq(a);
			auto normal = Cross(a, m_points[cell[2]] - m_points[cell[0]]);
			if (dimension == 2)
				return LengthSq(normal);
			return Sqr(Dot(normal, m_points[cell[3]] - m_points[cell[0]]));
		}

		// Return affine coordinates, projecting onto the simplex's span for dimensions below three.
		Point Coordinates(Cell const& cell, Point point, int dimension) const
		{
			// The first vertex is the origin of the simplex basis.
			auto a = m_points[cell[1]] - m_points[cell[0]];
			auto p = point - m_points[cell[0]];
			auto result = Point{};
			switch (dimension)
			{
				case 0: { return Point(1, 0, 0, 0); }
				case 1:
				{
					// Project onto the line.
					result.y = Dot(p, a) / LengthSq(a);
					break;
				}
				case 2:
				{
					// Cross products avoid subtracting nearly equal squared dot products.
					auto b = m_points[cell[2]] - m_points[cell[0]];
					auto normal = Cross(a, b);
					result.y = Dot(Cross(p, b), normal) / LengthSq(normal);
					result.z = Dot(Cross(a, p), normal) / LengthSq(normal);
					break;
				}
				case 3:
				{
					// Solve the three-dimensional basis using signed volumes.
					auto b = m_points[cell[2]] - m_points[cell[0]];
					auto c = m_points[cell[3]] - m_points[cell[0]];
					auto volume = Dot(a, Cross(b, c));
					result.y = Dot(p, Cross(b, c)) / volume;
					result.z = Dot(a, Cross(p, c)) / volume;
					result.w = Dot(a, Cross(b, p)) / volume;
					break;
				}
				default: { throw std::logic_error("Invalid blend-space dimension"); }
			}
			result.x = 1 - result.y - result.z - result.w;
			return result;
		}

		// Test simplex membership with a tolerance for double arithmetic only.
		bool Contains(Point weights) const
		{
			// Unused coordinates are zero.
			return weights.x >= -Roundoff && weights.y >= -Roundoff && weights.z >= -Roundoff && weights.w >= -Roundoff;
		}

		// Return faces belonging to only one cell.
		std::vector<Face> Boundary() const
		{
			// Sorted vertex identities distinguish boundary faces from shared internal faces.
			auto counts = std::map<Cell, std::pair<Face, int>>{};
			for (auto const& cell : m_cells)
			{
				// A simplex has one face opposite each vertex.
				for (int omitted = 0; omitted != m_dimension + 1; ++omitted)
				{
					// Pad lower-dimensional face keys consistently.
					auto key = Cell{ -1, -1, -1, -1 };
					auto n = 0;
					for (int k = 0; k != m_dimension + 1; ++k)
					{
						// The omitted vertex is not part of this face.
						if (k != omitted)
							key[n++] = cell[k];
					}
					std::sort(key.begin(), key.end());
					auto& entry = counts[key];
					entry.first = Face{ cell, omitted };
					++entry.second;
				}
			}
			auto faces = std::vector<Face>{};
			for (auto const& [key, entry] : counts)
			{
				// Internal faces appear twice and do not bound the domain.
				if (entry.second == 1)
					faces.push_back(entry.first);
			}
			return faces;
		}

		// Package interpolation coordinates and their projected model-space position.
		Weights Result(Cell const& indices, Point weights) const
		{
			// Translation is reconstructed from convex coordinates, so the point has w=1.
			auto point = Point::Zero();
			for (int k = 0; k != 4; ++k)
				point += m_points[indices[k]] * weights[k];
			return Weights{ indices, static_cast<v4>(weights), static_cast<v4>(point) };
		}
	};
}
