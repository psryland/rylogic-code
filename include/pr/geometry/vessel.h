// Open, symmetric, flat-bottomed vessels in local metres.
#pragma once
#include <format>
#include <span>
#include "pr/geometry/reservoir.h"

namespace pr::geometry
{
	// Outer half-width along X at a longitudinal Y station.
	struct VesselRib
	{
		double m_position;
		double m_half_width;
	};

	// Vertical sides, straight spans and finite ends. The outside floor is at Z=0.
	class Vessel
	{
	public:
		using Point = Reservoir::Point;
		using Quad = std::array<Point, 4>;
		using Prism = std::array<Point, 8>;

		// Compile increasing ribs with perpendicular wall and floor thickness. Reject offsets that lose a span.
		Vessel(std::span<VesselRib const> ribs, double height, double thickness, bool include_water = true)
		{
			// The exported collision vertices must still distinguish the floor, cavity and rim in single precision.
			if (ribs.size() < 2 || !std::isfinite(float(height)) || !(float(height) > float(thickness) && float(thickness/2) > 0 && float(thickness/2) < float(thickness)))
				throw std::invalid_argument("A vessel needs two or more ribs and finite height greater than positive thickness");

			// Build only the right half. Normals point into the material, including the two end planes.
			auto outer = std::vector<Point>{};
			auto normals = std::vector<Point>{{0,1,0}};
			for (auto const& rib : ribs)
			{
				// Reject an unrepresentable or reversed outer span before computing its normal.
				auto p = Point{rib.m_half_width, rib.m_position, 0};
				if (!std::isfinite(float(p.y)) || !std::isfinite(float(p.x)) || !(float(p.x) > 0) || (!outer.empty() && float(p.y) <= float(outer.back().y)))
					throw std::invalid_argument(std::format("Rib {} needs increasing finite position and positive finite half-width", outer.size()));

				// Unit normals make offset distances independent of the side slope.
				if (!outer.empty())
				{
					// Each straight span owns one plane.
					auto d = p - outer.back();
					normals.push_back(Point{-d.y,d.x,0} / std::hypot(d.x,d.y));
				}
				outer.push_back(p);
			}
			normals.push_back({0,-1,0});

			// The intersection travels along the angle bisector. Its projection onto either neighbour is exactly the requested thickness.
			auto inner = outer, mask = outer;
			for (size_t i = 0; i != ribs.size(); ++i)
			{
				// Half-offset stations follow the same mitres so the mask is nested even at concave corners.
				auto bisector = normals[i] + normals[i+1];
				auto offset = bisector * (2 * thickness / Dot(bisector,bisector));
				inner[i] += offset;
				mask[i] += offset * 0.5;
				if (!(float(inner[i].x) > 0) || !std::isfinite(float(inner[i].y)) || (i && float(inner[i].y) <= float(inner[i-1].y)))
					throw std::invalid_argument(std::format("Wall offset collapses or crosses at rib {}", i));
			}
			CheckNested(outer, mask);
			CheckNested(mask, inner);

			// Each span has a full-width floor below the side strips and a separate cavity above it.
			for (size_t i = 1; i != ribs.size(); ++i)
			{
				// Keep the transverse edges identical on both sides of every join.
				auto floor = Extrude(Span(outer[i-1],outer[i]), 0, thickness);
				auto base = Span(inner[i-1],inner[i]);
				for (auto& p : base)
					p.z = thickness;

				// The exposed floor and the joinable strips need only the bottom of the cavity.
				AddWall(floor);
				m_faces.push_back({floor[3],floor[2],floor[1],floor[0]});
				m_faces.push_back(base);
				AddStrip(floor[1],floor[2],base[1],base[2],height);
				AddStrip(floor[3],floor[0],base[3],base[0],height);

				// Validate the same offsets in previews, but partition only the finished shape.
				if (include_water)
				{
					// Use the same left-bottom to right-top diagonal on every transverse face.
					m_masks.push_back(Extrude(Span(mask[i-1],mask[i]), thickness/2, height));
					auto cavity = Extrude(base, thickness, height);
					AddTriangle(cavity, 0,1,2);
					AddTriangle(cavity, 0,3,2);
				}
			}

			// End strips share their sloping mitres with the first and last side strips. No physical lid closes the mouth.
			inner.front().z = inner.back().z = thickness;
			AddStrip(Mirror(outer.front()),outer.front(),Mirror(inner.front()),inner.front(),height);
			AddStrip(outer.back(),Mirror(outer.back()),inner.back(),Mirror(inner.back()),height);
		}

		// Non-overlapping material volume in cubic metres.
		double MaterialVolume() const
		{
			// Sum the actual prisms, not a subtraction of large envelope volumes.
			return m_material_volume;
		}

		// Interior including its virtual closure at the rim.
		Reservoir const& Cavity() const
		{
			// A wall-only preview has no partition to query.
			if (m_masks.empty())
				throw std::logic_error("Vessel compiled without water geometry");

			return m_cavity;
		}

		// Convex material prisms, counter-clockwise bottom followed by corresponding top vertices.
		std::span<Prism const> Walls() const
		{
			// Each piece can be supplied separately to a convex collision builder.
			return m_walls;
		}

		// Exposed quads wound out of the material.
		std::span<Quad const> Faces() const
		{
			// No partition interfaces or virtual faces are drawn.
			return m_faces;
		}

		// Half-thickness water exclusions, with the same ordering as Walls.
		std::span<Prism const> Masks() const
		{
			// Never take a convex hull across a concavity.
			return m_masks;
		}

	private:
		double m_material_volume = 0;
		Reservoir m_cavity;
		std::vector<Prism> m_walls, m_masks;
		std::vector<Quad> m_faces;

		// Check nesting after rounding to the exported precision.
		static void CheckNested(std::span<Point const> outside, std::span<Point const> inside)
		{
			// A linear width difference reaches its minimum at a breakpoint of one of the two polylines.
			if (!(float(inside.front().y) > float(outside.front().y) && float(inside.back().y) < float(outside.back().y)))
				throw std::invalid_argument("End wall offset collapses at single precision");

			// Walk both lists in order and compare each breakpoint in the common interval.
			size_t i = 1, j = 1;
			auto width = [](Point a, Point b, double y)
			{
				// Interpolate the rounded endpoints in double precision.
				auto t = (y - float(a.y)) / (double(float(b.y)) - float(a.y));
				return std::lerp(double(float(a.x)), double(float(b.x)), t);
			};
			while (j != inside.size())
			{
				// Test both ends of every nonempty overlap.
				auto lo = std::max(float(outside[i-1].y), float(inside[j-1].y));
				auto hi = std::min(float(outside[i].y), float(inside[j].y));
				for (auto y : {lo,hi})
				{
					// Strict separation prevents masks touching the exterior or missing inner vertices.
					if (lo <= hi && !(width(outside[i-1],outside[i],y) > width(inside[j-1],inside[j],y)))
						throw std::invalid_argument(std::format("Wall or mask offset crosses near ribs {} and {}", i, j));
				}
				if (float(outside[i].y) <= hi)
					++i;
				if (float(inside[j].y) <= hi)
					++j;
			}
		}

		// Opposite station across the longitudinal centre line.
		static Point Mirror(Point p)
		{
			// Only width changes sign.
			return {-p.x,p.y,p.z};
		}

		// Symmetric footprint between successive stations.
		static Quad Span(Point a, Point b)
		{
			// Start at the near left corner.
			return {Mirror(a),a,b,Mirror(b)};
		}

		// Raise the footprint between two elevations.
		static Prism Extrude(Quad base, double bottom, double top)
		{
			// Keep the vertex correspondence on each vertical edge.
			auto prism = Prism{};
			for (int i = 0; i != 4; ++i)
			{
				// Input elevations need not match the new base.
				prism[i] = Point{base[i].xy,bottom};
				prism[i+4] = Point{base[i].xy,top};
			}
			return prism;
		}

		// Split a vertical triangular column into three tetrahedra.
		void AddTriangle(Prism const& p, int a, int b, int c)
		{
			// The ordering chooses each shared diagonal consistently.
			m_cavity.Add({p[a],p[b],p[c],p[c+4]});
			m_cavity.Add({p[a],p[b],p[b+4],p[c+4]});
			m_cavity.Add({p[a],p[a+4],p[b+4],p[c+4]});
		}

		// Admit only strictly convex collision parts and accumulate their exact material volume.
		void AddWall(Prism const& p)
		{
			// Check every corner in the same precision as the consumer.
			for (int i = 0; i != 4; ++i)
			{
				// A folded or collapsed mitre cannot be represented by a convex hull.
				auto a = Point{math::Vec3<float>(p[i])};
				auto b = Point{math::Vec3<float>(p[(i+1)%4])};
				auto c = Point{math::Vec3<float>(p[(i+2)%4])};
				if (!(Cross(b-a,c-a).z > 0))
					throw std::invalid_argument(std::format("Collapsed or inverted wall cell {}", m_walls.size()));
			}
			m_material_volume += 0.5 * Cross(p[2]-p[0],p[3]-p[1]).z * (p[4].z-p[0].z);
			m_walls.push_back(p);
		}

		// Connect one outer edge and its inner parallel, both ordered along the outer boundary.
		void AddStrip(Point a, Point b, Point u, Point v, double height)
		{
			// The exterior runs to Z=0; the inner face stops on top of the floor.
			auto p = Extrude({a,b,v,u}, u.z, height);
			AddWall(p);
			m_faces.push_back({a,b,p[5],p[4]});
			m_faces.push_back({p[2],p[3],p[7],p[6]});
			m_faces.push_back({p[4],p[5],p[6],p[7]});
		}
	};
}
