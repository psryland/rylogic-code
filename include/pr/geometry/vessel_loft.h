// Open vessels with matched section landmarks, in local metres.
#pragma once
#include <span>
#include "pr/geometry/reservoir.h"

namespace pr::geometry
{
	// Loft symmetric sections in increasing Y. Each right half runs from the keel (X=0) to the rim, with nondecreasing X and Z.
	// Supply the same landmarks in every section. A zero-width end defines a vertical stem from keel to rim.
	class VesselLoft
	{
	public:
		using Point = Reservoir::Point;
		using Triangle = Reservoir::Triangle;
		using Cell = Reservoir::Tetrahedron;
		using Section = std::vector<Point>;
		using Solid = std::vector<Point>;

		// Return the solid shell and open skin. Water geometry is optional for interactive previews.
		VesselLoft(std::vector<Section> const& sections, double thickness, bool include_water = true)
		{
			// Each transverse fan starts at the centre of the mouth. Only the remaining vertices touch the timber along the sides.
			if (sections.size() < 2 || sections.front().size() < 2 || !(thickness > 0 && std::isfinite(thickness)))
				throw std::invalid_argument("Expected at least two sections, keel and rim landmarks and positive thickness");

			auto outer = sections;
			for (size_t i = 0; i != outer.size(); ++i)
			{
				// Keep the sections in parallel transverse planes even when the keel rises.
				auto& ring = outer[i];
				if (ring.size() != sections.front().size() || ring.front().x != 0 || (i && !(ring.front().y > outer[i-1].front().y)))
					throw std::invalid_argument("Unmatched, off-centre or reversed sections");

				// The two halves share this centre vertex and the keel.
				ring.insert(ring.begin(), Point{0,ring.back().y,ring.back().z});
				if (ring.back().x != 0 || (i != 0 && i+1 != outer.size()))
					CheckSection(ring);
			}

			// Stop the hollow loft before the two offset sides meet. The solid stem shares its base with the end wall.
			for (auto i : {size_t(0),outer.size()-1})
			{
				// Start the end wall where there is room for both sides and a central opening.
				auto const& next = outer[i == 0 ? 1 : i-1];
				if (outer[i].back().x < 2 * thickness && next.back().x > 2 * thickness && !Coincident(outer[i],next,thickness))
					Stem(outer[i],next,thickness,i == 0 ? -1 : +1);
				else if (outer[i].back().x == 0)
					throw std::invalid_argument("Widen the section beside the tip");
			}

			// A supporting plane contains each outside strip on its dry side, even if its two triangles are not coplanar.
			// Keeping the inner ring behind every incident plane by at least the stock thickness allows extra timber at a twist.
			auto inner = outer;
			for (size_t i = 0; i != outer.size(); ++i)
			{
				// End walls move inward along the keel. The rim follows the local slope of the mouth.
				auto& ring = inner[i];
				if (i == 0 || i+1 == outer.size())
				{
					// The end must not pass the next section.
					auto delta = outer[i == 0 ? 1 : i-1][0] - ring[0];
					auto t = thickness / std::abs(delta.y);
					if (!(t < 1))
						throw std::invalid_argument("End wall reaches the next section");

					ring[0] += delta * t;
				}
				if (i && !(ring[0].y > inner[i-1][0].y))
					throw std::invalid_argument("End walls meet");

				// The keel moves vertically, the rim horizontally. Twisted panels use the transverse angle bisector between them.
				auto planes = std::vector<Plane>{};
				if (i)
					AddPlanes(planes, outer[i-1], outer[i]);
				if (i+1 != outer.size())
					AddPlanes(planes, outer[i], outer[i+1]);

				auto square_corner = ring.size() == 4 && std::ranges::all_of(planes,[](Plane const& plane)
				{
					// Only independent floor and side constraints can be solved separately.
					return plane.m_normal.x == 0 || plane.m_normal.z == 0;
				});
				if ((i == 0 || i+1 == outer.size()) && !square_corner && outer[i].back().x < outer[i == 0 ? 1 : i-1].back().x)
				{
					// At a stem, independent mitres can cross on a narrow section. Shrink all landmarks towards
					// the centre of the mouth by the same fraction, preserving their order and the open lip.
					auto scale = 1.0;
					for (auto const& plane : planes)
					{
						// Each supporting plane limits the farthest landmark along its outward normal.
						auto clearance = Dot(ring[0]-plane.m_point,plane.m_normal) - thickness;
						if (!(clearance > 0))
							throw std::invalid_argument("Stem closes the opening");

						for (size_t j = 1; j != ring.size(); ++j)
						{
							// The section lies in a transverse plane at the inner end of the stock.
							auto extent = Dot(outer[i][0]-outer[i][j],plane.m_normal);
							if (extent > clearance)
								scale = std::min(scale,clearance / extent);
						}
					}
					for (size_t j = 1; j != ring.size(); ++j)
						ring[j] = ring[0] + (outer[i][j]-outer[i][0])*scale;

					CheckSection(ring);
					continue;
				}
				for (size_t j = ring.size()-1; j != 0; --j)
				{
					// All constraints on the travel along this ray are linear.
					auto p = outer[i][j];
					p.y = ring[0].y;
					auto direction = Point{0,0,1};
					if (j+1 == ring.size())
					{
						// No timber covers the opening.
						p.z = ring[0].z;
						direction = Point{-1,0,0};
					}
					else if (j != 1 && square_corner)
					{
						// A vertical side shares the rim's setback. Solve the floor height independently so a taper
						// in plan does not raise the edges of a level cargo floor.
						p.x = ring[j+1].x;
					}
					else if (j != 1)
					{
						// Equal normal travel gives an exact mitre for straight, untwisted stock.
						direction = Inward(outer[i][j]-outer[i][j-1]) + Inward(outer[i][j+1]-outer[i][j]);
					}
					auto travel = 0.0;
					for (auto const& plane : planes)
					{
						// A remote constraint parallel to the ray must already be satisfied.
						auto gap = thickness - Dot(p-plane.m_point, plane.m_normal);
						if (gap <= 0)
							continue;

						// The rim already solved this same horizontal constraint at the same station.
						if (square_corner && j == 2 && plane.m_normal.z == 0)
							continue;

						auto speed = Dot(direction, plane.m_normal);
						if (!(speed > 0))
							throw std::invalid_argument("Wall offset closes the opening");

						travel = std::max(travel, gap / speed);
					}
					ring[j] = p + direction * travel;
				}
				CheckSection(ring);
			}

			// With level, vertical-sided stock a horizontal cut avoids a twisted internal mitre after float conversion.
			auto level = [&outer](Section const& ring)
			{
				// Both boundaries must be exact extrusions, not just close to level.
				return ring.size() == 4 && ring[1].z == outer.front()[1].z && ring[2].z == ring[1].z && ring[2].x == ring[3].x && ring[3].z == outer.front()[3].z;
			};
			auto extruded = std::ranges::all_of(outer,level);

			// Across a span, the same diagonal joins the earlier lower landmark to the later upper one on every layer.
			for (size_t i = 1; i != outer.size(); ++i)
			{
				// Split both halves identically, including at transitions between unlike sections.
				auto const& a = outer[i-1];
				auto const& b = outer[i];
				auto const& u = inner[i-1];
				auto const& v = inner[i];
				for (size_t j = 2; j != a.size(); ++j)
				{
					// Triangle vertices are ordered by station, then landmark; sign identifies the inward winding.
					auto panel = std::vector<Cell>{};
					Wall(panel,{a[j-1],a[j],b[j]}, {u[j-1],u[j],v[j]}, +1,include_water);
					Wall(panel,{a[j-1],b[j-1],b[j]}, {u[j-1],v[j-1],v[j]}, -1,include_water);
					if (!extruded)
						Collision(panel);

					// The mouth is a virtual cap only. Its fan covers the cavity without adding physical faces.
					// Previews split the cavity too so that they reject the same collapsed cells as a full compilation.
					auto cavity = Split({u[0],u[j-1],u[j]},{v[0],v[j-1],v[j]},-1);
					if (include_water)
					{
						for (auto const& cell : cavity)
						{
							// Mirror only once; the centre plane has zero volume.
							m_cavity.Add(cell);
							m_cavity.Add(Mirror(cell));
							Mask({cell.begin(),cell.end()});
						}
					}
				}
				Rim(a.back(),b.back(),u.back(),v.back(),+1);
				if (extruded)
				{
					// Cover the footprint once, then only the side material above the cargo floor.
					Extrude(a[2],b[2],Reflect(b[2]),Reflect(a[2]),a[1].z,u[1].z);
					Extrude(a[2],b[2],v[2],u[2],u[1].z,u[0].z);
					Extrude(Reflect(b[2]),Reflect(a[2]),Reflect(u[2]),Reflect(v[2]),u[1].z,u[0].z);
				}
			}

			// Close the ends with the same fans used for integration. The centre seam is internal, not a collision wall.
			for (auto i : {size_t(0),outer.size()-1})
			{
				// The near and far caps face opposite directions.
				auto const& a = outer[i];
				auto const& u = inner[i];
				auto sign = i == 0 ? -1 : +1;
				auto panel = std::vector<Cell>{};
				for (size_t j = 2; j != a.size(); ++j)
					Wall(panel,{a[0],a[j-1],a[j]}, {u[0],u[j-1],u[j]}, sign,include_water,sections[i].back().y == a[0].y);

				if (extruded)
					Extrude(a[2],Reflect(a[2]),Reflect(u[2]),u[2],u[1].z,u[0].z);
				else
					Collision(panel);

				Rim(a[0],a.back(),u[0],u.back(),-sign);
			}
		}

		// Exposed triangles, wound out of the material.
		std::vector<Triangle> const& Faces() const
		{
			// The opening has no lid.
			return m_faces;
		}

		// Disjoint convex material regions, supplied as point clouds.
		std::vector<Solid> const& Walls() const
		{
			// The partition excludes the entire cargo bay.
			return m_walls;
		}

		// Convex water-only cells, empty for a preview.
		std::vector<Solid> const& Masks() const
		{
			// These cells are never collision geometry.
			return m_masks;
		}

		// Cubic metres of actual stock.
		double MaterialVolume() const
		{
			// Overbuild at twisting corners contributes to mass.
			return m_volume;
		}

		// Communicating interior up to the virtual rim closure.
		Reservoir const& Cavity() const
		{
			// A preview cannot report zero capacity as though it were a finished design.
			if (m_cavity.Full().m_volume == 0)
				throw std::logic_error("Loft compiled without water geometry");

			return m_cavity;
		}

	private:
		// Unit inward normal and a point on the supporting plane.
		struct Plane
		{
			Point m_normal, m_point;
		};
		std::vector<Triangle> m_faces;
		std::vector<Solid> m_walls, m_masks;
		Reservoir m_cavity;
		double m_volume = 0;

		// Return the fraction of the span from the end to the joint where the hollow shell has room for both sides.
		static double JointFraction(Section const& end, Section const& next, double thickness)
		{
			// As the end widens the solid portion shrinks to zero.
			auto width = end.back().x;
			return (2 * thickness - width) / (next.back().x - width);
		}

		// True when the stem joint exports to the same single-precision station as the end.
		static bool Coincident(Section const& end, Section const& next, double thickness)
		{
			// Such a stem has no exported length, so the hollow shell starts at the end instead. This happens when the end
			// width is only rounding error below twice the thickness, for example a width authored in single precision.
			auto y = end[0].y + (next[0].y-end[0].y)*JointFraction(end,next,thickness);
			return float(y) == float(end[0].y);
		}

		// Fill the taper between the authored end and the transverse joint where the hollow shell begins.
		void Stem(Section& ring, Section const& next, double thickness, int sign)
		{
			// A vertical edge can have coincident landmarks but not reversed ones.
			auto end = ring;
			auto width = end.back().x;
			if (width == 0)
			{
				// The lip and keel must still be distinct.
				if (!(end[0].z > end[1].z))
					throw std::invalid_argument("Raise the tip above the keel");

				for (size_t j = 1; j != end.size(); ++j)
				{
					// All intermediate landmarks lie on the vertical edge.
					auto p = end[j];
					if (p.x != 0 || p.y != end[1].y || !std::isfinite(float(p.z)) || (j > 1 && p.z < end[j-1].z))
						throw std::invalid_argument("Expected a vertical stem");
				}
			}

			// Do not move the authored lip or keel.
			auto t = JointFraction(end,next,thickness);
			for (size_t j = 0; j != ring.size(); ++j)
				ring[j] = end[j] + (next[j]-end[j])*t;

			CheckSection(ring);

			// Keep the interpolated profile at the joint. At the stem itself, fan all lower panels into the keel
			// so the two sides share one straight keel-to-rim edge rather than alternating folds along it.
			if (width == 0)
				std::fill(end.begin() + 2, end.end() - 1, end[1]);

			// Sweep each fan triangle from the end to the joint, with the mouth centre last. At zero width
			// the end face disappears and only nonzero edges contribute a second tetrahedron.
			auto cells = std::vector<Cell>{};
			for (size_t j = 2; j != ring.size(); ++j)
			{
				// Match the diagonal of each exposed strip to its material below.
				auto a = end[j-1], b = end[j], c = ring[j-1], d = ring[j];
				if (width > 0)
				{
					// A blunt tip has an exposed transverse face.
					cells.push_back({a,b,end[0],ring[0]});
					Face({a,b,end[0]},-sign);
				}
				if (width > 0 || a.z != b.z)
				{
					// A collapsed edge has neither surface nor volume.
					cells.push_back({a,b,ring[0],d});
					Face({a,b,d},sign);
				}
				cells.push_back({a,c,d,ring[0]});
				Face({a,c,d},-sign);
			}
			Face({end.back(),ring.back(),ring[0]},-sign);
			if (width > 0)
				Face({end.back(),ring[0],end[0]},-sign);

			for (auto& cell : cells)
			{
				// Count both mirrored halves, but never add the solid tip to the water reservoir.
				Orient(cell,sign);
				m_volume += 2 * Volume(cell);
			}
			Collision(cells);
		}

		// Ensure each fan has positive area and no reversed landmarks.
		static void CheckSection(Section const& ring)
		{
			// All landmarks must belong to one finite section.
			for (size_t j = 1; j != ring.size(); ++j)
			{
				// The first edge leads down from the mouth to the keel.
				auto p = ring[j];
				if (!std::isfinite(float(p.x)) || !std::isfinite(float(p.y)) || !std::isfinite(float(p.z)) || p.y != ring[0].y)
					throw std::invalid_argument("Expected a finite transverse section");

				if (j == 1)
					continue;

				// Along the skin, width and height cannot decrease towards the rim.
				auto a = ring[j-1];
				if (p.x < a.x || p.z < a.z || !(Cross(a-ring[0],p-ring[0]).y < 0))
					throw std::invalid_argument("Folded or collapsed section");
			}
		}

		// Transverse normal towards the cavity.
		static Point Inward(Point edge)
		{
			// The right half runs from the keel to the rim.
			return Point{-edge.z,0,edge.x} / std::hypot(edge.x,edge.z);
		}

		// Bound both triangles of each strip by one inward-facing plane.
		static void AddPlanes(std::vector<Plane>& planes, Section const& a, Section const& b)
		{
			// The two supporting endpoints can differ when the panel twists.
			for (size_t j = 2; j != a.size(); ++j)
			{
				// Choose the inward extreme on each section, then account for longitudinal slope.
				auto n = Inward(a[j]-a[j-1] + (b[j]-b[j-1]));
				auto p = Dot(n,a[j]-a[j-1]) > 0 ? a[j] : a[j-1];
				auto q = Dot(n,b[j]-b[j-1]) > 0 ? b[j] : b[j-1];
				n.y = -Dot(n,q-p) / (q.y-p.y);
				planes.push_back({n / std::hypot(1.0,n.y),p});
			}
		}

		// Include both halves of a convex exclusion, without crossing the centre plane.
		void Mask(Solid points)
		{
			// Exclusion hulls do not depend on winding.
			m_masks.push_back(points);
			for (auto& p : points)
				p.x = -p.x;

			m_masks.push_back(std::move(points));
		}

		// Return the matching landmark across the keel.
		static Point Reflect(Point p)
		{
			// Y and Z are shared by both halves.
			return {-p.x,p.y,p.z};
		}

		// Partition level stock at the floor instead of along a sloping internal mitre.
		void Extrude(Point a, Point b, Point c, Point d, double bottom, double top)
		{
			// A straight strip must retain a strictly convex footprint even after conversion.
			auto points = Solid{};
			for (auto z : {bottom,top})
				for (auto p : {a,b,c,d})
					points.push_back({p.x,p.y,z});

			auto turn = [&](size_t i)
			{
				// Opposite signs indicate a fold, zero indicates a collapsed edge.
				auto p = Point{math::Vec3<float>(points[i])};
				auto q = Point{math::Vec3<float>(points[(i+1)%4])};
				auto r = Point{math::Vec3<float>(points[(i+2)%4])};
				return Cross(q-p,r-q).z;
			};
			for (size_t i = 1; i != 4; ++i)
				if (!(turn(i)*turn(0) > 0))
					throw std::invalid_argument("Collapsed collision strip");

			m_walls.push_back(std::move(points));
		}

		// Return the vertices only if every boundary triangle supports the entire union.
		static Solid ConvexUnion(std::span<Cell const> cells)
		{
			// Cancel shared faces by vertex identity, retaining outward winding on the boundary.
			auto points = Solid{};
			auto faces = std::vector<std::array<size_t,3>>{};
			for (auto const& cell : cells)
			{
				// Shared vertices come from the same section, so no proximity welding is needed.
				auto id = std::array<size_t,4>{};
				for (size_t i = 0; i != 4; ++i)
				{
					// The vector comparison operator is component-wise.
					auto p = cell[i];
					auto it = std::ranges::find_if(points,[p](Point q){ return p.x == q.x && p.y == q.y && p.z == q.z; });
					id[i] = size_t(it-points.begin());
					if (it == points.end())
						points.push_back(p);
				}
				for (auto face : {std::array{id[1],id[2],id[3]},std::array{id[0],id[3],id[2]},std::array{id[0],id[1],id[3]},std::array{id[0],id[2],id[1]}})
				{
					// Rotate the smallest index to the front so opposite faces compare directly.
					std::rotate(face.begin(),std::ranges::min_element(face),face.end());
					auto it = std::ranges::find(faces,std::array{face[0],face[2],face[1]});
					if (it == faces.end())
						faces.push_back(face);
					else
						faces.erase(it);
				}
			}

			// Test both the authored and exported coordinates. Allow only roundoff in the double determinant, not a modelling tolerance.
			auto convex = [&faces](Solid const& vertices)
			{
				// A re-entrant edge leaves at least one vertex in front of an exposed face.
				for (auto [i,j,k] : faces)
				{
					// Scale the arithmetic bound by the products in the scalar triple product.
					auto a = vertices[j]-vertices[i];
					auto b = vertices[k]-vertices[i];
					auto n = Cross(a,b);
					for (auto p : vertices)
					{
						// Bound cancellation independently of the choice of local origin.
						auto d = p-vertices[i];
						auto scale = std::abs(d.x)*(std::abs(a.y*b.z)+std::abs(a.z*b.y)) + std::abs(d.y)*(std::abs(a.z*b.x)+std::abs(a.x*b.z)) + std::abs(d.z)*(std::abs(a.x*b.y)+std::abs(a.y*b.x));
						if (Dot(n,d) > 16*std::numeric_limits<double>::epsilon()*scale)
							return false;
					}
				}
				return true;
			};
			auto exported = points;
			for (auto& p : exported)
				p = Point{math::Vec3<float>(p)};

			return convex(points) && convex(exported) ? points : Solid{};
		}

		// Prefer a single continuous floor across the keel, then separate halves, triangles and finally individual cells.
		void Collision(std::vector<Cell>& panel)
		{
			// Keep neighbours together when a twisted strip needs subdivision.
			auto count = panel.size();
			panel.reserve(2*count);
			for (size_t i = 0; i != count; ++i)
				panel.push_back(Mirror(panel[i]));

			Partition(panel);
		}

		// Split only when a convex hull would add material.
		void Partition(std::span<Cell const> cells)
		{
			// A single tetrahedron is already convex.
			if (cells.size() == 1)
			{
				// Keep the original orientation and coordinates.
				m_walls.emplace_back(cells.front().begin(),cells.front().end());
				return;
			}
			auto solid = ConvexUnion(cells);
			if (!solid.empty())
			{
				// No internal collision faces remain in this region.
				m_walls.push_back(std::move(solid));
				return;
			}
			auto mid = cells.size()/2;
			Partition(cells.first(mid));
			Partition(cells.subspan(mid));
		}

		// Partition a triangular sweep with consistent side diagonals. Reject inversion rather than summing absolute volumes.
		static std::array<Cell,3> Split(Triangle const& a, Triangle const& b, int sign)
		{
			// Every edge from a lower to a higher index uses the same near-to-far diagonal.
			auto cells = std::array<Cell,3>{Cell{a[0],a[1],a[2],b[2]},Cell{a[0],a[1],b[2],b[1]},Cell{a[0],b[0],b[1],b[2]}};
			for (auto& cell : cells)
				Orient(cell,sign);

			return cells;
		}

		// Orient a cell positively and reject folds in either representation.
		static void Orient(Cell& cell, int sign)
		{
			// Collision and mask exports must retain the same orientation in single precision.
			if (sign < 0)
				std::swap(cell[1],cell[2]);

			auto rounded = cell;
			for (auto& p : rounded)
				p = Point{math::Vec3<float>(p)};

			if (!(Volume(cell) > 0 && Volume(rounded) > 0))
				throw std::invalid_argument("Inverted loft cell");
		}

		// Reject a prism between corresponding triangles that collapses or folds in either representation.
		static void Prism(Triangle const& a, Triangle const& b)
		{
			// The orientation follows from the authored coordinates. A zero volume throws in Orient.
			auto sign = Volume(Cell{a[0],a[1],a[2],b[2]}) > 0 ? +1 : -1;
			Split(a,b,sign);
		}

		// Signed tetrahedral volume in cubic metres.
		static double Volume(Cell const& cell)
		{
			// Form differences before taking the determinant.
			auto const& [a,b,c,d] = cell;
			return Dot(b-a,Cross(c-a,d-a)) / 6;
		}

		// Reflect a primitive while preserving its winding.
		template <size_t N> static std::array<Point,N> Mirror(std::array<Point,N> points)
		{
			// Reflection reverses orientation.
			for (auto& p : points)
				p.x = -p.x;

			std::swap(points[1],points[2]);
			return points;
		}

		// Emit both halves of an exposed triangle.
		void Face(Triangle tri, int sign)
		{
			// Account for the orientation of the original ordered vertices.
			if (sign < 0)
				std::swap(tri[1],tri[2]);

			m_faces.push_back(tri);
			m_faces.push_back(Mirror(tri));
		}

		// Connect corresponding skin triangles without drawing internal partitions.
		void Wall(std::vector<Cell>& panel, Triangle const& a, Triangle const& b, int sign, bool include_water, bool exposed = true)
		{
			// A joint behind a solid stem has no exposed outer face.
			if (exposed)
				Face(a,-sign);

			Face(b,sign);
			for (auto const& cell : Split(a,b,sign))
			{
				// Symmetry gives equal volumes on both sides.
				m_volume += 2 * Volume(cell);
				panel.push_back(cell);
			}
			// Clip each of Split's three tetrahedra at half thickness. Assign 0 to outer and 1 to inner vertices.
			// Intersections are edge midpoints, including diagonal edges. A new loft through just the corresponding
			// landmark midpoints could cut across the outside of a twisted wall.
			auto mid = [&](int i, int j){ return (a[i]+b[j])*0.5; };
			for (auto p : {mid(0,0),mid(0,1),mid(0,2),mid(1,1),mid(1,2),mid(2,2)})
			{
				// A mask that reaches the outer skin after export would exclude water outside the hull.
				// Previews check this too so that they accept the same designs as a full compilation.
				auto cell = Cell{a[0],a[1],a[2],p};
				Orient(cell,sign);
			}

			// Each mask must still span a volume after export, or the consumer cannot build its hull. The tip is a scaled copy
			// of the first cell, so it keeps its orientation. Each prism is a clipped cell with planar sides, so any consistent split works.
			auto tip = Cell{mid(0,2),mid(1,2),mid(2,2),b[2]};
			Orient(tip,sign);
			Prism({b[2],mid(0,2),mid(1,2)},{b[1],mid(0,1),mid(1,1)});
			Prism({mid(0,0),mid(0,1),mid(0,2)},{b[0],b[1],b[2]});
			if (include_water)
			{
				// Masks are only needed for water.
				Mask({b[2],mid(0,2),mid(1,2),mid(2,2)});
				Mask({b[1],b[2],mid(0,1),mid(0,2),mid(1,1),mid(1,2)});
				Mask({b[0],b[1],b[2],mid(0,0),mid(0,1),mid(0,2)});
			}
		}

		// Cover the exposed stock between the inner and outer lips.
		void Rim(Point a, Point b, Point u, Point v, int sign)
		{
			// Match the diagonal of the underlying wall.
			Face({a,b,v},sign);
			Face({a,v,u},sign);
		}
	};
}
