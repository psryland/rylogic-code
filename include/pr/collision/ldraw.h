//*********************************************
// Collision
//  Copyright (c) Rylogic Ltd 2016
//*********************************************
#pragma once
#include "pr/math/math.h"
#include "pr/gfx/colour.h"
#include "pr/common/ldraw.h"
#include "pr/collision/shape.h"
#include "pr/collision/shape_sphere.h"
#include "pr/collision/shape_box.h"
#include "pr/collision/shape_line.h"
#include "pr/collision/shape_triangle.h"
#include "pr/collision/shape_polytope.h"
#include "pr/collision/shape_cylinder.h"
#include "pr/collision/shape_array.h"
#include "pr/collision/penetration.h"
#include "pr/collision/support.h"
#include "pr/geometry/models_box.h"
#include "pr/geometry/models_cylinder.h"
#include "pr/geometry/models_sphere.h"

namespace pr::ldraw
{
	// A collision shape drawn as one mesh object. Compound (array) shapes are flattened into the same mesh, so a shape and all of
	// its sub-shapes produce a single object and model. Solid sub-shapes become faces with normals, and degenerate sub-shapes
	// (thin lines and zero-area triangles) become lines. 'colour' is the colour of the whole mesh.
	struct LdrCollisionShape : LdrMesh
	{
		// Tessellation of curved sub-shapes. This is a debug view of collision geometry, so it is coarse enough that many
		// shapes can be drawn every frame while still showing the shape clearly.
		static constexpr int SphereDivisions = 2;
		static constexpr int CylinderWedges = 12;
		static constexpr int CapsuleEndCapLayers = 3;

		LdrCollisionShape(seri::Name name = {}, seri::Colour colour = {})
			: LdrMesh(name, colour)
		{
		}

		// Append 'shape' (and its sub-shapes, for arrays) to the mesh, in the space of the object.
		LdrCollisionShape& shape(collision::Shape const& shape)
		{
			// Each shape's 's2r' maps it into root (i.e. object) space, including the sub-shapes of arrays.
			AddShape(shape);
			return *this;
		}

	private:

		// The mesh index of the next vertex added.
		int BaseIndex() const
		{
			return static_cast<int>(m_verts.size());
		}

		// Add one vertex. Every vertex has a normal, because the mesh requires one normal per vertex when any are given.
		void AddVert(v4 pos, v4 norm)
		{
			vert(seri::Vec3{ pos.x, pos.y, pos.z });
			normal(seri::Vec3{ norm.x, norm.y, norm.z });
		}

		// Vertex output for the geometry generators. Positions and normals are moved from shape space into object space.
		auto VertOut(m4x4 const& s2o)
		{
			return [this, s2o](v4 pos, Colour32, v4 norm, v2 const&)
			{
				AddVert(s2o * pos, s2o * norm);
			};
		}

		// Triangle index output for the geometry generators. Generator indices start at zero, so offset them by 'base'.
		auto FaceOut(int base)
		{
			return [this, base](int idx)
			{
				m_faces.push_back(base + idx);
			};
		}

		// Append 'shape' to the mesh, recursing into array sub-shapes.
		void AddShape(collision::Shape const& shape)
		{
			using namespace collision;

			// Shape transforms map into root space, not the parent shape's space, so they are not composed.
			auto const& s2o = shape.m_s2r;
			switch (shape.m_type)
			{
				case EShape::Sphere:
				{
					auto& s = shape_cast<ShapeSphere>(shape);
					auto base = BaseIndex();
					geometry::Geosphere(s.m_radius, SphereDivisions, Colour32White, VertOut(s2o), FaceOut(base));
					break;
				}
				case EShape::Box:
				{
					auto& s = shape_cast<ShapeBox>(shape);
					auto base = BaseIndex();
					geometry::Box(s.m_radius, m4x4::Identity(), Colour32White, VertOut(s2o), FaceOut(base));
					break;
				}
				case EShape::Triangle:
				{
					// Zero-area triangles have no normal, so draw their edges instead of a face.
					auto& s = shape_cast<ShapeTriangle>(shape);
					auto base = BaseIndex();
					auto norm = Normalise(s.m_v.w, v4::ZAxis());
					AddVert(s2o * s.m_v.x, s2o * norm);
					AddVert(s2o * s.m_v.y, s2o * norm);
					AddVert(s2o * s.m_v.z, s2o * norm);
					if (LengthSq(s.m_v.w) < math::tiny<float>)
					{
						line(base + 0, base + 1);
						line(base + 1, base + 2);
						line(base + 2, base + 0);
					}
					else
					{
						face(base + 0, base + 1, base + 2);
					}
					break;
				}
				case EShape::Line:
				{
					// A line with thickness is a capsule along Z. A line without thickness is drawn as a line.
					auto& s = shape_cast<ShapeLine>(shape);
					auto base = BaseIndex();
					if (s.m_radius != 0)
					{
						geometry::Cylinder(s.m_radius, s.m_radius, 2 * s.m_hlength, 1, 1, CylinderWedges, 1, s.m_radius, s.m_radius, CapsuleEndCapLayers, {}, VertOut(s2o), FaceOut(base));
					}
					else
					{
						AddVert(s2o * v4(0, 0, -s.m_hlength, 1), s2o * v4::ZAxis());
						AddVert(s2o * v4(0, 0, +s.m_hlength, 1), s2o * v4::ZAxis());
						line(base + 0, base + 1);
					}
					break;
				}
				case EShape::Cylinder:
				{
					// Flat-ended, so no hemispherical end caps (unlike the capsule drawn for a thick line).
					auto& s = shape_cast<ShapeCylinder>(shape);
					auto base = BaseIndex();
					geometry::Cylinder(s.m_radius, s.m_radius, 2 * s.m_hlength, 1, 1, CylinderWedges, 1, 0, 0, 0, {}, VertOut(s2o), FaceOut(base));
					break;
				}
				case EShape::Polytope:
				{
					// Give each face its own verts so the hull is drawn with flat shading.
					auto& s = shape_cast<ShapePolytope>(shape);
					for (auto const& f : s.faces())
					{
						auto base = BaseIndex();
						auto a = s.vertex(f.m_index[0]);
						auto b = s.vertex(f.m_index[1]);
						auto c = s.vertex(f.m_index[2]);
						auto norm = s2o * Normalise(Cross(b - a, c - a), v4::Zero());
						AddVert(s2o * a, norm);
						AddVert(s2o * b, norm);
						AddVert(s2o * c, norm);
						face(base + 0, base + 1, base + 2);
					}
					break;
				}
				case EShape::Array:
				{
					auto& s = shape_cast<ShapeArray>(shape);
					for (auto const* sub = s.begin(), *end = s.end(); sub != end; sub = next(sub))
					{
						AddShape(*sub);
					}
					break;
				}
				default:
				{
					throw std::runtime_error("Unknown shape type");
				}
			}
		}
	};

	struct LdrCollisionContact : LdrGroup
	{
		LdrCollisionContact(seri::Name name = {}, seri::Colour colour = {})
			: LdrGroup(name, 0xFFFFFFFF)
		{
			group_tint(colour ? colour : 0xFFFFFF00);
		}
		LdrCollisionContact& contact(collision::Contact const& contact, float scale = 1.0f)
		{
			using namespace collision;
			switch (contact.m_feature)
			{
				case EFeature::None:
				{
					break;
				}
				case EFeature::Vert:
				{
					Sphere("Manifold").sphere(0.01f * scale).facets(2).pos(contact.m_manifold[0]);
					Box("Corners")
						.box(0.005f, contact.m_manifold[0]);
					break;
				}
				case EFeature::Edge:
				{
					Line("Manifold").line(contact.m_manifold[0], contact.m_manifold[1]);
					Box("Corners")
						.box(0.005f, contact.m_manifold[0])
						.box(0.005f, contact.m_manifold[1]);
					break;
				}
				case EFeature::Tri:
				{
					Triangle("Manifold").tri(contact.m_manifold[0], contact.m_manifold[1], contact.m_manifold[2]);
					Box("Corners")
						.box(0.005f, contact.m_manifold[0])
						.box(0.005f, contact.m_manifold[1])
						.box(0.005f, contact.m_manifold[2]);
					break;
				}
				case EFeature::Quad:
				{
					// LDraw expects quads in 'S' vert order
					Quad("Manifold").quad(contact.m_manifold[0], contact.m_manifold[1], contact.m_manifold[3], contact.m_manifold[2]);
					Box("Corners")
						.box(0.005f, contact.m_manifold[0])
						.box(0.005f, contact.m_manifold[1])
						.box(0.005f, contact.m_manifold[2])
						.box(0.005f, contact.m_manifold[3]);
					break;
				}
				default:
				{
					throw std::runtime_error("Unknown contact feature type");
				}
			}

			// Draw the contact normal as an arrow centred on the contact manifold centroid, and scaled by the penetration depth
			auto& norm = Line("Normal").arrow("Fwd", 50.0f).width(5);
			auto axis = 0.5f * contact.m_axis * contact.m_depth;
			for (auto const& pt : contact.Points())
				norm.line(pt - axis, pt + axis);

			Sphere("Point").sphere(0.008f).pos(contact.Point());
			return *this;
		}
	};
}
