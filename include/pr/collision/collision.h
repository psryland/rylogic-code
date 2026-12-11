//*********************************************
// Collision
//  Copyright (c) Rylogic Ltd 2006
//*********************************************
#pragma once
#include "pr/collision/forward.h"
#include "pr/collision/shapes.h"
#include "pr/collision/col_sphere_vs_sphere.h"
#include "pr/collision/col_box_vs_sphere.h"
#include "pr/collision/col_box_vs_box.h"
#include "pr/collision/col_line_vs_sphere.h"
#include "pr/collision/col_line_vs_box.h"
#include "pr/collision/col_line_vs_line.h"
#include "pr/collision/col_triangle_vs_sphere.h"
#include "pr/collision/col_triangle_vs_box.h"
#include "pr/collision/col_triangle_vs_line.h"
#include "pr/collision/col_triangle_vs_triangle.h"
#include "pr/collision/col_polytope_vs_box.h"
#include "pr/collision/col_polytope_vs_triangle.h"
#include "pr/collision/col_polytope_vs_polytope.h"
#include "pr/collision/col_cylinder_vs_polytope.h"
#include "pr/collision/col_cylinder_vs_cylinder.h"
#include "pr/collision/col_gjk.h"
#include "pr/collision/penetration.h"
#include "pr/collision/support.h"

namespace pr::collision
{
	using Detect = bool (pr_vectorcall *)(Shape const& lhs, m4x4 const& l2w, Shape const& rhs, m4x4 const& r2w, Contact& c);

	// Function type for collection detection
	inline bool pr_vectorcall CollisionNotImplemented(Shape const&, m4x4 const&, Shape const&, m4x4 const&, Contact&)
	{
		throw std::runtime_error("Collision not implemented");
	}

	// Collide two shapes
	inline bool pr_vectorcall Collide(Shape const& lhs, m4x4 const& l2w, Shape const& rhs, m4x4 const& r2w, Contact& contact)
	{
		using namespace pr::tri_table;

		// Check the order and index values haven't been changed
		static_assert(int(EShape::Sphere  ) == 0);
		static_assert(int(EShape::Box     ) == 1);
		static_assert(int(EShape::Line    ) == 2);
		static_assert(int(EShape::Triangle) == 3);
		static_assert(int(EShape::Polytope) == 4);
		static_assert(int(EShape::Cylinder) == 5);
		static_assert(int(EShape::Array   ) == 6);
		static_assert(int(EShape::NumberOf) == 7);

		// Tri-Table of collision functions
		static Detect s_collision_functions[Size(EType::Inclusive, int(EShape::NumberOf))] = 
		{
			SphereVsSphere,          // (0 v 0) - Sphere v Sphere  

			BoxVsSphere,             // (1 v 0) - Box v Sphere
			BoxVsBox,                // (1 v 1) - Box v Box 

			LineVsSphere,            // (2 v 0) - Line v Sphere
			LineVsBox,               // (2 v 1) - Line v Box
			LineVsLine,              // (2 v 2) - Line v Line

			TriangleVsSphere,        // (3 v 0) - Triangle v Sphere
			TriangleVsBox,           // (3 v 1) - Triangle v Box
			TriangleVsLine,          // (3 v 2) - Triangle v Line
			TriangleVsTriangle,      // (3 v 3) - Triangle v Triangle

			ConvexVsSphere,          // (4 v 0) - Polytope v Sphere (closest-point GJK; bypasses EPA's curved-boundary error)
			PolytopeVsBox,           // (4 v 1) - Polytope v Box
			ConvexVsLine,            // (4 v 2) - Polytope v Line (closest-point GJK on line core; analytic margin)
			PolytopeVsTriangle,      // (4 v 3) - Polytope v Triangle
			PolytopeVsPolytope,      // (4 v 4) - Polytope v Polytope

			// Cylinder vs flat-faced shapes use an exact SAT (see col_cylinder_vs_polytope.h). Cylinder vs Sphere/Line use closest-point GJK with an exact margin,
			// and Cylinder vs Cylinder uses cheap exact tests with a GJK/EPA fallback (see col_cylinder_vs_cylinder.h). All build the contact manifold with SupportFeature clipping.
			ConvexVsSphere,          // (5 v 0) - Cylinder v Sphere (closest-point GJK; exact sphere margin)
			CylinderVsBox,           // (5 v 1) - Cylinder v Box (SAT)
			ConvexVsLine,            // (5 v 2) - Cylinder v Line (closest-point GJK on line core; analytic margin)
			CylinderVsTriangle,      // (5 v 3) - Cylinder v Triangle (SAT)
			CylinderVsPolytope,      // (5 v 4) - Cylinder v Polytope (SAT)
			CylinderVsCylinder,      // (5 v 5) - Cylinder v Cylinder

			CollisionNotImplemented, // (6 v 0) - Array v Sphere
			CollisionNotImplemented, // (6 v 1) - Array v Box
			CollisionNotImplemented, // (6 v 2) - Array v Line
			CollisionNotImplemented, // (6 v 3) - Array v Triangle
			CollisionNotImplemented, // (6 v 4) - Array v Polytope
			CollisionNotImplemented, // (6 v 5) - Array v Cylinder
			CollisionNotImplemented, // (6 v 6) - Array v Array
		};

		// Get the appropriate collision function
		auto func = s_collision_functions[Index(EType::Inclusive, int(lhs.m_type), int(rhs.m_type))];

		// Tri-table functions are named HigherVsLower (e.g., BoxVsSphere expects lhs_=Box, rhs_=Sphere).
		// Ensure the highest shape type value is passed as lhs_ to match the function's expectation.
		auto flip = lhs.m_type < rhs.m_type;

		// Test for contact
		auto result = flip
			? func(rhs, r2w, lhs, l2w, contact)
			: func(lhs, l2w, rhs, r2w, contact);
		
		// Flip the contact normal back to match the original caller's argument order
		if (flip)
			Flip(contact);

		return result;
	}
}

