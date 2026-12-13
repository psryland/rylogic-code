//*********************************************
// Physics Engine
//  Copyright (C) Rylogic Ltd 2016
//*********************************************
#pragma once
#include "pr/physics/forward.h"

namespace pr::physics
{
	// How mass is spread over a shape.
	//  Solid: mass fills the shape volume, and 'density' is mass per unit volume (kg/m³).
	//  Shell: mass is a thin uniform skin on the shape surface, and 'density' is mass per unit area (kg/m²).
	//  Shell is valid only for shapes that enclose a volume (sphere, box, capsule (line with radius), polytope), or arrays of them.
	enum class EMassDistribution
	{
		Solid,
		Shell,
	};

	// Mass properties of a collision shape
	struct MassProperties
	{
		// Notes:
		//  This class is used as a return type when calculating inertia
		//  for Shapes. It's not used in the RigidBody object.
		//  All values are in model space.

		// Normalised (per-unit-mass) object space inertia, measured about the model origin.
		// SetMassProperties translates from origin to the centre of mass using m_centre_of_mass.
		m3x3 m_os_unit_inertia;

		// Offset to the centre of mass from the model space origin (note: w = 0)
		v4 m_centre_of_mass;

		// Mass
		float m_mass;

		MassProperties()
			:m_os_unit_inertia(v4{limits<float>::infinity()}, v4{limits<float>::infinity()}, v4{limits<float>::infinity()})
			,m_centre_of_mass(v4{})
			,m_mass(limits<float>::infinity())
		{}
		MassProperties(m3x3 const& os_unit_inertia, v4 centre_of_mass, float mass)
			:m_os_unit_inertia(os_unit_inertia)
			,m_centre_of_mass(centre_of_mass)
			,m_mass(mass)
		{}

		// Mass multiplier at fixed density: solids fill volume, shells cover area.
		static float MassFactor(float scale, EMassDistribution distribution)
		{
			auto area = scale * scale;
			switch (distribution)
			{
				case EMassDistribution::Solid: { return area * scale; }
				case EMassDistribution::Shell: { return area; }
				default: { throw std::invalid_argument("Unknown mass distribution"); }
			}
		}

		// Properties after uniformly scaling about the model origin at constant volume or surface density.
		MassProperties Scaled(float scale, EMassDistribution distribution) const
		{
			// Unit inertia is a squared length even for an off-centre shape.
			return {m_os_unit_inertia * (scale * scale), m_centre_of_mass * scale, m_mass * MassFactor(scale, distribution)};
		}
	};
}
