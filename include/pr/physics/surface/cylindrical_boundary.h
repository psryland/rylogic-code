//*********************************************
// Physics Engine
//  Copyright (C) Rylogic Ltd 2026
//*********************************************
#pragma once
#include "pr/physics/surface/forward.h"
#include "pr/physics/surface/surface_sampling.h"
#include "pr/physics/materials/material.h"

namespace pr::physics
{
	// Inward-facing, infinite-height cylinder. Distances are metres; contacts depend on current geometry, not speed or step size.
	// Bodies are sampled against it with the spacing limits 'm_min_spacing' and 'm_max_spacing' (see Policy).
	struct CylindricalBoundaryConfig
	{
		double m_centre_x = 0;
		double m_centre_y = 0;
		double m_radius = 4000;
		int m_material_id = 0;
		float m_min_spacing = 0.05f;
		float m_max_spacing = 0.05f;

		// How bodies are sampled against the wall. The wall is concave, so its own radius overstates the gap it can hide and is a safe finest detail.
		surface::SamplePolicy Policy() const
		{
			// The radius is validated, so it is finite and positive.
			return surface::SamplePolicy{
				.m_finest_detail = static_cast<float>(m_radius),
				.m_min_spacing = m_min_spacing,
				.m_max_spacing = m_max_spacing,
			};
		}

		// Validate external geometry and sample representability before constructing the GPU source.
		void Validate() const
		{
			auto const coordinate = std::max(std::abs(m_centre_x), std::abs(m_centre_y)) + m_radius;
			if (!std::isfinite(m_centre_x) || !std::isfinite(m_centre_y) || !std::isfinite(m_radius) || m_radius <= 0 ||
				!std::isfinite(m_min_spacing) || !std::isfinite(m_max_spacing) || m_min_spacing <= 0 || m_min_spacing > m_max_spacing ||
				m_material_id < 0 || m_material_id >= Material::MaxMaterialId ||
				m_min_spacing < 16 * std::numeric_limits<float>::epsilon() * coordinate)
				throw std::runtime_error("Invalid cylindrical boundary geometry, material or unrepresentable sample spacing");
		}
	};
}
