//*********************************************
// View 3d
//  Copyright (c) Rylogic Ltd 2022
//*********************************************
#include "pr/view3d-12/lighting/light.h"
#include "pr/view3d-12/ldraw/ldraw.h"
#include "pr/view3d-12/ldraw/ldraw_reader_text.h"

namespace pr::rdr12
{
	Light::Light()
		:m_position(v4::Origin())
		,m_direction(0, 0, -1, 0)
		,m_type(ELight::Directional)
		,m_diffuse(1.0f, 1.0f, 1.0f, 1.0f)
		,m_specular(0.0625f, 0.0625f, 0.0625f, 0.0f)
		,m_specular_power(64.0f)
		,m_specular_scale(1.0f)
		,m_intensity(1.0f)
		,m_range(100.0f)
		,m_falloff(0.0f)
		,m_inner_angle(constants<float>::tau_by_4)
		,m_outer_angle(constants<float>::tau_by_4)
		,m_cast_shadow(0.0f)
		,m_shadow_cascades(0)
		,m_shadow_resolution(0)
		,m_shadow_distance(0.0f)
		,m_shadow_fade_start(0.0f)
		,m_cam_relative(false)
		,m_on(true)
	{}

	// Return true if this light is in a valid state
	bool Light::IsValid() const
	{
		switch (m_type)
		{
			case ELight::Point:       return m_position.w == 1.0f;
			case ELight::Spot:        return LengthSq(m_direction) != 0;
			case ELight::Directional: return LengthSq(m_direction) != 0;
			default: return false;
		}
	}

	// Return a copy of this light in world space. Camera-relative lights are transformed by 'c2w'.
	Light Light::InWorldSpace(m4x4 const& c2w) const
	{
		// World space lights are already in their final position
		auto light = *this;
		if (!light.m_cam_relative)
			return light;

		light.m_position = c2w * m_position;
		light.m_direction = c2w * m_direction;
		light.m_cam_relative = false;
		return light;
	}

	enum class ELightKW
	{
		#define PR_ENUM(x)\
		x(Pos  ,= rdr12::ldraw::HashI("Pos" ))\
		x(Dir  ,= rdr12::ldraw::HashI("Dir" ))\
		x(Type ,= rdr12::ldraw::HashI("Type"))\
		x(Diff ,= rdr12::ldraw::HashI("Diff"))\
		x(Spec ,= rdr12::ldraw::HashI("Spec"))\
		x(SPwr ,= rdr12::ldraw::HashI("SPwr"))\
		x(SScl ,= rdr12::ldraw::HashI("SScl"))\
		x(Intensity ,= rdr12::ldraw::HashI("Intensity"))\
		x(Ang0 ,= rdr12::ldraw::HashI("Ang0"))\
		x(Ang1 ,= rdr12::ldraw::HashI("Ang1"))\
		x(Rng  ,= rdr12::ldraw::HashI("Rng" ))\
		x(FOff ,= rdr12::ldraw::HashI("FOff"))\
		x(Shdw ,= rdr12::ldraw::HashI("Shdw"))\
		x(SCas ,= rdr12::ldraw::HashI("SCas"))\
		x(SRes ,= rdr12::ldraw::HashI("SRes"))\
		x(SDst ,= rdr12::ldraw::HashI("SDst"))\
		x(SFad ,= rdr12::ldraw::HashI("SFad"))\
		x(On   ,= rdr12::ldraw::HashI("On"  ))\
		x(CRel ,= rdr12::ldraw::HashI("CRel"))
		PR_ENUM_MEMBERS2(PR_ENUM)
	};
	PR_ENUM_REFLECTION2(ELightKW, PR_ENUM);
	#undef PR_ENUM

	// Get/Set light settings
	std::string Light::Settings() const
	{
		std::stringstream out;
		out << "  *" << ELightKW::Pos  << "{" << m_position.xyz << "}\n"
			<< "  *" << ELightKW::Dir  << "{" << m_direction.xyz << "}\n"
			<< "  *" << ELightKW::Type << "{" << m_type << "}\n"
			<< std::hex
			<< "  *" << ELightKW::Diff << "{" << m_diffuse.argb << "}\n"
			<< "  *" << ELightKW::Spec << "{" << m_specular.argb << "}\n"
			<< std::dec
			<< "  *" << ELightKW::SPwr << "{" << m_specular_power << "}\n"
			<< "  *" << ELightKW::SScl << "{" << m_specular_scale << "}\n"
			<< "  *" << ELightKW::Intensity << "{" << m_intensity << "}\n"
			<< "  *" << ELightKW::Ang0 << "{" << m_inner_angle << "}\n"
			<< "  *" << ELightKW::Ang1 << "{" << m_outer_angle << "}\n"
			<< "  *" << ELightKW::Rng  << "{" << m_range << "}\n"
			<< "  *" << ELightKW::FOff << "{" << m_falloff << "}\n"
			<< "  *" << ELightKW::Shdw << "{" << m_cast_shadow << "}\n"
			<< "  *" << ELightKW::SCas << "{" << m_shadow_cascades << "}\n"
			<< "  *" << ELightKW::SRes << "{" << m_shadow_resolution << "}\n"
			<< "  *" << ELightKW::SDst << "{" << m_shadow_distance << "}\n"
			<< "  *" << ELightKW::SFad << "{" << m_shadow_fade_start << "}\n"
			<< "  *" << ELightKW::On   << "{" << m_on << "}\n"
			<< "  *" << ELightKW::CRel << "{" << m_cam_relative << "}\n"
			;
		return out.str();
	}
	void Light::Settings(std::string_view settings)
	{
		try
		{
			// Parse the settings for light, if no errors are found update *this
			Light light;

			// Parse the settings
			mem_istream<char> src(settings);
			ldraw::TextReader reader(src, {});
			for (ELightKW kw; reader.NextKeyword(kw); ) switch (kw)
			{
				case ELightKW::Pos:  light.m_position = reader.Vector3f().w1(); break;
				case ELightKW::Dir:  light.m_direction = reader.Vector3f().w0(); break;
				case ELightKW::Type: light.m_type = reader.Enum<ELight>(); break;
				case ELightKW::Diff: light.m_diffuse = reader.Int<uint32_t>(16); break;
				case ELightKW::Spec: light.m_specular = reader.Int<uint32_t>(16); break;
				case ELightKW::SPwr: light.m_specular_power = reader.Real<float>(); break;
				case ELightKW::SScl: light.m_specular_scale = reader.Real<float>(); break;
				case ELightKW::Intensity: light.m_intensity = reader.Real<float>(); break;
				case ELightKW::Ang0: light.m_inner_angle = reader.Real<float>(); break;
				case ELightKW::Ang1: light.m_outer_angle = reader.Real<float>(); break;
				case ELightKW::Rng:  light.m_range = reader.Real<float>(); break;
				case ELightKW::FOff: light.m_falloff = reader.Real<float>(); break;
				case ELightKW::Shdw: light.m_cast_shadow = reader.Real<float>(); break;
				case ELightKW::SCas: light.m_shadow_cascades = reader.Int<int>(10); break;
				case ELightKW::SRes: light.m_shadow_resolution = reader.Int<int>(10); break;
				case ELightKW::SDst: light.m_shadow_distance = reader.Real<float>(); break;
				case ELightKW::SFad: light.m_shadow_fade_start = reader.Real<float>(); break;
				case ELightKW::On:   light.m_on = reader.Bool(); break;
				case ELightKW::CRel: light.m_cam_relative = reader.Bool(); break;
			}
			*this = light;
		}
		catch (std::exception const& e)
		{
			throw std::invalid_argument(e.what());
		}
	}

	// Build the world space lights that shade a frame
	int ResolveLights(std::span<Light const> scene_lights, std::span<Light const> frame_lights, m4x4 const& c2w, LightList& out)
	{
		// Keep lights in input order so the same scene always selects the same lights when the limit is reached
		out.resize(0);
		auto dropped = 0;
		auto add = [&](Light const& light)
		{
			// Lights that are off do not shade anything and do not use a slot
			if (!light.m_on)
				return;

			if (isize(out) == MaxLights)
				++dropped;
			else
				out.push_back(light.InWorldSpace(c2w));
		};
		for (auto const& light : scene_lights)
			add(light);

		for (auto const& light : frame_lights)
			add(light);

		return dropped;
	}
}
