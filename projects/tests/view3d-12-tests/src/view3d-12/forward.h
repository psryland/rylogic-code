#pragma once
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <format>
#include <fstream>
#include <iostream>
#include <iterator>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>
#include <windows.h>
#include <d3d12.h>
#include <d3d12sdklayers.h>
#include <wrl/client.h>
#include "pr/view3d-12/view3d-dll.h"
#include "pr/view3d-12/view3d-ui-bridge.h"
#include "pr/view3d-ui/view3d-ui.h"
#include "pr/view3d-12/imgui/imgui.h"
#include "pr/view3d-12/model/model_generator.h"
#include "pr/view3d-12/model/pose.h"
#include "pr/view3d-12/model/skeleton.h"
#include "pr/view3d-12/model/animator.h"
#include "pr/view3d-12/shaders/shader.h"
#include "pr/view3d-12/material/material_simple.h"
#include "pr/view3d-12/material/material_pbr.h"
#include "pr/view3d-12/texture/texture_2d.h"
#include "pr/view3d-12/texture/texture_desc.h"
#include "pr/view3d-12/texture/texture_loader.h"
#include "pr/gfx/dds.h"
#include "pr/geometry/gltf.h"
#include "pr/view3d-12/resource/resource_factory.h"
#include "view3d-12/src/render/render_forward.h"
#include "view3d-12/src/render/render_raycast.h"
#include "pr/view3d-12/utility/normal_transform.h"
#include "pr/view3d-12/utility/conversion.h"
#include "pr/view3d-12/ldraw/ldraw_object.h"
#include "view3d-12/src/dll/v3d_window.h"
#include "view3d-12/src/shaders/common.h"
#include "pr/hlsl/interop.h"
#include "pr/common/unittests.h"

// Exercise the same RGB blend expression compiled into the renderer's GPU shaders.
namespace colour_blend_tests
{
	using pr::rdr12::ldraw::RdrInstance;
	static_assert(int(pr::rdr12::EInstComp::ColourBlend32) == int(pr::rdr12::EInstComp::TintColour32) + 1);
	static_assert(pr::rdr12::IsComponentType<pr::Colour32>(pr::rdr12::EInstComp::ColourBlend32));
	static_assert(std::is_same_v<decltype(RdrInstance::m_colour_blend), pr::Colour32>);
	static_assert(offsetof(RdrInstance, m_colour_blend) == offsetof(RdrInstance, m_colour) + sizeof(pr::Colour32));

	using namespace pr::hlsl;
	#include "view3d-12/src/shaders/hlsl/utility/surface_colour.hlsli"
}

// Fixture-owned bytecode exercises the custom-stage boundary without a renderer library dependency.
namespace render_tests::compiled
{
	#include "fade_vertex.h"
	#include "procedural_vertex_forward.h"
	#include "procedural_vertex_raycast.h"
	#include "procedural_vertex_shadow.h"
	#include "procedural_vertex_buffer.h"
	#include "procedural_vertex_buffer1.h"
	#include "procedural_pixel_opaque.h"
	#include "procedural_pixel_reflection_attrs.h"
	#include "procedural_pixel_alpha_collect.h"
	#include "procedural_pixel_pbr_opaque.h"
	#include "procedural_pixel_pbr_reflection_attrs.h"
	#include "procedural_pixel_pbr_alpha_collect.h"
	#include "procedural_pixel_rough_opaque.h"
	#include "procedural_pixel_rough_reflection_attrs.h"
	#include "procedural_pixel_rough_alpha_collect.h"
	#include "procedural_pixel_detail_opaque.h"
	#include "procedural_pixel_detail_reflection_attrs.h"
	#include "procedural_pixel_detail_alpha_collect.h"
	#include "procedural_pixel_texture_opaque.h"
	#include "procedural_pixel_texture_reflection_attrs.h"
	#include "procedural_pixel_texture_alpha_collect.h"
	#include "unsupported_pixel.h"
	#include "generated_vertex_input.h"
	#include "population_producer.h"
	#include "population_procedural_forward.h"
	#include "population_procedural_shadow.h"
}

namespace render_tests
{
	// Exercise native RayCast cancellation and teardown independently of DLL-owned resources.
	void RayCastLifetimeNativeTests();

	// Reject D3D12 errors and corruption messages stored in 'info'.
	void CheckLifetimeDebug(ID3D12InfoQueue& info);
}
