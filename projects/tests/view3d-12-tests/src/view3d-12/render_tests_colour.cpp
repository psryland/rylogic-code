#include "forward.h"
#include "render_test_support.h"

namespace render_tests
{
	// Read the packed blend value through the current single-value public API.
	api::Colour View3D_ObjectColourBlendColourGet(api::Object object, char const* name)
	{
		return ::View3D_ObjectColourBlendGet(object, name);
	}

	// Decode the packed alpha byte as the public linear blend weight.
	float View3D_ObjectColourBlendAmountGet(api::Object object, char const* name)
	{
		return ((::View3D_ObjectColourBlendGet(object, name) >> 24) & 0xFFU) / 255.0f;
	}

	// Validate the RGB override API and GPU output.
	void ColourBlendTests(int samples)
	{
		// The shared shader expression preserves alpha and the disabled value exactly, including HDR RGB.
		using colour_blend_tests::SurfaceColourBlend;
		auto const surface = pr::v4(1.5f, 0.25f, 0.75f, 0.37f);
		for (auto amount : {0.0f, 0.5f, 1.0f})
		{
			// Weights affect only RGB, not the original floating-point opacity.
			auto result = SurfaceColourBlend(surface, pr::v4(0.25f, 0.5f, 1.0f, amount));
			Require(result.w == surface.w, "Surface blend changed alpha");
			Require(result.x == surface.x + (0.25f - surface.x) * amount, "Surface blend weight differs");
		}

		// Use non-white vertices and material colour to detect accidental CPU tint/vertex multiplication.
		Fixture fixture(samples);
		auto quad = fixture.Quad(50, 0xFF808080, 45, nullptr, 0, 0xFF808080);
		auto original = fixture.Image();
		Require(View3D_ObjectColourBlendAmountGet(quad, nullptr) == 0, "New object blend is not disabled");
		auto const original_tint = View3D_ObjectColourGet(quad, FALSE, nullptr);
		auto const original_material = View3D_ObjectNuggetTintGet(quad, nullptr, 0);
		auto const original_flags = View3D_ObjectNuggetFlagsGet(quad, nullptr, 0);
		auto const original_sort = View3D_ObjectSortGroupGet(quad, nullptr);
		auto source = Linear(original[(64 * ImageSize + 64) * 4]);
		for (auto alpha : {0U, 128U, 255U, 0U})
		{
			// Packed alpha controls only RGB interpolation and never makes this opaque surface transparent.
			auto amount = alpha / 255.0f;
			auto blend = (alpha << 24) | 0x004080C0U;
			View3D_ObjectColourBlendSet(quad, blend, nullptr);
			auto image = fixture.Image();
			Expect(image, source + (Linear(64) - source) * amount, source + (Linear(128) - source) * amount, source + (Linear(192) - source) * amount);
			Require(View3D_ObjectColourBlendColourGet(quad, nullptr) == blend, "Packed target and weight did not round-trip");
			Require(View3D_ObjectColourBlendAmountGet(quad, nullptr) == amount, "Weight did not round-trip");
			Require(View3D_ObjectColourGet(quad, FALSE, nullptr) == original_tint, "Override mutated tint");
			Require(View3D_ObjectNuggetTintGet(quad, nullptr, 0) == original_material, "Override mutated material");
			Require(View3D_ObjectNuggetFlagsGet(quad, nullptr, 0) == original_flags, "Override mutated nugget flags");
			Require(View3D_ObjectSortGroupGet(quad, nullptr) == original_sort, "Override changed sort group");
			if (amount == 0)
				Require(image == original, "Zero override did not preserve exact pixels");
		}

		// Every alpha byte is valid and decodes linearly, with no sRGB conversion or separate weight storage.
		for (auto alpha = 0U; alpha != 256U; ++alpha)
		{
			// Exhaust the packed weight domain without requiring 256 GPU readbacks.
			auto blend = (alpha << 24) | 0x004080C0U;
			View3D_ObjectColourBlendSet(quad, blend, nullptr);
			Require(View3D_ObjectColourBlendColourGet(quad, nullptr) == blend, "Packed blend changed bytes");
			Require(View3D_ObjectColourBlendAmountGet(quad, nullptr) == alpha / 255.0f, "Packed weight did not decode as UNORM8");
		}

		// Texture transfer happens before the blend: encoded sRGB 0x80 is about 0.216 linear, not 0.502.
		fixture.Clear();
		auto textured = fixture.Quad(50, 0xFFFFFFFF, 45, nullptr, 0, 0xFFFFFFFF, true);
		auto texture_options = api::TextureOptions{};
		texture_options.m_format = DXGI_FORMAT_R8G8B8A8_UNORM_SRGB;
		texture_options.m_usage = D3D12_RESOURCE_FLAG_ALLOW_RENDER_TARGET;
		texture_options.m_resource_state = D3D12_RESOURCE_STATE_ALL_SHADER_RESOURCE;
		texture_options.m_clear_value.Format = texture_options.m_format;
		texture_options.m_mips = 1;
		texture_options.m_multisamp = {1, 0};
		texture_options.m_t2s = {{1,0,0,0}, {0,1,0,0}, {0,0,1,0}, {0,0,0,1}};
		unsigned texture_pixel = 0xFF808080;
		auto texture = View3D_TextureCreate(1, 1, &texture_pixel, sizeof(texture_pixel), texture_options);
		Require(texture != nullptr, "Texture creation failed");
		View3D_ObjectSetTexture(textured, texture, nullptr);
		View3D_TextureRelease(texture);
		for (auto alpha : {0U, 128U, 255U})
		{
			// A white override replaces even a dark texel, rather than multiplying it again.
			auto amount = alpha / 255.0f;
			View3D_ObjectColourBlendSet(textured, (alpha << 24) | 0x00FFFFFFU, nullptr);
			auto expected = Linear(128) + (1 - Linear(128)) * amount;
			Expect(fixture.Image(), expected, expected, expected);
		}

		// Linear coverage scales the instance blend after sRGB texture decoding, including partial masks.
		auto mask_options = texture_options;
		mask_options.m_format = DXGI_FORMAT_R8G8B8A8_UNORM;
		mask_options.m_clear_value.Format = mask_options.m_format;
		auto mask_sampler = api::SamplerPtr(View3D_SamplerCreate(api::SamplerOptions{D3D12_FILTER_MIN_MAG_MIP_LINEAR, D3D12_TEXTURE_ADDRESS_MODE_CLAMP, D3D12_TEXTURE_ADDRESS_MODE_CLAMP, D3D12_TEXTURE_ADDRESS_MODE_CLAMP, "ColourBlendMask"}));
		std::array<unsigned, 3> mask_values{0, 128, 255};
		std::array<api::TexturePtr, 3> blend_masks;
		for (auto i = 0; i != 3; ++i)
		{
			// Uniform masks make the expected coverage independent of filtering and raster position.
			auto mask_pixel = 0xFF000000U | (mask_values[i] * 0x00010101U);
			blend_masks[i] = api::TexturePtr(View3D_TextureCreate(1, 1, &mask_pixel, sizeof(mask_pixel), mask_options));
			Require(blend_masks[i] != nullptr && mask_sampler != nullptr, "Colour-blend mask resources were not created");
			View3D_ObjectNuggetTintMaskSet(textured, blend_masks[i].get(), mask_sampler.get(), nullptr, 0);
			View3D_ObjectColourBlendSet(textured, 0xB34080C0U, nullptr);
			auto amount = (179.0f / 255) * (mask_values[i] / 255.0f);
			Expect(fixture.Image(),
				Linear(128) + (Linear(64) - Linear(128)) * amount,
				Linear(128),
				Linear(128) + (Linear(192) - Linear(128)) * amount);
		}
		View3D_ObjectNuggetTintMaskSet(textured, nullptr, nullptr, nullptr, 0);
		Expect(fixture.Image(),
			Linear(128) + (Linear(64) - Linear(128)) * (179.0f / 255),
			Linear(128),
			Linear(128) + (Linear(192) - Linear(128)) * (179.0f / 255));

		// Lit simple and PBR surfaces must match an equivalent authored base colour at full override.
		auto light = SceneLightingGet(fixture.m_window);
		light.m_ambient = 0xFF808080;
		light.m_diffuse = light.m_specular = 0xFF000000;
		light.m_on = TRUE;
		light.m_intensity = 1;
		SceneLightingSet(fixture.m_window, light);
		for (auto pbr : {false, true})
		{
			// Keep geometry and lighting identical while varying only the material's linear RGB.
			auto plane = [&](char const* colour)
			{
				// The normal-bearing plane exercises lighting, unlike the unlit vertex-colour fixture above.
				auto script = pbr
					? std::string("*Plane Lit { *Data {90 90} *Material {*BaseColour{") + colour + "} *Metallic{0} *Roughness{1}} *o2w{*pos{0 0 -50}}}"
					: std::string("*Plane Lit ") + colour + " { *Data {90 90} *o2w{*pos{0 0 -50}}}";
				auto object = View3D_ObjectCreateLdrA(script.c_str(), FALSE, nullptr, nullptr);
				Require(object != nullptr, "Lit plane creation failed");
				fixture.m_objects.push_back(object);
				View3D_WindowAddObject(fixture.m_window, object);
				return object;
			};
			fixture.Clear();
			plane("FF004000");
			auto expected = fixture.Image();
			Require(expected[(64 * ImageSize + 64) * 4 + 1] > 0, "Lit reference did not render");
			fixture.Clear();
			auto overridden = plane("FF800000");
			View3D_ObjectColourBlendSet(overridden, 0xFF004000, nullptr);
			Require(expected == fixture.Image(), "Override was not applied before simple/PBR lighting");
		}

		// Existing alpha and K-buffer ordering must survive RGB replacement and reversed submission order.
		fixture.Clear();
		auto back = fixture.Quad(60, 0xFF0000FF);
		auto front = fixture.Quad(40, 0x80FF0000, 45, nullptr, 0, 0xFFFFFFFF, true);
		auto const midpoint = 128.0f / 255;
		View3D_ObjectColourBlendSet(front, 0x8000FF00, nullptr);
		Expect(fixture.Image(), midpoint * (1 - midpoint), midpoint * midpoint, 1 - midpoint);
		View3D_ObjectColourBlendSet(front, 0xFF00FF00, nullptr);
		auto ordered = fixture.Image();
		Expect(ordered, 0, 128.0f / 255, 127.0f / 255);
		fixture.Clear();
		View3D_WindowAddObject(fixture.m_window, front);
		View3D_WindowAddObject(fixture.m_window, back);
		Require(ordered == fixture.Image(), "RGB override changed sorted alpha output");

		// Changing coverage must not change the transparent surface's opacity or the blue surface behind it.
		for (auto i = 0; i != 3; ++i)
		{
			// Only the front surface RGB is interpolated; the original 128/255 opacity remains independent.
			View3D_ObjectNuggetTintMaskSet(front, blend_masks[i].get(), mask_sampler.get(), nullptr, 0);
			View3D_ObjectColourBlendSet(front, 0xB300FF00U, nullptr);
			auto amount = (179.0f / 255) * (mask_values[i] / 255.0f);
			Expect(fixture.Image(), midpoint * (1 - amount), midpoint * amount, 1 - midpoint);
		}

		// Put the coloured target behind the camera so only a real reflected hit can show its RGB.
		if (View3D_WindowRayTracingInfoGet(fixture.m_window).m_available)
		{
			// The same target remains in the TLAS while its override changes, exercising reusable material-buffer updates.
			fixture.Clear();
			auto mirror = View3D_ObjectCreateLdrA("*Plane Mirror FF000000 {*Data{90 90} *Reflectivity{1} *o2w{*pos{0 0 -50}}}", FALSE, nullptr, nullptr);
			Require(mirror != nullptr, "Mirror creation failed");
			fixture.m_objects.push_back(mirror);
			View3D_WindowAddObject(fixture.m_window, mirror);
			auto reflected = fixture.Quad(-10, 0xFF000000, 45, nullptr, 0, 0xFFFFFFFF, true);
			View3D_RayTracingPropertiesSet(fixture.m_window, {api::ERayTracingFeature::Reflections, 1});
			View3D_WindowRayTracingEnabledSet(fixture.m_window, TRUE);
			Require(View3D_WindowRayTracingEnabledGet(fixture.m_window), "Ray tracing did not enable");
			for (auto alpha : {0U, 128U, 255U, 0U})
			{
				// The hidden target is unlit, so reflected RGB directly reveals the blend weight and transfer function.
				auto amount = alpha / 255.0f;
				View3D_ObjectColourBlendSet(reflected, (alpha << 24) | 0x00008000U, nullptr);
				Expect(fixture.Image(), 0, Linear(128) * amount, 0);
			}
			for (auto i = 0; i != 3; ++i)
			{
				// Secondary hits use the same linear mask coverage as raster shading, not a whole-object colour replacement.
				View3D_ObjectNuggetTintMaskSet(reflected, blend_masks[i].get(), mask_sampler.get(), nullptr, 0);
				View3D_ObjectColourBlendSet(reflected, 0xB3008000U, nullptr);
				auto amount = (179.0f / 255) * (mask_values[i] / 255.0f);
				Expect(fixture.Image(), 0, Linear(128) * amount, 0);
			}

			// A nonuniform mask must be sampled through the same UV mapping as raster shading. The quad's UVs are all (0,0), and the base texture's
			// texture-to-surface transform maps u to 0.75 - u for every TEXCOORD_0 slot, which is the centre of the white texel in a black|white mask.
			// Sampling the raw UV0 would read the black edge instead (or a half blend under a wrapping sampler).
			{
				// A white base texture keeps the hit colour equal to the blend target, so only the mask coverage changes the reflected RGB.
				auto flipped_options = texture_options;
				flipped_options.m_t2s = {{-1,0,0,0}, {0,1,0,0}, {0,0,1,0}, {0.75f,0,0,1}};
				unsigned white_pixel = 0xFFFFFFFF;
				auto flipped_base = api::TexturePtr(View3D_TextureCreate(1, 1, &white_pixel, sizeof(white_pixel), flipped_options));
				std::array<unsigned, 2> edge_pixels{0xFF000000U, 0xFFFFFFFFU};
				auto edge_mask = api::TexturePtr(View3D_TextureCreate(2, 1, edge_pixels.data(), sizeof(edge_pixels), mask_options));
				Require(flipped_base != nullptr && edge_mask != nullptr, "Transformed colour-blend mask resources were not created");
				View3D_ObjectSetTexture(reflected, flipped_base.get(), nullptr);
				View3D_ObjectNuggetTintMaskSet(reflected, edge_mask.get(), mask_sampler.get(), nullptr, 0);
				View3D_ObjectColourBlendSet(reflected, 0xFF008000U, nullptr);
				Expect(fixture.Image(), 0, Linear(128), 0);
				View3D_ObjectNuggetTintMaskSet(reflected, nullptr, nullptr, nullptr, 0);
				View3D_ObjectSetTexture(reflected, nullptr, nullptr);
			}

			// Secondary hits must sample a mask with its slot's sampler. Texture coordinates on the edge of a black|white mask give coverage 0 (u = 0) or 1 (u = 1)
			// under CLAMP addressing, but a wrapping sampler blends the opposite edge texel in, giving half coverage at either edge.
			{
				// Each case renders the same unlit target, so the reflected green channel is the mask coverage times the full blend target.
				std::array<unsigned, 2> edge_pixels{0xFF000000U, 0xFFFFFFFFU};
				auto edge_mask = api::TexturePtr(View3D_TextureCreate(2, 1, edge_pixels.data(), sizeof(edge_pixels), mask_options));
				auto wrap_sampler = api::SamplerPtr(View3D_SamplerCreate(api::SamplerOptions{D3D12_FILTER_MIN_MAG_MIP_LINEAR, D3D12_TEXTURE_ADDRESS_MODE_WRAP, D3D12_TEXTURE_ADDRESS_MODE_WRAP, D3D12_TEXTURE_ADDRESS_MODE_WRAP, "ColourBlendMaskWrap"}));
				auto far_edge_options = texture_options;
				far_edge_options.m_t2s = {{-1,0,0,0}, {0,1,0,0}, {0,0,1,0}, {1,0,0,1}};
				unsigned white_pixel = 0xFFFFFFFF;
				auto far_edge_base = api::TexturePtr(View3D_TextureCreate(1, 1, &white_pixel, sizeof(white_pixel), far_edge_options));
				Require(edge_mask != nullptr && wrap_sampler != nullptr && far_edge_base != nullptr, "Edge colour-blend mask resources were not created");
				View3D_ObjectColourBlendSet(reflected, 0xFF008000U, nullptr);

				// The quad's UVs are (0,0), so the near edge reads only the black texel when clamped.
				View3D_ObjectNuggetTintMaskSet(reflected, edge_mask.get(), mask_sampler.get(), nullptr, 0);
				Expect(fixture.Image(), 0, 0, 0);
				View3D_ObjectNuggetTintMaskSet(reflected, edge_mask.get(), wrap_sampler.get(), nullptr, 0);
				Expect(fixture.Image(), 0, Linear(128) * 0.5f, 0);

				// The base texture's transform maps u to 1 - u, so the far edge reads only the white texel when clamped.
				View3D_ObjectSetTexture(reflected, far_edge_base.get(), nullptr);
				View3D_ObjectNuggetTintMaskSet(reflected, edge_mask.get(), mask_sampler.get(), nullptr, 0);
				Expect(fixture.Image(), 0, Linear(128), 0);
				View3D_ObjectNuggetTintMaskSet(reflected, nullptr, nullptr, nullptr, 0);
				View3D_ObjectSetTexture(reflected, nullptr, nullptr);
			}

			// Secondary hits must read auxiliary texture-coordinate channels through the packed sidecar. The mask samples TEXCOORD_1 and the base texture
			// samples TEXCOORD_3, so the shader must find each channel by its rank in a sparse mask. The target is the second nugget, whose vertex range starts
			// at 4, so a wrong source offset reads the first nugget's coordinates instead. Every channel holds different coordinates to expose a wrong lookup.
			{
				using namespace pr::rdr12;

				// Both textures are black|white edge maps, so the sampled value depends directly on the u coordinate.
				std::array<unsigned, 2> edge_pixels{0xFF000000U, 0xFFFFFFFFU};
				auto edge_mask = api::TexturePtr(View3D_TextureCreate(2, 1, edge_pixels.data(), sizeof(edge_pixels), mask_options));
				auto edge_base = api::TexturePtr(View3D_TextureCreate(2, 1, edge_pixels.data(), sizeof(edge_pixels), mask_options));
				Require(edge_mask != nullptr && edge_base != nullptr, "Auxiliary texture-coordinate resources were not created");

				// Nugget 0 lies far outside the reflection and holds zero coordinates. Nugget 1 is the reflected target, with UV0 = 0, TEXCOORD_1 u = 0.5
				// (half mask coverage) and TEXCOORD_3 u = 1 (white base).
				auto buf = ModelGenerator::Buffers<Vert>{};
				buf.Reset(8, 0, 0, sizeof(uint16_t));
				static float const corners[4][2] = { {-45, -45}, {+45, -45}, {+45, +45}, {-45, +45} };
				std::array<pr::v2, 8> texcoord1 = {};
				std::array<pr::v2, 8> texcoord3 = {};
				for (int i = 0; i != 8; ++i)
				{
					// The first nugget is offset sideways so that no reflected ray can hit it.
					auto const target = i >= 4;
					auto& vert = buf.m_vcont[i];
					vert.m_vert = pr::v4(corners[i % 4][0] + (target ? 0.0f : 1000.0f), corners[i % 4][1], 10, 1);
					vert.m_diff = pr::ColourWhite;
					vert.m_norm = pr::v4::Zero();
					vert.m_tex0 = pr::v2::Zero();
					vert.m_idx0 = pr::iv2::Zero();
					texcoord1[i] = target ? pr::v2(0.5f, 0) : pr::v2::Zero();
					texcoord3[i] = target ? pr::v2(1, 0) : pr::v2::Zero();
				}
				for (auto index : std::array<uint16_t, 12>{0, 1, 2, 0, 2, 3, 4, 5, 6, 4, 6, 7})
				{
					// Indices are absolute within the model, so the target nugget's indices start at its vertex range.
					buf.m_icont.push_back(index);
				}
				// Set the semantic field directly because the HLSL interop header defines a "semantic" macro that hides the builder method.
				for (auto [channel, coords] : { std::pair{1, std::span(texcoord1)}, std::pair{3, std::span(texcoord3)} })
				{
					// Each sampled auxiliary channel is a sparse stream covering every model vertex.
					auto stream = VertexStreamDesc{};
					stream.m_semantic = vertex_stream::TexCoord(channel);
					stream.data(8, sizeof(pr::v2), std::as_bytes(coords));
					buf.m_scont.push_back(stream);
				}

				buf.m_ncont.push_back(NuggetDesc(ETopo::TriList, EGeom::Vert | EGeom::Tex0).vrange(0, 4).irange(0, 6));
				buf.m_ncont.push_back(NuggetDesc(ETopo::TriList, EGeom::Vert | EGeom::Tex0).vrange(4, 8).irange(6, 12));
				buf.m_bbox = pr::BBox(pr::v4(500, 0, 10, 1), pr::v4(545, 45, 0, 0));

				// Replace the target's geometry only while it is out of the scene, as other geometry-swapping tests do.
				View3D_WindowRemoveObject(fixture.m_window, reflected);
				auto factory = ResourceFactory(*fixture.m_window->m_rdr);
				auto cache = ModelGenerator::Cache{buf};
				reflected->m_model = ModelGenerator::Create<Vert>(factory, cache);
				factory.FlushToGpu(EGpuFlush::Block);

				// Only the target nugget samples the auxiliary channels; the decoy nugget keeps the default material. The DLL must create the PBR material,
				// because its passes identify stock shaders by address and this test executable has its own copy of the shader tables.
				View3D_ObjectNuggetTintMaskSet(reflected, edge_mask.get(), mask_sampler.get(), nullptr, 1);
				auto target_nugget = reflected->m_model->m_nuggets->m_next;
				auto& material = static_cast<MaterialPBR&>(const_cast<Material&>(target_nugget->mat()));
				auto base_slot = materials::TextureSlot{};
				base_slot.m_texture = Texture2DPtr(edge_base.get(), true);
				base_slot.m_sampler = SamplerPtr(mask_sampler.get(), true);
				base_slot.m_texcoord = 3;
				auto mask_slot = materials::TextureSlot{};
				mask_slot.m_texture = Texture2DPtr(edge_mask.get(), true);
				mask_slot.m_sampler = SamplerPtr(mask_sampler.get(), true);
				mask_slot.m_texcoord = 1;
				material.base_colour(pr::Colour32(0xFFFFFFFFU));
				material.base_texture(base_slot);
				material.tint_mask_texture(mask_slot);
				View3D_WindowAddObject(fixture.m_window, reflected);

				// The white base blends halfway towards the full blend target.
				View3D_ObjectColourBlendSet(reflected, 0xFF008000U, nullptr);
				Expect(fixture.Image(), 0.5f, 0.5f + Linear(128) * 0.5f, 0.5f);
			}
			View3D_WindowRayTracingEnabledSet(fixture.m_window, FALSE);
		}
		else
		{
			// Hardware availability is reported rather than mistaking a raster-only pass for reflection coverage.
			std::cout << "SKIP colour blend reflected-hit test: DXR unavailable\n";
		}

		// Name selection and cloning operate on instance state, including model-less hierarchy roots.
		auto root = View3D_ObjectCreateLdrA("*Group Root {*Sphere Child {1} *Sphere Other {1}}", FALSE, nullptr, nullptr);
		Require(root != nullptr, "Hierarchy creation failed");
		fixture.m_objects.push_back(root);
		View3D_ObjectColourBlendSet(root, 0x80123456, nullptr);
		Require(View3D_ObjectColourBlendAmountGet(root, "Child") == 0, "Self selection affected a child");
		View3D_ObjectColourBlendSet(root, 0xFFABCDEF, "Child");
		Require(View3D_ObjectColourBlendAmountGet(root, nullptr) == midpoint, "Named selection affected root");
		Require(View3D_ObjectColourBlendAmountGet(root, "Other") == 0, "Named selection affected sibling");
		View3D_ObjectColourBlendSet(root, 0x80373737, "");
		auto clone = View3D_ObjectCreateInstance(root);
		Require(clone != nullptr, "Clone creation failed");
		fixture.m_objects.push_back(clone);
		Require(View3D_ObjectColourBlendAmountGet(clone, "Child") == midpoint, "Clone lost child override");
		View3D_ObjectColourBlendSet(clone, 0xFFFFFFFF, "");
		Require(View3D_ObjectColourBlendColourGet(root, "Child") == 0x80373737, "Clone mutated source override");
		View3D_ObjectResetColour(root, "");
		Require(View3D_ObjectColourBlendAmountGet(root, "Child") == midpoint, "Tint reset changed independent override");
		View3D_ObjectUpdate(root, L"*Group Root {}", api::EUpdateObject::Colour);
		Require(View3D_ObjectColourBlendAmountGet(root, nullptr) == 0, "Colour replacement did not reset override");
		fixture.CheckErrors();

		// Missing selections return the same disabled packed value as a new object.
		Require(View3D_ObjectColourBlendColourGet(root, "Missing") == 0, "Missing selection returned an active packed override");
		Require(View3D_ObjectColourBlendAmountGet(root, "Missing") == 0, "Missing selection returned an active weight");
		fixture.CheckDebugLayer();
		std::cout << "PASS packed colour blend identity/UNORM8 weights/linear RGB/opacity/sorting/scope/clone/reset: MSAA " << samples << '\n';
	}

	// Check that the per-instance emissive scale fades authored PBR emission without affecting other instances of the same model.
	void EmissiveScaleTests(int samples)
	{
		// Remove all scene light so the rendered colour is the emission alone.
		Fixture fixture(samples);
		auto light = SceneLightingGet(fixture.m_window);
		light.m_ambient = light.m_diffuse = light.m_specular = 0xFF000000;
		light.m_on = TRUE;
		light.m_intensity = 1;
		SceneLightingSet(fixture.m_window, light);

		// A black PBR plane that emits full green, plus a second instance that shares its model and material.
		auto glow = View3D_ObjectCreateLdrA("*Plane Glow { *Data {90 90} *Material {*BaseColour{FF000000} *Emissive{FF00FF00} *Metallic{0} *Roughness{1}} *o2w{*pos{0 0 -50}}}", FALSE, nullptr, nullptr);
		Require(glow != nullptr, "Emissive plane creation failed");
		fixture.m_objects.push_back(glow);
		auto copy = View3D_ObjectCreateInstance(glow);
		Require(copy != nullptr, "Instance creation failed");
		fixture.m_objects.push_back(copy);
		View3D_ObjectO2WSet(copy, View3D_ObjectO2WGet(glow, nullptr), nullptr);
		Require(View3D_ObjectEmissiveScaleGet(glow, nullptr) == 1.0f, "New object emissive scale is not one");
		Require(View3D_ObjectEmissiveScaleGet(glow, "Missing") == 1.0f, "Missing selection did not return the neutral scale");

		// The scale multiplies the linear emission, so the green channel follows it directly.
		View3D_WindowAddObject(fixture.m_window, glow);
		for (auto scale : {1.0f, 0.5f, 0.0f})
		{
			// Each scale changes only the green emission of this black surface.
			View3D_ObjectEmissiveScaleSet(glow, scale, nullptr);
			Require(View3D_ObjectEmissiveScaleGet(glow, nullptr) == scale, "Emissive scale did not round-trip");
			Expect(fixture.Image(), 0, scale, 0);
		}

		// The instance owns its scale, so it still glows while the source is dark.
		Require(View3D_ObjectEmissiveScaleGet(copy, nullptr) == 1.0f, "Instance shared the source's emissive scale");
		View3D_WindowRemoveObject(fixture.m_window, glow);
		View3D_WindowAddObject(fixture.m_window, copy);
		Expect(fixture.Image(), 0, 1, 0);

		// Any DLL or GPU validation error fails the fixture.
		fixture.CheckErrors();
		fixture.CheckDebugLayer();
		std::cout << "PASS emissive scale fade/instance independence: MSAA " << samples << '\n';
	}

	// Check that an instance tinted with alpha fades an opaque PBR material, while the untinted instances sharing its model stay opaque.
	void PbrTintAlphaTests(int samples)
	{
		// Remove all scene light so the rendered colour is the emission alone, over the fixture's black background.
		Fixture fixture(samples);
		auto light = SceneLightingGet(fixture.m_window);
		light.m_ambient = light.m_diffuse = light.m_specular = 0xFF000000;
		light.m_on = TRUE;
		light.m_intensity = 1;
		SceneLightingSet(fixture.m_window, light);

		// A black PBR plane with an opaque base colour, so its material alpha mode is opaque, that emits full green.
		auto glow = View3D_ObjectCreateLdrA("*Plane Glow { *Data {90 90} *Material {*BaseColour{FF000000} *Emissive{FF00FF00} *Metallic{0} *Roughness{1}} *o2w{*pos{0 0 -50}}}", FALSE, nullptr, nullptr);
		Require(glow != nullptr, "Opaque PBR plane creation failed");
		fixture.m_objects.push_back(glow);
		auto copy = View3D_ObjectCreateInstance(glow);
		Require(copy != nullptr, "Instance creation failed");
		fixture.m_objects.push_back(copy);
		View3D_ObjectO2WSet(copy, View3D_ObjectO2WGet(glow, nullptr), nullptr);

		// A half-alpha tint shows half of the emission over black, although the material itself is opaque.
		View3D_ObjectColourSet(glow, FALSE, 0x80FFFFFF, nullptr, api::EColourOp::Overwrite, 0);
		View3D_WindowAddObject(fixture.m_window, glow);
		Expect(fixture.Image(), 0, 0.5f, 0);

		// The tint gave the shared model an alpha variant, but an untinted instance still draws its opaque nuggets at full strength.
		View3D_WindowRemoveObject(fixture.m_window, glow);
		View3D_WindowAddObject(fixture.m_window, copy);
		Expect(fixture.Image(), 0, 1, 0);

		// Any DLL or GPU validation error fails the fixture.
		fixture.CheckErrors();
		fixture.CheckDebugLayer();
		std::cout << "PASS PBR tint alpha on an opaque material: MSAA " << samples << '\n';
	}

	// Check that scene wetness darkens a non-metal in proportion to how much it faces the wetness up direction, with or without an environment map.
	void WetnessTests()
	{
		// Light the scene with white ambient light only, so the rendered colour is the albedo alone.
		Fixture fixture(1);
		auto light = SceneLightingGet(fixture.m_window);
		light.m_ambient = 0xFFFFFFFF;
		light.m_diffuse = light.m_specular = 0xFF000000;
		light.m_on = TRUE;
		light.m_intensity = 1;
		SceneLightingSet(fixture.m_window, light);

		// A grey rough dielectric plane that faces the camera along +Z.
		auto plane = View3D_ObjectCreateLdrA("*Plane Ground { *Data {90 90} *Material {*BaseColour{FF808080} *Metallic{0} *Roughness{1}} *o2w{*pos{0 0 -50}}}", FALSE, nullptr, nullptr);
		Require(plane != nullptr, "Ground plane creation failed");
		fixture.m_objects.push_back(plane);
		View3D_WindowAddObject(fixture.m_window, plane);
		auto red = [&]
		{
			// Average the centre of the plane, away from its edges.
			return RegionRed(fixture.Image(), 32, 96, 32, 96);
		};
		Require(View3D_WindowWetnessGet(fixture.m_window) == 0.0f, "New window is not dry");
		auto dry = red();
		Require(dry > 0.1f, "Dry plane is not lit");

		// A fully wet surface facing the up direction keeps 35% of its albedo, a vertical one is partly darkened, and one facing away stays dry.
		auto check = [&](api::Vec4 up, float expected_scale, char const* message)
		{
			// Only the up direction changes between cases.
			View3D_WindowWetnessUpSet(fixture.m_window, up);
			fixture.CheckErrors();
			Require(std::abs(red() / dry - expected_scale) < 0.03f, message);
		};
		View3D_WindowWetnessSet(fixture.m_window, 1.0f);
		Require(View3D_WindowWetnessGet(fixture.m_window) == 1.0f, "Wetness did not round-trip");
		check(api::Vec4{0, 0, 1, 0}, 0.35f, "Wet surface facing up was not darkened");
		check(api::Vec4{1, 0, 0, 0}, 0.74f, "Wet vertical surface was not partly darkened");
		check(api::Vec4{0, 0, -1, 0}, 1.0f, "Wet surface facing down was darkened");

		// With an environment map, the wet surface also samples its reflection even though the plane has no reflectivity. Capturing the scene without
		// the plane gives a black map, which adds nothing.
		auto cube = api::CubeMapPtr(View3D_CubeMapCreate(32));
		Require(cube != nullptr, "Cube map creation failed");
		View3D_ObjectFlagsSet(plane, api::ELdrFlags::EnvMapCaptureExclude, TRUE, nullptr);
		View3D_WindowEnvMapCapture(fixture.m_window, cube.get(), api::Vec4{0, 0, 0, 1});
		View3D_WindowEnvMapSet(fixture.m_window, cube.get());
		check(api::Vec4{0, 0, 1, 0}, 0.35f, "Wet surface with an environment map was not darkened");
		View3D_WindowEnvMapSet(fixture.m_window, nullptr);

		// The plane is at height -50. It is fully wet at the ceiling, half wet halfway through the blend above it, and dry beyond the blend.
		auto check_ceiling = [&](float height, float expected_scale, char const* message)
		{
			// Only the ceiling height changes between cases; the blend is 5.
			View3D_WindowWetnessCeilingSet(fixture.m_window, api::Vec2{height, 5.0f});
			fixture.CheckErrors();
			Require(std::abs(red() / dry - expected_scale) < 0.03f, message);
		};
		check_ceiling(-50.0f, 0.35f, "Surface at the wetness ceiling was not fully wet");
		check_ceiling(-52.5f, 0.675f, "Surface halfway through the ceiling blend was not half wet");
		check_ceiling(-60.0f, 1.0f, "Surface above the wetness ceiling was not dry");
		Require(View3D_WindowWetnessCeilingGet(fixture.m_window).x == -60.0f, "Wetness ceiling did not round-trip");
		View3D_WindowWetnessCeilingSet(fixture.m_window, api::Vec2{std::numeric_limits<float>::max(), 1.0f});

		// Drying the scene restores the plain material.
		View3D_WindowWetnessSet(fixture.m_window, 0.0f);
		fixture.CheckErrors();
		Require(std::abs(red() / dry - 1.0f) < 0.01f, "Dry surface did not return to its plain colour");

		// Any DLL or GPU validation error fails the fixture.
		fixture.CheckDebugLayer();
		std::cout << "PASS wetness darkening by facing\n";
	}

	// Check that a region update replaces texture pixels for later frames and rejects regions the texture cannot hold.
	void TextureUpdateRegionTests(int samples)
	{
		// The fixture quad has zero UVs, so a single-texel texture fully determines its colour.
		Fixture fixture(samples);
		auto textured = fixture.Quad(50, 0xFFFFFFFF, 45, nullptr, 0, 0xFFFFFFFF, true);
		auto texture_options = api::TextureOptions{};
		texture_options.m_format = DXGI_FORMAT_R8G8B8A8_UNORM;
		texture_options.m_resource_state = D3D12_RESOURCE_STATE_ALL_SHADER_RESOURCE;
		texture_options.m_mips = 1;
		texture_options.m_multisamp = {1, 0};
		texture_options.m_t2s = {{1,0,0,0}, {0,1,0,0}, {0,0,1,0}, {0,0,0,1}};
		unsigned black = 0xFF000000;
		auto texture = View3D_TextureCreate(1, 1, &black, sizeof(black), texture_options);
		Require(texture != nullptr, "Texture creation failed");
		View3D_ObjectSetTexture(textured, texture, nullptr);
		Expect(fixture.Image(), 0, 0, 0);

		// The update reaches the frames rendered after it.
		unsigned white = 0xFFFFFFFF;
		View3D_TextureUpdateRegion(texture, 0, 0, 1, 1, &white, sizeof(white));
		fixture.CheckErrors();
		Expect(fixture.Image(), 1, 1, 1);

		// Regions outside the texture, empty regions, and mismatched data are reported rather than clipped.
		View3D_TextureUpdateRegion(texture, 1, 0, 1, 1, &white, sizeof(white));
		View3D_TextureUpdateRegion(texture, 0, 0, 0, 1, &white, sizeof(white));
		View3D_TextureUpdateRegion(texture, 0, 0, 1, 1, &white, 2 * sizeof(white));
		Require(fixture.m_errors.size() == 3, "Invalid texture update regions were not all rejected");
		fixture.m_errors.clear();
		View3D_TextureRelease(texture);

		// Compare overlapping edits at opposite edges of an odd-sized normal map against a complete replacement at every mip.
		texture_options.m_format = DXGI_FORMAT_R16G16_UNORM;
		texture_options.m_mips = 0;
		auto pixels = std::vector<uint32_t>(129 * 129, 0x80008000);
		auto actual = api::TexturePtr(View3D_TextureCreate(129, 129, pixels.data(), pixels.size() * sizeof(uint32_t), texture_options));
		auto expected = api::TexturePtr(View3D_TextureCreate(129, 129, pixels.data(), pixels.size() * sizeof(uint32_t), texture_options));
		fixture.CheckErrors();
		Require(actual && expected, "Normal map creation failed");
		uint32_t patch[] = {1, 2, 3, 4, 5, 6};
		api::TextureRegion regions[] =
		{
			{0, 0, 2, 3, patch, sizeof(patch)},
			{126, 127, 3, 2, patch, sizeof(patch)},
			{128, 128, 1, 1, &white, sizeof(white)},
		};

		// An invalid last rectangle must not submit the earlier valid ones.
		regions[2].m_x = 129;
		Require(!View3D_TextureUpdateRegions(actual.get(), regions, 3), "Invalid batch succeeded");
		Require(fixture.m_errors.size() == 1, "Invalid batch not reported");
		fixture.m_errors.clear();
		View3D_WindowGSyncWait(fixture.m_window);
		Require(fixture.ReadTexture(actual->m_res.get(), 0, texture_options.m_resource_state) == fixture.ReadTexture(expected->m_res.get(), 0, texture_options.m_resource_state), "Part of an invalid batch was submitted");

		// A misaligned compressed rectangle must be rejected before an earlier aligned one is recorded.
		{
			// Each 4x4 BC1 rectangle is one 8-byte block, so both rectangles pass the size checks.
			auto bc1_options = texture_options;
			bc1_options.m_format = DXGI_FORMAT_BC1_UNORM;
			bc1_options.m_mips = 1;
			auto blocks = std::vector<uint8_t>(32, 0);
			auto bc1 = api::TexturePtr(View3D_TextureCreate(8, 8, blocks.data(), blocks.size(), bc1_options));
			Require(bc1 != nullptr, "BC1 texture creation failed");
			auto const original = fixture.ReadTexture(bc1->m_res.get(), 0, bc1_options.m_resource_state);
			uint8_t block[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
			api::TextureRegion bc1_regions[] = {{0, 0, 4, 4, block, sizeof(block)}, {1, 0, 4, 4, block, sizeof(block)}};
			Require(!View3D_TextureUpdateRegions(bc1.get(), bc1_regions, 2), "Misaligned compressed batch succeeded");
			Require(fixture.m_errors.size() == 1, "Misaligned compressed batch not reported");
			fixture.m_errors.clear();
			View3D_WindowGSyncWait(fixture.m_window);
			Require(fixture.ReadTexture(bc1->m_res.get(), 0, bc1_options.m_resource_state) == original, "Part of a misaligned compressed batch was submitted");

			// A compressed texture with authored lower mips cannot have them regenerated, so an aligned update must be rejected unchanged.
			auto mip_options = bc1_options;
			mip_options.m_mips = 0;
			mip_options.m_mip_data = TRUE;
			auto chain = std::vector<uint8_t>(32 + 8 + 8 + 8, 0);
			auto bc1_mips = api::TexturePtr(View3D_TextureCreate(8, 8, chain.data(), chain.size(), mip_options));
			fixture.CheckErrors();
			Require(bc1_mips != nullptr && bc1_mips->m_res->GetDesc().MipLevels == 4, "BC1 mip chain texture creation failed");
			auto const mip0 = fixture.ReadTexture(bc1_mips->m_res.get(), 0, mip_options.m_resource_state);
			Require(!View3D_TextureUpdateRegions(bc1_mips.get(), bc1_regions, 1), "Compressed mip chain update succeeded");
			Require(fixture.m_errors.size() == 1, "Compressed mip chain update not reported");
			fixture.m_errors.clear();
			View3D_WindowGSyncWait(fixture.m_window);
			Require(fixture.ReadTexture(bc1_mips->m_res.get(), 0, mip_options.m_resource_state) == mip0, "A rejected compressed mip chain update changed the texture");
		}

		// Construct the reference image independently of the device's padded upload rows.
		regions[2].m_x = 128;
		for (auto i = 0; i != 6; ++i)
		{
			// The two orientations have different source strides within the same upload page.
			pixels[(i / 2) * 129 + i % 2] = patch[i];
			pixels[(127 + i / 3) * 129 + 126 + i % 3] = patch[i];
		}
		pixels.back() = white;
		Require(View3D_TextureUpdateRegions(actual.get(), regions, 3), "Normal map batch failed");
		View3D_TextureUpdateRegion(expected.get(), 0, 0, 129, 129, pixels.data(), pixels.size() * sizeof(uint32_t));
		fixture.CheckErrors();
		View3D_WindowGSyncWait(fixture.m_window);
		for (auto mip = 0U; mip != actual->m_res->GetDesc().MipLevels; ++mip)
		{
			// Include untouched texels and every filtered boundary.
			auto const state = texture_options.m_resource_state;
			Require(fixture.ReadTexture(actual->m_res.get(), mip, state) == fixture.ReadTexture(expected->m_res.get(), mip, state), "Batched update differs from a complete mip rebuild");
		}

		// A texture that allocates fewer levels than a full chain rebuilds only the levels it has.
		{
			// A 4x4 texture with two of its three possible levels.
			auto partial_options = texture_options;
			partial_options.m_format = DXGI_FORMAT_R8G8B8A8_UNORM;
			partial_options.m_mips = 2;
			auto zeros = std::vector<uint32_t>(16, 0xFF000000);
			auto partial = api::TexturePtr(View3D_TextureCreate(4, 4, zeros.data(), zeros.size() * sizeof(uint32_t), partial_options));
			Require(partial != nullptr && partial->m_res->GetDesc().MipLevels == 2, "Partial mip chain texture creation failed");
			auto whites = std::vector<uint32_t>(16, 0xFFFFFFFF);
			auto const whole = api::TextureRegion{0, 0, 4, 4, whites.data(), whites.size() * sizeof(uint32_t)};
			Require(View3D_TextureUpdateRegions(partial.get(), &whole, 1), "Partial mip chain update failed");
			fixture.CheckErrors();
			View3D_WindowGSyncWait(fixture.m_window);
			auto const mip1 = fixture.ReadTexture(partial->m_res.get(), 1, partial_options.m_resource_state);
			Require(mip1.size() == 2 * 2 * sizeof(uint32_t) && std::ranges::all_of(mip1, [](unsigned char b) { return b == 0xFF; }), "Partial mip chain level 1 was not rebuilt");
		}

		// A source row stride wider than the compact staging row copies only the logical row bytes.
		{
			// A 3x2 R32_FLOAT image whose 1280-byte source stride exceeds the 256-byte staging row pitch.
			auto float_options = texture_options;
			float_options.m_format = DXGI_FORMAT_R32_FLOAT;
			float_options.m_mips = 1;
			auto zero = std::vector<float>(6, 0.0f);
			auto padded_tex = api::TexturePtr(View3D_TextureCreate(3, 2, zero.data(), zero.size() * sizeof(float), float_options));
			Require(padded_tex != nullptr, "R32_FLOAT texture creation failed");
			auto source = std::vector<float>(2 * 320, -1.0f);
			float const values[] = {1, 2, 3, 4, 5, 6};
			for (auto i = 0; i != 6; ++i)
				source[(i / 3) * 320 + i % 3] = values[i];

			{
				// The factory submits the staged copy when it goes out of scope.
				pr::rdr12::ResourceFactory factory(*fixture.m_window->m_rdr);
				pr::compute::GfxUpdateSubresourceScope update(factory.CmdList(), factory.UploadBuffer(), padded_tex->m_res.get(), 0, 0, 1, D3D12_TEXTURE_DATA_PLACEMENT_ALIGNMENT);
				update.Write(pr::compute::Image(pr::iv3(3, 2, 1), pr::iv3(1280, 2560, 2560), source.data(), DXGI_FORMAT_R32_FLOAT));
				update.Commit(pr::compute::EFinalState::Restore);
			}
			View3D_WindowGSyncWait(fixture.m_window);
			auto const texels = fixture.ReadTexture(padded_tex->m_res.get(), 0, float_options.m_resource_state);
			Require(texels.size() == sizeof(values) && std::memcmp(texels.data(), values, sizeof(values)) == 0, "Padded source rows were not copied as logical rows");
		}

		// Any GPU validation error fails the fixture.
		fixture.CheckDebugLayer();
		std::cout << "PASS texture region update: MSAA " << samples << '\n';
	}

	// Check that caller-supplied mip levels are uploaded unchanged, and that data not matching the declared chain is rejected.
	void TextureMipDataTests(int samples)
	{
		// A 4x4 texture whose three levels have different colours, so the rendered colour shows which level the GPU sampled.
		Fixture fixture(samples);
		auto options = api::TextureOptions{};
		options.m_format = DXGI_FORMAT_R8G8B8A8_UNORM;
		options.m_resource_state = D3D12_RESOURCE_STATE_ALL_SHADER_RESOURCE;
		options.m_mips = 0;
		options.m_mip_data = TRUE;
		options.m_multisamp = {1, 0};
		options.m_t2s = {{1,0,0,0}, {0,1,0,0}, {0,0,1,0}, {0,0,0,1}};
		auto pixels = std::vector<uint32_t>{};
		pixels.insert(pixels.end(), 16, 0xFF0000FFU);
		pixels.insert(pixels.end(), 4, 0xFF00FF00U);
		pixels.insert(pixels.end(), 1, 0xFFFF0000U);
		auto texture = api::TexturePtr(View3D_TextureCreate(4, 4, pixels.data(), pixels.size() * sizeof(uint32_t), options));
		auto sampler = api::SamplerPtr(View3D_SamplerCreate(api::SamplerOptions{D3D12_FILTER_MIN_MAG_MIP_POINT, D3D12_TEXTURE_ADDRESS_MODE_WRAP, D3D12_TEXTURE_ADDRESS_MODE_WRAP, D3D12_TEXTURE_ADDRESS_MODE_WRAP, "MipData"}));
		fixture.CheckErrors();
		Require(texture != nullptr && sampler != nullptr, "Mip-data texture was not created");
		Require(View3D_TextureGetInfo(texture.get()).m_mips == 3, "Mip-data texture does not have the full chain");

		// A textured quad whose UVs span 'uv_span' across its width. A large span makes neighbouring pixels far apart in UV space,
		// so the GPU selects the smallest level; a zero span samples level 0.
		auto quad = [&](float uv_span)
		{
			// The quad matches the fixture's full-image quad, with UVs added.
			api::Vertex verts[] =
			{
				{{-45,-45,-50,1}, {}, {0, uv_span}, 0xFFFFFFFF, 0},
				{{+45,-45,-50,1}, {}, {uv_span, uv_span}, 0xFFFFFFFF, 0},
				{{+45,+45,-50,1}, {}, {uv_span, 0}, 0xFFFFFFFF, 0},
				{{-45,+45,-50,1}, {}, {0, 0}, 0xFFFFFFFF, 0},
			};
			UINT16 indices[] = {0,1,2,0,2,3};
			auto nugget = api::Nugget{};
			nugget.m_topo = api::ETopo::TriList;
			nugget.m_geom = static_cast<api::EGeom>(static_cast<int>(api::EGeom::Vert) | static_cast<int>(api::EGeom::Tex0));
			nugget.m_cull_mode = api::ECullMode::None;
			nugget.m_tint = 0xFFFFFFFF;
			auto object = View3D_ObjectCreate("MipDataQuad", 0xFFFFFFFF, 4, 6, 1, verts, indices, &nugget, GUID{});
			Require(object != nullptr, "Mip-data quad creation failed");
			fixture.m_objects.push_back(object);
			View3D_ObjectSetTexture(object, texture.get(), nullptr);
			View3D_ObjectSetSampler(object, sampler.get(), nullptr);
			View3D_WindowAddObject(fixture.m_window, object);
			fixture.CheckErrors();
		};

		// Level 0 is red and the 1x1 level is blue, as supplied, rather than generated from level 0.
		fixture.Clear();
		quad(0);
		Expect(fixture.Image(), 1, 0, 0);
		fixture.Clear();
		quad(256);
		Expect(fixture.Image(), 0, 0, 1);

		// A partial chain uses only the levels it declares.
		options.m_mips = 2;
		auto partial = api::TexturePtr(View3D_TextureCreate(4, 4, pixels.data(), 20 * sizeof(uint32_t), options));
		fixture.CheckErrors();
		Require(partial != nullptr && View3D_TextureGetInfo(partial.get()).m_mips == 2, "Partial mip-data chain was not created");

		// Data shorter or longer than the declared levels is reported rather than read past or ignored.
		options.m_mips = 0;
		auto too_short = View3D_TextureCreate(4, 4, pixels.data(), 20 * sizeof(uint32_t), options);
		auto too_long = View3D_TextureCreate(4, 2, pixels.data(), pixels.size() * sizeof(uint32_t), options);
		Require(too_short == nullptr && too_long == nullptr && fixture.m_errors.size() == 2, "Mip data of the wrong size was not rejected");
		fixture.m_errors.clear();

		// Any GPU validation error fails the fixture.
		fixture.CheckDebugLayer();
		std::cout << "PASS texture mip data: MSAA " << samples << '\n';
	}

	// Check that translucent surfaces composite in depth order regardless of add order, and that back faces are still drawn.
	void AlphaLayeringTests(int samples)
	{
		// Half-transparent red behind half-transparent green, over black: red = 0.5 * 0.5, green = 0.5.
		auto fixture = Fixture(samples);
		fixture.Quad(20, 0x80FF0000);
		fixture.Quad(10, 0x8000FF00);
		Expect(fixture.Image(), 0.25f, 0.5f, 0);

		// Reversing the add order must not change the depth-ordered result.
		fixture.Clear();
		fixture.Quad(10, 0x8000FF00);
		fixture.Quad(20, 0x80FF0000);
		Expect(fixture.Image(), 0.25f, 0.5f, 0);

		// Turn the near quad around so it faces away from the camera; a single cull-none alpha draw must still include it.
		fixture.Clear();
		fixture.Quad(20, 0x80FF0000);
		auto back = fixture.Quad(10, 0x8000FF00);
		api::Mat4x4 turned{{-1,0,0,0}, {0,1,0,0}, {0,0,-1,0}, {0,0,-20,1}};
		View3D_ObjectO2WSet(back, turned, nullptr);
		fixture.CheckErrors();
		Expect(fixture.Image(), 0.25f, 0.5f, 0);

		// Any GPU validation error fails the fixture.
		fixture.CheckDebugLayer();
		std::cout << "PASS alpha layering (" << samples << "x)\n";
	}

	// Check raster transparency and the first reflected frame as the view's optional layer payload changes.
	void AlphaReflectionTests()
	{
		// The green target is behind the camera. Only the half-transparent mirror can show it; the red layer behind the mirror is not on the reflected ray.
		auto fixture = Fixture(1);
		auto const& kbuf = fixture.m_window->m_wnd.m_alpha_kbuffer;
		Require(kbuf.m_alpha_rt_attrs == nullptr, "New window allocated transparent reflection attributes");
		auto mirror = View3D_ObjectCreateLdrA("*Plane Mirror 80000000 {*Data{90 90} *Reflectivity{1} *o2w{*pos{0 0 -50}}}", FALSE, nullptr, nullptr);
		Require(mirror != nullptr, "Transparent mirror creation failed");
		fixture.m_objects.push_back(mirror);
		View3D_WindowAddObject(fixture.m_window, mirror);
		fixture.Quad(-10, 0xFF00FF00);
		fixture.Quad(60, 0x80FF0000);
		fixture.Quad(80, 0xFF000000);
		auto raster = fixture.Image();
		Expect(raster, 0.25f, 0, 0);
		Require(kbuf.m_alpha_rt_attrs == nullptr, "Raster-only view allocated transparent reflection attributes");

		// The first frame of each mode must use exactly the backing that its consumer needs, without changing ordinary compositing.
		if (View3D_WindowRayTracingInfoGet(fixture.m_window).m_available)
		{
			// A caustics-only dispatch must accept a typed null attribute view.
			View3D_RayTracingPropertiesSet(fixture.m_window, {api::ERayTracingFeature::Caustics, 1});
			View3D_WindowRayTracingEnabledSet(fixture.m_window, TRUE);
			fixture.Image();
			Require(kbuf.m_alpha_rt_attrs == nullptr, "Caustics-only view allocated transparent reflection attributes");
			View3D_RayTracingPropertiesSet(fixture.m_window, {api::ERayTracingFeature::Reflections, 1});
			Expect(fixture.Image(), 0.25f, 0.5f, 0);
			Require(kbuf.m_alpha_rt_attrs != nullptr, "First reflected view has no layer attributes");

			// The first frame after disabling must recover the byte-identical raster image.
			View3D_WindowRayTracingEnabledSet(fixture.m_window, FALSE);
			Require(fixture.Image() == raster && kbuf.m_alpha_rt_attrs == nullptr, "Disabling reflections retained or changed transparent layers");
			View3D_WindowBackBufferSizeSet(fixture.m_window, SIZE{ImageSize + 16, ImageSize}, FALSE);
			View3D_WindowViewportSet(fixture.m_window, api::Viewport{0, 0, ImageSize + 16, ImageSize, 0, 1, ImageSize + 16, ImageSize});

			// Compare against the same caustic lighting at the new size. Only the half-transparent mirror adds the hidden target's green.
			View3D_RayTracingPropertiesSet(fixture.m_window, {api::ERayTracingFeature::Caustics, 1});
			View3D_WindowRayTracingEnabledSet(fixture.m_window, TRUE);
			auto caustics = fixture.Image();
			View3D_RayTracingPropertiesSet(fixture.m_window, {api::ERayTracingFeature::All, 1});
			int width;
			auto resized = fixture.Image(&width);
			Require(width == ImageSize + 16 && kbuf.m_alpha_rt_attrs != nullptr && kbuf.m_alpha_rt_attrs->m_dim.x == width, "Re-enabled attributes did not match the resized view");
			auto pixel = (width * (ImageSize / 2) + ImageSize / 2) * 4;
			auto reflected_green = Linear(resized[pixel + 1]) - Linear(caustics[pixel + 1]);
			if (std::abs(reflected_green - 0.5f) > 0.025f)
				throw std::runtime_error(std::format("Expected a half-strength green reflection after resize, got {} above caustics", reflected_green));
		}
		else
		{
			// Raster allocation and pixel checks still run without DXR.
			std::cout << "SKIP transparent reflected-hit checks: DXR unavailable\n";
		}
		fixture.CheckErrors();
		fixture.CheckDebugLayer();
	}

	// Check that weighted transparency is order independent, is hidden by opaque surfaces, and composites in front of or behind the K-buffer layers by depth.
	void AlphaWeightedTests(int samples)
	{
		// Mark a quad's nugget for the weighted transparency pass instead of the K-buffer.
		auto fixture = Fixture(samples);
		auto weighted = [&](float depth, unsigned colour)
		{
			auto quad = fixture.Quad(depth, colour);
			View3D_ObjectNuggetFlagsSet(quad, api::ENuggetFlag::AlphaWeighted, TRUE, nullptr, 0);
			fixture.CheckErrors();
			return quad;
		};

		// A single half-transparent weighted quad over black reveals half of the background.
		weighted(10, 0x80FF0000);
		Expect(fixture.Image(), 0.5f, 0, 0);

		// Two weighted layers multiply their reveal, in either add order.
		fixture.Clear();
		weighted(10, 0x80FF0000);
		weighted(20, 0x80FF0000);
		Expect(fixture.Image(), 0.75f, 0, 0);
		fixture.Clear();
		weighted(20, 0x80FF0000);
		weighted(10, 0x80FF0000);
		Expect(fixture.Image(), 0.75f, 0, 0);

		// An opaque surface in front hides the weighted fragments behind it.
		fixture.Clear();
		fixture.Quad(10, 0xFF0000FF);
		weighted(20, 0x80FF0000);
		Expect(fixture.Image(), 0, 0, 1);

		// A weighted quad behind a K-buffer layer is composited before that layer: red = 0.5 * 0.5, green = 0.5.
		fixture.Clear();
		weighted(20, 0x80FF0000);
		fixture.Quad(10, 0x8000FF00);
		Expect(fixture.Image(), 0.25f, 0.5f, 0);

		// A weighted quad in front of a K-buffer layer is composited after that layer: green = 0.5 * 0.5, red = 0.5.
		fixture.Clear();
		weighted(10, 0x80FF0000);
		fixture.Quad(20, 0x8000FF00);
		Expect(fixture.Image(), 0.5f, 0.25f, 0);

		// Many overlapping weighted layers keep their average colour. Their summed weights must stay within the half-float accumulation range,
		// because a saturated sum gives every channel the same value: the red and green layers here would then show yellow instead of half each.
		fixture.Clear();
		for (int i = 0; i != 64; ++i)
			weighted(10.0f + 0.01f * i, (i & 1) ? 0xF000FF00 : 0xF0FF0000);

		Expect(fixture.Image(), 0.5f, 0.5f, 0);

		// Any GPU validation error fails the fixture.
		fixture.CheckDebugLayer();
		std::cout << "PASS alpha weighted (" << samples << "x)\n";
	}

	// Check that a soft depth fades transparent fragments linearly in view depth as they approach the opaque surface behind them, in both alpha passes,
	// and that weighted fragments also fade as they approach a sorted transparent layer.
	void SoftDepthTests(int samples)
	{
		// A half-transparent red quad two units in front of an opaque blue quad. Hard intersections give red = blue = 0.5.
		auto fixture = Fixture(samples);
		fixture.Quad(20, 0xFF0000FF);
		auto glass = fixture.Quad(18, 0x80FF0000);
		Require(View3D_ObjectSoftDepthGet(glass, nullptr) == 0.0f, "New object soft depth is not zero");
		Require(View3D_ObjectSoftDepthGet(glass, "Missing") == 0.0f, "Missing selection did not return the neutral soft depth");
		Expect(fixture.Image(), 0.5f, 0, 0.5f);

		// Run the same checks in the sorted and weighted alpha passes.
		for (auto weighted : {false, true})
		{
			// Select the alpha pass, then check the hard, half-faded and beyond-range cases.
			View3D_ObjectNuggetFlagsSet(glass, api::ENuggetFlag::AlphaWeighted, weighted ? TRUE : FALSE, nullptr, 0);
			View3D_ObjectSoftDepthSet(glass, 0.0f, nullptr);
			Expect(fixture.Image(), 0.5f, 0, 0.5f);

			// Two units from the opaque surface with a soft depth of four halves the alpha: red = 0.25, blue = 0.75.
			View3D_ObjectSoftDepthSet(glass, 4.0f, nullptr);
			Require(View3D_ObjectSoftDepthGet(glass, nullptr) == 4.0f, "Soft depth did not round-trip");
			Expect(fixture.Image(), 0.25f, 0, 0.75f);

			// A soft depth shorter than the gap leaves the fragment fully visible.
			View3D_ObjectSoftDepthSet(glass, 1.0f, nullptr);
			Expect(fixture.Image(), 0.5f, 0, 0.5f);
		}

		// A weighted fragment also fades as it approaches the nearest sorted transparent layer behind it. Two units in front of a half-transparent
		// green layer with a soft depth of four halves its alpha: red = 0.25, and green = 0.5 * 0.75 = 0.375.
		fixture.Clear();
		fixture.Quad(20, 0x8000FF00);
		auto foam = fixture.Quad(18, 0x80FF0000);
		View3D_ObjectNuggetFlagsSet(foam, api::ENuggetFlag::AlphaWeighted, TRUE, nullptr, 0);
		View3D_ObjectSoftDepthSet(foam, 4.0f, nullptr);
		Expect(fixture.Image(), 0.25f, 0.375f, 0);

		// An empty pixel behind the fragment is the far plane (100), so a quad at 90 with a soft depth of 20 also fades to half.
		fixture.Clear();
		auto distant = fixture.Quad(90, 0x80FF0000);
		View3D_ObjectSoftDepthSet(distant, 20.0f, nullptr);
		Expect(fixture.Image(), 0.25f, 0, 0);

		// Any DLL or GPU validation error fails the fixture.
		fixture.CheckErrors();
		fixture.CheckDebugLayer();
		std::cout << "PASS soft depth sorted/weighted/sorted layer/far plane (" << samples << "x)\n";
	}

	// Check that an additive fraction moves weighted transparent light from the blend to an additive sum, in both weighted groups.
	void AdditiveFractionTests(int samples)
	{
		// Mark a quad's nugget for the weighted pass and give it an additive fraction.
		auto fixture = Fixture(samples);
		auto weighted = [&](float depth, unsigned colour, float fraction)
		{
			auto quad = fixture.Quad(depth, colour);
			View3D_ObjectNuggetFlagsSet(quad, api::ENuggetFlag::AlphaWeighted, TRUE, nullptr, 0);
			View3D_ObjectAdditiveFractionSet(quad, fraction, nullptr);
			fixture.CheckErrors();
			return quad;
		};

		// The fraction defaults to zero and round-trips.
		auto probe = fixture.Quad(10, 0x80FF0000);
		Require(View3D_ObjectAdditiveFractionGet(probe, nullptr) == 0.0f, "New object additive fraction is not zero");
		Require(View3D_ObjectAdditiveFractionGet(probe, "Missing") == 0.0f, "Missing selection did not return the neutral additive fraction");
		View3D_ObjectAdditiveFractionSet(probe, 0.5f, nullptr);
		Require(View3D_ObjectAdditiveFractionGet(probe, nullptr) == 0.5f, "Additive fraction did not round-trip");

		// Two purely additive half-transparent red layers sum to full red, where a normal blend averages to 0.75.
		fixture.Clear();
		weighted(10, 0x80FF0000, 1.0f);
		weighted(20, 0x80FF0000, 1.0f);
		Expect(fixture.Image(), 1.0f, 0, 0);

		// A half-additive layer over opaque blue hides only a quarter of it: blue = 0.75, red = 0.25 blended + 0.25 added.
		fixture.Clear();
		fixture.Quad(20, 0xFF0000FF);
		weighted(18, 0x80FF0000, 0.5f);
		Expect(fixture.Image(), 0.5f, 0, 0.75f);

		// Additive light behind a K-buffer layer is hidden by that layer: red = 0.5 * 0.5, green = 0.5.
		fixture.Clear();
		weighted(20, 0x80FF0000, 1.0f);
		fixture.Quad(10, 0x8000FF00);
		Expect(fixture.Image(), 0.25f, 0.5f, 0);

		// Additive light in front of a K-buffer layer is added after it: red = 0.5, green = 0.5.
		fixture.Clear();
		weighted(10, 0x80FF0000, 1.0f);
		fixture.Quad(20, 0x8000FF00);
		Expect(fixture.Image(), 0.5f, 0.5f, 0);

		// Any DLL or GPU validation error fails the fixture.
		fixture.CheckErrors();
		fixture.CheckDebugLayer();
		std::cout << "PASS additive fraction sum/partial/behind/front (" << samples << "x)\n";
	}
}

namespace pr::unittests::view3d12
{
	PRUnitTest(View3d12_ColourBlend, Extended | Serial)
	{
		render_tests::ColourBlendTests(1);
		render_tests::ColourBlendTests(4);
	}
	PRUnitTest(View3d12_AlphaLayering, Extended | Serial)
	{
		render_tests::AlphaLayeringTests(1);
		render_tests::AlphaLayeringTests(4);
	}
	PRUnitTest(View3d12_AlphaWeighted, Extended | Serial)
	{
		render_tests::AlphaWeightedTests(1);
		render_tests::AlphaWeightedTests(4);
	}
	PRUnitTest(View3d12_AlphaReflections, Extended | Serial)
	{
		render_tests::AlphaReflectionTests();
	}
	PRUnitTest(View3d12_SoftDepth, Extended | Serial)
	{
		render_tests::SoftDepthTests(1);
		render_tests::SoftDepthTests(4);
	}
	PRUnitTest(View3d12_AdditiveFraction, Extended | Serial)
	{
		render_tests::AdditiveFractionTests(1);
		render_tests::AdditiveFractionTests(4);
	}
	PRUnitTest(View3d12_EmissiveScale, Extended | Serial)
	{
		render_tests::EmissiveScaleTests(1);
		render_tests::EmissiveScaleTests(4);
	}
	PRUnitTest(View3d12_PbrTintAlpha, Extended | Serial)
	{
		render_tests::PbrTintAlphaTests(1);
		render_tests::PbrTintAlphaTests(4);
	}
	PRUnitTest(View3d12_Wetness, Extended | Serial)
	{
		render_tests::WetnessTests();
	}
	PRUnitTest(View3d12_TextureUpdateRegion, Extended | Serial)
	{
		render_tests::TextureUpdateRegionTests(1);
	}
	PRUnitTest(View3d12_TextureMipData, Extended | Serial)
	{
		render_tests::TextureMipDataTests(1);
	}
}
