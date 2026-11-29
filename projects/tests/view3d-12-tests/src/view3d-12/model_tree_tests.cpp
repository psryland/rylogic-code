#include "forward.h"
#include "render_test_support.h"

namespace render_tests
{
	// Compare actual P3D material views with an unpacked RGBA texture. Two different swizzles must share the RG8 backing.
	void PackedMaterialViewTests()
	{
		// Import a material with a named texture through the same stream/resolver API used by a chunk-backed game.
		using namespace pr::geometry::p3d;
		using Flag = Texture::EFlags;
		Fixture fixture(1);
		auto compare = [&](Flag omitted, int channels, bool expect_cached)
		{
			// A varied 8x8 field distinguishes the two stored bytes and makes filtered samples sensitive to lane order.
			constexpr int width = 8;
			std::array<uint32_t, width * width> original = {};
			auto format = channels == 1 ? DXGI_FORMAT_R8_UNORM : DXGI_FORMAT_R8G8_UNORM;
			auto hdr = pr::gfx::dds::Header{ .size = 124, .flags = 0x100f, .height = width, .width = width, .pitchOrLinearSize = UINT(width * channels),
				.ddspf = { .size = 32, .flags = 4, .fourCC = 0x30315844 }, .caps = 0x1000 };
			auto ext = pr::gfx::dds::HeaderDXT10{ .dxgiFormat = format, .resourceDimension = D3D12_RESOURCE_DIMENSION_TEXTURE2D, .array_size = 1 };
			auto dds = std::string("DDS ", 4);
			dds.append(reinterpret_cast<char const*>(&hdr), sizeof(hdr)).append(reinterpret_cast<char const*>(&ext), sizeof(ext));
			for (int i = 0; i != original.size(); ++i)
			{
				// Specify the three uncompressed references independently of the renderer's mapping algorithm.
				auto a = uint8_t(i * 43), b = uint8_t(i * 17 + 80);
				dds.push_back(static_cast<char>(a));
				if (channels == 2)
					dds.push_back(static_cast<char>(b));

				original[i] = channels == 1 ? (0xffff00ffu | (uint32_t(a) << 8)) : omitted == Flag::WhiteRed
					? (0xff0000ffu | (uint32_t(a) << 8) | (uint32_t(b) << 16)) : (0xffff0000u | a | (uint32_t(b) << 8));
			}

			// Keep every imported object alive so the third import must create a different view without resolving the RG8 bytes twice.
			File file;
			auto& mat = file.m_scene.m_materials.emplace_back("mat", pr::ColourWhite);
			mat.m_textures.emplace_back(channels == 1 ? "packed-r.dds" : "packed-rg.dds", Texture::EType::MetallicRoughness, Texture::EAddrMode::Wrap, omitted);
			auto& mesh = file.m_scene.m_meshes.emplace_back("triangle");
			mesh.m_bbox = pr::BBox{ pr::v4::Origin(), pr::v4{1, 1, 0, 0} };
			mesh.m_vert.assign({ pr::v4{-1,-1,0,1}, pr::v4{1,-1,0,1}, pr::v4{0,1,0,1} });
			auto& nug = mesh.m_nugget.emplace_back(pr::geometry::ETopo::TriList, pr::geometry::EGeom::Vert, "mat", int(sizeof(uint16_t)));
			nug.m_vidx.append<uint16_t>({0,1,2});
			std::ostringstream stream(std::ios::binary);
			Write(stream, file, EFlags::Default);
			struct Source { std::string const& data; int calls; } source{dds, 0};
			auto resolve = +[](void* ctx, char const*, size_t* size) -> uint8_t const*
			{
				// A cached backing must never need the source bytes again.
				auto& src = *static_cast<Source*>(ctx);
				++src.calls;
				*size = src.data.size();
				return reinterpret_cast<uint8_t const*>(src.data.data());
			};
			auto model = View3D_ObjectCreateP3DStream("packed", 0xffffffff, stream.view().size(), stream.view().data(), {&source, resolve}, nullptr);
			fixture.CheckErrors();
			Require(model != nullptr && source.calls == (expect_cached ? 0 : 1), "Unexpected packed image resolve count");
			fixture.m_objects.push_back(model);
			auto node = model->m_model != nullptr ? model : View3D_ObjectGetChildByIndex(model, 0);
			Require(node && node->m_model && node->m_model->m_nuggets, "Missing imported mesh");
			auto& material = static_cast<pr::rdr12::MaterialPBR const&>(*node->m_model->m_nuggets->m_material.get());
			auto packed = material.m_metallic.m_tex.m_slot.m_texture;
			Require(packed && packed->m_res->GetDesc().Format == format && packed->m_res->GetDesc().MipLevels == 1, "Wrong packed backing");

			// Sampling the imported view as an unlit colour exposes all four lanes independently of the PBR lighting equations.
			api::TextureOptions options = {};
			options.m_format = DXGI_FORMAT_R8G8B8A8_UNORM;
			options.m_resource_state = D3D12_RESOURCE_STATE_ALL_SHADER_RESOURCE;
			options.m_mips = 1;
			options.m_multisamp = {1, 0};
			options.m_t2s = {{1,0,0,0}, {0,1,0,0}, {0,0,1,0}, {0,0,0,1}};
			auto reference = api::TexturePtr(View3D_TextureCreate(width, width, original.data(), sizeof(original), options));
			Require(reference.get() != nullptr, "Failed to make reference texture");
			for (auto periods : {1.f, 31.f})
			{
				// The same one-level image is sampled once magnified and once minified.
				fixture.Clear();
				api::Vertex verts[] = {{{-45,-45,-50,1}, {}, {0,0}, ~0u}, {{45,-45,-50,1}, {}, {periods,0}, ~0u}, {{0,45,-50,1}, {}, {0,periods}, ~0u}};
				UINT16 indices[] = {0,1,2};
				api::Nugget draw = {};
				draw.m_topo = api::ETopo::TriList;
				draw.m_geom = api::EGeom::Vert | api::EGeom::Tex0;
				draw.m_cull_mode = api::ECullMode::None;
				draw.m_tint = ~0u;
				auto target = View3D_ObjectCreate("sample", ~0u, 3, 3, 1, verts, indices, &draw, GUID{});
				Require(target != nullptr, "Failed to make sample surface");
				fixture.m_objects.push_back(target);
				View3D_WindowAddObject(fixture.m_window, target);
				View3D_ObjectSetTexture(target, reference.get(), nullptr);
				auto expected = fixture.Image();
				Require(!std::equal(expected.begin() + (64 * ImageSize + 64) * 4, expected.begin() + (64 * ImageSize + 64) * 4 + 3, expected.begin()), "Reference surface was not drawn");
				View3D_ObjectSetTexture(target, packed.get(), nullptr);
				Require(fixture.Image() == expected, "Packed view samples differ from RGBA8");
			}
		};
		compare(Flag::WhiteRed | Flag::WhiteBlue, 1, false);
		compare(Flag::WhiteRed, 2, false);
		compare(Flag::WhiteBlue, 2, true);
		fixture.CheckDebugLayer();
	}

	// Write a P3D file containing two root meshes with the given names.
	void WriteTwoMeshP3D(std::filesystem::path const& filepath, std::string_view name0, std::string_view name1)
	{
		// Each mesh is one triangle with a single nugget, which is enough to produce a model tree node.
		using namespace pr::geometry::p3d;
		File file;
		file.m_version = Version;
		file.m_scene.m_materials.push_back(Material{ "mat", pr::ColourWhite });
		for (auto name : { name0, name1 })
		{
			Mesh mesh{ std::string(name) };
			mesh.m_bbox = pr::BBox{ pr::v4::Origin(), pr::v4{1, 1, 0, 0} };
			mesh.m_vert.assign({ pr::v4{-1, -1, 0, 1}, pr::v4{+1, -1, 0, 1}, pr::v4{0, +1, 0, 1} });

			Nugget nug{ pr::geometry::ETopo::TriList, pr::geometry::EGeom::Vert, "mat", sizeof(uint16_t) };
			nug.m_vidx.append<uint16_t>({ 0, 1, 2 });
			mesh.m_nugget.emplace_back(std::move(nug));
			file.m_scene.m_meshes.push_back(std::move(mesh));
		}

		std::ofstream out(filepath, std::ofstream::binary);
		Write(out, file, EFlags::Default);
		Require(out.good(), "Failed to write the P3D test model");
	}

	// Model tree node names must outlive the model loader's temporary source data.
	void ModelTreeNameTests()
	{
		// Load a two-root P3D model, which creates a child object per mesh named from the loader's data.
		Fixture fixture(1);
		auto filepath = std::filesystem::temp_directory_path() / std::format("view3d12-model-tree-names-{}.p3d", GetCurrentProcessId());
		WriteTwoMeshP3D(filepath, "first-part", "second-part-with-a-longer-name");
		auto script = std::format("*Model model {{ *FilePath {{\"{}\"}} }}", filepath.generic_string());
		auto model = View3D_ObjectCreateLdrA(script.c_str(), FALSE, nullptr, nullptr);
		std::filesystem::remove(filepath);
		Require(model != nullptr, "Model failed to load");
		fixture.m_objects.push_back(model);
		fixture.CheckErrors();

		// The child names are read after loading finishes, so they must be owned by the objects.
		Require(View3D_ObjectChildCount(model) == 2, "Expected one child object per root mesh");
		std::string_view expected[] = { "first-part", "second-part-with-a-longer-name" };
		for (int i = 0; i != 2; ++i)
		{
			auto name = View3D_ObjectNameGet(View3D_ObjectGetChildByIndex(model, i));
			Require(std::string_view(name.ptr, name.size) == expected[i], "Model tree child name was not preserved");
		}
		std::cout << "PASS model tree names\n";
	}
}

namespace pr::unittests::view3d12
{
	PRUnitTest(View3d12_PackedMaterialViews, Extended | Serial)
	{
		render_tests::PackedMaterialViewTests();
	}

	PRUnitTest(View3d12_ModelTreeNames, Extended | Serial)
	{
		render_tests::ModelTreeNameTests();
	}
}
