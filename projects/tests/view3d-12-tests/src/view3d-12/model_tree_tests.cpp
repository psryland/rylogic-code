#include "forward.h"
#include "render_test_support.h"

namespace render_tests
{
	// Preserve child-local transforms under a valid zero-scale mesh parent, including intervening non-mesh nodes.
	void GltfSingularParentTests()
	{
		// Copy the mesh tree before the reader releases its source data.
		struct Output : pr::geometry::gltf::IReadOutput
		{
			std::vector<pr::geometry::gltf::MeshTree> m_tree;

			// Retain transforms and depths for independent comparison with the authored local path.
			void CreateModel(std::span<pr::geometry::gltf::MeshTree const> tree) override
			{
				// Names are source views and are not used after the scene is released.
				m_tree.assign(tree.begin(), tree.end());
			}
		} output;

		// A non-mesh root and intermediate node surround two instances of one valid triangle mesh.
		auto source = std::istringstream(R"({
			"asset":{"version":"2.0"},
			"buffers":[{"byteLength":36,"uri":"data:application/octet-stream;base64,AAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAA"}],
			"bufferViews":[{"buffer":0,"byteLength":36}],
			"accessors":[{"bufferView":0,"componentType":5126,"count":3,"type":"VEC3","min":[0,0,0],"max":[0,0,0]}],
			"meshes":[{"primitives":[{"attributes":{"POSITION":0}}]}],
			"nodes":[
				{"translation":[10,20,30],"children":[1]},
				{"mesh":0,"translation":[7,8,9],"scale":[0,2,3],"children":[2]},
				{"translation":[4,5,6],"scale":[2,3,4],"children":[3]},
				{"mesh":0,"translation":[1,2,3]}
			],
			"scenes":[{"nodes":[0]}],"scene":0
		})");
		auto scene = pr::geometry::gltf::Scene(source);
		scene.Read(output, {});

		// The child's path excludes its singular mesh parent, while the root includes the unlisted world ancestor.
		Require(output.m_tree.size() == 2 && output.m_tree[0].m_level == 0 && output.m_tree[1].m_level == 1, "glTF mesh hierarchy depths changed");
		auto root = pr::m4x4{{0,0,0,0}, {0,2,0,0}, {0,0,3,0}, {17,28,39,1}};
		auto child = pr::m4x4{{2,0,0,0}, {0,3,0,0}, {0,0,4,0}, {6,11,18,1}};
		Require(FEql(output.m_tree[0].m_o2p, root), "glTF root omitted its non-mesh ancestor transform");
		Require(FEql(output.m_tree[1].m_o2p, child), "glTF child transform depended on its singular mesh parent");
	}

	// Verify authored BC4 blocks on the GPU and skipped DDS levels across array slices on the CPU.
	void AuthoredBlockMipTests()
	{
		// A 12x8 base has six blocks, its 6x4 mip has two, and each tail level consumes one whole block.
		Fixture fixture(1);
		auto header = pr::gfx::dds::Header{.size = 124, .flags = 0xa1007, .height = 8, .width = 12, .pitchOrLinearSize = 48, .mipMapCount = 4,
			.ddspf = {.size = 32, .flags = 4, .fourCC = 0x30315844}, .caps = 0x401008};
		auto ext = pr::gfx::dds::HeaderDXT10{.dxgiFormat = DXGI_FORMAT_BC4_UNORM, .resourceDimension = D3D12_RESOURCE_DIMENSION_TEXTURE2D, .array_size = 1};
		auto bytes = std::string("DDS ", 4);
		bytes.append(reinterpret_cast<char const*>(&header), sizeof(header)).append(reinterpret_cast<char const*>(&ext), sizeof(ext));
		std::array<size_t, 4> sizes = {48, 16, 8, 8};
		std::array<std::vector<uint8_t>, 4> levels;
		for (size_t i = 0; i != levels.size(); ++i)
		{
			// Every block byte differs between levels and rows, including endpoint indices.
			for (size_t j = 0; j != sizes[i]; ++j)
				levels[i].push_back(uint8_t(i * 51 + j));

			bytes.append(reinterpret_cast<char const*>(levels[i].data()), levels[i].size());
		}

		// Exercise the exact packaged memory entry point, then read the uploaded blocks back independently from each GPU subresource.
		auto opts = api::TextureOptions{};
		opts.m_resource_state = D3D12_RESOURCE_STATE_ALL_SHADER_RESOURCE;
		opts.m_dbg_name = "AuthoredBC4";
		auto tex = api::TexturePtr(View3D_TextureCreateFromMemory(bytes.data(), bytes.size(), opts));
		fixture.CheckErrors();
		Require(tex.get() != nullptr, "DDS memory texture creation failed");
		auto desc = tex->m_res->GetDesc();
		Require(desc.MipLevels == 4 && desc.Format == DXGI_FORMAT_BC4_UNORM, "DDS metadata did not reach the resource");
		View3D_WindowGSyncWait(fixture.m_window);
		for (UINT mip = 0; mip != levels.size(); ++mip)
			Require(fixture.ReadTexture(tex->m_res.get(), mip, opts.m_resource_state) == levels[mip], "GPU block rows or mip offsets differ from DDS");

		// BC1 has the same block size as BC4 and both linear and sRGB GPU formats. One file can back both material roles.
		{
			// Keep both interpretations alive to exercise the resource store, not just the DDS decoder.
			using namespace pr::rdr12;
			auto path = std::filesystem::current_path() / std::format("view3d12-mip-colour-{}.dds", GetCurrentProcessId());
			auto cleanup = pr::Scope<void>([&] { std::error_code ec; std::filesystem::remove(path, ec); });
			ext.dxgiFormat = DXGI_FORMAT_BC1_UNORM;
			std::memcpy(bytes.data() + 4 + sizeof(header), &ext, sizeof(ext));
			std::ofstream(path, std::ios::binary).write(bytes.data(), bytes.size());
			ResourceFactory factory(*fixture.m_window->m_rdr);
			auto view = TextureDesc(AutoId, {});
			auto colour = factory.CreateTexture2D(path, view, false, EColourSpace::Srgb);
			auto linear = factory.CreateTexture2D(path, view, false, EColourSpace::Linear);
			auto reused = factory.CreateTexture2D(path, view, false, EColourSpace::Linear);
			Require(colour->m_res->GetDesc().Format == DXGI_FORMAT_BC1_UNORM_SRGB && linear->m_res->GetDesc().Format == DXGI_FORMAT_BC1_UNORM, "Disk texture cache aliased its colour spaces");
			Require(linear->m_res.get() == reused->m_res.get(), "Matching disk texture decodes did not reuse their backing");
		}

		// Both discarded leading and trailing levels must advance the byte cursor before the next array slice.
		ext.dxgiFormat = DXGI_FORMAT_BC4_UNORM;
		ext.array_size = 2;
		std::memcpy(bytes.data() + 4 + sizeof(header), &ext, sizeof(ext));
		for (auto const& level : levels)
			for (auto b : level)
				bytes.push_back(char(~b));

		auto [images, rd] = pr::rdr12::LoadDDS({reinterpret_cast<uint8_t const*>(bytes.data()), bytes.size()}, 1, false, 6);
		Require(rd.Width == 6 && rd.Height == 4 && rd.MipLevels == 1 && rd.DepthOrArraySize == 2, "Wrong selected DDS subresources");
		Require(images.size() == 2 && images[0].m_bits[0] == 51 && images[1].m_bits[0] == uint8_t(~51), "Skipped mip data reused for a retained level");
		fixture.CheckDebugLayer();
	}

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

	// A prepared model whose image was cached at preparation must still find that backing after every earlier view is deleted.
	void PreparedP3DRetainedTextureTests()
	{
		// One textured triangle, imported first through the stream API to cache its image, then through a prepared set.
		using namespace pr::geometry::p3d;
		Fixture fixture(1);
		auto hdr = pr::gfx::dds::Header{ .size = 124, .flags = 0x100f, .height = 4, .width = 4, .pitchOrLinearSize = 4,
			.ddspf = { .size = 32, .flags = 4, .fourCC = 0x30315844 }, .caps = 0x1000 };
		auto ext = pr::gfx::dds::HeaderDXT10{ .dxgiFormat = DXGI_FORMAT_R8_UNORM, .resourceDimension = D3D12_RESOURCE_DIMENSION_TEXTURE2D, .array_size = 1 };
		auto dds = std::string("DDS ", 4);
		dds.append(reinterpret_cast<char const*>(&hdr), sizeof(hdr)).append(reinterpret_cast<char const*>(&ext), sizeof(ext)).append(16, '\x80');

		File file;
		auto& mat = file.m_scene.m_materials.emplace_back("mat", pr::ColourWhite);
		mat.m_textures.emplace_back("retained.dds", Texture::EType::MetallicRoughness, Texture::EAddrMode::Wrap, Texture::EFlags::WhiteRed | Texture::EFlags::WhiteBlue);
		auto& mesh = file.m_scene.m_meshes.emplace_back("triangle");
		mesh.m_bbox = pr::BBox{ pr::v4::Origin(), pr::v4{1, 1, 0, 0} };
		mesh.m_vert.assign({ pr::v4{-1,-1,0,1}, pr::v4{1,-1,0,1}, pr::v4{0,1,0,1} });
		auto& nug = mesh.m_nugget.emplace_back(pr::geometry::ETopo::TriList, pr::geometry::EGeom::Vert, "mat", int(sizeof(uint16_t)));
		nug.m_vidx.append<uint16_t>({0,1,2});
		std::ostringstream stream(std::ios::binary);
		Write(stream, file, EFlags::Default);
		auto p3d = stream.str();

		struct Source { std::string const& data; int calls; } source{dds, 0};
		auto resolve = +[](void* ctx, char const*, size_t* size) -> uint8_t const*
		{
			// Count requests so the test can confirm that preparation found the cached backing.
			auto& src = *static_cast<Source*>(ctx);
			++src.calls;
			*size = src.data.size();
			return reinterpret_cast<uint8_t const*>(src.data.data());
		};
		auto backing = [](pr::view3d::Object obj)
		{
			// The imported model is either the object itself or its only child.
			auto node = obj->m_model != nullptr ? obj : View3D_ObjectGetChildByIndex(obj, 0);
			Require(node && node->m_model && node->m_model->m_nuggets, "Missing imported mesh");
			auto& material = static_cast<pr::rdr12::MaterialPBR const&>(*node->m_model->m_nuggets->m_material.get());
			auto tex = material.m_metallic.m_tex.m_slot.m_texture;
			return tex ? tex->m_res.get() : nullptr;
		};

		// Cache the image, then prepare while it is cached so preparation keeps the backing rather than decoding it.
		auto first = View3D_ObjectCreateP3DStream("first", ~0u, p3d.size(), p3d.data(), {&source, resolve}, nullptr);
		fixture.CheckErrors();
		Require(first != nullptr && source.calls == 1, "Failed to cache the texture");
		auto cached = backing(first);
		Require(cached != nullptr, "First import has no texture");
		auto set = View3D_P3DCreateSet(1);
		Require(set != nullptr && View3D_P3DPrepare(set, 0, p3d.size(), p3d.data(), {&source, resolve}) == nullptr, "Preparation failed");
		Require(source.calls == 1, "Preparation decoded a cached texture");

		// Deleting the last view removes the cache entry, so upload must register the retained backing again.
		View3D_ObjectDelete(first);
		auto prepared = View3D_ObjectCreatePreparedP3D(set, 0, "prepared", ~0u, GUID{});
		View3D_P3DDeleteSet(set);
		fixture.CheckErrors();
		Require(prepared != nullptr, "Prepared import failed");
		fixture.m_objects.push_back(prepared);
		Require(backing(prepared) == cached, "Prepared import lost the retained texture");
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
	PRUnitTest(View3d12_GltfSingularParent, Quick)
	{
		// Exercise the glTF reader through its public dynamic-library boundary.
		render_tests::GltfSingularParentTests();
	}

	PRUnitTest(View3d12_AuthoredBlockMips, Extended | Serial)
	{
		// Require the public upload and authored subresource selection to agree.
		render_tests::AuthoredBlockMipTests();
	}

	PRUnitTest(View3d12_PackedMaterialViews, Extended | Serial)
	{
		render_tests::PackedMaterialViewTests();
	}

	PRUnitTest(View3d12_PreparedP3DRetainedTexture, Extended | Serial)
	{
		// Preparation can outlive the views that cached its images.
		render_tests::PreparedP3DRetainedTextureTests();
	}

	PRUnitTest(View3d12_ModelTreeNames, Extended | Serial)
	{
		render_tests::ModelTreeNameTests();
	}
}
