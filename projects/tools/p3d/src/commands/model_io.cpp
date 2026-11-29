//**********************************************
// P3D Graphics Tool
//  Copyright (c) Rylogic Ltd 2019
//**********************************************

#include "src/forward.h"
#include "pr/geometry/p3d.h"
#include "pr/geometry/3ds.h"
#include "pr/geometry/stl.h"
#include "pr/geometry/obj.h"
#include "pr/geometry/gltf.h"

using namespace pr;
using namespace pr::script;
using namespace pr::geometry;

static_assert(std::is_move_constructible_v<p3d::File>);

// Populate the p3d data structures from a p3d file
std::unique_ptr<p3d::File> CreateFromP3D(std::filesystem::path const& filepath)
{
	std::ifstream src(filepath, std::ifstream::binary);
	auto p3d = p3d::Read(src);
	return std::unique_ptr<p3d::File>(new p3d::File(std::move(p3d)));
}

// Populates the p3d data structures from a 3ds file
std::unique_ptr<p3d::File> CreateFrom3DS(std::filesystem::path const& filepath)
{
	// Open the 3ds file
	std::ifstream src(filepath, std::ifstream::binary);

	// Material lookup
	std::unordered_map<std::string, max_3ds::Material> mats;
	auto matlookup = [&](std::string_view name) { return mats.at(std::string(name)); };

	// Read the materials from the 3ds file and add them to a map.
	// We'll only add the materials that are actually used to the p3d scene.
	max_3ds::ReadMaterials(src, [&](max_3ds::Material const& m)
	{
		mats[m.m_name] = m;
		return false;
	});

	// Read the tri mesh objects from the 3ds file
	p3d::File p3d;
	max_3ds::ReadObjects(src, [&](max_3ds::Object const& o)
	{
		// If the object has no verts or faces, then ignore
		if (o.m_mesh.m_vert.empty() || o.m_mesh.m_face.empty())
			return false;

		// Add a mesh to the scene
		p3d.m_scene.m_meshes.emplace_back(o.m_name);
		auto& mesh = p3d.m_scene.m_meshes.back();

		// Reserve space
		mesh.m_vert.reserve(o.m_mesh.m_vert.size());
		mesh.m_diff.reserve(o.m_mesh.m_vert.size());
		mesh.m_norm.reserve(o.m_mesh.m_vert.size());
		mesh.m_tex0.reserve(o.m_mesh.m_vert.size());
		mesh.m_nugget.reserve(o.m_mesh.m_matgroup.size());

		// Bounding box / transform
		mesh.m_bbox = BBox::Reset();
		mesh.m_o2p = o.m_mesh.m_o2p;
		auto bb = [&](v4 v) { Grow(mesh.m_bbox, v); return v; };

		p3d::IdxBuf vidx(sizeof(uint16_t));
		auto mesh_geom = EGeom::Vert;

		// Get the 3ds code to extract the verts/faces/normals/nuggets
		max_3ds::CreateModel(o, matlookup,
			[&](v4 p, Colour const& c, v4 n, v2 const& t) // vertex out
			{
				mesh.add_vert({p, c, n, t});
			},
			[&](uint16_t i0, uint16_t i1, uint16_t i2) // index out
			{
				vidx.push_back<uint16_t>(i0);
				vidx.push_back<uint16_t>(i1);
				vidx.push_back<uint16_t>(i2);
			},
			[&](ETopo topo, EGeom geom, max_3ds::Material const& mat, Range<size_t>, Range<size_t>) // nugget out
			{
				mesh_geom |= geom;

				p3d::Nugget nug(topo, geom, mat.m_name);
				nug.m_vidx = std::move(vidx);
				mesh.m_nugget.emplace_back(std::move(nug));

				vidx = p3d::IdxBuf{sizeof(uint16_t)};
			});

		// Add the used materials to the p3d scene
		for (auto& nug : mesh.m_nugget)
		{
			if (pr::contains_if(p3d.m_scene.m_materials, [&](p3d::Material const& m) { return m.m_id == nug.m_mat; }))
				continue;

			// Add the material
			auto const& mat_3ds = matlookup(nug.m_mat);
			p3d.m_scene.m_materials.emplace_back(mat_3ds.m_name, mat_3ds.m_diffuse);
			auto& mat = p3d.m_scene.m_materials.back();

			// Add the texture filepaths to the material
			for (auto& tex : mat_3ds.m_textures)
			{
				// todo: translate 3ds tiling flags to p3d
				mat.m_textures.emplace_back(tex.m_filepath);
			}
		}

		// Don't stop, gimme more objects
		return false;
	});
	return std::make_unique<p3d::File>(std::move(p3d));
}

namespace
{
	// Return the nearest legacy address mode for a glTF wrap mode, so that readers which only
	// understand the single address mode still behave sensibly.
	p3d::Texture::EAddrMode ToAddrMode(ETextureWrap wrap)
	{
		switch (wrap)
		{
			case ETextureWrap::Repeat:
			{
				return p3d::Texture::EAddrMode::Wrap;
			}
			case ETextureWrap::MirroredRepeat:
			{
				return p3d::Texture::EAddrMode::Mirror;
			}
			case ETextureWrap::ClampToEdge:
			{
				return p3d::Texture::EAddrMode::Clamp;
			}
			default:
			{
				throw std::runtime_error("Unknown texture wrap mode");
			}
		}
	}

	// Convert a glTF alpha mode to the p3d equivalent
	p3d::Material::EAlphaMode ToAlphaMode(gltf::EAlphaMode mode)
	{
		switch (mode)
		{
			case gltf::EAlphaMode::Opaque:
			{
				return p3d::Material::EAlphaMode::Opaque;
			}
			case gltf::EAlphaMode::Mask:
			{
				return p3d::Material::EAlphaMode::Mask;
			}
			case gltf::EAlphaMode::Blend:
			{
				return p3d::Material::EAlphaMode::Blend;
			}
			default:
			{
				throw std::runtime_error("Unknown glTF alpha mode");
			}
		}
	}

	// Return the file extension that matches an image mime type
	char const* ImageExtension(std::string_view mime_type)
	{
		if (mime_type == "image/png") return ".png";
		if (mime_type == "image/jpeg") return ".jpg";
		if (mime_type == "image/webp") return ".webp";
		if (mime_type == "image/ktx2") return ".ktx2";
		return ".bin";
	}

	// Cook one linear material image as a single-level R8 or RG8 DDS if the omitted components are exactly opaque white.
	// Other source formats stay on their normal decoder path; converting higher precision or a grayscale view to RGBA could change its sampled values.
	std::vector<uint8_t> PackLinearPng(std::span<uint8_t const> encoded, p3d::Texture::EFlags& flags)
	{
		// Match the renderer's WIC decode without applying a colour profile, premultiplying, or reducing precision.
		InitCom com;
		RefPtr<IWICImagingFactory> wic;
		Check(CoCreateInstance(CLSID_WICImagingFactory, nullptr, CLSCTX_INPROC_SERVER, IID_PPV_ARGS(wic.address_of())));
		RefPtr<IWICStream> stream;
		Check(wic->CreateStream(stream.address_of()));
		Check(stream->InitializeFromMemory(const_cast<BYTE*>(encoded.data()), s_cast<DWORD>(encoded.size())));
		RefPtr<IWICBitmapDecoder> decoder;
		Check(wic->CreateDecoderFromStream(stream.get(), nullptr, WICDecodeMetadataCacheOnDemand, decoder.address_of()));
		RefPtr<IWICBitmapFrameDecode> frame;
		Check(decoder->GetFrame(0, frame.address_of()));
		WICPixelFormatGUID format;
		Check(frame->GetPixelFormat(&format));
		if (format != GUID_WICPixelFormat24bppBGR && format != GUID_WICPixelFormat24bppRGB && format != GUID_WICPixelFormat32bppRGBA && format != GUID_WICPixelFormat32bppBGRA)
			return {};

		// The WIC copy size is a UINT, including all four decoded bytes per pixel.
		UINT width, height;
		Check(frame->GetSize(&width, &height));
		auto count = uint64_t(width) * height;
		if (count > UINT_MAX / 4)
			return {};

		RefPtr<IWICFormatConverter> rgba;
		Check(wic->CreateFormatConverter(rgba.address_of()));
		Check(rgba->Initialize(frame.get(), GUID_WICPixelFormat32bppRGBA, WICBitmapDitherTypeErrorDiffusion, nullptr, 0, WICBitmapPaletteTypeCustom));
		auto pixels = std::vector<uint32_t>(static_cast<size_t>(count));
		Check(rgba->CopyPixels(nullptr, width * 4, static_cast<UINT>(count * 4), reinterpret_cast<BYTE*>(pixels.data())));

		// A byte survives this intersection as 255 only if it was white in every texel.
		uint32_t white = 0xffffffffu;
		for (auto pixel : pixels)
			white &= pixel;

		using Flag = p3d::Texture::EFlags;
		auto omitted = Flag::None;
		std::array<int, 3> shifts = {};
		int channels = 0;
		for (int c = 0; c != 3; ++c)
		{
			// Remaining channels keep their RGB order on disk; the sampler restores white in each omitted lane.
			constexpr Flag white_flags[] = { Flag::WhiteRed, Flag::WhiteGreen, Flag::WhiteBlue };
			if (((white >> (8 * c)) & 255) == 255)
				omitted |= white_flags[c];
			else
				shifts[channels++] = 8 * c;
		}
		if ((white >> 24) != 255 || channels == 0 || channels == 3)
			return {};

		// Use a standard DDS DX10 header. The input material path loads one mip, so no additional levels are generated or discarded.
		constexpr uint32_t magic = 0x20534444; // "DDS "
		auto header = gfx::dds::Header{
			.size = sizeof(gfx::dds::Header), .flags = 0x100f, .height = height, .width = width, .pitchOrLinearSize = width * channels,
			.ddspf = { .size = sizeof(gfx::dds::PixelFormat), .flags = 4, .fourCC = 0x30315844 }, // "DX10"
			.caps = 0x1000, // DDSCAPS_TEXTURE
		};
		auto ext = gfx::dds::HeaderDXT10{ .dxgiFormat = channels == 1 ? DXGI_FORMAT_R8_UNORM : DXGI_FORMAT_R8G8_UNORM, .resourceDimension = D3D12_RESOURCE_DIMENSION_TEXTURE2D, .array_size = 1 };
		constexpr size_t prefix = sizeof(magic) + sizeof(header) + sizeof(ext);
		auto result = std::vector<uint8_t>(prefix + pixels.size() * channels);
		auto dst = result.data();
		std::memcpy(dst, &magic, sizeof(magic)); dst += sizeof(magic);
		std::memcpy(dst, &header, sizeof(header)); dst += sizeof(header);
		std::memcpy(dst, &ext, sizeof(ext)); dst += sizeof(ext);
		for (auto pixel : pixels)
		{
			// Copy the actual source bytes, not a luminance or a reconstructed normal.
			*dst++ = static_cast<uint8_t>(pixel >> shifts[0]);
			if (channels == 2)
				*dst++ = static_cast<uint8_t>(pixel >> shifts[1]);
		}
		flags |= omitted;
		return result;
	}

	// Builds a p3d file from the meshes and materials emitted by the glTF reader.
	struct GltfToP3d :gltf::IReadOutput
	{
		// P3D references textures by string id rather than by embedded bytes, so images are written
		// out beside the model and named by a hash of their content. Two models that share an image
		// then name the same file, which is what allows a packaging step to store it only once.
		p3d::File& m_p3d;
		std::filesystem::path m_texture_dir;
		bool m_pack_linear_maps;
		std::unordered_map<uint32_t, size_t> m_mesh_index;
		std::unordered_map<uint32_t, p3d::Str16> m_mat_ids;

		// Skin influences waiting for their skeleton's bone indices
		struct PendingSkin
		{
			size_t m_mesh;
			uint32_t m_skel_id;
			std::vector<int> m_offsets;
			std::vector<uint32_t> m_bone_ids;
			std::vector<float> m_weights;
		};
		std::vector<PendingSkin> m_skins;

		// The p3d name and bone id lookup for each glTF skeleton
		struct SkeletonRef
		{
			std::string m_name;
			std::unordered_map<uint32_t, int> m_bone_index;
		};
		std::unordered_map<uint32_t, SkeletonRef> m_skeletons;

		GltfToP3d(p3d::File& out, std::filesystem::path texture_dir, bool pack_linear_maps)
			:m_p3d(out)
			,m_texture_dir(std::move(texture_dir))
			,m_pack_linear_maps(pack_linear_maps)
			,m_mesh_index()
			,m_mat_ids()
			,m_skins()
			,m_skeletons()
		{}

		// Return the p3d id for a glTF material, adding the material to the scene the first time it is seen.
		p3d::Str16 MaterialId(gltf::Material const& mat)
		{
			if (auto it = m_mat_ids.find(mat.m_mat_id); it != m_mat_ids.end())
				return it->second;

			// Str16 truncates, so a long or duplicated name has to fall back to something unique.
			auto id = p3d::Str16(mat.m_name);
			auto taken = [this, &id] { return pr::contains_if(m_mat_ids, [&id](auto const& kv) { return kv.second == id; }); };
			if (std::string_view(id).empty() || taken())
				id = p3d::Str16(std::format("mat{}", mat.m_mat_id));

			m_mat_ids[mat.m_mat_id] = id;
			m_p3d.m_scene.m_materials.emplace_back(std::string_view(id), mat.m_base_colour);

			auto& out = m_p3d.m_scene.m_materials.back();
			out.m_metallic = mat.m_metallic;
			out.m_roughness = mat.m_roughness;
			out.m_emissive = mat.m_emissive;
			out.m_alpha_mode = ToAlphaMode(mat.m_alpha_mode);
			out.m_alpha_cutoff = mat.m_alpha_cutoff;
			out.m_double_sided = mat.m_double_sided;

			// glTF normal maps use the OpenGL convention, which the p3d texture records so the renderer can sample them correctly.
			auto base_flags = mat.m_alpha_mode != gltf::EAlphaMode::Opaque ? p3d::Texture::EFlags::Alpha : p3d::Texture::EFlags::None;
			AddTexture(out, mat.m_base_colour_texture, p3d::Texture::EType::Diffuse, base_flags);
			AddTexture(out, mat.m_metallic_roughness_texture, p3d::Texture::EType::MetallicRoughness, p3d::Texture::EFlags::None);
			AddTexture(out, mat.m_emissive_texture, p3d::Texture::EType::Emissive, p3d::Texture::EFlags::None);
			AddTexture(out, mat.m_normal_texture, p3d::Texture::EType::NormalMap, p3d::Texture::EFlags::NormalGreenUp);
			return id;
		}

		// Add one texture slot to 'mat', extracting the image if the glTF file embeds it.
		void AddTexture(p3d::Material& mat, geometry::TextureRef const& src, p3d::Texture::EType type, p3d::Texture::EFlags flags)
		{
			if (!src)
				return;

			// Only linear data maps may use R8/RG8 UNORM. The same bytes used for sRGB colour must keep their separate colour view.
			auto packed = std::vector<uint8_t>{};
			if (m_pack_linear_maps && !src.m_data.empty() && src.m_mime_type == "image/png")
			{
				switch (type)
				{
					case p3d::Texture::EType::MetallicRoughness:
					case p3d::Texture::EType::NormalMap:
						packed = PackLinearPng(src.m_data, flags);
						break;
					case p3d::Texture::EType::Diffuse:
					case p3d::Texture::EType::Emissive:
						break;
					default: throw std::runtime_error("Unhandled glTF texture slot");
				}
			}

			// The byte identity names the backing; the flags belong to this use, not to the image file.
			p3d::Texture tex;
			tex.m_filepath = src.m_data.empty() ? src.m_uri : !packed.empty() ? ExtractImage(packed, ".dds") : ExtractImage(src.m_data, ImageExtension(src.m_mime_type));
			tex.m_type = type;
			tex.m_addr_mode = ToAddrMode(src.m_wrap_s);
			tex.m_flags = flags;
			tex.m_wrap_s = src.m_wrap_s;
			tex.m_wrap_t = src.m_wrap_t;
			tex.m_min_filter = src.m_min_filter;
			tex.m_mag_filter = src.m_mag_filter;
			tex.m_texcoord = src.m_texcoord;
			tex.m_scale = src.m_scale;
			tex.m_uv_transform = src.m_uv_transform;
			mat.m_textures.push_back(std::move(tex));
		}

		// Write an embedded image to the texture directory and return the id that names it.
		std::string ExtractImage(std::span<uint8_t const> data, std::string_view extension)
		{
			auto hash = s_cast<uint64_t>(hash::HashBytes64(data.data(), data.data() + data.size()));
			auto name = std::format("{:016x}{}", hash, extension);
			auto filepath = m_texture_dir / name;

			// The name is derived from the content, so an existing file is already the right image.
			if (!exists(filepath))
			{
				create_directories(m_texture_dir);
				std::ofstream out(filepath, std::ofstream::binary);
				out.exceptions(std::ios::badbit | std::ios::failbit);
				out.write(reinterpret_cast<char const*>(data.data()), s_cast<std::streamsize>(data.size()));
				out.close();
			}
			return name;
		}

		// Convert one glTF mesh into a p3d mesh
		void CreateMesh(gltf::Mesh const& mesh, std::span<gltf::Material const> materials) override
		{
			m_mesh_index[mesh.m_mesh_id] = m_p3d.m_scene.m_meshes.size();
			m_p3d.m_scene.m_meshes.emplace_back(std::string(mesh.m_name));

			auto& out = m_p3d.m_scene.m_meshes.back();
			out.m_bbox = mesh.m_bbox;
			out.m_vert.reserve(mesh.m_vbuf.size());

			for (auto const& v : mesh.m_vbuf)
				out.add_vert(p3d::FatVert(v.m_vert, v.m_colr, v.m_norm, v.m_tex0));

			// The glTF influences are one-to-one with 'm_vbuf', matching the p3d vertices. They refer to bones by node id,
			// which is resolved to bone indices once all skeletons have been read.
			if (mesh.m_skin)
			{
				m_skins.push_back(PendingSkin{
					.m_mesh = m_p3d.m_scene.m_meshes.size() - 1,
					.m_skel_id = mesh.m_skin.m_skel_id,
					.m_offsets = {mesh.m_skin.m_offsets.begin(), mesh.m_skin.m_offsets.end()},
					.m_bone_ids = {mesh.m_skin.m_bones.begin(), mesh.m_skin.m_bones.end()},
					.m_weights = {mesh.m_skin.m_weights.begin(), mesh.m_skin.m_weights.end()},
				});
			}

			// P3D nuggets own their indices, so each nugget takes a copy of its slice of the shared
			// index buffer. The glTF indices are already absolute into the vertex buffer.
			auto vcount = mesh.m_vbuf.size();
			auto idx_stride = vcount > 0xFFFF ? sizeof(uint32_t) : sizeof(uint16_t);
			out.m_nugget.reserve(mesh.m_nbuf.size());
			for (auto const& n : mesh.m_nbuf)
			{
				auto mat_id = n.m_mat_id < materials.size() ? MaterialId(materials[n.m_mat_id]) : p3d::Str16();

				p3d::Nugget nug(n.m_topo, n.m_geom, std::string_view(mat_id));
				nug.m_vidx = p3d::IdxBuf(s_cast<int>(idx_stride));
				for (auto i = n.m_irange.m_beg; i != n.m_irange.m_end; ++i)
				{
					if (idx_stride == sizeof(uint32_t))
						nug.m_vidx.push_back<uint32_t>(s_cast<uint32_t>(mesh.m_ibuf[i]));
					else
						nug.m_vidx.push_back<uint16_t>(s_cast<uint16_t>(mesh.m_ibuf[i]));
				}
				out.m_nugget.emplace_back(std::move(nug));
			}
		}

		// Apply the node transforms from the scene graph to the meshes they instance.
		void CreateModel(std::span<gltf::MeshTree const> mesh_tree) override
		{
			// Node transforms are relative to the parent node, so accumulate down the hierarchy
			// using the level of each node to know which parent it belongs to.
			pr::vector<m4x4> parent = { m4x4::Identity() };
			for (auto const& node : mesh_tree)
			{
				auto level = s_cast<size_t>(node.m_level);
				parent.resize(level + 1, m4x4::Identity());

				auto n2r = parent[level] * node.m_o2p;
				parent.push_back(n2r);

				auto it = m_mesh_index.find(node.m_mesh_id);
				if (it != m_mesh_index.end())
					m_p3d.m_scene.m_meshes[it->second].m_o2p = n2r;
			}
		}

		// Convert a glTF skeleton into a p3d skeleton
		void CreateSkeleton(gltf::Skeleton const& skel) override
		{
			// Skins refer to skeletons by name, so give unnamed or duplicate skeletons a unique name
			auto name = std::string(skel.m_name);
			auto taken = [this, &name] { return pr::contains_if(m_p3d.m_scene.m_skeletons, [&name](auto const& s) { return s.m_name == name; }); };
			if (name.empty() || taken())
				name = std::format("skel{}", skel.m_skel_id);

			// Bone data is already in depth-first order
			p3d::Skeleton out;
			out.m_name = name;
			out.m_bone_names.assign(skel.m_bone_names.begin(), skel.m_bone_names.end());
			out.m_o2bp.assign(skel.m_o2bp.begin(), skel.m_o2bp.end());
			out.m_hierarchy.reserve(skel.m_hierarchy.size());
			for (auto level : skel.m_hierarchy)
			{
				if (level < 0 || level > 255)
					throw std::runtime_error(std::format("Skeleton '{}' is deeper than 255 levels", name));

				out.m_hierarchy.push_back(s_cast<uint8_t>(level));
			}

			m_skeletons[skel.m_skel_id] = SkeletonRef{ .m_name = name, .m_bone_index = skel.BoneIndexMap() };
			m_p3d.m_scene.m_skeletons.push_back(std::move(out));
		}

		// Attach the influences of skinned meshes now that all skeletons are known
		void ResolveSkins()
		{
			for (auto const& pending : m_skins)
			{
				auto it = m_skeletons.find(pending.m_skel_id);
				if (it == m_skeletons.end())
					throw std::runtime_error(std::format("Mesh '{}' is skinned to a skeleton that was not read", m_p3d.m_scene.m_meshes[pending.m_mesh].m_name));

				// Map bone node ids to indices into the skeleton's bone list
				auto& skin = m_p3d.m_scene.m_meshes[pending.m_mesh].m_skin;
				skin.m_skeleton = it->second.m_name;
				skin.m_offsets = pending.m_offsets;
				skin.m_weights = pending.m_weights;
				skin.m_bones.reserve(pending.m_bone_ids.size());
				for (auto id : pending.m_bone_ids)
				{
					auto bone = it->second.m_bone_index.find(id);
					if (bone == it->second.m_bone_index.end() || bone->second > 0xFFFF)
						throw std::runtime_error(std::format("Skin of mesh '{}' references a bone outside its skeleton", m_p3d.m_scene.m_meshes[pending.m_mesh].m_name));

					skin.m_bones.push_back(s_cast<uint16_t>(bone->second));
				}
			}
		}
	};
}

// Populates the p3d data structures from a glTF or GLB file.
// Embedded images are written into 'texture_dir' and referenced by a content-derived id.
std::unique_ptr<p3d::File> CreateFromGLTF(std::filesystem::path const& filepath, std::filesystem::path const& texture_dir)
{
	p3d::File p3d;

	// Loading by path lets the reader resolve relative buffer and image URIs in .gltf files.
	// The default error handler throws, which is what the tool wants.
	auto path_str = filepath.string();
	gltf::Scene scene(path_str.c_str());

	// Skeletons and skins are included so that rigged models keep their bind data. Animations are not stored in P3D.
	gltf::ReadOptions opts = {};
	opts.m_parts = gltf::EParts::Materials | gltf::EParts::Meshes | gltf::EParts::NodeHierarchy | gltf::EParts::Skins;

	// Packing requires a consumer that understands the omitted-channel flags. Only opt in for this tool process.
	wchar_t setting[2] = {};
	auto size = GetEnvironmentVariableW(L"P3D_PACK_LINEAR_MAPS", setting, _countof(setting));
	if (size != 0 && (size != 1 || (setting[0] != L'1' && setting[0] != L'0')))
		throw std::runtime_error("P3D_PACK_LINEAR_MAPS must be 0 or 1");

	GltfToP3d out(p3d, texture_dir, setting[0] == L'1');
	scene.Read(out, opts);
	out.ResolveSkins();

	return std::make_unique<p3d::File>(std::move(p3d));
}

// Populates the p3d data structures from a STL file
std::unique_ptr<p3d::File> CreateFromSTL(std::filesystem::path const& filepath)
{
	std::ifstream src(filepath, std::ifstream::binary);
	stl::Options opts = {};

	p3d::File p3d;
	stl::Read(src, opts, [&](stl::Model const& o)
	{
		// Add a mesh to the scene
		p3d.m_scene.m_meshes.emplace_back(o.m_header);
		auto& mesh = p3d.m_scene.m_meshes.back();
		auto vcount = int(o.m_verts.size());

		// Bounding box
		mesh.m_bbox = BBox::Reset();
		auto bb = [&](v4 v) { Grow(mesh.m_bbox, v); return v; };

		// Copy the verts
		mesh.m_vert.reserve(vcount);
		mesh.m_norm.reserve(vcount);
		for (int i = 0; i != vcount; ++i)
		{
			mesh.m_vert.push_back(bb(o.m_verts[i]));
			mesh.m_norm.push_back(o.m_norms[i / 3]);
		}

		// Generate a single nugget
		p3d::Nugget nug = {};
		nug.m_topo = ETopo::TriList;
		nug.m_geom = EGeom::Vert | EGeom::Norm;
		nug.m_mat = "default";

		// Generate the indices
		nug.m_vidx.resize(vcount, vcount > 0xFFFF ? sizeof(uint32_t) : sizeof(uint16_t));
		auto ibuf = nug.m_vidx.begin<int>();
		for (int i = 0; vcount-- != 0;)
			*ibuf++ = i++;

		mesh.m_nugget.emplace_back(std::move(nug));

		// Generate a material
		p3d::Material mat("default", ColourWhite);
		p3d.m_scene.m_materials.push_back(mat);
	});
	return std::make_unique<p3d::File>(std::move(p3d));
}

// Populates the p3d data structures from an obj file
std::unique_ptr<p3d::File> CreateFromOBJ(std::filesystem::path const& filepath)
{
	std::ifstream src(filepath);
	obj::Options opts = {};

	p3d::File p3d;
	obj::Read(src, opts, [&](obj::Model const& o)
		{
			(void)o;
		});
	return std::make_unique<p3d::File>(std::move(p3d));
}

// Write 'p3d' as a p3d format file
void WriteP3d(std::unique_ptr<p3d::File> const& p3d, std::filesystem::path const& outfile, pr::geometry::p3d::EFlags flags)
{
	std::ofstream ofile(outfile, std::ofstream::binary);
	p3d::Write(ofile, *p3d, flags);
}

// Write 'p3d' as a cpp source file
void WriteCpp(std::unique_ptr<p3d::File> const& p3d, std::filesystem::path const& outfile, std::string indent)
{
	std::ofstream ofile(outfile);
	p3d::WriteAsCode(ofile, *p3d, indent.c_str());
}

// Write 'p3d' as ldr script
void WriteLdr(std::unique_ptr<p3d::File> const& p3d, std::filesystem::path const& outfile, std::string indent)
{
	std::ofstream ofile(outfile);
	p3d::WriteAsScript(ofile, *p3d, indent.c_str());
}
