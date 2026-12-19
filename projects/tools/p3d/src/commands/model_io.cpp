//**********************************************
// P3D Graphics Tool
//  Copyright (c) Rylogic Ltd 2019
//**********************************************

#include "src/forward.h"
#include "encoder/encoder.h"
#include "pr/geometry/p3d.h"
#include "pr/geometry/3ds.h"
#include "pr/geometry/stl.h"
#include "pr/geometry/obj.h"
#include "pr/geometry/gltf.h"

using namespace pr;
using namespace pr::script;
using namespace pr::geometry;

static_assert(std::is_move_constructible_v<p3d::File>);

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

	// Cook one material bitmap. Unsupported pixel layouts retain their renderer decoder, including its precision and grayscale sampling semantics.
	std::vector<uint8_t> CookBitmap(std::span<uint8_t const> encoded, p3d::Texture::EType type, bool compress, p3d::Texture::EFlags& flags)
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

		// Copy a quality-approved DDS out of the isolated, optimised encoder's allocation.
		auto block_encode = [&](uint8_t const* data, DXGI_FORMAT src_format, DXGI_FORMAT dst_format, bool normal)
		{
			// A rejected cook is not an encoder failure. Keep the existing source or packed layout instead.
			void* dds = nullptr;
			size_t size = 0;
			auto hr = EncodeMaterial(width, height, src_format, dst_format, data, normal, &dds, &size);
			Check(hr);
			auto owner = std::unique_ptr<void, decltype(&CoTaskMemFree)>(dds, CoTaskMemFree);
			auto bytes = static_cast<uint8_t const*>(dds);
			return hr == S_FALSE ? std::vector<uint8_t>{} : std::vector<uint8_t>(bytes, bytes + size);
		};

		// Colour is sampled as sRGB. Never drop a colour lane, even when it happens to be white in every texel.
		auto normal = false;
		switch (type)
		{
			case p3d::Texture::EType::Diffuse:
			case p3d::Texture::EType::Emissive:
			{
				return compress ? block_encode(reinterpret_cast<uint8_t const*>(pixels.data()), DXGI_FORMAT_R8G8B8A8_UNORM_SRGB, DXGI_FORMAT_BC7_UNORM_SRGB, false) : std::vector<uint8_t>{};
			}
			case p3d::Texture::EType::NormalMap: { normal = true; break; }
			case p3d::Texture::EType::MetallicRoughness: { break; }
			default: throw std::invalid_argument("Unknown texture cook purpose");
		}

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
		if ((white >> 24) != 255 || channels == 0 || channels == 3 || (compress && normal && !AllSet(omitted, Flag::WhiteBlue)))
		{
			// Changing normal Z is never replaced by a reconstructed component. Try XYZ BC7; if rejected, use the usual lossless packing when possible.
			if (compress)
			{
				// Full-colour numerical data must remain linear.
				auto bytes = block_encode(reinterpret_cast<uint8_t const*>(pixels.data()), DXGI_FORMAT_R8G8B8A8_UNORM, DXGI_FORMAT_BC7_UNORM, normal);
				if (!bytes.empty()) return bytes;
			}
			if ((white >> 24) != 255 || channels == 0 || channels == 3) return {};
			compress = false;
		}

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
		if (compress)
		{
			// BC4/5 store the same one or two active lanes, in exactly the same order, as the lossless DDS.
			auto bytes = block_encode(result.data() + prefix, ext.dxgiFormat, channels == 1 ? DXGI_FORMAT_BC4_UNORM : DXGI_FORMAT_BC5_UNORM, normal);
			if (!bytes.empty()) return bytes;
		}
		return result;
	}

	// Own one model conversion's material payloads. P3D stores sampling flags per use and names backings by content.
	struct MaterialImages
	{
		using Type = p3d::Texture::EType;
		using Flag = p3d::Texture::EFlags;
		static constexpr auto White = Flag::WhiteRed | Flag::WhiteGreen | Flag::WhiteBlue;
		std::filesystem::path m_source_dir, m_texture_dir, m_cache_dir;
		bool m_pack, m_compress;
		std::map<std::string, std::pair<std::string, Flag>> m_names;

		// Read the child process's opt-in settings once per imported model.
		MaterialImages(path source_dir, path texture_dir)
			:m_source_dir(std::move(source_dir)), m_texture_dir(std::move(texture_dir))
			,m_pack(Enabled(L"P3D_PACK_LINEAR_MAPS")), m_compress(Enabled(L"P3D_COMPRESS_MATERIAL_MAPS"))
		{
			// A caller-owned cache can be shared by independent model conversions without sharing their output directories.
			if (auto dir = _wgetenv(L"P3D_TEXTURE_CACHE"); m_compress && dir && *dir)
				m_cache_dir = CacheDirectory(dir);
		}

		// Resolve the cache once so reads, temporary writes and renames all address the same directory without the legacy MAX_PATH limit.
		static path CacheDirectory(path dir)
		{
			// A caller-supplied device path already uses verbatim Win32 semantics.
			auto const& name = dir.make_preferred().native();
			if (name.starts_with(LR"(\\?\)") || name.starts_with(LR"(\\.\)"))
				return dir;

			// Resolve relative paths and dot components before adding the prefix: Win32 does not resolve them inside the verbatim namespace.
			auto full = absolute(dir).lexically_normal().native();
			if (full.starts_with(LR"(\\)"))
				return LR"(\\?\UNC\)" + full.substr(2);

			return LR"(\\?\)" + full;
		}

		// Unset and zero are opt-out. Reject unknown values rather than silently changing the recipe.
		static bool Enabled(wchar_t const* variable)
		{
			// Use a bounded buffer because only a single character is valid.
			wchar_t setting[2] = {};
			auto size = GetEnvironmentVariableW(variable, setting, _countof(setting));
			if (size != 0 && (size != 1 || (setting[0] != L'1' && setting[0] != L'0')))
				throw std::runtime_error(Narrow(variable) + " must be 0 or 1");

			return size == 1 && setting[0] == L'1';
		}

		// Publish only complete payloads, even when two converter processes produce the same content at once.
		static void Publish(path const& file, std::span<uint8_t const> bytes, std::optional<uint8_t> omitted = {})
		{
			// The cache record has one additional byte for its component mapping; an empty payload records a lossless decision.
			if (!file.parent_path().empty()) create_directories(file.parent_path());
			auto stage = path(file).concat(std::format(L".{}.part", GetCurrentProcessId()));
			std::ofstream out(stage, std::ios::binary);
			if (!out.is_open())
				throw filesystem_error("Opening cooked image for writing", stage, std::error_code(errno, std::generic_category()));

			try
			{
				// Closing before the rename makes a partial write invisible to readers.
				if (omitted) out.put(char(*omitted));
				if (!bytes.empty()) out.write(reinterpret_cast<char const*>(bytes.data()), s_cast<std::streamsize>(bytes.size()));
				out.close();
				if (!out)
					throw filesystem_error("Writing cooked image", stage, std::make_error_code(std::errc::io_error));

				// A concurrent publisher may already have installed the same content-addressed file.
				if (!MoveFileExW(stage.c_str(), file.c_str(), 0))
				{
					// Preserve the Win32 failure and both filenames for any other rename error.
					auto error = GetLastError();
					if (error != ERROR_ALREADY_EXISTS && error != ERROR_FILE_EXISTS)
						throw filesystem_error("Publishing cooked image", stage, file, std::error_code(int(error), std::system_category()));
				}
			}
			catch (...)
			{
				// Preserve the original failure while discarding only this process's private staging file.
				std::error_code ec;
				remove(stage, ec);
				throw;
			}
			remove(stage);
		}

		// A pre-packed DDS retains its original swizzle. Do not treat a grayscale or arbitrary RG texture as replicated RGB.
		static std::vector<uint8_t> CookDDS(std::span<uint8_t const> data, Type type, Flag flags)
		{
			// Determine the requested GPU encoding from the *view*; the encoder checks the backing really has these source lanes.
			auto normal = type == Type::NormalMap;
			auto format = normal || type == Type::MetallicRoughness ? DXGI_FORMAT_BC7_UNORM : DXGI_FORMAT_BC7_UNORM_SRGB;
			if (AnySet(flags, White))
			{
				// BC5 normals are valid only when their original Z lane is exactly white.
				if (format != DXGI_FORMAT_BC7_UNORM || (normal && !AllSet(flags, Flag::WhiteBlue))) return {};
				switch (std::popcount(unsigned(flags & White)))
				{
					case 1: { format = DXGI_FORMAT_BC5_UNORM; break; }
					case 2: { format = DXGI_FORMAT_BC4_UNORM; break; }
					default: { return {}; }
				}
			}
			void* dds = nullptr;
			size_t size = 0;
			auto hr = EncodeMaterialDDS(data.data(), data.size(), format, normal, &dds, &size);
			Check(hr);
			auto owner = std::unique_ptr<void, decltype(&CoTaskMemFree)>(dds, CoTaskMemFree);
			auto bytes = static_cast<uint8_t const*>(dds);
			return hr == S_FALSE ? std::vector<uint8_t>{} : std::vector<uint8_t>(bytes, bytes + size);
		}

		// Extract one image or reuse a previous result for the same source, slot recipe and packed mapping.
		std::string ImageName(std::span<uint8_t const> source, std::string_view ext, Type type, Flag& flags)
		{
			// Material alpha flags and sampler choices cannot affect this recipe: all accepted colour images retain alpha exactly.
			auto colour = type == Type::Diffuse || type == Type::Emissive;
			auto linear = type == Type::NormalMap || type == Type::MetallicRoughness;
			auto hash = uint64_t(hash::HashBytes64(source.data(), source.data() + source.size()));
			auto key = std::format("dxtex211-v2-{:016x}-{}-{}{}", hash, int(colour ? Type::Diffuse : type), int(flags & White), ext);
			auto [it, first] = m_names.try_emplace(key);
			auto& [name, omitted] = it->second;
			if (first)
			{
				// Cache only encoded derivatives or rejection decisions; originals are already identified by their source bytes.
				auto bytes = source;
				std::vector<uint8_t> cooked;
				if ((m_compress && (linear || colour)) || (m_pack && linear && ext == ".png"))
				{
					// The recipe version above must change when encoder, gate, mapping or DDS layout changes.
					auto cache = m_cache_dir / (key + ".cook");
					if (!m_cache_dir.empty() && exists(cache))
					{
						// Only a complete record is published. Do not interpret an unrelated file as a cached view.
						auto record = filesys::FileSnapshot(cache);
						auto s = record.str();
						if (s.empty() || (uint8_t(s.front()) & ~uint8_t(White)) || (s.size() != 1 && !s.substr(1).starts_with("DDS ")))
							throw std::runtime_error("Invalid texture cache record: " + cache.string());

						omitted = Flag(uint8_t(s.front()));
						cooked.assign(s.begin() + 1, s.end());
					}
					else
					{
						// A bitmap has no authored mips; a DDS can carry an entire chain.
						if (ext == ".dds" && m_compress)
							cooked = CookDDS(source, type, flags);
						else if ((ext == ".png" || ext == ".jpg") && !AnySet(flags, White))
							cooked = CookBitmap(source, type, m_compress, omitted);

						if (!m_cache_dir.empty()) Publish(cache, cooked, uint8_t(omitted));
					}
				}
				if (!cooked.empty())
				{
					// Content identity follows the delivered backing, not the input or its recipe.
					bytes = cooked;
					hash = uint64_t(pr::hash::HashBytes64(bytes.data(), bytes.data() + bytes.size()));
					ext = ".dds";
				}
				name = std::format("{:016x}{}", hash, ext);
				if (!exists(m_texture_dir / name)) Publish(m_texture_dir / name, bytes);
			}
			flags |= omitted;
			return name;
		}

		// Cook a local authored reference when its bytes are available; unresolved content identifiers stay under caller ownership.
		std::string External(std::string const& uri, Type type, Flag& flags)
		{
			// External references remain untouched in the legacy extraction mode.
			if (!m_compress || uri.empty()) return uri;
			for (auto [prefix, ext] : {std::pair{"data:image/png;base64,"sv, ".png"sv}, std::pair{"data:image/jpeg;base64,"sv, ".jpg"sv}})
			{
				// glTF also permits the same embedded bitmap as a base64 data URI.
				if (!uri.starts_with(prefix)) continue;
				auto text = std::string_view(uri).substr(prefix.size());
				auto len = s_cast<unsigned>(text.size());
				auto bytes = std::vector<uint8_t>(base64::DecodeSize(len));
				base64::Decode(text.data(), len, bytes.data(), len);
				return ImageName(std::span(bytes).first(len), ext, type, flags);
			}
			if (uri.find(':') != std::string::npos || uri.starts_with("//") || uri.starts_with("\\\\")) return uri;
			auto file = m_source_dir / path(std::u8string_view(reinterpret_cast<char8_t const*>(uri.data()), uri.size()));
			auto ext = file.extension().string();
			str::LowerCase(ext);
			if (ext == ".jpeg") ext = ".jpg";
			if ((ext != ".png" && ext != ".jpg" && ext != ".dds") || !is_regular_file(file)) return uri;
			auto snap = filesys::FileSnapshot(file);
			return ImageName({reinterpret_cast<uint8_t const*>(snap.str().data()), snap.str().size()}, ext, type, flags);
		}
	};

	// Builds a p3d file from the meshes and materials emitted by the glTF reader.
	struct GltfToP3d :gltf::IReadOutput
	{
		// P3D references textures by string id rather than by embedded bytes, so images are written
		// out beside the model and named by a hash of their content. Two models that share an image
		// then name the same file, which is what allows a packaging step to store it only once.
		p3d::File& m_p3d;
		MaterialImages m_images;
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

		// The mesh node hierarchy in depth-first order (see 'gltf::MeshTree')
		struct TreeNode
		{
			m4x4 m_o2p;
			uint32_t m_mesh_id;
			int m_level;
		};
		std::vector<TreeNode> m_tree;

		// The error allowed when reducing animation frames to kinematic keys
		animation::KeyTolerance m_key_tol;

		GltfToP3d(p3d::File& out, path source_dir, path texture_dir, animation::KeyTolerance key_tol)
			:m_p3d(out)
			,m_images(std::move(source_dir), std::move(texture_dir))
			,m_mesh_index()
			,m_mat_ids()
			,m_skins()
			,m_skeletons()
			,m_tree()
			,m_key_tol(key_tol)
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

			// The byte identity names the backing; the flags belong to this use, not to the image file.
			p3d::Texture tex;
			tex.m_filepath = src.m_data.empty() ? m_images.External(src.m_uri, type, flags) : m_images.ImageName(src.m_data, ImageExtension(src.m_mime_type), type, flags);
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

		// Record the mesh node hierarchy. The meshes are nested by 'BuildHierarchy' once the skins have been resolved.
		void CreateModel(std::span<gltf::MeshTree const> mesh_tree) override
		{
			// The names are views into the reader's data, so copy what is needed
			m_tree.clear();
			for (auto const& node : mesh_tree)
				m_tree.push_back(TreeNode{ .m_o2p = node.m_o2p, .m_mesh_id = node.m_mesh_id, .m_level = node.m_level });
		}

		// Replace the flat list of created meshes with one mesh per node instance, nested like the glTF mesh nodes.
		// A mesh used by several nodes is copied for each. Meshes used by no node are not part of the scene and are dropped.
		void BuildHierarchy()
		{
			// Without a node hierarchy the meshes stay as roots with identity transforms
			if (m_tree.empty())
				return;

			// Take the meshes, which are indexed by 'm_mesh_index', and build the nested meshes from the depth-first node list
			auto flat = std::move(m_p3d.m_scene.m_meshes);
			auto i = size_t(0);
			m_p3d.m_scene.m_meshes = BuildLevel(flat, i, 0);
			if (i != m_tree.size())
				throw std::runtime_error("The glTF mesh hierarchy is not in depth-first order");
		}

		// Build the meshes for the consecutive nodes at 'level' starting at 'm_tree[i]', advancing 'i' past them and their descendants.
		p3d::MeshCont BuildLevel(p3d::MeshCont const& flat, size_t& i, int level) const
		{
			// Each node's descendants immediately follow it at deeper levels
			p3d::MeshCont meshes;
			while (i != m_tree.size() && m_tree[i].m_level == level)
			{
				auto const& node = m_tree[i++];
				auto mesh = flat[m_mesh_index.at(node.m_mesh_id)];
				mesh.m_o2p = node.m_o2p;
				mesh.m_children = BuildLevel(flat, i, level + 1);
				meshes.push_back(std::move(mesh));
			}
			return meshes;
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

		// Convert a glTF animation into a reduced set of kinematic keys
		bool CreateAnimation(gltf::Animation const& anim) override
		{
			// Skeletons are read before animations, so the driven skeleton is known
			auto skel = m_skeletons.find(anim.m_skel_id);
			if (skel == m_skeletons.end())
				throw std::runtime_error(std::format("Animation '{}' drives a skeleton that was not read", anim.m_name));

			// Map each track's bone node id to the skeleton bone index
			auto track_count = isize(anim.m_bone_map);
			p3d::Animation out;
			out.m_name = std::string(anim.m_name);
			out.m_skeleton = skel->second.m_name;
			out.m_kind = p3d::EAnimKind::Kinematic;
			out.m_frame_rate = anim.m_frame_rate;
			out.m_bone_map.reserve(track_count);
			for (auto id : anim.m_bone_map)
			{
				auto bone = skel->second.m_bone_index.find(id);
				if (bone == skel->second.m_bone_index.end() || bone->second > 0xFFFF)
					throw std::runtime_error(std::format("Animation '{}' has a track for a bone outside its skeleton", anim.m_name));

				out.m_bone_map.push_back(s_cast<uint16_t>(bone->second));
			}

			// Kinematic keys have no scale, and runtime animation ignores it, so a scaled bone cannot be represented
			for (auto const& scale : anim.m_scale)
			{
				if (!FEql(scale, v3::One()))
					throw std::runtime_error(std::format("Animation '{}' scales bones, which is not supported", anim.m_name));
			}

			// Combine the sampled channels into frame-major transforms. An empty channel holds its default value in every frame.
			// The frame count comes from the duration, as the reader samples it, so a stationary clip whose channels were all trimmed keeps its length.
			auto frame_count = s_cast<int>(std::ceil(anim.m_duration * anim.m_frame_rate)) + 1;
			if (track_count == 0)
				return true;

			assert((anim.m_rotation.empty() || isize(anim.m_rotation) == frame_count * track_count) && "Rotation channel does not match the duration");
			assert((anim.m_position.empty() || isize(anim.m_position) == frame_count * track_count) && "Position channel does not match the duration");

			std::vector<xform> samples;
			samples.reserve(frame_count * track_count);
			for (int i = 0, iend = frame_count * track_count; i != iend; ++i)
			{
				auto pos = anim.m_position.empty() ? v3::Zero() : anim.m_position[i];
				auto rot = anim.m_rotation.empty() ? quat::Identity() : anim.m_rotation[i];
				samples.push_back(xform{ pos.w1(), rot });
			}

			// Reduce the frames to the keys needed to reproduce the motion within tolerance
			auto keys = animation::BuildKinematicKeys(samples, track_count, anim.m_frame_rate, m_key_tol);
			out.m_duration = (frame_count - 1) / anim.m_frame_rate;
			out.m_key_count = keys.key_count();
			out.m_rotation = std::move(keys.m_rotation);
			out.m_ang_vel = std::move(keys.m_ang_vel);
			out.m_ang_acc = std::move(keys.m_ang_acc);
			out.m_position = std::move(keys.m_position);
			out.m_lin_vel = std::move(keys.m_lin_vel);
			out.m_lin_acc = std::move(keys.m_lin_acc);
			out.m_times = std::move(keys.m_times);
			out.m_fidxs = std::move(keys.m_frames);
			m_p3d.m_scene.m_animations.push_back(std::move(out));
			return true;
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
std::unique_ptr<p3d::File> CreateFromGLTF(std::filesystem::path const& filepath, std::filesystem::path const& texture_dir, animation::KeyTolerance key_tol)
{
	p3d::File p3d;

	// Loading by path lets the reader resolve relative buffer and image URIs in .gltf files.
	// The default error handler throws, which is what the tool wants.
	auto path_str = filepath.string();
	gltf::Scene scene(path_str.c_str());

	// Skeletons and skins are included so that rigged models keep their bind data. Animations are stored as kinematic keys.
	gltf::ReadOptions opts = {};
	opts.m_parts = gltf::EParts::Materials | gltf::EParts::Meshes | gltf::EParts::NodeHierarchy | gltf::EParts::Skins | gltf::EParts::Animation;

	// Packing requires a consumer that understands the omitted-channel flags. Only opt in for this tool process.
	GltfToP3d out(p3d, filepath.parent_path(), texture_dir, key_tol);
	scene.Read(out, opts);
	out.ResolveSkins();
	out.BuildHierarchy();

	return std::make_unique<p3d::File>(std::move(p3d));
}

// Read a P3D model and optionally cook the backing images resolved beside it.
std::unique_ptr<p3d::File> CreateFromP3D(path const& filepath, path const& texture_dir)
{
	// Unknown content ids remain available to the consumer's own resolver.
	std::ifstream src(filepath, std::ios::binary);
	auto file = std::make_unique<p3d::File>(p3d::Read(src));
	MaterialImages images(filepath.parent_path(), texture_dir);
	if (images.m_compress)
	{
		// A texture's existing sampler and omitted-channel flags survive a backing change.
		for (auto& mat : file->m_scene.m_materials)
			for (auto& tex : mat.m_textures)
				tex.m_filepath = images.External(tex.m_filepath, tex.m_type, tex.m_flags);
	}
	return file;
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
