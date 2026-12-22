//*********************************************
// View 3d
//  Copyright (c) Rylogic Ltd 2022
//*********************************************
#include "pr/view3d-12/model/model_generator.h"
#include "pr/view3d-12/model/animation.h"
#include "pr/view3d-12/model/skin.h"
#include "pr/view3d-12/model/skeleton.h"
#include "pr/view3d-12/model/model_tree.h"
#include "pr/view3d-12/model/vertex_layout.h"
#include "pr/view3d-12/material/material_pbr.h"
#include "pr/view3d-12/material/material_simple.h"
#include "pr/view3d-12/resource/resource_factory.h"
#include "pr/view3d-12/resource/resource_store.h"
#include "pr/view3d-12/resource/stock_resources.h"
#include "pr/view3d-12/sampler/sampler_desc.h"
#include "pr/view3d-12/texture/texture_desc.h"
#include "pr/view3d-12/texture/texture_2d.h"
#include "pr/view3d-12/texture/texture_loader.h"

namespace pr::rdr12
{
	using namespace ::pr::compute;

	// Implementation functions
	namespace model_generator
	{
		template <typename Material> struct MaterialTraits;

		// Bake a transform into 'cache'
		template <typename VType>
		static void BakeTransform(ModelGenerator::Cache<VType>& cache, m4x4 const& a2b)
		{
			// Apply the 'bake' transform to every vertex
			cache.m_bbox = a2b * cache.m_bbox;
			for (auto& v : cache.m_vcont)
			{
				v.m_vert = a2b * v.m_vert;
				v.m_norm = a2b * v.m_norm;
			}

			// If the transform is left handed, flip the faces
			if (Determinant(a2b.rot) < 0)
			{
				// Check each nugget for faces
				for (auto& nug : cache.m_ncont)
				{
					switch (nug.m_topo)
					{
						case ETopo::TriList:
						{
							FlipTriListFaces<VType>(cache, nug.m_irange);
							break;
						}
						case ETopo::TriStrip:
						{
							FlipTriStripFaces<VType>(cache, nug.m_irange); break;
							break;
						}
					}
				}
			}
		}

		// Flip the winding order of faces in a triangle list
		template <typename VType>
		static void FlipTriListFaces(ModelGenerator::Cache<VType>& cache, Range irange)
		{
			assert(irange.size() % 3 == 0);
			auto iptr = cache.m_icont.template begin<int64_t>();
			for (int64_t i = irange.begin(), iend = irange.end(); i != iend; i += 3)
				swap(*(iptr + 1), *(iptr + 2));
		}

		// Flip the winding order of faces in a triangle strip
		template <typename VType>
		static void FlipTriStripFaces(ModelGenerator::Cache<VType>& cache, Range irange)
		{
			assert(irange.size() % 2 == 0);
			auto iptr = cache.m_icont.template begin<int64_t>();
			for (int64_t i = irange.begin(), iend = irange.end(); i != iend; i += 2)
				swap(*(iptr + 0), *(iptr + 1));
		}

		// Generate normals for the triangle list given by index range 'irange' in 'cache'
		template <typename VType>
		static void GenerateNormals(ModelGenerator::Cache<VType>& cache, Range irange, float gen_normals)
		{
			auto iptr = cache.m_icont.template begin<int64_t>() + s_cast<ptrdiff_t>(irange.begin());

			geometry::GenerateNormals(
				isize(irange), iptr, gen_normals, isize(cache.m_vcont),
				[&](int64_t idx)
			{
				return GetP(cache.m_vcont[s_cast<size_t>(idx)]);
			},
				[&](int64_t idx, int64_t orig, v4 norm)
			{
				assert(idx <= isize(cache.m_vcont));
				if (idx == isize(cache.m_vcont)) cache.m_vcont.push_back(cache.m_vcont[orig]);
				SetN(cache.m_vcont[s_cast<size_t>(idx)], norm);
			},
				[&](int64_t i0, int64_t i1, int64_t i2)
			{
				*iptr++ = i0;
				*iptr++ = i1;
				*iptr++ = i2;
			});
		}

		struct SkinIndexRangeResult
		{
			int m_min;
			int m_max;
		};

		// Return the range of skin influence indices referenced by the model vertices.
		template <typename TVert> static SkinIndexRangeResult SkinIndexRange(std::span<TVert const> verts)
		{
			auto skin_index_range = SkinIndexRangeResult{ limits<int>::max(), limits<int>::min() };
			for (auto const& vert : verts)
			{
				skin_index_range.m_min = std::min(skin_index_range.m_min, vert.m_idx0.x);
				skin_index_range.m_max = std::max(skin_index_range.m_max, vert.m_idx0.x);
			}
			return skin_index_range.m_min <= skin_index_range.m_max ? skin_index_range : SkinIndexRangeResult{ 0, -1 };
		}

		struct SkinBoneBoundsResult
		{
			vector<int> m_bone_indices;
			vector<v4> m_spheres;
		};

		// Return conservative rest-object-space bounding spheres for the bones that influence 'verts'.
		static SkinBoneBoundsResult SkinBoneBounds(std::span<Vert const> verts, std::span<Skinfluence const> influences, m4x4 const& m2root)
		{
			auto max_bone_index = -1;
			for (auto const& influence : influences)
			{
				for (int i = 0; i != _countof(Skinfluence::m_bones); ++i)
				{
					if (influence.m_weights[i] == 0)
						continue;

					max_bone_index = std::max(max_bone_index, static_cast<int>(static_cast<uint16_t>(influence.m_bones[i])));
				}
			}

			vector<BBox> bone_bounds(max_bone_index + 1, BBox::Reset());
			for (auto const& vert : verts)
			{
				auto skin_index = vert.m_idx0.x;
				if (skin_index < 0)
					continue;

				if (skin_index >= isize(influences))
				{
					assert(false && "Vertex skin index exceeds the skin influence buffer");
					continue;
				}

				auto const& influence = influences[skin_index];
				auto pos = m2root * vert.m_vert;
				for (int i = 0; i != _countof(Skinfluence::m_bones); ++i)
				{
					if (influence.m_weights[i] == 0)
						continue;

					auto bone_index = static_cast<int>(static_cast<uint16_t>(influence.m_bones[i]));
					if (bone_index >= isize(bone_bounds))
					{
						assert(false && "Bone index exceeds the skin bone-bound buffer");
						continue;
					}

					bone_bounds[bone_index].Grow(pos);
				}
			}

			SkinBoneBoundsResult result;
			for (int bone_index = 0, bone_index_end = isize(bone_bounds); bone_index != bone_index_end; ++bone_index)
			{
				auto const& bbox = bone_bounds[bone_index];
				if (!bbox.valid())
					continue;

				auto sphere = bbox.m_centre;
				sphere.w = Length(bbox.m_radius);
				result.m_bone_indices.push_back(bone_index);
				result.m_spheres.push_back(sphere);
			}
			return result;
		}

		// Generate normals for the triangle list nuggets in 'cache'
		template <typename VType>
		static void GenerateNormals(ModelGenerator::Cache<VType>& cache, float gen_normals)
		{
			assert(gen_normals >= 0 && "Smoothing threshold must be a positive number");

			// Check each nugget for faces
			for (auto& nug : cache.m_ncont)
			{
				switch (nug.m_topo)
				{
					case ETopo::TriList:
					{
						GenerateNormals<VType>(cache, nug.m_irange, gen_normals);
						break;
					}
					case ETopo::TriStrip:
					{
						throw std::exception("Generate normals isn't supported for TriStrip");
					}
				}
			}
		}

		// Return a material's diagnostic name as a string view.
		template <typename Material>
		static std::string_view MaterialName(Material const& material)
		{
			return std::string_view(material.m_name);
		}

		// P3D materials are identified by a short id rather than a name.
		static std::string_view MaterialName(geometry::p3d::Material const& material)
		{
			return std::string_view(material.m_id);
		}

		// Return the number of keys in loader key-frame data (FBX, glTF). These loaders drop channels that hold only default values and do not report
		// a key count, so a clip with every channel dropped is treated as a single key.
		template <typename Anim>
		static int KeyCount(Anim const& anim)
		{
			// Channels hold one entry per track per key, so any non-empty channel gives the key count
			auto track_count = isize(anim.m_bone_map);
			auto count =
				!anim.m_rotation.empty() ? isize(anim.m_rotation) :
				!anim.m_position.empty() ? isize(anim.m_position) :
				!anim.m_scale.empty() ? isize(anim.m_scale) :
				track_count;

			assert(count % track_count == 0 && "Expect track length to be a multiple of the track count");
			return s_cast<int>(count / track_count);
		}

		// Return the identity of the GPU resource for an image named by 'key'.
		// The colour space is part of the identity because the same image sampled in a different colour space needs a different resource format.
		static RdrId ImageResourceId(std::span<uint8_t const> key, EColourSpace colour_space)
		{
			auto colour_space_hash = hash::HashBytes64(&colour_space, &colour_space + 1);
			return s_cast<RdrId>(hash::HashBytes64(key.data(), key.data() + key.size(), colour_space_hash));
		}

		// Return a texture that views the live GPU resource 'uri', or null when no such resource is loaded.
		static Texture2DPtr FindImageTexture(ResourceFactory& factory, RdrId uri, bool has_alpha, std::string_view name, UINT components = D3D12_DEFAULT_SHADER_4_COMPONENT_MAPPING)
		{
			// The store lock is held until the texture is created, so the resource cannot be released in between.
			ResourceStore::Access store(factory.rdr());
			if (store.FindRes(uri) == nullptr)
				return nullptr;

			return factory.CreateTexture2D(TextureDesc(AutoId, ResDesc()).uri(uri).has_alpha(has_alpha).components(components).name(name));
		}

		// Upload the authored levels with the component mapping of this material's view.
		static Texture2DPtr UploadImageTexture(ResourceFactory& factory, RdrId uri, LoadedImageResult const& image, bool has_alpha, std::string_view name, UINT components)
		{
			// The descriptor borrows its pixels only while the factory records the copy.
			auto rdesc = image.desc;
			rdesc.Data = image.images;
			rdesc.def_state(D3D12_RESOURCE_STATE_ALL_SHADER_RESOURCE);

			auto desc = TextureDesc(AutoId, rdesc)
				.uri(uri)
				.has_alpha(has_alpha)
				.components(components)
				.name(name);

			return factory.CreateTexture2D(desc);
		}

		// Decode 'data' and create the GPU resource 'uri' with a texture that views it.
		static Texture2DPtr DecodeImageTexture(ResourceFactory& factory, RdrId uri, std::span<uint8_t const> data, bool has_alpha, std::string_view name, EColourSpace colour_space, UINT components = D3D12_DEFAULT_SHADER_4_COMPONENT_MAPPING)
		{
			// Decode outside the store lock. If another thread creates the resource first, CreateTexture2D finds it and ignores the decoded data.
			auto image = LoadImageData(data, AuthoredMipLevels, false, 0, &factory.rdr().Features(), colour_space);
			return UploadImageTexture(factory, uri, image, has_alpha, name, components);
		}

		// Create a renderer texture from embedded image bytes.
		// 'colour_space' tags how the texels should be sampled (Srgb for colour textures, Linear for normal maps / scalar masks).
		// Textures with identical image bytes and colour space share one GPU resource, which is decoded and uploaded only by the first texture to use it.
		template <typename Material>
		static Texture2DPtr CreateEmbeddedTexture(ResourceFactory& factory, geometry::TextureRef const& texture, bool has_alpha, EColourSpace colour_space)
		{
			// Embedded images have no name for their content, so the bytes themselves identify the resource.
			auto uri = ImageResourceId(texture.m_data, colour_space);
			auto name = texture.name();
			if (auto existing = FindImageTexture(factory, uri, has_alpha, name))
				return existing;

			return DecodeImageTexture(factory, uri, texture.m_data, has_alpha, name, colour_space);
		}

		// Create a renderer texture from image content named by 'texture.m_content_id'.
		// Textures with the same content id and colour space share one GPU resource, and the bytes are only requested for the first texture to use it.
		// Returns null when the content is unknown so the caller can try the reference's URI instead.
		template <typename Material>
		static Texture2DPtr CreateResolvedTexture(ResourceFactory& factory, geometry::TextureRef const& texture, bool has_alpha, EColourSpace colour_space, UINT components, PreparedP3D const* prepared)
		{
			// The content id names immutable content, so a live resource for the id can be reused without requesting or hashing the bytes.
			auto id = std::span(reinterpret_cast<uint8_t const*>(texture.m_content_id.data()), texture.m_content_id.size());
			auto uri = ImageResourceId(id, colour_space);
			auto name = texture.name();
			if (auto existing = FindImageTexture(factory, uri, has_alpha, name, components))
				return existing;

			// Prepared models share the same GPU cache and view settings as synchronous imports.
			if (prepared)
			{
				// Images that were cached during preparation have no decoded pixels. Their last view may have been deleted since then, which removes the
				// URI from the store, so register the retained backing again. One store lock covers the check and the new view so no other thread can race it.
				if (auto resident = prepared->m_resident.find(uri); resident != end(prepared->m_resident))
				{
					ResourceStore::Access store(factory.rdr());
					if (store.FindRes(uri) == nullptr)
						store.Add(uri, const_cast<ID3D12Resource*>(resident->second.get()));

					return factory.CreateTexture2D(TextureDesc(AutoId, ResDesc()).uri(uri).has_alpha(has_alpha).components(components).name(name));
				}
				return UploadImageTexture(factory, uri, prepared->m_images.at(uri), has_alpha, name, components);
			}

			// Request the bytes only for the first use of the content.
			auto data = texture.m_resolve();
			if (data.empty())
				return nullptr;

			return DecodeImageTexture(factory, uri, data, has_alpha, name, colour_space, components);
		}

		// Create a renderer texture from a file path or URI.
		// 'colour_space' tags how the texels should be sampled (Srgb for colour textures, Linear for normal maps / scalar masks).
		template <typename Material>
		static Texture2DPtr CreateFileTexture(ResourceFactory& factory, geometry::TextureRef const& texture, bool has_alpha, EColourSpace colour_space, UINT components)
		{
			auto name = texture.name();
			auto desc = TextureDesc(AutoId, ResDesc())
				.has_alpha(has_alpha)
				.components(components)
				.name(name);

			return factory.CreateTexture2D(std::filesystem::path(texture.m_uri), desc, false, colour_space);
		}

		// Create a sampler matching the imported texture's sampler state.
		template <typename Material>
		static SamplerPtr CreateSampler(ResourceFactory& factory, geometry::TextureRef const& texture)
		{
			// Convert imported texture wrapping to a D3D sampler address mode.
			static auto AddressMode = [](geometry::ETextureWrap wrap) -> D3D12_TEXTURE_ADDRESS_MODE
			{
				switch (wrap)
				{
					case geometry::ETextureWrap::Repeat:
					{
						return D3D12_TEXTURE_ADDRESS_MODE_WRAP;
					}
					case geometry::ETextureWrap::ClampToEdge:
					{
						return D3D12_TEXTURE_ADDRESS_MODE_CLAMP;
					}
					case geometry::ETextureWrap::MirroredRepeat:
					{
						return D3D12_TEXTURE_ADDRESS_MODE_MIRROR;
					}
					default:
					{
						throw std::runtime_error("Unknown texture wrap mode");
					}
				}
			};

			// Convert imported texture filtering to a D3D sampler filter.
			static auto Filter = [](geometry::TextureRef const& texture) -> D3D12_FILTER
			{
				return
					texture.m_min_filter == geometry::ETextureFilter::Nearest &&
					texture.m_mag_filter == geometry::ETextureFilter::Nearest
					? D3D12_FILTER_MIN_MAG_MIP_POINT
					: D3D12_FILTER_MIN_MAG_MIP_LINEAR;
			};

			auto sdesc = SamDesc(
				AddressMode(texture.m_wrap_s),
				AddressMode(texture.m_wrap_t),
				D3D12_TEXTURE_ADDRESS_MODE_WRAP,
				Filter(texture));

			auto name = std::format("{} sampler {}", MaterialTraits<Material>::Format, texture.name());
			return factory.CreateSampler(SamplerDesc(sdesc.Id(), sdesc).name(name));
		}

		// Create a material texture slot from an imported texture reference, returning an empty slot when the texture cannot be used.
		template <typename Material>
		static materials::TextureSlot CreateTextureSlot(ResourceFactory& factory, Material const& material, std::string_view slot_name, geometry::TextureRef const& texture, materials::ETextureColourSpace colour_space, bool has_alpha, UINT components = D3D12_DEFAULT_SHADER_4_COMPONENT_MAPPING, PreparedP3D const* prepared = nullptr)
		{
			materials::TextureSlot slot = {};
			slot.m_colour_space = colour_space;
			if (!texture)
				return slot;

			// Report a non-fatal imported-texture issue.
			static auto ReportTextureIssue = [](std::string_view material_name, std::string_view slot_name, std::string_view texture_name, std::string_view reason)
			{
				auto msg = std::format("{}{} material '{}' {} texture '{}': {}\n", PR_LINK, MaterialTraits<Material>::Format, material_name, slot_name, texture_name, reason);
				OutputDebugStringA(msg.c_str());
			};

			// Validate the texture reference before trying to create a renderer texture from it.
			auto const texture_name = texture.name();
			if (auto const reason = MaterialTraits<Material>::ValidateTexture(texture); !reason.empty())
			{
				ReportTextureIssue(MaterialName(material), slot_name, texture_name, reason);
				return {};
			}

			// Try to create a renderer texture from the imported texture reference, reporting any exceptions as non-fatal issues.
			try
			{
				slot.m_texture =
					!texture.m_data.empty() ? CreateEmbeddedTexture<Material>(factory, texture, has_alpha, colour_space) :
					!texture.m_content_id.empty() && (prepared || texture.m_resolve) ? CreateResolvedTexture<Material>(factory, texture, has_alpha, colour_space, components, prepared) :
					nullptr;

				// Unknown content falls back to the reference's URI.
				if (slot.m_texture == nullptr && texture.m_data.empty() && !texture.m_uri.empty())
					slot.m_texture = CreateFileTexture<Material>(factory, texture, has_alpha, colour_space, components);

				if (slot.m_texture == nullptr)
					return {};

				slot.m_sampler = CreateSampler<Material>(factory, texture);
				slot.m_texcoord = s_cast<int>(texture.m_texcoord);
				slot.m_uv_transform = texture.m_uv_transform;
				return slot.m_sampler != nullptr ? slot : materials::TextureSlot{};
			}
			catch (std::exception const& e)
			{
				ReportTextureIssue(MaterialName(material), slot_name, texture_name, e.what());
				return {};
			}
		}

		// Fill in the standard PBR texture slots of a renderer material from imported texture references.
		// All formats describe the same set of slots, so the mapping onto the renderer material is shared.
		template <typename Material>
		static void ApplyPbrTextures(ResourceFactory& factory, MaterialPBR& material, Material const& src, geometry::TextureRef const& base, geometry::TextureRef const& metallic_roughness, geometry::TextureRef const& emissive, geometry::TextureRef const& normal, materials::ENormalMapConvention normal_convention, bool base_has_alpha,
			UINT scalar_components = D3D12_DEFAULT_SHADER_4_COMPONENT_MAPPING, UINT normal_components = D3D12_DEFAULT_SHADER_4_COMPONENT_MAPPING, PreparedP3D const* prepared = nullptr)
		{
			auto base_texture = CreateTextureSlot(factory, src, "base-colour", base, materials::ETextureColourSpace::Srgb, base_has_alpha, D3D12_DEFAULT_SHADER_4_COMPONENT_MAPPING, prepared);
			if (base_texture)
				material.base_texture(base_texture);

			// One texture supplies both scalars, with metallic in blue and roughness in green.
			auto metallic_roughness_texture = CreateTextureSlot(factory, src, "metallic-roughness", metallic_roughness, materials::ETextureColourSpace::Linear, false, scalar_components, prepared);
			if (metallic_roughness_texture)
			{
				material.metallic_texture(materials::ScalarTextureSlot{
					.m_slot = metallic_roughness_texture,
					.m_channel = materials::ETextureChannel::Blue,
				});
				material.roughness_texture(materials::ScalarTextureSlot{
					.m_slot = metallic_roughness_texture,
					.m_channel = materials::ETextureChannel::Green,
				});
			}

			auto emissive_texture = CreateTextureSlot(factory, src, "emissive", emissive, materials::ETextureColourSpace::Srgb, false, D3D12_DEFAULT_SHADER_4_COMPONENT_MAPPING, prepared);
			if (emissive_texture)
				material.emissive_texture(emissive_texture);

			auto normal_texture = CreateTextureSlot(factory, src, "normal", normal, materials::ETextureColourSpace::Linear, false, normal_components, prepared);
			if (normal_texture)
				material.normal_texture(normal_texture, normal.m_scale, materials::ENormalMapSpace::Tangent, normal_convention);
		}

		// Copy imported material properties into a renderer PBR material.
		template <typename Material>
		static void ConfigurePbrMaterial(ResourceFactory& factory, MaterialPBR& material, Material const& src)
		{
			material
				.base_colour(src.m_base_colour)
				.metallic(src.m_metallic)
				.roughness(src.m_roughness)
				.emissive(src.m_emissive)
				.two_sided(src.m_double_sided);

			MaterialTraits<Material>::ConfigureAlpha(material, src);
			MaterialTraits<Material>::ConfigureTextures(factory, material, src);
		}

		// Material specialisations
		template <> struct MaterialTraits<geometry::gltf::Material>
		{
			static constexpr std::string_view Format = "glTF";

			// Return the reason that 'texture' cannot currently be imported, or empty if it can.
			static std::string_view ValidateTexture(geometry::TextureRef const& texture)
			{
				if (texture.m_texcoord < 0)
					return "negative texture-coordinate channels are not supported";

				if (texture.m_uri.starts_with("data:"))
					return "data URI images are not currently supported";

				return {};
			}

			// Convert glTF alpha mode to the PBR material alpha mode.
			static materials::EAlphaMode AlphaMode(geometry::gltf::EAlphaMode mode)
			{
				switch (mode)
				{
					case geometry::gltf::EAlphaMode::Opaque:
					{
						return materials::EAlphaMode::Opaque;
					}
					case geometry::gltf::EAlphaMode::Mask:
					{
						return materials::EAlphaMode::Mask;
					}
					case geometry::gltf::EAlphaMode::Blend:
					{
						return materials::EAlphaMode::Blend;
					}
					default:
					{
						throw std::runtime_error("Unknown glTF alpha mode");
					}
				}
			}

			// Return true when the glTF alpha mode needs alpha from the base-colour texture.
			static bool UsesBaseTextureAlpha(geometry::gltf::EAlphaMode mode)
			{
				switch (mode)
				{
					case geometry::gltf::EAlphaMode::Opaque:
					{
						return false;
					}
					case geometry::gltf::EAlphaMode::Mask:
					case geometry::gltf::EAlphaMode::Blend:
					{
						return true;
					}
					default:
					{
						throw std::runtime_error("Unknown glTF alpha mode");
					}
				}
			}

			// Apply glTF-specific alpha handling to a renderer PBR material.
			static void ConfigureAlpha(MaterialPBR& material, geometry::gltf::Material const& src)
			{
				material.alpha_mode(AlphaMode(src.m_alpha_mode), src.m_alpha_cutoff);
			}

			// Apply glTF-specific texture slots to a renderer PBR material. glTF normal maps use the OpenGL convention.
			static void ConfigureTextures(ResourceFactory& factory, MaterialPBR& material, geometry::gltf::Material const& src)
			{
				ApplyPbrTextures(factory, material, src, src.m_base_colour_texture, src.m_metallic_roughness_texture, src.m_emissive_texture, src.m_normal_texture, materials::ENormalMapConvention::OpenGL, UsesBaseTextureAlpha(src.m_alpha_mode));
			}
		};
		template <> struct MaterialTraits<geometry::fbx::Material>
		{
			static constexpr std::string_view Format = "FBX";

			// Return the reason that 'texture' cannot currently be imported, or empty if it can.
			static std::string_view ValidateTexture(geometry::TextureRef const&)
			{
				return {};
			}

			// Apply FBX-specific alpha handling to a renderer PBR material.
			static void ConfigureAlpha(MaterialPBR& material, geometry::fbx::Material const& src)
			{
				if (src.m_base_colour.a < 1.0f)
					material.alpha_mode(materials::EAlphaMode::Blend);
			}

			// Apply FBX-specific texture slots to a renderer PBR material.
			static void ConfigureTextures(ResourceFactory& factory, MaterialPBR& material, geometry::fbx::Material const& src)
			{
				auto base_texture = CreateTextureSlot(factory, src, "base-colour", src.m_base_colour_texture, materials::ETextureColourSpace::Srgb, src.m_base_colour.a < 1.0f);
				if (base_texture)
					material.base_texture(base_texture);

				auto metallic_texture = CreateTextureSlot(factory, src, "metallic", src.m_metallic_texture, materials::ETextureColourSpace::Linear, false);
				if (metallic_texture)
				{
					material.metallic_texture(materials::ScalarTextureSlot{
						.m_slot = metallic_texture,
						.m_channel = materials::ETextureChannel::Red,
					});
				}

				auto roughness_texture = CreateTextureSlot(factory, src, "roughness", src.m_roughness_texture, materials::ETextureColourSpace::Linear, false);
				if (roughness_texture)
				{
					material.roughness_texture(materials::ScalarTextureSlot{
						.m_slot = roughness_texture,
						.m_channel = materials::ETextureChannel::Red,
					});
				}

				auto emissive_texture = CreateTextureSlot(factory, src, "emissive", src.m_emissive_texture, materials::ETextureColourSpace::Srgb, false);
				if (emissive_texture)
					material.emissive_texture(emissive_texture);

				auto normal_texture = CreateTextureSlot(factory, src, "normal", src.m_normal_texture, materials::ETextureColourSpace::Linear, false);
				if (normal_texture)
					material.normal_texture(normal_texture, src.m_normal_texture.m_scale);
			}
		};
		template <> struct MaterialTraits<geometry::p3d::Material>
		{
			static constexpr std::string_view Format = "P3D";

			// Return the reason that 'texture' cannot currently be imported, or empty if it can.
			static std::string_view ValidateTexture(geometry::TextureRef const& texture)
			{
				if (texture.m_texcoord < 0)
					return "negative texture-coordinate channels are not supported";

				return {};
			}

			// Convert a P3D alpha mode to the PBR material alpha mode.
			static materials::EAlphaMode AlphaMode(geometry::p3d::Material::EAlphaMode mode)
			{
				switch (mode)
				{
					case geometry::p3d::Material::EAlphaMode::Opaque:
					{
						return materials::EAlphaMode::Opaque;
					}
					case geometry::p3d::Material::EAlphaMode::Mask:
					{
						return materials::EAlphaMode::Mask;
					}
					case geometry::p3d::Material::EAlphaMode::Blend:
					{
						return materials::EAlphaMode::Blend;
					}
					default:
					{
						throw std::runtime_error("Unknown P3D alpha mode");
					}
				}
			}
		};

		// Convert a P3D texture into the generic imported-texture reference.
		// P3D stores an identifier rather than the image itself, so the options' resolver is given the chance to supply the bytes when the image
		// is first needed. Without a resolver, or when the resolver does not know the id, the id is treated as a file path.
		static geometry::TextureRef ToTextureRef(geometry::p3d::Texture const& tex, ModelGenerator::CreateOptions const* opts)
		{
			geometry::TextureRef ref = {};
			ref.m_name = tex.m_filepath;
			ref.m_uri = tex.m_filepath;
			ref.m_texcoord = tex.m_texcoord;
			ref.m_uv_transform = tex.m_uv_transform;
			ref.m_scale = tex.m_scale;
			ref.m_wrap_s = tex.m_wrap_s;
			ref.m_wrap_t = tex.m_wrap_t;
			ref.m_min_filter = tex.m_min_filter;
			ref.m_mag_filter = tex.m_mag_filter;

			// Defer the resolver call so images already loaded for the id are not requested again. 'opts' outlives model creation.
			if (opts != nullptr && opts->m_prepared)
			{
				// The prepared image is already indexed by this identity and the slot's colour space.
				ref.m_content_id = tex.m_filepath;
			}
			else if (opts != nullptr && opts->m_texture_resolver)
			{
				ref.m_content_id = tex.m_filepath;
				ref.m_resolve = [opts, id = tex.m_filepath]()
				{
					// Supply the bytes for this reference's content id.
					return opts->m_texture_resolver(id);
				};
			}

			return ref;
		}

		// Copy a P3D material into a renderer PBR material.
		static void ConfigureP3DMaterial(ResourceFactory& factory, MaterialPBR& material, geometry::p3d::Material const& src, ModelGenerator::CreateOptions const* opts)
		{
			using Traits = MaterialTraits<geometry::p3d::Material>;

			material
				.base_colour(src.m_diffuse)
				.metallic(src.m_metallic)
				.roughness(src.m_roughness)
				.emissive(src.m_emissive)
				.two_sided(src.m_double_sided)
				.alpha_mode(Traits::AlphaMode(src.m_alpha_mode), src.m_alpha_cutoff);

			// Textures are held in a flat list keyed by slot type rather than in named fields.
			auto slot = [&](geometry::p3d::Texture::EType type)
			{
				auto const* tex = src.find_texture(type);
				return tex != nullptr ? ToTextureRef(*tex, opts) : geometry::TextureRef{};
			};

			auto base = slot(geometry::p3d::Texture::EType::Diffuse);
			auto metallic_roughness = slot(geometry::p3d::Texture::EType::MetallicRoughness);
			auto emissive = slot(geometry::p3d::Texture::EType::Emissive);
			auto normal = slot(geometry::p3d::Texture::EType::NormalMap);
			auto const* normal_tex = src.find_texture(geometry::p3d::Texture::EType::NormalMap);
			auto normal_convention = normal_tex != nullptr && AllSet(normal_tex->m_flags, geometry::p3d::Texture::EFlags::NormalGreenUp) ? materials::ENormalMapConvention::OpenGL : materials::ENormalMapConvention::DirectX;
			// Restore omitted white channels in the SRV, including on views of an already cached backing.
			auto components = [](geometry::p3d::Texture const* tex) -> UINT
			{
				using Flag = geometry::p3d::Texture::EFlags;
				if (tex == nullptr || !AnySet(tex->m_flags, Flag::WhiteRed | Flag::WhiteGreen | Flag::WhiteBlue))
					return D3D12_DEFAULT_SHADER_4_COMPONENT_MAPPING;

				UINT next = 0;
				auto r = AllSet(tex->m_flags, Flag::WhiteRed) ? UINT(D3D12_SHADER_COMPONENT_MAPPING_FORCE_VALUE_1) : next++;
				auto g = AllSet(tex->m_flags, Flag::WhiteGreen) ? UINT(D3D12_SHADER_COMPONENT_MAPPING_FORCE_VALUE_1) : next++;
				auto b = AllSet(tex->m_flags, Flag::WhiteBlue) ? UINT(D3D12_SHADER_COMPONENT_MAPPING_FORCE_VALUE_1) : next;
				return D3D12_ENCODE_SHADER_4_COMPONENT_MAPPING(r, g, b, D3D12_SHADER_COMPONENT_MAPPING_FORCE_VALUE_1);
			};
			ApplyPbrTextures(factory, material, src, base, metallic_roughness, emissive, normal, normal_convention, src.m_alpha_mode != geometry::p3d::Material::EAlphaMode::Opaque, components(src.find_texture(geometry::p3d::Texture::EType::MetallicRoughness)), components(normal_tex), opts ? opts->m_prepared : nullptr);
		}
	}

	// Create a model from 'cache'
	template <typename VType>
	ModelPtr ModelGenerator::Create(ResourceFactory& factory, ModelGenerator::Cache<VType>& cache, ModelGenerator::CreateOptions const* opts)
	{
		// Sanity check 'cache'
		assert("No nuggets given" && !cache.m_ncont.empty());
		for (auto& nug : cache.m_ncont)
		{
			// Invalid range means "full range"
			if (nug.m_vrange == Range::Reset())
				nug.m_vrange = Range(0, cache.VCount());
			if (nug.m_irange == Range::Reset())
				nug.m_irange = Range(0, cache.ICount());

			assert("Nugget range invalid" && nug.m_vrange.begin() >= 0 && nug.m_vrange.end() <= cache.VCount());
			assert("Nugget range invalid" && nug.m_irange.begin() >= 0 && nug.m_irange.end() <= cache.ICount());
		}

		// Bake a transform into the model
		if (opts && opts->has(ModelGenerator::CreateOptions::EOptions::BakeTransform))
			model_generator::BakeTransform(cache, opts->m_bake);

		// Generate normals
		if (opts && opts->has(ModelGenerator::CreateOptions::EOptions::NormalGeneration))
			model_generator::GenerateNormals(cache, opts->m_gen_normals);

		// Create the model
		ModelDesc mdesc = ModelDesc()
			.vbuf(ResDesc::VBuf<VType>(cache.VCount(), cache.m_vcont))
			.ibuf(ResDesc::IBuf(cache.ICount(), cache.m_icont.stride(), cache.m_icont))
			.bbox(cache.m_bbox)
			.m2root(cache.m_m2root)
			.vb_streams(cache.m_scont)
			.name(cache.m_name);
		auto model = factory.CreateModel(mdesc);

		// Create the render nuggets
		for (auto& nug : cache.m_ncont)
		{
			// Use the create-option material as the generated-model default without replacing explicit nugget materials.
			if (opts != nullptr && opts->has(ModelGenerator::CreateOptions::EOptions::Material) && nug.m_material == nullptr)
				nug.mat(opts->m_material);

			// If the model geom has valid texture data but no texture..
			if (AllSet(nug.m_geom, EGeom::Tex0))
			{
				// See if the current material has a diffuse texture.
				auto const* bc = nug.mat().Component<materials::BaseColour>();
				if (bc == nullptr || bc->m_tex.m_texture == nullptr)
				{
					// Clone the material and set the fallback texture/sampler.
					RefPtr<Material> new_mat = (bc ? nug.mat() : Material::Default()).Clone();
					auto& new_bc = *new_mat->Component<materials::BaseColour>();
					new_bc.m_tex = materials::TextureSlot {
						factory.rdr().store().StockTexture(EStockTexture::White),
						factory.rdr().store().StockSampler(EStockSampler::AnisotropicWrap),
					};
					nug.mat(std::move(new_mat));
				}
			}

			// Create the nugget
			model->CreateNugget(factory, nug);
		}

		// Return the freshly minted model.
		return model;
	}
	template ModelPtr ModelGenerator::Create<Vert>(ResourceFactory& factory, ModelGenerator::Cache<Vert>& cache, ModelGenerator::CreateOptions const* opts);

	// Points/Sprites *********************************************************************
	ModelPtr ModelGenerator::Points(ResourceFactory& factory, std::span<v4 const> points, CreateOptions const* opts)
	{
		// Calculate the required buffer sizes
		auto [vcount, icount] = geometry::PointSize(isize(points));
		auto colours = opts ? opts->m_colours : std::span<Colour32 const>{};
		auto idx_stride = vcount > 0xFFFF ? isizeof<uint32_t>() : isizeof<uint16_t>();

		// Generate the geometry
		Cache cache{ vcount, icount, 0, idx_stride };
		auto vptr = cache.m_vcont.data();
		auto iptr = cache.m_icont.begin<int>();
		auto props = geometry::Points(points, colours,
			[&](v4 p, Colour32 c, v4 n, v2 t) { SetPCNT(*vptr++, p, Colour(c), n, t); },
			[&](int idx) { *iptr++ = idx; }
		);

		// Create a nugget
		cache.m_ncont.push_back(NuggetDesc(ETopo::PointList, props.m_geom).alpha_geom(props.m_has_alpha));
		cache.m_bbox = props.m_bbox;

		// Create the model
		return Create(factory, cache, opts);
	}

	// Lines ******************************************************************************
	ModelPtr ModelGenerator::Lines(ResourceFactory& factory, int num_lines, std::span<v4 const> points, CreateOptions const* opts)
	{
		// Calculate the required buffer sizes
		auto [vcount, icount] = geometry::LineSize(num_lines);
		auto colours = opts ? opts->m_colours : std::span<Colour32 const>{};
		auto idx_stride = vcount > 0xFFFF ? isizeof<uint32_t>() : isizeof<uint16_t>();

		// Generate the geometry
		Cache cache{vcount, icount, 0, idx_stride };
		auto vptr = cache.m_vcont.data();
		auto iptr = cache.m_icont.begin<int>();
		auto props = geometry::Lines(num_lines, points, colours,
			[&](v4 p, Colour32 c, auto, auto) { SetPC(*vptr++, p, Colour(c)); },
			[&](int idx) { *iptr++ = idx; }
		);

		// Create a nugget
		cache.m_ncont.push_back(NuggetDesc(ETopo::LineList, props.m_geom).alpha_geom(props.m_has_alpha));
		cache.m_bbox = props.m_bbox;

		// Create the model
		return Create(factory, cache, opts);
	}
	ModelPtr ModelGenerator::LinesD(ResourceFactory& factory, int num_lines, std::span<v4 const> points, std::span<v4 const> directions, CreateOptions const* opts)
	{
		// Calculate the required buffer sizes
		auto [vcount, icount] = geometry::LineSize(num_lines);
		auto colours = opts ? opts->m_colours : std::span<Colour32 const>{};
		auto idx_stride = vcount > 0xFFFF ? isizeof<uint32_t>() : isizeof<uint16_t>();
		assert(vcount == isize(points));
		assert(vcount == isize(directions));

		// Generate the geometry
		Cache cache{ vcount, icount, 0, idx_stride };
		auto vptr = cache.m_vcont.data();
		auto iptr = cache.m_icont.begin<int>();
		auto props = geometry::LinesD(num_lines, points.data(), directions.data(), colours,
			[&](v4 p, Colour32 c, auto, auto) { SetPC(*vptr++, p, Colour(c)); },
			[&](int idx) { *iptr++ = idx; }
		);

		// Create a nugget
		cache.m_ncont.push_back(NuggetDesc(ETopo::LineList, props.m_geom).alpha_geom(props.m_has_alpha));
		cache.m_bbox = props.m_bbox;

		// Create the model
		return Create(factory, cache, opts);
	}
	ModelPtr ModelGenerator::LineStrip(ResourceFactory& factory, int num_lines, std::span<v4 const> points, CreateOptions const* opts)
	{
		// Calculate the required buffer sizes
		auto [vcount, icount] = geometry::LineStripSize(num_lines);
		auto colours = opts ? opts->m_colours : std::span<Colour32 const>{};
		auto idx_stride = vcount > 0xFFFF ? isizeof<uint32_t>() : isizeof<uint16_t>();
		assert(vcount == isize(points));

		// Generate the geometry
		Cache cache{ vcount, icount, 0, idx_stride };
		auto vptr = cache.m_vcont.data();
		auto iptr = cache.m_icont.begin<int>();
		auto props = geometry::LinesStrip(num_lines, points.data(), colours,
			[&](v4 p, Colour32 c, auto, auto) { SetPC(*vptr++, p, Colour(c)); },
			[&](int idx) { *iptr++ = idx; }
		);

		// Create a nugget
		cache.m_ncont.push_back(NuggetDesc(ETopo::LineStrip, props.m_geom).alpha_geom(props.m_has_alpha));
		cache.m_bbox = props.m_bbox;

		// Create the model
		return Create(factory, cache, opts);
	}

	// Quad *******************************************************************************
	ModelPtr ModelGenerator::Quad(ResourceFactory& factory, CreateOptions const* opts)
	{
		v4 const verts[] = { v4{-1,-1,0,1}, v4{+1,-1,0,1}, v4{-1,+1,0,1}, v4{+1,+1,0,1} };
		return Quad(factory, 1, { &verts[0], 4 }, opts);
	}
	ModelPtr ModelGenerator::Quad(ResourceFactory& factory, int num_quads, std::span<v4 const> verts, CreateOptions const* opts)
	{
		// Calculate the required buffer sizes
		auto [vcount, icount] = geometry::QuadSize(num_quads);
		auto colours = opts ? opts->m_colours : std::span<Colour32 const>{};
		auto t2s = opts && opts->has(ModelGenerator::CreateOptions::EOptions::TextureToSurface) ? opts->m_t2s : m4x4::Identity();
		auto idx_stride = vcount > 0xFFFF ? isizeof<uint32_t>() : isizeof<uint16_t>();
		assert(vcount == isize(verts));

		// Generate the geometry
		Cache cache{ vcount, icount, 0, idx_stride };
		auto vptr = cache.m_vcont.data();
		auto iptr = cache.m_icont.begin<int>();
		auto props = geometry::Quad(num_quads, verts.data(), colours, t2s,
			[&](v4 p, Colour32 c, v4 n, v2 t) { SetPCNT(*vptr++, p, Colour(c), n, t); },
			[&](int idx) { *iptr++ = idx; }
		);

		// Create a nugget
		cache.m_ncont.push_back(NuggetDesc(ETopo::TriList, props.m_geom).alpha_geom(props.m_has_alpha));
		cache.m_bbox = props.m_bbox;

		// Create the model
		return Create(factory, cache, opts);
	}
	ModelPtr ModelGenerator::Quad(ResourceFactory& factory, v2 const& anchor, v4 quad_w, v4 quad_h, iv2 const& divisions, CreateOptions const* opts)
	{
		// Calculate the required buffer sizes
		auto [vcount, icount] = geometry::QuadSize(divisions);
		auto colour = opts && !opts->m_colours.empty() ? opts->m_colours[0] : Colour32White;
		auto t2s = opts && opts->has(ModelGenerator::CreateOptions::EOptions::TextureToSurface) ? opts->m_t2s : m4x4::Identity();
		auto idx_stride = vcount > 0xFFFF ? isizeof<uint32_t>() : isizeof<uint16_t>();

		// Generate the geometry
		Cache cache{ vcount, icount, 0, idx_stride };
		auto vptr = cache.m_vcont.data();
		auto iptr = cache.m_icont.begin<int>();
		auto props = geometry::Quad(anchor, quad_w, quad_h, divisions, colour, t2s,
			[&](v4 p, Colour32 c, v4 n, v2 t) { SetPCNT(*vptr++, p, Colour(c), n, t); },
			[&](int idx) { *iptr++ = idx; }
		);

		// Create a nugget
		cache.m_ncont.push_back(NuggetDesc(ETopo::TriList, props.m_geom).alpha_geom(props.m_has_alpha));
		cache.m_bbox = props.m_bbox;

		// Create the model
		return Create(factory, cache, opts);
	}
	ModelPtr ModelGenerator::Quad(ResourceFactory& factory, AxisId axis_id, v2 const& anchor, float width, float height, iv2 const& divisions, CreateOptions const* opts)
	{
		// Calculate the required buffer sizes
		auto [vcount, icount] = geometry::QuadSize(divisions);
		auto colour = opts && !opts->m_colours.empty() ? opts->m_colours[0] : Colour32White;
		auto t2s = opts && opts->has(ModelGenerator::CreateOptions::EOptions::TextureToSurface) ? opts->m_t2s : m4x4::Identity();
		auto idx_stride = vcount > 0xFFFF ? isizeof<uint32_t>() : isizeof<uint16_t>();

		// Generate the geometry
		Cache cache{ vcount, icount, 0, idx_stride };
		auto vptr = cache.m_vcont.data();
		auto iptr = cache.m_icont.begin<int>();
		auto props = geometry::Quad(axis_id, anchor, width, height, divisions, colour, t2s,
			[&](v4 p, Colour32 c, v4 n, v2 t) { SetPCNT(*vptr++, p, Colour(c), n, t); },
			[&](int idx) { *iptr++ = idx; }
		);

		// Create a nugget
		cache.m_ncont.push_back(NuggetDesc(ETopo::TriList, props.m_geom).alpha_geom(props.m_has_alpha));
		cache.m_bbox = props.m_bbox;

		// Create the model
		return Create(factory, cache, opts);
	}
	ModelPtr ModelGenerator::QuadStrip(ResourceFactory& factory, int num_quads, std::span<v4 const> verts, float width, std::span<v4 const> normals, CreateOptions const* opts)
	{
		// Calculate the required buffer sizes
		auto [vcount, icount] = geometry::QuadStripSize(num_quads);
		auto colours = opts ? opts->m_colours : std::span<Colour32 const>{};
		auto idx_stride = vcount > 0xFFFF ? isizeof<uint32_t>() : isizeof<uint16_t>();

		// Generate the geometry
		Cache cache{ vcount, icount, 0, idx_stride };
		auto vptr = cache.m_vcont.data();
		auto iptr = cache.m_icont.begin<int>();
		auto props = geometry::QuadStrip(num_quads, verts.data(), width, isize(normals), normals.data(), colours,
			[&](v4 p, Colour32 c, v4 n, v2 t) { SetPCNT(*vptr++, p, Colour(c), n, t); },
			[&](int idx) { *iptr++ = idx; }
		);

		// Create a nugget
		cache.m_ncont.push_back(NuggetDesc(ETopo::TriStrip, props.m_geom).alpha_geom(props.m_has_alpha));
		cache.m_bbox = props.m_bbox;

		// Create the model
		return Create(factory, cache, opts);
	}
	ModelPtr ModelGenerator::QuadPatch(ResourceFactory& factory, int dimx, int dimy, CreateOptions const* opts)
	{
		// Calculate the required buffer sizes
		auto [vcount, icount] = geometry::QuadPatchSize(dimx, dimy);
		auto idx_stride = vcount > 0xFFFF ? isizeof<uint32_t>() : isizeof<uint16_t>();

		// Generate the geometry
		Cache cache{ vcount, icount, 0, idx_stride };
		auto vptr = cache.m_vcont.data();
		auto iptr = cache.m_icont.begin<int>();
		auto props = geometry::QuadPatch(dimx, dimy,
			[&](v4 p, Colour32 c, v4 n, v2 t) { SetPCNT(*vptr++, p, Colour(c), n, t); },
			[&](int idx) { *iptr++ = idx; }
		);

		// Create a nugget
		cache.m_ncont.push_back(NuggetDesc(ETopo::TriStrip, props.m_geom).alpha_geom(props.m_has_alpha));
		cache.m_bbox = props.m_bbox;

		// Create the model
		return Create(factory, cache, opts);
	}

	// Shape2d ****************************************************************************
	ModelPtr ModelGenerator::Ellipse(ResourceFactory& factory, float dimx, float dimy, bool solid, int facets, CreateOptions const* opts)
	{
		// A single ellipse is just the degenerate case of the multi-ellipse model
		geometry::EllipseShape shape = { .dimx = dimx, .dimy = dimy };
		return Ellipse(factory, std::span<geometry::EllipseShape const>{ &shape, 1 }, solid, facets, opts);
	}
	ModelPtr ModelGenerator::Ellipse(ResourceFactory& factory, std::span<geometry::EllipseShape const> shapes, bool solid, int facets, CreateOptions const* opts)
	{
		// Calculate the required buffer sizes. The ellipses share a single strip-topology nugget and are
		// separated by a strip-cut (primitive restart) index, which EllipseSize accounts for.
		auto [vcount, icount] = geometry::EllipseSize(shapes, solid, facets);
		auto colour = opts && !opts->m_colours.empty() ? opts->m_colours[0] : Colour32White;
		auto idx_stride = vcount > 0xFFFF ? isizeof<uint32_t>() : isizeof<uint16_t>();

		// Generate the geometry. The index buffer is pre-sized (including its strip-cut slots) and filled
		// positionally; the geometry function signals a strip-cut by passing -1 to the index callback.
		Cache cache{ vcount, icount, 0, idx_stride };
		auto vptr = cache.m_vcont.data();
		int64_t ipos = 0;
		auto props = geometry::Ellipse(shapes, solid, facets, colour,
			[&](v4 p, Colour32 c, v4 n, v2 t) { SetPCNT(*vptr++, p, Colour(c), n, t); },
			[&](int idx)
			{
				if (idx < 0)
					cache.m_icont.set_strip_cut(ipos);
				else
					cache.m_icont[ipos] = idx;

				++ipos;
			}
		);

		// Create a nugget
		cache.m_ncont.push_back(NuggetDesc(solid ? ETopo::TriStrip : ETopo::LineStrip, props.m_geom).alpha_geom(props.m_has_alpha));
		cache.m_bbox = props.m_bbox;

		// Create the model
		return Create(factory, cache, opts);
	}
	ModelPtr ModelGenerator::Pie(ResourceFactory& factory, geometry::Wedge wedge, bool solid, int facets, CreateOptions const* opts)
	{
		// A single wedge is just the degenerate case of the multi-wedge pie
		return Pie(factory, std::span<geometry::Wedge const>{ &wedge, 1 }, solid, facets, opts);
	}
	ModelPtr ModelGenerator::Pie(ResourceFactory& factory, std::span<geometry::Wedge const> wedges, bool solid, int facets, CreateOptions const* opts)
	{
		// Calculate the required buffer sizes. The wedges share a single strip-topology nugget and are
		// separated by a strip-cut (primitive restart) index, which PieSize accounts for.
		auto [vcount, icount] = geometry::PieSize(wedges, solid, facets);
		auto colour = opts && !opts->m_colours.empty() ? opts->m_colours[0] : Colour32White;
		auto idx_stride = vcount > 0xFFFF ? isizeof<uint32_t>() : isizeof<uint16_t>();

		// Generate the geometry. The index buffer is pre-sized (including its strip-cut slots) and filled
		// positionally; the geometry function signals a strip-cut by passing -1 to the index callback.
		Cache cache{ vcount, icount, 0, idx_stride };
		auto vptr = cache.m_vcont.data();
		int64_t ipos = 0;
		auto props = geometry::Pie(wedges, solid, facets, colour,
			[&](v4 p, Colour32 c, v4 n, v2 t) { SetPCNT(*vptr++, p, Colour(c), n, t); },
			[&](int idx)
			{
				if (idx < 0)
					cache.m_icont.set_strip_cut(ipos);
				else
					cache.m_icont[ipos] = idx;

				++ipos;
			}
		);

		// Create a nugget
		cache.m_ncont.push_back(NuggetDesc(solid ? ETopo::TriStrip : ETopo::LineStrip, props.m_geom).alpha_geom(props.m_has_alpha));
		cache.m_bbox = props.m_bbox;

		// Create the model
		return Create(factory, cache, opts);
	}
	ModelPtr ModelGenerator::RoundedRectangle(ResourceFactory& factory, float dimx, float dimy, float corner_radius, bool solid, int facets, CreateOptions const* opts)
	{
		// A single rectangle is just the degenerate case of the multi-rectangle model
		geometry::RectShape shape = { .dimx = dimx, .dimy = dimy };
		return RoundedRectangle(factory, std::span<geometry::RectShape const>{ &shape, 1 }, corner_radius, solid, facets, opts);
	}
	ModelPtr ModelGenerator::RoundedRectangle(ResourceFactory& factory, std::span<geometry::RectShape const> shapes, float corner_radius, bool solid, int facets, CreateOptions const* opts)
	{
		// Calculate the required buffer sizes. The rectangles share a single strip-topology nugget and are
		// separated by a strip-cut (primitive restart) index, which RoundedRectangleSize accounts for.
		auto [vcount, icount] = geometry::RoundedRectangleSize(shapes, solid, corner_radius, facets);
		auto colour = opts && !opts->m_colours.empty() ? opts->m_colours[0] : Colour32White;
		auto idx_stride = vcount > 0xFFFF ? isizeof<uint32_t>() : isizeof<uint16_t>();

		// Generate the geometry. The index buffer is pre-sized (including its strip-cut slots) and filled
		// positionally; the geometry function signals a strip-cut by passing -1 to the index callback.
		Cache cache{ vcount, icount, 0, idx_stride };
		auto vptr = cache.m_vcont.data();
		int64_t ipos = 0;
		auto props = geometry::RoundedRectangle(shapes, solid, corner_radius, facets, colour,
			[&](v4 p, Colour32 c, v4 n, v2 t) { SetPCNT(*vptr++, p, Colour(c), n, t); },
			[&](int idx)
			{
				if (idx < 0)
					cache.m_icont.set_strip_cut(ipos);
				else
					cache.m_icont[ipos] = idx;

				++ipos;
			}
		);

		// Create a nugget
		cache.m_ncont.push_back(NuggetDesc(solid ? ETopo::TriStrip : ETopo::LineStrip, props.m_geom).alpha_geom(props.m_has_alpha));
		cache.m_bbox = props.m_bbox;

		// Create the model
		return Create(factory, cache, opts);
	}
	ModelPtr ModelGenerator::Polygon(ResourceFactory& factory, std::span<v2 const> points, bool solid, CreateOptions const* opts)
	{
		// A single polygon is just the degenerate case of the multi-polygon model. The flat colour list in
		// 'opts' applies to this one polygon.
		auto colours = opts ? opts->m_colours : std::span<Colour32 const>{};
		std::span<v2 const> polys[] = { points };
		std::span<Colour32 const> poly_colours[] = { colours };
		return Polygon(factory, polys, solid, poly_colours, opts);
	}
	ModelPtr ModelGenerator::Polygon(ResourceFactory& factory, std::span<std::span<v2 const> const> polys, bool solid, std::span<std::span<Colour32 const> const> colours, CreateOptions const* opts)
	{
		// Calculate the required buffer sizes. Solid polygons are concatenated triangle lists in one nugget.
		// Wireframe polygons are closed line-strips joined by strip-cut (primitive restart) indices, which
		// PolygonSize accounts for.
		auto [vcount, icount] = geometry::PolygonSize(polys, solid);
		auto idx_stride = vcount > 0xFFFF ? isizeof<uint32_t>() : isizeof<uint16_t>();

		// Generate the geometry. The index buffer is pre-sized (including any strip-cut slots) and filled
		// positionally; the geometry function signals a strip-cut by passing -1 to the index callback.
		Cache cache{ vcount, icount, 0, idx_stride };
		auto vptr = cache.m_vcont.data();
		int64_t ipos = 0;
		auto props = geometry::Polygon(polys, solid, colours,
			[&](v4 p, Colour32 c, v4 n, v2 t) { SetPCNT(*vptr++, p, Colour(c), n, t); },
			[&](int idx)
			{
				if (idx < 0)
					cache.m_icont.set_strip_cut(ipos);
				else
					cache.m_icont[ipos] = idx;

				++ipos;
			}
		);

		// Create a nugget
		cache.m_ncont.push_back(NuggetDesc(solid ? ETopo::TriList : ETopo::LineStrip, props.m_geom).alpha_geom(props.m_has_alpha));
		cache.m_bbox = props.m_bbox;

		// Create the model
		return Create(factory, cache, opts);
	}

	// Boxes ******************************************************************************
	ModelPtr ModelGenerator::Box(ResourceFactory& factory, float rad, CreateOptions const* opts)
	{
		return Box(factory, v4(rad), opts);
	}
	ModelPtr ModelGenerator::Box(ResourceFactory& factory, v4 rad, CreateOptions const* opts)
	{
		// Calculate the required buffer sizes
		auto [vcount, icount] = geometry::BoxSize(1);
		auto colour = opts && !opts->m_colours.empty() ? opts->m_colours[0] : Colour32White;

		// Generate the geometry
		Cache cache{vcount, icount, 0, sizeof(uint16_t)};
		auto vptr = cache.m_vcont.data();
		auto iptr = cache.m_icont.data<uint16_t>();
		auto props = geometry::Box(rad, m4x4::Identity(), colour,
			[&](v4 p, Colour32 c, v4 n, v2 t) { SetPCNT(*vptr++, p, Colour(c), n, t); },
			[&](int idx) { *iptr++ = s_cast<uint16_t>(idx); }
		);

		// Create a nugget
		cache.m_ncont.push_back(NuggetDesc(ETopo::TriList, props.m_geom).alpha_geom(props.m_has_alpha));
		cache.m_bbox = props.m_bbox;

		// Create the model
		return Create(factory, cache, opts);
	}
	ModelPtr ModelGenerator::Boxes(ResourceFactory& factory, int num_boxes, std::span<v4 const> points, CreateOptions const* opts)
	{
		// Calculate the required buffer sizes
		auto [vcount, icount] = geometry::BoxSize(num_boxes);
		auto colours = opts ? opts->m_colours : std::span<Colour32 const>{};
		auto idx_stride = vcount > 0xFFFF ? isizeof<uint32_t>() : isizeof<uint16_t>();

		// Generate the geometry
		Cache cache{ vcount, icount, 0, idx_stride };
		auto vptr = cache.m_vcont.data();
		auto iptr = cache.m_icont.begin<int>();
		auto props = geometry::Boxes(num_boxes, points.data(), m4x4::Identity(), colours,
			[&](v4 p, Colour32 c, v4 n, v2 t) { SetPCNT(*vptr++, p, Colour(c), n, t); },
			[&](int idx) { *iptr++ = idx; }
		);

		// Create a nugget
		cache.m_ncont.push_back(NuggetDesc(ETopo::TriList, props.m_geom).alpha_geom(props.m_has_alpha));
		cache.m_bbox = props.m_bbox;

		// Create the model
		return Create(factory, cache, opts);
	}
	ModelPtr ModelGenerator::BoxList(ResourceFactory& factory, int num_boxes, std::span<v4 const> positions, v4 rad, CreateOptions const* opts)
	{
		// Calculate the required buffer sizes
		auto [vcount, icount] = geometry::BoxSize(num_boxes);
		auto colours = opts ? opts->m_colours : std::span<Colour32 const>{};
		auto idx_stride = vcount > 0xFFFF ? isizeof<uint32_t>() : isizeof<uint16_t>();

		// Generate the geometry
		Cache cache{ vcount, icount, 0, idx_stride };
		auto vptr = cache.m_vcont.data();
		auto iptr = cache.m_icont.begin<int>();
		auto props = geometry::BoxList(num_boxes, positions, rad, colours,
			[&](v4 p, Colour32 c, v4 n, v2 t) { SetPCNT(*vptr++, p, Colour(c), n, t); },
			[&](int idx) { *iptr++ = idx; }
		);

		// Create a nugget
		cache.m_ncont.push_back(NuggetDesc(ETopo::TriList, props.m_geom).alpha_geom(props.m_has_alpha));
		cache.m_bbox = props.m_bbox;

		// Create the model
		return Create(factory, cache, opts);
	}
	ModelPtr ModelGenerator::BoxList(ResourceFactory& factory, std::span<BBox const> boxes, CreateOptions const* opts)
	{
		// Calculate the required buffer sizes
		auto [vcount, icount] = geometry::BoxSize(isize(boxes));
		auto colours = opts ? opts->m_colours : std::span<Colour32 const>{};
		auto idx_stride = vcount > 0xFFFF ? isizeof<uint32_t>() : isizeof<uint16_t>();

		// Generate the geometry
		Cache cache{ vcount, icount, 0, idx_stride };
		auto vptr = cache.m_vcont.data();
		auto iptr = cache.m_icont.begin<int>();
		auto props = geometry::BoxList(boxes, colours,
			[&](v4 p, Colour32 c, v4 n, v2 t) { SetPCNT(*vptr++, p, Colour(c), n, t); },
			[&](int idx) { *iptr++ = idx; }
		);

		// Create a nugget
		cache.m_ncont.push_back(NuggetDesc(ETopo::TriList, props.m_geom).alpha_geom(props.m_has_alpha));
		cache.m_bbox = props.m_bbox;

		// Create the model
		return Create(factory, cache, opts);
	}

	// Sphere *****************************************************************************
	ModelPtr ModelGenerator::Geosphere(ResourceFactory& factory, float radius, int divisions, CreateOptions const* opts)
	{
		return Geosphere(factory, v4(radius, radius, radius, 0.0f), divisions, opts);
	}
	ModelPtr ModelGenerator::Geosphere(ResourceFactory& factory, v4 radius, int divisions, CreateOptions const* opts)
	{
		// Calculate the required buffer sizes
		auto [vcount, icount] = geometry::GeosphereSize(divisions);
		auto colour = opts && !opts->m_colours.empty() ? opts->m_colours[0] : Colour32White;
		auto idx_stride = vcount > 0xFFFF ? isizeof<uint32_t>() : isizeof<uint16_t>();

		// Generate the geometry
		Cache cache{ vcount, icount, 0, idx_stride };
		auto vptr = cache.m_vcont.data();
		auto iptr = cache.m_icont.begin<int>();
		auto props = geometry::Geosphere(radius, divisions, colour,
			[&](v4 p, Colour32 c, v4 n, v2 t) { SetPCNT(*vptr++, p, Colour(c), n, t); },
			[&](int idx) { *iptr++ = idx; }
		);

		// Create a nugget
		cache.m_ncont.push_back(NuggetDesc(ETopo::TriList, props.m_geom).alpha_geom(props.m_has_alpha));
		cache.m_bbox = props.m_bbox;

		// Create the model
		return Create(factory, cache, opts);
	}
	ModelPtr ModelGenerator::Sphere(ResourceFactory& factory, float radius, int wedges, int layers, CreateOptions const* opts)
	{
		return Sphere(factory, v4{ radius, radius, radius, 0 }, wedges, layers, opts);
	}
	ModelPtr ModelGenerator::Sphere(ResourceFactory& factory, v4 radius, int wedges, int layers, CreateOptions const* opts)
	{
		// Calculate the required buffer sizes
		auto [vcount, icount] = geometry::SphereSize(wedges, layers);
		auto colour = opts && !opts->m_colours.empty() ? opts->m_colours[0] : Colour32White;
		auto idx_stride = vcount > 0xFFFF ? isizeof<uint32_t>() : isizeof<uint16_t>();

		// Generate the geometry
		Cache cache{ vcount, icount, 0, idx_stride };
		auto vptr = cache.m_vcont.data();
		auto iptr = cache.m_icont.begin<int>();
		auto props = geometry::Sphere(radius, wedges, layers, colour,
			[&](v4 p, Colour32 c, v4 n, v2 t) { SetPCNT(*vptr++, p, Colour(c), n, t); },
			[&](int idx) { *iptr++ = idx; }
		);

		// Create a nugget
		cache.m_ncont.push_back(NuggetDesc(ETopo::TriList, props.m_geom).alpha_geom(props.m_has_alpha));
		cache.m_bbox = props.m_bbox;

		// Create the model
		return Create(factory, cache, opts);
	}
	ModelPtr ModelGenerator::SphereList(ResourceFactory& factory, std::span<v4 const> radii, std::span<v4 const> positions, int divisions, CreateOptions const* opts)
	{
		// Calculate the required buffer sizes
		auto num_spheres = isize(radii);
		auto [vcount, icount] = geometry::GeosphereListSize(num_spheres, divisions);
		auto colours = opts ? opts->m_colours : std::span<Colour32 const>{};
		auto idx_stride = vcount > 0xFFFF ? isizeof<uint32_t>() : isizeof<uint16_t>();

		// Generate the geometry
		Cache cache{ vcount, icount, 0, idx_stride };
		auto vptr = cache.m_vcont.data();
		auto iptr = cache.m_icont.begin<int>();
		auto props = geometry::GeosphereList(num_spheres, radii, positions, divisions, colours,
			[&](v4 p, Colour32 c, v4 n, v2 t) { SetPCNT(*vptr++, p, Colour(c), n, t); },
			[&](int idx) { *iptr++ = idx; }
		);

		// Create a nugget
		cache.m_ncont.push_back(NuggetDesc(ETopo::TriList, props.m_geom).alpha_geom(props.m_has_alpha));
		cache.m_bbox = props.m_bbox;

		// Create the model
		return Create(factory, cache, opts);
	}
	ModelPtr ModelGenerator::SphereList(ResourceFactory& factory, std::span<BSphere const> spheres, int divisions, CreateOptions const* opts)
	{
		// Calculate the required buffer sizes
		auto num_spheres = isize(spheres);
		auto [vcount, icount] = geometry::GeosphereListSize(num_spheres, divisions);
		auto colours = opts ? opts->m_colours : std::span<Colour32 const>{};
		auto idx_stride = vcount > 0xFFFF ? isizeof<uint32_t>() : isizeof<uint16_t>();

		// Generate the geometry
		Cache cache{ vcount, icount, 0, idx_stride };
		auto vptr = cache.m_vcont.data();
		auto iptr = cache.m_icont.begin<int>();
		auto props = geometry::GeosphereList(spheres, divisions, colours,
			[&](v4 p, Colour32 c, v4 n, v2 t) { SetPCNT(*vptr++, p, Colour(c), n, t); },
			[&](int idx) { *iptr++ = idx; }
		);

		// Create a nugget
		cache.m_ncont.push_back(NuggetDesc(ETopo::TriList, props.m_geom).alpha_geom(props.m_has_alpha));
		cache.m_bbox = props.m_bbox;

		// Create the model
		return Create(factory, cache, opts);
	}

	// Cylinder ***************************************************************************
	ModelPtr ModelGenerator::Cylinder(ResourceFactory& factory, float radius0, float radius1, float height, float xscale, float yscale, int wedges, int layers, float endcap_radius0, float endcap_radius1, int endcap_layers, CreateOptions const* opts)
	{
		// Calculate the required buffer sizes
		auto [vcount, icount] = geometry::CylinderSize(wedges, layers, endcap_layers);
		auto colours = opts ? opts->m_colours : std::span<Colour32 const>{};
		auto idx_stride = vcount > 0xFFFF ? isizeof<uint32_t>() : isizeof<uint16_t>();

		// Generate the geometry
		Cache cache{ vcount, icount, 0, idx_stride };
		auto vptr = cache.m_vcont.data();
		auto iptr = cache.m_icont.begin<int>();
		auto props = geometry::Cylinder(radius0, radius1, height, xscale, yscale, wedges, layers, endcap_radius0, endcap_radius1, endcap_layers, colours,
			[&](v4 p, Colour32 c, v4 n, v2 t) { SetPCNT(*vptr++, p, Colour(c), n, t); },
			[&](int idx) { *iptr++ = idx; }
		);

		// Create a nugget
		cache.m_ncont.push_back(NuggetDesc(ETopo::TriList, props.m_geom).alpha_geom(props.m_has_alpha));
		cache.m_bbox = props.m_bbox;

		// Create the model
		return Create(factory, cache, opts);
	}

	// Extrude ****************************************************************************
	ModelPtr ModelGenerator::Extrude(ResourceFactory& factory, std::span<v2 const> cs, std::span<v4 const> path, bool closed, bool smooth_cs, CreateOptions const* opts)
	{
		assert(isize(path) >= 2);

		// Calculate the required buffer sizes
		auto [vcount, icount] = geometry::ExtrudeSize(isize(cs), isize(path), closed, smooth_cs);
		auto colours = opts ? opts->m_colours : std::span<Colour32 const>{};
		auto idx_stride = vcount > 0xFFFF ? isizeof<uint32_t>() : isizeof<uint16_t>();

		// Convert a stream of points into a stream of transforms
		// At each vertex, ori.z should be the tangent to the extrusion path.
		auto ori = m4x4::Identity();
		auto yaxis = Perpendicular((path[1] - path[0]).xyz, v3::YAxis());
		auto make_path = [&](int p_, int pcount_)
		{
			size_t p = p_, pcount = pcount_;
			if (p == 0)
			{
				auto tang = (path[1] - path[0]).xyz;
				if (!FEql(tang, v3::Zero()))
				{
					yaxis = Perpendicular(tang, yaxis);
					ori.rot = OriFromDir<m3x3>(tang, AxisId::PosZ, yaxis);
				}
			}
			else if (p == pcount - 1)
			{
				auto tang = (path[p] - path[p - 1]).xyz;
				if (!FEql(tang, v3::Zero()))
				{
					yaxis = Perpendicular(tang, yaxis);
					ori.rot = OriFromDir<m3x3>(tang, AxisId::PosZ, yaxis);
				}
			}
			else
			{
				auto a = Normalise((path[p] - path[p - 1]).xyz, v3::Zero());
				auto b = Normalise((path[p + 1] - path[p]).xyz, v3::Zero());
				auto tang = a + b;
				if (!FEql(tang, v3::Zero()))
				{
					yaxis = Perpendicular(tang, yaxis);
					ori.rot = OriFromDir<m3x3>(tang, AxisId::PosZ, yaxis);
				}
			}
			ori.pos = path[p];
			return ori;
		};

		// Generate the geometry
		Cache cache{ vcount, icount, 0, idx_stride };
		auto vptr = cache.m_vcont.data();
		auto iptr = cache.m_icont.begin<int>();
		auto props = geometry::Extrude(cs, make_path, isize(path), closed, smooth_cs, colours,
			[&](v4 p, Colour32 c, v4 n, v2 t) { SetPCNT(*vptr++, p, Colour(c), n, t); },
			[&](int idx) { *iptr++ = idx; }
		);

		// Create a nugget
		cache.m_ncont.push_back(NuggetDesc(ETopo::TriList, props.m_geom).alpha_geom(props.m_has_alpha));
		cache.m_bbox = props.m_bbox;

		// Create the model
		return Create(factory, cache, opts);
	}
	ModelPtr ModelGenerator::Extrude(ResourceFactory& factory, std::span<v2 const> cs, std::span<m4x4 const> path, bool closed, bool smooth_cs, CreateOptions const* opts)
	{
		// Calculate the required buffer sizes
		auto [vcount, icount] = geometry::ExtrudeSize(isize(cs), isize(path), closed, smooth_cs);
		auto colours = opts ? opts->m_colours : std::span<Colour32 const>{};
		auto idx_stride = vcount > 0xFFFF ? isizeof<uint32_t>() : isizeof<uint16_t>();

		// Path transform stream source
		auto make_path = [&](int p, int) { return path[p]; };

		// Generate the geometry
		Cache cache{ vcount, icount, 0, idx_stride };
		auto vptr = cache.m_vcont.data();
		auto iptr = cache.m_icont.begin<int>();
		auto props = geometry::Extrude(cs, make_path, isize(path), closed, smooth_cs, colours,
			[&](v4 p, Colour32 c, v4 n, v2 t) { SetPCNT(*vptr++, p, Colour(c), n, t); },
			[&](int idx) { *iptr++ = idx; }
		);

		// Create a nugget
		cache.m_ncont.push_back(NuggetDesc(ETopo::TriList, props.m_geom).alpha_geom(props.m_has_alpha));
		cache.m_bbox = props.m_bbox;

		// Create the model
		return Create(factory, cache, opts);
	}

	// Mesh *******************************************************************************
	ModelPtr ModelGenerator::Mesh(ResourceFactory& factory, MeshCreationData const& cdata, CreateOptions const* opts)
	{
		// Calculate the required buffer sizes
		auto [vcount, icount] = geometry::MeshSize(isize(cdata.m_verts), isize(cdata.m_idxbuf));
		auto idx_stride = cdata.m_idx_stride != 0
			? cdata.m_idx_stride
			: vcount > 0xFFFF ? isizeof<uint32_t>() : isizeof<uint16_t>();

		// Generate the vertices. The indices are copied separately below.
		Cache cache{ vcount, icount, 0, idx_stride };
		auto vptr = cache.m_vcont.data();
		auto props = geometry::Mesh(
			cdata.m_verts,
			geometry::index_cspan{ std::span<std::byte const>{}, idx_stride },
			cdata.m_colours,
			cdata.m_normals,
			cdata.m_tex_coords,
			[&](v4 p, Colour32 c, v4 n, v2 t) { SetPCNT(*vptr++, p, Colour(c), n, t); },
			[](int) {}
		);

		// Meshes can have millions of indices, so copy them as one block when their width is unchanged. Otherwise convert each index.
		if (cdata.m_idxbuf.stride() == idx_stride)
		{
			// Same width, so the bytes are identical.
			auto const src = cdata.m_idxbuf.as_bytes();
			std::span<std::byte> dst = cache.m_icont;
			std::memcpy(dst.data(), src.data(), src.size());
		}
		else
		{
			// Different widths, so convert through 'int'.
			auto iptr = cache.m_icont.begin<int>();
			auto src = cdata.m_idxbuf.begin<int>();
			for (auto i = 0; i != icount; ++i)
				*iptr++ = *src++;
		}

		// Create the nuggets
		cache.m_ncont.insert(cache.m_ncont.begin(), cdata.m_nuggets.begin(), cdata.m_nuggets.end());
		cache.m_bbox = props.m_bbox;

		// Create the model
		return Create(factory, cache, opts);
	}

	// SkyBox *****************************************************************************
	ModelPtr ModelGenerator::SkyboxGeosphere(ResourceFactory& factory, Texture2DPtr sky_texture, float radius, int divisions, CreateOptions const* opts)
	{
		// Calculate the required buffer sizes
		auto [vcount, icount] = geometry::SkyboxGeosphereSize(divisions);
		auto colour = opts && !opts->m_colours.empty() ? opts->m_colours[0] : Colour32White;
		auto idx_stride = vcount > 0xFFFF ? isizeof<uint32_t>() : isizeof<uint16_t>();

		// Generate the geometry
		Cache cache{ vcount, icount, 0, idx_stride };
		auto vptr = cache.m_vcont.data();
		auto iptr = cache.m_icont.begin<int>();
		auto props = geometry::SkyboxGeosphere(radius, divisions, colour,
			[&](v4 p, Colour32 c, v4 n, v2 t) { SetPCNT(*vptr++, p, Colour(c), n, t); },
			[&](int idx) { *iptr++ = idx; }
		);

		// Model nugget properties for the sky box
		cache.m_ncont.push_back(
			NuggetDesc(ETopo::TriList, props.m_geom)
				.alpha_geom(props.m_has_alpha)
				.pso<EPipeState::CullMode>(D3D12_CULL_MODE_FRONT)
				.mat([&](MaterialSimple& m) { m.base_texture(sky_texture, {}); })
			);

		cache.m_bbox = props.m_bbox;

		// Create the model
		return Create(factory, cache, opts);
	}
	ModelPtr ModelGenerator::SkyboxGeosphere(ResourceFactory& factory, std::filesystem::path const& texture_path, float radius, int divisions, CreateOptions const* opts)
	{
		// One texture per nugget
		TextureDesc desc = TextureDesc(AutoId, ResDesc()).name("skybox");
		auto tex = factory.CreateTexture2D(texture_path, desc);
		return SkyboxGeosphere(factory, tex, radius, divisions, opts);
	}
	ModelPtr ModelGenerator::SkyboxFiveSidedCube(ResourceFactory& factory, Texture2DPtr sky_texture, float radius, CreateOptions const* opts)
	{
		// Calculate the required buffer sizes
		auto [vcount, icount] = geometry::SkyboxFiveSidedCubicDomeSize();
		auto colour = opts && !opts->m_colours.empty() ? opts->m_colours[0] : Colour32White;

		// Generate the geometry
		Cache cache(vcount, icount, 0, sizeof(uint16_t));
		auto vptr = cache.m_vcont.data();
		auto iptr = cache.m_icont.data<uint16_t>();
		auto props = geometry::SkyboxFiveSidedCubicDome(radius, colour,
			[&](v4 p, Colour32 c, v4 n, v2 t) { SetPCNT(*vptr++, p, Colour(c), n, t); },
			[&](size_t idx) { *iptr++ = s_cast<uint16_t>(idx); });

		// Model nugget properties for the sky box
		cache.m_ncont.push_back(
			NuggetDesc(ETopo::TriList, props.m_geom)
			.alpha_geom(props.m_has_alpha)
			.pso<EPipeState::CullMode>(D3D12_CULL_MODE_FRONT)
			.mat([&](MaterialSimple& m) { m.base_texture(sky_texture, {}); })
		);
		cache.m_bbox = props.m_bbox;

		// Create the model
		return Create(factory, cache, opts);
	}
	ModelPtr ModelGenerator::SkyboxFiveSidedCube(ResourceFactory& factory, std::filesystem::path const& texture_path, float radius, CreateOptions const* opts)
	{
		// One texture per nugget
		TextureDesc desc = TextureDesc(AutoId, ResDesc()).name("skybox");
		auto tex = factory.CreateTexture2D(texture_path, desc);
		return SkyboxFiveSidedCube(factory, tex, radius, opts);
	}
	ModelPtr ModelGenerator::SkyboxSixSidedCube(ResourceFactory& factory, Texture2DPtr (&sky_texture)[6], float radius, CreateOptions const* opts)
	{
		// Calculate the required buffer sizes
		auto [vcount, icount] = geometry::SkyboxSixSidedCubeSize();
		auto colour = opts && !opts->m_colours.empty() ? opts->m_colours[0] : Colour32White;

		// Generate the geometry
		Cache cache(vcount, icount, 0, sizeof(uint16_t));
		auto vptr = cache.m_vcont.data();
		auto iptr = cache.m_icont.data<uint16_t>();
		auto props = geometry::SkyboxSixSidedCube(radius, colour,
			[&](v4 p, Colour32 c, v4 n, v2 t) { SetPCNT(*vptr++, p, Colour(c), n, t); },
			[&](size_t idx) { *iptr++ = s_cast<uint16_t>(idx); });

		// Create the nuggets, one per face. Expected order: +X, -X, +Y, -Y, +Z, -Z
		for (int i = 0; i != 6; ++i)
		{
			// Create the render nugget for this face of the sky box
			cache.m_ncont.push_back(NuggetDesc(ETopo::TriList, props.m_geom)
				.vrange(Range(i * 4, (i + 1) * 4))
				.irange(Range(i * 6, (i + 1) * 6))
				.alpha_geom(props.m_has_alpha)
				.pso<EPipeState::CullMode>(D3D12_CULL_MODE_FRONT)
				.mat([&](MaterialSimple& m) { m.base_texture(sky_texture[i], {}); })
			);
		}
		cache.m_bbox = props.m_bbox;

		// Create the model
		return Create(factory, cache, opts);
	}
	ModelPtr ModelGenerator::SkyboxSixSidedCube(ResourceFactory& factory, std::filesystem::path const& texture_path_pattern, float radius, CreateOptions const* opts)
	{
		auto tpath = texture_path_pattern.string();
		auto ofs = tpath.find("??");
		if (ofs == std::string::npos)
			throw std::runtime_error(std::format("Skybox texture path '{}' does not include '??' characters", tpath));

		Texture2DPtr tex[6] = {}; int i = 0;
		for (auto face : { "+X", "-X", "+Y", "-Y", "+Z", "-Z" })
		{
			// Load the texture for this face of the sky box
			tpath[ofs + 0] = face[0];
			tpath[ofs + 1] = face[1];
			TextureDesc desc = TextureDesc(AutoId, ResDesc()).name("skybox");
			tex[i++] = factory.CreateTexture2D(tpath, desc);
		}

		return SkyboxSixSidedCube(factory, tex, radius, opts);
	}

	// ModelFile **************************************************************************
	// Prepare the geometry and content-addressed images of one model without creating renderer objects.
	void PreparedP3D::Prepare(size_t index, std::span<std::byte const> data, Renderer& rdr, std::function<std::span<uint8_t const>(std::string_view)> const& resolve)
	{
		// The parsed scene owns its data, so the caller can release the stream after this call.
		auto src = mem_istream<char>(data.data(), data.size());
		auto& scene = m_scenes.at(index);
		scene = geometry::p3d::Read(src).m_scene;

		// WIC needs COM on each worker. Leave a caller's existing apartment unchanged.
		auto hr = ::CoInitializeEx(nullptr, COINIT_MULTITHREADED);
		if (hr != RPC_E_CHANGED_MODE)
			Check(hr);

		auto com = Scope<void>([hr]
		{
			// Balance only a successful initialisation, including S_FALSE.
			if (SUCCEEDED(hr))
				::CoUninitialize();
		});

		// Match the PBR slots in ConfigureP3DMaterial. References to the same image may require different sampling formats.
		using Type = geometry::p3d::Texture::EType;
		for (auto const& mat : scene.m_materials)
		{
			// Only these slots participate in rendering.
			for (auto type : {Type::Diffuse, Type::MetallicRoughness, Type::Emissive, Type::NormalMap})
			{
				// Missing slots do not need an image.
				auto tex = mat.find_texture(type);
				if (!tex || tex->m_filepath.empty())
					continue;

				// Only insertion needs the lock. Rehashing preserves element addresses and uploads start after all workers join.
				auto const& id = tex->m_filepath;
				auto space = type == Type::Diffuse || type == Type::Emissive ? EColourSpace::Srgb : EColourSpace::Linear;
				auto uri = model_generator::ImageResourceId({reinterpret_cast<uint8_t const*>(id.data()), id.size()}, space);
				LoadedImageResult* image;
				{
					// A failed worker fails the entire set, so no other worker has to wait for its result.
					auto lock = std::lock_guard(m_mutex);
					auto [it, inserted] = m_images.try_emplace(uri);
					if (!inserted)
						continue;

					image = &it->second;
				}

				// Earlier groups may already have uploaded this image. Pin the backing, not a view with another material's component mapping.
				if (auto resource = ResourceStore::Access(rdr).FindRes(uri))
				{
					// The store lock has been released before taking the set lock.
					auto lock = std::lock_guard(m_mutex);
					m_resident.emplace(uri, std::move(resource));
					continue;
				}

				// Keep the original pixel format, authored mip levels and colour space.
				auto bytes = resolve(id);
				if (bytes.empty())
					throw std::runtime_error(std::format("Missing P3D texture '{}'", id));

				*image = LoadImageData(bytes, AuthoredMipLevels, false, 0, &rdr.Features(), space);
			}
		}
	}

	// Load a P3D model from a stream, emitting models for each mesh via 'out'.
	void ModelGenerator::LoadP3DModel(ResourceFactory& factory, std::istream& src, IModelOut& out, CreateOptions const* opts)
	{
		// Preserve streaming and early termination for callers reading only part of a file.
		ImportP3D(factory, src, out, opts);
	}

	// Emit a prepared scene in file order.
	void ModelGenerator::LoadP3DModel(ResourceFactory& factory, geometry::p3d::Scene& src, IModelOut& out, CreateOptions const* opts)
	{
		// No encoded payload is needed during upload.
		ImportP3D(factory, src, out, opts);
	}

	// Convert either source into renderer resources on the owning thread.
	template <typename Source> void ModelGenerator::ImportP3D(ResourceFactory& factory, Source& src, IModelOut& out, CreateOptions const* opts)
	{
		// Both sources use the same material, skeleton and mesh conversions.
		using namespace geometry;

		// Model output helpers
		struct ModelOut
		{
			// Notes:
			//  - Each 'mesh' can contain nested child meshes.
			//    Create models for each and emit the tree structure of models
			//  - P3D bones have no external ids, so bone ids are bone indices and skeleton ids are the skeleton's order in the file.
			using MatCont = std::vector<p3d::Material>;
			using SkelMap = std::unordered_map<std::string, SkeletonPtr>;

			ResourceFactory& m_factory;
			CreateOptions const* m_opts;
			IModelOut& m_out;
			Cache<> m_cache;
			MatCont m_mats;
			SkelMap m_skels;

			ModelOut(ResourceFactory& factory, CreateOptions const* opts, IModelOut& out)
				: m_factory(factory)
				, m_opts(opts)
				, m_out(out)
				, m_cache(0, 0, 0, sizeof(uint32_t))
				, m_mats()
				, m_skels()
			{}

			// Functor called from 'ExtractMaterials'
			bool operator ()(p3d::Material&& mat)
			{
				m_mats.push_back(std::forward<p3d::Material>(mat));
				return false;
			}

			// Functor called from 'ExtractSkeletons'
			bool operator()(p3d::Skeleton&& p3dskel)
			{
				// Apply the caller's skeleton filter
				if (!m_out.SkeletonFilter(p3dskel.m_name))
					return false;

				// Convert to the renderer skeleton
				constexpr auto ToString32 = [](std::string const& x) -> string32 { return static_cast<string32>(x); };
				auto skel_id = s_cast<uint32_t>(m_skels.size());
				auto bone_ids = vector<uint32_t>(p3dskel.bone_count());
				std::iota(bone_ids.begin(), bone_ids.end(), 0U);
				auto bone_names = transform<Skeleton::Names>(p3dskel.m_bone_names, ToString32);
				auto hierarchy = Skeleton::Hierarchy(p3dskel.m_hierarchy.begin(), p3dskel.m_hierarchy.end());

				SkeletonPtr skel(::pr::compute::New<Skeleton>(skel_id, bone_ids, bone_names, p3dskel.m_o2bp, hierarchy), true);
				m_skels[p3dskel.m_name] = skel;
				m_out.Skeleton(std::move(skel));
				return false;
			}

			// Check that each track of 'anim' drives a distinct bone of 'skel'. Tracks stay in file order, and the animators write each track to its mapped bone.
			static void ValidateBoneMap(p3d::Animation const& anim, Skeleton const& skel)
			{
				// Bone indices come from the file, so they must be checked against the skeleton before they are used
				auto bone_count = skel.BoneCount();
				std::vector<bool> tracked(bone_count);
				for (int t = 0, tend = anim.track_count(); t != tend; ++t)
				{
					// Reject out of range bones, and bones driven by more than one track
					auto bone = anim.m_bone_map[t];
					if (bone >= bone_count)
						throw std::runtime_error(std::format("Animation '{}' has a track for bone {}, but its skeleton has {} bones", anim.m_name, bone, bone_count));
					if (tracked[bone])
						throw std::runtime_error(std::format("Animation '{}' has more than one track for bone {}", anim.m_name, bone));

					tracked[bone] = true;
				}
			}

			// Functor called from 'ExtractAnimations'
			bool operator()(p3d::Animation&& p3danim)
			{
				// Apply the caller's animation filter
				if (!m_out.AnimationFilter(p3danim.m_name))
					return false;

				// Animations refer to their skeleton by name, and filtered-out skeletons drop their animations too
				auto it = m_skels.find(p3danim.m_skeleton);
				if (it == m_skels.end())
					return false;

				// Tracks are kept sparse, so memory grows only with the file's data. Untracked bones hold the skeleton's rest pose at playback.
				ValidateBoneMap(p3danim, *it->second.get());

				// Convert to the renderer animation for the key kind
				auto skel_id = it->second->Id();
				switch (p3danim.m_kind)
				{
					case p3d::EAnimKind::KeyFrame:
					{
						KeyFrameAnimationPtr anim(::pr::compute::New<KeyFrameAnimation>(skel_id, p3danim.m_key_count, p3danim.m_duration, p3danim.m_frame_rate), true);
						anim->m_bone_map.assign(p3danim.m_bone_map.begin(), p3danim.m_bone_map.end());
						anim->m_rotation.assign(p3danim.m_rotation.begin(), p3danim.m_rotation.end());
						anim->m_position.assign(p3danim.m_position.begin(), p3danim.m_position.end());
						anim->m_scale.assign(p3danim.m_scale.begin(), p3danim.m_scale.end());
						return m_out.Animation(std::move(anim)) == IModelOut::Stop;
					}
					case p3d::EAnimKind::Kinematic:
					{
						// Kinematic playback ignores scale, so a driven bone cannot be scaled. Untracked bones hold their full rest transform.
						for (auto const& scale : p3danim.m_scale)
						{
							if (!FEql(scale, v3::One()))
								throw std::runtime_error(std::format("Kinematic animation '{}' scales bones, which is not supported", p3danim.m_name));
						}

						KinematicKeyFrameAnimationPtr anim(::pr::compute::New<KinematicKeyFrameAnimation>(skel_id), true);
						anim->m_native_duration = p3danim.m_duration;
						anim->m_native_frame_rate = p3danim.m_frame_rate;
						anim->m_key_count = p3danim.m_key_count;
						anim->m_bone_map.assign(p3danim.m_bone_map.begin(), p3danim.m_bone_map.end());
						anim->m_rotation.assign(p3danim.m_rotation.begin(), p3danim.m_rotation.end());
						anim->m_ang_vel.assign(p3danim.m_ang_vel.begin(), p3danim.m_ang_vel.end());
						anim->m_ang_acc.assign(p3danim.m_ang_acc.begin(), p3danim.m_ang_acc.end());
						anim->m_position.assign(p3danim.m_position.begin(), p3danim.m_position.end());
						anim->m_lin_vel.assign(p3danim.m_lin_vel.begin(), p3danim.m_lin_vel.end());
						anim->m_lin_acc.assign(p3danim.m_lin_acc.begin(), p3danim.m_lin_acc.end());
						anim->m_scale.assign(p3danim.m_scale.begin(), p3danim.m_scale.end());
						anim->m_times.assign(p3danim.m_times.begin(), p3danim.m_times.end());
						anim->m_fidxs.assign(p3danim.m_fidxs.begin(), p3danim.m_fidxs.end());
						return m_out.Animation(std::move(anim)) == IModelOut::Stop;
					}
					default:
					{
						throw std::runtime_error(std::format("Unknown P3D animation kind {}", s_cast<int>(p3danim.m_kind)));
					}
				}
			}

			// Functor called from 'ExtractMeshes'
			bool operator()(p3d::Mesh&& mesh)
			{
				ModelTree tree;
				BuildModelTree(tree, mesh, 0, m4x4::Identity());
				return m_out.Model(std::move(tree)) == IModelOut::Stop;
			}

			// Recursive function for populating a model tree
			void BuildModelTree(ModelTree& tree, p3d::Mesh const& mesh, int level, m4x4 const& p2w)
			{
				auto o2w = p2w * mesh.m_o2p;
				auto big_indices = mesh.vcount() > 0xFFFF;

				// Convert a 'p3d::Mesh' into a 'rdr::Model'
				m_cache.Reset();

				// Name/Bounding box
				m_cache.m_name = mesh.m_name;
				m_cache.m_bbox = mesh.m_bbox;
				m_cache.m_m2root = o2w;

				// Copy the verts. Skinned vertices index their influences by vertex index.
				m_cache.m_vcont.resize(mesh.vcount());
				auto vptr = m_cache.m_vcont.data();
				auto vidx = 0;
				for (auto const& mvert : mesh.fat_verts())
				{
					SetPCNTI(*vptr, GetP(mvert), GetC(mvert), GetN(mvert), GetT(mvert), iv2{ vidx, 0 });
					++vptr;
					++vidx;
				}

				// Copy nuggets. Meshes with more vertices than a 16-bit index can address need the wider stride,
				// otherwise writing an index through the buffer proxy narrows it and corrupts the geometry.
				m_cache.m_icont.resize(mesh.icount(), big_indices ? sizeof(uint32_t) : sizeof(uint16_t));
				m_cache.m_ncont.reserve(mesh.ncount());
				auto iptr = m_cache.m_icont.begin<uint32_t>();
				auto vrange = Range::Zero();
				auto irange = Range::Zero();
				for (auto const& nug : mesh.nuggets())
				{
					// Copy the indices
					vrange = Range::Reset();
					for (auto i : nug.indices())
					{
						vrange.grow(i);
						*iptr++ = i;
					}

					// The index range in the model buffer
					irange.m_beg = irange.m_end;
					irange.m_end = irange.m_beg + nug.icount();

					// The basic nugget
					NuggetDesc nugget = NuggetDesc(nug.m_topo, nug.m_geom).vrange(vrange).irange(irange);

					// Resolve the material
					for (auto& mat : m_mats)
					{
						if (nug.m_mat != mat.m_id) continue;
						nugget.mat<MaterialPBR>([&](MaterialPBR& m) { model_generator::ConfigureP3DMaterial(m_factory, m, mat, m_opts); });
						break;
					}

					// Add a nugget
					m_cache.m_ncont.push_back(nugget);
				}

				// Return the renderer model
				auto model = Create(m_factory, m_cache, m_opts);

				// Add skinning data if present and requested
				if (mesh.m_skin && AllSet(m_out.Parts(), ESceneParts::Skins))
					model->m_skin = CreateSkin(mesh.m_skin);

				tree.push_back(ModelTreeNode{
					.m_o2p = m4x4::Identity(),
					.m_name = mesh.m_name,
					.m_model = model,
					.m_level = level,
				});

				// Add the children (in depth first order)
				for (auto& child : mesh.m_children)
					BuildModelTree(tree, child, level + 1, o2w);
			}

			// Create the renderer skin for the mesh currently in 'm_cache'
			Skin CreateSkin(p3d::Skin const& skin)
			{
				// The skeleton must have been read, and the influences must cover the cached vertices
				auto it = m_skels.find(skin.m_skeleton);
				if (it == m_skels.end())
					throw std::runtime_error(std::format("Skin references unknown skeleton '{}'", skin.m_skeleton));
				if (skin.vert_count() != isize(m_cache.m_vcont))
					throw std::runtime_error("Skin vertex count does not match the mesh vertex count");

				// Convert to fixed-size influences. Extra influences beyond the renderer limit are dropped.
				constexpr int max_influences_per_vertex = _countof(Skinfluence::m_bones);
				vector<Skinfluence> influences(skin.vert_count());
				for (int vidx = 0, vcount = skin.vert_count(); vidx != vcount; ++vidx)
				{
					auto ibase = skin.m_offsets[vidx];
					auto count = skin.m_offsets[vidx + 1] - ibase;
					if (count > max_influences_per_vertex)
						OutputDebugStringA(PR_LINK "Unsupported number of bone influences\n");

					auto& influence = influences[vidx];
					for (int i = 0; i != count && i != max_influences_per_vertex; ++i)
					{
						influence.m_bones[i] = s_cast<int16_t>(skin.m_bones[ibase + i]);
						influence.m_weights[i] = s_cast<uint16_t>(std::clamp(skin.m_weights[ibase + i], 0.0f, 1.0f) * 65535);
					}
				}

				auto skin_index_range = model_generator::SkinIndexRange(std::span<Vert const>(m_cache.m_vcont));
				auto skin_bone_bounds = model_generator::SkinBoneBounds(std::span<Vert const>(m_cache.m_vcont), influences, m_cache.m_m2root);
				return Skin(m_factory, influences, it->second, skin_index_range.m_min, skin_index_range.m_max, skin_bone_bounds.m_bone_indices, skin_bone_bounds.m_spheres);
			}
		};
		ModelOut model_out(factory, opts, out);

		// A parsed scene owns the same records as the stream callbacks. Stop each sequence independently, as the extractors do.
		if constexpr (std::is_same_v<Source, p3d::Scene>)
		{
			// Move the whole material list rather than copying it per mesh.
			auto emit = [&](auto& records)
			{
				// An output may need only the first animation or model.
				for (auto& record : records)
					if (model_out(std::move(record))) break;
			};
			model_out.m_mats = std::move(src.m_materials);
			if (AllSet(out.Parts(), ESceneParts::Skeletons))
				emit(src.m_skeletons);

			if (AllSet(out.Parts(), ESceneParts::Skeletons | ESceneParts::Animation))
				emit(src.m_animations);

			emit(src.m_meshes);
		}
		else
		{
			// Material read from the p3d model, extended with associated renderer resources.
			p3d::ExtractMaterials<std::istream, ModelOut&>(src, model_out);

			// Skeletons must be read before the meshes whose skins refer to them
			if (AllSet(out.Parts(), ESceneParts::Skeletons))
				p3d::ExtractSkeletons<std::istream, ModelOut&>(src, model_out);

			// Animations refer to skeletons by name, so they are read after the skeletons
			if (AllSet(out.Parts(), ESceneParts::Skeletons | ESceneParts::Animation))
				p3d::ExtractAnimations<std::istream, ModelOut&>(src, model_out);

			// Load each mesh in the P3D stream and emit it as a model
			p3d::ExtractMeshes<std::istream, ModelOut&>(src, model_out);
		}
	}
	void ModelGenerator::Load3DSModel(ResourceFactory& factory, std::istream& src, IModelOut& out, CreateOptions const* opts)
	{
		using namespace geometry;

		// 3DS Material read from the 3ds model, extended with associated renderer resources
		struct Mat : max_3ds::Material
		{
			mutable Texture2DPtr m_tex_diffuse;

			Mat() {}
			Mat(max_3ds::Material&& m)
				:max_3ds::Material(std::forward<max_3ds::Material>(m))
				, m_tex_diffuse()
			{}

			// The material base colour
			Colour32 Tint() const
			{
				return this->m_diffuse.argb();
			}

			// The diffuse texture resolved to a renderer texture resource
			Texture2DPtr TexDiffuse(ResourceFactory& factory) const
			{
				if (m_tex_diffuse == nullptr && !m_textures.empty())
				{
					auto& tex = m_textures[0];
					TextureDesc desc = TextureDesc(AutoId, ResDesc()).name(tex.m_filepath.c_str());
					m_tex_diffuse = factory.CreateTexture2D(tex.m_filepath.c_str(), desc);

					// todo
					//SamplerDesc sam_desc{
					//	tex.m_tiling == 0 ? D3D11_TEXTURE_ADDRESS_CLAMP :
					//	tex.m_tiling == 1 ? D3D11_TEXTURE_ADDRESS_WRAP :
					//	D3D11_TEXTURE_ADDRESS_BORDER,
					//	D3D11_FILTER_ANISOTROPIC};
				}
				return m_tex_diffuse;
			}
		};
		std::vector<Mat> mats;
		max_3ds::ReadMaterials(src, [&](max_3ds::Material&& mat)
		{
			mats.emplace_back(std::forward<max_3ds::Material>(mat));
			return false;
		});

		// Load each mesh in the stream and emit it as a model
		Cache cache{ 0, 0, 0, sizeof(uint16_t) };
		max_3ds::ReadObjects(src, [&](max_3ds::Object&& obj)
		{
			cache.Reset();

			// Name/Bounding box
			cache.m_name = obj.m_name;
			cache.m_bbox = BBox::Reset();
			cache.m_m2root = obj.m_mesh.m_o2p; //todo: hierarchy needed

			// Populate 'cache' from the 3DS data
			auto vout = [&](v4 p, Colour const& c, v4 n, v2 const& t)
			{
				Vert vert;
				SetPCNT(vert, cache.m_bbox.Grow(p), c, n, t);
				cache.m_vcont.push_back(vert);
			};
			auto iout = [&](uint16_t i0, uint16_t i1, uint16_t i2)
			{
				cache.m_icont.push_back<uint16_t>(i0);
				cache.m_icont.push_back<uint16_t>(i1);
				cache.m_icont.push_back<uint16_t>(i2);
			};
			auto nout = [&](ETopo topo, EGeom geom, Mat const& mat, Range vrange, Range irange)
			{
				cache.m_ncont.push_back(NuggetDesc(topo, geom)
					.vrange(vrange)
					.irange(irange)
					.mat([&](MaterialSimple& m) { m.base_texture(mat.TexDiffuse(factory), {}).base_colour(mat.Tint()); })
				);
			};
			auto matlookup = [&](std::string const& name)
			{
				for (auto& mat : mats)
				{
					if (mat.m_name != name) continue;
					return mat;
				}
				return Mat{};
			};
			max_3ds::CreateModel(obj, matlookup, vout, iout, nout);

			// Emit the model. 'out' returns true to stop searching
			// 3DS models cannot nest, so each 'Model Tree' is one root node only
			auto model = Create(factory, cache, opts);
			return out.Model(ModelTree{
				ModelTreeNode{
					.m_o2p = m4x4::Identity(),
					.m_name = obj.m_name,
					.m_model = model,
					.m_level = 0,
				}
			});
		});
	}
	void ModelGenerator::LoadSTLModel(ResourceFactory& factory, std::istream& src, IModelOut& out, CreateOptions const* opts)
	{
		using namespace geometry;

		// Parse the model file in the STL stream
		Cache cache{0, 0, 0, sizeof(uint16_t)};
		stl::Read(src, stl::Options{}, [&](stl::Model&& mesh)
			{
				cache.Reset();

				// Name/Bounding box
				cache.m_name = mesh.m_header;
				cache.m_bbox = BBox::Reset();

				// Copy the verts
				cache.m_vcont.resize(mesh.m_verts.size());
				auto vptr = cache.m_vcont.data();
				for (int i = 0, iend = int(mesh.m_verts.size()); i != iend; ++i)
				{
					SetPCNT(*vptr, cache.m_bbox.Grow(mesh.m_verts[i]), ColourWhite, mesh.m_norms[i/3], v2::Zero());
					++vptr;
				}

				// Copy nuggets
				auto vcount = int(cache.m_vcont.size());
				if (vcount > 0xFFFF)
				{
					// Use 32bit indices
					cache.m_icont.resize(vcount, sizeof(uint32_t));
					auto ibuf = cache.m_icont.data<uint32_t>();
					for (uint32_t i = 0; vcount-- != 0;)
						*ibuf++ = i++;
				}
				else
				{
					// Use 16bit indices
					cache.m_icont.resize(vcount, sizeof(uint16_t));
					auto ibuf = cache.m_icont.data<uint16_t>();
					for (uint16_t i = 0; vcount-- != 0;)
						*ibuf++ = i++;
				}
				cache.m_ncont.push_back(NuggetDesc(ETopo::TriList, EGeom::Vert|EGeom::Norm));

				// Emit the model. 'out' returns true to stop searching
				// STL models cannot nest, so each 'Model Tree' is one root node only
				auto model = Create(factory, cache, opts);
				return out.Model(ModelTree{
					ModelTreeNode{
						.m_o2p = m4x4::Identity(),
						.m_name = mesh.m_header,
						.m_model = model,
						.m_level = 0,
					}
				});
			});
	}
	void ModelGenerator::LoadFBXModel(ResourceFactory& factory, std::istream& src, IModelOut& out, CreateOptions const* opts)
	{
		// Notes:
		//  - The model generator handles loading models and animation, however, LDraw separates these
		//    into two separate calls.

		using namespace geometry;

		// FBX read output adapter
		struct ReadOutput :fbx::IReadOutput
		{
			ResourceFactory& m_factory;
			CreateOptions const* m_opts;
			IModelOut& m_out;
			Cache<> m_cache;
			std::unordered_map<uint32_t, ModelPtr> m_models;
			std::unordered_map<uint32_t, SkeletonPtr> m_skels;

			ReadOutput(ResourceFactory& factory, IModelOut& out, CreateOptions const* opts)
				: m_factory(factory)
				, m_opts(opts)
				, m_out(out)
				, m_cache(0, 0, 0, sizeof(uint32_t))
				, m_models()
				, m_skels()
			{}

			// Create a user-side mesh from 'mesh' and return an opaque handle to it (or null)
			virtual void CreateMesh(fbx::Mesh const& mesh, std::span<fbx::Material const> materials) override
			{
				m_cache.Reset();

				// Name/Bounding box
				m_cache.m_name = mesh.m_name;
				m_cache.m_bbox = mesh.m_bbox;
				m_cache.m_m2root = m4x4::Identity();

				// Copy the verts
				auto vcount = isize(mesh.m_vbuf);
				m_cache.m_vcont.resize(vcount, {});
				auto vptr = m_cache.m_vcont.data();
				for (auto const& v : mesh.m_vbuf)
				{
					SetPCNTI(*vptr, v.m_vert, v.m_colr, v.m_norm, v.m_tex0, v.m_idx0);
					++vptr;
				}

				// Copy indices
				auto icount = isize(mesh.m_ibuf);
				auto idx_stride = vcount > 0xFFFF ? isizeof<uint32_t>() : isizeof<uint16_t>();
				m_cache.m_icont.resize(icount, idx_stride);
				if (idx_stride == sizeof(uint32_t))
				{
					// Use 32bit indices
					auto iptr = m_cache.m_icont.data<uint32_t>();
					memcpy(iptr, mesh.m_ibuf.data(), mesh.m_ibuf.size() * sizeof(int));
				}
				else
				{
					// Use 16bit indices
					auto isrc = mesh.m_ibuf.data();
					auto idst = m_cache.m_icont.begin<int>();
					for (auto count = mesh.m_ibuf.size(); count-- != 0;)
						*idst++ = *isrc++;
				}

				// Copy the nuggets
				m_cache.m_ncont.resize(mesh.m_nbuf.size());
				auto nptr = m_cache.m_ncont.data();
				for (auto const& n : mesh.m_nbuf)
				{
					auto nugget = NuggetDesc{ n.m_topo, n.m_geom }
						.vrange(n.m_vrange)
						.irange(n.m_irange)
						.flags(ENuggetFlag::RangesCanOverlap);

					if (AllSet(m_out.Parts(), ESceneParts::Materials) && n.m_mat_id < materials.size())
					{
						auto const& mat = materials[n.m_mat_id];
						nugget.mat<MaterialPBR>([&](MaterialPBR& m)
						{
							model_generator::ConfigurePbrMaterial(m_factory, m, mat);
						});
					}
					else
					{
						nugget.mat([&](MaterialSimple& m)
						{
							m.base_colour(Colour32White);
						});
					}

					*nptr++ = std::move(nugget);
				}

				// Emit the model.
				auto model = Create(m_factory, m_cache, m_opts);

				// Add skinning data if present and requested
				if (fbx::Skin skin = mesh.m_skin; skin && AllSet(m_out.Parts(), ESceneParts::Skins))
				{
					assert(m_skels.contains(skin.m_skel_id) && m_skels[skin.m_skel_id] != nullptr);
					constexpr int max_influences_per_vertex = _countof(Skinfluence::m_bones);

					auto skeleton = m_skels[skin.m_skel_id];
					auto const& skel = *skeleton.get();
					auto id_to_idx16 = [&skel](uint32_t id)
					{
						auto idx = s_cast<int16_t>(index_of(skel.m_bone_ids, id));
						assert(idx >= 0 && idx < isize(skel.m_bone_ids) && "Bone id not found in skeleton");
						return idx;
					};
					auto norm_to_u16 = [](double w)
					{
						return s_cast<uint16_t>(std::clamp(w, 0.0, 1.0) * 65535);
					};

					// Read the influences per vertex
					vector<Skinfluence> influences(skin.vert_count());
					for (int vidx = 0, vidx_count = skin.vert_count(); vidx != vidx_count; ++vidx)
					{
						auto const influence_count = skin.influence_count(vidx);
						if (influence_count > max_influences_per_vertex)
							OutputDebugStringA(PR_LINK "Unsupported number of bone influences\n");

						// Convert the bone weights to the compressed format
						auto ibase = skin.m_offsets[vidx];
						auto& influence = influences[vidx];
						for (int i = 0; i != influence_count && i != max_influences_per_vertex; ++i)
						{
							influence.m_bones[i] = id_to_idx16(skin.m_bones[ibase + i]);
							influence.m_weights[i] = norm_to_u16(skin.m_weights[ibase + i]);
						}
					}

					auto skin_index_range = model_generator::SkinIndexRange(std::span<Vert const>(m_cache.m_vcont));
					auto skin_bone_bounds = model_generator::SkinBoneBounds(std::span<Vert const>(m_cache.m_vcont), influences, m_cache.m_m2root);
					model->m_skin = Skin(m_factory, influences, skeleton, skin_index_range.m_min, skin_index_range.m_max, skin_bone_bounds.m_bone_indices, skin_bone_bounds.m_spheres);
				}

				// Store the created mesh
				m_models[mesh.m_mesh_id] = model;
			}

			// Create a model from a hierarchy of mesh instances
			virtual void CreateModel(std::span<fbx::MeshTree const> mesh_tree) override
			{
				ModelTree tree;
				for (auto const& node : mesh_tree)
				{
					tree.push_back(ModelTreeNode{
						.m_o2p = node.m_o2p,
						.m_name = std::string(node.m_name),
						.m_model = m_models[node.m_mesh_id],
						.m_level = node.m_level,
					});
				}
				m_out.Model(std::move(tree));
			}

			// Create a skeleton from a hierarchy of bone instances
			virtual void CreateSkeleton(fbx::Skeleton const& fbxskel)
			{
				// Type conversion from fbx to rdr12
				constexpr auto ToU8 = [](int x) -> uint8_t { return s_cast<uint8_t>(x); };
				constexpr auto ToString32 = [](std::string const& x) -> string32 { return static_cast<string32>(x); };

				auto bone_names = transform<Skeleton::Names>(fbxskel.m_bone_names, ToString32);
				auto hierarchy = transform<Skeleton::Hierarchy>(fbxskel.m_hierarchy, ToU8);

				SkeletonPtr skel(::pr::compute::New<Skeleton>(fbxskel.m_skel_id, fbxskel.m_bone_ids, bone_names, fbxskel.m_o2bp, hierarchy), true);
				m_skels[fbxskel.m_skel_id] = skel;

				/*{
					std::ofstream ofile("E:\\Dump\\LDraw\\PendulumAnimDump2.txt");
					ofile << "Skel: " << skel->m_id << "\n";
					ofile << "  BoneIds:\n"; for (auto x : skel->m_bone_ids) ofile << "    " << x << "\n";
					ofile << "  Names:\n"; for (auto x : skel->m_names) ofile << "    " << x << "\n";
					ofile << "  O2BP:\n"; for (auto x : skel->m_o2bp) ofile << "    " << x << "\n";
					ofile << "  Hierarchy:\n"; for (auto x : skel->m_hierarchy) ofile << "    " << (int)x << "\n";
				}*/

				m_out.Skeleton(std::move(skel));
			}

			// Create an animation from
			virtual bool CreateAnimation(fbx::Animation const& fbxanim)
			{
				// Create an animation for 'fbxanim'
				KeyFrameAnimationPtr anim(::pr::compute::New<KeyFrameAnimation>(fbxanim.m_skel_id, model_generator::KeyCount(fbxanim), fbxanim.m_duration, fbxanim.m_frame_rate), true);

				// The renderer's bone map holds skeleton bone indices, but the FBX map holds scene-wide bone ids.
				// FBX tracks are in the same hierarchy order as the skeleton's bones, so each track's bone index is its track index.
				anim->m_bone_map.resize(fbxanim.m_bone_map.size());
				std::iota(anim->m_bone_map.begin(), anim->m_bone_map.end(), uint16_t(0));

				// Read the key frame data
				anim->m_rotation = fbxanim.m_rotation;
				anim->m_position = fbxanim.m_position;
				anim->m_scale = fbxanim.m_scale;

				// Save the animation
				return m_out.Animation(std::move(anim)) == IModelOut::EResult::Continue;
			}
		} read_out{ factory, out, opts };

		// Load the fbx scene
		auto source_path = opts != nullptr ? opts->m_source_path.string() : std::string{};
		fbx::Scene scene(src, fbx::LoadOptions{
			.use_blender_pbr_material = true,
			.filename = source_path,
			.space_conversion = fbx::ESpaceConversion::TransformRoot,
			.pivot_handling = fbx::EPivotHandling::Retain,
			.target_axes = {
				.right = fbx::ECoordAxis::PosX,
				.up = fbx::ECoordAxis::PosZ,
				.front = fbx::ECoordAxis::NegY,
			},
			.target_unit_meters = 1.0f,
		});
		#if 0
		{
			//hack
			std::ofstream ofile("E:\\Dump\\LDraw\\SceneDump.txt");
			scene.Dump(ofile, fbx::DumpOptions{
				.m_parts =
					ESceneParts::MainObjects |
					ESceneParts::NodeHierarchy |
					ESceneParts::None,
			});
		}
		#endif
		scene.Read(read_out, fbx::ReadOptions{
			.m_parts = out.Parts(),
			.m_mesh_filter = std::bind(&IModelOut::ModelFilter, &out, _1),
			.m_skel_filter = std::bind(&IModelOut::SkeletonFilter, &out, _1),
			.m_anim_filter = std::bind(&IModelOut::AnimationFilter, &out, _1),
			.m_progress = std::bind(&IModelOut::Progress, &out, _1, _2, _3, _4),
		});
	}
	void ModelGenerator::LoadGLTFModel(ResourceFactory& factory, std::istream& src, IModelOut& out, CreateOptions const* opts)
	{
		using namespace geometry;

		// glTF read output adapter
		struct ReadOutput :gltf::IReadOutput
		{
			ResourceFactory& m_factory;
			CreateOptions const* m_opts;
			IModelOut& m_out;
			Cache<> m_cache;
			std::unordered_map<uint32_t, ModelPtr> m_models;
			std::unordered_map<uint32_t, SkeletonPtr> m_skels;

			ReadOutput(ResourceFactory& factory, IModelOut& out, CreateOptions const* opts)
				: m_factory(factory)
				, m_opts(opts)
				, m_out(out)
				, m_cache(0, 0, 0, sizeof(uint32_t))
				, m_models()
				, m_skels()
			{}

			// Create a user-side mesh from 'mesh' and return an opaque handle to it (or null)
			virtual void CreateMesh(gltf::Mesh const& mesh, std::span<gltf::Material const> materials) override
			{
				m_cache.Reset();

				// Name/Bounding box
				m_cache.m_name = mesh.m_name;
				m_cache.m_bbox = mesh.m_bbox;
				m_cache.m_m2root = m4x4::Identity();

				// Copy the verts
				auto vcount = isize(mesh.m_vbuf);
				m_cache.m_vcont.resize(vcount, {});
				auto vptr = m_cache.m_vcont.data();
				for (auto const& v : mesh.m_vbuf)
				{
					SetPCNTI(*vptr, v.m_vert, v.m_colr, v.m_norm, v.m_tex0, v.m_idx0);
					++vptr;
				}

				// Copy optional vertex streams. These streams stay model-owned and are only bound by material/shader paths that ask for them.
				m_cache.m_scont.reserve(mesh.m_vertex_streams.size());
				for (auto const& stream : mesh.m_vertex_streams)
				{
					switch (stream.m_semantic)
					{
						case gltf::VertexStream::ESemantic::TexCoord:
						{
							if (stream.m_channel == 0)
								break;
							if (stream.m_stride <= 0)
								throw std::runtime_error("glTF vertex stream stride must be positive");
							if ((stream.m_data.size() % stream.m_stride) != 0)
								throw std::runtime_error("glTF vertex stream data size is not a multiple of the stride");

							auto stream_count = s_cast<int64_t>(stream.m_data.size() / stream.m_stride);
							if (stream_count != vcount)
								throw std::runtime_error("glTF vertex stream vertex count does not match the mesh vertex count");

							auto name = std::format("{}-TexCoord{}", mesh.m_name, stream.m_channel);
							m_cache.m_scont.push_back(VertexStreamDesc()
								.semantic(vertex_stream::TexCoord(stream.m_channel))
								.data(stream_count, stream.m_stride, stream.m_data)
								.name(name));
							break;
						}
						default:
						{
							throw std::runtime_error("Unsupported glTF vertex stream semantic");
						}
					}
				}

				// Copy indices
				auto icount = isize(mesh.m_ibuf);
				auto idx_stride = vcount > 0xFFFF ? isizeof<uint32_t>() : isizeof<uint16_t>();
				m_cache.m_icont.resize(icount, idx_stride);
				if (idx_stride == sizeof(uint32_t))
				{
					auto iptr = m_cache.m_icont.data<uint32_t>();
					memcpy(iptr, mesh.m_ibuf.data(), mesh.m_ibuf.size() * sizeof(int));
				}
				else
				{
					auto isrc = mesh.m_ibuf.data();
					auto idst = m_cache.m_icont.begin<int>();
					for (auto count = mesh.m_ibuf.size(); count-- != 0;)
						*idst++ = *isrc++;
				}

				// Copy the nuggets
				m_cache.m_ncont.resize(mesh.m_nbuf.size());
				auto nptr = m_cache.m_ncont.data();
				for (auto const& n : mesh.m_nbuf)
				{
					auto nugget = NuggetDesc{ n.m_topo, n.m_geom }
						.vrange(n.m_vrange)
						.irange(n.m_irange)
						.flags(ENuggetFlag::RangesCanOverlap);

					if (AllSet(m_out.Parts(), ESceneParts::Materials) && n.m_mat_id < materials.size())
					{
						auto const& mat = materials[n.m_mat_id];
						nugget.mat<MaterialPBR>([&](MaterialPBR& m)
						{
							model_generator::ConfigurePbrMaterial(m_factory, m, mat);
						});
					}
					else
					{
						nugget.mat([&](MaterialSimple& m)
						{
							m.base_colour(Colour32White);
						});
					}

					*nptr++ = std::move(nugget);
				}

				// Emit the model
				auto model = Create(m_factory, m_cache, m_opts);

				// Add skinning data if present and requested
				if (gltf::Skin skin = mesh.m_skin; skin && AllSet(m_out.Parts(), ESceneParts::Skins))
				{
					assert(m_skels.contains(skin.m_skel_id) && m_skels[skin.m_skel_id] != nullptr);
					constexpr int max_influences_per_vertex = _countof(Skinfluence::m_bones);

					auto skeleton = m_skels[skin.m_skel_id];
					auto const& skel = *skeleton.get();
					auto id_to_idx16 = [&skel](uint32_t id)
					{
						auto idx = s_cast<int16_t>(index_of(skel.m_bone_ids, id));
						assert(idx >= 0 && idx < isize(skel.m_bone_ids) && "Bone id not found in skeleton");
						return idx;
					};
					auto norm_to_u16 = [](double w)
					{
						return s_cast<uint16_t>(std::clamp(w, 0.0, 1.0) * 65535);
					};

					// Read the influences per vertex
					vector<Skinfluence> influences(skin.vert_count());
					for (int vidx = 0, vidx_count = skin.vert_count(); vidx != vidx_count; ++vidx)
					{
						auto const influence_count = skin.influence_count(vidx);
						if (influence_count > max_influences_per_vertex)
							OutputDebugStringA(PR_LINK "Unsupported number of bone influences\n");

						auto ibase = skin.m_offsets[vidx];
						auto& influence = influences[vidx];
						for (int i = 0; i != influence_count && i != max_influences_per_vertex; ++i)
						{
							influence.m_bones[i] = id_to_idx16(skin.m_bones[ibase + i]);
							influence.m_weights[i] = norm_to_u16(skin.m_weights[ibase + i]);
						}
					}

					auto skin_index_range = model_generator::SkinIndexRange(std::span<Vert const>(m_cache.m_vcont));
					auto skin_bone_bounds = model_generator::SkinBoneBounds(std::span<Vert const>(m_cache.m_vcont), influences, m_cache.m_m2root);
					model->m_skin = Skin(m_factory, influences, skeleton, skin_index_range.m_min, skin_index_range.m_max, skin_bone_bounds.m_bone_indices, skin_bone_bounds.m_spheres);
				}

				// Store the created mesh
				m_models[mesh.m_mesh_id] = model;
			}

			// Create a model from a hierarchy of mesh instances
			virtual void CreateModel(std::span<gltf::MeshTree const> mesh_tree) override
			{
				ModelTree tree;
				for (auto const& node : mesh_tree)
				{
					tree.push_back(ModelTreeNode{
						.m_o2p = node.m_o2p,
						.m_name = std::string(node.m_name),
						.m_model = m_models[node.m_mesh_id],
						.m_level = node.m_level,
					});
				}
				m_out.Model(std::move(tree));
			}

			// Create a skeleton from a hierarchy of bone instances
			virtual void CreateSkeleton(gltf::Skeleton const& gltfskel)
			{
				constexpr auto ToU8 = [](int x) -> uint8_t { return s_cast<uint8_t>(x); };
				constexpr auto ToString32 = [](std::string const& x) -> string32 { return static_cast<string32>(x); };

				auto bone_names = transform<Skeleton::Names>(gltfskel.m_bone_names, ToString32);
				auto hierarchy = transform<Skeleton::Hierarchy>(gltfskel.m_hierarchy, ToU8);

				SkeletonPtr skel(::pr::compute::New<Skeleton>(gltfskel.m_skel_id, gltfskel.m_bone_ids, bone_names, gltfskel.m_o2bp, hierarchy), true);
				m_skels[gltfskel.m_skel_id] = skel;
				m_out.Skeleton(std::move(skel));
			}

			// Create an animation
			virtual bool CreateAnimation(gltf::Animation const& gltfanim)
			{
				KeyFrameAnimationPtr anim(::pr::compute::New<KeyFrameAnimation>(gltfanim.m_skel_id, model_generator::KeyCount(gltfanim), gltfanim.m_duration, gltfanim.m_frame_rate), true);

				// The renderer's bone map holds skeleton bone indices. glTF tracks are already in skeleton bone order, so each track's bone index is its track index.
				anim->m_bone_map.resize(gltfanim.m_bone_map.size());
				std::iota(anim->m_bone_map.begin(), anim->m_bone_map.end(), uint16_t(0));
				anim->m_rotation = gltfanim.m_rotation;
				anim->m_position = gltfanim.m_position;
				anim->m_scale = gltfanim.m_scale;

				return m_out.Animation(std::move(anim)) == IModelOut::EResult::Continue;
			}
		} read_out{ factory, out, opts };

		// Load the glTF scene from stream
		auto source_path = opts != nullptr ? opts->m_source_path.string() : std::string{};
		gltf::Scene scene(src, gltf::LoadOptions{
			.filename = source_path,
		});
		scene.Read(read_out, gltf::ReadOptions{
			.m_parts = out.Parts(),
			.m_mesh_filter = std::bind(&IModelOut::ModelFilter, &out, _1),
			.m_skel_filter = std::bind(&IModelOut::SkeletonFilter, &out, _1),
			.m_anim_filter = std::bind(&IModelOut::AnimationFilter, &out, _1),
			.m_progress = std::bind(&IModelOut::Progress, &out, _1, _2, _3, _4),
		});
	}
	void ModelGenerator::LoadModel(geometry::EModelFileFormat format, ResourceFactory& factory, std::istream& src, IModelOut& mout, CreateOptions const* opts)
	{
		using namespace geometry;
		switch (format)
		{
			case EModelFileFormat::P3D:    LoadP3DModel(factory, src, mout, opts); break;
			case EModelFileFormat::Max3DS: Load3DSModel(factory, src, mout, opts); break;
			case EModelFileFormat::STL:    LoadSTLModel(factory, src, mout, opts); break;
			case EModelFileFormat::FBX:    LoadFBXModel(factory, src, mout, opts); break;
			case EModelFileFormat::GLTF:   LoadGLTFModel(factory, src, mout, opts); break;
			case EModelFileFormat::GLB:    LoadGLTFModel(factory, src, mout, opts); break;
			default: throw std::runtime_error("Unsupported model file format");
		}
	}

	// Text *******************************************************************************
	// Create a quad containing text.
	// 'text' is the complete text to render into the quad.
	// 'formatting' defines regions in the text to apply formatting to.
	// 'layout' is global text layout information.
	// 'scale' controls the size of the output quad. Scale of 1 => 100pt = 1m
	// 'axis_id' is the forward direction of the quad
	// 'dim_out' is 'xy' = size of text in pixels, 'zw' = size of quad in pixels
	ModelPtr ModelGenerator::Text(ResourceFactory& factory, std::wstring_view text, std::span<TextFormat const> formatting, TextLayout const& layout, float scale, AxisId axis_id, v4& dim_out, CreateOptions const* opts)
	{
		// Texture sizes are in physical pixels, but D2D operates in DIP so we need to determine
		// the size in physical pixels on this device that correspond to the returned metrics.
		// From: https://msdn.microsoft.com/en-us/library/windows/desktop/ff684173%28v=vs.85%29.aspx?f=255&MSPPError=-2147217396
		// "Direct2D automatically performs scaling to match the DPI setting.
		//  In Direct2D, coordinates are measured in units called device-independent pixels (DIPs).
		//  A DIP is defined as 1/96th of a logical inch. In Direct2D, all drawing operations are
		//  specified in DIPs and then scaled to the current DPI setting."
		D3DPtr<IDWriteFactory> dwrite;
		Check(DWriteCreateFactory(DWRITE_FACTORY_TYPE_SHARED, __uuidof(IDWriteFactory), (IUnknown**)dwrite.address_of()));

		// Get the default format
		auto def = !formatting.empty() && !formatting[0].empty() ? formatting[0] : TextFormat();

		// Determine if the model requires alpha blending.
		// Consider alpha = 0 as not requiring blending, Alpha clip will be used instead
		auto has_alpha = HasAlpha(layout.m_bk_colour) || HasAlpha(def.m_font.m_colour);

		// Create the default font
		D3DPtr<IDWriteTextFormat> text_format;
		Check(dwrite->CreateTextFormat(def.m_font.m_name.c_str(), nullptr, def.m_font.m_weight, def.m_font.m_style, def.m_font.m_stretch, def.m_font.m_size, L"en-US", text_format.address_of()));

		// Create a text layout interface
		D3DPtr<IDWriteTextLayout> text_layout;
		Check(dwrite->CreateTextLayout(text.data(), UINT32(text.size()), text_format.get(), layout.m_dim.x, layout.m_dim.y, text_layout.address_of()));
		text_layout->SetTextAlignment(layout.m_align_h);
		text_layout->SetParagraphAlignment(layout.m_align_v);
		text_layout->SetWordWrapping(layout.m_word_wrapping);

		// Apply the formatting
		for (auto& fmt : formatting)
		{
			// A null range can be used to set the default font/style for the whole string
			if (fmt.empty())
				continue;

			// Font changes
			if (fmt.m_font.m_name      != def.m_font.m_name      ) text_layout->SetFontFamilyName(fmt.m_font.m_name.c_str() , fmt.m_range);
			if (fmt.m_font.m_size      != def.m_font.m_size      ) text_layout->SetFontSize      (fmt.m_font.m_size         , fmt.m_range);
			if (fmt.m_font.m_weight    != def.m_font.m_weight    ) text_layout->SetFontWeight    (fmt.m_font.m_weight       , fmt.m_range);
			if (fmt.m_font.m_style     != def.m_font.m_style     ) text_layout->SetFontStyle     (fmt.m_font.m_style        , fmt.m_range);
			if (fmt.m_font.m_stretch   != def.m_font.m_stretch   ) text_layout->SetFontStretch   (fmt.m_font.m_stretch      , fmt.m_range);
			if (fmt.m_font.m_underline != def.m_font.m_underline ) text_layout->SetUnderline     (fmt.m_font.m_underline    , fmt.m_range);
			if (fmt.m_font.m_strikeout != def.m_font.m_strikeout ) text_layout->SetStrikethrough (fmt.m_font.m_strikeout    , fmt.m_range);

			// Record if any of the text has alpha
			has_alpha |= HasAlpha(fmt.m_font.m_colour);
		}

		// Measure the formatted text
		DWRITE_TEXT_METRICS metrics;
		Check(text_layout->GetMetrics(&metrics));

		// The size of the text in device independent pixels, including padding.
		auto dip_size = v2(
			metrics.widthIncludingTrailingWhitespace + layout.m_padding.left + layout.m_padding.right,
			metrics.height + layout.m_padding.top + layout.m_padding.bottom);

		// DIP is defined as 1/96th of a logical inch (= 0.2645833 mm/px)
		// Font size 12pt is 16px high = 4.233mm (1pt = 1/72th of an inch)
		// Can choose the size arbitrarily so defaulting to 1pt = 1cm. 'scale' can be used to adjust this.
		constexpr float pt_to_px = 96.0f / 72.0f;  // This is used to find the required texture size.
		const float pt_to_m = 0.00828491f * scale; // This is used to create the quad as a multiple of the text size.

		// Determine the required texture size. This is controlled by the font size only.
		// DWrite draws in absolute pixels so there is no point in trying to scale the texture.
		auto text_size = dip_size;
		auto texture_size = Max(Ceil(text_size * pt_to_px), { 1, 1 });

		// Create a texture large enough to contain the text, and render the text into it
		constexpr auto format = DXGI_FORMAT_B8G8R8A8_UNORM;
		ResDesc td = ResDesc::Tex2D(Image{ s_cast<int>(texture_size.x), s_cast<int>(texture_size.y), nullptr, format }, 1)
			.heap_flags(D3D12_HEAP_FLAG_SHARED)
			.usage(EUsage::RenderTarget|EUsage::SimultaneousAccess)
			.clear(format, To<D3DCOLORVALUE>(layout.m_bk_colour))
			;
		TextureDesc tdesc = TextureDesc(AutoId, td).has_alpha(has_alpha).name("text_quad");
		auto tex = factory.CreateTexture2D(tdesc);

		// Render the text using DWrite
		{
			// Get a D2D device context to draw on the texture
			auto dc = tex->GetD2DeviceContext();

			// Apply different colours to text ranges
			for (auto& fmt : formatting)
			{
				if (fmt.empty()) continue;
				if (fmt.m_font.m_colour != def.m_font.m_colour)
				{
					D3DPtr<ID2D1SolidColorBrush> brush;
					Check(dc->CreateSolidColorBrush(To<D3DCOLORVALUE>(fmt.m_font.m_colour), brush.address_of()));
					brush->SetOpacity(fmt.m_font.m_colour.a);

					// Apply the colour
					text_layout->SetDrawingEffect(brush.get(), fmt.m_range);
				}
			}

			// Create the default text colour brush
			D3DPtr<ID2D1SolidColorBrush> brush_fr;
			Check(dc->CreateSolidColorBrush(To<D3DCOLORVALUE>(def.m_font.m_colour), brush_fr.address_of()));
			brush_fr->SetOpacity(def.m_font.m_colour.a);

			// Create the default text colour brush
			D3DPtr<ID2D1SolidColorBrush> brush_bk;
			Check(dc->CreateSolidColorBrush(To<D3DCOLORVALUE>(layout.m_bk_colour), brush_bk.address_of()));
			brush_bk->SetOpacity(layout.m_bk_colour.a);

			// Draw the string
			dc->BeginDraw();
			dc->Clear(To<D3DCOLORVALUE>(layout.m_bk_colour));
			dc->SetTextAntialiasMode(D2D1_TEXT_ANTIALIAS_MODE_DEFAULT);
			dc->DrawTextLayout({ layout.m_padding.left, layout.m_padding.top }, text_layout.get(), brush_fr.get(), D2D1_DRAW_TEXT_OPTIONS_NONE);
			Check(dc->EndDraw());
		}

		// Create a quad using this texture
		auto [vcount, icount] = geometry::QuadSize(1);

		// Return the text metrics size and the texture size
		dim_out = v4(text_size, texture_size);

		// Set the texture coordinates to match the text metrics and the quad size
		auto t2q = m4x4::Scale(text_size.x/texture_size.x, text_size.y/texture_size.y, 1.0f, v4::Origin()) * m4x4(v4::XAxis(), -v4::YAxis(), v4::ZAxis(), v4(0, 1, 0, 1));

		// Generate the geometry
		Cache cache{vcount, icount, 0, sizeof(uint16_t)};
		auto vptr = cache.m_vcont.data();
		auto iptr = cache.m_icont.data<uint16_t>();
		auto props = geometry::Quad(axis_id, layout.m_anchor, text_size.x * pt_to_m, text_size.y * pt_to_m, iv2::Zero(), Colour32White, t2q,
			[&](v4 p, Colour32 c, v4 n, v2 t) { SetPCNT(*vptr++, p, Colour(c), n, t); },
			[&](int idx) { *iptr++ = s_cast<uint16_t>(idx); });

		// Create a nugget
		cache.m_ncont.push_back(
			NuggetDesc(ETopo::TriList, props.m_geom & ~EGeom::Norm)
				.mat([&](MaterialSimple& m) { m.base_texture(tex, factory.CreateSampler(EStockSampler::AnisotropicClamp)); })
				.alpha_geom(has_alpha)
			);

		cache.m_bbox = props.m_bbox;

		// Create the model
		return Create(factory, cache, opts);
	}
	ModelPtr ModelGenerator::Text(ResourceFactory& factory, std::wstring_view text, std::span<TextFormat const> formatting, TextLayout const& layout, float scale, AxisId axis_id, CreateOptions const* opts)
	{
		v4 dim_out;
		return Text(factory, text, formatting, layout, scale, axis_id, dim_out, opts);
	}
	ModelPtr ModelGenerator::Text(ResourceFactory& factory, std::wstring_view text, TextFormat const& formatting, TextLayout const& layout, float scale, AxisId axis_id, v4& dim_out, CreateOptions const* opts)
	{
		return Text(factory, text, { &formatting, 1 }, layout, scale, axis_id, dim_out, opts);
	}
	ModelPtr ModelGenerator::Text(ResourceFactory& factory, std::wstring_view text, TextFormat const& formatting, TextLayout const& layout, float scale, AxisId axis_id, CreateOptions const* opts)
	{
		v4 dim_out;
		return Text(factory, text, { &formatting, 1 }, layout, scale, axis_id, dim_out, opts);
	}
}
