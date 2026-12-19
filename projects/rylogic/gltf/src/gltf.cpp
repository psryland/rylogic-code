//********************************
// glTF Model loader
//  Copyright (c) Rylogic Ltd 2025
//********************************
#include <algorithm>
#include <concepts>
#include <memory>
#include <string>
#include <vector>
#include <unordered_map>
#include <unordered_set>
#include <string_view>
#include <functional>
#include <atomic>
#include <cmath>
#include <mutex>
#include <sstream>

#include <Windows.h>

#define CGLTF_IMPLEMENTATION
#include "cgltf/cgltf.h"

#include "pr/common/assert_reporting.h"
#include "pr/common/to.h"
#include "pr/common/cast.h"
#include "pr/common/bit_fields.h"
#include "pr/geometry/gltf.h"
#include "pr/geometry/common.h"
#include "pr/container/vector.h"
#include "pr/math/math.h"
#include "pr/math/conversion.h"

using namespace pr;
using namespace pr::math;
using namespace pr::geometry::gltf;

namespace pr
{
	template <typename T> requires (requires (T t) { t == nullptr; })
	static constexpr T NullCheck(T ptr, std::string_view msg)
	{
		if (!(ptr == nullptr)) return ptr;
		throw std::runtime_error(std::string(msg));
	}

	// Convert cgltf result to string
	inline std::string ResultToString(cgltf_result result)
	{
		switch (result)
		{
			case cgltf_result_success: return "success";
			case cgltf_result_data_too_short: return "data too short";
			case cgltf_result_unknown_format: return "unknown format";
			case cgltf_result_invalid_json: return "invalid JSON";
			case cgltf_result_invalid_gltf: return "invalid glTF";
			case cgltf_result_invalid_options: return "invalid options";
			case cgltf_result_file_not_found: return "file not found";
			case cgltf_result_io_error: return "IO error";
			case cgltf_result_out_of_memory: return "out of memory";
			case cgltf_result_legacy_gltf: return "legacy glTF";
			default: return "unknown error";
		}
	}

	// Convert from cgltf types to Rylogic types
	inline v2 ToV2(cgltf_float const* f)
	{
		return v2{ f[0], f[1] };
	}
	inline v3 ToV3(cgltf_float const* f)
	{
		return v3{ f[0], f[1], f[2] };
	}
	inline v4 ToV4(cgltf_float const* f, float w)
	{
		return v4{ f[0], f[1], f[2], w };
	}
	inline quat ToQuat(cgltf_float const* f)
	{
		return quat{ f[0], f[1], f[2], f[3] };
	}
	inline Colour ToColour(cgltf_float const* f, int count)
	{
		return Colour{
			count > 0 ? f[0] : 1.0f,
			count > 1 ? f[1] : 1.0f,
			count > 2 ? f[2] : 1.0f,
			count > 3 ? f[3] : 1.0f,
		};
	}
	inline m4x4 ToM4x4(cgltf_float const* m)
	{
		// glTF uses column-major matrices: m[col*4+row]
		return m4x4{
			v4{ m[0], m[1], m[2], m[3] },
			v4{ m[4], m[5], m[6], m[7] },
			v4{ m[8], m[9], m[10], m[11] },
			v4{ m[12], m[13], m[14], m[15] },
		};
	}
	inline m4x4 NodeLocalTransform(cgltf_node const* node)
	{
		cgltf_float mat[16];
		cgltf_node_transform_local(node, mat);
		return ToM4x4(mat);
	}

	// Decompose an affine transform into position, rotation, and scale. Throws if 'm' contains shear or reflection,
	// or non-uniform scale when 'uniform_scale' is true, because a rotation and per-axis scale cannot represent them.
	inline xform DecomposeTransform(m4x4 const& m, bool uniform_scale, std::string_view what)
	{
		// Separate the scale from the rotation, then check the remainder is a pure rotation
		constexpr float tol = 1e-4f;
		auto [rot, scale] = Normalise(m.rot);
		auto sheared = !IsOrthogonal(rot, tol) || Determinant(rot) <= 0;
		auto nonuniform = Abs(scale.x - scale.y) > tol * scale.x || Abs(scale.x - scale.z) > tol * scale.x;
		if (sheared || (uniform_scale && nonuniform))
			throw std::runtime_error(std::string(what) + " has non-uniform scale or shear, which animation tracks cannot represent");

		return xform{ m.pos, quat(rot), v4{ scale.x, scale.y, scale.z, 1 } };
	}

	inline geometry::ETopo ToETopo(cgltf_primitive_type type)
	{
		using namespace pr::geometry;
		switch (type)
		{
			case cgltf_primitive_type_points: return ETopo::PointList;
			case cgltf_primitive_type_lines: return ETopo::LineList;
			case cgltf_primitive_type_line_strip: return ETopo::LineStrip;
			case cgltf_primitive_type_triangles: return ETopo::TriList;
			case cgltf_primitive_type_triangle_strip: return ETopo::TriStrip;
			default: return ETopo::TriList;
		}
	}

	// Convert glTF sampler wrap modes to the format-neutral material texture representation.
	inline ETextureWrap ToTextureWrap(cgltf_wrap_mode mode)
	{
		switch (static_cast<int>(mode))
		{
			case 0:
			case cgltf_wrap_mode_repeat:
			{
				return ETextureWrap::Repeat;
			}
			case cgltf_wrap_mode_clamp_to_edge:
			{
				return ETextureWrap::ClampToEdge;
			}
			case cgltf_wrap_mode_mirrored_repeat:
			{
				return ETextureWrap::MirroredRepeat;
			}
			default:
			{
				throw std::runtime_error("Unknown glTF texture wrap mode");
			}
		}
	}

	// Convert glTF sampler filters to the nearest View3D importer-level filter intent.
	inline ETextureFilter ToTextureFilter(cgltf_filter_type filter)
	{
		switch (filter)
		{
			case cgltf_filter_type_undefined:
			case cgltf_filter_type_linear:
			case cgltf_filter_type_linear_mipmap_nearest:
			case cgltf_filter_type_nearest_mipmap_linear:
			case cgltf_filter_type_linear_mipmap_linear:
			{
				return ETextureFilter::Linear;
			}
			case cgltf_filter_type_nearest:
			case cgltf_filter_type_nearest_mipmap_nearest:
			{
				return ETextureFilter::Nearest;
			}
			default:
			{
				throw std::runtime_error("Unknown glTF texture filter");
			}
		}
	}

	// Convert glTF alpha mode to the importer material representation.
	inline EAlphaMode ToAlphaMode(cgltf_alpha_mode mode)
	{
		switch (mode)
		{
			case cgltf_alpha_mode_opaque:
			{
				return EAlphaMode::Opaque;
			}
			case cgltf_alpha_mode_mask:
			{
				return EAlphaMode::Mask;
			}
			case cgltf_alpha_mode_blend:
			{
				return EAlphaMode::Blend;
			}
			default:
			{
				throw std::runtime_error("Unknown glTF alpha mode");
			}
		}
	}

	// Return the texture-coordinate set selected by a texture view after applying supported extension overrides.
	inline int EffectiveTexCoord(cgltf_texture_view const& view)
	{
		if (view.has_transform && view.transform.has_texcoord)
			return static_cast<int>(view.transform.texcoord);

		return static_cast<int>(view.texcoord);
	}

	// Add the KHR_texture_transform affine transform to an imported texture reference.
	inline void ApplyTextureTransform(cgltf_texture_view const& view, Material::Texture& tex)
	{
		if (!view.has_transform)
			return;

		auto const& transform = view.transform;
		auto const sx = transform.scale[0];
		auto const sy = transform.scale[1];
		auto const ox = transform.offset[0];
		auto const oy = transform.offset[1];
		auto const c = std::cos(transform.rotation);
		auto const s = std::sin(transform.rotation);

		// KHR_texture_transform applies translation * rotation * scale to column-vector UVs. Store the output rows so the shader can dot with [u,v,1].
		tex.m_uv_transform.m_x = v4{ c * sx, -s * sy, ox, 0.0f };
		tex.m_uv_transform.m_y = v4{ s * sx,  c * sy, oy, 0.0f };
	}

	// Convert a cgltf texture view to a transient material texture description.
	inline Material::Texture ToTexture(cgltf_texture_view const& view)
	{
		Material::Texture tex = {};
		tex.m_texcoord = EffectiveTexCoord(view);
		ApplyTextureTransform(view, tex);
		tex.m_scale = view.scale;

		auto const* texture = view.texture;
		if (texture == nullptr)
			return tex;

		if (auto const* sampler = texture->sampler; sampler != nullptr)
		{
			tex.m_wrap_s = ToTextureWrap(sampler->wrap_s);
			tex.m_wrap_t = ToTextureWrap(sampler->wrap_t);
			tex.m_min_filter = ToTextureFilter(sampler->min_filter);
			tex.m_mag_filter = ToTextureFilter(sampler->mag_filter);
		}

		auto const* image = texture->image;
		if (image == nullptr)
			return tex;

		tex.m_name = image->name ? image->name : (texture->name ? texture->name : "");
		tex.m_uri = image->uri ? image->uri : "";
		tex.m_mime_type = image->mime_type ? image->mime_type : "";

		if (image->buffer_view != nullptr)
		{
			auto const* data = cgltf_buffer_view_data(image->buffer_view);
			if (data != nullptr)
				tex.m_data = std::span<uint8_t const>{ data, image->buffer_view->size };
		}

		return tex;
	}
}
namespace pr::geometry::gltf
{
	static constexpr Vert NoVert = {
		.m_vert = Zero<v4>(), 
		.m_colr = ColourWhite,
		.m_norm = Zero<v4>(),
		.m_tex0 = Zero<v2>(),
		.m_idx0 = {NoIndex, 0} };

	struct SkinData
	{
		uint32_t m_skel_id = NoId;
		vector<int> m_offsets;
		vector<uint32_t> m_bones;
		vector<float> m_weights;

		void Reset()
		{
			m_skel_id = NoId;
			m_offsets.resize(0);
			m_bones.resize(0);
			m_weights.resize(0);
		}
		operator Skin() const
		{
			return Skin{
				.m_skel_id = m_skel_id,
				.m_offsets = m_offsets,
				.m_bones = m_bones,
				.m_weights = m_weights,
			};
		}
	};
	struct SkeletonData
	{
		uint32_t m_skel_id = NoId;
		std::string m_name;
		vector<uint32_t> m_bone_ids;
		vector<std::string> m_bone_names;
		vector<m4x4> m_o2bp;
		vector<int> m_hierarchy;

		void Reset()
		{
			m_skel_id = NoId;
			m_name = "";
			m_bone_ids.resize(0);
			m_bone_names.resize(0);
			m_o2bp.resize(0);
			m_hierarchy.resize(0);
		}
		operator Skeleton() const
		{
			assert(
				isize(m_bone_ids) == isize(m_bone_names) &&
				isize(m_bone_ids) == isize(m_o2bp) &&
				isize(m_bone_ids) == isize(m_hierarchy)
			);
			return Skeleton{
				.m_skel_id = m_skel_id,
				.m_name = m_name,
				.m_bone_ids = m_bone_ids,
				.m_bone_names = m_bone_names,
				.m_o2bp = m_o2bp,
				.m_hierarchy = m_hierarchy,
			};
		}
	};
	struct AnimationData
	{
		uint32_t m_skel_id = NoId;
		double m_duration = 0;
		double m_frame_rate = 30.0;
		std::string m_name;
		vector<uint16_t, 0> m_bone_map;
		vector<quat, 0> m_rotation;
		vector<v3, 0> m_position;
		vector<v3, 0> m_scale;

		void Reset()
		{
			m_skel_id = NoId;
			m_duration = 0.0;
			m_frame_rate = 30.0;
			m_bone_map.resize(0);
			m_rotation.resize(0);
			m_position.resize(0);
			m_scale.resize(0);
		}
		operator Animation() const
		{
			return Animation{
				.m_skel_id = m_skel_id,
				.m_duration = m_duration,
				.m_frame_rate = m_frame_rate,
				.m_name = m_name,
				.m_bone_map = m_bone_map,
				.m_rotation = m_rotation,
				.m_position = m_position,
				.m_scale = m_scale,
			};
		}
	};
	struct MeshData
	{
		struct VertexStreamData
		{
			VertexStream::ESemantic m_semantic = VertexStream::ESemantic::TexCoord;
			int m_channel = 0;
			int m_stride = 0;
			vector<std::byte> m_data;

			// Append one element to this vertex stream.
			void Append(std::span<std::byte const> data)
			{
				assert(isize(data) == m_stride);
				m_data.insert(m_data.end(), data.begin(), data.end());
			}

			// Append one zero-initialised element to this vertex stream.
			void AppendZero()
			{
				m_data.resize(m_data.size() + m_stride, std::byte{});
			}

			// Return a public view over this vertex stream.
			operator VertexStream() const
			{
				return VertexStream{
					.m_semantic = m_semantic,
					.m_channel = m_channel,
					.m_stride = m_stride,
					.m_data = m_data,
				};
			}
		};

		uint32_t m_mesh_id = NoId;
		std::string m_name;
		vector<Vert> m_vbuf;
		vector<int> m_ibuf;
		vector<Nugget> m_nbuf;
		vector<VertexStream> m_vb_streams;
		vector<VertexStreamData> m_vertex_stream_data;
		SkinData m_skin = {};
		BBox m_bbox = {};

		void Reset()
		{
			m_mesh_id = NoId;
			m_name.resize(0);
			m_vbuf.resize(0);
			m_ibuf.resize(0);
			m_nbuf.resize(0);
			m_vb_streams.resize(0);
			m_vertex_stream_data.resize(0);
			m_skin.Reset();
			m_bbox = BBox::Reset();
		}
		operator Mesh()
		{
			m_vb_streams.resize(0);
			m_vb_streams.reserve(m_vertex_stream_data.size());
			for (auto const& stream : m_vertex_stream_data)
				m_vb_streams.push_back(stream);

			return Mesh{
				.m_mesh_id = m_mesh_id,
				.m_name = m_name,
				.m_vbuf = m_vbuf,
				.m_ibuf = m_ibuf,
				.m_nbuf = m_nbuf,
				.m_vertex_streams = m_vb_streams,
				.m_skin = Skin{
					.m_skel_id = m_skin.m_skel_id,
					.m_offsets = m_skin.m_offsets,
					.m_bones = m_skin.m_bones,
					.m_weights = m_skin.m_weights,
				},
				.m_bbox = m_bbox,
			};
		}
	};

	// Return the index of an element in the cgltf data arrays
	inline uint32_t MeshIndex(cgltf_data const& data, cgltf_mesh const* mesh)
	{
		return mesh ? s_cast<uint32_t>(mesh - data.meshes) : NoId;
	}
	inline uint32_t MaterialIndex(cgltf_data const& data, cgltf_material const* mat)
	{
		return mat ? s_cast<uint32_t>(mat - data.materials) : NoId;
	}
	inline uint32_t SkinIndex(cgltf_data const& data, cgltf_skin const* skin)
	{
		return skin ? s_cast<uint32_t>(skin - data.skins) : NoId;
	}
	inline uint32_t NodeIndex(cgltf_data const& data, cgltf_node const* node)
	{
		return node ? s_cast<uint32_t>(node - data.nodes) : NoId;
	}

	// One joint of a skin in skeleton bone order
	struct JointOrder
	{
		int m_joint; // Index into the skin's joint list
		int m_level; // Hierarchy level. Root bones are level 0
	};

	// Return the joints of 'skin' in depth-first order, so that each bone's parent is the nearest earlier bone with a smaller level.
	// glTF joint order is arbitrary, and skeleton bones and animation tracks both use this order.
	inline vector<JointOrder> DepthFirstJoints(cgltf_skin const& skin)
	{
		// Find each joint's nearest ancestor that is also a joint of this skin
		auto joint_count = s_cast<int>(skin.joints_count);
		std::unordered_map<cgltf_node const*, int> joint_map;
		joint_map.reserve(joint_count);
		for (int ji = 0; ji != joint_count; ++ji)
			joint_map[skin.joints[ji]] = ji;

		vector<int> joint_parent(joint_count, -1);
		for (int ji = 0; ji != joint_count; ++ji)
		{
			// Skip intermediate nodes that are not joints
			for (auto* p = skin.joints[ji]->parent; p != nullptr; p = p->parent)
			{
				auto it = joint_map.find(p);
				if (it == joint_map.end()) continue;
				joint_parent[ji] = it->second;
				break;
			}
		}

		// Emit each root joint followed by its descendants
		vector<JointOrder> order;
		order.reserve(joint_count);
		auto emit = [&](auto& self, int ji, int level) -> void
		{
			// Add this joint, then its descendants
			order.push_back(JointOrder{ .m_joint = ji, .m_level = level });
			for (int ci = 0; ci != joint_count; ++ci)
			{
				if (joint_parent[ci] != ji) continue;
				self(self, ci, level + 1);
			}
		};
		for (int ji = 0; ji != joint_count; ++ji)
		{
			if (joint_parent[ji] != -1) continue;
			emit(emit, ji, 0);
		}
		return order;
	}

	// Walk the node hierarchy depth first
	template <std::invocable<cgltf_node const*, int> Callback>
	inline void WalkHierarchy(cgltf_node const* node, int level, Callback cb)
	{
		if (!cb(node, level))
			return;
		for (cgltf_size i = 0; i != node->children_count; ++i)
			WalkHierarchy(node->children[i], level + 1, cb);
	}

	// Read data from a scene and output it to the caller
	struct Reader
	{
		struct Influence
		{
			vector<uint32_t, 8> m_bones;
			vector<float, 8> m_weights;
		};
		using Materials = vector<Material, 2>;

		cgltf_data const& m_data;
		ReadOptions const& m_opts;
		IReadOutput& m_out;

		// Cache
		MeshData m_mesh;
		Materials m_materials;

		Reader(cgltf_data const& data, ReadOptions const& opts, IReadOutput& out)
			: m_data(data)
			, m_opts(opts)
			, m_out(out)
			, m_mesh()
			, m_materials()
		{
			m_materials.push_back({});
		}

		// Read the scene
		void Do()
		{
			if (AllSet(m_opts.m_parts, EParts::Materials))
				ReadMaterials();
			if (AllSet(m_opts.m_parts, EParts::Skeletons))
				ReadSkeletons();
			if (AllSet(m_opts.m_parts, EParts::Meshes))
				ReadGeometry();
			if (AllSet(m_opts.m_parts, EParts::Animation))
				ReadAnimation();
		}

		// Read the materials
		void ReadMaterials()
		{
			if (m_data.materials_count == 0)
			{
				m_materials.resize(1, {});
				return;
			}

			m_materials.resize(0);
			m_materials.reserve(m_data.materials_count);
			for (cgltf_size i = 0; i != m_data.materials_count; ++i)
			{
				Progress(1LL + i, m_data.materials_count, "Reading materials...");

				auto const& cgmat = m_data.materials[i];
				Material mat = {};
				mat.m_mat_id = s_cast<uint32_t>(i);
				mat.m_name = cgmat.name ? cgmat.name : "";

				if (cgmat.has_pbr_metallic_roughness)
				{
					auto const& pbr = cgmat.pbr_metallic_roughness;
					mat.m_base_colour = ToColour(pbr.base_color_factor, 4);
					mat.m_metallic = pbr.metallic_factor;
					mat.m_roughness = pbr.roughness_factor;
					mat.m_base_colour_texture = ToTexture(pbr.base_color_texture);
					mat.m_metallic_roughness_texture = ToTexture(pbr.metallic_roughness_texture);
				}
				else if (cgmat.has_pbr_specular_glossiness)
				{
					auto const& pbr = cgmat.pbr_specular_glossiness;
					mat.m_base_colour = ToColour(pbr.diffuse_factor, 4);
					mat.m_base_colour_texture = ToTexture(pbr.diffuse_texture);
					mat.m_metallic = 0.0f;
					mat.m_roughness = std::clamp(1.0f - pbr.glossiness_factor, 0.0f, 1.0f);
				}

				mat.m_emissive = ToColour(cgmat.emissive_factor, 3);
				if (cgmat.has_emissive_strength)
					mat.m_emissive *= cgmat.emissive_strength.emissive_strength;

				mat.m_emissive_texture = ToTexture(cgmat.emissive_texture);
				mat.m_normal_texture = ToTexture(cgmat.normal_texture);
				mat.m_alpha_mode = ToAlphaMode(cgmat.alpha_mode);
				mat.m_alpha_cutoff = cgmat.alpha_cutoff;
				mat.m_double_sided = cgmat.double_sided != 0;

				m_materials.push_back(mat);
			}
		}

		// Read meshes from the glTF scene
		void ReadGeometry()
		{
			// glTF meshes are separate from nodes. Nodes reference meshes by pointer.
			// First, output each unique mesh. Then build a tree of node instances.
			for (cgltf_size mi = 0; mi != m_data.meshes_count; ++mi)
			{
				auto const& cgmesh = m_data.meshes[mi];

				// Filter check: see if any node using this mesh passes the filter
				if (m_opts.m_mesh_filter)
				{
					auto used = false;
					for (cgltf_size ni = 0; ni != m_data.nodes_count && !used; ++ni)
					{
						auto const& node = m_data.nodes[ni];
						if (node.mesh != &cgmesh) continue;
						std::string_view name = node.name ? node.name : "";
						used = m_opts.m_mesh_filter(name);
					}
					if (!used) continue;
				}

				ReadMesh(cgmesh, s_cast<uint32_t>(mi));
				m_out.CreateMesh(m_mesh, m_materials);
			}

			// Build the mesh tree from the scene hierarchy
			auto const* scene = m_data.scene ? m_data.scene : (m_data.scenes_count > 0 ? &m_data.scenes[0] : nullptr);
			if (scene == nullptr) return;

			vector<MeshTree> mesh_tree;
			mesh_tree.reserve(m_data.nodes_count);

			// Only nodes that instance a read mesh appear in the tree. Other nodes contribute only their transforms.
			auto is_mesh_node = [this](cgltf_node const* node)
			{
				return node->mesh != nullptr && (!m_opts.m_mesh_filter || m_opts.m_mesh_filter(std::string_view(node->name ? node->name : "")));
			};

			for (cgltf_size ni = 0; ni != scene->nodes_count; ++ni)
			{
				Progress(1LL + ni, scene->nodes_count, "Reading models...");
				WalkHierarchy(scene->nodes[ni], 0, [this, &mesh_tree, &is_mesh_node](cgltf_node const* node, int) -> bool
				{
					// Non-mesh nodes are skipped, but their children are still walked
					if (!is_mesh_node(node))
						return true;

					// Find the nearest mesh node ancestor and the depth of this node among mesh nodes. Intermediate nodes without
					// meshes are folded into the transform, so 'm_o2p' is relative to the mesh parent, as 'MeshTree' requires.
					auto level = 0;
					cgltf_node const* mesh_parent = nullptr;
					for (auto p = node->parent; p != nullptr; p = p->parent)
					{
						if (!is_mesh_node(p)) continue;
						if (mesh_parent == nullptr) mesh_parent = p;
						++level;
					}
					// Compose only the local path to the mesh parent; its world transform can be singular for a valid zero scale.
					auto o2p = NodeLocalTransform(node);
					for (auto p = node->parent; p != mesh_parent; p = p->parent)
					{
						// Intermediate non-mesh nodes contribute their transforms without including the mesh parent's own transform.
						o2p = NodeLocalTransform(p) * o2p;
					}

					mesh_tree.push_back(MeshTree{
						.m_o2p = o2p,
						.m_name = std::string_view(node->name ? node->name : ""),
						.m_mesh_id = MeshIndex(m_data, node->mesh),
						.m_level = level,
					});
					return true;
				});
			}

			m_out.CreateModel(mesh_tree);
		}

		// Return true if 'accessor' can be stored as a float2 texture-coordinate vertex stream.
		static bool IsTexCoordStream(cgltf_accessor const* accessor)
		{
			return accessor != nullptr && cgltf_num_components(accessor->type) == 2;
		}

		// Add the texture coordinate channel from 'texture' when it needs optional stream backing.
		static void AddUsedExtraTexCoordChannel(vector<int>& channels, cgltf_texture_view const& texture)
		{
			if (texture.texture == nullptr)
				return;

			auto channel = EffectiveTexCoord(texture);
			if (channel == 0)
				return;

			if (std::find(channels.begin(), channels.end(), channel) == channels.end())
				channels.push_back(channel);
		}

		// Return the non-primary texture coordinate channels referenced by imported material textures.
		static vector<int> UsedExtraTexCoordChannels(cgltf_material const* material)
		{
			vector<int> channels;
			if (material == nullptr)
				return channels;

			if (material->has_pbr_metallic_roughness)
			{
				auto const& pbr = material->pbr_metallic_roughness;
				AddUsedExtraTexCoordChannel(channels, pbr.base_color_texture);
				AddUsedExtraTexCoordChannel(channels, pbr.metallic_roughness_texture);
			}

			if (material->has_pbr_specular_glossiness)
			{
				auto const& pbr = material->pbr_specular_glossiness;
				AddUsedExtraTexCoordChannel(channels, pbr.diffuse_texture);
			}

			AddUsedExtraTexCoordChannel(channels, material->emissive_texture);
			AddUsedExtraTexCoordChannel(channels, material->normal_texture);
			return channels;
		}

		// Return the mesh vertex stream for TEXCOORD_'channel', creating and back-filling it if needed.
		static MeshData::VertexStreamData& EnsureTexCoordStream(MeshData& mesh, int channel)
		{
			for (auto& stream : mesh.m_vertex_stream_data)
			{
				if (stream.m_semantic == VertexStream::ESemantic::TexCoord && stream.m_channel == channel)
					return stream;
			}

			mesh.m_vertex_stream_data.push_back(MeshData::VertexStreamData{});
			auto& stream = mesh.m_vertex_stream_data.back();
			stream.m_semantic = VertexStream::ESemantic::TexCoord;
			stream.m_channel = channel;
			stream.m_stride = sizeof(v2);
			stream.m_data.resize(mesh.m_vbuf.size() * stream.m_stride, std::byte{});
			return stream;
		}

		// Ensure vertex streams exist for the non-primary texture coordinates used by 'prim'.
		static void EnsurePrimitiveStreams(MeshData& mesh, cgltf_primitive const& prim, std::span<int const> channels)
		{
			for (auto channel : channels)
			{
				auto const* accessor = cgltf_find_accessor(&prim, cgltf_attribute_type_texcoord, channel);
				if (!IsTexCoordStream(accessor))
					continue;

				EnsureTexCoordStream(mesh, channel);
			}
		}

		// Append optional stream values for one primitive vertex, using zero data for streams absent from this primitive.
		static void AppendVertexStreams(MeshData& mesh, std::span<cgltf_accessor const* const> accessors, cgltf_size vi)
		{
			assert(mesh.m_vertex_stream_data.size() == accessors.size());
			for (int si = 0; si != isize(mesh.m_vertex_stream_data); ++si)
			{
				auto& stream = mesh.m_vertex_stream_data[si];
				auto const* accessor = accessors[si];
				if (accessor == nullptr)
				{
					stream.AppendZero();
					continue;
				}

				cgltf_float tex[2] = {};
				cgltf_accessor_read_float(accessor, vi, tex, 2);
				auto uv = v2{ tex[0], tex[1] };
				stream.Append(std::as_bytes(std::span{ &uv, 1 }));
			}
		}

		// Read a single cgltf mesh
		void ReadMesh(cgltf_mesh const& cgmesh, uint32_t mesh_id)
		{
			auto& mesh = m_mesh;
			mesh.Reset();
			mesh.m_mesh_id = mesh_id;
			mesh.m_name = cgmesh.name ? cgmesh.name : "";

			for (cgltf_size pi = 0; pi != cgmesh.primitives_count; ++pi)
			{
				auto const& prim = cgmesh.primitives[pi];

				// Get accessors for the standard attributes
				auto const* pos_acc = cgltf_find_accessor(&prim, cgltf_attribute_type_position, 0);
				if (pos_acc == nullptr) continue;

				auto const* nrm_acc = cgltf_find_accessor(&prim, cgltf_attribute_type_normal, 0);
				auto const* tex_acc = cgltf_find_accessor(&prim, cgltf_attribute_type_texcoord, 0);
				auto const* col_acc = cgltf_find_accessor(&prim, cgltf_attribute_type_color, 0);
				auto extra_texcoord_channels = UsedExtraTexCoordChannels(prim.material);
				EnsurePrimitiveStreams(mesh, prim, extra_texcoord_channels);

				auto topo = ToETopo(prim.type);
				auto mat_id = MaterialIndex(m_data, prim.material);

				// Start a new nugget
				Nugget nugget = {
					.m_mat_id = mat_id,
					.m_topo = topo,
					.m_geom = EGeom::Vert,
				};

				auto vbase = isize(mesh.m_vbuf);
				auto ibase = isize(mesh.m_ibuf);
				vector<cgltf_accessor const*> stream_accessors;
				stream_accessors.reserve(mesh.m_vertex_stream_data.size());
				for (auto const& stream : mesh.m_vertex_stream_data)
				{
					auto const* accessor =
						stream.m_semantic == VertexStream::ESemantic::TexCoord
						? cgltf_find_accessor(&prim, cgltf_attribute_type_texcoord, stream.m_channel)
						: nullptr;
					stream_accessors.push_back(IsTexCoordStream(accessor) ? accessor : nullptr);
				}

				// Read vertices
				for (cgltf_size vi = 0; vi != pos_acc->count; ++vi)
				{
					Vert v = {};
					
					cgltf_float pos[3] = {};
					cgltf_accessor_read_float(pos_acc, vi, pos, 3);
					v.m_vert = v4{ pos[0], pos[1], pos[2], 1.0f };

					if (nrm_acc)
					{
						cgltf_float nrm[3] = {};
						cgltf_accessor_read_float(nrm_acc, vi, nrm, 3);
						v.m_norm = v4{ nrm[0], nrm[1], nrm[2], 0.0f };
						nugget.m_geom |= EGeom::Norm;
					}

					if (tex_acc)
					{
						cgltf_float tex[2] = {};
						cgltf_accessor_read_float(tex_acc, vi, tex, 2);
						v.m_tex0 = v2{ tex[0], tex[1] };
						nugget.m_geom |= EGeom::Tex0;
					}

					if (col_acc)
					{
						cgltf_float col[4] = { 1, 1, 1, 1 };
						auto num = cgltf_num_components(col_acc->type);
						cgltf_accessor_read_float(col_acc, vi, col, num);
						v.m_colr = ToColour(col, s_cast<int>(num));
						nugget.m_geom |= EGeom::Colr;
					}

					v.m_idx0 = iv2{ s_cast<int>(vbase + vi), 0 };

					mesh.m_vbuf.push_back(v);
					mesh.m_bbox.Grow(v.m_vert);
					AppendVertexStreams(mesh, stream_accessors, vi);
				}

				// Read indices
				if (prim.indices)
				{
					for (cgltf_size ii = 0; ii != prim.indices->count; ++ii)
					{
						auto idx = s_cast<int>(vbase + cgltf_accessor_read_index(prim.indices, ii));
						mesh.m_ibuf.push_back(idx);
					}
				}
				else
				{
					// No index buffer, generate sequential indices
					for (cgltf_size vi = 0; vi != pos_acc->count; ++vi)
						mesh.m_ibuf.push_back(s_cast<int>(vbase + vi));
				}

				nugget.m_vrange.grow(vbase);
				nugget.m_vrange.grow(isize(mesh.m_vbuf) - 1);
				nugget.m_irange.grow(ibase);
				nugget.m_irange.grow(isize(mesh.m_ibuf) - 1);
				mesh.m_nbuf.push_back(nugget);
			}

			// Read skin data if this mesh is used by a skinned node
			if (AllSet(m_opts.m_parts, EParts::Skins))
				ReadSkin(cgmesh);
		}

		// Read skin data for nodes that use this mesh
		void ReadSkin(cgltf_mesh const& cgmesh)
		{
			auto& skin = m_mesh.m_skin;
			skin.Reset();

			// Find a node that references this mesh and has a skin
			cgltf_skin const* cgskin = nullptr;
			for (cgltf_size ni = 0; ni != m_data.nodes_count; ++ni)
			{
				if (m_data.nodes[ni].mesh != &cgmesh) continue;
				if (m_data.nodes[ni].skin == nullptr) continue;
				cgskin = m_data.nodes[ni].skin;
				break;
			}
			if (cgskin == nullptr)
				return;

			skin.m_skel_id = SkinIndex(m_data, cgskin);

			// Read joint/weight attributes from the mesh primitives. Influence ranges must stay one-to-one with the vertices
			// that 'ReadMesh' appends for each primitive, so the running influence count spans all primitives.
			int count = 0;
			for (cgltf_size pi = 0; pi != cgmesh.primitives_count; ++pi)
			{
				auto const& prim = cgmesh.primitives[pi];
				auto const* pos_acc = cgltf_find_accessor(&prim, cgltf_attribute_type_position, 0);
				if (pos_acc == nullptr) continue;

				auto const* joints_acc = cgltf_find_accessor(&prim, cgltf_attribute_type_joints, 0);
				auto const* weights_acc = cgltf_find_accessor(&prim, cgltf_attribute_type_weights, 0);
				auto vert_count = s_cast<int>(pos_acc->count);

				// Vertices of unskinned primitives have no influences
				if (joints_acc == nullptr || weights_acc == nullptr)
				{
					for (int vi = 0; vi != vert_count; ++vi)
						skin.m_offsets.push_back(count);

					continue;
				}

				auto influences_per_vert = s_cast<int>(cgltf_num_components(joints_acc->type));
				skin.m_offsets.reserve(skin.m_offsets.size() + vert_count + 1);
				skin.m_bones.reserve(skin.m_bones.size() + vert_count * influences_per_vert);
				skin.m_weights.reserve(skin.m_weights.size() + vert_count * influences_per_vert);

				for (int vi = 0; vi != vert_count; ++vi)
				{
					skin.m_offsets.push_back(count);

					cgltf_uint joint_indices[4] = {};
					cgltf_float joint_weights[4] = {};
					cgltf_accessor_read_uint(joints_acc, vi, joint_indices, influences_per_vert);
					cgltf_accessor_read_float(weights_acc, vi, joint_weights, influences_per_vert);

					for (int j = 0; j != influences_per_vert; ++j)
					{
						if (joint_weights[j] <= 0.0f) continue;

						// Map joint index to the node id of the bone
						auto joint_idx = joint_indices[j];
						if (joint_idx < cgskin->joints_count)
						{
							auto bone_id = NodeIndex(m_data, cgskin->joints[joint_idx]);
							skin.m_bones.push_back(bone_id);
							skin.m_weights.push_back(joint_weights[j]);
							count++;
						}
					}
				}
			}
			skin.m_offsets.push_back(count);
		}

		// Read skeletons from the glTF scene
		void ReadSkeletons()
		{
			for (cgltf_size si = 0; si != m_data.skins_count; ++si)
			{
				Progress(1LL + si, m_data.skins_count, "Reading skeletons...");
				auto const& cgskin = m_data.skins[si];

				std::string_view name = cgskin.name ? cgskin.name : "";
				if (m_opts.m_skel_filter && !m_opts.m_skel_filter(name))
					continue;

				SkeletonData skel;
				skel.m_skel_id = s_cast<uint32_t>(si);
				skel.m_name = std::string(name);

				auto bone_count = s_cast<int>(cgskin.joints_count);
				skel.m_bone_ids.reserve(bone_count);
				skel.m_bone_names.reserve(bone_count);
				skel.m_o2bp.reserve(bone_count);
				skel.m_hierarchy.reserve(bone_count);

				// Read inverse bind matrices
				vector<m4x4> ibm(bone_count, m4x4::Identity());
				if (cgskin.inverse_bind_matrices)
				{
					for (int bi = 0; bi != bone_count; ++bi)
					{
						cgltf_float mat[16];
						cgltf_accessor_read_float(cgskin.inverse_bind_matrices, bi, mat, 16);
						ibm[bi] = ToM4x4(mat);
					}
				}

				// Build the skeleton data. Renderers require bones in depth-first order, but glTF joint order is arbitrary.
				// Skins refer to bones by node id, so reordering is safe.
				for (auto const& [ji, level] : DepthFirstJoints(cgskin))
				{
					auto const* joint = cgskin.joints[ji];
					skel.m_bone_ids.push_back(NodeIndex(m_data, joint));
					skel.m_bone_names.push_back(std::string(joint->name ? joint->name : ""));
					skel.m_o2bp.push_back(ibm[ji]);
					skel.m_hierarchy.push_back(level);
				}

				m_out.CreateSkeleton(skel);
			}
		}

		// Read animation data from the scene
		void ReadAnimation()
		{
			for (cgltf_size ai = 0; ai != m_data.animations_count; ++ai)
			{
				Progress(1LL + ai, m_data.animations_count, "Reading animation...");

				auto const& cganim = m_data.animations[ai];
				std::string_view name = cganim.name ? cganim.name : "";
				if (m_opts.m_anim_filter && !m_opts.m_anim_filter(name))
					continue;

				// For each skin, extract the animation data
				for (cgltf_size si = 0; si != m_data.skins_count; ++si)
				{
					auto const& cgskin = m_data.skins[si];
					AnimationData anim;
					anim.m_name = std::string(name);
					anim.m_skel_id = s_cast<uint32_t>(si);

					// Determine the time range and frame rate
					double time_min = std::numeric_limits<double>::max();
					double time_max = std::numeric_limits<double>::lowest();

					// Build a map from joint node to track index. Tracks are in skeleton bone order (see 'DepthFirstJoints').
					auto joint_order = DepthFirstJoints(cgskin);
					std::unordered_map<cgltf_node const*, int> joint_map;
					for (int ti = 0, tend = isize(joint_order); ti != tend; ++ti)
						joint_map[cgskin.joints[joint_order[ti].m_joint]] = ti;

					// Find the time range from channels targeting this skin's joints
					bool has_channels = false;
					for (cgltf_size ci = 0; ci != cganim.channels_count; ++ci)
					{
						auto const& chan = cganim.channels[ci];
						if (chan.target_node == nullptr) continue;
						if (joint_map.count(chan.target_node) == 0) continue;
						if (chan.sampler == nullptr || chan.sampler->input == nullptr) continue;

						has_channels = true;
						auto const* input = chan.sampler->input;
						if (input->has_min) time_min = std::min(time_min, static_cast<double>(input->min[0]));
						if (input->has_max) time_max = std::max(time_max, static_cast<double>(input->max[0]));
					}
					if (!has_channels) continue;
					if (time_min >= time_max) continue;

					anim.m_frame_rate = 30.0; // glTF doesn't specify frame rate, default to 30fps
					anim.m_duration = time_max - time_min;
					auto num_keys = s_cast<int>(std::ceil(anim.m_duration * anim.m_frame_rate)) + 1;
					auto bone_count = s_cast<int>(cgskin.joints_count);

					// Build bone map in track order
					anim.m_bone_map.reserve(bone_count);
					for (auto const& joint : joint_order)
						anim.m_bone_map.push_back(s_cast<uint16_t>(NodeIndex(m_data, cgskin.joints[joint.m_joint])));

					// Allocate space for M bones x N frames (interleaved). Channels that the animation does not drive hold the joint's rest transform.
					anim.m_rotation.resize(bone_count * num_keys, quat::Identity());
					anim.m_position.resize(bone_count * num_keys, v3::Zero());
					anim.m_scale.resize(bone_count * num_keys, v3::One());
					for (int ti = 0; ti != bone_count; ++ti)
					{
						// Matrix-authored nodes have no separate TRS fields, so decompose their matrix instead
						auto const& node = *cgskin.joints[joint_order[ti].m_joint];
						auto rot = node.has_rotation ? ToQuat(node.rotation) : quat::Identity();
						auto pos = node.has_translation ? ToV3(node.translation) : v3::Zero();
						auto scl = node.has_scale ? ToV3(node.scale) : v3::One();
						if (node.has_matrix)
						{
							auto x = DecomposeTransform(NodeLocalTransform(&node), false, "Joint '" + std::string(node.name ? node.name : "") + "'");
							rot = x.rot;
							pos = x.pos.xyz;
							scl = x.scl.xyz;
						}
						for (int f = 0; f != num_keys; ++f)
						{
							anim.m_rotation[f * bone_count + ti] = rot;
							anim.m_position[f * bone_count + ti] = pos;
							anim.m_scale[f * bone_count + ti] = scl;
						}
					}

					// Sample each channel
					for (cgltf_size ci = 0; ci != cganim.channels_count; ++ci)
					{
						auto const& chan = cganim.channels[ci];
						if (chan.target_node == nullptr || chan.sampler == nullptr) continue;
						auto it = joint_map.find(chan.target_node);
						if (it == joint_map.end()) continue;

						auto bone_idx = it->second;
						auto const* sampler = chan.sampler;
						auto const* input_acc = sampler->input;
						auto const* output_acc = sampler->output;
						if (input_acc == nullptr || output_acc == nullptr) continue;

						// Read the keyframe times and values
						auto key_count = s_cast<int>(input_acc->count);
						vector<float> times(key_count);
						for (int k = 0; k != key_count; ++k)
							cgltf_accessor_read_float(input_acc, k, &times[k], 1);

						// Only rotation, translation, and scale drive bones. Other paths (e.g. morph weights) are ignored.
						int comps = 0;
						switch (chan.target_path)
						{
							case cgltf_animation_path_type_rotation: comps = 4; break;
							case cgltf_animation_path_type_translation: comps = 3; break;
							case cgltf_animation_path_type_scale: comps = 3; break;
							default: break;
						}
						if (comps == 0)
							continue;

						// Sample at each frame
						for (int f = 0; f != num_keys; ++f)
						{
							auto time = s_cast<float>(time_min + f / anim.m_frame_rate);
							auto idx = f * bone_count + bone_idx;

							// Find the two surrounding keyframes
							int k0 = 0, k1 = 0;
							for (int k = 0; k < key_count - 1; ++k)
							{
								if (times[k + 1] >= time) { k0 = k; k1 = k + 1; break; }
								k0 = k1 = key_count - 1;
							}

							// Interpolation parameter. Times outside a channel's keys hold its first or last key.
							float t = 0;
							if (k0 != k1 && times[k1] > times[k0])
								t = Clamp((time - times[k0]) / (times[k1] - times[k0]), 0.f, 1.f);

							// Evaluate the sampler using its interpolation mode
							cgltf_float v[4] = {};
							switch (sampler->interpolation)
							{
								case cgltf_interpolation_type_step:
								{
									// Hold each key's value until the next key's time is reached
									auto k = (k0 != k1 && t >= 1.0f) ? k1 : k0;
									cgltf_accessor_read_float(output_acc, k, v, comps);
									break;
								}
								case cgltf_interpolation_type_linear:
								{
									// Rotations use spherical interpolation, as the glTF specification requires
									cgltf_float v0[4], v1[4];
									cgltf_accessor_read_float(output_acc, k0, v0, comps);
									cgltf_accessor_read_float(output_acc, k1, v1, comps);
									if (comps == 4)
									{
										auto q = Slerp(ToQuat(v0), ToQuat(v1), t);
										v[0] = q.x; v[1] = q.y; v[2] = q.z; v[3] = q.w;
									}
									else
									{
										for (int i = 0; i != comps; ++i)
											v[i] = Lerp(v0[i], v1[i], t);
									}
									break;
								}
								case cgltf_interpolation_type_cubic_spline:
								{
									// The output holds [in-tangent, value, out-tangent] for each key. Tangents are per unit time, so they scale by the key interval.
									cgltf_float v0[4], b0[4], a1[4], v1[4];
									cgltf_accessor_read_float(output_acc, 3 * k0 + 1, v0, comps);
									cgltf_accessor_read_float(output_acc, 3 * k0 + 2, b0, comps);
									cgltf_accessor_read_float(output_acc, 3 * k1 + 0, a1, comps);
									cgltf_accessor_read_float(output_acc, 3 * k1 + 1, v1, comps);
									auto dt = times[k1] - times[k0];
									auto t2 = t * t, t3 = t2 * t;
									auto h00 = 2 * t3 - 3 * t2 + 1, h10 = t3 - 2 * t2 + t, h01 = -2 * t3 + 3 * t2, h11 = t3 - t2;
									for (int i = 0; i != comps; ++i)
										v[i] = h00 * v0[i] + h10 * dt * b0[i] + h01 * v1[i] + h11 * dt * a1[i];

									// A cubic blend of quaternions is not unit length
									if (comps == 4)
									{
										auto q = Normalise(ToQuat(v));
										v[0] = q.x; v[1] = q.y; v[2] = q.z; v[3] = q.w;
									}
									break;
								}
								default:
								{
									throw std::runtime_error("Animation '" + std::string(name) + "' uses an unsupported sampler interpolation mode");
								}
							}

							// Store the sample in the channel it drives
							switch (chan.target_path)
							{
								case cgltf_animation_path_type_rotation:
								{
									anim.m_rotation[idx] = ToQuat(v);
									break;
								}
								case cgltf_animation_path_type_translation:
								{
									anim.m_position[idx] = ToV3(v);
									break;
								}
								case cgltf_animation_path_type_scale:
								{
									anim.m_scale[idx] = ToV3(v);
									break;
								}
								default:
								{
									throw std::runtime_error("Unexpected animation channel path");
								}
							}
						}
					}

					// Nodes that this clip moves. Helpers between joints are composed from their rest transforms, so they must not be animated.
					std::unordered_set<cgltf_node const*> animated_nodes;
					for (cgltf_size ci = 0; ci != cganim.channels_count; ++ci)
					{
						auto const& chan = cganim.channels[ci];
						auto is_trs = chan.target_path == cgltf_animation_path_type_rotation || chan.target_path == cgltf_animation_path_type_translation || chan.target_path == cgltf_animation_path_type_scale;
						if (chan.target_node != nullptr && is_trs)
							animated_nodes.insert(chan.target_node);
					}

					// Tracks are relative to the nearest joint ancestor, so non-joint nodes between a joint and that ancestor are folded into the
					// joint's track. The helper product is constant, and it must have uniform scale so that composing it with the joint's rotation
					// does not create shear. Joints without a joint ancestor are roots and keep their own local transform.
					for (int ti = 0; ti != bone_count; ++ti)
					{
						// Collect the helpers' transforms, from the joint up to its nearest joint ancestor
						auto const* joint = cgskin.joints[joint_order[ti].m_joint];
						auto helpers = m4x4::Identity();
						auto has_helpers = false;
						cgltf_node const* animated_helper = nullptr;
						auto const* p = joint->parent;
						for (; p != nullptr && joint_map.count(p) == 0; p = p->parent)
						{
							helpers = NodeLocalTransform(p) * helpers;
							has_helpers = true;
							if (animated_nodes.count(p) != 0)
								animated_helper = p;
						}
						if (p == nullptr || !has_helpers)
							continue;

						// An animated helper would change the joint's motion in every frame, which the constant helper product cannot represent
						if (animated_helper != nullptr)
							throw std::runtime_error("Animation '" + std::string(name) + "' animates non-joint node '" + std::string(animated_helper->name ? animated_helper->name : "") + "' between joints, which is not supported");

						// Pre-multiply the helpers into every frame of the track
						auto pre = DecomposeTransform(helpers, true, "The non-joint parents of joint '" + std::string(joint->name ? joint->name : "") + "'");
						for (int f = 0; f != num_keys; ++f)
						{
							auto idx = f * bone_count + ti;
							auto x = pre * xform{ anim.m_position[idx].w1(), anim.m_rotation[idx], anim.m_scale[idx].w1() };
							anim.m_rotation[idx] = x.rot;
							anim.m_position[idx] = x.pos.xyz;
							anim.m_scale[idx] = x.scl.xyz;
						}
					}

					// Check for default channels and trim
					bool has_rot = false, has_pos = false, has_scl = false;
					for (auto const& r : anim.m_rotation) has_rot |= !FEql(r, quat::Identity());
					for (auto const& p : anim.m_position) has_pos |= !FEql(p, v3::Zero());
					for (auto const& s : anim.m_scale) has_scl |= !FEql(s, v3::One());
					if (!has_rot) anim.m_rotation.resize(0);
					if (!has_pos) anim.m_position.resize(0);
					if (!has_scl) anim.m_scale.resize(0);

					if (!m_out.CreateAnimation(anim))
						return;
				}
			}
		}

		// Report progress
		void Progress(int64_t step, int64_t total, char const* message, int nest = 0) const
		{
			if (m_opts.m_progress == nullptr) return;
			if (m_opts.m_progress(step, total, message, nest)) return;
			throw std::runtime_error("user cancelled");
		}
	};

	// Dump the structure of a glTF file to a stream
	struct Dumper
	{
		cgltf_data const& m_data;
		DumpOptions const& m_opts;
		std::ostream& m_out;

		Dumper(cgltf_data const& data, DumpOptions const& opts, std::ostream& out)
			: m_data(data)
			, m_opts(opts)
			, m_out(out)
		{
			out << std::showpos;
		}

		void Do() const
		{
			if (AllSet(m_opts.m_parts, EParts::MainObjects))
				DumpMainObjects();
			if (AllSet(m_opts.m_parts, EParts::NodeHierarchy))
				DumpHierarchy();
			if (AllSet(m_opts.m_parts, EParts::Meshes))
				DumpGeometry();
			if (AllSet(m_opts.m_parts, EParts::Skeletons))
				DumpSkeletons();
			if (AllSet(m_opts.m_parts, EParts::Animation))
				DumpAnimation();
		}

		void DumpMainObjects() const
		{
			int ind = 0;
			m_out << "Main Objects:\n";
			{
				++ind;

				// Asset info
				m_out << Indent(ind) << "Asset:\n";
				{
					++ind;
					if (m_data.asset.generator) m_out << Indent(ind) << "Generator: " << m_data.asset.generator << "\n";
					if (m_data.asset.version) m_out << Indent(ind) << "Version: " << m_data.asset.version << "\n";
					--ind;
				}

				m_out << Indent(ind) << "Meshes: " << m_data.meshes_count << "\n";
				for (cgltf_size i = 0; i != m_data.meshes_count; ++i)
				{
					++ind;
					auto const& mesh = m_data.meshes[i];
					m_out << Indent(ind) << "MESH: " << (mesh.name ? mesh.name : "(unnamed)") << " (" << i << ")\n";
					--ind;
				}

				m_out << Indent(ind) << "Materials: " << m_data.materials_count << "\n";
				for (cgltf_size i = 0; i != m_data.materials_count; ++i)
				{
					++ind;
					auto const& mat = m_data.materials[i];
					m_out << Indent(ind) << "MAT: " << (mat.name ? mat.name : "(unnamed)") << " (" << i << ")\n";
					--ind;
				}

				m_out << Indent(ind) << "Skins: " << m_data.skins_count << "\n";
				for (cgltf_size i = 0; i != m_data.skins_count; ++i)
				{
					++ind;
					auto const& skin = m_data.skins[i];
					m_out << Indent(ind) << "SKIN: " << (skin.name ? skin.name : "(unnamed)") << " (" << i << ") Joints: " << skin.joints_count << "\n";
					--ind;
				}

				m_out << Indent(ind) << "Animations: " << m_data.animations_count << "\n";
				for (cgltf_size i = 0; i != m_data.animations_count; ++i)
				{
					++ind;
					auto const& anim = m_data.animations[i];
					m_out << Indent(ind) << "ANIM: " << (anim.name ? anim.name : "(unnamed)") << " (" << i << ") Channels: " << anim.channels_count << "\n";
					--ind;
				}

				--ind;
			}
		}

		void DumpHierarchy() const
		{
			auto const* scene = m_data.scene ? m_data.scene : (m_data.scenes_count > 0 ? &m_data.scenes[0] : nullptr);
			if (scene == nullptr) return;

			m_out << "Node Hierarchy:\n";
			for (cgltf_size ni = 0; ni != scene->nodes_count; ++ni)
			{
				WalkHierarchy(scene->nodes[ni], 1, [this](cgltf_node const* node, int level) -> bool
				{
					m_out << Indent(level) << "NODE: " << (node->name ? node->name : "(unnamed)") << " (" << NodeIndex(m_data, node) << ")\n";
					{
						auto o2p = NodeLocalTransform(node);
						m_out << Indent(level + 1) << "O2P: " << o2p << "\n";
						if (node->mesh) m_out << Indent(level + 1) << "Mesh: " << (node->mesh->name ? node->mesh->name : "(unnamed)") << "\n";
						if (node->skin) m_out << Indent(level + 1) << "Skin: " << (node->skin->name ? node->skin->name : "(unnamed)") << "\n";
					}
					return true;
				});
			}
		}

		void DumpGeometry() const
		{
			int ind = 0;
			m_out << "Geometry:\n";
			for (cgltf_size mi = 0; mi != m_data.meshes_count; ++mi)
			{
				auto const& mesh = m_data.meshes[mi];
				++ind;
				m_out << Indent(ind) << "Mesh (ID: " << mi << "):\n";
				{
					++ind;
					m_out << Indent(ind) << "Name: " << (mesh.name ? mesh.name : "(unnamed)") << "\n";
					m_out << Indent(ind) << "Primitives: " << mesh.primitives_count << "\n";
					for (cgltf_size pi = 0; pi != mesh.primitives_count; ++pi)
					{
						auto const& prim = mesh.primitives[pi];
						++ind;
						m_out << Indent(ind) << "Primitive " << pi << ":\n";
						{
							++ind;
							m_out << Indent(ind) << "Type: " << prim.type << "\n";
							m_out << Indent(ind) << "Attributes: " << prim.attributes_count << "\n";
							for (cgltf_size ai = 0; ai != prim.attributes_count; ++ai)
							{
								auto const& attr = prim.attributes[ai];
								m_out << Indent(ind + 1) << (attr.name ? attr.name : "?") << " count=" << (attr.data ? attr.data->count : 0) << "\n";
							}
							if (prim.indices) m_out << Indent(ind) << "Indices: " << prim.indices->count << "\n";
							if (prim.material) m_out << Indent(ind) << "Material: " << (prim.material->name ? prim.material->name : "(unnamed)") << "\n";
							--ind;
						}
						--ind;
					}
					--ind;
				}
				--ind;
			}
		}

		void DumpSkeletons() const
		{
			int ind = 0;
			m_out << "Skins/Skeletons:\n";
			for (cgltf_size si = 0; si != m_data.skins_count; ++si)
			{
				auto const& skin = m_data.skins[si];
				++ind;
				m_out << Indent(ind) << "Skin (ID: " << si << "):\n";
				{
					++ind;
					m_out << Indent(ind) << "Name: " << (skin.name ? skin.name : "(unnamed)") << "\n";
					m_out << Indent(ind) << "Joints: " << skin.joints_count << "\n";
					auto limit = std::min(skin.joints_count, s_cast<cgltf_size>(m_opts.m_summary_length));
					for (cgltf_size ji = 0; ji != limit; ++ji)
					{
						auto const* joint = skin.joints[ji];
						m_out << Indent(ind + 1) << "Joint " << ji << ": " << (joint->name ? joint->name : "(unnamed)") << " (Node " << NodeIndex(m_data, joint) << ")\n";
					}
					if (limit < skin.joints_count)
						m_out << Indent(ind + 1) << "... (" << skin.joints_count - limit << " more)\n";
					--ind;
				}
				--ind;
			}
		}

		void DumpAnimation() const
		{
			int ind = 0;
			m_out << "Animation:\n";
			for (cgltf_size ai = 0; ai != m_data.animations_count; ++ai)
			{
				auto const& anim = m_data.animations[ai];
				++ind;
				m_out << Indent(ind) << "Animation (ID: " << ai << "):\n";
				{
					++ind;
					m_out << Indent(ind) << "Name: " << (anim.name ? anim.name : "(unnamed)") << "\n";
					m_out << Indent(ind) << "Samplers: " << anim.samplers_count << "\n";
					m_out << Indent(ind) << "Channels: " << anim.channels_count << "\n";
					auto limit = std::min(anim.channels_count, s_cast<cgltf_size>(m_opts.m_summary_length));
					for (cgltf_size ci = 0; ci != limit; ++ci)
					{
						auto const& chan = anim.channels[ci];
						char const* path = "?";
						switch (chan.target_path)
						{
							case cgltf_animation_path_type_translation: path = "translation"; break;
							case cgltf_animation_path_type_rotation: path = "rotation"; break;
							case cgltf_animation_path_type_scale: path = "scale"; break;
							case cgltf_animation_path_type_weights: path = "weights"; break;
							default: break;
						}
						m_out << Indent(ind + 1) << "Channel " << ci << ": " << path << " -> " << (chan.target_node && chan.target_node->name ? chan.target_node->name : "?") << "\n";
					}
					if (limit < anim.channels_count)
						m_out << Indent(ind + 1) << "... (" << anim.channels_count - limit << " more)\n";
					--ind;
				}
				--ind;
			}
		}

		// Indent helper
		static std::string_view Indent(int amount)
		{
			constexpr static char const space[] = "\t\t\t\t\t\t\t\t\t\t\t\t\t\t\t\t\t\t\t\t\t\t\t\t\t\t\t\t\t\t\t\t\t\t";
			constexpr static int len = (int)_countof(space);
			return std::string_view(space, amount < len ? amount : len);
		}
	};

	// Loaded scene data
	struct SceneData
	{
		cgltf_data* m_gltfdata;
		std::vector<char> m_file_buffer; // Holds data when loaded from stream

		// Load from file
		SceneData(char const* filepath, LoadOptions const&)
			: m_gltfdata(nullptr)
			, m_file_buffer()
		{
			cgltf_options options = {};
			auto result = cgltf_parse_file(&options, filepath, &m_gltfdata);
			if (result != cgltf_result_success)
				throw std::runtime_error("glTF parse error: " + ResultToString(result));

			result = cgltf_load_buffers(&options, m_gltfdata, filepath);
			if (result != cgltf_result_success)
			{
				cgltf_free(m_gltfdata);
				m_gltfdata = nullptr;
				throw std::runtime_error("glTF buffer load error: " + ResultToString(result));
			}

			result = cgltf_validate(m_gltfdata);
			if (result != cgltf_result_success)
			{
				cgltf_free(m_gltfdata);
				m_gltfdata = nullptr;
				throw std::runtime_error("glTF validation error: " + ResultToString(result));
			}
		}

		// Load from stream
		SceneData(std::istream& src, LoadOptions const& opts)
			: m_gltfdata(nullptr)
			, m_file_buffer()
		{
			if (!src.good())
				throw std::runtime_error("glTF input stream is unhealthy");

			// Read the entire stream into memory
			m_file_buffer.assign(std::istreambuf_iterator<char>(src), std::istreambuf_iterator<char>());
			if (m_file_buffer.empty())
				throw std::runtime_error("glTF input stream is empty");

			cgltf_options options = {};
			auto result = cgltf_parse(&options, m_file_buffer.data(), m_file_buffer.size(), &m_gltfdata);
			if (result != cgltf_result_success)
				throw std::runtime_error("glTF parse error: " + ResultToString(result));

			// Load buffer data. For GLB files this wires up the embedded binary chunk.
			// For glTF with external .bin files, this needs a path hint to resolve relative URIs.
			auto filepath = std::string(opts.filename);
			auto path_hint = filepath.empty() ? nullptr : filepath.c_str();
			result = cgltf_load_buffers(&options, m_gltfdata, path_hint);
			if (result != cgltf_result_success)
			{
				cgltf_free(m_gltfdata);
				m_gltfdata = nullptr;
				throw std::runtime_error("glTF buffer load error: " + ResultToString(result));
			}

			result = cgltf_validate(m_gltfdata);
			if (result != cgltf_result_success)
			{
				cgltf_free(m_gltfdata);
				m_gltfdata = nullptr;
				throw std::runtime_error("glTF validation error: " + ResultToString(result));
			}
		}

		~SceneData()
		{
			if (m_gltfdata)
				cgltf_free(m_gltfdata);
		}

		SceneData(SceneData const&) = delete;
		SceneData& operator=(SceneData const&) = delete;

		operator cgltf_data const& () const
		{
			return *m_gltfdata;
		}
	};

	// An RAII dll reference
	struct Context
	{
	private:
		using SceneCont = std::vector<std::shared_ptr<SceneData>>;

		ErrorHandler m_error_cb;
		mutable std::mutex m_mutex;
		SceneCont m_scenes;

	public:

		Context(ErrorHandler error_cb)
			: m_error_cb(error_cb)
			, m_mutex()
			, m_scenes()
		{
		}
		Context(Context&&) = delete;
		Context(Context const&) = delete;
		Context& operator=(Context&&) = delete;
		Context& operator=(Context const&) = delete;

		// Report errors
		void ReportError(std::string_view msg) const
		{
			std::lock_guard<std::mutex> lock(m_mutex);
			m_error_cb(msg);
		}

		// Add 'gltfscene' to this context
		SceneData* AddScene(std::shared_ptr<SceneData>&& scene)
		{
			std::lock_guard<std::mutex> lock(m_mutex);
			m_scenes.push_back(scene);
			return m_scenes.back().get();
		}
	};
}

extern "C"
{
	std::mutex g_mutex;
	std::vector<std::unique_ptr<Context>> g_contexts;
	HINSTANCE g_instance;

	// DLL entry point
	BOOL APIENTRY DllMain(HINSTANCE hInstance, DWORD ul_reason_for_call, LPVOID)
	{
		g_instance = hInstance;
		switch (ul_reason_for_call)
		{
			case DLL_PROCESS_ATTACH: pr::ApplyAssertReportingFromEnvironment(); break;
			case DLL_PROCESS_DETACH: break;
			case DLL_THREAD_ATTACH: break;
			case DLL_THREAD_DETACH: break;
		}
		return TRUE;
	}

	// Create a dll context
	__declspec(dllexport) Context* __stdcall Gltf_Initialise(ErrorHandler error_cb)
	{
		try
		{
			std::lock_guard<std::mutex> lock(g_mutex);
			g_contexts.push_back(std::unique_ptr<Context>(new Context(error_cb)));
			return g_contexts.back().get();
		}
		catch (std::exception const& ex)
		{
			error_cb(ex.what());
			return nullptr;
		}
	}

	// Release a dll context
	__declspec(dllexport) void __stdcall Gltf_Release(Context* ctx)
	{
		try
		{
			if (ctx == nullptr) return;
			std::lock_guard<std::mutex> lock(g_mutex);
			g_contexts.erase(std::remove_if(begin(g_contexts), end(g_contexts), [ctx](auto& p) { return p.get() == ctx; }), end(g_contexts));
		}
		catch (std::exception const& ex)
		{
			ctx->ReportError(ex.what());
		}
	}

	// Load a glTF scene from a file path
	__declspec(dllexport) SceneData* __stdcall Gltf_Scene_LoadFile(Context& ctx, char const* filepath, LoadOptions const& opts)
	{
		try
		{
			return ctx.AddScene(std::shared_ptr<SceneData>{ new SceneData(filepath, opts) });
		}
		catch (std::exception const& ex)
		{
			ctx.ReportError(ex.what());
			return nullptr;
		}
	}

	// Load a glTF scene from a stream
	__declspec(dllexport) SceneData* __stdcall Gltf_Scene_Load(Context& ctx, std::istream& src, LoadOptions const& opts)
	{
		try
		{
			return ctx.AddScene(std::shared_ptr<SceneData>{ new SceneData(src, opts) });
		}
		catch (std::exception const& ex)
		{
			ctx.ReportError(ex.what());
			return nullptr;
		}
	}

	// Read the hierarchy from the scene
	__declspec(dllexport) void __stdcall Gltf_Scene_Read(Context& ctx, SceneData& scene, ReadOptions const& options, IReadOutput& out)
	{
		try
		{
			NullCheck(scene.m_gltfdata, "Scene is null");
			Reader reader(*scene.m_gltfdata, options, out);
			reader.Do();
		}
		catch (std::exception const& ex)
		{
			ctx.ReportError(ex.what());
		}
	}

	// Dump info about the scene to 'out'
	__declspec(dllexport) void __stdcall Gltf_Scene_Dump(Context& ctx, SceneData const& scene, DumpOptions const& options, std::ostream& out)
	{
		try
		{
			NullCheck(scene.m_gltfdata, "Scene is null");
			Dumper dumper(*scene.m_gltfdata, options, out);
			dumper.Do();
		}
		catch (std::exception const& ex)
		{
			ctx.ReportError(ex.what());
		}
	}

	// Static function signature checks
	void Gltf::StaticChecks()
	{
		#define PR_GLTF_API_CHECK(prefix, name, function_type)\
		static_assert(std::is_same_v<Gltf::prefix##name##Fn, decltype(&Gltf_##prefix##name)>, "Function signature mismatch for Gltf_"#prefix#name);
		PR_GLTF_API(PR_GLTF_API_CHECK);
		#undef PR_GLTF_API_CHECK
	}
}
