//********************************
// PR3D Model file format
//  Copyright (c) Rylogic Ltd 2014
//********************************
// Binary 3d model format
#pragma once
#include <cstdint>
#include <string>
#include <vector>
#include <iostream>
#include <memory>
#include <exception>
#include <cassert>
#include "pr/macros/enum.h"
#include "pr/common/cast.h"
#include "pr/common/fmt.h"
#include "pr/common/scope.h"
#include "pr/common/packing.h"
#include "pr/common/range.h"
#include "pr/math/math.h"
#include "pr/gfx/colour.h"
#include "pr/geometry/common.h"
#include "pr/geometry/index_buffer.h"
#include "pr/geometry/utility.h"
#include "pr/container/byte_data.h"

namespace pr::geometry::p3d
{
	// Notes:
	//  - The original design goal for P3D was load speed. Models where stored in a format that could be
	//    directly 'memcpy'd into gfx memory. This results in very large p3d files, however, and doesn't give
	//    much load speed benefit. The idea was that models could be zipped if compression was needed. Data
	//    aware compression is way better than zip, and unzip is pretty slow so the original idea didn't work
	//    that well.
	//  - In this version, the binary format is small on disk, but easily map-able to renderer models. There
	//    is also options for highly effective data-aware compression.
	//  - The in-memory version is decompressed but still fairly memory efficient.
	//  - This means 'memcpy' can't be used to initialise a DX model.
	//  - To examine a file without fully loading all the data, use a 'p3d::ChunkIndex'.
	//  - Use order: Vert, Colour, Norm, UV for consistency.
	//
	// Format:
	//  A mesh is separated into vertex data and index data. Each nugget is a collection of faces that use one
	//  material. Vertex data is stratified into positions, colours, normals, and texture coords. The buffers
	//  can have any length, but it is assumed indices are shared across all buffers. The C,N,T buffers use mod
	//  to produce values up to the length of the positions buffer. Typically the lengths of the C,N,T buffers
	//  will be N, 1, or 0, where 'N' is the length of the vertex position buffer.
	//    i.e. This means a mesh cannot have some verts with normals and some without. Either all verts have
	//    normals or none.
	//  Although there will be some redundancy with vertex position data, it's the only option for fast loading.
	//  Skinned meshes carry a skin that holds the bone influences for each vertex. The skin names a skeleton in
	//  the scene, which holds the bones in depth-first order with their inverse bind poses.
	//  Animations name a skeleton in the scene and hold bone tracks. Each track drives one bone, and the track data
	//  is stored key-major ([key][track]) so that it maps directly onto the renderer's animation types. A key-frame
	//  animation has one key per frame at a fixed frame rate. A kinematic animation also stores the velocity and
	//  acceleration of each key so that sparse keys can be joined by smooth curves.

	struct ChunkHeader;
	struct ChunkIndex;
	static constexpr uint32_t Version = 0x00010104U;
	static constexpr uint32_t NoIndex = ~0U;
	ChunkIndex const& NullChunk();

	enum class EChunkId
	{
		#define PR_ENUM(x)\
		x(Null                  ,= 0x00000000)/* Null chunk                                                                                      */\
		x(Str                   ,= 0x00000001)/* utf-8 string (u32 length, length * [u8])                                                        */\
		x(Main                  ,= 0x44335250)/* PR3D File type indicator                                                                        */\
		x(FileVersion           ,= 0x00000100)/* ├─ File Version                                                                                 */\
		x(Scene                 ,= 0x00001000)/* └─ Scene                                                                                        */\
		x(Materials             ,= 0x00002000)/*    ├─ Materials                                                                                 */\
		x(Material              ,= 0x00002100)/*    │  └─ Material                                                                               */\
		x(DiffuseColour         ,= 0x00002110)/*    │     ├─ Diffuse Colour                                                                      */\
		x(MaterialPbr           ,= 0x00002115)/*    │     ├─ PBR properties (f32 metallic, f32 roughness, Colour emissive, f32 cutoff, u8 mode, u8 two-sided) */\
		x(Texture               ,= 0x00002120)/*    │     └─ Texture (Str id, u8 type, u8 addr_mode, u16 flags, [sampler, texcoord, scale, uv-xform]) */\
		x(Skeletons             ,= 0x00005000)/*    ├─ Skeletons                                                                                 */\
		x(Skeleton              ,= 0x00005100)/*    │  └─ Skeleton (Str name, pad, u32 count, count*[m4x4 o2bp], count*[u8 level], pad, count*[Str bone name], pad) */\
		x(Animations            ,= 0x00006000)/*    ├─ Animations                                                                                */\
		x(Animation             ,= 0x00006100)/*    │  └─ Animation (Str name, Str skeleton, pad, u8 kind, pad, f64 duration, f64 frame rate, u32 key count, then counted arrays: [u16 bone map], pad, [quat rot], [v3 ang vel], [v3 ang acc], [v3 pos], [v3 lin vel], [v3 lin acc], [v3 scale], [f32 time], [i32 frame]) */\
		x(Meshes                ,= 0x00003000)/*    └─ Meshes                                                                                    */\
		x(Mesh                  ,= 0x00003100)/*       ├─ Mesh (can be nested)                                                                   */\
		x(MeshName              ,= 0x00003101)/*       │  ├─ Name (cstr)                                                                         */\
		x(MeshBBox              ,= 0x00003102)/*       │  ├─ Bounding box (BBox)                                                                 */\
		x(MeshTransform         ,= 0x00003103)/*       │  ├─ Mesh to Parent Transform (m4x4)                                                     */\
		x(MeshVerts             ,= 0x00003300)/*       │  ├─ Vertex positions (u32 count, u16 format, u16 stride, count * [stride])              */\
		x(MeshNorms             ,= 0x00003310)/*       │  ├─ Vertex normals   (u32 count, u16 format, u16 stride, count * [stride])              */\
		x(MeshColours           ,= 0x00003320)/*       │  ├─ Vertex colours   (u32 count, u16 format, u16 stride, count * [stride])              */\
		x(MeshUVs               ,= 0x00003330)/*       │  ├─ Vertex UVs       (u32 count, u16 format, u16 stride, count * [float2])              */\
		x(MeshSkin              ,= 0x00003400)/*       │  ├─ Skin (Str skeleton, pad, u32 vcount, u32 icount, vcount*[u8 count], pad, icount*[u16 bone], icount*[u16 weight], pad) */\
		x(MeshNugget            ,= 0x00004000)/*       │  └─ Nugget (topo, geom)                                                                 */\
		x(MeshMatId             ,= 0x00004001)/*       │     ├─ Material id (cstr)                                                               */\
		x(MeshVIdx              ,= 0x00004010)/*       │     └─ Vert indices   (u32 count, u8 format, u8 idx_flags, u16 stride, count * [stride] */\
		x(MeshInstance          ,= 0x00003050)/*       └─ MeshInstance (can be nested), contains mesh name, o2p transform chunk                  */
		PR_ENUM_MEMBERS2(PR_ENUM)
	};
	PR_ENUM_REFLECTION2(EChunkId, PR_ENUM);
	static_assert(sizeof(EChunkId) == sizeof(uint32_t), "Chunk Ids must be 4 bytes");
	#undef PR_ENUM

	#pragma region Flags
	namespace Flags
	{
		constexpr int VertsOfs = 0;
		constexpr int NormsOfs = 4;
		constexpr int ColoursOfs = 8;
		constexpr int UVsOfs = 12;
		constexpr int IndexOfs = 16;
		constexpr uint32_t Mask = 0b1111;
	}
	enum class EVertFormat
	{
		// Use 32-bit floats for position data (default).
		// Size/Vert = 12 bytes (float[3])
		Verts32Bit = 0,

		// Use 16-bit floats for position data.
		// Size/Vert = 6 bytes (half_t[3])
		Verts16Bit = 1,
	};
	enum class ENormFormat
	{
		// Use 32-bit floats for normal data (default)
		// Size/Norm = 12 bytes (float[3])
		Norms32Bit = 0,

		// Use 16-bit floats for normal data
		// Size/Norm = 6 bytes (half[3])
		Norms16Bit = 1,

		// Pack each normal into 32bits. 
		// Size/Norm = 4 bytes (uint32_t)
		NormsPack32 = 2,

	};
	enum class EColourFormat
	{
		// Use 32-bit AARRGGBB colours (default)
		// Size/Colour = 4 bytes (uint32_t)
		Colours32Bit = 0,
	};
	enum class EUVFormat
	{
		// Use 32-bit floats for UV data
		// Size/UV = 8 bytes (float[2])
		UVs32Bit = 0,

		// Use 16-bit floats for UV data
		// Size/UV = 4 bytes (half[2])
		UVs16Bit = 1,
	};
	enum class EIndexFormat
	{
		// Don't convert indices, use the input stride
		IdxSrc = 0,

		// Use 32-bit integers for index data
		Idx32Bit = 1,

		// Use 16-bit integers for index data
		Idx16Bit = 2,

		// Use 8-bit integers for index data
		Idx8Bit = 3,

		// Use variable length integers for index data
		IdxNBit = 4,
	};
	enum class EFlags :uint32_t
	{
		None = 0,

		// Vertex flags
		Verts32Bit = s_cast<int>(EVertFormat::Verts32Bit) << Flags::VertsOfs,
		Verts16Bit = s_cast<int>(EVertFormat::Verts16Bit) << Flags::VertsOfs,

		// Normals flags
		Norms32Bit = s_cast<int>(ENormFormat::Norms32Bit) << Flags::NormsOfs,
		Norms16Bit = s_cast<int>(ENormFormat::Norms16Bit) << Flags::NormsOfs,
		NormsPack32 = s_cast<int>(ENormFormat::NormsPack32) << Flags::NormsOfs,

		// Colours flags
		Colours32Bit = s_cast<int>(EColourFormat::Colours32Bit) << Flags::ColoursOfs,

		// TexCoord flags
		UVs32Bit = s_cast<int>(EUVFormat::UVs32Bit) << Flags::UVsOfs,
		UVs16Bit = s_cast<int>(EUVFormat::UVs16Bit) << Flags::UVsOfs,

		// Index data flags
		IdxSrc = s_cast<int>(EIndexFormat::IdxSrc) << Flags::IndexOfs,
		Idx32Bit = s_cast<int>(EIndexFormat::Idx32Bit) << Flags::IndexOfs,
		Idx16Bit = s_cast<int>(EIndexFormat::Idx16Bit) << Flags::IndexOfs,
		Idx8Bit = s_cast<int>(EIndexFormat::Idx8Bit) << Flags::IndexOfs,
		IdxNBit = s_cast<int>(EIndexFormat::IdxNBit) << Flags::IndexOfs,

		// Standard combinations
		Default = Verts32Bit | Norms32Bit | Colours32Bit | UVs32Bit | IdxSrc,
		Compressed1 = Verts32Bit | Norms16Bit | Colours32Bit | UVs16Bit | Idx16Bit,
		CompressedMax = Verts16Bit | NormsPack32 | Colours32Bit | UVs16Bit | IdxNBit,

		_flags_enum = 0,
	};
	#pragma endregion

	#pragma region Support
	template <typename T, typename Base> struct Cont :Base
	{
		// Notes:
		//  - Simple container with moduluo operator [] and a default value when empty.
		//  - Saves having to test for count != 0 when accessing contents.

		std::vector<T> m_cont;
		Cont()
			:m_cont()
		{}
		explicit Cont(size_t initial_size)
			:m_cont(initial_size)
		{}
		size_t size() const
		{
			return m_cont.size();
		}
		void reserve(size_t count)
		{
			m_cont.reserve(s_cast<size_t>(count));
		}
		void resize(size_t count)
		{
			resize(count, T{});
		}
		void resize(size_t count, T item)
		{
			m_cont.resize(count, item);
		}
		void assign(std::initializer_list<T> list)
		{
			m_cont.assign(list);
		}
		void push_back(T const& t)
		{
			m_cont.push_back(t);
		}
		//void emplace_back(T&& t)
		//{
		//	m_cont.emplace_back(std::forward<T>(t));
		//}
		template<class... Args> void emplace_back(Args&&... args)
		{
			m_cont.emplace_back(std::forward<Args>(args)...);
		}
		T const& back() const
		{
			if (size() == 0) return Base::Default;
			return m_cont.back();
		}
		T const& operator[](int i) const
		{
			if (size() == 0) return Base::Default;
			return m_cont[i % size()];
		}
		T const* data() const
		{
			return m_cont.data();
		}
		T const* begin() const
		{
			return m_cont.data();
		}
		T const* end() const
		{
			return m_cont.data() + m_cont.size();
		}
		T& back()
		{
			if (size() == 0) throw std::runtime_error("container is empty");
			return m_cont.back();
		}
		T& operator [] (int i)
		{
			if (size() == 0) throw std::runtime_error("container is empty"); // you need to use a const& to the container
			return m_cont[i % size()];
		}
		T* data()
		{
			return m_cont.data();
		}
		T* begin()
		{
			return m_cont.data();
		}
		T* end()
		{
			return m_cont.data() + m_cont.size();
		}
	};
	struct VBase { static constexpr v4 Default = Origin<v4>(); };
	struct CBase { static constexpr Colour32 Default = Colour32White; };
	struct NBase { static constexpr v4 Default = Zero<v4>(); };
	struct TBase { static constexpr v2 Default = Zero<v2>(); };
	using VCont = Cont<v4, VBase>;
	using CCont = Cont<Colour32, CBase>;
	using NCont = Cont<v4, NBase>;
	using TCont = Cont<v2, TBase>;
	using IdxBuf = geometry::IdxBuf;

	struct Str16;
	struct Nugget;
	struct Mesh;
	struct Material;
	struct Skeleton;
	struct Animation;
	using SkelCont = std::vector<Skeleton>;
	using AnimCont = std::vector<Animation>;
	using Nuggets = std::vector<Nugget>;
	using MatCont = std::vector<Material>;
	using MeshCont = std::vector<Mesh>;
	#pragma endregion

	#pragma region P3D File
	struct FatVert
	{
		// Notes:
		//  - This vertex is intended to be compatible with rdr::Vert.
		v4     m_vert;
		Colour m_diff;
		v4     m_norm;
		v2     m_tex0;
		v2     pad;

		FatVert() = default;
		FatVert(v4 p, Colour c, v4 n, v2 t)
			: m_vert(p)
			, m_diff(c)
			, m_norm(n)
			, m_tex0(t)
			, pad()
		{}

		friend v4     GetP(FatVert const& vert) { return vert.m_vert; }
		friend Colour GetC(FatVert const& vert) { return vert.m_diff; }
		friend v4     GetN(FatVert const& vert) { return vert.m_norm; }
		friend v2     GetT(FatVert const& vert) { return vert.m_tex0; }
	};
	struct Str16
	{
		char str[16];

		Str16(std::string_view s = {})
			:str()
		{
			*this = s;
		}
		Str16& operator = (std::string_view s)
		{
			memset(str, 0, sizeof(str));
			memcpy(&str[0], s.data(), std::min(s.size(), sizeof(str)));
			return *this;
		}
		operator std::string_view() const
		{
			auto slen = strnlen(&str[0], _countof(str));
			return std::string_view(&str[0], slen);
		}
		friend bool operator == (Str16 const& lhs, Str16 const& rhs)
		{
			return strncmp(lhs.str, rhs.str, sizeof(Str16)) == 0;
		}
		friend bool operator != (Str16 const& lhs, Str16 const& rhs)
		{
			return !(lhs == rhs);
		}
	};
	struct Texture
	{
		enum class EType
		{
			Unknown           = 0,
			Diffuse           = 1, // Diffuse/base colour per texel
			AlphaMap          = 2, // Transparency per texel
			ReflectionMap     = 3, // Reflectivity per texel
			NormalMap         = 4, // Surface normal per texel (tangent space)
			Bump              = 5, // Scalar displacement per texel
			Displacement      = 6, // Vec3 displacement per texel
			MetallicRoughness = 7, // Metalness in blue, roughness in green, per texel
			Emissive          = 8, // Emitted colour per texel
		};
		enum class EAddrMode // D3D11_TEXTURE_ADDRESS_MODE
		{
			Wrap       = 1, // D3D11_TEXTURE_ADDRESS_WRAP
			Mirror     = 2, // D3D11_TEXTURE_ADDRESS_MIRROR
			Clamp      = 3, // D3D11_TEXTURE_ADDRESS_CLAMP
			Border     = 4, // D3D11_TEXTURE_ADDRESS_BORDER
			MirrorOnce = 5, // D3D11_TEXTURE_ADDRESS_MIRROR_ONCE
		};
		enum class EFlags
		{
			None = 0,
			Alpha = 1 << 0,

			// A tangent-space normal map whose +Y points up the image (OpenGL/glTF convention). Without it, +Y points down the image (DirectX).
			NormalGreenUp = 1 << 1,

			// A packed linear RGB image stores the non-constant components in RGB order. Restore these omitted components and opaque alpha to one.
			WhiteRed = 1 << 2,
			WhiteGreen = 1 << 3,
			WhiteBlue = 1 << 4,
			_flags_enum = 0,
		};

		// UTF-8 filepath or string identifier for looking up the texture
		std::string m_filepath;

		// Texture type
		EType m_type;

		// How the texture is to be mapped
		EAddrMode m_addr_mode;

		// Texture boolean properties
		EFlags m_flags;

		// Independent U and V wrapping, which 'm_addr_mode' cannot express.
		ETextureWrap m_wrap_s = ETextureWrap::Repeat;
		ETextureWrap m_wrap_t = ETextureWrap::Repeat;

		// Minification and magnification filtering
		ETextureFilter m_min_filter = ETextureFilter::Linear;
		ETextureFilter m_mag_filter = ETextureFilter::Linear;

		// The vertex UV channel that samples this texture
		int m_texcoord = 0;

		// Scales the effect of the texture. Only meaningful for normal maps.
		float m_scale = 1.0f;

		// Affine transform applied to the UVs before sampling
		TexXForm m_uv_transform = {};

		explicit Texture(std::string_view filepath = {}, EType type = EType::Diffuse, EAddrMode addr = EAddrMode::Wrap, EFlags flags = EFlags::None)
			:m_filepath(filepath)
			,m_type(type)
			,m_addr_mode(addr)
			,m_flags(flags)
		{}
	};
	struct Material
	{
		using TexCont = std::vector<Texture>;

		// How the alpha channel of the base colour is interpreted
		enum class EAlphaMode
		{
			Opaque = 0, // Alpha is ignored
			Mask   = 1, // Texels with alpha below 'm_alpha_cutoff' are discarded
			Blend  = 2, // Alpha blends the surface with what is behind it
		};

		// A unique name/guid for the material.
		// The id is always 16 bytes, pad with zeros if you
		// use a string rather than a guid
		Str16 m_id;

		// Object diffuse colour
		Colour m_diffuse;

		// Diffuse textures
		TexCont m_textures;

		// Physically-based shading properties. These describe the surface response and are
		// independent of the textures, which modulate them per-texel when present.
		float m_metallic = 1.0f;
		float m_roughness = 1.0f;
		Colour m_emissive = ColourBlack;
		float m_alpha_cutoff = 0.5f;
		EAlphaMode m_alpha_mode = EAlphaMode::Opaque;
		bool m_double_sided = false;

		Material() = default;
		Material(std::string_view name, Colour const& diff_colour)
			:m_id(name)
			,m_diffuse(diff_colour)
			,m_textures()
		{}

		// Return the first texture of the given type, or null if the material has none.
		Texture const* find_texture(Texture::EType type) const
		{
			for (auto& tex : m_textures)
			{
				if (tex.m_type == type)
					return &tex;
			}
			return nullptr;
		}
	};
	struct Skeleton
	{
		// Notes:
		//  - Bones are in depth-first order. Each bone's parent is the nearest earlier bone with a smaller level.
		//  - 'm_o2bp' is the inverse of each bone's bind pose, in the root object space shared with the meshes that are skinned to it.
		//  - The per-bone containers all have one entry per bone.

		// A unique name for the skeleton. Skins refer to their skeleton by this name.
		std::string m_name;

		// Per-bone data
		std::vector<std::string> m_bone_names;
		std::vector<m4x4> m_o2bp;
		std::vector<uint8_t> m_hierarchy;

		// The number of bones in the skeleton
		int bone_count() const
		{
			return s_cast<int>(m_bone_names.size());
		}
	};
	enum class EAnimKind : uint8_t
	{
		// One key per frame at a fixed frame rate. Only the rotation, position, and scale tracks are used.
		KeyFrame = 0,

		// Keys with velocities and accelerations, optionally at uneven times.
		Kinematic = 1,
	};
	struct Animation
	{
		// Notes:
		//  - Track data is key-major: the value for key 'k' and track 't' is at index 'k * track_count() + t'.
		//  - Each track channel is either empty (meaning the default value: identity rotation, zero position,
		//    unit scale, zero velocity and acceleration) or has 'm_key_count * track_count()' entries.
		//  - Positions, velocities, and accelerations are in the parent space of each bone, in units per second.
		//  - 'm_times' is empty when keys are spaced at '1 / m_frame_rate'. Otherwise it has one time (in seconds) per key.
		//  - 'm_fidxs' is empty when there is one key per source frame. Otherwise it has the source frame index of each key.
		//  - Key-frame animations must leave the velocity, acceleration, time, and frame index channels empty.

		// The name of the animation
		std::string m_name;

		// The name of the skeleton the animation drives
		std::string m_skeleton;

		// How the keys are interpreted
		EAnimKind m_kind = EAnimKind::KeyFrame;

		// The length of the animation (in seconds) and its frame rate
		double m_duration = 0;
		double m_frame_rate = 0;

		// The number of keys
		int m_key_count = 0;

		// The skeleton bone index driven by each track. Length = track count.
		std::vector<uint16_t> m_bone_map;

		// Per-key, per-track channels
		std::vector<quat> m_rotation;
		std::vector<v3> m_ang_vel;
		std::vector<v3> m_ang_acc;
		std::vector<v3> m_position;
		std::vector<v3> m_lin_vel;
		std::vector<v3> m_lin_acc;
		std::vector<v3> m_scale;

		// Per-key timing
		std::vector<float> m_times;
		std::vector<int> m_fidxs;

		// The number of bone tracks
		int track_count() const
		{
			return s_cast<int>(m_bone_map.size());
		}
	};
	struct Skin
	{
		// Notes:
		//  - Influences are one-to-one with the vertices of the owning mesh.
		//    Vertex 'i' uses the influences in the range [m_offsets[i], m_offsets[i+1]).
		//  - Bone indices refer to the bones of the skeleton named by 'm_skeleton'.
		//  - Weights are stored with 16-bit precision, so they round trip to within 1/65535.

		// The name of the skeleton this skin is bound to. Empty means 'no skin'.
		std::string m_skeleton;

		// Influence ranges per vertex. Length is the vertex count + 1 when the skin is present.
		std::vector<int> m_offsets;

		// The influencing bone index and weight for each influence
		std::vector<uint16_t> m_bones;
		std::vector<float> m_weights;

		// The number of vertices the skin has influences for
		int vert_count() const
		{
			return m_offsets.empty() ? 0 : s_cast<int>(m_offsets.size()) - 1;
		}

		// True if the skin is present
		explicit operator bool() const
		{
			return !m_skeleton.empty();
		}
	};
	struct Nugget
	{
		// Notes:
		//  - 'm_mat' is a string id not an index because ids are more reliable if the
		//     model is modified. Indices need fixing if materials get added/removed.
		//  - 'm_vidx' is the main face data. The other buffers, that aren't empty,
		//     are repeated modulo to generate the same number of indices as 'm_vidx'
		ETopo m_topo;  // Geometry topology
		EGeom m_geom;  // Geometry valid data
		Str16 m_mat;   // Material id
		IdxBuf m_vidx; // Vertex indices for faces/lines/points/tetras/etc

		// Constructor
		Nugget() = default;
		Nugget(ETopo topo, EGeom geom, std::string_view mat_id = {}, int idx_stride = sizeof(uint32_t))
			:m_topo(topo)
			,m_geom(geom)
			,m_mat(mat_id)
			,m_vidx(idx_stride)
		{}

		// The number of indices in the nugget
		size_t icount() const
		{
			return m_vidx.size();
		}

		// The stride of the contained indices
		int stride() const
		{
			return m_vidx.stride();
		}

		// Vertex/Index range
		Range<int> vrange() const
		{
			Range<int> r = Range<int>::Reset();
			for (auto idx : m_vidx.span_as<int>())
				r.grow(idx);

			return r;
		}
		Range<int> irange() const
		{
			return Range<int>{0, isize(m_vidx)};
		}

		// Iteration access to the nugget indices
		template <typename TOut = uint32_t> auto indices() const
		{
			return m_vidx.span_as<TOut>();
		}
	};
	struct Mesh
	{
		// Notes:
		//  - A complex model consists of multiple meshes (e.g. a car would have separate meshes
		//    for the body and the wheels (instances?))
		//  - A mesh can contain 1 or more nuggets which are divisions based on material (e.g. the
		//    wheel would have a nugget for the rim, and a nugget for the rubber tyre)
		//  - Nuggets don't need to all have the same topology.
		//  - There is only one transform per mesh. Nuggets don't have transforms.
		//  - The bounding box encloses the mesh. Nuggets don't have bounding boxes.
		struct fat_vert_iter_t
		{
			using proxy = struct proxy_ { FatVert x; FatVert const* operator -> () const { return &x; } };

			Mesh const* m_mesh;
			int m_idx;

			fat_vert_iter_t(Mesh const* mesh, int idx)
				:m_mesh(mesh)
				,m_idx(idx)
			{}
			FatVert operator *() const
			{
				return FatVert
				{
					m_mesh->m_vert[m_idx],
					Colour(m_mesh->m_diff[m_idx]),
					m_mesh->m_norm[m_idx],
					m_mesh->m_tex0[m_idx]
				};
			}
			proxy operator ->() const
			{
				return proxy{**this};
			}
			fat_vert_iter_t& operator ++()
			{
				++m_idx;
				return *this;
			}
			friend bool operator == (fat_vert_iter_t const& lhs, fat_vert_iter_t const& rhs)
			{
				return lhs.m_mesh == rhs.m_mesh && lhs.m_idx == rhs.m_idx;
			}
			friend bool operator != (fat_vert_iter_t const& lhs, fat_vert_iter_t const& rhs)
			{
				return !(lhs == rhs);
			}
			friend bool operator < (fat_vert_iter_t const& lhs, fat_vert_iter_t const& rhs)
			{
				if (lhs.m_mesh != rhs.m_mesh) throw std::runtime_error("Iterators are not from the same mesh");
				return lhs.m_idx < rhs.m_idx;
			}
		};
		struct fat_vert_span_t
		{
			Mesh const* m_mesh;
			fat_vert_span_t(Mesh const* mesh)
				:m_mesh(mesh)
			{}

			// Iterate over vertex indices
			fat_vert_iter_t begin() const
			{
				return fat_vert_iter_t{m_mesh, 0};
			}
			fat_vert_iter_t end() const
			{
				return fat_vert_iter_t{m_mesh, s_cast<int>(m_mesh->vcount())};
			}
		};

		// A name for the model
		std::string m_name;

		// Vertex data
		//  - The nuggets contain indices into the 'm_verts' buffer.
		//  - The same index is also used to access the C,N,T buffers using modulus if needed.
		VCont m_vert;
		CCont m_diff;
		NCont m_norm;
		TCont m_tex0;

		// Bone influences for each vertex (optional)
		Skin m_skin;

		// Index data
		Nuggets m_nugget;

		// Mesh bounding box
		BBox m_bbox;

		// Mesh to parent transform
		m4x4 m_o2p;

		// Child meshes
		MeshCont m_children;

		// Construct
		explicit Mesh(std::string_view name = {})
			:m_name(name)
			,m_vert()
			,m_diff()
			,m_norm()
			,m_tex0()
			,m_skin()
			,m_nugget()
			,m_bbox(BBox::Reset())
			,m_o2p(m4x4::Identity())
		{}

		// The length of the vertex buffer
		size_t vcount() const
		{
			return m_vert.size();
		}

		// The sum of indices of all nuggets
		size_t icount() const
		{
			size_t count = 0;
			for (auto& nug : nuggets()) count += nug.icount();
			return count;
		}

		// The number of nuggets in the mesh
		size_t ncount() const
		{
			return m_nugget.size();
		}

		// The vertex data geometry type. Nuggets can have geometry types with less bits than this
		EGeom geom() const
		{
			// Even if the diff, norm, and tex0 buffers do not have the same number
			// of elements as 'm_vert', the accessor uses modulo index which has the
			// effect of looking like full geometry data.
			return
				(m_vert.size() != 0 ? EGeom::Vert : EGeom::None) |
				(m_diff.size() != 0 ? EGeom::Colr : EGeom::None) |
				(m_norm.size() != 0 ? EGeom::Norm : EGeom::None) |
				(m_tex0.size() != 0 ? EGeom::Tex0 : EGeom::None);
		}

		// Iteration access to the nuggets
		Nuggets const& nuggets() const
		{
			return m_nugget;
		}

		// Iteration access to the verts as 'fat verts'
		fat_vert_span_t fat_verts() const
		{
			return fat_vert_span_t{this};
		}

		// Add 'fvert' to the vert containers
		void add_vert(FatVert const& fvert)
		{
			// Grow a container if not repeatedly adding the same element or the default element
			auto add_to = [](auto& cont, auto const& elem, size_t vcount)
			{
				using ContType = std::decay_t<decltype(cont)>;

				// 2 or more unique elements, assume all are unique
				if (cont.size() > 1)
				{
					cont.push_back(elem);
					return;
				}

				// Different to the first element, fill to 'vcount' and add the new element
				if (cont.size() == 1 && !All(cont[0] == elem))
				{
					cont.resize(vcount - 1, cont[0]);
					cont.push_back(elem);
					return;
				}
				
				// Not equal to the default elem, fill to 'vcount' and add the new element
				if (!All(elem == ContType::Default))
				{
					cont.resize(vcount - 1, ContType::Default);
					cont.push_back(elem);
					return;
				}
			};

			// Verts are always unique
			m_vert.push_back(m_bbox.Grow(fvert.m_vert));
			add_to(m_diff, fvert.m_diff.argb(), vcount());
			add_to(m_norm, fvert.m_norm, vcount());
			add_to(m_tex0, fvert.m_tex0, vcount());
		}

		// Add a nugget to the mesh
		void add_nugget(Nugget const& nugget)
		{
			m_nugget.push_back(nugget);
		}
	};
	struct Scene
	{
		MatCont m_materials;
		SkelCont m_skeletons;
		AnimCont m_animations;
		MeshCont m_meshes;

		Scene()
			:m_materials()
			,m_skeletons()
			,m_animations()
			,m_meshes()
		{}
	};
	struct File
	{
		uint32_t m_version;
		Scene m_scene;

		File()
			:m_version(Version)
			,m_scene()
		{}
	};

	// Call 'func' for each mesh in 'meshes' and all of their descendants, parents before children
	template <typename TMeshes, typename Func> void ForEachMesh(TMeshes& meshes, Func func)
	{
		// Recurse into the children of each mesh after visiting the mesh itself
		for (auto& mesh : meshes)
		{
			func(mesh);
			ForEachMesh(mesh.m_children, func);
		}
	}
	#pragma endregion

	#pragma region Stream traits
	// Traits for a stream-like source
	template <typename Stream> struct traits
	{
		// Move the read/write position in the stream
		static int64_t tellg(Stream& src)
		{
			return static_cast<int64_t>(src.tellg());
		}
		static int64_t tellp(Stream& src)
		{
			return static_cast<int64_t>(src.tellp());
		}
		static bool seekg(Stream& src, int64_t pos)
		{
			return static_cast<bool>(src.seekg(pos));
		}
		static bool seekp(Stream& src, int64_t pos)
		{
			return static_cast<bool>(src.seekp(pos));
		}

		// True if still ok for reading
		static bool good(Stream& src)
		{
			// Check if there is more data available. Eof is not signalled
			// until and attempt to read past the eof is made.
			src.peek();
			return src.good();
		}

		// Read an array
		template <typename TOut> static void read(Stream& src, TOut* out, size_t count)
		{
			if (src.read(char_ptr(out), count * sizeof(TOut))) return;
			throw std::runtime_error("partial read of input stream");
		}

		// Write an array
		template <typename TIn> static void write(Stream& dst, TIn const* in, size_t count)
		{
			if (dst.write(char_ptr(in), count * sizeof(TIn))) return;
			throw std::runtime_error("partial write of output stream");
		}

		// RAII stream position perserver
		struct SavePos
		{
			Stream* m_src;
			int64_t m_pos;

			~SavePos()
			{
				if (m_src == nullptr) return;
				seekg(*m_src, m_pos);
			}
			SavePos()
				:m_src()
				,m_pos()
			{}
			SavePos(Stream& src)
				:m_src(&src)
				,m_pos(tellg(src))
			{}
			SavePos(SavePos&& rhs)
				:SavePos()
			{
				std::swap(m_src, rhs.m_src);
				std::swap(m_pos, rhs.m_pos);
			}
			SavePos(SavePos const&) = delete;
			SavePos& operator =(SavePos&&) = delete;
			SavePos& operator =(SavePos const&) = delete;
		};

		// RAII scope for the stream get pointer
		static SavePos saveg(Stream& src)
		{
			return SavePos(src);
		}
	};
	#pragma endregion

	// Chunk header (8-bytes)
	struct ChunkHeader
	{
		// Notes:
		//  - 'm_length' includes the size of the ChunkHeader

		EChunkId m_id;
		uint32_t m_length;

		ChunkHeader() = default;
		ChunkHeader(EChunkId id, size_t payload)
			:m_id(id)
			, m_length(s_cast<uint32_t>(sizeof(ChunkHeader) + payload))
		{
		}

		// True if null equal to the Null chunk
		explicit operator bool() const
		{
			return m_id != EChunkId::Null;
		}

		// The size (in bytes) of the chunk payload
		constexpr uint32_t payload() const
		{
			assert(m_length >= sizeof(ChunkHeader));
			return m_length - sizeof(ChunkHeader);
		}
	};
	static_assert(sizeof(ChunkHeader) == 8, "Incorrect chunk header size");

	// Used to build an index of a p3d file without having to load all of the data into memory.
	struct ChunkIndex :ChunkHeader
	{
		// Notes:
		//  - 'payload' in these constructors should *not* include the ChunkHeader size
		using Cont = std::vector<ChunkIndex>;
		Cont m_chunks;

		ChunkIndex(EChunkId id, size_t payload)
			:ChunkHeader(id, payload)
			,m_chunks()
		{}
		ChunkIndex(EChunkId id, size_t payload, std::initializer_list<ChunkIndex> chunks)
			:ChunkIndex(id, payload)
		{
			for (auto& c : chunks)
				add(c);
		}
		void add(ChunkIndex const& chunk)
		{
			m_chunks.push_back(chunk);
			m_length += chunk.m_length;
		}
		ChunkIndex const& operator[](EChunkId id) const
		{
			for (auto& c : m_chunks)
				if (c.m_id == id)
					return c;

			throw std::runtime_error(Fmt("Child chunk '%8X' not a member of chunk '%8X'", id, m_id));
		}
		ChunkIndex const& find(std::initializer_list<EChunkId> chunk_id) const
		{
			// Search down the tree for a chunk
			auto const* b = chunk_id.begin();
			auto const* e = chunk_id.end();

			auto const* chunks = &m_chunks;
			for (; b != e; ++b)
			{
				for (auto& c : *chunks)
				{
					if (c.m_id != *b) continue;
					if ((b + 1) == e) return c;
					chunks = &c.m_chunks;
					break;
				}
			}
			return NullChunk();
		}
	};

	// Static null chunk
	inline ChunkIndex const& NullChunk()
	{
		static ChunkIndex nullchunk(EChunkId::Null, 0);
		return nullchunk;
	}

	// Preserve the stream get pointer
	template <typename TSrc> typename traits<TSrc>::SavePos SaveG(TSrc& src)
	{
		return traits<TSrc>::saveg(src);
	}

	// Chunk reading/searching function.
	// 'src' should point to data after a chunk header (or the start of a stream).
	// 'len' is the remaining bytes from 'src' to the end of the parent chunk or stream (can use ~0U to search to the end of the stream).
	// 'len_out' is an output of the length until the end of the parent chunk on return.
	// 'func' is called with the found ChunkHeader and with 'src' positioned at the start of the data for the found chunk.
	// 'func' signature is:   bool Func(ChunkHeader hdr, TSrc& src).
	// 'func' can be a boolean predicate or a parsing function. Return true to stop searching.
	template <typename TSrc, typename Func>
	ChunkHeader Find(TSrc& src, uint32_t len, Func func, uint32_t* len_out = nullptr)
	{
		for (; len != 0 && traits<TSrc>::good(src); )
		{
			auto start = traits<TSrc>::tellg(src);

			// Read the chunk header
			ChunkHeader hdr;
			traits<TSrc>::read(src, &hdr, 1);
			if (hdr.m_length <= len)
				len -= hdr.m_length;
			else
				throw std::runtime_error(Fmt("invalid chunk found at offset 0x%llx", start));

			try
			{
				// Callback with the chunk
				if (func(hdr, src))
				{
					// Update the remaining length
					if (len_out)
						*len_out = len;

					return hdr;
				}
			}
			catch (std::exception& ex)
			{
				// This is a slicing assignment, but that is actually what we want
				ex = std::exception(FmtS("%s\n  %s (%d)", ex.what(), EChunkId_::ToStringA(hdr.m_id), hdr.m_id));
				throw; // Preserves original exception type
			}

			// Seek to the next chunk
			traits<TSrc>::seekg(src, start + hdr.m_length);
		}

		// Update the remaining length
		if (len_out)
			*len_out = 0;

		return ChunkHeader{};
	}

	// Search from the current stream position to the next instance of chunk 'id'.
	// Assumes 'src' is positioned at a chunk header within a parent chunk.
	// 'len' is the number of bytes until the end of the parent chunk.
	// 'len_out' is an output of the length until the end of the parent chunk on return.
	// If 'next' is true and 'src' currently points to an 'id' chunk, then seeks to the next instance of 'id'
	// Returns the found chunk header with the current position of 'src' set immediately after it.
	template <typename TSrc>
	ChunkHeader Find(TSrc& src, uint32_t len, EChunkId id, uint32_t* len_out = nullptr, bool next = false)
	{
		auto chunk = ChunkHeader{};
		Find(src, len, [&](ChunkHeader hdr, TSrc&)
		{
			// If this is the chunk we're looking for return false to say "done"
			if (hdr.m_id == id && !next)
			{
				chunk = hdr;
				return true;
			}

			next = false;
			return false;
		}, len_out);
		return chunk;
	}

	// Search from the current stream position to the nested chunk described by the list.
	// Finds the first matching chunk Id at each level.
	// 'src' is assume to be pointed to a chunk header.
	template <typename TSrc>
	ChunkHeader Find(TSrc& src, uint32_t len, std::initializer_list<EChunkId> chunk_id)
	{
		auto hdr = ChunkHeader{};
		for (auto id : chunk_id)
		{
			hdr = Find(src, len, id);
			if (hdr.m_id != id)
			{
				// Special case the Main chunk, if it's missing assume 'src' is not a p3d stream and throw
				if (id == EChunkId::Main) throw std::runtime_error("Source is not a p3d stream");
				return ChunkHeader{};
			}
			len = hdr.payload();
		}
		return hdr;
	}

	#pragma region Write

	// Notes:
	//  - Each Write function returns the size (in bytes) added to 'out'
	//  - To write out only part of a File, delete the parts in a temporary copy of the file.

	// Write 'hdr' at 'offset', preserving the current output position in 'src'
	template <typename TOut> void UpdateHeader(TOut& out, int64_t offset, ChunkHeader hdr)
	{
		if ((hdr.m_length & 0b11) != 0)
			throw std::runtime_error("Chunk size is not aligned to 4 bytes");

		auto pos = traits<TOut>::tellp(out);
		traits<TOut>::seekp(out, offset);
		traits<TOut>::write(out, &hdr, 1);
		traits<TOut>::seekp(out, pos);
	}

	// Write an array
	template <typename TIn, typename TOut> inline uint32_t Write(TOut& out, TIn const* in, size_t count)
	{
		traits<TOut>::write(out, in, count);
		return s_cast<uint32_t>(count * sizeof(*in));
	}

	// Write bytes to 'out' to pad 'hdr' to a uint32_t boundary
	template <typename TOut> uint32_t PadToU32(TOut& out, uint32_t chunk_size)
	{
		return Write(out, "\0\0\0\0", Pad<uint32_t>(chunk_size, s_cast<int>(sizeof(uint32_t))));
	}

	// Write an array of type 'TIn' and an array of type 'TAs'
	template <typename TAs, typename TIn, typename TOut> inline uint32_t WriteCast(TOut& out, TIn const* in, size_t count)
	{
		if constexpr (std::is_same_v<TIn, TOut>)
		{
			// No type conversion, direct copy
			return Write(out, in, count);
		}
		else
		{
			// Convert from 'TIn' to 'TAs'
			byte_data<> buf(count * sizeof(TAs));

			auto pin = in;
			auto pas = buf.data<TAs>();
			for (auto n = count; n-- != 0;)
				*pas++ = s_cast<TAs>(*pin++);

			return Write(out, buf.data<TAs>(), buf.size<TAs>());
		}
	}

	// Write a single POD type
	template <typename TIn, typename TOut> inline uint32_t Write(TOut& out, TIn const& in)
	{
		return Write(out, &in, 1);
	}

	// Write a string not within a chunk. Note: not padded
	template <typename TOut> uint32_t WriteStr(TOut& out, std::string_view str)
	{
		// Don't combine these because the order of evaluating 'a' and 'b' in 'a + b' is undefined
		uint32_t len = 0;
		len += Write(out, s_cast<uint32_t>(str.size())); // String length;
		len += Write(out, str.data(), str.size());       // String data
		return len;
	}

	// Write a string to 'out'.
	template <typename TOut> uint32_t WriteStr(TOut& out, EChunkId chunk_id, std::string_view str)
	{
		auto offset = traits<TOut>::tellp(out);

		// String chunk header
		ChunkHeader hdr(chunk_id, 0U);
		Write<ChunkHeader>(out, hdr);
		
		// String
		hdr.m_length += WriteStr(out, str);

		// Chunk padding
		hdr.m_length += PadToU32(out, hdr.m_length);

		UpdateHeader(out, offset, hdr);
		return hdr.m_length;
	}

	// Write a texture to 'out'
	template <typename TOut> uint32_t WriteTexture(TOut& out, Texture const& tex)
	{
		auto offset = traits<TOut>::tellp(out);

		// Texture chunk header
		ChunkHeader hdr(EChunkId::Texture, 0U);
		Write<ChunkHeader>(out, hdr);

		// Texture filepath
		hdr.m_length += WriteStr(out, tex.m_filepath);

		// Texture type
		hdr.m_length += Write(out, s_cast<uint8_t>(tex.m_type));

		// Texture address mode
		hdr.m_length += Write(out, s_cast<uint8_t>(tex.m_addr_mode));

		// Texture flags
		hdr.m_length += Write(out, s_cast<uint16_t>(tex.m_flags));

		// Sampler state. These trail the original fields so that files written by earlier
		// versions, which end here, still read correctly.
		hdr.m_length += Write(out, s_cast<uint8_t>(tex.m_wrap_s));
		hdr.m_length += Write(out, s_cast<uint8_t>(tex.m_wrap_t));
		hdr.m_length += Write(out, s_cast<uint8_t>(tex.m_min_filter));
		hdr.m_length += Write(out, s_cast<uint8_t>(tex.m_mag_filter));

		// UV channel, effect scale, and UV transform
		hdr.m_length += Write(out, s_cast<int32_t>(tex.m_texcoord));
		hdr.m_length += Write(out, tex.m_scale);
		hdr.m_length += Write<TexXForm>(out, tex.m_uv_transform);

		// Chunk padding
		hdr.m_length += PadToU32(out, hdr.m_length);

		UpdateHeader(out, offset, hdr);
		return hdr.m_length;
	}

	// Write a diffuse colour chunk to 'out'
	template <typename TOut> uint32_t WriteColour(TOut& out, EChunkId chunk_id, Colour const& colour)
	{
		ChunkHeader hdr(chunk_id, sizeof(Colour));
		Write<ChunkHeader>(out, hdr);
		Write<Colour>(out, colour);
		return hdr.m_length;
	}

	// Write the physically-based shading properties of a material to 'out'
	template <typename TOut> uint32_t WriteMaterialPbr(TOut& out, Material const& mat)
	{
		// The payload is a fixed size, so the length is known up front.
		constexpr uint32_t payload = sizeof(float) + sizeof(float) + sizeof(Colour) + sizeof(float) + sizeof(uint8_t) + sizeof(uint8_t) + sizeof(uint16_t);
		ChunkHeader hdr(EChunkId::MaterialPbr, payload);
		Write<ChunkHeader>(out, hdr);

		Write(out, mat.m_metallic);
		Write(out, mat.m_roughness);
		Write<Colour>(out, mat.m_emissive);
		Write(out, mat.m_alpha_cutoff);
		Write(out, s_cast<uint8_t>(mat.m_alpha_mode));
		Write(out, s_cast<uint8_t>(mat.m_double_sided ? 1 : 0));

		// Pad so the chunk ends on a 4-byte boundary
		Write(out, s_cast<uint16_t>(0));

		return hdr.m_length;
	}

	// Write a material to 'out'
	template <typename TOut> uint32_t WriteMaterial(TOut& out, Material const& mat)
	{
		auto offset = traits<TOut>::tellp(out);

		// Material chunk header
		ChunkHeader hdr(EChunkId::Material, 0U);
		Write<ChunkHeader>(out, hdr);

		// Material name (exactly 16 chars, no need for length first)
		hdr.m_length += Write(out, &mat.m_id.str[0], sizeof(mat.m_id.str));

		// Diffuse colour
		hdr.m_length += WriteColour(out, EChunkId::DiffuseColour, mat.m_diffuse);

		// Physically-based shading properties
		hdr.m_length += WriteMaterialPbr(out, mat);

		// Textures
		for (auto& tex : mat.m_textures)
			hdr.m_length += WriteTexture(out, tex);

		UpdateHeader(out, offset, hdr);
		return hdr.m_length;
	}

	// Write a collection of materials to 'out'
	template <typename TOut> uint32_t WriteMaterials(TOut& out, std::span<Material const> mats)
	{
		if (mats.empty())
			return 0;

		auto offset = traits<TOut>::tellp(out);

		// Materials chunk header
		ChunkHeader hdr(EChunkId::Materials, 0U);
		Write<ChunkHeader>(out, hdr);

		// Material data
		for (auto& mat : mats)
			hdr.m_length += WriteMaterial(out, mat);

		UpdateHeader(out, offset, hdr);
		return hdr.m_length;
	}

	// Write a skeleton to 'out'
	template <typename TOut> uint32_t WriteSkeleton(TOut& out, Skeleton const& skel)
	{
		// The per-bone containers must agree, otherwise the bones cannot be read back consistently
		auto count = skel.bone_count();
		if (isize(skel.m_o2bp) != count || isize(skel.m_hierarchy) != count)
			throw std::runtime_error(Fmt("Skeleton '%s' has inconsistent per-bone data", skel.m_name.c_str()));

		auto offset = traits<TOut>::tellp(out);
		ChunkHeader hdr(EChunkId::Skeleton, 0U);
		Write<ChunkHeader>(out, hdr);

		// Skeleton name
		hdr.m_length += WriteStr(out, skel.m_name);
		hdr.m_length += PadToU32(out, hdr.m_length);

		// Bone count, inverse bind poses, and hierarchy levels
		hdr.m_length += Write(out, s_cast<uint32_t>(count));
		hdr.m_length += Write(out, skel.m_o2bp.data(), skel.m_o2bp.size());
		hdr.m_length += Write(out, skel.m_hierarchy.data(), skel.m_hierarchy.size());
		hdr.m_length += PadToU32(out, hdr.m_length);

		// Bone names
		for (auto const& name : skel.m_bone_names)
			hdr.m_length += WriteStr(out, name);

		hdr.m_length += PadToU32(out, hdr.m_length);

		UpdateHeader(out, offset, hdr);
		return hdr.m_length;
	}

	// Write a collection of skeletons to 'out'
	template <typename TOut> uint32_t WriteSkeletons(TOut& out, std::span<Skeleton const> skels)
	{
		if (skels.empty())
			return 0;

		auto offset = traits<TOut>::tellp(out);
		ChunkHeader hdr(EChunkId::Skeletons, 0U);
		Write<ChunkHeader>(out, hdr);

		// Skeleton data
		for (auto const& skel : skels)
			hdr.m_length += WriteSkeleton(out, skel);

		UpdateHeader(out, offset, hdr);
		return hdr.m_length;
	}

	// Throw if 'anim' breaks the layout rules described in 'Animation'
	inline void ValidateAnimation(Animation const& anim)
	{
		// An animation must have at least one key and one track
		if (anim.m_key_count <= 0 || anim.track_count() == 0)
			throw std::runtime_error(Fmt("Animation '%s' has no keys or no tracks", anim.m_name.c_str()));

		// Every channel must be empty or have one entry per key (and per track for track channels)
		auto track_size = s_cast<size_t>(anim.m_key_count) * anim.track_count();
		auto key_size = s_cast<size_t>(anim.m_key_count);
		auto valid = [](size_t size, size_t expected) { return size == 0 || size == expected; };
		auto tracks_valid =
			valid(anim.m_rotation.size(), track_size) && valid(anim.m_ang_vel.size(), track_size) && valid(anim.m_ang_acc.size(), track_size) &&
			valid(anim.m_position.size(), track_size) && valid(anim.m_lin_vel.size(), track_size) && valid(anim.m_lin_acc.size(), track_size) &&
			valid(anim.m_scale.size(), track_size);
		auto keys_valid = valid(anim.m_times.size(), key_size) && valid(anim.m_fidxs.size(), key_size);
		if (!tracks_valid || !keys_valid)
			throw std::runtime_error(Fmt("Animation '%s' has inconsistent per-key data", anim.m_name.c_str()));

		// Timing must be usable for playback: a finite non-negative duration, and key times that support interval searches.
		// Implicit times need a finite positive frame rate; explicit times must be finite and strictly increasing.
		if (!std::isfinite(anim.m_duration) || anim.m_duration < 0)
			throw std::runtime_error(Fmt("Animation '%s' has an invalid duration", anim.m_name.c_str()));

		if (anim.m_times.empty())
		{
			if (!std::isfinite(anim.m_frame_rate) || anim.m_frame_rate <= 0)
				throw std::runtime_error(Fmt("Animation '%s' has an invalid frame rate", anim.m_name.c_str()));
		}
		else
		{
			for (size_t i = 0; i != anim.m_times.size(); ++i)
			{
				// Each time must be finite and later than the previous one
				if (!std::isfinite(anim.m_times[i]) || (i != 0 && !(anim.m_times[i] > anim.m_times[i - 1])))
					throw std::runtime_error(Fmt("Animation '%s' has non-finite or non-increasing key times", anim.m_name.c_str()));
			}
		}

		// Key-frame animations only use the rotation, position, and scale channels
		auto has_kinematic_data = !anim.m_ang_vel.empty() || !anim.m_ang_acc.empty() || !anim.m_lin_vel.empty() || !anim.m_lin_acc.empty() || !anim.m_times.empty() || !anim.m_fidxs.empty();
		if (anim.m_kind == EAnimKind::KeyFrame && has_kinematic_data)
			throw std::runtime_error(Fmt("Key-frame animation '%s' contains kinematic data", anim.m_name.c_str()));
	}

	// Write an animation to 'out'
	template <typename TOut> uint32_t WriteAnimation(TOut& out, Animation const& anim)
	{
		// Invalid animations cannot be read back consistently
		ValidateAnimation(anim);

		auto offset = traits<TOut>::tellp(out);
		ChunkHeader hdr(EChunkId::Animation, 0U);
		Write<ChunkHeader>(out, hdr);

		// Names
		hdr.m_length += WriteStr(out, anim.m_name);
		hdr.m_length += WriteStr(out, anim.m_skeleton);
		hdr.m_length += PadToU32(out, hdr.m_length);

		// Kind, timing, and key count. The kind is padded to keep the following fields 4-byte aligned.
		hdr.m_length += Write(out, anim.m_kind);
		hdr.m_length += Write(out, "\0\0\0", 3);
		hdr.m_length += Write(out, anim.m_duration);
		hdr.m_length += Write(out, anim.m_frame_rate);
		hdr.m_length += Write(out, s_cast<uint32_t>(anim.m_key_count));

		// Each array is written as a count followed by its elements
		auto write_array = [&](auto const& arr)
		{
			hdr.m_length += Write(out, s_cast<uint32_t>(arr.size()));
			hdr.m_length += Write(out, arr.data(), arr.size());
		};

		// Bone map. Its 16-bit entries need padding before the 4-byte aligned channels.
		write_array(anim.m_bone_map);
		hdr.m_length += PadToU32(out, hdr.m_length);

		// Track channels then key timing
		write_array(anim.m_rotation);
		write_array(anim.m_ang_vel);
		write_array(anim.m_ang_acc);
		write_array(anim.m_position);
		write_array(anim.m_lin_vel);
		write_array(anim.m_lin_acc);
		write_array(anim.m_scale);
		write_array(anim.m_times);
		write_array(anim.m_fidxs);

		UpdateHeader(out, offset, hdr);
		return hdr.m_length;
	}

	// Write a collection of animations to 'out'
	template <typename TOut> uint32_t WriteAnimations(TOut& out, std::span<Animation const> anims)
	{
		if (anims.empty())
			return 0;

		auto offset = traits<TOut>::tellp(out);
		ChunkHeader hdr(EChunkId::Animations, 0U);
		Write<ChunkHeader>(out, hdr);

		// Animation data
		for (auto const& anim : anims)
			hdr.m_length += WriteAnimation(out, anim);

		UpdateHeader(out, offset, hdr);
		return hdr.m_length;
	}

	// Write a bounding box to 'out'
	template <typename TOut> uint32_t WriteMeshBBox(TOut& out, BBox const& bbox)
	{
		if (bbox == BBox::Reset())
			return 0;

		if (bbox.m_radius.x < 0 ||
			bbox.m_radius.y < 0 ||
			bbox.m_radius.z < 0)
			throw std::runtime_error("Writing an invalid bounding box into p3d");

		ChunkHeader hdr(EChunkId::MeshBBox, sizeof(BBox));
		Write<ChunkHeader>(out, hdr);
		Write<BBox>(out, bbox);
		return hdr.m_length;
	}

	// Write a mesh to parent transform to 'out'
	template <typename TOut> uint32_t WriteMeshTransform(TOut& out, m4x4 const& o2p)
	{
		if (All(o2p == m4x4::Identity()))
			return 0;

		ChunkHeader hdr(EChunkId::MeshTransform, sizeof(m4x4));
		Write<ChunkHeader>(out, hdr);
		Write<m4x4>(out, o2p);
		return hdr.m_length;
	}

	// Write vertices to 'out'
	template <typename TOut> uint32_t WriteVertices(TOut& out, VCont const& verts, EFlags flags)
	{
		if (verts.size() == 0)
			return 0;

		auto offset = traits<TOut>::tellp(out);

		ChunkHeader hdr(EChunkId::MeshVerts, 0U);
		Write<ChunkHeader>(out, hdr);

		// Count
		hdr.m_length += Write(out, s_cast<uint32_t>(verts.size()));

		// Format
		auto fmt = s_cast<EVertFormat>((int(flags) >> Flags::VertsOfs) & Flags::Mask);
		hdr.m_length += Write(out, s_cast<uint16_t>(fmt));

		// Vertex data
		switch (fmt)
		{
		case EVertFormat::Verts32Bit:
			{
				// Stride
				hdr.m_length += Write<uint16_t>(out, sizeof(float[3]));

				// Use 32bit floats for position data
				byte_data<> buf(verts.size() * sizeof(float[3]));
				auto ptr = buf.data<float>();
				for (auto& v : verts)
				{
					*ptr++ = v.x;
					*ptr++ = v.y;
					*ptr++ = v.z;
				}

				hdr.m_length += Write(out, buf.data(), buf.size());
				break;
			}
		case EVertFormat::Verts16Bit:
			{
				// Stride
				hdr.m_length += Write<uint16_t>(out, sizeof(half_t[3]));

				// Use 16bit floats for position data
				byte_data<> buf(verts.size() * sizeof(half_t[3]));
				auto ptr = buf.data<uint16_t>();
				for (auto& v : verts)
				{
					auto h = F32toF16(v);
					*ptr++ = h.x;
					*ptr++ = h.y;
					*ptr++ = h.z;
				}

				hdr.m_length += Write(out, buf.data(), buf.size());
				break;
			}
		default:
			{
				throw std::runtime_error("Unknown vertex storage flags");
			}
		}

		// Chunk padding
		hdr.m_length += PadToU32(out, hdr.m_length);

		UpdateHeader(out, offset, hdr);
		return hdr.m_length;
	}

	// Write vertex colours to 'out'
	template <typename TOut> uint32_t WriteColours(TOut& out, CCont const& colours, EFlags flags)
	{
		if (colours.size() == 0)
			return 0;

		auto offset = traits<TOut>::tellp(out);

		ChunkHeader hdr(EChunkId::MeshColours, 0U);
		Write<ChunkHeader>(out, hdr);

		// Count
		hdr.m_length += Write(out, s_cast<uint32_t>(colours.size()));

		// Format
		auto fmt = s_cast<EColourFormat>((int(flags) >> Flags::ColoursOfs) & Flags::Mask);
		hdr.m_length += Write(out, s_cast<uint16_t>(fmt));

		// Vertex colour data
		switch (fmt)
		{
		case EColourFormat::Colours32Bit:
			{
				// Stride
				hdr.m_length += Write<uint16_t>(out, sizeof(uint32_t));

				// Use AARRGGBB 32-bit colour values
				byte_data<> buf(colours.size() * sizeof(Colour32));
				auto ptr = buf.data<Colour32>();
				for (auto& c : colours)
					*ptr++ = c;

				hdr.m_length += Write(out, buf.data(), buf.size());
				break;
			}
		default:
			{
				throw std::runtime_error("Unknown vertex colours storage flag");
			}
		}
		
		// Chunk padding
		hdr.m_length += PadToU32(out, hdr.m_length);

		UpdateHeader(out, offset, hdr);
		return hdr.m_length;
	}

	// Write vertex normals to 'out'
	template <typename TOut> uint32_t WriteNormals(TOut& out, NCont const& norms, EFlags flags)
	{
		if (norms.size() == 0)
			return 0;

		auto offset = traits<TOut>::tellp(out);

		ChunkHeader hdr(EChunkId::MeshNorms, 0U);
		Write<ChunkHeader>(out, hdr);

		// Count
		hdr.m_length += Write(out, s_cast<uint32_t>(norms.size()));
				
		// Format
		auto fmt = s_cast<ENormFormat>((int(flags) >> Flags::NormsOfs) & Flags::Mask);
		hdr.m_length += Write(out, s_cast<uint16_t>(fmt));

		// Vertex data
		switch (fmt)
		{
		case ENormFormat::Norms32Bit:
			{
				// Stride
				hdr.m_length += Write<uint16_t>(out, sizeof(float[3]));

				// Use 32bit floats for normals
				byte_data<> buf(norms.size() * sizeof(float[3]));
				auto ptr = buf.data<float>();
				for (auto& n : norms)
				{
					*ptr++ = n.x;
					*ptr++ = n.y;
					*ptr++ = n.z;
				}

				hdr.m_length += Write(out, buf.data(), buf.size());
				break;
			}
		case ENormFormat::Norms16Bit:
			{
				// Stride
				hdr.m_length += Write<uint16_t>(out, sizeof(half_t[3]));

				// Use 16bit floats for normals
				byte_data<> buf(norms.size() * sizeof(half_t[3]));
				auto ptr = buf.data<half_t>();
				for (auto& n : norms)
				{
					auto h = F32toF16(n);
					*ptr++ = h.x;
					*ptr++ = h.y;
					*ptr++ = h.z;
				}

				hdr.m_length += Write(out, buf.data(), buf.size());
				break;
			}
		case ENormFormat::NormsPack32:
			{
				// Stride
				hdr.m_length += Write<uint16_t>(out, sizeof(uint32_t));

				// Pack normals into 32bits
				byte_data<> buf(norms.size() * sizeof(uint32_t));
				auto ptr = buf.data<uint32_t>();
				for (auto& n : norms)
					*ptr++ = Norm32bit::Compress(n);

				hdr.m_length += Write(out, buf.data(), buf.size());
				break;
			}
		default:
			{
				throw std::runtime_error("Unknown normals storage flag");
			}
		}

		// Chunk padding
		hdr.m_length += PadToU32(out, hdr.m_length);

		UpdateHeader(out, offset, hdr);
		return hdr.m_length;
	}

	// Write texture coordinates to 'out'
	template <typename TOut> uint32_t WriteTexCoords(TOut& out, TCont const& uvs, EFlags flags)
	{
		if (uvs.size() == 0)
			return 0;

		auto offset = traits<TOut>::tellp(out);

		ChunkHeader hdr(EChunkId::MeshUVs, 0U);
		Write<ChunkHeader>(out, hdr);

		// Count
		hdr.m_length += Write(out, s_cast<uint32_t>(uvs.size()));

		// Format
		auto fmt = s_cast<EUVFormat>((int(flags) >> Flags::UVsOfs) & Flags::Mask);
		hdr.m_length += Write(out, s_cast<uint16_t>(fmt));

		// Texture coords
		switch (fmt)
		{
		case EUVFormat::UVs32Bit:
			{
				// Stride
				hdr.m_length += Write<uint16_t>(out, sizeof(float[2]));

				// Use 32-bit float values
				byte_data<> buf(uvs.size() * sizeof(float[2]));
				auto ptr = buf.data<float>();
				for (auto& u : uvs)
				{
					*ptr++ = u.x;
					*ptr++ = u.y;
				}

				hdr.m_length += Write(out, buf.data(), buf.size());
				break;
			}
		case EUVFormat::UVs16Bit:
			{
				// Stride
				hdr.m_length += Write<uint16_t>(out, sizeof(half_t[2]));

				// Use 16-bit float values
				byte_data<> buf(uvs.size() * sizeof(half_t[2]));
				auto ptr = buf.data<half_t>();
				for (auto& u : uvs)
				{
					auto h = F32toF16(v4{u, 0, 0});
					*ptr++ = h.x;
					*ptr++ = h.y;
				}

				hdr.m_length += Write(out, buf.data(), buf.size());
				break;
			}
		default:
			{
				throw std::runtime_error("Unknown texture coordinates storage flag");
			}
		}

		// Chunk padding
		hdr.m_length += PadToU32(out, hdr.m_length);

		UpdateHeader(out, offset, hdr);
		return hdr.m_length;
	}

	// Write index data to 'out'
	template <typename TOut, typename Idx> uint32_t WriteIndices(TOut& out, IdxBuf const& idx, EFlags flags)
	{
		// Note:
		//  - 'Idx' is the data type of the values in 'idx'
		//  - 'flags' controls the type of indices that are written to 'out'.
		//  - 'chunkid' labels the type of indices being written.

		auto offset = traits<TOut>::tellp(out);

		ChunkHeader hdr(EChunkId::MeshVIdx, 0U);
		Write<ChunkHeader>(out, hdr);

		// If the format is 'IdxSrc', set 'fmt' to match 'Idx'
		auto fmt = s_cast<EIndexFormat>((int(flags) >> Flags::IndexOfs) & Flags::Mask);
		fmt = fmt != EIndexFormat::IdxSrc ? fmt :
			std::is_same_v<Idx, uint32_t> ? EIndexFormat::Idx32Bit :
			std::is_same_v<Idx, uint16_t> ? EIndexFormat::Idx16Bit :
			std::is_same_v<Idx, uint8_t > ? EIndexFormat::Idx8Bit :
			throw std::runtime_error("Unsupported index stride");

		// Count
		hdr.m_length += Write(out, s_cast<uint32_t>(idx.size()));

		// Format
		hdr.m_length += Write(out, s_cast<uint16_t>(fmt));

		// Index data
		switch (fmt)
		{
			case EIndexFormat::Idx32Bit:
			{
				// Stride (of written indices. Possibly different to idx.m_stride)
				hdr.m_length += Write<uint16_t>(out, sizeof(uint32_t));

				// Convert from 'Idx' to uint32_t
				hdr.m_length += WriteCast<uint32_t>(out, idx.data<Idx>(), idx.size());
				break;
			}
			case EIndexFormat::Idx16Bit:
			{
				// Stride (of written indices. Possibly different to idx.m_stride)
				hdr.m_length += Write<uint16_t>(out, sizeof(uint16_t));

				// Convert from 'Idx' to uint16_t
				hdr.m_length += WriteCast<uint16_t>(out, idx.data<Idx>(), idx.size());
				break;
			}
			case EIndexFormat::Idx8Bit:
			{
				// Stride (of written indices. Possibly different to idx.m_stride)
				hdr.m_length += Write<uint16_t>(out, sizeof(uint8_t));

				// Convert from 'Idx' to uint8_t
				hdr.m_length += WriteCast<uint8_t>(out, idx.data<Idx>(), idx.size());
				break;
			}
			case EIndexFormat::IdxNBit:
			{
				// Stride (of written indices *after decompression* == idx.m_stride)
				hdr.m_length += Write<uint16_t>(out, sizeof(Idx));

				// Use ZigZag encoded variable length integers (like protobuf)
				byte_data<> buf;
				buf.reserve(idx.size() * 3 / 2);

				// Fill 'buf' with variable length indices
				int64_t prev = 0;
				for (auto i : idx.span_as<Idx>())
				{
					// Get the delta from the previous index
					auto delta = i - prev;

					// ZigZag encode to prevent negative 2s compliment numbers using lots of space
					constexpr int BitWidth = sizeof(Idx) * 8;
					auto zz = static_cast<uint64_t>((delta << 1) ^ (delta >> (BitWidth - 1)));

					// Variable length int encode
					for (; zz > 127; zz >>= 7)
						buf.push_back(s_cast<uint8_t>(0x80 | (zz & 0x7F)));
					buf.push_back(s_cast<uint8_t>(zz));

					// Update the new previous value
					prev += delta;
				}

				hdr.m_length += Write(out, buf.data(), buf.size());
				break;
			}
			default:
			{
				throw std::runtime_error("Unknown texture coordinates storage flag");
			}
		}

		// Chunk padding
		hdr.m_length += PadToU32(out, hdr.m_length);

		UpdateHeader(out, offset, hdr);
		return hdr.m_length;
	}
	template <typename TOut> inline uint32_t WriteIndices(TOut& out, IdxBuf const& idx, EFlags flags)
	{
		// Convert from runtime 'stride' to compile time index type
		switch (idx.stride())
		{
			case 4: return WriteIndices<TOut, uint32_t>(out, idx, flags); break;
			case 2: return WriteIndices<TOut, uint16_t>(out, idx, flags); break;
			case 1: return WriteIndices<TOut, uint8_t>(out, idx, flags); break;
			default: throw std::runtime_error(FmtS("Unsupported index stride: %d", idx.stride()));
		}
	}

	// Write a mesh nugget to 'out'
	template <typename TOut> uint32_t WriteNugget(TOut& out, Nugget const& nug, EFlags flags)
	{
		auto offset = traits<TOut>::tellp(out);

		// Mesh chunk header
		ChunkHeader hdr(EChunkId::MeshNugget, 0U);
		Write<ChunkHeader>(out, hdr);

		// Mesh topology
		hdr.m_length += Write<uint16_t>(out, s_cast<uint16_t>(nug.m_topo));

		// Mesh geometry
		hdr.m_length += Write<uint16_t>(out, s_cast<uint16_t>(nug.m_geom));

		// Material id
		hdr.m_length += WriteStr(out, EChunkId::MeshMatId, nug.m_mat);

		// Face/Line/Tetra/etc indices
		hdr.m_length += WriteIndices(out, nug.m_vidx, flags);
		
		UpdateHeader(out, offset, hdr);
		return hdr.m_length;
	}

	// Write the bone influences of a mesh to 'out'. 'vcount' is the vertex count of the owning mesh.
	template <typename TOut> uint32_t WriteMeshSkin(TOut& out, Skin const& skin, size_t vcount)
	{
		if (!skin)
			return 0;

		// The influences must cover the mesh vertices exactly and the ranges must be consistent
		if (s_cast<size_t>(skin.vert_count()) != vcount)
			throw std::runtime_error("Skin vertex count does not match the mesh vertex count");
		if (skin.m_bones.size() != skin.m_weights.size() || s_cast<size_t>(skin.m_offsets.back()) != skin.m_bones.size())
			throw std::runtime_error("Skin influence data is inconsistent");

		auto offset = traits<TOut>::tellp(out);
		ChunkHeader hdr(EChunkId::MeshSkin, 0U);
		Write<ChunkHeader>(out, hdr);

		// Skeleton name
		hdr.m_length += WriteStr(out, skin.m_skeleton);
		hdr.m_length += PadToU32(out, hdr.m_length);

		// Vertex and influence counts
		hdr.m_length += Write(out, s_cast<uint32_t>(vcount));
		hdr.m_length += Write(out, s_cast<uint32_t>(skin.m_bones.size()));

		// The influence count for each vertex. Counts are bytes, so a vertex can have at most 255 influences.
		std::vector<uint8_t> counts(vcount);
		for (size_t i = 0; i != vcount; ++i)
		{
			auto n = skin.m_offsets[i + 1] - skin.m_offsets[i];
			if (n < 0 || n > 255)
				throw std::runtime_error("Skin influence count per vertex must be in the range [0,255]");

			counts[i] = s_cast<uint8_t>(n);
		}
		hdr.m_length += Write(out, counts.data(), counts.size());
		hdr.m_length += PadToU32(out, hdr.m_length);

		// Bone indices, then weights quantised to 16-bit normalised values
		std::vector<uint16_t> weights(skin.m_weights.size());
		for (size_t i = 0; i != weights.size(); ++i)
			weights[i] = s_cast<uint16_t>(std::lround(std::clamp(skin.m_weights[i], 0.0f, 1.0f) * 65535.0f));

		hdr.m_length += Write(out, skin.m_bones.data(), skin.m_bones.size());
		hdr.m_length += Write(out, weights.data(), weights.size());
		hdr.m_length += PadToU32(out, hdr.m_length);

		UpdateHeader(out, offset, hdr);
		return hdr.m_length;
	}

	// Write a mesh to 'out'
	template <typename TOut> uint32_t WriteMesh(TOut& out, Mesh const& mesh, EFlags flags)
	{
		auto offset = traits<TOut>::tellp(out);

		// Mesh chunk header
		ChunkHeader hdr(EChunkId::Mesh, 0U);
		Write<ChunkHeader>(out, hdr);

		// Mesh name
		hdr.m_length += WriteStr(out, EChunkId::MeshName, mesh.m_name);

		// Mesh bounding box
		hdr.m_length += WriteMeshBBox(out, mesh.m_bbox);

		// Mesh to parent transform
		hdr.m_length += WriteMeshTransform(out, mesh.m_o2p);

		// Vertex data
		hdr.m_length += WriteVertices(out, mesh.m_vert, flags);

		// Colour data
		hdr.m_length += WriteColours(out, mesh.m_diff, flags);

		// Normals data
		hdr.m_length += WriteNormals(out, mesh.m_norm, flags);

		// UV data
		hdr.m_length += WriteTexCoords(out, mesh.m_tex0, flags);

		// Skinning data
		hdr.m_length += WriteMeshSkin(out, mesh.m_skin, mesh.vcount());

		// Write each nugget
		for (auto const& nugget : mesh.m_nugget)
			hdr.m_length += WriteNugget(out, nugget, flags);

		// Child meshes are nested mesh chunks, positioned relative to this mesh by their 'm_o2p'
		for (auto const& child : mesh.m_children)
			hdr.m_length += WriteMesh(out, child, flags);

		UpdateHeader(out, offset, hdr);
		return hdr.m_length;
	}

	// Write a collection of meshes to 'out'
	template <typename TOut> uint32_t WriteMeshes(TOut& out, std::span<Mesh const> meshs, EFlags flags)
	{
		auto offset = traits<TOut>::tellp(out);

		// Meshes chunk header
		ChunkHeader hdr(EChunkId::Meshes, 0U);
		Write<ChunkHeader>(out, hdr);

		// Mesh data
		for (auto& mesh : meshs)
			hdr.m_length += WriteMesh(out, mesh, flags);

		UpdateHeader(out, offset, hdr);
		return hdr.m_length;
	}

	// Write a scene to 'out'
	template <typename TOut> uint32_t WriteScene(TOut& out, Scene const& scene, EFlags flags)
	{
		auto offset = traits<TOut>::tellp(out);

		ChunkHeader hdr(EChunkId::Scene, 0U);
		Write<ChunkHeader>(out, hdr);

		// Scene materials
		hdr.m_length += WriteMaterials(out, scene.m_materials);

		// Scene skeletons. These precede the meshes so that readers can resolve skins as meshes are read.
		hdr.m_length += WriteSkeletons(out, scene.m_skeletons);

		// Scene animations. These refer to the skeletons by name.
		hdr.m_length += WriteAnimations(out, scene.m_animations);

		// Scene meshes
		hdr.m_length += WriteMeshes(out, scene.m_meshes, flags);

		UpdateHeader(out, offset, hdr);
		return hdr.m_length;
	}

	// Write the file version chunk
	template <typename TOut> uint32_t WriteVersion(TOut& out, uint32_t version)
	{
		ChunkHeader hdr(EChunkId::FileVersion, sizeof(uint32_t));
		Write<ChunkHeader>(out, hdr);
		Write<uint32_t>(out, version);
		return hdr.m_length;
	}

	// Write the p3d file to an ostream-like output.
	template <typename TOut> uint32_t Write(TOut& out, File const& file, EFlags flags = EFlags::Default)
	{
		// Notes:
		//  - Cannot use forward iteration only because some chunk sizes are not known ahead of time.
		//  - The chunk sizes in 'index' are ignored/overwritten, compressed chunks will have smaller sizes.

		auto offset = traits<TOut>::tellp(out);

		// Write a proxy file chunk header. The length will be filled in at the end once known.
		ChunkHeader hdr(EChunkId::Main, 0U);
		Write<ChunkHeader>(out, hdr);

		// Write the file version
		hdr.m_length += WriteVersion(out, file.m_version);

		// Write the scene
		hdr.m_length += WriteScene(out, file.m_scene, flags);

		UpdateHeader(out, offset, hdr);
		return hdr.m_length;
	}

	#pragma endregion

	#pragma region Read

	// Notes:
	//  - All of these Read functions assume 'src' points to the start
	//    of the chunk data of the corresponding chunk type.
	//  - Backwards compatibility is only needed in the Read functions.

	// Read an array
	template <typename TOut, typename TSrc> inline void Read(TSrc& src, TOut* out, size_t count)
	{
		traits<TSrc>::read(src, out, count);
	}

	// Read an array with element transforming.
	// 'TIn' is the data type of the elements to read.
	// 'count' is the number of times to call 'out'
	// 'stride' is the size in bytes consumed with each call to 'out'
	// 'out' is an output function used to consume the read elements.
	template <typename TIn, typename TOut, typename TSrc> inline void Read(TSrc& src, size_t count, size_t stride, TOut out)
	{
		// Example:
		//  count = 3, stride = 12 bytes, sizeof(TIn) = 4 bytes
		//  'element' is the unit consumed by the 'out' callback.
		//    => element size in units of TIn = stride / sizeof(TIn) = 3 TIn/element

		constexpr int PageSizeBytes = 0x10000;

		if (stride > PageSizeBytes)
			throw std::runtime_error("Stride value is too large for local page buffer.");
		if ((stride % sizeof(TIn)) != 0)
			throw std::runtime_error("Stride value must be a multiple of the size of the input elements");

		// Local buffer
		std::vector<TIn> page(PageSizeBytes / sizeof(TIn));
		auto const page_max = PageSizeBytes / stride; // the number of whole elements that fit in 'page'
		auto const elem_size = stride / sizeof(TIn);  // the element size in units of 'Tin'

		for (; count != 0; )
		{
			// The number of 'TIn's to read
			auto n = elem_size * std::min(count, page_max);
			Read(src, &page[0], n);

			auto const* pbeg = &page[0];
			auto const* pend = &page[0] + n;
			for (auto p = pbeg; p != pend; p += elem_size, --count)
				out(p);
		}
	}

	// Read a single type
	template <typename TOut, typename TSrc> inline TOut Read(TSrc& src)
	{
		TOut out;
		Read(src, &out, 1);
		return out;
	}

	// Read a string. 'src' is assumed to point to the start of a EChunkId::CStr chunk data
	template <typename TSrc, typename TStr = std::string> TStr ReadStr(TSrc& src, uint32_t len)
	{
		// Read the string length
		auto count = Read<uint32_t>(src);
		len -= sizeof(uint32_t);

		// Read the string data
		TStr str(count, '\0');
		Read(src, str.data(), str.size());
		return str;
	}

	// Skip the padding written after 'consumed' bytes of a chunk (including the chunk header) to reach a 4-byte boundary
	template <typename TSrc> inline uint32_t SkipPad(TSrc& src, uint32_t consumed)
	{
		char pad[4];
		auto n = Pad<uint32_t>(consumed, s_cast<int>(sizeof(uint32_t)));
		Read(src, &pad[0], n);
		return n;
	}

	// Read a texture. 'src' is assumed to point to the start of EChunkId::Texture chunk data
	template <typename TSrc> Texture ReadTexture(TSrc& src, uint32_t len)
	{
		Texture tex;
	
		// Texture filepath length
		auto flen = Read<uint32_t>(src);
		len -= sizeof(uint32_t);

		// Texture filepath
		tex.m_filepath.resize(flen);
		Read(src, tex.m_filepath.data(), tex.m_filepath.size());
		len -= s_cast<uint32_t>(tex.m_filepath.size());

		// Texture type
		tex.m_type = s_cast<Texture::EType>(Read<uint8_t>(src));
		len -= sizeof(uint8_t);

		// Texture address mode
		tex.m_addr_mode = s_cast<Texture::EAddrMode>(Read<uint8_t>(src));
		len -= sizeof(uint8_t);

		// Texture flags
		tex.m_flags = s_cast<Texture::EFlags>(Read<uint16_t>(src));
		len -= sizeof(uint16_t);

		// Files written before the sampler fields existed end here, followed only by alignment
		// padding. Fall back to the nearest equivalent of the single legacy address mode.
		constexpr uint32_t sampler_size = 4 * sizeof(uint8_t) + sizeof(int32_t) + sizeof(float) + sizeof(TexXForm);
		if (len < sampler_size)
		{
			auto wrap =
				tex.m_addr_mode == Texture::EAddrMode::Wrap ? ETextureWrap::Repeat :
				tex.m_addr_mode == Texture::EAddrMode::Mirror ? ETextureWrap::MirroredRepeat :
				ETextureWrap::ClampToEdge;

			tex.m_wrap_s = wrap;
			tex.m_wrap_t = wrap;
			return tex;
		}

		// Sampler state
		tex.m_wrap_s = s_cast<ETextureWrap>(Read<uint8_t>(src));
		tex.m_wrap_t = s_cast<ETextureWrap>(Read<uint8_t>(src));
		tex.m_min_filter = s_cast<ETextureFilter>(Read<uint8_t>(src));
		tex.m_mag_filter = s_cast<ETextureFilter>(Read<uint8_t>(src));

		// UV channel, effect scale, and UV transform
		tex.m_texcoord = s_cast<int>(Read<int32_t>(src));
		tex.m_scale = Read<float>(src);
		tex.m_uv_transform = Read<TexXForm>(src);

		return tex;
	}

	// Read a material. 'src' is assumed to point to the start of EChunkId::Material chunk data
	template <typename TSrc> Material ReadMaterial(TSrc& src, uint32_t len)
	{
		Material mat;

		Read(src, mat.m_id.str, sizeof(Str16));
		len -= sizeof(Str16);

		Find(src, len, [&](ChunkHeader hdr, TSrc& src)
		{
			switch (hdr.m_id)
			{
			case EChunkId::DiffuseColour:
				{
					mat.m_diffuse = Read<Colour>(src);
					break;
				}
			case EChunkId::MaterialPbr:
				{
					mat.m_metallic = Read<float>(src);
					mat.m_roughness = Read<float>(src);
					mat.m_emissive = Read<Colour>(src);
					mat.m_alpha_cutoff = Read<float>(src);
					mat.m_alpha_mode = s_cast<Material::EAlphaMode>(Read<uint8_t>(src));
					mat.m_double_sided = Read<uint8_t>(src) != 0;
					break;
				}
			case EChunkId::Texture:
				{
					mat.m_textures.emplace_back(ReadTexture(src, hdr.payload()));
					break;
				}
			}
			return false;
		});
		return mat;
	}

	// Fill a container of verts. 'src' is assumed to point to the start of EChunkId::MeshVerts chunk data
	template <typename TSrc> VCont ReadMeshVerts(TSrc& src, uint32_t len)
	{
		VCont cont;

		// Read the count
		auto count = Read<uint32_t>(src);
		len -= sizeof(uint32_t);

		// Read the format
		auto fmt = s_cast<EVertFormat>(Read<uint16_t>(src));
		len -= sizeof(uint16_t);

		// Read the stride
		auto stride = Read<uint16_t>(src);
		len -= sizeof(uint16_t);

		// Integrity check - remember data may be padded
		if (count * stride <= len)
			cont.resize(count);
		else
			throw std::runtime_error(Fmt("Vertex list count is invalid. Count is %d, data available for %d.", count, len / stride));

		// Read the vertex data into memory. Inflate to v4
		auto ptr = cont.data();
		switch (fmt)
		{
			case EVertFormat::Verts32Bit:
			{
				Read<float>(src, count, stride, [&](float const* p) { *ptr++ = v4{ p[0], p[1], p[2], 1.0f }; });
				break;
			}
			case EVertFormat::Verts16Bit:
			{
				Read<half_t>(src, count, stride, [&](half_t const* p) { *ptr++ = F16toF32<v4>(Half4{ p[0], p[1], p[2], 1.0_hf }); });
				break;
			}
			default:
			{
				throw std::runtime_error("Unsupported mesh vertex format");
			}
		}

		return cont;
	}

	// Fill a container of colours. 'src' is assumed to point to the start of EChunkId::MeshColours chunk data
	template <typename TSrc> CCont ReadMeshColours(TSrc& src, uint32_t len)
	{
		CCont cont;

		// Read the count
		auto count = Read<uint32_t>(src);
		len -= sizeof(uint32_t);

		// Read the format
		auto fmt = s_cast<EColourFormat>(Read<uint16_t>(src));
		len -= sizeof(uint16_t);

		// Read the stride
		auto stride = Read<uint16_t>(src);
		len -= sizeof(uint16_t);

		// Integrity check - remember data may be padded
		if (count * stride <= len)
			cont.resize(count);
		else
			throw std::runtime_error(Fmt("Colours list count is invalid. Count is %d, data available for %d.", count, len / stride));

		// Read the vertex colour data into memory. Inflate to Colour32
		auto ptr = cont.data();
		switch (fmt)
		{
		case EColourFormat::Colours32Bit:
			{
				Read<uint32_t>(src, count, stride, [&](uint32_t const* p) { *ptr++ = Colour32{p[0]}; });
				break;
			}
		default:
			{
				throw std::runtime_error("Unsupported mesh vertex colour format");
			}
		}

		return cont;
	}

	// Fill a container of normals. 'src' is assumed to point to the start of EChunkId::MeshNorms chunk data
	template <typename TSrc> NCont ReadMeshNorms(TSrc& src, uint32_t len)
	{
		NCont cont;

		// Read the count
		auto count = Read<uint32_t>(src);
		len -= sizeof(uint32_t);

		// Read the format
		auto fmt = s_cast<ENormFormat>(Read<uint16_t>(src));
		len -= sizeof(uint16_t);

		// Read the stride
		auto stride = Read<uint16_t>(src);
		len -= sizeof(uint16_t);

		// Integrity check - remember data may be padded
		if (count * stride <= len)
			cont.resize(count);
		else
			throw std::runtime_error(Fmt("Normals list count is invalid. Count is %d, data available for %d.", count, len / stride));

		// Read the normals data into memory. Inflate to v4
		auto ptr = cont.data();
		switch (fmt)
		{
			case ENormFormat::Norms32Bit:
			{
				Read<float>(src, count, stride, [&](float const* p) { *ptr++ = v4{ p[0], p[1], p[2], 0.0f }; });
				break;
			}
			case ENormFormat::Norms16Bit:
			{
				Read<half_t>(src, count, stride, [&](half_t const* p) { *ptr++ = F16toF32<v4>(Half4{ p[0], p[1], p[2], 0.0_hf }); });
				break;
			}
			case ENormFormat::NormsPack32:
			{
				Read<uint32_t>(src, count, stride, [&](uint32_t const* p) { *ptr++ = Norm32bit::Decompress(p[0]); });
				break;
			}
			default:
			{
				throw std::runtime_error("Unsupported mesh normals format");
			}
		}

		return cont;
	}

	// Fill a container of UVs. 'src' is assumed to point to the start of EChunkId::MeshUVs chunk data
	template <typename TSrc> TCont ReadMeshUVs(TSrc& src, uint32_t len)
	{
		TCont cont;

		// Read the count
		auto count = Read<uint32_t>(src);
		len -= sizeof(uint32_t);

		// Read the format
		auto fmt = s_cast<EUVFormat>(Read<uint16_t>(src));
		len -= sizeof(uint16_t);

		// Read the stride
		auto stride = Read<uint16_t>(src);
		len -= sizeof(uint16_t);

		// Integrity check - remember data may be padded
		if (count * stride <= len)
			cont.resize(count);
		else
			throw std::runtime_error(Fmt("Texture UVs list count is invalid. Count is %d, data available for %d.", count, len / stride));

		// Read the texture coord data into memory. Inflate to v2
		auto ptr = cont.data();
		switch (fmt)
		{
			case EUVFormat::UVs32Bit:
			{
				Read<float>(src, count, stride, [&](float const* p) { *ptr++ = v2{ p[0], p[1] }; });
				break;
			}
			case EUVFormat::UVs16Bit:
			{
				Read<half_t>(src, count, stride, [&](half_t const* p) { *ptr++ = F16toF32<v4>(Half4{ p[0], p[1], 0.0_hf, 0.0_hf }).xy; });
				break;
			}
			default:
			{
				throw std::runtime_error("Unsupported mesh UV format");
			}
		}

		return cont;
	}

	// Fill a container of indices. 'src' is assumed to point to the start of EChunkId::Mesh?Idx chunk data
	template <typename TSrc> IdxBuf ReadIndices(TSrc& src, uint32_t len)
	{
		IdxBuf cont;

		// Read the count
		auto count = Read<uint32_t>(src);
		len -= sizeof(uint32_t);

		// Read the format
		auto fmt = s_cast<EIndexFormat>(Read<uint16_t>(src));
		len -= sizeof(uint16_t);

		// Read the stride
		auto stride = Read<uint16_t>(src);
		len -= sizeof(uint16_t);

		// Integrity check
		if (count * stride > len && fmt != EIndexFormat::IdxNBit)
			throw std::runtime_error(Fmt("Indices buffer count is invalid. Count is %d, data available for %d.", count, len / stride));

		// Read the index data into memory
		switch (fmt)
		{
			case EIndexFormat::Idx32Bit:
			{
				cont.resize(count, stride);
				Read(src, cont.data<uint32_t>(), cont.size());
				break;
			}
			case EIndexFormat::Idx16Bit:
			{
				cont.resize(count, stride);
				Read(src, cont.data<uint16_t>(), cont.size());
				break;
			}
			case EIndexFormat::Idx8Bit:
			{
				cont.resize(count, stride);
				Read(src, cont.data<uint8_t>(), cont.size());
				break;
			}
			case EIndexFormat::IdxNBit:
			{
				// For IdxNBit, the stride value is the size of each decompressed index,
				// *not* the per-element size of the data in 'src' (like it is for other chunks).
				cont.reserve(count, stride);
				cont.resize(0, stride);

				// Read compressed indices into a local buffer
				byte_data<> buf(len);
				Read(src, buf.data(), buf.size());

				// Decompress from 'buf' into 'cont'
				// Note, that 'buf' contains padding, so the loop needs to stop when 'count' indices are read.
				int64_t prev = 0;
				auto const* p = buf.data<uint8_t>();
				auto const* pend = p + buf.size<uint8_t>();
				for (int i = 0; i != s_cast<int>(count) && p != pend; ++i, ++p)
				{
					int s = 0;
					uint64_t zz = 0;
					for (; p != pend && (*p & 0x80); ++p, s += 7)
						zz |= static_cast<uint64_t>(*p & 0x7F) << s;
					if (p != pend)
						zz |= static_cast<uint64_t>(*p & 0x7F) << s;

					// ZigZag decode
					auto delta = static_cast<int64_t>((zz & 1) ? (zz >> 1) ^ -1 : (zz >> 1));

					// Get the index value from the delta (only works for little endian!)
					auto idx = prev + delta;
					cont.push_back(idx);

					prev += delta;
				}

				// Integrity check
				if (cont.size() != count)
					throw std::runtime_error(Fmt("Index buffer count is invalid. Count is %d, %d indices provided.", count, static_cast<uint32_t>(cont.size() / stride)));

				break;
			}
			default:
			{
				throw std::runtime_error("Unsupported index buffer format");
			}
		}

		return cont;
	}

	// Read a mesh nugget. 'src' is assumed to point to the start of EChunkId::MeshNugget chunk data
	template <typename TSrc> Nugget ReadMeshNugget(TSrc& src, uint32_t len)
	{
		Nugget nugget;

		// Read the mesh topology
		nugget.m_topo = static_cast<ETopo>(Read<uint16_t>(src));
		len -= sizeof(uint16_t);

		// Read the mesh geometry
		nugget.m_geom = static_cast<EGeom>(Read<uint16_t>(src));
		len -= sizeof(uint16_t);

		// Read the child chunks
		Find(src, len, [&](ChunkHeader hdr, TSrc& src)
		{
			switch (hdr.m_id)
			{
				case EChunkId::MeshMatId:
				{
					// Read the material id
					auto id = ReadStr(src, hdr.payload());
					nugget.m_mat = id;
					break;
				}
				case EChunkId::MeshVIdx:
				{
					nugget.m_vidx = ReadIndices(src, hdr.payload());
					break;
				}
			}
			return false;
		});

		return nugget;
	}

	// Read a skeleton. 'src' is assumed to point to the start of EChunkId::Skeleton chunk data
	template <typename TSrc> Skeleton ReadSkeleton(TSrc& src, uint32_t)
	{
		Skeleton skel;

		// Offsets are measured from the start of the chunk header, matching the writer's padding
		auto consumed = s_cast<uint32_t>(sizeof(ChunkHeader));

		// Skeleton name
		skel.m_name = ReadStr(src, 0U);
		consumed += s_cast<uint32_t>(sizeof(uint32_t) + skel.m_name.size());
		consumed += SkipPad(src, consumed);

		// Bone count, inverse bind poses, and hierarchy levels
		auto count = Read<uint32_t>(src);
		skel.m_o2bp.resize(count);
		skel.m_hierarchy.resize(count);
		Read(src, skel.m_o2bp.data(), count);
		Read(src, skel.m_hierarchy.data(), count);
		consumed += s_cast<uint32_t>(sizeof(uint32_t) + count * (sizeof(m4x4) + sizeof(uint8_t)));
		consumed += SkipPad(src, consumed);

		// Bone names
		skel.m_bone_names.reserve(count);
		for (uint32_t i = 0; i != count; ++i)
			skel.m_bone_names.push_back(ReadStr(src, 0U));

		return skel;
	}

	// Read an animation. 'src' is assumed to point to the start of EChunkId::Animation chunk data
	template <typename TSrc> Animation ReadAnimation(TSrc& src, uint32_t len)
	{
		Animation anim;

		// Offsets are measured from the start of the chunk header, matching the writer's padding
		auto consumed = s_cast<uint32_t>(sizeof(ChunkHeader));

		// Counts come from the file, so check they fit in the rest of the chunk payload before allocating
		auto require = [&](uint32_t count, size_t elem_size)
		{
			auto used = consumed - s_cast<uint32_t>(sizeof(ChunkHeader));
			if (used > len || count > (len - used) / elem_size)
				throw std::runtime_error(Fmt("Animation chunk is truncated or has an invalid array count (%u)", count));
		};

		// Strings are a length followed by their characters
		auto read_str = [&](std::string& str)
		{
			auto count = Read<uint32_t>(src);
			consumed += s_cast<uint32_t>(sizeof(uint32_t));
			require(count, 1);
			str.resize(count);
			Read(src, str.data(), str.size());
			consumed += count;
		};

		// Names
		read_str(anim.m_name);
		read_str(anim.m_skeleton);
		consumed += SkipPad(src, consumed);

		// Kind, timing, and key count
		char kind_pad[3];
		anim.m_kind = Read<EAnimKind>(src);
		Read(src, &kind_pad[0], 3);
		anim.m_duration = Read<double>(src);
		anim.m_frame_rate = Read<double>(src);
		anim.m_key_count = s_cast<int>(Read<uint32_t>(src));
		consumed += s_cast<uint32_t>(4 + 2 * sizeof(double) + sizeof(uint32_t));

		// Each array is a count followed by its elements
		auto read_array = [&](auto& arr)
		{
			auto count = Read<uint32_t>(src);
			consumed += s_cast<uint32_t>(sizeof(uint32_t));
			require(count, sizeof(arr[0]));
			arr.resize(count);
			Read(src, arr.data(), arr.size());
			consumed += s_cast<uint32_t>(count * sizeof(arr[0]));
		};

		// Bone map, padded to the 4-byte aligned channels
		read_array(anim.m_bone_map);
		consumed += SkipPad(src, consumed);

		// Track channels then key timing
		read_array(anim.m_rotation);
		read_array(anim.m_ang_vel);
		read_array(anim.m_ang_acc);
		read_array(anim.m_position);
		read_array(anim.m_lin_vel);
		read_array(anim.m_lin_acc);
		read_array(anim.m_scale);
		read_array(anim.m_times);
		read_array(anim.m_fidxs);

		// The file is untrusted input, so reject animations that consumers would read out of bounds
		ValidateAnimation(anim);
		return anim;
	}

	// Read the bone influences of a mesh. 'src' is assumed to point to the start of EChunkId::MeshSkin chunk data
	template <typename TSrc> Skin ReadMeshSkin(TSrc& src, uint32_t)
	{
		Skin skin;

		// Offsets are measured from the start of the chunk header, matching the writer's padding
		auto consumed = s_cast<uint32_t>(sizeof(ChunkHeader));

		// Skeleton name
		skin.m_skeleton = ReadStr(src, 0U);
		consumed += s_cast<uint32_t>(sizeof(uint32_t) + skin.m_skeleton.size());
		consumed += SkipPad(src, consumed);

		// Vertex and influence counts
		auto vcount = Read<uint32_t>(src);
		auto icount = Read<uint32_t>(src);
		consumed += 2 * sizeof(uint32_t);

		// Convert the per-vertex counts into influence ranges
		std::vector<uint8_t> counts(vcount);
		Read(src, counts.data(), counts.size());
		consumed += vcount;
		consumed += SkipPad(src, consumed);

		skin.m_offsets.resize(vcount + 1);
		skin.m_offsets[0] = 0;
		for (uint32_t i = 0; i != vcount; ++i)
			skin.m_offsets[i + 1] = skin.m_offsets[i] + counts[i];

		if (s_cast<uint32_t>(skin.m_offsets.back()) != icount)
			throw std::runtime_error("Skin influence counts do not match the influence total");

		// Bone indices and normalised weights
		std::vector<uint16_t> weights(icount);
		skin.m_bones.resize(icount);
		Read(src, skin.m_bones.data(), skin.m_bones.size());
		Read(src, weights.data(), weights.size());

		skin.m_weights.resize(icount);
		for (uint32_t i = 0; i != icount; ++i)
			skin.m_weights[i] = weights[i] / 65535.0f;

		return skin;
	}

	// Read a mesh. 'src' is assumed to point to the start of EChunkId::Mesh chunk data
	template <typename TSrc> Mesh ReadMesh(TSrc& src, uint32_t len)
	{
		Mesh mesh;
		Find(src, len, [&](ChunkHeader hdr, TSrc& src)
		{
			switch (hdr.m_id)
			{
				case EChunkId::MeshName:
				{
					mesh.m_name = ReadStr(src, hdr.payload());
					break;
				}
				case EChunkId::MeshBBox:
				{
					mesh.m_bbox = Read<BBox>(src);
					break;
				}
				case EChunkId::MeshTransform:
				{
					mesh.m_o2p = Read<m4x4>(src);
					break;
				}
				case EChunkId::MeshVerts:
				{
					mesh.m_vert = ReadMeshVerts(src, hdr.payload());
					break;
				}
				case EChunkId::MeshColours:
				{
					mesh.m_diff = ReadMeshColours(src, hdr.payload());
					break;
				}
				case EChunkId::MeshNorms:
				{
					mesh.m_norm = ReadMeshNorms(src, hdr.payload());
					break;
				}
				case EChunkId::MeshUVs:
				{
					mesh.m_tex0 = ReadMeshUVs(src, hdr.payload());
					break;
				}
				case EChunkId::MeshSkin:
				{
					mesh.m_skin = ReadMeshSkin(src, hdr.payload());
					break;
				}
				case EChunkId::MeshNugget:
				{
					mesh.m_nugget.emplace_back(ReadMeshNugget(src, hdr.payload()));
					break;
				}
				case EChunkId::Mesh:
				{
					auto child = ReadMesh(src, hdr.payload());
					mesh.m_children.emplace_back(std::move(child));
					break;
				}
			}
			return false;
		});
		return mesh;
	}

	// Fill a container of materials. 'src' is assumed to point to the start of EChunkId::Materials chunk data
	template <typename TSrc> MatCont ReadSceneMaterials(TSrc& src, uint32_t len)
	{
		MatCont mats;
		Find(src, len, [&](ChunkHeader hdr, TSrc& src)
		{
			switch (hdr.m_id)
			{
				case EChunkId::Material:
					mats.emplace_back(ReadMaterial(src, hdr.payload()));
					break;
			}
			return false;
		});
		return mats;
	}

	// Fill a container of skeletons. 'src' is assumed to point to the start of EChunkId::Skeletons chunk data
	template <typename TSrc> SkelCont ReadSceneSkeletons(TSrc& src, uint32_t len)
	{
		SkelCont skels;
		Find(src, len, [&](ChunkHeader hdr, TSrc& src)
		{
			switch (hdr.m_id)
			{
				case EChunkId::Skeleton:
				{
					skels.emplace_back(ReadSkeleton(src, hdr.payload()));
					break;
				}
			}
			return false;
		});
		return skels;
	}

	// Fill a container of animations. 'src' is assumed to point to the start of EChunkId::Animations chunk data
	template <typename TSrc> AnimCont ReadSceneAnimations(TSrc& src, uint32_t len)
	{
		AnimCont anims;
		Find(src, len, [&](ChunkHeader hdr, TSrc& src)
		{
			switch (hdr.m_id)
			{
				case EChunkId::Animation:
				{
					anims.emplace_back(ReadAnimation(src, hdr.payload()));
					break;
				}
			}
			return false;
		});
		return anims;
	}

	// Fill a container of meshes. 'src' is assumed to point to the start of EChunkId::Meshes chunk data
	template <typename TSrc> MeshCont ReadSceneMeshes(TSrc& src, uint32_t len)
	{
		MeshCont meshes;
		Find(src, len, [&](ChunkHeader hdr, TSrc& src)
		{
			switch (hdr.m_id)
			{
				case EChunkId::Mesh:
					meshes.emplace_back(ReadMesh(src, hdr.payload()));
					break;
			}
			return false;
		});
		return meshes;
	}

	// Read a scene. 'src' is assumed to point to the start of EChunkId::Scene chunk data
	template <typename TSrc> Scene ReadScene(TSrc& src, uint32_t len)
	{
		Scene scene;
		Find(src, len, [&](ChunkHeader hdr, TSrc& src)
			{
				switch (hdr.m_id)
				{
				case EChunkId::Materials:
					{
						scene.m_materials = ReadSceneMaterials(src, hdr.payload());
						break;
					}
				case EChunkId::Skeletons:
					{
						scene.m_skeletons = ReadSceneSkeletons(src, hdr.payload());
						break;
					}
				case EChunkId::Animations:
					{
						scene.m_animations = ReadSceneAnimations(src, hdr.payload());
						break;
					}
				case EChunkId::Meshes:
					{
						scene.m_meshes = ReadSceneMeshes(src, hdr.payload());
						break;
					}
				}
				return false;
			});
		return scene;
	}

	// Read a p3d::File into memory from an istream-like source. Uses forward iteration only.
	template <typename TSrc> File Read(TSrc& src)
	{
		File file;

		// Check that this is actually a P3D stream
		auto main = Read<ChunkHeader>(src);
		if (main.m_id != EChunkId::Main)
			throw std::runtime_error("Source is not a p3d stream");

		// Read the sub chunks
		Find(src, main.payload(), [&](ChunkHeader hdr, TSrc& src)
			{
				switch (hdr.m_id)
				{
				case EChunkId::FileVersion:
					file.m_version = Read<uint32_t>(src);
					break;
				case EChunkId::Scene:
					file.m_scene = ReadScene(src, hdr.payload());
					break;
				}
				return false;
			});

		return file;
	}

	#pragma endregion

	#pragma region Utility

	// Extract the materials in the given P3D stream
	template <typename TSrc, typename TOut> void ExtractMaterials(TSrc& src, TOut out)
	{
		// Restore the src position on return
		auto save = SaveG(src);

		// Find the materials chunk
		auto materials = Find(src, ~0U, {EChunkId::Main, EChunkId::Scene, EChunkId::Materials});
		if (materials.m_id == p3d::EChunkId::Materials)
		{
			Find(src, materials.payload(), [&](p3d::ChunkHeader hdr, std::istream& src)
				{
					// Extract the material. 'out' returns true to stop
					if (hdr.m_id != EChunkId::Material) return false;
					return out(ReadMaterial(src, hdr.payload()));
				});
		}
	}

	// Extract the skeletons in the given P3D stream
	template <typename TSrc, typename TOut> void ExtractSkeletons(TSrc& src, TOut out)
	{
		// Restore the src position on return
		auto save = SaveG(src);

		// Find the skeletons chunk
		auto skeletons = Find(src, ~0U, {EChunkId::Main, EChunkId::Scene, EChunkId::Skeletons});
		if (skeletons.m_id == EChunkId::Skeletons)
		{
			Find(src, skeletons.payload(), [&](ChunkHeader hdr, TSrc& src)
				{
					// Extract the skeleton. 'out' returns true to stop
					if (hdr.m_id != EChunkId::Skeleton) return false;
					return out(ReadSkeleton(src, hdr.payload()));
				});
		}
	}

	// Extract the animations in the given P3D stream
	template <typename TSrc, typename TOut> void ExtractAnimations(TSrc& src, TOut out)
	{
		// Restore the src position on return
		auto save = SaveG(src);

		// Find the animations chunk
		auto animations = Find(src, ~0U, {EChunkId::Main, EChunkId::Scene, EChunkId::Animations});
		if (animations.m_id == EChunkId::Animations)
		{
			Find(src, animations.payload(), [&](ChunkHeader hdr, TSrc& src)
				{
					// Extract the animation. 'out' returns true to stop
					if (hdr.m_id != EChunkId::Animation) return false;
					return out(ReadAnimation(src, hdr.payload()));
				});
		}
	}

	// Extract the meshes from a P3D stream
	template <typename TSrc, typename TOut> void ExtractMeshes(TSrc& src, TOut out)
	{
		// Restore the src position on return
		auto save = SaveG(src);

		// Find the meshes chunk
		auto meshes = Find(src, ~0U, {EChunkId::Main, EChunkId::Scene, EChunkId::Meshes});
		if (meshes.m_id == EChunkId::Meshes)
		{
			// Read the meshes
			Find(src, meshes.payload(), [&](ChunkHeader hdr, TSrc& src)
				{
					// Extract the mesh. 'out' returns true to stop
					if (hdr.m_id != EChunkId::Mesh) return false;
					return out(ReadMesh(src, hdr.payload()));
				});
		}
	}

	namespace impl
	{
		// Return the flat-export index count, including a reflected strip's degenerate head.
		inline size_t ExportIndexCount(Nugget const& nug, bool reflected)
		{
			// Only triangle strips need an extra index to reverse their winding.
			switch (nug.m_topo)
			{
				case ETopo::TriStrip:
				{
					// Empty strips have no winding to reverse.
					return nug.icount() + (reflected && nug.icount() != 0 ? 1 : 0);
				}
				case ETopo::Undefined:
				case ETopo::PointList:
				case ETopo::LineList:
				case ETopo::LineStrip:
				case ETopo::TriList:
				case ETopo::LineListAdj:
				case ETopo::LineStripAdj:
				case ETopo::TriListAdj:
				case ETopo::TriStripAdj:
				{
					// Other topologies retain their original index count.
					return nug.icount();
				}
				default:
				{
					// Unknown topologies cannot define an export range.
					throw std::runtime_error("Unsupported topology type");
				}
			}
		}

		// Visit flat-export indices with triangle-list and strip winding corrected for a reflected transform.
		template <typename Func> void ForEachExportIndex(Nugget const& nug, bool reflected, Func const& func)
		{
			// Change winding without copying the index buffer or changing its source topology.
			auto indices = nug.m_vidx.span_as<int>();
			switch (nug.m_topo)
			{
				case ETopo::TriList:
				{
					// Swapping two corners reverses each independent triangle.
					if (reflected)
					{
						// Triangle-list nuggets contain complete triples.
						for (auto i = indices.begin(); i != indices.end();)
						{
							// Keep the first corner and exchange the remaining two.
							auto a = *i++;
							auto b = *i++;
							auto c = *i++;
							func(a);
							func(c);
							func(b);
						}
						return;
					}
					break;
				}
				case ETopo::TriStrip:
				{
					// One degenerate head shifts every real triangle's parity, for both odd and even strip lengths.
					if (reflected && nug.icount() != 0)
						func(*indices.begin());

					break;
				}
				case ETopo::Undefined:
				case ETopo::PointList:
				case ETopo::LineList:
				case ETopo::LineStrip:
				case ETopo::LineListAdj:
				case ETopo::LineStripAdj:
				case ETopo::TriListAdj:
				case ETopo::TriStripAdj:
				{
					// Non-list/strip triangle topologies retain their existing export representation.
					break;
				}
				default:
				{
					// Unknown topologies have no defined index traversal.
					throw std::runtime_error("Unsupported topology type");
				}
			}

			// Unreflected indices and strip traversal retain their source order.
			for (auto idx : indices)
			{
				// Send each index to the format-specific writer.
				func(idx);
			}
		}

		// Return a normal-direction transform that also handles flattened mesh transforms.
		inline m3x3 NormalToWorld(m4x4 const& o2w)
		{
			// Crossed basis columns give the inverse-transpose direction without dividing by a possibly zero determinant.
			auto n2w = m3x3{ Cross(o2w.y.xyz, o2w.z.xyz), Cross(o2w.z.xyz, o2w.x.xyz), Cross(o2w.x.xyz, o2w.y.xyz) };
			if (Dot(o2w.x.xyz, n2w.x) < 0.0f)
				n2w = -n2w;

			// A common scale preserves directions without mistaking small model units for zero-length normals.
			auto scale = MaxElementAbs(n2w);
			if (scale != 0.0f)
				n2w /= scale;

			return n2w;
		}

		// Visit flat-export meshes in parent-first order with their accumulated model-space transforms.
		template <typename Func> void ForEachExportMesh(MeshCont const& meshes, m4x4 const& p2w, Func const& func)
		{
			// Preserve parent transforms even when a mesh contains no exportable geometry.
			for (auto const& mesh : meshes)
			{
				auto o2w = p2w * mesh.m_o2p;
				func(mesh, o2w);
				ForEachExportMesh(mesh.m_children, o2w, func);
			}
		}
	}

	// Write flat C++ geometry in parent-first order, baking hierarchy transforms into positions, normals, winding, and bounds.
	template <typename TOut> void WriteAsCode(TOut& out, File const& file, char const* indent = "")
	{
		// Flatten the hierarchy without copying or changing the source meshes.
		std::string ind = indent;
		impl::ForEachExportMesh(file.m_scene.m_meshes, m4x4::Identity(), [&](Mesh const& mesh, m4x4 const& o2w)
		{
			// Empty parents still contribute their transforms to descendant meshes.
			if (mesh.vcount() == 0)
				return;

			// Keep normals perpendicular under nonuniform scaling, including flattened meshes.
			auto n2w = impl::NormalToWorld(o2w);
			auto reflected = Dot(o2w.x.xyz, Cross(o2w.y.xyz, o2w.z.xyz)) < 0.0f;
			auto bbox = BBox::Reset();

			// Mesh name
			out << "// " << mesh.m_name << "\n";

			// Write the model vertices
			out << ind << "#pragma region Verts\n";
			out << ind << "static rdr::Vert const verts[] =\n";
			out << ind << "{\n";
			ind.push_back('\t');
			for (auto const& vert : mesh.fat_verts())
			{
				auto p = o2w * vert.m_vert;
				auto c = vert.m_diff;
				auto n = Normalise(n2w * vert.m_norm.xyz, v3::Zero());
				auto t = vert.m_tex0;
				Grow(bbox, p);
				out << ind
					<< "{"
					<< Fmt("{%+ff, %+ff, %+ff, 1.0f}, ", p.x, p.y, p.z)
					<< Fmt("{%+ff, %+ff, %+ff, %+ff}, ", c.r, c.g, c.b, c.a)
					<< Fmt("{%+ff, %+ff, %+ff, 0.0f}, ", n.x, n.y, n.z)
					<< Fmt("{%+ff, %+ff}", t.x, t.y)
					<< "},\n";
			}
			ind.pop_back();
			out << ind << "};\n";
			out << ind << "#pragma endregion\n";

			// Write the model indices
			out << ind << "#pragma region Indices\n";
			out << ind << "static " << (mesh.vcount() < 0x10000 ? "uint16_t" : "uint32_t") << " const idxs[] =\n";
			out << ind << "{\n";
			ind.push_back('\t');
			for (auto& nug : mesh.m_nugget)
			{
				// Preserve nugget boundaries while correcting reflected triangles.
				out << ind << "// nugget " << (&nug - mesh.m_nugget.data()) << "\n";
				auto i = 0;
				impl::ForEachExportIndex(nug, reflected, [&](int idx)
				{
					// Keep the existing text layout independent of index traversal.
					out << (i == 0 ? ind : "");
					out << idx << ", ";
					out << (i == 31 ? "\n" : " ");
					++i %= 32;
				});
				out << (i != 0 ? "\n" : "");
			}
			ind.pop_back();
			out << ind << "};\n";
			out << ind << "#pragma endregion\n";

			// Write the model nuggets
			out << ind << "#pragma region Nuggets\n";
			out << ind << "static rdr::NuggetProps const nuggets[] =\n";
			out << ind << "{\n";
			ind.push_back('\t');
			size_t ibeg = 0;
			for (auto& nug : mesh.m_nugget)
			{
				// Include degenerate strip heads so later nuggets start at their emitted index offset.
				auto vrange = nug.vrange();
				auto icount = impl::ExportIndexCount(nug, reflected);
				out << ind 
					<< "rdr::NuggetProps{"
					<< "rdr::ETopo{" << s_cast<int>(nug.m_topo) << "}, "
					<< "rdr::EGeom{" << s_cast<int>(nug.m_geom) << "}, "
					<< "nullptr, "
					<< "rdr::Range{" << vrange.m_beg << "," << vrange.m_end << "}, "
					<< "rdr::Range{" << ibeg << "," << ibeg + icount << "}"
					<< "},\n";
				ibeg += icount;
			}
			ind.pop_back();
			out << ind << "};\n";
			out << ind << "#pragma endregion\n";

			// Write the bbox
			out << ind << "#pragma region BoundingBox\n";
			out << ind << "static pr::BBox const bbox =\n";
			out << ind << "{\n";
			ind.push_back('\t');
			out << ind << Fmt("{%+ff, %+ff, %+ff, 1.0f},\n", bbox.m_centre.x, bbox.m_centre.y, bbox.m_centre.z);
			out << ind << Fmt("{%+ff, %+ff, %+ff, 0.0f},\n", bbox.m_radius.x, bbox.m_radius.y, bbox.m_radius.z);
			ind.pop_back();
			out << ind << "}\n";
			out << ind << "#pragma endregion\n";
		});
	}
	
	// Write flat LDraw geometry in parent-first order, baking hierarchy transforms into positions, normals, and winding.
	template <typename TOut> void WriteAsScript(TOut& out, File const& file, char const* indent = "")
	{
		// Emit one flat group while retaining each mesh's accumulated transform.
		auto ind = std::string{ indent };

		out << ind << "*Group {\n";
		ind.push_back('\t');

		// Add a *Mesh for each mesh in the scene
		impl::ForEachExportMesh(file.m_scene.m_meshes, m4x4::Identity(), [&](Mesh const& mesh, m4x4 const& o2w)
		{
			// No geometry in the mesh, skip...
			if (mesh.m_nugget.empty())
				return;

			// Match the normal transform used by the C++ flat export.
			auto n2w = impl::NormalToWorld(o2w);
			auto reflected = Dot(o2w.x.xyz, Cross(o2w.y.xyz, o2w.z.xyz)) < 0.0f;

			// Mesh
			out << ind << "*Mesh " << mesh.m_name << " {\n";
			ind.push_back('\t');

			// Verts
			if (mesh.m_vert.size() != 0)
			{
				out << ind << "*Verts {\n";
				ind.push_back('\t');

				for (int i = 0, iend = s_cast<int>(mesh.vcount()); i != iend; ++i)
				{
					auto vert = o2w * static_cast<v4>(mesh.m_vert[i]);
					out << ind << FmtS("%f %f %f\n", vert.x, vert.y, vert.z);
				}

				ind.pop_back();
				out << ind << "}\n";
			}

			// Colours
			if (mesh.m_diff.size() != 0)
			{
				out << ind << "*Colours {\n";
				ind.push_back('\t');

				for (int i = 0, iend = s_cast<int>(mesh.vcount()); i != iend; ++i)
				{
					auto& diff = mesh.m_diff[i];
					out << ind << FmtS("%8.8X\n", diff.argb);
				}

				ind.pop_back();
				out << ind << "}\n";
			}

			// Normals
			if (mesh.m_norm.size() != 0)
			{
				out << ind << "*Normals {\n";
				ind.push_back('\t');

				for (int i = 0, iend = s_cast<int>(mesh.vcount()); i != iend; ++i)
				{
					auto norm = Normalise(n2w * mesh.m_norm[i].xyz, v3::Zero());
					out << ind << FmtS("%f %f %f\n", norm.x, norm.y, norm.z);
				}

				ind.pop_back();
				out << ind << "}\n";
			}

			// UVs
			if (mesh.m_tex0.size() != 0)
			{
				out << ind << "*TexCoords {\n";
				ind.push_back('\t');

				for (int i = 0, iend = s_cast<int>(mesh.vcount()); i != iend; ++i)
				{
					auto& uv = mesh.m_tex0[i];
					out << ind << FmtS("%f %f\n", uv.x, uv.y);
				}

				ind.pop_back();
				out << ind << "}\n";
			}

			// Nuggets
			for (auto const& nug : mesh.m_nugget)
			{
				switch (nug.m_topo)
				{
					case ETopo::LineList:  out << ind << "*LineList {\n"; break;
					case ETopo::LineStrip: out << ind << "*LineStrip {\n"; break;
					case ETopo::TriList:   out << ind << "*TriList {\n"; break;
					case ETopo::TriStrip:  out << ind << "*TriStrip {\n"; break;
					default: throw std::runtime_error("Unsupported topology type");
				}
				ind.push_back('\t');

				// Indices
				auto i = 0U;
				impl::ForEachExportIndex(nug, reflected, [&](int vi)
				{
					// Share winding correction with C++ while retaining LDraw's index formatting.
					out << (i == 0 ? ind : "");
					out << vi;
					out << (i == 15 ? "\n" : " ");
					++i %= 16;
				});
				out << (i != 0 ? "\n" : "");
				ind.pop_back();
				out << ind << "}\n";
			}

			ind.pop_back();
			out << ind << "}\n";
		});

		ind.pop_back();
		out << ind << "}\n";
	}

	#pragma endregion
}

#if PR_UNITTESTS
#include "pr/common/unittests.h"
namespace pr::geometry
{
	PRUnitTest(P3dTests, Quick)
	{
		using namespace pr::geometry::p3d;

		//{
		//	std::ifstream ifile("S:\\dump\\sketchup exports\\foot.p3d", std::ios::binary);
		//	std::ofstream ofile("P:\\dump\\foot.p3d", std::ios::binary);
		//	auto m = p3d::Read(ifile);
		//	p3d::Write(ofile, m, p3d::EFlags::Default);
		//}

		// Create a text p3d file
		File file;
		{
			Texture tex;
			tex.m_filepath = "filepath";
			tex.m_type = Texture::EType::Diffuse;
			tex.m_addr_mode = Texture::EAddrMode::Wrap;
			tex.m_flags = Texture::EFlags::None;
			tex.m_wrap_s = ETextureWrap::ClampToEdge;
			tex.m_wrap_t = ETextureWrap::MirroredRepeat;
			tex.m_min_filter = ETextureFilter::Nearest;
			tex.m_mag_filter = ETextureFilter::Linear;
			tex.m_texcoord = 1;
			tex.m_scale = 0.75f;
			tex.m_uv_transform = TexXForm{ .m_x = {2, 0, 0.25f, 0}, .m_y = {0, 3, 0.5f, 0} };

			// A second texture proves that types with no legacy equivalent survive the round trip
			Texture mr_tex;
			mr_tex.m_filepath = "metallic-roughness-id";
			mr_tex.m_type = Texture::EType::MetallicRoughness;

			Material mat{ "mat01", ColourWhite };
			mat.m_textures.push_back(tex);
			mat.m_textures.push_back(mr_tex);
			mat.m_metallic = 0.25f;
			mat.m_roughness = 0.6f;
			mat.m_emissive = Colour{ 0.1f, 0.2f, 0.3f, 1.0f };
			mat.m_alpha_cutoff = 0.35f;
			mat.m_alpha_mode = Material::EAlphaMode::Mask;
			mat.m_double_sided = true;

			p3d::Mesh mesh{ "tri" };
			mesh.m_bbox = BBox{ v4::Origin(), v4{1, 3, 0, 0} };
			mesh.m_vert.assign({
				v4{-1, -1, 0, 1},
				v4{+1, -1, 0, 1},
				v4{+0, +2, 0, 1},
				});
			mesh.m_diff.assign({
				Colour32Red,
				Colour32Green,
				Colour32Blue,
				});
			mesh.m_norm.assign({
				v4{0, 0, 1, 0},
				});
			mesh.m_tex0.assign({
				v2{0.0f, 1.0f},
				v2{0.5f, 0.0f},
				v2{1.0f, 1.0f},
				});

			Nugget nug{ ETopo::TriList, EGeom::All, "mat01", sizeof(uint16_t) };
			nug.m_vidx.append<uint16_t>({ 0, 1, 2 });
			mesh.m_nugget.emplace_back(std::move(nug));

			// Odd-length names and counts exercise the chunk padding
			Skeleton skel;
			skel.m_name = "rig";
			skel.m_bone_names = { "root", "hip", "spine01" };
			skel.m_o2bp = { m4x4::Identity(), m4x4::Translation(0, -1, 0), m4x4::Translation(0, -2, 0) };
			skel.m_hierarchy = { 0, 1, 2 };

			mesh.m_skin.m_skeleton = "rig";
			mesh.m_skin.m_offsets = { 0, 1, 3, 6 };
			mesh.m_skin.m_bones = { 0, 0, 1, 0, 1, 2 };
			mesh.m_skin.m_weights = { 1.0f, 0.25f, 0.75f, 0.1f, 0.2f, 0.7f };

			file.m_version = Version;
			file.m_scene.m_materials.push_back(mat);
			file.m_scene.m_skeletons.push_back(skel);
			file.m_scene.m_meshes.push_back(mesh);

			// An uneven kinematic animation with two keys and two tracks. Odd-length names exercise the padding.
			Animation anim;
			anim.m_name = "wave";
			anim.m_skeleton = "rig";
			anim.m_kind = EAnimKind::Kinematic;
			anim.m_duration = 1.5;
			anim.m_frame_rate = 30.0;
			anim.m_key_count = 2;
			anim.m_bone_map = { 0, 2 };
			anim.m_rotation = { quat::Identity(), quat{0, 0, 0.6f, 0.8f}, quat{0.6f, 0, 0, 0.8f}, quat::Identity() };
			anim.m_ang_vel = { v3{1, 2, 3}, v3{4, 5, 6}, v3{7, 8, 9}, v3{10, 11, 12} };
			anim.m_position = { v3{0, 1, 0}, v3{0, 2, 0}, v3{0, 3, 0}, v3{0, 4, 0} };
			anim.m_times = { 0.0f, 1.5f };
			anim.m_fidxs = { 1, 45 };
			file.m_scene.m_animations.push_back(anim);

			// A child mesh, positioned relative to its parent, exercises nested mesh chunks
			Mesh child;
			child.m_name = "child";
			child.m_o2p = m4x4::Translation(1, 2, 3);
			child.m_vert.assign({ v4{0, 0, 0, 1}, v4{1, 0, 0, 1}, v4{0, 1, 0, 1} });
			Nugget child_nug{ ETopo::TriList, EGeom::Vert, "mat01", sizeof(uint16_t) };
			child_nug.m_vidx.append<uint16_t>({ 0, 1, 2 });
			child.m_nugget.emplace_back(std::move(child_nug));
			file.m_scene.m_meshes.back().m_children.push_back(child);
		}

		// Write the file to a file stream
		//{
		//	std::ofstream buf("\\dump\\test.p3d", std::ofstream::binary);
		//	auto size = Write(buf, file, EFlags::Default);
		//	PR_EXPECT(size_t(buf.tellp()) == size_t(size));
		//}

		// Read the file from a stream and compare contents
		{
			// Write the file to a stream
			std::stringstream buf(std::ios_base::in | std::ios_base::out | std::ios_base::binary);
			{
				auto size = Write(buf, file, EFlags::Default);
				PR_EXPECT(size_t(buf.tellp()) == size_t(size));
			}

			//*
			File cmp;
			try { cmp = std::move(Read(buf)); }
			catch (std::exception const& ex)
			{
				OutputDebugStringA(ex.what());
			}

			PR_EXPECT(cmp.m_version == file.m_version);
			PR_EXPECT(cmp.m_scene.m_materials.size() == file.m_scene.m_materials.size());
			PR_EXPECT(cmp.m_scene.m_meshes.size() == file.m_scene.m_meshes.size());
			for (size_t i = 0; i != file.m_scene.m_materials.size(); ++i)
			{
				auto& m0 = cmp.m_scene.m_materials[i];
				auto& m1 = file.m_scene.m_materials[i];
				PR_EXPECT(str::Equal(m0.m_id.str, m1.m_id.str));
				PR_EXPECT(m0.m_diffuse == m1.m_diffuse);
				PR_EXPECT(m0.m_metallic == m1.m_metallic);
				PR_EXPECT(m0.m_roughness == m1.m_roughness);
				PR_EXPECT(m0.m_emissive == m1.m_emissive);
				PR_EXPECT(m0.m_alpha_cutoff == m1.m_alpha_cutoff);
				PR_EXPECT(m0.m_alpha_mode == m1.m_alpha_mode);
				PR_EXPECT(m0.m_double_sided == m1.m_double_sided);
				PR_EXPECT(m0.m_textures.size() == m1.m_textures.size());
				for (size_t j = 0; j != m1.m_textures.size(); ++j)
				{
					auto& t0 = m0.m_textures[j];
					auto& t1 = m1.m_textures[j];
					PR_EXPECT(t0.m_filepath == t1.m_filepath);
					PR_EXPECT(t0.m_type == t1.m_type);
					PR_EXPECT(t0.m_addr_mode == t1.m_addr_mode);
					PR_EXPECT(t0.m_flags == t1.m_flags);
					PR_EXPECT(t0.m_wrap_s == t1.m_wrap_s);
					PR_EXPECT(t0.m_wrap_t == t1.m_wrap_t);
					PR_EXPECT(t0.m_min_filter == t1.m_min_filter);
					PR_EXPECT(t0.m_mag_filter == t1.m_mag_filter);
					PR_EXPECT(t0.m_texcoord == t1.m_texcoord);
					PR_EXPECT(t0.m_scale == t1.m_scale);
					PR_EXPECT(All(t0.m_uv_transform.m_x == t1.m_uv_transform.m_x));
					PR_EXPECT(All(t0.m_uv_transform.m_y == t1.m_uv_transform.m_y));
				}
			}
			PR_EXPECT(cmp.m_scene.m_skeletons.size() == file.m_scene.m_skeletons.size());
			for (size_t i = 0; i != file.m_scene.m_skeletons.size(); ++i)
			{
				auto& s0 = cmp.m_scene.m_skeletons[i];
				auto& s1 = file.m_scene.m_skeletons[i];
				PR_EXPECT(s0.m_name == s1.m_name);
				PR_EXPECT(s0.m_bone_names == s1.m_bone_names);
				PR_EXPECT(s0.m_hierarchy == s1.m_hierarchy);
				PR_EXPECT(s0.m_o2bp.size() == s1.m_o2bp.size());
				for (size_t j = 0; j != s1.m_o2bp.size(); ++j)
					PR_EXPECT(FEql(s0.m_o2bp[j], s1.m_o2bp[j]));
			}
			PR_EXPECT(cmp.m_scene.m_animations.size() == file.m_scene.m_animations.size());
			for (size_t i = 0; i != file.m_scene.m_animations.size(); ++i)
			{
				auto& a0 = cmp.m_scene.m_animations[i];
				auto& a1 = file.m_scene.m_animations[i];
				auto bytes_equal = [](auto const& lhs, auto const& rhs)
				{
					return lhs.size() == rhs.size() && (lhs.empty() || std::memcmp(lhs.data(), rhs.data(), lhs.size() * sizeof(lhs[0])) == 0);
				};
				PR_EXPECT(a0.m_name == a1.m_name);
				PR_EXPECT(a0.m_skeleton == a1.m_skeleton);
				PR_EXPECT(a0.m_kind == a1.m_kind);
				PR_EXPECT(a0.m_duration == a1.m_duration);
				PR_EXPECT(a0.m_frame_rate == a1.m_frame_rate);
				PR_EXPECT(a0.m_key_count == a1.m_key_count);
				PR_EXPECT(a0.m_bone_map == a1.m_bone_map);
				PR_EXPECT(bytes_equal(a0.m_rotation, a1.m_rotation));
				PR_EXPECT(bytes_equal(a0.m_ang_vel, a1.m_ang_vel));
				PR_EXPECT(bytes_equal(a0.m_ang_acc, a1.m_ang_acc));
				PR_EXPECT(bytes_equal(a0.m_position, a1.m_position));
				PR_EXPECT(bytes_equal(a0.m_lin_vel, a1.m_lin_vel));
				PR_EXPECT(bytes_equal(a0.m_lin_acc, a1.m_lin_acc));
				PR_EXPECT(bytes_equal(a0.m_scale, a1.m_scale));
				PR_EXPECT(a0.m_times == a1.m_times);
				PR_EXPECT(a0.m_fidxs == a1.m_fidxs);
			}

			// Animations whose channels do not match their key and track counts are rejected
			{
				auto bad = file.m_scene.m_animations[0];
				bad.m_rotation.resize(1);
				PR_THROWS(ValidateAnimation(bad), std::runtime_error);

				bad = file.m_scene.m_animations[0];
				bad.m_bone_map.clear();
				PR_THROWS(ValidateAnimation(bad), std::runtime_error);

				bad = file.m_scene.m_animations[0];
				bad.m_key_count = 0;
				PR_THROWS(ValidateAnimation(bad), std::runtime_error);

				bad = file.m_scene.m_animations[0];
				bad.m_times = { 1.5f, 0.0f };
				PR_THROWS(ValidateAnimation(bad), std::runtime_error);

				bad = file.m_scene.m_animations[0];
				bad.m_times = { 0.0f, std::numeric_limits<float>::quiet_NaN() };
				PR_THROWS(ValidateAnimation(bad), std::runtime_error);

				bad = file.m_scene.m_animations[0];
				bad.m_times.clear();
				bad.m_frame_rate = 0.0;
				PR_THROWS(ValidateAnimation(bad), std::runtime_error);

				bad = file.m_scene.m_animations[0];
				bad.m_duration = -1.0;
				PR_THROWS(ValidateAnimation(bad), std::runtime_error);
			}

			// Array counts larger than the chunk payload are rejected before allocating
			{
				std::stringstream chunk(std::ios_base::in | std::ios_base::out | std::ios_base::binary);
				auto payload = 0U;
				payload += Write(chunk, 0U); // Name
				payload += Write(chunk, 0U); // Skeleton name
				payload += Write(chunk, EAnimKind::KeyFrame);
				payload += Write(chunk, "\0\0\0", 3);
				payload += Write(chunk, 1.0);
				payload += Write(chunk, 30.0);
				payload += Write(chunk, 1U);
				payload += Write(chunk, 0x40000000U); // Bone map count
				chunk.seekg(0);
				PR_THROWS(ReadAnimation(chunk, payload), std::runtime_error);
			}
			for (size_t i = 0; i != file.m_scene.m_meshes.size(); ++i)
			{
				auto& m0 = cmp.m_scene.m_meshes[i];
				auto& m1 = file.m_scene.m_meshes[i];
				PR_EXPECT(m0.m_name == m1.m_name);
				PR_EXPECT(m0.m_vert.size() == m1.m_vert.size());
				PR_EXPECT(m0.m_diff.size() == m1.m_diff.size());
				PR_EXPECT(m0.m_norm.size() == m1.m_norm.size());
				PR_EXPECT(m0.m_tex0.size() == m1.m_tex0.size());
				PR_EXPECT(m0.m_nugget.size() == m1.m_nugget.size());

				// Weights are quantised to 16 bits in the file
				PR_EXPECT(m0.m_skin.m_skeleton == m1.m_skin.m_skeleton);
				PR_EXPECT(m0.m_skin.m_offsets == m1.m_skin.m_offsets);
				PR_EXPECT(m0.m_skin.m_bones == m1.m_skin.m_bones);
				PR_EXPECT(m0.m_skin.m_weights.size() == m1.m_skin.m_weights.size());
				for (size_t j = 0; j != m1.m_skin.m_weights.size(); ++j)
					PR_EXPECT(std::abs(m0.m_skin.m_weights[j] - m1.m_skin.m_weights[j]) <= 1.0f / 65535.0f);
				for (int j = 0; j != (int)m1.m_vert.size(); ++j)
				{
					auto& v0 = m0.m_vert[j];
					auto& v1 = m1.m_vert[j];
					PR_EXPECT(All(v0 == v1));
				}
				for (int j = 0; j != (int)m1.m_diff.size(); ++j)
				{
					auto& c0 = m0.m_diff[j];
					auto& c1 = m1.m_diff[j];
					PR_EXPECT(c0 == c1);
				}
				for (int j = 0; j != (int)m1.m_norm.size(); ++j)
				{
					auto& n0 = m0.m_norm[j];
					auto& n1 = m1.m_norm[j];
					PR_EXPECT(All(n0 == n1));
				}
				for (int j = 0; j != (int)m1.m_tex0.size(); ++j)
				{
					auto& t0 = m0.m_tex0[j];
					auto& t1 = m1.m_tex0[j];
					PR_EXPECT(All(t0 == t1));
				}
				for (int j = 0; j != (int)m1.m_nugget.size(); ++j)
				{
					auto& n0 = m0.m_nugget[j];
					auto& n1 = m1.m_nugget[j];
					PR_EXPECT(n0.m_topo == n1.m_topo);
					PR_EXPECT(n0.m_geom == n1.m_geom);
					PR_EXPECT(n0.m_mat == n1.m_mat);
					PR_EXPECT(n0.m_vidx.size() == n1.m_vidx.size());
					PR_EXPECT(n0.m_vidx.stride() == n1.m_vidx.stride());
					for (int k = 0, kend = s_cast<int>(n1.icount()); k != kend; ++k)
					{
						auto i0 = n0.m_vidx[k];
						auto i1 = n1.m_vidx[k];
						PR_EXPECT(i0 == i1);
					}
				}

				// Child meshes round-trip with their parent-relative transforms
				PR_EXPECT(m0.m_children.size() == m1.m_children.size());
				for (size_t j = 0; j != m1.m_children.size() && j != m0.m_children.size(); ++j)
				{
					auto& c0 = m0.m_children[j];
					auto& c1 = m1.m_children[j];
					PR_EXPECT(c0.m_name == c1.m_name);
					PR_EXPECT(FEql(c0.m_o2p, c1.m_o2p));
					PR_EXPECT(c0.m_vert.size() == c1.m_vert.size());
					PR_EXPECT(c0.m_nugget.size() == c1.m_nugget.size());
				}
			}
			//*/
		}

		// Write the file as C++ code
		{
			std::stringstream script;
			//std::ofstream script("\\dump\\test.h");
			WriteAsCode(script, file);
		}

		// Write the file as a script
		{
			std::stringstream script;
			//std::ofstream script("\\dump\\test.ldr");
			WriteAsScript(script, file);
		}

		// IdxBuf iteration test
		{
			IdxBuf vidx{ sizeof(uint16_t) };
			vidx.append<uint16_t>({ 0, 1, 2, 3 });

			int i = 0;
			for (auto j : vidx.span_as<short>())
				PR_EXPECT(j == (short)i++);
		}

		// Fat vertex iteration
		{
			auto const& mesh = file.m_scene.m_meshes[0];

			std::vector<FatVert> fat;
			for (auto const& v : mesh.fat_verts())
				fat.push_back(v);

			PR_EXPECT(All(fat[0].m_vert == v4(-1, -1, 0, 1)));
			PR_EXPECT(fat[1].m_diff == Colour(Colour32Green));
			PR_EXPECT(All(fat[2].m_norm == v4(0, 0, 1, 0)));
			PR_EXPECT(All(fat[1].m_tex0 == v2(0.5f, 0.0f)));
			PR_EXPECT(All(fat[2].pad == v2(0.0f, 0.0f)));
		}
		//std::ifstream ifile("\\dump\\test2.3ds", std::ifstream::binary);
		//Read3DSMaterials(ifile, [](max_3ds::Material&&){});
		//Read3DSModels(ifile, [](max_3ds::Object&&){});
	}
}
#endif